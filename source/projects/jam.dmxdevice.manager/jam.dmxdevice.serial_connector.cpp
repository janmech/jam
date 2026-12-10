#include "jam.dmxdevice.serial_connector.hpp"


namespace jam::dmx {

std::vector<std::string> SerialConnector::getDevicePaths() {
    std::lock_guard<std::mutex> lock(this->_devices_lock);
    return this->_device_paths;
}


std::vector<std::string> SerialConnector::getDeviceNames(DeviceType device_type, bool verbose, bool reload) {
    const std::string        callout_prefix = "/dev/cu.";
    std::vector<std::string> device_names;
    std::lock_guard<std::mutex> lock(this->_devices_lock);

    if(this->_device_paths.size() == 0 || reload) {
        this->_loadDevicesLocked();
    }

    for (auto& device_path : this->_device_paths) {
        if (device_path.compare(0, callout_prefix.size(), callout_prefix) != 0) {
            continue;
        }

        std::string      device_name = device_path.substr(callout_prefix.size());

        if (device_type == DeviceType::DMX_USB_PRO) {
            const std::regex enttec_rexex("^usbserial-EN[0-9]+");

            if (!std::regex_match(device_name, enttec_rexex) && !verbose) {
                device_name = "(" + device_name + ")";
            }
        }

        if (device_type == DeviceType::OPEN_DMX_USB) {
            // USB serial devices, except the ones following the DMX USB Pro naming convention (usbserial-EN...)
            const std::regex open_dmx_regex("^usbserial-(?!EN).+");

            if (!std::regex_match(device_name, open_dmx_regex) && !verbose) {
                device_name = "(" + device_name + ")";
            }
        }

        device_names.push_back(device_name);
    }

    return device_names;
}

void SerialConnector::loadDevices() {
    std::lock_guard<std::mutex> lock(this->_devices_lock);
    this->_loadDevicesLocked();
}

// Must be called with _devices_lock held.
void SerialConnector::_loadDevicesLocked() {
    std::vector<std::string> serial_devices;
    io_iterator_t            serialPortIterator = IO_OBJECT_NULL;

    if (KERN_SUCCESS == this->_findModems(&serialPortIterator)) {
        this->_getModemPaths(serialPortIterator, serial_devices);
    }

    if (serialPortIterator != IO_OBJECT_NULL) {
        IOObjectRelease(serialPortIterator);
    }

    this->_device_paths = serial_devices;
}

kern_return_t SerialConnector::_findModems(io_iterator_t *matchingServices) {

    kern_return_t          kernResult = KERN_FAILURE;
    CFMutableDictionaryRef classesToMatch;

    classesToMatch = IOServiceMatching(kIOSerialBSDServiceValue);

    if (classesToMatch == NULL) {
        goto exit;
    } else {
        // Look for devices that claim to be modems.
        CFDictionarySetValue(
            classesToMatch,
            CFSTR(kIOSerialBSDTypeKey),
            CFSTR(kIOSerialBSDAllTypes)
            );
    }

    // Get an iterator across all matching devices.
    kernResult = IOServiceGetMatchingServices(kIOMainPortDefault,classesToMatch, matchingServices);

    if (KERN_SUCCESS != kernResult) {
        goto exit;
    }

 exit:
    return kernResult;
}

kern_return_t SerialConnector::_getModemPaths(io_iterator_t serialPortIterator,std::vector<std::string>& path_map) {
    io_object_t   modemService;
    kern_return_t kernResult = KERN_FAILURE;
    char          bsdPath[1024];

    *bsdPath = '\0';

    while ((modemService = IOIteratorNext(serialPortIterator))) {
        CFTypeRef bsdPathAsCFString;

        // Get the callout device's path (/dev/cu.xxxxx). The¬ callout device should almost always be
        // used: the dialin device (/dev/options.xxxxx) would be used when monitoring a serial port for
        // incoming calls, e.g. a fax listener.

        bsdPathAsCFString = IORegistryEntryCreateCFProperty(modemService,
                                                            CFSTR(kIOCalloutDeviceKey),
                                                            kCFAllocatorDefault,
                                                            0);

        if (bsdPathAsCFString) {
            Boolean           result;

            // Convert the path from a CFString to a C (NUL-terminated) string for use
            // with the POSIX open() call.
            result = CFStringGetCString((CFStringRef)bsdPathAsCFString,
                                        bsdPath,
                                        1024,
                                        kCFStringEncodingUTF8);

            const std::string temp_path(bsdPath);

            path_map.push_back(temp_path);
            CFRelease(bsdPathAsCFString);

            if (result && KERN_SUCCESS != kernResult) {
                kernResult = KERN_SUCCESS;
            }
        }

        // Release the io_service_t now that we are done with it.
        (void)IOObjectRelease(modemService);
    }

    return kernResult;
}

int  SerialConnector::openSerialPort(const std::string port_name, const SerialPortSettings &settings) {

    const speed_t baud_rate = settings.baud_rate;

    // check if device is already opened.
    if(this->isConnected(port_name)) {
        return -2;
    }

    struct termios options;

    int            fd = -1;

    std::string    full_device_path = "/dev/cu." + port_name;
    const char*    c_port_name      = full_device_path.c_str();

    fd = open(c_port_name, O_RDWR);

    if (fd < 0) {
        goto fail;
    }

    if (ioctl(fd, TIOCGETA, &options) == -1) {
        goto fail;
    }

    options.c_cflag &= ~PARENB;           // Clear parity bit, disabling parity (most common)
    if (settings.two_stop_bits) {
        options.c_cflag |= CSTOPB;        // Two stop bits (DMX512 line format)
    } else {
        options.c_cflag &= ~CSTOPB;       // Clear stop field, only one stop bit used in communication (most common)
    }
    options.c_cflag &= ~CSIZE;            // Clear all bits that set the data size
    options.c_cflag |= CS8;               // 8 bits per byte (most common)
    options.c_cflag &= ~CRTSCTS;          // Disable RTS/CTS hardware flow control (most common)
    options.c_cflag |= CREAD | CLOCAL;    // Turn on READ & ignore ctrl lines (CLOCAL = 1)

    options.c_lflag &= ~ICANON;
    options.c_lflag &= ~ECHO;             // Disable echo
    options.c_lflag &= ~ECHOE;            // Disable erasure
    options.c_lflag &= ~ECHONL;           // Disable new-line echo
    options.c_lflag &= ~ISIG;             // Disable interpretation of INTR, QUIT and SUSP
    options.c_iflag &= ~(IXON | IXOFF | IXANY);    // Turn off s/w flow ctrl
    options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);    // Disable any special handling of received bytes

    options.c_oflag &= ~OPOST;    // Prevent special interpretation of output bytes (e.g. newline chars)
    options.c_oflag &= ~ONLCR;    // Prevent conversion of newline to carriage return/line feed
    // options.c_oflag &= ~OXTABS; // Prevent conversion of tabs to spaces (NOT PRESENT ON LINUX)
    // options.c_oflag &= ~ONOEOT; // Prevent removal of C-d chars (0x004) in output (NOT PRESENT ON LINUX)

    options.c_cc[VTIME] = 1;    // Wait for up to 0.1s (1 decisecond), returning as soon as any data is received.
    options.c_cc[VMIN]  = 0;

    ioctl(fd, TIOCSETA, &options);

    // The IOSSIOSPEED ioctl can be used to set arbitrary baud rates other than
    // those specified by POSIX. The driver for the underlying serial hardware
    // ultimately determines which baud rates can be used. This ioctl sets both
    // the input and output speed.


    if (ioctl(fd, IOSSIOSPEED, &baud_rate) == -1) {
        printf("[WARN] ioctl(..., IOSSIOSPEED, %lu).\n", baud_rate);
        goto fail;
    }

    // Check that speed is properly modified
    if (tcgetattr(fd, &options) == -1) {
        printf("[WARN] _modifyAttributes: tcgetattr failed\n");
        goto fail;
    }

    if (cfgetispeed(&options) != baud_rate ||
        cfgetospeed(&options) != baud_rate) {
        printf("[WARN] _modifyAttributes: cfsetspeed failed, %lu, %lu.\n",
               baud_rate,
               cfgetispeed(&options));
        goto fail;
    }

    if (settings.clear_rts) {
        // Many Open DMX adapters only enable their RS-485 line driver while RTS is low
        int rts_bit = TIOCM_RTS;

        if (ioctl(fd, TIOCMBIC, &rts_bit) == -1) {
            printf("[WARN] ioctl(..., TIOCMBIC, TIOCM_RTS) failed\n");
            goto fail;
        }
    }

    // If successfull opened store termios options and file descriptor in maps.
    // Fails if another instance has opened the same port in the meantime.
    if (!this->_addConnection(port_name, options, fd)) {
        close(fd);
        return -2;
    }
    return fd;

 fail:

    // Opening port faild. Don't touch the connection map: the port may be registered by another instance.
    if (fd >= 0) {
        close(fd);
    }

    return -1;
}

int  SerialConnector::closeSerialPort(std::string port_name) {
    int close_success = 0;
    int fd            = this->getFd(port_name);


    if(fd != -1) {
        flock(fd, LOCK_UN | LOCK_NB); // unlock file
        close_success = close(fd);

        if(close_success != -1) {
            this->_removeConnection(port_name);
        }
    }

    return close_success;
}

int  SerialConnector::getFd(std::string port_name) {
    std::lock_guard<std::mutex> lock(this->_connections_lock);
    auto connection = this->_connections.find(port_name);

    return connection != this->_connections.end() ? connection->second.fid : -1;
}

bool SerialConnector::isConnected(std::string port_name) {
    std::lock_guard<std::mutex> lock(this->_connections_lock);

    return this->_connections.find(port_name) != this->_connections.end();
}

bool SerialConnector::deviceExists(std::string port_name) {
    // verbose: plain device names, so the device type doesn't matter here
    std::vector<std::string> current_devices = this->getDeviceNames(DeviceType::DMX_USB_PRO, true, true);

    return std::find(
        current_devices.begin(),
        current_devices.end(),
        port_name
        ) != current_devices.end();
}

int  SerialConnector::connectionState(std::string port_name) {
    int     fd    = this->getFd(port_name);
    termios options_stored;
    termios options_device;

    if (!this->_getSerialOptions(port_name, options_stored)) {
        return ConnectionState::MISSING;
    }

    if (tcgetattr(fd, &options_device) < 0 ) {
        return ConnectionState::MISSING;
    }

    // Check if someone else has modified the connection config
    if(
        options_stored.c_cflag != options_device.c_cflag
        || options_stored.c_iflag !=options_device.c_iflag
        || options_stored.c_lflag !=options_device.c_lflag
        || options_stored.c_cc[VTIME] !=options_device.c_cc[VTIME]
        || options_stored.c_cc[VMIN] !=options_device.c_cc[VMIN]
        || options_stored.c_ispeed !=options_device.c_ispeed
        || options_stored.c_ospeed !=options_device.c_ospeed
        ) {
            return ConnectionState::MODIFIED;
    }

    return ConnectionState::OK;
}

bool SerialConnector::_getSerialOptions(std::string port_name, termios &serial_option) {
    std::lock_guard<std::mutex> lock(this->_connections_lock);
    auto connection = this->_connections.find(port_name);

    if (connection == this->_connections.end()) {
        return false;
    }
    serial_option = connection->second.options;
    return true;
}

bool SerialConnector::_addConnection(const std::string port_name, const termios options, const int file_descriptor) {
    connection_t connection {
        options,
        file_descriptor
    };

    std::lock_guard<std::mutex> lock(this->_connections_lock);
    return this->_connections.emplace(port_name, connection).second;
}

void SerialConnector::_removeConnection(const std::string port_name) {
    std::lock_guard<std::mutex> lock(this->_connections_lock);
    this->_connections.erase(port_name);
}

} // namespace jam::dmx
