#pragma once

#include <algorithm>
#include <cstdint>
#include <CoreFoundation/CFString.h>
#include <CoreFoundation/CoreFoundation.h>
#include <errno.h> // Error integer and strerror() function
#include <fcntl.h>
#include <iostream>
#include <IOKit/IOBSD.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/serial/ioss.h>
#include <IOKit/serial/IOSerialKeys.h>
#include <mutex>
#include <regex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_interface.hpp"
#include "../jam.helper/thread_safety.hpp"


namespace jam::dmx {

/// Concrete SerialConnectorInterface. Only compiled into the jam.dmxdevice.manager extension.
class SerialConnector final : public SerialConnectorInterface {

    typedef struct {
        termios options;
        int fid;
    } connection_t;

    typedef std::unordered_map<std::string, connection_t> connection_map_t;

    public:

        static SerialConnector & get() {
            static SerialConnector instance;

            return instance;
        }

        void loadDevices();
        std::vector<std::string> getDevicePaths();

        bool deviceExists(std::string port_name) override;
        std::vector<std::string> getDeviceNames(DeviceType device_type, bool verbose, bool reload = false) override;
        int openSerialPort(std::string port_name, const SerialPortSettings &settings) override;
        int closeSerialPort(std::string port_name) override;
        int getFd(std::string port_name) override;
        bool isConnected(std::string port_name) override;
        int connectionState(std::string port_name) override;

    private:
        SerialConnector() {};

        // Called concurrently by all instances, from Max threads and I/O threads
        Mutex _devices_lock;
        Mutex _connections_lock;

        std::vector<std::string> _device_paths JAM_GUARDED_BY(_devices_lock);
        connection_map_t _connections JAM_GUARDED_BY(_connections_lock);
        void _loadDevicesLocked() JAM_REQUIRES(_devices_lock);
        kern_return_t _findModems(io_iterator_t *matchingServices);
        kern_return_t _getModemPaths(io_iterator_t serialPortIterator, std::vector<std::string>& path_map);
        bool _addConnection(std::string port_name, termios options, int file_descriptor);
        void _removeConnection(std::string port_name);
        bool _getSerialOptions(std::string port_name, termios &serial_options);
};

} // namespace jam::dmx
