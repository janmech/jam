#include "jam.dmxusb.common.hpp"
#include <cerrno>
#include <cstring>
#include <unistd.h>


namespace jam::dmx {

namespace {
    constexpr int FRAME_INDEX_MASK = 0x3;
    constexpr int FRAME_NEW        = 0x4;
}


DmxUsbCommon::DmxUsbCommon(DeviceType device_type)
    : _device_type(device_type) {
    for (auto &frame : this->_frames) {
        frame.fill(0);
    }
}

DmxUsbCommon::~DmxUsbCommon() {
    // Safety net only: derived classes must already have closed the device in their own destructor.
    std::lock_guard<std::mutex> lock(this->_open_close_lock);
    this->_closeLocked();
}

void DmxUsbCommon::setConnector(SerialConnectorInterface *connector) {
    this->_connector = connector;
}

bool DmxUsbCommon::hasConnector() const {
    return this->_connector != nullptr;
}

std::vector<std::string> DmxUsbCommon::getDeviceNames(bool verbose) {
    if (this->_connector == nullptr) {
        return {};
    }
    return this->_connector->getDeviceNames(this->_device_type, verbose, true);
}

DmxUsbCommon::OpenResult DmxUsbCommon::openDevice(const std::string &port_name) {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);
    return this->_openLocked(port_name);
}

bool DmxUsbCommon::closeDevice() {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);
    return this->_closeLocked();
}

bool DmxUsbCommon::closeDeviceIfLost() {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);
    return this->_closeIfLostLocked();
}

bool DmxUsbCommon::isDeviceOpen() const {
    return this->_is_open;
}

std::string DmxUsbCommon::getOpenDeviceName() const {
    std::lock_guard<std::mutex> lock(this->_port_name_lock);
    return this->_port_name;
}

void DmxUsbCommon::submitFrame(const unsigned char (&universe)[UNIVERSE_SIZE]) {
    std::lock_guard<std::mutex> lock(this->_frame_writer_lock);

    std::memcpy(this->_frames[this->_frame_back].data(), universe, UNIVERSE_SIZE);
    // Publish the written buffer and take over the previous middle buffer for the next write
    int previous = this->_frame_middle.exchange(this->_frame_back | FRAME_NEW, std::memory_order_acq_rel);
    this->_frame_back = previous & FRAME_INDEX_MASK;
}

std::string DmxUsbCommon::errnoMessage(const std::string &prefix) {
    return prefix + ": " + std::strerror(errno);
}


// Must be called with _open_close_lock held.
DmxUsbCommon::OpenResult DmxUsbCommon::_openLocked(const std::string &port_name) {
    if (this->_connector == nullptr) {
        return OpenResult::NO_CONNECTOR;
    }

    if (port_name != this->getOpenDeviceName() && this->_connector->isConnected(port_name)) {
        return OpenResult::IN_USE;
    }

    if (!this->_connector->deviceExists(port_name)) {
        return OpenResult::NOT_AVAILABLE;
    }

    this->_closeLocked();

    int fd = this->_connector->openSerialPort(port_name, this->portSettings());

    if (fd == -2) {
        return OpenResult::IN_USE;
    }
    if (fd < 0) {
        return OpenResult::FAILED;
    }

    {
        std::lock_guard<std::mutex> name_lock(this->_port_name_lock);
        this->_port_name = port_name;
    }
    this->_fd              = fd;
    this->_connection_lost = false;
    this->_is_open         = true;

    this->startDevice();

    return OpenResult::OK;
}

// Must be called with _open_close_lock held.
bool DmxUsbCommon::_closeLocked() {
    if (!this->_is_open) {
        return false;
    }

    this->stopDevice();

    std::string port_name = this->getOpenDeviceName();

    if (this->_connector->closeSerialPort(port_name) != 0) {
        this->onLog(LogLevel::ERROR, errnoMessage("error closing serial port"));
    }

    {
        std::lock_guard<std::mutex> name_lock(this->_port_name_lock);
        this->_port_name.clear();
    }
    this->_fd      = -1;
    this->_is_open = false;
    return true;
}

// Must be called with _open_close_lock held.
bool DmxUsbCommon::_closeIfLostLocked() {
    if (!this->_connection_lost) {
        return false;
    }
    return this->_closeLocked();
}

bool DmxUsbCommon::_takeNewFrame() {
    if ((this->_frame_middle.load(std::memory_order_acquire) & FRAME_NEW) == 0) {
        return false;
    }

    int previous = this->_frame_middle.exchange(this->_frame_front, std::memory_order_acq_rel);
    this->_frame_front = previous & FRAME_INDEX_MASK;
    return true;
}

const unsigned char *DmxUsbCommon::_currentFrame() const {
    return this->_frames[this->_frame_front].data();
}

void DmxUsbCommon::_discardPendingFrame() {
    this->_frame_middle.fetch_and(FRAME_INDEX_MASK, std::memory_order_acq_rel);
}

bool DmxUsbCommon::_writeAll(const unsigned char *data, std::size_t size) {
    std::size_t written = 0;

    while (written < size) {
        ssize_t result = ::write(this->_fd, data + written, size - written);

        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        written += (std::size_t)result;
    }

    // Wait until the data has actually been transmitted. The serial driver buffers a lot of data,
    // so without this, frames written faster than the line can carry them pile up in the driver:
    // DMX output lags behind, and close() blocks until the whole backlog is sent. Waiting here keeps
    // at most one frame in flight, so the next write always picks up the latest frame.
    while (tcdrain(this->_fd) == -1) {
        if (errno != EINTR) {
            return false;
        }
    }
    return true;
}

void DmxUsbCommon::_reportConnectionLost(const std::string &reason) {
    if (this->_connection_lost.exchange(true)) {
        return;
    }
    this->_running = false;
    this->wakeIoThreads();
    this->onConnectionLost(reason);
}

} // namespace jam::dmx
