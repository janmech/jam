#include "jam.dmxusb.common.hpp"
#include <cerrno>
#include <condition_variable>
#include <cstring>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>


namespace jam::dmx {

/// State shared by the object and one I/O thread. Both own it (shared_ptr), so it stays valid for an
/// abandoned thread after the object is gone.
struct DmxUsbCommon::IoThreadControl {
    enum State {
        ACTIVE,     // running its loop: may use the object
        IN_DRIVER,  // waiting in a driver call: may be abandoned
        ABANDONED   // given up by the object: must not touch the object anymore
    };

    std::atomic<int> state { ACTIVE };

    // Data passed to the driver. Owned here, because an abandoned driver call can outlive the object.
    std::vector<unsigned char> buffer;

    std::mutex lock;
    std::condition_variable finished_cv;
    bool finished = false;                    // guarded by lock
    std::shared_ptr<PortCloser> port_closer;  // guarded by lock, set when the thread is abandoned
};

/// Closes the port when the last abandoned I/O thread has left the driver (last owner releases it).
/// Not armed (does nothing) unless an I/O thread was abandoned.
class DmxUsbCommon::PortCloser {

    public:

        PortCloser(SerialConnectorInterface *connector, const std::string &port_name)
            : _connector(connector), _port_name(port_name) {}

        ~PortCloser() {
            if (this->_armed) {
                this->_connector->closeSerialPort(this->_port_name);
            }
        }

        void arm() {
            this->_armed = true;
        }

    private:

        SerialConnectorInterface *_connector; // owned by the manager, lives as long as Max runs
        std::string _port_name;
        std::atomic<bool> _armed { false };
};

thread_local DmxUsbCommon::IoThreadControl *DmxUsbCommon::_current_io_thread_control = nullptr;

DmxUsbCommon::DmxUsbCommon(DeviceType device_type)
    : _device_type(device_type) {
    for (auto &frame : this->_frames) {
        frame.fill(0);
    }
}

DmxUsbCommon::~DmxUsbCommon() {
    // Safety net only: derived classes must already have closed the device in their own destructor.
    MutexLock lock(this->_open_close_lock);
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
    MutexLock lock(this->_open_close_lock);
    return this->_openLocked(port_name);
}

bool DmxUsbCommon::closeDevice() {
    MutexLock lock(this->_open_close_lock);
    return this->_closeLocked();
}

bool DmxUsbCommon::closeDeviceIfLost() {
    MutexLock lock(this->_open_close_lock);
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
    std::lock_guard<std::mutex> lock(this->_frames_writer_lock);

    std::memcpy(this->_frames[this->_frames_writing_slot].data(), universe, UNIVERSE_SIZE);
    // Publish the written buffer and take over the previous ready buffer for the next write
    int previous = this->_frames_ready_slot.exchange(this->_frames_writing_slot | FRAME_NEW_FLAG, std::memory_order_acq_rel);
    this->_frames_writing_slot = previous & FRAME_INDEX_MASK;
}

std::string DmxUsbCommon::errnoMessage(const std::string &prefix) {
    return prefix + ": " + std::strerror(errno);
}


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

bool DmxUsbCommon::_closeLocked() {
    if (!this->_is_open) {
        return false;
    }

    std::string port_name = this->getOpenDeviceName();

    // Handed to I/O threads that stopDevice() has to abandon
    this->_port_closer         = std::make_shared<PortCloser>(this->_connector, port_name);
    this->_io_thread_abandoned = false;

    this->stopDevice();

    if (this->_io_thread_abandoned) {
        // An abandoned I/O thread still uses the port: it closes it when the driver releases it
        this->onLog(LogLevel::ERROR, "device not responding. Unplug the device to release the port.");
    } else if (this->_connector->closeSerialPort(port_name) != 0) {
        this->onLog(LogLevel::ERROR, errnoMessage("error closing serial port"));
    }
    this->_port_closer.reset();

    {
        std::lock_guard<std::mutex> name_lock(this->_port_name_lock);
        this->_port_name.clear();
    }
    this->_fd      = -1;
    this->_is_open = false;
    return true;
}

bool DmxUsbCommon::_closeIfLostLocked() {
    if (!this->_connection_lost) {
        return false;
    }
    return this->_closeLocked();
}

bool DmxUsbCommon::_takeNewFrame() {
    if ((this->_frames_ready_slot.load(std::memory_order_acquire) & FRAME_NEW_FLAG) == 0) {
        return false;
    }

    int previous = this->_frames_ready_slot.exchange(this->_frames_sending_slot, std::memory_order_acq_rel);
    this->_frames_sending_slot = previous & FRAME_INDEX_MASK;
    return true;
}

const unsigned char *DmxUsbCommon::_currentFrame() const {
    return this->_frames[this->_frames_sending_slot].data();
}

void DmxUsbCommon::_discardPendingFrame() {
    this->_frames_ready_slot.fetch_and(FRAME_INDEX_MASK, std::memory_order_acq_rel);
}

std::thread DmxUsbCommon::_startIoThread(std::shared_ptr<IoThreadControl> &control, std::function<void()> loop) {
    control = std::make_shared<IoThreadControl>();
    control->buffer.reserve(IO_BUFFER_SIZE);

    // The thread owns a copy of control. Once it is abandoned, it only touches control, never the object.
    return std::thread([control, loop = std::move(loop)] {
        _current_io_thread_control = control.get();

        try {
            loop();
        } catch (const IoThreadAbandoned &) {
            // Left the driver after it was abandoned: the object may be gone
        }

        std::shared_ptr<PortCloser> port_closer;
        {
            std::lock_guard<std::mutex> lock(control->lock);
            control->finished = true;
            port_closer       = std::move(control->port_closer);
        }
        control->finished_cv.notify_all();
        // port_closer is released here: closes the port if this was the last abandoned thread
    });
}

// Only called from stopDevice().
bool DmxUsbCommon::_stopIoThread(std::thread &thread, std::shared_ptr<IoThreadControl> &control) {
    if (!thread.joinable()) {
        return true;
    }

    std::unique_lock<std::mutex> lock(control->lock);
    auto deadline = std::chrono::steady_clock::now() + IO_THREAD_STOP_TIMEOUT;

    while (!control->finished_cv.wait_until(lock, deadline, [&control] { return control->finished; })) {
        // Timeout. A thread waiting in the driver is abandoned. A thread outside the driver is about
        // to finish or to enter the driver: check again shortly.
        int expected = IoThreadControl::IN_DRIVER;

        if (control->state.compare_exchange_strong(expected, IoThreadControl::ABANDONED)) {
            this->_port_closer->arm();
            control->port_closer       = this->_port_closer;
            this->_io_thread_abandoned = true;

            lock.unlock();
            thread.detach();
            control.reset();
            return false;
        }
        deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(10);
    }

    lock.unlock();
    thread.join();
    control.reset();
    return true;
}

void DmxUsbCommon::_enterDriver(IoThreadControl *control) {
    control->state = IoThreadControl::IN_DRIVER;
}

void DmxUsbCommon::_leaveDriver(IoThreadControl *control) {
    int expected = IoThreadControl::IN_DRIVER;

    if (!control->state.compare_exchange_strong(expected, IoThreadControl::ACTIVE)) {
        throw IoThreadAbandoned();
    }
}

bool DmxUsbCommon::_writeAll(const unsigned char *data, std::size_t size) {
    IoThreadControl *control = _current_io_thread_control;
    int fd                   = this->_fd;

    if (control == nullptr) {
        return _writeAndDrain(fd, data, size); // not an I/O thread
    }

    // From here on, until _leaveDriver(), nothing may touch the object: the thread may be abandoned.
    control->buffer.assign(data, data + size);
    _enterDriver(control);

    bool success     = _writeAndDrain(fd, control->buffer.data(), size);
    int  saved_errno = errno;

    _leaveDriver(control);
    errno = saved_errno;
    return success;
}

ssize_t DmxUsbCommon::_readSome(unsigned char *data, std::size_t size) {
    IoThreadControl *control = _current_io_thread_control;
    int fd                   = this->_fd;

    if (control == nullptr) {
        return ::read(fd, data, size); // not an I/O thread
    }

    // From here on, until _leaveDriver(), nothing may touch the object: the thread may be abandoned.
    control->buffer.resize(size);
    _enterDriver(control);

    ssize_t result      = ::read(fd, control->buffer.data(), size);
    int     saved_errno = errno;

    _leaveDriver(control);

    if (result > 0) {
        std::memcpy(data, control->buffer.data(), (std::size_t)result);
    }
    errno = saved_errno;
    return result;
}

bool DmxUsbCommon::_setBreak(bool on) {
    IoThreadControl *control = _current_io_thread_control;
    int fd                   = this->_fd;

    if (control == nullptr) {
        return ioctl(fd, on ? TIOCSBRK : TIOCCBRK) != -1; // not an I/O thread
    }

    _enterDriver(control);

    bool success     = ioctl(fd, on ? TIOCSBRK : TIOCCBRK) != -1;
    int  saved_errno = errno;

    _leaveDriver(control);
    errno = saved_errno;
    return success;
}

int DmxUsbCommon::_connectionState(const std::string &port_name) {
    IoThreadControl *control            = _current_io_thread_control;
    SerialConnectorInterface *connector = this->_connector;

    if (control == nullptr) {
        return connector->connectionState(port_name); // not an I/O thread
    }

    // port_name is owned by the caller's thread, connector by the manager: both outlive the object
    _enterDriver(control);
    int state = connector->connectionState(port_name);
    _leaveDriver(control);
    return state;
}

bool DmxUsbCommon::_writeAndDrain(int fd, const unsigned char *data, std::size_t size) {
    std::size_t written = 0;

    while (written < size) {
        ssize_t result = ::write(fd, data + written, size - written);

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
    while (tcdrain(fd) == -1) {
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
