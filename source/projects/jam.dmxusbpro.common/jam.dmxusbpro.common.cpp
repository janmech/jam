#include "jam.dmxusbpro.common.hpp"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <unistd.h>


namespace jam::dmx {

namespace {
    constexpr int FRAME_INDEX_MASK = 0x3;
    constexpr int FRAME_NEW        = 0x4;

    // The send thread checks for new frames at least this often.
    // Frames are not signalled, because submitFrame() must not block the audio thread.
    constexpr auto SEND_POLL_INTERVAL = std::chrono::milliseconds(5);

    // Largest response we accept: received DMX packet = status byte + start code + 512 channels
    constexpr std::size_t MAX_RESPONSE_DATA_SIZE = 600;

    // Guard against unbounded growth if requests are sent faster than they can be written
    constexpr std::size_t MAX_CONTROL_QUEUE_SIZE = 32;

    std::string errnoMessage(const std::string &prefix) {
        return prefix + ": " + std::strerror(errno);
    }
}


DmxUsbProCommon::DmxUsbProCommon() {
    for (auto &frame : _frames) {
        frame.fill(0);
    }
    _response_data.reserve(MAX_RESPONSE_DATA_SIZE);

    const std::uint16_t data_byte_count = UNIVERSE_SIZE + 1; // start code + channels

    _send_dmx_packet[0] = MSG_START_CONDITION;
    _send_dmx_packet[1] = MSG_LABEL_SEND_DMX_PACKET;
    _send_dmx_packet[2] = (unsigned char)(data_byte_count & 0x00FF);
    _send_dmx_packet[3] = (unsigned char)((data_byte_count & 0xFF00) >> 8);
    _send_dmx_packet[4] = 0x00; // Start Code: USITT Default Null Start Code for Dimmers per DMX512 & DMX512/1990
    _send_dmx_packet[_send_dmx_packet.size() - 1] = MSG_END_CONDITION;
}

DmxUsbProCommon::~DmxUsbProCommon() {
    // Safety net only: derived classes must already have closed the device in their own destructor.
    std::lock_guard<std::mutex> lock(_lifecycle_lock);
    _closeLocked(true);
}

void DmxUsbProCommon::setConnector(SerialConnectorInterface *connector) {
    _connector = connector;
}

bool DmxUsbProCommon::hasConnector() const {
    return _connector != nullptr;
}

std::vector<std::string> DmxUsbProCommon::getDeviceNames(bool verbose) {
    if (_connector == nullptr) {
        return {};
    }
    return _connector->getDeviceNames(verbose, true);
}

DmxUsbProCommon::OpenResult DmxUsbProCommon::openDevice(const std::string &port_name, int baud_rate, bool keep_sending) {
    std::lock_guard<std::mutex> lock(_lifecycle_lock);

    if (_connector == nullptr) {
        return OpenResult::NO_CONNECTOR;
    }

    if (port_name != getOpenDeviceName() && _connector->isConnected(port_name)) {
        return OpenResult::IN_USE;
    }

    if (!_connector->deviceExists(port_name)) {
        return OpenResult::NOT_AVAILABLE;
    }

    _closeLocked(keep_sending);

    int fd = _connector->openSerialPort(port_name, (speed_t)baud_rate);

    if (fd == -2) {
        return OpenResult::IN_USE;
    }
    if (fd < 0) {
        return OpenResult::FAILED;
    }

    {
        std::lock_guard<std::mutex> name_lock(_port_name_lock);
        _port_name = port_name;
    }
    {
        std::lock_guard<std::mutex> queue_lock(_control_queue_lock);
        _control_queue.clear();
    }
    _fd = fd;
    _resetParser();
    _connection_lost = false;
    _running         = true;
    _is_open         = true;

    _receive_thread = std::thread(&DmxUsbProCommon::_receiveLoop, this, port_name);
    _send_thread    = std::thread(&DmxUsbProCommon::_sendLoop, this);

    return OpenResult::OK;
}

bool DmxUsbProCommon::closeDevice(bool keep_sending) {
    std::lock_guard<std::mutex> lock(_lifecycle_lock);
    return _closeLocked(keep_sending);
}

bool DmxUsbProCommon::closeDeviceIfLost(bool keep_sending) {
    std::lock_guard<std::mutex> lock(_lifecycle_lock);

    if (!_connection_lost) {
        return false;
    }
    return _closeLocked(keep_sending);
}

bool DmxUsbProCommon::isDeviceOpen() const {
    return _is_open;
}

std::string DmxUsbProCommon::getOpenDeviceName() const {
    std::lock_guard<std::mutex> lock(_port_name_lock);
    return _port_name;
}

bool DmxUsbProCommon::requestWidgetParameters() {
    return _pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_GET_WIDGET_PARAMETRES,
        0x00, 0x00,
        MSG_END_CONDITION
    });
}

bool DmxUsbProCommon::requestSerialNumber() {
    return _pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_GET_WIDGET_SERIAL_NUMBER,
        0x00, 0x00,
        MSG_END_CONDITION
    });
}

bool DmxUsbProCommon::requestReceiveMode() {
    return _pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_RECEIVE_DMX,
        0x01, 0x00, 0x00,
        MSG_END_CONDITION
    });
}

void DmxUsbProCommon::submitFrame(const unsigned char (&universe)[UNIVERSE_SIZE]) {
    std::lock_guard<std::mutex> lock(_frame_writer_lock);

    std::memcpy(_frames[_frame_back].data(), universe, UNIVERSE_SIZE);
    // Publish the written buffer and take over the previous middle buffer for the next write
    int previous = _frame_middle.exchange(_frame_back | FRAME_NEW, std::memory_order_acq_rel);
    _frame_back = previous & FRAME_INDEX_MASK;
}


// Must be called with _lifecycle_lock held.
bool DmxUsbProCommon::_closeLocked(bool keep_sending) {
    if (!_is_open) {
        return false;
    }

    _running = false;
    _control_queue_cv.notify_all();

    if (_send_thread.joinable()) {
        _send_thread.join();
    }
    if (_receive_thread.joinable()) {
        _receive_thread.join();
    }

    // The I/O threads have stopped, so the port can be written to directly.
    if (!_connection_lost) {
        if (keep_sending) {
            // Make sure the device keeps sending the latest values
            _sendPendingFrame();
        } else {
            // Receive mode stops the DMX output of the device
            const unsigned char receive_mode[] = {
                MSG_START_CONDITION,
                MSG_LABEL_RECEIVE_DMX,
                0x01, 0x00, 0x00,
                MSG_END_CONDITION
            };
            _writeAll(receive_mode, sizeof(receive_mode));
        }
    }
    if (!keep_sending) {
        _discardPendingFrame();
    }

    std::string port_name = getOpenDeviceName();

    if (_connector->closeSerialPort(port_name) != 0) {
        onLog(LogLevel::ERROR, errnoMessage("error closing serial port"));
    }

    {
        std::lock_guard<std::mutex> name_lock(_port_name_lock);
        _port_name.clear();
    }
    _fd      = -1;
    _is_open = false;
    return true;
}

bool DmxUsbProCommon::_pushControlMessage(std::vector<unsigned char> message) {
    if (!_is_open || _connection_lost) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(_control_queue_lock);
        if (_control_queue.size() >= MAX_CONTROL_QUEUE_SIZE) {
            onLog(LogLevel::WARNING, "receiving requests too fast: request dropped.");
            return false;
        }
        _control_queue.push_back(std::move(message));
    }
    _control_queue_cv.notify_one();
    return true;
}

void DmxUsbProCommon::_discardPendingFrame() {
    _frame_middle.fetch_and(FRAME_INDEX_MASK, std::memory_order_acq_rel);
}

// Only called by the send thread, or by _closeLocked() after the send thread has stopped.
bool DmxUsbProCommon::_sendPendingFrame() {
    if ((_frame_middle.load(std::memory_order_acquire) & FRAME_NEW) == 0) {
        return true;
    }

    int previous = _frame_middle.exchange(_frame_front, std::memory_order_acq_rel);
    _frame_front = previous & FRAME_INDEX_MASK;

    std::memcpy(_send_dmx_packet.data() + 5, _frames[_frame_front].data(), UNIVERSE_SIZE);
    return _writeAll(_send_dmx_packet.data(), _send_dmx_packet.size());
}

bool DmxUsbProCommon::_writeAll(const unsigned char *data, std::size_t size) {
    std::size_t written = 0;

    while (written < size) {
        ssize_t result = ::write(_fd, data + written, size - written);

        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        written += (std::size_t)result;
    }

    // Wait until the data has actually been transmitted. The serial driver buffers a lot of data,
    // so without this, frames submitted faster than the link can carry them (one 518 byte packet
    // takes ~100ms at 56700 baud) pile up in the driver: DMX output lags behind, and close() blocks
    // until the whole backlog is sent. Waiting here keeps at most one frame in flight, so the next
    // write always picks up the latest frame.
    while (tcdrain(_fd) == -1) {
        if (errno != EINTR) {
            return false;
        }
    }
    return true;
}

void DmxUsbProCommon::_reportConnectionLost(const std::string &reason) {
    if (_connection_lost.exchange(true)) {
        return;
    }
    _running = false;
    _control_queue_cv.notify_all();
    onConnectionLost(reason);
}

void DmxUsbProCommon::_sendLoop() {
    onLog(LogLevel::INFO, "starting send thread");

    while (_running) {
        std::vector<unsigned char> message;

        {
            std::unique_lock<std::mutex> lock(_control_queue_lock);
            _control_queue_cv.wait_for(lock, SEND_POLL_INTERVAL, [this] {
                return !_running || !_control_queue.empty();
            });

            if (!_running) {
                break;
            }
            if (!_control_queue.empty()) {
                message = std::move(_control_queue.front());
                _control_queue.pop_front();
            }
        }

        if (!message.empty() && !_writeAll(message.data(), message.size())) {
            _reportConnectionLost(errnoMessage("error writing to device"));
            break;
        }

        if (!_sendPendingFrame()) {
            _reportConnectionLost(errnoMessage("error writing to device"));
            break;
        }
    }

    onLog(LogLevel::INFO, "stopping send thread");
}

void DmxUsbProCommon::_receiveLoop(std::string port_name) {
    std::array<unsigned char, SERIAL_IN_BUFF_SIZE> buffer;

    onLog(LogLevel::INFO, "starting receive thread");

    while (_running) {
        // Test if the device connection is healthy
        int connection_state = _connector->connectionState(port_name);

        if (connection_state != SerialConnectorInterface::ConnectionState::OK) {
            _reportConnectionLost(connection_state == SerialConnectorInterface::ConnectionState::MISSING
                                  ? "device disconnected"
                                  : "device connection modified. disconnecting");
            break;
        }

        // Returns after at most VTIME (0.1s) if nothing is received
        ssize_t byte_count = ::read(_fd, buffer.data(), buffer.size());

        if (byte_count < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                continue;
            }
            _reportConnectionLost(errnoMessage("error reading from device"));
            break;
        }

        _checkParserTimeout();

        if (byte_count > 0) {
            _parseBytes(buffer.data(), (std::size_t)byte_count);
        }
    }

    onLog(LogLevel::INFO, "stopping receive thread");
}

void DmxUsbProCommon::_resetParser() {
    _parse_state     = ParseState::WAIT_START;
    _response_label  = 0;
    _response_length = 0;
    _response_data.clear();
}

void DmxUsbProCommon::_checkParserTimeout() {
    if (_parse_state == ParseState::WAIT_START) {
        return;
    }
    auto elapsed = std::chrono::steady_clock::now() - _response_start;

    if (elapsed > std::chrono::milliseconds(RESPONSE_TIMEOUT)) {
        onLog(LogLevel::WARNING, "timeout receiving device response");
        _resetParser();
    }
}

// Byte-wise state machine, so responses split over several reads (or several responses in one read) are handled.
// Message format: start (0x7E) | label | data length LSB | data length MSB | data | end (0xE7)
void DmxUsbProCommon::_parseBytes(const unsigned char *bytes, std::size_t count) {
    for (std::size_t i = 0; i < count; i++) {
        unsigned char byte = bytes[i];

        switch (_parse_state) {
            case ParseState::WAIT_START:
                if (byte == MSG_START_CONDITION) {
                    _response_start = std::chrono::steady_clock::now();
                    _parse_state    = ParseState::LABEL;
                }
                break;

            case ParseState::LABEL:
                _response_label = byte;
                _parse_state    = ParseState::LENGTH_LSB;
                break;

            case ParseState::LENGTH_LSB:
                _response_length = byte;
                _parse_state     = ParseState::LENGTH_MSB;
                break;

            case ParseState::LENGTH_MSB:
                _response_length |= ((std::size_t)byte) << 8;
                _response_data.clear();

                if (_response_length > MAX_RESPONSE_DATA_SIZE) {
                    onLog(LogLevel::WARNING, "invalid device response length");
                    _resetParser();
                } else {
                    _parse_state = _response_length > 0 ? ParseState::DATA : ParseState::END;
                }
                break;

            case ParseState::DATA:
                _response_data.push_back(byte);

                if (_response_data.size() == _response_length) {
                    _parse_state = ParseState::END;
                }
                break;

            case ParseState::END:
                if (byte == MSG_END_CONDITION) {
                    _dispatchResponse();
                } else {
                    onLog(LogLevel::WARNING, "malformed device response");
                }
                _resetParser();
                break;
        }
    }
}

void DmxUsbProCommon::_dispatchResponse() {
    const std::vector<unsigned char> &data = _response_data;

    switch (_response_label) {
        case MSG_LABEL_GET_WIDGET_PARAMETRES: {
            // firmware LSB | firmware MSB | break time | MAB time | refresh rate | user data
            if (data.size() < 5) {
                break;
            }
            char firmware_version[8];
            snprintf(firmware_version, sizeof(firmware_version), "%d.%d", data[1], data[0]);
            onWidgetParameters(
                firmware_version,
                (int)((float)data[2] * 10.67f),
                (int)((float)data[3] * 10.67f),
                (int)data[4]
                );
            return;
        }

        case MSG_LABEL_GET_WIDGET_SERIAL_NUMBER: {
            if (data.size() < 4) {
                break;
            }
            char serial_number[9];
            snprintf(serial_number, sizeof(serial_number), "%02X%02X%02X%02X", data[3], data[2], data[1], data[0]);
            onSerialNumber(serial_number);
            return;
        }

        case MSG_LABEL_RECEIVED_DMX_PACKET:
            // status | start code | channel values
            if (data.empty()) {
                break;
            }
            onDmxReceived(data[0], data.data() + 1, data.size() - 1);
            return;

        default:
            onLog(LogLevel::WARNING, "unexpected device response (label " + std::to_string(_response_label) + ")");
            return;
    }

    onLog(LogLevel::WARNING, "error parsing device response.");
}

} // namespace jam::dmx
