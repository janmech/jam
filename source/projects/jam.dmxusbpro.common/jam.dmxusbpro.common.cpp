#include "jam.dmxusbpro.common.hpp"
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <unistd.h>


namespace jam::dmx {

namespace {
    // The send thread checks for new frames at least this often.
    // Frames are not signalled, because submitFrame() must not block the audio thread.
    constexpr auto SEND_POLL_INTERVAL = std::chrono::milliseconds(5);

    // Largest response we accept: received DMX packet = status byte + start code + 512 channels
    constexpr std::size_t MAX_RESPONSE_DATA_SIZE = 600;

    // Guard against unbounded growth if requests are sent faster than they can be written
    constexpr std::size_t MAX_CONTROL_QUEUE_SIZE = 32;
}


DmxUsbProCommon::DmxUsbProCommon()
    : DmxUsbCommon(DeviceType::DMX_USB_PRO) {
    this->_response_data.reserve(MAX_RESPONSE_DATA_SIZE);

    const std::uint16_t data_byte_count = UNIVERSE_SIZE + 1; // start code + channels

    this->_send_dmx_packet[0] = MSG_START_CONDITION;
    this->_send_dmx_packet[1] = MSG_LABEL_SEND_DMX_PACKET;
    this->_send_dmx_packet[2] = (unsigned char)(data_byte_count & 0x00FF);
    this->_send_dmx_packet[3] = (unsigned char)((data_byte_count & 0xFF00) >> 8);
    this->_send_dmx_packet[4] = 0x00; // Start Code: USITT Default Null Start Code for Dimmers per DMX512 & DMX512/1990
    this->_send_dmx_packet[this->_send_dmx_packet.size() - 1] = MSG_END_CONDITION;
}

DmxUsbProCommon::~DmxUsbProCommon() {
    // Safety net only: derived classes must already have closed the device in their own destructor.
    // Must happen here and not in ~DmxUsbCommon(), so stopDevice() still stops the I/O threads.
    std::lock_guard<std::mutex> lock(this->_open_close_lock);
    this->_keep_sending = true;
    this->_closeLocked();
}

DmxUsbProCommon::OpenResult DmxUsbProCommon::openDevice(const std::string &port_name, int baud_rate, bool keep_sending) {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);

    this->_baud_rate    = (speed_t)baud_rate;
    this->_keep_sending = keep_sending; // for closing a previously opened port
    return this->_openLocked(port_name);
}

bool DmxUsbProCommon::closeDevice(bool keep_sending) {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);

    this->_keep_sending = keep_sending;
    return this->_closeLocked();
}

bool DmxUsbProCommon::closeDeviceIfLost(bool keep_sending) {
    std::lock_guard<std::mutex> lock(this->_open_close_lock);

    this->_keep_sending = keep_sending;
    return this->_closeIfLostLocked();
}

bool DmxUsbProCommon::requestWidgetParameters() {
    return this->_pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_GET_WIDGET_PARAMETRES,
        0x00, 0x00,
        MSG_END_CONDITION
    });
}

bool DmxUsbProCommon::requestSerialNumber() {
    return this->_pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_GET_WIDGET_SERIAL_NUMBER,
        0x00, 0x00,
        MSG_END_CONDITION
    });
}

bool DmxUsbProCommon::requestReceiveMode() {
    return this->_pushControlMessage({
        MSG_START_CONDITION,
        MSG_LABEL_RECEIVE_DMX,
        0x01, 0x00, 0x00,
        MSG_END_CONDITION
    });
}

SerialPortSettings DmxUsbProCommon::portSettings() const {
    SerialPortSettings settings;
    settings.baud_rate = this->_baud_rate; // 8N1, RTS unchanged: the USB Pro talks to its own processor
    return settings;
}

// Called by DmxUsbCommon with _open_close_lock held, after the port has been opened.
void DmxUsbProCommon::startDevice() {
    {
        std::lock_guard<std::mutex> queue_lock(this->_control_queue_lock);
        this->_control_queue.clear();
    }
    this->_resetParser();
    this->_running = true;

    this->_receive_thread = std::thread(&DmxUsbProCommon::_receiveLoop, this, this->getOpenDeviceName());
    this->_send_thread    = std::thread(&DmxUsbProCommon::_sendLoop, this);
}

// Called by DmxUsbCommon with _open_close_lock held, before the port is closed.
void DmxUsbProCommon::stopDevice() {
    this->_running = false;
    this->_control_queue_cv.notify_all();

    if (this->_send_thread.joinable()) {
        this->_send_thread.join();
    }
    if (this->_receive_thread.joinable()) {
        this->_receive_thread.join();
    }

    // The I/O threads have stopped, so the port can be written to directly.
    if (!this->_connection_lost) {
        if (this->_keep_sending) {
            // Make sure the device keeps sending the latest values
            this->_sendPendingFrame();
        } else {
            // Receive mode stops the DMX output of the device
            const unsigned char receive_mode[] = {
                MSG_START_CONDITION,
                MSG_LABEL_RECEIVE_DMX,
                0x01, 0x00, 0x00,
                MSG_END_CONDITION
            };
            this->_writeAll(receive_mode, sizeof(receive_mode));
        }
    }
    if (!this->_keep_sending) {
        this->_discardPendingFrame();
    }
}

// Wakes the send thread when it waits for control messages.
void DmxUsbProCommon::wakeIoThreads() {
    this->_control_queue_cv.notify_all();
}

bool DmxUsbProCommon::_pushControlMessage(std::vector<unsigned char> message) {
    if (!this->isDeviceOpen() || this->_connection_lost) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(this->_control_queue_lock);
        if (this->_control_queue.size() >= MAX_CONTROL_QUEUE_SIZE) {
            this->onLog(LogLevel::WARNING, "receiving requests too fast: request dropped.");
            return false;
        }
        this->_control_queue.push_back(std::move(message));
    }
    this->_control_queue_cv.notify_one();
    return true;
}

// Sends the latest frame if a new one was submitted. The USB Pro keeps repeating it on its own.
// Only called by the send thread, or by stopDevice() after the send thread has stopped.
bool DmxUsbProCommon::_sendPendingFrame() {
    if (!this->_takeNewFrame()) {
        return true;
    }

    std::memcpy(this->_send_dmx_packet.data() + 5, this->_currentFrame(), UNIVERSE_SIZE);
    return this->_writeAll(this->_send_dmx_packet.data(), this->_send_dmx_packet.size());
}

void DmxUsbProCommon::_sendLoop() {
    this->onLog(LogLevel::INFO, "starting send thread");

    while (this->_running) {
        std::vector<unsigned char> message;

        {
            std::unique_lock<std::mutex> lock(this->_control_queue_lock);
            this->_control_queue_cv.wait_for(lock, SEND_POLL_INTERVAL, [this] {
                return !this->_running || !this->_control_queue.empty();
            });

            if (!this->_running) {
                break;
            }
            if (!this->_control_queue.empty()) {
                message = std::move(this->_control_queue.front());
                this->_control_queue.pop_front();
            }
        }

        if (!message.empty() && !this->_writeAll(message.data(), message.size())) {
            this->_reportConnectionLost(errnoMessage("error writing to device"));
            break;
        }

        if (!this->_sendPendingFrame()) {
            this->_reportConnectionLost(errnoMessage("error writing to device"));
            break;
        }
    }

    this->onLog(LogLevel::INFO, "stopping send thread");
}

void DmxUsbProCommon::_receiveLoop(std::string port_name) {
    std::array<unsigned char, SERIAL_IN_BUFF_SIZE> buffer;

    this->onLog(LogLevel::INFO, "starting receive thread");

    while (this->_running) {
        // Test if the device connection is healthy
        int connection_state = this->_connector->connectionState(port_name);

        if (connection_state != SerialConnectorInterface::ConnectionState::OK) {
            this->_reportConnectionLost(connection_state == SerialConnectorInterface::ConnectionState::MISSING
                                  ? "device disconnected"
                                  : "device connection modified. disconnecting");
            break;
        }

        // Returns after at most VTIME (0.1s) if nothing is received
        ssize_t byte_count = ::read(this->_fd, buffer.data(), buffer.size());

        if (byte_count < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                continue;
            }
            this->_reportConnectionLost(errnoMessage("error reading from device"));
            break;
        }

        this->_checkParserTimeout();

        if (byte_count > 0) {
            this->_parseBytes(buffer.data(), (std::size_t)byte_count);
        }
    }

    this->onLog(LogLevel::INFO, "stopping receive thread");
}

void DmxUsbProCommon::_resetParser() {
    this->_parse_state     = ParseState::WAIT_START;
    this->_response_label  = 0;
    this->_response_length = 0;
    this->_response_data.clear();
}

void DmxUsbProCommon::_checkParserTimeout() {
    if (this->_parse_state == ParseState::WAIT_START) {
        return;
    }
    auto elapsed = std::chrono::steady_clock::now() - this->_response_start;

    if (elapsed > std::chrono::milliseconds(RESPONSE_TIMEOUT)) {
        this->onLog(LogLevel::WARNING, "timeout receiving device response");
        this->_resetParser();
    }
}

// Byte-wise state machine, so responses split over several reads (or several responses in one read) are handled.
// Message format: start (0x7E) | label | data length LSB | data length MSB | data | end (0xE7)
void DmxUsbProCommon::_parseBytes(const unsigned char *bytes, std::size_t count) {
    for (std::size_t i = 0; i < count; i++) {
        unsigned char byte = bytes[i];

        switch (this->_parse_state) {
            case ParseState::WAIT_START:
                if (byte == MSG_START_CONDITION) {
                    this->_response_start = std::chrono::steady_clock::now();
                    this->_parse_state    = ParseState::LABEL;
                }
                break;

            case ParseState::LABEL:
                this->_response_label = byte;
                this->_parse_state    = ParseState::LENGTH_LSB;
                break;

            case ParseState::LENGTH_LSB:
                this->_response_length = byte;
                this->_parse_state     = ParseState::LENGTH_MSB;
                break;

            case ParseState::LENGTH_MSB:
                this->_response_length |= ((std::size_t)byte) << 8;
                this->_response_data.clear();

                if (this->_response_length > MAX_RESPONSE_DATA_SIZE) {
                    this->onLog(LogLevel::WARNING, "invalid device response length");
                    this->_resetParser();
                } else {
                    this->_parse_state = this->_response_length > 0 ? ParseState::DATA : ParseState::END;
                }
                break;

            case ParseState::DATA:
                this->_response_data.push_back(byte);

                if (this->_response_data.size() == this->_response_length) {
                    this->_parse_state = ParseState::END;
                }
                break;

            case ParseState::END:
                if (byte == MSG_END_CONDITION) {
                    this->_dispatchResponse();
                } else {
                    this->onLog(LogLevel::WARNING, "malformed device response");
                }
                this->_resetParser();
                break;
        }
    }
}

void DmxUsbProCommon::_dispatchResponse() {
    const std::vector<unsigned char> &data = this->_response_data;

    switch (this->_response_label) {
        case MSG_LABEL_GET_WIDGET_PARAMETRES: {
            // firmware LSB | firmware MSB | break time | MAB time | refresh rate | user data
            if (data.size() < 5) {
                break;
            }
            char firmware_version[8];
            snprintf(firmware_version, sizeof(firmware_version), "%d.%d", data[1], data[0]);
            this->onWidgetParameters(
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
            this->onSerialNumber(serial_number);
            return;
        }

        case MSG_LABEL_RECEIVED_DMX_PACKET:
            // status | start code | channel values
            if (data.empty()) {
                break;
            }
            this->onDmxReceived(data[0], data.data() + 1, data.size() - 1);
            return;

        default:
            this->onLog(LogLevel::WARNING, "unexpected device response (label " + std::to_string(this->_response_label) + ")");
            return;
    }

    this->onLog(LogLevel::WARNING, "error parsing device response.");
}

} // namespace jam::dmx
