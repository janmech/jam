#include "jam.opendmxusb.common.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <pthread.h>


namespace jam::dmx {

OpenDmxUsbCommon::OpenDmxUsbCommon()
    : DmxUsbCommon(DeviceType::OPEN_DMX_USB) {
    this->_dmx_packet.fill(0);
    this->_dmx_packet[0] = START_CODE;
}

OpenDmxUsbCommon::~OpenDmxUsbCommon() {
    // Safety net only: derived classes must already have closed the device in their own destructor.
    // Must happen here and not in ~DmxUsbCommon(), so stopDevice() still stops the send thread.
    MutexLock lock(this->_open_close_lock);
    this->_blackout_on_close = false;
    this->_closeLocked();
}

bool OpenDmxUsbCommon::closeDevice(bool blackout_on_close) {
    MutexLock lock(this->_open_close_lock);

    this->_blackout_on_close = blackout_on_close;
    return this->_closeLocked();
}

void OpenDmxUsbCommon::setRefreshRate(int frames_per_second) {
    this->_refresh_rate = std::clamp(frames_per_second, MIN_REFRESH, MAX_REFRESH);
}

int OpenDmxUsbCommon::getFrameRate() const {
    return this->_frame_rate;
}

SerialPortSettings OpenDmxUsbCommon::portSettings() const {
    SerialPortSettings settings;
    settings.baud_rate     = DMX_BAUD_RATE;
    settings.two_stop_bits = true;  // DMX512: 8N2
    settings.clear_rts     = true;  // enables the RS-485 line driver
    return settings;
}

// Called by DmxUsbCommon after the port has been opened.
void OpenDmxUsbCommon::startDevice() {
    this->_frame_rate = -1; // never report a value from an earlier connection
    this->_running    = true;

    std::string port_name = this->getOpenDeviceName();
    this->_send_thread = this->_startIoThread(this->_send_thread_control, [this, port_name] {
        this->_sendLoop(port_name);
    });
}

// Called by DmxUsbCommon before the port is closed.
// The send thread sends the blackout frame itself before it exits.
void OpenDmxUsbCommon::stopDevice() {
    this->_running = false;
    this->wakeIoThreads();
    this->_stopIoThread(this->_send_thread, this->_send_thread_control);
}

// Wakes the send thread while it waits for the next frame.
void OpenDmxUsbCommon::wakeIoThreads() {
    std::lock_guard<std::mutex> lock(this->_wait_lock);
    this->_wait_cv.notify_all();
}

// Sends the current frame continuously at the refresh rate: the ENTTEC Open DMX USB has no memory.
void OpenDmxUsbCommon::_sendLoop(std::string port_name) {
    this->onLog(LogLevel::INFO, "starting send thread");

    // A steady frame rate needs timely scheduling
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);

    auto next_frame = std::chrono::steady_clock::now();

    // Frame rate measurement: start times of the frames within FRAME_RATE_WINDOW
    std::deque<std::chrono::steady_clock::time_point> frame_times;
    bool   frame_rate_reported = false;
    int    reported_frame_rate = 0;
    auto   last_report_time    = std::chrono::steady_clock::time_point();

    while (this->_running) {
        auto frame_start = std::chrono::steady_clock::now();

        frame_times.push_back(frame_start);
        while (frame_times.size() > 2 && frame_times.front() < frame_start - FRAME_RATE_WINDOW) {
            frame_times.pop_front();
        }

        if (frame_times.size() >= 2) {
            double seconds    = std::chrono::duration<double>(frame_times.back() - frame_times.front()).count();
            int    frame_rate = (int)std::lround((frame_times.size() - 1) / seconds);

            this->_frame_rate = frame_rate;

            // First value as soon as it can be measured, then only changes, not more often than FRAME_RATE_REPORT_INTERVAL
            if (!frame_rate_reported
                || (frame_rate != reported_frame_rate && frame_start - last_report_time >= FRAME_RATE_REPORT_INTERVAL)) {
                this->onFrameRate(frame_rate);
                frame_rate_reported = true;
                reported_frame_rate = frame_rate;
                last_report_time    = frame_start;
            }
        }

        // Test if the device connection is healthy
        int connection_state = this->_connectionState(port_name);

        if (connection_state != SerialConnectorInterface::ConnectionState::OK) {
            this->_reportConnectionLost(connection_state == SerialConnectorInterface::ConnectionState::MISSING
                                  ? "device disconnected"
                                  : "device connection modified. disconnecting");
            break;
        }

        // Use the latest submitted frame, or repeat the current one
        this->_takeNewFrame();

        if (!this->_sendFrame(this->_currentFrame())) {
            this->_reportConnectionLost(errnoMessage("error writing to device"));
            break;
        }

        // Fixed schedule, so the rate doesn't drift. If a frame took longer than the period,
        // continue from now instead of sending a burst of frames to catch up.
        next_frame += std::chrono::microseconds(1000000 / this->_refresh_rate.load());
        auto now = std::chrono::steady_clock::now();

        if (next_frame < now) {
            next_frame = now;
        }

        std::unique_lock<std::mutex> lock(this->_wait_lock);
        this->_wait_cv.wait_until(lock, next_frame, [this] {
            return !this->_running;
        });
    }

    // Closed normally (not lost): the last frame of the connection
    if (this->_blackout_on_close && !this->_connection_lost) {
        const unsigned char blackout[UNIVERSE_SIZE] = {};
        this->_sendFrame(blackout);
    }

    this->onLog(LogLevel::INFO, "stopping send thread");
}

// One DMX512 frame: break, mark-after-break, start code + channels.
// Returns after the frame has been transmitted (_writeAll waits for it), so the next break can't cut it off.
bool OpenDmxUsbCommon::_sendFrame(const unsigned char *channels) {
    if (!this->_setBreak(true)) {
        return false;
    }
    std::this_thread::sleep_for(BREAK_TIME);

    if (!this->_setBreak(false)) {
        return false;
    }
    std::this_thread::sleep_for(MAB_TIME);

    std::memcpy(this->_dmx_packet.data() + 1, channels, UNIVERSE_SIZE);
    return this->_writeAll(this->_dmx_packet.data(), this->_dmx_packet.size());
}

} // namespace jam::dmx
