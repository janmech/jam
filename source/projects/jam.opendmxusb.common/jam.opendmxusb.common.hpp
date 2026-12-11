#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include "../jam.dmxusb.common/jam.dmxusb.common.hpp"


namespace jam::dmx {

/// Device logic of the ENTTEC Open DMX USB objects (jam.opendmxusb, jam.opendmxusb~).
///
/// The ENTTEC Open DMX USB has no processor and no memory: the serial port is the DMX line itself.
/// This class generates the DMX signal: a send thread transmits the current frame (break,
/// mark-after-break, start code, 512 channels) continuously at the refresh rate, also when
/// nothing changed. The DMX output stops when the device is closed.
///
/// It does not use the Max API: events are reported through the virtual hooks of DmxUsbCommon,
/// which are called from the send thread.
///
/// IMPORTANT: Derived classes must call closeDevice() in their own destructor. The send thread
/// calls the virtual hooks, which must not run while the derived part of the object is being destroyed.
class OpenDmxUsbCommon : public DmxUsbCommon {

    protected:

        // Refresh rate limits (frames per second). A frame with the full universe takes about 23ms,
        // which limits the refresh rate to about 44 frames per second.
        static constexpr int MIN_REFRESH     = 2;
        static constexpr int MAX_REFRESH     = 44;
        static constexpr int DEFAULT_REFRESH = 40;

        OpenDmxUsbCommon();
        ~OpenDmxUsbCommon() override;

        /// Close the port. If blackout_on_close is true, a frame with all channels at 0 is sent first;
        /// otherwise the DMX output just stops. Returns true if a port was open.
        /// Hides DmxUsbCommon::closeDevice().
        bool closeDevice(bool blackout_on_close);

        /// Frames per second, clamped to MIN_REFRESH - MAX_REFRESH. Takes effect with the next frame.
        /// The actual rate can be lower: it is limited by the USB connection (see onFrameRate()).
        void setRefreshRate(int frames_per_second);

        /// The frame rate measured by the send thread (see onFrameRate()), -1 if none yet.
        /// Can be called from any thread.
        int getFrameRate() const;

        // Hooks, called from the send thread. The default implementations do nothing.

        /// The measured frame rate (frames per second, rounded to an integer), averaged over the last second.
        /// Called once when sending starts, then only when the value changes, at most every 50ms.
        virtual void onFrameRate(int frames_per_second) {}

        // DmxUsbCommon: device specific parts of opening and closing

        SerialPortSettings portSettings() const override JAM_REQUIRES(_open_close_lock);
        void startDevice() override JAM_REQUIRES(_open_close_lock);
        void stopDevice() override JAM_REQUIRES(_open_close_lock);
        void wakeIoThreads() override;

    private:

        // DMX512 line format: 250000 baud, 8 data bits, no parity, 2 stop bits
        static constexpr speed_t DMX_BAUD_RATE = 250000;

        // DMX512 timing. Minimums: break 92us, mark-after-break 12us (transmitter).
        // Through the macOS serial driver the actual break is longer (about 1ms), which is still valid.
        static constexpr auto BREAK_TIME = std::chrono::microseconds(200);
        static constexpr auto MAB_TIME   = std::chrono::microseconds(20);

        // Start code for dimmer data (DMX512 null start code)
        static constexpr unsigned char START_CODE = 0x00;

        // Frame rate measurement: averaging window, and minimum time between two onFrameRate() calls
        static constexpr auto FRAME_RATE_WINDOW          = std::chrono::seconds(1);
        static constexpr auto FRAME_RATE_REPORT_INTERVAL = std::chrono::milliseconds(50);

        std::atomic<int> _refresh_rate { DEFAULT_REFRESH };

        // Latest frame rate measured by the send thread, -1 if none yet
        std::atomic<int> _frame_rate { -1 };

        // Parameter of the current close. Only set with _open_close_lock held, before _running is cleared,
        // so the send thread sees the current value when it stops.
        bool _blackout_on_close = false;

        std::thread _send_thread;
        std::shared_ptr<IoThreadControl> _send_thread_control;

        // Lets the send thread wait for the next frame, and be woken up to stop
        std::mutex _wait_lock;
        std::condition_variable _wait_cv;

        // Start code + channels, only used by the send thread
        std::array<unsigned char, UNIVERSE_SIZE + 1> _dmx_packet;

        void _sendLoop(std::string port_name);
        bool _sendFrame(const unsigned char *channels);
};

} // namespace jam::dmx
