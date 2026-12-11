#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "../jam.dmxusb.common/jam.dmxusb.common.hpp"


namespace jam::dmx {

/// Device logic shared by jam.dmxusbpro and jam.dmxusbpro~ (DMX USB Pro only).
///
/// Adds to DmxUsbCommon (port handling shared with the ENTTEC Open DMX USB): the ENTTEC API
/// protocol, the send and receive threads, the response parser and the outgoing DMX frame.
/// It does not use the Max API: events from the device are reported through the virtual hooks
/// below, which are called from the I/O threads. Implementations must forward them to Max in a
/// thread-safe way (e.g. via a fifo drained by a timer on the main thread).
///
/// IMPORTANT: Derived classes must call closeDevice() in their own destructor. The I/O
/// threads call the virtual hooks, which must not run while the derived part of the
/// object is being destroyed.
class DmxUsbProCommon : public DmxUsbCommon {

    protected:

        // Message destination only used by jam.dmxusbpro and jam.dmxusbpro~ (see DmxUsbCommon for the shared ones)
        static constexpr int TO_OUTLET_3 = 0x02;

        DmxUsbProCommon();
        ~DmxUsbProCommon() override;

        // Device management. Call from Max threads (main or scheduler), never from the audio thread.
        // These hide DmxUsbCommon::openDevice() / closeDevice() / closeDeviceIfLost(), which have no
        // baud rate / keep_sending.

        /// Open a port. Closes a previously opened port first, using keep_sending for it.
        OpenResult openDevice(const std::string &port_name, int baud_rate, bool keep_sending);

        /// Close the port. If keep_sending is false, the device stops sending DMX.
        /// Returns true if a port was open.
        bool closeDevice(bool keep_sending);

        /// Close the port only if its connection was lost (see DmxUsbCommon::closeDeviceIfLost()).
        bool closeDeviceIfLost(bool keep_sending);

        // Requests to the device. Return false if no device is open.

        bool requestWidgetParameters();
        bool requestSerialNumber();
        bool requestReceiveMode();

        // Hooks, called from the I/O threads. The default implementations do nothing.
        // (onConnectionLost() and onLog() are inherited from DmxUsbCommon.)

        virtual void onWidgetParameters(const std::string &firmware, int break_time, int mab_time, int refresh_rate) {}
        virtual void onSerialNumber(const std::string &serial_number) {}

        /// DMX data received in receive mode. data starts with the DMX start code, followed by the channel values.
        virtual void onDmxReceived(unsigned char status, const unsigned char *data, std::size_t size) {}

        // DmxUsbCommon: device specific parts of opening and closing

        SerialPortSettings portSettings() const override JAM_REQUIRES(_open_close_lock);
        void startDevice() override JAM_REQUIRES(_open_close_lock);
        void stopDevice() override JAM_REQUIRES(_open_close_lock);
        void wakeIoThreads() override;

    private:

        // ENTTEC DMX USB Pro API: message format
        // start (0x7E) | label | data length LSB | data length MSB | data | end (0xE7)
        static constexpr unsigned char MSG_START_CONDITION                  = 0x7E;
        static constexpr unsigned char MSG_END_CONDITION                    = 0xE7;
        static constexpr unsigned char MSG_LABEL_GET_WIDGET_PARAMETRES      = 0x03;
        static constexpr unsigned char MSG_LABEL_SET_WIDGET_PARAMETRES      = 0x04;
        static constexpr unsigned char MSG_LABEL_RECEIVED_DMX_PACKET        = 0x05;
        static constexpr unsigned char MSG_LABEL_SEND_DMX_PACKET            = 0x06;
        static constexpr unsigned char MSG_LABEL_RECEIVE_DMX                = 0x08;
        static constexpr unsigned char MSG_LABEL_RECEIVED_DMX_PACKET_CHANGE = 0x09;
        static constexpr unsigned char MSG_LABEL_GET_WIDGET_SERIAL_NUMBER   = 0x0A;

        // Size of the receive thread's read buffer
        static constexpr std::size_t SERIAL_IN_BUFF_SIZE = 700;

        // A response that isn't received completely within this time (ms) is discarded
        static constexpr int RESPONSE_TIMEOUT = 250;

        // Largest response we accept: received DMX packet = status byte + start code + 512 channels
        static constexpr std::size_t MAX_RESPONSE_DATA_SIZE = 600;

        // The send thread checks for new frames at least this often.
        // Frames are not signalled, because submitFrame() must not block the audio thread.
        static constexpr auto SEND_POLL_INTERVAL = std::chrono::milliseconds(5);

        // Guard against unbounded growth if requests are sent faster than they can be written
        static constexpr std::size_t MAX_CONTROL_QUEUE_SIZE = 32;

        enum class ParseState {
            WAIT_START,
            LABEL,
            LENGTH_LSB,
            LENGTH_MSB,
            DATA,
            END
        };

        // Parameters of the current open / close. _keep_sending is only set with _open_close_lock held,
        // before _running is cleared, so the send thread sees the current value when it stops.
        speed_t _baud_rate JAM_GUARDED_BY(_open_close_lock) = 57600;
        bool _keep_sending = true;

        std::thread _send_thread;
        std::thread _receive_thread;
        std::shared_ptr<IoThreadControl> _send_thread_control;
        std::shared_ptr<IoThreadControl> _receive_thread_control;

        // Control messages to the device (requests, receive mode)
        std::mutex _control_queue_lock;
        std::condition_variable _control_queue_cv;
        std::deque<std::vector<unsigned char> > _control_queue;

        // API packet around the outgoing frame: header (4) + start code + channels + end
        std::array<unsigned char, UNIVERSE_SIZE + 6> _send_dmx_packet;

        // Response parser, only used by the receive thread
        ParseState _parse_state = ParseState::WAIT_START;
        unsigned char _response_label = 0;
        std::size_t _response_length = 0;
        std::vector<unsigned char> _response_data;
        std::chrono::steady_clock::time_point _response_start;

        bool _pushControlMessage(std::vector<unsigned char> message);
        bool _sendPendingFrame();
        void _sendLoop();
        void _receiveLoop(std::string port_name);
        void _resetParser();
        void _checkParserTimeout();
        void _parseBytes(const unsigned char *bytes, std::size_t count);
        void _dispatchResponse();
};

} // namespace jam::dmx
