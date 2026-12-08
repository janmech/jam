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
#include "../jam.dmxusbpro.connector/jam.dmxusbpro.serial_connector_interface.hpp"


namespace jam::dmx {

/// Device logic shared by jam.dmxusbpro and jam.dmxusbpro~.
///
/// Owns the serial connection to an ENTTEC DMX USB Pro, the send and receive threads,
/// the response parser and the outgoing DMX frame. It does not use the Max API: events
/// from the device are reported through the virtual hooks below, which are called from
/// the I/O threads. Implementations must forward them to Max in a thread-safe way
/// (e.g. via a fifo drained by a timer on the main thread).
///
/// IMPORTANT: Derived classes must call closeDevice() in their own destructor. The I/O
/// threads call the virtual hooks, which must not run while the derived part of the
/// object is being destroyed.
class DmxUsbProCommon {

    public:

        static constexpr std::size_t UNIVERSE_SIZE = 512;

        enum class OpenResult {
            OK,
            NO_CONNECTOR,   // jam.dmxusbpro.manager is not loaded
            NOT_AVAILABLE,  // port doesn't exist
            IN_USE,         // port is opened by another instance
            FAILED          // port couldn't be opened or configured
        };

        enum class LogLevel {
            INFO,
            WARNING,
            ERROR
        };

        DmxUsbProCommon(const DmxUsbProCommon&) = delete;
        DmxUsbProCommon& operator=(const DmxUsbProCommon&) = delete;

    protected:

        DmxUsbProCommon();
        virtual ~DmxUsbProCommon();

        /// Set the connector shared by all instances. Call once from the constructor of the derived class.
        void setConnector(SerialConnectorInterface *connector);
        bool hasConnector() const;

        // Device management. Call from Max threads (main or scheduler), never from the audio thread.

        std::vector<std::string> getDeviceNames(bool verbose);

        /// Open a port. Closes a previously opened port first, using keep_sending for it.
        OpenResult openDevice(const std::string &port_name, int baud_rate, bool keep_sending);

        /// Close the port. If keep_sending is false, the device stops sending DMX.
        /// Returns true if a port was open.
        bool closeDevice(bool keep_sending);

        /// Close the port only if its connection was lost. Use this to react to onConnectionLost(),
        /// so a stale notification can't close a connection that was opened again in the meantime.
        /// Returns true if a port was closed.
        bool closeDeviceIfLost(bool keep_sending);

        bool isDeviceOpen() const;
        std::string getOpenDeviceName() const;

        // Requests to the device. Return false if no device is open.

        bool requestWidgetParameters();
        bool requestSerialNumber();
        bool requestReceiveMode();

        /// Set the DMX values to send. Only the latest frame is sent; frames submitted faster than
        /// the device can take them are skipped. Real-time safe: may be called from the audio thread.
        /// Frames submitted while no device is open are sent once a device is opened.
        void submitFrame(const unsigned char (&universe)[UNIVERSE_SIZE]);

        // Hooks, called from the I/O threads. The default implementations do nothing.

        virtual void onWidgetParameters(const std::string &firmware, int break_time, int mab_time, int refresh_rate) {}
        virtual void onSerialNumber(const std::string &serial_number) {}

        /// DMX data received in receive mode. data starts with the DMX start code, followed by the channel values.
        virtual void onDmxReceived(unsigned char status, const unsigned char *data, std::size_t size) {}

        /// The connection failed (device unplugged, I/O error, ...). The I/O threads have stopped.
        /// The derived class should call closeDeviceIfLost() from a Max thread (not from within this hook).
        virtual void onConnectionLost(const std::string &reason) {}

        virtual void onLog(LogLevel level, const std::string &message) {}

    private:

        enum class ParseState {
            WAIT_START,
            LABEL,
            LENGTH_LSB,
            LENGTH_MSB,
            DATA,
            END
        };

        SerialConnectorInterface *_connector = nullptr;

        // Lifecycle: serializes openDevice() and closeDevice()
        std::mutex _lifecycle_lock;
        std::atomic<bool> _is_open { false };
        std::atomic<bool> _running { false };
        std::atomic<bool> _connection_lost { false };
        std::thread _send_thread;
        std::thread _receive_thread;
        int _fd = -1;
        mutable std::mutex _port_name_lock;
        std::string _port_name;

        // Control messages to the device (requests, receive mode)
        std::mutex _control_queue_lock;
        std::condition_variable _control_queue_cv;
        std::deque<std::vector<unsigned char> > _control_queue;

        // Outgoing DMX frame: lock-free triple buffer.
        // The writer owns _frames[_frame_back], the send thread owns _frames[_frame_front],
        // _frame_middle holds the index of the third buffer plus a flag for "new frame available".
        std::array<std::array<unsigned char, UNIVERSE_SIZE>, 3> _frames;
        std::mutex _frame_writer_lock; // only contended if several threads submit frames
        int _frame_back = 0;
        std::atomic<int> _frame_middle { 1 };
        int _frame_front = 2;
        std::array<unsigned char, UNIVERSE_SIZE + 6> _send_dmx_packet;

        // Response parser, only used by the receive thread
        ParseState _parse_state = ParseState::WAIT_START;
        unsigned char _response_label = 0;
        std::size_t _response_length = 0;
        std::vector<unsigned char> _response_data;
        std::chrono::steady_clock::time_point _response_start;

        bool _closeLocked(bool keep_sending);
        bool _pushControlMessage(std::vector<unsigned char> message);
        void _discardPendingFrame();
        bool _sendPendingFrame();
        bool _writeAll(const unsigned char *data, std::size_t size);
        void _reportConnectionLost(const std::string &reason);
        void _sendLoop();
        void _receiveLoop(std::string port_name);
        void _resetParser();
        void _checkParserTimeout();
        void _parseBytes(const unsigned char *bytes, std::size_t count);
        void _dispatchResponse();
};

} // namespace jam::dmx
