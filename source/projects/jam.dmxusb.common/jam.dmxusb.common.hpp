#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <sys/types.h>
#include <thread>
#include <vector>
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_interface.hpp"
#include "../jam.helper/thread_safety.hpp"


namespace jam::dmx {

/// Device logic shared by all ENTTEC DMX USB objects (jam.dmxusbpro, jam.dmxusbpro~, jam.opendmxusb, jam.opendmxusb~).
///
/// Owns the serial port of a DMX interface: opening and closing it through the shared
/// SerialConnectorInterface, the port state, the outgoing DMX frame and the detection of a
/// lost connection. Device specific behaviour is added by derived classes through
/// portSettings(), startDevice() and stopDevice() (see DmxUsbProCommon, OpenDmxUsbCommon).
///
/// It does not use the Max API: events are reported through the virtual hooks. Implementations
/// must forward them to Max in a thread-safe way (e.g. via a fifo drained by a timer on the main thread).
///
/// IMPORTANT: Derived classes must close the device in their own destructor, so no hook
/// runs while the derived part of the object is being destroyed.
class DmxUsbCommon {

    public:

        static constexpr std::size_t UNIVERSE_SIZE = 512;

        enum class OpenResult {
            OK,
            NO_CONNECTOR,   // jam.dmxdevice.manager is not loaded
            NOT_AVAILABLE,  // port doesn't exist
            IN_USE,         // port is opened by another instance
            FAILED          // port couldn't be opened or configured
        };

        enum class LogLevel {
            INFO,
            WARNING,
            ERROR
        };

        DmxUsbCommon(const DmxUsbCommon&) = delete;
        DmxUsbCommon& operator=(const DmxUsbCommon&) = delete;

    protected:

        // Destinations of messages the Max objects queue for delivery on the Max thread
        // (first atom of a queued message). Shared by all objects.
        static constexpr int TO_OUTLET_1          = 0x00;
        static constexpr int TO_OUTLET_2          = 0x01;
        static constexpr int TO_OUTLET_DUMPOUT    = 0x03;
        static constexpr int TO_CONNECTION_LOST   = 0xFC;
        static constexpr int TO_MAX_CONSOLE_ERROR = 0xFD;
        static constexpr int TO_MAX_CONSOLE_WARN  = 0xFE;
        static constexpr int TO_MAX_CONSOLE       = 0xFF;

        explicit DmxUsbCommon(DeviceType device_type);
        virtual ~DmxUsbCommon();

        /// Set the connector shared by all instances. Call once from the constructor of the derived class.
        void setConnector(SerialConnectorInterface *connector);
        bool hasConnector() const;

        // Device management. Call from Max threads (main or scheduler), never from the audio thread.

        std::vector<std::string> getDeviceNames(bool verbose);

        /// Open a port with portSettings(). Closes a previously opened port first.
        OpenResult openDevice(const std::string &port_name);

        /// Close the port. Returns true if a port was open.
        bool closeDevice();

        /// Close the port only if its connection was lost. Use this to react to onConnectionLost(),
        /// so a stale notification can't close a connection that was opened again in the meantime.
        /// Returns true if a port was closed.
        bool closeDeviceIfLost();

        bool isDeviceOpen() const;
        std::string getOpenDeviceName() const;

        /// Set the DMX values to send. Only the latest frame is sent; frames submitted faster than
        /// the device can take them are skipped. Real-time safe: may be called from the audio thread.
        /// Frames submitted while no device is open are sent once a device is opened.
        void submitFrame(const unsigned char (&universe)[UNIVERSE_SIZE]);

        // Device specific parts of opening and closing, implemented by the derived classes.
        // They are called with _open_close_lock held (JAM_REQUIRES: checked by the compiler).

        /// How the serial port is configured when it is opened.
        virtual SerialPortSettings portSettings() const JAM_REQUIRES(_open_close_lock) = 0;

        /// Called after the port has been opened (e.g. to start I/O threads with _startIoThread()).
        virtual void startDevice() JAM_REQUIRES(_open_close_lock) {}

        /// Called before the port is closed: stop the I/O threads with _stopIoThread().
        /// Only the I/O threads talk to the device: they send the last data themselves before they exit.
        virtual void stopDevice() JAM_REQUIRES(_open_close_lock) {}

        /// Called when the I/O threads must stop (connection lost). Wakes threads that are waiting.
        virtual void wakeIoThreads() {}

        // Hooks. The default implementations do nothing.

        /// The connection failed (device unplugged, I/O error, ...). The I/O threads stop.
        /// The derived class should call closeDeviceIfLost() from a Max thread (not from within this hook).
        virtual void onConnectionLost(const std::string &reason) {}

        virtual void onLog(LogLevel level, const std::string &message) {}

        // For derived classes

        /// Open and close the port, with _open_close_lock held.
        OpenResult _openLocked(const std::string &port_name) JAM_REQUIRES(_open_close_lock);
        bool _closeLocked() JAM_REQUIRES(_open_close_lock);
        bool _closeIfLostLocked() JAM_REQUIRES(_open_close_lock);

        /// Outgoing frame, for the send thread: _takeNewFrame() takes the latest submitted frame
        /// (returns false if there is none), _currentFrame() is the frame taken last.
        /// Only call from the send thread. _discardPendingFrame() can also be called from stopDevice().
        bool _takeNewFrame();
        const unsigned char *_currentFrame() const;
        void _discardPendingFrame();

        // I/O threads. A device can stop accepting data at the USB level; the driver call then never
        // returns. So the object never waits for an I/O thread without a time limit: a thread stuck in
        // the driver is abandoned and releases the port itself when the driver call returns
        // (e.g. after the device is unplugged). See IoThreadControl.

        /// State shared by the object and one I/O thread (defined in the .cpp).
        struct IoThreadControl;

        /// Start an I/O thread that runs loop(). Creates control.
        std::thread _startIoThread(std::shared_ptr<IoThreadControl> &control, std::function<void()> loop);

        /// Wait until an I/O thread has finished (_running must already be false), at most
        /// IO_THREAD_STOP_TIMEOUT. A thread that is still stuck in the driver then is abandoned.
        /// Returns false if the thread was abandoned. Only call from stopDevice().
        bool _stopIoThread(std::thread &thread, std::shared_ptr<IoThreadControl> &control) JAM_REQUIRES(_open_close_lock);

        /// Write to the port and wait until the data has been transmitted. Call from an I/O thread.
        bool _writeAll(const unsigned char *data, std::size_t size);

        /// Read from the port (returns after at most VTIME). Call from an I/O thread.
        ssize_t _readSome(unsigned char *data, std::size_t size);

        /// Set or clear the break condition on the line. Call from an I/O thread.
        bool _setBreak(bool on);

        /// Connection health of the port (SerialConnectorInterface::ConnectionState). Call from an I/O thread.
        int _connectionState(const std::string &port_name);

        /// Report a lost connection from an I/O thread (only the first report counts).
        void _reportConnectionLost(const std::string &reason);

        static std::string errnoMessage(const std::string &prefix);

        SerialConnectorInterface *_connector = nullptr;

        // Serializes opening and closing the device
        Mutex _open_close_lock;

        // File descriptor of the open port, -1 if closed. Set before startDevice(), reset after stopDevice().
        int _fd = -1;

        // I/O threads keep running while true
        std::atomic<bool> _running { false };
        std::atomic<bool> _connection_lost { false };

    private:

        // Maximum time stopDevice() waits for an I/O thread before abandoning it
        static constexpr auto IO_THREAD_STOP_TIMEOUT = std::chrono::seconds(1);

        // Initial size of the buffer an I/O thread passes to the driver
        static constexpr std::size_t IO_BUFFER_SIZE = 1024;

        // Thrown in an I/O thread when it returns from the driver after it was abandoned:
        // unwinds the thread without touching the object, which may be gone.
        struct IoThreadAbandoned {};

        // Closes the port when the last abandoned I/O thread finishes (defined in the .cpp)
        class PortCloser;

        // Control of the current thread, nullptr if it isn't an I/O thread
        static thread_local IoThreadControl *_current_io_thread_control;

        // Mark the current I/O thread as waiting in the driver, and back.
        // _leaveDriver() throws IoThreadAbandoned if the thread was abandoned meanwhile.
        static void _enterDriver(IoThreadControl *control);
        static void _leaveDriver(IoThreadControl *control);

        // Write everything and wait until it has been transmitted. Static: may still run after the object is gone.
        static bool _writeAndDrain(int fd, const unsigned char *data, std::size_t size);

        // Port closer and abandon flag of the current close
        std::shared_ptr<PortCloser> _port_closer JAM_GUARDED_BY(_open_close_lock);
        bool _io_thread_abandoned JAM_GUARDED_BY(_open_close_lock) = false;

        const DeviceType _device_type;
        std::atomic<bool> _is_open { false };
        mutable std::mutex _port_name_lock;
        std::string _port_name;

        // Outgoing DMX frame: lock-free triple buffer.
        // The three buffers keep their place in _frames; their roles move between them. Each slot holds the
        // index of the buffer that currently has that role. Slots are swapped atomically instead of copying frames:
        // - writing slot: buffer filled by submitFrame(), only used by the writer
        // - ready slot:   latest complete frame, handed over between writer and send thread.
        //                 Also carries the "new frame" flag: index (FRAME_INDEX_MASK) + FRAME_NEW_FLAG
        // - sending slot: buffer the send thread transmits, only used by the send thread
        static constexpr int FRAME_INDEX_MASK = 0x3;   // _frames_ready_slot bits 0-1: buffer index
        static constexpr int FRAME_NEW_FLAG   = 0x4;   // _frames_ready_slot bit 2: "new frame" flag
        std::array<std::array<unsigned char, UNIVERSE_SIZE>, 3> _frames;
        std::mutex _frames_writer_lock; // only contended if several threads submit frames
        int _frames_writing_slot = 0;
        std::atomic<int> _frames_ready_slot { 1 };
        int _frames_sending_slot = 2;
};

} // namespace jam::dmx
