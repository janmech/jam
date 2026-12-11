#pragma once

#include <string>
#include <termios.h>
#include <vector>


namespace jam::dmx {

/// The DMX interfaces supported by the jam objects.
enum class DeviceType {
    DMX_USB_PRO,    // ENTTEC DMX USB Pro (jam.dmxusbpro, jam.dmxusbpro~)
    OPEN_DMX_USB    // ENTTEC Open DMX USB (jam.opendmxusb, jam.opendmxusb~)
};

/// How a serial port is configured when it is opened.
struct SerialPortSettings {
    speed_t baud_rate;
    bool two_stop_bits = false; // 8N2 instead of 8N1 (ENTTEC Open DMX USB: DMX512 line format)
    bool clear_rts     = false; // clear RTS after opening (enables the RS-485 driver of many Open DMX adapters)
};

/// Abstract interface to the serial connector: opens, configures and closes the serial ports,
/// and keeps track of which ports are open. One instance is shared by all DMX objects of the package
/// (whatever the device type), so a port can't be opened by two objects at the same time.
///
/// The only implementation (SerialConnector) lives in the jam.dmxdevice.manager extension.
/// The externals obtain a SerialConnectorInterface* from the manager via typedmess(..., "get_connector")
/// and only ever call through this interface. Because all methods are virtual, every call
/// is dispatched through the vtable of the manager's instance into the manager's own code,
/// so the externals don't need to link the implementation (or IOKit/CoreFoundation).
///
/// ABI note: the externals and the manager must agree on the order of the virtual methods.
/// Only append new methods at the end, and rebuild all binaries (manager and externals) after changing this file.
class SerialConnectorInterface {

    public:

        enum ConnectionState {
            OK,
            MISSING,
            MODIFIED
        };

        SerialConnectorInterface(const SerialConnectorInterface&) = delete;
        SerialConnectorInterface& operator=(const SerialConnectorInterface&) = delete;

        virtual bool deviceExists(std::string port_name) = 0;
        /// Names of the available serial devices. Unless verbose is set, devices that don't match the
        /// device type are put in parentheses (shown greyed out in a umenu):
        /// DMX_USB_PRO: names not matching usbserial-EN<digits>
        /// OPEN_DMX_USB: names not starting with usbserial- or starting with usbserial-EN
        virtual std::vector<std::string> getDeviceNames(DeviceType device_type, bool verbose, bool reload = false) = 0;
        virtual int openSerialPort(std::string port_name, const SerialPortSettings &settings) = 0;
        virtual int closeSerialPort(std::string port_name) = 0;
        virtual int getFd(std::string port_name) = 0;
        virtual bool isConnected(std::string port_name) = 0;
        virtual int connectionState(std::string port_name) = 0;

    protected:
        SerialConnectorInterface() = default;

        // The instance is owned by the manager and must never be deleted through this interface.
        virtual ~SerialConnectorInterface() = default;
};

} // namespace jam::dmx
