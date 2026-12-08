#pragma once

#include <string>
#include <termios.h> // speed_t
#include <vector>


// Common definitions for jam.dmxusbpro and jam.dmxusbpro~
#define SERIAL_IN_BUFF_SIZE                  700
#define MSG_START_CONDITION                  0x7E
#define MSG_END_CONDITION                    0xE7
#define MSG_LABEL_GET_WIDGET_PARAMETRES      0x03
#define MSG_LABEL_SET_WIDGET_PARAMETRES      0x04
#define MSG_LABEL_RECEIVED_DMX_PACKET        0x05
#define MSG_LABEL_SEND_DMX_PACKET            0x06
#define MSG_LABEL_RECEIVE_DMX                0x08
#define MSG_LABEL_RECEIVED_DMX_PACKET_CHANGE 0X09
#define MSG_LABEL_GET_WIDGET_SERIAL_NUMBER   0x0A
#define TO_OUTLET_1                          0x00
#define TO_OUTLET_2                          0x01
#define TO_OUTLET_3                          0x02
#define TO_OUTLET_DUMPOUT                    0x03
#define TO_MAX_CONSOLE_WARN                  0xFE
#define TO_MAX_CONSOLE                       0xFF
#define RESPONSE_TIMEOUT                     250

// TODO: this should be in namespace jam::dmx

/// Abstract interface to the serial connection registry.
///
/// The only implementation (ConnectorImpl) lives in the jam.dmxusbpro.manager extension.
/// The externals obtain a Connector* from the manager via typedmess(..., "get_connector")
/// and only ever call through this interface. Because all methods are virtual, every call
/// is dispatched through the vtable of the manager's instance into the manager's own code,
/// so the externals don't need to link the implementation (or IOKit/CoreFoundation).
///
/// ABI note: the externals and the manager must agree on the order of the virtual methods.
/// Only append new methods at the end, and rebuild all three binaries after changing this file.
class Connector {

    public:

        enum ConnectionState {
            OK,
            MISSING,
            MODIFIED
        };

        Connector(const Connector&) = delete;
        Connector& operator=(const Connector&) = delete;

        virtual bool deviceExists(std::string port_name) = 0;
        virtual std::vector<std::string> getDeviceNames(bool verbose, bool reload = false) = 0;
        virtual int openSerialPort(std::string port_name, speed_t baud_rate) = 0;
        virtual int closeSerialPort(std::string port_name) = 0;
        virtual int getFd(std::string port_name) = 0;
        virtual bool isConnected(std::string port_name) = 0;
        virtual int connectionState(std::string port_name) = 0;

    protected:
        Connector() = default;

        // The instance is owned by the manager and must never be deleted through this interface.
        virtual ~Connector() = default;
};
