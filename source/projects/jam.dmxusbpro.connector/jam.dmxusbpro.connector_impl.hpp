#pragma once

#include <algorithm>
#include <cstdint>
#include <CoreFoundation/CFString.h>
#include <CoreFoundation/CoreFoundation.h>
#include <errno.h> // Error integer and strerror() function
#include <fcntl.h>
#include <iostream>
#include <IOKit/IOBSD.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/serial/ioss.h>
#include <IOKit/serial/IOSerialKeys.h>
#include <mutex>
#include <regex>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>
#include "jam.dmxusbpro.connector.hpp"


/// Concrete Connector. Only compiled into the jam.dmxusbpro.manager extension.
class ConnectorImpl final : public Connector {

    typedef struct {
        termios options;
        int fid;
    } connection_t;

    typedef std::unordered_map<std::string, connection_t> connection_map_t;

    public:

        static ConnectorImpl & get() {
            static ConnectorImpl instance;

            return instance;
        }

        std::mutex       connections_lock;

        void loadDevices();
        std::vector<std::string>&getDevicePaths();

        bool deviceExists(std::string port_name) override;
        std::vector<std::string> getDeviceNames(bool verbose, bool reload = false) override;
        int openSerialPort(std::string port_name, speed_t baud_rate) override;
        int closeSerialPort(std::string port_name) override;
        int getFd(std::string port_name) override;
        bool isConnected(std::string port_name) override;
        int connectionState(std::string port_name) override;

    private:
        ConnectorImpl() {};

        std::vector<std::string> m_device_paths;
        connection_map_t _connections;
        kern_return_t _findModems(io_iterator_t *matchingServices);
        kern_return_t _getModemPaths(io_iterator_t serialPortIterator, std::vector<std::string>& path_map);
        void _addConnection(std::string port_name, termios options, int file_descriptor);
        void _removeConenction(std::string port_name);
        void _getSerialOptions(std::string port_name, termios &serial_options);
};
