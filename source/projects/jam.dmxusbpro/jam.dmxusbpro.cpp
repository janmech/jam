    /// @file
    ///	@ingroup    jam
    ///	@copyright	Copyright 2018 The Min-DevKit Authors. All rights reserved.
    ///	@license	Use of this source code is governed by the MIT License found in the License.md file.

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>
#include "c74_min.h"
#include "../jam.dmxusbpro.common/jam.dmxusbpro.common.hpp"
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_access.hpp"
#include "../jam.helper/attribute_args_helper.hpp"


using namespace c74::min;

class dmxusbpro : public object<dmxusbpro>, public jam::dmx::DmxUsbProCommon
{

protected:

    // Prefix for messages to the Max console
    static constexpr const char *OBJECT_MESSAGE_PREFIX = "jam.dmxusbpro • ";

    // Mirrors of attribute values that are read from the I/O threads
    std::atomic<bool> _verbose{false};
    std::atomic<bool> _out_format_list{true};
    std::atomic<bool> _out_mode_always{false};

    std::atomic<bool> _blackout{false};
    std::mutex _universe_lock;
    unsigned char _dmx_universe[UNIVERSE_SIZE];
    unsigned char _dmx_blackout[UNIVERSE_SIZE];

    std::mutex _enqueue_msg_lock;
    fifo<atoms> _to_max_queue { 1000 };

    // Only accessed from the receive thread
    std::vector<unsigned char> _last_dmx_package;

    void _enqueueMsgToMax(const atoms &msg_to_max) {
        {
            std::lock_guard<std::mutex> lock(this->_enqueue_msg_lock);
            this->_to_max_queue.try_enqueue(msg_to_max);
        }
        this->deliverer_to_max.delay(0);
    }

    bool _dequeueMsgToMax(atoms &msg_data) {
        std::lock_guard<std::mutex> lock(this->_enqueue_msg_lock);
        return this->_to_max_queue.try_dequeue(msg_data);
    }

    void _closeAndNotify() {
        if (this->closeDevice(this->keepsending)) {
            this->_enqueueMsgToMax({ TO_OUTLET_2, 0 });
        }
    }

    // DmxUsbProCommon hooks, called from the I/O threads

    void onWidgetParameters(const std::string &firmware, int break_time, int mab_time, int refresh_rate) override {
        this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "firmware", firmware });
        this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "breaktime", break_time });
        this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "mabtime", mab_time });
        this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "refresh", refresh_rate });
    }

    void onSerialNumber(const std::string &serial_number) override {
        this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "serialnumber", serial_number });
    }

    void onDmxReceived(unsigned char status, const unsigned char *data, std::size_t size) override {
        if (status != 0) {
            this->_enqueueMsgToMax({ TO_MAX_CONSOLE_WARN, "corrupt DMX package received." });
            return;
        }

        bool        out_format_list = this->_out_format_list;
        // data starts with the start code: 'list' only outputs the channels, 'raw' outputs everything
        std::size_t first           = out_format_list ? 1 : 0;

        if (size <= first) {
            return;
        }

        std::vector<unsigned char> current_dmx_package(data + first, data + size);

        if (current_dmx_package == this->_last_dmx_package && !this->_out_mode_always) {
            return;
        }
        this->_last_dmx_package = current_dmx_package;

        atoms response_message;
        response_message.reserve(current_dmx_package.size() * 2 + 1);
        response_message.push_back(TO_OUTLET_1);

        for (std::size_t i = 0; i < current_dmx_package.size(); i++) {
            if (out_format_list) {
                response_message.push_back((int)i + 1);
            }
            response_message.push_back((int)current_dmx_package[i]);
        }
        this->_enqueueMsgToMax(response_message);
    }

    void onConnectionLost(const std::string &reason) override {
        this->_enqueueMsgToMax({ TO_CONNECTION_LOST, reason });
    }

    void onLog(LogLevel level, const std::string &message) override {
        switch (level) {
            case LogLevel::INFO:
                if (this->_verbose) {
                    this->_enqueueMsgToMax({ TO_MAX_CONSOLE, message });
                }
                break;

            case LogLevel::WARNING:
                if (this->_verbose) {
                    this->_enqueueMsgToMax({ TO_MAX_CONSOLE_WARN, message });
                }
                break;

            case LogLevel::ERROR:
                this->_enqueueMsgToMax({ TO_MAX_CONSOLE_ERROR, message });
                break;
        }
    }

public:

    dmxusbpro(const atoms& args = {}) {
        memset(this->_dmx_universe, 0, UNIVERSE_SIZE);
        memset(this->_dmx_blackout, 0, UNIVERSE_SIZE);

        if(!dummy()) {
            this->setConnector(jam::dmx::getSharedSerialConnector());
        }
    }

    ~dmxusbpro() {
        // Must happen here and not in ~DmxUsbProCommon(): the I/O threads call into this object.
        if(!dummy()) {
            this->closeDevice(this->keepsending);
        }
    }

    MIN_DESCRIPTION     { "Connect to the ENTTEC DMX USB Pro interface. Conrol DMX data with lists. <br/><i>The recommended firmware version is 1.44</i>" };

    MIN_TAGS            { "DMX control" };
    MIN_AUTHOR          { "Jan Mech" };
    MIN_RELATED         { "jam.dmxusbpro~, serial"};

    inlet<> input_1    { this, "(anything) Control Messages", "anything" };
    outlet<> output_1   { this, "(list) DMX Output <startcode> <channel> <value>", "list" };
    outlet<> output_2   { this, "(int) State of Connection", "int" };
    outlet<> output_3   { this, "(anything) Connect to umenu" };
    outlet<> output_dumpout   { this, "dumpout"};

    timer<> deliverer_to_max {
        this, MIN_FUNCTION {
            atoms queue_data;

            while (this->_dequeueMsgToMax(queue_data)) {
                if (queue_data.empty()) {
                    continue;
                }

                int   destination = queue_data[0];
                atoms message(queue_data.begin() + 1, queue_data.end());

                switch (destination) {
                    case TO_OUTLET_1:
                        this->output_1.send(message);
                        break;

                    case TO_OUTLET_2:
                        this->output_2.send(message);
                        break;

                    case TO_OUTLET_3:
                        this->output_3.send(message);
                        break;

                    case TO_OUTLET_DUMPOUT:
                        this->output_dumpout.send(message);
                        break;

                    case TO_CONNECTION_LOST:
                        for(std::size_t i = 0; i < message.size(); i++) {
                            cerr << message[i] << endl;
                        }
                        // The I/O threads have stopped. Release the port.
                        if (this->closeDeviceIfLost(this->keepsending)) {
                            this->output_2.send(0);
                        }
                        break;

                    case TO_MAX_CONSOLE:
                        for(std::size_t i = 0; i < message.size(); i++) {
                            cout << message[i] << endl;
                        }
                        break;

                    case TO_MAX_CONSOLE_WARN:
                        for(std::size_t i = 0; i < message.size(); i++) {
                            cwarn << message[i] << endl;
                        }
                        break;

                    case TO_MAX_CONSOLE_ERROR:
                        for(std::size_t i = 0; i < message.size(); i++) {
                            cerr << message[i] << endl;
                        }
                        break;
                }
            }
            return {};
        }
    };

    attribute<bool> verbose {
        this,
        "verbose",
        false,
        title { "Verbose" },
        description { "If set to 0 (default), only serial devices following the ENTTEC USB DMX Pro naming convention will be enabled in a umenu connected to the third outlet. <br /> If set to 1 all serial devices will be enabled and more information about the coinnection state will be printed to the Max console." },
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<bool>(args, &cleaned_args, 1, false);
            this->_verbose = (bool)cleaned_args[0];
            return cleaned_args;
        }},
    };

    attribute<bool> keepsending {
        this, "keepsending", true,
        title { "Keep sending" },
        description { "If set to 0, the device will stop sending DMX data when the connection is closed. If set to 1 (default) the device will continue to send the last received DMX data after the connection has been closed." },
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<bool>(args, &cleaned_args, 1, true);
            return cleaned_args;
        }},
    };

    attribute<int> baudrate {
        this, "baudrate", 56700,
        title {"Device Baud Rate"},
        description{"Set the baud rate for communicating with the interface. Default: 56700"},
        range {9600, 256000},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<int>(args, &cleaned_args, 1, 56700);
                int value = (int)cleaned_args[0];
                value = std::clamp(value, 9600, 256000);
                cleaned_args[0] = value;
                if(this->initialized() && this->isDeviceOpen()) {
                    cerr << "baudrate has changed. closing the connection." << endl;
                    this->_closeAndNotify();
                }
                return cleaned_args;
            }
        }
    };

    attribute<symbol> outformat {
        this, "outformat", "list",
        title { "DMX data output format" },
        description { "DMX data format sent to first outlet. If set to 'list' (default) a list of pairs of <i>DMX Channel</i> and <i>DMX Value</i> will be send out. If set to 'raw' outputs the raw bytes of received DMX data:<br />First byte: Status code. Following Bytes: DMX values.<br />" },
        range {"raw", "list"},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<std::string>(args, &cleaned_args, 1, "list");
                std::string value = cleaned_args[0];
                if(value != "list" && value != "raw") {
                    cleaned_args[0] = "list";
                    value = "list";
                }
                this->_out_format_list = (value == "list");
                return cleaned_args;
            }
        }
    };

    attribute<symbol> outmode {
        this, "outmode", "onchange",
        title { "DMX data output mode" },
        description { "If set to 'onchange' (default) first outlet will only send out DMX data if values have changed. <bvr />If set to 'always' every received DMX package will we sent out the first outlet." },
        range {"onchange", "always"},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<std::string>(args, &cleaned_args, 1, "onchange");
                std::string value = cleaned_args[0];
                if(value != "onchange" && value != "always") {
                    cleaned_args[0] = "onchange";
                    value = "onchange";
                }
                this->_out_mode_always = (value == "always");
                return cleaned_args;
            }
        }

    };

    message<threadsafe::yes> receive {
        this, "receive",
        "Set device to receive DMX messages.<br /><b>Note</b>: Sending a list of DMX values or sending the message deviceserial will set the device into send mode again.",
        MIN_FUNCTION {
            if(!this->requestReceiveMode()) {
                if(this->verbose) {
                    cerr << "Can't set receive mode, not connected." << endl;
                }
            }
            return {};
        }
    };

    message<threadsafe::yes> open {
        this, "open", "Open serial connection to a device.",
        MIN_FUNCTION {
            if (args.size() > 1) {
                cwarn << "extra argument for message 'open'" << endl;
            }

            if (args.size() < 1) {
                cwarn << "missing argument for message 'open'" << endl;
                return {};
            }

            std::string device_name = args[0];

            if(this->verbose) {
                cout << "opening " + device_name << endl;
            }

            switch (this->openDevice(device_name, this->baudrate, this->keepsending)) {
                case OpenResult::OK:
                    break;

                case OpenResult::NO_CONNECTOR:
                    cerr << "jam.dmxdevice.manager not found. Make sure the jam package is installed correctly." << endl;
                    break;

                case OpenResult::NOT_AVAILABLE:
                    cerr << "specified port not available" << endl;
                    break;

                case OpenResult::IN_USE:
                    cerr << "'" << device_name << "' already opened by another instance." << endl;
                    break;

                case OpenResult::FAILED:
                    cerr << "Error opening device" << endl;
                    break;
            }

            // A previously opened device may have been closed, even if opening failed
            this->_enqueueMsgToMax({ TO_OUTLET_2, this->isDeviceOpen() ? 1 : 0 });
            return {};
        }
    };

    message<threadsafe::yes> menu {
        this, "menu", "Get list of connected devices and build menu from it.",
        MIN_FUNCTION {
            if (args.size() > 1) {
                cwarn << "extra argument for message 'menu'" << endl;
            }

            atoms out_atoms;

            this->output_3.send("clear");
            out_atoms.push_back("append");
            out_atoms.push_back("(Select Interface)");
            this->output_3.send(out_atoms);

            std::vector<std::string> device_names = this->getDeviceNames(this->verbose);

            for (auto& device_name : device_names) {
                atoms device_list;
                device_list.push_back("append");
                device_list.push_back(device_name);
                this->output_3.send(device_list);
            }

            return {};
        }
    };

    message<threadsafe::yes> list {
        this, "list", "An even number of integers, indicating pairs of <i>DMX Channel</i> and <i>DMX Value</i>.<br/>Sets the specified channels to the specified values.",
        MIN_FUNCTION {
            if(!this->isDeviceOpen()) {
                return{};
            }

                // Checking argument count
            if(args.empty() || args.size() % 2 != 0) {
                cerr << "Invalid argument count for message list. Expecting pairs of integers (0-255): DMX Channel | DMX Value." << endl;
                return {};
            }

                //Are all arguments integers?
            for(std::size_t i = 0; i < args.size(); i++) {
                if(args[i].type() != message_type::int_argument) {
                    cerr << "Invalid arument type. Expeting list on integers." << endl;
                    return {};
                }
            }

            std::lock_guard<std::mutex> lock(this->_universe_lock);

            for(std::size_t i = 0; i < args.size(); i = i + 2) {
                int dmx_channel = args[i];
                int dmx_val     = args[i + 1];
                dmx_channel = std::min(512, std::max(1, dmx_channel));
                dmx_val     = std::min(255, std::max(0, dmx_val));

                    // setting the channel in the universe
                this->_dmx_universe[dmx_channel - 1] = (unsigned char)dmx_val;
            }

            if(!this->_blackout) {
                this->submitFrame(this->_dmx_universe);
            }

            return {};
        }
    };

    message<threadsafe::yes> devicesettings {
        this, "devicesettings",
        "Read firmware version, breaketime, MAB time and refresh rate from the device and send it out the rightmost outlet.",
        MIN_FUNCTION {
            if(args.size() > 0) {
                cwarn << "extra argument for message 'devicesettings'" << endl;
            }

            if(!this->requestWidgetParameters()) {
                if(this->verbose) {
                    cerr << "Can't get DMX parameters, not connected." << endl;
                }
            }
            return {};
        }
    };

    message<threadsafe::yes> deviceserial {
        this, "deviceserial", "Get the devices serial number.<br/><b>NOTE:</b> If the device is currently outputting DMX data, sending this message will set it back to send mode",
        MIN_FUNCTION {
            if(args.size() > 0) {
                cwarn << "extra argument for message 'deviceserial'" << endl;
            }

            if(!this->requestSerialNumber()) {
                if(this->verbose) {
                    cerr << "Can't get serial number, not connected." << endl;
                }
            }
            return {};
        }

    };

    message<threadsafe::yes> close {
        this, "close", "Close the device connection. If <i>keepsending</i> is 0: Stop sending DMX data.",
        MIN_FUNCTION {
            if (args.size() > 1) {
                cwarn << "extra argument for message 'close'" << endl;
                return {};
            }

            this->_closeAndNotify();
            return{};
        }
    };

    message<threadsafe::yes> blackout {
        this, "blackout", "Set all DMX channels temporarily to 0.",
        MIN_FUNCTION {
            if(!this->isDeviceOpen()) {
                if(this->verbose) {
                    cerr << "Cannot set blackout, not connected" << endl;
                }

                return {};
            }

            if (args.size() > 1) {
                cwarn << "extra argument for message 'blackout'" << endl;
                return {};
            }

            if(args.empty() || args[0].type() != message_type::int_argument) {
                cerr << "Invalid argument type for message 'blackout. Expected a boolean" << endl;
                return {};
            }

            std::lock_guard<std::mutex> lock(this->_universe_lock);

            this->_blackout = !(((int)args[0]) == 0);

            if(this->_blackout) {
                this->submitFrame(this->_dmx_blackout);
            } else {
                this->submitFrame(this->_dmx_universe);
            }

            return{};
        }
    };
};


MIN_EXTERNAL(dmxusbpro);
