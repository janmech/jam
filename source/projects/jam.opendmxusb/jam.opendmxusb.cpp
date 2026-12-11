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
#include "../jam.opendmxusb.common/jam.opendmxusb.common.hpp"
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_access.hpp"
#include "../jam.helper/attribute_args_helper.hpp"


using namespace c74::min;

class opendmxusb : public object<opendmxusb>, public jam::dmx::OpenDmxUsbCommon
{

protected:

    // Prefix for messages to the Max console
    static constexpr const char *OBJECT_MESSAGE_PREFIX = "jam.opendmxusb • ";

    // Mirror of the verbose attribute, for reading from non-Max threads
    std::atomic<bool> _verbose{false};

    std::atomic<bool> _blackout{false};
    std::mutex _universe_lock;
    unsigned char _dmx_universe[UNIVERSE_SIZE];
    unsigned char _dmx_blackout[UNIVERSE_SIZE];

    std::mutex _enqueue_msg_lock;
    fifo<atoms> _to_max_queue { 1000 };

    /// Queue a message for delivery on the Max thread. Can be called from any thread.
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
        if (this->closeDevice(this->blackoutonclose)) {
            this->_enqueueMsgToMax({ TO_OUTLET_1, 0 });
        }
    }

    // OpenDmxUsbCommon hooks, called from the send thread

    void onConnectionLost(const std::string &reason) override {
        this->_enqueueMsgToMax({ TO_CONNECTION_LOST, reason });
    }

    void onFrameRate(int frames_per_second) override {
        if (this->_verbose) {
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "fps", frames_per_second });
        }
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

    opendmxusb(const atoms& args = {}) {
        memset(this->_dmx_universe, 0, UNIVERSE_SIZE);
        memset(this->_dmx_blackout, 0, UNIVERSE_SIZE);

        if(!dummy()) {
            this->setConnector(jam::dmx::getSharedSerialConnector());
        }
    }

    ~opendmxusb() {
        // Must happen here and not in ~OpenDmxUsbCommon(): the send thread calls into this object.
        if(!dummy()) {
            this->closeDevice(this->blackoutonclose);
        }
    }

    MIN_DESCRIPTION     { "Connect to the ENTTEC Open DMX USB interface. Control DMX data with lists." };

    MIN_TAGS            { "DMX control" };
    MIN_AUTHOR          { "Jan Mech" };
    MIN_RELATED         { "jam.dmxusbpro, jam.dmxusbpro~, jam.opendmxusb~, serial" };

    inlet<> input_1           { this, "(anything) Control Messages", "anything" };
    outlet<> output_1         { this, "(int) State of Connection", "int" };
    outlet<> output_2         { this, "(anything) Connect to umenu" };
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

                    case TO_OUTLET_DUMPOUT:
                        this->output_dumpout.send(message);
                        break;

                    case TO_CONNECTION_LOST:
                        for(std::size_t i = 0; i < message.size(); i++) {
                            cerr << message[i] << endl;
                        }
                        // The send thread has stopped. Release the port.
                        if (this->closeDeviceIfLost()) {
                            this->output_1.send(0);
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
        description { "If set to 0 (default), only serial devices that can be an ENTTEC Open DMX USB will be enabled in a umenu connected to the second outlet. <br />If set to 1, all serial devices will be enabled, the actual frame rate will be sent out of the rightmost outlet (fps <i>value</i>) and more information about the connection state will be printed to the Max console." },
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<bool>(args, &cleaned_args, 1, false);
            bool was_verbose = this->_verbose.exchange((bool)cleaned_args[0]);

            // Switched on while sending: report the current frame rate, which otherwise is only sent when it changes
            if (!was_verbose && this->_verbose && this->isDeviceOpen()) {
                int frame_rate = this->getFrameRate();

                if (frame_rate >= 0) {
                    this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "fps", frame_rate });
                }
            }

            return cleaned_args;
        }},
    };

    attribute<int> refresh {
        this, "refresh", DEFAULT_REFRESH,
        title { "Refresh Rate (fps)" },
        description { "Number of DMX frames sent per second (2-44). Default: 40<br />This is a target value, real world values may be lower. When using @verbose 1 the actual frame rate is sent out of the rightmost outlet." },
        range { MIN_REFRESH, MAX_REFRESH },
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<int>(args, &cleaned_args, 1, DEFAULT_REFRESH);
            cleaned_args[0] = std::clamp((int)cleaned_args[0], (int)MIN_REFRESH, (int)MAX_REFRESH);
            this->setRefreshRate(cleaned_args[0]);
            return cleaned_args;
        }},
    };

    attribute<bool> blackoutonclose {
        this, "blackoutonclose", false,
        title { "Blackout on close" },
        description { "If set to 0 (default), the DMX output just stops when the connection is closed; what the devices do then depends on the devices. If set to 1, a frame with all channels at 0 is sent before the connection is closed." },
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<bool>(args, &cleaned_args, 1, false);
            return cleaned_args;
        }},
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

            switch (this->openDevice(device_name)) {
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
            this->_enqueueMsgToMax({ TO_OUTLET_1, this->isDeviceOpen() ? 1 : 0 });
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

            this->output_2.send("clear");
            out_atoms.push_back("append");
            out_atoms.push_back("(Select Interface)");
            this->output_2.send(out_atoms);

            std::vector<std::string> device_names = this->getDeviceNames(this->verbose);

            for (auto& device_name : device_names) {
                atoms device_list;
                device_list.push_back("append");
                device_list.push_back(device_name);
                this->output_2.send(device_list);
            }

            return {};
        }
    };

    message<threadsafe::yes> list {
        this, "list", "An even number of integers, indicating pairs of <i>DMX Channel</i> and <i>DMX Value</i>.<br/>Sets the specified channels to the specified values.",
        MIN_FUNCTION {
                // Checking argument count
            if(args.empty() || args.size() % 2 != 0) {
                cerr << "Invalid argument count for message list. Expecting pairs of integers (0-255): DMX Channel | DMX Value." << endl;
                return {};
            }

                //Are all arguments integers?
            for(std::size_t i = 0; i < args.size(); i++) {
                if(args[i].type() != message_type::int_argument) {
                    cerr << "Invalid argument type. Expecting a list of integers." << endl;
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

    message<threadsafe::yes> close {
        this, "close", "Close the device connection. The DMX output stops. If <i>blackoutonclose</i> is 1: send all channels at 0 first.",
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
    
            if (args.size() > 1) {
                cwarn << "extra argument for message 'blackout'" << endl;
                return {};
            }

            if(args.empty() || args[0].type() != message_type::int_argument) {
                cerr << "Invalid argument type for message 'blackout'. Expected a boolean" << endl;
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


MIN_EXTERNAL(opendmxusb);
