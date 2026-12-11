/// @file
///	@ingroup    jam
///	@copyright	Copyright 2018 The Min-DevKit Authors. All rights reserved.
///	@license	Use of this source code is governed by the MIT License found in the License.md file.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "c74_min.h"
#include "../jam.dmxusbpro.common/jam.dmxusbpro.common.hpp"
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_access.hpp"
#include "../jam.helper/attribute_args_helper.hpp"


using namespace c74::min;
namespace s_chrono = std::chrono;

class dmxusbpro_tilde : public object<dmxusbpro_tilde>, public vector_operator<>, public jam::dmx::DmxUsbProCommon
{
    private:

        // Prefix for messages to the Max console
        static constexpr const char *OBJECT_MESSAGE_PREFIX = "jam.dmxusbpro~ • ";

        std::vector< std::unique_ptr<inlet<> > > _inlets;
        std::vector<int> _inlet_dmx_channel;

        // Only accessed from the audio thread (preallocated in the constructor)
        std::vector<int> _prev_dmx_values;
        unsigned char _dmx_universe[UNIVERSE_SIZE];
        s_chrono::steady_clock::time_point _last_push = s_chrono::steady_clock::now();

    protected:

        // Mirror of the verbose attribute, read from the I/O threads
        std::atomic<bool> _verbose{false};

        std::mutex _enqueue_msg_lock;
        fifo<atoms> _to_max_queue { 1000 };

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

        // DmxUsbProCommon hooks, called from the I/O threads.
        // Received DMX data (onDmxReceived) is ignored by this object.

        void onWidgetParameters(const std::string &firmware, int break_time, int mab_time, int refresh_rate) override {
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "firmware", firmware });
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "breaktime", break_time });
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "mabtime", mab_time });
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "refresh", refresh_rate });
        }

        void onSerialNumber(const std::string &serial_number) override {
            this->_enqueueMsgToMax({ TO_OUTLET_DUMPOUT, "serialnumber", serial_number });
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

        dmxusbpro_tilde(const atoms& args = {}) {
            memset(this->_dmx_universe, 0, UNIVERSE_SIZE);

            if(!dummy()) {
                this->setConnector(jam::dmx::getSharedSerialConnector());
            }

            for(std::size_t i = 0; i < args.size(); i++) {
                if (
                    args[i].type() != message_type::int_argument
                    || (int) args[i] > 512
                    || (int)args[i] < 1
                    ) {
                    error(OBJECT_MESSAGE_PREFIX + std::string(args[i]) + " bad argument: expected integer between 1 and 512");
                }

                int  dmx_channel_index = args[i];

                if(std::find(this->_inlet_dmx_channel.begin(), this->_inlet_dmx_channel.end(), dmx_channel_index) != this->_inlet_dmx_channel.end()) {
                    error(std::string(OBJECT_MESSAGE_PREFIX) + "multiple inlets assigned to the same DMX channel.");
                }

                auto dmx_inlet = std::make_unique<inlet<> >(this, "(signal) DMX channel " + std::string(args[i]));

                this->_inlets.push_back(std::move(dmx_inlet));
                this->_inlet_dmx_channel.push_back(dmx_channel_index);
                this->_prev_dmx_values.push_back(-1); // -1: nothing sent yet
            }
        }

        ~dmxusbpro_tilde() {
            // Must happen here and not in ~DmxUsbProCommon(): the I/O threads call into this object.
            if(!dummy()) {
                this->closeDevice(this->keepsending);
            }
        }

        MIN_DESCRIPTION     { "Connect to the ENTTEC DMX USB Pro interface. Control DMX data with signals. <br/> The recommended firmware version is 1.44" };

        MIN_TAGS            { "DMX control" };
        MIN_AUTHOR          { "Jan Mech" };
        MIN_RELATED         { "jam.dmxusbpro, jam.opendmxusb, jam.opendmxusb~, serial" };

        argument<int> dmx_channel { this, "DMX_channels", "A list of DMX channel numbers. Each argument creates a signal inlet to control the indicated channel." };

        inlet<> input_1    { this, "(signal) DMX master", "signal" };
        outlet<thread_check::scheduler, thread_action::fifo> output_1   { this, "DMX Output <startcode> <channel> <value>", "list" };
        outlet<> output_2   { this, "(int) State of Connection", "int" };
        outlet<> output_3   { this, "(anything) Connect to umenu" };
        outlet<> output_dumpout   { this, "dumpout", "anything"};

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

        attribute<int> baudrate {
            this, "baudrate", 57600,
            title {"Device Baud Rate"},
            description{"Set the baud rate for communicating with the interface. Default: 57600"},
            setter {
                MIN_FUNCTION {
                    atoms cleaned_args;
                    jam::checkAndFillAttrArgs<int>(args, &cleaned_args, 1, 57600);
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


        attribute<int> push {
            this,
            "push",
            20,
            title { "Push Interval (ms)" },
            description { "Minimum interval to push DMX value changes to the device in ms."},
            setter { MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<int>(args, &cleaned_args, 1, 20);
                int value = (int)cleaned_args[0];
                value = std::clamp(value, 10, 10000);
                cleaned_args[0] = value;
                return cleaned_args;
            }}

        };

        attribute<bool> verbose {
            this,
            "verbose",
            false,
            title { "Verbose" },
            description { "If set to 0 (default), only serial devices following the ENTTEC USB DMX Pro naming convention will be enabled in a umenu connected to the third outlet. <br /> If set to 1 all serial devices will be enabled and more information about the connection state will be printed to the Max console." },
            setter { MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<bool>(args, &cleaned_args, 1, false);
                this->_verbose = (bool)cleaned_args[0];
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

        message<threadsafe::yes> devicesettings {
            this, "devicesettings",
            "Read firmware version, break time, MAB time and refresh rate from the device and send them out the rightmost outlet.",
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
            this, "deviceserial", "Get the device's serial number.",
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

        // Audio thread: no allocations, no blocking calls
        void operator ()(audio_bundle input, audio_bundle output) override {
            auto now = s_chrono::steady_clock::now();

            if(now - this->_last_push < s_chrono::milliseconds((int)this->push)) {
                return;
            }
            this->_last_push = now;

            // std::min/std::max (instead of std::clamp) also map NaN to 0
            double master  = std::min(1., std::max(0., input.samples(0)[0]));
            bool   changed = false;

            for (std::size_t inlet_index = 0; inlet_index < this->_inlets.size(); inlet_index++) {
                double channel_sample = std::min(1., std::max(0., input.samples(inlet_index + 1)[0])); // first inlet is the master control
                int    dmx_value      = (int)std::round(channel_sample * master * 255.);

                if (dmx_value != this->_prev_dmx_values[inlet_index]) {
                    this->_prev_dmx_values[inlet_index]                         = dmx_value;
                    this->_dmx_universe[this->_inlet_dmx_channel[inlet_index] - 1] = (unsigned char)dmx_value;
                    changed                                               = true;
                }
            }

            if(changed) {
                this->submitFrame(this->_dmx_universe);
            }
        }
};


MIN_EXTERNAL(dmxusbpro_tilde);
