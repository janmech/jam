    /// @file
    ///	@ingroup    jam
    ///	@copyright	Copyright 2018 The Min-DevKit Authors. All rights reserved.
    ///	@license	Use of this source code is governed by the MIT License found in the License.md file.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <fstream>
#include <iostream>
#include <string>
#include <iterator>
#include "c74_min.h"
#include "../jam.helper/attribute_args_helper.hpp"
#include "../jam.helios.connector/jam.helios.connector.hpp"
#include  "../jam.ilda_common/ilda_definitions.hpp"
#include "../jam.ilda_common/ilda_colors.hpp"
#include "../jam.ilda.manager/jam.ilda.manager.hpp"
#include "../jam.ilda_common/ilda_frame.hpp"
#include "../jam.ilda_common/ilda_header.hpp"
#include "../jam.ilda_common/ilda_data_record.hpp"
#include "../jam.ilda_common/ilda_colors.hpp"
#include "InterfaceHeliosListener.hpp"
#include "jam.helios.laser_frame_maker.hpp"

//#define POINTS_PER_DIRECT_DRAW_FRAME 1000
//#define X_Y_MAX 65500
//#define X_Y_MIN 35


using namespace c74::min;
using namespace jam::helios;
using HeliosConnector = jam::helios::Connector;
using fvec = std::vector<number>;


using lpvec = std::vector<laser_point_t>;


class helios : public object<helios>, public InterfaceHeliosListener
{
    
protected:
    
    std::vector<HeliosPointHighRes> _play_frame;                // frame rendered to projector
    std::vector<HeliosPointHighRes> _edit_frame;                // nect frame in preparation to be be rendered to projector
        
    std::mutex _play_frame_lock;
    std::mutex _edit_frame_lock;
    
    std::vector<jam::ilda::IldaFrame>            _ilda_frames;   // frames from ILDA file
    std::vector<std::vector<HeliosPointHighRes>> _laser_frames;  // ILDA frames rendered for HeliosDac
    
    lpvec _frame_points;
    std::mutex _frame_points_lock;
    
    coord_point_t _scaling {1., 1.};
    
    number _rotation_angle = 0.;
    
    coord_point_t _rotation_center = {0., 0.};
        
    uint16_t _color[3] = {0xFFFF, 0xFFFF,0xFFFF};
    
    uint _instance_id = 0;                  // Unique ID for each object instance.
    
    typedef struct QuededMessage {
        outlet<>* out;
        atoms msg_atoms;
        void set(outlet<>* o, atoms ma) {
            this->out = o;
            this->setAtoms(ma);
        }
        
        void setAtoms(atoms ma) {
            this->msg_atoms.clear();
            this->msg_atoms = ma;
        }
        
        void send(helios* me) {
            me->_enqueue_msg_to_max(*this);
            me->deliverer_to_max.delay(0);
        }
    } queued_message_t;
    
    std::atomic<int> _attached_device = -1;
    
    std::thread _projector_thread;
    
    std::atomic<bool> _projector_in_running = false;
    
    fifo<queued_message_t> _to_max_queue_2{ 1000 };
    
    std::mutex _enqueue_msg_lock;
    
    c74::max::t_object *_ilda_manager;              // Pointer to global jam.ilda.manager object
                                                    // (stores data to be accasibele by other jam.ilda.* object)
    t_jam_im * _ilda_manager_struct_ptr = NULL;     // Pointer to max-object struct of the jam.ilda.manager object
    
    t_jam_im * _getIldaManagerStructPointer() {
        if(this->_ilda_manager_struct_ptr == NULL) {
            this->_ilda_manager_struct_ptr = (t_jam_im *)typedmess(this->_ilda_manager,symbol("get_struct"),0,0L);
        }
        return this->_ilda_manager_struct_ptr;
    }
    
    c74::max::t_object * _manager = nullptr;
    
    HeliosConnector * _connector = nullptr;
    
    HeliosConnector * _getConnector() {
        if(!this->_connector) {
            this->_connector = (HeliosConnector *)typedmess(this->_manager,symbol("get_connector"),0,0L);
        }
        return this->_connector;
    }
    
    void _enqueue_msg_to_max(const queued_message_t& msg_to_max) {
        _enqueue_msg_lock.lock();
        this->_to_max_queue_2.try_enqueue(msg_to_max);
        _enqueue_msg_lock.unlock();
    }
    
    bool _dequeue_msg_to_max(queued_message_t& msg_data) {
        _enqueue_msg_lock.lock();
        bool result = this->_to_max_queue_2.try_dequeue(msg_data);
        _enqueue_msg_lock.unlock();
        return result;
    }
    
    std::string heliosErrorToString(int error) {
        
        switch (error) {
            case HELIOS_SUCCESS:
                return "HELIOS_SUCCESS";
            case HELIOS_ERROR_NOT_INITIALIZED:
                return "HELIOS_ERROR_NOT_INITIALIZED";
            case HELIOS_ERROR_INVALID_DEVNUM:
                return "HELIOS_ERROR_INVALID_DEVNUM";
            case HELIOS_ERROR_NULL_POINTS:
                return "HELIOS_ERROR_NULL_POINTS";
            case HELIOS_ERROR_TOO_MANY_POINTS:
                return "HELIOS_ERROR_TOO_MANY_POINTS";
            case HELIOS_ERROR_PPS_TOO_HIGH:
                return "HELIOS_ERROR_PPS_TOO_HIGH";
            case HELIOS_ERROR_PPS_TOO_LOW:
                return "HELIOS_ERROR_PPS_TOO_LOW";
            case HELIOS_ERROR_DEVICE_CLOSED:
                return "HELIOS_ERROR_PPS_TOO_LOW";
            case HELIOS_ERROR_DEVICE_FRAME_READY:
                return "HELIOS_ERROR_DEVICE_FRAME_READY";
            case HELIOS_ERROR_DEVICE_SEND_CONTROL:
                return "HELIOS_ERROR_DEVICE_SEND_CONTROL";
            case HELIOS_ERROR_DEVICE_RESULT:
                return "HELIOS_ERROR_DEVICE_RESULT";
            case HELIOS_ERROR_DEVICE_NULL_BUFFER:
                return "HELIOS_ERROR_DEVICE_NULL_BUFFER";
            case HELIOS_ERROR_DEVICE_SIGNAL_TOO_LONG:
                return "HELIOS_ERROR_DEVICE_SIGNAL_TOO_LONG";
            case HELIOS_ERROR_NOT_SUPPORTED:
                return "HELIOS_ERROR_NOT_SUPPORTED";
            case HELIOS_ERROR_NETWORK:
                return "HELIOS_ERROR_NETWORK";
            case HELIOS_ERROR_LIBUSB_BASE:
                return "HELIOS_ERROR_LIBUSB_BASE";
            default:
                return "UNKNOWN ERROR";
        }
    }
    
    uint getInstanceId() {
        return this->_instance_id;
    }
    
    lpvec _rotateAndScale(const lpvec & lps) {
        lpvec rotated;
        number cos_a      = std::cos(this->_rotation_angle);
        number sin_a      = std::sin(this->_rotation_angle);
        for(auto lp: lps) {
            coord_point_t coord_point = this->_frame_maker.toCoordPoint(lp);
            
                // apply rotation
                // calculate delta x/y - ajust for rotation anchor
            coord_point_t delta = {coord_point.x - this->_rotation_center.x, coord_point.y - this->_rotation_center.y};
       
            coord_point.x = (delta.x * cos_a) - (delta.y * sin_a) + this->_rotation_center.x;
            coord_point.y = (delta.x * sin_a) + (delta.y * cos_a) + this->_rotation_center.y;
            
                //apply scaling
            coord_point.x = coord_point.x * this->_scaling.x;
            coord_point.y = coord_point.y * this->_scaling.y;
            
            coord_point.x = std::clamp(coord_point.x, -1., 1.);
            coord_point.y = std::clamp(coord_point.y, -1., 1.);
            
            laser_point_t rp = this->_frame_maker.toLaserPoint(coord_point);
            rp.blanking = lp.blanking;
            if(!this->_frame_maker.laserPointVisible(rp)) {
                rp.blanking = true;
            }
            rotated.push_back(rp);
        }
        return rotated;
    }
    
    void _processFramePointsAndFillFrame(std::vector<HeliosPointHighRes> &frame) {
        lpvec processed = this->_rotateAndScale(this->_getFramePoints());
        frame.clear();
        for (int i = 0; i < processed.size(); i++) {
            HeliosPointHighRes hires_point;
            hires_point.x = processed[i].x;
            hires_point.y = processed[i].y;
            hires_point.r = processed[i].blanking ? 0 : this->_color[0];
            hires_point.g = processed[i].blanking ? 0 : this->_color[1];
            hires_point.b = processed[i].blanking ? 0 : this->_color[2];
            frame.push_back(hires_point);
        }
    }
    
    void _drawFrame() {
        std::scoped_lock lock(_play_frame_lock, _edit_frame_lock);
        this->_play_frame.swap(this->_edit_frame);
    }
    
    void _setFramePoints(lpvec frame_points) {
        std::lock_guard lock(_frame_points_lock);
        this->_frame_points = frame_points;
    }
    
    lpvec _getFramePoints() {
        std::lock_guard lock(_frame_points_lock);
        return this->_frame_points;;
    }
    
    void _parseFrames2DToTrueColor(std::vector<jam::ilda::IldaFrame> &frames) {
        jam::ilda::Colors *col = new jam::ilda::Colors();
        
        for(size_t i = 0; i < frames.size(); i++) {
            jam::ilda::IldaHeader h = frames[i].getHeader();
            jam::ilda::RecordFormat rec_format = h.getFormatCode();
            
            if(rec_format == jam::ilda::RecordFormat::FORMAT_2) { // we ignore color palette frames
                continue;
            }
            h.setFormatCode(jam::ilda::RecordFormat::FORMAT_5); // 2D True Color
            frames[i].setHeader(h);
            std::vector<jam::ilda::IldaDataRecord> dr = frames[i].getDataRecords();
            for(size_t j = 0; j < dr.size(); j++) {
                uint8_t color_index = dr[j].getColorIndex();
                std::vector<number> col_vals = col->getFloatColorByIndex((size_t)color_index);
                dr[j].setRed((uint8_t)(col_vals[0] * 255.));
                dr[j].setGreen((uint8_t)(col_vals[1] * 255.));
                dr[j].setBlue((uint8_t)(col_vals[2] * 255.));
                dr[j].setPosZ(0);
            }
            frames[i].setDataRecords(dr);
            
        }
        delete col;
    }
    
    void _ildaToLaserFrames() {
        this->_laser_frames.clear();
        for(auto ilda_frame: this->_ilda_frames) {
            int frame_record_count = ilda_frame.getDataRecordCount();
            auto data_record = ilda_frame.getDataRecords();
            std::vector<HeliosPointHighRes> l_frame;
            for(int i = 0; i < frame_record_count; i++) {
                auto l_point = new HeliosPointHighRes;
                auto dr = data_record[i];
                l_point->x = dr.getPosX();
                l_point->y = dr.getPosY();
                l_point->r = dr.getRed();
                auto red = dr.getBlanking() ? 0 : this->_frame_maker.map((uint16_t)dr.getRed(), (uint16_t)0x0, (uint16_t)0xff, (uint16_t)0x0, (uint16_t)0xFFFF);
                auto green = dr.getBlanking() ? 0 : this->_frame_maker.map((uint16_t)dr.getGreen(), (uint16_t)0x0, (uint16_t)0xff, (uint16_t)0x0, (uint16_t)0xFFFF);
                auto blue = dr.getBlanking() ? 0 : this->_frame_maker.map((uint16_t)dr.getBlue(), (uint16_t)0x0, (uint16_t)0xff, (uint16_t)0x0, (uint16_t)0xFFFF);
                l_point->r = red;
                l_point->g = green;
                l_point->b = blue;
                l_frame.push_back(std::move(*l_point));
                
            }
            this->_laser_frames.push_back(std::move(l_frame));
        }
    }
    
    FrameMaker _frame_maker{};
 
    
public:
    helios(const atoms& args = {}) {
        if (!dummy()) {
            this->_ilda_manager = (c74::max::t_object*)c74::max::object_new_typed(c74::max::CLASS_NOBOX, symbol("jam.ilda.manager"), 0, NULL);
            this->_ilda_manager_struct_ptr = (t_jam_im *)typedmess(this->_ilda_manager,symbol("get_struct"),0,0L);
            
            this->_manager = (c74::max::t_object*)c74::max::object_new_typed(c74::max::CLASS_NOBOX, symbol("jam.helios.manager"), 0, NULL);
            
            this->_connector = this->_connector = (HeliosConnector *)typedmess(this->_manager,symbol("get_connector"),0,0L);
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            srand((unsigned int)ts.tv_nsec);
            this->_instance_id = rand();
            this->_connector->registerJamHeliosInstance(this);
            
            laser_point_t lp{0, 0};
            lpvec empty_frame{POINTS_PER_DIRECT_DRAW_FRAME, lp};
            this->_setFramePoints(empty_frame);
            
            {
                std::lock_guard lock(_play_frame_lock);
                this->_processFramePointsAndFillFrame(this->_play_frame);
            }
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
        }
    }
    
    ~helios() {
        if (!dummy() && this->initialized()) {
            close();
            this->_getConnector()->unRegisterJamHeliosInstance(this);
            
            if(this->_projector_thread.joinable()) {
                this->_projector_thread.join();
            }
        }
    }
    
    void onConnectionReset() {
        this->_attached_device = -1;
        queued_message_t msg;
        atoms msg_atoms;
        msg_atoms.push_back(0);
        msg.set(&outlet_connected, msg_atoms);
        msg.send(this);
    }
    
    MIN_DESCRIPTION { "Connect to a Helios ILDA DAC" };
    MIN_TAGS { "laser control" };
    MIN_AUTHOR{ "Jan Mech" };
    MIN_RELATED{ "jam.dmxusbpro~, jam.dmxusbpro, jam.ilda.file, jam.ilda.compose, jam.ilda.dict, jam.helios, jit.gl.sketch" };
    
    inlet<> input_1{ this, "(anything) Control Messages", "anything" };
    inlet<> input_2{ this, "(dictionary) ilda file dictionary", "dictionary" };
    outlet<> outlet_menu{ this, "(anything) Connect to umenu", "message" };
    outlet<> outlet_connected{ this, "(int) State of Connection", "int" };
    outlet<> outlet_dumpout{ this, "dumpout" };
    
    attribute<number, threadsafe::no> segments_size {
        this,
        "segments_size",
        0.005,
        title{ "Segment Size" },
        description{ "Normalized sized of each line segment in the generasted laser frame" },
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<number>(args, &cleaned_args, 1, 0.005);
                cleaned_args[0] = std::clamp((number)cleaned_args[0], .005, 0.1);
                if(this->initialized()) {
                    this->_frame_maker.setSegmentSize((number)cleaned_args[0]);
                }
                return cleaned_args;
            }
        }
    };
    
    attribute<int, threadsafe::no, limit::clamp> samplerate {
        this,
        "samplerate",
        30000,
        title{ "Samplerate" },
        description{ "Points per second send to the laser projector.<br /><b>Note</b>:It is recommended to keep sampling rate at 30000 or below, as higher values can cause problems in certain devices like LaserCube Wifi." },
        range{ 1000, 100000 },
    };
    
    attribute<int, threadsafe::no, limit::clamp> fps {
        this,
        "fps",
        60,
        title{ "Frame Per Second" },
        description{ "" },
        range{ 1, 200 },
    };
    
    attribute<bool> invert_x {
        this, "invert_x", false,
        title{ "Invert X" },
        description{ "Invert the output of the X-axis (horizontally)" }
    };
    
    attribute<bool> invert_y {
        this, "invert_y", false,
        title{ "Invert Y" },
        description{ "Invert the output of the Y-axis (vertically)" }
    };
    
    attribute<fvec> lasercolor {
        this, "lasercolor", { 1., 1, 1., 1.},
        setter { MIN_FUNCTION {
            atoms cleaned_args;
            jam::checkAndFillAttrArgs<number>(args, &cleaned_args, 4, 1.);
            cleaned_args[3] = 1.;
            this->_color[0] = static_cast<uint16_t>((number)cleaned_args[0] * (number)0xFFFF);
            this->_color[1] = static_cast<uint16_t>((number)cleaned_args[1] * (number)0xFFFF);
            this->_color[2] = static_cast<uint16_t>((number)cleaned_args[2] * (number)0xFFFF);
            if(this->initialized()) {
                {
                    std::lock_guard lock(_edit_frame_lock);
                    this->_processFramePointsAndFillFrame(this->_edit_frame);
                }
               
                this->_drawFrame();
            }
            return cleaned_args;
        }},
        title {"Laser Color"},
        description {"Laser Color"},
        style {c74::min::style::color},
    };
    
    attribute<fvec> scale {
        this, "scale", {1., 1.},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<number>(args, &cleaned_args, 2, 1.);
                
                cleaned_args[0] = std::clamp((number)cleaned_args[0], -1., 1.);
                cleaned_args[1] = std::clamp((number)cleaned_args[1], -1., 1.);
                
                this->_scaling = {cleaned_args[0], cleaned_args[1]};
                if(this->initialized()) {
                    {
                        std::lock_guard lock(_edit_frame_lock);
                        this->_processFramePointsAndFillFrame(this->_edit_frame);
                    }
                   
                    this->_drawFrame();
                }
                return cleaned_args;
            }
        },
        title {"Scale"},
        description {"Scale the output"},

    };
    
    attribute<fvec> rotate {
        this, "rotate", {0., 0., 0.},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<number>(args, &cleaned_args, 3, 0.);
                this->_rotation_angle = (number)cleaned_args[0] * (PI / 180.);
                cleaned_args[1] = (number)std::clamp((number)cleaned_args[1], -2., 2.);
                cleaned_args[2] = (number)std::clamp((number)cleaned_args[2], -2., 2.);
                this->_rotation_center.x = (number)cleaned_args[1];
                this->_rotation_center.y = (number)cleaned_args[2];
                if(this->initialized()) {
                    {
                        std::lock_guard lock(_edit_frame_lock);
                        this->_processFramePointsAndFillFrame(this->_edit_frame);
                    }
                    this->_drawFrame();
                }
                return cleaned_args;
            }
        },
        title {"Rotate"},
        description {"Rotate the output"},
    };
    
    attribute<symbol> drawmode {
        this, "drawmode", "direct",
        range {"direct", "ilda"},
        setter {
            MIN_FUNCTION {
                atoms cleaned_args;
                jam::checkAndFillAttrArgs<std::string>(args, &cleaned_args, 1, "direct");
                std::string value = cleaned_args[0];
                if(value != "direct" && value != "ilda") {
                    cleaned_args[0] = "direct";
                }
                return cleaned_args;
            }
        },
        title { "Daw Mode" },
        description { "Select between direct drawing mode and ilda file rendering." },
    };
    
    
    message<> open {
        this, "open", "Open connetion to a Helios DAC",
        MIN_FUNCTION{
            if (args.size() == 0){
                return {};
            }
            if(args[0].type() != message_type::int_argument && args[0].type() != message_type::float_argument) {
                return {};
            }
            int device_index = args[0];
            if(device_index < 1) {
                return {};
            }
            
            device_index--;
            
            auto result = this->_getConnector()->attachDacDevice(device_index, this->getInstanceId());
            
            bool connection_state = false;
            switch(result) {
                case jam::helios::DeviceState::ATTACH_SUCCESS:
                    connection_state = true;
                    this->_attached_device = device_index;
                    break;
                case jam::helios::DeviceState::NOTFOUND:
                    cwarn << "device index " << device_index << " out of range" << endl;
                    break;
                case jam::helios::DeviceState::ATTACH_ERROR_ALREADY_ATTACHED:
                    cwarn << "device " << device_index << " already opened by another instance" << endl;
                    break;
                default:
                    break;
            }

            
            queued_message_t msg;
            atoms msg_atoms;
            msg_atoms.push_back(connection_state);
            msg.set(&outlet_connected, msg_atoms);
            msg.send(this);
            return {};
        }
    };
    
    message<> close {
        this, "close", "Close connetion to Helios DAC",
        MIN_FUNCTION {
            if(this->_attached_device > -1) {
                this->_getConnector()->detachDacDevice(this->getInstanceId());
                this->_attached_device = -1;
                this->_projector_in_running = false;
                queued_message_t msg;
                atoms msg_atoms;
                msg_atoms.push_back(0);
                msg.set(&outlet_connected, msg_atoms);
                msg.send(this);
            }
            return {};
        }
    };
    
    message<threadsafe::no> dot {
        this, "dot", "Project a dot at position x/y",
        MIN_FUNCTION {
            if(args.size() < 2) {
                return {};
            }
            number x = std::clamp((number)args[0], -1., 1.);
            number y = std::clamp((number)args[1], -1., 1.) * -1.;
            this->_setFramePoints(this->_frame_maker.makeDotPoints(x, y));
            
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
            this->_drawFrame();
            return {};
        }
    };
    
    message<threadsafe::no> line {
        this, "line", "Project a line with from x1/y1 to x2/y2",
        MIN_FUNCTION {
            if(args.size() < 4) {
                return {};
            }
            coord_point_t start = {
                std::clamp((number)args[0], -1., 1.) * -1.,
                std::clamp((number)args[1], -1., 1.) // * -1.
            };
            
            coord_point_t end = {
                std::clamp((number)args[2], -1., 1.) * -1.,
                std::clamp((number)args[3], -1., 1.) //* -1.
            };
            
            this->_setFramePoints(this->_frame_maker.makeLinePoints(start, end));
            
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
            this->_drawFrame();
            
            
        
            return {};
        }
    };
    
    message<threadsafe::no> circle {
        this, "circle", "Project a circle at position x/y with radus r",
        MIN_FUNCTION {
            if(args.size() < 2) {
                return {};
            }
            number r = 0.3;
            if (args.size() >= 3) {
                r = std::clamp((number)args[2], 0., 1.);
            }
            number x = std::clamp((number)args[0], -1., 1.);
            number y = std::clamp((number)args[1], -1., 1.) * -1.;
            coord_point_t center = {x, y};
            coord_point_t  radius = {r, r};
            this->_setFramePoints(this->_frame_maker.makeEllipsePoints(center, radius));
            
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
            this->_drawFrame();
            return {};
        }
    };
    
    message<threadsafe::no> ellipse {
        this, "ellipse", "Project an ellipse at position x/y with radus r1 and r2",
        MIN_FUNCTION {
            if(args.size() < 4) {
                return {};
            }
            
            number x = std::clamp((number)args[0], -1., 1.);
            number y = std::clamp((number)args[1], -1., 1.) * -1.;
            number r1 = std::clamp((number)args[2], -1., 1.);
            number r2 = std::clamp((number)args[3], -1., 1.);
            
            coord_point_t center = {x, y};
            coord_point_t  radius = {r1, r2};
            this->_setFramePoints(this->_frame_maker.makeEllipsePoints(center, radius));
            
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
            this->_drawFrame();
            return {};
        }
    };
    
    message<threadsafe::no>rect {
        this, "rect", "Draw a rectangle into a frame with x1 y1 = bottom left and x2 y2 top right",
        MIN_FUNCTION {
                // TODO: Add roubnded corners
                // rect x_topleft y_topleft x_bottomright y_bottomright r g b corner-radius segment
            if(args.size() < 4) {
                cwarn << "missing argument for message 'rect'" << endl;
                return {};
            }
            coord_point_t bottom_left = {
                std::clamp((number)args[0], -1., 1.) * -1.,
                std::clamp((number)args[1], -1., 1.) // * -1.
            };
            
            coord_point_t top_right = {
                std::clamp((number)args[2], -1., 1.) * -1.,
                std::clamp((number)args[3], -1., 1.) //* -1.
            };
            
            lpvec rect_points = this->_frame_maker._makeRectangle(bottom_left, top_right, 0);
            
            this->_setFramePoints(rect_points);
            
            {
                std::lock_guard lock(_edit_frame_lock);
                this->_processFramePointsAndFillFrame(this->_edit_frame);
            }
           
            this->_drawFrame();
            
            return {};
        }
    };
    
    message<threadsafe::no>bezier {
        this, "bezier", "Draw a cubic bezier curve into a frame",
        MIN_FUNCTION {
                //besier x_start y_start x_c1 y_c1 x_c2 y_c2 x_end y_end
            if(args.size() < 8) {
                cwarn << "missing argument for message 'bezier'" << endl;
                return {};
            }
           
                // start point
            coord_point_t start = {
                std::clamp<number>((number)args[0] ,-1., 1.),
                std::clamp<number>((number)args[1] ,-1., 1.)
            };
            
                // control point 1
            coord_point_t c1 = {
                std::clamp<number>((number)args[2] ,-1., 1.),
                std::clamp<number>((number)args[3] ,-1., 1.)
            };
            
                // control point 2
            coord_point_t c2 = {
                std::clamp<number>((number)args[4] ,-1., 1.),
                std::clamp<number>((number)args[5] ,-1., 1.)
            };
            
                // end point
            coord_point_t end = {
                std::clamp<number>((number)args[6] ,-1., 1.),
                std::clamp<number>((number)args[7] ,-1., 1.)
            };
            // TODO: continue here
            
//            int seg = 50;
//            if(args.size() >= 9) {
//                seg = (int)args[8];
//                seg = (seg < 3) ? 3 : seg;
//                seg = (seg > 200) ? 200 : seg;
//            }
//
//            VecDataPoints points = this->_makeCubeBezier(start, c1, c2, end, seg);
//            this->_addDataPointsToEditDataSet(points);
//            this->_ilda_frames[this->_edit_frame] = this->_data_sets[this->_edit_frame].toIldaFrame();
//            this->_updateFrameHeaders();
//            this->_getStructPointer()->setInstanceFile(this->_instance_id, this->_ilda_frames, std::string(""));
//            this->_updateOutlets();
//
            
            return {};
        }
    };
    
    message<>ilda {
        this, "ilda", "Reference to an ILDA file.  <br/>To render a file pass in a ilda referecence to a file loaded by <o>jam.ilda.file</o> or created by <o>jam.ilda.compose</o>.",
        MIN_FUNCTION {
            if(args.size() < 1) {
                cwarn << "missing argument for message ilda" << endl;
                return {};
            }
            if(args.size() > 1) {
                cwarn << "extras argument for message ilda" << endl;
            }

            std::string ilda_file_refence = args[0];
            std::vector<jam::ilda::IldaFrame> frames = this->_getIldaManagerStructPointer()->getFrames(ilda_file_refence);
            this->_parseFrames2DToTrueColor(frames);
            this->_ilda_frames = frames;
            this->_ildaToLaserFrames();
            return {};
            
        }
    };
    
    message<threadsafe::no> integer {
        this, "int", "Start scanning",
        MIN_FUNCTION {
            if(this->_attached_device < 0) {
                return {};
            }
            bool run = static_cast<int>(args[0]) != 0;
            if(!run) {
                this->_projector_in_running = false;
                this->_getConnector()->getDac()->SetShutter(this->_attached_device, false);
                return {};
            }
            if(this->_projector_in_running) {
                return {};
            }
            this->_projector_in_running = true;
            
            if(this->_projector_thread.joinable()) {
                this->_projector_thread.join();
            }
            this->_projector_thread = std::thread([this]() {
                HeliosDac * helios = this->_getConnector()->getDac();
                while (this->_projector_in_running) {
                    if(this->drawmode == symbol("direct")) {
                        int status = helios->GetStatus(this->_attached_device);
                        if (status == 1) {
                            int result;
                            {
                                std::lock_guard lock(_play_frame_lock);
                                unsigned int frame_size = (unsigned int) this->_play_frame.size();
                                result = helios->WriteFrameHighResolution(
                                          this->_attached_device,
                                          (int)samplerate,
                                          HELIOS_FLAGS_DEFAULT,
                                          this->_play_frame.data(),
                                          frame_size
                                         );
                            }
                            

                            
                            if(result != HELIOS_SUCCESS) {
                                cerr << this->heliosErrorToString(result) << endl;
                            }
                            std::this_thread::sleep_for (std::chrono::milliseconds(1000 / (int)fps));
                        }
                    } else {
                        for(int i = 0; i < this->_laser_frames.size(); i++) {
                            int status = helios->GetStatus(this->_attached_device);
                            if (status == 1) {
                                unsigned int frame_size = (unsigned int)this->_laser_frames[i].size();
                                std::this_thread::sleep_for (std::chrono::milliseconds(500));
                                cout << "frame: " << i << " " << frame_size << endl;
                                int result = helios->WriteFrameHighResolution(this->_attached_device, (int)samplerate, HELIOS_FLAGS_DEFAULT, &this->_laser_frames[i][0], POINTS_PER_DIRECT_DRAW_FRAME);
                                if(result != HELIOS_SUCCESS) {
                                    cerr << this->heliosErrorToString(result) << endl;
                                }
//                                std::this_thread::sleep_for (std::chrono::milliseconds(1000 / (int)fps));
                            }
                        }
                    }
                    
                }
            });
            
            return {};
        }
    };
    
    timer<> deliverer_to_max {
        this, MIN_FUNCTION {
            queued_message_t queue_msg;
            
            while (_dequeue_msg_to_max(queue_msg)) {
                queue_msg.out->send(queue_msg.msg_atoms);
            }
            return {};
        }
    };
};

MIN_EXTERNAL(helios);
