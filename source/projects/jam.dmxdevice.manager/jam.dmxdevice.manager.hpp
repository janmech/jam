    /// Definition of the jam.dmxdevice.manager data structures.
    /// Unlike the convention this is not done in the c file, because other object files need acces to this as well
#pragma once

#include "c74_min_api.h"
#include <mutex>
#include <string>
#include <vector>
#include "../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_interface.hpp"


typedef struct _jam_dmxdm
{
    c74::max::t_object s_obj;     // t_object header
    jam::dmx::SerialConnectorInterface * _connector = nullptr;

} t_jam_dmxdm;
