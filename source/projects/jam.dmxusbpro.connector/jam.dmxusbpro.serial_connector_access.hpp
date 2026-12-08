#pragma once

#include "c74_min_api.h"
#include "jam.dmxusbpro.serial_connector_interface.hpp"


namespace jam::dmx {

/// Get the SerialConnectorInterface shared by all instances from the jam.dmxusbpro.manager extension.
/// Returns nullptr if the extension isn't loaded.
inline SerialConnectorInterface * getSharedSerialConnector() {
    auto *manager = (c74::max::t_object *)c74::max::object_new_typed(
        c74::max::CLASS_NOBOX,
        c74::max::gensym("jam.dmxusbpro.manager"),
        0,
        nullptr
        );

    if (manager == nullptr) {
        return nullptr;
    }
    return (SerialConnectorInterface *)c74::max::typedmess(manager, c74::max::gensym("get_connector"), 0, nullptr);
}

} // namespace jam::dmx
