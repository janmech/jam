# Copyright 2018 The Min-DevKit Authors. All rights reserved.
# Use of this source code is governed by the MIT License found in the License.md file.

cmake_minimum_required(VERSION 3.19)

set(C74_MIN_API_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../min-api)
include(${C74_MIN_API_DIR}/script/min-pretarget.cmake)


#############################################################
# MAX EXTERNAL
#############################################################


# SYSTEM: don't report warnings from the Max SDK / min-api headers
include_directories(SYSTEM
	"${C74_INCLUDES}"
)


set( SOURCE_FILES
	${PROJECT_NAME}.cpp
    # Serial connector interface only: the implementation lives in jam.dmxdevice.manager
    ../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_interface.hpp
    ../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_access.hpp
    ../jam.dmxusb.common/jam.dmxusb.common.cpp
    ../jam.dmxusb.common/jam.dmxusb.common.hpp
    ../jam.opendmxusb.common/jam.opendmxusb.common.cpp
    ../jam.opendmxusb.common/jam.opendmxusb.common.hpp
    ../jam.helper/attribute_args_helper.cpp
    ../jam.helper/attribute_args_helper.hpp
    ../jam.helper/thread_safety.hpp
)


add_library(
	${PROJECT_NAME}
	MODULE
	${SOURCE_FILES}
)



# Clang Thread Safety Analysis: lock annotations (jam.helper/thread_safety.hpp) are checked, violations are errors
target_compile_options(${PROJECT_NAME} PRIVATE -Wthread-safety -Werror=thread-safety)


include(${C74_MIN_API_DIR}/script/min-posttarget.cmake)


#############################################################
# UNIT TEST
#############################################################

include(${C74_MIN_API_DIR}/test/min-object-unittest.cmake)
