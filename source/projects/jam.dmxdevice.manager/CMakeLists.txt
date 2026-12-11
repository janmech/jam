# Copyright 2018 The Min-DevKit Authors. All rights reserved.
# Use of this source code is governed by the MIT License found in the License.md file.

cmake_minimum_required(VERSION 3.19)

set(C74_BUILD_MAX_EXTENSION 1)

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
    jam.dmxdevice.serial_connector.cpp
    jam.dmxdevice.serial_connector.hpp
    ../jam.dmxdevice.connector/jam.dmxdevice.serial_connector_interface.hpp
    ../jam.helper/thread_safety.hpp
)


add_library( 
	${PROJECT_NAME} 
	MODULE
	${SOURCE_FILES}
)


# --- Link macOS Frameworks ---

# Link by name, so the frameworks are always taken from the current SDK.
# (find_library() caches absolute SDK paths, which break when Xcode is updated.)
target_link_libraries(${PROJECT_NAME} PRIVATE
    "-framework CoreFoundation"
    "-framework IOKit"
)

# Clang Thread Safety Analysis: lock annotations (jam.helper/thread_safety.hpp) are checked, violations are errors
target_compile_options(${PROJECT_NAME} PRIVATE -Wthread-safety -Werror=thread-safety)


include(${C74_MIN_API_DIR}/script/min-posttarget.cmake)


include(${C74_MIN_API_DIR}/script/min-posttarget.cmake)


#############################################################
# UNIT TEST
#############################################################

include(${C74_MIN_API_DIR}/test/min-object-unittest.cmake)
