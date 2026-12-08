# Copyright 2018 The Min-DevKit Authors. All rights reserved.
# Use of this source code is governed by the MIT License found in the License.md file.

cmake_minimum_required(VERSION 3.0)

set(C74_BUILD_MAX_EXTENSION 1)

set(C74_MIN_API_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../min-api)
include(${C74_MIN_API_DIR}/script/min-pretarget.cmake)


#############################################################
# MAX EXTERNAL
#############################################################


include_directories( 
	"${C74_INCLUDES}"
)


set( SOURCE_FILES
	${PROJECT_NAME}.cpp
    ${PROJECT_NAME}.hpp
    ../jam.dmxusbpro.connector/jam.dmxusbpro.connector.hpp
    ../jam.dmxusbpro.connector/jam.dmxusbpro.connector_impl.cpp
    ../jam.dmxusbpro.connector/jam.dmxusbpro.connector_impl.hpp
)


add_library( 
	${PROJECT_NAME} 
	MODULE
	${SOURCE_FILES}
)


# --- Link macOS Frameworks ---

find_library(CORE_FOUNDATION CoreFoundation REQUIRED)
find_library(IO_KIT IOKit REQUIRED)

target_link_libraries(${PROJECT_NAME} PRIVATE 
    ${CORE_FOUNDATION} 
    ${IO_KIT} 
)

# This forces the frameworks into the 'Link Binary With Libraries' UI section
set_target_properties(${PROJECT_NAME} PROPERTIES 
    XCODE_LINK_BUILD_PHASE_MODE KNOWN_LOCATION
)

include(${C74_MIN_API_DIR}/script/min-posttarget.cmake)


include(${C74_MIN_API_DIR}/script/min-posttarget.cmake)


#############################################################
# UNIT TEST
#############################################################

include(${C74_MIN_API_DIR}/test/min-object-unittest.cmake)
