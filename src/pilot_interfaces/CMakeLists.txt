# Pilot Interfaces Library
cmake_minimum_required(VERSION 3.14)

# Create the pilot_interfaces library
add_library(pilot_interfaces STATIC
    mode_control_panel.cpp
    mcp_fault_handler.cpp
    mcp_lamp_driver.cpp
    primary_flight_display.cpp
    navigation_display.cpp
    cockpit_display_coordinator.cpp
    arinc664_display_driver.cpp
    pilot_control_input_adapter.cpp
    cockpit_display_renderer.cpp
)

# Set include directories
target_include_directories(pilot_interfaces PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/hal
)

# Link required libraries
target_link_libraries(pilot_interfaces PUBLIC
    afdm
    sensor_fusion
    flight_envelope_protection
    fms_interface
    navigation_database
    tcas_interface
    autopilot_system
    ${CMAKE_THREAD_LIBS_INIT}
)

# Set C++ standard
set_target_properties(pilot_interfaces PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# DO-178C compliance flags
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(pilot_interfaces PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
        -g
    )
elseif(CMAKE_BUILD_TYPE STREQUAL "Release")
    target_compile_options(pilot_interfaces PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Werror
        -O2
        -DNDEBUG
    )
endif()

# Install headers
install(FILES
    mode_control_panel.h
    mcp_fault_handler.h
    mcp_lamp_driver.h
    primary_flight_display.h
    navigation_display.h
    cockpit_display_coordinator.h
    ${CMAKE_SOURCE_DIR}/include/arinc664_display_driver.h
    ${CMAKE_SOURCE_DIR}/include/pilot_control_input_adapter.h
    ${CMAKE_SOURCE_DIR}/include/pilot_input_sample.h
    ${CMAKE_SOURCE_DIR}/include/cockpit_display_renderer.h
    DESTINATION include/pilot_interfaces
)
