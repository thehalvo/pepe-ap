# Pilot Interfaces Unit Tests
cmake_minimum_required(VERSION 3.14)

# GTest is provided by parent CMakeLists via FetchContent
find_package(Threads REQUIRED)

# MCP Fault Handler Test
add_executable(mcp_fault_handler_test
    mcp_fault_handler_test.cpp
)

target_include_directories(mcp_fault_handler_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(mcp_fault_handler_test
    pilot_interfaces
    afdm
    gtest
    gtest_main
    Threads::Threads
)

# Set C++ standard
set_target_properties(mcp_fault_handler_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add to CTest
add_test(NAME MCPFaultHandlerTest COMMAND mcp_fault_handler_test)

add_executable(mcp_mode_input_test
    mcp_mode_input_test.cpp
)

target_include_directories(mcp_mode_input_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(mcp_mode_input_test
    pilot_interfaces
    afdm
    gtest
    gtest_main
    Threads::Threads
)

set_target_properties(mcp_mode_input_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

add_test(NAME MCPModeInputTest COMMAND mcp_mode_input_test)

# DO-178C coverage options
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(mcp_fault_handler_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
    target_link_options(mcp_fault_handler_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
endif()

# MCP Lamp Driver Test
add_executable(mcp_lamp_driver_test
    mcp_lamp_driver_test.cpp
)

target_include_directories(mcp_lamp_driver_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(mcp_lamp_driver_test
    pilot_interfaces
    afdm
    gtest
    gtest_main
    Threads::Threads
)

# Set C++ standard
set_target_properties(mcp_lamp_driver_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add to CTest
add_test(NAME MCPLampDriverTest COMMAND mcp_lamp_driver_test)

# DO-178C coverage options
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(mcp_lamp_driver_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
    target_link_options(mcp_lamp_driver_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
endif()

# ARINC 664 Display Driver Test (IR-AFDM-03)
add_executable(arinc664_display_driver_test
    arinc664_display_driver_test.cpp
)

target_include_directories(arinc664_display_driver_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/hal
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(arinc664_display_driver_test
    pilot_interfaces
    afdm
    gtest
    gtest_main
    gmock
    Threads::Threads
)

# Set C++ standard
set_target_properties(arinc664_display_driver_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add to CTest
add_test(NAME ARINC664DisplayDriverTest COMMAND arinc664_display_driver_test)

# DO-178C coverage options
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(arinc664_display_driver_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
    target_link_options(arinc664_display_driver_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
endif()

# FEP Display Status Integration Test (IR-FEP-03)
add_executable(fep_display_status_integration_test
    ${CMAKE_SOURCE_DIR}/test/fep_display_status_integration_test.cpp
)

target_include_directories(fep_display_status_integration_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/include/hal
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(fep_display_status_integration_test
    autopilot_system
    flight_envelope_protection
    pilot_interfaces
    gtest
    gtest_main
    gmock
    Threads::Threads
)

# Set C++ standard
set_target_properties(fep_display_status_integration_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add to CTest
add_test(NAME FEPDisplayStatusIntegrationTest COMMAND fep_display_status_integration_test)

add_executable(cockpit_sensor_failure_annunciation_test
    cockpit_sensor_failure_annunciation_test.cpp
)

target_include_directories(cockpit_sensor_failure_annunciation_test PRIVATE
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/pilot_interfaces
    ${GTEST_INCLUDE_DIRS}
)

target_link_libraries(cockpit_sensor_failure_annunciation_test
    autopilot_system
    pilot_interfaces
    gtest
    gtest_main
    Threads::Threads
)

set_target_properties(cockpit_sensor_failure_annunciation_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

add_test(NAME CockpitSensorFailureAnnunciationTest
    COMMAND cockpit_sensor_failure_annunciation_test)

# DO-178C coverage options
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_options(fep_display_status_integration_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
    target_link_options(fep_display_status_integration_test PRIVATE
        -fprofile-arcs
        -ftest-coverage
    )
endif()
