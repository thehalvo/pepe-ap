# Integration tests
# Create subdirectories for different component integration tests
add_subdirectory(fcc_flight_director)
add_subdirectory(sensor_data_fusion)
add_subdirectory(fep_stall_protection)

# Set compiler flags for integration tests
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# Add coverage flags if in Debug mode
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage")
endif()

# Build mock hardware integration example
add_executable(hardware_integration_example
    hardware_integration_example.cpp
)

target_include_directories(hardware_integration_example
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(hardware_integration_example
    gtest
    gtest_main
    pthread
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
)

# Add test to ctest
add_test(NAME HardwareIntegrationExample COMMAND hardware_integration_example)
