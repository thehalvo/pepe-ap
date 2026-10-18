# System-level tests for comprehensive validation

# Find Eigen3 for tests
find_package(Eigen3 REQUIRED NO_MODULE)

# Advanced Environmental Test
add_executable(advanced_environmental_test advanced_environmental_test.cpp)

target_include_directories(advanced_environmental_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(advanced_environmental_test
    flight_control_computer
    autopilot_flight_director
    sensor_fusion
    flight_envelope_protection
    stall_protection
    aircraft_configuration
    gtest
    gtest_main
    gmock
    pthread
    Eigen3::Eigen
)

# Add test to CTest
add_test(NAME AdvancedEnvironmentalTest COMMAND advanced_environmental_test)
set_tests_properties(AdvancedEnvironmentalTest PROPERTIES
    TIMEOUT 3600
    LABELS "system;environmental;long-duration"
)

# Set test environment variables for proper test execution
set_tests_properties(AdvancedEnvironmentalTest PROPERTIES
    ENVIRONMENT "GTEST_COLOR=1;GTEST_OUTPUT=xml:${CMAKE_BINARY_DIR}/test_results/"
)
