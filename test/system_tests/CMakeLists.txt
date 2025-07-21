# System-level tests for comprehensive validation

# Advanced Environmental Test
add_executable(advanced_environmental_test advanced_environmental_test.cpp)
target_link_libraries(advanced_environmental_test
    ap_flight_control_computer
    ap_autopilot_flight_director
    ap_sensor_interfaces_data_fusion
    ap_flight_envelope_protection
    ap_stall_protection
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    pthread
)

# Add test to CTest
add_test(NAME AdvancedEnvironmentalTest COMMAND advanced_environmental_test)
set_tests_properties(AdvancedEnvironmentalTest PROPERTIES
    TIMEOUT 300  # 5 minutes timeout for long-duration tests
    LABELS "system;environmental;long-duration"
)

# Set test environment variables for proper test execution
set_tests_properties(AdvancedEnvironmentalTest PROPERTIES
    ENVIRONMENT "GTEST_COLOR=1;GTEST_OUTPUT=xml:${CMAKE_BINARY_DIR}/test_results/"
)
