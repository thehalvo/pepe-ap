# HAL test files
set(HAL_TEST_SOURCES
    test_hal_integration.cpp
    test_canfd_hal_interface.cpp
    test_stick_shaker_motor_hal.cpp
    test_stick_pusher_motor_hal.cpp
    ../../src/logger.cpp
)

# Create HAL test executable
add_executable(test_hal ${HAL_TEST_SOURCES})

# Link test executable to required libraries
target_link_libraries(test_hal
    PRIVATE
    hal
    sensor_fusion
    stall_protection
    gtest
    gtest_main
    pthread
)

# Add the tests to CTest
add_test(NAME HALIntegrationTest COMMAND test_hal)

# Set test properties
set_tests_properties(HALIntegrationTest PROPERTIES
    TIMEOUT 60
    LABELS "HAL;Integration"
)
