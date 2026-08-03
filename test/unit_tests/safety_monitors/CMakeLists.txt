# Safety Monitors Unit Tests CMakeLists.txt

# Create the test executable
add_executable(safety_monitors_tests
    runaway_control_analyzer_test.cpp
)

# Include directories
target_include_directories(safety_monitors_tests
    PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src/safety_monitors
)

# Link dependencies
target_link_libraries(safety_monitors_tests
    PRIVATE
    safety_monitors
    autopilot_system
    fcc
    hal
    gtest
    gtest_main
    pthread
)

# Register with CTest
add_test(
    NAME safety_monitors_tests
    COMMAND safety_monitors_tests
)

# DO-178C DAL A - full coverage required for safety-critical tests
set_target_properties(safety_monitors_tests PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)
