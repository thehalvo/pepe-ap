# Acceptance Tests for Autopilot Flight Director & Mode Manager
cmake_minimum_required(VERSION 3.10)

add_executable(stall_protection_configuration_envelope_test
    stall_protection_configuration_envelope_test.cpp
)
target_link_libraries(stall_protection_configuration_envelope_test PRIVATE
    GTest::gtest_main
    sps_lib
)
add_test(
    NAME stall_protection_configuration_envelope_test
    COMMAND stall_protection_configuration_envelope_test
)
set_tests_properties(stall_protection_configuration_envelope_test PROPERTIES
    TIMEOUT 180
    LABELS "VR-SP-05;DR-SP-01"
)

# Add acceptance test executable
add_executable(autopilot_acceptance_tests
    autopilot_acceptance_test_suite.cpp
    flight_envelope_boundary_testing.cpp
    off_nominal_condition_tests.cpp
    display_annunciation_instrumentation.cpp
)

# Include directories
target_include_directories(autopilot_acceptance_tests PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/include/autopilot_flight_director_mode_manager
    ${PROJECT_SOURCE_DIR}/include/flight_envelope_protection
    ${PROJECT_SOURCE_DIR}/include/sensor_interfaces
    ${PROJECT_SOURCE_DIR}/include/flight_control_computer
    ${PROJECT_SOURCE_DIR}/include/pilot_interfaces
    ${PROJECT_SOURCE_DIR}/test
    ${GTEST_INCLUDE_DIRS}
    ${GMOCK_INCLUDE_DIRS}
)

# Link libraries
target_link_libraries(autopilot_acceptance_tests
    autopilot_lib
    flight_envelope_protection_lib
    sensor_interfaces_lib
    flight_control_computer_lib
    pilot_interfaces_lib
    test_utilities_lib
    certification_test_lib
    hil_test_framework_lib
    comprehensive_fault_injection_lib
    gtest
    gmock
    pthread
)

# Set C++ standard
set_target_properties(autopilot_acceptance_tests PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Enable strict compilation for certification
target_compile_options(autopilot_acceptance_tests PRIVATE
    -Wall
    -Wextra
    -Werror
    -pedantic
    -O2
)

# Add test to CTest
add_test(
    NAME AutopilotAcceptanceTests
    COMMAND autopilot_acceptance_tests
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/test
)

# Set test properties for certification
set_tests_properties(AutopilotAcceptanceTests PROPERTIES
    TIMEOUT 3600  # 1 hour timeout for comprehensive testing
    ENVIRONMENT "DO178C_LEVEL=A;TEST_MODE=CERTIFICATION"
)

# Custom target for running acceptance tests with detailed output
add_custom_target(run_acceptance_tests
    COMMAND ${CMAKE_CTEST_COMMAND} -V -R "AutopilotAcceptanceTests"
    DEPENDS autopilot_acceptance_tests
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Running Autopilot Acceptance Tests for DO-178C Certification"
)

# Generate test coverage report for acceptance tests
if(CMAKE_BUILD_TYPE STREQUAL "Debug" AND ENABLE_COVERAGE)
    add_custom_target(acceptance_coverage
        COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/acceptance_coverage
        COMMAND lcov --capture --directory ${CMAKE_BINARY_DIR} --output-file acceptance_coverage.info
        COMMAND lcov --remove acceptance_coverage.info '/usr/*' --output-file acceptance_coverage.info
        COMMAND lcov --remove acceptance_coverage.info '*/test/*' --output-file acceptance_coverage.info
        COMMAND genhtml acceptance_coverage.info --output-directory ${CMAKE_BINARY_DIR}/acceptance_coverage
        DEPENDS run_acceptance_tests
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
        COMMENT "Generating acceptance test coverage report"
    )
endif()

# Install test artifacts for certification package
install(
    FILES
        ${CMAKE_BINARY_DIR}/autopilot_acceptance_test_results.xml
        ${CMAKE_BINARY_DIR}/autopilot_acceptance_test_report.pdf
        ${CMAKE_BINARY_DIR}/autopilot_acceptance_test_report.html
    DESTINATION ${CMAKE_INSTALL_PREFIX}/certification/acceptance_tests
    OPTIONAL
)

# Install test logs
install(
    DIRECTORY ${CMAKE_BINARY_DIR}/test_logs/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/certification/acceptance_tests/logs
    OPTIONAL
)
