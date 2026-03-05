# MC/DC Coverage Tests for DAL A Components
# These tests are specifically designed to achieve 100% MC/DC coverage
# as required by DO-178C for Design Assurance Level A software

cmake_minimum_required(VERSION 3.14)

# Include required headers
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src
    ${PROJECT_SOURCE_DIR}/test
)

# MC/DC test for Flight Envelope Protection
add_executable(mcdc_fep_test
    mcdc_fep_test.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/enhanced_fep_with_metrics.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/standard_fep.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/limit_detection/limit_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/override_logic/override_controller.cpp
    ${PROJECT_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
)

target_link_libraries(mcdc_fep_test
    gtest_main
    ${CMAKE_THREAD_LIBS_INIT}
)

# MC/DC test for Stall Protection System
add_executable(mcdc_sps_test
    mcdc_sps_test.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/standard_sps.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stall_detection/stall_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stall_detection/predictive_stall_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stick_shaker_pusher/stick_shaker_pusher.cpp
    ${PROJECT_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
)

target_link_libraries(mcdc_sps_test
    gtest_main
    ${CMAKE_THREAD_LIBS_INIT}
)

# Comprehensive MC/DC test for Stall Protection System (DAL A)
add_executable(mcdc_sps_comprehensive_test
    mcdc_sps_comprehensive_test.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/standard_sps.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stall_detection/stall_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stall_detection/predictive_stall_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/stick_shaker_pusher/stick_shaker_pusher.cpp
    ${PROJECT_SOURCE_DIR}/src/configuration/aircraft_configuration.cpp
    ${PROJECT_SOURCE_DIR}/src/warning_system.cpp
    ${PROJECT_SOURCE_DIR}/src/certification.cpp
    ${PROJECT_SOURCE_DIR}/src/timing_validation.cpp
    ${PROJECT_SOURCE_DIR}/src/logger.cpp
    ${PROJECT_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
)

target_link_libraries(mcdc_sps_comprehensive_test
    gtest_main
    ${CMAKE_THREAD_LIBS_INIT}
)

# MC/DC test for SPS MC/DC Coverage Reporter
add_executable(test_sps_mcdc_coverage_reporter
    test_sps_mcdc_coverage_reporter.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/sps_mcdc_coverage_reporter.cpp
    ${PROJECT_SOURCE_DIR}/src/stall_protection/standard_sps.cpp
    ${PROJECT_SOURCE_DIR}/src/certification/mcdc_coverage_tool_adapter.cpp
    ${PROJECT_SOURCE_DIR}/src/certification.cpp
    ${PROJECT_SOURCE_DIR}/test/test_utils.cpp
)

target_link_libraries(test_sps_mcdc_coverage_reporter
    gtest_main
    stall_protection
    ${CMAKE_THREAD_LIBS_INIT}
)

# MC/DC test for FEP MC/DC Coverage Reporter (SR-FEP-02)
add_executable(test_fep_mcdc_coverage_reporter
    test_fep_mcdc_coverage_reporter.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/fep_mcdc_coverage_reporter.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection/standard_fep.cpp
    ${PROJECT_SOURCE_DIR}/src/certification/mcdc_coverage_tool_adapter.cpp
    ${PROJECT_SOURCE_DIR}/src/certification.cpp
)

target_link_libraries(test_fep_mcdc_coverage_reporter
    gtest_main
    flight_envelope_protection
    ${CMAKE_THREAD_LIBS_INIT}
)

# MC/DC test for Flight Control Computers
add_executable(mcdc_fcc_test
    mcdc_fcc_test.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_control_computers/flight_control_computer.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_control_computers/flight_control_computer_enhanced.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_control_computers/redundancy_management/redundancy_manager.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_control_computers/fault_detection_and_isolation/fault_detector.cpp
    ${PROJECT_SOURCE_DIR}/src/flight_control_computers/pitch_roll_yaw_control_laws/control_law_manager.cpp
    ${PROJECT_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
)

target_link_libraries(mcdc_fcc_test
    gtest_main
    ${CMAKE_THREAD_LIBS_INIT}
)

# MC/DC test for Sensor Interface Modules (VR-SIF-02)
add_executable(mcdc_sensor_interface_test
    mcdc_sensor_interface_test.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/sensor_interface.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/sensor_validation_manager.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/sensor_redundancy.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/sensor_fallback_manager.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/sensor_reasonableness_bounds.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/data_fusion_filters/data_fusion_manager.cpp
    ${PROJECT_SOURCE_DIR}/src/sensor_interfaces_data_fusion/data_fusion_filters/kalman_filter.cpp
    ${PROJECT_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
)

target_link_libraries(mcdc_sensor_interface_test
    gtest_main
    ${CMAKE_THREAD_LIBS_INIT}
)

# Register tests with CTest
add_test(NAME MCDC_FEP_Test COMMAND mcdc_fep_test)
add_test(NAME MCDC_SPS_Test COMMAND mcdc_sps_test)
add_test(NAME MCDC_SPS_Comprehensive_Test COMMAND mcdc_sps_comprehensive_test)
add_test(NAME Test_SPS_MCDC_Coverage_Reporter COMMAND test_sps_mcdc_coverage_reporter)
add_test(NAME Test_FEP_MCDC_Coverage_Reporter COMMAND test_fep_mcdc_coverage_reporter)
add_test(NAME MCDC_FCC_Test COMMAND mcdc_fcc_test)
add_test(NAME MCDC_SensorInterface_Test COMMAND mcdc_sensor_interface_test)

# Set test properties for MC/DC analysis
set_tests_properties(MCDC_FEP_Test PROPERTIES
    LABELS "MCDC;DAL_A;FEP"
    TIMEOUT 300
)

set_tests_properties(MCDC_SPS_Test PROPERTIES
    LABELS "MCDC;DAL_A;SPS"
    TIMEOUT 300
)

set_tests_properties(MCDC_SPS_Comprehensive_Test PROPERTIES
    LABELS "MCDC;DAL_A;SPS;COMPREHENSIVE"
    TIMEOUT 600
)

set_tests_properties(MCDC_FCC_Test PROPERTIES
    LABELS "MCDC;DAL_A;FCC"
    TIMEOUT 300
)

set_tests_properties(MCDC_SensorInterface_Test PROPERTIES
    LABELS "MCDC;DAL_A;DAL_B;SIF;VR-SIF-02"
    TIMEOUT 300
)

set_tests_properties(Test_SPS_MCDC_Coverage_Reporter PROPERTIES
    LABELS "MCDC;DAL_A;SPS;REPORTER;SR-SP-02"
    TIMEOUT 300
)

set_tests_properties(Test_FEP_MCDC_Coverage_Reporter PROPERTIES
    LABELS "MCDC;DAL_A;FEP;REPORTER;SR-FEP-02"
    TIMEOUT 300
)

# Custom target to run only MC/DC tests
add_custom_target(run_mcdc_tests
    COMMAND ${CMAKE_CTEST_COMMAND} --label-regex "MCDC"
    DEPENDS mcdc_fep_test mcdc_sps_test mcdc_sps_comprehensive_test mcdc_fcc_test mcdc_sensor_interface_test test_sps_mcdc_coverage_reporter test_fep_mcdc_coverage_reporter
    COMMENT "Running MC/DC coverage tests for DAL A components"
)

# Custom target to run MC/DC tests and generate coverage
add_custom_target(mcdc_test_and_coverage
    COMMAND ${CMAKE_CTEST_COMMAND} --label-regex "MCDC"
    COMMAND ${CMAKE_COMMAND} -E echo "Generating MC/DC coverage analysis..."
    COMMAND python3 ${PROJECT_SOURCE_DIR}/tools/mcdc_analysis_tool.py
            --build-dir ${CMAKE_BINARY_DIR}
            --output ${CMAKE_BINARY_DIR}/mcdc_coverage_report.json
    DEPENDS mcdc_fep_test mcdc_sps_test mcdc_sps_comprehensive_test mcdc_fcc_test mcdc_sensor_interface_test test_sps_mcdc_coverage_reporter test_fep_mcdc_coverage_reporter
    COMMENT "Running MC/DC tests and generating coverage analysis"
)