# Integration tests
# Create subdirectories for different component integration tests
add_subdirectory(fcc_flight_director)
add_subdirectory(sensor_data_fusion)
add_subdirectory(fep_stall_protection)

# Set compiler flags for integration tests
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# Use Eigen3 include directory set by parent test/CMakeLists.txt
# EIGEN3_INCLUDE_DIR is already set by the parent CMakeLists

# Build mock hardware integration example
add_executable(hardware_integration_example
    hardware_integration_example.cpp
)

target_include_directories(hardware_integration_example
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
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

# Build autopilot handover integration test
add_executable(autopilot_handover_integration_test
    test_autopilot_handover_integration.cpp
)

target_include_directories(autopilot_handover_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(autopilot_handover_integration_test
    gtest
    gtest_main
    pthread
    autopilot_flight_director
    flight_control_computer
    sensor_interface
)

add_test(NAME AutopilotHandoverIntegrationTest COMMAND autopilot_handover_integration_test)
set_tests_properties(AutopilotHandoverIntegrationTest PROPERTIES
    ENVIRONMENT "AP_HARDWARE_MODE=simulation;AP_AUDIO_BACKEND=simulator;SDL_AUDIODRIVER=dummy"
    LABELS "VR-AFDM-01;VR-AFDM-02;PR-AFDM-02"
)

add_executable(afdm_application_scenarios_test
    afdm_application_scenarios_test.cpp
)

target_link_libraries(afdm_application_scenarios_test
    PRIVATE
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    fcc
    pilot_interfaces
)

add_test(NAME AFDMApplicationScenariosTest COMMAND afdm_application_scenarios_test)
set_tests_properties(AFDMApplicationScenariosTest PROPERTIES
    TIMEOUT 10
    ENVIRONMENT "AP_HARDWARE_MODE=simulation;AP_AUDIO_BACKEND=simulator;SDL_AUDIODRIVER=dummy;AP_ARINC653_MODE=disabled"
    LABELS "VR-AFDM-01;VR-AFDM-02;FR-AFDM-01;FR-AFDM-03;FR-AFDM-05;FR-AFDM-07;IR-AFDM-01;IR-AFDM-02;IR-AFDM-06;PR-AFDM-01;PR-AFDM-02;PR-AFDM-03;SR-AFDM-05;SR-AFDM-06;application"
)

# Build flight dynamics certification test
add_executable(flight_dynamics_certification_test
    flight_dynamics_certification_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/mock_aircraft_simulation.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(flight_dynamics_certification_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(flight_dynamics_certification_test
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

# Enhanced Sensor Fusion integration test
add_executable(enhanced_sensor_fusion_integration_test
    enhanced_sensor_fusion_integration_test.cpp
)

target_include_directories(enhanced_sensor_fusion_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(enhanced_sensor_fusion_integration_test
    gtest
    gtest_main
    pthread
    sensor_interface
    data_fusion
)

# Time Synchronization integration test
add_executable(time_sync_integration_test
    time_sync_integration_test.cpp
)

target_include_directories(time_sync_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(time_sync_integration_test
    gtest
    gtest_main
    pthread
    sensor_interface
    data_fusion
)

# HIL Comprehensive Test
add_executable(hil_comprehensive_test
    hil_comprehensive_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(hil_comprehensive_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(hil_comprehensive_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
)

# Integration Interfaces Test
add_executable(integration_interfaces_test
    ${CMAKE_SOURCE_DIR}/test/test_integration_interfaces.cpp
)

target_include_directories(integration_interfaces_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(integration_interfaces_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

# FEP Performance Requirements Integration Test
add_executable(fep_performance_requirements_test
    fep_performance_requirements_test.cpp
)

target_include_directories(fep_performance_requirements_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(fep_performance_requirements_test
    gtest
    gtest_main
    pthread
    flight_envelope_protection
    configuration
    warning_system
)

# Stall Protection Performance Requirements Integration Test
add_executable(stall_protection_performance_test
    stall_protection_performance_test.cpp
)

target_include_directories(stall_protection_performance_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(stall_protection_performance_test
    gtest
    gtest_main
    pthread
    stall_protection
    flight_envelope_protection
    configuration
)

# HIL Sensor Fault Injection Test
add_executable(hil_sensor_fault_injection_test
    hil_sensor_fault_injection_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(hil_sensor_fault_injection_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(hil_sensor_fault_injection_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
    certification_test_utilities
)

# HIL Near-Stall Condition Test
add_executable(hil_near_stall_condition_test
    hil_near_stall_condition_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(hil_near_stall_condition_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(hil_near_stall_condition_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
    configuration
)

# HIL Maximum Operating Speed Test
add_executable(hil_maximum_operating_speed_test
    hil_maximum_operating_speed_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(hil_maximum_operating_speed_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(hil_maximum_operating_speed_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
    warning_system
)

# HIL High Bank Angle Test
add_executable(hil_high_bank_angle_test
    hil_high_bank_angle_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
    ${CMAKE_SOURCE_DIR}/test/enhanced_sensor_models.cpp
)

target_include_directories(hil_high_bank_angle_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(hil_high_bank_angle_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
    configuration
)

# Add tests to ctest
add_test(NAME HardwareIntegrationExample COMMAND hardware_integration_example)
add_test(NAME FlightDynamicsCertificationTest COMMAND flight_dynamics_certification_test)
add_test(NAME EnhancedSensorFusionIntegrationTest COMMAND enhanced_sensor_fusion_integration_test)
add_test(NAME TimeSyncIntegrationTest COMMAND time_sync_integration_test)
add_test(NAME HILComprehensiveTest COMMAND hil_comprehensive_test)
add_test(NAME IntegrationInterfacesTest COMMAND integration_interfaces_test)
add_test(NAME FEPPerformanceRequirementsTest COMMAND fep_performance_requirements_test)
add_test(NAME StallProtectionPerformanceTest COMMAND stall_protection_performance_test)
add_test(NAME HILSensorFaultInjectionTest COMMAND hil_sensor_fault_injection_test)
add_test(NAME HILNearStallConditionTest COMMAND hil_near_stall_condition_test)
add_test(NAME HILMaximumOperatingSpeedTest COMMAND hil_maximum_operating_speed_test)
add_test(NAME HILHighBankAngleTest COMMAND hil_high_bank_angle_test)

# Windshear Escape Guidance Test
add_executable(windshear_escape_guidance_test
    ${CMAKE_SOURCE_DIR}/test/test_windshear_escape_guidance.cpp
)

target_include_directories(windshear_escape_guidance_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(windshear_escape_guidance_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
    flight_envelope_protection
    stall_protection
    weather_radar_interface
    aural_alert_system
)

add_test(NAME WindshearEscapeGuidanceTest COMMAND windshear_escape_guidance_test)

# SPS-FEP Coordination Verification Test
add_executable(test_sps_fep_coordination_verification
    test_sps_fep_coordination_verification.cpp
    ${CMAKE_SOURCE_DIR}/src/stall_protection/sps_fep_coordination_verifier.cpp
)

target_include_directories(test_sps_fep_coordination_verification
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(test_sps_fep_coordination_verification
    gtest
    gtest_main
    pthread
    stall_protection
    flight_envelope_protection
)

add_test(NAME SPSFEPCoordinationVerificationTest COMMAND test_sps_fep_coordination_verification)

# MCP FMS Mode Annunciation Integration Test
# Tests complete chain: MCP button press -> FMS validation -> mode transition -> annunciation timing
add_executable(mcp_fms_mode_annunciation_integration_test
    mcp_fms_mode_annunciation_integration_test.cpp
)

target_include_directories(mcp_fms_mode_annunciation_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(mcp_fms_mode_annunciation_integration_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    pilot_interfaces
    fms_interface
    flight_control_computer
    sensor_interface
    data_fusion
)

add_test(NAME MCPFMSModeAnnunciationIntegrationTest COMMAND mcp_fms_mode_annunciation_integration_test)

add_executable(fms_guidance_activation_test
    fms_guidance_activation_test.cpp
)

target_include_directories(fms_guidance_activation_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(fms_guidance_activation_test
    gtest
    gtest_main
    pthread
    autopilot_system
    autopilot_flight_director
    fms_interface
    navigation_database
)

add_test(NAME FMSGuidanceActivationTest COMMAND fms_guidance_activation_test)

# Dual Redundant FCC System Integration Test
# Tests complete dual-redundant FCC system end-to-end with both channels operating
# through complete flight scenarios with synchronization, failover, and cross-monitoring
add_executable(dual_redundant_fcc_system_integration_test
    dual_redundant_fcc_system_integration_test.cpp
)

target_include_directories(dual_redundant_fcc_system_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(dual_redundant_fcc_system_integration_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    data_fusion
)

add_test(NAME DualRedundantFCCSystemIntegrationTest COMMAND dual_redundant_fcc_system_integration_test)
