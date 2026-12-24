# Tests directory CMakeLists.txt

# Enable Google Test and GMock
enable_testing()

# Test executable for data recording system
add_executable(test_data_recording_system
    test_data_recording_system.cpp
)

target_link_libraries(test_data_recording_system
    PRIVATE
    autopilot_system
    autopilot_drivers
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME DataRecordingSystemTests COMMAND test_data_recording_system)

# Test executable for autopilot mode transitions
add_executable(test_autopilot_mode_transitions
    test_autopilot_mode_transitions.cpp
)

target_link_libraries(test_autopilot_mode_transitions
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME AutopilotModeTransitionTests COMMAND test_autopilot_mode_transitions)

# Test executable for FMS integration
add_executable(test_fms_integration
    fms_integration_test.cpp
)

target_link_libraries(test_fms_integration
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME FMSIntegrationTests COMMAND test_fms_integration)

# Test executable for emergency descent system
add_executable(test_emergency_descent_system
    test_emergency_descent_system.cpp
)

target_link_libraries(test_emergency_descent_system
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME EmergencyDescentSystemTests COMMAND test_emergency_descent_system)

# Test executable for CAT III autoland enhancements
add_executable(test_autoland_cat3_enhancements
    test_autoland_cat3_enhancements.cpp
)

target_link_libraries(test_autoland_cat3_enhancements
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME AutolandCAT3Tests COMMAND test_autoland_cat3_enhancements)

# Test executable for mode transition handler
add_executable(test_mode_transition_handler
    test_mode_transition_handler.cpp
)

target_link_libraries(test_mode_transition_handler
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME ModeTransitionHandlerTests COMMAND test_mode_transition_handler)

# Test executable for autoland system
add_executable(test_autoland_system
    test_autoland_system.cpp
)

target_link_libraries(test_autoland_system
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME AutolandSystemTests COMMAND test_autoland_system)

# Test executable for aural alert system
add_executable(test_aural_alert_system
    test_aural_alert_system.cpp
)

target_link_libraries(test_aural_alert_system
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME AuralAlertSystemTests COMMAND test_aural_alert_system)

# Test executable for ARINC bus interfaces
add_executable(test_arinc_bus_interfaces
    test_arinc_bus_interfaces.cpp
)

target_link_libraries(test_arinc_bus_interfaces
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME ARINCBusInterfaceTests COMMAND test_arinc_bus_interfaces)

# Test executable for ARINC 429 Sensor Input Adapter (IR-FCC-01)
add_executable(test_arinc429_sensor_input_adapter
    test_arinc429_sensor_input_adapter.cpp
    test_arinc429_aoa_sps_flow.cpp
)

target_link_libraries(test_arinc429_sensor_input_adapter
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC429SensorInputAdapterTests COMMAND test_arinc429_sensor_input_adapter)

# Test executable for ARINC 429 INS/GPS Labels (IR-SIF-02)
add_executable(test_arinc429_ins_gps_labels
    test_arinc429_ins_gps_labels.cpp
)

target_link_libraries(test_arinc429_ins_gps_labels
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC429INSGPSLabelsTests COMMAND test_arinc429_ins_gps_labels)

# Test executable for ARINC 429 Air Data Labels (IR-SIF-01)
add_executable(test_arinc429_air_data_labels
    test_arinc429_air_data_labels.cpp
)

target_link_libraries(test_arinc429_air_data_labels
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC429AirDataLabelsTests COMMAND test_arinc429_air_data_labels)

# ARINC 629 Application Level Test Suite
# These tests provide equivalent coverage to ARINC 429 application level tests

# Test executable for ARINC 629 Message Types (IR-FCC-01, FR-FCC-02, PR-FCC-06)
add_executable(test_arinc629_message_types
    test_arinc629_message_types.cpp
)

target_link_libraries(test_arinc629_message_types
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC629MessageTypesTests COMMAND test_arinc629_message_types)

# Test executable for ARINC 629 FCC Integration (IR-FCC-01 through IR-FCC-06, PR-FCC-01, PR-FCC-02)
add_executable(test_arinc629_fcc_integration
    test_arinc629_fcc_integration.cpp
)

target_link_libraries(test_arinc629_fcc_integration
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC629FCCIntegrationTests COMMAND test_arinc629_fcc_integration)

# Test executable for ARINC 629 Stall Protection Integration (FR-SP-01 through FR-SP-08, PR-SP-01 through PR-SP-06, SR-SP-06)
add_executable(test_arinc629_stall_protection_integration
    test_arinc629_stall_protection_integration.cpp
)

target_link_libraries(test_arinc629_stall_protection_integration
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC629StallProtectionIntegrationTests COMMAND test_arinc629_stall_protection_integration)

# Test executable for ARINC 629 Failure Modes (SR-FCC-03 through SR-FCC-08, SR-SP-06, SR-SIF-07)
add_executable(test_arinc629_failure_modes
    test_arinc629_failure_modes.cpp
)

target_link_libraries(test_arinc629_failure_modes
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC629FailureModesTests COMMAND test_arinc629_failure_modes)

# Test executable for ARINC 629 Autopilot and FMS Integration (FR-AFDM-01 through FR-AFDM-08, IR-FCC-06)
add_executable(test_arinc629_autopilot_fms_integration
    test_arinc629_autopilot_fms_integration.cpp
)

target_link_libraries(test_arinc629_autopilot_fms_integration
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME ARINC629AutopilotFMSIntegrationTests COMMAND test_arinc629_autopilot_fms_integration)

# Test executable for jitter analysis
add_executable(test_jitter_analysis
    test_jitter_analysis.cpp
)

target_link_libraries(test_jitter_analysis
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME JitterAnalysisTests COMMAND test_jitter_analysis)

# Test executable for wind compensation
add_executable(test_wind_compensation
    wind_compensation_tests.cpp
)

target_link_libraries(test_wind_compensation
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME WindCompensationTests COMMAND test_wind_compensation)

# Test executable for VNAV path following
add_executable(test_vnav_path_following
    test_vnav_path_following.cpp
)

target_link_libraries(test_vnav_path_following
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME VNAVPathFollowingTests COMMAND test_vnav_path_following)

# Test executable for AFD ARINC 653 partition integration (DR-AFDM-03)
add_executable(test_afd_arinc653_integration
    autopilot_flight_director/test_afd_arinc653_integration.cpp
)

target_link_libraries(test_afd_arinc653_integration
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME AFD_ARINC653_IntegrationTests COMMAND test_afd_arinc653_integration)

# Test executable for sensor health maintenance interface (IR-SIF-06)
add_executable(test_sensor_health_maintenance_interface
    sensor_health_maintenance_interface_test.cpp
)

target_link_libraries(test_sensor_health_maintenance_interface
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME SensorHealthMaintenanceInterfaceTests COMMAND test_sensor_health_maintenance_interface)

# Test executable for DO-254 sensor interface board compliance (SR-SIF-03)
add_executable(test_sensor_interface_board_do254_compliance
    test_sensor_interface_board_do254_compliance.cpp
)

target_link_libraries(test_sensor_interface_board_do254_compliance
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME SensorInterfaceBoardDO254ComplianceTests COMMAND test_sensor_interface_board_do254_compliance)

# Test executable for DAL A sensor correction validator (SR-SIF-02)
add_executable(test_dal_a_sensor_correction_validator
    test_dal_a_sensor_correction_validator.cpp
)

target_link_libraries(test_dal_a_sensor_correction_validator
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME DALASensorCorrectionValidatorTests COMMAND test_dal_a_sensor_correction_validator)

# Test executable for DO-254 hardware design artifacts generator (CR-HW-01/CR-HW-02/CR-HW-03)
add_executable(test_hardware_design_artifacts_generator
    test_hardware_design_artifacts_generator.cpp
)

target_link_libraries(test_hardware_design_artifacts_generator
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME HardwareDesignArtifactsGeneratorTests COMMAND test_hardware_design_artifacts_generator)

# Test executable for hardware design review records generator (CR-HW-01/CR-HW-02/CR-HW-03)
add_executable(test_hardware_design_review_records_generator
    test_hardware_design_review_records_generator.cpp
)

target_link_libraries(test_hardware_design_review_records_generator
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME HardwareDesignReviewRecordsGeneratorTests COMMAND test_hardware_design_review_records_generator)

# Test executable for hardware verification test executor and evidence aggregator (CR-HW-01/CR-HW-02/CR-HW-03/CR-DEL-01/CR-DEL-04)
add_executable(test_hardware_verification_test_executor
    test_hardware_verification_test_executor.cpp
)

target_link_libraries(test_hardware_verification_test_executor
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
    OpenSSL::SSL
    OpenSSL::Crypto
)

add_test(NAME HardwareVerificationTestExecutorTests COMMAND test_hardware_verification_test_executor)

# Test executable for DO-254 evidence collectors (CR-HW-01/CR-HW-02/CR-HW-03/CR-DEL-02)
add_executable(test_do254_evidence_collectors
    test_do254_evidence_collectors.cpp
)

target_link_libraries(test_do254_evidence_collectors
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
    OpenSSL::SSL
    OpenSSL::Crypto
)

add_test(NAME DO254EvidenceCollectorsTests COMMAND test_do254_evidence_collectors)

# Test executable for flight test data correlation (VR-FCC-01, VR-FCC-03, VR-FCC-05)
add_executable(test_flight_test_data_correlation
    test_flight_test_data_correlation.cpp
)

target_link_libraries(test_flight_test_data_correlation
    PRIVATE
    autopilot_system
    flight_test
    GTest::gtest_main
    GTest::gmock
    pthread
    OpenSSL::SSL
    OpenSSL::Crypto
)

add_test(NAME FlightTestDataCorrelationTests COMMAND test_flight_test_data_correlation)

# Test executable for flight test file parser (CSV/DAT flight recorder data)
add_executable(test_flight_test_file_parser
    test_flight_test_file_parser.cpp
)

target_link_libraries(test_flight_test_file_parser
    PRIVATE
    autopilot_system
    flight_test
    GTest::gtest_main
    GTest::gmock
    pthread
    OpenSSL::SSL
    OpenSSL::Crypto
)

add_test(NAME FlightTestFileParserTests COMMAND test_flight_test_file_parser)

# Test executable for formal WCET analysis (CR-PT-05, DR-FCC-04)
add_executable(test_formal_wcet_analysis
    test_formal_wcet_analysis.cpp
)

target_link_libraries(test_formal_wcet_analysis
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME FormalWCETAnalysisTests COMMAND test_formal_wcet_analysis)

# Test executable for physical channel separation (SR-FCC-01, CR-SYS-05)
add_executable(test_physical_channel_separation
    test_physical_channel_separation.cpp
)

target_link_libraries(test_physical_channel_separation
    PRIVATE
    autopilot_system
    fcc
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME PhysicalChannelSeparationTests COMMAND test_physical_channel_separation)

# Test executable for floating point precision enforcement (PR-FCC-06, PR-FCC-07)
add_executable(test_floating_point_precision
    test_floating_point_precision.cpp
)

target_link_libraries(test_floating_point_precision
    PRIVATE
    autopilot_system
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME FloatingPointPrecisionTests COMMAND test_floating_point_precision)

# Test executable for common cause failure runtime detector (CR-SYS-05)
add_executable(test_common_cause_failure_runtime_detector
    test_common_cause_failure_runtime_detector.cpp
)

target_link_libraries(test_common_cause_failure_runtime_detector
    PRIVATE
    autopilot_system
    safety_monitors
    fcc
    GTest::gtest_main
    GTest::gmock
    pthread
)

add_test(NAME CommonCauseFailureRuntimeDetectorTests COMMAND test_common_cause_failure_runtime_detector)

# Add HAL tests subdirectory
add_subdirectory(hal)

# Set properties for all test executables
set_tests_properties(
    DataRecordingSystemTests
    AutopilotModeTransitionTests
    FMSIntegrationTests
    ModeTransitionHandlerTests
    AutolandSystemTests
    AuralAlertSystemTests
    ARINCBusInterfaceTests
    ARINC429SensorInputAdapterTests
    ARINC429INSGPSLabelsTests
    ARINC629MessageTypesTests
    ARINC629FCCIntegrationTests
    ARINC629StallProtectionIntegrationTests
    ARINC629FailureModesTests
    ARINC629AutopilotFMSIntegrationTests
    JitterAnalysisTests
    WindCompensationTests
    VNAVPathFollowingTests
    AFD_ARINC653_IntegrationTests
    SensorHealthMaintenanceInterfaceTests
    SensorInterfaceBoardDO254ComplianceTests
    DALASensorCorrectionValidatorTests
    HardwareDesignArtifactsGeneratorTests
    FlightTestDataCorrelationTests
    FlightTestFileParserTests
    FormalWCETAnalysisTests
    PhysicalChannelSeparationTests
    FloatingPointPrecisionTests
    CommonCauseFailureRuntimeDetectorTests
    PROPERTIES
    TIMEOUT 30
    LABELS "unit"
)