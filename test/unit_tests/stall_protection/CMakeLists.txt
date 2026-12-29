# Stall Protection System unit tests
add_executable(sps_test sps_test.cpp)
target_link_libraries(sps_test PRIVATE 
    gtest 
    gtest_main
    sps_lib
)

# Register the test
add_test(NAME sps_test COMMAND sps_test)
set_tests_properties(sps_test PROPERTIES LABELS "IR-SP-01;IR-SP-04;SR-SP-05;SR-SP-06;SR-SP-07")

add_executable(aoa_sensor_voting_test aoa_sensor_voting_test.cpp)
target_link_libraries(aoa_sensor_voting_test PRIVATE
    GTest::gtest_main
    sps_lib
)
add_test(NAME aoa_sensor_voting_test COMMAND aoa_sensor_voting_test)
set_tests_properties(aoa_sensor_voting_test PROPERTIES
    LABELS "VR-SP-05;SR-SP-05;SR-SIF-06;SR-SIF-07"
)

add_executable(sps_flight_data_recorder_integration_test
    sps_flight_data_recorder_test.cpp)
target_link_libraries(sps_flight_data_recorder_integration_test PRIVATE
    gtest
    gtest_main
    autopilot_system
)
add_test(NAME sps_flight_data_recorder_integration_test
    COMMAND sps_flight_data_recorder_integration_test)

add_executable(stick_pusher_hardware_availability_test
    stick_pusher_hardware_availability_test.cpp)
target_link_libraries(stick_pusher_hardware_availability_test PRIVATE
    gtest
    gtest_main
    sps_lib
)
add_test(NAME stick_pusher_hardware_availability_test
    COMMAND stick_pusher_hardware_availability_test)

# Stick Shaker/Pusher unit tests
add_executable(stick_shaker_pusher_test stick_shaker_pusher_test.cpp)
target_link_libraries(stick_shaker_pusher_test PRIVATE 
    gtest 
    gtest_main
    sps_lib
)

# Register the test
add_test(NAME stick_shaker_pusher_test COMMAND stick_shaker_pusher_test)

# Enhanced SPS tests
add_executable(test_enhanced_sps test_enhanced_sps.cpp)
target_link_libraries(test_enhanced_sps PRIVATE 
    gtest 
    gtest_main
    sps_lib
)

# Register the test
add_test(NAME test_enhanced_sps COMMAND test_enhanced_sps)

# Pitch Rate Monitoring unit tests
add_executable(pitch_rate_monitoring_test pitch_rate_monitoring_test.cpp)
target_link_libraries(pitch_rate_monitoring_test PRIVATE 
    gtest 
    gtest_main
    sps_lib
)

# Register the test
add_test(NAME pitch_rate_monitoring_test COMMAND pitch_rate_monitoring_test)

# AoA Reduction Rate unit tests
add_executable(aoa_reduction_rate_test aoa_reduction_rate_test.cpp)
target_link_libraries(aoa_reduction_rate_test PRIVATE 
    gtest 
    gtest_main
    sps_lib
)

# Register the test
add_test(NAME aoa_reduction_rate_test COMMAND aoa_reduction_rate_test)

# SPS Reversionary Behavior unit tests
add_executable(sps_reversionary_behavior_test sps_reversionary_behavior_test.cpp)
target_link_libraries(sps_reversionary_behavior_test PRIVATE
    gtest
    gtest_main
    stall_protection
    autopilot_flight_director_lib
    flight_control_computers_lib
    mock_hardware_lib
)

# Register the test
add_test(NAME sps_reversionary_behavior_test COMMAND sps_reversionary_behavior_test)

# Stick Pusher Force Calibration unit tests
add_executable(stick_pusher_force_calibration_test stick_pusher_force_calibration_test.cpp)
target_link_libraries(stick_pusher_force_calibration_test PRIVATE
    gtest
    gtest_main
    stall_protection
    flight_control_computers_lib
)

# Register the test
add_test(NAME stick_pusher_force_calibration_test COMMAND stick_pusher_force_calibration_test)

# Stick Pusher Force Calibration Validator unit tests
add_executable(stick_pusher_force_calibration_validator_test stick_pusher_force_calibration_validator_test.cpp)
target_link_libraries(stick_pusher_force_calibration_validator_test PRIVATE
    gtest
    gtest_main
    stall_protection
    flight_control_computers_lib
    certification_framework_lib
)

# Register the test
add_test(NAME stick_pusher_force_calibration_validator_test COMMAND stick_pusher_force_calibration_validator_test)

# SPS Warning Duration Validation unit tests
add_executable(sps_warning_duration_validation_test sps_warning_duration_validation_test.cpp)
target_link_libraries(sps_warning_duration_validation_test PRIVATE
    gtest
    gtest_main
    stall_protection
    certification_framework_lib
)

# Register the test
add_test(NAME sps_warning_duration_validation_test COMMAND sps_warning_duration_validation_test)

# SPS Warning Threshold Accuracy Validation unit tests (PR-SP-06)
add_executable(sps_warning_threshold_accuracy_test sps_warning_threshold_accuracy_test.cpp)
target_link_libraries(sps_warning_threshold_accuracy_test PRIVATE
    gtest
    gtest_main
    stall_protection
    certification_framework_lib
)

# Register the test
add_test(NAME sps_warning_threshold_accuracy_test COMMAND sps_warning_threshold_accuracy_test)

# DR-SP-04: Airspeed Backup Stall Warning unit tests
add_executable(airspeed_backup_stall_warning_test airspeed_backup_stall_warning_test.cpp)
target_link_libraries(airspeed_backup_stall_warning_test PRIVATE
    gtest
    gtest_main
    gmock
    stall_protection
    warning_system_lib
    certification_framework_lib
)

# Register the test
add_test(NAME airspeed_backup_stall_warning_test COMMAND airspeed_backup_stall_warning_test)

# SR-SP-06: SPS Failure Annunciation unit tests
add_executable(sps_failure_annunciation_test sps_failure_annunciation_test.cpp)
target_link_libraries(sps_failure_annunciation_test PRIVATE
    gtest
    gtest_main
    gmock
    stall_protection
    warning_system_lib
    certification_framework_lib
)

# Register the test
add_test(NAME sps_failure_annunciation_test COMMAND sps_failure_annunciation_test)

# PR-SP-04: Stick Pusher Pitch Reduction Rate Validation unit tests
add_executable(stick_pusher_pitch_reduction_rate_validation_test stick_pusher_pitch_reduction_rate_validation_test.cpp)
target_link_libraries(stick_pusher_pitch_reduction_rate_validation_test PRIVATE
    gtest
    gtest_main
    gmock
    stall_protection
    flight_control_computers_lib
    certification_framework_lib
)

# Register the test
add_test(NAME stick_pusher_pitch_reduction_rate_validation_test COMMAND stick_pusher_pitch_reduction_rate_validation_test)

# FR-SP-06: SPS Autopilot Coordination unit tests
add_executable(sps_autopilot_coordination_test sps_autopilot_coordination_test.cpp)
target_link_libraries(sps_autopilot_coordination_test PRIVATE
    gtest
    gtest_main
    gmock
    stall_protection
    autopilot_flight_director_lib
    flight_control_computers_lib
    certification_framework_lib
)

# Register the test
add_test(NAME sps_autopilot_coordination_test COMMAND sps_autopilot_coordination_test)

add_executable(sps_autopilot_interface_test sps_autopilot_interface_test.cpp)
target_link_libraries(sps_autopilot_interface_test PRIVATE
    gtest
    gtest_main
    autopilot_system
)

add_test(NAME sps_autopilot_interface_test COMMAND sps_autopilot_interface_test)

# SR-SP-05: SPS Sensor Fusion Interface unit tests
add_executable(sps_sensor_fusion_interface_test sps_sensor_fusion_interface_test.cpp)
target_link_libraries(sps_sensor_fusion_interface_test PRIVATE
    gtest
    gtest_main
    gmock
    stall_protection
    sensor_fusion
    certification_framework_lib
)

# Register the test
add_test(NAME sps_sensor_fusion_interface_test COMMAND sps_sensor_fusion_interface_test)

add_executable(stall_aoa_fallback_test stall_aoa_fallback_test.cpp)
target_link_libraries(stall_aoa_fallback_test PRIVATE
    gtest
    gtest_main
    sps_lib
)
add_test(NAME stall_aoa_fallback_test COMMAND stall_aoa_fallback_test)

# CR-PT-05: SPS WCET Instrumentation unit tests
add_executable(sps_wcet_instrumentation_test sps_wcet_instrumentation_test.cpp)
target_link_libraries(sps_wcet_instrumentation_test PRIVATE
    gtest
    gtest_main
    stall_protection
    certification_framework_lib
)

# Register the test
add_test(NAME sps_wcet_instrumentation_test COMMAND sps_wcet_instrumentation_test)

# PR-SP-05: SPS Flight Condition Threshold Mapper unit tests
add_executable(sps_flight_condition_threshold_mapper_test sps_flight_condition_threshold_mapper_test.cpp)
target_link_libraries(sps_flight_condition_threshold_mapper_test PRIVATE
    gtest
    gtest_main
    stall_protection
    flight_envelope_protection
    certification_framework_lib
)

# Register the test
add_test(NAME sps_flight_condition_threshold_mapper_test COMMAND sps_flight_condition_threshold_mapper_test)

# DR-SP-01: SPS Deep Stall Threshold Specification unit tests
add_executable(sps_deep_stall_threshold_specification_test sps_deep_stall_threshold_specification_test.cpp)
target_link_libraries(sps_deep_stall_threshold_specification_test PRIVATE
    gtest
    gtest_main
    stall_protection
    certification_framework_lib
)

# Register the test
add_test(NAME sps_deep_stall_threshold_specification_test COMMAND sps_deep_stall_threshold_specification_test)

# Bayesian Stall Confidence Model unit tests
add_executable(bayesian_stall_confidence_model_test bayesian_stall_confidence_model_test.cpp)
target_link_libraries(bayesian_stall_confidence_model_test PRIVATE
    gtest
    gtest_main
    stall_protection
    sensor_fusion
    certification_framework_lib
)

# Register the test
add_test(NAME bayesian_stall_confidence_model_test COMMAND bayesian_stall_confidence_model_test)
