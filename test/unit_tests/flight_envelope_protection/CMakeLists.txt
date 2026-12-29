# Flight Envelope Protection unit tests
add_executable(fep_test fep_test.cpp)
target_link_libraries(fep_test PRIVATE 
    gtest 
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Safety Allocation unit tests
add_executable(fep_safety_allocation_test fep_safety_allocation_test.cpp)
target_link_libraries(fep_safety_allocation_test PRIVATE 
    gtest 
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Performance Metrics unit tests
add_executable(fep_performance_metrics_test fep_performance_metrics_test.cpp)
target_link_libraries(fep_performance_metrics_test PRIVATE 
    gtest 
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Warning Integration unit tests
add_executable(fep_warning_integration_test fep_warning_integration_test.cpp)
target_link_libraries(fep_warning_integration_test PRIVATE
    gtest
    gtest_main
    enhanced_fep_with_metrics
    flight_envelope_protection
    autopilot_system
    warning_system
)

# Flight Envelope Calculator unit tests
add_executable(test_flight_envelope_calculator test_flight_envelope_calculator.cpp)
target_link_libraries(test_flight_envelope_calculator PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Dynamic Timing Compliance tests (DO-178C)
add_executable(test_fep_dynamic_timing test_fep_dynamic_timing.cpp)
target_link_libraries(test_fep_dynamic_timing PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Intervention Logic unit tests
add_executable(test_fep_intervention_logic test_fep_intervention_logic.cpp)
target_link_libraries(test_fep_intervention_logic PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Complete System Integration tests
add_executable(test_fep_complete_system test_fep_complete_system.cpp)
target_link_libraries(test_fep_complete_system PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    warning_system
    stall_protection
)

# FEP Recovery Trajectory Optimizer unit tests
add_executable(test_fep_recovery_trajectory_optimizer test_fep_recovery_trajectory_optimizer.cpp)
target_link_libraries(test_fep_recovery_trajectory_optimizer PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Dynamic Margin Adjuster unit tests
add_executable(test_fep_dynamic_margin_adjuster test_fep_dynamic_margin_adjuster.cpp)
target_link_libraries(test_fep_dynamic_margin_adjuster PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Redundant Monitoring Channels unit tests (SR-FEP-04)
add_executable(fep_redundant_monitoring_channels_test fep_redundant_monitoring_channels_test.cpp)
target_link_libraries(fep_redundant_monitoring_channels_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    sensor_fusion
)

# FEP Degraded Mode Controller unit tests (SR-FEP-06)
add_executable(fep_degraded_mode_test fep_degraded_mode_test.cpp)
target_link_libraries(fep_degraded_mode_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    sensor_fusion
)

# FEP Flight Data Logger unit tests (DR-FEP-03)
add_executable(fep_flight_data_logger_test fep_flight_data_logger_test.cpp)
target_link_libraries(fep_flight_data_logger_test PRIVATE
    gtest
    gtest_main
    gmock
    flight_envelope_protection
)

# Pitch Authority Reserve Enforcer unit tests (FR-FCC-07, DR-FEP-02)
add_executable(pitch_authority_reserve_enforcer_test pitch_authority_reserve_enforcer_test.cpp)
target_link_libraries(pitch_authority_reserve_enforcer_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Load Factor Coordinator unit tests (FR-FEP-05, FR-FEP-06, DR-FEP-02)
add_executable(fep_load_factor_coordinator_test fep_load_factor_coordinator_test.cpp)
target_link_libraries(fep_load_factor_coordinator_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Pitch Coordinator unit tests (FR-FEP-05, FR-FEP-06, FR-FEP-09, DR-FEP-02)
add_executable(fep_pitch_coordinator_test fep_pitch_coordinator_test.cpp)
target_link_libraries(fep_pitch_coordinator_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Bank Angle Coordination unit tests
add_executable(fep_bank_angle_coordination_test fep_bank_angle_coordination_test.cpp)
target_link_libraries(fep_bank_angle_coordination_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Bank Angle Accuracy Validator unit tests (PR-FEP-04)
add_executable(fep_bank_angle_accuracy_validator_test fep_bank_angle_accuracy_validator_test.cpp)
target_link_libraries(fep_bank_angle_accuracy_validator_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP bank and pitch response validation against aircraft dynamics
add_executable(fep_attitude_response_test
    fep_attitude_response_test.cpp
    ${PROJECT_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
)
target_link_libraries(fep_attitude_response_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    autopilot_system
)

# FEP Conflict Resolution Specification unit tests
add_executable(fep_conflict_resolution_specification_test fep_conflict_resolution_specification_test.cpp)
target_link_libraries(fep_conflict_resolution_specification_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Warning Coordinator unit tests
add_executable(fep_warning_coordinator_test fep_warning_coordinator_test.cpp)
target_link_libraries(fep_warning_coordinator_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

add_executable(shared_stick_shaker_control_test shared_stick_shaker_control_test.cpp)
target_link_libraries(shared_stick_shaker_control_test PRIVATE
    gtest
    gtest_main
    fcc
    flight_envelope_protection
    stall_protection
    autopilot_system
)

# FEP Configuration Change Interface unit tests (IR-FEP-05)
add_executable(fep_configuration_change_interface_test fep_configuration_change_interface_test.cpp)
target_link_libraries(fep_configuration_change_interface_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# FEP Recovery Timeout Enforcement unit tests (PR-FEP-06)
add_executable(fep_recovery_timeout_test fep_recovery_timeout_test.cpp)
target_link_libraries(fep_recovery_timeout_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# VMO margin configuration and runtime verification tests
add_executable(fep_vmo_margin_verifier_test fep_vmo_margin_verifier_test.cpp)
target_link_libraries(fep_vmo_margin_verifier_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
)

# Register the tests
add_test(NAME fep_test COMMAND fep_test)
add_test(NAME fep_safety_allocation_test COMMAND fep_safety_allocation_test)
add_test(NAME fep_performance_metrics_test COMMAND fep_performance_metrics_test)
add_test(NAME fep_warning_integration_test COMMAND fep_warning_integration_test)
add_test(NAME test_flight_envelope_calculator COMMAND test_flight_envelope_calculator)
add_test(NAME test_fep_dynamic_timing COMMAND test_fep_dynamic_timing)
add_test(NAME test_fep_intervention_logic COMMAND test_fep_intervention_logic)
add_test(NAME test_fep_complete_system COMMAND test_fep_complete_system)
add_test(NAME test_fep_recovery_trajectory_optimizer COMMAND test_fep_recovery_trajectory_optimizer)
add_test(NAME test_fep_dynamic_margin_adjuster COMMAND test_fep_dynamic_margin_adjuster)
add_test(NAME fep_redundant_monitoring_channels_test COMMAND fep_redundant_monitoring_channels_test)
add_test(NAME fep_degraded_mode_test COMMAND fep_degraded_mode_test)
add_test(NAME fep_flight_data_logger_test COMMAND fep_flight_data_logger_test)
add_test(NAME pitch_authority_reserve_enforcer_test COMMAND pitch_authority_reserve_enforcer_test)
add_test(NAME fep_load_factor_coordinator_test COMMAND fep_load_factor_coordinator_test)
add_test(NAME fep_pitch_coordinator_test COMMAND fep_pitch_coordinator_test)
add_test(NAME fep_bank_angle_coordination_test COMMAND fep_bank_angle_coordination_test)
add_test(NAME fep_bank_angle_accuracy_validator_test COMMAND fep_bank_angle_accuracy_validator_test)
add_test(NAME fep_attitude_response_test COMMAND fep_attitude_response_test)
add_executable(fep_aoa_response_test fep_aoa_response_test.cpp)
target_link_libraries(fep_aoa_response_test PRIVATE
    gtest
    gtest_main
    flight_envelope_protection
    autopilot_system
)
add_test(NAME fep_aoa_response_test COMMAND fep_aoa_response_test)
add_test(NAME fep_conflict_resolution_specification_test COMMAND fep_conflict_resolution_specification_test)
add_test(NAME fep_warning_coordinator_test COMMAND fep_warning_coordinator_test)
add_test(NAME shared_stick_shaker_control_test COMMAND shared_stick_shaker_control_test)
set_tests_properties(shared_stick_shaker_control_test PROPERTIES LABELS "IR-SP-03;IR-SP-04")
add_test(NAME fep_configuration_change_interface_test COMMAND fep_configuration_change_interface_test)
add_test(NAME fep_recovery_timeout_test COMMAND fep_recovery_timeout_test)
add_test(NAME fep_vmo_margin_verifier_test COMMAND fep_vmo_margin_verifier_test)
