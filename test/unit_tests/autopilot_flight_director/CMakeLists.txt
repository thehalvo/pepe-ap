# Autopilot Flight Director unit tests
add_executable(afd_test afd_test.cpp)
target_link_libraries(afd_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Autopilot Flight Director timing enforcement tests
add_executable(timing_enforcement_test timing_enforcement_test.cpp)
target_link_libraries(timing_enforcement_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Flight Phase State Machine tests
add_executable(flight_phase_state_machine_test flight_phase_state_machine_test.cpp)
target_link_libraries(flight_phase_state_machine_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Advanced Pilot Override tests
add_executable(advanced_pilot_override_test advanced_pilot_override_test.cpp)
target_link_libraries(advanced_pilot_override_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Mode Annunciation Timing tests
add_executable(mode_annunciation_timing_test mode_annunciation_timing_test.cpp)
target_link_libraries(mode_annunciation_timing_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Unauthorized Interference Prevention tests
add_executable(unauthorized_interference_prevention_test unauthorized_interference_prevention_test.cpp)
target_link_libraries(unauthorized_interference_prevention_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Logical Partitioning tests
add_executable(logical_partitioning_test logical_partitioning_test.cpp)
target_link_libraries(logical_partitioning_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Formal Interference Prevention tests
add_executable(formal_interference_prevention_test formal_interference_prevention_test.cpp)
target_link_libraries(formal_interference_prevention_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Smooth Control Law Handover Validator tests
add_executable(smooth_control_law_handover_validator_test ../test_smooth_control_law_handover_validator.cpp)
target_link_libraries(smooth_control_law_handover_validator_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Flight Director Cue Consistency tests (FR-AFDM-07)
add_executable(flight_director_cue_consistency_test flight_director_cue_consistency_test.cpp)
target_link_libraries(flight_director_cue_consistency_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Mode Status Integrity Validator tests (SR-AFDM-05)
add_executable(mode_status_integrity_validator_test mode_status_integrity_validator_test.cpp)
target_link_libraries(mode_status_integrity_validator_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Mode Conflict Detection tests (SR-AFDM-03)
add_executable(mode_conflict_detection_test mode_conflict_detection_test.cpp)
target_link_libraries(mode_conflict_detection_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Mode Transition FDR Logger tests (DR-AFDM-02)
add_executable(mode_transition_fdr_logger_test mode_transition_fdr_logger_test.cpp)
target_link_libraries(mode_transition_fdr_logger_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    autopilot_flight_director
)

# Mode Reversion Priority Matrix tests (FR-AFDM-08)
add_executable(mode_reversion_priority_matrix_test mode_reversion_priority_matrix_test.cpp)
target_link_libraries(mode_reversion_priority_matrix_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Automatic Mode Transition tests (FR-AFDM-04)
# Tests automatic CLIMB to ALTITUDE_HOLD transition when reaching cruise altitude
add_executable(automatic_mode_transition_test automatic_mode_transition_test.cpp)
target_link_libraries(automatic_mode_transition_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)

# Register the tests
add_test(NAME afd_test COMMAND afd_test)
add_test(NAME timing_enforcement_test COMMAND timing_enforcement_test)
add_test(NAME flight_phase_state_machine_test COMMAND flight_phase_state_machine_test)
add_test(NAME advanced_pilot_override_test COMMAND advanced_pilot_override_test)
add_test(NAME mode_annunciation_timing_test COMMAND mode_annunciation_timing_test)
add_test(NAME unauthorized_interference_prevention_test COMMAND unauthorized_interference_prevention_test)
add_test(NAME logical_partitioning_test COMMAND logical_partitioning_test)
add_test(NAME formal_interference_prevention_test COMMAND formal_interference_prevention_test)
add_test(NAME smooth_control_law_handover_validator_test COMMAND smooth_control_law_handover_validator_test)
add_test(NAME flight_director_cue_consistency_test COMMAND flight_director_cue_consistency_test)
add_test(NAME mode_status_integrity_validator_test COMMAND mode_status_integrity_validator_test)
add_test(NAME mode_conflict_detection_test COMMAND mode_conflict_detection_test)
add_test(NAME mode_transition_fdr_logger_test COMMAND mode_transition_fdr_logger_test)
add_test(NAME mode_reversion_priority_matrix_test COMMAND mode_reversion_priority_matrix_test)
add_test(NAME automatic_mode_transition_test COMMAND automatic_mode_transition_test)

# Automatic Go-Around Trigger tests (FR-AFDM-04, FR-AFDM-08, PR-FEP-01)
# Tests automatic go-around trigger criteria for landing abort conditions
add_executable(automatic_go_around_trigger_test automatic_go_around_trigger_test.cpp)
target_link_libraries(automatic_go_around_trigger_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
    autopilot_system
)
add_test(NAME automatic_go_around_trigger_test COMMAND automatic_go_around_trigger_test)

# Mode WCET Bounds tests (PR-FCC-01, DR-FCC-04, CR-PT-05)
# Tests per mode WCET bounds specification for DO-178C compliance
add_executable(mode_wcet_bounds_test mode_wcet_bounds_test.cpp)
target_link_libraries(mode_wcet_bounds_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    autopilot_flight_director
    wcet_analysis_lib
)
add_test(NAME mode_wcet_bounds_test COMMAND mode_wcet_bounds_test)

# AFDM Sensor Input Validator tests (IR-AFDM-06, SR-FCC-03, DR-SIF-01)
# Tests independent sensor input validation within AFDM before mode logic
add_executable(afdm_sensor_input_validator_test afdm_sensor_input_validator_test.cpp)
target_link_libraries(afdm_sensor_input_validator_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)
add_test(NAME afdm_sensor_input_validator_test COMMAND afdm_sensor_input_validator_test)

# Mode Command Envelope Pre-Limiter tests (PR-AFDM-06)
# Tests mode command envelope pre-limiting for pitch, roll, and bank commands
add_executable(mode_command_envelope_prelimiter_test mode_command_envelope_prelimiter_test.cpp)
target_link_libraries(mode_command_envelope_prelimiter_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
    autopilot_system
)
add_test(NAME mode_command_envelope_prelimiter_test COMMAND mode_command_envelope_prelimiter_test)

# Mode Engagement Interlock tests (SR-AFDM-06)
# Tests explicit interlocks preventing dangerous mode combinations at engagement level
add_executable(mode_engagement_interlock_test mode_engagement_interlock_test.cpp)
target_link_libraries(mode_engagement_interlock_test PRIVATE
    GTest::gtest
    GTest::gtest_main
    autopilot_flight_director
)
add_test(NAME mode_engagement_interlock_test COMMAND mode_engagement_interlock_test)