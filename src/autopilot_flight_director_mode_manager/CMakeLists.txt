# Create the Autopilot Flight Director / Mode Manager library
add_library(autopilot_flight_director STATIC
    autopilot_flight_director.cpp
    autopilot_flight_director_fms_integration.cpp
    autopilot_mode_conflict_detector.cpp
    mode_engagement_interlock.cpp
    afdm_sensor_input_validator.cpp
    mode_annunciation_manager.cpp
    mode_annunciation_timing_validator.cpp
    aural_alert_system.cpp
    aural_alert_timing_validator.cpp
    aural_alert_integration.cpp
    aural_alert_certification_evidence.cpp
    mode_reversion_manager.cpp
    certification_test_mode_manager.cpp
    fms_autopilot_integration.cpp
    fms_waypoint_sequencing.cpp
    tcas_resolution_advisory_integration.cpp
    discrete_mode_command_generator.cpp
    mode_command_envelope_prelimiter.cpp
    mode_transition_validator.cpp
    mode_transition_fdr_logger.cpp
    partition_verification_manager.cpp
    logical_partition_manager.cpp
    formal_interference_prevention_framework.cpp
    vnav_energy_management.cpp
    fms_procedure_transitions.cpp
    smooth_control_law_handover_validator.cpp
    # handover_validation_integration.cpp  # Temporarily disabled due to duplicate symbols
    afd_arinc653_partition_adapter.cpp
    flight_director_cue_consistency_validator.cpp
    mode_status_integrity_validator.cpp
    automatic_go_around_trigger.cpp
    mode_wcet_bounds.cpp
    flight_phase_state_machine.cpp
    ../audio/audio_device_manager.cpp
    ../audio/audio_tone_generator.cpp
    ../audio/system_audio_hardware.cpp
    ../audio/voice_synthesis_engine.cpp
    ../audio/aural_alert_audio_integration.cpp
)

pkg_check_modules(SDL3 IMPORTED_TARGET QUIET sdl3)
message(STATUS "Audio backend SDL3 detected: ${SDL3_FOUND}")
if(SDL3_FOUND)
    target_compile_definitions(autopilot_flight_director PRIVATE AP_HAS_SDL3)
    target_link_libraries(autopilot_flight_director PkgConfig::SDL3)
endif()

# Create the Enhanced AFD with FEP Integration library
add_library(enhanced_afd_with_fep_integration STATIC
    enhanced_afd_with_fep_integration.cpp
)

# Link autopilot flight director with dependencies
target_link_libraries(autopilot_flight_director
    afdm_fcc_command_interface
    fms_interface
    navigation_database
    tcas_interface
    advanced_fault_handling
    autopilot_system
)

# Link enhanced AFD with dependencies
target_link_libraries(enhanced_afd_with_fep_integration
    autopilot_flight_director
    fep_afd_coordination
    enhanced_fep_with_metrics
)

# Add include paths for AFD components
target_include_directories(autopilot_flight_director
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src/advanced_fault_handling
)

target_include_directories(enhanced_afd_with_fep_integration
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src/flight_envelope_protection
)

# Set C++17 standard for AFD libraries
set_target_properties(autopilot_flight_director enhanced_afd_with_fep_integration
    PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add compiler flags for timing compliance verification
target_compile_definitions(autopilot_flight_director PRIVATE
    AFD_TIMING_VERIFICATION_ENABLED
    AFD_MAX_MODE_TRANSITION_TIME_MS=1000
    AFD_MAX_PILOT_OVERRIDE_TIME_MS=100
    AFD_MAX_ANNUNCIATION_TIME_MS=500
    AFD_MAX_SENSOR_VALIDATION_TIME_MS=100
    AFD_ARINC653_INTEGRATION_ENABLED
    AFD_MODE_CONFLICT_DETECTION_ENABLED
    AFD_MODE_STATUS_INTEGRITY_ENABLED
    AFD_MODE_WCET_BOUNDS_ENABLED
    AFD_SENSOR_INPUT_VALIDATION_ENABLED
    AFD_MODE_ENGAGEMENT_INTERLOCK_ENABLED
    AFD_FORMAL_STATE_MACHINE_ENABLED
)

target_compile_definitions(enhanced_afd_with_fep_integration PRIVATE
    AFD_TIMING_VERIFICATION_ENABLED
    AFD_MAX_MODE_TRANSITION_TIME_MS=1000
    FEP_AFD_INTEGRATION_ENABLED
)

# Maintain backward compatibility alias
add_library(afdm ALIAS autopilot_flight_director)

# Add subdirectories for subcomponents
add_subdirectory(mode_logic)
add_subdirectory(mode_transitions)
add_subdirectory(pilot_override)
