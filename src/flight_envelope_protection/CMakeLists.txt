# Create the Flight Envelope Protection library
add_library(flight_envelope_protection STATIC
    standard_fep.cpp
    fep_safety_allocation.cpp
    fep_performance_metrics.cpp
    fep_flight_data_logger.cpp
    enhanced_fep_validation.cpp
    fep_timing_validator.cpp
    load_factor_monitor.cpp
    flight_envelope_calculator.cpp
    fep_aoa_accuracy_validator.cpp
    fep_aoa_response_model.cpp
    fep_bank_angle_accuracy_validator.cpp
    fep_vmo_margin_verifier.cpp
    fep_overspeed_pitch_calculator.cpp
    fep_hazard_mapper.cpp
    fep_enhanced_integration.cpp
    fep_speed_intervention_coordinator.cpp
    fep_intervention_logic.cpp
    fep_bank_angle_coordinator.cpp
    fep_conflict_resolution_specification.cpp
    fep_load_factor_coordinator.cpp
    fep_pitch_coordinator.cpp
    fep_arp4754a_mapping.cpp
    fep_warning_coordinator.cpp
    fep_recovery_trajectory_optimizer.cpp
    fep_recovery_validation.cpp
    fep_flight_test_validation.cpp
    fep_simulator_test_framework.cpp
    fep_category_anomaly_tracker.cpp
    fep_dynamic_margin_adjuster.cpp
    fep_redundant_monitoring_channels.cpp
    fep_degraded_mode_controller.cpp
    fep_mcdc_coverage_reporter.cpp
    pitch_authority_reserve_enforcer.cpp
)

# Create the Enhanced FEP with Metrics library
add_library(enhanced_fep_with_metrics STATIC
    enhanced_fep_with_metrics.cpp
)

# Create the FEP-AFD Coordination library
add_library(fep_afd_coordination STATIC
    fep_afd_coordination.cpp
)

# Link enhanced FEP with dependencies
target_link_libraries(enhanced_fep_with_metrics
    flight_envelope_protection
)

# Link FEP-AFD coordination with dependencies
target_link_libraries(fep_afd_coordination
    flight_envelope_protection
    enhanced_fep_with_metrics
)

# Link flight_envelope_protection with dependencies
target_link_libraries(flight_envelope_protection
    PUBLIC
    sensor_fusion
    stall_protection
    autopilot_flight_director
)

# Add include paths for all FEP components
target_include_directories(flight_envelope_protection
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

target_include_directories(enhanced_fep_with_metrics
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

target_include_directories(fep_afd_coordination
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Set C++17 standard for all FEP libraries
set_target_properties(flight_envelope_protection enhanced_fep_with_metrics fep_afd_coordination
    PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add compiler flags for timing compliance verification
target_compile_definitions(flight_envelope_protection PRIVATE
    FEP_TIMING_VERIFICATION_ENABLED
    FEP_MAX_RESPONSE_TIME_MS=200
)

target_compile_definitions(enhanced_fep_with_metrics PRIVATE
    FEP_TIMING_VERIFICATION_ENABLED
    FEP_MAX_RESPONSE_TIME_MS=200
)

target_compile_definitions(fep_afd_coordination PRIVATE
    FEP_TIMING_VERIFICATION_ENABLED
    FEP_MAX_RESPONSE_TIME_MS=200
    AFD_MAX_TRANSITION_TIME_MS=1000
)

# Add subdirectories for subcomponents
add_subdirectory(limit_detection)
add_subdirectory(override_logic)
