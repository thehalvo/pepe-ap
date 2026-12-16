# Find Eigen for Bayesian model matrix operations
find_package(Eigen3 REQUIRED)

# Create the Stall Protection library
add_library(stall_protection STATIC
    standard_sps.cpp
    simplified_elevator_model.cpp
    enhanced_stall_protection.cpp
    stall_protection_metrics.cpp
    sps_reversionary_coordinator.cpp
    enhanced_sps_notification.cpp
    sps_timing_validator.cpp
    sps_warning_duration_validator.cpp
    sps_warning_threshold_accuracy_validator.cpp
    stick_pusher_force_calibration.cpp
    stick_pusher_force_calibration_validator.cpp
    stick_pusher_pitch_reduction_rate_validator.cpp
    sps_mcdc_coverage_reporter.cpp
    sps_fep_coordination_verifier.cpp
    sps_failure_annunciation.cpp
    sps_sensor_fusion_provider.cpp
    sps_wcet_instrumentation.cpp
    sps_flight_condition_threshold_mapper.cpp
    sps_flight_data_recorder_integration.cpp
    sps_deep_stall_threshold_specification.cpp
    bayesian_stall_confidence_model.cpp
    stick_shaker_hardware_interface.cpp
    stick_shaker_hardware_interface_production.cpp
    stick_pusher_hardware_interface_production.cpp
    # enhanced_predictive_stall_detector.cpp  # Temporarily disabled due to missing machine_learning.h
)

# The FCC runs the full Bayesian prediction within its 8 ms command deadline.
# Retain debug symbols, assertions and coverage for the timed Debug tests.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_property(SOURCE bayesian_stall_confidence_model.cpp
        APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>")
endif()

# Add include path for this component
target_include_directories(stall_protection
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Link Eigen for Bayesian model matrix operations
target_link_libraries(stall_protection
    PUBLIC
    aircraft_configuration
    Eigen3::Eigen
)

# Add subdirectories for subcomponents
add_subdirectory(stall_detection)
add_subdirectory(stick_shaker_pusher)
