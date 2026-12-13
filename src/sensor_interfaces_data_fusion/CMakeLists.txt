# Find required packages
find_package(Eigen3 REQUIRED)

# Find optional FFTW package for spectral analysis
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(FFTW3 fftw3)
endif()

if(FFTW3_FOUND)
    message(STATUS "FFTW3 found, spectral analysis enabled")
    add_compile_definitions(FFTW3_AVAILABLE)
else()
    message(STATUS "FFTW3 not found, spectral analysis disabled")
endif()

# Create the Sensor Interfaces & Data Fusion library
add_library(sensor_fusion STATIC
    aircraft_state_publisher.cpp
    sensor_interface.cpp
    sensor_redundancy.cpp
    time_synchronization.cpp
    sensor_reasonableness_bounds.cpp
    sensor_accuracy_validation.cpp
    sensor_power_on_self_test.cpp
    sensor_hardware_fault_detection.cpp
    sensor_fallback_manager.cpp
    sensor_validation_manager.cpp
    sensor_periodic_bit.cpp
    sensor_bit_framework.cpp
    sensor_voting_algorithms.cpp
    analytical_redundancy_models.cpp
    sensor_pipeline_latency.cpp
    sensor_fault_injection_framework.cpp
    reference_instrumentation_comparison_framework.cpp
    formal_error_handling_path_coverage_verification.cpp
    sensor_health_maintenance_interface.cpp
    sensor_health_prediction_system.cpp
    aging_degradation_models.cpp
    magnetic_variation_converter.cpp
    cascading_sensor_failure_procedures.cpp
    gps_denied_condition_testing_framework.cpp
    flight_phase_sensor_weighting_adapter.cpp
    rtk_ambiguity_resolution.cpp
    pitot_water_ingestion_detector.cpp
    sensor_frozen_pitot_alert_handler.cpp
    sensor_spurious_frozen_pitot_extension.cpp
    frozen_pitot_cross_sensor_validator.cpp
    frozen_pitot_fallback_integration.cpp
    unified_sensor_accuracy_validator.cpp
    unified_temperature_envelope_validator.cpp
    gps_ins_integration.cpp
    sensor_timing_validation.cpp
    sensor_anomaly_detection_engine.cpp
    multi_sensor_correlation_framework.cpp
    cross_sensor_reasonableness_validator.cpp
)

# Add include path for this component
target_include_directories(sensor_fusion
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Link required libraries
target_link_libraries(sensor_fusion
    PUBLIC
    Eigen3::Eigen
    $<$<BOOL:${FFTW3_FOUND}>:${FFTW3_LIBRARIES}>
)

# Add FFTW3 include directories if available
if(FFTW3_FOUND)
    target_include_directories(sensor_fusion PUBLIC ${FFTW3_INCLUDE_DIRS})
endif()

# Add subdirectories for subcomponents
add_subdirectory(sensor_drivers)
add_subdirectory(data_fusion_filters)

# Optimize the fusion calculations and model initialization in timed debug builds.
# Retain assertions, debug information and coverage.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set_property(SOURCE
        data_fusion_filters/kalman_filter.cpp
        data_fusion_filters/data_fusion_manager.cpp
        sensor_anomaly_detection_engine.cpp
        APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>")
endif()
add_subdirectory(built_in_tests)
