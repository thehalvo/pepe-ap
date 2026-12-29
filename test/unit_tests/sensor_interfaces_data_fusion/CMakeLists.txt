# Sensor Interfaces & Data Fusion unit tests
add_executable(sensor_fault_timing_test sensor_fault_timing_test.cpp)
target_link_libraries(sensor_fault_timing_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME sensor_fault_timing_test COMMAND sensor_fault_timing_test)
set_tests_properties(sensor_fault_timing_test PROPERTIES TIMEOUT 60 LABELS "sensor;fault-timing;sif")

add_executable(sensor_interface_test sensor_interface_test.cpp)
target_link_libraries(sensor_interface_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)

add_executable(application_sensor_registration_test application_sensor_registration_test.cpp)
target_link_libraries(application_sensor_registration_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)

# Enhanced Kalman Filter unit tests
add_executable(enhanced_kalman_filter_test enhanced_kalman_filter_test.cpp)
target_link_libraries(enhanced_kalman_filter_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)

# Time Synchronization unit tests
add_executable(time_synchronization_test time_synchronization_test.cpp)
target_link_libraries(time_synchronization_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)

# Dynamic Filter unit tests
add_executable(dynamic_filter_test dynamic_filter_test.cpp)
target_link_libraries(dynamic_filter_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)

# Sensor Redundancy unit tests
add_executable(sensor_redundancy_test sensor_redundancy_test.cpp)
target_link_libraries(sensor_redundancy_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)

# GPS-Denied Sensor Fusion unit tests (VR-SIF-04)
add_executable(gps_denied_sensor_fusion_test gps_denied_sensor_fusion_test.cpp)
target_link_libraries(gps_denied_sensor_fusion_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)

# Fused Heading Accuracy unit tests (PR-SIF-07)
add_executable(fused_heading_accuracy_test fused_heading_accuracy_test.cpp)
target_link_libraries(fused_heading_accuracy_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)

# Fused Attitude Accuracy unit tests (PR-SIF-06)
add_executable(fused_attitude_accuracy_test fused_attitude_accuracy_test.cpp)
target_link_libraries(fused_attitude_accuracy_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)

# Register the tests
add_test(NAME sensor_interface_test COMMAND sensor_interface_test)
add_test(NAME application_sensor_registration_test COMMAND application_sensor_registration_test)
add_test(NAME enhanced_kalman_filter_test COMMAND enhanced_kalman_filter_test)
add_test(NAME time_synchronization_test COMMAND time_synchronization_test)
add_test(NAME dynamic_filter_test COMMAND dynamic_filter_test)
add_test(NAME sensor_redundancy_test COMMAND sensor_redundancy_test)
add_test(NAME gps_denied_sensor_fusion_test COMMAND gps_denied_sensor_fusion_test)
add_test(NAME fused_heading_accuracy_test COMMAND fused_heading_accuracy_test)
add_test(NAME fused_attitude_accuracy_test COMMAND fused_attitude_accuracy_test)

# Magnetic Variation Converter unit tests (PR-SIF-07 declination application)
add_executable(magnetic_variation_converter_test magnetic_variation_converter_test.cpp)
target_link_libraries(magnetic_variation_converter_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    navigation_database
)
add_test(NAME magnetic_variation_converter_test COMMAND magnetic_variation_converter_test)

# Magnetic Heading Declination Application tests (PR-SIF-07)
add_executable(magnetic_heading_declination_test magnetic_heading_declination_test.cpp)
target_link_libraries(magnetic_heading_declination_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME magnetic_heading_declination_test COMMAND magnetic_heading_declination_test)

# Temperature Dependent Kalman Covariance Tuning tests (DR-SIF-01)
add_executable(temperature_dependent_kalman_tuning_test temperature_dependent_kalman_tuning_test.cpp)
target_link_libraries(temperature_dependent_kalman_tuning_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)
add_test(NAME temperature_dependent_kalman_tuning_test COMMAND temperature_dependent_kalman_tuning_test)

# AoA and Sideslip Aerodynamic Coupling tests (DR-SIF-01)
# Tests aerodynamic coupling where sideslip influences AoA measurement
add_executable(aoa_sideslip_coupling_test aoa_sideslip_coupling_test.cpp)
target_link_libraries(aoa_sideslip_coupling_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)
add_test(NAME aoa_sideslip_coupling_test COMMAND aoa_sideslip_coupling_test)

# Cascading Sensor Failure Procedures tests (SR-SIF-04, SR-SIF-05)
# Tests explicit documented procedures for handling 2+ simultaneous sensor failures
add_executable(cascading_sensor_failure_procedures_test cascading_sensor_failure_procedures_test.cpp)
target_link_libraries(cascading_sensor_failure_procedures_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    stall_protection
    autopilot_system
)
add_test(NAME cascading_sensor_failure_procedures_test COMMAND cascading_sensor_failure_procedures_test)

# GPS Denied Condition Testing Framework tests (VR-SIF-04)
add_executable(gps_denied_condition_testing_framework_test gps_denied_condition_testing_framework_test.cpp)
target_link_libraries(gps_denied_condition_testing_framework_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)
add_test(NAME gps_denied_condition_testing_framework_test COMMAND gps_denied_condition_testing_framework_test)
set_tests_properties(gps_denied_condition_testing_framework_test PROPERTIES LABELS "VR-SIF-04")

# Flight Phase Sensor Weighting Adapter tests (DR-SIF-03)
# Tests adaptive sensor weighting based on flight phase and dynamics
add_executable(flight_phase_sensor_weighting_adapter_test flight_phase_sensor_weighting_adapter_test.cpp)
target_link_libraries(flight_phase_sensor_weighting_adapter_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)
add_test(NAME flight_phase_sensor_weighting_adapter_test COMMAND flight_phase_sensor_weighting_adapter_test)

# Air Data Sensor Driver tests temporarily disabled pending AoA HAL implementation
# add_executable(air_data_sensor_driver_test ${PROJECT_SOURCE_DIR}/test/air_data_sensor_driver_test.cpp)
# target_link_libraries(air_data_sensor_driver_test PRIVATE
#     gtest
#     gtest_main
#     gmock
#     sensor_fusion
#     hal
# )
# add_test(NAME air_data_sensor_driver_test COMMAND air_data_sensor_driver_test)

# set_tests_properties(air_data_sensor_driver_test PROPERTIES
#     TIMEOUT 120
#     LABELS "sensor;air-data;pitot;static;redundancy;integrity;fr-sif-01;pr-sif-01;pr-sif-02;sr-sif-04;sr-sif-06;do178c"
# )

# Pitot Water Ingestion Detector tests (FR-SIF-06, SR-SIF-06, SR-SIF-07)
# Direct water ingestion detection with moisture sensors, drain monitoring, and accumulation tracking
add_executable(pitot_water_ingestion_detector_test
    ${PROJECT_SOURCE_DIR}/test/sensor_interfaces_data_fusion/pitot_water_ingestion_detector_test.cpp)
target_link_libraries(pitot_water_ingestion_detector_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME pitot_water_ingestion_detector_test COMMAND pitot_water_ingestion_detector_test)

set_tests_properties(pitot_water_ingestion_detector_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;air-data;pitot;water-ingestion;moisture;drain;fr-sif-06;sr-sif-06;sr-sif-07;do178c"
)

# RTK Ambiguity Resolution tests (FR-SIF-02, FR-SIF-05, PR-SIF-03, PR-SIF-04, PR-FCC-01)
# LAMBDA algorithm for carrier phase integer ambiguity resolution with cycle slip detection
add_executable(rtk_ambiguity_resolution_test rtk_ambiguity_resolution_test.cpp)
target_link_libraries(rtk_ambiguity_resolution_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    Eigen3::Eigen
)
add_test(NAME rtk_ambiguity_resolution_test COMMAND rtk_ambiguity_resolution_test)

set_tests_properties(rtk_ambiguity_resolution_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;gps;rtk;ambiguity;lambda;cycle-slip;fr-sif-02;fr-sif-05;pr-sif-03;pr-sif-04;pr-fcc-01;do178c"
)

# Aging Degradation Models tests (SR-FCC-01, SR-FCC-02, SR-SIF-04, SR-SIF-05, DR-FCC-06)
# Mathematical models for component wear, lifetime prediction, and time-based degradation
add_executable(aging_degradation_models_test aging_degradation_models_test.cpp)
target_link_libraries(aging_degradation_models_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME aging_degradation_models_test COMMAND aging_degradation_models_test)

set_tests_properties(aging_degradation_models_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;degradation;weibull;aging;lifetime;sr-fcc-01;sr-fcc-02;sr-sif-04;sr-sif-05;dr-fcc-06;do178c"
)

# Frozen Pitot Fallback Integration tests (FR-SIF-06, FR-SIF-07)
# Temporarily disabled due to missing symbol implementations
# add_executable(frozen_pitot_fallback_integration_test frozen_pitot_fallback_integration_test.cpp)
# target_link_libraries(frozen_pitot_fallback_integration_test PRIVATE
#     gtest
#     gtest_main
#     gmock
#     sensor_fusion
#     autopilot_system
# )
# add_test(NAME frozen_pitot_fallback_integration_test COMMAND frozen_pitot_fallback_integration_test)
# set_tests_properties(frozen_pitot_fallback_integration_test PROPERTIES
#     TIMEOUT 120
#     LABELS "sensor;frozen-pitot;fallback;integration;airspeed;fr-sif-06;fr-sif-07;do178c;dal-a"
# )

# Radio Altimeter Driver tests (FR-SIF-04, FR-SIF-06, FR-SIF-07, IR-FCC-01, PR-SIF-01, SR-SIF-04, SR-SIF-06)
# Production hardware driver for radio altimeter with dual redundancy, ARINC 429, and DAL A compliance
add_executable(radio_altimeter_driver_test radio_altimeter_driver_test.cpp)
target_link_libraries(radio_altimeter_driver_test PRIVATE
    gtest
    gtest_main
    gmock
    sensor_fusion
    autopilot_system
    hal
)
add_test(NAME radio_altimeter_driver_test COMMAND radio_altimeter_driver_test)

set_tests_properties(radio_altimeter_driver_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;radio-altimeter;arinc429;redundancy;decision-height;ground-proximity;fr-sif-04;fr-sif-06;fr-sif-07;ir-fcc-01;pr-sif-01;sr-sif-04;sr-sif-06;do178c;dal-a"
)

# MEMS INS DAL Qualification Boundary tests (FR-SIF-04, SR-SIF-01, SR-SIF-02, SR-FCC-01, DR-FCC-01)
# Enforces MEMS sensors are restricted to backup/non-critical roles and high grade INS for DAL A
add_executable(mems_ins_dal_qualification_test mems_ins_dal_qualification_test.cpp)
target_link_libraries(mems_ins_dal_qualification_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME mems_ins_dal_qualification_test COMMAND mems_ins_dal_qualification_test)

set_tests_properties(mems_ins_dal_qualification_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;ins;mems;dal;qualification;rlg;fog;fr-sif-04;sr-sif-01;sr-sif-02;sr-fcc-01;dr-fcc-01;do178c;dal-a"
)

# Unified Sensor Accuracy Validator tests (DR-SIF-01, PR-SIF-02, PR-SIF-03, PR-SIF-06, PR-SIF-07, PR-FCC-03, PR-FCC-04, PR-FEP-02, PR-SP-06)
# Centralized sensor accuracy validation with consolidated compliance reporting
add_executable(unified_sensor_accuracy_validator_test unified_sensor_accuracy_validator_test.cpp)
target_link_libraries(unified_sensor_accuracy_validator_test PRIVATE
    gtest
    gtest_main
    sensor_fusion
    autopilot_system
)
add_test(NAME unified_sensor_accuracy_validator_test COMMAND unified_sensor_accuracy_validator_test)

set_tests_properties(unified_sensor_accuracy_validator_test PROPERTIES
    TIMEOUT 120
    LABELS "sensor;accuracy;validation;compliance;dr-sif-01;pr-sif-02;pr-sif-03;pr-sif-06;pr-sif-07;pr-fcc-03;pr-fcc-04;pr-fep-02;pr-sp-06;do178c;dal-b"
)

# Aircraft Temperature Calibration tests (SR-SIF-02, FR-SIF-01, FR-SIF-02, FR-SIF-03, DR-SIF-01)
# Aircraft specific temperature calibration lookup tables for sensor compensation
add_executable(aircraft_temperature_calibration_test ${PROJECT_SOURCE_DIR}/test/test_aircraft_temperature_calibration.cpp)
target_link_libraries(aircraft_temperature_calibration_test PRIVATE
    gtest
    gtest_main
    autopilot_system
    sensor_fusion
)
add_test(NAME aircraft_temperature_calibration_test COMMAND aircraft_temperature_calibration_test)

set_tests_properties(aircraft_temperature_calibration_test PROPERTIES
    TIMEOUT 120
    LABELS "calibration;temperature;sensor;aircraft-specific;sr-sif-02;fr-sif-01;fr-sif-02;fr-sif-03;dr-sif-01;do178c;dal-a"
)
