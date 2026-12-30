# Flight Control Computer unit tests
add_executable(fcc_test 
    fcc_test.cpp
    redundancy_test.cpp
    performance_metrics_test.cpp
)
target_link_libraries(fcc_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(fcc_failover_identity_test
    fcc_failover_identity_test.cpp
)
target_link_libraries(fcc_failover_identity_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME fcc_failover_identity_test COMMAND fcc_failover_identity_test)

add_executable(fcc_physical_channels_test
    fcc_physical_channels_test.cpp
)
target_link_libraries(fcc_physical_channels_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME fcc_physical_channels_test COMMAND fcc_physical_channels_test)

add_executable(production_hardware_provider_test
    production_hardware_provider_test.cpp
)
target_link_libraries(production_hardware_provider_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME production_hardware_provider_test
         COMMAND production_hardware_provider_test)

add_executable(fcc_board_test
    fcc_board_actuators_test.cpp
    fcc_board_control_test.cpp
    fcc_board_health_test.cpp
    fcc_board_links_test.cpp
    fcc_board_memory_test.cpp
    fcc_board_package_test.cpp
    fcc_board_processor_test.cpp
    fcc_board_startup_test.cpp
    fcc_processor_execution_test.cpp
    fcc_processor_worker_test.cpp
)
target_link_libraries(fcc_board_test PRIVATE gtest_main fcc autopilot_system)
if(NOT AP_FCC_BOARD_PACKAGE_SOURCE)
    target_compile_definitions(fcc_board_test PRIVATE AP_USE_NATIVE_FCC_BOARD)
endif()
add_test(NAME fcc_board_test COMMAND fcc_board_test)
set_property(TEST fcc_board_test APPEND PROPERTY LABELS
    FR-FCC-01 FR-FCC-03 FR-FCC-05 IR-FCC-02 IR-FCC-05 SR-FCC-01
    PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08 DR-FCC-04 DR-FCC-05 DR-FCC-06 VR-FCC-04)

add_executable(fcc_fms_navigation_interface_test
    fcc_fms_navigation_interface_test.cpp
)
target_link_libraries(fcc_fms_navigation_interface_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME fcc_fms_navigation_interface_test
         COMMAND fcc_fms_navigation_interface_test)

add_executable(processor_utilization_meter_test
    processor_utilization_meter_test.cpp
)
target_link_libraries(processor_utilization_meter_test PRIVATE
    gtest
    gtest_main
    fcc
)
add_test(NAME processor_utilization_meter_test COMMAND processor_utilization_meter_test)

# Advanced sensor fault detection tests
add_executable(advanced_sensor_fault_detection_test 
    advanced_sensor_fault_detection_test.cpp
)
target_link_libraries(advanced_sensor_fault_detection_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
    Eigen3::Eigen
)

# Cross-channel comparison tests
add_executable(cross_channel_comparison_test 
    cross_channel_comparison_test.cpp
)
target_link_libraries(cross_channel_comparison_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

# Enhanced FCC tests
add_executable(fcc_enhanced_test
    fcc_enhanced_test.cpp
)
target_link_libraries(fcc_enhanced_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

# Enhanced control laws tests (temporarily disabled due to mock class issues)
# add_executable(enhanced_control_laws_test
#     enhanced_control_laws_test.cpp
# )
# target_link_libraries(enhanced_control_laws_test PRIVATE
#     gtest
#     gtest_main
#     gmock
#     fcc
#     autopilot_system
# )

# FCC performance validation tests
add_executable(fcc_performance_validation_test
    fcc_performance_validation_test.cpp
)
target_link_libraries(fcc_performance_validation_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

# FCC safety and redundancy tests
add_executable(fcc_safety_redundancy_test
    fcc_safety_redundancy_test.cpp
)
target_link_libraries(fcc_safety_redundancy_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# FCC watchdog monitor tests [SR-FCC-08]
add_executable(fcc_watchdog_monitor_test
    fcc_watchdog_monitor_test.cpp
)
target_link_libraries(fcc_watchdog_monitor_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(fcc_memory_protection_test
    fcc_memory_protection_test.cpp
)
target_link_libraries(fcc_memory_protection_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

# FCC safe state tests [SR-FCC-09]
add_executable(fcc_safe_state_test
    test_fcc_safe_state.cpp
)
target_link_libraries(fcc_safe_state_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(arinc653_fcc_safe_state_test
    arinc653_fcc_safe_state_test.cpp
)
target_link_libraries(arinc653_fcc_safe_state_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# Actuator command resolution tests [PR-FCC-07]
add_executable(actuator_command_resolution_test
    actuator_command_resolution_test.cpp
)
target_link_libraries(actuator_command_resolution_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(active_actuator_configuration_test
    active_actuator_configuration_test.cpp
)
target_link_libraries(active_actuator_configuration_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# Control surface deflection tests
add_executable(control_surface_deflection_test
    control_surface_deflection_test.cpp
)
target_link_libraries(control_surface_deflection_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(fcc_protection_actuator_path_test
    fcc_protection_actuator_path_test.cpp
)
target_link_libraries(fcc_protection_actuator_path_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# FCC pilot input integration tests [FR-FCC-06]
add_executable(fcc_pilot_input_integration_test
    fcc_pilot_input_integration_test.cpp
)
target_link_libraries(fcc_pilot_input_integration_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

add_executable(afdm_fcc_command_interface_test
    afdm_fcc_command_interface_test.cpp
    fcc_guidance_sources_test.cpp
)
target_link_libraries(afdm_fcc_command_interface_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME afdm_fcc_command_interface_test
         COMMAND afdm_fcc_command_interface_test)
# The forked director cannot initialize native audio services on macOS.
set_tests_properties(afdm_fcc_command_interface_test PROPERTIES
    ENVIRONMENT "AP_AUDIO_BACKEND=simulator")
set_property(TEST afdm_fcc_command_interface_test APPEND PROPERTY LABELS
    FR-FCC-01 FR-FCC-04 FR-FCC-05 IR-FCC-03 IR-FCC-05 SR-FCC-02 FR-AFDM-03 FR-AFDM-07 IR-AFDM-02)

add_executable(fcc_published_state_test fcc_published_state_test.cpp)
target_link_libraries(fcc_published_state_test PRIVATE gtest gtest_main fcc pilot_interfaces autopilot_system)
add_test(NAME fcc_published_state_test COMMAND fcc_published_state_test)
set_property(TEST fcc_published_state_test APPEND PROPERTY LABELS
    PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08
    FR-FCC-02 FR-FCC-03 FR-FCC-05 IR-FCC-01 IR-FCC-02 IR-FCC-04 IR-FCC-05 SR-FCC-02 IR-SIF-04 FR-SIF-08
    FR-AFDM-01 FR-AFDM-03 IR-AFDM-01 IR-AFDM-02 IR-AFDM-06 SR-AFDM-06)

add_executable(fcc_delivery_startup_test fcc_delivery_startup_test.cpp)
target_link_libraries(fcc_delivery_startup_test PRIVATE gtest gtest_main fcc autopilot_system)
add_test(NAME fcc_delivery_startup_test COMMAND fcc_delivery_startup_test)
set_property(TEST fcc_delivery_startup_test APPEND PROPERTY LABELS
    FR-FCC-03 DR-FCC-05 DR-FCC-06 SR-FCC-09)

# FCC sensor reasonableness bounds tests [SR-SIF-05]
add_executable(fcc_sensor_reasonableness_test
    fcc_sensor_reasonableness_test.cpp
)
target_link_libraries(fcc_sensor_reasonableness_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    sensor_fusion
    autopilot_system
)

# FCC WCET analysis tests [DR-FCC-04, CR-PT-05]
add_executable(fcc_wcet_analysis_test
    fcc_wcet_analysis_test.cpp
)
target_link_libraries(fcc_wcet_analysis_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# Dual redundant FCC architecture tests [SR-FCC-01 to SR-FCC-07]
add_executable(dual_redundant_fcc_architecture_test
    dual_redundant_fcc_architecture_test.cpp
)
target_link_libraries(dual_redundant_fcc_architecture_test PRIVATE
    gtest
    gmock
    fcc
    autopilot_system
)

# Channel synchronization timing validation tests [SR-FCC-03, SR-FCC-06, PR-FCC-01]
add_executable(channel_synchronization_timing_validation_test
    channel_synchronization_timing_validation_test.cpp
)
target_link_libraries(channel_synchronization_timing_validation_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

# Vertical speed estimator tests [FR-FCC-02, PR-SIF-01, FR-SIF-08]
add_executable(vertical_speed_estimator_test
    vertical_speed_estimator_test.cpp
)
target_link_libraries(vertical_speed_estimator_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)

add_executable(aircraft_specific_gain_configuration_test
    aircraft_specific_gain_configuration_test.cpp
)
target_link_libraries(aircraft_specific_gain_configuration_test PRIVATE
    gtest
    gtest_main
    autopilot_system
)

# FCC mode transition tracking tests [DR-AFDM-02, PR-AFDM-01]
# Temporarily disabled due to mock class issues
# add_executable(fcc_mode_transition_tracking_test
#     fcc_mode_transition_tracking_test.cpp
# )
# target_link_libraries(fcc_mode_transition_tracking_test PRIVATE
#     gtest
#     gtest_main
#     gmock
#     fcc
#     autopilot_system
# )

# Channel isolation timing monitor tests [SR-FCC-06]
add_executable(channel_isolation_timing_monitor_test
    channel_isolation_timing_monitor_test.cpp
)
target_link_libraries(channel_isolation_timing_monitor_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)

# Register the tests
add_test(NAME fcc_test COMMAND fcc_test)
add_test(NAME advanced_sensor_fault_detection_test COMMAND advanced_sensor_fault_detection_test)
add_test(NAME cross_channel_comparison_test COMMAND cross_channel_comparison_test)
add_test(NAME fcc_enhanced_test COMMAND fcc_enhanced_test)
# add_test(NAME enhanced_control_laws_test COMMAND enhanced_control_laws_test)  # Disabled temporarily
add_test(NAME fcc_performance_validation_test COMMAND fcc_performance_validation_test)
set_tests_properties(fcc_performance_validation_test PROPERTIES
    RUN_SERIAL TRUE
    LABELS "VR-FCC-01;PR-FCC-01;PR-FCC-02;PR-FCC-03;PR-FCC-04;PR-FCC-05"
)
add_test(NAME fcc_safety_redundancy_test COMMAND fcc_safety_redundancy_test)
add_test(NAME fcc_watchdog_monitor_test COMMAND fcc_watchdog_monitor_test)
add_test(NAME fcc_memory_protection_test COMMAND fcc_memory_protection_test)

add_executable(execution_budget_test
    execution_budget_test.cpp
)
target_link_libraries(execution_budget_test PRIVATE
    gtest
    gtest_main
)
add_test(NAME execution_budget_test COMMAND execution_budget_test)
add_test(NAME fcc_safe_state_test COMMAND fcc_safe_state_test)
add_test(NAME arinc653_fcc_safe_state_test COMMAND arinc653_fcc_safe_state_test)
add_test(NAME actuator_command_resolution_test COMMAND actuator_command_resolution_test)
set_property(TEST actuator_command_resolution_test APPEND PROPERTY LABELS
    FR-FCC-07 PR-FCC-07 SR-FCC-07 VR-FCC-04)
add_test(NAME active_actuator_configuration_test COMMAND active_actuator_configuration_test)
set_property(TEST active_actuator_configuration_test APPEND PROPERTY LABELS
    FR-FCC-07 PR-FCC-01 PR-FCC-02 SR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-08 SR-FCC-09 VR-FCC-04)
add_test(NAME control_surface_deflection_test COMMAND control_surface_deflection_test)
add_test(NAME fcc_protection_actuator_path_test COMMAND fcc_protection_actuator_path_test)
set_tests_properties(fcc_protection_actuator_path_test PROPERTIES
    LABELS "IR-SP-05;IR-SP-06"
    ENVIRONMENT "AP_AUDIO_BACKEND=simulator")
add_test(NAME fcc_pilot_input_integration_test COMMAND fcc_pilot_input_integration_test)
add_test(NAME fcc_sensor_reasonableness_test COMMAND fcc_sensor_reasonableness_test)
add_test(NAME fcc_wcet_analysis_test COMMAND fcc_wcet_analysis_test)
add_test(NAME dual_redundant_fcc_architecture_test COMMAND dual_redundant_fcc_architecture_test)
set_tests_properties(dual_redundant_fcc_architecture_test PROPERTIES
    LABELS "FR-FCC-03;IR-FCC-05;SR-FCC-02;SR-FCC-05;VR-FCC-04")
add_test(NAME channel_synchronization_timing_validation_test COMMAND channel_synchronization_timing_validation_test)
add_test(NAME vertical_speed_estimator_test COMMAND vertical_speed_estimator_test)
add_test(NAME aircraft_specific_gain_configuration_test COMMAND aircraft_specific_gain_configuration_test)
# add_test(NAME fcc_mode_transition_tracking_test COMMAND fcc_mode_transition_tracking_test)  # Disabled temporarily
add_test(NAME channel_isolation_timing_monitor_test COMMAND channel_isolation_timing_monitor_test)

# FCC channel failover test scenarios tests [VR-FCC-04, SR-FCC-05, SR-FCC-06, SR-FCC-07]
add_executable(fcc_channel_failover_test_scenarios_test
    fcc_channel_failover_test_scenarios_test.cpp
)
target_link_libraries(fcc_channel_failover_test_scenarios_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)
add_test(NAME fcc_channel_failover_test_scenarios_test COMMAND fcc_channel_failover_test_scenarios_test)

# FCC deep BIT tests [DR-FCC-06]
add_executable(fcc_deep_bit_test fcc_deep_bit_test.cpp)
target_link_libraries(fcc_deep_bit_test PRIVATE gtest gtest_main fcc autopilot_system)
add_test(NAME fcc_deep_bit_test COMMAND fcc_deep_bit_test)

# Channel synchronization unit tests [SR-FCC-01, SR-FCC-02, SR-FCC-03, IR-FCC-05]
add_executable(test_channel_synchronization
    test_channel_synchronization.cpp
)
target_link_libraries(test_channel_synchronization PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME test_channel_synchronization COMMAND test_channel_synchronization)

add_executable(afdm_fcc_process_integration_test
    afdm_fcc_process_integration_test.cpp
)
target_link_libraries(afdm_fcc_process_integration_test PRIVATE
    gtest
    gtest_main
    autopilot_process_roles
)
target_compile_definitions(afdm_fcc_process_integration_test PRIVATE
    AUTOPILOT_APP_PATH="$<TARGET_FILE:autopilot_app>"
)
add_dependencies(afdm_fcc_process_integration_test autopilot_app)
add_test(NAME afdm_fcc_process_integration_test
    COMMAND afdm_fcc_process_integration_test)
set_tests_properties(afdm_fcc_process_integration_test PROPERTIES
    ENVIRONMENT "AP_HARDWARE_MODE=simulation;AP_AUDIO_BACKEND=simulator"
    TIMEOUT 30
    LABELS "VR-AFDM-01;FR-AFDM-01;FR-AFDM-03;IR-AFDM-02;SR-AFDM-06;IR-FCC-03;IR-AFDM-04;IR-FCC-06;process")

# Failover deadline enforcer tests [SR-FCC-06: Real time 200ms deadline enforcement]
add_executable(failover_deadline_enforcer_test
    failover_deadline_enforcer_test.cpp
)
target_link_libraries(failover_deadline_enforcer_test PRIVATE
    gtest
    gtest_main
    fcc
    autopilot_system
)
add_test(NAME failover_deadline_enforcer_test COMMAND failover_deadline_enforcer_test)

# FCC hardware interface probe tests
add_executable(fcc_hil_hardware_interface_test
    fcc_hil_hardware_interface_test.cpp
    fcc_hil_hardware_device_test.cpp
    ${PROJECT_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
)
target_link_libraries(fcc_hil_hardware_interface_test PRIVATE
    gtest
    gtest_main
    gmock
    fcc
    autopilot_system
)
add_test(NAME fcc_hil_hardware_interface_test
         COMMAND fcc_hil_hardware_interface_test)
set_tests_properties(fcc_hil_hardware_interface_test PROPERTIES
    LABELS "VR-FCC-01;VR-FCC-03;VR-FCC-04"
)
