# Create the Flight Control Computer (FCC) library
add_library(fcc STATIC
    flight_control_computer.cpp
    mode_specific_control_laws.cpp
    control_surface_mixer.cpp
    control_surface_actuator_manager.cpp
    fcc_hil_test_framework_integration.cpp
    fcc_worst_case_load_tester.cpp
    fcc_structural_coverage_tools_integration.cpp
    fcc_channel_failover_test_scenarios.cpp
    fcc_safe_state.cpp
    fcc_control_law_bit.cpp
    actuator_deep_bit.cpp
    multi_fcc_hardware_architecture.cpp
    physical_channel_separation.cpp
)

# Add include path for this component
target_include_directories(fcc
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Add subdirectories for subcomponents
add_subdirectory(pitch_roll_yaw_control_laws)
add_subdirectory(redundancy_management)
add_subdirectory(fault_detection_and_isolation)
