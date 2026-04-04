# Examples for Autopilot System

# Enhanced Stall Protection Demo
add_executable(enhanced_stall_protection_demo
    enhanced_stall_protection_demo.cpp
)

target_link_libraries(enhanced_stall_protection_demo
    stall_protection
    flight_envelope_protection
    warning_system
    sensor_interfaces_data_fusion
    certification
    timing_validation
)

# Set output directory for examples
set_target_properties(enhanced_stall_protection_demo
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# RNP/RNAV Approach Example
add_executable(rnp_rnav_approach_example
    rnp_rnav_approach_example.cpp
)

target_link_libraries(rnp_rnav_approach_example
    autopilot_system
)

set_target_properties(rnp_rnav_approach_example
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Formal Verification Evidence Example
add_executable(formal_verification_evidence_example
    formal_verification_evidence_example.cpp
)

target_link_libraries(formal_verification_evidence_example
    autopilot_system
)

set_target_properties(formal_verification_evidence_example
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Performance Dashboard Demo
add_executable(performance_dashboard_demo
    performance_dashboard_demo.cpp
)

target_link_libraries(performance_dashboard_demo
    autopilot_system
)

set_target_properties(performance_dashboard_demo
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Timing Requirements Verification Demo
add_executable(timing_requirements_demo
    timing_requirements_demo.cpp
)

target_link_libraries(timing_requirements_demo
    autopilot_system
)

set_target_properties(timing_requirements_demo
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Advanced Autopilot Modes Example
add_executable(advanced_autopilot_modes_example
    advanced_autopilot_modes_example.cpp
)

target_link_libraries(advanced_autopilot_modes_example
    autopilot_system
    fcc
)

set_target_properties(advanced_autopilot_modes_example
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Certification System Demo
add_executable(certification_system_demo
    certification_system_demo.cpp
)

target_link_libraries(certification_system_demo
    autopilot_system
    certification
)

set_target_properties(certification_system_demo
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)

# Flight Phase Sensor Weighting Example
add_executable(flight_phase_sensor_weighting_example
    flight_phase_sensor_weighting_example.cpp
)

target_link_libraries(flight_phase_sensor_weighting_example
    sensor_fusion
    autopilot_system
)

set_target_properties(flight_phase_sensor_weighting_example
    PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/examples"
)