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