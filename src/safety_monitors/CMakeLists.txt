# Safety Monitoring Systems CMakeLists.txt

# Create the safety monitors library
add_library(safety_monitors STATIC
    control_surface_feedback_monitor.cpp
    actuator_health_monitor.cpp
    power_supply_fault_monitor.cpp
    environmental_conditions_monitor.cpp
    safety_monitor_coordinator.cpp
    runaway_control_analyzer.cpp
    runaway_mitigation_controller.cpp
    common_cause_failure_runtime_detector.cpp
)

# Include directories
target_include_directories(safety_monitors
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Link dependencies
target_link_libraries(safety_monitors
    PUBLIC
    hal  # For HAL interfaces
    fcc  # For control surface interfaces
)

# DO-178C DAL A compliance
set_target_properties(safety_monitors PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    COMPILE_FLAGS "-Wall -Wextra -Werror"
)