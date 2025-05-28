# Create the Flight Envelope Protection library
add_library(flight_envelope_protection STATIC
    standard_fep.cpp
    fep_safety_allocation.cpp
    fep_performance_metrics.cpp
)

# Add include path for this component
target_include_directories(flight_envelope_protection
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Add subdirectories for subcomponents
add_subdirectory(limit_detection)
add_subdirectory(override_logic)
