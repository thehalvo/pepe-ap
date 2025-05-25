# Create the Autopilot Flight Director / Mode Manager library
add_library(afdm STATIC
    autopilot_flight_director.cpp
    mode_annunciation_manager.cpp
)

# Add include path for this component
target_include_directories(afdm
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Add subdirectories for subcomponents
add_subdirectory(mode_logic)
add_subdirectory(mode_transitions)
add_subdirectory(pilot_override)
