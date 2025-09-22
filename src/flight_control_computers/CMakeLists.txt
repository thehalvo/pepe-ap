# Create the Flight Control Computer (FCC) library
add_library(fcc STATIC
    flight_control_computer.cpp
    mode_specific_control_laws.cpp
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
