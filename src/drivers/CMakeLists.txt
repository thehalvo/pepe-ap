# Drivers subdirectory CMakeLists.txt

# Create the drivers library
add_library(autopilot_drivers STATIC
    # QAR simulation driver
    quick_access_recorder_sim_driver.cpp
)

# Set include directories
target_include_directories(autopilot_drivers
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Link against necessary libraries
target_link_libraries(autopilot_drivers
    PUBLIC
    pthread  # For threading support
)