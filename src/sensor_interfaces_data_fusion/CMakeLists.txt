# Create the Sensor Interfaces & Data Fusion library
add_library(sensor_fusion STATIC
    sensor_interface.cpp
)

# Add include path for this component
target_include_directories(sensor_fusion
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Add subdirectories for subcomponents
add_subdirectory(sensor_drivers)
add_subdirectory(data_fusion_filters)
add_subdirectory(built_in_tests)
