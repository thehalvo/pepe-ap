# Find required packages
find_package(Eigen3 REQUIRED)

# Create the Sensor Interfaces & Data Fusion library
add_library(sensor_fusion STATIC
    sensor_interface.cpp
    sensor_redundancy.cpp
    time_synchronization.cpp
)

# Add include path for this component
target_include_directories(sensor_fusion
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

# Link required libraries
target_link_libraries(sensor_fusion 
    PUBLIC 
    Eigen3::Eigen
)

# Add subdirectories for subcomponents
add_subdirectory(sensor_drivers)
add_subdirectory(data_fusion_filters)
add_subdirectory(built_in_tests)
