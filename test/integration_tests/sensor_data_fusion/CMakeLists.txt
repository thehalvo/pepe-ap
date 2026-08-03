# Sensor Interface and Data Fusion integration tests

# Define source files
set(TEST_SOURCES
    sensor_data_fusion_test.cpp
)

# Add the test executable
add_executable(sensor_data_fusion_test ${TEST_SOURCES})

# Find Eigen3 for test
find_package(Eigen3 REQUIRED NO_MODULE)

# Set include directories
target_include_directories(sensor_data_fusion_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

# Link against GTest and project libraries
target_link_libraries(sensor_data_fusion_test PRIVATE
    gtest
    gtest_main
    pthread
    sensor_fusion
    autopilot_system
    aircraft_configuration
    Eigen3::Eigen
)

# Add the test
add_test(NAME sensor_data_fusion_test COMMAND sensor_data_fusion_test)