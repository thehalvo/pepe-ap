# Sensor Interface and Data Fusion integration tests

# Define source files
set(TEST_SOURCES
    sensor_data_fusion_test.cpp
)

# Add the test executable
add_executable(sensor_data_fusion_test ${TEST_SOURCES})

# Link against GTest and project libraries
target_link_libraries(sensor_data_fusion_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    # Project libraries needed for this test
)

# Add the test
add_test(NAME sensor_data_fusion_test COMMAND sensor_data_fusion_test)