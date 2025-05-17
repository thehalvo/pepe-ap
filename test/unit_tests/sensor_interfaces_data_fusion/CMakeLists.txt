# Sensor Interfaces & Data Fusion unit tests
add_executable(sensor_interface_test sensor_interface_test.cpp)
target_link_libraries(sensor_interface_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    sensor_lib
    data_fusion_lib
)

# Register the test
add_test(NAME sensor_interface_test COMMAND sensor_interface_test)