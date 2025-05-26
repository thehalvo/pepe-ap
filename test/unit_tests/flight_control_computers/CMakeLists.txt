# Flight Control Computer unit tests
add_executable(fcc_test 
    fcc_test.cpp
    redundancy_test.cpp
    performance_metrics_test.cpp
)
target_link_libraries(fcc_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fcc_lib
)

# Advanced sensor fault detection tests
add_executable(advanced_sensor_fault_detection_test 
    advanced_sensor_fault_detection_test.cpp
)
target_link_libraries(advanced_sensor_fault_detection_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fcc_lib
    Eigen3::Eigen
)

# Register the tests
add_test(NAME fcc_test COMMAND fcc_test)
add_test(NAME advanced_sensor_fault_detection_test COMMAND advanced_sensor_fault_detection_test)