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

# Register the test
add_test(NAME fcc_test COMMAND fcc_test)