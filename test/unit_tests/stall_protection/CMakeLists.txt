# Stall Protection System unit tests
add_executable(sps_test sps_test.cpp)
target_link_libraries(sps_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    sps_lib
)

# Register the test
add_test(NAME sps_test COMMAND sps_test)