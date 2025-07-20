# Stall Protection System unit tests
add_executable(sps_test sps_test.cpp)
target_link_libraries(sps_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    sps_lib
)

# Register the test
add_test(NAME sps_test COMMAND sps_test)

# Stick Shaker/Pusher unit tests
add_executable(stick_shaker_pusher_test stick_shaker_pusher_test.cpp)
target_link_libraries(stick_shaker_pusher_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    sps_lib
)

# Register the test
add_test(NAME stick_shaker_pusher_test COMMAND stick_shaker_pusher_test)

# Enhanced SPS tests
add_executable(test_enhanced_sps test_enhanced_sps.cpp)
target_link_libraries(test_enhanced_sps PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    sps_lib
)

# Register the test
add_test(NAME test_enhanced_sps COMMAND test_enhanced_sps)