# Autopilot Flight Director unit tests
add_executable(afd_test afd_test.cpp)
target_link_libraries(afd_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Register the test
add_test(NAME afd_test COMMAND afd_test)