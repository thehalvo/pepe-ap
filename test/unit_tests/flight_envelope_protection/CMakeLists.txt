# Flight Envelope Protection unit tests
add_executable(fep_test fep_test.cpp)
target_link_libraries(fep_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fep_lib
)

# Register the test
add_test(NAME fep_test COMMAND fep_test)