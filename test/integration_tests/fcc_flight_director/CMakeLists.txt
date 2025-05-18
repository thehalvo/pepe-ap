# FCC and Flight Director integration tests

# Define source files
set(TEST_SOURCES
    fcc_flight_director_test.cpp
)

# Add the test executable
add_executable(fcc_flight_director_test ${TEST_SOURCES})

# Link against GTest and project libraries
target_link_libraries(fcc_flight_director_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    # Project libraries needed for this test
)

# Add the test
add_test(NAME fcc_flight_director_test COMMAND fcc_flight_director_test)