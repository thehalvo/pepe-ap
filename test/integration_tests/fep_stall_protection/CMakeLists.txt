# Flight Envelope Protection and Stall Protection integration tests

# Define source files
set(TEST_SOURCES
    fep_stall_protection_test.cpp
)

# Add the test executable
add_executable(fep_stall_protection_test ${TEST_SOURCES})

# Link against GTest and project libraries
target_link_libraries(fep_stall_protection_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    # Project libraries needed for this test
)

# Add the test
add_test(NAME fep_stall_protection_test COMMAND fep_stall_protection_test)