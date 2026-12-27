# Flight Envelope Protection and Stall Protection integration tests

# Define source files
set(TEST_SOURCES
    fep_stall_protection_test.cpp
)

# Add the test executable
add_executable(fep_stall_protection_test ${TEST_SOURCES})

# Find Eigen3 for test
find_package(Eigen3 REQUIRED NO_MODULE)

# Set include directories
target_include_directories(fep_stall_protection_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

# Link against GTest and project libraries
target_link_libraries(fep_stall_protection_test PRIVATE
    gtest
    gtest_main
    pthread
    flight_envelope_protection
    stall_protection
    aircraft_configuration
    autopilot_system
    Eigen3::Eigen
)

# Add the test
add_test(NAME fep_stall_protection_test COMMAND fep_stall_protection_test)
set_tests_properties(fep_stall_protection_test PROPERTIES LABELS "IR-SP-06")
