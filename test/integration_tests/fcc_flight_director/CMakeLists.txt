# FCC and Flight Director integration tests

# Define source files
set(TEST_SOURCES
    fcc_flight_director_test.cpp
)

# Add the test executable
add_executable(fcc_flight_director_test ${TEST_SOURCES})

# Find Eigen3 for test
find_package(Eigen3 REQUIRED NO_MODULE)

# Set include directories
target_include_directories(fcc_flight_director_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

# Link against GTest and project libraries
target_link_libraries(fcc_flight_director_test PRIVATE
    gtest
    gtest_main
    pthread
    autopilot_flight_director
    flight_control_computer
    sensor_interface
    aircraft_configuration
    Eigen3::Eigen
)

# Add the test
add_test(NAME fcc_flight_director_test COMMAND fcc_flight_director_test)