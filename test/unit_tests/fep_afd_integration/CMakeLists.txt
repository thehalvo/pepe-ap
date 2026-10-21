# FEP-AFD Integration Unit Tests

# Create the test executable
add_executable(fep_afd_integration_test
    fep_afd_integration_test.cpp
    fep_afd_mode_transition_test.cpp
)

# Link against required libraries
target_link_libraries(fep_afd_integration_test
    # Core autopilot libraries
    autopilot_flight_director
    flight_envelope_protection
    enhanced_fep_with_metrics
    fep_afd_coordination
    
    # Configuration and utilities
    aircraft_configuration
    
    # Test framework
    gtest_main
    gmock_main
    pthread
)

# Set include directories
target_include_directories(fep_afd_integration_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/flight_envelope_protection
    ${CMAKE_SOURCE_DIR}/src/autopilot_flight_director_mode_manager
    ${CMAKE_SOURCE_DIR}/test
)

# Set compilation properties
set_target_properties(fep_afd_integration_test PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add compiler flags for testing
target_compile_options(fep_afd_integration_test PRIVATE
    -Wall -Wextra -Werror
    -DTESTING_ENABLED
    $<$<CONFIG:Debug>:-g -O0>
    $<$<CONFIG:Release>:-O3 -DNDEBUG>
)

# Add test to CTest
add_test(NAME FEPAFDIntegrationTest COMMAND fep_afd_integration_test)

# Set test properties for timing requirements verification
set_tests_properties(FEPAFDIntegrationTest PROPERTIES
    TIMEOUT 60  # 60 second timeout for timing verification
    LABELS "integration;timing;critical"
)

# Add coverage target if in debug mode
if(CMAKE_BUILD_TYPE STREQUAL "Debug" AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(fep_afd_integration_test PRIVATE --coverage)
    target_link_libraries(fep_afd_integration_test gcov)
endif()

# Create integration test library for reuse
add_library(fep_afd_integration_test_lib STATIC
    fep_afd_integration_test.cpp
    fep_afd_mode_transition_test.cpp
)

target_link_libraries(fep_afd_integration_test_lib
    autopilot_flight_director
    flight_envelope_protection
    enhanced_fep_with_metrics
    fep_afd_coordination
    aircraft_configuration
    gtest
    gmock
)

target_include_directories(fep_afd_integration_test_lib PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src/flight_envelope_protection
    ${CMAKE_SOURCE_DIR}/src/autopilot_flight_director_mode_manager
    ${CMAKE_SOURCE_DIR}/test
)

set_target_properties(fep_afd_integration_test_lib PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)
