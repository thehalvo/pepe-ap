# Warning System Unit Tests

# Test executable for enhanced warning integration
add_executable(enhanced_warning_integration_test
    enhanced_warning_integration_test.cpp
)

target_link_libraries(enhanced_warning_integration_test
    # Core libraries
    warning_system
    flight_envelope_protection
    stall_protection
    aircraft_configuration
    ap_types
    
    # Test dependencies
    GTest::gtest
    GTest::gtest_main
    GTest::gmock
    
    # System libraries
    ${CMAKE_THREAD_LIBS_INIT}
)

target_include_directories(enhanced_warning_integration_test PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

# Add test to CTest
add_test(NAME enhanced_warning_integration_test COMMAND enhanced_warning_integration_test)

# Set test properties for DO-178C compliance
set_tests_properties(enhanced_warning_integration_test PROPERTIES
    LABELS "warning_system;integration;dal_b;timing_validation"
    TIMEOUT 30
)

# Add MC/DC coverage flags for DAL B compliance
if(ENABLE_MCDC_COVERAGE)
    target_compile_options(enhanced_warning_integration_test PRIVATE
        --coverage
        -fprofile-arcs
        -ftest-coverage
    )
    target_link_options(enhanced_warning_integration_test PRIVATE
        --coverage
    )
endif()