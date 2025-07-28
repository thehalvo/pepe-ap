# Performance Tests CMakeLists.txt

# Find required packages
find_package(Threads REQUIRED)

# Performance test executable
add_executable(fep_performance_validation_test
    fep_performance_validation_test.cpp
)

target_link_libraries(fep_performance_validation_test
    PRIVATE
    flight_envelope_protection
    configuration
    warning_system
    test_utils
    GTest::gtest
    GTest::gtest_main
    Threads::Threads
)

# Register test with CTest
add_test(NAME FEPPerformanceValidation
    COMMAND fep_performance_validation_test
)

# Set test properties for performance tests
set_tests_properties(FEPPerformanceValidation PROPERTIES
    TIMEOUT 300  # 5 minutes timeout for performance tests
    LABELS "Performance;FEP;DO178C"
)

# Custom target for running performance tests
add_custom_target(performance_tests
    COMMAND ${CMAKE_CTEST_COMMAND} -L Performance -V
    DEPENDS fep_performance_validation_test
    COMMENT "Running performance validation tests"
)

# DO-178C performance validation report target
add_custom_target(fep_performance_report
    COMMAND fep_performance_validation_test --gtest_output=xml:${CMAKE_BINARY_DIR}/test_results/fep_performance.xml
    DEPENDS fep_performance_validation_test
    COMMENT "Generating FEP performance validation report for DO-178C compliance"
)