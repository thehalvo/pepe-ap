# Advanced Fault Handling Tests

# Find required packages
find_package(GTest REQUIRED)
find_package(Threads REQUIRED)

# Test sources
set(TEST_SOURCES
    test_byzantine_fault_tolerant_voter.cpp
    test_adaptive_reconfiguration_manager.cpp
    test_degraded_mode_operation.cpp
    test_arinc653_partitioning.cpp
    test_arinc653_health_monitoring.cpp
    test_partition_isolation_runtime_enforcer.cpp
    test_fep_arinc653_partition_adapter.cpp
)

# Create test executable for each test file
foreach(test_source ${TEST_SOURCES})
    # Extract test name from filename
    get_filename_component(test_name ${test_source} NAME_WE)
    
    # Create test executable
    add_executable(${test_name} ${test_source})
    
    # Link libraries
    target_link_libraries(${test_name}
        PRIVATE
            advanced_fault_handling
            flight_control_computers
            sensor_interfaces_data_fusion
            safety_monitors
            GTest::GTest
            GTest::Main
            ${CMAKE_THREAD_LIBS_INIT}
    )
    
    # Add to CTest
    add_test(NAME ${test_name} COMMAND ${test_name})
    
    # Set test properties
    set_tests_properties(${test_name} PROPERTIES
        TIMEOUT 60
        LABELS "advanced_fault_handling"
    )
endforeach()

# Integration test combining all components
add_executable(test_advanced_fault_handling_integration
    test_integration.cpp
)

target_link_libraries(test_advanced_fault_handling_integration
    PRIVATE
        advanced_fault_handling
        flight_control_computers
        sensor_interfaces_data_fusion
        safety_monitors
        autopilot_system
        GTest::GTest
        GTest::Main
        ${CMAKE_THREAD_LIBS_INIT}
)

add_test(NAME test_advanced_fault_handling_integration 
         COMMAND test_advanced_fault_handling_integration)

set_tests_properties(test_advanced_fault_handling_integration PROPERTIES
    TIMEOUT 120
    LABELS "integration;advanced_fault_handling"
)

# Performance benchmarks
if(BUILD_BENCHMARKS)
    add_executable(benchmark_byzantine_voting
        benchmark_byzantine_voting.cpp
    )
    
    target_link_libraries(benchmark_byzantine_voting
        PRIVATE
            advanced_fault_handling
            benchmark::benchmark
            ${CMAKE_THREAD_LIBS_INIT}
    )
endif()