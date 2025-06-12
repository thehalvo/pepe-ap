# Flight Envelope Protection unit tests
add_executable(fep_test fep_test.cpp)
target_link_libraries(fep_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fep_lib
)

# FEP Safety Allocation unit tests
add_executable(fep_safety_allocation_test fep_safety_allocation_test.cpp)
target_link_libraries(fep_safety_allocation_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fep_lib
)

# FEP Performance Metrics unit tests
add_executable(fep_performance_metrics_test fep_performance_metrics_test.cpp)
target_link_libraries(fep_performance_metrics_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fep_lib
)

# FEP Warning Integration unit tests
add_executable(fep_warning_integration_test fep_warning_integration_test.cpp)
target_link_libraries(fep_warning_integration_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    fep_lib
    warning_system_lib
)

# Register the tests
add_test(NAME fep_test COMMAND fep_test)
add_test(NAME fep_safety_allocation_test COMMAND fep_safety_allocation_test)
add_test(NAME fep_performance_metrics_test COMMAND fep_performance_metrics_test)
add_test(NAME fep_warning_integration_test COMMAND fep_warning_integration_test)