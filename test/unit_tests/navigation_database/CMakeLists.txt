# Navigation Database Unit Tests CMakeLists.txt

# Add the navigation database test executable
add_executable(navigation_database_test
    navigation_database_test.cpp
    navigation_database_integration_test.cpp
    terrain_database_test.cpp
    waypoint_database_test.cpp
    spatial_indexing_test.cpp
)

target_include_directories(navigation_database_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../
)

target_link_libraries(navigation_database_test
    PRIVATE
        navigation_database
        terrain_database_manager
        waypoint_database_manager
        spatial_index_manager
        aircraft_configuration
        gtest
        gtest_main
        gmock
        gmock_main
        ${CMAKE_THREAD_LIBS_INIT}
)

# Register the test with CTest
add_test(NAME NavigationDatabaseTest COMMAND navigation_database_test)

# Set test properties for certification evidence
set_tests_properties(NavigationDatabaseTest PROPERTIES
    LABELS "unit;navigation_database;dal_b"
    TIMEOUT 120
    PASS_REGULAR_EXPRESSION "PASSED"
    FAIL_REGULAR_EXPRESSION "FAILED"
)

# Add test data files
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/test_data/terrain_db.dat
    ${CMAKE_BINARY_DIR}/test/terrain_db.dat
    COPYONLY
)

configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/test_data/waypoint_db.dat
    ${CMAKE_BINARY_DIR}/test/waypoint_db.dat
    COPYONLY
)

# Coverage analysis for DO-178C compliance
if(ENABLE_COVERAGE)
    target_compile_options(navigation_database_test PRIVATE --coverage)
    target_link_libraries(navigation_database_test PRIVATE --coverage)
endif()

# Add performance benchmarks
add_executable(navigation_database_benchmark
    navigation_database_benchmark.cpp
)

target_include_directories(navigation_database_benchmark PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)

target_link_libraries(navigation_database_benchmark
    PRIVATE
        navigation_database
        aircraft_configuration
        benchmark
        benchmark_main
        ${CMAKE_THREAD_LIBS_INIT}
)