# Ensure C++17 standard for all tests
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find Google Test package
find_package(GTest QUIET)

# If not found, provide option to fetch it
if(NOT GTEST_FOUND)
    include(FetchContent)
    FetchContent_Declare(
        googletest
        GIT_REPOSITORY https://github.com/google/googletest.git
        GIT_TAG release-1.12.1
    )
    # Configure GoogleTest build options
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    set(BUILD_GMOCK ON CACHE BOOL "" FORCE)
    set(BUILD_GTEST ON CACHE BOOL "" FORCE)
    # Fetch and make available
    FetchContent_MakeAvailable(googletest)
endif()

# Use Eigen for aircraft dynamics model (same as main build)
find_package(Eigen3 REQUIRED NO_MODULE)
get_target_property(EIGEN3_INCLUDE_DIR Eigen3::Eigen INTERFACE_INCLUDE_DIRECTORIES)

# Include directories
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src
    ${PROJECT_SOURCE_DIR}/test
    ${EIGEN3_INCLUDE_DIR}
)

# Deterministic fault injection evidence execution
find_package(Python3 COMPONENTS Interpreter REQUIRED)
if(UNIX)
    add_test(
        NAME ApplicationFusedStateTest
        COMMAND ${Python3_EXECUTABLE}
                ${PROJECT_SOURCE_DIR}/test/integration_tests/application_fused_state_test.py
                $<TARGET_FILE:autopilot_app>
    )
    set_tests_properties(ApplicationFusedStateTest PROPERTIES
        TIMEOUT 40 RUN_SERIAL TRUE
        LABELS "fr_fcc_02;fr_sif_08;ir_afdm_06;IR-FCC-01;IR-FCC-03;IR-AFDM-02;IR-SP-01"
    )
endif()

set(FAULT_INJECTION_EVIDENCE_DIR "${CMAKE_BINARY_DIR}/coverage_reports/fault_injection")
add_test(
    NAME FaultInjectionEvidence
    COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/hardware_fault_injection_executor.py
            --dry-run
            --scenario all
            --dal-level A
            --output ${FAULT_INJECTION_EVIDENCE_DIR}
)
set_tests_properties(FaultInjectionEvidence PROPERTIES
    TIMEOUT 60
    LABELS "fault_injection;vr_fcc_04;vr_sif_01;certification"
)

add_executable(test_hil_test_result_reporting
    hil_test_result_reporting_test.cpp
    ${CMAKE_SOURCE_DIR}/test/aircraft_dynamics_model.cpp
)

target_link_libraries(test_hil_test_result_reporting
    PRIVATE
    autopilot_system
    GTest::gtest_main
    pthread
)

add_test(NAME HILTestResultReportingTests COMMAND test_hil_test_result_reporting)

# Add unit tests
add_subdirectory(unit_tests)

# Add integration tests
add_subdirectory(integration_tests)

# Add system tests
add_subdirectory(system_tests)

# Add performance tests
add_subdirectory(performance_tests)

# Add acceptance tests
add_subdirectory(acceptance_tests)

# Add HAL tests
add_subdirectory(hal)

# Coverage report generation
if(ENABLE_COVERAGE AND NOT AP_COVERAGE_BACKEND STREQUAL "NONE")
    find_package(Python3 COMPONENTS Interpreter REQUIRED)

    add_custom_target(coverage_reports
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/coverage_collection.py
                --build-dir ${CMAKE_BINARY_DIR}
                --source-dir ${PROJECT_SOURCE_DIR}/src
                --output-dir ${COVERAGE_OUTPUT_DIR}
        WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
        COMMENT "Collecting measured coverage reports"
        VERBATIM
    )

    add_test(
        NAME GenerateMeasuredCoverageReports
        COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/coverage_collection.py
                --build-dir ${CMAKE_BINARY_DIR}
                --source-dir ${PROJECT_SOURCE_DIR}/src
                --output-dir ${COVERAGE_OUTPUT_DIR}
    )

    function(collect_test_names directory output_variable)
        get_property(directory_tests DIRECTORY "${directory}" PROPERTY TESTS)
        get_property(directory_subdirectories DIRECTORY "${directory}" PROPERTY SUBDIRECTORIES)
        set(collected_tests ${directory_tests})
        foreach(subdirectory IN LISTS directory_subdirectories)
            collect_test_names("${subdirectory}" nested_tests)
            list(APPEND collected_tests ${nested_tests})
        endforeach()
        set(${output_variable} ${collected_tests} PARENT_SCOPE)
    endfunction()

    collect_test_names("${CMAKE_CURRENT_SOURCE_DIR}" all_autopilot_tests)
    list(REMOVE_ITEM all_autopilot_tests GenerateMeasuredCoverageReports)
    set_tests_properties(GenerateMeasuredCoverageReports PROPERTIES
        LABELS coverage
        DEPENDS "${all_autopilot_tests}"
    )
endif()
