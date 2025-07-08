# Fuel Management Unit Tests CMakeLists.txt
# DO-178C DAL B compliance testing

# Test source files
set(FUEL_MANAGEMENT_TEST_SOURCES
    fuel_management_interface_test.cpp
    fuel_system_manager_test.cpp
    fuel_sensor_test.cpp
    fuel_integration_test.cpp
)

# Create test executable
add_executable(fuel_management_tests ${FUEL_MANAGEMENT_TEST_SOURCES})

# Link required libraries
target_link_libraries(fuel_management_tests
    fuel_management
    ap_types
    logger
    certification
    gtest
    gtest_main
    pthread
)

# Include directories
target_include_directories(fuel_management_tests
    PRIVATE
        ${CMAKE_SOURCE_DIR}/include
        ${CMAKE_SOURCE_DIR}/src/fuel_management
        ${CMAKE_SOURCE_DIR}/test/test_utils
)

# Compiler flags for testing
target_compile_options(fuel_management_tests PRIVATE
    -Wall
    -Wextra
    -Werror
    -pedantic
    -std=c++17
    -g
    -O0
    --coverage
)

# Link flags for coverage
target_link_options(fuel_management_tests PRIVATE
    --coverage
)

# Add preprocessor definitions for testing
target_compile_definitions(fuel_management_tests PRIVATE
    UNIT_TESTING
    DAL_B_COMPLIANCE
    DO_178C_TESTING
)

# Register tests with CTest
add_test(NAME FuelManagementUnitTests COMMAND fuel_management_tests)

# Set test properties
set_tests_properties(FuelManagementUnitTests PROPERTIES
    TIMEOUT 300
    LABELS "unit;fuel_management;dal_b"
)

# Coverage target
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    find_program(GCOV_PATH gcov)
    find_program(LCOV_PATH lcov)
    find_program(GENHTML_PATH genhtml)
    
    if(GCOV_PATH AND LCOV_PATH AND GENHTML_PATH)
        add_custom_target(fuel_management_coverage
            COMMAND ${LCOV_PATH} --directory . --capture --output-file fuel_management_coverage.info
            COMMAND ${LCOV_PATH} --remove fuel_management_coverage.info '/usr/*' '*/test/*' --output-file fuel_management_coverage.info
            COMMAND ${GENHTML_PATH} fuel_management_coverage.info --output-directory fuel_management_coverage_html
            WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
            COMMENT "Generating fuel management test coverage report"
        )
    endif()
endif()