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

# Find Eigen for aircraft dynamics model
find_package(Eigen3 3.3 QUIET)

# If not found, provide option to fetch it
if(NOT Eigen3_FOUND)
    include(FetchContent)
    FetchContent_Declare(
        eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG 3.4.0
    )
    # Don't build Eigen tests and examples
    set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
    set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
    # Fetch and make available
    FetchContent_MakeAvailable(eigen)
endif()

# Include directories
include_directories(
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src
    ${PROJECT_SOURCE_DIR}/test  # Make mock hardware interfaces available to all tests
    ${EIGEN3_INCLUDE_DIR}
)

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

# Coverage configuration
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        # Add coverage flags for MC/DC analysis
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -fprofile-arcs -ftest-coverage")
        set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")
        
        # For MC/DC analysis with GCC
        if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
            set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-update=atomic")
        endif()
        
        # Custom target for coverage report
        find_program(GCOVR gcovr)
        find_program(LCOV lcov)
        find_program(GENHTML genhtml)
        
        if(GCOVR)
            add_custom_target(coverage
                COMMAND ${GCOVR} --root ${PROJECT_SOURCE_DIR}
                          --exclude-throw-branches
                          --exclude-unreachable-branches
                          --exclude "test/*"
                          --html-details=${CMAKE_BINARY_DIR}/coverage.html
                          --xml-pretty -o ${CMAKE_BINARY_DIR}/coverage.xml
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating coverage report"
            )
        endif()
        
        # MC/DC Coverage Analysis using LCOV
        if(LCOV AND GENHTML)
            add_custom_target(mcdc_coverage
                COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/mcdc_coverage
                COMMAND ${LCOV} --capture --directory ${CMAKE_BINARY_DIR} --output-file ${CMAKE_BINARY_DIR}/mcdc_coverage/coverage.info
                COMMAND ${LCOV} --remove ${CMAKE_BINARY_DIR}/mcdc_coverage/coverage.info 
                          '*/test/*' '*/build/*' '*/googletest/*' '*/eigen/*' 
                          --output-file ${CMAKE_BINARY_DIR}/mcdc_coverage/filtered_coverage.info
                COMMAND ${GENHTML} ${CMAKE_BINARY_DIR}/mcdc_coverage/filtered_coverage.info 
                          --output-directory ${CMAKE_BINARY_DIR}/mcdc_coverage/html
                          --branch-coverage --function-coverage --demangle-cpp
                COMMAND ${CMAKE_COMMAND} -E echo "MC/DC coverage report generated at ${CMAKE_BINARY_DIR}/mcdc_coverage/html/index.html"
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating MC/DC coverage analysis report"
                DEPENDS coverage
            )
            
            # DAL A specific MC/DC coverage target
            add_custom_target(dal_a_mcdc_coverage
                COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/dal_a_coverage
                COMMAND ${LCOV} --capture --directory ${CMAKE_BINARY_DIR} --output-file ${CMAKE_BINARY_DIR}/dal_a_coverage/coverage.info
                COMMAND ${LCOV} --extract ${CMAKE_BINARY_DIR}/dal_a_coverage/coverage.info 
                          '*/flight_envelope_protection/*' '*/stall_protection/*' '*/flight_control_computers/*'
                          --output-file ${CMAKE_BINARY_DIR}/dal_a_coverage/dal_a_filtered.info
                COMMAND ${GENHTML} ${CMAKE_BINARY_DIR}/dal_a_coverage/dal_a_filtered.info 
                          --output-directory ${CMAKE_BINARY_DIR}/dal_a_coverage/html
                          --branch-coverage --function-coverage --demangle-cpp
                          --title "DAL A Components MC/DC Coverage"
                COMMAND ${CMAKE_COMMAND} -E echo "DAL A MC/DC coverage report at ${CMAKE_BINARY_DIR}/dal_a_coverage/html/index.html"
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating DAL A specific MC/DC coverage analysis"
                DEPENDS coverage
            )
        endif()
    endif()
endif()