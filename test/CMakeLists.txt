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

# Coverage configuration
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        # Add coverage flags
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage")
        set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --coverage")
        
        # Custom target for coverage report
        find_program(GCOVR gcovr)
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
    endif()
endif()