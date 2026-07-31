# Flight Test subsystem sources
# Provides flight test data acquisition and certification integration
# for VR-FCC-01 through VR-FCC-05 verification requirements
# CR-PT-03/CR-PT-04: Flight test timing procedures for real-time timing verification

set(FLIGHT_TEST_SOURCES
    airborne_telemetry_acquisition.cpp
    flight_data_recorder_acquisition.cpp
    ../flight_test_data_correlation.cpp
    ../flight_test_file_parser.cpp
    ../flight_test_timing_procedures.cpp
)

# Create flight test library
add_library(flight_test STATIC ${FLIGHT_TEST_SOURCES})

# Find Eigen for matrix operations
find_package(Eigen3 REQUIRED NO_MODULE)

# Find jsoncpp for requirements traceability matrix
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)
if(NOT JSONCPP_FOUND)
    find_package(jsoncpp REQUIRED)
endif()

# Set include directories
target_include_directories(flight_test
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${JSONCPP_INCLUDE_DIRS}
)

# Link dependencies
target_link_libraries(flight_test
    PUBLIC
    ${JSONCPP_LIBRARIES}
    Eigen3::Eigen
    PRIVATE
    OpenSSL::SSL
    OpenSSL::Crypto
)

# Export library for use by other components
set(FLIGHT_TEST_LIBRARY flight_test PARENT_SCOPE)
