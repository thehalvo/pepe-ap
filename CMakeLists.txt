cmake_minimum_required(VERSION 3.14)
project(PepeAutopilot VERSION 0.1.0 LANGUAGES CXX)

# Specify C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Set default build type if not specified
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "Choose the build type (Debug/Release)" FORCE)
endif()

option(ENABLE_COVERAGE "Build instrumented targets and collect measured coverage" ON)
set(COVERAGE_OUTPUT_DIR "${CMAKE_SOURCE_DIR}/test/coverage/coverage_reports" CACHE PATH
    "Directory for measured coverage artifacts")

set(AP_COVERAGE_BACKEND "NONE")
set(AP_COVERAGE_MCDC_ENABLED OFF)
if(ENABLE_COVERAGE AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  include(CheckCXXSourceCompiles)
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
    add_link_options(-fprofile-instr-generate)
    set(CMAKE_REQUIRED_FLAGS "-fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc")
    check_cxx_source_compiles(
      "int main() { bool first = true; bool second = false; return first && second; }"
      AP_COVERAGE_MCDC_PROBE)
    unset(CMAKE_REQUIRED_FLAGS)
    if(AP_COVERAGE_MCDC_PROBE)
      add_compile_options(-fcoverage-mcdc)
      set(AP_COVERAGE_MCDC_ENABLED ON)
    endif()
    set(AP_COVERAGE_BACKEND "LLVM")
  else()
    add_compile_options(--coverage -fprofile-update=atomic)
    add_link_options(--coverage)
    set(CMAKE_REQUIRED_FLAGS "--coverage -fcondition-coverage")
    check_cxx_source_compiles(
      "int main() { bool first = true; bool second = false; return first && second; }"
      AP_COVERAGE_MCDC_PROBE)
    unset(CMAKE_REQUIRED_FLAGS)
    if(AP_COVERAGE_MCDC_PROBE)
      add_compile_options(-fcondition-coverage)
      set(AP_COVERAGE_MCDC_ENABLED ON)
    endif()
    set(AP_COVERAGE_BACKEND "GCOV")
  endif()
  message(STATUS "Measured coverage instrumentation enabled with ${AP_COVERAGE_BACKEND}")
  if(AP_COVERAGE_MCDC_ENABLED)
    message(STATUS "MC DC instrumentation enabled")
  else()
    message(WARNING "The selected compiler does not provide MC DC instrumentation")
  endif()
endif()

# Enable warnings
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
elseif(MSVC)
  add_compile_options(/W4)
endif()

# Define the include directory for the project
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
find_package(OpenSSL REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

enable_testing()

# Output directory setup
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# Add subdirectories
add_subdirectory(src)
add_subdirectory(test)
add_subdirectory(tools)

add_executable(test_flight_test_data_correlation
  tests/test_flight_test_data_correlation.cpp
)
target_link_libraries(test_flight_test_data_correlation
  PRIVATE
  autopilot_system
  flight_test
  GTest::gtest_main
  GTest::gmock
  pthread
  OpenSSL::SSL
  OpenSSL::Crypto
)
add_test(NAME FlightTestDataCorrelationTests COMMAND test_flight_test_data_correlation)

add_executable(test_flight_test_file_parser
  tests/test_flight_test_file_parser.cpp
)
target_link_libraries(test_flight_test_file_parser
  PRIVATE
  autopilot_system
  flight_test
  GTest::gtest_main
  GTest::gmock
  pthread
  OpenSSL::SSL
  OpenSSL::Crypto
)
add_test(NAME FlightTestFileParserTests COMMAND test_flight_test_file_parser)
set_tests_properties(
  FlightTestDataCorrelationTests
  FlightTestFileParserTests
  PROPERTIES TIMEOUT 60 LABELS "unit"
)

add_executable(test_arinc429_sensor_input_adapter
  tests/test_arinc429_sensor_input_adapter.cpp
  tests/test_arinc429_aoa_sps_flow.cpp
  tests/test_arinc_transport_timing.cpp
  tests/test_control_surface_actuator_manager.cpp
)
target_link_libraries(test_arinc429_sensor_input_adapter
  PRIVATE
  autopilot_system
  GTest::gtest_main
  GTest::gmock
  Eigen3::Eigen
  pthread
)
add_test(
  NAME ARINC429SensorInputAdapterTests
  COMMAND test_arinc429_sensor_input_adapter
    --gtest_filter=-ARINC429SensorInputAdapterTest.ScheduledFusionPreservesSecondaryIdentityAcrossBothChannelOrders
)
add_test(
  NAME ARINC429ScheduledFailoverTest
  COMMAND test_arinc429_sensor_input_adapter
    --gtest_filter=ARINC429SensorInputAdapterTest.ScheduledFusionPreservesSecondaryIdentityAcrossBothChannelOrders
)
set_tests_properties(
  ARINC429SensorInputAdapterTests
  PROPERTIES TIMEOUT 60 LABELS "unit;IR-FCC-01;FR-FCC-02;IR-SP-01;IR-SP-02"
)
set_tests_properties(
  ARINC429ScheduledFailoverTest
  PROPERTIES TIMEOUT 60 LABELS "unit;VR-FCC-04;SR-FCC-05;DR-SIF-02"
)

add_executable(test_startup_hardware_requirements
  tests/test_startup_hardware_requirements.cpp
)
target_link_libraries(test_startup_hardware_requirements
  PRIVATE
  autopilot_system
  fcc
  GTest::gtest_main
  pthread
)
add_test(NAME StartupHardwareRequirementsTests
  COMMAND test_startup_hardware_requirements)
set_tests_properties(
  StartupHardwareRequirementsTests
  PROPERTIES TIMEOUT 60 LABELS "unit"
)

add_executable(test_fcc_fms_external_acquisition
  tests/test_fcc_fms_external_acquisition.cpp
)
target_link_libraries(test_fcc_fms_external_acquisition
  PRIVATE
  autopilot_system
  fcc
  autopilot_flight_director
  fms_interface
  navigation_database
  GTest::gtest_main
  pthread
)
add_test(NAME FCCFMSExternalAcquisitionTests
  COMMAND test_fcc_fms_external_acquisition)
set_tests_properties(
  FCCFMSExternalAcquisitionTests
  PROPERTIES TIMEOUT 60 LABELS "unit;IR-FCC-06;IR-AFDM-04"
)

# Certification and ARP4754A compliance
option(BUILD_CERTIFICATION "Build certification infrastructure" ON)
option(BUILD_ARP4754A_TOOLS "Build ARP4754A compliance tools" ON)

# Documentation options
option(BUILD_DOCUMENTATION "Build documentation" ON)

# Add Doxygen target if building documentation
if(BUILD_DOCUMENTATION)
  find_package(Doxygen)
  if(DOXYGEN_FOUND)
    message(STATUS "Doxygen found, configuring documentation build")
    
    # Doxygen will generate documentation in the docs directory
    set(DOXYGEN_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile)
    
    # Define key variables for Doxygen configuration
    set(DOXYGEN_PROJECT_NAME "Pepe Autopilot")
    set(DOXYGEN_PROJECT_NUMBER ${PROJECT_VERSION})
    set(DOXYGEN_PROJECT_BRIEF "DO-178C certifiable autopilot system")
    set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/docs)
    set(DOXYGEN_WARN_LOGFILE ${CMAKE_CURRENT_BINARY_DIR}/doxygen_warnings.log)
    
    # Create output directory if it doesn't exist
    file(MAKE_DIRECTORY ${DOXYGEN_OUTPUT_DIRECTORY})
    
    # Primary docs target
    add_custom_target(docs
      COMMAND ${DOXYGEN_EXECUTABLE} ${DOXYGEN_CONFIG_FILE}
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      COMMENT "Generating API documentation with Doxygen"
      VERBATIM)
      
    # Certification documentation target
    add_custom_target(cert_docs
      COMMAND ${DOXYGEN_EXECUTABLE} ${DOXYGEN_CONFIG_FILE}
      COMMAND ${CMAKE_COMMAND} -E echo "Generating certification documentation and requirements traceability matrix"
      COMMAND ${CMAKE_COMMAND} -E copy_directory ${DOXYGEN_OUTPUT_DIRECTORY}/html ${DOXYGEN_OUTPUT_DIRECTORY}/certification
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      DEPENDS docs
      COMMENT "Generating certification documentation for DO-178C"
      VERBATIM)
      
    # Install documentation to standard location
    install(DIRECTORY ${DOXYGEN_OUTPUT_DIRECTORY}/html
            DESTINATION share/doc/${PROJECT_NAME}
            COMPONENT documentation
            OPTIONAL)
            
    # Print documentation info after build
    add_custom_command(TARGET docs POST_BUILD
      COMMAND ${CMAKE_COMMAND} -E echo "Documentation generated at ${DOXYGEN_OUTPUT_DIRECTORY}/html/index.html"
      VERBATIM)
  else()
    message(WARNING "Doxygen not found, documentation will not be built")
    # Optional auto-install of Doxygen on some platforms
    if(${CMAKE_SYSTEM_NAME} MATCHES "Linux")
      message(STATUS "You can install Doxygen on Ubuntu/Debian with: sudo apt-get install doxygen graphviz")
    elseif(${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
      message(STATUS "You can install Doxygen on macOS with: brew install doxygen graphviz")
    endif()
  endif()
endif()

# Print configuration info
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
