cmake_minimum_required(VERSION 3.14)
project(AutopilotSystem VERSION 0.1.0 LANGUAGES CXX)

# Specify C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Set default build type if not specified
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "Choose the build type (Debug/Release)" FORCE)
endif()

# Enable warnings
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
elseif(MSVC)
  add_compile_options(/W4 /WX)
endif()

# Define the include directory for the project
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# Add subdirectories
add_subdirectory(src)
add_subdirectory(test)
add_subdirectory(tools)

# Testing
enable_testing()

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
    set(DOXYGEN_PROJECT_NAME "Autopilot System")
    set(DOXYGEN_PROJECT_NUMBER ${PROJECT_VERSION})
    set(DOXYGEN_PROJECT_BRIEF "DO-178C Certifiable Autopilot System")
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

# Output directory setup
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# Print configuration info
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")