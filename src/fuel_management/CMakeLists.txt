# Fuel Management System CMakeLists.txt
# DO-178C DAL B compliance implementation

set(FUEL_MANAGEMENT_SOURCES
    fuel_management_interface.cpp
    fuel_system_manager.cpp
    fuel_quantity_sensor.cpp
    fuel_flow_sensor.cpp
    fuel_monitoring_system.cpp
)

# Create fuel management library
add_library(fuel_management ${FUEL_MANAGEMENT_SOURCES})

# Link required libraries
target_link_libraries(fuel_management
    ap_types
    logger
    certification
    pthread
)

# Include directories
target_include_directories(fuel_management
    PUBLIC
        ${CMAKE_SOURCE_DIR}/include
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
)

# Compiler flags for DO-178C compliance
target_compile_options(fuel_management PRIVATE
    -Wall
    -Wextra
    -Werror
    -pedantic
    -std=c++17
    -fno-exceptions
    -fno-rtti
    -O2
    -g
)

# Add preprocessor definitions for DAL B compliance
target_compile_definitions(fuel_management PRIVATE
    DAL_B_COMPLIANCE
    DO_178C_COMPLIANCE
    FUEL_MANAGEMENT_VERSION="1.0.0"
)

# Install targets
install(TARGETS fuel_management
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)