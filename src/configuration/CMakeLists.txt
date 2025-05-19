# Aircraft configuration component
add_library(aircraft_configuration STATIC
    aircraft_configuration.cpp
)

# Set include directories for this library
target_include_directories(aircraft_configuration
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

# Set up library dependencies
target_link_libraries(aircraft_configuration
    PUBLIC
)