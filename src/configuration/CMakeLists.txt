# Aircraft configuration component
add_library(aircraft_configuration STATIC
    aircraft_configuration.cpp
)

# Set include directories for this library
target_include_directories(aircraft_configuration
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${JSONCPP_INCLUDE_DIRS}
)

# Add ALIAS target for backward compatibility with test files
add_library(configuration ALIAS aircraft_configuration)

# Set up library dependencies
target_link_libraries(aircraft_configuration
    PUBLIC
    ${JSONCPP_LIBRARIES}
)

target_link_directories(aircraft_configuration
    PUBLIC
    ${JSONCPP_LIBRARY_DIRS}
)
