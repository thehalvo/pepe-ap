# Integration tests
# Create subdirectories for different component integration tests
add_subdirectory(fcc_flight_director)
add_subdirectory(sensor_data_fusion)
add_subdirectory(fep_stall_protection)

# Set compiler flags for integration tests
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# Add coverage flags if in Debug mode
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage")
endif()
