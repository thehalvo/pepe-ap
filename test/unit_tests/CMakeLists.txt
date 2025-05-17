# Add subdirectories for each component's unit tests

# Flight Control Computers
add_subdirectory(flight_control_computers)

# Autopilot Flight Director
add_subdirectory(autopilot_flight_director)

# Sensor Interfaces & Data Fusion
add_subdirectory(sensor_interfaces_data_fusion)

# Flight Envelope Protection
add_subdirectory(flight_envelope_protection)

# Stall Protection
add_subdirectory(stall_protection)

# Set compiler flags for unit tests
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# Add coverage flags if in Debug mode
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage")
endif()