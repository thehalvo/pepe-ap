# Waypoint Database Management CMakeLists.txt
# NOTE: waypoint_database_manager.cpp is incomplete and excluded from build

add_library(waypoint_database_manager INTERFACE)

target_include_directories(waypoint_database_manager INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)