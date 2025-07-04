# Waypoint Database Management CMakeLists.txt

add_library(waypoint_database_manager
    waypoint_database_manager.cpp
)

target_include_directories(waypoint_database_manager PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)

target_link_libraries(waypoint_database_manager
    PRIVATE
        navigation_database
        ${CMAKE_THREAD_LIBS_INIT}
)