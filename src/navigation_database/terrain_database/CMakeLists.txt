# Terrain Database Management CMakeLists.txt

add_library(terrain_database_manager
    terrain_database_manager.cpp
)

target_include_directories(terrain_database_manager PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)

target_link_libraries(terrain_database_manager
    PRIVATE
        navigation_database
        ${CMAKE_THREAD_LIBS_INIT}
)