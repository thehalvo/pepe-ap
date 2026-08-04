# Navigation Database Management System CMakeLists.txt

add_library(navigation_database
    navigation_database.cpp
)

target_include_directories(navigation_database PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
)

target_link_libraries(navigation_database
    PUBLIC
        aircraft_configuration
        fms_interface
        ${CMAKE_THREAD_LIBS_INIT}
)

# Add subdirectories for specialized components
add_subdirectory(terrain_database)
add_subdirectory(waypoint_database)
add_subdirectory(spatial_indexing)

# Install headers
install(FILES
    ../../include/navigation_database.h
    DESTINATION include
)
