# Spatial Indexing Management CMakeLists.txt

add_library(spatial_index_manager
    spatial_index_manager.cpp
)

target_include_directories(spatial_index_manager PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)

target_link_libraries(spatial_index_manager
    PRIVATE
        navigation_database
        ${CMAKE_THREAD_LIBS_INIT}
)