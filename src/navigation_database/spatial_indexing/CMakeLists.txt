# Spatial Indexing Management CMakeLists.txt
# NOTE: spatial_index_manager.cpp is incomplete and excluded from build

add_library(spatial_index_manager INTERFACE)

target_include_directories(spatial_index_manager INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../include
)