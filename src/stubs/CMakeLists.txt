# Stub implementations for temporarily disabled modules
add_library(stubs STATIC
    timing_validation_stubs.cpp
    additional_stubs.cpp
)

target_include_directories(stubs
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(stubs
    PUBLIC
    Eigen3::Eigen
)
