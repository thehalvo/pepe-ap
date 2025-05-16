# Add source files to parent library
target_sources(sensor_fusion
    PRIVATE
    data_fusion_manager.cpp
    kalman_filter.cpp
    complementary_filter.cpp
)
