# Add source files to parent library
target_sources(fcc
    PRIVATE
    redundancy_manager.cpp
    fcc_channel.cpp
    redundancy_manager_bit.cpp
    fault_detection_timing_monitor.cpp
    channel_failover_transient_analyzer.cpp
)
