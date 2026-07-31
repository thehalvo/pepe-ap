# Add source files to parent library
target_sources(fcc
    PRIVATE
    redundancy_manager.cpp
    fcc_channel.cpp
    # redundancy_manager_bit.cpp  # Temporarily disabled due to duplicate runBuiltInTest
    fault_detection_timing_monitor.cpp
    channel_isolation_timing_monitor.cpp
    channel_failover_transient_analyzer.cpp
    dual_redundant_fcc_architecture.cpp
    cross_channel_monitor.cpp
    automatic_channel_switching.cpp
    input_data_mismatch_detector.cpp
    enhanced_channel_voting_mechanism.cpp
    transient_disruption_validator.cpp
    channel_synchronization.cpp
    # SR-FCC-06 Real time 200ms failover deadline enforcement
    failover_deadline_enforcer.cpp
)
