# Advanced Fault Handling Module

This module provides advanced fault handling capabilities for the autopilot system, including Byzantine fault tolerance, adaptive reconfiguration, and degraded mode operations.

## Overview

The Advanced Fault Handling module consists of four main components:

1. **Byzantine Fault Tolerant (BFT) Voter** - Provides consensus among redundant channels even in the presence of Byzantine faults
2. **Adaptive Reconfiguration Manager** - Dynamically adjusts system configuration based on failures and resource constraints
3. **Degraded Mode Operation Manager** - Manages graceful degradation of functionality when resources are limited
4. **ARINC 653 Health Monitoring** - Active health monitoring with callback invocation, partition recovery, and watchdog support per DR-AFDM-03

## Key Features

### Byzantine Fault Tolerance
- Multiple consensus algorithms: Simple Majority, Byzantine Generals, PBFT, Castro-Liskov
- Automatic Byzantine channel detection and isolation
- Configurable fault tolerance (handles up to f Byzantine faults with 3f+1 channels)
- Fast path optimization for unanimous agreement
- Real-time performance suitable for flight control (< 100ms consensus)

### Adaptive Reconfiguration
- Automatic system reconfiguration based on:
  - Channel failures
  - Byzantine detection
  - Resource exhaustion
  - Performance degradation
- Progressive degradation through configuration levels:
  - Full Redundancy
  - Dual Redundancy
  - Single Channel
  - Minimal Function
  - Emergency Backup
- Automatic recovery when conditions improve
- Flight phase-aware reconfiguration for safety

### Degraded Mode Operations
- Multiple operational modes with graceful degradation:
  - Normal Operation
  - Reduced Performance
  - Essential Functions Only
  - Emergency Return
  - Manual Reversion
  - Hold Pattern
  - Safe Descent
- Function prioritization and selective disabling
- Resource-aware performance scaling
- Pilot notifications and advisories

### ARINC 653 Health Monitoring (DR-AFDM-03)
- Active health monitoring thread that runs continuously at configurable intervals
- Runtime health monitoring callbacks invoked when errors are detected:
  - Deadline misses
  - Budget overruns
  - Watchdog timeouts
  - Memory violations
  - Application errors
- Complete partition restart logic including:
  - Stopping all running processes
  - Clearing sampling and queuing port states
  - Resetting execution metrics
  - Re-initializing partition state to WARM_START or COLD_START
  - Invoking registered restart callbacks
- Watchdog monitoring with configurable timeout and missed kick thresholds
- Configurable recovery actions per error type and level:
  - IGNORE, CONFIRM, PARTITION_RESTART, WARM_RESTART, COLD_RESTART
  - MODULE_RESTART, MODULE_SHUTDOWN for system-level errors
- Integration with existing partition manager via IntegratedPartitionManager class

## Architecture

### Class Hierarchy

```
ByzantineFaultTolerantVoter<T>
├── Configuration
├── ChannelValue<T>
├── ConsensusResult<T>
└── PerformanceMetrics

AdaptiveReconfigurationManager
├── Configuration
├── ReconfigurationEvent
├── SystemResource
├── ComponentHealth
└── PerformanceMetrics

DegradedModeOperationManager
├── Configuration
├── FunctionDefinition
├── DegradedModeDefinition
├── PilotNotification
└── DegradedModeMetrics

Coordinators:
├── ReconfigurationCoordinator
└── DegradedModeCoordinator
```

## Usage Examples

### Basic Byzantine Voting

```cpp
// Configure BFT voter
ByzantineFaultTolerantVoter<float>::Configuration config;
config.total_channels = 4;
config.algorithm = ByzantineAlgorithm::CASTRO_LISKOV;
config.consensus_timeout = 50ms;

ByzantineFaultTolerantVoter<float> voter(config);

// Create channel values
std::vector<ChannelValue<float>> values;
auto now = std::chrono::steady_clock::now();
values.push_back({0, 100.0f, now, true, {}});
values.push_back({1, 100.0f, now, true, {}});
values.push_back({2, 100.0f, now, true, {}});
values.push_back({3, 999.9f, now, true, {}});  // Byzantine

// Reach consensus
auto result = voter.reach_consensus(values);
if (result.has_value()) {
    std::cout << "Agreed value: " << result->agreed_value << std::endl;
    std::cout << "Byzantine channels: " << result->byzantine_channels.size() << std::endl;
}
```

### Adaptive Reconfiguration

```cpp
AdaptiveReconfigurationManager::Configuration config;
config.enable_automatic_recovery = true;

AdaptiveReconfigurationManager mgr(config);

// Notify of failures
mgr.notify_channel_failure(0);
mgr.notify_byzantine_detection({2});

// Update resource usage
mgr.update_resource_usage(SystemResource::CPU, 0.85f);

// System automatically reconfigures based on conditions
```

### Degraded Mode Management

```cpp
AutopilotDegradedModeManager mgr(config);

// Transition to degraded mode
mgr.transition_to_degraded_mode(
    DegradedMode::REDUCED_PERFORMANCE, 
    "High system load");

// Check function status
bool nav_enabled = mgr.is_function_enabled("navigation");
float scaling = mgr.get_performance_scaling_factor("pitch_control");

// Handle pilot notifications
auto notification = mgr.get_pending_notification();
if (notification.has_value()) {
    // Display to pilot
    mgr.acknowledge_notification();
}
```

### ARINC 653 Health Monitoring

```cpp
using namespace autopilot::arinc653;

// Create integrated partition manager with health monitoring
IntegratedPartitionManager manager;

// Configure schedule
PartitionSchedule schedule;
schedule.major_frame_duration = std::chrono::milliseconds(100);
schedule.schedule_windows = {
    {0, std::chrono::milliseconds(0), std::chrono::milliseconds(25), true},
    {1, std::chrono::milliseconds(25), std::chrono::milliseconds(25), true}
};

// Configure health monitoring
IntegratedHealthMonitorConfig health_config;
health_config.monitoring_period = std::chrono::milliseconds(10);
health_config.watchdog_timeout = std::chrono::milliseconds(100);
health_config.max_consecutive_deadline_misses = 3;
health_config.enable_automatic_recovery = true;
health_config.enable_watchdog = true;

manager.initialize_with_health_monitoring(schedule, health_config);

// Create partitions
PartitionAttributes attrs;
attrs.name = "FLIGHT_CONTROL";
attrs.period = std::chrono::milliseconds(100);
attrs.duration = std::chrono::milliseconds(20);

MemoryRequirements mem_req;
mem_req.code_size = 256 * 1024;
mem_req.data_size = 128 * 1024;

PartitionId partition_id;
manager.create_partition(attrs, mem_req, partition_id);

// Register health callback for runtime invocation
manager.register_partition_health_callback(partition_id,
    [](PartitionId pid, uint32_t error_code, const std::string& msg) {
        // This callback is invoked by the health monitoring thread
        std::cout << "Health error for partition " << pid 
                  << ": " << msg << std::endl;
    });

// Register recovery callback
manager.register_recovery_callback(partition_id,
    [](PartitionId pid, uint32_t action) -> bool {
        std::cout << "Recovery action " << action 
                  << " for partition " << pid << std::endl;
        return false;  // Return false to allow automatic recovery
    });

// Register watchdog
manager.register_watchdog(partition_id, std::chrono::milliseconds(50));

// Start health monitoring thread
manager.start_health_monitoring();

// During runtime, partitions should report heartbeats
manager.kick_watchdog(partition_id);
manager.report_partition_heartbeat(partition_id);

// Update execution metrics from scheduler
manager.update_partition_execution_metrics(partition_id,
    std::chrono::milliseconds(5),  // execution time
    true,                           // deadline met
    false);                         // budget not exceeded

// Query partition health
auto health = manager.get_partition_health(partition_id);
if (!health.is_healthy) {
    std::cout << "Partition unhealthy: "
              << health.consecutive_deadline_misses << " deadline misses"
              << std::endl;
}

// Manual partition restart with full cleanup
manager.warm_restart_partition(partition_id);

// Stop health monitoring
manager.stop_health_monitoring();
```

## Integration

The module integrates with existing autopilot components:

1. **Flight Control Computers** - Provides Byzantine consensus for control commands
2. **Sensor Fusion** - Handles sensor failures and fallbacks
3. **Flight Envelope Protection** - Maintains safety in degraded modes
4. **Mode Manager** - Coordinates mode transitions with system state

## Safety Considerations

1. **DO-178C Compliance**
   - DAL A/B certification considerations
   - Formal verification of Byzantine algorithms
   - Comprehensive test coverage

2. **Real-Time Constraints**
   - Guaranteed consensus within 100ms
   - Bounded reconfiguration time (<500ms)
   - Predictable degraded mode transitions

3. **Flight Phase Awareness**
   - Critical phases (takeoff, approach, landing) maintain higher redundancy
   - Automatic recovery deferred during critical operations
   - Pilot notification requirements

## Performance

- Byzantine consensus: < 1ms average, < 10ms worst case
- Reconfiguration: < 500ms typical
- Mode transitions: < 2s including pilot notification
- Memory overhead: < 10MB for full configuration

## Testing

Comprehensive test suite includes:
- Unit tests for each component
- Integration tests for coordinated operations
- Stress tests with concurrent operations
- Performance benchmarks
- Flight scenario simulations

Run tests:
```bash
cd build
ctest -L advanced_fault_handling
```

## Future Enhancements

1. **Fault Prediction** (Todo #5)
   - Machine learning-based fault prediction
   - Proactive reconfiguration before failures

2. **Self-Healing** (Todo #6)
   - Automatic recovery procedures
   - Component restart and validation
   - Configuration optimization

3. **Advanced Algorithms**
   - Blockchain-inspired consensus
   - Quantum-resistant cryptography
   - AI-driven degradation strategies