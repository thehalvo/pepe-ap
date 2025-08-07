# Advanced Fault Handling Module

This module provides advanced fault handling capabilities for the autopilot system, including Byzantine fault tolerance, adaptive reconfiguration, and degraded mode operations.

## Overview

The Advanced Fault Handling module consists of three main components:

1. **Byzantine Fault Tolerant (BFT) Voter** - Provides consensus among redundant channels even in the presence of Byzantine faults
2. **Adaptive Reconfiguration Manager** - Dynamically adjusts system configuration based on failures and resource constraints
3. **Degraded Mode Operation Manager** - Manages graceful degradation of functionality when resources are limited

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