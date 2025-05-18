# Mock Hardware Interfaces for Testing

This directory contains mock hardware interfaces for testing the Autopilot system without requiring actual hardware. These mocks enable:

1. Unit testing of individual components with simulated hardware
2. Integration testing of multiple components working together
3. Testing various fault scenarios and edge cases
4. Validating timing and performance requirements
5. Simulating real-world flight conditions

## Available Mock Interfaces

The following mock hardware interfaces are available:

### 1. Sensor Mocks

- `MockAirDataSensor`: Simulates air data sensors (airspeed, altitude, AoA)
- `MockInertialSensor`: Simulates inertial sensors (attitude, rates, accelerations)

### 2. Actuator Mocks

- `MockControlSurfaceActuator`: Simulates control surface actuators with configurable dynamics

### 3. Flight Control Computer Mocks

- `MockFlightControlComputer`: Simulates the flight control computer with different operating modes

### 4. Timing Mocks

- `MockTimingSource`: Provides configurable timing source for real-time simulations

## Factory Classes

Two factory classes are provided to help create and configure mock hardware:

1. `MockHardwareFactory`: Creates individual mock hardware components with specific configurations
2. `MockSensorsFactory`: Creates sets of sensors configured for specific test scenarios

## Test Fixtures

Several test fixtures are available to simplify testing with mock hardware:

1. `MockHardwareTestFixture`: Base fixture for all mock hardware tests
2. `FCCMockHardwareTestFixture`: Specialized for FCC testing
3. `AFDMockHardwareTestFixture`: Specialized for Autopilot/Flight Director testing
4. `SensorDataFusionMockHardwareTestFixture`: Specialized for sensor fusion testing
5. `FEPMockHardwareTestFixture`: Specialized for Flight Envelope Protection testing
6. `SPSMockHardwareTestFixture`: Specialized for Stall Protection System testing

## Usage Examples

### Basic Usage of a Mock Sensor

```cpp
// Create a mock air data sensor
auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");

// Initialize the sensor
sensor->initialize();

// Configure the sensor
sensor->setIndividualValue("angle_of_attack", 10.0);
sensor->setIndividualValue("indicated_airspeed", 200.0);

// Read data from the sensor
AirData data = sensor->read();

// Check the data
EXPECT_DOUBLE_EQ(data.angle_of_attack, 10.0);
EXPECT_DOUBLE_EQ(data.indicated_airspeed, 200.0);
```

### Simulating Sensor Failures

```cpp
// Create a mock air data sensor
auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");

// Simulate a sensor failure
sensor->simulateFailure();

// Next read will show the sensor as invalid
sensor->read();
EXPECT_FALSE(sensor->is_valid());
```

### Creating Test Scenarios

```cpp
// Create sensors for an approach-to-stall scenario
auto air_sensors = MockSensorsFactory::createStallTestAirDataSensors(14.0);
auto inertial_sensors = MockSensorsFactory::createNormalInertialSensors();

// Create a mock FCC
auto fcc = MockHardwareFactory::createMockFlightControlComputer("normal");

// Test the stall protection system
auto sps = std::make_shared<StallProtectionSystem>();
sps->initialize();

// Get data from first sensor
auto air_data = air_sensors[0]->read();
auto inertial_data = inertial_sensors[0]->read();

// Process through SPS
auto sps_status = sps->process(air_data);

// Verify stick shaker activation
EXPECT_TRUE(sps_status.stick_shaker_active);
```

### Testing with Dynamic Sensor Values

```cpp
// Create a mock air data sensor
auto sensor = MockHardwareFactory::createMockAirDataSensor("normal");

// Configure dynamic AoA increase
sensor->setDynamicParameter("angle_of_attack", 
    [](double current, double elapsed_sec) {
        return current + elapsed_sec; // Increase by 1 degree per second
    });

// Create a timing source for the test
auto timing = MockHardwareFactory::createMockTimingSource(50.0);

// Run test loop
for (int i = 0; i < 10; i++) {
    // Wait for next tick
    timing->waitForNextTick();
    
    // Update dynamic parameters
    sensor->updateDynamicParameters();
    
    // Read updated data
    AirData data = sensor->read();
    
    // Process data
    // ...
}
```

## Testing Requirements

When using these mock interfaces, you can test against specific certification requirements:

1. **Execution Time & Latency**
   - Measure FCC processing time to verify < 20ms requirement
   - Test end-to-end sensor pipeline latency to verify < 50ms requirement

2. **Tracking Accuracy**
   - Test altitude hold accuracy to verify ±50 ft requirement
   - Test heading hold accuracy to verify ±2° requirement

3. **Fault Detection & Isolation**
   - Inject sensor mismatches to verify < 100ms detection requirement
   - Test failover to alternate channels during failures

4. **Mode Transitions**
   - Verify mode transitions occur within 1 second requirement
   - Verify no uncommanded attitude changes > ±5°

5. **Stall Protection Timing**
   - Verify 3-second warning time between shaker and stall
   - Verify stick pusher activates within 1 second of critical AoA

## Best Practices

1. **Use Factory Methods**: Use the factory classes to create consistently configured mock objects.

2. **Test Fixtures**: Use the provided test fixtures to reduce boilerplate code.

3. **Simulate Real-Time**: Use the `MockTimingSource` to simulate real-time behavior.

4. **Dynamic Parameters**: Use dynamic parameters to test system response to changing conditions.

5. **Fault Injection**: Deliberately inject faults to test failure handling.

6. **Measure Performance**: Use the timing utilities to verify performance requirements.

7. **Combined Testing**: Test multiple components together to verify correct interactions.

## Adding New Mocks

To add a new mock hardware interface:

1. Create a new class in `mock_hardware_interfaces.h` that implements the appropriate interface
2. Add factory methods in `MockHardwareFactory` to create instances of the new mock
3. Create test cases in `mock_hardware_tests.cpp` to verify the new mock's functionality

## Limitations

1. Mocks simulate basic behavior but may not capture all nuances of real hardware
2. Simplified physics models are used for actuator dynamics
3. Timing may not be exact due to operating system scheduling
4. Some advanced failure modes may not be simulated