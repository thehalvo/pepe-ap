# Development Assurance Level (DAL) Assignment Documentation for Sensor Interface Modules

## Document Information
- **Document Number**: AP-SW-DAL-002
- **Revision**: 1.0
- **Date**: 2025-01-11
- **Classification**: DO-178C DAL Assignment and Rationale
- **Reference Standards**:
  - DO-178C Software Considerations in Airborne Systems
  - ARP4754A Guidelines for Development of Civil Aircraft and Systems
  - ARP4761 Guidelines and Methods for Conducting Safety Assessment

## 1. Executive Summary

This document provides explicit DAL assignments for all sensor interface software modules in compliance with DO-178C requirements. Each assignment is justified based on failure condition analysis per ARP4754A and ARP4761.

### 1.1 DAL Assignment Overview
| DAL Level | Failure Condition | Software Anomaly Effect |
|-----------|------------------|-------------------------|
| A | Catastrophic | Failure conditions that prevent continued safe flight and landing |
| B | Hazardous | Failure conditions that reduce aircraft capability or crew ability |
| C | Major | Failure conditions that reduce safety margins or increase crew workload |
| D | Minor | Failure conditions that do not significantly affect safety |
| E | No Effect | Failure conditions with no effect on safety |

## 2. System Architecture Context

### 2.1 Sensor Interface Architecture
```
┌─────────────────────────────────────────────────────────────────┐
│                     Pepe Autopilot (DAL A)                       │
├─────────────────────────────────────────────────────────────────┤
│                  Sensor Interface Layer                          │
├─────────────┬─────────────┬─────────────┬─────────────┬────────┤
│   Critical  │  Essential  │   Standard  │ Supplemental│Monitor │
│  Sensors    │  Sensors    │   Sensors   │   Sensors   │Sensors │
│  (DAL A)    │  (DAL B)    │   (DAL C)   │   (DAL D)   │(DAL E) │
└─────────────┴─────────────┴─────────────┴─────────────┴────────┘
```

## 3. DAL Assignments by Sensor Category

### 3.1 Critical Sensors (DAL A)
**Rationale**: Loss of these sensors could lead to catastrophic failure conditions

#### 3.1.1 Air Data Sensors (Pitot-Static)
- **Module**: `sensor_interfaces_data_fusion/sensor_drivers/pitot_static_driver.cpp`
- **DAL Assignment**: **A**
- **Failure Mode**: Loss of airspeed/altitude data → Loss of control
- **Mitigation**: Triple redundancy, dissimilar implementations
- **Verification**: MC/DC coverage required

#### 3.1.2 Inertial Navigation System (INS)
- **Module**: `sensor_interfaces_data_fusion/sensor_drivers/ins_sensor_driver.cpp`
- **DAL Assignment**: **A**
- **Failure Mode**: Loss of attitude reference → Spatial disorientation
- **Mitigation**: Dual/Triple redundancy with voting
- **Verification**: MC/DC coverage required

#### 3.1.3 Angle of Attack (AoA) Sensors
- **Module**: `sensors/aoa_sensor_redundancy_enforcer.cpp`
- **DAL Assignment**: **A**
- **Failure Mode**: Incorrect AoA → Stall or inappropriate stall protection
- **Mitigation**: Dual/Triple redundancy, range validation
- **Verification**: MC/DC coverage required

#### 3.1.4 Radio Altimeter
- **Module**: `sensor_interface.cpp::readRadioAltimeterSensors()`
- **DAL Assignment**: **A**
- **Failure Mode**: Incorrect altitude during landing → CFIT
- **Mitigation**: Dual redundancy, cross-check with baro altitude
- **Verification**: MC/DC coverage required

#### 3.1.5 Windshear Detection
- **Module**: `sensor_interface.cpp::readWindshearDetectionSensors()`
- **DAL Assignment**: **A**
- **Failure Mode**: Failure to detect windshear → Loss of control
- **Mitigation**: Multiple detection algorithms
- **Verification**: MC/DC coverage required

### 3.2 Essential Sensors (DAL B)
**Rationale**: Loss could lead to hazardous failure conditions

#### 3.2.1 GPS/GNSS Receivers
- **Module**: `sensor_interfaces_data_fusion/sensor_drivers/gps_sensor_driver.cpp`
- **DAL Assignment**: **B**
- **Failure Mode**: Loss of navigation → Reduced navigation capability
- **Mitigation**: Multi-constellation, RAIM, INS backup
- **Verification**: Decision coverage required

#### 3.2.2 Weather Radar
- **Module**: `sensor_interface.cpp::readWeatherRadarSensors()`
- **DAL Assignment**: **B**
- **Failure Mode**: Unable to detect severe weather → Hazardous encounter
- **Mitigation**: Procedural backup (ATC, visual)
- **Verification**: Decision coverage required

#### 3.2.3 Temperature Sensors
- **Module**: `sensor_validation_manager.cpp`
- **DAL Assignment**: **B**
- **Failure Mode**: Incorrect OAT → Performance calculation errors
- **Mitigation**: Multiple sensors, reasonableness checks
- **Verification**: Decision coverage required

### 3.3 Standard Sensors (DAL C)
**Rationale**: Loss results in major failure conditions

#### 3.3.1 Fuel Quantity Sensors
- **Module**: `sensor_interface.cpp` (future implementation)
- **DAL Assignment**: **C**
- **Failure Mode**: Incorrect fuel quantity → Increased workload
- **Mitigation**: Cross-check with fuel flow integration
- **Verification**: Statement coverage required

#### 3.3.2 Engine Parameter Sensors
- **Module**: `sensor_interface.cpp` (future implementation)
- **DAL Assignment**: **C**
- **Failure Mode**: Loss of engine monitoring → Increased workload
- **Mitigation**: FADEC provides backup indications
- **Verification**: Statement coverage required

### 3.4 Supplemental Sensors (DAL D)
**Rationale**: Loss results in minor failure conditions

#### 3.4.1 Cabin Pressure Sensors
- **Module**: `sensor_interface.cpp` (future implementation)
- **DAL Assignment**: **D**
- **Failure Mode**: Loss of cabin altitude display → Minor inconvenience
- **Mitigation**: Backup mechanical gauges
- **Verification**: Basic testing required

### 3.5 Monitor Sensors (DAL E)
**Rationale**: No safety effect

#### 3.5.1 Maintenance Monitoring Sensors
- **Module**: `sensor_interface.cpp` (future implementation)
- **DAL Assignment**: **E**
- **Failure Mode**: Loss of trend monitoring → No immediate effect
- **Mitigation**: Scheduled maintenance
- **Verification**: No DO-178C requirements

## 4. Sensor Data Processing Modules

### 4.1 Data Fusion and Validation (DAL A/B)

#### 4.1.1 Sensor Voting Algorithms
- **Module**: `sensor_voting_algorithms.cpp`
- **DAL Assignment**: **A**
- **Rationale**: Critical for redundancy management
- **Requirements**:
  - 2-out-of-3 voting for DAL A sensors
  - Fault detection and isolation
  - MC/DC coverage

#### 4.1.2 Sensor Data Validation
- **Module**: `sensor_validation_manager.cpp`
- **DAL Assignment**: **B**
- **Rationale**: Prevents use of invalid data
- **Requirements**:
  - Range checking
  - Rate limiting
  - Reasonableness tests
  - Decision coverage

#### 4.1.3 Sensor Pipeline Latency Monitor
- **Module**: `sensor_pipeline_latency.cpp`
- **DAL Assignment**: **A**
- **Rationale**: Ensures timing requirements met
- **Requirements**:
  - < 50ms end-to-end latency
  - Real-time monitoring
  - MC/DC coverage

### 4.2 Built-In Test (BIT) Functions

#### 4.2.1 Power-On Self-Test (POST)
- **Module**: `sensor_power_on_self_test.cpp`
- **DAL Assignment**: **B**
- **Rationale**: Detects failures before flight
- **Requirements**:
  - Complete in < 5 seconds
  - Test all critical paths
  - Decision coverage

#### 4.2.2 Continuous BIT (CBIT)
- **Module**: `sensor_bit_framework.cpp`
- **DAL Assignment**: **A**
- **Rationale**: Real-time fault detection
- **Requirements**:
  - Run every 1 second
  - No impact on normal operation
  - MC/DC coverage

#### 4.2.3 Initiated BIT (IBIT)
- **Module**: `sensor_bit_framework.cpp`
- **DAL Assignment**: **B**
- **Rationale**: Maintenance troubleshooting
- **Requirements**:
  - Comprehensive testing
  - Clear fault isolation
  - Decision coverage

### 4.3 Redundancy Management

#### 4.3.1 Sensor Redundancy Manager
- **Module**: `sensor_redundancy.cpp`
- **DAL Assignment**: **A**
- **Rationale**: Critical for fault tolerance
- **Requirements**:
  - Automatic failover
  - No single point of failure
  - MC/DC coverage

#### 4.3.2 Fallback Manager
- **Module**: `sensor_fallback_manager.cpp`
- **DAL Assignment**: **B**
- **Rationale**: Graceful degradation
- **Requirements**:
  - Defined fallback hierarchy
  - Pilot notification
  - Decision coverage

## 5. Hardware/Software Interface Modules

### 5.1 Hardware Abstraction Layer
- **Module**: `hal/sensor_hardware_interface.cpp`
- **DAL Assignment**: **A**
- **Rationale**: All sensor data passes through HAL
- **Requirements**:
  - Fault containment
  - Timing guarantees
  - MC/DC coverage

### 5.2 Driver Interfaces
- **Module**: Various driver implementations
- **DAL Assignment**: Inherits from sensor type
- **Rationale**: Direct hardware control
- **Requirements**:
  - Hardware fault detection
  - Proper error propagation
  - Coverage per sensor DAL

## 6. Certification Evidence Requirements

### 6.1 DAL A Modules
Required DO-178C objectives:
- Planning Process (A-1)
- Development Process (A-2 through A-7)
- Verification Process (A-3 through A-7)
- Configuration Management (A-8)
- Quality Assurance (A-9)
- Certification Liaison (A-10)
- **MC/DC Structural Coverage**
- Verification of parameter data items
- Source to object code analysis

### 6.2 DAL B Modules
Required DO-178C objectives:
- All DAL A objectives except:
  - MC/DC (Decision Coverage instead)
  - Source to object code analysis (unless compiler not qualified)

### 6.3 DAL C Modules
Required DO-178C objectives:
- Subset of DAL B objectives
- Statement coverage required
- Less rigorous independence requirements

### 6.4 DAL D Modules
Required DO-178C objectives:
- Basic planning and development
- Basic testing (no coverage analysis)

## 7. Partitioning Requirements

### 7.1 Memory Partitioning
- DAL A modules: Protected memory regions
- DAL B modules: Separate heap allocation
- DAL C/D modules: Standard allocation

### 7.2 Temporal Partitioning
- DAL A modules: Guaranteed time slots
- DAL B modules: Priority scheduling
- DAL C/D modules: Best effort

### 7.3 Fault Containment
- DAL A failures cannot affect DAL B/C/D
- DAL B failures cannot affect DAL A
- Lower DAL failures contained

## 8. Change Impact Analysis

When modifying sensor interface modules:

1. **DAL A Changes**:
   - Full regression testing required
   - MC/DC coverage analysis
   - Safety assessment update
   - DER review required

2. **DAL B Changes**:
   - Targeted regression testing
   - Decision coverage analysis
   - Safety impact assessment

3. **DAL C/D Changes**:
   - Basic regression testing
   - Statement coverage (DAL C)

## 9. Deviations and Waivers

Any deviation from these DAL assignments requires:
1. Formal safety assessment
2. Alternative mitigation definition
3. DER approval
4. Program management approval

## 10. Appendix A: Module to DAL Mapping

| Module Path | DAL | Criticality |
|-------------|-----|-------------|
| `sensor_drivers/pitot_static_driver.cpp` | A | Catastrophic |
| `sensor_drivers/ins_sensor_driver.cpp` | A | Catastrophic |
| `sensor_drivers/gps_sensor_driver.cpp` | B | Hazardous |
| `sensor_voting_algorithms.cpp` | A | Catastrophic |
| `sensor_validation_manager.cpp` | B | Hazardous |
| `sensor_bit_framework.cpp` | A | Catastrophic |
| `sensor_power_on_self_test.cpp` | B | Hazardous |
| `sensor_redundancy.cpp` | A | Catastrophic |
| `sensor_fallback_manager.cpp` | B | Hazardous |
| `sensor_pipeline_latency.cpp` | A | Catastrophic |
| `aoa_sensor_redundancy_enforcer.cpp` | A | Catastrophic |

## 11. Approval

| Role | Name | Signature | Date |
|------|------|-----------|------|
| System Safety Engineer | | | |
| Software Lead | | | |
| DER Software | | | |
| Chief Engineer | | | |
| Program Manager | | | |

## 12. Revision History

| Version | Date | Description | Author |
|---------|------|-------------|--------|
| 1.0 | 2025-01-11 | Initial Release | Systems Engineer |