# Autopilot System Documentation {#mainpage}

## Overview

This is the documentation for the DO-178C/ED-12C certifiable Autopilot System. This system is designed to meet the requirements for Design Assurance Level (DAL) A and B components as specified in the certification requirements.

## System Architecture

The Autopilot System is composed of the following main components:

1. **Flight Control Computers (FCCs)** - DAL A
   - Responsible for executing real-time control algorithms
   - Process sensor inputs and generate actuator commands
   - Implements pitch, roll, and yaw control laws

2. **Autopilot Flight Director & Mode Manager** - DAL B
   - Interprets pilot selections and flight plan data
   - Manages mode transitions
   - Handles pilot control inputs and overrides

3. **Sensor Interfaces & Data Fusion** - DAL A/B
   - Accepts data from pitot-static systems, INS/GPS, and AoA sensors
   - Implements fusion and validation logic
   - Performs error detection and handling

4. **Flight Envelope Protection (FEP)** - DAL A
   - Monitors aircraft state relative to safe operating limits
   - Can override or limit autopilot control inputs
   - Provides visual and aural warnings

5. **Stall Protection** - DAL A
   - Monitors AoA, airspeed trends, and pitch rates
   - Provides alerts (stick shaker) and initiates corrective actions
   - Coordinates with autopilot and FEP

## Certification Requirements

This system is designed to meet the requirements specified in:

- DO-178C/ED-12C for software development
- ARP4754A for system development
- DO-254/ED-80 for hardware development (where applicable)

Each component is assigned a Design Assurance Level based on the severity of failure conditions:

- DAL A: Catastrophic failure conditions
- DAL B: Hazardous failure conditions
- DAL C: Major failure conditions
- DAL D: Minor failure conditions
- DAL E: No effect on aircraft operational capability or pilot workload

## Performance Requirements

The system is designed to meet the following key performance requirements:

- **Execution Time & Latency**:
  - FCC iteration cycle: < 20 ms
  - Total loop delay: < 40 ms

- **Tracking Accuracy**:
  - Altitude hold: ±50 ft
  - Heading hold: ±2°

- **Protection Response**:
  - Flight envelope exceedance detection to autopilot override: < 200 ms
  - Stall protection activation: < 1 second of sustained critical AoA

## Documentation Structure

This documentation is organized to support certification efforts:

- **Requirements Traceability**: All code is linked to functional, safety, and performance requirements
- **Design Documentation**: Detailed design for each component
- **Test Documentation**: Test plans, procedures, and results
- **Safety Analysis**: System safety assessment artifacts
- **Certification Evidence**: Documentation required for certification

## Additional Resources

- [Requirements Specification](requirements.html)
- [Test Plan](tests.html)
- [Safety Analysis](safety.html)
- [Certification Evidence](certification.html)