# Autopilot System {#mainpage}

@tableofcontents

## Overview

The Autopilot System is a DO-178C compliant autopilot implementation for aircraft. It provides robust, certified flight control capabilities that meet the highest safety standards for aviation software.

## System Architecture

The system is divided into several major components:

1. **Flight Control Computers (FCCs)**: Executes real-time control algorithms that continuously adjust aircraft control surfaces based on pilot selections, active autopilot modes, and sensor inputs. (DAL A)

2. **Autopilot Flight Director & Mode Manager**: Interprets pilot selections and flight plan data, then issues discrete mode commands. (DAL B)

3. **Sensor Interfaces & Data Fusion**: Accepts real-time data from various sensors and fuses them to provide accurate aircraft state information. (DAL B)

4. **Flight Envelope Protection (FEP)**: Monitors speed, angle-of-attack, bank, and pitch angles, intervening if the aircraft approaches or exceeds safe operating limits. (DAL A)

5. **Stall Protection**: Monitors AoA, airspeed trends, and pitch rates to identify approach-to-stall or stall events, providing alerts and initiating corrective actions. (DAL A)

## Development Assurance Levels (DAL)

Components are assigned different Development Assurance Levels (DAL) according to DO-178C based on the severity of potential failure conditions:

- **DAL A**: Catastrophic - Failure may cause multiple fatalities, usually with loss of the airplane
- **DAL B**: Hazardous - Failure has a large negative impact on safety or performance, or reduces the ability of the crew to operate the aircraft due to physical distress or a higher workload
- **DAL C**: Major - Failure significantly reduces the safety margin or significantly increases crew workload
- **DAL D**: Minor - Failure slightly reduces the safety margin or slightly increases crew workload
- **DAL E**: No Effect - Failure has no impact on safety, aircraft operation, or crew workload

## Class Modules

The system is organized into the following class modules:

### Aircraft Configuration
- @ref ap::AircraftConfigurationManager "AircraftConfigurationManager"
- @ref ap::AircraftConfiguration "AircraftConfiguration"

### Flight Control Computers
- @ref ap::FlightControlComputer "FlightControlComputer"
- @ref ap::ControlLaw "ControlLaw"
- @ref ap::RedundancyManager "RedundancyManager"
- @ref ap::FaultDetector "FaultDetector"

### Autopilot Flight Director
- @ref ap::AutopilotFlightDirector "AutopilotFlightDirector"
- @ref ap::ModeLogic "ModeLogic"
- @ref ap::ModeTransitions "ModeTransitions"
- @ref ap::PilotOverride "PilotOverride"

### Sensor Interfaces & Data Fusion
- @ref ap::SensorInterface "SensorInterface"
- @ref ap::DataFusionManager "DataFusionManager"
- @ref ap::KalmanFilter "KalmanFilter"
- @ref ap::ComplementaryFilter "ComplementaryFilter"

### Flight Envelope Protection
- @ref ap::FlightEnvelopeProtection "FlightEnvelopeProtection"
- @ref ap::LimitDetector "LimitDetector"
- @ref ap::OverrideController "OverrideController"

### Stall Protection
- @ref ap::StallProtectionSystem "StallProtectionSystem"
- @ref ap::StallDetector "StallDetector"
- @ref ap::StickShakerPusher "StickShakerPusher"

### Error Management
- @ref ap::ErrorManager "ErrorManager"
- @ref ap::ErrorInfo "ErrorInfo"

## Certification & Safety

This system is designed to meet DO-178C certification requirements, with components assigned appropriate Development Assurance Levels based on their criticality. The documentation and implementation follow strict guidelines to ensure traceability, verification, and validation.

## Building and Testing

For information on building and testing the system, please refer to the README.md file in the root directory.

## License

This project is proprietary and confidential. All rights reserved.