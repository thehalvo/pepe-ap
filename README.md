# Autopilot System

## Overview

This project implements a DO-178C compliant autopilot system for aircraft. The implementation follows the guidelines and requirements specified in the standards to ensure safety and reliability.

## Components

The system is divided into several major components:

1. **Flight Control Computers (FCCs)**: Executes real-time control algorithms that continuously adjust aircraft control surfaces based on pilot selections, active autopilot modes, and sensor inputs.

2. **Autopilot Flight Director & Mode Manager**: Interprets pilot selections and flight plan data, then issues discrete mode commands.

3. **Sensor Interfaces & Data Fusion**: Accepts real-time data from various sensors and fuses them to provide accurate aircraft state information.

4. **Flight Envelope Protection (FEP)**: Monitors speed, angle-of-attack, bank, and pitch angles, intervening if the aircraft approaches or exceeds safe operating limits.

5. **Stall Protection**: Monitors AoA, airspeed trends, and pitch rates to identify approach-to-stall or stall events, providing alerts and initiating corrective actions.

## Development Assurance Levels (DAL)

Components are assigned different Development Assurance Levels (DAL) according to DO-178C:

- Flight Control Computers: DAL A
- Autopilot Flight Director & Mode Manager: DAL B
- Sensor Interfaces & Data Fusion: DAL B
- Flight Envelope Protection: DAL A
- Stall Protection: DAL A

## Building the Project

### Prerequisites

- CMake 3.14 or higher
- C++17 compliant compiler

### Build Instructions

```bash
# Create a build directory
mkdir build && cd build

# Configure the build
cmake ..

# Build the project
cmake --build .
```

## Running the Application

After building, you can run the main application:

```bash
./bin/autopilot_app
```

This will execute a simple demonstration of the autopilot system with simulated sensors and flight conditions.

## Testing

The project includes a comprehensive test suite to verify the functionality of all components. These tests are designed to meet the verification objectives of DO-178C.

To run the tests:

```bash
cd build
ctest
```

## Documentation

Detailed documentation for each component is provided in the `docs` directory, including:

- Requirements specifications
- Design documents
- Safety and certification documentation
- Test plans and results

## License

This project is proprietary and confidential. All rights reserved.