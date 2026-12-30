![Pepe AP mascot in an exploded view of a spacesuit with eight labeled parts](docs/images/masthead.png)

# Pepe Autopilot

Pepe Autopilot is an open source aircraft autopilot written in C++17. It combines measurements from two avionics buses with guidance from the pilot and flight management system. Two flight control computer (FCC) channels compute commands for the elevator, ailerons and rudder.

In simulation, `autopilot_app` generates an eastbound cruise near 10,000 feet and prints aircraft state, warnings and control commands. The trajectory is scripted. Surface commands do not change the next simulated sensor sample.

[Setup](#setup) · [Simulation](#simulation) · [Architecture](#architecture) · [Code map](#code-map) · [Testing](#testing) · [Troubleshooting](#troubleshooting) · [Documentation](#documentation) · [Contributing](#contributing) · [License](#license)

> **Use the simulator for development.** This repository does not establish airworthiness or DO 178C compliance. The application links a [predictive stall detector stub](src/stubs/additional_stubs.cpp) that always reports no predicted stall. The [conventional stall detector](src/stall_protection/stall_detection/stall_detector.cpp) remains active.

```mermaid
flowchart TD
    B["Two ARINC 429 sensor buses"] --> F["Sensor validation and fusion"]
    F --> S["Aircraft state accepted by the FCC"]
    M["Mode control panel and flight plan"] --> D["Flight director"]
    S --> D
    S --> C["Two flight control channels"]
    D -->|Mode and targets| C
    C --> V["Command vote"]
    V --> P["Pilot input and protection limits"]
    P --> A["Surface mixer and actuators"]
    A -->|Delivery status| W["Control warning"]
    S --> W
```

## Setup

Use GCC or Clang with C++17 support, Git, Python 3, CMake and Ninja. The project declares CMake 3.14 as its minimum. The commands below use CMake 3.20 or newer for `ctest --test-dir`.

### macOS

Install the Xcode Command Line Tools with `xcode-select --install` if needed. Run these Homebrew commands in the same shell you will use for CMake.

```sh
brew install cmake ninja pkgconf python eigen openssl@3 jsoncpp libzip
export OPENSSL_ROOT_DIR="$(brew --prefix openssl@3)"
```

The macOS SDK provides the headers for libcurl, libxml2, SQLite and UUID.

### Ubuntu and Debian

```sh
sudo apt-get update
sudo apt-get install build-essential git cmake ninja-build pkg-config python3 \
  libeigen3-dev libssl-dev libxml2-dev libcurl4-openssl-dev \
  libjsoncpp-dev libzip-dev libsqlite3-dev uuid-dev
```

### Build the application

Skip the clone step if you already have a checkout. Run the remaining commands from the repository root.

```sh
git clone https://github.com/thehalvo/pepe-ap.git
cd pepe-ap
```

```sh
cmake -S . -B build/local -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_DISABLE_FIND_PACKAGE_GTest=ON \
  -DENABLE_COVERAGE=OFF \
  -DBUILD_DOCUMENTATION=OFF
cmake --build build/local --target autopilot_app --parallel 4
```

CMake [configures tests](test/CMakeLists.txt) even when you build only the app. With `CMAKE_DISABLE_FIND_PACKAGE_GTest=ON`, CMake downloads GoogleTest and GoogleMock 1.12.1 from GitHub. For an offline build, add `-DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/absolute/path/to/googletest` pointing to a local checkout of that release.

This builds `build/local/bin/autopilot_app` and writes compiler settings for editors to `build/local/compile_commands.json`. The [project defaults](CMakeLists.txt) are Debug with coverage enabled. The command uses Release without coverage to reduce instrumentation overhead in timing measurements.

## Simulation

**Set `AP_HARDWARE_MODE=simulation` explicitly.** An unset or empty value selects `production`. The following command clears device overrides in a subshell, selects simulated audio and keeps runtime files inside the build directory.

```sh
(
  cd build/local || exit 1
  unset AP_SENSOR_ARINC429_PRIMARY AP_SENSOR_ARINC429_SECONDARY
  unset AP_SENSOR_ARINC429_PRIMARY_TIMESTAMP AP_SENSOR_ARINC429_SECONDARY_TIMESTAMP
  unset AP_SENSOR_AOA_PRIMARY_ID AP_SENSOR_AOA_SECONDARY_ID
  unset AP_DISPLAY_ARINC429 AP_FMS_ARINC429 AP_AFDX_DEVICE
  AP_HARDWARE_MODE=simulation AP_AUDIO_BACKEND=simulator \
    SDL_AUDIODRIVER=dummy SDL_VIDEODRIVER=dummy \
    ./bin/autopilot_app narrow_body
)
```

Look for `Hardware mode: simulation` followed by `Pepe Autopilot is now running...`. The first status block includes the aircraft configuration. Subsequent blocks appear about every five seconds.

Press **Ctrl+C** to stop. The `Simulation recorded` line reports cycle counts, state publications, director validations, sensor to actuator delays and lost observations. Open `flight_data.csv`, `system_state.csv` and `envelope_limits.csv` in `build/local/viz_output_final/` to inspect the run.

The first argument selects an [aircraft profile](src/configuration/aircraft_configuration.cpp). Choose `narrow_body`, `wide_body`, `regional`, `business`, `commuter` or a path ending in `.json`. An omitted or unrecognized profile name selects `narrow_body`. A missing or invalid JSON file stops startup.

The named profiles share the supplied actuator limits. A JSON profile can include a `control_surfaces` object alongside the required control gains. It specifies the elevator, aileron and rudder travel limits, coefficients, rates and load limits, plus aileron coupling. The [configuration tests](test/unit_tests/flight_control_computers/aircraft_specific_gain_configuration_test.cpp) include a complete example.

### Hardware selection

[Runtime configuration](src/application_runtime_configuration.cpp) validates the bus names and device settings before [startup](src/main.cpp) connects the components.

### Integrated modular avionics

Set `AP_ARINC653_MODE=enabled` to activate the flight director ARINC 653 partition path. The setting applies to both the integrated application and the separate director process. Accepted values are `enabled`, `true`, `1`, `disabled`, `false` and `0`. An unset value keeps standalone startup.

```mermaid
flowchart TD
    A["Load aircraft profile and environment"] --> B{"Hardware mode"}
    B -->|simulation| C["Simulated buses, platform and FCC channels"]
    B -->|production| D["Validate devices and look up hardware providers"]
    D -->|Missing configuration or provider| E["Stop with a startup error"]
    D -->|Available| F["Initialize components and start reception"]
    C --> F
    F --> G{"Both inputs ready and first fused state accepted?"}
    G -->|No| E
    G -->|Yes| H["Start scheduled tasks and the application loop"]
```

Production requires separate ARINC 429 devices for the two sensor buses, the FMS and the display, two angle of attack sensor identifiers and an AFDX network device.

Set `AP_SENSOR_ARINC429_PRIMARY_TIMESTAMP` and `AP_SENSOR_ARINC429_SECONDARY_TIMESTAMP` independently. Use `STEADY_US32` only when the HI3598 or BU65170 board exposes the acquisition time of the word at the head of the receive FIFO in the low 32 bits of the application steady clock in microseconds. The board must keep that clock synchronized and the timestamp paired with the word until the data read removes it. Verify both properties on the installed board.

The default `FIFO_BOUND` uses the last confirmed empty time of each receive FIFO as the earliest possible acquisition time for queued words. This gives an upper bound on age that includes buffering and may overstate latency. The HI3593 uses this mode.

The default [FCC board package](src/flight_control_computers/production_fcc_board_package.cpp) runs on a Linux supervisor at 50 Hz. The system image must provide `/usr/lib/pepe/libfcc_hal.so.1` with the `pepe_fcc_discover_v1` entry point in [fcc_board_inventory.h](include/fcc_board_inventory.h). Build the driver with the same headers and C++ ABI as the application. Discovery checks the inventory size and supplies the application platform, two physical boards in sensor bus order, their installed wiring and disabled actuator drivers. Each board needs its own processor, power, memory protection unit, sensor source and Ethernet interface. Use the local IPv4 address and port for each interface. The package opens and verifies both datagram sockets or duplicates verified sockets supplied by the driver.

The [processor port](include/fcc_board_processor.h) transfers request values to the corresponding target and translates deadlines between clocks. Run [FCCBoardControl](include/fcc_board_control.h) on that processor with its local sensor source. After initialization, map the storage returned by `controlLawStorageRange()` into the target MPU before acknowledging startup. The local reader must return the requested acquisition time and its own sequence number. Report measured busy and total ticks, hardware health and protection state with the original observation time. The package rejects missing or inconsistent resources before publishing the channels. The driver, board firmware image and aircraft inventory are installation specific and are not bundled. To select a different board package, set `AP_FCC_BOARD_PACKAGE_SOURCE` to the source file defining `ap::createLinkedProductionFCCBoardPackage()`.

Set `AP_FMS_ARINC429` to the dedicated FMS transceiver. Its sender must use the [project flight plan and guidance format](include/fcc_fms_arinc429_protocol.h). Send a complete plan with a new revision before sending guidance for that revision and its active waypoint. A partial revision leaves the current plan in place. The external FMS advances to the next waypoint by sending guidance for that leg. Skipping or revisiting a waypoint requires a new plan revision. Guidance expires after 100 ms, and a new plan requires fresh guidance. The simulator uses the local FMS by default.

Set the lateral and vertical validity bits independently. To withdraw all guidance, send the next guidance sequence for the current revision and leg with both bits clear. This keeps the route in place and prevents an older update from restoring guidance.

## Architecture

Start in [`src/main.cpp`](src/main.cpp). It connects the components, publishes the first aircraft state and registers work with the real time operating system (RTOS) scheduler. The main loop handles pilot input, alerts, displays and reporting. The FCC runs its own control loop.

### From bus samples to aircraft state

The [ARINC 429 adapter](src/arinc429_sensor_input_adapter.cpp) assembles a `SensorData` sample for each source. [`DataFusionManager::updateWithIndependentSources`](src/sensor_interfaces_data_fusion/data_fusion_filters/data_fusion_manager.cpp) checks each source, runs its Kalman filter and combines the usable estimates by weight. After startup, a single accepted source can produce a degraded publication. If neither source contributes, fusion publishes nothing new.

```mermaid
flowchart TD
    A["Primary sample"] --> KA["Filter A"]
    B["Secondary sample"] --> KB["Filter B"]
    KA --> P["Weighted estimate and source metadata"]
    KB --> P
    P --> Q["FCC checks the publication against its source samples"]
    A --> Q
    B --> Q
    Q -->|Accepted| S["Shared aircraft state"]
    Q -->|Rejected| X["Control state unavailable"]
    S --> D["Scheduled director"]
    S --> L["Channel A control laws"]
    S --> R["Channel B control laws"]
```

The adapter counts a measurement only after the FCC accepts a complete, fresh input. A repeated measurement timestamp does not add another delivery. The reported rate counts deliveries over the preceding second, stays at zero during the first second and returns to zero if deliveries go stale. Startup checks both sources before the first publication.

The channels check their own measurements, then compute commands from the same accepted estimate. If both channels agree on an unexpected command, inspect the shared estimate and guidance as well as the individual control laws.

Compare these timestamps when debugging [`AircraftStatePublication`](include/ap_types.h).

| Field | Meaning |
| --- | --- |
| `state.timestamp` | Acquisition time of the newest contributing sample |
| `state.oldest_contributing_sample` | Acquisition time that limits how long control can use the estimate |
| `published_at` | Time the publisher stored the result |

For example, if the two contributing samples are 8 ms and 43 ms old, the [freshness check](include/aircraft_state_publisher.h) will fail in 7 ms. Publishing a new estimate does not reset the 50 ms age limit on its inputs.

For each accepted control vote, the FCC measures the time from the oldest contributing acquisition to the last actuator acceptance. Reusing a publication adds another latency measurement without counting a new sensor input. A delay above 40 ms violates the loop delay requirement even if the state still passes the 50 ms freshness check.

### Following a heading selection

The mode control panel supplies pilot selections to the autopilot flight director and mode manager (AFDM). The flight management system (FMS) supplies route guidance for navigation modes. The director sends mode and target information through [`AFDMFCCCommandInterface`](src/afdm_fcc_command_interface.cpp). The FCC computes the surface commands.

For example, suppose the pilot selects 001° while flying 359° in `HEADING_HOLD`. The roll law wraps the heading error to +2°, filters it and calculates a target bank angle. It then compares that target with the measured bank to compute an aileron command.

```mermaid
sequenceDiagram
    participant Panel as Mode panel
    participant Director as Director
    participant Link as Command sockets
    participant FCC as FCC
    participant Laws as Channel control laws
    Panel->>Director: Set the selected heading
    Director->>FCC: Request the accepted aircraft state
    FCC-->>Director: Return the current snapshot
    Director->>Director: Validate state and recheck the active mode
    Director->>Link: Publish mode and target heading
    FCC->>Link: Read the latest selection
    Link-->>FCC: Return selection and authority
    FCC->>Laws: Supply state, mode and heading target
    Laws-->>FCC: Return commands for voting
```

Follow the selection through [`ModeControlPanel::setSelectedHeading`](src/pilot_interfaces/mode_control_panel.cpp), [`runScheduledFlightDirector`](src/autopilot_flight_director_mode_manager/autopilot_flight_director.cpp), [`processAFDMCommandInterface`](src/flight_control_computers/flight_control_computer.cpp) and [`RollControlLaw::execute`](src/flight_control_computers/pitch_roll_yaw_control_laws/roll_control_law.cpp).

By default the application runs both tasks in one process with separate endpoints of a private Unix datagram socket pair. An external supervisor can also start the director and FCC command receiver in separate processes on the same host. Both processes must use the same aircraft profile and monotonic clock.

```
autopilot_app director_process <command_fd> <input_fd> [aircraft]
autopilot_app fcc_command_process <command_fd> <status_fd> [aircraft]
```

Use `createConnectedEndpoints` for the command pair and a separate private Unix datagram socket pair for each of the input and status connections. Pass the publisher descriptor to the director and the receiver descriptor to the FCC using `duplicateTransportDescriptor`. Each process should inherit only its two descriptors. The supervisor releases its command endpoints with `closeTransportDescriptor` after launch.

Send fresh fused measurements and any new pilot or panel observations through [`sendDirectorInput`](include/director_process.h). Use increasing sequence numbers and preserve both acquisition timestamps. The director releases authority when the oldest contributing measurement reaches 50 ms. Read [`FCCCommandProcessStatusProtocol`](include/fcc_command_process.h) events from the status connection to observe accepted commands, loss of authority and shutdown. The separate FCC role processes mode commands only. The integrated application owns the actuator loop.

When running the director separately, have the external supervisor forward FMS words through [`sendDirectorFMSWords`](include/director_process.h) on the same input socket. Send up to 64 words per datagram in bus order and preserve each word's monotonic acquisition time. Use a separate sequence starting at one and increment it for every FMS datagram. A gap discards partial transfers and invalidates guidance. FMS traffic never renews aircraft measurements or pilot inputs.

The director publishes a cue from its captured measurement when that measurement remains fresh and validated through publication. A newer validated measurement does not cancel that calculation. The FCC checks the frame, sequence, command age and director authority before applying a selection. It clears socket guidance when the director releases authority or the stream is silent for 500 ms with the default configuration.

### Pilot input

The [pilot input adapter](src/pilot_interfaces/pilot_control_input_adapter.cpp) records the value and reception time of each accepted elevator, aileron, rudder and throttle message. The application sends updates to the director for override detection and to the FCC for blending.

```mermaid
flowchart LR
    A["Pilot axis messages"] --> B["Value and reception time per axis"]
    B --> D["Director override logic"]
    B --> F["FCC input blend"]
    D -->|Override state| F
    V["Channel vote"] --> F
    F --> P["Protection checks"]
```

Each axis expires independently. A new message with the same value refreshes that axis. Reading a cached value or receiving a message for another axis leaves its age unchanged.

With the autopilot disengaged or the pilot taking over, the FCC uses the configured safe state target for each missing or expired manual axis. Current axes continue to follow the pilot through the applicable handover and control limits. If all manual inputs expire, both contribution weights are zero. The envelope and stall protections still apply.

The amber MANUAL INPUT DEGRADED caution appears when manual control is required and any axis is unavailable. It clears when all axes are current or automatic control resumes. The FCC reports availability separately for elevator, aileron, rudder and throttle.

At 50 Hz, normal pilot observations expire at 500 ms. A permitted safe state override uses a 40 ms limit. A fresh neutral observation can provide evidence of pilot release. Silence cannot release an override or reengage the autopilot.

### From vote to delivery

The [FCC hardware provider](include/multi_fcc_hardware_architecture.h) supplies a distinct IPv4 address and port pair for each `UDP_DATAGRAM` endpoint, or connected datagram descriptors for `CONNECTED_DATAGRAM`. Production startup checks a round trip on each link. The physical channels share a 2 ms deadline for exchanging the current vote. Simulation creates a private socket pair per channel pair and checks it immediately. The voter checks the source, sequence and contents of received commands for the current cycle. A missing direction or loss of synchronization prevents a dual vote.

The FCC updates flight envelope protection (FEP) and the stall protection system (SPS) before voting. It blends eligible pilot inputs with the vote, then the [protection arbiter](src/flight_control_computers/protection_command_arbiter.cpp) resolves the command. The [mixer](src/flight_control_computers/control_surface_mixer.cpp) converts it to deflections for the [actuator manager](src/flight_control_computers/control_surface_actuator_manager.cpp).

The mixer limits the first movement from each surface's configured neutral position after initialization or reset. Later commands start from the previous deflection. For example, a rate of 15 degrees per second permits a change of 0.3 degrees in a 20 ms cycle. The actuator manager keeps the aircraft rate limit when it rounds positions to tenths of a degree.

```mermaid
flowchart TD
    A["Channel A"] --> V{"Usable vote and current inputs?"}
    B["Channel B"] --> V
    V -->|Yes| I["Blend pilot input"]
    I --> P{"Protection checks pass?"}
    P -->|Yes| M["Mix surface deflections"]
    V -->|No| F["Request configured fallback"]
    P -->|No| F
    F --> M
    M --> R{"All required surfaces accepted in time?"}
    R -->|Yes| D["Record delivery and its source"]
    R -->|No| X["No acknowledgement for this attempt"]
```

One healthy channel can still contribute a valid vote. The parent FCC sends the final deflections to both physical actuator managers. For a delivery issue, inspect [`FCCActuatorDelivery`](include/flight_control_computer.h). Its `channel_mask` identifies the voting channels. The independent `actuator_path_mask` and `actuator_fault_mask` identify which managers accepted or missed the complete frame. Bit zero represents the primary manager and bit one represents the secondary manager. The `source` distinguishes `CHANNEL_VOTE` from `SAFE_STATE`, and `accepted_at` records the last acceptance. [`FCCControlWarning`](include/fcc_control_warning.h) uses the receipt, state availability and safe state status to raise or clear `FCC FAIL`.

The cockpit reports a channel only when it contributed to the current vote and remains eligible. If neither channel is available, the FCC clears the engagement indicators and reports a fault. A failed actuator path sets the degraded indicator and clears actuator health even when both voting channels remain available. A status snapshot older than 100 ms is unavailable. The display transmitter and application each use an 80 ms interval by default to leave time for scheduling jitter.

### Timing

These are nominal periods from the [scheduler](src/rtos/autopilot_rtos_scheduler.cpp) and [application configuration](include/application_runtime_configuration.h). Actual timing depends on the host.

| Work | Period | Rate |
| --- | ---: | ---: |
| Simulated sensor transmission, fusion and FCC control | 20 ms | 50 Hz |
| Main loop for pilot input and warnings | 20 ms | 50 Hz |
| Director processing of pilot input | 50 ms | 20 Hz |
| Mode management, flight director and mode transitions | 100 ms | 10 Hz |
| Display updates | 80 ms | 12.5 Hz |

Fusion and control share a frame clock. With the sensor acquisition time available, the scheduler reserves 8 ms for the 22 words on each parallel bus. The FCC runs 10 ms after fusion starts to allow for fusion and protection updates. Several control cycles can use one guidance selection. Each cycle still needs fresh aircraft data.

## Code map

The [root build](CMakeLists.txt) adds `src`, `test` and `tools`. [`src/CMakeLists.txt`](src/CMakeLists.txt) builds `autopilot_app` from `src/main.cpp` and links `pilot_interfaces` and `autopilot_system`. Check the component's CMake file to see which implementation it compiles. The [examples](examples/) and [formal models](specifications/README.txt) live outside the default build.

| If you are working on | Start here |
| --- | --- |
| Shared types, units and profile settings | [Aircraft state and commands](include/ap_types.h), [aircraft configuration](include/aircraft_configuration.h) |
| A missing or rejected sensor reading | [Sensor registration](src/application_sensor_registration.cpp), [bus adapter](src/arinc429_sensor_input_adapter.cpp), [state publisher](src/sensor_interfaces_data_fusion/aircraft_state_publisher.cpp) |
| A surprising state estimate | [Kalman filter](src/sensor_interfaces_data_fusion/data_fusion_filters/kalman_filter.cpp), [coordinate transforms](include/sensor_coordinate_transform.h), [filter design](docs/Error_State_Kalman_Filter_Algorithm.md) |
| Mode changes and navigation | [Engagement conditions](src/autopilot_flight_director_mode_manager/mode_engagement_interlock.cpp), [flight phases](docs/Flight_Phase_State_Diagrams.md), [FMS guidance](src/flight_control_computers/fcc_fms_navigation_interface.cpp) |
| Control outputs and channel loss | [Channel execution](src/flight_control_computers/multi_fcc_hardware_architecture.cpp), [control laws](src/flight_control_computers/pitch_roll_yaw_control_laws/control_law_manager.cpp), [safe state](src/flight_control_computers/fcc_safe_state.cpp) |
| Envelope limits and stall response | [Envelope protection](src/flight_envelope_protection/), [stall protection](src/stall_protection/standard_sps.cpp), [override authority](docs/FEP_Override_Authority_Matrix.md) |
| Cockpit controls and displays | [Pilot axes](src/pilot_interfaces/pilot_control_input_adapter.cpp), [display coordinator](src/pilot_interfaces/cockpit_display_coordinator.cpp), [warnings](src/warning_system.cpp) |
| Platform integration and scheduling | [Hardware abstraction](src/hal/), [RTOS integration](src/rtos/rtos_integration_manager.cpp), [scheduler](src/rtos/autopilot_rtos_scheduler.cpp) |
| Assurance and traceability | [Design documents](docs/), [requirements matrix](src/requirements_traceability_matrix.cpp), [reporting tools](tools/) |

## Testing

### Run the application check

After building `autopilot_app`, run the following from the repository root.

```sh
ctest --test-dir build/local -R '^ApplicationFusedStateTest$' --output-on-failure
```

The [Python harness](test/integration_tests/application_fused_state_test.py) starts the simulator in a temporary directory and stops it automatically. It requires at least 450 application cycles, 450 state publications, 450 sensor to actuator samples, 40 successful director validations and 40 director commands received by the FCC. The FCC must accept every publication as a fresh measurement and receive at least 50 in the final second. The harness also checks for at least 10 successful cockpit transmissions per second, faults, rejected inputs, lost observations and delays above 40 ms. It does not check the direction or magnitude of individual surface commands.

### Run focused checks

Build the target for the behavior you are changing, then select its CTest name. For example, the published state tests exercise stale samples, channel failures and missed deadlines.

```sh
cmake --build build/local --target fcc_published_state_test --parallel 4
ctest --test-dir build/local -R '^fcc_published_state_test$' --output-on-failure
```

| Behavior | Build target and source | CTest name |
| --- | --- | --- |
| Startup and hardware selection | [`test_startup_hardware_requirements`](tests/test_startup_hardware_requirements.cpp) | `StartupHardwareRequirementsTests` |
| ARINC 429 input | [`test_arinc429_sensor_input_adapter`](tests/test_arinc429_sensor_input_adapter.cpp) | `ARINC429SensorInputAdapterTests` |
| State acceptance and delivery | [`fcc_published_state_test`](test/unit_tests/flight_control_computers/fcc_published_state_test.cpp) | `fcc_published_state_test` |
| Mode and target transfer | [`afdm_fcc_command_interface_test`](test/unit_tests/flight_control_computers/afdm_fcc_command_interface_test.cpp) | `afdm_fcc_command_interface_test` |
| Conflicting protection commands | [`fcc_protection_actuator_path_test`](test/unit_tests/flight_control_computers/fcc_protection_actuator_path_test.cpp) | `fcc_protection_actuator_path_test` |

### Run the registered suite

Most tests are registered under [`test/`](test/CMakeLists.txt). The root build also selects individual files from [`tests/`](tests/). Build all targets, list the registered tests, then run them.

```sh
cmake --build build/local --parallel 4
ctest --test-dir build/local -N
ctest --test-dir build/local --output-on-failure
```

For coverage, configure a separate build directory with `-DENABLE_COVERAGE=ON` and run its tests. The `coverage_reports` target uses [the coverage collector](tools/coverage_collection.py). Check the underlying results before relying on a generated report. For example, `FaultInjectionEvidence` invokes the [fault injection tool](tools/hardware_fault_injection_executor.py) with `--dry-run` and does not exercise physical hardware.

## Troubleshooting

| Symptom | What to check |
| --- | --- |
| CMake cannot find Eigen or OpenSSL | Check that CMake can find `Eigen3Config.cmake` and the OpenSSL headers. On macOS, run the Homebrew export in the same shell as CMake. |
| CMake cannot find JsonCpp or libzip | Run `pkg-config --modversion jsoncpp libzip`. Both libraries need development headers and package metadata. |
| `Invalid runtime configuration` | Use the full [simulation command](#simulation). Check for inherited sensor, display or AFDX settings. |
| `Aircraft state unavailable` | Check both bus sources, the oldest contributing sample and the first sensor or fusion error in the log. |
| A test executable is missing | Build its CMake target first. The Python check uses `autopilot_app` directly. |

## Documentation

Read the [flight phase specification](docs/Flight_Phase_State_Machine_Specification.md), [filter tuning guide](docs/Kalman_Filter_Tuning_Validation_Specification.md) and [sensor assurance assignments](docs/DAL_Assignment_Documentation_Sensor_Interfaces.md) alongside the implementation.

To generate the API reference, install Doxygen and Graphviz and run `doxygen Doxyfile` from the repository root. The [Doxyfile](Doxyfile) writes the HTML entry point to `docs/html/index.html`.

## Contributing

Open an [issue](https://github.com/thehalvo/pepe-ap/issues) with the aircraft profile, hardware mode, compiler, build settings and steps to reproduce the behavior. For a timing issue, include the shutdown measurements. For a control issue, include the selected mode, expected command and observed delivery source.

Keep a pull request focused on one behavior. Link the relevant requirement when available, add a regression case to the owning test target and describe which checks you ran.

## License

Pepe Autopilot is open source under the [MIT License](LICENSE).
