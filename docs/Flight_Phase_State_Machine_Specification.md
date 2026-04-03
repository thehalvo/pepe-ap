# Flight Phase State Machine Specification

## DO-178C/ARP4754A Compliance Document

**Document ID:** FPSM-SPEC-001
**Version:** 1.0
**Date:** 2026-04-01
**System:** Autopilot Flight Director Mode Manager
**DAL Level:** B (Hazardous failure condition)

---

## 1. Overview

The Flight Phase State Machine manages transitions between discrete operational phases during aircraft operation. This document defines all valid states, transitions, triggering conditions, and mode availability constraints per DO-178C structural coverage requirements.

### 1.1 Applicable Requirements

| Requirement ID | Description |
|---------------|-------------|
| FR-AFDM-04 | Implement explicit transition rules between modes including transitions from Climb to Cruise and from Approach to Go Around |
| FR-AFDM-05 | Ensure no abrupt or contradictory control commands during mode transitions |
| FR-AFDM-08 | Support automatic mode reversions when mode engagement criteria are no longer met |
| DR-AFDM-01 | Implement state machine architecture for mode management with defined states and transitions |
| DR-AFDM-02 | Log all mode transitions with timestamps for post flight analysis |
| PR-AFDM-01 | Engage a new mode within 1 second after pilot selection |

---

## 2. Flight Phase State Definitions

### 2.1 Enumeration

```cpp
enum class FlightPhase {
    TAXI,           // Ground operations before takeoff
    TAKEOFF_ROLL,   // Takeoff roll on runway
    INITIAL_CLIMB,  // Initial climb after takeoff (0 to 1500 ft AGL)
    CLIMB,          // Climb to cruise altitude
    CRUISE,         // Cruise flight at target altitude
    DESCENT,        // Descent from cruise altitude
    APPROACH,       // Approach phase for landing
    LANDING,        // Landing phase (below 50 ft AGL)
    ROLLOUT,        // Landing rollout after touchdown
    EMERGENCY       // Emergency procedures active (includes go around)
};
```

### 2.2 Phase Descriptions

| Phase | Description | Typical Altitude Range | Typical Airspeed Range |
|-------|-------------|----------------------|----------------------|
| TAXI | Ground operations including taxiing to/from runway | 0 to 50 ft | 0 to 30 kts |
| TAKEOFF_ROLL | Aircraft accelerating on runway prior to rotation | 0 to 50 ft | 0 to 150 kts |
| INITIAL_CLIMB | Post rotation climb to safe maneuvering altitude | 0 to 1500 ft AGL | 60 to 200 kts |
| CLIMB | Climb to assigned cruise altitude | 1500 to 50000 ft | 150 to 350 kts |
| CRUISE | Level flight at cruise altitude | 10000 to 50000 ft | 200 to 500 kts |
| DESCENT | Descent from cruise to approach altitude | 5000 to 50000 ft | 150 to 400 kts |
| APPROACH | Final approach to runway | 0 to 5000 ft | 80 to 250 kts |
| LANDING | Final flare and touchdown | 0 to 100 ft | 60 to 150 kts |
| ROLLOUT | Deceleration after touchdown | 0 to 50 ft | 30 to 120 kts |
| EMERGENCY | Go around or emergency escape maneuvers | 0 to 50000 ft | 80 to 350 kts |

---

## 3. State Transition Diagram

### 3.1 Visual State Diagram (Mermaid Format)

```mermaid
stateDiagram-v2
    [*] --> TAXI : System Initialize

    TAXI --> TAKEOFF_ROLL : Takeoff Clearance [Pilot Action]

    TAKEOFF_ROLL --> INITIAL_CLIMB : Aircraft Airborne [Auto]

    INITIAL_CLIMB --> CLIMB : Above 1500 ft AGL [Auto]

    CLIMB --> CRUISE : Reached Cruise Altitude [Auto]

    CRUISE --> DESCENT : Descent Clearance [Pilot Action]

    DESCENT --> APPROACH : Approach Clearance [Pilot Action]

    APPROACH --> LANDING : Below 50 ft AGL [Auto]
    APPROACH --> EMERGENCY : Go Around Initiated [Pilot Action]

    LANDING --> ROLLOUT : Main Gear Touchdown [Auto]

    ROLLOUT --> TAXI : Taxi Speed Reached [Auto]

    EMERGENCY --> CLIMB : Positive Rate Established [Auto]

    TAXI --> [*] : Shutdown
```

### 3.2 ASCII State Diagram

```
                                    +-----------+
                                    |  CRUISE   |
                                    +-----------+
                                     ^         |
                          [Auto]     |         | [Pilot]
                    Cruise Alt       |         v Descent
                                    +-----------+
        +-----------+               |   CLIMB   |             +-----------+
        |  TAXI     |-------------->+-----------+             | DESCENT   |
        +-----------+  [Pilot]         ^                      +-----------+
             |        Takeoff          |                           |
             |        Clearance        | [Auto]                    | [Pilot]
             v                         | 1500 ft                   v Approach
        +-----------+                  |                      +-----------+
        | TAKEOFF   |----------------->+                      | APPROACH  |
        |   ROLL    |  [Auto]     +-----------+               +-----------+
        +-----------+  Airborne   | INITIAL   |                    |    |
                                  |  CLIMB    |           [Auto]   |    | [Pilot]
                                  +-----------+           <50 ft   |    v Go Around
                                                                   |  +-----------+
                                                                   |  | EMERGENCY |
        +-----------+    [Auto]   +-----------+                    |  +-----------+
        |  ROLLOUT  |<------------| LANDING   |<-------------------+       |
        +-----------+  Touchdown  +-----------+                            |
             |                                                             |
             | [Auto]                                                      | [Auto]
             v Taxi Speed                                     +------------+ Positive
        +-----------+                                         |              Rate
        |   TAXI    |<----------------------------------------+
        +-----------+
```

---

## 4. Transition Matrix

### 4.1 Valid Transition Table

| From Phase | To Phase | Valid | Trigger Type | Condition Description | Min Alt (ft) | Max Alt (ft) | Min Speed (kts) | Max Speed (kts) |
|------------|----------|-------|--------------|----------------------|--------------|--------------|-----------------|-----------------|
| TAXI | TAKEOFF_ROLL | Yes | Pilot Action | Takeoff clearance received | 0 | 50 | 0 | 40 |
| TAKEOFF_ROLL | INITIAL_CLIMB | Yes | Automatic | Aircraft airborne (positive rate of climb) | 0 | 200 | 60 | 150 |
| INITIAL_CLIMB | CLIMB | Yes | Automatic | Above 1500 feet AGL | 1500 | 50000 | 80 | 300 |
| CLIMB | CRUISE | Yes | Automatic | Reached cruise altitude | 10000 | 50000 | 150 | 500 |
| CRUISE | DESCENT | Yes | Pilot Action | Descent clearance received | 5000 | 50000 | 150 | 500 |
| DESCENT | APPROACH | Yes | Pilot Action | Approach clearance received | 500 | 5000 | 80 | 250 |
| APPROACH | LANDING | Yes | Automatic | Below 50 feet AGL on final approach | 0 | 100 | 60 | 150 |
| APPROACH | EMERGENCY | Yes | Pilot Action | Go around initiated | 0 | 3000 | 60 | 200 |
| LANDING | ROLLOUT | Yes | Automatic | Main gear touchdown | 0 | 50 | 30 | 120 |
| ROLLOUT | TAXI | Yes | Automatic | Aircraft slowed to taxi speed | 0 | 50 | 0 | 30 |
| EMERGENCY | CLIMB | Yes | Automatic | Positive rate of climb established | 200 | 50000 | 80 | 250 |

### 4.2 Invalid Transitions

The following direct transitions are explicitly prohibited:

| From Phase | To Phase | Reason |
|------------|----------|--------|
| TAXI | CRUISE | Must follow takeoff sequence |
| TAXI | APPROACH | Must follow complete flight profile |
| TAKEOFF_ROLL | CRUISE | Must pass through climb phases |
| CRUISE | TAXI | Must follow descent and landing sequence |
| LANDING | CLIMB | Must use go around (EMERGENCY) path |
| ROLLOUT | TAKEOFF_ROLL | Must complete taxi phase first |

---

## 5. Autopilot Mode Availability Matrix

### 5.1 Phase to Mode Mapping

| Flight Phase | Available Autopilot Modes | Notes |
|-------------|---------------------------|-------|
| TAXI | None | Manual control only during ground operations |
| TAKEOFF_ROLL | None | Manual control during takeoff acceleration |
| INITIAL_CLIMB | CLIMB, HEADING_HOLD | Basic autopilot engagement permitted above rotation |
| CLIMB | CLIMB, HEADING_HOLD, ALTITUDE_HOLD | Full vertical and lateral modes available |
| CRUISE | ALTITUDE_HOLD, HEADING_HOLD | Cruise modes for level flight |
| DESCENT | DESCENT, HEADING_HOLD, ALTITUDE_HOLD | Vertical navigation modes for descent |
| APPROACH | APPROACH, GO_AROUND | Approach guidance with go around option |
| LANDING | GO_AROUND | Emergency go around only |
| ROLLOUT | None | Manual control during deceleration |
| EMERGENCY | GO_AROUND, CLIMB, HEADING_HOLD | Recovery modes for emergency procedures |

### 5.2 Mode Disengagement on Phase Change

Per FR-AFDM-08, when a flight phase transition occurs, any active autopilot mode that is not valid for the new phase shall be automatically disengaged. The system shall:

1. Check active mode against new phase mode availability
2. Disengage incompatible modes with pilot notification
3. Record disengagement in transition log per DR-AFDM-02
4. Provide annunciation within 0.5 seconds per SR-AFDM-04

---

## 6. FlightPhaseContext Structure

### 6.1 Data Structure Definition

```cpp
struct FlightPhaseContext {
    FlightPhase current_phase;                                    // Active flight phase
    FlightPhase previous_phase;                                   // Previous flight phase
    std::chrono::steady_clock::time_point phase_entry_time;       // When current phase began
    std::chrono::steady_clock::time_point last_transition_time;   // Most recent transition time
    bool transition_in_progress;                                  // Transition state flag
    std::string transition_reason;                                // Human readable reason
    double phase_duration_seconds;                                // Time spent in phase
};
```

### 6.2 FlightPhaseTransition Structure

```cpp
struct FlightPhaseTransition {
    FlightPhase from_phase;         // Source phase
    FlightPhase to_phase;           // Target phase
    bool is_valid;                  // Transition validity flag
    bool requires_pilot_action;     // Manual vs automatic trigger
    std::string condition_description;  // Transition condition text
    double min_altitude;            // Minimum altitude constraint (feet)
    double max_altitude;            // Maximum altitude constraint (feet)
    double min_airspeed;            // Minimum airspeed constraint (knots)
    double max_airspeed;            // Maximum airspeed constraint (knots)
};
```

---

## 7. Transition Logic Implementation

### 7.1 Automatic Transition Evaluation

Automatic transitions are evaluated each control cycle based on aircraft state:

```
FOR each valid_transition in transition_table:
    IF transition.from_phase == current_phase AND
       transition.is_valid == true AND
       transition.requires_pilot_action == false:

        IF aircraft.altitude >= transition.min_altitude AND
           aircraft.altitude <= transition.max_altitude AND
           aircraft.airspeed >= transition.min_airspeed AND
           aircraft.airspeed <= transition.max_airspeed:

            EXECUTE performFlightPhaseTransition(transition.to_phase)
```

### 7.2 Manual Transition Request Processing

Pilot initiated transitions follow this sequence:

1. Validate requested phase is reachable from current phase
2. Verify aircraft state meets transition criteria
3. Execute transition with pilot action flag
4. Log transition with timestamp per DR-AFDM-02
5. Update annunciations within 0.5 seconds per SR-AFDM-04

---

## 8. Safety Considerations

### 8.1 Emergency Transitions

Emergency transitions (go around) are permitted from multiple phases to ensure safety escape routes:

| From Phase | Emergency Path |
|------------|---------------|
| APPROACH | APPROACH -> EMERGENCY -> CLIMB |
| LANDING | Not direct; Go around via EMERGENCY |

### 8.2 Hysteresis Requirements

Per PR-FCC-03 (altitude hold accuracy of plus or minus 50 ft), phase transitions incorporate hysteresis to prevent oscillation:

- Altitude band: plus or minus 50 feet
- Airspeed band: plus or minus 5 knots
- Time persistence: minimum 500 ms in transition zone

### 8.3 Timing Constraints

| Operation | Maximum Time | Requirement Reference |
|-----------|--------------|----------------------|
| Phase transition execution | 1000 ms | PR-AFDM-01 |
| Mode annunciation update | 500 ms | SR-AFDM-04 |
| Pilot override detection | 100 ms | PR-AFDM-05 |
| Transition logging | Real time | DR-AFDM-02 |

---

## 9. Verification Requirements

### 9.1 Test Coverage

Per VR-AFDM-01 and VR-AFDM-02, the following test cases shall be executed:

| Test Category | Test Cases |
|---------------|------------|
| Normal Profile | Complete TAXI to TAXI round trip |
| Phase Skip Prevention | Verify invalid direct transitions rejected |
| Mode Disengagement | Verify incompatible modes disengage on phase change |
| Emergency Transitions | Verify go around available from APPROACH and LANDING |
| Timing Compliance | Verify all transitions complete within 1 second |
| Boundary Conditions | Test at altitude and airspeed limits |

### 9.2 Traceability

All test cases shall trace to requirements per CR-SW-05 through CR-SW-08:

- Software requirements trace to system requirements
- Test cases trace to software requirements
- Test results trace to test cases
- Coverage reports demonstrate MC/DC per CR-SW-01

---

## 10. Revision History

| Version | Date | Author | Description |
|---------|------|--------|-------------|
| 1.0 | 2026-04-01 | System | Initial specification per DR-AFDM-01 |

---

## Appendix A: Source File References

| Component | File Location |
|-----------|---------------|
| FlightPhase enum | include/ap_types.h:36-47 |
| FlightPhaseContext struct | include/autopilot_flight_director.h:438-446 |
| FlightPhaseTransition struct | include/autopilot_flight_director.h:195-205 |
| Transition initialization | src/autopilot_flight_director_mode_manager/autopilot_flight_director.cpp:1276-1355 |
| Transition execution | src/autopilot_flight_director_mode_manager/autopilot_flight_director.cpp:1357-1407 |
| Unit tests | test/unit_tests/autopilot_flight_director/flight_phase_state_machine_test.cpp |

## Appendix B: Related Documents

| Document ID | Title |
|-------------|-------|
| FEP-OAM-001 | Flight Envelope Protection Override Authority Matrix |
| DAL-ASSIGN-SIF-001 | DAL Assignment Documentation Sensor Interfaces |
| DO254-HW-001 | DO 254 Hardware Interface Compliance |
