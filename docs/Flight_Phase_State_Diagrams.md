# Flight Phase State Diagrams

## DO-178C Formal State Diagram Documentation

**Document ID:** FPSM-DIAG-001
**Version:** 1.0
**Date:** 2026-04-01
**Parent Document:** FPSM-SPEC-001 (Flight Phase State Machine Specification)

---

## 1. Standard Flight Profile State Diagram

### 1.1 Mermaid Diagram (Primary)

```mermaid
stateDiagram-v2
    direction TB

    state "Ground Operations" as ground {
        [*] --> TAXI : Initialize
        TAXI --> TAKEOFF_ROLL : Takeoff Clearance
        ROLLOUT --> TAXI : Taxi Speed
        TAXI --> [*] : Shutdown
    }

    state "Departure" as departure {
        TAKEOFF_ROLL --> INITIAL_CLIMB : Airborne
        INITIAL_CLIMB --> CLIMB : 1500 ft AGL
    }

    state "Enroute" as enroute {
        CLIMB --> CRUISE : Cruise Altitude
        CRUISE --> DESCENT : TOD
    }

    state "Arrival" as arrival {
        DESCENT --> APPROACH : Approach Fix
        APPROACH --> LANDING : 50 ft AGL
        LANDING --> ROLLOUT : Touchdown
    }

    state "Emergency" as emergency {
        EMERGENCY --> CLIMB : Positive Rate
    }

    APPROACH --> EMERGENCY : Go Around
```

### 1.2 PlantUML Diagram

```plantuml
@startuml Flight_Phase_State_Machine
skinparam state {
    BackgroundColor<<Ground>> LightGray
    BackgroundColor<<Flight>> LightBlue
    BackgroundColor<<Emergency>> LightCoral
}

[*] --> TAXI : System Initialize

state "Ground Operations" as GroundOps <<Ground>> {
    state TAXI : Ground taxi operations
    state TAKEOFF_ROLL : Runway acceleration
    state ROLLOUT : Landing deceleration
}

state "Flight Operations" as FlightOps <<Flight>> {
    state INITIAL_CLIMB : 0-1500 ft AGL
    state CLIMB : Climb to cruise
    state CRUISE : Level cruise flight
    state DESCENT : Descent to approach
    state APPROACH : Final approach
    state LANDING : Flare and touchdown
}

state EMERGENCY <<Emergency>> : Go-around / Emergency

TAXI --> TAKEOFF_ROLL : [Pilot] Takeoff Clearance
TAKEOFF_ROLL --> INITIAL_CLIMB : [Auto] Airborne (+ROC)
INITIAL_CLIMB --> CLIMB : [Auto] >1500 ft AGL
CLIMB --> CRUISE : [Auto] Cruise Alt Reached
CRUISE --> DESCENT : [Pilot] Descent Clearance
DESCENT --> APPROACH : [Pilot] Approach Clearance
APPROACH --> LANDING : [Auto] <50 ft AGL
LANDING --> ROLLOUT : [Auto] Touchdown
ROLLOUT --> TAXI : [Auto] Taxi Speed

APPROACH --> EMERGENCY : [Pilot] Go-Around
EMERGENCY --> CLIMB : [Auto] +Rate Established

@enduml
```

---

## 2. Transition Type Classification

### 2.1 Automatic Transitions (System Triggered)

```mermaid
graph LR
    subgraph "Automatic Transitions"
        A[TAKEOFF_ROLL] -->|Airborne| B[INITIAL_CLIMB]
        B -->|">1500 ft"| C[CLIMB]
        C -->|Cruise Alt| D[CRUISE]
        E[APPROACH] -->|"<50 ft"| F[LANDING]
        F -->|Touchdown| G[ROLLOUT]
        G -->|Taxi Speed| H[TAXI]
        I[EMERGENCY] -->|"+Rate"| C
    end

    style A fill:#90EE90
    style B fill:#90EE90
    style C fill:#90EE90
    style D fill:#90EE90
    style E fill:#90EE90
    style F fill:#90EE90
    style G fill:#90EE90
    style H fill:#90EE90
    style I fill:#FFB6C1
```

### 2.2 Pilot Action Required Transitions

```mermaid
graph LR
    subgraph "Pilot Initiated Transitions"
        A[TAXI] -->|"Takeoff Clr"| B[TAKEOFF_ROLL]
        C[CRUISE] -->|"Descent Clr"| D[DESCENT]
        D -->|"Approach Clr"| E[APPROACH]
        E -->|"Go-Around"| F[EMERGENCY]
    end

    style A fill:#87CEEB
    style B fill:#87CEEB
    style C fill:#87CEEB
    style D fill:#87CEEB
    style E fill:#87CEEB
    style F fill:#FFB6C1
```

---

## 3. Complete Flight Profile Sequence

### 3.1 Normal Flight Profile

```mermaid
sequenceDiagram
    participant P as Pilot
    participant SM as State Machine
    participant AC as Aircraft

    Note over SM: TAXI (Initial State)

    P->>SM: Takeoff Clearance
    SM->>SM: TAXI -> TAKEOFF_ROLL

    AC->>SM: Positive Rate of Climb
    SM->>SM: TAKEOFF_ROLL -> INITIAL_CLIMB

    AC->>SM: Altitude > 1500 ft AGL
    SM->>SM: INITIAL_CLIMB -> CLIMB

    AC->>SM: Reached Cruise Altitude
    SM->>SM: CLIMB -> CRUISE

    P->>SM: Descent Clearance
    SM->>SM: CRUISE -> DESCENT

    P->>SM: Approach Clearance
    SM->>SM: DESCENT -> APPROACH

    AC->>SM: Altitude < 50 ft AGL
    SM->>SM: APPROACH -> LANDING

    AC->>SM: Main Gear Touchdown
    SM->>SM: LANDING -> ROLLOUT

    AC->>SM: Speed < 30 knots
    SM->>SM: ROLLOUT -> TAXI

    Note over SM: TAXI (Final State)
```

### 3.2 Go Around Sequence

```mermaid
sequenceDiagram
    participant P as Pilot
    participant SM as State Machine
    participant AC as Aircraft

    Note over SM: APPROACH

    P->>SM: Go-Around Initiated
    SM->>SM: APPROACH -> EMERGENCY

    Note over SM: EMERGENCY (Go-Around Active)

    AC->>SM: Positive Rate Established
    SM->>SM: EMERGENCY -> CLIMB

    Note over SM: CLIMB (Normal flight resumes)

    AC->>SM: Reached Pattern Altitude
    SM->>SM: Continue normal profile...
```

---

## 4. Altitude Based State Boundaries

### 4.1 Vertical Profile Diagram

```
Altitude (ft)
    ^
50000|                          +--------+
     |                          | CRUISE |
     |              +-----------+--------+-----------+
     |              |                                |
     |              | CLIMB                  DESCENT |
     |              |                                |
10000|              +                                +
     |              |                                |
     |              |                                |
 5000|              |                        +-------+
     |              |                        |       |
     |              |                        | APPROACH
 1500+-------+      |                        |       |
     |INITIAL|      |                        +-------+
     | CLIMB |------+                        |EMERG->|
  200|-------+                               | CLIMB |
     |                                       +-------+
   50|-----------------------------------------------|
     |TAKEOFF|                       | LAND | ROLLOUT|
    0|  ROLL |         TAXI          |------|--------|
     +-------+-----------------------+------+--------+-->
             Time / Distance Along Track
```

---

## 5. Mode Availability State Diagram

### 5.1 Autopilot Mode Availability by Phase

```mermaid
graph TB
    subgraph "No Autopilot Available"
        TAXI[TAXI<br/>Manual Only]
        TAKEOFF[TAKEOFF_ROLL<br/>Manual Only]
        ROLLOUT[ROLLOUT<br/>Manual Only]
    end

    subgraph "Limited Autopilot"
        INITIAL[INITIAL_CLIMB<br/>CLIMB, HDG]
        LANDING[LANDING<br/>GO_AROUND only]
    end

    subgraph "Full Autopilot"
        CLIMB[CLIMB<br/>CLIMB, HDG, ALT]
        CRUISE[CRUISE<br/>ALT, HDG]
        DESCENT[DESCENT<br/>DESC, HDG, ALT]
    end

    subgraph "Approach Modes"
        APPROACH[APPROACH<br/>APP, GO_AROUND]
    end

    subgraph "Emergency Modes"
        EMERGENCY[EMERGENCY<br/>GO_AROUND, CLIMB, HDG]
    end

    TAXI --> TAKEOFF
    TAKEOFF --> INITIAL
    INITIAL --> CLIMB
    CLIMB --> CRUISE
    CRUISE --> DESCENT
    DESCENT --> APPROACH
    APPROACH --> LANDING
    APPROACH -.-> EMERGENCY
    LANDING --> ROLLOUT
    ROLLOUT --> TAXI
    EMERGENCY --> CLIMB

    style TAXI fill:#ffcccc
    style TAKEOFF fill:#ffcccc
    style ROLLOUT fill:#ffcccc
    style INITIAL fill:#ffffcc
    style LANDING fill:#ffffcc
    style CLIMB fill:#ccffcc
    style CRUISE fill:#ccffcc
    style DESCENT fill:#ccffcc
    style APPROACH fill:#ccffff
    style EMERGENCY fill:#ffccff
```

---

## 6. Transition Constraint Matrix

### 6.1 Altitude Constraints

| Transition | Min Altitude | Max Altitude | Unit |
|------------|--------------|--------------|------|
| TAXI -> TAKEOFF_ROLL | 0 | 50 | ft |
| TAKEOFF_ROLL -> INITIAL_CLIMB | 0 | 200 | ft |
| INITIAL_CLIMB -> CLIMB | 1500 | 50000 | ft |
| CLIMB -> CRUISE | 10000 | 50000 | ft |
| CRUISE -> DESCENT | 5000 | 50000 | ft |
| DESCENT -> APPROACH | 500 | 5000 | ft |
| APPROACH -> LANDING | 0 | 100 | ft |
| APPROACH -> EMERGENCY | 0 | 3000 | ft |
| LANDING -> ROLLOUT | 0 | 50 | ft |
| ROLLOUT -> TAXI | 0 | 50 | ft |
| EMERGENCY -> CLIMB | 200 | 50000 | ft |

### 6.2 Airspeed Constraints

| Transition | Min Airspeed | Max Airspeed | Unit |
|------------|--------------|--------------|------|
| TAXI -> TAKEOFF_ROLL | 0 | 40 | kts |
| TAKEOFF_ROLL -> INITIAL_CLIMB | 60 | 150 | kts |
| INITIAL_CLIMB -> CLIMB | 80 | 300 | kts |
| CLIMB -> CRUISE | 150 | 500 | kts |
| CRUISE -> DESCENT | 150 | 500 | kts |
| DESCENT -> APPROACH | 80 | 250 | kts |
| APPROACH -> LANDING | 60 | 150 | kts |
| APPROACH -> EMERGENCY | 60 | 200 | kts |
| LANDING -> ROLLOUT | 30 | 120 | kts |
| ROLLOUT -> TAXI | 0 | 30 | kts |
| EMERGENCY -> CLIMB | 80 | 250 | kts |

---

## 7. Invalid Transition Matrix

### 7.1 Prohibited Direct Transitions

```mermaid
graph LR
    subgraph "Invalid Transitions"
        TAXI -.x.-> CRUISE
        TAXI -.x.-> APPROACH
        TAKEOFF -.x.-> CRUISE
        CRUISE -.x.-> TAXI
        LANDING -.x.-> CLIMB
        ROLLOUT -.x.-> TAKEOFF
    end

    style TAXI fill:#ffcccc
    style CRUISE fill:#ffcccc
    style APPROACH fill:#ffcccc
    style TAKEOFF fill:#ffcccc
    style LANDING fill:#ffcccc
    style ROLLOUT fill:#ffcccc
    style CLIMB fill:#ffcccc
```

### 7.2 Transition Rejection Codes

| From | To | Rejection Reason |
|------|-----|-----------------|
| TAXI | CRUISE | ERROR_INVALID_PARAMETER: Must follow takeoff sequence |
| TAXI | APPROACH | ERROR_INVALID_PARAMETER: Must follow complete flight profile |
| TAKEOFF_ROLL | CRUISE | ERROR_INVALID_PARAMETER: Must pass through climb phases |
| CRUISE | TAXI | ERROR_INVALID_PARAMETER: Must follow descent and landing sequence |
| LANDING | CLIMB | ERROR_INVALID_PARAMETER: Must use go around (EMERGENCY) path |
| ROLLOUT | TAKEOFF_ROLL | ERROR_INVALID_PARAMETER: Must complete taxi phase first |

---

## 8. Certification Evidence

### 8.1 Requirements Traceability

| Diagram Section | Requirement Coverage |
|-----------------|---------------------|
| Section 1 | DR-AFDM-01 (State machine architecture) |
| Section 2 | FR-AFDM-04 (Explicit transition rules) |
| Section 3 | DR-AFDM-02 (Transition logging) |
| Section 4 | PR-FCC-03 (Altitude accuracy) |
| Section 5 | FR-AFDM-08 (Mode availability) |
| Section 6 | FR-AFDM-05 (No contradictory commands) |
| Section 7 | SR-AFDM-03 (Conflicting mode prevention) |

### 8.2 Diagram Rendering Tools

These diagrams can be rendered using:

| Format | Tool | Output |
|--------|------|--------|
| Mermaid | mermaid-cli, GitHub, GitLab | SVG, PNG |
| PlantUML | plantuml.jar, IDE plugins | SVG, PNG, PDF |
| ASCII | Text editor | Plain text |

---

## Revision History

| Version | Date | Description |
|---------|------|-------------|
| 1.0 | 2026-04-01 | Initial diagram documentation |

---

## Related Documents

| Document ID | Title |
|-------------|-------|
| FPSM-SPEC-001 | Flight Phase State Machine Specification |
| FEP-OAM-001 | Flight Envelope Protection Override Authority Matrix |
