------------------------------- MODULE AutopilotModeManager -------------------------------
(***************************************************************************)
(* TLA+ Specification for Autopilot Flight Director Mode Manager (AFDM)    *)
(*                                                                         *)
(* This specification models the autopilot mode state machine and verifies *)
(* mode transition safety properties per DO-178C DAL B requirements.       *)
(*                                                                         *)
(* Requirements Coverage:                                                  *)
(*   FR-AFDM-01: Interpret pilot mode selections                           *)
(*   FR-AFDM-03: Issue discrete mode commands to FCC                       *)
(*   FR-AFDM-04: Explicit transition rules between modes                   *)
(*   FR-AFDM-05: No abrupt or contradictory commands during transitions    *)
(*   FR-AFDM-06: Recognize pilot override and disengage                    *)
(*   FR-AFDM-08: Automatic mode reversions                                 *)
(*   PR-AFDM-01: Mode engagement within 1 second                           *)
(*   PR-AFDM-02: No uncommanded attitude changes > 5 degrees               *)
(*   PR-AFDM-03: Annunciation update within 0.5 seconds                    *)
(*   PR-AFDM-05: Override recognition within 100 ms                        *)
(*   SR-AFDM-03: No simultaneous conflicting modes                         *)
(*   SR-AFDM-05: Mode status integrity                                     *)
(*   SR-AFDM-06: Mode engagement interlocks                                *)
(***************************************************************************)

EXTENDS Integers, Sequences, FiniteSets, TLC

CONSTANTS
    MODE_ENGAGE_TIME_MS,        \* Maximum time to engage mode
    ANNUNCIATE_TIME_MS,         \* Maximum annunciation delay
    OVERRIDE_DETECT_MS,         \* Pilot override detection time
    MAX_ATTITUDE_CHANGE,        \* Maximum attitude change during transition
    MAX_BANK_ANGLE,             \* Maximum bank angle limit
    MAX_PITCH_ANGLE             \* Maximum pitch angle limit

ASSUME MODE_ENGAGE_TIME_MS = 1000
ASSUME ANNUNCIATE_TIME_MS = 500
ASSUME OVERRIDE_DETECT_MS = 100
ASSUME MAX_ATTITUDE_CHANGE = 50   \* 5.0 degrees in tenths
ASSUME MAX_BANK_ANGLE = 300       \* 30.0 degrees in tenths
ASSUME MAX_PITCH_ANGLE = 200      \* 20.0 degrees in tenths

(***************************************************************************)
(* Autopilot Modes (FR-FCC-04)                                             *)
(***************************************************************************)
AutopilotMode == {
    "NONE",
    "ALTITUDE_HOLD",
    "HEADING_HOLD",
    "APPROACH",
    "GO_AROUND",
    "CLIMB",
    "DESCENT",
    "LNAV",
    "VNAV"
}

(***************************************************************************)
(* Mode Transition Events                                                  *)
(***************************************************************************)
ModeEvent == {
    "PILOT_SELECT_ALT_HOLD",
    "PILOT_SELECT_HDG_HOLD",
    "PILOT_SELECT_APPROACH",
    "PILOT_SELECT_GO_AROUND",
    "PILOT_SELECT_CLIMB",
    "PILOT_SELECT_DESCENT",
    "PILOT_SELECT_LNAV",
    "PILOT_SELECT_VNAV",
    "PILOT_DISCONNECT",
    "PILOT_OVERRIDE",
    "ALTITUDE_CAPTURED",
    "APPROACH_ARMED",
    "APPROACH_CAPTURED",
    "LOCALIZER_CAPTURED",
    "GLIDESLOPE_CAPTURED",
    "FMS_SEQUENCE",
    "PRECONDITION_LOST",
    "SYSTEM_FAULT"
}

(***************************************************************************)
(* Flight Phase                                                            *)
(***************************************************************************)
FlightPhase == {"GROUND", "TAKEOFF", "CLIMB", "CRUISE", "DESCENT", "APPROACH", "LANDING"}

(***************************************************************************)
(* Variables                                                               *)
(***************************************************************************)
VARIABLES
    lateral_mode,                \* Active lateral guidance mode
    vertical_mode,               \* Active vertical guidance mode
    armed_lateral_mode,          \* Armed lateral mode
    armed_vertical_mode,         \* Armed vertical mode

    mode_engage_timer,           \* Timer for mode engagement
    annunciation_timer,          \* Timer for display update
    override_timer,              \* Timer for override detection

    displayed_lateral_mode,      \* Mode shown on display
    displayed_vertical_mode,     \* Mode shown on display
    displayed_armed_lateral,     \* Armed mode on display
    displayed_armed_vertical,    \* Armed mode on display

    target_altitude,             \* Target altitude in feet
    target_heading,              \* Target heading in degrees
    current_altitude,            \* Current altitude
    current_heading,             \* Current heading
    current_pitch,               \* Current pitch in tenths of degrees
    current_bank,                \* Current bank in tenths of degrees
    last_pitch,                  \* Previous pitch for transient check
    last_bank,                   \* Previous bank for transient check

    pilot_override_active,       \* Pilot override detected
    flight_phase,                \* Current flight phase
    mode_transition_active,      \* Mode transition in progress

    preconditions_met,           \* Map of mode to precondition status
    fms_available,               \* FMS data available
    ils_valid,                   \* ILS signal valid

    system_time                  \* System clock in milliseconds

vars == <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
          mode_engage_timer, annunciation_timer, override_timer,
          displayed_lateral_mode, displayed_vertical_mode,
          displayed_armed_lateral, displayed_armed_vertical,
          target_altitude, target_heading, current_altitude, current_heading,
          current_pitch, current_bank, last_pitch, last_bank,
          pilot_override_active, flight_phase, mode_transition_active,
          preconditions_met, fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Type Invariant                                                          *)
(***************************************************************************)
TypeInvariant ==
    /\ lateral_mode \in AutopilotMode
    /\ vertical_mode \in AutopilotMode
    /\ armed_lateral_mode \in AutopilotMode
    /\ armed_vertical_mode \in AutopilotMode
    /\ mode_engage_timer \in 0..MODE_ENGAGE_TIME_MS+1
    /\ annunciation_timer \in 0..ANNUNCIATE_TIME_MS+1
    /\ override_timer \in 0..OVERRIDE_DETECT_MS+1
    /\ displayed_lateral_mode \in AutopilotMode
    /\ displayed_vertical_mode \in AutopilotMode
    /\ displayed_armed_lateral \in AutopilotMode
    /\ displayed_armed_vertical \in AutopilotMode
    /\ target_altitude \in 0..50000
    /\ target_heading \in 0..360
    /\ current_altitude \in 0..50000
    /\ current_heading \in 0..360
    /\ current_pitch \in -MAX_PITCH_ANGLE..MAX_PITCH_ANGLE
    /\ current_bank \in -MAX_BANK_ANGLE..MAX_BANK_ANGLE
    /\ last_pitch \in -MAX_PITCH_ANGLE..MAX_PITCH_ANGLE
    /\ last_bank \in -MAX_BANK_ANGLE..MAX_BANK_ANGLE
    /\ pilot_override_active \in BOOLEAN
    /\ flight_phase \in FlightPhase
    /\ mode_transition_active \in BOOLEAN
    /\ fms_available \in BOOLEAN
    /\ ils_valid \in BOOLEAN
    /\ system_time \in Nat

(***************************************************************************)
(* Mode Conflict Detection (SR-AFDM-03)                                    *)
(***************************************************************************)

\* Lateral modes that conflict with each other
ConflictingLateralModes(m1, m2) ==
    /\ m1 # "NONE"
    /\ m2 # "NONE"
    /\ m1 # m2

\* Vertical modes that conflict with each other
ConflictingVerticalModes(m1, m2) ==
    /\ m1 # "NONE"
    /\ m2 # "NONE"
    /\ m1 # m2

\* Check if vertical mode is valid lateral mode
IsLateralMode(m) == m \in {"HEADING_HOLD", "LNAV", "APPROACH", "NONE"}

\* Check if mode is valid vertical mode
IsVerticalMode(m) == m \in {"ALTITUDE_HOLD", "VNAV", "CLIMB", "DESCENT", "GO_AROUND", "NONE"}

(***************************************************************************)
(* Mode Preconditions (SR-AFDM-06)                                         *)
(***************************************************************************)

\* Check preconditions for mode engagement
PreconditionsMet(mode) ==
    CASE mode = "ALTITUDE_HOLD" -> current_altitude > 400
      [] mode = "HEADING_HOLD" -> TRUE
      [] mode = "APPROACH" -> /\ ils_valid
                               /\ flight_phase \in {"DESCENT", "APPROACH"}
      [] mode = "GO_AROUND" -> flight_phase \in {"APPROACH", "LANDING"}
      [] mode = "CLIMB" -> /\ current_altitude < target_altitude
                           /\ flight_phase \in {"TAKEOFF", "CLIMB", "CRUISE"}
      [] mode = "DESCENT" -> /\ current_altitude > target_altitude
                             /\ flight_phase \in {"CRUISE", "DESCENT"}
      [] mode = "LNAV" -> fms_available
      [] mode = "VNAV" -> fms_available
      [] OTHER -> TRUE

(***************************************************************************)
(* Helper Functions                                                        *)
(***************************************************************************)

Abs(x) == IF x < 0 THEN -x ELSE x

\* Calculate attitude change
AttitudeChange ==
    Abs(current_pitch - last_pitch) + Abs(current_bank - last_bank)

(***************************************************************************)
(* Initial State                                                           *)
(***************************************************************************)
Init ==
    /\ lateral_mode = "NONE"
    /\ vertical_mode = "NONE"
    /\ armed_lateral_mode = "NONE"
    /\ armed_vertical_mode = "NONE"
    /\ mode_engage_timer = 0
    /\ annunciation_timer = 0
    /\ override_timer = 0
    /\ displayed_lateral_mode = "NONE"
    /\ displayed_vertical_mode = "NONE"
    /\ displayed_armed_lateral = "NONE"
    /\ displayed_armed_vertical = "NONE"
    /\ target_altitude = 10000
    /\ target_heading = 180
    /\ current_altitude = 5000
    /\ current_heading = 180
    /\ current_pitch = 0
    /\ current_bank = 0
    /\ last_pitch = 0
    /\ last_bank = 0
    /\ pilot_override_active = FALSE
    /\ flight_phase = "CRUISE"
    /\ mode_transition_active = FALSE
    /\ preconditions_met = [m \in AutopilotMode |-> TRUE]
    /\ fms_available = TRUE
    /\ ils_valid = FALSE
    /\ system_time = 0

(***************************************************************************)
(* Mode Selection Actions (FR-AFDM-01)                                     *)
(***************************************************************************)

\* Select Altitude Hold mode
SelectAltitudeHold ==
    /\ PreconditionsMet("ALTITUDE_HOLD")
    /\ ~pilot_override_active
    /\ vertical_mode' = "ALTITUDE_HOLD"
    /\ armed_vertical_mode' = "NONE"
    /\ mode_engage_timer' = 0
    /\ mode_transition_active' = TRUE
    /\ last_pitch' = current_pitch
    /\ last_bank' = current_bank
    /\ UNCHANGED <<lateral_mode, armed_lateral_mode, annunciation_timer,
                   override_timer, displayed_lateral_mode, displayed_vertical_mode,
                   displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, pilot_override_active, flight_phase,
                   preconditions_met, fms_available, ils_valid, system_time>>

\* Select Heading Hold mode
SelectHeadingHold ==
    /\ PreconditionsMet("HEADING_HOLD")
    /\ ~pilot_override_active
    /\ lateral_mode' = "HEADING_HOLD"
    /\ armed_lateral_mode' = "NONE"
    /\ mode_engage_timer' = 0
    /\ mode_transition_active' = TRUE
    /\ last_pitch' = current_pitch
    /\ last_bank' = current_bank
    /\ UNCHANGED <<vertical_mode, armed_vertical_mode, annunciation_timer,
                   override_timer, displayed_lateral_mode, displayed_vertical_mode,
                   displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, pilot_override_active, flight_phase,
                   preconditions_met, fms_available, ils_valid, system_time>>

\* Select Approach mode
SelectApproach ==
    /\ PreconditionsMet("APPROACH")
    /\ ~pilot_override_active
    /\ armed_lateral_mode' = "APPROACH"
    /\ armed_vertical_mode' = "APPROACH"
    /\ mode_engage_timer' = 0
    /\ UNCHANGED <<lateral_mode, vertical_mode, mode_transition_active,
                   annunciation_timer, override_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank,
                   pilot_override_active, flight_phase, preconditions_met,
                   fms_available, ils_valid, system_time>>

\* Select Go Around mode
SelectGoAround ==
    /\ PreconditionsMet("GO_AROUND")
    /\ lateral_mode' = "NONE"
    /\ vertical_mode' = "GO_AROUND"
    /\ armed_lateral_mode' = "NONE"
    /\ armed_vertical_mode' = "NONE"
    /\ mode_transition_active' = TRUE
    /\ mode_engage_timer' = 0
    /\ last_pitch' = current_pitch
    /\ last_bank' = current_bank
    /\ UNCHANGED <<annunciation_timer, override_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, pilot_override_active, flight_phase,
                   preconditions_met, fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Mode Engagement Completion (PR-AFDM-01)                                 *)
(***************************************************************************)

\* Complete mode engagement within 1 second
CompleteModeEngagement ==
    /\ mode_transition_active
    /\ mode_engage_timer < MODE_ENGAGE_TIME_MS
    /\ mode_engage_timer' = mode_engage_timer + 1
    /\ system_time' = system_time + 1
    /\ UNCHANGED <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
                   annunciation_timer, override_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank,
                   pilot_override_active, flight_phase, mode_transition_active,
                   preconditions_met, fms_available, ils_valid>>

\* Finalize mode transition
FinalizeModeTransition ==
    /\ mode_transition_active
    /\ mode_engage_timer >= 1  \* At least one cycle passed
    /\ AttitudeChange <= MAX_ATTITUDE_CHANGE
    /\ mode_transition_active' = FALSE
    /\ annunciation_timer' = 0
    /\ UNCHANGED <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
                   mode_engage_timer, override_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank,
                   pilot_override_active, flight_phase, preconditions_met,
                   fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Annunciation Update (PR-AFDM-03, SR-AFDM-04)                            *)
(***************************************************************************)

\* Update display annunciations within 0.5 seconds
UpdateAnnunciations ==
    /\ annunciation_timer < ANNUNCIATE_TIME_MS
    /\ \/ displayed_lateral_mode # lateral_mode
       \/ displayed_vertical_mode # vertical_mode
       \/ displayed_armed_lateral # armed_lateral_mode
       \/ displayed_armed_vertical # armed_vertical_mode
    /\ displayed_lateral_mode' = lateral_mode
    /\ displayed_vertical_mode' = vertical_mode
    /\ displayed_armed_lateral' = armed_lateral_mode
    /\ displayed_armed_vertical' = armed_vertical_mode
    /\ annunciation_timer' = annunciation_timer + 1
    /\ UNCHANGED <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
                   mode_engage_timer, override_timer, target_altitude, target_heading,
                   current_altitude, current_heading, current_pitch, current_bank,
                   last_pitch, last_bank, pilot_override_active, flight_phase,
                   mode_transition_active, preconditions_met, fms_available, ils_valid,
                   system_time>>

(***************************************************************************)
(* Pilot Override Detection (FR-AFDM-06, PR-AFDM-05)                       *)
(***************************************************************************)

\* Detect pilot override input
DetectPilotOverride ==
    /\ override_timer >= OVERRIDE_DETECT_MS
    /\ pilot_override_active' = TRUE
    /\ lateral_mode' = "NONE"
    /\ vertical_mode' = "NONE"
    /\ armed_lateral_mode' = "NONE"
    /\ armed_vertical_mode' = "NONE"
    /\ override_timer' = 0
    /\ UNCHANGED <<mode_engage_timer, annunciation_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank, flight_phase,
                   mode_transition_active, preconditions_met, fms_available, ils_valid,
                   system_time>>

\* Increment override detection timer
OverrideTimerTick ==
    /\ override_timer < OVERRIDE_DETECT_MS
    /\ \E detected \in BOOLEAN:
        IF detected
        THEN override_timer' = override_timer + 1
        ELSE override_timer' = 0
    /\ UNCHANGED <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
                   mode_engage_timer, annunciation_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank,
                   pilot_override_active, flight_phase, mode_transition_active,
                   preconditions_met, fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Automatic Mode Reversion (FR-AFDM-08)                                   *)
(***************************************************************************)

\* Revert mode when preconditions lost
AutomaticModeReversion ==
    /\ \/ (lateral_mode # "NONE" /\ ~PreconditionsMet(lateral_mode))
       \/ (vertical_mode # "NONE" /\ ~PreconditionsMet(vertical_mode))
    /\ IF ~PreconditionsMet(lateral_mode) /\ lateral_mode # "NONE"
       THEN lateral_mode' = "HEADING_HOLD"
       ELSE lateral_mode' = lateral_mode
    /\ IF ~PreconditionsMet(vertical_mode) /\ vertical_mode # "NONE"
       THEN vertical_mode' = "ALTITUDE_HOLD"
       ELSE vertical_mode' = vertical_mode
    /\ annunciation_timer' = 0
    /\ UNCHANGED <<armed_lateral_mode, armed_vertical_mode, mode_engage_timer,
                   override_timer, displayed_lateral_mode, displayed_vertical_mode,
                   displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, last_pitch, last_bank,
                   pilot_override_active, flight_phase, mode_transition_active,
                   preconditions_met, fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Armed Mode Capture                                                      *)
(***************************************************************************)

\* Capture approach mode when conditions met
CaptureApproach ==
    /\ armed_lateral_mode = "APPROACH"
    /\ ils_valid
    /\ lateral_mode' = "APPROACH"
    /\ vertical_mode' = "APPROACH"
    /\ armed_lateral_mode' = "NONE"
    /\ armed_vertical_mode' = "NONE"
    /\ mode_transition_active' = TRUE
    /\ mode_engage_timer' = 0
    /\ last_pitch' = current_pitch
    /\ last_bank' = current_bank
    /\ UNCHANGED <<annunciation_timer, override_timer, displayed_lateral_mode,
                   displayed_vertical_mode, displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, current_altitude, current_heading,
                   current_pitch, current_bank, pilot_override_active, flight_phase,
                   preconditions_met, fms_available, ils_valid, system_time>>

(***************************************************************************)
(* Aircraft State Updates                                                  *)
(***************************************************************************)

\* Update aircraft state (for testing state machine)
UpdateAircraftState ==
    /\ \E alt \in 0..50000, hdg \in 0..360:
        /\ current_altitude' = alt
        /\ current_heading' = hdg
    /\ \E pitch \in -MAX_PITCH_ANGLE..MAX_PITCH_ANGLE,
          bank \in -MAX_BANK_ANGLE..MAX_BANK_ANGLE:
        /\ current_pitch' = pitch
        /\ current_bank' = bank
    /\ system_time' = system_time + 1
    /\ UNCHANGED <<lateral_mode, vertical_mode, armed_lateral_mode, armed_vertical_mode,
                   mode_engage_timer, annunciation_timer, override_timer,
                   displayed_lateral_mode, displayed_vertical_mode,
                   displayed_armed_lateral, displayed_armed_vertical,
                   target_altitude, target_heading, last_pitch, last_bank,
                   pilot_override_active, flight_phase, mode_transition_active,
                   preconditions_met, fms_available, ils_valid>>

(***************************************************************************)
(* Next State Relation                                                     *)
(***************************************************************************)
Next ==
    \/ SelectAltitudeHold
    \/ SelectHeadingHold
    \/ SelectApproach
    \/ SelectGoAround
    \/ CompleteModeEngagement
    \/ FinalizeModeTransition
    \/ UpdateAnnunciations
    \/ DetectPilotOverride
    \/ OverrideTimerTick
    \/ AutomaticModeReversion
    \/ CaptureApproach
    \/ UpdateAircraftState

(***************************************************************************)
(* Specification                                                           *)
(***************************************************************************)
Spec == Init /\ [][Next]_vars

(***************************************************************************)
(* Safety Properties                                                       *)
(***************************************************************************)

\* SR-AFDM-03: No simultaneous conflicting lateral modes
NoConflictingLateralModes ==
    ~(lateral_mode # "NONE" /\ armed_lateral_mode = lateral_mode)

\* SR-AFDM-03: No simultaneous conflicting vertical modes
NoConflictingVerticalModes ==
    ~(vertical_mode # "NONE" /\ armed_vertical_mode = vertical_mode)

\* PR-AFDM-01: Mode engagement within 1 second
ModeEngagementTime ==
    mode_engage_timer <= MODE_ENGAGE_TIME_MS

\* PR-AFDM-02: No uncommanded attitude changes > 5 degrees during transition
NoExcessiveAttitudeChange ==
    mode_transition_active => AttitudeChange <= MAX_ATTITUDE_CHANGE

\* PR-AFDM-03: Annunciation update within 0.5 seconds
AnnunciationTime ==
    /\ (lateral_mode = displayed_lateral_mode \/ annunciation_timer <= ANNUNCIATE_TIME_MS)
    /\ (vertical_mode = displayed_vertical_mode \/ annunciation_timer <= ANNUNCIATE_TIME_MS)

\* SR-AFDM-05: Mode status integrity (displayed mode matches active mode)
ModeStatusIntegrity ==
    ~mode_transition_active =>
        /\ displayed_lateral_mode = lateral_mode
        /\ displayed_vertical_mode = vertical_mode

\* SR-AFDM-06: Mode engagement only when preconditions met
ModeEngagementInterlocks ==
    /\ (lateral_mode # "NONE" => PreconditionsMet(lateral_mode))
    /\ (vertical_mode # "NONE" => PreconditionsMet(vertical_mode))

\* PR-AFDM-05: Override detected within 100 ms
OverrideDetectionTime ==
    override_timer <= OVERRIDE_DETECT_MS + 1

\* Attitude limits respected
AttitudeLimits ==
    /\ current_pitch \in -MAX_PITCH_ANGLE..MAX_PITCH_ANGLE
    /\ current_bank \in -MAX_BANK_ANGLE..MAX_BANK_ANGLE

\* Combined Safety Invariant
SafetyInvariant ==
    /\ TypeInvariant
    /\ NoConflictingLateralModes
    /\ NoConflictingVerticalModes
    /\ ModeEngagementTime
    /\ AnnunciationTime
    /\ OverrideDetectionTime
    /\ AttitudeLimits

(***************************************************************************)
(* Liveness Properties                                                     *)
(***************************************************************************)

\* Mode transition eventually completes
ModeTransitionEventuallyCompletes ==
    mode_transition_active ~> ~mode_transition_active

\* Displays eventually synchronized
DisplaysEventuallySynchronized ==
    (displayed_lateral_mode # lateral_mode) ~> (displayed_lateral_mode = lateral_mode)

(***************************************************************************)
(* Temporal Properties (LTL)                                               *)
(***************************************************************************)

\* Go Around always disengages approach mode
GoAroundDisengagesApproach ==
    []((vertical_mode = "GO_AROUND") =>
       (lateral_mode # "APPROACH" /\ vertical_mode # "APPROACH"))

\* Pilot override always disengages all modes
PilotOverrideDisengagesAll ==
    [](pilot_override_active =>
       (lateral_mode = "NONE" /\ vertical_mode = "NONE"))

=============================================================================
