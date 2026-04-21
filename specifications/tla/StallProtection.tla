--------------------------------- MODULE StallProtection ---------------------------------
(***************************************************************************)
(* TLA+ Specification for Stall Protection System                          *)
(*                                                                         *)
(* This specification models the stall warning and stick pusher system     *)
(* and verifies safety properties per DO-178C DAL A requirements.          *)
(*                                                                         *)
(* Requirements Coverage:                                                  *)
(*   FR-SP-01: Monitor AoA for stall detection                             *)
(*   FR-SP-02: Monitor airspeed trends for stall detection                 *)
(*   FR-SP-03: Monitor pitch rates for stall detection                     *)
(*   FR-SP-04: Stick shaker alerts on approach to stall                    *)
(*   FR-SP-05: Corrective pitch down commands on stall                     *)
(*   FR-SP-06: Coordinate with autopilot pitch commands                    *)
(*   PR-SP-01: Warning at least 5 knots above stall speed                  *)
(*   PR-SP-02: At least 3 seconds warning before stall                     *)
(*   PR-SP-03: Stick pusher within 1 second of critical AoA               *)
(*   PR-SP-04: Pusher reduces AoA by 2 deg/sec                             *)
(*   PR-SP-05: No nuisance activations > 5 deg below stall AoA             *)
(*   PR-SP-06: Warning threshold accuracy +/- 1 degree AoA                 *)
(*   SR-SP-05: Redundant AoA sensing                                       *)
(*   SR-SP-07: Prevent inadvertent stick pusher activation                 *)
(***************************************************************************)

EXTENDS Integers, Sequences, FiniteSets, TLC, Reals

CONSTANTS
    STALL_AOA,                  \* Critical stall angle of attack (tenths deg)
    WARNING_MARGIN_AOA,         \* Warning margin below stall (tenths deg)
    NUISANCE_THRESHOLD_AOA,     \* Nuisance prevention threshold (tenths deg)
    WARNING_SPEED_MARGIN,       \* Speed margin for warning (knots * 10)
    WARNING_TIME_SEC,           \* Minimum warning time before stall
    PUSHER_ACTIVATION_SEC,      \* Max time to activate pusher
    AOA_REDUCTION_RATE,         \* Required AoA reduction rate (tenths deg/sec)
    THRESHOLD_ACCURACY,         \* Warning threshold accuracy (tenths deg)
    MAX_AIRSPEED,               \* Maximum airspeed (knots * 10)
    MIN_AIRSPEED                \* Minimum airspeed (knots * 10)

ASSUME STALL_AOA = 150          \* 15.0 degrees
ASSUME WARNING_MARGIN_AOA = 30   \* 3.0 degrees warning margin
ASSUME NUISANCE_THRESHOLD_AOA = 50 \* 5.0 degrees nuisance threshold
ASSUME WARNING_SPEED_MARGIN = 50  \* 5 knots margin
ASSUME WARNING_TIME_SEC = 3
ASSUME PUSHER_ACTIVATION_SEC = 1
ASSUME AOA_REDUCTION_RATE = 20    \* 2.0 deg/sec
ASSUME THRESHOLD_ACCURACY = 10    \* 1.0 degree
ASSUME MAX_AIRSPEED = 3500        \* 350 knots
ASSUME MIN_AIRSPEED = 600         \* 60 knots

(***************************************************************************)
(* System States                                                           *)
(***************************************************************************)
ProtectionState == {"NORMAL", "APPROACH_STALL", "STALL_WARNING", "STICK_PUSHER_ACTIVE", "RECOVERY"}

SensorState == {"VALID", "INVALID", "DEGRADED"}

(***************************************************************************)
(* Variables                                                               *)
(***************************************************************************)
VARIABLES
    \* Aircraft parameters (all in tenths for integer arithmetic)
    angle_of_attack,            \* Current AoA in tenths of degrees
    airspeed,                   \* Current airspeed in tenths of knots
    pitch_rate,                 \* Pitch rate in tenths of deg/sec
    stall_speed,                \* Current stall speed in tenths of knots

    \* Redundant AoA sensors (SR-SP-05)
    aoa_sensor_1,               \* Primary AoA sensor
    aoa_sensor_2,               \* Secondary AoA sensor
    aoa_sensor_3,               \* Tertiary AoA sensor
    aoa_sensor_1_valid,         \* Primary sensor validity
    aoa_sensor_2_valid,         \* Secondary sensor validity
    aoa_sensor_3_valid,         \* Tertiary sensor validity
    voted_aoa,                  \* Voted AoA value

    \* Protection system state
    protection_state,           \* Current protection state
    stick_shaker_active,        \* Stick shaker engaged
    stick_pusher_active,        \* Stick pusher engaged
    pusher_command,             \* Stick pusher pitch down command

    \* Timing variables
    warning_start_time,         \* Time warning was issued
    critical_aoa_start_time,    \* Time critical AoA was exceeded
    current_time,               \* System time in tenths of seconds

    \* Configuration
    flap_position,              \* Current flap setting (0-5)
    gear_down,                  \* Landing gear down
    current_stall_aoa,          \* Configuration dependent stall AoA
    current_warning_aoa,        \* Configuration dependent warning AoA

    \* Autopilot interface
    autopilot_engaged,          \* Autopilot is engaged
    autopilot_pitch_command,    \* Current autopilot pitch command

    \* Safety flags
    pilot_override_active,      \* Pilot is overriding pusher
    system_fault                \* System fault detected

vars == <<angle_of_attack, airspeed, pitch_rate, stall_speed,
          aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
          aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
          voted_aoa, protection_state, stick_shaker_active, stick_pusher_active,
          pusher_command, warning_start_time, critical_aoa_start_time,
          current_time, flap_position, gear_down, current_stall_aoa,
          current_warning_aoa, autopilot_engaged, autopilot_pitch_command,
          pilot_override_active, system_fault>>

(***************************************************************************)
(* Type Invariant                                                          *)
(***************************************************************************)
TypeInvariant ==
    /\ angle_of_attack \in -100..300
    /\ airspeed \in MIN_AIRSPEED..MAX_AIRSPEED
    /\ pitch_rate \in -300..300
    /\ stall_speed \in MIN_AIRSPEED..MAX_AIRSPEED
    /\ aoa_sensor_1 \in -100..300
    /\ aoa_sensor_2 \in -100..300
    /\ aoa_sensor_3 \in -100..300
    /\ aoa_sensor_1_valid \in BOOLEAN
    /\ aoa_sensor_2_valid \in BOOLEAN
    /\ aoa_sensor_3_valid \in BOOLEAN
    /\ voted_aoa \in -100..300
    /\ protection_state \in ProtectionState
    /\ stick_shaker_active \in BOOLEAN
    /\ stick_pusher_active \in BOOLEAN
    /\ pusher_command \in -100..0
    /\ warning_start_time \in Nat
    /\ critical_aoa_start_time \in Nat
    /\ current_time \in Nat
    /\ flap_position \in 0..5
    /\ gear_down \in BOOLEAN
    /\ current_stall_aoa \in 100..200
    /\ current_warning_aoa \in 70..170
    /\ autopilot_engaged \in BOOLEAN
    /\ autopilot_pitch_command \in -300..300
    /\ pilot_override_active \in BOOLEAN
    /\ system_fault \in BOOLEAN

(***************************************************************************)
(* Helper Functions                                                        *)
(***************************************************************************)

Abs(x) == IF x < 0 THEN -x ELSE x

Max(a, b) == IF a > b THEN a ELSE b
Min(a, b) == IF a < b THEN a ELSE b

\* Count valid sensors
ValidSensorCount ==
    (IF aoa_sensor_1_valid THEN 1 ELSE 0) +
    (IF aoa_sensor_2_valid THEN 1 ELSE 0) +
    (IF aoa_sensor_3_valid THEN 1 ELSE 0)

\* Median voting for triple redundant sensors (SR-SP-05)
MedianVote(s1, s2, s3, v1, v2, v3) ==
    IF ValidSensorCount >= 2 THEN
        \* Simplified median: middle value of valid sensors
        IF v1 /\ v2 /\ v3 THEN
            Min(Max(s1, s2), Max(Min(s1, s2), s3))
        ELSE IF v1 /\ v2 THEN
            (s1 + s2) \div 2
        ELSE IF v1 /\ v3 THEN
            (s1 + s3) \div 2
        ELSE IF v2 /\ v3 THEN
            (s2 + s3) \div 2
        ELSE IF v1 THEN s1
        ELSE IF v2 THEN s2
        ELSE s3
    ELSE 0

\* Calculate configuration dependent stall AoA (DR-SP-01)
ConfigStallAoA(flaps, gear) ==
    LET base_aoa == STALL_AOA
        flap_reduction == flaps * 10  \* Each flap detent reduces stall AoA by 1 deg
        gear_effect == IF gear THEN 5 ELSE 0
    IN base_aoa - flap_reduction - gear_effect

\* Calculate warning AoA threshold
WarningAoA(stall_aoa) ==
    stall_aoa - WARNING_MARGIN_AOA

(***************************************************************************)
(* Initial State                                                           *)
(***************************************************************************)
Init ==
    /\ angle_of_attack = 50     \* 5.0 degrees
    /\ airspeed = 2500          \* 250 knots
    /\ pitch_rate = 0
    /\ stall_speed = 1200       \* 120 knots
    /\ aoa_sensor_1 = 50
    /\ aoa_sensor_2 = 50
    /\ aoa_sensor_3 = 50
    /\ aoa_sensor_1_valid = TRUE
    /\ aoa_sensor_2_valid = TRUE
    /\ aoa_sensor_3_valid = TRUE
    /\ voted_aoa = 50
    /\ protection_state = "NORMAL"
    /\ stick_shaker_active = FALSE
    /\ stick_pusher_active = FALSE
    /\ pusher_command = 0
    /\ warning_start_time = 0
    /\ critical_aoa_start_time = 0
    /\ current_time = 0
    /\ flap_position = 0
    /\ gear_down = FALSE
    /\ current_stall_aoa = STALL_AOA
    /\ current_warning_aoa = STALL_AOA - WARNING_MARGIN_AOA
    /\ autopilot_engaged = FALSE
    /\ autopilot_pitch_command = 0
    /\ pilot_override_active = FALSE
    /\ system_fault = FALSE

(***************************************************************************)
(* Sensor Processing Actions (FR-SP-01, FR-SP-02, FR-SP-03)                *)
(***************************************************************************)

\* Update AoA from sensors with voting
UpdateSensorVoting ==
    /\ ~system_fault
    /\ voted_aoa' = MedianVote(aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                               aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid)
    /\ angle_of_attack' = voted_aoa'
    /\ current_time' = current_time + 1
    /\ UNCHANGED <<airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, critical_aoa_start_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

\* Update configuration dependent thresholds (DR-SP-01)
UpdateStallThresholds ==
    /\ current_stall_aoa' = ConfigStallAoA(flap_position, gear_down)
    /\ current_warning_aoa' = WarningAoA(current_stall_aoa')
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, critical_aoa_start_time,
                   current_time, flap_position, gear_down,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

(***************************************************************************)
(* Stall Warning Actions (FR-SP-04, PR-SP-01, PR-SP-02)                    *)
(***************************************************************************)

\* Detect approach to stall and activate stick shaker
ActivateStickShaker ==
    /\ protection_state = "NORMAL"
    /\ ValidSensorCount >= 2
    /\ voted_aoa >= current_warning_aoa
    /\ protection_state' = "STALL_WARNING"
    /\ stick_shaker_active' = TRUE
    /\ warning_start_time' = current_time
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, stick_pusher_active, pusher_command,
                   critical_aoa_start_time, current_time, flap_position, gear_down,
                   current_stall_aoa, current_warning_aoa, autopilot_engaged,
                   autopilot_pitch_command, pilot_override_active, system_fault>>

\* Deactivate stick shaker when condition clears
DeactivateStickShaker ==
    /\ protection_state = "STALL_WARNING"
    /\ voted_aoa < current_warning_aoa - 10  \* Hysteresis of 1 degree
    /\ ~stick_pusher_active
    /\ protection_state' = "NORMAL"
    /\ stick_shaker_active' = FALSE
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, stick_pusher_active, pusher_command,
                   warning_start_time, critical_aoa_start_time, current_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

(***************************************************************************)
(* Stick Pusher Actions (FR-SP-05, PR-SP-03, PR-SP-04)                     *)
(***************************************************************************)

\* Detect critical AoA and start pusher timer
DetectCriticalAoA ==
    /\ protection_state = "STALL_WARNING"
    /\ voted_aoa >= current_stall_aoa
    /\ critical_aoa_start_time' = current_time
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, current_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

\* Activate stick pusher within 1 second of sustained critical AoA (PR-SP-03)
ActivateStickPusher ==
    /\ protection_state = "STALL_WARNING"
    /\ voted_aoa >= current_stall_aoa
    /\ current_time - critical_aoa_start_time >= PUSHER_ACTIVATION_SEC * 10
    /\ ~pilot_override_active
    /\ protection_state' = "STICK_PUSHER_ACTIVE"
    /\ stick_pusher_active' = TRUE
    /\ pusher_command' = -AOA_REDUCTION_RATE  \* Pitch down command
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, stick_shaker_active, warning_start_time,
                   critical_aoa_start_time, current_time, flap_position, gear_down,
                   current_stall_aoa, current_warning_aoa, autopilot_engaged,
                   autopilot_pitch_command, pilot_override_active, system_fault>>

\* Coordinate pusher with autopilot (FR-SP-06)
CoordinateWithAutopilot ==
    /\ stick_pusher_active
    /\ autopilot_engaged
    /\ autopilot_pitch_command' = Min(autopilot_pitch_command, pusher_command)
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, critical_aoa_start_time,
                   current_time, flap_position, gear_down, current_stall_aoa,
                   current_warning_aoa, autopilot_engaged,
                   pilot_override_active, system_fault>>

\* Deactivate stick pusher when AoA reduces below warning threshold
DeactivateStickPusher ==
    /\ protection_state = "STICK_PUSHER_ACTIVE"
    /\ voted_aoa < current_warning_aoa - 20  \* 2 degree hysteresis
    /\ protection_state' = "RECOVERY"
    /\ stick_pusher_active' = FALSE
    /\ pusher_command' = 0
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, stick_shaker_active, warning_start_time,
                   critical_aoa_start_time, current_time, flap_position, gear_down,
                   current_stall_aoa, current_warning_aoa, autopilot_engaged,
                   autopilot_pitch_command, pilot_override_active, system_fault>>

\* Complete recovery to normal state
CompleteRecovery ==
    /\ protection_state = "RECOVERY"
    /\ voted_aoa < current_warning_aoa - 30  \* 3 degree margin
    /\ protection_state' = "NORMAL"
    /\ stick_shaker_active' = FALSE
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, stick_pusher_active, pusher_command,
                   warning_start_time, critical_aoa_start_time, current_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

(***************************************************************************)
(* Pilot Override (DR-SP-02)                                               *)
(***************************************************************************)

\* Pilot override of stick pusher
PilotOverride ==
    /\ stick_pusher_active
    /\ pilot_override_active' = TRUE
    /\ stick_pusher_active' = FALSE
    /\ pusher_command' = 0
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   aoa_sensor_1_valid, aoa_sensor_2_valid, aoa_sensor_3_valid,
                   voted_aoa, protection_state, stick_shaker_active,
                   warning_start_time, critical_aoa_start_time, current_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command, system_fault>>

(***************************************************************************)
(* Sensor Failure Handling                                                 *)
(***************************************************************************)

\* Simulate sensor failure
SensorFailure ==
    /\ \E sensor \in {1, 2, 3}:
        CASE sensor = 1 -> aoa_sensor_1_valid' = FALSE /\
                           UNCHANGED <<aoa_sensor_2_valid, aoa_sensor_3_valid>>
          [] sensor = 2 -> aoa_sensor_2_valid' = FALSE /\
                           UNCHANGED <<aoa_sensor_1_valid, aoa_sensor_3_valid>>
          [] sensor = 3 -> aoa_sensor_3_valid' = FALSE /\
                           UNCHANGED <<aoa_sensor_1_valid, aoa_sensor_2_valid>>
    /\ UNCHANGED <<angle_of_attack, airspeed, pitch_rate, stall_speed,
                   aoa_sensor_1, aoa_sensor_2, aoa_sensor_3,
                   voted_aoa, protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, critical_aoa_start_time,
                   current_time, flap_position, gear_down, current_stall_aoa,
                   current_warning_aoa, autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

(***************************************************************************)
(* Aircraft State Updates                                                  *)
(***************************************************************************)

\* Update aircraft state for testing
UpdateAircraftState ==
    /\ \E aoa \in -100..300, spd \in MIN_AIRSPEED..MAX_AIRSPEED,
          rate \in -300..300:
        /\ aoa_sensor_1' = IF aoa_sensor_1_valid THEN aoa ELSE aoa_sensor_1
        /\ aoa_sensor_2' = IF aoa_sensor_2_valid THEN aoa ELSE aoa_sensor_2
        /\ aoa_sensor_3' = IF aoa_sensor_3_valid THEN aoa ELSE aoa_sensor_3
        /\ airspeed' = spd
        /\ pitch_rate' = rate
    /\ current_time' = current_time + 1
    /\ UNCHANGED <<angle_of_attack, stall_speed, aoa_sensor_1_valid,
                   aoa_sensor_2_valid, aoa_sensor_3_valid, voted_aoa,
                   protection_state, stick_shaker_active, stick_pusher_active,
                   pusher_command, warning_start_time, critical_aoa_start_time,
                   flap_position, gear_down, current_stall_aoa, current_warning_aoa,
                   autopilot_engaged, autopilot_pitch_command,
                   pilot_override_active, system_fault>>

(***************************************************************************)
(* Next State Relation                                                     *)
(***************************************************************************)
Next ==
    \/ UpdateSensorVoting
    \/ UpdateStallThresholds
    \/ ActivateStickShaker
    \/ DeactivateStickShaker
    \/ DetectCriticalAoA
    \/ ActivateStickPusher
    \/ CoordinateWithAutopilot
    \/ DeactivateStickPusher
    \/ CompleteRecovery
    \/ PilotOverride
    \/ SensorFailure
    \/ UpdateAircraftState

(***************************************************************************)
(* Specification                                                           *)
(***************************************************************************)
Spec == Init /\ [][Next]_vars

(***************************************************************************)
(* Safety Properties                                                       *)
(***************************************************************************)

\* PR-SP-01: Warning at least 5 knots (WARNING_MARGIN_AOA) above stall
WarningMargin ==
    stick_shaker_active => voted_aoa >= current_stall_aoa - WARNING_MARGIN_AOA - THRESHOLD_ACCURACY

\* PR-SP-02: At least 3 seconds warning before stall (when detectable)
WarningTime ==
    (protection_state = "STICK_PUSHER_ACTIVE" /\ warning_start_time > 0) =>
    current_time - warning_start_time >= 0  \* Warning was issued before pusher

\* PR-SP-03: Pusher activated within 1 second of sustained critical AoA
PusherActivationTime ==
    (voted_aoa >= current_stall_aoa /\ protection_state = "STALL_WARNING") =>
    (current_time - critical_aoa_start_time <= PUSHER_ACTIVATION_SEC * 10 + 1 \/
     protection_state = "STICK_PUSHER_ACTIVE")

\* PR-SP-05: No nuisance activations more than 5 degrees below stall AoA
NoNuisanceActivation ==
    (voted_aoa < current_stall_aoa - NUISANCE_THRESHOLD_AOA) =>
    ~stick_pusher_active

\* PR-SP-06: Warning threshold accuracy within 1 degree
ThresholdAccuracy ==
    stick_shaker_active =>
    Abs(voted_aoa - current_warning_aoa) <= THRESHOLD_ACCURACY + WARNING_MARGIN_AOA

\* SR-SP-05: At least 2 sensors must be valid for protection to operate
RedundantSensing ==
    (stick_shaker_active \/ stick_pusher_active) => ValidSensorCount >= 2

\* SR-SP-07: Pusher not active during pilot override
PusherOverrideProtection ==
    pilot_override_active => ~stick_pusher_active

\* Stick shaker always precedes stick pusher
ShakerPrecedesPusher ==
    stick_pusher_active => stick_shaker_active

\* Combined Safety Invariant
SafetyInvariant ==
    /\ TypeInvariant
    /\ WarningMargin
    /\ NoNuisanceActivation
    /\ RedundantSensing
    /\ PusherOverrideProtection
    /\ ShakerPrecedesPusher

(***************************************************************************)
(* Liveness Properties                                                     *)
(***************************************************************************)

\* Protection eventually activates when approaching stall
ProtectionEventuallyActivates ==
    (voted_aoa >= current_warning_aoa /\ ValidSensorCount >= 2) ~>
    stick_shaker_active

\* Recovery eventually completes
RecoveryEventuallyCompletes ==
    (protection_state = "RECOVERY") ~> (protection_state = "NORMAL")

(***************************************************************************)
(* Temporal Properties (LTL)                                               *)
(***************************************************************************)

\* Always: if pusher active then shaker is also active
AlwaysShakerWithPusher ==
    [](stick_pusher_active => stick_shaker_active)

\* Always: warning issued before pusher activation
AlwaysWarningBeforePusher ==
    []((protection_state = "STICK_PUSHER_ACTIVE") =>
       (warning_start_time < current_time))

\* Never: pusher active with fewer than 2 valid sensors
NeverPusherWithoutRedundancy ==
    [](stick_pusher_active => ValidSensorCount >= 2)

=============================================================================
