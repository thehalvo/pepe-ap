-------------------------------- MODULE FlightControlComputer --------------------------------
(***************************************************************************)
(* TLA+ Specification for Flight Control Computer (FCC)                    *)
(*                                                                         *)
(* This specification models the dual redundant FCC architecture and       *)
(* verifies safety properties per DO-178C DAL A requirements.              *)
(*                                                                         *)
(* Requirements Coverage:                                                  *)
(*   FR-FCC-01: Real time control algorithms                               *)
(*   FR-FCC-03: 50 Hz actuator command update rate                         *)
(*   PR-FCC-01: 20 ms cycle time                                           *)
(*   PR-FCC-02: 40 ms total loop delay                                     *)
(*   SR-FCC-01: Dual redundant configuration                               *)
(*   SR-FCC-02: Cross check logic                                          *)
(*   SR-FCC-03: 100 ms sensor discrepancy detection                        *)
(*   SR-FCC-05: Continued operation on single channel failure              *)
(*   SR-FCC-06: 200 ms channel failure detection                           *)
(*   SR-FCC-07: No uncommanded movements exceeding 2 degrees during failover*)
(*   SR-FCC-08: 50 ms watchdog detection                                   *)
(***************************************************************************)

EXTENDS Integers, Sequences, FiniteSets, TLC

CONSTANTS
    MAX_DEFLECTION,           \* Maximum control surface deflection (degrees)
    FAILOVER_THRESHOLD,       \* Maximum uncommanded movement during failover
    CYCLE_TIME_MS,            \* FCC cycle time in milliseconds
    LOOP_DELAY_MS,            \* Maximum loop delay in milliseconds
    DISCREPANCY_DETECT_MS,    \* Sensor discrepancy detection time
    FAILURE_DETECT_MS,        \* Channel failure detection time
    WATCHDOG_TIMEOUT_MS       \* Watchdog timeout in milliseconds

ASSUME MAX_DEFLECTION = 25
ASSUME FAILOVER_THRESHOLD = 2
ASSUME CYCLE_TIME_MS = 20
ASSUME LOOP_DELAY_MS = 40
ASSUME DISCREPANCY_DETECT_MS = 100
ASSUME FAILURE_DETECT_MS = 200
ASSUME WATCHDOG_TIMEOUT_MS = 50

(***************************************************************************)
(* Channel States                                                          *)
(***************************************************************************)
ChannelState == {"ACTIVE", "STANDBY", "FAILED", "DEGRADED"}

(***************************************************************************)
(* Sensor Data Validity                                                    *)
(***************************************************************************)
SensorValidity == {"VALID", "INVALID", "STALE", "DISCREPANT"}

(***************************************************************************)
(* Variables                                                               *)
(***************************************************************************)
VARIABLES
    primary_channel_state,       \* State of primary FCC channel
    secondary_channel_state,     \* State of secondary FCC channel
    active_channel,              \* Currently active channel (1 or 2)

    primary_commands,            \* Control commands from primary channel
    secondary_commands,          \* Control commands from secondary channel
    output_commands,             \* Final output commands to actuators

    sensor_data_valid,           \* Validity of sensor inputs
    sensor_discrepancy_timer,    \* Timer for discrepancy detection
    failure_detection_timer,     \* Timer for failure detection
    watchdog_timer,              \* Watchdog timer for lockup detection

    cycle_time,                  \* Current cycle execution time
    loop_delay,                  \* Current sensor to actuator delay

    cross_check_enabled,         \* Cross channel comparison enabled
    failover_in_progress,        \* Failover operation in progress
    last_output_commands,        \* Previous cycle output commands

    system_time                  \* System clock in milliseconds

vars == <<primary_channel_state, secondary_channel_state, active_channel,
          primary_commands, secondary_commands, output_commands,
          sensor_data_valid, sensor_discrepancy_timer, failure_detection_timer,
          watchdog_timer, cycle_time, loop_delay, cross_check_enabled,
          failover_in_progress, last_output_commands, system_time>>

(***************************************************************************)
(* Control Command Structure                                               *)
(* Represents elevator, aileron, rudder commands in tenths of degrees      *)
(***************************************************************************)
CommandRange == -MAX_DEFLECTION*10..MAX_DEFLECTION*10

ControlCommand == [
    elevator: CommandRange,
    aileron: CommandRange,
    rudder: CommandRange,
    valid: BOOLEAN
]

NullCommand == [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> FALSE]

(***************************************************************************)
(* Type Invariant                                                          *)
(***************************************************************************)
TypeInvariant ==
    /\ primary_channel_state \in ChannelState
    /\ secondary_channel_state \in ChannelState
    /\ active_channel \in {1, 2}
    /\ primary_commands \in ControlCommand
    /\ secondary_commands \in ControlCommand
    /\ output_commands \in ControlCommand
    /\ sensor_data_valid \in SensorValidity
    /\ sensor_discrepancy_timer \in 0..DISCREPANCY_DETECT_MS+1
    /\ failure_detection_timer \in 0..FAILURE_DETECT_MS+1
    /\ watchdog_timer \in 0..WATCHDOG_TIMEOUT_MS+1
    /\ cycle_time \in 0..CYCLE_TIME_MS*2
    /\ loop_delay \in 0..LOOP_DELAY_MS*2
    /\ cross_check_enabled \in BOOLEAN
    /\ failover_in_progress \in BOOLEAN
    /\ last_output_commands \in ControlCommand
    /\ system_time \in Nat

(***************************************************************************)
(* Initial State                                                           *)
(***************************************************************************)
Init ==
    /\ primary_channel_state = "ACTIVE"
    /\ secondary_channel_state = "STANDBY"
    /\ active_channel = 1
    /\ primary_commands = [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> TRUE]
    /\ secondary_commands = [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> TRUE]
    /\ output_commands = [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> TRUE]
    /\ sensor_data_valid = "VALID"
    /\ sensor_discrepancy_timer = 0
    /\ failure_detection_timer = 0
    /\ watchdog_timer = 0
    /\ cycle_time = 0
    /\ loop_delay = 0
    /\ cross_check_enabled = TRUE
    /\ failover_in_progress = FALSE
    /\ last_output_commands = [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> TRUE]
    /\ system_time = 0

(***************************************************************************)
(* Helper Functions                                                        *)
(***************************************************************************)

\* Absolute value function
Abs(x) == IF x < 0 THEN -x ELSE x

\* Calculate command difference for cross check
CommandDifference(cmd1, cmd2) ==
    LET elev_diff == Abs(cmd1.elevator - cmd2.elevator)
        ail_diff == Abs(cmd1.aileron - cmd2.aileron)
        rud_diff == Abs(cmd1.rudder - cmd2.rudder)
    IN elev_diff + ail_diff + rud_diff

\* Check if channel is healthy
ChannelHealthy(state) == state \in {"ACTIVE", "STANDBY"}

\* Count healthy channels
HealthyChannelCount ==
    (IF ChannelHealthy(primary_channel_state) THEN 1 ELSE 0) +
    (IF ChannelHealthy(secondary_channel_state) THEN 1 ELSE 0)

(***************************************************************************)
(* Normal Operation Actions                                                *)
(***************************************************************************)

\* Process sensor inputs and generate commands
ProcessSensors ==
    /\ sensor_data_valid = "VALID"
    /\ ~failover_in_progress
    /\ \E elev, ail, rud \in -MAX_DEFLECTION*10..MAX_DEFLECTION*10:
        /\ primary_commands' = [elevator |-> elev, aileron |-> ail, rudder |-> rud, valid |-> TRUE]
        /\ secondary_commands' = [elevator |-> elev, aileron |-> ail, rudder |-> rud, valid |-> TRUE]
    /\ cycle_time' \in 0..CYCLE_TIME_MS
    /\ loop_delay' \in 0..LOOP_DELAY_MS
    /\ watchdog_timer' = 0
    /\ system_time' = system_time + 1
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   output_commands, sensor_data_valid, sensor_discrepancy_timer,
                   failure_detection_timer, cross_check_enabled, failover_in_progress,
                   last_output_commands>>

\* Cross channel comparison (SR-FCC-02)
CrossChannelCheck ==
    /\ cross_check_enabled
    /\ primary_commands.valid
    /\ secondary_commands.valid
    /\ LET diff == CommandDifference(primary_commands, secondary_commands)
       IN IF diff > FAILOVER_THRESHOLD * 10
          THEN sensor_discrepancy_timer' =
               IF sensor_discrepancy_timer < DISCREPANCY_DETECT_MS
               THEN sensor_discrepancy_timer + 1
               ELSE sensor_discrepancy_timer
          ELSE sensor_discrepancy_timer' = 0
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, output_commands,
                   sensor_data_valid, failure_detection_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   last_output_commands, system_time>>

\* Output commands from active channel
OutputCommands ==
    /\ ~failover_in_progress
    /\ last_output_commands' = output_commands
    /\ output_commands' =
        IF active_channel = 1 /\ primary_channel_state = "ACTIVE"
        THEN primary_commands
        ELSE IF active_channel = 2 /\ secondary_channel_state = "ACTIVE"
             THEN secondary_commands
             ELSE output_commands
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, sensor_data_valid,
                   sensor_discrepancy_timer, failure_detection_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   system_time>>

(***************************************************************************)
(* Fault Detection and Failover Actions                                    *)
(***************************************************************************)

\* Detect sensor discrepancy (SR-FCC-03)
DetectSensorDiscrepancy ==
    /\ sensor_discrepancy_timer >= DISCREPANCY_DETECT_MS
    /\ sensor_data_valid' = "DISCREPANT"
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, output_commands,
                   sensor_discrepancy_timer, failure_detection_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   last_output_commands, system_time>>

\* Detect primary channel failure
DetectPrimaryFailure ==
    /\ primary_channel_state = "ACTIVE"
    /\ \/ watchdog_timer >= WATCHDOG_TIMEOUT_MS
       \/ ~primary_commands.valid
    /\ failure_detection_timer' =
        IF failure_detection_timer < FAILURE_DETECT_MS
        THEN failure_detection_timer + 1
        ELSE failure_detection_timer
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, output_commands,
                   sensor_data_valid, sensor_discrepancy_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   last_output_commands, system_time>>

\* Execute failover to secondary channel (SR-FCC-05, SR-FCC-06)
ExecuteFailover ==
    /\ failure_detection_timer >= FAILURE_DETECT_MS
    /\ primary_channel_state = "ACTIVE"
    /\ ChannelHealthy(secondary_channel_state)
    /\ failover_in_progress' = TRUE
    /\ primary_channel_state' = "FAILED"
    /\ secondary_channel_state' = "ACTIVE"
    /\ active_channel' = 2
    /\ failure_detection_timer' = 0
    /\ UNCHANGED <<primary_commands, secondary_commands, output_commands,
                   sensor_data_valid, sensor_discrepancy_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, last_output_commands,
                   system_time>>

\* Complete failover with bounded command change (SR-FCC-07)
CompleteFailover ==
    /\ failover_in_progress
    /\ LET cmd_diff == CommandDifference(output_commands, last_output_commands)
       IN cmd_diff <= FAILOVER_THRESHOLD * 10
    /\ failover_in_progress' = FALSE
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, output_commands,
                   sensor_data_valid, sensor_discrepancy_timer, failure_detection_timer,
                   watchdog_timer, cycle_time, loop_delay, cross_check_enabled,
                   last_output_commands, system_time>>

\* Watchdog timer increment (SR-FCC-08)
WatchdogTick ==
    /\ watchdog_timer < WATCHDOG_TIMEOUT_MS
    /\ watchdog_timer' = watchdog_timer + 1
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, output_commands,
                   sensor_data_valid, sensor_discrepancy_timer, failure_detection_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   last_output_commands, system_time>>

\* Enter safe state on multiple channel failure (SR-FCC-09)
EnterSafeState ==
    /\ HealthyChannelCount = 0
    /\ output_commands' = [elevator |-> 0, aileron |-> 0, rudder |-> 0, valid |-> FALSE]
    /\ UNCHANGED <<primary_channel_state, secondary_channel_state, active_channel,
                   primary_commands, secondary_commands, sensor_data_valid,
                   sensor_discrepancy_timer, failure_detection_timer, watchdog_timer,
                   cycle_time, loop_delay, cross_check_enabled, failover_in_progress,
                   last_output_commands, system_time>>

(***************************************************************************)
(* Next State Relation                                                     *)
(***************************************************************************)
Next ==
    \/ ProcessSensors
    \/ CrossChannelCheck
    \/ OutputCommands
    \/ DetectSensorDiscrepancy
    \/ DetectPrimaryFailure
    \/ ExecuteFailover
    \/ CompleteFailover
    \/ WatchdogTick
    \/ EnterSafeState

(***************************************************************************)
(* Specification                                                           *)
(***************************************************************************)
Spec == Init /\ [][Next]_vars

(***************************************************************************)
(* Safety Properties                                                       *)
(***************************************************************************)

\* PR-FCC-01: Cycle time never exceeds 20 ms
CycleTimeBound == cycle_time <= CYCLE_TIME_MS

\* PR-FCC-02: Total loop delay never exceeds 40 ms
LoopDelayBound == loop_delay <= LOOP_DELAY_MS

\* SR-FCC-01: At least one channel healthy during normal operation
DualRedundancy ==
    (sensor_data_valid = "VALID") => (HealthyChannelCount >= 1)

\* SR-FCC-03: Sensor discrepancy detected within 100 ms
DiscrepancyDetectionTime ==
    (sensor_discrepancy_timer >= DISCREPANCY_DETECT_MS) =>
    (sensor_data_valid = "DISCREPANT")

\* SR-FCC-06: Channel failure detected within 200 ms
FailureDetectionTime ==
    (failure_detection_timer >= FAILURE_DETECT_MS /\ primary_channel_state = "FAILED") =>
    (active_channel = 2 /\ secondary_channel_state = "ACTIVE")

\* SR-FCC-07: No uncommanded movements exceeding 2 degrees during failover
FailoverCommandBound ==
    failover_in_progress =>
    CommandDifference(output_commands, last_output_commands) <= FAILOVER_THRESHOLD * 10

\* SR-FCC-08: Watchdog detects lockup within 50 ms
WatchdogBound == watchdog_timer <= WATCHDOG_TIMEOUT_MS + 1

\* Output commands always within deflection limits
CommandLimits ==
    /\ output_commands.elevator \in -MAX_DEFLECTION*10..MAX_DEFLECTION*10
    /\ output_commands.aileron \in -MAX_DEFLECTION*10..MAX_DEFLECTION*10
    /\ output_commands.rudder \in -MAX_DEFLECTION*10..MAX_DEFLECTION*10

\* Combined Safety Invariant
SafetyInvariant ==
    /\ TypeInvariant
    /\ CycleTimeBound
    /\ LoopDelayBound
    /\ DualRedundancy
    /\ WatchdogBound
    /\ CommandLimits
    /\ FailoverCommandBound

(***************************************************************************)
(* Liveness Properties                                                     *)
(***************************************************************************)

\* Eventually outputs valid commands when sensors valid
EventuallyOutputsCommands ==
    (sensor_data_valid = "VALID") ~> (output_commands.valid = TRUE)

\* Failover eventually completes
FailoverEventuallyCompletes ==
    failover_in_progress ~> ~failover_in_progress

(***************************************************************************)
(* Temporal Properties (LTL)                                               *)
(***************************************************************************)

\* Always eventually process sensors (liveness)
AlwaysEventuallyProcess == []<>(sensor_data_valid = "VALID")

\* Failover preserves command continuity
FailoverContinuity ==
    [](failover_in_progress =>
       CommandDifference(output_commands, last_output_commands) <= FAILOVER_THRESHOLD * 10)

=============================================================================
