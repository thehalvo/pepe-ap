// PRISM Probabilistic Model Checking Specification
// Stall Protection System Reliability Analysis
//
// This specification models the stall protection system with probabilistic
// sensor failures and verifies reliability properties per DO-178C DAL A.
//
// Requirements Coverage:
//   SR-SP-01: DAL A assignment (probabilistic verification)
//   SR-SP-05: Redundant AoA sensing
//   SR-SP-06: Failure detection and annunciation
//   SR-SP-07: Prevention of inadvertent activation
//   PR-SP-01: Warning margin (5 knots/equivalent AoA)
//   PR-SP-02: Warning time (3 seconds before stall)
//   PR-SP-05: No nuisance activations (5 deg below stall)

ctmc  // Continuous Time Markov Chain

// Time constants (rates per hour, converted to per-second for precision)
const double SENSOR_FAILURE_RATE = 1e-6;     // Per flight hour
const double SENSOR_RECOVERY_RATE = 0.0;     // No automatic recovery
const double AOA_INCREASE_RATE = 0.5;        // AoA increases per second when climbing
const double AOA_DECREASE_RATE = 1.0;        // Recovery rate
const double REACTION_TIME = 1.0;            // Pilot/system reaction time (seconds)

// AoA thresholds (in tenths of degrees for integer precision)
const int STALL_AOA = 150;                   // 15.0 degrees
const int WARNING_AOA = 120;                 // 12.0 degrees (3 deg margin)
const int NUISANCE_THRESHOLD = 100;          // 10.0 degrees (5 deg below stall)
const int NORMAL_AOA = 50;                   // 5.0 degrees (cruise)
const int MAX_AOA = 200;                     // 20.0 degrees (beyond stall)

// System configuration
const int NUM_SENSORS = 3;                   // Triple redundant AoA sensors
const int MIN_VALID_SENSORS = 2;             // Minimum for valid operation

// Module for AoA Sensor 1
module Sensor1
    s1_valid : bool init true;               // Sensor validity
    s1_value : [0..MAX_AOA] init NORMAL_AOA; // Sensor reading

    // Sensor failure (exponential distribution)
    [fail1] s1_valid -> SENSOR_FAILURE_RATE : (s1_valid' = false);

    // Sensor value follows aircraft state when valid
    [aoa_increase] s1_valid & aoa < MAX_AOA ->
        AOA_INCREASE_RATE : (s1_value' = min(s1_value + 10, MAX_AOA));
    [aoa_decrease] s1_valid & aoa > 0 ->
        AOA_DECREASE_RATE : (s1_value' = max(s1_value - 10, 0));

    // Sensor becomes stuck on failure
    [fail1] !s1_valid -> 0 : true;  // No further transitions when failed
endmodule

// Module for AoA Sensor 2 (clone of Sensor1 with renamed variables)
module Sensor2 = Sensor1 [s1_valid=s2_valid, s1_value=s2_value, fail1=fail2]
endmodule

// Module for AoA Sensor 3 (clone of Sensor1 with renamed variables)
module Sensor3 = Sensor1 [s1_valid=s3_valid, s1_value=s3_value, fail1=fail3]
endmodule

// Module for Aircraft AoA State
module AircraftAoA
    aoa : [0..MAX_AOA] init NORMAL_AOA;      // True aircraft AoA
    flight_phase : [0..3] init 0;            // 0=cruise, 1=climbing, 2=approach_stall, 3=stalled

    // Normal flight
    [aoa_increase] flight_phase = 0 & aoa < WARNING_AOA ->
        0.1 : (aoa' = min(aoa + 5, MAX_AOA)) & (flight_phase' = 0);

    // Approaching stall
    [aoa_increase] flight_phase = 0 & aoa >= WARNING_AOA & aoa < STALL_AOA ->
        0.2 : (aoa' = min(aoa + 5, MAX_AOA)) & (flight_phase' = 2);

    // Enter stall
    [aoa_increase] flight_phase = 2 & aoa >= STALL_AOA ->
        0.1 : (aoa' = min(aoa + 5, MAX_AOA)) & (flight_phase' = 3);

    // Recovery from approach to stall
    [aoa_decrease] flight_phase = 2 & aoa > NORMAL_AOA ->
        0.5 : (aoa' = max(aoa - 10, 0)) & (flight_phase' = (aoa < WARNING_AOA - 20 ? 0 : 2));

    // Recovery from stall
    [aoa_decrease] flight_phase = 3 & aoa > NORMAL_AOA ->
        0.3 : (aoa' = max(aoa - 15, 0)) & (flight_phase' = (aoa < STALL_AOA ? 2 : 3));

    // Natural AoA variation in cruise
    [aoa_decrease] flight_phase = 0 & aoa > NORMAL_AOA ->
        0.3 : (aoa' = max(aoa - 5, 0)) & (flight_phase' = 0);
endmodule

// Module for Stall Protection Logic
module StallProtection
    sp_state : [0..4] init 0;                // 0=normal, 1=caution, 2=warning, 3=pusher_active, 4=recovery
    stick_shaker : bool init false;          // Stick shaker active
    stick_pusher : bool init false;          // Stick pusher active
    warning_issued : bool init false;        // Warning has been issued
    time_since_warning : [0..100] init 0;    // Time counter since warning

    // Transition to caution (approaching warning threshold)
    [caution] sp_state = 0 & valid_sensors >= MIN_VALID_SENSORS & voted_aoa >= WARNING_AOA - 20 ->
        1.0 : (sp_state' = 1);

    // Transition to warning and activate stick shaker (FR-SP-04)
    [warning] sp_state = 1 & valid_sensors >= MIN_VALID_SENSORS & voted_aoa >= WARNING_AOA ->
        1.0 : (sp_state' = 2) & (stick_shaker' = true) & (warning_issued' = true) & (time_since_warning' = 0);

    // Increment time since warning
    [tick] sp_state = 2 & time_since_warning < 100 ->
        1.0 : (time_since_warning' = time_since_warning + 1);

    // Transition to stick pusher active (FR-SP-05, PR-SP-03)
    [pusher] sp_state = 2 & valid_sensors >= MIN_VALID_SENSORS & voted_aoa >= STALL_AOA ->
        1.0 : (sp_state' = 3) & (stick_pusher' = true);

    // Recovery from warning
    [recover_warning] sp_state = 2 & voted_aoa < WARNING_AOA - 20 ->
        0.5 : (sp_state' = 4) & (stick_shaker' = false);

    // Recovery from pusher active
    [recover_pusher] sp_state = 3 & voted_aoa < WARNING_AOA - 20 ->
        0.3 : (sp_state' = 4) & (stick_pusher' = false) & (stick_shaker' = false);

    // Return to normal from recovery
    [normal] sp_state = 4 & voted_aoa < WARNING_AOA - 30 ->
        0.5 : (sp_state' = 0) & (warning_issued' = false) & (time_since_warning' = 0);

    // No activation when insufficient sensors
    [insufficient_sensors] valid_sensors < MIN_VALID_SENSORS ->
        0.1 : (sp_state' = 0) & (stick_shaker' = false) & (stick_pusher' = false);
endmodule

// Module for Failure Annunciation (SR-SP-06)
module FailureAnnunciation
    announced : bool init false;
    failure_detected : bool init false;

    // Detect sensor failure
    [detect_failure] !failure_detected & valid_sensors < NUM_SENSORS ->
        1.0 : (failure_detected' = true);

    // Annunciate failure within required time
    [annunciate] failure_detected & !announced ->
        2.0 : (announced' = true);  // Rate corresponds to < 500ms
endmodule

// Formulas for derived values

// Count valid sensors
formula valid_sensors = (s1_valid ? 1 : 0) + (s2_valid ? 1 : 0) + (s3_valid ? 1 : 0);

// Median voting for triple redundant sensors (SR-SP-05)
// Simplified: average of valid sensors
formula voted_aoa = (valid_sensors >= 2) ?
    ((s1_valid ? s1_value : 0) + (s2_valid ? s2_value : 0) + (s3_valid ? s3_value : 0)) / valid_sensors :
    NORMAL_AOA;  // Default to safe value if insufficient sensors

// Protection active flag
formula protection_active = stick_shaker | stick_pusher;

// Nuisance activation condition (PR-SP-05)
formula nuisance_condition = stick_pusher & (aoa < STALL_AOA - 50);

// Warning margin satisfied (PR-SP-01)
formula warning_margin_satisfied = !stick_shaker | (voted_aoa >= WARNING_AOA);

// Adequate warning time (PR-SP-02)
formula adequate_warning = stick_pusher -> (warning_issued & time_since_warning >= 30);


// Rewards for analysis

// Reward: Time spent in stalled condition
rewards "stall_time"
    flight_phase = 3 : 1;
endrewards

// Reward: Time with protection active
rewards "protection_time"
    protection_active : 1;
endrewards

// Reward: Nuisance activations
rewards "nuisance_count"
    nuisance_condition : 1;
endrewards

// Reward: Time with degraded sensors
rewards "degraded_sensor_time"
    valid_sensors < NUM_SENSORS : 1;
endrewards


// Properties to verify

// SR-SP-05: Probability of having at least 2 valid sensors
// (Redundant sensing requirement)
// P=? [ G valid_sensors >= MIN_VALID_SENSORS ]

// SR-SP-06: Probability of annunciating failure within time bound
// P>=0.99 [ failure_detected -> (P>=0.99 [ F<=0.5 announced ]) ]

// SR-SP-07: Probability of no inadvertent activation
// (No pusher when more than 5 degrees below stall)
// P>=0.999 [ G !nuisance_condition ]

// PR-SP-01: Warning margin always maintained
// P>=0.999 [ G warning_margin_satisfied ]

// PR-SP-02: Adequate warning time before pusher
// P>=0.99 [ G adequate_warning ]

// DAL A reliability: Probability of correct operation
// P>=0.999999 [ G (protection_active -> (voted_aoa >= WARNING_AOA | valid_sensors < MIN_VALID_SENSORS)) ]

// Steady state probability of being in each state
// S=? [ sp_state = 0 ]  // Normal
// S=? [ sp_state = 2 ]  // Warning
// S=? [ sp_state = 3 ]  // Pusher active

// Expected time to recovery from stall
// R{"stall_time"}=? [ F flight_phase = 0 ]

// Expected nuisance activations over mission time
// R{"nuisance_count"}=? [ C<=3600 ]  // Over 1 hour

label "stalled" = flight_phase = 3;
label "warning_active" = sp_state = 2;
label "pusher_active" = sp_state = 3;
label "protection_active" = protection_active;
label "sensor_degraded" = valid_sensors < NUM_SENSORS;
label "all_sensors_failed" = valid_sensors = 0;
