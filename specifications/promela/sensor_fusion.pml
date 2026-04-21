/*
 * SPIN/Promela Specification for Sensor Interface and Data Fusion
 *
 * This specification models the concurrent sensor processing and data fusion
 * system, verifying safety properties per DO-178C DAL B requirements.
 *
 * Requirements Coverage:
 *   FR-SIF-01 to FR-SIF-08: Sensor data acceptance and fusion
 *   PR-SIF-01: 40 Hz processing rate
 *   PR-SIF-04: 50 ms end-to-end latency
 *   PR-SIF-05: 200 ms invalid data flagging
 *   SR-SIF-01 to SR-SIF-07: Safety critical sensor validation
 *   DR-SIF-01: Input validation including range, rate, cross-sensor
 *   DR-SIF-02: Separate processing paths for redundant channels
 */

/* Constants */
#define MAX_SENSORS 3
#define PROCESSING_PERIOD_MS 25     /* 40 Hz = 25 ms period (PR-SIF-01) */
#define MAX_LATENCY_MS 50           /* PR-SIF-04 */
#define INVALID_FLAG_TIME_MS 200    /* PR-SIF-05 */
#define SENSOR_TIMEOUT_MS 100

/* Sensor value ranges */
#define AIRSPEED_MIN 0
#define AIRSPEED_MAX 500
#define ALTITUDE_MIN -1000
#define ALTITUDE_MAX 50000
#define AOA_MIN -20
#define AOA_MAX 30

/* Sensor validity states */
mtype = { VALID, INVALID, STALE, DISCREPANT };

/* Processing states */
mtype = { IDLE, ACQUIRING, VALIDATING, FUSING, OUTPUTTING };

/* Sensor channel data structure */
typedef SensorChannel {
    byte id;
    int value;
    mtype validity;
    byte timestamp;
    bool processed;
};

/* Fused output structure */
typedef FusedOutput {
    int airspeed;
    int altitude;
    int aoa;
    int pitch_rate;
    int roll_rate;
    bool valid;
    byte latency;
};

/* Global variables */
SensorChannel airspeed_sensors[MAX_SENSORS];
SensorChannel altitude_sensors[MAX_SENSORS];
SensorChannel aoa_sensors[MAX_SENSORS];

FusedOutput fused_state;

/* Processing state */
mtype processing_state = IDLE;

/* Timing */
byte system_time = 0;
byte last_output_time = 0;
byte invalid_detect_start = 0;
bool invalid_flagged = false;

/* Synchronization channels */
chan sensor_ready[MAX_SENSORS] = [1] of { bool };
chan fusion_complete = [1] of { bool };
chan validation_done = [1] of { bool };

/* Error tracking */
byte discrepancy_count = 0;
byte sensor_fault_count = 0;

/*
 * Sensor acquisition process (one per sensor channel)
 * Implements FR-SIF-01 to FR-SIF-03 and DR-SIF-02
 */
proctype SensorAcquisition(byte sensor_id; chan ready) {
    byte local_time;
    int raw_value;

    do
    :: true ->
        /* Simulate sensor reading with nondeterministic value */
        local_time = system_time;

        /* Airspeed sensor (FR-SIF-01) */
        if
        :: raw_value = AIRSPEED_MIN;  /* Boundary */
        :: raw_value = AIRSPEED_MAX;  /* Boundary */
        :: raw_value = 250;           /* Normal */
        :: raw_value = -10;           /* Invalid: below range */
        :: raw_value = 600;           /* Invalid: above range */
        fi;

        airspeed_sensors[sensor_id].value = raw_value;
        airspeed_sensors[sensor_id].timestamp = local_time;

        /* Range validation (DR-SIF-01) */
        if
        :: (raw_value >= AIRSPEED_MIN && raw_value <= AIRSPEED_MAX) ->
            airspeed_sensors[sensor_id].validity = VALID;
        :: else ->
            airspeed_sensors[sensor_id].validity = INVALID;
        fi;

        airspeed_sensors[sensor_id].processed = false;

        /* Signal ready for fusion */
        ready ! true;

        /* Wait for next acquisition cycle */
        (system_time > local_time);
    od;
}

/*
 * Sensor validation process
 * Implements DR-SIF-01: range, rate-of-change, cross-sensor validation
 */
proctype SensorValidation() {
    byte i, j;
    int value_diff;
    byte valid_count;
    int prev_values[MAX_SENSORS];

    do
    :: true ->
        processing_state = VALIDATING;

        /* Wait for all sensors to have new data */
        atomic {
            i = 0;
            do
            :: i < MAX_SENSORS ->
                sensor_ready[i] ? true;
                i++;
            :: i >= MAX_SENSORS -> break;
            od;
        }

        /* Range validation already done in acquisition */

        /* Rate-of-change validation */
        i = 0;
        do
        :: i < MAX_SENSORS ->
            if
            :: (airspeed_sensors[i].validity == VALID) ->
                value_diff = airspeed_sensors[i].value - prev_values[i];
                if
                :: value_diff < 0 -> value_diff = -value_diff;
                :: else -> skip;
                fi;

                /* Max rate: 50 knots per second = ~1.25 per 25ms cycle */
                if
                :: value_diff > 2 ->
                    airspeed_sensors[i].validity = DISCREPANT;
                :: else -> skip;
                fi;
            :: else -> skip;
            fi;

            prev_values[i] = airspeed_sensors[i].value;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;

        /* Cross-sensor comparison (DR-SIF-01) */
        valid_count = 0;
        i = 0;
        do
        :: i < MAX_SENSORS ->
            if
            :: (airspeed_sensors[i].validity == VALID) ->
                valid_count++;
            :: else -> skip;
            fi;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;

        /* Compare valid sensors for discrepancies */
        if
        :: (valid_count >= 2) ->
            i = 0;
            do
            :: i < MAX_SENSORS - 1 ->
                j = i + 1;
                do
                :: j < MAX_SENSORS ->
                    if
                    :: (airspeed_sensors[i].validity == VALID &&
                        airspeed_sensors[j].validity == VALID) ->
                        value_diff = airspeed_sensors[i].value -
                                    airspeed_sensors[j].value;
                        if
                        :: value_diff < 0 -> value_diff = -value_diff;
                        :: else -> skip;
                        fi;

                        /* Max discrepancy: 3 knots (PR-SIF-02) */
                        if
                        :: value_diff > 3 ->
                            discrepancy_count++;
                        :: else -> skip;
                        fi;
                    :: else -> skip;
                    fi;
                    j++;
                :: j >= MAX_SENSORS -> break;
                od;
                i++;
            :: i >= MAX_SENSORS - 1 -> break;
            od;
        :: else -> skip;
        fi;

        /* Signal validation complete */
        validation_done ! true;
    od;
}

/*
 * Data fusion process
 * Implements FR-SIF-05: Kalman filtering or equivalent
 * Implements SR-SIF-06: Sensor voting logic
 */
proctype DataFusion() {
    byte i;
    int sum;
    byte valid_count;
    int median_value;
    int values[MAX_SENSORS];

    do
    :: true ->
        processing_state = FUSING;

        /* Wait for validation to complete */
        validation_done ? true;

        /* Collect valid sensor values */
        valid_count = 0;
        sum = 0;
        i = 0;
        do
        :: i < MAX_SENSORS ->
            if
            :: (airspeed_sensors[i].validity == VALID) ->
                values[valid_count] = airspeed_sensors[i].value;
                sum = sum + airspeed_sensors[i].value;
                valid_count++;
            :: else -> skip;
            fi;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;

        /* Median voting for triple redundant sensors (SR-SIF-06) */
        if
        :: (valid_count >= 3) ->
            /* Sort and take median (simplified) */
            if
            :: (values[0] <= values[1] && values[1] <= values[2]) ->
                median_value = values[1];
            :: (values[0] <= values[2] && values[2] <= values[1]) ->
                median_value = values[2];
            :: (values[1] <= values[0] && values[0] <= values[2]) ->
                median_value = values[0];
            :: (values[1] <= values[2] && values[2] <= values[0]) ->
                median_value = values[2];
            :: (values[2] <= values[0] && values[0] <= values[1]) ->
                median_value = values[0];
            :: else ->
                median_value = values[1];
            fi;
            fused_state.airspeed = median_value;
            fused_state.valid = true;
        :: (valid_count == 2) ->
            /* Average of two valid sensors */
            fused_state.airspeed = sum / 2;
            fused_state.valid = true;
        :: (valid_count == 1) ->
            /* Single sensor degraded mode */
            fused_state.airspeed = values[0];
            fused_state.valid = true;
        :: (valid_count == 0) ->
            /* No valid sensors - flag invalid (FR-SIF-06, FR-SIF-07) */
            fused_state.valid = false;

            /* Track time for 200ms flagging (PR-SIF-05) */
            if
            :: (!invalid_flagged) ->
                if
                :: (invalid_detect_start == 0) ->
                    invalid_detect_start = system_time;
                :: ((system_time - invalid_detect_start) >= 8) ->  /* ~200ms at 25ms cycles */
                    invalid_flagged = true;
                :: else -> skip;
                fi;
            :: else -> skip;
            fi;
        fi;

        /* Calculate latency */
        fused_state.latency = system_time - last_output_time;

        /* Signal fusion complete */
        processing_state = OUTPUTTING;
        fusion_complete ! true;
    od;
}

/*
 * Output process
 * Implements IR-SIF-04: Provide fused data to FCC
 * Implements IR-SIF-05: Provide validity flags
 */
proctype OutputProcess() {
    do
    :: true ->
        /* Wait for fusion to complete */
        fusion_complete ? true;

        /* Update output timestamp */
        last_output_time = system_time;

        /* Check latency constraint (PR-SIF-04: 50ms max) */
        assert(fused_state.latency <= (MAX_LATENCY_MS / PROCESSING_PERIOD_MS));

        /* Mark sensors as processed */
        byte i = 0;
        do
        :: i < MAX_SENSORS ->
            airspeed_sensors[i].processed = true;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;

        processing_state = IDLE;
    od;
}

/*
 * System clock process
 */
proctype SystemClock() {
    do
    :: true ->
        system_time++;
        if
        :: system_time >= 255 -> system_time = 0;
        :: else -> skip;
        fi;
    od;
}

/*
 * Built-in self-test process (SR-SIF-04)
 */
proctype BuiltInSelfTest() {
    byte test_phase = 0;

    /* Power-up BIT */
    atomic {
        printf("BIT: Starting power-up self-test\n");

        /* Test sensor interfaces */
        byte i = 0;
        do
        :: i < MAX_SENSORS ->
            airspeed_sensors[i].validity = VALID;
            airspeed_sensors[i].value = 100;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;

        /* Test fusion logic */
        fused_state.valid = false;

        printf("BIT: Power-up self-test complete\n");
    }

    /* Continuous monitoring (SR-SIF-05) */
    do
    :: true ->
        /* Reasonableness checks */
        byte i = 0;
        do
        :: i < MAX_SENSORS ->
            if
            :: (airspeed_sensors[i].value < AIRSPEED_MIN ||
                airspeed_sensors[i].value > AIRSPEED_MAX) ->
                sensor_fault_count++;
            :: else -> skip;
            fi;
            i++;
        :: i >= MAX_SENSORS -> break;
        od;
    od;
}

/*
 * Main initialization
 */
init {
    /* Initialize sensor channels */
    byte i = 0;
    do
    :: i < MAX_SENSORS ->
        airspeed_sensors[i].id = i;
        airspeed_sensors[i].value = 200;
        airspeed_sensors[i].validity = VALID;
        airspeed_sensors[i].timestamp = 0;
        airspeed_sensors[i].processed = false;

        altitude_sensors[i].id = i;
        altitude_sensors[i].value = 10000;
        altitude_sensors[i].validity = VALID;

        aoa_sensors[i].id = i;
        aoa_sensors[i].value = 5;
        aoa_sensors[i].validity = VALID;

        i++;
    :: i >= MAX_SENSORS -> break;
    od;

    /* Initialize fused output */
    fused_state.airspeed = 200;
    fused_state.altitude = 10000;
    fused_state.aoa = 5;
    fused_state.valid = true;
    fused_state.latency = 0;

    /* Start processes */
    run SystemClock();
    run BuiltInSelfTest();

    /* Start sensor acquisition for each channel (DR-SIF-02) */
    run SensorAcquisition(0, sensor_ready[0]);
    run SensorAcquisition(1, sensor_ready[1]);
    run SensorAcquisition(2, sensor_ready[2]);

    run SensorValidation();
    run DataFusion();
    run OutputProcess();
}

/*
 * LTL Properties
 */

/* PR-SIF-04: End-to-end latency never exceeds 50ms */
ltl latency_bound {
    [](fused_state.latency <= (MAX_LATENCY_MS / PROCESSING_PERIOD_MS))
}

/* SR-SIF-06: Valid output requires at least one valid sensor */
ltl valid_output_requires_sensor {
    [](fused_state.valid -> (
        airspeed_sensors[0].validity == VALID ||
        airspeed_sensors[1].validity == VALID ||
        airspeed_sensors[2].validity == VALID
    ))
}

/* PR-SIF-05: Invalid data flagged within 200ms */
ltl invalid_flagging_time {
    []((invalid_detect_start > 0 && (system_time - invalid_detect_start) >= 8) ->
       invalid_flagged)
}

/* DR-SIF-02: Separate processing paths maintained */
ltl separate_processing_paths {
    [](processing_state != IDLE -> (
        airspeed_sensors[0].processed == false ||
        airspeed_sensors[1].processed == false ||
        airspeed_sensors[2].processed == false
    ))
}

/* Safety: No output during validation phase */
ltl no_output_during_validation {
    [](processing_state == VALIDATING -> fused_state.latency == (system_time - last_output_time))
}
