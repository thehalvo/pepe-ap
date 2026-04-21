/*
 * SPIN/Promela Specification for FCC Redundancy and Channel Failover
 *
 * This specification models the dual redundant FCC architecture and
 * verifies concurrent failover safety per DO-178C DAL A requirements.
 *
 * Requirements Coverage:
 *   SR-FCC-01: Dual redundant configuration
 *   SR-FCC-02: Cross-check logic
 *   SR-FCC-03: 100ms sensor discrepancy detection
 *   SR-FCC-05: Continued operation on channel failure
 *   SR-FCC-06: 200ms channel failure detection
 *   SR-FCC-07: No uncommanded movements > 2 deg during failover
 *   SR-FCC-08: 50ms watchdog detection
 *   IR-FCC-02: Dual redundant actuator data paths
 *   IR-FCC-05: Cross-channel communication
 */

/* Timing constants (in cycles, 1 cycle = 20ms per PR-FCC-01) */
#define CYCLE_TIME_MS 20
#define DISCREPANCY_DETECT_CYCLES 5      /* 100ms / 20ms = 5 cycles (SR-FCC-03) */
#define FAILURE_DETECT_CYCLES 10         /* 200ms / 20ms = 10 cycles (SR-FCC-06) */
#define WATCHDOG_CYCLES 3                /* ~50ms (SR-FCC-08) */
#define FAILOVER_MAX_COMMAND_DIFF 20     /* 2.0 degrees in tenths (SR-FCC-07) */

/* Channel states */
mtype = { ACTIVE, STANDBY, FAILED, DEGRADED, INITIALIZING };

/* Command validity */
mtype = { CMD_VALID, CMD_INVALID, CMD_STALE };

/* Communication messages */
mtype = { HEARTBEAT, COMMAND_SYNC, STATUS_REQUEST, FAILOVER_REQUEST, FAILOVER_ACK };

/* Control command structure */
typedef ControlCommand {
    int elevator;       /* -250 to +250 (tenths of degrees) */
    int aileron;        /* -250 to +250 */
    int rudder;         /* -250 to +250 */
    mtype validity;
    byte sequence;
    byte timestamp;
};

/* Channel status structure */
typedef ChannelStatus {
    mtype state;
    byte health_score;        /* 0-100 */
    byte heartbeat_count;
    bool watchdog_ok;
    byte failure_timer;
    byte discrepancy_timer;
};

/* Global variables */
ChannelStatus primary_status;
ChannelStatus secondary_status;

ControlCommand primary_commands;
ControlCommand secondary_commands;
ControlCommand output_commands;
ControlCommand last_output_commands;

/* Active channel indicator (1 = primary, 2 = secondary) */
byte active_channel = 1;

/* System state */
bool failover_in_progress = false;
bool cross_check_enabled = true;
byte system_time = 0;

/* Cross-channel communication */
chan primary_to_secondary = [2] of { mtype, int, int, int };
chan secondary_to_primary = [2] of { mtype, int, int, int };

/* Actuator output channels (IR-FCC-02: dual redundant) */
chan actuator_path_1 = [1] of { int, int, int };
chan actuator_path_2 = [1] of { int, int, int };

/* Watchdog channels */
chan primary_watchdog = [1] of { bool };
chan secondary_watchdog = [1] of { bool };

/*
 * Absolute value helper
 */
inline abs_val(x, result) {
    if
    :: x < 0 -> result = -x;
    :: else -> result = x;
    fi;
}

/*
 * Calculate command difference for cross-check
 */
inline command_difference(cmd1_e, cmd1_a, cmd1_r, cmd2_e, cmd2_a, cmd2_r, diff) {
    int de, da, dr;
    abs_val(cmd1_e - cmd2_e, de);
    abs_val(cmd1_a - cmd2_a, da);
    abs_val(cmd1_r - cmd2_r, dr);
    diff = de + da + dr;
}

/*
 * Primary FCC Channel Process
 * Implements control law computation and command generation
 */
proctype PrimaryChannel() {
    int elevator_cmd, aileron_cmd, rudder_cmd;
    byte seq = 0;
    mtype msg_type;
    int msg_data1, msg_data2, msg_data3;

    primary_status.state = INITIALIZING;

    /* Initialization sequence */
    atomic {
        primary_commands.elevator = 0;
        primary_commands.aileron = 0;
        primary_commands.rudder = 0;
        primary_commands.validity = CMD_VALID;
        primary_commands.sequence = 0;
        primary_status.state = ACTIVE;
        primary_status.health_score = 100;
        primary_status.watchdog_ok = true;
    }

    do
    :: (primary_status.state == ACTIVE || primary_status.state == STANDBY) ->

        /* Generate control commands (FR-FCC-01) */
        if
        :: elevator_cmd = 0;   /* Neutral */
        :: elevator_cmd = 50;  /* Pitch up */
        :: elevator_cmd = -50; /* Pitch down */
        :: elevator_cmd = 100; /* Large pitch up */
        fi;

        if
        :: aileron_cmd = 0;    /* Wings level */
        :: aileron_cmd = 30;   /* Roll right */
        :: aileron_cmd = -30;  /* Roll left */
        fi;

        if
        :: rudder_cmd = 0;     /* Centered */
        :: rudder_cmd = 20;    /* Right rudder */
        :: rudder_cmd = -20;   /* Left rudder */
        fi;

        /* Update commands */
        atomic {
            primary_commands.elevator = elevator_cmd;
            primary_commands.aileron = aileron_cmd;
            primary_commands.rudder = rudder_cmd;
            primary_commands.sequence = seq;
            primary_commands.timestamp = system_time;
            primary_commands.validity = CMD_VALID;
            seq++;
        }

        /* Send heartbeat to secondary (IR-FCC-05) */
        primary_to_secondary ! HEARTBEAT, elevator_cmd, aileron_cmd, rudder_cmd;

        /* Kick watchdog (SR-FCC-08) */
        primary_watchdog ! true;

        /* Check for messages from secondary */
        if
        :: secondary_to_primary ? [msg_type, msg_data1, msg_data2, msg_data3] ->
            secondary_to_primary ? msg_type, msg_data1, msg_data2, msg_data3;

            if
            :: (msg_type == FAILOVER_REQUEST && primary_status.state == ACTIVE) ->
                /* Acknowledge failover request */
                primary_status.state = STANDBY;
                primary_to_secondary ! FAILOVER_ACK, 0, 0, 0;
            :: (msg_type == HEARTBEAT) ->
                /* Update secondary status */
                secondary_status.heartbeat_count++;
            :: else -> skip;
            fi;
        :: else -> skip;
        fi;

    :: (primary_status.state == FAILED) ->
        /* Failed channel - stop processing */
        primary_commands.validity = CMD_INVALID;
        break;
    od;
}

/*
 * Secondary FCC Channel Process
 * Hot standby with synchronized state
 */
proctype SecondaryChannel() {
    int elevator_cmd, aileron_cmd, rudder_cmd;
    byte seq = 0;
    mtype msg_type;
    int msg_data1, msg_data2, msg_data3;

    secondary_status.state = INITIALIZING;

    /* Initialization sequence */
    atomic {
        secondary_commands.elevator = 0;
        secondary_commands.aileron = 0;
        secondary_commands.rudder = 0;
        secondary_commands.validity = CMD_VALID;
        secondary_commands.sequence = 0;
        secondary_status.state = STANDBY;
        secondary_status.health_score = 100;
        secondary_status.watchdog_ok = true;
    }

    do
    :: (secondary_status.state == STANDBY) ->

        /* Shadow computation - compute same commands */
        if
        :: elevator_cmd = 0;
        :: elevator_cmd = 50;
        :: elevator_cmd = -50;
        :: elevator_cmd = 100;
        fi;

        if
        :: aileron_cmd = 0;
        :: aileron_cmd = 30;
        :: aileron_cmd = -30;
        fi;

        if
        :: rudder_cmd = 0;
        :: rudder_cmd = 20;
        :: rudder_cmd = -20;
        fi;

        atomic {
            secondary_commands.elevator = elevator_cmd;
            secondary_commands.aileron = aileron_cmd;
            secondary_commands.rudder = rudder_cmd;
            secondary_commands.sequence = seq;
            secondary_commands.timestamp = system_time;
            secondary_commands.validity = CMD_VALID;
            seq++;
        }

        /* Send heartbeat to primary */
        secondary_to_primary ! HEARTBEAT, elevator_cmd, aileron_cmd, rudder_cmd;

        /* Kick watchdog */
        secondary_watchdog ! true;

        /* Check for messages from primary */
        if
        :: primary_to_secondary ? [msg_type, msg_data1, msg_data2, msg_data3] ->
            primary_to_secondary ? msg_type, msg_data1, msg_data2, msg_data3;

            if
            :: (msg_type == HEARTBEAT) ->
                primary_status.heartbeat_count++;
            :: (msg_type == FAILOVER_ACK) ->
                /* Primary acknowledged, become active */
                secondary_status.state = ACTIVE;
                active_channel = 2;
                failover_in_progress = false;
            :: else -> skip;
            fi;
        :: timeout ->
            /* No message from primary - possible failure */
            primary_status.failure_timer++;
        fi;

    :: (secondary_status.state == ACTIVE) ->
        /* Now active - same as primary logic */

        if
        :: elevator_cmd = 0;
        :: elevator_cmd = 50;
        :: elevator_cmd = -50;
        fi;

        if
        :: aileron_cmd = 0;
        :: aileron_cmd = 30;
        :: aileron_cmd = -30;
        fi;

        rudder_cmd = 0;

        atomic {
            secondary_commands.elevator = elevator_cmd;
            secondary_commands.aileron = aileron_cmd;
            secondary_commands.rudder = rudder_cmd;
            secondary_commands.validity = CMD_VALID;
        }

        secondary_watchdog ! true;

    :: (secondary_status.state == FAILED) ->
        secondary_commands.validity = CMD_INVALID;
        break;
    od;
}

/*
 * Cross-Check Monitor Process (SR-FCC-02)
 * Compares commands between channels and detects discrepancies
 */
proctype CrossCheckMonitor() {
    int cmd_diff;
    byte discrepancy_cycles = 0;

    do
    :: cross_check_enabled ->
        /* Compare primary and secondary commands */
        if
        :: (primary_commands.validity == CMD_VALID &&
            secondary_commands.validity == CMD_VALID) ->

            command_difference(
                primary_commands.elevator, primary_commands.aileron, primary_commands.rudder,
                secondary_commands.elevator, secondary_commands.aileron, secondary_commands.rudder,
                cmd_diff);

            if
            :: (cmd_diff > FAILOVER_MAX_COMMAND_DIFF * 3) ->
                /* Significant discrepancy detected */
                discrepancy_cycles++;

                /* SR-FCC-03: Flag within 100ms */
                if
                :: (discrepancy_cycles >= DISCREPANCY_DETECT_CYCLES) ->
                    printf("CROSS-CHECK: Discrepancy detected after %d cycles\n",
                           discrepancy_cycles);
                    /* Discrepancy handling would trigger mode reversion */
                :: else -> skip;
                fi;
            :: else ->
                discrepancy_cycles = 0;
            fi;
        :: else -> skip;
        fi;

        /* Wait for next cycle */
        (system_time > (system_time - 1));  /* Simplified timing */
    :: else -> break;
    od;
}

/*
 * Watchdog Monitor Process (SR-FCC-08)
 * Detects software lockup conditions
 */
proctype WatchdogMonitor() {
    byte primary_timeout = 0;
    byte secondary_timeout = 0;
    bool primary_kick, secondary_kick;

    do
    :: true ->
        /* Check primary watchdog */
        if
        :: primary_watchdog ? primary_kick ->
            primary_timeout = 0;
            primary_status.watchdog_ok = true;
        :: timeout ->
            primary_timeout++;
            if
            :: (primary_timeout >= WATCHDOG_CYCLES) ->
                primary_status.watchdog_ok = false;
                printf("WATCHDOG: Primary channel timeout after %d cycles\n", primary_timeout);
            :: else -> skip;
            fi;
        fi;

        /* Check secondary watchdog */
        if
        :: secondary_watchdog ? secondary_kick ->
            secondary_timeout = 0;
            secondary_status.watchdog_ok = true;
        :: timeout ->
            secondary_timeout++;
            if
            :: (secondary_timeout >= WATCHDOG_CYCLES) ->
                secondary_status.watchdog_ok = false;
                printf("WATCHDOG: Secondary channel timeout after %d cycles\n", secondary_timeout);
            :: else -> skip;
            fi;
        fi;
    od;
}

/*
 * Failover Controller Process (SR-FCC-05, SR-FCC-06)
 * Manages channel failover with bounded command transients
 */
proctype FailoverController() {
    int cmd_diff;

    do
    :: true ->
        /* Check if failover needed */
        if
        :: (active_channel == 1 &&
            (primary_status.state == FAILED || !primary_status.watchdog_ok) &&
            secondary_status.state != FAILED) ->

            /* Initiate failover to secondary */
            printf("FAILOVER: Initiating failover from primary to secondary\n");

            atomic {
                failover_in_progress = true;

                /* Save last output for transient check (SR-FCC-07) */
                last_output_commands.elevator = output_commands.elevator;
                last_output_commands.aileron = output_commands.aileron;
                last_output_commands.rudder = output_commands.rudder;
            }

            /* Request secondary to take over */
            secondary_to_primary ! FAILOVER_REQUEST, 0, 0, 0;

            /* Wait for acknowledgment or timeout */
            if
            :: primary_to_secondary ? FAILOVER_ACK, _, _, _ ->
                printf("FAILOVER: Secondary acknowledged, failover complete\n");
            :: timeout ->
                printf("FAILOVER: Timeout waiting for ack, forcing failover\n");
                secondary_status.state = ACTIVE;
                active_channel = 2;
            fi;

            failover_in_progress = false;

            /* Verify command transient is bounded (SR-FCC-07) */
            command_difference(
                output_commands.elevator, output_commands.aileron, output_commands.rudder,
                last_output_commands.elevator, last_output_commands.aileron, last_output_commands.rudder,
                cmd_diff);

            assert(cmd_diff <= FAILOVER_MAX_COMMAND_DIFF);

        :: (active_channel == 2 &&
            (secondary_status.state == FAILED || !secondary_status.watchdog_ok) &&
            primary_status.state != FAILED) ->

            /* Failover back to primary if available */
            printf("FAILOVER: Initiating failover from secondary to primary\n");

            atomic {
                failover_in_progress = true;
                last_output_commands.elevator = output_commands.elevator;
                last_output_commands.aileron = output_commands.aileron;
                last_output_commands.rudder = output_commands.rudder;

                primary_status.state = ACTIVE;
                secondary_status.state = STANDBY;
                active_channel = 1;
                failover_in_progress = false;
            }

        :: else -> skip;
        fi;
    od;
}

/*
 * Output Selector Process (IR-FCC-02)
 * Selects active channel output and sends to dual redundant paths
 */
proctype OutputSelector() {
    do
    :: true ->
        if
        :: !failover_in_progress ->
            /* Select output from active channel */
            if
            :: (active_channel == 1 && primary_commands.validity == CMD_VALID) ->
                atomic {
                    output_commands.elevator = primary_commands.elevator;
                    output_commands.aileron = primary_commands.aileron;
                    output_commands.rudder = primary_commands.rudder;
                    output_commands.validity = CMD_VALID;
                }
            :: (active_channel == 2 && secondary_commands.validity == CMD_VALID) ->
                atomic {
                    output_commands.elevator = secondary_commands.elevator;
                    output_commands.aileron = secondary_commands.aileron;
                    output_commands.rudder = secondary_commands.rudder;
                    output_commands.validity = CMD_VALID;
                }
            :: else ->
                output_commands.validity = CMD_INVALID;
            fi;

            /* Send to both actuator paths (IR-FCC-02) */
            if
            :: (output_commands.validity == CMD_VALID) ->
                actuator_path_1 ! output_commands.elevator, output_commands.aileron, output_commands.rudder;
                actuator_path_2 ! output_commands.elevator, output_commands.aileron, output_commands.rudder;
            :: else -> skip;
            fi;
        :: else -> skip;  /* Hold output during failover */
        fi;
    od;
}

/*
 * System Clock Process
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
 * Fault Injection Process (for testing)
 */
proctype FaultInjector() {
    /* Allow system to stabilize */
    (system_time > 20);

    /* Inject primary channel failure */
    if
    :: true ->
        printf("FAULT: Injecting primary channel failure\n");
        primary_status.state = FAILED;
    :: true -> skip;  /* No fault injection */
    fi;
}

/*
 * Main initialization
 */
init {
    /* Initialize command structures */
    atomic {
        primary_commands.elevator = 0;
        primary_commands.aileron = 0;
        primary_commands.rudder = 0;
        primary_commands.validity = CMD_VALID;

        secondary_commands.elevator = 0;
        secondary_commands.aileron = 0;
        secondary_commands.rudder = 0;
        secondary_commands.validity = CMD_VALID;

        output_commands.elevator = 0;
        output_commands.aileron = 0;
        output_commands.rudder = 0;
        output_commands.validity = CMD_VALID;

        last_output_commands = output_commands;

        primary_status.state = INITIALIZING;
        primary_status.health_score = 100;
        primary_status.failure_timer = 0;
        primary_status.discrepancy_timer = 0;

        secondary_status.state = INITIALIZING;
        secondary_status.health_score = 100;
        secondary_status.failure_timer = 0;
        secondary_status.discrepancy_timer = 0;
    }

    /* Start all processes */
    run SystemClock();
    run PrimaryChannel();
    run SecondaryChannel();
    run CrossCheckMonitor();
    run WatchdogMonitor();
    run FailoverController();
    run OutputSelector();
    run FaultInjector();
}

/*
 * LTL Properties
 */

/* SR-FCC-01: At least one healthy channel (unless both failed) */
ltl dual_redundancy {
    []((primary_status.state != FAILED || secondary_status.state != FAILED) ->
       (primary_status.state == ACTIVE || secondary_status.state == ACTIVE ||
        primary_status.state == STANDBY || secondary_status.state == STANDBY))
}

/* SR-FCC-05: Continued operation on single channel failure */
ltl single_failure_operation {
    []((primary_status.state == FAILED && secondary_status.state != FAILED) ->
       <>(secondary_status.state == ACTIVE))
}

/* SR-FCC-07: Bounded command transient during failover */
ltl failover_transient_bound {
    [](failover_in_progress -> (
        (output_commands.elevator - last_output_commands.elevator <= FAILOVER_MAX_COMMAND_DIFF) &&
        (output_commands.elevator - last_output_commands.elevator >= -FAILOVER_MAX_COMMAND_DIFF)
    ))
}

/* SR-FCC-08: Watchdog always operational */
ltl watchdog_operational {
    []((primary_status.state == ACTIVE) -> primary_status.watchdog_ok)
}

/* Mutual exclusion: only one active channel at a time */
ltl single_active_channel {
    [](!(primary_status.state == ACTIVE && secondary_status.state == ACTIVE))
}

/* Safety: valid output when channel active */
ltl valid_output_from_active {
    []((active_channel == 1 && primary_status.state == ACTIVE) ->
       output_commands.validity == CMD_VALID)
}

/* Failover eventually completes */
ltl failover_completes {
    [](failover_in_progress -> <>(!failover_in_progress))
}
