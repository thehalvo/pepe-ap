#include "stall_protection.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <chrono>
#include <cmath>
#include <algorithm>

namespace ap {

/**
 * @brief Automated stall recovery system
 *
 * This class implements automatic stall recovery procedures following
 * industry best practices and regulatory guidance for transport category
 * aircraft stall recovery.
 *
 * Features:
 * - Multi-phase recovery sequences
 * - Configuration-aware recovery
 * - Energy management during recovery
 * - Altitude loss minimization
 * - Secondary stall prevention
 * - Pilot monitoring and handback
 * - Recovery performance metrics
 *
 * Recovery procedure based on:
 * - FAA AC 120-109A Stall Prevention and Recovery Training
 * - EASA Upset Prevention and Recovery Training (UPRT)
 * - Industry best practices for automated recovery
 *
 * DAL: A (catastrophic failure condition)
 */
class StallRecoveryAutomation {
public:
    /**
     * @brief Recovery phase enumeration
     */
    enum class RecoveryPhase {
        IDLE,                    // No recovery active
        RECOGNITION,            // Stall recognized, initiating recovery
        NOSE_DOWN,              // Initial nose down to reduce AoA
        WINGS_LEVEL,            // Level wings if banked
        POWER_APPLICATION,      // Apply appropriate power
        ACCELERATION,           // Accelerate to safe speed
        ALTITUDE_RECOVERY,      // Recover lost altitude
        STABILIZATION,          // Stabilize flight path
        HANDBACK               // Ready for pilot takeover
    };

    /**
     * @brief Recovery status structure
     */
    struct RecoveryStatus {
        RecoveryPhase current_phase;
        bool recovery_active;
        double elapsed_time_sec;
        double altitude_loss_ft;
        double minimum_altitude_ft;
        double maximum_aoa_during_recovery;
        double current_energy_state;
        bool secondary_stall_risk;
        double pilot_force_detected;
        std::string phase_status_message;
        double completion_percentage;
        bool ready_for_handback;
    };

    /**
     * @brief Recovery configuration
     */
    struct RecoveryConfig {
        // Phase timing parameters
        double recognition_time_sec = 0.5;
        double nose_down_time_sec = 3.0;
        double acceleration_time_sec = 5.0;

        // Control parameters
        double initial_pitch_down_rate = 3.0;    // deg/sec
        double max_pitch_down_angle = -10.0;     // degrees
        double target_pitch_attitude = 2.0;      // degrees
        double max_bank_during_recovery = 30.0;  // degrees
        double power_increase_rate = 0.5;        // per second
        double target_recovery_speed_factor = 1.3; // times stall speed

        // Safety parameters
        double min_recovery_altitude_agl = 500.0; // ft
        double max_altitude_loss = 1000.0;        // ft
        double secondary_stall_margin_deg = 5.0;  // AoA margin
        double pilot_override_threshold = 20.0;   // lbs force

        // Energy management
        bool use_speedbrakes = false;
        bool retract_gear_immediately = true;
        double flap_retraction_schedule_speed = 1.5; // times stall speed
    };

    StallRecoveryAutomation(const AircraftConfiguration& config)
        : aircraft_config_(config),
          current_phase_(RecoveryPhase::IDLE),
          recovery_active_(false),
          recovery_start_time_(std::chrono::steady_clock::now()),
          phase_start_time_(std::chrono::steady_clock::now()),
          recovery_initiated_altitude_(0.0),
          minimum_altitude_reached_(0.0),
          maximum_aoa_recorded_(0.0),
          pilot_override_detected_(false),
          commands_initialized_(false) {

        // Initialize recovery configuration with defaults
        recovery_config_ = RecoveryConfig();

        // Initialize recovery statistics
        recovery_stats_.total_recoveries = 0;
        recovery_stats_.successful_recoveries = 0;
        recovery_stats_.average_altitude_loss = 0.0;
        recovery_stats_.average_recovery_time = 0.0;
        recovery_stats_.secondary_stalls = 0;
    }

    /**
     * @brief Update recovery automation
     * @param state Current aircraft state
     * @param stall_state Current stall protection state
     * @param pilot_inputs Current pilot control inputs
     * @return Recovery control commands
     */
    ControlCommands updateRecovery(
        const AircraftState& state,
        StallProtectionState stall_state,
        const ControlCommands& pilot_inputs) {

        // Check for pilot override
        checkPilotOverride(pilot_inputs);

        // Update recovery state machine
        updateRecoveryPhase(state, stall_state);

        // Generate recovery commands based on current phase
        ControlCommands recovery_commands;

        if (recovery_active_ && !pilot_override_detected_) {
            recovery_commands = generateRecoveryCommands(state);
            updateRecoveryMetrics(state);
        } else {
            recovery_commands = pilot_inputs;
        }

        // Log phase transitions
        logPhaseStatus();

        return recovery_commands;
    }

    /**
     * @brief Get current recovery status
     * @return Recovery status information
     */
    RecoveryStatus getRecoveryStatus() const {
        RecoveryStatus status;

        status.current_phase = current_phase_;
        status.recovery_active = recovery_active_;
        status.elapsed_time_sec = getElapsedTime();
        status.altitude_loss_ft = recovery_initiated_altitude_ - minimum_altitude_reached_;
        status.minimum_altitude_ft = minimum_altitude_reached_;
        status.maximum_aoa_during_recovery = maximum_aoa_recorded_;
        status.current_energy_state = current_energy_state_;
        status.secondary_stall_risk = checkSecondaryStallRisk();
        status.pilot_force_detected = pilot_force_magnitude_;
        status.phase_status_message = getPhaseStatusMessage();
        status.completion_percentage = calculateCompletionPercentage();
        status.ready_for_handback = (current_phase_ == RecoveryPhase::HANDBACK);

        return status;
    }

    /**
     * @brief Configure recovery parameters
     * @param config Recovery configuration
     */
    void setRecoveryConfig(const RecoveryConfig& config) {
        recovery_config_ = config;
    }

    /**
     * @brief Get recovery performance statistics
     * @return Recovery statistics
     */
    struct RecoveryStatistics {
        int total_recoveries;
        int successful_recoveries;
        double average_altitude_loss;
        double average_recovery_time;
        int secondary_stalls;
        double min_altitude_loss;
        double max_altitude_loss;
    };

    RecoveryStatistics getRecoveryStatistics() const {
        return recovery_stats_;
    }

private:
    /**
     * @brief Update recovery phase state machine
     */
    void updateRecoveryPhase(
        const AircraftState& state,
        StallProtectionState stall_state) {

        auto now = std::chrono::steady_clock::now();
        double phase_elapsed = std::chrono::duration<double>(
            now - phase_start_time_).count();

        RecoveryPhase previous_phase = current_phase_;

        switch (current_phase_) {
            case RecoveryPhase::IDLE:
                if (shouldInitiateRecovery(stall_state)) {
                    transitionToPhase(RecoveryPhase::RECOGNITION, state);
                }
                break;

            case RecoveryPhase::RECOGNITION:
                if (phase_elapsed > recovery_config_.recognition_time_sec) {
                    transitionToPhase(RecoveryPhase::NOSE_DOWN, state);
                }
                break;

            case RecoveryPhase::NOSE_DOWN:
                if (isNoseDownComplete(state, phase_elapsed)) {
                    if (needsWingsLevel(state)) {
                        transitionToPhase(RecoveryPhase::WINGS_LEVEL, state);
                    } else {
                        transitionToPhase(RecoveryPhase::POWER_APPLICATION, state);
                    }
                }
                break;

            case RecoveryPhase::WINGS_LEVEL:
                if (areWingsLevel(state)) {
                    transitionToPhase(RecoveryPhase::POWER_APPLICATION, state);
                }
                break;

            case RecoveryPhase::POWER_APPLICATION:
                if (isPowerApplicationComplete(state)) {
                    transitionToPhase(RecoveryPhase::ACCELERATION, state);
                }
                break;

            case RecoveryPhase::ACCELERATION:
                if (isAccelerationComplete(state, phase_elapsed)) {
                    transitionToPhase(RecoveryPhase::ALTITUDE_RECOVERY, state);
                }
                break;

            case RecoveryPhase::ALTITUDE_RECOVERY:
                if (isAltitudeRecoveryComplete(state)) {
                    transitionToPhase(RecoveryPhase::STABILIZATION, state);
                }
                break;

            case RecoveryPhase::STABILIZATION:
                if (isStabilizationComplete(state, phase_elapsed)) {
                    transitionToPhase(RecoveryPhase::HANDBACK, state);
                }
                break;

            case RecoveryPhase::HANDBACK:
                if (!recovery_active_ || pilot_override_detected_) {
                    completeRecovery(state);
                }
                break;
        }

        // Update current state
        current_state_ = state;
    }

    /**
     * @brief Generate recovery control commands
     */
    ControlCommands generateRecoveryCommands(const AircraftState& state) {
        ControlCommands commands;

        // Initialize with neutral commands
        commands.elevator = 0.0;
        commands.aileron = 0.0;
        commands.rudder = 0.0;
        commands.throttle = state.throttle_position;

        switch (current_phase_) {
            case RecoveryPhase::RECOGNITION:
                commands = generateRecognitionCommands(state);
                break;

            case RecoveryPhase::NOSE_DOWN:
                commands = generateNoseDownCommands(state);
                break;

            case RecoveryPhase::WINGS_LEVEL:
                commands = generateWingsLevelCommands(state);
                break;

            case RecoveryPhase::POWER_APPLICATION:
                commands = generatePowerCommands(state);
                break;

            case RecoveryPhase::ACCELERATION:
                commands = generateAccelerationCommands(state);
                break;

            case RecoveryPhase::ALTITUDE_RECOVERY:
                commands = generateAltitudeRecoveryCommands(state);
                break;

            case RecoveryPhase::STABILIZATION:
                commands = generateStabilizationCommands(state);
                break;

            case RecoveryPhase::HANDBACK:
                commands = generateHandbackCommands(state);
                break;

            default:
                break;
        }

        // Apply safety limits
        commands = applySafetyLimits(commands, state);

        // Store for next iteration
        previous_commands_ = commands;
        commands_initialized_ = true;

        return commands;
    }

    /**
     * @brief Recognition phase commands
     */
    ControlCommands generateRecognitionCommands(const AircraftState& state) {
        ControlCommands commands = previous_commands_;

        // Immediately disconnect autopilot (command would be sent separately)
        // Begin gentle nose down
        commands.elevator = 0.1; // Slight nose down

        // Maintain wings level
        commands.aileron = -state.attitude.roll * 0.02;

        // Maintain coordination
        commands.rudder = 0.0;

        // Maintain current power
        commands.throttle = state.throttle_position;

        return commands;
    }

    /**
     * @brief Nose down phase commands
     */
    ControlCommands generateNoseDownCommands(const AircraftState& state) {
        ControlCommands commands;

        // Calculate required pitch rate to reduce AoA
        double target_pitch_rate = -recovery_config_.initial_pitch_down_rate;
        double pitch_error = target_pitch_rate - state.pitch_rate;

        // Proportional control for elevator
        commands.elevator = std::max(-0.5, std::min(0.5, pitch_error * 0.1));

        // Limit nose down attitude
        if (state.attitude.pitch < recovery_config_.max_pitch_down_angle) {
            commands.elevator = std::max(commands.elevator, 0.0);
        }

        // Keep wings level during nose down
        double roll_error = 0.0 - state.attitude.roll;
        commands.aileron = std::max(-0.3, std::min(0.3, roll_error * 0.02));

        // Coordinate with rudder
        commands.rudder = -commands.aileron * 0.2;

        // Begin power increase
        double power_increment = recovery_config_.power_increase_rate * 0.02; // dt = 20ms
        commands.throttle = std::min(1.0, state.throttle_position + power_increment);

        return commands;
    }

    /**
     * @brief Wings level phase commands
     */
    ControlCommands generateWingsLevelCommands(const AircraftState& state) {
        ControlCommands commands;

        // Aggressively level wings
        double roll_error = 0.0 - state.attitude.roll;
        double roll_rate_error = 0.0 - state.roll_rate;

        // PD control for aileron
        commands.aileron = std::max(-0.7, std::min(0.7,
            roll_error * 0.03 + roll_rate_error * 0.01));

        // Coordinate with rudder
        commands.rudder = -commands.aileron * 0.3;

        // Maintain nose down attitude
        double pitch_error = -5.0 - state.attitude.pitch; // Target -5 deg
        commands.elevator = std::max(-0.3, std::min(0.3, pitch_error * 0.02));

        // Continue power increase
        double power_increment = recovery_config_.power_increase_rate * 0.02;
        commands.throttle = std::min(1.0, state.throttle_position + power_increment);

        return commands;
    }

    /**
     * @brief Power application phase commands
     */
    ControlCommands generatePowerCommands(const AircraftState& state) {
        ControlCommands commands;

        // Set power based on configuration and altitude
        double target_power = calculateRecoveryPower(state);
        double power_error = target_power - state.throttle_position;

        // Smooth power application
        double max_power_rate = recovery_config_.power_increase_rate * 0.02;
        commands.throttle = state.throttle_position +
            std::max(-max_power_rate, std::min(max_power_rate, power_error));

        // Begin transition to level flight
        double target_pitch = -2.0; // Still slightly nose down
        double pitch_error = target_pitch - state.attitude.pitch;
        commands.elevator = std::max(-0.2, std::min(0.2, pitch_error * 0.02));

        // Maintain wings level
        commands.aileron = -state.attitude.roll * 0.02;
        commands.rudder = -commands.aileron * 0.2;

        return commands;
    }

    /**
     * @brief Acceleration phase commands
     */
    ControlCommands generateAccelerationCommands(const AircraftState& state) {
        ControlCommands commands;

        // Maintain appropriate attitude for acceleration
        double target_pitch = calculateAccelerationPitch(state);
        double pitch_error = target_pitch - state.attitude.pitch;
        commands.elevator = std::max(-0.2, std::min(0.2, pitch_error * 0.02));

        // Maintain wings level
        commands.aileron = -state.attitude.roll * 0.01;
        commands.rudder = 0.0;

        // Adjust power for acceleration
        double target_speed = getTargetRecoverySpeed(state);
        double speed_error = target_speed - state.airspeed;

        if (speed_error > 10.0) {
            // Need more power
            commands.throttle = std::min(1.0, state.throttle_position + 0.01);
        } else if (speed_error < -5.0) {
            // Reduce power slightly
            commands.throttle = std::max(0.5, state.throttle_position - 0.005);
        } else {
            commands.throttle = state.throttle_position;
        }

        // Begin flap retraction if appropriate
        updateConfigurationCommands(commands, state);

        return commands;
    }

    /**
     * @brief Altitude recovery phase commands
     */
    ControlCommands generateAltitudeRecoveryCommands(const AircraftState& state) {
        ControlCommands commands;

        // Calculate climb rate for altitude recovery
        double altitude_error = recovery_initiated_altitude_ - state.altitude;
        double target_vs = std::min(2000.0, altitude_error * 2.0); // fpm

        // Convert to pitch command
        double vs_error = target_vs - state.velocity_z * 196.85; // m/s to fpm
        double target_pitch = state.attitude.pitch + vs_error * 0.001;
        target_pitch = std::max(-5.0, std::min(15.0, target_pitch));

        double pitch_error = target_pitch - state.attitude.pitch;
        commands.elevator = std::max(-0.3, std::min(0.3, pitch_error * 0.03));

        // Maintain wings level
        commands.aileron = -state.attitude.roll * 0.02;
        commands.rudder = 0.0;

        // Energy management
        commands.throttle = calculateClimbPower(state, target_vs);

        // Continue configuration cleanup
        updateConfigurationCommands(commands, state);

        return commands;
    }

    /**
     * @brief Stabilization phase commands
     */
    ControlCommands generateStabilizationCommands(const AircraftState& state) {
        ControlCommands commands;

        // Target level flight at recovery altitude
        double target_pitch = recovery_config_.target_pitch_attitude;
        double pitch_error = target_pitch - state.attitude.pitch;
        commands.elevator = std::max(-0.1, std::min(0.1, pitch_error * 0.02));

        // Fine wing leveling
        commands.aileron = -state.attitude.roll * 0.01;
        commands.rudder = 0.0;

        // Stabilize at target speed
        double target_speed = getTargetRecoverySpeed(state) * 1.1;
        double speed_error = target_speed - state.airspeed;

        if (std::abs(speed_error) > 5.0) {
            commands.throttle = state.throttle_position + speed_error * 0.0001;
        } else {
            commands.throttle = state.throttle_position;
        }

        return commands;
    }

    /**
     * @brief Handback phase commands
     */
    ControlCommands generateHandbackCommands(const AircraftState& state) {
        // Maintain current stable state
        return generateStabilizationCommands(state);
    }

    /**
     * @brief Apply safety limits to commands
     */
    ControlCommands applySafetyLimits(
        const ControlCommands& commands,
        const AircraftState& state) {

        ControlCommands limited = commands;

        // Prevent secondary stall
        double aoa_margin = getStallAoA(state) - state.angle_of_attack;
        if (aoa_margin < recovery_config_.secondary_stall_margin_deg) {
            // Reduce nose up command
            limited.elevator = std::max(limited.elevator, -0.1);
        }

        // Limit bank angle during recovery
        if (std::abs(state.attitude.roll) > recovery_config_.max_bank_during_recovery) {
            limited.aileron = std::sign(-state.attitude.roll) * 0.5;
        }

        // Prevent excessive altitude loss
        if (state.altitude < recovery_config_.min_recovery_altitude_agl) {
            // Emergency altitude protection
            limited.elevator = std::min(limited.elevator, -0.3);
            limited.throttle = 1.0; // Max power
        }

        // Smooth command changes
        if (commands_initialized_) {
            double max_rate = 0.1; // Max change per update
            limited.elevator = previous_commands_.elevator +
                std::max(-max_rate, std::min(max_rate,
                    limited.elevator - previous_commands_.elevator));
            limited.aileron = previous_commands_.aileron +
                std::max(-max_rate, std::min(max_rate,
                    limited.aileron - previous_commands_.aileron));
        }

        return limited;
    }

    // Phase transition logic
    bool shouldInitiateRecovery(StallProtectionState stall_state) {
        return (stall_state == StallProtectionState::STALL_PROTECTION ||
                stall_state == StallProtectionState::STALLED) &&
               !recovery_active_;
    }

    bool isNoseDownComplete(const AircraftState& state, double elapsed) {
        // Complete when AoA is reduced sufficiently or time elapsed
        double aoa_margin = getStallAoA(state) - state.angle_of_attack;
        return (aoa_margin > 5.0 || elapsed > recovery_config_.nose_down_time_sec);
    }

    bool needsWingsLevel(const AircraftState& state) {
        return std::abs(state.attitude.roll) > 5.0;
    }

    bool areWingsLevel(const AircraftState& state) {
        return std::abs(state.attitude.roll) < 5.0 &&
               std::abs(state.roll_rate) < 5.0;
    }

    bool isPowerApplicationComplete(const AircraftState& state) {
        double target_power = calculateRecoveryPower(state);
        return std::abs(state.throttle_position - target_power) < 0.05;
    }

    bool isAccelerationComplete(const AircraftState& state, double elapsed) {
        double target_speed = getTargetRecoverySpeed(state);
        return (state.airspeed > target_speed ||
                elapsed > recovery_config_.acceleration_time_sec);
    }

    bool isAltitudeRecoveryComplete(const AircraftState& state) {
        double altitude_error = recovery_initiated_altitude_ - state.altitude;
        return altitude_error < 50.0 || state.altitude > recovery_initiated_altitude_;
    }

    bool isStabilizationComplete(const AircraftState& state, double elapsed) {
        bool attitude_stable = std::abs(state.attitude.pitch -
                                      recovery_config_.target_pitch_attitude) < 2.0 &&
                              std::abs(state.attitude.roll) < 2.0;
        bool speed_stable = std::abs(state.airspeed - getTargetRecoverySpeed(state)) < 5.0;
        bool altitude_stable = std::abs(state.velocity_z) < 1.0; // m/s

        return (attitude_stable && speed_stable && altitude_stable) || elapsed > 5.0;
    }

    void transitionToPhase(RecoveryPhase new_phase, const AircraftState& state) {
        RecoveryPhase old_phase = current_phase_;
        current_phase_ = new_phase;
        phase_start_time_ = std::chrono::steady_clock::now();

        // Phase-specific initialization
        switch (new_phase) {
            case RecoveryPhase::RECOGNITION:
                recovery_active_ = true;
                recovery_start_time_ = phase_start_time_;
                recovery_initiated_altitude_ = state.altitude;
                minimum_altitude_reached_ = state.altitude;
                maximum_aoa_recorded_ = state.angle_of_attack;
                recovery_stats_.total_recoveries++;
                break;

            case RecoveryPhase::HANDBACK:
                // Recovery complete but still monitoring
                AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                    "Stall recovery complete - ready for pilot handback");
                break;

            default:
                break;
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
            "Recovery phase transition: " + phaseToString(old_phase) +
            " -> " + phaseToString(new_phase));
    }

    void completeRecovery(const AircraftState& state) {
        recovery_active_ = false;
        current_phase_ = RecoveryPhase::IDLE;

        // Update statistics
        double altitude_loss = recovery_initiated_altitude_ - minimum_altitude_reached_;
        double recovery_time = getElapsedTime();

        recovery_stats_.successful_recoveries++;
        recovery_stats_.average_altitude_loss =
            (recovery_stats_.average_altitude_loss *
             (recovery_stats_.successful_recoveries - 1) + altitude_loss) /
            recovery_stats_.successful_recoveries;
        recovery_stats_.average_recovery_time =
            (recovery_stats_.average_recovery_time *
             (recovery_stats_.successful_recoveries - 1) + recovery_time) /
            recovery_stats_.successful_recoveries;

        if (recovery_stats_.min_altitude_loss == 0 ||
            altitude_loss < recovery_stats_.min_altitude_loss) {
            recovery_stats_.min_altitude_loss = altitude_loss;
        }
        if (altitude_loss > recovery_stats_.max_altitude_loss) {
            recovery_stats_.max_altitude_loss = altitude_loss;
        }

        AP_LOG_INFO(Subsystem::STALL_PROTECTION,
            "Recovery complete - Altitude loss: " + std::to_string(altitude_loss) +
            " ft, Time: " + std::to_string(recovery_time) + " sec");
    }

    // Helper functions
    double calculateRecoveryPower(const AircraftState& state) {
        // Base power setting
        double base_power = 0.85; // 85% N1 typical

        // Adjust for altitude
        double altitude_factor = 1.0 + state.altitude / 50000.0;
        base_power *= altitude_factor;

        // Adjust for configuration
        if (state.gear_extended) {
            base_power += 0.05;
        }
        if (state.flap_position > 0) {
            base_power += 0.03;
        }

        return std::min(1.0, base_power);
    }

    double calculateAccelerationPitch(const AircraftState& state) {
        // Pitch for best acceleration
        if (state.altitude < 5000.0) {
            return 0.0; // Level acceleration at low altitude
        } else {
            return 2.0; // Slight climb at higher altitudes
        }
    }

    double getTargetRecoverySpeed(const AircraftState& state) {
        double stall_speed = calculateStallSpeed(state);
        return stall_speed * recovery_config_.target_recovery_speed_factor;
    }

    double calculateClimbPower(const AircraftState& state, double target_vs) {
        // Simple climb power calculation
        double base_power = state.throttle_position;

        // Add power for climb
        double climb_power_increment = target_vs / 10000.0;
        return std::min(1.0, base_power + climb_power_increment);
    }

    void updateConfigurationCommands(
        ControlCommands& commands,
        const AircraftState& state) {

        // Gear retraction
        if (recovery_config_.retract_gear_immediately && state.gear_extended) {
            // Command would be sent to gear system
            AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Recovery: Retracting gear");
        }

        // Flap retraction schedule
        double flap_retract_speed = calculateStallSpeed(state) *
                                   recovery_config_.flap_retraction_schedule_speed;

        if (state.airspeed > flap_retract_speed && state.flap_position > 0) {
            // Command would be sent to flap system
            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "Recovery: Retracting flaps to next position");
        }
    }

    double getStallAoA(const AircraftState& state) {
        // Simplified stall AoA calculation
        double base_aoa = 16.0;

        if (state.flap_position > 0) {
            base_aoa += 2.0;
        }

        return base_aoa;
    }

    double calculateStallSpeed(const AircraftState& state) {
        // Simplified stall speed calculation
        double vs_clean = 140.0; // knots

        double config_factor = 1.0;
        if (state.flap_position > 20) {
            config_factor = 0.8;
        }

        double weight_factor = std::sqrt(state.mass / aircraft_config_.max_landing_weight);

        return vs_clean * config_factor * weight_factor;
    }

    void checkPilotOverride(const ControlCommands& pilot_inputs) {
        // Calculate pilot force magnitude
        pilot_force_magnitude_ = std::sqrt(
            pilot_inputs.elevator * pilot_inputs.elevator +
            pilot_inputs.aileron * pilot_inputs.aileron) * 100.0; // Scale to approx lbs

        // Check for override
        if (pilot_force_magnitude_ > recovery_config_.pilot_override_threshold) {
            pilot_override_detected_ = true;
            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "Pilot override detected - force: " +
                std::to_string(pilot_force_magnitude_) + " lbs");
        }
    }

    void updateRecoveryMetrics(const AircraftState& state) {
        // Track minimum altitude
        if (state.altitude < minimum_altitude_reached_) {
            minimum_altitude_reached_ = state.altitude;
        }

        // Track maximum AoA
        if (state.angle_of_attack > maximum_aoa_recorded_) {
            maximum_aoa_recorded_ = state.angle_of_attack;
        }

        // Calculate current energy state
        const double g = 32.174;
        double velocity_ft_s = state.airspeed * 1.68781;
        current_energy_state_ = state.altitude +
                               (velocity_ft_s * velocity_ft_s) / (2.0 * g);

        // Check for secondary stall
        double aoa_margin = getStallAoA(state) - state.angle_of_attack;
        if (recovery_active_ && aoa_margin < 2.0 && current_phase_ != RecoveryPhase::NOSE_DOWN) {
            recovery_stats_.secondary_stalls++;
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                "Secondary stall risk detected during recovery");
        }
    }

    bool checkSecondaryStallRisk() const {
        if (!recovery_active_) {
            return false;
        }

        double aoa_margin = getStallAoA(current_state_) - current_state_.angle_of_attack;
        return aoa_margin < recovery_config_.secondary_stall_margin_deg;
    }

    double getElapsedTime() const {
        if (!recovery_active_) {
            return 0.0;
        }

        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double>(now - recovery_start_time_).count();
    }

    std::string getPhaseStatusMessage() const {
        switch (current_phase_) {
            case RecoveryPhase::IDLE:
                return "Recovery system idle";
            case RecoveryPhase::RECOGNITION:
                return "Stall recognized - initiating recovery";
            case RecoveryPhase::NOSE_DOWN:
                return "Reducing angle of attack";
            case RecoveryPhase::WINGS_LEVEL:
                return "Leveling wings";
            case RecoveryPhase::POWER_APPLICATION:
                return "Applying recovery power";
            case RecoveryPhase::ACCELERATION:
                return "Accelerating to safe speed";
            case RecoveryPhase::ALTITUDE_RECOVERY:
                return "Recovering altitude";
            case RecoveryPhase::STABILIZATION:
                return "Stabilizing flight path";
            case RecoveryPhase::HANDBACK:
                return "Ready for pilot control";
            default:
                return "Unknown phase";
        }
    }

    double calculateCompletionPercentage() const {
        if (!recovery_active_) {
            return current_phase_ == RecoveryPhase::IDLE ? 0.0 : 100.0;
        }

        // Assign percentage to each phase
        switch (current_phase_) {
            case RecoveryPhase::RECOGNITION:
                return 10.0;
            case RecoveryPhase::NOSE_DOWN:
                return 25.0;
            case RecoveryPhase::WINGS_LEVEL:
                return 35.0;
            case RecoveryPhase::POWER_APPLICATION:
                return 45.0;
            case RecoveryPhase::ACCELERATION:
                return 60.0;
            case RecoveryPhase::ALTITUDE_RECOVERY:
                return 75.0;
            case RecoveryPhase::STABILIZATION:
                return 90.0;
            case RecoveryPhase::HANDBACK:
                return 95.0;
            default:
                return 0.0;
        }
    }

    void logPhaseStatus() {
        static RecoveryPhase last_logged_phase = RecoveryPhase::IDLE;

        if (current_phase_ != last_logged_phase) {
            AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "Recovery phase: " + getPhaseStatusMessage() +
                " (" + std::to_string(calculateCompletionPercentage()) + "% complete)");
            last_logged_phase = current_phase_;
        }
    }

    std::string phaseToString(RecoveryPhase phase) {
        switch (phase) {
            case RecoveryPhase::IDLE: return "IDLE";
            case RecoveryPhase::RECOGNITION: return "RECOGNITION";
            case RecoveryPhase::NOSE_DOWN: return "NOSE_DOWN";
            case RecoveryPhase::WINGS_LEVEL: return "WINGS_LEVEL";
            case RecoveryPhase::POWER_APPLICATION: return "POWER_APPLICATION";
            case RecoveryPhase::ACCELERATION: return "ACCELERATION";
            case RecoveryPhase::ALTITUDE_RECOVERY: return "ALTITUDE_RECOVERY";
            case RecoveryPhase::STABILIZATION: return "STABILIZATION";
            case RecoveryPhase::HANDBACK: return "HANDBACK";
            default: return "UNKNOWN";
        }
    }

    // Member variables
    AircraftConfiguration aircraft_config_;
    RecoveryConfig recovery_config_;
    RecoveryPhase current_phase_;
    bool recovery_active_;
    bool pilot_override_detected_;
    bool commands_initialized_;

    // Timing
    std::chrono::steady_clock::time_point recovery_start_time_;
    std::chrono::steady_clock::time_point phase_start_time_;

    // Recovery metrics
    double recovery_initiated_altitude_;
    double minimum_altitude_reached_;
    double maximum_aoa_recorded_;
    double current_energy_state_;
    double pilot_force_magnitude_;

    // State tracking
    AircraftState current_state_;
    ControlCommands previous_commands_;

    // Statistics
    RecoveryStatistics recovery_stats_;
};

// Factory function
std::unique_ptr<StallRecoveryAutomation> createStallRecoveryAutomation(
    const AircraftConfiguration& config) {
    return std::make_unique<StallRecoveryAutomation>(config);
}

} // namespace ap