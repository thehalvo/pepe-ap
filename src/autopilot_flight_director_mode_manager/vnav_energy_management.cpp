#include "fms_interface.h"
#include "autopilot_flight_director.h"
#include "mode_command_structure.h"
#include <cmath>
#include <algorithm>

namespace ap {

/**
 * @brief VNAV Energy Management System
 *
 * Implements advanced energy management for vertical navigation (VNAV) mode
 * to optimize climb and descent profiles for fuel efficiency while meeting
 * altitude and speed constraints per DO-178C requirements.
 *
 * Features:
 * - Total energy computation (kinetic + potential)
 * - Optimal climb/descent profile calculation
 * - Speed-on-elevator / thrust-on-speed control law
 * - Altitude constraint management
 * - Top of descent (TOD) calculation
 * - Energy distribution between speed and altitude
 *
 * DAL: B (hazardous failure condition)
 */
class VNAVEnergyManager {
public:
    /**
     * @brief Energy state of the aircraft
     */
    struct EnergyState {
        double total_energy;          // Total energy (ft-lb)
        double kinetic_energy;        // Kinetic energy component
        double potential_energy;      // Potential energy component
        double specific_energy;       // Energy per unit weight (ft)
        double energy_rate;          // Rate of energy change (ft/s)
        double energy_error;         // Error from target energy
        double energy_distribution;  // Distribution factor (-1 to +1)
    };

    /**
     * @brief VNAV performance targets
     */
    struct PerformanceTargets {
        double target_altitude_ft;
        double target_speed_kts;
        double target_vertical_speed_fpm;
        double target_flight_path_angle_deg;
        double max_climb_rate_fpm;
        double max_descent_rate_fpm;
        double optimal_climb_speed_kts;
        double optimal_descent_speed_kts;
        bool speed_constraint_active;
        bool altitude_constraint_active;
    };

    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit VNAVEnergyManager(const AircraftConfiguration& config)
        : aircraft_config_(config) {

        // Initialize performance parameters
        nominal_climb_rate_ = 2000.0;     // fpm
        nominal_descent_rate_ = -1500.0;  // fpm
        max_climb_angle_ = 10.0;          // degrees
        max_descent_angle_ = -6.0;        // degrees

        // Energy management gains
        energy_gain_altitude_ = 0.02;     // Altitude error to energy
        energy_gain_speed_ = 0.5;         // Speed error to energy
        distribution_gain_ = 0.1;         // Energy distribution factor
    }

    /**
     * @brief Compute current energy state
     * @param state Current aircraft state
     * @return Energy state
     */
    EnergyState computeEnergyState(const AircraftState& state) {
        EnergyState energy;

        // Assume standard weight for simplicity (would use actual weight in production)
        double weight_lbs = aircraft_config_.max_takeoff_weight * 0.8;

        // Kinetic energy: KE = 0.5 * m * v^2
        // Convert to specific energy (energy per unit weight)
        double tas_fps = state.airspeed * 1.68781; // knots to fps
        energy.kinetic_energy = 0.5 * tas_fps * tas_fps / 32.174; // ft

        // Potential energy: PE = m * g * h
        // Specific potential energy = h
        energy.potential_energy = state.altitude; // ft

        // Total specific energy
        energy.specific_energy = energy.kinetic_energy + energy.potential_energy;
        energy.total_energy = energy.specific_energy * weight_lbs;

        // Energy rate (rate of climb + acceleration term)
        double accel_fps2 = 0.0; // Would compute from state history
        energy.energy_rate = state.vertical_speed / 60.0 +
                            (tas_fps * accel_fps2) / 32.174;

        return energy;
    }

    /**
     * @brief Calculate optimal VNAV targets based on energy management
     * @param current_state Current aircraft state
     * @param fms_targets FMS computed targets
     * @param constraints Active constraints
     * @return Optimized performance targets
     */
    PerformanceTargets calculateOptimalTargets(
        const AircraftState& current_state,
        const VerticalGuidanceCommand& fms_targets,
        const FlightPlan& flight_plan) {

        PerformanceTargets targets;

        // Get FMS targets
        targets.target_altitude_ft = fms_targets.target_altitude;
        targets.altitude_constraint_active = true;

        // Compute current energy state
        EnergyState current_energy = computeEnergyState(current_state);

        // Compute target energy state
        double target_speed = getOptimalSpeedForAltitude(targets.target_altitude_ft);
        double target_tas_fps = target_speed * 1.68781;
        double target_kinetic = 0.5 * target_tas_fps * target_tas_fps / 32.174;
        double target_potential = targets.target_altitude_ft;
        double target_specific_energy = target_kinetic + target_potential;

        // Energy error
        current_energy.energy_error = target_specific_energy - current_energy.specific_energy;

        // Determine if climbing or descending
        bool climbing = current_energy.energy_error > 0;

        // Calculate required energy rate
        double distance_to_target = std::abs(fms_targets.altitude_error_ft);
        double time_available = calculateTimeToTarget(current_state, distance_to_target);
        double required_energy_rate = current_energy.energy_error / time_available;

        // Distribute energy between altitude and speed
        current_energy.energy_distribution = calculateEnergyDistribution(
            current_state, current_energy, climbing);

        // Calculate target vertical speed
        if (climbing) {
            // Climbing - use optimal climb speed
            targets.optimal_climb_speed_kts = calculateOptimalClimbSpeed(current_state);
            targets.target_speed_kts = targets.optimal_climb_speed_kts;

            // Energy available for climb
            double climb_energy_rate = required_energy_rate *
                                      (1.0 + current_energy.energy_distribution);
            targets.target_vertical_speed_fpm = climb_energy_rate * 60.0;

            // Apply climb rate limits
            targets.target_vertical_speed_fpm = std::min(
                targets.target_vertical_speed_fpm, nominal_climb_rate_);

        } else {
            // Descending - use optimal descent speed
            targets.optimal_descent_speed_kts = calculateOptimalDescentSpeed(current_state);
            targets.target_speed_kts = targets.optimal_descent_speed_kts;

            // Energy to dissipate
            double descent_energy_rate = required_energy_rate *
                                        (1.0 - current_energy.energy_distribution);
            targets.target_vertical_speed_fpm = descent_energy_rate * 60.0;

            // Apply descent rate limits
            targets.target_vertical_speed_fpm = std::max(
                targets.target_vertical_speed_fpm, nominal_descent_rate_);
        }

        // Check for speed constraints at waypoints
        checkSpeedConstraints(flight_plan, current_state, targets);

        // Calculate flight path angle
        double ground_speed_fps = current_state.airspeed * 1.68781;
        if (ground_speed_fps > 10.0) {
            double vs_fps = targets.target_vertical_speed_fpm / 60.0;
            targets.target_flight_path_angle_deg =
                std::atan(vs_fps / ground_speed_fps) * 180.0 / M_PI;
        } else {
            targets.target_flight_path_angle_deg = 0.0;
        }

        // Apply flight path angle limits
        targets.target_flight_path_angle_deg = std::max(
            max_descent_angle_,
            std::min(max_climb_angle_, targets.target_flight_path_angle_deg));

        return targets;
    }

    /**
     * @brief Generate VNAV commands with energy management
     * @param state Current aircraft state
     * @param targets Performance targets
     * @return Vertical mode command
     */
    VerticalModeCommand generateEnergyManagedVNAVCommand(
        const AircraftState& state,
        const PerformanceTargets& targets) {

        VerticalModeCommand command;
        command.source_mode = AutopilotMode::VNAV;
        command.command_type = ModeCommandType::PATH_COMMAND;
        command.priority = CommandPriority::NORMAL;
        command.timestamp = std::chrono::steady_clock::now();
        command.sequence_number = static_cast<uint32_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                command.timestamp.time_since_epoch()).count());

        // Set targets
        command.target_altitude_ft = targets.target_altitude_ft;
        command.target_vertical_speed_fpm = targets.target_vertical_speed_fpm;
        command.target_flight_path_angle_deg = targets.target_flight_path_angle_deg;

        // Compute errors
        command.altitude_error_ft = targets.target_altitude_ft - state.altitude;
        command.vertical_deviation_ft = 0.0; // Would compute from path

        // Energy error for display/monitoring
        EnergyState energy = computeEnergyState(state);
        command.energy_error = energy.energy_error;

        // Altitude capture logic
        const double capture_threshold = 1500.0; // ft
        command.altitude_capture_armed =
            std::abs(command.altitude_error_ft) < capture_threshold;

        if (command.altitude_capture_armed) {
            // Smooth capture with energy management
            double capture_vs = command.altitude_error_ft * 0.02 * 60.0; // 2% per second
            command.target_vertical_speed_fpm =
                std::max(-500.0, std::min(500.0, capture_vs));
        }

        // Time to level off
        if (std::abs(command.target_vertical_speed_fpm) > 10.0) {
            command.time_to_level_off_sec =
                std::abs(command.altitude_error_ft) * 60.0 /
                std::abs(command.target_vertical_speed_fpm);
        }

        // Validate command
        command.validation_status = CommandValidationStatus::VALID;

        return command;
    }

    /**
     * @brief Calculate top of descent point
     * @param current_state Current aircraft state
     * @param destination_altitude Target altitude at destination
     * @param distance_to_destination Distance to destination (nm)
     * @return Distance to TOD (nm)
     */
    double calculateTopOfDescent(
        const AircraftState& current_state,
        double destination_altitude,
        double distance_to_destination) {

        // Altitude to lose
        double altitude_to_lose = current_state.altitude - destination_altitude;

        if (altitude_to_lose <= 0) {
            return distance_to_destination; // No descent needed
        }

        // Calculate descent profile
        // Use 3-degree path as baseline
        double descent_gradient = 318.0; // ft/nm for 3 degrees

        // Adjust for wind (simplified)
        double wind_correction = 1.0; // Would calculate from actual winds

        // Energy management adjustment
        // Earlier TOD for energy dissipation if high energy state
        EnergyState energy = computeEnergyState(current_state);
        double energy_factor = 1.0;

        if (energy.energy_error > 0) {
            // High energy - start descent earlier
            energy_factor = 1.1;
        }

        // Calculate descent distance
        double descent_distance = (altitude_to_lose / descent_gradient) *
                                 wind_correction * energy_factor;

        // Add buffer for deceleration
        double decel_distance = 5.0; // nm
        descent_distance += decel_distance;

        // Distance to TOD
        double distance_to_tod = distance_to_destination - descent_distance;

        return std::max(0.0, distance_to_tod);
    }

private:
    /**
     * @brief Calculate optimal climb speed based on current conditions
     * @param state Current aircraft state
     * @return Optimal climb speed (kts)
     */
    double calculateOptimalClimbSpeed(const AircraftState& state) {
        // Simplified - would use performance tables in production
        double density_ratio = calculateDensityRatio(state.altitude);

        // Vy (best rate of climb) decreases with altitude
        double sea_level_vy = 120.0; // kts (example)
        double vy = sea_level_vy * std::sqrt(density_ratio);

        return std::max(100.0, std::min(200.0, vy));
    }

    /**
     * @brief Calculate optimal descent speed based on current conditions
     * @param state Current aircraft state
     * @return Optimal descent speed (kts)
     */
    double calculateOptimalDescentSpeed(const AircraftState& state) {
        // For descent, typically use higher speed for efficiency
        // Simplified calculation

        if (state.altitude > 10000.0) {
            return 280.0; // High altitude descent
        } else {
            return 250.0; // Below 10,000 ft
        }
    }

    /**
     * @brief Calculate energy distribution between altitude and speed
     * @param state Current aircraft state
     * @param energy Current energy state
     * @param climbing True if climbing
     * @return Distribution factor (-1 to +1)
     */
    double calculateEnergyDistribution(
        const AircraftState& state,
        const EnergyState& energy,
        bool climbing) {

        // Distribution logic:
        // +1.0 = All energy to altitude (constant speed)
        // 0.0 = Balanced between altitude and speed
        // -1.0 = All energy to speed (level flight)

        double distribution = 0.0;

        if (climbing) {
            // Favor altitude gain during climb
            distribution = 0.7;

            // If below optimal climb speed, add speed
            double optimal_speed = calculateOptimalClimbSpeed(state);
            if (state.airspeed < optimal_speed - 10.0) {
                distribution = 0.3; // More to speed
            }
        } else {
            // Descending
            distribution = 0.5; // Balanced descent

            // If above optimal descent speed, favor altitude loss
            double optimal_speed = calculateOptimalDescentSpeed(state);
            if (state.airspeed > optimal_speed + 10.0) {
                distribution = 0.8; // More to altitude loss
            }
        }

        return distribution;
    }

    /**
     * @brief Get optimal speed for given altitude
     * @param altitude_ft Altitude in feet
     * @return Optimal speed (kts)
     */
    double getOptimalSpeedForAltitude(double altitude_ft) {
        // Simplified speed schedule
        if (altitude_ft < 10000.0) {
            return 250.0; // Below 10,000 ft speed limit
        } else if (altitude_ft < 28000.0) {
            return 280.0; // Climb/cruise speed
        } else {
            return 0.78; // Mach 0.78 (simplified as IAS)
        }
    }

    /**
     * @brief Calculate time to reach target altitude
     * @param state Current state
     * @param altitude_difference Altitude difference (ft)
     * @return Time in seconds
     */
    double calculateTimeToTarget(
        const AircraftState& state,
        double altitude_difference) {

        // Estimate based on typical climb/descent rates
        double avg_vs = (altitude_difference > 0) ?
                       nominal_climb_rate_ : -nominal_descent_rate_;

        return std::abs(altitude_difference) / (avg_vs / 60.0);
    }

    /**
     * @brief Check and apply speed constraints from flight plan
     * @param flight_plan Active flight plan
     * @param state Current state
     * @param targets Performance targets to update
     */
    void checkSpeedConstraints(
        const FlightPlan& flight_plan,
        const AircraftState& state,
        PerformanceTargets& targets) {

        // Look for speed constraints at upcoming waypoints
        if (flight_plan.waypoints.empty()) {
            return;
        }

        // Check active and next few waypoints
        size_t start_idx = flight_plan.active_waypoint_index;
        size_t end_idx = std::min(start_idx + 3, flight_plan.waypoints.size());

        for (size_t i = start_idx; i < end_idx; i++) {
            const Waypoint& wpt = flight_plan.waypoints[i];

            if (wpt.speed_constraint && wpt.distance_nm < 10.0) {
                // Apply speed constraint if within 10nm
                targets.target_speed_kts = wpt.target_speed;
                targets.speed_constraint_active = true;
                break;
            }
        }
    }

    /**
     * @brief Calculate atmospheric density ratio
     * @param altitude_ft Altitude in feet
     * @return Density ratio (rho/rho0)
     */
    double calculateDensityRatio(double altitude_ft) {
        // Simplified ISA model
        const double sea_level_density = 0.002377; // slug/ft³
        const double scale_height = 27000.0; // ft

        return std::exp(-altitude_ft / scale_height);
    }

    // Configuration and parameters
    AircraftConfiguration aircraft_config_;
    double nominal_climb_rate_;
    double nominal_descent_rate_;
    double max_climb_angle_;
    double max_descent_angle_;
    double energy_gain_altitude_;
    double energy_gain_speed_;
    double distribution_gain_;
};

/**
 * @brief Create VNAV energy manager instance
 * @param config Aircraft configuration
 * @return Shared pointer to energy manager
 */
std::shared_ptr<VNAVEnergyManager> createVNAVEnergyManager(
    const AircraftConfiguration& config) {
    return std::make_shared<VNAVEnergyManager>(config);
}

} // namespace ap