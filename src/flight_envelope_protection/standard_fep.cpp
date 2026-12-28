#include "flight_envelope_protection.h"
#include "flight_envelope_calculator.h"
#include "fep_bank_angle_coordinator.h"
#include "fep_load_factor_coordinator.h"
#include "fep_pitch_coordinator.h"
#include "fep_intervention_logic.h"
#include "fep_overspeed_pitch_calculator.h"
#include "fep_aoa_response_model.h"
#include "fep_recovery_trajectory_optimizer.h"
#include "fep_dynamic_margin_adjuster.h"
#include "fep_warning_coordinator.h"
#include "fep_redundant_monitoring_channels.h"
#include "fep_degraded_mode_controller.h"
#include "fep_flight_data_logger.h"
#include "fep_performance_metrics.h"
#include "pitch_authority_reserve_enforcer.h"
#include "flight_phase_sensor_weighting_adapter.h"
#include "aircraft_state_publisher.h"
#include "warning_system.h"
#include "stall_protection.h"
#include "external_warning_interface.h"
#include "pilot_override_manager.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>

namespace ap {

namespace {

constexpr double LOAD_FACTOR_ENVELOPE_COLLAPSE_EPSILON_G = 1.0e-6;
constexpr double FEP_ATTITUDE_RESPONSE_DELAY_SEC = 0.06;
constexpr double FEP_MAX_BANK_CORRECTION_COMMAND = 0.5;
constexpr double FEP_MAX_PITCH_CORRECTION_COMMAND = 0.5;
constexpr double MIN_PREDICTED_ANGULAR_DECELERATION_DEG_S2 = 0.5;
constexpr double ATTITUDE_RESPONSE_UNCERTAINTY_MARGIN_DEG = 1.5;
constexpr double KNOTS_TO_METERS_PER_SECOND = 0.5144;
constexpr double DEGREES_TO_RADIANS = M_PI / 180.0;
constexpr double RADIANS_TO_DEGREES = 180.0 / M_PI;

bool sameFEPInputState(const AircraftState& first, const AircraftState& second) {
    return first.origin == second.origin &&
           first.timestamp == second.timestamp &&
           first.oldest_contributing_sample == second.oldest_contributing_sample &&
           first.airspeed == second.airspeed &&
           first.altitude == second.altitude &&
           first.angle_of_attack == second.angle_of_attack &&
           first.aoa_rate_deg_per_sec == second.aoa_rate_deg_per_sec &&
           first.attitude.pitch == second.attitude.pitch &&
           first.attitude.roll == second.attitude.roll &&
           first.attitude.yaw == second.attitude.yaw &&
           first.roll_rate == second.roll_rate &&
           first.pitch_rate == second.pitch_rate &&
           first.yaw_rate == second.yaw_rate &&
           first.normal_acceleration_valid == second.normal_acceleration_valid &&
           first.nz == second.nz &&
           first.load_factor_g == second.load_factor_g &&
           first.weight_kg == second.weight_kg &&
           first.weight == second.weight &&
           first.temperature_c == second.temperature_c &&
           first.center_of_gravity_pct == second.center_of_gravity_pct &&
           first.flap_position_deg == second.flap_position_deg &&
           first.slat_position_deg == second.slat_position_deg &&
           first.gear_extended == second.gear_extended &&
           first.gear_down == second.gear_down &&
           first.gear_in_transit == second.gear_in_transit &&
           first.flaps_extended == second.flaps_extended &&
           first.flap_position == second.flap_position &&
           first.mach_number == second.mach_number;
}

FEPEngagementType engagementTypeForLimit(LimitType type) {
    switch (type) {
        case LimitType::MIN_SPEED:
            return FEPEngagementType::AIRSPEED_PROTECTION;
        case LimitType::MAX_SPEED:
            return FEPEngagementType::OVERSPEED_PREVENTION;
        case LimitType::MAX_AOA:
        case LimitType::MIN_AOA:
            return FEPEngagementType::AOA_PROTECTION;
        case LimitType::MAX_BANK_ANGLE:
            return FEPEngagementType::BANK_ANGLE_PROTECTION;
        case LimitType::MAX_PITCH_UP:
        case LimitType::MAX_PITCH_DOWN:
            return FEPEngagementType::PITCH_ANGLE_PROTECTION;
        case LimitType::MAX_LOAD_FACTOR:
        case LimitType::MIN_LOAD_FACTOR:
            return FEPEngagementType::LOAD_FACTOR_PROTECTION;
    }
    return FEPEngagementType::AIRSPEED_PROTECTION;
}

bool controlCommandsDiffer(const ControlCommands& lhs, const ControlCommands& rhs) {
    constexpr double epsilon = 1.0e-12;
    return std::abs(lhs.elevator - rhs.elevator) > epsilon ||
           std::abs(lhs.aileron - rhs.aileron) > epsilon ||
           std::abs(lhs.rudder - rhs.rudder) > epsilon ||
           std::abs(lhs.throttle - rhs.throttle) > epsilon;
}

void appendAppliedLimit(std::vector<LimitType>* applied_limits,
                        LimitType type,
                        const ControlCommands& before,
                        const ControlCommands& after) {
    if (!applied_limits || !controlCommandsDiffer(before, after)) {
        return;
    }
    if (std::find(applied_limits->begin(), applied_limits->end(), type) ==
        applied_limits->end()) {
        applied_limits->push_back(type);
    }
}

void applyEnvelopeConfiguration(AircraftState& state,
                                const AircraftConfigurationChangeData& config_data) {
    state.flaps_extended = config_data.flaps_extended;
    state.flap_position_deg = config_data.flap_position_deg;
    state.flap_position = config_data.flap_detent;
    state.slat_position_deg = config_data.slat_position_deg;
    state.gear_extended = config_data.gear_extended;
    state.gear_down = config_data.gear_locked;
    state.gear_in_transit = config_data.gear_in_transit;
    state.aircraft_configuration_valid = config_data.valid;
    state.aircraft_configuration_timestamp = config_data.timestamp;
    if (config_data.weight_kg > 0.0) {
        state.weight = config_data.weight_kg;
        state.weight_kg = config_data.weight_kg;
    }
    state.cg_position = config_data.cg_position_pct;
    state.center_of_gravity_pct = config_data.cg_position_pct;
}

double dynamicPressureForState(const AircraftState& state) {
    const double altitude = std::isfinite(state.altitude) ? state.altitude : 0.0;
    const double airspeed = std::isfinite(state.airspeed) ? state.airspeed : 0.0;
    const double density = 1.225 * std::exp(-std::max(0.0, altitude) / 29000.0);
    const double velocity = std::max(0.0, airspeed) * KNOTS_TO_METERS_PER_SECOND;
    return 0.5 * density * velocity * velocity;
}

double predictBankBrakingDeceleration(
    const AircraftConfiguration& config,
    const AircraftState& state,
    double bank_direction) {
    const double inertia = std::max(
        1.0,
        config.mass_kg * std::pow(config.wing_span_m / 4.0, 2.0) / 3.0);
    const double roll_rate = std::isfinite(state.roll_rate)
        ? state.roll_rate * DEGREES_TO_RADIANS
        : 0.0;
    const double sideslip_degrees = std::isfinite(state.sideslip_angle)
        ? state.sideslip_angle
        : 0.0;
    const double braking_aileron = -bank_direction * FEP_MAX_BANK_CORRECTION_COMMAND;
    const double rolling_moment_coefficient = -0.01 * sideslip_degrees + 0.05 * braking_aileron;
    const double rolling_moment = rolling_moment_coefficient * dynamicPressureForState(state) *
        config.wing_area_m2 * config.wing_span_m - 6.0 * inertia * roll_rate;
    const double angular_acceleration_deg_s2 =
        (rolling_moment / inertia) * RADIANS_TO_DEGREES;
    return std::max(
        MIN_PREDICTED_ANGULAR_DECELERATION_DEG_S2,
        -bank_direction * angular_acceleration_deg_s2);
}

double predictPitchBrakingDeceleration(
    const AircraftConfiguration& config,
    const AircraftState& state,
    double pitch_direction) {
    const double inertia = std::max(
        1.0,
        config.mass_kg * std::pow(config.mean_aerodynamic_chord_m * 5.0, 2.0) / 3.0);
    const double pitch_rate = std::isfinite(state.pitch_rate)
        ? state.pitch_rate * DEGREES_TO_RADIANS
        : 0.0;
    const double angle_of_attack = std::isfinite(state.angle_of_attack)
        ? state.angle_of_attack
        : 5.0;
    const double braking_elevator = pitch_direction * FEP_MAX_PITCH_CORRECTION_COMMAND;
    const double pitching_moment_coefficient =
        -0.02 * (angle_of_attack - 5.0) - 0.05 * braking_elevator;
    const double pitching_moment = pitching_moment_coefficient * dynamicPressureForState(state) *
        config.wing_area_m2 * config.mean_aerodynamic_chord_m - 4.0 * inertia * pitch_rate;
    const double angular_acceleration_deg_s2 =
        (pitching_moment / inertia) * RADIANS_TO_DEGREES;
    return std::max(
        MIN_PREDICTED_ANGULAR_DECELERATION_DEG_S2,
        -pitch_direction * angular_acceleration_deg_s2);
}

double predictAttitudePeak(
    double absolute_angle,
    double outward_rate,
    double braking_deceleration_deg_s2) {
    if (!std::isfinite(absolute_angle) || !std::isfinite(outward_rate) ||
        outward_rate <= 0.0) {
        return std::max(0.0, absolute_angle);
    }

    const double response_distance = outward_rate * FEP_ATTITUDE_RESPONSE_DELAY_SEC;
    const double braking_distance = outward_rate * outward_rate /
        (2.0 * std::max(MIN_PREDICTED_ANGULAR_DECELERATION_DEG_S2,
                        braking_deceleration_deg_s2));
    return absolute_angle + response_distance + braking_distance +
        ATTITUDE_RESPONSE_UNCERTAINTY_MARGIN_DEG;
}

double predictPitchUpPeak(
    const AircraftConfiguration& config,
    const AircraftState& state) {
    const double pitch_rate = std::isfinite(state.pitch_rate) ? state.pitch_rate : 0.0;
    const double pitch = std::isfinite(state.attitude.pitch) ? state.attitude.pitch : 0.0;
    if (pitch_rate <= 0.0) {
        return pitch;
    }
    const double deceleration = predictPitchBrakingDeceleration(config, state, 1.0);
    return pitch + predictAttitudePeak(0.0, pitch_rate, deceleration);
}

double predictPitchDownPeak(
    const AircraftConfiguration& config,
    const AircraftState& state) {
    const double pitch_rate = std::isfinite(state.pitch_rate) ? state.pitch_rate : 0.0;
    const double pitch = std::isfinite(state.attitude.pitch) ? state.attitude.pitch : 0.0;
    if (pitch_rate >= 0.0) {
        return pitch;
    }
    const double deceleration = predictPitchBrakingDeceleration(config, state, -1.0);
    return pitch - predictAttitudePeak(0.0, -pitch_rate, deceleration);
}

double combineBankProtectionCommand(
    double requested_command,
    double protection_command,
    double bank_direction,
    double protection_ratio) {
    if (bank_direction * requested_command > 0.0) {
        requested_command *= std::max(0.0, 1.0 - 2.0 * protection_ratio);
        requested_command += protection_command;
    } else if (bank_direction > 0.0) {
        requested_command = std::min(requested_command, protection_command);
    } else {
        requested_command = std::max(requested_command, protection_command);
    }

    return std::clamp(requested_command, -1.0, 1.0);
}

bool applyRecoveryTrajectoryCommands(
    ControlCommands& commands,
    const RecoveryTrajectory& trajectory,
    double elapsed_sec) {
    if (!trajectory.feasible || trajectory.waypoints.empty() ||
        !std::isfinite(elapsed_sec)) {
        return false;
    }

    const auto& waypoints = trajectory.waypoints;
    for (size_t i = 0; i < waypoints.size(); ++i) {
        const auto& waypoint = waypoints[i];
        const auto& required = waypoint.required_commands;
        if (!std::isfinite(waypoint.time_sec) ||
            (i > 0 && waypoint.time_sec < waypoints[i - 1].time_sec) ||
            !std::isfinite(required.elevator) ||
            !std::isfinite(required.aileron) ||
            !std::isfinite(required.rudder) ||
            !std::isfinite(required.throttle)) {
            return false;
        }
    }

    const double trajectory_time = std::max(0.0, elapsed_sec);
    size_t right_index = waypoints.size() - 1;
    for (size_t i = 0; i < waypoints.size(); ++i) {
        if (waypoints[i].time_sec >= trajectory_time) {
            right_index = i;
            break;
        }
    }

    const size_t left_index = right_index == 0 ? 0 : right_index - 1;
    const auto& left = waypoints[left_index];
    const auto& right = waypoints[right_index];
    const double interval = right.time_sec - left.time_sec;
    const double fraction = interval > 0.0
        ? std::clamp((trajectory_time - left.time_sec) / interval, 0.0, 1.0)
        : 1.0;
    const auto interpolate = [fraction](double start, double end) {
        return start + (end - start) * fraction;
    };

    commands.elevator = std::clamp(
        interpolate(left.required_commands.elevator, right.required_commands.elevator),
        -1.0, 1.0);
    commands.aileron = std::clamp(
        interpolate(left.required_commands.aileron, right.required_commands.aileron),
        -1.0, 1.0);
    commands.rudder = std::clamp(
        interpolate(left.required_commands.rudder, right.required_commands.rudder),
        -1.0, 1.0);
    commands.throttle = std::clamp(
        interpolate(left.required_commands.throttle, right.required_commands.throttle),
        0.0, 1.0);
    commands.valid = true;
    return true;
}

} // namespace

StandardFEP::StandardFEP(const AircraftConfiguration& config, WarningSystem* warning_system,
                         RecoveryClock recovery_clock,
                         std::shared_ptr<StickShaker> stick_shaker)
    : enabled_(true), aircraft_config_(config), warning_system_(warning_system),
      envelope_calculator_(std::make_unique<FlightEnvelopeCalculator>(config)),
      bank_angle_coordinator_(std::make_unique<FEPBankAngleCoordinator>(config)),
      load_factor_coordinator_(std::make_unique<FEPLoadFactorCoordinator>(config, this)),
      pitch_coordinator_(std::make_unique<FEPPitchCoordinator>(config, this, nullptr)),
      intervention_logic_(std::make_unique<FEPInterventionLogic>(config)),
      fep_overspeed_calculator_(std::make_unique<FEPOverspeedPitchCalculator>(config)),
      aoa_response_model_(std::make_unique<FEPAoAResponseModel>(config)),
      recovery_trajectory_optimizer_(std::make_unique<FEPRecoveryTrajectoryOptimizer>(config)),
      dynamic_margin_adjuster_(std::make_unique<FEPDynamicMarginAdjuster>(config)),
      degraded_mode_controller_(std::make_unique<FEPDegradedModeController>(config)),
      pitch_authority_enforcer_(std::make_unique<PitchAuthorityReserveEnforcer>(config)),
      pitch_authority_enforcement_enabled_(true),
      last_aoa_control_error_deg_(std::numeric_limits<double>::quiet_NaN()),
      stick_shaker_(std::move(stick_shaker)), visual_warnings_active_(false),
      overspeed_warning_active_(false),
      vmo_protection_active_(false),
      pilot_override_active_(false), pilot_override_blend_factor_(0.0),
      recovery_trajectory_active_(false),
      recovery_clock_(recovery_clock ? std::move(recovery_clock) : [] {
          return std::chrono::steady_clock::now();
      }),
      recovery_timeout_occurred_(false),
      dynamic_margins_enabled_(true) {
    
    // Initialize limits using the aircraft configuration
    const auto& envelope = config.envelope_limits;
    
    limits_.push_back({LimitType::MIN_SPEED, 
                      envelope.min_speed_knots.soft_limit,
                      envelope.min_speed_knots.hard_limit,
                      0.0, false, false, "Minimum Airspeed"});
                      
    limits_.push_back({LimitType::MAX_SPEED,
                      envelope.max_speed_knots.soft_limit,
                      envelope.max_speed_knots.hard_limit,
                      0.0, false, false, "Maximum Airspeed"});
                      
    limits_.push_back({LimitType::MAX_AOA,
                      envelope.max_aoa_deg.soft_limit,
                      envelope.max_aoa_deg.hard_limit,
                      0.0, false, false, "Maximum Angle of Attack"});
                      
    limits_.push_back({LimitType::MIN_AOA,
                      envelope.min_aoa_deg.soft_limit,
                      envelope.min_aoa_deg.hard_limit,
                      0.0, false, false, "Minimum Angle of Attack"});
                      
    limits_.push_back({LimitType::MAX_BANK_ANGLE,
                      envelope.max_bank_angle_deg.soft_limit,
                      envelope.max_bank_angle_deg.hard_limit,
                      0.0, false, false, "Maximum Bank Angle"});
                      
    limits_.push_back({LimitType::MAX_PITCH_UP,
                      envelope.max_pitch_up_deg.soft_limit,
                      envelope.max_pitch_up_deg.hard_limit,
                      0.0, false, false, "Maximum Pitch Up"});
                      
    limits_.push_back({LimitType::MAX_PITCH_DOWN,
                      envelope.max_pitch_down_deg.soft_limit,
                      envelope.max_pitch_down_deg.hard_limit,
                      0.0, false, false, "Maximum Pitch Down"});
                      
    limits_.push_back({LimitType::MAX_LOAD_FACTOR,
                      envelope.max_load_factor_g.soft_limit,
                      envelope.max_load_factor_g.hard_limit,
                      0.0, false, false, "Maximum Load Factor"});
                      
    limits_.push_back({LimitType::MIN_LOAD_FACTOR,
                      envelope.min_load_factor_g.soft_limit,
                      envelope.min_load_factor_g.hard_limit,
                      0.0, false, false, "Minimum Load Factor"});
    
    refreshInterventionLimits();

    // Initialize protection statuses for each limit type
    for (const auto& limit : limits_) {
        ProtectionStatus status;
        status.system = limitTypeToProtectionSystem(limit.type);
        status.priority = ProtectionPriority::NONE;
        status.active = false;
        status.activation_time = std::chrono::steady_clock::now();
        status.reason = "Initialized";
        
        protection_statuses_[limit.type] = status;
    }
    
    // Initialize timing tracking
    last_update_time_ = std::chrono::steady_clock::now();
}

StandardFEP::~StandardFEP() {
    if (stick_shaker_) {
        stick_shaker_->setRequest(StickShaker::RequestSource::FEP, false);
    }
    if (fdr_logger_) {
        fdr_logger_->shutdown();
    }
}

StatusCode StandardFEP::setFlightDataRecorder(
    std::shared_ptr<FlightDataRecorderInterface> fdr_interface) {
    if (!fdr_interface) {
        return StatusCode::INVALID_PARAMETER;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (fdr_logger_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    if (!fdr_interface->isHealthy()) {
        return StatusCode::NOT_INITIALIZED;
    }

    auto logger = createFEPFlightDataLogger(std::move(fdr_interface));
    if (!logger) {
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }

    FEPFlightDataLoggerConfig logger_config;
    logger_config.enable_activation_logging = true;
    logger_config.enable_parameter_logging = true;
    logger_config.enable_aircraft_state_logging = true;
    logger_config.min_event_interval_ms = 0;

    const StatusCode logger_status = logger->initialize(logger_config);
    if (logger_status != StatusCode::SUCCESS) {
        return logger_status;
    }

    fdr_logger_ = std::move(logger);
    return StatusCode::SUCCESS;
}

StatusCode StandardFEP::initialize() {
    std::unique_lock<std::mutex> lock(mutex_);

    std::string envelope_validation_error;
    if (!validateEnvelopeLimits(aircraft_config_.envelope_limits,
                                &envelope_validation_error) ||
        !validateStallProtectionParameters(aircraft_config_.stall_params,
                                           &envelope_validation_error)) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Invalid aircraft envelope configuration: " +
                         envelope_validation_error);
        return StatusCode::INVALID_CONFIGURATION;
    }

    if (!aoa_response_model_->isConfigurationValid()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Invalid angle of attack response configuration");
        return StatusCode::INVALID_CONFIGURATION;
    }

    const double configured_vmo = aircraft_config_.envelope_limits.max_operating_speed;
    const double configured_vmo_margin =
        aircraft_config_.envelope_limits.vmo_overspeed_margin_knots;
    if (!std::isfinite(configured_vmo) || !std::isfinite(configured_vmo_margin) ||
        configured_vmo <= 0.0 ||
        configured_vmo_margin < REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS ||
        configured_vmo_margin >= configured_vmo) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Invalid VMO protection configuration. The configured margin must be at least " +
                     std::to_string(REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS) +
                     " knots and below VMO.");
        return StatusCode::INVALID_CONFIGURATION;
    }
    
    // Reset all limit flags
    for (auto& limit : limits_) {
        limit.approaching = false;
        limit.exceeding = false;
    }
    refreshInterventionLimits();
    bank_coordination_log_active_ = false;
    aoa_accuracy_log_active_ = false;
    
    // Initialize bank angle coordinator
    if (bank_angle_coordinator_) {
        StatusCode coord_status = bank_angle_coordinator_->initialize();
        if (coord_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize bank angle coordinator");
            return coord_status;
        }
    }

    // Initialize load factor coordinator
    if (load_factor_coordinator_) {
        lock.unlock();
        StatusCode load_factor_status = load_factor_coordinator_->initialize();
        lock.lock();
        if (load_factor_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize load factor coordinator");
            return load_factor_status;
        }
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "FEP load factor coordination initialized");
    }

    // Initialize pitch coordinator for cross system pitch protection
    if (pitch_coordinator_) {
        if (pitch_authority_enforcer_) {
            pitch_coordinator_ = std::make_unique<FEPPitchCoordinator>(
                aircraft_config_, this, pitch_authority_enforcer_.get());
        }
        StatusCode pitch_coord_status = pitch_coordinator_->initialize();
        if (pitch_coord_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize pitch coordinator");
            return pitch_coord_status;
        }
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "FEP pitch coordination initialized with cross system integration");
    }

    // Reset protection statuses
    fdr_logged_activation_limits_.clear();
    for (auto& [type, status] : protection_statuses_) {
        status.priority = ProtectionPriority::NONE;
        status.active = false;
        status.activation_time = std::chrono::steady_clock::now();
        status.reason = "Initialized";
    }
    
    // Clear other protection systems
    other_protection_systems_.clear();
    
    // Reset timing tracking
    last_update_time_ = std::chrono::steady_clock::now();
    last_aoa_control_error_deg_ = std::numeric_limits<double>::quiet_NaN();
    intervention_timing_ = {};
    last_applied_protection_limit_mask_ = 0;
    overspeed_warning_active_ = false;
    vmo_protection_active_ = false;
    recovery_monitor_active_ = false;
    recovery_trajectory_active_ = false;
    recovery_timeout_occurred_ = false;
    recovery_deadline_action_active_ = false;
    recovery_timeout_count_ = 0;
    current_recovery_trajectory_ = RecoveryTrajectory{};
    
    // Initialize envelope calculator
    StatusCode calc_status = envelope_calculator_->initialize();
    if (calc_status != StatusCode::SUCCESS) {
        std::cout << "Failed to initialize envelope calculator" << std::endl;
        return calc_status;
    }

    // Initialize intervention logic
    StatusCode intervention_status = intervention_logic_->initialize();
    if (intervention_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to initialize FEP intervention logic");
        return intervention_status;
    }

    // Initialize overspeed pitch calculator
    StatusCode overspeed_status = fep_overspeed_calculator_->initialize();
    if (overspeed_status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to initialize FEP overspeed pitch calculator");
        return overspeed_status;
    }

    // Initialize recovery trajectory optimizer
    if (recovery_trajectory_optimizer_) {
        StatusCode recovery_status = recovery_trajectory_optimizer_->initialize();
        if (recovery_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize FEP recovery trajectory optimizer");
            return recovery_status;
        }

        // Register callback to track recovery trajectory updates
        recovery_trajectory_optimizer_->registerTrajectoryCallback(
            [this](const RecoveryTrajectory& trajectory) {
                current_recovery_trajectory_ = trajectory;
                recovery_trajectory_start_time_ = recovery_clock_();

                AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                           "Recovery trajectory computed: " + trajectory.recovery_strategy +
                           ", time=" + std::to_string(trajectory.total_time_sec) + "s" +
                           ", alt_loss=" + std::to_string(trajectory.altitude_loss_ft) + "ft");
            }
        );
    }

    // Initialize dynamic margin adjuster
    if (dynamic_margin_adjuster_) {
        StatusCode margin_status = dynamic_margin_adjuster_->initialize();
        if (margin_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize FEP dynamic margin adjuster");
            return margin_status;
        }
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "FEP dynamic margin adjustment initialized");
    }

    // Initialize FEP warnings if warning system is available
    if (warning_system_) {
        StatusCode status = initializeFEPWarnings();
        if (status != StatusCode::OK) {
            std::cout << "Failed to initialize FEP warnings" << std::endl;
            return status;
        }
    }
    
    // Initialize stick shaker hardware
    if (!stick_shaker_) {
        stick_shaker_ = createStickShaker();
    }
    if (stick_shaker_) {
        // Configure stick shaker per requirements (5 knot margin)
        stick_shaker_->setThresholdMargin(5.0);
        
        // Run self-test
        StatusCode shaker_status = stick_shaker_->runSelfTest();
        if (shaker_status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, 
                          "Stick shaker self-test failed, continuing with degraded mode");
        }
    }
    
    // Initialize external warning interface for master caution/warning lights
    external_warning_ = createExternalWarningInterface();
    if (external_warning_) {
        ExternalWarningConfig ext_config;
        ext_config.max_propagation_delay = std::chrono::milliseconds(100);
        ext_config.max_acknowledgment_time = std::chrono::milliseconds(5000);
        ext_config.enable_redundant_transmission = true;
        ext_config.enable_performance_monitoring = true;
        
        StatusCode ext_status = external_warning_->initialize(ext_config);
        if (ext_status != StatusCode::SUCCESS) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "External warning interface initialization failed");
        } else {
            // Register FEP-specific warnings
            external_warning_->registerWarning("FEP_STALL_WARNING",
                                             MasterCautionPriority::WARNING,
                                             "STALL WARNING - FEP ACTIVE");
            external_warning_->registerWarning("FEP_OVERSPEED_WARNING",
                                             MasterCautionPriority::WARNING,
                                             "OVERSPEED WARNING - FEP ACTIVE");
            external_warning_->registerWarning("FEP_ENVELOPE_CAUTION",
                                             MasterCautionPriority::CAUTION,
                                             "ENVELOPE PROTECTION ACTIVE");
            // PR-FEP-06: Recovery timeout warning for 5 second enforcement
            external_warning_->registerWarning("FEP_RECOVERY_TIMEOUT",
                                             MasterCautionPriority::CAUTION,
                                             "FEP RECOVERY TIMEOUT - EXCEEDED 5 SEC");
        }
    }
    
    // Initialize pilot override manager
    pilot_override_manager_ = std::make_unique<PilotOverrideManager>(aircraft_config_);
    if (pilot_override_manager_) {
        StatusCode override_status = pilot_override_manager_->initialize();
        if (override_status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Pilot override manager initialization failed");
        } else {
            // Configure override detection
            OverrideDetectionConfig det_config;
            det_config.elevator_force_thresholds[FlightPhase::CRUISE] = 20.0;  // 20 lbs force
            det_config.aileron_force_thresholds[FlightPhase::CRUISE] = 15.0;   // 15 lbs force
            det_config.detection_timeout = std::chrono::milliseconds(100);     // 100ms detection per DO-178C
            det_config.confirmation_time = std::chrono::milliseconds(50);      // 50ms confirmation
            det_config.enable_tactile_feedback = true;

            // Configure graceful transition
            OverrideTransitionConfig trans_config;
            trans_config.fade_out_duration = std::chrono::milliseconds(1000);  // 1s transition
            trans_config.enable_smooth_handover = true;
            trans_config.preserve_trim_state = true;
            trans_config.enable_command_blending = true;
            trans_config.max_attitude_deviation_deg = 5.0;  // 5 degree max during transition

            pilot_override_manager_->configure(det_config, trans_config);

            // Set callback for override state changes
            pilot_override_manager_->setOverrideStateCallback(
                [this](const OverrideState& state) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    pilot_override_active_ = state.is_active;
                    pilot_override_blend_factor_ = state.transition_progress;

                    if (state.is_active) {
                        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                                   "Pilot override detected - transitioning control");
                    }
                }
            );
        }
    }

    // Initialize FEP Warning Coordinator
    // This centralizes all FEP visual/aural warning management including:
    // - Stick shaker activation for multiple envelope conditions
    // - Explicit caution light states for each protection mode
    // - Master caution/warning light coordination
    // - DO-178C Section 4.2 timing validation (200ms intervention requirement)
    if (warning_system_ && external_warning_ && stick_shaker_) {
        fep_warning_coordinator_ = std::make_unique<FEPWarningCoordinator>(
            warning_system_,
            external_warning_.get(),
            stick_shaker_.get()
        );

        StatusCode coordinator_status = fep_warning_coordinator_->initialize();
        if (coordinator_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize FEP Warning Coordinator");
            return coordinator_status;
        }

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "FEP Warning Coordinator initialized - full caution light integration active");
    } else {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "FEP Warning Coordinator not initialized - missing required components");
    }

    // Initialize timing tracking
    last_warning_update_ = std::chrono::steady_clock::now();

    // Initialize SR-FEP-06 Degraded Mode Controller
    // This enables FEP to continue protection with single sensor failures
    if (degraded_mode_controller_) {
        StatusCode degraded_status = degraded_mode_controller_->initialize();
        if (degraded_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize FEP Degraded Mode Controller");
            return degraded_status;
        }

        // Set up callbacks for degraded mode notifications
        degraded_mode_controller_->setDegradedModeCallback(
            [](const FEPDegradedModeState& state) {
                if (state.is_degraded) {
                    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                                  std::string("SR-FEP-06: FEP entering degraded mode: ") + state.summary);
                } else {
                    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                               "SR-FEP-06: FEP returning to normal operation");
                }
            });

        degraded_mode_controller_->setSensorFailureCallback(
            [](FEPSensorType sensor, const std::string& reason) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                              std::string("SR-FEP-06: Sensor failure detected: ") +
                              sensorTypeToString(sensor) + ": " + reason);
            });

        degraded_mode_controller_->setProtectionStatusCallback(
            [](bool available, const std::string& reason) {
                if (!available) {
                    AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                                std::string("SR-FEP-06: Protection availability changed: ") + reason);
                }
            });

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "SR-FEP-06: Degraded Mode Controller initialized - single sensor failure protection enabled");
    }

    return StatusCode::OK;
}

DynamicMargins StandardFEP::calculateDynamicMarginsForState(const AircraftState& state) {
    if (!dynamic_margins_enabled_ || !dynamic_margin_adjuster_) {
        return dynamic_margin_adjuster_ ?
            dynamic_margin_adjuster_->getBaselineMargins() : DynamicMargins();
    }

    FlightConditionFactors flight_factors;
    flight_factors.phase = state.flight_phase;
    flight_factors.turbulence = state.environmental_condition;
    flight_factors.icing_detected = state.icing_detected;
    flight_factors.windshear_detected = state.windshear_detected;
    flight_factors.heavy_rain = state.heavy_rain;
    flight_factors.gust_intensity = state.gust_intensity;
    flight_factors.sensor_degradation = state.sensor_degradation;
    flight_factors.system_health = state.system_health;

    AircraftConfigFactors config_factors;
    config_factors.flaps_extended = state.flaps_extended;
    config_factors.flap_position = state.flap_position;
    config_factors.gear_extended = state.gear_extended || state.gear_down;
    config_factors.weight_ratio = state.weight_kg / aircraft_config_.mass_kg;
    config_factors.cg_position_percent = state.cg_position;
    config_factors.high_altitude = state.altitude > 35000.0;

    return dynamic_margin_adjuster_->calculateDynamicMargins(
        state, flight_factors, config_factors);
}

void StandardFEP::applyCoordinatedStallThresholds(
    DynamicEnvelopeLimits& limits) const {
    const auto& thresholds = coordinated_stall_thresholds_;
    if (!thresholds.valid ||
        thresholds.state_timestamp != current_state_.timestamp ||
        thresholds.configuration_timestamp !=
            current_state_.aircraft_configuration_timestamp) {
        return;
    }

    if (std::isfinite(thresholds.critical_aoa_deg)) {
        limits.critical_stall_aoa = std::min(
            limits.critical_stall_aoa, thresholds.critical_aoa_deg);
        limits.max_aoa = std::min(limits.max_aoa, limits.critical_stall_aoa);
    }
    if (std::isfinite(thresholds.warning_aoa_deg)) {
        limits.stick_shaker_aoa = std::min(
            limits.stick_shaker_aoa, thresholds.warning_aoa_deg);
    }
    if (std::isfinite(thresholds.protection_aoa_deg)) {
        limits.stick_pusher_aoa = std::min(
            limits.stick_pusher_aoa, thresholds.protection_aoa_deg);
    }
    if (std::isfinite(thresholds.stall_speed_knots) &&
        thresholds.stall_speed_knots > 0.0) {
        limits.vstall_current = std::max(
            limits.vstall_current, thresholds.stall_speed_knots);
        limits.min_speed = std::max(
            limits.min_speed,
            limits.vstall_current * FlightEnvelopeCalculator::STALL_MARGIN_FACTOR);
    }
}

void StandardFEP::refreshDynamicLimits(const DynamicEnvelopeLimits& dynamic_limits) {
    const DynamicMargins adaptive_margins = calculateDynamicMarginsForState(current_state_);
    const auto& configured = aircraft_config_.envelope_limits;
    const bool lift_limited_load_envelope_collapsed =
        !std::isfinite(dynamic_limits.max_load_factor) ||
        !std::isfinite(dynamic_limits.min_load_factor) ||
        dynamic_limits.max_load_factor <= dynamic_limits.min_load_factor +
            LOAD_FACTOR_ENVELOPE_COLLAPSE_EPSILON_G;
    const bool warning_reaches_nominal_load =
        dynamic_limits.max_load_factor - adaptive_margins.max_load_factor_warning_margin <= 1.0 ||
        dynamic_limits.min_load_factor + adaptive_margins.min_load_factor_warning_margin >= 1.0;

    // Update limit values with dynamic calculations and adaptive margins
    for (auto& limit : limits_) {
        auto custom_limit = custom_limit_overrides_.find(limit.type);
        if (custom_limit != custom_limit_overrides_.end()) {
            limit.soft_limit = custom_limit->second.soft_limit;
            limit.hard_limit = custom_limit->second.hard_limit;
            if (limit.type == LimitType::MAX_AOA) {
                limit.hard_limit = std::min(dynamic_limits.max_aoa, limit.hard_limit);
                limit.soft_limit = std::min(limit.hard_limit, limit.soft_limit);
            }
        } else {
            switch (limit.type) {
                case LimitType::MIN_SPEED: {
                    limit.hard_limit = std::max(
                        dynamic_limits.min_speed,
                        configured.min_speed_knots.hard_limit);
                    limit.soft_limit = std::max({
                        configured.min_speed_knots.soft_limit,
                        dynamic_limits.min_speed +
                            adaptive_margins.min_speed_warning_margin_kts,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_SPEED: {
                    limit.hard_limit = std::min(
                        dynamic_limits.max_speed,
                        configured.max_speed_knots.hard_limit);
                    limit.soft_limit = std::min({
                        configured.max_speed_knots.soft_limit,
                        limit.hard_limit - adaptive_margins.max_speed_warning_margin_kts,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_AOA: {
                    limit.hard_limit = std::min(
                        dynamic_limits.max_aoa,
                        configured.max_aoa_deg.hard_limit);
                    limit.soft_limit = std::min({
                        configured.max_aoa_deg.soft_limit,
                        dynamic_limits.stick_shaker_aoa,
                        limit.hard_limit - adaptive_margins.max_aoa_warning_margin_deg});
                    break;
                }
                case LimitType::MIN_AOA: {
                    limit.hard_limit = std::max(
                        dynamic_limits.min_aoa,
                        configured.min_aoa_deg.hard_limit);
                    limit.soft_limit = std::max({
                        configured.min_aoa_deg.soft_limit,
                        limit.hard_limit + adaptive_margins.min_aoa_warning_margin_deg,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_BANK_ANGLE: {
                    limit.hard_limit = std::min(
                        dynamic_limits.max_bank_angle,
                        configured.max_bank_angle_deg.hard_limit);
                    limit.soft_limit = std::min({
                        configured.max_bank_angle_deg.soft_limit,
                        limit.hard_limit - adaptive_margins.max_bank_warning_margin_deg,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_PITCH_UP: {
                    limit.hard_limit = std::min(
                        dynamic_limits.max_pitch_up,
                        configured.max_pitch_up_deg.hard_limit);
                    limit.soft_limit = std::min({
                        configured.max_pitch_up_deg.soft_limit,
                        limit.hard_limit -
                            adaptive_margins.max_pitch_up_warning_margin_deg,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_PITCH_DOWN: {
                    limit.hard_limit = std::max(
                        dynamic_limits.max_pitch_down,
                        -std::abs(configured.max_pitch_down_deg.hard_limit));
                    limit.soft_limit = std::max({
                        -std::abs(configured.max_pitch_down_deg.soft_limit),
                        limit.hard_limit +
                            adaptive_margins.max_pitch_down_warning_margin_deg,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MAX_LOAD_FACTOR: {
                    if (lift_limited_load_envelope_collapsed) {
                        limit.soft_limit = configured.max_load_factor_g.soft_limit;
                        limit.hard_limit = configured.max_load_factor_g.hard_limit;
                        break;
                    }
                    limit.hard_limit = std::min(
                        dynamic_limits.max_load_factor,
                        configured.max_load_factor_g.hard_limit);
                    limit.soft_limit = std::min({
                        configured.max_load_factor_g.soft_limit,
                        warning_reaches_nominal_load ? limit.hard_limit :
                            limit.hard_limit - adaptive_margins.max_load_factor_warning_margin,
                        limit.hard_limit});
                    break;
                }
                case LimitType::MIN_LOAD_FACTOR: {
                    if (lift_limited_load_envelope_collapsed) {
                        limit.soft_limit = configured.min_load_factor_g.soft_limit;
                        limit.hard_limit = configured.min_load_factor_g.hard_limit;
                        break;
                    }
                    limit.hard_limit = std::max(
                        dynamic_limits.min_load_factor,
                        configured.min_load_factor_g.hard_limit);
                    limit.soft_limit = std::max({
                        configured.min_load_factor_g.soft_limit,
                        warning_reaches_nominal_load ? limit.hard_limit :
                            limit.hard_limit + adaptive_margins.min_load_factor_warning_margin,
                        limit.hard_limit});
                    break;
                }
            }
        }
    }
}

StatusCode StandardFEP::update(const AircraftState& state) {
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    if (last_airspeed_backup_timestamp_ != TimePoint{} &&
        state.timestamp <= last_airspeed_backup_timestamp_) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (external_publication_updates_.load(std::memory_order_acquire)) {
        if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
            state.timestamp == TimePoint{}) {
            return StatusCode::ERROR_INVALID_SOURCE;
        }
        if (state.timestamp < last_external_publication_timestamp_) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        if (sameFEPInputState(state, last_external_publication_state_)) {
            return StatusCode::OK;
        }
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    const auto result = updateState(state);
    if (result == StatusCode::OK) last_airspeed_backup_timestamp_ = {};
    return result;
}

StatusCode StandardFEP::updateFromAirspeedBackup(const AircraftState& state) {
    if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        state.sensor_validity_flags != 0 || !state.sensor_status.all_aoa_invalid ||
        state.sensor_status.any_aoa_valid || std::isfinite(state.angle_of_attack) ||
        !state.sensor_status.any_airspeed_valid || !std::isfinite(state.airspeed) ||
        state.airspeed < 40.0 || state.airspeed > 500.0) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    if (!AircraftStatePublisher::isFreshForControl(state) ||
        state.timestamp < last_airspeed_backup_timestamp_) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (state.timestamp == last_airspeed_backup_timestamp_) return StatusCode::OK;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (current_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
            current_state_.timestamp > state.timestamp) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
    }
    const auto result = updateState(state);
    if (result == StatusCode::OK) last_airspeed_backup_timestamp_ = state.timestamp;
    return result;
}

StatusCode StandardFEP::updateFromValidatedPublication(
    const AircraftStatePublication& publication) {
    const auto now = std::chrono::steady_clock::now();
    const auto& metadata = publication.metadata;
    if (publication.sequence_number == 0 ||
        publication.published_at == TimePoint{} ||
        publication.published_at < publication.state.timestamp ||
        publication.published_at > now ||
        !AircraftStatePublisher::isValidPublication(
            publication.state, metadata) ||
        metadata.fusion_time != publication.state.timestamp ||
        metadata.quality_factor <= 0.0 || metadata.confidence <= 0.0 ||
        metadata.contributing_sources.empty() || metadata.contributing_sources.size() > 2 ||
        metadata.source_quality.size() > 3 || metadata.source_id.empty() ||
        metadata.source_id != metadata.contributing_sources.front() ||
        std::any_of(metadata.contributing_sources.begin(),
                    metadata.contributing_sources.end(),
                    [](const std::string& source_id) { return source_id.empty(); })) {
        return StatusCode::ERROR_INVALID_SOURCE;
    }
    for (const auto& source : metadata.contributing_sources) {
        const auto matches = [&](const auto& entry) { return entry.source_id == source; };
        const auto quality = std::find_if(metadata.source_quality.begin(), metadata.source_quality.end(), matches);
        if (std::count(metadata.contributing_sources.begin(), metadata.contributing_sources.end(), source) != 1 ||
            std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(), source) !=
                metadata.rejected_sources.end() ||
            quality == metadata.source_quality.end() || !quality->valid ||
            quality->quality_factor < metadata.quality_factor ||
            std::count_if(metadata.source_quality.begin(), metadata.source_quality.end(), matches) != 1) {
            return StatusCode::ERROR_INVALID_SOURCE;
        }
    }
    if (!AircraftStatePublisher::hasValidCriticalSensors(publication.state)) {
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    const auto accepted_at = std::chrono::steady_clock::now();
    if (publication.state.timestamp <= last_airspeed_backup_timestamp_ ||
        !AircraftStatePublisher::isFreshForControl(publication.state, accepted_at)) {
        return StatusCode::ERROR_TIMING_VIOLATION;
    }
    if (external_publication_updates_.load(std::memory_order_acquire)) {
        if (publication.sequence_number == last_external_publication_sequence_ &&
            publication.state.timestamp == last_external_publication_timestamp_) {
            return sameFEPInputState(
                       publication.state, last_external_publication_state_)
                ? StatusCode::OK
                : StatusCode::ERROR_INVALID_SOURCE;
        }
        if (publication.sequence_number <= last_external_publication_sequence_ ||
            publication.state.timestamp <= last_external_publication_timestamp_) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
    } else {
        std::lock_guard<std::mutex> lock(mutex_);
        if (current_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
            current_state_.timestamp > publication.state.timestamp) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
    }

    const StatusCode status = updateState(publication.state);
    if (status == StatusCode::OK) {
        last_airspeed_backup_timestamp_ = {};
        last_external_publication_sequence_ = publication.sequence_number;
        last_external_publication_timestamp_ = publication.state.timestamp;
        last_external_publication_state_ = publication.state;
        external_publication_updates_.store(true, std::memory_order_release);
    }
    return status;
}

bool StandardFEP::usesExternalPublicationUpdates() const {
    return external_publication_updates_.load(std::memory_order_acquire);
}

bool StandardFEP::isProtectionStateCurrentFor(const AircraftState& state) const {
    // The FCC must not wait behind a late envelope update or warning driver.
    std::unique_lock<std::mutex> writer_lock(writer_guard_mutex_, std::try_to_lock);
    if (!writer_lock || !external_publication_updates_.load(std::memory_order_acquire)) {
        return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (!AircraftStatePublisher::isFreshForControl(state, now)) {
        return false;
    }
    if (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
        last_airspeed_backup_timestamp_ != TimePoint{} ||
        state.timestamp == TimePoint{} ||
        state.timestamp > last_external_publication_timestamp_ ||
        !AircraftStatePublisher::isFreshForControl(
            last_external_publication_state_, now)) {
        return false;
    }
    return state.timestamp < last_external_publication_timestamp_ ||
           sameFEPInputState(state, last_external_publication_state_);
}

StatusCode StandardFEP::updateState(const AircraftState& state) {
    std::unique_lock<std::mutex> lock(mutex_);

    // Record update time for timing certification
    const auto update_start_time = std::chrono::steady_clock::now();
    const double elapsed_since_last_update = std::chrono::duration<double>(
        update_start_time - last_update_time_).count();
    last_update_time_ = update_start_time;

    // Store the current state
    current_state_ = state;
    const bool published_state_is_authoritative =
        current_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE;
    const bool published_configuration_valid =
        published_state_is_authoritative && state.aircraft_configuration_valid;
    if (!published_configuration_valid && current_configuration_.valid &&
        isConfigurationChangeInterfaceActive()) {
        applyEnvelopeConfiguration(current_state_, current_configuration_);
    }
    if ((!std::isfinite(current_state_.weight_kg) || current_state_.weight_kg <= 0.0) &&
        std::isfinite(current_state_.weight) && current_state_.weight > 0.0) {
        current_state_.weight_kg = current_state_.weight;
    }
    current_state_.nz = current_state_.normalLoadFactorG();
    current_state_.load_factor_g = current_state_.nz;

    // SR-FEP-06: Update degraded mode controller with sensor status
    // This enables FEP to continue protection with single sensor failures
    if (degraded_mode_controller_) {
        StatusCode degraded_status = degraded_mode_controller_->updateSensorStatus(current_state_);
        if (degraded_status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "SR-FEP-06: Failed to update degraded mode controller");
        }

        if (degraded_mode_controller_->isInDegradedMode()) {
            // Use selected validated channels for protection calculations
            // whenever any critical sensor is degraded or has failed, unless
            // this state has already been accepted by the publication path.
            const FEPFusedSensorValues fused =
                degraded_mode_controller_->getFusedSensorValues();

            if (!published_state_is_authoritative) {
                if (fused.airspeed_valid && std::isfinite(fused.airspeed_kts)) {
                    current_state_.airspeed = fused.airspeed_kts;
                }
                if (fused.aoa_valid && std::isfinite(fused.aoa_deg)) {
                    current_state_.angle_of_attack = fused.aoa_deg;
                }
                if (fused.bank_angle_valid && std::isfinite(fused.bank_angle_deg)) {
                    current_state_.attitude.roll = fused.bank_angle_deg;
                    current_state_.bank_angle = fused.bank_angle_deg;
                }
                if (fused.pitch_valid && std::isfinite(fused.pitch_angle_deg)) {
                    current_state_.attitude.pitch = fused.pitch_angle_deg;
                }
                if (fused.load_factor_valid && std::isfinite(fused.load_factor_g)) {
                    current_state_.load_factor_g = fused.load_factor_g;
                    current_state_.nz = fused.load_factor_g;
                    current_state_.normal_acceleration_valid = true;
                }
            }

            if (!fused.protection_feasible) {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                            "SR-FEP-06: Insufficient sensors for protection, "
                            "FEP operating with reduced capability");
            }
        }
    }
    
    if (redundant_monitoring_) {
        // Keep voting for diagnostics without replacing the accepted control state.
        const auto apply_voted_value = [published_state_is_authoritative](
            const VotedMeasurement& measurement, double& target) {
            if (!published_state_is_authoritative && !measurement.monitoring_only &&
                measurement.valid && std::isfinite(measurement.voted_value)) {
                target = measurement.voted_value;
            }
        };

        apply_voted_value(
            redundant_monitoring_->getVotedMeasurement(
                EnvelopeParameterType::AIRSPEED),
            current_state_.airspeed);
        apply_voted_value(
            redundant_monitoring_->getVotedMeasurement(
                EnvelopeParameterType::AOA),
            current_state_.angle_of_attack);
        apply_voted_value(
            redundant_monitoring_->getVotedMeasurement(
                EnvelopeParameterType::BANK_ANGLE),
            current_state_.attitude.roll);
        apply_voted_value(
            redundant_monitoring_->getVotedMeasurement(
                EnvelopeParameterType::PITCH_ANGLE),
            current_state_.attitude.pitch);
        apply_voted_value(
            redundant_monitoring_->getVotedMeasurement(
                EnvelopeParameterType::LOAD_FACTOR),
            current_state_.nz);
        current_state_.load_factor_g = current_state_.nz;
        current_state_.normal_acceleration_valid = std::isfinite(current_state_.nz);
    }

    // Calculate dynamic envelope limits based on current state
    DynamicEnvelopeLimits dynamic_limits = envelope_calculator_->calculateLimits(current_state_);
    applyCoordinatedStallThresholds(dynamic_limits);
    if (!std::isfinite(current_state_.vstall_current) ||
        current_state_.vstall_current <= 0.0) {
        current_state_.vstall_current = dynamic_limits.vstall_current;
    }

    TimePoint detection_time = update_start_time;
    if (state.oldest_contributing_sample != TimePoint{} &&
        state.oldest_contributing_sample <= update_start_time &&
        (state.origin != SensorDataOrigin::FUSED_STATE_ESTIMATE ||
         state.oldest_contributing_sample <= state.timestamp)) {
        detection_time = state.oldest_contributing_sample;
    } else if (state.timestamp != TimePoint{} && state.timestamp <= update_start_time) {
        detection_time = state.timestamp;
    }

    refreshDynamicLimits(dynamic_limits);
    const bool physical_stall_warning_active =
        enabled_ && std::isfinite(current_state_.angle_of_attack) &&
        current_state_.sensor_status.any_aoa_valid &&
        !current_state_.sensor_status.all_aoa_invalid &&
        std::isfinite(dynamic_limits.stick_shaker_aoa) &&
        current_state_.angle_of_attack >= dynamic_limits.stick_shaker_aoa;
    const bool physical_stall_warning_changed =
        physical_stall_warning_active != physical_stall_warning_active_;
    physical_stall_warning_active_ = physical_stall_warning_active;
    bool warning_changed = false;
    for (auto& limit : limits_) {
        bool was_approaching = limit.approaching;
        bool was_exceeding = limit.exceeding;
        
        updateLimit(limit, current_state_);
        auto& record = intervention_timing_.latest_by_limit[static_cast<size_t>(limit.type)];
        const bool exceeding = enabled_ && limit.exceeding;
        if (exceeding && !record.active) {
            record = {};
            record.event_id = next_intervention_event_id_++;
            record.detected_at = detection_time;
            record.active = true;
            ++intervention_timing_.detected_events;
        }
        // A later sample must not erase an undelivered deadline miss on recovery.
        const auto observed_until = exceeding ? update_start_time : detection_time;
        if (record.active && !record.delivered && !record.timing_violation &&
            std::chrono::duration<double, std::milli>(
                observed_until - record.detected_at).count() > intervention_timing_.budget_ms) {
            record.timing_violation = true;
            ++intervention_timing_.timing_violations;
            ++intervention_timing_.evaluated_events;
        }
        record.active = exceeding;

        if (!fep_warning_coordinator_ && stick_shaker_ && limit.type == LimitType::MAX_AOA) {
            StatusCode shaker_status = StatusCode::ERROR_GENERAL;
            try {
                shaker_status = updateStickShaker(current_state_, dynamic_limits);
            } catch (...) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                               "FEP stick shaker request failed unexpectedly");
            }
            if (shaker_status != StatusCode::OK) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "Stick shaker request failed");
            }
        }
        
        // If limit state changed, update protection status
        if (was_approaching != limit.approaching || was_exceeding != limit.exceeding) {
            warning_changed = true;
            updateProtectionStatus(limit);
        }
    }

    refreshInterventionLimits();
    const auto recovery_warning_action = updateRecoveryMonitoring(true);
    if (recovery_warning_action != RecoveryWarningAction::NONE) {
        lock.unlock();
        dispatchRecoveryWarning();
        lock.lock();
    }

    // Update intervention strategies
    if (intervention_logic_) {
        StatusCode strategy_status = intervention_logic_->updateStrategies(current_state_, intervention_limits_);
        if (strategy_status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Failed to update intervention strategies");
        }
    }

    // Update load factor coordinator with current state
    if (load_factor_coordinator_) {
        double dt = std::max(0.001, std::min(elapsed_since_last_update, 0.1));
        const AircraftState load_factor_state = current_state_;

        lock.unlock();
        StatusCode load_factor_status = load_factor_coordinator_->update(load_factor_state, dt);
        lock.lock();
        if (load_factor_status != StatusCode::OK) {
            AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                          "Failed to update load factor coordinator");
        }
    }

    const auto warning_now = std::chrono::steady_clock::now();
    const auto warning_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        warning_now - last_warning_update_);
    if ((fep_warning_coordinator_ || warning_system_ || external_warning_) &&
        (warning_changed || physical_stall_warning_changed ||
         warning_elapsed.count() >= 100 ||
         last_monitored_sample_.load(std::memory_order_relaxed) == TimePoint{})) {
        StatusCode warning_status = StatusCode::ERROR_GENERAL;
        try {
            warning_status = fep_warning_coordinator_
                ? fep_warning_coordinator_->updateWarnings(
                      limits_, current_state_, enabled_, &dynamic_limits)
                : updateVisualWarnings(limits_);
        } catch (...) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                           "FEP warning update failed unexpectedly");
            last_monitored_sample_.store(TimePoint{}, std::memory_order_release);
            return StatusCode::OK;
        }
        if (warning_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                         "Failed to update FEP warnings: status=" +
                             std::to_string(static_cast<int>(warning_status)));
            last_monitored_sample_.store(TimePoint{}, std::memory_order_release);
            return StatusCode::OK;
        }
        last_warning_update_ = warning_now;
    }
    last_monitored_sample_.store(detection_time, std::memory_order_release);
    return StatusCode::OK;
}

bool StandardFEP::hasCurrentMonitoringUpdate() const {
    const auto sample = last_monitored_sample_.load(std::memory_order_acquire);
    const auto now = std::chrono::steady_clock::now();
    return sample != TimePoint{} && sample <= now &&
           now - sample < AircraftStatePublisher::maximum_control_state_age;
}

FEPCommandDecision FlightEnvelopeProtection::evaluateCommand(const ControlCommands& commands) {
    FEPCommandDecision decision;
    decision.enabled = isEnabled();
    decision.commands = decision.enabled ? protectCommands(commands) : commands;
    if (!decision.enabled) return decision;

    decision.limits = getLimits();
    for (const auto& limit : decision.limits) {
        const auto status = getProtectionStatus(limit.type);
        if (!status.active) continue;
        decision.active_limits |= interventionLimitBit(limit.type);
        const auto retain_highest = [&status](ProtectionStatus& highest) {
            if (!highest.active || status.priority > highest.priority ||
                (status.priority == highest.priority && status.activation_time < highest.activation_time)) {
                highest = status;
            }
        };
        retain_highest(decision.highest_priority);
        if (limit.type != LimitType::MAX_BANK_ANGLE) {
            retain_highest(decision.highest_non_bank_priority);
        }
    }
    decision.applied_limits = getLastAppliedProtectionLimitMask();
    if (decision.applied_limits != 0U) {
        decision.delivery = getInterventionDeliveryToken(decision.applied_limits);
    }
    return decision;
}

FEPCommandDecision StandardFEP::evaluateCommand(const ControlCommands& commands) {
    // Release the observation before calling the FCC coordinator or SPS.
    std::unique_lock<std::mutex> guard(writer_guard_mutex_, std::try_to_lock);
    if (!guard || last_airspeed_backup_timestamp_ != TimePoint{} ||
        (usesExternalPublicationUpdates() &&
         !AircraftStatePublisher::isFreshForControl(last_external_publication_state_))) {
        FEPCommandDecision unavailable;
        unavailable.commands = commands;
        return unavailable;
    }
    return FlightEnvelopeProtection::evaluateCommand(commands);
}

ControlCommands StandardFEP::protectCommands(const ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Apply final FEP limits and overrides to autopilot control commands");

    std::unique_lock<std::mutex> lock(mutex_);
    last_applied_protection_limit_mask_ = 0;
    
    if (!enabled_ || (current_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
                      current_state_.sensor_validity_flags == 0)) {
        return commands;
    }

    const auto recovery_warning_action = updateRecoveryMonitoring(false);
    if (recovery_warning_action != RecoveryWarningAction::NONE) {
        lock.unlock();
        dispatchRecoveryWarning();
        lock.lock();
    }
    
    // Use enhanced intervention logic if available
    ControlCommands protected_commands = commands;
    std::vector<LimitType> applied_protection_limits;

    if (intervention_logic_) {
        // Apply enhanced intervention logic
        const auto intervention_result = intervention_logic_->applyIntervention(
            commands, current_state_, intervention_limits_);
        protected_commands = intervention_result.modified;
        applied_protection_limits = intervention_result.limits_applied;

        // Check timing compliance
        if (!intervention_logic_->meetsTimingRequirement()) {
            auto stats = intervention_logic_->getInterventionStats();
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "FEP command computation overruns: " + std::to_string(stats.first) + "/" + std::to_string(stats.second));
        }
    }

    // Pilot override blending must precede the final envelope safeguards so
    // the blended commands remain subject to bank and pitch limiting.
    if (pilot_override_manager_ && pilot_override_manager_->isOverrideActive()) {
        protected_commands = processPilotOverrideCoordination(protected_commands, commands);
    }

    // Coordinate all protection layers before applying hard safety limits.
    protected_commands = coordinateWithOtherProtections(protected_commands, current_state_);

    // Compute optimal recovery trajectory if any limits are being approached or exceeded
    if (recovery_trajectory_optimizer_) {
        bool limits_violated = false;
        bool limits_approaching = false;

        std::vector<EnvelopeLimit> violated_limits;
        std::vector<EnvelopeLimit> approaching_limits;

        for (const auto& limit : intervention_limits_) {
            if (limit.exceeding) {
                limits_violated = true;
                violated_limits.push_back(limit);
            }
            if (limit.approaching) {
                limits_approaching = true;
                approaching_limits.push_back(limit);
            }
        }

        // Compute recovery trajectory when limits are violated or approaching
        if (limits_violated || limits_approaching) {
            if (!recovery_trajectory_active_) {
                // Start new recovery trajectory
                recovery_trajectory_active_ = true;

                // Build recovery scenario
                RecoveryScenario scenario;
                scenario.initial_state = current_state_;

                // Target state is safe flight with nominal attitudes
                scenario.target_state = current_state_;
                scenario.target_state.attitude.pitch = 0.0;
                scenario.target_state.attitude.roll = 0.0;
                scenario.target_state.vertical_speed = 0.0;

                // Set target airspeed to middle of envelope
                scenario.target_state.airspeed =
                    (aircraft_config_.envelope_limits.min_speed_knots.hard_limit +
                     aircraft_config_.envelope_limits.max_speed_knots.hard_limit) / 2.0;

                scenario.violated_limits = violated_limits;
                scenario.approaching_limits = approaching_limits;

                const double recovery_elapsed = std::chrono::duration<double>(
                    recovery_clock_() - recovery_start_time_).count();
                scenario.constraints.max_recovery_time_sec =
                    std::max(0.0, MAX_RECOVERY_TIME_SEC - recovery_elapsed);
                scenario.constraints.max_altitude_loss_ft = 1000.0;
                scenario.constraints.max_g_load = 2.5;
                scenario.constraints.max_bank_angle_deg = 45.0;
                scenario.constraints.min_safety_margin = 0.1;

                // Set objectives based on severity
                if (limits_violated) {
                    // Prioritize safety margin when limits are violated
                    scenario.objectives.maximize_safety_margin = 0.4;
                    scenario.objectives.minimize_time = 0.3;
                    scenario.objectives.minimize_altitude_loss = 0.2;
                    scenario.objectives.maximize_comfort = 0.1;
                } else {
                    // More balanced when just approaching
                    scenario.objectives.maximize_safety_margin = 0.3;
                    scenario.objectives.minimize_time = 0.2;
                    scenario.objectives.minimize_altitude_loss = 0.3;
                    scenario.objectives.maximize_comfort = 0.2;
                }

                // Compute optimal trajectory (runs in background via callback)
                current_recovery_trajectory_ =
                    recovery_trajectory_optimizer_->computeOptimalTrajectory(scenario);

                AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                           "Recovery trajectory evaluated: " +
                           current_recovery_trajectory_.recovery_strategy +
                           ", feasible=" +
                           (current_recovery_trajectory_.feasible ? "true" : "false"));
            } else {
                // Update existing trajectory based on current progress
                auto now = recovery_clock_();
                double elapsed = std::chrono::duration<double>(
                    now - recovery_trajectory_start_time_).count();

                if (!recovery_timeout_occurred_) {
                    recovery_trajectory_optimizer_->updateTrajectoryInPlace(
                        current_recovery_trajectory_, current_state_, elapsed);
                }
            }

            if (recovery_trajectory_active_ && !recovery_timeout_occurred_) {
                const double elapsed = std::chrono::duration<double>(
                    recovery_clock_() -
                    recovery_trajectory_start_time_).count();
                if (elapsed <= current_recovery_trajectory_.total_time_sec) {
                    const ControlCommands before_recovery = protected_commands;
                    if (applyRecoveryTrajectoryCommands(
                            protected_commands, current_recovery_trajectory_, elapsed) &&
                        controlCommandsDiffer(before_recovery, protected_commands)) {
                        for (const auto& limit : violated_limits) {
                            if (std::find(applied_protection_limits.begin(),
                                          applied_protection_limits.end(), limit.type) ==
                                applied_protection_limits.end()) {
                                applied_protection_limits.push_back(limit.type);
                            }
                        }
                    }
                }
            }
        }
    }

    if (recovery_deadline_action_active_) {
        applyRecoveryDeadlineAction(protected_commands, &applied_protection_limits);
    }

    // Apply deterministic envelope safeguards after recovery command generation.
    applyAirspeedProtections(protected_commands, current_state_, &applied_protection_limits);
    applyAoAProtections(protected_commands, current_state_, &applied_protection_limits);
    applyCoordinatedBankProtection(protected_commands, current_state_, &applied_protection_limits);
    applyLoadFactorProtections(protected_commands, current_state_, &applied_protection_limits);
    applyConfigurableVMOPrevention(protected_commands, current_state_, &applied_protection_limits);
    applyAirspeedProtections(protected_commands, current_state_, &applied_protection_limits);
    applyPitchAngleProtections(protected_commands, current_state_, &applied_protection_limits);
    applyAoAProtections(protected_commands, current_state_, &applied_protection_limits);

    // Check if protection was actually applied
    bool protection_applied = isProtectionApplied(commands, protected_commands);

    if (protection_applied && fdr_logger_ && fdr_logger_->isHealthy()) {
        for (const auto& limit : limits_) {
            if (std::find(applied_protection_limits.begin(),
                          applied_protection_limits.end(), limit.type) ==
                    applied_protection_limits.end() ||
                fdr_logged_activation_limits_.find(limit.type) !=
                    fdr_logged_activation_limits_.end()) {
                continue;
            }

            const StatusCode logging_status = fdr_logger_->recordProtectionActivation(
                engagementTypeForLimit(limit.type),
                current_state_,
                commands,
                limit.type,
                limit.hard_limit,
                limit.current_value);
            if (logging_status == StatusCode::SUCCESS) {
                fdr_logged_activation_limits_.insert(limit.type);
            } else {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                             "Failed to record FEP protection activation to the Flight Data Recorder: status=" +
                             std::to_string(static_cast<int>(logging_status)));
            }
        }
    }

    // A later safeguard can replace a pitch correction with an opposing one.
    const double pitch_delta = protected_commands.elevator - commands.elevator;
    for (const auto type : applied_protection_limits) {
        bool applied = false;
        switch (type) {
            case LimitType::MAX_BANK_ANGLE:
                applied = protected_commands.aileron != commands.aileron;
                break;
            case LimitType::MIN_SPEED:
            case LimitType::MAX_AOA:
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_LOAD_FACTOR:
                applied = pitch_delta > 0.0;
                break;
            case LimitType::MAX_SPEED:
            case LimitType::MIN_AOA:
            case LimitType::MAX_PITCH_DOWN:
            case LimitType::MIN_LOAD_FACTOR:
                applied = pitch_delta < 0.0;
                break;
        }
        if (applied) last_applied_protection_limit_mask_ |= interventionLimitBit(type);
    }
    if (protection_applied || isProtectionActiveUnlocked()) {
        validateAoAControlAccuracy(commands, protected_commands);
    }

    protected_commands.elevator = std::max(-1.0, std::min(1.0, protected_commands.elevator));
    protected_commands.aileron = std::max(-1.0, std::min(1.0, protected_commands.aileron));
    protected_commands.rudder = std::max(-1.0, std::min(1.0, protected_commands.rudder));
    
    return protected_commands;
}

void StandardFEP::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
    if (!enabled_) {
        last_applied_protection_limit_mask_ = 0;
        coordinated_stall_thresholds_ = {};
        const auto disabled_at = std::chrono::steady_clock::now();
        for (auto& [type, status] : protection_statuses_) {
            (void)type;
            if (status.active || status.priority != ProtectionPriority::NONE) {
                status.priority = ProtectionPriority::NONE;
                status.active = false;
                status.activation_time = disabled_at;
                status.reason = "FEP disabled";
            }
        }
        for (auto& record : intervention_timing_.latest_by_limit) {
            record.active = false;
        }
    }
    if (!enabled_ && stick_shaker_) {
        if (fep_warning_coordinator_) {
            fep_warning_coordinator_->coordinateStickShaker({}, current_state_);
        } else {
            stick_shaker_->setRequest(StickShaker::RequestSource::FEP, false);
            if (external_warning_) {
                external_warning_->deactivateWarning("FEP_STALL_WARNING");
            }
        }
    }
}

bool StandardFEP::isEnabled() const {
    return enabled_.load(std::memory_order_acquire);
}

void StandardFEP::setCoordinatedStallThresholds(
    const StallProtectionThresholds& thresholds) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (thresholds.valid &&
        std::isfinite(thresholds.critical_aoa_deg) &&
        std::isfinite(thresholds.warning_aoa_deg) &&
        std::isfinite(thresholds.protection_aoa_deg)) {
        coordinated_stall_thresholds_ = thresholds;
    } else {
        coordinated_stall_thresholds_ = {};
    }
}

bool StandardFEP::isProtectionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return isProtectionActiveUnlocked();
}

bool StandardFEP::isProtectionActiveUnlocked() const {
    // Check if any limit requires active protection
    return std::any_of(limits_.begin(), limits_.end(),
                      [](const auto& limit) { return limit.approaching || limit.exceeding; });
}

StandardFEP::RecoveryWarningAction StandardFEP::updateRecoveryMonitoring(bool new_state_observed) {
    const bool limits_active = std::any_of(
        intervention_limits_.begin(), intervention_limits_.end(),
        [](const auto& limit) { return limit.approaching || limit.exceeding; });
    const bool sensors_available = !degraded_mode_controller_ ||
        degraded_mode_controller_->getFusedSensorValues().protection_feasible;
    const bool state_valid = sensors_available && current_state_.timestamp != TimePoint{} &&
        std::isfinite(current_state_.pitch_rate) && std::isfinite(current_state_.roll_rate) &&
        std::all_of(limits_.begin(), limits_.end(),
        [](const EnvelopeLimit& limit) {
            return std::isfinite(limit.current_value) &&
                   std::isfinite(limit.soft_limit) && std::isfinite(limit.hard_limit);
        });
    const auto now = recovery_clock_();

    if (!recovery_monitor_active_) {
        if (enabled_ && limits_active) {
            recovery_monitor_active_ = true;
            recovery_timeout_occurred_ = false;
            recovery_deadline_action_active_ = false;
            recovery_start_time_ = now;
            recovery_sample_time_ = current_state_.timestamp;
        }
        return RecoveryWarningAction::NONE;
    }

    const double elapsed = std::chrono::duration<double>(now - recovery_start_time_).count();
    const bool fresh_sample = new_state_observed && current_state_.timestamp > recovery_sample_time_;
    if (fresh_sample && state_valid) {
        recovery_sample_time_ = current_state_.timestamp;
    }
    const bool rates_stable = std::abs(current_state_.pitch_rate) < 2.0 &&
                              std::abs(current_state_.roll_rate) < 5.0;
    const bool recovered = fresh_sample && state_valid && !limits_active && rates_stable;
    RecoveryWarningAction action = RecoveryWarningAction::NONE;
    if (!recovery_timeout_occurred_ &&
        (elapsed > MAX_RECOVERY_TIME_SEC ||
         (!recovered && elapsed >= MAX_RECOVERY_TIME_SEC))) {
        recovery_timeout_occurred_ = true;
        recovery_deadline_action_active_ = true;
        ++recovery_timeout_count_;

        std::ostringstream message;
        message << "FEP recovery deadline missed after " << std::fixed
                << std::setprecision(2) << elapsed << " seconds. Airspeed="
                << current_state_.airspeed << " knots, AoA=" << current_state_.angle_of_attack
                << " degrees, pitch=" << current_state_.attitude.pitch
                << " degrees, bank=" << current_state_.attitude.roll << " degrees";
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, message.str());
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                       "Switching to deadline recovery commands");
        action = RecoveryWarningAction::ACTIVATE;
    }

    if (recovered) {
        recovery_monitor_active_ = false;
        recovery_trajectory_active_ = false;
        recovery_deadline_action_active_ = false;
        current_recovery_trajectory_ = RecoveryTrajectory{};
        if (recovery_timeout_occurred_) {
            action = action == RecoveryWarningAction::ACTIVATE
                ? RecoveryWarningAction::NONE : RecoveryWarningAction::CLEAR;
        }
    }
    return action;
}

void StandardFEP::dispatchRecoveryWarning() {
    std::lock_guard<std::mutex> dispatch_lock(recovery_warning_dispatch_mutex_);
    bool activate = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        activate = recovery_monitor_active_ && recovery_timeout_occurred_;
    }
    if (external_warning_) {
        const StatusCode status = activate
            ? external_warning_->activateWarning("FEP_RECOVERY_TIMEOUT")
            : external_warning_->deactivateWarning("FEP_RECOVERY_TIMEOUT");
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to update recovery deadline warning");
        }
    }
    if (warning_system_) {
        const StatusCode status = activate
            ? warning_system_->activateWarning("FEP_RECOVERY_TIMEOUT")
            : warning_system_->deactivateWarning("FEP_RECOVERY_TIMEOUT");
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to update recovery deadline display warning");
        }
    }
}

void StandardFEP::applyRecoveryDeadlineAction(
    ControlCommands& commands,
    std::vector<LimitType>* applied_limits) {
    const bool sensors_available = !degraded_mode_controller_ ||
        degraded_mode_controller_->getFusedSensorValues().protection_feasible;
    const bool state_valid = sensors_available &&
        current_state_.timestamp != TimePoint{} &&
        std::isfinite(current_state_.attitude.pitch) &&
        std::isfinite(current_state_.attitude.roll) &&
        std::isfinite(current_state_.pitch_rate) &&
        std::isfinite(current_state_.roll_rate) &&
        std::all_of(limits_.begin(), limits_.end(),
            [](const EnvelopeLimit& limit) {
                return std::isfinite(limit.current_value) &&
                       std::isfinite(limit.soft_limit) &&
                       std::isfinite(limit.hard_limit);
            });
    if (!recovery_deadline_action_active_ || !state_valid) {
        return;
    }

    const auto find_limit = [this](LimitType type) -> const EnvelopeLimit* {
        const auto it = std::find_if(intervention_limits_.begin(), intervention_limits_.end(),
            [type](const EnvelopeLimit& limit) { return limit.type == type; });
        return it == intervention_limits_.end() ? nullptr : &*it;
    };
    const auto correction_ratio = [](const EnvelopeLimit* limit,
                                     bool lower_limit) -> double {
        if (!limit || (!limit->approaching && !limit->exceeding)) {
            return 0.0;
        }
        const double span = lower_limit
            ? limit->soft_limit - limit->hard_limit
            : limit->hard_limit - limit->soft_limit;
        if (!std::isfinite(span) || span <= 1.0e-9) {
            return limit->exceeding ? 1.0 : 0.0;
        }
        const double distance = lower_limit
            ? limit->soft_limit - limit->current_value
            : limit->current_value - limit->soft_limit;
        return std::clamp(distance / span, 0.0, 1.0);
    };

    const ControlCommands before_action = commands;
    const EnvelopeLimit* bank_limit = find_limit(LimitType::MAX_BANK_ANGLE);
    const double bank_ratio = correction_ratio(bank_limit, false);
    if (bank_ratio > 0.0 && std::isfinite(current_state_.attitude.roll)) {
        commands.aileron = -std::copysign(
            FEP_MAX_BANK_CORRECTION_COMMAND * bank_ratio,
            current_state_.attitude.roll);
        appendAppliedLimit(applied_limits, LimitType::MAX_BANK_ANGLE,
                           before_action, commands);
    } else if (std::abs(current_state_.roll_rate) >= 5.0) {
        const double configured_rate =
            aircraft_config_.control_law_params.max_roll_rate_deg_s;
        const double rate_span = std::max(1.0, configured_rate - 5.0);
        const double rate_ratio = std::clamp(
            (std::abs(current_state_.roll_rate) - 5.0) / rate_span,
            0.1, 1.0);
        commands.aileron = -std::copysign(
            FEP_MAX_BANK_CORRECTION_COMMAND * rate_ratio,
            current_state_.roll_rate);
    }

    int elevator_priority = 0;
    double elevator_magnitude = 0.0;
    double elevator_command = commands.elevator;
    LimitType elevator_limit_type = LimitType::MAX_AOA;
    const auto offer_elevator_correction = [&](LimitType type,
                                               bool lower_limit,
                                               double direction,
                                               int priority,
                                               bool sensor_valid) {
        if (!sensor_valid) {
            return;
        }
        const double ratio = correction_ratio(find_limit(type), lower_limit);
        const double magnitude = FEP_MAX_PITCH_CORRECTION_COMMAND * ratio;
        if (magnitude > 0.0 &&
            (priority > elevator_priority ||
             (priority == elevator_priority && magnitude > elevator_magnitude))) {
            elevator_priority = priority;
            elevator_magnitude = magnitude;
            elevator_command = direction * magnitude;
            elevator_limit_type = type;
        }
    };

    const bool airspeed_valid = current_state_.sensor_status.any_airspeed_valid &&
                                std::isfinite(current_state_.airspeed);
    const bool aoa_valid = current_state_.sensor_status.any_aoa_valid &&
                           !current_state_.sensor_status.all_aoa_invalid &&
                           std::isfinite(current_state_.angle_of_attack);
    const bool load_valid = std::isfinite(current_state_.nz);
    offer_elevator_correction(LimitType::MAX_AOA, false, 1.0, 7, aoa_valid);
    offer_elevator_correction(LimitType::MIN_SPEED, true, 1.0, 6, airspeed_valid);
    offer_elevator_correction(LimitType::MAX_PITCH_UP, false, 1.0, 5, true);
    offer_elevator_correction(LimitType::MAX_PITCH_DOWN, true, -1.0, 5, true);
    offer_elevator_correction(LimitType::MAX_LOAD_FACTOR, false, 1.0, 4, load_valid);
    offer_elevator_correction(LimitType::MIN_LOAD_FACTOR, true, -1.0, 4, load_valid);
    offer_elevator_correction(LimitType::MAX_SPEED, false, -1.0, 3, airspeed_valid);
    offer_elevator_correction(LimitType::MIN_AOA, true, -1.0, 2, aoa_valid);

    if (elevator_priority == 0 && std::abs(current_state_.pitch_rate) >= 2.0) {
        const double configured_rate =
            aircraft_config_.control_law_params.max_pitch_rate_deg_s;
        const double rate_span = std::max(1.0, configured_rate - 2.0);
        const double rate_ratio = std::clamp(
            (std::abs(current_state_.pitch_rate) - 2.0) / rate_span,
            0.1, 1.0);
        elevator_command = std::copysign(
            FEP_MAX_PITCH_CORRECTION_COMMAND * rate_ratio,
            current_state_.pitch_rate);
        elevator_priority = 1;
    }

    if (elevator_priority > 0) {
        commands.elevator = elevator_command;
        appendAppliedLimit(applied_limits, elevator_limit_type,
                           before_action, commands);
    }
    if (controlCommandsDiffer(before_action, commands)) {
        commands.valid = true;
    }
}

std::vector<EnvelopeLimit> StandardFEP::getLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return limits_;
}

void StandardFEP::setLimit(LimitType type, double soft_limit, double hard_limit) {
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find the limit with the specified type
    auto it = std::find_if(limits_.begin(), limits_.end(),
                          [type](const auto& limit) { return limit.type == type; });
    
    if (it != limits_.end()) {
        custom_limit_overrides_[type] = {soft_limit, hard_limit};
        if (type == LimitType::MAX_AOA) {
            const auto dynamic_limits = envelope_calculator_->calculateLimits(current_state_);
            hard_limit = std::min(dynamic_limits.max_aoa, hard_limit);
            soft_limit = std::min(hard_limit, soft_limit);
        }
        it->soft_limit = soft_limit;
        it->hard_limit = hard_limit;
        refreshInterventionLimits();
    }
}

void StandardFEP::refreshInterventionLimits() {
    // An early VMO caution must not start a recovery or move the elevator.
    // A tighter flap, gear or Mach limit retains its own protection threshold.
    intervention_limits_ = limits_;
    const auto& envelope = aircraft_config_.envelope_limits;
    for (auto& limit : intervention_limits_) {
        if (limit.type == LimitType::MAX_SPEED &&
            limit.hard_limit == envelope.max_operating_speed) {
            limit.soft_limit = envelope.max_operating_speed - envelope.vmo_overspeed_margin_knots;
            limit.approaching = limit.current_value >= limit.soft_limit;
            break;
        }
    }
}

void StandardFEP::updateLimit(EnvelopeLimit& limit, const AircraftState& state) {
    double current_value = std::numeric_limits<double>::quiet_NaN();
    bool is_lower_limit = false;

    switch (limit.type) {
        case LimitType::MIN_SPEED:
            current_value = state.airspeed;
            is_lower_limit = true;
            break;
            
        case LimitType::MAX_SPEED:
            current_value = state.airspeed;
            break;
            
        case LimitType::MAX_AOA:
            current_value = state.angle_of_attack;
            break;
            
        case LimitType::MIN_AOA:
            current_value = state.angle_of_attack;
            is_lower_limit = true;
            break;
            
        case LimitType::MAX_BANK_ANGLE:
            current_value = std::abs(state.attitude.roll);
            break;
            
        case LimitType::MAX_PITCH_UP:
            current_value = state.attitude.pitch;
            break;
            
        case LimitType::MAX_PITCH_DOWN:
            current_value = state.attitude.pitch;
            is_lower_limit = true;
            break;
            
        case LimitType::MAX_LOAD_FACTOR:
            current_value = state.nz;
            break;
            
        case LimitType::MIN_LOAD_FACTOR:
            current_value = state.nz;
            is_lower_limit = true;
            break;
    }

    limit.current_value = current_value;

    if ((limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA) &&
        (!state.sensor_status.any_aoa_valid || state.sensor_status.all_aoa_invalid ||
         !std::isfinite(current_value))) {
        limit.current_value = std::numeric_limits<double>::quiet_NaN();
        limit.approaching = false;
        limit.exceeding = false;
        return;
    }

    // The hard AoA threshold is critical at equality as well as beyond it.
    if (limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA) {
        limit.approaching = is_lower_limit
            ? current_value < limit.soft_limit
            : current_value > limit.soft_limit;
        limit.exceeding = is_lower_limit
            ? current_value <= limit.hard_limit
            : current_value >= limit.hard_limit;
    } else if (is_lower_limit) {
        // Recompute both flags directly each cycle. Protection hysteresis is
        // handled separately, so prior flag values never affect these thresholds.
        limit.approaching = current_value < limit.soft_limit;
        limit.exceeding = current_value < limit.hard_limit;
    } else {
        limit.approaching = current_value > limit.soft_limit;
        limit.exceeding = current_value > limit.hard_limit;
    }
}

void StandardFEP::applyAirspeedProtections(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Limit autopilot pitch commands for minimum speed and overspeed protection");

    // Find speed limits
    auto min_speed_it = std::find_if(limits_.begin(), limits_.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MIN_SPEED; });
    
    auto max_speed_it = std::find_if(limits_.begin(), limits_.end(),
                                    [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    
    // Apply minimum speed protection
    if (min_speed_it != limits_.end() && min_speed_it->exceeding) {
        const ControlCommands before_protection = commands;
        // Below minimum speed, apply nose-down pitch command to increase speed
        // Limit the ability to pull up (negative elevator)
        if (commands.elevator < 0.0) {
            // Calculate how far below the hard limit we are
            double speed_ratio = std::max(0.0, (min_speed_it->hard_limit - state.airspeed) / min_speed_it->hard_limit);
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow pull-up
            commands.elevator *= std::max(0.0, 1.0 - speed_ratio * 2.0);
            
            // For severe cases, apply nose-down command
            if (speed_ratio > 0.1) {
                // Add nose-down command (positive elevator)
                commands.elevator += speed_ratio * 0.5;
                
                // Limit to valid range [0, 1] (only allowing nose down)
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MIN_SPEED,
                           before_protection, commands);
    }
    
    // Apply maximum speed protection
    if (max_speed_it != limits_.end() && max_speed_it->exceeding) {
        const ControlCommands before_protection = commands;
        // Above maximum speed, apply nose-up pitch command to reduce speed
        // Limit the ability to push down (positive elevator)
        if (commands.elevator > 0.0) {
            // Calculate how far above the hard limit we are
            double speed_ratio = std::max(0.0, (state.airspeed - max_speed_it->hard_limit) / max_speed_it->hard_limit);
            
            // Scale the elevator command based on how far above the limit we are
            // The more we're above, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - speed_ratio * 2.0);
            
            // For severe cases, apply nose-up command
            if (speed_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= speed_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MAX_SPEED,
                           before_protection, commands);
    }
}

void StandardFEP::applyAoAProtections(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Limit or override autopilot pitch commands for impending stall protection");

    // Find AoA limits
    auto max_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });

    auto min_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MIN_AOA; });

    if (!std::isfinite(state.angle_of_attack) || !state.sensor_status.any_aoa_valid ||
        state.sensor_status.all_aoa_invalid || !std::isfinite(commands.elevator)) {
        return;
    }

    if (max_aoa_it != limits_.end()) {
        const ControlCommands before_protection = commands;
        const double margin = max_aoa_it->hard_limit - state.angle_of_attack;
        double permitted_pitch_up = 1.0;
        if (margin <= 0.0) {
            permitted_pitch_up = 0.0;
        } else if (margin <= 1.0) {
            permitted_pitch_up = 0.1 * margin;
        } else if (margin <= 3.0) {
            permitted_pitch_up = 0.1 + (margin - 1.0) * 0.2;
        } else if (margin <= 5.0) {
            permitted_pitch_up = 0.5 + (margin - 3.0) * 0.25;
        }

        const double target = max_aoa_it->hard_limit -
            aircraft_config_.envelope_limits.aoa_control_accuracy_deg;
        const AoAResponsePrediction prediction =
            aoa_response_model_->predict(state, target, commands.elevator);
        double minimum_elevator = -permitted_pitch_up;
        if (prediction.valid) {
            minimum_elevator = std::max(minimum_elevator, prediction.minimum_elevator);
        } else if (margin <= 5.0) {
            // Do not rely on a response prediction when its inputs are unavailable.
            minimum_elevator = std::max(minimum_elevator, 0.0);
        }

        if (margin < 0.0) {
            minimum_elevator = std::max(minimum_elevator, std::min(1.0, -margin * 0.3));
        }
        commands.elevator = std::clamp(
            std::max(commands.elevator, minimum_elevator), -1.0, 1.0);
        appendAppliedLimit(applied_limits, LimitType::MAX_AOA,
                           before_protection, commands);
    }
    
    // Apply minimum AoA protection
    if (min_aoa_it != limits_.end() && min_aoa_it->exceeding) {
        const ControlCommands before_protection = commands;
        // Below minimum AoA, limit the ability to decrease AoA further
        // Limit the ability to push down (positive elevator)
        if (commands.elevator > 0.0) {
            // Calculate how far below the hard limit we are
            double aoa_ratio = std::max(0.0, (min_aoa_it->hard_limit - state.angle_of_attack) / std::abs(min_aoa_it->hard_limit));
            
            // Scale the elevator command based on how far below the limit we are
            // The more we're below, the less we allow push-down
            commands.elevator *= std::max(0.0, 1.0 - aoa_ratio * 2.0);
            
            // For severe cases, apply nose-up command to increase AoA
            if (aoa_ratio > 0.1) {
                // Add nose-up command (negative elevator)
                commands.elevator -= aoa_ratio * 0.5;
                
                // Limit to valid range [-1, 0] (only allowing nose up)
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MIN_AOA,
                           before_protection, commands);
    }
}

void StandardFEP::applyBankAngleProtections(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Limit autopilot aileron commands for overbank protection");

    auto max_bank_angle_it = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    const ControlCommands before_protection = commands;
    if (max_bank_angle_it == limits_.end()) {
        return;
    }

    const double roll = std::isfinite(state.attitude.roll) ? state.attitude.roll : 0.0;
    const double roll_rate = std::isfinite(state.roll_rate) ? state.roll_rate : 0.0;
    const double bank_direction = std::abs(roll) > 1.0e-6
        ? std::copysign(1.0, roll)
        : std::copysign(1.0, roll_rate == 0.0 ? 1.0 : roll_rate);
    const double outward_rate = bank_direction * roll_rate;
    const double deceleration = predictBankBrakingDeceleration(
        aircraft_config_, state, bank_direction);
    const double predicted_peak = predictAttitudePeak(
        std::abs(roll), outward_rate, deceleration);
    const double hard_limit = std::max(0.0, max_bank_angle_it->hard_limit);
    const double soft_limit = std::min(
        std::max(0.0, max_bank_angle_it->soft_limit),
        std::max(0.0, hard_limit - 0.001));
    const double transition_span = std::max(0.001, hard_limit - soft_limit);
    const double ratio = std::clamp(
        (predicted_peak - soft_limit) / transition_span, 0.0, 1.0);

    if (ratio <= 0.0) {
        return;
    }

    const double protection = -bank_direction * ratio * FEP_MAX_BANK_CORRECTION_COMMAND;
    commands.aileron = combineBankProtectionCommand(
        commands.aileron, protection, bank_direction, ratio);

    if (predicted_peak >= hard_limit || std::abs(roll) >= hard_limit) {
        commands.aileron = bank_direction > 0.0
            ? std::min(commands.aileron, protection)
            : std::max(commands.aileron, protection);
    }

    commands.aileron = std::clamp(commands.aileron, -1.0, 1.0);
    appendAppliedLimit(applied_limits, LimitType::MAX_BANK_ANGLE,
                       before_protection, commands);
}

void StandardFEP::applyPitchAngleProtections(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    auto max_pitch_up_it = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_UP; });
    auto max_pitch_down_it = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_DOWN; });
    const double pitch = std::isfinite(state.attitude.pitch) ? state.attitude.pitch : 0.0;

    if (max_pitch_up_it != limits_.end()) {
        const ControlCommands before_protection = commands;
        const double predicted_peak = predictPitchUpPeak(aircraft_config_, state);
        const double span = std::max(
            0.001, max_pitch_up_it->hard_limit - max_pitch_up_it->soft_limit);
        const double ratio = std::clamp(
            (predicted_peak - max_pitch_up_it->soft_limit) / span, 0.0, 1.0);

        if (ratio > 0.0) {
            if (commands.elevator < 0.0) {
                commands.elevator *= std::max(0.0, 1.0 - 2.0 * ratio);
            }
            const double protection = ratio * FEP_MAX_PITCH_CORRECTION_COMMAND;
            commands.elevator += protection;
            if (predicted_peak >= max_pitch_up_it->hard_limit ||
                pitch >= max_pitch_up_it->hard_limit) {
                commands.elevator = std::max(commands.elevator, protection);
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MAX_PITCH_UP,
                           before_protection, commands);
    }

    if (max_pitch_down_it != limits_.end()) {
        const ControlCommands before_protection = commands;
        const double predicted_peak = predictPitchDownPeak(aircraft_config_, state);
        const double span = std::max(
            0.001, max_pitch_down_it->soft_limit - max_pitch_down_it->hard_limit);
        const double ratio = std::clamp(
            (max_pitch_down_it->soft_limit - predicted_peak) / span, 0.0, 1.0);

        if (ratio > 0.0) {
            if (commands.elevator > 0.0) {
                commands.elevator *= std::max(0.0, 1.0 - 2.0 * ratio);
            }
            const double protection = -ratio * FEP_MAX_PITCH_CORRECTION_COMMAND;
            commands.elevator += protection;
            if (predicted_peak <= max_pitch_down_it->hard_limit ||
                pitch <= max_pitch_down_it->hard_limit) {
                commands.elevator = std::min(commands.elevator, protection);
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MAX_PITCH_DOWN,
                           before_protection, commands);
    }

    commands.elevator = std::clamp(commands.elevator, -1.0, 1.0);
}

void StandardFEP::applyLoadFactorProtections(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    // Use dedicated load factor coordinator if available
    if (load_factor_coordinator_ && load_factor_coordinator_->isProtectionActive()) {
        const ControlCommands before_protection = commands;
        double original_pitch = commands.elevator;
        double protected_pitch = load_factor_coordinator_->applyProtection(original_pitch, state);
        commands.elevator = protected_pitch;

        if (std::abs(protected_pitch - original_pitch) > 1.0e-12) {
            auto max_limit = std::find_if(limits_.begin(), limits_.end(),
                [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
            auto min_limit = std::find_if(limits_.begin(), limits_.end(),
                [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
            if (max_limit != limits_.end() && state.nz > max_limit->soft_limit) {
                appendAppliedLimit(applied_limits, LimitType::MAX_LOAD_FACTOR,
                                   before_protection, commands);
            }
            if (min_limit != limits_.end() && state.nz < min_limit->soft_limit) {
                appendAppliedLimit(applied_limits, LimitType::MIN_LOAD_FACTOR,
                                   before_protection, commands);
            }
        }

        if (protected_pitch != original_pitch) {
            AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
                        "Load factor coordinator applied protection: " +
                        std::to_string(original_pitch) + " -> " + std::to_string(protected_pitch));
        }
        return;
    }

    // Fall back to basic protection logic if coordinator not active
    auto max_load_factor_it = std::find_if(limits_.begin(), limits_.end(),
                                          [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });

    auto min_load_factor_it = std::find_if(limits_.begin(), limits_.end(),
                                          [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });

    // Apply maximum load factor protection
    if (max_load_factor_it != limits_.end() && max_load_factor_it->exceeding) {
        const ControlCommands before_protection = commands;
        if (commands.elevator < 0.0) {
            double load_ratio = std::max(0.0, (state.nz - max_load_factor_it->hard_limit) / max_load_factor_it->hard_limit);
            commands.elevator *= std::max(0.0, 1.0 - load_ratio * 2.0);

            if (load_ratio > 0.1) {
                commands.elevator += load_ratio * 0.5;
                commands.elevator = std::max(0.0, std::min(1.0, commands.elevator));
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MAX_LOAD_FACTOR,
                           before_protection, commands);
    }

    // Apply minimum load factor protection
    if (min_load_factor_it != limits_.end() && min_load_factor_it->exceeding) {
        const ControlCommands before_protection = commands;
        if (commands.elevator > 0.0) {
            const double hard_limit_magnitude = std::abs(min_load_factor_it->hard_limit);
            const double load_ratio = hard_limit_magnitude > 1.0e-9
                ? std::max(0.0,
                    (min_load_factor_it->hard_limit - state.nz) / hard_limit_magnitude)
                : 0.0;
            commands.elevator *= std::max(0.0, 1.0 - load_ratio * 2.0);

            if (load_ratio > 0.1) {
                commands.elevator -= load_ratio * 0.5;
                commands.elevator = std::max(-1.0, std::min(0.0, commands.elevator));
            }
        }
        appendAppliedLimit(applied_limits, LimitType::MIN_LOAD_FACTOR,
                           before_protection, commands);
    }
}

ProtectionStatus StandardFEP::getProtectionStatus(LimitType type) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = protection_statuses_.find(type);
    if (it != protection_statuses_.end()) {
        return it->second;
    }
    
    // Return empty status if not found
    ProtectionStatus empty_status;
    return empty_status;
}

FEPWarningCoordinator* StandardFEP::getWarningCoordinator() {
    return fep_warning_coordinator_.get();
}

StatusCode StandardFEP::registerCoordinationCallback(ProtectionCoordinationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!callback) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    coordination_callbacks_.push_back(callback);
    return StatusCode::OK;
}

StatusCode StandardFEP::notifyProtectionStatus(const ProtectionStatus& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Add to or update other protection systems
    bool found = false;
    for (auto& sys : other_protection_systems_) {
        if (sys.system == status.system) {
            sys = status;
            found = true;
            break;
        }
    }
    
    if (!found) {
        other_protection_systems_.push_back(status);
    }
    
    return StatusCode::OK;
}

ProtectionSystem StandardFEP::limitTypeToProtectionSystem(LimitType type) const {
    switch (type) {
        case LimitType::MIN_SPEED:
            return ProtectionSystem::UNDERSPEED_PROTECTION;
        case LimitType::MAX_SPEED:
            return ProtectionSystem::OVERSPEED_PROTECTION;
            
        case LimitType::MAX_AOA:
        case LimitType::MIN_AOA:
            // Note: This overlaps with stall protection
            return ProtectionSystem::STALL_PROTECTION;
            
        case LimitType::MAX_BANK_ANGLE:
            return ProtectionSystem::BANK_ANGLE_PROTECTION;
            
        case LimitType::MAX_PITCH_UP:
        case LimitType::MAX_PITCH_DOWN:
            return ProtectionSystem::PITCH_PROTECTION;
            
        case LimitType::MAX_LOAD_FACTOR:
        case LimitType::MIN_LOAD_FACTOR:
            return ProtectionSystem::LOAD_FACTOR_PROTECTION;
            
        default:
            return ProtectionSystem::NONE;
    }
}

ProtectionPriority StandardFEP::determinePriorityForLimit(const EnvelopeLimit& limit) const {
    if (limit.exceeding) {
        // Hard limit exceeded - high priority
        return ProtectionPriority::HIGH;
    } else if (limit.approaching) {
        // Soft limit exceeded - medium priority
        return ProtectionPriority::MEDIUM;
    }
    
    return ProtectionPriority::NONE;
}

void StandardFEP::updateProtectionStatus(const EnvelopeLimit& limit) {
    auto it = protection_statuses_.find(limit.type);
    if (it == protection_statuses_.end()) {
        return; // No status for this limit type
    }
    
    // Determine priority based on limit state
    ProtectionPriority priority = determinePriorityForLimit(limit);
    bool active = (priority != ProtectionPriority::NONE);

    if (!active) {
        fdr_logged_activation_limits_.erase(limit.type);
    }
    
    // Only update if there's been a change
    if (it->second.priority != priority || it->second.active != active) {
        if (limit.type == LimitType::MAX_SPEED) {
            AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                        "Maximum speed status transition: current=" +
                        std::to_string(limit.current_value) +
                        " soft=" + std::to_string(limit.soft_limit) +
                        " hard=" + std::to_string(limit.hard_limit) +
                        " active=" + (active ? "true" : "false"));
        }
        // Update status
        it->second.priority = priority;
        it->second.active = active;
        it->second.activation_time = std::chrono::steady_clock::now();
        
        // Set reason based on limit state
        if (limit.exceeding) {
            it->second.reason = "Hard limit exceeded: " + limit.name;
        } else if (limit.approaching) {
            it->second.reason = "Soft limit exceeded: " + limit.name;
        } else {
            it->second.reason = "Normal operation";
        }
        
        // Notify all registered callbacks
        for (const auto& callback : coordination_callbacks_) {
            callback(it->second);
        }
    }
}

ControlCommands StandardFEP::coordinateWithOtherProtections(
    const ControlCommands& commands, const AircraftState&) {
    
    // If no other protection systems, return original commands
    if (other_protection_systems_.empty()) {
        return commands;
    }
    
    // Create a copy of the commands
    ControlCommands coordinated_commands = commands;
    
    // Iterate through limits to check which are active
    for (const auto& limit : limits_) {
        // Skip inactive limits
        if (!limit.approaching && !limit.exceeding) {
            continue;
        }
        
        // Get associated protection status
        auto status_it = protection_statuses_.find(limit.type);
        if (status_it == protection_statuses_.end() || !status_it->second.active) {
            continue; // No status or not active
        }
        
        // For each other protection system
        for (const auto& other_status : other_protection_systems_) {
            // Skip inactive protections
            if (!other_status.active) {
                continue;
            }
            
            // Check if FEP has priority for this limit
            if (hasProtectionPriority(limit, other_status)) {
                // FEP has priority - no action needed
                continue;
            }
            
            // Special coordination case: Stall Protection
            if (other_status.system == ProtectionSystem::STALL_PROTECTION &&
                (limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA)) {
                
                // Stall protection has priority over AOA limits
                // Disable AOA protection to avoid conflicts
                continue;
            }
            
            // Add more special cases here as needed
        }
    }
    
    return coordinated_commands;
}

bool StandardFEP::hasProtectionPriority(const EnvelopeLimit& limit, const ProtectionStatus& other_status) const {
    // Get status for this limit
    auto it = protection_statuses_.find(limit.type);
    if (it == protection_statuses_.end()) {
        return false; // No status for this limit
    }
    
    const ProtectionStatus& fep_status = it->second;
    
    // If the other system is not active, FEP has priority by default
    if (!other_status.active) {
        return true;
    }
    
    // If FEP is not active for this limit, it doesn't have priority
    if (!fep_status.active) {
        return false;
    }
    
    // Check priority levels
    if (fep_status.priority > other_status.priority) {
        // FEP has higher priority
        return true;
    } else if (fep_status.priority < other_status.priority) {
        // Other protection has higher priority
        return false;
    }
    
    // Special case for stall protection
    if (other_status.system == ProtectionSystem::STALL_PROTECTION) {
        // Stall protection has priority over AOA limits
        if (limit.type == LimitType::MAX_AOA || limit.type == LimitType::MIN_AOA) {
            return false;
        }
    }
    
    // Equal priority - use activation time as tiebreaker
    return fep_status.activation_time <= other_status.activation_time;
}

StatusCode StandardFEP::initializeFEPWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;  // No warning system, nothing to do
    }
    
    // Register for coordination with stall protection system
    StatusCode status = warning_system_->registerCoordinationSystem(
        "FEP_SYSTEM",
        [this](const std::string& warning_id, bool) {
            // Handle coordination events from stall protection
            if (warning_id == "STALL_WARNING" || warning_id == "STALL_PROTECTION") {
                // Coordinate envelope protection with stall protection
                std::lock_guard<std::mutex> lock(mutex_);
                // Logic to coordinate protections...
            }
        }
    );
    
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Create FEP warning configurations
    
    // 1. Envelope protection warning (coordinated with stall protection)
    WarningConfig envelope_config;
    envelope_config.id = "FEP_ENVELOPE_PROTECTION";
    envelope_config.message = "ENVELOPE PROTECTION ACTIVE";
    envelope_config.priority = WarningPriority::HIGH;
    envelope_config.type = WarningType::COMBINED;
    envelope_config.repeatable = true;
    envelope_config.auto_reset = false;
    envelope_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    envelope_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    envelope_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    envelope_config.visual_intensity = 1.0;
    envelope_config.visual_color = "red";
    envelope_config.aural_intensity = 1.0;
    envelope_config.aural_frequency_hz = 600;  // 600 Hz tone
    envelope_config.source = Subsystem::ENVELOPE_PROTECTION;
    envelope_config.coordination = WarningCoordination::COORDINATED;
    envelope_config.coordinates_with = {"STALL_WARNING", "STALL_PROTECTION"};
    envelope_config.dal_b_required = true;
    
    // 2. Overspeed warning
    WarningConfig overspeed_config;
    overspeed_config.id = "FEP_OVERSPEED";
    overspeed_config.message = "OVERSPEED WARNING";
    overspeed_config.priority = WarningPriority::HIGH;
    overspeed_config.type = WarningType::COMBINED;
    overspeed_config.repeatable = true;
    overspeed_config.auto_reset = false;
    overspeed_config.repeat_interval = std::chrono::milliseconds(3000);  // 3 seconds
    overspeed_config.display_delay = std::chrono::milliseconds(500);
    overspeed_config.aural_delay = std::chrono::milliseconds(200);
    overspeed_config.visual_intensity = 1.0;
    overspeed_config.visual_color = "red";
    overspeed_config.aural_intensity = 1.0;
    overspeed_config.aural_frequency_hz = 1000;  // 1000 Hz tone (urgent)
    overspeed_config.source = Subsystem::ENVELOPE_PROTECTION;
    overspeed_config.coordination = WarningCoordination::MASTER;  // Master for speed-related warnings
    overspeed_config.dal_b_required = true;
    
    // 3. Envelope approaching warning
    WarningConfig approaching_config;
    approaching_config.id = "FEP_ENVELOPE_APPROACHING";
    approaching_config.message = "Approaching envelope limits";
    approaching_config.priority = WarningPriority::MEDIUM;
    approaching_config.type = WarningType::VISUAL;
    approaching_config.repeatable = false;
    approaching_config.auto_reset = true;
    approaching_config.duration = std::chrono::milliseconds(5000);  // 5 seconds
    approaching_config.display_delay = std::chrono::milliseconds(500);
    approaching_config.visual_intensity = 0.7;
    approaching_config.visual_color = "amber";
    approaching_config.source = Subsystem::ENVELOPE_PROTECTION;
    approaching_config.coordination = WarningCoordination::INDEPENDENT;
    approaching_config.dal_b_required = false;
    
    // Register all warning configurations
    status = warning_system_->registerWarning(envelope_config);
    if (status != StatusCode::OK) return status;
    
    status = warning_system_->registerWarning(overspeed_config);
    if (status != StatusCode::OK) return status;
    
    status = warning_system_->registerWarning(approaching_config);
    if (status != StatusCode::OK) return status;

    WarningConfig recovery_config{};
    recovery_config.id = "FEP_RECOVERY_TIMEOUT";
    recovery_config.message = "FEP RECOVERY DEADLINE MISSED";
    recovery_config.priority = WarningPriority::HIGH;
    recovery_config.type = WarningType::COMBINED;
    recovery_config.repeatable = true;
    recovery_config.auto_reset = false;
    recovery_config.display_delay = std::chrono::milliseconds(500);
    recovery_config.aural_delay = std::chrono::milliseconds(200);
    recovery_config.visual_color = "red";
    recovery_config.source = Subsystem::ENVELOPE_PROTECTION;
    recovery_config.dal_b_required = true;
    status = warning_system_->registerWarning(recovery_config);
    if (status != StatusCode::OK) return status;
    
    return StatusCode::OK;
}

StatusCode StandardFEP::setVMOOverspeedMargin(double margin_knots) {
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);

    const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
    if (!std::isfinite(vmo) || !std::isfinite(margin_knots) || vmo <= 0.0 ||
        margin_knots < REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS || margin_knots >= vmo) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Rejected VMO margin. It must be at least " +
                     std::to_string(REQUIRED_VMO_OVERSPEED_MARGIN_KNOTS) +
                     " knots and below VMO.");
        return StatusCode::INVALID_CONFIGURATION;
    }

    auto limits = aircraft_config_.envelope_limits;
    limits.vmo_overspeed_margin_knots = margin_knots;
    if (!validateEnvelopeLimits(limits)) {
        return StatusCode::INVALID_CONFIGURATION;
    }
    aircraft_config_.envelope_limits = limits;
    envelope_calculator_ = std::make_unique<FlightEnvelopeCalculator>(aircraft_config_);
    refreshInterventionLimits();
    return StatusCode::OK;
}

std::pair<size_t, size_t> StandardFEP::getTimingComplianceStats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {static_cast<size_t>(intervention_timing_.timing_violations),
            static_cast<size_t>(intervention_timing_.evaluated_events)};
}

double StandardFEP::getLastResponseTimeMs() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return intervention_timing_.latest_response_time_ms;
}

uint16_t StandardFEP::getLastAppliedProtectionLimitMask() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_applied_protection_limit_mask_;
}

FEPInterventionDeliveryToken StandardFEP::getInterventionDeliveryToken(
    uint16_t limit_mask) const {
    std::lock_guard<std::mutex> lock(mutex_);
    FEPInterventionDeliveryToken token;
    for (size_t index = 0; index < FEP_LIMIT_TYPE_COUNT; ++index) {
        const uint16_t bit = static_cast<uint16_t>(1U << index);
        const auto& record = intervention_timing_.latest_by_limit[index];
        if ((limit_mask & bit) != 0U && record.active && !record.delivered &&
            record.event_id != 0) {
            token.limit_mask |= bit;
            token.event_ids[index] = record.event_id;
        }
    }
    return token;
}

void StandardFEP::recordInterventionDeliveryAttempt(
    const FEPInterventionDeliveryToken& token,
    TimePoint attempted_at,
    bool accepted) {
    if (attempted_at == TimePoint{} || attempted_at > std::chrono::steady_clock::now()) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (size_t index = 0; index < FEP_LIMIT_TYPE_COUNT; ++index) {
        const uint16_t bit = static_cast<uint16_t>(1U << index);
        if ((token.limit_mask & bit) == 0U || token.event_ids[index] == 0) {
            continue;
        }
        auto& record = intervention_timing_.latest_by_limit[index];
        if (record.event_id != token.event_ids[index] || !record.active ||
            record.delivered || attempted_at < record.detected_at) {
            continue;
        }

        const double response_time_ms = std::chrono::duration<double, std::milli>(
            attempted_at - record.detected_at).count();
        if (!accepted) {
            ++record.failed_delivery_attempts;
            ++intervention_timing_.failed_delivery_attempts;
        } else {
            record.delivered = true;
            record.delivered_at = attempted_at;
            record.response_time_ms = response_time_ms;
            intervention_timing_.latest_response_time_ms = response_time_ms;
            intervention_timing_.maximum_response_time_ms = std::max(
                intervention_timing_.maximum_response_time_ms, response_time_ms);
            ++intervention_timing_.delivered_events;
            if (!record.timing_violation) {
                ++intervention_timing_.evaluated_events;
            }
        }

        if (response_time_ms > intervention_timing_.budget_ms && !record.timing_violation) {
            record.timing_violation = true;
            ++intervention_timing_.timing_violations;
            if (!accepted) {
                ++intervention_timing_.evaluated_events;
            }
        }
    }
}

FEPInterventionTimingEvidence StandardFEP::getInterventionTimingEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    auto evidence = intervention_timing_;
    for (const auto& record : intervention_timing_.latest_by_limit) {
        if (record.active && !record.delivered) {
            ++evidence.pending_events;
        }
    }
    return evidence;
}

double StandardFEP::getLastAoAControlErrorDegrees() const {
    return last_aoa_control_error_deg_.load();
}

bool StandardFEP::isProtectionApplied(const ControlCommands& original, const ControlCommands& protected_cmds) const {
    const double threshold = 0.001; // Small threshold for floating point comparison

    return (std::abs(original.elevator - protected_cmds.elevator) > threshold) ||
           (std::abs(original.aileron - protected_cmds.aileron) > threshold) ||
           (std::abs(original.rudder - protected_cmds.rudder) > threshold);
}

void StandardFEP::validateAoAControlAccuracy(const ControlCommands& original, const ControlCommands& protected_cmds) {
    // Check if AoA protection was likely applied (elevator change suggests pitch control)
    const double elevator_change = std::abs(original.elevator - protected_cmds.elevator);
    if (elevator_change < 0.001) {
        aoa_accuracy_log_active_ = false;
        return; // No significant elevator change, likely no AoA protection
    }

    // Get AoA accuracy requirement from configuration
    const double aoa_accuracy_requirement = aircraft_config_.envelope_limits.aoa_control_accuracy_deg;

    // Find AoA limits to check if we're in AoA protection range
    auto max_aoa_it = std::find_if(limits_.begin(), limits_.end(),
                                  [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });

    if (max_aoa_it == limits_.end() ||
        (!max_aoa_it->approaching && !max_aoa_it->exceeding)) {
        aoa_accuracy_log_active_ = false;
        return;
    }

    if (!std::isfinite(current_state_.angle_of_attack) ||
        !current_state_.sensor_status.any_aoa_valid ||
        current_state_.sensor_status.all_aoa_invalid) {
        last_aoa_control_error_deg_ = std::numeric_limits<double>::quiet_NaN();
        aoa_accuracy_log_active_ = false;
        return;
    }

    const double aoa_error = std::max(
        0.0, current_state_.angle_of_attack - max_aoa_it->hard_limit);
    last_aoa_control_error_deg_ = aoa_error;
    if (aoa_error > aoa_accuracy_requirement && !aoa_accuracy_log_active_) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                       "Measured angle of attack exceeds its configured tolerance: " +
                       std::to_string(aoa_error) + " degrees");
        aoa_accuracy_log_active_ = true;
    } else if (aoa_error <= aoa_accuracy_requirement) {
        aoa_accuracy_log_active_ = false;
    }
}

void StandardFEP::applyConfigurableVMOPrevention(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Override or limit pitch commands when VMO overspeed protection is active");

    // Get configurable VMO parameters
    const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
    const double margin = aircraft_config_.envelope_limits.vmo_overspeed_margin_knots;
    const double speed_threshold = vmo - margin;
    const double PRE_THRESHOLD_ZONE = -2.0;
    const double THRESHOLD_ZONE = 0.0;
    const double WARNING_ZONE = 2.0;
    const double CRITICAL_ZONE = margin;
    const bool protection_was_active = vmo_protection_active_;
    const ControlCommands before_protection = commands;

    // Generate nose up pitch protection at the configured VMO margin
    // Calculate speed relative to the configured VMO threshold
    double speed_to_threshold = state.airspeed - speed_threshold;

    if (speed_to_threshold >= PRE_THRESHOLD_ZONE) {  // Start monitoring 2 knots before threshold
        // Define overspeed protection zones
        // Calculate graduated nose up command based on speed zone
        double nose_up_command = 0.0;
        bool apply_command = false;

        if (speed_to_threshold < THRESHOLD_ZONE) {
            // Pre-threshold zone: Prepare for intervention
            // No command yet, but system is armed
            AP_LOG_DEBUG(Subsystem::ENVELOPE_PROTECTION,
                        "VMO protection armed: " + std::to_string(std::abs(speed_to_threshold))
                        + " knots before VMO " + std::to_string(margin) + " threshold");

        } else if (speed_to_threshold >= THRESHOLD_ZONE && speed_to_threshold < WARNING_ZONE) {
            // Threshold zone: Initiate explicit nose up command
            double zone_ratio = speed_to_threshold / WARNING_ZONE;
            nose_up_command = -0.1 - (zone_ratio * 0.1);  // -0.1 to -0.2 elevator units
            apply_command = true;

            if (!protection_was_active) {
                AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                           "VMO " + std::to_string(margin) + " protection ACTIVE: Initiating nose up pitch command");
            }

        } else if (speed_to_threshold >= WARNING_ZONE && speed_to_threshold < CRITICAL_ZONE) {
            // Warning zone: Stronger nose up command
            double zone_ratio = (speed_to_threshold - WARNING_ZONE) / (CRITICAL_ZONE - WARNING_ZONE);
            nose_up_command = -0.2 - (zone_ratio * 0.2);  // -0.2 to -0.4 elevator units
            apply_command = true;

            if (!protection_was_active) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                              "VMO protection WARNING: Speed " + std::to_string(state.airspeed)
                              + " knots, applying nose up command: " + std::to_string(nose_up_command));
            }

        } else if (speed_to_threshold >= CRITICAL_ZONE) {
            // Critical zone: Maximum nose up command
            double excess_ratio = std::min((speed_to_threshold - CRITICAL_ZONE) / 5.0, 1.0);
            nose_up_command = -0.4 - (excess_ratio * 0.1);  // -0.4 to -0.5 elevator units
            apply_command = true;

            if (!protection_was_active) {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                            "VMO protection CRITICAL: At or exceeding VMO! Speed " + std::to_string(state.airspeed)
                            + " knots, maximum nose up command: " + std::to_string(nose_up_command));
            }
        }

        // Apply the nose up command if needed
        if (apply_command) {
            // Check if pilot is commanding nose down, which would worsen overspeed
            if (commands.elevator > 0.0) {
                // Pilot commanding nose-down - override completely
                commands.elevator = nose_up_command;

                if (!protection_was_active) {
                    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                                  "VMO protection overriding pilot nose down input");
                }

            } else if (commands.elevator > nose_up_command) {
                // Pilot command is less nose up than protection requires
                commands.elevator = nose_up_command;

            } else {
                // Pilot already commands sufficient nose up, so augment if needed
                // Use FEP overspeed pitch calculator for optimal command
                if (fep_overspeed_calculator_) {
                    auto pitch_result = fep_overspeed_calculator_->calculateNoseUpCommand(
                        state, vmo, margin);

                    if (pitch_result.command_valid && pitch_result.pitch_command < commands.elevator) {
                        commands.elevator = pitch_result.pitch_command;

                        if (!protection_was_active) {
                            AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                                       "VMO protection using calculated optimal command: "
                                       + std::to_string(pitch_result.pitch_command));
                        }
                    }
                }
            }

            vmo_protection_active_ = true;

            if (!protection_was_active) {
                std::cout << "VMO " << margin << " overspeed prevention active: "
                          << "Speed=" << state.airspeed << " knots, VMO=" << vmo
                          << ", Elevator command=" << commands.elevator << std::endl;
            }

            // Update external warnings if available
            if (external_warning_ && !overspeed_warning_active_) {
                StatusCode warning_status = external_warning_->activateWarning("FEP_OVERSPEED_WARNING");
                if (warning_status == StatusCode::OK) {
                    overspeed_warning_active_ = true;
                }
            }
        } else {
            vmo_protection_active_ = false;
        }
    } else {
        vmo_protection_active_ = false;
        // Below pre threshold zone: ensure warnings are cleared
        if (external_warning_ && overspeed_warning_active_) {
            StatusCode warning_status = external_warning_->deactivateWarning("FEP_OVERSPEED_WARNING");
            if (warning_status == StatusCode::OK || warning_status == StatusCode::ERROR_INVALID_STATE) {
                overspeed_warning_active_ = false;
            }
        }
    }

    appendAppliedLimit(applied_limits, LimitType::MAX_SPEED,
                       before_protection, commands);
}

StatusCode StandardFEP::updateStickShaker(
    const AircraftState& state, const DynamicEnvelopeLimits& dynamic_limits) {
    if (!stick_shaker_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    const bool should_activate = enabled_ && std::isfinite(state.angle_of_attack) &&
        state.sensor_status.any_aoa_valid && !state.sensor_status.all_aoa_invalid &&
        std::isfinite(dynamic_limits.stick_shaker_aoa) &&
        state.angle_of_attack >= dynamic_limits.stick_shaker_aoa;
    double intensity = 0.0;
    if (should_activate) {
        const double range =
            dynamic_limits.critical_stall_aoa - dynamic_limits.stick_shaker_aoa;
        if (state.angle_of_attack >= dynamic_limits.critical_stall_aoa) {
            intensity = 1.0;
        } else if (range > 0.0) {
            intensity = std::clamp(
                (state.angle_of_attack - dynamic_limits.stick_shaker_aoa) / range,
                0.5,
                1.0);
        } else {
            intensity = 0.8;
        }
    }

    const auto previous = stick_shaker_->getDeviceState();
    const StatusCode request_status = stick_shaker_->setRequest(
        StickShaker::RequestSource::FEP, should_activate, intensity,
        state.airspeed, state.vstall_current);
    if (external_warning_ &&
        previous.requested[static_cast<size_t>(StickShaker::RequestSource::FEP)] != should_activate) {
        if (should_activate) {
            external_warning_->activateWarning("FEP_STALL_WARNING");
        } else {
            external_warning_->deactivateWarning("FEP_STALL_WARNING");
        }
    }

    const bool active = stick_shaker_->getDeviceState().active;
    if (active && !previous.active) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                       "Stick shaker activated at AoA " + std::to_string(state.angle_of_attack) +
                       " deg and speed " + std::to_string(state.airspeed) + " kts");
    } else if (!active && previous.active) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Stick shaker no longer active");
    }
    return request_status;
}

StatusCode StandardFEP::updateVisualWarnings(const std::vector<EnvelopeLimit>& limits) {
    if (!warning_system_ && !external_warning_) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    // Track overall warning state
    bool any_warning_active = false;
    bool any_caution_active = false;
    
    // Process each limit for visual warnings
    for (const auto& limit : limits) {
        bool warning_needed = false;
        WarningPriority priority = WarningPriority::LOW;
        std::string warning_id;
        std::string message;
        
        // Determine warning need and priority based on limit state
        if (limit.exceeding) {
            warning_needed = true;
            priority = WarningPriority::HIGH;
            warning_id = "FEP_" + limit.name + "_EXCEEDED";
            message = limit.name + " LIMIT EXCEEDED";
            any_warning_active = true;
        } else if (limit.approaching) {
            warning_needed = true;
            priority = WarningPriority::MEDIUM;
            warning_id = "FEP_" + limit.name + "_APPROACHING";
            message = limit.name + " LIMIT APPROACHING";
            any_caution_active = true;
        }
        
        // Activate or deactivate warnings as needed
        if (warning_system_) {
            if (warning_needed) {
                // Create warning configuration if not already registered
                WarningConfig config;
                config.id = warning_id;
                config.message = message;
                config.priority = priority;
                config.type = WarningType::COMBINED;  // Visual + aural
                config.repeatable = true;
                config.auto_reset = true;
                config.duration = std::chrono::milliseconds(0);  // Persistent until cleared
                config.visual_intensity = (priority == WarningPriority::HIGH) ? 1.0 : 0.7;
                config.visual_color = (priority == WarningPriority::HIGH) ? "red" : "amber";
                config.source = Subsystem::ENVELOPE_PROTECTION;
                
                // Register and activate warning
                warning_system_->registerWarning(config);
                warning_system_->activateWarning(warning_id);
            } else {
                // Deactivate warning if it was active
                if (warning_system_->isWarningActive(warning_id)) {
                    warning_system_->deactivateWarning(warning_id);
                }
            }
        }
    }
    
    // Update external warning interface (master caution/warning lights)
    if (external_warning_) {
        if (any_warning_active && !visual_warnings_active_) {
            external_warning_->activateWarning("FEP_ENVELOPE_CAUTION");
            visual_warnings_active_ = true;
        } else if (!any_warning_active && !any_caution_active && visual_warnings_active_) {
            external_warning_->deactivateWarning("FEP_ENVELOPE_CAUTION");
            visual_warnings_active_ = false;
        }
    }
    
    return StatusCode::OK;
}

ControlCommands StandardFEP::processPilotOverrideCoordination(const ControlCommands& commands,
                                                             const ControlCommands& pilot_inputs) {
    if (!pilot_override_manager_) {
        return commands;
    }
    
    // Update pilot override manager with current state
    FlightPhase current_phase = detectFlightPhaseFromState(current_state_);
    pilot_override_manager_->processInputs(current_state_, pilot_inputs,
                                          current_phase, AutopilotMode::NONE);
    
    // Get current override state
    OverrideState override_state = pilot_override_manager_->getOverrideState();
    
    if (override_state.is_active || override_state.transition_in_progress) {
        // Process graceful transition between FEP and pilot control
        ControlCommands blended_commands = pilot_override_manager_->processGracefulTransition(
            commands, pilot_inputs);
        
        // Log override coordination
        if (override_state.transition_progress > 0.9) {
            AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                       "Pilot override complete - FEP releasing control");
        }
        
        return blended_commands;
    }
    
    // No override active, return FEP protected commands
    return commands;
}

ControlCommands StandardFEP::blendCommandsForTransition(const ControlCommands& fep_commands,
                                                       const ControlCommands& pilot_commands,
                                                       double blend_factor) {
    ControlCommands blended;
    
    // Ensure blend factor is in valid range
    blend_factor = std::max(0.0, std::min(1.0, blend_factor));
    
    // Blend each control axis
    blended.aileron = fep_commands.aileron * (1.0 - blend_factor) + 
                     pilot_commands.aileron * blend_factor;
    blended.elevator = fep_commands.elevator * (1.0 - blend_factor) + 
                      pilot_commands.elevator * blend_factor;
    blended.rudder = fep_commands.rudder * (1.0 - blend_factor) + 
                    pilot_commands.rudder * blend_factor;
    blended.throttle = fep_commands.throttle * (1.0 - blend_factor) +
                      pilot_commands.throttle * blend_factor;
    blended.pitch_trim = fep_commands.pitch_trim * (1.0 - blend_factor) +
                        pilot_commands.pitch_trim * blend_factor;
    blended.yaw_trim = fep_commands.yaw_trim * (1.0 - blend_factor) +
                      pilot_commands.yaw_trim * blend_factor;

    return blended;
}

void StandardFEP::applyCoordinatedBankProtection(
    ControlCommands& commands,
    const AircraftState& state,
    std::vector<LimitType>* applied_limits) {
    AP_REQUIREMENT_TRACE("FR-FEP-06",
        "Apply coordinated autopilot aileron limiting for overbank protection");

    if (!bank_angle_coordinator_) {
        applyBankAngleProtections(commands, state, applied_limits);
        return;
    }

    const ControlCommands before_protection = commands;

    const ProtectionStates protection_states = getCurrentProtectionStates();
    const auto bank_limit_it = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_BANK_ANGLE; });
    const double requested_bank_limit = bank_limit_it != limits_.end()
        ? bank_limit_it->hard_limit
        : aircraft_config_.envelope_limits.max_bank_angle_deg.hard_limit;
    const auto coordination_result = bank_angle_coordinator_->coordinateBankProtection(
        state, protection_states, requested_bank_limit);

    if (!coordination_result.coordination_applied && bank_limit_it == limits_.end()) {
        bank_coordination_log_active_ = false;
        return;
    }

    const double hard_bank_limit = std::max(
        0.001, std::min(requested_bank_limit,
                        coordination_result.coordinated_bank_limit));
    const double configured_soft_limit = bank_limit_it != limits_.end()
        ? bank_limit_it->soft_limit
        : hard_bank_limit;
    const double soft_bank_limit = std::min(
        std::max(0.0, configured_soft_limit),
        std::max(0.0, hard_bank_limit - 0.001));
    const double transition_span = std::max(0.001, hard_bank_limit - soft_bank_limit);

    const double roll = std::isfinite(state.attitude.roll) ? state.attitude.roll : 0.0;
    const double roll_rate = std::isfinite(state.roll_rate) ? state.roll_rate : 0.0;
    const double bank_direction = std::abs(roll) > 1.0e-6
        ? std::copysign(1.0, roll)
        : std::copysign(1.0, roll_rate == 0.0 ? 1.0 : roll_rate);
    const double braking_deceleration = predictBankBrakingDeceleration(
        aircraft_config_, state, bank_direction);
    const double predicted_peak = predictAttitudePeak(
        std::abs(roll), bank_direction * roll_rate, braking_deceleration);
    const double ratio = std::clamp(
        (predicted_peak - soft_bank_limit) / transition_span, 0.0, 1.0);

    if (ratio > 0.0) {
        double protection = -bank_direction * ratio * FEP_MAX_BANK_CORRECTION_COMMAND;
        if (!coordination_result.conflicts_detected.empty()) {
            protection *= 1.5;
        }
        protection = std::clamp(
            protection, -FEP_MAX_BANK_CORRECTION_COMMAND,
            FEP_MAX_BANK_CORRECTION_COMMAND);

        commands.aileron = combineBankProtectionCommand(
            commands.aileron, protection, bank_direction, ratio);

        if (predicted_peak >= hard_bank_limit || std::abs(roll) >= hard_bank_limit) {
            commands.aileron = bank_direction > 0.0
                ? std::min(commands.aileron, protection)
                : std::max(commands.aileron, protection);
        }

        commands.aileron = std::clamp(commands.aileron, -1.0, 1.0);
    }

    if (coordination_result.active_protections.size() > 1) {
        if (!bank_coordination_log_active_) {
            bank_coordination_log_active_ = true;
            AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "Bank angle coordinated with " +
                std::to_string(coordination_result.active_protections.size()) +
                " active protections, limit: " +
                std::to_string(hard_bank_limit) + " deg");
        }
    } else {
        bank_coordination_log_active_ = false;
    }

    appendAppliedLimit(applied_limits, LimitType::MAX_BANK_ANGLE,
                       before_protection, commands);
}

ProtectionStates StandardFEP::getCurrentProtectionStates() const {
    ProtectionStates states;
    
    // Check stall protection state
    auto aoa_limit = std::find_if(limits_.begin(), limits_.end(),
                                 [](const auto& limit) { return limit.type == LimitType::MAX_AOA; });
    if (aoa_limit != limits_.end()) {
        states.stall_protection_active = aoa_limit->exceeding || aoa_limit->approaching;
        states.stall_margin = aoa_limit->hard_limit - current_state_.angle_of_attack;
    }
    
    // Check overspeed protection state
    auto speed_limit = std::find_if(limits_.begin(), limits_.end(),
                                   [](const auto& limit) { return limit.type == LimitType::MAX_SPEED; });
    if (speed_limit != limits_.end()) {
        states.overspeed_protection_active = speed_limit->exceeding || speed_limit->approaching;
        states.overspeed_margin = speed_limit->hard_limit - current_state_.airspeed;
    }
    
    // Check load factor protection state
    const auto max_g_limit = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
    const auto min_g_limit = std::find_if(limits_.begin(), limits_.end(),
        [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
    if (std::isfinite(current_state_.nz) &&
        (max_g_limit != limits_.end() || min_g_limit != limits_.end())) {
        const bool positive_limit_active = max_g_limit != limits_.end() &&
            (max_g_limit->exceeding || max_g_limit->approaching);
        const bool negative_limit_active = min_g_limit != limits_.end() &&
            (min_g_limit->exceeding || min_g_limit->approaching);
        states.load_factor_protection_active =
            positive_limit_active || negative_limit_active;

        double positive_margin = std::numeric_limits<double>::infinity();
        if (max_g_limit != limits_.end() && std::isfinite(max_g_limit->hard_limit)) {
            positive_margin = max_g_limit->hard_limit - current_state_.nz;
        }
        double negative_margin = std::numeric_limits<double>::infinity();
        if (min_g_limit != limits_.end() && std::isfinite(min_g_limit->hard_limit)) {
            negative_margin = current_state_.nz - min_g_limit->hard_limit;
        }
        states.g_margin = std::min(positive_margin, negative_margin);
    }
    
    // Check pitch protection state
    auto pitch_up_limit = std::find_if(limits_.begin(), limits_.end(),
                                      [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_UP; });
    auto pitch_down_limit = std::find_if(limits_.begin(), limits_.end(),
                                        [](const auto& limit) { return limit.type == LimitType::MAX_PITCH_DOWN; });
    states.pitch_protection_active = 
        (pitch_up_limit != limits_.end() && (pitch_up_limit->exceeding || pitch_up_limit->approaching)) ||
        (pitch_down_limit != limits_.end() && (pitch_down_limit->exceeding || pitch_down_limit->approaching));
    
    return states;
}

RecoveryTrajectory StandardFEP::getOptimalRecoveryTrajectory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_recovery_trajectory_;
}

bool StandardFEP::isRecoveryTrajectoryActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return recovery_trajectory_active_;
}

bool StandardFEP::isRecoveryDeadlineActionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return recovery_deadline_action_active_;
}

bool StandardFEP::wasRecoveryTimeoutTriggered() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return recovery_timeout_occurred_;
}

size_t StandardFEP::getRecoveryTimeoutCount() const {
    return recovery_timeout_count_.load();
}

double StandardFEP::getRecoveryElapsedTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recovery_monitor_active_) {
        return 0.0;
    }
    auto now = recovery_clock_();
    return std::chrono::duration<double>(now - recovery_start_time_).count();
}

void StandardFEP::setDynamicMarginsEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_margins_enabled_ = enabled;

    if (enabled) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "Dynamic margin adjustment enabled - margins will adapt to flight conditions");
    } else {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "Dynamic margin adjustment disabled - using fixed baseline margins");
    }
}

bool StandardFEP::isDynamicMarginsEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dynamic_margins_enabled_;
}

std::string StandardFEP::getDynamicMarginReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!dynamic_margin_adjuster_) {
        return "Dynamic margin adjuster not available";
    }

    return dynamic_margin_adjuster_->generateAdjustmentReport();
}

std::string StandardFEP::getWarningTimingCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fep_warning_coordinator_) {
        return "FEP Warning Coordinator not initialized - cannot generate timing report";
    }

    return fep_warning_coordinator_->generateTimingCertificationReport();
}

bool StandardFEP::isWarningTimingCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fep_warning_coordinator_) {
        return intervention_timing_.timing_violations == 0;
    }

    return fep_warning_coordinator_->isTimingCompliant();
}

FEPCautionLightState StandardFEP::getCautionLightState() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!fep_warning_coordinator_) {
        // Return default state if coordinator not available
        FEPCautionLightState default_state;
        default_state.master_warning_active = false;
        default_state.master_caution_active = false;
        default_state.overspeed_light_active = false;
        default_state.underspeed_light_active = false;
        default_state.stall_warning_light_active = false;
        default_state.envelope_protection_light_active = false;
        default_state.bank_angle_light_active = false;
        default_state.load_factor_light_active = false;
        default_state.timing_compliant = true;
        return default_state;
    }

    return fep_warning_coordinator_->getCautionLightState();
}

// ============================================================================
// SR-FEP-04: Redundant Monitoring Channels Implementation
// ============================================================================

FEPRedundantMonitoringChannels* StandardFEP::getRedundantMonitoring() {
    std::lock_guard<std::mutex> lock(mutex_);
    return redundant_monitoring_.get();
}

std::shared_ptr<FEPRedundantMonitoringChannels>
StandardFEP::getRedundantMonitoringHandle() {
    std::lock_guard<std::mutex> lock(mutex_);
    return redundant_monitoring_;
}

bool StandardFEP::isRedundantMonitoringAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!redundant_monitoring_) {
        return false;
    }
    return redundant_monitoring_->isProtectionAvailable();
}

std::string StandardFEP::getRedundantMonitoringCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!redundant_monitoring_) {
        return "Redundant Monitoring Channels not initialized - SR-FEP-04 not implemented";
    }
    return redundant_monitoring_->generateCertificationReport();
}

void StandardFEP::setRedundantMonitoringEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (enabled && !redundant_monitoring_) {
        // Initialize redundant monitoring channels if not already created
        RedundantMonitoringConfig config;
        config.num_channels = 2;
        config.min_channels_for_protection = 1;  // Single channel fallback allowed
        config.min_confidence_required = 0.6;
        config.airspeed_discrepancy_threshold_kts = 5.0;
        config.aoa_discrepancy_threshold_deg = 1.0;
        config.bank_angle_discrepancy_threshold_deg = 2.0;

        redundant_monitoring_ = std::make_shared<FEPRedundantMonitoringChannels>(
            aircraft_config_, config);

        StatusCode status = redundant_monitoring_->initialize();
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                        "Failed to initialize redundant monitoring channels for SR-FEP-04");
            redundant_monitoring_.reset();
            return;
        }

        // Set up callbacks for discrepancy notifications
        redundant_monitoring_->setDiscrepancyCallback(
            [](const ChannelDiscrepancy& discrepancy) {
                AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                              "Redundant monitoring discrepancy: type="
                              + std::to_string(static_cast<int>(discrepancy.parameter_type))
                              + " magnitude=" + std::to_string(discrepancy.discrepancy_magnitude));
            });

        redundant_monitoring_->setChannelFailureCallback(
            [](int channel_id, const std::string& reason) {
                AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                            "Redundant monitoring channel " + std::to_string(channel_id)
                            + " failed: " + reason);
            });

        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "SR-FEP-04: Redundant monitoring channels enabled with dual channel configuration");
    } else if (!enabled && redundant_monitoring_) {
        redundant_monitoring_.reset();
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "SR-FEP-04: Redundant monitoring channels disabled");
    }
}

StatusCode StandardFEP::updateRedundantMonitoring(const std::vector<AircraftState>& states) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!redundant_monitoring_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    return redundant_monitoring_->update(states);
}

// ============================================================================
// SR-FEP-06: Degraded Mode Controller Implementation
// ============================================================================

FEPDegradedModeController* StandardFEP::getDegradedModeController() {
    std::lock_guard<std::mutex> lock(mutex_);
    return degraded_mode_controller_.get();
}

bool StandardFEP::isInDegradedMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!degraded_mode_controller_) {
        return false;
    }
    return degraded_mode_controller_->isInDegradedMode();
}

FEPDegradedModeState StandardFEP::getDegradedModeState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!degraded_mode_controller_) {
        FEPDegradedModeState default_state;
        default_state.severity = DegradedModeSeverity::NORMAL;
        default_state.is_degraded = false;
        default_state.protection_available = true;
        default_state.summary = "Degraded mode controller not initialized";
        return default_state;
    }
    return degraded_mode_controller_->getDegradedModeState();
}

FEPFusedSensorValues StandardFEP::getFusedSensorValues() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!degraded_mode_controller_) {
        FEPFusedSensorValues default_values;
        default_values.airspeed_kts = current_state_.airspeed;
        default_values.airspeed_valid = true;
        default_values.airspeed_confidence = 1.0;
        default_values.aoa_deg = current_state_.angle_of_attack;
        default_values.aoa_valid = true;
        default_values.aoa_confidence = 1.0;
        default_values.bank_angle_deg = current_state_.attitude.roll;
        default_values.bank_angle_valid = true;
        default_values.bank_angle_confidence = 1.0;
        default_values.pitch_angle_deg = current_state_.attitude.pitch;
        default_values.pitch_valid = true;
        default_values.pitch_angle_confidence = 1.0;
        default_values.load_factor_g = current_state_.load_factor_g;
        default_values.load_factor_valid = std::isfinite(current_state_.nz);
        default_values.load_factor_confidence = default_values.load_factor_valid ? 1.0 : 0.0;
        default_values.all_critical_valid = true;
        default_values.protection_feasible = true;
        return default_values;
    }
    return degraded_mode_controller_->getFusedSensorValues();
}

std::string StandardFEP::getDegradedModeCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!degraded_mode_controller_) {
        return "Degraded Mode Controller not initialized - SR-FEP-06 not implemented";
    }
    return degraded_mode_controller_->generateCertificationReport();
}

bool StandardFEP::configureHysteresis(const HysteresisConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!pitch_authority_enforcer_) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Pitch authority enforcer not initialized, cannot configure hysteresis");
        return false;
    }

    bool result = pitch_authority_enforcer_->configureHysteresis(config);
    if (result) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP hysteresis configuration updated via system level API");
    }
    return result;
}

bool StandardFEP::setHysteresis(double entry_offset_pct, double exit_offset_pct) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!pitch_authority_enforcer_) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Pitch authority enforcer not initialized, cannot set hysteresis");
        return false;
    }

    bool result = pitch_authority_enforcer_->setHysteresis(entry_offset_pct, exit_offset_pct);
    if (result) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP hysteresis deadband set: entry=" + std::to_string(entry_offset_pct)
                 + "%, exit=" + std::to_string(exit_offset_pct) + "%");
    }
    return result;
}

HysteresisConfiguration StandardFEP::getHysteresis() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!pitch_authority_enforcer_) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "Pitch authority enforcer not initialized, returning default hysteresis");
        return HysteresisConfiguration{};
    }

    return pitch_authority_enforcer_->getHysteresis();
}

PitchAuthorityReserveEnforcer* StandardFEP::getPitchAuthorityReserveEnforcer() {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_authority_enforcer_.get();
}

bool StandardFEP::isPitchAuthorityEnforcementEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_authority_enforcement_enabled_ && pitch_authority_enforcer_ != nullptr;
}

void StandardFEP::setPitchAuthorityEnforcementEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    pitch_authority_enforcement_enabled_ = enabled;
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, std::string("Pitch authority enforcement ") + (enabled ? "enabled" : "disabled"));
}

// ============================================================================
// Load Factor Coordinator Implementation
// ============================================================================

FEPLoadFactorCoordinator* StandardFEP::getLoadFactorCoordinator() {
    std::lock_guard<std::mutex> lock(mutex_);
    return load_factor_coordinator_.get();
}

bool StandardFEP::isLoadFactorProtectionActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!load_factor_coordinator_) {
        return false;
    }
    return load_factor_coordinator_->isProtectionActive();
}

void StandardFEP::setLoadFactorCoordinationEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (load_factor_coordinator_) {
        load_factor_coordinator_->setEnabled(enabled);
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, std::string("Load factor coordination ") + (enabled ? "enabled" : "disabled"));
    }
}

std::string StandardFEP::getLoadFactorCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!load_factor_coordinator_) {
        return "Load factor coordinator not initialized";
    }
    return load_factor_coordinator_->generateCertificationReport();
}

// ============================================================================
// Pitch Coordinator Implementation
// ============================================================================

FEPPitchCoordinator* StandardFEP::getPitchCoordinator() {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_coordinator_.get();
}

bool StandardFEP::isPitchCoordinationActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pitch_coordinator_) {
        return false;
    }
    return pitch_coordinator_->isCoordinationActive();
}

void StandardFEP::setPitchCoordinationEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pitch_coordinator_) {
        pitch_coordinator_->setEnabled(enabled);
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "Pitch coordination " + std::string(enabled ? "enabled" : "disabled"));
    }
}

std::string StandardFEP::getPitchCoordinationCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pitch_coordinator_) {
        return "Pitch coordinator not initialized";
    }
    return pitch_coordinator_->generateCertificationReportString();
}

// ============================================================================
// IR-FEP-05: Aircraft Configuration Change Interface Implementation
// ============================================================================

StatusCode StandardFEP::onAircraftConfigurationChange(
    const AircraftConfigurationChangeData& config_data) {
    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> writer_lock(writer_guard_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);

    configuration_changes_received_++;

    if (!config_data.valid || !std::isfinite(config_data.flap_position_deg) ||
        !std::isfinite(config_data.slat_position_deg) ||
        !std::isfinite(config_data.cg_position_pct) || !std::isfinite(config_data.weight_kg) ||
        !std::isfinite(config_data.speedbrake_position_pct) ||
        config_data.flap_position_deg < 0.0 ||
        aircraft_config_.flight_envelope_params.flap_configurations.empty() ||
        config_data.flap_position_deg >
            aircraft_config_.flight_envelope_params.flap_configurations.back().position_deg ||
        config_data.flap_detent < 0 ||
        config_data.slat_position_deg < 0.0 || config_data.slat_position_deg > 90.0 ||
        config_data.speedbrake_position_pct < 0.0 ||
        config_data.speedbrake_position_pct > 100.0 ||
        config_data.cg_position_pct < 0.0 || config_data.cg_position_pct > 100.0 ||
        config_data.weight_kg < 0.0) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "IR-FEP-05: Received invalid configuration data");
        return StatusCode::INVALID_PARAMETER;
    }

    previous_configuration_ = current_configuration_;
    current_configuration_ = config_data;
    current_configuration_.sequence_number = ++configuration_sequence_number_;
    current_configuration_.timestamp = std::chrono::steady_clock::now();
    last_configuration_update_ = current_configuration_.timestamp;
    configuration_interface_active_ = true;
    coordinated_stall_thresholds_ = {};

    ConfigurationChangeType change_type = determineConfigurationChangeType(
        previous_configuration_, current_configuration_);

    if (change_type != ConfigurationChangeType::MULTIPLE) {
        AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                   "IR-FEP-05: Configuration change received, type: " +
                   std::to_string(static_cast<int>(change_type)) + ", seq: " + std::to_string(configuration_sequence_number_));
    }

    applyEnvelopeConfiguration(current_state_, current_configuration_);

    if (envelope_calculator_) {
        refreshDynamicLimits(envelope_calculator_->calculateLimits(current_state_));
        refreshInterventionLimits();
    }

    ConfigurationChangeEvent event;
    event.change_type = change_type;
    event.previous_config = previous_configuration_;
    event.new_config = current_configuration_;
    event.event_time = current_configuration_.timestamp;
    event.description = generateConfigurationChangeDescription(
        previous_configuration_, current_configuration_);
    event.requires_limit_recalculation = true;

    for (const auto& callback : configuration_change_callbacks_) {
        if (callback) {
            callback(event);
        }
    }

    auto end_time = std::chrono::steady_clock::now();
    auto processing_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time).count();

    if (processing_time_ms <= CONFIG_CHANGE_TIMING_REQUIREMENT_MS) {
        configuration_changes_processed_in_time_++;
    } else {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "IR-FEP-05: Configuration change processing exceeded timing requirement: "
                      + std::to_string(processing_time_ms) + "ms > " + std::to_string(CONFIG_CHANGE_TIMING_REQUIREMENT_MS) + "ms");
    }

    return StatusCode::OK;
}

StatusCode StandardFEP::registerConfigurationChangeCallback(
    AircraftConfigurationChangeCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!callback) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                      "IR-FEP-05: Attempted to register null configuration change callback");
        return StatusCode::INVALID_PARAMETER;
    }

    configuration_change_callbacks_.push_back(callback);
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "IR-FEP-05: Configuration change callback registered, total: "
               + std::to_string(configuration_change_callbacks_.size()));

    return StatusCode::OK;
}

AircraftConfigurationChangeData StandardFEP::getCurrentConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_configuration_;
}

bool StandardFEP::isConfigurationChangeInterfaceActive() const {
    if (!configuration_interface_active_) {
        return false;
    }

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_configuration_update_).count();

    return elapsed < 10;
}

std::pair<size_t, size_t> StandardFEP::getConfigurationChangeStats() const {
    return {configuration_changes_received_.load(),
            configuration_changes_processed_in_time_.load()};
}

std::string StandardFEP::getConfigurationInterfaceComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "================================================================\n";
    report << "IR-FEP-05: Aircraft Configuration Change Interface Compliance Report\n";
    report << "================================================================\n\n";

    report << "1. Interface Status\n";
    report << "   Active: " << (isConfigurationChangeInterfaceActive() ? "YES" : "NO") << "\n";
    report << "   Registered Callbacks: " << configuration_change_callbacks_.size() << "\n";
    report << "   Current Sequence Number: " << configuration_sequence_number_ << "\n\n";

    report << "2. Processing Statistics\n";
    report << "   Total Changes Received: " << configuration_changes_received_.load() << "\n";
    report << "   Changes Processed Within Timing: " << configuration_changes_processed_in_time_.load() << "\n";

    double compliance_rate = 0.0;
    if (configuration_changes_received_ > 0) {
        compliance_rate = (static_cast<double>(configuration_changes_processed_in_time_) /
                          configuration_changes_received_) * 100.0;
    }
    report << "   Timing Compliance Rate: " << std::fixed << std::setprecision(2)
           << compliance_rate << "%\n";
    report << "   Timing Requirement: " << CONFIG_CHANGE_TIMING_REQUIREMENT_MS << "ms\n\n";

    report << "3. Current Configuration State\n";
    report << "   Flaps Extended: " << (current_configuration_.flaps_extended ? "YES" : "NO") << "\n";
    report << "   Flap Position: " << current_configuration_.flap_position_deg << " deg\n";
    report << "   Flap Detent: " << current_configuration_.flap_detent << "\n";
    report << "   Gear Extended: " << (current_configuration_.gear_extended ? "YES" : "NO") << "\n";
    report << "   Gear Locked: " << (current_configuration_.gear_locked ? "YES" : "NO") << "\n";
    report << "   Gear In Transit: " << (current_configuration_.gear_in_transit ? "YES" : "NO") << "\n";
    report << "   Weight: " << current_configuration_.weight_kg << " kg\n";
    report << "   CG Position: " << current_configuration_.cg_position_pct << "%\n\n";

    report << "4. DO-178C Compliance Assessment\n";
    report << "   FR-FEP-01 (Monitor Speed): COMPLIANT (configuration affects limits)\n";
    report << "   FR-FEP-05 (Intervene at Limits): COMPLIANT (limits updated on config change)\n";
    report << "   IR-FEP-05 (Config Interface): "
           << (compliance_rate >= 99.0 ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "   PR-FEP-01 (200ms Response): "
           << intervention_timing_.delivered_events << " delivered, "
           << intervention_timing_.timing_violations << " deadline misses\n\n";

    report << "5. Interface Design\n";
    report << "   Reception Method: Active (onAircraftConfigurationChange)\n";
    report << "   Notification Method: Callback based\n";
    report << "   Limit Update: Immediate on configuration change\n";
    report << "   State Tracking: Sequence numbered with timestamps\n\n";

    report << "================================================================\n";
    report << "Report Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n";
    report << "================================================================\n";

    return report.str();
}

ConfigurationChangeType StandardFEP::determineConfigurationChangeType(
    const AircraftConfigurationChangeData& previous,
    const AircraftConfigurationChangeData& current) {

    int change_count = 0;
    ConfigurationChangeType last_change = ConfigurationChangeType::MULTIPLE;

    if (previous.flaps_extended != current.flaps_extended ||
        std::abs(previous.flap_position_deg - current.flap_position_deg) > 0.1 ||
        previous.flap_detent != current.flap_detent) {
        change_count++;
        last_change = ConfigurationChangeType::FLAP_POSITION;
    }

    if (previous.gear_extended != current.gear_extended ||
        previous.gear_locked != current.gear_locked ||
        previous.gear_in_transit != current.gear_in_transit) {
        change_count++;
        last_change = ConfigurationChangeType::GEAR_STATE;
    }

    if (previous.slats_extended != current.slats_extended ||
        std::abs(previous.slat_position_deg - current.slat_position_deg) > 0.1) {
        change_count++;
        last_change = ConfigurationChangeType::SLAT_POSITION;
    }

    if (previous.speedbrakes_deployed != current.speedbrakes_deployed ||
        std::abs(previous.speedbrake_position_pct - current.speedbrake_position_pct) > 0.1) {
        change_count++;
        last_change = ConfigurationChangeType::SPEEDBRAKE_STATE;
    }

    if (std::abs(previous.weight_kg - current.weight_kg) > 10.0 ||
        std::abs(previous.cg_position_pct - current.cg_position_pct) > 0.1) {
        change_count++;
        last_change = ConfigurationChangeType::WEIGHT_CG;
    }

    return (change_count == 1) ? last_change : ConfigurationChangeType::MULTIPLE;
}

std::string StandardFEP::generateConfigurationChangeDescription(
    const AircraftConfigurationChangeData& previous,
    const AircraftConfigurationChangeData& current) {

    std::ostringstream desc;

    if (previous.flaps_extended != current.flaps_extended) {
        desc << "Flaps " << (current.flaps_extended ? "extended" : "retracted") << "; ";
    } else if (std::abs(previous.flap_position_deg - current.flap_position_deg) > 0.1) {
        desc << "Flap position changed from " << previous.flap_position_deg
             << " to " << current.flap_position_deg << " deg; ";
    }

    if (previous.gear_extended != current.gear_extended) {
        desc << "Gear " << (current.gear_extended ? "extended" : "retracted") << "; ";
    }
    if (previous.gear_in_transit != current.gear_in_transit) {
        desc << "Gear " << (current.gear_in_transit ? "in transit" : "transit complete") << "; ";
    }

    if (previous.slats_extended != current.slats_extended) {
        desc << "Slats " << (current.slats_extended ? "extended" : "retracted") << "; ";
    }

    if (previous.speedbrakes_deployed != current.speedbrakes_deployed) {
        desc << "Speedbrakes " << (current.speedbrakes_deployed ? "deployed" : "retracted") << "; ";
    }

    if (std::abs(previous.weight_kg - current.weight_kg) > 10.0) {
        desc << "Weight changed by " << (current.weight_kg - previous.weight_kg) << " kg; ";
    }

    std::string result = desc.str();
    if (result.empty()) {
        return "No significant configuration change";
    }
    return result;
}

std::unique_ptr<FlightEnvelopeProtection> createFEP(
    const AircraftConfiguration& config, std::shared_ptr<StickShaker> stick_shaker) {
    return std::make_unique<StandardFEP>(
        config, nullptr, StandardFEP::RecoveryClock{}, std::move(stick_shaker));
}

} // namespace ap
