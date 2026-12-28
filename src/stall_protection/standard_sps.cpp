#include "stall_protection.h"
#include "stall_protection/simplified_elevator_model.h"
#include "sps_sensor_fusion_interface.h"
#include "sps_warning_threshold_accuracy_validator.h"
#include "timing_validation.h"
#include "certification.h"
#include "flight_envelope_calculator.h"
#include "actuator_interface.h"
#include "data_fusion.h"
#include "stick_pusher_force_calibration.h"
#include "sensor_voting_algorithms.h"
#include "sensor_fusion_metadata.h"
#include "sensor_redundancy.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <exception>

namespace ap {

namespace {

constexpr int kProductionBayesianParticleCount = 100;
constexpr int kProductionBayesianMonteCarloSampleCount = 200;
constexpr const char* kUnknownAoASensorId = "AOA_SENSOR_ID_UNKNOWN";

std::string aoaSensorIdentity(const std::string& sensor_id) {
    return sensor_id.empty() ? kUnknownAoASensorId : sensor_id;
}

}

StandardSPS::StandardSPS(const AircraftConfiguration& config, WarningSystem* warning_system,
                         std::shared_ptr<StickShaker> stick_shaker)
    : enabled_(true),
      state_(StallProtectionState::NORMAL),
      base_stall_aoa_(config.stall_params.base_stall_aoa_deg),
      warning_margin_(config.stall_params.warning_margin_deg),
      protection_margin_(config.stall_params.protection_margin_deg),
      aoa_margin_(0.0),           // Current AoA margin (will be calculated)
      filtered_aoa_margin_(0.0),
      predicted_stall_(false),
      predicted_aoa_margin_(0.0),
      predicted_time_to_stall_sec_(std::numeric_limits<double>::max()),
      prediction_confidence_(0.0),
      prediction_window_sec_(3.0),  // 3-second prediction window by default
      aircraft_config_(config),
      warning_system_(warning_system),
      warnings_initialized_(false),
      kalman_filter_(nullptr),
      warning_start_time_(std::chrono::steady_clock::now()),
      warning_duration_tracked_(false),
      margin_violations_(0),
      warning_timing_violations_(0),
      pusher_timing_violations_(0),
      aoa_rate_violations_(0),
      warning_threshold_accuracy_violations_(0),
      last_computed_warning_threshold_deg_(0.0),
      last_specified_warning_threshold_deg_(0.0),
      last_threshold_error_deg_(0.0),
      warning_threshold_accuracy_valid_(true),
      last_accuracy_check_time_(std::chrono::steady_clock::now()),
      previous_state_valid_(false),
      observed_aoa_rate_deg_per_sec_(0.0),
      pitch_rate_contribution_(0.0),
      integrated_pitch_effect_(0.0),
      envelope_calculator_(std::make_unique<FlightEnvelopeCalculator>(config)),
      is_t_tail_aircraft_(false),
      deep_stall_detected_(false),
      deep_stall_specification_(std::make_unique<DeepStallThresholdSpecification>()),
      ice_contamination_factor_(0.0),
      ice_stall_speed_increase_(0.0),
      ice_stall_aoa_reduction_(0.0),
      thrust_asymmetry_factor_(0.0),
      rudder_effectiveness_factor_(1.0),
      approach_phase_active_(false),
      approach_phase_margin_factor_(1.3),  // 30% additional margin in approach
      hardware_interfaces_initialized_(false),
      autopilot_interface_(nullptr),
      sensor_fusion_interface_(nullptr),
      sensor_fusion_interface_active_(false),
      sensor_fusion_failure_logged_(false) {

    if (envelope_calculator_) {
        const StatusCode envelope_status = envelope_calculator_->initialize();
        if (envelope_status != StatusCode::SUCCESS && envelope_status != StatusCode::OK) {
            std::cerr << "Failed to initialize flight envelope calculator" << std::endl;
        }
    }

    // Initialize sensor fusion contract with default DO-178C DAL A requirements
    sensor_fusion_contract_ = SPSSensorFusionContract();

    // Initialize stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    stick_shaker_.last_activation_status = StatusCode::NOT_ACTIVE;
    stick_shaker_.activation_failed = false;
    stick_shaker_.hardware_faulted = false;
    stick_shaker_.hardware_fault_code = 0;
    stick_shaker_controller_ = std::move(stick_shaker);
    if (!stick_shaker_controller_) {
        auto standalone_shaker = createStickShaker();
        stick_shaker_controller_ =
            std::shared_ptr<StickShaker>(std::move(standalone_shaker));
    }
    
    // Initialize stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force_command_normalized = 0.0;
    stick_pusher_.commanded_force_newtons = {};
    stick_pusher_.start_time = std::chrono::steady_clock::now();
    stick_pusher_.last_activation_status = StatusCode::NOT_ACTIVE;
    stick_pusher_.activation_failed = false;
    stick_pusher_.hardware_faulted = false;
    stick_pusher_.hardware_fault_code = 0;
    
    // Initialize protection status
    protection_status_.system = ProtectionSystem::STALL_PROTECTION;
    protection_status_.priority = ProtectionPriority::NONE;
    protection_status_.active = false;
    protection_status_.activation_time = std::chrono::steady_clock::now();
    protection_status_.reason = "Initialized";

    // FR-SP-06: Initialize autopilot coordination state
    autopilot_coordination_state_ = AutopilotCoordinationState();

    // Initialize predictive stall detector
    stall_detector_ = createPredictiveStallDetector();

    // Initialize force calibration system
    force_calibration_ = createForceCalibration(config);

    // Initialize AoA reduction tracker for certification compliance
    aoa_reduction_tracker_ = std::make_unique<AoAReductionTracker>();

    // Initialize stall protection metrics for certification reporting
    metrics_ = createStallProtectionMetrics();

    // Initialize warning duration tracker
    warning_duration_tracker_.start_time = std::chrono::steady_clock::now();
    warning_duration_tracker_.last_state_timestamp = std::chrono::steady_clock::now();
    warning_duration_tracker_.last_wall_time = std::chrono::steady_clock::now();
    warning_duration_tracker_.accumulated_duration_sec = 0.0;
    warning_duration_tracker_.active = false;
    warning_duration_tracker_.duration_violation_recorded = false;
    warning_duration_tracker_.warning_level = StallProtectionState::NORMAL;
    warning_start_time_ = std::chrono::steady_clock::now();
    warning_duration_tracked_ = false;
    
    // Initialize nuisance prevention state
    nuisance_prevention_.filtered_aoa_rate = 0.0;
    nuisance_prevention_.filtered_pitch_rate = 0.0;
    nuisance_prevention_.turbulence_level = 0.0;
    nuisance_prevention_.activation_confidence = 1.0;
    nuisance_prevention_.last_activation_time = std::chrono::steady_clock::now();
    nuisance_prevention_.last_turbulence_time =
        std::chrono::steady_clock::now() - std::chrono::seconds(1);
    nuisance_prevention_.rapid_activation_count = 0;
    nuisance_prevention_.warning_candidate_active = false;
    nuisance_prevention_.in_turbulence = false;

    // FR-SP-03: Initialize pitch rate trend monitor
    // The struct has a default constructor that sets thresholds
    // Reserve space for history vectors
    pitch_rate_trend_monitor_.pitch_rate_history.reserve(
        PitchRateTrendMonitor::PITCH_RATE_HISTORY_SIZE);
    pitch_rate_trend_monitor_.pitch_rate_times.reserve(
        PitchRateTrendMonitor::PITCH_RATE_HISTORY_SIZE);

    // DR-SP-01: Initialize deep stall threshold specification with default configuration
    // The specification is always used for threshold management, eliminating legacy hardcoded paths
    deep_stall_specification_->setEnabled(true);
    deep_stall_specification_->configureForVariant(TTailVariant::CONVENTIONAL_T_TAIL);
    deep_stall_specification_->setAdaptiveMode(DeepStallAdaptiveMode::FIXED);
    deep_stall_specification_->setCertificationLevel(CertificationLevel::DAL_A);

    // DR-SP-04: Initialize airspeed backup stall warning state
    airspeed_backup_state_.active = false;
    airspeed_backup_state_.warning_triggered = false;
    airspeed_backup_state_.airspeed_rate_kts_per_sec = 0.0;
    airspeed_backup_state_.filtered_airspeed_rate = 0.0;
    airspeed_backup_state_.accumulated_deceleration = 0.0;
    airspeed_backup_state_.time_in_backup_mode_sec = 0.0;
    airspeed_backup_state_.backup_mode_start_time = std::chrono::steady_clock::now();
    airspeed_backup_state_.last_airspeed_sample_time = std::chrono::steady_clock::now();
    airspeed_backup_state_.last_airspeed_kts = 0.0;
    airspeed_backup_state_.last_airspeed_valid = false;
    airspeed_backup_state_.airspeed_history.reserve(AirspeedBackupWarningState::AIRSPEED_HISTORY_SIZE);

    // Set initial configuration to clean
    current_config_data_ = getConfigurationStallData(0.0, false);

    // SR-SP-05: Initialize AoA sensor voting for redundant sensing
    aoa_sensor_voter_ = std::make_unique<SensorVotingAlgorithms>();
    SensorVotingAlgorithms::VotingConfiguration voting_config;
    voting_config.threshold_percent = 2.0;  // 2% threshold for AoA disagreement
    voting_config.min_valid_sensors = 2;     // Require at least 2 valid sensors
    voting_config.enable_adaptive_thresholds = true;
    voting_config.enable_fault_accommodation = true;
    voting_config.min_confidence_required = 0.7;
    aoa_sensor_voter_->initialize(voting_config);

    // Initialize AoA voting configuration
    aoa_voting_config_.disagreement_threshold_deg = 2.0;
    aoa_voting_config_.min_sensors_required = 2;
    aoa_voting_config_.use_conservative_near_stall = true;
    aoa_voting_config_.near_stall_margin_deg = 3.0;

    // Initialize AoA voting result
    aoa_voting_result_ = AoASensorVotingResult();

    bayesian_model_initialized_ = false;
}

StandardSPS::~StandardSPS() {
    if (stick_shaker_controller_) {
        stick_shaker_controller_->setRequest(StickShaker::RequestSource::SPS, false);
    }
}

StatusCode StandardSPS::initialize() {
    AP_REQUIREMENT_TRACE("STALL-1.1", "Initialize monitoring of AoA, airspeed trends, and pitch rates for stall detection");
    AP_REQUIREMENT_TRACE("STALL-3.1", "Initialize DAL A stall protection logic with DO-178C MC/DC coverage");

    const auto& stall_parameters = aircraft_config_.stall_params;
    std::string stall_configuration_error;
    if (!validateStallProtectionParameters(stall_parameters,
                                          &stall_configuration_error)) {
        AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                        "Stall protection configuration is invalid: " +
                            stall_configuration_error);
        return StatusCode::INVALID_CONFIGURATION;
    }
    if (!std::isfinite(stall_parameters.nominal_max_aoa_rate_deg_per_sec) ||
        stall_parameters.nominal_max_aoa_rate_deg_per_sec <= 0.0 ||
        !std::isfinite(stall_parameters.nominal_max_deceleration_kts_per_sec) ||
        stall_parameters.nominal_max_deceleration_kts_per_sec <= 0.0 ||
        !std::isfinite(stall_parameters.warning_annunciation_latency_sec) ||
        stall_parameters.warning_annunciation_latency_sec < 0.0 ||
        !std::isfinite(stall_parameters.max_stick_pusher_force) ||
        stall_parameters.max_stick_pusher_force <= 0.0 ||
        stall_parameters.max_stick_pusher_force > 1.0 ||
        !std::isfinite(stall_parameters.max_stick_pusher_force_newtons) ||
        stall_parameters.max_stick_pusher_force_newtons <= 0.0 ||
        !std::isfinite(stall_parameters.max_stick_pusher_pitch_rate_deg_per_sec) ||
        stall_parameters.max_stick_pusher_pitch_rate_deg_per_sec <= 0.0) {
        AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                        "Stall protection force or timing configuration is invalid");
        return StatusCode::INVALID_CONFIGURATION;
    }

    std::shared_ptr<ISPSSensorFusionInterface> configured_sensor_fusion;
    bool sensor_fusion_active = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        configured_sensor_fusion = sensor_fusion_interface_;
        sensor_fusion_active = sensor_fusion_interface_active_;
    }

    if (configured_sensor_fusion == nullptr) {
        const StatusCode sensor_fusion_status = createDefaultSensorFusionProvider();
        if (sensor_fusion_status != StatusCode::OK) {
            AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                            "Failed to configure SPS sensor fusion provider");
            return sensor_fusion_status;
        }
    } else if (!sensor_fusion_active || !configured_sensor_fusion->isReady()) {
        AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                        "Configured SPS sensor fusion provider is not ready");
        return StatusCode::ERROR_SENSOR_FAILURE;
    }

    BayesianModelHyperparams bayesian_hyperparams;
    bayesian_hyperparams.num_particles = kProductionBayesianParticleCount;
    bayesian_hyperparams.monte_carlo_samples = kProductionBayesianMonteCarloSampleCount;

    const StatusCode bayesian_status = initializeBayesianModel(bayesian_hyperparams);
    if (bayesian_status != StatusCode::SUCCESS &&
        bayesian_status != StatusCode::ALREADY_INITIALIZED) {
        AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                        "Bayesian stall confidence model initialization failed");
        return bayesian_status;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);

    sensor_fusion_failure_logged_ = false;
    
    // Reset to initial state
    state_ = StallProtectionState::NORMAL;
    aoa_margin_ = 0.0;
    filtered_aoa_margin_ = 0.0;
    filtered_margin_initialized_ = false;
    previous_state_valid_ = false;
    observed_aoa_rate_deg_per_sec_ = 0.0;
    aoa_degraded_mode_logged_ = false;
    aoa_degraded_sensor_count_ = -1;
    warning_margin_violation_logged_ = false;
    warning_timing_violations_ = 0;
    pusher_timing_violations_ = 0;
    last_warning_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    last_pusher_response_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    last_update_time_ms_ = std::numeric_limits<double>::quiet_NaN();
    total_update_count_ = 0;
    pending_warnings_.clear();
    warning_delivery_failed_ = false;
    warning_activation_count_ = 0;
    pusher_activation_count_ = 0;
    if (!stick_shaker_controller_) {
        auto standalone_shaker = createStickShaker();
        stick_shaker_controller_ =
            std::shared_ptr<StickShaker>(std::move(standalone_shaker));
    }
    stick_shaker_initialized_ = false;
    force_gradient_configuration_valid_ = false;
    pitch_rate_contribution_ = 0.0;
    integrated_pitch_effect_ = 0.0;
    pusher_evidence_ = {};
    warning_duration_tracker_.start_time = std::chrono::steady_clock::now();
    warning_duration_tracker_.last_state_timestamp = std::chrono::steady_clock::now();
    warning_duration_tracker_.last_wall_time = std::chrono::steady_clock::now();
    warning_duration_tracker_.accumulated_duration_sec = 0.0;
    warning_duration_tracker_.active = false;
    warning_duration_tracker_.duration_violation_recorded = false;
    warning_duration_tracker_.warning_level = StallProtectionState::NORMAL;
    warning_start_time_ = std::chrono::steady_clock::now();
    warning_duration_tracked_ = false;
    
    // Reset predictive stall detection state
    predicted_stall_ = false;
    predicted_aoa_margin_ = 0.0;
    predicted_time_to_stall_sec_ = std::numeric_limits<double>::max();
    prediction_confidence_ = 0.0;
    
    // Reset stick shaker
    stick_shaker_.active = false;
    stick_shaker_.intensity = 0.0;
    stick_shaker_.start_time = std::chrono::steady_clock::now();
    stick_shaker_.last_activation_status = StatusCode::NOT_ACTIVE;
    stick_shaker_.activation_failed = false;
    stick_shaker_.hardware_faulted = false;
    stick_shaker_.hardware_fault_code = 0;
    
    // Reset stick pusher
    stick_pusher_.active = false;
    stick_pusher_.force_command_normalized = 0.0;
    stick_pusher_.commanded_force_newtons = {};
    stick_pusher_.start_time = std::chrono::steady_clock::now();
    stick_pusher_.last_activation_status = StatusCode::NOT_ACTIVE;
    stick_pusher_.activation_failed = false;
    stick_pusher_.hardware_faulted = false;
    stick_pusher_.hardware_fault_code = 0;
    
    // Reset protection status
    protection_status_.priority = ProtectionPriority::NONE;
    protection_status_.active = false;
    protection_status_.activation_time = std::chrono::steady_clock::now();
    protection_status_.reason = "Initialized";
    
    // Clear other protection systems
    other_protection_systems_.clear();

    // DR-SP-04: Reset airspeed backup stall warning state
    airspeed_backup_state_.active = false;
    airspeed_backup_state_.warning_triggered = false;
    airspeed_backup_state_.airspeed_rate_kts_per_sec = 0.0;
    airspeed_backup_state_.filtered_airspeed_rate = 0.0;
    airspeed_backup_state_.accumulated_deceleration = 0.0;
    airspeed_backup_state_.time_in_backup_mode_sec = 0.0;
    airspeed_backup_state_.backup_mode_start_time = std::chrono::steady_clock::now();
    airspeed_backup_state_.last_airspeed_sample_time = std::chrono::steady_clock::now();
    airspeed_backup_state_.last_airspeed_kts = 0.0;
    airspeed_backup_state_.last_airspeed_valid = false;
    airspeed_backup_state_.airspeed_history.clear();
    airspeed_backup_state_.airspeed_time_history.clear();

    // FR-SP-03: Reset pitch rate trend monitor state
    pitch_rate_trend_monitor_.pitch_rate_history.clear();
    pitch_rate_trend_monitor_.pitch_rate_times.clear();
    pitch_rate_trend_monitor_.pitch_rate_trend = 0.0;
    pitch_rate_trend_monitor_.sustained_pitch_rate = 0.0;
    pitch_rate_trend_monitor_.peak_pitch_rate = 0.0;
    pitch_rate_trend_monitor_.pitch_rate_integral = 0.0;
    pitch_rate_trend_monitor_.trend_warning_active = false;
    pitch_rate_trend_monitor_.sustained_rate_warning = false;
    pitch_rate_trend_monitor_.acceleration_warning = false;
    pitch_rate_trend_monitor_.warning_start_time = std::chrono::steady_clock::now();
    pitch_rate_trend_monitor_.warning_duration_sec = 0.0;

    nuisance_prevention_.filtered_aoa_rate = 0.0;
    nuisance_prevention_.filtered_pitch_rate = 0.0;
    nuisance_prevention_.turbulence_level = 0.0;
    nuisance_prevention_.activation_confidence = 1.0;
    nuisance_prevention_.last_activation_time = std::chrono::steady_clock::now();
    nuisance_prevention_.last_turbulence_time =
        std::chrono::steady_clock::now() - std::chrono::seconds(1);
    nuisance_prevention_.rapid_activation_count = 0;
    nuisance_prevention_.warning_candidate_active = false;
    nuisance_prevention_.in_turbulence = false;

    // Initialize warnings if warning system is available
    if (warning_system_) {
        StatusCode status = initializeWarnings();
        if (status != StatusCode::OK) {
            std::cout << "Failed to initialize stall protection warnings" << std::endl;
            return status;
        }
    }
    
    // Reinitialize stall detector if needed
    if (!stall_detector_) {
        stall_detector_ = createPredictiveStallDetector();
    }
    
    // Set prediction window for stall detector
    stall_detector_->setPredictionWindow(prediction_window_sec_);
    
    // Initialize flight envelope calculator
    if (envelope_calculator_) {
        StatusCode env_status = envelope_calculator_->initialize();
        if (env_status != StatusCode::SUCCESS && env_status != StatusCode::OK) {
            std::cout << "Failed to initialize flight envelope calculator" << std::endl;
            return env_status;
        }
    }
    
    // Initialize hardware interfaces
    StatusCode hw_status = initializeHardwareInterfaces();
    if (hw_status != StatusCode::OK) {
        if (hardware_required_at_startup_) {
            AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                            "Required stick shaker and stick pusher hardware did not pass initialization");
            return hw_status;
        }
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                       "Actuator interface initialization failed. Continuing with software simulation for unavailable actuators.");
    }

    // Initialize force calibration system
    if (force_calibration_) {
        StatusCode cal_status = force_calibration_->initialize();
        if (cal_status != StatusCode::OK) {
            std::cout << "Warning: Force calibration initialization failed, using default values" << std::endl;
            // Continue with default force values
        }
    }

    return StatusCode::OK;
}

StatusCode StandardSPS::update(const AircraftState& input_state) {
    last_update_failure_isolated_.store(false, std::memory_order_release);
    // Start comprehensive timing validation per DO-178C Section 5.2
    VALIDATE_FCC_TIMING("StandardSPS", "update");
    auto timingValidator = TimingValidation::getInstance().createValidator("StandardSPS", "update");

    StatusCode annunciation_update_status = StatusCode::OK;
    if (failure_annunciation_controller_) {
        try {
            annunciation_update_status = failure_annunciation_controller_->update(0.02);
        } catch (...) {
            annunciation_update_status = StatusCode::ERROR_GENERAL;
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "SPS failure annunciation update failed unexpectedly");
        }
    }

    const bool published_state_is_authoritative =
        input_state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE;
    AircraftState validated_state = input_state;
    auto& validated_aoa_status = validated_state.sensor_status;
    const auto aoa_sample_time = std::chrono::steady_clock::now();
    bool channel_supplied = false;
    bool channel_declared = false;
    for (const auto& channel : validated_aoa_status.physicalAoAChannels()) {
        channel_supplied = channel_supplied || channel.reading_available;
        channel_declared = channel_declared || channel.valid;
        if (!channel.reading_available ||
            !isFreshSPSSensorTimestamp(channel.timestamp, aoa_sample_time,
                                       sensor_fusion_contract_.max_data_age_ms)) {
            channel.valid = false;
            channel.reading_available = false;
        }
    }
    // An aggregate input can support warnings. Do not replace expired probe samples.
    if (!channel_supplied && channel_declared && !validated_aoa_status.aoa_computed_valid &&
        validated_aoa_status.any_aoa_valid && !validated_aoa_status.all_aoa_invalid &&
        std::isfinite(validated_state.angle_of_attack) &&
        validated_state.angle_of_attack >= -20.0 && validated_state.angle_of_attack <= 40.0) {
        validated_aoa_status.aoa_computed_valid = true;
        validated_aoa_status.aoa_computed_deg = validated_state.angle_of_attack;
    }
    validated_aoa_status.updateAggregateStatus();
    if (published_state_is_authoritative) {
        // Local freshness checks may discard a probe, never restore an excluded input.
        const auto& accepted = input_state.sensor_status;
        validated_aoa_status.any_aoa_valid = validated_aoa_status.any_aoa_valid &&
            accepted.any_aoa_valid && !accepted.all_aoa_invalid;
        validated_aoa_status.all_aoa_invalid = !validated_aoa_status.any_aoa_valid;
        const bool backup_airspeed_valid = validated_aoa_status.all_aoa_invalid &&
            input_state.timestamp != TimePoint{} &&
            isFreshSPSSensorTimestamp(input_state.timestamp, aoa_sample_time,
                                      sensor_fusion_contract_.max_data_age_ms) &&
            std::isfinite(input_state.airspeed) && input_state.airspeed >= 40.0 &&
            input_state.airspeed <= 500.0;
        validated_aoa_status.any_airspeed_valid = accepted.any_airspeed_valid &&
            (validated_aoa_status.any_airspeed_valid || backup_airspeed_valid);
    }

    SPSFusedSensorData fused_sensor_data{};
    bool fused_aoa_valid = false;
    bool sensor_fusion_update_failed = false;
    std::shared_ptr<ISPSSensorFusionInterface> sensor_fusion_provider;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (sensor_fusion_interface_active_) {
            sensor_fusion_provider = sensor_fusion_interface_;
        }
    }

    if (sensor_fusion_provider && sensor_fusion_provider->isReady()) {
        const AircraftState& normalized_state = validated_state;
        SensorData fusion_input;
        fusion_input.state = normalized_state;
        fusion_input.airspeed_knots = normalized_state.airspeed;
        fusion_input.airspeed_valid = std::isfinite(normalized_state.airspeed) &&
                                      normalized_state.airspeed > 0.0;
        fusion_input.altitude_ft = normalized_state.altitude;
        fusion_input.altitude_valid = std::isfinite(normalized_state.altitude);
        fusion_input.attitude = normalized_state.attitude;
        fusion_input.attitude_valid = std::isfinite(normalized_state.attitude.pitch) &&
                                      std::isfinite(normalized_state.attitude.roll) &&
                                      std::isfinite(normalized_state.attitude.yaw);
        fusion_input.aoa_deg = normalized_state.angle_of_attack;
        fusion_input.aoa_valid = normalized_state.sensor_status.any_aoa_valid &&
                                 std::isfinite(normalized_state.angle_of_attack) &&
                                 normalized_state.angle_of_attack >= -20.0 &&
                                 normalized_state.angle_of_attack <= 40.0;
        fusion_input.timestamp = normalized_state.timestamp;

        SensorStatus sensor_status = normalized_state.sensor_status;
        if (std::isnan(sensor_status.airspeed_primary_kts)) {
            sensor_status.airspeed_primary_kts = normalized_state.airspeed;
        }
        if (std::isnan(sensor_status.airspeed_secondary_kts)) {
            sensor_status.airspeed_secondary_kts = normalized_state.airspeed;
        }
        if (std::isnan(sensor_status.airspeed_standby_kts)) {
            sensor_status.airspeed_standby_kts = normalized_state.airspeed;
        }
        const bool has_valid_airspeed = fusion_input.airspeed_valid ||
            (std::isfinite(sensor_status.airspeed_primary_kts) &&
             sensor_status.airspeed_primary_kts > 0.0) ||
            (std::isfinite(sensor_status.airspeed_secondary_kts) &&
             sensor_status.airspeed_secondary_kts > 0.0) ||
            (std::isfinite(sensor_status.airspeed_standby_kts) &&
             sensor_status.airspeed_standby_kts > 0.0);
        sensor_status.airspeed_primary_valid =
            sensor_status.airspeed_primary_valid && has_valid_airspeed;
        sensor_status.airspeed_secondary_valid =
            sensor_status.airspeed_secondary_valid && has_valid_airspeed;
        sensor_status.airspeed_standby_valid =
            sensor_status.hasValidStandbyAirspeed() && has_valid_airspeed;
        sensor_status.updateAggregateStatus();

        const StatusCode fusion_status =
            sensor_fusion_provider->updateWithStatus(fusion_input, sensor_status);
        if (fusion_status != StatusCode::OK) {
            sensor_fusion_update_failed = true;
        } else if (!published_state_is_authoritative) {
            fused_sensor_data = sensor_fusion_provider->getFusedData();
            fused_aoa_valid = fused_sensor_data.aoa_source != SPSSensorSource::UNKNOWN &&
                              std::isfinite(fused_sensor_data.aoa_deg) &&
                              fused_sensor_data.aoa_deg >= -20.0 &&
                              fused_sensor_data.aoa_deg <= 40.0;
            if (fused_aoa_valid) {
                validated_state.angle_of_attack = fused_sensor_data.aoa_deg;
            }
            if (fused_sensor_data.airspeed_source != SPSSensorSource::UNKNOWN &&
                std::isfinite(fused_sensor_data.airspeed_kts) &&
                fused_sensor_data.airspeed_kts > 0.0) {
                validated_state.airspeed = fused_sensor_data.airspeed_kts;
            }
            if (fused_sensor_data.pitch_rate_source != SPSSensorSource::UNKNOWN &&
                std::isfinite(fused_sensor_data.pitch_rate_deg_s)) {
                validated_state.pitch_rate = fused_sensor_data.pitch_rate_deg_s;
            }
        }
    } else if (sensor_fusion_provider) {
        sensor_fusion_update_failed = true;
    }

    const AircraftState& state = validated_state;
    
    std::unique_lock<std::mutex> lock(mutex_);
    if (shaker_hardware_fault_latched_.load() &&
        shaker_hardware_health_.load() == static_cast<int>(ActuatorHealth::HEALTHY)) {
        stick_shaker_.active = false;
        stick_shaker_.intensity = 0.0;
        shaker_hardware_fault_latched_.store(false);
        shaker_hardware_fault_code_.store(0U);
    }
    if (pusher_hardware_fault_latched_.load() &&
        pusher_hardware_health_.load() == static_cast<int>(ActuatorHealth::HEALTHY) &&
        !pusher_deactivation_pending_.load()) {
        stick_pusher_.active = false;
        stick_pusher_.force_command_normalized = 0.0;
        stick_pusher_.commanded_force_newtons = {};
        pusher_hardware_fault_latched_.store(false);
        pusher_hardware_fault_code_.store(0U);
    }

    if (sensor_fusion_update_failed && !sensor_fusion_failure_logged_) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "SPS sensor fusion update failed; using validated state fallback");
        sensor_fusion_failure_logged_ = true;
    } else if (!sensor_fusion_update_failed) {
        sensor_fusion_failure_logged_ = false;
    }
    
    auto update_start_time = std::chrono::steady_clock::now();
    ++total_update_count_;
    timingValidator.recordPhase("stall_protection_start");
    
    if (!enabled_) {
        const StatusCode release_status = releaseDisabledDevices(lock);
        last_update_failure_isolated_.store(
            release_status != StatusCode::OK, std::memory_order_release);
        last_update_time_ms_ = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - update_start_time).count();
        return release_status;
    }
    
    // Store the current state
    current_state_ = state;

    // Update configuration-specific stall characteristics
    updateConfigurationData(state);

    // Update nuisance prevention filters first
    updateNuisancePrevention(state);

    // Update approach phase status
    updateApproachPhaseStatus(state);

    // FR-SP-03: Update independent pitch rate trend monitoring
    // This provides standalone stall warning capability based on pitch rate trends
    updatePitchRateTrendMonitor(state);

    // SR-SP-05: Perform AoA sensor voting and cross-check for redundant sensing
    // This must be called before any AoA based stall detection to ensure we use
    // the voted/validated AoA value from triplex sensor inputs
    const bool has_valid_physical_aoa_sensor =
        state.sensor_status.aoa_primary_valid ||
        state.sensor_status.aoa_secondary_valid ||
        state.sensor_status.aoa_tertiary_valid;
    const bool disagreement_was_active = aoa_voting_result_.max_disagreement_deg >
        aoa_voting_config_.disagreement_threshold_deg * 2.0;
    if (has_valid_physical_aoa_sensor) {
        aoa_voting_result_ = performAoASensorVoting(state);

        // Handle sensor disagreement if detected
        if (!aoa_voting_result_.sensors_in_agreement) {
            handleAoASensorDisagreement(aoa_voting_result_, state);
        }

        const bool degraded_mode = aoa_voting_result_.degraded_mode;
        const bool sensor_count_changed =
            aoa_voting_result_.valid_sensor_count != aoa_degraded_sensor_count_;
        if (degraded_mode &&
            (!aoa_degraded_mode_logged_ || sensor_count_changed)) {
            std::cout << "SR-SP-05: Operating in degraded AoA sensor mode with "
                      << aoa_voting_result_.valid_sensor_count << " sensors" << std::endl;
        } else if (!degraded_mode && aoa_degraded_mode_logged_) {
            std::cout << "SR-SP-05: AoA sensor voting returned to nominal mode" << std::endl;
        }
        aoa_degraded_mode_logged_ = degraded_mode;
        aoa_degraded_sensor_count_ = aoa_voting_result_.valid_sensor_count;
    } else {
        aoa_voting_result_ = AoASensorVotingResult();
        aoa_voting_result_.degraded_mode = true;
        aoa_voting_result_.sensors_in_agreement = true;
        aoa_voting_result_.fault_description = "No valid physical AoA sensors";
        aoa_degraded_mode_logged_ = true;
        aoa_degraded_sensor_count_ = 0;
    }

    if (disagreement_was_active && warning_system_ && warnings_initialized_ &&
        aoa_voting_result_.max_disagreement_deg <= aoa_voting_config_.disagreement_threshold_deg * 2.0) {
        pending_warnings_["AOA_SENSOR_DISAGREE"] = std::nullopt;
    }

    const bool legacy_voted_aoa_usable =
        !published_state_is_authoritative &&
        aoa_voting_result_.voting_valid &&
        aoa_voting_result_.confidence >= 0.7 &&
        std::isfinite(aoa_voting_result_.voted_aoa_deg) &&
        aoa_voting_result_.voted_aoa_deg >= -20.0 &&
        aoa_voting_result_.voted_aoa_deg <= 40.0;
    const bool aggregate_aoa_usable =
        (published_state_is_authoritative || aoa_voting_result_.sensors_in_agreement) &&
        state.sensor_status.any_aoa_valid &&
        std::isfinite(state.angle_of_attack) &&
        state.angle_of_attack >= -20.0 &&
        state.angle_of_attack <= 40.0;

    const bool aoa_value_unavailable =
        areAllAoASensorsInvalid(state) ||
        (!fused_aoa_valid &&
         !legacy_voted_aoa_usable &&
         !aggregate_aoa_usable);

    updateAirspeedBackupWarning(state, aoa_value_unavailable);

    // Check for deep stall condition if T-tail aircraft
    if (is_t_tail_aircraft_) {
        deep_stall_detected_ = detectDeepStall(state);
        if (deep_stall_detected_) {
            std::cout << "CRITICAL: Deep stall detected - Pitch: " << state.attitude.pitch
                      << " deg, AoA: " << state.angle_of_attack << " deg" << std::endl;
        }
    }

    // Calculate AoA margin to stall with timing validation
    auto detection_start = std::chrono::steady_clock::now();

    // Update stall protection state based on AoA margin
    StallProtectionState previous_state = state_;

    // DR-SP-04: Check if all AOA sensors are invalid - use airspeed backup
    const bool backup_airspeed_usable = hasUsableBackupAirspeed(state);
    const double critical_aoa = aoa_value_unavailable
        ? std::numeric_limits<double>::quiet_NaN() : calculateStallAoA(state);
    if (aoa_value_unavailable) {
        AP_REQUIREMENT_TRACE("DR-SP-04", "Using airspeed backup when no trustworthy AoA source is available");
    }

    if (aoa_value_unavailable && !backup_airspeed_usable) {
        state_ = previous_state;
    } else if (aoa_value_unavailable) {
        // Use airspeed backup warning logic instead of AOA-based detection
        bool airspeed_warning = evaluateAirspeedBackupWarning(state);

        // Set filtered AoA margin to estimated value based on airspeed
        double estimated_stall_speed = estimateStallSpeedFromConfiguration(state);
        double airspeed_margin = state.airspeed - estimated_stall_speed;

        // Convert airspeed margin to approximate AoA margin for interface compatibility
        // Rough approximation: 1 knot margin ~ 0.2-0.3 deg AoA margin
        filtered_aoa_margin_ = airspeed_margin * 0.25;
        aoa_margin_ = filtered_aoa_margin_;

        const double observed_deceleration = std::max(
            0.0,
            -airspeed_backup_state_.filtered_airspeed_rate);
        const double effective_deceleration = std::max(
            aircraft_config_.stall_params.nominal_max_deceleration_kts_per_sec,
            observed_deceleration);
        const double warning_lead_time = MIN_WARNING_DURATION_SEC +
            aircraft_config_.stall_params.warning_annunciation_latency_sec +
            WARNING_SAMPLE_PERIOD_SEC;
        const double warning_lead_speed_margin = std::max(
            AIRSPEED_STALL_MARGIN_KTS * 1.5,
            effective_deceleration * warning_lead_time);

        // Determine state based on airspeed backup warning
        if (airspeed_margin < -AIRSPEED_STALL_MARGIN_KTS) {
            state_ = StallProtectionState::STALLED;
        } else if (airspeed_margin < -AIRSPEED_STALL_MARGIN_KTS / 3.0) {
            state_ = StallProtectionState::STALL_PROTECTION;
        } else if (airspeed_warning) {
            state_ = StallProtectionState::STALL_WARNING;
        } else if (airspeed_margin < warning_lead_speed_margin ||
                   (previous_state != StallProtectionState::NORMAL &&
                    airspeed_margin < warning_lead_speed_margin +
                                         APPROACH_WARNING_HYSTERESIS_KTS)) {
            state_ = StallProtectionState::APPROACHING_STALL;
        } else {
            state_ = StallProtectionState::NORMAL;
        }

    } else {
        // A published estimate already accounts for probe voting and exclusions.
        const double warning_input_aoa = legacy_voted_aoa_usable
            ? aoa_voting_result_.voted_aoa_deg : state.angle_of_attack;
        aoa_margin_ = critical_aoa - warning_input_aoa;
        if (legacy_voted_aoa_usable && std::abs(warning_input_aoa - state.angle_of_attack) > 0.5) {
            std::cout << "Using voted AoA " << warning_input_aoa
                      << " degrees with state AoA " << state.angle_of_attack << std::endl;
        }

        // Integrate pitch rate effect into AoA margin calculation
        double pitch_adjusted_margin = integratePitchRateEffect(state, aoa_margin_);

        // Apply low-pass filter to AoA margin to prevent flapping
        constexpr double alpha = 0.8; // Filter coefficient (higher = more filtering)
        if (!filtered_margin_initialized_) {
            filtered_aoa_margin_ = pitch_adjusted_margin;
            filtered_margin_initialized_ = true;
        } else {
            filtered_aoa_margin_ = alpha * filtered_aoa_margin_ +
                                   (1.0 - alpha) * pitch_adjusted_margin;
        }

        double pitch_prediction_adjustment = 0.0;
        if (pitch_rate_contribution_ > 0.0) {
            const double prediction_scale = std::min(1.0, pitch_rate_contribution_ / 5.0);
            pitch_prediction_adjustment = std::max(0.0, integrated_pitch_effect_) * prediction_scale;
        } else if (pitch_rate_contribution_ < -1.0) {
            const double recovery_scale = std::min(0.5, -pitch_rate_contribution_ / 10.0);
            pitch_prediction_adjustment = -std::abs(integrated_pitch_effect_) * recovery_scale;
        }
        predicted_aoa_margin_ = filtered_aoa_margin_ - pitch_prediction_adjustment;

        const double warning_lead_margin = calculateWarningLeadMargin();

        // Check for nuisance conditions before state determination
        bool nuisance_detected = detectNuisanceConditions(state);
        double confidence_factor = nuisance_prevention_.activation_confidence;

        // Pitch rate can advance a warning. Only validated AoA can engage the pusher.
        if (aoa_margin_ < 0.0) {
            state_ = StallProtectionState::STALLED;
        } else if (aoa_margin_ < protection_margin_ &&
                   current_config_data_.stall_aoa_deg - warning_input_aoa <= NUISANCE_AOA_MARGIN_DEG &&
                   hasValidMeasuredAircraftConfiguration(state, aircraft_config_.stall_params)) {
            state_ = StallProtectionState::STALL_PROTECTION;
        } else if (warning_input_aoa >= critical_aoa - warning_margin_ ||
                   pitch_adjusted_margin <= warning_margin_) {
            // AoA exceeds warning threshold - apply nuisance prevention
            // @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
            // The warning_margin_ is validated to be within +/- 1 degree of the specified
            // threshold across all configurations per SPSWarningThresholdAccuracyValidator
            if (!nuisance_detected ||
                (confidence_factor > 0.7 && !nuisance_prevention_.in_turbulence)) {
                state_ = StallProtectionState::STALL_WARNING;
            } else {
                // Suppress warning due to nuisance conditions
                state_ = StallProtectionState::APPROACHING_STALL;
                std::cout << "Nuisance prevention: Suppressing stall warning (confidence: "
                          << confidence_factor << ")" << std::endl;
            }
        } else if (pitch_adjusted_margin < warning_lead_margin ||
                   (previous_state != StallProtectionState::NORMAL &&
                    pitch_adjusted_margin < warning_lead_margin +
                                            APPROACH_WARNING_HYSTERESIS_DEG)) {
            state_ = StallProtectionState::APPROACHING_STALL;
        } else {
            // Normal operation
            state_ = StallProtectionState::NORMAL;
        }

        const double estimated_stall_speed = estimateStallSpeedFromConfiguration(state);
        const double speed_margin = state.airspeed - estimated_stall_speed;
        const double activation_margin = MIN_WARNING_MARGIN_KNOTS + 4.0;
        if (std::isfinite(speed_margin) &&
            speed_margin <= activation_margin &&
            static_cast<int>(state_) < static_cast<int>(StallProtectionState::STALL_WARNING)) {
            state_ = StallProtectionState::STALL_WARNING;
        }

        // FR-SP-03: Independent pitch rate trend monitoring can escalate state
        // This allows pitch rate trends to trigger warnings independently of AoA
        if (pitch_rate_trend_monitor_.trend_warning_active) {
            StallProtectionState pitch_rate_severity = getPitchRateTrendSeverity();

            // Pitch rate trend can escalate state but not downgrade it
            // This ensures that if AoA already indicates a warning, we don't clear it
            // based on pitch rate alone, but we can elevate NORMAL to APPROACHING_STALL
            // or APPROACHING_STALL to STALL_WARNING based on pitch rate trends
            if (static_cast<int>(pitch_rate_severity) > static_cast<int>(state_)) {
                StallProtectionState previous_state_for_log = state_;
                state_ = pitch_rate_severity;

                std::cout << "FR-SP-03: State escalated by pitch rate trend from "
                          << static_cast<int>(previous_state_for_log) << " to "
                          << static_cast<int>(state_) << std::endl;
                std::cout << "  Sustained pitch rate: "
                          << pitch_rate_trend_monitor_.sustained_pitch_rate << " deg/s" << std::endl;
                std::cout << "  Pitch acceleration: "
                          << pitch_rate_trend_monitor_.pitch_rate_trend << " deg/s^2" << std::endl;
            }
        }
    }

    auto detection_time = std::chrono::steady_clock::now() - detection_start;
    double detectionTimeMs = std::chrono::duration<double, std::milli>(detection_time).count();
    timingValidator.recordPhase("stall_detection_complete");
    timingValidator.recordMetric("detection_time_ms", detectionTimeMs);

    // PR-SP-06: Runtime warning threshold accuracy enforcement
    // Continuously validate that stall warnings activate within +/- 1 degree of specified threshold
    bool threshold_accuracy_valid = validateWarningThresholdAccuracy(state);
    if (!threshold_accuracy_valid) {
        std::cout << "PR-SP-06 VIOLATION: Warning threshold accuracy out of tolerance"
                  << " (error: " << last_threshold_error_deg_ << " deg,"
                  << " tolerance: +/- " << WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG << " deg)" << std::endl;
    }
    timingValidator.recordPhase("threshold_accuracy_check_complete");

    // Update predictive stall detection
    // Keep track of previous prediction state
    bool previous_predicted_stall = predicted_stall_;
    
    // Update stall detector with current state and kalman filter (if available)
    if (stall_detector_) {
        stall_detector_->update(state, kalman_filter_);
        
        // Update predictive stall state from detector
        predicted_stall_ = stall_detector_->isPredictedStallDetected();
        if (predicted_stall_) {
            predicted_time_to_stall_sec_ = stall_detector_->getTimeToStall();
            prediction_confidence_ = stall_detector_->getPredictionConfidence();
            predicted_aoa_margin_ = stall_detector_->getPredictedStallMarginPercent() / 100.0 * stall_detector_->getStallAoA();
        } else {
            predicted_time_to_stall_sec_ = std::numeric_limits<double>::max();
            prediction_confidence_ = 0.0;
        }
    }
    
    // Log state transitions
    if (state_ != previous_state) {
        switch (state_) {
            case StallProtectionState::NORMAL:
                std::cout << "Stall Protection: Normal operation" << std::endl;
                break;
                
            case StallProtectionState::APPROACHING_STALL:
                std::cout << "Stall Protection: Approaching stall conditions" << std::endl;
                break;
                
            case StallProtectionState::STALL_WARNING:
                std::cout << "Stall Protection: STALL WARNING" << std::endl;
                break;
                
            case StallProtectionState::STALL_PROTECTION:
                std::cout << "Stall Protection: STALL PROTECTION ACTIVE" << std::endl;
                break;
                
            case StallProtectionState::STALLED:
                std::cout << "Stall Protection: AIRCRAFT STALLED" << std::endl;
                break;
        }
        
        // Update warnings based on state change
        if (warning_system_ && warnings_initialized_) {
            updateWarnings(previous_state);
        }
        
        // Update protection status and notify registered callbacks
        updateProtectionStatus();

    }

    updatePusherEvidence(critical_aoa, aoa_sample_time);

    // FR-SP-06: Update autopilot coordination based on current state
    updateAutopilotCoordination();

    // Log predictive stall transitions
    if (predicted_stall_ != previous_predicted_stall) {
        if (predicted_stall_) {
            std::cout << "Stall Protection: PREDICTIVE STALL WARNING - Projected stall in " 
                      << predicted_time_to_stall_sec_ << " seconds (confidence: " 
                      << prediction_confidence_ * 100.0 << "%)" << std::endl;
            
            // Add predictive stall warning
            if (warning_system_ && warnings_initialized_) {
                // Create context for the warning with relevant state data
                std::unordered_map<std::string, std::string> context;
                context["predicted_time_to_stall"] = std::to_string(predicted_time_to_stall_sec_);
                context["prediction_confidence"] = std::to_string(prediction_confidence_);
                context["aoa_margin"] = std::to_string(aoa_margin_);
                context["airspeed"] = std::to_string(state.airspeed);
                context["angle_of_attack"] = std::to_string(state.angle_of_attack);
                
                pending_warnings_["STALL_PREDICTED"] = std::move(context);
            }
        } else {
            std::cout << "Stall Protection: PREDICTIVE STALL WARNING CLEARED" << std::endl;
            
            // Clear predictive stall warning
            if (warning_system_ && warnings_initialized_) {
                pending_warnings_["STALL_PREDICTED"] = std::nullopt;
            }
        }
    }
    
    trackWarningDuration(state);
    
    // Update stick shaker and pusher with timing validation per Section 5.2
    const bool shaker_was_active = stick_shaker_.active;
    auto warning_start = std::chrono::steady_clock::now();
    StatusCode actuator_command_status = StatusCode::OK;
    try {
        actuator_command_status = updateStickShaker(state);
    } catch (...) {
        actuator_command_status = StatusCode::ERROR_HARDWARE_FAILURE;
        stick_shaker_.last_activation_status = actuator_command_status;
        stick_shaker_.activation_failed = true;
        reportSPSFailure(
            SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE,
            "Stick shaker update raised an exception.");
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "Stick shaker update failed unexpectedly");
    }
    auto warning_time = std::chrono::steady_clock::now() - warning_start;
    double warningTimeMs = std::chrono::duration<double, std::milli>(warning_time).count();
    last_warning_time_ms_ = warningTimeMs;
    if (!shaker_was_active && stick_shaker_.active) {
        ++warning_activation_count_;
    }
    
    const bool pusher_was_active = stick_pusher_.active;
    auto pusher_start = std::chrono::steady_clock::now();

    StatusCode pusher_command_status = StatusCode::OK;
    try {
        pusher_command_status = updateStickPusher(state);
    } catch (...) {
        pusher_command_status = StatusCode::ERROR_HARDWARE_FAILURE;
        stick_pusher_.last_activation_status = pusher_command_status;
        stick_pusher_.activation_failed = true;
        pusher_deactivation_pending_.store(true, std::memory_order_release);
        reportSPSFailure(
            SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE,
            "Stick pusher update raised an exception.");
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "Stick pusher update failed unexpectedly");
    }
    if (actuator_command_status == StatusCode::OK &&
        pusher_command_status != StatusCode::OK) {
        actuator_command_status = pusher_command_status;
    }
    if (stick_pusher_.active && aoa_reduction_tracker_ &&
        pusher_evidence_.latest_sample != TimePoint{}) {
        aoa_reduction_tracker_->observeAoA(
            pusher_evidence_.measured_aoa_deg,
            pusher_evidence_.latest_sample);
    }
    auto pusher_time = std::chrono::steady_clock::now() - pusher_start;
    double pusherTimeMs = std::chrono::duration<double, std::milli>(pusher_time).count();
    last_pusher_response_time_ms_ = pusherTimeMs;
    if (!pusher_was_active && stick_pusher_.active) {
        ++pusher_activation_count_;
    }
    
    timingValidator.recordPhase("stick_shaker_update_complete");
    timingValidator.recordPhase("stick_pusher_update_complete");
    timingValidator.recordMetric("warning_time_ms", warningTimeMs);
    timingValidator.recordMetric("pusher_time_ms", pusherTimeMs);
    
    // Validate timing requirements per DO-178C Section 5.2
    // Warning: 3-second warning margin before stall (this validates response time)
    // Pusher: 1-second activation time for sustained critical AoA
    VALIDATE_STALL_WARNING(warningTimeMs);
    VALIDATE_STALL_PUSHER(pusherTimeMs);
    
    // Calculate total update time
    auto total_time = std::chrono::steady_clock::now() - update_start_time;
    double totalTimeMs = std::chrono::duration<double, std::milli>(total_time).count();
    last_update_time_ms_ = totalTimeMs;
    timingValidator.recordMetric("total_update_time_ms", totalTimeMs);
    
    // Warning: If stall warning timing > 100ms, system might not provide adequate warning
    if (warningTimeMs > 100.0) {
        std::cerr << "WARNING: Stall warning timing concern: " << warningTimeMs 
                  << "ms may impact pilot response time" << std::endl;
    }
    
    // Critical: If pusher activation > 1000ms, violates Section 5.2 requirement
    if (pusherTimeMs > 1000.0) {
        std::cerr << "CRITICAL: Stick pusher timing violation: " << pusherTimeMs
                  << "ms exceeds 1000ms requirement (Section 5.2)" << std::endl;
    }

    // Update Bayesian/stochastic stall confidence model
    // This provides probabilistic predictions with credible intervals
    updateBayesianModel(state);

    // Capture the values needed by the recorder before releasing the SPS lock.
    auto* recorder = fdr_integration_.get();
    std::optional<SPSTelemetrySnapshot> recorded_snapshot;
    if (recorder && recorder->isEnabled()) {
        fillFDRSnapshotLocked(state, recorded_snapshot.emplace());
    }
    const auto shaker_status = stick_shaker_.activation_failed
        ? stick_shaker_.last_activation_status : StatusCode::OK;
    const auto pusher_status = stick_pusher_.activation_failed
        ? stick_pusher_.last_activation_status : StatusCode::OK;
    const auto warning_status = deliverPendingWarnings(lock);
    lock.unlock();

    // DR-SP-03: Record stall protection telemetry to FDR
    if (recorded_snapshot) {
        recorder->submitTelemetry(*recorded_snapshot, state);
    }

    const int shaker_health = shaker_hardware_health_.load();
    const int pusher_health = pusher_hardware_health_.load();
    const bool shaker_faulted = shaker_hardware_fault_latched_.load() ||
        shaker_health == static_cast<int>(ActuatorHealth::DEGRADED) ||
        shaker_health == static_cast<int>(ActuatorHealth::FAILED);
    const bool pusher_faulted = pusher_hardware_fault_latched_.load() ||
        pusher_health == static_cast<int>(ActuatorHealth::DEGRADED) ||
        pusher_health == static_cast<int>(ActuatorHealth::FAILED);
    StatusCode status = actuator_command_status;
    if (status == StatusCode::OK && (shaker_faulted || pusher_faulted)) {
        status = StatusCode::ERROR_HARDWARE_FAILURE;
    }
    if (status == StatusCode::OK) status = annunciation_update_status;
    if (status == StatusCode::OK) status = warning_status;
    if (status == StatusCode::OK) status = shaker_status;
    if (status == StatusCode::OK) status = pusher_status;
    last_update_failure_isolated_.store(status != StatusCode::OK, std::memory_order_release);
    return status;
}

ControlCommands StandardSPS::protectCommands(const ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("IR-SP-05", "Transmit stall protection commands to the Flight Control Computers");
    AP_REQUIREMENT_TRACE("STALL-2.1", "Apply stall warning at 5 knots above stall speed threshold");
    AP_REQUIREMENT_TRACE("STALL-2.2", "Activate stick pusher within 1 second of sustained critical AoA");
    AP_REQUIREMENT_TRACE("STALL-1.2", "Coordinate with autopilot or override pitch commands to reduce AoA");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Record start time for certification timing
    auto start_time = std::chrono::steady_clock::now();
    
    if (!enabled_) {
        return commands; // No protection needed
    }
    
    // Create a copy of the commands
    ControlCommands protected_commands = commands;
    // Force can change between the sensor update and command arbitration.
    const bool pusher_permitted = refreshPusherPermission();
    if (!pusher_permitted) {
        pusher_evidence_ = {};
        if (autopilot_coordination_state_.override_active) {
            updateAutopilotCoordination();
        }
        if (stick_pusher_.active && !pusher_deactivation_pending_.load()) {
            updateStickPusher(current_state_);
        }
    }

    // First, handle coordination with other protection systems
    protected_commands = coordinateWithOtherProtections(protected_commands, current_state_);

    // FR-SP-06: Apply autopilot override if active
    // This modifies elevator commands based on SPS authority and stall margin
    if (autopilot_coordination_state_.override_active) {
        protected_commands = applyAutopilotOverride(protected_commands);
    }

    // Handle asymmetric thrust conditions if present
    if (thrust_asymmetry_factor_ > 0.0) {
        protected_commands = handleAsymmetricThrust(protected_commands, current_state_);
    }
    
    // Priority handling for deep stall if detected per DR-SP-01
    // Recovery guidance computed through DeepStallThresholdSpecification
    if (deep_stall_detected_ && is_t_tail_aircraft_ && isCriticalPusherCommandEligible()) {
        DeepStallRecoveryGuidance guidance =
            deep_stall_specification_->computeRecoveryGuidance(
                last_deep_stall_result_,
                current_state_.pitch_rate);

        protected_commands.elevator = std::max(guidance.elevator_command,
                                                protected_commands.elevator);

        if (guidance.power_reduction_required) {
            protected_commands.throttle = std::min(guidance.throttle_command,
                                                    protected_commands.throttle);
        }

        std::cout << "DEEP STALL RECOVERY: " << guidance.guidance_rationale << std::endl;

        return protected_commands;
    }
    
    // Keep predictive warnings active while bounding positive pitch bias by
    // the validated stall margin.
    if (predicted_stall_ && state_ == StallProtectionState::NORMAL) {
        // Apply predictive protection proportional to confidence and time-to-stall
        double confidence_factor = prediction_confidence_;
        double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
        double intervention_factor = confidence_factor * time_factor;
        
        // Only intervene if confidence and time factors produce a significant intervention factor
        if (intervention_factor > 0.3) {
            // Apply subtle elevator modification if pilot is pulling up
            if (commands.elevator < 0.0) {
                // Scale back the pull-up command based on prediction
                double scale_factor = 1.0 - (intervention_factor * 0.3); // Max 30% reduction
                protected_commands.elevator *= scale_factor;
            }
            
            // Apply very subtle pitch down bias if prediction is strong
            if (intervention_factor > 0.7 && isCriticalPusherCommandEligible()) {
                double pitch_down_bias = 0.05 * (intervention_factor - 0.7) / 0.3; // 0-5% nose down bias
                protected_commands.elevator += pitch_down_bias;
                protected_commands.elevator = std::min(1.0, protected_commands.elevator);
            }
        }
    }

    if (state_ == StallProtectionState::NORMAL &&
        pitch_rate_contribution_ > 0.0 &&
        predicted_aoa_margin_ < warning_margin_ * 2.0 &&
        commands.elevator < 0.0) {
        const double pitch_limit = std::clamp(
            predicted_aoa_margin_ / (warning_margin_ * 2.0),
            0.2,
            0.95);
        protected_commands.elevator *= pitch_limit;
    }

    const bool rapid_nose_up_near_warning =
        current_state_.pitch_rate > 0.0 &&
        pitch_rate_contribution_ > 0.0 &&
        current_state_.angle_of_attack >= base_stall_aoa_ - (warning_margin_ * 1.5) &&
        commands.elevator < 0.0;
    if (rapid_nose_up_near_warning && protected_commands.elevator < 0.0) {
        const double pitch_rate_limit = std::clamp(
            0.9 - (pitch_rate_contribution_ * 0.02),
            0.5,
            0.8);
        protected_commands.elevator *= pitch_rate_limit;
    }
    
    // Apply protections based on the current state (reactive protection)
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            // For predictive implementation, apply subtle protection based on predicted values
            if (predicted_stall_ && prediction_confidence_ > 0.7) {
                // Apply more aggressive protection if we're approaching stall AND predict a stall
                double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
                
                // Limit elevator commands to prevent increasing AoA
                if (commands.elevator < 0.0) {
                    double scale_factor = (1.0 - (time_factor * 0.5)); // 0-50% reduction
                    protected_commands.elevator *= scale_factor;
                }
            } else {
                // Traditional approach - just monitoring
            }
            break;
            
        case StallProtectionState::STALL_WARNING:
            // Start limiting the ability to increase AoA further
            if (protected_commands.elevator < 0.0) {
                // Pilot is pulling up (increasing AoA)
                // Scale back the pull-up command based on proximity to protection threshold
                double effective_margin = std::min(
                    filtered_aoa_margin_,
                    predicted_aoa_margin_);
                double scale_factor = std::clamp(
                    effective_margin / warning_margin_,
                    0.2,
                    1.0);
                
                // If a stall is predicted, increase protection proportional to confidence
                if (predicted_stall_) {
                    scale_factor *= (1.0 - (prediction_confidence_ * 0.3)); // Up to 30% more restriction
                }
                
                protected_commands.elevator *= std::max(0.2, scale_factor);
            }
            break;
            
        case StallProtectionState::STALL_PROTECTION:
        case StallProtectionState::STALLED:
            // Preserve roll correction limits independently of pitch command
            // eligibility while stall warnings and measured state persist.
            protected_commands.aileron *= 0.5;
            if (!isCriticalPusherCommandEligible()) {
                if (protected_commands.elevator < 0.0) {
                    const double scale_factor = std::clamp(
                        filtered_aoa_margin_ / protection_margin_, 0.0, 1.0);
                    protected_commands.elevator *= scale_factor;
                }
                break;
            }

            // Active stall protection or recovery
            
            // If stick pusher is active, override elevator command with AoA reduction rate enforcement
            if (stick_pusher_.active) {
                const NormalizedElevatorCommand required_elevator = calculateElevatorForAoARate(
                    pusher_evidence_.measured_aoa_deg,
                    TARGET_AOA_REDUCTION_RATE,
                    current_state_);
                NormalizedElevatorCommand selected_elevator =
                    NormalizedElevatorCommand::fromRaw(commands.elevator);
                if (selected_elevator.value < required_elevator.value) {
                    if (state_ == StallProtectionState::STALLED &&
                        std::abs(selected_elevator.value) < 1.0e-6) {
                        selected_elevator = NormalizedElevatorCommand::fromRaw(1.0);
                    } else {
                        selected_elevator = required_elevator;
                    }
                }
                protected_commands.elevator = selected_elevator.value;
                
                enforceAoAReductionRate(current_state_, protected_commands);
            } else {
                // Severely limit pull-up commands
                if (protected_commands.elevator < 0.0) {
                    // Scale back the pull-up command
                    double scale_factor = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
                    protected_commands.elevator *= scale_factor;
                }
                
                // Encourage nose-down input
                if (protected_commands.elevator >= 0.0) {
                    // Enhance nose-down commands
                    double enhance_factor = 1.0 + (1.0 - std::min(1.0, filtered_aoa_margin_ / protection_margin_));
                    protected_commands.elevator *= enhance_factor;
                    protected_commands.elevator = std::min(1.0, protected_commands.elevator);
                }
            }
            
            break;
            
        case StallProtectionState::NORMAL:
            // Normal protection handled by predictive case above
            break;
    }

    if (!pusher_permitted) {
        protected_commands.elevator = commands.elevator;
    }
    
    // Record response time for certification
    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    
    // Verify timing complies with certification requirements (200ms max)
    if (duration.count() > 200) {
        std::cout << "WARNING: Stall protection response time exceeded certification limit: " 
                  << duration.count() << "ms (limit: 200ms)" << std::endl;
    }
    
    return protected_commands;
}

void StandardSPS::setEnabled(bool enabled) {
    std::unique_lock<std::mutex> lock(mutex_);
    enabled_ = enabled;
    
    if (!enabled_) {
        const auto previous_state = state_;
        const bool predicted = predicted_stall_;
        state_ = StallProtectionState::NORMAL;
        predicted_stall_ = false;
        pusher_evidence_ = {};
        pilot_override_detected_ = false;
        updateProtectionStatus();
        updateAutopilotCoordination();
        if (previous_state != StallProtectionState::NORMAL) updateWarnings(previous_state);
        if (predicted && warning_system_ && warnings_initialized_) {
            pending_warnings_["STALL_PREDICTED"] = std::nullopt;
        }
        releaseDisabledDevices(lock);
    }
}

StatusCode StandardSPS::releaseDisabledDevices(std::unique_lock<std::mutex>& lock) {
    AP_REQUIREMENT_TRACE("IR-SP-04", "Release both devices when stall protection is disabled");
    const auto shaker_status = releaseStickShaker();
    const auto pusher_status = updateStickPusher(current_state_);
    for (auto& request : pending_warnings_) request.second.reset();
    const auto warning_status = deliverPendingWarnings(lock);
    if (shaker_status != StatusCode::OK) return shaker_status;
    return pusher_status != StatusCode::OK ? pusher_status : warning_status;
}

bool StandardSPS::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

StallProtectionState StandardSPS::getState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

StickShakerStatus StandardSPS::getStickShakerStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stickShakerStatusLocked();
}

StickShakerStatus StandardSPS::stickShakerStatusLocked() const {
    StickShakerStatus status = stick_shaker_;
    if (stick_shaker_controller_) {
        const StickShaker::DeviceState device_state =
            stick_shaker_controller_->getDeviceState();
        status.active = device_state.active;
        status.intensity = device_state.intensity;
        status.hardware_fault_code = device_state.fault_code;
        status.hardware_faulted = device_state.hardware_faulted;
    }
    status.activation_failed = status.activation_failed || status.hardware_faulted;
    return status;
}

StickPusherStatus StandardSPS::getStickPusherStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stickPusherStatusLocked();
}

StickPusherStatus StandardSPS::stickPusherStatusLocked() const {
    StickPusherStatus status = stick_pusher_;
    const int health = pusher_hardware_health_.load();
    status.hardware_fault_code = pusher_hardware_fault_code_.load();
    status.hardware_faulted =
        health == static_cast<int>(ActuatorHealth::DEGRADED) ||
        health == static_cast<int>(ActuatorHealth::FAILED);
    const bool fault_latched = pusher_hardware_fault_latched_.load();
    status.activation_failed = status.activation_failed || fault_latched;
    if ((status.hardware_faulted || fault_latched) && !pusher_deactivation_pending_.load()) {
        status.active = false;
        status.force_command_normalized = 0.0;
        status.commanded_force_newtons = {};
    }
    return status;
}

bool StandardSPS::isPilotOverrideDetected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pilot_override_detected_;
}

double StandardSPS::getAoAMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return filtered_aoa_margin_;
}

std::map<std::string, double> StandardSPS::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;
    if (metrics_) {
        metrics = metrics_->getMetricsSummary();
    }

    metrics["total_updates"] = static_cast<double>(total_update_count_);
    metrics["last_update_time_ms"] = last_update_time_ms_;
    metrics["last_warning_time_ms"] = last_warning_time_ms_;
    metrics["last_pusher_response_time_ms"] = last_pusher_response_time_ms_;
    metrics["warning_activation_count"] = static_cast<double>(warning_activation_count_);
    metrics["pusher_activation_count"] = static_cast<double>(pusher_activation_count_);
    metrics["pusher_timing_violations"] = static_cast<double>(pusher_timing_violations_);
    metrics["aoa_rate_violations"] = static_cast<double>(aoa_rate_violations_);
    metrics["aoa_reduction_rate_valid"] = stick_pusher_.active && aoa_reduction_tracker_ &&
        aoa_reduction_tracker_->hasValidRate();
    metrics["aoa_reduction_target_met"] = stick_pusher_.active && aoa_reduction_tracker_ &&
        aoa_reduction_tracker_->isAchievingTargetRate();
    metrics["warning_margin_deg"] = warning_margin_;
    if (metrics_) {
        const auto recent_activations = metrics_->getRecentActivations(1);
        if (!recent_activations.empty()) {
            metrics["last_activation_margin"] = recent_activations.back().margin_at_activation;
        }
    }
    return metrics;
}

bool StandardSPS::isPredictedStall() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_stall_;
}

double StandardSPS::getPredictedTimeToStall() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_time_to_stall_sec_;
}

double StandardSPS::getPredictedAoAMargin() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return predicted_aoa_margin_;
}

double StandardSPS::getPredictionConfidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return prediction_confidence_;
}

void StandardSPS::setPredictionWindow(double window_sec) {
    std::lock_guard<std::mutex> lock(mutex_);
    prediction_window_sec_ = std::max(1.0, std::min(10.0, window_sec));
    
    if (stall_detector_) {
        stall_detector_->setPredictionWindow(prediction_window_sec_);
    }
}

void StandardSPS::setStallAoA(double aoa) {
    std::lock_guard<std::mutex> lock(mutex_);
    base_stall_aoa_ = aoa;
    stall_aoa_overridden_ = true;
}

void StandardSPS::setWarningMargin(double margin) {
    // @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
    // The warning margin directly affects the AoA threshold at which stall warning activates.
    // Validation per SPSWarningThresholdAccuracyValidator ensures computed threshold is
    // within +/- 1 degree of the specified value across all configurations.
    std::lock_guard<std::mutex> lock(mutex_);
    warning_margin_ = margin;
    warning_margin_overridden_ = true;
}

void StandardSPS::setProtectionMargin(double margin) {
    std::lock_guard<std::mutex> lock(mutex_);
    protection_margin_ = margin;
    protection_margin_overridden_ = true;
}

double StandardSPS::calculateStallAoA(const AircraftState& state) const {
    // @requirement [PR-SP-06] Stall warning threshold accuracy of +/- 1 degree AOA
    // The stall AoA calculation is configuration-specific and forms the basis for
    // the warning threshold (stall_aoa - warning_margin). The warning threshold
    // must be accurate to +/- 1 degree per SPSWarningThresholdAccuracyValidator.

    // Use flight envelope calculator for configuration-based calculations
    if (envelope_calculator_) {
        const double reference = stall_aoa_overridden_ ? base_stall_aoa_ :
            getStallConfigurationDataForState(state, aircraft_config_.stall_params).stall_aoa_deg;
        double stall_aoa = FlightEnvelopeCalculator::calculateCriticalStallAoA(state, reference);

        // Only the ice adjustment also needs the current stall speed.
        if (ice_contamination_factor_ > 0.0) {
            const auto limits = envelope_calculator_->calculateLimits(state);
            auto ice_adjustments = applyIceContaminationAdjustments(stall_aoa, limits.vstall_current);
            stall_aoa = ice_adjustments.first;  // Adjusted stall AoA
        }
        
        // Account for thrust asymmetry (engine out reduces stall AoA)
        if (thrust_asymmetry_factor_ > 0.0) {
            // Engine failure reduces effective stall AoA due to yaw effects
            stall_aoa -= thrust_asymmetry_factor_ * 2.0;  // Up to 2 degrees reduction
        }
        
        return stall_aoa;
    }
    
    // Fallback to simple model if envelope calculator not available
    double stall_aoa = base_stall_aoa_;
    
    // Reduce stall AoA at higher speeds (simplified model)
    if (state.airspeed > 200.0) {
        stall_aoa -= (state.airspeed - 200.0) * 0.01;
    }
    
    // Ensure stall AoA is within reasonable bounds
    stall_aoa = std::max(10.0, std::min(20.0, stall_aoa));
    
    return stall_aoa;
}

double StandardSPS::calculateAoAMargin(const AircraftState& state) const {
    double stall_aoa = calculateStallAoA(state);
    return stall_aoa - state.angle_of_attack;
}

bool StandardSPS::hasCorrectiveAoAAuthority() const {
    const double measured = aoa_voting_result_.minimum_agreeing_aoa_deg;
    const double configured_stall_aoa = current_config_data_.stall_aoa_deg;
    if (current_state_.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
        (!std::isfinite(current_state_.angle_of_attack) ||
         configured_stall_aoa - current_state_.angle_of_attack > NUISANCE_AOA_MARGIN_DEG)) {
        return false;
    }
    return !airspeed_backup_state_.active &&
           hasValidMeasuredAircraftConfiguration(current_state_, aircraft_config_.stall_params) &&
           std::isfinite(measured) && std::isfinite(configured_stall_aoa) &&
           configured_stall_aoa - measured <= NUISANCE_AOA_MARGIN_DEG;
}

double StandardSPS::calculatePredictedAoAMargin(const AircraftState& state) {
    // If stall detector is not available, return current margin
    if (!stall_detector_) {
        return calculateAoAMargin(state);
    }
    
    // If no stall is predicted, return a high margin
    if (!stall_detector_->isPredictedStallDetected()) {
        return filtered_aoa_margin_;
    }
    
    // Get the predicted AoA margin
    double predicted_margin_percent = stall_detector_->getPredictedStallMarginPercent();
    double stall_aoa = stall_detector_->getStallAoA();
    
    // Convert percentage margin to actual degrees
    double predicted_margin = (predicted_margin_percent / 100.0) * stall_aoa;
    
    // Weight prediction by confidence (higher confidence = trust prediction more)
    double confidence = stall_detector_->getPredictionConfidence();
    double weighted_margin = filtered_aoa_margin_ * (1.0 - confidence) + predicted_margin * confidence;
    
    return weighted_margin;
}

StatusCode StandardSPS::activateStickShaker(const AircraftState& state,
                                           double intensity,
                                           double stall_speed) {
    if (!stick_shaker_controller_) {
        auto standalone_shaker = createStickShaker();
        stick_shaker_controller_ =
            std::shared_ptr<StickShaker>(std::move(standalone_shaker));
        stick_shaker_initialized_ = false;
    }

    intensity = std::isfinite(intensity) ? std::clamp(intensity, 0.0, 1.0) : 0.0;
    const auto source_index =
        static_cast<std::size_t>(StickShaker::RequestSource::SPS);
    const bool was_requested =
        stick_shaker_controller_->getDeviceState().requested[source_index];
    if (!was_requested) {
        stick_shaker_.start_time = std::chrono::steady_clock::now();
    }
    const StatusCode activation_status = stick_shaker_controller_->setRequest(
        StickShaker::RequestSource::SPS, true, intensity,
        state.airspeed, stall_speed);
    stick_shaker_.last_activation_status = activation_status;
    if (activation_status != StatusCode::OK) {
        const StickShaker::DeviceState device_state =
            stick_shaker_controller_->getDeviceState();
        stick_shaker_.active = device_state.active;
        stick_shaker_.intensity = device_state.intensity;
        stick_shaker_.activation_failed = true;
        const SPSFailureMode failure_mode =
            activation_status == StatusCode::ERROR_SELF_TEST_FAILURE
                ? SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE
                : SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE;
        reportSPSFailure(
            failure_mode,
            "Stick shaker activation command failed with status " +
                std::to_string(static_cast<int>(activation_status)) + ".");
        return activation_status;
    }

    const StickShaker::DeviceState device_state =
        stick_shaker_controller_->getDeviceState();
    stick_shaker_.active = device_state.active;
    stick_shaker_.intensity = device_state.intensity;
    stick_shaker_.activation_failed = false;
    if (!stick_shaker_.active) {
        stick_shaker_.last_activation_status = StatusCode::ERROR_HARDWARE_FAILURE;
        stick_shaker_.activation_failed = true;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }
    clearSPSFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    clearSPSFailure(SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE);
    return StatusCode::OK;
}

StatusCode StandardSPS::releaseStickShaker() {
    const StatusCode release_status = stick_shaker_controller_->setRequest(
        StickShaker::RequestSource::SPS, false);
    const StickShaker::DeviceState device_state =
        stick_shaker_controller_->getDeviceState();
    stick_shaker_.active = device_state.active;
    stick_shaker_.intensity = device_state.intensity;
    stick_shaker_.last_activation_status = release_status;
    stick_shaker_.activation_failed = release_status != StatusCode::OK ||
        device_state.hardware_faulted;
    if (release_status != StatusCode::OK) {
        reportSPSFailure(
            SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE,
            "Stick shaker deactivation command failed with status " +
                std::to_string(static_cast<int>(release_status)) + ".");
    } else if (!device_state.hardware_faulted) {
        clearSPSFailure(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE);
    }
    return release_status;
}

StatusCode StandardSPS::updateStickShaker(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Validate stick shaker activation with formal 5-knot margin above stall speed");
    
    // Access the stick shaker controller owned by this protection system
    if (!stick_shaker_controller_) {
        auto standalone_shaker = createStickShaker();
        stick_shaker_controller_ =
            std::shared_ptr<StickShaker>(std::move(standalone_shaker));
        stick_shaker_initialized_ = false;
    }

    // Initialize on first use
    if (!stick_shaker_initialized_) {
        // Run self-test during initialization
        StatusCode status = stick_shaker_controller_->runSelfTest();
        if (status != StatusCode::OK) {
            std::cout << "WARNING: Stick shaker self-test failed during initialization" << std::endl;
            stick_shaker_.last_activation_status = status;
            stick_shaker_.activation_failed = true;
            reportSPSFailure(
                SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE,
                "Stick shaker built-in self test failed with status " +
                    std::to_string(static_cast<int>(status)) + ".");
        }
        stick_shaker_initialized_ = true;
    }
    
    // Check whether to activate stick shaker with formal 5-knot margin validation
    bool activate_shaker = false;
    double intensity = 0.0;
    double estimated_stall_speed = 0.0;

    const StickShaker::DeviceState initial_device_state =
        stick_shaker_controller_->getDeviceState();
    const std::size_t sps_request_index =
        static_cast<std::size_t>(StickShaker::RequestSource::SPS);
    const bool was_requested = initial_device_state.requested[sps_request_index];
    const double previous_intensity =
        initial_device_state.requested_intensity[sps_request_index];
    stick_shaker_.active = initial_device_state.active;
    stick_shaker_.intensity = initial_device_state.intensity;
    
    // Calculate estimated stall speed based on current configuration
    if (std::isfinite(state.airspeed) && state.airspeed > 0.0) {
        estimated_stall_speed = estimateStallSpeedFromConfiguration(state);
    }
    
    // Formal 5-knot margin validation per Section 5.2 requirement
    double speed_margin = state.airspeed - estimated_stall_speed;
    bool meets_5_knot_requirement = (speed_margin >= 5.0);
    // Traditional activation: AoA margin less than warning margin with enforcement
    if (state_ == StallProtectionState::STALLED) {
        activate_shaker = true;
        intensity = 1.0;
    } else if (state_ >= StallProtectionState::STALL_WARNING) {
        const bool safety_continuation =
            state_ == StallProtectionState::STALL_PROTECTION || was_requested;
        if (!safety_continuation) {
            enforceWarningMargin(state.airspeed, estimated_stall_speed);
        }

        activate_shaker = true;
        if (!meets_5_knot_requirement) {
            intensity = std::max(0.5, previous_intensity);
        } else {
            const double normalized_margin = std::max(
                0.0, filtered_aoa_margin_ / warning_margin_);
            intensity = std::clamp(1.0 - normalized_margin, 0.3, 1.0);
        }
    } 
    else if (airspeed_backup_state_.warning_triggered &&
             speed_margin < AirspeedBackupStallWarningCalculator::MARGIN_CRITICAL_THRESHOLD_KTS) {
        activate_shaker = true;
        intensity = 0.8;
    }
    // Predictive activation: predicted stall with high confidence and close time-to-stall
    else if (predicted_stall_ && prediction_confidence_ > 0.8 && 
            predicted_time_to_stall_sec_ < prediction_window_sec_ * 0.5) {
        if (std::isfinite(speed_margin)) {
            activate_shaker = true;
            enforceWarningMargin(state.airspeed, estimated_stall_speed);
            
            // Calculate intensity based on prediction confidence and time-to-stall
            double time_factor = std::max(0.0, 1.0 - (predicted_time_to_stall_sec_ / prediction_window_sec_));
            double confidence_factor = prediction_confidence_;
            
            // More subtle intensity for predicted stalls - max 70% of full intensity
            intensity = 0.7 * time_factor * confidence_factor;
        }
    }
    
    StatusCode command_status = StatusCode::OK;
    if (activate_shaker) {
        if (!was_requested && state_ != StallProtectionState::STALLED) {
            validateStickShakerMargin(state.airspeed, estimated_stall_speed);
        }
        const StatusCode activation_status =
            activateStickShaker(state, intensity, estimated_stall_speed);
        if (activation_status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                         "Stick shaker activation command failed");
            command_status = activation_status;
        }
    } else {
        command_status = releaseStickShaker();
    }

    stick_shaker_controller_->update();
    const StickShaker::DeviceState device_state =
        stick_shaker_controller_->getDeviceState();
    stick_shaker_.active = device_state.active;
    stick_shaker_.intensity = device_state.intensity;

    if (device_state.hardware_present) {
        shaker_hardware_health_.store(static_cast<int>(device_state.hardware_health));
        shaker_hardware_fault_code_.store(device_state.fault_code);
        ActuatorStatus hardware_status;
        hardware_status.health = device_state.hardware_health;
        hardware_status.fault_code = device_state.fault_code;
        handleShakerHardwareStatus(hardware_status);
    }

    if (stick_shaker_controller_->getHealthStatus() != StickShaker::HealthStatus::HEALTHY) {
        std::cout << "WARNING: Stick shaker health degraded: " 
                  << static_cast<int>(stick_shaker_controller_->getHealthStatus()) << std::endl;
    }

    return command_status;
}

bool StandardSPS::validateStickShakerMargin(double airspeed, double stall_speed) const {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Validate stick shaker 5 knot margin requirement per Section 5.2");

    double speed_margin = airspeed - stall_speed;
    bool meets_requirement = (speed_margin >= 5.0);

    if (!meets_requirement) {
        std::cout << "CERTIFICATION VIOLATION: Stick shaker margin validation failed"
                  << " Speed margin: " << speed_margin << " knots, Required: 5.0 knots" << std::endl;
        std::cout << "  Airspeed: " << airspeed << " knots" << std::endl;
        std::cout << "  Estimated stall speed: " << stall_speed << " knots" << std::endl;
        std::cout << "  Margin deficit: " << (5.0 - speed_margin) << " knots" << std::endl;
    }

    return meets_requirement;
}

StatusCode StandardSPS::invalidateAoAInput() {
    last_update_failure_isolated_.store(false, std::memory_order_release);
    std::unique_lock<std::mutex> lock(mutex_);
    if (!enabled_) {
        const StatusCode status = releaseDisabledDevices(lock);
        last_update_failure_isolated_.store(
            status != StatusCode::OK, std::memory_order_release);
        return status;
    }
    pusher_evidence_ = {};
    refreshPusherPermission();
    if (autopilot_coordination_state_.override_active) {
        updateAutopilotCoordination();
    }
    if (!stick_pusher_.active && !pusher_deactivation_pending_.load()) {
        return StatusCode::OK;
    }
    if (aoa_reduction_tracker_) aoa_reduction_tracker_->invalidateRate();
    const StatusCode status = updateStickPusher(current_state_);
    last_update_failure_isolated_.store(
        status != StatusCode::OK, std::memory_order_release);
    return status;
}

StatusCode StandardSPS::updateStickPusher(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Stick pusher activation with 1-second timing and 2°/second AoA reduction rate enforcement");
    
    recordPusherTimingViolation();

    const int hardware_health = pusher_hardware_health_.load();
    const bool hardware_faulted =
        hardware_health == static_cast<int>(ActuatorHealth::DEGRADED) ||
        hardware_health == static_cast<int>(ActuatorHealth::FAILED);
    const bool releasing = !enabled_ || pusher_deactivation_pending_.load();
    if (hardware_faulted && !releasing) {
        stick_pusher_.active = false;
        stick_pusher_.force_command_normalized = 0.0;
        stick_pusher_.commanded_force_newtons = {};
        last_pusher_activation_latency_ms_.reset();
        stick_pusher_.last_activation_status = StatusCode::ERROR_HARDWARE_FAILURE;
        stick_pusher_.activation_failed = true;
        return StatusCode::ERROR_HARDWARE_FAILURE;
    }

    const bool hardware_fault_latched = pusher_hardware_fault_latched_.load();
    if (hardware_fault_latched && !releasing) {
        stick_pusher_.active = false;
        stick_pusher_.force_command_normalized = 0.0;
        stick_pusher_.commanded_force_newtons = {};
    }
    const bool was_active = stick_pusher_.active && !hardware_fault_latched;
    StatusCode activation_status = StatusCode::OK;
    
    // Update stick pusher status based on AoA margin
    if (!releasing && state_ >= StallProtectionState::STALL_PROTECTION &&
        isCriticalPusherCommandEligible()) {
        if (!was_active) {
            std::cout << "Stick pusher activated - AoA margin: " << aoa_margin_
                      << " deg, Protection margin: " << protection_margin_ << " deg" << std::endl;
        }
        
        // Use calibrated force system if available
        if (force_calibration_) {
            // Prepare flight condition parameters
            FlightConditionParameters conditions;
            conditions.altitude_ft = state.altitude;
            conditions.temperature_c = state.temperature_c;
            conditions.weight_lbs = state.weight_lbs;
            conditions.cg_position_mac = state.cg_mac;
            conditions.bank_angle_deg = state.bank_angle;
            conditions.load_factor_g = state.load_factor_g;
            conditions.engine_failure = (state.num_engines_operating < aircraft_config_.num_engines);
            conditions.crosswind_component_kt = state.wind_crosswind_kt;
            conditions.ice_accretion_factor = ice_contamination_factor_;

            // Determine flight phase
            ForceSchedulePhase phase = ForceSchedulePhase::CRUISE;
            if (state.altitude < 1000.0 && state.weight_lbs > aircraft_config_.mtow_lbs * 0.9) {
                phase = ForceSchedulePhase::TAKEOFF;
            } else if (state.gear_extended && state.flap_position_deg > 20.0) {
                phase = state.altitude < 500.0 ? ForceSchedulePhase::LANDING : ForceSchedulePhase::APPROACH;
            } else if (approach_phase_active_) {
                phase = ForceSchedulePhase::APPROACH;
            }

            // Calculate calibrated force
            ForceCalibrationPoint calibration = force_calibration_->calculateCalibratedForce(
                filtered_aoa_margin_,
                conditions,
                state.flap_position_deg,
                state.gear_extended,
                phase
            );

            // Apply calibrated values
            const double calibrated_force_limit = std::min(
                aircraft_config_.stall_params.max_stick_pusher_force,
                NormalizedPusherForceCommand::fromRaw(calibration.max_force_limit).value);
            const NormalizedPusherForceCommand calibrated_force =
                NormalizedPusherForceCommand::fromRaw(
                    calibration.base_force,
                    calibrated_force_limit);
            stick_pusher_.force_command_normalized = calibrated_force.value;
            if (state_ == StallProtectionState::STALLED) {
                stick_pusher_.force_command_normalized = NormalizedPusherForceCommand::fromRaw(
                    calibrated_force_limit,
                    calibrated_force_limit).value;
            }

            // Use hardware interface if available
            if (stick_pusher_hw_ && pusher_hardware_initialized_) {
                if (!was_active) {
                    activation_status = stick_pusher_hw_->activatePusher(
                        NormalizedPusherForceCommand::fromRaw(
                            stick_pusher_.force_command_normalized * calibration.initial_force_ratio,
                            calibrated_force_limit).value,
                        1.0 / calibration.ramp_time_sec,
                        stick_pusher_.force_command_normalized);
                }

                // Apply calibrated modulation for buffet
                if (activation_status == StatusCode::OK &&
                    calibration.modulation_amplitude > 0.0) {
                    const StatusCode modulation_status = stick_pusher_hw_->applyForceModulation(
                        calibration.modulation_amplitude,
                        calibration.modulation_frequency);
                    if (modulation_status != StatusCode::OK) {
                        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                                       "Stick pusher force modulation command failed");
                    }
                }
            }

        } else {
            // Fallback to simple force calculation
            double normalized_margin = std::max(0.0, filtered_aoa_margin_ / protection_margin_);
            const double fallback_force_command = std::max(
                std::min(0.3, std::clamp(
                    aircraft_config_.stall_params.max_stick_pusher_force,
                    0.0,
                    1.0)),
                0.5 + 0.5 * (1.0 - normalized_margin));
            stick_pusher_.force_command_normalized = NormalizedPusherForceCommand::fromRaw(
                fallback_force_command,
                aircraft_config_.stall_params.max_stick_pusher_force).value;
            if (state_ == StallProtectionState::STALLED) {
                stick_pusher_.force_command_normalized = NormalizedPusherForceCommand::fromRaw(
                    aircraft_config_.stall_params.max_stick_pusher_force,
                    aircraft_config_.stall_params.max_stick_pusher_force).value;
            }

            // Use hardware interface if available
            if (stick_pusher_hw_ && pusher_hardware_initialized_) {
                // Apply force modulation based on configuration
                double modulation_amplitude = 0.0;
                double modulation_frequency = 0.0;

                // Add buffet simulation near stall
                if (filtered_aoa_margin_ < protection_margin_ * 0.5) {
                    modulation_amplitude = 0.1 + 0.1 * (1.0 - normalized_margin);
                    modulation_frequency = 8.0 + 4.0 * (1.0 - normalized_margin); // 8-12 Hz
                }

                if (!was_active) {
                    activation_status = stick_pusher_hw_->activatePusher(
                        NormalizedPusherForceCommand::fromRaw(
                            stick_pusher_.force_command_normalized * 0.3,
                            aircraft_config_.stall_params.max_stick_pusher_force).value,
                        1.5,
                        stick_pusher_.force_command_normalized);
                }

                // Apply modulation if needed
                if (activation_status == StatusCode::OK && modulation_amplitude > 0.0) {
                    const StatusCode modulation_status =
                        stick_pusher_hw_->applyForceModulation(
                            modulation_amplitude, modulation_frequency);
                    if (modulation_status != StatusCode::OK) {
                        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                                       "Stick pusher force modulation command failed");
                    }
                }
            }
            
        }

        if (!was_active) {
            stick_pusher_.last_activation_status = activation_status;
            if (activation_status != StatusCode::OK) {
                stick_pusher_.active = false;
                stick_pusher_.force_command_normalized = 0.0;
                stick_pusher_.commanded_force_newtons = {};
                stick_pusher_.activation_failed = true;
                pusher_hardware_fault_latched_.store(true);
                const SPSFailureMode failure_mode =
                    activation_status == StatusCode::ERROR_SELF_TEST_FAILURE
                        ? SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE
                        : SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE;
                reportSPSFailure(
                    failure_mode,
                    "Stick pusher activation command failed with status " +
                        std::to_string(static_cast<int>(activation_status)) + ".");
                return activation_status;
            }

            stick_pusher_.active = true;
            stick_pusher_.activation_failed = false;
            pusher_hardware_fault_latched_.store(false);
            pusher_hardware_fault_code_.store(0U);
            stick_pusher_.start_time = std::chrono::steady_clock::now();
            if (pusher_evidence_.first_critical_sample != TimePoint{} &&
                stick_pusher_.start_time >= pusher_evidence_.first_critical_sample) {
                last_pusher_activation_latency_ms_ =
                    std::chrono::duration<double, std::milli>(
                        stick_pusher_.start_time -
                        pusher_evidence_.first_critical_sample).count();
            }
            if (aoa_reduction_tracker_) {
                aoa_reduction_tracker_->startTracking(
                    pusher_evidence_.measured_aoa_deg,
                    TARGET_AOA_REDUCTION_RATE,
                    pusher_evidence_.latest_sample);
                std::cout << "AoA reduction tracking started - Initial AoA: "
                          << pusher_evidence_.measured_aoa_deg << " deg, Target rate: "
                          << TARGET_AOA_REDUCTION_RATE << " deg/sec" << std::endl;
            }
            clearSPSFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
            clearSPSFailure(SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE);
        }

        stick_pusher_.commanded_force_newtons = PusherForceNewtons::fromRaw(
            stick_pusher_.force_command_normalized *
                aircraft_config_.stall_params.max_stick_pusher_force_newtons,
            aircraft_config_.stall_params.max_stick_pusher_force_newtons);
    } else {
        // Complete AoA reduction tracking before deactivating pusher
        if (stick_pusher_.active && aoa_reduction_tracker_ &&
            !pusher_deactivation_pending_.load()) {
            AoAReductionEvent event = aoa_reduction_tracker_->completeTracking();

            // Record metrics for certification compliance
            if (metrics_) {
                metrics_->recordAoAReduction(event);

                if (event.met_requirement) {
                    std::cout << "AoA reduction requirement MET - Achieved rate: " << event.achieved_reduction_rate
                              << " deg/sec (Target: " << event.target_reduction_rate << " deg/sec)" << std::endl;
                } else {
                    std::cout << "WARNING: AoA reduction requirement NOT MET - Achieved rate: " << event.achieved_reduction_rate
                              << " deg/sec (Target: " << event.target_reduction_rate << " deg/sec)" << std::endl;
                }
            }
        }

        // Keep the commanded state until hardware confirms release. A rejected
        // stop must remain visible and be retried by the next update.
        const bool hardware_release_required = stick_pusher_hw_ &&
            pusher_hardware_initialized_ &&
            (was_active || hardware_fault_latched || hardware_faulted ||
             pusher_deactivation_pending_.load());
        if (hardware_release_required) {
            const StatusCode deactivate_status = stick_pusher_hw_->deactivatePusher(2.0);
            if (deactivate_status != StatusCode::OK) {
                pusher_deactivation_pending_.store(true);
                stick_pusher_.last_activation_status = deactivate_status;
                stick_pusher_.activation_failed = true;
                reportSPSFailure(
                    SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE,
                    "Stick pusher deactivation command failed with status " +
                        std::to_string(static_cast<int>(deactivate_status)) + ".");
                return deactivate_status;
            }
        }

        pusher_deactivation_pending_.store(false);
        stick_pusher_.active = false;
        stick_pusher_.force_command_normalized = 0.0;
        stick_pusher_.commanded_force_newtons = {};
        last_pusher_activation_latency_ms_.reset();
        stick_pusher_.last_activation_status = StatusCode::OK;
        stick_pusher_.activation_failed = false;
        if (hardware_release_required &&
            pusher_hardware_health_.load() ==
                static_cast<int>(ActuatorHealth::HEALTHY)) {
            pusher_hardware_fault_latched_.store(false);
            pusher_hardware_fault_code_.store(0U);
            int expected_mode = static_cast<int>(
                SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
            pusher_monitor_failure_mode_.compare_exchange_strong(
                expected_mode, static_cast<int>(SPSFailureMode::NONE));
            clearSPSFailure(SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE);
        }
    }

    return StatusCode::OK;
}

StatusCode StandardSPS::initializeWarnings() {
    if (!warning_system_) {
        return StatusCode::OK;  // No warning system, nothing to do
    }
    
    if (warnings_initialized_) {
        return StatusCode::OK;  // Already initialized
    }
    
    // Create warning configurations for each stall protection state
    
    // 1. Approaching stall warning (visual only, low priority)
    WarningConfig approaching_config;
    approaching_config.id = "STALL_APPROACHING";
    approaching_config.message = "Approaching stall conditions";
    approaching_config.priority = WarningPriority::LOW;
    approaching_config.type = WarningType::VISUAL;
    approaching_config.repeatable = false;
    approaching_config.auto_reset = false;
    approaching_config.visual_intensity = 0.5;
    approaching_config.visual_color = "amber";
    approaching_config.source = Subsystem::STALL_PROTECTION;
    
    // 2. Stall warning (visual + aural, medium priority)
    WarningConfig warning_config;
    warning_config.id = "STALL_WARNING";
    warning_config.message = "STALL WARNING";
    warning_config.priority = WarningPriority::HIGH;
    warning_config.type = WarningType::COMBINED;
    warning_config.repeatable = true;
    warning_config.auto_reset = false;
    warning_config.repeat_interval = std::chrono::milliseconds(10000);  // 10 seconds
    warning_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    warning_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    warning_config.visual_intensity = 0.8;
    warning_config.visual_color = "amber";
    warning_config.aural_intensity = 0.8;
    warning_config.aural_frequency_hz = 500;  // 500 Hz tone
    warning_config.source = Subsystem::STALL_PROTECTION;
    warning_config.coordination = WarningCoordination::COORDINATED;
    warning_config.coordinates_with = {"FEP_ENVELOPE_PROTECTION"};
    warning_config.dal_b_required = true;
    
    // 3. Stall protection (visual + aural, high priority)
    WarningConfig protection_config;
    protection_config.id = "STALL_PROTECTION";
    protection_config.message = "STALL PROTECTION ACTIVE";
    protection_config.priority = WarningPriority::HIGH;
    protection_config.type = WarningType::COMBINED;
    protection_config.repeatable = true;
    protection_config.auto_reset = false;
    protection_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    protection_config.display_delay = std::chrono::milliseconds(500);     // DO-178C: ≤500ms display
    protection_config.aural_delay = std::chrono::milliseconds(200);       // DO-178C: ≤200ms aural
    protection_config.visual_intensity = 1.0;
    protection_config.visual_color = "red";
    protection_config.aural_intensity = 1.0;
    protection_config.aural_frequency_hz = 800;  // 800 Hz tone
    protection_config.source = Subsystem::STALL_PROTECTION;
    protection_config.coordination = WarningCoordination::MASTER;         // Master warning
    protection_config.coordinates_with = {"FEP_ENVELOPE_PROTECTION", "STALL_WARNING"};
    protection_config.dal_b_required = true;
    
    // 4. Stalled (visual + aural, emergency priority)
    WarningConfig stalled_config;
    stalled_config.id = "AIRCRAFT_STALLED";
    stalled_config.message = "AIRCRAFT STALLED";
    stalled_config.priority = WarningPriority::EMERGENCY;
    stalled_config.type = WarningType::COMBINED;
    stalled_config.repeatable = true;
    stalled_config.auto_reset = false;
    stalled_config.repeat_interval = std::chrono::milliseconds(3000);  // 3 seconds
    stalled_config.visual_intensity = 1.0;
    stalled_config.visual_color = "red";
    stalled_config.aural_intensity = 1.0;
    stalled_config.aural_frequency_hz = 1200;  // 1200 Hz tone (urgent)
    stalled_config.source = Subsystem::STALL_PROTECTION;
    
    // 5. Predicted stall warning (visual + subtle aural, medium-low priority)
    WarningConfig predicted_config;
    predicted_config.id = "STALL_PREDICTED";
    predicted_config.message = "STALL PREDICTED";
    predicted_config.priority = WarningPriority::LOW;  // Lower priority than actual warnings
    predicted_config.type = WarningType::COMBINED;
    predicted_config.repeatable = true;
    predicted_config.auto_reset = true;
    predicted_config.repeat_interval = std::chrono::milliseconds(15000);  // 15 seconds
    predicted_config.duration = std::chrono::milliseconds(10000);  // 10 seconds
    predicted_config.visual_intensity = 0.6;
    predicted_config.visual_color = "blue";  // Different color to distinguish from actual warnings
    predicted_config.aural_intensity = 0.4;  // Subtler aural warning
    predicted_config.aural_frequency_hz = 400;  // Lower frequency tone
    predicted_config.source = Subsystem::STALL_PROTECTION;

    // 6. DR-SP-04: AOA sensors failed warning (caution for awareness)
    WarningConfig aoa_failed_config;
    aoa_failed_config.id = "AOA_SENSORS_FAILED";
    aoa_failed_config.message = "AOA SENSORS FAILED - AIRSPEED BACKUP MODE";
    aoa_failed_config.priority = WarningPriority::HIGH;
    aoa_failed_config.type = WarningType::COMBINED;
    aoa_failed_config.repeatable = true;
    aoa_failed_config.auto_reset = false;
    aoa_failed_config.repeat_interval = std::chrono::milliseconds(30000);  // 30 seconds
    aoa_failed_config.display_delay = std::chrono::milliseconds(200);     // Quick display
    aoa_failed_config.aural_delay = std::chrono::milliseconds(100);       // Quick aural
    aoa_failed_config.visual_intensity = 1.0;
    aoa_failed_config.visual_color = "amber";
    aoa_failed_config.aural_intensity = 0.8;
    aoa_failed_config.aural_frequency_hz = 600;  // 600 Hz tone
    aoa_failed_config.source = Subsystem::STALL_PROTECTION;
    aoa_failed_config.dal_b_required = true;

    // 7. DR-SP-04: Airspeed backup stall warning (critical when airspeed indicates stall)
    WarningConfig airspeed_backup_config;
    airspeed_backup_config.id = "AIRSPEED_BACKUP_STALL_WARNING";
    airspeed_backup_config.message = "STALL WARNING (AIRSPEED BACKUP)";
    airspeed_backup_config.priority = WarningPriority::HIGH;
    airspeed_backup_config.type = WarningType::COMBINED;
    airspeed_backup_config.repeatable = true;
    airspeed_backup_config.auto_reset = false;
    airspeed_backup_config.repeat_interval = std::chrono::milliseconds(5000);  // 5 seconds
    airspeed_backup_config.display_delay = std::chrono::milliseconds(200);
    airspeed_backup_config.aural_delay = std::chrono::milliseconds(100);
    airspeed_backup_config.visual_intensity = 1.0;
    airspeed_backup_config.visual_color = "red";
    airspeed_backup_config.aural_intensity = 1.0;
    airspeed_backup_config.aural_frequency_hz = 700;  // 700 Hz tone (distinct from AOA-based)
    airspeed_backup_config.source = Subsystem::STALL_PROTECTION;
    airspeed_backup_config.coordination = WarningCoordination::COORDINATED;
    airspeed_backup_config.coordinates_with = {"STALL_WARNING", "FEP_ENVELOPE_PROTECTION"};
    airspeed_backup_config.dal_b_required = true;

    auto disagreement_config = aoa_failed_config;
    disagreement_config.id = "AOA_SENSOR_DISAGREE";
    disagreement_config.message = "AOA SENSOR DISAGREEMENT";
    auto pitch_rate_config = predicted_config;
    pitch_rate_config.id = "PITCH_RATE_TREND_WARNING";
    pitch_rate_config.message = "PITCH RATE STALL WARNING";

    for (const auto* config : {&approaching_config, &warning_config, &protection_config,
                               &stalled_config, &predicted_config, &aoa_failed_config,
                               &airspeed_backup_config, &disagreement_config, &pitch_rate_config}) {
        const auto status = warning_system_->registerWarning(*config);
        if (status != StatusCode::OK && status != StatusCode::ALREADY_EXISTS) return status;
    }

    warnings_initialized_ = true;
    return StatusCode::OK;
}

StatusCode StandardSPS::deliverPendingWarnings(std::unique_lock<std::mutex>& lock) {
    if (pending_warnings_.empty() || delivering_warnings_) return StatusCode::OK;
    delivering_warnings_ = true;
    decltype(pending_warnings_) requests;
    requests.swap(pending_warnings_);
    StatusCode result = StatusCode::OK;
    while (!requests.empty()) {
        auto request = requests.extract(requests.begin());
        const auto& id = request.key();
        auto& context = request.mapped();
        if (pending_warnings_.count(id)) continue;
        if (!enabled_) context.reset();
        const auto deliver = [&] {
            // Warning callbacks can read SPS status or disable protection.
            lock.unlock();
            StatusCode status;
            try {
                status = context ? warning_system_->activateWarning(id, *context)
                                 : warning_system_->deactivateWarning(id);
            } catch (...) {
                status = StatusCode::ERROR_GENERAL;
            }
            lock.lock();
            return status;
        };
        auto status = deliver();
        if (context && !enabled_) {
            pending_warnings_.erase(id);
            context.reset();
            status = deliver();
        }
        // A newer transition supersedes a failed request for the same warning.
        if (status != StatusCode::OK && pending_warnings_.insert(std::move(request)).inserted) {
            result = status;
        }
    }
    delivering_warnings_ = false;
    const bool failed = result != StatusCode::OK;
    if (failed && !warning_delivery_failed_) {
        reportSPSFailure(SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE,
                         "Stall warning output failed for " + pending_warnings_.begin()->first);
    } else if (!failed && warning_delivery_failed_) {
        clearSPSFailure(SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE);
    }
    warning_delivery_failed_ = failed;
    return result;
}

void StandardSPS::updateWarnings(StallProtectionState previous_state) {
    if (!warning_system_ || !warnings_initialized_) {
        return;  // No warning system or not initialized
    }
    
    // Deactivate the previous state's warning
    switch (previous_state) {
        case StallProtectionState::APPROACHING_STALL:
            pending_warnings_["STALL_APPROACHING"] = std::nullopt;
            break;
            
        case StallProtectionState::STALL_WARNING:
            pending_warnings_["STALL_WARNING"] = std::nullopt;
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            pending_warnings_["STALL_PROTECTION"] = std::nullopt;
            break;
            
        case StallProtectionState::STALLED:
            pending_warnings_["AIRCRAFT_STALLED"] = std::nullopt;
            break;
            
        case StallProtectionState::NORMAL:
        default:
            break;
    }
    
    // Create context for the warning with relevant state data
    std::unordered_map<std::string, std::string> context;
    context["aoa_margin"] = std::to_string(aoa_margin_);
    context["airspeed"] = std::to_string(current_state_.airspeed);
    context["angle_of_attack"] = std::to_string(current_state_.angle_of_attack);
    
    // Activate the current state's warning
    switch (state_) {
        case StallProtectionState::APPROACHING_STALL:
            pending_warnings_["STALL_APPROACHING"] = std::move(context);
            break;
            
        case StallProtectionState::STALL_WARNING:
            pending_warnings_["STALL_WARNING"] = std::move(context);
            break;
            
        case StallProtectionState::STALL_PROTECTION:
            pending_warnings_["STALL_PROTECTION"] = std::move(context);
            break;
            
        case StallProtectionState::STALLED:
            pending_warnings_["AIRCRAFT_STALLED"] = std::move(context);
            break;
            
        case StallProtectionState::NORMAL:
        default:
            // No warnings in normal state
            break;
    }
}

ProtectionStatus StandardSPS::getProtectionStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return protection_status_;
}

StallProtectionThresholds StandardSPS::getThresholdsForState(
    const AircraftState& state) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return thresholdsForStateLocked(state);
}

bool StandardSPS::tryGetThresholdsForState(
    const AircraftState& state, StallProtectionThresholds& thresholds) const {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock) return false;
    thresholds = thresholdsForStateLocked(state);
    return true;
}

StallProtectionThresholds StandardSPS::thresholdsForStateLocked(
    const AircraftState& state) const {
    StallProtectionThresholds thresholds;
    if (!enabled_ || !envelope_calculator_) {
        return thresholds;
    }

    const StallConfigurationData scheduled = getStallConfigurationDataForState(
        state, aircraft_config_.stall_params);
    const double critical_aoa = calculateStallAoA(state);
    const double warning_margin = warning_margin_overridden_
        ? warning_margin_ : scheduled.warning_margin_deg;
    const double protection_margin = protection_margin_overridden_
        ? protection_margin_ : scheduled.protection_margin_deg;
    if (!std::isfinite(critical_aoa) || !std::isfinite(warning_margin) ||
        !std::isfinite(protection_margin)) {
        return thresholds;
    }

    thresholds.valid = true;
    thresholds.state_timestamp = state.timestamp;
    thresholds.configuration_timestamp = state.aircraft_configuration_timestamp;
    thresholds.critical_aoa_deg = critical_aoa;
    thresholds.warning_aoa_deg = critical_aoa - warning_margin;
    thresholds.protection_aoa_deg = critical_aoa - protection_margin;
    thresholds.stall_speed_knots = estimateStallSpeedFromConfiguration(state);
    return thresholds;
}

StatusCode StandardSPS::registerCoordinationCallback(ProtectionCoordinationCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!callback) {
        return StatusCode::INVALID_ARGUMENT;
    }
    
    coordination_callbacks_.push_back(callback);
    return StatusCode::OK;
}

StatusCode StandardSPS::notifyProtectionStatus(const ProtectionStatus& status) {
    std::vector<ProtectionCoordinationCallback> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex_);

        // Add to or update other protection systems
        bool found = false;
        bool changed = true;
        for (auto& sys : other_protection_systems_) {
            if (sys.system == status.system) {
                changed = sys.priority != status.priority ||
                          sys.active != status.active ||
                          sys.activation_time != status.activation_time ||
                          sys.reason != status.reason;
                sys = status;
                found = true;
                break;
            }
        }

        if (!found) {
            other_protection_systems_.push_back(status);
        }

        if (changed) {
            callbacks = coordination_callbacks_;
        }
    }

    for (const auto& callback : callbacks) {
        if (callback) {
            callback(status);
        }
    }

    return StatusCode::OK;
}

ProtectionPriority StandardSPS::determineCurrentPriority() const {
    switch (state_) {
        case StallProtectionState::NORMAL:
            // If we're in normal state but have a high-confidence prediction
            if (predicted_stall_ && prediction_confidence_ > 0.8 && 
                predicted_time_to_stall_sec_ < 2.0) {
                return ProtectionPriority::MEDIUM;
            }
            return ProtectionPriority::NONE;
            
        case StallProtectionState::APPROACHING_STALL:
            return ProtectionPriority::LOW;
            
        case StallProtectionState::STALL_WARNING:
            return ProtectionPriority::MEDIUM;
            
        case StallProtectionState::STALL_PROTECTION:
            return ProtectionPriority::HIGH;
            
        case StallProtectionState::STALLED:
            return ProtectionPriority::EMERGENCY;
            
        default:
            return ProtectionPriority::NONE;
    }
}

void StandardSPS::updateProtectionStatus() {
    // Determine current priority based on state
    ProtectionPriority priority = enabled_
        ? determineCurrentPriority() : ProtectionPriority::NONE;
    bool active = (priority != ProtectionPriority::NONE);
    
    // Only update if there's been a change
    if (protection_status_.priority != priority || protection_status_.active != active) {
        // Update status
        protection_status_.priority = priority;
        protection_status_.active = active;
        protection_status_.activation_time = std::chrono::steady_clock::now();
        
        // Set reason based on state
        switch (state_) {
            case StallProtectionState::NORMAL:
                if (predicted_stall_) {
                    protection_status_.reason = "Predicted stall";
                } else {
                    protection_status_.reason = "Normal operation";
                }
                break;
                
            case StallProtectionState::APPROACHING_STALL:
                protection_status_.reason = "Approaching stall conditions";
                break;
                
            case StallProtectionState::STALL_WARNING:
                protection_status_.reason = "Stall warning active";
                break;
                
            case StallProtectionState::STALL_PROTECTION:
                protection_status_.reason = "Stall protection active";
                break;
                
            case StallProtectionState::STALLED:
                protection_status_.reason = "Aircraft stalled";
                break;
        }
        
        // Notify all registered callbacks
        for (const auto& callback : coordination_callbacks_) {
            callback(protection_status_);
        }
    }
}

ControlCommands StandardSPS::coordinateWithOtherProtections(
    const ControlCommands& commands, const AircraftState& state) {
    
    // If no other protection systems or stall protection is not active, return original commands
    if (other_protection_systems_.empty() || !protection_status_.active) {
        return commands;
    }
    
    // Create a copy of the commands
    ControlCommands coordinated_commands = commands;
    
    // Iterate through other protection systems
    for (const auto& other_status : other_protection_systems_) {
        // Skip inactive protections
        if (!other_status.active) {
            continue;
        }
        
        // Check if stall protection has priority
        if (hasProtectionPriority(other_status)) {
            // Stall protection has priority - no action needed
            continue;
        }
        
        // Handle special case: Overspeed Protection
        if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION &&
            other_status.priority == ProtectionPriority::HIGH) {
            
            // Overspeed protection conflicts with stall protection
            // Both want to control elevator, but in opposite directions
            // In this case, we need to find a compromise based on which is more critical
            
            // If stall protection is in a critical state, we still need to maintain some stall protection
            if (state_ == StallProtectionState::STALLED || state_ == StallProtectionState::STALL_PROTECTION) {
                // Compromise: limit the effectiveness of the overspeed protection
                // Allow some nose-down pitch but not full
                if (coordinated_commands.elevator > 0.5) {
                    coordinated_commands.elevator = 0.5;
                }
            }
            // Otherwise, let overspeed protection have full control
        }
        
        // Handle special case: Load Factor Protection
        if (other_status.system == ProtectionSystem::LOAD_FACTOR_PROTECTION &&
            other_status.priority >= ProtectionPriority::HIGH) {
            
            // Load factor protection has high priority
            // It may need to limit rapid pitch changes to prevent excessive G-forces
            // This can potentially conflict with stall recovery (which needs pitch down)
            
            // Allow load factor protection to limit aggressive stall recovery
            if (state_ == StallProtectionState::STALLED && coordinated_commands.elevator > 0.7) {
                // Limit the maximum pitch down to prevent excessive negative load factor
                coordinated_commands.elevator = 0.7;
            }
        }
    }
    
    return coordinated_commands;
}

bool StandardSPS::hasProtectionPriority(const ProtectionStatus& other_status) const {
    // If the other system is not active, stall protection has priority by default
    if (!other_status.active) {
        return true;
    }
    
    // If stall protection is not active, it doesn't have priority
    if (!protection_status_.active) {
        return false;
    }
    
    // Check priority levels
    if (protection_status_.priority > other_status.priority) {
        // Stall protection has higher priority
        return true;
    } else if (protection_status_.priority < other_status.priority) {
        // Other protection has higher priority
        return false;
    }
    
    // Equal priority - determine based on specific protection system
    if (protection_status_.priority == ProtectionPriority::EMERGENCY) {
        // For emergency priority, stall protection always takes precedence
        // except for overspeed protection (which is also critical)
        if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION) {
            // Compare activation times - older protection has priority
            return protection_status_.activation_time <= other_status.activation_time;
        }
        return true;
    }
    
    // For HIGH priority, stall protection takes precedence over bank angle and load factor
    if (protection_status_.priority == ProtectionPriority::HIGH) {
        if (other_status.system == ProtectionSystem::BANK_ANGLE_PROTECTION ||
            other_status.system == ProtectionSystem::LOAD_FACTOR_PROTECTION) {
            return true;
        } else if (other_status.system == ProtectionSystem::OVERSPEED_PROTECTION) {
            // Overspeed has priority over stall at HIGH level
            return false;
        }
    }
    
    // For MEDIUM priority, use activation time as tiebreaker
    return protection_status_.activation_time <= other_status.activation_time;
}

bool StandardSPS::enforceWarningMargin(double airspeed, double stall_speed) {
    AP_REQUIREMENT_TRACE("STALL-2.1", "Enforce 5-knot pre-stall warning margin requirement");
    
    double speed_margin = airspeed - stall_speed;
    bool margin_adequate = (speed_margin >= MIN_WARNING_MARGIN_KNOTS);
    
    if (!margin_adequate) {
        margin_violations_++;
        if (!warning_margin_violation_logged_) {
            std::cout << "ENFORCEMENT: 5-knot warning margin violated. Speed margin: "
                      << speed_margin << " knots. Required: " << MIN_WARNING_MARGIN_KNOTS
                      << " knots. Violation count: " << margin_violations_ << std::endl;
            std::cout << "  Current airspeed: " << airspeed << " knots" << std::endl;
            std::cout << "  Estimated stall speed: " << stall_speed << " knots" << std::endl;
            std::cout << "  Margin deficit: " << (MIN_WARNING_MARGIN_KNOTS - speed_margin) << " knots" << std::endl;
            warning_margin_violation_logged_ = true;
        }
        
        return false;
    }

    warning_margin_violation_logged_ = false;
    return true;
}

void StandardSPS::updatePusherEvidence(double critical_aoa, TimePoint now) {
    if (!refreshPusherPermission()) {
        pusher_evidence_ = {};
        return;
    }
    const auto& state = current_state_;
    const double max_age_ms = sensor_fusion_contract_.max_data_age_ms;
    const auto& vote = aoa_voting_result_;

    const auto channels = current_state_.sensor_status.physicalAoAChannels();
    const std::array<bool, 3> contributors = {
        vote.primary_contributed,
        vote.secondary_contributed,
        vote.tertiary_contributed};
    const auto contributor_count = std::count(contributors.begin(), contributors.end(), true);
    const double measured = vote.minimum_agreeing_aoa_deg;
    if (!std::isfinite(critical_aoa) ||
        !vote.voting_valid || !std::isfinite(vote.confidence) || vote.confidence < 0.7 ||
        contributor_count < std::max(2, aoa_voting_config_.min_sensors_required) ||
        measured < critical_aoa ||
        (state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
         state.angle_of_attack < critical_aoa) ||
        !hasCorrectiveAoAAuthority()) {
        pusher_evidence_ = {};
        return;
    }

    // Only the common observation interval of the same probes counts as sustained.
    TimePoint sample = TimePoint::max();
    TimePoint newest{};
    bool contributors_changed = false;
    for (size_t index = 0; index < contributors.size(); ++index) {
        const auto& previous_id = pusher_evidence_.contributor_sensor_ids[index];
        if (!contributors[index]) {
            if (!previous_id.empty()) contributors_changed = true;
            continue;
        }
        const auto& channel = channels[index];
        if (!channel.valid || !channel.reading_available ||
            channel.sensor_id.empty() || channel.timestamp == TimePoint{} ||
            !isFreshSPSSensorTimestamp(channel.timestamp, now, max_age_ms)) {
            pusher_evidence_ = {};
            return;
        }
        if (previous_id != channel.sensor_id) contributors_changed = true;
        sample = std::min(sample, channel.timestamp);
        newest = std::max(newest, channel.timestamp);
    }
    if (contributors_changed) {
        pusher_evidence_ = {};
    } else if (sample < pusher_evidence_.latest_sample) {
        pusher_evidence_ = {};
        return;
    }

    const double column = state.control_column_position;
    const bool pilot_not_correcting = std::isfinite(column) &&
        column >= -1.0 && column <= 0.0 &&
        state.timestamp != TimePoint{} &&
        isFreshSPSSensorTimestamp(state.timestamp, now, max_age_ms);
    if (!pilot_not_correcting) {
        pusher_evidence_ = {};
        return;
    }
    if (sample == pusher_evidence_.latest_sample) return;
    if (pusher_evidence_.first_critical_sample == TimePoint{} ||
        !isFreshSPSSensorTimestamp(pusher_evidence_.latest_sample, sample, max_age_ms)) {
        pusher_evidence_ = {};
        pusher_evidence_.first_critical_sample = newest;
        for (size_t index = 0; index < contributors.size(); ++index) {
            if (contributors[index]) {
                pusher_evidence_.contributor_sensor_ids[index] =
                    channels[index].sensor_id;
            }
        }
    }
    pusher_evidence_.latest_sample = sample;
    pusher_evidence_.measured_aoa_deg = measured;
}

bool StandardSPS::isCriticalPusherCommandEligible() const {
    if (pilot_override_detected_ ||
        pusher_evidence_.first_critical_sample == TimePoint{} ||
        pusher_evidence_.latest_sample - pusher_evidence_.first_critical_sample <
            std::chrono::duration<double>(WARNING_SAMPLE_PERIOD_SEC)) {
        return false;
    }

    const auto now = std::chrono::steady_clock::now();
    const double max_age_ms = sensor_fusion_contract_.max_data_age_ms;
    return isFreshSPSSensorTimestamp(pusher_evidence_.latest_sample, now, max_age_ms) &&
           isFreshSPSSensorTimestamp(current_state_.timestamp, now, max_age_ms) &&
           hasCorrectiveAoAAuthority();
}

void StandardSPS::recordPusherTimingViolation() {
    if (!isCriticalPusherCommandEligible() || stick_pusher_.active ||
        pusher_evidence_.timing_violation_reported) return;

    const double exceedance_duration_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - pusher_evidence_.first_critical_sample).count();
    if (exceedance_duration_sec <= MAX_PUSHER_ACTIVATION_SEC) return;

    pusher_evidence_.timing_violation_reported = true;
    ++pusher_timing_violations_;
    try {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
            "Stick pusher activation timing violation: critical AoA exceeded for " +
            std::to_string(exceedance_duration_sec) + " seconds, limit " +
            std::to_string(MAX_PUSHER_ACTIVATION_SEC) + " seconds, voted AoA " +
            std::to_string(pusher_evidence_.measured_aoa_deg) + " degrees, violation count " +
            std::to_string(pusher_timing_violations_) +
            "; stick pusher activation remains permitted");
    } catch (...) {
    }
}

bool StandardSPS::enforceAoAReductionRate(const AircraftState& state, ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Enforce 2°/second AoA reduction rate for stick pusher");

    if (!stick_pusher_.active) {
        return true; // No enforcement needed when pusher not active
    }

    const auto sample_time = pusher_evidence_.latest_sample;
    const double measured_aoa = pusher_evidence_.measured_aoa_deg;
    const bool valid_aoa_sample = sample_time != TimePoint{} &&
        isFreshSPSSensorTimestamp(sample_time, std::chrono::steady_clock::now(),
                                  sensor_fusion_contract_.max_data_age_ms);

    double current_reduction_rate = 0.0;
    bool measured_rate_valid = false;
    if (aoa_reduction_tracker_) {
        if (valid_aoa_sample) {
            current_reduction_rate = aoa_reduction_tracker_->achievedReductionRate();
            measured_rate_valid = aoa_reduction_tracker_->hasValidRate() &&
                aoa_reduction_tracker_->lastSampleTime() == sample_time;
        } else {
            aoa_reduction_tracker_->invalidateRate(sample_time);
        }
    }

    // Calculate required elevator deflection for target AoA reduction rate
    NormalizedElevatorCommand required_elevator = calculateElevatorForAoARate(
        measured_aoa,
        TARGET_AOA_REDUCTION_RATE,
        state);

    if (measured_rate_valid && current_reduction_rate < TARGET_AOA_REDUCTION_RATE) {
        const double normalized_rate_deficit =
            (TARGET_AOA_REDUCTION_RATE - current_reduction_rate) /
            TARGET_AOA_REDUCTION_RATE;
        const double correction_factor = std::clamp(
            1.0 + 0.5 * normalized_rate_deficit,
            1.0,
            1.5);
        required_elevator = NormalizedElevatorCommand::fromRaw(
            required_elevator.value * correction_factor);
    }

    commands.elevator = std::max(
        NormalizedElevatorCommand::fromRaw(commands.elevator).value,
        required_elevator.value);

    const bool rate_met = measured_rate_valid &&
        current_reduction_rate >= TARGET_AOA_REDUCTION_RATE;
    // Several FCC channels can request commands for one measured sample.
    if (valid_aoa_sample && aoa_reduction_tracker_ &&
        aoa_reduction_tracker_->recordElevatorCommand(commands.elevator, sample_time) &&
        measured_rate_valid && !rate_met) {
        ++aoa_rate_violations_;
    }
    return rate_met;
}

NormalizedElevatorCommand StandardSPS::calculateElevatorForAoARate(
    double current_aoa,
    double target_rate,
    const AircraftState& state) const {
    return NormalizedElevatorCommand::fromRaw(
        SimplifiedElevatorModel::calculateRequiredElevator(
            target_rate,
            state.airspeed,
            current_aoa));
}

double StandardSPS::calculateWarningLeadMargin() const {
    // The configured rate is the nominal operating bound. A higher measured rate
    // moves the visual alert earlier, and timing reserves include display and sample delay.
    const double configured_rate =
        aircraft_config_.stall_params.nominal_max_aoa_rate_deg_per_sec;
    const double effective_rate = std::max(
        configured_rate,
        std::max(0.0, observed_aoa_rate_deg_per_sec_));
    const double required_lead_time = MIN_WARNING_DURATION_SEC +
        aircraft_config_.stall_params.warning_annunciation_latency_sec +
        WARNING_SAMPLE_PERIOD_SEC;
    const double duration_based_margin = effective_rate * required_lead_time;

    return std::max(warning_margin_ * 1.5, duration_based_margin);
}

void StandardSPS::trackWarningDuration(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-2.2", "Track measured warning duration from state timestamps");

    const auto wall_time = std::chrono::steady_clock::now();
    const bool warning_active = state_ >= StallProtectionState::APPROACHING_STALL;

    if (!warning_active) {
        warning_duration_tracker_.active = false;
        warning_duration_tracker_.duration_violation_recorded = false;
        warning_duration_tracker_.accumulated_duration_sec = 0.0;
        warning_duration_tracked_ = false;
        return;
    }

    if (!warning_duration_tracker_.active) {
        warning_duration_tracker_.start_time = state.timestamp;
        warning_duration_tracker_.last_state_timestamp = state.timestamp;
        warning_duration_tracker_.last_wall_time = wall_time;
        warning_duration_tracker_.accumulated_duration_sec = 0.0;
        warning_duration_tracker_.duration_violation_recorded = false;
        warning_duration_tracker_.active = true;
        warning_start_time_ = wall_time;
        warning_duration_tracked_ = true;
    } else {
        const double source_delta = std::chrono::duration<double>(
            state.timestamp - warning_duration_tracker_.last_state_timestamp).count();
        const double wall_delta = std::chrono::duration<double>(
            wall_time - warning_duration_tracker_.last_wall_time).count();
        const bool source_time_valid = source_delta >= 0.001 && source_delta <= 1.0;
        warning_duration_tracker_.accumulated_duration_sec += source_time_valid
            ? source_delta
            : std::max(0.0, wall_delta);
        warning_duration_tracker_.last_state_timestamp = state.timestamp;
        warning_duration_tracker_.last_wall_time = wall_time;
    }

    warning_duration_tracker_.warning_level = state_;
    if (state_ == StallProtectionState::STALLED &&
        warning_duration_tracker_.accumulated_duration_sec < MIN_WARNING_DURATION_SEC &&
        !warning_duration_tracker_.duration_violation_recorded) {
        ++warning_timing_violations_;
        warning_duration_tracker_.duration_violation_recorded = true;
        std::cout << "Measured warning lead time was below the minimum: "
                  << warning_duration_tracker_.accumulated_duration_sec
                  << " seconds" << std::endl;
    }
}

bool StandardSPS::validateWarningDuration(const AircraftState& state) const {
    const bool stalled = state_ == StallProtectionState::STALLED ||
        calculateAoAMargin(state) < 0.0;
    if (!stalled) {
        return true;
    }

    return warning_duration_tracker_.active &&
        warning_duration_tracker_.accumulated_duration_sec >= MIN_WARNING_DURATION_SEC;
}

bool StandardSPS::enforceWarningTiming(const AircraftState& state) {
    const double warning_lead_margin = calculateWarningLeadMargin();
    const double current_margin = calculateAoAMargin(state);

    if (state_ < StallProtectionState::APPROACHING_STALL &&
        current_margin <= warning_lead_margin) {
        state_ = StallProtectionState::APPROACHING_STALL;
    }

    return state_ >= StallProtectionState::APPROACHING_STALL ||
        current_margin > warning_lead_margin;
}

bool StandardSPS::detectNuisanceConditions(const AircraftState& state) {
    // Check multiple indicators of potential nuisance activation
    bool nuisance_indicators = false;
    bool strong_nuisance = false;
    const double current_aoa_margin = calculateAoAMargin(state);
    
    // 1. Rapid AoA oscillations
    if (std::abs(nuisance_prevention_.filtered_aoa_rate) > NUISANCE_AOA_RATE_THRESHOLD &&
        current_aoa_margin > warning_margin_) {
        nuisance_indicators = true;
    }
    
    // 2. High turbulence level
    if (nuisance_prevention_.in_turbulence ||
        nuisance_prevention_.turbulence_level > NUISANCE_TURBULENCE_THRESHOLD) {
        nuisance_indicators = true;
        strong_nuisance = true;
    }
    
    // 3. Rapid activation/deactivation cycles
    auto current_time = std::chrono::steady_clock::now();
    double time_since_last = std::chrono::duration<double>(
        current_time - nuisance_prevention_.last_activation_time).count();

    const bool candidate_warning = current_aoa_margin < warning_margin_;
    if (time_since_last >= 5.0) {
        nuisance_prevention_.rapid_activation_count = 0;
    }

    if (candidate_warning &&
        !nuisance_prevention_.warning_candidate_active &&
        time_since_last < 5.0) {
        nuisance_prevention_.rapid_activation_count++;
        if (nuisance_prevention_.rapid_activation_count > 3) {
            nuisance_indicators = true;
            strong_nuisance = true;
        }
    }
    nuisance_prevention_.warning_candidate_active = candidate_warning;
    
    // 4. Check pitch rate vs AoA rate consistency
    if (previous_state_valid_) {
        double expected_aoa_change = calculatePitchRateContribution(state);
        double actual_aoa_rate = nuisance_prevention_.filtered_aoa_rate;
        double inconsistency = std::abs(expected_aoa_change - actual_aoa_rate);
        
        const bool measured_trend_opposes_pitch =
            (expected_aoa_change > 0.0 && actual_aoa_rate < -3.0) ||
            (expected_aoa_change < 0.0 && actual_aoa_rate > 3.0);
        if (inconsistency > 3.0 &&
            (measured_trend_opposes_pitch || expected_aoa_change < 0.0)) {
            nuisance_indicators = true;
            strong_nuisance = true;
        }
    }
    
    // Update activation confidence based on indicators
    if (nuisance_indicators) {
        // Reduce confidence when nuisance conditions detected
        nuisance_prevention_.activation_confidence *= strong_nuisance ? 0.3 : 0.9;
        nuisance_prevention_.activation_confidence = std::max(0.3, 
            nuisance_prevention_.activation_confidence);
    } else {
        // Increase confidence when conditions are stable
        nuisance_prevention_.activation_confidence *= 1.05;
        nuisance_prevention_.activation_confidence = std::min(1.0, 
            nuisance_prevention_.activation_confidence);
    }
    
    // Record activation time if transitioning to warning state
    if (state_ >= StallProtectionState::STALL_WARNING) {
        // Track activation for rapid cycling detection
        if (!warning_duration_tracker_.active) {
            nuisance_prevention_.last_activation_time = current_time;
        }
    }
    
    return nuisance_indicators;
}

void StandardSPS::updateNuisancePrevention(const AircraftState& state) {
    const auto current_time = std::chrono::steady_clock::now();

    // Restart the derivative filters across a gap in either measurement.
    if (!previous_state_valid_ ||
        !std::isfinite(state.angle_of_attack) || !std::isfinite(previous_state_.angle_of_attack) ||
        !std::isfinite(state.pitch_rate) || !std::isfinite(previous_state_.pitch_rate)) {
        // Initialize with current values
        nuisance_prevention_.filtered_aoa_rate = 0.0;
        nuisance_prevention_.filtered_pitch_rate = 0.0;
        nuisance_prevention_.turbulence_level = 0.0;
        previous_state_ = state;
        previous_update_time_ = current_time;
    observed_aoa_rate_deg_per_sec_ = std::max(
        0.0,
        std::isfinite(state.aoa_rate_deg_per_sec)
            ? static_cast<double>(state.aoa_rate_deg_per_sec)
            : 0.0);
        previous_state_valid_ = true;
        return;
    }
    
    // Calculate time delta
    const double wall_dt = std::chrono::duration<double>(
        current_time - previous_update_time_).count();
    const double source_dt = std::chrono::duration<double>(
        state.timestamp - previous_state_.timestamp).count();
    const bool source_timestamp_usable = source_dt >= 0.001 && source_dt <= 1.0;
    const double dt = source_timestamp_usable ? source_dt : wall_dt;
    const auto sample_time = source_timestamp_usable ? state.timestamp : current_time;

    if (dt < 0.001) {
        observed_aoa_rate_deg_per_sec_ = std::max(
            0.0,
            std::isfinite(state.aoa_rate_deg_per_sec)
                ? static_cast<double>(state.aoa_rate_deg_per_sec)
                : 0.0);
        previous_state_ = state;
        previous_update_time_ = current_time;
        return;
    }
    
    const bool aoa_source_changed =
        state.origin != previous_state_.origin ||
        state.sensor_status.aoa_primary_valid != previous_state_.sensor_status.aoa_primary_valid ||
        state.sensor_status.aoa_secondary_valid != previous_state_.sensor_status.aoa_secondary_valid ||
        state.sensor_status.aoa_tertiary_valid != previous_state_.sensor_status.aoa_tertiary_valid ||
        state.sensor_status.aoa_computed_valid != previous_state_.sensor_status.aoa_computed_valid;

    // A source handoff can create a step in reported AoA without aircraft motion.
    const double aoa_rate = aoa_source_changed
        ? 0.0
        : (state.angle_of_attack - previous_state_.angle_of_attack) / dt;
    const double reported_aoa_rate = std::isfinite(state.aoa_rate_deg_per_sec)
        ? static_cast<double>(state.aoa_rate_deg_per_sec)
        : 0.0;
    observed_aoa_rate_deg_per_sec_ = std::max(
        0.0,
        std::max(reported_aoa_rate, std::isfinite(aoa_rate) ? aoa_rate : 0.0));
    double pitch_rate_change = (state.pitch_rate - previous_state_.pitch_rate) / dt;
    
    const bool current_vertical_acceleration_valid =
        std::isfinite(state.vertical_acceleration) &&
        std::abs(state.vertical_acceleration) > std::numeric_limits<double>::epsilon();
    const bool previous_vertical_acceleration_valid =
        std::isfinite(previous_state_.vertical_acceleration) &&
        std::abs(previous_state_.vertical_acceleration) > std::numeric_limits<double>::epsilon();
    const double current_vertical_acceleration = current_vertical_acceleration_valid
        ? state.vertical_acceleration
        : state.nz;
    const double previous_vertical_acceleration = previous_vertical_acceleration_valid
        ? previous_state_.vertical_acceleration
        : previous_state_.nz;

    double vertical_accel_change =
        std::abs(current_vertical_acceleration - previous_vertical_acceleration);
    const double expected_current_load = std::max(0.1, std::abs(state.load_factor_g));
    const double vertical_accel_deviation = current_vertical_acceleration_valid
        ? std::abs(current_vertical_acceleration - 1.0)
        : std::abs(current_vertical_acceleration - expected_current_load);
    
    // Apply exponential filters with time constant
    double filter_alpha = 1.0 - std::exp(-dt / NUISANCE_FILTER_TIME_CONSTANT);
    
    nuisance_prevention_.filtered_aoa_rate = 
        filter_alpha * aoa_rate + (1.0 - filter_alpha) * nuisance_prevention_.filtered_aoa_rate;
    
    nuisance_prevention_.filtered_pitch_rate = 
        filter_alpha * state.pitch_rate + (1.0 - filter_alpha) * nuisance_prevention_.filtered_pitch_rate;
    
    nuisance_prevention_.turbulence_level = 
        filter_alpha * vertical_accel_change + (1.0 - filter_alpha) * nuisance_prevention_.turbulence_level;

    if (vertical_accel_deviation > 0.2) {
        nuisance_prevention_.last_turbulence_time = sample_time;
    }

    const double time_since_turbulence = std::chrono::duration<double>(
        sample_time - nuisance_prevention_.last_turbulence_time).count();
    nuisance_prevention_.in_turbulence =
        vertical_accel_deviation > 0.2 || time_since_turbulence < 0.25;
    
    // Update previous state
    previous_state_ = state;
    previous_update_time_ = current_time;
}

double StandardSPS::calculatePitchRateContribution(const AircraftState& state) const {
    // Calculate the contribution of pitch rate to AoA change
    // This accounts for the fact that pitching motion changes AoA
    
    if (state.airspeed < 50.0) {
        // At very low airspeeds, pitch rate contribution is minimal
        return 0.0;
    }
    
    // Basic relationship: AoA_rate ≈ pitch_rate - (vertical_speed_change / airspeed)
    // For immediate pitch rate effect, we use a simplified model
    double pitch_effect = state.pitch_rate;  // deg/s
    
    // Adjust for airspeed (higher airspeed = less AoA change for same pitch rate)
    double airspeed_factor = 150.0 / std::max(50.0, state.airspeed);  // Reference: 150 knots
    
    // Account for flight path angle changes
    // Simplified: assume small angles
    double flight_path_contribution = 0.0;
    if (std::abs(state.vertical_speed) > 1.0) {
        // Convert vertical speed to flight path angle rate
        double feet_per_minute_to_knots = 0.00987473;
        double vs_knots = state.vertical_speed * feet_per_minute_to_knots;
        flight_path_contribution = -vs_knots / state.airspeed * 57.3;  // Convert to deg/s
    }
    
    // Total contribution
    double total_contribution = (pitch_effect + flight_path_contribution) * airspeed_factor;
    
    // Limit to reasonable values
    return std::max(-10.0, std::min(10.0, total_contribution));
}

double StandardSPS::integratePitchRateEffect(const AircraftState& state, double base_margin) {
    // Calculate pitch rate contribution to AoA trend
    pitch_rate_contribution_ = calculatePitchRateContribution(state);
    
    // Integrate the effect over a short prediction window (1 second)
    double prediction_window = 1.0;  // seconds
    double predicted_aoa_change = pitch_rate_contribution_ * prediction_window;
    
    // Apply a decay factor to the integrated effect
    double decay_factor = 0.8;
    integrated_pitch_effect_ = decay_factor * integrated_pitch_effect_ + 
                               (1.0 - decay_factor) * predicted_aoa_change;
    
    // Adjust the margin based on pitch rate trend
    double adjusted_margin = base_margin;
    
    // If pitch rate indicates increasing AoA (nose up), reduce margin
    if (pitch_rate_contribution_ > 0.0) {
        // Scale the effect based on the magnitude
        double scale_factor = std::min(1.0, pitch_rate_contribution_ / 5.0);
        adjusted_margin -= integrated_pitch_effect_ * scale_factor;
        
        // Log significant adjustments
        if (std::abs(integrated_pitch_effect_ * scale_factor) > 1.0) {
        }
    } else if (pitch_rate_contribution_ < -1.0) {
        // Nose down motion - slightly increase margin (recovery tendency)
        double recovery_factor = std::min(0.5, -pitch_rate_contribution_ / 10.0);
        adjusted_margin += std::abs(integrated_pitch_effect_) * recovery_factor;
    }
    
    // Ensure margin doesn't go negative due to pitch effects alone
    if (base_margin > 0.0 && adjusted_margin < 0.0) {
        adjusted_margin = base_margin * 0.1;  // Maintain small positive margin
    }
    
    return adjusted_margin;
}

bool StandardSPS::detectDeepStall(const AircraftState& state) const {
    // Deep stall detection for T-tail aircraft using DeepStallThresholdSpecification
    // per DR-SP-01 requirement for configurable detection criteria
    // All threshold management consolidated through the specification class

    bool already_stalled = (state_ == StallProtectionState::STALLED ||
                           state_ == StallProtectionState::STALL_PROTECTION);

    DeepStallDetectionResult result = deep_stall_specification_->evaluateDeepStall(
        state.attitude.pitch,
        state.pitch_rate,
        state.airspeed,
        state.angle_of_attack,
        base_stall_aoa_,
        already_stalled);

    last_deep_stall_result_ = result;

    if (result.deep_stall_detected) {
        std::cout << "Deep stall detected: " << result.detection_context << std::endl;
    }

    return result.deep_stall_detected;
}

std::pair<double, double> StandardSPS::applyIceContaminationAdjustments(
    double base_stall_aoa, double base_stall_speed) const {
    
    // Ice contamination effects:
    // - Reduces stall AoA by up to 5-8 degrees
    // - Increases stall speed by up to 15-25%
    // - Reduces maximum lift coefficient
    
    double adjusted_stall_aoa = base_stall_aoa;
    double adjusted_stall_speed = base_stall_speed;
    
    if (ice_contamination_factor_ > 0.0) {
        // Linear interpolation based on contamination factor
        // Factor: 0.0 = clean, 0.5 = moderate ice, 1.0 = severe ice
        
        // AoA reduction: up to 8 degrees for severe icing
        double aoa_reduction = ice_contamination_factor_ * 8.0;
        adjusted_stall_aoa = base_stall_aoa - aoa_reduction;
        
        // Speed increase: up to 25% for severe icing
        double speed_increase_factor = 1.0 + (ice_contamination_factor_ * 0.25);
        adjusted_stall_speed = base_stall_speed * speed_increase_factor;
        
        // Store for later use
        const_cast<StandardSPS*>(this)->ice_stall_aoa_reduction_ = aoa_reduction;
        const_cast<StandardSPS*>(this)->ice_stall_speed_increase_ = (speed_increase_factor - 1.0) * 100.0;
    }
    
    return std::make_pair(adjusted_stall_aoa, adjusted_stall_speed);
}

ControlCommands StandardSPS::handleAsymmetricThrust(
    const ControlCommands& commands, const AircraftState& state) const {
    
    ControlCommands adjusted_commands = commands;
    
    if (thrust_asymmetry_factor_ > 0.0) {
        // Engine failure effects at high AoA:
        // - Reduced rudder effectiveness
        // - Increased minimum control speed (Vmca)
        // - Potential for spin entry
        
        // Calculate rudder effectiveness based on AoA
        double aoa_factor = std::min(1.0, state.angle_of_attack / base_stall_aoa_);
        double rudder_effectiveness = 1.0 - (aoa_factor * 0.5 * thrust_asymmetry_factor_);
        rudder_effectiveness = std::max(0.3, rudder_effectiveness);
        
        // Scale rudder commands
        adjusted_commands.rudder *= rudder_effectiveness;
        
        // If approaching stall with asymmetric thrust, be more aggressive with protection
        if (state_ >= StallProtectionState::STALL_WARNING) {
            // Increase minimum speed to maintain control
            // This is effectively increasing the stall margin
            const_cast<StandardSPS*>(this)->warning_margin_ = 
                warning_margin_ + (thrust_asymmetry_factor_ * 3.0);  // Up to 3 deg additional margin
            
            // Limit bank angle to prevent spin
            adjusted_commands.aileron *= (1.0 - thrust_asymmetry_factor_ * 0.5);
        }
        
        // Store rudder effectiveness for monitoring
        const_cast<StandardSPS*>(this)->rudder_effectiveness_factor_ = rudder_effectiveness;
    }
    
    return adjusted_commands;
}

void StandardSPS::updateApproachPhaseStatus(const AircraftState& state) {
    // Determine if aircraft is in approach phase based on:
    // - Altitude (below 2500 ft AGL)
    // - Flap position (approach or landing configuration)
    // - Airspeed (below 250 knots)
    // - Descent rate
    
    bool low_altitude = state.altitude < 2500.0;  // Below 2500 ft (simplified, should be AGL)
    bool flaps_extended = state.flap_position_deg > 5.0;  // Flaps beyond UP position
    bool approach_speed = state.airspeed < 250.0;
    bool descending = state.vertical_speed < -100.0;  // Descending more than 100 fpm
    
    // In approach if most criteria met
    approach_phase_active_ = (low_altitude && flaps_extended) || 
                            (flaps_extended && approach_speed && descending);
    
    if (approach_phase_active_) {
        // Apply approach-specific adjustments
        // More conservative stall protection during approach
        approach_phase_margin_factor_ = 1.3;  // 30% additional margin
    } else {
        approach_phase_margin_factor_ = 1.0;  // Normal margins
    }
}

void StandardSPS::setIceContaminationFactor(double factor) {
    std::lock_guard<std::mutex> lock(mutex_);
    ice_contamination_factor_ = std::max(0.0, std::min(1.0, factor));
    
    if (ice_contamination_factor_ > 0.0) {
        std::cout << "Ice contamination set to " << (ice_contamination_factor_ * 100.0) 
                  << "% - Stall protection adjusted" << std::endl;
    }
}

void StandardSPS::setThrustAsymmetryFactor(double factor) {
    std::lock_guard<std::mutex> lock(mutex_);
    thrust_asymmetry_factor_ = std::max(0.0, std::min(1.0, factor));
    
    if (thrust_asymmetry_factor_ > 0.0) {
        std::cout << "Thrust asymmetry set to " << (thrust_asymmetry_factor_ * 100.0) 
                  << "% - Enhanced stall protection active" << std::endl;
    }
}

StatusCode StandardSPS::initializeHardwareInterfaces() {
    AP_REQUIREMENT_TRACE("STALL-5.1", "Initialize physical stick pusher interface for hardware control");

    pilot_override_detected_ = false;
    stick_pusher_hw_.reset();
    if (!stick_shaker_controller_) {
        auto standalone_shaker = createStickShaker();
        stick_shaker_controller_ =
            std::shared_ptr<StickShaker>(std::move(standalone_shaker));
    }
    stick_shaker_controller_->setHardwareRequired(hardware_required_at_startup_);
    shaker_hardware_health_.store(static_cast<int>(ActuatorHealth::UNKNOWN));
    pusher_hardware_health_.store(static_cast<int>(ActuatorHealth::UNKNOWN));
    shaker_hardware_fault_code_.store(0U);
    pusher_hardware_fault_code_.store(0U);
    shaker_hardware_fault_latched_.store(false);
    pusher_hardware_fault_latched_.store(false);
    const int previous_shaker_failure = shaker_monitor_failure_mode_.exchange(
        static_cast<int>(SPSFailureMode::NONE));
    const int previous_pusher_failure = pusher_monitor_failure_mode_.exchange(
        static_cast<int>(SPSFailureMode::NONE));
    clearSPSFailure(static_cast<SPSFailureMode>(previous_shaker_failure));
    clearSPSFailure(static_cast<SPSFailureMode>(previous_pusher_failure));
    
    // Create stick pusher hardware interface
    ActuatorConfig pusher_config;
    pusher_config.actuator_id = "STICK_PUSHER_1";
    pusher_config.type = ActuatorType::STICK_PUSHER;
    pusher_config.bus_type = BusType::ARINC429;
    pusher_config.channel_number = 1;
    pusher_config.min_position = 0.0;
    pusher_config.max_position = 1.0;
    pusher_config.max_rate = 2.0;  // 0 to full force in 0.5 seconds
    pusher_config.max_force = 1.0;
    pusher_config.update_rate_hz = 100.0;
    pusher_config.feedback_rate_hz = 100.0;
    
    bool pusher_initialized = false;
    try {
        stick_pusher_hw_ = hardware_required_at_startup_
            ? ActuatorInterfaceFactory::createStickPusherProduction(pusher_config)
            : ActuatorInterfaceFactory::createStickPusher(pusher_config);
        if (stick_pusher_hw_) {
            const StatusCode status = stick_pusher_hw_->initialize(pusher_config);
            if (status == StatusCode::OK) {
                ForceGradient gradient;
                gradient.centering_force = 0.2;
                gradient.damping_coefficient = 0.15;
                gradient.breakout_force = 0.1;
                gradient.stall_warning_force_increase = 1.5;
                gradient.stall_buffet_amplitude = 0.2;
                gradient.stall_buffet_frequency_hz = 8.0;

                base_force_gradient_ = gradient;
                if (stick_pusher_hw_->setForceGradient(base_force_gradient_) ==
                    StatusCode::OK) {
                    stick_pusher_hw_->registerStatusCallback(
                        [this](const ActuatorStatus& status) {
                            handlePusherHardwareStatus(status);
                        });
                    pusher_initialized =
                        stick_pusher_hw_->setEnabled(true) == StatusCode::OK;
                    if (pusher_initialized) {
                        ActuatorStatus initial_status;
                        pusher_initialized =
                            stick_pusher_hw_->getStatus(initial_status) == StatusCode::OK &&
                            initial_status.health == ActuatorHealth::HEALTHY &&
                            initial_status.fault_code == 0U;
                        if (pusher_initialized) {
                            handlePusherHardwareStatus(initial_status);
                        }
                    }
                }
            }
        }
    } catch (const std::exception&) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                       "Stick pusher interface setup raised an exception");
    } catch (...) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                       "Stick pusher interface setup failed unexpectedly");
    }
    if (!pusher_initialized) {
        if (hardware_required_at_startup_) {
            reportSPSFailure(
                SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE,
                "Stick pusher hardware initialization failed.");
        }
        stick_pusher_hw_.reset();
        if (hardware_required_at_startup_) {
            AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                            "Required stick pusher hardware is unavailable");
        } else {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                           "Stick pusher hardware is unavailable. Using software simulation.");
        }
    }
    pusher_hardware_initialized_ = pusher_initialized;
    
    // Create stick shaker hardware interface
    ActuatorConfig shaker_config;
    shaker_config.actuator_id = "STICK_SHAKER_1";
    shaker_config.type = ActuatorType::STICK_SHAKER;
    shaker_config.bus_type = BusType::DISCRETE_IO;
    shaker_config.channel_number = 1;
    shaker_config.update_rate_hz = 100.0;
    
    StickShaker::DeviceState shaker_device_state =
        stick_shaker_controller_->getDeviceState();
    bool shaker_initialized = shaker_device_state.hardware_present &&
        !shaker_device_state.hardware_faulted &&
        shaker_device_state.hardware_health == ActuatorHealth::HEALTHY &&
        shaker_device_state.fault_code == 0U;
    if (!shaker_device_state.hardware_present) {
        std::unique_ptr<StickShakerInterface> shaker_hardware;
        try {
            shaker_hardware = hardware_required_at_startup_
                ? ActuatorInterfaceFactory::createStickShakerProduction(shaker_config)
                : ActuatorInterfaceFactory::createStickShaker(shaker_config);
            if (shaker_hardware &&
                shaker_hardware->initialize(shaker_config) == StatusCode::OK &&
                shaker_hardware->setVibrationPattern(5.0, 0.8, 2) == StatusCode::OK &&
                shaker_hardware->setEnabled(true) == StatusCode::OK) {
                shaker_initialized =
                    stick_shaker_controller_->installHardware(std::move(shaker_hardware)) ==
                    StatusCode::OK;
            }
        } catch (const std::exception&) {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                           "Stick shaker interface setup raised an exception");
        } catch (...) {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                           "Stick shaker interface setup failed unexpectedly");
        }
    }
    if (!shaker_initialized) {
        if (hardware_required_at_startup_) {
            stick_shaker_controller_->setHardwareHealth(ActuatorHealth::FAILED, 0xF001U);
            reportSPSFailure(
                SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE,
                "Stick shaker hardware initialization failed.");
        }
        if (hardware_required_at_startup_) {
            AP_LOG_CRITICAL(Subsystem::STALL_PROTECTION,
                            "Required stick shaker hardware is unavailable");
        } else {
            AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                           "Stick shaker hardware is unavailable. Using software simulation.");
        }
    } else {
        shaker_device_state = stick_shaker_controller_->getDeviceState();
        shaker_hardware_health_.store(static_cast<int>(shaker_device_state.hardware_health));
        shaker_hardware_fault_code_.store(shaker_device_state.fault_code);
    }

    hardware_interfaces_initialized_ = pusher_initialized && shaker_initialized;

    return pusher_initialized && shaker_initialized
        ? StatusCode::OK
        : StatusCode::ERROR_HARDWARE_FAILURE;
}

void StandardSPS::setHardwareRequiredAtStartup(bool required) {
    hardware_required_at_startup_ = required;
}

StatusCode StandardSPS::setFailureAnnunciationController(
    std::shared_ptr<SPSFailureAnnunciationController> controller) {
    if (!controller) {
        return StatusCode::INVALID_ARGUMENT;
    }

    const StatusCode initialize_status = controller->initialize();
    if (initialize_status != StatusCode::OK &&
        initialize_status != StatusCode::ALREADY_INITIALIZED) {
        return initialize_status;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (hardware_interfaces_initialized_) {
        return StatusCode::ERROR_INVALID_STATE;
    }
    failure_annunciation_controller_ = std::move(controller);
    return StatusCode::OK;
}

void StandardSPS::reportSPSFailure(SPSFailureMode mode,
                                   const std::string& detail) {
    if (!failure_annunciation_controller_) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "SPS failure detected without an annunciation controller: " + detail);
        return;
    }

    try {
        if (failure_annunciation_controller_->isFailureActive(mode)) {
            return;
        }

        const StatusCode status =
            failure_annunciation_controller_->reportFailure(mode, 1.0, detail);
        if (status == StatusCode::OK) return;
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "Failed to report SPS failure to the crew annunciation controller");
    } catch (...) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                     "SPS crew annunciation failed unexpectedly");
    }
}

void StandardSPS::clearSPSFailure(SPSFailureMode mode) {
    if (!failure_annunciation_controller_ || mode == SPSFailureMode::NONE) {
        return;
    }

    try {
        if (!failure_annunciation_controller_->isFailureActive(mode)) {
            return;
        }
        const StatusCode status = failure_annunciation_controller_->clearFailure(mode);
        if (status == StatusCode::OK || status == StatusCode::NOT_FOUND) return;
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "Failed to clear recovered SPS failure annunciation");
    } catch (...) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                       "SPS failure annunciation clear failed unexpectedly");
    }
}

void StandardSPS::notifyUpdateStatus(StatusCode status) {
    if (status == StatusCode::OK) {
        clearSPSFailure(SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE);
        return;
    }

    reportSPSFailure(
        SPSFailureMode::SPS_DEGRADED_MODE_ACTIVE,
        "SPS update is unavailable with status " +
            std::to_string(static_cast<int>(status)) + ".");
}

void StandardSPS::handleShakerHardwareStatus(const ActuatorStatus& status) {
    if (status.health == ActuatorHealth::UNKNOWN) {
        return;
    }

    shaker_hardware_health_.store(static_cast<int>(status.health));
    if (status.health == ActuatorHealth::HEALTHY && status.fault_code == 0U) {
        if (!shaker_hardware_fault_latched_.load()) {
            shaker_hardware_fault_code_.store(0U);
        }
        const int previous_mode = shaker_monitor_failure_mode_.exchange(
            static_cast<int>(SPSFailureMode::NONE));
        if (previous_mode != static_cast<int>(SPSFailureMode::NONE)) {
            clearSPSFailure(static_cast<SPSFailureMode>(previous_mode));
        }
        return;
    }

    shaker_hardware_fault_code_.store(status.fault_code);
    shaker_hardware_fault_latched_.store(true);

    SPSFailureMode mode = SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE;
    if (status.fault_code == 0x2001U) {
        mode = SPSFailureMode::STICK_SHAKER_EXCESSIVE_CURRENT;
    } else if (status.fault_code == 0x1002U ||
               status.health == ActuatorHealth::DEGRADED) {
        mode = SPSFailureMode::STICK_SHAKER_SENSOR_FAILURE;
    } else if (status.fault_code >= 0x1000U && status.fault_code <= 0x1008U) {
        mode = SPSFailureMode::STICK_SHAKER_SELF_TEST_FAILURE;
    }

    const int mode_value = static_cast<int>(mode);
    const int previous_mode = shaker_monitor_failure_mode_.exchange(mode_value);
    if (previous_mode != mode_value) {
        reportSPSFailure(
            mode,
            "Stick shaker health status " +
                std::to_string(static_cast<int>(status.health)) +
                ", hardware fault code " + std::to_string(status.fault_code) + ".");
    }
}

void StandardSPS::handlePusherHardwareStatus(const ActuatorStatus& status) {
    if (status.health == ActuatorHealth::UNKNOWN) {
        return;
    }

    pusher_hardware_health_.store(static_cast<int>(status.health));
    if (status.health == ActuatorHealth::HEALTHY && status.fault_code == 0U) {
        if (pusher_deactivation_pending_.load()) {
            return;
        }
        if (!pusher_hardware_fault_latched_.load()) {
            pusher_hardware_fault_code_.store(0U);
        }
        const int previous_mode = pusher_monitor_failure_mode_.exchange(
            static_cast<int>(SPSFailureMode::NONE));
        if (previous_mode != static_cast<int>(SPSFailureMode::NONE)) {
            clearSPSFailure(static_cast<SPSFailureMode>(previous_mode));
        }
        return;
    }

    pusher_hardware_fault_code_.store(status.fault_code);
    pusher_hardware_fault_latched_.store(true);

    SPSFailureMode mode = SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE;
    if (status.fault_code == 0x1003U || status.fault_code == 0x2006U) {
        mode = SPSFailureMode::STICK_PUSHER_SELF_TEST_FAILURE;
    } else if (status.fault_code == 0x2000U || status.fault_code == 0x2004U) {
        mode = SPSFailureMode::STICK_PUSHER_POSITION_SENSOR_FAILURE;
    }

    const int mode_value = static_cast<int>(mode);
    const int previous_mode = pusher_monitor_failure_mode_.exchange(mode_value);
    if (previous_mode != mode_value) {
        reportSPSFailure(
            mode,
            "Stick pusher health status " +
                std::to_string(static_cast<int>(status.health)) +
                ", hardware fault code " + std::to_string(status.fault_code) + ".");
    }
}

void StandardSPS::updateConfigurationData(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("STALL-5.1", "Update stall characteristics for different flap/gear configurations");
    
    // Get configuration data based on current flap position and gear state
    current_config_data_ = getStallConfigurationDataForState(
        state, aircraft_config_.stall_params);
    const bool measured_configuration_valid =
        hasValidMeasuredAircraftConfiguration(state, aircraft_config_.stall_params);
    
    // Update base stall parameters with configuration-specific values
    if (!stall_aoa_overridden_) {
        base_stall_aoa_ = current_config_data_.stall_aoa_deg;
    }
    if (!warning_margin_overridden_) {
        warning_margin_ = current_config_data_.warning_margin_deg;
    }
    if (!protection_margin_overridden_ && measured_configuration_valid) {
        protection_margin_ = current_config_data_.protection_margin_deg;
    }
    
    // Update hardware force gradient if available
    const bool force_gradient_configuration_changed =
        !force_gradient_configuration_valid_ ||
        std::abs(last_force_gradient_flap_position_ - current_config_data_.flap_position) > 1.0e-6 ||
        last_force_gradient_gear_extended_ != current_config_data_.gear_extended;

    if (measured_configuration_valid && stick_pusher_hw_ && pusher_hardware_initialized_ &&
        force_gradient_configuration_changed) {
        ForceGradient gradient = base_force_gradient_;
        
        // Apply configuration-specific force gradient multiplier
        gradient.centering_force *= current_config_data_.force_gradient_mult;
        gradient.stall_warning_force_increase *= current_config_data_.force_gradient_mult;
        
        // Increase buffet for high-drag configurations
        if (state.flap_position_deg > 25.0) {
            gradient.stall_buffet_amplitude *= 1.2;
            gradient.stall_buffet_frequency_hz = 10.0; // Higher frequency for landing config
        }
        
        stick_pusher_hw_->setForceGradient(gradient);
        last_force_gradient_flap_position_ = current_config_data_.flap_position;
        last_force_gradient_gear_extended_ = current_config_data_.gear_extended;
        force_gradient_configuration_valid_ = true;
    }
}

StallConfigurationData StandardSPS::getConfigurationStallData(
    double flap_position, bool gear_extended) const {
    return ap::getStallConfigurationData(
        flap_position,
        gear_extended,
        aircraft_config_.stall_params);
}

// ===========================================================================
// DR-SP-04: Airspeed Backup Stall Warning Implementation
// ===========================================================================

bool StandardSPS::areAllAoASensorsInvalid(const AircraftState& state) const {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Check if all AOA sensors are declared invalid");

    // Check the aggregate sensor status
    return state.sensor_status.all_aoa_invalid;
}

bool StandardSPS::hasUsableBackupAirspeed(const AircraftState& state) const {
    return state.sensor_status.any_airspeed_valid &&
           std::isfinite(state.airspeed) &&
           state.airspeed >= MIN_AIRSPEED_FOR_BACKUP_KTS;
}

void StandardSPS::updateAirspeedBackupWarning(const AircraftState& state,
                                              bool aoa_value_unavailable) {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Update airspeed backup state when AoA is unavailable");

    auto current_time = std::chrono::steady_clock::now();

    if (aoa_value_unavailable && !airspeed_backup_state_.active) {
        // Entering airspeed backup mode
        airspeed_backup_state_.active = true;
        airspeed_backup_state_.backup_mode_start_time = current_time;
        airspeed_backup_state_.time_in_backup_mode_sec = 0.0;
        airspeed_backup_state_.accumulated_deceleration = 0.0;
        airspeed_backup_state_.airspeed_history.clear();
        airspeed_backup_state_.airspeed_time_history.clear();

        std::cout << "DR-SP-04: AIRSPEED BACKUP STALL WARNING MODE ACTIVATED. No usable AoA source"
                  << std::endl;

        // Activate caution/warning via warning system
        if (warning_system_ && warnings_initialized_) {
            std::unordered_map<std::string, std::string> context;
            context["reason"] = "No usable AoA source";
            context["backup_mode"] = "airspeed_degradation";
            pending_warnings_["AOA_SENSORS_FAILED"] = std::move(context);
        }
    } else if (!aoa_value_unavailable && airspeed_backup_state_.active) {
        // Exiting airspeed backup mode - AOA sensors recovered
        double time_in_backup = std::chrono::duration<double>(
            current_time - airspeed_backup_state_.backup_mode_start_time).count();

        std::cout << "DR-SP-04: Airspeed backup mode deactivated after "
                  << time_in_backup << " seconds. AoA source recovered" << std::endl;

        airspeed_backup_state_.active = false;
        airspeed_backup_state_.warning_triggered = false;

        // Deactivate warning
        if (warning_system_ && warnings_initialized_) {
            pending_warnings_["AOA_SENSORS_FAILED"] = std::nullopt;
            pending_warnings_["AIRSPEED_BACKUP_STALL_WARNING"] = std::nullopt;
        }
    }

    // Update airspeed history and rate tracking if in backup mode
    if (airspeed_backup_state_.active) {
        if (!hasUsableBackupAirspeed(state)) {
            airspeed_backup_state_.airspeed_rate_kts_per_sec = 0.0;
            airspeed_backup_state_.filtered_airspeed_rate = 0.0;
            airspeed_backup_state_.accumulated_deceleration = 0.0;
            airspeed_backup_state_.last_airspeed_valid = false;
            airspeed_backup_state_.airspeed_history.clear();
            airspeed_backup_state_.airspeed_time_history.clear();
            return;
        }

        // Update time in backup mode
        airspeed_backup_state_.time_in_backup_mode_sec = std::chrono::duration<double>(
            current_time - airspeed_backup_state_.backup_mode_start_time).count();

        // Calculate airspeed rate
        double airspeed_rate = calculateAirspeedRate(state);
        airspeed_backup_state_.airspeed_rate_kts_per_sec = airspeed_rate;

        // Apply low-pass filter to airspeed rate
        airspeed_backup_state_.filtered_airspeed_rate =
            AIRSPEED_RATE_FILTER_ALPHA * airspeed_rate +
            (1.0 - AIRSPEED_RATE_FILTER_ALPHA) * airspeed_backup_state_.filtered_airspeed_rate;

        // Track accumulated deceleration
        if (airspeed_rate < 0.0) {
            double dt = 0.02;  // Assume 50Hz update rate
            if (airspeed_backup_state_.last_airspeed_valid) {
                dt = std::chrono::duration<double>(
                    current_time - airspeed_backup_state_.last_airspeed_sample_time).count();
            }
            airspeed_backup_state_.accumulated_deceleration += std::abs(airspeed_rate) * dt;
        }

        // Update airspeed history for trend analysis
        airspeed_backup_state_.airspeed_history.push_back(state.airspeed);
        airspeed_backup_state_.airspeed_time_history.push_back(current_time);

        // Limit history size
        while (airspeed_backup_state_.airspeed_history.size() >
               AirspeedBackupWarningState::AIRSPEED_HISTORY_SIZE) {
            airspeed_backup_state_.airspeed_history.erase(
                airspeed_backup_state_.airspeed_history.begin());
            airspeed_backup_state_.airspeed_time_history.erase(
                airspeed_backup_state_.airspeed_time_history.begin());
        }

        // Update last sample tracking
        airspeed_backup_state_.last_airspeed_kts = state.airspeed;
        airspeed_backup_state_.last_airspeed_sample_time = current_time;
        airspeed_backup_state_.last_airspeed_valid = true;
    }
}

double StandardSPS::calculateAirspeedRate(const AircraftState& state) {
    // Calculate airspeed rate of change
    if (!airspeed_backup_state_.last_airspeed_valid) {
        return 0.0;
    }

    auto current_time = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(
        current_time - airspeed_backup_state_.last_airspeed_sample_time).count();

    if (dt < 0.001) {
        return airspeed_backup_state_.airspeed_rate_kts_per_sec;  // Return previous rate
    }

    double rate = (state.airspeed - airspeed_backup_state_.last_airspeed_kts) / dt;

    // Limit to reasonable range
    return std::max(-50.0, std::min(50.0, rate));
}

double StandardSPS::estimateStallSpeedFromConfiguration(const AircraftState& state) const {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Estimate stall speed when AOA unavailable");

    if (std::isfinite(state.vstall_current) && state.vstall_current > 0.0) {
        return state.vstall_current;
    }

    double estimated_stall_speed = envelope_calculator_
        ? envelope_calculator_->calculateLimits(state).vstall_current
        : std::numeric_limits<double>::quiet_NaN();
    if (!std::isfinite(estimated_stall_speed) || estimated_stall_speed <= 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }

    if (std::isfinite(ice_contamination_factor_) && ice_contamination_factor_ > 0.0) {
        estimated_stall_speed *= 1.0 + std::min(1.0, ice_contamination_factor_) * 0.25;
    }

    return estimated_stall_speed;
}

double StandardSPS::calculateAirspeedTrend() const {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Calculate airspeed trend using linear regression");

    const auto& history = airspeed_backup_state_.airspeed_history;
    const auto& time_history = airspeed_backup_state_.airspeed_time_history;

    if (history.size() < 5) {
        return 0.0;  // Not enough data points
    }

    // Calculate linear regression slope
    size_t n = history.size();
    double sum_t = 0.0, sum_v = 0.0, sum_tv = 0.0, sum_t2 = 0.0;

    // Use time relative to first sample
    auto base_time = time_history[0];

    for (size_t i = 0; i < n; ++i) {
        double t = std::chrono::duration<double>(time_history[i] - base_time).count();
        double v = history[i];

        sum_t += t;
        sum_v += v;
        sum_tv += t * v;
        sum_t2 += t * t;
    }

    double denom = n * sum_t2 - sum_t * sum_t;
    if (std::abs(denom) < 1e-6) {
        return 0.0;  // Avoid division by zero
    }

    // Slope = (n * sum_tv - sum_t * sum_v) / (n * sum_t2 - sum_t * sum_t)
    double slope = (n * sum_tv - sum_t * sum_v) / denom;

    return slope;  // knots per second
}

bool StandardSPS::evaluateAirspeedBackupWarning(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("DR-SP-04", "Evaluate airspeed-based backup stall warning");

    if (!airspeed_backup_state_.active) {
        return false;
    }

    if (!hasUsableBackupAirspeed(state)) {
        // Cannot provide backup warning without valid airspeed
        return false;
    }

    // Estimate stall speed from configuration
    double estimated_stall_speed = estimateStallSpeedFromConfiguration(state);

    // Calculate current margins
    double airspeed_margin = state.airspeed - estimated_stall_speed;
    double airspeed_rate = airspeed_backup_state_.filtered_airspeed_rate;
    double airspeed_trend = calculateAirspeedTrend();

    // Use the AirspeedBackupStallWarningCalculator
    auto result = AirspeedBackupStallWarningCalculator::evaluate(
        state.airspeed,
        estimated_stall_speed,
        airspeed_rate,
        airspeed_trend
    );

    // Check if warning should be triggered
    bool should_warn = result.warning_active;

    // Additional check: rapid sustained deceleration
    if (!should_warn && airspeed_backup_state_.accumulated_deceleration > 10.0 &&
        airspeed_rate < AIRSPEED_DECEL_WARNING_THRESHOLD_KTS_PER_SEC) {
        should_warn = true;
        result.trigger_reason = "Sustained rapid deceleration";
    }

    // Handle warning state transitions
    if (should_warn && !airspeed_backup_state_.warning_triggered) {
        // Trigger warning
        airspeed_backup_state_.warning_triggered = true;

        std::cout << "DR-SP-04: AIRSPEED BACKUP STALL WARNING TRIGGERED" << std::endl;
        std::cout << "  Reason: " << result.trigger_reason << std::endl;
        std::cout << "  Airspeed: " << state.airspeed << " kts" << std::endl;
        std::cout << "  Est. stall speed: " << estimated_stall_speed << " kts" << std::endl;
        std::cout << "  Margin: " << result.estimated_margin_kts << " kts" << std::endl;
        std::cout << "  Airspeed rate: " << airspeed_rate << " kts/s" << std::endl;
        std::cout << "  Time to stall: " << result.time_to_estimated_stall << " sec" << std::endl;
        std::cout << "  Confidence: " << (result.confidence * 100.0) << "%" << std::endl;

        // Activate warning via warning system
        if (warning_system_ && warnings_initialized_) {
            std::unordered_map<std::string, std::string> context;
            context["trigger_reason"] = result.trigger_reason;
            context["airspeed"] = std::to_string(state.airspeed);
            context["estimated_stall_speed"] = std::to_string(estimated_stall_speed);
            context["margin_kts"] = std::to_string(result.estimated_margin_kts);
            context["time_to_stall"] = std::to_string(result.time_to_estimated_stall);
            context["confidence"] = std::to_string(result.confidence);
            pending_warnings_["AIRSPEED_BACKUP_STALL_WARNING"] = std::move(context);
        }

        // Also activate stick shaker if margin is critical
        if (result.estimated_margin_kts < AirspeedBackupStallWarningCalculator::MARGIN_CRITICAL_THRESHOLD_KTS) {
            const StatusCode activation_status = activateStickShaker(
                state, 0.8 * result.confidence, estimated_stall_speed);
            if (activation_status != StatusCode::OK) {
                AP_LOG_ERROR(Subsystem::STALL_PROTECTION,
                             "Airspeed backup shaker activation command failed");
            }
        }

    } else if (!should_warn && airspeed_backup_state_.warning_triggered) {
        // Clear warning
        airspeed_backup_state_.warning_triggered = false;

        std::cout << "DR-SP-04: Airspeed backup stall warning cleared" << std::endl;

        if (warning_system_ && warnings_initialized_) {
            pending_warnings_["AIRSPEED_BACKUP_STALL_WARNING"] = std::nullopt;
        }
    }

    return should_warn;
}

// ===========================================================================
// AirspeedBackupStallWarningCalculator Implementation
// ===========================================================================

AirspeedBackupStallWarningCalculator::WarningResult
AirspeedBackupStallWarningCalculator::evaluate(
    double current_airspeed,
    double estimated_stall_speed,
    double airspeed_rate,
    double airspeed_trend) {

    WarningResult result;
    result.airspeed_rate = airspeed_rate;
    result.estimated_margin_kts = current_airspeed - estimated_stall_speed;

    // Calculate time to stall based on current rate
    if (airspeed_rate < -0.5) {
        // Decelerating - estimate time to stall
        result.time_to_estimated_stall = result.estimated_margin_kts / std::abs(airspeed_rate);
    } else if (airspeed_rate > 0.5) {
        // Accelerating - no imminent stall
        result.time_to_estimated_stall = std::numeric_limits<double>::max();
    } else {
        // Nearly constant speed - check margin only
        result.time_to_estimated_stall = std::numeric_limits<double>::max();
    }

    // Evaluate warning conditions
    bool margin_warning = result.estimated_margin_kts < MARGIN_WARNING_THRESHOLD_KTS;
    bool margin_critical = result.estimated_margin_kts < MARGIN_CRITICAL_THRESHOLD_KTS;
    bool decel_warning = airspeed_rate < DECEL_WARNING_THRESHOLD_KTS_S;
    bool decel_critical = airspeed_rate < DECEL_CRITICAL_THRESHOLD_KTS_S;
    bool time_warning = result.time_to_estimated_stall < TIME_TO_STALL_WARNING_SEC;
    bool time_critical = result.time_to_estimated_stall < TIME_TO_STALL_CRITICAL_SEC;

    // Trend-based warning
    bool trend_warning = airspeed_trend < DECEL_WARNING_THRESHOLD_KTS_S;

    // Calculate confidence based on multiple indicators
    int warning_indicators = 0;
    if (margin_warning) warning_indicators++;
    if (decel_warning) warning_indicators++;
    if (time_warning) warning_indicators++;
    if (trend_warning) warning_indicators++;

    // Warning is active if any critical condition or multiple warning conditions
    if (margin_critical || decel_critical || time_critical) {
        result.warning_active = true;
        result.confidence = 0.9;

        if (margin_critical) {
            result.trigger_reason = "Critical margin to stall speed";
        } else if (decel_critical) {
            result.trigger_reason = "Critical deceleration rate";
        } else {
            result.trigger_reason = "Critical time to stall";
        }
    } else if (warning_indicators >= 2) {
        result.warning_active = true;
        result.confidence = 0.5 + 0.1 * warning_indicators;

        if (margin_warning && time_warning) {
            result.trigger_reason = "Low margin with rapid approach to stall";
        } else if (margin_warning && decel_warning) {
            result.trigger_reason = "Low margin with deceleration";
        } else if (decel_warning && time_warning) {
            result.trigger_reason = "Deceleration approaching stall speed";
        } else {
            result.trigger_reason = "Multiple stall approach indicators";
        }
    } else {
        result.warning_active = false;
        result.confidence = 0.0;
    }

    return result;
}

double AirspeedBackupStallWarningCalculator::estimateStallSpeed(
    double weight_kg,
    double flap_position_deg,
    bool gear_extended,
    double altitude_ft,
    double clean_stall_speed_kts) {

    // Apply flap correction (stall speed decreases with flaps)
    double flap_factor = 1.0;
    if (flap_position_deg > 0.0) {
        // Approximate reduction: 1% per degree of flap (up to 30%)
        flap_factor = 1.0 - std::min(0.30, flap_position_deg * 0.01);
    }

    // Apply gear correction (slight increase with gear down due to drag)
    double gear_factor = gear_extended ? 1.02 : 1.0;

    // Apply altitude correction (TAS for same IAS increases with altitude)
    double altitude_factor = 1.0;
    if (altitude_ft > 0.0) {
        // Simplified: about 2% per 1000 ft
        altitude_factor = 1.0 + (altitude_ft / 1000.0) * 0.02;
    }

    return clean_stall_speed_kts * flap_factor * gear_factor * altitude_factor;
}

// ===========================================================================
// FR-SP-03: Independent Pitch Rate Trend Monitoring Implementation
// ===========================================================================

void StandardSPS::updatePitchRateTrendMonitor(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("FR-SP-03", "Update independent pitch rate trend monitoring");

    auto current_time = std::chrono::steady_clock::now();

    const bool stale_publication = state.origin == SensorDataOrigin::FUSED_STATE_ESTIMATE &&
        (state.timestamp == TimePoint{} ||
         !isFreshSPSSensorTimestamp(state.timestamp, current_time,
                                    sensor_fusion_contract_.max_data_age_ms));
    if (stale_publication || !std::isfinite(state.pitch_rate)) {
        const bool warning_was_active = pitch_rate_trend_monitor_.trend_warning_active;
        pitch_rate_trend_monitor_.pitch_rate_history.clear();
        pitch_rate_trend_monitor_.pitch_rate_times.clear();
        pitch_rate_trend_monitor_.pitch_rate_trend = 0.0;
        pitch_rate_trend_monitor_.sustained_pitch_rate = 0.0;
        pitch_rate_trend_monitor_.peak_pitch_rate = 0.0;
        pitch_rate_trend_monitor_.pitch_rate_integral = 0.0;
        pitch_rate_trend_monitor_.trend_warning_active = false;
        pitch_rate_trend_monitor_.sustained_rate_warning = false;
        pitch_rate_trend_monitor_.acceleration_warning = false;
        pitch_rate_trend_monitor_.warning_duration_sec = 0.0;
        if (warning_was_active && warning_system_ && warnings_initialized_) {
            pending_warnings_["PITCH_RATE_TREND_WARNING"] = std::nullopt;
        }
        return;
    }

    // Add current pitch rate to history
    pitch_rate_trend_monitor_.pitch_rate_history.push_back(state.pitch_rate);
    pitch_rate_trend_monitor_.pitch_rate_times.push_back(current_time);

    // Maintain history size
    while (pitch_rate_trend_monitor_.pitch_rate_history.size() >
           PitchRateTrendMonitor::PITCH_RATE_HISTORY_SIZE) {
        pitch_rate_trend_monitor_.pitch_rate_history.erase(
            pitch_rate_trend_monitor_.pitch_rate_history.begin());
        pitch_rate_trend_monitor_.pitch_rate_times.erase(
            pitch_rate_trend_monitor_.pitch_rate_times.begin());
    }

    // Need minimum samples for trend analysis
    if (pitch_rate_trend_monitor_.pitch_rate_history.size() < 3) {
        return;
    }

    // Calculate filtered sustained pitch rate using exponential moving average
    constexpr double alpha = 0.3;  // Filter coefficient
    pitch_rate_trend_monitor_.sustained_pitch_rate =
        alpha * state.pitch_rate +
        (1.0 - alpha) * pitch_rate_trend_monitor_.sustained_pitch_rate;

    // Track peak pitch rate in the window
    pitch_rate_trend_monitor_.peak_pitch_rate = 0.0;
    for (const auto& rate : pitch_rate_trend_monitor_.pitch_rate_history) {
        if (rate > pitch_rate_trend_monitor_.peak_pitch_rate) {
            pitch_rate_trend_monitor_.peak_pitch_rate = rate;
        }
    }

    // Calculate pitch rate trend (pitch acceleration) using linear regression
    pitch_rate_trend_monitor_.pitch_rate_trend = calculatePitchAcceleration(state);

    // Calculate integrated pitch rate (area under curve)
    pitch_rate_trend_monitor_.pitch_rate_integral = 0.0;
    for (size_t i = 1; i < pitch_rate_trend_monitor_.pitch_rate_history.size(); ++i) {
        double dt = std::chrono::duration<double>(
            pitch_rate_trend_monitor_.pitch_rate_times[i] -
            pitch_rate_trend_monitor_.pitch_rate_times[i - 1]).count();
        double avg_rate = (pitch_rate_trend_monitor_.pitch_rate_history[i] +
                          pitch_rate_trend_monitor_.pitch_rate_history[i - 1]) / 2.0;
        pitch_rate_trend_monitor_.pitch_rate_integral += avg_rate * dt;
    }

    // Detect sustained high pitch rate
    bool previously_sustained = pitch_rate_trend_monitor_.sustained_rate_warning;
    pitch_rate_trend_monitor_.sustained_rate_warning = isSustainedHighPitchRate();

    // Detect rapid pitch acceleration
    pitch_rate_trend_monitor_.acceleration_warning =
        pitch_rate_trend_monitor_.pitch_rate_trend >
        pitch_rate_trend_monitor_.acceleration_threshold;

    // Determine overall trend warning
    bool new_trend_warning = detectPitchRateTrendWarning(state);

    // Handle warning state transitions
    if (new_trend_warning && !pitch_rate_trend_monitor_.trend_warning_active) {
        // Warning becoming active
        pitch_rate_trend_monitor_.trend_warning_active = true;
        pitch_rate_trend_monitor_.warning_start_time = current_time;
        pitch_rate_trend_monitor_.warning_duration_sec = 0.0;

        std::string reason;
        if (pitch_rate_trend_monitor_.sustained_rate_warning) {
            reason = "Sustained high nose-up pitch rate";
        } else if (pitch_rate_trend_monitor_.acceleration_warning) {
            reason = "Rapid pitch acceleration";
        } else {
            reason = "Pitch rate trend indicates approach to stall";
        }

        std::cout << "FR-SP-03: PITCH RATE TREND WARNING TRIGGERED" << std::endl;
        std::cout << "  Reason: " << reason << std::endl;
        std::cout << "  Sustained pitch rate: " << pitch_rate_trend_monitor_.sustained_pitch_rate
                  << " deg/s" << std::endl;
        std::cout << "  Pitch acceleration: " << pitch_rate_trend_monitor_.pitch_rate_trend
                  << " deg/s^2" << std::endl;
        std::cout << "  Peak pitch rate: " << pitch_rate_trend_monitor_.peak_pitch_rate
                  << " deg/s" << std::endl;

        // Activate warning via warning system if available
        if (warning_system_ && warnings_initialized_) {
            std::unordered_map<std::string, std::string> context;
            context["reason"] = reason;
            context["sustained_pitch_rate"] =
                std::to_string(pitch_rate_trend_monitor_.sustained_pitch_rate);
            context["pitch_acceleration"] =
                std::to_string(pitch_rate_trend_monitor_.pitch_rate_trend);
            context["peak_pitch_rate"] =
                std::to_string(pitch_rate_trend_monitor_.peak_pitch_rate);
            pending_warnings_["PITCH_RATE_TREND_WARNING"] = std::move(context);
        }

    } else if (!new_trend_warning && pitch_rate_trend_monitor_.trend_warning_active) {
        // Warning cleared
        pitch_rate_trend_monitor_.trend_warning_active = false;

        double warning_duration = std::chrono::duration<double>(
            current_time - pitch_rate_trend_monitor_.warning_start_time).count();

        std::cout << "FR-SP-03: Pitch rate trend warning cleared after "
                  << warning_duration << " seconds" << std::endl;

        if (warning_system_ && warnings_initialized_) {
            pending_warnings_["PITCH_RATE_TREND_WARNING"] = std::nullopt;
        }
    }

    // Update warning duration if active
    if (pitch_rate_trend_monitor_.trend_warning_active) {
        pitch_rate_trend_monitor_.warning_duration_sec = std::chrono::duration<double>(
            current_time - pitch_rate_trend_monitor_.warning_start_time).count();
    }
}

bool StandardSPS::detectPitchRateTrendWarning(const AircraftState& state) const {
    AP_REQUIREMENT_TRACE("FR-SP-03", "Detect approach to stall based on pitch rate trends");

    // Skip detection at very low airspeeds where pitch rate is less relevant
    if (state.airspeed < 60.0) {
        return false;
    }

    // Check multiple criteria for pitch rate trend warning

    // Criterion 1: Sustained high positive pitch rate
    // This indicates aggressive pull-up that could lead to stall
    bool sustained_warning = pitch_rate_trend_monitor_.sustained_rate_warning;

    // Criterion 2: Rapid pitch acceleration (increasing pitch rate)
    // This indicates rapidly worsening situation
    bool acceleration_warning = pitch_rate_trend_monitor_.acceleration_warning;

    // Criterion 3: High integrated pitch effect
    // This indicates cumulative nose-up trend over time window
    bool integrated_warning =
        pitch_rate_trend_monitor_.pitch_rate_integral >
        (pitch_rate_trend_monitor_.trend_window_sec *
         pitch_rate_trend_monitor_.sustained_rate_threshold * 0.7);

    // Criterion 4: Peak pitch rate combined with current rate
    // Detects situation where pilot is in aggressive pull-up maneuver
    bool peak_rate_warning =
        pitch_rate_trend_monitor_.peak_pitch_rate >
        (pitch_rate_trend_monitor_.sustained_rate_threshold * 1.5) &&
        pitch_rate_trend_monitor_.sustained_pitch_rate >
        (pitch_rate_trend_monitor_.sustained_rate_threshold * 0.5);

    // Criterion 5: Low airspeed combined with any pitch-up
    // More conservative at lower speeds
    bool low_speed_pitch_warning = false;
    if (state.airspeed < 120.0 && filtered_aoa_margin_ < warning_margin_ * 2.0) {
        // At low speeds and moderate AoA, be more sensitive to pitch-up
        low_speed_pitch_warning =
            pitch_rate_trend_monitor_.sustained_pitch_rate >
            (pitch_rate_trend_monitor_.sustained_rate_threshold * 0.5);
    }

    // Trigger warning if primary criteria met or combination of secondary criteria
    bool warning_triggered = false;

    // Primary triggers (any single condition)
    if (sustained_warning && acceleration_warning) {
        // Both sustained rate AND acceleration: definite warning
        warning_triggered = true;
    } else if (acceleration_warning &&
               state.pitch_rate > pitch_rate_trend_monitor_.sustained_rate_threshold &&
               pitch_rate_trend_monitor_.pitch_rate_trend >
               pitch_rate_trend_monitor_.acceleration_threshold * 1.5) {
        // Very rapid acceleration alone
        warning_triggered = true;
    } else if (sustained_warning && integrated_warning) {
        // Sustained high rate with significant integral
        warning_triggered = true;
    } else if (sustained_warning) {
        warning_triggered = true;
    }

    // Secondary triggers (combinations)
    int warning_count = 0;
    if (sustained_warning) warning_count++;
    if (acceleration_warning &&
        state.pitch_rate > pitch_rate_trend_monitor_.sustained_rate_threshold) {
        warning_count++;
    }
    if (integrated_warning) warning_count++;
    if (peak_rate_warning) warning_count++;
    if (low_speed_pitch_warning) warning_count++;

    if (warning_count >= 3) {
        warning_triggered = true;
    }

    return warning_triggered;
}

double StandardSPS::calculatePitchAcceleration(const AircraftState& state) const {
    const auto& history = pitch_rate_trend_monitor_.pitch_rate_history;
    const auto& time_history = pitch_rate_trend_monitor_.pitch_rate_times;

    if (history.size() < 3) {
        return 0.0;
    }

    // Use linear regression to find pitch rate trend (acceleration)
    size_t n = history.size();
    double sum_t = 0.0, sum_r = 0.0, sum_tr = 0.0, sum_t2 = 0.0;

    auto base_time = time_history[0];
    for (size_t i = 0; i < n; ++i) {
        double t = std::chrono::duration<double>(time_history[i] - base_time).count();
        double r = history[i];

        sum_t += t;
        sum_r += r;
        sum_tr += t * r;
        sum_t2 += t * t;
    }

    double denom = n * sum_t2 - sum_t * sum_t;
    if (std::abs(denom) < 1e-6) {
        return 0.0;
    }

    // Slope = pitch acceleration in deg/s^2
    double slope = (n * sum_tr - sum_t * sum_r) / denom;
    return slope;
}

bool StandardSPS::isSustainedHighPitchRate() const {
    const auto& history = pitch_rate_trend_monitor_.pitch_rate_history;
    const auto& time_history = pitch_rate_trend_monitor_.pitch_rate_times;

    if (history.size() < 5) {
        return false;
    }

    // Check how long pitch rate has been above threshold
    double sustained_duration = 0.0;
    double threshold = pitch_rate_trend_monitor_.sustained_rate_threshold;

    for (size_t i = 1; i < history.size(); ++i) {
        if (history[i] > threshold && history[i - 1] > threshold) {
            double dt = std::chrono::duration<double>(
                time_history[i] - time_history[i - 1]).count();
            sustained_duration += dt;
        } else {
            // Reset if we drop below threshold
            sustained_duration = 0.0;
        }
    }

    return sustained_duration >= pitch_rate_trend_monitor_.sustained_duration_threshold;
}

StallProtectionState StandardSPS::getPitchRateTrendSeverity() const {
    if (!pitch_rate_trend_monitor_.trend_warning_active) {
        return StallProtectionState::NORMAL;
    }

    // Determine severity based on pitch rate magnitude and acceleration
    double sustained_rate = pitch_rate_trend_monitor_.sustained_pitch_rate;
    double acceleration = pitch_rate_trend_monitor_.pitch_rate_trend;
    double threshold = pitch_rate_trend_monitor_.sustained_rate_threshold;
    double accel_threshold = pitch_rate_trend_monitor_.acceleration_threshold;

    // Critical: Very high sustained rate or rapid acceleration
    if (sustained_rate > threshold * 2.0 ||
        acceleration > accel_threshold * 2.0) {
        return StallProtectionState::STALL_WARNING;
    }

    // Warning: High sustained rate or significant acceleration
    if (sustained_rate > threshold * 1.5 ||
        acceleration > accel_threshold * 1.5) {
        return StallProtectionState::APPROACHING_STALL;
    }

    // Early warning: Above threshold
    return StallProtectionState::APPROACHING_STALL;
}

bool StandardSPS::isPitchRateTrendWarningActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_rate_trend_monitor_.trend_warning_active;
}

double StandardSPS::getSustainedPitchRate() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_rate_trend_monitor_.sustained_pitch_rate;
}

double StandardSPS::getPitchAcceleration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pitch_rate_trend_monitor_.pitch_rate_trend;
}

void StandardSPS::configurePitchRateTrendThresholds(double sustained_rate_threshold,
                                                     double acceleration_threshold,
                                                     double sustained_duration_sec) {
    std::lock_guard<std::mutex> lock(mutex_);

    pitch_rate_trend_monitor_.sustained_rate_threshold =
        std::max(1.0, std::min(10.0, sustained_rate_threshold));
    pitch_rate_trend_monitor_.acceleration_threshold =
        std::max(0.5, std::min(10.0, acceleration_threshold));
    pitch_rate_trend_monitor_.sustained_duration_threshold =
        std::max(0.5, std::min(5.0, sustained_duration_sec));

    std::cout << "FR-SP-03: Pitch rate trend thresholds configured:" << std::endl;
    std::cout << "  Sustained rate threshold: "
              << pitch_rate_trend_monitor_.sustained_rate_threshold << " deg/s" << std::endl;
    std::cout << "  Acceleration threshold: "
              << pitch_rate_trend_monitor_.acceleration_threshold << " deg/s^2" << std::endl;
    std::cout << "  Sustained duration: "
              << pitch_rate_trend_monitor_.sustained_duration_threshold << " s" << std::endl;
}

// SR-SP-05: AoA Sensor Voting Implementation

AoASensorVotingResult StandardSPS::performAoASensorVoting(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("SR-SP-05", "Perform AoA sensor voting for redundant sensing");

    auto voting_start = std::chrono::steady_clock::now();
    AoASensorVotingResult result;
    result.voting_time = voting_start;

    auto measurements = buildAoASensorMeasurements(state);

    // Count valid sensors
    result.valid_sensor_count = 0;
    for (const auto& m : measurements) {
        if (m.is_valid && m.health != SensorHealth::FAILED) {
            result.valid_sensor_count++;
        }
    }

    if (result.valid_sensor_count == 0) {
        result.voting_valid = false;
        result.degraded_mode = true;
        result.confidence = 0.0;
        result.fault_description = "Insufficient valid AoA sensors for voting";

        auto voting_end = std::chrono::steady_clock::now();
        result.voting_duration_us = std::chrono::duration<double, std::micro>(
            voting_end - voting_start).count();

        return result;
    }

    result.sensors_in_agreement = validateAoASensorCrossCheck(measurements, result);
    if (!result.sensors_in_agreement) {
        result.fault_detected = true;
        result.fault_description = "AoA sensor disagreement detected: " +
                                    std::to_string(result.max_disagreement_deg) + " deg";
    }

    // Keep the physical slot mapping in the result and vote only on the agreeing set.
    const std::array<bool, 3> contributors = {
        result.primary_contributed, result.secondary_contributed, result.tertiary_contributed};
    for (size_t index = measurements.size(); index > 0; --index) {
        if (!contributors[index - 1]) {
            measurements.erase(measurements.begin() + (index - 1));
        }
    }

    const int required = sensor_fusion_interface_active_
        ? std::max(aoa_voting_config_.min_sensors_required,
                   sensor_fusion_contract_.min_aoa_sensors_required)
        : aoa_voting_config_.min_sensors_required;
    if (result.agreeing_sensor_count >= required) {
        const bool near_stall = isNearStallCondition(state);
        SensorVotingAlgorithms::VotingResult voting_result;
        if (near_stall && aoa_voting_config_.use_conservative_near_stall) {
            voting_result = SpecializedSensorVoting::aoaVoting(measurements, true);
        } else if (aoa_sensor_voter_ && measurements.size() >= 3) {
            voting_result = aoa_sensor_voter_->medianSelectVoting(measurements);
        } else if (aoa_sensor_voter_ && measurements.size() == 2) {
            voting_result = aoa_sensor_voter_->adaptiveVoting(
                measurements, RedundancyLevel::DUPLEX,
                aoa_voting_config_.disagreement_threshold_deg);
        } else if (aoa_sensor_voter_) {
            voting_result = aoa_sensor_voter_->adaptiveVoting(
                measurements, RedundancyLevel::SIMPLEX,
                aoa_voting_config_.disagreement_threshold_deg);
        } else {
            voting_result = SpecializedSensorVoting::aoaVoting(measurements, false);
        }
        result.voted_aoa_deg = voting_result.voted_value;
        result.confidence = voting_result.confidence;
        result.algorithm_used = voting_result.algorithm_used;
        result.voting_valid = std::isfinite(result.voted_aoa_deg) &&
            result.voted_aoa_deg >= -20.0 && result.voted_aoa_deg <= 40.0 &&
            result.confidence >= 0.5 && !voting_result.unresolved_disagreement;
    } else {
        if (measurements.size() == 1) {
            result.voted_aoa_deg = measurements.front().value;
            result.confidence = 0.5;
        } else {
            result.voted_aoa_deg = std::numeric_limits<double>::quiet_NaN();
        }
        result.voting_valid = false;
        if (result.fault_description.empty()) {
            result.fault_description = "No unique agreeing AoA sensor set meets the configured quorum";
        }
    }
    result.degraded_mode = result.agreeing_sensor_count < 3 || !result.voting_valid;

    auto voting_end = std::chrono::steady_clock::now();
    result.voting_duration_us = std::chrono::duration<double, std::micro>(
        voting_end - voting_start).count();

    return result;
}

bool StandardSPS::validateAoASensorCrossCheck(
    const std::vector<SensorMeasurement>& measurements, AoASensorVotingResult& result) const {
    AP_REQUIREMENT_TRACE("SR-SIF-06", "Validate independent AoA measurements");
    const auto usable = [&](size_t index) {
        return measurements[index].is_valid && measurements[index].health != SensorHealth::FAILED;
    };
    size_t agreeing_pairs = 0;
    size_t first = 0;
    size_t second = 0;
    for (size_t i = 0; i < measurements.size(); ++i) {
        if (!usable(i)) continue;
        for (size_t j = i + 1; j < measurements.size(); ++j) {
            if (!usable(j)) continue;
            const double spread = std::abs(measurements[i].value - measurements[j].value);
            result.max_disagreement_deg = std::max(result.max_disagreement_deg, spread);
            if (spread <= aoa_voting_config_.disagreement_threshold_deg) {
                ++agreeing_pairs;
                first = i;
                second = j;
            }
        }
    }

    // With up to three probes, two overlapping pairs cannot identify an outlier.
    const bool all_agree =
        result.max_disagreement_deg <= aoa_voting_config_.disagreement_threshold_deg;
    if (!all_agree && agreeing_pairs != 1) return false;

    std::array<bool, 3> contributed{};
    for (size_t i = 0; i < measurements.size(); ++i) {
        if (!usable(i)) continue;
        if (!all_agree && i != first && i != second) {
            result.rejected_sensor = measurements[i].sensor_id;
            continue;
        }
        contributed[i] = true;
        if (result.agreeing_sensor_count == 0 ||
            measurements[i].value < result.minimum_agreeing_aoa_deg) {
            result.minimum_agreeing_aoa_deg = measurements[i].value;
        }
        ++result.agreeing_sensor_count;
    }
    result.primary_contributed = contributed[0];
    result.secondary_contributed = contributed[1];
    result.tertiary_contributed = contributed[2];
    return all_agree;
}

std::vector<SensorMeasurement> StandardSPS::buildAoASensorMeasurements(
    const AircraftState& state) const {

    std::vector<SensorMeasurement> measurements;
    measurements.reserve(3);
    const auto& ss = state.sensor_status;
    auto now = std::chrono::steady_clock::now();
    const bool primary_valid = ss.aoa_primary_valid && ss.aoa_primary_reading_available &&
        std::isfinite(ss.aoa_primary_deg) && ss.aoa_primary_deg >= -20.0 &&
        ss.aoa_primary_deg <= 40.0 &&
        clampSensorQuality(ss.aoa_primary_quality) > 0.0 &&
        isFreshSPSSensorTimestamp(ss.aoa_primary_timestamp, now,
                                  sensor_fusion_contract_.max_data_age_ms);
    const bool secondary_valid = ss.aoa_secondary_valid && ss.aoa_secondary_reading_available &&
        std::isfinite(ss.aoa_secondary_deg) && ss.aoa_secondary_deg >= -20.0 &&
        ss.aoa_secondary_deg <= 40.0 &&
        clampSensorQuality(ss.aoa_secondary_quality) > 0.0 &&
        isFreshSPSSensorTimestamp(ss.aoa_secondary_timestamp, now,
                                  sensor_fusion_contract_.max_data_age_ms);
    const bool tertiary_valid = ss.aoa_tertiary_valid && ss.aoa_tertiary_reading_available &&
        std::isfinite(ss.aoa_tertiary_deg) && ss.aoa_tertiary_deg >= -20.0 &&
        ss.aoa_tertiary_deg <= 40.0 &&
        clampSensorQuality(ss.aoa_tertiary_quality) > 0.0 &&
        isFreshSPSSensorTimestamp(ss.aoa_tertiary_timestamp, now,
                                  sensor_fusion_contract_.max_data_age_ms);

    const std::string primary_id = aoaSensorIdentity(ss.aoa_primary_sensor_id);
    const std::string secondary_id = aoaSensorIdentity(ss.aoa_secondary_sensor_id);
    const std::string tertiary_id = aoaSensorIdentity(ss.aoa_tertiary_sensor_id);
    const bool has_identified_valid_sensor =
        (primary_valid && !ss.aoa_primary_sensor_id.empty()) ||
        (secondary_valid && !ss.aoa_secondary_sensor_id.empty()) ||
        (tertiary_valid && !ss.aoa_tertiary_sensor_id.empty());
    std::vector<std::string> used_sensor_ids;
    bool unknown_sensor_used = false;
    const auto unique_sensor_is_valid = [&](bool channel_valid,
                                            const std::string& sensor_id) {
        if (!channel_valid) {
            return false;
        }
        if (sensor_id.empty()) {
            if (has_identified_valid_sensor || unknown_sensor_used ||
                !used_sensor_ids.empty()) {
                return false;
            }
            unknown_sensor_used = true;
            return true;
        }
        if (unknown_sensor_used ||
            std::find(used_sensor_ids.begin(), used_sensor_ids.end(), sensor_id) !=
                used_sensor_ids.end()) {
            return false;
        }
        used_sensor_ids.push_back(sensor_id);
        return true;
    };

    // Primary AoA sensor
    SensorMeasurement primary;
    primary.sensor_id = primary_id;
    primary.value = ss.aoa_primary_deg;
    primary.uncertainty = 0.5;  // Typical uncertainty +/- 0.5 deg
    primary.health = primary_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
    primary.timestamp = ss.aoa_primary_timestamp == TimePoint{}
        ? now : ss.aoa_primary_timestamp;
    primary.quality_factor = ss.aoa_primary_quality;
    primary.is_valid = unique_sensor_is_valid(primary_valid,
                                              ss.aoa_primary_sensor_id);
    measurements.push_back(primary);

    // Secondary AoA sensor
    SensorMeasurement secondary;
    secondary.sensor_id = secondary_id;
    secondary.value = ss.aoa_secondary_deg;
    secondary.uncertainty = 0.5;
    secondary.health = secondary_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
    secondary.timestamp = ss.aoa_secondary_timestamp == TimePoint{}
        ? now : ss.aoa_secondary_timestamp;
    secondary.quality_factor = ss.aoa_secondary_quality;
    secondary.is_valid = unique_sensor_is_valid(secondary_valid,
                                                ss.aoa_secondary_sensor_id);
    measurements.push_back(secondary);

    // Tertiary AoA sensor (if installed)
    if (tertiary_valid || ss.aoa_tertiary_quality > 0.0) {
        SensorMeasurement tertiary;
        tertiary.sensor_id = tertiary_id;
        tertiary.value = ss.aoa_tertiary_deg;
        tertiary.uncertainty = 0.5;
        tertiary.health = tertiary_valid ? SensorHealth::HEALTHY : SensorHealth::FAILED;
        tertiary.timestamp = ss.aoa_tertiary_timestamp == TimePoint{}
            ? now : ss.aoa_tertiary_timestamp;
        tertiary.quality_factor = ss.aoa_tertiary_quality;
        tertiary.is_valid = unique_sensor_is_valid(tertiary_valid,
                                                   ss.aoa_tertiary_sensor_id);
        measurements.push_back(tertiary);
    }

    return measurements;
}

void StandardSPS::handleAoASensorDisagreement(const AoASensorVotingResult& result,
                                               const AircraftState& state) {
    AP_REQUIREMENT_TRACE("SR-SIF-07", "Handle AoA sensor disagreement detection");

    // Log the disagreement for maintenance and analysis
    std::cout << "WARNING: AoA sensor disagreement detected" << std::endl;
    std::cout << "  Max disagreement: " << result.max_disagreement_deg << " deg" << std::endl;
    std::cout << "  Rejected sensor: " << result.rejected_sensor << std::endl;
    std::cout << "  Voted AoA: " << result.voted_aoa_deg << " deg" << std::endl;
    std::cout << "  Confidence: " << result.confidence << std::endl;

    // Activate warning if disagreement is significant
    if (result.max_disagreement_deg > aoa_voting_config_.disagreement_threshold_deg * 2.0) {
        if (warning_system_ && warnings_initialized_) {
            std::unordered_map<std::string, std::string> context;
            context["disagreement_deg"] = std::to_string(result.max_disagreement_deg);
            context["rejected_sensor"] = result.rejected_sensor;
            context["voted_aoa"] = std::to_string(result.voted_aoa_deg);

            pending_warnings_["AOA_SENSOR_DISAGREE"] = std::move(context);
        }
    }

    // Record in metrics for certification
    if (metrics_) {
        // Metrics would be recorded here for DO-178C compliance
    }
}

bool StandardSPS::isNearStallCondition(const AircraftState& state) const {
    // Calculate current AoA margin using the single sensor value
    // This is used to determine if we need conservative voting
    double stall_aoa = calculateStallAoA(state);
    double current_margin = stall_aoa - state.angle_of_attack;

    return (current_margin < aoa_voting_config_.near_stall_margin_deg);
}

void StandardSPS::captureFDRSnapshot(
    const AircraftState& state,
    SPSTelemetrySnapshot& snapshot) const {
    std::lock_guard<std::mutex> lock(mutex_);
    fillFDRSnapshotLocked(state, snapshot);
}

void StandardSPS::fillFDRSnapshotLocked(
    const AircraftState& state,
    SPSTelemetrySnapshot& snapshot) const {
    snapshot.state = state_;
    snapshot.aoa_margin_deg = filtered_aoa_margin_;

    const auto shaker = stickShakerStatusLocked();
    snapshot.stick_shaker_active = shaker.active;
    snapshot.stick_shaker_intensity = shaker.intensity;
    const auto pusher = stickPusherStatusLocked();
    snapshot.stick_pusher_active = pusher.active;
    snapshot.stick_pusher_force = pusher.force_command_normalized;
    snapshot.stick_pusher_force_newtons = pusher.commanded_force_newtons.value;
    snapshot.predicted_stall = predicted_stall_;
    snapshot.time_to_stall_sec = predicted_time_to_stall_sec_;
    snapshot.prediction_confidence = prediction_confidence_;
    snapshot.autopilot_override_active = autopilot_coordination_state_.override_active;
    snapshot.override_authority = autopilot_coordination_state_.override_authority;
    snapshot.aoa_voting_valid = aoa_voting_result_.voting_valid;
    snapshot.valid_aoa_sensor_count = aoa_voting_result_.valid_sensor_count;
    snapshot.aoa_sensor_disagreement_deg = aoa_voting_result_.max_disagreement_deg;
    snapshot.degraded_sensor_mode = aoa_voting_result_.degraded_mode;
    snapshot.protection_priority = protection_status_.priority;

    snapshot.timestamp = state.timestamp != TimePoint{}
        ? state.timestamp : std::chrono::steady_clock::now();
    snapshot.current_aoa_deg = state.angle_of_attack;
    snapshot.stall_aoa_deg = std::isfinite(state.angle_of_attack) &&
        std::isfinite(filtered_aoa_margin_)
        ? state.angle_of_attack + filtered_aoa_margin_
        : std::numeric_limits<double>::quiet_NaN();
    snapshot.aoa_rate_deg_per_sec = state.aoa_rate_deg_per_sec;
    snapshot.pitch_rate_deg_per_sec = state.pitch_rate;
    snapshot.airspeed_kts = state.airspeed;
    snapshot.flap_position_deg = state.flap_position_deg;
    snapshot.landing_gear_down = state.gear_down;
    snapshot.stall_speed_kts = estimateStallSpeedFromConfiguration(state);
    snapshot.speed_margin_kts = snapshot.airspeed_kts - snapshot.stall_speed_kts;
    snapshot.ice_contamination_factor = ice_contamination_factor_;

    const double unavailable = std::numeric_limits<double>::quiet_NaN();
    snapshot.warning_duration_sec = warning_duration_tracker_.active
        ? warning_duration_tracker_.accumulated_duration_sec : unavailable;
    snapshot.pusher_activation_latency_ms = pusher.active
        ? last_pusher_activation_latency_ms_.value_or(unavailable) : unavailable;
    snapshot.aoa_reduction_rate_deg_per_sec = pusher.active && aoa_reduction_tracker_ &&
        aoa_reduction_tracker_->hasValidRate() &&
        pusher_evidence_.latest_sample == aoa_reduction_tracker_->lastSampleTime()
        ? aoa_reduction_tracker_->achievedReductionRate() : unavailable;
    snapshot.response_time_ms = last_update_time_ms_;
}

AoASensorVotingResult StandardSPS::getAoASensorVotingResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_;
}

double StandardSPS::getVotedAoA() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (aoa_voting_result_.voting_valid) {
        return aoa_voting_result_.voted_aoa_deg;
    }
    return std::numeric_limits<double>::quiet_NaN();
}

double StandardSPS::getAoASensorVotingConfidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_.confidence;
}

bool StandardSPS::areAoASensorsInAgreement() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_.sensors_in_agreement;
}

bool StandardSPS::isAoASensorDegradedMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_.degraded_mode;
}

int StandardSPS::getValidAoASensorCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return aoa_voting_result_.valid_sensor_count;
}

void StandardSPS::configureAoASensorVoting(double disagreement_threshold_deg,
                                            int min_sensors_required,
                                            bool use_conservative_near_stall) {
    std::lock_guard<std::mutex> lock(mutex_);

    aoa_voting_config_.disagreement_threshold_deg =
        std::max(0.5, std::min(5.0, disagreement_threshold_deg));
    aoa_voting_config_.min_sensors_required =
        std::max(1, std::min(3, min_sensors_required));
    aoa_voting_config_.use_conservative_near_stall = use_conservative_near_stall;

    // Reconfigure the voter if it exists
    if (aoa_sensor_voter_) {
        SensorVotingAlgorithms::VotingConfiguration config;
        config.threshold_percent =
            (aoa_voting_config_.disagreement_threshold_deg / 15.0) * 100.0;
        config.min_valid_sensors = aoa_voting_config_.min_sensors_required;
        config.enable_adaptive_thresholds = true;
        config.enable_fault_accommodation = true;
        aoa_sensor_voter_->initialize(config);
    }

    std::cout << "SR-SP-05: AoA sensor voting configured:" << std::endl;
    std::cout << "  Disagreement threshold: " << aoa_voting_config_.disagreement_threshold_deg
              << " deg" << std::endl;
    std::cout << "  Min sensors required: " << aoa_voting_config_.min_sensors_required << std::endl;
    std::cout << "  Conservative near stall: "
              << (aoa_voting_config_.use_conservative_near_stall ? "enabled" : "disabled")
              << std::endl;
}

// FR-SP-06: Autopilot coordination implementation

StatusCode StandardSPS::setAutopilotInterface(IAutopilotInterface* interface) {
    AP_REQUIREMENT_TRACE("FR-SP-06", "Set autopilot interface for coordination");

    std::lock_guard<std::mutex> lock(mutex_);

    autopilot_interface_ = interface;

    if (interface) {
        // Initialize coordination state from current autopilot status
        autopilot_coordination_state_.engagement_status =
            interface->isAutopilotEngaged() ?
            AutopilotEngagementStatus::ENGAGED :
            AutopilotEngagementStatus::DISENGAGED;
        autopilot_coordination_state_.current_mode = interface->getCurrentMode();
        autopilot_coordination_state_.autopilot_pitch_command = interface->getAutopilotPitchCommand();

        std::cout << "FR-SP-06: Autopilot interface connected, mode: "
                  << static_cast<int>(autopilot_coordination_state_.current_mode) << std::endl;
    } else {
        // Reset coordination state
        autopilot_coordination_state_ = AutopilotCoordinationState();
    }

    return StatusCode::OK;
}

AutopilotCoordinationState StandardSPS::getAutopilotCoordinationState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return autopilot_coordination_state_;
}

StatusCode StandardSPS::requestAutopilotDisconnect(AutopilotDisconnectReason reason) {
    AP_REQUIREMENT_TRACE("FR-SP-06", "Request autopilot disconnect for stall protection");

    std::lock_guard<std::mutex> lock(mutex_);

    if (!autopilot_interface_) {
        return StatusCode::NOT_INITIALIZED;
    }

    // Check if autopilot is actually engaged
    if (!autopilot_interface_->isAutopilotEngaged()) {
        autopilot_coordination_state_.engagement_status = AutopilotEngagementStatus::DISENGAGED;
        return StatusCode::OK;
    }

    // Record disconnect request timing
    autopilot_coordination_state_.disconnect_request_time = std::chrono::steady_clock::now();
    autopilot_coordination_state_.disconnect_reason = reason;
    autopilot_coordination_state_.disconnect_pending = true;
    autopilot_coordination_state_.engagement_status = AutopilotEngagementStatus::DISCONNECT_REQUESTED;
    autopilot_coordination_state_.disconnect_requests++;

    // Send disconnect request to autopilot
    StatusCode status = autopilot_interface_->requestDisconnect(reason);

    if (status == StatusCode::OK) {
        std::cout << "FR-SP-06: Autopilot disconnect requested, reason: "
                  << static_cast<int>(reason) << std::endl;
    } else {
        std::cout << "FR-SP-06: Autopilot disconnect request failed" << std::endl;
        autopilot_coordination_state_.coordination_conflicts++;
    }

    return status;
}

SPSOverrideAuthority StandardSPS::getOverrideAuthority() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return autopilot_coordination_state_.override_authority;
}

bool StandardSPS::isAutopilotOverrideActive() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return autopilot_coordination_state_.override_active;
}

void StandardSPS::handleAutopilotStatusUpdate(AutopilotEngagementStatus status, AutopilotMode mode) {
    AP_REQUIREMENT_TRACE("FR-SP-06", "Handle autopilot status update for coordination");

    std::unique_lock<std::mutex> lock(mutex_);

    // Update state
    autopilot_coordination_state_.current_mode = mode;

    // Handle disconnect confirmation
    if (autopilot_coordination_state_.disconnect_pending &&
        status == AutopilotEngagementStatus::DISENGAGED) {

        autopilot_coordination_state_.disconnect_confirm_time = std::chrono::steady_clock::now();
        autopilot_coordination_state_.disconnect_pending = false;
        autopilot_coordination_state_.engagement_status = AutopilotEngagementStatus::DISCONNECT_CONFIRMED;
        autopilot_coordination_state_.disconnect_confirmations++;

        // Calculate response time
        auto response_time = std::chrono::duration_cast<std::chrono::milliseconds>(
            autopilot_coordination_state_.disconnect_confirm_time -
            autopilot_coordination_state_.disconnect_request_time).count();
        autopilot_coordination_state_.disconnect_response_time_ms = static_cast<double>(response_time);

        // Check timing compliance
        autopilot_coordination_state_.disconnect_timing_compliant =
            (response_time <= AUTOPILOT_DISCONNECT_TIMEOUT_MS);

        if (!autopilot_coordination_state_.disconnect_timing_compliant) {
            std::cout << "FR-SP-06 WARNING: Autopilot disconnect exceeded "
                      << AUTOPILOT_DISCONNECT_TIMEOUT_MS << "ms limit, actual: "
                      << response_time << "ms" << std::endl;
        }

        std::cout << "FR-SP-06: Autopilot disconnect confirmed in "
                  << response_time << "ms" << std::endl;
    } else {
        autopilot_coordination_state_.engagement_status = status;
    }

    const AutopilotEngagementStatus callback_status =
        autopilot_coordination_state_.engagement_status;
    lock.unlock();
    notifyAutopilotStatusCallbacks(callback_status, mode);
}

StatusCode StandardSPS::registerAutopilotStatusCallback(AutopilotStatusCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!callback) {
        return StatusCode::INVALID_ARGUMENT;
    }

    autopilot_status_callbacks_.push_back(callback);
    return StatusCode::OK;
}

SPSOverrideAuthority StandardSPS::determineOverrideAuthority() const {
    if (pilot_override_detected_) return SPSOverrideAuthority::NONE;
    if (state_ >= StallProtectionState::STALL_WARNING &&
        !isCriticalPusherCommandEligible()) {
        return SPSOverrideAuthority::PITCH_LIMITING;
    }

    switch (state_) {
        case StallProtectionState::NORMAL:
            return SPSOverrideAuthority::NONE;

        case StallProtectionState::APPROACHING_STALL:
            return SPSOverrideAuthority::PITCH_LIMITING;

        case StallProtectionState::STALL_WARNING:
            return SPSOverrideAuthority::PITCH_OVERRIDE;

        case StallProtectionState::STALL_PROTECTION:
            return SPSOverrideAuthority::FULL_PITCH_CONTROL;

        case StallProtectionState::STALLED:
            return SPSOverrideAuthority::EMERGENCY_OVERRIDE;

        default:
            return SPSOverrideAuthority::NONE;
    }
}

void StandardSPS::updateAutopilotCoordination() {
    AP_REQUIREMENT_TRACE("FR-SP-06", "Update autopilot coordination based on SPS state");

    // Update override authority based on current state
    SPSOverrideAuthority new_authority = determineOverrideAuthority();

    const bool should_override = (new_authority >= SPSOverrideAuthority::PITCH_OVERRIDE);

    if (new_authority != autopilot_coordination_state_.override_authority) {
        autopilot_coordination_state_.override_authority = new_authority;
    }

    if (should_override && !autopilot_coordination_state_.override_active) {
        autopilot_coordination_state_.override_active = true;
        autopilot_coordination_state_.override_activations++;
        autopilot_coordination_state_.authority_blend_factor = 0.0;

        if (autopilot_interface_) {
            const StatusCode notification_status =
                autopilot_interface_->notifyOverrideActivation(
                new_authority,
                autopilot_coordination_state_.sps_pitch_command);
            if (notification_status != StatusCode::OK) {
                autopilot_coordination_state_.coordination_conflicts++;
            }
        }

        std::cout << "FR-SP-06: SPS override activated, authority: "
                  << static_cast<int>(new_authority) << std::endl;

    } else if (!should_override && autopilot_coordination_state_.override_active) {
        autopilot_coordination_state_.override_active = false;
        autopilot_coordination_state_.authority_blend_factor = 0.0;
        autopilot_coordination_state_.sps_pitch_command = 0.0;

        if (autopilot_interface_) {
            const StatusCode notification_status =
                autopilot_interface_->notifyOverrideDeactivation();
            if (notification_status != StatusCode::OK) {
                autopilot_coordination_state_.coordination_conflicts++;
            }
        }

        std::cout << "FR-SP-06: SPS override deactivated" << std::endl;
    }

    // Update blend factor for smooth authority transfer
    if (autopilot_coordination_state_.override_active) {
        // Ramp up authority blend
        double target_blend = 1.0;
        if (autopilot_coordination_state_.override_authority == SPSOverrideAuthority::PITCH_OVERRIDE) {
            target_blend = 0.7; // Partial override
        } else if (autopilot_coordination_state_.override_authority == SPSOverrideAuthority::PITCH_LIMITING) {
            target_blend = 0.3; // Light limiting
        }

        // Smooth transition
        autopilot_coordination_state_.authority_blend_factor +=
            (target_blend - autopilot_coordination_state_.authority_blend_factor) * OVERRIDE_BLEND_RATE;
    }

    // Request autopilot disconnect for emergency states
    // Called directly through interface to avoid recursive mutex acquisition
    if (state_ >= StallProtectionState::STALL_PROTECTION && should_override &&
        isCriticalPusherCommandEligible()) {
        if (autopilot_interface_ && autopilot_interface_->isAutopilotEngaged() &&
            !autopilot_coordination_state_.disconnect_pending) {

            AutopilotDisconnectReason reason =
                (state_ == StallProtectionState::STALLED) ?
                AutopilotDisconnectReason::STALL_RECOVERY :
                AutopilotDisconnectReason::STICK_PUSHER_ACTIVE;

            // Record disconnect request timing
            autopilot_coordination_state_.disconnect_request_time = std::chrono::steady_clock::now();
            autopilot_coordination_state_.disconnect_reason = reason;
            autopilot_coordination_state_.disconnect_pending = true;
            autopilot_coordination_state_.engagement_status = AutopilotEngagementStatus::DISCONNECT_REQUESTED;
            autopilot_coordination_state_.disconnect_requests++;

            // Send disconnect request directly through interface
            StatusCode status = autopilot_interface_->requestDisconnect(reason);

            if (status == StatusCode::OK) {
                std::cout << "FR-SP-06: Autopilot disconnect requested, reason: "
                          << static_cast<int>(reason) << std::endl;
            } else {
                std::cout << "FR-SP-06: Autopilot disconnect request failed" << std::endl;
                autopilot_coordination_state_.coordination_conflicts++;
                autopilot_coordination_state_.disconnect_pending = false;
            }
        }
    }

    // Update pitch command tracking
    if (autopilot_interface_) {
        const bool autopilot_engaged = autopilot_interface_->isAutopilotEngaged();
        autopilot_coordination_state_.current_mode =
            autopilot_interface_->getCurrentMode();

        if (autopilot_coordination_state_.disconnect_pending &&
            !autopilot_engaged) {
            autopilot_coordination_state_.disconnect_confirm_time =
                std::chrono::steady_clock::now();
            const double response_time_ms =
                std::chrono::duration<double, std::milli>(
                    autopilot_coordination_state_.disconnect_confirm_time -
                    autopilot_coordination_state_.disconnect_request_time).count();
            autopilot_coordination_state_.disconnect_response_time_ms =
                response_time_ms;
            autopilot_coordination_state_.disconnect_timing_compliant =
                response_time_ms <= AUTOPILOT_DISCONNECT_TIMEOUT_MS;
            autopilot_coordination_state_.disconnect_pending = false;
            autopilot_coordination_state_.engagement_status =
                AutopilotEngagementStatus::DISCONNECT_CONFIRMED;
            autopilot_coordination_state_.disconnect_confirmations++;
        } else if (autopilot_coordination_state_.disconnect_pending) {
            autopilot_coordination_state_.engagement_status =
                AutopilotEngagementStatus::DISCONNECT_REQUESTED;
        } else {
            autopilot_coordination_state_.engagement_status = autopilot_engaged
                ? AutopilotEngagementStatus::ENGAGED
                : AutopilotEngagementStatus::DISENGAGED;
        }

        const double pitch_command =
            autopilot_interface_->getAutopilotPitchCommand();
        autopilot_coordination_state_.autopilot_pitch_command =
            std::isfinite(pitch_command) ? pitch_command : 0.0;
        autopilot_coordination_state_.autopilot_pitch_command_active =
            autopilot_engaged &&
            std::abs(autopilot_coordination_state_.autopilot_pitch_command) > 0.1;
    }
}

ControlCommands StandardSPS::applyAutopilotOverride(const ControlCommands& commands) {
    AP_REQUIREMENT_TRACE("FR-SP-06", "Apply SPS override to autopilot pitch commands");

    ControlCommands modified_commands = commands;

    if (!autopilot_coordination_state_.override_active ||
        !isCriticalPusherCommandEligible()) {
        return modified_commands;
    }

    // Calculate SPS pitch command based on validated stall margin
    double sps_pitch_correction = 0.0;
    if (aoa_margin_ < protection_margin_) {
        // Stall protection active: command nose down
        // More aggressive correction as margin decreases
        double urgency = 1.0 - (aoa_margin_ / protection_margin_);
        urgency = std::max(0.0, std::min(1.0, urgency));

        // Calculate required pitch down command
        // Target: reduce AoA by at least 2 deg/sec (PR-SP-04)
        sps_pitch_correction = urgency * 0.8; // Up to 80% nose down

    } else if (aoa_margin_ < warning_margin_) {
        // Stall warning: gentle nose down pressure
        double urgency = 1.0 - ((aoa_margin_ - protection_margin_) /
                                (warning_margin_ - protection_margin_));
        urgency = std::max(0.0, std::min(1.0, urgency));

        sps_pitch_correction = urgency * 0.3; // Up to 30% nose down
    }

    autopilot_coordination_state_.sps_pitch_command = sps_pitch_correction;

    // Apply override based on authority level and blend factor
    switch (autopilot_coordination_state_.override_authority) {
        case SPSOverrideAuthority::PITCH_LIMITING:
            // Limit pitch up commands only
            if (modified_commands.elevator < 0) { // Nose up
                double limit = -0.3 * (1.0 - autopilot_coordination_state_.authority_blend_factor);
                modified_commands.elevator = std::max(modified_commands.elevator, limit);
            }
            break;

        case SPSOverrideAuthority::PITCH_OVERRIDE:
            // Gradually blend toward the SPS command unless the incoming command is stronger.
            if (modified_commands.elevator < sps_pitch_correction) {
                modified_commands.elevator =
                    modified_commands.elevator *
                        (1.0 - autopilot_coordination_state_.authority_blend_factor) +
                    sps_pitch_correction *
                        autopilot_coordination_state_.authority_blend_factor;
            }
            break;

        case SPSOverrideAuthority::FULL_PITCH_CONTROL:
        case SPSOverrideAuthority::EMERGENCY_OVERRIDE:
            // Apply the stronger nose down demand from SPS or the incoming control law.
            modified_commands.elevator = std::max(
                sps_pitch_correction,
                NormalizedElevatorCommand::fromRaw(modified_commands.elevator).value);
            break;

        default:
            break;
    }

    return modified_commands;
}

void StandardSPS::handlePilotOverride(double pilot_force) {
    AP_REQUIREMENT_TRACE("DR-SP-02", "Handle pilot override of stick pusher");

    // Check if pilot is applying significant force against pusher
    if (pilot_force > PILOT_OVERRIDE_FORCE_THRESHOLD) {
        // Pilot is overriding stall protection

        if (autopilot_coordination_state_.override_active) {
            // Reduce SPS authority when pilot is overriding
            autopilot_coordination_state_.authority_blend_factor *= 0.5;

            std::cout << "DR-SP-02: Pilot override detected (force: " << pilot_force
                      << "), reducing SPS authority" << std::endl;
        }

        // Log the override for certification compliance
        if (metrics_) {
            // Note: Would record pilot override event
        }

        // Notify autopilot interface of pilot override
        if (autopilot_interface_ &&
            autopilot_coordination_state_.engagement_status != AutopilotEngagementStatus::DISENGAGED) {
            // Request mode change to a safer mode if pilot is fighting protection
            autopilot_interface_->requestModeChange(
                AutopilotMode::VERTICAL_SPEED,
                "Pilot override during stall protection");
        }
    }
}

bool StandardSPS::refreshPusherPermission() {
    AP_REQUIREMENT_TRACE("DR-SP-02", "Honor pilot force and the physical pusher override signal");

    if (!stick_pusher_hw_) {
        pilot_override_detected_ = false;
        return !hardware_required_at_startup_;
    }
    if (!pusher_hardware_initialized_ ||
        pusher_hardware_health_.load() != static_cast<int>(ActuatorHealth::HEALTHY) ||
        pusher_hardware_fault_latched_.load()) {
        return false;
    }

    const bool was_overriding = pilot_override_detected_;
    double force;
    bool override_signal;
    try {
        force = stick_pusher_hw_->getPilotForce();
        override_signal = stick_pusher_hw_->isPilotOverriding(
            PUSHER_OVERRIDE_INHIBIT_FORCE_THRESHOLD);
    } catch (...) {
        // An unreadable override channel cannot authorize a corrective command.
        return false;
    }

    if (!std::isfinite(force) || std::abs(force) > 1.0) {
        pilot_override_detected_ = was_overriding || override_signal;
        return false;
    }
    pilot_override_detected_ = override_signal ||
        force < -PUSHER_OVERRIDE_INHIBIT_FORCE_THRESHOLD;
    if (!was_overriding && stick_pusher_.active && force < -PILOT_OVERRIDE_FORCE_THRESHOLD) {
        handlePilotOverride(-force);
    }
    return !pilot_override_detected_ && !pusher_deactivation_pending_.load() &&
        std::abs(force) <= PILOT_OVERRIDE_FORCE_THRESHOLD;
}

void StandardSPS::notifyAutopilotStatusCallbacks(AutopilotEngagementStatus status, AutopilotMode mode) {
    for (const auto& callback : autopilot_status_callbacks_) {
        if (callback) {
            callback(status, mode);
        }
    }
}

// Explicit SPS Sensor Fusion Interface Implementation

StatusCode StandardSPS::setSensorFusionInterface(ISPSSensorFusionInterface* interface) {
    AP_REQUIREMENT_TRACE("SR-SP-05", "Set explicit SPS sensor fusion interface");

    std::lock_guard<std::mutex> lock(mutex_);

    if (interface == nullptr) {
        // Clearing the interface
        sensor_fusion_interface_.reset();
        sensor_fusion_interface_active_ = false;
        std::cout << "StandardSPS: Sensor fusion interface cleared" << std::endl;
        return StatusCode::OK;
    }

    // Take ownership of the interface if not already set
    // Note: If we are passed an external interface, we wrap it
    sensor_fusion_interface_.reset(interface);
    sensor_fusion_interface_active_ = true;

    // Initialize the interface with our contract if not already initialized
    if (!interface->isReady()) {
        StatusCode status = interface->initialize(sensor_fusion_contract_);
        if (status != StatusCode::OK) {
            std::cout << "StandardSPS: Failed to initialize sensor fusion interface" << std::endl;
            sensor_fusion_interface_active_ = false;
            return status;
        }
    }

    // Connect the Kalman filter if available
    if (kalman_filter_ != nullptr) {
        interface->setKalmanFilter(kalman_filter_);
    }

    std::cout << "StandardSPS: Sensor fusion interface set and active" << std::endl;
    return StatusCode::OK;
}

ISPSSensorFusionInterface* StandardSPS::getSensorFusionInterface() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sensor_fusion_interface_.get();
}

SPSFusedSensorData StandardSPS::getFusedSensorData() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->getFusedData();
    }

    // Return basic data constructed from current state if no interface
    SPSFusedSensorData data;
    data.aoa_deg = current_state_.angle_of_attack;
    data.aoa_uncertainty_deg = 1.0;
    data.aoa_source = SPSSensorSource::UNKNOWN;

    data.airspeed_kts = current_state_.airspeed;
    data.airspeed_uncertainty_kts = 3.0;
    data.airspeed_source = SPSSensorSource::UNKNOWN;

    data.pitch_rate_deg_s = current_state_.pitch_rate;
    data.pitch_rate_uncertainty_deg_s = 0.5;
    data.pitch_rate_source = SPSSensorSource::UNKNOWN;

    data.overall_confidence = 0.5;
    data.meets_sps_requirements = false;
    data.quality_assessment = "No explicit sensor fusion interface configured";
    data.fusion_time = std::chrono::steady_clock::now();
    data.degraded_mode = true;
    data.degradation_reason = "Using legacy data path without provenance tracking";

    return data;
}

SPSSensorFusionContract StandardSPS::getSensorFusionContract() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sensor_fusion_contract_;
}

StatusCode StandardSPS::updateSensorFusionContract(const SPSSensorFusionContract& contract) {
    std::lock_guard<std::mutex> lock(mutex_);

    sensor_fusion_contract_ = contract;

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->updateContract(contract);
    }

    return StatusCode::OK;
}

SPSContractValidationResult StandardSPS::validateSensorFusionContract() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->validateContract();
    }

    // Return a validation result indicating no interface
    SPSContractValidationResult result;
    result.contract_satisfied = false;
    result.violations.push_back("No sensor fusion interface configured");
    result.compliance_score = 0.0;
    result.validation_time = std::chrono::steady_clock::now();

    return result;
}

bool StandardSPS::hasSensorRedundancy() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!aoa_voting_result_.voting_valid || aoa_voting_result_.agreeing_sensor_count < 2) {
        return false;
    }
    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->hasMinimumRedundancy();
    }
    return true;
}

std::string StandardSPS::getSensorFusionMode() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->getOperationalMode();
    }

    // Return legacy mode indication
    if (aoa_voting_result_.degraded_mode) {
        return "DEGRADED";
    }
    return "LEGACY";
}

std::vector<SPSSensorChannelData> StandardSPS::getSensorChannelData(
    const std::string& measurement_type) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->getChannelData(measurement_type);
    }

    // Return empty vector if no interface
    return {};
}

SPSSensorSelectionDecision StandardSPS::getSensorSelectionDecision(
    const std::string& measurement_type) const {

    std::lock_guard<std::mutex> lock(mutex_);

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        return sensor_fusion_interface_->getSelectionDecision(measurement_type);
    }

    // Return empty decision if no interface
    SPSSensorSelectionDecision decision;
    decision.selected_source = SPSSensorSource::UNKNOWN;
    decision.selection_reason = "No sensor fusion interface configured";
    decision.selection_confidence = 0.0;
    decision.decision_time = std::chrono::steady_clock::now();

    return decision;
}

StatusCode StandardSPS::initializeSensorFusionInterface(const SPSSensorFusionContract& contract) {
    AP_REQUIREMENT_TRACE("SR-SP-05", "Initialize explicit SPS sensor fusion interface");

    std::lock_guard<std::mutex> lock(mutex_);

    sensor_fusion_contract_ = contract;

    // Create a new sensor fusion provider if one doesn't exist
    if (!sensor_fusion_interface_) {
        sensor_fusion_interface_ = std::make_shared<SPSSensorFusionProvider>();
    }

    StatusCode status = sensor_fusion_interface_->initialize(contract);
    if (status != StatusCode::OK) {
        std::cout << "StandardSPS: Failed to initialize sensor fusion interface" << std::endl;
        sensor_fusion_interface_active_ = false;
        return status;
    }

    // Connect the Kalman filter if available
    if (kalman_filter_ != nullptr) {
        sensor_fusion_interface_->setKalmanFilter(kalman_filter_);
    }

    sensor_fusion_interface_active_ = true;

    std::cout << "StandardSPS: Sensor fusion interface initialized with contract:" << std::endl;
    std::cout << "  Min AoA sensors: " << contract.min_aoa_sensors_required << std::endl;
    std::cout << "  Min airspeed sensors: " << contract.min_airspeed_sensors_required << std::endl;
    std::cout << "  Max AoA uncertainty: " << contract.max_aoa_uncertainty_deg << " deg" << std::endl;
    std::cout << "  Min confidence threshold: " << contract.min_confidence_threshold << std::endl;

    return StatusCode::OK;
}

StatusCode StandardSPS::createDefaultSensorFusionProvider() {
    AP_REQUIREMENT_TRACE("SR-SP-05", "Create default SPS sensor fusion provider");

    // Create default contract with DO-178C DAL A requirements
    SPSSensorFusionContract default_contract;
    default_contract.min_aoa_sensors_required = 2;
    default_contract.min_airspeed_sensors_required = 2;
    default_contract.require_pitch_rate = true;
    default_contract.max_aoa_uncertainty_deg = 1.0;
    default_contract.max_airspeed_uncertainty_kts = 3.0;
    default_contract.max_sensor_latency_ms = 50.0;
    default_contract.min_confidence_threshold = 0.7;
    default_contract.required_aoa_redundancy = RedundancyLevel::TRIPLEX;
    default_contract.required_airspeed_redundancy = RedundancyLevel::DUPLEX;
    default_contract.min_update_rate_hz = 50.0;
    default_contract.max_data_age_ms = 100.0;
    default_contract.preferred_voting_algorithm = VotingAlgorithm::MEDIAN_SELECT;
    default_contract.voting_threshold_percent = 5.0;
    default_contract.require_analytical_backup = true;
    default_contract.allow_single_sensor_operation = true;
    default_contract.single_sensor_confidence_penalty = 0.3;

    return initializeSensorFusionInterface(default_contract);
}

StatusCode StandardSPS::initializeFDRIntegration(FlightDataRecorderInterface* fdr_interface,
                                                  const SPSFDRConfig& config) {
    AP_REQUIREMENT_TRACE("DR-SP-03", "Initialize FDR integration for stall protection telemetry recording");

    std::lock_guard<std::mutex> lock(mutex_);

    if (fdr_integration_) {
        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,"SPS FDR integration already initialized");
        return StatusCode::ALREADY_INITIALIZED;
    }

    fdr_integration_ = createSPSFlightDataRecorderIntegration();
    if (!fdr_integration_) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,"Failed to create SPS FDR integration");
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }

    SPSFDRConfig recorder_config = config;
    recorder_config.max_stick_pusher_force_newtons =
        aircraft_config_.stall_params.max_stick_pusher_force_newtons;
    StatusCode status = fdr_integration_->initialize(fdr_interface, recorder_config);
    if (status != StatusCode::SUCCESS) {
        AP_LOG_ERROR(Subsystem::STALL_PROTECTION,"Failed to initialize SPS FDR integration");
        fdr_integration_.reset();
        return status;
    }

    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "SPS FDR integration initialized successfully");
    return StatusCode::SUCCESS;
}

SPSFlightDataRecorderIntegration* StandardSPS::getFDRIntegration() const {
    return fdr_integration_.get();
}

bool StandardSPS::isFDRRecordingActive() const {
    return fdr_integration_ && fdr_integration_->isOperational();
}

void StandardSPS::setFDRRecordingEnabled(bool enabled) {
    if (fdr_integration_) {
        fdr_integration_->setEnabled(enabled);
    }
}

StatusCode StandardSPS::recordToFDR(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("DR-SP-03", "Record stall protection telemetry to FDR");

    if (!fdr_integration_) {
        return StatusCode::NOT_INITIALIZED;
    }

    if (!fdr_integration_->isEnabled()) {
        return StatusCode::SUCCESS;
    }

    return fdr_integration_->recordTelemetry(this, state);
}

SPSFDRMetrics StandardSPS::getFDRMetrics() const {
    if (fdr_integration_) {
        return fdr_integration_->getMetrics();
    }
    return SPSFDRMetrics();
}

StatusCode StandardSPS::generateFDRComplianceReport(const std::string& filepath) const {
    AP_REQUIREMENT_TRACE("DR-SP-03", "Generate FDR compliance report for certification");

    if (!fdr_integration_) {
        return StatusCode::NOT_INITIALIZED;
    }

    return fdr_integration_->generateComplianceReport(filepath);
}

bool StandardSPS::configureDeepStallThresholds(const DeepStallThresholdParameters& params) {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Configure deep stall thresholds");

    std::lock_guard<std::mutex> lock(mutex_);

    bool success = deep_stall_specification_->configureThresholds(params);

    if (success) {
        std::cout << "Deep stall thresholds configured: pitch=" << params.pitch_threshold_deg
                  << " deg, recovery rate=" << params.recovery_pitch_rate_deg_sec
                  << " deg/s, airspeed=" << params.airspeed_threshold_kts << " kts" << std::endl;
    }

    return success;
}

bool StandardSPS::configureForTTailVariant(TTailVariant variant) {
    AP_REQUIREMENT_TRACE("DR-SP-01", "Configure for T-tail variant");

    std::lock_guard<std::mutex> lock(mutex_);

    return deep_stall_specification_->configureForVariant(variant);
}

void StandardSPS::setDeepStallAdaptiveMode(DeepStallAdaptiveMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    deep_stall_specification_->setAdaptiveMode(mode);
}

DeepStallAdaptiveMode StandardSPS::getDeepStallAdaptiveMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return deep_stall_specification_->getAdaptiveMode();
}

void StandardSPS::updateDeepStallAdaptiveFactors(double altitude_ft,
                                                  double temperature_c,
                                                  double weight_fraction,
                                                  double cg_position,
                                                  double flap_position) {
    std::lock_guard<std::mutex> lock(mutex_);
    deep_stall_specification_->updateAdaptiveFactors(
        altitude_ft, temperature_c, weight_fraction, cg_position, flap_position);
}

DeepStallThresholdParameters StandardSPS::getEffectiveDeepStallThresholds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return deep_stall_specification_->getEffectiveThresholds();
}

DeepStallThresholdSpecification* StandardSPS::getDeepStallThresholdSpecification() {
    return deep_stall_specification_.get();
}

const DeepStallThresholdSpecification* StandardSPS::getDeepStallThresholdSpecification() const {
    return deep_stall_specification_.get();
}

DeepStallDetectionResult StandardSPS::getDeepStallDetectionResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_deep_stall_result_;
}

std::string StandardSPS::generateDeepStallCertificationReport() const {
    AP_REQUIREMENT_TRACE("DR-SP-03", "Generate deep stall threshold certification report");

    std::lock_guard<std::mutex> lock(mutex_);
    return deep_stall_specification_->generateCertificationReport();
}

std::unique_ptr<StallProtectionSystem> createSPS(const AircraftConfiguration& config,
                                               WarningSystem* warning_system,
                                               std::shared_ptr<StickShaker> stick_shaker) {
    return std::make_unique<StandardSPS>(
        config, warning_system, std::move(stick_shaker));
}

bool StandardSPS::validateWarningThresholdAccuracy(const AircraftState& state) {
    AP_REQUIREMENT_TRACE("PR-SP-06", "Runtime warning threshold accuracy enforcement +/- 1 degree AOA");

    // Calculate the stall AoA for current configuration and conditions
    double stall_aoa = calculateStallAoA(state);

    double specified_stall_aoa = current_config_data_.stall_aoa_deg;
    if (envelope_calculator_) {
        const DynamicEnvelopeLimits limits = envelope_calculator_->calculateLimits(state);
        specified_stall_aoa = limits.critical_stall_aoa;

        if (ice_contamination_factor_ > 0.0) {
            specified_stall_aoa =
                applyIceContaminationAdjustments(specified_stall_aoa, limits.vstall_current).first;
        }
    }
    if (thrust_asymmetry_factor_ > 0.0) {
        specified_stall_aoa -= thrust_asymmetry_factor_ * 2.0;
    }

    // The reference follows the current shared physical stall schedule and its
    // configured warning margin. Explicit SPS overrides remain observable as
    // deviations in the computed threshold.
    const double base_warning_threshold =
        specified_stall_aoa - current_config_data_.warning_margin_deg;
    last_specified_warning_threshold_deg_ = base_warning_threshold;
    last_computed_warning_threshold_deg_ = stall_aoa - warning_margin_;

    last_threshold_error_deg_ = std::abs(last_computed_warning_threshold_deg_ -
                                          last_specified_warning_threshold_deg_);

    // Check if within tolerance
    warning_threshold_accuracy_valid_ = (last_threshold_error_deg_ <= WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG);

    // Record timestamp
    last_accuracy_check_time_ = std::chrono::steady_clock::now();

    // Track violations
    if (!warning_threshold_accuracy_valid_) {
        warning_threshold_accuracy_violations_++;

        // Log detailed violation information for certification
        std::cout << "PR-SP-06 RUNTIME ACCURACY VIOLATION #" << warning_threshold_accuracy_violations_ << ":" << std::endl;
        std::cout << "  Base warning threshold: " << base_warning_threshold << " deg" << std::endl;
        std::cout << "  Computed warning threshold: " << last_computed_warning_threshold_deg_ << " deg" << std::endl;
        std::cout << "  Threshold error: " << last_threshold_error_deg_ << " deg" << std::endl;
        std::cout << "  Tolerance: +/- " << WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG << " deg" << std::endl;
        std::cout << "  Configuration factors:" << std::endl;
        std::cout << "    Stall AoA: " << stall_aoa << " deg" << std::endl;
        std::cout << "    Warning margin: " << warning_margin_ << " deg" << std::endl;
        std::cout << "    Ice factor: " << ice_contamination_factor_ << std::endl;
        std::cout << "    Thrust asymmetry: " << thrust_asymmetry_factor_ << std::endl;
        std::cout << "    Approach phase: " << (approach_phase_active_ ? "active" : "inactive") << std::endl;
        std::cout << "  Aircraft state:" << std::endl;
        std::cout << "    Airspeed: " << state.airspeed << " kts" << std::endl;
        std::cout << "    Altitude: " << state.altitude << " ft" << std::endl;
        std::cout << "    AoA: " << state.angle_of_attack << " deg" << std::endl;
        std::cout << "    Flap position: " << state.flap_position_deg << " deg" << std::endl;

        // Record to FDR if available
        if (fdr_integration_ && fdr_integration_->isEnabled()) {
            fdr_integration_->recordTimingCompliance(
                "PR-SP-06",
                last_threshold_error_deg_,
                WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG,
                false);
        }

        // Activate warning if system is configured for active monitoring
        if (warning_system_ && warnings_initialized_) {
            std::unordered_map<std::string, std::string> context;
            context["threshold_error_deg"] = std::to_string(last_threshold_error_deg_);
            context["tolerance_deg"] = std::to_string(WARNING_THRESHOLD_ACCURACY_TOLERANCE_DEG);
            context["violation_count"] = std::to_string(warning_threshold_accuracy_violations_);
        }
    }

    return warning_threshold_accuracy_valid_;
}

bool StandardSPS::isWarningThresholdAccuracyValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return warning_threshold_accuracy_valid_;
}

size_t StandardSPS::getWarningThresholdAccuracyViolationCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return warning_threshold_accuracy_violations_;
}

double StandardSPS::getLastWarningThresholdError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_threshold_error_deg_;
}

bool StandardSPS::getWarningThresholdAccuracyStatus(double& computed_threshold_deg,
                                                     double& specified_threshold_deg,
                                                     double& error_deg,
                                                     bool& within_tolerance) const {
    std::lock_guard<std::mutex> lock(mutex_);

    // Check if at least one accuracy check has been performed
    auto now = std::chrono::steady_clock::now();
    auto time_since_check = std::chrono::duration_cast<std::chrono::seconds>(
        now - last_accuracy_check_time_).count();

    // Consider status unavailable if no check in last 10 seconds
    if (time_since_check > 10) {
        return false;
    }

    computed_threshold_deg = last_computed_warning_threshold_deg_;
    specified_threshold_deg = last_specified_warning_threshold_deg_;
    error_deg = last_threshold_error_deg_;
    within_tolerance = warning_threshold_accuracy_valid_;

    return true;
}

// =============================================================================
// Bayesian/Stochastic Predictive Stall Detection Confidence Modeling
// =============================================================================

StatusCode StandardSPS::initializeBayesianModel(const BayesianModelHyperparams& hyperparams) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (bayesian_model_initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    bayesian_model_ = std::make_unique<BayesianStallConfidenceModel>(aircraft_config_, hyperparams);

    StatusCode result = bayesian_model_->initialize();
    if (result != StatusCode::SUCCESS) {
        bayesian_model_.reset();
        return result;
    }

    bayesian_model_initialized_ = true;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "Bayesian stall confidence model initialized with " +
                std::to_string(hyperparams.num_particles) + " particles");

    return StatusCode::SUCCESS;
}

void StandardSPS::updateBayesianModel(const AircraftState& state) {
    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return;
    }

    SPSFusedSensorData fused_data;

    if (sensor_fusion_interface_ && sensor_fusion_interface_active_) {
        fused_data = sensor_fusion_interface_->getFusedData();
    } else {
        fused_data.aoa_deg = state.angle_of_attack;
        fused_data.aoa_uncertainty_deg = 0.5;
        fused_data.airspeed_kts = state.airspeed;
        fused_data.airspeed_uncertainty_kts = 2.0;
        fused_data.pitch_rate_deg_s = state.pitch_rate;
        fused_data.pitch_rate_uncertainty_deg_s = 0.1;
        fused_data.overall_confidence = aoa_voting_result_.confidence;
        fused_data.valid_aoa_sensor_count = aoa_voting_result_.valid_sensor_count;
        fused_data.degraded_mode = aoa_voting_result_.degraded_mode;
        fused_data.flap_position_deg = state.flap_position_deg;
        fused_data.gear_down = state.gear_extended;
        fused_data.weight_lbs = state.weight_kg * 2.20462;
        fused_data.cg_percent_mac = state.center_of_gravity_pct;
        fused_data.altitude_ft = state.altitude;
    }

    FlightConditionPrior prior;
    prior.turbulence_intensity = nuisance_prevention_.turbulence_level;
    prior.turbulence_variance_factor = 1.0 + nuisance_prevention_.turbulence_level * 2.0;
    prior.configuration_uncertainty = 0.5;
    prior.icing_factor = ice_contamination_factor_;
    prior.icing_aoa_reduction = ice_stall_aoa_reduction_;
    prior.icing_speed_increase = ice_stall_speed_increase_;
    prior.maneuver_intensity = nuisance_prevention_.activation_confidence < 0.8 ? 0.5 : 0.0;

    bayesian_model_->updateFlightConditionPrior(prior);

    bayesian_model_->update(state, fused_data);
}

StochasticStallPrediction StandardSPS::getStochasticStallPrediction() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return StochasticStallPrediction();
    }

    return bayesian_model_->getStochasticPrediction();
}

StochasticStallPrediction StandardSPS::getStochasticStallPrediction(double horizon_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return StochasticStallPrediction();
    }

    return bayesian_model_->getStochasticPrediction(horizon_sec);
}

BayesianStallState StandardSPS::getBayesianStallState() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return BayesianStallState();
    }

    return bayesian_model_->getBayesianState();
}

CredibleInterval StandardSPS::getTimeToStallCredibleInterval(double confidence_level) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return CredibleInterval();
    }

    return bayesian_model_->getTimeToStallInterval(confidence_level);
}

CredibleInterval StandardSPS::getStallMarginCredibleInterval(double confidence_level) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return CredibleInterval();
    }

    return bayesian_model_->getStallMarginInterval(confidence_level);
}

double StandardSPS::getBayesianStallProbability(double time_window_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return 0.0;
    }

    return bayesian_model_->getStallProbability(time_window_sec);
}

double StandardSPS::getBayesianWarningProbability() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return 0.0;
    }

    return bayesian_model_->getWarningActivationProbability();
}

void StandardSPS::updateBayesianFlightConditionPrior(const FlightConditionPrior& prior) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (bayesian_model_initialized_ && bayesian_model_) {
        bayesian_model_->updateFlightConditionPrior(prior);
    }
}

void StandardSPS::recordStallEventForBayesianLearning(const HistoricalStallEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (bayesian_model_initialized_ && bayesian_model_) {
        bayesian_model_->updateWithStallEvent(event);
    }
}

BayesianModelMetrics StandardSPS::getBayesianModelMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return BayesianModelMetrics();
    }

    return bayesian_model_->getMetrics();
}

bool StandardSPS::isBayesianModelInitialized() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return bayesian_model_initialized_;
}

std::string StandardSPS::generateBayesianCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return "Bayesian model not initialized";
    }

    return bayesian_model_->generateCertificationReport();
}

StatusCode StandardSPS::registerStochasticPredictionCallback(StochasticPredictionCallback callback) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return StatusCode::NOT_INITIALIZED;
    }

    return bayesian_model_->registerPredictionCallback(callback);
}

void StandardSPS::setBayesianHyperparameters(const BayesianModelHyperparams& hyperparams) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (bayesian_model_initialized_ && bayesian_model_) {
        bayesian_model_->setHyperparameters(hyperparams);
    }
}

BayesianModelHyperparams StandardSPS::getBayesianHyperparameters() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return BayesianModelHyperparams();
    }

    return bayesian_model_->getHyperparameters();
}

void StandardSPS::setBayesianLearningEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (bayesian_model_initialized_ && bayesian_model_) {
        bayesian_model_->setLearningEnabled(enabled);
    }
}

bool StandardSPS::isBayesianLearningEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!bayesian_model_initialized_ || !bayesian_model_) {
        return false;
    }

    return bayesian_model_->isLearningEnabled();
}

} // namespace ap
