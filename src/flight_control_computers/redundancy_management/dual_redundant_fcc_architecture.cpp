#include "dual_redundant_fcc_architecture.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

DualRedundantFCCArchitecture::DualRedundantFCCArchitecture(const DualRedundantConfig& config)
    : config_(config),
      initialized_(false),
      degraded_mode_(false),
      primary_channel_id_(0),
      secondary_channel_id_(1),
      shutdown_requested_(false),
      total_cycles_(0),
      mismatch_count_(0),
      switchover_count_(0) {

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Creating dual-redundant FCC architecture with config: "
                "sync_period=" + std::to_string(config.sync_period_ms) + "ms, "
                "health_check=" + std::to_string(config.health_check_period_ms) + "ms");
}

DualRedundantFCCArchitecture::~DualRedundantFCCArchitecture() {
    if (initialized_) {
        shutdown();
    }
}

void DualRedundantFCCArchitecture::setAircraftConfiguration(
    const AircraftConfiguration& config) {
    {
        std::lock_guard<std::mutex> lock(aircraft_configuration_mutex_);
        config_.aircraft_config = config;
    }

    if (redundancy_manager_) {
        redundancy_manager_->setAircraftConfiguration(config);
    }
}

AircraftConfiguration DualRedundantFCCArchitecture::getAircraftConfiguration() const {
    std::lock_guard<std::mutex> lock(aircraft_configuration_mutex_);
    return config_.aircraft_config;
}

std::shared_ptr<const PhysicalChannelSeparation>
DualRedundantFCCArchitecture::getChannelSeparation() const {
    if (!redundancy_manager_) {
        return nullptr;
    }
    return redundancy_manager_->getChannelSeparation();
}

bool DualRedundantFCCArchitecture::hasIndependentPhysicalChannels() const {
    return redundancy_manager_ && redundancy_manager_->hasIndependentPhysicalChannels();
}

bool DualRedundantFCCArchitecture::getChannelInputSnapshot(
    int channel_id, SensorData& sensor_data, uint64_t& input_sequence) const {
    if (!redundancy_manager_) {
        return false;
    }
    return redundancy_manager_->getChannelInputSnapshot(
        channel_id, sensor_data, input_sequence);
}

StatusCode DualRedundantFCCArchitecture::initialize() {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    if (!std::isfinite(config_.transient_suppression_ms) || config_.transient_suppression_ms < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Initializing dual-redundant FCC architecture");

    AircraftConfiguration aircraft_config;
    {
        std::lock_guard<std::mutex> lock(aircraft_configuration_mutex_);
        aircraft_config = config_.aircraft_config;
    }

    if (config_.require_independent_physical_channels &&
        config_.physical_channels.size() < 2) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_CONFIGURATION_ERROR,
                    "Physical channel identities are required for this configuration");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    // Create redundancy manager with 2 channels
    redundancy_manager_ = std::make_unique<RedundancyManager>(aircraft_config);
    StatusCode status = redundancy_manager_->initialize(2, config_.physical_channels);
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::REDUNDANCY_MANAGER_INITIALIZATION_FAILED,
                    "Failed to initialize redundancy manager");
        return status;
    }

    // Create cross-channel monitor
    cross_channel_monitor_ = std::make_unique<CrossChannelMonitor>();
    status = cross_channel_monitor_->initialize();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::CROSS_CHANNEL_MONITOR_INITIALIZATION_FAILED,
                    "Failed to initialize cross-channel monitor");
        return status;
    }

    // Configure cross-channel monitor thresholds
    ComparisonThresholds thresholds;
    thresholds.control_command = config_.command_deviation_threshold;
    thresholds.error_signal = 0.1;  // 10% for error signals
    thresholds.integrator_state = 0.15;  // 15% for integrators
    thresholds.sensor_value = config_.sensor_mismatch_threshold;
    thresholds.computation_time = 5.0;  // 5ms
    thresholds.cpu_load = 10.0;  // 10%
    cross_channel_monitor_->setComparisonThresholds(thresholds);

    // Create channel synchronization
    TimeSyncConfig sync_config;
    sync_config.sync_method = SyncMethod::HARDWARE_CLOCK;
    sync_config.sync_period_ms = config_.sync_period_ms;
    sync_config.max_allowed_skew_us = 100.0;  // 100 microseconds
    sync_config.sync_timeout_ms = 50.0;
    sync_config.enable_drift_compensation = true;
    sync_config.enable_outlier_rejection = true;
    sync_config.min_channels_for_sync = 2;

    channel_sync_ = std::make_unique<ChannelSynchronization>(2, sync_config);
    status = channel_sync_->initialize();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_SYNC_INITIALIZATION_FAILED,
                    "Failed to initialize channel synchronization");
        return status;
    }

    // Create automatic channel switching
    auto_switching_ = std::make_unique<AutomaticChannelSwitching>();
    status = auto_switching_->initialize(2);
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::AUTO_SWITCHING_INITIALIZATION_FAILED,
                    "Failed to initialize automatic channel switching");
        return status;
    }

    // Configure switching criteria
    ChannelSwitchCriteria switch_criteria;
    switch_criteria.max_command_deviation = config_.command_deviation_threshold * 2.0;  // 2x threshold
    switch_criteria.max_sensor_discrepancy = config_.sensor_mismatch_threshold * 2.0;
    switch_criteria.min_channel_health = 50.0;  // 50% minimum health
    switch_criteria.max_consecutive_faults = 3;
    switch_criteria.min_time_between_switches_ms = 1000.0;  // 1 second minimum
    switch_criteria.fault_detection_window_ms = 500.0;  // 500ms window
    auto_switching_->setSwitchingCriteria(switch_criteria);

    // Initialize channel state
    channel_state_ = {};
    primary_channel_id_ = 0;
    secondary_channel_id_ = 1;
    switchover_in_progress_ = false;
    switchover_pending_ = false;
    last_valid_commands_ = {};

    // Initialize health predictions
    for (auto& prediction : health_predictions_) {
        prediction.predicted_health_1min = 100.0;
        prediction.predicted_health_5min = 100.0;
        prediction.predicted_health_15min = 100.0;
        prediction.failure_probability = 0.0;
    }

    // Start synchronization
    status = channel_sync_->startSync();
    if (status != StatusCode::OK) {
        AP_FCC_ERROR(FCCErrors::CHANNEL_SYNC_START_FAILED,
                    "Failed to start channel synchronization");
        return status;
    }

    // Start monitoring threads
    shutdown_requested_ = false;
    health_monitor_thread_ = std::make_unique<std::thread>(
        &DualRedundantFCCArchitecture::healthMonitoringThread, this);
    sync_thread_ = std::make_unique<std::thread>(
        &DualRedundantFCCArchitecture::synchronizationThread, this);

    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Dual-redundant FCC architecture initialized successfully");

    return StatusCode::OK;
}

StatusCode DualRedundantFCCArchitecture::shutdown() {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Shutting down dual-redundant FCC architecture");

    // Signal shutdown to threads
    shutdown_requested_ = true;
    health_cv_.notify_all();
    sync_cv_.notify_all();

    // Wait for threads to finish
    if (health_monitor_thread_ && health_monitor_thread_->joinable()) {
        health_monitor_thread_->join();
    }
    if (sync_thread_ && sync_thread_->joinable()) {
        sync_thread_->join();
    }

    // Stop synchronization
    if (channel_sync_) {
        channel_sync_->stopSync();
    }

    // Clear components
    redundancy_manager_.reset();
    cross_channel_monitor_.reset();
    channel_sync_.reset();
    auto_switching_.reset();

    initialized_ = false;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Dual-redundant FCC architecture shutdown complete");

    return StatusCode::OK;
}

ControlCommands DualRedundantFCCArchitecture::processSensorData(
    const SensorData& sensor_data, AutopilotMode mode) {

    if (!initialized_) {
        AP_FCC_ERROR(FCCErrors::SYSTEM_NOT_INITIALIZED,
                    "Dual-redundant FCC not initialized");
        return ControlCommands{};
    }

    total_cycles_++;

    // Validate input data
    InputValidationResult validation = validateInputData(sensor_data);
    if (!validation.valid) {
        AP_FCC_WARNING(FCCErrors::INPUT_DATA_VALIDATION_FAILED,
                      "Input data validation failed: " +
                      (validation.validation_errors.empty() ? "Unknown" :
                       validation.validation_errors[0]));
    }

    // Process through redundancy manager
    ControlCommands voted_commands = redundancy_manager_->process(sensor_data, mode);

    // Get data for monitoring
    std::vector<CrossChannelData> channel_data;
    std::vector<int> active_channels;

    for (int i = 0; i < 2; i++) {
        if (redundancy_manager_->getChannelStatus(i) == ChannelStatus::ACTIVE ||
            redundancy_manager_->getChannelStatus(i) == ChannelStatus::DEGRADED) {
            CrossChannelData data;
            if (redundancy_manager_->getChannelCrossChannelData(i, data)) {
                channel_data.push_back(data);
                active_channels.push_back(i);
            }
        }
    }

    if (config_.enable_cross_monitoring && channel_data.size() >= 2) {
        auto comparison = cross_channel_monitor_->compareChannels(
            channel_data, active_channels);
        if (!comparison.all_channels_agree) {
            mismatch_count_++;
        }
    }

    SensorData primary_sensor;
    SensorData secondary_sensor;
    uint64_t primary_sequence = 0;
    uint64_t secondary_sequence = 0;
    if (redundancy_manager_->getChannelInputSnapshot(
            0, primary_sensor, primary_sequence) &&
        redundancy_manager_->getChannelInputSnapshot(
            1, secondary_sensor, secondary_sequence)) {
        auto input_mismatches = detectInputMismatches(primary_sensor, secondary_sensor);
        if (primary_sequence != secondary_sequence) {
            input_mismatches.push_back("Input sequence mismatch");
            mismatch_count_++;
        }
        if (!input_mismatches.empty()) {
            AP_FCC_WARNING(FCCErrors::INPUT_DATA_VALIDATION_FAILED,
                          "Redundant channel input mismatch detected");
        }
    }

    // Check if we're in degraded mode
    int active_count = redundancy_manager_->getActiveChannelCount();
    degraded_mode_ = (active_count < 2);

    if (degraded_mode_) {
        AP_FCC_WARNING(FCCErrors::REDUNDANCY_DEGRADED,
                      "Operating in degraded mode with " +
                      std::to_string(active_count) + " active channel(s)");
    }

    // Handle switchover if in progress
    std::lock_guard<std::mutex> lock(health_mutex_);
    if (!voted_commands.valid) {
        // Invalid input cannot continue a transfer from a previous command.
        switchover_in_progress_ = false;
        last_valid_commands_ = {};
        return {};
    }
    if (switchover_in_progress_) {
        auto elapsed = std::chrono::steady_clock::now() - switchover_start_time_;
        double progress = std::min(1.0,
            std::chrono::duration<double, std::milli>(elapsed).count() /
            config_.transient_suppression_ms);

        if (progress >= 1.0) {
            switchover_in_progress_ = false;
        } else {
            // Apply transient suppression
            voted_commands = applyTransientSuppression(
                last_valid_commands_, voted_commands, progress);
        }
    }

    // Store last valid commands
    last_valid_commands_ = voted_commands;

    return voted_commands;
}

InputValidationResult DualRedundantFCCArchitecture::validateInputData(
    const SensorData& sensor_data) {

    InputValidationResult result;
    result.timestamp = std::chrono::steady_clock::now();

    // Check altitude data
    if (sensor_data.altitude_ft < -1000.0 || sensor_data.altitude_ft > 60000.0) {
        result.valid = false;
        result.validation_errors.push_back("Altitude out of range: " +
            std::to_string(sensor_data.altitude_ft) + " ft");
        result.confidence_score *= 0.5;
    }

    // Check airspeed data
    if (sensor_data.airspeed_knots < 0.0 ||
        sensor_data.airspeed_knots > 600.0) {
        result.valid = false;
        result.validation_errors.push_back("Airspeed out of range: " +
            std::to_string(sensor_data.airspeed_knots) + " kt");
        result.confidence_score *= 0.5;
    }

    // Check attitude data
    if (std::abs(sensor_data.attitude.pitch) > 90.0) {
        result.valid = false;
        result.validation_errors.push_back("Pitch angle out of range: " +
            std::to_string(sensor_data.attitude.pitch) + " deg");
        result.confidence_score *= 0.5;
    }

    if (std::abs(sensor_data.attitude.roll) > 180.0) {
        result.valid = false;
        result.validation_errors.push_back("Roll angle out of range: " +
            std::to_string(sensor_data.attitude.roll) + " deg");
        result.confidence_score *= 0.5;
    }

    // Check angle of attack
    if (sensor_data.aoa_deg < -20.0 ||
        sensor_data.aoa_deg > 40.0) {
        result.valid = false;
        result.validation_errors.push_back("Angle of attack out of range: " +
            std::to_string(sensor_data.aoa_deg) + " deg");
        result.confidence_score *= 0.5;
    }

    // Check for NaN or infinity values
    auto checkNaN = [&](double value, const std::string& name) {
        if (std::isnan(value) || std::isinf(value)) {
            result.valid = false;
            result.validation_errors.push_back(name + " contains NaN or infinity");
            result.confidence_score = 0.0;
        }
    };

    checkNaN(sensor_data.altitude_ft, "Altitude");
    checkNaN(sensor_data.airspeed_knots, "Airspeed");
    checkNaN(sensor_data.attitude.pitch, "Pitch");
    checkNaN(sensor_data.attitude.roll, "Roll");
    checkNaN(sensor_data.attitude.yaw, "Yaw");

    return result;
}

DualChannelState DualRedundantFCCArchitecture::getChannelState() const {
    DualChannelState state;
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        state = channel_state_;
        state.primary_channel_id = primary_channel_id_;
        state.secondary_channel_id = secondary_channel_id_;
    }
    if (!initialized_) return {};
    state.channels_synchronized = channel_sync_->areChannelsSynchronized();
    state.sync_latency_ms = channel_sync_->getChannelTimeOffset(state.secondary_channel_id) / 1000.0;

    // Get command agreement from disagreement stats
    auto stats = redundancy_manager_->getDisagreementStats();
    if (!stats.empty()) {
        double total_comparisons = 0;
        double total_agreements = 0;

        for (const auto& pair : stats) {
            total_comparisons += pair.second.total_comparisons;
            total_agreements += pair.second.total_comparisons - pair.second.disagreements;
        }

        if (total_comparisons > 0) {
            state.command_agreement = total_agreements / total_comparisons;
        }
    }

    return state;
}

HealthPrediction DualRedundantFCCArchitecture::getHealthPrediction(int channel_id) const {
    if (channel_id < 0 || channel_id >= 2) {
        return HealthPrediction{};
    }

    std::lock_guard<std::mutex> lock(health_mutex_);
    return health_predictions_[channel_id];
}

bool DualRedundantFCCArchitecture::forceManualSwitchover() {
    if (!initialized_ || degraded_mode_) {
        return false;
    }

    int current_primary;
    int current_secondary;
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        if (switchover_pending_) return false;
        switchover_pending_ = true;
        current_primary = primary_channel_id_;
        current_secondary = secondary_channel_id_;
    }

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Manual channel switchover requested");
    const bool success = redundancy_manager_->forceChannelFailover(current_primary, current_secondary);
    {
        std::lock_guard<std::mutex> lock(health_mutex_);
        switchover_pending_ = false;
        if (success) {
            primary_channel_id_ = current_secondary;
            secondary_channel_id_ = current_primary;
            ++switchover_count_;
            switchover_start_time_ = std::chrono::steady_clock::now();
            switchover_in_progress_ = last_valid_commands_.valid &&
                                     config_.transient_suppression_ms > 0.0;
        }
    }
    if (success) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                   "Manual switchover completed: " +
                   std::to_string(current_primary) + " -> " +
                   std::to_string(current_secondary));
    } else {
        AP_FCC_ERROR(FCCErrors::CHANNEL_FAILOVER_FAILED,
                    "Manual switchover failed");
    }

    return success;
}

bool DualRedundantFCCArchitecture::runBuiltInTest() {
    if (!initialized_) {
        return false;
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running dual-redundant FCC built-in test");

    bool all_tests_passed = true;

    // Test redundancy manager
    if (!redundancy_manager_->runBuiltInTest()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Redundancy manager BIT failed");
        all_tests_passed = false;
    }

    if (config_.require_independent_physical_channels &&
        !hasIndependentPhysicalChannels()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                    "Physical channel separation validation failed");
        all_tests_passed = false;
    }

    // Test channel synchronization
    if (!channel_sync_->runSyncTest()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Channel synchronization test failed");
        all_tests_passed = false;
    }

    // Test cross-channel monitoring
    if (!cross_channel_monitor_->isMonitoringEnabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Cross-channel monitoring not enabled");
        all_tests_passed = false;
    }

    // Test automatic switching
    if (!auto_switching_->isSwitchingEnabled()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Automatic switching not enabled");
        all_tests_passed = false;
    }

    // Verify both channels are healthy
    for (int i = 0; i < 2; i++) {
        auto status = redundancy_manager_->getChannelStatus(i);
        if (status != ChannelStatus::ACTIVE && status != ChannelStatus::DEGRADED) {
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                        "Channel " + std::to_string(i) + " not healthy: " +
                        channelStatusToString(status));
            all_tests_passed = false;
        }
    }

    if (all_tests_passed) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "All built-in tests passed");
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Some built-in tests failed");
    }

    return all_tests_passed;
}

std::string DualRedundantFCCArchitecture::getHealthReport() const {
    std::stringstream report;
    report << std::fixed << std::setprecision(2);

    report << "=== Dual-Redundant FCC Health Report ===\n";
    report << "System Status: " << (initialized_ ? "Initialized" : "Not Initialized") << "\n";
    report << "Operating Mode: " << (degraded_mode_ ? "DEGRADED" : "NORMAL") << "\n";
    const int primary = primary_channel_id_;
    report << "Primary Channel: " << primary << "\n";
    report << "Secondary Channel: " << 1 - primary << "\n\n";
    report << "Independent Physical Channels: "
           << (hasIndependentPhysicalChannels() ? "YES" : "NO") << "\n\n";

    // Channel state
    auto state = getChannelState();
    report << "Channel Synchronization: " << (state.channels_synchronized ? "YES" : "NO") << "\n";
    report << "Sync Latency: " << state.sync_latency_ms << " ms\n";
    report << "Command Agreement: " << (state.command_agreement * 100.0) << "%\n\n";

    // Channel status
    report << "Channel Status:\n";
    for (int i = 0; i < 2; i++) {
        auto status = redundancy_manager_->getChannelStatus(i);
        auto prediction = getHealthPrediction(i);
        report << "  Channel " << i << ": " << channelStatusToString(status) << "\n";
        report << "    1-min health: " << prediction.predicted_health_1min << "%\n";
        report << "    Failure prob: " << (prediction.failure_probability * 100.0) << "%\n";
    }
    report << "\n";

    // Statistics
    report << "Statistics:\n";
    report << "  Total Cycles: " << total_cycles_ << "\n";
    report << "  Mismatch Count: " << mismatch_count_ << "\n";
    report << "  Switchover Count: " << switchover_count_ << "\n";

    if (total_cycles_ > 0) {
        double mismatch_rate = static_cast<double>(mismatch_count_) / total_cycles_ * 100.0;
        report << "  Mismatch Rate: " << mismatch_rate << "%\n";
    }

    // Synchronization quality
    auto sync_metrics = channel_sync_->getSyncQualityMetrics();
    report << "\nSynchronization Quality:\n";
    report << "  Max Skew: " << sync_metrics.max_skew_us << " µs\n";
    report << "  Avg Skew: " << sync_metrics.avg_skew_us << " µs\n";
    report << "  Jitter: " << sync_metrics.jitter_us << " µs\n";
    report << "  Sync Confidence: " << (sync_metrics.sync_confidence * 100.0) << "%\n";

    // Switching statistics
    auto switch_stats = auto_switching_->getStatistics();
    report << "\nChannel Switching:\n";
    report << "  Total Switches: " << switch_stats.total_switches << "\n";
    report << "  Switches <100ms: " << switch_stats.switches_within_100ms << "\n";
    report << "  Avg Switch Time: " << switch_stats.average_switch_time_ms << " ms\n";

    return report.str();
}

void DualRedundantFCCArchitecture::monitorChannelHealth() {
    // Implement predictive health monitoring
    // This would analyze trends in channel performance metrics
    // and predict future health degradation

    for (int i = 0; i < 2; i++) {
        auto status = redundancy_manager_->getChannelStatus(i);

        std::lock_guard<std::mutex> lock(health_mutex_);
        auto& prediction = health_predictions_[i];

        // Simple health degradation model (would be more sophisticated in practice)
        double current_health = 100.0;
        if (status == ChannelStatus::DEGRADED) {
            current_health = 70.0;
        } else if (status == ChannelStatus::FAILED) {
            current_health = 0.0;
        }

        // Predict future health with simple exponential decay
        prediction.predicted_health_1min = current_health * 0.99;
        prediction.predicted_health_5min = current_health * 0.95;
        prediction.predicted_health_15min = current_health * 0.85;

        // Calculate failure probability
        if (current_health < 50.0) {
            prediction.failure_probability = (50.0 - current_health) / 50.0;
        } else {
            prediction.failure_probability = 0.0;
        }

        prediction.prediction_time = std::chrono::steady_clock::now();
    }
}

void DualRedundantFCCArchitecture::synchronizeChannels() {
    const bool synchronized = channel_sync_->areChannelsSynchronized();
    const int secondary = secondary_channel_id_;
    const double offset = channel_sync_->getChannelTimeOffset(secondary) / 1000.0;
    std::lock_guard<std::mutex> lock(health_mutex_);
    if (secondary != secondary_channel_id_) return;
    channel_state_.channels_synchronized = synchronized;
    channel_state_.sync_latency_ms = offset;
    channel_state_.last_sync_time = std::chrono::steady_clock::now();

}

bool DualRedundantFCCArchitecture::performAutomaticSwitchover(const std::string& reason) {
    if (degraded_mode_) {
        AP_FCC_WARNING(FCCErrors::REDUNDANCY_DEGRADED,
                      "Cannot perform switchover in degraded mode");
        return false;
    }

    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                  "Automatic switchover triggered: " + reason);

    auto switch_start = std::chrono::steady_clock::now();

    // Execute switchover
    bool success = forceManualSwitchover();

    auto switch_end = std::chrono::steady_clock::now();
    auto switch_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        switch_end - switch_start).count();

    if (switch_duration > config_.max_failover_time_ms) {
        AP_FCC_ERROR(FCCErrors::FAILOVER_TIMING_VIOLATION,
                    "Switchover exceeded maximum time: " +
                    std::to_string(switch_duration) + " ms");
    }

    return success;
}

std::vector<std::string> DualRedundantFCCArchitecture::detectInputMismatches(
    const SensorData& primary_sensor, const SensorData& secondary_sensor) {

    std::vector<std::string> mismatches;

    auto checkMismatch = [&](double val1, double val2, double threshold,
                           const std::string& name) {
        double diff = std::abs(val1 - val2);
        double avg = std::abs(val1 + val2) / 2.0;

        if (avg > 0.001 && diff / avg > threshold) {
            mismatches.push_back(name + " mismatch: " +
                std::to_string(val1) + " vs " + std::to_string(val2));
            mismatch_count_++;
        }
    };

    // Check all sensor values
    checkMismatch(primary_sensor.altitude_ft, secondary_sensor.altitude_ft,
                 config_.sensor_mismatch_threshold, "Altitude");
    checkMismatch(primary_sensor.airspeed_knots, secondary_sensor.airspeed_knots,
                 config_.sensor_mismatch_threshold, "Airspeed");
    checkMismatch(primary_sensor.attitude.pitch, secondary_sensor.attitude.pitch,
                 config_.sensor_mismatch_threshold, "Pitch");
    checkMismatch(primary_sensor.attitude.roll, secondary_sensor.attitude.roll,
                 config_.sensor_mismatch_threshold, "Roll");
    checkMismatch(primary_sensor.attitude.yaw, secondary_sensor.attitude.yaw,
                 config_.sensor_mismatch_threshold, "Yaw");
    checkMismatch(primary_sensor.aoa_deg, secondary_sensor.aoa_deg,
                 config_.sensor_mismatch_threshold, "AoA");

    return mismatches;
}

ControlCommands DualRedundantFCCArchitecture::applyTransientSuppression(
    const ControlCommands& from_cmds, const ControlCommands& to_cmds, double progress) {

    // Apply cubic ease-in-out interpolation for smooth transition
    double alpha = progress;
    if (alpha < 0.5) {
        alpha = 4.0 * alpha * alpha * alpha;
    } else {
        double p = 2.0 * alpha - 2.0;
        alpha = 1.0 + p * p * p / 2.0;
    }

    // Only surface demand and thrust are interpolated. Keep the current vote
    // and its guidance, trim, limit and validity fields together.
    ControlCommands smoothed = to_cmds;
    smoothed.elevator = from_cmds.elevator + alpha * (to_cmds.elevator - from_cmds.elevator);
    smoothed.aileron = from_cmds.aileron + alpha * (to_cmds.aileron - from_cmds.aileron);
    smoothed.rudder = from_cmds.rudder + alpha * (to_cmds.rudder - from_cmds.rudder);
    smoothed.throttle = from_cmds.throttle + alpha * (to_cmds.throttle - from_cmds.throttle);

    return smoothed;
}

void DualRedundantFCCArchitecture::healthMonitoringThread() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Health monitoring thread started");

    while (!shutdown_requested_) {
        // Monitor channel health
        monitorChannelHealth();

        // Check for automatic switchover conditions
        if (config_.enable_predictive_health && !degraded_mode_) {
            auto primary_prediction = getHealthPrediction(primary_channel_id_);

            // Switch if primary channel health is predicted to fail soon
            if (primary_prediction.failure_probability > 0.5) {
                performAutomaticSwitchover("Predictive health failure");
            }
        }

        // Wait for next check period
        std::unique_lock<std::mutex> lock(health_mutex_);
        health_cv_.wait_for(lock,
            std::chrono::milliseconds(static_cast<int>(config_.health_check_period_ms)),
            [this] { return shutdown_requested_.load(); });
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Health monitoring thread stopped");
}

void DualRedundantFCCArchitecture::synchronizationThread() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Synchronization thread started");

    while (!shutdown_requested_) {
        // Synchronize channels
        synchronizeChannels();

        // Wait for next sync period
        std::unique_lock<std::mutex> lock(health_mutex_);
        sync_cv_.wait_for(lock,
            std::chrono::milliseconds(static_cast<int>(config_.sync_period_ms)),
            [this] { return shutdown_requested_.load(); });
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Synchronization thread stopped");
}

std::string DualRedundantFCCArchitecture::channelStatusToString(ChannelStatus status) const {
    switch (status) {
        case ChannelStatus::ACTIVE:
            return "ACTIVE";
        case ChannelStatus::STANDBY:
            return "STANDBY";
        case ChannelStatus::FAILED:
            return "FAILED";
        case ChannelStatus::DEGRADED:
            return "DEGRADED";
        default:
            return "UNKNOWN";
    }
}

} // namespace ap
