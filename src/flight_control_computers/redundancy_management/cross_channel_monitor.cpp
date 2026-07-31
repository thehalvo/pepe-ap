#include "cross_channel_monitor.h"
#include "redundancy_manager.h"
#include "logger.h"
#include "subsystem_errors.h"
#include "performance_metrics.h"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace ap {

CrossChannelMonitor::CrossChannelMonitor()
    : monitoring_enabled_(true),
      comparison_interval_ms_(10.0),  // 10ms comparison interval
      last_comparison_time_(std::chrono::steady_clock::now()) {

    // Initialize comparison thresholds with DO-178C compliant values
    thresholds_.control_command = 0.02;        // 2% for critical control commands
    thresholds_.error_signal = 0.05;           // 5% for error signals
    thresholds_.integrator_state = 0.10;       // 10% for integrator states
    thresholds_.sensor_value = 0.03;           // 3% for sensor values
    thresholds_.computation_time = 2.0;        // 2ms for timing differences
    thresholds_.cpu_load = 5.0;                // 5% for CPU load differences

    // Initialize mode command thresholds
    // Requirement: SR-FCC-02 Cross-check mode commands between channels
    thresholds_.heading_target = 0.5;          // 0.5 degrees heading tolerance
    thresholds_.altitude_target = 10.0;        // 10 feet altitude tolerance
    thresholds_.speed_target = 1.0;            // 1 knot speed tolerance
    thresholds_.mach_target = 0.005;           // 0.005 Mach tolerance
    thresholds_.vertical_speed = 50.0;         // 50 fpm vertical speed tolerance
    thresholds_.flight_path_angle = 0.1;       // 0.1 degrees FPA tolerance
    thresholds_.bank_angle = 0.5;              // 0.5 degrees bank angle tolerance

    // Initialize critical parameters list
    initializeCriticalParameters();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Cross-Channel Monitor initialized with mode command comparison");
}

StatusCode CrossChannelMonitor::initialize() {
    AP_REQUIREMENT_TRACE("FCC-3.1", "Initialize cross-channel monitoring for critical parameters");
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear any existing comparison results
    comparison_results_.clear();
    parameter_statistics_.clear();
    
    // Reset monitoring state
    total_comparisons_ = 0;
    total_mismatches_ = 0;
    max_deviation_detected_ = 0.0;
    
    monitoring_enabled_ = true;
    last_comparison_time_ = std::chrono::steady_clock::now();
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Cross-Channel Monitor initialized successfully");
    return StatusCode::OK;
}

CrossChannelComparisonResult CrossChannelMonitor::compareChannels(
    const std::vector<CrossChannelData>& channel_data,
    const std::vector<int>& channel_ids) {
    
    AP_REQUIREMENT_TRACE("FCC-3.1", "Compare critical parameters between redundant channels");
    
    auto comparison_start = std::chrono::steady_clock::now();
    
    CrossChannelComparisonResult result;
    result.timestamp = comparison_start;
    result.channels_compared = channel_ids.size();
    result.all_channels_agree = true;
    result.max_deviation = 0.0;
    
    if (channel_data.size() < 2 || channel_data.size() != channel_ids.size()) {
        result.all_channels_agree = true;  // Not enough channels to compare
        return result;
    }
    
    // Compare each channel pair
    for (size_t i = 0; i < channel_data.size(); i++) {
        for (size_t j = i + 1; j < channel_data.size(); j++) {
            auto pair_result = compareChannelPair(
                channel_data[i], channel_data[j], 
                channel_ids[i], channel_ids[j]);
            
            // Update overall result
            result.all_channels_agree &= pair_result.channels_agree;
            result.max_deviation = std::max(result.max_deviation, pair_result.max_deviation);
            
            // Add pair result to list
            result.pair_results.push_back(pair_result);
            
            // Update statistics
            updateComparisonStatistics(channel_ids[i], channel_ids[j], pair_result);
        }
    }
    
    // Calculate comparison duration
    auto comparison_end = std::chrono::steady_clock::now();
    result.comparison_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        comparison_end - comparison_start).count();
    
    // Update global statistics
    total_comparisons_++;
    if (!result.all_channels_agree) {
        total_mismatches_++;
    }
    double current_max = max_deviation_detected_.load();
    while (result.max_deviation > current_max &&
           !max_deviation_detected_.compare_exchange_weak(current_max, result.max_deviation)) {
    }
    
    // Store result for history
    {
        std::lock_guard<std::mutex> lock(mutex_);
        comparison_results_.push_back(result);
        if (comparison_results_.size() > MAX_HISTORY_SIZE) {
            comparison_results_.erase(comparison_results_.begin());
        }
    }
    
    // Log if mismatches detected
    if (!result.all_channels_agree) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Cross-channel comparison detected mismatches. Max deviation: " +
                      std::to_string(result.max_deviation));
    }
    
    return result;
}

ChannelPairComparison CrossChannelMonitor::compareChannelPair(
    const CrossChannelData& data_a,
    const CrossChannelData& data_b,
    int channel_a,
    int channel_b) {
    
    ChannelPairComparison result;
    result.channel_a = channel_a;
    result.channel_b = channel_b;
    result.channels_agree = true;
    result.max_deviation = 0.0;
    
    // Compare all critical parameters
    for (const auto& param : critical_parameters_) {
        ParameterComparison param_result = compareParameter(
            param, data_a, data_b, channel_a, channel_b);
        
        result.parameter_comparisons.push_back(param_result);
        result.channels_agree &= param_result.within_threshold;
        result.max_deviation = std::max(result.max_deviation, param_result.deviation);
        
        if (!param_result.within_threshold) {
            result.mismatched_parameters.push_back(param.name);
        }
    }
    
    return result;
}

ParameterComparison CrossChannelMonitor::compareParameter(
    const CriticalParameter& param,
    const CrossChannelData& data_a,
    const CrossChannelData& data_b,
    int channel_a,
    int channel_b) {
    
    ParameterComparison result;
    result.parameter_name = param.name;
    result.parameter_type = param.type;
    
    // Extract values based on parameter type
    double value_a = extractParameterValue(param, data_a);
    double value_b = extractParameterValue(param, data_b);
    
    result.value_a = value_a;
    result.value_b = value_b;
    
    // Calculate deviation
    if (param.type == ParameterType::ANGLE) {
        // Special handling for angular values (wrap-around)
        result.deviation = std::abs(normalizeAngleDifference(value_a - value_b));
    } else if (param.type == ParameterType::PERCENTAGE) {
        // Percentage deviation
        double avg = (std::abs(value_a) + std::abs(value_b)) / 2.0;
        if (avg > 0.0001) {
            result.deviation = std::abs(value_a - value_b) / avg;
        } else {
            result.deviation = std::abs(value_a - value_b);
        }
    } else {
        // Absolute deviation
        result.deviation = std::abs(value_a - value_b);
    }
    
    // Get threshold for this parameter
    double threshold = getThresholdForParameter(param);
    result.threshold = threshold;
    result.within_threshold = (result.deviation <= threshold);
    
    // Calculate criticality based on how close to threshold
    if (result.deviation > threshold) {
        result.criticality = ParameterCriticality::CRITICAL;
    } else if (result.deviation > threshold * 0.8) {
        result.criticality = ParameterCriticality::WARNING;
    } else if (result.deviation > threshold * 0.5) {
        result.criticality = ParameterCriticality::CAUTION;
    } else {
        result.criticality = ParameterCriticality::NORMAL;
    }
    
    return result;
}

double CrossChannelMonitor::extractParameterValue(
    const CriticalParameter& param,
    const CrossChannelData& data) {

    // Extract value based on parameter ID
    switch (param.id) {
        // Control commands
        case PARAM_ELEVATOR_CMD:
            return data.commands.elevator;
        case PARAM_AILERON_CMD:
            return data.commands.aileron;
        case PARAM_RUDDER_CMD:
            return data.commands.rudder;
        case PARAM_THROTTLE_CMD:
            return data.commands.throttle;

        // Error signals
        case PARAM_PITCH_ERROR:
            return data.pitch_error;
        case PARAM_ROLL_ERROR:
            return data.roll_error;
        case PARAM_YAW_ERROR:
            return data.yaw_error;
        case PARAM_ALTITUDE_ERROR:
            return data.altitude_error;
        case PARAM_AIRSPEED_ERROR:
            return data.airspeed_error;

        // Integrator states
        case PARAM_PITCH_INTEGRATOR:
            return data.integrator_pitch;
        case PARAM_ROLL_INTEGRATOR:
            return data.integrator_roll;
        case PARAM_ALTITUDE_INTEGRATOR:
            return data.integrator_altitude;

        // Performance metrics
        case PARAM_COMPUTATION_TIME:
            return data.computation_time;
        case PARAM_CPU_LOAD:
            return data.cpu_load;

        // Mode command parameters
        // Requirement: SR-FCC-02 Cross-check mode commands between channels
        case PARAM_ACTIVE_MODE:
            return static_cast<double>(data.mode_commands.active_mode);
        case PARAM_TARGET_HEADING:
            return data.mode_commands.target_heading_deg;
        case PARAM_TARGET_TRACK:
            return data.mode_commands.target_track_deg;
        case PARAM_TARGET_BANK_ANGLE:
            return data.mode_commands.target_bank_angle_deg;
        case PARAM_TARGET_ALTITUDE:
            return data.mode_commands.target_altitude_ft;
        case PARAM_TARGET_VERTICAL_SPEED:
            return data.mode_commands.target_vertical_speed_fpm;
        case PARAM_TARGET_FPA:
            return data.mode_commands.target_flight_path_angle_deg;
        case PARAM_TARGET_AIRSPEED:
            return data.mode_commands.target_airspeed_kts;
        case PARAM_TARGET_MACH:
            return data.mode_commands.target_mach_number;

        // Armed mode states (convert boolean to double)
        case PARAM_ALTITUDE_CAPTURE_ARMED:
            return data.mode_commands.altitude_capture_armed ? 1.0 : 0.0;
        case PARAM_APPROACH_ARMED:
            return data.mode_commands.approach_armed ? 1.0 : 0.0;
        case PARAM_GLIDESLOPE_ARMED:
            return data.mode_commands.glideslope_armed ? 1.0 : 0.0;
        case PARAM_LOCALIZER_ARMED:
            return data.mode_commands.localizer_armed ? 1.0 : 0.0;
        case PARAM_VNAV_ARMED:
            return data.mode_commands.vnav_armed ? 1.0 : 0.0;
        case PARAM_LNAV_ARMED:
            return data.mode_commands.lnav_armed ? 1.0 : 0.0;
        case PARAM_MODE_TRANSITION:
            return data.mode_commands.mode_transition_in_progress ? 1.0 : 0.0;
        case PARAM_MODE_SEQUENCE:
            return static_cast<double>(data.mode_commands.mode_command_sequence);

        default:
            AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                        "Unknown parameter ID: " + std::to_string(param.id));
            return 0.0;
    }
}

double CrossChannelMonitor::getThresholdForParameter(const CriticalParameter& param) {
    // Return threshold based on parameter type and criticality
    switch (param.type) {
        case ParameterType::CONTROL_COMMAND:
            return thresholds_.control_command * param.nominal_value;
        case ParameterType::ERROR_SIGNAL:
            return thresholds_.error_signal * param.nominal_value;
        case ParameterType::INTEGRATOR_STATE:
            return thresholds_.integrator_state * param.nominal_value;
        case ParameterType::SENSOR_VALUE:
            return thresholds_.sensor_value * param.nominal_value;
        case ParameterType::TIMING:
            return thresholds_.computation_time;
        case ParameterType::PERCENTAGE:
            return thresholds_.cpu_load;
        case ParameterType::ANGLE:
            return param.tolerance;  // Use specific tolerance for angles

        // Mode command parameter types
        // Requirement: SR-FCC-02 Cross-check mode commands between channels
        case ParameterType::MODE_SELECTION:
            return 0.0;  // Mode selections must match exactly (discrete comparison)
        case ParameterType::ARMED_STATE:
            return 0.0;  // Armed states must match exactly (boolean comparison)
        case ParameterType::MODE_TARGET:
            return param.tolerance;  // Use parameter specific tolerance

        default:
            return param.tolerance;
    }
}

void CrossChannelMonitor::updateComparisonStatistics(
    int channel_a, 
    int channel_b,
    const ChannelPairComparison& comparison) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Create key for channel pair
    std::string pair_key = std::to_string(std::min(channel_a, channel_b)) + "_" +
                          std::to_string(std::max(channel_a, channel_b));
    
    auto& stats = channel_pair_statistics_[pair_key];
    stats.total_comparisons++;
    
    if (!comparison.channels_agree) {
        stats.total_mismatches++;
        stats.last_mismatch_time = std::chrono::steady_clock::now();
    }
    
    stats.max_deviation = std::max(stats.max_deviation, comparison.max_deviation);
    
    // Update rolling average
    double alpha = 0.1;  // Exponential moving average factor
    stats.avg_deviation = alpha * comparison.max_deviation + (1.0 - alpha) * stats.avg_deviation;
    
    // Update parameter-specific statistics
    for (const auto& param_comp : comparison.parameter_comparisons) {
        auto& param_stats = parameter_statistics_[param_comp.parameter_name];
        param_stats.total_comparisons++;
        
        if (!param_comp.within_threshold) {
            param_stats.threshold_violations++;
        }
        
        param_stats.max_deviation = std::max(param_stats.max_deviation, param_comp.deviation);
        param_stats.avg_deviation = alpha * param_comp.deviation + (1.0 - alpha) * param_stats.avg_deviation;
        
        // Track criticality distribution
        switch (param_comp.criticality) {
            case ParameterCriticality::CRITICAL:
                param_stats.critical_count++;
                break;
            case ParameterCriticality::WARNING:
                param_stats.warning_count++;
                break;
            case ParameterCriticality::CAUTION:
                param_stats.caution_count++;
                break;
            default:
                break;
        }
    }
}

CrossChannelStatistics CrossChannelMonitor::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    CrossChannelStatistics stats;
    stats.total_comparisons = total_comparisons_;
    stats.total_mismatches = total_mismatches_;
    
    if (total_comparisons_ > 0) {
        stats.mismatch_rate = static_cast<double>(total_mismatches_) / total_comparisons_;
    }
    
    stats.max_deviation_detected = max_deviation_detected_;
    
    // Calculate parameter-specific statistics
    for (const auto& [param_name, param_stats] : parameter_statistics_) {
        ParameterStatisticsSummary summary;
        summary.parameter_name = param_name;
        summary.violation_rate = 0.0;
        
        if (param_stats.total_comparisons > 0) {
            summary.violation_rate = static_cast<double>(param_stats.threshold_violations) / 
                                   param_stats.total_comparisons;
        }
        
        summary.max_deviation = param_stats.max_deviation;
        summary.avg_deviation = param_stats.avg_deviation;
        
        stats.parameter_summaries.push_back(summary);
    }
    
    // Sort by violation rate (highest first)
    std::sort(stats.parameter_summaries.begin(), stats.parameter_summaries.end(),
              [](const auto& a, const auto& b) {
                  return a.violation_rate > b.violation_rate;
              });
    
    return stats;
}

std::vector<std::string> CrossChannelMonitor::getParametersExceedingThreshold() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<std::string> exceeding_params;
    
    for (const auto& [param_name, param_stats] : parameter_statistics_) {
        if (param_stats.threshold_violations > 0) {
            exceeding_params.push_back(param_name);
        }
    }
    
    return exceeding_params;
}

void CrossChannelMonitor::setMonitoringEnabled(bool enabled) {
    monitoring_enabled_ = enabled;
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                std::string("Cross-channel monitoring ") + (enabled ? "enabled" : "disabled"));
}

void CrossChannelMonitor::setComparisonThresholds(const ComparisonThresholds& thresholds) {
    std::lock_guard<std::mutex> lock(mutex_);
    thresholds_ = thresholds;
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Updated cross-channel comparison thresholds");
}

void CrossChannelMonitor::initializeCriticalParameters() {
    // Define all critical parameters to monitor

    // Control commands (highest priority)
    critical_parameters_.push_back({
        PARAM_ELEVATOR_CMD, "elevator_command",
        ParameterType::CONTROL_COMMAND, 1.0, 0.02, true
    });
    critical_parameters_.push_back({
        PARAM_AILERON_CMD, "aileron_command",
        ParameterType::CONTROL_COMMAND, 1.0, 0.03, true
    });
    critical_parameters_.push_back({
        PARAM_RUDDER_CMD, "rudder_command",
        ParameterType::CONTROL_COMMAND, 1.0, 0.05, true
    });
    critical_parameters_.push_back({
        PARAM_THROTTLE_CMD, "throttle_command",
        ParameterType::CONTROL_COMMAND, 1.0, 0.04, true
    });

    // Error signals
    critical_parameters_.push_back({
        PARAM_PITCH_ERROR, "pitch_error",
        ParameterType::ERROR_SIGNAL, 10.0, 0.5, true
    });
    critical_parameters_.push_back({
        PARAM_ROLL_ERROR, "roll_error",
        ParameterType::ERROR_SIGNAL, 10.0, 0.5, true
    });
    critical_parameters_.push_back({
        PARAM_YAW_ERROR, "yaw_error",
        ParameterType::ERROR_SIGNAL, 10.0, 1.0, false
    });
    critical_parameters_.push_back({
        PARAM_ALTITUDE_ERROR, "altitude_error",
        ParameterType::ERROR_SIGNAL, 100.0, 5.0, true
    });
    critical_parameters_.push_back({
        PARAM_AIRSPEED_ERROR, "airspeed_error",
        ParameterType::ERROR_SIGNAL, 20.0, 2.0, true
    });

    // Integrator states
    critical_parameters_.push_back({
        PARAM_PITCH_INTEGRATOR, "pitch_integrator",
        ParameterType::INTEGRATOR_STATE, 5.0, 0.5, false
    });
    critical_parameters_.push_back({
        PARAM_ROLL_INTEGRATOR, "roll_integrator",
        ParameterType::INTEGRATOR_STATE, 5.0, 0.5, false
    });
    critical_parameters_.push_back({
        PARAM_ALTITUDE_INTEGRATOR, "altitude_integrator",
        ParameterType::INTEGRATOR_STATE, 10.0, 1.0, false
    });

    // Performance metrics
    critical_parameters_.push_back({
        PARAM_COMPUTATION_TIME, "computation_time",
        ParameterType::TIMING, 20.0, 2.0, false
    });
    critical_parameters_.push_back({
        PARAM_CPU_LOAD, "cpu_load",
        ParameterType::PERCENTAGE, 70.0, 5.0, false
    });

    // Mode command parameters (safety critical for detecting mode discrepancies)
    // Requirement: SR-FCC-02 Cross-check logic comparing critical parameters
    // Requirement: IR-FCC-05 Cross-channel communication for redundancy voting

    // Active mode selection (discrete comparison, must match exactly)
    critical_parameters_.push_back({
        PARAM_ACTIVE_MODE, "active_mode",
        ParameterType::MODE_SELECTION, 0.0, 0.0, true  // Zero tolerance for mode mismatch
    });

    // Lateral mode command targets
    critical_parameters_.push_back({
        PARAM_TARGET_HEADING, "target_heading",
        ParameterType::ANGLE, 360.0, 0.5, true  // 0.5 degrees tolerance
    });
    critical_parameters_.push_back({
        PARAM_TARGET_TRACK, "target_track",
        ParameterType::ANGLE, 360.0, 0.5, true  // 0.5 degrees tolerance
    });
    critical_parameters_.push_back({
        PARAM_TARGET_BANK_ANGLE, "target_bank_angle",
        ParameterType::MODE_TARGET, 45.0, 0.5, true  // 0.5 degrees tolerance
    });

    // Vertical mode command targets
    critical_parameters_.push_back({
        PARAM_TARGET_ALTITUDE, "target_altitude",
        ParameterType::MODE_TARGET, 45000.0, 10.0, true  // 10 feet tolerance
    });
    critical_parameters_.push_back({
        PARAM_TARGET_VERTICAL_SPEED, "target_vertical_speed",
        ParameterType::MODE_TARGET, 6000.0, 50.0, true  // 50 fpm tolerance
    });
    critical_parameters_.push_back({
        PARAM_TARGET_FPA, "target_flight_path_angle",
        ParameterType::MODE_TARGET, 15.0, 0.1, true  // 0.1 degrees tolerance
    });

    // Speed mode command targets
    critical_parameters_.push_back({
        PARAM_TARGET_AIRSPEED, "target_airspeed",
        ParameterType::MODE_TARGET, 500.0, 1.0, true  // 1 knot tolerance
    });
    critical_parameters_.push_back({
        PARAM_TARGET_MACH, "target_mach",
        ParameterType::MODE_TARGET, 1.0, 0.005, true  // 0.005 Mach tolerance
    });

    // Armed mode states (boolean comparison, must match exactly)
    critical_parameters_.push_back({
        PARAM_ALTITUDE_CAPTURE_ARMED, "altitude_capture_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });
    critical_parameters_.push_back({
        PARAM_APPROACH_ARMED, "approach_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });
    critical_parameters_.push_back({
        PARAM_GLIDESLOPE_ARMED, "glideslope_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });
    critical_parameters_.push_back({
        PARAM_LOCALIZER_ARMED, "localizer_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });
    critical_parameters_.push_back({
        PARAM_VNAV_ARMED, "vnav_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });
    critical_parameters_.push_back({
        PARAM_LNAV_ARMED, "lnav_armed",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });

    // Mode transition state
    critical_parameters_.push_back({
        PARAM_MODE_TRANSITION, "mode_transition_in_progress",
        ParameterType::ARMED_STATE, 1.0, 0.0, true  // Zero tolerance
    });

    // Mode command sequence (detect missed mode updates)
    critical_parameters_.push_back({
        PARAM_MODE_SEQUENCE, "mode_command_sequence",
        ParameterType::MODE_SELECTION, 0.0, 1.0, false  // Allow 1 sequence difference
    });
}

double CrossChannelMonitor::normalizeAngleDifference(double angle_diff) {
    // Normalize angle difference to [-180, 180]
    while (angle_diff > 180.0) angle_diff -= 360.0;
    while (angle_diff < -180.0) angle_diff += 360.0;
    return angle_diff;
}

std::string CrossChannelMonitor::generateComparisonReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::stringstream report;
    report << "=== Cross-Channel Comparison Report ===\n";
    report << "Total Comparisons: " << total_comparisons_ << "\n";
    report << "Total Mismatches: " << total_mismatches_ << "\n";
    report << "Mismatch Rate: " << std::fixed << std::setprecision(2) 
           << (total_comparisons_ > 0 ? (100.0 * total_mismatches_ / total_comparisons_) : 0.0) << "%\n";
    report << "Max Deviation Detected: " << std::fixed << std::setprecision(4) 
           << max_deviation_detected_ << "\n\n";
    
    report << "Parameter Statistics:\n";
    report << std::left << std::setw(25) << "Parameter" 
           << std::right << std::setw(15) << "Violations" 
           << std::setw(15) << "Max Dev" 
           << std::setw(15) << "Avg Dev" << "\n";
    report << std::string(70, '-') << "\n";
    
    for (const auto& [param_name, stats] : parameter_statistics_) {
        if (stats.total_comparisons > 0) {
            report << std::left << std::setw(25) << param_name
                   << std::right << std::setw(15) << stats.threshold_violations
                   << std::setw(15) << std::fixed << std::setprecision(4) << stats.max_deviation
                   << std::setw(15) << std::fixed << std::setprecision(4) << stats.avg_deviation
                   << "\n";
        }
    }
    
    return report.str();
}

} // namespace ap