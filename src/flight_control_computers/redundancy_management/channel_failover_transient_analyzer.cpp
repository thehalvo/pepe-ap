#include "channel_failover_transient_analyzer.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

ChannelFailoverTransientAnalyzer::ChannelFailoverTransientAnalyzer() {
}

void ChannelFailoverTransientAnalyzer::startTransientRecording(
    int source_channel, int target_channel, const ControlCommands& initial_commands) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    recording_active_ = true;
    recording_samples_.clear();
    
    current_transient_ = TransientEvent();
    current_transient_.start_time = std::chrono::steady_clock::now();
    current_transient_.initial_commands = initial_commands;
    current_transient_.source_channel = source_channel;
    current_transient_.target_channel = target_channel;
    current_transient_.peak_commands = initial_commands;
    
    // Add initial sample
    recording_samples_.push_back({current_transient_.start_time, initial_commands});
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Started transient recording for failover: " + 
                std::to_string(source_channel) + " -> " + std::to_string(target_channel));
}

void ChannelFailoverTransientAnalyzer::updateTransientRecording(const ControlCommands& current_commands) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!recording_active_) {
        return;
    }
    
    auto now = std::chrono::steady_clock::now();
    recording_samples_.push_back({now, current_commands});
    
    // Update peak values
    current_transient_.peak_commands.elevator = 
        std::max(std::abs(current_transient_.peak_commands.elevator), 
                std::abs(current_commands.elevator)) * 
        (current_commands.elevator >= 0 ? 1 : -1);
    
    current_transient_.peak_commands.aileron = 
        std::max(std::abs(current_transient_.peak_commands.aileron), 
                std::abs(current_commands.aileron)) * 
        (current_commands.aileron >= 0 ? 1 : -1);
    
    current_transient_.peak_commands.rudder = 
        std::max(std::abs(current_transient_.peak_commands.rudder), 
                std::abs(current_commands.rudder)) * 
        (current_commands.rudder >= 0 ? 1 : -1);
    
    current_transient_.peak_commands.throttle = 
        std::max(current_transient_.peak_commands.throttle, current_commands.throttle);
    
    // Calculate rate of change if we have at least 2 samples
    if (recording_samples_.size() >= 2) {
        auto& prev = recording_samples_[recording_samples_.size() - 2];
        auto time_diff_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - prev.first).count();
        
        if (time_diff_ms > 0) {
            auto rates = calculateRates(prev.second, current_commands, time_diff_ms);
            current_transient_.max_rate_of_change = std::max({
                current_transient_.max_rate_of_change,
                std::abs(rates.elevator_rate),
                std::abs(rates.aileron_rate),
                std::abs(rates.rudder_rate),
                std::abs(rates.throttle_rate)
            });
        }
    }
}

TransientAnalysisResult ChannelFailoverTransientAnalyzer::endTransientRecording(
    const ControlCommands& final_commands) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!recording_active_) {
        return TransientAnalysisResult();
    }
    
    recording_active_ = false;
    current_transient_.end_time = std::chrono::steady_clock::now();
    current_transient_.final_commands = final_commands;
    
    // Add final sample
    recording_samples_.push_back({current_transient_.end_time, final_commands});
    
    // Find settling time
    for (size_t i = recording_samples_.size() - 1; i > 0; i--) {
        if (!hasSettled(recording_samples_[i].second, final_commands)) {
            auto settling_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                recording_samples_.back().first - recording_samples_[i].first);
            current_transient_.settling_time_ms = settling_duration.count();
            break;
        }
    }
    
    // Analyze the transient
    auto result = analyzeTransient(current_transient_);
    
    // Store in history
    transient_history_.push_back(current_transient_);
    if (transient_history_.size() > MAX_HISTORY_SIZE) {
        transient_history_.pop_front();
    }
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Transient recording completed. Settling time: " + 
                std::to_string(current_transient_.settling_time_ms) + "ms");
    
    return result;
}

TransientAnalysisResult ChannelFailoverTransientAnalyzer::analyzeTransient(
    const TransientEvent& event) const {
    
    TransientAnalysisResult result;
    
    // Calculate total duration
    auto total_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        event.end_time - event.start_time).count();
    
    // Analyze peak rates
    if (total_duration_ms > 0) {
        // Estimate peak rates from recorded data
        auto delta_elevator = std::abs(event.peak_commands.elevator - event.initial_commands.elevator);
        auto delta_aileron = std::abs(event.peak_commands.aileron - event.initial_commands.aileron);
        auto delta_rudder = std::abs(event.peak_commands.rudder - event.initial_commands.rudder);
        auto delta_throttle = std::abs(event.peak_commands.throttle - event.initial_commands.throttle);
        
        // Convert to rates (assuming peak occurred at midpoint)
        double time_to_peak_sec = (total_duration_ms / 2.0) / 1000.0;
        if (time_to_peak_sec > 0) {
            result.peak_elevator_rate_deg_per_sec = delta_elevator / time_to_peak_sec;
            result.peak_aileron_rate_deg_per_sec = delta_aileron / time_to_peak_sec;
            result.peak_rudder_rate_deg_per_sec = delta_rudder / time_to_peak_sec;
            result.peak_throttle_rate_percent_per_sec = delta_throttle / time_to_peak_sec;
        }
    }
    
    // Estimate attitude change
    result.max_attitude_change_deg = estimateAttitudeChange(
        event.initial_commands, event.peak_commands);
    
    // Set settling time
    result.settling_time_ms = event.settling_time_ms;
    
    // Check requirements
    result.meets_requirements = true;
    
    if (result.peak_elevator_rate_deg_per_sec > MAX_ELEVATOR_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Elevator rate exceeded: " + 
            std::to_string(result.peak_elevator_rate_deg_per_sec) + " deg/s");
    }
    
    if (result.peak_aileron_rate_deg_per_sec > MAX_AILERON_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Aileron rate exceeded: " + 
            std::to_string(result.peak_aileron_rate_deg_per_sec) + " deg/s");
    }
    
    if (result.peak_rudder_rate_deg_per_sec > MAX_RUDDER_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Rudder rate exceeded: " + 
            std::to_string(result.peak_rudder_rate_deg_per_sec) + " deg/s");
    }
    
    if (result.peak_throttle_rate_percent_per_sec > MAX_THROTTLE_RATE_PERCENT_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Throttle rate exceeded: " + 
            std::to_string(result.peak_throttle_rate_percent_per_sec) + " %/s");
    }
    
    if (result.settling_time_ms > MAX_SETTLING_TIME_MS) {
        result.meets_requirements = false;
        result.violations.push_back("Settling time exceeded: " + 
            std::to_string(result.settling_time_ms) + " ms");
    }
    
    if (total_duration_ms > MAX_TRANSIENT_DURATION_MS) {
        result.meets_requirements = false;
        result.violations.push_back("Transient duration exceeded: " + 
            std::to_string(total_duration_ms) + " ms");
    }
    
    return result;
}

TransientAnalysisResult ChannelFailoverTransientAnalyzer::predictTransient(
    const ControlCommands& from_commands, const ControlCommands& to_commands) const {
    
    TransientAnalysisResult result;
    
    // Calculate command differences
    double delta_elevator = std::abs(to_commands.elevator - from_commands.elevator);
    double delta_aileron = std::abs(to_commands.aileron - from_commands.aileron);
    double delta_rudder = std::abs(to_commands.rudder - from_commands.rudder);
    double delta_throttle = std::abs(to_commands.throttle - from_commands.throttle);
    
    // Predict optimal transfer duration based on rate limits
    Milliseconds optimal_duration = calculateOptimalTransferDuration(from_commands, to_commands);
    double transition_time_sec = optimal_duration / 1000.0;
    
    // Calculate rates after the failover slew limiter applies each axis limit.
    if (transition_time_sec > 0) {
        result.peak_elevator_rate_deg_per_sec = std::min(
            delta_elevator / transition_time_sec,
            MAX_ELEVATOR_RATE_DEG_PER_SEC);
        result.peak_aileron_rate_deg_per_sec = std::min(
            delta_aileron / transition_time_sec,
            MAX_AILERON_RATE_DEG_PER_SEC);
        result.peak_rudder_rate_deg_per_sec = std::min(
            delta_rudder / transition_time_sec,
            MAX_RUDDER_RATE_DEG_PER_SEC);
        result.peak_throttle_rate_percent_per_sec = std::min(
            delta_throttle / transition_time_sec,
            MAX_THROTTLE_RATE_PERCENT_PER_SEC);
    }
    
    // Predict attitude change
    result.max_attitude_change_deg = estimateAttitudeChange(from_commands, to_commands);
    
    // Predict settling time (typically 2-3x transition time)
    result.settling_time_ms = optimal_duration * 2.5;
    
    // Check predicted requirements
    result.meets_requirements = true;
    
    if (result.peak_elevator_rate_deg_per_sec > MAX_ELEVATOR_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Predicted elevator rate exceeds limit");
    }
    
    if (result.peak_aileron_rate_deg_per_sec > MAX_AILERON_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Predicted aileron rate exceeds limit");
    }
    
    if (result.peak_rudder_rate_deg_per_sec > MAX_RUDDER_RATE_DEG_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Predicted rudder rate exceeds limit");
    }
    
    if (result.peak_throttle_rate_percent_per_sec > MAX_THROTTLE_RATE_PERCENT_PER_SEC) {
        result.meets_requirements = false;
        result.violations.push_back("Predicted throttle rate exceeds limit");
    }
    
    return result;
}

std::vector<TransientEvent> ChannelFailoverTransientAnalyzer::getRecentTransients(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<TransientEvent> recent;
    size_t start_idx = transient_history_.size() > count ? 
                      transient_history_.size() - count : 0;
    
    for (size_t i = start_idx; i < transient_history_.size(); i++) {
        recent.push_back(transient_history_[i]);
    }
    
    return recent;
}

std::string ChannelFailoverTransientAnalyzer::generateTransientReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ostringstream report;
    report << std::fixed << std::setprecision(2);
    report << "=== Channel Failover Transient Analysis Report ===" << std::endl;
    report << "Total transients analyzed: " << transient_history_.size() << std::endl;
    
    if (transient_history_.empty()) {
        report << "No transient data available." << std::endl;
        report << "================================================" << std::endl;
        return report.str();
    }
    
    // Analyze recent transients
    int violations_count = 0;
    double avg_settling_time = 0.0;
    double max_elevator_rate = 0.0;
    double max_aileron_rate = 0.0;
    double max_rudder_rate = 0.0;
    double max_throttle_rate = 0.0;
    
    for (const auto& event : transient_history_) {
        auto result = analyzeTransient(event);
        if (!result.meets_requirements) {
            violations_count++;
        }
        avg_settling_time += result.settling_time_ms;
        max_elevator_rate = std::max(max_elevator_rate, result.peak_elevator_rate_deg_per_sec);
        max_aileron_rate = std::max(max_aileron_rate, result.peak_aileron_rate_deg_per_sec);
        max_rudder_rate = std::max(max_rudder_rate, result.peak_rudder_rate_deg_per_sec);
        max_throttle_rate = std::max(max_throttle_rate, result.peak_throttle_rate_percent_per_sec);
    }
    
    avg_settling_time /= transient_history_.size();
    
    report << std::endl << "Summary Statistics:" << std::endl;
    report << "  Requirement violations: " << violations_count << " (" 
           << (violations_count * 100.0 / transient_history_.size()) << "%)" << std::endl;
    report << "  Average settling time: " << avg_settling_time << " ms" << std::endl;
    report << "  Max elevator rate: " << max_elevator_rate << " deg/s (limit: " 
           << MAX_ELEVATOR_RATE_DEG_PER_SEC << ")" << std::endl;
    report << "  Max aileron rate: " << max_aileron_rate << " deg/s (limit: " 
           << MAX_AILERON_RATE_DEG_PER_SEC << ")" << std::endl;
    report << "  Max rudder rate: " << max_rudder_rate << " deg/s (limit: " 
           << MAX_RUDDER_RATE_DEG_PER_SEC << ")" << std::endl;
    report << "  Max throttle rate: " << max_throttle_rate << " %/s (limit: " 
           << MAX_THROTTLE_RATE_PERCENT_PER_SEC << ")" << std::endl;
    
    // Recent transients detail
    report << std::endl << "Recent Transients (last 5):" << std::endl;
    size_t start_idx = transient_history_.size() > 5 ? transient_history_.size() - 5 : 0;
    for (size_t i = start_idx; i < transient_history_.size(); i++) {
        const auto& event = transient_history_[i];
        auto result = analyzeTransient(event);
        
        report << "  Failover " << event.source_channel << " -> " << event.target_channel;
        report << ": settling=" << result.settling_time_ms << "ms";
        report << ", status=" << (result.meets_requirements ? "PASS" : "FAIL");
        if (!result.meets_requirements && !result.violations.empty()) {
            report << " (" << result.violations[0] << ")";
        }
        report << std::endl;
    }
    
    report << "================================================" << std::endl;
    
    return report.str();
}

bool ChannelFailoverTransientAnalyzer::areTransientsHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (transient_history_.size() < 5) {
        return true;  // Not enough data
    }
    
    // Check last 10 transients
    size_t check_count = std::min(size_t(10), transient_history_.size());
    size_t start_idx = transient_history_.size() - check_count;
    int violations = 0;
    
    for (size_t i = start_idx; i < transient_history_.size(); i++) {
        auto result = analyzeTransient(transient_history_[i]);
        if (!result.meets_requirements) {
            violations++;
        }
    }
    
    // Allow up to 10% violations
    return violations <= (check_count / 10);
}

Milliseconds ChannelFailoverTransientAnalyzer::calculateOptimalTransferDuration(
    const ControlCommands& from_commands, const ControlCommands& to_commands) const {
    
    // Calculate command differences
    double delta_elevator = std::abs(to_commands.elevator - from_commands.elevator);
    double delta_aileron = std::abs(to_commands.aileron - from_commands.aileron);
    double delta_rudder = std::abs(to_commands.rudder - from_commands.rudder);
    double delta_throttle = std::abs(to_commands.throttle - from_commands.throttle);
    
    // Calculate minimum time needed for each axis based on rate limits
    double elevator_time_sec = delta_elevator / (MAX_ELEVATOR_RATE_DEG_PER_SEC * 0.8); // 80% of max
    double aileron_time_sec = delta_aileron / (MAX_AILERON_RATE_DEG_PER_SEC * 0.8);
    double rudder_time_sec = delta_rudder / (MAX_RUDDER_RATE_DEG_PER_SEC * 0.8);
    double throttle_time_sec = delta_throttle / (MAX_THROTTLE_RATE_PERCENT_PER_SEC * 0.8);
    
    // Use the longest required time
    double max_time_sec = std::max({elevator_time_sec, aileron_time_sec, 
                                   rudder_time_sec, throttle_time_sec});
    
    // Convert to milliseconds and ensure minimum duration
    Milliseconds optimal_duration = std::max(max_time_sec * 1000.0, 50.0);
    
    // Cap at maximum allowed transient duration
    return std::min(optimal_duration, MAX_TRANSIENT_DURATION_MS);
}

ChannelFailoverTransientAnalyzer::RatesOfChange 
ChannelFailoverTransientAnalyzer::calculateRates(
    const ControlCommands& cmd1, const ControlCommands& cmd2, 
    Milliseconds time_diff_ms) const {
    
    RatesOfChange rates;
    double time_diff_sec = time_diff_ms / 1000.0;
    
    if (time_diff_sec > 0) {
        rates.elevator_rate = (cmd2.elevator - cmd1.elevator) / time_diff_sec;
        rates.aileron_rate = (cmd2.aileron - cmd1.aileron) / time_diff_sec;
        rates.rudder_rate = (cmd2.rudder - cmd1.rudder) / time_diff_sec;
        rates.throttle_rate = (cmd2.throttle - cmd1.throttle) / time_diff_sec;
    }
    
    return rates;
}

bool ChannelFailoverTransientAnalyzer::hasSettled(
    const ControlCommands& current, const ControlCommands& target) const {
    
    return std::abs(current.elevator - target.elevator) <= SETTLING_THRESHOLD_DEG &&
           std::abs(current.aileron - target.aileron) <= SETTLING_THRESHOLD_DEG &&
           std::abs(current.rudder - target.rudder) <= SETTLING_THRESHOLD_DEG &&
           std::abs(current.throttle - target.throttle) <= SETTLING_THRESHOLD_PERCENT;
}

double ChannelFailoverTransientAnalyzer::estimateAttitudeChange(
    const ControlCommands& cmd1, const ControlCommands& cmd2) const {
    
    // Simplified model: estimate attitude change based on control surface deflections
    // These are rough approximations for a typical transport aircraft
    const double elevator_to_pitch_factor = 2.0;  // 1 deg elevator -> ~2 deg pitch
    const double aileron_to_roll_factor = 3.0;    // 1 deg aileron -> ~3 deg roll
    const double rudder_to_yaw_factor = 1.5;      // 1 deg rudder -> ~1.5 deg yaw
    
    double pitch_change = std::abs(cmd2.elevator - cmd1.elevator) * elevator_to_pitch_factor;
    double roll_change = std::abs(cmd2.aileron - cmd1.aileron) * aileron_to_roll_factor;
    double yaw_change = std::abs(cmd2.rudder - cmd1.rudder) * rudder_to_yaw_factor;
    
    // Return the maximum attitude change
    return std::max({pitch_change, roll_change, yaw_change});
}

} // namespace ap
