#ifndef CHANNEL_FAILOVER_TRANSIENT_ANALYZER_H
#define CHANNEL_FAILOVER_TRANSIENT_ANALYZER_H

#include "ap_types.h"
#include "control_laws.h"
#include <chrono>
#include <vector>
#include <deque>
#include <string>
#include <mutex>

namespace ap {

/**
 * @brief Transient event data captured during failover
 */
struct TransientEvent {
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    ControlCommands initial_commands;
    ControlCommands final_commands;
    ControlCommands peak_commands;
    double max_rate_of_change = 0.0;
    Milliseconds settling_time_ms = 0.0;
    int source_channel = -1;
    int target_channel = -1;
    bool exceeded_threshold = false;
};

/**
 * @brief Analysis results for a failover transient
 */
struct TransientAnalysisResult {
    double peak_elevator_rate_deg_per_sec = 0.0;
    double peak_aileron_rate_deg_per_sec = 0.0;
    double peak_rudder_rate_deg_per_sec = 0.0;
    double peak_throttle_rate_percent_per_sec = 0.0;
    double max_attitude_change_deg = 0.0;
    Milliseconds settling_time_ms = 0.0;
    bool meets_requirements = true;
    std::vector<std::string> violations;
};

/**
 * @brief Analyzes transient behavior during channel failover
 * 
 * Ensures compliance with FCC requirements for smooth channel transitions
 * without significant transient disruptions.
 * 
 * DAL: A (critical for flight safety during failover)
 */
class ChannelFailoverTransientAnalyzer {
public:
    // Maximum allowed rates of change during failover
    static constexpr double MAX_ELEVATOR_RATE_DEG_PER_SEC = 10.0;
    static constexpr double MAX_AILERON_RATE_DEG_PER_SEC = 15.0;
    static constexpr double MAX_RUDDER_RATE_DEG_PER_SEC = 8.0;
    static constexpr double MAX_THROTTLE_RATE_PERCENT_PER_SEC = 20.0;
    
    // Maximum allowed transient duration
    static constexpr Milliseconds MAX_TRANSIENT_DURATION_MS = 100.0;
    static constexpr Milliseconds MAX_SETTLING_TIME_MS = 500.0;
    
    // Settling thresholds
    static constexpr double SETTLING_THRESHOLD_DEG = 0.5;
    static constexpr double SETTLING_THRESHOLD_PERCENT = 1.0;
    
    ChannelFailoverTransientAnalyzer();
    ~ChannelFailoverTransientAnalyzer() = default;
    
    /**
     * @brief Start recording a failover transient
     * @param source_channel Source channel ID
     * @param target_channel Target channel ID
     * @param initial_commands Commands before failover
     */
    void startTransientRecording(int source_channel, int target_channel,
                               const ControlCommands& initial_commands);
    
    /**
     * @brief Update transient recording with current commands
     * @param current_commands Current control commands during transient
     */
    void updateTransientRecording(const ControlCommands& current_commands);
    
    /**
     * @brief End transient recording and analyze
     * @param final_commands Final settled commands
     * @return Analysis results
     */
    TransientAnalysisResult endTransientRecording(const ControlCommands& final_commands);
    
    /**
     * @brief Analyze a completed transient event
     * @param event Transient event to analyze
     * @return Analysis results
     */
    TransientAnalysisResult analyzeTransient(const TransientEvent& event) const;
    
    /**
     * @brief Predict transient behavior for given failover
     * @param from_commands Commands from source channel
     * @param to_commands Commands from target channel
     * @return Predicted transient analysis
     */
    TransientAnalysisResult predictTransient(const ControlCommands& from_commands,
                                           const ControlCommands& to_commands) const;
    
    /**
     * @brief Get recent transient events
     * @param count Number of events to retrieve
     * @return Recent transient events
     */
    std::vector<TransientEvent> getRecentTransients(size_t count = 10) const;
    
    /**
     * @brief Generate transient analysis report
     * @return Formatted analysis report
     */
    std::string generateTransientReport() const;
    
    /**
     * @brief Check if recent transients meet requirements
     * @return true if all recent transients are within limits
     */
    bool areTransientsHealthy() const;
    
    /**
     * @brief Calculate recommended bumpless transfer duration
     * @param from_commands Commands from source channel
     * @param to_commands Commands from target channel
     * @return Recommended transfer duration in milliseconds
     */
    Milliseconds calculateOptimalTransferDuration(const ControlCommands& from_commands,
                                                 const ControlCommands& to_commands) const;

private:
    /**
     * @brief Calculate rate of change between commands
     * @param cmd1 First command set
     * @param cmd2 Second command set
     * @param time_diff_ms Time difference in milliseconds
     * @return Rates of change for each control surface
     */
    struct RatesOfChange {
        double elevator_rate;
        double aileron_rate;
        double rudder_rate;
        double throttle_rate;
    };
    
    RatesOfChange calculateRates(const ControlCommands& cmd1,
                                const ControlCommands& cmd2,
                                Milliseconds time_diff_ms) const;
    
    /**
     * @brief Check if commands have settled
     * @param current Current commands
     * @param target Target commands
     * @return true if settled within thresholds
     */
    bool hasSettled(const ControlCommands& current,
                   const ControlCommands& target) const;
    
    /**
     * @brief Estimate attitude change from control surface deflections
     * @param cmd1 Initial commands
     * @param cmd2 Final commands
     * @return Estimated maximum attitude change in degrees
     */
    double estimateAttitudeChange(const ControlCommands& cmd1,
                                const ControlCommands& cmd2) const;
    
    // Current recording state
    bool recording_active_ = false;
    TransientEvent current_transient_;
    std::vector<std::pair<std::chrono::steady_clock::time_point, ControlCommands>> recording_samples_;
    
    // Historical transient events
    std::deque<TransientEvent> transient_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 100;
    
    // Thread safety
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // CHANNEL_FAILOVER_TRANSIENT_ANALYZER_H