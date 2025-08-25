#ifndef WORST_CASE_EXECUTION_VALIDATOR_H
#define WORST_CASE_EXECUTION_VALIDATOR_H

#include "ap_types.h"
#include "fault_detector.h"
#include "automatic_channel_switching.h"
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief DO-178C timing requirements structure
 */
struct TimingRequirements {
    Milliseconds max_cycle_time_ms;         // FCC iteration cycle (20ms)
    Milliseconds max_sensor_to_actuator_ms; // Total loop delay (40ms)
    Milliseconds max_fault_detection_ms;    // Fault detection (100ms)
    Milliseconds max_channel_switch_ms;     // Channel switch (100ms)
    double max_cpu_utilization;             // CPU utilization (70%)
    double max_jitter_percentage;           // Timing jitter (5%)
};

/**
 * @brief Timing measurement record
 */
struct TimingMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds value;
    FlightPhase flight_phase;
    AutopilotMode autopilot_mode;
    bool meets_requirement;
};

/**
 * @brief Fault detection timing measurement
 */
struct FaultDetectionMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds detection_time;
    FaultSeverity severity;
    bool meets_requirement;
};

/**
 * @brief Channel switch timing measurement
 */
struct ChannelSwitchMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    Milliseconds switch_time;
    SwitchUrgency urgency;
    bool meets_requirement;
};

/**
 * @brief CPU utilization measurement
 */
struct CpuMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    double cpu_percentage;
    FlightPhase flight_phase;
    bool meets_requirement;
};

/**
 * @brief Jitter measurement
 */
struct JitterMeasurement {
    std::chrono::steady_clock::time_point timestamp;
    double jitter_percentage;
    std::string loop_name;
    bool meets_requirement;
};

/**
 * @brief Worst-case metrics collection
 */
struct WorstCaseMetrics {
    // Cycle time worst case
    Milliseconds cycle_time_ms = 0.0;
    FlightPhase cycle_time_phase = FlightPhase::GROUND;
    AutopilotMode cycle_time_mode = AutopilotMode::NONE;
    std::chrono::steady_clock::time_point cycle_time_timestamp;
    
    // Latency worst case
    Milliseconds sensor_to_actuator_ms = 0.0;
    FlightPhase latency_phase = FlightPhase::GROUND;
    std::chrono::steady_clock::time_point latency_timestamp;
    
    // Fault detection worst case
    Milliseconds fault_detection_ms = 0.0;
    FaultSeverity fault_severity = FaultSeverity::NONE;
    std::chrono::steady_clock::time_point fault_detection_timestamp;
    
    // Channel switch worst case
    Milliseconds channel_switch_ms = 0.0;
    SwitchUrgency switch_urgency = SwitchUrgency::LOW;
    std::chrono::steady_clock::time_point channel_switch_timestamp;
    
    // CPU utilization worst case
    double cpu_utilization = 0.0;
    FlightPhase cpu_phase = FlightPhase::GROUND;
    std::chrono::steady_clock::time_point cpu_timestamp;
    
    // Jitter worst case
    double jitter_percentage = 0.0;
    std::string jitter_loop_name;
    std::chrono::steady_clock::time_point jitter_timestamp;
};

/**
 * @brief WCET validation statistics
 */
struct WCETStatistics {
    uint64_t total_samples;
    uint64_t total_violations;
    
    // Cycle time statistics
    uint64_t cycle_time_violations;
    double avg_cycle_time;
    double cycle_time_95th_percentile;
    double cycle_time_99th_percentile;
    
    // Latency statistics
    uint64_t latency_violations;
    double avg_latency;
    double latency_95th_percentile;
    double latency_99th_percentile;
    
    // Other violation counts
    uint64_t fault_detection_violations;
    uint64_t channel_switch_violations;
    uint64_t cpu_violations;
    uint64_t jitter_violations;
};

/**
 * @brief WCET analysis results
 */
struct WCETAnalysis {
    std::chrono::system_clock::time_point timestamp;
    WorstCaseMetrics worst_case_metrics;
    WCETStatistics statistics;
    bool all_requirements_met;
    double cycle_time_trend;  // Positive = increasing
    std::vector<FlightPhase> critical_flight_phases;
    std::vector<AutopilotMode> critical_autopilot_modes;
    std::vector<std::string> recommendations;
};

/**
 * @brief Worst-Case Execution Time (WCET) Validator
 * 
 * Implements comprehensive timing validation for DO-178C compliance.
 * Tracks and validates all critical timing requirements including:
 * - FCC iteration cycle time (20ms)
 * - Sensor-to-actuator latency (40ms)
 * - Fault detection timing (100ms)
 * - Channel switch timing (100ms)
 * - CPU utilization (70%)
 * - Timing jitter (5%)
 * 
 * Features:
 * - Real-time timing measurement and validation
 * - Worst-case metric tracking
 * - Statistical analysis (percentiles, trends)
 * - DO-178C compliance reporting
 * - Critical condition identification
 * - Performance recommendations
 * 
 * Requirements addressed:
 * - FCC-2.1: FCC iteration cycle within 20ms
 * - FCC-2.2: Total loop delay within 40ms
 * - FCC-2.3: CPU utilization below 70%
 * - FCC-2.5: Control loop jitter below 5%
 * - FCC-3.2: Fault detection within 100ms
 * 
 * DAL: A (required for certification evidence)
 */
class WorstCaseExecutionValidator {
public:
    WorstCaseExecutionValidator();
    ~WorstCaseExecutionValidator() = default;
    
    /**
     * @brief Initialize the WCET validator
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Record FCC cycle time measurement
     * @param cycle_time Measured cycle time in milliseconds
     * @param flight_phase Current flight phase
     * @param mode Current autopilot mode
     */
    void recordCycleTime(Milliseconds cycle_time, 
                        FlightPhase flight_phase,
                        AutopilotMode mode);
    
    /**
     * @brief Record sensor-to-actuator latency
     * @param latency Measured latency in milliseconds
     * @param flight_phase Current flight phase
     */
    void recordSensorToActuatorLatency(Milliseconds latency,
                                      FlightPhase flight_phase);
    
    /**
     * @brief Record fault detection time
     * @param detection_time Time taken to detect fault
     * @param severity Fault severity level
     */
    void recordFaultDetectionTime(Milliseconds detection_time,
                                 FaultSeverity severity);
    
    /**
     * @brief Record channel switch time
     * @param switch_time Time taken to switch channels
     * @param urgency Switch urgency level
     */
    void recordChannelSwitchTime(Milliseconds switch_time,
                                SwitchUrgency urgency);
    
    /**
     * @brief Record CPU utilization
     * @param cpu_percentage CPU utilization percentage
     * @param flight_phase Current flight phase
     */
    void recordCpuUtilization(double cpu_percentage,
                             FlightPhase flight_phase);
    
    /**
     * @brief Record timing jitter
     * @param jitter_percentage Jitter as percentage of nominal
     * @param loop_name Name of control loop
     */
    void recordJitter(double jitter_percentage,
                     const std::string& loop_name);
    
    /**
     * @brief Get worst-case metrics
     * @return Current worst-case measurements
     */
    WorstCaseMetrics getWorstCaseMetrics() const;
    
    /**
     * @brief Get validation statistics
     * @return Current statistics
     */
    WCETStatistics getStatistics() const;
    
    /**
     * @brief Perform comprehensive WCET analysis
     * @return Analysis results with trends and recommendations
     */
    WCETAnalysis performAnalysis() const;
    
    /**
     * @brief Generate DO-178C compliance report
     * @return Formatted report string
     */
    std::string generateReport() const;
    
    /**
     * @brief Check if all timing requirements are met
     * @return True if all requirements met, false otherwise
     */
    bool allRequirementsMet() const {
        return violations_detected_ == 0;
    }
    
    /**
     * @brief Get current timing requirements
     * @return Timing requirements structure
     */
    TimingRequirements getRequirements() const {
        return requirements_;
    }
    
    /**
     * @brief Set custom timing requirements
     * @param requirements New timing requirements
     */
    void setRequirements(const TimingRequirements& requirements) {
        requirements_ = requirements;
    }
    
    /**
     * @brief Enable/disable validation
     * @param enabled True to enable, false to disable
     */
    void setValidationEnabled(bool enabled) {
        validation_enabled_ = enabled;
    }
    
    /**
     * @brief Clear all measurements and reset statistics
     */
    void reset() {
        std::lock_guard<std::mutex> lock(mutex_);
        cycle_measurements_.clear();
        latency_measurements_.clear();
        fault_detection_measurements_.clear();
        channel_switch_measurements_.clear();
        cpu_measurements_.clear();
        jitter_measurements_.clear();
        worst_case_metrics_ = WorstCaseMetrics();
        sample_count_ = 0;
        violations_detected_ = 0;
    }

private:
    /**
     * @brief Calculate average of values
     * @param values Vector of values
     * @return Average value
     */
    double calculateAverage(const std::vector<double>& values) const;
    
    /**
     * @brief Calculate percentile of values
     * @param values Vector of values
     * @param percentile Percentile to calculate (0-100)
     * @return Percentile value
     */
    double calculatePercentile(const std::vector<double>& values, 
                              double percentile) const;
    
    /**
     * @brief Analyze trend in measurements
     * @param measurements Vector of timing measurements
     * @return Trend slope (positive = increasing)
     */
    double analyzeTrend(const std::vector<TimingMeasurement>& measurements) const;
    
    /**
     * @brief Generate recommendations based on analysis
     * @param analysis Current analysis results
     * @return Vector of recommendation strings
     */
    std::vector<std::string> generateRecommendations(const WCETAnalysis& analysis) const;
    
    /**
     * @brief Format timestamp for display
     * @param tp Time point to format
     * @return Formatted string
     */
    std::string formatTimestamp(const std::chrono::steady_clock::time_point& tp) const;
    std::string formatTimestamp(const std::chrono::system_clock::time_point& tp) const;
    
    /**
     * @brief Convert enums to strings
     */
    std::string flightPhaseToString(FlightPhase phase) const;
    std::string autopilotModeToString(AutopilotMode mode) const;
    std::string faultSeverityToString(FaultSeverity severity) const;
    std::string switchUrgencyToString(SwitchUrgency urgency) const;
    
    // Configuration
    std::atomic<bool> validation_enabled_;
    TimingRequirements requirements_;
    
    // Measurements storage
    mutable std::mutex mutex_;
    static constexpr size_t MAX_MEASUREMENTS = 10000;
    
    std::vector<TimingMeasurement> cycle_measurements_;
    std::vector<TimingMeasurement> latency_measurements_;
    std::vector<FaultDetectionMeasurement> fault_detection_measurements_;
    std::vector<ChannelSwitchMeasurement> channel_switch_measurements_;
    std::vector<CpuMeasurement> cpu_measurements_;
    std::vector<JitterMeasurement> jitter_measurements_;
    
    // Worst-case tracking
    WorstCaseMetrics worst_case_metrics_;
    
    // Statistics
    std::atomic<uint64_t> sample_count_;
    std::atomic<uint64_t> violations_detected_;
};

} // namespace ap

#endif // WORST_CASE_EXECUTION_VALIDATOR_H