#ifndef STALL_PROTECTION_METRICS_H
#define STALL_PROTECTION_METRICS_H

#include "ap_types.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <deque>
#include <map>
#include <mutex>
#include <string>

namespace ap {

/**
 * @brief Stall protection activation event for metrics collection
 */
struct StallProtectionActivation {
    std::chrono::steady_clock::time_point timestamp;
    StallProtectionState state_triggered;
    double aoa_at_activation;
    double airspeed_at_activation;
    double margin_at_activation;
    bool was_nuisance;
    std::string trigger_reason;
    double duration_seconds;
    bool pilot_corrected;
};

/**
 * @brief AoA reduction rate enforcement event
 */
struct AoAReductionEvent {
    std::chrono::steady_clock::time_point timestamp;
    double initial_aoa;
    double target_reduction_rate;
    double achieved_reduction_rate;
    double enforcement_duration_seconds;
    bool met_requirement;
    double elevator_command_applied;
};

/**
 * @brief Margin validation event for certification tracking
 */
struct MarginValidationEvent {
    std::chrono::steady_clock::time_point timestamp;
    double airspeed_knots;
    double stall_speed_knots;
    double actual_margin_knots;
    double required_margin_knots;
    bool validation_passed;
    std::string enforcement_action;
};

/**
 * @brief FEP coordination event
 */
struct FEPCoordinationEvent {
    std::chrono::steady_clock::time_point timestamp;
    ProtectionSystem other_system;
    ProtectionPriority stall_priority;
    ProtectionPriority other_priority;
    bool stall_had_priority;
    std::string coordination_action;
    double command_modification_factor;
};

/**
 * @brief Comprehensive stall protection metrics collection
 * 
 * DAL: A (critical for certification compliance)
 */
class StallProtectionMetrics {
public:
    StallProtectionMetrics();
    ~StallProtectionMetrics() = default;
    
    /**
     * @brief Record a stall protection activation
     * @param activation Activation event details
     */
    void recordActivation(const StallProtectionActivation& activation);
    
    /**
     * @brief Record an AoA reduction rate enforcement event
     * @param event AoA reduction event details
     */
    void recordAoAReduction(const AoAReductionEvent& event);
    
    /**
     * @brief Record a margin validation event
     * @param event Margin validation details
     */
    void recordMarginValidation(const MarginValidationEvent& event);
    
    /**
     * @brief Record FEP coordination event
     * @param event Coordination event details
     */
    void recordFEPCoordination(const FEPCoordinationEvent& event);
    
    /**
     * @brief Mark an activation as nuisance
     * @param timestamp Timestamp of the activation to mark
     * @param reason Reason for nuisance classification
     */
    void markAsNuisance(std::chrono::steady_clock::time_point timestamp, const std::string& reason);
    
    /**
     * @brief Get nuisance activation rate
     * @param window_seconds Time window to consider
     * @return Nuisance rate as percentage of total activations
     */
    double getNuisanceRate(double window_seconds = 3600.0) const;
    
    /**
     * @brief Get average warning lead time before stall
     * @return Average lead time in seconds
     */
    double getAverageWarningLeadTime() const;
    
    /**
     * @brief Get AoA reduction rate compliance percentage
     * @return Compliance rate as percentage
     */
    double getAoAReductionCompliance() const;
    
    /**
     * @brief Get margin validation compliance percentage
     * @return Compliance rate as percentage
     */
    double getMarginValidationCompliance() const;
    
    /**
     * @brief Get FEP coordination effectiveness
     * @return Effectiveness score (0.0 to 1.0)
     */
    double getFEPCoordinationEffectiveness() const;
    
    /**
     * @brief Generate certification compliance report
     * @return Formatted report string
     */
    std::string generateComplianceReport() const;
    
    /**
     * @brief Get detailed metrics summary
     * @return Map of metric names to values
     */
    std::map<std::string, double> getMetricsSummary() const;
    
    /**
     * @brief Clear all collected metrics
     */
    void clearMetrics();
    
    /**
     * @brief Get recent activations
     * @param count Number of recent activations to retrieve
     * @return Vector of recent activation events
     */
    std::vector<StallProtectionActivation> getRecentActivations(size_t count = 10) const;
    
    /**
     * @brief Check if metrics meet certification requirements
     * @return true if all requirements are met
     */
    bool meetsCertificationRequirements() const;
    
private:
    /**
     * @brief Clean up old events beyond retention window
     */
    void cleanupOldEvents();
    
    // Event storage with limited history
    std::deque<StallProtectionActivation> activations_;
    std::deque<AoAReductionEvent> aoa_reductions_;
    std::deque<MarginValidationEvent> margin_validations_;
    std::deque<FEPCoordinationEvent> fep_coordinations_;
    
    // Configurable retention window
    std::chrono::hours retention_window_;
    
    // Certification requirement thresholds
    static constexpr double MAX_NUISANCE_RATE = 0.05;          // 5% maximum
    static constexpr double MIN_WARNING_LEAD_TIME = 3.0;       // 3 seconds minimum
    static constexpr double MIN_AOA_COMPLIANCE = 0.95;         // 95% minimum
    static constexpr double MIN_MARGIN_COMPLIANCE = 0.98;      // 98% minimum
    static constexpr double MIN_COORDINATION_EFFECTIVENESS = 0.90; // 90% minimum
    
    mutable std::mutex mutex_;
};

/**
 * @brief Formal margin validator for certification compliance
 * 
 * DAL: A (critical for safety)
 */
class FormalMarginValidator {
public:
    /**
     * @brief Validate 5-knot margin above stall speed
     * @param current_airspeed Current airspeed in knots
     * @param estimated_stall_speed Estimated stall speed in knots
     * @param aoa_margin Current AoA margin in degrees
     * @return Validation result with details
     */
    static MarginValidationEvent validateStallMargin(
        double current_airspeed,
        double estimated_stall_speed,
        double aoa_margin);
    
    /**
     * @brief Calculate required margin based on flight conditions
     * @param altitude Current altitude in feet
     * @param weight Current weight in pounds
     * @param configuration Current aircraft configuration
     * @return Required margin in knots
     */
    static double calculateRequiredMargin(
        double altitude,
        double weight,
        const AircraftConfiguration& configuration);
    
    /**
     * @brief Validate AoA margin consistency with speed margin
     * @param speed_margin_knots Speed margin in knots
     * @param aoa_margin_degrees AoA margin in degrees
     * @param flight_conditions Current flight conditions
     * @return true if margins are consistent
     */
    static bool validateMarginConsistency(
        double speed_margin_knots,
        double aoa_margin_degrees,
        const AircraftState& flight_conditions);
};

/**
 * @brief AoA reduction rate tracker for certification compliance
 * 
 * DAL: A (critical for safety)
 */
class AoAReductionTracker {
public:
    AoAReductionTracker();
    
    /**
     * @brief Start tracking AoA reduction
     * @param initial_aoa Initial angle of attack
     * @param target_rate Target reduction rate in deg/sec
     */
    void startTracking(double initial_aoa, double target_rate);
    void startTracking(double initial_aoa, double target_rate, TimePoint sample_time);
    
    /**
     * @brief Update tracking with current AoA
     * @param current_aoa Current angle of attack
     * @param elevator_command Current elevator command
     * @return Current reduction rate in deg/sec
     */
    double updateTracking(double current_aoa, double elevator_command);
    double updateTracking(double current_aoa, double elevator_command, TimePoint sample_time);
    bool observeAoA(double current_aoa, TimePoint sample_time);
    bool recordElevatorCommand(double elevator_command, TimePoint sample_time);
    
    /**
     * @brief Complete tracking and generate event
     * @return AoA reduction event for metrics
     */
    AoAReductionEvent completeTracking();
    
    /**
     * @brief Check if target rate is being achieved
     * @return true if rate meets or exceeds target
     */
    bool isAchievingTargetRate() const;

    bool hasValidRate() const;
    TimePoint lastSampleTime() const noexcept { return last_sample_time_; }
    double achievedReductionRate() const noexcept { return achieved_rate_; }

    void invalidateRate(TimePoint sample_time = TimePoint{});
    
    /**
     * @brief Get current tracking status
     * @return Map of status parameters
     */
    std::map<std::string, double> getTrackingStatus() const;
    
private:
    bool tracking_active_;
    bool rate_valid_;
    std::chrono::steady_clock::time_point start_time_;
    TimePoint last_sample_time_;
    TimePoint last_command_sample_time_;
    double initial_aoa_;
    double target_rate_;
    double current_aoa_;
    double achieved_rate_;
    double max_achieved_rate_;
    double total_reduction_;
    double elevator_command_sum_;
    size_t sample_count_;
    
    // Rate calculation buffer
    struct AoASample {
        std::chrono::steady_clock::time_point timestamp;
        double aoa;
    };
    std::deque<AoASample> aoa_samples_;
    static constexpr size_t MAX_SAMPLES = 10;
};

/**
 * @brief Nuisance detection analyzer
 * 
 * DAL: B (important for pilot acceptance)
 */
class NuisanceDetectionAnalyzer {
public:
    /**
     * @brief Analyze if an activation was likely a nuisance
     * @param activation Activation event to analyze
     * @param flight_history Recent flight state history
     * @return Nuisance probability (0.0 to 1.0) and reason
     */
    static std::pair<double, std::string> analyzeNuisanceActivation(
        const StallProtectionActivation& activation,
        const std::vector<AircraftState>& flight_history);
    
    /**
     * @brief Common nuisance activation patterns
     */
    enum class NuisancePattern {
        TURBULENCE_INDUCED,        // Activation due to turbulence
        RAPID_MANEUVERING,         // Pilot performing rapid maneuvers
        SENSOR_NOISE,              // Noisy sensor readings
        CONFIGURATION_CHANGE,      // During flap/gear transitions
        GROUND_EFFECT,             // Near ground operations
        WIND_SHEAR,                // Wind shear encounters
        FALSE_STALL_INDICATION     // False positive stall detection
    };
    
    /**
     * @brief Detect nuisance pattern from flight data
     * @param flight_history Recent flight state history
     * @return Detected pattern and confidence
     */
    static std::pair<NuisancePattern, double> detectNuisancePattern(
        const std::vector<AircraftState>& flight_history);
};

/**
 * @brief Factory function to create stall protection metrics instance
 * @return Shared pointer to metrics instance
 */
std::shared_ptr<StallProtectionMetrics> createStallProtectionMetrics();

} // namespace ap

#endif // STALL_PROTECTION_METRICS_H
