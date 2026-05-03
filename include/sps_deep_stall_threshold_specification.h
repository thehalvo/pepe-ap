#ifndef SPS_DEEP_STALL_THRESHOLD_SPECIFICATION_H
#define SPS_DEEP_STALL_THRESHOLD_SPECIFICATION_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <string>
#include <map>
#include <vector>
#include <memory>
#include <mutex>
#include <optional>
#include <functional>

namespace ap {

/**
 * @brief Adaptive mode for deep stall threshold adjustment
 *
 * Per DR-SP-01 and FR-SP-01 requirements, thresholds can adapt
 * based on aircraft configuration and flight conditions.
 */
enum class DeepStallAdaptiveMode {
    FIXED,                    // No adaptation, use configured thresholds
    ALTITUDE_ADAPTIVE,        // Adjust based on altitude and air density
    CONFIGURATION_ADAPTIVE,   // Adjust based on flap/slat configuration
    FULLY_ADAPTIVE            // Full adaptation based on all factors
};

/**
 * @brief T-tail aircraft variant identifier
 *
 * Different T-tail configurations may require different threshold values.
 */
enum class TTailVariant {
    CONVENTIONAL_T_TAIL,      // Standard T-tail configuration
    HIGH_T_TAIL,              // High mounted T-tail
    T_TAIL_WITH_STRAKE,       // T-tail with anti-spin strakes
    CRUCIFORM,                // Cruciform tail configuration
    CUSTOM                    // Custom configuration requiring specific tuning
};

/**
 * @brief Recovery aggressiveness level for deep stall recovery
 *
 * Determines how aggressively the system commands recovery inputs.
 */
enum class RecoveryAggressiveness {
    CONSERVATIVE,             // Gentler recovery commands
    NORMAL,                   // Standard recovery aggressiveness
    AGGRESSIVE,               // More aggressive recovery for severe conditions
    EMERGENCY                 // Maximum aggression for emergency recovery
};

/**
 * @brief Deep stall threshold parameters
 *
 * Configurable threshold values for deep stall detection criteria.
 * Replaces hardcoded values per DR-SP-01 requirement for configuration mechanism.
 *
 * @requirement [DR-SP-01] Configurable stall warning thresholds based on aircraft configuration
 * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall events
 */
struct DeepStallThresholdParameters {
    double pitch_threshold_deg;              // Pitch angle threshold for deep stall detection
    double pitch_threshold_tolerance_deg;    // Tolerance band for pitch threshold

    double recovery_pitch_rate_deg_sec;      // Required pitch rate for recovery (negative = nose down)
    double recovery_rate_tolerance_deg_sec;  // Tolerance band for recovery rate

    double pitch_rate_detection_threshold_deg_sec;  // Pitch rate threshold for detection
    double airspeed_threshold_kts;                  // Airspeed threshold for detection

    double elevator_effectiveness_threshold;        // Below this, elevator is ineffective (0.0 to 1.0)

    DeepStallThresholdParameters()
        : pitch_threshold_deg(30.0),
          pitch_threshold_tolerance_deg(2.0),
          recovery_pitch_rate_deg_sec(-5.0),
          recovery_rate_tolerance_deg_sec(1.0),
          pitch_rate_detection_threshold_deg_sec(-2.0),
          airspeed_threshold_kts(150.0),
          elevator_effectiveness_threshold(0.3) {}

    bool isValid() const {
        return pitch_threshold_deg > 0.0 &&
               pitch_threshold_deg < 90.0 &&
               pitch_threshold_tolerance_deg >= 0.0 &&
               recovery_pitch_rate_deg_sec < 0.0 &&
               pitch_rate_detection_threshold_deg_sec <= 0.0 &&
               airspeed_threshold_kts > 0.0 &&
               elevator_effectiveness_threshold >= 0.0 &&
               elevator_effectiveness_threshold <= 1.0;
    }
};

/**
 * @brief Adaptive threshold adjustment factors
 *
 * Factors used to adjust thresholds based on flight conditions.
 */
struct AdaptiveAdjustmentFactors {
    double altitude_factor;           // Adjustment based on pressure altitude
    double temperature_factor;        // Adjustment based on temperature deviation from ISA
    double weight_factor;             // Adjustment based on aircraft weight
    double cg_factor;                 // Adjustment based on center of gravity position
    double configuration_factor;      // Adjustment based on flap/slat position

    double combined_factor() const {
        return altitude_factor * temperature_factor * weight_factor *
               cg_factor * configuration_factor;
    }

    AdaptiveAdjustmentFactors()
        : altitude_factor(1.0),
          temperature_factor(1.0),
          weight_factor(1.0),
          cg_factor(1.0),
          configuration_factor(1.0) {}
};

/**
 * @brief Deep stall detection result
 *
 * Result of deep stall condition evaluation with detailed diagnostics.
 */
struct DeepStallDetectionResult {
    bool deep_stall_detected;

    bool pitch_criterion_met;
    double pitch_value_deg;
    double pitch_threshold_applied_deg;
    double pitch_margin_deg;

    bool pitch_rate_criterion_met;
    double pitch_rate_value_deg_sec;
    double pitch_rate_threshold_applied_deg_sec;

    bool airspeed_criterion_met;
    double airspeed_value_kts;
    double airspeed_threshold_applied_kts;

    bool already_stalled;

    double severity_factor;               // 0.0 to 1.0, higher means more severe
    RecoveryAggressiveness recommended_aggressiveness;

    std::chrono::steady_clock::time_point detection_time;
    std::string detection_context;

    DeepStallDetectionResult()
        : deep_stall_detected(false),
          pitch_criterion_met(false),
          pitch_value_deg(0.0),
          pitch_threshold_applied_deg(0.0),
          pitch_margin_deg(0.0),
          pitch_rate_criterion_met(false),
          pitch_rate_value_deg_sec(0.0),
          pitch_rate_threshold_applied_deg_sec(0.0),
          airspeed_criterion_met(false),
          airspeed_value_kts(0.0),
          airspeed_threshold_applied_kts(0.0),
          already_stalled(false),
          severity_factor(0.0),
          recommended_aggressiveness(RecoveryAggressiveness::NORMAL),
          detection_time(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Deep stall recovery guidance
 *
 * Computed guidance for deep stall recovery based on current conditions.
 */
struct DeepStallRecoveryGuidance {
    double elevator_command;              // Normalized elevator command (positive = nose down)
    double throttle_command;              // Normalized throttle command
    double target_pitch_rate_deg_sec;     // Target pitch rate for recovery

    bool full_nose_down_required;         // If true, maximum nose down input needed
    bool power_reduction_required;        // If true, reduce power to aid recovery

    double estimated_recovery_time_sec;   // Estimated time to exit deep stall
    double confidence;                    // Confidence in recovery guidance (0.0 to 1.0)

    std::string guidance_rationale;

    DeepStallRecoveryGuidance()
        : elevator_command(0.0),
          throttle_command(1.0),
          target_pitch_rate_deg_sec(0.0),
          full_nose_down_required(false),
          power_reduction_required(false),
          estimated_recovery_time_sec(0.0),
          confidence(1.0) {}
};

/**
 * @brief Threshold validation record for certification evidence
 *
 * Records threshold validation events for DO-178C compliance per DR-SP-03.
 */
struct ThresholdValidationRecord {
    std::string requirement_id;
    std::string threshold_name;
    double configured_value;
    double applied_value;
    double adaptive_factor;
    bool validation_passed;
    std::chrono::steady_clock::time_point validation_time;
    std::string validation_context;
    std::string rationale;
};

/**
 * @brief Statistics for threshold usage in certification reporting
 */
struct DeepStallThresholdStatistics {
    size_t total_evaluations;
    size_t detection_count;
    size_t recovery_count;
    double detection_rate_percent;
    double average_severity_factor;
    double worst_case_severity_factor;
    double average_recovery_time_sec;
    double worst_case_recovery_time_sec;

    std::chrono::steady_clock::time_point first_evaluation_time;
    std::chrono::steady_clock::time_point last_evaluation_time;

    bool meets_certification_criteria;
    std::string certification_status;

    DeepStallThresholdStatistics()
        : total_evaluations(0),
          detection_count(0),
          recovery_count(0),
          detection_rate_percent(0.0),
          average_severity_factor(0.0),
          worst_case_severity_factor(0.0),
          average_recovery_time_sec(0.0),
          worst_case_recovery_time_sec(0.0),
          first_evaluation_time(std::chrono::steady_clock::now()),
          last_evaluation_time(std::chrono::steady_clock::now()),
          meets_certification_criteria(true) {}
};

/**
 * @brief Pre-defined threshold constants for different T-tail configurations
 *
 * Based on typical T-tail aircraft characteristics and certification data.
 */
struct TTailThresholdConstants {
    static constexpr double CONVENTIONAL_PITCH_THRESHOLD_DEG = 30.0;
    static constexpr double CONVENTIONAL_RECOVERY_RATE_DEG_SEC = -5.0;
    static constexpr double CONVENTIONAL_PITCH_RATE_THRESHOLD_DEG_SEC = -2.0;
    static constexpr double CONVENTIONAL_AIRSPEED_THRESHOLD_KTS = 150.0;

    static constexpr double HIGH_T_PITCH_THRESHOLD_DEG = 28.0;
    static constexpr double HIGH_T_RECOVERY_RATE_DEG_SEC = -6.0;
    static constexpr double HIGH_T_PITCH_RATE_THRESHOLD_DEG_SEC = -2.5;
    static constexpr double HIGH_T_AIRSPEED_THRESHOLD_KTS = 145.0;

    static constexpr double STRAKE_PITCH_THRESHOLD_DEG = 32.0;
    static constexpr double STRAKE_RECOVERY_RATE_DEG_SEC = -4.5;
    static constexpr double STRAKE_PITCH_RATE_THRESHOLD_DEG_SEC = -1.8;
    static constexpr double STRAKE_AIRSPEED_THRESHOLD_KTS = 155.0;

    static constexpr double ALTITUDE_ADJUSTMENT_PER_1000FT = 0.02;
    static constexpr double TEMPERATURE_ADJUSTMENT_PER_10DEG = 0.01;
    static constexpr double WEIGHT_ADJUSTMENT_FACTOR = 0.15;
    static constexpr double CG_AFT_ADJUSTMENT_FACTOR = 0.10;

    static constexpr double MIN_AIRSPEED_THRESHOLD_KTS = 100.0;
    static constexpr double MAX_PITCH_THRESHOLD_DEG = 45.0;
};

/**
 * @brief Deep Stall Threshold Specification
 *
 * Provides configurable threshold management for T-tail deep stall detection,
 * replacing hardcoded values with a formal specification mechanism per DR-SP-01.
 * Supports adaptive threshold adjustment based on flight conditions per FR-SP-01.
 *
 * @requirement [DR-SP-01] Configurable stall warning thresholds based on aircraft configuration
 * @requirement [FR-SP-01] Monitor angle of attack to identify approach to stall events
 * @requirement [FR-SP-02] Monitor airspeed trends to identify approach to stall events
 * @requirement [FR-SP-03] Monitor pitch rates to identify approach to stall events
 * @requirement [SR-SP-01] DAL A development assurance for stall protection logic
 */
class DeepStallThresholdSpecification {
public:
    DeepStallThresholdSpecification();
    ~DeepStallThresholdSpecification();

    /**
     * @brief Configure threshold parameters for T-tail deep stall detection
     * @param params Threshold parameter configuration
     * @return true if configuration is valid and applied
     */
    bool configureThresholds(const DeepStallThresholdParameters& params);

    /**
     * @brief Configure for a specific T-tail variant with default values
     * @param variant The T-tail variant to configure for
     * @return true if configuration applied successfully
     */
    bool configureForVariant(TTailVariant variant);

    /**
     * @brief Set adaptive mode for threshold adjustment
     * @param mode The adaptive mode to use
     */
    void setAdaptiveMode(DeepStallAdaptiveMode mode);

    /**
     * @brief Get current adaptive mode
     * @return Current adaptive mode setting
     */
    DeepStallAdaptiveMode getAdaptiveMode() const;

    /**
     * @brief Update adaptive adjustment factors based on flight conditions
     * @param altitude_ft Current pressure altitude in feet
     * @param temperature_c Current outside air temperature in Celsius
     * @param weight_fraction Current weight as fraction of max takeoff weight
     * @param cg_position Current CG position as fraction of MAC (0.0 = forward limit, 1.0 = aft limit)
     * @param flap_position Current flap position (0.0 = retracted, 1.0 = full)
     */
    void updateAdaptiveFactors(double altitude_ft,
                               double temperature_c,
                               double weight_fraction,
                               double cg_position,
                               double flap_position);

    /**
     * @brief Get current threshold parameters (with adaptive adjustments applied)
     * @return Current effective threshold parameters
     */
    DeepStallThresholdParameters getEffectiveThresholds() const;

    /**
     * @brief Get base threshold parameters (without adaptive adjustments)
     * @return Base threshold parameter configuration
     */
    DeepStallThresholdParameters getBaseThresholds() const;

    /**
     * @brief Get current adaptive adjustment factors
     * @return Current adjustment factors
     */
    AdaptiveAdjustmentFactors getAdaptiveFactors() const;

    /**
     * @brief Evaluate deep stall condition with current thresholds
     * @param pitch_deg Current pitch attitude in degrees
     * @param pitch_rate_deg_sec Current pitch rate in degrees per second
     * @param airspeed_kts Current indicated airspeed in knots
     * @param aoa_deg Current angle of attack in degrees
     * @param stall_aoa_deg Stall angle of attack for current configuration
     * @param is_stalled Whether aircraft is already in stalled state
     * @return Detection result with full diagnostics
     */
    DeepStallDetectionResult evaluateDeepStall(double pitch_deg,
                                                double pitch_rate_deg_sec,
                                                double airspeed_kts,
                                                double aoa_deg,
                                                double stall_aoa_deg,
                                                bool is_stalled) const;

    /**
     * @brief Compute recovery guidance for detected deep stall
     * @param detection_result The detection result from evaluateDeepStall
     * @param current_pitch_rate Current pitch rate in deg/sec
     * @return Recovery guidance with elevator and throttle commands
     */
    DeepStallRecoveryGuidance computeRecoveryGuidance(
        const DeepStallDetectionResult& detection_result,
        double current_pitch_rate) const;

    /**
     * @brief Check if pitch threshold criterion is met
     * @param pitch_deg Current pitch attitude
     * @return true if pitch exceeds threshold
     */
    bool isPitchThresholdExceeded(double pitch_deg) const;

    /**
     * @brief Check if pitch rate indicates insufficient recovery
     * @param pitch_rate_deg_sec Current pitch rate
     * @return true if pitch rate is insufficient for recovery
     */
    bool isPitchRateInsufficient(double pitch_rate_deg_sec) const;

    /**
     * @brief Check if airspeed is below threshold
     * @param airspeed_kts Current indicated airspeed
     * @return true if airspeed is below threshold
     */
    bool isAirspeedBelowThreshold(double airspeed_kts) const;

    /**
     * @brief Get margin to pitch threshold
     * @param pitch_deg Current pitch attitude
     * @return Margin in degrees (negative if threshold exceeded)
     */
    double getPitchThresholdMargin(double pitch_deg) const;

    /**
     * @brief Get margin to airspeed threshold
     * @param airspeed_kts Current indicated airspeed
     * @return Margin in knots (negative if below threshold)
     */
    double getAirspeedThresholdMargin(double airspeed_kts) const;

    /**
     * @brief Validate current threshold configuration
     * @return Validation record with pass/fail status
     */
    ThresholdValidationRecord validateConfiguration() const;

    /**
     * @brief Record a threshold validation event for certification evidence
     * @param record Validation record to store
     */
    void recordValidation(const ThresholdValidationRecord& record);

    /**
     * @brief Get threshold usage statistics
     * @return Statistics for certification reporting
     */
    DeepStallThresholdStatistics getStatistics() const;

    /**
     * @brief Reset statistics counters
     */
    void resetStatistics();

    /**
     * @brief Generate certification report for threshold configuration
     * @return Formatted certification report string
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Get all validation records for certification evidence
     * @return Vector of validation records
     */
    std::vector<ThresholdValidationRecord> getValidationRecords() const;

    /**
     * @brief Set certification level for threshold validation
     * @param level The DAL level (A, B, C, D, E)
     */
    void setCertificationLevel(CertificationLevel level);

    /**
     * @brief Get current certification level
     * @return Current DAL level setting
     */
    CertificationLevel getCertificationLevel() const;

    /**
     * @brief Enable or disable specification
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);

    /**
     * @brief Check if specification is enabled
     * @return true if enabled
     */
    bool isEnabled() const;

    /**
     * @brief Get T-tail variant currently configured
     * @return Current T-tail variant
     */
    TTailVariant getConfiguredVariant() const;

private:
    DeepStallThresholdParameters base_thresholds_;
    DeepStallAdaptiveMode adaptive_mode_;
    TTailVariant configured_variant_;
    AdaptiveAdjustmentFactors adaptive_factors_;
    CertificationLevel certification_level_;
    bool enabled_;

    mutable DeepStallThresholdStatistics statistics_;
    mutable std::vector<ThresholdValidationRecord> validation_records_;
    mutable std::mutex mutex_;

    static constexpr size_t MAX_VALIDATION_RECORDS = 10000;

    DeepStallThresholdParameters applyAdaptiveAdjustments() const;
    double computeSeverityFactor(const DeepStallDetectionResult& result) const;
    RecoveryAggressiveness determineAggressiveness(double severity) const;
    void updateStatistics(const DeepStallDetectionResult& result) const;
};

}  // namespace ap

#endif  // SPS_DEEP_STALL_THRESHOLD_SPECIFICATION_H
