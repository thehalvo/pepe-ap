#ifndef FCC_TRACKING_ACCURACY_VALIDATOR_H
#define FCC_TRACKING_ACCURACY_VALIDATOR_H

#include "ap_types.h"
#include "certification.h"
#include "automated_certification_report_builder.h"
#include <chrono>
#include <deque>
#include <mutex>
#include <atomic>
#include <string>
#include <map>

namespace ap {

/**
 * @brief Tracking accuracy sample for certification evidence
 */
struct TrackingAccuracySample {
    TimePoint timestamp;
    Feet altitude_target;
    Feet altitude_actual;
    Feet altitude_error;
    Degrees heading_target;
    Degrees heading_actual;
    Degrees heading_error;
    bool altitude_within_spec;  // Within ±50ft
    bool heading_within_spec;   // Within ±2°
    FlightPhase flight_phase;
    double turbulence_level;    // 0.0 = none, 1.0 = severe
    WindConditions wind_conditions;
    bool altitude_hold = true;
    bool heading_hold = true;
};

/**
 * @brief Statistical metrics for tracking accuracy
 */
struct TrackingAccuracyMetrics {
    // Altitude metrics
    double altitude_mean_error;
    double altitude_std_deviation;
    double altitude_max_error;
    double altitude_rms_error;
    double altitude_compliance_rate;  // Percentage within ±50ft
    
    // Heading metrics
    double heading_mean_error;
    double heading_std_deviation;
    double heading_max_error;
    double heading_rms_error;
    double heading_compliance_rate;   // Percentage within ±2°
    
    // Combined metrics
    double combined_compliance_rate;  // Both altitude and heading within spec
    size_t total_samples;
    size_t steady_cruise_samples;
    size_t altitude_samples;
    size_t heading_samples;
    Duration analysis_duration;
};

/**
 * @brief Formal FCC Tracking Accuracy Validator
 * 
 * Validates FCC tracking accuracy per DO-178C requirements:
 * - Altitude hold accuracy: ±50 ft in steady cruise
 * - Heading hold accuracy: ±2° in steady cruise
 * 
 * DAL: A (certification-critical)
 */
class FCCTrackingAccuracyValidator {
public:
    // DO-178C Requirements
    static constexpr Feet ALTITUDE_ACCURACY_REQUIREMENT = 50.0;
    static constexpr Degrees HEADING_ACCURACY_REQUIREMENT = 2.0;
    static constexpr double MODERATE_TURBULENCE_THRESHOLD = 0.5;
    static constexpr size_t MIN_SAMPLES_FOR_VALIDATION = 1000;
    static constexpr double MIN_COMPLIANCE_RATE = 0.95;  // 95% compliance required

    FCCTrackingAccuracyValidator();
    ~FCCTrackingAccuracyValidator() = default;

    /**
     * @brief Initialize the validator
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Record a tracking accuracy sample
     * @param target_altitude Target altitude in feet
     * @param actual_altitude Actual altitude in feet
     * @param target_heading Target heading in degrees
     * @param actual_heading Actual heading in degrees
     * @param flight_phase Current flight phase
     * @param turbulence_level Turbulence level (0.0-1.0)
     * @param wind_conditions Current wind conditions
     * @return Status code
     */
    StatusCode recordSample(
        Feet target_altitude,
        Feet actual_altitude,
        Degrees target_heading,
        Degrees actual_heading,
        FlightPhase flight_phase,
        double turbulence_level,
        const WindConditions& wind_conditions,
        bool altitude_hold = true,
        bool heading_hold = true,
        TimePoint timestamp = std::chrono::steady_clock::now()
    );

    /**
     * @brief Get current tracking accuracy metrics
     * @return Tracking accuracy metrics
     */
    TrackingAccuracyMetrics getMetrics() const;

    /**
     * @brief Validate altitude tracking accuracy
     * @return true if altitude accuracy meets ±50ft requirement
     */
    bool validateAltitudeAccuracy() const;

    /**
     * @brief Validate heading tracking accuracy
     * @return true if heading accuracy meets ±2° requirement
     */
    bool validateHeadingAccuracy() const;

    /**
     * @brief Check if both altitude and heading meet requirements
     * @return true if both requirements are met
     */
    bool validateCombinedAccuracy() const;

    /**
     * @brief Generate DO-178C certification report
     * @param filename Output filename
     * @return true if report generated successfully
     */
    bool generateCertificationReport(const std::string& filename) const;

    /**
     * @brief Get real-time compliance status
     * @return Map of requirement ID to compliance status
     */
    std::map<std::string, bool> getComplianceStatus() const;

    /**
     * @brief Clear all recorded samples
     */
    void clearSamples();

    /**
     * @brief Get number of recorded samples
     * @return Sample count
     */
    size_t getSampleCount() const;

    /**
     * @brief Get samples for specific flight phase
     * @param phase Flight phase to filter
     * @return Filtered samples
     */
    std::vector<TrackingAccuracySample> getSamplesForPhase(FlightPhase phase) const;

    /**
     * @brief Enable/disable continuous validation
     * @param enabled Enable state
     */
    void setContinuousValidation(bool enabled);

    /**
     * @brief Get last validation timestamp
     * @return Last validation time
     */
    TimePoint getLastValidationTime() const;

private:
    // Sample storage
    mutable std::mutex samples_mutex_;
    std::deque<TrackingAccuracySample> samples_;
    size_t max_samples_ = 100000;  // Rolling window size

    // Metrics cache
    mutable std::mutex metrics_mutex_;
    mutable TrackingAccuracyMetrics cached_metrics_;
    mutable std::atomic<bool> metrics_valid_{false};
    mutable TimePoint last_metrics_update_;

    // Validation state
    std::atomic<bool> continuous_validation_;
    std::atomic<size_t> altitude_violations_;
    std::atomic<size_t> heading_violations_;
    TimePoint last_validation_time_;
    TimePoint validation_start_time_;

    // Certification tracking
    std::map<std::string, size_t> requirement_violations_;

    /**
     * @brief Calculate metrics from samples
     */
    void calculateMetrics() const;

    /**
     * @brief Filter samples for steady cruise conditions
     * @param samples Input samples
     * @return Filtered samples
     */
    std::vector<TrackingAccuracySample> filterSteadyCruiseSamples(
        const std::vector<TrackingAccuracySample>& samples) const;

    /**
     * @brief Calculate RMS error
     * @param errors Vector of error values
     * @return RMS error
     */
    double calculateRmsError(const std::vector<double>& errors) const;

    /**
     * @brief Generate detailed certification evidence
     * @return Certification evidence structure
     */
    certification::CertificationEvidence generateCertificationEvidence() const;

    /**
     * @brief Log compliance violation
     * @param requirement_id Requirement identifier
     * @param violation_details Details of the violation
     */
    void logComplianceViolation(const std::string& requirement_id, 
                                const std::string& violation_details);
};

} // namespace ap

#endif // FCC_TRACKING_ACCURACY_VALIDATOR_H
