#ifndef SENSOR_ACCURACY_VALIDATION_H
#define SENSOR_ACCURACY_VALIDATION_H

#include "ap_types.h"
#include <chrono>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Sensor accuracy validation per DO-178C Section 3.2 requirements
 *
 * Enforces explicit accuracy tolerances:
 * - ±3 knots airspeed accuracy (PR-SIF-02)
 * - ±10m GPS position accuracy (PR-SIF-03)
 * - ±0.5 degrees attitude (roll/pitch) accuracy (PR-SIF-06)
 * - ±1 degree heading accuracy (PR-SIF-07)
 *
 * DAL: B (hazardous failure condition)
 */
class SensorAccuracyValidation {
public:
    // DO-178C Section 3.2 accuracy requirements
    static constexpr double AIRSPEED_ACCURACY_TOLERANCE_KNOTS = 3.0;
    static constexpr double GPS_POSITION_ACCURACY_TOLERANCE_METERS = 10.0;
    static constexpr double ALTITUDE_ACCURACY_TOLERANCE_FEET = 50.0;
    static constexpr double HEADING_ACCURACY_TOLERANCE_DEGREES = 1.0;
    static constexpr double AOA_ACCURACY_TOLERANCE_DEGREES = 0.5;
    static constexpr std::chrono::milliseconds MAX_REFERENCE_AGE{50};
    static constexpr std::chrono::milliseconds MAX_REFERENCE_SKEW{25};

    enum class ReferenceStatus {
        UNAVAILABLE,
        VALID,
        INVALID,
        STALE,
        NON_INDEPENDENT
    };

    struct ReferenceAssessment {
        ReferenceStatus status{ReferenceStatus::UNAVAILABLE};
        std::string source_id;
    };

    static ReferenceAssessment assessReferenceSample(
        const SensorData& reference,
        const SensorFusionMetadata& measured,
        TimePoint measured_timestamp,
        TimePoint now);

    // PR-SIF-06: Attitude estimation accuracy of +/- 0.5 degrees for roll and pitch
    static constexpr double ATTITUDE_ACCURACY_TOLERANCE_DEGREES = 0.5;
    
    // Validation time windows
    static constexpr int ACCURACY_HISTORY_SIZE = 100;
    static constexpr double ACCURACY_CHECK_WINDOW_SECONDS = 10.0;
    
    struct AccuracyStatus {
        bool airspeed_accurate;
        bool gps_position_accurate;
        bool altitude_accurate;
        bool heading_accurate;
        bool roll_accurate;          // PR-SIF-06: Roll accuracy within +/- 0.5 degrees
        bool pitch_accurate;         // PR-SIF-06: Pitch accuracy within +/- 0.5 degrees
        bool attitude_accurate;      // PR-SIF-06: Combined roll and pitch accuracy
        bool aoa_accurate;
        bool overall_accurate;

        bool reference_data_available;
        bool reference_based_compliance;
        bool airspeed_reference_available;
        bool gps_reference_available;
        bool gps_accuracy_measurement_available;
        bool gps_accuracy_input_valid;
        bool altitude_reference_available;
        bool heading_reference_available;
        bool roll_reference_available;
        bool pitch_reference_available;
        bool aoa_reference_available;

        double airspeed_error_knots;
        double gps_position_error_meters;
        double altitude_error_feet;
        double heading_error_degrees;
        double roll_error_degrees;   // PR-SIF-06: Roll error in degrees
        double pitch_error_degrees;  // PR-SIF-06: Pitch error in degrees
        double aoa_error_degrees;

        int consecutive_airspeed_violations;
        int consecutive_gps_violations;
        int consecutive_altitude_violations;
        int consecutive_heading_violations;
        int consecutive_roll_violations;   // PR-SIF-06
        int consecutive_pitch_violations;  // PR-SIF-06
        int consecutive_aoa_violations;

        std::chrono::steady_clock::time_point last_validation_time;
    };
    
    struct GPSPosition {
        double latitude_deg;
        double longitude_deg;
        double altitude_meters;
        double horizontal_accuracy_meters;
        double vertical_accuracy_meters;
        std::chrono::steady_clock::time_point timestamp;
    };
    
    SensorAccuracyValidation();
    ~SensorAccuracyValidation() = default;
    
    /**
     * @brief Validate airspeed accuracy against reference or cross-sensor comparison
     * @param measured_airspeed Current measured airspeed in knots
     * @param reference_airspeed Reference airspeed (from redundant sensor or ground truth)
     * @return true if within ±3 knots tolerance
     */
    bool validateAirspeedAccuracy(Knots measured_airspeed, Knots reference_airspeed);
    
    /**
     * @brief Validate GPS position accuracy using reported accuracy metrics
     * @param gps_position Current GPS position with accuracy metrics
     * @return true if within ±10m horizontal accuracy tolerance
     */
    bool validateGPSPositionAccuracy(const GPSPosition& gps_position);
    
    /**
     * @brief Validate GPS position accuracy against reference position
     * @param measured_position Current measured GPS position
     * @param reference_position Reference GPS position (from redundant sensor)
     * @return true if within ±10m tolerance
     */
    bool validateGPSPositionAccuracy(const GPSPosition& measured_position, 
                                    const GPSPosition& reference_position);
    
    /**
     * @brief Validate altitude accuracy for altitude hold mode
     * @param measured_altitude Current measured altitude in feet
     * @param reference_altitude Reference altitude (target or redundant sensor)
     * @return true if within ±50 feet tolerance
     */
    bool validateAltitudeAccuracy(Feet measured_altitude, Feet reference_altitude);
    
    /**
     * @brief Validate heading estimation accuracy per PR-SIF-07
     * @param measured_heading Current measured heading in degrees
     * @param reference_heading Reference heading (reference instrumentation or redundant sensor)
     * @return true if within ±1 degree tolerance per PR-SIF-07
     */
    bool validateHeadingAccuracy(Degrees measured_heading, Degrees reference_heading);

    /**
     * @brief Validate roll estimation accuracy per PR-SIF-06
     * @param measured_roll Current measured roll angle in degrees
     * @param reference_roll Reference roll angle from reference instrumentation
     * @return true if within ±0.5 degree tolerance per PR-SIF-06
     */
    bool validateRollAccuracy(Degrees measured_roll, Degrees reference_roll);

    /**
     * @brief Validate pitch estimation accuracy per PR-SIF-06
     * @param measured_pitch Current measured pitch angle in degrees
     * @param reference_pitch Reference pitch angle from reference instrumentation
     * @return true if within ±0.5 degree tolerance per PR-SIF-06
     */
    bool validatePitchAccuracy(Degrees measured_pitch, Degrees reference_pitch);

    bool validateAoAAccuracy(Degrees measured_aoa, Degrees reference_aoa);

    /**
     * @brief Validate combined attitude (roll and pitch) estimation accuracy per PR-SIF-06
     * @param measured_attitude Current measured attitude
     * @param reference_attitude Reference attitude from reference instrumentation
     * @return true if both roll and pitch are within ±0.5 degree tolerance per PR-SIF-06
     */
    bool validateAttitudeAccuracy(const Attitude& measured_attitude, const Attitude& reference_attitude);

    /**
     * @brief Perform comprehensive accuracy validation across all parameters
     * @param sensor_data Current sensor data
     * @param reference_data Reference sensor data (optional)
     * @return Comprehensive accuracy status
     */
    AccuracyStatus validateAllAccuracy(const SensorData& sensor_data,
                                      const SensorData* reference_data = nullptr);
    
    /**
     * @brief Get current accuracy validation status
     * @return Current accuracy status for all parameters
     */
    AccuracyStatus getAccuracyStatus() const;
    
    /**
     * @brief Reset accuracy violation counters
     */
    void resetViolationCounters();
    
    /**
     * @brief Check if accuracy requirements are met for certification
     * @return true if all accuracy requirements are satisfied
     */
    bool meetsAccuracyRequirements() const;
    
    /**
     * @brief Get accuracy trend analysis for predictive monitoring
     * @return Accuracy trend indicators
     */
    struct AccuracyTrend {
        double airspeed_error_trend;      // Positive = increasing error
        double gps_error_trend;           // Positive = increasing error
        double altitude_error_trend;      // Positive = increasing error
        double heading_error_trend;       // Positive = increasing error
        double roll_error_trend;          // Positive = increasing error (PR-SIF-06)
        double pitch_error_trend;         // Positive = increasing error (PR-SIF-06)
        bool degrading_accuracy;          // Overall trend indicates degradation
    };
    
    AccuracyTrend getAccuracyTrend() const;
    
private:
    /**
     * @brief Calculate great circle distance between two GPS positions
     * @param pos1 First GPS position
     * @param pos2 Second GPS position
     * @return Distance in meters
     */
    double calculateGPSDistance(const GPSPosition& pos1, const GPSPosition& pos2) const;
    
    /**
     * @brief Normalize heading difference to [-180, 180] range
     * @param heading_diff Raw heading difference
     * @return Normalized heading difference
     */
    double normalizeHeadingDifference(double heading_diff) const;
    
    /**
     * @brief Update accuracy history for trend analysis
     * @param parameter Parameter name
     * @param error Current error value
     */
    void updateAccuracyHistory(const std::string& parameter, double error);
    
    /**
     * @brief Calculate error trend from history
     * @param parameter Parameter name
     * @return Trend value (positive = increasing error)
     */
    double calculateErrorTrend(const std::string& parameter) const;
    
    // Current accuracy status
    AccuracyStatus current_status_;
    
    // Historical data for trend analysis
    struct ErrorHistory {
        std::deque<double> values;
        std::deque<std::chrono::steady_clock::time_point> timestamps;
    };
    
    std::map<std::string, ErrorHistory> error_history_;
    
    // Thread safety
    mutable std::mutex mutex_;
    
    // Constants for trend analysis
    static constexpr double TREND_THRESHOLD = 0.1;  // 10% change considered significant
    static constexpr int MIN_SAMPLES_FOR_TREND = 10;
};

} // namespace ap

#endif // SENSOR_ACCURACY_VALIDATION_H
