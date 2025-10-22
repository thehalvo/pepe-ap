#pragma once
#include "../ap_types.h"
#include "../sensor_interface.h"
#include "pitot_static_interface.h"
#include <deque>
#include <chrono>
#include <array>

namespace autopilot {
namespace sensors {

/**
 * @brief Specialized detector for frozen pitot tube conditions
 *
 * Implements detection algorithms for frozen pitot tubes per DO-178C requirements.
 * A frozen pitot tube creates a trapped air column that causes IAS to incorrectly
 * increase with altitude (climb) and decrease with altitude (descent).
 *
 * Detection must occur within 200ms per DO-178C Section 3.2 requirements.
 */
class FrozenPitotDetector {
public:
    enum class DetectionStatus {
        NORMAL,              // No frozen pitot detected
        SUSPECTED,           // Initial signs detected, monitoring
        CONFIRMED,           // Frozen pitot confirmed
        CRITICAL            // Frozen pitot with hazardous conditions
    };

    struct FrozenPitotIndicators {
        bool inverse_ias_altitude_correlation = false;     // IAS increases with altitude
        bool abnormal_ias_vs_tas_relationship = false;     // IAS/TAS ratio inconsistent
        bool static_pressure_normal = true;                // Static system working correctly
        bool temperature_conducive = false;                // Temperature in icing range
        bool cross_sensor_disagreement = false;            // Disagrees with GPS/INS
        bool physics_violation = false;                    // Violates lift equation
        float confidence_score = 0.0f;                     // 0.0 to 1.0
    };

    struct DetectionResult {
        DetectionStatus status = DetectionStatus::NORMAL;
        FrozenPitotIndicators indicators;
        uint8_t affected_probe_id = 0xFF;
        std::chrono::steady_clock::time_point detection_time;
        float time_to_detect_ms = 0.0f;
        std::string diagnostic_info;
    };

    struct Configuration {
        // Detection thresholds
        float correlation_threshold = -0.7f;           // Negative correlation indicates frozen
        float ias_altitude_sensitivity = 0.5f;        // knots per 100ft expected change
        float temperature_threshold_c = 10.0f;         // Below this temp, icing possible
        float confidence_threshold = 0.75f;            // Minimum confidence to confirm

        // Timing requirements (DO-178C)
        uint32_t max_detection_time_ms = 200;         // Must detect within 200ms
        uint32_t confirmation_samples = 5;             // Samples needed to confirm

        // Physics thresholds
        float max_ias_tas_deviation_percent = 20.0f;  // Maximum normal IAS/TAS deviation
        float max_lift_equation_error = 0.15f;        // Maximum lift equation error

        // Cross-sensor thresholds
        float max_groundspeed_deviation_kts = 30.0f;  // vs GPS groundspeed
        float max_inertial_deviation_kts = 20.0f;     // vs INS velocity
    };

    FrozenPitotDetector(const Configuration& config = Configuration());

    /**
     * @brief Process sensor data and detect frozen pitot conditions
     *
     * @param air_data Current pitot-static measurements
     * @param aircraft_state Full aircraft state including INS/GPS data
     * @param probe_status Individual probe status information
     * @return DetectionResult with status and diagnostic information
     */
    DetectionResult detect(const AirDataMeasurements& air_data,
                          const AircraftState& aircraft_state,
                          const std::vector<PitotProbeStatus>& probe_status);

    /**
     * @brief Reset detector state (e.g., after maintenance or test)
     */
    void reset();

    /**
     * @brief Get detection history for diagnostics
     */
    std::vector<DetectionResult> getDetectionHistory() const { return detection_history_; }

    /**
     * @brief Get current configuration
     */
    Configuration getConfiguration() const { return config_; }

    /**
     * @brief Update configuration
     */
    void updateConfiguration(const Configuration& config) { config_ = config; }

private:
    Configuration config_;

    // Historical data for correlation analysis
    struct HistoricalSample {
        std::chrono::steady_clock::time_point timestamp;
        float ias_kts;
        float altitude_ft;
        float vertical_speed_ft_min;
        float static_pressure_pa;
        float temperature_c;
        float tas_kts;
        float groundspeed_kts;
        float mach_number;
    };

    std::deque<HistoricalSample> history_;
    static constexpr size_t MAX_HISTORY_SIZE = 50;  // 1 second at 50Hz

    // Detection state
    DetectionStatus current_status_ = DetectionStatus::NORMAL;
    uint32_t suspicion_counter_ = 0;
    std::chrono::steady_clock::time_point first_suspicion_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // Detection history for diagnostics
    std::vector<DetectionResult> detection_history_;
    static constexpr size_t MAX_HISTORY_ENTRIES = 100;

    // Correlation tracking
    struct CorrelationData {
        float ias_altitude_correlation = 0.0f;
        float ias_vs_correlation = 0.0f;
        float sample_count = 0;
        std::chrono::steady_clock::time_point last_calculation;
    };
    CorrelationData correlation_;

    /**
     * @brief Calculate correlation between IAS and altitude changes
     */
    float calculateIasAltitudeCorrelation();

    /**
     * @brief Check for inverse IAS-altitude relationship
     */
    bool checkInverseRelationship(const HistoricalSample& current,
                                  const HistoricalSample& previous);

    /**
     * @brief Validate IAS against TAS using atmospheric model
     */
    bool validateIasTasRelationship(float ias_kts, float tas_kts,
                                   float altitude_ft, float temperature_c);

    /**
     * @brief Cross-check with GPS/INS data
     */
    bool performCrossSensorValidation(const AirDataMeasurements& air_data,
                                     const AircraftState& aircraft_state);

    /**
     * @brief Check physics-based constraints (lift equation)
     */
    bool checkPhysicsConstraints(const AircraftState& aircraft_state,
                                float indicated_airspeed_kts);

    /**
     * @brief Analyze temperature conditions for icing
     */
    bool analyzeTemperatureConditions(float static_air_temp_c,
                                     float total_air_temp_c,
                                     const std::vector<PitotProbeStatus>& probe_status);

    /**
     * @brief Calculate confidence score based on multiple indicators
     */
    float calculateConfidenceScore(const FrozenPitotIndicators& indicators);

    /**
     * @brief Update detection state machine
     */
    void updateDetectionState(const FrozenPitotIndicators& indicators,
                             float confidence_score);

    /**
     * @brief Generate diagnostic information string
     */
    std::string generateDiagnosticInfo(const FrozenPitotIndicators& indicators,
                                      const HistoricalSample& current);

    /**
     * @brief Add sample to history with size management
     */
    void addHistoricalSample(const HistoricalSample& sample);

    /**
     * @brief Get rate of change for a parameter
     */
    template<typename Getter>
    float calculateRateOfChange(Getter getter, size_t samples = 5);
};

/**
 * @brief Multi-probe frozen pitot detector for system-wide detection
 */
class SystemFrozenPitotDetector {
public:
    struct SystemDetectionResult {
        bool system_wide_frozen = false;
        std::vector<FrozenPitotDetector::DetectionResult> probe_results;
        PitotStaticFailureMode recommended_failure_mode = PitotStaticFailureMode::NONE;
        uint8_t num_affected_probes = 0;
        float system_confidence = 0.0f;
    };

    SystemFrozenPitotDetector();

    /**
     * @brief Detect frozen pitot across all probes
     */
    SystemDetectionResult detectSystemWide(
        const std::vector<AirDataMeasurements>& probe_measurements,
        const AircraftState& aircraft_state,
        const std::vector<PitotProbeStatus>& probe_status);

    /**
     * @brief Reset all probe detectors
     */
    void resetAll();

private:
    std::vector<std::unique_ptr<FrozenPitotDetector>> probe_detectors_;

    /**
     * @brief Analyze cross-probe patterns for common-mode failures
     */
    bool analyzeCommonModeFailure(
        const std::vector<FrozenPitotDetector::DetectionResult>& results);
};

} // namespace sensors
} // namespace autopilot