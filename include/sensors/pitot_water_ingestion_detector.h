#ifndef PITOT_WATER_INGESTION_DETECTOR_H
#define PITOT_WATER_INGESTION_DETECTOR_H

#include "pitot_static_interface.h"
#include "../ap_types.h"
#include <array>
#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace autopilot {
namespace sensors {

/**
 * @brief Moisture sensor types for pitot system water detection
 */
enum class MoistureSensorType {
    CAPACITIVE,          // Capacitive moisture sensor (dielectric change)
    RESISTIVE,           // Resistive moisture sensor (conductivity change)
    OPTICAL,             // Optical water droplet detector
    THERMAL_CONDUCTIVITY // Thermal conductivity based detection
};

/**
 * @brief Moisture sensor reading with validation
 */
struct MoistureSensorReading {
    uint8_t sensor_id;
    MoistureSensorType sensor_type;
    float moisture_level;            // Normalized 0.0 (dry) to 1.0 (saturated)
    float raw_value;                 // Raw ADC or sensor value
    float temperature_c;             // Sensor temperature for compensation
    bool sensor_valid;               // Sensor health status
    bool calibration_valid;          // Calibration still valid
    std::chrono::steady_clock::time_point timestamp;

    // Diagnostic data
    float signal_to_noise_ratio;     // SNR of measurement
    float drift_from_baseline;       // Drift from dry baseline
    uint32_t consecutive_valid_samples;
};

/**
 * @brief Drain line status monitoring
 */
struct DrainLineStatus {
    uint8_t drain_id;                // Drain line identifier
    bool drain_functional;           // Overall drain health
    bool flow_detected;              // Water flow currently detected
    bool blockage_detected;          // Blockage condition present
    bool partial_blockage;           // Partial obstruction detected

    // Flow measurements
    float flow_rate_ml_per_min;      // Current drain flow rate
    float accumulated_volume_ml;     // Total drained volume this flight
    float pressure_differential_pa;  // Pressure across drain (blockage indicator)

    // Timing
    std::chrono::steady_clock::time_point last_flow_time;
    std::chrono::milliseconds time_since_last_flow;
    std::chrono::steady_clock::time_point blockage_detection_time;

    // Heater status (if drain has anti-ice heater)
    bool heater_equipped;
    bool heater_active;
    float heater_power_watts;
    float heater_effectiveness;      // 0.0 to 1.0
};

/**
 * @brief Moisture accumulation model state
 */
struct MoistureAccumulationState {
    // Current accumulation levels by location
    float pitot_tube_accumulation;       // 0.0 to 1.0 normalized
    float static_port_accumulation;      // 0.0 to 1.0 normalized
    float drain_line_accumulation;       // 0.0 to 1.0 normalized
    float probe_housing_accumulation;    // 0.0 to 1.0 normalized

    // Time weighted accumulation (integrates exposure duration)
    float time_weighted_accumulation;    // Exposure intensity x time
    std::chrono::seconds total_exposure_time;

    // Rate of change tracking
    float accumulation_rate_per_second;  // Current rate of moisture gain
    float drainage_rate_per_second;      // Current rate of moisture loss
    float net_accumulation_rate;         // Net change rate

    // Phase state
    enum class MoisturePhase {
        DRY,                  // No significant moisture
        CONDENSATION,         // Condensation forming
        LIGHT_MOISTURE,       // Light moisture present
        MODERATE_MOISTURE,    // Moderate moisture accumulation
        HEAVY_MOISTURE,       // Heavy moisture, system compromised
        SATURATION           // System saturated
    } phase;

    // Transition tracking
    MoisturePhase previous_phase;
    std::chrono::steady_clock::time_point phase_transition_time;
    uint32_t phase_transitions_count;

    // Predictive estimation
    std::chrono::seconds estimated_time_to_saturation;
    std::chrono::seconds estimated_time_to_dry;
};

/**
 * @brief Water ingestion detection result
 */
struct WaterIngestionDetectionResult {
    bool water_ingestion_detected;
    float confidence_score;          // 0.0 to 1.0

    // Detection source breakdown
    struct DetectionSources {
        bool moisture_sensor_triggered;
        bool drain_flow_anomaly;
        bool accumulation_threshold_exceeded;
        bool pressure_anomaly_detected;
        bool temperature_moisture_correlation;
        bool cross_probe_disagreement;
    } sources;

    // Severity assessment
    enum class Severity {
        NONE,
        MINOR,               // Trace moisture, monitoring
        MODERATE,            // Significant moisture, caution
        SEVERE,              // Heavy moisture, immediate action
        CRITICAL            // System compromised, emergency
    } severity;

    // Affected components
    bool pitot_tube_affected;
    bool static_port_affected;
    bool drain_system_affected;
    uint8_t affected_probe_id;

    // Recommended actions
    std::vector<std::string> recommended_actions;

    // Timing
    std::chrono::steady_clock::time_point detection_time;
    float detection_latency_ms;

    // For certification evidence
    std::string diagnostic_evidence;
};

/**
 * @brief Configuration for water ingestion detection system
 */
struct WaterIngestionDetectorConfig {
    // Moisture sensor thresholds
    float moisture_detection_threshold{0.15f};      // Minimum level to flag
    float moisture_warning_threshold{0.35f};        // Warning level
    float moisture_critical_threshold{0.60f};       // Critical level
    float moisture_saturation_threshold{0.85f};     // Saturation level

    // Accumulation thresholds
    float accumulation_rate_threshold{0.01f};       // Per second max rate
    float time_weighted_accumulation_limit{300.0f}; // Max time-weighted value

    // Drain monitoring thresholds
    float min_drain_flow_rate_ml_per_min{0.1f};     // Below this is blocked
    float max_pressure_differential_pa{500.0f};     // Max allowed DP
    std::chrono::seconds max_time_without_flow{300}; // Max time without any flow

    // Detection timing requirements (per DO-178C)
    std::chrono::milliseconds max_detection_latency{200};
    uint32_t confirmation_sample_count{3};

    // Temperature correlation settings
    float condensation_risk_margin_c{5.0f};         // Margin above dew point
    float icing_min_temp_c{-10.0f};
    float icing_max_temp_c{2.0f};

    // Cross validation settings
    float cross_probe_moisture_disagreement_threshold{0.2f};

    // Sensor health requirements
    float min_sensor_snr{10.0f};                    // Minimum SNR for validity
    uint32_t min_consecutive_valid_samples{5};
};

/**
 * @brief Water ingestion detection system for pitot-static systems
 *
 * Implements direct water ingestion detection using:
 * 1. Explicit moisture sensors (capacitive, resistive, optical)
 * 2. Drain line flow monitoring and blockage detection
 * 3. Moisture accumulation tracking over time
 * 4. Cross-validation with temperature and pressure data
 *
 * Detection must complete within 200ms per DO-178C Section 3.2 requirements.
 *
 * DAL: B (hazardous failure condition)
 */
class PitotWaterIngestionDetector {
public:
    explicit PitotWaterIngestionDetector(
        const WaterIngestionDetectorConfig& config = WaterIngestionDetectorConfig());

    ~PitotWaterIngestionDetector() = default;

    /**
     * @brief Process sensor data and detect water ingestion
     * @param moisture_readings Current moisture sensor readings
     * @param drain_status Current drain line status
     * @param air_data Current air data measurements
     * @param probe_status Individual probe status
     * @param environmental_temp_c Ambient temperature
     * @param dew_point_c Current dew point temperature
     * @return Detection result with confidence and recommended actions
     */
    WaterIngestionDetectionResult detect(
        const std::vector<MoistureSensorReading>& moisture_readings,
        const std::vector<DrainLineStatus>& drain_status,
        const AirDataMeasurements& air_data,
        const std::vector<PitotProbeStatus>& probe_status,
        float environmental_temp_c,
        float dew_point_c);

    /**
     * @brief Update moisture accumulation model
     * @param moisture_readings Current sensor readings
     * @param drain_status Current drain status
     * @param dt Time delta since last update
     */
    void updateAccumulationModel(
        const std::vector<MoistureSensorReading>& moisture_readings,
        const std::vector<DrainLineStatus>& drain_status,
        double dt);

    /**
     * @brief Get current moisture accumulation state
     * @return Current accumulation state
     */
    MoistureAccumulationState getAccumulationState() const { return accumulation_state_; }

    /**
     * @brief Check drain line health
     * @param drain_status Current drain line status
     * @return true if all drains are functional
     */
    bool checkDrainLineHealth(const std::vector<DrainLineStatus>& drain_status) const;

    /**
     * @brief Detect drain blockage condition
     * @param drain_status Drain status to check
     * @return true if blockage detected
     */
    bool detectDrainBlockage(const DrainLineStatus& drain_status) const;

    /**
     * @brief Calculate condensation risk based on temperature and dew point
     * @param ambient_temp_c Current ambient temperature
     * @param dew_point_c Current dew point
     * @param surface_temp_c Pitot surface temperature (if available)
     * @return Condensation risk factor 0.0 to 1.0
     */
    float calculateCondensationRisk(
        float ambient_temp_c,
        float dew_point_c,
        std::optional<float> surface_temp_c = std::nullopt) const;

    /**
     * @brief Get recommended heater activation based on conditions
     * @param ambient_temp_c Ambient temperature
     * @param moisture_level Current moisture level
     * @param in_precipitation Whether in precipitation
     * @return true if heater should be activated
     */
    bool shouldActivateHeater(
        float ambient_temp_c,
        float moisture_level,
        bool in_precipitation) const;

    /**
     * @brief Reset detector state (after maintenance or system clear)
     */
    void reset();

    /**
     * @brief Get detection history for diagnostics
     * @return Vector of recent detection results
     */
    std::vector<WaterIngestionDetectionResult> getDetectionHistory() const;

    /**
     * @brief Perform built-in test of moisture detection system
     * @return true if BIT passes
     */
    bool performBuiltInTest();

    /**
     * @brief Get current configuration
     * @return Current detector configuration
     */
    const WaterIngestionDetectorConfig& getConfig() const { return config_; }

    /**
     * @brief Update configuration
     * @param config New configuration
     */
    void updateConfig(const WaterIngestionDetectorConfig& config);

    /**
     * @brief Get certification compliance metrics
     * @return Metrics for DO-178C compliance evidence
     */
    struct ComplianceMetrics {
        uint32_t total_detections;
        uint32_t confirmed_detections;
        uint32_t false_positives_detected;
        float average_detection_latency_ms;
        float max_detection_latency_ms;
        float detection_reliability;         // Confirmed / total
        bool meets_timing_requirements;
        std::chrono::steady_clock::time_point last_bit_time;
        bool last_bit_passed;
    };

    ComplianceMetrics getComplianceMetrics() const;

private:
    WaterIngestionDetectorConfig config_;
    MoistureAccumulationState accumulation_state_;

    // Historical data for trend analysis
    struct HistoricalSample {
        std::chrono::steady_clock::time_point timestamp;
        float average_moisture_level;
        float max_moisture_level;
        float drain_flow_rate;
        float ambient_temp_c;
        float dew_point_c;
        bool water_detected;
    };
    std::deque<HistoricalSample> history_;
    static constexpr size_t MAX_HISTORY_SIZE = 100;

    // Detection state tracking
    bool water_ingestion_active_{false};
    uint32_t confirmation_counter_{0};
    std::chrono::steady_clock::time_point first_detection_time_;
    std::chrono::steady_clock::time_point last_detection_time_;

    // Detection history for diagnostics
    std::deque<WaterIngestionDetectionResult> detection_history_;
    static constexpr size_t MAX_DETECTION_HISTORY = 50;

    // Compliance tracking
    ComplianceMetrics compliance_metrics_;

    // Private methods

    /**
     * @brief Validate moisture sensor readings
     * @param readings Sensor readings to validate
     * @return Vector of validated readings
     */
    std::vector<MoistureSensorReading> validateMoistureReadings(
        const std::vector<MoistureSensorReading>& readings) const;

    /**
     * @brief Calculate aggregate moisture level from multiple sensors
     * @param readings Validated sensor readings
     * @return Aggregate moisture level 0.0 to 1.0
     */
    float calculateAggregateMoistureLevel(
        const std::vector<MoistureSensorReading>& readings) const;

    /**
     * @brief Detect moisture anomaly from cross-probe comparison
     * @param readings Sensor readings
     * @param probe_status Probe status for correlation
     * @return true if anomaly detected
     */
    bool detectCrossProbeAnomaly(
        const std::vector<MoistureSensorReading>& readings,
        const std::vector<PitotProbeStatus>& probe_status) const;

    /**
     * @brief Correlate moisture with temperature for validation
     * @param moisture_level Detected moisture level
     * @param temp_c Ambient temperature
     * @param dew_point_c Dew point
     * @return Correlation confidence factor
     */
    float correlateMoistureWithTemperature(
        float moisture_level,
        float temp_c,
        float dew_point_c) const;

    /**
     * @brief Analyze drain flow patterns for anomalies
     * @param drain_status Current drain status
     * @return true if flow anomaly detected
     */
    bool analyzedrainFlowPatterns(
        const std::vector<DrainLineStatus>& drain_status) const;

    /**
     * @brief Update phase state of moisture accumulation
     * @param aggregate_moisture Current aggregate moisture level
     */
    void updateAccumulationPhase(float aggregate_moisture);

    /**
     * @brief Calculate time to threshold (saturation or dry)
     */
    void calculateTimeToThreshold();

    /**
     * @brief Determine detection severity
     * @param moisture_level Aggregate moisture level
     * @param drain_blocked Whether drain is blocked
     * @param accumulation_rate Current accumulation rate
     * @return Severity level
     */
    WaterIngestionDetectionResult::Severity determineSeverity(
        float moisture_level,
        bool drain_blocked,
        float accumulation_rate) const;

    /**
     * @brief Generate recommended actions based on detection result
     * @param result Detection result to augment with actions
     */
    void generateRecommendedActions(WaterIngestionDetectionResult& result) const;

    /**
     * @brief Generate diagnostic evidence string
     * @param readings Sensor readings
     * @param drain_status Drain status
     * @param result Detection result
     * @return Diagnostic evidence string
     */
    std::string generateDiagnosticEvidence(
        const std::vector<MoistureSensorReading>& readings,
        const std::vector<DrainLineStatus>& drain_status,
        const WaterIngestionDetectionResult& result) const;

    /**
     * @brief Add sample to history with size management
     * @param sample Historical sample to add
     */
    void addHistoricalSample(const HistoricalSample& sample);

    /**
     * @brief Update compliance metrics with detection result
     * @param result Detection result
     * @param latency_ms Detection latency
     */
    void updateComplianceMetrics(
        const WaterIngestionDetectionResult& result,
        float latency_ms);
};

/**
 * @brief Moisture sensor hardware abstraction layer
 *
 * Provides standardized interface to various moisture sensor types
 */
class MoistureSensorHAL {
public:
    virtual ~MoistureSensorHAL() = default;

    /**
     * @brief Initialize the moisture sensor
     * @return true if initialization successful
     */
    virtual bool initialize() = 0;

    /**
     * @brief Read current moisture level
     * @return Moisture sensor reading
     */
    virtual MoistureSensorReading read() = 0;

    /**
     * @brief Perform sensor calibration
     * @param dry_reference Dry reference value
     * @param wet_reference Wet reference value
     * @return true if calibration successful
     */
    virtual bool calibrate(float dry_reference, float wet_reference) = 0;

    /**
     * @brief Perform sensor self-test
     * @return true if self-test passes
     */
    virtual bool selfTest() = 0;

    /**
     * @brief Get sensor type
     * @return Sensor type enum
     */
    virtual MoistureSensorType getSensorType() const = 0;

    /**
     * @brief Get sensor ID
     * @return Sensor identifier
     */
    virtual uint8_t getSensorId() const = 0;
};

/**
 * @brief Capacitive moisture sensor implementation
 */
class CapacitiveMoistureSensor : public MoistureSensorHAL {
public:
    explicit CapacitiveMoistureSensor(uint8_t sensor_id);

    bool initialize() override;
    MoistureSensorReading read() override;
    bool calibrate(float dry_reference, float wet_reference) override;
    bool selfTest() override;
    MoistureSensorType getSensorType() const override { return MoistureSensorType::CAPACITIVE; }
    uint8_t getSensorId() const override { return sensor_id_; }

private:
    uint8_t sensor_id_;
    bool initialized_{false};
    float dry_baseline_{0.0f};
    float wet_reference_{1.0f};
    float temperature_coefficient_{0.002f}; // Capacitance change per degree C
    std::chrono::steady_clock::time_point last_calibration_time_;
};

/**
 * @brief Drain line flow sensor interface
 */
class DrainLineSensor {
public:
    virtual ~DrainLineSensor() = default;

    /**
     * @brief Initialize the drain sensor
     * @return true if initialization successful
     */
    virtual bool initialize() = 0;

    /**
     * @brief Get current drain line status
     * @return Drain line status
     */
    virtual DrainLineStatus getStatus() = 0;

    /**
     * @brief Check for blockage
     * @return true if blockage detected
     */
    virtual bool checkBlockage() = 0;

    /**
     * @brief Activate drain heater (if equipped)
     * @param enable true to enable heater
     * @return true if command successful
     */
    virtual bool setHeaterState(bool enable) = 0;

    /**
     * @brief Get drain identifier
     * @return Drain ID
     */
    virtual uint8_t getDrainId() const = 0;
};

/**
 * @brief Integrated water ingestion detection system manager
 *
 * Manages multiple moisture sensors, drain monitors, and the detection algorithm
 */
class IntegratedWaterIngestionSystem {
public:
    IntegratedWaterIngestionSystem();
    ~IntegratedWaterIngestionSystem() = default;

    /**
     * @brief Add moisture sensor to the system
     * @param sensor Moisture sensor to add
     */
    void addMoistureSensor(std::unique_ptr<MoistureSensorHAL> sensor);

    /**
     * @brief Add drain line sensor to the system
     * @param sensor Drain sensor to add
     */
    void addDrainSensor(std::unique_ptr<DrainLineSensor> sensor);

    /**
     * @brief Initialize the integrated system
     * @return true if all components initialize successfully
     */
    bool initialize();

    /**
     * @brief Process detection cycle
     * @param air_data Current air data
     * @param probe_status Probe status
     * @param environmental_temp_c Ambient temperature
     * @param dew_point_c Dew point
     * @return Detection result
     */
    WaterIngestionDetectionResult processCycle(
        const AirDataMeasurements& air_data,
        const std::vector<PitotProbeStatus>& probe_status,
        float environmental_temp_c,
        float dew_point_c);

    /**
     * @brief Get recommended failure mode based on detection
     * @param result Detection result
     * @return Recommended PitotStaticFailureMode
     */
    PitotStaticFailureMode getRecommendedFailureMode(
        const WaterIngestionDetectionResult& result) const;

    /**
     * @brief Perform system-wide built-in test
     * @return true if all BITs pass
     */
    bool performSystemBIT();

    /**
     * @brief Get detector instance
     * @return Reference to detector
     */
    PitotWaterIngestionDetector& getDetector() { return detector_; }
    const PitotWaterIngestionDetector& getDetector() const { return detector_; }

private:
    PitotWaterIngestionDetector detector_;
    std::vector<std::unique_ptr<MoistureSensorHAL>> moisture_sensors_;
    std::vector<std::unique_ptr<DrainLineSensor>> drain_sensors_;
    bool initialized_{false};

    /**
     * @brief Read all moisture sensors
     * @return Vector of sensor readings
     */
    std::vector<MoistureSensorReading> readAllMoistureSensors();

    /**
     * @brief Get all drain line statuses
     * @return Vector of drain statuses
     */
    std::vector<DrainLineStatus> getAllDrainStatuses();
};

} // namespace sensors
} // namespace autopilot

#endif // PITOT_WATER_INGESTION_DETECTOR_H
