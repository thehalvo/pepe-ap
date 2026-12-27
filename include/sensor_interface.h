#ifndef SENSOR_INTERFACE_H
#define SENSOR_INTERFACE_H

#include "ap_types.h"
#include "time_synchronization.h"
#include "sensor_accuracy_validation.h"
#include "sensor_reasonableness_bounds.h"
#include "sensor_power_on_self_test.h"
#include "sensor_hardware_fault_detection.h"
#include "sensor_fallback_manager.h"
#include "sensor_validation_manager.h"
#include "sensor_periodic_bit.h"
#include "sensor_timing_validation.h"
#include "cross_sensor_reasonableness_validator.h"
#include "multi_sensor_correlation_framework.h"
#include "sensor_anomaly_detection_engine.h"
#include "sensor_health_prediction_system.h"
#include "sensor_sample_validation.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <unordered_map>
#include <deque>
#include <optional>
#include <utility>
#include <functional>

namespace ap {

class SensorVotingAlgorithms;

/**
 * @brief Interface for a generic sensor
 * 
 * DAL: B (hazardous failure condition)
 */
class Sensor {
public:
    Sensor() = default;
    explicit Sensor(std::string name) : sensor_name_(std::move(name)) {}
    virtual ~Sensor() = default;

    /**
     * @brief Initialize the sensor
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;

    /**
     * @brief Read the sensor data
     * @return Status code indicating success or failure
     */
    virtual StatusCode read() = 0;

    /**
     * @brief Check if the sensor is valid
     * @return true if the sensor is valid, false otherwise
     */
    virtual bool isValid() const = 0;

    virtual StatusCode performHardwareSelfTest() {
        return StatusCode::ERROR_NOT_SUPPORTED;
    }

    /**
     * @brief Get the sensor name
     * @return Sensor name
     */
    virtual std::string getName() const { return sensor_name_; }

    /**
     * @brief Get the sensor type
     * @return Sensor type as string
     */
    virtual std::string getType() const { return sensor_type_; }

    /**
     * @brief Get the time of the last update
     * @return Time of the last update
     */
    virtual std::chrono::steady_clock::time_point getLastUpdateTime() const = 0;

    /**
     * @brief Get generic sensor data for anomaly detection
     * @return SensorData with current value populated
     */
    virtual autopilot::SensorData getSensorData() const {
        autopilot::SensorData data;
        data.value = 0.0;
        data.timestamp = std::chrono::steady_clock::now();
        return data;
    }

protected:
    std::string sensor_name_;
    std::string sensor_type_;
};

/**
 * @brief Interface for an air data sensor (airspeed, altitude, etc.)
 * 
 * DAL: B (hazardous failure condition)
 */
class AirDataSensor : public Sensor {
public:
    /**
     * @brief Get the airspeed
     * @return Airspeed in knots
     */
    virtual Knots getAirspeed() const = 0;
    
    /**
     * @brief Get the altitude
     * @return Altitude in feet
     */
    virtual Feet getAltitude() const = 0;
    
    /**
     * @brief Get the angle of attack
     * @return Angle of attack in degrees
     */
    virtual Degrees getAngleOfAttack() const = 0;
    
    /**
     * @brief Get the sideslip angle
     * @return Sideslip angle in degrees
     */
    virtual Degrees getSideslipAngle() const = 0;

    virtual double getMach() const { return 0.0; }
};

/**
 * @brief Interface for an inertial sensor (attitude, rates, accelerations)
 * 
 * DAL: B (hazardous failure condition)
 */
class InertialSensor : public Sensor {
public:
    /**
     * @brief Get the attitude
     * @return Attitude (pitch, roll, yaw)
     */
    virtual Attitude getAttitude() const = 0;
    
    /**
     * @brief Get the angular rates
     * @return Angular rates in degrees per second
     */
    virtual void getAngularRates(DegreesPerSecond& pitch_rate, DegreesPerSecond& roll_rate, DegreesPerSecond& yaw_rate) const = 0;
    
    /**
     * @brief Get the accelerations
     * @return Accelerations in g
     */
    virtual void getAccelerations(double& nx, double& ny, double& nz) const = 0;
};

/**
 * @brief Interface for weather radar sensor
 * 
 * Provides weather detection, precipitation intensity, and turbulence information
 * for flight path planning and hazard avoidance per DO-178C requirements.
 * 
 * DAL: B (hazardous failure condition - weather avoidance is safety critical)
 */
class WeatherRadarSensor : public Sensor {
public:
    /**
     * @brief Get current weather data from radar sweep
     * @return Vector of detected weather cells
     */
    virtual std::vector<WeatherCell> getWeatherCells() const = 0;
    
    /**
     * @brief Get radar operating mode
     * @return Current radar mode (Weather, Turbulence, Map, etc.)
     */
    virtual std::string getRadarMode() const = 0;
    
    /**
     * @brief Get radar range setting
     * @return Current radar range in nautical miles
     */
    virtual double getRadarRange() const = 0;
    
    /**
     * @brief Get radar tilt angle
     * @return Current radar tilt angle in degrees
     */
    virtual Degrees getRadarTilt() const = 0;
    
    /**
     * @brief Check if weather hazard is detected on current flight path
     * @param flight_path_azimuth Current flight path azimuth in degrees
     * @param lookahead_distance Lookahead distance in nautical miles
     * @return true if weather hazard detected on flight path
     */
    virtual bool isWeatherHazardOnPath(double flight_path_azimuth, double lookahead_distance) const = 0;
    
    /**
     * @brief Get maximum weather intensity in specified sector
     * @param azimuth_center Center azimuth of sector in degrees
     * @param azimuth_width Width of sector in degrees
     * @param max_range Maximum range to check in nautical miles
     * @return Maximum intensity level (0-7) in sector
     */
    virtual int getMaxIntensityInSector(double azimuth_center, double azimuth_width, double max_range) const = 0;
};

/**
 * @brief Interface for radio altimeter sensor
 * 
 * Provides precise altitude above ground level (AGL) measurements
 * for approach and landing operations per DO-178C requirements.
 * 
 * DAL: A (catastrophic failure condition - critical for landing safety)
 */
class RadioAltimeterSensor : public Sensor {
public:
    /**
     * @brief Get radio altitude (height above ground)
     * @return Radio altitude in feet AGL
     */
    virtual Feet getRadioAltitude() const = 0;
    
    /**
     * @brief Get radio altitude rate of change
     * @return Rate of altitude change in feet per minute
     */
    virtual double getRadioAltitudeRate() const = 0;
    
    /**
     * @brief Check if radio altimeter is in valid operating range
     * @return true if within valid measurement range (typically 0-2500 ft AGL)
     */
    virtual bool isInValidRange() const = 0;
    
    /**
     * @brief Get radio altimeter measurement confidence
     * @return Confidence level (0.0-1.0, 1.0 = highest confidence)
     */
    virtual double getMeasurementConfidence() const = 0;
    
    /**
     * @brief Check for decision height alert
     * @param decision_height Decision height setting in feet AGL
     * @return true if at or below decision height
     */
    virtual bool isAtDecisionHeight(Feet decision_height) const = 0;
    
    /**
     * @brief Get ground proximity warning status
     * @return true if ground proximity warning conditions are met
     */
    virtual bool getGroundProximityWarning() const = 0;
};

/**
 * @brief Interface for windshear detection sensor
 * 
 * Provides windshear detection and alerting for takeoff and approach
 * phases per DO-178C requirements.
 * 
 * DAL: A (catastrophic failure condition - windshear can cause loss of control)
 */
class WindshearDetectionSensor : public Sensor {
public:
    enum WindshearSeverity {
        NO_WINDSHEAR = 0,
        CAUTION = 1,      // Caution level windshear detected
        WARNING = 2,      // Warning level windshear detected
        CRITICAL = 3      // Critical windshear - immediate action required
    };
    
    struct WindshearData {
        WindshearSeverity severity;
        double intensity_knots;        // Windshear intensity in knots
        double gradient_per_100ft;     // Wind gradient per 100 feet
        Degrees wind_direction_deg;    // Wind direction where shear detected
        double distance_nm;            // Distance to windshear in nautical miles
        double altitude_agl_ft;        // Altitude AGL where shear detected
        bool microburst_detected;      // Microburst indication
        bool wind_gusts_detected;      // Wind gust indication
    };
    
    /**
     * @brief Get current windshear detection data
     * @return Windshear data structure with current conditions
     */
    virtual WindshearData getWindshearData() const = 0;
    
    /**
     * @brief Check if windshear warning is active
     * @return true if windshear warning conditions are met
     */
    virtual bool isWindshearWarningActive() const = 0;
    
    /**
     * @brief Check if windshear caution is active
     * @return true if windshear caution conditions are met
     */
    virtual bool isWindshearCautionActive() const = 0;
    
    /**
     * @brief Get windshear escape guidance
     * @param current_airspeed Current airspeed in knots
     * @param current_altitude Current altitude in feet
     * @return Recommended escape maneuver guidance
     */
    virtual std::string getWindshearEscapeGuidance(Knots current_airspeed, Feet current_altitude) const = 0;
    
    /**
     * @brief Check if in windshear-prone flight phase
     * @param flight_phase Current flight phase
     * @param altitude_agl Current altitude AGL in feet
     * @return true if in windshear-susceptible flight phase
     */
    virtual bool isInWindshearPronePhase(const std::string& flight_phase, Feet altitude_agl) const = 0;
    
    /**
     * @brief Get predictive windshear information
     * @param lookahead_distance Lookahead distance in nautical miles
     * @return Predicted windshear conditions ahead
     */
    virtual WindshearData getPredictiveWindshearData(double lookahead_distance) const = 0;
};

/**
 * @brief Sensor Interface manager
 * 
 * Manages multiple sensors and provides a unified interface
 * Ensures 40Hz minimum processing rate and <50ms latency per DO-178C Section 3.2
 * 
 * DAL: B (hazardous failure condition)
 */
class SensorInterface {
public:
    using SensorHealthReportCallback = std::function<StatusCode(
        const std::string&,
        const autopilot::SensorHealthPredictionSystem::HealthReport&)>;
    enum class SensorSourceKind {
        DIRECT,
        BUS
    };

    enum class SensorSourceType {
        AIR_DATA,
        INERTIAL,
        ANGLE_OF_ATTACK,
        POSITION
    };

    static constexpr std::chrono::milliseconds MAX_BUS_SOURCE_AGE{MAX_SENSOR_SAMPLE_AGE};
    static constexpr std::chrono::milliseconds MAX_RATE_SAMPLE_AGE{50};

    struct SensorSourceRegistration {
        std::string source_id;
        std::string interface_name;
        std::string physical_sensor_id;
        SensorSourceKind kind{SensorSourceKind::DIRECT};
        SensorSourceType type{SensorSourceType::AIR_DATA};
        double nominal_rate_hz{0.0};
        std::string redundancy_group;
        bool critical{true};
    };

    struct RedundantSourceSample {
        std::string interface_name;
        SensorData sensor_data;
        std::optional<TimePoint> air_data_timestamp{};
        std::optional<TimePoint> aoa_timestamp{};
        bool aoa_rejected{false};
        std::chrono::milliseconds freshness_timeout{SensorInterface::MAX_BUS_SOURCE_AGE};
        std::optional<TimePoint> inertial_timestamp{};
        std::optional<TimePoint> position_timestamp{};
        std::optional<TimePoint> airspeed_timestamp{};
    };

    // These decisions belong to the same acquisition as the returned data.
    struct InputValidationResult {
        SensorData data;
        std::vector<std::string> rejected_control_interfaces;
        bool current_airspeed_accepted{false};
        bool current_control_inputs_accepted{false};
    };

    struct SensorSourceRuntimeStatus {
        std::string source_id;
        std::string interface_name;
        std::string physical_sensor_id;
        SensorSourceKind kind{SensorSourceKind::BUS};
        SensorSourceType type{SensorSourceType::AIR_DATA};
        bool configured{false};
        bool valid{false};
        bool fresh{false};
        uint64_t accepted_updates{0};
        uint64_t rejected_updates{0};
        std::chrono::steady_clock::time_point last_update{};
        std::chrono::milliseconds freshness_timeout{SensorInterface::MAX_BUS_SOURCE_AGE};
        bool airspeed_valid{false};
        bool airspeed_fresh{false};
        TimePoint airspeed_last_update{};
    };

    struct SensorConnectivitySnapshot {
        std::vector<SensorSourceRuntimeStatus> sources;
        size_t available_air_data_sources{0};
        size_t available_inertial_sources{0};
    };

    struct SensorBusDiagnosticStatus {
        std::string interface_name;
        bool built_in_test_passed{false};
        bool healthy{false};
        double built_in_test_duration_ms{0.0};
        TimePoint built_in_test_checked_at{};
        TimePoint health_checked_at{};
    };

    static constexpr double MIN_UPDATE_RATE_HZ = 40.0;  // Minimum 40Hz per Section 3.2
    static constexpr double MAX_PIPELINE_LATENCY_MS = 50.0;  // Max 50ms latency per Section 3.2
    static constexpr double MAX_FAULT_DETECTION_TIME_MS = 200.0;  // Max 200ms fault detection per Section 3.1
    static constexpr double MIN_AIRSPEED_ACCURACY_KNOTS = 3.0;  // ±3 knots airspeed accuracy
    static constexpr double MIN_GPS_ACCURACY_METERS = 10.0;  // ±10m GPS accuracy
    
    // Formal timing validation constants
    static constexpr double MAX_ACCEPTABLE_PERIOD_MS = 25.0;  // Max period for 40Hz (1000/40 = 25ms)
    static constexpr int MAX_CONSECUTIVE_RATE_VIOLATIONS = 3;  // Max consecutive violations before fault
    static constexpr int TIMING_HISTORY_SIZE = 100;  // Number of measurements to keep for statistics
    
    SensorInterface();
    ~SensorInterface();
    
    /**
     * @brief Initialize the sensor interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update all sensors
     * @return Status code indicating success or failure
     */
    StatusCode update();

    /**
     * @brief Process an externally supplied sensor sample
     * @param sensor_data Complete sensor sample to publish
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data,
                      InputValidationResult* result = nullptr);

    /**
     * @brief Process an input sample and compare it with reference data
     * @param sensor_data Input sample to validate and publish
     * @param reference_data Reference instrumentation sample
     * @return Status code indicating acceptance or reference mismatch
     */
    StatusCode update(const SensorData& sensor_data,
                      const SensorData& reference_data);

    /**
     * @brief Configure reference data for subsequent active input updates
     * @param reference_data Reference instrumentation sample
     * @param reference_source_id Identifier for the reference source
     * @return Status code indicating whether the reference was accepted
     */
    StatusCode setAccuracyReferenceData(
        const SensorData& reference_data,
        const std::string& reference_source_id = {});

    /**
     * @brief Remove the configured accuracy reference
     */
    void clearAccuracyReferenceData();

    /**
     * @brief Check whether an accuracy reference is configured
     * @return true when active input updates have reference data
     */
    bool hasAccuracyReferenceData() const;
    
    /**
     * @brief Get the current sensor data
     * @return Sensor data structure
     */
    SensorData getSensorData() const;
    
    /**
     * @brief Add a new air data sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addAirDataSensor(std::unique_ptr<AirDataSensor> sensor);
    
    /**
     * @brief Add a new inertial sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addInertialSensor(std::unique_ptr<InertialSensor> sensor);
    
    /**
     * @brief Add a new weather radar sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addWeatherRadarSensor(std::unique_ptr<WeatherRadarSensor> sensor);
    
    /**
     * @brief Add a new radio altimeter sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addRadioAltimeterSensor(std::unique_ptr<RadioAltimeterSensor> sensor);
    
    /**
     * @brief Add a new windshear detection sensor
     * @param sensor Pointer to the sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addWindshearDetectionSensor(std::unique_ptr<WindshearDetectionSensor> sensor);

    StatusCode registerBusSensorSource(
        const std::string& source_id,
        const std::string& interface_name,
        SensorSourceType type,
        double nominal_rate_hz,
        const std::string& redundancy_group,
        const std::string& physical_sensor_id = {});

    StatusCode unregisterBusSensorSource(const std::string& source_id);
    void recordBusSensorTiming(const std::string& interface_name, SensorSourceType type,
                               TimePoint first, TimePoint last, TimePoint received);

    std::vector<SensorSourceRegistration> getRegisteredSensorSources() const;
    std::vector<std::pair<std::string, bool>> getDirectSensorConnectivity() const;

    size_t getRegisteredBusSensorSourceCount() const;

    bool checkBusSensorRedundancyCompliance() const;

    bool checkBusSensorRedundancyCompliance(
        const std::vector<std::string>& active_interface_names) const;

    StatusCode updateFromRedundantSources(
        const std::vector<RedundantSourceSample>& source_samples,
        const SensorData& fused_sensor_data,
        std::optional<TimePoint> airspeed_timestamp = std::nullopt,
        InputValidationResult* result = nullptr);

    std::vector<SensorSourceRuntimeStatus> getSensorSourceRuntimeStatus() const;

    SensorConnectivitySnapshot getSensorConnectivitySnapshot(
        std::optional<TimePoint> requested_time = std::nullopt) const;

    static bool sourceSampleCoversType(
        const SensorData& sensor_data, SensorSourceType type);

    StatusCode recordBusDiagnosticStatus(const std::string& interface_name,
                                         bool built_in_test_passed,
                                         bool healthy,
                                         double built_in_test_duration_ms = 0.0,
                                         TimePoint built_in_test_checked_at =
                                             std::chrono::steady_clock::now());
    std::vector<SensorBusDiagnosticStatus> getBusDiagnosticStatuses() const;

    bool isRuntimeBusSensorRedundancyCompliant() const;
    
    /**
     * @brief Get the number of valid air data sensors
     * @return Number of valid air data sensors
     */
    int getValidAirDataSensorCount() const;
    
    /**
     * @brief Get the number of valid inertial sensors
     * @return Number of valid inertial sensors
     */
    int getValidInertialSensorCount() const;
    
    /**
     * @brief Get the number of valid weather radar sensors
     * @return Number of valid weather radar sensors
     */
    int getValidWeatherRadarSensorCount() const;
    
    /**
     * @brief Get the number of valid radio altimeter sensors
     * @return Number of valid radio altimeter sensors
     */
    int getValidRadioAltimeterSensorCount() const;
    
    /**
     * @brief Get the number of valid windshear detection sensors
     * @return Number of valid windshear detection sensors
     */
    int getValidWindshearDetectionSensorCount() const;
    
    /**
     * @brief Run built-in tests on all sensors
     * @return true if all tests pass, false otherwise
     */
    bool runBuiltInTests();
    
    /**
     * @brief Get synchronized sensor data with time alignment
     * @return Synchronized sensor data from all active sensors
     */
    SynchronizedSensorData getSynchronizedSensorData();
    
    /**
     * @brief Enable time synchronization for asynchronous sensors
     * @param enable true to enable time synchronization, false to disable
     * @return Status code indicating success or failure
     */
    StatusCode enableTimeSynchronization(bool enable);
    
    /**
     * @brief Get time synchronization performance metrics
     * @return Performance metrics for certification compliance
     */
    TimeSynchronizationManager::SyncPerformanceMetrics getTimeSyncMetrics() const;
    
    /**
     * @brief Real-time 40Hz processing rate monitoring for DO-178C Section 3.2
     */
    struct ProcessingRateMonitor {
        std::chrono::steady_clock::time_point last_update_time;
        std::chrono::steady_clock::time_point last_complete_delivery_time;
        std::vector<double> recent_periods_ms;
        double current_rate_hz;
        double min_rate_hz;
        double avg_rate_hz;
        int consecutive_violations;
        bool rate_compliant;
        std::chrono::steady_clock::time_point monitoring_start_time;
        int total_updates;
        int rate_violations;
        
        ProcessingRateMonitor() : current_rate_hz(0.0), min_rate_hz(std::numeric_limits<double>::max()),
                                 avg_rate_hz(0.0), consecutive_violations(0), rate_compliant(true),
                                 total_updates(0), rate_violations(0) {
            last_update_time = std::chrono::steady_clock::time_point{};
            last_complete_delivery_time = std::chrono::steady_clock::time_point{};
            monitoring_start_time = std::chrono::steady_clock::now();
            recent_periods_ms.reserve(100); // Reserve space for recent periods
        }
    };
    
    /**
     * @brief End-to-end pipeline latency verification for DO-178C Section 3.2
     */
    struct PipelineLatencyMonitor {
        struct LatencyMeasurement {
            std::chrono::steady_clock::time_point sensor_read_start;
            std::chrono::steady_clock::time_point fusion_start;
            std::chrono::steady_clock::time_point validation_start;
            std::chrono::steady_clock::time_point pipeline_end;
            double total_latency_ms;
            double sensor_read_latency_ms;
            double fusion_latency_ms;
            double validation_latency_ms;
            bool meets_requirement;
        };
        
        std::vector<LatencyMeasurement> recent_measurements;
        double max_latency_ms;
        double avg_latency_ms;
        double current_latency_ms;
        int latency_violations;
        int total_measurements;
        bool latency_compliant;
        
        PipelineLatencyMonitor() : max_latency_ms(0.0), avg_latency_ms(0.0), current_latency_ms(0.0),
                                  latency_violations(0), total_measurements(0), latency_compliant(true) {
            recent_measurements.reserve(100); // Reserve space for recent measurements
        }
    };

    /**
     * @brief Sensor performance metrics for certification compliance
     */
    struct SensorPerformanceMetrics {
        double current_update_rate_hz;
        double avg_update_rate_hz;
        double min_update_rate_hz;
        double max_pipeline_latency_ms;
        double avg_pipeline_latency_ms;
        double fault_detection_latency_ms;
        int total_updates;
        int fault_detections;
        int rate_violations;
        int latency_violations;
        bool timing_compliance;
        bool accuracy_compliance;
        double max_airspeed_error_knots;
        bool airspeed_consensus_available;
        bool airspeed_consensus_compliance;
        double max_airspeed_disagreement_knots;
        double max_position_error_m;
        bool accuracy_measurement_available;
        bool airspeed_accuracy_measurement_available;
        bool airspeed_accuracy_compliance{false};
        bool position_accuracy_measurement_available;
        bool reference_accuracy_measurement_available;
        bool reference_accuracy_compliance;
        SensorAccuracyValidation::ReferenceStatus accuracy_reference_status;
        TimePoint airspeed_accuracy_measurement_timestamp{};
        std::optional<double> validated_airspeed_knots;
        uint64_t reference_accuracy_validation_count;
        uint64_t reference_accuracy_violation_count;
        std::string accuracy_reference_source_id;
        std::chrono::steady_clock::time_point last_update_time;
        
        // Enhanced metrics for formal validation
        ProcessingRateMonitor rate_monitor;
        PipelineLatencyMonitor latency_monitor;
    };
    
    /**
     * @brief Get sensor performance metrics
     * @return Performance metrics for certification compliance
     */
    SensorPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Validate sensor data accuracy per Section 3.2 requirements
     * @param sensor_data Sensor data to validate
     * @param reference_data Reference data for accuracy validation (optional)
     * @return true if accuracy requirements are met
     */
    bool validateSensorAccuracy(const SensorData& sensor_data, const SensorData* reference_data = nullptr) const;
    
    /**
     * @brief Check DAL A redundancy requirements for critical sensors
     * @return true if redundancy requirements are met
     */
    bool checkDALARedundancyCompliance() const;
    
    /**
     * @brief Enable enhanced fault detection for DAL A systems
     * @param enable true to enable enhanced fault detection
     */
    void enableEnhancedFaultDetection(bool enable);
    
    /**
     * @brief Get current sensor fault status
     * @return Bitmask of detected sensor faults
     */
    uint32_t getSensorFaultStatus() const;
    
    /**
     * @brief Explicit 40Hz rate validation enforcement per Section 3.2
     * @return true if 40Hz minimum rate requirement is met
     */
    bool enforce40HzRateValidation() const;
    
    /**
     * @brief Explicit ±3 knots airspeed accuracy validation per Section 3.2
     * @param sensor_data Current sensor data to validate
     * @return true if airspeed accuracy requirement is met
     */
    bool enforceAirspeedAccuracyValidation(const SensorData& sensor_data) const;
    
    /**
     * @brief Explicit ±10m GPS position accuracy validation per Section 3.2
     * @param sensor_data Current sensor data to validate
     * @return true if GPS accuracy requirement is met
     */
    bool enforceGPSAccuracyValidation(const SensorData& sensor_data) const;
    
    /**
     * @brief Explicit 200ms fault detection timing guarantee per Section 3.1
     * @return true if fault detection timing requirement is met
     */
    bool enforce200msFaultDetectionTiming() const;
    
    /**
     * @brief Execute power-on self-test sequence
     * @return POST results
     */
    SensorPowerOnSelfTest::POSTResult executePowerOnSelfTest();
    
    /**
     * @brief Get sensor accuracy validation instance
     * @return Reference to accuracy validation
     */
    SensorAccuracyValidation& getAccuracyValidator() { return *accuracy_validator_; }
    
    /**
     * @brief Get sensor reasonableness bounds instance
     * @return Reference to reasonableness bounds
     */
    SensorReasonablenessBounds& getReasonablenessBounds() { return *reasonableness_bounds_; }
    
    /**
     * @brief Get hardware fault detection instance
     * @return Reference to hardware fault detection
     */
    SensorHardwareFaultDetection& getHardwareFaultDetector() { return *hardware_fault_detector_; }
    
    /**
     * @brief Get fallback manager instance
     * @return Reference to fallback manager
     */
    SensorFallbackManager& getFallbackManager() { return *fallback_manager_; }
    
    /**
     * @brief Get validation manager instance
     * @return Reference to validation manager
     */
    SensorValidationManager& getValidationManager() { return *validation_manager_; }
    
    /**
     * @brief Get periodic BIT instance
     * @return Reference to periodic BIT
     */
    SensorPeriodicBIT& getPeriodicBIT() { return *periodic_bit_; }
    
    /**
     * @brief Enable fallback data source management
     * @param enable true to enable fallback
     */
    void enableFallbackManagement(bool enable);
    
    /**
     * @brief Enable 200ms sensor validation
     * @param enable true to enable validation
     */
    void enable200msValidation(bool enable);
    
    /**
     * @brief Start periodic built-in tests
     * @return Status code
     */
    StatusCode startPeriodicBIT();
    
    /**
     * @brief Stop periodic built-in tests
     */
    void stopPeriodicBIT();

    /**
     * @brief Generate sensor timing compliance report
     * @param filename Output report filename
     * @return true if report generated successfully
     */
    bool generateSensorTimingComplianceReport(const std::string& filename) const;

    /**
     * @brief Get current sensor timing statistics
     * @return Map of sensor ID to timing statistics
     */
    std::unordered_map<std::string, SensorTimingValidation::SensorTimingStatistics> getSensorTimingStats() const;

    /**
     * @brief Check if sensor timing is compliant for DO-178C certification
     * @return true if all timing requirements are met
     */
    bool isSensorTimingCompliant() const;

    // =============== Cross-Sensor Validation ===============

    /**
     * @brief Configuration for enhanced cross-sensor validation
     */
    struct CrossSensorValidationConfig {
        // Enable/disable features
        bool enableCrossSensorReasonableness{true};
        bool enableCorrelationAnalysis{true};
        bool enableAnomalyDetection{true};
        bool enableHealthPrediction{true};

        // Update frequencies
        size_t crossValidationFrequency{10};    // Every N sensor updates
        size_t correlationUpdateFrequency{50};  // Every N sensor updates
        size_t anomalyCheckFrequency{5};        // Every N sensor updates
        size_t healthAssessmentFrequency{100};  // Every N sensor updates

        // Thresholds
        double minCrossSensorConfidence{0.7};   // Minimum acceptable confidence
        double correlationAlertThreshold{0.3};  // Alert if correlation drops below
        double anomalyAlertThreshold{0.7};      // Alert if anomaly score exceeds
        double healthAlertThreshold{0.8};       // Alert if health drops below
    };

    /**
     * @brief Comprehensive cross-sensor validation result
     */
    struct ComprehensiveCrossSensorValidationResult {
        // Overall status
        bool allValidationsPassed{true};
        double overallConfidence{1.0};
        std::chrono::steady_clock::time_point timestamp;

        // Component results (using autopilot namespace for new components)
        autopilot::CrossSensorReasonablenessValidator::ValidationResult crossSensorResult;
        std::unordered_map<std::string, autopilot::MultiSensorCorrelationFramework::CorrelationResult> correlationResults;
        std::unordered_map<std::string, autopilot::SensorAnomalyDetectionEngine::AnomalyResult> anomalyResults;
        std::unordered_map<std::string, autopilot::SensorHealthPredictionSystem::HealthReport> healthReports;

        // Alerts and warnings
        std::vector<std::string> criticalAlerts;
        std::vector<std::string> warnings;
        std::vector<std::string> maintenanceRecommendations;
    };

    /**
     * @brief Initialize enhanced cross-sensor validation
     * @param config Configuration for validation features
     * @return Status code
     */
    StatusCode initializeCrossSensorValidation();
    StatusCode initializeCrossSensorValidation(const CrossSensorValidationConfig& config);

    StatusCode setSensorHealthReportCallback(
        SensorHealthReportCallback callback);

    std::shared_ptr<autopilot::SensorHealthPredictionSystem>
    getSensorHealthPredictionSystem() const;

    /**
     * @brief Perform comprehensive cross-sensor validation
     * @param flightPhase Current flight phase for context-aware validation
     * @return Comprehensive validation result
     */
    ComprehensiveCrossSensorValidationResult performCrossSensorValidation(
        autopilot::FlightPhase flightPhase,
        const SensorData* candidate_data = nullptr);

    /**
     * @brief Get latest cross-sensor validation result
     * @return Most recent comprehensive validation result
     */
    const ComprehensiveCrossSensorValidationResult& getLatestCrossSensorValidationResult() const {
        return latestCrossSensorValidationResult_;
    }

    /**
     * @brief Check if specific sensor pair correlation is healthy
     * @param sensor1Name First sensor name
     * @param sensor2Name Second sensor name
     * @return true if correlation is within expected bounds
     */
    bool isSensorCorrelationHealthy(const std::string& sensor1Name, const std::string& sensor2Name) const;

    /**
     * @brief Get anomaly history for specific sensor
     * @param sensorName Sensor to query
     * @param maxCount Maximum number of recent anomalies to return
     * @return Vector of recent anomaly results
     */
    std::vector<autopilot::SensorAnomalyDetectionEngine::AnomalyResult> getSensorAnomalyHistory(
        const std::string& sensorName, size_t maxCount = 10) const;

    /**
     * @brief Get health prediction for specific sensor
     * @param sensorName Sensor to query
     * @return Health report with RUL prediction
     */
    std::optional<autopilot::SensorHealthPredictionSystem::HealthReport> getSensorHealthPrediction(
        const std::string& sensorName) const;

    /**
     * @brief Train anomaly detection models with historical data
     * @param sensorName Sensor to train models for
     * @param trainingData Historical normal data
     */
    void trainAnomalyModels(const std::string& sensorName, const std::vector<double>& trainingData);

    /**
     * @brief Configure expected sensor relationships
     * @param relationship Expected relationship definition
     */
    void addExpectedSensorRelationship(
        const autopilot::MultiSensorCorrelationFramework::ExpectedRelationship& relationship);

    /**
     * @brief Enable/disable specific physics validation
     * @param relationship Physics relationship to configure
     * @param enabled Enable or disable
     */
    void setPhysicsValidationEnabled(
        autopilot::CrossSensorReasonablenessValidator::PhysicsRelationship relationship, bool enabled);

    /**
     * @brief Generate comprehensive cross-sensor validation report
     * @return Detailed validation report in text format
     */
    std::string generateCrossSensorValidationReport() const;

    /**
     * @brief Convert all sensors to shared_ptr format for cross-validation
     * @return Vector of all sensors as shared pointers
     */
    std::vector<std::shared_ptr<autopilot::Sensor>> getAllSensorsAsSharedPtrs() const;

    /**
     * @brief Timing compliance report structure for certification
     */
    struct TimingComplianceReport {
        bool rate_compliant;
        bool latency_compliant;
        bool overall_compliant;
        double min_achieved_rate_hz;
        double max_achieved_latency_ms;
        int total_rate_violations;
        int total_latency_violations;
        double monitoring_duration_seconds;
        std::chrono::steady_clock::time_point report_timestamp;
    };

    /**
     * @brief Generate formal timing compliance report for certification
     * @return Detailed timing compliance status
     */
    TimingComplianceReport generateTimingComplianceReport() const;

private:
    friend class SensorPowerOnSelfTest;

    /**
     * @brief Validate sensor data
     * @param sensor_data Sensor data to validate
     * @return true if valid, false otherwise
     */
    bool validateSensorData(const SensorData& sensor_data) const;
    
    // Record a delivery in the same critical section that publishes it.
    double updatePerformanceMetricsLocked(double latency_ms,
                                          double fault_detection_latency_ms,
                                          TimePoint accepted_sample);
    bool recordCompleteMeasurementLocked(TimePoint acquisition, TimePoint delivery);
    double getCurrentValidatedRateHzLocked(TimePoint now) const;
    bool isCurrentValidatedRateCompliantLocked(TimePoint now) const;

    /**
     * @brief Perform end-to-end pipeline latency verification
     * @param measurement Complete latency measurement data
     * @return true if latency requirement (<50ms) is met
     */
    bool verifyPipelineLatency(const PipelineLatencyMonitor::LatencyMeasurement& measurement);

    SensorData normalizeExternalSensorData(const SensorData& sensor_data) const;
    StatusCode processExternalSensorData(
        const SensorData& sensor_data,
        const SensorData* reference_data = nullptr,
        SensorValidationManager::AirspeedEncoding encoding =
            SensorValidationManager::AirspeedEncoding::DIRECT,
        std::optional<TimePoint> airspeed_timestamp = std::nullopt,
        InputValidationResult* result = nullptr);
    int countFreshBusSources(SensorSourceType type, TimePoint now) const;
    int countFreshBusAirspeedSources(TimePoint now) const;
    void applyMeasurementFreshnessLocked(SensorData& data, TimePoint now) const;
    bool hasFreshBusRedundancy(TimePoint now) const;
    void runCrossSensorValidation(const SensorData& sensor_data);
    bool validateCandidateCrossSensorData(const SensorData& sensor_data) const;

    std::vector<std::unique_ptr<AirDataSensor>> air_data_sensors_;
    std::vector<std::unique_ptr<InertialSensor>> inertial_sensors_;
    std::unique_ptr<SensorVotingAlgorithms> sensor_voting_algorithms_;
    std::vector<std::unique_ptr<WeatherRadarSensor>> weather_radar_sensors_;
    std::vector<std::unique_ptr<RadioAltimeterSensor>> radio_altimeter_sensors_;
    std::vector<std::unique_ptr<WindshearDetectionSensor>> windshear_detection_sensors_;
    SensorData current_sensor_data_;
    // A receiver must never wait for the statistical analysis of a prior sample.
    struct BusTimingSource {
        std::string source_id;
        std::string interface_name;
        SensorSourceType type;
        TimePoint last_complete_sample{};
    };
    std::mutex bus_timing_mutex_;
    std::vector<BusTimingSource> bus_timing_sources_;
    std::vector<SensorSourceRegistration> source_registrations_;
    std::unordered_map<std::string, SensorSourceRuntimeStatus>
        source_runtime_status_;
    std::unordered_map<std::string, SensorBusDiagnosticStatus>
        bus_diagnostic_statuses_;
    bool runtime_bus_sensor_redundancy_compliant_{false};
    
    // Time synchronization
    std::unique_ptr<TimeSynchronizationManager> time_sync_manager_;
    bool time_sync_enabled_;
    
    // Performance monitoring and certification compliance
    SensorPerformanceMetrics performance_metrics_;
    std::vector<double> update_rate_history_;
    std::vector<double> latency_history_;
    std::chrono::steady_clock::time_point last_metrics_update_;
    
    // Enhanced timing validation for DO-178C compliance
    ProcessingRateMonitor rate_monitor_;
    PipelineLatencyMonitor latency_monitor_;
    std::chrono::steady_clock::time_point system_start_time_;
    
    // Fault detection and redundancy
    bool enhanced_fault_detection_enabled_;
    uint32_t sensor_fault_status_;
    std::vector<std::chrono::steady_clock::time_point> fault_detection_times_;
    
    // New sensor validation components
    std::unique_ptr<SensorAccuracyValidation> accuracy_validator_;
    std::shared_ptr<SensorReasonablenessBounds> reasonableness_bounds_;
    std::unique_ptr<SensorPowerOnSelfTest> power_on_self_test_;
    std::unique_ptr<SensorHardwareFaultDetection> hardware_fault_detector_;
    std::unique_ptr<SensorFallbackManager> fallback_manager_;
    std::unique_ptr<SensorValidationManager> validation_manager_;
    std::unique_ptr<SensorPeriodicBIT> periodic_bit_;

    bool fallback_management_enabled_{true};
    bool validation_manager_enabled_{false};
    
    // Diagnostic snapshots and rejected votes must not advance rate history.
    SensorData last_accepted_direct_data_;
    SensorData last_accepted_external_data_;

    std::optional<SensorData> accuracy_reference_data_;
    void resetReferenceMetricsLocked();

    mutable std::mutex mutex_;

    // Enhanced cross-sensor validation components
    std::unique_ptr<autopilot::CrossSensorReasonablenessValidator> cross_sensor_validator_;
    std::unique_ptr<autopilot::MultiSensorCorrelationFramework> correlation_framework_;
    std::unique_ptr<autopilot::SensorAnomalyDetectionEngine> anomaly_engine_;
    std::shared_ptr<autopilot::SensorHealthPredictionSystem> health_prediction_system_;
    SensorHealthReportCallback sensor_health_report_callback_;

    // Cross-sensor validation state
    CrossSensorValidationConfig cross_sensor_config_;
    ComprehensiveCrossSensorValidationResult latestCrossSensorValidationResult_;
    std::deque<ComprehensiveCrossSensorValidationResult> crossValidationHistory_;
    static constexpr size_t MAX_CROSS_VALIDATION_HISTORY = 1000;

    // Update counters for frequency control
    size_t crossValidationUpdateCounter_{0};
    size_t correlationUpdateCounter_{0};
    size_t anomalyUpdateCounter_{0};
    size_t healthUpdateCounter_{0};
    
    // Sensor fault flags
    enum SensorFaultFlags {
        FAULT_AIRSPEED_ACCURACY = 0x01,
        FAULT_ALTITUDE_ACCURACY = 0x02,
        FAULT_GPS_ACCURACY = 0x04,
        FAULT_UPDATE_RATE = 0x08,
        FAULT_PIPELINE_LATENCY = 0x10,
        FAULT_FAULT_DETECTION_TIME = 0x20,
        FAULT_REDUNDANCY_LOSS = 0x40,
        FAULT_DATA_QUALITY = 0x80,
        FAULT_AIRSPEED_DISAGREEMENT = 0x100
    };

    /**
     * @brief Sensor adapter for cross-validation components
     * Wraps ap::Sensor to provide autopilot::Sensor interface
     */
    class SensorAdapter;
    std::shared_ptr<SensorAdapter> createSensorAdapter(Sensor* sensor) const;
    std::vector<std::shared_ptr<autopilot::Sensor>> getAllSensorsAsSharedPtrsLocked() const;

    class SensorDataAdapter;
    std::vector<std::shared_ptr<autopilot::Sensor>>
    createCurrentSensorDataAdapters(const SensorData* source_data = nullptr) const;

    /**
     * @brief Helper to check if validation should run based on frequency
     */
    bool shouldRunValidation(size_t& counter, size_t frequency) const {
        counter++;
        if (counter >= frequency) {
            counter = 0;
            return true;
        }
        return false;
    }
};

} // namespace ap

#endif // SENSOR_INTERFACE_H
