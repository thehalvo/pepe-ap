#pragma once

/**
 * @file sensor_fault_injection_framework.h
 * @brief Artificial Sensor Fault Injection Framework for DO-178C Testing
 *
 * This framework provides comprehensive sensor fault injection capabilities
 * specifically designed for testing sensor interfaces and data fusion logic.
 * It integrates with the existing comprehensive fault injection framework
 * but provides sensor-specific fault patterns and validation capabilities.
 *
 * Requirements addressed:
 * - Sensor Interfaces & Data Fusion: Artificial sensor fault injection framework
 * - DO-178C Section 6.4.3: Robustness Testing
 * - ARP4754A: System Safety Assessment fault scenarios
 */

#include "comprehensive_fault_injection_framework.h"
#include "sensor_interface.h"
#include "sensor_validation_manager.h"
#include "ap_types.h"
#include <memory>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <random>
#include <atomic>

namespace ap {
namespace sensors {
namespace fault_injection {

using namespace ap::fault_injection;

/**
 * @brief Sensor-specific fault patterns for realistic fault injection
 */
enum class SensorFaultPattern {
    // Physical Failure Patterns
    PITOT_ICING,              // Gradual airspeed decrease with eventual freeze
    PITOT_BLOCKAGE,           // Sudden pressure trap causing erroneous readings
    STATIC_PORT_BLOCKAGE,     // Altitude/airspeed errors during climb/descent
    AOA_VANE_DAMAGE,          // Mechanical damage causing offset or oscillation
    AOA_BEARING_FRICTION,     // Increased friction causing sluggish response

    // Electrical/Electronic Failures
    SENSOR_POWER_BROWNOUT,    // Voltage drops affecting accuracy
    EMI_INTERFERENCE,         // Electromagnetic interference patterns
    GROUND_LOOP,              // Ground loop induced noise
    ADC_SATURATION,           // Analog-to-digital converter saturation
    SIGNAL_PATH_RESISTANCE,   // Increased resistance in signal path

    // Environmental Effects
    TEMPERATURE_DRIFT,        // Temperature-induced calibration drift
    VIBRATION_INDUCED_NOISE,  // Mechanical vibration effects
    PRESSURE_HYSTERESIS,      // Pressure sensor hysteresis effects
    HUMIDITY_CONDENSATION,    // Moisture-induced errors

    // GPS-Specific Patterns
    GPS_MULTIPATH,            // Urban canyon multipath errors
    GPS_IONOSPHERIC_DELAY,    // Variable ionospheric delays
    GPS_SIGNAL_ATTENUATION,   // Gradual signal strength reduction
    GPS_CLOCK_DRIFT,          // Receiver clock drift patterns
    GPS_EPHEMERIS_ERROR,      // Satellite position errors

    // INS-Specific Patterns
    GYRO_DRIFT_RATE,          // Gyroscope drift accumulation
    ACCELEROMETER_BIAS,       // Accelerometer bias shifts
    INS_ALIGNMENT_ERROR,      // Platform misalignment
    VIBRATION_RECTIFICATION,  // Vibration-induced bias

    // Complex Failure Modes
    INTERMITTENT_CONNECTION,  // Loose connector behavior
    CROSS_CHANNEL_COUPLING,   // Signal bleed between channels
    COMMON_MODE_FAILURE,      // Multiple sensors affected by same cause
    CASCADE_FAILURE,          // One sensor failure triggering others

    // GPS Interference Patterns
    GPS_JAMMING,              // GPS signal jamming interference
    GPS_SPOOFING,             // GPS spoofing attack pattern
};

/**
 * @brief Sensor types for fault injection targeting
 */
enum class SensorType {
    PITOT_STATIC,             // Pitot static system sensors
    ANGLE_OF_ATTACK,          // AoA vane sensors
    GPS,                      // GPS receivers
    INERTIAL,                 // INS/IMU sensors
    RADAR_ALTIMETER,          // Radio/radar altimeter
    AIR_DATA,                 // General air data sensors
    MAGNETOMETER,             // Magnetic heading sensors
    TEMPERATURE,              // Temperature sensors
    PRESSURE,                 // Pressure sensors
    UNKNOWN                   // Unknown sensor type
};

/**
 * @brief Sensor fault injection configuration with physical modeling
 */
struct SensorFaultConfig : public FaultConfiguration {
    SensorFaultPattern pattern;

    // Physical modeling parameters
    struct PhysicalParameters {
        double initial_value{0.0};
        double target_value{0.0};
        double rate_of_change{1.0};         // Units per second
        double noise_amplitude{0.0};
        double noise_frequency{1.0};        // Hz
        double correlation_factor{0.0};     // For multi-sensor faults

        // Environmental conditions
        double temperature{20.0};           // Celsius
        double pressure{101325.0};          // Pascals
        double humidity{50.0};              // Percentage
        double vibration_level{0.0};        // g RMS
    } physical_params;

    // Sensor-specific parameters
    std::map<std::string, double> sensor_params;

    // Validation parameters
    bool check_detection{true};
    std::chrono::milliseconds expected_detection_time{200};
    bool check_isolation{true};
    std::chrono::milliseconds expected_isolation_time{500};
};

/**
 * @brief Sensor fault injection point with enhanced metadata
 */
struct SensorInjectionPoint {
    std::string sensor_id;
    SensorType sensor_type;
    std::string physical_location;      // e.g., "Left Pitot Probe"
    std::vector<SensorFaultPattern> applicable_patterns;

    // Physical characteristics
    struct PhysicalCharacteristics {
        double nominal_range_min;
        double nominal_range_max;
        double accuracy;                // Percentage or absolute
        double resolution;
        double update_rate;             // Hz
        double time_constant;           // Seconds
    } characteristics;

    // Redundancy information
    std::vector<std::string> redundant_sensors;
    std::string voting_algorithm;

    // Injection callbacks with state preservation
    std::function<void(const SensorFaultConfig&)> inject_fault;
    std::function<void()> restore_normal;
    std::function<SensorData()> get_current_value;
    std::function<bool()> is_faulty;
};

/**
 * @brief Sensor fault injection engine with physical modeling
 */
class SensorFaultInjectionEngine {
public:
    SensorFaultInjectionEngine();
    ~SensorFaultInjectionEngine();

    /**
     * @brief Initialize the sensor fault injection engine
     */
    StatusCode initialize();
    void shutdown();

    /**
     * @brief Register a sensor for fault injection
     */
    void registerSensor(const SensorInjectionPoint& sensor);
    void unregisterSensor(const std::string& sensor_id);

    /**
     * @brief Inject a specific fault pattern into a sensor
     */
    struct SensorFaultResult {
        FaultInjectionResult base_result;

        // Sensor-specific results
        bool physical_model_accurate{true};
        double actual_vs_expected_deviation{0.0};
        std::vector<std::string> affected_redundant_sensors;
        bool voting_algorithm_detected{false};
        bool fusion_algorithm_compensated{false};

        // Timing measurements
        std::chrono::microseconds sensor_response_time{0};
        std::chrono::microseconds validation_detection_time{0};
        std::chrono::microseconds fusion_adaptation_time{0};
    };

    SensorFaultResult injectSensorFault(const std::string& sensor_id,
                                       const SensorFaultConfig& config);

    /**
     * @brief Execute predefined fault patterns
     */
    SensorFaultResult injectPitotIcing(const std::string& pitot_id,
                                      double severity = 0.8,
                                      std::chrono::seconds duration = std::chrono::seconds(30));

    SensorFaultResult injectAOAMalfunction(const std::string& aoa_id,
                                         double offset_degrees,
                                         bool add_oscillation = false);

    SensorFaultResult injectGPSJamming(const std::string& gps_id,
                                      double signal_degradation,
                                      std::chrono::seconds duration = std::chrono::seconds(60));

    SensorFaultResult injectINSDrift(const std::string& ins_id,
                                    double drift_rate_deg_per_hour);

    /**
     * @brief Multi-sensor coordinated fault injection
     */
    struct MultiSensorFault {
        std::vector<std::pair<std::string, SensorFaultConfig>> sensor_faults;
        std::chrono::milliseconds stagger_time{0};  // Time between fault injections
        double correlation{0.0};                     // 0 = independent, 1 = fully correlated
    };

    std::vector<SensorFaultResult> injectMultiSensorFault(const MultiSensorFault& multi_fault);

    /**
     * @brief Common mode failure injection
     */
    std::vector<SensorFaultResult> injectCommonModeFault(
        const std::vector<std::string>& sensor_ids,
        const std::string& common_cause,  // e.g., "power_supply_failure"
        const SensorFaultConfig& base_config);

    /**
     * @brief Progressive fault injection with monitoring
     */
    class ProgressiveFaultInjection {
    public:
        ProgressiveFaultInjection(SensorFaultInjectionEngine* engine,
                                const std::string& sensor_id,
                                const SensorFaultConfig& config);

        void start();
        void stop();
        bool isActive() const { return active_.load(); }

        // Callbacks for monitoring
        void onDetection(std::function<void(std::chrono::microseconds)> callback);
        void onIsolation(std::function<void(std::chrono::microseconds)> callback);
        void onRecovery(std::function<void(std::chrono::microseconds)> callback);

        // Get current fault progression
        double getCurrentFaultIntensity() const;
        std::chrono::milliseconds getElapsedTime() const;

    private:
        SensorFaultInjectionEngine* engine_;
        std::string sensor_id_;
        SensorFaultConfig config_;
        std::atomic<bool> active_{false};
        std::thread progression_thread_;
        std::chrono::steady_clock::time_point start_time_;

        std::function<void(std::chrono::microseconds)> detection_callback_;
        std::function<void(std::chrono::microseconds)> isolation_callback_;
        std::function<void(std::chrono::microseconds)> recovery_callback_;
    };

    std::shared_ptr<ProgressiveFaultInjection> createProgressiveFault(
        const std::string& sensor_id,
        const SensorFaultConfig& config);

    /**
     * @brief Scenario-based testing
     */
    class SensorFaultScenario : public FaultScenario {
    public:
        SensorFaultScenario(const std::string& name, const std::string& description);

        // Add sensor-specific fault scenarios
        void addPitotStaticFailure(std::chrono::milliseconds time);
        void addDualAOADisagreement(std::chrono::milliseconds time);
        void addGPSLossInApproach(std::chrono::milliseconds time);
        void addINSPerformanceDegradation(std::chrono::milliseconds time);
        void addAllWeatherRadarFailure(std::chrono::milliseconds time);

        // Certification test scenarios
        void setupDO178CRobustnessTest();
        void setupTripleRedundancyTest();
        void setupSensorFusionStressTest();
    };

    /**
     * @brief Fault injection validation and analysis
     */
    struct ValidationResults {
        // Detection performance
        struct DetectionMetrics {
            int total_faults_injected{0};
            int faults_detected{0};
            int false_positives{0};
            int false_negatives{0};
            double detection_rate{0.0};
            std::chrono::microseconds average_detection_time{0};
            std::chrono::microseconds worst_detection_time{0};
        } detection;

        // Isolation performance
        struct IsolationMetrics {
            int faults_isolated{0};
            int incorrect_isolations{0};
            double isolation_accuracy{0.0};
            std::chrono::microseconds average_isolation_time{0};
        } isolation;

        // System impact
        struct SystemImpactMetrics {
            int safety_violations{0};
            int performance_degradations{0};
            int successful_recoveries{0};
            std::map<std::string, int> affected_functions;
        } impact;

        // DO-178C compliance
        bool meets_detection_requirements{false};
        bool meets_isolation_requirements{false};
        bool meets_recovery_requirements{false};
        std::vector<std::string> compliance_gaps;
    };

    ValidationResults validateFaultHandling(const std::vector<SensorFaultResult>& results);

    /**
     * @brief Generate certification evidence
     */
    void generateDO178CEvidence(const std::string& output_dir);
    void generateFaultCoverageReport(const std::string& filename);
    void generateRobustnessTestReport(const std::string& filename);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;

    // Internal methods
    void modelPhysicalFault(const SensorInjectionPoint& sensor,
                          const SensorFaultConfig& config,
                          double& output_value);

    double calculateEnvironmentalEffect(const SensorFaultConfig::PhysicalParameters& params,
                                      SensorType sensor_type);

    void applyNoisePattern(double& value, const SensorFaultConfig& config,
                         double time_seconds);

    bool checkFaultPropagation(const std::string& sensor_id,
                             const std::vector<std::string>& affected_systems);
};

/**
 * @brief Factory for creating standard sensor fault scenarios
 */
class SensorFaultScenarioFactory {
public:
    using SensorFaultScenarioPtr = std::shared_ptr<SensorFaultInjectionEngine::SensorFaultScenario>;

    // Critical flight phase scenarios
    static SensorFaultScenarioPtr createTakeoffSensorFailures();
    static SensorFaultScenarioPtr createApproachSensorFailures();
    static SensorFaultScenarioPtr createCruiseSensorFailures();

    // Environmental condition scenarios
    static SensorFaultScenarioPtr createIcingConditions();
    static SensorFaultScenarioPtr createSevereWeather();
    static SensorFaultScenarioPtr createHighAltitudeFailures();

    // Complex failure scenarios
    static SensorFaultScenarioPtr createCascadingFailures();
    static SensorFaultScenarioPtr createCommonCauseFailures();
    static SensorFaultScenarioPtr createByzantineFailures();

    // Certification test scenarios
    static std::vector<SensorFaultScenarioPtr> createDO178CTestSuite();
    static std::vector<SensorFaultScenarioPtr> createARP4761Scenarios();
};

SensorFaultConfig createSensorFaultConfig(SensorFaultPattern pattern,
                                           FaultSeverity severity);

} // namespace fault_injection
} // namespace sensors
} // namespace ap