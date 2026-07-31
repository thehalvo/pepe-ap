#pragma once

/**
 * @file reference_instrumentation_comparison_framework.h
 * @brief Reference Instrumentation Comparison Framework for DO-178C Compliance
 *
 * This framework provides comprehensive comparison capabilities between
 * autopilot sensor data and certified reference instrumentation. It enables
 * validation of sensor accuracy, fusion algorithm performance, and system
 * behavior against known-good reference standards.
 *
 * Requirements addressed:
 * - Sensor Interfaces & Data Fusion: Reference instrumentation comparison framework
 * - DO-178C Section 6.3.4: Requirements-based testing with reference data
 * - ARP4754A: System validation against reference standards
 */

#include "ap_types.h"
#include "sensor_interface.h"
#include "data_fusion.h"
#include <memory>
#include <vector>
#include <map>
#include <functional>
#include <chrono>
#include <string>
#include <atomic>
#include <mutex>

namespace ap {
namespace sensors {
namespace validation {

/**
 * @brief Environmental conditions during testing
 */
struct EnvironmentalConditions {
    double temperature_c{15.0};
    double pressure_hpa{1013.25};
    double humidity_percent{50.0};
    double wind_speed_mps{0.0};
    double wind_direction_deg{0.0};
    double turbulence_intensity{0.0};
};

/**
 * @brief Types of reference instrumentation
 */
enum class ReferenceInstrumentType {
    // Laboratory-grade instruments
    LASER_TRACKER,              // High-precision position/attitude reference
    DIFFERENTIAL_GPS,           // Survey-grade GPS reference
    LABORATORY_ALTIMETER,       // Precision pressure altitude reference
    CALIBRATED_WIND_TUNNEL,    // Airspeed reference in controlled environment
    OPTICAL_AOA_SYSTEM,        // Non-contact AOA measurement
    PRECISION_RATE_TABLE,      // Angular rate reference

    // Flight test instrumentation
    FLIGHT_TEST_BOOM,          // Nose boom with calibrated sensors
    TRAILING_CONE,             // Static pressure reference
    PHOTOTHEODOLITE,           // Ground-based optical tracking
    RADAR_TRACKING,            // Ground radar position reference
    CHASE_PLANE,               // Visual/instrumented reference aircraft

    // Simulation references
    HIL_TRUTH_DATA,           // Hardware-in-the-loop truth values
    FLIGHT_SIMULATOR,         // Certified simulator reference data
    SYNTHETIC_REFERENCE,      // Mathematically generated reference

    // Specialized references
    WEATHER_BALLOON,          // Atmospheric reference data
    GROUND_WEATHER_STATION,   // Surface weather reference
    SATELLITE_IMAGERY        // Weather/terrain reference
};

/**
 * @brief Reference data point with metadata
 */
struct ReferenceDataPoint {
    std::chrono::system_clock::time_point timestamp;
    double value;
    double uncertainty;        // Measurement uncertainty (1-sigma)

    struct Metadata {
        ReferenceInstrumentType instrument_type;
        std::string instrument_id;
        std::string calibration_cert;
        std::chrono::system_clock::time_point calibration_date;

        // Environmental conditions during measurement
        double temperature;    // Celsius
        double pressure;      // Pascals
        double humidity;      // Percentage

        // Quality indicators
        double signal_to_noise_ratio;
        int samples_averaged;
        bool within_calibration;
    } metadata;

    // Data validity
    bool is_valid{true};
    std::vector<std::string> quality_flags;
};

/**
 * @brief Comparison tolerance specifications
 */
struct ComparisonTolerance {
    enum ToleranceType {
        ABSOLUTE,      // Fixed tolerance (e.g., ±2 knots)
        PERCENTAGE,    // Percentage of reference value
        STATISTICAL,   // Based on standard deviations
        DYNAMIC        // Varies with conditions
    };

    ToleranceType type;
    double nominal_value;
    double degraded_value;    // For adverse conditions

    // Statistical tolerances
    double confidence_level{0.95};  // 95% confidence default
    int min_samples{30};

    // Dynamic tolerance parameters
    std::function<double(const ReferenceDataPoint&, const SensorData&)> dynamic_calculator;

    // Condition-based adjustments
    struct ConditionAdjustment {
        std::string condition_name;
        std::function<bool(const ReferenceDataPoint&)> condition_check;
        double tolerance_multiplier;
    };
    std::vector<ConditionAdjustment> adjustments;
};

/**
 * @brief Comparison result with detailed metrics
 */
struct ComparisonResult {
    bool within_tolerance{false};
    double error;                    // Sensor - Reference
    double normalized_error;         // Error / Tolerance
    double reference_value;
    double sensor_value;
    double applied_tolerance;

    // Statistical metrics
    struct Statistics {
        int sample_count{0};
        double mean_error{0.0};
        double std_deviation{0.0};
        double rms_error{0.0};
        double max_error{0.0};
        double min_error{0.0};

        // Time-based statistics
        std::chrono::milliseconds total_duration{0};
        double error_trend{0.0};     // Slope of error over time

        // Distribution analysis
        double skewness{0.0};
        double kurtosis{0.0};
        std::map<double, int> error_histogram;  // Error value -> count
    } statistics;

    // Correlation analysis
    struct Correlation {
        double pearson_coefficient{0.0};
        double lag_correlation{0.0};
        std::chrono::milliseconds optimal_lag{0};
        bool is_statistically_significant{false};
    } correlation;

    // DO-178C compliance
    bool meets_accuracy_requirement{false};
    std::string requirement_id;
    std::vector<std::string> deviations;

    std::chrono::system_clock::time_point comparison_time;
};

/**
 * @brief Reference instrumentation interface
 */
class IReferenceInstrument {
public:
    virtual ~IReferenceInstrument() = default;

    /**
     * @brief Get current reference measurement
     */
    virtual ReferenceDataPoint getCurrentMeasurement() = 0;

    /**
     * @brief Get historical measurements
     */
    virtual std::vector<ReferenceDataPoint> getHistoricalData(
        std::chrono::system_clock::time_point start_time,
        std::chrono::system_clock::time_point end_time) = 0;

    /**
     * @brief Check if instrument is within calibration
     */
    virtual bool isCalibrationValid() const = 0;

    struct InstrumentSpecs {
        ReferenceInstrumentType type;
        double accuracy;              // Absolute accuracy
        double resolution;            // Measurement resolution
        double update_rate;           // Hz
        double measurement_range_min;
        double measurement_range_max;
        std::string model;
        std::string serial_number;
    };

    /**
     * @brief Get instrument specifications
     */
    virtual InstrumentSpecs getSpecs() const = 0;
};

/**
 * @brief Reference instrumentation comparison engine
 */
class ReferenceComparisonEngine {
public:
    ReferenceComparisonEngine();
    ~ReferenceComparisonEngine();

    /**
     * @brief Initialize the comparison engine
     */
    StatusCode initialize();
    void shutdown();

    /**
     * @brief Register reference instrument
     */
    void registerReferenceInstrument(
        const std::string& instrument_id,
        std::shared_ptr<IReferenceInstrument> instrument);

    /**
     * @brief Configure comparison parameters
     */
    void configureComparison(
        const std::string& sensor_id,
        const std::string& reference_instrument_id,
        const ComparisonTolerance& tolerance);

    /**
     * @brief Perform single-point comparison
     */
    ComparisonResult compareWithReference(
        const std::string& sensor_id,
        const SensorData& sensor_data,
        const std::string& reference_instrument_id);

    /**
     * @brief Continuous comparison mode
     */
    class ContinuousComparison {
    public:
        ContinuousComparison(ReferenceComparisonEngine* engine,
                           const std::string& sensor_id,
                           const std::string& reference_id);

        void start(std::chrono::milliseconds sampling_interval);
        void stop();
        bool isRunning() const { return running_.load(); }

        // Real-time monitoring
        ComparisonResult getLatestResult() const;
        ComparisonResult::Statistics getAccumulatedStatistics() const;

        // Alerts
        void setToleranceExceededCallback(
            std::function<void(const ComparisonResult&)> callback);
        void setTrendAnomalyCallback(
            std::function<void(double trend_slope)> callback);

        // Data export
        void exportResults(const std::string& filename) const;

    private:
        ReferenceComparisonEngine* engine_;
        std::string sensor_id_;
        std::string reference_id_;
        std::atomic<bool> running_{false};
        std::thread comparison_thread_;

        mutable std::mutex results_mutex_;
        ComparisonResult latest_result_;
        std::vector<ComparisonResult> all_results_;

        std::function<void(const ComparisonResult&)> tolerance_callback_;
        std::function<void(double)> trend_callback_;
    };

    std::shared_ptr<ContinuousComparison> createContinuousComparison(
        const std::string& sensor_id,
        const std::string& reference_id);

    /**
     * @brief Batch comparison for post-processing
     */
    struct BatchComparisonResult {
        std::vector<ComparisonResult> individual_results;
        ComparisonResult::Statistics overall_statistics;

        // Time series analysis
        struct TimeSeriesAnalysis {
            bool is_stationary{false};
            double autocorrelation{0.0};
            std::vector<double> seasonal_components;
            std::vector<double> trend_components;
        } time_series;

        // Compliance summary
        double compliance_percentage{0.0};
        std::map<std::string, int> requirement_violations;

        // Performance metrics
        struct PerformanceMetrics {
            double availability{0.0};      // Percentage of valid comparisons
            double reliability{0.0};       // Percentage within tolerance
            std::chrono::milliseconds mean_time_between_failures{0};
        } performance;
    };

    BatchComparisonResult performBatchComparison(
        const std::string& sensor_id,
        const std::vector<SensorData>& sensor_data,
        const std::string& reference_id,
        const std::vector<ReferenceDataPoint>& reference_data);

    /**
     * @brief Sensor fusion validation
     */
    struct FusionValidationResult {
        // Individual sensor comparisons
        std::map<std::string, ComparisonResult> sensor_comparisons;

        // Fused output comparison
        ComparisonResult fused_comparison;

        // Fusion algorithm performance
        struct FusionPerformance {
            bool improved_accuracy{false};
            double accuracy_improvement_factor{1.0};
            bool maintained_availability{true};
            std::vector<std::string> degraded_conditions;
        } fusion_performance;

        // Redundancy validation
        struct RedundancyValidation {
            int sensors_available{0};
            int sensors_within_tolerance{0};
            bool voting_correct{true};
            std::string selected_sensor;
        } redundancy;
    };

    FusionValidationResult validateSensorFusion(
        const std::map<std::string, SensorData>& sensor_data,
        const SensorData& fused_output,
        const std::string& reference_id);

    /**
     * @brief Calibration validation
     */
    struct CalibrationValidation {
        bool calibration_valid{true};
        double calibration_error{0.0};
        std::map<double, double> calibration_curve;  // Input -> Error

        struct CalibrationDrift {
            double drift_rate{0.0};        // Units per day
            std::chrono::system_clock::time_point next_calibration_due;
            bool requires_immediate_calibration{false};
        } drift_analysis;

        std::vector<std::string> recommendations;
    };

    CalibrationValidation validateCalibration(
        const std::string& sensor_id,
        const std::string& reference_id,
        const std::vector<std::pair<double, double>>& calibration_points);

    /**
     * @brief Environmental correlation analysis
     */
    struct EnvironmentalCorrelation {
        std::map<std::string, double> correlations;  // Parameter -> correlation

        struct TemperatureEffect {
            double coefficient{0.0};       // Error per degree C
            double reference_temperature{20.0};
            bool is_significant{false};
        } temperature;

        struct PressureEffect {
            double coefficient{0.0};       // Error per Pascal
            double reference_pressure{101325.0};
            bool is_significant{false};
        } pressure;

        struct DynamicEffect {
            double acceleration_sensitivity{0.0};
            double vibration_sensitivity{0.0};
            double angular_rate_sensitivity{0.0};
        } dynamics;
    };

    EnvironmentalCorrelation analyzeEnvironmentalEffects(
        const std::string& sensor_id,
        const std::string& reference_id,
        const std::vector<std::tuple<SensorData, ReferenceDataPoint,
                                    EnvironmentalConditions>>& data);

    /**
     * @brief Generate certification reports
     */
    void generateAccuracyValidationReport(const std::string& filename);
    void generateComplianceMatrixReport(const std::string& filename);
    void generateTrendAnalysisReport(const std::string& filename);

    /**
     * @brief DO-178C evidence generation
     */
    struct DO178CEvidence {
        struct TestEvidence {
            std::string test_id;
            std::string requirement_id;
            ComparisonResult result;
            bool passed{false};
            std::string notes;
        };

        std::vector<TestEvidence> test_results;
        double overall_pass_rate{0.0};

        struct CoverageMetrics {
            int total_requirements{0};
            int tested_requirements{0};
            int passed_requirements{0};
            std::vector<std::string> untested_requirements;
        } coverage;

        bool ready_for_certification{false};
    };

    DO178CEvidence collectDO178CEvidence(
        const std::vector<std::string>& sensor_ids,
        const std::vector<std::string>& requirement_ids);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;

    // Internal methods
    double calculateDynamicTolerance(
        const ReferenceDataPoint& reference,
        const SensorData& sensor,
        const ComparisonTolerance& base_tolerance);

    void applyEnvironmentalCorrections(
        double& sensor_value,
        const ReferenceDataPoint& reference,
        const EnvironmentalCorrelation& correlation);

    bool detectAnomalies(
        const std::vector<ComparisonResult>& results,
        std::vector<std::pair<size_t, std::string>>& anomalies);

    void performTimeAlignment(
        std::vector<SensorData>& sensor_data,
        std::vector<ReferenceDataPoint>& reference_data);
};

/**
 * @brief Factory for standard reference configurations
 */
class ReferenceConfigurationFactory {
public:
    // Standard tolerance configurations
    static ComparisonTolerance createAirspeedTolerance();
    static ComparisonTolerance createAltitudeTolerance();
    static ComparisonTolerance createAttitudeTolerance();
    static ComparisonTolerance createPositionTolerance();
    static ComparisonTolerance createAngularRateTolerance();

    // DO-178C compliant configurations
    static std::map<std::string, ComparisonTolerance> createDO178CTolerances();

    // Environmental adjustment configurations
    static std::vector<ComparisonTolerance::ConditionAdjustment>
        createStandardAdjustments();
};

/**
 * @brief Reference data playback for testing
 */
class ReferenceDataPlayback : public IReferenceInstrument {
public:
    ReferenceDataPlayback(const std::string& data_file);

    // Load reference data from various formats
    void loadFromCSV(const std::string& filename);
    void loadFromJSON(const std::string& filename);
    void loadFromMATLAB(const std::string& filename);

    // Playback control
    void setPlaybackSpeed(double speed_factor);
    void setLooping(bool loop);
    void seek(std::chrono::system_clock::time_point time);

    // IReferenceInstrument implementation
    ReferenceDataPoint getCurrentMeasurement() override;
    std::vector<ReferenceDataPoint> getHistoricalData(
        std::chrono::system_clock::time_point start_time,
        std::chrono::system_clock::time_point end_time) override;
    bool isCalibrationValid() const override { return true; }
    InstrumentSpecs getSpecs() const override;

private:
    std::vector<ReferenceDataPoint> loaded_data_;
    size_t current_index_{0};
    double playback_speed_{1.0};
    bool looping_{false};
    std::chrono::steady_clock::time_point playback_start_;
    InstrumentSpecs specs_;
};

} // namespace validation
} // namespace sensors
} // namespace ap