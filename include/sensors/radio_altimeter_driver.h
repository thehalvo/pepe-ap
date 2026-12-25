#pragma once

// Radio Altimeter Production Hardware Driver
// DO-178C DAL A Compliant Implementation for Flight Control Systems
//
// Implements requirements:
//   FR-SIF-04: At least two independent probes or validated alternative sources for DAL A
//   FR-SIF-06: Flag invalid or spurious sensor data
//   FR-SIF-07: Trigger fallback data sources or pilot alerts
//   PR-SIF-01: Process sensor data at minimum 40Hz
//   PR-SIF-04: End to end latency less than 50ms
//   PR-SIF-05: Flag invalid data within 200ms
//   IR-FCC-01: Receive sensor data via ARINC 429 at minimum 50Hz
//   SR-SIF-04: Power up built in self tests
//   SR-SIF-05: Periodic built in tests during operation
//   SR-SIF-06: Sensor voting logic for redundant inputs
//   SR-SIF-07: Detect and annunciate sensor failures within 500ms
//   DR-SIF-01: Input data validation with range checks and cross sensor comparisons
//   DR-SIF-02: Separate processing paths for redundant sensor channels
//   DR-SIF-03: Configurable sensor weighting for fusion algorithms
//
// DAL: A (catastrophic failure condition, critical for landing safety below 2500 ft AGL)

#include "../sensor_interface.h"
#include "../arinc_429_interface.h"
#include "../hal/arinc_hal_interface.h"
#include "../hal/arinc429_hardware_drivers.h"
#include "../ap_types.h"
#include <memory>
#include <array>
#include <vector>
#include <chrono>
#include <mutex>
#include <atomic>
#include <functional>
#include <string>

namespace ap {

// ARINC 429 label definitions for radio altimeter per ARINC 429 specification
namespace arinc429_labels {
    constexpr uint8_t RADIO_ALTITUDE_BNR = 0264;
    constexpr uint8_t RADIO_ALTITUDE_BCD = 0270;
    constexpr uint8_t RADIO_ALTITUDE_RATE = 0266;
    constexpr uint8_t RADIO_ALT_DECISION_HEIGHT = 0267;
    constexpr uint8_t RADIO_ALT_STATUS = 0265;
    constexpr uint8_t RADIO_ALT_SELF_TEST = 0271;
}

class RadioAltimeterDriver : public RadioAltimeterSensor {
public:
    struct DriverConfig {
        uint8_t num_units = 1;
        uint8_t update_rate_hz = 50;
        bool enable_cross_check = true;
        bool enable_self_test = true;

        static constexpr uint32_t MAX_LATENCY_MS = 50;
        static constexpr uint32_t MIN_UPDATE_RATE_HZ = 40;
        static constexpr uint32_t FAULT_DETECTION_MAX_MS = 200;
        static constexpr uint32_t ANNUNCIATION_MAX_MS = 500;

        static constexpr float RADIO_ALT_ACCURACY_FT = 2.0f;
        static constexpr float RADIO_ALT_RATE_ACCURACY_FPM = 50.0f;
        static constexpr Feet VALID_RANGE_MIN = 0.0;
        static constexpr Feet VALID_RANGE_MAX = 2500.0;
        static constexpr Feet GROUND_PROXIMITY_THRESHOLD = 50.0;

        enum class RedundancyMode {
            DUAL_INDEPENDENT,
            DUAL_WITH_VOTING,
            TRIPLE_WITH_VOTING,
            SINGLE_WITH_MONITOR
        } redundancy_mode = RedundancyMode::SINGLE_WITH_MONITOR;
    };

    struct UnitCalibration {
        uint8_t unit_id = 0;
        float altitude_offset_ft = 0.0f;
        float altitude_scale_factor = 1.0f;
        float rate_offset_fpm = 0.0f;
        float rate_scale_factor = 1.0f;
        float antenna_height_ft = 0.0f;
        std::array<float, 10> terrain_correction_table;
        std::chrono::system_clock::time_point calibration_date;
        std::string calibration_certificate_id;
        bool is_valid = false;

        UnitCalibration() {
            terrain_correction_table.fill(0.0f);
        }
    };

    struct UnitStatus {
        uint8_t unit_id = 0;
        bool is_valid = false;
        bool is_active = false;
        bool self_test_passed = false;
        uint32_t fault_flags = 0;
        uint32_t consecutive_failures = 0;
        std::chrono::steady_clock::time_point last_valid_time;

        Feet radio_altitude_ft = 0.0;
        double altitude_rate_fpm = 0.0;
        float signal_strength_db = 0.0f;
        float measurement_quality = 1.0f;

        avionics::ARINC429SSM last_ssm = avionics::ARINC429SSM::FAILURE_WARNING;
        std::chrono::steady_clock::time_point last_rx_time;
    };

    enum class FailureMode {
        NONE = 0,
        SIGNAL_LOST = 1,
        ANTENNA_FAULT = 2,
        TRANSCEIVER_FAULT = 3,
        CROSS_UNIT_DISAGREEMENT = 4,
        TERRAIN_TRACKING_LOST = 5,
        EXCESSIVE_ALTITUDE_RATE = 6,
        OUT_OF_RANGE = 7,
        SELF_TEST_FAILURE = 8,
        ARINC_BUS_FAULT = 9,
        DATA_STALE = 10,
        CALIBRATION_INVALID = 11,
        TIMING_VIOLATION = 12,
        REDUNDANCY_LOSS = 13
    };

    struct FaultDetectionState {
        std::array<Feet, 20> altitude_history;
        std::array<double, 20> rate_history;
        uint8_t history_index = 0;

        uint32_t signal_loss_counter = 0;
        uint32_t disagreement_counter = 0;
        uint32_t rate_violation_counter = 0;
        uint32_t stale_data_counter = 0;

        std::array<float, 2> unit_agreement_scores;
        float system_agreement_score = 1.0f;

        std::chrono::steady_clock::time_point last_fault_check;
        std::chrono::steady_clock::time_point fault_detection_start;

        FaultDetectionState() {
            altitude_history.fill(0.0);
            rate_history.fill(0.0);
            unit_agreement_scores.fill(1.0f);
        }
    };

    struct IntegrityMonitor {
        float altitude_protection_limit_ft = 20.0f;
        float rate_protection_limit_fpm = 500.0f;

        float computed_altitude_protection = 0.0f;
        float computed_rate_protection = 0.0f;

        bool integrity_available = false;
        bool integrity_valid = false;
        bool exclusion_performed = false;
        uint8_t excluded_unit = 0xFF;

        static constexpr float FAULT_DETECTION_THRESHOLD = 0.5f;
        static constexpr float EXCLUSION_THRESHOLD = 0.8f;
    };

    struct ComputedRadioAltData {
        Feet radio_altitude_ft = 0.0;
        Feet filtered_altitude_ft = 0.0;
        double altitude_rate_fpm = 0.0;
        double filtered_rate_fpm = 0.0;

        float signal_strength_db = 0.0f;
        float measurement_confidence = 1.0f;

        bool in_valid_range = false;
        bool at_decision_height = false;
        bool ground_proximity_warning = false;

        uint8_t active_unit = 0;
        uint8_t num_valid_units = 0;
        bool data_valid = false;
        FailureMode failure_mode = FailureMode::NONE;

        float altitude_accuracy_ft = 0.0f;
        float rate_accuracy_fpm = 0.0f;
    };

    struct KalmanFilterState {
        std::array<float, 2> state;
        std::array<std::array<float, 2>, 2> covariance;
        std::array<std::array<float, 2>, 2> process_noise;
        std::array<float, 2> measurement_noise;

        float altitude_process_variance = 0.5f;
        float rate_process_variance = 10.0f;

        bool initialized = false;
    };

    struct PerformanceMetrics {
        uint32_t total_updates = 0;
        uint32_t missed_updates = 0;
        uint32_t timing_violations = 0;
        uint32_t accuracy_violations = 0;
        uint32_t fault_detections = 0;
        uint32_t decision_height_alerts = 0;
        uint32_t ground_proximity_warnings = 0;
        float max_latency_ms = 0.0f;
        float avg_latency_ms = 0.0f;
        float min_update_rate_hz = 100.0f;
        std::chrono::steady_clock::time_point last_update;
        std::chrono::steady_clock::time_point session_start;
    };

    using DecisionHeightCallback = std::function<void(Feet radio_altitude, Feet decision_height)>;
    using GroundProximityCallback = std::function<void(Feet radio_altitude, double descent_rate)>;
    using FaultCallback = std::function<void(FailureMode mode, const std::string& description)>;

    explicit RadioAltimeterDriver(
        autopilot::hal::ARINC429HAL* arinc_interface,
        const std::string& name = "RadioAltimeter");

    ~RadioAltimeterDriver() override;

    StatusCode initialize() override;
    StatusCode read() override;
    bool isValid() const override;
    StatusCode performHardwareSelfTest() override;
    std::string getName() const override;
    std::chrono::steady_clock::time_point getLastUpdateTime() const override;

    Feet getRadioAltitude() const override;
    double getRadioAltitudeRate() const override;
    bool isInValidRange() const override;
    double getMeasurementConfidence() const override;
    bool isAtDecisionHeight(Feet decision_height) const override;
    bool getGroundProximityWarning() const override;

    StatusCode addUnit(autopilot::hal::ARINC429HAL* unit_interface);
    StatusCode loadCalibration(uint8_t unit_id, const UnitCalibration& calibration);
    StatusCode setDecisionHeight(Feet decision_height);
    StatusCode setGroundProximityThreshold(Feet threshold);

    void registerDecisionHeightCallback(DecisionHeightCallback callback);
    void registerGroundProximityCallback(GroundProximityCallback callback);
    void registerFaultCallback(FaultCallback callback);

    UnitStatus getUnitStatus(uint8_t unit_id) const;
    ComputedRadioAltData getComputedData() const;
    PerformanceMetrics getPerformanceMetrics() const;
    IntegrityMonitor getIntegrityStatus() const;
    FailureMode getCurrentFailureMode() const;

    bool runBuiltInTest();
    bool runPeriodicBIT();
    void resetFaultCounters();

    void setConfig(const DriverConfig& config);
    DriverConfig getConfig() const;

    struct ComplianceReport {
        bool timing_compliant = false;
        bool accuracy_compliant = false;
        bool redundancy_compliant = false;
        bool fault_detection_compliant = false;
        bool overall_compliant = false;

        double measured_update_rate_hz = 0.0;
        double measured_latency_ms = 0.0;
        double measured_accuracy_ft = 0.0;
        double fault_detection_time_ms = 0.0;

        uint8_t active_units = 0;
        uint32_t total_faults_detected = 0;
        uint32_t total_timing_violations = 0;

        std::string report_timestamp;
        std::vector<std::string> non_compliance_reasons;
    };

    ComplianceReport generateComplianceReport() const;

private:
    autopilot::hal::ARINC429HAL* primary_arinc_interface_;
    std::vector<autopilot::hal::ARINC429HAL*> unit_interfaces_;

    std::string name_;
    bool valid_ = false;
    bool initialized_ = false;
    std::chrono::steady_clock::time_point last_update_time_;
    mutable std::mutex data_mutex_;

    DriverConfig config_;
    std::array<UnitCalibration, 3> unit_calibrations_;
    std::array<UnitStatus, 3> unit_status_;

    ComputedRadioAltData current_data_;
    ComputedRadioAltData last_valid_data_;

    FailureMode current_failure_mode_ = FailureMode::NONE;
    FaultDetectionState fault_state_;
    IntegrityMonitor integrity_monitor_;
    KalmanFilterState kalman_state_;
    PerformanceMetrics performance_;

    Feet decision_height_setting_ = 200.0;
    Feet ground_proximity_threshold_ = 50.0;

    DecisionHeightCallback decision_height_callback_;
    GroundProximityCallback ground_proximity_callback_;
    FaultCallback fault_callback_;

    static constexpr uint32_t SIGNAL_LOSS_THRESHOLD = 5;
    static constexpr uint32_t DISAGREEMENT_THRESHOLD = 3;
    static constexpr Feet CROSS_CHECK_TOLERANCE_FT = 10.0;
    static constexpr double RATE_EXCEEDANCE_THRESHOLD_FPM = 8000.0;
    static constexpr uint32_t MAX_CONSECUTIVE_FAILURES = 5;
    static constexpr std::chrono::milliseconds STALE_DATA_THRESHOLD{100};

    bool performPowerOnSelfTest();
    bool testUnit(uint8_t unit_id);
    bool testARINCInterface(autopilot::hal::ARINC429HAL* interface);
    bool loadDefaultCalibration();

    bool readUnit(uint8_t unit_id, ComputedRadioAltData& data);
    bool processARINCWord(const avionics::ARINC429Word& word, uint8_t unit_id);
    bool decodeRadioAltitude(const avionics::ARINC429Word& word, Feet& altitude);
    bool decodeRadioAltitudeRate(const avionics::ARINC429Word& word, double& rate);
    bool decodeUnitStatus(const avionics::ARINC429Word& word, UnitStatus& status);

    void applyCalibration(uint8_t unit_id, Feet& altitude, double& rate);

    void performSensorFusion(const std::array<ComputedRadioAltData, 3>& measurements, uint8_t valid_count);
    void performWeightedVoting(const std::array<ComputedRadioAltData, 3>& measurements, uint8_t valid_count);
    float calculateUnitWeight(uint8_t unit_id);

    void performIntegrityMonitoring(const std::array<ComputedRadioAltData, 3>& measurements, uint8_t valid_count);

    void performFaultDetection(const std::array<ComputedRadioAltData, 3>& measurements, uint8_t valid_count);
    void detectSignalLoss();
    void detectCrossUnitDisagreement(const std::array<ComputedRadioAltData, 3>& measurements, uint8_t valid_count);
    void detectExcessiveRate();
    void detectStaleData();
    void annunciateFault(FailureMode mode, const std::string& description);

    void initializeKalmanFilter();
    void updateKalmanFilter(Feet measurement, double rate_measurement);

    void checkDecisionHeight();
    void checkGroundProximity();

    void updatePerformanceMetrics(float latency_ms);

    bool checkSSMValidity(avionics::ARINC429SSM ssm) const;
    bool isDataFresh(uint8_t unit_id) const;

    void configureARINCFilters();
    void enableRadioAltLabels(autopilot::hal::ARINC429HAL* interface);
};

class RadioAltimeterDriverFactory {
public:
    struct DALAConfig {
        RadioAltimeterDriver::DriverConfig driver_config;
        bool require_dual_units = true;
        bool require_cross_check = true;
        bool require_power_on_bit = true;
        bool require_periodic_bit = true;
        std::chrono::milliseconds bit_interval{60000};
    };

    struct DALBConfig {
        RadioAltimeterDriver::DriverConfig driver_config;
        bool require_single_unit = true;
        bool require_power_on_bit = true;
    };

    static std::unique_ptr<RadioAltimeterDriver> createDALADriver(
        autopilot::hal::ARINC429HAL* primary_interface,
        autopilot::hal::ARINC429HAL* secondary_interface,
        const DALAConfig& config = getDefaultDALAConfig());

    static std::unique_ptr<RadioAltimeterDriver> createDALBDriver(
        autopilot::hal::ARINC429HAL* interface,
        const DALBConfig& config = getDefaultDALBConfig());

    static std::unique_ptr<RadioAltimeterDriver> createHighAvailabilityDriver(
        autopilot::hal::ARINC429HAL* interface_1,
        autopilot::hal::ARINC429HAL* interface_2,
        autopilot::hal::ARINC429HAL* interface_3);

    static DALAConfig getDefaultDALAConfig();
    static DALBConfig getDefaultDALBConfig();
};

}
