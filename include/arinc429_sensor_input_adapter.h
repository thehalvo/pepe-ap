#pragma once

#include <array>
#include <memory>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <functional>
#include <optional>
#include <unordered_map>
#include <vector>
#include <string>
#include "arinc_429_interface.h"
#include "arinc429_aircraft_configuration_codec.h"
#include "ap_types.h"

namespace ap {
class FlightControlComputer;
class SensorInterface;
class SensorVotingAlgorithms;
struct AircraftStatePublication;
class FEPRedundantMonitoringChannels;
}

namespace avionics {

using ap::StatusCode;
using ap::SensorData;
using ap::Knots;
using ap::Feet;
using ap::Degrees;
using ap::FeetPerMinute;
using ap::TimePoint;

/**
 * @brief ARINC 429 Sensor Input Adapter for IR-FCC-01 Compliance
 *
 * Connects ARINC 429 bus interfaces directly to the FCC sensor input path,
 * providing explicit ARINC 429 data reception at minimum 50 Hz update rate
 * per IR-FCC-01 requirements.
 *
 * This adapter bridges the gap between the HAL layer ARINC 429 drivers and
 * the FCC's generic updateSensorData() interface, ensuring that the FCC
 * receives sensor data via ARINC 429 at the required rate.
 *
 * @requirement [IR-FCC-01] Receive sensor data via ARINC 429 at minimum 50 Hz
 * @requirement [FR-FCC-02] Process validated sensor inputs from sensor interface
 * @requirement [PR-SIF-01] Process sensor data at minimum 40 Hz
 */
class ARINC429SensorInputAdapter {
public:
    static constexpr double MINIMUM_UPDATE_RATE_HZ = 50.0;
    static constexpr std::chrono::milliseconds MAX_UPDATE_PERIOD{20};
    static constexpr std::chrono::milliseconds STALE_DATA_TIMEOUT{100};
    static constexpr size_t MAX_ARINC429_INTERFACES = 4;

    /**
     * @brief Configuration for the ARINC 429 sensor input adapter
     */
    struct Config {
        double minimum_update_rate_hz{MINIMUM_UPDATE_RATE_HZ};
        bool enable_rate_monitoring{true};
        bool enable_data_validation{true};
        bool enable_redundancy_voting{true};
        bool require_redundant_sources{false};
        AircraftConfigurationStatusFormat aircraft_configuration_status_format{
            AircraftConfigurationStatusFormat::UNSPECIFIED};
        std::vector<std::string> authoritative_source_priority;
        std::chrono::milliseconds stale_data_timeout{STALE_DATA_TIMEOUT};
        std::chrono::milliseconds compliance_report_interval{1000};
        size_t max_rate_history_samples{1000};
    };

    /**
     * @brief Individual label reception statistics
     */
    struct LabelStatistics {
        ARINC429Label label{};
        std::atomic<uint64_t> words_received{0};
        std::atomic<uint64_t> parity_errors{0};
        std::atomic<uint64_t> ssm_failures{0};
        std::atomic<uint64_t> stale_data_events{0};
        std::chrono::steady_clock::time_point last_reception;
        double average_update_rate_hz{0.0};
        double minimum_update_rate_hz{0.0};
        double maximum_update_rate_hz{0.0};
        bool is_valid{false};

        LabelStatistics() = default;
        explicit LabelStatistics(ARINC429Label l) : label(l) {}

        LabelStatistics(const LabelStatistics& other)
            : label(other.label)
            , words_received(other.words_received.load())
            , parity_errors(other.parity_errors.load())
            , ssm_failures(other.ssm_failures.load())
            , stale_data_events(other.stale_data_events.load())
            , last_reception(other.last_reception)
            , average_update_rate_hz(other.average_update_rate_hz)
            , minimum_update_rate_hz(other.minimum_update_rate_hz)
            , maximum_update_rate_hz(other.maximum_update_rate_hz)
            , is_valid(other.is_valid) {}

        LabelStatistics& operator=(const LabelStatistics& other) {
            if (this != &other) {
                label = other.label;
                words_received.store(other.words_received.load());
                parity_errors.store(other.parity_errors.load());
                ssm_failures.store(other.ssm_failures.load());
                stale_data_events.store(other.stale_data_events.load());
                last_reception = other.last_reception;
                average_update_rate_hz = other.average_update_rate_hz;
                minimum_update_rate_hz = other.minimum_update_rate_hz;
                maximum_update_rate_hz = other.maximum_update_rate_hz;
                is_valid = other.is_valid;
            }
            return *this;
        }
    };

    /**
     * @brief Compliance status for IR-FCC-01
     */
    struct ComplianceStatus {
        bool ir_fcc_01_compliant{false};
        bool minimum_rate_met{false};
        bool all_labels_receiving{false};
        bool data_valid{false};
        double current_update_rate_hz{0.0};
        double minimum_observed_rate_hz{0.0};
        double maximum_observed_rate_hz{0.0};
        uint64_t total_words_received{0};
        uint64_t total_fcc_updates{0};
        uint64_t missed_updates{0};
        bool redundancy_configured{false};
        bool redundant_sources_available{false};
        bool degraded_redundancy{false};
        size_t active_source_count{0};
        std::chrono::steady_clock::time_point last_compliance_check;
        std::string compliance_details;
    };

    /**
     * @brief ARINC 429 to SensorData mapping result
     */
    struct SensorDataMapping {
        struct GPSPositionTransaction {
            uint8_t next_word_index{0};
            uint8_t sdi{0};
            ap::TimePoint start_timestamp{};
            ap::TimePoint last_timestamp{};
            std::array<int32_t, 4> components{};
        };

        ap::SensorData sensor_data;
        bool airspeed_from_arinc{false};
        bool altitude_from_arinc{false};
        bool attitude_from_arinc{false};
        bool pitch_from_arinc{false};
        bool roll_from_arinc{false};
        bool aoa_from_arinc{false};
        std::vector<std::string> aoa_rejected_sources;
        bool rates_from_arinc{false};
        bool pitch_rate_from_arinc{false};
        bool roll_rate_from_arinc{false};
        bool yaw_rate_from_arinc{false};
        bool normal_acceleration_from_arinc{false};
        bool vertical_speed_from_arinc{false};
        bool heading_from_arinc{false};
        bool ground_speed_from_arinc{false};
        bool latitude_from_arinc{false};
        bool longitude_from_arinc{false};
        bool north_velocity_from_arinc{false};
        bool east_velocity_from_arinc{false};
        bool down_velocity_from_arinc{false};
        bool mach_from_arinc{false};
        bool configuration_from_arinc{false};
        uint8_t gps_position_sdi{0};
        uint8_t gps_horizontal_accuracy_sdi{0};
        bool high_precision_gps_position_valid{false};
        bool gps_horizontal_accuracy_input_valid{false};
        GPSPositionTransaction gps_position_transaction;
        std::chrono::steady_clock::time_point mapping_timestamp;
        std::chrono::steady_clock::time_point airspeed_timestamp;
        std::chrono::steady_clock::time_point altitude_timestamp;
        std::chrono::steady_clock::time_point pitch_timestamp;
        std::chrono::steady_clock::time_point roll_timestamp;
        std::chrono::steady_clock::time_point heading_timestamp;
        std::chrono::steady_clock::time_point aoa_timestamp;
        std::chrono::steady_clock::time_point pitch_rate_timestamp;
        std::chrono::steady_clock::time_point roll_rate_timestamp;
        std::chrono::steady_clock::time_point yaw_rate_timestamp;
        std::chrono::steady_clock::time_point normal_acceleration_timestamp;
        std::chrono::steady_clock::time_point vertical_speed_timestamp;
        std::chrono::steady_clock::time_point ground_speed_timestamp;
        std::chrono::steady_clock::time_point latitude_timestamp;
        std::chrono::steady_clock::time_point longitude_timestamp;
        std::chrono::steady_clock::time_point north_velocity_timestamp;
        std::chrono::steady_clock::time_point east_velocity_timestamp;
        std::chrono::steady_clock::time_point down_velocity_timestamp;
        std::chrono::steady_clock::time_point gps_horizontal_accuracy_timestamp;
        std::chrono::steady_clock::time_point gps_position_completion_timestamp;
        std::chrono::steady_clock::time_point mach_timestamp;
        std::chrono::steady_clock::time_point configuration_timestamp;
    };

    ARINC429SensorInputAdapter();
    explicit ARINC429SensorInputAdapter(const Config& config);
    ~ARINC429SensorInputAdapter();

    /**
     * @brief Initialize the adapter
     * @return Status code indicating success or failure
     *
     * @requirement [IR-FCC-01] Initialize ARINC 429 sensor input path
     */
    StatusCode initialize();

    /**
     * @brief Shutdown the adapter
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if adapter is initialized
     * @return True if initialized
     */
    bool isInitialized() const { return initialized_.load(); }

    /**
     * @brief Connect an ARINC 429 interface as sensor input source
     *
     * Registers label handlers for all air data, AHRS, and navigation labels
     * on the specified ARINC 429 interface.
     *
     * @param name Interface name for identification
     * @param interface ARINC 429 interface to connect
     * @return Status code indicating success or failure
     *
     * @requirement [IR-FCC-01] Receive sensor data via ARINC 429
     */
    StatusCode connectARINC429Interface(const std::string& name,
                                        std::shared_ptr<ARINC429Interface> interface);

    /**
     * @brief Disconnect an ARINC 429 interface
     * @param name Interface name to disconnect
     * @return Status code indicating success or failure
     */
    StatusCode disconnectARINC429Interface(const std::string& name);

    enum class FCCConnection { DIRECT_INPUT, MONITORING_ONLY, SCHEDULED_FUSION };

    /**
     * @brief Connect to Flight Control Computer for sensor data delivery
     *
     * All modes supply independent envelope monitoring. Scheduled fusion
     * validates the bus inputs when the fusion task calls acquireForFusion.
     * Only direct input delivers control samples without a publisher.
     *
     * @param fcc Flight Control Computer instance
     * @param connection Whether to also supply direct control inputs
     * @return Status code indicating success or failure
     *
     * @requirement [IR-FCC-01] FCC receives sensor data via ARINC 429
     */
    StatusCode connectFCC(
        std::shared_ptr<ap::FlightControlComputer> fcc,
        FCCConnection connection = FCCConnection::DIRECT_INPUT);

    // A single immutable acquisition binds the publication to its validated channels.
    using ValidatedAcquisition = std::shared_ptr<const std::vector<ap::SensorData>>;
    ValidatedAcquisition acquireForFusion();
    ValidatedAcquisition getValidatedAcquisition() const;
    StatusCode updateFCCWithPublishedState(
        const ap::AircraftStatePublication& publication,
        const ValidatedAcquisition& acquisition);
    StatusCode updateFCCWithPublishedState(
        const ap::AircraftStatePublication& publication,
        const std::vector<ap::SensorData>& channel_data);

    /**
     * Connect the adapter to the sensor interface.
     *
     * Validated ARINC data is published to this interface on every adapter
     * update cycle. The connection is non owning.
     *
     * @param sensor_interface Sensor interface that receives the data
     * @return Status code indicating success or failure
     */
    StatusCode connectSensorInterface(std::shared_ptr<ap::SensorInterface> sensor_interface);

    /**
     * Disconnect the sensor interface from the adapter.
     *
     * @return Status code indicating success or failure
     */
    StatusCode disconnectSensorInterface();

    /**
     * @brief Connect direct per bus monitoring independent of FCC scheduling
     *
     * The monitor is held weakly. Each configured bus source maps to one
     * channel and validated critical words update only that channel.
     */
    StatusCode connectFEPMonitoring(
        const std::shared_ptr<ap::FEPRedundantMonitoringChannels>& monitoring);

    /**
     * @brief Disconnect the direct FEP monitoring path
     */
    void disconnectFEPMonitoring();

    /**
     * Check whether a sensor interface is connected.
     *
     * @return True when the connected sensor interface still exists
     */
    bool isSensorInterfaceConnected() const;

    /**
     * @brief Start ARINC 429 sensor data reception
     *
     * Begins receiving sensor data from connected ARINC 429 interfaces
     * and forwarding to the FCC at minimum 50 Hz.
     *
     * @return Status code indicating success or failure
     *
     * @requirement [IR-FCC-01] Receive at minimum 50 Hz
     */
    StatusCode startReception();

    /**
     * @brief Stop ARINC 429 sensor data reception
     * @return Status code indicating success or failure
     */
    StatusCode stopReception();

    /**
     * @brief Check if reception is active
     * @return True if actively receiving
     */
    bool isReceiving() const { return receiving_.load(); }

    /**
     * @brief Get current sensor data from ARINC 429 sources
     *
     * Returns the most recent sensor data assembled from ARINC 429 words.
     *
     * @return Current sensor data mapping
     *
     * @requirement [FR-FCC-02] Provide validated sensor inputs
     */
    SensorDataMapping getCurrentSensorData() const;

    std::optional<ap::SensorData> getValidatedSensorDataForSource(
        const std::string& interface_name) const;

    /**
     * @brief Get compliance status for IR-FCC-01
     * @return Current compliance status
     *
     * @requirement [IR-FCC-01] Compliance verification
     */
    ComplianceStatus getComplianceStatus() const;

    /**
     * @brief Check if IR-FCC-01 requirements are met
     * @return True if compliant
     *
     * @requirement [IR-FCC-01] Receive sensor data at minimum 50 Hz
     */
    bool isIRFCC01Compliant() const;

    /**
     * @brief Get statistics for a specific ARINC 429 label
     * @param label Label to query
     * @return Label statistics
     */
    LabelStatistics getLabelStatistics(ARINC429Label label) const;

    /**
     * @brief Get all label statistics
     * @return Map of label to statistics
     */
    std::unordered_map<uint8_t, LabelStatistics> getAllLabelStatistics() const;

    /**
     * @brief Get current update rate in Hz
     * @return Update rate in Hz
     *
     * @requirement [IR-FCC-01] Minimum 50 Hz rate monitoring
     */
    double getCurrentUpdateRateHz() const;

    /**
     * @brief Generate IR-FCC-01 compliance report
     * @return Formatted compliance report string
     *
     * @requirement [IR-FCC-01] Certification evidence
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Generate HTML compliance report
     * @param filename Output filename
     * @return True if report generation succeeded
     */
    bool generateHTMLComplianceReport(const std::string& filename) const;

    /**
     * @brief Set callback for sensor data updates
     *
     * Called each time new ARINC 429 sourced sensor data is available.
     *
     * @param callback Function to call on sensor data update
     */
    void setSensorDataCallback(std::function<void(const ap::SensorData&)> callback);

    /**
     * @brief Set callback for compliance status changes
     * @param callback Function to call when compliance status changes
     */
    void setComplianceCallback(std::function<void(const ComplianceStatus&)> callback);

    /**
     * @brief Reset all statistics
     */
    void resetStatistics();

    /**
     * @brief Get number of connected ARINC 429 interfaces
     * @return Number of connected interfaces
     */
    size_t getConnectedInterfaceCount() const;

    /**
     * @brief Check if all required labels are being received
     * @return True if all required labels are active
     */
    bool areAllRequiredLabelsReceiving() const;

private:
    Config config_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> receiving_{false};
    std::atomic<bool> shutdown_requested_{false};

    mutable std::mutex interfaces_mutex_;
    std::unordered_map<std::string, std::shared_ptr<ARINC429Interface>> interfaces_;

    std::weak_ptr<ap::FlightControlComputer> fcc_;
    FCCConnection fcc_connection_ = FCCConnection::DIRECT_INPUT;
    mutable std::mutex fcc_mutex_;

    std::weak_ptr<ap::SensorInterface> sensor_interface_;
    mutable std::mutex sensor_interface_mutex_;
    bool sensor_interface_required_{false};
    ValidatedAcquisition validated_acquisition_;
    uint64_t connection_revision_{0};
    void invalidateAcquisition();
    StatusCode submitPublishedState(const ap::AircraftStatePublication& publication,
                                    const std::vector<ap::SensorData>& channel_data);

    mutable std::mutex sensor_data_mutex_;
    std::mutex scheduled_acquisition_mutex_;
    bool awaiting_first_frame_{true};
    std::unordered_map<std::string, SensorDataMapping> source_sensor_data_;
    std::unique_ptr<ap::SensorVotingAlgorithms> sensor_voting_algorithms_;
    std::chrono::steady_clock::time_point last_fcc_update_;
    std::chrono::steady_clock::time_point first_fcc_update_;

    mutable std::mutex stats_mutex_;
    std::unordered_map<uint8_t, LabelStatistics> label_statistics_;
    std::atomic<uint64_t> total_words_received_{0};
    std::atomic<uint64_t> total_fcc_updates_{0};
    std::atomic<uint64_t> missed_updates_{0};

    std::atomic<double> minimum_observed_rate_hz_{1000.0};
    std::atomic<double> maximum_observed_rate_hz_{0.0};

    std::vector<std::chrono::steady_clock::time_point> update_history_;
    ap::TimePoint last_accepted_measurement_time_{};
    mutable std::mutex history_mutex_;

    std::thread update_thread_;
    std::function<void(const ap::SensorData&)> sensor_data_callback_;
    std::function<void(const ComplianceStatus&)> compliance_callback_;
    mutable std::mutex callback_mutex_;

    void updateThreadFunction();
    void processReceivedWord(const std::string& interface_name, const ARINC429Word& word);
    void invalidateSensorComponentForInvalidWord(
        const std::string& interface_name, const ARINC429Word& word);
    StatusCode registerLabelHandlers(ARINC429Interface* interface, const std::string& interface_name);
    void unregisterLabelHandlers(ARINC429Interface* interface);
    void updateLabelStatistics(ARINC429Label label, const ARINC429Word& word);
    void updateSensorDataFromWord(
        const std::string& interface_name,
        const ARINC429Word& word);
    void deliverSensorDataToFCC(bool scheduled);
    void calculateUpdateRate();
    bool recordAcceptedSensorSample(const ap::SensorData& sample);
    bool recordAcceptedPublishedState(
        const ap::AircraftStatePublication& publication,
        const std::vector<ap::SensorData>& channel_data);
    bool recordAcceptedMeasurement(
        const std::string& source_id,
        ap::TimePoint measurement_time);
    bool isCompleteFreshSensorSample(const ap::SensorData& sample,
                                     ap::TimePoint now) const;
    double getCurrentUpdateRateHzLocked(ap::TimePoint now) const;
    void checkComplianceStatus();
    bool isWordValid(const ARINC429Word& word) const;
    void processFEPMonitoringWord(const std::string& interface_name,
                                  const ARINC429Word& word,
                                  bool source_valid);
    ap::SensorData assembleSensorData() const;
    SensorDataMapping fuseSensorMappingsLocked(
        const std::vector<std::string>& source_ids = {},
        std::chrono::milliseconds freshness_timeout =
            std::chrono::milliseconds::max()) const;
    SensorDataMapping selectAuthoritativeSensorMappingLocked(
        const std::vector<std::string>& rejected_sources) const;
    std::vector<ap::SensorData> selectFCCSensorInputs(
        const std::vector<std::string>& source_candidates,
        const std::vector<std::optional<ap::SensorData>>& source_snapshot) const;
    std::optional<ap::SensorData> getValidatedSensorDataForSourceLocked(
        const std::string& interface_name,
        const std::string& probe_id,
        const SensorDataMapping& mapping,
        ap::TimePoint now) const;
    struct SourceActivity {
        size_t active_count{0};
        bool data_valid{false};
        bool redundant{false};
    };
    SourceActivity assessSourcesLocked(const SensorDataMapping& fused) const;
    bool hasControlMeasurements(const SensorDataMapping& source, ap::TimePoint now) const;

    static bool isAirDataLabel(uint8_t label);
    static bool isAHRSLabel(uint8_t label);
    static bool isNavigationLabel(uint8_t label);
    static bool isCriticalLabel(uint8_t label);

    mutable std::mutex fep_monitoring_mutex_;
    std::weak_ptr<ap::FEPRedundantMonitoringChannels> fep_monitoring_;
    std::unordered_map<std::string, int> fep_monitoring_channels_;
};

/**
 * @brief Factory for creating configured ARINC 429 sensor input adapters
 */
class ARINC429SensorInputAdapterFactory {
public:
    /**
     * @brief Create standard adapter for single channel FCC
     * @return Configured adapter
     */
    static std::unique_ptr<ARINC429SensorInputAdapter> createSingleChannel();

    /**
     * @brief Create adapter for dual redundant FCC configuration
     *
     * Creates an adapter configured for redundant sensor input voting
     * per SR-FCC-01 requirements.
     *
     * @return Configured adapter
     *
     * @requirement [SR-FCC-01] Dual redundant configuration
     */
    static std::unique_ptr<ARINC429SensorInputAdapter> createDualRedundant();
    static std::unique_ptr<ARINC429SensorInputAdapter> createDualRedundant(
        const std::vector<std::string>& source_priority,
        AircraftConfigurationStatusFormat configuration_status_format =
            AircraftConfigurationStatusFormat::UNSPECIFIED);

    /**
     * @brief Create adapter with custom configuration
     * @param config Custom configuration
     * @return Configured adapter
     */
    static std::unique_ptr<ARINC429SensorInputAdapter> create(
        const ARINC429SensorInputAdapter::Config& config);

    /**
     * @brief Create adapter with high availability configuration
     *
     * Creates an adapter with additional redundancy and fault tolerance
     * for DAL A applications.
     *
     * @return Configured adapter
     *
     * @requirement [DR-FCC-01] DAL A development requirements
     */
    static std::unique_ptr<ARINC429SensorInputAdapter> createHighAvailability();
};

} // namespace avionics
