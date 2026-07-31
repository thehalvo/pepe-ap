#ifndef FROZEN_PITOT_FALLBACK_INTEGRATION_H
#define FROZEN_PITOT_FALLBACK_INTEGRATION_H

#include "../sensor_fallback_manager.h"
#include "../sensor_frozen_pitot_alert_handler.h"
#include "frozen_pitot_detector.h"
#include "formal_data_source_switching.h"
#include "pitot_static_interface.h"
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

namespace autopilot {
namespace sensors {

/**
 * @brief Integration layer for frozen pitot detection and automatic airspeed fallback
 *
 * Implements FR-SIF-06/FR-SIF-07: Automatically triggers airspeed source switching
 * when frozen pitot status reaches CONFIRMED or CRITICAL. Provides explicit coupling
 * between FrozenPitotDetector detection results and SensorFallbackManager fallback
 * strategies per DO-178C DAL A requirements.
 *
 * DAL: A (catastrophic failure condition)
 */
class FrozenPitotFallbackIntegration {
public:
    /**
     * @brief Fallback activation threshold configuration
     */
    struct FallbackThresholds {
        FrozenPitotDetector::DetectionStatus activation_threshold =
            FrozenPitotDetector::DetectionStatus::CONFIRMED;
        float minimum_confidence_score = 0.75f;
        uint32_t consecutive_detections_required = 2;
        std::chrono::milliseconds max_detection_to_fallback_time{200};
        std::chrono::milliseconds minimum_fallback_duration{5000};
        bool require_cross_sensor_validation = true;
    };

    /**
     * @brief Fallback source priority for frozen pitot scenarios
     */
    struct FallbackSourcePriority {
        std::string source_id;
        FormalDataSourceSwitching::SourcePriority priority;
        double quality_factor;
        bool available;
        std::string description;
    };

    /**
     * @brief Fallback activation record for compliance tracing
     */
    struct FallbackActivationRecord {
        std::chrono::steady_clock::time_point detection_time;
        std::chrono::steady_clock::time_point activation_time;
        std::chrono::steady_clock::time_point deactivation_time;
        FrozenPitotDetector::DetectionStatus trigger_status;
        float detection_confidence;
        uint8_t affected_probe_id;
        std::string previous_source;
        std::string activated_source;
        double detection_to_activation_ms;
        bool met_timing_requirement;
        bool pilot_alerted;
        std::string deactivation_reason;
    };

    /**
     * @brief Integration compliance status for DO-178C reporting
     */
    struct ComplianceStatus {
        bool integration_active;
        bool fallback_manager_connected;
        bool alert_handler_connected;
        bool formal_switching_connected;
        uint32_t total_activations;
        uint32_t timing_violations;
        double average_activation_time_ms;
        double worst_case_activation_time_ms;
        double compliance_rate;
        std::chrono::steady_clock::time_point last_evaluation_time;
        std::vector<std::string> compliance_issues;
    };

    /**
     * @brief Callback type for fallback activation notifications
     */
    using FallbackActivationCallback = std::function<void(const FallbackActivationRecord&)>;

    FrozenPitotFallbackIntegration();
    ~FrozenPitotFallbackIntegration();

    /**
     * @brief Initialize the integration with required components
     * @param fallback_manager Sensor fallback manager for airspeed switching
     * @param alert_handler Alert handler for pilot notifications
     * @param formal_switching Optional formal data source switching logic
     * @return Status code
     */
    ap::StatusCode initialize(
        std::shared_ptr<ap::SensorFallbackManager> fallback_manager,
        std::shared_ptr<FrozenPitotAlertHandler> alert_handler,
        std::shared_ptr<FormalDataSourceSwitching> formal_switching = nullptr);

    /**
     * @brief Configure fallback activation thresholds
     * @param thresholds Threshold configuration
     */
    void configureFallbackThresholds(const FallbackThresholds& thresholds);

    /**
     * @brief Configure fallback source priorities for frozen pitot scenarios
     * @param priorities Ordered list of fallback sources
     */
    void configureFallbackPriorities(const std::vector<FallbackSourcePriority>& priorities);

    /**
     * @brief Process frozen pitot detection result and trigger fallback if needed
     *
     * This is the main integration point. Call this method whenever a new
     * frozen pitot detection result is available.
     *
     * @param detection_result Detection result from FrozenPitotDetector
     * @param air_data Current air data measurements
     * @param aircraft_state Current aircraft state for cross-validation
     * @return True if fallback was activated
     */
    bool processFrozenPitotDetection(
        const FrozenPitotDetector::DetectionResult& detection_result,
        const AirDataMeasurements& air_data,
        const ap::AircraftState& aircraft_state);

    /**
     * @brief Process system-wide frozen pitot detection and trigger fallback
     * @param system_result System detection result from SystemFrozenPitotDetector
     * @param air_data Current air data measurements
     * @param aircraft_state Current aircraft state
     * @return True if fallback was activated
     */
    bool processSystemFrozenPitotDetection(
        const SystemFrozenPitotDetector::SystemDetectionResult& system_result,
        const AirDataMeasurements& air_data,
        const ap::AircraftState& aircraft_state);

    /**
     * @brief Check if fallback is currently active due to frozen pitot
     * @return True if fallback is active
     */
    bool isFallbackActive() const;

    /**
     * @brief Get the currently active fallback source
     * @return Source identifier or empty string if no fallback active
     */
    std::string getActiveFallbackSource() const;

    /**
     * @brief Attempt to recover from fallback to primary source
     *
     * Called when frozen pitot detection returns to NORMAL status.
     * Implements hysteresis to prevent oscillation.
     *
     * @param detection_result Current detection result showing recovery
     * @return True if recovery was successful
     */
    bool attemptRecoveryFromFallback(
        const FrozenPitotDetector::DetectionResult& detection_result);

    /**
     * @brief Force recovery from fallback (manual override)
     * @param override_reason Reason for manual override
     * @return True if recovery was forced
     */
    bool forceRecoveryFromFallback(const std::string& override_reason);

    /**
     * @brief Register callback for fallback activation events
     * @param callback Callback function
     */
    void registerFallbackActivationCallback(FallbackActivationCallback callback);

    /**
     * @brief Get fallback activation history
     * @param max_entries Maximum entries to return
     * @return Activation history records
     */
    std::vector<FallbackActivationRecord> getActivationHistory(
        size_t max_entries = 100) const;

    /**
     * @brief Get current compliance status
     * @return Compliance status structure
     */
    ComplianceStatus getComplianceStatus() const;

    /**
     * @brief Generate DO-178C compliance report
     * @return Formatted compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Reset integration state
     */
    void reset();

private:
    /**
     * @brief Determine if detection result should trigger fallback
     */
    bool shouldActivateFallback(
        const FrozenPitotDetector::DetectionResult& detection_result);

    /**
     * @brief Execute fallback activation
     */
    bool executeFallbackActivation(
        const FrozenPitotDetector::DetectionResult& detection_result,
        const AirDataMeasurements& air_data);

    /**
     * @brief Select best available fallback source
     */
    std::string selectFallbackSource(const AirDataMeasurements& air_data);

    /**
     * @brief Notify pilot via alert handler
     */
    void notifyPilot(
        const FrozenPitotDetector::DetectionResult& detection_result,
        const AirDataMeasurements& air_data);

    /**
     * @brief Record activation for compliance tracking
     */
    void recordActivation(const FallbackActivationRecord& record);

    /**
     * @brief Update compliance metrics
     */
    void updateComplianceMetrics(const FallbackActivationRecord& record);

    /**
     * @brief Check timing constraint satisfaction
     */
    bool checkTimingConstraint(
        std::chrono::steady_clock::time_point detection_time,
        std::chrono::steady_clock::time_point activation_time);

    /**
     * @brief Apply hysteresis to recovery decision
     */
    bool applyRecoveryHysteresis(
        const FrozenPitotDetector::DetectionResult& detection_result);

    /**
     * @brief Notify registered callbacks
     */
    void notifyCallbacks(const FallbackActivationRecord& record);

    // Connected components
    std::shared_ptr<ap::SensorFallbackManager> fallback_manager_;
    std::shared_ptr<FrozenPitotAlertHandler> alert_handler_;
    std::shared_ptr<FormalDataSourceSwitching> formal_switching_;

    // Configuration
    FallbackThresholds thresholds_;
    std::vector<FallbackSourcePriority> fallback_priorities_;

    // State tracking
    bool integration_initialized_;
    bool fallback_active_;
    std::string current_fallback_source_;
    std::string previous_source_;
    std::chrono::steady_clock::time_point fallback_activation_time_;
    uint32_t consecutive_detection_count_;
    FrozenPitotDetector::DetectionStatus last_detection_status_;

    // Recovery hysteresis state
    uint32_t consecutive_normal_count_;
    static constexpr uint32_t RECOVERY_NORMAL_COUNT_THRESHOLD = 10;
    std::chrono::steady_clock::time_point first_normal_after_fallback_;
    static constexpr auto RECOVERY_HYSTERESIS_TIME = std::chrono::seconds(10);

    // Compliance tracking
    std::deque<FallbackActivationRecord> activation_history_;
    static constexpr size_t MAX_ACTIVATION_HISTORY = 1000;
    uint32_t total_activations_;
    uint32_t timing_violations_;
    double total_activation_time_ms_;
    double worst_case_activation_time_ms_;

    // Callbacks
    std::vector<FallbackActivationCallback> callbacks_;

    // Thread safety
    mutable std::mutex state_mutex_;
};

/**
 * @brief Factory for creating configured FrozenPitotFallbackIntegration instances
 */
class FrozenPitotFallbackIntegrationFactory {
public:
    /**
     * @brief Create standard DAL A configuration
     */
    static std::unique_ptr<FrozenPitotFallbackIntegration> createDALA();

    /**
     * @brief Create standard DAL B configuration
     */
    static std::unique_ptr<FrozenPitotFallbackIntegration> createDALB();

    /**
     * @brief Create with custom thresholds
     */
    static std::unique_ptr<FrozenPitotFallbackIntegration> createCustom(
        const FrozenPitotFallbackIntegration::FallbackThresholds& thresholds);

    /**
     * @brief Get default fallback source priorities
     */
    static std::vector<FrozenPitotFallbackIntegration::FallbackSourcePriority>
        getDefaultFallbackPriorities();
};

} // namespace sensors
} // namespace autopilot

#endif // FROZEN_PITOT_FALLBACK_INTEGRATION_H
