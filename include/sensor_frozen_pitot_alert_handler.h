#pragma once
#include "sensor_interface.h"
#include "sensors/frozen_pitot_detector.h"
#include "sensors/pitot_static_interface.h"
#include <functional>
#include <queue>

namespace autopilot {
namespace sensors {

/**
 * @brief Alert severity levels for frozen pitot detection
 */
enum class FrozenPitotAlertSeverity {
    INFO,           // Informational - monitoring active
    CAUTION,        // Caution - suspicious patterns detected
    WARNING,        // Warning - frozen pitot suspected
    CRITICAL        // Critical - frozen pitot confirmed, immediate action required
};

/**
 * @brief Frozen pitot alert information
 */
struct FrozenPitotAlert {
    FrozenPitotAlertSeverity severity;
    std::string message;
    std::chrono::steady_clock::time_point timestamp;
    uint8_t affected_probe_id;
    float confidence_score;
    float time_to_detect_ms;
    PitotStaticFailureMode failure_mode;

    // Recommended actions
    std::vector<std::string> recommended_actions;

    // Alert metadata
    bool acknowledged{false};
    std::chrono::steady_clock::time_point acknowledged_time;
    std::string acknowledged_by;
};

/**
 * @brief Handler for frozen pitot alerts integrated with SensorInterface
 *
 * Provides alert generation, management, and crew notification for
 * frozen pitot tube conditions per DO-178C requirements.
 */
class FrozenPitotAlertHandler {
public:
    /**
     * @brief Alert callback function type
     */
    using AlertCallback = std::function<void(const FrozenPitotAlert&)>;

    FrozenPitotAlertHandler();

    /**
     * @brief Process frozen pitot detection result and generate alerts
     *
     * @param detection Detection result from frozen pitot detector
     * @param airData Current air data measurements
     * @return Generated alert if warranted
     */
    std::optional<FrozenPitotAlert> processDetectionResult(
        const FrozenPitotDetector::DetectionResult& detection,
        const AirDataMeasurements& airData
    );

    /**
     * @brief Register callback for alert notifications
     */
    void registerAlertCallback(AlertCallback callback);

    /**
     * @brief Get current active alerts
     */
    std::vector<FrozenPitotAlert> getActiveAlerts() const;

    /**
     * @brief Acknowledge an alert
     */
    void acknowledgeAlert(size_t alertId, const std::string& acknowledgedBy);

    /**
     * @brief Clear resolved alerts
     */
    void clearResolvedAlerts();

    /**
     * @brief Get alert history
     */
    std::vector<FrozenPitotAlert> getAlertHistory() const;

    /**
     * @brief Generate crew alert message
     */
    std::string generateCrewAlertMessage(const FrozenPitotAlert& alert) const;

private:
    std::vector<AlertCallback> callbacks_;
    std::deque<FrozenPitotAlert> activeAlerts_;
    std::deque<FrozenPitotAlert> alertHistory_;
    static constexpr size_t MAX_ALERT_HISTORY = 100;

    // Alert state tracking
    FrozenPitotDetector::DetectionStatus lastDetectionStatus_{FrozenPitotDetector::DetectionStatus::NORMAL};
    std::chrono::steady_clock::time_point lastAlertTime_;
    static constexpr auto MIN_ALERT_INTERVAL = std::chrono::seconds(10);

    /**
     * @brief Determine alert severity based on detection status
     */
    FrozenPitotAlertSeverity determineSeverity(
        const FrozenPitotDetector::DetectionResult& detection
    ) const;

    /**
     * @brief Generate recommended actions based on severity
     */
    std::vector<std::string> generateRecommendedActions(
        FrozenPitotAlertSeverity severity,
        const AirDataMeasurements& airData
    ) const;

    /**
     * @brief Notify registered callbacks
     */
    void notifyCallbacks(const FrozenPitotAlert& alert);
};

/**
 * @brief Integration helper for SensorInterface
 *
 * Extends SensorInterface with frozen pitot alert capabilities
 */
class SensorInterfaceFrozenPitotExtension {
public:
    /**
     * @brief Add frozen pitot alert handling to SensorInterface
     *
     * @param sensorInterface The sensor interface to extend
     * @param pitotDriver The pitot static driver with frozen pitot detection
     */
    static void integrateWithSensorInterface(
        ap::SensorInterface& sensorInterface,
        PitotStaticSystem& pitotDriver
    );

    /**
     * @brief Update sensor fault flags for frozen pitot
     */
    static void updateFaultFlags(
        ap::SensorInterface& sensorInterface,
        const FrozenPitotAlert& alert
    );

    /**
     * @brief Add frozen pitot specific fault flag
     */
    static constexpr uint32_t FAULT_FROZEN_PITOT = 0x100;

    /**
     * @brief Create enhanced sensor interface with frozen pitot support
     */
    static std::unique_ptr<ap::SensorInterface> createEnhancedSensorInterface();

private:
    static FrozenPitotAlertHandler alertHandler_;
};

/**
 * @brief Crew alerting system integration for frozen pitot
 */
class FrozenPitotCrewAlerting {
public:
    enum class AlertLevel {
        LEVEL_1_WARNING,    // Red - Immediate action required
        LEVEL_2_CAUTION,    // Amber - Timely action required
        LEVEL_3_ADVISORY    // White/Cyan - Crew awareness required
    };

    struct CrewAlert {
        AlertLevel level;
        std::string masterWarning;      // Master warning light text
        std::string eicasMessage;       // EICAS/ECAM message
        std::string auralWarning;       // Aural warning text
        bool inhibitDuringTakeoff;      // Inhibit during takeoff roll
        bool inhibitDuringLanding;      // Inhibit during landing
        std::chrono::seconds displayDuration;
    };

    /**
     * @brief Generate crew alert based on frozen pitot detection
     */
    static CrewAlert generateCrewAlert(const FrozenPitotAlert& alert);

    /**
     * @brief Format EICAS/ECAM message
     */
    static std::string formatEICASMessage(
        const FrozenPitotAlert& alert,
        const AirDataMeasurements& airData
    );

    /**
     * @brief Determine if alert should be inhibited
     */
    static bool shouldInhibitAlert(
        const FrozenPitotAlert& alert,
        ap::FlightPhase phase,
        float radioAltitude
    );
};

/**
 * @brief Maintenance alert generator for frozen pitot
 */
class FrozenPitotMaintenanceAlert {
public:
    struct MaintenanceMessage {
        std::string messageCode;        // Maintenance message code
        std::string description;        // Detailed description
        std::string troubleshooting;    // Troubleshooting steps
        std::vector<std::string> spareParts;
        bool deferrable;               // Can be deferred per MEL
        std::string melReference;      // MEL reference if applicable
    };

    /**
     * @brief Generate maintenance message for frozen pitot
     */
    static MaintenanceMessage generateMaintenanceMessage(
        const FrozenPitotAlert& alert,
        const std::vector<PitotProbeStatus>& probeStatus
    );

    /**
     * @brief Log maintenance event
     */
    static void logMaintenanceEvent(
        const FrozenPitotAlert& alert,
        const MaintenanceMessage& message
    );
};

} // namespace sensors
} // namespace autopilot