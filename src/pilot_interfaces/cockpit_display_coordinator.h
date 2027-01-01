#ifndef COCKPIT_DISPLAY_COORDINATOR_H
#define COCKPIT_DISPLAY_COORDINATOR_H

#include "mode_control_panel.h"
#include "primary_flight_display.h"
#include "navigation_display.h"
#include "aural_alert_system.h"
#include "warning_system.h"
#include "external_warning_interface.h"
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <memory>
#include <vector>
#include <mutex>
#include <functional>
#include <unordered_map>

namespace ap {
class ARINC664DisplayDriver;
class CockpitDisplayRenderer;
class StallProtectionSystem;
struct ModeSelectRequestPayload;
}

namespace pilot_interfaces {

enum class DisplayPriority {
    CRITICAL = 0,   // Highest priority - safety critical
    WARNING = 1,    // High priority warnings
    CAUTION = 2,    // Cautions
    ADVISORY = 3,   // Advisory information
    STATUS = 4      // Normal status information
};

struct DisplayAlert {
    std::string message;
    std::string source_id;
    DisplayPriority priority;
    bool requires_acknowledgment;
    uint32_t timestamp_ms;
    uint32_t display_duration_ms;
    bool acknowledged;
    bool aural_active{false};
};

struct AuralCommand {
    std::string callout;
    float volume;  // 0.0-1.0
    bool interrupt_current;
    uint32_t timestamp_ms;
    bool mode_callout{false};
};

class CockpitDisplayCoordinator {
public:
    CockpitDisplayCoordinator();
    ~CockpitDisplayCoordinator();
    
    // Initialize all display components
    void initialize(AutopilotFlightDirector* afd,
                   SensorInterface* sensors,
                   FlightEnvelopeProtection* fep,
                   FMSInterface* fms,
                   NavigationDatabaseManager* nav_db,
                   TCASInterface* tcas,
                   WeatherRadarInterface* weather_radar,
                   WarningSystem* warning_system,
                   std::shared_ptr<ap::StallProtectionSystem> stall_protection = {});

    bool connectMCPInputDriver(
        std::shared_ptr<ap::ARINC664DisplayDriver> driver);
    void disconnectMCPInputDriver();

    bool connectDisplayOutput(
        std::shared_ptr<ap::ARINC664DisplayDriver> driver);
    void disconnectDisplayOutput();

    bool connectDisplayRenderer(ap::CockpitDisplayRenderer* renderer);
    void disconnectDisplayRenderer();
    
    // Get display components
    ModeControlPanel* getMCP() { return mcp_.get(); }
    PrimaryFlightDisplay* getPFD() { return pfd_.get(); }
    NavigationDisplay* getND() { return nd_.get(); }
    
    // Update all displays
    void update(double dt);
    
    // Alert management
    void addAlert(const std::string& message, DisplayPriority priority,
                 bool requires_ack = false, uint32_t duration_ms = 0,
                 const std::string& source_id = {},
                 bool aural_active = false);
    void acknowledgeAlert(size_t alert_index);
    void clearAlert(size_t alert_index);
    std::vector<DisplayAlert> getActiveAlerts() const;
    
    // Aural alert coordination
    void queueAuralAlert(const std::string& callout, float volume = 1.0f,
                        bool interrupt = false, bool mode_callout = false);
    void processAuralQueue();
    
    // Display synchronization
    void syncMCPWithAutopilot();
    void syncDisplaysWithMCP();
    
    // Display configuration
    void setDisplayBrightness(uint8_t brightness);
    void setDisplayUnits(bool metric);
    
    // Test modes
    void activateDisplayTest(bool active);
    void activateLampTest(bool active);
    
    // DO-178C compliance monitoring
    struct ComplianceMetrics {
        bool mcp_timing_compliant;
        bool pfd_timing_compliant;
        bool nd_timing_compliant;
        bool aural_timing_compliant;
        uint32_t max_coordination_time_ms;
        uint32_t last_update_duration_ms;
    };
    ComplianceMetrics getComplianceMetrics() const;
    
    // Callback registration
    using AlertCallback = std::function<void(const DisplayAlert&)>;
    void registerAlertCallback(AlertCallback callback);
    
private:
    // Display components
    std::unique_ptr<ModeControlPanel> mcp_;
    std::unique_ptr<PrimaryFlightDisplay> pfd_;
    std::unique_ptr<NavigationDisplay> nd_;
    std::shared_ptr<ap::ARINC664DisplayDriver> mcp_input_driver_;
    int mcp_input_callback_id_{0};
    std::shared_ptr<ap::ARINC664DisplayDriver> display_output_driver_;
    ap::CockpitDisplayRenderer* display_renderer_{nullptr};
    int annunciation_callback_id_{0};
    AutopilotMode last_annunciation_mode_{AutopilotMode::NONE};
    AutopilotState latest_cockpit_state_{};
    bool latest_cockpit_state_available_{false};
    AutopilotMode last_coordinated_mode_{AutopilotMode::NONE};
    mutable std::mutex display_output_mutex_;
    
    // System references
    AutopilotFlightDirector* afd_{nullptr};
    ap::SensorInterface* sensor_interface_{nullptr};
    ap::AuralAlertSystem* aural_system_{nullptr};
    ap::WarningSystem* warning_system_{nullptr};
    std::shared_ptr<ap::StallProtectionSystem> stall_protection_system_;
    
    // Alert management
    std::vector<DisplayAlert> active_alerts_;
    mutable std::mutex alerts_mutex_;
    std::vector<AlertCallback> alert_callbacks_;
    
    // Aural queue
    std::vector<AuralCommand> aural_queue_;
    mutable std::mutex aural_mutex_;
    bool aural_playing_{false};
    uint32_t aural_end_time_ms_{0};
    bool direct_stall_annunciation_active_{false};
    bool direct_stall_audio_active_{false};
    
    // Display state
    struct DisplayState {
        uint8_t brightness{100};
        bool metric_units{false};
        bool test_mode{false};
        bool lamp_test{false};
    } display_state_;
    
    // Timing compliance
    ComplianceMetrics compliance_metrics_;
    uint32_t last_update_start_ms_{0};
    
    // Internal coordination methods
    void updateModeIntegrityAlert();
    void coordinateModeChanges(const AutopilotState* cockpit_state);
    ap::StatusCode onModeAnnunciation(
        const ap::ModeAnnunciation& annunciation,
        const ap::ModeAnnunciationConfig& config);
    void publishDisplayFrames();
    void coordinateWarnings();
    void coordinateAuralAlerts();
    void updateAlertDisplay();
    void pruneExpiredAlerts();
    
    // MCP callbacks
    void onMCPStateChange(const MCPState& state);
    void receiveMCPModeSelectRequest(const ap::ModeSelectRequestPayload& request);
    
    // Warning system integration
    void processWarningSystemAlerts();
    void processFEPAlerts();
    void processTCASAlerts();
    void updateSensorFailureAnnunciations();
    bool publishSensorFailureAnnunciation(const std::string& message,
                                           bool active);
    void publishWarningAnnunciation(const DisplayAlert& alert, bool active);
    void replayActiveWarningAnnunciations();
    void removeAlertByMessage(const std::string& message);
    void removeAlertBySourceId(const std::string& source_id);
    void replayActiveSensorFailureAnnunciations();
    bool beginSensorFaultDispatch();
    void endSensorFaultDispatch();
    void stopSensorFaultDispatch();

    struct SensorFailureAnnunciation {
        std::string message;
    };

    std::unordered_map<std::string, SensorFailureAnnunciation>
        active_sensor_failure_annunciations_;
    mutable std::mutex sensor_failure_mutex_;
    std::chrono::steady_clock::time_point sensor_failure_monitor_start_{};
    std::mutex sensor_fault_dispatch_mutex_;
    std::condition_variable sensor_fault_dispatch_cv_;
    std::size_t active_sensor_fault_dispatches_{0};
    bool sensor_fault_dispatch_active_{true};
    
    // Aural priority management
    struct AuralPriority {
        static constexpr float TCAS_RA = 1.0f;
        static constexpr float TERRAIN = 0.95f;
        static constexpr float WINDSHEAR = 0.9f;
        static constexpr float STALL = 0.85f;
        static constexpr float OVERSPEED = 0.8f;
        static constexpr float AUTOPILOT = 0.5f;
        static constexpr float ALTITUDE = 0.4f;
        static constexpr float MODE_CHANGE = 0.3f;
    };
    
    float getAuralPriority(const std::string& callout) const;
    bool shouldInterruptForPriority(float new_priority, float current_priority) const;
    
    // Display formatting
    void formatSpeedBug(const PFDData& pfd_data);
    void formatAltitudeBug(const PFDData& pfd_data);
    void formatModeLine(const PFDData& pfd_data);
    
    // Utility functions
    uint32_t getCurrentTimeMs() const;
    void updateComplianceMetrics();
    std::string getModeName(AutopilotMode mode) const;
    
    // Constants
    static constexpr uint32_t MAX_ALERTS = 10;
    static constexpr uint32_t DEFAULT_ALERT_DURATION_MS = 10000;
    static constexpr uint32_t AURAL_MIN_SPACING_MS = 500;
    static constexpr uint32_t MAX_COORDINATION_TIME_MS = 50; // DO-178C requirement
    static constexpr uint32_t SENSOR_STARTUP_GRACE_MS = 500;
    static constexpr uint32_t SENSOR_SOURCE_FRESHNESS_MS = 200;
    static constexpr uint8_t SENSOR_FAILURE_ALERT_TYPE = 4;
    static constexpr uint8_t WARNING_SYSTEM_ALERT_TYPE = 5;
};

} // namespace pilot_interfaces

#endif // COCKPIT_DISPLAY_COORDINATOR_H
