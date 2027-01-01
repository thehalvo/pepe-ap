#ifndef MODE_CONTROL_PANEL_H
#define MODE_CONTROL_PANEL_H

#include "autopilot_flight_director.h"
#include "mcp_fault_handler.h"
#include "mcp_lamp_driver.h"
#include <cstdint>
#include <functional>
#include <atomic>
#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {
    class ModeAnnunciationManager;
}

namespace pilot_interfaces {

using ap::AutopilotFlightDirector;
using ap::AutopilotMode;
using ap::ModeAnnunciationManager;
using ap::AnnunciationType;
using ap::AnnunciationPriority;

enum class MCPButton {
    // Autopilot engagement
    CMD_A,      // Command A (Captain)
    CMD_B,      // Command B (First Officer)
    AP_DISENGAGE, // Autopilot disconnect
    
    // Lateral modes
    HDG_SEL,    // Heading select
    HDG_HOLD,   // Heading hold
    NAV,        // Navigation mode
    LNAV,       // Lateral navigation
    LOC,        // Localizer mode
    APP,        // Approach mode
    
    // Vertical modes
    ALT_HOLD,   // Altitude hold
    ALT_SEL,    // Altitude select
    V_S,        // Vertical speed
    FLC,        // Flight level change
    VNAV,       // Vertical navigation
    GS,         // Glideslope
    
    // Speed modes
    IAS,        // Indicated airspeed
    MACH,       // Mach number
    SPD,        // Speed mode
    AT,         // Autothrottle
    
    // Special modes
    TO_GA,      // Takeoff/Go-around
    CWS,        // Control wheel steering
    
    // Flight director
    FD_A,       // Flight director A
    FD_B        // Flight director B
};

enum class MCPKnob {
    HDG,        // Heading selector
    ALT,        // Altitude selector
    V_S,        // Vertical speed selector
    SPD,        // Speed selector
    CRS_A,      // Course selector A
    CRS_B       // Course selector B
};

enum class MCPModeTargetType : uint8_t {
    LATERAL = 0,
    VERTICAL = 1,
    BOTH = 2
};

enum class MCPModeAction : uint8_t {
    ENGAGE = 0,
    DISENGAGE = 1,
    ARM = 2,
    DISARM = 3
};

struct MCPModeRequest {
    AutopilotMode requested_mode{AutopilotMode::NONE};
    MCPModeTargetType target_type{MCPModeTargetType::BOTH};
    MCPModeAction action{MCPModeAction::ENGAGE};
    std::optional<uint32_t> target_altitude_ft;
    std::optional<uint16_t> target_heading_deg;
    std::optional<int16_t> target_vertical_speed_fpm;
    std::optional<uint16_t> target_speed_kts;
    // Larger priorities win conflicts. Equal priorities prefer the newest selection.
    uint8_t priority{0};
    // Low 32 bits of steady clock milliseconds. Zero requests a local receipt time.
    uint32_t timestamp_ms{0};
};

struct MCPState {
    // Button states
    std::atomic<bool> cmd_a_engaged{false};
    std::atomic<bool> cmd_b_engaged{false};
    std::atomic<bool> fd_a_active{false};
    std::atomic<bool> fd_b_active{false};
    std::atomic<bool> at_active{false};
    
    // Selected values
    std::atomic<uint16_t> selected_heading{0};      // degrees
    std::atomic<uint32_t> selected_altitude{0};     // feet
    std::atomic<int16_t> selected_vertical_speed{0}; // feet/min
    std::atomic<uint16_t> selected_speed{0};        // knots or mach*1000
    std::atomic<uint16_t> selected_course_a{0};     // degrees
    std::atomic<uint16_t> selected_course_b{0};     // degrees
    std::atomic<bool> speed_is_mach{false};
    
    // Active modes
    std::atomic<AutopilotMode> lateral_mode{AutopilotMode::NONE};
    std::atomic<AutopilotMode> vertical_mode{AutopilotMode::NONE};
    std::atomic<bool> approach_armed{false};
    std::atomic<bool> mode_status_valid{true};
    std::atomic<bool> autopilot_engaged{false};
    std::atomic<bool> flight_director_active{false};
    
    // Mode request flags (cleared after processing)
    std::atomic<bool> mode_change_requested{false};
    std::atomic<AutopilotMode> requested_mode{AutopilotMode::NONE};
};

class ModeControlPanel {
public:
    ModeControlPanel();
    ~ModeControlPanel() = default;
    
    // Initialize with references to other systems
    void initialize(AutopilotFlightDirector* afd,
                   ModeAnnunciationManager* annunciator);
    
    // Button press handlers
    void onButtonPress(MCPButton button);
    void onButtonRelease(MCPButton button);
    
    // Knob handlers
    void onKnobTurn(MCPKnob knob, int16_t delta);
    void onKnobPush(MCPKnob knob);
    void onKnobPull(MCPKnob knob);
    
    // Direct value setters (for external interfaces)
    void setSelectedHeading(uint16_t heading);
    void setSelectedAltitude(uint32_t altitude);
    void setSelectedVerticalSpeed(int16_t vs);
    void setSelectedSpeed(uint16_t speed, bool is_mach);
    void setSelectedCourse(uint16_t course, bool is_captain);
    
    // Get current MCP state
    const MCPState& getState() const { return displayed_state_; }
    
    // Process MCP inputs and update autopilot
    void update(double dt);
    void update(double dt, const ap::AutopilotState& cockpit_state);
    void updateCockpitState(const ap::AutopilotState& cockpit_state);

    bool enqueueModeRequest(const MCPModeRequest& request);
    
    // Register callbacks for state changes
    using StateChangeCallback = std::function<void(const MCPState&)>;
    void registerStateChangeCallback(StateChangeCallback callback);
    
    // DO-178C timing compliance
    uint32_t getLastUpdateTime() const { return last_update_time_ms_; }
    bool isUpdateTimeCompliant() const;

    // =====================================================================
    // MCP Hardware Fault Handling (IR-AFDM-01, DR-FCC-06)
    // =====================================================================

    /**
     * @brief Initialize MCP hardware fault handler
     * @return Status code indicating success or failure
     *
     * @requirement IR-AFDM-01 Receive pilot mode selection inputs via MCP interface
     * @requirement DR-FCC-06 Implement BIT capabilities for power up and continuous monitoring
     */
    ap::StatusCode initializeFaultHandler();

    /**
     * @brief Initialize MCP hardware fault handler with custom configuration
     * @param config Fault handler configuration
     * @return Status code indicating success or failure
     */
    ap::StatusCode initializeFaultHandler(const MCPFaultHandlerConfig& config);

    /**
     * @brief Execute MCP power on self test
     * @return Status code indicating POST result
     *
     * @requirement DR-FCC-06 Implement BIT capabilities for power up
     */
    ap::StatusCode executePowerOnSelfTest();

    /**
     * @brief Start continuous built in testing
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-06 Implement BIT capabilities for continuous monitoring
     */
    ap::StatusCode startContinuousBIT();

    /**
     * @brief Stop continuous built in testing
     */
    void stopContinuousBIT();

    /**
     * @brief Check if MCP hardware is operational
     * @return True if MCP can accept inputs
     */
    bool isMCPOperational() const;

    /**
     * @brief Check if MCP is in degraded mode
     * @return True if MCP is operational but has faults
     */
    bool isMCPDegraded() const;

    /**
     * @brief Get MCP hardware fault status
     * @return Current fault status
     */
    MCPHardwareFaultStatus getMCPFaultStatus() const;

    /**
     * @brief Get MCP fault handler
     * @return Pointer to fault handler (nullptr if not initialized)
     */
    MCPFaultHandler* getFaultHandler() { return fault_handler_.get(); }

    /**
     * @brief Get MCP fault handler (const version)
     * @return Const pointer to fault handler (nullptr if not initialized)
     */
    const MCPFaultHandler* getFaultHandler() const { return fault_handler_.get(); }

    /**
     * @brief Register callback for MCP fault notifications
     * @param callback Callback function
     */
    void registerFaultCallback(MCPFaultHandler::FaultCallback callback);

    /**
     * @brief Check for stuck buttons and handle appropriately
     * @return Vector of stuck button IDs
     */
    std::vector<uint8_t> checkForStuckButtons();

    /**
     * @brief Update MCP power measurements
     * @param supply_voltage_v Supply voltage in volts
     * @param total_current_ma Total current in milliamps
     */
    void updatePowerMeasurements(double supply_voltage_v, double total_current_ma);

    /**
     * @brief Process received MCP hardware message
     * @param message_data Raw message data
     * @param length Message length
     * @param crc CRC value
     * @return True if message is valid
     */
    bool processMCPMessage(const uint8_t* message_data, size_t length, uint32_t crc);

    /**
     * @brief Generate MCP BIT report for certification
     * @return Formatted BIT report string
     *
     * @requirement DR-FCC-06 BIT certification evidence
     */
    std::string generateMCPBITReport() const;

    /**
     * @brief Generate MCP fault report for certification
     * @return Formatted fault report string
     */
    std::string generateMCPFaultReport() const;

    /**
     * @brief Get MCP health metrics for certification
     * @return Map of health metrics
     */
    std::map<std::string, double> getMCPHealthMetrics() const;

    // =====================================================================
    // MCP Button Lamp Illumination (IR-AFDM-01, SR-AFDM-05, PR-AFDM-03)
    // =====================================================================

    /**
     * @brief Initialize MCP lamp driver for button illumination
     * @return Status code indicating success or failure
     *
     * @requirement IR-AFDM-01 Receive pilot mode selection inputs via MCP interface
     * @requirement SR-AFDM-05 Mode status integrity (displayed mode matches active mode)
     */
    ap::StatusCode initializeLampDriver();

    /**
     * @brief Initialize lamp driver with custom configuration
     * @param config Lamp driver configuration
     * @return Status code indicating success or failure
     */
    ap::StatusCode initializeLampDriver(const MCPLampDriverConfig& config);

    /**
     * @brief Get lamp driver
     * @return Pointer to lamp driver (nullptr if not initialized)
     */
    MCPLampDriver* getLampDriver() { return lamp_driver_.get(); }

    /**
     * @brief Get lamp driver (const version)
     * @return Const pointer to lamp driver
     */
    const MCPLampDriver* getLampDriver() const { return lamp_driver_.get(); }

    /**
     * @brief Get lamp controller
     * @return Pointer to lamp controller (nullptr if not initialized)
     */
    MCPLampController* getLampController() { return lamp_controller_.get(); }

    /**
     * @brief Get lamp controller (const version)
     * @return Const pointer to lamp controller
     */
    const MCPLampController* getLampController() const { return lamp_controller_.get(); }

    /**
     * @brief Update button lamp illumination based on current mode state
     * @return Status code indicating success or failure
     *
     * @requirement SR-AFDM-05 Displayed mode matches active mode
     * @requirement PR-AFDM-03 Update within 0.5 seconds
     */
    ap::StatusCode updateButtonIllumination();
    ap::StatusCode updateButtonIllumination(const ap::AutopilotState& cockpit_state);

    /**
     * @brief Set specific button lamp state
     * @param button The MCP button
     * @param state The lamp state
     * @param color Optional lamp color
     * @return Status code indicating success or failure
     */
    ap::StatusCode setButtonLampState(MCPButton button, LampState state,
                                       LampColor color = LampColor::GREEN);

    /**
     * @brief Get current lamp state for a button
     * @param button The MCP button
     * @return Current lamp state
     */
    MCPButtonLampState getButtonLampState(MCPButton button) const;

    /**
     * @brief Start MCP lamp test
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-06 Implement BIT capabilities
     */
    ap::StatusCode startLampTest();

    /**
     * @brief Stop MCP lamp test
     * @return Status code indicating success or failure
     */
    ap::StatusCode stopLampTest();

    /**
     * @brief Check if lamp test is active
     * @return True if lamp test is running
     */
    bool isLampTestActive() const;

    /**
     * @brief Get lamp test results
     * @return Map of button to test result (true = passed)
     */
    std::map<MCPButton, bool> getLampTestResults() const;

    /**
     * @brief Synchronize lamp illumination with mode annunciations
     * @return Status code indicating success or failure
     *
     * This ensures MCP button illumination matches the current annunciated
     * mode states for compliance with SR-AFDM-05.
     */
    ap::StatusCode syncLampsWithAnnunciations();

    /**
     * @brief Generate lamp driver compliance report
     * @return Formatted compliance report string
     *
     * @requirement PR-AFDM-03 Mode annunciation update within 0.5s
     */
    std::string generateLampDriverReport() const;

    /**
     * @brief Get lamp driver timing statistics
     * @return Map of timing metrics
     */
    std::map<std::string, double> getLampTimingStatistics() const;

    /**
     * @brief Check if lamp updates are timing compliant
     * @return True if all updates meet PR-AFDM-03 requirements
     */
    bool isLampTimingCompliant() const;

private:
    // Input handling retains the requested state. Display consumers receive
    // the last valid state reported by the autopilot or FCC.
    MCPState state_;
    MCPState displayed_state_;
    AutopilotFlightDirector* afd_{nullptr};
    ModeAnnunciationManager* annunciator_{nullptr};
    bool fcc_confirmation_required_{false};

    // MCP hardware fault handler
    std::unique_ptr<MCPFaultHandler> fault_handler_;

    // MCP button lamp driver and controller
    std::unique_ptr<MCPLampDriver> lamp_driver_;
    std::unique_ptr<MCPLampController> lamp_controller_;
    
    // State change notification
    std::vector<StateChangeCallback> state_callbacks_;
    mutable std::mutex callback_mutex_;
    
    // Button debouncing
    struct ButtonState {
        bool pressed{false};
        uint32_t press_time_ms{0};
        uint32_t release_time_ms{0};
    };
    std::map<MCPButton, ButtonState> button_states_;
    static constexpr uint32_t DEBOUNCE_TIME_MS = 50;
    
    // Knob acceleration
    struct KnobState {
        int16_t accumulated_delta{0};
        uint32_t last_turn_time_ms{0};
        float acceleration_factor{1.0f};
    };
    std::map<MCPKnob, KnobState> knob_states_;

    mutable std::mutex mode_request_mutex_;
    static constexpr size_t MAX_PENDING_MODE_REQUESTS = 16;
    static constexpr uint32_t MAX_MODE_REQUEST_AGE_MS = static_cast<uint32_t>(
        ap::TimingConstraints::MODE_ENGAGEMENT_TIMEOUT.count());
    std::array<MCPModeRequest, MAX_PENDING_MODE_REQUESTS> pending_mode_requests_{};
    size_t pending_mode_request_count_{0};
    
    // Mode mapping
    AutopilotMode mapButtonToMode(MCPButton button) const;
    bool isLateralMode(MCPButton button) const;
    bool isVerticalMode(MCPButton button) const;
    
    // Internal handlers
    void handleAutopilotEngage(bool is_captain);
    void handleAutopilotDisengage();
    void handleFlightDirectorToggle(bool is_captain);
    void handleModeSelection(MCPButton button);
    void handleSpeedModeChange();
    void handleTOGA();
    bool validateModeRequest(const MCPModeRequest& request) const;
    bool isModeRequestFresh(const MCPModeRequest& request,
                            uint32_t current_time_ms,
                            uint32_t* age_ms = nullptr) const;
    bool modeRequestsConflict(const MCPModeRequest& first,
                              const MCPModeRequest& second) const;
    uint8_t modeRequestTargetMask(const MCPModeRequest& request) const;
    void processQueuedModeRequest(const MCPModeRequest& request);
    void applySelectedTarget(AutopilotMode mode);
    void applyRequestTargets(const MCPModeRequest& request);
    void processPendingButtonModeRequest();
    
    // Value change handlers
    void handleHeadingChange(int16_t delta);
    void handleAltitudeChange(int16_t delta);
    void handleVerticalSpeedChange(int16_t delta);
    void handleSpeedChange(int16_t delta);
    void handleCourseChange(int16_t delta, bool is_captain);
    
    // State synchronization
    void syncWithAutopilot();
    void updateWithCockpitState(double dt, const ap::AutopilotState* cockpit_state);
    void notifyStateChange();
    
    // Timing compliance
    uint32_t last_update_time_ms_{0};
    static constexpr uint32_t MAX_UPDATE_TIME_MS = 100; // DO-178C requirement
    
    // Value constraints
    static constexpr uint16_t MAX_HEADING = 360;
    static constexpr uint32_t MAX_ALTITUDE = 50000;
    static constexpr uint32_t MIN_ALTITUDE = 0;
    static constexpr int16_t MAX_VERTICAL_SPEED = 6000;
    static constexpr int16_t MIN_VERTICAL_SPEED = -6000;
    static constexpr uint16_t MAX_IAS = 450;
    static constexpr uint16_t MIN_IAS = 0;
    static constexpr uint16_t MAX_MACH = 990; // Mach 0.99
    static constexpr uint16_t MIN_MACH = 0;
    
    // Utility functions
    uint16_t constrainHeading(int32_t heading) const;
    uint32_t constrainAltitude(int32_t altitude) const;
    int16_t constrainVerticalSpeed(int32_t vs) const;
    uint16_t constrainSpeed(int32_t speed, bool is_mach) const;
    uint32_t getCurrentTimeMs() const;
};

} // namespace pilot_interfaces

#endif // MODE_CONTROL_PANEL_H
