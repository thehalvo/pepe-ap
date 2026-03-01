#ifndef MODE_CONTROL_PANEL_H
#define MODE_CONTROL_PANEL_H

#include "../autopilot_flight_director_mode_manager/autopilot_flight_director.h"
#include "../autopilot_flight_director_mode_manager/mode_annunciation_manager.h"
#include "mcp_fault_handler.h"
#include <cstdint>
#include <functional>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace pilot_interfaces {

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
    const MCPState& getState() const { return state_; }
    
    // Process MCP inputs and update autopilot
    void update(double dt);
    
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

private:
    MCPState state_;
    AutopilotFlightDirector* afd_{nullptr};
    ModeAnnunciationManager* annunciator_{nullptr};

    // MCP hardware fault handler
    std::unique_ptr<MCPFaultHandler> fault_handler_;
    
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
    
    // Value change handlers
    void handleHeadingChange(int16_t delta);
    void handleAltitudeChange(int16_t delta);
    void handleVerticalSpeedChange(int16_t delta);
    void handleSpeedChange(int16_t delta);
    void handleCourseChange(int16_t delta, bool is_captain);
    
    // State synchronization
    void syncWithAutopilot();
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