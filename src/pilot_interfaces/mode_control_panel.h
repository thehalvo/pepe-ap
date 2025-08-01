#ifndef MODE_CONTROL_PANEL_H
#define MODE_CONTROL_PANEL_H

#include "../autopilot_flight_director_mode_manager/autopilot_flight_director.h"
#include "../autopilot_flight_director_mode_manager/mode_annunciation_manager.h"
#include <cstdint>
#include <functional>
#include <atomic>
#include <mutex>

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
    
private:
    MCPState state_;
    AutopilotFlightDirector* afd_{nullptr};
    ModeAnnunciationManager* annunciator_{nullptr};
    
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