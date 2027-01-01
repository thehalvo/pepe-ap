#ifndef MCP_LAMP_DRIVER_H
#define MCP_LAMP_DRIVER_H

#include "autopilot_flight_director.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace pilot_interfaces {

using ap::AutopilotMode;
using ap::AutopilotFlightDirector;
using ap::AutopilotState;
using ap::ModeAnnunciation;

// Forward declaration
enum class MCPButton;

/**
 * @brief Lamp illumination state for MCP buttons
 *
 * Defines the visual state of MCP button lamps to indicate mode status
 * per IR-AFDM-01 and SR-AFDM-05 requirements.
 */
enum class LampState : uint8_t {
    OFF = 0,            // Lamp off (mode not active, not armed)
    ON_STEADY = 1,      // Steady on (mode active)
    ON_ARMED = 2,       // Flashing/dim (mode armed but not active)
    FAULT = 3,          // Rapid flash (lamp or button fault)
    TEST = 4            // All lamps on for lamp test
};

/**
 * @brief Lamp color capability for multi color MCP implementations
 */
enum class LampColor : uint8_t {
    GREEN = 0,          // Standard active indication
    AMBER = 1,          // Armed or caution indication
    WHITE = 2,          // Selected value indicator
    RED = 3             // Fault or warning indication
};

/**
 * @brief Discrete output channel for lamp driver
 *
 * Maps each MCP button to its hardware discrete output channel
 * for lamp control per DO-254 hardware interface requirements.
 */
struct LampDiscreteOutput {
    uint8_t channel_id;             // Hardware discrete output channel (0-31)
    uint8_t port_address;           // Hardware port address for I/O
    bool active_high;               // True if lamp is on when output is high
    bool dual_intensity;            // True if lamp supports dim/bright
    bool multi_color;               // True if lamp supports multiple colors
    uint8_t brightness_bits;        // Number of bits for brightness control (0-8)
};

/**
 * @brief MCP button lamp state including brightness and color
 */
struct MCPButtonLampState {
    LampState state = LampState::OFF;
    LampColor color = LampColor::GREEN;
    uint8_t brightness = 100;           // 0-100 percent brightness
    bool flash_on = true;               // Current flash state for flashing modes
    uint32_t flash_count = 0;           // Number of flash cycles completed
    std::chrono::steady_clock::time_point last_state_change;
    std::chrono::steady_clock::time_point last_flash_toggle;
};

/**
 * @brief Configuration for MCP lamp driver
 */
struct MCPLampDriverConfig {
    // Flash timing configuration per DO-178C timing requirements
    std::chrono::milliseconds armed_flash_period{500};      // 500ms period for armed mode
    std::chrono::milliseconds fault_flash_period{200};      // 200ms period for fault indication
    std::chrono::milliseconds test_duration{5000};          // 5 second lamp test duration

    // Brightness configuration
    uint8_t armed_brightness = 50;          // 50% brightness for armed state
    uint8_t active_brightness = 100;        // 100% brightness for active state
    uint8_t test_brightness = 100;          // 100% brightness for lamp test

    // Hardware configuration
    uint8_t base_port_address = 0x40;       // Base I/O port address for lamp outputs
    bool active_high_outputs = true;        // True if lamps on when output high

    // DO-178C compliance
    bool enable_bit_monitoring = true;      // Enable built in test monitoring
    bool enable_timing_verification = true; // Enable lamp update timing verification
    std::chrono::milliseconds max_update_latency{50}; // Maximum lamp update latency

    // Safety configuration
    bool enable_fault_indication = true;    // Show faults on MCP lamps
    uint8_t max_concurrent_active = 6;      // Maximum concurrent active mode lamps
};

/**
 * @brief Performance metrics for lamp driver
 */
struct MCPLampDriverMetrics {
    std::atomic<uint64_t> total_updates{0};
    std::atomic<uint64_t> successful_updates{0};
    std::atomic<uint64_t> failed_updates{0};
    std::atomic<uint64_t> flash_cycles{0};
    std::atomic<uint64_t> lamp_test_count{0};

    std::atomic<double> avg_update_time_us{0.0};
    std::atomic<double> max_update_time_us{0.0};
    std::atomic<double> timing_compliance_rate{100.0};

    void reset();
};

/**
 * @brief MCP Lamp Driver Interface
 *
 * Provides abstraction for controlling MCP button lamp illumination.
 * This class interfaces with the hardware discrete outputs to control
 * the physical lamp states on the Mode Control Panel.
 *
 * Requirements traced:
 * - IR-AFDM-01: Receive pilot mode selection inputs via MCP interface
 * - SR-AFDM-05: Mode status integrity (displayed mode matches active mode)
 * - PR-AFDM-03: Mode annunciation update within 0.5 seconds
 * - DR-FCC-06: Implement BIT capabilities for continuous monitoring
 *
 * DAL: B (mode status integrity is safety critical)
 */
class MCPLampDriver {
public:
    MCPLampDriver();
    explicit MCPLampDriver(const MCPLampDriverConfig& config);
    virtual ~MCPLampDriver();

    // Disable copy
    MCPLampDriver(const MCPLampDriver&) = delete;
    MCPLampDriver& operator=(const MCPLampDriver&) = delete;

    /**
     * @brief Initialize the lamp driver
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-06 Power on self test for lamp driver
     */
    ap::StatusCode initialize();

    /**
     * @brief Shutdown the lamp driver
     * @return Status code indicating success or failure
     */
    ap::StatusCode shutdown();

    /**
     * @brief Check if lamp driver is initialized
     * @return True if initialized
     */
    bool isInitialized() const { return initialized_.load(); }

    // =========================================================================
    // Lamp State Control
    // =========================================================================

    /**
     * @brief Set lamp state for a specific button
     * @param button The MCP button
     * @param state The lamp state
     * @param color Optional lamp color
     * @return Status code indicating success or failure
     *
     * @requirement SR-AFDM-05 Mode status integrity
     * @requirement PR-AFDM-03 Update within 0.5 seconds
     */
    ap::StatusCode setLampState(MCPButton button, LampState state,
                                 LampColor color = LampColor::GREEN);

    /**
     * @brief Set lamp brightness for a specific button
     * @param button The MCP button
     * @param brightness Brightness level (0-100)
     * @return Status code indicating success or failure
     */
    ap::StatusCode setLampBrightness(MCPButton button, uint8_t brightness);

    /**
     * @brief Get current lamp state for a button
     * @param button The MCP button
     * @return Current lamp state
     */
    MCPButtonLampState getLampState(MCPButton button) const;

    /**
     * @brief Get all lamp states
     * @return Map of button to lamp state
     */
    std::map<MCPButton, MCPButtonLampState> getAllLampStates() const;

    // =========================================================================
    // Mode Based Illumination Control
    // =========================================================================

    /**
     * @brief Update lamp states based on autopilot mode status
     * @param active_lateral_mode Active lateral mode
     * @param active_vertical_mode Active vertical mode
     * @param armed_lateral_mode Armed lateral mode
     * @param armed_vertical_mode Armed vertical mode
     * @param ap_engaged True if autopilot is engaged
     * @param fd_active True if flight director is active
     * @return Status code indicating success or failure
     *
     * @requirement IR-AFDM-01 Receive mode selection inputs
     * @requirement SR-AFDM-05 Displayed mode matches active mode
     */
    ap::StatusCode updateModeIllumination(AutopilotMode active_lateral_mode,
                                           AutopilotMode active_vertical_mode,
                                           AutopilotMode armed_lateral_mode,
                                           AutopilotMode armed_vertical_mode,
                                           bool ap_engaged,
                                           bool fd_active);

    /**
     * @brief Set button illumination for armed mode
     * @param button The MCP button
     * @param armed True if mode is armed
     * @return Status code indicating success or failure
     */
    ap::StatusCode setButtonArmed(MCPButton button, bool armed);

    /**
     * @brief Set button illumination for active mode
     * @param button The MCP button
     * @param active True if mode is active
     * @return Status code indicating success or failure
     */
    ap::StatusCode setButtonActive(MCPButton button, bool active);

    // =========================================================================
    // Lamp Test Functionality
    // =========================================================================

    /**
     * @brief Start lamp test sequence
     * @return Status code indicating success or failure
     *
     * @requirement DR-FCC-06 Implement BIT capabilities
     */
    ap::StatusCode startLampTest();

    /**
     * @brief Stop lamp test and restore normal operation
     * @return Status code indicating success or failure
     */
    ap::StatusCode stopLampTest();

    /**
     * @brief Check if lamp test is active
     * @return True if lamp test is running
     */
    bool isLampTestActive() const { return lamp_test_active_.load(); }

    /**
     * @brief Get lamp test results
     * @return Map of button to test result (true = passed)
     */
    std::map<MCPButton, bool> getLampTestResults() const;

    /**
     * @brief Run initiated built in test for lamps
     * @return Status code indicating test result
     *
     * @requirement DR-FCC-06 BIT capabilities
     */
    ap::StatusCode runInitiatedBIT();

    // =========================================================================
    // Continuous Update Processing
    // =========================================================================

    /**
     * @brief Process lamp updates (call periodically)
     * @param dt Delta time since last update in seconds
     * @return Status code indicating success or failure
     *
     * Handles flash timing for armed/fault states and verifies lamp states.
     */
    ap::StatusCode update(double dt);

    // =========================================================================
    // Discrete Output Interface
    // =========================================================================

    /**
     * @brief Configure discrete output channel for a button lamp
     * @param button The MCP button
     * @param output The discrete output configuration
     * @return Status code indicating success or failure
     */
    ap::StatusCode configureDiscreteOutput(MCPButton button,
                                            const LampDiscreteOutput& output);

    /**
     * @brief Get discrete output state for a button
     * @param button The MCP button
     * @return True if discrete output is high/on
     */
    bool getDiscreteOutputState(MCPButton button) const;

    /**
     * @brief Read back discrete output states for verification
     * @return Map of button to readback state
     */
    std::map<MCPButton, bool> readbackDiscreteOutputs() const;

    // =========================================================================
    // Fault Handling
    // =========================================================================

    /**
     * @brief Set fault indication on a button lamp
     * @param button The MCP button
     * @param fault True to show fault indication
     * @return Status code indicating success or failure
     */
    ap::StatusCode setFaultIndication(MCPButton button, bool fault);

    /**
     * @brief Clear all fault indications
     * @return Status code indicating success or failure
     */
    ap::StatusCode clearAllFaults();

    /**
     * @brief Get buttons with active fault indication
     * @return Vector of buttons showing fault
     */
    std::vector<MCPButton> getFaultedButtons() const;

    // =========================================================================
    // Performance and Compliance
    // =========================================================================

    /**
     * @brief Get lamp driver metrics
     * @return Performance metrics
     */
    const MCPLampDriverMetrics& getMetrics() const;

    /**
     * @brief Check if lamp updates are timing compliant
     * @return True if all updates within timing requirements
     */
    bool isTimingCompliant() const;

    /**
     * @brief Generate certification compliance report
     * @return Report string for DO-178C evidence
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Generate lamp state report for maintenance
     * @return Report string with all lamp states
     */
    std::string generateLampStateReport() const;

    /**
     * @brief Map an autopilot mode to the corresponding MCP buttons
     * @param mode The autopilot mode
     * @return Vector of MCP buttons associated with the mode
     */
    std::vector<MCPButton> mapModeToButtons(AutopilotMode mode) const;

    // =========================================================================
    // Callback Registration
    // =========================================================================

    using LampStateCallback = std::function<void(MCPButton, const MCPButtonLampState&)>;

    /**
     * @brief Register callback for lamp state changes
     * @param callback Function to call on state change
     * @return Callback ID for later removal
     */
    int registerLampStateCallback(LampStateCallback callback);

    /**
     * @brief Unregister lamp state callback
     * @param callback_id ID from registration
     * @return True if callback was removed
     */
    bool unregisterLampStateCallback(int callback_id);

private:
    // Configuration
    MCPLampDriverConfig config_;

    // State
    mutable std::mutex initialization_mutex_;
    std::atomic<bool> initialized_{false};
    std::atomic<bool> lamp_test_active_{false};

    // Lamp states
    mutable std::mutex lamp_mutex_;
    std::map<MCPButton, MCPButtonLampState> lamp_states_;
    std::map<MCPButton, MCPButtonLampState> saved_states_;  // Saved during lamp test

    // Discrete output configuration
    std::map<MCPButton, LampDiscreteOutput> discrete_outputs_;

    // Lamp test
    std::chrono::steady_clock::time_point lamp_test_start_time_;
    std::map<MCPButton, bool> lamp_test_results_;

    // Timing
    std::chrono::steady_clock::time_point last_update_time_;

    // Metrics
    mutable MCPLampDriverMetrics metrics_;

    // Callbacks
    mutable std::mutex callback_mutex_;
    std::map<int, LampStateCallback> callbacks_;
    int next_callback_id_ = 1;

    // Internal methods
    void initializeLampStates();
    void initializeDiscreteOutputs();
    MCPButton mapModeToButton(AutopilotMode mode) const;

    ap::StatusCode writeDiscreteOutput(MCPButton button, bool state);
    ap::StatusCode writeLampBrightness(MCPButton button, uint8_t brightness);
    bool readDiscreteInput(MCPButton button) const;

    void processFlashStates(double dt);
    void updateFlashState(MCPButton button, MCPButtonLampState& lamp_state,
                          std::chrono::milliseconds flash_period);

    void notifyCallbacks(MCPButton button, const MCPButtonLampState& state);

    uint32_t getCurrentTimeMs() const;

    // Constants
    static constexpr uint8_t MAX_BUTTONS = 24;
    static constexpr uint8_t MIN_BRIGHTNESS = 0;
    static constexpr uint8_t MAX_BRIGHTNESS = 100;
};

/**
 * @brief MCP Lamp Controller for mode based illumination
 *
 * Higher level controller that manages lamp illumination based on
 * autopilot mode states. Interfaces with the lamp driver and mode
 * annunciation system.
 *
 * @requirement SR-AFDM-05 Mode status integrity
 * @requirement PR-AFDM-03 Update within 0.5 seconds
 */
class MCPLampController {
public:
    MCPLampController();
    ~MCPLampController() = default;

    /**
     * @brief Initialize lamp controller with lamp driver
     * @param lamp_driver The lamp driver to use
     * @return Status code indicating success or failure
     */
    ap::StatusCode initialize(MCPLampDriver* lamp_driver);

    /**
     * @brief Update illumination from autopilot state
     * @param ap_state Current autopilot state
     * @return Status code indicating success or failure
     */
    ap::StatusCode updateFromAutopilotState(
        const AutopilotState& ap_state, bool engagement_channels_known = true);

    /**
     * @brief Set all lamps to specific state
     * @param state The lamp state
     * @return Status code indicating success or failure
     */
    ap::StatusCode setAllLamps(LampState state);

    /**
     * @brief Clear all mode illuminations (all lamps off)
     * @return Status code indicating success or failure
     */
    ap::StatusCode clearAllIlluminations();

    /**
     * @brief Synchronize lamp states with mode annunciation manager
     * @param active_annunciations Vector of active mode annunciations
     * @return Status code indicating success or failure
     */
    ap::StatusCode syncWithAnnunciations(const std::vector<ModeAnnunciation>& active_annunciations);

    /**
     * @brief Get update timing statistics
     * @return Map of timing metrics
     */
    std::map<std::string, double> getTimingStatistics() const;

private:
    MCPLampDriver* lamp_driver_{nullptr};

    // Track current illumination state
    AutopilotMode current_active_lateral_{AutopilotMode::NONE};
    AutopilotMode current_active_vertical_{AutopilotMode::NONE};
    AutopilotMode current_armed_lateral_{AutopilotMode::NONE};
    AutopilotMode current_armed_vertical_{AutopilotMode::NONE};
    bool current_ap_engaged_{false};
    bool current_fd_active_{false};

    // Timing
    std::chrono::steady_clock::time_point last_update_time_;
    std::atomic<double> avg_update_time_ms_{0.0};
    std::atomic<double> max_update_time_ms_{0.0};
    std::atomic<uint64_t> update_count_{0};

    // Internal methods
    void clearPreviousModeIllumination(AutopilotMode mode);
    void setNewModeIllumination(AutopilotMode mode, bool active, bool armed);
};

} // namespace pilot_interfaces

#endif // MCP_LAMP_DRIVER_H
