#ifndef COCKPIT_DISPLAY_RENDERER_H
#define COCKPIT_DISPLAY_RENDERER_H

#include "ap_types.h"
#include "arinc664_display_driver.h"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Forward declarations for pilot_interfaces types
namespace pilot_interfaces {
struct PFDData;
struct NDDisplayData;
} // namespace pilot_interfaces

namespace ap {

class AnnunciationDelivery;

/**
 * @brief Display types supported by the cockpit display renderer
 */
enum class DisplayType : uint8_t {
    PRIMARY_FLIGHT_DISPLAY = 0,    // PFD
    NAVIGATION_DISPLAY = 1,        // ND
    ENGINE_INDICATION = 2,         // EICAS/ECAM primary
    CREW_ALERTING = 3,             // EICAS/ECAM secondary
    MULTIFUNCTION_DISPLAY = 4      // MFD
};

/**
 * @brief Display hardware status
 */
enum class DisplayHardwareStatus : uint8_t {
    OPERATIONAL = 0,           // Display fully operational
    DEGRADED = 1,              // Display operating with reduced capability
    FAILED = 2,                // Display not operational
    INITIALIZING = 3,          // Display initializing
    SELF_TEST = 4,             // Display in self test mode
    STANDBY = 5                // Display in standby mode
};

/**
 * @brief Display rendering mode
 */
enum class RenderingMode : uint8_t {
    NORMAL = 0,                // Normal flight operations
    DECLUTTER_LEVEL_1 = 1,     // Moderate declutter
    DECLUTTER_LEVEL_2 = 2,     // Maximum declutter
    REVERSIONARY = 3,          // Reversionary mode (combined displays)
    MAINTENANCE = 4,           // Maintenance/test mode
    FAILURE_DISPLAY = 5        // Failure indication mode
};

/**
 * @brief Display screen region for annunciation positioning
 */
enum class AnnunciationRegion : uint8_t {
    TOP_CENTER = 0,            // Mode annunciations (primary)
    TOP_LEFT = 1,              // Armed modes / FMA left
    TOP_RIGHT = 2,             // FMA right
    BOTTOM_CENTER = 3,         // Approach information
    BOTTOM_LEFT = 4,           // Navigation source
    BOTTOM_RIGHT = 5,          // Autopilot status
    CENTER_LEFT = 6,           // Speed tape region
    CENTER_RIGHT = 7,          // Altitude tape region
    CENTER = 8                 // Attitude indicator region
};

/**
 * @brief Mode annunciation display parameters
 */
struct ModeAnnunciationDisplay {
    AutopilotMode mode;                    // Mode being annunciated
    AnnunciationRegion region;             // Display region
    std::string text;                      // Display text
    uint32_t color;                        // ARGB color (0xAARRGGBB)
    bool flashing;                         // Flashing indication
    bool boxed;                            // Boxed annunciation
    uint32_t flash_rate_ms;                // Flash rate in milliseconds
    uint32_t display_duration_ms;          // Display duration (0 = persistent)
    TimePoint display_start_time;          // When annunciation started displaying
    bool acknowledged;                     // Pilot has acknowledged
    bool active{true};
    std::shared_ptr<const AnnunciationDelivery> delivery;
};

/**
 * @brief Warning/caution display parameters
 */
struct WarningDisplay {
    std::string message;                   // Warning message text
    uint8_t severity;                      // 0=critical, 1=warning, 2=caution, 3=advisory
    uint32_t color;                        // ARGB color
    bool flashing;                         // Flashing indication
    bool aural_active;                     // Associated aural alert active
    TimePoint activation_time;             // When warning activated
    bool requires_acknowledgment;          // Requires pilot acknowledgment
    bool acknowledged;                     // Has been acknowledged
};

/**
 * @brief Display update statistics
 */
struct DisplayUpdateStats {
    uint64_t total_frames_rendered;        // Total frames rendered
    uint64_t frames_dropped;               // Frames dropped due to timing
    double average_frame_time_ms;          // Average frame render time
    double max_frame_time_ms;              // Maximum frame render time
    double current_frame_rate_hz;          // Current frame rate
    uint64_t buffer_overruns;              // DMA buffer overruns
    uint64_t sync_errors;                  // Display sync errors
    bool rate_compliant;                   // Meeting required update rate
};

/**
 * @brief Display hardware configuration
 */
struct DisplayHardwareConfig {
    DisplayType display_type;              // Type of display
    uint16_t width_pixels;                 // Display width in pixels
    uint16_t height_pixels;                // Display height in pixels
    uint8_t color_depth_bits;              // Color depth (24 or 32 bit)
    double refresh_rate_hz;                // Display refresh rate
    bool double_buffered;                  // Double buffered rendering
    std::string hardware_id;               // Hardware identifier
    uint8_t display_id;                    // Display ID for multi display systems
};

/**
 * @brief Interface for display rendering callbacks
 */
class DisplayRenderCallback {
public:
    virtual ~DisplayRenderCallback() = default;

    /**
     * @brief Called when a mode annunciation should be rendered
     * @param annunciation Annunciation to render
     */
    virtual void onModeAnnunciation(const ModeAnnunciationDisplay& annunciation) = 0;

    /**
     * @brief Called when a warning should be rendered
     * @param warning Warning to render
     */
    virtual void onWarningDisplay(const WarningDisplay& warning) = 0;

    /**
     * @brief Called when display data is updated
     * @param display_type Type of display updated
     * @param data_valid Whether data is valid
     */
    virtual void onDisplayUpdate(DisplayType display_type, bool data_valid) = 0;

    /**
     * @brief Called when display hardware status changes
     * @param display_type Type of display
     * @param status New hardware status
     */
    virtual void onHardwareStatusChange(DisplayType display_type,
                                        DisplayHardwareStatus status) = 0;
};

/**
 * @brief Cockpit display renderer for PFD/ND rendering
 *
 * This class provides the interface between the ARINC 664 display driver
 * and actual display hardware rendering. It receives display data via
 * ARINC 664 and converts it to rendering commands for the display hardware.
 *
 * Implements requirements:
 * - IR-AFDM-03: Mode status to PFD/ND
 * - PR-AFDM-03: Mode annunciation within 0.5s
 * - SR-AFDM-04: Mode changes annunciated within 0.5s
 * - SR-AFDM-05: Displayed mode matches active mode
 *
 * DAL: B (hazardous failure condition)
 */
class CockpitDisplayRenderer {
public:
    CockpitDisplayRenderer();
    virtual ~CockpitDisplayRenderer();

    // Prevent copy and assignment
    CockpitDisplayRenderer(const CockpitDisplayRenderer&) = delete;
    CockpitDisplayRenderer& operator=(const CockpitDisplayRenderer&) = delete;

    /**
     * @brief Initialize the display renderer
     * @param pfd_config PFD hardware configuration
     * @param nd_config ND hardware configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const DisplayHardwareConfig& pfd_config,
                          const DisplayHardwareConfig& nd_config);

    /**
     * @brief Shutdown the display renderer
     * @return Status code indicating success or failure
     */
    StatusCode shutdown();

    /**
     * @brief Check if renderer is initialized
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_.load(); }

    /**
     * @brief Start the rendering service
     * @return Status code indicating success or failure
     */
    StatusCode start();

    /**
     * @brief Stop the rendering service
     * @return Status code indicating success or failure
     */
    StatusCode stop();

    /**
     * @brief Check if renderer is running
     * @return true if running
     */
    bool isRunning() const { return running_.load(); }

    /**
     * @brief Set the ARINC 664 display driver as data source
     * @param driver Display driver to receive data from
     */
    void setDisplayDriver(std::shared_ptr<ARINC664DisplayDriver> driver);

    /**
     * @brief Render PFD frame with current data
     * @param pfd_data PFD display data
     * @return Status code indicating success or failure
     */
    StatusCode renderPFDFrame(const ::pilot_interfaces::PFDData& pfd_data);

    /**
     * @brief Render ND frame with current data
     * @param nd_data ND display data
     * @return Status code indicating success or failure
     */
    StatusCode renderNDFrame(const ::pilot_interfaces::NDDisplayData& nd_data);

    /**
     * @brief Display mode annunciation on PFD (PR-AFDM-03)
     * @param mode Autopilot mode
     * @param region Display region
     * @param text Annunciation text
     * @param flashing Whether to flash
     * @return Status code indicating success or failure
     */
    StatusCode displayModeAnnunciation(AutopilotMode mode,
                                       AnnunciationRegion region,
                                       const std::string& text,
                                       bool flashing,
                                       bool active = true,
                                       std::shared_ptr<AnnunciationDelivery> delivery = {});

    /**
     * @brief Remove mode annunciation from display
     * @param mode Mode to remove
     * @return Status code indicating success or failure
     */
    StatusCode removeModeAnnunciation(
        AutopilotMode mode,
        std::shared_ptr<AnnunciationDelivery> delivery = {},
        uint8_t transition_type = 0xFF);

    /**
     * @brief Display warning on appropriate display
     * @param warning Warning parameters
     * @return Status code indicating success or failure
     */
    StatusCode displayWarning(const WarningDisplay& warning);

    /**
     * @brief Clear warning from display
     * @param message Warning message to clear
     * @return Status code indicating success or failure
     */
    StatusCode clearWarning(const std::string& message);

    /**
     * @brief Acknowledge warning
     * @param message Warning message to acknowledge
     * @return Status code indicating success or failure
     */
    StatusCode acknowledgeWarning(const std::string& message);

    /**
     * @brief Set display brightness
     * @param display_type Display to adjust
     * @param brightness Brightness level (0 to 100)
     * @return Status code indicating success or failure
     */
    StatusCode setBrightness(DisplayType display_type, uint8_t brightness);

    /**
     * @brief Get current display brightness
     * @param display_type Display to query
     * @return Current brightness level
     */
    uint8_t getBrightness(DisplayType display_type) const;

    /**
     * @brief Set display rendering mode
     * @param display_type Display to configure
     * @param mode Rendering mode
     * @return Status code indicating success or failure
     */
    StatusCode setRenderingMode(DisplayType display_type, RenderingMode mode);

    /**
     * @brief Get current rendering mode
     * @param display_type Display to query
     * @return Current rendering mode
     */
    RenderingMode getRenderingMode(DisplayType display_type) const;

    /**
     * @brief Activate display test pattern
     * @param display_type Display to test
     * @param active Whether to activate test pattern
     * @return Status code indicating success or failure
     */
    StatusCode activateTestPattern(DisplayType display_type, bool active);

    /**
     * @brief Get display hardware status
     * @param display_type Display to query
     * @return Hardware status
     */
    DisplayHardwareStatus getHardwareStatus(DisplayType display_type) const;

    /**
     * @brief Get display update statistics
     * @param display_type Display to query
     * @return Update statistics
     */
    DisplayUpdateStats getUpdateStats(DisplayType display_type) const;

    /**
     * @brief Check if display update rate is compliant
     * @param display_type Display to check
     * @return true if compliant with required update rate
     */
    bool isUpdateRateCompliant(DisplayType display_type) const;

    /**
     * @brief Check if annunciation timing is compliant (PR-AFDM-03)
     * @return true if all annunciations within 0.5s
     */
    bool isAnnunciationTimingCompliant() const;

    /**
     * @brief Perform display built-in test
     * @param display_type Display to test
     * @return Status code indicating test result
     */
    StatusCode performBuiltInTest(DisplayType display_type);

    /**
     * @brief Register render callback for custom handling
     * @param callback Callback interface
     */
    void registerRenderCallback(std::shared_ptr<DisplayRenderCallback> callback);

    /**
     * @brief Unregister render callback
     */
    void unregisterRenderCallback();

    /**
     * @brief Generate compliance report
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

    /**
     * @brief Verify mode integrity between driver and display (SR-AFDM-05)
     * @param expected_mode Expected mode from FCC
     * @param displayed_mode Mode currently displayed
     * @return true if modes match
     */
    bool verifyModeIntegrity(AutopilotMode expected_mode,
                             AutopilotMode displayed_mode) const;

    /**
     * @brief Get current PFD displayed mode
     * @return Currently displayed lateral and vertical modes
     */
    std::pair<AutopilotMode, AutopilotMode> getCurrentDisplayedModes() const;

private:
    /**
     * @brief Initialize display hardware
     * @param config Hardware configuration
     * @param display_type Type of display
     * @return Status code
     */
    StatusCode initializeDisplayHardware(const DisplayHardwareConfig& config,
                                         DisplayType display_type);

    /**
     * @brief Render frame to display buffer
     * @param display_type Display to render
     * @return Status code
     */
    StatusCode renderFrame(DisplayType display_type);

    /**
     * @brief Swap display buffers (double buffering)
     * @param display_type Display to swap
     * @return Status code
     */
    StatusCode swapBuffers(DisplayType display_type);

    /**
     * @brief Update annunciation flash states
     */
    void updateFlashStates();

    /**
     * @brief Process expired annunciations
     */
    void processExpiredAnnunciations();

    /**
     * @brief Calculate annunciation color based on mode type
     * @param mode Autopilot mode
     * @param active Whether mode is active or armed
     * @return ARGB color value
     */
    uint32_t calculateAnnunciationColor(AutopilotMode mode, bool active) const;

    /**
     * @brief Get region coordinates for annunciation
     * @param region Annunciation region
     * @param x Output x coordinate
     * @param y Output y coordinate
     * @param width Output width
     * @param height Output height
     */
    void getRegionCoordinates(AnnunciationRegion region,
                              uint16_t& x, uint16_t& y,
                              uint16_t& width, uint16_t& height) const;

    /**
     * @brief Render mode annunciation text
     * @param annunciation Annunciation to render
     * @return Status code
     */
    StatusCode renderAnnunciationText(const ModeAnnunciationDisplay& annunciation);

    /**
     * @brief Update display statistics
     * @param display_type Display updated
     * @param frame_time_ms Frame render time
     */
    void updateStats(DisplayType display_type, double frame_time_ms);

    // Configuration
    DisplayHardwareConfig pfd_config_;
    DisplayHardwareConfig nd_config_;

    // State
    std::atomic<bool> initialized_{false};
    std::atomic<bool> running_{false};

    // Display driver
    mutable std::mutex display_driver_mutex_;
    std::shared_ptr<ARINC664DisplayDriver> display_driver_;

    // Render callback
    std::shared_ptr<DisplayRenderCallback> render_callback_;

    // Display hardware status
    mutable std::mutex status_mutex_;
    std::unordered_map<DisplayType, DisplayHardwareStatus> hardware_status_;
    std::unordered_map<DisplayType, uint8_t> brightness_;
    std::unordered_map<DisplayType, RenderingMode> rendering_mode_;
    std::unordered_map<DisplayType, bool> test_pattern_active_;

    // Active annunciations
    mutable std::mutex annunciation_mutex_;
    std::vector<ModeAnnunciationDisplay> active_annunciations_;
    AutopilotMode current_lateral_mode_ = AutopilotMode::NONE;
    AutopilotMode current_vertical_mode_ = AutopilotMode::NONE;
    AutopilotMode last_annunciated_mode_ = AutopilotMode::NONE;

    // Active warnings
    mutable std::mutex warning_mutex_;
    std::vector<WarningDisplay> active_warnings_;

    // Statistics
    mutable std::mutex stats_mutex_;
    std::unordered_map<DisplayType, DisplayUpdateStats> update_stats_;

    // Annunciation timing tracking (PR-AFDM-03)
    void trackAnnunciationLocked(std::shared_ptr<AnnunciationDelivery> delivery);
    std::deque<std::shared_ptr<const AnnunciationDelivery>> annunciation_timing_history_;

    // Flash state
    bool flash_state_ = true;
    TimePoint last_flash_toggle_;

    // Constants
    static constexpr uint32_t COLOR_GREEN = 0xFF00FF00;       // Active mode
    static constexpr uint32_t COLOR_WHITE = 0xFFFFFFFF;       // Armed mode
    static constexpr uint32_t COLOR_CYAN = 0xFF00FFFF;        // Navigation mode
    static constexpr uint32_t COLOR_MAGENTA = 0xFFFF00FF;     // Approach mode
    static constexpr uint32_t COLOR_AMBER = 0xFFFFBF00;       // Caution
    static constexpr uint32_t COLOR_RED = 0xFFFF0000;         // Warning
    static constexpr uint32_t FLASH_RATE_MS = 500;            // 500ms flash rate
    static constexpr double MIN_PFD_FRAME_RATE_HZ = 30.0;     // Minimum PFD rate
    static constexpr double MIN_ND_FRAME_RATE_HZ = 4.0;       // Minimum ND rate
};

/**
 * @brief Factory function to create cockpit display renderer
 * @return Unique pointer to renderer instance
 */
std::unique_ptr<CockpitDisplayRenderer> createCockpitDisplayRenderer();

} // namespace ap

#endif // COCKPIT_DISPLAY_RENDERER_H
