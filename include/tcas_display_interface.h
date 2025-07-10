/**
 * @file tcas_display_interface.h
 * @brief TCAS Display Interface and Pilot Annunciations
 * 
 * Provides display interface and pilot annunciations for TCAS traffic
 * collision avoidance systems, following DO-178C DAL B compliance.
 * 
 * This module handles visual and aural annunciations for traffic advisories,
 * resolution advisories, and system status indications.
 * 
 * @author Autopilot System
 * @version 1.0
 * @date 2024
 */

#pragma once

#include <memory>
#include <vector>
#include <chrono>
#include <string>
#include <map>
#include <functional>
#include <atomic>
#include <mutex>

#include "ap_types.h"
#include "tcas_interface.h"

namespace ap {

/**
 * @brief TCAS Display Symbol Types
 * 
 * Visual symbols used for traffic display
 */
enum class TCASDisplaySymbol : uint8_t {
    NO_SYMBOL = 0,          ///< No symbol displayed
    OTHER_TRAFFIC = 1,      ///< Other traffic symbol (hollow diamond)
    PROXIMATE_TRAFFIC = 2,  ///< Proximate traffic symbol (solid diamond)
    TRAFFIC_ADVISORY = 3,   ///< Traffic advisory symbol (amber circle)
    RESOLUTION_ADVISORY = 4, ///< Resolution advisory symbol (red square)
    OFF_SCALE = 5,          ///< Off-scale traffic indication
    FAILED_TRAFFIC = 6      ///< Failed traffic indication
};

/**
 * @brief TCAS Display Colors
 * 
 * Standard TCAS display colors
 */
enum class TCASDisplayColor : uint8_t {
    WHITE = 0,    ///< White (other traffic)
    CYAN = 1,     ///< Cyan (proximate traffic)
    AMBER = 2,    ///< Amber (traffic advisory)
    RED = 3,      ///< Red (resolution advisory)
    GREEN = 4,    ///< Green (normal status)
    MAGENTA = 5   ///< Magenta (test mode)
};

/**
 * @brief TCAS Aural Annunciation Types
 * 
 * Standard TCAS aural annunciations
 */
enum class TCASAuralType : uint8_t {
    NONE = 0,               ///< No aural annunciation
    TRAFFIC_TRAFFIC = 1,    ///< "Traffic, Traffic"
    CLIMB_CLIMB = 2,        ///< "Climb, Climb"
    DESCEND_DESCEND = 3,    ///< "Descend, Descend"
    INCREASE_CLIMB = 4,     ///< "Increase Climb"
    INCREASE_DESCENT = 5,   ///< "Increase Descent"
    MAINTAIN_VERTICAL_SPEED = 6, ///< "Maintain Vertical Speed"
    MONITOR_VERTICAL_SPEED = 7,  ///< "Monitor Vertical Speed"
    CLEAR_OF_CONFLICT = 8,  ///< "Clear of Conflict"
    TCAS_TEST = 9,          ///< "TCAS Test"
    TCAS_FAIL = 10          ///< "TCAS Fail"
};

/**
 * @brief TCAS Display Target Information
 * 
 * Display-specific information for traffic targets
 */
struct TCASDisplayTarget {
    uint32_t transponder_code;      ///< Transponder code
    double display_x;               ///< X coordinate on display
    double display_y;               ///< Y coordinate on display
    double altitude_ft;             ///< Altitude in feet
    double altitude_trend;          ///< Altitude trend indicator
    TCASDisplaySymbol symbol;       ///< Display symbol type
    TCASDisplayColor color;         ///< Display color
    bool off_scale;                 ///< Off-scale indicator
    bool selected;                  ///< Selected for detailed info
    std::string callsign;           ///< Aircraft callsign (if available)
    std::string altitude_text;      ///< Formatted altitude text
    std::chrono::steady_clock::time_point last_update; ///< Last update time
    
    TCASDisplayTarget() :
        transponder_code(0),
        display_x(0.0),
        display_y(0.0),
        altitude_ft(0.0),
        altitude_trend(0.0),
        symbol(TCASDisplaySymbol::NO_SYMBOL),
        color(TCASDisplayColor::WHITE),
        off_scale(false),
        selected(false),
        callsign(""),
        altitude_text(""),
        last_update(std::chrono::steady_clock::now()) {}
};

/**
 * @brief TCAS Display Configuration
 * 
 * Configuration parameters for TCAS display
 */
struct TCASDisplayConfig {
    double display_range_nm;        ///< Display range in nautical miles
    double altitude_range_ft;       ///< Altitude range in feet
    bool show_altitude_tags;        ///< Show altitude tags
    bool show_trend_vectors;        ///< Show trend vectors
    bool show_data_blocks;          ///< Show data blocks
    bool aural_enabled;             ///< Aural annunciations enabled
    double brightness_level;        ///< Display brightness (0.0-1.0)
    bool test_mode;                 ///< Test mode enabled
    
    TCASDisplayConfig() :
        display_range_nm(10.0),
        altitude_range_ft(2700.0),
        show_altitude_tags(true),
        show_trend_vectors(true),
        show_data_blocks(false),
        aural_enabled(true),
        brightness_level(0.8),
        test_mode(false) {}
};

/**
 * @brief TCAS Display Status
 * 
 * Current status of TCAS display system
 */
struct TCASDisplayStatus {
    bool display_active;            ///< Display system active
    bool aural_active;              ///< Aural system active
    uint8_t active_targets;         ///< Number of active targets
    uint8_t traffic_advisories;     ///< Number of traffic advisories
    uint8_t resolution_advisories;  ///< Number of resolution advisories
    TCASStatus system_status;       ///< Overall system status
    std::chrono::steady_clock::time_point last_update; ///< Last status update
    
    TCASDisplayStatus() :
        display_active(false),
        aural_active(false),
        active_targets(0),
        traffic_advisories(0),
        resolution_advisories(0),
        system_status(TCASStatus::STANDBY),
        last_update(std::chrono::steady_clock::now()) {}
};

/**
 * @brief TCAS Display Interface Class
 * 
 * Main interface for TCAS display and pilot annunciations.
 * Provides DO-178C DAL B compliant visual and aural interfaces
 * for traffic collision avoidance information.
 */
class TCASDisplayInterface {
public:
    /**
     * @brief Constructor
     * 
     * Initializes TCAS display interface
     * 
     * @param tcas_interface Shared pointer to TCAS interface
     */
    TCASDisplayInterface(std::shared_ptr<TCASInterface> tcas_interface);
    
    /**
     * @brief Destructor
     */
    virtual ~TCASDisplayInterface();
    
    /**
     * @brief Initialize display interface
     * 
     * Performs display system initialization
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode initialize();
    
    /**
     * @brief Start display updates
     * 
     * Begins display update processing
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode start();
    
    /**
     * @brief Stop display updates
     * 
     * Stops display update processing
     * 
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode stop();
    
    /**
     * @brief Update display
     * 
     * Updates display with current traffic and system information
     * 
     * @return StatusCode indicating update result
     */
    virtual StatusCode updateDisplay();
    
    /**
     * @brief Get display targets
     * 
     * Returns current display targets with visual information
     * 
     * @return Vector of display targets
     */
    virtual std::vector<TCASDisplayTarget> getDisplayTargets() const;
    
    /**
     * @brief Get display status
     * 
     * Returns current display system status
     * 
     * @return Display status structure
     */
    virtual TCASDisplayStatus getDisplayStatus() const;
    
    /**
     * @brief Set display configuration
     * 
     * Configures display parameters
     * 
     * @param config Display configuration
     * @return StatusCode indicating success or failure
     */
    virtual StatusCode setDisplayConfig(const TCASDisplayConfig& config);
    
    /**
     * @brief Get display configuration
     * 
     * @return Current display configuration
     */
    virtual TCASDisplayConfig getDisplayConfig() const;
    
    /**
     * @brief Process aural annunciation
     * 
     * Processes and outputs aural annunciation
     * 
     * @param aural_type Type of aural annunciation
     * @return StatusCode indicating processing result
     */
    virtual StatusCode processAuralAnnunciation(TCASAuralType aural_type);
    
    /**
     * @brief Set aural callback
     * 
     * Sets callback function for aural annunciations
     * 
     * @param callback Function to call for aural output
     */
    virtual void setAuralCallback(std::function<void(TCASAuralType, std::string)> callback);
    
    /**
     * @brief Set display callback
     * 
     * Sets callback function for display updates
     * 
     * @param callback Function to call for display updates
     */
    virtual void setDisplayCallback(
        std::function<void(const std::vector<TCASDisplayTarget>&)> callback);
    
    /**
     * @brief Perform display test
     * 
     * Executes display system test
     * 
     * @return StatusCode indicating test results
     */
    virtual StatusCode performDisplayTest();
    
    /**
     * @brief Get display health metrics
     * 
     * Returns display system health metrics
     * 
     * @return Map of health metrics
     */
    virtual std::map<std::string, double> getDisplayHealthMetrics() const;

protected:
    /**
     * @brief Convert traffic target to display target
     * 
     * Converts TCAS traffic target to display format
     * 
     * @param traffic_target TCAS traffic target
     * @return Display target
     */
    virtual TCASDisplayTarget convertToDisplayTarget(const TrafficTarget& traffic_target);
    
    /**
     * @brief Calculate display position
     * 
     * Calculates display coordinates for traffic target
     * 
     * @param target Traffic target
     * @return Pair of X,Y display coordinates
     */
    virtual std::pair<double, double> calculateDisplayPosition(const TrafficTarget& target);
    
    /**
     * @brief Determine display symbol
     * 
     * Determines appropriate display symbol for traffic target
     * 
     * @param target Traffic target
     * @return Display symbol type
     */
    virtual TCASDisplaySymbol determineDisplaySymbol(const TrafficTarget& target);
    
    /**
     * @brief Determine display color
     * 
     * Determines appropriate display color for traffic target
     * 
     * @param target Traffic target
     * @return Display color
     */
    virtual TCASDisplayColor determineDisplayColor(const TrafficTarget& target);
    
    /**
     * @brief Format altitude text
     * 
     * Formats altitude for display
     * 
     * @param altitude_ft Altitude in feet
     * @return Formatted altitude string
     */
    virtual std::string formatAltitudeText(double altitude_ft);
    
    /**
     * @brief Calculate altitude trend
     * 
     * Calculates altitude trend indicator
     * 
     * @param target Traffic target
     * @return Altitude trend value
     */
    virtual double calculateAltitudeTrend(const TrafficTarget& target);
    
    /**
     * @brief Generate resolution advisory aural
     * 
     * Generates aural annunciation for resolution advisory
     * 
     * @param ra Resolution advisory
     * @return Aural annunciation type
     */
    virtual TCASAuralType generateResolutionAdvisoryAural(const ResolutionAdvisory& ra);
    
    /**
     * @brief Update display metrics
     * 
     * Updates display health and performance metrics
     */
    virtual void updateDisplayMetrics();
    
    /**
     * @brief Check display constraints
     * 
     * Validates display update constraints
     * 
     * @return True if constraints are met, false otherwise
     */
    virtual bool checkDisplayConstraints();

private:
    // System components
    std::shared_ptr<TCASInterface> tcas_interface_;
    
    // Display state
    std::atomic<bool> display_active_;
    std::atomic<bool> aural_active_;
    mutable std::mutex display_mutex_;
    std::vector<TCASDisplayTarget> display_targets_;
    TCASDisplayStatus display_status_;
    
    // Configuration
    mutable std::mutex config_mutex_;
    TCASDisplayConfig display_config_;
    
    // Callbacks
    std::function<void(TCASAuralType, std::string)> aural_callback_;
    std::function<void(const std::vector<TCASDisplayTarget>&)> display_callback_;
    
    // Health metrics
    mutable std::mutex metrics_mutex_;
    std::map<std::string, double> display_metrics_;
    
    // Timing constraints
    static constexpr std::chrono::milliseconds DISPLAY_UPDATE_INTERVAL{100}; // 10Hz
    static constexpr std::chrono::milliseconds AURAL_REPEAT_INTERVAL{5000}; // 5 second repeat
    static constexpr std::chrono::milliseconds DISPLAY_TIMEOUT{1000}; // 1 second timeout
    
    // Display parameters
    static constexpr double MAX_DISPLAY_RANGE_NM = 40.0;    // Maximum display range
    static constexpr double MIN_DISPLAY_RANGE_NM = 2.0;     // Minimum display range
    static constexpr double MAX_ALTITUDE_RANGE_FT = 9900.0; // Maximum altitude range
    static constexpr double MIN_ALTITUDE_RANGE_FT = 600.0;  // Minimum altitude range
    static constexpr double DISPLAY_SCALE_FACTOR = 100.0;   // Display scaling factor
    
    // Performance tracking
    std::atomic<uint64_t> display_updates_count_;
    std::atomic<uint64_t> aural_announcements_count_;
    std::atomic<uint64_t> display_errors_count_;
    std::chrono::steady_clock::time_point last_display_update_;
    std::chrono::steady_clock::time_point last_aural_announcement_;
    
    /**
     * @brief Convert aural type to text
     * 
     * Converts aural annunciation type to text string
     * 
     * @param aural_type Aural annunciation type
     * @return Text representation
     */
    std::string auralTypeToText(TCASAuralType aural_type);
    
    /**
     * @brief Check if target is off-scale
     * 
     * Determines if target is outside display range
     * 
     * @param target Traffic target
     * @return True if off-scale, false otherwise
     */
    bool isTargetOffScale(const TrafficTarget& target);
    
    /**
     * @brief Validate display configuration
     * 
     * Validates display configuration parameters
     * 
     * @param config Configuration to validate
     * @return True if valid, false otherwise
     */
    bool validateDisplayConfig(const TCASDisplayConfig& config);
    
    /**
     * @brief Process traffic advisory callback
     * 
     * Callback function for traffic advisories
     * 
     * @param target Traffic target causing advisory
     */
    void processTrafficAdvisoryCallback(const TrafficTarget& target);
    
    /**
     * @brief Process resolution advisory callback
     * 
     * Callback function for resolution advisories
     * 
     * @param ra Resolution advisory
     */
    void processResolutionAdvisoryCallback(const ResolutionAdvisory& ra);
};

} // namespace ap