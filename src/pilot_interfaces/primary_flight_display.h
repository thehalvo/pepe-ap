#ifndef PRIMARY_FLIGHT_DISPLAY_H
#define PRIMARY_FLIGHT_DISPLAY_H

#include "autopilot_flight_director.h"
#include "flight_envelope_protection.h"
#include "sensor_interface.h"
#include "warning_system.h"
#include <cstdint>
#include <string>
#include <vector>
#include <mutex>
#include <atomic>

namespace ap {
class StallProtectionSystem;
}

namespace pilot_interfaces {

using ap::AutopilotMode;
using ap::AutopilotState;
using ap::AutopilotFlightDirector;
using ap::SensorInterface;
using ap::FlightEnvelopeProtection;
using ap::WarningSystem;
using ap::SensorData;

enum class PFDSymbology {
    // Basic flight instruments
    ATTITUDE_INDICATOR,
    AIRSPEED_TAPE,
    ALTITUDE_TAPE,
    VERTICAL_SPEED_INDICATOR,
    HEADING_INDICATOR,
    
    // Flight director
    FD_COMMAND_BARS,
    FD_FLIGHT_PATH_VECTOR,
    
    // Autopilot status
    AP_MODE_ANNUNCIATIONS,
    AP_ARMED_MODES,
    AP_ACTIVE_MODES,
    
    // Speed references
    V_SPEEDS,           // V1, VR, V2, Vref
    SPEED_BUGS,
    SPEED_TREND_VECTOR,
    MACH_NUMBER,
    
    // Altitude references
    ALTITUDE_BUGS,
    ALTITUDE_TREND_VECTOR,
    BARO_SETTING,
    RADIO_ALTITUDE,
    
    // Navigation
    ILS_LOCALIZER,
    ILS_GLIDESLOPE,
    FLIGHT_PATH_ANGLE,
    DRIFT_ANGLE,
    
    // Warnings and cautions
    STALL_WARNING,
    OVERSPEED_WARNING,
    BANK_ANGLE_WARNING,
    PITCH_LIMIT_INDICATOR,
    
    // System status
    AUTOPILOT_STATUS,
    FLIGHT_DIRECTOR_STATUS,
    AUTOTHROTTLE_STATUS
};

struct PFDConfiguration {
    // Display units
    bool altitude_in_meters{false};
    bool speed_in_mach{false};
    bool baro_in_hpa{false};  // false = inHg
    
    // Display options
    bool show_flight_path_vector{true};
    bool show_speed_trend{true};
    bool show_altitude_trend{true};
    bool show_radio_altitude{true};
    uint16_t radio_altitude_threshold{2500}; // feet
    
    // Speed tape configuration
    uint16_t speed_tape_range{60};  // knots above/below current
    
    // Altitude tape configuration
    uint16_t altitude_tape_range{1000};  // feet above/below current
    
    // Update rates (Hz)
    uint8_t primary_update_rate{30};    // Attitude, speed, altitude
    uint8_t secondary_update_rate{10};  // Trends, bugs
    uint8_t text_update_rate{4};        // Mode annunciations
};

struct PFDData {
    // Primary flight data
    struct {
        float pitch;              // degrees
        float roll;               // degrees
        float heading;            // degrees magnetic
        float track;              // degrees true
        float flight_path_angle;  // degrees
        float drift_angle;        // degrees
    } attitude;
    
    struct {
        float indicated_airspeed; // knots
        float true_airspeed;      // knots
        float mach_number;
        float speed_trend;        // knots/min
        float angle_of_attack;    // degrees
        bool angle_of_attack_valid{false};
    } airspeed;
    
    struct {
        float pressure_altitude;  // feet
        float altitude_trend;     // feet/min
        float vertical_speed;     // feet/min
        float radio_altitude;     // feet AGL
        float baro_setting;       // inHg or hPa
    } altitude;
    
    // Navigation data
    struct {
        bool ils_available;
        float localizer_deviation;  // dots (-2.5 to +2.5)
        float glideslope_deviation; // dots (-2.5 to +2.5)
        bool localizer_valid;
        bool glideslope_valid;
    } navigation;
    
    // Reference speeds
    struct {
        uint16_t v1;
        uint16_t vr;
        uint16_t v2;
        uint16_t vref;
        uint16_t vmo;
        uint16_t mmo;  // Mach * 1000
    } v_speeds;
    
    // Selected/bug values
    struct {
        uint16_t selected_speed;
        uint32_t selected_altitude;
        uint16_t selected_heading;
        int16_t selected_vertical_speed;
    } bugs;
    
    // Autopilot status
    struct {
        bool autopilot_engaged;
        bool flight_director_on;
        bool autothrottle_armed;
        AutopilotMode lateral_mode;
        AutopilotMode vertical_mode;
        AutopilotMode armed_lateral_mode;
        AutopilotMode armed_vertical_mode;
        bool mode_status_valid{true};
        ap::TimePoint mode_status_timestamp{};
    } autopilot;

    struct {
        float pitch_command_deg{0.0f};
        float roll_command_deg{0.0f};
        AutopilotMode active_mode{AutopilotMode::NONE};
        uint64_t mode_generation{0U};
        uint32_t guidance_timestamp_ms{0U};
        bool pitch_valid{false};
        bool roll_valid{false};
        bool valid{false};
    } flight_director;
    
    // Warnings and limits
    struct {
        bool stall_warning;
        bool overspeed_warning;
        bool bank_angle_warning;
        float max_bank_angle;
        float min_pitch;
        float max_pitch;
        bool envelope_protection_active;
    } warnings;
    
    // System status
    struct {
        bool data_valid;
        uint32_t timestamp_ms;
    } status;
};

class PrimaryFlightDisplay {
public:
    PrimaryFlightDisplay();
    ~PrimaryFlightDisplay() = default;
    
    // Initialize with system references
    void initialize(AutopilotFlightDirector* afd,
                   SensorInterface* sensors,
                   FlightEnvelopeProtection* fep,
                   WarningSystem* warnings);

    void setStallProtectionSystem(ap::StallProtectionSystem* stall_protection);
    
    // Configuration
    void setConfiguration(const PFDConfiguration& config);
    const PFDConfiguration& getConfiguration() const { return config_; }
    
    // Update display data from systems
    void update(double dt);
    void update(double dt, const AutopilotState& cockpit_state);
    
    // Get current display data
    const PFDData& getDisplayData() const { return display_data_; }
    
    // Symbol visibility control
    void setSymbolVisible(PFDSymbology symbol, bool visible);
    bool isSymbolVisible(PFDSymbology symbol) const;
    
    // Reference speed management
    void setVSpeed(const std::string& name, uint16_t speed);
    void clearVSpeed(const std::string& name);
    
    // Mode annunciation
    std::vector<std::string> getActiveModeAnnunciations() const;
    std::vector<std::string> getArmedModeAnnunciations() const;
    
    // Display brightness (0-100)
    void setBrightness(uint8_t brightness);
    uint8_t getBrightness() const { return brightness_; }
    
    // Test patterns
    void activateTestPattern(bool active);
    bool isTestPatternActive() const { return test_pattern_active_; }
    
    // DO-178C compliance
    bool isDataValid() const;
    uint32_t getDataAge() const;  // milliseconds since last update
    bool isUpdateRateCompliant() const;
    
    // Display formatting helpers
    std::string formatAltitude(float altitude) const;
    std::string formatSpeed(float speed) const;
    std::string formatHeading(float heading) const;
    std::string formatVerticalSpeed(float vs) const;
    
private:
    // System references
    AutopilotFlightDirector* afd_{nullptr};
    SensorInterface* sensors_{nullptr};
    FlightEnvelopeProtection* fep_{nullptr};
    WarningSystem* warnings_{nullptr};
    ap::StallProtectionSystem* stall_protection_{nullptr};
    
    // Display configuration
    PFDConfiguration config_;
    
    // Display data
    PFDData display_data_;
    mutable std::mutex data_mutex_;
    
    // Symbol visibility
    std::map<PFDSymbology, bool> symbol_visibility_;
    
    // Display settings
    std::atomic<uint8_t> brightness_{100};
    std::atomic<bool> test_pattern_active_{false};
    
    // Update timing
    uint32_t last_primary_update_ms_{0};
    uint32_t last_secondary_update_ms_{0};
    uint32_t last_text_update_ms_{0};
    
    // Update rate monitoring
    struct UpdateRateMonitor {
        uint32_t update_count{0};
        uint32_t window_start_ms{0};
        float current_rate_hz{0.0f};
        static constexpr uint32_t WINDOW_SIZE_MS = 1000;
    };
    UpdateRateMonitor primary_rate_monitor_;
    UpdateRateMonitor secondary_rate_monitor_;
    UpdateRateMonitor text_rate_monitor_;
    
    // Internal update methods
    void updateWithCockpitState(double dt, const AutopilotState* cockpit_state);
    void updatePrimaryData();
    void updateSecondaryData();
    void updateModeData(const AutopilotState* cockpit_state);
    void updateTextAnnunciations();
    void updateWarningsAndLimits();
    
    // Data processing
    float calculateSpeedTrend() const;
    float calculateAltitudeTrend() const;
    void processNavigationData();
    
    // Mode annunciation formatting
    std::string formatMode(AutopilotMode mode) const;
    std::vector<std::string> getWarningAnnunciations() const;
    
    // Utility functions
    uint32_t getCurrentTimeMs() const;
    void updateRateMonitor(UpdateRateMonitor& monitor);
    bool shouldUpdate(uint32_t& last_update_ms, uint8_t target_rate_hz);
    
    // Data validation
    bool validateAttitude() const;
    bool validateAirspeedData() const;
    bool validateAltitudeData() const;
    
    // Constants
    static constexpr float LOCALIZER_FULL_SCALE_DOTS = 2.5f;
    static constexpr float GLIDESLOPE_FULL_SCALE_DOTS = 2.5f;
    static constexpr uint32_t MAX_DATA_AGE_MS = 500;
    static constexpr float SPEED_TREND_SMOOTHING_FACTOR = 0.3f;
    static constexpr float ALTITUDE_TREND_SMOOTHING_FACTOR = 0.3f;
};

} // namespace pilot_interfaces

#endif // PRIMARY_FLIGHT_DISPLAY_H
