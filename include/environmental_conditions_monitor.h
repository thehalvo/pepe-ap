#ifndef ENVIRONMENTAL_CONDITIONS_MONITOR_H
#define ENVIRONMENTAL_CONDITIONS_MONITOR_H

#include "ap_types.h"
#include "hal/hal_types.h"
#include <array>
#include <chrono>
#include <memory>
#include <optional>
#include <deque>
#include <unordered_map>

namespace ap {

/**
 * @brief Environmental monitoring zones
 */
enum class EnvironmentalZone {
    AVIONICS_BAY,
    FLIGHT_DECK,
    EQUIPMENT_BAY,
    ENGINE_COMPARTMENT,
    WING_ROOT_LEFT,
    WING_ROOT_RIGHT,
    TAIL_SECTION,
    CARGO_HOLD,
    EXTERNAL_AMBIENT,
    HYDRAULIC_BAY,
    ELECTRICAL_BAY,
    SENSOR_COMPARTMENT
};

/**
 * @brief Environmental sensor data
 */
struct EnvironmentalSensorData {
    EnvironmentalZone zone;
    
    // Temperature measurements
    double temperature_celsius;         // Current temperature (°C)
    double temperature_rate;            // Rate of change (°C/min)
    
    // Humidity measurements
    double relative_humidity;           // Relative humidity (%)
    double dew_point;                  // Dew point temperature (°C)
    
    // Pressure measurements
    double pressure_kpa;               // Atmospheric pressure (kPa)
    double pressure_altitude;          // Pressure altitude (ft)
    
    // Vibration measurements
    double vibration_x_g;              // X-axis vibration (g RMS)
    double vibration_y_g;              // Y-axis vibration (g RMS)
    double vibration_z_g;              // Z-axis vibration (g RMS)
    double vibration_total_g;          // Total vibration magnitude (g RMS)
    double dominant_frequency_hz;      // Dominant vibration frequency
    
    // Additional measurements
    double shock_peak_g;               // Peak shock detected (g)
    double acoustic_noise_db;          // Acoustic noise level (dB)
    bool smoke_detected;               // Smoke detector status
    bool water_ingress_detected;       // Water/moisture detector
    
    TimePoint timestamp;
    bool sensor_valid;
};

/**
 * @brief Environmental fault types
 */
enum class EnvironmentalFault {
    NONE,
    OVERTEMPERATURE,                   // Temperature exceeds limit
    UNDERTEMPERATURE,                  // Temperature below minimum
    RAPID_TEMPERATURE_CHANGE,          // Temperature changing too fast
    HIGH_HUMIDITY,                     // Humidity exceeds limit
    CONDENSATION_RISK,                 // Dew point approaching temperature
    LOW_PRESSURE,                      // Pressure below limit
    HIGH_PRESSURE,                     // Pressure above limit
    EXCESSIVE_VIBRATION,               // Vibration exceeds limit
    RESONANCE_DETECTED,                // Structural resonance detected
    SHOCK_EVENT,                       // Shock/impact detected
    HIGH_NOISE,                        // Acoustic noise excessive
    SMOKE_DETECTED,                    // Smoke in compartment
    WATER_INGRESS,                     // Water/moisture detected
    SENSOR_FAILURE,                    // Environmental sensor failed
    VENTILATION_FAILURE               // Cooling/ventilation issue
};

/**
 * @brief Environmental severity levels
 */
enum class EnvironmentalSeverity {
    NORMAL,         // Within normal operating range
    CAUTION,        // Approaching limits
    WARNING,        // At or slightly beyond limits
    CRITICAL,       // Well beyond limits, immediate action needed
    EMERGENCY       // Emergency condition
};

/**
 * @brief Environmental health status
 */
struct EnvironmentalHealth {
    EnvironmentalZone zone;
    EnvironmentalFault primary_fault;
    EnvironmentalSeverity severity;
    double health_score;               // 0.0 (critical) to 1.0 (healthy)
    
    // Specific conditions
    bool thermal_stress;               // Thermal cycling stress
    bool vibration_fatigue;            // Vibration-induced fatigue risk
    bool corrosion_risk;               // Corrosion conditions present
    bool icing_conditions;             // Icing risk detected
    
    // Trend indicators
    double temperature_trend;          // Temperature trend (°C/hour)
    double vibration_trend;            // Vibration trend (g/hour)
    uint32_t fault_count;             // Cumulative fault count
    
    TimePoint last_fault_time;
    std::string condition_description;
};

/**
 * @brief Vibration spectrum data
 */
struct VibrationSpectrum {
    std::array<double, 64> frequencies;     // Frequency bins (Hz)
    std::array<double, 64> magnitudes;      // Magnitude at each frequency (g)
    double total_energy;                    // Total vibration energy
    std::vector<double> harmonic_peaks;     // Detected harmonic frequencies
};

/**
 * @brief Environmental monitoring configuration
 * 
 * DAL: B (hazardous failure condition)
 */
struct EnvironmentalMonitorConfig {
    // Temperature limits by zone
    struct TemperatureLimits {
        double min_operating;          // Minimum temperature (°C)
        double max_operating;          // Maximum temperature (°C)
        double min_survival;           // Minimum survival temperature
        double max_survival;           // Maximum survival temperature
        double max_rate;               // Maximum rate of change (°C/min)
    };
    
    // Default temperature limits
    std::unordered_map<EnvironmentalZone, TemperatureLimits> temp_limits = {
        {EnvironmentalZone::AVIONICS_BAY, {-40.0, 70.0, -55.0, 85.0, 5.0}},
        {EnvironmentalZone::FLIGHT_DECK, {-20.0, 50.0, -40.0, 70.0, 3.0}},
        {EnvironmentalZone::EQUIPMENT_BAY, {-40.0, 85.0, -55.0, 100.0, 10.0}},
        {EnvironmentalZone::ENGINE_COMPARTMENT, {-55.0, 120.0, -65.0, 150.0, 20.0}}
    };
    
    // Humidity limits
    double max_humidity_percent = 95.0;        // Maximum relative humidity
    double condensation_margin_c = 5.0;        // Margin above dew point
    
    // Pressure limits
    double min_pressure_kpa = 20.0;            // Minimum pressure (kPa)
    double max_pressure_kpa = 110.0;           // Maximum pressure (kPa)
    
    // Vibration limits by zone
    std::unordered_map<EnvironmentalZone, double> vibration_limits = {
        {EnvironmentalZone::AVIONICS_BAY, 2.0},      // g RMS
        {EnvironmentalZone::FLIGHT_DECK, 1.0},
        {EnvironmentalZone::EQUIPMENT_BAY, 3.0},
        {EnvironmentalZone::ENGINE_COMPARTMENT, 5.0}
    };
    
    // Shock limits
    double shock_warning_g = 10.0;             // Warning shock level
    double shock_limit_g = 20.0;               // Maximum shock level
    
    // Acoustic limits
    double noise_warning_db = 85.0;            // Warning noise level
    double noise_limit_db = 95.0;              // Maximum noise level
    
    // Monitoring parameters
    Hertz monitor_frequency_hz = 10.0;         // Environmental monitoring rate
    Hertz vibration_analysis_hz = 100.0;       // Vibration analysis rate
    uint32_t spectrum_bins = 64;               // FFT bins for vibration
    uint32_t trend_window_minutes = 60;        // Trend analysis window
    
    // Fatigue parameters
    double vibration_fatigue_threshold = 0.5;   // g RMS for fatigue analysis
    uint32_t fatigue_cycle_threshold = 1000000; // Cycles to fatigue
};

/**
 * @brief Environmental conditions monitoring system
 * 
 * Monitors temperature, humidity, pressure, vibration, and other
 * environmental conditions affecting avionics and aircraft systems.
 * Provides early warning of adverse conditions and predictive
 * maintenance based on environmental stress.
 * 
 * @note Supports DO-160G environmental testing categories
 * @note Integrates with aircraft health monitoring systems
 * 
 * DAL: B (hazardous failure condition)
 */
class EnvironmentalConditionsMonitor {
public:
    /**
     * @brief Constructor
     * @param config Monitor configuration
     */
    explicit EnvironmentalConditionsMonitor(const EnvironmentalMonitorConfig& config);
    
    /**
     * @brief Destructor
     */
    ~EnvironmentalConditionsMonitor() = default;
    
    /**
     * @brief Update environmental sensor data
     * @param sensor_data Current sensor readings
     * @param dt Time since last update
     */
    void update(const std::vector<EnvironmentalSensorData>& sensor_data, double dt);
    
    /**
     * @brief Get health status for specific zone
     * @param zone Environmental zone
     * @return Health status
     */
    EnvironmentalHealth getZoneHealth(EnvironmentalZone zone) const;
    
    /**
     * @brief Get all zone health statuses
     * @return Vector of all zone health statuses
     */
    std::vector<EnvironmentalHealth> getAllZoneHealth() const;
    
    /**
     * @brief Check if any critical environmental condition exists
     * @return true if critical condition detected
     */
    bool hasCriticalCondition() const;
    
    /**
     * @brief Get vibration spectrum for zone
     * @param zone Environmental zone
     * @return Vibration spectrum data
     */
    VibrationSpectrum getVibrationSpectrum(EnvironmentalZone zone) const;
    
    /**
     * @brief Calculate thermal stress index
     * @param zone Environmental zone
     * @return Thermal stress index (0-1)
     */
    double getThermalStressIndex(EnvironmentalZone zone) const;
    
    /**
     * @brief Calculate vibration fatigue life
     * @param zone Environmental zone
     * @return Estimated remaining life (hours)
     */
    double getVibrationFatigueLife(EnvironmentalZone zone) const;
    
    /**
     * @brief Check DO-160G compliance
     * @param zone Environmental zone
     * @param category DO-160G test category
     * @return true if compliant
     */
    bool checkDO160Compliance(EnvironmentalZone zone, const std::string& category) const;
    
    /**
     * @brief Get environmental trends
     * @param zone Environmental zone
     * @return Trend data for temperature and vibration
     */
    std::pair<std::vector<std::pair<TimePoint, double>>,
              std::vector<std::pair<TimePoint, double>>> getEnvironmentalTrends(
                  EnvironmentalZone zone) const;
    
    /**
     * @brief Reset fault history for zone
     * @param zone Environmental zone
     */
    void resetFaultHistory(EnvironmentalZone zone);
    
    /**
     * @brief Set zone monitoring enabled
     * @param zone Environmental zone
     * @param enabled true to enable monitoring
     */
    void setZoneMonitoringEnabled(EnvironmentalZone zone, bool enabled);
    
    /**
     * @brief Perform environmental system BIT
     * @return true if BIT passed
     */
    bool performBuiltInTest();
    
    /**
     * @brief Get monitor configuration
     * @return Current configuration
     */
    const EnvironmentalMonitorConfig& getConfig() const { return config_; }

private:
    /**
     * @brief Zone monitoring state
     */
    struct ZoneMonitorState {
        EnvironmentalSensorData current_data;
        EnvironmentalHealth health;
        bool monitoring_enabled = true;
        
        // Trend tracking
        std::deque<EnvironmentalSensorData> data_history;
        std::deque<std::pair<TimePoint, double>> temperature_trend;
        std::deque<std::pair<TimePoint, double>> vibration_trend;
        
        // Vibration analysis
        VibrationSpectrum vibration_spectrum;
        std::array<double, 1024> vibration_buffer;
        size_t buffer_index = 0;
        
        // Thermal cycling
        uint32_t thermal_cycle_count = 0;
        double last_peak_temp = 0.0;
        bool in_heating_phase = true;
        
        // Vibration fatigue
        double accumulated_damage = 0.0;
        uint64_t vibration_cycles = 0;
        
        // Filtering
        double filtered_temperature = 0.0;
        double filtered_humidity = 0.0;
        double filtered_vibration_x = 0.0;
        double filtered_vibration_y = 0.0;
        double filtered_vibration_z = 0.0;
        
        // Fault detection
        TimePoint overtemp_start;
        TimePoint high_vibe_start;
        uint32_t condensation_warnings = 0;
    };
    
    /**
     * @brief Check temperature conditions
     * @param state Zone monitor state
     * @param data Current sensor data
     * @param limits Temperature limits
     * @return Detected fault type
     */
    EnvironmentalFault checkTemperatureConditions(ZoneMonitorState& state,
                                                  const EnvironmentalSensorData& data,
                                                  const EnvironmentalMonitorConfig::TemperatureLimits& limits);
    
    /**
     * @brief Check humidity conditions
     * @param state Zone monitor state
     * @param data Current sensor data
     * @return Detected fault type
     */
    EnvironmentalFault checkHumidityConditions(ZoneMonitorState& state,
                                               const EnvironmentalSensorData& data);
    
    /**
     * @brief Check vibration conditions
     * @param state Zone monitor state
     * @param data Current sensor data
     * @param zone Environmental zone
     * @return Detected fault type
     */
    EnvironmentalFault checkVibrationConditions(ZoneMonitorState& state,
                                                const EnvironmentalSensorData& data,
                                                EnvironmentalZone zone);
    
    /**
     * @brief Analyze vibration spectrum
     * @param state Zone monitor state
     */
    void analyzeVibrationSpectrum(ZoneMonitorState& state);
    
    /**
     * @brief Update thermal cycling analysis
     * @param state Zone monitor state
     * @param temperature Current temperature
     */
    void updateThermalCycling(ZoneMonitorState& state, double temperature);
    
    /**
     * @brief Update vibration fatigue analysis
     * @param state Zone monitor state
     * @param vibration_g Current vibration level
     * @param dt Time delta
     */
    void updateVibrationFatigue(ZoneMonitorState& state, double vibration_g, double dt);
    
    /**
     * @brief Calculate zone health score
     * @param state Zone monitor state
     * @return Health score (0.0 to 1.0)
     */
    double calculateHealthScore(const ZoneMonitorState& state) const;
    
    /**
     * @brief Determine environmental severity
     * @param state Zone monitor state
     * @return Severity level
     */
    EnvironmentalSeverity determineSeverity(const ZoneMonitorState& state) const;
    
    /**
     * @brief Apply environmental filtering
     * @param state Zone monitor state
     * @param data Raw sensor data
     */
    void applyFiltering(ZoneMonitorState& state, const EnvironmentalSensorData& data);
    
    /**
     * @brief Log environmental event
     * @param zone Environmental zone
     * @param event Event description
     * @param severity Event severity
     */
    void logEnvironmentalEvent(EnvironmentalZone zone, const std::string& event,
                               const std::string& severity);
    
    /**
     * @brief Perform FFT for vibration analysis
     * @param data Time domain vibration data
     * @param spectrum Output frequency spectrum
     */
    void performFFT(const std::array<double, 1024>& data, VibrationSpectrum& spectrum);

    // Configuration
    EnvironmentalMonitorConfig config_;
    
    // Monitor states for each zone
    std::array<ZoneMonitorState, 12> zone_states_;
    
    // Timing
    TimePoint last_update_time_;
    TimePoint last_spectrum_analysis_time_;
    TimePoint system_start_time_;
    
    // Statistics
    uint32_t total_fault_count_ = 0;
    uint32_t thermal_stress_events_ = 0;
    uint32_t vibration_events_ = 0;
    uint32_t bit_pass_count_ = 0;
    uint32_t bit_fail_count_ = 0;
    
    // Filter coefficients
    static constexpr double TEMP_FILTER_ALPHA = 0.1;
    static constexpr double HUMIDITY_FILTER_ALPHA = 0.2;
    static constexpr double VIBRATION_FILTER_ALPHA = 0.3;
    
    // Fatigue parameters (Miner's rule)
    static constexpr double FATIGUE_EXPONENT = 4.0;
    static constexpr double ENDURANCE_LIMIT_G = 0.3;
};

} // namespace ap

#endif // ENVIRONMENTAL_CONDITIONS_MONITOR_H