#ifndef WEATHER_RADAR_INTERFACE_H
#define WEATHER_RADAR_INTERFACE_H

#include "ap_types.h"
#include "sensor_interface.h"
#include "arinc_429_interface.h"
#include "arinc_629_interface.h"
#include "certification.h"
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace ap {

// Forward declarations
class FlightControlComputer;
class FlightEnvelopeProtection;

/**
 * @brief Weather radar operating modes
 */
enum class WeatherRadarMode {
    WEATHER,        // Standard weather detection mode
    TURBULENCE,     // Turbulence detection mode
    MAP,            // Ground mapping mode
    WINDSHEAR,      // Windshear detection mode
    STANDBY,        // Standby mode
    TEST            // Test mode
};

/**
 * @brief Weather hazard severity levels
 */
enum class WeatherHazardSeverity {
    CLEAR = 0,      // No weather hazard
    LIGHT = 1,      // Light weather intensity
    MODERATE = 2,   // Moderate weather intensity
    HEAVY = 3,      // Heavy weather intensity
    EXTREME = 4     // Extreme weather intensity - avoid
};

/**
 * @brief Weather radar scan configuration
 */
struct WeatherRadarScanConfig {
    double range_nm = 160.0;           // Radar range in nautical miles
    Degrees tilt_angle = 0.0;          // Radar tilt angle in degrees
    double azimuth_start = -90.0;      // Scan start azimuth in degrees
    double azimuth_end = 90.0;         // Scan end azimuth in degrees
    double beam_width = 3.0;           // Beam width in degrees
    double scan_rate = 1.0;            // Scan rate in Hz
    WeatherRadarMode mode = WeatherRadarMode::WEATHER;
};

/**
 * @brief Enhanced weather cell with threat assessment
 */
struct EnhancedWeatherCell {
    WeatherCell base_cell;                    // Base weather cell data
    WeatherHazardSeverity threat_level;       // Assessed threat level
    double threat_distance_nm;                // Distance to threat center
    double threat_bearing_deg;                // Bearing to threat center
    bool on_flight_path;                      // Threat is on current flight path
    bool requires_deviation;                  // Deviation required
    double recommended_deviation_heading;     // Recommended deviation heading
    double recommended_deviation_distance;    // Recommended deviation distance
    TimePoint detection_time;                 // When threat was first detected
    bool persistent_threat;                   // Threat has persisted across scans
};

/**
 * @brief Weather radar performance metrics for certification
 */
struct WeatherRadarPerformanceMetrics {
    double detection_range_nm;              // Maximum detection range
    double detection_accuracy_percent;      // Detection accuracy percentage
    double false_alarm_rate;                // False alarm rate
    double missed_detection_rate;           // Missed detection rate
    double scan_completion_time_ms;         // Time to complete full scan
    double threat_assessment_time_ms;       // Time for threat assessment
    double data_latency_ms;                 // Data processing latency
    int total_scans;                        // Total number of scans
    int threats_detected;                   // Total threats detected
    bool performance_compliant;             // Meets performance requirements
    TimePoint last_update;                  // Last metrics update
};

/**
 * @brief Weather Radar Interface for autopilot integration
 * 
 * Provides comprehensive weather radar functionality for flight path planning,
 * hazard avoidance, and autopilot integration per DO-178C DAL B requirements.
 * 
 * Key Features:
 * - Real-time weather detection and assessment
 * - Integration with Flight Control Computers
 * - Automatic threat assessment and deviation recommendations
 * - ARINC 429/629 bus communication
 * - Performance monitoring and fault detection
 * - DO-178C DAL B compliance with timing constraints
 * 
 * DAL: B (hazardous failure condition - weather avoidance is safety critical)
 */
class WeatherRadarInterface {
public:
    // Performance constants per DO-178C requirements
    static constexpr double MAX_SCAN_TIME_MS = 2000.0;          // Max 2 seconds per scan
    static constexpr double MAX_THREAT_ASSESSMENT_TIME_MS = 100.0; // Max 100ms threat assessment
    static constexpr double MAX_DATA_LATENCY_MS = 50.0;         // Max 50ms data latency
    static constexpr double MIN_DETECTION_RANGE_NM = 160.0;     // Min 160nm detection range
    static constexpr double MIN_DETECTION_ACCURACY = 0.85;      // Min 85% detection accuracy
    static constexpr double MAX_FALSE_ALARM_RATE = 0.05;        // Max 5% false alarm rate
    static constexpr double MAX_MISSED_DETECTION_RATE = 0.10;   // Max 10% missed detection rate
    static constexpr double MIN_UPDATE_RATE_HZ = 1.0;           // Min 1Hz update rate
    static constexpr double THREAT_PERSISTENCE_TIME_S = 5.0;    // Threat persistence time
    static constexpr double DEVIATION_THRESHOLD_NM = 20.0;      // Deviation recommendation threshold
    
    /**
     * @brief Constructor
     * @param name Weather radar interface name
     * @param update_rate Update rate in Hz (default 1Hz)
     */
    explicit WeatherRadarInterface(const std::string& name = "WeatherRadar-Interface", 
                                  Hertz update_rate = 1.0);
    
    /**
     * @brief Destructor
     */
    ~WeatherRadarInterface();
    
    /**
     * @brief Initialize the weather radar interface
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start the weather radar interface
     * @return Status code indicating success or failure
     */
    StatusCode start();
    
    /**
     * @brief Stop the weather radar interface
     * @return Status code indicating success or failure
     */
    StatusCode stop();
    
    /**
     * @brief Update weather radar data and perform threat assessment
     * @param aircraft_state Current aircraft state
     * @param flight_path Current flight path information
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& aircraft_state, const std::vector<GeoPosition>& flight_path);
    
    /**
     * @brief Get current weather radar scan configuration
     * @return Current scan configuration
     */
    WeatherRadarScanConfig getScanConfig() const;
    
    /**
     * @brief Set weather radar scan configuration
     * @param config New scan configuration
     * @return Status code indicating success or failure
     */
    StatusCode setScanConfig(const WeatherRadarScanConfig& config);
    
    /**
     * @brief Get current weather data with threat assessment
     * @return Vector of enhanced weather cells with threat information
     */
    std::vector<EnhancedWeatherCell> getWeatherThreats() const;
    
    /**
     * @brief Check if weather hazard is on current flight path
     * @param lookahead_distance Lookahead distance in nautical miles
     * @return true if weather hazard detected on flight path
     */
    bool isWeatherHazardOnFlightPath(double lookahead_distance = 50.0) const;
    
    /**
     * @brief Get recommended flight path deviation
     * @param current_heading Current aircraft heading
     * @param lookahead_distance Lookahead distance for assessment
     * @return Recommended deviation heading and distance
     */
    std::pair<Degrees, double> getRecommendedDeviation(Degrees current_heading, 
                                                      double lookahead_distance = 50.0) const;
    
    /**
     * @brief Get maximum weather intensity in specified sector
     * @param center_bearing Center bearing of sector
     * @param sector_width Width of sector in degrees
     * @param max_range Maximum range to check
     * @return Maximum weather intensity level
     */
    WeatherHazardSeverity getMaxIntensityInSector(Degrees center_bearing, 
                                                  Degrees sector_width, 
                                                  double max_range) const;
    
    /**
     * @brief Get weather radar performance metrics
     * @return Performance metrics for certification compliance
     */
    WeatherRadarPerformanceMetrics getPerformanceMetrics() const;
    
    /**
     * @brief Check if weather radar is healthy and operational
     * @return true if healthy, false otherwise
     */
    bool isHealthy() const;
    
    /**
     * @brief Get weather radar operational status
     * @return Status string describing current operational state
     */
    std::string getOperationalStatus() const;
    
    /**
     * @brief Add weather radar sensor to the interface
     * @param sensor Weather radar sensor to add
     * @return Status code indicating success or failure
     */
    StatusCode addWeatherRadarSensor(std::unique_ptr<WeatherRadarSensor> sensor);
    
    /**
     * @brief Set Flight Control Computer for integration
     * @param fcc Flight Control Computer instance
     */
    void setFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc);
    
    /**
     * @brief Set Flight Envelope Protection for integration
     * @param fep Flight Envelope Protection instance
     */
    void setFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep);
    
    /**
     * @brief Enable/disable ARINC 429 bus communication
     * @param bus_429 ARINC 429 bus interface
     * @param enabled Enable/disable flag
     * @return Status code indicating success or failure
     */
    StatusCode enableARINC429Communication(std::shared_ptr<avionics::ARINC429Interface> bus_429, bool enabled);
    
    /**
     * @brief Enable/disable ARINC 629 bus communication
     * @param bus_629 ARINC 629 bus interface
     * @param enabled Enable/disable flag
     * @return Status code indicating success or failure
     */
    StatusCode enableARINC629Communication(std::shared_ptr<avionics::ARINC629Interface> bus_629, bool enabled);
    
    /**
     * @brief Run built-in test (BIT) on weather radar system
     * @return true if all tests pass, false otherwise
     */
    bool runBuiltInTest();
    
    /**
     * @brief Get current weather radar mode
     * @return Current operating mode
     */
    WeatherRadarMode getCurrentMode() const;
    
    /**
     * @brief Set weather radar operating mode
     * @param mode Operating mode to set
     * @return Status code indicating success or failure
     */
    StatusCode setMode(WeatherRadarMode mode);
    
    /**
     * @brief Get weather data for external systems (FMS, display, etc.)
     * @return Weather radar data structure
     */
    WeatherRadarData getWeatherData() const;
    
    /**
     * @brief Check timing compliance per DO-178C requirements
     * @return true if timing requirements are met
     */
    bool checkTimingCompliance() const;
    
    /**
     * @brief Validate performance requirements per certification criteria
     * @return true if performance requirements are met
     */
    bool validatePerformanceRequirements() const;
    
    /**
     * @brief Get fault status bitmask
     * @return Fault status bitmask
     */
    uint32_t getFaultStatus() const;

private:
    /**
     * @brief Main processing loop for weather radar interface
     */
    void processingLoop();
    
    /**
     * @brief Perform weather threat assessment
     * @param weather_cells Raw weather cell data
     * @param aircraft_state Current aircraft state
     * @param flight_path Current flight path
     * @return Enhanced weather cells with threat assessment
     */
    std::vector<EnhancedWeatherCell> performThreatAssessment(
        const std::vector<WeatherCell>& weather_cells,
        const AircraftState& aircraft_state,
        const std::vector<GeoPosition>& flight_path);
    
    /**
     * @brief Assess individual weather cell threat level
     * @param cell Weather cell to assess
     * @param aircraft_state Current aircraft state
     * @param flight_path Current flight path
     * @return Enhanced weather cell with threat assessment
     */
    EnhancedWeatherCell assessCellThreat(const WeatherCell& cell,
                                       const AircraftState& aircraft_state,
                                       const std::vector<GeoPosition>& flight_path);
    
    /**
     * @brief Calculate recommended deviation for threat avoidance
     * @param threat Enhanced weather cell with threat information
     * @param current_heading Current aircraft heading
     * @return Recommended deviation heading and distance
     */
    std::pair<Degrees, double> calculateDeviation(const EnhancedWeatherCell& threat,
                                                 Degrees current_heading);
    
    /**
     * @brief Update performance metrics
     * @param scan_time_ms Time taken for last scan
     * @param threat_assessment_time_ms Time taken for threat assessment
     * @param data_latency_ms Data processing latency
     */
    void updatePerformanceMetrics(double scan_time_ms, 
                                 double threat_assessment_time_ms, 
                                 double data_latency_ms);
    
    /**
     * @brief Perform health monitoring and fault detection
     */
    void performHealthMonitoring();
    
    /**
     * @brief Send weather data via ARINC 429 bus
     * @param data Weather data to send
     * @return Status code indicating success or failure
     */
    StatusCode sendWeatherDataARINC429(const WeatherRadarData& data);
    
    /**
     * @brief Send weather data via ARINC 629 bus
     * @param data Weather data to send
     * @return Status code indicating success or failure
     */
    StatusCode sendWeatherDataARINC629(const WeatherRadarData& data);
    
    /**
     * @brief Validate sensor data integrity
     * @param sensor_data Sensor data to validate
     * @return true if data is valid
     */
    bool validateSensorData(const WeatherRadarData& sensor_data) const;
    
    /**
     * @brief Check if flight path intersects with weather cell
     * @param cell Weather cell to check
     * @param flight_path Flight path to check against
     * @return true if intersection exists
     */
    bool checkFlightPathIntersection(const WeatherCell& cell,
                                   const std::vector<GeoPosition>& flight_path) const;
    
    /**
     * @brief Filter persistent threats from transient detections
     * @param current_threats Current threat detections
     * @return Filtered persistent threats
     */
    std::vector<EnhancedWeatherCell> filterPersistentThreats(
        const std::vector<EnhancedWeatherCell>& current_threats);
    
    /**
     * @brief Convert weather radar mode to string
     * @param mode Weather radar mode
     * @return String representation of mode
     */
    std::string modeToString(WeatherRadarMode mode) const;
    
    /**
     * @brief Convert weather hazard severity to string
     * @param severity Weather hazard severity
     * @return String representation of severity
     */
    std::string severityToString(WeatherHazardSeverity severity) const;

    // Configuration and state
    std::string name_;
    Hertz update_rate_;
    WeatherRadarScanConfig scan_config_;
    WeatherRadarMode current_mode_;
    
    // Weather radar sensors
    std::vector<std::unique_ptr<WeatherRadarSensor>> weather_sensors_;
    
    // Current weather data and threats
    std::vector<EnhancedWeatherCell> current_threats_;
    std::vector<EnhancedWeatherCell> persistent_threats_;
    WeatherRadarData current_weather_data_;
    
    // Aircraft state and flight path
    AircraftState current_aircraft_state_;
    std::vector<GeoPosition> current_flight_path_;
    
    // Performance metrics and monitoring
    WeatherRadarPerformanceMetrics performance_metrics_;
    std::chrono::steady_clock::time_point last_scan_time_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // System integration
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<avionics::ARINC429Interface> arinc_429_;
    std::shared_ptr<avionics::ARINC629Interface> arinc_629_;
    
    // Status and health monitoring
    std::atomic<bool> healthy_;
    std::atomic<bool> running_;
    std::atomic<uint32_t> fault_status_;
    std::string operational_status_;
    
    // Thread management
    std::unique_ptr<std::thread> processing_thread_;
    mutable std::mutex data_mutex_;
    
    // Communication flags
    bool arinc_429_enabled_;
    bool arinc_629_enabled_;
    
    // Fault flags
    enum WeatherRadarFaultFlags {
        FAULT_SENSOR_FAILURE = 0x01,
        FAULT_DATA_INVALID = 0x02,
        FAULT_TIMING_VIOLATION = 0x04,
        FAULT_PERFORMANCE_DEGRADED = 0x08,
        FAULT_COMMUNICATION_FAILURE = 0x10,
        FAULT_BUILT_IN_TEST_FAILURE = 0x20,
        FAULT_THREAT_ASSESSMENT_FAILURE = 0x40,
        FAULT_INTEGRATION_FAILURE = 0x80
    };
    
    // Certification compliance tracking
    CertificationManager cert_tracker_;
};

} // namespace ap

#endif // WEATHER_RADAR_INTERFACE_H