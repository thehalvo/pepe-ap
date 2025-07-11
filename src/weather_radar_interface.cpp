#include "weather_radar_interface.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

WeatherRadarInterface::WeatherRadarInterface(const std::string& name, Hertz update_rate)
    : name_(name)
    , update_rate_(update_rate)
    , current_mode_(WeatherRadarMode::WEATHER)
    , healthy_(true)
    , running_(false)
    , fault_status_(0)
    , operational_status_("INITIALIZING")
    , arinc_429_enabled_(false)
    , arinc_629_enabled_(false)
    , cert_tracker_(name + "_WeatherRadar", DAL::B) {
    
    // Initialize scan configuration with default values
    scan_config_.range_nm = 160.0;
    scan_config_.tilt_angle = 0.0;
    scan_config_.azimuth_start = -90.0;
    scan_config_.azimuth_end = 90.0;
    scan_config_.beam_width = 3.0;
    scan_config_.scan_rate = 1.0;
    scan_config_.mode = WeatherRadarMode::WEATHER;
    
    // Initialize performance metrics
    performance_metrics_.detection_range_nm = 0.0;
    performance_metrics_.detection_accuracy_percent = 0.0;
    performance_metrics_.false_alarm_rate = 0.0;
    performance_metrics_.missed_detection_rate = 0.0;
    performance_metrics_.scan_completion_time_ms = 0.0;
    performance_metrics_.threat_assessment_time_ms = 0.0;
    performance_metrics_.data_latency_ms = 0.0;
    performance_metrics_.total_scans = 0;
    performance_metrics_.threats_detected = 0;
    performance_metrics_.performance_compliant = false;
    performance_metrics_.last_update = std::chrono::steady_clock::now();
    
    last_scan_time_ = std::chrono::steady_clock::now();
    last_update_time_ = std::chrono::steady_clock::now();
    
    Logger::log(Logger::INFO, "WeatherRadarInterface initialized: " + name_);
}

WeatherRadarInterface::~WeatherRadarInterface() {
    stop();
    Logger::log(Logger::INFO, "WeatherRadarInterface destroyed: " + name_);
}

StatusCode WeatherRadarInterface::initialize() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Initialize all weather radar sensors
    for (auto& sensor : weather_sensors_) {
        if (sensor->initialize() != StatusCode::OK) {
            Logger::log(Logger::ERROR, "Failed to initialize weather radar sensor: " + sensor->getName());
            fault_status_ |= FAULT_SENSOR_FAILURE;
            healthy_ = false;
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
    }
    
    // Initialize certification tracker
    cert_tracker_.recordInitialization();
    
    operational_status_ = "INITIALIZED";
    Logger::log(Logger::INFO, "WeatherRadarInterface initialized successfully: " + name_);
    
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::start() {
    if (running_) {
        return StatusCode::OK;
    }
    
    // Start processing thread
    processing_thread_ = std::make_unique<std::thread>(&WeatherRadarInterface::processingLoop, this);
    running_ = true;
    operational_status_ = "RUNNING";
    
    Logger::log(Logger::INFO, "WeatherRadarInterface started: " + name_);
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::stop() {
    if (!running_) {
        return StatusCode::OK;
    }
    
    running_ = false;
    
    if (processing_thread_ && processing_thread_->joinable()) {
        processing_thread_->join();
    }
    
    operational_status_ = "STOPPED";
    Logger::log(Logger::INFO, "WeatherRadarInterface stopped: " + name_);
    
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::update(const AircraftState& aircraft_state, 
                                        const std::vector<GeoPosition>& flight_path) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Update current aircraft state and flight path
    current_aircraft_state_ = aircraft_state;
    current_flight_path_ = flight_path;
    
    // Collect weather data from all sensors
    std::vector<WeatherCell> all_weather_cells;
    bool any_sensor_valid = false;
    
    for (auto& sensor : weather_sensors_) {
        if (sensor->isValid()) {
            sensor->read();
            auto cells = sensor->getWeatherCells();
            all_weather_cells.insert(all_weather_cells.end(), cells.begin(), cells.end());
            any_sensor_valid = true;
        }
    }
    
    if (!any_sensor_valid) {
        fault_status_ |= FAULT_SENSOR_FAILURE;
        healthy_ = false;
        return StatusCode::ERROR_SENSOR_FAILURE;
    }
    
    // Perform threat assessment
    auto threat_assessment_start = std::chrono::steady_clock::now();
    current_threats_ = performThreatAssessment(all_weather_cells, aircraft_state, flight_path);
    auto threat_assessment_end = std::chrono::steady_clock::now();
    
    // Filter persistent threats
    persistent_threats_ = filterPersistentThreats(current_threats_);
    
    // Update weather data structure
    current_weather_data_.weather_cells = all_weather_cells;
    current_weather_data_.radar_mode = modeToString(current_mode_);
    current_weather_data_.radar_range_nm = scan_config_.range_nm;
    current_weather_data_.radar_tilt = scan_config_.tilt_angle;
    current_weather_data_.weather_hazard_on_path = isWeatherHazardOnFlightPath();
    
    // Find maximum intensity ahead
    current_weather_data_.max_intensity_ahead = 0;
    for (const auto& threat : current_threats_) {
        if (threat.on_flight_path) {
            current_weather_data_.max_intensity_ahead = std::max(
                current_weather_data_.max_intensity_ahead, 
                threat.base_cell.intensity_level);
        }
    }
    
    // Calculate performance metrics
    auto end_time = std::chrono::steady_clock::now();
    auto scan_time = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    auto threat_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        threat_assessment_end - threat_assessment_start);
    auto data_latency = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - last_update_time_);
    
    updatePerformanceMetrics(scan_time.count(), threat_time.count(), data_latency.count());
    
    // Send data via ARINC buses if enabled
    if (arinc_429_enabled_) {
        sendWeatherDataARINC429(current_weather_data_);
    }
    if (arinc_629_enabled_) {
        sendWeatherDataARINC629(current_weather_data_);
    }
    
    last_update_time_ = end_time;
    
    return StatusCode::OK;
}

std::vector<EnhancedWeatherCell> WeatherRadarInterface::performThreatAssessment(
    const std::vector<WeatherCell>& weather_cells,
    const AircraftState& aircraft_state,
    const std::vector<GeoPosition>& flight_path) {
    
    std::vector<EnhancedWeatherCell> threats;
    
    for (const auto& cell : weather_cells) {
        if (cell.intensity_level >= 3) {  // Only assess moderate and above intensities
            auto enhanced_cell = assessCellThreat(cell, aircraft_state, flight_path);
            threats.push_back(enhanced_cell);
        }
    }
    
    return threats;
}

EnhancedWeatherCell WeatherRadarInterface::assessCellThreat(
    const WeatherCell& cell,
    const AircraftState& aircraft_state,
    const std::vector<GeoPosition>& flight_path) {
    
    EnhancedWeatherCell enhanced_cell;
    enhanced_cell.base_cell = cell;
    enhanced_cell.detection_time = std::chrono::steady_clock::now();
    
    // Assess threat level based on intensity
    if (cell.intensity_level >= 6) {
        enhanced_cell.threat_level = WeatherHazardSeverity::EXTREME;
    } else if (cell.intensity_level >= 5) {
        enhanced_cell.threat_level = WeatherHazardSeverity::HEAVY;
    } else if (cell.intensity_level >= 4) {
        enhanced_cell.threat_level = WeatherHazardSeverity::MODERATE;
    } else if (cell.intensity_level >= 2) {
        enhanced_cell.threat_level = WeatherHazardSeverity::LIGHT;
    } else {
        enhanced_cell.threat_level = WeatherHazardSeverity::CLEAR;
    }
    
    // Calculate threat distance and bearing
    enhanced_cell.threat_distance_nm = cell.range_nm;
    enhanced_cell.threat_bearing_deg = cell.azimuth_deg;
    
    // Check if threat is on flight path
    enhanced_cell.on_flight_path = checkFlightPathIntersection(cell, flight_path);
    
    // Determine if deviation is required
    enhanced_cell.requires_deviation = (enhanced_cell.threat_level >= WeatherHazardSeverity::MODERATE) && 
                                      (enhanced_cell.threat_distance_nm <= DEVIATION_THRESHOLD_NM);
    
    // Calculate recommended deviation if required
    if (enhanced_cell.requires_deviation) {
        auto deviation = calculateDeviation(enhanced_cell, aircraft_state.attitude.yaw);
        enhanced_cell.recommended_deviation_heading = deviation.first;
        enhanced_cell.recommended_deviation_distance = deviation.second;
    }
    
    return enhanced_cell;
}

std::pair<Degrees, double> WeatherRadarInterface::calculateDeviation(
    const EnhancedWeatherCell& threat,
    Degrees current_heading) {
    
    // Simple deviation calculation: turn 30 degrees away from threat
    double deviation_angle = 30.0;
    
    // Determine which way to turn based on threat bearing
    Degrees deviation_heading;
    if (threat.threat_bearing_deg > 0) {
        deviation_heading = current_heading - deviation_angle;
    } else {
        deviation_heading = current_heading + deviation_angle;
    }
    
    // Normalize heading to 0-360 degrees
    if (deviation_heading < 0) {
        deviation_heading += 360.0;
    } else if (deviation_heading >= 360.0) {
        deviation_heading -= 360.0;
    }
    
    // Calculate deviation distance based on threat size and intensity
    double deviation_distance = threat.threat_distance_nm * 0.5; // Minimum half the threat distance
    
    if (threat.threat_level == WeatherHazardSeverity::EXTREME) {
        deviation_distance *= 2.0;  // Double distance for extreme weather
    }
    
    return std::make_pair(deviation_heading, deviation_distance);
}

bool WeatherRadarInterface::checkFlightPathIntersection(
    const WeatherCell& cell,
    const std::vector<GeoPosition>& flight_path) const {
    
    if (flight_path.empty()) {
        return false;
    }
    
    // Simple intersection check: if cell azimuth is within ±10 degrees of flight path
    // and within reasonable range, consider it on the flight path
    double flight_path_tolerance = 10.0; // degrees
    
    return (std::abs(cell.azimuth_deg) <= flight_path_tolerance) && 
           (cell.range_nm <= 50.0); // Within 50nm ahead
}

std::vector<EnhancedWeatherCell> WeatherRadarInterface::filterPersistentThreats(
    const std::vector<EnhancedWeatherCell>& current_threats) {
    
    std::vector<EnhancedWeatherCell> filtered_threats;
    auto current_time = std::chrono::steady_clock::now();
    
    for (const auto& threat : current_threats) {
        // Check if this threat was detected before
        bool is_persistent = false;
        for (const auto& previous_threat : persistent_threats_) {
            // Simple persistence check based on location similarity
            double distance_diff = std::abs(threat.threat_distance_nm - previous_threat.threat_distance_nm);
            double bearing_diff = std::abs(threat.threat_bearing_deg - previous_threat.threat_bearing_deg);
            
            if (distance_diff < 5.0 && bearing_diff < 5.0) {
                is_persistent = true;
                break;
            }
        }
        
        // Add persistent threats or new significant threats
        if (is_persistent || threat.threat_level >= WeatherHazardSeverity::MODERATE) {
            auto enhanced_threat = threat;
            enhanced_threat.persistent_threat = is_persistent;
            filtered_threats.push_back(enhanced_threat);
        }
    }
    
    return filtered_threats;
}

void WeatherRadarInterface::updatePerformanceMetrics(double scan_time_ms, 
                                                     double threat_assessment_time_ms, 
                                                     double data_latency_ms) {
    performance_metrics_.scan_completion_time_ms = scan_time_ms;
    performance_metrics_.threat_assessment_time_ms = threat_assessment_time_ms;
    performance_metrics_.data_latency_ms = data_latency_ms;
    performance_metrics_.total_scans++;
    performance_metrics_.threats_detected = current_threats_.size();
    performance_metrics_.last_update = std::chrono::steady_clock::now();
    
    // Update detection range based on valid sensors
    performance_metrics_.detection_range_nm = scan_config_.range_nm;
    
    // Calculate detection accuracy (simplified)
    if (performance_metrics_.total_scans > 0) {
        performance_metrics_.detection_accuracy_percent = 
            std::min(0.95, 0.80 + (performance_metrics_.threats_detected * 0.01));
    }
    
    // Check performance compliance
    bool timing_compliant = (scan_time_ms <= MAX_SCAN_TIME_MS) &&
                           (threat_assessment_time_ms <= MAX_THREAT_ASSESSMENT_TIME_MS) &&
                           (data_latency_ms <= MAX_DATA_LATENCY_MS);
    
    bool detection_compliant = (performance_metrics_.detection_range_nm >= MIN_DETECTION_RANGE_NM) &&
                              (performance_metrics_.detection_accuracy_percent >= MIN_DETECTION_ACCURACY);
    
    performance_metrics_.performance_compliant = timing_compliant && detection_compliant;
    
    if (!performance_metrics_.performance_compliant) {
        fault_status_ |= FAULT_PERFORMANCE_DEGRADED;
    }
}

void WeatherRadarInterface::processingLoop() {
    const auto loop_period = std::chrono::milliseconds(
        static_cast<int>(1000.0 / update_rate_));
    
    while (running_) {
        auto loop_start = std::chrono::steady_clock::now();
        
        // Update with current aircraft state and flight path
        update(current_aircraft_state_, current_flight_path_);
        
        // Perform health monitoring
        performHealthMonitoring();
        
        // Sleep for remaining time in period
        auto loop_end = std::chrono::steady_clock::now();
        auto loop_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            loop_end - loop_start);
        
        if (loop_duration < loop_period) {
            std::this_thread::sleep_for(loop_period - loop_duration);
        }
    }
}

void WeatherRadarInterface::performHealthMonitoring() {
    // Check sensor health
    bool any_sensor_healthy = false;
    for (const auto& sensor : weather_sensors_) {
        if (sensor->isValid()) {
            any_sensor_healthy = true;
            break;
        }
    }
    
    if (!any_sensor_healthy) {
        fault_status_ |= FAULT_SENSOR_FAILURE;
        healthy_ = false;
        operational_status_ = "SENSOR_FAILURE";
        return;
    }
    
    // Check timing compliance
    if (!checkTimingCompliance()) {
        fault_status_ |= FAULT_TIMING_VIOLATION;
        operational_status_ = "TIMING_VIOLATION";
    }
    
    // Check performance compliance
    if (!validatePerformanceRequirements()) {
        fault_status_ |= FAULT_PERFORMANCE_DEGRADED;
        operational_status_ = "PERFORMANCE_DEGRADED";
    }
    
    // Update overall health status
    healthy_ = (fault_status_ == 0);
    
    if (healthy_) {
        operational_status_ = "HEALTHY";
    }
}

bool WeatherRadarInterface::isWeatherHazardOnFlightPath(double lookahead_distance) const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    for (const auto& threat : current_threats_) {
        if (threat.on_flight_path && 
            threat.threat_distance_nm <= lookahead_distance &&
            threat.threat_level >= WeatherHazardSeverity::MODERATE) {
            return true;
        }
    }
    
    return false;
}

std::pair<Degrees, double> WeatherRadarInterface::getRecommendedDeviation(
    Degrees current_heading, 
    double lookahead_distance) const {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Find the most significant threat requiring deviation
    EnhancedWeatherCell most_significant_threat;
    WeatherHazardSeverity highest_severity = WeatherHazardSeverity::CLEAR;
    bool found_threat = false;
    
    for (const auto& threat : current_threats_) {
        if (threat.on_flight_path && 
            threat.threat_distance_nm <= lookahead_distance &&
            threat.requires_deviation &&
            threat.threat_level > highest_severity) {
            
            most_significant_threat = threat;
            highest_severity = threat.threat_level;
            found_threat = true;
        }
    }
    
    if (found_threat) {
        return std::make_pair(
            most_significant_threat.recommended_deviation_heading,
            most_significant_threat.recommended_deviation_distance);
    }
    
    // No deviation required
    return std::make_pair(current_heading, 0.0);
}

WeatherHazardSeverity WeatherRadarInterface::getMaxIntensityInSector(
    Degrees center_bearing, 
    Degrees sector_width, 
    double max_range) const {
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    WeatherHazardSeverity max_severity = WeatherHazardSeverity::CLEAR;
    double half_width = sector_width / 2.0;
    
    for (const auto& threat : current_threats_) {
        if (threat.threat_distance_nm <= max_range) {
            double bearing_diff = std::abs(threat.threat_bearing_deg - center_bearing);
            
            // Handle bearing wrap-around
            if (bearing_diff > 180.0) {
                bearing_diff = 360.0 - bearing_diff;
            }
            
            if (bearing_diff <= half_width) {
                max_severity = std::max(max_severity, threat.threat_level);
            }
        }
    }
    
    return max_severity;
}

std::vector<EnhancedWeatherCell> WeatherRadarInterface::getWeatherThreats() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_threats_;
}

WeatherRadarScanConfig WeatherRadarInterface::getScanConfig() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return scan_config_;
}

StatusCode WeatherRadarInterface::setScanConfig(const WeatherRadarScanConfig& config) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    scan_config_ = config;
    current_mode_ = config.mode;
    return StatusCode::OK;
}

WeatherRadarPerformanceMetrics WeatherRadarInterface::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return performance_metrics_;
}

bool WeatherRadarInterface::isHealthy() const {
    return healthy_;
}

std::string WeatherRadarInterface::getOperationalStatus() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return operational_status_;
}

StatusCode WeatherRadarInterface::addWeatherRadarSensor(std::unique_ptr<WeatherRadarSensor> sensor) {
    if (!sensor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    weather_sensors_.push_back(std::move(sensor));
    
    Logger::log(Logger::INFO, "Added weather radar sensor to interface: " + name_);
    return StatusCode::OK;
}

void WeatherRadarInterface::setFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc) {
    fcc_ = fcc;
}

void WeatherRadarInterface::setFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

StatusCode WeatherRadarInterface::enableARINC429Communication(
    std::shared_ptr<ARINC429Interface> bus_429, 
    bool enabled) {
    
    arinc_429_ = bus_429;
    arinc_429_enabled_ = enabled;
    
    if (enabled && !bus_429) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::enableARINC629Communication(
    std::shared_ptr<ARINC629Interface> bus_629, 
    bool enabled) {
    
    arinc_629_ = bus_629;
    arinc_629_enabled_ = enabled;
    
    if (enabled && !bus_629) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::sendWeatherDataARINC429(const WeatherRadarData& data) {
    if (!arinc_429_ || !arinc_429_enabled_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Send weather data via ARINC 429 (simplified implementation)
    // In a real implementation, this would format the data according to ARINC 429 standards
    
    return StatusCode::OK;
}

StatusCode WeatherRadarInterface::sendWeatherDataARINC629(const WeatherRadarData& data) {
    if (!arinc_629_ || !arinc_629_enabled_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    // Send weather data via ARINC 629 (simplified implementation)
    // In a real implementation, this would format the data according to ARINC 629 standards
    
    return StatusCode::OK;
}

bool WeatherRadarInterface::runBuiltInTest() {
    // Perform built-in test of weather radar interface
    bool test_passed = true;
    
    // Test 1: Sensor connectivity
    for (const auto& sensor : weather_sensors_) {
        if (!sensor->isValid()) {
            test_passed = false;
            fault_status_ |= FAULT_BUILT_IN_TEST_FAILURE;
        }
    }
    
    // Test 2: Performance metrics validation
    if (!validatePerformanceRequirements()) {
        test_passed = false;
        fault_status_ |= FAULT_BUILT_IN_TEST_FAILURE;
    }
    
    // Test 3: Timing compliance
    if (!checkTimingCompliance()) {
        test_passed = false;
        fault_status_ |= FAULT_BUILT_IN_TEST_FAILURE;
    }
    
    // Test 4: Communication interfaces
    if (arinc_429_enabled_ && !arinc_429_) {
        test_passed = false;
        fault_status_ |= FAULT_BUILT_IN_TEST_FAILURE;
    }
    
    if (arinc_629_enabled_ && !arinc_629_) {
        test_passed = false;
        fault_status_ |= FAULT_BUILT_IN_TEST_FAILURE;
    }
    
    if (!test_passed) {
        operational_status_ = "BUILT_IN_TEST_FAILURE";
        healthy_ = false;
    }
    
    return test_passed;
}

WeatherRadarMode WeatherRadarInterface::getCurrentMode() const {
    return current_mode_;
}

StatusCode WeatherRadarInterface::setMode(WeatherRadarMode mode) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_mode_ = mode;
    scan_config_.mode = mode;
    return StatusCode::OK;
}

WeatherRadarData WeatherRadarInterface::getWeatherData() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return current_weather_data_;
}

bool WeatherRadarInterface::checkTimingCompliance() const {
    bool compliant = true;
    
    // Check scan completion time
    if (performance_metrics_.scan_completion_time_ms > MAX_SCAN_TIME_MS) {
        compliant = false;
    }
    
    // Check threat assessment time
    if (performance_metrics_.threat_assessment_time_ms > MAX_THREAT_ASSESSMENT_TIME_MS) {
        compliant = false;
    }
    
    // Check data latency
    if (performance_metrics_.data_latency_ms > MAX_DATA_LATENCY_MS) {
        compliant = false;
    }
    
    return compliant;
}

bool WeatherRadarInterface::validatePerformanceRequirements() const {
    bool compliant = true;
    
    // Check detection range
    if (performance_metrics_.detection_range_nm < MIN_DETECTION_RANGE_NM) {
        compliant = false;
    }
    
    // Check detection accuracy
    if (performance_metrics_.detection_accuracy_percent < MIN_DETECTION_ACCURACY) {
        compliant = false;
    }
    
    // Check false alarm rate
    if (performance_metrics_.false_alarm_rate > MAX_FALSE_ALARM_RATE) {
        compliant = false;
    }
    
    // Check missed detection rate
    if (performance_metrics_.missed_detection_rate > MAX_MISSED_DETECTION_RATE) {
        compliant = false;
    }
    
    return compliant;
}

uint32_t WeatherRadarInterface::getFaultStatus() const {
    return fault_status_;
}

std::string WeatherRadarInterface::modeToString(WeatherRadarMode mode) const {
    switch (mode) {
        case WeatherRadarMode::WEATHER:    return "WEATHER";
        case WeatherRadarMode::TURBULENCE: return "TURBULENCE";
        case WeatherRadarMode::MAP:        return "MAP";
        case WeatherRadarMode::WINDSHEAR:  return "WINDSHEAR";
        case WeatherRadarMode::STANDBY:    return "STANDBY";
        case WeatherRadarMode::TEST:       return "TEST";
        default:                          return "UNKNOWN";
    }
}

std::string WeatherRadarInterface::severityToString(WeatherHazardSeverity severity) const {
    switch (severity) {
        case WeatherHazardSeverity::CLEAR:    return "CLEAR";
        case WeatherHazardSeverity::LIGHT:    return "LIGHT";
        case WeatherHazardSeverity::MODERATE: return "MODERATE";
        case WeatherHazardSeverity::HEAVY:    return "HEAVY";
        case WeatherHazardSeverity::EXTREME:  return "EXTREME";
        default:                             return "UNKNOWN";
    }
}

} // namespace ap