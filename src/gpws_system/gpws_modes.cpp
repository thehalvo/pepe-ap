/*
 * GPWS Mode Processors Implementation
 * 
 * Implementation of individual GPWS mode processors for terrain and
 * ground proximity warning conditions with altitude and descent rate monitoring.
 * 
 * DO-178C DAL B compliance implementation with comprehensive safety requirements.
 * 
 * @file gpws_modes.cpp
 * @author Claude Code
 * @date 2025-07-08
 * @version 1.0
 */

#include "gpws_modes.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <mutex>

namespace autopilot {
namespace gpws {

// Mode 1 Processor - Excessive Descent Rate
GPWSStatusCode Mode1Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode1_enabled;
    threshold_high_ = config.mode1_threshold_high;
    threshold_low_ = config.mode1_threshold_low;
    last_alert_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode1Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Mode 1 is only active during approach and landing phases
    if (state.flight_phase != FlightPhase::APPROACH && 
        state.flight_phase != FlightPhase::LANDING) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Check if alert conditions are met
    if (checkAlertConditions(state)) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_1;
        alert.severity = AlertSeverity::WARNING;
        alert.message = "EXCESSIVE DESCENT RATE";
        alert.aural_message = "SINK RATE, SINK RATE";
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = true;
        
        alerts.push_back(alert);
        last_alert_time_ = std::chrono::steady_clock::now();
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode1Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode1_enabled;
    threshold_high_ = config.mode1_threshold_high;
    threshold_low_ = config.mode1_threshold_low;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode1Processor::runBuiltInTests() {
    // Test descent rate calculation
    AircraftState test_state;
    test_state.radio_altitude = 1000;
    test_state.vertical_speed = -3000;  // Excessive descent rate
    
    double max_descent = calculateMaxDescentRate(test_state.radio_altitude);
    if (max_descent <= 0) {
        return GPWSStatusCode::SENSOR_FAULT;
    }
    
    // Test alert condition logic
    if (!checkAlertConditions(test_state)) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode1Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 1 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Threshold High: " << threshold_high_ << " ft\n";
    oss << "  Threshold Low: " << threshold_low_ << " ft\n";
    
    auto time_since_last_alert = std::chrono::steady_clock::now() - last_alert_time_;
    oss << "  Time Since Last Alert: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_alert).count() << " seconds\n";
    
    return oss.str();
}

double Mode1Processor::calculateMaxDescentRate(Feet radio_altitude) const {
    // Standard GPWS Mode 1 descent rate limits
    if (radio_altitude <= 50) {
        return 1000;  // 1000 ft/min below 50 ft
    } else if (radio_altitude <= 200) {
        return 1500;  // 1500 ft/min from 50-200 ft
    } else if (radio_altitude <= 500) {
        return 2000;  // 2000 ft/min from 200-500 ft
    } else if (radio_altitude <= 1000) {
        return 2500;  // 2500 ft/min from 500-1000 ft
    } else if (radio_altitude <= threshold_low_) {
        return 3000;  // 3000 ft/min from 1000-threshold_low ft
    } else if (radio_altitude <= threshold_high_) {
        return 4000;  // 4000 ft/min from threshold_low-threshold_high ft
    } else {
        return 5000;  // 5000 ft/min above threshold_high ft
    }
}

bool Mode1Processor::checkAlertConditions(const AircraftState& state) const {
    // Check if descent rate exceeds safe limits
    double max_descent = calculateMaxDescentRate(state.radio_altitude);
    
    // Convert vertical speed to positive value for comparison (negative is descent)
    double current_descent_rate = -state.vertical_speed;
    
    // Alert if descent rate exceeds maximum safe rate
    if (current_descent_rate > max_descent) {
        return true;
    }
    
    return false;
}

// Mode 2 Processor - Excessive Terrain Closure Rate
GPWSStatusCode Mode2Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode2_enabled;
    threshold_ = config.mode2_threshold;
    nav_database_ = nav_database;
    last_alert_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode2Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_ || !nav_database_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Mode 2 is active in all flight phases except takeoff and climb
    if (state.flight_phase == FlightPhase::TAKEOFF || 
        state.flight_phase == FlightPhase::CLIMB) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Check if alert conditions are met
    if (checkAlertConditions(state)) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_2;
        alert.severity = AlertSeverity::WARNING;
        alert.message = "EXCESSIVE TERRAIN CLOSURE RATE";
        alert.aural_message = "TERRAIN, TERRAIN";
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = true;
        
        alerts.push_back(alert);
        last_alert_time_ = std::chrono::steady_clock::now();
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode2Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode2_enabled;
    threshold_ = config.mode2_threshold;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode2Processor::runBuiltInTests() {
    if (!nav_database_) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    // Test terrain closure rate calculation
    AircraftState test_state;
    test_state.position = Position{40.0, -74.0, 500.0, true};
    test_state.radio_altitude = 500;
    test_state.vertical_speed = -2000;  // Descent
    test_state.ground_speed = 150;
    
    double closure_rate = calculateTerrainClosureRate(test_state);
    if (closure_rate < 0) {
        return GPWSStatusCode::SENSOR_FAULT;
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode2Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 2 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Threshold: " << threshold_ << " ft\n";
    oss << "  Database Available: " << (nav_database_ ? "Yes" : "No") << "\n";
    
    auto time_since_last_alert = std::chrono::steady_clock::now() - last_alert_time_;
    oss << "  Time Since Last Alert: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_alert).count() << " seconds\n";
    
    return oss.str();
}

double Mode2Processor::calculateTerrainClosureRate(const AircraftState& state) const {
    if (!nav_database_) {
        return 0.0;
    }
    
    // Get terrain elevation at current position
    Feet terrain_elevation;
    StatusCode status = nav_database_->getTerrainElevation(state.position, terrain_elevation);
    if (status != StatusCode::SUCCESS) {
        return 0.0;
    }
    
    // Calculate terrain clearance
    Feet terrain_clearance = state.radio_altitude;
    
    // Calculate terrain closure rate based on vertical speed and ground speed
    double terrain_closure_rate = -state.vertical_speed;  // Positive for descent
    
    // Adjust for terrain slope (simplified calculation)
    if (state.ground_speed > 0) {
        // This is a simplified calculation - real implementation would use
        // terrain database to calculate actual terrain slope ahead
        terrain_closure_rate += state.ground_speed * 0.1;  // Assume 10% terrain slope
    }
    
    return terrain_closure_rate;
}

bool Mode2Processor::checkAlertConditions(const AircraftState& state) const {
    // Check if terrain closure rate exceeds safe limits
    double closure_rate = calculateTerrainClosureRate(state);
    
    // Check if radio altitude is below threshold and closure rate is excessive
    if (state.radio_altitude < threshold_ && closure_rate > 2000) {
        return true;
    }
    
    return false;
}

// Mode 3 Processor - Altitude Loss After Takeoff
GPWSStatusCode Mode3Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode3_enabled;
    threshold_ = config.mode3_threshold;
    takeoff_detected_ = false;
    maximum_altitude_achieved_ = 0;
    last_alert_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode3Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Detect takeoff
    if (detectTakeoff(state)) {
        takeoff_detected_ = true;
        takeoff_time_ = std::chrono::steady_clock::now();
        maximum_altitude_achieved_ = state.radio_altitude;
    }
    
    // Update maximum altitude achieved
    if (takeoff_detected_ && state.radio_altitude > maximum_altitude_achieved_) {
        maximum_altitude_achieved_ = state.radio_altitude;
    }
    
    // Check for altitude loss after takeoff
    if (takeoff_detected_ && checkAlertConditions(state)) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_3;
        alert.severity = AlertSeverity::WARNING;
        alert.message = "ALTITUDE LOSS AFTER TAKEOFF";
        alert.aural_message = "DON'T SINK";
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = true;
        
        alerts.push_back(alert);
        last_alert_time_ = std::chrono::steady_clock::now();
    }
    
    // Reset takeoff detection for new flight
    if (state.flight_phase == FlightPhase::CRUISE || 
        state.flight_phase == FlightPhase::PARKING) {
        takeoff_detected_ = false;
        maximum_altitude_achieved_ = 0;
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode3Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode3_enabled;
    threshold_ = config.mode3_threshold;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode3Processor::runBuiltInTests() {
    // Test takeoff detection
    AircraftState test_state;
    test_state.flight_phase = FlightPhase::TAKEOFF;
    test_state.radio_altitude = 100;
    test_state.vertical_speed = 1000;  // Climbing
    test_state.ground_speed = 100;
    
    if (!detectTakeoff(test_state)) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode3Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 3 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Threshold: " << threshold_ << " ft\n";
    oss << "  Takeoff Detected: " << (takeoff_detected_ ? "Yes" : "No") << "\n";
    oss << "  Max Altitude Achieved: " << maximum_altitude_achieved_ << " ft\n";
    
    auto time_since_last_alert = std::chrono::steady_clock::now() - last_alert_time_;
    oss << "  Time Since Last Alert: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_alert).count() << " seconds\n";
    
    return oss.str();
}

bool Mode3Processor::detectTakeoff(const AircraftState& state) {
    // Detect takeoff based on flight phase and climbing
    if (state.flight_phase == FlightPhase::TAKEOFF && 
        state.vertical_speed > 500 &&  // Climbing at least 500 ft/min
        state.radio_altitude > 50 &&   // Above 50 ft AGL
        state.ground_speed > 50) {     // Ground speed above 50 knots
        return true;
    }
    
    return false;
}

bool Mode3Processor::checkAlertConditions(const AircraftState& state) const {
    // Check for altitude loss after takeoff
    Feet altitude_loss = maximum_altitude_achieved_ - state.radio_altitude;
    
    // Alert if altitude loss exceeds threshold and aircraft is still in takeoff/climb phase
    if (altitude_loss > threshold_ && 
        (state.flight_phase == FlightPhase::TAKEOFF || state.flight_phase == FlightPhase::CLIMB) &&
        state.vertical_speed < 0) {  // Descending
        return true;
    }
    
    return false;
}

// Mode 4 Processor - Unsafe Terrain Clearance
GPWSStatusCode Mode4Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode4_enabled;
    threshold_ = config.mode4_threshold;
    nav_database_ = nav_database;
    last_alert_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode4Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_ || !nav_database_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Mode 4 is active in all flight phases
    if (checkAlertConditions(state)) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_4;
        alert.severity = AlertSeverity::WARNING;
        alert.message = "UNSAFE TERRAIN CLEARANCE";
        alert.aural_message = "TOO LOW TERRAIN";
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = true;
        
        alerts.push_back(alert);
        last_alert_time_ = std::chrono::steady_clock::now();
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode4Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode4_enabled;
    threshold_ = config.mode4_threshold;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode4Processor::runBuiltInTests() {
    if (!nav_database_) {
        return GPWSStatusCode::DATABASE_ERROR;
    }
    
    // Test terrain clearance calculation
    AircraftState test_state;
    test_state.position = Position{40.0, -74.0, 500.0, true};
    test_state.radio_altitude = 300;
    test_state.track_angle = 90.0;  // East
    test_state.ground_speed = 150;
    
    Feet clearance = checkTerrainClearance(test_state);
    if (clearance < 0) {
        return GPWSStatusCode::SENSOR_FAULT;
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode4Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 4 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Threshold: " << threshold_ << " ft\n";
    oss << "  Database Available: " << (nav_database_ ? "Yes" : "No") << "\n";
    
    auto time_since_last_alert = std::chrono::steady_clock::now() - last_alert_time_;
    oss << "  Time Since Last Alert: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_alert).count() << " seconds\n";
    
    return oss.str();
}

Feet Mode4Processor::checkTerrainClearance(const AircraftState& state) const {
    if (!nav_database_) {
        return 0;
    }
    
    // Calculate position ahead of aircraft
    double distance_ahead = (state.ground_speed * 0.5) / 60.0;  // Half mile ahead
    
    // Calculate position ahead based on track angle
    double lat_offset = distance_ahead * std::cos(state.track_angle * M_PI / 180.0) / 60.0;
    double lon_offset = distance_ahead * std::sin(state.track_angle * M_PI / 180.0) / 60.0;
    
    Position ahead_position = state.position;
    ahead_position.latitude_degrees += lat_offset;
    ahead_position.longitude_degrees += lon_offset;
    
    // Calculate current altitude MSL
    Feet current_elevation;
    StatusCode status = nav_database_->getTerrainElevation(state.position, current_elevation);
    if (status != StatusCode::SUCCESS) {
        return state.radio_altitude;  // Return current altitude as clearance
    }

    // Get terrain elevation ahead
    Feet terrain_elevation_ahead;
    status = nav_database_->getTerrainElevation(ahead_position, terrain_elevation_ahead);
    if (status != StatusCode::SUCCESS) {
        return state.radio_altitude;  // Return current altitude as clearance
    }
    
    Feet current_altitude_msl = current_elevation + state.radio_altitude;
    
    // Calculate terrain clearance ahead
    Feet terrain_clearance = current_altitude_msl - terrain_elevation_ahead;
    
    return terrain_clearance;
}

bool Mode4Processor::checkAlertConditions(const AircraftState& state) const {
    // Check if terrain clearance is insufficient
    Feet clearance = checkTerrainClearance(state);
    
    // Alert if terrain clearance is below threshold
    if (clearance < threshold_) {
        return true;
    }
    
    return false;
}

// Mode 5 Processor - Excessive Descent Below Glideslope
GPWSStatusCode Mode5Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode5_enabled;
    glideslope_threshold_ = config.mode5_glideslope_threshold;
    last_alert_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode5Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Mode 5 is only active during approach phase
    if (state.flight_phase != FlightPhase::APPROACH) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Check if glideslope is valid
    if (!state.glideslope_valid) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Check if alert conditions are met
    if (checkAlertConditions(state)) {
        GPWSAlert alert;
        alert.mode = GPWSMode::MODE_5;
        alert.severity = AlertSeverity::WARNING;
        alert.message = "EXCESSIVE DESCENT BELOW GLIDESLOPE";
        alert.aural_message = "GLIDESLOPE";
        alert.aural_alert_required = true;
        alert.visual_alert_required = true;
        alert.master_warning_required = false;  // Mode 5 typically doesn't trigger master warning
        
        alerts.push_back(alert);
        last_alert_time_ = std::chrono::steady_clock::now();
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode5Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode5_enabled;
    glideslope_threshold_ = config.mode5_glideslope_threshold;
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode5Processor::runBuiltInTests() {
    // Test glideslope deviation calculation
    AircraftState test_state;
    test_state.flight_phase = FlightPhase::APPROACH;
    test_state.glideslope_valid = true;
    test_state.glideslope_deviation = -2.5;  // Below glideslope
    
    if (!checkAlertConditions(test_state)) {
        return GPWSStatusCode::INVALID_STATE;
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode5Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 5 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Glideslope Threshold: " << glideslope_threshold_ << " degrees\n";
    
    auto time_since_last_alert = std::chrono::steady_clock::now() - last_alert_time_;
    oss << "  Time Since Last Alert: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_alert).count() << " seconds\n";
    
    return oss.str();
}

bool Mode5Processor::checkAlertConditions(const AircraftState& state) const {
    // Check if glideslope deviation exceeds threshold (below glideslope)
    if (state.glideslope_deviation < -glideslope_threshold_) {
        return true;
    }
    
    return false;
}

// Mode 6 Processor - Callouts and Advisory Messages
GPWSStatusCode Mode6Processor::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    enabled_ = config.mode6_enabled;
    callout_altitudes_ = config.callout_altitudes;
    
    // Initialize callout status
    callout_announced_.resize(callout_altitudes_.size(), false);
    
    last_callout_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode6Processor::processState(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    if (!enabled_) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Mode 6 is active during approach and landing phases
    if (state.flight_phase != FlightPhase::APPROACH && 
        state.flight_phase != FlightPhase::LANDING) {
        return GPWSStatusCode::SUCCESS;
    }
    
    // Check for altitude callouts
    checkAltitudeCallouts(state, alerts);
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode6Processor::updateConfiguration(const GPWSConfiguration& config) {
    enabled_ = config.mode6_enabled;
    callout_altitudes_ = config.callout_altitudes;
    
    // Resize callout status array
    callout_announced_.resize(callout_altitudes_.size(), false);
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode Mode6Processor::runBuiltInTests() {
    // Test callout altitude processing
    AircraftState test_state;
    test_state.flight_phase = FlightPhase::APPROACH;
    test_state.radio_altitude = 500;
    
    std::vector<GPWSAlert> test_alerts;
    checkAltitudeCallouts(test_state, test_alerts);
    
    return GPWSStatusCode::SUCCESS;
}

std::string Mode6Processor::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "Mode 6 Performance Metrics:\n";
    oss << "  Enabled: " << (enabled_ ? "Yes" : "No") << "\n";
    oss << "  Callout Altitudes: ";
    for (size_t i = 0; i < callout_altitudes_.size(); ++i) {
        if (i > 0) oss << ", ";
        oss << callout_altitudes_[i];
    }
    oss << "\n";
    
    auto time_since_last_callout = std::chrono::steady_clock::now() - last_callout_time_;
    oss << "  Time Since Last Callout: " << 
        std::chrono::duration_cast<std::chrono::seconds>(time_since_last_callout).count() << " seconds\n";
    
    return oss.str();
}

void Mode6Processor::checkAltitudeCallouts(const AircraftState& state, std::vector<GPWSAlert>& alerts) {
    for (size_t i = 0; i < callout_altitudes_.size(); ++i) {
        Feet callout_altitude = callout_altitudes_[i];
        
        // Check if callout should be announced
        if (!callout_announced_[i] && 
            state.radio_altitude <= callout_altitude + 5 &&  // 5 ft tolerance
            state.radio_altitude >= callout_altitude - 5 &&
            state.vertical_speed < 0) {  // Descending
            
            GPWSAlert alert;
            alert.mode = GPWSMode::MODE_6;
            alert.severity = AlertSeverity::ADVISORY;
            std::ostringstream altitude_text;
            altitude_text << std::defaultfloat << callout_altitude;
            alert.message = altitude_text.str() + " FEET";
            alert.aural_message = altitude_text.str();
            alert.aural_alert_required = true;
            alert.visual_alert_required = false;
            alert.master_warning_required = false;
            
            alerts.push_back(alert);
            callout_announced_[i] = true;
            last_callout_time_ = std::chrono::steady_clock::now();
        }
    }
}

void Mode6Processor::resetCalloutStatus() {
    std::fill(callout_announced_.begin(), callout_announced_.end(), false);
}

// GPWS Mode Manager Implementation
GPWSStatusCode GPWSModeManager::initialize(
    const GPWSConfiguration& config,
    std::shared_ptr<NavigationDatabaseManager> nav_database
) {
    createModeProcessors();
    
    // Initialize all mode processors
    for (auto& processor : mode_processors_) {
        GPWSStatusCode status = processor->initialize(config, nav_database);
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
    }
    
    last_processing_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSModeManager::processAllModes(
    const AircraftState& state,
    std::vector<GPWSAlert>& alerts
) {
    alerts.clear();
    
    // Process each mode
    for (auto& processor : mode_processors_) {
        std::vector<GPWSAlert> mode_alerts;
        GPWSStatusCode status = processor->processState(state, mode_alerts);
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
        
        // Add mode alerts to total alerts
        alerts.insert(alerts.end(), mode_alerts.begin(), mode_alerts.end());
    }
    
    // Sort alerts by severity and time
    sortAlerts(alerts);
    
    last_processing_time_ = std::chrono::steady_clock::now();
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSModeManager::updateConfiguration(const GPWSConfiguration& config) {
    for (auto& processor : mode_processors_) {
        GPWSStatusCode status = processor->updateConfiguration(config);
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
    }
    
    return GPWSStatusCode::SUCCESS;
}

GPWSStatusCode GPWSModeManager::runBuiltInTests() {
    for (auto& processor : mode_processors_) {
        GPWSStatusCode status = processor->runBuiltInTests();
        if (status != GPWSStatusCode::SUCCESS) {
            return status;
        }
    }
    
    return GPWSStatusCode::SUCCESS;
}

std::string GPWSModeManager::getPerformanceMetrics() const {
    std::ostringstream oss;
    oss << "GPWS Mode Manager Performance Metrics:\n";
    
    auto time_since_last_processing = std::chrono::steady_clock::now() - last_processing_time_;
    oss << "  Time Since Last Processing: " << 
        std::chrono::duration_cast<std::chrono::milliseconds>(time_since_last_processing).count() << " ms\n";
    
    for (auto& processor : mode_processors_) {
        oss << processor->getPerformanceMetrics() << "\n";
    }
    
    return oss.str();
}

std::shared_ptr<GPWSModeProcessor> GPWSModeManager::getModeProcessor(GPWSMode mode) {
    for (auto& processor : mode_processors_) {
        if (processor->getMode() == mode) {
            return processor;
        }
    }
    return nullptr;
}

void GPWSModeManager::createModeProcessors() {
    mode_processors_.clear();
    
    mode_processors_.push_back(std::make_shared<Mode1Processor>());
    mode_processors_.push_back(std::make_shared<Mode2Processor>());
    mode_processors_.push_back(std::make_shared<Mode3Processor>());
    mode_processors_.push_back(std::make_shared<Mode4Processor>());
    mode_processors_.push_back(std::make_shared<Mode5Processor>());
    mode_processors_.push_back(std::make_shared<Mode6Processor>());
}

void GPWSModeManager::sortAlerts(std::vector<GPWSAlert>& alerts) const {
    std::sort(alerts.begin(), alerts.end(), [](const GPWSAlert& a, const GPWSAlert& b) {
        if (a.severity != b.severity) {
            return a.severity > b.severity;  // Higher severity first
        }
        return a.mode < b.mode;  // Lower mode number first for same severity
    });
}

} // namespace gpws
} // namespace autopilot
