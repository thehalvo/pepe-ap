#include "primary_flight_display.h"
#include "stall_protection.h"
#include <chrono>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace pilot_interfaces {

PrimaryFlightDisplay::PrimaryFlightDisplay() {
    // Initialize symbol visibility defaults
    symbol_visibility_[PFDSymbology::ATTITUDE_INDICATOR] = true;
    symbol_visibility_[PFDSymbology::AIRSPEED_TAPE] = true;
    symbol_visibility_[PFDSymbology::ALTITUDE_TAPE] = true;
    symbol_visibility_[PFDSymbology::VERTICAL_SPEED_INDICATOR] = true;
    symbol_visibility_[PFDSymbology::HEADING_INDICATOR] = true;
    symbol_visibility_[PFDSymbology::FD_COMMAND_BARS] = true;
    symbol_visibility_[PFDSymbology::FD_FLIGHT_PATH_VECTOR] = true;
    symbol_visibility_[PFDSymbology::AP_MODE_ANNUNCIATIONS] = true;
    symbol_visibility_[PFDSymbology::AP_ARMED_MODES] = true;
    symbol_visibility_[PFDSymbology::AP_ACTIVE_MODES] = true;
    symbol_visibility_[PFDSymbology::V_SPEEDS] = true;
    symbol_visibility_[PFDSymbology::SPEED_BUGS] = true;
    symbol_visibility_[PFDSymbology::SPEED_TREND_VECTOR] = true;
    symbol_visibility_[PFDSymbology::MACH_NUMBER] = true;
    symbol_visibility_[PFDSymbology::ALTITUDE_BUGS] = true;
    symbol_visibility_[PFDSymbology::ALTITUDE_TREND_VECTOR] = true;
    symbol_visibility_[PFDSymbology::BARO_SETTING] = true;
    symbol_visibility_[PFDSymbology::RADIO_ALTITUDE] = true;
    symbol_visibility_[PFDSymbology::ILS_LOCALIZER] = true;
    symbol_visibility_[PFDSymbology::ILS_GLIDESLOPE] = true;
    symbol_visibility_[PFDSymbology::FLIGHT_PATH_ANGLE] = true;
    symbol_visibility_[PFDSymbology::DRIFT_ANGLE] = true;
    symbol_visibility_[PFDSymbology::STALL_WARNING] = true;
    symbol_visibility_[PFDSymbology::OVERSPEED_WARNING] = true;
    symbol_visibility_[PFDSymbology::BANK_ANGLE_WARNING] = true;
    symbol_visibility_[PFDSymbology::PITCH_LIMIT_INDICATOR] = true;
    symbol_visibility_[PFDSymbology::AUTOPILOT_STATUS] = true;
    symbol_visibility_[PFDSymbology::FLIGHT_DIRECTOR_STATUS] = true;
    symbol_visibility_[PFDSymbology::AUTOTHROTTLE_STATUS] = true;
    
    // Clear display data
    display_data_ = {};
}

void PrimaryFlightDisplay::initialize(AutopilotFlightDirector* afd,
                                    SensorInterface* sensors,
                                    FlightEnvelopeProtection* fep,
                                    WarningSystem* warnings) {
    afd_ = afd;
    sensors_ = sensors;
    fep_ = fep;
    warnings_ = warnings;
}

void PrimaryFlightDisplay::setStallProtectionSystem(
    ap::StallProtectionSystem* stall_protection) {
    stall_protection_ = stall_protection;
}

void PrimaryFlightDisplay::setConfiguration(const PFDConfiguration& config) {
    config_ = config;
}

void PrimaryFlightDisplay::update(double dt) {
    AutopilotState cockpit_state;
    const AutopilotState* cockpit_state_ptr = nullptr;
    if (afd_) {
        cockpit_state = afd_->getCockpitState();
        cockpit_state_ptr = &cockpit_state;
    }
    updateWithCockpitState(dt, cockpit_state_ptr);
}

void PrimaryFlightDisplay::update(
    double dt, const AutopilotState& cockpit_state) {
    updateWithCockpitState(dt, &cockpit_state);
}

void PrimaryFlightDisplay::updateWithCockpitState(
    double dt, const AutopilotState* cockpit_state) {
    (void)dt;
    if (test_pattern_active_) {
        return; // Don't update data during test pattern
    }

    updateModeData(cockpit_state);
    
    // Update different data groups at their specified rates
    if (shouldUpdate(last_primary_update_ms_, config_.primary_update_rate)) {
        updatePrimaryData();
        updateRateMonitor(primary_rate_monitor_);
    }
    
    if (shouldUpdate(last_secondary_update_ms_, config_.secondary_update_rate)) {
        updateSecondaryData();
        updateRateMonitor(secondary_rate_monitor_);
    }
    
    if (shouldUpdate(last_text_update_ms_, config_.text_update_rate)) {
        updateTextAnnunciations();
        updateRateMonitor(text_rate_monitor_);
    }
    
    // Always update warnings and limits
    updateWarningsAndLimits();
    
    // Update timestamp
    display_data_.status.timestamp_ms = getCurrentTimeMs();
}

void PrimaryFlightDisplay::setSymbolVisible(PFDSymbology symbol, bool visible) {
    symbol_visibility_[symbol] = visible;
}

bool PrimaryFlightDisplay::isSymbolVisible(PFDSymbology symbol) const {
    auto it = symbol_visibility_.find(symbol);
    return it != symbol_visibility_.end() ? it->second : false;
}

void PrimaryFlightDisplay::setVSpeed(const std::string& name, uint16_t speed) {
    if (name == "V1") display_data_.v_speeds.v1 = speed;
    else if (name == "VR") display_data_.v_speeds.vr = speed;
    else if (name == "V2") display_data_.v_speeds.v2 = speed;
    else if (name == "VREF") display_data_.v_speeds.vref = speed;
    else if (name == "VMO") display_data_.v_speeds.vmo = speed;
    else if (name == "MMO") display_data_.v_speeds.mmo = speed;
}

void PrimaryFlightDisplay::clearVSpeed(const std::string& name) {
    setVSpeed(name, 0);
}

std::vector<std::string> PrimaryFlightDisplay::getActiveModeAnnunciations() const {
    std::vector<std::string> annunciations;
    
    if (display_data_.autopilot.autopilot_engaged) {
        annunciations.push_back("AP");
    }
    
    if (display_data_.autopilot.flight_director_on) {
        annunciations.push_back("FD");
    }
    
    if (display_data_.autopilot.autothrottle_armed) {
        annunciations.push_back("A/T");
    }
    
    // Lateral mode
    std::string lateral = formatMode(display_data_.autopilot.lateral_mode);
    if (!lateral.empty()) {
        annunciations.push_back(lateral);
    }
    
    // Vertical mode
    std::string vertical = formatMode(display_data_.autopilot.vertical_mode);
    if (!vertical.empty()) {
        annunciations.push_back(vertical);
    }
    
    return annunciations;
}

std::vector<std::string> PrimaryFlightDisplay::getArmedModeAnnunciations() const {
    std::vector<std::string> annunciations;
    
    // Armed lateral mode
    if (display_data_.autopilot.armed_lateral_mode != AutopilotMode::NONE) {
        std::string mode = formatMode(display_data_.autopilot.armed_lateral_mode);
        if (!mode.empty()) {
            annunciations.push_back(mode + " ARM");
        }
    }
    
    // Armed vertical mode
    if (display_data_.autopilot.armed_vertical_mode != AutopilotMode::NONE) {
        std::string mode = formatMode(display_data_.autopilot.armed_vertical_mode);
        if (!mode.empty()) {
            annunciations.push_back(mode + " ARM");
        }
    }
    
    return annunciations;
}

void PrimaryFlightDisplay::setBrightness(uint8_t brightness) {
    brightness_ = std::min(brightness, uint8_t(100));
}

void PrimaryFlightDisplay::activateTestPattern(bool active) {
    test_pattern_active_ = active;
}

bool PrimaryFlightDisplay::isDataValid() const {
    return display_data_.status.data_valid && 
           (getDataAge() < MAX_DATA_AGE_MS);
}

uint32_t PrimaryFlightDisplay::getDataAge() const {
    return getCurrentTimeMs() - display_data_.status.timestamp_ms;
}

bool PrimaryFlightDisplay::isUpdateRateCompliant() const {
    // Check if actual update rates meet configured rates
    float primary_tolerance = config_.primary_update_rate * 0.9f;
    float secondary_tolerance = config_.secondary_update_rate * 0.9f;
    float text_tolerance = config_.text_update_rate * 0.9f;
    
    return primary_rate_monitor_.current_rate_hz >= primary_tolerance &&
           secondary_rate_monitor_.current_rate_hz >= secondary_tolerance &&
           text_rate_monitor_.current_rate_hz >= text_tolerance;
}

std::string PrimaryFlightDisplay::formatAltitude(float altitude) const {
    std::stringstream ss;
    if (config_.altitude_in_meters) {
        ss << std::fixed << std::setprecision(0) << (altitude * 0.3048f) << " M";
    } else {
        ss << std::fixed << std::setprecision(0) << altitude << " FT";
    }
    return ss.str();
}

std::string PrimaryFlightDisplay::formatSpeed(float speed) const {
    std::stringstream ss;
    if (config_.speed_in_mach) {
        ss << std::fixed << std::setprecision(3) << display_data_.airspeed.mach_number;
    } else {
        ss << std::fixed << std::setprecision(0) << speed << " KT";
    }
    return ss.str();
}

std::string PrimaryFlightDisplay::formatHeading(float heading) const {
    std::stringstream ss;
    ss << std::setfill('0') << std::setw(3) << static_cast<int>(heading) << "°";
    return ss.str();
}

std::string PrimaryFlightDisplay::formatVerticalSpeed(float vs) const {
    std::stringstream ss;
    ss << std::showpos << std::fixed << std::setprecision(0) << vs << " FPM";
    return ss.str();
}

void PrimaryFlightDisplay::updatePrimaryData() {
    if (!sensors_) return;
    
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Get sensor data
    SensorData sensor_data = sensors_->getSensorData();
    
    // Update attitude
    display_data_.attitude.pitch = sensor_data.attitude.pitch;
    display_data_.attitude.roll = sensor_data.attitude.roll;
    display_data_.attitude.heading = sensor_data.attitude.yaw;
    display_data_.attitude.track = sensor_data.state.track;
    
    // Update airspeed
    display_data_.airspeed.indicated_airspeed = sensor_data.airspeed_knots;
    display_data_.airspeed.true_airspeed = sensor_data.state.ground_speed;
    display_data_.airspeed.mach_number = sensor_data.state.mach_number;
    display_data_.airspeed.angle_of_attack = sensor_data.aoa_deg;
    display_data_.airspeed.angle_of_attack_valid =
        sensor_data.aoa_valid && sensor_data.state.sensor_status.any_aoa_valid &&
        std::isfinite(sensor_data.aoa_deg);
    
    // Update altitude
    display_data_.altitude.pressure_altitude = sensor_data.altitude_ft;
    display_data_.altitude.vertical_speed = sensor_data.state.vertical_speed;
    display_data_.altitude.radio_altitude = sensor_data.state.radar_altitude;
    display_data_.altitude.baro_setting = 29.92f;
    
    // Validate data
    display_data_.status.data_valid = sensor_data.attitude_valid &&
                                     sensor_data.airspeed_valid &&
                                     sensor_data.altitude_valid &&
                                     validateAttitude() &&
                                     validateAirspeedData() &&
                                     validateAltitudeData();
}

void PrimaryFlightDisplay::updateSecondaryData() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    // Calculate trends
    display_data_.airspeed.speed_trend = calculateSpeedTrend();
    display_data_.altitude.altitude_trend = calculateAltitudeTrend();
    
    // Process navigation data
    processNavigationData();
    
    // Calculate derived values
    display_data_.attitude.flight_path_angle = std::atan2(
        display_data_.altitude.vertical_speed,
        display_data_.airspeed.true_airspeed * 101.269f // Convert knots to fpm
    ) * 57.2958f; // Convert to degrees
    
    display_data_.attitude.drift_angle = 
        display_data_.attitude.track - display_data_.attitude.heading;
}

void PrimaryFlightDisplay::updateModeData(
    const AutopilotState* cockpit_state) {
    ap::FlightDirectorCueSnapshot cue;
    const bool cue_available = afd_ && cockpit_state &&
        cockpit_state->mode_status_valid && cockpit_state->guidance_confirmed &&
        cockpit_state->flight_director_on;
    if (cue_available) {
        cue = afd_->getFlightDirectorCueSnapshot();
    }

    std::lock_guard<std::mutex> lock(data_mutex_);
    display_data_.autopilot = {};
    display_data_.autopilot.mode_status_valid = false;
    display_data_.flight_director = {};
    display_data_.bugs = {};

    if (!cockpit_state) {
        return;
    }

    display_data_.bugs.selected_speed =
        static_cast<uint16_t>(cockpit_state->selected_speed);
    display_data_.bugs.selected_altitude =
        static_cast<uint32_t>(cockpit_state->selected_altitude);
    display_data_.bugs.selected_heading =
        static_cast<uint16_t>(cockpit_state->selected_heading);
    display_data_.bugs.selected_vertical_speed =
        static_cast<int16_t>(cockpit_state->selected_vertical_speed);

    if (!cockpit_state->mode_status_valid) {
        return;
    }

    display_data_.autopilot.mode_status_valid = true;
    display_data_.autopilot.mode_status_timestamp = cockpit_state->mode_status_timestamp;
    display_data_.autopilot.autopilot_engaged = cockpit_state->engaged;
    display_data_.autopilot.flight_director_on =
        cockpit_state->flight_director_on;
    display_data_.autopilot.lateral_mode = cockpit_state->lateral_mode;
    display_data_.autopilot.vertical_mode = cockpit_state->vertical_mode;
    display_data_.autopilot.armed_lateral_mode =
        cockpit_state->armed_lateral_mode;
    display_data_.autopilot.armed_vertical_mode =
        cockpit_state->armed_vertical_mode;

    display_data_.flight_director.active_mode = cockpit_state->current_mode;
    display_data_.flight_director.mode_generation =
        cockpit_state->mode_generation;
    if (!cue_available || !cue.fresh ||
        cue.active_mode != cockpit_state->current_mode ||
        cue.mode_generation != cockpit_state->mode_generation) {
        return;
    }

    display_data_.flight_director.pitch_valid = cue.pitch_valid;
    display_data_.flight_director.roll_valid = cue.roll_valid;
    display_data_.flight_director.valid = cue.pitch_valid || cue.roll_valid;
    if (cue.pitch_valid) {
        display_data_.flight_director.pitch_command_deg =
            static_cast<float>(cue.pitch_command_deg);
    }
    if (cue.roll_valid) {
        display_data_.flight_director.roll_command_deg =
            static_cast<float>(cue.roll_command_deg);
    }
    display_data_.flight_director.guidance_timestamp_ms =
        static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
            cue.generated_at.time_since_epoch()).count());
}

void PrimaryFlightDisplay::updateTextAnnunciations() {
    // Text annunciations are generated on-demand through getter methods
    // This update ensures the underlying data is fresh
}

void PrimaryFlightDisplay::updateWarningsAndLimits() {
    if (!fep_ && !stall_protection_) return;
    
    std::lock_guard<std::mutex> lock(data_mutex_);

    display_data_.warnings.max_bank_angle = 30.0f;
    display_data_.warnings.min_pitch = -15.0f;
    display_data_.warnings.max_pitch = 30.0f;

    if (fep_) {
        display_data_.warnings.envelope_protection_active = fep_->isProtectionActive();
        const auto speed_status = fep_->getProtectionStatus(ap::LimitType::MAX_SPEED);
        display_data_.warnings.overspeed_warning = speed_status.active;
    } else {
        display_data_.warnings.envelope_protection_active = false;
        display_data_.warnings.overspeed_warning = false;
    }

    if (stall_protection_) {
        const ap::StallProtectionState stall_state = stall_protection_->getState();
        const ap::StickShakerStatus shaker_status =
            stall_protection_->getStickShakerStatus();
        display_data_.warnings.stall_warning =
            shaker_status.active ||
            ap::isStallWarningAnnunciationActive(stall_state);
    } else if (fep_) {
        const auto stall_status = fep_->getProtectionStatus(ap::LimitType::MAX_AOA);
        display_data_.warnings.stall_warning = stall_status.active;
    }

    display_data_.warnings.bank_angle_warning =
        std::abs(display_data_.attitude.roll) > 25.0f;
}

float PrimaryFlightDisplay::calculateSpeedTrend() const {
    static float last_speed = 0.0f;
    static uint32_t last_time_ms = 0;
    
    uint32_t current_time_ms = getCurrentTimeMs();
    float current_speed = display_data_.airspeed.indicated_airspeed;
    
    if (last_time_ms == 0) {
        last_speed = current_speed;
        last_time_ms = current_time_ms;
        return 0.0f;
    }
    
    float dt = (current_time_ms - last_time_ms) / 1000.0f;
    if (dt < 0.01f) return display_data_.airspeed.speed_trend;
    
    float trend = (current_speed - last_speed) / dt * 60.0f; // knots/min
    
    // Apply smoothing
    float smoothed_trend = display_data_.airspeed.speed_trend * 
                          (1.0f - SPEED_TREND_SMOOTHING_FACTOR) +
                          trend * SPEED_TREND_SMOOTHING_FACTOR;
    
    last_speed = current_speed;
    last_time_ms = current_time_ms;
    
    return smoothed_trend;
}

float PrimaryFlightDisplay::calculateAltitudeTrend() const {
    // Use vertical speed with smoothing
    static float smoothed_vs = 0.0f;
    
    smoothed_vs = smoothed_vs * (1.0f - ALTITUDE_TREND_SMOOTHING_FACTOR) +
                  display_data_.altitude.vertical_speed * ALTITUDE_TREND_SMOOTHING_FACTOR;
    
    return smoothed_vs;
}

void PrimaryFlightDisplay::processNavigationData() {
    // This would interface with navigation systems
    // For now, set defaults
    display_data_.navigation.ils_available = false;
    display_data_.navigation.localizer_deviation = 0.0f;
    display_data_.navigation.glideslope_deviation = 0.0f;
    display_data_.navigation.localizer_valid = false;
    display_data_.navigation.glideslope_valid = false;
}

std::string PrimaryFlightDisplay::formatMode(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::ALTITUDE_HOLD: return "ALT";
        case AutopilotMode::HEADING_HOLD: return "HDG";
        case AutopilotMode::APPROACH: return "APP";
        case AutopilotMode::GO_AROUND: return "GA";
        case AutopilotMode::CLIMB: return "CLB";
        case AutopilotMode::DESCENT: return "DES";
        case AutopilotMode::NAVIGATION: return "NAV";
        case AutopilotMode::VERTICAL_SPEED: return "VS";
        case AutopilotMode::FLIGHT_LEVEL_CHANGE: return "FLC";
        case AutopilotMode::VNAV: return "VNAV";
        case AutopilotMode::LNAV: return "LNAV";
        default: return "";
    }
}

std::vector<std::string> PrimaryFlightDisplay::getWarningAnnunciations() const {
    std::vector<std::string> warnings;
    
    if (display_data_.warnings.stall_warning) {
        warnings.push_back("STALL");
    }
    
    if (display_data_.warnings.overspeed_warning) {
        warnings.push_back("OVERSPEED");
    }
    
    if (display_data_.warnings.bank_angle_warning) {
        warnings.push_back("BANK ANGLE");
    }
    
    return warnings;
}

uint32_t PrimaryFlightDisplay::getCurrentTimeMs() const {
    using namespace std::chrono;
    return static_cast<uint32_t>(
        duration_cast<milliseconds>(
            steady_clock::now().time_since_epoch()
        ).count()
    );
}

void PrimaryFlightDisplay::updateRateMonitor(UpdateRateMonitor& monitor) {
    uint32_t current_time_ms = getCurrentTimeMs();
    
    if (current_time_ms - monitor.window_start_ms >= UpdateRateMonitor::WINDOW_SIZE_MS) {
        monitor.current_rate_hz = static_cast<float>(monitor.update_count) * 
                                 1000.0f / UpdateRateMonitor::WINDOW_SIZE_MS;
        monitor.update_count = 0;
        monitor.window_start_ms = current_time_ms;
    }
    
    monitor.update_count++;
}

bool PrimaryFlightDisplay::shouldUpdate(uint32_t& last_update_ms, uint8_t target_rate_hz) {
    uint32_t current_time_ms = getCurrentTimeMs();
    uint32_t update_interval_ms = 1000 / target_rate_hz;
    
    if (current_time_ms - last_update_ms >= update_interval_ms) {
        last_update_ms = current_time_ms;
        return true;
    }
    
    return false;
}

bool PrimaryFlightDisplay::validateAttitude() const {
    return display_data_.attitude.pitch >= -90.0f && 
           display_data_.attitude.pitch <= 90.0f &&
           display_data_.attitude.roll >= -180.0f && 
           display_data_.attitude.roll <= 180.0f &&
           display_data_.attitude.heading >= 0.0f && 
           display_data_.attitude.heading <= 360.0f;
}

bool PrimaryFlightDisplay::validateAirspeedData() const {
    return display_data_.airspeed.indicated_airspeed >= 0.0f &&
           display_data_.airspeed.indicated_airspeed <= 600.0f &&
           display_data_.airspeed.mach_number >= 0.0f &&
           display_data_.airspeed.mach_number <= 2.0f;
}

bool PrimaryFlightDisplay::validateAltitudeData() const {
    return display_data_.altitude.pressure_altitude >= -2000.0f &&
           display_data_.altitude.pressure_altitude <= 60000.0f &&
           std::abs(display_data_.altitude.vertical_speed) <= 10000.0f;
}

} // namespace pilot_interfaces
