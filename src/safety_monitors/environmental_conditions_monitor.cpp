#include "environmental_conditions_monitor.h"
#include <algorithm>
#include <cmath>
#include <complex>

namespace ap {

EnvironmentalConditionsMonitor::EnvironmentalConditionsMonitor(
    const EnvironmentalMonitorConfig& config)
    : config_(config),
      last_update_time_(std::chrono::steady_clock::now()),
      last_spectrum_analysis_time_(std::chrono::steady_clock::now()),
      system_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize zone states
    for (size_t i = 0; i < zone_states_.size(); ++i) {
        auto& state = zone_states_[i];
        state.health.zone = static_cast<EnvironmentalZone>(i);
        state.health.primary_fault = EnvironmentalFault::NONE;
        state.health.severity = EnvironmentalSeverity::NORMAL;
        state.health.health_score = 1.0;
        state.health.fault_count = 0;
        state.current_data.zone = static_cast<EnvironmentalZone>(i);
        state.current_data.timestamp = std::chrono::steady_clock::now();
        state.current_data.sensor_valid = false;
    }
}

void EnvironmentalConditionsMonitor::update(
    const std::vector<EnvironmentalSensorData>& sensor_data, double dt) {
    
    auto now = std::chrono::steady_clock::now();
    
    for (const auto& data : sensor_data) {
        auto index = static_cast<size_t>(data.zone);
        if (index >= zone_states_.size()) continue;
        
        auto& state = zone_states_[index];
        if (!state.monitoring_enabled) continue;
        
        state.current_data = data;
        
        // Add to history
        state.data_history.push_back(data);
        if (state.data_history.size() > config_.trend_window_minutes * 60 * config_.monitor_frequency_hz) {
            state.data_history.pop_front();
        }
        
        // Apply filtering
        applyFiltering(state, data);
        
        // Get temperature limits for zone
        auto temp_it = config_.temp_limits.find(data.zone);
        auto temp_limits = (temp_it != config_.temp_limits.end()) ? 
                          temp_it->second : config_.temp_limits.at(EnvironmentalZone::AVIONICS_BAY);
        
        // Check various conditions
        EnvironmentalFault fault = checkTemperatureConditions(state, data, temp_limits);
        if (fault == EnvironmentalFault::NONE) {
            fault = checkHumidityConditions(state, data);
        }
        if (fault == EnvironmentalFault::NONE) {
            fault = checkVibrationConditions(state, data, data.zone);
        }
        
        // Check other conditions
        if (fault == EnvironmentalFault::NONE && data.smoke_detected) {
            fault = EnvironmentalFault::SMOKE_DETECTED;
        }
        if (fault == EnvironmentalFault::NONE && data.water_ingress_detected) {
            fault = EnvironmentalFault::WATER_INGRESS;
        }
        
        state.health.primary_fault = fault;
        if (fault != EnvironmentalFault::NONE) {
            state.health.fault_count++;
            state.health.last_fault_time = now;
            total_fault_count_++;
        }
        
        // Update trends
        state.temperature_trend.emplace_back(now, state.filtered_temperature);
        state.vibration_trend.emplace_back(now, data.vibration_total_g);
        if (state.temperature_trend.size() > 1000) {
            state.temperature_trend.pop_front();
            state.vibration_trend.pop_front();
        }
        
        // Update thermal cycling
        updateThermalCycling(state, state.filtered_temperature);
        
        // Update vibration fatigue
        updateVibrationFatigue(state, data.vibration_total_g, dt);
        
        // Store vibration data for spectrum analysis
        state.vibration_buffer[state.buffer_index] = data.vibration_total_g;
        state.buffer_index = (state.buffer_index + 1) % state.vibration_buffer.size();
        
        // Update health score and severity
        state.health.health_score = calculateHealthScore(state);
        state.health.severity = determineSeverity(state);
    }
    
    // Perform vibration spectrum analysis at lower rate
    auto spectrum_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_spectrum_analysis_time_).count();
    if (spectrum_elapsed > 1000.0 / config_.vibration_analysis_hz) {
        for (auto& state : zone_states_) {
            if (state.monitoring_enabled && state.current_data.sensor_valid) {
                analyzeVibrationSpectrum(state);
            }
        }
        last_spectrum_analysis_time_ = now;
    }
    
    last_update_time_ = now;
}

EnvironmentalHealth EnvironmentalConditionsMonitor::getZoneHealth(EnvironmentalZone zone) const {
    auto index = static_cast<size_t>(zone);
    if (index < zone_states_.size()) {
        return zone_states_[index].health;
    }
    
    EnvironmentalHealth health;
    health.zone = zone;
    health.primary_fault = EnvironmentalFault::SENSOR_FAILURE;
    health.severity = EnvironmentalSeverity::CRITICAL;
    health.health_score = 0.0;
    return health;
}

std::vector<EnvironmentalHealth> EnvironmentalConditionsMonitor::getAllZoneHealth() const {
    std::vector<EnvironmentalHealth> health_list;
    
    for (const auto& state : zone_states_) {
        if (state.monitoring_enabled) {
            health_list.push_back(state.health);
        }
    }
    
    return health_list;
}

bool EnvironmentalConditionsMonitor::hasCriticalCondition() const {
    for (const auto& state : zone_states_) {
        if (state.monitoring_enabled && 
            (state.health.severity == EnvironmentalSeverity::CRITICAL ||
             state.health.severity == EnvironmentalSeverity::EMERGENCY)) {
            return true;
        }
    }
    return false;
}

VibrationSpectrum EnvironmentalConditionsMonitor::getVibrationSpectrum(
    EnvironmentalZone zone) const {
    
    auto index = static_cast<size_t>(zone);
    if (index < zone_states_.size()) {
        return zone_states_[index].vibration_spectrum;
    }
    return VibrationSpectrum{};
}

double EnvironmentalConditionsMonitor::getThermalStressIndex(EnvironmentalZone zone) const {
    auto index = static_cast<size_t>(zone);
    if (index >= zone_states_.size()) return 0.0;
    
    const auto& state = zone_states_[index];
    
    // Calculate thermal stress based on cycling and temperature range
    double cycle_stress = std::min(1.0, state.thermal_cycle_count / 10000.0);
    
    // Temperature range stress
    double temp_range = 0.0;
    if (!state.temperature_trend.empty()) {
        auto [min_it, max_it] = std::minmax_element(
            state.temperature_trend.begin(), state.temperature_trend.end(),
            [](const auto& a, const auto& b) { return a.second < b.second; });
        temp_range = max_it->second - min_it->second;
    }
    double range_stress = std::min(1.0, temp_range / 50.0); // 50°C range = max stress
    
    return 0.7 * cycle_stress + 0.3 * range_stress;
}

double EnvironmentalConditionsMonitor::getVibrationFatigueLife(EnvironmentalZone zone) const {
    auto index = static_cast<size_t>(zone);
    if (index >= zone_states_.size()) return 0.0;
    
    const auto& state = zone_states_[index];
    
    if (state.accumulated_damage <= 0.0) {
        return 10000.0; // Default high value
    }
    
    // Estimate remaining life based on Miner's rule
    double damage_rate = state.accumulated_damage / 
        (std::chrono::duration<double, std::ratio<3600>>(
            std::chrono::steady_clock::now() - system_start_time_).count());
    
    if (damage_rate <= 0.0) {
        return 10000.0;
    }
    
    return (1.0 - state.accumulated_damage) / damage_rate;
}

bool EnvironmentalConditionsMonitor::checkDO160Compliance(
    EnvironmentalZone zone, const std::string& category) const {
    
    auto index = static_cast<size_t>(zone);
    if (index >= zone_states_.size()) return false;
    
    const auto& state = zone_states_[index];
    
    // Check compliance based on category
    // Simplified DO-160G categories
    if (category == "Temperature and Altitude") {
        auto temp_it = config_.temp_limits.find(zone);
        if (temp_it != config_.temp_limits.end()) {
            return state.filtered_temperature >= temp_it->second.min_operating &&
                   state.filtered_temperature <= temp_it->second.max_operating;
        }
    } else if (category == "Vibration") {
        auto vibe_it = config_.vibration_limits.find(zone);
        if (vibe_it != config_.vibration_limits.end()) {
            return state.current_data.vibration_total_g <= vibe_it->second;
        }
    } else if (category == "Humidity") {
        return state.current_data.relative_humidity <= config_.max_humidity_percent;
    }
    
    return true; // Default to compliant
}

std::pair<std::vector<std::pair<TimePoint, double>>,
          std::vector<std::pair<TimePoint, double>>> 
EnvironmentalConditionsMonitor::getEnvironmentalTrends(EnvironmentalZone zone) const {
    
    auto index = static_cast<size_t>(zone);
    if (index < zone_states_.size()) {
        return {
            std::vector<std::pair<TimePoint, double>>(
                zone_states_[index].temperature_trend.begin(),
                zone_states_[index].temperature_trend.end()),
            std::vector<std::pair<TimePoint, double>>(
                zone_states_[index].vibration_trend.begin(),
                zone_states_[index].vibration_trend.end())
        };
    }
    return {{}, {}};
}

void EnvironmentalConditionsMonitor::resetFaultHistory(EnvironmentalZone zone) {
    auto index = static_cast<size_t>(zone);
    if (index < zone_states_.size()) {
        auto& state = zone_states_[index];
        state.health.fault_count = 0;
        state.health.primary_fault = EnvironmentalFault::NONE;
        state.condensation_warnings = 0;
        state.accumulated_damage = 0.0;
    }
}

void EnvironmentalConditionsMonitor::setZoneMonitoringEnabled(
    EnvironmentalZone zone, bool enabled) {
    
    auto index = static_cast<size_t>(zone);
    if (index < zone_states_.size()) {
        zone_states_[index].monitoring_enabled = enabled;
    }
}

bool EnvironmentalConditionsMonitor::performBuiltInTest() {
    bool test_passed = true;
    
    // Test each zone monitoring
    for (const auto& state : zone_states_) {
        if (state.monitoring_enabled && !state.current_data.sensor_valid) {
            test_passed = false;
        }
    }
    
    if (test_passed) {
        bit_pass_count_++;
    } else {
        bit_fail_count_++;
    }
    
    return test_passed;
}

EnvironmentalFault EnvironmentalConditionsMonitor::checkTemperatureConditions(
    ZoneMonitorState& state, const EnvironmentalSensorData& data,
    const TemperatureLimits& limits) {
    
    double temp = state.filtered_temperature;
    double rate = data.temperature_rate;
    
    // Check absolute limits
    if (temp > limits.max_operating) {
        auto duration = std::chrono::steady_clock::now() - state.overtemp_start;
        if (duration > std::chrono::seconds(10)) {
            return EnvironmentalFault::OVERTEMPERATURE;
        }
    } else if (temp < limits.min_operating) {
        return EnvironmentalFault::UNDERTEMPERATURE;
    } else {
        state.overtemp_start = std::chrono::steady_clock::now();
    }
    
    // Check rate of change
    if (std::abs(rate) > limits.max_rate) {
        return EnvironmentalFault::RAPID_TEMPERATURE_CHANGE;
    }
    
    return EnvironmentalFault::NONE;
}

EnvironmentalFault EnvironmentalConditionsMonitor::checkHumidityConditions(
    ZoneMonitorState& state, const EnvironmentalSensorData& data) {
    
    if (data.relative_humidity > config_.max_humidity_percent) {
        return EnvironmentalFault::HIGH_HUMIDITY;
    }
    
    // Check condensation risk
    double temp_margin = state.filtered_temperature - data.dew_point;
    if (temp_margin < config_.condensation_margin_c) {
        state.condensation_warnings++;
        if (state.condensation_warnings > 5) {
            return EnvironmentalFault::CONDENSATION_RISK;
        }
    } else {
        state.condensation_warnings = 0;
    }
    
    return EnvironmentalFault::NONE;
}

EnvironmentalFault EnvironmentalConditionsMonitor::checkVibrationConditions(
    ZoneMonitorState& state, const EnvironmentalSensorData& data,
    EnvironmentalZone zone) {
    
    auto vibe_it = config_.vibration_limits.find(zone);
    double limit = (vibe_it != config_.vibration_limits.end()) ? 
                   vibe_it->second : 3.0; // Default 3g
    
    double total_vibe = std::sqrt(
        state.filtered_vibration_x * state.filtered_vibration_x +
        state.filtered_vibration_y * state.filtered_vibration_y +
        state.filtered_vibration_z * state.filtered_vibration_z);
    
    if (total_vibe > limit) {
        auto duration = std::chrono::steady_clock::now() - state.high_vibe_start;
        if (duration > std::chrono::seconds(5)) {
            return EnvironmentalFault::EXCESSIVE_VIBRATION;
        }
    } else {
        state.high_vibe_start = std::chrono::steady_clock::now();
    }
    
    // Check for shock
    if (data.shock_peak_g > config_.shock_limit_g) {
        return EnvironmentalFault::SHOCK_EVENT;
    }
    
    // Check for resonance in spectrum
    if (state.vibration_spectrum.harmonic_peaks.size() > 3) {
        return EnvironmentalFault::RESONANCE_DETECTED;
    }
    
    // Check noise level
    if (data.acoustic_noise_db > config_.noise_limit_db) {
        return EnvironmentalFault::HIGH_NOISE;
    }
    
    return EnvironmentalFault::NONE;
}

void EnvironmentalConditionsMonitor::analyzeVibrationSpectrum(ZoneMonitorState& state) {
    // Perform FFT on vibration data
    performFFT(state.vibration_buffer, state.vibration_spectrum);
    
    // Find dominant frequency
    auto max_it = std::max_element(
        state.vibration_spectrum.magnitudes.begin(),
        state.vibration_spectrum.magnitudes.end());
    
    if (max_it != state.vibration_spectrum.magnitudes.end()) {
        size_t index = std::distance(state.vibration_spectrum.magnitudes.begin(), max_it);
        state.current_data.dominant_frequency_hz = state.vibration_spectrum.frequencies[index];
    }
    
    // Detect harmonic peaks
    state.vibration_spectrum.harmonic_peaks.clear();
    double avg_magnitude = state.vibration_spectrum.total_energy / 
                          state.vibration_spectrum.magnitudes.size();
    
    for (size_t i = 0; i < state.vibration_spectrum.magnitudes.size(); ++i) {
        if (state.vibration_spectrum.magnitudes[i] > avg_magnitude * 3.0) {
            state.vibration_spectrum.harmonic_peaks.push_back(
                state.vibration_spectrum.frequencies[i]);
        }
    }
}

void EnvironmentalConditionsMonitor::updateThermalCycling(
    ZoneMonitorState& state, double temperature) {
    
    const double hysteresis = 2.0; // 2°C hysteresis
    
    if (state.in_heating_phase) {
        if (temperature > state.last_peak_temp + hysteresis) {
            state.last_peak_temp = temperature;
        } else if (temperature < state.last_peak_temp - hysteresis) {
            // Transition to cooling
            state.in_heating_phase = false;
            state.thermal_cycle_count++;
            thermal_stress_events_++;
        }
    } else {
        if (temperature < state.last_peak_temp - hysteresis) {
            state.last_peak_temp = temperature;
        } else if (temperature > state.last_peak_temp + hysteresis) {
            // Transition to heating
            state.in_heating_phase = true;
        }
    }
}

void EnvironmentalConditionsMonitor::updateVibrationFatigue(
    ZoneMonitorState& state, double vibration_g, double dt) {
    
    if (vibration_g < ENDURANCE_LIMIT_G) {
        return; // Below endurance limit, no fatigue
    }
    
    // Simple Miner's rule accumulation
    double stress_ratio = vibration_g / 1.0; // Normalized to 1g reference
    double cycles_per_second = state.current_data.dominant_frequency_hz;
    double cycles_in_dt = cycles_per_second * dt;
    
    // S-N curve approximation
    double cycles_to_failure = std::pow(10, 6) / std::pow(stress_ratio, FATIGUE_EXPONENT);
    
    // Accumulate damage
    state.accumulated_damage += cycles_in_dt / cycles_to_failure;
    state.vibration_cycles += static_cast<uint64_t>(cycles_in_dt);
    
    if (vibration_g > config_.vibration_fatigue_threshold) {
        vibration_events_++;
    }
}

double EnvironmentalConditionsMonitor::calculateHealthScore(const ZoneMonitorState& state) const {
    double score = 1.0;
    
    // Reduce score based on fault type
    switch (state.health.primary_fault) {
        case EnvironmentalFault::NONE:
            break;
        case EnvironmentalFault::OVERTEMPERATURE:
        case EnvironmentalFault::UNDERTEMPERATURE:
            score -= 0.4;
            break;
        case EnvironmentalFault::RAPID_TEMPERATURE_CHANGE:
            score -= 0.3;
            break;
        case EnvironmentalFault::HIGH_HUMIDITY:
        case EnvironmentalFault::CONDENSATION_RISK:
            score -= 0.3;
            break;
        case EnvironmentalFault::EXCESSIVE_VIBRATION:
            score -= 0.5;
            break;
        case EnvironmentalFault::SHOCK_EVENT:
            score -= 0.6;
            break;
        case EnvironmentalFault::SMOKE_DETECTED:
        case EnvironmentalFault::WATER_INGRESS:
            score = 0.0; // Critical
            break;
        default:
            score -= 0.2;
            break;
    }
    
    // Reduce based on thermal stress
    score -= getThermalStressIndex(state.health.zone) * 0.2;
    
    // Reduce based on vibration fatigue
    score -= std::min(0.3, state.accumulated_damage);
    
    return std::max(0.0, std::min(1.0, score));
}

EnvironmentalSeverity EnvironmentalConditionsMonitor::determineSeverity(
    const ZoneMonitorState& state) const {
    
    if (state.health.primary_fault == EnvironmentalFault::SMOKE_DETECTED ||
        state.health.primary_fault == EnvironmentalFault::WATER_INGRESS) {
        return EnvironmentalSeverity::EMERGENCY;
    }
    
    if (state.health.health_score < 0.3) {
        return EnvironmentalSeverity::CRITICAL;
    } else if (state.health.health_score < 0.5) {
        return EnvironmentalSeverity::WARNING;
    } else if (state.health.health_score < 0.7) {
        return EnvironmentalSeverity::CAUTION;
    }
    
    return EnvironmentalSeverity::NORMAL;
}

void EnvironmentalConditionsMonitor::applyFiltering(
    ZoneMonitorState& state, const EnvironmentalSensorData& data) {
    
    state.filtered_temperature = TEMP_FILTER_ALPHA * data.temperature_celsius + 
                                (1.0 - TEMP_FILTER_ALPHA) * state.filtered_temperature;
    
    state.filtered_humidity = HUMIDITY_FILTER_ALPHA * data.relative_humidity + 
                             (1.0 - HUMIDITY_FILTER_ALPHA) * state.filtered_humidity;
    
    state.filtered_vibration_x = VIBRATION_FILTER_ALPHA * data.vibration_x_g + 
                                (1.0 - VIBRATION_FILTER_ALPHA) * state.filtered_vibration_x;
    
    state.filtered_vibration_y = VIBRATION_FILTER_ALPHA * data.vibration_y_g + 
                                (1.0 - VIBRATION_FILTER_ALPHA) * state.filtered_vibration_y;
    
    state.filtered_vibration_z = VIBRATION_FILTER_ALPHA * data.vibration_z_g + 
                                (1.0 - VIBRATION_FILTER_ALPHA) * state.filtered_vibration_z;
}

void EnvironmentalConditionsMonitor::logEnvironmentalEvent(
    EnvironmentalZone zone, const std::string& event, const std::string& severity) {
    // In real implementation, log to flight data recorder and maintenance systems
}

void EnvironmentalConditionsMonitor::performFFT(
    const std::array<double, 1024>& data, VibrationSpectrum& spectrum) {
    
    // Simplified FFT implementation
    // In real implementation, use optimized FFT library
    
    const size_t N = data.size();
    const size_t bins = config_.spectrum_bins;
    
    // Initialize spectrum
    for (size_t i = 0; i < bins; ++i) {
        spectrum.frequencies[i] = i * config_.vibration_analysis_hz / (2.0 * bins);
        spectrum.magnitudes[i] = 0.0;
    }
    
    // Simple DFT for demonstration (would use FFT in production)
    for (size_t k = 0; k < bins; ++k) {
        std::complex<double> sum(0.0, 0.0);
        for (size_t n = 0; n < N; ++n) {
            double angle = -2.0 * M_PI * k * n / N;
            sum += data[n] * std::complex<double>(cos(angle), sin(angle));
        }
        spectrum.magnitudes[k] = std::abs(sum) / N;
    }
    
    // Calculate total energy
    spectrum.total_energy = 0.0;
    for (const auto& mag : spectrum.magnitudes) {
        spectrum.total_energy += mag * mag;
    }
    spectrum.total_energy = std::sqrt(spectrum.total_energy);
}

} // namespace ap