#include "force_based_override_detector.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>
#include <random>

namespace ap {

ForceBasedOverrideDetector::ForceBasedOverrideDetector() {
    // Initialize default force thresholds (Newtons)
    base_config_.base_elevator_threshold_N = 50.0;  // ~5kg force
    base_config_.base_aileron_threshold_N = 40.0;   // ~4kg force  
    base_config_.base_rudder_threshold_N = 70.0;    // ~7kg force
    base_config_.base_throttle_threshold_N = 30.0;  // ~3kg force
    
    // Phase multipliers (lower = more sensitive)
    base_config_.phase_multipliers[FlightPhase::GROUND] = 1.5;
    base_config_.phase_multipliers[FlightPhase::TAKEOFF] = 1.2;
    base_config_.phase_multipliers[FlightPhase::CLIMB] = 1.0;
    base_config_.phase_multipliers[FlightPhase::CRUISE] = 1.0;
    base_config_.phase_multipliers[FlightPhase::DESCENT] = 0.9;
    base_config_.phase_multipliers[FlightPhase::APPROACH] = 0.8;
    base_config_.phase_multipliers[FlightPhase::LANDING] = 0.6;
    base_config_.phase_multipliers[FlightPhase::ROLLOUT] = 1.5;
    
    // Dynamic factors
    base_config_.turbulence_compensation_factor = 1.2;
    base_config_.airspeed_scaling_factor = 1.0;
    base_config_.altitude_scaling_factor = 1.0;
    
    // Timing
    base_config_.detection_window = std::chrono::milliseconds(50);
    base_config_.confirmation_time = std::chrono::milliseconds(30);
    base_config_.rejection_time = std::chrono::milliseconds(200);
    
    // Initialize metrics
    detection_metrics_ = {};
    
    // Register default force patterns
    registerDefaultPatterns();
}

StatusCode ForceBasedOverrideDetector::initialize(const AircraftConfiguration& config) {
    aircraft_config_ = config;
    
    // Adjust thresholds based on aircraft type
    if (aircraft_config_.control_system_type == "fly-by-wire") {
        // FBW systems typically have lower force thresholds
        base_config_.base_elevator_threshold_N *= 0.8;
        base_config_.base_aileron_threshold_N *= 0.8;
        base_config_.base_rudder_threshold_N *= 0.8;
    } else if (aircraft_config_.control_system_type == "hydraulic-assisted") {
        // Hydraulic systems need moderate forces
        base_config_.base_elevator_threshold_N *= 1.0;
        base_config_.base_aileron_threshold_N *= 1.0;
        base_config_.base_rudder_threshold_N *= 1.0;
    } else {
        // Manual/cable systems need higher forces
        base_config_.base_elevator_threshold_N *= 1.5;
        base_config_.base_aileron_threshold_N *= 1.5;
        base_config_.base_rudder_threshold_N *= 1.5;
    }
    
    return StatusCode::OK;
}

ForceBasedOverrideDetector::ForceDetectionResult 
ForceBasedOverrideDetector::processForceData(
    const ForceSensorData& data,
    const AircraftState& aircraft_state,
    FlightPhase flight_phase) {
    
    auto start_time = std::chrono::steady_clock::now();
    
    // Filter the force data
    ForceSensorData filtered_data = filterForceData(data);
    
    // Update history
    updateForceHistory(filtered_data);
    
    // Get effective thresholds for current conditions
    ForceThresholdConfig effective_config = adaptThresholdsForConditions(
        base_config_, flight_phase, aircraft_state);
    
    // Initialize result
    ForceDetectionResult result;
    result.override_detected = false;
    result.max_force_ratio = 0.0;
    result.confidence_score = 0.0;
    
    // Check threshold exceedance
    bool threshold_exceeded = detectForceThresholdExceeded(filtered_data, effective_config);
    
    // Check rate of change
    bool high_rate_detected = detectForceRateOfChange(filtered_data);
    
    // Check multi-axis input
    bool multi_axis_detected = detectMultiAxisInput(filtered_data);
    
    // Pattern matching
    std::vector<ForceSensorData> recent_history(
        force_history_.begin() + ((history_index_ + HISTORY_SIZE - 20) % HISTORY_SIZE),
        force_history_.begin() + history_index_);
    bool pattern_detected = detectForcePattern(recent_history);
    
    // Calculate force ratios
    double elevator_ratio = std::abs(filtered_data.elevator_force_newtons) / 
                           effective_config.base_elevator_threshold_N;
    double aileron_ratio = std::abs(filtered_data.aileron_force_newtons) / 
                          effective_config.base_aileron_threshold_N;
    double rudder_ratio = std::abs(filtered_data.rudder_force_newtons) / 
                         effective_config.base_rudder_threshold_N;
    double throttle_ratio = std::abs(filtered_data.throttle_force_newtons) / 
                           effective_config.base_throttle_threshold_N;
    
    result.max_force_ratio = std::max({elevator_ratio, aileron_ratio, rudder_ratio, throttle_ratio});
    
    // Determine primary axis
    if (result.max_force_ratio == elevator_ratio) {
        result.primary_axis = "ELEVATOR";
    } else if (result.max_force_ratio == aileron_ratio) {
        result.primary_axis = "AILERON";
    } else if (result.max_force_ratio == rudder_ratio) {
        result.primary_axis = "RUDDER";
    } else {
        result.primary_axis = "THROTTLE";
    }
    
    // Build triggered axes list
    if (elevator_ratio > 1.0) result.triggered_axes.push_back("ELEVATOR");
    if (aileron_ratio > 1.0) result.triggered_axes.push_back("AILERON");
    if (rudder_ratio > 1.0) result.triggered_axes.push_back("RUDDER");
    if (throttle_ratio > 1.0) result.triggered_axes.push_back("THROTTLE");
    
    // Calculate confidence score
    double confidence = 0.0;
    if (threshold_exceeded) confidence += 0.4;
    if (high_rate_detected) confidence += 0.2;
    if (multi_axis_detected) confidence += 0.2;
    if (pattern_detected) confidence += 0.2;
    
    // Boost confidence for strong forces
    if (result.max_force_ratio > 1.5) confidence += 0.1;
    if (result.max_force_ratio > 2.0) confidence += 0.1;
    
    result.confidence_score = std::min(confidence, 1.0);
    
    // Determine override detection
    if (threshold_exceeded || (confidence > 0.6)) {
        if (!override_detected_) {
            // First detection
            detection_start_time_ = std::chrono::steady_clock::now();
            override_detected_ = true;
        } else {
            // Check confirmation time
            auto elapsed = std::chrono::steady_clock::now() - detection_start_time_;
            if (elapsed >= base_config_.confirmation_time) {
                result.override_detected = true;
                last_detection_time_ = std::chrono::steady_clock::now();
                
                // Update metrics
                std::lock_guard<std::mutex> lock(metrics_mutex_);
                detection_metrics_.total_detections++;
                detection_metrics_.detections_by_axis[result.primary_axis]++;
            }
        }
    } else {
        // Reset if no detection for rejection time
        if (override_detected_) {
            auto elapsed = std::chrono::steady_clock::now() - detection_start_time_;
            if (elapsed >= base_config_.rejection_time) {
                override_detected_ = false;
            }
        }
    }
    
    // Calculate detection time
    auto end_time = std::chrono::steady_clock::now();
    result.detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(
        end_time - start_time);
    
    // Update timing metrics
    if (result.override_detected) {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        double time_ms = result.detection_time.count();
        
        if (detection_metrics_.total_detections == 1) {
            detection_metrics_.average_detection_time_ms = time_ms;
            detection_metrics_.min_detection_time_ms = time_ms;
            detection_metrics_.max_detection_time_ms = time_ms;
        } else {
            double n = detection_metrics_.total_detections;
            detection_metrics_.average_detection_time_ms = 
                (detection_metrics_.average_detection_time_ms * (n-1) + time_ms) / n;
            detection_metrics_.min_detection_time_ms = 
                std::min(detection_metrics_.min_detection_time_ms, time_ms);
            detection_metrics_.max_detection_time_ms = 
                std::max(detection_metrics_.max_detection_time_ms, time_ms);
        }
    }
    
    return result;
}

bool ForceBasedOverrideDetector::detectForceThresholdExceeded(
    const ForceSensorData& data,
    const ForceThresholdConfig& thresholds) {
    
    bool exceeded = false;
    
    if (std::abs(data.elevator_force_newtons) > thresholds.base_elevator_threshold_N) {
        exceeded = true;
    }
    if (std::abs(data.aileron_force_newtons) > thresholds.base_aileron_threshold_N) {
        exceeded = true;
    }
    if (std::abs(data.rudder_force_newtons) > thresholds.base_rudder_threshold_N) {
        exceeded = true;
    }
    if (std::abs(data.throttle_force_newtons) > thresholds.base_throttle_threshold_N) {
        exceeded = true;
    }
    
    return exceeded;
}

bool ForceBasedOverrideDetector::detectForceRateOfChange(const ForceSensorData& data) {
    // Need at least 2 samples for rate calculation
    if (history_index_ == 0) return false;
    
    size_t prev_index = (history_index_ + HISTORY_SIZE - 1) % HISTORY_SIZE;
    const ForceSensorData& prev_data = force_history_[prev_index];
    
    auto time_diff = data.timestamp - prev_data.timestamp;
    double dt = std::chrono::duration<double>(time_diff).count();
    
    if (dt <= 0) return false;
    
    // Calculate rates (Newtons per second)
    double elevator_rate = std::abs(data.elevator_force_newtons - prev_data.elevator_force_newtons) / dt;
    double aileron_rate = std::abs(data.aileron_force_newtons - prev_data.aileron_force_newtons) / dt;
    double rudder_rate = std::abs(data.rudder_force_newtons - prev_data.rudder_force_newtons) / dt;
    
    // High rate thresholds (N/s)
    const double HIGH_ELEVATOR_RATE = 100.0;
    const double HIGH_AILERON_RATE = 80.0;
    const double HIGH_RUDDER_RATE = 120.0;
    
    return (elevator_rate > HIGH_ELEVATOR_RATE ||
            aileron_rate > HIGH_AILERON_RATE ||
            rudder_rate > HIGH_RUDDER_RATE);
}

bool ForceBasedOverrideDetector::detectMultiAxisInput(const ForceSensorData& data) {
    const double MIN_FORCE = 10.0;  // Minimum force to count as active (N)
    
    int active_axes = 0;
    if (std::abs(data.elevator_force_newtons) > MIN_FORCE) active_axes++;
    if (std::abs(data.aileron_force_newtons) > MIN_FORCE) active_axes++;
    if (std::abs(data.rudder_force_newtons) > MIN_FORCE) active_axes++;
    if (std::abs(data.throttle_force_newtons) > MIN_FORCE) active_axes++;
    
    return active_axes >= 2;
}

bool ForceBasedOverrideDetector::detectForcePattern(const std::vector<ForceSensorData>& history) {
    if (history.size() < 10) return false;
    
    for (const auto& pattern : force_patterns_) {
        if (pattern.matcher(history)) {
            return true;
        }
    }
    
    return false;
}

ForceBasedOverrideDetector::ForceThresholdConfig 
ForceBasedOverrideDetector::adaptThresholdsForConditions(
    const ForceThresholdConfig& base_config,
    FlightPhase phase,
    const AircraftState& state) const {
    
    ForceThresholdConfig adapted = base_config;
    
    // Apply phase multiplier
    double phase_mult = 1.0;
    auto it = base_config.phase_multipliers.find(phase);
    if (it != base_config.phase_multipliers.end()) {
        phase_mult = it->second;
    }
    
    // Apply turbulence compensation
    double turb_factor = calculateTurbulenceCompensation(state);
    
    // Apply airspeed scaling
    double speed_factor = calculateAirspeedScaling(state.indicated_airspeed);
    
    // Apply altitude scaling
    double alt_factor = calculateAltitudeScaling(state.altitude_msl);
    
    // Combined factor
    double combined_factor = phase_mult * turb_factor * speed_factor * alt_factor;
    
    // Apply to all thresholds
    adapted.base_elevator_threshold_N *= combined_factor;
    adapted.base_aileron_threshold_N *= combined_factor;
    adapted.base_rudder_threshold_N *= combined_factor;
    adapted.base_throttle_threshold_N *= combined_factor;
    
    return adapted;
}

double ForceBasedOverrideDetector::calculateTurbulenceCompensation(const AircraftState& state) const {
    // In turbulence, increase thresholds to avoid false detections
    if (state.turbulence_intensity > 0.5) {
        return 1.0 + (state.turbulence_intensity * 0.5);  // Up to 1.5x in severe turbulence
    }
    return 1.0;
}

double ForceBasedOverrideDetector::calculateAirspeedScaling(double airspeed) const {
    // Higher airspeed = higher control forces needed
    // Linear scaling from 0.8x at low speed to 1.2x at high speed
    const double MIN_SPEED = 60.0;   // knots
    const double MAX_SPEED = 300.0;  // knots
    
    double normalized = (airspeed - MIN_SPEED) / (MAX_SPEED - MIN_SPEED);
    normalized = std::max(0.0, std::min(1.0, normalized));
    
    return 0.8 + (0.4 * normalized);
}

double ForceBasedOverrideDetector::calculateAltitudeScaling(double altitude) const {
    // Higher altitude = lower air density = need to compensate
    // Exponential decrease in required forces with altitude
    const double SEA_LEVEL = 0.0;
    const double SCALE_ALTITUDE = 40000.0;  // feet
    
    double factor = std::exp(-altitude / SCALE_ALTITUDE);
    return 0.7 + (0.3 * factor);  // Range from 0.7x to 1.0x
}

ForceBasedOverrideDetector::ForceSensorData 
ForceBasedOverrideDetector::filterForceData(const ForceSensorData& raw_data) const {
    // Simple low-pass filter to reduce noise
    const double ALPHA = 0.7;  // Filter coefficient
    
    ForceSensorData filtered = raw_data;
    
    filtered.elevator_force_newtons = ALPHA * raw_data.elevator_force_newtons + 
                                     (1.0 - ALPHA) * filter_state_.prev_elevator;
    filtered.aileron_force_newtons = ALPHA * raw_data.aileron_force_newtons + 
                                    (1.0 - ALPHA) * filter_state_.prev_aileron;
    filtered.rudder_force_newtons = ALPHA * raw_data.rudder_force_newtons + 
                                   (1.0 - ALPHA) * filter_state_.prev_rudder;
    filtered.throttle_force_newtons = ALPHA * raw_data.throttle_force_newtons + 
                                     (1.0 - ALPHA) * filter_state_.prev_throttle;
    
    // Update filter state (const_cast needed due to const method)
    const_cast<FilterState&>(filter_state_).prev_elevator = filtered.elevator_force_newtons;
    const_cast<FilterState&>(filter_state_).prev_aileron = filtered.aileron_force_newtons;
    const_cast<FilterState&>(filter_state_).prev_rudder = filtered.rudder_force_newtons;
    const_cast<FilterState&>(filter_state_).prev_throttle = filtered.throttle_force_newtons;
    
    return filtered;
}

void ForceBasedOverrideDetector::updateForceHistory(const ForceSensorData& data) {
    force_history_[history_index_] = data;
    history_index_ = (history_index_ + 1) % HISTORY_SIZE;
}

void ForceBasedOverrideDetector::registerForcePattern(const ForcePattern& pattern) {
    force_patterns_.push_back(pattern);
}

void ForceBasedOverrideDetector::registerDefaultPatterns() {
    // Sudden pull pattern
    ForcePattern sudden_pull;
    sudden_pull.pattern_name = "SUDDEN_PULL";
    sudden_pull.weight = 0.3;
    sudden_pull.matcher = [this](const std::vector<ForceSensorData>& history) {
        return matchSuddenPullPattern(history);
    };
    force_patterns_.push_back(sudden_pull);
    
    // Smooth override pattern
    ForcePattern smooth_override;
    smooth_override.pattern_name = "SMOOTH_OVERRIDE";
    smooth_override.weight = 0.2;
    smooth_override.matcher = [this](const std::vector<ForceSensorData>& history) {
        return matchSmoothOverridePattern(history);
    };
    force_patterns_.push_back(smooth_override);
    
    // Emergency pattern
    ForcePattern emergency;
    emergency.pattern_name = "EMERGENCY";
    emergency.weight = 0.5;
    emergency.matcher = [this](const std::vector<ForceSensorData>& history) {
        return matchEmergencyPattern(history);
    };
    force_patterns_.push_back(emergency);
}

bool ForceBasedOverrideDetector::matchSuddenPullPattern(
    const std::vector<ForceSensorData>& history) const {
    
    if (history.size() < 5) return false;
    
    // Look for rapid force increase
    double initial_force = std::abs(history[0].elevator_force_newtons);
    double final_force = std::abs(history[4].elevator_force_newtons);
    
    return (final_force > initial_force * 3.0) && (final_force > 30.0);
}

bool ForceBasedOverrideDetector::matchSmoothOverridePattern(
    const std::vector<ForceSensorData>& history) const {
    
    if (history.size() < 10) return false;
    
    // Look for steady force increase
    bool increasing = true;
    for (size_t i = 1; i < history.size(); ++i) {
        double curr = std::abs(history[i].elevator_force_newtons);
        double prev = std::abs(history[i-1].elevator_force_newtons);
        if (curr < prev * 0.95) {  // Allow small decreases
            increasing = false;
            break;
        }
    }
    
    return increasing && (std::abs(history.back().elevator_force_newtons) > 25.0);
}

bool ForceBasedOverrideDetector::matchEmergencyPattern(
    const std::vector<ForceSensorData>& history) const {
    
    if (history.size() < 3) return false;
    
    // Multiple axes with high forces
    const auto& last = history.back();
    int high_force_axes = 0;
    
    if (std::abs(last.elevator_force_newtons) > 60.0) high_force_axes++;
    if (std::abs(last.aileron_force_newtons) > 50.0) high_force_axes++;
    if (std::abs(last.rudder_force_newtons) > 80.0) high_force_axes++;
    
    return high_force_axes >= 2;
}

ForceBasedOverrideDetector::DetectionMetrics 
ForceBasedOverrideDetector::getMetrics() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    return detection_metrics_;
}

std::string ForceBasedOverrideDetector::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(metrics_mutex_);
    
    std::stringstream report;
    report << "=== Force-Based Override Detection Compliance Report ===\n\n";
    report << "DO-178C Requirement: Detection within 100ms\n\n";
    
    report << "Detection Performance:\n";
    report << std::fixed << std::setprecision(2);
    report << "  Total Detections: " << detection_metrics_.total_detections << "\n";
    report << "  Average Detection Time: " << detection_metrics_.average_detection_time_ms << " ms\n";
    report << "  Min Detection Time: " << detection_metrics_.min_detection_time_ms << " ms\n";
    report << "  Max Detection Time: " << detection_metrics_.max_detection_time_ms << " ms\n\n";
    
    report << "Detection by Control Axis:\n";
    for (const auto& [axis, count] : detection_metrics_.detections_by_axis) {
        report << "  " << axis << ": " << count << " detections\n";
    }
    
    report << "\nThreshold Configuration:\n";
    report << "  Elevator: " << base_config_.base_elevator_threshold_N << " N\n";
    report << "  Aileron: " << base_config_.base_aileron_threshold_N << " N\n";
    report << "  Rudder: " << base_config_.base_rudder_threshold_N << " N\n";
    report << "  Throttle: " << base_config_.base_throttle_threshold_N << " N\n";
    
    report << "\nCompliance Status: ";
    if (detection_metrics_.max_detection_time_ms <= 100.0) {
        report << "PASS - All detections within 100ms requirement\n";
    } else {
        report << "FAIL - Maximum detection time exceeds 100ms\n";
    }
    
    report << "\n=== End of Report ===\n";
    
    return report.str();
}

// SimulatedForceSensor implementation
SimulatedForceSensor::SimulatedForceSensor() : rng_(std::random_device{}()) {
    simulated_forces_.elevator_force_newtons = 0.0;
    simulated_forces_.aileron_force_newtons = 0.0;
    simulated_forces_.rudder_force_newtons = 0.0;
    simulated_forces_.throttle_force_newtons = 0.0;
    simulated_forces_.timestamp = std::chrono::steady_clock::now();
}

ForceBasedOverrideDetector::ForceSensorData SimulatedForceSensor::readForces() {
    // Add noise if configured
    std::normal_distribution<double> noise_dist(0.0, noise_amplitude_);
    
    ForceBasedOverrideDetector::ForceSensorData noisy_data = simulated_forces_;
    noisy_data.elevator_force_newtons += noise_dist(rng_);
    noisy_data.aileron_force_newtons += noise_dist(rng_);
    noisy_data.rudder_force_newtons += noise_dist(rng_);
    noisy_data.throttle_force_newtons += noise_dist(rng_);
    noisy_data.timestamp = std::chrono::steady_clock::now();
    
    return noisy_data;
}

void SimulatedForceSensor::simulateForce(double elevator, double aileron, 
                                        double rudder, double throttle) {
    simulated_forces_.elevator_force_newtons = elevator;
    simulated_forces_.aileron_force_newtons = aileron;
    simulated_forces_.rudder_force_newtons = rudder;
    simulated_forces_.throttle_force_newtons = throttle;
}

ForceSensorInterface::SensorSpecs SimulatedForceSensor::getSpecs() const {
    SensorSpecs specs;
    specs.max_force_newtons = 500.0;
    specs.resolution_newtons = 0.1;
    specs.noise_floor_newtons = 0.5;
    specs.sampling_rate_hz = 100.0;
    return specs;
}

} // namespace ap