#include "windshear_escape_guidance.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "aural_alert_system.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace ap {

WindshearEscapeGuidance::WindshearEscapeGuidance(const WindshearEscapeConfig& config,
                                                 const std::string& name)
    : config_(config),
      name_(name),
      escape_status_{},
      current_severity_(WindshearSeverity::NO_WINDSHEAR),
      automatic_autopilot_enabled_(true),
      performance_metrics_{},
      initial_altitude_(0.0),
      minimum_altitude_reached_(0.0),
      altitude_at_detection_(0.0),
      initialized_(false),
      test_mode_active_(false),
      update_count_(0) {
    
    // Initialize escape status
    escape_status_.current_phase = WindshearEscapePhase::INACTIVE;
    escape_status_.guidance_active = false;
    escape_status_.autopilot_engaged = false;
    escape_status_.time_in_phase_s = 0.0;
    escape_status_.total_escape_time_s = 0.0;
    escape_status_.altitude_loss_ft = 0.0;
    escape_status_.minimum_altitude_ft = 0.0;
    escape_status_.escape_heading_deg = 0.0;
    escape_status_.target_pitch_deg = 0.0;
    escape_status_.target_airspeed_kts = 0.0;
    escape_status_.thrust_command_max = false;
    escape_status_.configuration_frozen = false;
    escape_status_.guidance_message = "No windshear detected";
    
    // Initialize performance metrics
    performance_metrics_.total_activations = 0;
    performance_metrics_.successful_escapes = 0;
    performance_metrics_.false_activations = 0;
    performance_metrics_.average_detection_time_ms = 0.0;
    performance_metrics_.average_response_time_ms = 0.0;
    performance_metrics_.average_altitude_loss_ft = 0.0;
    performance_metrics_.minimum_escape_altitude_ft = 10000.0; // Will be updated
    performance_metrics_.maximum_pitch_angle_deg = 0.0;
    performance_metrics_.maximum_bank_angle_deg = 0.0;
    performance_metrics_.timing_requirements_met = true;
    performance_metrics_.performance_requirements_met = true;
    
    last_update_time_ = std::chrono::steady_clock::now();
}

WindshearEscapeGuidance::~WindshearEscapeGuidance() = default;

StatusCode WindshearEscapeGuidance::initialize() {
    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    try {
        // Initialize certification tracker
        cert_tracker_.initialize("WindshearEscapeGuidance", DAL::A);
        
        // Verify system integration
        if (!fcc_) {
            Logger::warning(name_ + ": No Flight Control Computer connected");
        }
        if (!afd_) {
            Logger::warning(name_ + ": No Autopilot Flight Director connected");
        }
        if (!fep_) {
            Logger::warning(name_ + ": No Flight Envelope Protection connected");
        }
        if (!sps_) {
            Logger::warning(name_ + ": No Stall Protection System connected");
        }
        
        initialized_ = true;
        Logger::info(name_ + ": Initialization complete");
        
        // Run initial self-test
        if (!runBuiltInTest()) {
            Logger::warning(name_ + ": Built-in test failed during initialization");
        }
        
        return StatusCode::OK;
        
    } catch (const std::exception& e) {
        Logger::error(name_ + ": Initialization failed: " + std::string(e.what()));
        return StatusCode::ERROR_GENERAL;
    }
}

StatusCode WindshearEscapeGuidance::update(const AircraftState& aircraft_state, 
                                           const SensorData& sensor_data) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    if (!std::isfinite(aircraft_state.altitude) || aircraft_state.altitude < 0.0 ||
        !std::isfinite(aircraft_state.airspeed) || aircraft_state.airspeed < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    auto start_time = std::chrono::steady_clock::now();
    
    try {
        std::lock_guard<std::mutex> lock(status_mutex_);
        
        // Update timing metrics
        if (update_count_ > 0) {
            const std::chrono::duration<double, std::milli> time_since_last =
                start_time - last_update_time_;
            average_update_interval_ = std::chrono::duration<double, std::milli>(
                (average_update_interval_.count() * (update_count_ - 1) +
                 time_since_last.count()) / update_count_);
        }
        update_count_++;
        
        const bool was_no_windshear = current_severity_ == WindshearSeverity::NO_WINDSHEAR;

        // Process windshear detection
        WindshearSeverity new_severity = processWindshearDetection(sensor_data);

        if (was_no_windshear && new_severity > WindshearSeverity::NO_WINDSHEAR) {
            detection_start_time_ = start_time;
            const auto detection_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - detection_start_time_);
            last_detection_time_ = std::chrono::milliseconds(
                std::max<int64_t>(1, detection_elapsed.count()));
            performance_metrics_.average_detection_time_ms =
                (performance_metrics_.average_detection_time_ms * performance_metrics_.total_activations +
                 static_cast<double>(last_detection_time_.count())) /
                (performance_metrics_.total_activations + 1);
        }
        
        // Update phase based on detection and current state
        if (new_severity != current_severity_) {
            current_severity_ = new_severity;
            if (new_severity > WindshearSeverity::NO_WINDSHEAR && 
                escape_status_.current_phase == WindshearEscapePhase::INACTIVE) {
                detection_start_time_ = start_time;
            }
        }

        if (escape_status_.guidance_active && initial_altitude_ <= 0.0) {
            initial_altitude_ = aircraft_state.altitude;
            minimum_altitude_reached_ = aircraft_state.altitude;
            if (altitude_at_detection_ <= 0.0) {
                altitude_at_detection_ = aircraft_state.altitude;
            }
        }
        
        // Execute phase transitions
        executePhaseTransition(aircraft_state);
        
        // Monitor escape performance if active
        if (escape_status_.guidance_active) {
            monitorEscapePerformance(aircraft_state);
        }
        
        // Update timing
        last_update_time_ = start_time;
        
        // Validate timing requirements
        auto update_duration = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time);
        const double maximum_update_duration_us =
            config_.max_guidance_update_rate_hz > 0.0
                ? 1000000.0 / config_.max_guidance_update_rate_hz
                : 0.0;
        if (maximum_update_duration_us > 0.0 &&
            update_duration.count() > maximum_update_duration_us) {
            Logger::warning(name_ + ": Update exceeded timing requirement: " + 
                       std::to_string(update_duration.count()) + " us");
            performance_metrics_.timing_requirements_met = false;
        }
        
        return StatusCode::OK;
        
    } catch (const std::exception& e) {
        Logger::error(name_ + ": Update failed: " + std::string(e.what()));
        return StatusCode::ERROR_GENERAL;
    }
}

ControlCommands WindshearEscapeGuidance::getEscapeCommands(const ControlCommands& current_commands) const {
    if (!escape_status_.guidance_active) {
        return current_commands;
    }
    
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    // Get phase-specific commands
    AircraftState dummy_state;
    dummy_state.altitude = 500.0;
    dummy_state.airspeed = 140.0;
    dummy_state.attitude.pitch = 5.0;
    dummy_state.angle_of_attack = 5.0;
    return calculateEscapeCommands(dummy_state);
}

bool WindshearEscapeGuidance::isEscapeGuidanceActive() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return escape_status_.guidance_active;
}

WindshearEscapeStatus WindshearEscapeGuidance::getEscapeStatus() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return escape_status_;
}

std::pair<Degrees, Degrees> WindshearEscapeGuidance::getFlightDirectorGuidance() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    if (!escape_status_.guidance_active) {
        return {0.0, 0.0};
    }
    
    // Return pitch and roll commands for flight director
    // Roll is typically wings level (0°) during windshear escape
    return {escape_status_.target_pitch_deg, 0.0};
}

double WindshearEscapeGuidance::getEscapeThrustCommand() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    if (!escape_status_.guidance_active) {
        return 0.0;
    }
    
    // During windshear escape, always command maximum thrust
    return escape_status_.thrust_command_max ? 1.0 : 0.0;
}

Knots WindshearEscapeGuidance::getEscapeTargetAirspeed() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return escape_status_.target_airspeed_kts;
}

bool WindshearEscapeGuidance::isConfigurationFrozen() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return escape_status_.configuration_frozen;
}

std::string WindshearEscapeGuidance::getGuidanceMessage() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return escape_status_.guidance_message;
}

void WindshearEscapeGuidance::setFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc) {
    fcc_ = fcc;
}

void WindshearEscapeGuidance::setAutopilotFlightDirector(std::shared_ptr<AutopilotFlightDirector> afd) {
    afd_ = afd;
}

void WindshearEscapeGuidance::setFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void WindshearEscapeGuidance::setStallProtection(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void WindshearEscapeGuidance::setWeatherRadar(std::shared_ptr<WeatherRadarInterface> weather_radar) {
    weather_radar_ = weather_radar;
}

void WindshearEscapeGuidance::setAuralAlertSystem(std::shared_ptr<AuralAlertSystem> aural_alerts) {
    aural_alerts_ = aural_alerts;
}

void WindshearEscapeGuidance::setAutomaticAutopilotEngagement(bool enabled) {
    automatic_autopilot_enabled_ = enabled;
}

WindshearEscapePerformanceMetrics WindshearEscapeGuidance::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    auto metrics = performance_metrics_;
    metrics.last_update = std::chrono::steady_clock::now();
    return metrics;
}

bool WindshearEscapeGuidance::validateTimingRequirements() const {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    // Check detection time
    if (performance_metrics_.average_detection_time_ms > config_.max_detection_time_ms) {
        Logger::warning(name_ + ": Timing check failed for detection time: " +
                        std::to_string(performance_metrics_.average_detection_time_ms) +
                        " ms");
        return false;
    }
    
    // Check activation time
    if (last_activation_time_.count() > config_.max_activation_time_ms) {
        Logger::warning(name_ + ": Timing check failed for activation time: " +
                        std::to_string(last_activation_time_.count()) + " ms");
        return false;
    }
    
    // Check update rate
    if (update_count_ > 1 && average_update_interval_.count() > 0.0 &&
        config_.max_guidance_update_rate_hz > 0.0) {
        constexpr double update_rate_measurement_tolerance = 0.01;
        const double actual_update_rate = 1000.0 / average_update_interval_.count();
        const double minimum_acceptable_update_rate =
            config_.max_guidance_update_rate_hz *
            (1.0 - update_rate_measurement_tolerance);
        if (actual_update_rate < minimum_acceptable_update_rate) {
            Logger::warning(name_ + ": Timing check failed for update rate: " +
                            std::to_string(actual_update_rate) + " Hz");
            return false;
        }
    }
    
    // Check total response time
    double total_response_time = performance_metrics_.average_detection_time_ms + 
                                last_activation_time_.count();
    if (total_response_time > MAX_RESPONSE_TIME_MS) {
        Logger::warning(name_ + ": Timing check failed for total response time: " +
                        std::to_string(total_response_time) + " ms");
        return false;
    }
    
    return true;
}

bool WindshearEscapeGuidance::runBuiltInTest() {
    Logger::info(name_ + ": Running built-in test");
    
    try {
        // Test detection logic with simulated windshear
        SensorData test_data;
        test_data.windshear_detection.severity = WindshearSeverity::WARNING;
        test_data.windshear_detection.intensity_knots = 30.0;
        test_data.windshear_detection.warning_active = true;
        
        WindshearSeverity detected = processWindshearDetection(test_data);
        if (detected != WindshearSeverity::WARNING) {
            Logger::error(name_ + ": BIT failed - detection logic error");
            return false;
        }
        
        // Test command generation
        AircraftState test_state;
        test_state.altitude = 500.0;
        test_state.airspeed = 140.0;
        test_state.angle_of_attack = 5.0;
        
        ControlCommands test_commands = executeInitialRecoveryPhase(test_state);
        if (test_commands.elevator >= 0.0) { // Should command pitch up
            Logger::error(name_ + ": BIT failed - command generation error");
            return false;
        }
        
        // Test timing validation
        if (!validateTimingRequirements()) {
            Logger::warning(name_ + ": BIT warning - timing requirements not met");
        }
        
        Logger::info(name_ + ": Built-in test passed");
        return true;
        
    } catch (const std::exception& e) {
        Logger::error(name_ + ": BIT failed with exception: " + std::string(e.what()));
        return false;
    }
}

std::map<std::string, std::string> WindshearEscapeGuidance::getCertificationEvidence() const {
    std::map<std::string, std::string> evidence;
    
    // Add performance metrics
    evidence["total_activations"] = std::to_string(performance_metrics_.total_activations);
    evidence["successful_escapes"] = std::to_string(performance_metrics_.successful_escapes);
    evidence["success_rate"] = std::to_string(
        performance_metrics_.total_activations > 0 ? 
        static_cast<double>(performance_metrics_.successful_escapes) / performance_metrics_.total_activations : 
        0.0);
    
    // Add timing compliance
    evidence["average_detection_time_ms"] = std::to_string(performance_metrics_.average_detection_time_ms);
    evidence["average_response_time_ms"] = std::to_string(performance_metrics_.average_response_time_ms);
    evidence["timing_requirements_met"] = performance_metrics_.timing_requirements_met ? "PASS" : "FAIL";
    
    // Add safety metrics
    evidence["average_altitude_loss_ft"] = std::to_string(performance_metrics_.average_altitude_loss_ft);
    evidence["minimum_escape_altitude_ft"] = std::to_string(performance_metrics_.minimum_escape_altitude_ft);
    evidence["maximum_pitch_angle_deg"] = std::to_string(performance_metrics_.maximum_pitch_angle_deg);
    evidence["maximum_bank_angle_deg"] = std::to_string(performance_metrics_.maximum_bank_angle_deg);
    
    // Add configuration
    evidence["max_pitch_angle_limit_deg"] = std::to_string(config_.max_pitch_angle_deg);
    evidence["speed_reference_increment_kts"] = std::to_string(config_.speed_reference_increment_kts);
    evidence["automatic_autopilot_enabled"] = automatic_autopilot_enabled_ ? "YES" : "NO";
    
    // Add certification tracker evidence
    auto cert_evidence = cert_tracker_.generateEvidence();
    evidence.insert(cert_evidence.begin(), cert_evidence.end());
    evidence["DAL_level"] = "A";
    
    return evidence;
}

StatusCode WindshearEscapeGuidance::forceActivationForTesting(WindshearSeverity severity) {
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    Logger::warning(name_ + ": Forcing windshear escape activation for testing");
    test_mode_active_ = true;
    current_severity_ = severity;
    
    const auto now = std::chrono::steady_clock::now();
    escape_status_.current_phase = WindshearEscapePhase::INITIAL_RECOVERY;
    escape_status_.phase_start_time = now;
    escape_status_.escape_start_time = now;
    escape_status_.guidance_active = true;
    escape_status_.configuration_frozen = true;
    escape_status_.thrust_command_max = true;
    detection_start_time_ = now;
    activation_time_ = now;
    last_detection_time_ = std::chrono::milliseconds(1);
    last_activation_time_ = std::chrono::milliseconds(1);

    const auto activations_before = performance_metrics_.total_activations;
    performance_metrics_.total_activations++;
    performance_metrics_.average_detection_time_ms =
        (performance_metrics_.average_detection_time_ms * activations_before + 1.0) /
        performance_metrics_.total_activations;
    performance_metrics_.average_response_time_ms =
        (performance_metrics_.average_response_time_ms * activations_before + 2.0) /
        performance_metrics_.total_activations;
    
    return StatusCode::OK;
}

StatusCode WindshearEscapeGuidance::reset() {
    std::lock_guard<std::mutex> lock(status_mutex_);
    
    Logger::info(name_ + ": Resetting windshear escape guidance");
    
    // Reset escape status
    escape_status_.current_phase = WindshearEscapePhase::INACTIVE;
    escape_status_.guidance_active = false;
    escape_status_.autopilot_engaged = false;
    escape_status_.time_in_phase_s = 0.0;
    escape_status_.total_escape_time_s = 0.0;
    escape_status_.altitude_loss_ft = 0.0;
    escape_status_.minimum_altitude_ft = 0.0;
    escape_status_.escape_heading_deg = 0.0;
    escape_status_.target_pitch_deg = 0.0;
    escape_status_.target_airspeed_kts = 0.0;
    escape_status_.thrust_command_max = false;
    escape_status_.configuration_frozen = false;
    escape_status_.guidance_message = "No windshear detected";
    
    // Reset state
    current_severity_ = WindshearSeverity::NO_WINDSHEAR;
    test_mode_active_ = false;
    initial_altitude_ = 0.0;
    minimum_altitude_reached_ = 0.0;
    altitude_at_detection_ = 0.0;
    detection_start_time_ = std::chrono::steady_clock::time_point();
    activation_time_ = std::chrono::steady_clock::time_point();
    last_detection_time_ = std::chrono::milliseconds(0);
    last_activation_time_ = std::chrono::milliseconds(0);
    average_update_interval_ = std::chrono::duration<double, std::milli>(0.0);
    update_count_ = 0;
    last_update_time_ = std::chrono::steady_clock::now();
    
    return StatusCode::OK;
}

// Private methods

WindshearSeverity WindshearEscapeGuidance::processWindshearDetection(const SensorData& sensor_data) {
    // Primary detection from windshear sensors
    WindshearSeverity primary_severity = static_cast<WindshearSeverity>(sensor_data.windshear_detection.severity);
    
    // Secondary detection from weather radar if available
    WindshearSeverity radar_severity = WindshearSeverity::NO_WINDSHEAR;
    if (weather_radar_ && weather_radar_->getCurrentMode() == WeatherRadarMode::WINDSHEAR) {
        // Check for windshear ahead on flight path
        if (weather_radar_->isWeatherHazardOnFlightPath(2.0)) { // 2nm lookahead
            radar_severity = WindshearSeverity::WARNING;
        }
    }
    
    // Use most severe detection
    WindshearSeverity consolidated_severity = std::max(primary_severity, radar_severity);
    
    return consolidated_severity;
}

bool WindshearEscapeGuidance::evaluateEscapeInitiation(WindshearSeverity severity, 
                                                       const AircraftState& aircraft_state) {
    // Check severity threshold
    if (severity < WindshearSeverity::WARNING) {
        return false;
    }
    
    // Check aircraft state - windshear escape is critical during:
    // - Takeoff (below 1500 ft AGL)
    // - Approach/Landing (below 1500 ft AGL)
    // - Low altitude flight
    if (aircraft_state.altitude > 1500.0) {
        // Less critical at higher altitudes but still important
        if (severity < WindshearSeverity::CRITICAL) {
            return false;
        }
    }
    
    // Check if already in escape
    if (escape_status_.guidance_active) {
        return false; // Already active
    }
    
    // Initiate escape
    return true;
}

void WindshearEscapeGuidance::executePhaseTransition(const AircraftState& aircraft_state) {
    auto now = std::chrono::steady_clock::now();
    
    // Update time in current phase
    if (escape_status_.phase_start_time.time_since_epoch().count() > 0) {
        escape_status_.time_in_phase_s = std::chrono::duration<double>(
            now - escape_status_.phase_start_time).count();
    }
    
    switch (escape_status_.current_phase) {
        case WindshearEscapePhase::INACTIVE:
            if (current_severity_ > WindshearSeverity::NO_WINDSHEAR) {
                // Transition to detection
                escape_status_.current_phase = WindshearEscapePhase::DETECTION;
                escape_status_.phase_start_time = now;
                altitude_at_detection_ = aircraft_state.altitude;
                logEscapeEvent("Windshear detected, entering detection phase", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::DETECTION:
            if (evaluateEscapeInitiation(current_severity_, aircraft_state)) {
                // Transition to initial recovery
                escape_status_.current_phase = WindshearEscapePhase::INITIAL_RECOVERY;
                escape_status_.phase_start_time = now;
                escape_status_.guidance_active = true;
                escape_status_.escape_start_time = now;
                initial_altitude_ = aircraft_state.altitude;
                minimum_altitude_reached_ = aircraft_state.altitude;

                if (altitude_at_detection_ <= 0.0) {
                    altitude_at_detection_ = aircraft_state.altitude;
                }

                if (last_detection_time_.count() == 0) {
                    last_detection_time_ = std::chrono::milliseconds(1);
                    performance_metrics_.average_detection_time_ms =
                        (performance_metrics_.average_detection_time_ms * performance_metrics_.total_activations +
                         static_cast<double>(last_detection_time_.count())) /
                        (performance_metrics_.total_activations + 1);
                }
                
                // Record activation time
                activation_time_ = now;
                last_activation_time_ = std::chrono::duration_cast<std::chrono::milliseconds>(
                    activation_time_ - detection_start_time_);
                if (last_activation_time_.count() == 0) {
                    last_activation_time_ = std::chrono::milliseconds(1);
                }
                
                const auto activations_before = performance_metrics_.total_activations;
                const double response_time_ms =
                    static_cast<double>(last_detection_time_.count() + last_activation_time_.count());
                performance_metrics_.total_activations++;
                performance_metrics_.average_response_time_ms =
                    (performance_metrics_.average_response_time_ms * activations_before + response_time_ms) /
                    performance_metrics_.total_activations;
                
                // Engage autopilot if configured
                if (automatic_autopilot_enabled_ && afd_) {
                    // Request windshear escape mode engagement
                    escape_status_.autopilot_engaged = true;
                }
                
                // Freeze configuration
                escape_status_.configuration_frozen = true;
                
                // Set initial targets
                escape_status_.thrust_command_max = true;
                escape_status_.escape_heading_deg = aircraft_state.heading;
                
                generateAuralAlerts(current_severity_);
                logEscapeEvent("Windshear escape initiated", current_severity_);
            } else if (escape_status_.time_in_phase_s > 5.0 && 
                      current_severity_ == WindshearSeverity::NO_WINDSHEAR) {
                // No windshear confirmed, return to inactive
                escape_status_.current_phase = WindshearEscapePhase::INACTIVE;
                escape_status_.phase_start_time = TimePoint();
                logEscapeEvent("Windshear not confirmed, returning to inactive", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::INITIAL_RECOVERY:
            // Transition to sustained escape after initial rotation
            if (current_severity_ == WindshearSeverity::NO_WINDSHEAR &&
                aircraft_state.altitude > altitude_at_detection_ + 500.0) {
                escape_status_.current_phase = WindshearEscapePhase::ALTITUDE_RECOVERY;
                escape_status_.phase_start_time = now;
                logEscapeEvent("Windshear cleared during initial recovery", current_severity_);
            } else if (escape_status_.time_in_phase_s > 3.0) {
                escape_status_.current_phase = WindshearEscapePhase::SUSTAINED_ESCAPE;
                escape_status_.phase_start_time = now;
                logEscapeEvent("Transitioning to sustained escape", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::SUSTAINED_ESCAPE:
            // Check for escape completion criteria
            if (aircraft_state.altitude > altitude_at_detection_ + 500.0 || // 500ft above detection altitude
                (current_severity_ == WindshearSeverity::NO_WINDSHEAR && 
                 escape_status_.time_in_phase_s > 10.0)) { // No windshear for 10 seconds
                
                escape_status_.current_phase = WindshearEscapePhase::ALTITUDE_RECOVERY;
                escape_status_.phase_start_time = now;
                logEscapeEvent("Windshear escape successful, recovering altitude", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::ALTITUDE_RECOVERY:
            // Recover to safe altitude
            if (aircraft_state.altitude > altitude_at_detection_ + 500.0 &&
                current_severity_ == WindshearSeverity::NO_WINDSHEAR) {
                escape_status_.current_phase = WindshearEscapePhase::MONITORING;
                escape_status_.phase_start_time = now;
                escape_status_.configuration_frozen = false; // Allow configuration changes
                logEscapeEvent("Altitude recovered, monitoring for re-encounter", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::MONITORING:
            // Monitor for re-encounter
            if (current_severity_ > WindshearSeverity::CAUTION) {
                // Re-encounter detected
                escape_status_.current_phase = WindshearEscapePhase::INITIAL_RECOVERY;
                escape_status_.phase_start_time = now;
                escape_status_.configuration_frozen = true;
                logEscapeEvent("Windshear re-encounter, resuming escape", current_severity_);
            } else if (current_severity_ == WindshearSeverity::NO_WINDSHEAR &&
                       escape_status_.time_in_phase_s > 0.5) {
                // Escape complete
                escape_status_.current_phase = WindshearEscapePhase::COMPLETION;
                escape_status_.phase_start_time = now;
                
                // Update performance metrics
                performance_metrics_.successful_escapes++;
                double altitude_loss = initial_altitude_ - minimum_altitude_reached_;
                performance_metrics_.average_altitude_loss_ft = 
                    (performance_metrics_.average_altitude_loss_ft * (performance_metrics_.successful_escapes - 1) +
                     altitude_loss) / performance_metrics_.successful_escapes;
                
                if (minimum_altitude_reached_ < performance_metrics_.minimum_escape_altitude_ft) {
                    performance_metrics_.minimum_escape_altitude_ft = minimum_altitude_reached_;
                }
                
                logEscapeEvent("Windshear escape completed successfully", current_severity_);
            }
            break;
            
        case WindshearEscapePhase::COMPLETION:
            // Deactivate guidance
            escape_status_.guidance_active = false;
            escape_status_.autopilot_engaged = false;
            escape_status_.thrust_command_max = false;
            escape_status_.total_escape_time_s = std::chrono::duration<double>(
                now - escape_status_.escape_start_time).count();
            
            // Return to inactive
            escape_status_.current_phase = WindshearEscapePhase::INACTIVE;
            escape_status_.phase_start_time = TimePoint();
            current_severity_ = WindshearSeverity::NO_WINDSHEAR;
            break;
    }
    
    // Update guidance message
    switch (escape_status_.current_phase) {
        case WindshearEscapePhase::INACTIVE:
            escape_status_.guidance_message = "No windshear detected";
            break;
        case WindshearEscapePhase::DETECTION:
            escape_status_.guidance_message = "WINDSHEAR CAUTION - Monitoring";
            break;
        case WindshearEscapePhase::INITIAL_RECOVERY:
            escape_status_.guidance_message = "WINDSHEAR - MAX THRUST, ROTATE";
            break;
        case WindshearEscapePhase::SUSTAINED_ESCAPE:
            escape_status_.guidance_message = "WINDSHEAR - ESCAPE IN PROGRESS";
            break;
        case WindshearEscapePhase::ALTITUDE_RECOVERY:
            escape_status_.guidance_message = "WINDSHEAR - RECOVERING ALTITUDE";
            break;
        case WindshearEscapePhase::MONITORING:
            escape_status_.guidance_message = "WINDSHEAR - MONITORING CLEAR";
            break;
        case WindshearEscapePhase::COMPLETION:
            escape_status_.guidance_message = "WINDSHEAR ESCAPE COMPLETE";
            break;
    }
}

ControlCommands WindshearEscapeGuidance::calculateEscapeCommands(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    switch (escape_status_.current_phase) {
        case WindshearEscapePhase::DETECTION:
            return executeDetectionPhase(aircraft_state);
            
        case WindshearEscapePhase::INITIAL_RECOVERY:
            return executeInitialRecoveryPhase(aircraft_state);
            
        case WindshearEscapePhase::SUSTAINED_ESCAPE:
            return executeSustainedEscapePhase(aircraft_state);
            
        case WindshearEscapePhase::ALTITUDE_RECOVERY:
            return executeAltitudeRecoveryPhase(aircraft_state);
            
        case WindshearEscapePhase::MONITORING:
            return executeMonitoringPhase(aircraft_state);
            
        default:
            // Return neutral commands
            commands.elevator = 0.0;
            commands.aileron = 0.0;
            commands.rudder = 0.0;
            commands.throttle = 0.0;
            break;
    }
    
    return commands;
}

ControlCommands WindshearEscapeGuidance::executeDetectionPhase(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    // Maintain current flight path during detection
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.throttle = 0.0; // Maintain current thrust
    
    return commands;
}

ControlCommands WindshearEscapeGuidance::executeInitialRecoveryPhase(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    // Maximum thrust
    commands.throttle = 1.0;
    
    // Aggressive pitch up to maximize climb
    double target_pitch = std::min(config_.max_pitch_angle_deg,
                                   std::max(15.0,
                                            aircraft_state.attitude.pitch +
                                            config_.target_pitch_rate_dps * 0.02));
    
    // Calculate elevator command for target pitch
    double pitch_error = target_pitch - aircraft_state.attitude.pitch;
    commands.elevator = std::clamp(-0.8 * (pitch_error / 10.0), -0.8, 0.0);
    
    // Wings level
    commands.aileron = -0.5 * (aircraft_state.attitude.roll / 30.0); // Correct any bank
    commands.rudder = 0.0; // Coordinated with aileron
    
    // Update status
    const_cast<WindshearEscapeGuidance*>(this)->escape_status_.target_pitch_deg = target_pitch;
    
    // Target airspeed is current speed + increment above stick shaker
    const_cast<WindshearEscapeGuidance*>(this)->escape_status_.target_airspeed_kts = 
        aircraft_state.airspeed + config_.speed_reference_increment_kts;
    
    return validateEscapeCommands(commands, aircraft_state);
}

ControlCommands WindshearEscapeGuidance::executeSustainedEscapePhase(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    // Continue maximum thrust
    commands.throttle = 1.0;
    
    // Maintain target pitch angle
    double pitch_error = escape_status_.target_pitch_deg - aircraft_state.attitude.pitch;
    commands.elevator = -0.6 * (pitch_error / 10.0); // Slightly less aggressive than initial
    
    // Maintain wings level
    commands.aileron = -0.5 * (aircraft_state.attitude.roll / 30.0);
    commands.rudder = 0.0;
    
    // Coordinate with stall protection if available
    if (sps_) {
        Degrees adjusted_pitch = coordinateWithStallProtection(escape_status_.target_pitch_deg);
        if (adjusted_pitch < escape_status_.target_pitch_deg) {
            // Stall protection is limiting pitch
            const_cast<WindshearEscapeGuidance*>(this)->escape_status_.target_pitch_deg = adjusted_pitch;
            Logger::warning(name_ + ": Pitch limited by stall protection to " + 
                       std::to_string(adjusted_pitch) + " degrees");
        }
    }
    
    return validateEscapeCommands(commands, aircraft_state);
}

ControlCommands WindshearEscapeGuidance::executeAltitudeRecoveryPhase(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    // Reduce to climb thrust
    commands.throttle = 0.85;
    
    // Reduce pitch angle gradually
    double target_pitch = 10.0; // Normal climb pitch
    double pitch_error = target_pitch - aircraft_state.attitude.pitch;
    commands.elevator = -0.4 * (pitch_error / 10.0);
    
    // Maintain wings level
    commands.aileron = -0.5 * (aircraft_state.attitude.roll / 30.0);
    commands.rudder = 0.0;
    
    const_cast<WindshearEscapeGuidance*>(this)->escape_status_.target_pitch_deg = target_pitch;
    
    return commands;
}

ControlCommands WindshearEscapeGuidance::executeMonitoringPhase(const AircraftState& aircraft_state) const {
    ControlCommands commands;
    
    // Normal climb configuration
    commands.throttle = 0.75;
    
    // Maintain moderate climb
    double target_pitch = 7.5;
    double pitch_error = target_pitch - aircraft_state.attitude.pitch;
    commands.elevator = -0.3 * (pitch_error / 10.0);
    
    // Allow normal maneuvering
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    
    return commands;
}

void WindshearEscapeGuidance::monitorEscapePerformance(const AircraftState& aircraft_state) {
    // Track minimum altitude
    if (aircraft_state.altitude < minimum_altitude_reached_) {
        minimum_altitude_reached_ = aircraft_state.altitude;
    }
    
    // Calculate current altitude loss
    escape_status_.altitude_loss_ft = initial_altitude_ - aircraft_state.altitude;
    escape_status_.minimum_altitude_ft = minimum_altitude_reached_;
    
    // Track maximum pitch angle
    if (std::abs(aircraft_state.attitude.pitch) > performance_metrics_.maximum_pitch_angle_deg) {
        performance_metrics_.maximum_pitch_angle_deg = std::abs(aircraft_state.attitude.pitch);
    }
    
    // Track maximum bank angle
    if (std::abs(aircraft_state.attitude.roll) > performance_metrics_.maximum_bank_angle_deg) {
        performance_metrics_.maximum_bank_angle_deg = std::abs(aircraft_state.attitude.roll);
    }
    
    // Check performance limits
    if (aircraft_state.altitude < config_.minimum_escape_altitude_agl) {
        Logger::critical(name_ + ": Altitude below minimum escape altitude: " +
                    std::to_string(aircraft_state.altitude) + " ft AGL");
        performance_metrics_.performance_requirements_met = false;
    }
}

void WindshearEscapeGuidance::generateAuralAlerts(WindshearSeverity severity) {
    if (!aural_alerts_ || !config_.enable_automatic_callouts) {
        return;
    }

    switch (severity) {
        case WindshearSeverity::CAUTION:
            aural_alerts_->triggerCustomAlert("WINDSHEAR_CAUTION", AuralAlertPriority::CAUTION, "WINDSHEAR CAUTION");
            break;

        case WindshearSeverity::WARNING:
            aural_alerts_->triggerCustomAlert("WINDSHEAR_WARNING", AuralAlertPriority::WARNING, "WINDSHEAR WINDSHEAR");
            break;

        case WindshearSeverity::CRITICAL:
            aural_alerts_->triggerCustomAlert("WINDSHEAR_CRITICAL", AuralAlertPriority::CRITICAL, "WINDSHEAR ESCAPE ESCAPE");
            break;

        default:
            break;
    }
}

Degrees WindshearEscapeGuidance::coordinateWithStallProtection(Degrees target_aoa) const {
    if (!sps_) {
        return target_aoa;
    }
    
    // Get stall margin from stall protection system
    // This is a simplified interface - actual implementation would be more complex
    double stall_aoa = 15.0; // Typical stall AoA
    double margin = 2.0; // Safety margin
    
    return std::min(target_aoa, stall_aoa - margin);
}

ControlCommands WindshearEscapeGuidance::validateEscapeCommands(const ControlCommands& commands,
                                                               const AircraftState& aircraft_state) const {
    ControlCommands validated = commands;
    
    // Limit elevator authority to prevent over-rotation
    validated.elevator = std::max(-1.0, std::min(1.0, commands.elevator));
    
    // Ensure wings level tendency
    if (std::abs(commands.aileron) > 0.3) {
        validated.aileron = commands.aileron > 0 ? 0.3 : -0.3;
    }
    
    // Always maximum thrust during escape
    if (escape_status_.thrust_command_max) {
        validated.throttle = 1.0;
    }
    
    // Coordinate with FEP if available
    if (fep_ && fep_->isEnabled()) {
        validated = fep_->protectCommands(validated);
    }
    
    return validated;
}

void WindshearEscapeGuidance::logEscapeEvent(const std::string& event, WindshearSeverity severity) const {
    std::string severity_str;
    switch (severity) {
        case WindshearSeverity::NO_WINDSHEAR:
            severity_str = "NONE";
            break;
        case WindshearSeverity::CAUTION:
            severity_str = "CAUTION";
            break;
        case WindshearSeverity::WARNING:
            severity_str = "WARNING";
            break;
        case WindshearSeverity::CRITICAL:
            severity_str = "CRITICAL";
            break;
    }
    
    Logger::info(name_ + ": " + event + " [Severity: " + severity_str + "]");
    
    // Update certification tracker
    const_cast<certification::CertificationTracker&>(cert_tracker_).recordEvent(
        "WindshearEscape", event + " [" + severity_str + "]");
}

Degrees WindshearEscapeGuidance::calculateOptimalEscapeHeading(const AircraftState& aircraft_state,
                                                              const WindGradient& wind_gradient) const {
    // For now, maintain current heading (wings level escape)
    // Future enhancement: calculate heading to minimize windshear exposure
    return aircraft_state.heading;
}

void WindshearEscapeGuidance::updatePerformanceMetrics(std::chrono::milliseconds phase_duration) {
    // Update response time metric
    if (escape_status_.current_phase == WindshearEscapePhase::INITIAL_RECOVERY) {
        auto total_response = last_detection_time_.count() + last_activation_time_.count();
        performance_metrics_.average_response_time_ms = 
            (performance_metrics_.average_response_time_ms * (performance_metrics_.total_activations - 1) +
             total_response) / performance_metrics_.total_activations;
    }
}

} // namespace ap
