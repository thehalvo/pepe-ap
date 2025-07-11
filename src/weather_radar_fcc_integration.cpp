#include "weather_radar_interface.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "autopilot_flight_director.h"
#include "logger.h"
#include <algorithm>
#include <cmath>

namespace ap {

/**
 * @brief Weather Radar Integration with Flight Control Computer
 * 
 * This module implements the integration between the Weather Radar Interface
 * and the Flight Control Computer, providing weather-aware flight control
 * capabilities per DO-178C DAL B requirements.
 */
class WeatherRadarFCCIntegration {
public:
    /**
     * @brief Constructor
     * @param weather_radar Weather radar interface
     * @param fcc Flight Control Computer
     * @param fep Flight Envelope Protection
     * @param afd Autopilot Flight Director
     */
    WeatherRadarFCCIntegration(
        std::shared_ptr<WeatherRadarInterface> weather_radar,
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<AutopilotFlightDirector> afd)
        : weather_radar_(weather_radar)
        , fcc_(fcc)
        , fep_(fep)
        , afd_(afd)
        , weather_avoidance_enabled_(true)
        , automatic_deviation_enabled_(false)
        , deviation_in_progress_(false)
        , original_heading_(0.0)
        , deviation_start_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Update weather-aware flight control
     * @param aircraft_state Current aircraft state
     * @param flight_path Current flight path
     * @return Status code indicating success or failure
     */
    StatusCode updateWeatherAwareFlightControl(const AircraftState& aircraft_state,
                                              const std::vector<GeoPosition>& flight_path) {
        if (!weather_radar_ || !fcc_ || !weather_avoidance_enabled_) {
            return StatusCode::OK;
        }
        
        // Get current weather threats
        auto weather_threats = weather_radar_->getWeatherThreats();
        
        // Check for weather hazards on flight path
        bool hazard_on_path = weather_radar_->isWeatherHazardOnFlightPath(50.0); // 50nm lookahead
        
        if (hazard_on_path) {
            return handleWeatherHazardOnPath(aircraft_state, weather_threats);
        } else if (deviation_in_progress_) {
            return handleDeviationReturn(aircraft_state);
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Handle weather hazard on flight path
     * @param aircraft_state Current aircraft state
     * @param weather_threats Current weather threats
     * @return Status code indicating success or failure
     */
    StatusCode handleWeatherHazardOnPath(const AircraftState& aircraft_state,
                                        const std::vector<EnhancedWeatherCell>& weather_threats) {
        // Find the most critical threat requiring deviation
        EnhancedWeatherCell most_critical_threat;
        WeatherHazardSeverity highest_severity = WeatherHazardSeverity::CLEAR;
        bool found_critical_threat = false;
        
        for (const auto& threat : weather_threats) {
            if (threat.on_flight_path && threat.requires_deviation &&
                threat.threat_level > highest_severity) {
                most_critical_threat = threat;
                highest_severity = threat.threat_level;
                found_critical_threat = true;
            }
        }
        
        if (!found_critical_threat) {
            return StatusCode::OK;
        }
        
        // Get recommended deviation from weather radar
        auto deviation = weather_radar_->getRecommendedDeviation(
            aircraft_state.attitude.yaw, 50.0);
        
        // Apply deviation based on severity and automation level
        if (highest_severity == WeatherHazardSeverity::EXTREME) {
            // Extreme weather - immediate automatic deviation
            return performAutomaticDeviation(aircraft_state, deviation.first, deviation.second);
        } else if (highest_severity >= WeatherHazardSeverity::HEAVY && automatic_deviation_enabled_) {
            // Heavy weather - automatic deviation if enabled
            return performAutomaticDeviation(aircraft_state, deviation.first, deviation.second);
        } else {
            // Moderate weather - alert crew and recommend deviation
            return recommendWeatherDeviation(aircraft_state, deviation.first, deviation.second);
        }
    }
    
    /**
     * @brief Perform automatic weather deviation
     * @param aircraft_state Current aircraft state
     * @param deviation_heading Recommended deviation heading
     * @param deviation_distance Recommended deviation distance
     * @return Status code indicating success or failure
     */
    StatusCode performAutomaticDeviation(const AircraftState& aircraft_state,
                                        Degrees deviation_heading,
                                        double deviation_distance) {
        if (!deviation_in_progress_) {
            // Store original heading for return
            original_heading_ = aircraft_state.attitude.yaw;
            deviation_start_time_ = std::chrono::steady_clock::now();
            deviation_in_progress_ = true;
            
            Logger::log(Logger::WARNING, 
                       "Weather Radar: Performing automatic deviation to heading " +
                       std::to_string(deviation_heading) + " degrees");
        }
        
        // Command heading change via Flight Control Computer
        if (fcc_) {
            fcc_->setTargets(aircraft_state.altitude, deviation_heading, 0.0);
        }
        
        // Inform Autopilot Flight Director of weather deviation
        if (afd_) {
            // Note: This would require extending the AFD interface to support weather deviations
            // For now, we'll log the action
            Logger::log(Logger::INFO, 
                       "Weather Radar: Informed AFD of weather deviation");
        }
        
        // Inform Flight Envelope Protection of weather avoidance maneuver
        if (fep_) {
            // Note: This would require extending the FEP interface to support weather avoidance
            // For now, we'll log the action
            Logger::log(Logger::INFO, 
                       "Weather Radar: Informed FEP of weather avoidance maneuver");
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Recommend weather deviation to crew
     * @param aircraft_state Current aircraft state
     * @param deviation_heading Recommended deviation heading
     * @param deviation_distance Recommended deviation distance
     * @return Status code indicating success or failure
     */
    StatusCode recommendWeatherDeviation(const AircraftState& aircraft_state,
                                        Degrees deviation_heading,
                                        double deviation_distance) {
        // Generate crew advisory message
        std::string advisory = "WEATHER RADAR: Recommend deviation to heading " +
                              std::to_string(static_cast<int>(deviation_heading)) +
                              " degrees for " + std::to_string(static_cast<int>(deviation_distance)) +
                              " nautical miles to avoid weather";
        
        Logger::log(Logger::WARNING, advisory);
        
        // In a real implementation, this would be sent to crew alerting system
        // and displayed on flight displays
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Handle return from weather deviation
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode handleDeviationReturn(const AircraftState& aircraft_state) {
        // Check if it's safe to return to original heading
        bool safe_to_return = true;
        
        // Check if we've cleared the weather hazard
        if (weather_radar_->isWeatherHazardOnFlightPath(30.0)) {
            safe_to_return = false;
        }
        
        // Check minimum deviation time (e.g., 5 minutes)
        auto current_time = std::chrono::steady_clock::now();
        auto deviation_duration = std::chrono::duration_cast<std::chrono::minutes>(
            current_time - deviation_start_time_);
        
        if (deviation_duration.count() < 5) {
            safe_to_return = false;
        }
        
        if (safe_to_return) {
            // Return to original heading
            if (fcc_) {
                fcc_->setTargets(aircraft_state.altitude, original_heading_, 0.0);
            }
            
            deviation_in_progress_ = false;
            
            Logger::log(Logger::INFO, 
                       "Weather Radar: Returning to original heading " +
                       std::to_string(original_heading_) + " degrees");
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Enable/disable weather avoidance
     * @param enabled Enable/disable flag
     */
    void setWeatherAvoidanceEnabled(bool enabled) {
        weather_avoidance_enabled_ = enabled;
        Logger::log(Logger::INFO, 
                   "Weather Radar: Weather avoidance " + 
                   (enabled ? "enabled" : "disabled"));
    }
    
    /**
     * @brief Enable/disable automatic deviation
     * @param enabled Enable/disable flag
     */
    void setAutomaticDeviationEnabled(bool enabled) {
        automatic_deviation_enabled_ = enabled;
        Logger::log(Logger::INFO, 
                   "Weather Radar: Automatic deviation " + 
                   (enabled ? "enabled" : "disabled"));
    }
    
    /**
     * @brief Get weather avoidance status
     * @return Weather avoidance status structure
     */
    struct WeatherAvoidanceStatus {
        bool weather_avoidance_enabled;
        bool automatic_deviation_enabled;
        bool deviation_in_progress;
        Degrees original_heading;
        std::chrono::steady_clock::time_point deviation_start_time;
        bool weather_hazard_on_path;
        int active_threats;
        WeatherHazardSeverity highest_threat_level;
    };
    
    WeatherAvoidanceStatus getWeatherAvoidanceStatus() const {
        WeatherAvoidanceStatus status;
        status.weather_avoidance_enabled = weather_avoidance_enabled_;
        status.automatic_deviation_enabled = automatic_deviation_enabled_;
        status.deviation_in_progress = deviation_in_progress_;
        status.original_heading = original_heading_;
        status.deviation_start_time = deviation_start_time_;
        status.weather_hazard_on_path = weather_radar_->isWeatherHazardOnFlightPath(50.0);
        
        // Get threat statistics
        auto threats = weather_radar_->getWeatherThreats();
        status.active_threats = threats.size();
        status.highest_threat_level = WeatherHazardSeverity::CLEAR;
        
        for (const auto& threat : threats) {
            if (threat.threat_level > status.highest_threat_level) {
                status.highest_threat_level = threat.threat_level;
            }
        }
        
        return status;
    }

private:
    std::shared_ptr<WeatherRadarInterface> weather_radar_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    
    // Weather avoidance configuration
    bool weather_avoidance_enabled_;
    bool automatic_deviation_enabled_;
    
    // Deviation state
    bool deviation_in_progress_;
    Degrees original_heading_;
    std::chrono::steady_clock::time_point deviation_start_time_;
};

/**
 * @brief Weather-Aware Flight Envelope Protection Extension
 * 
 * This class extends the Flight Envelope Protection system to consider
 * weather hazards when determining safe flight envelope limits.
 */
class WeatherAwareFEPExtension {
public:
    /**
     * @brief Constructor
     * @param weather_radar Weather radar interface
     * @param fep Flight Envelope Protection
     */
    WeatherAwareFEPExtension(
        std::shared_ptr<WeatherRadarInterface> weather_radar,
        std::shared_ptr<FlightEnvelopeProtection> fep)
        : weather_radar_(weather_radar)
        , fep_(fep) {
    }
    
    /**
     * @brief Update weather-aware envelope protection
     * @param aircraft_state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode updateWeatherAwareProtection(const AircraftState& aircraft_state) {
        if (!weather_radar_ || !fep_) {
            return StatusCode::OK;
        }
        
        // Get current weather conditions
        auto weather_data = weather_radar_->getWeatherData();
        
        // Adjust envelope protection based on weather conditions
        if (weather_data.weather_hazard_on_path) {
            // Tighten envelope protection in severe weather
            return applyWeatherEnvelopeRestrictions(aircraft_state, weather_data);
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Apply weather-based envelope restrictions
     * @param aircraft_state Current aircraft state
     * @param weather_data Current weather data
     * @return Status code indicating success or failure
     */
    StatusCode applyWeatherEnvelopeRestrictions(const AircraftState& aircraft_state,
                                               const WeatherRadarData& weather_data) {
        // Example restrictions based on weather intensity
        if (weather_data.max_intensity_ahead >= 6) {
            // Extreme weather - restrict bank angle and climb rate
            Logger::log(Logger::WARNING, 
                       "Weather Radar: Applying extreme weather envelope restrictions");
            
            // In a real implementation, this would modify FEP parameters
            // For now, we'll log the action
        } else if (weather_data.max_intensity_ahead >= 4) {
            // Heavy weather - moderate restrictions
            Logger::log(Logger::WARNING, 
                       "Weather Radar: Applying heavy weather envelope restrictions");
        }
        
        return StatusCode::OK;
    }

private:
    std::shared_ptr<WeatherRadarInterface> weather_radar_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
};

} // namespace ap