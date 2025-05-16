#include "flight_envelope_protection.h"
#include <cmath>
#include <iostream>
#include <chrono>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Override controller for flight envelope protection
 * 
 * Implements the logic for overriding control inputs when flight envelope limits
 * are exceeded or approaching.
 * 
 * DAL: A (catastrophic failure condition)
 */
class OverrideController {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     */
    explicit OverrideController(FlightEnvelopeProtection& fep)
        : fep_(fep),
          override_active_(false),
          last_override_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Update the override controller
     * @param state Current aircraft state
     * @param commands Current control commands
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, const ControlCommands& commands) {
        // Get the current limits
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check if any limits are exceeded
        bool any_exceeded = false;
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                any_exceeded = true;
                break;
            }
        }
        
        // Update override status
        override_active_ = any_exceeded;
        
        // If override is active, log the override event
        if (override_active_) {
            auto current_time = std::chrono::steady_clock::now();
            auto override_interval = std::chrono::seconds(2); // Only log overrides every 2 seconds
            
            if (current_time - last_override_time_ > override_interval) {
                std::cerr << "OVERRIDE ACTIVE: Flight envelope protection activated" << std::endl;
                last_override_time_ = current_time;
            }
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Apply the appropriate override action based on the current limits
     * @param original_commands Original control commands
     * @param state Current aircraft state
     * @return Modified control commands
     */
    ControlCommands applyOverride(const ControlCommands& original_commands, const AircraftState& state) {
        if (!override_active_) {
            return original_commands; // No override needed
        }
        
        // Get protected commands from the FEP
        return fep_.protectCommands(original_commands);
    }
    
    /**
     * @brief Check if override is active
     * @return true if override is active, false otherwise
     */
    bool isOverrideActive() const {
        return override_active_;
    }
    
    /**
     * @brief Get the time of the last override
     * @return Time of the last override
     */
    std::chrono::steady_clock::time_point getLastOverrideTime() const {
        return last_override_time_;
    }

private:
    FlightEnvelopeProtection& fep_;
    bool override_active_;
    std::chrono::steady_clock::time_point last_override_time_;
};

/**
 * @brief Create an override controller
 * @param fep Reference to the flight envelope protection
 * @return Unique pointer to the override controller
 */
std::unique_ptr<OverrideController> createOverrideController(FlightEnvelopeProtection& fep) {
    return std::make_unique<OverrideController>(fep);
}

} // namespace ap