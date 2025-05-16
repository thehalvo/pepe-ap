#include "flight_envelope_protection.h"
#include <algorithm>
#include <iostream>
#include <map>
#include <string>

namespace ap {

/**
 * @brief Utility class for detecting and reporting flight envelope limit violations
 * 
 * This class monitors aircraft state and detects when flight envelope limits are
 * approaching or being exceeded.
 * 
 * DAL: A (catastrophic failure condition)
 */
class LimitDetector {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     */
    explicit LimitDetector(FlightEnvelopeProtection& fep)
        : fep_(fep),
          last_warning_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Update the limit detector with current aircraft state
     * @param state Current aircraft state
     */
    void update(const AircraftState& state) {
        auto current_time = std::chrono::steady_clock::now();
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check for warnings and alerts
        std::vector<std::string> warnings;
        std::vector<std::string> alerts;
        
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                // This is an alert (exceeding hard limit)
                std::string alert = "ALERT: " + limit.name + " limit exceeded! Value: " + 
                                  std::to_string(limit.current_value) + 
                                  ", Limit: " + std::to_string(limit.hard_limit);
                alerts.push_back(alert);
                
                // Log the alert
                std::cerr << alert << std::endl;
            } else if (limit.approaching) {
                // This is a warning (approaching soft limit)
                std::string warning = "WARNING: Approaching " + limit.name + " limit. Value: " + 
                                    std::to_string(limit.current_value) + 
                                    ", Limit: " + std::to_string(limit.soft_limit);
                warnings.push_back(warning);
                
                // Log the warning (less frequently)
                auto warning_interval = std::chrono::seconds(3); // Only log warnings every 3 seconds
                if (current_time - last_warning_time_ > warning_interval) {
                    std::cerr << warning << std::endl;
                }
            }
        }
        
        // Update warning time if any warnings were logged
        if (!warnings.empty() && current_time - last_warning_time_ > std::chrono::seconds(3)) {
            last_warning_time_ = current_time;
        }
        
        // In a real implementation, these warnings and alerts would be sent to the
        // cockpit display system, aural warning system, etc.
    }
    
    /**
     * @brief Get a string representation of the current limits
     * @return String representation
     */
    std::string getLimitsStatus() const {
        std::string status;
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        for (const auto& limit : limits) {
            status += limit.name + ": " + std::to_string(limit.current_value);
            
            if (limit.exceeding) {
                status += " (EXCEEDING " + std::to_string(limit.hard_limit) + ")";
            } else if (limit.approaching) {
                status += " (Approaching " + std::to_string(limit.soft_limit) + ")";
            } else {
                status += " (OK)";
            }
            
            status += "\n";
        }
        
        return status;
    }

private:
    FlightEnvelopeProtection& fep_;
    std::chrono::steady_clock::time_point last_warning_time_;
};

/**
 * @brief Create a limit detector
 * @param fep Reference to the flight envelope protection
 * @return Unique pointer to the limit detector
 */
std::unique_ptr<LimitDetector> createLimitDetector(FlightEnvelopeProtection& fep) {
    return std::make_unique<LimitDetector>(fep);
}

} // namespace ap