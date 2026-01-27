#include "stall_protection.h"
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Stall Detector class
 * 
 * Implements advanced stall detection algorithms
 * 
 * DAL: A (catastrophic failure condition)
 */
class StallDetector {
public:
    /**
     * @brief Constructor
     */
    StallDetector()
        : stall_aoa_(15.0),
          stall_detected_(false),
          approach_to_stall_detected_(false),
          last_update_time_(std::chrono::steady_clock::now()) {
        
        // Initialize parameters for stall detection
        approach_thresholds_.push_back(0.25); // 25% margin
        approach_thresholds_.push_back(0.20); // 20% margin
        approach_thresholds_.push_back(0.15); // 15% margin
        approach_thresholds_.push_back(0.10); // 10% margin
        approach_thresholds_.push_back(0.05); // 5% margin
    }
    
    /**
     * @brief Update the stall detector with current aircraft state
     * @param state Current aircraft state
     * @return true if a stall is detected, false otherwise
     */
    bool update(const AircraftState& state) {
        auto current_time = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
        last_update_time_ = current_time;
        
        // Store previous state
        bool prev_stall_detected = stall_detected_;
        bool prev_approach_detected = approach_to_stall_detected_;
        
        // Adjust stall AoA based on flight conditions
        adjustStallAoA(state);
        
        // Check for stall conditions
        stall_detected_ = detectStall(state);
        approach_to_stall_detected_ = detectApproachToStall(state);
        
        // Log state changes
        if (stall_detected_ && !prev_stall_detected) {
            std::cerr << "STALL DETECTED" << std::endl;
        } else if (!stall_detected_ && prev_stall_detected) {
            std::cerr << "STALL CONDITION CLEARED" << std::endl;
        }
        
        if (approach_to_stall_detected_ && !prev_approach_detected) {
            std::cerr << "APPROACH TO STALL DETECTED" << std::endl;
        } else if (!approach_to_stall_detected_ && prev_approach_detected) {
            std::cerr << "APPROACH TO STALL CLEARED" << std::endl;
        }
        
        return stall_detected_;
    }
    
    /**
     * @brief Check if a stall is currently detected
     * @return true if a stall is detected, false otherwise
     */
    bool isStallDetected() const {
        return stall_detected_;
    }
    
    /**
     * @brief Check if an approach to stall is currently detected
     * @return true if approaching stall, false otherwise
     */
    bool isApproachToStallDetected() const {
        return approach_to_stall_detected_;
    }
    
    /**
     * @brief Get the current stall AoA
     * @return Stall AoA in degrees
     */
    double getStallAoA() const {
        return stall_aoa_;
    }
    
    /**
     * @brief Set the base stall AoA
     * @param aoa Base stall AoA in degrees
     */
    void setBaseStallAoA(double aoa) {
        stall_aoa_ = aoa;
    }
    
    /**
     * @brief Get stall margin as a percentage
     * @param state Current aircraft state
     * @return Stall margin as a percentage (0-100%)
     */
    double getStallMarginPercent(const AircraftState& state) const {
        double margin = stall_aoa_ - state.angle_of_attack;
        return (margin / stall_aoa_) * 100.0;
    }
    
    /**
     * @brief Get stall warning level
     * @param state Current aircraft state
     * @return Warning level (0-5, with 5 being most severe)
     */
    int getWarningLevel(const AircraftState& state) const {
        double margin_percent = getStallMarginPercent(state) / 100.0;
        
        for (size_t i = 0; i < approach_thresholds_.size(); ++i) {
            if (margin_percent <= approach_thresholds_[i]) {
                return static_cast<int>(i + 1);
            }
        }
        
        return 0; // No warning
    }

private:
    /**
     * @brief Adjust the stall AoA based on flight conditions
     * @param state Current aircraft state
     */
    void adjustStallAoA(const AircraftState& state) {
        // In a real implementation, stall AoA would be adjusted based on:
        // - Flap/slat configuration
        // - Mach number (compressibility effects)
        // - Center of gravity position
        // - Aircraft configuration (gear, speedbrakes, etc.)
        // - Icing conditions
        
        // For this simplified example, adjust based only on airspeed
        double base_aoa = 15.0; // Base stall AoA in clean configuration
        
        // Reduce stall AoA at higher speeds (compressibility effects)
        if (state.airspeed > 250.0) {
            base_aoa -= (state.airspeed - 250.0) * 0.02;
        }
        
        // Increase stall AoA at lower speeds (within reason)
        if (state.airspeed < 120.0) {
            base_aoa += (120.0 - state.airspeed) * 0.05;
        }
        
        // Limit to reasonable range
        stall_aoa_ = std::max(10.0, std::min(20.0, base_aoa));
    }
    
    /**
     * @brief Detect if the aircraft is stalled
     * @param state Current aircraft state
     * @return true if stalled, false otherwise
     */
    bool detectStall(const AircraftState& state) {
        // Primary stall indication is AoA exceeding stall AoA
        if (state.angle_of_attack >= stall_aoa_) {
            return true;
        }
        
        // Secondary indications (would be used in a real system):
        // - Sudden airspeed decrease
        // - Roll-off tendency
        // - Pitch-down tendency
        // - Buffet
        
        return false;
    }
    
    /**
     * @brief Detect if the aircraft is approaching a stall
     * @param state Current aircraft state
     * @return true if approaching stall, false otherwise
     */
    bool detectApproachToStall(const AircraftState& state) {
        // Check if AoA is within a margin of stall AoA
        double margin = stall_aoa_ - state.angle_of_attack;
        double margin_percent = (margin / stall_aoa_);
        
        // Approach to stall if within 25% of stall AoA
        if (margin_percent <= 0.25) {
            return true;
        }
        
        return false;
    }

    double stall_aoa_;                        // Current stall AoA (degrees)
    bool stall_detected_;                     // Current stall detection status
    bool approach_to_stall_detected_;         // Current approach to stall status
    std::vector<double> approach_thresholds_; // Thresholds for approach detection
    std::chrono::steady_clock::time_point last_update_time_; // Time of last update
};

/**
 * @brief Create a stall detector
 * @return Unique pointer to the stall detector
 */
std::unique_ptr<StallDetector> createStallDetector() {
    return std::make_unique<StallDetector>();
}

} // namespace ap