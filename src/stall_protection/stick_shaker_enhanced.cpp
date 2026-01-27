#include "stall_protection.h"
#include "stick_shaker_pusher.h"
#include "certification.h"
#include "timing_validation.h"
#include <chrono>
#include <cmath>
#include <memory>

namespace ap {

// Enhanced stick shaker system with comprehensive integration and validation
class EnhancedStickShakerSystem {
public:
    // Stick shaker operational modes
    enum class ShakerMode {
        OFF,
        TEST,
        ARMED,
        ACTIVE_LOW,      // Low intensity warning
        ACTIVE_MEDIUM,   // Medium intensity warning
        ACTIVE_HIGH,     // High intensity critical warning
        FAULT            // System fault detected
    };
    
    // Integration with warning systems
    struct IntegrationStatus {
        bool fep_coordinated;
        bool warning_system_synced;
        bool aural_alert_active;
        bool visual_alert_active;
        bool tactile_feedback_active;
        std::chrono::steady_clock::time_point last_sync_time;
    };
    
    EnhancedStickShakerSystem(const AircraftConfiguration& config)
        : config_(config),
          mode_(ShakerMode::OFF),
          intensity_(0.0),
          frequency_hz_(0.0),
          amplitude_(0.0),
          pattern_index_(0),
          health_status_(StickShaker::HealthStatus::HEALTHY),
          activation_count_(0),
          total_active_time_sec_(0.0),
          margin_violations_(0),
          timing_violations_(0) {
        
        // Initialize stick shaker hardware interface
        stick_shaker_ = createStickShaker();
        
        // Run initial self-test
        auto test_result = stick_shaker_->runSelfTest();
        if (test_result != StatusCode::OK) {
            mode_ = ShakerMode::FAULT;
            health_status_ = StickShaker::HealthStatus::CRITICAL_FAILURE;
        }
        
        // Initialize integration status
        integration_status_.fep_coordinated = false;
        integration_status_.warning_system_synced = false;
        integration_status_.aural_alert_active = false;
        integration_status_.visual_alert_active = false;
        integration_status_.tactile_feedback_active = false;
        integration_status_.last_sync_time = std::chrono::steady_clock::now();
        
        // Initialize warning patterns
        initializeWarningPatterns();
    }
    
    // Main update function with enhanced validation
    StatusCode updateWithValidation(const AircraftState& state, 
                                   double aoa_margin,
                                   double filtered_aoa_margin,
                                   bool predicted_stall,
                                   double prediction_confidence,
                                   double predicted_time_to_stall) {
        
        AP_REQUIREMENT_TRACE("STALL-2.1", "Enhanced stick shaker with 5-knot margin validation");
        
        auto update_start = std::chrono::steady_clock::now();
        
        // Validate system health first
        if (mode_ == ShakerMode::FAULT) {
            return StatusCode::ERROR;
        }
        
        // Calculate stall speed and margins
        double estimated_stall_speed = calculateStallSpeed(state);
        double speed_margin = state.airspeed - estimated_stall_speed;
        
        // Determine activation based on multiple criteria
        bool should_activate = false;
        double target_intensity = 0.0;
        ShakerMode target_mode = ShakerMode::OFF;
        
        // Traditional AoA-based activation with margin enforcement
        if (filtered_aoa_margin < config_.stall_params.warning_margin_deg) {
            // Validate 5-knot margin requirement
            if (speed_margin >= 5.0) {
                should_activate = true;
                
                // Calculate intensity based on proximity to stall
                double margin_ratio = filtered_aoa_margin / config_.stall_params.warning_margin_deg;
                target_intensity = 1.0 - margin_ratio;
                
                // Determine mode based on severity
                if (filtered_aoa_margin < 0.0) {
                    target_mode = ShakerMode::ACTIVE_HIGH;
                } else if (filtered_aoa_margin < config_.stall_params.protection_margin_deg) {
                    target_mode = ShakerMode::ACTIVE_MEDIUM;
                } else {
                    target_mode = ShakerMode::ACTIVE_LOW;
                }
            } else {
                // Log margin violation
                margin_violations_++;
                std::cout << "STICK SHAKER: 5-knot margin violation - Speed margin: " 
                          << speed_margin << " knots (Violation #" << margin_violations_ << ")" << std::endl;
            }
        }
        
        // Predictive activation
        if (!should_activate && predicted_stall && prediction_confidence > 0.8) {
            // For predictive warnings, require at least 3-knot margin
            if (speed_margin >= 3.0 && predicted_time_to_stall < 5.0) {
                should_activate = true;
                
                // Gentler activation for predictive warnings
                double time_factor = 1.0 - (predicted_time_to_stall / 5.0);
                target_intensity = 0.5 * prediction_confidence * time_factor;
                target_mode = ShakerMode::ACTIVE_LOW;
            }
        }
        
        // Apply activation or deactivation
        if (should_activate && mode_ != target_mode) {
            auto activation_result = activateEnhanced(target_mode, target_intensity, state, estimated_stall_speed);
            if (activation_result != StatusCode::OK) {
                return activation_result;
            }
        } else if (!should_activate && mode_ != ShakerMode::OFF && mode_ != ShakerMode::ARMED) {
            deactivateEnhanced();
        }
        
        // Update intensity if already active
        if (should_activate && isActive()) {
            updateIntensity(target_intensity);
        }
        
        // Update hardware
        stick_shaker_->update();
        
        // Monitor health
        updateHealthStatus();
        
        // Validate timing
        auto update_end = std::chrono::steady_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(update_end - update_start);
        
        if (duration.count() > 100) {
            timing_violations_++;
            std::cout << "TIMING VIOLATION: Stick shaker update exceeded 100ms: " 
                      << duration.count() << "ms (Violation #" << timing_violations_ << ")" << std::endl;
        }
        
        return StatusCode::OK;
    }
    
    // Enhanced activation with full integration
    StatusCode activateEnhanced(ShakerMode mode, double intensity, 
                               const AircraftState& state, double stall_speed) {
        
        if (mode_ == ShakerMode::FAULT) {
            return StatusCode::ERROR;
        }
        
        // Record activation time
        if (!isActive()) {
            activation_start_ = std::chrono::steady_clock::now();
            activation_count_++;
        }
        
        mode_ = mode;
        intensity_ = std::clamp(intensity, 0.0, 1.0);
        
        // Set pattern based on mode
        switch (mode) {
            case ShakerMode::ACTIVE_LOW:
                frequency_hz_ = 20.0;  // Low frequency vibration
                amplitude_ = 0.3;
                pattern_index_ = 0;    // Continuous pattern
                break;
                
            case ShakerMode::ACTIVE_MEDIUM:
                frequency_hz_ = 30.0;  // Medium frequency
                amplitude_ = 0.6;
                pattern_index_ = 1;    // Pulsed pattern
                break;
                
            case ShakerMode::ACTIVE_HIGH:
                frequency_hz_ = 40.0;  // High frequency
                amplitude_ = 1.0;
                pattern_index_ = 2;    // Urgent pattern
                break;
                
            default:
                return StatusCode::INVALID_ARGUMENT;
        }
        
        // Apply intensity scaling
        amplitude_ *= intensity_;
        
        // Activate hardware with margin data
        auto hw_result = stick_shaker_->activate(intensity_, state.airspeed, stall_speed);
        if (hw_result != StatusCode::OK) {
            mode_ = ShakerMode::FAULT;
            return hw_result;
        }
        
        // Update integration status
        integration_status_.tactile_feedback_active = true;
        integration_status_.last_sync_time = std::chrono::steady_clock::now();
        
        // Log activation with certification data
        std::cout << "STICK SHAKER ACTIVATED: Mode=" << static_cast<int>(mode) 
                  << ", Intensity=" << intensity_ 
                  << ", Speed margin=" << (state.airspeed - stall_speed) << " knots" << std::endl;
        
        return StatusCode::OK;
    }
    
    // Enhanced deactivation
    void deactivateEnhanced() {
        if (isActive()) {
            // Update total active time
            auto now = std::chrono::steady_clock::now();
            auto active_duration = std::chrono::duration<double>(now - activation_start_).count();
            total_active_time_sec_ += active_duration;
            
            std::cout << "STICK SHAKER DEACTIVATED: Active duration=" 
                      << active_duration << " seconds" << std::endl;
        }
        
        mode_ = ShakerMode::ARMED;
        intensity_ = 0.0;
        frequency_hz_ = 0.0;
        amplitude_ = 0.0;
        
        // Deactivate hardware
        stick_shaker_->deactivate();
        
        // Update integration status
        integration_status_.tactile_feedback_active = false;
    }
    
    // Coordinate with other systems
    void coordinateWithFEP(bool fep_active, double envelope_margin) {
        integration_status_.fep_coordinated = fep_active;
        
        // If FEP is active and we're also active, ensure coordination
        if (fep_active && isActive()) {
            // Modify shaker pattern to indicate combined warning
            pattern_index_ = 3; // Combined warning pattern
            
            // Adjust intensity based on envelope margin
            if (envelope_margin < 0.1) {
                // Very close to envelope limit
                intensity_ = std::min(1.0, intensity_ * 1.2);
            }
        }
    }
    
    void syncWithWarningSystem(bool visual_active, bool aural_active) {
        integration_status_.warning_system_synced = true;
        integration_status_.visual_alert_active = visual_active;
        integration_status_.aural_alert_active = aural_active;
        integration_status_.last_sync_time = std::chrono::steady_clock::now();
        
        // Ensure stick shaker is synchronized with other warnings
        if (isActive() && !aural_active) {
            std::cout << "WARNING: Stick shaker active but aural alert not synchronized" << std::endl;
        }
    }
    
    // Get current status
    bool isActive() const {
        return mode_ == ShakerMode::ACTIVE_LOW || 
               mode_ == ShakerMode::ACTIVE_MEDIUM || 
               mode_ == ShakerMode::ACTIVE_HIGH;
    }
    
    ShakerMode getMode() const { return mode_; }
    double getIntensity() const { return intensity_; }
    
    IntegrationStatus getIntegrationStatus() const { return integration_status_; }
    
    // Get operational statistics
    struct OperationalStats {
        size_t activation_count;
        double total_active_time_sec;
        size_t margin_violations;
        size_t timing_violations;
        StickShaker::HealthStatus health_status;
    };
    
    OperationalStats getStats() const {
        OperationalStats stats;
        stats.activation_count = activation_count_;
        stats.total_active_time_sec = total_active_time_sec_;
        stats.margin_violations = margin_violations_;
        stats.timing_violations = timing_violations_;
        stats.health_status = health_status_;
        return stats;
    }

private:
    const AircraftConfiguration& config_;
    std::unique_ptr<StickShaker> stick_shaker_;
    
    // Current state
    ShakerMode mode_;
    double intensity_;
    double frequency_hz_;
    double amplitude_;
    int pattern_index_;
    
    // Health and status
    StickShaker::HealthStatus health_status_;
    IntegrationStatus integration_status_;
    
    // Timing tracking
    std::chrono::steady_clock::time_point activation_start_;
    std::atomic<size_t> activation_count_;
    std::atomic<double> total_active_time_sec_;
    
    // Violation tracking
    std::atomic<size_t> margin_violations_;
    std::atomic<size_t> timing_violations_;
    
    // Warning patterns
    struct WarningPattern {
        std::string name;
        std::vector<double> timing; // On/off timing in seconds
        bool repeat;
    };
    std::vector<WarningPattern> warning_patterns_;
    
    void initializeWarningPatterns() {
        // Pattern 0: Continuous
        warning_patterns_.push_back({"Continuous", {1.0}, true});
        
        // Pattern 1: Pulsed (0.5s on, 0.5s off)
        warning_patterns_.push_back({"Pulsed", {0.5, 0.5}, true});
        
        // Pattern 2: Urgent (0.2s on, 0.1s off)
        warning_patterns_.push_back({"Urgent", {0.2, 0.1}, true});
        
        // Pattern 3: Combined (complex pattern for FEP coordination)
        warning_patterns_.push_back({"Combined", {0.3, 0.1, 0.3, 0.1, 0.6, 0.4}, true});
    }
    
    double calculateStallSpeed(const AircraftState& state) const {
        // Simplified stall speed calculation
        // In reality, this would use detailed aerodynamic data
        
        // Base stall speed (clean configuration)
        double vs_base = config_.stall_params.base_stall_speed_knots;
        
        // Adjust for bank angle (stall speed increases with bank)
        double bank_factor = 1.0 / std::cos(state.attitude.roll * M_PI / 180.0);
        bank_factor = std::sqrt(bank_factor);
        
        // Adjust for load factor
        double load_factor = std::max(0.1, state.nz); // Prevent negative
        double load_factor_adjustment = std::sqrt(load_factor);
        
        // Calculate final stall speed
        double vs = vs_base * bank_factor * load_factor_adjustment;
        
        // Apply reasonable limits
        vs = std::clamp(vs, 50.0, 300.0);
        
        return vs;
    }
    
    void updateIntensity(double target_intensity) {
        // Smooth intensity changes to prevent jarring transitions
        const double rate_limit = 2.0; // Max change per second
        const double dt = 0.02; // Assume 50Hz update
        
        double max_change = rate_limit * dt;
        double delta = target_intensity - intensity_;
        
        if (std::abs(delta) > max_change) {
            delta = (delta > 0) ? max_change : -max_change;
        }
        
        intensity_ = std::clamp(intensity_ + delta, 0.0, 1.0);
        
        // Update hardware intensity
        if (stick_shaker_) {
            // Hardware update handled in main update
        }
    }
    
    void updateHealthStatus() {
        health_status_ = stick_shaker_->getHealthStatus();
        
        if (health_status_ != StickShaker::HealthStatus::HEALTHY) {
            if (health_status_ == StickShaker::HealthStatus::CRITICAL_FAILURE) {
                mode_ = ShakerMode::FAULT;
                std::cout << "CRITICAL: Stick shaker hardware failure detected" << std::endl;
            } else if (health_status_ == StickShaker::HealthStatus::DEGRADED) {
                std::cout << "WARNING: Stick shaker performance degraded" << std::endl;
            }
        }
    }
};

// Factory function
std::unique_ptr<EnhancedStickShakerSystem> createEnhancedStickShakerSystem(
    const AircraftConfiguration& config) {
    return std::make_unique<EnhancedStickShakerSystem>(config);
}

} // namespace ap