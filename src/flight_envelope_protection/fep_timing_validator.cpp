#include "flight_envelope_protection.h"
#include "certification.h"
#include <chrono>
#include <deque>
#include <numeric>
#include <iomanip>

namespace ap {

// FEP Timing Validator - ensures DO-178C Section 4.2 200ms requirement compliance
class FEPTimingValidator : public StandardFEP {
public:
    FEPTimingValidator(const AircraftConfiguration& config, WarningSystem* warning_system)
        : StandardFEP(config, warning_system),
          timing_samples_count_(0),
          timing_violations_count_(0),
          max_response_time_ever_ms_(0.0),
          cumulative_response_time_ms_(0.0) {
        
        // Pre-allocate timing history
        timing_history_.reserve(TIMING_HISTORY_SIZE);
        
        // Initialize real-time performance counters
        last_timing_report_ = std::chrono::steady_clock::now();
    }
    
    // Override protectCommands to add comprehensive timing validation
    ControlCommands protectCommands(const ControlCommands& commands) override {
        AP_REQUIREMENT_TRACE("FEP-4.2", "200ms intervention timing requirement validation");
        
        // High-precision timing start
        auto intervention_start = std::chrono::high_resolution_clock::now();
        
        // Call base implementation
        ControlCommands protected_commands = StandardFEP::protectCommands(commands);
        
        // High-precision timing end
        auto intervention_end = std::chrono::high_resolution_clock::now();
        
        // Calculate intervention duration
        auto duration_us = std::chrono::duration_cast<std::chrono::microseconds>(
            intervention_end - intervention_start);
        double duration_ms = duration_us.count() / 1000.0;
        
        // Validate timing requirement
        validateInterventionTiming(duration_ms, commands, protected_commands);
        
        // Periodic timing report
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(
                now - last_timing_report_).count() >= TIMING_REPORT_INTERVAL_SEC) {
            generateTimingReport();
            last_timing_report_ = now;
        }
        
        return protected_commands;
    }
    
    // Get comprehensive timing statistics
    struct TimingStatistics {
        size_t total_samples;
        size_t violations_count;
        double violation_rate_percent;
        double average_response_ms;
        double max_response_ms;
        double min_response_ms;
        double std_deviation_ms;
        double percentile_95_ms;
        double percentile_99_ms;
        bool meets_certification_requirement;
    };
    
    TimingStatistics getTimingStatistics() const {
        std::lock_guard<std::mutex> lock(timing_mutex_);
        
        TimingStatistics stats = {};
        stats.total_samples = timing_samples_count_;
        stats.violations_count = timing_violations_count_;
        
        if (timing_samples_count_ > 0) {
            stats.violation_rate_percent = 
                (100.0 * timing_violations_count_) / timing_samples_count_;
            stats.average_response_ms = 
                cumulative_response_time_ms_ / timing_samples_count_;
            stats.max_response_ms = max_response_time_ever_ms_;
            
            if (!timing_history_.empty()) {
                // Calculate min
                stats.min_response_ms = *std::min_element(
                    timing_history_.begin(), timing_history_.end());
                
                // Calculate standard deviation
                double variance = 0.0;
                for (double sample : timing_history_) {
                    variance += std::pow(sample - stats.average_response_ms, 2);
                }
                variance /= timing_history_.size();
                stats.std_deviation_ms = std::sqrt(variance);
                
                // Calculate percentiles
                std::vector<double> sorted_history = timing_history_;
                std::sort(sorted_history.begin(), sorted_history.end());
                
                size_t idx_95 = static_cast<size_t>(0.95 * sorted_history.size());
                size_t idx_99 = static_cast<size_t>(0.99 * sorted_history.size());
                
                stats.percentile_95_ms = sorted_history[idx_95];
                stats.percentile_99_ms = sorted_history[idx_99];
            }
        }
        
        // Certification requirement: ALL interventions must be ≤ 200ms
        stats.meets_certification_requirement = 
            (stats.violations_count == 0) && (stats.max_response_ms <= 200.0);
        
        return stats;
    }
    
    // Reset timing statistics
    void resetTimingStatistics() {
        std::lock_guard<std::mutex> lock(timing_mutex_);
        timing_samples_count_ = 0;
        timing_violations_count_ = 0;
        max_response_time_ever_ms_ = 0.0;
        cumulative_response_time_ms_ = 0.0;
        timing_history_.clear();
    }

private:
    static constexpr size_t TIMING_HISTORY_SIZE = 1000;
    static constexpr int TIMING_REPORT_INTERVAL_SEC = 60;
    static constexpr double TIMING_WARNING_THRESHOLD_MS = 150.0; // Warn at 75% of limit
    
    // Timing statistics
    mutable std::mutex timing_mutex_;
    std::atomic<size_t> timing_samples_count_;
    std::atomic<size_t> timing_violations_count_;
    std::atomic<double> max_response_time_ever_ms_;
    std::atomic<double> cumulative_response_time_ms_;
    std::deque<double> timing_history_;
    std::chrono::steady_clock::time_point last_timing_report_;
    
    void validateInterventionTiming(double duration_ms, 
                                   const ControlCommands& original,
                                   const ControlCommands& protected_cmd) {
        std::lock_guard<std::mutex> lock(timing_mutex_);
        
        // Update statistics
        timing_samples_count_++;
        cumulative_response_time_ms_ = cumulative_response_time_ms_ + duration_ms;
        
        if (duration_ms > max_response_time_ever_ms_) {
            max_response_time_ever_ms_ = duration_ms;
        }
        
        // Add to history
        timing_history_.push_back(duration_ms);
        if (timing_history_.size() > TIMING_HISTORY_SIZE) {
            timing_history_.pop_front();
        }
        
        // Check for violation
        if (duration_ms > 200.0) {
            timing_violations_count_++;
            
            // Critical certification violation
            std::cout << "CRITICAL CERTIFICATION VIOLATION: FEP intervention timing " 
                      << std::fixed << std::setprecision(2) << duration_ms 
                      << "ms exceeds 200ms requirement (DO-178C Section 4.2)" << std::endl;
            std::cout << "  Violation #" << timing_violations_count_ 
                      << " out of " << timing_samples_count_ << " samples" << std::endl;
            
            // Log intervention details
            bool protection_applied = isProtectionApplied(original, protected_cmd);
            if (protection_applied) {
                std::cout << "  Protection was applied during this violation" << std::endl;
            }
        } else if (duration_ms > TIMING_WARNING_THRESHOLD_MS) {
            // Warning threshold
            std::cout << "WARNING: FEP intervention timing " 
                      << std::fixed << std::setprecision(2) << duration_ms 
                      << "ms approaching 200ms limit" << std::endl;
        }
    }
    
    void generateTimingReport() {
        TimingStatistics stats = getTimingStatistics();
        
        std::cout << "\n=== FEP Timing Performance Report ===" << std::endl;
        std::cout << "Total samples: " << stats.total_samples << std::endl;
        std::cout << "Timing violations: " << stats.violations_count 
                  << " (" << std::fixed << std::setprecision(2) 
                  << stats.violation_rate_percent << "%)" << std::endl;
        std::cout << "Response times (ms):" << std::endl;
        std::cout << "  Average: " << stats.average_response_ms << std::endl;
        std::cout << "  Maximum: " << stats.max_response_ms << std::endl;
        std::cout << "  Minimum: " << stats.min_response_ms << std::endl;
        std::cout << "  Std Dev: " << stats.std_deviation_ms << std::endl;
        std::cout << "  95th percentile: " << stats.percentile_95_ms << std::endl;
        std::cout << "  99th percentile: " << stats.percentile_99_ms << std::endl;
        std::cout << "DO-178C Certification Status: " 
                  << (stats.meets_certification_requirement ? "COMPLIANT" : "NON-COMPLIANT") 
                  << std::endl;
        std::cout << "===================================\n" << std::endl;
    }
};

// Enhanced VMO Prevention with explicit 5-knot margin validation
class VMOPreventionValidator : public FEPTimingValidator {
public:
    VMOPreventionValidator(const AircraftConfiguration& config, WarningSystem* warning_system)
        : FEPTimingValidator(config, warning_system) {
        
        // Ensure VMO margin is set to 5 knots as per requirement
        if (std::abs(config.envelope_limits.vmo_overspeed_margin_knots - 5.0) > 0.01) {
            std::cout << "WARNING: VMO margin not set to 5 knots. Adjusting to meet requirement." 
                      << std::endl;
            setVMOOverspeedMargin(5.0);
        }
    }
    
    // Override to add explicit VMO-5 validation
    ControlCommands protectCommands(const ControlCommands& commands) override {
        AP_REQUIREMENT_TRACE("FEP-4.2", "5 knots below VMO trigger for overspeed prevention");
        
        // Get current state for VMO validation
        const AircraftState& state = getCurrentState();
        const double vmo = aircraft_config_.envelope_limits.max_operating_speed;
        const double trigger_speed = vmo - 5.0; // Explicit 5-knot margin
        
        // Log VMO approach if within monitoring range
        if (state.airspeed >= trigger_speed - 10.0) {
            std::cout << "VMO Prevention Status: Airspeed " << state.airspeed 
                      << " knots (VMO=" << vmo << ", Trigger=" << trigger_speed << ")" 
                      << std::endl;
        }
        
        // Call parent implementation
        ControlCommands protected_commands = FEPTimingValidator::protectCommands(commands);
        
        // Validate VMO prevention was applied correctly
        if (state.airspeed >= trigger_speed) {
            // Verify protection is active
            bool nose_up_applied = (protected_commands.elevator < commands.elevator) && 
                                  (commands.elevator > 0.0);
            
            if (!nose_up_applied && commands.elevator > 0.0) {
                std::cout << "WARNING: VMO-5 prevention should be active at " 
                          << state.airspeed << " knots but protection not applied" << std::endl;
            } else {
                std::cout << "VMO-5 prevention ACTIVE at " << state.airspeed 
                          << " knots (>" << trigger_speed << " knots)" << std::endl;
            }
        }
        
        return protected_commands;
    }
    
protected:
    const AircraftState& getCurrentState() const {
        return current_state_;
    }
};

// Factory function to create FEP with comprehensive performance validation
std::unique_ptr<FlightEnvelopeProtection> createFEPWithPerformanceValidation(
    const AircraftConfiguration& config, WarningSystem* warning_system) {
    return std::make_unique<VMOPreventionValidator>(config, warning_system);
}

} // namespace ap