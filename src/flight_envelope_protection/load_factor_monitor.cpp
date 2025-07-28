#include "flight_envelope_protection.h"
#include "certification.h"
#include <chrono>
#include <deque>
#include <algorithm>
#include <iomanip>

namespace ap {

// Real-time Load Factor Monitor with performance tracking
class LoadFactorMonitor : public VMOPreventionValidator {
public:
    LoadFactorMonitor(const AircraftConfiguration& config, WarningSystem* warning_system)
        : VMOPreventionValidator(config, warning_system),
          total_exceedances_(0),
          current_exceedance_active_(false),
          max_positive_g_exceedance_(0.0),
          max_negative_g_exceedance_(0.0),
          total_exceedance_duration_ms_(0.0),
          load_factor_samples_(0) {
        
        // Initialize load factor tracking
        load_factor_history_.reserve(LOAD_FACTOR_HISTORY_SIZE);
        rate_of_change_history_.reserve(RATE_HISTORY_SIZE);
        
        // Set up real-time monitoring parameters
        last_load_factor_update_ = std::chrono::steady_clock::now();
        last_monitoring_report_ = std::chrono::steady_clock::now();
    }
    
    // Override update to add load factor monitoring
    StatusCode update(const AircraftState& state) override {
        AP_REQUIREMENT_TRACE("FEP-4.2", "Load factor envelope monitoring implementation");
        
        // Call parent update
        StatusCode status = VMOPreventionValidator::update(state);
        
        // Perform load factor monitoring
        monitorLoadFactor(state);
        
        // Generate periodic reports
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(
                now - last_monitoring_report_).count() >= MONITORING_REPORT_INTERVAL_SEC) {
            generateLoadFactorReport();
            last_monitoring_report_ = now;
        }
        
        return status;
    }
    
    // Get load factor monitoring statistics
    struct LoadFactorStatistics {
        size_t total_samples;
        size_t total_exceedances;
        double max_positive_exceedance_g;
        double max_negative_exceedance_g;
        double total_exceedance_duration_sec;
        double average_load_factor;
        double load_factor_std_dev;
        double max_rate_of_change_g_per_sec;
        bool envelope_compliance;
        double time_above_soft_limit_percent;
        double time_above_hard_limit_percent;
    };
    
    LoadFactorStatistics getLoadFactorStatistics() const {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        
        LoadFactorStatistics stats = {};
        stats.total_samples = load_factor_samples_;
        stats.total_exceedances = total_exceedances_;
        stats.max_positive_exceedance_g = max_positive_g_exceedance_;
        stats.max_negative_exceedance_g = max_negative_g_exceedance_;
        stats.total_exceedance_duration_sec = total_exceedance_duration_ms_ / 1000.0;
        
        if (!load_factor_history_.empty()) {
            // Calculate average
            double sum = std::accumulate(load_factor_history_.begin(), 
                                       load_factor_history_.end(), 0.0);
            stats.average_load_factor = sum / load_factor_history_.size();
            
            // Calculate standard deviation
            double variance = 0.0;
            for (double nz : load_factor_history_) {
                variance += std::pow(nz - stats.average_load_factor, 2);
            }
            variance /= load_factor_history_.size();
            stats.load_factor_std_dev = std::sqrt(variance);
        }
        
        if (!rate_of_change_history_.empty()) {
            stats.max_rate_of_change_g_per_sec = *std::max_element(
                rate_of_change_history_.begin(), rate_of_change_history_.end(),
                [](double a, double b) { return std::abs(a) < std::abs(b); });
        }
        
        // Calculate time percentages
        if (load_factor_samples_ > 0) {
            stats.time_above_soft_limit_percent = 
                (100.0 * samples_above_soft_limit_) / load_factor_samples_;
            stats.time_above_hard_limit_percent = 
                (100.0 * samples_above_hard_limit_) / load_factor_samples_;
        }
        
        // Compliance check: should not exceed hard limits
        stats.envelope_compliance = (stats.time_above_hard_limit_percent < 0.1);
        
        return stats;
    }
    
    // Get current exceedance information
    struct CurrentExceedance {
        bool active;
        double current_value_g;
        double limit_value_g;
        double exceedance_amount_g;
        double duration_ms;
        bool is_positive_g;
    };
    
    CurrentExceedance getCurrentExceedance() const {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        
        CurrentExceedance exceedance = {};
        exceedance.active = current_exceedance_active_;
        
        if (current_exceedance_active_) {
            exceedance.current_value_g = current_exceedance_value_;
            exceedance.limit_value_g = current_exceedance_limit_;
            exceedance.exceedance_amount_g = 
                std::abs(current_exceedance_value_ - current_exceedance_limit_);
            exceedance.is_positive_g = current_exceedance_is_positive_;
            
            auto now = std::chrono::steady_clock::now();
            exceedance.duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - current_exceedance_start_time_).count();
        }
        
        return exceedance;
    }

private:
    static constexpr size_t LOAD_FACTOR_HISTORY_SIZE = 1000;
    static constexpr size_t RATE_HISTORY_SIZE = 100;
    static constexpr int MONITORING_REPORT_INTERVAL_SEC = 30;
    static constexpr double RATE_CALCULATION_WINDOW_SEC = 0.2; // 200ms window
    
    // Monitoring state
    mutable std::mutex monitor_mutex_;
    std::deque<double> load_factor_history_;
    std::deque<double> rate_of_change_history_;
    std::chrono::steady_clock::time_point last_load_factor_update_;
    std::chrono::steady_clock::time_point last_monitoring_report_;
    
    // Exceedance tracking
    std::atomic<size_t> total_exceedances_;
    std::atomic<bool> current_exceedance_active_;
    std::chrono::steady_clock::time_point current_exceedance_start_time_;
    double current_exceedance_value_;
    double current_exceedance_limit_;
    bool current_exceedance_is_positive_;
    
    // Statistics
    std::atomic<double> max_positive_g_exceedance_;
    std::atomic<double> max_negative_g_exceedance_;
    std::atomic<double> total_exceedance_duration_ms_;
    std::atomic<size_t> load_factor_samples_;
    std::atomic<size_t> samples_above_soft_limit_;
    std::atomic<size_t> samples_above_hard_limit_;
    
    // Load factor rate tracking
    std::deque<std::pair<double, std::chrono::steady_clock::time_point>> nz_time_series_;
    
    void monitorLoadFactor(const AircraftState& state) {
        std::lock_guard<std::mutex> lock(monitor_mutex_);
        
        auto now = std::chrono::steady_clock::now();
        load_factor_samples_++;
        
        // Update history
        load_factor_history_.push_back(state.nz);
        if (load_factor_history_.size() > LOAD_FACTOR_HISTORY_SIZE) {
            load_factor_history_.pop_front();
        }
        
        // Update time series for rate calculation
        nz_time_series_.push_back({state.nz, now});
        
        // Remove old time series data
        auto cutoff_time = now - std::chrono::milliseconds(
            static_cast<int>(RATE_CALCULATION_WINDOW_SEC * 1000));
        while (!nz_time_series_.empty() && nz_time_series_.front().second < cutoff_time) {
            nz_time_series_.pop_front();
        }
        
        // Calculate rate of change if enough data
        if (nz_time_series_.size() >= 2) {
            auto& newest = nz_time_series_.back();
            auto& oldest = nz_time_series_.front();
            
            double time_diff_sec = std::chrono::duration<double>(
                newest.second - oldest.second).count();
            
            if (time_diff_sec > 0.01) { // Avoid division by near-zero
                double rate = (newest.first - oldest.first) / time_diff_sec;
                rate_of_change_history_.push_back(rate);
                
                if (rate_of_change_history_.size() > RATE_HISTORY_SIZE) {
                    rate_of_change_history_.pop_front();
                }
                
                // Predictive warning for rapid changes
                checkRapidLoadFactorChange(state.nz, rate);
            }
        }
        
        // Get load factor limits
        auto max_load_it = std::find_if(limits_.begin(), limits_.end(),
            [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
        auto min_load_it = std::find_if(limits_.begin(), limits_.end(),
            [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
        
        if (max_load_it == limits_.end() || min_load_it == limits_.end()) {
            return; // Limits not configured
        }
        
        // Check soft and hard limit violations
        bool above_soft = false;
        bool above_hard = false;
        
        if (state.nz > max_load_it->soft_limit || state.nz < min_load_it->soft_limit) {
            samples_above_soft_limit_++;
            above_soft = true;
        }
        
        if (state.nz > max_load_it->hard_limit || state.nz < min_load_it->hard_limit) {
            samples_above_hard_limit_++;
            above_hard = true;
        }
        
        // Track exceedances
        bool currently_exceeding = above_hard;
        
        if (currently_exceeding && !current_exceedance_active_) {
            // New exceedance started
            startExceedance(state.nz, max_load_it, min_load_it);
        } else if (!currently_exceeding && current_exceedance_active_) {
            // Exceedance ended
            endExceedance();
        } else if (currently_exceeding) {
            // Update ongoing exceedance
            updateExceedance(state.nz);
        }
        
        last_load_factor_update_ = now;
    }
    
    void startExceedance(double nz, 
                        std::vector<EnvelopeLimit>::const_iterator max_it,
                        std::vector<EnvelopeLimit>::const_iterator min_it) {
        current_exceedance_active_ = true;
        current_exceedance_start_time_ = std::chrono::steady_clock::now();
        current_exceedance_value_ = nz;
        total_exceedances_++;
        
        if (nz > max_it->hard_limit) {
            current_exceedance_limit_ = max_it->hard_limit;
            current_exceedance_is_positive_ = true;
            double exceedance = nz - max_it->hard_limit;
            max_positive_g_exceedance_ = std::max(max_positive_g_exceedance_.load(), exceedance);
            
            std::cout << "LOAD FACTOR EXCEEDANCE STARTED: +" << std::fixed 
                      << std::setprecision(2) << nz << "g (limit: +" 
                      << max_it->hard_limit << "g, excess: +" << exceedance << "g)" 
                      << std::endl;
        } else {
            current_exceedance_limit_ = min_it->hard_limit;
            current_exceedance_is_positive_ = false;
            double exceedance = min_it->hard_limit - nz;
            max_negative_g_exceedance_ = std::max(max_negative_g_exceedance_.load(), exceedance);
            
            std::cout << "LOAD FACTOR EXCEEDANCE STARTED: " << std::fixed 
                      << std::setprecision(2) << nz << "g (limit: " 
                      << min_it->hard_limit << "g, excess: " << exceedance << "g)" 
                      << std::endl;
        }
    }
    
    void updateExceedance(double nz) {
        current_exceedance_value_ = nz;
        
        if (current_exceedance_is_positive_) {
            double exceedance = nz - current_exceedance_limit_;
            max_positive_g_exceedance_ = std::max(max_positive_g_exceedance_.load(), exceedance);
        } else {
            double exceedance = current_exceedance_limit_ - nz;
            max_negative_g_exceedance_ = std::max(max_negative_g_exceedance_.load(), exceedance);
        }
    }
    
    void endExceedance() {
        auto now = std::chrono::steady_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - current_exceedance_start_time_).count();
        
        total_exceedance_duration_ms_ = total_exceedance_duration_ms_ + duration_ms;
        
        std::cout << "LOAD FACTOR EXCEEDANCE ENDED: Duration " 
                  << duration_ms << "ms" << std::endl;
        
        current_exceedance_active_ = false;
    }
    
    void checkRapidLoadFactorChange(double current_nz, double rate) {
        const double RAPID_CHANGE_THRESHOLD = 2.0; // 2g/sec
        
        if (std::abs(rate) > RAPID_CHANGE_THRESHOLD) {
            std::cout << "WARNING: Rapid load factor change detected: " 
                      << std::fixed << std::setprecision(2) << rate 
                      << "g/sec (current: " << current_nz << "g)" << std::endl;
            
            // Predict time to limit
            auto max_load_it = std::find_if(limits_.begin(), limits_.end(),
                [](const auto& limit) { return limit.type == LimitType::MAX_LOAD_FACTOR; });
            auto min_load_it = std::find_if(limits_.begin(), limits_.end(),
                [](const auto& limit) { return limit.type == LimitType::MIN_LOAD_FACTOR; });
            
            if (rate > 0 && max_load_it != limits_.end()) {
                double time_to_limit = (max_load_it->soft_limit - current_nz) / rate;
                if (time_to_limit > 0 && time_to_limit < 1.0) {
                    std::cout << "  PREDICTIVE: Will reach max G limit in " 
                              << std::fixed << std::setprecision(1) << time_to_limit 
                              << " seconds" << std::endl;
                }
            } else if (rate < 0 && min_load_it != limits_.end()) {
                double time_to_limit = (current_nz - min_load_it->soft_limit) / (-rate);
                if (time_to_limit > 0 && time_to_limit < 1.0) {
                    std::cout << "  PREDICTIVE: Will reach min G limit in " 
                              << std::fixed << std::setprecision(1) << time_to_limit 
                              << " seconds" << std::endl;
                }
            }
        }
    }
    
    void generateLoadFactorReport() {
        LoadFactorStatistics stats = getLoadFactorStatistics();
        
        std::cout << "\n=== Load Factor Monitoring Report ===" << std::endl;
        std::cout << "Total samples: " << stats.total_samples << std::endl;
        std::cout << "Total exceedances: " << stats.total_exceedances << std::endl;
        std::cout << "Load factor statistics:" << std::endl;
        std::cout << "  Average: " << std::fixed << std::setprecision(2) 
                  << stats.average_load_factor << "g" << std::endl;
        std::cout << "  Std Dev: " << stats.load_factor_std_dev << "g" << std::endl;
        std::cout << "  Max positive exceedance: +" << stats.max_positive_exceedance_g 
                  << "g" << std::endl;
        std::cout << "  Max negative exceedance: -" << stats.max_negative_exceedance_g 
                  << "g" << std::endl;
        std::cout << "  Max rate of change: " << stats.max_rate_of_change_g_per_sec 
                  << "g/sec" << std::endl;
        std::cout << "Time distribution:" << std::endl;
        std::cout << "  Above soft limit: " << stats.time_above_soft_limit_percent 
                  << "%" << std::endl;
        std::cout << "  Above hard limit: " << stats.time_above_hard_limit_percent 
                  << "%" << std::endl;
        std::cout << "  Total exceedance time: " << stats.total_exceedance_duration_sec 
                  << " seconds" << std::endl;
        std::cout << "Envelope compliance: " 
                  << (stats.envelope_compliance ? "COMPLIANT" : "NON-COMPLIANT") 
                  << std::endl;
        std::cout << "=====================================\n" << std::endl;
    }
};

// Factory function to create FEP with complete performance monitoring
std::unique_ptr<FlightEnvelopeProtection> createFEPWithCompleteMonitoring(
    const AircraftConfiguration& config, WarningSystem* warning_system) {
    return std::make_unique<LoadFactorMonitor>(config, warning_system);
}

} // namespace ap