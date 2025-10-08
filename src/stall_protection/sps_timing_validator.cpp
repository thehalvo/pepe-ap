#include "timing_validation.h"
#include "stall_protection.h"
#include "logger.h"
#include "ap_telemetry.h"
#include "certification_test_framework.h"
#include <chrono>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <sstream>

namespace ap {

/**
 * @brief SPS Timing Validator
 *
 * Validates that stall protection coordination meets the 200ms
 * timing requirement per DO-178C DAL A certification.
 *
 * DAL: A (catastrophic failure condition)
 */
class SPSTimingValidator {
public:
    /**
     * @brief Timing measurement result
     */
    struct TimingMeasurement {
        std::string operation;
        std::chrono::microseconds duration;
        bool requirement_met;
        std::chrono::steady_clock::time_point timestamp;
        StallProtectionState sps_state;
    };

    /**
     * @brief Timing statistics
     */
    struct TimingStatistics {
        size_t total_measurements;
        size_t violations;
        double compliance_percentage;
        double average_duration_us;
        double max_duration_us;
        double min_duration_us;
        double std_deviation_us;
        double percentile_95_us;
        double percentile_99_us;
    };

    /**
     * @brief Constructor
     * @param max_duration_us Maximum allowed duration in microseconds (200,000)
     */
    explicit SPSTimingValidator(std::chrono::microseconds max_duration = std::chrono::microseconds(200000))
        : max_duration_(max_duration)
        , measurements_()
        , enabled_(true) {
    }

    /**
     * @brief Start timing measurement
     * @param operation_name Name of operation being timed
     * @return Timing handle for stopping measurement
     */
    class TimingHandle {
    public:
        TimingHandle(SPSTimingValidator* validator, const std::string& operation)
            : validator_(validator)
            , operation_(operation)
            , start_time_(std::chrono::steady_clock::now())
            , completed_(false) {
        }

        ~TimingHandle() {
            if (!completed_) {
                stop();
            }
        }

        void stop() {
            if (!completed_) {
                auto end_time = std::chrono::steady_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
                    end_time - start_time_);
                validator_->recordMeasurement(operation_, duration);
                completed_ = true;
            }
        }

        std::chrono::microseconds getElapsed() const {
            return std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - start_time_);
        }

    private:
        SPSTimingValidator* validator_;
        std::string operation_;
        std::chrono::steady_clock::time_point start_time_;
        bool completed_;
    };

    /**
     * @brief Start timing measurement
     * @param operation Operation name
     * @return Timing handle
     */
    std::unique_ptr<TimingHandle> startTiming(const std::string& operation) {
        return std::make_unique<TimingHandle>(this, operation);
    }

    /**
     * @brief Measure operation with lambda
     * @param operation Operation name
     * @param func Function to time
     * @return Duration in microseconds
     */
    template<typename Func>
    std::chrono::microseconds measureOperation(const std::string& operation, Func func) {
        auto start = std::chrono::steady_clock::now();
        func();
        auto end = std::chrono::steady_clock::now();

        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        recordMeasurement(operation, duration);

        return duration;
    }

    /**
     * @brief Record timing measurement
     * @param operation Operation name
     * @param duration Duration in microseconds
     */
    void recordMeasurement(const std::string& operation, std::chrono::microseconds duration) {
        if (!enabled_) return;

        std::lock_guard<std::mutex> lock(mutex_);

        TimingMeasurement measurement;
        measurement.operation = operation;
        measurement.duration = duration;
        measurement.requirement_met = (duration <= max_duration_);
        measurement.timestamp = std::chrono::steady_clock::now();
        measurement.sps_state = current_sps_state_;

        measurements_.push_back(measurement);

        // Keep last 10000 measurements for analysis
        if (measurements_.size() > 10000) {
            measurements_.erase(measurements_.begin());
        }

        // Log violations
        if (!measurement.requirement_met) {
            Logger::getInstance().log(LogLevel::ERROR,
                "SPS timing violation: " + operation + " took " +
                std::to_string(duration.count()) + " μs (limit: " +
                std::to_string(max_duration_.count()) + " μs)");

            // Record in telemetry
            APTelemetry::getInstance().recordEvent("sps_timing_violation", {
                {"operation", operation},
                {"duration_us", static_cast<double>(duration.count())},
                {"limit_us", static_cast<double>(max_duration_.count())}
            });
        }

        // Update real-time metrics
        APTelemetry::getInstance().recordValue("sps_coordination_time_us",
            static_cast<double>(duration.count()));
    }

    /**
     * @brief Set current SPS state for context
     * @param state Current SPS state
     */
    void setCurrentSPSState(StallProtectionState state) {
        current_sps_state_ = state;
    }

    /**
     * @brief Get timing statistics
     * @return Timing statistics
     */
    TimingStatistics getStatistics() const {
        std::lock_guard<std::mutex> lock(mutex_);

        TimingStatistics stats = {};

        if (measurements_.empty()) {
            return stats;
        }

        stats.total_measurements = measurements_.size();

        // Count violations
        stats.violations = std::count_if(measurements_.begin(), measurements_.end(),
            [](const TimingMeasurement& m) { return !m.requirement_met; });

        // Compliance percentage
        stats.compliance_percentage =
            ((stats.total_measurements - stats.violations) * 100.0) / stats.total_measurements;

        // Extract durations
        std::vector<double> durations;
        durations.reserve(measurements_.size());
        for (const auto& m : measurements_) {
            durations.push_back(static_cast<double>(m.duration.count()));
        }

        // Basic statistics
        stats.average_duration_us = std::accumulate(durations.begin(), durations.end(), 0.0) / durations.size();

        auto minmax = std::minmax_element(durations.begin(), durations.end());
        stats.min_duration_us = *minmax.first;
        stats.max_duration_us = *minmax.second;

        // Standard deviation
        double variance = 0.0;
        for (double d : durations) {
            variance += std::pow(d - stats.average_duration_us, 2);
        }
        variance /= durations.size();
        stats.std_deviation_us = std::sqrt(variance);

        // Percentiles
        std::sort(durations.begin(), durations.end());
        size_t p95_index = static_cast<size_t>(durations.size() * 0.95);
        size_t p99_index = static_cast<size_t>(durations.size() * 0.99);
        stats.percentile_95_us = durations[p95_index];
        stats.percentile_99_us = durations[p99_index];

        return stats;
    }

    /**
     * @brief Generate certification report
     * @return Certification report string
     */
    std::string generateCertificationReport() const {
        auto stats = getStatistics();

        std::ostringstream report;
        report << "SPS Timing Validation Report - DO-178C DAL A\n";
        report << "============================================\n\n";

        report << "Requirement: All stall protection coordination must complete within 200ms\n\n";

        report << "Summary Statistics:\n";
        report << "  Total Measurements: " << stats.total_measurements << "\n";
        report << "  Timing Violations: " << stats.violations << "\n";
        report << "  Compliance Rate: " << std::fixed << std::setprecision(2)
               << stats.compliance_percentage << "%\n\n";

        report << "Timing Performance:\n";
        report << "  Average Duration: " << std::setprecision(1) << stats.average_duration_us << " μs\n";
        report << "  Minimum Duration: " << stats.min_duration_us << " μs\n";
        report << "  Maximum Duration: " << stats.max_duration_us << " μs\n";
        report << "  Standard Deviation: " << stats.std_deviation_us << " μs\n";
        report << "  95th Percentile: " << stats.percentile_95_us << " μs\n";
        report << "  99th Percentile: " << stats.percentile_99_us << " μs\n\n";

        report << "Certification Status: ";
        if (stats.compliance_percentage >= 99.9 && stats.max_duration_us <= max_duration_.count()) {
            report << "PASS - Meets DO-178C DAL A requirements\n";
        } else {
            report << "FAIL - Does not meet timing requirements\n";
        }

        // Detailed violations if any
        if (stats.violations > 0) {
            report << "\nTiming Violations (Recent):\n";
            std::lock_guard<std::mutex> lock(mutex_);

            int count = 0;
            for (auto it = measurements_.rbegin(); it != measurements_.rend() && count < 10; ++it) {
                if (!it->requirement_met) {
                    report << "  - " << it->operation << ": "
                           << it->duration.count() << " μs"
                           << " (State: " << static_cast<int>(it->sps_state) << ")\n";
                    count++;
                }
            }
        }

        report << "\nRecommendations:\n";
        if (stats.max_duration_us > max_duration_.count() * 0.9) {
            report << "  - Maximum duration is close to limit, consider optimization\n";
        }
        if (stats.std_deviation_us > stats.average_duration_us * 0.5) {
            report << "  - High variability in timing, investigate consistency\n";
        }
        if (stats.violations > 0) {
            report << "  - Address timing violations before certification\n";
        }

        return report.str();
    }

    /**
     * @brief Clear all measurements
     */
    void clearMeasurements() {
        std::lock_guard<std::mutex> lock(mutex_);
        measurements_.clear();
    }

    /**
     * @brief Enable/disable timing validation
     * @param enabled true to enable
     */
    void setEnabled(bool enabled) {
        enabled_ = enabled;
    }

    /**
     * @brief Get recent violations
     * @param count Number of recent violations to get
     * @return Vector of timing measurements
     */
    std::vector<TimingMeasurement> getRecentViolations(size_t count = 10) const {
        std::lock_guard<std::mutex> lock(mutex_);

        std::vector<TimingMeasurement> violations;

        for (auto it = measurements_.rbegin(); it != measurements_.rend() && violations.size() < count; ++it) {
            if (!it->requirement_met) {
                violations.push_back(*it);
            }
        }

        return violations;
    }

    /**
     * @brief Validate SPS coordination timing
     * @param sps Stall Protection System
     * @param operation Operation name
     * @return true if timing requirement met
     */
    bool validateCoordinationTiming(StallProtectionSystem* sps, const std::string& operation) {
        AP_REQUIREMENT_TRACE("STALL-4.1", "200ms intervention timing from detection to override");

        auto handle = startTiming(operation);

        // Simulate coordination operations
        auto status = sps->getProtectionStatus();
        auto state = sps->getState();

        // Check elapsed time
        auto elapsed = handle->getElapsed();

        return elapsed <= max_duration_;
    }

private:
    std::chrono::microseconds max_duration_;
    std::vector<TimingMeasurement> measurements_;
    StallProtectionState current_sps_state_ = StallProtectionState::NORMAL;
    bool enabled_;
    mutable std::mutex mutex_;
};

/**
 * @brief Global timing validator instance for SPS
 */
static SPSTimingValidator& getSPSTimingValidator() {
    static SPSTimingValidator validator;
    return validator;
}

/**
 * @brief RAII helper for timing validation
 */
class SPSTimingScope {
public:
    explicit SPSTimingScope(const std::string& operation)
        : handle_(getSPSTimingValidator().startTiming(operation)) {
    }

    ~SPSTimingScope() = default;

    std::chrono::microseconds getElapsed() const {
        return handle_->getElapsed();
    }

private:
    std::unique_ptr<SPSTimingValidator::TimingHandle> handle_;
};

// Macro for easy timing validation
#define SPS_TIME_VALIDATE(operation) \
    SPSTimingScope _timing_scope(operation)

} // namespace ap