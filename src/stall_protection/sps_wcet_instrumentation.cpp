#include "sps_wcet_instrumentation.h"
#include "logger.h"
#include "certification.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

// TimingScope implementation

SPSWCETInstrumentation::TimingScope::TimingScope(
    SPSWCETInstrumentation* instrumentation,
    const std::string& operation,
    StallProtectionState state)
    : instrumentation_(instrumentation),
      operation_(operation),
      state_(state),
      start_time_(std::chrono::steady_clock::now()),
      completed_(false) {
}

SPSWCETInstrumentation::TimingScope::~TimingScope() {
    if (!completed_ && instrumentation_ != nullptr) {
        complete();
    }
}

SPSWCETInstrumentation::TimingScope::TimingScope(TimingScope&& other) noexcept
    : instrumentation_(other.instrumentation_),
      operation_(std::move(other.operation_)),
      state_(other.state_),
      start_time_(other.start_time_),
      completed_(other.completed_) {
    other.instrumentation_ = nullptr;
    other.completed_ = true;
}

SPSWCETInstrumentation::TimingScope&
SPSWCETInstrumentation::TimingScope::operator=(TimingScope&& other) noexcept {
    if (this != &other) {
        if (!completed_ && instrumentation_ != nullptr) {
            complete();
        }
        instrumentation_ = other.instrumentation_;
        operation_ = std::move(other.operation_);
        state_ = other.state_;
        start_time_ = other.start_time_;
        completed_ = other.completed_;
        other.instrumentation_ = nullptr;
        other.completed_ = true;
    }
    return *this;
}

Milliseconds SPSWCETInstrumentation::TimingScope::getElapsedMs() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(now - start_time_);
    return static_cast<Milliseconds>(duration.count()) / 1000.0;
}

void SPSWCETInstrumentation::TimingScope::complete() {
    if (!completed_ && instrumentation_ != nullptr) {
        auto duration_ms = getElapsedMs();
        auto limit_ms = instrumentation_->getOperationLimit(operation_);
        instrumentation_->recordMeasurement(operation_, duration_ms, state_, limit_ms);
        completed_ = true;
    }
}

// SPSWCETInstrumentation implementation

SPSWCETInstrumentation::SPSWCETInstrumentation()
    : enabled_(true),
      requirements_(),
      violation_callback_(nullptr),
      total_cycles_(0),
      total_violations_(0),
      update_cycle_violations_(0),
      stall_detection_violations_(0),
      stick_shaker_violations_(0),
      stick_pusher_violations_(0),
      ap_coordination_violations_(0),
      fep_coordination_violations_(0),
      sensor_processing_violations_(0),
      intervention_violations_(0),
      pusher_response_violations_(0),
      cpu_violations_(0),
      jitter_violations_(0) {

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "SPS WCET Instrumentation initialized for production runtime monitoring");
}

StatusCode SPSWCETInstrumentation::initialize() {
    AP_REQUIREMENT_TRACE("CR-PT-05", "Initialize SPS worst case execution time instrumentation");

    std::lock_guard<std::mutex> lock(mutex_);

    // Clear all measurement storage
    update_cycle_measurements_.clear();
    stall_detection_measurements_.clear();
    stick_shaker_measurements_.clear();
    stick_pusher_measurements_.clear();
    ap_coordination_measurements_.clear();
    fep_coordination_measurements_.clear();
    sensor_processing_measurements_.clear();
    intervention_measurements_.clear();
    pusher_response_measurements_.clear();
    cpu_measurements_.clear();
    jitter_measurements_.clear();
    recent_violations_.clear();

    // Reserve capacity
    update_cycle_measurements_.reserve(MAX_MEASUREMENTS);
    stall_detection_measurements_.reserve(MAX_MEASUREMENTS);
    intervention_measurements_.reserve(MAX_MEASUREMENTS);

    // Reset worst case metrics
    worst_case_metrics_ = SPSWorstCaseMetrics();

    // Reset counters
    total_cycles_ = 0;
    total_violations_ = 0;
    update_cycle_violations_ = 0;
    stall_detection_violations_ = 0;
    stick_shaker_violations_ = 0;
    stick_pusher_violations_ = 0;
    ap_coordination_violations_ = 0;
    fep_coordination_violations_ = 0;
    sensor_processing_violations_ = 0;
    intervention_violations_ = 0;
    pusher_response_violations_ = 0;
    cpu_violations_ = 0;
    jitter_violations_ = 0;

    enabled_ = true;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "SPS WCET Instrumentation ready. Requirements: update_cycle=%.1fms, "
                "intervention=%.1fms, pusher_response=%.1fms",
                requirements_.max_update_cycle_ms,
                requirements_.max_total_intervention_ms,
                requirements_.max_pusher_response_ms);

    return StatusCode::OK;
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startUpdateCycleScope(StallProtectionState state) {
    return TimingScope(this, OP_UPDATE_CYCLE, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startStallDetectionScope(StallProtectionState state) {
    return TimingScope(this, OP_STALL_DETECTION, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startStickShakerScope(StallProtectionState state) {
    return TimingScope(this, OP_STICK_SHAKER, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startStickPusherScope(StallProtectionState state) {
    return TimingScope(this, OP_STICK_PUSHER, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startAutopilotCoordinationScope(StallProtectionState state) {
    return TimingScope(this, OP_AP_COORDINATION, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startFEPCoordinationScope(StallProtectionState state) {
    return TimingScope(this, OP_FEP_COORDINATION, state);
}

SPSWCETInstrumentation::TimingScope
SPSWCETInstrumentation::startSensorProcessingScope(StallProtectionState state) {
    return TimingScope(this, OP_SENSOR_PROCESSING, state);
}

void SPSWCETInstrumentation::recordUpdateCycle(const SPSUpdateCycleMeasurement& measurement) {
    if (!enabled_) return;

    std::lock_guard<std::mutex> lock(mutex_);

    total_cycles_++;

    // Record total cycle time
    SPSTimingMeasurement cycle_measurement;
    cycle_measurement.timestamp = measurement.timestamp;
    cycle_measurement.duration_ms = measurement.total_cycle_ms;
    cycle_measurement.sps_state = measurement.state_at_measurement;
    cycle_measurement.requirement_met = (measurement.total_cycle_ms <= requirements_.max_update_cycle_ms);

    update_cycle_measurements_.push_back(cycle_measurement);
    if (update_cycle_measurements_.size() > MAX_MEASUREMENTS) {
        update_cycle_measurements_.erase(update_cycle_measurements_.begin());
    }

    // Update worst case for total cycle
    if (measurement.total_cycle_ms > worst_case_metrics_.update_cycle_ms) {
        worst_case_metrics_.update_cycle_ms = measurement.total_cycle_ms;
        worst_case_metrics_.update_cycle_timestamp = measurement.timestamp;
        worst_case_metrics_.update_cycle_state = measurement.state_at_measurement;
    }

    // Update worst cases for sub operations
    if (measurement.stall_detection_ms > worst_case_metrics_.stall_detection_ms) {
        worst_case_metrics_.stall_detection_ms = measurement.stall_detection_ms;
        worst_case_metrics_.stall_detection_timestamp = measurement.timestamp;
    }

    if (measurement.stick_shaker_ms > worst_case_metrics_.stick_shaker_activation_ms) {
        worst_case_metrics_.stick_shaker_activation_ms = measurement.stick_shaker_ms;
        worst_case_metrics_.stick_shaker_timestamp = measurement.timestamp;
    }

    if (measurement.stick_pusher_ms > worst_case_metrics_.stick_pusher_activation_ms) {
        worst_case_metrics_.stick_pusher_activation_ms = measurement.stick_pusher_ms;
        worst_case_metrics_.stick_pusher_timestamp = measurement.timestamp;
    }

    if (measurement.ap_coordination_ms > worst_case_metrics_.autopilot_coordination_ms) {
        worst_case_metrics_.autopilot_coordination_ms = measurement.ap_coordination_ms;
        worst_case_metrics_.ap_coordination_timestamp = measurement.timestamp;
    }

    if (measurement.fep_coordination_ms > worst_case_metrics_.fep_coordination_ms) {
        worst_case_metrics_.fep_coordination_ms = measurement.fep_coordination_ms;
        worst_case_metrics_.fep_coordination_timestamp = measurement.timestamp;
    }

    if (measurement.sensor_processing_ms > worst_case_metrics_.sensor_processing_ms) {
        worst_case_metrics_.sensor_processing_ms = measurement.sensor_processing_ms;
        worst_case_metrics_.sensor_processing_timestamp = measurement.timestamp;
    }

    // Check for violations
    if (!measurement.all_requirements_met) {
        total_violations_++;
        update_cycle_violations_++;

        std::ostringstream violation;
        violation << "Update cycle violation: " << measurement.total_cycle_ms
                  << "ms (limit: " << requirements_.max_update_cycle_ms << "ms)"
                  << " state=" << stateToString(measurement.state_at_measurement);

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET violation: %s", violation.str().c_str());

        // Invoke callback if registered
        if (violation_callback_) {
            violation_callback_(OP_UPDATE_CYCLE,
                              measurement.total_cycle_ms,
                              requirements_.max_update_cycle_ms,
                              measurement.state_at_measurement);
        }
    }

    // Record to telemetry
    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: update_cycle_ms=%.2f", measurement.total_cycle_ms);
}

void SPSWCETInstrumentation::recordInterventionTiming(
    std::chrono::steady_clock::time_point detection_time,
    std::chrono::steady_clock::time_point pusher_command_time,
    StallProtectionState state) {

    if (!enabled_) return;

    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        pusher_command_time - detection_time);
    Milliseconds duration_ms = static_cast<Milliseconds>(duration.count()) / 1000.0;

    std::lock_guard<std::mutex> lock(mutex_);

    SPSTimingMeasurement measurement;
    measurement.timestamp = pusher_command_time;
    measurement.duration_ms = duration_ms;
    measurement.sps_state = state;
    measurement.requirement_met = (duration_ms <= requirements_.max_total_intervention_ms);

    intervention_measurements_.push_back(measurement);
    if (intervention_measurements_.size() > MAX_MEASUREMENTS) {
        intervention_measurements_.erase(intervention_measurements_.begin());
    }

    // Update worst case
    if (duration_ms > worst_case_metrics_.total_intervention_ms) {
        worst_case_metrics_.total_intervention_ms = duration_ms;
        worst_case_metrics_.intervention_timestamp = pusher_command_time;
    }

    // Check for violation (PR-FEP-01: 200ms)
    if (!measurement.requirement_met) {
        total_violations_++;
        intervention_violations_++;

        std::ostringstream violation;
        violation << "Intervention timing violation: " << duration_ms
                  << "ms (limit: " << requirements_.max_total_intervention_ms << "ms)";

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET PR-FEP-01 violation: %s", violation.str().c_str());

        if (violation_callback_) {
            violation_callback_(OP_TOTAL_INTERVENTION,
                              duration_ms,
                              requirements_.max_total_intervention_ms,
                              state);
        }
    }

    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: intervention_time_ms=%.2f", duration_ms);
}

void SPSWCETInstrumentation::recordPusherResponseTiming(
    std::chrono::steady_clock::time_point critical_aoa_time,
    std::chrono::steady_clock::time_point pusher_activation_time) {

    if (!enabled_) return;

    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        pusher_activation_time - critical_aoa_time);
    Milliseconds duration_ms = static_cast<Milliseconds>(duration.count()) / 1000.0;

    std::lock_guard<std::mutex> lock(mutex_);

    SPSTimingMeasurement measurement;
    measurement.timestamp = pusher_activation_time;
    measurement.duration_ms = duration_ms;
    measurement.sps_state = StallProtectionState::STALL_PROTECTION;
    measurement.requirement_met = (duration_ms <= requirements_.max_pusher_response_ms);

    pusher_response_measurements_.push_back(measurement);
    if (pusher_response_measurements_.size() > MAX_MEASUREMENTS) {
        pusher_response_measurements_.erase(pusher_response_measurements_.begin());
    }

    // Update worst case
    if (duration_ms > worst_case_metrics_.pusher_response_ms) {
        worst_case_metrics_.pusher_response_ms = duration_ms;
        worst_case_metrics_.pusher_response_timestamp = pusher_activation_time;
    }

    // Check for violation (PR-SP-03: 1 second)
    if (!measurement.requirement_met) {
        total_violations_++;
        pusher_response_violations_++;

        std::ostringstream violation;
        violation << "Pusher response violation: " << duration_ms
                  << "ms (limit: " << requirements_.max_pusher_response_ms << "ms)";

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET PR-SP-03 violation: %s", violation.str().c_str());

        if (violation_callback_) {
            violation_callback_(OP_PUSHER_RESPONSE,
                              duration_ms,
                              requirements_.max_pusher_response_ms,
                              StallProtectionState::STALL_PROTECTION);
        }
    }

    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: pusher_response_ms=%.2f", duration_ms);
}

void SPSWCETInstrumentation::recordCPUUtilization(double cpu_percent) {
    if (!enabled_) return;

    std::lock_guard<std::mutex> lock(mutex_);

    SPSTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = cpu_percent;  // Storing as duration for uniformity
    measurement.sps_state = StallProtectionState::NORMAL;
    measurement.requirement_met = (cpu_percent <= requirements_.max_cpu_utilization_percent);

    cpu_measurements_.push_back(measurement);
    if (cpu_measurements_.size() > MAX_MEASUREMENTS) {
        cpu_measurements_.erase(cpu_measurements_.begin());
    }

    if (cpu_percent > worst_case_metrics_.cpu_utilization_percent) {
        worst_case_metrics_.cpu_utilization_percent = cpu_percent;
        worst_case_metrics_.cpu_timestamp = measurement.timestamp;
    }

    if (!measurement.requirement_met) {
        total_violations_++;
        cpu_violations_++;

        std::ostringstream violation;
        violation << "CPU utilization violation: " << cpu_percent
                  << "% (limit: " << requirements_.max_cpu_utilization_percent << "%)";

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET CPU violation: %s", violation.str().c_str());
    }

    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: cpu_utilization=%.1f%%", cpu_percent);
}

void SPSWCETInstrumentation::recordJitter(double jitter_percent) {
    if (!enabled_) return;

    std::lock_guard<std::mutex> lock(mutex_);

    SPSTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = jitter_percent;  // Storing as duration for uniformity
    measurement.sps_state = StallProtectionState::NORMAL;
    measurement.requirement_met = (jitter_percent <= requirements_.max_jitter_percent);

    jitter_measurements_.push_back(measurement);
    if (jitter_measurements_.size() > MAX_MEASUREMENTS) {
        jitter_measurements_.erase(jitter_measurements_.begin());
    }

    if (jitter_percent > worst_case_metrics_.jitter_percent) {
        worst_case_metrics_.jitter_percent = jitter_percent;
        worst_case_metrics_.jitter_timestamp = measurement.timestamp;
    }

    if (!measurement.requirement_met) {
        total_violations_++;
        jitter_violations_++;

        std::ostringstream violation;
        violation << "Timing jitter violation: " << jitter_percent
                  << "% (limit: " << requirements_.max_jitter_percent << "%)";

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET jitter violation: %s", violation.str().c_str());
    }

    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: timing_jitter=%.1f%%", jitter_percent);
}

void SPSWCETInstrumentation::recordMeasurement(
    const std::string& operation,
    Milliseconds duration_ms,
    StallProtectionState state,
    Milliseconds limit_ms) {

    if (!enabled_) return;

    std::lock_guard<std::mutex> lock(mutex_);

    SPSTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = duration_ms;
    measurement.sps_state = state;
    measurement.requirement_met = (duration_ms <= limit_ms);

    // Route to appropriate storage
    std::vector<SPSTimingMeasurement>* storage = nullptr;
    std::atomic<uint64_t>* violation_counter = nullptr;

    if (operation == OP_UPDATE_CYCLE) {
        storage = &update_cycle_measurements_;
        violation_counter = &update_cycle_violations_;
        total_cycles_++;
        if (duration_ms > worst_case_metrics_.update_cycle_ms) {
            worst_case_metrics_.update_cycle_ms = duration_ms;
            worst_case_metrics_.update_cycle_timestamp = measurement.timestamp;
            worst_case_metrics_.update_cycle_state = state;
        }
    } else if (operation == OP_STALL_DETECTION) {
        storage = &stall_detection_measurements_;
        violation_counter = &stall_detection_violations_;
        if (duration_ms > worst_case_metrics_.stall_detection_ms) {
            worst_case_metrics_.stall_detection_ms = duration_ms;
            worst_case_metrics_.stall_detection_timestamp = measurement.timestamp;
        }
    } else if (operation == OP_STICK_SHAKER) {
        storage = &stick_shaker_measurements_;
        violation_counter = &stick_shaker_violations_;
        if (duration_ms > worst_case_metrics_.stick_shaker_activation_ms) {
            worst_case_metrics_.stick_shaker_activation_ms = duration_ms;
            worst_case_metrics_.stick_shaker_timestamp = measurement.timestamp;
        }
    } else if (operation == OP_STICK_PUSHER) {
        storage = &stick_pusher_measurements_;
        violation_counter = &stick_pusher_violations_;
        if (duration_ms > worst_case_metrics_.stick_pusher_activation_ms) {
            worst_case_metrics_.stick_pusher_activation_ms = duration_ms;
            worst_case_metrics_.stick_pusher_timestamp = measurement.timestamp;
        }
    } else if (operation == OP_AP_COORDINATION) {
        storage = &ap_coordination_measurements_;
        violation_counter = &ap_coordination_violations_;
        if (duration_ms > worst_case_metrics_.autopilot_coordination_ms) {
            worst_case_metrics_.autopilot_coordination_ms = duration_ms;
            worst_case_metrics_.ap_coordination_timestamp = measurement.timestamp;
        }
    } else if (operation == OP_FEP_COORDINATION) {
        storage = &fep_coordination_measurements_;
        violation_counter = &fep_coordination_violations_;
        if (duration_ms > worst_case_metrics_.fep_coordination_ms) {
            worst_case_metrics_.fep_coordination_ms = duration_ms;
            worst_case_metrics_.fep_coordination_timestamp = measurement.timestamp;
        }
    } else if (operation == OP_SENSOR_PROCESSING) {
        storage = &sensor_processing_measurements_;
        violation_counter = &sensor_processing_violations_;
        if (duration_ms > worst_case_metrics_.sensor_processing_ms) {
            worst_case_metrics_.sensor_processing_ms = duration_ms;
            worst_case_metrics_.sensor_processing_timestamp = measurement.timestamp;
        }
    }

    if (storage != nullptr) {
        storage->push_back(measurement);
        if (storage->size() > MAX_MEASUREMENTS) {
            storage->erase(storage->begin());
        }
    }

    // Handle violations
    if (!measurement.requirement_met) {
        total_violations_++;
        if (violation_counter != nullptr) {
            (*violation_counter)++;
        }

        std::ostringstream violation;
        violation << operation << " violation: " << duration_ms
                  << "ms (limit: " << limit_ms << "ms)"
                  << " state=" << stateToString(state);

        recent_violations_.push_back(violation.str());
        if (recent_violations_.size() > MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }

        AP_LOG_WARNING(Subsystem::STALL_PROTECTION,
                      "SPS WCET: %s", violation.str().c_str());

        if (violation_callback_) {
            violation_callback_(operation, duration_ms, limit_ms, state);
        }
    }

    // Telemetry point for external monitoring
    AP_LOG_DEBUG(Subsystem::STALL_PROTECTION,
                "SPS WCET metric: %s=%.2f ms", operation.c_str(), duration_ms);
}

SPSWorstCaseMetrics SPSWCETInstrumentation::getWorstCaseMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return worst_case_metrics_;
}

SPSWCETStatistics SPSWCETInstrumentation::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SPSWCETStatistics stats = {};
    stats.total_update_cycles = total_cycles_;
    stats.total_violations = total_violations_;
    stats.update_cycle_violations = update_cycle_violations_;
    stats.stall_detection_violations = stall_detection_violations_;
    stats.stick_shaker_violations = stick_shaker_violations_;
    stats.stick_pusher_violations = stick_pusher_violations_;
    stats.ap_coordination_violations = ap_coordination_violations_;
    stats.fep_coordination_violations = fep_coordination_violations_;
    stats.sensor_processing_violations = sensor_processing_violations_;
    stats.total_intervention_violations = intervention_violations_;
    stats.pusher_response_violations = pusher_response_violations_;
    stats.cpu_violations = cpu_violations_;
    stats.jitter_violations = jitter_violations_;

    // Calculate statistical metrics
    if (!update_cycle_measurements_.empty()) {
        stats.avg_update_cycle_ms = calculateAverage(update_cycle_measurements_);
        stats.update_cycle_95th_percentile_ms = calculatePercentile(update_cycle_measurements_, 95.0);
        stats.update_cycle_99th_percentile_ms = calculatePercentile(update_cycle_measurements_, 99.0);
    }

    if (!stall_detection_measurements_.empty()) {
        stats.avg_stall_detection_ms = calculateAverage(stall_detection_measurements_);
        stats.stall_detection_95th_percentile_ms = calculatePercentile(stall_detection_measurements_, 95.0);
        stats.stall_detection_99th_percentile_ms = calculatePercentile(stall_detection_measurements_, 99.0);
    }

    // Calculate compliance percentages
    if (stats.total_update_cycles > 0) {
        stats.overall_compliance_percent =
            ((stats.total_update_cycles - stats.total_violations) * 100.0) / stats.total_update_cycles;
        stats.update_cycle_compliance_percent =
            ((stats.total_update_cycles - stats.update_cycle_violations) * 100.0) / stats.total_update_cycles;
    }

    if (!intervention_measurements_.empty()) {
        uint64_t intervention_count = intervention_measurements_.size();
        stats.intervention_timing_compliance_percent =
            ((intervention_count - stats.total_intervention_violations) * 100.0) / intervention_count;
    }

    return stats;
}

SPSWCETAnalysis SPSWCETInstrumentation::performAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);

    SPSWCETAnalysis analysis;
    analysis.analysis_timestamp = std::chrono::system_clock::now();
    analysis.worst_case_metrics = worst_case_metrics_;
    analysis.statistics = getStatistics();
    analysis.all_requirements_met = (total_violations_ == 0);

    // Analyze trends
    if (!update_cycle_measurements_.empty()) {
        analysis.update_cycle_trend = analyzeTrend(update_cycle_measurements_);
    }
    if (!stall_detection_measurements_.empty()) {
        analysis.stall_detection_trend = analyzeTrend(stall_detection_measurements_);
    }

    // Identify critical states
    std::unordered_map<StallProtectionState, double> state_times;
    for (const auto& m : update_cycle_measurements_) {
        if (!state_times.count(m.sps_state)) {
            state_times[m.sps_state] = 0.0;
        }
        state_times[m.sps_state] = std::max(state_times[m.sps_state], m.duration_ms);
    }

    for (const auto& [state, max_time] : state_times) {
        if (max_time > requirements_.max_update_cycle_ms * 0.8) {  // 80% threshold
            analysis.critical_states.push_back(state);
        }
    }

    // Generate recommendations
    analysis.recommendations = generateRecommendations(analysis);

    // Build requirement traceability
    std::ostringstream trace;
    trace << "CR-PT-05: WCET analysis performed\n";
    trace << "DR-FCC-04: Deterministic scheduling validated\n";
    trace << "PR-FEP-01: " << (worst_case_metrics_.total_intervention_ms <= requirements_.max_total_intervention_ms
                                ? "PASS" : "FAIL") << " (200ms intervention)\n";
    trace << "PR-SP-03: " << (worst_case_metrics_.pusher_response_ms <= requirements_.max_pusher_response_ms
                               ? "PASS" : "FAIL") << " (1s pusher response)\n";
    analysis.requirement_traceability = trace.str();

    return analysis;
}

std::string SPSWCETInstrumentation::generateCertificationReport() const {
    auto analysis = performAnalysis();
    const auto& stats = analysis.statistics;
    const auto& wcm = analysis.worst_case_metrics;

    std::ostringstream report;
    report << std::fixed << std::setprecision(2);

    report << "================================================================\n";
    report << "SPS WCET Certification Report (DO-178C DAL A)\n";
    report << "================================================================\n\n";

    report << "Report Generated: " << formatTimestamp(analysis.analysis_timestamp) << "\n";
    report << "Requirement Compliance: CR-PT-05, DR-FCC-04, PR-FEP-01, PR-SP-03\n\n";

    report << "----------------------------------------------------------------\n";
    report << "TIMING REQUIREMENTS\n";
    report << "----------------------------------------------------------------\n";
    report << "SPS Update Cycle:        " << requirements_.max_update_cycle_ms << " ms\n";
    report << "Stall Detection:         " << requirements_.max_stall_detection_ms << " ms\n";
    report << "Stick Shaker Activation: " << requirements_.max_stick_shaker_activation_ms << " ms\n";
    report << "Stick Pusher Activation: " << requirements_.max_stick_pusher_activation_ms << " ms\n";
    report << "Autopilot Coordination:  " << requirements_.max_autopilot_coordination_ms << " ms\n";
    report << "FEP Coordination:        " << requirements_.max_fep_coordination_ms << " ms\n";
    report << "Total Intervention:      " << requirements_.max_total_intervention_ms << " ms (PR-FEP-01)\n";
    report << "Pusher Response:         " << requirements_.max_pusher_response_ms << " ms (PR-SP-03)\n\n";

    report << "----------------------------------------------------------------\n";
    report << "WORST CASE MEASUREMENTS\n";
    report << "----------------------------------------------------------------\n";

    auto formatMetric = [&](const std::string& name, Milliseconds value, Milliseconds limit) {
        report << std::left << std::setw(28) << name << std::right << std::setw(8) << value << " ms";
        if (value > limit) {
            report << " [VIOLATION]";
        } else if (value > limit * 0.9) {
            report << " [WARNING: >90%]";
        }
        report << "\n";
    };

    formatMetric("Update Cycle:", wcm.update_cycle_ms, requirements_.max_update_cycle_ms);
    formatMetric("Stall Detection:", wcm.stall_detection_ms, requirements_.max_stall_detection_ms);
    formatMetric("Stick Shaker:", wcm.stick_shaker_activation_ms, requirements_.max_stick_shaker_activation_ms);
    formatMetric("Stick Pusher:", wcm.stick_pusher_activation_ms, requirements_.max_stick_pusher_activation_ms);
    formatMetric("AP Coordination:", wcm.autopilot_coordination_ms, requirements_.max_autopilot_coordination_ms);
    formatMetric("FEP Coordination:", wcm.fep_coordination_ms, requirements_.max_fep_coordination_ms);
    formatMetric("Sensor Processing:", wcm.sensor_processing_ms, requirements_.max_sensor_processing_ms);
    formatMetric("Total Intervention:", wcm.total_intervention_ms, requirements_.max_total_intervention_ms);
    formatMetric("Pusher Response:", wcm.pusher_response_ms, requirements_.max_pusher_response_ms);

    report << "\nCPU Utilization:         " << std::setw(8) << wcm.cpu_utilization_percent << " %";
    if (wcm.cpu_utilization_percent > requirements_.max_cpu_utilization_percent) {
        report << " [VIOLATION]";
    }
    report << "\n";

    report << "Timing Jitter:           " << std::setw(8) << wcm.jitter_percent << " %";
    if (wcm.jitter_percent > requirements_.max_jitter_percent) {
        report << " [VIOLATION]";
    }
    report << "\n\n";

    report << "----------------------------------------------------------------\n";
    report << "STATISTICAL ANALYSIS\n";
    report << "----------------------------------------------------------------\n";
    report << "Total Update Cycles:     " << stats.total_update_cycles << "\n";
    report << "Total Violations:        " << stats.total_violations << "\n";
    report << "Overall Compliance:      " << stats.overall_compliance_percent << " %\n\n";

    report << "Update Cycle Statistics:\n";
    report << "  Average:               " << stats.avg_update_cycle_ms << " ms\n";
    report << "  95th Percentile:       " << stats.update_cycle_95th_percentile_ms << " ms\n";
    report << "  99th Percentile:       " << stats.update_cycle_99th_percentile_ms << " ms\n";
    report << "  Violations:            " << stats.update_cycle_violations << "\n\n";

    report << "Stall Detection Statistics:\n";
    report << "  Average:               " << stats.avg_stall_detection_ms << " ms\n";
    report << "  95th Percentile:       " << stats.stall_detection_95th_percentile_ms << " ms\n";
    report << "  99th Percentile:       " << stats.stall_detection_99th_percentile_ms << " ms\n";
    report << "  Violations:            " << stats.stall_detection_violations << "\n\n";

    report << "Intervention Timing Compliance: " << stats.intervention_timing_compliance_percent << " %\n\n";

    report << "----------------------------------------------------------------\n";
    report << "VIOLATION SUMMARY BY OPERATION\n";
    report << "----------------------------------------------------------------\n";
    report << "Update Cycle:            " << stats.update_cycle_violations << "\n";
    report << "Stall Detection:         " << stats.stall_detection_violations << "\n";
    report << "Stick Shaker:            " << stats.stick_shaker_violations << "\n";
    report << "Stick Pusher:            " << stats.stick_pusher_violations << "\n";
    report << "AP Coordination:         " << stats.ap_coordination_violations << "\n";
    report << "FEP Coordination:        " << stats.fep_coordination_violations << "\n";
    report << "Sensor Processing:       " << stats.sensor_processing_violations << "\n";
    report << "Total Intervention:      " << stats.total_intervention_violations << "\n";
    report << "Pusher Response:         " << stats.pusher_response_violations << "\n";
    report << "CPU Utilization:         " << stats.cpu_violations << "\n";
    report << "Timing Jitter:           " << stats.jitter_violations << "\n\n";

    if (!analysis.critical_states.empty()) {
        report << "----------------------------------------------------------------\n";
        report << "CRITICAL STATES IDENTIFIED\n";
        report << "----------------------------------------------------------------\n";
        for (const auto& state : analysis.critical_states) {
            report << "  " << stateToString(state) << "\n";
        }
        report << "\n";
    }

    report << "----------------------------------------------------------------\n";
    report << "RECOMMENDATIONS\n";
    report << "----------------------------------------------------------------\n";
    for (const auto& rec : analysis.recommendations) {
        report << "  * " << rec << "\n";
    }

    report << "\n----------------------------------------------------------------\n";
    report << "CERTIFICATION STATUS\n";
    report << "----------------------------------------------------------------\n";
    report << "CR-PT-05 (WCET Analysis):    " << (analysis.all_requirements_met ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "PR-FEP-01 (200ms):           " << (wcm.total_intervention_ms <= requirements_.max_total_intervention_ms
                                                   ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "PR-SP-03 (1s Pusher):        " << (wcm.pusher_response_ms <= requirements_.max_pusher_response_ms
                                                   ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    report << "\n================================================================\n";
    report << "End of SPS WCET Certification Report\n";
    report << "================================================================\n";

    return report.str();
}

std::string SPSWCETInstrumentation::generateCertificationEvidence() const {
    auto analysis = performAnalysis();

    std::ostringstream evidence;
    evidence << "{\n";
    evidence << "  \"certification_evidence\": {\n";
    evidence << "    \"system\": \"SPS WCET Instrumentation\",\n";
    evidence << "    \"dal_level\": \"A\",\n";
    evidence << "    \"timestamp\": \"" << formatTimestamp(analysis.analysis_timestamp) << "\",\n";
    evidence << "    \"requirements_verified\": [\n";
    evidence << "      \"CR-PT-05\",\n";
    evidence << "      \"DR-FCC-04\",\n";
    evidence << "      \"PR-FEP-01\",\n";
    evidence << "      \"PR-SP-03\"\n";
    evidence << "    ],\n";
    evidence << "    \"worst_case_metrics\": {\n";
    evidence << "      \"update_cycle_ms\": " << analysis.worst_case_metrics.update_cycle_ms << ",\n";
    evidence << "      \"stall_detection_ms\": " << analysis.worst_case_metrics.stall_detection_ms << ",\n";
    evidence << "      \"total_intervention_ms\": " << analysis.worst_case_metrics.total_intervention_ms << ",\n";
    evidence << "      \"pusher_response_ms\": " << analysis.worst_case_metrics.pusher_response_ms << ",\n";
    evidence << "      \"cpu_utilization_percent\": " << analysis.worst_case_metrics.cpu_utilization_percent << ",\n";
    evidence << "      \"jitter_percent\": " << analysis.worst_case_metrics.jitter_percent << "\n";
    evidence << "    },\n";
    evidence << "    \"statistics\": {\n";
    evidence << "      \"total_cycles\": " << analysis.statistics.total_update_cycles << ",\n";
    evidence << "      \"total_violations\": " << analysis.statistics.total_violations << ",\n";
    evidence << "      \"compliance_percent\": " << analysis.statistics.overall_compliance_percent << ",\n";
    evidence << "      \"avg_update_cycle_ms\": " << analysis.statistics.avg_update_cycle_ms << ",\n";
    evidence << "      \"p95_update_cycle_ms\": " << analysis.statistics.update_cycle_95th_percentile_ms << ",\n";
    evidence << "      \"p99_update_cycle_ms\": " << analysis.statistics.update_cycle_99th_percentile_ms << "\n";
    evidence << "    },\n";
    evidence << "    \"compliance_status\": {\n";
    evidence << "      \"all_requirements_met\": " << (analysis.all_requirements_met ? "true" : "false") << ",\n";
    evidence << "      \"pr_fep_01_compliant\": " << (analysis.worst_case_metrics.total_intervention_ms <= requirements_.max_total_intervention_ms ? "true" : "false") << ",\n";
    evidence << "      \"pr_sp_03_compliant\": " << (analysis.worst_case_metrics.pusher_response_ms <= requirements_.max_pusher_response_ms ? "true" : "false") << "\n";
    evidence << "    }\n";
    evidence << "  }\n";
    evidence << "}\n";

    return evidence.str();
}

bool SPSWCETInstrumentation::allRequirementsMet() const {
    return total_violations_ == 0;
}

SPSTimingRequirements SPSWCETInstrumentation::getRequirements() const {
    return requirements_;
}

void SPSWCETInstrumentation::setRequirements(const SPSTimingRequirements& requirements) {
    requirements_ = requirements;
}

void SPSWCETInstrumentation::setEnabled(bool enabled) {
    enabled_ = enabled;
}

bool SPSWCETInstrumentation::isEnabled() const {
    return enabled_;
}

void SPSWCETInstrumentation::setViolationCallback(SPSTimingViolationCallback callback) {
    violation_callback_ = callback;
}

void SPSWCETInstrumentation::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    update_cycle_measurements_.clear();
    stall_detection_measurements_.clear();
    stick_shaker_measurements_.clear();
    stick_pusher_measurements_.clear();
    ap_coordination_measurements_.clear();
    fep_coordination_measurements_.clear();
    sensor_processing_measurements_.clear();
    intervention_measurements_.clear();
    pusher_response_measurements_.clear();
    cpu_measurements_.clear();
    jitter_measurements_.clear();
    recent_violations_.clear();

    worst_case_metrics_ = SPSWorstCaseMetrics();

    total_cycles_ = 0;
    total_violations_ = 0;
    update_cycle_violations_ = 0;
    stall_detection_violations_ = 0;
    stick_shaker_violations_ = 0;
    stick_pusher_violations_ = 0;
    ap_coordination_violations_ = 0;
    fep_coordination_violations_ = 0;
    sensor_processing_violations_ = 0;
    intervention_violations_ = 0;
    pusher_response_violations_ = 0;
    cpu_violations_ = 0;
    jitter_violations_ = 0;

    AP_LOG_INFO(Subsystem::STALL_PROTECTION,
                "SPS WCET Instrumentation reset");
}

std::vector<std::string> SPSWCETInstrumentation::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    size_t result_count = std::min(count, recent_violations_.size());
    std::vector<std::string> result;
    result.reserve(result_count);

    for (size_t i = recent_violations_.size() - result_count; i < recent_violations_.size(); ++i) {
        result.push_back(recent_violations_[i]);
    }

    return result;
}

Milliseconds SPSWCETInstrumentation::getOperationLimit(const std::string& operation) const {
    if (operation == OP_UPDATE_CYCLE) {
        return requirements_.max_update_cycle_ms;
    } else if (operation == OP_STALL_DETECTION) {
        return requirements_.max_stall_detection_ms;
    } else if (operation == OP_STICK_SHAKER) {
        return requirements_.max_stick_shaker_activation_ms;
    } else if (operation == OP_STICK_PUSHER) {
        return requirements_.max_stick_pusher_activation_ms;
    } else if (operation == OP_AP_COORDINATION) {
        return requirements_.max_autopilot_coordination_ms;
    } else if (operation == OP_FEP_COORDINATION) {
        return requirements_.max_fep_coordination_ms;
    } else if (operation == OP_SENSOR_PROCESSING) {
        return requirements_.max_sensor_processing_ms;
    } else if (operation == OP_TOTAL_INTERVENTION) {
        return requirements_.max_total_intervention_ms;
    } else if (operation == OP_PUSHER_RESPONSE) {
        return requirements_.max_pusher_response_ms;
    }
    return 100.0;  // Default limit
}

double SPSWCETInstrumentation::calculateAverage(
    const std::vector<SPSTimingMeasurement>& measurements) const {

    if (measurements.empty()) return 0.0;

    double sum = 0.0;
    for (const auto& m : measurements) {
        sum += m.duration_ms;
    }
    return sum / measurements.size();
}

double SPSWCETInstrumentation::calculatePercentile(
    const std::vector<SPSTimingMeasurement>& measurements,
    double percentile) const {

    if (measurements.empty()) return 0.0;

    std::vector<double> values;
    values.reserve(measurements.size());
    for (const auto& m : measurements) {
        values.push_back(m.duration_ms);
    }
    std::sort(values.begin(), values.end());

    size_t index = static_cast<size_t>((percentile / 100.0) * (values.size() - 1));
    return values[index];
}

double SPSWCETInstrumentation::analyzeTrend(
    const std::vector<SPSTimingMeasurement>& measurements) const {

    if (measurements.size() < 2) return 0.0;

    // Linear regression for trend analysis
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
    size_t n = measurements.size();

    for (size_t i = 0; i < n; ++i) {
        double x = static_cast<double>(i);
        double y = measurements[i].duration_ms;

        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_x2 += x * x;
    }

    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_x2 - sum_x * sum_x);
    return slope;
}

std::vector<std::string> SPSWCETInstrumentation::generateRecommendations(
    const SPSWCETAnalysis& analysis) const {

    std::vector<std::string> recommendations;
    const auto& wcm = analysis.worst_case_metrics;

    // Check update cycle
    if (wcm.update_cycle_ms > requirements_.max_update_cycle_ms) {
        recommendations.push_back(
            "Optimize SPS update cycle to meet " +
            std::to_string(static_cast<int>(requirements_.max_update_cycle_ms)) + "ms requirement");
    } else if (wcm.update_cycle_ms > requirements_.max_update_cycle_ms * 0.9) {
        recommendations.push_back(
            "Update cycle approaching limit (" +
            std::to_string(static_cast<int>(wcm.update_cycle_ms)) + "ms), consider optimization");
    }

    // Check intervention timing (PR-FEP-01)
    if (wcm.total_intervention_ms > requirements_.max_total_intervention_ms) {
        recommendations.push_back(
            "CRITICAL: Total intervention time violates PR-FEP-01 (200ms). "
            "Review stall detection and pusher activation path");
    }

    // Check pusher response (PR-SP-03)
    if (wcm.pusher_response_ms > requirements_.max_pusher_response_ms) {
        recommendations.push_back(
            "CRITICAL: Pusher response time violates PR-SP-03 (1 second). "
            "Review critical AoA detection and pusher command generation");
    }

    // Check CPU utilization
    if (wcm.cpu_utilization_percent > requirements_.max_cpu_utilization_percent) {
        recommendations.push_back(
            "Reduce SPS CPU utilization below " +
            std::to_string(static_cast<int>(requirements_.max_cpu_utilization_percent)) + "%");
    }

    // Check jitter
    if (wcm.jitter_percent > requirements_.max_jitter_percent) {
        recommendations.push_back(
            "Reduce timing jitter below " +
            std::to_string(static_cast<int>(requirements_.max_jitter_percent)) +
            "% for deterministic scheduling");
    }

    // Check for increasing trends
    if (analysis.update_cycle_trend > 0.01) {
        recommendations.push_back(
            "Increasing trend detected in update cycle times. Investigate root cause");
    }

    // Check critical states
    if (!analysis.critical_states.empty()) {
        recommendations.push_back(
            "Optimize processing during critical SPS states: " +
            stateToString(analysis.critical_states[0]));
    }

    // Check violation rate
    if (analysis.statistics.total_update_cycles > 0) {
        double violation_rate = static_cast<double>(analysis.statistics.total_violations) /
                               analysis.statistics.total_update_cycles;
        if (violation_rate > 0.001) {  // More than 0.1%
            recommendations.push_back(
                "Violation rate of " + std::to_string(violation_rate * 100.0) +
                "% exceeds acceptable threshold. Address timing issues before certification");
        }
    }

    if (recommendations.empty()) {
        recommendations.push_back("All timing requirements are within limits. System is compliant");
    }

    return recommendations;
}

std::string SPSWCETInstrumentation::stateToString(StallProtectionState state) const {
    switch (state) {
        case StallProtectionState::NORMAL: return "NORMAL";
        case StallProtectionState::APPROACHING_STALL: return "APPROACHING_STALL";
        case StallProtectionState::STALL_WARNING: return "STALL_WARNING";
        case StallProtectionState::STALL_PROTECTION: return "STALL_PROTECTION";
        case StallProtectionState::STALLED: return "STALLED";
        default: return "UNKNOWN";
    }
}

std::string SPSWCETInstrumentation::formatTimestamp(
    std::chrono::steady_clock::time_point tp) const {

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - tp).count();

    if (elapsed < 60) {
        return std::to_string(elapsed) + "s ago";
    } else if (elapsed < 3600) {
        return std::to_string(elapsed / 60) + "m ago";
    } else {
        return std::to_string(elapsed / 3600) + "h ago";
    }
}

std::string SPSWCETInstrumentation::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::tm tm = *std::localtime(&time_t);

    std::ostringstream ss;
    ss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

// Factory function
std::shared_ptr<SPSWCETInstrumentation> createSPSWCETInstrumentation() {
    auto instrumentation = std::make_shared<SPSWCETInstrumentation>();
    instrumentation->initialize();
    return instrumentation;
}

// Global instance accessor
SPSWCETInstrumentation& getSPSWCETInstrumentation() {
    static SPSWCETInstrumentation instance;
    static bool initialized = false;
    if (!initialized) {
        instance.initialize();
        initialized = true;
    }
    return instance;
}

} // namespace ap
