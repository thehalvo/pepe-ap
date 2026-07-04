#include "control_law_wcet_instrumentation.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

ControlLawWCETInstrumentation::ControlLawWCETInstrumentation()
    : enabled_(true),
      total_executions_(0),
      total_violations_(0),
      pitch_violations_(0),
      roll_violations_(0),
      yaw_violations_(0),
      combined_violations_(0),
      pid_violations_(0),
      rate_limit_violations_(0),
      gain_lookup_violations_(0),
      fep_violations_(0),
      sps_violations_(0),
      cpu_violations_(0),
      jitter_violations_(0) {
}

StatusCode ControlLawWCETInstrumentation::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    pitch_measurements_.clear();
    roll_measurements_.clear();
    yaw_measurements_.clear();
    combined_measurements_.clear();
    pid_measurements_.clear();
    rate_limit_measurements_.clear();
    gain_lookup_measurements_.clear();
    fep_measurements_.clear();
    sps_measurements_.clear();
    cpu_measurements_.clear();
    jitter_measurements_.clear();
    branch_decisions_.clear();
    recent_violations_.clear();

    pitch_measurements_.reserve(MAX_MEASUREMENTS);
    roll_measurements_.reserve(MAX_MEASUREMENTS);
    yaw_measurements_.reserve(MAX_MEASUREMENTS);
    combined_measurements_.reserve(MAX_MEASUREMENTS);
    pid_measurements_.reserve(MAX_MEASUREMENTS);
    branch_decisions_.reserve(MAX_BRANCH_DECISIONS);

    worst_case_metrics_ = ControlLawWorstCaseMetrics();

    total_executions_ = 0;
    total_violations_ = 0;
    pitch_violations_ = 0;
    roll_violations_ = 0;
    yaw_violations_ = 0;
    combined_violations_ = 0;
    pid_violations_ = 0;
    rate_limit_violations_ = 0;
    gain_lookup_violations_ = 0;
    fep_violations_ = 0;
    sps_violations_ = 0;
    cpu_violations_ = 0;
    jitter_violations_ = 0;

    enabled_ = true;

    return StatusCode::SUCCESS;
}

ControlLawWCETInstrumentation::TimingScope::TimingScope(
    ControlLawWCETInstrumentation* instrumentation,
    ControlLawOperation operation,
    AutopilotMode mode,
    ControlLawFlightPhase phase,
    const std::string& control_law_name)
    : instrumentation_(instrumentation),
      operation_(operation),
      mode_(mode),
      phase_(phase),
      control_law_name_(control_law_name),
      start_time_(std::chrono::steady_clock::now()),
      completed_(false) {
}

ControlLawWCETInstrumentation::TimingScope::~TimingScope() {
    if (!completed_ && instrumentation_ && instrumentation_->isEnabled()) {
        complete();
    }
}

ControlLawWCETInstrumentation::TimingScope::TimingScope(TimingScope&& other) noexcept
    : instrumentation_(other.instrumentation_),
      operation_(other.operation_),
      mode_(other.mode_),
      phase_(other.phase_),
      control_law_name_(std::move(other.control_law_name_)),
      start_time_(other.start_time_),
      completed_(other.completed_) {
    other.instrumentation_ = nullptr;
    other.completed_ = true;
}

ControlLawWCETInstrumentation::TimingScope&
ControlLawWCETInstrumentation::TimingScope::operator=(TimingScope&& other) noexcept {
    if (this != &other) {
        if (!completed_ && instrumentation_) {
            complete();
        }
        instrumentation_ = other.instrumentation_;
        operation_ = other.operation_;
        mode_ = other.mode_;
        phase_ = other.phase_;
        control_law_name_ = std::move(other.control_law_name_);
        start_time_ = other.start_time_;
        completed_ = other.completed_;
        other.instrumentation_ = nullptr;
        other.completed_ = true;
    }
    return *this;
}

Milliseconds ControlLawWCETInstrumentation::TimingScope::getElapsedMs() const {
    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration<double, std::milli>(now - start_time_);
    return duration.count();
}

void ControlLawWCETInstrumentation::TimingScope::complete() {
    if (completed_ || !instrumentation_) {
        return;
    }

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration<double, std::milli>(end_time - start_time_);
    Milliseconds duration_ms = duration.count();

    ControlLawExecutionContext context;
    context.operation = operation_;
    context.autopilot_mode = mode_;
    context.flight_phase = phase_;
    context.control_law_name = control_law_name_;
    context.fep_active = false;
    context.sps_active = false;

    Milliseconds limit = instrumentation_->getOperationLimit(operation_);
    instrumentation_->recordMeasurement(operation_, duration_ms, context, limit);

    completed_ = true;
}

void ControlLawWCETInstrumentation::TimingScope::recordBranch(
    const std::string& branch_id,
    bool decision,
    const std::string& condition_expression) {
    if (instrumentation_) {
        instrumentation_->recordBranchDecision(
            control_law_name_, branch_id, decision, condition_expression);
    }
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startPitchControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::PITCH_EXECUTE, mode, phase, "PitchControlLaw");
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startRollControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::ROLL_EXECUTE, mode, phase, "RollControlLaw");
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startYawControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::YAW_EXECUTE, mode, phase, "YawControlLaw");
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startCombinedControlLawScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::COMBINED_EXECUTE, mode, phase, "ControlLawManager");
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startPIDComputationScope(
    const std::string& control_law_name,
    AutopilotMode mode,
    ControlLawFlightPhase phase) {
    ControlLawOperation op = ControlLawOperation::PITCH_PID_COMPUTATION;
    if (control_law_name == "RollControlLaw") {
        op = ControlLawOperation::ROLL_PID_COMPUTATION;
    } else if (control_law_name == "YawControlLaw") {
        op = ControlLawOperation::YAW_PID_COMPUTATION;
    }
    return TimingScope(this, op, mode, phase, control_law_name);
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startRateLimitingScope(
    const std::string& control_law_name,
    AutopilotMode mode,
    ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::RATE_LIMITING, mode, phase, control_law_name);
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startGainLookupScope(
    const std::string& control_law_name,
    AutopilotMode mode,
    ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::GAIN_LOOKUP, mode, phase, control_law_name);
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startFEPCoordinationScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::FEP_COORDINATION, mode, phase, "FEPCoordination");
}

ControlLawWCETInstrumentation::TimingScope
ControlLawWCETInstrumentation::startSPSCoordinationScope(AutopilotMode mode, ControlLawFlightPhase phase) {
    return TimingScope(this, ControlLawOperation::SPS_COORDINATION, mode, phase, "SPSCoordination");
}

void ControlLawWCETInstrumentation::recordCycleMeasurement(
    const ControlLawCycleMeasurement& measurement) {
    if (!enabled_) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    ControlLawExecutionContext context;
    context.autopilot_mode = measurement.mode;
    context.flight_phase = measurement.phase;

    context.operation = ControlLawOperation::PITCH_EXECUTE;
    context.control_law_name = "PitchControlLaw";
    recordMeasurement(ControlLawOperation::PITCH_EXECUTE,
                     measurement.pitch_control_law_ms,
                     context, requirements_.max_pitch_control_law_ms);

    context.operation = ControlLawOperation::ROLL_EXECUTE;
    context.control_law_name = "RollControlLaw";
    recordMeasurement(ControlLawOperation::ROLL_EXECUTE,
                     measurement.roll_control_law_ms,
                     context, requirements_.max_roll_control_law_ms);

    context.operation = ControlLawOperation::YAW_EXECUTE;
    context.control_law_name = "YawControlLaw";
    recordMeasurement(ControlLawOperation::YAW_EXECUTE,
                     measurement.yaw_control_law_ms,
                     context, requirements_.max_yaw_control_law_ms);

    context.operation = ControlLawOperation::COMBINED_EXECUTE;
    context.control_law_name = "ControlLawManager";
    recordMeasurement(ControlLawOperation::COMBINED_EXECUTE,
                     measurement.total_cycle_ms,
                     context, requirements_.max_combined_control_laws_ms);
}

void ControlLawWCETInstrumentation::recordBranchDecision(
    const std::string& function_name,
    const std::string& branch_id,
    bool decision,
    const std::string& condition_expression) {
    if (!enabled_) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    if (branch_decisions_.size() >= MAX_BRANCH_DECISIONS) {
        branch_decisions_.erase(branch_decisions_.begin(),
                               branch_decisions_.begin() + MAX_BRANCH_DECISIONS / 10);
    }

    ControlLawBranchDecision record;
    record.timestamp = std::chrono::steady_clock::now();
    record.function_name = function_name;
    record.branch_id = branch_id;
    record.decision = decision;
    record.condition_expression = condition_expression;

    branch_decisions_.push_back(record);
}

void ControlLawWCETInstrumentation::recordCPUUtilization(double cpu_percent) {
    if (!enabled_) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool meets_requirement = cpu_percent <= requirements_.max_cpu_utilization_percent;

    ControlLawTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = cpu_percent;
    measurement.requirement_met = meets_requirement;

    if (cpu_measurements_.size() >= MAX_MEASUREMENTS) {
        cpu_measurements_.erase(cpu_measurements_.begin(),
                               cpu_measurements_.begin() + MAX_MEASUREMENTS / 10);
    }
    cpu_measurements_.push_back(measurement);

    if (cpu_percent > worst_case_metrics_.cpu_utilization_percent) {
        worst_case_metrics_.cpu_utilization_percent = cpu_percent;
        worst_case_metrics_.cpu_timestamp = measurement.timestamp;
    }

    if (!meets_requirement) {
        cpu_violations_++;
        total_violations_++;

        std::stringstream ss;
        ss << "CPU violation: " << std::fixed << std::setprecision(1)
           << cpu_percent << "% exceeds limit of "
           << requirements_.max_cpu_utilization_percent << "%";
        if (recent_violations_.size() >= MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }
        recent_violations_.push_back(ss.str());
    }
}

void ControlLawWCETInstrumentation::recordJitter(double jitter_percent) {
    if (!enabled_) {
        return;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    bool meets_requirement = jitter_percent <= requirements_.max_jitter_percent;

    ControlLawTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = jitter_percent;
    measurement.requirement_met = meets_requirement;

    if (jitter_measurements_.size() >= MAX_MEASUREMENTS) {
        jitter_measurements_.erase(jitter_measurements_.begin(),
                                  jitter_measurements_.begin() + MAX_MEASUREMENTS / 10);
    }
    jitter_measurements_.push_back(measurement);

    if (jitter_percent > worst_case_metrics_.jitter_percent) {
        worst_case_metrics_.jitter_percent = jitter_percent;
        worst_case_metrics_.jitter_timestamp = measurement.timestamp;
    }

    if (!meets_requirement) {
        jitter_violations_++;
        total_violations_++;

        std::stringstream ss;
        ss << "Jitter violation: " << std::fixed << std::setprecision(2)
           << jitter_percent << "% exceeds limit of "
           << requirements_.max_jitter_percent << "%";
        if (recent_violations_.size() >= MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }
        recent_violations_.push_back(ss.str());
    }
}

void ControlLawWCETInstrumentation::recordMeasurement(
    ControlLawOperation operation,
    Milliseconds duration_ms,
    const ControlLawExecutionContext& context,
    Milliseconds limit_ms) {

    bool meets_requirement = duration_ms <= limit_ms;

    ControlLawTimingMeasurement measurement;
    measurement.timestamp = std::chrono::steady_clock::now();
    measurement.duration_ms = duration_ms;
    measurement.context = context;
    measurement.requirement_met = meets_requirement;

    std::vector<ControlLawTimingMeasurement>* target_vector = nullptr;
    std::atomic<uint64_t>* violation_counter = nullptr;

    switch (operation) {
        case ControlLawOperation::PITCH_EXECUTE:
            target_vector = &pitch_measurements_;
            violation_counter = &pitch_violations_;
            break;
        case ControlLawOperation::ROLL_EXECUTE:
            target_vector = &roll_measurements_;
            violation_counter = &roll_violations_;
            break;
        case ControlLawOperation::YAW_EXECUTE:
            target_vector = &yaw_measurements_;
            violation_counter = &yaw_violations_;
            break;
        case ControlLawOperation::COMBINED_EXECUTE:
            target_vector = &combined_measurements_;
            violation_counter = &combined_violations_;
            break;
        case ControlLawOperation::PITCH_PID_COMPUTATION:
        case ControlLawOperation::ROLL_PID_COMPUTATION:
        case ControlLawOperation::YAW_PID_COMPUTATION:
            target_vector = &pid_measurements_;
            violation_counter = &pid_violations_;
            break;
        case ControlLawOperation::RATE_LIMITING:
            target_vector = &rate_limit_measurements_;
            violation_counter = &rate_limit_violations_;
            break;
        case ControlLawOperation::GAIN_LOOKUP:
            target_vector = &gain_lookup_measurements_;
            violation_counter = &gain_lookup_violations_;
            break;
        case ControlLawOperation::FEP_COORDINATION:
            target_vector = &fep_measurements_;
            violation_counter = &fep_violations_;
            break;
        case ControlLawOperation::SPS_COORDINATION:
            target_vector = &sps_measurements_;
            violation_counter = &sps_violations_;
            break;
        default:
            return;
    }

    if (target_vector) {
        std::lock_guard<std::mutex> lock(mutex_);

        if (target_vector->size() >= MAX_MEASUREMENTS) {
            target_vector->erase(target_vector->begin(),
                                target_vector->begin() + MAX_MEASUREMENTS / 10);
        }
        target_vector->push_back(measurement);
    }

    total_executions_++;
    updateWorstCase(operation, duration_ms, context);

    if (!meets_requirement && violation_counter) {
        (*violation_counter)++;
        total_violations_++;

        std::stringstream ss;
        ss << operationToString(operation) << " violation: "
           << std::fixed << std::setprecision(3) << duration_ms
           << "ms exceeds limit of " << limit_ms << "ms"
           << " (mode=" << modeToString(context.autopilot_mode)
           << ", phase=" << phaseToString(context.flight_phase) << ")";

        std::lock_guard<std::mutex> lock(mutex_);
        if (recent_violations_.size() >= MAX_VIOLATIONS) {
            recent_violations_.erase(recent_violations_.begin());
        }
        recent_violations_.push_back(ss.str());

        if (violation_callback_) {
            violation_callback_(operation, duration_ms, limit_ms, context);
        }
    }
}

void ControlLawWCETInstrumentation::updateWorstCase(
    ControlLawOperation operation,
    Milliseconds duration_ms,
    const ControlLawExecutionContext& context) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto now = std::chrono::steady_clock::now();

    switch (operation) {
        case ControlLawOperation::PITCH_EXECUTE:
            if (duration_ms > worst_case_metrics_.pitch_control_law_ms) {
                worst_case_metrics_.pitch_control_law_ms = duration_ms;
                worst_case_metrics_.pitch_timestamp = now;
                worst_case_metrics_.pitch_worst_mode = context.autopilot_mode;
                worst_case_metrics_.pitch_worst_phase = context.flight_phase;
            }
            break;
        case ControlLawOperation::ROLL_EXECUTE:
            if (duration_ms > worst_case_metrics_.roll_control_law_ms) {
                worst_case_metrics_.roll_control_law_ms = duration_ms;
                worst_case_metrics_.roll_timestamp = now;
                worst_case_metrics_.roll_worst_mode = context.autopilot_mode;
                worst_case_metrics_.roll_worst_phase = context.flight_phase;
            }
            break;
        case ControlLawOperation::YAW_EXECUTE:
            if (duration_ms > worst_case_metrics_.yaw_control_law_ms) {
                worst_case_metrics_.yaw_control_law_ms = duration_ms;
                worst_case_metrics_.yaw_timestamp = now;
                worst_case_metrics_.yaw_worst_mode = context.autopilot_mode;
                worst_case_metrics_.yaw_worst_phase = context.flight_phase;
            }
            break;
        case ControlLawOperation::COMBINED_EXECUTE:
            if (duration_ms > worst_case_metrics_.combined_control_laws_ms) {
                worst_case_metrics_.combined_control_laws_ms = duration_ms;
                worst_case_metrics_.combined_timestamp = now;
            }
            break;
        case ControlLawOperation::PITCH_PID_COMPUTATION:
        case ControlLawOperation::ROLL_PID_COMPUTATION:
        case ControlLawOperation::YAW_PID_COMPUTATION:
            if (duration_ms > worst_case_metrics_.pid_computation_ms) {
                worst_case_metrics_.pid_computation_ms = duration_ms;
                worst_case_metrics_.pid_timestamp = now;
            }
            break;
        case ControlLawOperation::RATE_LIMITING:
            if (duration_ms > worst_case_metrics_.rate_limiting_ms) {
                worst_case_metrics_.rate_limiting_ms = duration_ms;
                worst_case_metrics_.rate_limit_timestamp = now;
            }
            break;
        case ControlLawOperation::GAIN_LOOKUP:
            if (duration_ms > worst_case_metrics_.gain_lookup_ms) {
                worst_case_metrics_.gain_lookup_ms = duration_ms;
                worst_case_metrics_.gain_lookup_timestamp = now;
            }
            break;
        case ControlLawOperation::FEP_COORDINATION:
            if (duration_ms > worst_case_metrics_.fep_coordination_ms) {
                worst_case_metrics_.fep_coordination_ms = duration_ms;
                worst_case_metrics_.fep_timestamp = now;
            }
            break;
        case ControlLawOperation::SPS_COORDINATION:
            if (duration_ms > worst_case_metrics_.sps_coordination_ms) {
                worst_case_metrics_.sps_coordination_ms = duration_ms;
                worst_case_metrics_.sps_timestamp = now;
            }
            break;
        default:
            break;
    }
}

Milliseconds ControlLawWCETInstrumentation::getOperationLimit(ControlLawOperation operation) const {
    switch (operation) {
        case ControlLawOperation::PITCH_EXECUTE:
            return requirements_.max_pitch_control_law_ms;
        case ControlLawOperation::ROLL_EXECUTE:
            return requirements_.max_roll_control_law_ms;
        case ControlLawOperation::YAW_EXECUTE:
            return requirements_.max_yaw_control_law_ms;
        case ControlLawOperation::COMBINED_EXECUTE:
            return requirements_.max_combined_control_laws_ms;
        case ControlLawOperation::PITCH_PID_COMPUTATION:
        case ControlLawOperation::ROLL_PID_COMPUTATION:
        case ControlLawOperation::YAW_PID_COMPUTATION:
            return requirements_.max_pid_computation_ms;
        case ControlLawOperation::RATE_LIMITING:
            return requirements_.max_rate_limiting_ms;
        case ControlLawOperation::GAIN_LOOKUP:
            return requirements_.max_gain_lookup_ms;
        case ControlLawOperation::FEP_COORDINATION:
            return requirements_.max_fep_coordination_ms;
        case ControlLawOperation::SPS_COORDINATION:
            return requirements_.max_sps_coordination_ms;
        default:
            return requirements_.max_total_fcc_cycle_ms;
    }
}

ControlLawWorstCaseMetrics ControlLawWCETInstrumentation::getWorstCaseMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return worst_case_metrics_;
}

ControlLawWCETStatistics ControlLawWCETInstrumentation::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ControlLawWCETStatistics stats;
    stats.total_executions = total_executions_;
    stats.total_violations = total_violations_;
    stats.pitch_violations = pitch_violations_;
    stats.roll_violations = roll_violations_;
    stats.yaw_violations = yaw_violations_;
    stats.combined_violations = combined_violations_;
    stats.pid_violations = pid_violations_;
    stats.rate_limit_violations = rate_limit_violations_;
    stats.gain_lookup_violations = gain_lookup_violations_;
    stats.fep_violations = fep_violations_;
    stats.sps_violations = sps_violations_;
    stats.cpu_violations = cpu_violations_;
    stats.jitter_violations = jitter_violations_;

    stats.avg_pitch_ms = calculateAverage(pitch_measurements_);
    stats.avg_roll_ms = calculateAverage(roll_measurements_);
    stats.avg_yaw_ms = calculateAverage(yaw_measurements_);
    stats.avg_combined_ms = calculateAverage(combined_measurements_);

    stats.pitch_95th_percentile_ms = calculatePercentile(pitch_measurements_, 95.0);
    stats.pitch_99th_percentile_ms = calculatePercentile(pitch_measurements_, 99.0);
    stats.roll_95th_percentile_ms = calculatePercentile(roll_measurements_, 95.0);
    stats.roll_99th_percentile_ms = calculatePercentile(roll_measurements_, 99.0);
    stats.yaw_95th_percentile_ms = calculatePercentile(yaw_measurements_, 95.0);
    stats.yaw_99th_percentile_ms = calculatePercentile(yaw_measurements_, 99.0);
    stats.combined_95th_percentile_ms = calculatePercentile(combined_measurements_, 95.0);
    stats.combined_99th_percentile_ms = calculatePercentile(combined_measurements_, 99.0);

    uint64_t total = total_executions_;
    uint64_t violations = total_violations_;
    stats.overall_compliance_percent = total > 0 ?
        (1.0 - static_cast<double>(violations) / static_cast<double>(total)) * 100.0 : 100.0;

    uint64_t pitch_total = pitch_measurements_.size();
    stats.pitch_compliance_percent = pitch_total > 0 ?
        (1.0 - static_cast<double>(pitch_violations_) / static_cast<double>(pitch_total)) * 100.0 : 100.0;

    uint64_t roll_total = roll_measurements_.size();
    stats.roll_compliance_percent = roll_total > 0 ?
        (1.0 - static_cast<double>(roll_violations_) / static_cast<double>(roll_total)) * 100.0 : 100.0;

    uint64_t yaw_total = yaw_measurements_.size();
    stats.yaw_compliance_percent = yaw_total > 0 ?
        (1.0 - static_cast<double>(yaw_violations_) / static_cast<double>(yaw_total)) * 100.0 : 100.0;

    for (const auto& m : combined_measurements_) {
        stats.avg_time_by_mode[m.context.autopilot_mode] += m.duration_ms;
        stats.avg_time_by_phase[m.context.flight_phase] += m.duration_ms;
    }

    std::map<AutopilotMode, uint64_t> mode_counts;
    std::map<ControlLawFlightPhase, uint64_t> phase_counts;
    for (const auto& m : combined_measurements_) {
        mode_counts[m.context.autopilot_mode]++;
        phase_counts[m.context.flight_phase]++;
    }
    for (auto& kv : stats.avg_time_by_mode) {
        if (mode_counts[kv.first] > 0) {
            kv.second /= mode_counts[kv.first];
        }
    }
    for (auto& kv : stats.avg_time_by_phase) {
        if (phase_counts[kv.first] > 0) {
            kv.second /= phase_counts[kv.first];
        }
    }

    return stats;
}

ControlLawWCETAnalysis ControlLawWCETInstrumentation::performAnalysis() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ControlLawWCETAnalysis analysis;
    analysis.analysis_timestamp = std::chrono::system_clock::now();
    analysis.worst_case_metrics = worst_case_metrics_;

    ControlLawWCETStatistics stats;
    stats.total_executions = total_executions_;
    stats.total_violations = total_violations_;
    stats.pitch_violations = pitch_violations_;
    stats.roll_violations = roll_violations_;
    stats.yaw_violations = yaw_violations_;
    stats.combined_violations = combined_violations_;
    stats.avg_pitch_ms = calculateAverage(pitch_measurements_);
    stats.avg_roll_ms = calculateAverage(roll_measurements_);
    stats.avg_yaw_ms = calculateAverage(yaw_measurements_);
    stats.avg_combined_ms = calculateAverage(combined_measurements_);
    stats.pitch_95th_percentile_ms = calculatePercentile(pitch_measurements_, 95.0);
    stats.pitch_99th_percentile_ms = calculatePercentile(pitch_measurements_, 99.0);
    stats.roll_95th_percentile_ms = calculatePercentile(roll_measurements_, 95.0);
    stats.roll_99th_percentile_ms = calculatePercentile(roll_measurements_, 99.0);
    stats.yaw_95th_percentile_ms = calculatePercentile(yaw_measurements_, 95.0);
    stats.yaw_99th_percentile_ms = calculatePercentile(yaw_measurements_, 99.0);
    stats.combined_95th_percentile_ms = calculatePercentile(combined_measurements_, 95.0);
    stats.combined_99th_percentile_ms = calculatePercentile(combined_measurements_, 99.0);

    uint64_t total = total_executions_;
    uint64_t violations = total_violations_;
    stats.overall_compliance_percent = total > 0 ?
        (1.0 - static_cast<double>(violations) / static_cast<double>(total)) * 100.0 : 100.0;

    analysis.statistics = stats;

    analysis.pitch_trend = analyzeTrend(pitch_measurements_);
    analysis.roll_trend = analyzeTrend(roll_measurements_);
    analysis.yaw_trend = analyzeTrend(yaw_measurements_);
    analysis.combined_trend = analyzeTrend(combined_measurements_);

    analysis.all_requirements_met = (total_violations_ == 0);

    std::map<AutopilotMode, double> mode_worst;
    std::map<ControlLawFlightPhase, double> phase_worst;
    for (const auto& m : combined_measurements_) {
        if (m.duration_ms > mode_worst[m.context.autopilot_mode]) {
            mode_worst[m.context.autopilot_mode] = m.duration_ms;
        }
        if (m.duration_ms > phase_worst[m.context.flight_phase]) {
            phase_worst[m.context.flight_phase] = m.duration_ms;
        }
    }

    for (const auto& kv : mode_worst) {
        if (kv.second > requirements_.max_combined_control_laws_ms * 0.8) {
            analysis.critical_modes.push_back(kv.first);
        }
    }
    for (const auto& kv : phase_worst) {
        if (kv.second > requirements_.max_combined_control_laws_ms * 0.8) {
            analysis.critical_phases.push_back(kv.first);
        }
    }

    analysis.recommendations = generateRecommendations(analysis);

    std::stringstream trace;
    trace << "DR-FCC-04: Deterministic real time scheduling with WCET analysis\n";
    trace << "CR-PT-05: Worst case execution time analysis for time critical functions\n";
    trace << "PR-FCC-01: FCC iteration cycle within 20ms\n";
    trace << "FR-FCC-03: Actuator commands at 50Hz nominal rate\n";
    trace << "CR-SW-01: MC/DC coverage for DAL A (branch decisions tracked)\n";
    analysis.requirement_traceability = trace.str();

    return analysis;
}

std::string ControlLawWCETInstrumentation::generateCertificationReport() const {
    auto analysis = performAnalysis();

    std::stringstream report;
    report << "=======================================================================\n";
    report << "CONTROL LAW WCET CERTIFICATION REPORT\n";
    report << "DO-178C Compliance Evidence for DR-FCC-04\n";
    report << "=======================================================================\n\n";

    report << "Report Generated: " << formatTimestamp(analysis.analysis_timestamp) << "\n\n";

    report << "REQUIREMENT TRACEABILITY:\n";
    report << analysis.requirement_traceability << "\n";

    report << "TIMING REQUIREMENTS:\n";
    report << "  Pitch Control Law:      " << requirements_.max_pitch_control_law_ms << " ms\n";
    report << "  Roll Control Law:       " << requirements_.max_roll_control_law_ms << " ms\n";
    report << "  Yaw Control Law:        " << requirements_.max_yaw_control_law_ms << " ms\n";
    report << "  Combined Control Laws:  " << requirements_.max_combined_control_laws_ms << " ms\n";
    report << "  PID Computation:        " << requirements_.max_pid_computation_ms << " ms\n";
    report << "  Rate Limiting:          " << requirements_.max_rate_limiting_ms << " ms\n";
    report << "  Total FCC Cycle:        " << requirements_.max_total_fcc_cycle_ms << " ms\n";
    report << "  CPU Utilization:        " << requirements_.max_cpu_utilization_percent << "%\n";
    report << "  Timing Jitter:          " << requirements_.max_jitter_percent << "%\n\n";

    report << "WORST CASE EXECUTION TIMES:\n";
    report << std::fixed << std::setprecision(3);
    report << "  Pitch Control Law:      " << analysis.worst_case_metrics.pitch_control_law_ms << " ms";
    report << " (Mode: " << modeToString(analysis.worst_case_metrics.pitch_worst_mode);
    report << ", Phase: " << phaseToString(analysis.worst_case_metrics.pitch_worst_phase) << ")\n";
    report << "  Roll Control Law:       " << analysis.worst_case_metrics.roll_control_law_ms << " ms";
    report << " (Mode: " << modeToString(analysis.worst_case_metrics.roll_worst_mode);
    report << ", Phase: " << phaseToString(analysis.worst_case_metrics.roll_worst_phase) << ")\n";
    report << "  Yaw Control Law:        " << analysis.worst_case_metrics.yaw_control_law_ms << " ms";
    report << " (Mode: " << modeToString(analysis.worst_case_metrics.yaw_worst_mode);
    report << ", Phase: " << phaseToString(analysis.worst_case_metrics.yaw_worst_phase) << ")\n";
    report << "  Combined Control Laws:  " << analysis.worst_case_metrics.combined_control_laws_ms << " ms\n";
    report << "  PID Computation:        " << analysis.worst_case_metrics.pid_computation_ms << " ms\n";
    report << "  Rate Limiting:          " << analysis.worst_case_metrics.rate_limiting_ms << " ms\n";
    report << "  Gain Lookup:            " << analysis.worst_case_metrics.gain_lookup_ms << " ms\n";
    report << "  FEP Coordination:       " << analysis.worst_case_metrics.fep_coordination_ms << " ms\n";
    report << "  SPS Coordination:       " << analysis.worst_case_metrics.sps_coordination_ms << " ms\n";
    report << "  CPU Utilization:        " << analysis.worst_case_metrics.cpu_utilization_percent << "%\n";
    report << "  Timing Jitter:          " << analysis.worst_case_metrics.jitter_percent << "%\n\n";

    report << "STATISTICAL ANALYSIS:\n";
    report << "  Total Executions:       " << analysis.statistics.total_executions << "\n";
    report << "  Total Violations:       " << analysis.statistics.total_violations << "\n";
    report << "  Overall Compliance:     " << std::setprecision(2)
           << analysis.statistics.overall_compliance_percent << "%\n\n";

    report << "  Average Times:\n";
    report << std::setprecision(3);
    report << "    Pitch:   " << analysis.statistics.avg_pitch_ms << " ms\n";
    report << "    Roll:    " << analysis.statistics.avg_roll_ms << " ms\n";
    report << "    Yaw:     " << analysis.statistics.avg_yaw_ms << " ms\n";
    report << "    Combined:" << analysis.statistics.avg_combined_ms << " ms\n\n";

    report << "  95th Percentile:\n";
    report << "    Pitch:   " << analysis.statistics.pitch_95th_percentile_ms << " ms\n";
    report << "    Roll:    " << analysis.statistics.roll_95th_percentile_ms << " ms\n";
    report << "    Yaw:     " << analysis.statistics.yaw_95th_percentile_ms << " ms\n";
    report << "    Combined:" << analysis.statistics.combined_95th_percentile_ms << " ms\n\n";

    report << "  99th Percentile:\n";
    report << "    Pitch:   " << analysis.statistics.pitch_99th_percentile_ms << " ms\n";
    report << "    Roll:    " << analysis.statistics.roll_99th_percentile_ms << " ms\n";
    report << "    Yaw:     " << analysis.statistics.yaw_99th_percentile_ms << " ms\n";
    report << "    Combined:" << analysis.statistics.combined_99th_percentile_ms << " ms\n\n";

    report << "TREND ANALYSIS:\n";
    report << std::setprecision(4);
    report << "  Pitch trend:    " << (analysis.pitch_trend >= 0 ? "+" : "")
           << analysis.pitch_trend << " ms/1000 samples\n";
    report << "  Roll trend:     " << (analysis.roll_trend >= 0 ? "+" : "")
           << analysis.roll_trend << " ms/1000 samples\n";
    report << "  Yaw trend:      " << (analysis.yaw_trend >= 0 ? "+" : "")
           << analysis.yaw_trend << " ms/1000 samples\n";
    report << "  Combined trend: " << (analysis.combined_trend >= 0 ? "+" : "")
           << analysis.combined_trend << " ms/1000 samples\n\n";

    if (!analysis.critical_modes.empty()) {
        report << "CRITICAL MODES (approaching limits):\n";
        for (const auto& mode : analysis.critical_modes) {
            report << "  " << modeToString(mode) << "\n";
        }
        report << "\n";
    }

    if (!analysis.critical_phases.empty()) {
        report << "CRITICAL FLIGHT PHASES (approaching limits):\n";
        for (const auto& phase : analysis.critical_phases) {
            report << "  " << phaseToString(phase) << "\n";
        }
        report << "\n";
    }

    report << "COMPLIANCE STATUS:\n";
    report << "  DR-FCC-04: " << (analysis.all_requirements_met ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  PR-FCC-01: " << (analysis.worst_case_metrics.combined_control_laws_ms <=
                                  requirements_.max_total_fcc_cycle_ms ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "  PR-FCC-05: " << (analysis.worst_case_metrics.cpu_utilization_percent <=
                                  requirements_.max_cpu_utilization_percent ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    if (!analysis.recommendations.empty()) {
        report << "RECOMMENDATIONS:\n";
        for (const auto& rec : analysis.recommendations) {
            report << "  * " << rec << "\n";
        }
    }

    report << "\n=======================================================================\n";
    report << "END OF REPORT\n";
    report << "=======================================================================\n";

    return report.str();
}

std::string ControlLawWCETInstrumentation::generateCertificationEvidence() const {
    auto analysis = performAnalysis();

    std::stringstream evidence;
    evidence << "{\n";
    evidence << "  \"certification_type\": \"DO-178C WCET Evidence\",\n";
    evidence << "  \"requirement\": \"DR-FCC-04\",\n";
    evidence << "  \"component\": \"Control Laws (Pitch, Roll, Yaw)\",\n";
    evidence << "  \"dal_level\": \"A\",\n";
    evidence << "  \"timestamp\": \"" << formatTimestamp(analysis.analysis_timestamp) << "\",\n";
    evidence << "  \"compliant\": " << (analysis.all_requirements_met ? "true" : "false") << ",\n";
    evidence << "  \"worst_case_times_ms\": {\n";
    evidence << "    \"pitch\": " << std::fixed << std::setprecision(3)
             << analysis.worst_case_metrics.pitch_control_law_ms << ",\n";
    evidence << "    \"roll\": " << analysis.worst_case_metrics.roll_control_law_ms << ",\n";
    evidence << "    \"yaw\": " << analysis.worst_case_metrics.yaw_control_law_ms << ",\n";
    evidence << "    \"combined\": " << analysis.worst_case_metrics.combined_control_laws_ms << "\n";
    evidence << "  },\n";
    evidence << "  \"requirements_ms\": {\n";
    evidence << "    \"pitch\": " << requirements_.max_pitch_control_law_ms << ",\n";
    evidence << "    \"roll\": " << requirements_.max_roll_control_law_ms << ",\n";
    evidence << "    \"yaw\": " << requirements_.max_yaw_control_law_ms << ",\n";
    evidence << "    \"combined\": " << requirements_.max_combined_control_laws_ms << ",\n";
    evidence << "    \"total_fcc_cycle\": " << requirements_.max_total_fcc_cycle_ms << "\n";
    evidence << "  },\n";
    evidence << "  \"statistics\": {\n";
    evidence << "    \"total_executions\": " << analysis.statistics.total_executions << ",\n";
    evidence << "    \"total_violations\": " << analysis.statistics.total_violations << ",\n";
    evidence << "    \"compliance_percent\": " << std::setprecision(2)
             << analysis.statistics.overall_compliance_percent << "\n";
    evidence << "  },\n";
    evidence << "  \"branch_decisions_tracked\": " << branch_decisions_.size() << "\n";
    evidence << "}\n";

    return evidence.str();
}

std::string ControlLawWCETInstrumentation::generateBranchCoverageReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream report;
    report << "CONTROL LAW BRANCH COVERAGE REPORT (CR-SW-01 MC/DC)\n";
    report << "===================================================\n\n";

    std::map<std::string, std::map<std::string, std::pair<bool, bool>>> branch_coverage;

    for (const auto& decision : branch_decisions_) {
        auto& branch = branch_coverage[decision.function_name][decision.branch_id];
        if (decision.decision) {
            branch.first = true;
        } else {
            branch.second = true;
        }
    }

    size_t total_branches = 0;
    size_t covered_branches = 0;

    for (const auto& func : branch_coverage) {
        report << "Function: " << func.first << "\n";
        for (const auto& branch : func.second) {
            total_branches++;
            bool true_covered = branch.second.first;
            bool false_covered = branch.second.second;
            bool fully_covered = true_covered && false_covered;
            if (fully_covered) {
                covered_branches++;
            }

            report << "  Branch " << branch.first << ": ";
            report << "True=" << (true_covered ? "Y" : "N") << " ";
            report << "False=" << (false_covered ? "Y" : "N") << " ";
            report << "[" << (fully_covered ? "COVERED" : "PARTIAL") << "]\n";
        }
        report << "\n";
    }

    report << "SUMMARY:\n";
    report << "  Total Branches: " << total_branches << "\n";
    report << "  Fully Covered:  " << covered_branches << "\n";
    report << "  Coverage:       " << std::fixed << std::setprecision(1)
           << (total_branches > 0 ? (100.0 * covered_branches / total_branches) : 100.0) << "%\n";
    report << "  Total Decisions Recorded: " << branch_decisions_.size() << "\n";

    return report.str();
}

bool ControlLawWCETInstrumentation::allRequirementsMet() const {
    return total_violations_ == 0;
}

ControlLawTimingRequirements ControlLawWCETInstrumentation::getRequirements() const {
    return requirements_;
}

void ControlLawWCETInstrumentation::setRequirements(const ControlLawTimingRequirements& requirements) {
    requirements_ = requirements;
}

void ControlLawWCETInstrumentation::setEnabled(bool enabled) {
    enabled_ = enabled;
}

bool ControlLawWCETInstrumentation::isEnabled() const {
    return enabled_;
}

void ControlLawWCETInstrumentation::setViolationCallback(ControlLawViolationCallback callback) {
    violation_callback_ = callback;
}

void ControlLawWCETInstrumentation::reset() {
    std::lock_guard<std::mutex> lock(mutex_);

    pitch_measurements_.clear();
    roll_measurements_.clear();
    yaw_measurements_.clear();
    combined_measurements_.clear();
    pid_measurements_.clear();
    rate_limit_measurements_.clear();
    gain_lookup_measurements_.clear();
    fep_measurements_.clear();
    sps_measurements_.clear();
    cpu_measurements_.clear();
    jitter_measurements_.clear();
    branch_decisions_.clear();
    recent_violations_.clear();

    worst_case_metrics_ = ControlLawWorstCaseMetrics();

    total_executions_ = 0;
    total_violations_ = 0;
    pitch_violations_ = 0;
    roll_violations_ = 0;
    yaw_violations_ = 0;
    combined_violations_ = 0;
    pid_violations_ = 0;
    rate_limit_violations_ = 0;
    gain_lookup_violations_ = 0;
    fep_violations_ = 0;
    sps_violations_ = 0;
    cpu_violations_ = 0;
    jitter_violations_ = 0;
}

std::vector<std::string> ControlLawWCETInstrumentation::getRecentViolations(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    size_t start = recent_violations_.size() > count ? recent_violations_.size() - count : 0;
    return std::vector<std::string>(recent_violations_.begin() + start, recent_violations_.end());
}

std::vector<ControlLawBranchDecision> ControlLawWCETInstrumentation::getBranchDecisions() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return branch_decisions_;
}

ControlLawWCETInstrumentation& ControlLawWCETInstrumentation::getInstance() {
    static ControlLawWCETInstrumentation instance;
    return instance;
}

double ControlLawWCETInstrumentation::calculateAverage(
    const std::vector<ControlLawTimingMeasurement>& measurements) const {
    if (measurements.empty()) {
        return 0.0;
    }

    double sum = 0.0;
    for (const auto& m : measurements) {
        sum += m.duration_ms;
    }
    return sum / measurements.size();
}

double ControlLawWCETInstrumentation::calculatePercentile(
    const std::vector<ControlLawTimingMeasurement>& measurements,
    double percentile) const {
    if (measurements.empty()) {
        return 0.0;
    }

    std::vector<double> values;
    values.reserve(measurements.size());
    for (const auto& m : measurements) {
        values.push_back(m.duration_ms);
    }
    std::sort(values.begin(), values.end());

    size_t index = static_cast<size_t>((percentile / 100.0) * (values.size() - 1));
    return values[index];
}

double ControlLawWCETInstrumentation::analyzeTrend(
    const std::vector<ControlLawTimingMeasurement>& measurements) const {
    if (measurements.size() < 100) {
        return 0.0;
    }

    size_t n = measurements.size();
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_xx = 0.0;

    for (size_t i = 0; i < n; i++) {
        double x = static_cast<double>(i);
        double y = measurements[i].duration_ms;
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_xx += x * x;
    }

    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
    return slope * 1000.0;
}

std::vector<std::string> ControlLawWCETInstrumentation::generateRecommendations(
    const ControlLawWCETAnalysis& analysis) const {
    std::vector<std::string> recommendations;

    if (analysis.pitch_trend > 0.01) {
        recommendations.push_back("Pitch control law execution time is trending upward. Consider profiling for optimization opportunities.");
    }
    if (analysis.roll_trend > 0.01) {
        recommendations.push_back("Roll control law execution time is trending upward. Consider profiling for optimization opportunities.");
    }
    if (analysis.yaw_trend > 0.01) {
        recommendations.push_back("Yaw control law execution time is trending upward. Consider profiling for optimization opportunities.");
    }

    if (analysis.worst_case_metrics.pitch_control_law_ms > requirements_.max_pitch_control_law_ms * 0.9) {
        recommendations.push_back("Pitch control law WCET is approaching limit. Review computational complexity.");
    }
    if (analysis.worst_case_metrics.roll_control_law_ms > requirements_.max_roll_control_law_ms * 0.9) {
        recommendations.push_back("Roll control law WCET is approaching limit. Review computational complexity.");
    }
    if (analysis.worst_case_metrics.yaw_control_law_ms > requirements_.max_yaw_control_law_ms * 0.9) {
        recommendations.push_back("Yaw control law WCET is approaching limit. Review computational complexity.");
    }

    if (analysis.worst_case_metrics.cpu_utilization_percent > requirements_.max_cpu_utilization_percent * 0.85) {
        recommendations.push_back("CPU utilization is approaching 70% limit. Consider load balancing or optimization.");
    }

    if (analysis.worst_case_metrics.jitter_percent > requirements_.max_jitter_percent * 0.8) {
        recommendations.push_back("Timing jitter is approaching 5% limit. Review scheduling priority and interrupt handling.");
    }

    if (!analysis.critical_modes.empty()) {
        recommendations.push_back("Critical autopilot modes identified. Consider mode-specific optimization.");
    }

    if (!analysis.critical_phases.empty()) {
        recommendations.push_back("Critical flight phases identified. Review phase-specific code paths.");
    }

    if (recommendations.empty()) {
        recommendations.push_back("All timing requirements met with adequate margin.");
    }

    return recommendations;
}

std::string ControlLawWCETInstrumentation::operationToString(ControlLawOperation operation) const {
    switch (operation) {
        case ControlLawOperation::PITCH_EXECUTE: return "PitchControlLaw::execute";
        case ControlLawOperation::ROLL_EXECUTE: return "RollControlLaw::execute";
        case ControlLawOperation::YAW_EXECUTE: return "YawControlLaw::execute";
        case ControlLawOperation::COMBINED_EXECUTE: return "ControlLawManager::executeAll";
        case ControlLawOperation::PITCH_PID_COMPUTATION: return "PitchPIDComputation";
        case ControlLawOperation::ROLL_PID_COMPUTATION: return "RollPIDComputation";
        case ControlLawOperation::YAW_PID_COMPUTATION: return "YawPIDComputation";
        case ControlLawOperation::RATE_LIMITING: return "RateLimiting";
        case ControlLawOperation::GAIN_LOOKUP: return "GainLookup";
        case ControlLawOperation::FEP_COORDINATION: return "FEPCoordination";
        case ControlLawOperation::SPS_COORDINATION: return "SPSCoordination";
        case ControlLawOperation::COMMAND_VALIDATION: return "CommandValidation";
        case ControlLawOperation::CROSS_CHANNEL_COORD: return "CrossChannelCoordination";
        default: return "Unknown";
    }
}

std::string ControlLawWCETInstrumentation::modeToString(AutopilotMode mode) const {
    switch (mode) {
        case AutopilotMode::NONE: return "NONE";
        case AutopilotMode::ALTITUDE_HOLD: return "ALTITUDE_HOLD";
        case AutopilotMode::HEADING_HOLD: return "HEADING_HOLD";
        case AutopilotMode::APPROACH: return "APPROACH";
        case AutopilotMode::GO_AROUND: return "GO_AROUND";
        case AutopilotMode::CLIMB: return "CLIMB";
        case AutopilotMode::DESCENT: return "DESCENT";
        default: return "UNKNOWN";
    }
}

std::string ControlLawWCETInstrumentation::phaseToString(ControlLawFlightPhase phase) const {
    switch (phase) {
        case ControlLawFlightPhase::TAKEOFF: return "TAKEOFF";
        case ControlLawFlightPhase::CLIMB: return "CLIMB";
        case ControlLawFlightPhase::CRUISE: return "CRUISE";
        case ControlLawFlightPhase::DESCENT: return "DESCENT";
        case ControlLawFlightPhase::APPROACH: return "APPROACH";
        case ControlLawFlightPhase::LANDING: return "LANDING";
        case ControlLawFlightPhase::GO_AROUND: return "GO_AROUND";
        default: return "UNKNOWN";
    }
}

std::string ControlLawWCETInstrumentation::formatTimestamp(
    std::chrono::steady_clock::time_point tp) const {
    auto sys_time = std::chrono::system_clock::now() +
        std::chrono::duration_cast<std::chrono::system_clock::duration>(
            tp - std::chrono::steady_clock::now());
    return formatTimestamp(sys_time);
}

std::string ControlLawWCETInstrumentation::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {
    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::tm tm_buf;
    localtime_r(&time_t, &tm_buf);

    std::stringstream ss;
    ss << std::put_time(&tm_buf, "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::shared_ptr<ControlLawWCETInstrumentation> createControlLawWCETInstrumentation() {
    auto instance = std::make_shared<ControlLawWCETInstrumentation>();
    instance->initialize();
    return instance;
}

} // namespace ap
