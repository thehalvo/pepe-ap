#include "transient_disruption_validator.h"
#include <cmath>
#include <algorithm>
#include <iomanip>
#include <sstream>

namespace ap {

TransientDisruptionValidator::TransientDisruptionValidator() {
    // Initialize with default configuration
}

StatusCode TransientDisruptionValidator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Load DO-178C constraints
    loadDO178CConstraints();

    // Clear any existing data
    active_violations_.clear();
    violation_history_.clear();
    historical_reports_.clear();
    current_results_.clear();

    return StatusCode::SUCCESS;
}

void TransientDisruptionValidator::loadDO178CConstraints() {
    constraints_.clear();

    // Rate constraints for control surfaces
    constraints_.push_back(createRateConstraint(
        "FCC-1.3.5.1", "elevator", DO178C_ELEVATOR_RATE_LIMIT, true));
    constraints_.push_back(createRateConstraint(
        "FCC-1.3.5.2", "aileron", DO178C_AILERON_RATE_LIMIT, true));
    constraints_.push_back(createRateConstraint(
        "FCC-1.3.5.3", "rudder", DO178C_RUDDER_RATE_LIMIT, true));
    constraints_.push_back(createRateConstraint(
        "FCC-1.3.5.4", "throttle", DO178C_THROTTLE_RATE_LIMIT, true));

    // Duration constraint
    constraints_.push_back({
        "FCC-1.3.5.5",
        TransientConstraint::DURATION_CONSTRAINT,
        DO178C_MAX_TRANSIENT_DURATION,
        true,
        [](const ControlCommands& initial, const ControlCommands& current, Milliseconds elapsed) {
            return elapsed;
        }
    });

    // Settling time constraint
    constraints_.push_back({
        "FCC-1.3.5.6",
        TransientConstraint::SETTLING_CONSTRAINT,
        DO178C_MAX_SETTLING_TIME,
        false,
        [](const ControlCommands& initial, const ControlCommands& current, Milliseconds elapsed) {
            // This will be evaluated at the end
            return elapsed;
        }
    });

    // Attitude change constraint
    constraints_.push_back({
        "FCC-1.3.5.7",
        TransientConstraint::MAGNITUDE_CONSTRAINT,
        DO178C_MAX_ATTITUDE_CHANGE,
        true,
        [](const ControlCommands& initial, const ControlCommands& current, Milliseconds elapsed) {
            // Simplified attitude change estimation
            double pitch_change = std::abs(current.elevator_deflection - initial.elevator_deflection) * 0.5;
            double roll_change = std::abs(current.aileron_deflection - initial.aileron_deflection) * 0.7;
            return std::sqrt(pitch_change * pitch_change + roll_change * roll_change);
        }
    });
}

TransientConstraint TransientDisruptionValidator::createRateConstraint(
    const std::string& name,
    const std::string& surface,
    double limit,
    bool critical) {

    TransientConstraint constraint;
    constraint.name = name + "_" + surface + "_rate";
    constraint.type = TransientConstraint::RATE_CONSTRAINT;
    constraint.limit_value = limit;
    constraint.is_critical = critical;

    // Create evaluator based on surface type
    if (surface == "elevator") {
        constraint.evaluator = [this](const ControlCommands& initial,
                                     const ControlCommands& current,
                                     Milliseconds elapsed) {
            if (elapsed == 0) return 0.0;
            auto rates = calculateRates(previous_commands_, current, elapsed);
            return std::abs(rates.elevator_rate);
        };
    } else if (surface == "aileron") {
        constraint.evaluator = [this](const ControlCommands& initial,
                                     const ControlCommands& current,
                                     Milliseconds elapsed) {
            if (elapsed == 0) return 0.0;
            auto rates = calculateRates(previous_commands_, current, elapsed);
            return std::abs(rates.aileron_rate);
        };
    } else if (surface == "rudder") {
        constraint.evaluator = [this](const ControlCommands& initial,
                                     const ControlCommands& current,
                                     Milliseconds elapsed) {
            if (elapsed == 0) return 0.0;
            auto rates = calculateRates(previous_commands_, current, elapsed);
            return std::abs(rates.rudder_rate);
        };
    } else if (surface == "throttle") {
        constraint.evaluator = [this](const ControlCommands& initial,
                                     const ControlCommands& current,
                                     Milliseconds elapsed) {
            if (elapsed == 0) return 0.0;
            auto rates = calculateRates(previous_commands_, current, elapsed);
            return std::abs(rates.throttle_rate);
        };
    }

    return constraint;
}

void TransientDisruptionValidator::startValidation(
    int source_channel,
    int target_channel,
    const ControlCommands& initial_commands) {

    std::lock_guard<std::mutex> lock(mutex_);

    validation_active_ = true;
    source_channel_ = source_channel;
    target_channel_ = target_channel;
    validation_start_time_ = std::chrono::steady_clock::now();
    initial_commands_ = initial_commands;
    previous_commands_ = initial_commands;
    previous_time_ = validation_start_time_;

    active_violations_.clear();
    current_results_.clear();
}

std::vector<ValidationResult> TransientDisruptionValidator::validateTransient(
    const ControlCommands& current_commands,
    Milliseconds elapsed_ms) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!validation_active_) {
        return {};
    }

    std::vector<ValidationResult> results;
    auto current_time = std::chrono::steady_clock::now();

    // Check each constraint
    for (const auto& constraint : constraints_) {
        // Skip settling constraint during active transient
        if (constraint.type == TransientConstraint::SETTLING_CONSTRAINT) {
            continue;
        }

        ValidationResult result = checkConstraint(constraint, current_commands, elapsed_ms);
        results.push_back(result);
        current_results_[constraint.name] = result;

        // Check for violations
        if (!result.passed) {
            ConstraintViolation violation;

            if (constraint.type == TransientConstraint::RATE_CONSTRAINT) {
                violation.type = ConstraintViolation::RATE_LIMIT_EXCEEDED;
            } else if (constraint.type == TransientConstraint::MAGNITUDE_CONSTRAINT) {
                violation.type = ConstraintViolation::MAGNITUDE_LIMIT_EXCEEDED;
            } else if (constraint.type == TransientConstraint::DURATION_CONSTRAINT) {
                violation.type = ConstraintViolation::DURATION_LIMIT_EXCEEDED;
            }

            violation.parameter_name = constraint.name;
            violation.actual_value = result.actual_value;
            violation.limit_value = constraint.limit_value;
            violation.violation_time = current_time;
            violation.duration_ms = elapsed_ms;
            violation.source_channel = source_channel_;
            violation.target_channel = target_channel_;
            violation.critical = constraint.is_critical;

            recordViolation(violation);

            // Trigger callback if set
            if (violation_callback_) {
                violation_callback_(violation);
            }
        }
    }

    // Update previous values for rate calculation
    previous_commands_ = current_commands;
    previous_time_ = current_time;

    return results;
}

ValidationResult TransientDisruptionValidator::checkConstraint(
    const TransientConstraint& constraint,
    const ControlCommands& current,
    Milliseconds elapsed_ms) {

    ValidationResult result;
    result.constraint_name = constraint.name;
    result.timestamp = std::chrono::steady_clock::now();

    // Evaluate constraint
    result.actual_value = constraint.evaluator(initial_commands_, current, elapsed_ms);
    result.margin = constraint.limit_value - result.actual_value;
    result.passed = result.margin >= 0;

    return result;
}

TransientValidationReport TransientDisruptionValidator::endValidation(
    const ControlCommands& final_commands) {

    std::lock_guard<std::mutex> lock(mutex_);

    TransientValidationReport report;
    report.validation_start = validation_start_time_;
    report.validation_end = std::chrono::steady_clock::now();

    if (!validation_active_) {
        report.overall_pass = false;
        report.certification_status = "Validation not active";
        return report;
    }

    validation_active_ = false;

    // Calculate final elapsed time
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        report.validation_end - validation_start_time_).count();

    // Check settling time constraint
    bool settled = (std::abs(final_commands.elevator_deflection - initial_commands_.elevator_deflection) < SETTLING_THRESHOLD_DEG) &&
                   (std::abs(final_commands.aileron_deflection - initial_commands_.aileron_deflection) < SETTLING_THRESHOLD_DEG) &&
                   (std::abs(final_commands.rudder_deflection - initial_commands_.rudder_deflection) < SETTLING_THRESHOLD_DEG) &&
                   (std::abs(final_commands.throttle_percent - initial_commands_.throttle_percent) < SETTLING_THRESHOLD_PERCENT);

    if (!settled || elapsed > DO178C_MAX_SETTLING_TIME) {
        ConstraintViolation violation;
        violation.type = ConstraintViolation::SETTLING_TIME_EXCEEDED;
        violation.parameter_name = "settling_time";
        violation.actual_value = elapsed;
        violation.limit_value = DO178C_MAX_SETTLING_TIME;
        violation.violation_time = report.validation_end;
        violation.duration_ms = elapsed;
        violation.source_channel = source_channel_;
        violation.target_channel = target_channel_;
        violation.critical = false;

        recordViolation(violation);
    }

    // Compile report
    report.total_constraints_checked = constraints_.size();
    report.constraints_passed = 0;
    report.constraints_failed = 0;
    report.critical_violations = 0;
    report.worst_case_margin = std::numeric_limits<double>::max();

    for (const auto& [name, result] : current_results_) {
        report.constraint_results[name] = result;
        if (result.passed) {
            report.constraints_passed++;
        } else {
            report.constraints_failed++;
        }
        report.worst_case_margin = std::min(report.worst_case_margin, result.margin);
    }

    // Add all violations to report
    report.violations = active_violations_;
    for (const auto& violation : report.violations) {
        if (violation.critical) {
            report.critical_violations++;
        }
    }

    // Determine overall status
    report.overall_pass = (report.critical_violations == 0);
    if (report.overall_pass) {
        report.certification_status = "COMPLIANT - All DO-178C transient requirements satisfied";
    } else {
        report.certification_status = "NON-COMPLIANT - Critical violations detected";
    }

    // Store report
    historical_reports_.push_back(report);
    if (historical_reports_.size() > MAX_REPORT_HISTORY) {
        historical_reports_.pop_front();
    }

    // Clear active violations
    active_violations_.clear();

    return report;
}

bool TransientDisruptionValidator::isTransientCompliant() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!validation_active_) {
        return true;  // No active validation means compliant by default
    }

    // Check for any critical violations
    for (const auto& violation : active_violations_) {
        if (violation.critical) {
            return false;
        }
    }

    return true;
}

std::vector<ConstraintViolation> TransientDisruptionValidator::getActiveViolations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return active_violations_;
}

void TransientDisruptionValidator::registerConstraint(const TransientConstraint& constraint) {
    std::lock_guard<std::mutex> lock(mutex_);
    constraints_.push_back(constraint);
}

void TransientDisruptionValidator::setViolationCallback(
    std::function<void(const ConstraintViolation&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_callback_ = callback;
}

double TransientDisruptionValidator::getCompliancePercentage(int window_minutes) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto cutoff_time = std::chrono::steady_clock::now() - std::chrono::minutes(window_minutes);
    int total_checks = 0;
    int passed_checks = 0;

    for (const auto& report : historical_reports_) {
        if (report.validation_end > cutoff_time) {
            total_checks += report.total_constraints_checked;
            passed_checks += report.constraints_passed;
        }
    }

    if (total_checks == 0) {
        return 100.0;  // No checks means 100% compliant
    }

    return (static_cast<double>(passed_checks) / total_checks) * 100.0;
}

std::string TransientDisruptionValidator::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream ss;
    ss << "=== DO-178C Transient Disruption Certification Evidence ===\n\n";

    // Summary statistics
    ss << "Compliance Summary:\n";
    ss << "  - Total validations performed: " << historical_reports_.size() << "\n";
    ss << "  - Compliance percentage (last hour): "
       << std::fixed << std::setprecision(2) << getCompliancePercentage(60) << "%\n";
    ss << "  - Compliance percentage (last 24 hours): "
       << std::fixed << std::setprecision(2) << getCompliancePercentage(1440) << "%\n\n";

    // Constraint limits
    ss << "DO-178C Constraint Limits:\n";
    ss << "  - Elevator rate limit: " << DO178C_ELEVATOR_RATE_LIMIT << " deg/s\n";
    ss << "  - Aileron rate limit: " << DO178C_AILERON_RATE_LIMIT << " deg/s\n";
    ss << "  - Rudder rate limit: " << DO178C_RUDDER_RATE_LIMIT << " deg/s\n";
    ss << "  - Throttle rate limit: " << DO178C_THROTTLE_RATE_LIMIT << " %/s\n";
    ss << "  - Maximum transient duration: " << DO178C_MAX_TRANSIENT_DURATION << " ms\n";
    ss << "  - Maximum settling time: " << DO178C_MAX_SETTLING_TIME << " ms\n";
    ss << "  - Maximum attitude change: " << DO178C_MAX_ATTITUDE_CHANGE << " degrees\n\n";

    // Recent violations
    ss << "Recent Violations (last 10):\n";
    int violation_count = 0;
    for (auto it = violation_history_.rbegin();
         it != violation_history_.rend() && violation_count < 10;
         ++it) {
        ss << "  - " << it->parameter_name << ": "
           << std::fixed << std::setprecision(2) << it->actual_value
           << " (limit: " << it->limit_value << ")\n";
        violation_count++;
    }

    if (violation_count == 0) {
        ss << "  - No violations recorded\n";
    }

    ss << "\n";
    ss << "Certification Status: ";
    if (getCompliancePercentage(1440) >= 99.0) {
        ss << "READY FOR CERTIFICATION\n";
    } else {
        ss << "NOT READY - Address violations before certification\n";
    }

    return ss.str();
}

std::vector<TransientValidationReport> TransientDisruptionValidator::getHistoricalReports(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<TransientValidationReport> reports;
    size_t start = historical_reports_.size() > count ? historical_reports_.size() - count : 0;

    for (size_t i = start; i < historical_reports_.size(); ++i) {
        reports.push_back(historical_reports_[i]);
    }

    return reports;
}

void TransientDisruptionValidator::clearViolationHistory() {
    std::lock_guard<std::mutex> lock(mutex_);
    violation_history_.clear();
    historical_reports_.clear();
    active_violations_.clear();
    current_results_.clear();
}

void TransientDisruptionValidator::recordViolation(const ConstraintViolation& violation) {
    active_violations_.push_back(violation);
    violation_history_.push_back(violation);

    if (violation_history_.size() > MAX_VIOLATION_HISTORY) {
        violation_history_.pop_front();
    }
}

TransientDisruptionValidator::SurfaceRates TransientDisruptionValidator::calculateRates(
    const ControlCommands& prev,
    const ControlCommands& curr,
    Milliseconds dt) const {

    if (dt == 0) {
        return {0, 0, 0, 0};
    }

    double dt_sec = dt / 1000.0;

    return {
        (curr.elevator_deflection - prev.elevator_deflection) / dt_sec,
        (curr.aileron_deflection - prev.aileron_deflection) / dt_sec,
        (curr.rudder_deflection - prev.rudder_deflection) / dt_sec,
        (curr.throttle_percent - prev.throttle_percent) / dt_sec
    };
}

} // namespace ap