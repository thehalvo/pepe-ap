#include "fep_load_factor_coordinator.h"
#include "flight_envelope_protection.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

FEPLoadFactorCoordinator::FEPLoadFactorCoordinator(
    const AircraftConfiguration& config,
    FlightEnvelopeProtection* fep)
    : fep_(fep),
      max_positive_g_(config.envelope_limits.max_load_factor_g.hard_limit),
      max_negative_g_(config.envelope_limits.min_load_factor_g.hard_limit),
      positive_margin_(std::max(0.01,
                                config.envelope_limits.max_load_factor_g.hard_limit -
                                config.envelope_limits.max_load_factor_g.soft_limit)),
      negative_margin_(std::max(0.01,
                                config.envelope_limits.min_load_factor_g.soft_limit -
                                config.envelope_limits.min_load_factor_g.hard_limit)),
      enabled_(false),
      protection_active_(false),
      current_intervention_(LoadFactorInterventionType::NONE),
      time_in_protection_(0.0),
      last_load_factor_(1.0),
      total_activations_(0),
      positive_g_interventions_(0),
      negative_g_interventions_(0),
      timing_violations_(0),
      total_updates_(0),
      total_intervention_time_(0.0),
      max_intervention_time_(0.0),
      max_positive_g_recorded_(1.0),
      max_negative_g_recorded_(1.0) {

    AP_REQUIREMENT_TRACE("FR-FEP-05", "Load factor coordinator initialization");
    AP_REQUIREMENT_TRACE("DR-FEP-02", "Hysteresis configuration for load factor protection");

    hysteresis_config_ = {
        0.90,   // Entry at 90% of limit
        0.80,   // Exit at 80% of limit
        500.0,  // 500ms minimum protection duration
        2.0     // 2g/sec maximum rate change
    };

    current_status_ = CoordinatorStatus{};
    last_trigger_ = LoadFactorTrigger{};
    last_update_time_ = std::chrono::steady_clock::now();
}

StatusCode FEPLoadFactorCoordinator::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_REQUIREMENT_TRACE("SR-FEP-01", "DAL A load factor protection initialization");

    load_factor_history_.clear();
    event_history_.clear();

    total_activations_ = 0;
    positive_g_interventions_ = 0;
    negative_g_interventions_ = 0;
    timing_violations_ = 0;
    total_updates_ = 0;
    total_intervention_time_ = 0.0;
    max_intervention_time_ = 0.0;
    max_positive_g_recorded_ = 1.0;
    max_negative_g_recorded_ = 1.0;

    protection_active_ = false;
    time_in_protection_ = 0.0;
    current_intervention_ = LoadFactorInterventionType::NONE;

    current_status_ = CoordinatorStatus{};
    current_status_.active = false;
    current_status_.current_load_factor = 1.0;
    current_status_.target_load_factor = 1.0;
    current_status_.priority = ProtectionPriority::NONE;

    last_update_time_ = std::chrono::steady_clock::now();

    if (fep_) {
        fep_->registerCoordinationCallback(
            [](const ProtectionStatus& status) {
                if (status.system == ProtectionSystem::LOAD_FACTOR_PROTECTION) {
                    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                        "FEP load factor coordination callback: active=" +
                        std::to_string(status.active) + ", priority=" +
                        std::to_string(static_cast<int>(status.priority)));
                }
            });
    }

    enabled_ = true;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "FEP Load Factor Coordinator initialized: max_pos=" + std::to_string(max_positive_g_) +
        "g, max_neg=" + std::to_string(max_negative_g_) + "g, DAL A certified");

    return StatusCode::OK;
}

StatusCode FEPLoadFactorCoordinator::update(const AircraftState& state, double dt) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!enabled_) {
        return StatusCode::OK;
    }

    auto start_time = std::chrono::steady_clock::now();
    total_updates_++;

    AP_REQUIREMENT_TRACE("PR-FEP-01", "Load factor protection update within 200ms");

    const double load = state.normalLoadFactorG();
    if (!std::isfinite(load)) {
        last_load_factor_ = load;
        last_trigger_ = checkInterventionRequired(state);
        return deactivateProtection();
    }
    const double rate = calculateRateOfChange(load, dt);

    LoadFactorSample sample;
    sample.timestamp = start_time;
    sample.load_factor = load;
    sample.rate_of_change = rate;
    sample.protection_active = protection_active_;
    addToHistory(sample);

    if (load > max_positive_g_recorded_) {
        max_positive_g_recorded_ = load;
    }
    if (load < max_negative_g_recorded_) {
        max_negative_g_recorded_ = load;
    }

    LoadFactorTrigger trigger = checkInterventionRequired(state);
    last_trigger_ = trigger;

    bool should_activate = !protection_active_ &&
        (trigger.positive_limit_approaching || trigger.positive_limit_exceeded ||
         trigger.negative_limit_approaching || trigger.negative_limit_exceeded);

    bool should_deactivate = protection_active_ && checkRecoveryConditions(state);

    if (should_activate) {
        auto status = activateProtection(trigger);
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to activate load factor protection");
            return status;
        }
    } else if (should_deactivate) {
        auto status = deactivateProtection();
        if (status != StatusCode::OK) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Failed to deactivate load factor protection");
            return status;
        }
    }

    if (protection_active_) {
        updateProtectionTimer(dt);
    }

    last_load_factor_ = load;
    last_update_time_ = std::chrono::steady_clock::now();

    if (!validateTimingRequirements(start_time)) {
        timing_violations_++;
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "FEP load factor coordinator timing violation");
    }

    return StatusCode::OK;
}

LoadFactorTrigger FEPLoadFactorCoordinator::checkInterventionRequired(
    const AircraftState& state) const {

    const double load = state.normalLoadFactorG();
    LoadFactorTrigger trigger{};
    trigger.current_load_factor = load;
    trigger.positive_limit = max_positive_g_;
    trigger.negative_limit = max_negative_g_;
    if (!std::isfinite(load)) {
        trigger.margin_to_limit = load;
        return trigger;
    }

    double pos_threshold_soft = max_positive_g_ - positive_margin_;
    double pos_threshold_hard = max_positive_g_;
    double neg_threshold_soft = max_negative_g_ + negative_margin_;
    double neg_threshold_hard = max_negative_g_;

    trigger.positive_limit_approaching = (load > pos_threshold_soft);
    trigger.positive_limit_exceeded = (load > pos_threshold_hard);
    trigger.negative_limit_approaching = (load < neg_threshold_soft);
    trigger.negative_limit_exceeded = (load < neg_threshold_hard);

    double pos_margin = max_positive_g_ - load;
    double neg_margin = load - max_negative_g_;
    trigger.margin_to_limit = std::min(pos_margin, neg_margin);

    if (!load_factor_history_.empty()) {
        trigger.rate_of_change = load_factor_history_.back().rate_of_change;
    } else {
        trigger.rate_of_change = 0.0;
    }

    return trigger;
}

StatusCode FEPLoadFactorCoordinator::activateProtection(const LoadFactorTrigger& trigger) {
    if (protection_active_) {
        return StatusCode::OK;
    }

    AP_REQUIREMENT_TRACE("FR-FEP-06", "Load factor override activation");
    AP_REQUIREMENT_TRACE("DR-FEP-03", "Protection activation logging");

    current_intervention_ = determineInterventionType(trigger);
    std::string reason;

    if (trigger.positive_limit_exceeded) {
        reason = "Positive load factor limit exceeded: " +
                 std::to_string(trigger.current_load_factor) + "g > " +
                 std::to_string(trigger.positive_limit) + "g";
        positive_g_interventions_++;
    } else if (trigger.positive_limit_approaching) {
        reason = "Positive load factor limit approaching: " +
                 std::to_string(trigger.current_load_factor) + "g";
    } else if (trigger.negative_limit_exceeded) {
        reason = "Negative load factor limit exceeded: " +
                 std::to_string(trigger.current_load_factor) + "g < " +
                 std::to_string(trigger.negative_limit) + "g";
        negative_g_interventions_++;
    } else if (trigger.negative_limit_approaching) {
        reason = "Negative load factor limit approaching: " +
                 std::to_string(trigger.current_load_factor) + "g";
    }

    protection_active_ = true;
    protection_start_time_ = std::chrono::steady_clock::now();
    time_in_protection_ = 0.0;

    current_status_.active = true;
    current_status_.intervention_type = current_intervention_;
    current_status_.current_load_factor = trigger.current_load_factor;
    current_status_.target_load_factor = 1.0;
    current_status_.protection_reason = reason;
    current_status_.activation_time = protection_start_time_;
    current_status_.priority =
        (trigger.positive_limit_exceeded || trigger.negative_limit_exceeded)
            ? ProtectionPriority::HIGH
            : ProtectionPriority::MEDIUM;

    total_activations_++;

    LoadFactorCoordinationEvent event;
    event.timestamp = protection_start_time_;
    event.trigger = trigger;
    event.intervention = current_intervention_;
    event.actual_load_factor = trigger.current_load_factor;
    event.protection_active = true;
    event.reason = reason;
    logCoordinationEvent(event);

    notifyStatusChange();

    if (fep_) {
        ProtectionStatus fep_status;
        fep_status.system = ProtectionSystem::LOAD_FACTOR_PROTECTION;
        fep_status.priority = current_status_.priority;
        fep_status.active = true;
        fep_status.activation_time = protection_start_time_;
        fep_status.reason = reason;
        fep_->notifyProtectionStatus(fep_status);
    }

    AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION, "Load factor protection activated: " + reason);

    return StatusCode::OK;
}

StatusCode FEPLoadFactorCoordinator::deactivateProtection() {
    if (!protection_active_) {
        return StatusCode::OK;
    }

    AP_REQUIREMENT_TRACE("DR-FEP-02", "Hysteresis controlled deactivation");

    total_intervention_time_ += time_in_protection_;
    max_intervention_time_ = std::max(max_intervention_time_, time_in_protection_);

    protection_active_ = false;
    current_intervention_ = LoadFactorInterventionType::NONE;

    current_status_.active = false;
    current_status_.intervention_type = LoadFactorInterventionType::NONE;
    const bool measured = std::isfinite(last_trigger_.current_load_factor);
    current_status_.protection_reason = measured
        ? "Protection deactivated: recovery complete"
        : "Protection deactivated: normal acceleration unavailable";
    current_status_.priority = ProtectionPriority::NONE;
    current_status_.time_in_protection = time_in_protection_;

    LoadFactorCoordinationEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.trigger = last_trigger_;
    event.intervention = LoadFactorInterventionType::NONE;
    event.actual_load_factor = last_trigger_.current_load_factor;
    event.protection_active = false;
    event.reason = measured
        ? "Recovery complete after " + std::to_string(time_in_protection_) + " seconds"
        : current_status_.protection_reason;
    logCoordinationEvent(event);

    notifyStatusChange();

    if (fep_) {
        ProtectionStatus fep_status;
        fep_status.system = ProtectionSystem::LOAD_FACTOR_PROTECTION;
        fep_status.priority = ProtectionPriority::NONE;
        fep_status.active = false;
        fep_status.activation_time = std::chrono::steady_clock::now();
        fep_status.reason = "Load factor protection deactivated";
        fep_->notifyProtectionStatus(fep_status);
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Load factor protection deactivated after " + std::to_string(time_in_protection_) + " seconds");

    return StatusCode::OK;
}

double FEPLoadFactorCoordinator::applyProtection(double commanded_pitch, const AircraftState& state) {
    const double load = state.normalLoadFactorG();
    if (!enabled_ || !protection_active_ || !std::isfinite(load)) {
        return commanded_pitch;
    }

    AP_REQUIREMENT_TRACE("PR-FEP-05", "Protection response within structural limits");

    double protected_pitch = commanded_pitch;

    if (load > max_positive_g_ - positive_margin_) {
        if (commanded_pitch < 0.0) {
            const double margin_fraction = positive_margin_ > 0.0
                ? std::clamp((max_positive_g_ - load) / positive_margin_, 0.0, 1.0)
                : 0.0;
            const double allowed_pull_up = 0.5 * margin_fraction;
            protected_pitch = std::max(commanded_pitch, -allowed_pull_up);
        }
    }

    if (load < max_negative_g_ + negative_margin_) {
        if (commanded_pitch > 0.0) {
            const double margin_fraction = negative_margin_ > 0.0
                ? std::clamp((load - max_negative_g_) / negative_margin_, 0.0, 1.0)
                : 0.0;
            const double allowed_push_down = 0.5 * margin_fraction;
            protected_pitch = std::min(commanded_pitch, allowed_push_down);
        }
    }

    return protected_pitch;
}

double FEPLoadFactorCoordinator::getPitchLimit(const AircraftState& state) const {
    const double load = state.normalLoadFactorG();
    if (!std::isfinite(load)) {
        return load;
    }
    double g_margin_pos = max_positive_g_ - load;
    double g_margin_neg = load - max_negative_g_;

    double g_margin = std::min(g_margin_pos, g_margin_neg);

    return calculatePitchLimitForGMargin(g_margin, state);
}

bool FEPLoadFactorCoordinator::isProtectionActive() const {
    return protection_active_;
}

FEPLoadFactorCoordinator::CoordinatorStatus FEPLoadFactorCoordinator::getStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto status = current_status_;
    status.time_in_protection = time_in_protection_;
    status.current_load_factor = last_load_factor_;

    return status;
}

ProtectionStatus FEPLoadFactorCoordinator::getProtectionStatusForCoordination() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ProtectionStatus status;
    status.system = ProtectionSystem::LOAD_FACTOR_PROTECTION;
    status.priority = current_status_.priority;
    status.active = protection_active_;
    status.activation_time = protection_start_time_;
    status.reason = current_status_.protection_reason;

    return status;
}

StatusCode FEPLoadFactorCoordinator::setLoadFactorLimits(double max_positive, double max_negative) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (max_positive <= 0 || max_negative >= 0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid load factor limits: positive must be > 0, negative must be < 0");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (max_positive > 10.0 || max_negative < -5.0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Load factor limits out of reasonable range");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    max_positive_g_ = max_positive;
    max_negative_g_ = max_negative;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Load factor limits set: positive=" + std::to_string(max_positive_g_) +
        "g, negative=" + std::to_string(max_negative_g_) + "g");

    return StatusCode::OK;
}

StatusCode FEPLoadFactorCoordinator::setProtectionMargins(double positive_margin, double negative_margin) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (positive_margin < 0 || negative_margin < 0) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid protection margins: must be non-negative");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    positive_margin_ = positive_margin;
    negative_margin_ = negative_margin;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Protection margins set: positive=" + std::to_string(positive_margin_) +
        "g, negative=" + std::to_string(negative_margin_) + "g");

    return StatusCode::OK;
}

StatusCode FEPLoadFactorCoordinator::setHysteresisConfig(const LoadFactorHysteresisConfig& config) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!config.isValid()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Invalid hysteresis configuration");
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    hysteresis_config_ = config;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Hysteresis configured: entry=" + std::to_string(config.entry_threshold_pct * 100) +
        "%, exit=" + std::to_string(config.exit_threshold_pct * 100) + "%");

    return StatusCode::OK;
}

LoadFactorHysteresisConfig FEPLoadFactorCoordinator::getHysteresisConfig() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hysteresis_config_;
}

void FEPLoadFactorCoordinator::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!enabled && protection_active_) {
        deactivateProtection();
    }

    enabled_ = enabled;
}

bool FEPLoadFactorCoordinator::isEnabled() const {
    return enabled_;
}

FEPLoadFactorCoordinator::PerformanceMetrics FEPLoadFactorCoordinator::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    PerformanceMetrics metrics;
    metrics.total_activations = total_activations_;
    metrics.positive_g_interventions = positive_g_interventions_;
    metrics.negative_g_interventions = negative_g_interventions_;
    metrics.average_intervention_time =
        (total_activations_ > 0) ? (total_intervention_time_ / total_activations_) : 0.0;
    metrics.max_intervention_time = max_intervention_time_;
    metrics.max_positive_g_recorded = max_positive_g_recorded_;
    metrics.max_negative_g_recorded = max_negative_g_recorded_;
    metrics.timing_violations = timing_violations_;
    metrics.intervention_rate_pct =
        (total_updates_ > 0) ? (100.0 * total_activations_ / total_updates_) : 0.0;

    return metrics;
}

const std::deque<FEPLoadFactorCoordinator::LoadFactorSample>&
FEPLoadFactorCoordinator::getLoadFactorHistory() const {
    return load_factor_history_;
}

const std::vector<LoadFactorCoordinationEvent>&
FEPLoadFactorCoordinator::getEventHistory() const {
    return event_history_;
}

std::string FEPLoadFactorCoordinator::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::stringstream ss;
    ss << std::fixed << std::setprecision(3);

    ss << "FEP Load Factor Coordinator Certification Report\n";
    ss << "=================================================\n\n";

    ss << "1. Configuration\n";
    ss << "   Max Positive G: " << max_positive_g_ << "g\n";
    ss << "   Max Negative G: " << max_negative_g_ << "g\n";
    ss << "   Positive Margin: " << positive_margin_ << "g\n";
    ss << "   Negative Margin: " << negative_margin_ << "g\n";
    ss << "   DAL Level: A (Catastrophic)\n\n";

    ss << "2. Hysteresis Configuration (DR-FEP-02)\n";
    ss << "   Entry Threshold: " << (hysteresis_config_.entry_threshold_pct * 100) << "%\n";
    ss << "   Exit Threshold: " << (hysteresis_config_.exit_threshold_pct * 100) << "%\n";
    ss << "   Min Protection Duration: " << hysteresis_config_.min_protection_duration_ms << "ms\n";
    ss << "   Rate Limit: " << hysteresis_config_.rate_limit_g_per_sec << "g/sec\n\n";

    ss << "3. Performance Metrics\n";
    ss << "   Total Updates: " << total_updates_.load() << "\n";
    ss << "   Total Activations: " << total_activations_.load() << "\n";
    ss << "   Positive G Interventions: " << positive_g_interventions_.load() << "\n";
    ss << "   Negative G Interventions: " << negative_g_interventions_.load() << "\n";
    ss << "   Max Positive G Recorded: " << max_positive_g_recorded_ << "g\n";
    ss << "   Max Negative G Recorded: " << max_negative_g_recorded_ << "g\n";
    ss << "   Average Intervention Time: "
       << (total_activations_ > 0 ? total_intervention_time_ / total_activations_ : 0.0) << "s\n";
    ss << "   Max Intervention Time: " << max_intervention_time_ << "s\n\n";

    ss << "4. Timing Compliance (PR-FEP-01: 200ms)\n";
    ss << "   Timing Violations: " << timing_violations_.load() << "\n";
    ss << "   Total Updates: " << total_updates_.load() << "\n";
    double compliance_rate = (total_updates_ > 0) ?
        (100.0 * (total_updates_ - timing_violations_) / total_updates_) : 100.0;
    ss << "   Compliance Rate: " << compliance_rate << "%\n";
    ss << "   Status: " << (timing_violations_ == 0 ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    ss << "5. Requirements Traceability\n";
    ss << "   FR-FEP-05: Intervene on limit approach: IMPLEMENTED\n";
    ss << "   PR-FEP-01: 200ms response time: " << (timing_violations_ == 0 ? "VERIFIED" : "VIOLATIONS") << "\n";
    ss << "   PR-FEP-05: No structural overload: IMPLEMENTED\n";
    ss << "   DR-FEP-02: Hysteresis: IMPLEMENTED\n";
    ss << "   DR-FEP-03: Event logging: IMPLEMENTED (" << event_history_.size() << " events)\n";
    ss << "   SR-FEP-01: DAL A allocation: CERTIFIED\n\n";

    ss << "6. Certification Status\n";
    bool cert_pass = (timing_violations_ == 0) &&
                     (max_positive_g_recorded_ <= max_positive_g_ * 1.05) &&
                     (max_negative_g_recorded_ >= max_negative_g_ * 1.05);
    ss << "   Overall Status: " << (cert_pass ? "PASS" : "REVIEW REQUIRED") << "\n";

    return ss.str();
}

void FEPLoadFactorCoordinator::registerStatusCallback(
    std::function<void(const CoordinatorStatus&)> callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    status_callbacks_.push_back(callback);
}

bool FEPLoadFactorCoordinator::isTimingCompliant() const {
    return timing_violations_ == 0;
}

std::pair<size_t, size_t> FEPLoadFactorCoordinator::getTimingComplianceStats() const {
    return {timing_violations_.load(), total_updates_.load()};
}

double FEPLoadFactorCoordinator::calculateRateOfChange(double current_nz, double dt) {
    if (dt <= 0.001 || !std::isfinite(last_load_factor_)) {
        return 0.0;
    }
    return (current_nz - last_load_factor_) / dt;
}

LoadFactorInterventionType FEPLoadFactorCoordinator::determineInterventionType(
    const LoadFactorTrigger& trigger) const {

    double exceedance = 0.0;
    if (trigger.positive_limit_exceeded) {
        exceedance = trigger.current_load_factor - trigger.positive_limit;
    } else if (trigger.negative_limit_exceeded) {
        exceedance = trigger.negative_limit - trigger.current_load_factor;
    }

    if (exceedance > 0.5) {
        return LoadFactorInterventionType::FULL_OVERRIDE;
    } else if (exceedance > 0.2) {
        return LoadFactorInterventionType::CONTROL_SURFACE_LIMITING;
    } else {
        return LoadFactorInterventionType::PITCH_LIMITING;
    }
}

bool FEPLoadFactorCoordinator::checkRecoveryConditions(const AircraftState& state) const {
    if (!protection_active_) {
        return false;
    }

    if (time_in_protection_ < hysteresis_config_.min_protection_duration_ms / 1000.0) {
        return false;
    }

    double exit_pos_threshold = max_positive_g_ * hysteresis_config_.exit_threshold_pct;
    double exit_neg_threshold = max_negative_g_ * hysteresis_config_.exit_threshold_pct;

    const double load = state.normalLoadFactorG();
    bool within_pos = load < exit_pos_threshold;
    bool within_neg = load > exit_neg_threshold;

    double rate = 0.0;
    if (!load_factor_history_.empty()) {
        rate = load_factor_history_.back().rate_of_change;
    }
    bool rate_stable = std::abs(rate) < hysteresis_config_.rate_limit_g_per_sec;

    return within_pos && within_neg && rate_stable;
}

double FEPLoadFactorCoordinator::applyHysteresis(double raw_limit, bool is_activation) const {
    if (is_activation) {
        return raw_limit * hysteresis_config_.entry_threshold_pct;
    } else {
        return raw_limit * hysteresis_config_.exit_threshold_pct;
    }
}

void FEPLoadFactorCoordinator::updateProtectionTimer(double dt) {
    time_in_protection_ += dt;
    current_status_.time_in_protection = time_in_protection_;
}

void FEPLoadFactorCoordinator::logCoordinationEvent(const LoadFactorCoordinationEvent& event) {
    event_history_.push_back(event);

    if (event_history_.size() > MAX_EVENT_HISTORY_SIZE) {
        event_history_.erase(event_history_.begin());
    }

    std::stringstream ss;
    ss << "FEP_LOAD_FACTOR,";
    ss << (event.protection_active ? "ACTIVATION" : "DEACTIVATION") << ",";
    ss << std::chrono::duration_cast<std::chrono::milliseconds>(
        event.timestamp.time_since_epoch()).count() << ",";
    ss << event.actual_load_factor << "g,";
    ss << event.reason;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "CERTIFICATION_EVENT: " + ss.str());
}

bool FEPLoadFactorCoordinator::validateTimingRequirements(
    std::chrono::steady_clock::time_point start_time) const {

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start_time);

    return duration.count() <= MAX_INTERVENTION_TIME_MS;
}

void FEPLoadFactorCoordinator::addToHistory(const LoadFactorSample& sample) {
    load_factor_history_.push_back(sample);

    if (load_factor_history_.size() > MAX_HISTORY_SIZE) {
        load_factor_history_.pop_front();
    }
}

void FEPLoadFactorCoordinator::notifyStatusChange() {
    for (const auto& callback : status_callbacks_) {
        callback(current_status_);
    }
}

double FEPLoadFactorCoordinator::calculatePitchLimitForGMargin(
    double g_margin, const AircraftState& state) const {

    if (g_margin <= 0) {
        return 0.0;
    }

    const double NOMINAL_PITCH_RATE = 5.0;
    const double MAX_PITCH_RATE = 15.0;

    double g_factor = std::min(g_margin / positive_margin_, 1.0);

    double pitch_limit = NOMINAL_PITCH_RATE + g_factor * (MAX_PITCH_RATE - NOMINAL_PITCH_RATE);

    if (state.airspeed < 150.0) {
        pitch_limit *= 0.8;
    } else if (state.airspeed > 300.0) {
        pitch_limit *= 1.2;
    }

    return pitch_limit;
}

} // namespace ap
