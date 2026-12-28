#include "stall_protection_metrics.h"
#include "stall_protection.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

StallProtectionMetrics::StallProtectionMetrics()
    : retention_window_(24) { // 24 hours default retention
}

void StallProtectionMetrics::recordActivation(const StallProtectionActivation& activation) {
    std::lock_guard<std::mutex> lock(mutex_);
    activations_.push_back(activation);
    cleanupOldEvents();
}

void StallProtectionMetrics::recordAoAReduction(const AoAReductionEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    aoa_reductions_.push_back(event);
    cleanupOldEvents();
}

void StallProtectionMetrics::recordMarginValidation(const MarginValidationEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    margin_validations_.push_back(event);
    cleanupOldEvents();
}

void StallProtectionMetrics::recordFEPCoordination(const FEPCoordinationEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    fep_coordinations_.push_back(event);
    cleanupOldEvents();
}

void StallProtectionMetrics::markAsNuisance(
    std::chrono::steady_clock::time_point timestamp, const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find activation with matching timestamp
    auto it = std::find_if(activations_.begin(), activations_.end(),
        [&timestamp](const StallProtectionActivation& act) {
            auto diff = std::chrono::duration_cast<std::chrono::milliseconds>(
                act.timestamp - timestamp).count();
            return std::abs(diff) < 1000; // Within 1 second
        });
    
    if (it != activations_.end()) {
        it->was_nuisance = true;
        it->trigger_reason += " [NUISANCE: " + reason + "]";
    }
}

double StallProtectionMetrics::getNuisanceRate(double window_seconds) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto now = std::chrono::steady_clock::now();
    auto window_start = now - std::chrono::duration<double>(window_seconds);
    
    size_t total_activations = 0;
    size_t nuisance_activations = 0;
    
    for (const auto& activation : activations_) {
        if (activation.timestamp >= window_start) {
            total_activations++;
            if (activation.was_nuisance) {
                nuisance_activations++;
            }
        }
    }
    
    if (total_activations == 0) return 0.0;
    return static_cast<double>(nuisance_activations) / total_activations;
}

double StallProtectionMetrics::getAverageWarningLeadTime() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<double> lead_times;
    
    // Find warning activations followed by protection/stall
    for (size_t i = 0; i < activations_.size(); ++i) {
        if (activations_[i].state_triggered == StallProtectionState::STALL_WARNING) {
            // Look for subsequent protection or stall
            for (size_t j = i + 1; j < activations_.size(); ++j) {
                if (activations_[j].state_triggered == StallProtectionState::STALL_PROTECTION ||
                    activations_[j].state_triggered == StallProtectionState::STALLED) {
                    
                    auto time_diff = std::chrono::duration<double>(
                        activations_[j].timestamp - activations_[i].timestamp).count();
                    
                    // Only count if within reasonable window (30 seconds)
                    if (time_diff > 0 && time_diff < 30.0) {
                        lead_times.push_back(time_diff);
                        break;
                    }
                }
            }
        }
    }
    
    if (lead_times.empty()) return 0.0;
    
    return std::accumulate(lead_times.begin(), lead_times.end(), 0.0) / lead_times.size();
}

double StallProtectionMetrics::getAoAReductionCompliance() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (aoa_reductions_.empty()) return 1.0; // No violations if no events
    
    size_t compliant_events = std::count_if(aoa_reductions_.begin(), aoa_reductions_.end(),
        [](const AoAReductionEvent& event) {
            return event.met_requirement;
        });
    
    return static_cast<double>(compliant_events) / aoa_reductions_.size();
}

double StallProtectionMetrics::getMarginValidationCompliance() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (margin_validations_.empty()) return 1.0; // No violations if no events
    
    size_t compliant_events = std::count_if(margin_validations_.begin(), margin_validations_.end(),
        [](const MarginValidationEvent& event) {
            return event.validation_passed;
        });
    
    return static_cast<double>(compliant_events) / margin_validations_.size();
}

double StallProtectionMetrics::getFEPCoordinationEffectiveness() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (fep_coordinations_.empty()) return 1.0;
    
    // Calculate effectiveness based on:
    // 1. Correct priority determination
    // 2. Appropriate command modifications
    // 3. No conflicting protections
    
    double total_score = 0.0;
    
    for (const auto& event : fep_coordinations_) {
        double event_score = 0.0;
        
        // Priority handling (40% weight)
        if ((event.stall_priority >= ProtectionPriority::HIGH && event.stall_had_priority) ||
            (event.other_priority > event.stall_priority && !event.stall_had_priority)) {
            event_score += 0.4;
        }
        
        // Command modification appropriateness (40% weight)
        if (event.command_modification_factor >= 0.0 && event.command_modification_factor <= 1.0) {
            event_score += 0.4 * (1.0 - std::abs(event.command_modification_factor - 0.5) * 2.0);
        }
        
        // No conflicts (20% weight)
        if (event.coordination_action.find("conflict") == std::string::npos) {
            event_score += 0.2;
        }
        
        total_score += event_score;
    }
    
    return total_score / fep_coordinations_.size();
}

std::string StallProtectionMetrics::generateComplianceReport() const {
    size_t activation_count = 0;
    size_t aoa_reduction_count = 0;
    size_t margin_validation_count = 0;
    size_t fep_coordination_count = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        activation_count = activations_.size();
        aoa_reduction_count = aoa_reductions_.size();
        margin_validation_count = margin_validations_.size();
        fep_coordination_count = fep_coordinations_.size();
    }
    
    std::stringstream report;
    report << std::fixed << std::setprecision(2);
    
    report << "=== STALL PROTECTION COMPLIANCE REPORT ===\n\n";
    
    // Overall compliance status
    bool compliant = meetsCertificationRequirements();
    report << "OVERALL COMPLIANCE STATUS: " << (compliant ? "PASS" : "FAIL") << "\n\n";
    
    // Detailed metrics
    report << "1. NUISANCE ACTIVATION RATE\n";
    double nuisance_rate = getNuisanceRate();
    report << "   Current Rate: " << (nuisance_rate * 100) << "%\n";
    report << "   Requirement: < " << (MAX_NUISANCE_RATE * 100) << "%\n";
    report << "   Status: " << (nuisance_rate <= MAX_NUISANCE_RATE ? "PASS" : "FAIL") << "\n\n";
    
    report << "2. WARNING LEAD TIME\n";
    double avg_lead_time = getAverageWarningLeadTime();
    report << "   Average Lead Time: " << avg_lead_time << " seconds\n";
    report << "   Requirement: >= " << MIN_WARNING_LEAD_TIME << " seconds\n";
    report << "   Status: " << (avg_lead_time >= MIN_WARNING_LEAD_TIME ? "PASS" : "FAIL") << "\n\n";
    
    report << "3. AoA REDUCTION RATE COMPLIANCE\n";
    double aoa_compliance = getAoAReductionCompliance();
    report << "   Compliance Rate: " << (aoa_compliance * 100) << "%\n";
    report << "   Requirement: >= " << (MIN_AOA_COMPLIANCE * 100) << "%\n";
    report << "   Status: " << (aoa_compliance >= MIN_AOA_COMPLIANCE ? "PASS" : "FAIL") << "\n\n";
    
    report << "4. MARGIN VALIDATION COMPLIANCE\n";
    double margin_compliance = getMarginValidationCompliance();
    report << "   Compliance Rate: " << (margin_compliance * 100) << "%\n";
    report << "   Requirement: >= " << (MIN_MARGIN_COMPLIANCE * 100) << "%\n";
    report << "   Status: " << (margin_compliance >= MIN_MARGIN_COMPLIANCE ? "PASS" : "FAIL") << "\n\n";
    
    report << "5. FEP COORDINATION EFFECTIVENESS\n";
    double coordination_effectiveness = getFEPCoordinationEffectiveness();
    report << "   Effectiveness Score: " << (coordination_effectiveness * 100) << "%\n";
    report << "   Requirement: >= " << (MIN_COORDINATION_EFFECTIVENESS * 100) << "%\n";
    report << "   Status: " << (coordination_effectiveness >= MIN_COORDINATION_EFFECTIVENESS ? "PASS" : "FAIL") << "\n\n";
    
    // Summary statistics
    report << "SUMMARY STATISTICS:\n";
    report << "   Total Activations: " << activation_count << "\n";
    report << "   Total AoA Reductions: " << aoa_reduction_count << "\n";
    report << "   Total Margin Validations: " << margin_validation_count << "\n";
    report << "   Total FEP Coordinations: " << fep_coordination_count << "\n";
    
    return report.str();
}

std::map<std::string, double> StallProtectionMetrics::getMetricsSummary() const {
    std::map<std::string, double> metrics;
    
    metrics["nuisance_rate_percent"] = getNuisanceRate() * 100;
    metrics["average_warning_lead_time_sec"] = getAverageWarningLeadTime();
    metrics["aoa_reduction_compliance_percent"] = getAoAReductionCompliance() * 100;
    metrics["margin_validation_compliance_percent"] = getMarginValidationCompliance() * 100;
    metrics["fep_coordination_effectiveness_percent"] = getFEPCoordinationEffectiveness() * 100;
    metrics["certification_compliant"] = meetsCertificationRequirements() ? 1.0 : 0.0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        metrics["total_activations"] = static_cast<double>(activations_.size());
        metrics["total_nuisance_activations"] = static_cast<double>(
            std::count_if(activations_.begin(), activations_.end(),
                [](const StallProtectionActivation& act) { return act.was_nuisance; }));
    }
    
    return metrics;
}

void StallProtectionMetrics::clearMetrics() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    activations_.clear();
    aoa_reductions_.clear();
    margin_validations_.clear();
    fep_coordinations_.clear();
}

std::vector<StallProtectionActivation> StallProtectionMetrics::getRecentActivations(size_t count) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<StallProtectionActivation> recent;
    
    size_t start_idx = activations_.size() > count ? activations_.size() - count : 0;
    for (size_t i = start_idx; i < activations_.size(); ++i) {
        recent.push_back(activations_[i]);
    }
    
    return recent;
}

bool StallProtectionMetrics::meetsCertificationRequirements() const {
    double nuisance_rate = getNuisanceRate();
    double avg_lead_time = getAverageWarningLeadTime();
    double aoa_compliance = getAoAReductionCompliance();
    double margin_compliance = getMarginValidationCompliance();
    double coordination_effectiveness = getFEPCoordinationEffectiveness();
    
    return nuisance_rate <= MAX_NUISANCE_RATE &&
           avg_lead_time >= MIN_WARNING_LEAD_TIME &&
           aoa_compliance >= MIN_AOA_COMPLIANCE &&
           margin_compliance >= MIN_MARGIN_COMPLIANCE &&
           coordination_effectiveness >= MIN_COORDINATION_EFFECTIVENESS;
}

void StallProtectionMetrics::cleanupOldEvents() {
    auto cutoff_time = std::chrono::steady_clock::now() - retention_window_;
    
    // Remove old activations
    activations_.erase(
        std::remove_if(activations_.begin(), activations_.end(),
            [&cutoff_time](const StallProtectionActivation& act) {
                return act.timestamp < cutoff_time;
            }),
        activations_.end());
    
    // Remove old AoA reductions
    aoa_reductions_.erase(
        std::remove_if(aoa_reductions_.begin(), aoa_reductions_.end(),
            [&cutoff_time](const AoAReductionEvent& event) {
                return event.timestamp < cutoff_time;
            }),
        aoa_reductions_.end());
    
    // Remove old margin validations
    margin_validations_.erase(
        std::remove_if(margin_validations_.begin(), margin_validations_.end(),
            [&cutoff_time](const MarginValidationEvent& event) {
                return event.timestamp < cutoff_time;
            }),
        margin_validations_.end());
    
    // Remove old FEP coordinations
    fep_coordinations_.erase(
        std::remove_if(fep_coordinations_.begin(), fep_coordinations_.end(),
            [&cutoff_time](const FEPCoordinationEvent& event) {
                return event.timestamp < cutoff_time;
            }),
        fep_coordinations_.end());
}

// FormalMarginValidator implementation
MarginValidationEvent FormalMarginValidator::validateStallMargin(
    double current_airspeed, double estimated_stall_speed, double aoa_margin) {
    
    MarginValidationEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.airspeed_knots = current_airspeed;
    event.stall_speed_knots = estimated_stall_speed;
    event.actual_margin_knots = current_airspeed - estimated_stall_speed;
    event.required_margin_knots = 5.0; // Base requirement
    
    // Validation logic
    event.validation_passed = event.actual_margin_knots >= event.required_margin_knots;
    
    if (!event.validation_passed) {
        event.enforcement_action = "WARNING: Speed margin below 5 knots - ";
        event.enforcement_action += std::to_string(event.actual_margin_knots) + " knots";
    } else {
        event.enforcement_action = "Margin validated: " + std::to_string(event.actual_margin_knots) + " knots";
    }
    
    // Cross-check with AoA margin per PR SP 05 nuisance prevention requirement
    constexpr double NUISANCE_AOA_MARGIN_DEG = 2.0;
    if (aoa_margin < NUISANCE_AOA_MARGIN_DEG && event.actual_margin_knots > 10.0) {
        event.enforcement_action += " [INCONSISTENCY: High speed margin but low AoA margin]";
    }
    
    return event;
}

double FormalMarginValidator::calculateRequiredMargin(
    double altitude, double weight, const AircraftConfiguration& configuration) {
    
    // Base margin
    double required_margin = 5.0;
    
    // Altitude adjustment (higher altitude = larger margin)
    if (altitude > 20000) {
        required_margin += (altitude - 20000) / 10000.0; // +1 knot per 10,000 ft above FL200
    }
    
    // Weight adjustment (heavier = larger margin)
    double max_weight = configuration.mtow_kg > 0 ? configuration.mtow_kg * 2.205 : configuration.mtow_lbs;
    double weight_factor = weight / max_weight;
    if (weight_factor > 0.85) {
        required_margin += (weight_factor - 0.85) * 10.0; // Up to +1.5 knots
    }

    // Ice contamination would add up to +3 knots to required margin

    return required_margin;
}

bool FormalMarginValidator::validateMarginConsistency(
    double speed_margin_knots, double aoa_margin_degrees, const AircraftState& flight_conditions) {
    
    // Simple consistency check
    // Speed margin and AoA margin should correlate
    double expected_aoa_margin = speed_margin_knots * 0.5; // Rough approximation
    double aoa_deviation = std::abs(aoa_margin_degrees - expected_aoa_margin);
    
    // Allow some deviation due to flight conditions
    double allowed_deviation = 3.0;
    
    // Increase allowed deviation in turbulence
    if (flight_conditions.vertical_acceleration > 0.2) {
        allowed_deviation += 2.0;
    }
    
    return aoa_deviation <= allowed_deviation;
}

// AoAReductionTracker implementation
AoAReductionTracker::AoAReductionTracker()
    : tracking_active_(false),
      rate_valid_(false),
      start_time_{},
      last_sample_time_{},
      last_command_sample_time_{},
      initial_aoa_(0.0),
      target_rate_(0.0),
      current_aoa_(0.0),
      achieved_rate_(0.0),
      max_achieved_rate_(0.0),
      total_reduction_(0.0),
      elevator_command_sum_(0.0),
      sample_count_(0) {
}

void AoAReductionTracker::startTracking(double initial_aoa, double target_rate) {
    startTracking(initial_aoa, target_rate, std::chrono::steady_clock::now());
}

void AoAReductionTracker::startTracking(
    double initial_aoa, double target_rate, TimePoint sample_time) {
    tracking_active_ = std::isfinite(initial_aoa) &&
                       initial_aoa >= -20.0 && initial_aoa <= 40.0 &&
                       std::isfinite(target_rate) && target_rate > 0.0 &&
                       sample_time != TimePoint{} &&
                       sample_time <= std::chrono::steady_clock::now();
    rate_valid_ = false;
    start_time_ = sample_time;
    last_sample_time_ = sample_time;
    last_command_sample_time_ = TimePoint{};
    initial_aoa_ = initial_aoa;
    current_aoa_ = initial_aoa;
    target_rate_ = target_rate;
    achieved_rate_ = 0.0;
    max_achieved_rate_ = 0.0;
    total_reduction_ = 0.0;
    elevator_command_sum_ = 0.0;
    sample_count_ = 0;
    aoa_samples_.clear();

    if (!tracking_active_) {
        return;
    }
    
    // Add initial sample
    AoASample initial_sample;
    initial_sample.timestamp = start_time_;
    initial_sample.aoa = initial_aoa;
    aoa_samples_.push_back(initial_sample);
}

double AoAReductionTracker::updateTracking(double current_aoa, double elevator_command) {
    return updateTracking(current_aoa, elevator_command, std::chrono::steady_clock::now());
}

double AoAReductionTracker::updateTracking(
    double current_aoa, double elevator_command, TimePoint sample_time) {
    if (!std::isfinite(elevator_command)) {
        invalidateRate(sample_time);
        return achieved_rate_;
    }
    if (observeAoA(current_aoa, sample_time)) {
        recordElevatorCommand(elevator_command, sample_time);
    }
    return achieved_rate_;
}

bool AoAReductionTracker::observeAoA(double current_aoa, TimePoint sample_time) {
    if (!tracking_active_) return false;
    if (!std::isfinite(current_aoa) || current_aoa < -20.0 || current_aoa > 40.0 ||
        sample_time == TimePoint{} || sample_time > std::chrono::steady_clock::now()) {
        invalidateRate(sample_time);
        return false;
    }
    if (sample_time < last_sample_time_) {
        invalidateRate(sample_time);
        return false;
    }
    if (sample_time == last_sample_time_) return false;

    current_aoa_ = current_aoa;
    last_sample_time_ = sample_time;
    aoa_samples_.push_back({sample_time, current_aoa});
    while (aoa_samples_.size() > MAX_SAMPLES) {
        aoa_samples_.pop_front();
    }

    if (aoa_samples_.size() >= 3) {
        double sum_t = 0.0;
        double sum_aoa = 0.0;
        double sum_t2 = 0.0;
        double sum_t_aoa = 0.0;
        const TimePoint first_time = aoa_samples_.front().timestamp;
        for (const auto& sample : aoa_samples_) {
            const double elapsed =
                std::chrono::duration<double>(sample.timestamp - first_time).count();
            sum_t += elapsed;
            sum_aoa += sample.aoa;
            sum_t2 += elapsed * elapsed;
            sum_t_aoa += elapsed * sample.aoa;
        }

        const double count = static_cast<double>(aoa_samples_.size());
        const double denominator = count * sum_t2 - sum_t * sum_t;
        if (std::abs(denominator) > 1.0e-6) {
            const double measured_rate =
                -(count * sum_t_aoa - sum_t * sum_aoa) / denominator;
            if (std::isfinite(measured_rate)) {
                achieved_rate_ = measured_rate;
                max_achieved_rate_ = std::max(max_achieved_rate_, achieved_rate_);
                rate_valid_ = true;
            }
        }
    }

    total_reduction_ = initial_aoa_ - current_aoa_;
    return true;
}

bool AoAReductionTracker::recordElevatorCommand(
    double elevator_command, TimePoint sample_time) {
    if (!tracking_active_ || !std::isfinite(elevator_command) ||
        sample_time == TimePoint{} || sample_time != last_sample_time_ ||
        sample_time == last_command_sample_time_) {
        return false;
    }
    elevator_command_sum_ += std::abs(std::clamp(elevator_command, -1.0, 1.0));
    ++sample_count_;
    last_command_sample_time_ = sample_time;
    return true;
}

AoAReductionEvent AoAReductionTracker::completeTracking() {
    AoAReductionEvent event;
    event.timestamp = start_time_;
    event.initial_aoa = initial_aoa_;
    event.target_reduction_rate = target_rate_;
    event.achieved_reduction_rate = rate_valid_ ? achieved_rate_ : 0.0;
    
    auto end_time = std::chrono::steady_clock::now();
    event.enforcement_duration_seconds = tracking_active_
        ? std::chrono::duration<double>(end_time - start_time_).count()
        : 0.0;
    
    event.met_requirement = tracking_active_ && rate_valid_ && achieved_rate_ >= target_rate_;
    event.elevator_command_applied = sample_count_ > 0 ? elevator_command_sum_ / sample_count_ : 0.0;
    
    tracking_active_ = false;
    
    return event;
}

bool AoAReductionTracker::isAchievingTargetRate() const {
    return tracking_active_ && rate_valid_ && achieved_rate_ >= target_rate_;
}

bool AoAReductionTracker::hasValidRate() const {
    return tracking_active_ && rate_valid_;
}

void AoAReductionTracker::invalidateRate(TimePoint sample_time) {
    if (sample_time != TimePoint{} &&
        sample_time <= std::chrono::steady_clock::now() &&
        sample_time >= last_sample_time_) {
        last_sample_time_ = sample_time;
    }
    rate_valid_ = false;
    achieved_rate_ = 0.0;
    last_command_sample_time_ = TimePoint{};
    aoa_samples_.clear();
}

std::map<std::string, double> AoAReductionTracker::getTrackingStatus() const {
    std::map<std::string, double> status;
    
    status["tracking_active"] = tracking_active_ ? 1.0 : 0.0;
    status["initial_aoa"] = initial_aoa_;
    status["current_aoa"] = current_aoa_;
    status["target_rate"] = target_rate_;
    status["achieved_rate"] = achieved_rate_;
    status["max_achieved_rate"] = max_achieved_rate_;
    status["total_reduction"] = total_reduction_;
    status["achieving_target"] = isAchievingTargetRate() ? 1.0 : 0.0;
    
    if (tracking_active_) {
        auto current_time = std::chrono::steady_clock::now();
        status["duration_seconds"] = std::chrono::duration<double>(current_time - start_time_).count();
    }
    
    return status;
}

// NuisanceDetectionAnalyzer implementation
std::pair<double, std::string> NuisanceDetectionAnalyzer::analyzeNuisanceActivation(
    const StallProtectionActivation& activation,
    const std::vector<AircraftState>& flight_history) {
    
    if (flight_history.size() < 10) {
        return {0.0, "Insufficient data"};
    }
    
    // Detect pattern
    auto [pattern, confidence] = detectNuisancePattern(flight_history);
    
    std::string reason;
    switch (pattern) {
        case NuisancePattern::TURBULENCE_INDUCED:
            reason = "Turbulence-induced activation";
            break;
        case NuisancePattern::RAPID_MANEUVERING:
            reason = "Rapid pilot maneuvering";
            break;
        case NuisancePattern::SENSOR_NOISE:
            reason = "Sensor noise or malfunction";
            break;
        case NuisancePattern::CONFIGURATION_CHANGE:
            reason = "Configuration change transient";
            break;
        case NuisancePattern::GROUND_EFFECT:
            reason = "Ground effect influence";
            break;
        case NuisancePattern::WIND_SHEAR:
            reason = "Wind shear encounter";
            break;
        case NuisancePattern::FALSE_STALL_INDICATION:
            reason = "False stall indication";
            break;
    }
    
    // Additional factors that increase nuisance probability
    double nuisance_probability = confidence;
    
    // Check if activation was very brief
    if (activation.duration_seconds < 2.0) {
        nuisance_probability = std::min(1.0, nuisance_probability + 0.3);
        reason += " (brief activation)";
    }
    
    // Check if pilot immediately corrected
    if (activation.pilot_corrected && activation.duration_seconds < 5.0) {
        nuisance_probability = std::min(1.0, nuisance_probability + 0.2);
        reason += " (pilot corrected)";
    }
    
    return {nuisance_probability, reason};
}

std::pair<NuisanceDetectionAnalyzer::NuisancePattern, double> 
NuisanceDetectionAnalyzer::detectNuisancePattern(const std::vector<AircraftState>& flight_history) {
    
    // Calculate statistics over flight history
    double avg_vertical_accel = 0.0;
    double max_vertical_accel_change = 0.0;
    double avg_aoa_rate = 0.0;
    double max_aoa_rate = 0.0;
    double avg_pitch_rate = 0.0;
    double altitude_min = flight_history[0].altitude;
    
    for (size_t i = 1; i < flight_history.size(); ++i) {
        double dt = 0.1; // Assume 10Hz update rate
        
        // Vertical acceleration statistics
        avg_vertical_accel += std::abs(flight_history[i].vertical_acceleration);
        double accel_change = std::abs(flight_history[i].vertical_acceleration - 
                                      flight_history[i-1].vertical_acceleration);
        max_vertical_accel_change = std::max(max_vertical_accel_change, accel_change);
        
        // AoA rate statistics
        double aoa_rate = (flight_history[i].angle_of_attack - flight_history[i-1].angle_of_attack) / dt;
        avg_aoa_rate += std::abs(aoa_rate);
        max_aoa_rate = std::max(max_aoa_rate, std::abs(aoa_rate));
        
        // Pitch rate statistics
        avg_pitch_rate += std::abs(flight_history[i].pitch_rate);
        
        // Track minimum altitude
        altitude_min = std::min(altitude_min, flight_history[i].altitude);
    }
    
    size_t n = flight_history.size();
    avg_vertical_accel /= n;
    avg_aoa_rate /= (n - 1);
    avg_pitch_rate /= n;
    
    // Pattern detection logic
    
    // Turbulence detection
    if (max_vertical_accel_change > 0.5 && avg_vertical_accel > 0.2) {
        return {NuisancePattern::TURBULENCE_INDUCED, 0.8};
    }
    
    // Rapid maneuvering
    if (max_aoa_rate > 10.0 && avg_pitch_rate > 5.0) {
        return {NuisancePattern::RAPID_MANEUVERING, 0.7};
    }
    
    // Ground effect (low altitude)
    if (altitude_min < 100.0) {
        return {NuisancePattern::GROUND_EFFECT, 0.6};
    }
    
    // Configuration change detection
    bool config_change = false;
    for (size_t i = 1; i < flight_history.size(); ++i) {
        if (std::abs(flight_history[i].flap_position_deg - flight_history[i-1].flap_position_deg) > 1.0) {
            config_change = true;
            break;
        }
    }
    if (config_change) {
        return {NuisancePattern::CONFIGURATION_CHANGE, 0.7};
    }
    
    // Default to sensor noise if no clear pattern
    return {NuisancePattern::SENSOR_NOISE, 0.3};
}

// Factory function
std::shared_ptr<StallProtectionMetrics> createStallProtectionMetrics() {
    return std::make_shared<StallProtectionMetrics>();
}

} // namespace ap
