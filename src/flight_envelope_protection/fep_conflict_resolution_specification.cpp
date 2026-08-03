#include "fep_conflict_resolution_specification.h"
#include "logger.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <numeric>
#include <cmath>

namespace ap {

ConflictResolutionSpecification::ConflictResolutionSpecification(CertificationLevel dal_level)
    : dal_level_(dal_level) {

    statistics_.total_conflicts_resolved = 0;
    statistics_.average_adjustment_deg = 0.0;
    statistics_.max_adjustment_deg = 0.0;
    statistics_.min_adjustment_deg = 0.0;
    statistics_.total_blending_operations = 0;
    statistics_.average_blending_effectiveness = 0.0;
    statistics_.meets_certification_criteria = true;
    statistics_.certification_status = "Initialized";
}

StatusCode ConflictResolutionSpecification::initializeDefaultSpecifications() {
    std::lock_guard<std::mutex> lock(mutex_);

    adjustment_specifications_.clear();
    resolution_history_.clear();
    resetStatistics();

    auto coffin_corner_spec = getCoffinCornerSpecification();
    auto key = generateSpecificationKey(coffin_corner_spec.conflict_type, coffin_corner_spec.severity);
    adjustment_specifications_[key] = coffin_corner_spec;

    auto high_severity_spec = getHighSeveritySpecification();
    key = generateSpecificationKey(high_severity_spec.conflict_type, high_severity_spec.severity);
    adjustment_specifications_[key] = high_severity_spec;

    auto medium_severity_spec = getMediumSeveritySpecification();
    key = generateSpecificationKey(medium_severity_spec.conflict_type, medium_severity_spec.severity);
    adjustment_specifications_[key] = medium_severity_spec;

    auto low_severity_spec = getLowSeveritySpecification();
    key = generateSpecificationKey(low_severity_spec.conflict_type, low_severity_spec.severity);
    adjustment_specifications_[key] = low_severity_spec;

    blending_config_ = getDefaultBlendingConfiguration();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Conflict resolution specification initialized with " +
               std::to_string(adjustment_specifications_.size()) + " adjustment specifications");

    return StatusCode::OK;
}

StatusCode ConflictResolutionSpecification::registerAdjustmentSpecification(
    const BankAngleAdjustmentSpecification& spec) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (!spec.isValid()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Invalid adjustment specification for requirement " + spec.requirement_id);
        return StatusCode::INVALID_ARGUMENT;
    }

    auto key = generateSpecificationKey(spec.conflict_type, spec.severity);
    adjustment_specifications_[key] = spec;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Registered adjustment specification: " + spec.requirement_id);

    return StatusCode::OK;
}

std::optional<BankAngleAdjustmentSpecification>
ConflictResolutionSpecification::getAdjustmentSpecification(
    ConflictType conflict_type,
    ConflictSeverityLevel severity) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto key = generateSpecificationKey(conflict_type, severity);
    auto it = adjustment_specifications_.find(key);

    if (it != adjustment_specifications_.end()) {
        return it->second;
    }

    return std::nullopt;
}

StatusCode ConflictResolutionSpecification::configureAuthorityBlending(
    const AuthorityBlendingConfiguration& config) {

    std::lock_guard<std::mutex> lock(mutex_);

    blending_config_ = config;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Configured authority blending with method: " +
               std::to_string(static_cast<int>(config.method)));

    return StatusCode::OK;
}

AuthorityBlendingConfiguration
ConflictResolutionSpecification::getAuthorityBlendingConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return blending_config_;
}

double ConflictResolutionSpecification::computeAdjustment(
    ConflictType conflict_type,
    ConflictSeverityLevel severity,
    double activation_level,
    double margin_to_limit) const {

    std::lock_guard<std::mutex> lock(mutex_);

    return computeAdjustmentUnlocked(
        conflict_type, severity, activation_level, margin_to_limit);
}

double ConflictResolutionSpecification::computeAdjustmentUnlocked(
    ConflictType conflict_type,
    ConflictSeverityLevel severity,
    double activation_level,
    double margin_to_limit) const {

    auto key = generateSpecificationKey(conflict_type, severity);
    auto it = adjustment_specifications_.find(key);

    if (it != adjustment_specifications_.end()) {
        return it->second.computeAdjustment(activation_level, margin_to_limit);
    }

    double severity_weight = static_cast<double>(severity);
    double base_adjustment = -2.0 * severity_weight;
    double activation_term = -1.0 * activation_level;
    double margin_term = CriticalConflictResolutionConstants::MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT
                        * margin_to_limit;

    double raw_adjustment = base_adjustment + activation_term - margin_term;

    return std::max(-20.0, std::min(0.0, raw_adjustment));
}

double ConflictResolutionSpecification::computeBlendedLimit(
    const std::map<std::string, double>& protection_limits,
    const std::map<std::string, double>& activation_levels,
    const std::map<std::string, int>& priorities) const {

    std::lock_guard<std::mutex> lock(mutex_);

    return blending_config_.computeBlendedLimit(
        protection_limits, activation_levels, priorities);
}

ConflictResolutionResult ConflictResolutionSpecification::resolveConflict(
    ConflictType conflict_type,
    const std::map<std::string, double>& activation_levels,
    const std::map<std::string, double>& protection_limits,
    const std::map<std::string, int>& priorities) {

    std::lock_guard<std::mutex> lock(mutex_);

    ConflictResolutionResult result;
    result.conflict_type = conflict_type;
    result.resolution_time = std::chrono::steady_clock::now();

    result.severity = determineSeverity(conflict_type, activation_levels);

    double max_activation = computeMaxActivation(activation_levels);
    double avg_activation = computeAverageActivation(activation_levels);

    auto key = generateSpecificationKey(conflict_type, result.severity);
    auto spec_it = adjustment_specifications_.find(key);

    if (spec_it != adjustment_specifications_.end()) {
        result.computed_adjustment_deg = spec_it->second.computeAdjustment(
            max_activation, 0.0);
        result.requirement_trace = spec_it->second.requirement_id;
        result.resolution_rationale = spec_it->second.rationale;
    } else {
        result.computed_adjustment_deg = computeAdjustmentUnlocked(
            conflict_type, result.severity, max_activation, 0.0);
        result.resolution_rationale = "Default adjustment formula applied";
    }

    result.applied_adjustment_deg = result.computed_adjustment_deg;

    result.blended_limit_deg = blending_config_.computeBlendedLimit(
        protection_limits, activation_levels, priorities);

    for (const auto& [id, level] : activation_levels) {
        if (level >= blending_config_.activation_threshold) {
            result.applied_protections.push_back(id);

            auto limit_it = protection_limits.find(id);
            if (limit_it != protection_limits.end()) {
                result.protection_contributions[id] = limit_it->second * level;
            }
        }
    }

    result.certification_compliant = (std::abs(result.applied_adjustment_deg) <= 20.0);

    resolution_history_.push_back(result);
    if (resolution_history_.size() > MAX_HISTORY_SIZE) {
        resolution_history_.erase(resolution_history_.begin());
    }

    updateStatistics(result);

    return result;
}

ConflictType ConflictResolutionSpecification::classifyConflict(
    const std::vector<std::string>& active_protections,
    const std::map<std::string, double>& activation_levels) const {

    bool has_stall = false;
    bool has_overspeed = false;
    bool has_load_factor = false;

    for (const auto& protection : active_protections) {
        auto it = activation_levels.find(protection);
        double level = (it != activation_levels.end()) ? it->second : 0.0;

        if (level >= blending_config_.activation_threshold) {
            if (protection.find("STALL") != std::string::npos ||
                protection.find("stall") != std::string::npos) {
                has_stall = true;
            }
            if (protection.find("OVERSPEED") != std::string::npos ||
                protection.find("overspeed") != std::string::npos) {
                has_overspeed = true;
            }
            if (protection.find("LOAD_FACTOR") != std::string::npos ||
                protection.find("load_factor") != std::string::npos ||
                protection.find("g_limit") != std::string::npos) {
                has_load_factor = true;
            }
        }
    }

    size_t active_count = 0;
    for (const auto& [id, level] : activation_levels) {
        if (level >= blending_config_.activation_threshold) {
            active_count++;
        }
    }

    if (active_count >= 3) {
        return ConflictType::TRIPLE_PROTECTION;
    }

    if (has_stall && has_overspeed) {
        return ConflictType::COFFIN_CORNER;
    }

    if (has_load_factor && has_stall) {
        return ConflictType::HIGH_G_STALL;
    }

    if (has_load_factor && has_overspeed) {
        return ConflictType::HIGH_G_OVERSPEED;
    }

    if (active_count >= 2) {
        return ConflictType::AUTHORITY_COMPETITION;
    }

    return ConflictType::NONE;
}

ConflictSeverityLevel ConflictResolutionSpecification::determineSeverity(
    ConflictType conflict_type,
    const std::map<std::string, double>& activation_levels) const {

    double max_activation = computeMaxActivation(activation_levels);
    double avg_activation = computeAverageActivation(activation_levels);

    if (conflict_type == ConflictType::COFFIN_CORNER) {
        if (max_activation >= 0.9) {
            return ConflictSeverityLevel::CRITICAL;
        }
        return ConflictSeverityLevel::HIGH;
    }

    if (conflict_type == ConflictType::TRIPLE_PROTECTION) {
        if (avg_activation >= 0.7) {
            return ConflictSeverityLevel::CRITICAL;
        }
        if (avg_activation >= 0.5) {
            return ConflictSeverityLevel::HIGH;
        }
        return ConflictSeverityLevel::MEDIUM;
    }

    if (conflict_type == ConflictType::HIGH_G_STALL ||
        conflict_type == ConflictType::HIGH_G_OVERSPEED) {
        if (max_activation >= 0.8) {
            return ConflictSeverityLevel::HIGH;
        }
        return ConflictSeverityLevel::MEDIUM;
    }

    if (max_activation >= 0.9) {
        return ConflictSeverityLevel::HIGH;
    }
    if (max_activation >= 0.6) {
        return ConflictSeverityLevel::MEDIUM;
    }
    if (max_activation >= 0.3) {
        return ConflictSeverityLevel::LOW;
    }

    return ConflictSeverityLevel::NONE;
}

ConflictResolutionStatistics ConflictResolutionSpecification::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

bool ConflictResolutionSpecification::meetsCertificationCriteria() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return meetsCertificationCriteriaUnlocked();
}

bool ConflictResolutionSpecification::meetsCertificationCriteriaUnlocked() const {

    for (const auto& [key, spec] : adjustment_specifications_) {
        if (!spec.isValid()) {
            return false;
        }
    }

    if (statistics_.total_conflicts_resolved > 0) {
        if (std::abs(statistics_.max_adjustment_deg) > 25.0) {
            return false;
        }
    }

    return statistics_.meets_certification_criteria;
}

std::string ConflictResolutionSpecification::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return generateCertificationReportUnlocked();
}

std::string ConflictResolutionSpecification::generateCertificationReportUnlocked() const {

    std::ostringstream report;

    report << "FEP Conflict Resolution Specification Certification Report\n";
    report << "==========================================================\n\n";

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    report << "Generated: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
           << "\n";
    report << "DAL Level: " << (dal_level_ == CertificationLevel::DAL_A ? "A" : "B") << "\n\n";

    report << "Adjustment Specifications\n";
    report << "-------------------------\n";
    report << "| Conflict Type | Severity | Base Adj | Severity Factor | Min | Max |\n";
    report << "|---------------|----------|----------|-----------------|-----|-----|\n";

    for (const auto& [key, spec] : adjustment_specifications_) {
        report << "| " << std::setw(13) << conflictTypeToString(spec.conflict_type)
               << " | " << std::setw(8) << severityToString(spec.severity)
               << " | " << std::setw(8) << std::fixed << std::setprecision(1)
               << spec.base_adjustment_deg
               << " | " << std::setw(15) << spec.severity_factor_deg
               << " | " << std::setw(3) << spec.min_adjustment_deg
               << " | " << std::setw(3) << spec.max_adjustment_deg << " |\n";
    }
    report << "\n";

    report << "Authority Blending Configuration\n";
    report << "--------------------------------\n";
    report << "Method: " << static_cast<int>(blending_config_.method) << "\n";
    report << "Combination Model: " << static_cast<int>(blending_config_.combination_model) << "\n";
    report << "Rate Limit: " << blending_config_.blending_rate_limit_deg_per_sec << " deg/s\n";
    report << "Activation Threshold: " << blending_config_.activation_threshold << "\n";
    report << "Dominance Threshold: " << blending_config_.dominance_threshold << "\n\n";

    report << "Protection Authority Weights\n";
    report << "---------------------------\n";
    for (const auto& [id, weight] : blending_config_.protection_weights) {
        report << id << ": base=" << weight.base_weight
               << ", exp=" << weight.activation_scaling_exponent
               << ", boost=" << weight.priority_boost_factor << "\n";
    }
    report << "\n";

    report << "Resolution Statistics\n";
    report << "--------------------\n";
    report << "Total Conflicts Resolved: " << statistics_.total_conflicts_resolved << "\n";
    report << "Average Adjustment: " << statistics_.average_adjustment_deg << " deg\n";
    report << "Max Adjustment: " << statistics_.max_adjustment_deg << " deg\n";
    report << "Min Adjustment: " << statistics_.min_adjustment_deg << " deg\n";
    report << "Blending Operations: " << statistics_.total_blending_operations << "\n\n";

    report << "Conflicts by Type:\n";
    for (const auto& [type, count] : statistics_.conflicts_by_type) {
        report << "  " << conflictTypeToString(type) << ": " << count << "\n";
    }
    report << "\n";

    report << "Conflicts by Severity:\n";
    for (const auto& [severity, count] : statistics_.conflicts_by_severity) {
        report << "  " << severityToString(severity) << ": " << count << "\n";
    }
    report << "\n";

    report << "Mathematical Specification\n";
    report << "-------------------------\n";
    report << "Bank Angle Adjustment Formula:\n";
    report << "  adjustment = base_adjustment_deg\n";
    report << "             + (severity_factor_deg * severity_weight)\n";
    report << "             + (activation_factor_deg * activation_level)\n";
    report << "             - (margin_recovery_deg * margin_to_limit)\n";
    report << "\n";
    report << "  Result bounded by [min_adjustment_deg, max_adjustment_deg]\n\n";

    report << "Authority Blending Formula (Weighted Average):\n";
    report << "  blended_limit = sum(limit_i * effective_weight_i) / sum(effective_weight_i)\n";
    report << "\n";
    report << "  where effective_weight_i = base_weight * activation^exponent\n";
    report << "                           * margin_term * priority_boost\n\n";

    report << "Certification Compliance\n";
    report << "-----------------------\n";
    report << "Status: " << (meetsCertificationCriteriaUnlocked() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    report << "Certification Evidence: " << statistics_.certification_status << "\n\n";

    report << "Requirement Traceability\n";
    report << "-----------------------\n";
    report << "FR-FEP-05: Multi-protection intervention specification\n";
    report << "FR-FEP-06: Authority blending for stall/overspeed/overbank\n";
    report << "FR-FEP-09: Graduated protection response\n";
    report << "SR-FEP-05: False protection prevention\n";
    report << "DR-FEP-02: Hysteresis overlap handling\n";

    return report.str();
}

StatusCode ConflictResolutionSpecification::exportSpecification(
    const std::string& filename,
    const std::string& format) const {

    std::lock_guard<std::mutex> lock(mutex_);

    std::ofstream file(filename);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                    "Failed to open file for export: " + filename);
        return StatusCode::FILE_ERROR;
    }

    if (format == "CSV") {
        file << "conflict_type,severity,base_adjustment_deg,severity_factor_deg,"
             << "activation_factor_deg,margin_recovery_deg,min_adjustment_deg,"
             << "max_adjustment_deg,requirement_id,rationale\n";

        for (const auto& [key, spec] : adjustment_specifications_) {
            file << conflictTypeToString(spec.conflict_type) << ","
                 << severityToString(spec.severity) << ","
                 << spec.base_adjustment_deg << ","
                 << spec.severity_factor_deg << ","
                 << spec.activation_factor_deg << ","
                 << spec.margin_recovery_deg << ","
                 << spec.min_adjustment_deg << ","
                 << spec.max_adjustment_deg << ","
                 << "\"" << spec.requirement_id << "\","
                 << "\"" << spec.rationale << "\"\n";
        }
    } else {
        file << generateCertificationReportUnlocked();
    }

    file.close();

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
               "Exported conflict resolution specification to: " + filename);

    return StatusCode::OK;
}

void ConflictResolutionSpecification::resetStatistics() {
    statistics_.total_conflicts_resolved = 0;
    statistics_.conflicts_by_type.clear();
    statistics_.conflicts_by_severity.clear();
    statistics_.average_adjustment_deg = 0.0;
    statistics_.max_adjustment_deg = 0.0;
    statistics_.min_adjustment_deg = 0.0;
    statistics_.total_blending_operations = 0;
    statistics_.average_blending_effectiveness = 0.0;
    statistics_.meets_certification_criteria = true;
    statistics_.certification_status = "Reset";
}

BankAngleAdjustmentSpecification
ConflictResolutionSpecification::getCoffinCornerSpecification() {
    BankAngleAdjustmentSpecification spec;

    spec.requirement_id = "FR-FEP-05/FR-FEP-06";
    spec.conflict_type = ConflictType::COFFIN_CORNER;
    spec.severity = ConflictSeverityLevel::HIGH;

    spec.base_adjustment_deg = CriticalConflictResolutionConstants::COFFIN_CORNER_BASE_ADJUSTMENT_DEG;
    spec.severity_factor_deg = CriticalConflictResolutionConstants::COFFIN_CORNER_SEVERITY_FACTOR_DEG;
    spec.activation_factor_deg = CriticalConflictResolutionConstants::COFFIN_CORNER_ACTIVATION_FACTOR_DEG;
    spec.margin_recovery_deg = CriticalConflictResolutionConstants::MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT;

    spec.min_adjustment_deg = CriticalConflictResolutionConstants::COFFIN_CORNER_MIN_ADJUSTMENT_DEG;
    spec.max_adjustment_deg = CriticalConflictResolutionConstants::COFFIN_CORNER_MAX_ADJUSTMENT_DEG;

    spec.rationale = "Coffin corner: simultaneous stall and overspeed risk requires "
                    "conservative bank limit reduction to maintain safe flight envelope. "
                    "Base adjustment of -8 deg with activation scaling to -15 deg max "
                    "provides graduated response per FR-FEP-09.";

    return spec;
}

BankAngleAdjustmentSpecification
ConflictResolutionSpecification::getHighSeveritySpecification() {
    BankAngleAdjustmentSpecification spec;

    spec.requirement_id = "FR-FEP-05/SR-FEP-05";
    spec.conflict_type = ConflictType::AUTHORITY_COMPETITION;
    spec.severity = ConflictSeverityLevel::HIGH;

    spec.base_adjustment_deg = CriticalConflictResolutionConstants::HIGH_SEVERITY_BASE_ADJUSTMENT_DEG;
    spec.severity_factor_deg = CriticalConflictResolutionConstants::HIGH_SEVERITY_SEVERITY_FACTOR_DEG;
    spec.activation_factor_deg = CriticalConflictResolutionConstants::HIGH_SEVERITY_ACTIVATION_FACTOR_DEG;
    spec.margin_recovery_deg = CriticalConflictResolutionConstants::MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT;

    spec.min_adjustment_deg = CriticalConflictResolutionConstants::HIGH_SEVERITY_MIN_ADJUSTMENT_DEG;
    spec.max_adjustment_deg = CriticalConflictResolutionConstants::HIGH_SEVERITY_MAX_ADJUSTMENT_DEG;

    spec.rationale = "High severity conflicts require aggressive bank limit reduction. "
                    "Base adjustment of -12 deg with -20 deg maximum ensures structural "
                    "protection while preventing false activations per SR-FEP-05.";

    return spec;
}

BankAngleAdjustmentSpecification
ConflictResolutionSpecification::getMediumSeveritySpecification() {
    BankAngleAdjustmentSpecification spec;

    spec.requirement_id = "FR-FEP-09";
    spec.conflict_type = ConflictType::AUTHORITY_COMPETITION;
    spec.severity = ConflictSeverityLevel::MEDIUM;

    spec.base_adjustment_deg = CriticalConflictResolutionConstants::MEDIUM_SEVERITY_BASE_ADJUSTMENT_DEG;
    spec.severity_factor_deg = CriticalConflictResolutionConstants::MEDIUM_SEVERITY_SEVERITY_FACTOR_DEG;
    spec.activation_factor_deg = CriticalConflictResolutionConstants::MEDIUM_SEVERITY_ACTIVATION_FACTOR_DEG;
    spec.margin_recovery_deg = CriticalConflictResolutionConstants::MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT;

    spec.min_adjustment_deg = CriticalConflictResolutionConstants::MEDIUM_SEVERITY_MIN_ADJUSTMENT_DEG;
    spec.max_adjustment_deg = CriticalConflictResolutionConstants::MEDIUM_SEVERITY_MAX_ADJUSTMENT_DEG;

    spec.rationale = "Medium severity provides graduated response per FR-FEP-09. "
                    "Base adjustment of -4 deg with -10 deg maximum balances "
                    "protection with maneuverability.";

    return spec;
}

BankAngleAdjustmentSpecification
ConflictResolutionSpecification::getLowSeveritySpecification() {
    BankAngleAdjustmentSpecification spec;

    spec.requirement_id = "FR-FEP-09";
    spec.conflict_type = ConflictType::AUTHORITY_COMPETITION;
    spec.severity = ConflictSeverityLevel::LOW;

    spec.base_adjustment_deg = CriticalConflictResolutionConstants::LOW_SEVERITY_BASE_ADJUSTMENT_DEG;
    spec.severity_factor_deg = CriticalConflictResolutionConstants::LOW_SEVERITY_SEVERITY_FACTOR_DEG;
    spec.activation_factor_deg = CriticalConflictResolutionConstants::LOW_SEVERITY_ACTIVATION_FACTOR_DEG;
    spec.margin_recovery_deg = CriticalConflictResolutionConstants::MARGIN_RECOVERY_FACTOR_DEG_PER_UNIT;

    spec.min_adjustment_deg = CriticalConflictResolutionConstants::LOW_SEVERITY_MIN_ADJUSTMENT_DEG;
    spec.max_adjustment_deg = CriticalConflictResolutionConstants::LOW_SEVERITY_MAX_ADJUSTMENT_DEG;

    spec.rationale = "Low severity provides minimal intervention per graduated "
                    "response (FR-FEP-09). Base adjustment of -2 deg maintains "
                    "normal handling while providing early awareness.";

    return spec;
}

AuthorityBlendingConfiguration
ConflictResolutionSpecification::getDefaultBlendingConfiguration() {
    AuthorityBlendingConfiguration config;

    config.method = AuthorityBlendingMethod::MOST_RESTRICTIVE;
    config.combination_model = AuthorityCombinationModel::MIN_MAX_ENVELOPE;

    config.blending_rate_limit_deg_per_sec =
        CriticalConflictResolutionConstants::BLENDING_RATE_LIMIT_DEG_PER_SEC;
    config.activation_threshold =
        CriticalConflictResolutionConstants::ACTIVATION_THRESHOLD;
    config.dominance_threshold =
        CriticalConflictResolutionConstants::DOMINANCE_THRESHOLD;
    config.priority_exponent =
        CriticalConflictResolutionConstants::PRIORITY_EXPONENT;
    config.margin_influence_factor = 0.2;

    ProtectionAuthorityWeight load_factor_weight;
    load_factor_weight.protection_id = "LOAD_FACTOR";
    load_factor_weight.base_weight = CriticalConflictResolutionConstants::LOAD_FACTOR_BASE_WEIGHT;
    load_factor_weight.activation_scaling_exponent = 1.5;
    load_factor_weight.priority_boost_factor = 1.0;
    load_factor_weight.margin_sensitivity = 0.5;
    config.protection_weights["LOAD_FACTOR"] = load_factor_weight;

    ProtectionAuthorityWeight stall_weight;
    stall_weight.protection_id = "STALL";
    stall_weight.base_weight = CriticalConflictResolutionConstants::STALL_BASE_WEIGHT;
    stall_weight.activation_scaling_exponent = 1.3;
    stall_weight.priority_boost_factor = 1.0;
    stall_weight.margin_sensitivity = 0.4;
    config.protection_weights["STALL"] = stall_weight;

    ProtectionAuthorityWeight overspeed_weight;
    overspeed_weight.protection_id = "OVERSPEED";
    overspeed_weight.base_weight = CriticalConflictResolutionConstants::OVERSPEED_BASE_WEIGHT;
    overspeed_weight.activation_scaling_exponent = 1.2;
    overspeed_weight.priority_boost_factor = 1.0;
    overspeed_weight.margin_sensitivity = 0.3;
    config.protection_weights["OVERSPEED"] = overspeed_weight;

    ProtectionAuthorityWeight bank_angle_weight;
    bank_angle_weight.protection_id = "BANK_ANGLE";
    bank_angle_weight.base_weight = CriticalConflictResolutionConstants::BANK_ANGLE_BASE_WEIGHT;
    bank_angle_weight.activation_scaling_exponent = 1.0;
    bank_angle_weight.priority_boost_factor = 1.0;
    bank_angle_weight.margin_sensitivity = 0.2;
    config.protection_weights["BANK_ANGLE"] = bank_angle_weight;

    ProtectionAuthorityWeight pitch_weight;
    pitch_weight.protection_id = "PITCH_ATTITUDE";
    pitch_weight.base_weight = CriticalConflictResolutionConstants::PITCH_ATTITUDE_BASE_WEIGHT;
    pitch_weight.activation_scaling_exponent = 1.0;
    pitch_weight.priority_boost_factor = 1.0;
    pitch_weight.margin_sensitivity = 0.2;
    config.protection_weights["PITCH_ATTITUDE"] = pitch_weight;

    return config;
}

std::string ConflictResolutionSpecification::conflictTypeToString(ConflictType type) {
    switch (type) {
        case ConflictType::NONE: return "NONE";
        case ConflictType::COFFIN_CORNER: return "COFFIN_CORNER";
        case ConflictType::HIGH_G_STALL: return "HIGH_G_STALL";
        case ConflictType::HIGH_G_OVERSPEED: return "HIGH_G_OVERSPEED";
        case ConflictType::TRIPLE_PROTECTION: return "TRIPLE_PROTECTION";
        case ConflictType::AUTHORITY_COMPETITION: return "AUTHORITY_COMPETITION";
        case ConflictType::HYSTERESIS_OVERLAP: return "HYSTERESIS_OVERLAP";
        default: return "UNKNOWN";
    }
}

std::string ConflictResolutionSpecification::severityToString(ConflictSeverityLevel severity) {
    switch (severity) {
        case ConflictSeverityLevel::CRITICAL: return "CRITICAL";
        case ConflictSeverityLevel::HIGH: return "HIGH";
        case ConflictSeverityLevel::MEDIUM: return "MEDIUM";
        case ConflictSeverityLevel::LOW: return "LOW";
        case ConflictSeverityLevel::NONE: return "NONE";
        default: return "UNKNOWN";
    }
}

void ConflictResolutionSpecification::updateStatistics(const ConflictResolutionResult& result) {
    statistics_.total_conflicts_resolved++;

    statistics_.conflicts_by_type[result.conflict_type]++;
    statistics_.conflicts_by_severity[result.severity]++;

    double n = static_cast<double>(statistics_.total_conflicts_resolved);
    statistics_.average_adjustment_deg =
        ((n - 1) * statistics_.average_adjustment_deg + result.applied_adjustment_deg) / n;

    if (statistics_.total_conflicts_resolved == 1) {
        statistics_.max_adjustment_deg = result.applied_adjustment_deg;
        statistics_.min_adjustment_deg = result.applied_adjustment_deg;
    } else {
        statistics_.max_adjustment_deg = std::max(
            statistics_.max_adjustment_deg, result.applied_adjustment_deg);
        statistics_.min_adjustment_deg = std::min(
            statistics_.min_adjustment_deg, result.applied_adjustment_deg);
    }

    statistics_.total_blending_operations++;

    if (!result.certification_compliant) {
        statistics_.meets_certification_criteria = false;
        statistics_.certification_status = "Adjustment exceeded limits";
    } else if (statistics_.meets_certification_criteria) {
        statistics_.certification_status = "All resolutions within specification";
    }
}

std::string ConflictResolutionSpecification::generateSpecificationKey(
    ConflictType conflict_type,
    ConflictSeverityLevel severity) const {

    return conflictTypeToString(conflict_type) + "_" + severityToString(severity);
}

double ConflictResolutionSpecification::computeMaxActivation(
    const std::map<std::string, double>& activation_levels) const {

    double max_activation = 0.0;
    for (const auto& [id, level] : activation_levels) {
        max_activation = std::max(max_activation, level);
    }
    return max_activation;
}

double ConflictResolutionSpecification::computeAverageActivation(
    const std::map<std::string, double>& activation_levels) const {

    if (activation_levels.empty()) return 0.0;

    double sum = 0.0;
    for (const auto& [id, level] : activation_levels) {
        sum += level;
    }
    return sum / static_cast<double>(activation_levels.size());
}

} // namespace ap
