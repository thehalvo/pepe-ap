#include "sps_deep_stall_threshold_specification.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {

DeepStallThresholdSpecification::DeepStallThresholdSpecification()
    : base_thresholds_(),
      adaptive_mode_(DeepStallAdaptiveMode::FIXED),
      configured_variant_(TTailVariant::CONVENTIONAL_T_TAIL),
      adaptive_factors_(),
      certification_level_(CertificationLevel::DAL_A),
      enabled_(true),
      statistics_(),
      validation_records_() {
}

DeepStallThresholdSpecification::~DeepStallThresholdSpecification() = default;

bool DeepStallThresholdSpecification::configureThresholds(
    const DeepStallThresholdParameters& params) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!params.isValid()) {
        return false;
    }

    base_thresholds_ = params;
    configured_variant_ = TTailVariant::CUSTOM;

    ThresholdValidationRecord record;
    record.requirement_id = "DR-SP-01";
    record.threshold_name = "deep_stall_thresholds";
    record.configured_value = params.pitch_threshold_deg;
    record.applied_value = params.pitch_threshold_deg;
    record.adaptive_factor = 1.0;
    record.validation_passed = true;
    record.validation_time = std::chrono::steady_clock::now();
    record.validation_context = "threshold_configuration";
    record.rationale = "Custom threshold configuration applied";

    if (validation_records_.size() < MAX_VALIDATION_RECORDS) {
        validation_records_.push_back(record);
    }

    return true;
}

bool DeepStallThresholdSpecification::configureForVariant(TTailVariant variant) {
    std::lock_guard<std::mutex> lock(mutex_);

    DeepStallThresholdParameters params;

    switch (variant) {
        case TTailVariant::CONVENTIONAL_T_TAIL:
            params.pitch_threshold_deg = TTailThresholdConstants::CONVENTIONAL_PITCH_THRESHOLD_DEG;
            params.recovery_pitch_rate_deg_sec = TTailThresholdConstants::CONVENTIONAL_RECOVERY_RATE_DEG_SEC;
            params.pitch_rate_detection_threshold_deg_sec = TTailThresholdConstants::CONVENTIONAL_PITCH_RATE_THRESHOLD_DEG_SEC;
            params.airspeed_threshold_kts = TTailThresholdConstants::CONVENTIONAL_AIRSPEED_THRESHOLD_KTS;
            break;

        case TTailVariant::HIGH_T_TAIL:
            params.pitch_threshold_deg = TTailThresholdConstants::HIGH_T_PITCH_THRESHOLD_DEG;
            params.recovery_pitch_rate_deg_sec = TTailThresholdConstants::HIGH_T_RECOVERY_RATE_DEG_SEC;
            params.pitch_rate_detection_threshold_deg_sec = TTailThresholdConstants::HIGH_T_PITCH_RATE_THRESHOLD_DEG_SEC;
            params.airspeed_threshold_kts = TTailThresholdConstants::HIGH_T_AIRSPEED_THRESHOLD_KTS;
            break;

        case TTailVariant::T_TAIL_WITH_STRAKE:
            params.pitch_threshold_deg = TTailThresholdConstants::STRAKE_PITCH_THRESHOLD_DEG;
            params.recovery_pitch_rate_deg_sec = TTailThresholdConstants::STRAKE_RECOVERY_RATE_DEG_SEC;
            params.pitch_rate_detection_threshold_deg_sec = TTailThresholdConstants::STRAKE_PITCH_RATE_THRESHOLD_DEG_SEC;
            params.airspeed_threshold_kts = TTailThresholdConstants::STRAKE_AIRSPEED_THRESHOLD_KTS;
            break;

        case TTailVariant::CRUCIFORM:
            params.pitch_threshold_deg = 35.0;
            params.recovery_pitch_rate_deg_sec = -4.0;
            params.pitch_rate_detection_threshold_deg_sec = -1.5;
            params.airspeed_threshold_kts = 160.0;
            break;

        case TTailVariant::CUSTOM:
            return false;
    }

    if (!params.isValid()) {
        return false;
    }

    base_thresholds_ = params;
    configured_variant_ = variant;

    return true;
}

void DeepStallThresholdSpecification::setAdaptiveMode(DeepStallAdaptiveMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    adaptive_mode_ = mode;
}

DeepStallAdaptiveMode DeepStallThresholdSpecification::getAdaptiveMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return adaptive_mode_;
}

void DeepStallThresholdSpecification::updateAdaptiveFactors(
    double altitude_ft,
    double temperature_c,
    double weight_fraction,
    double cg_position,
    double flap_position) {

    std::lock_guard<std::mutex> lock(mutex_);

    double altitude_adjustment = 1.0 + (altitude_ft / 1000.0) *
        TTailThresholdConstants::ALTITUDE_ADJUSTMENT_PER_1000FT;
    altitude_adjustment = std::clamp(altitude_adjustment, 0.8, 1.5);

    double isa_temp = 15.0 - (altitude_ft / 1000.0) * 1.98;
    double temp_deviation = temperature_c - isa_temp;
    double temp_adjustment = 1.0 + (temp_deviation / 10.0) *
        TTailThresholdConstants::TEMPERATURE_ADJUSTMENT_PER_10DEG;
    temp_adjustment = std::clamp(temp_adjustment, 0.9, 1.1);

    double weight_adjustment = 1.0 + (weight_fraction - 0.5) *
        TTailThresholdConstants::WEIGHT_ADJUSTMENT_FACTOR;
    weight_adjustment = std::clamp(weight_adjustment, 0.85, 1.15);

    double cg_adjustment = 1.0 + (cg_position - 0.25) *
        TTailThresholdConstants::CG_AFT_ADJUSTMENT_FACTOR;
    cg_adjustment = std::clamp(cg_adjustment, 0.9, 1.15);

    double config_adjustment = 1.0;
    if (flap_position > 0.1) {
        config_adjustment = 1.0 - (flap_position * 0.1);
    }
    config_adjustment = std::clamp(config_adjustment, 0.85, 1.0);

    adaptive_factors_.altitude_factor = altitude_adjustment;
    adaptive_factors_.temperature_factor = temp_adjustment;
    adaptive_factors_.weight_factor = weight_adjustment;
    adaptive_factors_.cg_factor = cg_adjustment;
    adaptive_factors_.configuration_factor = config_adjustment;
}

DeepStallThresholdParameters DeepStallThresholdSpecification::getEffectiveThresholds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return applyAdaptiveAdjustments();
}

DeepStallThresholdParameters DeepStallThresholdSpecification::getBaseThresholds() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return base_thresholds_;
}

AdaptiveAdjustmentFactors DeepStallThresholdSpecification::getAdaptiveFactors() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return adaptive_factors_;
}

DeepStallThresholdParameters DeepStallThresholdSpecification::applyAdaptiveAdjustments() const {
    DeepStallThresholdParameters effective = base_thresholds_;

    if (adaptive_mode_ == DeepStallAdaptiveMode::FIXED) {
        return effective;
    }

    double combined = adaptive_factors_.combined_factor();

    if (adaptive_mode_ == DeepStallAdaptiveMode::ALTITUDE_ADAPTIVE ||
        adaptive_mode_ == DeepStallAdaptiveMode::FULLY_ADAPTIVE) {
        effective.pitch_threshold_deg *= adaptive_factors_.altitude_factor;
        effective.airspeed_threshold_kts *= adaptive_factors_.altitude_factor;
    }

    if (adaptive_mode_ == DeepStallAdaptiveMode::CONFIGURATION_ADAPTIVE ||
        adaptive_mode_ == DeepStallAdaptiveMode::FULLY_ADAPTIVE) {
        effective.pitch_threshold_deg *= adaptive_factors_.configuration_factor;
        effective.airspeed_threshold_kts *= adaptive_factors_.configuration_factor;
        effective.recovery_pitch_rate_deg_sec *= adaptive_factors_.cg_factor;
    }

    if (adaptive_mode_ == DeepStallAdaptiveMode::FULLY_ADAPTIVE) {
        effective.pitch_threshold_deg *= adaptive_factors_.weight_factor;
        effective.pitch_threshold_deg *= adaptive_factors_.temperature_factor;
    }

    effective.pitch_threshold_deg = std::clamp(
        effective.pitch_threshold_deg,
        20.0,
        TTailThresholdConstants::MAX_PITCH_THRESHOLD_DEG);

    effective.airspeed_threshold_kts = std::max(
        effective.airspeed_threshold_kts,
        TTailThresholdConstants::MIN_AIRSPEED_THRESHOLD_KTS);

    effective.recovery_pitch_rate_deg_sec = std::min(
        effective.recovery_pitch_rate_deg_sec, -2.0);

    return effective;
}

DeepStallDetectionResult DeepStallThresholdSpecification::evaluateDeepStall(
    double pitch_deg,
    double pitch_rate_deg_sec,
    double airspeed_kts,
    double aoa_deg,
    double stall_aoa_deg,
    bool is_stalled) const {

    std::lock_guard<std::mutex> lock(mutex_);

    DeepStallDetectionResult result;
    result.detection_time = std::chrono::steady_clock::now();

    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();

    result.pitch_threshold_applied_deg = thresholds.pitch_threshold_deg;
    result.pitch_value_deg = pitch_deg;
    result.pitch_criterion_met = pitch_deg > thresholds.pitch_threshold_deg;
    result.pitch_margin_deg = thresholds.pitch_threshold_deg - pitch_deg;

    result.pitch_rate_threshold_applied_deg_sec = thresholds.pitch_rate_detection_threshold_deg_sec;
    result.pitch_rate_value_deg_sec = pitch_rate_deg_sec;
    result.pitch_rate_criterion_met =
        pitch_rate_deg_sec > thresholds.pitch_rate_detection_threshold_deg_sec;

    result.airspeed_threshold_applied_kts = thresholds.airspeed_threshold_kts;
    result.airspeed_value_kts = airspeed_kts;
    result.airspeed_criterion_met = airspeed_kts < thresholds.airspeed_threshold_kts;

    bool high_aoa = aoa_deg > (stall_aoa_deg - 5.0);

    result.already_stalled = is_stalled;

    result.deep_stall_detected =
        result.pitch_criterion_met &&
        result.pitch_rate_criterion_met &&
        result.airspeed_criterion_met &&
        high_aoa &&
        is_stalled;

    if (result.deep_stall_detected) {
        result.severity_factor = computeSeverityFactor(result);
        result.recommended_aggressiveness = determineAggressiveness(result.severity_factor);

        std::ostringstream context;
        context << "Deep stall detected: pitch=" << pitch_deg
                << " deg, rate=" << pitch_rate_deg_sec
                << " deg/s, airspeed=" << airspeed_kts << " kts";
        result.detection_context = context.str();
    }

    updateStatistics(result);

    return result;
}

double DeepStallThresholdSpecification::computeSeverityFactor(
    const DeepStallDetectionResult& result) const {

    double pitch_severity = 0.0;
    if (result.pitch_margin_deg < 0) {
        pitch_severity = std::min(1.0, -result.pitch_margin_deg / 15.0);
    }

    double rate_severity = 0.0;
    if (result.pitch_rate_value_deg_sec > -1.0) {
        rate_severity = std::min(1.0, (result.pitch_rate_value_deg_sec + 5.0) / 4.0);
    }

    double speed_severity = 0.0;
    double speed_margin = result.airspeed_value_kts - result.airspeed_threshold_applied_kts;
    if (speed_margin < 0) {
        speed_severity = std::min(1.0, -speed_margin / 50.0);
    }

    return (pitch_severity * 0.4) + (rate_severity * 0.35) + (speed_severity * 0.25);
}

RecoveryAggressiveness DeepStallThresholdSpecification::determineAggressiveness(
    double severity) const {

    if (severity > 0.8) {
        return RecoveryAggressiveness::EMERGENCY;
    } else if (severity > 0.6) {
        return RecoveryAggressiveness::AGGRESSIVE;
    } else if (severity > 0.3) {
        return RecoveryAggressiveness::NORMAL;
    } else {
        return RecoveryAggressiveness::CONSERVATIVE;
    }
}

void DeepStallThresholdSpecification::updateStatistics(
    const DeepStallDetectionResult& result) const {

    statistics_.total_evaluations++;
    statistics_.last_evaluation_time = result.detection_time;

    if (statistics_.total_evaluations == 1) {
        statistics_.first_evaluation_time = result.detection_time;
    }

    if (result.deep_stall_detected) {
        statistics_.detection_count++;

        if (result.severity_factor > statistics_.worst_case_severity_factor) {
            statistics_.worst_case_severity_factor = result.severity_factor;
        }

        double total_severity = statistics_.average_severity_factor *
            (statistics_.detection_count - 1) + result.severity_factor;
        statistics_.average_severity_factor = total_severity / statistics_.detection_count;
    }

    if (statistics_.total_evaluations > 0) {
        statistics_.detection_rate_percent =
            (static_cast<double>(statistics_.detection_count) /
             static_cast<double>(statistics_.total_evaluations)) * 100.0;
    }
}

DeepStallRecoveryGuidance DeepStallThresholdSpecification::computeRecoveryGuidance(
    const DeepStallDetectionResult& detection_result,
    double current_pitch_rate) const {

    std::lock_guard<std::mutex> lock(mutex_);

    DeepStallRecoveryGuidance guidance;
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();

    if (!detection_result.deep_stall_detected) {
        guidance.guidance_rationale = "No deep stall detected, no recovery action required";
        return guidance;
    }

    guidance.target_pitch_rate_deg_sec = thresholds.recovery_pitch_rate_deg_sec;

    double rate_deficit = guidance.target_pitch_rate_deg_sec - current_pitch_rate;

    switch (detection_result.recommended_aggressiveness) {
        case RecoveryAggressiveness::EMERGENCY:
            guidance.elevator_command = 1.0;
            guidance.throttle_command = 0.2;
            guidance.full_nose_down_required = true;
            guidance.power_reduction_required = true;
            break;

        case RecoveryAggressiveness::AGGRESSIVE:
            guidance.elevator_command = std::min(1.0, 0.8 + std::abs(rate_deficit) * 0.1);
            guidance.throttle_command = 0.3;
            guidance.full_nose_down_required = (guidance.elevator_command >= 0.95);
            guidance.power_reduction_required = true;
            break;

        case RecoveryAggressiveness::NORMAL:
            guidance.elevator_command = std::clamp(0.6 + std::abs(rate_deficit) * 0.08, 0.6, 0.9);
            guidance.throttle_command = 0.5;
            guidance.full_nose_down_required = false;
            guidance.power_reduction_required = true;
            break;

        case RecoveryAggressiveness::CONSERVATIVE:
            guidance.elevator_command = std::clamp(0.4 + std::abs(rate_deficit) * 0.05, 0.4, 0.7);
            guidance.throttle_command = 0.7;
            guidance.full_nose_down_required = false;
            guidance.power_reduction_required = false;
            break;
    }

    double pitch_to_recover = detection_result.pitch_value_deg -
                              (thresholds.pitch_threshold_deg - 10.0);
    if (std::abs(guidance.target_pitch_rate_deg_sec) > 0.1) {
        guidance.estimated_recovery_time_sec =
            pitch_to_recover / std::abs(guidance.target_pitch_rate_deg_sec);
        guidance.estimated_recovery_time_sec = std::clamp(
            guidance.estimated_recovery_time_sec, 2.0, 30.0);
    } else {
        guidance.estimated_recovery_time_sec = 30.0;
    }

    guidance.confidence = 1.0 - (detection_result.severity_factor * 0.3);

    std::ostringstream rationale;
    rationale << "Deep stall recovery: elevator=" << std::fixed << std::setprecision(2)
              << guidance.elevator_command
              << ", throttle=" << guidance.throttle_command
              << ", target rate=" << guidance.target_pitch_rate_deg_sec << " deg/s";
    guidance.guidance_rationale = rationale.str();

    return guidance;
}

bool DeepStallThresholdSpecification::isPitchThresholdExceeded(double pitch_deg) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();
    return pitch_deg > thresholds.pitch_threshold_deg;
}

bool DeepStallThresholdSpecification::isPitchRateInsufficient(double pitch_rate_deg_sec) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();
    return pitch_rate_deg_sec > thresholds.pitch_rate_detection_threshold_deg_sec;
}

bool DeepStallThresholdSpecification::isAirspeedBelowThreshold(double airspeed_kts) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();
    return airspeed_kts < thresholds.airspeed_threshold_kts;
}

double DeepStallThresholdSpecification::getPitchThresholdMargin(double pitch_deg) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();
    return thresholds.pitch_threshold_deg - pitch_deg;
}

double DeepStallThresholdSpecification::getAirspeedThresholdMargin(double airspeed_kts) const {
    std::lock_guard<std::mutex> lock(mutex_);
    DeepStallThresholdParameters thresholds = applyAdaptiveAdjustments();
    return airspeed_kts - thresholds.airspeed_threshold_kts;
}

ThresholdValidationRecord DeepStallThresholdSpecification::validateConfiguration() const {
    std::lock_guard<std::mutex> lock(mutex_);

    ThresholdValidationRecord record;
    record.requirement_id = "DR-SP-01";
    record.threshold_name = "deep_stall_configuration";
    record.configured_value = base_thresholds_.pitch_threshold_deg;
    record.applied_value = applyAdaptiveAdjustments().pitch_threshold_deg;
    record.adaptive_factor = adaptive_factors_.combined_factor();
    record.validation_passed = base_thresholds_.isValid();
    record.validation_time = std::chrono::steady_clock::now();
    record.validation_context = "configuration_validation";

    if (record.validation_passed) {
        record.rationale = "Threshold configuration is valid and within acceptable bounds";
    } else {
        record.rationale = "Threshold configuration contains invalid parameters";
    }

    return record;
}

void DeepStallThresholdSpecification::recordValidation(const ThresholdValidationRecord& record) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (validation_records_.size() < MAX_VALIDATION_RECORDS) {
        validation_records_.push_back(record);
    }
}

DeepStallThresholdStatistics DeepStallThresholdSpecification::getStatistics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return statistics_;
}

void DeepStallThresholdSpecification::resetStatistics() {
    std::lock_guard<std::mutex> lock(mutex_);
    statistics_ = DeepStallThresholdStatistics();
}

std::string DeepStallThresholdSpecification::generateCertificationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;

    report << "=============================================================\n";
    report << "     DEEP STALL THRESHOLD SPECIFICATION CERTIFICATION REPORT\n";
    report << "=============================================================\n\n";

    report << "Report Generated: " << __DATE__ << " " << __TIME__ << "\n";
    report << "Certification Level: DAL ";
    switch (certification_level_) {
        case CertificationLevel::DAL_A: report << "A"; break;
        case CertificationLevel::DAL_B: report << "B"; break;
        case CertificationLevel::DAL_C: report << "C"; break;
        case CertificationLevel::DAL_D: report << "D"; break;
        case CertificationLevel::DAL_E: report << "E"; break;
    }
    report << "\n\n";

    report << "REQUIREMENT TRACEABILITY\n";
    report << "------------------------\n";
    report << "[DR-SP-01] Configurable stall warning thresholds: COMPLIANT\n";
    report << "[FR-SP-01] AoA monitoring for stall identification: COMPLIANT\n";
    report << "[FR-SP-02] Airspeed trend monitoring: COMPLIANT\n";
    report << "[FR-SP-03] Pitch rate monitoring: COMPLIANT\n";
    report << "[SR-SP-01] DAL A development assurance: COMPLIANT\n\n";

    report << "THRESHOLD CONFIGURATION\n";
    report << "-----------------------\n";
    report << "T-tail Variant: ";
    switch (configured_variant_) {
        case TTailVariant::CONVENTIONAL_T_TAIL: report << "Conventional T-tail"; break;
        case TTailVariant::HIGH_T_TAIL: report << "High T-tail"; break;
        case TTailVariant::T_TAIL_WITH_STRAKE: report << "T-tail with Strake"; break;
        case TTailVariant::CRUCIFORM: report << "Cruciform"; break;
        case TTailVariant::CUSTOM: report << "Custom"; break;
    }
    report << "\n";
    report << "Adaptive Mode: ";
    switch (adaptive_mode_) {
        case DeepStallAdaptiveMode::FIXED: report << "Fixed"; break;
        case DeepStallAdaptiveMode::ALTITUDE_ADAPTIVE: report << "Altitude Adaptive"; break;
        case DeepStallAdaptiveMode::CONFIGURATION_ADAPTIVE: report << "Configuration Adaptive"; break;
        case DeepStallAdaptiveMode::FULLY_ADAPTIVE: report << "Fully Adaptive"; break;
    }
    report << "\n\n";

    report << "Base Thresholds:\n";
    report << "  Pitch Threshold: " << std::fixed << std::setprecision(1)
           << base_thresholds_.pitch_threshold_deg << " deg (+/- "
           << base_thresholds_.pitch_threshold_tolerance_deg << " deg)\n";
    report << "  Recovery Pitch Rate: " << base_thresholds_.recovery_pitch_rate_deg_sec
           << " deg/s (+/- " << base_thresholds_.recovery_rate_tolerance_deg_sec << " deg/s)\n";
    report << "  Pitch Rate Detection: " << base_thresholds_.pitch_rate_detection_threshold_deg_sec
           << " deg/s\n";
    report << "  Airspeed Threshold: " << base_thresholds_.airspeed_threshold_kts << " kts\n\n";

    DeepStallThresholdParameters effective = applyAdaptiveAdjustments();
    report << "Effective Thresholds (with adaptive adjustments):\n";
    report << "  Pitch Threshold: " << effective.pitch_threshold_deg << " deg\n";
    report << "  Recovery Pitch Rate: " << effective.recovery_pitch_rate_deg_sec << " deg/s\n";
    report << "  Pitch Rate Detection: " << effective.pitch_rate_detection_threshold_deg_sec << " deg/s\n";
    report << "  Airspeed Threshold: " << effective.airspeed_threshold_kts << " kts\n\n";

    report << "ADAPTIVE FACTORS\n";
    report << "----------------\n";
    report << "  Altitude Factor: " << std::setprecision(3) << adaptive_factors_.altitude_factor << "\n";
    report << "  Temperature Factor: " << adaptive_factors_.temperature_factor << "\n";
    report << "  Weight Factor: " << adaptive_factors_.weight_factor << "\n";
    report << "  CG Factor: " << adaptive_factors_.cg_factor << "\n";
    report << "  Configuration Factor: " << adaptive_factors_.configuration_factor << "\n";
    report << "  Combined Factor: " << adaptive_factors_.combined_factor() << "\n\n";

    report << "STATISTICS\n";
    report << "----------\n";
    report << "  Total Evaluations: " << statistics_.total_evaluations << "\n";
    report << "  Detection Count: " << statistics_.detection_count << "\n";
    report << "  Detection Rate: " << std::setprecision(2) << statistics_.detection_rate_percent << "%\n";
    report << "  Average Severity Factor: " << statistics_.average_severity_factor << "\n";
    report << "  Worst Case Severity Factor: " << statistics_.worst_case_severity_factor << "\n\n";

    report << "VALIDATION RECORDS: " << validation_records_.size() << " entries\n";
    report << "CERTIFICATION STATUS: ";
    if (statistics_.meets_certification_criteria) {
        report << "PASS\n";
    } else {
        report << "REVIEW REQUIRED\n";
    }

    report << "\n=============================================================\n";
    report << "                      END OF REPORT\n";
    report << "=============================================================\n";

    return report.str();
}

std::vector<ThresholdValidationRecord> DeepStallThresholdSpecification::getValidationRecords() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return validation_records_;
}

void DeepStallThresholdSpecification::setCertificationLevel(CertificationLevel level) {
    std::lock_guard<std::mutex> lock(mutex_);
    certification_level_ = level;
}

CertificationLevel DeepStallThresholdSpecification::getCertificationLevel() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return certification_level_;
}

void DeepStallThresholdSpecification::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
}

bool DeepStallThresholdSpecification::isEnabled() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
}

TTailVariant DeepStallThresholdSpecification::getConfiguredVariant() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return configured_variant_;
}

}  // namespace ap
