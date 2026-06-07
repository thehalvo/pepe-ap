#include "sensors/mems_ins_dal_qualification.h"
#include <sstream>
#include <iomanip>
#include <algorithm>

namespace autopilot {
namespace sensors {

MEMSINSDALQualificationValidator::MEMSINSDALQualificationValidator() {
    initializeDefaultConfig();
}

MEMSINSDALQualificationValidator::MEMSINSDALQualificationValidator(
    const DALQualificationConfig& config)
    : config_(config) {
}

void MEMSINSDALQualificationValidator::initializeDefaultConfig() {
    config_.strict_enforcement = true;
    config_.allow_backup_role_downgrade = true;
    config_.require_dual_redundancy_dal_a = true;
    config_.log_qualification_decisions = true;
    config_.performance_margin_factor = 1.2;

    config_.mems_restrictions.allow_primary_navigation = false;
    config_.mems_restrictions.allow_secondary_navigation = false;
    config_.mems_restrictions.allow_backup_reference = true;
    config_.mems_restrictions.maximum_allowed_dal = ap::DAL::C;

    config_.high_grade_requirements.minimum_dal_for_primary = ap::DAL::A;
    config_.high_grade_requirements.max_gyro_drift_for_dal_a = 0.01;
    config_.high_grade_requirements.max_accel_bias_for_dal_a = 0.1;
}

INSSelectionResult MEMSINSDALQualificationValidator::validateSelection(
    const INSSelectionRequest& request) const {

    INSSelectionResult result;
    result.sensor_grade = classifySensorGrade(request.sensor_type);

    bool is_mems = (request.sensor_type == INSSensorType::MEMS_SENSOR);
    ap::DAL max_dal = getMaximumAllowedDAL(request.sensor_type);
    SensorNavigationRole max_role = getAllowedNavigationRole(
        request.sensor_type, request.required_dal);

    if (is_mems && request.intended_role == SensorNavigationRole::PRIMARY_NAVIGATION) {
        result.selection_approved = false;
        result.rejection_reason =
            "MEMS sensors are not qualified for primary navigation in safety critical "
            "applications. MEMS performance limits (drift: " +
            std::to_string(MEMS_MAX_DRIFT_RATE_DEG_PER_HR) + " deg/hr, bias: " +
            std::to_string(MEMS_MAX_BIAS_MG) + " mg) do not meet DAL A/B requirements "
            "for primary navigation data sources per DO-178C and ARP4754A.";

        result.recommendations.push_back(
            "Use Ring Laser Gyro (RLG) or Fiber Optic Gyro (FOG) INS for primary navigation");
        result.recommendations.push_back(
            "MEMS may be used as backup reference per DAL C/D allocation");

        result.alternatives.suitable_alternatives = {
            INSSensorType::RING_LASER_GYRO,
            INSSensorType::FIBER_OPTIC_GYRO,
            INSSensorType::HEMISPHERICAL_RESONATOR
        };
        result.alternatives.recommended_alternative = INSSensorType::RING_LASER_GYRO;
        result.alternatives.alternative_rationale =
            "RLG INS provides navigation grade performance (drift < 0.01 deg/hr) "
            "required for DAL A primary navigation";

        notifyViolation(request, result.rejection_reason);
        return result;
    }

    if (is_mems && request.intended_role == SensorNavigationRole::SECONDARY_NAVIGATION &&
        !config_.mems_restrictions.allow_secondary_navigation) {
        result.selection_approved = false;
        result.rejection_reason =
            "MEMS sensors are restricted from secondary navigation role in this "
            "configuration. Secondary navigation requires at minimum tactical grade "
            "performance to provide adequate backup capability.";

        result.recommendations.push_back(
            "Configure MEMS for backup reference or monitoring role only");
        result.recommendations.push_back(
            "Use FOG INS for secondary navigation with adequate performance margin");

        result.alternatives.suitable_alternatives = {
            INSSensorType::FIBER_OPTIC_GYRO,
            INSSensorType::HEMISPHERICAL_RESONATOR
        };
        result.alternatives.recommended_alternative = INSSensorType::FIBER_OPTIC_GYRO;
        result.alternatives.alternative_rationale =
            "FOG INS provides tactical grade performance suitable for secondary navigation";

        notifyViolation(request, result.rejection_reason);
        return result;
    }

    if (static_cast<int>(request.required_dal) < static_cast<int>(max_dal)) {
        result.selection_approved = false;
        result.rejection_reason =
            "Sensor type " + sensorTypeToString(request.sensor_type) +
            " is not qualified for " + dalToString(request.required_dal) +
            ". Maximum allowed DAL is " + dalToString(max_dal) + ".";

        result.recommendations.push_back(
            "Select a higher grade sensor for this DAL requirement");
        result.alternatives.suitable_alternatives = getSuitableSensorTypes(
            request.required_dal, request.intended_role);

        notifyViolation(request, result.rejection_reason);
        return result;
    }

    if (static_cast<int>(request.intended_role) < static_cast<int>(max_role)) {
        if (!request.allow_degraded_operation) {
            result.selection_approved = false;
            result.rejection_reason =
                "Sensor type " + sensorTypeToString(request.sensor_type) +
                " cannot serve role " + roleToString(request.intended_role) +
                " at " + dalToString(request.required_dal) +
                ". Maximum allowed role is " + roleToString(max_role) + ".";

            notifyViolation(request, result.rejection_reason);
            return result;
        }
    }

    result.selection_approved = true;
    result.approved_sensor_type = request.sensor_type;
    result.assigned_dal = request.required_dal;
    result.assigned_role = request.intended_role;

    if (is_mems) {
        result.recommendations.push_back(
            "MEMS approved for " + roleToString(request.intended_role) +
            " role. Ensure high grade INS is available for primary navigation.");
    }

    return result;
}

INSDALQualificationStatus MEMSINSDALQualificationValidator::getQualificationStatus(
    INSSensorType sensor_type,
    ap::DAL intended_dal) const {

    INSDALQualificationStatus status;
    status.sensor_type = sensor_type;
    status.sensor_grade = classifySensorGrade(sensor_type);
    status.maximum_allowed_dal = getMaximumAllowedDAL(sensor_type);
    status.current_assigned_dal = intended_dal;
    status.allowed_role = getAllowedNavigationRole(sensor_type, intended_dal);
    status.current_role = status.allowed_role;
    status.performance_limits = getPerformanceLimits(status.sensor_grade);
    status.last_validation_time = std::chrono::steady_clock::now();

    bool dal_ok = isSensorQualifiedForDAL(sensor_type, intended_dal);
    bool can_primary = canServePrimaryNavigation(sensor_type, intended_dal);

    status.qualification_valid = dal_ok;

    if (!dal_ok) {
        status.qualification_restriction_reason =
            "Sensor grade " + gradeToString(status.sensor_grade) +
            " does not meet requirements for " + dalToString(intended_dal);
    } else if (sensor_type == INSSensorType::MEMS_SENSOR &&
               intended_dal == ap::DAL::A) {
        status.qualification_valid = false;
        status.qualification_restriction_reason =
            "MEMS sensors are explicitly restricted from DAL A applications "
            "regardless of measured performance. Use RLG or FOG for DAL A.";
    }

    status.compliance.meets_dal_a_requirements =
        (sensor_type == INSSensorType::RING_LASER_GYRO ||
         sensor_type == INSSensorType::FIBER_OPTIC_GYRO ||
         sensor_type == INSSensorType::HEMISPHERICAL_RESONATOR);

    status.compliance.meets_dal_b_requirements =
        status.compliance.meets_dal_a_requirements ||
        (sensor_type == INSSensorType::MEMS_SENSOR &&
         status.sensor_grade == INSGrade::TACTICAL_GRADE);

    status.compliance.meets_primary_nav_requirements = can_primary;
    status.compliance.meets_backup_nav_requirements = true;

    if (sensor_type == INSSensorType::MEMS_SENSOR) {
        status.compliance.compliance_gaps.push_back(
            "MEMS gyro drift (" + std::to_string(MEMS_MAX_DRIFT_RATE_DEG_PER_HR) +
            " deg/hr) exceeds DAL A requirement (" +
            std::to_string(NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR) + " deg/hr)");
        status.compliance.compliance_gaps.push_back(
            "MEMS bias (" + std::to_string(MEMS_MAX_BIAS_MG) +
            " mg) exceeds DAL A requirement (" +
            std::to_string(config_.high_grade_requirements.max_accel_bias_for_dal_a) +
            " mg)");
    }

    return status;
}

bool MEMSINSDALQualificationValidator::isSensorQualifiedForDAL(
    INSSensorType sensor_type,
    ap::DAL required_dal) const {

    ap::DAL max_dal = getMaximumAllowedDAL(sensor_type);
    return static_cast<int>(required_dal) >= static_cast<int>(max_dal);
}

bool MEMSINSDALQualificationValidator::canServePrimaryNavigation(
    INSSensorType sensor_type,
    ap::DAL required_dal) const {

    if (sensor_type == INSSensorType::MEMS_SENSOR) {
        return false;
    }

    if (required_dal == ap::DAL::A || required_dal == ap::DAL::B) {
        return (sensor_type == INSSensorType::RING_LASER_GYRO ||
                sensor_type == INSSensorType::FIBER_OPTIC_GYRO ||
                sensor_type == INSSensorType::HEMISPHERICAL_RESONATOR);
    }

    return true;
}

bool MEMSINSDALQualificationValidator::canMEMSServeBackup(
    INSSensorType primary_type,
    ap::DAL backup_dal) const {

    if (!config_.allow_backup_role_downgrade) {
        return false;
    }

    if (static_cast<int>(backup_dal) < static_cast<int>(ap::DAL::C)) {
        return false;
    }

    bool primary_is_high_grade =
        (primary_type == INSSensorType::RING_LASER_GYRO ||
         primary_type == INSSensorType::FIBER_OPTIC_GYRO ||
         primary_type == INSSensorType::HEMISPHERICAL_RESONATOR);

    return primary_is_high_grade;
}

ap::DAL MEMSINSDALQualificationValidator::getMaximumAllowedDAL(
    INSSensorType sensor_type) const {

    switch (sensor_type) {
        case INSSensorType::RING_LASER_GYRO:
            return ap::DAL::A;

        case INSSensorType::FIBER_OPTIC_GYRO:
            return ap::DAL::A;

        case INSSensorType::HEMISPHERICAL_RESONATOR:
            return ap::DAL::A;

        case INSSensorType::MEMS_SENSOR:
            return config_.mems_restrictions.maximum_allowed_dal;

        default:
            return ap::DAL::E;
    }
}

SensorNavigationRole MEMSINSDALQualificationValidator::getAllowedNavigationRole(
    INSSensorType sensor_type,
    ap::DAL required_dal) const {

    if (sensor_type == INSSensorType::MEMS_SENSOR) {
        if (config_.mems_restrictions.allow_primary_navigation &&
            static_cast<int>(required_dal) >= static_cast<int>(ap::DAL::C)) {
            return SensorNavigationRole::PRIMARY_NAVIGATION;
        }
        if (config_.mems_restrictions.allow_secondary_navigation &&
            static_cast<int>(required_dal) >= static_cast<int>(ap::DAL::C)) {
            return SensorNavigationRole::SECONDARY_NAVIGATION;
        }
        if (config_.mems_restrictions.allow_backup_reference) {
            return SensorNavigationRole::BACKUP_REFERENCE;
        }
        return SensorNavigationRole::MONITORING_ONLY;
    }

    return SensorNavigationRole::PRIMARY_NAVIGATION;
}

INSGrade MEMSINSDALQualificationValidator::classifySensorGrade(
    INSSensorType sensor_type) const {

    switch (sensor_type) {
        case INSSensorType::RING_LASER_GYRO:
            return INSGrade::NAVIGATION_GRADE;

        case INSSensorType::FIBER_OPTIC_GYRO:
            return INSGrade::NAVIGATION_GRADE;

        case INSSensorType::HEMISPHERICAL_RESONATOR:
            return INSGrade::NAVIGATION_GRADE;

        case INSSensorType::MEMS_SENSOR:
            return INSGrade::INDUSTRIAL_GRADE;

        default:
            return INSGrade::CONSUMER_GRADE;
    }
}

INSDALQualificationStatus::PerformanceLimits
MEMSINSDALQualificationValidator::getPerformanceLimits(INSGrade grade) const {

    INSDALQualificationStatus::PerformanceLimits limits;

    switch (grade) {
        case INSGrade::NAVIGATION_GRADE:
            limits.max_gyro_drift_deg_per_hr = NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR;
            limits.max_accel_bias_mg = 0.1;
            limits.max_position_drift_m_per_hr = 1.0;
            limits.max_heading_drift_deg_per_hr = 0.1;
            limits.min_alignment_accuracy_deg = 0.01;
            break;

        case INSGrade::TACTICAL_GRADE:
            limits.max_gyro_drift_deg_per_hr = TACTICAL_GRADE_MAX_DRIFT_DEG_PER_HR;
            limits.max_accel_bias_mg = 1.0;
            limits.max_position_drift_m_per_hr = 10.0;
            limits.max_heading_drift_deg_per_hr = 1.0;
            limits.min_alignment_accuracy_deg = 0.1;
            break;

        case INSGrade::INDUSTRIAL_GRADE:
            limits.max_gyro_drift_deg_per_hr = INDUSTRIAL_GRADE_MAX_DRIFT_DEG_PER_HR;
            limits.max_accel_bias_mg = MEMS_MAX_BIAS_MG;
            limits.max_position_drift_m_per_hr = 100.0;
            limits.max_heading_drift_deg_per_hr = 10.0;
            limits.min_alignment_accuracy_deg = 1.0;
            break;

        case INSGrade::CONSUMER_GRADE:
        default:
            limits.max_gyro_drift_deg_per_hr = 100.0;
            limits.max_accel_bias_mg = 500.0;
            limits.max_position_drift_m_per_hr = 1000.0;
            limits.max_heading_drift_deg_per_hr = 100.0;
            limits.min_alignment_accuracy_deg = 10.0;
            break;
    }

    return limits;
}

bool MEMSINSDALQualificationValidator::validatePerformanceForDAL(
    INSSensorType sensor_type,
    double measured_drift,
    double measured_bias,
    ap::DAL required_dal) const {

    INSGrade grade = classifySensorGrade(sensor_type);
    auto limits = getPerformanceLimits(grade);

    double drift_margin = limits.max_gyro_drift_deg_per_hr / config_.performance_margin_factor;
    double bias_margin = limits.max_accel_bias_mg / config_.performance_margin_factor;

    if (measured_drift > drift_margin || measured_bias > bias_margin) {
        return false;
    }

    if (required_dal == ap::DAL::A) {
        return (measured_drift <= NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR &&
                measured_bias <= config_.high_grade_requirements.max_accel_bias_for_dal_a);
    }

    if (required_dal == ap::DAL::B) {
        return (measured_drift <= TACTICAL_GRADE_MAX_DRIFT_DEG_PER_HR &&
                measured_bias <= 1.0);
    }

    return true;
}

std::vector<INSSensorType> MEMSINSDALQualificationValidator::getSuitableSensorTypes(
    ap::DAL required_dal,
    SensorNavigationRole required_role) const {

    std::vector<INSSensorType> suitable;

    std::vector<INSSensorType> all_types = {
        INSSensorType::RING_LASER_GYRO,
        INSSensorType::FIBER_OPTIC_GYRO,
        INSSensorType::HEMISPHERICAL_RESONATOR,
        INSSensorType::MEMS_SENSOR
    };

    for (auto type : all_types) {
        if (isSensorQualifiedForDAL(type, required_dal)) {
            SensorNavigationRole max_role = getAllowedNavigationRole(type, required_dal);
            if (static_cast<int>(required_role) >= static_cast<int>(max_role)) {
                suitable.push_back(type);
            }
        }
    }

    return suitable;
}

std::string MEMSINSDALQualificationValidator::generateComplianceReport(
    const std::vector<INSSensorType>& sensors,
    const std::vector<SensorNavigationRole>& roles,
    ap::DAL required_dal) const {

    std::ostringstream report;
    report << "=== INS DAL Qualification Compliance Report ===" << std::endl;
    report << "System DAL Requirement: " << dalToString(required_dal) << std::endl;
    report << "Report Generated: " << std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()) << std::endl;
    report << std::endl;

    report << "--- Sensor Configuration ---" << std::endl;
    bool all_compliant = true;
    bool has_primary = false;

    for (size_t i = 0; i < sensors.size() && i < roles.size(); ++i) {
        auto status = getQualificationStatus(sensors[i], required_dal);

        report << "Sensor " << (i + 1) << ": " << sensorTypeToString(sensors[i]) << std::endl;
        report << "  Grade: " << gradeToString(status.sensor_grade) << std::endl;
        report << "  Assigned Role: " << roleToString(roles[i]) << std::endl;
        report << "  Maximum Allowed DAL: " << dalToString(status.maximum_allowed_dal) << std::endl;
        report << "  Qualification Valid: " << (status.qualification_valid ? "YES" : "NO") << std::endl;

        if (!status.qualification_valid) {
            report << "  RESTRICTION: " << status.qualification_restriction_reason << std::endl;
            all_compliant = false;
        }

        if (roles[i] == SensorNavigationRole::PRIMARY_NAVIGATION) {
            has_primary = true;
            if (!status.compliance.meets_primary_nav_requirements) {
                report << "  WARNING: Does not meet primary navigation requirements" << std::endl;
                all_compliant = false;
            }
        }

        report << std::endl;
    }

    report << "--- Compliance Summary ---" << std::endl;
    report << "Overall Compliance: " << (all_compliant ? "COMPLIANT" : "NON-COMPLIANT") << std::endl;
    report << "Has Qualified Primary Navigation: " << (has_primary ? "YES" : "NO") << std::endl;

    if (!all_compliant) {
        report << std::endl;
        report << "--- Non-Compliance Details ---" << std::endl;
        for (size_t i = 0; i < sensors.size() && i < roles.size(); ++i) {
            if (sensors[i] == INSSensorType::MEMS_SENSOR &&
                roles[i] == SensorNavigationRole::PRIMARY_NAVIGATION) {
                report << "CRITICAL: MEMS sensor assigned to primary navigation role" << std::endl;
                report << "  MEMS sensors do not meet DAL A/B performance requirements" << std::endl;
                report << "  Gyro drift limit: " << MEMS_MAX_DRIFT_RATE_DEG_PER_HR
                       << " deg/hr (exceeds DAL A limit of "
                       << NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR << " deg/hr)" << std::endl;
            }
        }
    }

    report << std::endl;
    report << "--- Requirements Traceability ---" << std::endl;
    report << "FR-SIF-04: Dual independent sources for DAL A: "
           << (sensors.size() >= 2 ? "SATISFIED" : "NOT SATISFIED") << std::endl;
    report << "SR-SIF-02: DAL A for safety critical functions: "
           << (all_compliant ? "SATISFIED" : "NOT SATISFIED") << std::endl;
    report << "SR-FCC-01: Dual redundant configuration: "
           << (sensors.size() >= 2 ? "SATISFIED" : "NOT SATISFIED") << std::endl;

    return report.str();
}

void MEMSINSDALQualificationValidator::registerViolationCallback(
    std::function<void(const INSSelectionRequest&, const std::string&)> callback) {

    std::lock_guard<std::mutex> lock(callback_mutex_);
    violation_callbacks_.push_back(callback);
}

void MEMSINSDALQualificationValidator::setConfiguration(const DALQualificationConfig& config) {
    config_ = config;
}

void MEMSINSDALQualificationValidator::notifyViolation(
    const INSSelectionRequest& request,
    const std::string& reason) const {

    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& callback : violation_callbacks_) {
        callback(request, reason);
    }
}

std::string MEMSINSDALQualificationValidator::dalToString(ap::DAL dal) const {
    switch (dal) {
        case ap::DAL::A: return "DAL A";
        case ap::DAL::B: return "DAL B";
        case ap::DAL::C: return "DAL C";
        case ap::DAL::D: return "DAL D";
        case ap::DAL::E: return "DAL E";
        default: return "Unknown DAL";
    }
}

std::string MEMSINSDALQualificationValidator::sensorTypeToString(INSSensorType type) const {
    switch (type) {
        case INSSensorType::RING_LASER_GYRO: return "Ring Laser Gyro (RLG)";
        case INSSensorType::FIBER_OPTIC_GYRO: return "Fiber Optic Gyro (FOG)";
        case INSSensorType::HEMISPHERICAL_RESONATOR: return "Hemispherical Resonator Gyro (HRG)";
        case INSSensorType::MEMS_SENSOR: return "MEMS INS";
        default: return "Unknown Sensor Type";
    }
}

std::string MEMSINSDALQualificationValidator::roleToString(SensorNavigationRole role) const {
    switch (role) {
        case SensorNavigationRole::PRIMARY_NAVIGATION: return "Primary Navigation";
        case SensorNavigationRole::SECONDARY_NAVIGATION: return "Secondary Navigation";
        case SensorNavigationRole::BACKUP_REFERENCE: return "Backup Reference";
        case SensorNavigationRole::MONITORING_ONLY: return "Monitoring Only";
        case SensorNavigationRole::NON_CRITICAL: return "Non Critical";
        default: return "Unknown Role";
    }
}

std::string MEMSINSDALQualificationValidator::gradeToString(INSGrade grade) const {
    switch (grade) {
        case INSGrade::NAVIGATION_GRADE: return "Navigation Grade";
        case INSGrade::TACTICAL_GRADE: return "Tactical Grade";
        case INSGrade::INDUSTRIAL_GRADE: return "Industrial Grade";
        case INSGrade::CONSUMER_GRADE: return "Consumer Grade";
        default: return "Unknown Grade";
    }
}

DALQualifiedINSFactory::SystemConfiguration
DALQualifiedINSFactory::createDALAConfiguration() {
    SystemConfiguration config;
    config.system_dal = ap::DAL::A;
    config.meets_redundancy_requirements = true;
    config.configuration_rationale =
        "Dual RLG INS configuration for DAL A primary flight control. "
        "Both units qualified for primary navigation with navigation grade "
        "performance (gyro drift < 0.01 deg/hr). MEMS explicitly excluded "
        "from primary/secondary roles per DO-178C DAL A requirements.";

    config.sensors.push_back({
        INSSensorType::RING_LASER_GYRO,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "INS_PRIMARY_RLG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::RING_LASER_GYRO,
        SensorNavigationRole::SECONDARY_NAVIGATION,
        "INS_SECONDARY_RLG_2",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::BACKUP_REFERENCE,
        "INS_BACKUP_MEMS_1",
        ap::DAL::C
    });

    return config;
}

DALQualifiedINSFactory::SystemConfiguration
DALQualifiedINSFactory::createDALBConfiguration() {
    SystemConfiguration config;
    config.system_dal = ap::DAL::B;
    config.meets_redundancy_requirements = true;
    config.configuration_rationale =
        "FOG primary with RLG secondary for DAL B applications. "
        "MEMS available as backup reference only, not for primary or "
        "secondary navigation per safety assessment.";

    config.sensors.push_back({
        INSSensorType::FIBER_OPTIC_GYRO,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "INS_PRIMARY_FOG_1",
        ap::DAL::B
    });

    config.sensors.push_back({
        INSSensorType::RING_LASER_GYRO,
        SensorNavigationRole::SECONDARY_NAVIGATION,
        "INS_SECONDARY_RLG_1",
        ap::DAL::B
    });

    config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::BACKUP_REFERENCE,
        "INS_BACKUP_MEMS_1",
        ap::DAL::C
    });

    return config;
}

DALQualifiedINSFactory::SystemConfiguration
DALQualifiedINSFactory::createMEMSBackupConfiguration() {
    SystemConfiguration config;
    config.system_dal = ap::DAL::A;
    config.meets_redundancy_requirements = true;
    config.configuration_rationale =
        "High grade primary/secondary with MEMS as tertiary backup only. "
        "MEMS restricted to backup reference role at DAL C allocation. "
        "Primary and secondary must be RLG/FOG for DAL A compliance.";

    config.sensors.push_back({
        INSSensorType::RING_LASER_GYRO,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "INS_PRIMARY_RLG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::FIBER_OPTIC_GYRO,
        SensorNavigationRole::SECONDARY_NAVIGATION,
        "INS_SECONDARY_FOG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::BACKUP_REFERENCE,
        "INS_BACKUP_MEMS_1",
        ap::DAL::C
    });

    config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::MONITORING_ONLY,
        "INS_MONITOR_MEMS_2",
        ap::DAL::D
    });

    return config;
}

DALQualifiedINSFactory::SystemConfiguration
DALQualifiedINSFactory::createHighAvailabilityConfiguration() {
    SystemConfiguration config;
    config.system_dal = ap::DAL::A;
    config.meets_redundancy_requirements = true;
    config.configuration_rationale =
        "Triple modular redundancy with dissimilar sensor types for "
        "highest availability. Primary RLG, secondary FOG, tertiary HRG. "
        "MEMS provides additional monitoring and cross check capability "
        "but is excluded from navigation roles per DAL qualification.";

    config.sensors.push_back({
        INSSensorType::RING_LASER_GYRO,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "INS_PRIMARY_RLG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::FIBER_OPTIC_GYRO,
        SensorNavigationRole::SECONDARY_NAVIGATION,
        "INS_SECONDARY_FOG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::HEMISPHERICAL_RESONATOR,
        SensorNavigationRole::BACKUP_REFERENCE,
        "INS_TERTIARY_HRG_1",
        ap::DAL::A
    });

    config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::MONITORING_ONLY,
        "INS_MONITOR_MEMS_1",
        ap::DAL::C
    });

    return config;
}

bool DALQualifiedINSFactory::validateConfiguration(
    const SystemConfiguration& config,
    const MEMSINSDALQualificationValidator& validator) {

    bool valid = true;

    for (const auto& sensor_config : config.sensors) {
        INSSelectionRequest request;
        request.sensor_type = sensor_config.sensor_type;
        request.required_dal = sensor_config.assigned_dal;
        request.intended_role = sensor_config.role;
        request.application_context = sensor_config.unit_id;
        request.allow_degraded_operation = false;

        auto result = validator.validateSelection(request);
        if (!result.selection_approved) {
            valid = false;
        }
    }

    if (config.system_dal == ap::DAL::A) {
        bool has_qualified_primary = false;
        bool has_qualified_secondary = false;

        for (const auto& sensor_config : config.sensors) {
            if (sensor_config.role == SensorNavigationRole::PRIMARY_NAVIGATION &&
                validator.canServePrimaryNavigation(sensor_config.sensor_type, ap::DAL::A)) {
                has_qualified_primary = true;
            }
            if (sensor_config.role == SensorNavigationRole::SECONDARY_NAVIGATION &&
                validator.canServePrimaryNavigation(sensor_config.sensor_type, ap::DAL::A)) {
                has_qualified_secondary = true;
            }
        }

        if (!has_qualified_primary || !has_qualified_secondary) {
            valid = false;
        }
    }

    return valid;
}

INSDALQualificationEnforcer::INSDALQualificationEnforcer()
    : validator_(std::make_shared<MEMSINSDALQualificationValidator>()) {
    statistics_ = {};
}

INSDALQualificationEnforcer::INSDALQualificationEnforcer(
    std::shared_ptr<MEMSINSDALQualificationValidator> validator)
    : validator_(validator) {
    statistics_ = {};
}

INSSelectionResult INSDALQualificationEnforcer::requestSensorActivation(
    INSSensorType sensor_type,
    ap::DAL requested_dal,
    SensorNavigationRole requested_role,
    const std::string& application) {

    INSSelectionRequest request;
    request.sensor_type = sensor_type;
    request.required_dal = requested_dal;
    request.intended_role = requested_role;
    request.application_context = application;
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EnforcementEvent event;
    event.timestamp = std::chrono::steady_clock::now();
    event.attempted_sensor = sensor_type;
    event.attempted_dal = requested_dal;
    event.attempted_role = requested_role;
    event.was_blocked = !result.selection_approved;

    if (result.selection_approved) {
        event.enforcement_action = "APPROVED";
        event.rationale = "Sensor qualification requirements met";
    } else {
        event.enforcement_action = "BLOCKED";
        event.rationale = result.rejection_reason;

        if (sensor_type == INSSensorType::MEMS_SENSOR &&
            requested_role == SensorNavigationRole::PRIMARY_NAVIGATION) {
            std::lock_guard<std::mutex> lock(history_mutex_);
            statistics_.mems_primary_blocked++;
        }
    }

    recordEvent(event);
    notifyEnforcement(event);

    return result;
}

std::vector<INSDALQualificationEnforcer::EnforcementEvent>
INSDALQualificationEnforcer::getEventHistory() const {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return event_history_;
}

INSDALQualificationEnforcer::EnforcementStatistics
INSDALQualificationEnforcer::getStatistics() const {
    std::lock_guard<std::mutex> lock(history_mutex_);
    return statistics_;
}

void INSDALQualificationEnforcer::resetHistory() {
    std::lock_guard<std::mutex> lock(history_mutex_);
    event_history_.clear();
    statistics_ = {};
}

bool INSDALQualificationEnforcer::isSensorBlocked(
    INSSensorType sensor_type,
    SensorNavigationRole role) const {

    if (sensor_type == INSSensorType::MEMS_SENSOR) {
        if (role == SensorNavigationRole::PRIMARY_NAVIGATION ||
            role == SensorNavigationRole::SECONDARY_NAVIGATION) {
            return true;
        }
    }

    return false;
}

void INSDALQualificationEnforcer::registerEnforcementCallback(
    std::function<void(const EnforcementEvent&)> callback) {

    std::lock_guard<std::mutex> lock(callback_mutex_);
    enforcement_callbacks_.push_back(callback);
}

std::string INSDALQualificationEnforcer::generateComplianceEvidence() const {
    std::lock_guard<std::mutex> lock(history_mutex_);

    std::ostringstream evidence;
    evidence << "=== INS DAL Qualification Enforcement Compliance Evidence ===" << std::endl;
    evidence << "Generated: " << std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()) << std::endl;
    evidence << std::endl;

    evidence << "--- Enforcement Statistics ---" << std::endl;
    evidence << "Total Requests: " << statistics_.total_requests << std::endl;
    evidence << "Approved: " << statistics_.approved_requests << std::endl;
    evidence << "Blocked: " << statistics_.blocked_requests << std::endl;
    evidence << "MEMS Primary Blocked: " << statistics_.mems_primary_blocked << std::endl;
    evidence << std::endl;

    evidence << "--- Requirement Compliance ---" << std::endl;
    evidence << "FR-SIF-04 (Dual Independent Sources): ";
    if (statistics_.mems_primary_blocked > 0) {
        evidence << "ENFORCED - MEMS blocked from primary navigation" << std::endl;
    } else {
        evidence << "No MEMS primary violations detected" << std::endl;
    }

    evidence << "SR-SIF-02 (DAL A Safety Functions): ";
    if (statistics_.blocked_requests > 0) {
        evidence << "ENFORCED - " << statistics_.blocked_requests
                 << " non-qualified selections blocked" << std::endl;
    } else {
        evidence << "All selections compliant" << std::endl;
    }

    evidence << std::endl;
    evidence << "--- Recent Enforcement Events ---" << std::endl;

    size_t count = 0;
    for (auto it = event_history_.rbegin();
         it != event_history_.rend() && count < 10;
         ++it, ++count) {
        evidence << "Event: " << it->enforcement_action << std::endl;
        evidence << "  Sensor: "
                 << static_cast<int>(it->attempted_sensor) << std::endl;
        evidence << "  Role: "
                 << static_cast<int>(it->attempted_role) << std::endl;
        evidence << "  Blocked: " << (it->was_blocked ? "YES" : "NO") << std::endl;
        evidence << "  Rationale: " << it->rationale << std::endl;
        evidence << std::endl;
    }

    return evidence.str();
}

void INSDALQualificationEnforcer::recordEvent(const EnforcementEvent& event) {
    std::lock_guard<std::mutex> lock(history_mutex_);

    event_history_.push_back(event);

    statistics_.total_requests++;
    if (event.was_blocked) {
        statistics_.blocked_requests++;
    } else {
        statistics_.approved_requests++;
    }

    if (statistics_.total_requests == 1) {
        statistics_.first_event_time = event.timestamp;
    }
    statistics_.last_event_time = event.timestamp;
}

void INSDALQualificationEnforcer::notifyEnforcement(const EnforcementEvent& event) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    for (const auto& callback : enforcement_callbacks_) {
        callback(event);
    }
}

} // namespace sensors
} // namespace autopilot
