#include <gtest/gtest.h>
#include "sensors/mems_ins_dal_qualification.h"
#include <memory>
#include <vector>

using namespace autopilot::sensors;

class MEMSINSDALQualificationTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = std::make_unique<MEMSINSDALQualificationValidator>();
        enforcer_ = std::make_unique<INSDALQualificationEnforcer>(
            std::make_shared<MEMSINSDALQualificationValidator>());
    }

    std::unique_ptr<MEMSINSDALQualificationValidator> validator_;
    std::unique_ptr<INSDALQualificationEnforcer> enforcer_;
};

TEST_F(MEMSINSDALQualificationTest, MEMSBlockedFromPrimaryNavigation) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::A;
    request.intended_role = SensorNavigationRole::PRIMARY_NAVIGATION;
    request.application_context = "FCC_Primary_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_FALSE(result.selection_approved);
    EXPECT_FALSE(result.rejection_reason.empty());
    EXPECT_GT(result.alternatives.suitable_alternatives.size(), 0u);
    EXPECT_EQ(result.alternatives.recommended_alternative, INSSensorType::RING_LASER_GYRO);
}

TEST_F(MEMSINSDALQualificationTest, MEMSBlockedFromSecondaryNavigation) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::B;
    request.intended_role = SensorNavigationRole::SECONDARY_NAVIGATION;
    request.application_context = "FCC_Secondary_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_FALSE(result.selection_approved);
}

TEST_F(MEMSINSDALQualificationTest, MEMSAllowedForBackupReference) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::C;
    request.intended_role = SensorNavigationRole::BACKUP_REFERENCE;
    request.application_context = "FCC_Backup_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
    EXPECT_EQ(result.approved_sensor_type, INSSensorType::MEMS_SENSOR);
    EXPECT_EQ(result.assigned_role, SensorNavigationRole::BACKUP_REFERENCE);
}

TEST_F(MEMSINSDALQualificationTest, RLGQualifiedForDALA) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::RING_LASER_GYRO;
    request.required_dal = ap::DAL::A;
    request.intended_role = SensorNavigationRole::PRIMARY_NAVIGATION;
    request.application_context = "FCC_Primary_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
    EXPECT_EQ(result.approved_sensor_type, INSSensorType::RING_LASER_GYRO);
    EXPECT_EQ(result.assigned_dal, ap::DAL::A);
}

TEST_F(MEMSINSDALQualificationTest, FOGQualifiedForDALA) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::FIBER_OPTIC_GYRO;
    request.required_dal = ap::DAL::A;
    request.intended_role = SensorNavigationRole::PRIMARY_NAVIGATION;
    request.application_context = "FCC_Primary_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
    EXPECT_EQ(result.approved_sensor_type, INSSensorType::FIBER_OPTIC_GYRO);
}

TEST_F(MEMSINSDALQualificationTest, HRGQualifiedForDALA) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::HEMISPHERICAL_RESONATOR;
    request.required_dal = ap::DAL::A;
    request.intended_role = SensorNavigationRole::PRIMARY_NAVIGATION;
    request.application_context = "FCC_Primary_INS";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
}

TEST_F(MEMSINSDALQualificationTest, GetMaximumAllowedDAL) {
    EXPECT_EQ(validator_->getMaximumAllowedDAL(INSSensorType::RING_LASER_GYRO), ap::DAL::A);
    EXPECT_EQ(validator_->getMaximumAllowedDAL(INSSensorType::FIBER_OPTIC_GYRO), ap::DAL::A);
    EXPECT_EQ(validator_->getMaximumAllowedDAL(INSSensorType::HEMISPHERICAL_RESONATOR), ap::DAL::A);
    EXPECT_EQ(validator_->getMaximumAllowedDAL(INSSensorType::MEMS_SENSOR), ap::DAL::C);
}

TEST_F(MEMSINSDALQualificationTest, ClassifySensorGrade) {
    EXPECT_EQ(validator_->classifySensorGrade(INSSensorType::RING_LASER_GYRO),
              INSGrade::NAVIGATION_GRADE);
    EXPECT_EQ(validator_->classifySensorGrade(INSSensorType::FIBER_OPTIC_GYRO),
              INSGrade::NAVIGATION_GRADE);
    EXPECT_EQ(validator_->classifySensorGrade(INSSensorType::HEMISPHERICAL_RESONATOR),
              INSGrade::NAVIGATION_GRADE);
    EXPECT_EQ(validator_->classifySensorGrade(INSSensorType::MEMS_SENSOR),
              INSGrade::INDUSTRIAL_GRADE);
}

TEST_F(MEMSINSDALQualificationTest, CanServePrimaryNavigation) {
    EXPECT_TRUE(validator_->canServePrimaryNavigation(INSSensorType::RING_LASER_GYRO, ap::DAL::A));
    EXPECT_TRUE(validator_->canServePrimaryNavigation(INSSensorType::FIBER_OPTIC_GYRO, ap::DAL::A));
    EXPECT_TRUE(validator_->canServePrimaryNavigation(INSSensorType::HEMISPHERICAL_RESONATOR, ap::DAL::A));
    EXPECT_FALSE(validator_->canServePrimaryNavigation(INSSensorType::MEMS_SENSOR, ap::DAL::A));
    EXPECT_FALSE(validator_->canServePrimaryNavigation(INSSensorType::MEMS_SENSOR, ap::DAL::B));
    EXPECT_FALSE(validator_->canServePrimaryNavigation(INSSensorType::MEMS_SENSOR, ap::DAL::C));
}

TEST_F(MEMSINSDALQualificationTest, CanMEMSServeBackup) {
    EXPECT_TRUE(validator_->canMEMSServeBackup(INSSensorType::RING_LASER_GYRO, ap::DAL::C));
    EXPECT_TRUE(validator_->canMEMSServeBackup(INSSensorType::FIBER_OPTIC_GYRO, ap::DAL::C));
    EXPECT_FALSE(validator_->canMEMSServeBackup(INSSensorType::RING_LASER_GYRO, ap::DAL::A));
    EXPECT_FALSE(validator_->canMEMSServeBackup(INSSensorType::RING_LASER_GYRO, ap::DAL::B));
}

TEST_F(MEMSINSDALQualificationTest, GetQualificationStatus) {
    auto status = validator_->getQualificationStatus(INSSensorType::MEMS_SENSOR, ap::DAL::A);

    EXPECT_EQ(status.sensor_type, INSSensorType::MEMS_SENSOR);
    EXPECT_EQ(status.sensor_grade, INSGrade::INDUSTRIAL_GRADE);
    EXPECT_FALSE(status.qualification_valid);
    EXPECT_FALSE(status.compliance.meets_dal_a_requirements);
    EXPECT_FALSE(status.compliance.meets_primary_nav_requirements);
    EXPECT_GT(status.compliance.compliance_gaps.size(), 0u);
}

TEST_F(MEMSINSDALQualificationTest, GetQualificationStatusRLG) {
    auto status = validator_->getQualificationStatus(INSSensorType::RING_LASER_GYRO, ap::DAL::A);

    EXPECT_EQ(status.sensor_type, INSSensorType::RING_LASER_GYRO);
    EXPECT_EQ(status.sensor_grade, INSGrade::NAVIGATION_GRADE);
    EXPECT_TRUE(status.qualification_valid);
    EXPECT_TRUE(status.compliance.meets_dal_a_requirements);
    EXPECT_TRUE(status.compliance.meets_primary_nav_requirements);
}

TEST_F(MEMSINSDALQualificationTest, GetPerformanceLimits) {
    auto nav_limits = validator_->getPerformanceLimits(INSGrade::NAVIGATION_GRADE);
    EXPECT_EQ(nav_limits.max_gyro_drift_deg_per_hr,
              MEMSINSDALQualificationValidator::NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR);

    auto ind_limits = validator_->getPerformanceLimits(INSGrade::INDUSTRIAL_GRADE);
    EXPECT_EQ(ind_limits.max_gyro_drift_deg_per_hr,
              MEMSINSDALQualificationValidator::INDUSTRIAL_GRADE_MAX_DRIFT_DEG_PER_HR);
    EXPECT_EQ(ind_limits.max_accel_bias_mg,
              MEMSINSDALQualificationValidator::MEMS_MAX_BIAS_MG);
}

TEST_F(MEMSINSDALQualificationTest, ValidatePerformanceForDAL) {
    EXPECT_TRUE(validator_->validatePerformanceForDAL(
        INSSensorType::RING_LASER_GYRO, 0.005, 0.05, ap::DAL::A));

    EXPECT_FALSE(validator_->validatePerformanceForDAL(
        INSSensorType::MEMS_SENSOR, 10.0, 50.0, ap::DAL::A));

    EXPECT_TRUE(validator_->validatePerformanceForDAL(
        INSSensorType::MEMS_SENSOR, 8.0, 40.0, ap::DAL::C));
}

TEST_F(MEMSINSDALQualificationTest, GetSuitableSensorTypes) {
    auto dal_a_primary = validator_->getSuitableSensorTypes(
        ap::DAL::A, SensorNavigationRole::PRIMARY_NAVIGATION);

    EXPECT_GT(dal_a_primary.size(), 0u);
    EXPECT_TRUE(std::find(dal_a_primary.begin(), dal_a_primary.end(),
                          INSSensorType::RING_LASER_GYRO) != dal_a_primary.end());
    EXPECT_TRUE(std::find(dal_a_primary.begin(), dal_a_primary.end(),
                          INSSensorType::MEMS_SENSOR) == dal_a_primary.end());
}

TEST_F(MEMSINSDALQualificationTest, GenerateComplianceReport) {
    std::vector<INSSensorType> sensors = {
        INSSensorType::RING_LASER_GYRO,
        INSSensorType::FIBER_OPTIC_GYRO,
        INSSensorType::MEMS_SENSOR
    };
    std::vector<SensorNavigationRole> roles = {
        SensorNavigationRole::PRIMARY_NAVIGATION,
        SensorNavigationRole::SECONDARY_NAVIGATION,
        SensorNavigationRole::BACKUP_REFERENCE
    };

    auto report = validator_->generateComplianceReport(sensors, roles, ap::DAL::A);

    EXPECT_FALSE(report.empty());
    EXPECT_NE(report.find("Compliance Report"), std::string::npos);
    EXPECT_NE(report.find("DAL A"), std::string::npos);
}

TEST_F(MEMSINSDALQualificationTest, ViolationCallbackInvoked) {
    bool callback_invoked = false;
    std::string captured_reason;

    validator_->registerViolationCallback(
        [&callback_invoked, &captured_reason](
            const INSSelectionRequest& req, const std::string& reason) {
            callback_invoked = true;
            captured_reason = reason;
        });

    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::A;
    request.intended_role = SensorNavigationRole::PRIMARY_NAVIGATION;
    request.application_context = "Test";
    request.allow_degraded_operation = false;

    validator_->validateSelection(request);

    EXPECT_TRUE(callback_invoked);
    EXPECT_FALSE(captured_reason.empty());
}

class DALQualifiedINSFactoryTest : public ::testing::Test {
protected:
    void SetUp() override {
        validator_ = std::make_unique<MEMSINSDALQualificationValidator>();
    }

    std::unique_ptr<MEMSINSDALQualificationValidator> validator_;
};

TEST_F(DALQualifiedINSFactoryTest, CreateDALAConfiguration) {
    auto config = DALQualifiedINSFactory::createDALAConfiguration();

    EXPECT_EQ(config.system_dal, ap::DAL::A);
    EXPECT_TRUE(config.meets_redundancy_requirements);
    EXPECT_GE(config.sensors.size(), 2u);

    bool has_rlg_primary = false;
    for (const auto& sensor : config.sensors) {
        if (sensor.sensor_type == INSSensorType::RING_LASER_GYRO &&
            sensor.role == SensorNavigationRole::PRIMARY_NAVIGATION) {
            has_rlg_primary = true;
            break;
        }
    }
    EXPECT_TRUE(has_rlg_primary);

    for (const auto& sensor : config.sensors) {
        if (sensor.sensor_type == INSSensorType::MEMS_SENSOR) {
            EXPECT_NE(sensor.role, SensorNavigationRole::PRIMARY_NAVIGATION);
            EXPECT_NE(sensor.role, SensorNavigationRole::SECONDARY_NAVIGATION);
        }
    }
}

TEST_F(DALQualifiedINSFactoryTest, CreateDALBConfiguration) {
    auto config = DALQualifiedINSFactory::createDALBConfiguration();

    EXPECT_EQ(config.system_dal, ap::DAL::B);
    EXPECT_TRUE(config.meets_redundancy_requirements);
}

TEST_F(DALQualifiedINSFactoryTest, CreateMEMSBackupConfiguration) {
    auto config = DALQualifiedINSFactory::createMEMSBackupConfiguration();

    for (const auto& sensor : config.sensors) {
        if (sensor.sensor_type == INSSensorType::MEMS_SENSOR) {
            EXPECT_TRUE(
                sensor.role == SensorNavigationRole::BACKUP_REFERENCE ||
                sensor.role == SensorNavigationRole::MONITORING_ONLY ||
                sensor.role == SensorNavigationRole::NON_CRITICAL);
        }
    }
}

TEST_F(DALQualifiedINSFactoryTest, CreateHighAvailabilityConfiguration) {
    auto config = DALQualifiedINSFactory::createHighAvailabilityConfiguration();

    EXPECT_GE(config.sensors.size(), 3u);
    EXPECT_EQ(config.system_dal, ap::DAL::A);
}

TEST_F(DALQualifiedINSFactoryTest, ValidateDALAConfiguration) {
    auto config = DALQualifiedINSFactory::createDALAConfiguration();

    bool valid = DALQualifiedINSFactory::validateConfiguration(config, *validator_);

    EXPECT_TRUE(valid);
}

TEST_F(DALQualifiedINSFactoryTest, InvalidConfigurationWithMEMSPrimary) {
    DALQualifiedINSFactory::SystemConfiguration bad_config;
    bad_config.system_dal = ap::DAL::A;
    bad_config.meets_redundancy_requirements = true;

    bad_config.sensors.push_back({
        INSSensorType::MEMS_SENSOR,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "INVALID_MEMS_PRIMARY",
        ap::DAL::A
    });

    bool valid = DALQualifiedINSFactory::validateConfiguration(bad_config, *validator_);

    EXPECT_FALSE(valid);
}

class INSDALQualificationEnforcerTest : public ::testing::Test {
protected:
    void SetUp() override {
        enforcer_ = std::make_unique<INSDALQualificationEnforcer>(
            std::make_shared<MEMSINSDALQualificationValidator>());
    }

    std::unique_ptr<INSDALQualificationEnforcer> enforcer_;
};

TEST_F(INSDALQualificationEnforcerTest, BlockMEMSPrimaryActivation) {
    auto result = enforcer_->requestSensorActivation(
        INSSensorType::MEMS_SENSOR,
        ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "FCC_Test");

    EXPECT_FALSE(result.selection_approved);

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_requests, 1u);
    EXPECT_EQ(stats.blocked_requests, 1u);
    EXPECT_EQ(stats.mems_primary_blocked, 1u);
}

TEST_F(INSDALQualificationEnforcerTest, AllowRLGPrimaryActivation) {
    auto result = enforcer_->requestSensorActivation(
        INSSensorType::RING_LASER_GYRO,
        ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION,
        "FCC_Test");

    EXPECT_TRUE(result.selection_approved);

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_requests, 1u);
    EXPECT_EQ(stats.approved_requests, 1u);
}

TEST_F(INSDALQualificationEnforcerTest, EventHistoryTracking) {
    enforcer_->requestSensorActivation(
        INSSensorType::MEMS_SENSOR, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test1");

    enforcer_->requestSensorActivation(
        INSSensorType::RING_LASER_GYRO, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test2");

    auto history = enforcer_->getEventHistory();

    EXPECT_EQ(history.size(), 2u);
    EXPECT_TRUE(history[0].was_blocked);
    EXPECT_FALSE(history[1].was_blocked);
}

TEST_F(INSDALQualificationEnforcerTest, IsSensorBlocked) {
    EXPECT_TRUE(enforcer_->isSensorBlocked(
        INSSensorType::MEMS_SENSOR, SensorNavigationRole::PRIMARY_NAVIGATION));
    EXPECT_TRUE(enforcer_->isSensorBlocked(
        INSSensorType::MEMS_SENSOR, SensorNavigationRole::SECONDARY_NAVIGATION));
    EXPECT_FALSE(enforcer_->isSensorBlocked(
        INSSensorType::MEMS_SENSOR, SensorNavigationRole::BACKUP_REFERENCE));
    EXPECT_FALSE(enforcer_->isSensorBlocked(
        INSSensorType::RING_LASER_GYRO, SensorNavigationRole::PRIMARY_NAVIGATION));
}

TEST_F(INSDALQualificationEnforcerTest, EnforcementCallbackInvoked) {
    bool callback_invoked = false;
    INSDALQualificationEnforcer::EnforcementEvent captured_event;

    enforcer_->registerEnforcementCallback(
        [&callback_invoked, &captured_event](
            const INSDALQualificationEnforcer::EnforcementEvent& event) {
            callback_invoked = true;
            captured_event = event;
        });

    enforcer_->requestSensorActivation(
        INSSensorType::MEMS_SENSOR, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test");

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(captured_event.was_blocked);
    EXPECT_EQ(captured_event.attempted_sensor, INSSensorType::MEMS_SENSOR);
}

TEST_F(INSDALQualificationEnforcerTest, GenerateComplianceEvidence) {
    enforcer_->requestSensorActivation(
        INSSensorType::MEMS_SENSOR, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test1");

    enforcer_->requestSensorActivation(
        INSSensorType::RING_LASER_GYRO, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test2");

    auto evidence = enforcer_->generateComplianceEvidence();

    EXPECT_FALSE(evidence.empty());
    EXPECT_NE(evidence.find("Compliance Evidence"), std::string::npos);
    EXPECT_NE(evidence.find("ENFORCED"), std::string::npos);
}

TEST_F(INSDALQualificationEnforcerTest, ResetHistory) {
    enforcer_->requestSensorActivation(
        INSSensorType::MEMS_SENSOR, ap::DAL::A,
        SensorNavigationRole::PRIMARY_NAVIGATION, "Test");

    EXPECT_EQ(enforcer_->getEventHistory().size(), 1u);

    enforcer_->resetHistory();

    EXPECT_EQ(enforcer_->getEventHistory().size(), 0u);

    auto stats = enforcer_->getStatistics();
    EXPECT_EQ(stats.total_requests, 0u);
}

TEST_F(MEMSINSDALQualificationTest, MEMSPerformanceConstants) {
    EXPECT_EQ(MEMSINSDALQualificationValidator::MEMS_MAX_DRIFT_RATE_DEG_PER_HR, 10.0);
    EXPECT_EQ(MEMSINSDALQualificationValidator::MEMS_MAX_BIAS_MG, 50.0);
    EXPECT_EQ(MEMSINSDALQualificationValidator::NAVIGATION_GRADE_MAX_DRIFT_DEG_PER_HR, 0.01);
    EXPECT_EQ(MEMSINSDALQualificationValidator::TACTICAL_GRADE_MAX_DRIFT_DEG_PER_HR, 1.0);
    EXPECT_EQ(MEMSINSDALQualificationValidator::INDUSTRIAL_GRADE_MAX_DRIFT_DEG_PER_HR, 10.0);
}

TEST_F(MEMSINSDALQualificationTest, ConfigurationUpdate) {
    DALQualificationConfig new_config;
    new_config.strict_enforcement = false;
    new_config.allow_backup_role_downgrade = false;
    new_config.require_dual_redundancy_dal_a = true;
    new_config.log_qualification_decisions = true;
    new_config.performance_margin_factor = 1.5;

    new_config.mems_restrictions.allow_primary_navigation = false;
    new_config.mems_restrictions.allow_secondary_navigation = false;
    new_config.mems_restrictions.allow_backup_reference = true;
    new_config.mems_restrictions.maximum_allowed_dal = ap::DAL::D;

    validator_->setConfiguration(new_config);

    EXPECT_EQ(validator_->getMaximumAllowedDAL(INSSensorType::MEMS_SENSOR), ap::DAL::D);
}

TEST_F(MEMSINSDALQualificationTest, AllowedNavigationRole) {
    auto role = validator_->getAllowedNavigationRole(INSSensorType::MEMS_SENSOR, ap::DAL::C);
    EXPECT_EQ(role, SensorNavigationRole::BACKUP_REFERENCE);

    role = validator_->getAllowedNavigationRole(INSSensorType::RING_LASER_GYRO, ap::DAL::A);
    EXPECT_EQ(role, SensorNavigationRole::PRIMARY_NAVIGATION);
}

TEST_F(MEMSINSDALQualificationTest, IsSensorQualifiedForDAL) {
    EXPECT_TRUE(validator_->isSensorQualifiedForDAL(INSSensorType::RING_LASER_GYRO, ap::DAL::A));
    EXPECT_TRUE(validator_->isSensorQualifiedForDAL(INSSensorType::RING_LASER_GYRO, ap::DAL::B));
    EXPECT_TRUE(validator_->isSensorQualifiedForDAL(INSSensorType::RING_LASER_GYRO, ap::DAL::C));

    EXPECT_FALSE(validator_->isSensorQualifiedForDAL(INSSensorType::MEMS_SENSOR, ap::DAL::A));
    EXPECT_FALSE(validator_->isSensorQualifiedForDAL(INSSensorType::MEMS_SENSOR, ap::DAL::B));
    EXPECT_TRUE(validator_->isSensorQualifiedForDAL(INSSensorType::MEMS_SENSOR, ap::DAL::C));
    EXPECT_TRUE(validator_->isSensorQualifiedForDAL(INSSensorType::MEMS_SENSOR, ap::DAL::D));
}

TEST_F(MEMSINSDALQualificationTest, MonitoringOnlyRoleAllowedForMEMS) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::D;
    request.intended_role = SensorNavigationRole::MONITORING_ONLY;
    request.application_context = "Cross_Check_Monitor";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
}

TEST_F(MEMSINSDALQualificationTest, NonCriticalRoleAllowedForMEMS) {
    INSSelectionRequest request;
    request.sensor_type = INSSensorType::MEMS_SENSOR;
    request.required_dal = ap::DAL::E;
    request.intended_role = SensorNavigationRole::NON_CRITICAL;
    request.application_context = "Display_Only";
    request.allow_degraded_operation = false;

    auto result = validator_->validateSelection(request);

    EXPECT_TRUE(result.selection_approved);
}
