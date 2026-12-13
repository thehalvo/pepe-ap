#include "application_sensor_registration.h"
#include "sensor_interface.h"
#include <array>
#include <chrono>
#include <gtest/gtest.h>
#include <vector>
#include <thread>

namespace ap {
namespace test {

namespace {

SensorData makeBusSourceData(double airspeed, double latitude) {
    SensorData data;
    data.state.airspeed = airspeed;
    data.state.altitude = 10000.0;
    data.state.attitude.pitch = 2.0;
    data.state.attitude.roll = 1.0;
    data.state.attitude.yaw = 90.0;
    data.state.angle_of_attack = 3.0;
    data.state.pitch_rate = 0.1;
    data.state.roll_rate = 0.2;
    data.state.yaw_rate = 0.3;
    data.state.position.latitude = latitude;
    data.state.position.longitude = -73.0;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.gps_valid = true;
    data.gps_latitude_deg = latitude;
    data.gps_longitude_deg = -73.0;
    data.timestamp = std::chrono::steady_clock::now();
    data.state.timestamp = data.timestamp;
    return data;
}

}

TEST(ApplicationSensorRegistrationTest, RegistersRedundantSources) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationSensors(sensor_interface), StatusCode::OK);
    EXPECT_EQ(sensor_interface.getValidAirDataSensorCount(), 0);
    EXPECT_EQ(sensor_interface.getValidInertialSensorCount(), 0);

    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);
    EXPECT_EQ(sensor_interface.getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensor_interface.getValidInertialSensorCount(), 2);
    EXPECT_TRUE(sensor_interface.checkDALARedundancyCompliance());

    ASSERT_EQ(sensor_interface.update(), StatusCode::OK);
    const SensorData sensor_data = sensor_interface.getSensorData();
    EXPECT_TRUE(sensor_data.airspeed_valid);
    EXPECT_TRUE(sensor_data.altitude_valid);
    EXPECT_TRUE(sensor_data.attitude_valid);
    EXPECT_TRUE(sensor_data.aoa_valid);
    EXPECT_TRUE(sensor_data.rates_valid);
}

TEST(ApplicationSensorRegistrationTest, ConnectsHealthReportsToMaintenance) {
    SensorInterface sensor_interface;
    ASSERT_EQ(registerApplicationSensors(sensor_interface), StatusCode::SUCCESS);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::SUCCESS);

    SensorInterface::CrossSensorValidationConfig validation_config;
    validation_config.enableCrossSensorReasonableness = false;
    validation_config.enableCorrelationAnalysis = false;
    validation_config.enableAnomalyDetection = false;
    validation_config.enableHealthPrediction = true;
    validation_config.healthAssessmentFrequency = 1;
    ASSERT_EQ(sensor_interface.initializeCrossSensorValidation(validation_config),
              StatusCode::SUCCESS);

    auto maintenance_interface =
        std::make_shared<StandardMaintenanceComputerInterface>();
    auto health_maintenance_interface =
        std::make_shared<autopilot::SensorHealthMaintenanceInterface>();
    autopilot::SensorHealthMaintenanceConfig health_config;
    health_config.health_update_interval = std::chrono::milliseconds(0);

    ASSERT_EQ(initializeApplicationSensorHealthReporting(
                  sensor_interface,
                  maintenance_interface,
                  health_maintenance_interface,
                  MaintenanceComputerConfig{},
                  health_config),
              StatusCode::SUCCESS);
    ASSERT_TRUE(health_maintenance_interface->isHealthy());

    const auto validation_result = sensor_interface.performCrossSensorValidation(
        FlightPhase::CRUISE);
    ASSERT_EQ(validation_result.healthReports.size(), 4U);
    ASSERT_EQ(health_maintenance_interface->getAllSensorHealthSummaries().size(),
              4U);
    EXPECT_EQ(health_maintenance_interface->getMetrics().health_updates_sent, 4U);

    ASSERT_EQ(health_maintenance_interface->updatePeriodicHealthStatus(),
              StatusCode::SUCCESS);
    EXPECT_EQ(health_maintenance_interface->getMetrics().health_updates_sent, 8U);
    EXPECT_TRUE(maintenance_interface->isHealthy());

    sensor_interface.setSensorHealthReportCallback({});
    EXPECT_EQ(health_maintenance_interface->shutdown(), StatusCode::SUCCESS);
    EXPECT_EQ(maintenance_interface->shutdown(), StatusCode::SUCCESS);
}

TEST(ApplicationSensorRegistrationTest, RequiresHealthPredictionForMaintenanceSetup) {
    SensorInterface sensor_interface;
    auto maintenance_interface =
        std::make_shared<StandardMaintenanceComputerInterface>();
    auto health_maintenance_interface =
        std::make_shared<autopilot::SensorHealthMaintenanceInterface>();

    EXPECT_EQ(initializeApplicationSensorHealthReporting(
                  sensor_interface,
                  maintenance_interface,
                  health_maintenance_interface,
                  MaintenanceComputerConfig{},
                  autopilot::SensorHealthMaintenanceConfig{}),
              StatusCode::ERROR_NOT_INITIALIZED);
    EXPECT_FALSE(maintenance_interface->isHealthy());
    EXPECT_FALSE(health_maintenance_interface->isHealthy());
}

TEST(ApplicationSensorRegistrationTest, DoesNotInferAoARedundancyFromBusPaths) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    EXPECT_EQ(sensor_interface.getRegisteredBusSensorSourceCount(), 8U);
    EXPECT_FALSE(sensor_interface.checkBusSensorRedundancyCompliance());

    EXPECT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::ERROR_ALREADY_EXISTS);

    ASSERT_EQ(sensor_interface.unregisterBusSensorSource(
                  "ARINC429_PRIMARY_AIR_DATA"),
              StatusCode::OK);
    EXPECT_EQ(sensor_interface.getRegisteredBusSensorSourceCount(), 7U);
    EXPECT_FALSE(sensor_interface.checkBusSensorRedundancyCompliance());
}

TEST(ApplicationSensorRegistrationTest, AcceptsConfiguredIndependentAoAProbes) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus",
                  "AOA_PROBE_LEFT",
                  "AOA_PROBE_RIGHT"),
              StatusCode::OK);
    EXPECT_TRUE(sensor_interface.checkBusSensorRedundancyCompliance());
}

TEST(ApplicationSensorRegistrationTest, RequiresDistinctPhysicalAoASensorIdentities) {
    SensorInterface sensor_interface;
    const std::array<SensorInterface::SensorSourceType, 4> source_types = {
        SensorInterface::SensorSourceType::AIR_DATA,
        SensorInterface::SensorSourceType::INERTIAL,
        SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
        SensorInterface::SensorSourceType::POSITION};

    for (const auto type : source_types) {
        for (const auto& channel : {std::string("PRIMARY"),
                                    std::string("SECONDARY")}) {
            const std::string interface_name = "BUS_" + channel;
            const std::string source_id =
                channel + "_" + std::to_string(static_cast<int>(type));
            const std::string physical_sensor_id =
                type == SensorInterface::SensorSourceType::ANGLE_OF_ATTACK
                    ? "AOA_PROBE_SHARED"
                    : std::string();
            ASSERT_EQ(sensor_interface.registerBusSensorSource(
                          source_id, interface_name, type, 50.0, "TEST_GROUP",
                          physical_sensor_id),
                      StatusCode::OK);
        }
    }

    EXPECT_FALSE(sensor_interface.checkBusSensorRedundancyCompliance());
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const SensorData primary = makeBusSourceData(215.0, 40.0);
    const SensorData secondary = makeBusSourceData(215.5, 40.001);
    const std::vector<SensorInterface::RedundantSourceSample> samples = {
        {"BUS_PRIMARY", primary},
        {"BUS_SECONDARY", secondary}};

    EXPECT_EQ(sensor_interface.updateFromRedundantSources(samples, secondary),
              StatusCode::OK);
    EXPECT_FALSE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_LE(sensor_interface.getSensorData().signalQuality, 0.75);
}

TEST(ApplicationSensorRegistrationTest, AllowsAoASensorRegistrationWithoutProvenIdentity) {
    SensorInterface sensor_interface;

    EXPECT_EQ(sensor_interface.registerBusSensorSource(
                  "AOA_PRIMARY", "BUS_PRIMARY",
                  SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                  50.0, "AOA_BUS"),
              StatusCode::OK);
    EXPECT_FALSE(sensor_interface.checkBusSensorRedundancyCompliance());
}

TEST(ApplicationSensorRegistrationTest, PublishesAndTracksRedundantBusSources) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const SensorData primary = makeBusSourceData(215.0, 40.0);
    const SensorData secondary = makeBusSourceData(215.5, 40.001);
    const std::vector<SensorInterface::RedundantSourceSample> samples = {
        {"primary_sensor_bus", primary},
        {"secondary_sensor_bus", secondary}};

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(samples, secondary),
              StatusCode::OK);
    EXPECT_FALSE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_NE(sensor_interface.getSensorFaultStatus() & 0x40U, 0U);

    const auto runtime_status = sensor_interface.getSensorSourceRuntimeStatus();
    ASSERT_EQ(runtime_status.size(), 8U);
    std::vector<std::string> aoa_physical_sensor_ids;
    for (const auto& status : runtime_status) {
        EXPECT_TRUE(status.configured);
        EXPECT_TRUE(status.valid);
        EXPECT_TRUE(status.fresh);
        EXPECT_EQ(status.accepted_updates, 1U);
        EXPECT_EQ(status.rejected_updates, 0U);
        if (status.type == SensorInterface::SensorSourceType::ANGLE_OF_ATTACK) {
            aoa_physical_sensor_ids.push_back(status.physical_sensor_id);
        }
    }
    ASSERT_EQ(aoa_physical_sensor_ids.size(), 2U);
    EXPECT_TRUE(aoa_physical_sensor_ids[0].empty());
    EXPECT_TRUE(aoa_physical_sensor_ids[1].empty());
}

TEST(ApplicationSensorRegistrationTest, TracksConfiguredIndependentAoAProbesAtRuntime) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus",
                  "AOA_PROBE_LEFT",
                  "AOA_PROBE_RIGHT"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const SensorData primary = makeBusSourceData(215.0, 40.0);
    const SensorData secondary = makeBusSourceData(215.5, 40.001);
    const std::vector<SensorInterface::RedundantSourceSample> samples = {
        {"primary_sensor_bus", primary},
        {"secondary_sensor_bus", secondary}};

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(samples, secondary),
              StatusCode::OK);
    EXPECT_TRUE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_EQ(sensor_interface.getSensorFaultStatus() & 0x40U, 0U);
}

TEST(ApplicationSensorRegistrationTest, LaterAttitudeWordsDoNotAdvanceAirspeedAcquisitionTime) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 DR-SIF-01 VR-SIF-01");
    SensorInterface sensors;
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);
    sensors.enable200msValidation(true);
    const auto time = std::chrono::steady_clock::now() - std::chrono::milliseconds(40);
    for (int i = 0; i < 3; ++i) {
        auto sample = makeBusSourceData(215.0, 40.0);
        sample.timestamp = sample.state.timestamp = time + std::chrono::milliseconds(10 * i);
        sample.state.attitude.pitch += 0.01 * i;
        const std::vector<SensorInterface::RedundantSourceSample> pair = {
            {"left", sample, time}, {"right", sample, time}};
        ASSERT_EQ(sensors.updateFromRedundantSources(pair, sample, time), StatusCode::OK);
    }
    const auto status = sensors.getValidationManager().getValidationState("airspeed_primary");
    EXPECT_EQ(status.total_validations, 1);
    EXPECT_EQ(status.last_valid_time, time);
    const auto accepted = sensors.getSensorData();
    EXPECT_EQ(accepted.state.oldest_contributing_sample, time);
    size_t air_data_sources = 0;
    for (const auto& source : sensors.getSensorSourceRuntimeStatus()) {
        if (source.type != SensorInterface::SensorSourceType::AIR_DATA) continue;
        ++air_data_sources;
        EXPECT_EQ(source.accepted_updates, 1U);
        EXPECT_EQ(source.last_update, time);
    }
    EXPECT_EQ(air_data_sources, 2U);
    const auto latest = makeBusSourceData(215.0, 40.0);
    const auto expired = latest.timestamp - std::chrono::milliseconds(250);
    const std::vector<SensorInterface::RedundantSourceSample> pair = {
        {"left", latest, expired}, {"right", latest, expired}};
    sensors.enableFallbackManagement(false);
    EXPECT_EQ(sensors.updateFromRedundantSources(pair, latest, expired),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(sensors.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_EQ(sensors.getSensorData().timestamp, accepted.timestamp);
    EXPECT_EQ(sensors.getValidationManager().getValidationState("airspeed_primary").last_valid_time,
              time);
}

TEST(ApplicationSensorRegistrationTest, StartupAndPeriodicChecksRequireLiveBusMeasurements) {
    RecordProperty("requirements", "FR-FCC-02 SR-SIF-04 SR-SIF-05 SR-SIF-06 DR-FCC-06");
    SensorInterface sensors;
    SensorPowerOnSelfTest post;
    const auto empty = post.executePOST(sensors);
    EXPECT_EQ(empty.tests_run, 0);
    EXPECT_FALSE(empty.overall_pass);
    EXPECT_FALSE(post.allCriticalSensorsPassed());
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);
    EXPECT_FALSE(post.executePOST(sensors).overall_pass);
    EXPECT_FALSE(sensors.runBuiltInTests());
    EXPECT_EQ(sensors.getValidAirDataSensorCount(), 0);
    EXPECT_EQ(sensors.getValidInertialSensorCount(), 0);

    const auto left = makeBusSourceData(215.0, 40.0);
    const auto right = makeBusSourceData(215.5, 40.001);
    const std::vector<SensorInterface::RedundantSourceSample> pair = {
        {"left", left}, {"right", right}};
    ASSERT_EQ(sensors.updateFromRedundantSources(pair, right), StatusCode::OK);
    const auto startup = sensors.executePowerOnSelfTest();
    ASSERT_TRUE(startup.overall_pass);
    EXPECT_EQ(startup.tests_run, 9);
    EXPECT_EQ(startup.tests_passed, startup.tests_run);
    EXPECT_EQ(sensors.getValidAirDataSensorCount(), 2);
    EXPECT_EQ(sensors.getValidInertialSensorCount(), 2);
    EXPECT_TRUE(sensors.runBuiltInTests());
    ASSERT_TRUE(post.executePOST(sensors).overall_pass);
    EXPECT_TRUE(post.allCriticalSensorsPassed());

    std::this_thread::sleep_until(right.timestamp + std::chrono::milliseconds(201));
    EXPECT_FALSE(sensors.runBuiltInTests());
    EXPECT_FALSE(sensors.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_NE(sensors.getSensorFaultStatus() & 0x40U, 0U);
    EXPECT_EQ(sensors.getValidAirDataSensorCount(), 0);
    EXPECT_EQ(sensors.getValidInertialSensorCount(), 0);
    for (const auto& source : sensors.getSensorSourceRuntimeStatus()) {
        EXPECT_FALSE(source.valid);
        EXPECT_FALSE(source.fresh);
    }
    EXPECT_FALSE(post.executePOST(sensors).overall_pass);
    EXPECT_FALSE(post.allCriticalSensorsPassed());

    const auto recovered = makeBusSourceData(215.0, 40.0);
    ASSERT_EQ(sensors.updateFromRedundantSources({{"left", recovered}}, recovered),
              StatusCode::OK);
    EXPECT_EQ(sensors.getValidAirDataSensorCount(), 1);
    EXPECT_EQ(sensors.getValidInertialSensorCount(), 1);
    EXPECT_TRUE(sensors.runBuiltInTests());
    EXPECT_FALSE(sensors.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_FALSE(post.executePOST(sensors).overall_pass);
}

TEST(ApplicationSensorRegistrationTest, RunsAnomalyDetectionOnRedundantBusData) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    SensorInterface::CrossSensorValidationConfig config;
    config.enableCrossSensorReasonableness = false;
    config.enableCorrelationAnalysis = false;
    config.enableHealthPrediction = false;
    config.enableAnomalyDetection = true;
    config.anomalyCheckFrequency = 1;
    ASSERT_EQ(sensor_interface.initializeCrossSensorValidation(config),
              StatusCode::OK);

    const SensorData primary = makeBusSourceData(215.0, 40.0);
    const SensorData secondary = makeBusSourceData(215.5, 40.001);
    const std::vector<SensorInterface::RedundantSourceSample> samples = {
        {"primary_sensor_bus", primary},
        {"secondary_sensor_bus", secondary}};

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(samples, secondary),
              StatusCode::OK);

    const auto& latest = sensor_interface.getLatestCrossSensorValidationResult();
    EXPECT_FALSE(latest.anomalyResults.empty());
    EXPECT_FALSE(sensor_interface.getSensorAnomalyHistory(
        "FUSED_AIRSPEED", 1).empty());
}

TEST(ApplicationSensorRegistrationTest, MarksMissingBusPathAsDegraded) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const SensorData primary = makeBusSourceData(215.0, 40.0);
    const std::vector<SensorInterface::RedundantSourceSample> samples = {
        {"primary_sensor_bus", primary}};

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(samples, primary),
              StatusCode::OK);
    EXPECT_FALSE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_NE(sensor_interface.getSensorFaultStatus() & 0x40U, 0U);
    EXPECT_LE(sensor_interface.getSensorData().signalQuality, 0.75);

    const auto runtime_status = sensor_interface.getSensorSourceRuntimeStatus();
    ASSERT_EQ(runtime_status.size(), 8U);
    size_t accepted_sources = 0;
    size_t rejected_sources = 0;
    for (const auto& status : runtime_status) {
        accepted_sources += status.accepted_updates > 0 ? 1U : 0U;
        rejected_sources += status.rejected_updates > 0 ? 1U : 0U;
    }
    EXPECT_EQ(accepted_sources, 4U);
    EXPECT_EQ(rejected_sources, 4U);
}

TEST(ApplicationSensorRegistrationTest, ReportsCompleteBusSourceLoss) {
    SensorInterface sensor_interface;

    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface,
                  "primary_sensor_bus",
                  "secondary_sensor_bus"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const SensorData fused_data;
    EXPECT_EQ(sensor_interface.updateFromRedundantSources({}, fused_data),
              StatusCode::ERROR_INSUFFICIENT_REDUNDANCY);
    EXPECT_FALSE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
    EXPECT_NE(sensor_interface.getSensorFaultStatus() & 0x40U, 0U);

    const auto runtime_status = sensor_interface.getSensorSourceRuntimeStatus();
    ASSERT_EQ(runtime_status.size(), 8U);
    for (const auto& status : runtime_status) {
        EXPECT_FALSE(status.valid);
        EXPECT_FALSE(status.fresh);
        EXPECT_EQ(status.accepted_updates, 0U);
        EXPECT_EQ(status.rejected_updates, 1U);
    }
}

}
}
