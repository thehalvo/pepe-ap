#include "application_sensor_registration.h"
#include "sensor_interface.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <gtest/gtest.h>
#include <map>
#include <utility>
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

class DiagnosticTestSensor final : public AirDataSensor {
public:
    explicit DiagnosticTestSensor(std::string name) {
        sensor_name_ = std::move(name);
    }

    StatusCode initialize() override {
        valid_ = true;
        last_update_ = std::chrono::steady_clock::now();
        return StatusCode::OK;
    }

    StatusCode read() override {
        ++read_count_;
        if (read_delay_.count() > 0) std::this_thread::sleep_for(read_delay_);
        if (read_status_ == StatusCode::OK) {
            last_update_ = std::chrono::steady_clock::now();
        }
        return read_status_;
    }

    bool isValid() const override { return valid_; }
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_;
    }
    Knots getAirspeed() const override { return 215.0; }
    Feet getAltitude() const override { return 10000.0; }
    Degrees getAngleOfAttack() const override { return 3.0; }
    Degrees getSideslipAngle() const override { return 0.0; }
    StatusCode performHardwareSelfTest() override { return hardware_status_; }

    StatusCode read_status_{StatusCode::OK};
    StatusCode hardware_status_{StatusCode::ERROR_NOT_SUPPORTED};
    std::chrono::milliseconds read_delay_{0};
    std::size_t read_count_{0};

private:
    bool valid_{true};
    std::chrono::steady_clock::time_point last_update_{};
};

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

TEST(ApplicationSensorRegistrationTest, MaintenanceTracksEachBusMeasurementThroughExpiryAndRecovery) {
    RecordProperty("requirements", "IR-SIF-05 IR-SIF-06");
    using namespace std::chrono_literals;
    class RecordingMaintenance final : public StandardMaintenanceComputerInterface {
    public:
        StatusCode updateSystemHealth(const SystemHealthSnapshot& snapshot) override {
            latest[snapshot.system_id] = snapshot;
            return StatusCode::OK;
        }
        std::map<std::string, SystemHealthSnapshot> latest;
    };

    SensorInterface sensors;
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);
    ASSERT_EQ(sensors.initializeCrossSensorValidation(), StatusCode::OK);
    auto computer = std::make_shared<RecordingMaintenance>();
    auto health = std::make_shared<autopilot::SensorHealthMaintenanceInterface>();
    autopilot::SensorHealthMaintenanceConfig config;
    config.health_update_interval = 0ms;
    ASSERT_EQ(initializeApplicationSensorHealthReporting(sensors, computer, health, {}, config),
              StatusCode::OK);

    const auto primary = config.system_id + "_ARINC429_PRIMARY_ANGLE_OF_ATTACK";
    const auto secondary = config.system_id + "_ARINC429_SECONDARY_ANGLE_OF_ATTACK";
    const auto data = makeBusSourceData(215.0, 40.0);
    SensorInterface::RedundantSourceSample left{"left", data};
    left.aoa_timestamp = data.timestamp - 25ms;
    left.freshness_timeout = 110ms;
    SensorInterface::RedundantSourceSample right{"right", data};
    ASSERT_EQ(sensors.updateFromRedundantSources({left, right}, data), StatusCode::OK);
    ASSERT_EQ(health->updatePeriodicHealthStatus(&sensors), StatusCode::OK);
    ASSERT_EQ(computer->latest.size(), 8U);
    EXPECT_TRUE(computer->latest.at(primary).operational);
    EXPECT_TRUE(computer->latest.at(secondary).operational);
    EXPECT_EQ(computer->latest.at(primary).counters.at("accepted_updates"), 1U);

    std::this_thread::sleep_until(data.timestamp + 95ms);
    ASSERT_EQ(health->updatePeriodicHealthStatus(&sensors), StatusCode::OK);
    EXPECT_FALSE(computer->latest.at(primary).operational);
    EXPECT_FALSE(computer->latest.at(primary).active_faults.empty());
    EXPECT_TRUE(computer->latest.at(secondary).operational);
    EXPECT_TRUE(computer->latest.at(config.system_id + "_ARINC429_PRIMARY_AIR_DATA").operational);

    const auto fresh = makeBusSourceData(215.0, 40.0);
    ASSERT_EQ(sensors.updateFromRedundantSources({{"left", fresh}, {"right", fresh}}, fresh),
              StatusCode::OK);
    ASSERT_EQ(health->updatePeriodicHealthStatus(&sensors), StatusCode::OK);
    EXPECT_TRUE(computer->latest.at(primary).operational);
    EXPECT_TRUE(computer->latest.at(primary).active_faults.empty());
    EXPECT_EQ(computer->latest.at(primary).counters.at("accepted_updates"), 2U);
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

TEST(ApplicationSensorRegistrationTest, UsesMeasurementTimesForInertialAndPositionStatus) {
    RecordProperty("requirements", "IR-SIF-05 IR-SIF-06 FR-FCC-02");
    SensorInterface sensor_interface;
    ASSERT_EQ(registerApplicationBusSensors(
                  sensor_interface, "primary", "secondary", "AOA_LEFT", "AOA_RIGHT"),
              StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const auto now = std::chrono::steady_clock::now();
    const auto stale = now - std::chrono::milliseconds(250);
    const auto make_sample = [&](double airspeed, double latitude) {
        SensorInterface::RedundantSourceSample sample;
        sample.sensor_data = makeBusSourceData(airspeed, latitude);
        sample.sensor_data.timestamp = now;
        sample.sensor_data.state.timestamp = now;
        sample.air_data_timestamp = now;
        sample.aoa_timestamp = now;
        sample.inertial_timestamp = stale;
        sample.position_timestamp = stale;
        sample.freshness_timeout = SensorInterface::MAX_BUS_SOURCE_AGE;
        return sample;
    };
    auto primary = make_sample(215.0, 40.0);
    auto secondary = make_sample(215.5, 40.001);
    primary.interface_name = "primary";
    secondary.interface_name = "secondary";
    auto fused = makeBusSourceData(215.25, 40.0005);
    fused.timestamp = fused.state.timestamp = now;
    fused.state.oldest_contributing_sample = now;

    SensorInterface::InputValidationResult decision;
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, secondary}, fused, now, &decision), StatusCode::OK);
    EXPECT_FALSE(decision.current_control_inputs_accepted);
    EXPECT_TRUE(decision.current_airspeed_accepted);
    EXPECT_FALSE(decision.data.attitude_valid);
    EXPECT_FALSE(decision.data.rates_valid);
    EXPECT_FALSE(decision.data.gps_valid);
    const auto find_status = [&](SensorInterface::SensorSourceType type,
                                 const std::string& source_id) {
        const auto statuses = sensor_interface.getSensorSourceRuntimeStatus();
        const auto found = std::find_if(statuses.begin(), statuses.end(),
            [&](const auto& value) {
                return value.type == type && value.source_id == source_id;
            });
        return found == statuses.end()
            ? SensorInterface::SensorSourceRuntimeStatus{}
            : *found;
    };
    EXPECT_TRUE(find_status(SensorInterface::SensorSourceType::AIR_DATA,
                            "ARINC429_PRIMARY_AIR_DATA").valid);
    EXPECT_TRUE(find_status(SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                            "ARINC429_PRIMARY_ANGLE_OF_ATTACK").valid);
    EXPECT_FALSE(find_status(SensorInterface::SensorSourceType::INERTIAL,
                             "ARINC429_PRIMARY_INERTIAL").valid);
    EXPECT_FALSE(find_status(SensorInterface::SensorSourceType::POSITION,
                             "ARINC429_PRIMARY_POSITION").valid);
    const auto partial = sensor_interface.getSensorData();
    EXPECT_TRUE(partial.airspeed_valid);
    EXPECT_TRUE(partial.aoa_valid);
    EXPECT_FALSE(partial.attitude_valid);
    EXPECT_FALSE(partial.rates_valid);
    EXPECT_FALSE(partial.gps_valid);

    const auto recovered_time = std::chrono::steady_clock::now();
    const auto recover = [&](const std::string& interface_name, double airspeed,
                             double latitude) {
        auto sample = makeBusSourceData(airspeed, latitude);
        sample.timestamp = sample.state.timestamp = recovered_time;
        SensorInterface::RedundantSourceSample result;
        result.interface_name = interface_name;
        result.sensor_data = sample;
        result.air_data_timestamp = recovered_time;
        result.aoa_timestamp = recovered_time;
        result.inertial_timestamp = recovered_time;
        result.position_timestamp = recovered_time;
        return result;
    };
    const auto recovered_primary = recover("primary", 215.0, 40.0);
    const auto recovered_secondary = recover("secondary", 215.5, 40.001);
    auto recovered_fused = makeBusSourceData(215.25, 40.0005);
    recovered_fused.timestamp = recovered_fused.state.timestamp = recovered_time;
    recovered_fused.state.oldest_contributing_sample = recovered_time;
    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {recovered_primary, recovered_secondary}, recovered_fused),
              StatusCode::OK);
    EXPECT_TRUE(find_status(SensorInterface::SensorSourceType::INERTIAL,
                            "ARINC429_PRIMARY_INERTIAL").valid);
    EXPECT_TRUE(find_status(SensorInterface::SensorSourceType::POSITION,
                            "ARINC429_PRIMARY_POSITION").valid);
    const auto recovered_data = sensor_interface.getSensorData();
    EXPECT_TRUE(recovered_data.attitude_valid);
    EXPECT_TRUE(recovered_data.rates_valid);
    EXPECT_TRUE(recovered_data.gps_valid);
}

TEST(ApplicationSensorRegistrationTest, CachedAoAStatusExpiresWithoutAReplacementSample) {
    RecordProperty("requirements", "IR-SIF-05 IR-SIF-06");
    SensorInterface sensor_interface;
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "primary_aoa", "primary", SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                  50.0, "AOA_BUS", "AOA_LEFT"), StatusCode::OK);
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "secondary_aoa", "secondary", SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                  50.0, "AOA_BUS", "AOA_RIGHT"), StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const auto timestamp = std::chrono::steady_clock::now();
    SensorInterface::RedundantSourceSample primary;
    primary.interface_name = "primary";
    primary.sensor_data = makeBusSourceData(215.0, 40.0);
    primary.sensor_data.timestamp = primary.sensor_data.state.timestamp = timestamp;
    primary.aoa_timestamp = timestamp;
    primary.freshness_timeout = std::chrono::milliseconds(40);
    SensorInterface::RedundantSourceSample secondary = primary;
    secondary.interface_name = "secondary";
    secondary.sensor_data = makeBusSourceData(215.5, 40.001);
    secondary.sensor_data.timestamp = secondary.sensor_data.state.timestamp = timestamp;
    auto fused = makeBusSourceData(215.25, 40.0005);
    fused.timestamp = fused.state.timestamp = timestamp;
    fused.state.oldest_contributing_sample = timestamp;

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, secondary}, fused), StatusCode::OK);
    ASSERT_TRUE(sensor_interface.getSensorData().aoa_valid);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    const auto expired = sensor_interface.getSensorData();
    EXPECT_FALSE(expired.aoa_valid);
    EXPECT_TRUE(expired.state.sensor_status.aoa_degraded);
    EXPECT_FALSE(expired.state.sensor_status.aoa_primary_valid);
    EXPECT_FALSE(expired.state.sensor_status.aoa_secondary_valid);
    EXPECT_FALSE(expired.state.sensor_status.aoa_primary_reading_available);
    EXPECT_FALSE(expired.state.sensor_status.aoa_secondary_reading_available);
    EXPECT_EQ(expired.state.sensor_status.aoa_primary_timestamp, timestamp);
    EXPECT_EQ(expired.state.sensor_status.aoa_secondary_timestamp, timestamp);
}

TEST(ApplicationSensorRegistrationTest, PreservesRejectedAoAReadingsWithoutCountingThemAsValid) {
    RecordProperty("requirements", "IR-SIF-03 IR-SIF-05");
    SensorInterface sensor_interface;
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "primary_aoa", "primary", SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                  50.0, "AOA_BUS", "AOA_LEFT"), StatusCode::OK);
    ASSERT_EQ(sensor_interface.registerBusSensorSource(
                  "secondary_aoa", "secondary", SensorInterface::SensorSourceType::ANGLE_OF_ATTACK,
                  50.0, "AOA_BUS", "AOA_RIGHT"), StatusCode::OK);
    ASSERT_EQ(sensor_interface.initialize(), StatusCode::OK);

    const auto timestamp = std::chrono::steady_clock::now();
    SensorInterface::RedundantSourceSample primary;
    primary.interface_name = "primary";
    primary.sensor_data = makeBusSourceData(215.0, 40.0);
    primary.sensor_data.timestamp = primary.sensor_data.state.timestamp = timestamp;
    primary.aoa_timestamp = timestamp;
    SensorInterface::RedundantSourceSample secondary = primary;
    secondary.interface_name = "secondary";
    secondary.sensor_data = makeBusSourceData(215.5, 40.001);
    secondary.sensor_data.timestamp = secondary.sensor_data.state.timestamp = timestamp;
    secondary.sensor_data.state.angle_of_attack = 8.0;
    secondary.aoa_rejected = true;
    auto fused = makeBusSourceData(215.0, 40.0);
    fused.timestamp = fused.state.timestamp = timestamp;
    fused.state.oldest_contributing_sample = timestamp;

    ASSERT_EQ(sensor_interface.updateFromRedundantSources(
                  {primary, secondary}, fused), StatusCode::OK);
    const auto data = sensor_interface.getSensorData();
    EXPECT_TRUE(data.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(data.state.sensor_status.aoa_secondary_reading_available);
    EXPECT_FALSE(data.state.sensor_status.aoa_secondary_valid);
    EXPECT_EQ(data.state.sensor_status.aoa_secondary_sensor_id, "AOA_RIGHT");
    EXPECT_DOUBLE_EQ(data.state.sensor_status.aoa_secondary_deg, 8.0);
    EXPECT_TRUE(data.aoa_valid);
    EXPECT_FALSE(sensor_interface.isRuntimeBusSensorRedundancyCompliant());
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
    const auto missing_diagnostics = post.executePOST(sensors);
    EXPECT_FALSE(missing_diagnostics.overall_pass);
    EXPECT_EQ(missing_diagnostics.tests_failed, 2);
    for (const auto& test : missing_diagnostics.test_results) {
        if (test.test_type == SensorPowerOnSelfTest::TestType::HARDWARE_STATUS_TEST) {
            EXPECT_EQ(test.status, SensorPowerOnSelfTest::TestStatus::FAILED);
            EXPECT_NE(test.failure_reason.find("unavailable"), std::string::npos);
        }
    }
    ASSERT_EQ(sensors.recordBusDiagnosticStatus("left", true, true, 6.5), StatusCode::OK);
    ASSERT_EQ(sensors.recordBusDiagnosticStatus("right", true, true, 11.0), StatusCode::OK);
    const auto startup = sensors.executePowerOnSelfTest();
    ASSERT_TRUE(startup.overall_pass);
    EXPECT_EQ(startup.tests_run, 11);
    EXPECT_EQ(startup.tests_passed, startup.tests_run);
    EXPECT_EQ(startup.tests_skipped, 0);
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

TEST(ApplicationSensorRegistrationTest, ConnectivitySnapshotReportsDirectBusAndExpiredSources) {
    SensorInterface sensors;
    ASSERT_EQ(registerApplicationSensors(sensors), StatusCode::OK);
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);
    ASSERT_EQ(sensors.update(), StatusCode::OK);

    const auto bus_data = makeBusSourceData(215.0, 40.0);
    ASSERT_EQ(sensors.updateFromRedundantSources(
                  {{"left", bus_data}, {"right", bus_data}}, bus_data),
              StatusCode::OK);

    const auto live = sensors.getSensorConnectivitySnapshot();
    EXPECT_EQ(live.sources.size(), 12U);
    EXPECT_EQ(live.available_air_data_sources, 4U);
    EXPECT_EQ(live.available_inertial_sources, 4U);
    EXPECT_TRUE(sensors.runBuiltInTests());

    const auto primary_air_data = std::find_if(
        live.sources.begin(), live.sources.end(), [](const auto& source) {
            return source.source_id == "ARINC429_PRIMARY_AIR_DATA";
        });
    ASSERT_NE(primary_air_data, live.sources.end());
    EXPECT_EQ(primary_air_data->kind, SensorInterface::SensorSourceKind::BUS);
    EXPECT_TRUE(primary_air_data->configured);
    EXPECT_TRUE(primary_air_data->valid);
    EXPECT_TRUE(primary_air_data->fresh);

    const auto direct_air_data = std::find_if(
        live.sources.begin(), live.sources.end(), [](const auto& source) {
            return source.source_id == "AIR_DATA_PRIMARY";
        });
    ASSERT_NE(direct_air_data, live.sources.end());
    EXPECT_EQ(direct_air_data->kind, SensorInterface::SensorSourceKind::DIRECT);
    EXPECT_TRUE(direct_air_data->valid);
    EXPECT_TRUE(direct_air_data->fresh);

    auto latest_sample = bus_data.timestamp;
    for (const auto& source : live.sources) {
        latest_sample = std::max(latest_sample, source.last_update);
    }
    const auto expired = sensors.getSensorConnectivitySnapshot(
        latest_sample + SensorInterface::MAX_BUS_SOURCE_AGE + std::chrono::milliseconds(1));
    EXPECT_EQ(expired.available_air_data_sources, 0U);
    EXPECT_EQ(expired.available_inertial_sources, 0U);
    EXPECT_TRUE(std::all_of(expired.sources.begin(), expired.sources.end(),
                            [](const auto& source) { return !source.fresh && !source.valid; }));
}

TEST(ApplicationSensorRegistrationTest, ConnectivityBITReportsSpecificRejectionAndRecovery) {
    using namespace std::chrono_literals;
    SensorInterface sensors;
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);
    auto& periodic_bit = sensors.getPeriodicBIT();
    const auto primary_air_data_id = std::string("ARINC429_PRIMARY_AIR_DATA");

    const auto missing = periodic_bit.runTestNow(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK);
    ASSERT_EQ(missing.size(), 9U);
    const auto missing_source = std::find_if(
        missing.begin(), missing.end(), [&](const auto& result) {
            return result.sensor_id == primary_air_data_id;
        });
    ASSERT_NE(missing_source, missing.end());
    EXPECT_FALSE(missing_source->passed);
    EXPECT_NE(missing_source->details.find("no sample"), std::string::npos);
    EXPECT_FALSE(sensors.runBuiltInTests());

    auto rejected_primary = makeBusSourceData(215.0, 40.0);
    rejected_primary.airspeed_valid = false;
    const auto healthy_secondary = makeBusSourceData(215.5, 40.001);
    ASSERT_EQ(sensors.updateFromRedundantSources(
                  {{"left", rejected_primary}, {"right", healthy_secondary}},
                  healthy_secondary),
              StatusCode::OK);

    const auto rejected = periodic_bit.runTestNow(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK, primary_air_data_id);
    ASSERT_EQ(rejected.size(), 1U);
    EXPECT_FALSE(rejected.front().passed);
    EXPECT_NE(rejected.front().details.find(primary_air_data_id), std::string::npos);
    EXPECT_NE(rejected.front().details.find("rejected"), std::string::npos);
    EXPECT_TRUE(sensors.runBuiltInTests());

    const auto aggregate = periodic_bit.runTestNow(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK);
    ASSERT_EQ(aggregate.size(), 9U);
    const auto aggregate_result = std::find_if(
        aggregate.begin(), aggregate.end(), [](const auto& result) {
            return result.sensor_id == "all_sensors";
        });
    ASSERT_NE(aggregate_result, aggregate.end());
    EXPECT_TRUE(aggregate_result->passed);

    const auto recovered_primary = makeBusSourceData(216.0, 40.002);
    const auto recovered_secondary = makeBusSourceData(216.5, 40.003);
    ASSERT_EQ(sensors.updateFromRedundantSources(
                  {{"left", recovered_primary}, {"right", recovered_secondary}},
                  recovered_secondary),
              StatusCode::OK);
    const auto recovered = periodic_bit.runTestNow(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK, primary_air_data_id);
    ASSERT_EQ(recovered.size(), 1U);
    EXPECT_TRUE(recovered.front().passed);
    EXPECT_NE(recovered.front().details.find("recovered"), std::string::npos);

    SensorPeriodicBIT::TestSchedule schedule;
    schedule.test_type = SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK;
    schedule.interval = 1s;
    schedule.enabled = true;
    schedule.priority = 10;
    schedule.run_in_flight = true;
    schedule.run_on_ground = true;

    auto scheduled_rejection = makeBusSourceData(217.0, 40.004);
    scheduled_rejection.airspeed_valid = false;
    const auto scheduled_peer = makeBusSourceData(217.5, 40.005);
    ASSERT_EQ(sensors.updateFromRedundantSources(
                  {{"left", scheduled_rejection}, {"right", scheduled_peer}},
                  scheduled_peer),
              StatusCode::OK);
    const int tests_before_scheduled_failure = periodic_bit.getSensorHealthStatus(
        primary_air_data_id).total_tests_run;
    schedule.last_run = std::chrono::steady_clock::now();
    schedule.next_scheduled = schedule.last_run;
    ASSERT_EQ(periodic_bit.configureTestSchedule(schedule), StatusCode::OK);

    const auto failure_deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < failure_deadline &&
           periodic_bit.getSensorHealthStatus(primary_air_data_id).total_tests_run <=
               tests_before_scheduled_failure) {
        std::this_thread::sleep_for(5ms);
    }
    auto scheduled_failure = periodic_bit.getSensorHealthStatus(primary_air_data_id);
    ASSERT_GT(scheduled_failure.total_tests_run, tests_before_scheduled_failure);
    ASSERT_TRUE(scheduled_failure.latest_test_results.count(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK));
    EXPECT_FALSE(scheduled_failure.latest_test_results.at(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK).passed);
    EXPECT_NE(scheduled_failure.latest_test_results.at(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK).details.find("rejected"),
        std::string::npos);

    const auto scheduled_recovery = makeBusSourceData(218.0, 40.006);
    const auto scheduled_recovery_peer = makeBusSourceData(218.5, 40.007);
    ASSERT_EQ(sensors.updateFromRedundantSources(
                  {{"left", scheduled_recovery}, {"right", scheduled_recovery_peer}},
                  scheduled_recovery_peer),
              StatusCode::OK);
    const int tests_before_scheduled_recovery = scheduled_failure.total_tests_run;
    schedule.last_run = std::chrono::steady_clock::now();
    schedule.next_scheduled = schedule.last_run;
    ASSERT_EQ(periodic_bit.configureTestSchedule(schedule), StatusCode::OK);

    const auto recovery_deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < recovery_deadline &&
           periodic_bit.getSensorHealthStatus(primary_air_data_id).total_tests_run <=
               tests_before_scheduled_recovery) {
        std::this_thread::sleep_for(5ms);
    }
    const auto scheduled_success = periodic_bit.getSensorHealthStatus(primary_air_data_id);
    ASSERT_GT(scheduled_success.total_tests_run, tests_before_scheduled_recovery);
    ASSERT_TRUE(scheduled_success.latest_test_results.count(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK));
    EXPECT_TRUE(scheduled_success.latest_test_results.at(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK).passed);
    EXPECT_NE(scheduled_success.latest_test_results.at(
        SensorPeriodicBIT::PeriodicTestType::CONNECTIVITY_CHECK).details.find("recovered"),
        std::string::npos);
}

TEST(ApplicationSensorRegistrationTest, SensorPOSTFailsOnReadStatusDespiteCachedValidity) {
    DiagnosticTestSensor sensor("cached_valid_sensor");
    SensorPowerOnSelfTest post;
    SensorPowerOnSelfTest::POSTConfiguration config;
    config.enable_configuration_test = false;
    config.enable_range_test = false;
    config.enable_noise_test = false;
    config.enable_response_test = false;
    config.enable_calibration_check = false;
    config.enable_hardware_status_test = false;
    config.enable_power_supply_test = false;
    config.enable_temperature_test = false;
    post.setConfiguration(config);

    sensor.read_status_ = StatusCode::ERROR_SENSOR_FAILURE;
    const auto result = post.executeSensorPOST(sensor);

    ASSERT_EQ(sensor.read_count_, 1U);
    ASSERT_EQ(result.test_results.size(), 1U);
    EXPECT_TRUE(sensor.isValid());
    EXPECT_EQ(result.test_results.front().status,
              SensorPowerOnSelfTest::TestStatus::FAILED);
    EXPECT_FALSE(result.overall_pass);
}

TEST(ApplicationSensorRegistrationTest, SensorPOSTMeasuresTimeoutAndRecovers) {
    DiagnosticTestSensor sensor("timed_sensor");
    SensorPowerOnSelfTest post;
    SensorPowerOnSelfTest::POSTConfiguration config;
    config.communication_timeout_ms = 5.0;
    config.response_time_threshold_ms = 10.0;
    config.enable_configuration_test = false;
    config.enable_range_test = false;
    config.enable_noise_test = false;
    config.enable_calibration_check = false;
    config.enable_hardware_status_test = false;
    config.enable_power_supply_test = false;
    config.enable_temperature_test = false;
    post.setConfiguration(config);

    sensor.read_delay_ = std::chrono::milliseconds(15);
    const auto timed_out = post.executeSensorPOST(sensor);
    ASSERT_EQ(sensor.read_count_, 1U);
    ASSERT_EQ(timed_out.test_results.size(), 2U);
    EXPECT_EQ(timed_out.test_results[0].status,
              SensorPowerOnSelfTest::TestStatus::FAILED);
    EXPECT_NEAR(timed_out.test_results[0].execution_time_ms, 15.0, 10.0);
    EXPECT_EQ(timed_out.test_results[1].status,
              SensorPowerOnSelfTest::TestStatus::FAILED);
    EXPECT_FALSE(timed_out.overall_pass);

    sensor.read_delay_ = std::chrono::milliseconds(0);
    const auto recovered = post.executeSensorPOST(sensor);
    ASSERT_EQ(sensor.read_count_, 2U);
    EXPECT_EQ(recovered.test_results[0].status,
              SensorPowerOnSelfTest::TestStatus::PASSED);
    EXPECT_EQ(recovered.test_results[1].status,
              SensorPowerOnSelfTest::TestStatus::PASSED);
    EXPECT_TRUE(recovered.overall_pass);
}

TEST(ApplicationSensorRegistrationTest, DirectBoardFailureBlocksStartupDespiteValidRead) {
    RecordProperty("requirements", "SR-SIF-04");
    SensorInterface sensors;
    auto sensor = std::make_unique<DiagnosticTestSensor>("direct_board");
    auto* board = sensor.get();
    board->hardware_status_ = StatusCode::ERROR_HARDWARE_FAILURE;
    ASSERT_EQ(sensors.addAirDataSensor(std::move(sensor)), StatusCode::OK);
    EXPECT_EQ(sensors.initialize(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_TRUE(board->isValid());
    EXPECT_EQ(board->read_count_, 1U);

    board->hardware_status_ = StatusCode::OK;
    const auto recovered = sensors.executePowerOnSelfTest();
    EXPECT_TRUE(recovered.overall_pass);
    EXPECT_EQ(recovered.tests_passed, 3);
    EXPECT_EQ(recovered.tests_failed, 0);
    EXPECT_EQ(board->read_count_, 2U);
}

TEST(ApplicationSensorRegistrationTest, UnsupportedSensorDiagnosticsAreSkipped) {
    DiagnosticTestSensor sensor("diagnostic_sensor");
    SensorPowerOnSelfTest post;

    const auto result = post.executeSensorPOST(sensor);

    ASSERT_EQ(result.tests_run, 9);
    EXPECT_TRUE(result.overall_pass);
    EXPECT_EQ(result.tests_passed, 2);
    EXPECT_EQ(result.tests_skipped, 7);
    for (const auto& test : result.test_results) {
        if (test.test_type == SensorPowerOnSelfTest::TestType::COMMUNICATION_TEST ||
            test.test_type == SensorPowerOnSelfTest::TestType::RESPONSE_TEST) {
            EXPECT_EQ(test.status, SensorPowerOnSelfTest::TestStatus::PASSED);
        } else {
            EXPECT_EQ(test.status, SensorPowerOnSelfTest::TestStatus::SKIPPED);
            EXPECT_FALSE(test.failure_reason.empty());
        }
    }
}

TEST(ApplicationSensorRegistrationTest, BusBoardDiagnosticFailureBlocksPOSTUntilRecovery) {
    SensorInterface sensors;
    ASSERT_EQ(registerApplicationBusSensors(sensors, "left", "right", "probe_a", "probe_b"),
              StatusCode::OK);
    ASSERT_EQ(sensors.initialize(), StatusCode::OK);

    const auto left = makeBusSourceData(215.0, 40.0);
    const auto right = makeBusSourceData(215.5, 40.001);
    ASSERT_EQ(sensors.updateFromRedundantSources({{"left", left}, {"right", right}}, right),
              StatusCode::OK);
    EXPECT_EQ(sensors.recordBusDiagnosticStatus("unregistered", true, true),
              StatusCode::ERROR_NOT_FOUND);
    ASSERT_EQ(sensors.recordBusDiagnosticStatus("left", true, false, 6.5), StatusCode::OK);
    ASSERT_EQ(sensors.recordBusDiagnosticStatus("right", true, true, 11.0), StatusCode::OK);
    const auto diagnostics = sensors.getBusDiagnosticStatuses();
    ASSERT_EQ(diagnostics.size(), 2U);
    const auto now = std::chrono::steady_clock::now();
    for (const auto& diagnostic : diagnostics) {
        SCOPED_TRACE(diagnostic.interface_name);
        EXPECT_NE(diagnostic.built_in_test_checked_at, TimePoint{});
        EXPECT_NE(diagnostic.health_checked_at, TimePoint{});
        EXPECT_LE(diagnostic.health_checked_at, now);
        EXPECT_LE(now - diagnostic.health_checked_at, SensorInterface::MAX_BUS_SOURCE_AGE);
    }

    SensorPowerOnSelfTest post;
    const auto failed = post.executePOST(sensors);
    EXPECT_FALSE(failed.overall_pass);
    const auto left_test = std::find_if(
        failed.test_results.begin(), failed.test_results.end(),
        [](const auto& test) {
            return test.test_name == "left Hardware Status Test";
        });
    const auto right_test = std::find_if(
        failed.test_results.begin(), failed.test_results.end(),
        [](const auto& test) {
            return test.test_name == "right Hardware Status Test";
        });
    ASSERT_NE(left_test, failed.test_results.end());
    ASSERT_NE(right_test, failed.test_results.end());
    EXPECT_EQ(left_test->status, SensorPowerOnSelfTest::TestStatus::FAILED);
    EXPECT_EQ(right_test->status, SensorPowerOnSelfTest::TestStatus::PASSED);
    EXPECT_DOUBLE_EQ(right_test->measurements.at("built_in_test_duration_ms"), 11.0);
    EXPECT_DOUBLE_EQ(right_test->execution_time_ms, 11.0);
    EXPECT_LE(right_test->measurements.at("health_age_ms"),
              SensorInterface::MAX_BUS_SOURCE_AGE.count());

    ASSERT_EQ(sensors.recordBusDiagnosticStatus("left", true, true), StatusCode::OK);
    const auto recovered = post.executePOST(sensors);
    EXPECT_TRUE(recovered.overall_pass);
    EXPECT_EQ(recovered.tests_failed, 0);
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
