#include <gtest/gtest.h>
#include "sensors/ins_sensor_interface.h"
#include "sensors/gps_sensor_interface.h"
#include "sensors/pitot_static_interface.h"
#include "sensors/formal_data_source_switching.h"
#include <thread>
#include <chrono>

using namespace autopilot::sensors;
using namespace std::chrono_literals;

// Test fixture for comprehensive sensor testing
class ComprehensiveSensorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize sensor configurations
        ins_config_ = createINSConfig();
        gps_config_ = createGPSConfig();
        pitot_config_ = createPitotStaticConfig();
        switching_config_ = createSwitchingConfig();
    }

    void TearDown() override {
        // Cleanup
    }

    // Helper functions
    INSCalibration createINSConfig() {
        INSCalibration cal;
        cal.gyro_bias = Eigen::Vector3d::Zero();
        cal.accel_bias = Eigen::Vector3d::Zero();
        cal.gyro_misalignment = Eigen::Matrix3d::Identity();
        cal.accel_misalignment = Eigen::Matrix3d::Identity();
        cal.gyro_scale_factor = Eigen::Vector3d::Ones();
        cal.accel_scale_factor = Eigen::Vector3d::Ones();
        cal.is_valid = true;
        return cal;
    }

    GPSConfiguration createGPSConfig() {
        GPSConfiguration config;
        config.enabled_constellations =
            static_cast<uint8_t>(GPSConstellation::GPS) |
            static_cast<uint8_t>(GPSConstellation::GLONASS) |
            static_cast<uint8_t>(GPSConstellation::GALILEO);
        config.position_update_rate_hz = 5.0f;
        config.elevation_mask_deg = 5.0f;
        config.dynamics_model = GPSConfiguration::DynamicsModel::AIRBORNE_4G;
        config.enable_sbas = true;
        return config;
    }

    PitotStaticConfig createPitotStaticConfig() {
        PitotStaticConfig config;
        config.num_pitot_probes = 3;
        config.num_static_ports = 4;
        config.has_aoa_vanes = true;
        config.has_probe_heating = true;
        config.has_drain_system = true;
        config.redundancy_mode = PitotStaticConfig::RedundancyMode::VOTING;
        return config;
    }

    FormalDataSourceSwitching::SwitchingConfiguration createSwitchingConfig() {
        FormalDataSourceSwitching::SwitchingConfiguration config;
        config.max_switching_time_ms = 200.0;
        config.min_stable_time_ms = 1000.0;
        config.max_decision_latency_ms = 50.0;
        config.min_accuracy_metric = 0.7;
        config.min_reliability_metric = 0.8;
        config.enable_formal_proofs = true;
        config.enable_timing_guarantees = true;
        config.enable_dal_a_constraints = true;
        return config;
    }

    // Test data
    INSCalibration ins_config_;
    GPSConfiguration gps_config_;
    PitotStaticConfig pitot_config_;
    FormalDataSourceSwitching::SwitchingConfiguration switching_config_;
};

// Test INS sensor interface
TEST_F(ComprehensiveSensorTest, INSSensorInitialization) {
    auto ins = std::make_unique<HighGradeINS>("INS1", INSSensorType::FIBER_OPTIC_GYRO);

    // Test initialization
    EXPECT_EQ(ins->initialize(), ap::StatusCode::SUCCESS);
    EXPECT_FALSE(ins->isAligned());
    EXPECT_EQ(ins->getAlignmentState(), INSAlignmentState::UNALIGNED);
}

TEST_F(ComprehensiveSensorTest, INSSensorAlignment) {
    auto ins = std::make_unique<HighGradeINS>("INS1", INSSensorType::RING_LASER_GYRO);

    ASSERT_EQ(ins->initialize(), ap::StatusCode::SUCCESS);

    // Start alignment
    EXPECT_TRUE(ins->startAlignment(true)); // With GPS aiding

    // Wait for alignment to progress
    std::this_thread::sleep_for(100ms);

    // Check alignment progress
    EXPECT_GT(ins->getAlignmentProgress(), 0.0f);

    // Alignment state should have changed
    EXPECT_NE(ins->getAlignmentState(), INSAlignmentState::UNALIGNED);
}

TEST_F(ComprehensiveSensorTest, INSSensorDataOutput) {
    auto ins = std::make_unique<HighGradeINS>("INS1", INSSensorType::FIBER_OPTIC_GYRO);

    ASSERT_EQ(ins->initialize(), ap::StatusCode::SUCCESS);

    // Read sensor data
    EXPECT_EQ(ins->read(), ap::StatusCode::SUCCESS);

    // Get compensated data
    auto comp_data = ins->getCompensatedData();
    EXPECT_TRUE(comp_data.gyro_compensation_applied);
    EXPECT_TRUE(comp_data.accel_compensation_applied);

    // Check data validity
    EXPECT_GT(comp_data.delta_time_s, 0.0);
    EXPECT_LT(comp_data.gyro_noise_estimate_rps, 0.1); // Low noise for high-grade
}

TEST_F(ComprehensiveSensorTest, INSPerformanceRequirements) {
    auto ins = std::make_unique<HighGradeINS>("INS1", INSSensorType::FIBER_OPTIC_GYRO);

    ASSERT_EQ(ins->initialize(), ap::StatusCode::SUCCESS);

    // Measure update rate
    auto start_time = std::chrono::steady_clock::now();
    int update_count = 0;

    for (int i = 0; i < 100; ++i) {
        EXPECT_EQ(ins->read(), ap::StatusCode::SUCCESS);
        update_count++;
        std::this_thread::sleep_for(9ms); // Target ~100Hz
    }

    auto end_time = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration<double>(end_time - start_time).count();
    double actual_rate = update_count / duration;

    // Verify meets minimum 100Hz requirement
    EXPECT_GE(actual_rate, HighGradeINS::MIN_IMU_RATE_HZ);
}

// Test GPS sensor interface
TEST_F(ComprehensiveSensorTest, GPSSensorInitialization) {
    auto gps = std::make_unique<MultiFrequencyGPSReceiver>("GPS1");

    // Test initialization
    EXPECT_EQ(gps->initialize(), ap::StatusCode::SUCCESS);
    EXPECT_FALSE(gps->hasValidFix());
}

TEST_F(ComprehensiveSensorTest, GPSSensorConfiguration) {
    auto gps = std::make_unique<MultiFrequencyGPSReceiver>("GPS1");

    ASSERT_EQ(gps->initialize(), ap::StatusCode::SUCCESS);

    // Configure GPS
    EXPECT_TRUE(gps->configure(gps_config_));

    // Enable multiple frequencies
    uint8_t freq_mask = MultiFrequencyGPSReceiver::L1 |
                       MultiFrequencyGPSReceiver::L2 |
                       MultiFrequencyGPSReceiver::L5;
    EXPECT_TRUE(gps->enableFrequencies(freq_mask));

    // Check configuration
    auto config = gps->getConfiguration();
    EXPECT_EQ(config.position_update_rate_hz, gps_config_.position_update_rate_hz);
}

TEST_F(ComprehensiveSensorTest, GPSDataValidation) {
    // Create GPS data
    GPSData gps_data;
    gps_data.latitude_deg = 37.7749;
    gps_data.longitude_deg = -122.4194;
    gps_data.altitude_msl_m = 100.0;
    gps_data.ground_speed_mps = 50.0;
    gps_data.quality.satellites_used = 12;
    gps_data.quality.hdop = 1.2f;
    gps_data.quality.position_accuracy_m = 5.0f;
    gps_data.fix_type = GPSFixType::FIX_3D;
    gps_data.data_valid = true;

    GPSData previous_data = gps_data;

    // Validate GPS data
    auto result = GPSDataValidator::validateGPSData(gps_data, previous_data);
    EXPECT_TRUE(result.overall_valid);
    EXPECT_TRUE(result.position_valid);
    EXPECT_TRUE(result.quality_valid);

    // Test with position jump
    gps_data.latitude_deg += 1.0; // Large jump
    result = GPSDataValidator::validateGPSData(gps_data, previous_data);
    EXPECT_FALSE(result.position_valid);
    EXPECT_FALSE(result.overall_valid);
}

// Test pitot-static system
TEST_F(ComprehensiveSensorTest, PitotStaticSystemInitialization) {
    auto pitot_system = createPitotStaticSystem(pitot_config_);

    // Test initialization
    EXPECT_EQ(pitot_system->initialize(), ap::StatusCode::SUCCESS);
    EXPECT_TRUE(pitot_system->isValid());
}

TEST_F(ComprehensiveSensorTest, PitotStaticRedundancy) {
    auto pitot_system = createPitotStaticSystem(pitot_config_);

    ASSERT_EQ(pitot_system->initialize(), ap::StatusCode::SUCCESS);

    // Get all probe status
    auto probe_status = pitot_system->getAllProbeStatus();
    EXPECT_EQ(probe_status.size(), pitot_config_.num_pitot_probes);

    // Test probe selection
    EXPECT_TRUE(pitot_system->selectPitotProbe(1));

    // Test heating control
    if (pitot_config_.has_probe_heating) {
        EXPECT_TRUE(pitot_system->enableProbeHeating(0, true));
        auto status = pitot_system->getProbeStatus(0);
        EXPECT_TRUE(status.heater_on);
    }
}

TEST_F(ComprehensiveSensorTest, PitotStaticFailureDetection) {
    auto pitot_system = createPitotStaticSystem(pitot_config_);

    ASSERT_EQ(pitot_system->initialize(), ap::StatusCode::SUCCESS);

    // Inject pitot blockage fault
    EXPECT_TRUE(pitot_system->injectFault(0, PitotStaticFailureMode::PITOT_BLOCKAGE));

    // Read data
    EXPECT_EQ(pitot_system->read(), ap::StatusCode::SUCCESS);

    // Check failure detection
    auto air_data = pitot_system->getAirData();
    EXPECT_EQ(air_data.failure_mode, PitotStaticFailureMode::PITOT_BLOCKAGE);

    // Clear fault
    EXPECT_TRUE(pitot_system->clearFault(0));
}

TEST_F(ComprehensiveSensorTest, AirDataComputerAccuracy) {
    PitotStaticCalibration cal;
    AirDataComputer::ADCConfig config;

    // Test airspeed calculation
    float dynamic_pressure_pa = 2500.0f; // ~100 kts
    float ias_kts = AirDataComputer::computeIndicatedAirspeed(dynamic_pressure_pa);
    EXPECT_NEAR(ias_kts, 100.0f, 5.0f);

    // Test altitude calculation
    float static_pressure_pa = 84300.0f; // ~5000 ft
    float altitude_ft = AirDataComputer::computePressureAltitude(static_pressure_pa);
    EXPECT_NEAR(altitude_ft, 5000.0f, 100.0f);

    // Test Mach number
    float impact_pressure_pa = static_pressure_pa + dynamic_pressure_pa;
    float mach = AirDataComputer::computeMachNumber(impact_pressure_pa, static_pressure_pa);
    EXPECT_GT(mach, 0.0f);
    EXPECT_LT(mach, 1.0f);
}

// Test formal data source switching
TEST_F(ComprehensiveSensorTest, FormalDataSourceSwitchingInitialization) {
    FormalDataSourceSwitching switching(switching_config_);

    EXPECT_EQ(switching.initialize(), ap::StatusCode::SUCCESS);

    // Verify formal verification passes
    auto verification = switching.performFormalVerification();
    EXPECT_TRUE(verification.dal_a_compliant);
}

TEST_F(ComprehensiveSensorTest, DataSourceRegistration) {
    FormalDataSourceSwitching switching(switching_config_);

    ASSERT_EQ(switching.initialize(), ap::StatusCode::SUCCESS);

    // Register primary GPS source
    auto gps_validator = [](const ap::SensorData& data) {
        return data.gps_valid && data.gps_satellites > 4;
    };

    EXPECT_EQ(switching.registerDataSource("GPS", "GPS1",
              FormalDataSourceSwitching::SourcePriority::PRIMARY, gps_validator),
              ap::StatusCode::SUCCESS);

    // Register secondary GPS source
    EXPECT_EQ(switching.registerDataSource("GPS", "GPS2",
              FormalDataSourceSwitching::SourcePriority::SECONDARY, gps_validator),
              ap::StatusCode::SUCCESS);

    // Register analytical model
    auto model_validator = [](const ap::SensorData& data) {
        return data.timestamp_valid;
    };

    EXPECT_EQ(switching.registerDataSource("GPS", "GPS_MODEL",
              FormalDataSourceSwitching::SourcePriority::ANALYTICAL, model_validator),
              ap::StatusCode::SUCCESS);
}

TEST_F(ComprehensiveSensorTest, DataSourceSwitchingLogic) {
    FormalDataSourceSwitching switching(switching_config_);

    ASSERT_EQ(switching.initialize(), ap::StatusCode::SUCCESS);

    // Register sources
    auto validator = [](const ap::SensorData& data) { return data.data_valid; };

    switching.registerDataSource("AIRSPEED", "PITOT1",
        FormalDataSourceSwitching::SourcePriority::PRIMARY, validator);
    switching.registerDataSource("AIRSPEED", "PITOT2",
        FormalDataSourceSwitching::SourcePriority::SECONDARY, validator);

    // Create sensor data
    std::vector<std::pair<std::string, ap::SensorData>> sensor_data;

    ap::SensorData data1;
    data1.airspeed_kts = 250.0f;
    data1.data_valid = true;
    data1.timestamp = std::chrono::steady_clock::now();
    sensor_data.push_back({"PITOT1", data1});

    ap::SensorData data2;
    data2.airspeed_kts = 248.0f;
    data2.data_valid = true;
    data2.timestamp = std::chrono::steady_clock::now();
    sensor_data.push_back({"PITOT2", data2});

    // Evaluate and switch
    std::string selected_source;
    auto decision = switching.evaluateAndSwitch("AIRSPEED", sensor_data, selected_source);

    EXPECT_EQ(selected_source, "PITOT1"); // Should select primary
    EXPECT_TRUE(decision.meets_timing_requirement);
    EXPECT_LT(decision.switching_latency_ms, switching_config_.max_switching_time_ms);
}

TEST_F(ComprehensiveSensorTest, DataSourceFailover) {
    FormalDataSourceSwitching switching(switching_config_);

    ASSERT_EQ(switching.initialize(), ap::StatusCode::SUCCESS);

    // Register sources
    auto validator = [](const ap::SensorData& data) { return data.data_valid; };

    switching.registerDataSource("ALTITUDE", "BARO1",
        FormalDataSourceSwitching::SourcePriority::PRIMARY, validator);
    switching.registerDataSource("ALTITUDE", "BARO2",
        FormalDataSourceSwitching::SourcePriority::SECONDARY, validator);

    // Simulate primary failure
    std::vector<std::pair<std::string, ap::SensorData>> sensor_data;

    ap::SensorData data1;
    data1.altitude_ft = 10000.0f;
    data1.data_valid = false; // Primary failed
    data1.timestamp = std::chrono::steady_clock::now();
    sensor_data.push_back({"BARO1", data1});

    ap::SensorData data2;
    data2.altitude_ft = 10050.0f;
    data2.data_valid = true;
    data2.timestamp = std::chrono::steady_clock::now();
    sensor_data.push_back({"BARO2", data2});

    // Evaluate and switch
    std::string selected_source;
    auto decision = switching.evaluateAndSwitch("ALTITUDE", sensor_data, selected_source);

    EXPECT_EQ(selected_source, "BARO2"); // Should failover to secondary
    EXPECT_EQ(decision.trigger, FormalDataSourceSwitching::SwitchingTrigger::SENSOR_FAILURE);
}

TEST_F(ComprehensiveSensorTest, SwitchingTimingRequirements) {
    FormalDataSourceSwitching switching(switching_config_);

    ASSERT_EQ(switching.initialize(), ap::StatusCode::SUCCESS);

    // Register sources
    auto validator = [](const ap::SensorData& data) { return data.data_valid; };

    switching.registerDataSource("HEADING", "MAG1",
        FormalDataSourceSwitching::SourcePriority::PRIMARY, validator);
    switching.registerDataSource("HEADING", "MAG2",
        FormalDataSourceSwitching::SourcePriority::SECONDARY, validator);

    // Perform multiple switches to test timing
    for (int i = 0; i < 10; ++i) {
        std::vector<std::pair<std::string, ap::SensorData>> sensor_data;

        ap::SensorData data1, data2;
        data1.attitude.heading_deg = 90.0f;
        data2.attitude.heading_deg = 91.0f;

        // Alternate failure between sources
        data1.data_valid = (i % 2 == 0);
        data2.data_valid = (i % 2 != 0);

        data1.timestamp = std::chrono::steady_clock::now();
        data2.timestamp = std::chrono::steady_clock::now();

        sensor_data.push_back({"MAG1", data1});
        sensor_data.push_back({"MAG2", data2});

        std::string selected;
        auto decision = switching.evaluateAndSwitch("HEADING", sensor_data, selected);

        // Verify timing requirement
        EXPECT_TRUE(decision.meets_timing_requirement);
        EXPECT_LT(decision.switching_latency_ms, 200.0);

        // Wait for minimum stable time
        std::this_thread::sleep_for(std::chrono::milliseconds(
            static_cast<int>(switching_config_.min_stable_time_ms) + 100));
    }

    // Verify compliance
    auto evidence = switching.generateComplianceEvidence();
    EXPECT_TRUE(evidence.timing_requirement_met);
    EXPECT_LT(evidence.max_switch_time_ms, 200.0);
}

TEST_F(ComprehensiveSensorTest, MultiSensorVoting) {
    // Create sensor data from multiple sources
    std::vector<std::pair<std::string, ap::SensorData>> sensor_data;
    std::vector<FormalDataSourceSwitching::SourceHealthMetrics> health_metrics;

    // Add 5 sensors with similar values
    for (int i = 0; i < 5; ++i) {
        ap::SensorData data;
        data.airspeed_kts = 250.0f + (i * 0.5f); // Small variations
        data.data_valid = true;
        data.timestamp = std::chrono::steady_clock::now();

        sensor_data.push_back({std::string("AIRSPEED") + std::to_string(i), data});

        FormalDataSourceSwitching::SourceHealthMetrics metrics;
        metrics.source_id = std::string("AIRSPEED") + std::to_string(i);
        metrics.is_valid = true;
        metrics.quality_score = 0.9 - (i * 0.05); // Slightly decreasing quality
        health_metrics.push_back(metrics);
    }

    // Test weighted average voting
    auto result = MultiSensorVoting::performVoting(sensor_data, health_metrics,
                                                  MultiSensorVoting::VotingAlgorithm::WEIGHTED_AVERAGE);

    EXPECT_TRUE(result.consensus_achieved);
    EXPECT_NEAR(result.consensus_value, 250.5f, 1.0f);
    EXPECT_GT(result.confidence_level, 0.8);

    // Test Byzantine voting with outlier
    sensor_data[4].second.airspeed_kts = 300.0f; // Outlier

    result = MultiSensorVoting::performVoting(sensor_data, health_metrics,
                                            MultiSensorVoting::VotingAlgorithm::BYZANTINE);

    EXPECT_TRUE(result.consensus_achieved);
    EXPECT_NEAR(result.consensus_value, 250.5f, 2.0f); // Should exclude outlier
}

// Test GPS/INS integration
TEST_F(ComprehensiveSensorTest, GPSINSTightCoupling) {
    GPSINSConfig config;
    config.filter_type = IntegrationFilterType::ERROR_STATE_KALMAN_FILTER;
    config.coupling_mode = GPSINSCouplingMode::TIGHT_COUPLING;

    GPSINSTightlyCoupledIntegration integration(config);

    // Initialize with position
    Eigen::Vector3d initial_pos(0, 0, 0);
    Eigen::Vector3d initial_vel(0, 0, 0);
    Eigen::Quaterniond initial_att = Eigen::Quaterniond::Identity();

    EXPECT_TRUE(integration.initialize(initial_pos, initial_vel, initial_att));

    // Process IMU data
    IMUData imu_data;
    imu_data.specific_force_mps2 = Eigen::Vector3d(0, 0, -9.81);
    imu_data.angular_rate_rps = Eigen::Vector3d(0, 0, 0);
    imu_data.temperature_c = 25.0f;
    imu_data.data_valid = true;
    imu_data.timestamp = std::chrono::steady_clock::now();

    EXPECT_TRUE(integration.processIMU(imu_data));

    // Get navigation solution
    auto nav_solution = integration.getNavigationSolution();
    EXPECT_TRUE(nav_solution.solution_valid);
    EXPECT_EQ(nav_solution.integration_state, GPSINSIntegrationState::NAVIGATION);
}

// Test INS redundancy management
TEST_F(ComprehensiveSensorTest, INSRedundancyManagement) {
    INSRedundancyManager::RedundancyConfiguration config;
    config.num_ins_units = 3;
    config.enable_voting = true;
    config.enable_blending = false;
    config.max_attitude_diff_deg = 1.0f;
    config.max_position_diff_m = 10.0f;
    config.max_velocity_diff_mps = 1.0f;

    // Create INS states
    std::vector<INSNavigationState> ins_states;

    for (int i = 0; i < 3; ++i) {
        INSNavigationState state;
        state.position_ecef_m = Eigen::Vector3d(1000000 + i, 2000000 + i, 3000000 + i);
        state.velocity_ecef_mps = Eigen::Vector3d(100 + i * 0.1, 200 + i * 0.1, -50 + i * 0.1);
        state.attitude_quaternion = Eigen::Quaterniond::Identity();
        state.roll_rad = 0.01 * i;
        state.pitch_rad = 0.02 * i;
        state.heading_rad = 0.05 * i;
        state.alignment_state = INSAlignmentState::ALIGNED;
        state.solution_valid = true;
        ins_states.push_back(state);
    }

    INSRedundancyManager::RedundancyStatus status;
    auto voted_state = INSRedundancyManager::processRedundantINS(ins_states, config, status);

    EXPECT_EQ(status.num_valid_units, 3);
    EXPECT_TRUE(status.redundancy_available);
    EXPECT_FALSE(status.disagreement_detected);
    EXPECT_LT(status.max_attitude_deviation_deg, config.max_attitude_diff_deg);
}

// Test DO-178C compliance
TEST_F(ComprehensiveSensorTest, DO178CCompliance) {
    // Test timing requirements
    {
        auto ins = std::make_unique<HighGradeINS>("INS1", INSSensorType::RING_LASER_GYRO);
        ASSERT_EQ(ins->initialize(), ap::StatusCode::SUCCESS);

        auto start = std::chrono::steady_clock::now();
        ins->read();
        auto end = std::chrono::steady_clock::now();

        auto latency_ms = std::chrono::duration<double, std::milli>(end - start).count();
        EXPECT_LT(latency_ms, HighGradeINS::MAX_IMU_LATENCY_MS);
    }

    // Test GPS requirements
    {
        GPSConfiguration config;
        EXPECT_GE(config.position_update_rate_hz, GPSConfiguration::MIN_POSITION_UPDATE_RATE_HZ);
        EXPECT_LE(config.MAX_POSITION_ERROR_M, 10.0);
        EXPECT_LE(config.MAX_VELOCITY_ERROR_MPS, 1.0);
    }

    // Test pitot-static requirements
    {
        PitotStaticConfig config;
        EXPECT_LE(config.MAX_LATENCY_MS, 40);
        EXPECT_GE(config.UPDATE_RATE_HZ, 50);
    }

    // Test switching requirements
    {
        FormalDataSourceSwitching switching(switching_config_);
        switching.initialize();

        auto verification = switching.performFormalVerification();
        EXPECT_TRUE(verification.dal_a_compliant);
        EXPECT_TRUE(verification.timing_constraints_met);
        EXPECT_LT(verification.worst_case_switch_time_ms, 200.0);
    }
}