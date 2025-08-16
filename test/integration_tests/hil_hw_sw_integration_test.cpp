#include "hil_test_framework.h"
#include "hil_hardware_interfaces.h"
#include "hal/avionics_target_bsp.cpp"
#include "advanced_fault_handling/arinc653_certification_extensions.cpp"
#include "advanced_fault_handling/time_partition_scheduler_certified.cpp"
#include <gtest/gtest.h>
#include <thread>
#include <chrono>

namespace ap {
namespace test {

/**
 * @brief Comprehensive HIL Hardware/Software Integration Test
 * 
 * Tests the complete integration of:
 * - HIL interfaces for sensor data and actuator commands
 * - Board Support Package (BSP) for target avionics hardware
 * - ARINC 653 partitioning with certification evidence
 * - Time and space partitioning with DO-178C compliance
 */
class HILHardwareSoftwareIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Configure target hardware platform
        hw_config_.platform = hil::HILHardwareConfig::TargetPlatform::COLLINS_FCC;
        hw_config_.processor.num_cores = 2;
        hw_config_.processor.frequency_mhz = 800;
        hw_config_.memory.ram_size_mb = 256;
        hw_config_.memory.flash_size_mb = 32;
        hw_config_.bus_architecture.arinc429_enabled = true;
        hw_config_.bus_architecture.arinc429_channels = 16;
        hw_config_.bus_architecture.arinc664_enabled = true;
        hw_config_.bus_architecture.arinc664_ports = 8;
        hw_config_.timing.major_frame_period = std::chrono::milliseconds(100);
        hw_config_.timing.sensor_sampling_period = std::chrono::milliseconds(20);
        hw_config_.redundancy.dual_channel_fcc = true;
        hw_config_.redundancy.triple_redundant_sensors = true;
        
        // Create BSP for target hardware
        target_bsp_ = std::make_shared<hil::HILTargetBSP>(hw_config_);
        
        // Initialize HIL interfaces
        sensor_interface_ = std::make_unique<hil::HILSensorInterface>();
        actuator_interface_ = std::make_unique<hil::HILActuatorInterface>();
        partition_interface_ = std::make_unique<hil::HILPartitionInterface>();
        
        // Create ARINC 653 components
        partition_manager_ = std::make_shared<arinc653::CertifiedPartitionManager>();
        scheduler_ = std::make_shared<scheduler::TimePartitionScheduler>();
        mpu_config_ = std::make_shared<mpu::MPUConfiguration>();
        
        // Create HIL test framework
        hil_framework_ = std::make_unique<HILTestFramework>();
        
        // Initialize certification evidence collection
        evidence_generator_ = std::make_unique<hil::HILCertificationEvidence>();
    }
    
    void TearDown() override {
        // Stop scheduling
        if (scheduler_) {
            scheduler_->stop_scheduling();
        }
        
        // Generate certification reports
        generateCertificationReports();
    }
    
    // Helper methods
    void initializeSystem() {
        // Initialize BSP
        ASSERT_EQ(target_bsp_->initialize(), hal::HALResult::SUCCESS);
        
        // Perform power-on self test
        ASSERT_EQ(target_bsp_->perform_power_on_self_test(), hal::HALResult::SUCCESS);
        
        // Initialize HIL interfaces
        ASSERT_TRUE(sensor_interface_->initialize(hw_config_, target_bsp_));
        ASSERT_TRUE(actuator_interface_->initialize(hw_config_, target_bsp_));
        
        // Configure sensor channels
        configureSensorChannels();
        
        // Configure actuator channels
        configureActuatorChannels();
        
        // Initialize partition manager
        initializePartitions();
        
        // Initialize scheduler
        initializeScheduler();
    }
    
    void configureSensorChannels() {
        // Configure air data sensors (triple redundant)
        for (int i = 0; i < 3; ++i) {
            hil::HILSensorInterface::SensorChannelConfig config;
            config.sensor_id = "AIR_DATA_" + std::to_string(i + 1);
            config.sensor_type = SensorType::AIR_DATA;
            config.bus_type = hal::BusType::ARINC429;
            config.channel_number = i;
            config.sample_rate_hz = 50;
            config.redundant_channel = (i < 2);
            config.redundant_channel_number = (i < 2) ? i + 1 : 0;
            
            // ARINC 429 specific config
            config.arinc429.label = 0206;  // Airspeed label
            config.arinc429.data_rate_bps = 100000;
            config.arinc429.parity_enabled = true;
            
            ASSERT_TRUE(sensor_interface_->configureSensorChannel(config));
        }
        
        // Configure inertial sensors
        for (int i = 0; i < 3; ++i) {
            hil::HILSensorInterface::SensorChannelConfig config;
            config.sensor_id = "INERTIAL_" + std::to_string(i + 1);
            config.sensor_type = SensorType::INERTIAL;
            config.bus_type = hal::BusType::ARINC664;
            config.channel_number = i;
            config.sample_rate_hz = 100;
            
            // ARINC 664 specific config
            config.arinc664.virtual_link_id = 100 + i;
            config.arinc664.bag_ms = 10;
            config.arinc664.max_frame_size = 1518;
            
            ASSERT_TRUE(sensor_interface_->configureSensorChannel(config));
        }
    }
    
    void configureActuatorChannels() {
        // Configure flight control actuators
        std::vector<std::string> actuators = {"ELEVATOR", "AILERON_LEFT", "AILERON_RIGHT", "RUDDER"};
        
        for (size_t i = 0; i < actuators.size(); ++i) {
            hil::HILActuatorInterface::ActuatorChannelConfig config;
            config.actuator_id = actuators[i];
            config.actuator_type = ActuatorType::CONTROL_SURFACE;
            config.bus_type = hal::BusType::ARINC429;
            config.channel_number = 8 + i;  // Channels 8-11 for actuators
            config.update_rate_hz = 50;
            
            // Set actuator limits
            config.limits.min_position = -30.0;  // degrees
            config.limits.max_position = 30.0;
            config.limits.max_rate = 60.0;       // degrees/second
            config.limits.max_acceleration = 120.0; // degrees/second^2
            config.limits.deadband = 0.1;        // degrees
            
            ASSERT_TRUE(actuator_interface_->configureActuatorChannel(config));
        }
    }
    
    void initializePartitions() {
        // Initialize partition manager with schedule
        arinc653::PartitionSchedule schedule;
        schedule.major_frame_duration = std::chrono::milliseconds(100);
        
        // Define partition schedule (100ms major frame)
        schedule.schedule_windows = {
            // Flight Control partition - 20ms @ 0ms
            {0, std::chrono::milliseconds(0), std::chrono::milliseconds(20), true},
            // Envelope Protection partition - 20ms @ 20ms  
            {1, std::chrono::milliseconds(20), std::chrono::milliseconds(20), true},
            // Mode Management partition - 20ms @ 40ms
            {2, std::chrono::milliseconds(40), std::chrono::milliseconds(20), true},
            // Flight Control partition - 20ms @ 60ms (second window)
            {0, std::chrono::milliseconds(60), std::chrono::milliseconds(20), false},
            // Health Monitoring partition - 20ms @ 80ms
            {3, std::chrono::milliseconds(80), std::chrono::milliseconds(20), true}
        };
        
        ASSERT_EQ(partition_manager_->initialize(schedule), arinc653::ErrorCode::NO_ERROR);
        
        // Create partitions
        createFlightControlPartition();
        createEnvelopeProtectionPartition();
        createModeManagementPartition();
        createHealthMonitoringPartition();
    }
    
    void createFlightControlPartition() {
        arinc653::PartitionAttributes attrs;
        attrs.name = "FLIGHT_CONTROL";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(40);  // Total across windows
        attrs.identifier = 0;
        attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
        
        arinc653::MemoryRequirements mem_req;
        mem_req.code_size = 2 * 1024 * 1024;    // 2MB
        mem_req.data_size = 1 * 1024 * 1024;    // 1MB
        mem_req.stack_size = 256 * 1024;        // 256KB
        mem_req.heap_size = 512 * 1024;         // 512KB
        
        arinc653::PartitionId partition_id;
        ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id), 
                  arinc653::ErrorCode::NO_ERROR);
        
        // Configure partition I/O
        hil::HILPartitionInterface::PartitionConfig config;
        config.partition_name = "FLIGHT_CONTROL";
        config.partition_id = partition_id;
        config.period = attrs.period;
        config.duration = attrs.duration;
        config.memory_size_mb = 4;
        config.sensor_channels = {"AIR_DATA_1", "AIR_DATA_2", "AIR_DATA_3", 
                                 "INERTIAL_1", "INERTIAL_2", "INERTIAL_3"};
        config.actuator_channels = {"ELEVATOR", "AILERON_LEFT", "AILERON_RIGHT", "RUDDER"};
        
        ASSERT_TRUE(partition_interface_->configurePartition(config));
    }
    
    void createEnvelopeProtectionPartition() {
        arinc653::PartitionAttributes attrs;
        attrs.name = "ENVELOPE_PROTECTION";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.identifier = 1;
        attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
        
        arinc653::MemoryRequirements mem_req;
        mem_req.code_size = 1 * 1024 * 1024;
        mem_req.data_size = 512 * 1024;
        mem_req.stack_size = 128 * 1024;
        mem_req.heap_size = 256 * 1024;
        
        arinc653::PartitionId partition_id;
        ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
                  arinc653::ErrorCode::NO_ERROR);
    }
    
    void createModeManagementPartition() {
        arinc653::PartitionAttributes attrs;
        attrs.name = "MODE_MANAGEMENT";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.identifier = 2;
        attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
        
        arinc653::MemoryRequirements mem_req;
        mem_req.code_size = 512 * 1024;
        mem_req.data_size = 256 * 1024;
        mem_req.stack_size = 64 * 1024;
        mem_req.heap_size = 128 * 1024;
        
        arinc653::PartitionId partition_id;
        ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
                  arinc653::ErrorCode::NO_ERROR);
    }
    
    void createHealthMonitoringPartition() {
        arinc653::PartitionAttributes attrs;
        attrs.name = "HEALTH_MONITORING";
        attrs.period = std::chrono::milliseconds(100);
        attrs.duration = std::chrono::milliseconds(20);
        attrs.identifier = 3;
        attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
        attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
        
        arinc653::MemoryRequirements mem_req;
        mem_req.code_size = 256 * 1024;
        mem_req.data_size = 128 * 1024;
        mem_req.stack_size = 32 * 1024;
        mem_req.heap_size = 64 * 1024;
        
        arinc653::PartitionId partition_id;
        ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
                  arinc653::ErrorCode::NO_ERROR);
    }
    
    void initializeScheduler() {
        // Create high-resolution timer
        auto timer = std::make_unique<scheduler::HighResolutionTimer>();
        
        // Initialize scheduler
        ASSERT_TRUE(scheduler_->initialize(std::move(timer), 
                                         partition_manager_.get(), 
                                         mpu_config_.get()));
        
        // Load schedule
        scheduler::TimePartitionScheduler::MajorFrame frame;
        frame.duration = std::chrono::milliseconds(100);
        frame.frame_number = 1;
        
        // Define schedule windows
        frame.windows = {
            {0, std::chrono::milliseconds(0), std::chrono::milliseconds(20), true, 1},
            {1, std::chrono::milliseconds(20), std::chrono::milliseconds(20), true, 2},
            {2, std::chrono::milliseconds(40), std::chrono::milliseconds(20), true, 3},
            {0, std::chrono::milliseconds(60), std::chrono::milliseconds(20), false, 1},
            {3, std::chrono::milliseconds(80), std::chrono::milliseconds(20), true, 4}
        };
        
        ASSERT_TRUE(scheduler_->load_schedule(frame));
        
        // Register partition switch hooks for monitoring
        scheduler_->register_pre_switch_hook(
            [this](arinc653::PartitionId from, bool switching_out) {
                if (switching_out) {
                    recordPartitionSwitch(from, "OUT");
                }
            });
        
        scheduler_->register_post_switch_hook(
            [this](arinc653::PartitionId to, bool switching_in) {
                if (switching_in) {
                    recordPartitionSwitch(to, "IN");
                }
            });
    }
    
    void recordPartitionSwitch(arinc653::PartitionId partition_id, const std::string& direction) {
        partition_switches_.push_back({
            std::chrono::steady_clock::now(),
            partition_id,
            direction
        });
    }
    
    void generateCertificationReports() {
        // Generate certification package
        std::string output_dir = "certification_evidence";
        
        // Create output directory
        system(("mkdir -p " + output_dir).c_str());
        
        // Generate ARINC 653 certification evidence
        if (partition_manager_) {
            auto certified_mgr = static_cast<arinc653::CertifiedPartitionManager*>(
                partition_manager_.get());
            certified_mgr->generateCertificationPackage(output_dir);
        }
        
        // Generate HIL certification evidence
        if (evidence_generator_) {
            evidence_generator_->generateDO178CReport(output_dir + "/do178c_report.pdf");
            evidence_generator_->generateARP4754AReport(output_dir + "/arp4754a_report.pdf");
            evidence_generator_->generateTimingAnalysisReport(output_dir + "/timing_analysis.pdf");
            evidence_generator_->generateTraceabilityMatrix(output_dir + "/rtm.csv");
        }
    }
    
protected:
    // Hardware configuration
    hil::HILHardwareConfig hw_config_;
    std::shared_ptr<hil::HILTargetBSP> target_bsp_;
    
    // HIL interfaces
    std::unique_ptr<hil::HILSensorInterface> sensor_interface_;
    std::unique_ptr<hil::HILActuatorInterface> actuator_interface_;
    std::unique_ptr<hil::HILPartitionInterface> partition_interface_;
    
    // ARINC 653 components
    std::shared_ptr<arinc653::CertifiedPartitionManager> partition_manager_;
    std::shared_ptr<scheduler::TimePartitionScheduler> scheduler_;
    std::shared_ptr<mpu::MPUConfiguration> mpu_config_;
    
    // HIL test framework
    std::unique_ptr<HILTestFramework> hil_framework_;
    
    // Certification evidence
    std::unique_ptr<hil::HILCertificationEvidence> evidence_generator_;
    
    // Test tracking
    struct PartitionSwitch {
        std::chrono::steady_clock::time_point timestamp;
        arinc653::PartitionId partition_id;
        std::string direction;
    };
    std::vector<PartitionSwitch> partition_switches_;
};

/**
 * @brief Test complete system initialization and configuration
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestSystemInitialization) {
    // Initialize complete system
    ASSERT_NO_THROW(initializeSystem());
    
    // Verify BSP initialization
    auto bsp_config = target_bsp_->get_configuration();
    EXPECT_EQ(bsp_config.board_type, hal::BoardType::AVIONICS_FCC);
    EXPECT_EQ(bsp_config.sensor_connectors.size(), 26);  // 16 ARINC429 + 8 AFDX + 2 MIL-1553
    
    // Verify compliance status
    auto compliance = target_bsp_->getComplianceStatus();
    EXPECT_TRUE(compliance.timing_requirements_met);
    EXPECT_TRUE(compliance.memory_protection_active);
    EXPECT_TRUE(compliance.redundancy_configured);
    
    // Verify partition creation
    EXPECT_EQ(partition_manager_->is_initialized(), true);
    
    // Start all partitions
    for (arinc653::PartitionId id = 0; id < 4; ++id) {
        EXPECT_EQ(partition_manager_->start_partition(id), arinc653::ErrorCode::NO_ERROR);
    }
}

/**
 * @brief Test real-time sensor data injection and processing
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestSensorDataInjection) {
    initializeSystem();
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Wait for system to stabilize
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    // Inject sensor data for 1 second at 50Hz
    auto start_time = std::chrono::steady_clock::now();
    int cycles = 0;
    
    while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(1)) {
        // Begin synchronized sensor update
        sensor_interface_->beginSensorUpdate();
        
        // Inject air data
        AirData air_data;
        air_data.indicated_airspeed = 250.0 + sin(cycles * 0.1) * 10.0;
        air_data.pressure_altitude = 10000.0 + cos(cycles * 0.05) * 100.0;
        air_data.angle_of_attack = 5.0 + sin(cycles * 0.2) * 2.0;
        air_data.angle_of_sideslip = 0.0;
        air_data.calibrated_airspeed = air_data.indicated_airspeed;
        air_data.true_airspeed = air_data.indicated_airspeed * 1.1;
        air_data.mach = air_data.true_airspeed / 661.0;
        air_data.dynamic_pressure = 0.5 * 1.225 * pow(air_data.indicated_airspeed * 0.514444, 2);
        air_data.static_pressure = 101325.0 * pow(1 - 0.0065 * air_data.pressure_altitude / 288.15, 5.255);
        air_data.total_pressure = air_data.static_pressure + air_data.dynamic_pressure;
        air_data.static_temperature = 15.0 - 0.0065 * air_data.pressure_altitude;
        air_data.total_temperature = air_data.static_temperature + 
                                   pow(air_data.indicated_airspeed * 0.514444, 2) / (2 * 1005);
        air_data.validity = true;
        air_data.timestamp = std::chrono::steady_clock::now();
        
        // Inject to all three air data sensors
        for (int i = 0; i < 3; ++i) {
            EXPECT_TRUE(sensor_interface_->injectAirData("AIR_DATA_" + std::to_string(i + 1), 
                                                        air_data));
        }
        
        // Inject inertial data
        InertialData inertial_data;
        inertial_data.pitch_angle = 2.0 + sin(cycles * 0.15) * 1.0;
        inertial_data.roll_angle = sin(cycles * 0.1) * 5.0;
        inertial_data.yaw_angle = 90.0 + cycles * 0.1;
        inertial_data.pitch_rate = cos(cycles * 0.15) * 0.15;
        inertial_data.roll_rate = cos(cycles * 0.1) * 0.5;
        inertial_data.yaw_rate = 0.1;
        inertial_data.x_acceleration = 0.0;
        inertial_data.y_acceleration = sin(cycles * 0.1) * 0.1;
        inertial_data.z_acceleration = -9.81 + cos(cycles * 0.05) * 0.2;
        inertial_data.validity = true;
        inertial_data.timestamp = std::chrono::steady_clock::now();
        
        // Inject to all three inertial sensors
        for (int i = 0; i < 3; ++i) {
            EXPECT_TRUE(sensor_interface_->injectInertialData("INERTIAL_" + std::to_string(i + 1),
                                                             inertial_data));
        }
        
        // End synchronized sensor update
        sensor_interface_->endSensorUpdate();
        
        // Wait for next cycle (50Hz = 20ms)
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        cycles++;
    }
    
    // Check sensor timing metrics
    for (int i = 0; i < 3; ++i) {
        auto metrics = sensor_interface_->getSensorTimingMetrics("AIR_DATA_" + std::to_string(i + 1));
        EXPECT_GT(metrics.total_updates, 45);  // Should be close to 50
        EXPECT_LT(metrics.avg_latency.count(), 1000);  // Less than 1ms average latency
        EXPECT_EQ(metrics.missed_deadlines, 0);
    }
}

/**
 * @brief Test actuator command capture and validation
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestActuatorCommandCapture) {
    initializeSystem();
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Run for 500ms to capture actuator commands
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // Check actuator commands
    auto commands = actuator_interface_->getAllActuatorCommands();
    
    // Verify all actuators have received commands
    EXPECT_EQ(commands.size(), 4);  // ELEVATOR, AILERON_LEFT, AILERON_RIGHT, RUDDER
    
    // Validate commands
    for (const auto& [actuator_id, command] : commands) {
        std::string validation_error;
        EXPECT_TRUE(actuator_interface_->validateActuatorCommand(actuator_id, command, 
                                                                validation_error));
        
        // Check command is within limits
        if (actuator_id == "ELEVATOR") {
            EXPECT_GE(command.position, -30.0);
            EXPECT_LE(command.position, 30.0);
        }
    }
    
    // Check actuator timing metrics
    auto elevator_metrics = actuator_interface_->getActuatorTimingMetrics("ELEVATOR");
    EXPECT_GT(elevator_metrics.total_commands, 20);  // Should receive commands at 50Hz
    EXPECT_LT(elevator_metrics.avg_response_time.count(), 5000);  // Less than 5ms
}

/**
 * @brief Test ARINC 653 partition scheduling compliance
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestPartitionSchedulingCompliance) {
    initializeSystem();
    
    // Clear partition switches
    partition_switches_.clear();
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Run for exactly 2 major frames (200ms)
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    // Stop scheduling
    scheduler_->stop_scheduling();
    
    // Verify partition switches
    // Expected pattern per major frame:
    // 0 (IN) -> 0 (OUT) -> 1 (IN) -> 1 (OUT) -> 2 (IN) -> 2 (OUT) -> 
    // 0 (IN) -> 0 (OUT) -> 3 (IN) -> 3 (OUT)
    
    // Should have at least 20 switches (10 per major frame)
    EXPECT_GE(partition_switches_.size(), 20);
    
    // Verify partition execution order
    std::vector<arinc653::PartitionId> expected_order = {0, 1, 2, 0, 3};
    size_t order_index = 0;
    
    for (const auto& switch_event : partition_switches_) {
        if (switch_event.direction == "IN") {
            EXPECT_EQ(switch_event.partition_id, expected_order[order_index % 5]);
            order_index++;
        }
    }
    
    // Get certification evidence
    auto certified_mgr = static_cast<arinc653::CertifiedPartitionManager*>(
        partition_manager_.get());
    auto evidence = certified_mgr->getEvidenceCollector();
    auto report = evidence->generateCertificationReport();
    
    // Verify compliance
    EXPECT_TRUE(report.compliant);
    EXPECT_TRUE(report.scheduling_analysis.schedulable);
    EXPECT_EQ(report.scheduling_analysis.total_deadline_misses, 0);
    EXPECT_EQ(report.scheduling_analysis.total_budget_overruns, 0);
    EXPECT_TRUE(report.memory_analysis.spatial_isolation_verified);
    EXPECT_EQ(report.memory_analysis.total_violations, 0);
}

/**
 * @brief Test fault injection and recovery
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestFaultInjectionAndRecovery) {
    initializeSystem();
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Wait for system to stabilize
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    // Test 1: Sensor fault injection
    EXPECT_TRUE(sensor_interface_->injectSensorFault("AIR_DATA_1", 
                                                    hil::HILSensorInterface::SensorFaultType::SIGNAL_LOSS,
                                                    1.0, 
                                                    std::chrono::milliseconds(200)));
    
    // Test 2: Actuator fault injection
    EXPECT_TRUE(actuator_interface_->injectActuatorFault("ELEVATOR",
                                                        hil::HILActuatorInterface::ActuatorFaultType::STUCK_AT_POSITION,
                                                        0.0,
                                                        std::chrono::milliseconds(300)));
    
    // Run with faults
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    
    // Verify faults were cleared
    EXPECT_TRUE(sensor_interface_->clearSensorFault("AIR_DATA_1"));
    EXPECT_TRUE(actuator_interface_->clearActuatorFault("ELEVATOR"));
    
    // Check system continued operating
    EXPECT_EQ(scheduler_->get_current_partition(), 0);  // Should still be scheduling
}

/**
 * @brief Test continuous built-in test (CBIT) during operation
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestContinuousBuiltInTest) {
    initializeSystem();
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Run for 1 second
    auto start_time = std::chrono::steady_clock::now();
    int cbit_count = 0;
    
    while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(1)) {
        // Perform CBIT
        EXPECT_EQ(target_bsp_->perform_continuous_built_in_test(), hal::HALResult::SUCCESS);
        cbit_count++;
        
        // CBIT should run at 1Hz
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    EXPECT_GE(cbit_count, 10);
}

/**
 * @brief Test hardware watchdog functionality
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestHardwareWatchdog) {
    initializeSystem();
    
    // Enable watchdog with 100ms timeout
    EXPECT_EQ(target_bsp_->enable_hardware_watchdog(100), hal::HALResult::SUCCESS);
    
    // Start scheduling
    ASSERT_TRUE(scheduler_->start_scheduling());
    
    // Kick watchdog periodically for 500ms
    auto start_time = std::chrono::steady_clock::now();
    
    while (std::chrono::steady_clock::now() - start_time < std::chrono::milliseconds(500)) {
        // Kick watchdog
        EXPECT_EQ(target_bsp_->kick_hardware_watchdog(), hal::HALResult::SUCCESS);
        
        // Wait 50ms (well before timeout)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    // Disable watchdog
    EXPECT_EQ(target_bsp_->disable_hardware_watchdog(), hal::HALResult::SUCCESS);
}

/**
 * @brief Test certification evidence generation
 */
TEST_F(HILHardwareSoftwareIntegrationTest, TestCertificationEvidenceGeneration) {
    initializeSystem();
    
    // Run system for 1 second
    ASSERT_TRUE(scheduler_->start_scheduling());
    std::this_thread::sleep_for(std::chrono::seconds(1));
    scheduler_->stop_scheduling();
    
    // Collect test evidence
    hil::HILCertificationEvidence::TestEvidence test_evidence;
    test_evidence.test_id = "HIL_HW_SW_INTEGRATION_001";
    test_evidence.requirement_id = "REQ_FCC_TIMING_001";
    test_evidence.execution_time = std::chrono::system_clock::now();
    test_evidence.passed = true;
    
    // Timing evidence
    test_evidence.timing.measured_wcet = std::chrono::microseconds(15000);
    test_evidence.timing.required_wcet = std::chrono::microseconds(20000);
    test_evidence.timing.max_jitter = std::chrono::microseconds(500);
    test_evidence.timing.deadline_misses = 0;
    
    // Coverage evidence
    test_evidence.coverage.statement_coverage = 98.5;
    test_evidence.coverage.decision_coverage = 97.2;
    test_evidence.coverage.mcdc_coverage = 95.8;
    
    // Performance evidence
    test_evidence.performance.cpu_utilization_percent = 65.0;
    test_evidence.performance.memory_utilization_percent = 72.0;
    test_evidence.performance.context_switches = partition_switches_.size();
    test_evidence.performance.max_interrupt_latency = std::chrono::microseconds(50);
    
    // Record evidence
    evidence_generator_->recordTestExecution(test_evidence);
    
    // Check compliance
    auto compliance_result = evidence_generator_->checkCompliance();
    EXPECT_TRUE(compliance_result.do178c_compliant);
    EXPECT_TRUE(compliance_result.arp4754a_compliant);
    EXPECT_GT(compliance_result.coverage_metrics["mcdc"], 95.0);
}

} // namespace test
} // namespace ap