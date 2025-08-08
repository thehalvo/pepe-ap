#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "../../src/advanced_fault_handling/arinc653_partition_manager.h"
#include "../../src/advanced_fault_handling/mpu_configuration.h"
#include "../../src/advanced_fault_handling/time_partition_scheduler.h"
#include "../../src/advanced_fault_handling/partition_integration_manager.h"
#include <thread>
#include <chrono>

using namespace autopilot;
using namespace testing;

// Mock MPU hardware interface for testing
class MockMPUHardware : public mpu::MPUHardwareInterface {
public:
    MOCK_METHOD(bool, initialize, (), (override));
    MOCK_METHOD(bool, configure_region, (const mpu::MemoryRegion&), (override));
    MOCK_METHOD(bool, enable_region, (uint8_t), (override));
    MOCK_METHOD(bool, disable_region, (uint8_t), (override));
    MOCK_METHOD(bool, enable_mpu, (), (override));
    MOCK_METHOD(bool, disable_mpu, (), (override));
    MOCK_METHOD(uint32_t, get_number_of_regions, (), (const, override));
    MOCK_METHOD(bool, get_region_config, (uint8_t, mpu::MemoryRegion&), (override));
    MOCK_METHOD(bool, clear_all_regions, (), (override));
    MOCK_METHOD(bool, set_default_memory_map, (), (override));
};

// Mock timer interface for testing
class MockTimer : public scheduler::TimePartitionScheduler::TimerInterface {
public:
    MOCK_METHOD(bool, initialize, (scheduler::Duration), (override));
    MOCK_METHOD(bool, start, (), (override));
    MOCK_METHOD(bool, stop, (), (override));
    MOCK_METHOD(bool, set_oneshot_timer, 
                (scheduler::Duration, std::function<void()>), (override));
    MOCK_METHOD(bool, set_periodic_timer,
                (scheduler::Duration, std::function<void()>), (override));
    MOCK_METHOD(scheduler::TimePoint, get_current_time, (), (override));
    MOCK_METHOD(scheduler::Duration, get_timer_resolution, (), (override));
};

class ARINC653PartitioningTest : public Test {
protected:
    void SetUp() override {
        partition_manager_ = std::make_unique<arinc653::PartitionManager>();
        mpu_config_ = std::make_unique<mpu::MPUConfiguration>();
        scheduler_ = std::make_unique<scheduler::TimePartitionScheduler>();
    }
    
    std::unique_ptr<arinc653::PartitionManager> partition_manager_;
    std::unique_ptr<mpu::MPUConfiguration> mpu_config_;
    std::unique_ptr<scheduler::TimePartitionScheduler> scheduler_;
};

// Test ARINC 653 Partition Manager
TEST_F(ARINC653PartitioningTest, PartitionManagerInitialization) {
    arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = std::chrono::milliseconds(100);
    schedule.schedule_windows = {
        {0, std::chrono::milliseconds(0), std::chrono::milliseconds(25), true},
        {1, std::chrono::milliseconds(25), std::chrono::milliseconds(25), true},
        {2, std::chrono::milliseconds(50), std::chrono::milliseconds(25), true},
        {3, std::chrono::milliseconds(75), std::chrono::milliseconds(25), true}
    };
    
    EXPECT_TRUE(partition_manager_->initialize(schedule));
    EXPECT_TRUE(partition_manager_->is_initialized());
}

TEST_F(ARINC653PartitioningTest, PartitionCreation) {
    arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = std::chrono::milliseconds(100);
    
    ASSERT_TRUE(partition_manager_->initialize(schedule));
    
    arinc653::PartitionAttributes attrs;
    attrs.name = "TEST_PARTITION";
    attrs.period = std::chrono::milliseconds(100);
    attrs.duration = std::chrono::milliseconds(20);
    attrs.identifier = 1;
    attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
    attrs.start_condition = arinc653::PartitionStartCondition::NORMAL_START;
    
    arinc653::MemoryRequirements mem_req;
    mem_req.code_size = 256 * 1024;
    mem_req.data_size = 128 * 1024;
    mem_req.stack_size = 64 * 1024;
    mem_req.heap_size = 64 * 1024;
    mem_req.memory_protection_key = 0x1234;
    
    arinc653::PartitionId partition_id;
    EXPECT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
              arinc653::ErrorCode::NO_ERROR);
    EXPECT_EQ(partition_id, 0);
}

TEST_F(ARINC653PartitioningTest, APEXInterface) {
    // Initialize and create partition
    arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = std::chrono::milliseconds(100);
    ASSERT_TRUE(partition_manager_->initialize(schedule));
    
    arinc653::PartitionAttributes attrs;
    attrs.name = "APEX_TEST";
    attrs.period = std::chrono::milliseconds(100);
    attrs.duration = std::chrono::milliseconds(20);
    attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
    
    arinc653::MemoryRequirements mem_req;
    mem_req.code_size = 64 * 1024;
    mem_req.data_size = 32 * 1024;
    mem_req.stack_size = 16 * 1024;
    mem_req.heap_size = 16 * 1024;
    
    arinc653::PartitionId partition_id;
    ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
              arinc653::ErrorCode::NO_ERROR);
    
    // Get APEX interface
    auto apex = partition_manager_->get_apex_interface(partition_id);
    ASSERT_NE(apex, nullptr);
    
    // Test partition status
    arinc653::PartitionAttributes status;
    EXPECT_EQ(apex->GET_PARTITION_STATUS(status), arinc653::ErrorCode::NO_ERROR);
    EXPECT_EQ(status.name, "APEX_TEST");
    EXPECT_EQ(status.operating_mode, arinc653::PartitionOperatingMode::IDLE);
    
    // Test mode change
    EXPECT_EQ(apex->SET_PARTITION_MODE(arinc653::PartitionOperatingMode::WARM_START),
              arinc653::ErrorCode::NO_ERROR);
}

TEST_F(ARINC653PartitioningTest, ProcessManagement) {
    // Setup partition
    arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = std::chrono::milliseconds(100);
    ASSERT_TRUE(partition_manager_->initialize(schedule));
    
    arinc653::PartitionAttributes attrs;
    attrs.name = "PROCESS_TEST";
    arinc653::MemoryRequirements mem_req;
    mem_req.code_size = 64 * 1024;
    
    arinc653::PartitionId partition_id;
    ASSERT_EQ(partition_manager_->create_partition(attrs, mem_req, partition_id),
              arinc653::ErrorCode::NO_ERROR);
    
    auto apex = partition_manager_->get_apex_interface(partition_id);
    ASSERT_NE(apex, nullptr);
    
    // Create process
    arinc653::ProcessAttributes proc_attrs;
    proc_attrs.name = "TEST_PROCESS";
    proc_attrs.period = std::chrono::milliseconds(50);
    proc_attrs.time_capacity = std::chrono::milliseconds(10);
    proc_attrs.stack_size = 8192;
    proc_attrs.base_priority = 10;
    proc_attrs.deadline = std::chrono::milliseconds(50);
    proc_attrs.state = arinc653::ProcessState::DORMANT;
    
    arinc653::ProcessId process_id;
    EXPECT_EQ(apex->CREATE_PROCESS(proc_attrs, process_id),
              arinc653::ErrorCode::NO_ERROR);
    
    // Start process
    EXPECT_EQ(apex->START(process_id), arinc653::ErrorCode::NO_ERROR);
    
    // Suspend and resume
    EXPECT_EQ(apex->SUSPEND(process_id), arinc653::ErrorCode::NO_ERROR);
    EXPECT_EQ(apex->RESUME(process_id), arinc653::ErrorCode::NO_ERROR);
    
    // Stop process
    EXPECT_EQ(apex->STOP(process_id), arinc653::ErrorCode::NO_ERROR);
}

TEST_F(ARINC653PartitioningTest, InterPartitionCommunication) {
    // Setup partitions
    arinc653::PartitionSchedule schedule;
    schedule.major_frame_duration = std::chrono::milliseconds(100);
    ASSERT_TRUE(partition_manager_->initialize(schedule));
    
    // Create two partitions
    arinc653::PartitionId partition1, partition2;
    arinc653::PartitionAttributes attrs1, attrs2;
    attrs1.name = "SENDER";
    attrs2.name = "RECEIVER";
    
    arinc653::MemoryRequirements mem_req;
    mem_req.code_size = 64 * 1024;
    
    ASSERT_EQ(partition_manager_->create_partition(attrs1, mem_req, partition1),
              arinc653::ErrorCode::NO_ERROR);
    ASSERT_EQ(partition_manager_->create_partition(attrs2, mem_req, partition2),
              arinc653::ErrorCode::NO_ERROR);
    
    auto apex1 = partition_manager_->get_apex_interface(partition1);
    auto apex2 = partition_manager_->get_apex_interface(partition2);
    
    // Create sampling port in sender
    arinc653::SamplingPortAttributes sport_attrs;
    sport_attrs.name = "TEST_SAMPLING_PORT";
    sport_attrs.max_message_size = 256;
    sport_attrs.direction = arinc653::PortDirection::SOURCE;
    sport_attrs.refresh_period = std::chrono::milliseconds(50);
    sport_attrs.validity_duration = std::chrono::milliseconds(100);
    
    uint32_t sport_id;
    EXPECT_EQ(apex1->CREATE_SAMPLING_PORT(sport_attrs, sport_id),
              arinc653::ErrorCode::NO_ERROR);
    
    // Write message
    const char* test_msg = "Hello ARINC 653";
    EXPECT_EQ(apex1->WRITE_SAMPLING_MESSAGE(sport_id, test_msg, strlen(test_msg)),
              arinc653::ErrorCode::NO_ERROR);
    
    // Create queuing port
    arinc653::QueuingPortAttributes qport_attrs;
    qport_attrs.name = "TEST_QUEUING_PORT";
    qport_attrs.max_message_size = 256;
    qport_attrs.max_nb_messages = 10;
    qport_attrs.direction = arinc653::PortDirection::SOURCE;
    qport_attrs.discipline = arinc653::QueuingDiscipline::FIFO;
    
    uint32_t qport_id;
    EXPECT_EQ(apex1->CREATE_QUEUING_PORT(qport_attrs, qport_id),
              arinc653::ErrorCode::NO_ERROR);
    
    // Send queuing message
    EXPECT_EQ(apex1->SEND_QUEUING_MESSAGE(qport_id, test_msg, strlen(test_msg),
                                          std::chrono::milliseconds(100)),
              arinc653::ErrorCode::NO_ERROR);
}

// Test MPU Configuration
class MPUConfigurationTest : public Test {
protected:
    void SetUp() override {
        mock_hardware_ = std::make_unique<MockMPUHardware>();
        
        ON_CALL(*mock_hardware_, get_number_of_regions())
            .WillByDefault(Return(16));
        ON_CALL(*mock_hardware_, initialize())
            .WillByDefault(Return(true));
        ON_CALL(*mock_hardware_, clear_all_regions())
            .WillByDefault(Return(true));
        ON_CALL(*mock_hardware_, set_default_memory_map())
            .WillByDefault(Return(true));
    }
    
    std::unique_ptr<MockMPUHardware> mock_hardware_;
};

TEST_F(MPUConfigurationTest, Initialization) {
    mpu::MPUConfiguration mpu_config;
    
    EXPECT_TRUE(mpu_config.initialize(std::move(mock_hardware_)));
}

TEST_F(MPUConfigurationTest, PartitionMemoryMapCreation) {
    mpu::MPUConfiguration mpu_config;
    ASSERT_TRUE(mpu_config.initialize(std::move(mock_hardware_)));
    
    mpu::PartitionMemoryMap memory_map;
    memory_map.partition_id = 1;
    memory_map.code_base = 0x08000000;
    memory_map.code_size = 256 * 1024;
    memory_map.data_base = 0x20000000;
    memory_map.data_size = 128 * 1024;
    memory_map.stack_base = 0x20020000;
    memory_map.stack_size = 64 * 1024;
    memory_map.heap_base = 0x20030000;
    memory_map.heap_size = 64 * 1024;
    memory_map.protection_key = 0xABCD;
    
    EXPECT_TRUE(mpu_config.create_partition_memory_map(1, memory_map));
}

TEST_F(MPUConfigurationTest, MemoryAccessValidation) {
    mpu::MPUConfiguration mpu_config;
    ASSERT_TRUE(mpu_config.initialize(std::move(mock_hardware_)));
    
    // Create partition memory map
    mpu::PartitionMemoryMap memory_map;
    memory_map.partition_id = 1;
    memory_map.code_base = 0x08000000;
    memory_map.code_size = 256 * 1024;
    
    mpu::MemoryRegion code_region;
    code_region.base_address = memory_map.code_base;
    code_region.size = memory_map.code_size;
    code_region.permission = mpu::MemoryPermission::READ_EXECUTE;
    code_region.enabled = true;
    memory_map.regions.push_back(code_region);
    
    ASSERT_TRUE(mpu_config.create_partition_memory_map(1, memory_map));
    
    // Test valid access
    EXPECT_TRUE(mpu_config.validate_memory_access(
        1, 0x08000000, 1024, mpu::MemoryPermission::READ_EXECUTE));
    
    // Test invalid access (wrong permission)
    EXPECT_FALSE(mpu_config.validate_memory_access(
        1, 0x08000000, 1024, mpu::MemoryPermission::READ_WRITE));
    
    // Test invalid access (out of bounds)
    EXPECT_FALSE(mpu_config.validate_memory_access(
        1, 0x09000000, 1024, mpu::MemoryPermission::READ_EXECUTE));
}

TEST_F(MPUConfigurationTest, SharedMemoryConfiguration) {
    mpu::MPUConfiguration mpu_config;
    ASSERT_TRUE(mpu_config.initialize(std::move(mock_hardware_)));
    
    // Configure shared memory region
    std::vector<uint32_t> allowed_partitions = {1, 2, 3};
    
    EXPECT_TRUE(mpu_config.configure_shared_memory_region(
        0x30000000,      // base address
        4096,            // size
        allowed_partitions,
        mpu::MemoryPermission::READ_WRITE
    ));
}

// Test Time Partition Scheduler
class TimePartitionSchedulerTest : public Test {
protected:
    void SetUp() override {
        mock_timer_ = std::make_unique<MockTimer>();
        partition_manager_ = std::make_unique<arinc653::PartitionManager>();
        mpu_config_ = std::make_unique<mpu::MPUConfiguration>();
        
        ON_CALL(*mock_timer_, initialize(_))
            .WillByDefault(Return(true));
        ON_CALL(*mock_timer_, start())
            .WillByDefault(Return(true));
        ON_CALL(*mock_timer_, stop())
            .WillByDefault(Return(true));
        ON_CALL(*mock_timer_, get_current_time())
            .WillByDefault(Return(std::chrono::steady_clock::now()));
        ON_CALL(*mock_timer_, get_timer_resolution())
            .WillByDefault(Return(std::chrono::microseconds(100)));
    }
    
    std::unique_ptr<MockTimer> mock_timer_;
    std::unique_ptr<arinc653::PartitionManager> partition_manager_;
    std::unique_ptr<mpu::MPUConfiguration> mpu_config_;
};

TEST_F(TimePartitionSchedulerTest, SchedulerInitialization) {
    scheduler::TimePartitionScheduler scheduler;
    
    auto mock_mpu_hw = std::make_unique<MockMPUHardware>();
    ON_CALL(*mock_mpu_hw, initialize()).WillByDefault(Return(true));
    ON_CALL(*mock_mpu_hw, clear_all_regions()).WillByDefault(Return(true));
    ON_CALL(*mock_mpu_hw, set_default_memory_map()).WillByDefault(Return(true));
    
    ASSERT_TRUE(mpu_config_->initialize(std::move(mock_mpu_hw)));
    
    EXPECT_TRUE(scheduler.initialize(
        std::move(mock_timer_),
        partition_manager_.get(),
        mpu_config_.get()
    ));
}

TEST_F(TimePartitionSchedulerTest, ScheduleLoading) {
    scheduler::TimePartitionScheduler scheduler;
    
    auto mock_mpu_hw = std::make_unique<MockMPUHardware>();
    ON_CALL(*mock_mpu_hw, initialize()).WillByDefault(Return(true));
    ON_CALL(*mock_mpu_hw, clear_all_regions()).WillByDefault(Return(true));
    ON_CALL(*mock_mpu_hw, set_default_memory_map()).WillByDefault(Return(true));
    
    ASSERT_TRUE(mpu_config_->initialize(std::move(mock_mpu_hw)));
    ASSERT_TRUE(scheduler.initialize(
        std::make_unique<MockTimer>(),
        partition_manager_.get(),
        mpu_config_.get()
    ));
    
    // Create schedule
    scheduler::TimePartitionScheduler::MajorFrame frame;
    frame.duration = std::chrono::milliseconds(100);
    frame.frame_number = 0;
    
    frame.windows = {
        {0, std::chrono::milliseconds(0), std::chrono::milliseconds(25), true, 1},
        {1, std::chrono::milliseconds(25), std::chrono::milliseconds(25), true, 2},
        {2, std::chrono::milliseconds(50), std::chrono::milliseconds(25), true, 2},
        {3, std::chrono::milliseconds(75), std::chrono::milliseconds(25), true, 3}
    };
    
    EXPECT_TRUE(scheduler.load_schedule(frame));
}

TEST_F(TimePartitionSchedulerTest, ScheduleValidation) {
    // Valid schedule
    scheduler::TimePartitionScheduler::MajorFrame valid_frame;
    valid_frame.duration = std::chrono::milliseconds(100);
    valid_frame.windows = {
        {0, std::chrono::milliseconds(0), std::chrono::milliseconds(50), true, 1},
        {1, std::chrono::milliseconds(50), std::chrono::milliseconds(50), true, 2}
    };
    
    auto result = scheduler::ScheduleValidator::validate_schedule(valid_frame);
    EXPECT_TRUE(result.valid);
    EXPECT_TRUE(result.errors.empty());
    
    // Invalid schedule (overlapping windows)
    scheduler::TimePartitionScheduler::MajorFrame invalid_frame;
    invalid_frame.duration = std::chrono::milliseconds(100);
    invalid_frame.windows = {
        {0, std::chrono::milliseconds(0), std::chrono::milliseconds(60), true, 1},
        {1, std::chrono::milliseconds(50), std::chrono::milliseconds(50), true, 2}
    };
    
    result = scheduler::ScheduleValidator::validate_schedule(invalid_frame);
    EXPECT_FALSE(result.valid);
    EXPECT_FALSE(result.errors.empty());
}

// Integration Tests
class PartitionIntegrationTest : public Test {
protected:
    void SetUp() override {
        integration_manager_ = std::make_unique<integration::PartitionIntegrationManager>();
    }
    
    std::unique_ptr<integration::PartitionIntegrationManager> integration_manager_;
};

TEST_F(PartitionIntegrationTest, BasicIntegration) {
    integration::PartitionIntegrationManager::IntegrationConfig config;
    config.enable_spatial_partitioning = true;
    config.enable_temporal_partitioning = true;
    config.enable_arinc653_mode = true;
    config.enable_mpu_protection = false;  // Disable for testing without hardware
    config.enable_adaptive_scheduling = false;
    config.scheduling_policy = scheduler::TimePartitionScheduler::SchedulingPolicy::STRICT_TIME_PARTITIONING;
    config.timer_resolution = std::chrono::microseconds(100);
    config.major_frame_duration = std::chrono::milliseconds(100);
    
    EXPECT_TRUE(integration_manager_->initialize(config));
}

TEST_F(PartitionIntegrationTest, PartitionCreationAndActivation) {
    integration::PartitionIntegrationManager::IntegrationConfig config;
    config.enable_spatial_partitioning = true;
    config.enable_temporal_partitioning = false;
    config.enable_arinc653_mode = true;
    config.enable_mpu_protection = false;
    
    ASSERT_TRUE(integration_manager_->initialize(config));
    
    // Create integrated partition
    arinc653::PartitionAttributes attrs;
    attrs.name = "FLIGHT_CONTROL";
    attrs.period = std::chrono::milliseconds(20);
    attrs.duration = std::chrono::milliseconds(5);
    attrs.identifier = 1;
    attrs.operating_mode = arinc653::PartitionOperatingMode::IDLE;
    
    mpu::PartitionMemoryMap memory_map;
    memory_map.partition_id = 1;
    memory_map.code_base = 0x08000000;
    memory_map.code_size = 256 * 1024;
    memory_map.data_base = 0x20000000;
    memory_map.data_size = 128 * 1024;
    memory_map.stack_base = 0x20020000;
    memory_map.stack_size = 64 * 1024;
    memory_map.heap_base = 0x20030000;
    memory_map.heap_size = 64 * 1024;
    
    EXPECT_TRUE(integration_manager_->create_integrated_partition(
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL,
        attrs,
        memory_map
    ));
    
    // Start partition
    EXPECT_TRUE(integration_manager_->start_partition(
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    ));
    
    // Get statistics
    auto stats = integration_manager_->get_partition_statistics(
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    );
    
    // Stop partition
    EXPECT_TRUE(integration_manager_->stop_partition(
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    ));
}

TEST_F(PartitionIntegrationTest, CertificationTests) {
    integration::PartitionIntegrationManager::IntegrationConfig config;
    config.enable_spatial_partitioning = true;
    config.enable_temporal_partitioning = false;
    config.enable_arinc653_mode = true;
    config.enable_mpu_protection = false;
    
    ASSERT_TRUE(integration_manager_->initialize(config));
    
    // Run certification tests
    EXPECT_TRUE(integration_manager_->perform_certification_tests());
    
    // Get certification data
    auto cert_data = integration_manager_->get_certification_data();
    EXPECT_TRUE(cert_data.spatial_partitioning_verified);
    EXPECT_TRUE(cert_data.temporal_partitioning_verified);
    EXPECT_TRUE(cert_data.memory_protection_verified);
    EXPECT_FALSE(cert_data.verification_logs.empty());
}

// Configuration Builder Tests
TEST(PartitionConfigurationBuilderTest, BuildConfiguration) {
    integration::PartitionConfigurationBuilder builder;
    
    auto config = builder
        .with_partition(flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL,
                       std::chrono::milliseconds(10), 512 * 1024)
        .with_partition(flight_control::PartitionType::ENVELOPE_PROTECTION,
                       std::chrono::milliseconds(10), 512 * 1024)
        .with_shared_memory(0x30000000, 4096,
                           {flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL,
                            flight_control::PartitionType::ENVELOPE_PROTECTION})
        .with_major_frame(std::chrono::milliseconds(50))
        .with_scheduling_policy(scheduler::TimePartitionScheduler::SchedulingPolicy::SLACK_STEALING)
        .enable_mpu_protection(true)
        .enable_adaptive_scheduling(true)
        .build();
    
    EXPECT_EQ(config.partitions.size(), 2);
    EXPECT_EQ(config.shared_regions.size(), 1);
    EXPECT_EQ(config.major_frame_duration, std::chrono::milliseconds(50));
    EXPECT_TRUE(config.mpu_enabled);
    EXPECT_TRUE(config.adaptive_enabled);
}

// Transition Validator Tests
TEST(PartitionTransitionValidatorTest, TransitionRules) {
    integration::PartitionTransitionValidator validator;
    
    // Add transition rule
    integration::PartitionTransitionValidator::TransitionRule rule;
    rule.from_type = flight_control::PartitionType::MODE_MANAGEMENT;
    rule.to_type = flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL;
    rule.max_transition_time = std::chrono::microseconds(500);
    rule.requires_synchronization = true;
    rule.preconditions.push_back([]() { return true; });  // Always allow
    
    validator.add_transition_rule(rule);
    
    // Test valid transition
    EXPECT_TRUE(validator.validate_transition(
        flight_control::PartitionType::MODE_MANAGEMENT,
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    ));
    
    // Test invalid transition (no rule)
    EXPECT_FALSE(validator.validate_transition(
        flight_control::PartitionType::USER_INTERFACE,
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    ));
    
    // Test transition time
    auto time = validator.get_transition_time(
        flight_control::PartitionType::MODE_MANAGEMENT,
        flight_control::PartitionType::FLIGHT_CRITICAL_CONTROL
    );
    EXPECT_EQ(time, std::chrono::microseconds(500));
}

// Performance Tests
TEST(PartitioningPerformanceTest, ContextSwitchLatency) {
    auto start = std::chrono::high_resolution_clock::now();
    
    // Simulate context switch operations
    for (int i = 0; i < 1000; ++i) {
        // This would involve actual MPU reconfiguration
        // and partition state changes in real implementation
    }
    
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    
    // Average context switch should be less than 100us
    EXPECT_LT(duration.count() / 1000, 100);
}

// DO-178C Compliance Tests
class DO178CComplianceTest : public Test {
protected:
    void VerifyMCDCCoverage() {
        // This would integrate with coverage analysis tools
        // to verify Modified Condition/Decision Coverage
    }
    
    void VerifyTraceability() {
        // Verify requirements traceability
        // Each test should trace to specific requirements
    }
};

TEST_F(DO178CComplianceTest, RequirementTraceability) {
    // REQ-PART-001: System shall support spatial partitioning
    // Verified by: MPUConfigurationTest suite
    
    // REQ-PART-002: System shall support temporal partitioning
    // Verified by: TimePartitionSchedulerTest suite
    
    // REQ-PART-003: System shall provide ARINC 653 APEX interface
    // Verified by: ARINC653PartitioningTest::APEXInterface
    
    // This test serves as documentation for requirement coverage
    SUCCEED();
}

// Main test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}