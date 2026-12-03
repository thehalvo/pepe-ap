/**
 * @file fcc_memory_protection_test.cpp
 * @brief Unit tests for DR-FCC-05 Runtime Memory Protection Enforcement
 *
 * Tests the FCCMemoryProtectionController implementation to ensure compliance
 * with DR-FCC-05 requirements for runtime memory protection in the FCC.
 *
 * DO-178C DAL-A Test Coverage:
 * - Memory region configuration
 * - MPU initialization and enabling
 * - Violation detection and handling
 * - Failsafe triggering on critical violations
 * - Certification evidence generation
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fcc_memory_protection_controller.h"
#include "flight_control_computer.h"
#include "hal/memory_protection.h"
#include "hal/platform/platform_hal.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace ap;
using namespace autopilot::hal;
using namespace testing;

/**
 * @brief Mock Memory Protection Unit for testing
 */
class MockMemoryProtectionUnit : public MemoryProtectionUnit {
public:
    MOCK_METHOD(HALResult, initialize, (), (override));
    MOCK_METHOD(HALResult, shutdown, (), (override));
    MOCK_METHOD(HALResult, reset, (), (override));

    MOCK_METHOD(HALResult, configure_region, (const RegionConfig& config), (override));
    MOCK_METHOD(HALResult, enable_region, (uint32_t region_number), (override));
    MOCK_METHOD(HALResult, disable_region, (uint32_t region_number), (override));
    MOCK_METHOD(RegionConfig, get_region_config, (uint32_t region_number), (const, override));

    MOCK_METHOD(uint32_t, get_number_of_regions, (), (const, override));
    MOCK_METHOD(bool, is_region_enabled, (uint32_t region_number), (const, override));

    MOCK_METHOD(HALResult, set_violation_handler, (ViolationHandler handler), (override));
    MOCK_METHOD(HALResult, clear_violation_handler, (), (override));

    MOCK_METHOD(bool, is_address_valid, (uintptr_t address, AccessPermission permission), (const, override));
    MOCK_METHOD(uint32_t, get_region_for_address, (uintptr_t address), (const, override));

    MOCK_METHOD(ViolationInfo, get_last_violation, (), (const, override));
    MOCK_METHOD(uint32_t, get_violation_count, (), (const, override));
    MOCK_METHOD(HALResult, clear_violation_history, (), (override));

    MOCK_METHOD(HALResult, enable_mpu, (), (override));
    MOCK_METHOD(HALResult, disable_mpu, (), (override));
    MOCK_METHOD(bool, is_mpu_enabled, (), (const, override));

    // Helper to store and invoke the violation handler
    void triggerViolation(const ViolationInfo& info) {
        if (violation_handler_) {
            violation_handler_(info);
        }
    }

    void setStoredHandler(ViolationHandler handler) {
        violation_handler_ = handler;
    }

private:
    ViolationHandler violation_handler_;
};

/**
 * @brief Test fixture for FCCMemoryProtectionController tests
 */
class FCCMemoryProtectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        mock_mpu_ = std::make_shared<MockMemoryProtectionUnit>();
        controller_ = std::make_unique<FCCMemoryProtectionController>();

        // Set up default mock expectations
        ON_CALL(*mock_mpu_, initialize())
            .WillByDefault(Return(HALResult::SUCCESS));
        ON_CALL(*mock_mpu_, reset())
            .WillByDefault(Return(HALResult::SUCCESS));
        ON_CALL(*mock_mpu_, get_number_of_regions())
            .WillByDefault(Return(16));
        ON_CALL(*mock_mpu_, is_region_enabled(_))
            .WillByDefault(Return(true));
        ON_CALL(*mock_mpu_, is_mpu_enabled())
            .WillByDefault(Return(true));
        ON_CALL(*mock_mpu_, set_violation_handler(_))
            .WillByDefault(DoAll(
                Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
                    mock_mpu_->setStoredHandler(handler);
                }),
                Return(HALResult::SUCCESS)
            ));
    }

    void TearDown() override {
        controller_.reset();
        mock_mpu_.reset();
    }

    std::shared_ptr<MockMemoryProtectionUnit> mock_mpu_;
    std::unique_ptr<FCCMemoryProtectionController> controller_;
};

// =============================================================================
// DR-FCC-05: Initialization Tests
// =============================================================================

/**
 * @test Verify controller initialization with valid MPU
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, InitializeWithValidMPU) {
    EXPECT_CALL(*mock_mpu_, initialize())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_))
        .WillOnce(Return(HALResult::SUCCESS));

    StatusCode result = controller_->initialize(mock_mpu_);

    EXPECT_EQ(result, StatusCode::OK);
}

/**
 * @test Verify controller rejects null MPU
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, InitializeWithNullMPU) {
    StatusCode result = controller_->initialize(nullptr);

    EXPECT_EQ(result, StatusCode::INVALID_PARAMETER);
}

/**
 * @test Verify controller handles MPU initialization failure
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, InitializeHandlesMPUFailure) {
    EXPECT_CALL(*mock_mpu_, initialize())
        .WillOnce(Return(HALResult::ERROR_HARDWARE_FAULT));

    StatusCode result = controller_->initialize(mock_mpu_);

    EXPECT_EQ(result, StatusCode::ERROR_HARDWARE_FAILURE);
}

// =============================================================================
// DR-FCC-05: Region Configuration Tests
// =============================================================================

/**
 * @test Verify default regions are configured correctly
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ConfigureDefaultRegions) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);

    StatusCode result = controller_->configureDefaultRegions();

    EXPECT_EQ(result, StatusCode::OK);

    // Verify status shows regions are configured
    auto status = controller_->getStatus();
    EXPECT_GT(status.active_region_count, 0u);
}

/**
 * @test Verify individual region configuration
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ConfigureSingleRegion) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);

    FCCMemoryRegionConfig region = createFCCMemoryRegion(
        FCCMemoryRegionType::CONTROL_LAW_DATA,
        0x20000000,
        0x10000
    );
    region.region_number = 1;

    StatusCode result = controller_->configureRegion(region);

    EXPECT_EQ(result, StatusCode::OK);

    // Verify region can be found by address
    const FCCMemoryRegionConfig* found = controller_->getRegionForAddress(0x20005000);
    ASSERT_NE(found, nullptr);
    EXPECT_EQ(found->type, FCCMemoryRegionType::CONTROL_LAW_DATA);
}

/**
 * @test Verify region with zero size is rejected
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, RejectZeroSizeRegion) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);

    FCCMemoryRegionConfig region;
    region.type = FCCMemoryRegionType::SENSOR_BUFFER;
    region.base_address = 0x20000000;
    region.size = 0;  // Invalid
    region.region_number = 1;

    StatusCode result = controller_->configureRegion(region);

    EXPECT_EQ(result, StatusCode::INVALID_PARAMETER);
}

// =============================================================================
// DR-FCC-05: Enable/Disable Tests
// =============================================================================

/**
 * @test Verify memory protection can be enabled
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, EnableMemoryProtection) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();

    StatusCode result = controller_->enable();

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_TRUE(controller_->isProtectionEnabled());
}

/**
 * @test Verify memory protection can be disabled
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, DisableMemoryProtection) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_mpu_enabled())
        .WillOnce(Return(true))
        .WillOnce(Return(false));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();
    controller_->enable();

    StatusCode result = controller_->disable();

    EXPECT_EQ(result, StatusCode::OK);
    EXPECT_FALSE(controller_->isProtectionEnabled());
}

// =============================================================================
// DR-FCC-05: Address Validation Tests
// =============================================================================

/**
 * @test Verify address validation uses MPU
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ValidateAddressWithMPU) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_address_valid(0x20005000, _))
        .WillOnce(Return(true));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();
    controller_->enable();

    bool valid = controller_->isAddressValid(
        0x20005000,
        MemoryProtectionUnit::AccessPermission::READ_WRITE
    );

    EXPECT_TRUE(valid);
}

// =============================================================================
// DR-FCC-05: Violation Handling Tests
// =============================================================================

/**
 * @test Verify violation callback is invoked
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ViolationCallbackInvoked) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(DoAll(
        Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
            mock_mpu_->setStoredHandler(handler);
        }),
        Return(HALResult::SUCCESS)
    ));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();

    bool callback_invoked = false;
    FCCMemoryViolationEvent received_event;

    controller_->setViolationCallback(
        [&callback_invoked, &received_event](const FCCMemoryViolationEvent& event) {
            callback_invoked = true;
            received_event = event;
        });

    // Trigger a violation through the mock
    MemoryProtectionUnit::ViolationInfo violation;
    violation.fault_address = 0x20005000;
    violation.attempted_access = MemoryProtectionUnit::AccessPermission::WRITE_ONLY;
    violation.violating_region = 1;
    violation.timestamp = std::chrono::system_clock::now();
    violation.cpu_id = 0;
    violation.process_id = 0;

    mock_mpu_->triggerViolation(violation);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_event.hal_info.fault_address, 0x20005000u);
}

/**
 * @test Verify violation count increments
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ViolationCountIncrements) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(DoAll(
        Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
            mock_mpu_->setStoredHandler(handler);
        }),
        Return(HALResult::SUCCESS)
    ));

    controller_->initialize(mock_mpu_);

    EXPECT_EQ(controller_->getViolationCount(), 0u);

    // Trigger violations
    MemoryProtectionUnit::ViolationInfo violation;
    violation.fault_address = 0x20005000;
    violation.attempted_access = MemoryProtectionUnit::AccessPermission::WRITE_ONLY;
    violation.timestamp = std::chrono::system_clock::now();

    mock_mpu_->triggerViolation(violation);
    EXPECT_EQ(controller_->getViolationCount(), 1u);

    mock_mpu_->triggerViolation(violation);
    EXPECT_EQ(controller_->getViolationCount(), 2u);
}

/**
 * @test Verify failsafe is triggered on critical violations
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, FailsafeTriggeredOnCriticalViolations) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(DoAll(
        Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
            mock_mpu_->setStoredHandler(handler);
        }),
        Return(HALResult::SUCCESS)
    ));

    controller_->initialize(mock_mpu_);

    // Configure stack guard region which has CRITICAL severity
    FCCMemoryRegionConfig stack_guard = createFCCMemoryRegion(
        FCCMemoryRegionType::STACK_GUARD,
        0x20030000,
        0x1000
    );
    stack_guard.region_number = 6;
    controller_->configureRegion(stack_guard);

    bool failsafe_triggered = false;
    std::string failsafe_reason;

    controller_->setFailsafeCallback(
        [&failsafe_triggered, &failsafe_reason](ViolationSeverity severity, const std::string& reason) {
            failsafe_triggered = true;
            failsafe_reason = reason;
        });

    // Trigger multiple critical violations to exceed threshold
    MemoryProtectionUnit::ViolationInfo violation;
    violation.fault_address = 0x20030500;  // Within stack guard region
    violation.attempted_access = MemoryProtectionUnit::AccessPermission::WRITE_ONLY;
    violation.timestamp = std::chrono::system_clock::now();

    // Trigger 3 violations (threshold is 3)
    mock_mpu_->triggerViolation(violation);
    mock_mpu_->triggerViolation(violation);
    mock_mpu_->triggerViolation(violation);

    EXPECT_TRUE(failsafe_triggered);
    EXPECT_GE(controller_->getCriticalViolationCount(), 3u);
}

// =============================================================================
// DR-FCC-05: Self-Test Tests
// =============================================================================

/**
 * @test Verify self-test passes with functioning MPU
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, SelfTestPasses) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_mpu())
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_mpu_enabled())
        .WillRepeatedly(Return(true));
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));

    MemoryProtectionUnit::RegionConfig readback_config;
    readback_config.base_address = 0x20050000;
    readback_config.size = 4096;
    EXPECT_CALL(*mock_mpu_, get_region_config(15))
        .WillOnce(Return(readback_config));

    controller_->initialize(mock_mpu_);

    bool result = controller_->performSelfTest();

    EXPECT_TRUE(result);
}

// =============================================================================
// DR-FCC-05: Certification Evidence Tests
// =============================================================================

/**
 * @test Verify certification evidence generation
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, GenerateCertificationEvidence) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();

    auto evidence = controller_->generateCertificationEvidence();

    EXPECT_EQ(evidence.requirement_id, "DR-FCC-05");
    EXPECT_EQ(evidence.dal_level, "DAL-A");
    EXPECT_FALSE(evidence.protected_regions.empty());
    EXPECT_FALSE(evidence.compliance_metrics.empty());
}

/**
 * @test Verify certification report generation
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, GenerateCertificationReport) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();

    std::string report = controller_->generateCertificationReport();

    // Verify report contains key sections
    EXPECT_NE(report.find("DR-FCC-05"), std::string::npos);
    EXPECT_NE(report.find("PROTECTED MEMORY REGIONS"), std::string::npos);
    EXPECT_NE(report.find("COMPLIANCE METRICS"), std::string::npos);
    EXPECT_NE(report.find("DO-178C REQUIREMENT TRACEABILITY"), std::string::npos);
}

// =============================================================================
// DR-FCC-05: Runtime Validation Tests
// =============================================================================

/**
 * @test Verify runtime validation detects MPU disabled
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, RuntimeValidationDetectsMPUDisabled) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_mpu_enabled())
        .WillOnce(Return(true))
        .WillRepeatedly(Return(false));
    EXPECT_CALL(*mock_mpu_, is_region_enabled(_))
        .WillRepeatedly(Return(true));

    controller_->initialize(mock_mpu_);
    controller_->configureDefaultRegions();
    controller_->enable();

    bool validation_result = controller_->performRuntimeValidation();

    EXPECT_FALSE(validation_result);
}

// =============================================================================
// DR-FCC-05: Integration with FCC Tests
// =============================================================================

/**
 * @test Verify FCC integrates memory protection controller
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, FCCIntegration) {
    FlightControlComputer fcc;

    // Create and set memory protection controller
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    fcc.setMemoryProtectionController(controller);

    // Verify controller is accessible
    auto retrieved = fcc.getMemoryProtectionController();
    EXPECT_NE(retrieved, nullptr);

    // Verify status methods work
    auto status = fcc.getMemoryProtectionStatus();
    EXPECT_FALSE(status.mpu_enabled);  // Not initialized yet
}

/**
 * @test Verify FCC memory protection status reporting
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, FCCMemoryProtectionStatusReporting) {
    FlightControlComputer fcc;

    // Without controller, protection should be disabled
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());

    // Set controller
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    fcc.setMemoryProtectionController(controller);

    // Still not enabled (not initialized)
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, FCCStartupFailsWithoutMemoryProtectionController) {
    FlightControlComputer fcc;

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCMemoryProtectionTest, FCCStartupFailsWhenMpuEnableFails) {
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    ASSERT_EQ(controller->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(controller->configureDefaultRegions(), StatusCode::OK);
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::ERROR_HARDWARE_FAULT));
    EXPECT_CALL(*mock_mpu_, disable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_mpu_enabled())
        .WillOnce(Return(false));

    FlightControlComputer fcc;
    fcc.setMemoryProtectionController(controller);

    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(controller->isProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, FCCStartupEnablesConnectedMemoryProtection) {
    auto platform_hal = std::make_shared<platform::SimulationHAL>();
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    FlightControlComputer fcc;

    fcc.setPlatformHAL(platform_hal);
    fcc.setMemoryProtectionController(controller);

    ASSERT_TRUE(controller->isInitialized());
    ASSERT_TRUE(controller->getStatus().all_regions_configured);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    EXPECT_TRUE(fcc.isMemoryProtectionEnabled());
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, EnableRejectsAnActiveMpuWithDisabledRegion) {
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));

    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(controller_->configureDefaultRegions(), StatusCode::OK);
    ASSERT_EQ(controller_->enable(), StatusCode::OK);

    ON_CALL(*mock_mpu_, is_region_enabled(_))
        .WillByDefault(Return(false));
    EXPECT_EQ(controller_->enable(), StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCMemoryProtectionTest, InitializesWhenPlatformIsInjectedFirst) {
    auto platform_hal = std::make_shared<platform::SimulationHAL>();
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    FlightControlComputer fcc;

    fcc.setPlatformHAL(platform_hal);
    fcc.setMemoryProtectionController(controller);

    EXPECT_TRUE(controller->isInitialized());
    const auto status = fcc.getMemoryProtectionStatus();
    EXPECT_TRUE(status.all_regions_configured);
    EXPECT_EQ(status.active_region_count, 9u);
}

TEST_F(FCCMemoryProtectionTest, InitializesWhenControllerIsInjectedFirst) {
    auto platform_hal = std::make_shared<platform::SimulationHAL>();
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    FlightControlComputer fcc;

    fcc.setMemoryProtectionController(controller);
    fcc.setPlatformHAL(platform_hal);

    EXPECT_TRUE(controller->isInitialized());
    const auto status = fcc.getMemoryProtectionStatus();
    EXPECT_TRUE(status.all_regions_configured);
    EXPECT_EQ(status.active_region_count, 9u);
}

// =============================================================================
// DR-FCC-05: Factory Function Tests
// =============================================================================

/**
 * @test Verify region factory creates correct configurations
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, RegionFactoryCreatesCorrectConfigs) {
    // Test CODE_SEGMENT region
    auto code_region = createFCCMemoryRegion(
        FCCMemoryRegionType::CODE_SEGMENT,
        0x08000000,
        0x100000
    );

    EXPECT_EQ(code_region.type, FCCMemoryRegionType::CODE_SEGMENT);
    EXPECT_EQ(code_region.base_address, 0x08000000u);
    EXPECT_EQ(code_region.size, 0x100000u);
    EXPECT_EQ(code_region.permission, MemoryProtectionUnit::AccessPermission::READ_EXECUTE);
    EXPECT_TRUE(code_region.is_safety_critical);
    EXPECT_EQ(code_region.violation_severity, ViolationSeverity::CRITICAL);

    // Test STACK_GUARD region
    auto stack_guard = createFCCMemoryRegion(
        FCCMemoryRegionType::STACK_GUARD,
        0x20030000,
        0x1000
    );

    EXPECT_EQ(stack_guard.permission, MemoryProtectionUnit::AccessPermission::NO_ACCESS);
    EXPECT_EQ(stack_guard.violation_severity, ViolationSeverity::CRITICAL);

    // Test PERIPHERAL_REGISTERS region
    auto peripheral_region = createFCCMemoryRegion(
        FCCMemoryRegionType::PERIPHERAL_REGISTERS,
        0x40000000,
        0x10000000
    );

    EXPECT_EQ(peripheral_region.attribute, MemoryProtectionUnit::MemoryAttribute::DEVICE);
    EXPECT_FALSE(peripheral_region.is_safety_critical);
    EXPECT_EQ(peripheral_region.violation_severity, ViolationSeverity::WARNING);
}

// =============================================================================
// DR-FCC-05: Violation History Tests
// =============================================================================

/**
 * @test Verify violation history is maintained
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, ViolationHistoryMaintained) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(DoAll(
        Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
            mock_mpu_->setStoredHandler(handler);
        }),
        Return(HALResult::SUCCESS)
    ));

    controller_->initialize(mock_mpu_);

    // Trigger several violations
    for (int i = 0; i < 5; i++) {
        MemoryProtectionUnit::ViolationInfo violation;
        violation.fault_address = 0x20005000 + i * 0x100;
        violation.timestamp = std::chrono::system_clock::now();
        mock_mpu_->triggerViolation(violation);
    }

    auto history = controller_->getViolationHistory(10);

    EXPECT_EQ(history.size(), 5u);

    // Verify history can be cleared
    controller_->clearViolationHistory();
    history = controller_->getViolationHistory(10);
    EXPECT_EQ(history.size(), 0u);
    EXPECT_EQ(controller_->getViolationCount(), 0u);
}

/**
 * @test Verify status reflects integrity score
 * @requirement DR-FCC-05
 */
TEST_F(FCCMemoryProtectionTest, IntegrityScoreReflectsViolations) {
    EXPECT_CALL(*mock_mpu_, initialize()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, reset()).WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, set_violation_handler(_)).WillOnce(DoAll(
        Invoke([this](MemoryProtectionUnit::ViolationHandler handler) {
            mock_mpu_->setStoredHandler(handler);
        }),
        Return(HALResult::SUCCESS)
    ));

    controller_->initialize(mock_mpu_);

    // Initial score should be 1.0 (perfect)
    auto status = controller_->getStatus();
    EXPECT_DOUBLE_EQ(status.runtime_integrity_score, 1.0);

    // Trigger violations to reduce score
    for (int i = 0; i < 10; i++) {
        MemoryProtectionUnit::ViolationInfo violation;
        violation.fault_address = 0x20005000;
        violation.timestamp = std::chrono::system_clock::now();
        mock_mpu_->triggerViolation(violation);
    }

    status = controller_->getStatus();
    EXPECT_LT(status.runtime_integrity_score, 1.0);
}

/**
 * @brief Main entry point for tests
 */
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
