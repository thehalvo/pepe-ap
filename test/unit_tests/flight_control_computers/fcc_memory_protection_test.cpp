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
#include "control_laws.h"
#include "fcc_memory_protection_controller.h"
#include "fcc_safe_state.h"
#include "redundancy_manager.h"
#include "flight_control_computer.h"
#include "hal/memory_protection.h"
#include "hal/platform/platform_hal.h"
#include <array>
#include <limits>
#include <map>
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

        const auto address = [this](size_t index) {
            return reinterpret_cast<uintptr_t>(storage_[index].data());
        };
        layout_.executable_code = {address(0), page_size};
        layout_.stack_guard = {address(1), page_size};
        layout_.peripheral_registers = {address(2), page_size};
        for (auto type : {FCCMemoryRegionType::CONTROL_LAW_DATA, FCCMemoryRegionType::SENSOR_BUFFER,
                          FCCMemoryRegionType::ACTUATOR_COMMAND, FCCMemoryRegionType::STATE_ESTIMATION,
                          FCCMemoryRegionType::CONFIGURATION, FCCMemoryRegionType::FAILSAFE_DATA}) {
            application_.push_back(createFCCMemoryRegion(type, address(3 + application_.size()), page_size));
        }

        ON_CALL(*mock_mpu_, configure_region(_))
            .WillByDefault([this](const MemoryProtectionUnit::RegionConfig& region) {
                readback_[region.region_number] = region;
                return HALResult::SUCCESS;
            });
        ON_CALL(*mock_mpu_, get_region_config(_))
            .WillByDefault([this](uint32_t index) { return readback_.at(index); });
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

    void trackMpuState() {
        ON_CALL(*mock_mpu_, enable_mpu()).WillByDefault([this] {
            mpu_enabled_ = true;
            return HALResult::SUCCESS;
        });
        ON_CALL(*mock_mpu_, disable_mpu()).WillByDefault([this] {
            mpu_enabled_ = false;
            return HALResult::SUCCESS;
        });
        ON_CALL(*mock_mpu_, is_mpu_enabled()).WillByDefault([this] { return mpu_enabled_; });
    }

    StatusCode configureTestRegions() {
        return controller_->configureRegions(layout_, application_, false);
    }

    static constexpr size_t page_size = 4096;
    alignas(page_size) std::array<std::array<unsigned char, page_size>, 9> storage_{};
    platform::FCCMemoryProtectionLayout layout_;
    std::vector<FCCMemoryRegionConfig> application_;
    bool mpu_enabled_ = false;
    std::map<uint32_t, MemoryProtectionUnit::RegionConfig> readback_;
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

TEST_F(FCCMemoryProtectionTest, RequiresExplicitTargetAndApplicationRanges) {
    RecordProperty("requirements", "DR-FCC-05");
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    EXPECT_NE(controller_->configureDefaultRegions(), StatusCode::OK);
    EXPECT_FALSE(controller_->getStatus().all_regions_configured);
    EXPECT_NE(controller_->enable(), StatusCode::OK);
    EXPECT_NE(controller_->configureRegions(layout_, application_, true), StatusCode::OK);
    EXPECT_NE(controller_->configureRegions({}, application_, false), StatusCode::OK);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    EXPECT_TRUE(controller_->getStatus().all_regions_configured);
    EXPECT_EQ(controller_->getStatus().active_region_count, storage_.size());
    for (const auto& expected : application_) {
        const auto* actual = controller_->getRegionForAddress(expected.base_address + expected.size - 1);
        ASSERT_NE(actual, nullptr);
        EXPECT_EQ(actual->base_address, expected.base_address);
        EXPECT_EQ(actual->size, expected.size);
        EXPECT_EQ(actual->type, expected.type);
        EXPECT_EQ(actual->permission, expected.permission);
    }
}

TEST_F(FCCMemoryProtectionTest, RejectsIncompleteOverlappingAndUnrepresentableMaps) {
    RecordProperty("requirements", "DR-FCC-05");
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    auto invalid = application_;
    invalid.pop_back();
    EXPECT_NE(controller_->configureRegions(layout_, invalid, false), StatusCode::OK);
    invalid = application_;
    invalid.front().base_address = layout_.stack_guard.base_address;
    EXPECT_NE(controller_->configureRegions(layout_, invalid, false), StatusCode::OK);
    invalid.front().base_address = std::numeric_limits<uintptr_t>::max() - 10;
    EXPECT_NE(controller_->configureRegions(layout_, invalid, false), StatusCode::OK);
    invalid = application_;
    for (auto& region : invalid) {
        if (region.type == FCCMemoryRegionType::CONFIGURATION) {
            region.permission = MemoryProtectionUnit::AccessPermission::READ_WRITE;
        }
    }
    EXPECT_NE(controller_->configureRegions(layout_, invalid, false), StatusCode::OK);
    ON_CALL(*mock_mpu_, get_number_of_regions()).WillByDefault(Return(8));
    EXPECT_NE(configureTestRegions(), StatusCode::OK);
    EXPECT_FALSE(controller_->getStatus().all_regions_configured);
    EXPECT_FALSE(controller_->isProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, ProtectsBoundMapAgainstOverlappingAndActiveChanges) {
    RecordProperty("requirements", "DR-FCC-05");
    trackMpuState();
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    auto region = application_.front();
    ASSERT_EQ(controller_->configureRegion(region), StatusCode::OK);
    ++region.region_number;
    EXPECT_EQ(controller_->configureRegion(region), StatusCode::INVALID_PARAMETER);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    ASSERT_EQ(controller_->enable(), StatusCode::OK);
    EXPECT_NE(controller_->configureRegion(application_.back()), StatusCode::OK);
    EXPECT_NE(configureTestRegions(), StatusCode::OK);
    EXPECT_TRUE(controller_->performRuntimeValidation());
    EXPECT_TRUE(controller_->getStatus().all_regions_configured);
    EXPECT_EQ(controller_->disable(), StatusCode::OK);

    application_.front().permission = MemoryProtectionUnit::AccessPermission::FULL_ACCESS;
    EXPECT_NE(configureTestRegions(), StatusCode::OK);
    EXPECT_FALSE(controller_->getStatus().all_regions_configured);
    EXPECT_NE(controller_->enable(), StatusCode::OK);
}

TEST_F(FCCMemoryProtectionTest, PhysicalMapRequiresSeparatePayloadRanges) {
    RecordProperty("requirements", "DR-FCC-05");
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    layout_.physical_hardware = true;
    EXPECT_NE(controller_->configureRegions(layout_, application_, true), StatusCode::OK);
    alignas(page_size) std::array<unsigned char, page_size> writable{};
    alignas(page_size) std::array<unsigned char, page_size> configuration{};
    layout_.writable_fcc_payloads = {reinterpret_cast<uintptr_t>(writable.data()), writable.size()};
    layout_.read_only_configuration_payloads = layout_.writable_fcc_payloads;
    EXPECT_NE(controller_->configureRegions(layout_, application_, true), StatusCode::OK);
    layout_.read_only_configuration_payloads = {
        reinterpret_cast<uintptr_t>(configuration.data()), configuration.size()};
    ASSERT_EQ(controller_->configureRegions(layout_, application_, true), StatusCode::OK);
    const auto* data = controller_->getRegionForAddress(layout_.writable_fcc_payloads.base_address);
    const auto* config = controller_->getRegionForAddress(layout_.read_only_configuration_payloads.base_address);
    ASSERT_NE(data, nullptr);
    ASSERT_NE(config, nullptr);
    EXPECT_EQ(data->permission, MemoryProtectionUnit::AccessPermission::READ_WRITE);
    EXPECT_EQ(config->permission, MemoryProtectionUnit::AccessPermission::READ_ONLY);
}

TEST_F(FCCMemoryProtectionTest, RejectsIncorrectMpuReadback) {
    RecordProperty("requirements", "DR-FCC-05");
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    ON_CALL(*mock_mpu_, get_region_config(_)).WillByDefault([this](uint32_t index) {
        auto region = readback_.at(index);
        region.base_address += page_size;
        return region;
    });
    trackMpuState();
    EXPECT_CALL(*mock_mpu_, get_region_config(_)).Times(AtLeast(1));
    EXPECT_EQ(controller_->enable(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(controller_->isProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, RollsBackRegionWhoseConfigurationCallFails) {
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    EXPECT_CALL(*mock_mpu_, configure_region(_))
        .WillOnce(Return(HALResult::ERROR_HARDWARE_FAULT));
    EXPECT_CALL(*mock_mpu_, disable_region(0))
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    ON_CALL(*mock_mpu_, is_region_enabled(_)).WillByDefault(Return(false));
    ON_CALL(*mock_mpu_, is_mpu_enabled()).WillByDefault(Return(false));

    EXPECT_EQ(controller_->enable(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(controller_->isProtectionEnabled());
    EXPECT_TRUE(controller_->getStatus().all_regions_configured);
}

TEST_F(FCCMemoryProtectionTest, RollsBackRegionWhoseEnableCallFails) {
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    EXPECT_CALL(*mock_mpu_, enable_region(0))
        .WillOnce(Return(HALResult::ERROR_HARDWARE_FAULT));
    EXPECT_CALL(*mock_mpu_, disable_region(0))
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, disable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    ON_CALL(*mock_mpu_, is_region_enabled(_)).WillByDefault(Return(false));
    ON_CALL(*mock_mpu_, is_mpu_enabled()).WillByDefault(Return(false));

    EXPECT_EQ(controller_->enable(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(controller_->isProtectionEnabled());
    EXPECT_TRUE(controller_->getStatus().all_regions_configured);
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
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));

    controller_->initialize(mock_mpu_);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);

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
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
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
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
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
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, is_address_valid(application_.front().base_address, _))
        .WillOnce(Return(true));

    controller_->initialize(mock_mpu_);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    controller_->enable();

    bool valid = controller_->isAddressValid(
        application_.front().base_address,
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
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);

    bool callback_invoked = false;
    FCCMemoryViolationEvent received_event;

    controller_->setViolationCallback(
        [&callback_invoked, &received_event](const FCCMemoryViolationEvent& event) {
            callback_invoked = true;
            received_event = event;
        });

    // Trigger a violation through the mock
    MemoryProtectionUnit::ViolationInfo violation;
    violation.fault_address = application_.front().base_address;
    violation.attempted_access = MemoryProtectionUnit::AccessPermission::WRITE_ONLY;
    const auto* region = controller_->getRegionForAddress(violation.fault_address);
    ASSERT_NE(region, nullptr);
    violation.violating_region = region->region_number;
    violation.timestamp = std::chrono::system_clock::now();
    violation.cpu_id = 0;
    violation.process_id = 0;

    mock_mpu_->triggerViolation(violation);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(received_event.hal_info.fault_address, application_.front().base_address);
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
TEST_F(FCCMemoryProtectionTest, SelfTestChecksConfiguredRanges) {
    RecordProperty("requirements", "DR-FCC-05");
    trackMpuState();
    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    EXPECT_FALSE(controller_->performSelfTest());
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(storage_.size()));
    EXPECT_CALL(*mock_mpu_, get_region_config(_)).Times(AtLeast(storage_.size()));
    EXPECT_TRUE(controller_->performSelfTest());
    EXPECT_FALSE(controller_->isProtectionEnabled());
    EXPECT_FALSE(mpu_enabled_);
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
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);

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
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);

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
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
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
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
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
    struct TestPlatform final : platform::SimulationHAL {
        std::shared_ptr<MemoryProtectionUnit> device;
        std::shared_ptr<MemoryProtectionUnit> get_mpu() override { return device; }
    };
    auto platform_hal = std::make_shared<TestPlatform>();
    platform_hal->device = mock_mpu_;
    ON_CALL(*mock_mpu_, get_number_of_regions()).WillByDefault(Return(64));
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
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
    fcc.setPlatformHAL(platform_hal);
    fcc.setMemoryProtectionController(controller);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(controller->isProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, RejectsPhysicalPayloadsOutsideBoardStorage) {
    RecordProperty("requirements", "DR-FCC-05");
    struct UnmappedPlatform final : platform::SimulationHAL {
        bool get_fcc_memory_protection_layout(
            platform::FCCMemoryProtectionLayout& layout) const override {
            if (!platform::SimulationHAL::get_fcc_memory_protection_layout(layout)) return false;
            layout.physical_hardware = true;
            return true;
        }
    };
    auto device = std::make_shared<UnmappedPlatform>();
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    FlightControlComputer fcc;
    fcc.setPlatformHAL(device);
    fcc.setMemoryProtectionController(controller);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    EXPECT_FALSE(controller->getStatus().all_regions_configured);
    EXPECT_EQ(fcc.start(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(device->get_mpu()->is_mpu_enabled());
}

TEST_F(FCCMemoryProtectionTest, DisconnectedPlatformCannotReuseAnExistingMap) {
    RecordProperty("requirements", "DR-FCC-05");
    auto controller = std::make_shared<FCCMemoryProtectionController>();
    FlightControlComputer fcc;
    fcc.setPlatformHAL(std::make_shared<platform::SimulationHAL>());
    fcc.setMemoryProtectionController(controller);
    ASSERT_TRUE(controller->getStatus().all_regions_configured);
    fcc.setPlatformHAL(nullptr);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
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
    const auto check_object = [&](const auto* object, FCCMemoryRegionType type) {
        ASSERT_NE(object, nullptr);
        const auto address = reinterpret_cast<uintptr_t>(object);
        const auto* region = controller->getRegionForAddress(address);
        ASSERT_NE(region, nullptr);
        EXPECT_EQ(region->type, type);
        EXPECT_LE(address + sizeof(*object), region->base_address + region->size);
        const auto programmed = platform_hal->get_mpu()->get_region_config(region->region_number);
        EXPECT_TRUE(programmed.enable);
        EXPECT_EQ(programmed.base_address, region->base_address);
        EXPECT_EQ(programmed.size, region->size);
        EXPECT_EQ(programmed.permission, MemoryProtectionUnit::AccessPermission::READ_WRITE);
    };
    auto* control = fcc.getControlLawManager();
    ASSERT_NE(control, nullptr);
    check_object(control, FCCMemoryRegionType::CONTROL_LAW_DATA);
    check_object(&control->getPitchControlLaw(), FCCMemoryRegionType::CONTROL_LAW_DATA);
    check_object(&control->getRollControlLaw(), FCCMemoryRegionType::CONTROL_LAW_DATA);
    check_object(&control->getYawControlLaw(), FCCMemoryRegionType::CONTROL_LAW_DATA);
    const auto& configuration = control->getAircraftConfigurationReference();
    EXPECT_EQ(&control->getPitchControlLaw().getAircraftConfigurationReference(), &configuration);
    EXPECT_EQ(&control->getRollControlLaw().getAircraftConfigurationReference(), &configuration);
    EXPECT_EQ(&control->getYawControlLaw().getAircraftConfigurationReference(), &configuration);
    const auto* config_region = controller->getRegionForAddress(reinterpret_cast<uintptr_t>(&configuration));
    ASSERT_NE(config_region, nullptr);
    EXPECT_EQ(config_region->type, FCCMemoryRegionType::CONFIGURATION);

    ASSERT_NE(fcc.getRedundancyManager(), nullptr);
    const auto channels = fcc.getRedundancyManager()->getControlLawStorageRanges();
    ASSERT_GE(channels.size(), 2U);
    EXPECT_NE(channels[0].first, channels[1].first);
    for (const auto& [storage, size] : channels) {
        ASSERT_NE(storage, nullptr);
        const auto* region = controller->getRegionForAddress(reinterpret_cast<uintptr_t>(storage));
        ASSERT_NE(region, nullptr);
        EXPECT_EQ(region->type, FCCMemoryRegionType::CONTROL_LAW_DATA);
        EXPECT_EQ(region->base_address, reinterpret_cast<uintptr_t>(storage));
        EXPECT_EQ(region->size, size);
    }
    check_object(fcc.getSafeStateMonitor(), FCCMemoryRegionType::FAILSAFE_DATA);
    check_object(fcc.getSafeStateManager(), FCCMemoryRegionType::FAILSAFE_DATA);
    const auto evidence = controller->generateCertificationEvidence();
    bool found_configuration = false;
    for (const auto& region : evidence.protected_regions) {
        if (region.type != FCCMemoryRegionType::CONFIGURATION) continue;
        found_configuration = true;
        using Access = MemoryProtectionUnit::AccessPermission;
        EXPECT_TRUE(controller->isAddressValid(region.base_address, Access::READ_ONLY));
        EXPECT_FALSE(controller->isAddressValid(region.base_address, Access::WRITE_ONLY));
        EXPECT_FALSE(controller->isAddressValid(region.base_address, Access::READ_WRITE));
        EXPECT_FALSE(controller->isAddressValid(region.base_address, Access::READ_EXECUTE));
    }
    EXPECT_TRUE(found_configuration);
    const auto original = fcc.getAircraftConfiguration();
    auto modified = original;
    modified.name = "Changed while active";
    EXPECT_NE(fcc.setAircraftConfiguration(modified), StatusCode::OK);
    EXPECT_EQ(fcc.getAircraftConfiguration().name, original.name);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(fcc.isMemoryProtectionEnabled());
}

TEST_F(FCCMemoryProtectionTest, EnableRejectsAnActiveMpuWithDisabledRegion) {
    EXPECT_CALL(*mock_mpu_, configure_region(_)).Times(AtLeast(1));
    EXPECT_CALL(*mock_mpu_, enable_region(_))
        .WillRepeatedly(Return(HALResult::SUCCESS));
    EXPECT_CALL(*mock_mpu_, enable_mpu())
        .WillOnce(Return(HALResult::SUCCESS));

    ASSERT_EQ(controller_->initialize(mock_mpu_), StatusCode::OK);
    ASSERT_EQ(configureTestRegions(), StatusCode::OK);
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
    EXPECT_EQ(status.active_region_count, controller->generateCertificationEvidence().protected_regions.size());
    ASSERT_NE(controller->getRegionForAddress(reinterpret_cast<uintptr_t>(fcc.getControlLawManager())), nullptr);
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
    EXPECT_EQ(status.active_region_count, controller->generateCertificationEvidence().protected_regions.size());
    ASSERT_NE(controller->getRegionForAddress(reinterpret_cast<uintptr_t>(fcc.getControlLawManager())), nullptr);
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
