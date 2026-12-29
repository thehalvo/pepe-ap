#include "fcc_board_memory.h"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <memory>
#include <stdexcept>

namespace {

using autopilot::hal::HALResult;
using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::MemoryProtectionUnit;
using autopilot::hal::platform::FCCMemoryProtectionLayout;
using autopilot::hal::platform::PlatformHAL;
using autopilot::hal::platform::RuntimeMemoryRange;

class TestMemoryProtectionUnit final : public MemoryProtectionUnit {
public:
    HALResult initialize() override { ++mutation_calls; return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult shutdown() override { ++mutation_calls; return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult reset() override { ++mutation_calls; return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult configure_region(const RegionConfig&) override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult enable_region(uint32_t) override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult disable_region(uint32_t) override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    RegionConfig get_region_config(uint32_t) const override { return {}; }
    uint32_t get_number_of_regions() const override { return region_count; }
    bool is_region_enabled(uint32_t) const override { return false; }
    HALResult set_violation_handler(ViolationHandler) override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult clear_violation_handler() override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    bool is_address_valid(uintptr_t, AccessPermission) const override { return false; }
    uint32_t get_region_for_address(uintptr_t) const override { return 0; }
    ViolationInfo get_last_violation() const override { return {}; }
    uint32_t get_violation_count() const override { return 0; }
    HALResult clear_violation_history() override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult enable_mpu() override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult disable_mpu() override {
        ++mutation_calls;
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    bool is_mpu_enabled() const override { return false; }

    uint32_t region_count = ap::FCC_BOARD_MEMORY_PROTECTION_MINIMUM_REGION_COUNT;
    int mutation_calls = 0;
};

class TestPlatformHAL final : public autopilot::hal::platform::SimulationHAL {
public:
    HALState get_state() const override { return state; }
    HardwarePlatform get_platform() const override { return hardware_platform; }
    autopilot::hal::BoardType get_board_type() const override { return board_type; }
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override { return mpu; }
    bool get_fcc_memory_protection_layout(FCCMemoryProtectionLayout& result) const override {
        if (throw_from_layout) throw std::runtime_error("layout unavailable");
        result = layout;
        return layout_available;
    }

    HALState state = HALState::READY;
    HardwarePlatform hardware_platform = HardwarePlatform::CORTEX_M7;
    autopilot::hal::BoardType board_type = autopilot::hal::BoardType::FCC_MAIN_BOARD_REV_A;
    std::shared_ptr<TestMemoryProtectionUnit> mpu =
        std::make_shared<TestMemoryProtectionUnit>();
    FCCMemoryProtectionLayout layout;
    bool layout_available = true;
    bool throw_from_layout = false;
};

class FCCBoardMemoryPreflightTest : public ::testing::Test {
protected:
    void SetUp() override {
        setValidLayout();
    }

    void setValidLayout() {
        const auto base = reinterpret_cast<uintptr_t>(storage_.data());
        platform_->layout.physical_hardware = true;
        platform_->layout.executable_code = {base, region_size};
        platform_->layout.stack_guard = {base + region_size, region_size};
        platform_->layout.peripheral_registers = {base + 2 * region_size, region_size};
        platform_->layout.writable_fcc_payloads = {base + 3 * region_size, region_size};
        platform_->layout.read_only_configuration_payloads = {
            base + 4 * region_size, region_size};
    }

    static constexpr size_t region_size = 4096;
    alignas(region_size) std::array<uint8_t, region_size * 5> storage_{};
    std::shared_ptr<TestPlatformHAL> platform_ = std::make_shared<TestPlatformHAL>();
};

TEST_F(FCCBoardMemoryPreflightTest, AcceptsPhysicalTargetAndReturnsItsLayout) {
    FCCMemoryProtectionLayout result;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_, &result), ap::StatusCode::SUCCESS);
    EXPECT_TRUE(result.physical_hardware);
    EXPECT_EQ(result.executable_code.base_address,
              platform_->layout.executable_code.base_address);
    EXPECT_EQ(platform_->mpu->mutation_calls, 0);
}

TEST_F(FCCBoardMemoryPreflightTest, RejectsMissingOrUnreadyPlatform) {
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(nullptr), ap::StatusCode::INVALID_PARAMETER);
    platform_->state = HALState::UNINITIALIZED;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_), ap::StatusCode::NOT_INITIALIZED);
    platform_->state = HALState::FAULT;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCBoardMemoryPreflightTest, RejectsSimulationEvenWithPhysicalLayoutFlag) {
    platform_->hardware_platform = HardwarePlatform::SIMULATION;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
    platform_->hardware_platform = HardwarePlatform::CORTEX_M7;
    platform_->board_type = autopilot::hal::BoardType::SIMULATION_BOARD;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCBoardMemoryPreflightTest, RejectsMissingTargetMpuOrLayout) {
    platform_->mpu.reset();
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
    platform_->mpu = std::make_shared<TestMemoryProtectionUnit>();
    platform_->layout_available = false;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
    platform_->layout_available = true;
    platform_->layout.physical_hardware = false;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCBoardMemoryPreflightTest, RejectsIncompleteOverflowedAndOverlappingRanges) {
    platform_->layout.stack_guard.size = 0;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);

    setValidLayout();
    platform_->layout.peripheral_registers.base_address =
        std::numeric_limits<uintptr_t>::max() - 8;
    platform_->layout.peripheral_registers.size = 16;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);

    setValidLayout();
    platform_->layout.writable_fcc_payloads.base_address =
        platform_->layout.stack_guard.base_address + 1;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCBoardMemoryPreflightTest, RequiresCapacityForTargetAndFccRanges) {
    platform_->mpu->region_count = ap::FCC_BOARD_MEMORY_PROTECTION_MINIMUM_REGION_COUNT - 1;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
    platform_->mpu->region_count = ap::FCC_BOARD_MEMORY_PROTECTION_MINIMUM_REGION_COUNT;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_), ap::StatusCode::SUCCESS);
}

TEST_F(FCCBoardMemoryPreflightTest, DoesNotCallPayloadAddressTranslator) {
    int translator_calls = 0;
    platform_->layout.writable_fcc_payloads.to_mpu_address =
        [&translator_calls](uintptr_t, size_t) {
            ++translator_calls;
            return uintptr_t{0};
        };
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_), ap::StatusCode::SUCCESS);
    EXPECT_EQ(translator_calls, 0);
    EXPECT_EQ(platform_->mpu->mutation_calls, 0);
}

TEST_F(FCCBoardMemoryPreflightTest, ClearsOutputAndConvertsPlatformExceptionsToFailure) {
    FCCMemoryProtectionLayout result;
    result.physical_hardware = true;
    platform_->throw_from_layout = true;
    EXPECT_EQ(ap::preflightFCCBoardMemoryProtection(platform_, &result),
              ap::StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(result.physical_hardware);
}

}
