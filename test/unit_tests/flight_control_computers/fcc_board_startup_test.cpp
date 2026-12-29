#include "fcc_board_startup.h"
#include "rtos_integration_specification.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ap {
namespace {

using autopilot::hal::BoardSupportPackage;
using autopilot::hal::BoardType;
using autopilot::hal::HALResult;
using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::MemoryProtectionUnit;
using autopilot::hal::platform::FCCMemoryProtectionLayout;
using autopilot::hal::platform::RuntimeMemoryRange;

class StartupMemoryProtectionUnit final : public MemoryProtectionUnit {
public:
    HALResult initialize() override { return HALResult::SUCCESS; }
    HALResult shutdown() override { return HALResult::SUCCESS; }
    HALResult reset() override { return HALResult::SUCCESS; }
    HALResult configure_region(const RegionConfig&) override { return HALResult::SUCCESS; }
    HALResult enable_region(uint32_t) override { return HALResult::SUCCESS; }
    HALResult disable_region(uint32_t) override { return HALResult::SUCCESS; }
    RegionConfig get_region_config(uint32_t) const override { return {}; }
    uint32_t get_number_of_regions() const override { return 16; }
    bool is_region_enabled(uint32_t) const override { return false; }
    HALResult set_violation_handler(ViolationHandler) override { return HALResult::SUCCESS; }
    HALResult clear_violation_handler() override { return HALResult::SUCCESS; }
    bool is_address_valid(uintptr_t, AccessPermission) const override { return true; }
    uint32_t get_region_for_address(uintptr_t) const override { return 0; }
    ViolationInfo get_last_violation() const override { return {}; }
    uint32_t get_violation_count() const override { return 0; }
    HALResult clear_violation_history() override { return HALResult::SUCCESS; }
    HALResult enable_mpu() override { return HALResult::SUCCESS; }
    HALResult disable_mpu() override { return HALResult::SUCCESS; }
    bool is_mpu_enabled() const override { return true; }
};

class StartupRTOSFactory final : public RTOSFactoryInterface {
public:
    RTOSSystemInterface* createRTOS(const AutopilotRTOSConfig&) override { return nullptr; }

    std::vector<RTOSInfo> getAvailableRTOSInfo() const override {
        RTOSInfo info{};
        info.name = "CertifiedPartitionedRTOS";
        info.certification = RTOSCertificationLevel::DO_178C_LEVEL_A;
        info.supports_time_partitioning = true;
        info.supports_space_partitioning = true;
        info.supports_deadline_monitoring = true;
        return {info};
    }

    bool isRTOSAvailable(const std::string& name) const override {
        return name == "CertifiedPartitionedRTOS" && available;
    }

    bool available = true;
};

class StartupPlatform final : public autopilot::hal::platform::SimulationHAL {
public:
    StartupPlatform(uint32_t id, BoardType type, uintptr_t memory_base,
                    std::shared_ptr<MemoryProtectionUnit> mpu,
                    std::shared_ptr<RTOSFactoryInterface> rtos = nullptr)
        : id_(id), type_(type), mpu_(std::move(mpu)), rtos_(std::move(rtos)) {
        layout_.physical_hardware = true;
        layout_.executable_code = {memory_base, range_size};
        layout_.stack_guard = {memory_base + range_size, range_size};
        layout_.peripheral_registers = {memory_base + 2 * range_size, range_size};
        layout_.writable_fcc_payloads = {memory_base + 3 * range_size, range_size};
        layout_.read_only_configuration_payloads = {
            memory_base + 4 * range_size, range_size};
    }

    HALResult initialize() override {
        ++initialize_calls;
        if (throw_on_initialize) throw std::runtime_error("platform initialize");
        if (initialize_result == HALResult::SUCCESS) state = HALState::READY;
        return initialize_result;
    }

    HALResult shutdown() override {
        ++shutdown_calls;
        if (events) events->push_back(event_name + " shutdown");
        if (throw_on_shutdown) throw std::runtime_error("platform shutdown");
        state = HALState::SHUTDOWN;
        return shutdown_result;
    }

    HALState get_state() const override { return state; }
    HardwarePlatform get_platform() const override { return HardwarePlatform::CORTEX_M7; }
    BoardType get_board_type() const override { return type_; }
    HALResult perform_self_test() override {
        ++self_test_calls;
        if (throw_on_self_test) throw std::runtime_error("platform self test");
        return self_test_result;
    }
    uint32_t get_unique_device_id() const override { return id_; }
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override { return mpu_; }
    std::shared_ptr<RTOSFactoryInterface> get_rtos_factory() override { return rtos_; }
    bool get_fcc_memory_protection_layout(FCCMemoryProtectionLayout& output) const override {
        output = layout_;
        return layout_available;
    }

    static constexpr uintptr_t range_size = 4096;
    HALState state = HALState::UNINITIALIZED;
    HALResult initialize_result = HALResult::SUCCESS;
    HALResult self_test_result = HALResult::SUCCESS;
    HALResult shutdown_result = HALResult::SUCCESS;
    std::shared_ptr<std::vector<std::string>> events;
    std::string event_name;
    bool throw_on_initialize = false;
    bool throw_on_self_test = false;
    bool throw_on_shutdown = false;
    bool layout_available = true;
    int initialize_calls = 0;
    int self_test_calls = 0;
    int shutdown_calls = 0;

private:
    uint32_t id_;
    BoardType type_;
    std::shared_ptr<MemoryProtectionUnit> mpu_;
    std::shared_ptr<RTOSFactoryInterface> rtos_;
    FCCMemoryProtectionLayout layout_;
};

class StartupBoard final : public BoardSupportPackage {
public:
    explicit StartupBoard(std::string serial, uint8_t identity_seed)
        : serial_(std::move(serial)) {
        configuration_.board_type = BoardType::FCC_MAIN_BOARD_REV_A;
        configuration_.serial_number = serial_;
        configuration_.part_number = "FCC main board";
        configuration_.manufacturer = "Test manufacturer";
        for (size_t index = 0; index < identifier_.size(); ++index) {
            identifier_[index] = static_cast<uint8_t>(identity_seed + index);
        }
    }

    HALResult initialize() override {
        ++initialize_calls;
        if (events) events->push_back(event_name + " initialize");
        if (throw_on_initialize) throw std::runtime_error("board initialize");
        return initialize_result;
    }
    HALResult shutdown() override {
        ++shutdown_calls;
        if (events) events->push_back(event_name + " shutdown");
        if (throw_on_shutdown) throw std::runtime_error("board shutdown");
        return shutdown_result;
    }
    HALResult reset() override { return HALResult::SUCCESS; }
    BoardConfiguration get_configuration() const override { return configuration_; }
    HALResult perform_power_on_self_test() override {
        ++power_on_test_calls;
        return power_on_test_result;
    }
    HALResult perform_continuous_built_in_test() override {
        ++continuous_test_calls;
        return continuous_test_result;
    }
    std::shared_ptr<autopilot::hal::SensorConnector> get_sensor_connector(uint32_t) override {
        return nullptr;
    }
    std::shared_ptr<autopilot::hal::PowerSupply> get_power_supply() override {
        return nullptr;
    }
    std::shared_ptr<autopilot::hal::TemperatureMonitor> get_temperature_monitor() override {
        return nullptr;
    }
    HALResult configure_redundancy(uint32_t, uint32_t) override {
        return HALResult::SUCCESS;
    }
    HALResult switch_to_backup_channel(uint32_t) override { return HALResult::SUCCESS; }
    HALResult enable_hardware_watchdog(uint32_t) override { return HALResult::SUCCESS; }
    HALResult kick_hardware_watchdog() override { return HALResult::SUCCESS; }
    HALResult disable_hardware_watchdog() override { return HALResult::SUCCESS; }
    HALResult get_unique_id(uint8_t* output, size_t size) const override {
        if (throw_on_identity) throw std::runtime_error("board identity");
        if (!output || size < identifier_.size()) return HALResult::ERROR_INVALID_PARAMETER;
        std::copy(identifier_.begin(), identifier_.end(), output);
        return identity_result;
    }
    HALResult get_boot_reason() const override { return HALResult::SUCCESS; }
    uint32_t get_reset_count() const override { return 0; }
    uint32_t get_operating_hours() const override { return 0; }

    BoardConfiguration configuration_{};
    std::array<uint8_t, 16> identifier_{};
    HALResult initialize_result = HALResult::SUCCESS;
    HALResult shutdown_result = HALResult::SUCCESS;
    HALResult power_on_test_result = HALResult::SUCCESS;
    HALResult continuous_test_result = HALResult::SUCCESS;
    HALResult identity_result = HALResult::SUCCESS;
    std::shared_ptr<std::vector<std::string>> events;
    std::string event_name;
    bool throw_on_initialize = false;
    bool throw_on_shutdown = false;
    mutable bool throw_on_identity = false;
    int initialize_calls = 0;
    int shutdown_calls = 0;
    int power_on_test_calls = 0;
    int continuous_test_calls = 0;

private:
    std::string serial_;
};

struct StartupFixture {
    StartupFixture() {
        auto factory = std::make_shared<StartupRTOSFactory>();
        inventory.application_platform = std::make_shared<StartupPlatform>(
            100, BoardType::AVIONICS_IMA, 0x100000, makeMpu(), factory);
        configureChannel(0,
            std::make_shared<StartupPlatform>(
                101, BoardType::FCC_MAIN_BOARD_REV_A, 0x200000, makeMpu()),
            std::make_shared<StartupBoard>("FCC-A", 0x20), "FCC-A", 101);
        configureChannel(1,
            std::make_shared<StartupPlatform>(
                102, BoardType::FCC_MAIN_BOARD_REV_A, 0x300000, makeMpu()),
            std::make_shared<StartupBoard>("FCC-B", 0x40), "FCC-B", 102);
    }

    static std::shared_ptr<MemoryProtectionUnit> makeMpu() {
        return std::make_shared<StartupMemoryProtectionUnit>();
    }

    void configureChannel(size_t index,
                          const std::shared_ptr<StartupPlatform>& platform,
                          const std::shared_ptr<StartupBoard>& board,
                          const std::string& serial,
                          uint32_t device_id) {
        auto& hardware = inventory.channels[index].hardware;
        hardware.instance_id = static_cast<int>(index);
        hardware.platform_hal = platform;
        hardware.board_support_package = board;
        hardware.expected_processor_device_id = device_id;
        hardware.expected_board_serial_number = serial;
        hardware.physical_resources.channel_id = static_cast<int>(index);
        hardware.physical_resources.processor.processor_id = "processor " + serial;
        platforms[index] = platform;
        boards[index] = board;
    }

    FCCBoardInventory inventory;
    std::array<std::shared_ptr<StartupPlatform>, 2> platforms;
    std::array<std::shared_ptr<StartupBoard>, 2> boards;
};

TEST(FCCBoardStartupTest, InitializesIndependentPhysicalBoardsAndLeavesBoardBITToFCCSetup) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-05 DR-FCC-06");
    StartupFixture fixture;
    auto events = std::make_shared<std::vector<std::string>>();
    auto app = std::dynamic_pointer_cast<StartupPlatform>(fixture.inventory.application_platform);
    ASSERT_NE(app, nullptr);
    app->events = events;
    app->event_name = "application";
    for (size_t index = 0; index < fixture.platforms.size(); ++index) {
        fixture.platforms[index]->events = events;
        fixture.platforms[index]->event_name = "platform " + std::to_string(index);
        fixture.boards[index]->events = events;
        fixture.boards[index]->event_name = "board " + std::to_string(index);
    }

    FCCBoardStartup startup;
    std::string error;
    EXPECT_EQ(startup.initialize(fixture.inventory, error), StatusCode::SUCCESS) << error;
    EXPECT_TRUE(error.empty());
    EXPECT_EQ(app->state, HALState::READY);
    EXPECT_EQ(app->self_test_calls, 1);
    EXPECT_EQ(fixture.platforms[0]->self_test_calls, 1);
    EXPECT_EQ(fixture.platforms[1]->self_test_calls, 1);
    EXPECT_EQ(fixture.boards[0]->initialize_calls, 1);
    EXPECT_EQ(fixture.boards[1]->initialize_calls, 1);
    EXPECT_EQ(fixture.boards[0]->power_on_test_calls, 0);
    EXPECT_EQ(fixture.boards[1]->power_on_test_calls, 0);
    EXPECT_EQ(fixture.boards[0]->continuous_test_calls, 0);
    EXPECT_EQ(fixture.boards[1]->continuous_test_calls, 0);
    EXPECT_EQ(startup.initialize(fixture.inventory, error), StatusCode::ALREADY_INITIALIZED);

    startup.shutdown();
    EXPECT_EQ(*events, (std::vector<std::string>{
        "board 0 initialize", "board 1 initialize", "board 1 shutdown",
        "board 0 shutdown", "platform 1 shutdown", "platform 0 shutdown",
        "application shutdown"}));
    startup.shutdown();
    EXPECT_EQ(events->size(), 7U);
}

TEST(FCCBoardStartupTest, RejectsMissingProtectedRTOSBeforeInitializingBoards) {
    RecordProperty("requirements", "DR-FCC-04 DR-FCC-05");
    StartupFixture fixture;
    auto factory = std::make_shared<StartupRTOSFactory>();
    factory->available = false;
    fixture.inventory.application_platform = std::make_shared<StartupPlatform>(
        100, BoardType::AVIONICS_IMA, 0x100000, StartupFixture::makeMpu(), factory);

    FCCBoardStartup startup;
    std::string error;
    EXPECT_EQ(startup.initialize(fixture.inventory, error),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("protected partitioned RTOS"), std::string::npos);
    EXPECT_EQ(fixture.boards[0]->initialize_calls, 0);
    EXPECT_EQ(fixture.boards[1]->initialize_calls, 0);
}

TEST(FCCBoardStartupTest, RequiresMemoryProtectionForTheSupervisingFCC) {
    RecordProperty("requirements", "DR-FCC-05");
    StartupFixture fixture;
    fixture.inventory.application_platform = std::make_shared<StartupPlatform>(
        100, BoardType::AVIONICS_IMA, 0x100000, nullptr, std::make_shared<StartupRTOSFactory>());
    FCCBoardStartup startup;
    std::string error;
    EXPECT_EQ(startup.initialize(fixture.inventory, error), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("memory protection unit"), std::string::npos) << error;
    EXPECT_EQ(fixture.boards[0]->initialize_calls, 0);
}

TEST(FCCBoardStartupTest, AcceptsGenericFCCTypeButRejectsConflictingBoardRevision) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-06");
    StartupFixture fixture;
    fixture.boards[0]->configuration_.board_type = BoardType::AVIONICS_FCC;
    FCCBoardStartup startup;
    std::string error;
    ASSERT_EQ(startup.initialize(fixture.inventory, error), StatusCode::OK) << error;
    startup.shutdown();
    fixture.boards[0]->configuration_.board_type = BoardType::FCC_MAIN_BOARD_REV_B;
    EXPECT_EQ(startup.initialize(fixture.inventory, error), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("identity verification"), std::string::npos) << error;
}

TEST(FCCBoardStartupTest, RejectsAliasedMemoryAndDuplicatePhysicalIdentities) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-05");
    {
        StartupFixture fixture;
        auto shared_mpu = fixture.platforms[0]->get_mpu();
        fixture.platforms[1] = std::make_shared<StartupPlatform>(
            102, BoardType::FCC_MAIN_BOARD_REV_A, 0x300000, shared_mpu);
        fixture.inventory.channels[1].hardware.platform_hal = fixture.platforms[1];

        FCCBoardStartup startup;
        std::string error;
        EXPECT_EQ(startup.initialize(fixture.inventory, error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("memory protection resources are aliased"), std::string::npos);
        EXPECT_EQ(fixture.boards[0]->initialize_calls, 0);
    }
    {
        StartupFixture fixture;
        fixture.boards[1]->identifier_ = fixture.boards[0]->identifier_;
        FCCBoardStartup startup;
        std::string error;
        EXPECT_EQ(startup.initialize(fixture.inventory, error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("unique identities are not independent"), std::string::npos);
        EXPECT_EQ(fixture.boards[0]->shutdown_calls, 1);
        EXPECT_EQ(fixture.boards[1]->shutdown_calls, 1);
    }
    {
        StartupFixture fixture;
        fixture.platforms[1] = std::make_shared<StartupPlatform>(
            101, BoardType::FCC_MAIN_BOARD_REV_A, 0x300000, StartupFixture::makeMpu());
        fixture.inventory.channels[1].hardware.platform_hal = fixture.platforms[1];
        fixture.inventory.channels[1].hardware.expected_processor_device_id = 101;
        FCCBoardStartup startup;
        std::string error;
        EXPECT_EQ(startup.initialize(fixture.inventory, error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("device identities are not independent"), std::string::npos);
        EXPECT_EQ(fixture.boards[0]->initialize_calls, 0);
    }
}

TEST(FCCBoardStartupTest, RejectsBoardSerialMismatchAndUnknownBoardIdentity) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-06");
    {
        StartupFixture fixture;
        fixture.inventory.channels[1].hardware.expected_board_serial_number = "FCC-C";
        FCCBoardStartup startup;
        std::string error;
        EXPECT_EQ(startup.initialize(fixture.inventory, error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("board identity verification failed"), std::string::npos);
        EXPECT_EQ(fixture.boards[0]->shutdown_calls, 1);
        EXPECT_EQ(fixture.boards[1]->shutdown_calls, 1);
    }
    {
        StartupFixture fixture;
        fixture.boards[0]->identifier_.fill(0);
        FCCBoardStartup startup;
        std::string error;
        EXPECT_EQ(startup.initialize(fixture.inventory, error),
                  StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_NE(error.find("board unique identity is unavailable"), std::string::npos);
        SCOPED_TRACE(error);
        EXPECT_EQ(fixture.boards[0]->initialize_calls, 1);
        EXPECT_EQ(fixture.boards[0]->shutdown_calls, 1);
        EXPECT_EQ(fixture.boards[1]->initialize_calls, 0);
        EXPECT_EQ(fixture.boards[1]->shutdown_calls, 0);
        EXPECT_EQ(fixture.platforms[0]->shutdown_calls, 1);
        EXPECT_EQ(fixture.platforms[1]->shutdown_calls, 1);
    }
}

TEST(FCCBoardStartupTest, UnwindsEveryOwnedResourceAfterBoardInitializationThrows) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-06");
    StartupFixture fixture;
    auto events = std::make_shared<std::vector<std::string>>();
    auto app = std::dynamic_pointer_cast<StartupPlatform>(fixture.inventory.application_platform);
    ASSERT_NE(app, nullptr);
    app->events = events;
    app->event_name = "application";
    for (size_t index = 0; index < fixture.platforms.size(); ++index) {
        fixture.platforms[index]->events = events;
        fixture.platforms[index]->event_name = "platform " + std::to_string(index);
        fixture.boards[index]->events = events;
        fixture.boards[index]->event_name = "board " + std::to_string(index);
    }
    fixture.boards[1]->throw_on_initialize = true;

    FCCBoardStartup startup;
    std::string error;
    EXPECT_EQ(startup.initialize(fixture.inventory, error),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_NE(error.find("raised an exception"), std::string::npos);
    EXPECT_EQ(*events, (std::vector<std::string>{
        "board 0 initialize", "board 1 initialize", "board 1 shutdown",
        "board 0 shutdown", "platform 1 shutdown", "platform 0 shutdown",
        "application shutdown"}));
    startup.shutdown();
    EXPECT_EQ(events->size(), 7U);
}

TEST(FCCBoardStartupTest, ContinuesReverseShutdownAndReportsFailures) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-05");
    StartupFixture fixture;
    auto events = std::make_shared<std::vector<std::string>>();
    auto app = std::dynamic_pointer_cast<StartupPlatform>(fixture.inventory.application_platform);
    ASSERT_NE(app, nullptr);
    app->events = events;
    app->event_name = "application";
    for (size_t index = 0; index < fixture.platforms.size(); ++index) {
        fixture.platforms[index]->events = events;
        fixture.platforms[index]->event_name = "platform " + std::to_string(index);
        fixture.boards[index]->events = events;
        fixture.boards[index]->event_name = "board " + std::to_string(index);
    }

    FCCBoardStartup startup;
    std::string error;
    ASSERT_EQ(startup.initialize(fixture.inventory, error), StatusCode::SUCCESS) << error;
    fixture.boards[1]->shutdown_result = HALResult::ERROR_HARDWARE_FAULT;
    fixture.platforms[1]->throw_on_shutdown = true;
    fixture.platforms[0]->shutdown_result = HALResult::ERROR_HARDWARE_FAULT;
    app->throw_on_shutdown = true;

    testing::internal::CaptureStderr();
    startup.shutdown();
    const std::string diagnostics = testing::internal::GetCapturedStderr();
    EXPECT_NE(diagnostics.find("FCC board 1 shutdown failed"), std::string::npos);
    EXPECT_NE(diagnostics.find("FCC platform 1 shutdown raised an exception"),
              std::string::npos);
    EXPECT_NE(diagnostics.find("FCC platform 0 shutdown failed"), std::string::npos);
    EXPECT_NE(diagnostics.find("FCC application platform shutdown raised an exception"),
              std::string::npos);
    EXPECT_EQ(events->size(), 7U);
    EXPECT_EQ(events->at(2), "board 1 shutdown");
    EXPECT_EQ(events->at(3), "board 0 shutdown");
    EXPECT_EQ(events->at(4), "platform 1 shutdown");
    EXPECT_EQ(events->at(5), "platform 0 shutdown");
    EXPECT_EQ(events->at(6), "application shutdown");
}

TEST(FCCBoardStartupTest, PreservesResourcesThatWereAlreadyInitialized) {
    RecordProperty("requirements", "SR-FCC-01 DR-FCC-05");
    StartupFixture fixture;
    auto app = std::dynamic_pointer_cast<StartupPlatform>(fixture.inventory.application_platform);
    ASSERT_NE(app, nullptr);
    app->state = HALState::READY;
    fixture.platforms[0]->state = HALState::READY;
    fixture.platforms[1]->state = HALState::READY;
    fixture.boards[0]->initialize_result = HALResult::ERROR_ALREADY_INITIALIZED;
    fixture.boards[1]->initialize_result = HALResult::ERROR_ALREADY_INITIALIZED;

    FCCBoardStartup startup;
    std::string error;
    EXPECT_EQ(startup.initialize(fixture.inventory, error), StatusCode::SUCCESS) << error;
    startup.shutdown();
    EXPECT_EQ(app->shutdown_calls, 0);
    EXPECT_EQ(fixture.platforms[0]->shutdown_calls, 0);
    EXPECT_EQ(fixture.platforms[1]->shutdown_calls, 0);
    EXPECT_EQ(fixture.boards[0]->shutdown_calls, 0);
    EXPECT_EQ(fixture.boards[1]->shutdown_calls, 0);
}

}
}
