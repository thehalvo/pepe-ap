#include "fcc_board_actuators.h"

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ap {
namespace {

class BoardTestActuator final : public ActuatorInterface {
public:
    BoardTestActuator(ActuatorConfig config, ActuatorHardwareIdentity identity)
        : config_(std::move(config)), identity_(std::move(identity)) {}

    ActuatorHardwareIdentity getHardwareIdentity() const override {
        return identity_;
    }

    StatusCode initialize(const ActuatorConfig& config) override {
        ++initialize_calls;
        config_ = config;
        return initialize_result;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        if (!enabled_) return StatusCode::ERROR_NOT_INITIALIZED;
        if (std::chrono::steady_clock::now() >= command.valid_until) {
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        ++command_calls;
        observed_deadline = command.valid_until;
        return command_result;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        status = ActuatorStatus{};
        status.timestamp = std::chrono::steady_clock::now();
        status.health = enabled_ ? ActuatorHealth::HEALTHY : ActuatorHealth::DEGRADED;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        ++self_test_calls;
        return self_test_result;
    }

    StatusCode setEnabled(bool enable) override {
        ++enable_calls;
        if (!enable && throw_on_disable) throw std::runtime_error("Driver fault");
        enabled_ = enable;
        return enable ? StatusCode::OK : disable_result;
    }

    bool isEnabled() const override {
        return enabled_;
    }

    const ActuatorConfig& getConfig() const override {
        return config_;
    }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)>) override {}

    std::map<std::string, double> getTimingMetrics() const override {
        return {};
    }

    std::atomic<size_t> initialize_calls{0};
    std::atomic<size_t> enable_calls{0};
    std::atomic<size_t> self_test_calls{0};
    std::atomic<size_t> command_calls{0};
    TimePoint observed_deadline{};
    StatusCode initialize_result = StatusCode::OK;
    bool throw_on_disable = false;
    StatusCode disable_result = StatusCode::OK;
    StatusCode self_test_result = StatusCode::OK;
    StatusCode command_result = StatusCode::OK;

private:
    ActuatorConfig config_;
    ActuatorHardwareIdentity identity_;
    bool enabled_ = false;
};

ActuatorConfig makeConfiguration(const AircraftConfiguration& aircraft,
                                 ControlSurfaceType surface, size_t path) {
    ActuatorConfig config;
    config.actuator_id = "BOARD_TEST_ACTUATOR_" + std::to_string(path);
    config.bus_device = "BOARD_TEST_DEVICE_" + std::to_string(path);
    config.channel_number = static_cast<uint32_t>(path + 1);
    config.update_rate_hz = 50.0;
    config.feedback_rate_hz = 50.0;
    config.redundant_channel = path % 2 != 0;

    switch (surface) {
        case ControlSurfaceType::ELEVATOR_LEFT:
        case ControlSurfaceType::ELEVATOR_RIGHT:
            config.type = ActuatorType::ELEVATOR;
            config.min_position = aircraft.control_surfaces.elevator.min_deflection_deg;
            config.max_position = aircraft.control_surfaces.elevator.max_deflection_deg;
            config.max_rate = aircraft.control_surfaces.elevator.max_rate_deg_per_sec;
            break;
        case ControlSurfaceType::AILERON_LEFT:
        case ControlSurfaceType::AILERON_RIGHT:
            config.type = ActuatorType::AILERON;
            config.min_position = aircraft.control_surfaces.aileron.min_deflection_deg;
            config.max_position = aircraft.control_surfaces.aileron.max_deflection_deg;
            config.max_rate = aircraft.control_surfaces.aileron.max_rate_deg_per_sec;
            break;
        case ControlSurfaceType::RUDDER_UPPER:
            config.type = ActuatorType::RUDDER;
            config.min_position = aircraft.control_surfaces.rudder.min_deflection_deg;
            config.max_position = aircraft.control_surfaces.rudder.max_deflection_deg;
            config.max_rate = aircraft.control_surfaces.rudder.max_rate_deg_per_sec;
            break;
        default:
            break;
    }
    return config;
}

ActuatorHardwareIdentity makeIdentity(size_t path) {
    const std::string suffix = std::to_string(path);
    ActuatorHardwareIdentity identity;
    identity.verified = true;
    identity.enforces_command_deadline = true;
    identity.actuator_serial_number = "BOARD_TEST_ACTUATOR_SERIAL_" + suffix;
    identity.controller_serial_number = "BOARD_TEST_CONTROLLER_SERIAL_" + suffix;
    identity.power_source_serial_number = "BOARD_TEST_POWER_SERIAL_" + suffix;
    identity.io_board_serial_number = "BOARD_TEST_IO_SERIAL_" + suffix;
    identity.isolation_domain = "BOARD_TEST_ISOLATION_" + suffix;
    return identity;
}

std::vector<FCCBoardActuatorBinding> makeBindings(
    const AircraftConfiguration& aircraft) {
    const std::array<ControlSurfaceType, 5> surfaces = {
        ControlSurfaceType::ELEVATOR_LEFT,
        ControlSurfaceType::ELEVATOR_RIGHT,
        ControlSurfaceType::AILERON_LEFT,
        ControlSurfaceType::AILERON_RIGHT,
        ControlSurfaceType::RUDDER_UPPER
    };

    std::vector<FCCBoardActuatorBinding> bindings;
    size_t path = 0;
    for (const auto surface : surfaces) {
        for (size_t redundant = 0; redundant < 2; ++redundant) {
            auto config = makeConfiguration(aircraft, surface, path);
            auto driver = std::make_shared<BoardTestActuator>(config, makeIdentity(path));
            bindings.push_back({surface, config, std::move(driver), redundant != 0});
            ++path;
        }
    }
    return bindings;
}

std::shared_ptr<BoardTestActuator> driverAt(
    const std::vector<FCCBoardActuatorBinding>& bindings, size_t index) {
    return std::dynamic_pointer_cast<BoardTestActuator>(bindings.at(index).driver);
}

TEST(FCCBoardActuatorManagerFactoryTest, PublishesOnlyVerifiedDualPathManager) {
    RecordProperty("requirements",
                   "FR-FCC-01 FR-FCC-03 FR-FCC-05 IR-FCC-02 PR-FCC-01 PR-FCC-06 PR-FCC-07 DR-FCC-04 DR-FCC-05 DR-FCC-06");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::OK);

    ASSERT_NE(manager, nullptr);
    EXPECT_EQ(manager->getConfiguredActuatorCount(), bindings.size());
    EXPECT_TRUE(manager->hasIndependentPhysicalPaths());
    EXPECT_TRUE(manager->hasOperationalPathToEachSurface());
    EXPECT_TRUE(manager->areAllActuatorsHealthy());
    for (size_t index = 0; index < bindings.size(); ++index) {
        const auto driver = driverAt(bindings, index);
        ASSERT_NE(driver, nullptr);
        EXPECT_EQ(driver->initialize_calls.load(), 1U);
        EXPECT_EQ(driver->self_test_calls.load(), 1U);
    }

    EXPECT_EQ(manager->initialize(), StatusCode::OK);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_EQ(driverAt(bindings, index)->initialize_calls.load(), 1U);
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    const auto permitted = [] { return true; };
    const ControlSurfaceDeflections frame;
    EXPECT_EQ(manager->trySendCommands(frame, false, nullptr, permitted, nullptr, deadline),
              StatusCode::OK);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_EQ(driverAt(bindings, index)->observed_deadline, deadline);
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsIncompleteInventoryBeforeInitialization) {
    RecordProperty("requirements", "IR-FCC-02 DR-FCC-06");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    bindings.pop_back();
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(manager, nullptr);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_EQ(driverAt(bindings, index)->initialize_calls.load(), 0U);
        EXPECT_FALSE(driverAt(bindings, index)->isEnabled());
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsIncorrectRateAndDisablesDrivers) {
    RecordProperty("requirements", "IR-FCC-02 PR-FCC-01");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    bindings[0].config.update_rate_hz = 40.0;
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(manager, nullptr);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_EQ(driverAt(bindings, index)->initialize_calls.load(), 0U);
        EXPECT_FALSE(driverAt(bindings, index)->isEnabled());
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsIncorrectActuatorTypeBeforeEnable) {
    RecordProperty("requirements", "IR-FCC-02 SR-FCC-01");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    bindings.front().config.type = ActuatorType::RUDDER;
    bindings.front().driver = std::make_shared<BoardTestActuator>(
        bindings.front().config, makeIdentity(0));
    std::shared_ptr<ControlSurfaceActuatorManager> manager;
    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driverAt(bindings, 0)->initialize_calls.load(), 0U);
    EXPECT_EQ(manager, nullptr);
}

TEST(FCCBoardActuatorManagerFactoryTest, ShutdownContinuesAfterDriverException) {
    RecordProperty("requirements", "IR-FCC-02 SR-FCC-06 SR-FCC-09");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    std::shared_ptr<ControlSurfaceActuatorManager> manager;
    ASSERT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::OK);
    auto failed = driverAt(bindings, 0);
    failed->throw_on_disable = true;
    EXPECT_EQ(manager->emergencyShutdown(), StatusCode::ERROR_GENERAL);
    for (size_t index = 1; index < bindings.size(); ++index) {
        EXPECT_FALSE(bindings[index].driver->isEnabled());
    }
    failed->throw_on_disable = false;
    EXPECT_EQ(manager->emergencyShutdown(), StatusCode::OK);
}

TEST(FCCBoardActuatorManagerFactoryTest, ChecksBothChannelsBeforeEnablingEither) {
    RecordProperty("requirements", "IR-FCC-02 SR-FCC-01 SR-FCC-05");
    AircraftConfiguration aircraft;
    auto primary = makeBindings(aircraft);
    auto secondary = makeBindings(aircraft);
    EXPECT_EQ(FCCBoardActuatorManagerFactory::validateChannelPair(primary, secondary, aircraft),
              StatusCode::ERROR_INVALID_PARAMETER);
    for (size_t i = 0; i < secondary.size(); ++i) {
        auto& binding = secondary[i];
        binding.config.bus_device += "_SECONDARY";
        binding.driver = std::make_shared<BoardTestActuator>(
            binding.config, makeIdentity(i + primary.size()));
    }
    EXPECT_EQ(FCCBoardActuatorManagerFactory::validateChannelPair(primary, secondary, aircraft),
              StatusCode::OK);
    ASSERT_EQ(primary.back().driver->setEnabled(true), StatusCode::OK);
    EXPECT_EQ(FCCBoardActuatorManagerFactory::validateChannelPair(primary, secondary, aircraft),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_FALSE(primary.back().driver->isEnabled());
    secondary.front() = primary.front();
    EXPECT_EQ(FCCBoardActuatorManagerFactory::validateChannelPair(primary, secondary, aircraft),
              StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(driverAt(primary, 0)->initialize_calls.load(), 0U);
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsDuplicateBusAddress) {
    RecordProperty("requirements", "IR-FCC-02 DR-FCC-06");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    ActuatorConfig duplicate_config = bindings[1].config;
    duplicate_config.bus_device = bindings[0].config.bus_device;
    duplicate_config.channel_number = bindings[0].config.channel_number;
    bindings[1].config = duplicate_config;
    bindings[1].driver = std::make_shared<BoardTestActuator>(
        duplicate_config, makeIdentity(1));
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(manager, nullptr);
    EXPECT_EQ(driverAt(bindings, 1)->initialize_calls.load(), 0U);
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsSharedControllerIdentityAndCleansUp) {
    RecordProperty("requirements", "SR-FCC-05 SR-FCC-06 DR-FCC-05");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    auto shared_identity = makeIdentity(0);
    shared_identity.controller_serial_number =
        bindings[1].driver->getHardwareIdentity().controller_serial_number;
    auto duplicate_controller = std::make_shared<BoardTestActuator>(
        bindings[0].config, shared_identity);
    bindings[0].driver = duplicate_controller;
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(manager, nullptr);
    EXPECT_EQ(duplicate_controller->initialize_calls.load(), 1U);
    EXPECT_FALSE(duplicate_controller->isEnabled());
    for (size_t index = 1; index < bindings.size(); ++index) {
        EXPECT_FALSE(driverAt(bindings, index)->isEnabled());
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, ReportsSelfTestFailureAndDisablesEveryPath) {
    RecordProperty("requirements", "SR-FCC-01 SR-FCC-05 SR-FCC-07");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    const auto failed_driver = driverAt(bindings, 7);
    failed_driver->self_test_result = StatusCode::ERROR_SELF_TEST_FAILURE;
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_SELF_TEST_FAILURE);
    EXPECT_EQ(manager, nullptr);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_FALSE(driverAt(bindings, index)->isEnabled());
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, RejectsUnverifiedDeadlineIdentity) {
    RecordProperty("requirements", "SR-FCC-06 SR-FCC-07 DR-FCC-05");
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    auto identity = makeIdentity(0);
    identity.enforces_command_deadline = false;
    bindings[0].driver = std::make_shared<BoardTestActuator>(bindings[0].config, identity);
    std::shared_ptr<ControlSurfaceActuatorManager> manager;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(manager, nullptr);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_FALSE(driverAt(bindings, index)->isEnabled());
    }
}

TEST(FCCBoardActuatorManagerFactoryTest, PreservesExistingPublishedManager) {
    AircraftConfiguration aircraft;
    auto bindings = makeBindings(aircraft);
    auto existing = std::make_shared<ControlSurfaceActuatorManager>();
    auto manager = existing;

    EXPECT_EQ(FCCBoardActuatorManagerFactory::createVerifiedManager(
                  bindings, aircraft, manager), StatusCode::ERROR_INVALID_STATE);
    EXPECT_EQ(manager, existing);
    for (size_t index = 0; index < bindings.size(); ++index) {
        EXPECT_EQ(driverAt(bindings, index)->initialize_calls.load(), 0U);
    }
}

}
}
