#include "actuator_interface.h"
#include "fep_display_status_builder.h"
#include "fep_warning_coordinator.h"
#include "stall_protection.h"
#include "sps_failure_annunciation.h"
#include "warning_system.h"
#include "external_warning_interface.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>

using namespace ap;

namespace {

class MockStickShaker final : public StickShakerInterface {
public:
    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        return StatusCode::SUCCESS;
    }

    StatusCode sendCommand(const ActuatorCommand& command) override {
        force_ = command.engage ? command.force : 0.0;
        status_.actual_force = force_;
        return StatusCode::SUCCESS;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        if (fail_status_read) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        status = status_;
        status.actual_force = feedback.value_or(force_);
        status.force_valid = feedback_valid;
        return StatusCode::SUCCESS;
    }

    StatusCode performSelfTest() override {
        return StatusCode::SUCCESS;
    }

    StatusCode setEnabled(bool enable) override {
        enabled_ = enable;
        return StatusCode::SUCCESS;
    }

    bool isEnabled() const override {
        return enabled_;
    }

    const ActuatorConfig& getConfig() const override {
        return config_;
    }

    void registerStatusCallback(
        std::function<void(const ActuatorStatus&)> callback) override {
        callback_ = std::move(callback);
    }

    std::map<std::string, double> getTimingMetrics() const override {
        return {};
    }

    StatusCode setVibrationPattern(double, double, int) override {
        return StatusCode::SUCCESS;
    }

    StatusCode activateShaker(double intensity, uint32_t) override {
        ++activation_count;
        if (fail_activation) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        force_ = intensity;
        status_.actual_force = force_;
        return StatusCode::SUCCESS;
    }

    StatusCode deactivateShaker(uint32_t) override {
        ++deactivation_count;
        if (fail_deactivation) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        force_ = 0.0;
        status_.actual_force = 0.0;
        return StatusCode::SUCCESS;
    }

    double getVibrationFeedback() const override {
        return force_;
    }

    void publishHealth(ActuatorHealth health, uint32_t fault_code) {
        status_.health = health;
        status_.fault_code = fault_code;
        if (callback_) {
            callback_(status_);
        }
    }

    bool fail_status_read = false;
    bool feedback_valid = true;
    std::optional<double> feedback;
    bool fail_activation = false;
    bool fail_deactivation = false;
    int activation_count = 0;
    int deactivation_count = 0;

private:
    ActuatorConfig config_;
    ActuatorStatus status_;
    std::function<void(const ActuatorStatus&)> callback_;
    bool enabled_ = true;
    double force_ = 0.0;
};

std::unique_ptr<MockStickShaker> makeHealthyHardware() {
    auto hardware = std::make_unique<MockStickShaker>();
    ActuatorConfig config;
    config.actuator_id = "TEST_STICK_SHAKER";
    EXPECT_EQ(hardware->initialize(config), StatusCode::SUCCESS);
    return hardware;
}

struct WarningRig {
    std::unique_ptr<WarningSystem> warning_system = createWarningSystem();
    std::unique_ptr<ExternalWarningInterface> external_warning =
        createExternalWarningInterface();

    bool initialize() {
        if (!warning_system || warning_system->initialize() != StatusCode::SUCCESS ||
            !external_warning) {
            return false;
        }
        ExternalWarningConfig config;
        config.max_propagation_delay = std::chrono::milliseconds(100);
        config.max_acknowledgment_time = std::chrono::milliseconds(500);
        return external_warning->initialize(config) == StatusCode::SUCCESS;
    }
};

class ShakerTestSPS final : public StandardSPS {
public:
    using StandardSPS::StandardSPS;

    StatusCode requestSPSShaker(const AircraftState& state, bool active) {
        state_ = active ? StallProtectionState::STALL_WARNING
                        : StallProtectionState::NORMAL;
        return updateStickShaker(state);
    }
};

class FailedHealthStickShaker final : public StickShaker {
public:
    void markControllerFailed() {
        health_status_ = HealthStatus::FAILED;
    }
};

EnvelopeLimit makeAoALimit(bool approaching, bool exceeding = false) {
    EnvelopeLimit limit{};
    limit.type = LimitType::MAX_AOA;
    limit.soft_limit = 13.0;
    limit.hard_limit = 15.0;
    limit.current_value = 14.0;
    limit.approaching = approaching;
    limit.exceeding = exceeding;
    limit.name = "Maximum angle of attack";
    return limit;
}

TEST(SharedStickShakerControlTest, CombinesIndependentRequestsAndUsesMaximumIntensity) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);
    EXPECT_EQ(hardware_view->deactivation_count, 0);

    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.4),
              StatusCode::SUCCESS);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.7),
              StatusCode::SUCCESS);
    EXPECT_TRUE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.7);

    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, false),
              StatusCode::SUCCESS);
    EXPECT_TRUE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.7);
    EXPECT_EQ(hardware_view->deactivation_count, 0);

    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, false),
              StatusCode::SUCCESS);
    EXPECT_FALSE(control->isActive());
    EXPECT_EQ(hardware_view->deactivation_count, 1);
}

TEST(SharedStickShakerControlTest, KeepsRequestsThroughHardwareFaultAndRecoversFromCallback) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.8),
              StatusCode::SUCCESS);

    hardware_view->publishHealth(ActuatorHealth::DEGRADED, 0x2101U);
    control->update(0.02);
    auto state = control->getDeviceState();
    EXPECT_TRUE(state.requested[static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    EXPECT_FALSE(state.active);
    EXPECT_TRUE(state.hardware_faulted);
    EXPECT_EQ(state.hardware_health, ActuatorHealth::DEGRADED);
    EXPECT_EQ(state.fault_code, 0x2101U);
    EXPECT_FALSE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.0);

    hardware_view->publishHealth(ActuatorHealth::HEALTHY, 0U);
    control->update(0.02);
    state = control->getDeviceState();
    EXPECT_TRUE(state.active);
    EXPECT_FALSE(state.hardware_faulted);
    EXPECT_EQ(hardware_view->activation_count, 2);
    EXPECT_TRUE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.8);
}

TEST(SharedStickShakerControlTest, ShakerFailurePreservesStallCalculationAndAnnunciatesRecovery) {
    RecordProperty("requirements", "SR-SP-06 FR-SP-04");
    auto shaker = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    auto* device = hardware.get();
    ASSERT_EQ(shaker->installHardware(std::move(hardware)), StatusCode::OK);
    StandardSPS sps(AircraftConfiguration{}, nullptr, shaker);
    auto failures = std::make_shared<SPSFailureAnnunciationController>();
    ASSERT_EQ(sps.setFailureAnnunciationController(failures), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    sps.setStallAoA(15.0);
    sps.setWarningMargin(5.0);

    AircraftState state;
    state.airspeed = 180.0;
    state.angle_of_attack = 12.0;
    auto probes = state.sensor_status.physicalAoAChannels();
    probes[0].sensor_id = "left_vane";
    probes[1].sensor_id = "right_vane";
    const auto update = [&]() {
        state.timestamp = std::chrono::steady_clock::now();
        for (const auto& probe : probes) {
            if (probe.sensor_id.empty()) continue;
            probe.reading_available = true;
            probe.value = state.angle_of_attack;
            probe.timestamp = state.timestamp;
        }
        return sps.update(state);
    };
    device->publishHealth(ActuatorHealth::FAILED, 0xF001U);
    for (int sample = 0; sample < 3; ++sample) {
        EXPECT_EQ(update(), StatusCode::ERROR_HARDWARE_FAILURE);
        EXPECT_TRUE(sps.isLastUpdateFailureIsolated());
    }
    EXPECT_EQ(sps.getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps.getStickShakerStatus().activation_failed);
    EXPECT_TRUE(failures->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));
    ControlCommands climb;
    climb.valid = true;
    climb.elevator = -0.5;
    EXPECT_GT(sps.protectCommands(climb).elevator, climb.elevator);

    device->publishHealth(ActuatorHealth::HEALTHY, 0U);
    // The first healthy report releases the fault latch on the following cycle.
    EXPECT_EQ(update(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_EQ(update(), StatusCode::OK);
    EXPECT_FALSE(sps.isLastUpdateFailureIsolated());
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_FALSE(failures->isFailureActive(SPSFailureMode::STICK_SHAKER_MOTOR_FAILURE));
}

TEST(SharedStickShakerControlTest, FailedCommandRemainsVisibleUntilSuccessfulRetry) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    hardware_view->fail_activation = true;
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);

    EXPECT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.8),
              StatusCode::ERROR_HARDWARE_FAILURE);
    auto state = control->getDeviceState();
    EXPECT_TRUE(state.hardware_faulted);
    EXPECT_EQ(state.hardware_health, ActuatorHealth::FAILED);
    EXPECT_EQ(state.fault_code, 0xF005U);
    EXPECT_FALSE(state.active);
    EXPECT_FALSE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.0);

    control->update(0.02);
    state = control->getDeviceState();
    EXPECT_TRUE(state.hardware_faulted);
    EXPECT_EQ(state.fault_code, 0xF005U);

    hardware_view->fail_activation = false;
    control->update(0.02);
    state = control->getDeviceState();
    EXPECT_TRUE(state.active);
    EXPECT_FALSE(state.hardware_faulted);
    EXPECT_EQ(state.fault_code, 0U);
    EXPECT_EQ(hardware_view->activation_count, 3);
}

TEST(SharedStickShakerControlTest, FailedStopPreservesFeedbackAndRetries) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.6),
              StatusCode::SUCCESS);

    hardware_view->fail_deactivation = true;
    EXPECT_EQ(control->setRequest(StickShaker::RequestSource::FEP, false),
              StatusCode::ERROR_HARDWARE_FAILURE);
    auto state = control->getDeviceState();
    EXPECT_TRUE(state.active);
    EXPECT_DOUBLE_EQ(state.intensity, 0.6);
    EXPECT_TRUE(state.hardware_faulted);
    EXPECT_EQ(state.fault_code, 0xF006U);
    EXPECT_TRUE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.6);

    hardware_view->fail_deactivation = false;
    control->update(0.02);
    state = control->getDeviceState();
    EXPECT_FALSE(state.active);
    EXPECT_FALSE(state.hardware_faulted);
    EXPECT_EQ(state.fault_code, 0U);
    EXPECT_FALSE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.0);
    EXPECT_EQ(hardware_view->deactivation_count, 2);
}

TEST(SharedStickShakerControlTest, FailedSoftwareHealthIsConsistentAcrossFEPAndSPSViews) {
    RecordProperty("requirements", "IR-SP-03");
    auto control = std::make_shared<FailedHealthStickShaker>();
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.7),
              StatusCode::OK);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.5),
              StatusCode::OK);
    control->markControllerFailed();

    const auto device = control->getDeviceState();
    EXPECT_TRUE(device.hardware_faulted);
    EXPECT_EQ(device.hardware_health, ActuatorHealth::FAILED);
    EXPECT_FALSE(device.active);
    EXPECT_DOUBLE_EQ(device.intensity, 0.0);
    EXPECT_FALSE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.0);

    FEPWarningCoordinator fep_coordinator(nullptr, nullptr, control.get());
    const auto fep_state = fep_coordinator.getStickShakerState();
    EXPECT_FALSE(fep_state.active);
    EXPECT_EQ(fep_state.hardware_health, ActuatorHealth::FAILED);

    AircraftConfiguration config;
    StandardSPS sps(config, nullptr, control);
    const auto sps_state = sps.getStickShakerStatus();
    EXPECT_FALSE(sps_state.active);
    EXPECT_TRUE(sps_state.hardware_faulted);
    EXPECT_TRUE(sps_state.activation_failed);
}

TEST(SharedStickShakerControlTest, InstallsHealthyHardwareWithoutIdleStopAndAppliesPendingRequest) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto idle_control = std::make_shared<StickShaker>();
    auto idle_hardware = makeHealthyHardware();
    MockStickShaker* idle_hardware_view = idle_hardware.get();
    ASSERT_EQ(idle_control->installHardware(std::move(idle_hardware)), StatusCode::SUCCESS);
    EXPECT_EQ(idle_hardware_view->deactivation_count, 0);

    auto pending_control = std::make_shared<StickShaker>();
    ASSERT_EQ(pending_control->setRequest(StickShaker::RequestSource::FEP, true, 0.5),
              StatusCode::SUCCESS);
    auto pending_hardware = makeHealthyHardware();
    MockStickShaker* pending_hardware_view = pending_hardware.get();
    ASSERT_EQ(pending_control->installHardware(std::move(pending_hardware)),
              StatusCode::SUCCESS);
    EXPECT_TRUE(pending_control->isActive());
    EXPECT_EQ(pending_hardware_view->activation_count, 1);
    EXPECT_EQ(pending_hardware_view->deactivation_count, 0);

    auto failed_control = std::make_shared<StickShaker>();
    ASSERT_EQ(failed_control->setRequest(StickShaker::RequestSource::FEP, true, 0.5),
              StatusCode::SUCCESS);
    auto rejected_hardware = makeHealthyHardware();
    MockStickShaker* rejected_hardware_view = rejected_hardware.get();
    rejected_hardware_view->fail_activation = true;
    EXPECT_EQ(failed_control->installHardware(std::move(rejected_hardware)),
              StatusCode::ERROR_HARDWARE_FAILURE);
    rejected_hardware_view->fail_activation = false;
    failed_control->update(0.02);
    EXPECT_TRUE(failed_control->isActive());
    EXPECT_EQ(rejected_hardware_view->activation_count, 2);

    auto unreadable_control = std::make_shared<StickShaker>();
    auto unreadable_hardware = makeHealthyHardware();
    unreadable_hardware->fail_status_read = true;
    EXPECT_EQ(unreadable_control->installHardware(std::move(unreadable_hardware)),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_TRUE(unreadable_control->getDeviceState().hardware_faulted);
}

TEST(SharedStickShakerControlTest, AcceptsAoARequestWithoutOptionalSpeedEstimate) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    EXPECT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.5,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  std::numeric_limits<double>::quiet_NaN()),
              StatusCode::SUCCESS);
    EXPECT_TRUE(control->isActive());
}

TEST(SharedStickShakerControlTest, FEPAndSPSShareActualStateAndDisplayIntensity) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);

    WarningRig rig;
    ASSERT_TRUE(rig.initialize());
    FEPWarningCoordinator coordinator(
        rig.warning_system.get(), rig.external_warning.get(), control.get());
    ASSERT_EQ(coordinator.initialize(), StatusCode::SUCCESS);
    AircraftConfiguration config;
    StandardFEP fep(config, nullptr, {}, control);
    FEPDisplayStatusBuilder display_builder(&fep);
    display_builder.setWarningCoordinator(&coordinator);
    ShakerTestSPS sps(config, nullptr, control);

    AircraftState state;
    state.angle_of_attack = 14.0;
    state.airspeed = 130.0;
    state.vstall_current = 100.0;
    ASSERT_EQ(coordinator.updateWarnings({makeAoALimit(true)}, state), StatusCode::SUCCESS);
    ASSERT_TRUE(control->getDeviceState().requested[
        static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    ASSERT_EQ(sps.requestSPSShaker(state, true), StatusCode::SUCCESS);
    auto device_state = control->getDeviceState();
    EXPECT_TRUE(device_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    EXPECT_TRUE(device_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::SPS)]);
    EXPECT_TRUE(device_state.active);
    const double sps_intensity = device_state.requested_intensity[
        static_cast<std::size_t>(StickShaker::RequestSource::SPS)];
    EXPECT_DOUBLE_EQ(device_state.intensity, std::max(
        device_state.requested_intensity[static_cast<std::size_t>(StickShaker::RequestSource::FEP)],
        sps_intensity));

    const auto sps_display = display_builder.build(state);
    EXPECT_DOUBLE_EQ(sps_display.warning_intensity.stick_shaker_intensity,
                     device_state.intensity);

    ASSERT_EQ(coordinator.updateWarnings({}, state), StatusCode::SUCCESS);
    device_state = control->getDeviceState();
    EXPECT_FALSE(device_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    EXPECT_TRUE(device_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::SPS)]);
    EXPECT_TRUE(device_state.active);
    EXPECT_DOUBLE_EQ(device_state.intensity, sps_intensity);
    const auto fep_released_display = display_builder.build(state);
    EXPECT_DOUBLE_EQ(fep_released_display.warning_intensity.stick_shaker_intensity,
                     sps_intensity);

    ASSERT_EQ(sps.requestSPSShaker(state, false), StatusCode::SUCCESS);
    EXPECT_FALSE(control->getDeviceState().active);
    EXPECT_FALSE(control->hasRequest(StickShaker::RequestSource::SPS));
}

TEST(SharedStickShakerControlTest, ReportsFEPCommandFaultAfterUpdatingWarnings) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    hardware_view->fail_activation = true;
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);

    WarningRig rig;
    ASSERT_TRUE(rig.initialize());
    FEPWarningCoordinator coordinator(
        rig.warning_system.get(), rig.external_warning.get(), control.get());
    ASSERT_EQ(coordinator.initialize(), StatusCode::SUCCESS);
    AircraftState state;
    state.angle_of_attack = 14.0;
    state.airspeed = std::numeric_limits<double>::quiet_NaN();

    EXPECT_EQ(coordinator.updateWarnings({makeAoALimit(true)}, state),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_TRUE(rig.warning_system->isWarningActive("FEP_STALL_APPROACHING"));
    EXPECT_TRUE(coordinator.getCautionLightState().stall_warning_light_active);
    const auto shaker_state = coordinator.getStickShakerState();
    EXPECT_FALSE(shaker_state.active);
    EXPECT_EQ(shaker_state.hardware_health, ActuatorHealth::FAILED);
    EXPECT_EQ(shaker_state.fault_code, 0xF005U);
}

TEST(SharedStickShakerControlTest, FailedIntensityChangePreservesActualShakerAndBothWarnings) {
    RecordProperty("requirements", "IR-FEP-04 FR-FEP-08 IR-SP-03 FR-SP-04 SR-SP-06");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    MockStickShaker* hardware_view = hardware.get();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::SUCCESS);

    WarningRig rig;
    ASSERT_TRUE(rig.initialize());
    FEPWarningCoordinator coordinator(
        rig.warning_system.get(), rig.external_warning.get(), control.get());
    ASSERT_EQ(coordinator.initialize(), StatusCode::SUCCESS);
    AircraftConfiguration config;
    ShakerTestSPS sps(config, nullptr, control);
    AircraftState state;
    state.angle_of_attack = 14.0;
    state.airspeed = 130.0;
    state.vstall_current = 100.0;

    ASSERT_EQ(coordinator.updateWarnings({makeAoALimit(true)}, state),
              StatusCode::SUCCESS);
    ASSERT_TRUE(control->isActive());
    const double previous_intensity = control->getIntensity();

    hardware_view->fail_activation = true;
    EXPECT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.9),
              StatusCode::ERROR_HARDWARE_FAILURE);

    const auto device = control->getDeviceState();
    EXPECT_TRUE(device.active);
    EXPECT_DOUBLE_EQ(device.intensity, previous_intensity);
    EXPECT_TRUE(device.hardware_faulted);
    EXPECT_EQ(device.hardware_health, ActuatorHealth::FAILED);
    EXPECT_EQ(device.fault_code, 0xF005U);
    EXPECT_EQ(control->getHealthStatus(), StickShaker::HealthStatus::FAILED);

    const auto fep_status = coordinator.getStickShakerState();
    EXPECT_TRUE(fep_status.active);
    EXPECT_DOUBLE_EQ(fep_status.intensity, previous_intensity);
    EXPECT_EQ(fep_status.hardware_health, ActuatorHealth::FAILED);
    EXPECT_EQ(fep_status.fault_code, 0xF005U);

    const auto sps_status = sps.getStickShakerStatus();
    EXPECT_TRUE(sps_status.active);
    EXPECT_DOUBLE_EQ(sps_status.intensity, previous_intensity);
    EXPECT_TRUE(sps_status.hardware_faulted);
    EXPECT_EQ(sps_status.hardware_fault_code, 0xF005U);
    EXPECT_TRUE(rig.warning_system->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));

    EXPECT_EQ(coordinator.updateWarnings({}, state), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(control->hasRequest(StickShaker::RequestSource::FEP));
    EXPECT_TRUE(control->hasRequest(StickShaker::RequestSource::SPS));
    EXPECT_TRUE(control->getDeviceState().active);
    EXPECT_TRUE(rig.warning_system->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));

    hardware_view->fail_activation = false;
    control->update(0.02);
    EXPECT_FALSE(control->getDeviceState().hardware_faulted);
    EXPECT_DOUBLE_EQ(control->getDeviceState().intensity, 0.9);
    ASSERT_EQ(coordinator.updateWarnings({}, state), StatusCode::SUCCESS);
    EXPECT_TRUE(control->getDeviceState().active);
    EXPECT_TRUE(rig.warning_system->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));

    ASSERT_EQ(sps.requestSPSShaker(state, false), StatusCode::SUCCESS);
    ASSERT_EQ(coordinator.updateWarnings({}, state), StatusCode::SUCCESS);
    EXPECT_FALSE(control->getDeviceState().active);
    EXPECT_FALSE(rig.warning_system->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
}

TEST(SharedStickShakerControlTest, InvalidFeedbackCannotConfirmActivationAfterARejectedCommand) {
    RecordProperty("requirements", "IR-FEP-04 IR-SP-03 SR-SP-06");
    StickShaker control;
    auto hardware = makeHealthyHardware();
    auto* motor = hardware.get();
    ASSERT_EQ(control.installHardware(std::move(hardware)), StatusCode::OK);
    ASSERT_EQ(control.setRequest(StickShaker::RequestSource::SPS, true, 0.6), StatusCode::OK);
    motor->fail_activation = true;
    motor->feedback_valid = false;
    EXPECT_EQ(control.setRequest(StickShaker::RequestSource::FEP, true, 0.8),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(control.getDeviceState().active);
    EXPECT_TRUE(control.getDeviceState().hardware_faulted);

    motor->feedback_valid = true;
    for (double value : {std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(), -0.1, 1.1}) {
        motor->feedback = value;
        control.update(0.02);
        const auto state = control.getDeviceState();
        EXPECT_FALSE(state.active);
        EXPECT_DOUBLE_EQ(state.intensity, 0.0);
        EXPECT_TRUE(state.hardware_faulted);
    }

    motor->feedback.reset();
    motor->fail_activation = false;
    ASSERT_EQ(control.setRequest(StickShaker::RequestSource::FEP, false), StatusCode::OK);
    EXPECT_TRUE(control.getDeviceState().active);
    EXPECT_DOUBLE_EQ(control.getIntensity(), 0.6);
    EXPECT_FALSE(control.getDeviceState().hardware_faulted);
    motor->fail_deactivation = true;
    motor->feedback_valid = false;
    EXPECT_EQ(control.setRequest(StickShaker::RequestSource::SPS, false),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_FALSE(control.getDeviceState().active);
    EXPECT_TRUE(control.getDeviceState().hardware_faulted);
}

TEST(SharedStickShakerControlTest, SPSDestructorReleasesOnlyItsRequest) {
    RecordProperty("requirements", "FR-FEP-08 IR-SP-03 FR-SP-04");
    auto control = std::make_shared<StickShaker>();
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.4),
              StatusCode::SUCCESS);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.7),
              StatusCode::SUCCESS);
    AircraftConfiguration config;
    {
        StandardSPS sps(config, nullptr, control);
    }
    EXPECT_TRUE(control->hasRequest(StickShaker::RequestSource::FEP));
    EXPECT_FALSE(control->hasRequest(StickShaker::RequestSource::SPS));
    EXPECT_TRUE(control->isActive());
    EXPECT_DOUBLE_EQ(control->getIntensity(), 0.4);
}

TEST(SharedStickShakerControlTest, DisabledSPSRetriesFailedStopWithoutNewSensorData) {
    RecordProperty("requirements", "IR-SP-03 IR-SP-04");
    auto control = std::make_shared<StickShaker>();
    auto hardware = makeHealthyHardware();
    auto* motor = hardware.get();
    ASSERT_EQ(control->installHardware(std::move(hardware)), StatusCode::OK);
    StandardSPS sps(AircraftConfiguration{}, nullptr, control);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.6),
              StatusCode::OK);

    motor->fail_deactivation = true;
    sps.setEnabled(false);
    EXPECT_EQ(motor->deactivation_count, 1);
    EXPECT_TRUE(sps.getStickShakerStatus().active);
    EXPECT_TRUE(sps.getStickShakerStatus().hardware_faulted);
    motor->fail_deactivation = false;
    ASSERT_EQ(sps.invalidateAoAInput(), StatusCode::OK);
    EXPECT_EQ(motor->deactivation_count, 2);
    EXPECT_FALSE(sps.getStickShakerStatus().active);
    EXPECT_FALSE(sps.getStickShakerStatus().hardware_faulted);
}

TEST(SharedStickShakerControlTest, SPSDisableReleasesOnlyItsRequest) {
    RecordProperty("requirements", "IR-SP-03 IR-SP-04");
    auto control = std::make_shared<StickShaker>();
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::FEP, true, 0.4),
              StatusCode::OK);
    ASSERT_EQ(control->setRequest(StickShaker::RequestSource::SPS, true, 0.7),
              StatusCode::OK);

    AircraftConfiguration config;
    StandardSPS sps(config, nullptr, control);
    sps.setEnabled(false);

    const auto device = control->getDeviceState();
    EXPECT_TRUE(device.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    EXPECT_FALSE(device.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::SPS)]);
    EXPECT_TRUE(device.active);
    EXPECT_DOUBLE_EQ(device.intensity, 0.4);
    const auto sps_state = sps.getStickShakerStatus();
    EXPECT_TRUE(sps_state.active);
    EXPECT_DOUBLE_EQ(sps_state.intensity, 0.4);
}

}
