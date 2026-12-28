#include "fep_warning_coordinator.h"
#include "warning_system.h"
#include "external_warning_interface.h"
#include "stall_protection.h"
#include "aircraft_configuration.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <future>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <thread>
#include <chrono>

using namespace ap;

namespace ap {

class FailingWarningSystem final : public WarningSystem {
public:
    StatusCode initialize() override { return StatusCode::OK; }
    StatusCode registerWarning(const WarningConfig&) override { return StatusCode::OK; }
    StatusCode activateWarning(
        const std::string& warning_id,
        const std::unordered_map<std::string, std::string>& = {}) override {
        activation_attempts.push_back(warning_id);
        return warning_id == failing_activation_id
            ? StatusCode::ERROR_GENERAL : StatusCode::OK;
    }
    StatusCode deactivateWarning(const std::string& warning_id) override {
        deactivation_attempts.push_back(warning_id);
        return warning_id == failing_deactivation_id
            ? StatusCode::ERROR_GENERAL : StatusCode::OK;
    }
    StatusCode silenceWarning(const std::string&) override { return StatusCode::OK; }
    bool isWarningActive(const std::string&) const override { return false; }
    std::vector<ActiveWarning> getActiveWarnings() const override { return {}; }
    StatusCode update(double) override { return StatusCode::OK; }
    int registerWarningCallback(WarningCallback, WarningPriority) override { return 1; }
    bool unregisterWarningCallback(int) override { return true; }
    StatusCode selfTest() override { return StatusCode::OK; }
    bool isTimingCompliant() const override { return true; }
    std::vector<WarningTimingMetrics> getTimingMetrics() const override { return {}; }
    StatusCode updateCoordination() override { return StatusCode::OK; }
    StatusCode registerCoordinationSystem(
        const std::string&,
        std::function<void(const std::string&, bool)>) override {
        return StatusCode::OK;
    }

    std::string failing_activation_id;
    std::string failing_deactivation_id;
    std::vector<std::string> activation_attempts;
    std::vector<std::string> deactivation_attempts;
};

class ExternalWarningAcknowledgmentTest : public ::testing::Test {
protected:
    StandardExternalWarningInterface warnings;
    static constexpr auto ack_label = static_cast<avionics::ARINC429Label>(279);
    static constexpr auto marker = avionics::ARINC429Label::ANGLE_OF_ATTACK;

    auto bus() const { return warnings.activeBus(); }

    bool warningLockAvailable() const {
        std::unique_lock<std::mutex> lock(warnings.warnings_mutex_, std::try_to_lock);
        return lock.owns_lock();
    }

    void deliver(std::initializer_list<uint32_t> commands) {
        const auto channel = bus();
        ASSERT_NE(channel, nullptr);
        // The marker follows the commands on the same receive worker.
        auto complete = std::make_shared<std::promise<void>>();
        auto delivered = complete->get_future();
        ASSERT_EQ(channel->registerLabelHandler(marker, avionics::ARINC429LabelHandler{
            [complete](const auto&) { complete->set_value(); }}), StatusCode::SUCCESS);
        for (auto data : commands) {
            ASSERT_EQ(channel->transmitLabel(ack_label, data), StatusCode::SUCCESS);
        }
        ASSERT_EQ(channel->transmitLabel(marker, 1), StatusCode::SUCCESS);
        ASSERT_EQ(delivered.wait_for(std::chrono::seconds(1)), std::future_status::ready);
        ASSERT_EQ(channel->unregisterLabelHandler(marker), StatusCode::SUCCESS);
    }
};

TEST_F(ExternalWarningAcknowledgmentTest, CountsEachActivationOnceAcrossBothDeliveryPaths) {
    RecordProperty("requirements", "FR-FEP-07 IR-FEP-03");
    ASSERT_EQ(warnings.initialize({}), StatusCode::SUCCESS);
    for (const auto* id : {"A", "B"}) {
        ASSERT_EQ(warnings.registerWarning(id, MasterCautionPriority::CAUTION, id),
                  StatusCode::SUCCESS);
        ASSERT_EQ(warnings.activateWarning(id), StatusCode::SUCCESS);
    }

    // For a single character identifier its wire hash equals the character.
    deliver({'A', 'A'});
    ASSERT_EQ(warnings.getPerformanceMetrics().warnings_acknowledged, 1U);
    const auto active = warnings.getActiveWarnings();
    ASSERT_EQ(active.size(), 2U);
    for (const auto& event : active) {
        EXPECT_EQ(event.acknowledged, event.event_id == "A");
    }
    EXPECT_EQ(warnings.acknowledgeWarning("A"), StatusCode::SUCCESS);
    EXPECT_EQ(warnings.processCASCommands(), StatusCode::SUCCESS);
    EXPECT_EQ(warnings.getPerformanceMetrics().warnings_acknowledged, 1U);

    deliver({0x100U, 0x100U});
    EXPECT_EQ(warnings.processCASCommands(), StatusCode::SUCCESS);
    EXPECT_EQ(warnings.getPerformanceMetrics().warnings_acknowledged, 2U);
    for (const auto& event : warnings.getActiveWarnings()) {
        EXPECT_TRUE(event.acknowledged);
    }
    ASSERT_EQ(warnings.deactivateWarning("A"), StatusCode::SUCCESS);
    ASSERT_EQ(warnings.activateWarning("A"), StatusCode::SUCCESS);
    deliver({'A'});
    EXPECT_EQ(warnings.getPerformanceMetrics().warnings_acknowledged, 3U);
}

TEST_F(ExternalWarningAcknowledgmentTest, ShutdownReleasesWarningLockBeforeJoiningReceiver) {
    RecordProperty("requirements", "FR-FEP-07 IR-FEP-03");
    using namespace std::chrono_literals;
    ASSERT_EQ(warnings.initialize({}), StatusCode::SUCCESS);
    auto channel = bus();
    ASSERT_NE(channel, nullptr);
    auto entered = std::make_shared<std::promise<void>>();
    auto released = std::make_shared<std::promise<bool>>();
    auto ready = entered->get_future();
    auto unlocked = released->get_future();
    ASSERT_EQ(channel->registerLabelHandler(marker, avionics::ARINC429LabelHandler{
        [this, device = channel.get(), entered, released](const auto&) {
            entered->set_value();
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (device->isInitialized() && std::chrono::steady_clock::now() < deadline) {
                std::this_thread::sleep_for(1ms);
            }
            released->set_value(!device->isInitialized() && warningLockAvailable());
        }}), StatusCode::SUCCESS);
    ASSERT_EQ(channel->transmitLabel(marker, 1), StatusCode::SUCCESS);
    ASSERT_EQ(ready.wait_for(1s), std::future_status::ready);
    EXPECT_EQ(warnings.shutdown(), StatusCode::SUCCESS);
    ASSERT_EQ(unlocked.wait_for(1s), std::future_status::ready);
    EXPECT_TRUE(unlocked.get());
    EXPECT_EQ(warnings.processCASCommands(), StatusCode::NOT_INITIALIZED);
    ASSERT_EQ(warnings.initialize({}), StatusCode::SUCCESS);
    EXPECT_NE(bus(), channel);
}

TEST_F(ExternalWarningAcknowledgmentTest, OutgoingLabelsCannotAliasAcknowledgments) {
    RecordProperty("requirements", "FR-FEP-07 IR-FEP-03");
    ExternalWarningConfig config;
    config.master_warning_label = ack_label;
    EXPECT_EQ(warnings.initialize(config), StatusCode::INVALID_PARAMETER);
    config = {};
    config.master_caution_label = static_cast<avionics::ARINC429Label>(23);
    EXPECT_EQ(warnings.initialize(config), StatusCode::INVALID_PARAMETER);
    config = {};
    config.system_status_label = ack_label;
    EXPECT_EQ(warnings.initialize(config), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(bus(), nullptr);
}

} // namespace ap

/**
 * @brief Unit tests for FEP Warning Coordinator
 *
 * Tests explicit visual/aural warning integration per DO-178C Section 4.1:
 * - Stick shaker activation for multiple envelope conditions
 * - Explicit caution light states for each protection mode
 * - Aural alert coordination and timing validation
 * - 200ms intervention timing requirement (DO-178C Section 4.2)
 */
class FEPWarningCoordinatorTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create mock warning system
        warning_system_ = createWarningSystem();
        ASSERT_NE(warning_system_, nullptr);
        ASSERT_EQ(warning_system_->initialize(), StatusCode::OK);

        // Create mock external warning interface
        external_warning_ = createExternalWarningInterface();
        ASSERT_NE(external_warning_, nullptr);

        ExternalWarningConfig ext_config;
        ext_config.max_propagation_delay = std::chrono::milliseconds(100);
        ext_config.max_acknowledgment_time = std::chrono::milliseconds(500);
        ASSERT_EQ(external_warning_->initialize(ext_config), StatusCode::OK);

        // Create mock stick shaker
        stick_shaker_ = createStickShaker();
        ASSERT_NE(stick_shaker_, nullptr);

        // Create FEP warning coordinator
        coordinator_ = std::make_unique<FEPWarningCoordinator>(
            warning_system_.get(),
            external_warning_.get(),
            stick_shaker_.get()
        );
        ASSERT_NE(coordinator_, nullptr);
        ASSERT_EQ(coordinator_->initialize(), StatusCode::OK);

        // Setup test aircraft state
        state_ = {};
        state_.airspeed = 150.0;
        state_.altitude = 5000.0;
        state_.angle_of_attack = 5.0;
        state_.attitude.roll = 0.0;
        state_.attitude.pitch = 5.0;
        state_.nz = 1.0;
    }

    void TearDown() override {
        coordinator_.reset();
        stick_shaker_.reset();
        external_warning_.reset();
        warning_system_.reset();
    }

    // Helper to create envelope limit
    EnvelopeLimit createLimit(LimitType type, double soft, double hard, double current,
                             bool approaching, bool exceeding, const std::string& name) {
        EnvelopeLimit limit;
        limit.type = type;
        limit.soft_limit = soft;
        limit.hard_limit = hard;
        limit.current_value = current;
        limit.approaching = approaching;
        limit.exceeding = exceeding;
        limit.name = name;
        return limit;
    }

    bool isExternalWarningActive(const std::string& warning_id) const {
        const auto active_warnings = external_warning_->getActiveWarnings();
        return std::any_of(active_warnings.begin(), active_warnings.end(),
                           [&warning_id](const MasterWarningEvent& warning) {
                               return warning.event_id == warning_id && warning.active;
                           });
    }

    std::unique_ptr<WarningSystem> warning_system_;
    std::unique_ptr<ExternalWarningInterface> external_warning_;
    std::unique_ptr<StickShaker> stick_shaker_;
    std::unique_ptr<FEPWarningCoordinator> coordinator_;
    AircraftState state_;
};

// Test 1: Initialization
TEST_F(FEPWarningCoordinatorTest, InitializationSuccess) {
    EXPECT_TRUE(coordinator_->isTimingCompliant());

    auto stats = coordinator_->getTimingComplianceStats();
    EXPECT_EQ(stats.first, 0);  // No violations
    EXPECT_EQ(stats.second, 0); // No activations yet
}

TEST_F(FEPWarningCoordinatorTest, ApproachingEnvelopeWarningUsesAuralAndVisualOutput) {
    const EnvelopeLimit overspeed_limit = createLimit(
        LimitType::MAX_SPEED, 250.0, 260.0, 255.0, true, false,
        "Maximum Operating Speed");

    ASSERT_EQ(coordinator_->updateWarnings({overspeed_limit}, state_), StatusCode::OK);

    const auto active_warnings = warning_system_->getActiveWarnings();
    const auto approaching_warning = std::find_if(
        active_warnings.begin(), active_warnings.end(),
        [](const ActiveWarning& warning) {
            return warning.config.id == "FEP_OVERSPEED_APPROACHING";
        });

    ASSERT_NE(approaching_warning, active_warnings.end());
    EXPECT_EQ(approaching_warning->config.type, WarningType::COMBINED);
}

TEST_F(FEPWarningCoordinatorTest, MinimumSpeedUsesUnderspeedWarningAndLight) {
    RecordProperty("requirements", "FR-FEP-07 FR-FEP-09");
    EnvelopeLimit limit = createLimit(
        LimitType::MIN_SPEED, 205.0, 195.0, 200.0, true, false,
        "Minimum Airspeed");
    ASSERT_EQ(coordinator_->updateWarnings({limit}, state_), StatusCode::OK);

    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);
    EXPECT_TRUE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_UNDERSPEED_APPROACHING"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_OVERSPEED_APPROACHING"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STALL_APPROACHING"));
    EXPECT_FALSE(coordinator_->getStickShakerState().active);
    EXPECT_TRUE(isExternalWarningActive("FEP_UNDERSPEED"));
    EXPECT_FALSE(isExternalWarningActive("FEP_OVERSPEED"));

    limit.current_value = 194.0;
    limit.exceeding = true;
    ASSERT_EQ(coordinator_->updateWarnings({limit}, state_), StatusCode::OK);

    light_state = coordinator_->getCautionLightState();
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.master_warning_active);
    EXPECT_TRUE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_UNDERSPEED_APPROACHING"));
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_UNDERSPEED_CRITICAL"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_OVERSPEED_CRITICAL"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STALL_CRITICAL"));
    EXPECT_FALSE(coordinator_->getStickShakerState().active);
    EXPECT_TRUE(isExternalWarningActive("FEP_UNDERSPEED"));

    limit.current_value = 206.0;
    limit.approaching = false;
    limit.exceeding = false;
    ASSERT_EQ(coordinator_->updateWarnings({limit}, state_), StatusCode::OK);

    light_state = coordinator_->getCautionLightState();
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.master_warning_active);
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_UNDERSPEED_CRITICAL"));
    EXPECT_FALSE(isExternalWarningActive("FEP_UNDERSPEED"));
}

TEST_F(FEPWarningCoordinatorTest, SimultaneousSpeedWarningsRemainDistinctAndClearIndependently) {
    RecordProperty("requirements", "FR-FEP-07 FR-FEP-09");
    const EnvelopeLimit low_speed = createLimit(
        LimitType::MIN_SPEED, 205.0, 195.0, 200.0, true, false,
        "Minimum Airspeed");
    const EnvelopeLimit high_speed = createLimit(
        LimitType::MAX_SPEED, 330.0, 340.0, 335.0, true, false,
        "Maximum Airspeed");

    ASSERT_EQ(coordinator_->updateWarnings({low_speed, high_speed}, state_), StatusCode::OK);
    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.underspeed_light_active);
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_UNDERSPEED_APPROACHING"));
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_OVERSPEED_APPROACHING"));
    EXPECT_TRUE(isExternalWarningActive("FEP_UNDERSPEED"));
    EXPECT_TRUE(isExternalWarningActive("FEP_OVERSPEED"));

    ASSERT_EQ(coordinator_->updateWarnings({high_speed}, state_), StatusCode::OK);
    light_state = coordinator_->getCautionLightState();
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_UNDERSPEED_APPROACHING"));
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_OVERSPEED_APPROACHING"));
    EXPECT_FALSE(isExternalWarningActive("FEP_UNDERSPEED"));
    EXPECT_TRUE(isExternalWarningActive("FEP_OVERSPEED"));

    ASSERT_EQ(coordinator_->updateWarnings({}, state_), StatusCode::OK);
    light_state = coordinator_->getCautionLightState();
    EXPECT_FALSE(light_state.master_caution_active);
    EXPECT_FALSE(light_state.underspeed_light_active);
    EXPECT_FALSE(light_state.overspeed_light_active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_OVERSPEED_APPROACHING"));
    EXPECT_FALSE(isExternalWarningActive("FEP_OVERSPEED"));
}

// Test 2: Stick shaker activation on stall AoA
TEST_F(FEPWarningCoordinatorTest, StickShakerActivationOnStallAoA) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_AOA limit approaching stall
    state_.angle_of_attack = 14.0;  // Near stall at 15.0
    limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 14.0,
                                true, false, "Maximum Angle of Attack"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify stick shaker state
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);
    EXPECT_EQ(shaker_state.primary_reason, StickShakerReason::STALL_WARNING);
    EXPECT_TRUE(shaker_state.timing_compliant);
    EXPECT_LE(shaker_state.response_time.count(), 200);  // DO-178C requirement
}

TEST_F(FEPWarningCoordinatorTest, StickShakerMarginUsesCurrentStallSpeedEstimate) {
    state_.airspeed = 150.0;
    state_.angle_of_attack = 14.0;
    state_.vstall_current = 146.0;
    const EnvelopeLimit approaching_stall = createLimit(
        LimitType::MAX_AOA, 13.0, 15.0, 14.0, true, false,
        "Maximum Angle of Attack");

    ASSERT_EQ(coordinator_->updateWarnings({approaching_stall}, state_), StatusCode::OK);

    EXPECT_TRUE(coordinator_->getStickShakerState().active);
    EXPECT_NE(stick_shaker_->getActivationStatistics().find("violations: 1"),
              std::string::npos);
}

TEST_F(FEPWarningCoordinatorTest, StickShakerUsesCockpitWarningPathAndClearsOnRecovery) {
    state_.angle_of_attack = 14.0;
    const EnvelopeLimit approaching_stall = createLimit(
        LimitType::MAX_AOA, 13.0, 15.0, 14.0, true, false,
        "Maximum Angle of Attack");

    ASSERT_EQ(coordinator_->updateWarnings({approaching_stall}, state_), StatusCode::OK);
    ASSERT_TRUE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));

    const auto active_warnings = warning_system_->getActiveWarnings();
    const auto shaker_warning = std::find_if(
        active_warnings.begin(), active_warnings.end(),
        [](const ActiveWarning& warning) {
            return warning.config.id == "FEP_STICK_SHAKER_ACTIVE";
        });
    ASSERT_NE(shaker_warning, active_warnings.end());
    EXPECT_EQ(shaker_warning->config.message, "STICK SHAKER ACTIVE");
    EXPECT_EQ(shaker_warning->config.priority, WarningPriority::HIGH);
    EXPECT_EQ(shaker_warning->config.type, WarningType::COMBINED);

    const auto coordinator_warnings = coordinator_->getActiveWarnings();
    const auto coordinated_shaker_warning = std::find_if(
        coordinator_warnings.begin(), coordinator_warnings.end(),
        [](const FEPWarningState& warning) {
            return warning.type == FEPWarningType::STICK_SHAKER_ACTIVE;
        });
    ASSERT_NE(coordinated_shaker_warning, coordinator_warnings.end());
    EXPECT_TRUE(coordinated_shaker_warning->stick_shaker_active);

    state_.angle_of_attack = 10.0;
    const EnvelopeLimit recovered = createLimit(
        LimitType::MAX_AOA, 13.0, 15.0, 10.0, false, false,
        "Maximum Angle of Attack");
    ASSERT_EQ(coordinator_->updateWarnings({recovered}, state_), StatusCode::OK);

    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STALL_APPROACHING"));
}

// Test 3: Stick shaker activation on overspeed with stall risk
TEST_F(FEPWarningCoordinatorTest, StickShakerActivationOnOverspeedStallRisk) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_SPEED limit exceeding with elevated AoA
    state_.airspeed = 260.0;
    state_.angle_of_attack = 11.0;  // 70% of stall AoA (15.0 * 0.7 = 10.5)
    limits.push_back(createLimit(LimitType::MAX_AOA, 12.0, 15.0, 11.0,
                                false, false, "Maximum Angle of Attack"));
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 260.0,
                                false, true, "Maximum Speed"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify stick shaker state
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);

    // Should have overspeed stall risk as a reason
    bool has_overspeed_reason = false;
    if (shaker_state.primary_reason == StickShakerReason::OVERSPEED_STALL_RISK) {
        has_overspeed_reason = true;
    }
    for (const auto& reason : shaker_state.contributing_reasons) {
        if (reason == StickShakerReason::OVERSPEED_STALL_RISK) {
            has_overspeed_reason = true;
        }
    }
    EXPECT_TRUE(has_overspeed_reason);
}

TEST_F(FEPWarningCoordinatorTest, SecondaryShakerThresholdUsesConfiguredAoALimit) {
    state_.airspeed = 260.0;
    state_.angle_of_attack = 11.0;
    std::vector<EnvelopeLimit> limits{
        createLimit(LimitType::MAX_AOA, 16.0, 20.0, 11.0,
                    false, false, "Maximum Angle of Attack"),
        createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 260.0,
                    false, true, "Maximum Speed")
    };

    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);
    EXPECT_FALSE(coordinator_->getStickShakerState().active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STALL_APPROACHING"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));

    state_.angle_of_attack = 15.0;
    limits.front().current_value = 15.0;
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);
    const auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);
    EXPECT_EQ(shaker_state.primary_reason, StickShakerReason::OVERSPEED_STALL_RISK);
}

// Test 4: Stick shaker activation on high AoA during bank angle
TEST_F(FEPWarningCoordinatorTest, StickShakerActivationOnHighAoABankAngle) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_BANK_ANGLE limit exceeding with elevated AoA
    state_.attitude.roll = 70.0;
    state_.angle_of_attack = 10.0;  // 60% of stall AoA (15.0 * 0.6 = 9.0)
    limits.push_back(createLimit(LimitType::MAX_AOA, 12.0, 15.0, 10.0,
                                false, false, "Maximum Angle of Attack"));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 60.0, 67.0, 70.0,
                                false, true, "Maximum Bank Angle"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify stick shaker state
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);

    // Should have high AoA bank angle as a reason
    bool has_bank_reason = false;
    if (shaker_state.primary_reason == StickShakerReason::HIGH_AOA_BANK_ANGLE) {
        has_bank_reason = true;
    }
    for (const auto& reason : shaker_state.contributing_reasons) {
        if (reason == StickShakerReason::HIGH_AOA_BANK_ANGLE) {
            has_bank_reason = true;
        }
    }
    EXPECT_TRUE(has_bank_reason);
}

// Test 5: Stick shaker activation on multiple envelope limits
TEST_F(FEPWarningCoordinatorTest, StickShakerActivationOnMultipleLimits) {
    std::vector<EnvelopeLimit> limits;

    // Create multiple exceeding limits with elevated AoA
    state_.airspeed = 260.0;
    state_.attitude.roll = 70.0;
    state_.angle_of_attack = 10.0;  // 60% of stall AoA

    limits.push_back(createLimit(LimitType::MAX_AOA, 12.0, 15.0, 10.0,
                                false, false, "Maximum Angle of Attack"));
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 260.0,
                                false, true, "Maximum Speed"));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 60.0, 67.0, 70.0,
                                false, true, "Maximum Bank Angle"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify stick shaker state
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);

    // Should have multiple envelope limits as a reason
    bool has_multiple_reason = false;
    if (shaker_state.primary_reason == StickShakerReason::MULTIPLE_ENVELOPE_LIMITS) {
        has_multiple_reason = true;
    }
    for (const auto& reason : shaker_state.contributing_reasons) {
        if (reason == StickShakerReason::MULTIPLE_ENVELOPE_LIMITS) {
            has_multiple_reason = true;
        }
    }
    EXPECT_TRUE(has_multiple_reason);
}

TEST_F(FEPWarningCoordinatorTest, InvalidFiniteAoAClearsStaleStallWarningAndShaker) {
    state_.angle_of_attack = 13.0;
    const EnvelopeLimit approaching_stall = createLimit(
        LimitType::MAX_AOA, 12.0, 15.0, 13.0, true, false,
        "Maximum Angle of Attack");

    ASSERT_EQ(coordinator_->updateWarnings({approaching_stall}, state_), StatusCode::OK);
    EXPECT_TRUE(coordinator_->getStickShakerState().active);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_STALL_APPROACHING"));
    EXPECT_TRUE(coordinator_->getCautionLightState().stall_warning_light_active);

    state_.sensor_status.any_aoa_valid = false;
    state_.sensor_status.all_aoa_invalid = true;
    ASSERT_EQ(coordinator_->updateWarnings({approaching_stall}, state_), StatusCode::OK);

    EXPECT_FALSE(coordinator_->getStickShakerState().active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STALL_APPROACHING"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
    const auto lights = coordinator_->getCautionLightState();
    EXPECT_FALSE(lights.stall_warning_light_active);
    EXPECT_FALSE(lights.master_caution_active);
    EXPECT_FALSE(lights.master_warning_active);
}

TEST_F(FEPWarningCoordinatorTest, MissingMotorLeavesStallWarningAvailable) {
    RecordProperty("requirements", "FR-FEP-08 IR-FEP-04 SR-SP-06");
    stick_shaker_->setHardwareRequired(true);
    state_.angle_of_attack = 16.0;
    const auto limit = createLimit(LimitType::MAX_AOA, 12.0, 14.0, 16.0,
                                   true, true, "Maximum AoA");
    EXPECT_EQ(coordinator_->updateWarnings({limit}, state_), StatusCode::ERROR_HARDWARE_FAILURE);
    const auto shaker = coordinator_->getStickShakerState();
    EXPECT_FALSE(shaker.active);
    EXPECT_DOUBLE_EQ(shaker.intensity, 0.0);
    EXPECT_EQ(shaker.hardware_health, ActuatorHealth::FAILED);
    EXPECT_NE(shaker.fault_code, 0U);
    EXPECT_TRUE(coordinator_->getCautionLightState().stall_warning_light_active);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_STALL_CRITICAL"));
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
}

TEST_F(FEPWarningCoordinatorTest, AlertOutputFailuresAreReportedAndOtherOutputsContinue) {
    FailingWarningSystem failing_warning_system;
    failing_warning_system.failing_activation_id = "FEP_STALL_CRITICAL";
    FEPWarningCoordinator coordinator(
        &failing_warning_system, external_warning_.get(), stick_shaker_.get());
    ASSERT_EQ(coordinator.initialize(), StatusCode::OK);

    const auto critical_stall = createLimit(
        LimitType::MAX_AOA, 12.0, 15.0, 15.0, true, true, "Maximum AoA");
    EXPECT_EQ(coordinator.updateWarnings({critical_stall}, state_), StatusCode::ERROR_GENERAL);
    EXPECT_TRUE(std::find(failing_warning_system.activation_attempts.begin(),
                          failing_warning_system.activation_attempts.end(),
                          "FEP_STICK_SHAKER_ACTIVE") !=
                failing_warning_system.activation_attempts.end());
    EXPECT_TRUE(coordinator.getStickShakerState().active);
    EXPECT_TRUE(coordinator.getCautionLightState().stall_warning_light_active);
    EXPECT_TRUE(coordinator.getCautionLightState().master_warning_active);

    failing_warning_system.failing_activation_id.clear();
    ASSERT_EQ(coordinator.updateWarnings({critical_stall}, state_), StatusCode::OK);
    failing_warning_system.failing_deactivation_id = "FEP_STALL_CRITICAL";
    const auto recovered_stall = createLimit(
        LimitType::MAX_AOA, 12.0, 15.0, 5.0, false, false, "Maximum AoA");
    EXPECT_EQ(coordinator.updateWarnings({recovered_stall}, state_), StatusCode::ERROR_GENERAL);
    EXPECT_TRUE(std::find(failing_warning_system.deactivation_attempts.begin(),
                          failing_warning_system.deactivation_attempts.end(),
                          "FEP_STALL_CRITICAL") !=
                failing_warning_system.deactivation_attempts.end());
    EXPECT_FALSE(coordinator.getStickShakerState().active);
    EXPECT_FALSE(coordinator.getCautionLightState().stall_warning_light_active);
}

TEST_F(FEPWarningCoordinatorTest, MultipleLimitsRequestNonzeroIntensityAndReleaseOnlyFEP) {
    RecordProperty("requirements", "FR-FEP-08 FR-SP-04 SR-SP-03");
    state_.angle_of_attack = 10.0;
    const std::vector<EnvelopeLimit> limits{
        createLimit(LimitType::MAX_AOA, 12.0, 15.0, 10.0, false, false, "Maximum AoA"),
        createLimit(LimitType::MIN_SPEED, 205.0, 195.0, 190.0, false, true, "Minimum speed"),
        createLimit(LimitType::MAX_PITCH_UP, 18.0, 20.0, 21.0, false, true, "Pitch")
    };
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);
    EXPECT_TRUE(stick_shaker_->isActive());
    EXPECT_GT(stick_shaker_->getIntensity(), 0.0);
    ASSERT_EQ(stick_shaker_->setRequest(StickShaker::RequestSource::SPS, true, 0.7), StatusCode::OK);
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_, false), StatusCode::OK);
    EXPECT_FALSE(stick_shaker_->hasRequest(StickShaker::RequestSource::FEP));
    const auto shaker = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker.active);
    EXPECT_DOUBLE_EQ(shaker.intensity, 0.7);
    EXPECT_EQ(shaker.primary_reason, StickShakerReason::STALL_PROTECTION);
    EXPECT_TRUE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
    EXPECT_TRUE(coordinator_->getCautionLightState().master_warning_active);
    ASSERT_EQ(stick_shaker_->setRequest(StickShaker::RequestSource::SPS, false), StatusCode::OK);
    ASSERT_EQ(coordinator_->updateWarnings({}, state_), StatusCode::OK);
    EXPECT_FALSE(coordinator_->getStickShakerState().active);
    EXPECT_FALSE(warning_system_->isWarningActive("FEP_STICK_SHAKER_ACTIVE"));
}

TEST_F(FEPWarningCoordinatorTest, StandaloneProtectionFactoriesShareOneSimulatedMotor) {
    RecordProperty("requirements", "FR-FEP-08 IR-FEP-04 FR-SP-04 IR-SP-03");
    AircraftConfiguration config;
    auto device = std::make_shared<StickShaker>();
    auto fep = createFEP(config, device);
    auto sps = createSPS(config, nullptr, device);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    ASSERT_TRUE(device->getDeviceState().hardware_present);
    state_.angle_of_attack = 21.0;
    state_.airspeed = 155.0;
    state_.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(fep->update(state_), StatusCode::OK);
    ASSERT_TRUE(device->hasRequest(StickShaker::RequestSource::FEP));
    ASSERT_TRUE(sps->getStickShakerStatus().active);
    ASSERT_EQ(sps->update(state_), StatusCode::OK);
    ASSERT_TRUE(device->hasRequest(StickShaker::RequestSource::SPS));
    EXPECT_EQ(device->getActivationCount(), 1);

    sps->setEnabled(false);
    EXPECT_FALSE(device->hasRequest(StickShaker::RequestSource::SPS));
    EXPECT_TRUE(device->isActive());
    fep->setEnabled(false);
    EXPECT_FALSE(device->isActive());
    ASSERT_EQ(fep->update(state_), StatusCode::OK);
    EXPECT_FALSE(device->hasRequest(StickShaker::RequestSource::FEP));
    fep->setEnabled(true);
    ASSERT_EQ(fep->update(state_), StatusCode::OK);
    EXPECT_TRUE(device->isActive());
    fep.reset();
    EXPECT_FALSE(sps->getStickShakerStatus().active);
}

// Test 6: Caution lights activation for overspeed
TEST_F(FEPWarningCoordinatorTest, CautionLightsActivationOverspeed) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_SPEED limit approaching
    state_.airspeed = 255.0;
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 255.0,
                                true, false, "Maximum Speed"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify caution light state
    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_TRUE(light_state.envelope_protection_light_active);
    EXPECT_TRUE(light_state.timing_compliant);
    EXPECT_LE(light_state.update_latency.count(), 500);  // DO-178C requirement
}

// Test 7: Caution lights activation for critical overspeed
TEST_F(FEPWarningCoordinatorTest, CautionLightsActivationCriticalOverspeed) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_SPEED limit exceeding
    state_.airspeed = 265.0;
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 265.0,
                                false, true, "Maximum Speed"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify caution light state
    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_warning_active);  // Red warning
    EXPECT_TRUE(light_state.overspeed_light_active);
    EXPECT_TRUE(light_state.envelope_protection_light_active);
}

// Test 8: Caution lights activation for bank angle
TEST_F(FEPWarningCoordinatorTest, CautionLightsActivationBankAngle) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_BANK_ANGLE limit approaching
    state_.attitude.roll = 62.0;
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 60.0, 67.0, 62.0,
                                true, false, "Maximum Bank Angle"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify caution light state
    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.bank_angle_light_active);
    EXPECT_TRUE(light_state.envelope_protection_light_active);
}

// Test 9: Caution lights activation for load factor
TEST_F(FEPWarningCoordinatorTest, CautionLightsActivationLoadFactor) {
    std::vector<EnvelopeLimit> limits;

    // Create MAX_LOAD_FACTOR limit approaching
    state_.nz = 2.3;
    limits.push_back(createLimit(LimitType::MAX_LOAD_FACTOR, 2.2, 2.5, 2.3,
                                true, false, "Maximum Load Factor"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify caution light state
    auto light_state = coordinator_->getCautionLightState();
    EXPECT_TRUE(light_state.master_caution_active);
    EXPECT_TRUE(light_state.load_factor_light_active);
    EXPECT_TRUE(light_state.envelope_protection_light_active);
}

// Test 10: Timing validation for 200ms requirement
TEST_F(FEPWarningCoordinatorTest, TimingValidation200ms) {
    std::vector<EnvelopeLimit> limits;

    // Create stall warning condition
    state_.angle_of_attack = 14.5;
    limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 14.5,
                                false, true, "Maximum Angle of Attack"));

    auto start = std::chrono::steady_clock::now();

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    // Verify timing
    EXPECT_LE(duration.count(), 200);  // Must complete within 200ms

    // Verify stick shaker timing
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_LE(shaker_state.response_time.count(), 200);
    EXPECT_TRUE(shaker_state.timing_compliant);

    // Verify overall timing compliance
    EXPECT_TRUE(coordinator_->isTimingCompliant());
}

// Test 11: Warning deactivation
TEST_F(FEPWarningCoordinatorTest, WarningDeactivation) {
    std::vector<EnvelopeLimit> limits;

    // Activate warning
    state_.angle_of_attack = 14.0;
    limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 14.0,
                                true, false, "Maximum Angle of Attack"));
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify activation
    auto shaker_state = coordinator_->getStickShakerState();
    EXPECT_TRUE(shaker_state.active);

    // Deactivate warning
    limits.clear();
    state_.angle_of_attack = 10.0;
    limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 10.0,
                                false, false, "Maximum Angle of Attack"));
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Verify deactivation
    shaker_state = coordinator_->getStickShakerState();
    EXPECT_FALSE(shaker_state.active);
}

// Test 12: Active warnings tracking
TEST_F(FEPWarningCoordinatorTest, ActiveWarningsTracking) {
    std::vector<EnvelopeLimit> limits;

    // Create multiple warnings
    state_.airspeed = 255.0;
    state_.attitude.roll = 62.0;
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 255.0,
                                true, false, "Maximum Speed"));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 60.0, 67.0, 62.0,
                                true, false, "Maximum Bank Angle"));

    // Update warnings
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Get active warnings
    auto active_warnings = coordinator_->getActiveWarnings();

    // Should have at least the warnings we activated
    EXPECT_GE(active_warnings.size(), 2);

    // Verify all are timing compliant
    for (const auto& warning : active_warnings) {
        EXPECT_TRUE(warning.timing_compliant);
    }
}

// Test 13: Timing compliance statistics
TEST_F(FEPWarningCoordinatorTest, TimingComplianceStatistics) {
    std::vector<EnvelopeLimit> limits;

    // Activate multiple warnings
    for (int i = 0; i < 10; i++) {
        state_.angle_of_attack = 14.0;
        limits.clear();
        limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 14.0,
                                    true, false, "Maximum Angle of Attack"));
        ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

        // Small delay between activations
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // Deactivate
        state_.angle_of_attack = 10.0;
        limits.clear();
        limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 10.0,
                                    false, false, "Maximum Angle of Attack"));
        ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);
    }

    // Get statistics
    auto stats = coordinator_->getTimingComplianceStats();
    EXPECT_GT(stats.second, 0);  // Should have activations

    // All should be compliant (no violations)
    EXPECT_EQ(stats.first, 0);
}

// Test 14: Certification report generation
TEST_F(FEPWarningCoordinatorTest, CertificationReportGeneration) {
    std::vector<EnvelopeLimit> limits;

    // Activate warning
    state_.angle_of_attack = 14.0;
    limits.push_back(createLimit(LimitType::MAX_AOA, 13.0, 15.0, 14.0,
                                true, false, "Maximum Angle of Attack"));
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Generate report
    std::string report = coordinator_->generateTimingCertificationReport();

    // Verify report contains key information
    EXPECT_TRUE(report.find("DO-178C Section 4.2") != std::string::npos);
    EXPECT_TRUE(report.find("200ms") != std::string::npos);
    EXPECT_TRUE(report.find("Stick shaker") != std::string::npos);
    EXPECT_TRUE(report.find("timing compliant") != std::string::npos);
}

// Test 15: Warning activation report generation
TEST_F(FEPWarningCoordinatorTest, WarningActivationReportGeneration) {
    std::vector<EnvelopeLimit> limits;

    // Activate multiple warnings
    state_.airspeed = 255.0;
    state_.attitude.roll = 62.0;
    limits.push_back(createLimit(LimitType::MAX_SPEED, 250.0, 260.0, 255.0,
                                true, false, "Maximum Speed"));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 60.0, 67.0, 62.0,
                                true, false, "Maximum Bank Angle"));
    ASSERT_EQ(coordinator_->updateWarnings(limits, state_), StatusCode::OK);

    // Generate report
    std::string report = coordinator_->generateWarningActivationReport();

    // Verify report contains key information
    EXPECT_TRUE(report.find("Active Warnings") != std::string::npos);
    EXPECT_TRUE(report.find("Timing compliant") != std::string::npos);
}

// Run all tests
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
