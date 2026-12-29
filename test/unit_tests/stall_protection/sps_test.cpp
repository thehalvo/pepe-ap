/**
 * @file sps_test.cpp
 * @brief Unit tests for Stall Protection System core functionality per DO-178C
 *
 * This test file validates stall protection system behavior including approach-to-stall
 * detection, stall warning (stick shaker), stall protection (stick pusher), and recovery
 * as required by the Stall Protection requirements:
 *
 * DO-178C Verification Requirements:
 * - [VR-SP-01]: Simulator and flight tests shall induce near-stall flight conditions
 *              and verify timely warnings and stick pusher behavior
 * - [VR-SP-02]: Tests shall confirm no nuisance activations occur with pusher deploying
 *              far from stall conditions
 * - [VR-SP-03]: Tests shall verify measured angle-of-attack at warning onset versus
 *              actual stall angle-of-attack matches design margin
 *
 * Functional Requirements Verified:
 * - [FR-SP-01]: System shall monitor angle-of-attack to identify approach-to-stall and stall events
 * - [FR-SP-04]: System shall provide stick shaker alerts when approach-to-stall detected
 * - [FR-SP-05]: System shall initiate corrective pitch-down commands via stick pusher
 * - [FR-SP-06]: System shall coordinate with autopilot pitch commands during stall protection
 *
 * Performance Requirements Verified:
 * - [PR-SP-01]: Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 * - [PR-SP-02]: At least 3 seconds warning prior to fully stalled condition
 * - [PR-SP-03]: Stick pusher activation within 1 second of sustained critical AoA exceedance
 *
 * Safety Requirements Verified:
 * - [SR-SP-01]: Stall Protection logic shall be DO-178C DAL A
 * - [SR-SP-07]: System shall prevent inadvertent stick pusher activation
 */

#include "stall_protection.h"
#include "ap_types.h"
#include "aircraft_configuration.h"
#include "actuator_interface.h"
#include "sps_failure_annunciation.h"
#include "stall_configuration_schedule.h"
#include "logger.h"
#include "test_utils.h"
#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace ap {

class StandardSPSTestAccess {
public:
    static void installPusherHardware(
        StandardSPS& sps,
        std::unique_ptr<StickPusherInterface> hardware) {
        std::lock_guard<std::mutex> lock(sps.mutex_);
        sps.stick_pusher_hw_ = std::move(hardware);
        sps.pusher_hardware_initialized_ = true;
        sps.pusher_hardware_health_.store(
            static_cast<int>(ActuatorHealth::HEALTHY));
        sps.pusher_hardware_fault_latched_.store(false);
        sps.pusher_deactivation_pending_.store(false);
        sps.stick_pusher_hw_->registerStatusCallback(
            [&sps](const ActuatorStatus& status) {
                sps.handlePusherHardwareStatus(status);
            });
    }
};

namespace test {

class RecordingStickPusher final : public StickPusherInterface {
public:
    StatusCode initialize(const ActuatorConfig& config) override {
        config_ = config;
        return StatusCode::OK;
    }

    StatusCode sendCommand(const ActuatorCommand&) override {
        return StatusCode::OK;
    }

    StatusCode getStatus(ActuatorStatus& status) override {
        status = status_;
        return StatusCode::OK;
    }

    StatusCode performSelfTest() override {
        return StatusCode::OK;
    }

    StatusCode setEnabled(bool enabled) override {
        enabled_ = enabled;
        return StatusCode::OK;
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

    StatusCode setForceGradient(const ForceGradient& gradient) override {
        gradient_ = gradient;
        return StatusCode::OK;
    }

    const ForceGradient& getForceGradient() const override {
        return gradient_;
    }

    StatusCode activatePusher(double, double, double) override {
        ++activation_count;
        return StatusCode::OK;
    }

    StatusCode deactivatePusher(double) override {
        ++deactivation_count;
        if (fail_deactivation) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        status_.actual_force = 0.0;
        return StatusCode::OK;
    }

    void publishHealth(ActuatorHealth health, uint32_t fault_code) {
        status_.health = health;
        status_.fault_code = fault_code;
        if (callback_) {
            callback_(status_);
        }
    }

    StatusCode applyForceModulation(double, double) override {
        return StatusCode::OK;
    }

    double getPilotForce() const override {
        return pilot_force;
    }

    bool isPilotOverriding(double) const override {
        if (override_read_failed) throw std::runtime_error("Override input unavailable");
        return override_signal;
    }

    double pilot_force = 0.0;
    bool override_signal = false;
    bool override_read_failed = false;
    bool fail_deactivation = false;
    int activation_count = 0;
    int deactivation_count = 0;

private:
    ActuatorConfig config_;
    ActuatorStatus status_;
    ForceGradient gradient_;
    std::function<void(const ActuatorStatus&)> callback_;
    bool enabled_ = true;
};

class TimingInspectableStandardSPS final : public StandardSPS {
public:
    using StandardSPS::StandardSPS;

    void activateWithExpiredPusherDeadline(const AircraftState& state) {
        ASSERT_EQ(update(state), StatusCode::OK);
        ASSERT_FALSE(getStickPusherStatus().active);
        ASSERT_NE(pusher_evidence_.first_critical_sample, TimePoint{});
        pusher_evidence_.first_critical_sample -= std::chrono::milliseconds(1200);
        updateStickPusher(state);
    }
};

class StallProtectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create test configuration
        config_ = TestUtils::createTestAircraftConfiguration();

        // Create SPS
        sps = createSPS(config_);
        ASSERT_TRUE(sps != nullptr);

        // Initialize
        StatusCode status = sps->initialize();
        ASSERT_EQ(status, StatusCode::OK);
    }

    AircraftConfiguration config_;
    
    void TearDown() override {
        sps.reset();
    }
    
    // Helper to create normal aircraft state
    static AircraftState createNormalAircraftState() {
        AircraftState state;
        state.airspeed = 250.0;        // Normal cruise speed
        state.altitude = 10000.0;      // Normal cruise altitude
        state.attitude.pitch = 2.5;    // Slight nose up
        state.attitude.roll = 0.0;     // Wings level
        state.attitude.yaw = 45.0;     // Heading northeast
        state.angle_of_attack = 2.0;   // Normal AoA
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        state.yaw_rate = 0.0;
        state.nx = 0.0;
        state.ny = 0.0;
        state.nz = 1.0;                // 1g normal load
        state.sensor_status.aoa_primary_sensor_id = "TEST_AOA_PRIMARY";
        state.sensor_status.aoa_secondary_sensor_id = "TEST_AOA_SECONDARY";
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_primary_reading_available = true;
        state.sensor_status.aoa_secondary_reading_available = true;
        state.sensor_status.aoa_primary_deg = state.angle_of_attack;
        state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
        state.sensor_status.aoa_primary_timestamp = state.timestamp;
        state.sensor_status.aoa_secondary_timestamp = state.timestamp;
        return state;
    }
    
    // Helper to create aircraft state with high AoA
    static AircraftState createHighAoAState(double aoa) {
        AircraftState state = createNormalAircraftState();
        state.angle_of_attack = aoa;
        state.sensor_status.aoa_primary_deg = aoa;
        state.sensor_status.aoa_secondary_deg = aoa;
        return state;
    }

    static void refreshAoAMeasurement(AircraftState& state) {
        const auto timestamp = std::chrono::steady_clock::now();
        state.timestamp = timestamp;
        state.sensor_status.aoa_primary_deg = state.angle_of_attack;
        state.sensor_status.aoa_secondary_deg = state.angle_of_attack;
        state.sensor_status.aoa_primary_timestamp = timestamp;
        state.sensor_status.aoa_secondary_timestamp = timestamp;
    }
    
    // Helper to create neutral control commands
    static ControlCommands createNeutralCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.0;
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.5;
        return cmds;
    }
    
    // Helper to create control commands for climbing (which increases AoA)
    static ControlCommands createClimbCommands() {
        ControlCommands cmds;
        cmds.elevator = -0.3;  // Nose up
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.8;
        return cmds;
    }
    
    // Helper to create control commands for descending (which decreases AoA)
    static ControlCommands createDescentCommands() {
        ControlCommands cmds;
        cmds.elevator = 0.3;   // Nose down
        cmds.aileron = 0.0;
        cmds.rudder = 0.0;
        cmds.throttle = 0.3;
        return cmds;
    }

    std::unique_ptr<StallProtectionSystem> sps;
};

// Test initialization
TEST_F(StallProtectionTest, Initialization) {
    // SPS should be enabled by default
    EXPECT_TRUE(sps->isEnabled());
    
    // Initial state should be NORMAL
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Stick shaker should be inactive
    StickShakerStatus shaker = sps->getStickShakerStatus();
    EXPECT_FALSE(shaker.active);
    EXPECT_DOUBLE_EQ(shaker.intensity, 0.0);
    
    // Stick pusher should be inactive
    StickPusherStatus pusher = sps->getStickPusherStatus();
    EXPECT_FALSE(pusher.active);
    EXPECT_DOUBLE_EQ(pusher.force_command_normalized, 0.0);
}

TEST_F(StallProtectionTest, CruiseVoteUsesTwoIndependentProbesWithinConfiguredTolerance) {
    RecordProperty("requirements", "IR-SP-01 SR-SP-05 SR-SIF-06");
    auto* standard = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard, nullptr);
    standard->configureAoASensorVoting(1.0, 2, true);
    auto state = createNormalAircraftState();
    refreshAoAMeasurement(state);
    state.sensor_status.aoa_secondary_deg += 0.5;
    ASSERT_EQ(standard->update(state), StatusCode::OK);
    const auto accepted = standard->getAoASensorVotingResult();
    ASSERT_EQ(accepted.valid_sensor_count, 2);
    EXPECT_TRUE(accepted.voting_valid);
    EXPECT_TRUE(accepted.primary_contributed);
    EXPECT_TRUE(accepted.secondary_contributed);
    EXPECT_FALSE(accepted.tertiary_contributed);
    EXPECT_DOUBLE_EQ(accepted.voted_aoa_deg, state.angle_of_attack + 0.25);

    refreshAoAMeasurement(state);
    state.sensor_status.aoa_secondary_deg += 1.5;
    ASSERT_EQ(standard->update(state), StatusCode::OK);
    const auto rejected = standard->getAoASensorVotingResult();
    EXPECT_EQ(rejected.valid_sensor_count, 2);
    EXPECT_FALSE(rejected.voting_valid);
    EXPECT_FALSE(rejected.sensors_in_agreement);
    EXPECT_TRUE(rejected.fault_detected);
    EXPECT_FALSE(rejected.primary_contributed);
    EXPECT_FALSE(rejected.secondary_contributed);
    EXPECT_FALSE(standard->getStickPusherStatus().active);
}

/**
 * @test Verify normal operation with no spurious warnings
 * @requirement [VR-SP-02] Tests shall confirm no nuisance activations occur with pusher
 *              deploying far from stall conditions
 * @requirement [SR-SP-07] System shall prevent inadvertent stick pusher activation
 */
TEST_F(StallProtectionTest, NormalOperation) {
    // Create a normal aircraft state
    AircraftState state = createNormalAircraftState();
    
    // Update SPS with normal state
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    
    // State should be NORMAL
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Both shaker and pusher should be inactive
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // AoA margin should be positive
    EXPECT_GT(sps->getAoAMargin(), 0.0);
    
    // Control commands should pass through unmodified
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    
    EXPECT_DOUBLE_EQ(protected_cmds.elevator, original_cmds.elevator);
    EXPECT_DOUBLE_EQ(protected_cmds.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds.throttle, original_cmds.throttle);
}

TEST_F(StallProtectionTest, GearDownLandingConfigurationUsesSharedStallAoA) {
    RecordProperty("requirements", "FR-SP-01 SR-SP-03 DR-SP-01");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    AircraftState state = createNormalAircraftState();
    state.flap_position_deg = 30.0;
    state.gear_down = true;

    ASSERT_EQ(standard_sps->update(state), StatusCode::OK);
    EXPECT_NEAR(8.6, standard_sps->getAoAMargin(), 1.0e-9);
}

TEST_F(StallProtectionTest, SharedCriticalAoATracksDynamicStateAndExplicitStallOverride) {
    RecordProperty("requirements", "FR-SP-01 SR-SP-03 DR-SP-01 PR-SP-06");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    AircraftState state = createNormalAircraftState();
    state.flap_position_deg = 15.0;
    state.gear_down = true;
    state.center_of_gravity_pct = 35.0;
    state.mach_number = 0.6;
    state.load_factor_g = 1.44;

    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());
    const auto physical_limits = calculator.calculateLimits(state);
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_NEAR(physical_limits.critical_stall_aoa - state.angle_of_attack,
                standard_sps->getAoAMargin(), 1.0e-9);

    auto overridden_sps = createSPS(config_);
    ASSERT_NE(overridden_sps, nullptr);
    ASSERT_EQ(StatusCode::OK, overridden_sps->initialize());
    auto* standard_overridden_sps = dynamic_cast<StandardSPS*>(overridden_sps.get());
    ASSERT_NE(standard_overridden_sps, nullptr);
    standard_overridden_sps->setStallAoA(15.0);
    standard_overridden_sps->setWarningMargin(5.0);
    standard_overridden_sps->setProtectionMargin(3.0);

    const double overridden_stall_aoa =
        calculator.calculateCriticalStallAoA(state, 15.0);
    ASSERT_EQ(StatusCode::OK, overridden_sps->update(state));
    EXPECT_NEAR(overridden_stall_aoa - state.angle_of_attack,
                overridden_sps->getAoAMargin(), 1.0e-9);
}

TEST_F(StallProtectionTest, MeasuredLandingConfigurationWarnsAtSharedPhysicalThreshold) {
    RecordProperty("requirements", "PR-SP-01 PR-SP-06");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    AircraftState state = createNormalAircraftState();
    state.flap_position_deg = 30.0;
    state.gear_down = true;
    state.aircraft_configuration_required = true;
    state.aircraft_configuration_valid = true;
    state.timestamp = std::chrono::steady_clock::now();
    state.aircraft_configuration_timestamp = state.timestamp;

    const StallConfigurationData schedule =
        getStallConfigurationDataForState(state, config_.stall_params);
    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());
    const DynamicEnvelopeLimits limits = calculator.calculateLimits(state);
    ASSERT_NEAR(limits.stick_shaker_aoa,
                limits.critical_stall_aoa - schedule.warning_margin_deg,
                1.0e-9);

    state.angle_of_attack = limits.stick_shaker_aoa - 0.01;
    refreshAoAMeasurement(state);
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_NE(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_FALSE(sps->getStickShakerStatus().active);

    state.angle_of_attack = limits.stick_shaker_aoa;
    refreshAoAMeasurement(state);
    state.aircraft_configuration_timestamp = state.timestamp;
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_EQ(StallProtectionState::STALL_WARNING, sps->getState());
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    double computed_threshold = 0.0;
    double specified_threshold = 0.0;
    double error = 0.0;
    bool within_tolerance = false;
    ASSERT_TRUE(standard_sps->getWarningThresholdAccuracyStatus(
        computed_threshold, specified_threshold, error, within_tolerance));
    EXPECT_NEAR(limits.stick_shaker_aoa, computed_threshold, 1.0e-9);
    EXPECT_NEAR(computed_threshold, specified_threshold, 1.0e-9);
    EXPECT_LE(error, 1.0);
    EXPECT_TRUE(within_tolerance);
}

TEST_F(StallProtectionTest, MissingMachAndBalanceKeepSharedConfigurationReference) {
    RecordProperty("requirements", "PR-SP-06");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    AircraftState state = createNormalAircraftState();
    state.flap_position_deg = 15.0;
    state.gear_down = true;
    state.mach_number = std::numeric_limits<double>::quiet_NaN();
    state.center_of_gravity_pct = std::numeric_limits<double>::quiet_NaN();
    state.cg_mac = std::numeric_limits<double>::quiet_NaN();

    const StallConfigurationData schedule =
        getStallConfigurationDataForState(state, config_.stall_params);
    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());
    const DynamicEnvelopeLimits limits = calculator.calculateLimits(state);
    ASSERT_NEAR(schedule.stall_aoa_deg, limits.critical_stall_aoa, 1.0e-9);
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_NEAR(limits.critical_stall_aoa - state.angle_of_attack,
                sps->getAoAMargin(), 1.0e-9);
}

TEST_F(StallProtectionTest, UnavailableOrStaleRequiredConfigurationUsesWarningFallbackWithoutPusher) {
    RecordProperty("requirements", "PR-SP-01 PR-SP-06 SR-SP-07");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    AircraftState state = createNormalAircraftState();
    state.aircraft_configuration_required = true;
    state.aircraft_configuration_valid = false;
    state.timestamp = std::chrono::steady_clock::now();
    const StallConfigurationData fallback =
        getStallConfigurationDataForState(state, config_.stall_params);
    const auto clean = getStallConfigurationData(0.0, false, config_.stall_params);
    EXPECT_LT(fallback.stall_aoa_deg - fallback.warning_margin_deg,
              clean.stall_aoa_deg - clean.warning_margin_deg);

    FlightEnvelopeCalculator calculator(config_);
    ASSERT_EQ(StatusCode::SUCCESS, calculator.initialize());
    DynamicEnvelopeLimits limits = calculator.calculateLimits(state);
    ASSERT_NEAR(fallback.stall_aoa_deg, limits.critical_stall_aoa, 1.0e-9);
    state.angle_of_attack = fallback.stall_aoa_deg + 0.1;
    refreshAoAMeasurement(state);
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_LT(sps->getAoAMargin(), 0.0);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    state.aircraft_configuration_valid = true;
    state.aircraft_configuration_timestamp = state.timestamp -
        std::chrono::milliseconds{51};
    const StallConfigurationData stale_fallback =
        getStallConfigurationDataForState(state, config_.stall_params);
    EXPECT_DOUBLE_EQ(fallback.stall_aoa_deg, stale_fallback.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(fallback.warning_margin_deg, stale_fallback.warning_margin_deg);
    limits = calculator.calculateLimits(state);
    ASSERT_NEAR(stale_fallback.stall_aoa_deg, limits.critical_stall_aoa, 1.0e-9);
    ASSERT_EQ(StatusCode::OK, standard_sps->update(state));
    EXPECT_FALSE(sps->getStickPusherStatus().active);
}

TEST_F(StallProtectionTest, ConservativeFallbackIncludesCleanWarningReference) {
    StallProtectionParameters parameters = config_.stall_params;
    parameters.base_stall_aoa_deg = 14.0;
    parameters.warning_margin_deg = 3.0;
    parameters.configuration_schedule = {
        {10.0, false, 18.0, 0.9, 3.0, 2.0, 1.0},
        {20.0, true, 17.0, 0.8, 4.0, 3.0, 1.1}};

    const StallConfigurationData fallback =
        getConservativeStallWarningData(parameters);
    EXPECT_DOUBLE_EQ(14.0, fallback.stall_aoa_deg);
    EXPECT_DOUBLE_EQ(3.0, fallback.warning_margin_deg);
}

/**
 * @test Verify approach-to-stall detection
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [FR-SP-01] System shall monitor angle-of-attack to identify approach-to-stall
 */
TEST_F(StallProtectionTest, ApproachToStall) {
    // Get a standard SPS implementation
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);
    
    // Set stall AoA to 15 degrees and warning margin to 5 degrees
    std_sps->setStallAoA(15.0);
    std_sps->setWarningMargin(5.0);
    
    // Create a state with AoA approaching stall warning threshold
    // At AoA 11 degrees, we're in "approaching stall" range (> 7.5 degrees but < 10 degrees)
    AircraftState state = createHighAoAState(9.0);
    
    // Update SPS
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    
    // State should be APPROACHING_STALL
    EXPECT_EQ(sps->getState(), StallProtectionState::APPROACHING_STALL);
    
    // Shaker and pusher should still be inactive
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // AoA margin should be positive but getting smaller
    EXPECT_GT(sps->getAoAMargin(), 0.0);
    EXPECT_LT(sps->getAoAMargin(), 7.5);
    
    // Control commands should still pass through unmodified (no intervention yet)
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    
    // In approaching stall, commands are still unmodified
    EXPECT_DOUBLE_EQ(protected_cmds.elevator, original_cmds.elevator);
    EXPECT_DOUBLE_EQ(protected_cmds.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds.throttle, original_cmds.throttle);
}

/**
 * @test Verify stall warning activation with stick shaker
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [VR-SP-03] Tests shall verify measured AoA at warning onset versus actual
 *              stall AoA matches design margin
 * @requirement [FR-SP-04] System shall provide stick shaker alerts when approach-to-stall detected
 * @requirement [PR-SP-01] Pre-stall warning at least 5 knots or equivalent AoA margin above stall
 */
TEST_F(StallProtectionTest, StallWarning) {
    // Get a standard SPS implementation
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);
    
    // Set stall AoA to 15 degrees and warning margin to 5 degrees
    std_sps->setStallAoA(15.0);
    std_sps->setWarningMargin(5.0);
    
    // Create a state with AoA at stall warning threshold
    // At AoA 11 degrees, we're within warning margin (15 - 5 = 10 degrees)
    AircraftState state = createHighAoAState(12.0);
    
    // Update SPS multiple times to allow filtered AoA margin to update
    for (int i = 0; i < 5; i++) {
        EXPECT_EQ(sps->update(state), StatusCode::OK);
    }
    
    // Increase AoA into warning range
    state.angle_of_attack = 13.0;
    refreshAoAMeasurement(state);
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    
    // State should eventually change to STALL_WARNING
    // In the implementation, it might take multiple updates due to filtering
    for (int i = 0; i < 10 && sps->getState() != StallProtectionState::STALL_WARNING; ++i) {
        EXPECT_EQ(sps->update(state), StatusCode::OK);
    }
    
    // Check that we eventually reached STALL_WARNING state
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    
    // Stick shaker should be active
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_GT(sps->getStickShakerStatus().intensity, 0.0);
    
    // Stick pusher should still be inactive
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // AoA margin should be positive but small
    EXPECT_GT(sps->getAoAMargin(), 0.0);
    EXPECT_LT(sps->getAoAMargin(), 7.5);
    
    // Control commands should be modified to limit further AoA increase
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    
    // Elevator command should be modified (less negative/nose-up)
    EXPECT_GT(protected_cmds.elevator, original_cmds.elevator);
    
    // Other controls should be unchanged
    EXPECT_DOUBLE_EQ(protected_cmds.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds.throttle, original_cmds.throttle);
}

TEST_F(StallProtectionTest, WarningDeliveryFailureDoesNotCancelProtectionAndIsRetried) {
    RecordProperty("requirements", "FR-SP-04 FR-SP-07 FR-SP-08 SR-SP-06");
    class FailingWarningOutput final : public StandardWarningSystem {
    public:
        StatusCode activateWarning(const std::string& id,
                                  const std::unordered_map<std::string, std::string>&) override {
            if (id != "STALL_WARNING") return StatusCode::OK;
            ++attempts;
            if (attempts == 1) throw std::runtime_error("Warning output unavailable");
            if (attempts == 2) return StatusCode::ERROR_HARDWARE_FAILURE;
            return StatusCode::OK;
        }
        int attempts = 0;
    } warnings;
    ASSERT_EQ(warnings.initialize(), StatusCode::OK);
    StandardSPS isolated_sps(config_, &warnings);
    auto failures = std::make_shared<SPSFailureAnnunciationController>();
    ASSERT_EQ(isolated_sps.setFailureAnnunciationController(failures), StatusCode::OK);
    ASSERT_EQ(isolated_sps.initialize(), StatusCode::OK);
    isolated_sps.setStallAoA(15.0);
    isolated_sps.setWarningMargin(5.0);
    for (const auto status : {StatusCode::ERROR_GENERAL, StatusCode::ERROR_HARDWARE_FAILURE}) {
        EXPECT_EQ(isolated_sps.update(createHighAoAState(13.0)), status);
        EXPECT_TRUE(isolated_sps.isLastUpdateFailureIsolated());
        EXPECT_TRUE(isolated_sps.getStickShakerStatus().active);
        EXPECT_TRUE(failures->isFailureActive(SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE));
        EXPECT_GT(isolated_sps.protectCommands(createClimbCommands()).elevator,
                  createClimbCommands().elevator);
    }
    EXPECT_EQ(isolated_sps.update(createHighAoAState(13.0)), StatusCode::OK);
    EXPECT_EQ(warnings.attempts, 3);
    EXPECT_FALSE(isolated_sps.isLastUpdateFailureIsolated());
    EXPECT_FALSE(failures->isFailureActive(SPSFailureMode::SPS_WARNING_OUTPUT_FAILURE));
}

TEST_F(StallProtectionTest, DisableDuringWarningDeliveryWithdrawsTheOutstandingRequest) {
    RecordProperty("requirements", "FR-SP-07 FR-SP-08 SR-SP-06");
    class WarningOutput final : public StandardWarningSystem {
    public:
        StatusCode activateWarning(const std::string& id,
                                  const std::unordered_map<std::string, std::string>&) override {
            if (id != "STALL_WARNING") return StatusCode::OK;
            ++activations;
            EXPECT_EQ(protection->getState(), StallProtectionState::STALL_WARNING);
            protection->setEnabled(false);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        StatusCode deactivateWarning(const std::string& id) override {
            if (id == "STALL_WARNING") ++releases;
            return StatusCode::OK;
        }
        StandardSPS* protection = nullptr;
        int activations = 0;
        int releases = 0;
    } warnings;
    ASSERT_EQ(warnings.initialize(), StatusCode::OK);
    StandardSPS protection(config_, &warnings);
    warnings.protection = &protection;
    ASSERT_EQ(protection.initialize(), StatusCode::OK);
    protection.setStallAoA(15.0);
    protection.setWarningMargin(5.0);
    EXPECT_EQ(protection.update(createHighAoAState(13.0)), StatusCode::OK);
    EXPECT_FALSE(protection.isEnabled());
    EXPECT_FALSE(protection.getStickShakerStatus().active);
    EXPECT_EQ(warnings.releases, 1);
    EXPECT_EQ(protection.update(createHighAoAState(13.0)), StatusCode::OK);
    EXPECT_EQ(warnings.activations, 1);
    EXPECT_EQ(warnings.releases, 1);
}

TEST_F(StallProtectionTest, ShakerSpeedMarginUsesCurrentStallSpeedEstimate) {
    ASSERT_NE(dynamic_cast<StandardSPS*>(sps.get()), nullptr);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 120.0;
    state.angle_of_attack = 2.0;
    state.vstall_current = 112.0;

    ASSERT_EQ(sps->update(state), StatusCode::OK);

    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_GT(sps->getStickShakerStatus().intensity, 0.0);
}

TEST_F(StallProtectionTest, ShakerStillActivatesWhenInitialMarginIsBelowFiveKnots) {
    ASSERT_NE(dynamic_cast<StandardSPS*>(sps.get()), nullptr);

    AircraftState state = createNormalAircraftState();
    state.airspeed = 115.0;
    state.angle_of_attack = 2.0;
    state.vstall_current = 112.0;

    ASSERT_EQ(sps->update(state), StatusCode::OK);

    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
}

/**
 * @test Verify stall protection with stick pusher activation
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [FR-SP-05] System shall initiate corrective pitch-down commands via stick pusher
 * @requirement [FR-SP-06] System shall coordinate with autopilot pitch commands during stall protection
 */
TEST_F(StallProtectionTest, StallProtection) {
    // Get a standard SPS implementation
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);
    
    // Set stall AoA to 15 degrees, warning margin to 5 degrees, and protection margin to 3 degrees
    std_sps->setStallAoA(15.0);
    std_sps->setWarningMargin(5.0);
    std_sps->setProtectionMargin(3.0);
    
    // AoA at 13 degrees enters protection state but remains below current stall AoA.
    AircraftState state = createHighAoAState(13.0);
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_GT(sps->getAoAMargin(), 0.0);
    EXPECT_LT(sps->getAoAMargin(), 3.0);

    state.angle_of_attack = 16.0;
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_TRUE(sps->getStickPusherStatus().active);
    EXPECT_GT(sps->getStickPusherStatus().force_command_normalized, 0.0);
    EXPECT_LT(sps->getAoAMargin(), 3.0);

    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    EXPECT_GT(protected_cmds.elevator, 0.0);
    EXPECT_NEAR(protected_cmds.aileron, original_cmds.aileron * 0.5, 0.01);
}

TEST_F(StallProtectionTest, PitchRateCannotCreateCorrectiveAuthorityOutsideFiveDegreeMargin) {
    RecordProperty("requirements", "FR-SP-01 FR-SP-03 PR-SP-05 SR-SP-07 VR-SP-02");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);

    const double stall_reference_aoa = config_.stall_params.base_stall_aoa_deg;
    const double safe_aoa = stall_reference_aoa - 6.0;
    AircraftState state = createHighAoAState(safe_aoa);
    state.flap_position_deg = 0.0;
    state.gear_extended = state.gear_down = false;
    state.airspeed = 150.0;
    state.pitch_rate = 10.0;
    auto neutral = createNeutralCommands();
    neutral.valid = true;

    // Hold the measured margin constant for longer than the pusher response deadline.
    const auto start = std::chrono::steady_clock::now();
    for (int sample = 0; sample < 55; ++sample) {
        SCOPED_TRACE(sample);
        std::this_thread::sleep_until(start + sample * std::chrono::milliseconds(20));
        const auto previous = state.timestamp;
        refreshAoAMeasurement(state);
        ASSERT_GT(state.timestamp, previous);
        ASSERT_EQ(sps->update(state), StatusCode::OK);
        const auto vote = standard_sps->getAoASensorVotingResult();
        ASSERT_TRUE(vote.voting_valid);
        ASSERT_EQ(vote.agreeing_sensor_count, 2);
        EXPECT_TRUE(vote.primary_contributed);
        EXPECT_TRUE(vote.secondary_contributed);
        EXPECT_NEAR(stall_reference_aoa - vote.voted_aoa_deg, 6.0, 1.0e-9);
        EXPECT_GT(stall_reference_aoa - vote.minimum_agreeing_aoa_deg,
                  StandardSPS::NUISANCE_AOA_MARGIN_DEG_PUBLIC);
        EXPECT_LT(standard_sps->getPredictedAoAMargin(), sps->getAoAMargin());
        EXPECT_LT(sps->getState(), StallProtectionState::STALL_PROTECTION);
        const auto pusher = sps->getStickPusherStatus();
        EXPECT_FALSE(pusher.active);
        EXPECT_DOUBLE_EQ(pusher.force_command_normalized, 0.0);
        EXPECT_FALSE(standard_sps->isAutopilotOverrideActive());
        EXPECT_DOUBLE_EQ(sps->protectCommands(neutral).elevator, 0.0);
    }

    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_EQ(standard_sps->getOverrideAuthority(), SPSOverrideAuthority::PITCH_LIMITING);

    // The same system still commands the pusher after fresh measurements
    // establish a sustained actual stall.
    AircraftState stalled_state = createHighAoAState(stall_reference_aoa + 1.5);
    stalled_state.airspeed = 150.0;
    for (int sample = 0; sample < 2; ++sample) {
        if (sample > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        refreshAoAMeasurement(stalled_state);
        ASSERT_EQ(sps->update(stalled_state), StatusCode::OK);
        if (sample == 0) {
            EXPECT_FALSE(sps->getStickPusherStatus().active);
        }
    }

    ASSERT_TRUE(sps->getStickPusherStatus().active);
    EXPECT_GT(sps->getStickPusherStatus().force_command_normalized, 0.0);
    EXPECT_GT(sps->protectCommands(neutral).elevator, 0.0);
}

TEST_F(StallProtectionTest, PusherReleasesBelowCriticalAoAWithWideProtectionMargin) {
    RecordProperty("requirements", "PR-SP-05 SR-SP-07 VR-SP-02");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(14.5);
    standard_sps->setWarningMargin(7.0);
    standard_sps->setProtectionMargin(6.0);

    auto state = createHighAoAState(14.6);
    state.airspeed = 150.0;
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    ASSERT_TRUE(sps->getStickPusherStatus().active);
    ASSERT_GT(sps->protectCommands(createNeutralCommands()).elevator, 0.0);

    state.angle_of_attack = 14.49;
    state.pitch_rate = 10.0;
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_FALSE(standard_sps->isAutopilotOverrideActive());
    EXPECT_DOUBLE_EQ(sps->protectCommands(createNeutralCommands()).elevator, 0.0);
    EXPECT_DOUBLE_EQ(standard_sps->getAutopilotCoordinationState().sps_pitch_command, 0.0);
}

/**
 * @test Verify stalled condition detection and maximum stick pusher response
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [FR-SP-05] System shall initiate corrective pitch-down commands via stick pusher
 */
TEST_F(StallProtectionTest, StalledCondition) {
    // Create a state with AoA beyond the stall threshold
    AircraftState state = createHighAoAState(17.0); // Well above the default stall AoA
    
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    
    // State should be STALLED
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    EXPECT_EQ(sps->update(state), StatusCode::OK);

    EXPECT_TRUE(sps->getStickPusherStatus().active);
    
    // Stick pusher should be at max force
    EXPECT_NEAR(sps->getStickPusherStatus().force_command_normalized, 1.0, 0.1);
    
    // AoA margin should be negative (stalled)
    EXPECT_LT(sps->getAoAMargin(), 0.0);
    
    // Control commands should be maximally modified for stall recovery
    ControlCommands original_cmds = createNeutralCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    
    // Elevator command should be strong nose down
    EXPECT_GT(protected_cmds.elevator, 0.5); // Strong nose down
    
    // Aileron should be reduced (to limit roll during recovery)
    EXPECT_NEAR(protected_cmds.aileron, original_cmds.aileron * 0.5, 0.01);
}

TEST_F(StallProtectionTest, PusherRequiresFreshCriticalSamplesAndCurrentNeutralPilotInput) {
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(15.0);

    AircraftState state = createHighAoAState(16.0);
    state.timestamp = TimePoint{};
    state.sensor_status.aoa_primary_timestamp = TimePoint{};
    state.sensor_status.aoa_secondary_timestamp = TimePoint{};
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_DOUBLE_EQ(sps->protectCommands(createNeutralCommands()).elevator, 0.0);

    state.control_column_position = std::numeric_limits<double>::quiet_NaN();
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    state.control_column_position = 0.2;
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    state.control_column_position = 0.0;
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    ASSERT_TRUE(sps->getStickPusherStatus().active);

    state.sensor_status.aoa_primary_valid = false;
    state.sensor_status.aoa_secondary_valid = false;
    state.sensor_status.aoa_primary_reading_available = false;
    state.sensor_status.aoa_secondary_reading_available = false;
    state.sensor_status.aoa_computed_valid = false;
    state.sensor_status.any_aoa_valid = false;
    state.sensor_status.all_aoa_invalid = true;
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
}

TEST_F(StallProtectionTest, BothProbeStreamsMustSustainCriticalAoA) {
    RecordProperty("requirements", "PR-SP-03 SR-SP-05");
    auto state = createHighAoAState(18.0);
    const auto now = std::chrono::steady_clock::now();
    auto& sensors = state.sensor_status;
    state.timestamp = now - std::chrono::milliseconds(40);
    sensors.aoa_primary_timestamp = now - std::chrono::milliseconds(70);
    sensors.aoa_secondary_timestamp = state.timestamp;
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    // The second probe still holds its first reading.
    state.timestamp = now - std::chrono::milliseconds(10);
    sensors.aoa_primary_timestamp = state.timestamp;
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    state.timestamp = now;
    sensors.aoa_secondary_timestamp = state.timestamp;
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_TRUE(sps->getStickPusherStatus().active);
}

TEST_F(StallProtectionTest, PusherRequiresEveryAgreeingProbeAboveDynamicCriticalAoA) {
    RecordProperty("requirements", "PR-SP-03 SR-SP-07");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(15.0);

    auto state = createHighAoAState(14.0);
    state.center_of_gravity_pct = 45.0;
    auto& sensors = state.sensor_status;
    const auto submit = [&](double primary, double secondary) {
        const auto timestamp = std::chrono::steady_clock::now();
        state.timestamp = timestamp;
        sensors.aoa_primary_timestamp = timestamp;
        sensors.aoa_secondary_timestamp = timestamp;
        sensors.aoa_primary_deg = primary;
        sensors.aoa_secondary_deg = secondary;
        return sps->update(state);
    };

    ASSERT_EQ(submit(14.0, 12.5), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(submit(14.0, 12.5), StatusCode::OK);

    const auto vote = standard_sps->getAoASensorVotingResult();
    ASSERT_TRUE(vote.voting_valid);
    ASSERT_TRUE(vote.primary_contributed);
    ASSERT_TRUE(vote.secondary_contributed);
    EXPECT_DOUBLE_EQ(vote.minimum_agreeing_aoa_deg, 12.5);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_DOUBLE_EQ(sps->protectCommands(createNeutralCommands()).elevator, 0.0);
}

TEST_F(StallProtectionTest, LowAuthoritativeAoADoesNotPermitPusherFromHigherProbes) {
    RecordProperty("requirements", "PR-SP-03 SR-SP-07");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(15.0);

    auto state = createHighAoAState(13.5);
    state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    auto& sensors = state.sensor_status;
    const auto submit = [&] {
        const auto timestamp = std::chrono::steady_clock::now();
        state.timestamp = timestamp;
        sensors.aoa_primary_timestamp = timestamp;
        sensors.aoa_secondary_timestamp = timestamp;
        sensors.aoa_primary_deg = 16.0;
        sensors.aoa_secondary_deg = 16.0;
        return sps->update(state);
    };

    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(submit(), StatusCode::OK);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_DOUBLE_EQ(sps->protectCommands(createNeutralCommands()).elevator, 0.0);
}

TEST_F(StallProtectionTest, ExchangedProbeContributorsDoNotShareSustainedEvidence) {
    RecordProperty("requirements", "PR-SP-03 SR-SP-05 SR-SP-07");
    auto state = createHighAoAState(18.0);
    auto& sensors = state.sensor_status;
    sensors.aoa_tertiary_valid = true;
    sensors.aoa_tertiary_reading_available = true;
    sensors.aoa_tertiary_sensor_id = "TEST_AOA_TERTIARY";
    sensors.aoa_tertiary_quality = 1.0;

    const auto submit = [&](double primary, double secondary, double tertiary) {
        const auto timestamp = std::chrono::steady_clock::now();
        state.timestamp = timestamp;
        sensors.aoa_primary_timestamp = timestamp;
        sensors.aoa_secondary_timestamp = timestamp;
        sensors.aoa_tertiary_timestamp = timestamp;
        sensors.aoa_primary_deg = primary;
        sensors.aoa_secondary_deg = secondary;
        sensors.aoa_tertiary_deg = tertiary;
        return sps->update(state);
    };

    ASSERT_EQ(submit(18.0, 18.0, 8.0), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(submit(18.0, 8.0, 18.0), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(submit(8.0, 18.0, 18.0), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(submit(8.0, 18.0, 18.0), StatusCode::OK);
    EXPECT_TRUE(sps->getStickPusherStatus().active);
}

TEST_F(StallProtectionTest, SyntheticAndAirspeedOnlyAoAKeepWarningsWithoutPusher) {
    RecordProperty("requirements", "DR-SP-04 SR-SP-07");
    auto* standard_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(standard_sps, nullptr);
    standard_sps->setStallAoA(15.0);

    auto synthetic_state = createHighAoAState(18.0);
    synthetic_state.sensor_status.aoa_primary_valid = false;
    synthetic_state.sensor_status.aoa_secondary_valid = false;
    synthetic_state.sensor_status.aoa_primary_reading_available = false;
    synthetic_state.sensor_status.aoa_secondary_reading_available = false;
    synthetic_state.sensor_status.aoa_computed_valid = true;
    synthetic_state.sensor_status.aoa_computed_deg = 18.0;
    synthetic_state.sensor_status.any_aoa_valid = true;
    synthetic_state.sensor_status.all_aoa_invalid = false;
    ASSERT_EQ(sps->update(synthetic_state), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    synthetic_state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(sps->update(synthetic_state), StatusCode::OK);
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_LE(sps->protectCommands(createClimbCommands()).elevator, 0.0);

    auto airspeed_state = createNormalAircraftState();
    airspeed_state.sensor_status.aoa_primary_valid = false;
    airspeed_state.sensor_status.aoa_secondary_valid = false;
    airspeed_state.sensor_status.aoa_primary_reading_available = false;
    airspeed_state.sensor_status.aoa_secondary_reading_available = false;
    airspeed_state.sensor_status.aoa_computed_valid = false;
    airspeed_state.sensor_status.any_aoa_valid = false;
    airspeed_state.sensor_status.all_aoa_invalid = true;
    airspeed_state.airspeed = 50.0;
    ASSERT_EQ(sps->update(airspeed_state), StatusCode::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    airspeed_state.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(sps->update(airspeed_state), StatusCode::OK);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_LE(sps->protectCommands(createNeutralCommands()).elevator, 0.0);
}

TEST_F(StallProtectionTest, LostInputReleasesPusherAndRequiresNewCriticalMeasurements) {
    RecordProperty("requirements", "PR-SP-03 PR-SP-05 SR-SP-07");
    auto state = createHighAoAState(18.0);
    const auto start = std::chrono::steady_clock::now() - std::chrono::milliseconds(80);
    const auto measure = [&](int elapsed_ms) {
        state.timestamp = start + std::chrono::milliseconds(elapsed_ms);
        state.sensor_status.aoa_primary_timestamp = state.timestamp;
        state.sensor_status.aoa_secondary_timestamp = state.timestamp;
        return sps->update(state);
    };
    ASSERT_EQ(measure(0), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    state.timestamp += std::chrono::milliseconds(20);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    ASSERT_EQ(measure(20), StatusCode::OK);
    ASSERT_TRUE(sps->getStickPusherStatus().active);
    ASSERT_EQ(sps->invalidateAoAInput(), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_FALSE(sps->isAutopilotOverrideActive());
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_DOUBLE_EQ(sps->protectCommands(createNeutralCommands()).elevator, 0.0);
    ASSERT_EQ(measure(40), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    ASSERT_EQ(measure(59), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    ASSERT_EQ(measure(60), StatusCode::OK);
    EXPECT_TRUE(sps->getStickPusherStatus().active);
    sps->setEnabled(false);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
}

TEST_F(StallProtectionTest, PhysicalOverrideWithdrawsPitchAuthorityUntilNewCriticalSamples) {
    RecordProperty("requirements", "DR-SP-02 FR-SP-06 SR-SP-07");
    struct Feedback {
        double force;
        bool override_signal;
        bool read_failed;
        bool pilot_override_expected;
    };
    for (const auto& feedback : {
             Feedback{-0.6, false, false, true},
             Feedback{-0.8, false, false, true},
             Feedback{0.0, true, false, true},
             Feedback{0.8, false, false, false},
             Feedback{std::numeric_limits<double>::quiet_NaN(), false, false, false},
             Feedback{0.0, false, true, false}}) {
        SCOPED_TRACE(feedback.force);
        StandardSPS protection(config_);
        ASSERT_EQ(protection.initialize(), StatusCode::OK);
        auto hardware = std::make_unique<RecordingStickPusher>();
        auto* pusher = hardware.get();
        StandardSPSTestAccess::installPusherHardware(protection, std::move(hardware));

        auto state = createHighAoAState(18.0);
        const auto now = std::chrono::steady_clock::now();
        const auto sample = [&](int age_ms) {
            state.timestamp = now - std::chrono::milliseconds(age_ms);
            state.sensor_status.aoa_primary_timestamp = state.timestamp;
            state.sensor_status.aoa_secondary_timestamp = state.timestamp;
            return protection.update(state);
        };
        ASSERT_EQ(sample(65), StatusCode::OK);
        ASSERT_EQ(sample(45), StatusCode::OK);
        ASSERT_TRUE(protection.getStickPusherStatus().active);

        pusher->pilot_force = feedback.force;
        pusher->override_signal = feedback.override_signal;
        pusher->override_read_failed = feedback.read_failed;
        auto pilot = createNeutralCommands();
        pilot.elevator = -0.4;
        pilot.aileron = 0.2;
        const auto result = protection.protectCommands(pilot);
        EXPECT_DOUBLE_EQ(result.elevator, pilot.elevator);
        EXPECT_DOUBLE_EQ(result.aileron, 0.1);
        EXPECT_EQ(protection.isPilotOverrideDetected(), feedback.pilot_override_expected);
        EXPECT_FALSE(protection.getAutopilotCoordinationState().override_active);
        EXPECT_FALSE(protection.getStickPusherStatus().active);
        EXPECT_TRUE(protection.getStickShakerStatus().active);
        EXPECT_EQ(pusher->deactivation_count, 1);
        ASSERT_EQ(sample(25), StatusCode::OK);
        EXPECT_FALSE(protection.getStickPusherStatus().active);

        pusher->pilot_force = 0.0;
        pusher->override_signal = false;
        pusher->override_read_failed = false;
        ASSERT_EQ(sample(20), StatusCode::OK);
        EXPECT_FALSE(protection.isPilotOverrideDetected());
        EXPECT_FALSE(protection.getStickPusherStatus().active);
        ASSERT_EQ(sample(0), StatusCode::OK);
        EXPECT_TRUE(protection.getStickPusherStatus().active);
        EXPECT_EQ(pusher->activation_count, 2);
    }
}

TEST_F(StallProtectionTest, PusherForceLimitDoesNotSetElevatorCommand) {
    AircraftConfiguration limited_config = config_;
    limited_config.stall_params.max_stick_pusher_force = 0.2;
    limited_config.stall_params.max_stick_pusher_force_newtons = 300.0;
    auto limited_sps = createSPS(limited_config);
    ASSERT_NE(limited_sps, nullptr);
    ASSERT_EQ(limited_sps->initialize(), StatusCode::OK);

    AircraftState state = createHighAoAState(17.0);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    ASSERT_EQ(limited_sps->update(state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    EXPECT_FALSE(limited_sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(state);
    ASSERT_EQ(sps->update(state), StatusCode::OK);
    ASSERT_EQ(limited_sps->update(state), StatusCode::OK);

    ASSERT_EQ(sps->getState(), StallProtectionState::STALLED);
    ASSERT_EQ(limited_sps->getState(), StallProtectionState::STALLED);

    const double unrestricted_pusher_force = sps->getStickPusherStatus().force_command_normalized;
    const StickPusherStatus limited_pusher_status = limited_sps->getStickPusherStatus();
    const double limited_pusher_force = limited_pusher_status.force_command_normalized;
    EXPECT_GT(unrestricted_pusher_force, limited_pusher_force);
    EXPECT_NEAR(limited_pusher_force, 0.2, 1.0e-9);
    EXPECT_NEAR(limited_pusher_status.commanded_force_newtons.value, 60.0, 1.0e-9);

    const ControlCommands neutral_commands = createNeutralCommands();
    const ControlCommands unrestricted_commands = sps->protectCommands(neutral_commands);
    const ControlCommands limited_commands = limited_sps->protectCommands(neutral_commands);

    EXPECT_DOUBLE_EQ(unrestricted_commands.elevator, 1.0);
    EXPECT_DOUBLE_EQ(limited_commands.elevator, unrestricted_commands.elevator);
}

/**
 * @test Verify recovery from stall through all protection states
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [FR-SP-01] System shall monitor AoA to identify stall events
 */
TEST_F(StallProtectionTest, StallRecovery) {
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);
    std_sps->setStallAoA(15.0);
    std_sps->setWarningMargin(5.0);
    std_sps->setProtectionMargin(3.0);

    // First put the aircraft into a stall
    AircraftState stalled_state = createHighAoAState(17.0);
    
    EXPECT_EQ(sps->update(stalled_state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(stalled_state);
    EXPECT_EQ(sps->update(stalled_state), StatusCode::OK);
    
    // Verify we're in STALLED state
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    
    // Now simulate recovery by gradually decreasing AoA
    for (double aoa = 16.0; aoa > 2.0; aoa -= 1.0) {
        AircraftState recovering_state = createHighAoAState(aoa);
        
        // Update SPS multiple times for each AoA
        for (int i = 0; i < 3; i++) {
            EXPECT_EQ(sps->update(recovering_state), StatusCode::OK);
        }
        
        // As AoA decreases, check that the system progresses through the states
        if (aoa > 15.0) {
            EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
            EXPECT_TRUE(sps->getStickPusherStatus().active);
        } else if (aoa > 12.0) {
            // Corrective pusher authority ends below measured critical AoA.
            EXPECT_EQ(sps->getState(), StallProtectionState::STALL_PROTECTION);
            EXPECT_EQ(sps->getStickPusherStatus().active, aoa >= 15.0);
        } else if (aoa >= 10.0) {
            // Once below protection threshold, we should move to warning state
            EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
            EXPECT_FALSE(sps->getStickPusherStatus().active);
            EXPECT_TRUE(sps->getStickShakerStatus().active);
        } else if (aoa > 7.5) {
            // Once below warning threshold, we should be in approaching state
            EXPECT_EQ(sps->getState(), StallProtectionState::APPROACHING_STALL);
            EXPECT_FALSE(sps->getStickPusherStatus().active);
        }
    }
    
    // Finally, update with a normal state
    AircraftState normal_state = createNormalAircraftState();
    
    // Update multiple times to ensure filtered values have stabilized
    for (int i = 0; i < 10; i++) {
        EXPECT_EQ(sps->update(normal_state), StatusCode::OK);
    }
    
    // Verify we're back to NORMAL state
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Both stick shaker and pusher should be inactive
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // AoA margin should be large positive
    EXPECT_GT(sps->getAoAMargin(), 5.0);
}

// Test disabling the SPS
TEST_F(StallProtectionTest, DisablingSPS) {
    // Create a state with high AoA that would normally trigger protection
    AircraftState high_aoa_state = createHighAoAState(13.0);
    
    // Update SPS with this state to ensure we're in a protection state
    for (int i = 0; i < 10; i++) {
        EXPECT_EQ(sps->update(high_aoa_state), StatusCode::OK);
    }
    
    // Verify we're in a protection state
    EXPECT_NE(sps->getState(), StallProtectionState::NORMAL);
    
    // Now disable the SPS
    sps->setEnabled(false);
    EXPECT_FALSE(sps->isEnabled());
    
    // Update again with the same high AoA
    EXPECT_EQ(sps->update(high_aoa_state), StatusCode::OK);
    
    // System should go to NORMAL state when disabled
    EXPECT_EQ(sps->getState(), StallProtectionState::NORMAL);
    
    // Both stick shaker and pusher should be inactive
    EXPECT_FALSE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // Commands should pass through unchanged
    ControlCommands original_cmds = createClimbCommands();
    ControlCommands protected_cmds = sps->protectCommands(original_cmds);
    
    EXPECT_DOUBLE_EQ(protected_cmds.elevator, original_cmds.elevator);
    EXPECT_DOUBLE_EQ(protected_cmds.aileron, original_cmds.aileron);
    EXPECT_DOUBLE_EQ(protected_cmds.rudder, original_cmds.rudder);
    EXPECT_DOUBLE_EQ(protected_cmds.throttle, original_cmds.throttle);
}

TEST_F(StallProtectionTest, DisableRetriesFailedPusherReleaseAndKeepsFEPShakerDemand) {
    RecordProperty("requirements", "IR-SP-04 SR-SP-06");
    auto shared_shaker = std::make_shared<StickShaker>();
    auto standard_sps = std::make_shared<StandardSPS>(config_, nullptr, shared_shaker);
    auto failure_annunciation =
        std::make_shared<SPSFailureAnnunciationController>(nullptr);
    ASSERT_EQ(standard_sps->setFailureAnnunciationController(failure_annunciation),
              StatusCode::OK);
    ASSERT_EQ(standard_sps->initialize(), StatusCode::OK);

    auto hardware = std::make_unique<RecordingStickPusher>();
    RecordingStickPusher* hardware_view = hardware.get();
    StandardSPSTestAccess::installPusherHardware(*standard_sps, std::move(hardware));

    ASSERT_EQ(shared_shaker->setRequest(StickShaker::RequestSource::FEP, true, 0.4),
              StatusCode::OK);

    auto stall_state = createHighAoAState(18.0);
    const auto now = std::chrono::steady_clock::now();
    stall_state.timestamp = now - std::chrono::milliseconds(20);
    stall_state.sensor_status.aoa_primary_timestamp = stall_state.timestamp;
    stall_state.sensor_status.aoa_secondary_timestamp = stall_state.timestamp;
    ASSERT_EQ(standard_sps->update(stall_state), StatusCode::OK);
    ASSERT_FALSE(standard_sps->getStickPusherStatus().active);
    stall_state.timestamp = now;
    stall_state.sensor_status.aoa_primary_timestamp = now;
    stall_state.sensor_status.aoa_secondary_timestamp = now;
    ASSERT_EQ(standard_sps->update(stall_state), StatusCode::OK);
    ASSERT_TRUE(standard_sps->getProtectionStatus().active);
    ASSERT_TRUE(shared_shaker->hasRequest(StickShaker::RequestSource::SPS));
    ASSERT_TRUE(standard_sps->getStickPusherStatus().active);
    ASSERT_EQ(hardware_view->activation_count, 1);

    hardware_view->fail_deactivation = true;
    standard_sps->setEnabled(false);
    EXPECT_FALSE(standard_sps->getProtectionStatus().active);
    EXPECT_EQ(standard_sps->getProtectionStatus().priority, ProtectionPriority::NONE);
    EXPECT_EQ(hardware_view->deactivation_count, 1);
    EXPECT_TRUE(standard_sps->getStickPusherStatus().active);
    EXPECT_TRUE(standard_sps->getStickPusherStatus().activation_failed);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));

    standard_sps->setEnabled(false);
    EXPECT_EQ(hardware_view->deactivation_count, 2);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));

    hardware_view->publishHealth(ActuatorHealth::DEGRADED, 0x2101U);
    hardware_view->publishHealth(ActuatorHealth::HEALTHY, 0U);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));
    EXPECT_EQ(standard_sps->update(createNormalAircraftState()),
              StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_TRUE(standard_sps->isLastUpdateFailureIsolated());
    EXPECT_TRUE(standard_sps->isLastUpdateFailureIsolated());
    EXPECT_EQ(hardware_view->deactivation_count, 3);
    EXPECT_EQ(hardware_view->activation_count, 1);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));

    EXPECT_EQ(standard_sps->invalidateAoAInput(), StatusCode::ERROR_HARDWARE_FAILURE);
    EXPECT_TRUE(standard_sps->isLastUpdateFailureIsolated());
    EXPECT_TRUE(standard_sps->isLastUpdateFailureIsolated());
    EXPECT_EQ(hardware_view->deactivation_count, 4);
    EXPECT_EQ(hardware_view->activation_count, 1);

    standard_sps->setEnabled(false);
    EXPECT_EQ(hardware_view->deactivation_count, 5);
    EXPECT_TRUE(standard_sps->getStickPusherStatus().active);
    EXPECT_TRUE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));

    hardware_view->fail_deactivation = false;
    ASSERT_EQ(standard_sps->update(createNormalAircraftState()), StatusCode::OK);
    EXPECT_EQ(hardware_view->deactivation_count, 6);
    EXPECT_FALSE(standard_sps->getStickPusherStatus().active);
    EXPECT_FALSE(standard_sps->getStickPusherStatus().activation_failed);
    EXPECT_FALSE(failure_annunciation->isFailureActive(
        SPSFailureMode::STICK_PUSHER_ACTUATOR_FAILURE));

    const auto shaker_state = shared_shaker->getDeviceState();
    EXPECT_TRUE(shaker_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::FEP)]);
    EXPECT_FALSE(shaker_state.requested[
        static_cast<std::size_t>(StickShaker::RequestSource::SPS)]);
    EXPECT_TRUE(shaker_state.active);
    EXPECT_DOUBLE_EQ(shaker_state.intensity, 0.4);
    EXPECT_TRUE(standard_sps->getStickShakerStatus().active);
    EXPECT_DOUBLE_EQ(standard_sps->getStickShakerStatus().intensity, 0.4);

    ASSERT_EQ(standard_sps->update(createNormalAircraftState()), StatusCode::OK);
    EXPECT_EQ(hardware_view->deactivation_count, 6);
}

/**
 * @test Verify 3-second warning timing requirement before stall
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [PR-SP-02] At least 3 seconds warning prior to entering fully stalled condition
 */
TEST_F(StallProtectionTest, TimingRequirements) {
    // Per requirements, the stall warning system must provide at least 3 seconds warning
    // before entering a fully stalled condition, under nominal flight conditions
    
    // Get a standard SPS implementation
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);
    
    // Set up baseline conditions
    std_sps->setStallAoA(15.0);
    std_sps->setWarningMargin(5.0);
    std_sps->setProtectionMargin(3.0);
    
    // Create a moderately high AoA state (just below warning threshold)
    AircraftState state = createHighAoAState(9.8);
    
    // Update until we reach a stable state
    for (int i = 0; i < 10; i++) {
        EXPECT_EQ(sps->update(state), StatusCode::OK);
    }
    
    // Verify we're not in warning state yet
    EXPECT_EQ(sps->getState(), StallProtectionState::APPROACHING_STALL);
    
    // Now quickly increase AoA to a high value (just above warning threshold)
    state.angle_of_attack = 10.2;
    refreshAoAMeasurement(state);
    EXPECT_EQ(sps->update(state), StatusCode::OK);
    
    // Record time when we first cross into warning territory
    auto warning_start_time = std::chrono::steady_clock::now();
    
    // Update until we reach stall warning state
    for (int i = 0; i < 10 && sps->getState() != StallProtectionState::STALL_WARNING; i++) {
        EXPECT_EQ(sps->update(state), StatusCode::OK);
    }
    
    // Verify we've reached warning state
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    
    // Gradually increase AoA until we reach stall
    for (double aoa = 10.5; aoa <= 16.0; aoa += 0.5) {
        state.angle_of_attack = aoa;
        refreshAoAMeasurement(state);
        EXPECT_EQ(sps->update(state), StatusCode::OK);
        
        if (sps->getState() == StallProtectionState::STALLED) {
            break;
        }
        
        // Sleep a bit to simulate time passing in real flight
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    
    // Record time when we enter stall
    auto stall_time = std::chrono::steady_clock::now();
    
    // Calculate time between warning and stall
    auto warning_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        stall_time - warning_start_time).count() / 1000.0;
    
    // Warning duration should be at least 3 seconds
    EXPECT_GE(warning_duration, 3.0) 
        << "Warning duration was only " << warning_duration 
        << " seconds, which is less than the required 3 seconds";
}

/**
 * @test Verify stick pusher activation within 1 second of sustained critical AoA
 * @requirement [VR-SP-01] Tests shall induce near-stall flight conditions and verify
 *              timely warnings and stick pusher behavior
 * @requirement [PR-SP-03] Stick pusher activation within 1 second of sustained critical AoA exceedance
 */
TEST_F(StallProtectionTest, StickPusherTiming) {
    // According to requirements (5.2), if the pilot does not correct the approach to stall,
    // a stick pusher command shall activate within 1 second of sustained critical AoA exceedance
    
    // First, get system into a warning state
    AircraftState warning_state = createHighAoAState(11.5);
    
    // Update multiple times to establish stable warning state
    for (int i = 0; i < 10; i++) {
        EXPECT_EQ(sps->update(warning_state), StatusCode::OK);
    }
    
    // Verify we're in warning state with shaker active
    EXPECT_EQ(sps->getState(), StallProtectionState::STALL_WARNING);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    
    // A critical sample annunciates the stall but does not command the pusher alone.
    AircraftState critical_state = createHighAoAState(16.0);
    ASSERT_EQ(sps->update(critical_state), StatusCode::OK);
    const auto exceedance_start = critical_state.timestamp;
    EXPECT_EQ(sps->getState(), StallProtectionState::STALLED);
    EXPECT_TRUE(sps->getStickShakerStatus().active);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    ASSERT_EQ(sps->update(critical_state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    refreshAoAMeasurement(critical_state);
    ASSERT_EQ(sps->update(critical_state), StatusCode::OK);

    ASSERT_TRUE(sps->getStickPusherStatus().active);
    const auto activation_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - exceedance_start).count();
    EXPECT_LE(activation_duration, 1000)
        << "Stick pusher activation took " << activation_duration
        << " ms after the first fresh critical sample";
}

TEST_F(StallProtectionTest, LatePusherTimingViolationIsLoggedWithoutBlockingActivation) {
    TimingInspectableStandardSPS timing_sps(config_);
    ASSERT_EQ(timing_sps.initialize(), StatusCode::OK);

    std::mutex records_mutex;
    std::vector<LogMessage> timing_logs;
    auto& logger = Logger::getInstance();
    const int handler_id = logger.addLogHandler(
        [&records_mutex, &timing_logs](const LogMessage& message) {
            if (message.message.find("Stick pusher activation timing violation") != std::string::npos) {
                std::lock_guard<std::mutex> lock(records_mutex);
                timing_logs.push_back(message);
            }
        },
        LogLevel::WARNING);

    AircraftState critical_state = createHighAoAState(18.0);
    timing_sps.activateWithExpiredPusherDeadline(critical_state);
    logger.removeLogHandler(handler_id);

    EXPECT_TRUE(timing_sps.getStickPusherStatus().active);
    const auto metrics = timing_sps.getPerformanceMetrics();
    ASSERT_NE(metrics.find("pusher_timing_violations"), metrics.end());
    EXPECT_DOUBLE_EQ(metrics.at("pusher_timing_violations"), 1.0);

    std::lock_guard<std::mutex> lock(records_mutex);
    ASSERT_EQ(timing_logs.size(), 1U);
    EXPECT_EQ(timing_logs.front().level, LogLevel::WARNING);
    EXPECT_NE(timing_logs.front().message.find("activation remains permitted"), std::string::npos);
}

/**
 * @test Verify PR-SP-05 nuisance activation margin constant
 * @requirement [PR-SP-05] System shall not activate stick pusher nuisance activations more
 *              than 5 degrees angle of attack below actual stall angle of attack
 * @requirement [VR-SP-02] Tests shall confirm no nuisance activations occur with pusher
 *              deploying far from stall conditions
 *
 * This test verifies that the NUISANCE_AOA_MARGIN_DEG constant is correctly defined
 * and matches the formal verification specifications in TLA+ (NUISANCE_THRESHOLD_AOA)
 * and PRISM (NUISANCE_THRESHOLD) models.
 */
TEST_F(StallProtectionTest, NuisanceAoAMarginConstantPRSP05) {
    // Verify constant is defined with correct value per PR-SP-05 requirement
    EXPECT_DOUBLE_EQ(StandardSPS::NUISANCE_AOA_MARGIN_DEG_PUBLIC, 5.0)
        << "NUISANCE_AOA_MARGIN_DEG must equal 5.0 degrees per PR-SP-05 requirement";

    // Verify constant is distinct from rate threshold (which is in deg/sec)
    EXPECT_DOUBLE_EQ(StandardSPS::NUISANCE_AOA_RATE_THRESHOLD_PUBLIC, 5.0)
        << "NUISANCE_AOA_RATE_THRESHOLD should be 5.0 deg/sec";

    // These constants serve different purposes:
    // NUISANCE_AOA_MARGIN_DEG: AoA margin below stall (degrees)
    // NUISANCE_AOA_RATE_THRESHOLD: AoA change rate threshold (deg/sec)

    // Verify that stick pusher does not activate when AoA is more than
    // NUISANCE_AOA_MARGIN_DEG below stall AoA
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);

    // Set stall AoA to 15 degrees
    const double stall_aoa = 15.0;
    std_sps->setStallAoA(stall_aoa);

    // Calculate nuisance threshold: if AoA is below this, pusher should never activate
    const double nuisance_aoa_threshold = stall_aoa - StandardSPS::NUISANCE_AOA_MARGIN_DEG_PUBLIC;

    // Test at an AoA just below the nuisance threshold (should not trigger pusher)
    AircraftState safe_state = createHighAoAState(nuisance_aoa_threshold - 1.0);  // 9.0 degrees
    EXPECT_EQ(sps->update(safe_state), StatusCode::OK);
    EXPECT_FALSE(sps->getStickPusherStatus().active)
        << "Stick pusher must not activate when AoA is more than "
        << StandardSPS::NUISANCE_AOA_MARGIN_DEG_PUBLIC
        << " degrees below stall AoA (PR-SP-05 compliance)";
}

/**
 * @test Verify nuisance prevention logic uses NUISANCE_AOA_MARGIN_DEG correctly
 * @requirement [PR-SP-05] No nuisance activations more than 5 degrees AoA below actual stall
 *
 * This test verifies that the nuisance detection logic correctly uses the
 * NUISANCE_AOA_MARGIN_DEG constant to prevent false stick pusher activations.
 */
TEST_F(StallProtectionTest, NuisancePreventionLogicPRSP05) {
    auto* std_sps = dynamic_cast<StandardSPS*>(sps.get());
    ASSERT_NE(std_sps, nullptr);

    const double stall_aoa = 15.0;
    std_sps->setStallAoA(stall_aoa);

    // Sweep through AoA values below stall to verify nuisance prevention
    // At each point more than NUISANCE_AOA_MARGIN_DEG below stall,
    // the pusher must remain inactive
    const double nuisance_margin = StandardSPS::NUISANCE_AOA_MARGIN_DEG_PUBLIC;

    for (double aoa = 0.0; aoa < (stall_aoa - nuisance_margin - 0.1); aoa += 1.0) {
        AircraftState state = createHighAoAState(aoa);
        EXPECT_EQ(sps->update(state), StatusCode::OK);

        // Pusher must never activate this far from stall
        EXPECT_FALSE(sps->getStickPusherStatus().active)
            << "Stick pusher nuisance activation at AoA=" << aoa
            << " deg (margin=" << (stall_aoa - aoa) << " deg > "
            << nuisance_margin << " deg) violates PR-SP-05";
    }
}

} // namespace test
} // namespace ap

// Main function to run the tests
int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
