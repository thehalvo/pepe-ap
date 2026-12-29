#include <gtest/gtest.h>
#include "fep_intervention_logic.h"
#include "aircraft_configuration.h"
#include <thread>
#include <chrono>

using namespace ap;
using namespace std::chrono_literals;

class FEPInterventionLogicTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfiguration();
        intervention_logic_ = std::make_unique<FEPInterventionLogic>(config_);
        ASSERT_EQ(StatusCode::OK, intervention_logic_->initialize());
    }

    AircraftConfiguration createTestAircraftConfiguration() {
        AircraftConfiguration config;

        // Set test envelope limits
        config.envelope_limits.min_speed_knots = {120.0, 110.0}; // soft, hard
        config.envelope_limits.max_speed_knots = {350.0, 360.0};
        config.envelope_limits.max_aoa_deg = {15.0, 18.0};
        config.envelope_limits.min_aoa_deg = {-5.0, -8.0};
        config.envelope_limits.max_bank_angle_deg = {30.0, 35.0};
        config.envelope_limits.max_pitch_up_deg = {25.0, 30.0};
        config.envelope_limits.max_pitch_down_deg = {-15.0, -20.0};
        config.envelope_limits.max_load_factor_g = {2.5, 3.0};
        config.envelope_limits.min_load_factor_g = {-1.0, -1.5};

        config.envelope_limits.aoa_control_accuracy_deg = 0.5;
        config.envelope_limits.vmo_overspeed_margin_knots = 5.0;

        return config;
    }

    AircraftState createNominalState() {
        AircraftState state;
        state.airspeed = 250.0; // knots
        state.altitude = 10000.0; // feet
        state.angle_of_attack = 5.0; // degrees
        state.attitude.pitch = 5.0;
        state.attitude.roll = 0.0;
        state.nz = 1.0; // 1g
        state.pitch_rate = 0.0;
        state.roll_rate = 0.0;
        return state;
    }

    EnvelopeLimit createLimit(LimitType type, double soft, double hard,
                             double current, bool approaching, bool exceeding) {
        EnvelopeLimit limit;
        limit.type = type;
        limit.soft_limit = soft;
        limit.hard_limit = hard;
        limit.current_value = current;
        limit.approaching = approaching;
        limit.exceeding = exceeding;
        limit.name = "Test Limit";
        return limit;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FEPInterventionLogic> intervention_logic_;
};

// Test 1: Basic initialization
TEST_F(FEPInterventionLogicTest, Initialization) {
    // Verify strategies are initialized for all limit types
    for (const auto& type : {LimitType::MIN_SPEED, LimitType::MAX_SPEED,
                            LimitType::MAX_AOA, LimitType::MIN_AOA,
                            LimitType::MAX_BANK_ANGLE}) {
        auto strategy = intervention_logic_->getStrategy(type);
        EXPECT_EQ(type, strategy.limit_type);
        EXPECT_EQ(InterventionLevel::NONE, strategy.current_level);
        EXPECT_EQ(0.0, strategy.intervention_authority);
    }
}

// Test 2: Graduated intervention levels
TEST_F(FEPInterventionLogicTest, GraduatedInterventionLevels) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Test progressive intervention as limit is approached
    // Approaching soft limit - should trigger advisory
    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                355.0, true, false));

    intervention_logic_->updateStrategies(state, limits);
    auto strategy = intervention_logic_->getStrategy(LimitType::MAX_SPEED);

    // Allow transition time
    std::this_thread::sleep_for(100ms);
    intervention_logic_->updateStrategies(state, limits);

    // Very close to hard limit - should escalate
    limits[0].current_value = 358.0;
    intervention_logic_->updateStrategies(state, limits);

    // Exceeding hard limit - should be full override
    limits[0].current_value = 365.0;
    limits[0].exceeding = true;
    intervention_logic_->updateStrategies(state, limits);

    std::this_thread::sleep_for(600ms); // Wait for transition
    intervention_logic_->updateStrategies(state, limits);

    strategy = intervention_logic_->getStrategy(LimitType::MAX_SPEED);
    EXPECT_EQ(InterventionLevel::FULL_OVERRIDE, strategy.target_level);
}

// Test 3: Multi-axis coordination
TEST_F(FEPInterventionLogicTest, MultiAxisCoordination) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Create conflicting limits (speed vs AoA)
    limits.push_back(createLimit(LimitType::MIN_SPEED, 120.0, 110.0,
                                115.0, true, false)); // Low speed
    limits.push_back(createLimit(LimitType::MAX_AOA, 15.0, 18.0,
                                16.0, true, false)); // High AoA

    intervention_logic_->updateStrategies(state, limits);

    auto coordination = intervention_logic_->getCoordinationStatus();
    EXPECT_EQ(2, coordination.active_limits.size());
    EXPECT_TRUE(coordination.conflict_detected);
    EXPECT_EQ("Prioritize stall protection over speed",
              coordination.conflict_resolution_strategy);
}

// Test 4: Control command modification
TEST_F(FEPInterventionLogicTest, ControlCommandModification) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Overspeed scenario
    state.airspeed = 355.0;
    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                355.0, true, false));

    intervention_logic_->updateStrategies(state, limits);
    std::this_thread::sleep_for(200ms); // Allow transition

    ControlCommands commands;
    commands.elevator = 0.5; // Pilot trying to push nose down
    commands.aileron = 0.0;
    commands.rudder = 0.0;

    auto result = intervention_logic_->applyIntervention(commands, state, limits);

    // FEP should limit or reverse elevator to pitch up
    EXPECT_LT(result.modified.elevator, commands.elevator);
    EXPECT_FALSE(result.limits_enforced.empty());
    EXPECT_GT(result.total_intervention_authority, 0.0);
}

// Test 5: Predictive intervention
TEST_F(FEPInterventionLogicTest, PredictiveIntervention) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Set up predictive scenario - approaching stall
    state.angle_of_attack = 14.0;
    state.aoa_rate_deg_per_sec = 5.0;
    limits.push_back(createLimit(LimitType::MAX_AOA, 15.0, 18.0,
                                14.0, false, false));

    // Enable predictive intervention
    intervention_logic_->setPredictiveIntervention(LimitType::MAX_AOA, true, 3.0);

    ControlCommands commands;
    commands.elevator = -0.3; // Pilot pulling back

    auto result = intervention_logic_->applyIntervention(commands, state, limits);

    // Predictive logic should modify command even though limit not yet reached
    EXPECT_GT(result.modified.elevator, commands.elevator);
}

TEST_F(FEPInterventionLogicTest, PredictiveAoAUsesAngleRateInsteadOfPitchRate) {
    auto state = createNominalState();
    state.angle_of_attack = 14.0;
    state.pitch_rate = 10.0;
    state.aoa_rate_deg_per_sec = -2.0;
    std::vector<EnvelopeLimit> limits;
    limits.push_back(createLimit(LimitType::MAX_AOA, 15.0, 18.0,
                                14.0, false, false));
    ControlCommands commands;
    commands.elevator = -0.3;
    const auto recovering = intervention_logic_->applyIntervention(commands, state, limits);
    EXPECT_DOUBLE_EQ(recovering.modified.elevator, commands.elevator);

    state.pitch_rate = -10.0;
    state.aoa_rate_deg_per_sec = 5.0;
    const auto rising = intervention_logic_->applyIntervention(commands, state, limits);
    EXPECT_GT(rising.modified.elevator, commands.elevator);
}

// Test 6: Timing requirement compliance (DO-178C)
TEST_F(FEPInterventionLogicTest, TimingRequirementCompliance) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Multiple active limits to stress timing
    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                365.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_AOA, 15.0, 18.0,
                                19.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 30.0, 35.0,
                                40.0, true, true));

    intervention_logic_->updateStrategies(state, limits);

    ControlCommands commands;
    commands.elevator = 0.5;
    commands.aileron = 0.5;

    // Perform 100 interventions and check timing
    for (int i = 0; i < 100; i++) {
        auto result = intervention_logic_->applyIntervention(commands, state, limits);

        // Each intervention must complete within 200ms (200000 microseconds)
        EXPECT_LT(result.processing_time.count(), 200000);
    }

    EXPECT_TRUE(intervention_logic_->meetsTimingRequirement());
}

// Test 7: Smooth transitions
TEST_F(FEPInterventionLogicTest, SmoothTransitions) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                355.0, true, false));

    // Set transition time
    intervention_logic_->setInterventionParameters(LimitType::MAX_SPEED,
                                                 0.8, 0.95, 500ms);

    ControlCommands commands;
    commands.elevator = 0.0;

    std::vector<double> elevator_history;

    // Sample intervention over transition period
    for (int i = 0; i < 10; i++) {
        intervention_logic_->updateStrategies(state, limits);
        auto result = intervention_logic_->applyIntervention(commands, state, limits);
        elevator_history.push_back(result.modified.elevator);
        std::this_thread::sleep_for(60ms);
    }

    // Verify smooth transition (no abrupt changes)
    for (size_t i = 1; i < elevator_history.size(); i++) {
        double change = std::abs(elevator_history[i] - elevator_history[i-1]);
        EXPECT_LT(change, 0.1); // Max 0.1 change per step
    }
}

// Test 8: Authority allocation
TEST_F(FEPInterventionLogicTest, AuthorityAllocation) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // Test different intervention levels
    struct TestCase {
        InterventionLevel level;
        double expected_min_authority;
        double expected_max_authority;
    };

    std::vector<TestCase> test_cases = {
        {InterventionLevel::ADVISORY, 0.0, 0.0},
        {InterventionLevel::SOFT_LIMIT, 0.25, 0.35},
        {InterventionLevel::HARD_LIMIT, 0.65, 0.75},
        {InterventionLevel::FULL_OVERRIDE, 0.90, 1.0}
    };

    for (const auto& test : test_cases) {
        // Create scenario for each level
        double speed = 0.0;
        bool approaching = false;
        bool exceeding = false;

        switch (test.level) {
            case InterventionLevel::ADVISORY:
                speed = 352.0;
                approaching = true;
                break;
            case InterventionLevel::SOFT_LIMIT:
                speed = 355.0;
                approaching = true;
                break;
            case InterventionLevel::HARD_LIMIT:
                speed = 358.0;
                approaching = true;
                break;
            case InterventionLevel::FULL_OVERRIDE:
                speed = 365.0;
                exceeding = true;
                break;
            default:
                break;
        }

        limits.clear();
        limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                    speed, approaching, exceeding));

        intervention_logic_->updateStrategies(state, limits);
        std::this_thread::sleep_for(600ms); // Allow full transition

        ControlCommands commands;
        commands.elevator = 0.5;

        auto result = intervention_logic_->applyIntervention(commands, state, limits);

        if (test.level != InterventionLevel::ADVISORY) {
            EXPECT_GE(result.total_intervention_authority, test.expected_min_authority);
            EXPECT_LE(result.total_intervention_authority, test.expected_max_authority);
        }
    }
}

// Test 9: Edge case - simultaneous limits
TEST_F(FEPInterventionLogicTest, SimultaneousLimits) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    // All limits exceeded simultaneously
    state.airspeed = 370.0;
    state.angle_of_attack = 20.0;
    state.attitude.roll = 40.0;
    state.attitude.pitch = 35.0;
    state.nz = 3.5;

    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                370.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_AOA, 15.0, 18.0,
                                20.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_BANK_ANGLE, 30.0, 35.0,
                                40.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_PITCH_UP, 25.0, 30.0,
                                35.0, true, true));
    limits.push_back(createLimit(LimitType::MAX_LOAD_FACTOR, 2.5, 3.0,
                                3.5, true, true));

    intervention_logic_->updateStrategies(state, limits);

    ControlCommands commands;
    commands.elevator = -0.5; // Pilot pulling back
    commands.aileron = 0.5;   // Banking right

    auto result = intervention_logic_->applyIntervention(commands, state, limits);

    // All limits should be enforced
    EXPECT_EQ(5, result.limits_enforced.size());
    EXPECT_EQ(InterventionLevel::FULL_OVERRIDE, result.max_intervention_level);

    // Commands should be significantly modified
    EXPECT_NE(commands.elevator, result.modified.elevator);
    EXPECT_NE(commands.aileron, result.modified.aileron);
}

// Test 10: Statistics tracking
TEST_F(FEPInterventionLogicTest, StatisticsTracking) {
    auto state = createNominalState();
    std::vector<EnvelopeLimit> limits;

    limits.push_back(createLimit(LimitType::MAX_SPEED, 350.0, 360.0,
                                365.0, true, true));

    intervention_logic_->updateStrategies(state, limits);

    ControlCommands commands;
    commands.elevator = 0.5;

    // Perform multiple interventions
    for (int i = 0; i < 50; i++) {
        intervention_logic_->applyIntervention(commands, state, limits);
    }

    auto stats = intervention_logic_->getInterventionStats();
    EXPECT_EQ(0, stats.first); // No timing violations
    EXPECT_EQ(50, stats.second); // 50 interventions
}

TEST_F(FEPInterventionLogicTest, MinimumSpeedCorrectionContinuesAcrossHardLimit) {
    RecordProperty("requirements", "FR-FEP-05 FR-FEP-09");
    auto state = createNominalState();
    intervention_logic_->setPredictiveIntervention(LimitType::MIN_SPEED, false, 0.0);
    intervention_logic_->setInterventionParameters(
        LimitType::MIN_SPEED, 0.0, 0.0, std::chrono::milliseconds(1));

    EnvelopeLimit limit = createLimit(
        LimitType::MIN_SPEED, 205.0, 195.0, 195.5, true, false);
    state.airspeed = limit.current_value;
    std::vector<EnvelopeLimit> limits{limit};
    intervention_logic_->updateStrategies(state, limits);
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
    intervention_logic_->updateStrategies(state, limits);

    ControlCommands commands;
    commands.elevator = -0.5;
    const auto approaching = intervention_logic_->applyIntervention(commands, state, limits);
    EXPECT_GT(approaching.modified.elevator, commands.elevator);

    limit.current_value = 194.5;
    limit.exceeding = true;
    state.airspeed = limit.current_value;
    limits[0] = limit;
    intervention_logic_->updateStrategies(state, limits);
    const auto below_hard_limit = intervention_logic_->applyIntervention(commands, state, limits);
    EXPECT_GT(below_hard_limit.modified.elevator, approaching.modified.elevator);
}

TEST_F(FEPInterventionLogicTest, OverspeedCorrectionContinuesAcrossMachLimit) {
    RecordProperty("requirements", "VR-FEP-04 VR-FEP-05 FR-FEP-09");
    auto state = createNominalState();
    state.altitude = 41000.0;
    state.attitude.pitch = -10.0;
    state.vertical_speed = -4000.0;
    intervention_logic_->setPredictiveIntervention(LimitType::MAX_SPEED, false, 0.0);
    intervention_logic_->setInterventionParameters(
        LimitType::MAX_SPEED, 0.0, 0.0, std::chrono::milliseconds(1));
    ControlCommands request;
    request.valid = true;
    request.elevator = -0.2;
    // Establish the existing FCC command before the speed limiter takes authority.
    state.airspeed = 225.0;
    ASSERT_EQ(intervention_logic_->applyIntervention(request, state, {}).modified.elevator,
              request.elevator);
    std::vector<EnvelopeLimit> limits{
        createLimit(LimitType::MAX_SPEED, 225.5, 230.5, 230.45, true, false)};
    state.airspeed = limits.front().current_value;
    intervention_logic_->updateStrategies(state, limits);
    std::this_thread::sleep_for(3ms);
    intervention_logic_->updateStrategies(state, limits);
    const auto approaching = intervention_logic_->applyIntervention(request, state, limits);
    EXPECT_LT(approaching.modified.elevator, request.elevator);

    limits.front().current_value = state.airspeed = 230.55;
    limits.front().exceeding = true;
    intervention_logic_->updateStrategies(state, limits);
    const auto exceeding = intervention_logic_->applyIntervention(request, state, limits);
    EXPECT_LE(exceeding.modified.elevator, approaching.modified.elevator);
    EXPECT_LT(exceeding.modified.elevator, request.elevator);
}

// Main test runner
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
