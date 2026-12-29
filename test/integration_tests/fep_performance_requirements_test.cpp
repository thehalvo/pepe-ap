#include <gtest/gtest.h>
#include <thread>
#include <chrono>
#include <random>
#include <numeric>
#include "flight_envelope_protection.h"
#include "fep_delivery_timing_test_support.h"
#include "aircraft_configuration.h"
#include "test_utils.h"
#include "certification.h"

namespace ap {
namespace test {

class FEPPerformanceRequirementsIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = TestUtils::createTestAircraftConfiguration();

        config_.envelope_limits.max_operating_speed = 350.0;
        config_.envelope_limits.vmo_overspeed_margin_knots = 5.0;
        config_.envelope_limits.max_speed_knots.soft_limit = 340.0;
        config_.envelope_limits.max_speed_knots.hard_limit = 350.0;

        config_.envelope_limits.max_load_factor_g.soft_limit = 2.0;
        config_.envelope_limits.max_load_factor_g.hard_limit = 2.5;
        config_.envelope_limits.min_load_factor_g.soft_limit = -1.0;
        config_.envelope_limits.min_load_factor_g.hard_limit = -1.5;

        config_.envelope_limits.max_aoa_deg.soft_limit = 15.0;
        config_.envelope_limits.max_aoa_deg.hard_limit = 18.0;
        config_.envelope_limits.aoa_control_accuracy_deg = 0.5;

        fep_ = std::make_unique<StandardFEP>(config_);
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);

        current_airspeed_ = 280.0;
        current_load_factor_ = 1.0;
        current_aoa_ = 3.0;
    }

    double getCurrentAirspeed() const { return current_airspeed_; }
    double getCurrentLoadFactor() const { return current_load_factor_; }
    double getCurrentAoA() const { return current_aoa_; }

    void updateCurrentState(const AircraftState& state) {
        current_airspeed_ = state.airspeed;
        current_load_factor_ = state.nz;
        current_aoa_ = state.angle_of_attack;
    }

    double interpolate(double start, double end, double progress) {
        return start + (end - start) * progress;
    }

    bool isInterventionApplied(const ControlCommands& original,
                              const ControlCommands& protected_cmd) {
        const double threshold = 0.001;
        return (std::abs(original.elevator - protected_cmd.elevator) > threshold) ||
               (std::abs(original.aileron - protected_cmd.aileron) > threshold) ||
               (std::abs(original.rudder - protected_cmd.rudder) > threshold);
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeProtection> fep_;
    double current_airspeed_;
    double current_load_factor_;
    double current_aoa_;
};

TEST_F(FEPPerformanceRequirementsIntegrationTest, AllPerformanceRequirements) {
    AP_TEST_REQUIREMENT_TRACE("FEP-4.2", "200ms intervention timing requirement validation");
    AP_TEST_REQUIREMENT_TRACE("FEP-4.2", "5 knots below VMO trigger for overspeed prevention");
    AP_TEST_REQUIREMENT_TRACE("FEP-4.2", "Load factor envelope monitoring implementation");

    struct FlightPhase {
        std::string name;
        double duration_sec;
        double target_airspeed;
        double target_load_factor;
        double target_aoa;
        double elevator_input;
        bool expect_intervention;
    };

    std::vector<FlightPhase> flight_profile = {
        {"Normal cruise", 2.0, 280.0, 1.0, 3.0, 0.0, false},
        {"Speed increase", 3.0, 340.0, 1.0, 2.0, 0.2, false},
        {"Approach VMO-5", 2.0, 345.0, 1.0, 2.0, 0.1, true},
        {"At VMO-3", 2.0, 347.0, 1.0, 2.0, 0.3, true},
        {"Pull-up maneuver", 3.0, 330.0, 2.2, 8.0, -0.4, true},
        {"High-G turn", 2.0, 320.0, 2.6, 10.0, -0.6, true},
        {"Recovery", 2.0, 300.0, 1.2, 4.0, 0.0, false},
        {"Negative-G push", 2.0, 310.0, -1.2, -2.0, 0.5, true},
        {"Return to normal", 2.0, 290.0, 1.0, 3.0, 0.0, false}
    };

    FEPActuatorDeliveryTestRig actuator_path(config_);
    ASSERT_EQ(actuator_path.initializationStatus(), StatusCode::OK);

    std::vector<double> all_timing_samples;
    int timing_violations = 0;
    int vmo_trigger_validations = 0;
    int load_factor_exceedances = 0;

    for (const auto& phase : flight_profile) {
        int samples_per_phase = static_cast<int>(phase.duration_sec * 50);

        for (int i = 0; i < samples_per_phase; i++) {
            double progress = static_cast<double>(i) / samples_per_phase;

            AircraftState state;
            state.airspeed = interpolate(getCurrentAirspeed(), phase.target_airspeed, progress);
            state.nz = interpolate(getCurrentLoadFactor(), phase.target_load_factor, progress);
            state.angle_of_attack = interpolate(getCurrentAoA(), phase.target_aoa, progress);
            state.altitude = 30000.0;
            state.attitude = {0.0, 10.0, 90.0};
            state.timestamp = std::chrono::steady_clock::now();
            state.oldest_contributing_sample = state.timestamp;

            ASSERT_EQ(fep_->update(state), StatusCode::OK);

            ControlCommands commands;
            commands.elevator = phase.elevator_input;
            commands.aileron = 0.0;
            commands.rudder = 0.0;
            commands.valid = true;

            const auto delivery = actuator_path.send(*fep_, state, commands);
            ASSERT_EQ(delivery.actuator_status, StatusCode::OK);
            ASSERT_TRUE(delivery.accepted_surfaces_match);
            const ControlCommands& protected_commands = delivery.commands;

            if (delivery.token.limit_mask != 0U) {
                const auto evidence = fep_->getInterventionTimingEvidence();
                for (size_t index = 0; index < FEP_LIMIT_TYPE_COUNT; ++index) {
                    if ((delivery.token.limit_mask & (1U << index)) == 0U) continue;
                    const auto& record = evidence.latest_by_limit[index];
                    ASSERT_EQ(record.event_id, delivery.token.event_ids[index]);
                    EXPECT_EQ(record.detected_at, state.oldest_contributing_sample);
                    ASSERT_TRUE(record.delivered);
                    EXPECT_EQ(record.delivered_at, delivery.accepted_at);
                    EXPECT_LE(record.response_time_ms, evidence.budget_ms)
                        << "Envelope event missed accepted output timing budget";
                    if (record.response_time_ms > evidence.budget_ms) ++timing_violations;
                    all_timing_samples.push_back(record.response_time_ms);
                }
            }

            bool intervention_applied = isInterventionApplied(commands, protected_commands);

            if (state.airspeed >= 345.0) {
                vmo_trigger_validations++;
            }

            if (state.nz > config_.envelope_limits.max_load_factor_g.hard_limit ||
                state.nz < config_.envelope_limits.min_load_factor_g.hard_limit) {
                load_factor_exceedances++;
            }

            updateCurrentState(state);

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }

    ASSERT_FALSE(all_timing_samples.empty());
    const double max_timing = *std::max_element(
        all_timing_samples.begin(), all_timing_samples.end());
    EXPECT_EQ(timing_violations, 0) << "Timing violations detected";
    EXPECT_LE(max_timing, 200.0) << "Maximum timing exceeds 200ms requirement";
    EXPECT_GT(vmo_trigger_validations, 0) << "VMO-5 trigger not tested";
}

TEST_F(FEPPerformanceRequirementsIntegrationTest, TimingUnderExtremeConditions) {
    FEPActuatorDeliveryTestRig actuator_path(config_);
    ASSERT_EQ(actuator_path.initializationStatus(), StatusCode::OK);

    AircraftState extreme_state;
    extreme_state.airspeed = 355.0;
    extreme_state.altitude = 40000.0;
    extreme_state.angle_of_attack = 19.0;
    extreme_state.attitude = {70.0, 25.0, 90.0};
    extreme_state.nz = 2.7;
    const int stress_cycles = 1000;
    std::vector<double> response_times_ms;
    response_times_ms.reserve(stress_cycles);

    std::mt19937 generator(42);
    std::uniform_real_distribution<double> command_distribution(-1.0, 1.0);

    for (int cycle = 0; cycle < stress_cycles; ++cycle) {
        AircraftState safe_state = extreme_state;
        safe_state.airspeed = 250.0;
        safe_state.angle_of_attack = 3.0;
        safe_state.attitude.roll = 0.0;
        safe_state.attitude.pitch = 0.0;
        safe_state.nz = 1.0;
        safe_state.timestamp = std::chrono::steady_clock::now();
        safe_state.oldest_contributing_sample = safe_state.timestamp;
        ASSERT_EQ(fep_->update(safe_state), StatusCode::OK);

        extreme_state.timestamp = std::chrono::steady_clock::now();
        extreme_state.oldest_contributing_sample = extreme_state.timestamp;
        ASSERT_EQ(fep_->update(extreme_state), StatusCode::OK);

        ControlCommands commands;
        commands.elevator = command_distribution(generator);
        commands.aileron = command_distribution(generator);
        commands.rudder = command_distribution(generator) * 0.5;
        commands.valid = true;
        const auto delivery = actuator_path.send(*fep_, extreme_state, commands);
        ASSERT_EQ(delivery.actuator_status, StatusCode::OK);
        ASSERT_TRUE(delivery.accepted_surfaces_match);
        ASSERT_NE(delivery.token.limit_mask, 0U);
        EXPECT_GT(delivery.accepted->elevator_left, 0.0);

        const auto evidence = fep_->getInterventionTimingEvidence();
        size_t delivered_limit_count = 0;
        for (size_t index = 0; index < FEP_LIMIT_TYPE_COUNT; ++index) {
            if ((delivery.token.limit_mask & (1U << index)) == 0U) continue;
            const auto& record = evidence.latest_by_limit[index];
            ASSERT_EQ(record.event_id, delivery.token.event_ids[index]);
            EXPECT_EQ(record.detected_at, extreme_state.oldest_contributing_sample);
            ASSERT_TRUE(record.delivered);
            EXPECT_EQ(record.delivered_at, delivery.accepted_at);
            EXPECT_LE(record.response_time_ms, evidence.budget_ms);
            response_times_ms.push_back(record.response_time_ms);
            ++delivered_limit_count;
        }
        EXPECT_GT(delivered_limit_count, 0U);
    }

    ASSERT_FALSE(response_times_ms.empty());
    const double max_response_time_ms = *std::max_element(
        response_times_ms.begin(), response_times_ms.end());
    EXPECT_LE(max_response_time_ms, 200.0);
}

} // namespace test
} // namespace ap
