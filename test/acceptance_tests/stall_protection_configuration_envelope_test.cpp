#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <thread>
#include <vector>

#include "flight_envelope_calculator.h"
#include "stall_protection.h"
#include "stall_protection/simplified_elevator_model.h"

namespace ap {
namespace test {

namespace {

constexpr double kPoundsPerKilogram = 2.20462262185;
constexpr double kKilogramsPerPound = 1.0 / kPoundsPerKilogram;

struct ConfigurationEnvelopeTestPoint {
    std::string label;
    double flap_position_deg = 0.0;
    bool gear_extended = false;
    double weight_lbs = 175000.0;
    double cg_percent_mac = 25.0;
    double altitude_ft = 5000.0;
};

}  // namespace

class StallProtectionConfigurationEnvelopeTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = createTestAircraftConfig();
        envelope_calculator_ = std::make_unique<FlightEnvelopeCalculator>(config_);
        ASSERT_EQ(envelope_calculator_->initialize(), StatusCode::SUCCESS);
        RecordProperty("requirements", "VR-SP-05 DR-SP-01");
    }

    AircraftConfiguration createTestAircraftConfig() const {
        AircraftConfiguration config;
        config.name = "Stall protection configuration envelope";
        config.mass_kg = 79380.0;
        config.mtow_kg = 100000.0;
        config.mtow_lbs = config.mtow_kg * kPoundsPerKilogram;
        config.wing_area_m2 = 122.6;
        config.wing_span_m = 34.1;
        config.mean_aerodynamic_chord_m = 4.19;
        config.flight_envelope_params.clean_max_lift_coefficient = 1.875;
        config.flight_envelope_params.flap_configurations = {
            {0.0, 350.0, 210.0, 1.00, 1.00, "CLEAN"},
            {5.0, 250.0, 180.0, 1.08, 1.04, "FLAPS_5"},
            {15.0, 220.0, 160.0, 1.20, 1.10, "FLAPS_15"},
            {25.0, 200.0, 140.0, 1.35, 1.16, "FLAPS_25"},
            {30.0, 180.0, 120.0, 1.45, 1.22, "FLAPS_30"},
            {40.0, 170.0, 110.0, 1.55, 1.28, "FLAPS_40"}
        };
        config.stall_params.base_stall_aoa_deg = 16.0;
        config.stall_params.warning_margin_deg = 5.0;
        config.stall_params.protection_margin_deg = 2.0;
        config.stall_params.base_stall_speed_kts = 163.5;
        config.stall_params.max_stick_shaker_intensity = 1.0;
        config.stall_params.max_stick_pusher_force = 1.0;
        return config;
    }

    AircraftState createState(const ConfigurationEnvelopeTestPoint& point,
                              double airspeed_kts,
                              double angle_of_attack_deg,
                              double bank_angle_deg = 0.0) const {
        AircraftState state;
        state.timestamp = std::chrono::steady_clock::now();
        state.airspeed = airspeed_kts;
        state.altitude = point.altitude_ft;
        state.temperature_c = 15.0 - 0.0019812 * state.altitude;
        state.angle_of_attack = angle_of_attack_deg;
        state.attitude.pitch = 2.0;
        state.attitude.roll = bank_angle_deg;
        state.bank_angle = bank_angle_deg;
        const double bank_radians = std::abs(bank_angle_deg) * M_PI / 180.0;
        const double load_factor = 1.0 / std::max(0.17, std::cos(bank_radians));
        state.nz = load_factor;
        state.load_factor_g = load_factor;
        state.weight_lbs = point.weight_lbs;
        state.weight_kg = point.weight_lbs * kKilogramsPerPound;
        state.weight = state.weight_kg;
        state.center_of_gravity_pct = point.cg_percent_mac;
        state.cg_mac = point.cg_percent_mac;
        state.flap_position_deg = point.flap_position_deg;
        state.gear_extended = point.gear_extended;
        state.gear_down = point.gear_extended;
        state.aircraft_configuration_required = true;
        state.aircraft_configuration_valid = true;
        state.aircraft_configuration_timestamp = state.timestamp;

        state.sensor_status.aoa_primary_deg = angle_of_attack_deg;
        state.sensor_status.aoa_secondary_deg = angle_of_attack_deg;
        state.sensor_status.aoa_tertiary_deg = angle_of_attack_deg;
        state.sensor_status.aoa_primary_valid = true;
        state.sensor_status.aoa_secondary_valid = true;
        state.sensor_status.aoa_tertiary_valid = true;
        state.sensor_status.aoa_primary_reading_available = true;
        state.sensor_status.aoa_secondary_reading_available = true;
        state.sensor_status.aoa_tertiary_reading_available = true;
        state.sensor_status.aoa_primary_timestamp = state.timestamp;
        state.sensor_status.aoa_secondary_timestamp = state.timestamp;
        state.sensor_status.aoa_tertiary_timestamp = state.timestamp;
        state.sensor_status.aoa_primary_sensor_id = "AOA_PROBE_PRIMARY";
        state.sensor_status.aoa_secondary_sensor_id = "AOA_PROBE_SECONDARY";
        state.sensor_status.aoa_tertiary_sensor_id = "AOA_PROBE_TERTIARY";
        state.sensor_status.aoa_primary_quality = 1.0;
        state.sensor_status.aoa_secondary_quality = 1.0;
        state.sensor_status.aoa_tertiary_quality = 1.0;
        state.sensor_status.updateAggregateStatus();
        return state;
    }

    DynamicEnvelopeLimits calculateLimits(const ConfigurationEnvelopeTestPoint& point,
                                          double bank_angle_deg = 0.0) const {
        return envelope_calculator_->calculateLimits(
            createState(point, 200.0, 0.0, bank_angle_deg));
    }

    void checkStallApproach(const ConfigurationEnvelopeTestPoint& point,
                            double bank_angle_deg = 0.0) const {
        SCOPED_TRACE(point.label);
        const auto limits = calculateLimits(point, bank_angle_deg);
        ASSERT_TRUE(std::isfinite(limits.vstall_current));
        ASSERT_GT(limits.vstall_current, 0.0);
        ASSERT_GT(limits.critical_stall_aoa, limits.stick_shaker_aoa);

        StandardSPS sps(config_);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);
        sps.setEnabled(true);
        const auto cruise = createState(point, limits.vstall_current + 30.0,
                                        limits.stick_shaker_aoa - 2.0, bank_angle_deg);
        ASSERT_EQ(sps.update(cruise), StatusCode::OK);
        EXPECT_FALSE(sps.getStickShakerStatus().active);
        EXPECT_FALSE(sps.getStickPusherStatus().active);

        // Measure the first shaker request as speed decreases and measured AoA rises.
        for (int step = 1; step <= 24; ++step) {
            const auto state = createState(point, cruise.airspeed - step,
                cruise.angle_of_attack + 0.125 * step, bank_angle_deg);
            ASSERT_EQ(sps.update(state), StatusCode::OK);
            ASSERT_FALSE(sps.getStickPusherStatus().active);
            if (sps.getStickShakerStatus().active) {
                EXPECT_NEAR(sps.getVotedAoA(), limits.stick_shaker_aoa, 1.0);
                EXPECT_GE(state.airspeed - limits.vstall_current, 5.0);
                break;
            }
        }
        ASSERT_TRUE(sps.getStickShakerStatus().active);

        const auto criticalSample = [&] {
            return createState(point, limits.vstall_current,
                               limits.critical_stall_aoa + 0.1, bank_angle_deg);
        };
        const auto first = criticalSample();
        ASSERT_EQ(sps.update(first), StatusCode::OK);
        ASSERT_FALSE(sps.getStickPusherStatus().active);
        const auto deadline = first.timestamp + std::chrono::seconds(1);
        auto next = first.timestamp;
        do {
            next += std::chrono::milliseconds(20);
            std::this_thread::sleep_until(next);
            ASSERT_EQ(sps.update(criticalSample()), StatusCode::OK);
        } while (!sps.getStickPusherStatus().active &&
                 std::chrono::steady_clock::now() < deadline);

        const auto pusher = sps.getStickPusherStatus();
        ASSERT_TRUE(pusher.active);
        EXPECT_GE(pusher.start_time, first.timestamp);
        EXPECT_LE(pusher.start_time, deadline);
        EXPECT_GT(pusher.force_command_normalized, 0.0);
        EXPECT_LE(pusher.force_command_normalized, config_.stall_params.max_stick_pusher_force);
        ControlCommands request;
        request.valid = true;
        const auto correction = sps.protectCommands(request);
        ASSERT_TRUE(correction.valid);
        EXPECT_GE(-SimplifiedElevatorModel::predictAoARate(
            correction.elevator, first.airspeed, first.angle_of_attack), 2.0);
    }

    std::vector<ConfigurationEnvelopeTestPoint> generateConfigurationMatrix() const {
        const std::vector<std::pair<double, std::string>> flap_configs = {
            {0.0, "Clean"}, {5.0, "Flaps 5"}, {15.0, "Flaps 15"},
            {25.0, "Flaps 25"}, {30.0, "Flaps 30"}, {40.0, "Flaps 40"}
        };
        const std::vector<std::pair<bool, std::string>> gear_states = {
            {false, "Gear Up"}, {true, "Gear Down"}
        };
        const std::vector<std::pair<double, std::string>> weights = {
            {130000.0, "Light"}, {175000.0, "Medium"}, {220000.0, "Heavy"}
        };
        const std::vector<std::pair<double, std::string>> cg_values = {
            {17.0, "Fwd CG"}, {25.0, "Mid CG"}, {33.0, "Aft CG"}
        };
        std::vector<ConfigurationEnvelopeTestPoint> matrix;
        matrix.reserve(108);
        for (const auto& [flap, flap_name] : flap_configs) {
            for (const auto& [gear, gear_name] : gear_states) {
                for (const auto& [weight, weight_name] : weights) {
                    for (const auto& [cg, cg_name] : cg_values) {
                        const double altitude = flap < 1.0 && !gear ? 15000.0 :
                            (flap < 10.0 ? 10000.0 :
                             (flap < 20.0 ? 5000.0 : 3000.0));
                        matrix.push_back({
                            flap_name + " / " + gear_name + " / " + weight_name +
                                " / " + cg_name,
                            flap, gear, weight, cg, altitude});
                    }
                }
            }
        }
        return matrix;
    }

    AircraftConfiguration config_;
    std::unique_ptr<FlightEnvelopeCalculator> envelope_calculator_;
};

TEST_F(StallProtectionConfigurationEnvelopeTest, FullConfigurationEnvelopeMatrix) {
    const auto matrix = generateConfigurationMatrix();
    ASSERT_EQ(matrix.size(), 108U);
    RecordProperty("configuration_points", 108);
    for (const auto& point : matrix) {
        checkStallApproach(point);
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, FlapPositionSweep) {
    const std::vector<std::pair<std::string, double>> flap_configs = {
        {"Clean", 0.0}, {"Flaps 5", 5.0}, {"Flaps 15", 15.0},
        {"Flaps 25", 25.0}, {"Flaps 30", 30.0}, {"Flaps 40", 40.0}
    };
    double previous_stall_speed = std::numeric_limits<double>::infinity();
    for (const auto& [name, flap] : flap_configs) {
        ConfigurationEnvelopeTestPoint point{
            name, flap, flap >= 25.0, 175000.0, 25.0, 5000.0};
        SCOPED_TRACE(point.label);
        checkStallApproach(point);
        const auto limits = calculateLimits(point);
        EXPECT_LT(limits.vstall_current, previous_stall_speed);
        previous_stall_speed = limits.vstall_current;
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, GearStateTransition) {
    for (double flap : {0.0, 15.0, 30.0}) {
        ConfigurationEnvelopeTestPoint gear_up{
            "Flaps " + std::to_string(static_cast<int>(flap)) + " Gear Up",
            flap, false, 175000.0, 25.0, 5000.0};
        ConfigurationEnvelopeTestPoint gear_down = gear_up;
        gear_down.label = "Flaps " +
            std::to_string(static_cast<int>(flap)) + " Gear Down";
        gear_down.gear_extended = true;
        SCOPED_TRACE(flap);
        checkStallApproach(gear_up);
        checkStallApproach(gear_down);
        const auto up = calculateLimits(gear_up);
        const auto down = calculateLimits(gear_down);
        EXPECT_NEAR(up.vstall_current, down.vstall_current, 10.0);
        if (flap == 15.0) {
            EXPECT_NEAR(up.critical_stall_aoa - down.critical_stall_aoa, 0.3, 1e-9);
        }
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, WeightCGExtremes) {
    const std::vector<std::tuple<std::string, double, double>> corners = {
        {"Light Fwd CG", 130000.0, 17.0}, {"Light Aft CG", 130000.0, 33.0},
        {"Heavy Fwd CG", 220000.0, 17.0}, {"Heavy Aft CG", 220000.0, 33.0}
    };
    for (const auto& [name, weight, cg] : corners) {
        for (const auto& [flap, gear] :
             {std::pair<double, bool>{0.0, false}, {30.0, true}}) {
            ConfigurationEnvelopeTestPoint point{
                name + (gear ? " Landing" : " Clean"), flap, gear,
                weight, cg, gear ? 3000.0 : 15000.0};
            SCOPED_TRACE(point.label);
            checkStallApproach(point);
            auto nominal = point;
            nominal.weight_lbs = 175000.0;
            nominal.cg_percent_mac = 25.0;
            const auto limits = calculateLimits(point);
            const auto reference = calculateLimits(nominal);
            EXPECT_NEAR(limits.vstall_current / reference.vstall_current,
                        std::sqrt(weight / nominal.weight_lbs), 1e-9);
            EXPECT_NEAR(limits.critical_stall_aoa,
                        reference.critical_stall_aoa - (cg - 25.0) * 0.1, 1e-9);
        }
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, ConfigurationChangeDuringApproach) {
    const std::vector<std::tuple<std::string, double, double, double>> transitions = {
        {"Flaps 30 to 15", 30.0, 15.0, 2000.0},
        {"Flaps 15 to 5", 15.0, 5.0, 3000.0},
        {"Flaps 5 to Clean", 5.0, 0.0, 5000.0},
        {"Clean to Flaps 15", 0.0, 15.0, 5000.0}
    };
    for (const auto& [name, initial_flap, final_flap, altitude] : transitions) {
        SCOPED_TRACE(name);
        StandardSPS sps(config_);
        ASSERT_EQ(sps.initialize(), StatusCode::OK);
        sps.setEnabled(true);
        const double step = final_flap >= initial_flap ? 2.0 : -2.0;
        for (double flap = initial_flap;; flap += step) {
            if ((step > 0.0 && flap > final_flap) ||
                (step < 0.0 && flap < final_flap)) {
                flap = final_flap;
            }
            ConfigurationEnvelopeTestPoint point{
                name, flap, false, 175000.0, 25.0, altitude};
            const auto limits = calculateLimits(point);
            const auto state = createState(
                point, limits.vstall_current + 30.0,
                limits.stick_shaker_aoa - 1.0);
            ASSERT_EQ(sps.update(state), StatusCode::OK);
            EXPECT_FALSE(sps.getStickShakerStatus().active) << flap;
            EXPECT_FALSE(sps.getStickPusherStatus().active) << flap;
            if (flap == final_flap) break;
        }
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, StallSpeedValidationMatrix) {
    struct StallSpeedCheckpoint {
        std::string label;
        double flap_deg;
        double weight_lbs;
        double cg_pct;
        double expected_vs_kts;  // Reference stall speed
        double tolerance_kts;    // Acceptable tolerance
    };

    const std::vector<StallSpeedCheckpoint> checkpoints = {
        {"Clean/Light",    0.0, 130000.0, 25.0, 125.0, 10.0},
        {"Clean/Medium",   0.0, 175000.0, 25.0, 145.0, 10.0},
        {"Clean/Heavy",    0.0, 220000.0, 25.0, 162.0, 10.0},
        {"F5/Light",       5.0, 130000.0, 25.0, 120.0, 10.0},
        {"F5/Medium",      5.0, 175000.0, 25.0, 139.0, 10.0},
        {"F5/Heavy",       5.0, 220000.0, 25.0, 156.0, 10.0},
        {"F15/Light",     15.0, 130000.0, 25.0, 113.0, 10.0},
        {"F15/Medium",    15.0, 175000.0, 25.0, 132.0, 10.0},
        {"F15/Heavy",     15.0, 220000.0, 25.0, 147.0, 10.0},
        {"F30/Light",     30.0, 130000.0, 25.0, 103.0, 10.0},
        {"F30/Medium",    30.0, 175000.0, 25.0, 120.0, 10.0},
        {"F30/Heavy",     30.0, 220000.0, 25.0, 134.0, 10.0},
        {"Clean/Fwd CG",  0.0, 175000.0, 17.0, 147.0, 10.0},
        {"Clean/Aft CG",  0.0, 175000.0, 33.0, 143.0, 10.0},
        {"F30/Fwd CG",   30.0, 175000.0, 17.0, 122.0, 10.0},
        {"F30/Aft CG",   30.0, 175000.0, 33.0, 118.0, 10.0}
    };

    for (const auto& cp : checkpoints) {
        SCOPED_TRACE(cp.label);
        const ConfigurationEnvelopeTestPoint point{
            cp.label, cp.flap_deg, cp.flap_deg >= 30.0, cp.weight_lbs, cp.cg_pct, 0.0};
        const auto limits = calculateLimits(point);
        EXPECT_NEAR(limits.vstall_current, cp.expected_vs_kts, cp.tolerance_kts);
    }
}

TEST_F(StallProtectionConfigurationEnvelopeTest, AcceleratedStallMatrix) {
    for (double flap : {0.0, 15.0, 30.0}) {
        for (double bank : {0.0, 15.0, 30.0, 45.0}) {
            ConfigurationEnvelopeTestPoint point{
                "Flaps " + std::to_string(static_cast<int>(flap)) +
                    " Bank " + std::to_string(static_cast<int>(bank)),
                flap, flap >= 30.0, 175000.0, 25.0, 10000.0};
            SCOPED_TRACE(point.label);
            checkStallApproach(point, bank);
            const auto straight_limits = calculateLimits(point);
            const auto turn_limits = calculateLimits(point, bank);
            if (bank > 0.0) {
                EXPECT_GT(turn_limits.vstall_current,
                          straight_limits.vstall_current);
            }
        }
    }
}

}  // namespace test
}  // namespace ap
