#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <array>
#include <algorithm>
#include "control_surface_mixer.h"
#include "flight_control_computer.h"
#include "performance_metrics.h"
#include "timing_validation.h"
#include "../../fcc_memory_protection_test_support.h"
#include <thread>
#include <chrono>
#include <vector>
#include <numeric>
#include <cmath>
#include <limits>
#include <optional>
#include <fstream>
#include <iterator>

#if defined(__APPLE__)
#include <pthread.h>
#include <sys/qos.h>
#endif

using namespace ap;
using namespace testing;
using namespace std::chrono;

/**
 * @brief FCC Performance Validation Test Suite
 * 
 * This test suite validates the specific performance requirements for the
 * Flight Control Computer (FCC) as per DO-178C certification criteria:
 * 
 * 1. Altitude hold accuracy: ±50 ft requirement
 * 2. Heading hold accuracy: ±2° requirement  
 * 3. CPU utilization: 70% max requirement
 * 
 * These tests provide acceptance criteria validation for FCC performance.
 */
class FCCPerformanceValidationTest : public Test {
protected:
    void SetUp() override {
        RecordProperty("requirements", "VR-FCC-01 PR-FCC-01 PR-FCC-02 PR-FCC-03 PR-FCC-04 PR-FCC-05");
        // Initialize timing validation
        TimingValidation::initializeFCCRequirements(TimingValidation::getInstance());
        FCCTimingValidation::initialize();
        
        // Initialize performance metrics
        PerformanceMetricsManager::getInstance().initialize();

        ASSERT_NO_FATAL_FAILURE(recreateFCC());

        // Initialize nominal sensor data
        nominal_sensor_data_.state.altitude = 10000.0;  // 10,000 ft
        nominal_sensor_data_.altitude_ft = nominal_sensor_data_.state.altitude;
        nominal_sensor_data_.state.airspeed = 200.0;    // 200 knots
        nominal_sensor_data_.airspeed_knots = nominal_sensor_data_.state.airspeed;
        nominal_sensor_data_.state.heading = 90.0;      // 90 degrees
        nominal_sensor_data_.state.track = 90.0;
        nominal_sensor_data_.state.attitude.pitch = 2.5;         // 2.5 degrees
        nominal_sensor_data_.state.attitude.roll = 0.0;
        nominal_sensor_data_.state.attitude.yaw = nominal_sensor_data_.state.heading;
        nominal_sensor_data_.state.angle_of_attack = 3.0;
        nominal_sensor_data_.aoa_deg = nominal_sensor_data_.state.angle_of_attack;
        nominal_sensor_data_.state.vertical_speed = 0.0;
        nominal_sensor_data_.state.ground_speed = 200.0;
        nominal_sensor_data_.state.velocity_x = 200.0 * 0.514444;
        nominal_sensor_data_.state.velocity_y = 0.0;
        nominal_sensor_data_.state.velocity_z = 0.0;
        nominal_sensor_data_.state.flight_phase = FlightPhase::CRUISE;
        nominal_sensor_data_.gps_latitude_deg = 37.7749;
        nominal_sensor_data_.gps_longitude_deg = -122.4194;
        nominal_sensor_data_.state.position.latitude = nominal_sensor_data_.gps_latitude_deg;
        nominal_sensor_data_.state.position.longitude = nominal_sensor_data_.gps_longitude_deg;
        nominal_sensor_data_.state.position.altitude = nominal_sensor_data_.state.altitude;
        nominal_sensor_data_.attitude = nominal_sensor_data_.state.attitude;
        nominal_sensor_data_.state.pitch_rate = 0.0;
        nominal_sensor_data_.state.roll_rate = 0.0;
        nominal_sensor_data_.state.yaw_rate = 0.0;
        nominal_sensor_data_.state.nx = 0.0;
        nominal_sensor_data_.state.ny = 0.0;
        nominal_sensor_data_.state.nz = 1.0;
        nominal_sensor_data_.state.load_factor_g = 1.0;
        nominal_sensor_data_.timestamp = steady_clock::now();
        nominal_sensor_data_.state.timestamp = nominal_sensor_data_.timestamp;
        nominal_sensor_data_.airspeed_valid = true;
        nominal_sensor_data_.altitude_valid = true;
        nominal_sensor_data_.attitude_valid = true;
        nominal_sensor_data_.aoa_valid = true;
        nominal_sensor_data_.rates_valid = true;
        nominal_sensor_data_.gps_valid = true;
        nominal_sensor_data_.inertial_velocity_valid = true;
        
        // Initialize test results storage
        altitude_errors_.clear();
        heading_errors_.clear();
        cpu_utilization_samples_.clear();
    }

    void recreateFCC() {
        fcc_ = std::make_unique<FlightControlComputer>(50.0);
        ASSERT_TRUE(test::connectSimulationMemoryProtection(*fcc_));
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);

        AircraftConfiguration config;
        config.max_speed = 250.0;
        config.min_speed = 65.0;
        ASSERT_EQ(fcc_->setAircraftConfiguration(config), StatusCode::OK);
    }
    
    void TearDown() override {
        if (fcc_) {
            fcc_->stop();
        }
    }
    
    bool resetPerformancePlant() {
        // The reference plant uses feet, feet per minute, knots, and degrees.
        const double altitude_ft = nominal_sensor_data_.state.altitude;
        const double airspeed_knots = nominal_sensor_data_.state.airspeed;
        const double heading_deg = nominal_sensor_data_.state.attitude.yaw;
        const double pitch_deg = nominal_sensor_data_.state.attitude.pitch;
        const double roll_deg = nominal_sensor_data_.state.attitude.roll;
        if (!std::isfinite(altitude_ft) || altitude_ft <= 0.0 ||
            !std::isfinite(airspeed_knots) || airspeed_knots <= 0.0 ||
            !std::isfinite(heading_deg) || !std::isfinite(pitch_deg) ||
            !std::isfinite(roll_deg) ||
            !std::isfinite(nominal_sensor_data_.state.vertical_speed) ||
            !std::isfinite(nominal_sensor_data_.state.angle_of_attack)) {
            return false;
        }
        plant_altitude_ft_ = altitude_ft;
        plant_airspeed_knots_ = airspeed_knots;
        plant_heading_deg_ = wrapPlantHeading(heading_deg);
        plant_pitch_deg_ = pitch_deg;
        plant_trim_pitch_deg_ = pitch_deg;
        plant_roll_deg_ = roll_deg;
        plant_vertical_speed_fpm_ = nominal_sensor_data_.state.vertical_speed;
        plant_pitch_rate_dps_ = nominal_sensor_data_.state.pitch_rate;
        plant_roll_rate_dps_ = nominal_sensor_data_.state.roll_rate;
        plant_yaw_rate_dps_ = nominal_sensor_data_.state.yaw_rate;
        plant_angle_of_attack_deg_ = nominal_sensor_data_.state.angle_of_attack;
        plant_angle_of_attack_trim_offset_deg_ = plant_angle_of_attack_deg_ -
            pitch_deg + plantFlightPathAngleDeg(plant_vertical_speed_fpm_, airspeed_knots);
        plant_vertical_acceleration_g_ = 0.0;
        plant_vertical_disturbance_g_ = 0.0;
        plant_roll_disturbance_accel_dps2_ = 0.0;
        plant_yaw_disturbance_accel_dps2_ = 0.0;
        return true;
    }

    static double wrapPlantHeading(double heading_deg) {
        const double wrapped = std::fmod(heading_deg, 360.0);
        return wrapped < 0.0 ? wrapped + 360.0 : wrapped;
    }

    static double plantFlightPathAngleDeg(double vertical_speed_fpm, double airspeed_knots) {
        constexpr double feet_per_minute_per_knot = 101.268591;
        constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
        const double vertical_speed_knots = vertical_speed_fpm / feet_per_minute_per_knot;
        return std::atan2(vertical_speed_knots, airspeed_knots) * radians_to_degrees;
    }

    double plantMeasuredYawRateDps() const {
        constexpr double gravity_mps2 = 9.80665;
        constexpr double degrees_to_radians = 3.14159265358979323846 / 180.0;
        constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
        constexpr double meters_per_second_per_knot = 0.514444;
        const double speed_mps = plant_airspeed_knots_ * meters_per_second_per_knot;
        const double bank_turn_rate_dps = gravity_mps2 / speed_mps *
            std::tan(plant_roll_deg_ * degrees_to_radians) * radians_to_degrees;
        return plant_yaw_rate_dps_ + bank_turn_rate_dps;
    }

    AircraftState plantAircraftState() const {
        AircraftState state = nominal_sensor_data_.state;
        state.altitude = plant_altitude_ft_;
        state.airspeed = plant_airspeed_knots_;
        state.attitude.pitch = plant_pitch_deg_;
        state.attitude.roll = plant_roll_deg_;
        state.attitude.yaw = plant_heading_deg_;
        state.pitch_rate = plant_pitch_rate_dps_;
        state.roll_rate = plant_roll_rate_dps_;
        state.yaw_rate = plantMeasuredYawRateDps();
        state.angle_of_attack = plant_angle_of_attack_deg_;
        state.vertical_speed = plant_vertical_speed_fpm_;
        state.ground_speed = plant_airspeed_knots_;
        state.heading = plant_heading_deg_;
        state.track = plant_heading_deg_;
        state.nz = 1.0 + plant_vertical_acceleration_g_;
        state.load_factor_g = state.nz;
        state.position.altitude = plant_altitude_ft_;
        return state;
    }

    SensorData plantSensorData(TimePoint timestamp) const {
        SensorData data = nominal_sensor_data_;
        data.state = plantAircraftState();
        data.state.timestamp = timestamp;
        data.state.oldest_contributing_sample = timestamp;
        data.state.position.latitude = nominal_sensor_data_.state.position.latitude;
        data.state.position.longitude = nominal_sensor_data_.state.position.longitude;
        data.state.position.altitude = plant_altitude_ft_;
        const AutopilotMode mode = fcc_->getMode();
        data.state.flight_phase = mode == AutopilotMode::APPROACH ? FlightPhase::APPROACH :
            mode == AutopilotMode::GO_AROUND ? FlightPhase::GO_AROUND : FlightPhase::CRUISE;
        data.airspeed_knots = plant_airspeed_knots_;
        data.altitude_ft = plant_altitude_ft_;
        data.attitude = data.state.attitude;
        data.aoa_deg = plant_angle_of_attack_deg_;
        data.inertial_velocity_valid = true;
        data.timestamp = timestamp;
        return data;
    }

    void applyPlantDisturbance(size_t step, bool enabled) {
        plant_vertical_disturbance_g_ = 0.0;
        plant_roll_disturbance_accel_dps2_ = 0.0;
        plant_yaw_disturbance_accel_dps2_ = 0.0;
        if (enabled) {
            constexpr double pi = 3.14159265358979323846;
            const double time_seconds = static_cast<double>(step) * 0.02;
            plant_vertical_disturbance_g_ =
                0.08 * std::sin(2.0 * pi * time_seconds / 12.0);
            plant_roll_disturbance_accel_dps2_ =
                0.75 * std::sin(2.0 * pi * time_seconds / 8.0);
            plant_yaw_disturbance_accel_dps2_ =
                0.5 * std::cos(2.0 * pi * time_seconds / 10.0);
        }
    }

    bool advancePerformancePlant(const ControlSurfaceDeflections& accepted_frame,
                                 size_t step, bool disturbance_enabled) {
        constexpr double elevator_command_per_degree =
            1.0 / CONVENTIONAL_SURFACE_LIMITS.elevator.coefficient_deg;
        constexpr double aileron_command_per_degree =
            1.0 / CONVENTIONAL_SURFACE_LIMITS.aileron.coefficient_deg;
        constexpr double rudder_command_per_degree =
            1.0 / CONVENTIONAL_SURFACE_LIMITS.rudder.coefficient_deg;
        const std::array<double, 6> values = {
            accepted_frame.elevator_left, accepted_frame.elevator_right,
            accepted_frame.aileron_left, accepted_frame.aileron_right,
            accepted_frame.rudder_upper, accepted_frame.rudder_lower};
        if (accepted_frame.timestamp == TimePoint{} ||
            !std::all_of(values.begin(), values.end(), [](double value) {
                return std::isfinite(value);
            })) {
            return false;
        }

        const double elevator =
            (accepted_frame.elevator_left + accepted_frame.elevator_right) *
            0.5 * elevator_command_per_degree;
        const double aileron =
            (accepted_frame.aileron_right - accepted_frame.aileron_left) *
            0.5 * aileron_command_per_degree;
        const double rudder = accepted_frame.rudder_upper * rudder_command_per_degree;
        applyPlantDisturbance(step, disturbance_enabled);

        constexpr double step_seconds = 0.02;
        constexpr double degrees_to_radians = 3.14159265358979323846 / 180.0;
        constexpr double gravity_mps2 = 9.80665;
        constexpr double meters_per_second_per_knot = 0.514444;
        constexpr double feet_per_minute_per_meter_per_second = 196.850394;
        constexpr double gravity_ft_s2 = 32.174;
        const double pitch_error_deg = plant_pitch_deg_ - plant_trim_pitch_deg_;
        const double pitch_acceleration_dps2 =
            -8.0 * elevator - 2.5 * plant_pitch_rate_dps_ - 0.8 * pitch_error_deg;
        plant_pitch_rate_dps_ += pitch_acceleration_dps2 * step_seconds;
        plant_pitch_deg_ += plant_pitch_rate_dps_ * step_seconds;

        const double speed_mps = plant_airspeed_knots_ * meters_per_second_per_knot;
        const double desired_vertical_speed_fpm = speed_mps *
            feet_per_minute_per_meter_per_second *
            std::sin((plant_pitch_deg_ - plant_trim_pitch_deg_) * degrees_to_radians);
        const double vertical_acceleration_fpm_per_second =
            plant_vertical_disturbance_g_ * gravity_mps2 *
            feet_per_minute_per_meter_per_second;
        const double previous_vertical_speed_fpm = plant_vertical_speed_fpm_;
        plant_vertical_speed_fpm_ +=
            (desired_vertical_speed_fpm - plant_vertical_speed_fpm_) * step_seconds +
            vertical_acceleration_fpm_per_second * step_seconds;
        plant_vertical_acceleration_g_ =
            (plant_vertical_speed_fpm_ - previous_vertical_speed_fpm) /
            (step_seconds * 60.0 * gravity_ft_s2);
        plant_altitude_ft_ += plant_vertical_speed_fpm_ * step_seconds / 60.0;
        plant_angle_of_attack_deg_ = plant_pitch_deg_ -
            plantFlightPathAngleDeg(plant_vertical_speed_fpm_, plant_airspeed_knots_) +
            plant_angle_of_attack_trim_offset_deg_;

        const double roll_acceleration_dps2 =
            10.0 * aileron - 2.8 * plant_roll_rate_dps_ - 0.5 * plant_roll_deg_ +
            plant_roll_disturbance_accel_dps2_;
        plant_roll_rate_dps_ += roll_acceleration_dps2 * step_seconds;
        plant_roll_deg_ += plant_roll_rate_dps_ * step_seconds;

        const double yaw_acceleration_dps2 =
            6.0 * rudder - 2.5 * plant_yaw_rate_dps_ +
            plant_yaw_disturbance_accel_dps2_;
        plant_yaw_rate_dps_ += yaw_acceleration_dps2 * step_seconds;
        plant_heading_deg_ = wrapPlantHeading(
            plant_heading_deg_ + plantMeasuredYawRateDps() * step_seconds);
        return true;
    }

    bool waitForPerformanceDelivery(TimePoint sample_time,
                                    uint64_t previous_cycle_id,
                                    uint64_t previous_input_sequence,
                                    FCCActuatorDelivery& matched_delivery,
                                    ControlSurfaceDeflections& matched_frame) const {
        const TimePoint deadline = sample_time + milliseconds(45);
        while (steady_clock::now() < deadline) {
            const FCCActuatorDelivery before = fcc_->getActuatorDelivery();
            if (before.source == FCCActuatorSource::CHANNEL_VOTE &&
                before.cycle_id > previous_cycle_id &&
                before.input_sequence > previous_input_sequence &&
                before.sample_time == sample_time &&
                before.channel_mask != 0U && before.actuator_path_mask != 0U &&
                before.command_time != TimePoint{} && before.accepted_at >= before.command_time &&
                before.valid_until > steady_clock::now()) {
                const ControlSurfaceDeflections frame = fcc_->getCurrentSurfaceDeflections();
                const FCCActuatorDelivery after = fcc_->getActuatorDelivery();
                const TimePoint now = steady_clock::now();
                if (after.source == FCCActuatorSource::CHANNEL_VOTE &&
                    after.cycle_id == before.cycle_id &&
                    after.input_sequence == before.input_sequence &&
                    after.sample_time == sample_time &&
                    after.command_time == before.command_time &&
                    after.accepted_at == before.accepted_at &&
                    after.valid_until > now && frame.timestamp == after.command_time) {
                    matched_delivery = after;
                    matched_frame = frame;
                    return true;
                }
            }
            std::this_thread::sleep_for(milliseconds(1));
        }
        return false;
    }

    /**
     * @brief Run performance test scenario
     */
    void runPerformanceScenario(
        double test_duration_seconds,
        double target_altitude,
        double target_heading,
        bool add_turbulence = false) {
        
        const AutopilotMode mode = fcc_->getMode();
        const double target_vertical_speed = mode == AutopilotMode::APPROACH ? -300.0 :
            mode == AutopilotMode::GO_AROUND ? 500.0 : 0.0;
        // The independent vertical reference follows the commanded climb or descent.
        const auto reference_altitude = [=](size_t cycle) {
            return target_altitude + target_vertical_speed * static_cast<double>(cycle) / (50.0 * 60.0);
        };
        fcc_->setTargets(target_altitude, target_heading, target_vertical_speed);
        
        ASSERT_TRUE(resetPerformancePlant()) << "Failed to initialize the cruise model";
        // Begin inside the hold limits with motion away from the selected reference.
        if (mode == AutopilotMode::ALTITUDE_HOLD) {
            plant_altitude_ft_ += 15.0;
            plant_vertical_speed_fpm_ = 60.0;
            plant_pitch_deg_ += plantFlightPathAngleDeg(plant_vertical_speed_fpm_, plant_airspeed_knots_);
        } else if (mode == AutopilotMode::HEADING_HOLD) {
            plant_heading_deg_ = wrapPlantHeading(plant_heading_deg_ + 0.5);
            plant_roll_deg_ += 0.5;
        }
        bool corrected_pitch = false;
        bool corrected_bank = false;
        
        const size_t expected_cycle_count = static_cast<size_t>(
            std::llround(test_duration_seconds * 50.0));
        for (auto* values : {&altitude_errors_, &heading_errors_, &cpu_utilization_samples_,
                             &plant_altitude_samples_, &plant_vertical_speed_samples_}) {
            values->clear();
            values->reserve(expected_cycle_count);
        }

#if defined(__APPLE__)
        // Match the application sensor adapter and FCC control thread scheduling class.
        ASSERT_EQ(pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0), 0);
#endif
        ASSERT_EQ(fcc_->start(), StatusCode::OK);
        // Release inputs between FCC ticks so each one is ready before the next cycle.
        const TimePoint start_time = steady_clock::now() + milliseconds(10);
        const TimePoint end_time = start_time + duration_cast<steady_clock::duration>(
            duration<double>(test_duration_seconds));
        TimePoint next_sample_time = start_time;
        uint64_t previous_cycle_id = 0;
        uint64_t previous_input_sequence = 0;
        size_t step = 0;
        bool cpu_measurement_baseline_exists = false;
        size_t cpu_baseline_step = 0;
        
        while (next_sample_time < end_time) {
            std::this_thread::sleep_until(next_sample_time);
            const TimePoint sample_time = steady_clock::now();
            const double release_delay_ms =
                duration<double, std::milli>(sample_time - next_sample_time).count();
            ASSERT_LT(release_delay_ms, 20.0)
                << "Missed sensor release at step " << step << " by " << release_delay_ms
                << " ms, last FCC execution took " << fcc_->getLastExecutionDuration() << " ms";
            if (target_vertical_speed != 0.0) {
                ASSERT_EQ(fcc_->setVerticalTargets(mode, reference_altitude(step), target_vertical_speed),
                          StatusCode::OK);
            }
            SensorData sensor_data = plantSensorData(sample_time);
            ASSERT_EQ(fcc_->updateSensorData(sensor_data), StatusCode::OK)
                << "Rejected at step " << step << " altitude " << sensor_data.state.altitude
                << " heading " << sensor_data.state.heading << " vertical speed "
                << sensor_data.state.vertical_speed;

            FCCActuatorDelivery delivery;
            ControlSurfaceDeflections accepted_frame;
            // The receipt reader shares the FCC data mutex. Leave the control
            // release undisturbed and sample the resulting frame five ms later.
            std::this_thread::sleep_until(next_sample_time + milliseconds(15));
            if (!waitForPerformanceDelivery(sample_time, previous_cycle_id, previous_input_sequence,
                                            delivery, accepted_frame)) {
                const auto last = fcc_->getActuatorDelivery();
                FAIL() << "No fresh FCC actuator receipt matched sensor sample " << step
                       << ", release delay " << release_delay_ms << " ms, cycle " << last.cycle_id
                       << ", input " << last.input_sequence << ", source " << static_cast<int>(last.source)
                       << ", last FCC execution " << fcc_->getLastExecutionDuration() << " ms";
            }
            const double input_to_output_ms = duration<double, std::milli>(
                delivery.accepted_at - delivery.sample_time).count();
            ASSERT_TRUE(std::isfinite(input_to_output_ms));
            ASSERT_GE(input_to_output_ms, 0.0);
            ASSERT_LE(input_to_output_ms, 40.0)
                << "FCC input to output latency exceeded 40 ms at step " << step;
            if (step < 50) {
                corrected_pitch |= accepted_frame.elevator_left + accepted_frame.elevator_right > 0.0;
                corrected_bank |= accepted_frame.aileron_right < accepted_frame.aileron_left;
            }
            ASSERT_TRUE(advancePerformancePlant(accepted_frame, step, add_turbulence))
                << "FCC actuator receipt contained invalid surface values at step " << step;

            const AircraftState plant_state = plantAircraftState();
            const double heading_error = std::remainder(plant_state.attitude.yaw - target_heading, 360.0);
            const double altitude_error = plant_state.altitude - reference_altitude(step + 1);
            ASSERT_TRUE(std::isfinite(altitude_error));
            ASSERT_TRUE(std::isfinite(heading_error));
            ASSERT_TRUE(std::isfinite(plant_vertical_speed_fpm_));
            altitude_errors_.push_back(altitude_error);
            heading_errors_.push_back(heading_error);
            plant_altitude_samples_.push_back(plant_state.altitude);
            plant_vertical_speed_samples_.push_back(plant_vertical_speed_fpm_);

            const double execution_duration_ms = fcc_->getLastExecutionDuration();
            ASSERT_TRUE(std::isfinite(execution_duration_ms));
            if (execution_duration_ms > 0.0) {
                ASSERT_LE(execution_duration_ms, 20.0)
                    << "FCC execution exceeded its 50 Hz cycle budget at step " << step;
            }

            const double cpu_utilization = fcc_->getCpuUtilization();
            ASSERT_TRUE(std::isfinite(cpu_utilization));
            ASSERT_GE(cpu_utilization, 0.0);
            ASSERT_LE(cpu_utilization, 100.0);
            const bool cpu_measurement_valid =
                fcc_->validateCpuUtilization() || cpu_utilization > 70.0;
            if (!cpu_measurement_baseline_exists && cpu_measurement_valid) {
                cpu_measurement_baseline_exists = true;
                cpu_baseline_step = step;
            }
            if (cpu_measurement_baseline_exists) {
                ASSERT_TRUE(cpu_measurement_valid)
                    << "FCC CPU reading was missing after its measurement baseline at step " << step;
                cpu_utilization_samples_.push_back(cpu_utilization);
                AP_RECORD_CPU_UTILIZATION(cpu_utilization, "FCCPerformanceValidation");
            }

            AP_RECORD_METRIC(
                MetricType::TRACKING_ACCURACY,
                std::abs(altitude_error),
                MetricUnit::FEET,
                "FCCPerformanceValidation",
                "AltitudeError"
            );
            AP_RECORD_METRIC(
                MetricType::TRACKING_ACCURACY,
                std::abs(heading_error),
                MetricUnit::DEGREES,
                "FCCPerformanceValidation",
                "HeadingError"
            );

            previous_cycle_id = delivery.cycle_id;
            previous_input_sequence = delivery.input_sequence;
            ++step;
            next_sample_time += milliseconds(20);
        }
        ASSERT_TRUE(cpu_measurement_baseline_exists)
            << "FCC did not establish a valid processor utilization measurement";
        ASSERT_EQ(step, expected_cycle_count)
            << "Performance scenario did not complete every 50 Hz sample";
        ASSERT_EQ(altitude_errors_.size(), expected_cycle_count);
        ASSERT_EQ(heading_errors_.size(), expected_cycle_count);
        ASSERT_EQ(plant_altitude_samples_.size(), expected_cycle_count);
        ASSERT_EQ(plant_vertical_speed_samples_.size(), expected_cycle_count);
        if (mode == AutopilotMode::ALTITUDE_HOLD) {
            EXPECT_TRUE(corrected_pitch) << "No accepted elevator command opposed the initial climb";
        } else if (mode == AutopilotMode::HEADING_HOLD) {
            EXPECT_TRUE(corrected_bank) << "No accepted aileron command opposed the initial bank";
        }
        ASSERT_EQ(cpu_utilization_samples_.size(), expected_cycle_count - cpu_baseline_step)
            << "A measured CPU reading was omitted after the first valid sample";
    }
    
    /**
     * @brief Calculate performance statistics
     */
    template<typename T>
    struct PerformanceStats {
        T mean;
        T std_dev;
        T max_abs;
        T percentile_95;
        size_t samples_within_spec;
        size_t sample_count;
        double compliance_percentage;
        bool valid;
    };
    
    template<typename T>
    PerformanceStats<T> calculateStats(const std::vector<T>& errors, T spec_limit) {
        PerformanceStats<T> stats{};
        
        if (errors.empty() ||
            !std::isfinite(static_cast<double>(spec_limit)) ||
            spec_limit < T(0)) {
            return stats;
        }

        for (const auto& error : errors) {
            if (!std::isfinite(static_cast<double>(error))) {
                return stats;
            }
        }
        
        // Calculate mean
        stats.mean = std::accumulate(errors.begin(), errors.end(), T(0)) / errors.size();
        
        // Calculate standard deviation
        T variance = 0;
        for (const auto& error : errors) {
            variance += (error - stats.mean) * (error - stats.mean);
        }
        stats.std_dev = std::sqrt(variance / errors.size());
        
        // Find max absolute error
        stats.max_abs = 0;
        for (const auto& error : errors) {
            stats.max_abs = std::max(stats.max_abs, std::abs(error));
        }
        
        // Calculate 95th percentile
        std::vector<T> abs_errors;
        for (const auto& error : errors) {
            abs_errors.push_back(std::abs(error));
        }
        std::sort(abs_errors.begin(), abs_errors.end());
        size_t idx_95 = static_cast<size_t>(0.95 * abs_errors.size());
        stats.percentile_95 = abs_errors[idx_95];
        
        // Count samples within specification
        stats.samples_within_spec = 0;
        for (const auto& error : errors) {
            if (std::abs(error) <= spec_limit) {
                stats.samples_within_spec++;
            }
        }
        
        // Calculate compliance percentage
        stats.compliance_percentage = 
            (static_cast<double>(stats.samples_within_spec) / errors.size()) * 100.0;
        if (!std::isfinite(static_cast<double>(stats.mean)) ||
            !std::isfinite(static_cast<double>(stats.std_dev)) ||
            !std::isfinite(static_cast<double>(stats.max_abs)) ||
            !std::isfinite(static_cast<double>(stats.percentile_95)) ||
            !std::isfinite(stats.compliance_percentage)) {
            return PerformanceStats<T>{};
        }
        stats.sample_count = errors.size();
        stats.valid = true;
        
        return stats;
    }
    
    std::unique_ptr<FlightControlComputer> fcc_;
    SensorData nominal_sensor_data_;
    std::vector<double> altitude_errors_;
    std::vector<double> heading_errors_;
    std::vector<double> cpu_utilization_samples_;
    std::vector<double> plant_altitude_samples_;
    std::vector<double> plant_vertical_speed_samples_;
    double plant_altitude_ft_ = 0.0;
    double plant_airspeed_knots_ = 0.0;
    double plant_heading_deg_ = 0.0;
    double plant_pitch_deg_ = 0.0;
    double plant_trim_pitch_deg_ = 0.0;
    double plant_roll_deg_ = 0.0;
    double plant_vertical_speed_fpm_ = 0.0;
    double plant_pitch_rate_dps_ = 0.0;
    double plant_roll_rate_dps_ = 0.0;
    double plant_yaw_rate_dps_ = 0.0;
    double plant_angle_of_attack_deg_ = 0.0;
    double plant_angle_of_attack_trim_offset_deg_ = 0.0;
    double plant_vertical_acceleration_g_ = 0.0;
    double plant_vertical_disturbance_g_ = 0.0;
    double plant_roll_disturbance_accel_dps2_ = 0.0;
    double plant_yaw_disturbance_accel_dps2_ = 0.0;
};

TEST_F(FCCPerformanceValidationTest, AcceptedSurfaceFramesDriveIndependentFeedback) {
    const auto simulate_frame = [this](ControlSurfaceDeflections frame)
        -> std::optional<SensorData> {
        for (size_t step = 0; step < 50; ++step) {
            frame.timestamp = steady_clock::now();
            if (!advancePerformancePlant(frame, step, false)) {
                return std::optional<SensorData>{};
            }
        }
        return plantSensorData(steady_clock::now());
    };

    ASSERT_TRUE(resetPerformancePlant());
    ControlSurfaceDeflections neutral_frame;
    const auto neutral_feedback = simulate_frame(neutral_frame);
    ASSERT_TRUE(neutral_feedback.has_value());

    ASSERT_TRUE(resetPerformancePlant());
    ControlSurfaceDeflections elevator_frame;
    elevator_frame.elevator_left = 10.0;
    elevator_frame.elevator_right = 10.0;
    const auto elevator_feedback = simulate_frame(elevator_frame);
    ASSERT_TRUE(elevator_feedback.has_value());
    EXPECT_LT(elevator_feedback->state.attitude.pitch, neutral_feedback->state.attitude.pitch);
    EXPECT_LT(elevator_feedback->state.pitch_rate, neutral_feedback->state.pitch_rate);

    ASSERT_TRUE(resetPerformancePlant());
    ControlSurfaceDeflections aileron_frame;
    aileron_frame.aileron_left = -10.0;
    aileron_frame.aileron_right = 10.0;
    const auto aileron_feedback = simulate_frame(aileron_frame);
    ASSERT_TRUE(aileron_feedback.has_value());
    EXPECT_GT(aileron_feedback->state.attitude.roll, neutral_feedback->state.attitude.roll);
    EXPECT_GT(aileron_feedback->state.roll_rate, neutral_feedback->state.roll_rate);

    ASSERT_TRUE(resetPerformancePlant());
    ControlSurfaceDeflections rudder_frame;
    rudder_frame.rudder_upper = 10.0;
    const auto rudder_feedback = simulate_frame(rudder_frame);
    ASSERT_TRUE(rudder_feedback.has_value());
    EXPECT_GT(rudder_feedback->state.attitude.yaw, neutral_feedback->state.attitude.yaw);
    EXPECT_GT(rudder_feedback->state.yaw_rate, neutral_feedback->state.yaw_rate);
}

TEST_F(FCCPerformanceValidationTest, PerformanceStatsValidateEvidenceAndInclusiveLimits) {
    const auto boundary_stats = calculateStats(std::vector<double>{-50.0, 0.0, 50.0}, 50.0);
    ASSERT_TRUE(boundary_stats.valid);
    EXPECT_EQ(boundary_stats.max_abs, 50.0);
    EXPECT_EQ(boundary_stats.samples_within_spec, boundary_stats.sample_count);

    const auto excursion_stats = calculateStats(
        std::vector<double>{-50.0001, 50.0}, 50.0);
    ASSERT_TRUE(excursion_stats.valid);
    EXPECT_GT(excursion_stats.max_abs, 50.0);
    EXPECT_EQ(excursion_stats.samples_within_spec, 1U);
    EXPECT_LT(excursion_stats.compliance_percentage, 100.0);

    const auto empty_stats = calculateStats(std::vector<double>{}, 50.0);
    EXPECT_FALSE(empty_stats.valid);

    const auto nonfinite_stats = calculateStats(
        std::vector<double>{0.0, std::numeric_limits<double>::quiet_NaN()}, 50.0);
    EXPECT_FALSE(nonfinite_stats.valid);

    const auto invalid_limit_stats = calculateStats(std::vector<double>{0.0}, -1.0);
    EXPECT_FALSE(invalid_limit_stats.valid);
}

/**
 * Test 1: Altitude Hold Accuracy Validation - Nominal Conditions
 * Requirement: ±50 ft accuracy in steady cruise conditions
 */
TEST_F(FCCPerformanceValidationTest, AltitudeHoldAccuracy_NominalConditions) {
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Run 30-second test scenario in nominal conditions
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(30.0, 10000.0, 90.0, false));
    
    // Calculate altitude error statistics
    auto alt_stats = calculateStats(altitude_errors_, 50.0);
    ASSERT_TRUE(alt_stats.valid) << "Altitude evidence is empty or invalid";
    
    // Validation criteria
    EXPECT_LE(alt_stats.max_abs, 50.0) 
        << "Maximum altitude error exceeds ±50 ft requirement";
    EXPECT_EQ(alt_stats.samples_within_spec, alt_stats.sample_count)
        << "Not every altitude sample is within ±50 ft";
    EXPECT_LE(alt_stats.percentile_95, 40.0) 
        << "95th percentile altitude error exceeds 40 ft";
    
    // Log performance results
    std::cout << "\nAltitude Hold Performance (Nominal Conditions):\n";
    std::cout << "  Mean error: " << alt_stats.mean << " ft\n";
    std::cout << "  Std deviation: " << alt_stats.std_dev << " ft\n";
    std::cout << "  Max absolute error: " << alt_stats.max_abs << " ft\n";
    std::cout << "  95th percentile: " << alt_stats.percentile_95 << " ft\n";
    std::cout << "  Compliance: " << alt_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateAltitudeAccuracy());
}

/**
 * Test 2: Altitude Hold Accuracy Validation - Moderate Turbulence
 * Requirement: ±50 ft accuracy in moderate turbulence conditions
 */
TEST_F(FCCPerformanceValidationTest, AltitudeHoldAccuracy_ModerateTurbulence) {
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    
    // Run 60-second test scenario with moderate turbulence
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(60.0, 10000.0, 90.0, true));

    // Calculate altitude error statistics
    auto alt_stats = calculateStats(altitude_errors_, 50.0);
    ASSERT_TRUE(alt_stats.valid) << "Altitude evidence is empty or invalid";
    
    // Validation criteria apply to every sample, including turbulence
    EXPECT_LE(alt_stats.max_abs, 50.0)
        << "Maximum altitude error exceeds ±50 ft requirement during turbulence";
    EXPECT_EQ(alt_stats.samples_within_spec, alt_stats.sample_count)
        << "Not every altitude sample is within ±50 ft during turbulence";
    
    // Log performance results
    std::cout << "\nAltitude Hold Performance (Moderate Turbulence):\n";
    std::cout << "  Mean error: " << alt_stats.mean << " ft\n";
    std::cout << "  Std deviation: " << alt_stats.std_dev << " ft\n";
    std::cout << "  Max absolute error: " << alt_stats.max_abs << " ft\n";
    std::cout << "  95th percentile: " << alt_stats.percentile_95 << " ft\n";
    std::cout << "  Compliance: " << alt_stats.compliance_percentage << "%\n";
}

/**
 * Test 3: Heading Hold Accuracy Validation - Nominal Conditions
 * Requirement: ±2° accuracy in nominal flight envelope
 */
TEST_F(FCCPerformanceValidationTest, HeadingHoldAccuracy_NominalConditions) {
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    // Run 30-second test scenario in nominal conditions
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(30.0, 10000.0, 90.0, false));
    
    // Calculate heading error statistics
    auto hdg_stats = calculateStats(heading_errors_, 2.0);
    ASSERT_TRUE(hdg_stats.valid) << "Heading evidence is empty or invalid";
    
    // Validation criteria
    EXPECT_LE(hdg_stats.max_abs, 2.0) 
        << "Maximum heading error exceeds ±2° requirement";
    EXPECT_EQ(hdg_stats.samples_within_spec, hdg_stats.sample_count)
        << "Not every heading sample is within ±2°";
    EXPECT_LE(hdg_stats.percentile_95, 1.5) 
        << "95th percentile heading error exceeds 1.5°";
    
    // Log performance results
    std::cout << "\nHeading Hold Performance (Nominal Conditions):\n";
    std::cout << "  Mean error: " << hdg_stats.mean << " degrees\n";
    std::cout << "  Std deviation: " << hdg_stats.std_dev << " degrees\n";
    std::cout << "  Max absolute error: " << hdg_stats.max_abs << " degrees\n";
    std::cout << "  95th percentile: " << hdg_stats.percentile_95 << " degrees\n";
    std::cout << "  Compliance: " << hdg_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateHeadingAccuracy());
}

/**
 * Test 4: Heading Hold Accuracy Validation - Moderate Turbulence
 * Requirement: ±2° accuracy maintained in moderate turbulence
 */
TEST_F(FCCPerformanceValidationTest, HeadingHoldAccuracy_ModerateTurbulence) {
    // Set heading hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    
    // Run 60-second test scenario with moderate turbulence
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(60.0, 10000.0, 90.0, true));

    // Calculate heading error statistics
    auto hdg_stats = calculateStats(heading_errors_, 2.0);
    ASSERT_TRUE(hdg_stats.valid) << "Heading evidence is empty or invalid";
    
    // Validation criteria apply to every sample, including turbulence
    EXPECT_LE(hdg_stats.max_abs, 2.0)
        << "Maximum heading error exceeds ±2° requirement during turbulence";
    EXPECT_EQ(hdg_stats.samples_within_spec, hdg_stats.sample_count)
        << "Not every heading sample is within ±2° during turbulence";
    
    // Log performance results
    std::cout << "\nHeading Hold Performance (Moderate Turbulence):\n";
    std::cout << "  Mean error: " << hdg_stats.mean << " degrees\n";
    std::cout << "  Std deviation: " << hdg_stats.std_dev << " degrees\n";
    std::cout << "  Max absolute error: " << hdg_stats.max_abs << " degrees\n";
    std::cout << "  95th percentile: " << hdg_stats.percentile_95 << " degrees\n";
    std::cout << "  Compliance: " << hdg_stats.compliance_percentage << "%\n";
}

/**
 * Test 5: CPU Utilization Monitoring - Peak Load Conditions
 * Requirement: CPU utilization shall not exceed 70%
 */
TEST_F(FCCPerformanceValidationTest, CPUUtilization_PeakLoad) {
    // Enable all autopilot features for peak load
    ASSERT_EQ(fcc_->setMode(AutopilotMode::APPROACH), StatusCode::OK);
    ASSERT_EQ(fcc_->getMode(), AutopilotMode::APPROACH);
    
    // Run 120-second test scenario with turbulence (high computational load)
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(120.0, 10000.0, 90.0, true));
    
    // Calculate CPU utilization statistics
    auto cpu_stats = calculateStats(cpu_utilization_samples_, 70.0);
    ASSERT_TRUE(cpu_stats.valid) << "CPU utilization evidence is empty or invalid";
    EXPECT_GE(cpu_stats.sample_count, 1000U)
        << "Peak load produced too few CPU measurements";
    
    // Validation criteria
    EXPECT_LE(cpu_stats.max_abs, 70.0) 
        << "Maximum CPU utilization exceeds 70% requirement";
    EXPECT_LE(cpu_stats.mean, 50.0) 
        << "Mean CPU utilization too high, insufficient margin";
    EXPECT_EQ(cpu_stats.samples_within_spec, cpu_stats.sample_count)
        << "CPU utilization exceeded 70% threshold";
    
    // Log performance results
    std::cout << "\nCPU Utilization Performance (Peak Load):\n";
    std::cout << "  Mean utilization: " << cpu_stats.mean << "%\n";
    std::cout << "  Std deviation: " << cpu_stats.std_dev << "%\n";
    std::cout << "  Max utilization: " << cpu_stats.max_abs << "%\n";
    std::cout << "  95th percentile: " << cpu_stats.percentile_95 << "%\n";
    std::cout << "  Compliance: " << cpu_stats.compliance_percentage << "%\n";
    
    // Verify FCC's built-in validation
    EXPECT_TRUE(fcc_->validateCpuUtilization());
}

/**
 * Test 6: Combined Performance Validation - All Modes
 * Validates all performance requirements simultaneously
 */
TEST_F(FCCPerformanceValidationTest, CombinedPerformance_AllModes) {
    // Test each mode sequentially
    std::vector<AutopilotMode> test_modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };
    
    for (auto mode : test_modes) {
        ASSERT_EQ(fcc_->stop(), StatusCode::OK);

        ASSERT_NO_FATAL_FAILURE(recreateFCC());
        ASSERT_EQ(fcc_->getMode(), AutopilotMode::NONE);

        // Clear previous samples
        altitude_errors_.clear();
        heading_errors_.clear();
        cpu_utilization_samples_.clear();
        
        // Set mode
        ASSERT_EQ(fcc_->setMode(mode), StatusCode::OK);
        ASSERT_EQ(fcc_->getMode(), mode);
        
        // Run 30-second test for each mode
        ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(30.0, 10000.0, 90.0, true));
        
        // Validate all requirements are met
        auto alt_stats = calculateStats(altitude_errors_, 50.0);
        auto hdg_stats = calculateStats(heading_errors_, 2.0);
        auto cpu_stats = calculateStats(cpu_utilization_samples_, 70.0);
        ASSERT_TRUE(alt_stats.valid) << "Altitude evidence is empty or invalid";
        ASSERT_TRUE(hdg_stats.valid) << "Heading evidence is empty or invalid";
        ASSERT_TRUE(cpu_stats.valid) << "CPU utilization evidence is empty or invalid";
        
        // Log mode-specific results
        std::cout << "\nPerformance Validation - Mode: " 
                  << static_cast<int>(mode) << "\n";
        std::cout << "  Altitude compliance: " 
                  << alt_stats.compliance_percentage << "%\n";
        std::cout << "  Heading compliance: " 
                  << hdg_stats.compliance_percentage << "%\n";
        std::cout << "  CPU compliance: " 
                  << cpu_stats.compliance_percentage << "%\n";
        
        // Check requirements that apply to each active mode
        if (mode == AutopilotMode::ALTITUDE_HOLD) {
            EXPECT_LE(alt_stats.max_abs, 50.0)
                << "Altitude error exceeds ±50 ft";
            EXPECT_EQ(alt_stats.samples_within_spec, alt_stats.sample_count)
                << "Not every altitude sample is within ±50 ft";
        }
        if (mode == AutopilotMode::HEADING_HOLD) {
            EXPECT_LE(hdg_stats.max_abs, 2.0)
                << "Heading error exceeds ±2°";
            EXPECT_EQ(hdg_stats.samples_within_spec, hdg_stats.sample_count)
                << "Not every heading sample is within ±2°";
        }
        EXPECT_LE(cpu_stats.max_abs, 70.0)
            << "Maximum CPU utilization exceeds 70%";
        EXPECT_EQ(cpu_stats.samples_within_spec, cpu_stats.sample_count)
            << "CPU utilization exceeded 70%";

        if (mode == AutopilotMode::APPROACH || mode == AutopilotMode::GO_AROUND) {
            ASSERT_GE(plant_altitude_samples_.size(), 1000U)
                << "Vertical mode produced too few plant measurements";
            ASSERT_EQ(plant_altitude_samples_.size(), plant_vertical_speed_samples_.size());

            const double altitude_change =
                plant_altitude_samples_.back() - plant_altitude_samples_.front();
            const double final_vertical_speed = plant_vertical_speed_samples_.back();
            if (mode == AutopilotMode::APPROACH) {
                EXPECT_LT(altitude_change, -20.0)
                    << "Approach mode did not produce a sustained descent";
                EXPECT_LT(final_vertical_speed, 0.0)
                    << "Approach mode did not command a descent";
            } else {
                EXPECT_GT(altitude_change, 20.0)
                    << "Go around mode did not produce a sustained climb";
                EXPECT_GT(final_vertical_speed, 0.0)
                    << "Go around mode did not command a climb";
            }
        }
    }
}

/**
 * Test 7: Performance Threshold Monitoring
 * Validates that performance monitoring correctly detects violations
 */
TEST_F(FCCPerformanceValidationTest, PerformanceThresholdMonitoring) {
    PerformanceMonitor& monitor = PerformanceMetricsManager::getInstance().getMonitor();
    
    // Add performance thresholds
    MetricThreshold alt_threshold;
    alt_threshold.type = MetricType::TRACKING_ACCURACY;
    alt_threshold.threshold_type = ThresholdType::MAXIMUM;
    alt_threshold.value = 50.0;  // ±50 ft
    alt_threshold.severity = ErrorSeverity::WARNING;
    alt_threshold.message = "Altitude tracking accuracy exceeds ±50 ft requirement";
    monitor.addThreshold(alt_threshold, "FlightControlComputer", "altitudeTracking");
    
    MetricThreshold hdg_threshold;
    hdg_threshold.type = MetricType::TRACKING_ACCURACY;
    hdg_threshold.threshold_type = ThresholdType::MAXIMUM;
    hdg_threshold.value = 2.0;  // ±2°
    hdg_threshold.severity = ErrorSeverity::WARNING;
    hdg_threshold.message = "Heading tracking accuracy exceeds ±2° requirement";
    monitor.addThreshold(hdg_threshold, "FlightControlComputer", "headingTracking");
    
    MetricThreshold cpu_threshold;
    cpu_threshold.type = MetricType::CPU_UTILIZATION;
    cpu_threshold.threshold_type = ThresholdType::MAXIMUM;
    cpu_threshold.value = 70.0;  // 70%
    cpu_threshold.severity = ErrorSeverity::ERROR;
    cpu_threshold.message = "CPU utilization exceeds 70% requirement";
    monitor.addThreshold(cpu_threshold, "FlightControlComputer", "");
    
    // Set altitude hold mode
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc_->setTargets(10000.0, 90.0, 0.0);
    
    // Start FCC
    ASSERT_EQ(fcc_->start(), StatusCode::OK);

    const auto update_coherent_sensor_sample = [this](double altitude, double heading) {
        nominal_sensor_data_.state.altitude = altitude;
        nominal_sensor_data_.altitude_ft = altitude;
        nominal_sensor_data_.state.position.altitude = altitude;
        nominal_sensor_data_.state.heading = heading;
        nominal_sensor_data_.state.track = heading;
        nominal_sensor_data_.state.attitude.yaw = heading;
        nominal_sensor_data_.attitude.yaw = heading;
        nominal_sensor_data_.timestamp = steady_clock::now();
        nominal_sensor_data_.state.timestamp = nominal_sensor_data_.timestamp;
        return fcc_->updateSensorData(nominal_sensor_data_);
    };
    
    // Test nominal operation - should not breach thresholds
    ASSERT_EQ(update_coherent_sensor_sample(10020.0, 91.0), StatusCode::OK);
    
    std::this_thread::sleep_for(milliseconds(100));
    
    // Record metrics
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getAltitudeTrackingError()),
        MetricUnit::FEET,
        "FlightControlComputer",
        "altitudeTracking"
    );
    
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getHeadingTrackingError()),
        MetricUnit::DEGREES,
        "FlightControlComputer",
        "headingTracking"
    );
    
    AP_RECORD_CPU_UTILIZATION(fcc_->getCpuUtilization(), "FlightControlComputer");
    
    // Check thresholds - should pass
    EXPECT_EQ(monitor.checkThresholds(), StatusCode::OK);
    
    // Test threshold violation
    ASSERT_EQ(update_coherent_sensor_sample(10080.0, 91.0), StatusCode::OK);
    
    std::this_thread::sleep_for(milliseconds(100));
    
    // Record violating metric
    AP_RECORD_METRIC(
        MetricType::TRACKING_ACCURACY,
        std::abs(fcc_->getAltitudeTrackingError()),
        MetricUnit::FEET,
        "FlightControlComputer",
        "altitudeTracking"
    );
    
    // Check thresholds - should fail
    EXPECT_NE(monitor.checkThresholds(), StatusCode::OK);
}

/**
 * Test 8: Performance Report Generation
 * Generates a performance validation report
 */
TEST_F(FCCPerformanceValidationTest, PerformanceReportGeneration) {
    // Run a complete performance test scenario
    ASSERT_EQ(fcc_->setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(runPerformanceScenario(10.0, 10000.0, 90.0, true));

    auto alt_stats = calculateStats(altitude_errors_, 50.0);
    auto cpu_stats = calculateStats(cpu_utilization_samples_, 70.0);
    ASSERT_TRUE(alt_stats.valid) << "Altitude evidence is empty or invalid";
    ASSERT_TRUE(cpu_stats.valid) << "CPU utilization evidence is empty or invalid";
    EXPECT_LE(alt_stats.max_abs, 50.0)
        << "Maximum altitude error exceeds ±50 ft during report generation";
    EXPECT_EQ(alt_stats.samples_within_spec, alt_stats.sample_count)
        << "Not every altitude sample is within ±50 ft during report generation";
    EXPECT_LE(cpu_stats.max_abs, 70.0)
        << "Maximum CPU utilization exceeds 70% during report generation";
    EXPECT_EQ(cpu_stats.samples_within_spec, cpu_stats.sample_count)
        << "CPU utilization exceeded 70% during report generation";
    
    // Generate performance report
    std::string report = PerformanceMetricsManager::getInstance().generateReport();
    
    // Verify report contains required performance metrics
    EXPECT_NE(report.find("FCCPerformanceValidation"), std::string::npos);
    EXPECT_NE(report.find("FCCPerformanceValidation AltitudeError:\n  Min:"), std::string::npos);
    EXPECT_NE(report.find("FCCPerformanceValidation HeadingError:\n  Min:"), std::string::npos);
    EXPECT_NE(report.find("FCCPerformanceValidation CPU Utilization:\n  Min:"), std::string::npos);
    EXPECT_NE(report.find("Samples:"), std::string::npos);
    
    // Save detailed report to file
    const std::string report_path = "fcc_performance_validation_report.txt";
    std::ofstream report_file(report_path, std::ios::out | std::ios::trunc);
    ASSERT_TRUE(report_file.is_open()) << "Could not create the performance report file";
    report_file << "FCC Performance Validation Report\n";
    report_file << "=================================\n\n";
    report_file << report;
    report_file << "\nTest Configuration:\n";
    report_file << "  Update Rate: 50 Hz\n";
    report_file << "  Cycle Time: 20 ms\n";
    report_file << "  Altitude Hold Requirement: ±50 ft\n";
    report_file << "  Heading Hold Requirement: ±2°\n";
    report_file << "  CPU Utilization Limit: 70%\n";
    report_file.flush();
    ASSERT_TRUE(report_file.good()) << "Could not write the performance report file";
    report_file.close();
    ASSERT_FALSE(report_file.fail()) << "Could not close the performance report file";

    std::ifstream generated_file(report_path);
    ASSERT_TRUE(generated_file.is_open()) << "Could not reopen the performance report file";
    std::string generated_report;
    generated_report.assign(
        std::istreambuf_iterator<char>(generated_file), std::istreambuf_iterator<char>());
    EXPECT_GT(generated_report.size(), report.size());
    EXPECT_NE(generated_report.find("FCCPerformanceValidation AltitudeError:\n  Min:"),
              std::string::npos);
    EXPECT_NE(generated_report.find("FCCPerformanceValidation HeadingError:\n  Min:"),
              std::string::npos);
    EXPECT_NE(generated_report.find("FCCPerformanceValidation CPU Utilization:\n  Min:"),
              std::string::npos);
}
