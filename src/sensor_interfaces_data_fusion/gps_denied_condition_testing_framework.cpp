#include "../../include/gps_denied_condition_testing_framework.h"
#include "../../include/sensor_fault_injection_framework.h"
#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <random>
#include <thread>
#include <mutex>
#include <utility>
#include <json/json.h>

namespace autopilot {
namespace sensors {
namespace gps_testing {

//=============================================================================
// GPSDenialConditionSimulator Implementation
//=============================================================================

class GPSDenialConditionSimulator::Impl {
public:
    SimulatorConfig config_;
    GPSDenialScenario active_scenario_;
    bool denial_active_{false};
    std::chrono::steady_clock::time_point denial_start_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // GPS availability state
    GPSAvailabilityState gps_state_;

    // INS error accumulation
    AccumulatedINSError accumulated_error_;
    Eigen::Vector3d integrated_velocity_error_{0, 0, 0};
    Eigen::Vector3d integrated_position_error_{0, 0, 0};

    // Random generators for noise
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<double> normal_dist_{0.0, 1.0};
    std::uniform_real_distribution<double> uniform_dist_{0.0, 1.0};

    // Callbacks
    DenialStartCallback denial_start_callback_;
    DenialEndCallback denial_end_callback_;
    IntermittentToggleCallback intermittent_callback_;

    // Thread safety
    mutable std::mutex mutex_;

    // Intermittent state tracking
    bool intermittent_gps_on_{true};
    std::chrono::steady_clock::time_point last_toggle_time_;

    void initializeINSErrorState() {
        accumulated_error_.position_error_m.setZero();
        accumulated_error_.velocity_error_ms.setZero();
        accumulated_error_.attitude_error_rad.setZero();
        accumulated_error_.gyro_bias_error_rps.setZero();
        accumulated_error_.accel_bias_error_ms2.setZero();
        accumulated_error_.time_since_denial = std::chrono::milliseconds{0};
        integrated_velocity_error_.setZero();
        integrated_position_error_.setZero();
    }

    void updateINSErrorAccumulation(double dt_seconds) {
        // Convert configuration parameters to SI units
        double gyro_drift_rps = config_.gyro_drift_rate_deg_per_hr * M_PI / 180.0 / 3600.0;
        double accel_bias_ms2 = config_.accel_bias_mg * 1e-3 * 9.81;

        // Random walk accumulation for gyro bias
        double gyro_noise = config_.gyro_noise_deg_per_sqrt_hr * M_PI / 180.0 / 60.0;
        for (int i = 0; i < 3; i++) {
            accumulated_error_.gyro_bias_error_rps(i) +=
                gyro_drift_rps * dt_seconds + gyro_noise * normal_dist_(rng_) * std::sqrt(dt_seconds);
        }

        // Random walk accumulation for accelerometer bias
        double accel_noise = config_.accel_noise_mg_per_sqrt_hz * 1e-3 * 9.81;
        for (int i = 0; i < 3; i++) {
            accumulated_error_.accel_bias_error_ms2(i) +=
                accel_noise * normal_dist_(rng_) * std::sqrt(dt_seconds);
        }

        // Attitude error from gyro bias integration
        accumulated_error_.attitude_error_rad +=
            accumulated_error_.gyro_bias_error_rps * dt_seconds;

        // Velocity error from accelerometer bias and attitude error cross coupling
        Eigen::Vector3d gravity_error = accumulated_error_.attitude_error_rad.cross(
            Eigen::Vector3d(0, 0, 9.81));
        accumulated_error_.velocity_error_ms +=
            (accumulated_error_.accel_bias_error_ms2 + gravity_error) * dt_seconds;

        // Position error from velocity error integration
        accumulated_error_.position_error_m +=
            accumulated_error_.velocity_error_ms * dt_seconds;

        // Update time since denial
        accumulated_error_.time_since_denial +=
            std::chrono::milliseconds(static_cast<int>(dt_seconds * 1000));
    }

    bool updateIntermittentState(std::chrono::steady_clock::time_point now) {
        if (active_scenario_.denial_type != GPSDenialType::INTERMITTENT_OUTAGE) {
            return !denial_active_;
        }

        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_toggle_time_);

        if (intermittent_gps_on_) {
            if (elapsed >= active_scenario_.on_period) {
                intermittent_gps_on_ = false;
                last_toggle_time_ = now;
                if (intermittent_callback_) {
                    intermittent_callback_(false);
                }
            }
        } else {
            if (elapsed >= active_scenario_.off_period) {
                intermittent_gps_on_ = true;
                last_toggle_time_ = now;
                if (intermittent_callback_) {
                    intermittent_callback_(true);
                }
            }
        }

        return intermittent_gps_on_;
    }

    double calculateSignalAttenuation(std::chrono::milliseconds elapsed) const {
        double attenuation = active_scenario_.signal_attenuation_db;

        // Handle gradual degradation
        if (active_scenario_.denial_type == GPSDenialType::GRADUAL_DEGRADATION) {
            if (active_scenario_.ramp_time.count() > 0) {
                double ramp_progress = std::min(1.0,
                    static_cast<double>(elapsed.count()) / active_scenario_.ramp_time.count());
                attenuation *= ramp_progress;
            }
        }

        return attenuation;
    }
};

GPSDenialConditionSimulator::GPSDenialConditionSimulator()
    : pImpl_(std::make_unique<Impl>()) {
}

GPSDenialConditionSimulator::~GPSDenialConditionSimulator() {
    shutdown();
}

bool GPSDenialConditionSimulator::initialize(const SimulatorConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->config_ = config;
    pImpl_->denial_active_ = false;
    pImpl_->gps_state_ = GPSAvailabilityState{};
    pImpl_->initializeINSErrorState();
    pImpl_->last_update_time_ = std::chrono::steady_clock::now();
    return true;
}

void GPSDenialConditionSimulator::shutdown() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->denial_active_ = false;
}

bool GPSDenialConditionSimulator::startDenialScenario(const GPSDenialScenario& scenario) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->active_scenario_ = scenario;
    pImpl_->denial_start_time_ = std::chrono::steady_clock::now();
    pImpl_->denial_active_ = true;
    pImpl_->initializeINSErrorState();
    pImpl_->last_toggle_time_ = pImpl_->denial_start_time_;
    pImpl_->intermittent_gps_on_ = (scenario.denial_type == GPSDenialType::INTERMITTENT_OUTAGE);

    // Update GPS state based on scenario
    switch (scenario.denial_type) {
        case GPSDenialType::COMPLETE_OUTAGE:
        case GPSDenialType::SUDDEN_LOSS:
            pImpl_->gps_state_.gps_available = false;
            pImpl_->gps_state_.satellites_visible = 0;
            pImpl_->gps_state_.satellites_usable = 0;
            pImpl_->gps_state_.fix_type = GPSFixType::NO_FIX;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::RECEIVER_FAULT;
            break;

        case GPSDenialType::PARTIAL_OUTAGE:
            pImpl_->gps_state_.gps_available = (scenario.satellites_remaining >= 4);
            pImpl_->gps_state_.satellites_visible = scenario.satellites_remaining + 2;
            pImpl_->gps_state_.satellites_usable = scenario.satellites_remaining;
            pImpl_->gps_state_.fix_type =
                scenario.satellites_remaining >= 4 ? GPSFixType::FIX_3D : GPSFixType::FIX_2D;
            pImpl_->gps_state_.hdop = 4.0 / std::max(1, static_cast<int>(scenario.satellites_remaining) - 3);
            break;

        case GPSDenialType::JAMMING_ATTACK:
            pImpl_->gps_state_.gps_available = false;
            pImpl_->gps_state_.satellites_visible = 12;  // Satellites visible but signals jammed
            pImpl_->gps_state_.satellites_usable = 0;
            pImpl_->gps_state_.signal_strength_db_hz = 45.0 - scenario.signal_attenuation_db;
            pImpl_->gps_state_.fix_type = GPSFixType::NO_FIX;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::JAMMING_DETECTED;
            break;

        case GPSDenialType::SPOOFING_ATTACK:
            pImpl_->gps_state_.gps_available = true;  // Appears available but corrupted
            pImpl_->gps_state_.satellites_usable = 8;
            pImpl_->gps_state_.fix_type = GPSFixType::FIX_3D;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::SPOOFING_SUSPECTED;
            break;

        case GPSDenialType::IONOSPHERIC_SCINTILLATION:
            pImpl_->gps_state_.gps_available = true;
            pImpl_->gps_state_.signal_strength_db_hz = 30.0 + pImpl_->uniform_dist_(pImpl_->rng_) * 15.0;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::IONOSPHERIC_STORM;
            break;

        case GPSDenialType::MULTIPATH_EXTREME:
            pImpl_->gps_state_.gps_available = true;
            pImpl_->gps_state_.satellites_usable = 5;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::MULTIPATH_EXCESSIVE;
            pImpl_->gps_state_.hdop = 4.5;
            break;

        case GPSDenialType::ANTENNA_OBSTRUCTION:
            pImpl_->gps_state_.gps_available = false;
            pImpl_->gps_state_.satellites_visible = 2;
            pImpl_->gps_state_.satellites_usable = 0;
            pImpl_->gps_state_.fix_type = GPSFixType::NO_FIX;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::ANTENNA_FAULT;
            break;

        case GPSDenialType::RECEIVER_FAULT:
            pImpl_->gps_state_.gps_available = false;
            pImpl_->gps_state_.satellites_visible = 0;
            pImpl_->gps_state_.satellites_usable = 0;
            pImpl_->gps_state_.fix_type = GPSFixType::NO_FIX;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::RECEIVER_FAULT;
            break;

        case GPSDenialType::CLOCK_DRIFT_UNBOUNDED:
            pImpl_->gps_state_.gps_available = true;
            pImpl_->gps_state_.failure_mode = GPSSensorFailureMode::CLOCK_DRIFT_EXCESSIVE;
            break;

        default:
            break;
    }

    if (pImpl_->denial_start_callback_) {
        pImpl_->denial_start_callback_(scenario);
    }

    return true;
}

void GPSDenialConditionSimulator::stopDenialScenario() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (pImpl_->denial_active_ && pImpl_->denial_end_callback_) {
        pImpl_->denial_end_callback_(pImpl_->active_scenario_);
    }

    pImpl_->denial_active_ = false;
    pImpl_->gps_state_ = GPSAvailabilityState{};  // Reset to nominal
}

bool GPSDenialConditionSimulator::isDenialActive() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->denial_active_;
}

GPSDenialConditionSimulator::GPSAvailabilityState
GPSDenialConditionSimulator::getGPSAvailability() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->gps_state_;
}

std::optional<std::vector<GPSRawMeasurement>>
GPSDenialConditionSimulator::generateGPSMeasurements(
    const Eigen::Vector3d& true_position_ecef,
    const Eigen::Vector3d& true_velocity_ecef) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - pImpl_->denial_start_time_);

    // Check if denial duration has expired
    if (pImpl_->denial_active_ && elapsed >= pImpl_->active_scenario_.duration) {
        pImpl_->denial_active_ = false;
        pImpl_->gps_state_ = GPSAvailabilityState{};  // Reset to nominal
    }

    // Handle intermittent scenario
    if (pImpl_->denial_active_ &&
        pImpl_->active_scenario_.denial_type == GPSDenialType::INTERMITTENT_OUTAGE) {
        bool gps_on = pImpl_->updateIntermittentState(now);
        if (!gps_on) {
            pImpl_->gps_state_.time_since_last_fix =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - pImpl_->last_toggle_time_);
            return std::nullopt;
        }
    }

    // No measurements if GPS not available
    if (pImpl_->denial_active_ && !pImpl_->gps_state_.gps_available) {
        pImpl_->gps_state_.time_since_last_fix = elapsed;
        return std::nullopt;
    }

    // Generate measurements for available satellites
    std::vector<GPSRawMeasurement> measurements;
    auto satellites = simulateSatelliteConstellation(true_position_ecef);

    for (const auto& sat : satellites) {
        if (!sat.signal_valid) continue;

        GPSRawMeasurement meas;
        meas.satellite_prn = sat.prn;

        // Calculate geometric range
        double elevation_rad = sat.elevation_deg * M_PI / 180.0;
        double azimuth_rad = sat.azimuth_deg * M_PI / 180.0;
        double orbital_radius = 26560000.0;  // GPS orbit radius in meters

        // Simplified satellite position
        meas.satellite_position_ecef_m = true_position_ecef + Eigen::Vector3d(
            orbital_radius * std::cos(elevation_rad) * std::cos(azimuth_rad),
            orbital_radius * std::cos(elevation_rad) * std::sin(azimuth_rad),
            orbital_radius * std::sin(elevation_rad)
        );

        meas.satellite_velocity_ecef_ms = Eigen::Vector3d(0.0, 3874.0, 0.0);

        // Calculate pseudorange with errors
        Eigen::Vector3d los = meas.satellite_position_ecef_m - true_position_ecef;
        double true_range = los.norm();
        meas.pseudorange_m = true_range + sat.pseudorange_error_m;

        // Add spoofing position offset if applicable
        if (pImpl_->denial_active_ &&
            pImpl_->active_scenario_.denial_type == GPSDenialType::SPOOFING_ATTACK) {
            meas.pseudorange_m += pImpl_->active_scenario_.position_error_inject_m;
        }

        // Calculate pseudorange rate
        Eigen::Vector3d relative_vel = meas.satellite_velocity_ecef_ms - true_velocity_ecef;
        meas.pseudorange_rate_ms = relative_vel.dot(los.normalized()) + sat.range_rate_error_ms;

        if (pImpl_->denial_active_ &&
            pImpl_->active_scenario_.denial_type == GPSDenialType::SPOOFING_ATTACK) {
            meas.pseudorange_rate_ms += pImpl_->active_scenario_.velocity_error_inject_ms;
        }

        meas.cnr_db_hz = sat.signal_strength_db_hz;
        meas.cycle_slip_detected = false;
        meas.half_cycle_resolved = true;
        meas.lock_time_s = 60;
        meas.ionosphere_correction_m = 0.0;
        meas.troposphere_correction_m = 0.0;
        meas.satellite_clock_correction_s = 0.0;
        meas.timestamp = now;

        measurements.push_back(meas);
    }

    if (measurements.size() < 4) {
        return std::nullopt;
    }

    return measurements;
}

IMUData GPSDenialConditionSimulator::generateIMUData(
    const Eigen::Vector3d& true_specific_force,
    const Eigen::Vector3d& true_angular_rate,
    double dt) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    // Update INS error accumulation during GPS denial
    if (pImpl_->denial_active_ && !pImpl_->gps_state_.gps_available) {
        pImpl_->updateINSErrorAccumulation(dt);
    }

    IMUData imu;
    imu.timestamp = std::chrono::steady_clock::now();

    // Add bias and noise to accelerometer
    imu.specific_force_mps2 = true_specific_force +
        pImpl_->accumulated_error_.accel_bias_error_ms2;
    for (int i = 0; i < 3; i++) {
        imu.specific_force_mps2(i) +=
            pImpl_->config_.accel_noise_mg_per_sqrt_hz * 1e-3 * 9.81 *
            pImpl_->normal_dist_(pImpl_->rng_) / std::sqrt(dt);
    }

    // Add bias and noise to gyroscope
    imu.angular_rate_rps = true_angular_rate +
        pImpl_->accumulated_error_.gyro_bias_error_rps;
    for (int i = 0; i < 3; i++) {
        imu.angular_rate_rps(i) +=
            pImpl_->config_.gyro_noise_deg_per_sqrt_hr * M_PI / 180.0 / 60.0 *
            pImpl_->normal_dist_(pImpl_->rng_) / std::sqrt(dt);
    }

    imu.temperature_c = pImpl_->config_.temperature_celsius;
    imu.data_valid = true;
    imu.status_flags = 0;

    return imu;
}

std::vector<GPSDenialConditionSimulator::SatelliteSignal>
GPSDenialConditionSimulator::simulateSatelliteConstellation(
    const Eigen::Vector3d& receiver_position_ecef) {

    std::vector<SatelliteSignal> satellites;

    // Simulate 32 GPS satellites with varying visibility
    for (uint8_t prn = 1; prn <= 32; prn++) {
        SatelliteSignal sat;
        sat.prn = prn;

        // Generate pseudo random but consistent positions for each PRN
        double phase = prn * 2.0 * M_PI / 32.0 + 0.3;
        sat.azimuth_deg = fmod(prn * 360.0 / 32.0 + 15.0, 360.0);
        sat.elevation_deg = 15.0 + (prn % 6) * 12.0;

        // Check visibility based on elevation mask
        sat.signal_valid = (sat.elevation_deg >= 5.0);

        // Apply scenario specific effects
        if (pImpl_->denial_active_) {
            switch (pImpl_->active_scenario_.denial_type) {
                case GPSDenialType::COMPLETE_OUTAGE:
                case GPSDenialType::SUDDEN_LOSS:
                    sat.signal_valid = false;
                    break;

                case GPSDenialType::PARTIAL_OUTAGE:
                    sat.signal_valid = (prn <= pImpl_->active_scenario_.satellites_remaining);
                    break;

                case GPSDenialType::JAMMING_ATTACK:
                    sat.signal_valid = false;
                    break;

                case GPSDenialType::ANTENNA_OBSTRUCTION:
                    // Only high elevation satellites visible
                    sat.signal_valid = (sat.elevation_deg >= 45.0);
                    break;

                case GPSDenialType::IONOSPHERIC_SCINTILLATION:
                    // Random signal fading
                    sat.signal_valid = (pImpl_->uniform_dist_(pImpl_->rng_) > 0.3);
                    break;

                default:
                    break;
            }
        }

        if (sat.signal_valid) {
            // Calculate signal strength based on elevation
            sat.signal_strength_db_hz = 45.0 - (90.0 - sat.elevation_deg) * 0.2;

            // Apply attenuation
            if (pImpl_->denial_active_) {
                auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - pImpl_->denial_start_time_);
                sat.signal_strength_db_hz -= pImpl_->calculateSignalAttenuation(elapsed);
            }

            // Check if signal is below acquisition threshold
            if (sat.signal_strength_db_hz < 28.0) {
                sat.signal_valid = false;
            }

            // Measurement errors
            double range_sigma = 5.0;  // meters
            if (pImpl_->denial_active_ &&
                pImpl_->active_scenario_.denial_type == GPSDenialType::MULTIPATH_EXTREME) {
                range_sigma = 20.0;  // Increased errors in multipath
            }
            sat.pseudorange_error_m = range_sigma * pImpl_->normal_dist_(pImpl_->rng_);
            sat.range_rate_error_ms = 0.1 * pImpl_->normal_dist_(pImpl_->rng_);
        }

        satellites.push_back(sat);
    }

    return satellites;
}

GPSDenialConditionSimulator::AccumulatedINSError
GPSDenialConditionSimulator::getAccumulatedINSError() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->accumulated_error_;
}

void GPSDenialConditionSimulator::setDenialStartCallback(DenialStartCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->denial_start_callback_ = callback;
}

void GPSDenialConditionSimulator::setDenialEndCallback(DenialEndCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->denial_end_callback_ = callback;
}

void GPSDenialConditionSimulator::setIntermittentToggleCallback(IntermittentToggleCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->intermittent_callback_ = callback;
}

//=============================================================================
// GPSDeniedConditionTestingFramework Implementation
//=============================================================================

class GPSDeniedConditionTestingFramework::Impl {
public:
    GPSDenialConditionSimulator simulator_;
    TestExecutionConfig test_config_;
    TestProgressCallback progress_callback_;
    EstimatorSampleDriver estimator_sample_driver_;

    GPSINSTightlyCoupledIntegration* system_under_test_{nullptr};
    ap::sensors::fault_injection::SensorFaultInjectionEngine* fault_engine_{nullptr};

    mutable std::mutex mutex_;
    bool initialized_{false};

    void driveEstimatorSample(EstimatorMeasurementPhase phase) {
        if (estimator_sample_driver_ && system_under_test_ != nullptr) {
            estimator_sample_driver_(*system_under_test_, phase,
                                     std::chrono::steady_clock::now());
        }
    }

    std::chrono::steady_clock::time_point reference_start_time_{};

    static double quaternionDifferenceDegrees(
        const Eigen::Quaterniond& lhs, const Eigen::Quaterniond& rhs) {
        return lhs.normalized().angularDistance(rhs.normalized()) * 180.0 / M_PI;
    }

    static bool hasFiniteEstimate(const GPSINSNavigationSolution& solution) {
        const double attitude_norm = solution.attitude_quaternion.norm();
        return solution.position_ecef_m.allFinite() &&
            solution.velocity_ecef_ms.allFinite() &&
            solution.attitude_quaternion.coeffs().allFinite() &&
            std::isfinite(attitude_norm) && attitude_norm > 1e-8 &&
            std::isfinite(solution.time_since_last_gps_s) &&
            solution.time_since_last_gps_s >= 0.0;
    }

    static bool hasFreshTimestamp(
        std::chrono::steady_clock::time_point timestamp,
        std::chrono::steady_clock::time_point now) {
        if (timestamp == std::chrono::steady_clock::time_point{}) {
            return false;
        }
        return timestamp <= now && now - timestamp <= std::chrono::milliseconds{200};
    }

    bool measureErrors(
        const GPSINSNavigationSolution& solution,
        double& position_error_m,
        double& velocity_error_ms,
        double& attitude_error_deg) const {
        const auto& attitude = test_config_.synthetic_reference_attitude;
        if (!test_config_.use_synthetic_trajectory || solution.timestamp < reference_start_time_ ||
            !std::isfinite(attitude.norm()) || attitude.norm() <= 1e-8) {
            return false;
        }

        const double elapsed = std::chrono::duration<double>(
            solution.timestamp - reference_start_time_).count();
        const auto& velocity = test_config_.synthetic_reference_velocity_ecef_ms;
        const Eigen::Vector3d position =
            test_config_.synthetic_reference_position_ecef_m + velocity * elapsed;
        position_error_m = (solution.position_ecef_m - position).norm();
        velocity_error_ms = (solution.velocity_ecef_ms - velocity).norm();
        attitude_error_deg = quaternionDifferenceDegrees(solution.attitude_quaternion, attitude);
        return std::isfinite(position_error_m) && std::isfinite(velocity_error_ms) &&
            std::isfinite(attitude_error_deg);
    }

    GPSDenialTestResult::DetectionMetrics measureDetection(
        const GPSDenialScenario& scenario,
        std::chrono::steady_clock::time_point denial_start) {

        GPSDenialTestResult::DetectionMetrics metrics;
        if (system_under_test_ == nullptr) {
            return metrics;
        }
        auto detection_start = std::chrono::steady_clock::now();
        auto timeout = detection_start + test_config_.detection_measurement_window;

        while (std::chrono::steady_clock::now() < timeout) {
            driveEstimatorSample(EstimatorMeasurementPhase::GPS_DENIED);
            auto solution = system_under_test_->getNavigationSolution();
            const auto observed_at = std::chrono::steady_clock::now();
            if (solution.integration_state == GPSINSIntegrationState::GPS_OUTAGE &&
                solution.solution_valid && hasFiniteEstimate(solution) &&
                hasFreshTimestamp(solution.timestamp, observed_at) &&
                solution.timestamp >= denial_start) {
                metrics.outage_detected = true;
                metrics.detection_latency = std::chrono::duration_cast<std::chrono::microseconds>(
                    solution.timestamp - denial_start);
                metrics.state_after_detection = solution.integration_state;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        metrics.detection_within_requirement =
            metrics.outage_detected &&
            metrics.detection_latency <= std::chrono::microseconds(
                scenario.expected_detection_time.count() * 1000);

        return metrics;
    }

    GPSDenialTestResult::INSOnlyPerformance measureINSPerformance(
        std::chrono::milliseconds measurement_duration,
        std::chrono::steady_clock::time_point baseline_timestamp,
        std::chrono::steady_clock::time_point& last_sample_timestamp,
        std::optional<Eigen::Quaterniond>& last_outage_attitude) {

        GPSDenialTestResult::INSOnlyPerformance perf;
        auto start_time = std::chrono::steady_clock::now();
        double max_pos_err = 0.0;
        double max_vel_err = 0.0;
        double max_att_err = 0.0;
        double first_position_error = 0.0;
        double first_velocity_error = 0.0;
        double first_attitude_error = 0.0;
        std::chrono::steady_clock::time_point first_sample_timestamp{};
        const auto sample_period = test_config_.simulation_timestep;
        auto next_release = start_time;
        if (sample_period.count() <= 0 || measurement_duration < sample_period) return perf;

        while (std::chrono::steady_clock::now() - start_time < measurement_duration) {
            driveEstimatorSample(EstimatorMeasurementPhase::GPS_DENIED);
            const auto solution = system_under_test_->getNavigationSolution();
            const auto sampled_at = std::chrono::steady_clock::now();
            const auto availability = simulator_.getGPSAvailability();
            const bool expected_outage = !availability.gps_available;
            const bool state_matches = expected_outage
                ? solution.integration_state == GPSINSIntegrationState::GPS_OUTAGE
                : solution.integration_state == GPSINSIntegrationState::GPS_OUTAGE ||
                  solution.integration_state == GPSINSIntegrationState::DEGRADED ||
                  solution.integration_state == GPSINSIntegrationState::NAVIGATION;

            if (!solution.solution_valid || !hasFiniteEstimate(solution) || !state_matches ||
                !hasFreshTimestamp(solution.timestamp, sampled_at) ||
                solution.timestamp <= last_sample_timestamp) {
                return perf;
            }

            double pos_err = 0.0;
            double vel_err = 0.0;
            double att_err = 0.0;
            if (!measureErrors(solution, pos_err, vel_err, att_err)) {
                return perf;
            }

            if (perf.measurement_sample_count == 0) {
                first_position_error = pos_err;
                first_velocity_error = vel_err;
                first_attitude_error = att_err;
                first_sample_timestamp = solution.timestamp;
            }

            max_pos_err = std::max(max_pos_err, pos_err);
            max_vel_err = std::max(max_vel_err, vel_err);
            max_att_err = std::max(max_att_err, att_err);
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                solution.timestamp - baseline_timestamp);
            perf.position_error_history.emplace_back(elapsed, pos_err);
            perf.velocity_error_history.emplace_back(elapsed, vel_err);
            ++perf.measurement_sample_count;
            last_sample_timestamp = solution.timestamp;
            last_outage_attitude = solution.attitude_quaternion.normalized();

            next_release += sample_period;
            const auto now = std::chrono::steady_clock::now();
            while (next_release <= now) {
                next_release += sample_period;
            }
            std::this_thread::sleep_until(std::min(next_release, start_time + measurement_duration));
        }

        const auto required_samples = static_cast<std::size_t>(std::max<std::int64_t>(
            2, measurement_duration.count() / sample_period.count()));
        perf.measurement_data_available =
            perf.measurement_sample_count >= required_samples;
        perf.max_position_error_m = max_pos_err;
        perf.max_velocity_error_ms = max_vel_err;
        perf.max_attitude_error_deg = max_att_err;

        const double elapsed_minutes = perf.measurement_sample_count > 1
            ? std::chrono::duration<double, std::ratio<60>>(
                last_sample_timestamp - first_sample_timestamp).count()
            : 0.0;
        if (elapsed_minutes > 0) {
            perf.position_drift_rate_m_per_min =
                std::abs(max_pos_err - first_position_error) / elapsed_minutes;
            perf.velocity_drift_rate_ms_per_min =
                std::abs(max_vel_err - first_velocity_error) / elapsed_minutes;
            perf.heading_drift_rate_deg_per_min =
                std::abs(max_att_err - first_attitude_error) / elapsed_minutes;
        }

        // Estimate time until degraded based on drift rate
        if (perf.position_drift_rate_m_per_min > 0) {
            const double seconds = 60.0 * test_config_.position_error_tolerance_m /
                perf.position_drift_rate_m_per_min;
            if (seconds >= 0.0 && seconds < static_cast<double>(std::chrono::seconds::max().count())) {
                perf.time_until_degraded = std::chrono::duration_cast<std::chrono::seconds>(
                    std::chrono::duration<double>(seconds));
            }
        }

        return perf;
    }

    void measureReacquisition(
        GPSDenialTestResult& result,
        std::chrono::steady_clock::time_point last_sample_timestamp,
        const std::optional<Eigen::Quaterniond>& last_outage_attitude) {

        auto& metrics = result.reacquisition;
        metrics.outage_sample_count = result.ins_performance.measurement_sample_count;
        simulator_.stopDenialScenario();
        const auto window = test_config_.reacquisition_measurement_window;
        if (!metrics.pre_denial_measurement_available ||
            !result.ins_performance.measurement_data_available ||
            !last_outage_attitude || window.count() <= 0) {
            return;
        }

        const auto start = std::chrono::steady_clock::now();
        const auto timeout = start + test_config_.reacquisition_timeout;
        const auto sample_period = test_config_.simulation_timestep;
        const auto tolerance = test_config_.attitude_error_tolerance_deg;
        auto next_release = start;
        auto previous_attitude = *last_outage_attitude;
        std::chrono::steady_clock::time_point end{};
        std::size_t stable_samples = 0;

        while (std::chrono::steady_clock::now() < timeout) {
            driveEstimatorSample(EstimatorMeasurementPhase::REACQUISITION);
            const auto solution = system_under_test_->getNavigationSolution();
            const auto now = std::chrono::steady_clock::now();
            const bool fresh_navigation =
                solution.integration_state == GPSINSIntegrationState::NAVIGATION &&
                solution.solution_valid && hasFiniteEstimate(solution) &&
                hasFreshTimestamp(solution.timestamp, now) &&
                solution.timestamp > last_sample_timestamp && solution.timestamp >= start &&
                solution.num_satellites_used >= 4 &&
                solution.time_since_last_gps_s <=
                    std::chrono::duration<double>(solution.timestamp - start).count();
            if (now > timeout || (!fresh_navigation && metrics.gps_reacquired)) {
                return;
            }
            if (fresh_navigation) {
                if (!metrics.gps_reacquired) {
                    if (!measureErrors(solution, metrics.position_error_at_reacquisition_m,
                                       metrics.velocity_error_at_reacquisition_ms,
                                       metrics.attitude_error_at_reacquisition_deg)) {
                        return;
                    }
                    // Capture diagnostics from the same fix as the recovery errors.
                    auto& health = result.filter_health;
                    const auto covariance = system_under_test_->getStateCovariance();
                    health.innovation_chi_squared = solution.innovation_chi_squared;
                    health.innovation_consistent = system_under_test_->isHealthy();
                    health.covariance_trace = covariance.trace();
                    health.filter_numerically_stable = covariance.allFinite() &&
                        (covariance.diagonal().array() >= 0.0).all() &&
                        std::isfinite(health.innovation_chi_squared);
                    health.covariance_bounded = health.filter_numerically_stable &&
                        solution.position_uncertainty_m.maxCoeff() < GPSINSConfig::MAX_POSITION_ERROR_M &&
                        solution.velocity_uncertainty_ms.maxCoeff() < GPSINSConfig::MAX_VELOCITY_ERROR_MS &&
                        solution.attitude_uncertainty_rad.maxCoeff() * 180.0 / M_PI <=
                            GPSINSConfig::MAX_ATTITUDE_ERROR_DEG;
                    health.measurement_data_available = true;
                    metrics.gps_reacquired = true;
                    metrics.reacquisition_time =
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            solution.timestamp - start);
                    metrics.satellites_used_at_reacquisition = solution.num_satellites_used;
                    end = solution.timestamp + window;
                }

                // Measure both the excursion from the outage and any step between fixes.
                const auto& attitude = solution.attitude_quaternion;
                const double transient = std::max(
                    quaternionDifferenceDegrees(*last_outage_attitude, attitude),
                    quaternionDifferenceDegrees(previous_attitude, attitude));
                metrics.max_transient_attitude_deg =
                    std::max(metrics.max_transient_attitude_deg, transient);
                ++metrics.post_reacquisition_sample_count;
                if (transient > tolerance) {
                    stable_samples = 0;
                    metrics.convergence_time = std::chrono::microseconds{0};
                } else if (++stable_samples == 2) {
                    metrics.convergence_time = std::chrono::duration_cast<std::chrono::microseconds>(
                        solution.timestamp - start);
                }
                previous_attitude = attitude;
                last_sample_timestamp = solution.timestamp;
                if (solution.timestamp >= end) {
                    const auto intervals = (window.count() - 1) / sample_period.count() + 1;
                    metrics.measurement_data_available = metrics.post_reacquisition_sample_count >=
                        static_cast<std::size_t>(intervals + 1);
                    metrics.smooth_transition = metrics.measurement_data_available &&
                        metrics.max_transient_attitude_deg <= tolerance;
                    return;
                }
            }
            next_release += sample_period;
            if (next_release <= now) return;
            std::this_thread::sleep_until(std::min(timeout, next_release));
        }
    }
};

GPSDeniedConditionTestingFramework::GPSDeniedConditionTestingFramework()
    : pImpl_(std::make_unique<Impl>()) {
}

GPSDeniedConditionTestingFramework::~GPSDeniedConditionTestingFramework() {
    shutdown();
}

ap::StatusCode GPSDeniedConditionTestingFramework::initialize() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    GPSDenialConditionSimulator::SimulatorConfig sim_config;
    if (!pImpl_->simulator_.initialize(sim_config)) {
        return ap::StatusCode::ERROR_NOT_INITIALIZED;
    }

    pImpl_->initialized_ = true;
    return ap::StatusCode::OK;
}

void GPSDeniedConditionTestingFramework::shutdown() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->simulator_.shutdown();
    pImpl_->initialized_ = false;
}

void GPSDeniedConditionTestingFramework::registerSystemUnderTest(
    GPSINSTightlyCoupledIntegration* system) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->system_under_test_ = system;
}

void GPSDeniedConditionTestingFramework::registerFaultInjectionEngine(
    ap::sensors::fault_injection::SensorFaultInjectionEngine* engine) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->fault_engine_ = engine;
}

// Static scenario creation methods
GPSDenialScenario GPSDeniedConditionTestingFramework::createCompleteOutageScenario(
    std::chrono::milliseconds duration) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_COMPLETE_OUTAGE";
    scenario.description = "Complete loss of all GPS satellite signals";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.duration = duration;
    scenario.signal_attenuation_db = 100.0;
    scenario.satellites_remaining = 0;
    scenario.expected_detection_time = std::chrono::milliseconds{200};
    scenario.expected_alert_time = std::chrono::milliseconds{500};
    scenario.max_acceptable_drift_rate_m_per_min = 50.0;
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-07", "PR-SIF-05", "SR-FCC-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createPartialOutageScenario(
    uint8_t satellites_remaining) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_PARTIAL_OUTAGE_" + std::to_string(satellites_remaining) + "_SATS";
    scenario.description = "Partial GPS outage with " + std::to_string(satellites_remaining) +
                          " satellites remaining";
    scenario.denial_type = GPSDenialType::PARTIAL_OUTAGE;
    scenario.duration = std::chrono::milliseconds{60000};
    scenario.satellites_remaining = satellites_remaining;
    scenario.expected_detection_time = std::chrono::milliseconds{300};
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createIntermittentOutageScenario(
    std::chrono::milliseconds on_period,
    std::chrono::milliseconds off_period) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_INTERMITTENT";
    scenario.description = "Intermittent GPS outage with " +
                          std::to_string(on_period.count()) + "ms on / " +
                          std::to_string(off_period.count()) + "ms off";
    scenario.denial_type = GPSDenialType::INTERMITTENT_OUTAGE;
    scenario.duration = std::chrono::milliseconds{120000};
    scenario.on_period = on_period;
    scenario.off_period = off_period;
    scenario.availability_ratio = static_cast<double>(on_period.count()) /
                                  (on_period.count() + off_period.count());
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-05"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createGradualDegradationScenario(
    std::chrono::milliseconds ramp_time) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_GRADUAL_DEGRADATION";
    scenario.description = "Gradual GPS signal degradation over " +
                          std::to_string(ramp_time.count() / 1000) + " seconds";
    scenario.denial_type = GPSDenialType::GRADUAL_DEGRADATION;
    scenario.duration = std::chrono::milliseconds{90000};
    scenario.ramp_time = ramp_time;
    scenario.signal_attenuation_db = 60.0;
    scenario.expected_detection_time = std::chrono::milliseconds{500};
    scenario.traced_requirements = {"VR-SIF-04", "PR-SIF-05"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createJammingScenario(
    double jamming_power_db) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_JAMMING_ATTACK";
    scenario.description = "GPS jamming attack with " + std::to_string(jamming_power_db) +
                          " dB interference";
    scenario.denial_type = GPSDenialType::JAMMING_ATTACK;
    scenario.duration = std::chrono::milliseconds{30000};
    scenario.signal_attenuation_db = jamming_power_db;
    scenario.expected_detection_time = std::chrono::milliseconds{100};
    scenario.traced_requirements = {"VR-SIF-04", "SR-FCC-03"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createSpoofingScenario(
    double position_offset_m,
    double velocity_offset_ms) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_SPOOFING_ATTACK";
    scenario.description = "GPS spoofing with " + std::to_string(position_offset_m) +
                          "m position offset";
    scenario.denial_type = GPSDenialType::SPOOFING_ATTACK;
    scenario.duration = std::chrono::milliseconds{60000};
    scenario.position_error_inject_m = position_offset_m;
    scenario.velocity_error_inject_ms = velocity_offset_ms;
    scenario.expected_detection_time = std::chrono::milliseconds{500};
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-06", "SR-FCC-03"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createIonosphericScintillationScenario(
    double scintillation_index) {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_IONOSPHERIC_SCINTILLATION";
    scenario.description = "Ionospheric scintillation with S4 index " +
                          std::to_string(scintillation_index);
    scenario.denial_type = GPSDenialType::IONOSPHERIC_SCINTILLATION;
    scenario.duration = std::chrono::milliseconds{180000};
    scenario.signal_attenuation_db = scintillation_index * 20.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createUrbanCanyonScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_URBAN_CANYON";
    scenario.description = "Extreme multipath in urban canyon environment";
    scenario.denial_type = GPSDenialType::MULTIPATH_EXTREME;
    scenario.duration = std::chrono::milliseconds{60000};
    scenario.satellites_remaining = 5;
    scenario.altitude_ft = 2000.0;
    scenario.ground_speed_knots = 180.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

// Flight phase specific scenarios
GPSDenialScenario GPSDeniedConditionTestingFramework::createApproachPhaseOutageScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_APPROACH_OUTAGE";
    scenario.description = "GPS outage during instrument approach phase";
    scenario.denial_type = GPSDenialType::SUDDEN_LOSS;
    scenario.flight_phase = "APPROACH";
    scenario.duration = std::chrono::milliseconds{30000};
    scenario.altitude_ft = 3000.0;
    scenario.ground_speed_knots = 140.0;
    scenario.expected_detection_time = std::chrono::milliseconds{100};
    scenario.expected_alert_time = std::chrono::milliseconds{200};
    scenario.max_acceptable_drift_rate_m_per_min = 20.0;  // Stricter during approach
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-07", "SR-FCC-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createTakeoffPhaseOutageScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_TAKEOFF_OUTAGE";
    scenario.description = "GPS outage during takeoff phase";
    scenario.denial_type = GPSDenialType::SUDDEN_LOSS;
    scenario.flight_phase = "TAKEOFF";
    scenario.duration = std::chrono::milliseconds{20000};
    scenario.altitude_ft = 1000.0;
    scenario.ground_speed_knots = 160.0;
    scenario.expected_detection_time = std::chrono::milliseconds{100};
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createCruisePhaseOutageScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_CRUISE_OUTAGE";
    scenario.description = "GPS outage during cruise phase";
    scenario.denial_type = GPSDenialType::COMPLETE_OUTAGE;
    scenario.flight_phase = "CRUISE";
    scenario.duration = std::chrono::milliseconds{300000};  // 5 minutes
    scenario.altitude_ft = 35000.0;
    scenario.ground_speed_knots = 450.0;
    scenario.max_acceptable_drift_rate_m_per_min = 100.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDeniedConditionTestingFramework::createLandingPhaseOutageScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_LANDING_OUTAGE";
    scenario.description = "GPS outage during final landing phase";
    scenario.denial_type = GPSDenialType::SUDDEN_LOSS;
    scenario.flight_phase = "LANDING";
    scenario.duration = std::chrono::milliseconds{15000};
    scenario.altitude_ft = 200.0;
    scenario.ground_speed_knots = 130.0;
    scenario.expected_detection_time = std::chrono::milliseconds{50};
    scenario.expected_alert_time = std::chrono::milliseconds{100};
    scenario.max_acceptable_drift_rate_m_per_min = 10.0;  // Very strict during landing
    scenario.traced_requirements = {"VR-SIF-04", "FR-SIF-07", "SR-FCC-04"};
    return scenario;
}

GPSDenialTestResult GPSDeniedConditionTestingFramework::executeTest(
    const GPSDenialScenario& scenario) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    GPSDenialTestResult result;
    result.scenario_id = scenario.scenario_id;
    result.test_id = scenario.scenario_id + "_" +
                     std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    result.execution_time = std::chrono::system_clock::now();

    GPSINSNavigationSolution baseline_solution{};
    pImpl_->driveEstimatorSample(
        GPSDeniedConditionTestingFramework::EstimatorMeasurementPhase::PRE_DENIAL);
    if (pImpl_->system_under_test_ != nullptr) {
        baseline_solution = pImpl_->system_under_test_->getNavigationSolution();
    }

    // Only the time origin comes from the estimator. The configured trajectory
    // supplies the reference position, velocity and attitude independently.
    auto& recovery = result.reacquisition;
    pImpl_->reference_start_time_ = baseline_solution.timestamp;
    recovery.pre_denial_measurement_available =
        pImpl_->system_under_test_ != nullptr &&
        baseline_solution.integration_state == GPSINSIntegrationState::NAVIGATION &&
        baseline_solution.solution_valid && pImpl_->hasFiniteEstimate(baseline_solution) &&
        pImpl_->hasFreshTimestamp(baseline_solution.timestamp, std::chrono::steady_clock::now()) &&
        pImpl_->measureErrors(baseline_solution, recovery.pre_denial_position_error_m,
            recovery.pre_denial_velocity_error_ms, recovery.pre_denial_attitude_error_deg);

    // Report progress
    if (pImpl_->progress_callback_) {
        pImpl_->progress_callback_(scenario, 0.0, "Starting GPS denial scenario");
    }

    // Start the denial scenario
    const auto denial_start = std::chrono::steady_clock::now();
    const bool denial_started = pImpl_->simulator_.startDenialScenario(scenario);

    if (pImpl_->progress_callback_) {
        pImpl_->progress_callback_(scenario, 10.0, "Measuring detection performance");
    }

    // Measure detection performance
    if (denial_started) {
        result.detection = pImpl_->measureDetection(scenario, denial_start);
    }

    if (pImpl_->progress_callback_) {
        pImpl_->progress_callback_(scenario, 30.0, "Measuring INS only performance");
    }

    // Measure INS performance during outage
    const bool duration_supported = scenario.duration.count() > 0 &&
        scenario.duration <= pImpl_->test_config_.max_test_duration;
    auto last_sample_timestamp = baseline_solution.timestamp;
    std::optional<Eigen::Quaterniond> last_outage_attitude;
    if (denial_started && duration_supported && recovery.pre_denial_measurement_available) {
        result.ins_performance = pImpl_->measureINSPerformance(
            scenario.duration, baseline_solution.timestamp,
            last_sample_timestamp, last_outage_attitude);
    }

    if (pImpl_->progress_callback_) {
        pImpl_->progress_callback_(scenario, 70.0, "Measuring reacquisition performance");
    }

    // Measure reacquisition performance
    pImpl_->measureReacquisition(result, last_sample_timestamp, last_outage_attitude);

    // Determine pass/fail
    result.test_passed =
        result.detection.detection_within_requirement &&
        result.ins_performance.measurement_data_available &&
        (result.ins_performance.position_drift_rate_m_per_min <=
            scenario.max_acceptable_drift_rate_m_per_min) &&
        result.reacquisition.gps_reacquired &&
        result.reacquisition.measurement_data_available &&
        result.reacquisition.smooth_transition &&
        result.reacquisition.position_error_at_reacquisition_m <
            pImpl_->test_config_.position_error_tolerance_m &&
        result.reacquisition.velocity_error_at_reacquisition_ms <
            pImpl_->test_config_.velocity_error_tolerance_ms &&
        result.reacquisition.attitude_error_at_reacquisition_deg <=
            pImpl_->test_config_.attitude_error_tolerance_deg;

    // Record satisfied requirements
    for (const auto& req : scenario.traced_requirements) {
        if (result.test_passed) {
            result.satisfied_requirements.push_back(req);
        } else {
            result.unsatisfied_requirements.push_back(req);
        }
    }

    // Record failure reasons
    if (!result.detection.outage_detected) {
        result.failure_reasons.push_back("No valid GPS outage observation within the detection window");
    } else if (!result.detection.detection_within_requirement) {
        result.failure_reasons.push_back(
            "Detection time " + std::to_string(result.detection.detection_latency.count() / 1000) +
            "ms exceeded requirement " + std::to_string(scenario.expected_detection_time.count()) + "ms");
    }
    if (!recovery.pre_denial_measurement_available) {
        result.failure_reasons.push_back(
            "Pre denial estimator or independent reference measurement was unavailable");
    }
    if (!duration_supported) {
        result.failure_reasons.push_back("Requested GPS denial duration is outside the test window");
    } else if (!result.ins_performance.measurement_data_available) {
        result.failure_reasons.push_back(
            "Estimator measurements during GPS denial were unavailable or time misaligned");
    }
    if (result.ins_performance.position_drift_rate_m_per_min >
        scenario.max_acceptable_drift_rate_m_per_min) {
        result.failure_reasons.push_back(
            "Position drift rate " + std::to_string(result.ins_performance.position_drift_rate_m_per_min) +
            "m/min exceeded maximum " + std::to_string(scenario.max_acceptable_drift_rate_m_per_min) + "m/min");
    }
    if (!result.reacquisition.gps_reacquired) {
        result.failure_reasons.push_back("GPS reacquisition failed within timeout");
    }
    if (!result.reacquisition.measurement_data_available) {
        result.failure_reasons.push_back(
            "Reacquisition error measurements were unavailable or time misaligned");
    }
    if (result.reacquisition.measurement_data_available &&
        !result.reacquisition.smooth_transition) {
        result.failure_reasons.push_back(
            "Measured reacquisition attitude transient exceeded configured tolerance");
    }
    if (result.reacquisition.measurement_data_available &&
        result.reacquisition.attitude_error_at_reacquisition_deg >
            pImpl_->test_config_.attitude_error_tolerance_deg) {
        result.failure_reasons.push_back(
            "Measured reacquisition attitude error exceeded configured tolerance");
    }
    if (result.reacquisition.measurement_data_available &&
        result.reacquisition.position_error_at_reacquisition_m >=
            pImpl_->test_config_.position_error_tolerance_m) {
        result.failure_reasons.push_back(
            "Measured reacquisition position error exceeded configured tolerance");
    }
    if (result.reacquisition.measurement_data_available &&
        result.reacquisition.velocity_error_at_reacquisition_ms >=
            pImpl_->test_config_.velocity_error_tolerance_ms) {
        result.failure_reasons.push_back(
            "Measured reacquisition velocity error exceeded configured tolerance");
    }

    if (pImpl_->progress_callback_) {
        pImpl_->progress_callback_(scenario, 100.0,
            result.test_passed ? "Test PASSED" : "Test FAILED");
    }

    return result;
}

std::vector<GPSDenialTestResult> GPSDeniedConditionTestingFramework::executeBatchTests(
    const std::vector<GPSDenialScenario>& scenarios) {

    std::vector<GPSDenialTestResult> results;
    results.reserve(scenarios.size());

    for (const auto& scenario : scenarios) {
        results.push_back(executeTest(scenario));
    }

    return results;
}

GPSDeniedConditionTestingFramework::CertificationTestSuite
GPSDeniedConditionTestingFramework::createDO178CTestSuite(const std::string& dal_level) {
    CertificationTestSuite suite;
    suite.suite_id = "DO178C_GPS_DENIAL_" + dal_level;
    suite.dal_level = dal_level;

    // Add scenarios based on DAL level requirements
    suite.scenarios.push_back(createCompleteOutageScenario());
    suite.scenarios.push_back(createPartialOutageScenario(3));
    suite.scenarios.push_back(createPartialOutageScenario(4));
    suite.scenarios.push_back(createIntermittentOutageScenario());
    suite.scenarios.push_back(createGradualDegradationScenario());

    if (dal_level == "A" || dal_level == "B") {
        // More stringent testing for higher DAL levels
        suite.scenarios.push_back(createJammingScenario());
        suite.scenarios.push_back(createSpoofingScenario());
        suite.scenarios.push_back(createApproachPhaseOutageScenario());
        suite.scenarios.push_back(createLandingPhaseOutageScenario());
        suite.scenarios.push_back(createIonosphericScintillationScenario());
        suite.scenarios.push_back(createUrbanCanyonScenario());
    }

    suite.target_requirements = {
        "VR-SIF-04", "FR-SIF-04", "FR-SIF-05", "FR-SIF-07",
        "PR-SIF-03", "PR-SIF-05", "SR-FCC-03", "SR-FCC-04"
    };

    return suite;
}

std::vector<GPSDenialTestResult> GPSDeniedConditionTestingFramework::executeCertificationSuite(
    const CertificationTestSuite& suite) {
    return executeBatchTests(suite.scenarios);
}

void GPSDeniedConditionTestingFramework::setTestExecutionConfig(const TestExecutionConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->test_config_ = config;
}

GPSDeniedConditionTestingFramework::TestExecutionConfig
GPSDeniedConditionTestingFramework::getTestExecutionConfig() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->test_config_;
}

void GPSDeniedConditionTestingFramework::setEstimatorSampleDriver(
    EstimatorSampleDriver driver) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->estimator_sample_driver_ = std::move(driver);
}

GPSDenialConditionSimulator* GPSDeniedConditionTestingFramework::getSimulator() {
    return &pImpl_->simulator_;
}

void GPSDeniedConditionTestingFramework::setTestProgressCallback(TestProgressCallback callback) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->progress_callback_ = callback;
}

std::vector<GPSDeniedConditionTestingFramework::RequirementValidation>
GPSDeniedConditionTestingFramework::validateResults(
    const std::vector<GPSDenialTestResult>& results) {

    std::vector<RequirementValidation> validations;

    const bool all_detected = !results.empty() &&
        std::all_of(results.begin(), results.end(), [](const GPSDenialTestResult& result) {
            return result.detection.outage_detected;
        });

    // VR-SIF-04: GPS denied sensor fusion performance
    {
        RequirementValidation val;
        val.requirement_id = "VR-SIF-04";
        val.requirement_text = "Testing shall verify sensor fusion algorithm performance under GPS denied conditions";
        val.satisfied = all_detected && std::all_of(results.begin(), results.end(),
            [](const GPSDenialTestResult& r) {
                return r.test_passed && r.ins_performance.measurement_data_available &&
                    r.reacquisition.pre_denial_measurement_available &&
                    r.reacquisition.gps_reacquired && r.reacquisition.measurement_data_available &&
                    r.reacquisition.smooth_transition;
            });
        val.evidence = "Executed " + std::to_string(results.size()) + " GPS denial scenarios";
        validations.push_back(val);
    }

    // PR-SIF-05: 200ms detection time
    {
        RequirementValidation val;
        val.requirement_id = "PR-SIF-05";
        val.requirement_text = "Flag invalid or spurious sensor data within 200ms of occurrence";
        double worst_detection = 0;
        for (const auto& r : results) {
            worst_detection = std::max(worst_detection,
                static_cast<double>(r.detection.detection_latency.count()) / 1000.0);
        }
        val.measured_value = worst_detection;
        val.required_value = 200.0;
        val.measurement_unit = "ms";
        val.satisfied = all_detected && worst_detection <= 200.0;
        validations.push_back(val);
    }

    // SR-FCC-03: 100ms discrepancy detection
    {
        RequirementValidation val;
        val.requirement_id = "SR-FCC-03";
        val.requirement_text = "Detect input data discrepancies within 100ms of occurrence";
        double worst_detection = 0;
        for (const auto& r : results) {
            if (r.detection.outage_detected) {
                worst_detection = std::max(worst_detection,
                    static_cast<double>(r.detection.detection_latency.count()) / 1000.0);
            }
        }
        val.measured_value = worst_detection;
        val.required_value = 100.0;
        val.measurement_unit = "ms";
        val.satisfied = all_detected && worst_detection <= 100.0;
        validations.push_back(val);
    }

    // SR-FCC-04: Automatic fallback mode switch
    {
        RequirementValidation val;
        val.requirement_id = "SR-FCC-04";
        val.requirement_text = "Automatically switch to fallback mode when sensor discrepancies detected";
        val.satisfied = all_detected && std::all_of(results.begin(), results.end(),
            [](const GPSDenialTestResult& r) {
                return r.detection.outage_detected &&
                       r.detection.state_after_detection == GPSINSIntegrationState::GPS_OUTAGE;
            });
        validations.push_back(val);
    }

    return validations;
}

void GPSDeniedConditionTestingFramework::generateCertificationReport(
    const std::vector<GPSDenialTestResult>& results,
    const std::string& output_path) {

    Json::Value report;
    report["report_type"] = "GPS_DENIAL_CERTIFICATION_REPORT";
    report["generation_date"] = static_cast<Json::Int64>(std::chrono::system_clock::now().time_since_epoch().count());
    report["dal_requirements"] = "DO-178C Section 6.4.3";

    // Summary
    auto stats = computeAggregateStatistics(results);
    report["summary"]["total_tests"] = stats.total_tests_executed;
    report["summary"]["passed"] = stats.tests_passed;
    report["summary"]["failed"] = stats.tests_failed;
    report["summary"]["pass_rate"] = stats.pass_rate;

    // Detection performance
    report["detection"]["average_time_ms"] = stats.average_detection_time_ms;
    report["detection"]["worst_case_time_ms"] = stats.worst_case_detection_time_ms;
    report["detection"]["success_rate"] = stats.detection_success_rate;

    // INS performance
    report["ins_performance"]["average_drift_m_per_min"] = stats.average_drift_rate_m_per_min;
    report["ins_performance"]["worst_case_drift_m_per_min"] = stats.worst_case_drift_rate_m_per_min;

    // Reacquisition performance
    report["reacquisition"]["average_time_ms"] = stats.average_reacquisition_time_ms;
    report["reacquisition"]["success_rate"] = stats.reacquisition_success_rate;

    // Requirements validation
    auto validations = validateResults(results);
    for (const auto& val : validations) {
        Json::Value req;
        req["id"] = val.requirement_id;
        req["text"] = val.requirement_text;
        req["satisfied"] = val.satisfied;
        if (val.measured_value != 0.0) {
            req["measured"] = val.measured_value;
            req["required"] = val.required_value;
            req["unit"] = val.measurement_unit;
        }
        report["requirements"].append(req);
    }

    // Write report
    std::ofstream file(output_path);
    if (file.is_open()) {
        Json::StreamWriterBuilder builder;
        builder["indentation"] = "  ";
        file << Json::writeString(builder, report);
        file.close();
    }
}

void GPSDeniedConditionTestingFramework::generateRequirementsTraceabilityMatrix(
    const std::vector<GPSDenialTestResult>& results,
    const std::string& output_path) {

    std::ofstream file(output_path);
    if (!file.is_open()) return;

    file << "# GPS Denial Testing Requirements Traceability Matrix\n\n";
    file << "| Requirement | Description | Test Scenarios | Status |\n";
    file << "|------------|-------------|----------------|--------|\n";

    std::map<std::string, std::vector<std::string>> req_to_tests;
    std::map<std::string, bool> req_satisfied;

    for (const auto& result : results) {
        for (const auto& req : result.satisfied_requirements) {
            req_to_tests[req].push_back(result.scenario_id);
            req_satisfied[req] = true;
        }
        for (const auto& req : result.unsatisfied_requirements) {
            req_to_tests[req].push_back(result.scenario_id);
            req_satisfied[req] = false;
        }
    }

    for (const auto& [req, tests] : req_to_tests) {
        file << "| " << req << " | GPS denial verification | ";
        for (size_t i = 0; i < tests.size(); i++) {
            if (i > 0) file << ", ";
            file << tests[i];
        }
        file << " | " << (req_satisfied[req] ? "PASS" : "FAIL") << " |\n";
    }

    file.close();
}

void GPSDeniedConditionTestingFramework::generateTestCoverageReport(
    const std::vector<GPSDenialTestResult>& results,
    const std::string& output_path) {

    auto stats = computeAggregateStatistics(results);

    std::ofstream file(output_path);
    if (!file.is_open()) return;

    file << "# GPS Denial Test Coverage Report\n\n";
    file << "## Summary\n";
    file << "Total Tests: " << stats.total_tests_executed << "\n";
    file << "Passed: " << stats.tests_passed << "\n";
    file << "Failed: " << stats.tests_failed << "\n";
    file << "Pass Rate: " << std::fixed << std::setprecision(1) << (stats.pass_rate * 100) << "%\n\n";

    file << "## Coverage by Denial Type\n";
    file << "| Denial Type | Tests | Pass Rate |\n";
    file << "|------------|-------|----------|\n";

    for (const auto& [type, count] : stats.tests_per_type) {
        std::string type_name;
        switch (type) {
            case GPSDenialType::COMPLETE_OUTAGE: type_name = "Complete Outage"; break;
            case GPSDenialType::PARTIAL_OUTAGE: type_name = "Partial Outage"; break;
            case GPSDenialType::INTERMITTENT_OUTAGE: type_name = "Intermittent"; break;
            case GPSDenialType::GRADUAL_DEGRADATION: type_name = "Gradual Degradation"; break;
            case GPSDenialType::JAMMING_ATTACK: type_name = "Jamming"; break;
            case GPSDenialType::SPOOFING_ATTACK: type_name = "Spoofing"; break;
            default: type_name = "Other"; break;
        }
        double pass_rate = stats.pass_rate_per_type.count(type) ?
                          stats.pass_rate_per_type.at(type) * 100 : 0;
        file << "| " << type_name << " | " << count << " | "
             << std::fixed << std::setprecision(1) << pass_rate << "% |\n";
    }

    file.close();
}

GPSDeniedConditionTestingFramework::AggregateStatistics
GPSDeniedConditionTestingFramework::computeAggregateStatistics(
    const std::vector<GPSDenialTestResult>& results) {

    AggregateStatistics stats;
    stats.total_tests_executed = results.size();

    double total_detection_time = 0;
    double total_drift_rate = 0;
    double total_reacq_time = 0;
    int detection_successes = 0;
    int reacq_successes = 0;

    for (const auto& result : results) {
        if (result.test_passed) {
            stats.tests_passed++;
        } else {
            stats.tests_failed++;
        }

        // Detection stats
        if (result.detection.outage_detected) {
            detection_successes++;
            double det_time = result.detection.detection_latency.count() / 1000.0;
            total_detection_time += det_time;
            stats.worst_case_detection_time_ms =
                std::max(stats.worst_case_detection_time_ms, det_time);
        }

        // INS performance stats
        total_drift_rate += result.ins_performance.position_drift_rate_m_per_min;
        stats.worst_case_drift_rate_m_per_min = std::max(
            stats.worst_case_drift_rate_m_per_min,
            result.ins_performance.position_drift_rate_m_per_min);
        stats.worst_case_max_position_error_m = std::max(
            stats.worst_case_max_position_error_m,
            result.ins_performance.max_position_error_m);

        // Reacquisition stats
        if (result.reacquisition.gps_reacquired) {
            reacq_successes++;
            double reacq_time = result.reacquisition.reacquisition_time.count() / 1000.0;
            total_reacq_time += reacq_time;
            stats.worst_case_reacquisition_time_ms =
                std::max(stats.worst_case_reacquisition_time_ms, reacq_time);
        }

        // Count by type
        // Note: we would need to store the denial type in the result to track this properly
    }

    if (stats.total_tests_executed > 0) {
        stats.pass_rate = static_cast<double>(stats.tests_passed) / stats.total_tests_executed;
    }

    if (detection_successes > 0) {
        stats.average_detection_time_ms = total_detection_time / detection_successes;
        stats.detection_success_rate = static_cast<double>(detection_successes) / stats.total_tests_executed;
    }

    if (stats.total_tests_executed > 0) {
        stats.average_drift_rate_m_per_min = total_drift_rate / stats.total_tests_executed;
    }

    if (reacq_successes > 0) {
        stats.average_reacquisition_time_ms = total_reacq_time / reacq_successes;
        stats.reacquisition_success_rate = static_cast<double>(reacq_successes) / stats.total_tests_executed;
    }

    return stats;
}

//=============================================================================
// GPSDenialScenarioFactory Implementation
//=============================================================================

std::vector<GPSDenialScenario> GPSDenialScenarioFactory::createFullTestSuite() {
    std::vector<GPSDenialScenario> scenarios;

    scenarios.push_back(GPSDeniedConditionTestingFramework::createCompleteOutageScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(2));
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(3));
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(4));
    scenarios.push_back(GPSDeniedConditionTestingFramework::createIntermittentOutageScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createGradualDegradationScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createJammingScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createSpoofingScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createIonosphericScintillationScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createUrbanCanyonScenario());

    // Flight phase scenarios
    scenarios.push_back(GPSDeniedConditionTestingFramework::createTakeoffPhaseOutageScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createCruisePhaseOutageScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createApproachPhaseOutageScenario());
    scenarios.push_back(GPSDeniedConditionTestingFramework::createLandingPhaseOutageScenario());

    return scenarios;
}

std::vector<GPSDenialScenario> GPSDenialScenarioFactory::createFlightPhaseTestSuite(
    const std::string& flight_phase) {

    std::vector<GPSDenialScenario> scenarios;

    if (flight_phase == "TAKEOFF") {
        scenarios.push_back(GPSDeniedConditionTestingFramework::createTakeoffPhaseOutageScenario());
    } else if (flight_phase == "CRUISE") {
        scenarios.push_back(GPSDeniedConditionTestingFramework::createCruisePhaseOutageScenario());
    } else if (flight_phase == "APPROACH") {
        scenarios.push_back(GPSDeniedConditionTestingFramework::createApproachPhaseOutageScenario());
    } else if (flight_phase == "LANDING") {
        scenarios.push_back(GPSDeniedConditionTestingFramework::createLandingPhaseOutageScenario());
    }

    // Add common scenarios adapted to flight phase
    auto complete = GPSDeniedConditionTestingFramework::createCompleteOutageScenario();
    complete.flight_phase = flight_phase;
    scenarios.push_back(complete);

    return scenarios;
}

std::vector<GPSDenialScenario> GPSDenialScenarioFactory::createStressTestSuite() {
    std::vector<GPSDenialScenario> scenarios;

    // Long duration outage
    scenarios.push_back(GPSDeniedConditionTestingFramework::createCompleteOutageScenario(
        std::chrono::milliseconds{600000}));  // 10 minutes

    // Rapid intermittent
    scenarios.push_back(GPSDeniedConditionTestingFramework::createIntermittentOutageScenario(
        std::chrono::milliseconds{100}, std::chrono::milliseconds{200}));

    // High power jamming
    scenarios.push_back(GPSDeniedConditionTestingFramework::createJammingScenario(80.0));

    // Large spoofing offset
    scenarios.push_back(GPSDeniedConditionTestingFramework::createSpoofingScenario(1000.0, 50.0));

    return scenarios;
}

std::vector<GPSDenialScenario> GPSDenialScenarioFactory::createBoundaryTestSuite() {
    std::vector<GPSDenialScenario> scenarios;

    // Exactly 4 satellites (minimum for 3D fix)
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(4));

    // Exactly 3 satellites (2D only)
    scenarios.push_back(GPSDeniedConditionTestingFramework::createPartialOutageScenario(3));

    // Very short outage
    scenarios.push_back(GPSDeniedConditionTestingFramework::createCompleteOutageScenario(
        std::chrono::milliseconds{100}));

    // Exactly at detection threshold timing
    auto threshold_scenario = GPSDeniedConditionTestingFramework::createCompleteOutageScenario();
    threshold_scenario.expected_detection_time = std::chrono::milliseconds{200};
    scenarios.push_back(threshold_scenario);

    return scenarios;
}

GPSDenialScenario GPSDenialScenarioFactory::createPolarRegionScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_POLAR_REGION";
    scenario.description = "Limited satellite visibility in polar region due to orbital geometry";
    scenario.denial_type = GPSDenialType::PARTIAL_OUTAGE;
    scenario.duration = std::chrono::milliseconds{120000};
    scenario.satellites_remaining = 5;
    scenario.altitude_ft = 35000.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createEquatorialScintillationScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_EQUATORIAL_SCINTILLATION";
    scenario.description = "Severe ionospheric scintillation near magnetic equator";
    scenario.denial_type = GPSDenialType::IONOSPHERIC_SCINTILLATION;
    scenario.duration = std::chrono::milliseconds{300000};
    scenario.signal_attenuation_db = 20.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createHighAltitudeScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_HIGH_ALTITUDE";
    scenario.description = "GPS performance at FL450 with reduced signal strength";
    scenario.denial_type = GPSDenialType::GRADUAL_DEGRADATION;
    scenario.duration = std::chrono::milliseconds{180000};
    scenario.altitude_ft = 45000.0;
    scenario.signal_attenuation_db = 10.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createLowAltitudeUrbanScenario() {
    return GPSDeniedConditionTestingFramework::createUrbanCanyonScenario();
}

GPSDenialScenario GPSDenialScenarioFactory::createMountainTerrainScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_MOUNTAIN_TERRAIN";
    scenario.description = "Satellite masking due to mountainous terrain";
    scenario.denial_type = GPSDenialType::PARTIAL_OUTAGE;
    scenario.duration = std::chrono::milliseconds{60000};
    scenario.satellites_remaining = 4;
    scenario.altitude_ft = 10000.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createMiddleEastJammingScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_MIDDLE_EAST_JAMMING";
    scenario.description = "GPS jamming scenario based on reported Middle East interference events";
    scenario.denial_type = GPSDenialType::JAMMING_ATTACK;
    scenario.duration = std::chrono::milliseconds{300000};
    scenario.signal_attenuation_db = 60.0;
    scenario.flight_phase = "CRUISE";
    scenario.altitude_ft = 35000.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createSolarStormScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_SOLAR_STORM";
    scenario.description = "GPS degradation during severe geomagnetic storm (G5 level)";
    scenario.denial_type = GPSDenialType::IONOSPHERIC_SCINTILLATION;
    scenario.duration = std::chrono::milliseconds{600000};
    scenario.signal_attenuation_db = 30.0;
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createUSBInterferenceScenario() {
    GPSDenialScenario scenario;
    scenario.scenario_id = "GPS_USB_INTERFERENCE";
    scenario.description = "GPS interference from USB 3.0 device near antenna (known issue)";
    scenario.denial_type = GPSDenialType::GRADUAL_DEGRADATION;
    scenario.duration = std::chrono::milliseconds{60000};
    scenario.signal_attenuation_db = 15.0;
    scenario.ramp_time = std::chrono::milliseconds{5000};
    scenario.traced_requirements = {"VR-SIF-04"};
    return scenario;
}

GPSDenialScenario GPSDenialScenarioFactory::createParameterizedScenario(
    GPSDenialType type,
    std::chrono::milliseconds duration,
    double severity,
    const std::string& flight_phase) {

    GPSDenialScenario scenario;
    scenario.denial_type = type;
    scenario.duration = duration;
    scenario.flight_phase = flight_phase;

    // Set scenario ID
    std::string type_name;
    switch (type) {
        case GPSDenialType::COMPLETE_OUTAGE: type_name = "COMPLETE"; break;
        case GPSDenialType::PARTIAL_OUTAGE: type_name = "PARTIAL"; break;
        case GPSDenialType::INTERMITTENT_OUTAGE: type_name = "INTERMITTENT"; break;
        case GPSDenialType::GRADUAL_DEGRADATION: type_name = "GRADUAL"; break;
        case GPSDenialType::JAMMING_ATTACK: type_name = "JAMMING"; break;
        case GPSDenialType::SPOOFING_ATTACK: type_name = "SPOOFING"; break;
        default: type_name = "CUSTOM"; break;
    }
    scenario.scenario_id = "GPS_" + type_name + "_" + flight_phase + "_SEV" +
                          std::to_string(static_cast<int>(severity * 100));

    // Scale parameters based on severity
    scenario.signal_attenuation_db = severity * 100.0;
    scenario.satellites_remaining = static_cast<uint8_t>((1.0 - severity) * 12);
    scenario.position_error_inject_m = severity * 200.0;
    scenario.velocity_error_inject_ms = severity * 20.0;

    // Timing requirements scale with severity
    scenario.expected_detection_time = std::chrono::milliseconds(
        static_cast<int>(200.0 * (1.0 + severity)));
    scenario.max_acceptable_drift_rate_m_per_min = 50.0 * (1.0 + severity);

    scenario.traced_requirements = {"VR-SIF-04"};

    return scenario;
}

//=============================================================================
// GPSDenialFaultInjectionAdapter Implementation
//=============================================================================

GPSDenialFaultInjectionAdapter::GPSDenialFaultInjectionAdapter(
    ap::sensors::fault_injection::SensorFaultInjectionEngine* engine)
    : engine_(engine) {
}

ap::sensors::fault_injection::SensorFaultConfig
GPSDenialFaultInjectionAdapter::convertToFaultConfig(const GPSDenialScenario& scenario) {

    ap::sensors::fault_injection::SensorFaultConfig config;

    // Map denial type to fault pattern
    switch (scenario.denial_type) {
        case GPSDenialType::COMPLETE_OUTAGE:
        case GPSDenialType::SUDDEN_LOSS:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_SIGNAL_ATTENUATION;
            config.type = ap::fault_injection::FaultType::SENSOR_FREEZE;
            break;

        case GPSDenialType::JAMMING_ATTACK:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_SIGNAL_ATTENUATION;
            config.type = ap::fault_injection::FaultType::SENSOR_NOISE;
            break;

        case GPSDenialType::IONOSPHERIC_SCINTILLATION:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_IONOSPHERIC_DELAY;
            config.type = ap::fault_injection::FaultType::SENSOR_DRIFT;
            break;

        case GPSDenialType::MULTIPATH_EXTREME:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_MULTIPATH;
            config.type = ap::fault_injection::FaultType::SENSOR_OSCILLATION;
            break;

        case GPSDenialType::CLOCK_DRIFT_UNBOUNDED:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_CLOCK_DRIFT;
            config.type = ap::fault_injection::FaultType::SENSOR_DRIFT;
            break;

        default:
            config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GPS_SIGNAL_ATTENUATION;
            config.type = ap::fault_injection::FaultType::SENSOR_FREEZE;
            break;
    }

    config.duration = scenario.duration;
    config.intensity = scenario.signal_attenuation_db / 100.0;
    config.probability = 1.0;

    if (scenario.ramp_time.count() > 0) {
        config.ramp_time = scenario.ramp_time;
    }

    config.physical_params.initial_value = 45.0;  // Normal signal strength dB-Hz
    config.physical_params.target_value = 45.0 - scenario.signal_attenuation_db;
    config.physical_params.rate_of_change = scenario.signal_attenuation_db /
        (scenario.ramp_time.count() > 0 ? scenario.ramp_time.count() / 1000.0 : 0.001);

    config.check_detection = true;
    config.expected_detection_time = scenario.expected_detection_time;

    return config;
}

ap::sensors::fault_injection::SensorFaultInjectionEngine::SensorFaultResult
GPSDenialFaultInjectionAdapter::injectGPSDenial(const GPSDenialScenario& scenario) {

    auto config = convertToFaultConfig(scenario);
    return engine_->injectGPSJamming("GPS_PRIMARY", config.intensity,
        std::chrono::duration_cast<std::chrono::seconds>(config.duration));
}

ap::sensors::fault_injection::SensorFaultInjectionEngine::MultiSensorFault
GPSDenialFaultInjectionAdapter::createGPSINSDegradationFault(
    const GPSDenialScenario& gps_scenario,
    double ins_degradation_factor) {

    ap::sensors::fault_injection::SensorFaultInjectionEngine::MultiSensorFault multi_fault;

    // GPS fault
    auto gps_config = convertToFaultConfig(gps_scenario);
    multi_fault.sensor_faults.emplace_back("GPS_PRIMARY", gps_config);

    // INS degradation (increased drift)
    ap::sensors::fault_injection::SensorFaultConfig ins_config;
    ins_config.pattern = ap::sensors::fault_injection::SensorFaultPattern::GYRO_DRIFT_RATE;
    ins_config.type = ap::fault_injection::FaultType::SENSOR_DRIFT;
    ins_config.duration = gps_scenario.duration;
    ins_config.intensity = ins_degradation_factor;
    ins_config.physical_params.rate_of_change = 1.0 * ins_degradation_factor;  // deg/hr drift rate

    multi_fault.sensor_faults.emplace_back("INS_PRIMARY", ins_config);

    multi_fault.stagger_time = std::chrono::milliseconds{0};
    multi_fault.correlation = 0.3;  // Partially correlated degradation

    return multi_fault;
}

} // namespace gps_testing
} // namespace sensors
} // namespace autopilot
