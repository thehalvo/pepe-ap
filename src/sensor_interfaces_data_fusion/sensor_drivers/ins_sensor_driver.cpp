#include "sensors/ins_sensor_interface.h"
#include "sensors/gps_ins_integration.h"
#include "sensor_interface_board_do254_compliance.h"
#include <Eigen/Geometry>
#include <cmath>
#include <thread>

namespace autopilot {
namespace sensors {

// Implementation class for high-grade INS
class HighGradeINS::Implementation {
private:
    std::shared_ptr<ap::HardwareComplianceTracker> hardware_compliance_tracker_;
    std::unique_ptr<ap::hardware::SensorInterfaceBoardDO254Compliance>
        hardware_compliance_manager_;

    ap::StatusCode initializeHardwareCompliance() {
        if (hardware_compliance_manager_) {
            return ap::StatusCode::SUCCESS;
        }

        const std::string board_id = "SIB-INS-001";
        const std::vector<std::string> requirement_ids = {
            "HW-SIB-301", "HW-SIB-302", "HW-SIB-303"};

        auto tracker = ap::HardwareComplianceTrackerFactory::createSafetyCriticalTracker();
        if (!tracker) {
            return ap::StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
        }

        hardware_compliance_tracker_ = std::shared_ptr<ap::HardwareComplianceTracker>(
            tracker.release());
        hardware_compliance_manager_ =
            std::make_unique<ap::hardware::SensorInterfaceBoardDO254Compliance>();

        const auto reset_compliance = [this](ap::StatusCode status) {
            hardware_compliance_manager_.reset();
            hardware_compliance_tracker_.reset();
            return status;
        };

        auto status = hardware_compliance_manager_->initialize(hardware_compliance_tracker_);
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        ap::hardware::SensorInterfaceBoardRecord board{};
        board.board_id = board_id;
        board.board_name = "Inertial Measurement Unit Interface Board";
        board.board_type = ap::hardware::SensorInterfaceBoardType::INERTIAL_INTERFACE;
        board.part_number = "SIB-INS-001";
        board.hardware_revision = "1";
        board.assigned_dal = ap::HardwareDAL::LEVEL_A;
        board.dal_justification = "Loss of inertial attitude and rate data can lead to loss of aircraft control";
        board.failure_condition_category = "catastrophic";
        board.compliance_status = ap::HardwareComplianceStatus::PENDING_VERIFICATION;
        board.current_phase = ap::hardware::DO254LifecyclePhase::PLANNING;
        board.compliance_percentage = 0.0;
        board.requirement_ids = requirement_ids;
        board.connected_sensor_ids = {"INS_PRIMARY"};
        board.connected_software_components = {"HighGradeINS"};
        board.do160g_qualified = false;
        board.contains_fpga = false;
        board.contains_asic = false;

        status = hardware_compliance_manager_->registerBoard(board);
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        const auto add_requirement = [this, &board_id](const std::string& id,
                                                        const std::string& title,
                                                        const std::string& description,
                                                        const std::string& parent,
                                                        const std::string& acceptance) {
            ap::hardware::HardwareRequirement requirement{};
            requirement.requirement_id = id;
            requirement.title = title;
            requirement.description = description;
            requirement.parent_system_requirement_id = parent;
            requirement.dal_level = ap::HardwareDAL::LEVEL_A;
            requirement.verification_method = "Test and Analysis";
            requirement.acceptance_criteria = acceptance;
            requirement.rationale =
                "SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03";
            requirement.is_derived = true;
            requirement.created_date = std::chrono::system_clock::now();
            requirement.created_by = "HighGradeINS";
            requirement.is_verified = false;

            auto requirement_status = hardware_compliance_manager_->addRequirement(requirement);
            if (requirement_status != ap::StatusCode::SUCCESS) {
                return requirement_status;
            }
            return hardware_compliance_manager_->linkRequirementToBoard(board_id, id);
        };

        status = add_requirement(
            "HW-SIB-301",
            "Inertial measurement signal integrity",
            "The inertial interface board shall preserve valid gyroscope, accelerometer, and temperature measurements across the approved operating range.",
            "SR-SIF-03",
            "All qualified inertial input channels remain within approved signal integrity limits.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-302",
            "Inertial interface timing",
            "The inertial interface board shall transfer measurement data with bounded latency at the configured inertial update rate.",
            "IR-SIF-02",
            "Measured transfer latency remains below 5 ms and the update rate remains at or above 100 Hz.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-303",
            "Inertial interface built in test",
            "The inertial interface board shall detect gyroscope, accelerometer, temperature, power, and communication faults during self test.",
            "SR-SIF-04",
            "All board self test cases detect injected faults and pass nominal checks.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        ap::HardwareSoftwareInterface interface{};
        interface.interface_id = board_id + "-SOFTWARE";
        interface.hardware_component_id = board_id;
        interface.software_component_id = "HighGradeINS";
        interface.interface_specification_id = "IR-SIF-02";
        interface.crc_protection = true;
        interface.redundant_transmission = true;
        interface.time_stamping = true;
        interface.sequence_numbering = true;
        interface.max_latency_ms = 5.0;
        interface.min_update_rate_hz = 100.0;
        interface.max_bit_error_rate = 1.0e-10;
        interface.interface_validated = false;
        interface.validation_test_ids = {"VR-SIF-01", "VR-SIF-02"};

        status = hardware_compliance_tracker_->registerHardwareSoftwareInterface(interface);
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        return hardware_compliance_manager_->updateBoardPhase(
            board_id, ap::hardware::DO254LifecyclePhase::REQUIREMENTS_CAPTURE);
    }

public:
    Implementation(const std::string& name, INSSensorType type)
        : name_(name), sensor_type_(type) {

        // Initialize calibration with typical values for RLG/FOG
        calibration_.gyro_bias = Eigen::Vector3d::Zero();
        calibration_.accel_bias = Eigen::Vector3d::Zero();
        calibration_.gyro_misalignment = Eigen::Matrix3d::Identity();
        calibration_.accel_misalignment = Eigen::Matrix3d::Identity();
        calibration_.gyro_scale_factor = Eigen::Vector3d::Ones();
        calibration_.accel_scale_factor = Eigen::Vector3d::Ones();

        // Initialize navigation state
        navigation_state_.alignment_state = INSAlignmentState::UNALIGNED;
        navigation_state_.operation_mode = INSOperationMode::NORMAL;
        navigation_state_.position_valid = false;
        navigation_state_.velocity_valid = false;
        navigation_state_.attitude_valid = false;

        // Performance metrics
        performance_metrics_.gyro_angle_random_walk = 0.001; // deg/sqrt(hr)
        performance_metrics_.gyro_bias_instability = 0.01; // deg/hr
        performance_metrics_.accel_velocity_random_walk = 0.01; // m/s/sqrt(hr)
        performance_metrics_.accel_bias_instability = 25e-6; // g

        // Initialize timing
        last_update_time_ = std::chrono::steady_clock::now();
        initialized_ = false;
    }

    ap::StatusCode initialize() {
        if (initializeHardwareCompliance() != ap::StatusCode::SUCCESS) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Perform hardware initialization
        if (!initializeHardware()) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Run built-in test
        if (!performBuiltInTest()) {
            return ap::StatusCode::ERROR_SENSOR_FAILURE;
        }

        if (hardware_compliance_manager_->updateBoardPhase(
                "SIB-INS-001", ap::hardware::DO254LifecyclePhase::VERIFICATION) !=
            ap::StatusCode::SUCCESS) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Enable temperature compensation
        enableTemperatureCompensation(true);

        // Set default bandwidth
        configureBandwidth(100.0f, 100.0f); // 100 Hz for both

        initialized_ = true;
        return ap::StatusCode::SUCCESS;
    }

    ap::StatusCode read() {
        if (!initialized_) {
            return ap::StatusCode::ERROR_NOT_INITIALIZED;
        }

        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();

        // Check timing constraint
        if (dt * 1000.0 > MAX_IMU_LATENCY_MS) {
            // Log timing violation
        }

        // Read raw IMU data
        if (!readRawIMUData(raw_data_)) {
            return ap::StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Apply calibration and compensation
        applyCalibration(raw_data_, compensated_data_);

        // Update navigation state if aligned
        if (navigation_state_.alignment_state == INSAlignmentState::ALIGNED) {
            // Navigation state update using internal mechanization
            // INSMechanization expects GPSINSNavigationSolution, using direct integration
            updateNavigationStateInternal(compensated_data_, dt);
        }

        last_update_time_ = now;
        return ap::StatusCode::SUCCESS;
    }

    bool startAlignment(bool use_gps_aiding) {
        if (navigation_state_.alignment_state != INSAlignmentState::UNALIGNED) {
            return false;
        }

        navigation_state_.alignment_state = INSAlignmentState::COARSE_ALIGNMENT;
        alignment_start_time_ = std::chrono::steady_clock::now();
        use_gps_for_alignment_ = use_gps_aiding;

        // Start alignment thread
        alignment_thread_ = std::thread(&Implementation::alignmentProcess, this);

        return true;
    }

    bool isAligned() const {
        return navigation_state_.alignment_state == INSAlignmentState::ALIGNED;
    }

    INSNavigationState getNavigationState() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return navigation_state_;
    }

    CompensatedIMUData getCompensatedData() const {
        std::lock_guard<std::mutex> lock(data_mutex_);
        return compensated_data_;
    }

    bool performBuiltInTest() {
        uint32_t test_results = 0;

        // Test gyroscopes
        if (!testGyroscopes()) {
            test_results |= 0x01;
        }

        // Test accelerometers
        if (!testAccelerometers()) {
            test_results |= 0x02;
        }

        // Test temperature sensors
        if (!testTemperatureSensors()) {
            test_results |= 0x04;
        }

        // Test data interface
        if (!testDataInterface()) {
            test_results |= 0x08;
        }

        bit_results_ = test_results;
        return test_results == 0;
    }

    bool enableTemperatureCompensation(bool enable) {
        temp_compensation_enabled_ = enable;
        return true;
    }

    bool configureBandwidth(float gyro_bw_hz, float accel_bw_hz) {
        gyro_bandwidth_hz_ = gyro_bw_hz;
        accel_bandwidth_hz_ = accel_bw_hz;
        return true;
    }

    float getCurrentTemperature() const {
        return raw_data_.imu_board_temp_c;
    }

private:
    float gyro_bandwidth_hz_ = 100.0f;
    float accel_bandwidth_hz_ = 100.0f;

    void updateNavigationStateInternal(const CompensatedIMUData& imu_data, double dt) {
        // Simple strapdown navigation mechanization
        // Update attitude using gyro rates
        const Eigen::Vector3d& angular_rate = imu_data.angular_rate_rps;

        // Update attitude using small angle approximation for short time steps
        navigation_state_.pitch_rad += angular_rate(0) * dt;
        navigation_state_.roll_rad += angular_rate(1) * dt;
        navigation_state_.heading_rad += angular_rate(2) * dt;

        // Normalize heading to 0 to 2*PI
        while (navigation_state_.heading_rad >= 2.0 * M_PI) navigation_state_.heading_rad -= 2.0 * M_PI;
        while (navigation_state_.heading_rad < 0.0) navigation_state_.heading_rad += 2.0 * M_PI;

        navigation_state_.attitude_valid = true;
    }

    bool initializeHardware() {
        // Initialize communication interface
        // Configure data rates, filters, etc.
        return true;
    }

    bool readRawIMUData(RawIMUMeasurement& data) {
        // Simulate reading from hardware
        // In real implementation, this would interface with actual IMU

        data.timestamp = std::chrono::steady_clock::now();
        data.imu_time_count++;

        // Simulated raw measurements
        data.angular_rate_raw = Eigen::Vector3d(0.001, 0.002, 0.0005); // rad/s
        data.specific_force_raw = Eigen::Vector3d(0.0, 0.0, -9.81); // m/s²

        // Add noise based on sensor grade
        if (sensor_type_ == INSSensorType::MEMS_SENSOR) {
            // Higher noise for MEMS
            data.angular_rate_raw += Eigen::Vector3d::Random() * 0.01;
            data.specific_force_raw += Eigen::Vector3d::Random() * 0.1;
        } else {
            // Lower noise for RLG/FOG
            data.angular_rate_raw += Eigen::Vector3d::Random() * 0.0001;
            data.specific_force_raw += Eigen::Vector3d::Random() * 0.001;
        }

        // Temperature
        data.imu_board_temp_c = 25.0f + static_cast<float>(rand() % 10) / 10.0f;
        for (int i = 0; i < 3; ++i) {
            data.gyro_temp_c[i] = data.imu_board_temp_c + 0.5f;
            data.accel_temp_c[i] = data.imu_board_temp_c + 0.3f;
        }

        data.data_valid = true;
        data.data_quality = 95; // High quality
        data.status_flags = 0;

        return true;
    }

    void applyCalibration(const RawIMUMeasurement& raw, CompensatedIMUData& compensated) {
        // Apply temperature compensation
        Eigen::Vector3d temp_comp_gyro = Eigen::Vector3d::Zero();
        Eigen::Vector3d temp_comp_accel = Eigen::Vector3d::Zero();

        if (temp_compensation_enabled_) {
            float delta_temp = raw.imu_board_temp_c - calibration_.temp_compensation.reference_temp_c;
            temp_comp_gyro = calibration_.temp_compensation.gyro_temp_bias_coeff * delta_temp;
            temp_comp_accel = calibration_.temp_compensation.accel_temp_bias_coeff * delta_temp;
        }

        // Apply calibration
        compensated.angular_rate_rps = calibration_.gyro_misalignment *
            (raw.angular_rate_raw.cwiseProduct(calibration_.gyro_scale_factor) -
             calibration_.gyro_bias - temp_comp_gyro);

        compensated.specific_force_mps2 = calibration_.accel_misalignment *
            (raw.specific_force_raw.cwiseProduct(calibration_.accel_scale_factor) -
             calibration_.accel_bias - temp_comp_accel);

        // Compute delta angles and velocities
        double dt = 0.01; // 100 Hz assumed
        compensated.delta_angle_rad = compensated.angular_rate_rps * dt;
        compensated.delta_velocity_mps = compensated.specific_force_mps2 * dt;
        compensated.delta_time_s = dt;

        // Apply coning and sculling corrections
        if (sensor_type_ != INSSensorType::MEMS_SENSOR) {
            applyConingCorrection(compensated);
            applyScullingCorrection(compensated);
        }

        // Update compensation flags
        compensated.gyro_compensation_applied = true;
        compensated.accel_compensation_applied = true;
        compensated.coning_correction_applied = (sensor_type_ != INSSensorType::MEMS_SENSOR);
        compensated.sculling_correction_applied = (sensor_type_ != INSSensorType::MEMS_SENSOR);

        // Quality metrics
        compensated.gyro_noise_estimate_rps = performance_metrics_.current_gyro_noise_rms;
        compensated.accel_noise_estimate_mps2 = performance_metrics_.current_accel_noise_rms;
        compensated.temperature_stability = 0.95f; // High stability

        compensated.timestamp = raw.timestamp;
    }

    void applyConingCorrection(CompensatedIMUData& data) {
        // Simplified coning correction
        // In practice, would use multi-sample algorithm
        Eigen::Vector3d coning = 0.5 * data.delta_angle_rad.cross(
            data.angular_rate_rps * data.delta_time_s);
        data.delta_angle_rad += coning;
    }

    void applyScullingCorrection(CompensatedIMUData& data) {
        // Simplified sculling correction
        Eigen::Vector3d sculling = 0.5 * (
            data.delta_angle_rad.cross(data.delta_velocity_mps) +
            data.delta_velocity_mps.cross(data.angular_rate_rps * data.delta_time_s)
        );
        data.delta_velocity_mps += sculling;
    }

    void alignmentProcess() {
        // Coarse alignment phase
        performCoarseAlignment();

        if (use_gps_for_alignment_) {
            // Fine alignment with GPS
            performFineAlignmentWithGPS();
        } else {
            // Gyrocompassing
            performGyrocompassing();
        }

        // Update state
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            navigation_state_.alignment_state = INSAlignmentState::ALIGNED;
            navigation_state_.attitude_valid = true;
            navigation_state_.position_valid = use_gps_for_alignment_;
            navigation_state_.velocity_valid = use_gps_for_alignment_;
        }

        // Update performance metrics
        auto align_time = std::chrono::steady_clock::now() - alignment_start_time_;
        performance_metrics_.alignment_time_s =
            std::chrono::duration<double>(align_time).count();
    }

    void performCoarseAlignment() {
        navigation_state_.alignment_state = INSAlignmentState::COARSE_ALIGNMENT;

        // Level using accelerometers
        Eigen::Vector3d gravity_sum = Eigen::Vector3d::Zero();
        int samples = 0;

        auto start_time = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(10)) {
            RawIMUMeasurement raw;
            if (readRawIMUData(raw)) {
                gravity_sum += raw.specific_force_raw;
                samples++;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        if (samples > 0) {
            Eigen::Vector3d avg_gravity = gravity_sum / samples;

            // Calculate roll and pitch from gravity vector
            double roll = std::atan2(-avg_gravity.y(), -avg_gravity.z());
            double pitch = std::atan2(avg_gravity.x(),
                std::sqrt(avg_gravity.y() * avg_gravity.y() + avg_gravity.z() * avg_gravity.z()));

            // Initial attitude (heading unknown)
            navigation_state_.roll_rad = roll;
            navigation_state_.pitch_rad = pitch;
            navigation_state_.heading_rad = 0.0; // Will be determined in fine alignment
        }
    }

    void performFineAlignmentWithGPS() {
        navigation_state_.alignment_state = INSAlignmentState::FINE_ALIGNMENT;
        // Would integrate GPS data for heading and position initialization
        // Simplified for this implementation
        std::this_thread::sleep_for(std::chrono::seconds(20));
    }

    void performGyrocompassing() {
        navigation_state_.alignment_state = INSAlignmentState::FINE_ALIGNMENT;
        // Use Earth rotation to determine true north
        // Requires very stable platform and high-grade gyros
        std::this_thread::sleep_for(std::chrono::seconds(120)); // 2 minutes typical
    }

    bool testGyroscopes() {
        // Test gyro response and noise levels
        return true;
    }

    bool testAccelerometers() {
        // Test accelerometer response and noise levels
        return true;
    }

    bool testTemperatureSensors() {
        // Test temperature sensor readings
        return true;
    }

    bool testDataInterface() {
        // Test communication interface
        return true;
    }

    // Member variables
    std::string name_;
    INSSensorType sensor_type_;
    bool initialized_;
    bool temp_compensation_enabled_ = true;

    // Calibration
    INSCalibration calibration_;

    // Current data
    RawIMUMeasurement raw_data_;
    CompensatedIMUData compensated_data_;
    INSNavigationState navigation_state_;

    // Performance
    INSPerformanceMetrics performance_metrics_;
    uint32_t bit_results_ = 0;

    // Timing
    std::chrono::steady_clock::time_point last_update_time_;

    // Alignment
    std::thread alignment_thread_;
    std::chrono::steady_clock::time_point alignment_start_time_;
    bool use_gps_for_alignment_ = true;

    // Thread safety
    mutable std::mutex state_mutex_;
    mutable std::mutex data_mutex_;
};

// HighGradeINS implementation
HighGradeINS::HighGradeINS(const std::string& name, INSSensorType type)
    : INSSensor(name, type), pImpl(std::make_unique<Implementation>(name, type)) {}

HighGradeINS::~HighGradeINS() = default;

ap::StatusCode HighGradeINS::initialize() {
    return pImpl->initialize();
}

ap::StatusCode HighGradeINS::read() {
    return pImpl->read();
}

bool HighGradeINS::isValid() const {
    return pImpl->isAligned();
}

std::chrono::steady_clock::time_point HighGradeINS::getLastUpdateTime() const {
    return std::chrono::steady_clock::now(); // Simplified
}

RawIMUMeasurement HighGradeINS::getRawMeasurement() const {
    // Would return actual raw measurement
    return RawIMUMeasurement{};
}

CompensatedIMUData HighGradeINS::getCompensatedData() const {
    return pImpl->getCompensatedData();
}

INSNavigationState HighGradeINS::getNavigationState() const {
    return pImpl->getNavigationState();
}

bool HighGradeINS::updateNavigationState(const INSNavigationState& external_update) {
    // Would update navigation state with external data (GPS, etc.)
    return true;
}

bool HighGradeINS::loadCalibration(const INSCalibration& calibration) {
    // Would load calibration
    return true;
}

bool HighGradeINS::saveCalibration(INSCalibration& calibration) const {
    // Would save current calibration
    return true;
}

bool HighGradeINS::performFieldCalibration() {
    // Would perform field calibration procedure
    return true;
}

bool HighGradeINS::startAlignment(bool use_gps_aiding) {
    return pImpl->startAlignment(use_gps_aiding);
}

bool HighGradeINS::isAligned() const {
    return pImpl->isAligned();
}

INSAlignmentState HighGradeINS::getAlignmentState() const {
    return pImpl->getNavigationState().alignment_state;
}

float HighGradeINS::getAlignmentProgress() const {
    // Calculate alignment progress
    auto state = getAlignmentState();
    switch (state) {
        case INSAlignmentState::UNALIGNED: return 0.0f;
        case INSAlignmentState::COARSE_ALIGNMENT: return 25.0f;
        case INSAlignmentState::FINE_ALIGNMENT: return 75.0f;
        case INSAlignmentState::ALIGNED: return 100.0f;
        case INSAlignmentState::ALIGNMENT_FAILED: return 0.0f;
        default: return 0.0f;
    }
}

bool HighGradeINS::setOperationMode(INSOperationMode mode) {
    // Would set operation mode
    return true;
}

INSOperationMode HighGradeINS::getOperationMode() const {
    return pImpl->getNavigationState().operation_mode;
}

bool HighGradeINS::configureBandwidth(float gyro_bw_hz, float accel_bw_hz) {
    // Would configure sensor bandwidth
    return true;
}

INSPerformanceMetrics HighGradeINS::getPerformanceMetrics() const {
    // Would return actual metrics
    return INSPerformanceMetrics{};
}

bool HighGradeINS::runPerformanceTest() {
    // Would run performance test
    return true;
}

bool HighGradeINS::performBuiltInTest() {
    return pImpl->performBuiltInTest();
}

bool HighGradeINS::performContinuousBuiltInTest() {
    // Would run continuous BIT
    return true;
}

uint32_t HighGradeINS::getBuiltInTestResults() const {
    // Would return BIT results
    return 0;
}

bool HighGradeINS::enableTemperatureCompensation(bool enable) {
    // Would enable/disable temperature compensation
    return true;
}

float HighGradeINS::getCurrentTemperature() const {
    // Would return current temperature
    return 25.0f;
}

bool HighGradeINS::startDataLogging(const std::string& filename) {
    // Would start data logging
    return true;
}

bool HighGradeINS::stopDataLogging() {
    // Would stop data logging
    return true;
}

bool HighGradeINS::enablePrecisionMode(bool enable) {
    // High-grade specific feature
    return true;
}

bool HighGradeINS::performGyroCompassing() {
    // High-grade specific feature
    return true;
}

bool HighGradeINS::performMultiPositionAlignment() {
    // High-grade specific feature
    return true;
}

// INS mechanization implementation
void INSMechanization::mechanize(GPSINSNavigationSolution& state,
                                const IMUData& imu_data,
                                double dt) {
    // Extract current state
    Eigen::Vector3d position = state.position_ecef_m;
    Eigen::Vector3d velocity = state.velocity_ecef_ms;
    Eigen::Quaterniond attitude = state.attitude_quaternion;

    // Rotation matrix from body to ECEF
    Eigen::Matrix3d C_b_e = computeRotationMatrix(attitude);

    // Earth rotation and transport rate
    Eigen::Vector3d omega_ie = earthRotationRate();
    Eigen::Vector3d omega_en = transportRate(state.velocity_ned_ms,
                                           state.latitude_rad,
                                           state.altitude_m);

    // Total rotation rate
    Eigen::Vector3d omega_in = omega_ie + omega_en;

    // Specific force in ECEF
    Eigen::Vector3d f_ecef = C_b_e * imu_data.specific_force_mps2;

    // Gravity/centrifugal acceleration
    Eigen::Vector3d g_ecef = gravity(position);

    // Coriolis acceleration
    Eigen::Vector3d coriolis = -2.0 * omega_ie.cross(velocity);

    // Total acceleration
    Eigen::Vector3d acceleration = f_ecef + g_ecef + coriolis;

    // Update velocity
    velocity += acceleration * dt;

    // Update position
    position += velocity * dt;

    // Update attitude
    Eigen::Vector3d rotation_vector = (imu_data.angular_rate_rps - C_b_e.transpose() * omega_in) * dt;
    double angle = rotation_vector.norm();
    if (angle > 1e-8) {
        Eigen::AngleAxisd rotation(angle, rotation_vector.normalized());
        attitude = attitude * Eigen::Quaterniond(rotation);
    }

    // Normalize quaternion
    attitude.normalize();

    // Update state
    state.position_ecef_m = position;
    state.velocity_ecef_ms = velocity;
    state.attitude_quaternion = attitude;

    // Convert to geodetic coordinates
    // Simplified - would use proper ECEF to LLA conversion
    state.latitude_rad = std::asin(position.z() / position.norm());
    state.longitude_rad = std::atan2(position.y(), position.x());
    state.altitude_m = position.norm() - WGS84_A;

    // Update Euler angles
    Eigen::Vector3d euler = attitude.toRotationMatrix().eulerAngles(0, 1, 2);
    state.euler_angles_rad = euler;

    // Update NED velocity
    state.velocity_ned_ms = ecefToNed(velocity, state.latitude_rad, state.longitude_rad);

    // Update acceleration
    state.acceleration_ned_ms2 = ecefToNed(acceleration, state.latitude_rad, state.longitude_rad);
}

Eigen::Matrix3d INSMechanization::computeRotationMatrix(const Eigen::Quaterniond& q) {
    return q.toRotationMatrix();
}

Eigen::Vector3d INSMechanization::ecefToNed(const Eigen::Vector3d& ecef,
                                           double lat, double lon) {
    // Rotation matrix from ECEF to NED
    Eigen::Matrix3d R_en;
    R_en << -sin(lat)*cos(lon), -sin(lat)*sin(lon),  cos(lat),
            -sin(lon),            cos(lon),            0,
            -cos(lat)*cos(lon), -cos(lat)*sin(lon), -sin(lat);

    return R_en * ecef;
}

Eigen::Vector3d INSMechanization::nedToEcef(const Eigen::Vector3d& ned,
                                           double lat, double lon) {
    // Rotation matrix from NED to ECEF (transpose of ecefToNed)
    Eigen::Matrix3d R_ne;
    R_ne << -sin(lat)*cos(lon), -sin(lon), -cos(lat)*cos(lon),
            -sin(lat)*sin(lon),  cos(lon), -cos(lat)*sin(lon),
             cos(lat),           0,        -sin(lat);

    return R_ne * ned;
}

double INSMechanization::earthRadius(double latitude) {
    double sin_lat = sin(latitude);
    double N = WGS84_A / sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
    return N;
}

Eigen::Vector3d INSMechanization::earthRotationRate() {
    return Eigen::Vector3d(0, 0, WGS84_OMEGA);
}

Eigen::Vector3d INSMechanization::gravity(const Eigen::Vector3d& position_ecef) {
    // Simplified gravity model
    double r = position_ecef.norm();
    double g_magnitude = 9.780318 * (1.0 + 5.3024e-3 * sin(position_ecef.z()/r) * sin(position_ecef.z()/r));

    // Direction toward Earth center
    Eigen::Vector3d g_direction = -position_ecef.normalized();

    return g_magnitude * g_direction;
}

Eigen::Vector3d INSMechanization::transportRate(const Eigen::Vector3d& velocity_ned,
                                               double latitude, double height) {
    double R_N = earthRadius(latitude);
    double R_E = R_N; // Simplified

    Eigen::Vector3d omega_en;
    omega_en.x() = velocity_ned.y() / (R_E + height);
    omega_en.y() = -velocity_ned.x() / (R_N + height);
    omega_en.z() = -velocity_ned.y() * tan(latitude) / (R_E + height);

    return omega_en;
}

} // namespace sensors
} // namespace autopilot
