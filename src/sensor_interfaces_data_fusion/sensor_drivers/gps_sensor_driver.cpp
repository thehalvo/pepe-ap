#include "../../../include/sensors/gps_sensor_interface.h"
#include "../../../include/hal/sensor_hal_interface.h"
#include "../../../include/hal/hal_types.h"
#include "sensor_interface_board_do254_compliance.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <cstring>
#include <memory>

namespace autopilot {
namespace sensors {

class GPSSensorDriver : public GPSSensor {
private:
    hal::SensorHALInterface* hal_interface_;
    GPSData current_data_;
    GPSData last_valid_data_;
    
    // Configuration parameters
    struct GPSConfig {
        bool use_gps = true;
        bool use_glonass = true;
        bool use_galileo = true;
        bool use_beidou = false;
        uint8_t update_rate_hz = 10;
        bool enable_sbas = true;
        bool enable_rtk = false;
        uint8_t dynamic_model = 8;  // Aviation model
        
        // DO-178C timing requirements
        static constexpr uint32_t MAX_LATENCY_MS = 50;
        static constexpr uint32_t MIN_UPDATE_RATE_HZ = 5;
        static constexpr uint32_t MAX_UPDATE_RATE_HZ = 20;
    } config_;
    
    // Fault detection parameters
    struct FaultDetection {
        static constexpr double MAX_POSITION_JUMP_M = 100.0;
        static constexpr double MAX_VELOCITY_MS = 300.0;  // ~580 knots
        static constexpr double MIN_SATELLITES = 4;
        static constexpr double MAX_HDOP = 4.0;
        static constexpr double MAX_AGE_MS = 2000;
        static constexpr double MIN_SNR_DB = 28.0;
        static constexpr double MAX_CLOCK_DRIFT_MS = 1.0;
        
        // Integrity monitoring
        static constexpr double HORIZONTAL_ALERT_LIMIT_M = 40.0;  // RNP 0.1
        static constexpr double VERTICAL_ALERT_LIMIT_M = 50.0;
        
        // Multipath detection
        static constexpr double MULTIPATH_CNO_THRESHOLD_DB = 35.0;
        static constexpr double MULTIPATH_ELEVATION_THRESHOLD_DEG = 10.0;
    } fault_params_;
    
    // State tracking
    GPSSensorFailureMode current_failure_mode_ = GPSSensorFailureMode::NONE;
    std::chrono::steady_clock::time_point last_update_time_;
    uint32_t consecutive_failures_ = 0;
    bool integrity_valid_ = false;
    
    // Statistics for fault detection
    struct GPSStatistics {
        double position_variance_m2 = 0.0;
        double velocity_variance_ms2 = 0.0;
        double clock_drift_rate_ms_per_s = 0.0;
        uint32_t position_jumps = 0;
        uint32_t velocity_spikes = 0;
        std::array<double, 10> position_history_m;
        std::array<double, 10> velocity_history_ms;
        uint8_t history_index = 0;
    } statistics_;

    // State flags
    bool valid_ = false;
    bool initialized_ = false;

    std::shared_ptr<ap::HardwareComplianceTracker> hardware_compliance_tracker_;
    std::unique_ptr<ap::hardware::SensorInterfaceBoardDO254Compliance>
        hardware_compliance_manager_;

    ap::StatusCode initializeHardwareCompliance() {
        if (hardware_compliance_manager_) {
            return ap::StatusCode::SUCCESS;
        }

        const std::string board_id = "SIB-GPS-001";
        const std::vector<std::string> requirement_ids = {
            "HW-SIB-201", "HW-SIB-202", "HW-SIB-203"};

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
        board.board_name = "GPS GNSS Receiver Interface Board";
        board.board_type = ap::hardware::SensorInterfaceBoardType::GPS_GNSS_INTERFACE;
        board.part_number = "SIB-GPS-001";
        board.hardware_revision = "1";
        board.assigned_dal = ap::HardwareDAL::LEVEL_B;
        board.dal_justification = "Loss of position data affects navigation while inertial data remains available";
        board.failure_condition_category = "hazardous";
        board.compliance_status = ap::HardwareComplianceStatus::PENDING_VERIFICATION;
        board.current_phase = ap::hardware::DO254LifecyclePhase::PLANNING;
        board.compliance_percentage = 0.0;
        board.requirement_ids = requirement_ids;
        board.connected_sensor_ids = {"GPS_PRIMARY"};
        board.connected_software_components = {"GPSSensorDriver"};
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
            requirement.dal_level = ap::HardwareDAL::LEVEL_B;
            requirement.verification_method = "Test and Analysis";
            requirement.acceptance_criteria = acceptance;
            requirement.rationale =
                "SR-SIF-03, CR-HW-01, CR-HW-02, CR-HW-03";
            requirement.is_derived = true;
            requirement.created_date = std::chrono::system_clock::now();
            requirement.created_by = "GPSSensorDriver";
            requirement.is_verified = false;

            auto requirement_status = hardware_compliance_manager_->addRequirement(requirement);
            if (requirement_status != ap::StatusCode::SUCCESS) {
                return requirement_status;
            }
            return hardware_compliance_manager_->linkRequirementToBoard(board_id, id);
        };

        status = add_requirement(
            "HW-SIB-201",
            "GPS receiver signal integrity",
            "The receiver interface board shall preserve valid GNSS data and receiver health indications across the approved input range.",
            "SR-SIF-03",
            "Receiver data and health indications remain within approved signal integrity limits.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-202",
            "GPS receiver bus timing",
            "The receiver interface board shall transfer navigation data with bounded bus latency and the configured update rate.",
            "IR-SIF-02",
            "Measured transfer latency and update rate remain within the approved bus limits.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-203",
            "GPS receiver built in test",
            "The receiver interface board shall detect receiver, antenna, power, timing, and communication faults during self test.",
            "SR-SIF-04",
            "All receiver self test cases detect injected faults and pass nominal checks.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        ap::HardwareSoftwareInterface interface{};
        interface.interface_id = board_id + "-SOFTWARE";
        interface.hardware_component_id = board_id;
        interface.software_component_id = "GPSSensorDriver";
        interface.interface_specification_id = "IR-SIF-02";
        interface.crc_protection = true;
        interface.redundant_transmission = true;
        interface.time_stamping = true;
        interface.sequence_numbering = true;
        interface.max_latency_ms = 50.0;
        interface.min_update_rate_hz = 5.0;
        interface.max_bit_error_rate = 1.0e-9;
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
    GPSSensorDriver(hal::SensorHALInterface* hal_interface) 
        : GPSSensor(), hal_interface_(hal_interface) {
        current_data_ = {};
        last_valid_data_ = {};
    }
    
    ap::StatusCode initialize() override {
        if (!hal_interface_) {
            return ap::StatusCode::ERROR_NOT_INITIALIZED;
        }

        if (initializeHardwareCompliance() != ap::StatusCode::SUCCESS) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Initialize hardware interface with default configuration
        hal::SensorHALInterface::SensorHardwareConfig hal_config;
        hal_config.sensor_id = "GPS_PRIMARY";
        hal_config.sampling_rate_hz = config_.update_rate_hz;
        hal_config.enable_hardware_filtering = true;
        hal_config.timeout = std::chrono::milliseconds(GPSConfig::MAX_LATENCY_MS);

        auto result = hal_interface_->initialize(hal_config);
        if (result != hal::HALResult::SUCCESS) {
            valid_ = false;
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Configure GPS receiver
        if (!configureReceiver()) {
            valid_ = false;
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        if (hardware_compliance_manager_->updateBoardPhase(
                "SIB-GPS-001", ap::hardware::DO254LifecyclePhase::VERIFICATION) !=
            ap::StatusCode::SUCCESS) {
            valid_ = false;
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Initialize statistics
        statistics_ = {};

        valid_ = true;
        initialized_ = true;
        return ap::StatusCode::SUCCESS;
    }
    
    bool configureConstellation(bool use_gps, bool use_glonass, 
                               bool use_galileo, bool use_beidou) override {
        config_.use_gps = use_gps;
        config_.use_glonass = use_glonass;
        config_.use_galileo = use_galileo;
        config_.use_beidou = use_beidou;
        
        // Send configuration to receiver
        return sendReceiverCommand("CFG-GNSS", &config_);
    }
    
    bool setUpdateRate(uint8_t rate_hz) override {
        if (rate_hz < GPSConfig::MIN_UPDATE_RATE_HZ || 
            rate_hz > GPSConfig::MAX_UPDATE_RATE_HZ) {
            return false;
        }
        
        config_.update_rate_hz = rate_hz;
        return sendReceiverCommand("CFG-RATE", &rate_hz);
    }
    
    bool setDifferentialMode(bool enable_sbas, bool enable_rtk) override {
        config_.enable_sbas = enable_sbas;
        config_.enable_rtk = enable_rtk;
        
        return sendReceiverCommand("CFG-DGNSS", &config_);
    }
    
    bool setDynamicModel(uint8_t model) override {
        config_.dynamic_model = model;
        return sendReceiverCommand("CFG-NAV5", &model);
    }
    
    ap::StatusCode read() override {
        auto now = std::chrono::steady_clock::now();

        // Check timing requirements
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_update_time_).count();

        if (elapsed_ms > GPSConfig::MAX_LATENCY_MS) {
            updateFailureMode(GPSSensorFailureMode::RECEIVER_FAULT);
        }

        // Read raw GPS data from hardware
        hal::RawSensorData raw_data;
        if (!hal_interface_->readSensor(raw_data)) {
            consecutive_failures_++;
            valid_ = false;
            return ap::StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Parse GPS data
        if (!parseGPSData(raw_data, current_data_)) {
            consecutive_failures_++;
            valid_ = false;
            return ap::StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Perform fault detection
        performFaultDetection();

        // Perform RAIM check
        performRAIMCheck();

        // Update statistics
        updateStatistics();

        consecutive_failures_ = 0;
        last_update_time_ = now;
        last_valid_data_ = current_data_;
        valid_ = true;

        return ap::StatusCode::SUCCESS;
    }
    
    bool isValid() const override {
        return valid_ && initialized_ &&
               current_failure_mode_ == GPSSensorFailureMode::NONE &&
               current_data_.fix_type >= GPSFixType::FIX_3D &&
               current_data_.receiver_status.satellites_used >= FaultDetection::MIN_SATELLITES;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }

    GPSData getGPSData() const override {
        return current_data_;
    }
    
    bool getRawMeasurements(void* raw_data) const override {
        if (!current_data_.raw_measurements_available || !raw_data) {
            return false;
        }

        // Raw measurements not available through generic HAL interface
        // Production implementation would use GPS-specific HAL extension
        return false;
    }
    
    bool requestAssistanceData() override {
        return sendReceiverCommand("AID-REQ", nullptr);
    }
    
    bool performRAIMCheck() override {
        if (current_data_.receiver_status.satellites_used < 5) {
            current_data_.receiver_status.raim_available = false;
            return false;
        }
        
        // Calculate protection levels using satellite geometry
        double horizontal_protection = calculateHorizontalProtectionLevel();
        double vertical_protection = calculateVerticalProtectionLevel();
        
        current_data_.receiver_status.horizontal_protection_limit_m = horizontal_protection;
        current_data_.receiver_status.vertical_protection_limit_m = vertical_protection;
        
        // Check against alert limits
        integrity_valid_ = (horizontal_protection < FaultDetection::HORIZONTAL_ALERT_LIMIT_M) &&
                          (vertical_protection < FaultDetection::VERTICAL_ALERT_LIMIT_M);
        
        current_data_.receiver_status.raim_available = true;
        current_data_.receiver_status.raim_active = integrity_valid_;
        
        if (!integrity_valid_) {
            current_data_.integrity_level = GPSIntegrityLevel::UNSAFE;
        } else if (horizontal_protection > FaultDetection::HORIZONTAL_ALERT_LIMIT_M * 0.5) {
            current_data_.integrity_level = GPSIntegrityLevel::CAUTION;
        } else {
            current_data_.integrity_level = GPSIntegrityLevel::SAFE_NAVIGATION;
        }
        
        return integrity_valid_;
    }
    
    float getProtectionLevel() const override {
        return std::max(current_data_.receiver_status.horizontal_protection_limit_m,
                       current_data_.receiver_status.vertical_protection_limit_m);
    }
    
    bool isIntegrityValid() const override {
        return integrity_valid_;
    }
    
    bool getUTCTime(std::chrono::system_clock::time_point& utc_time) const override {
        if (!current_data_.leap_seconds_known) {
            return false;
        }
        
        utc_time = current_data_.utc_time;
        return true;
    }
    
    bool getPPSStatus(bool& pps_locked, uint32_t& pps_accuracy_ns) const override {
        // PPS status not available through generic HAL interface
        // Production implementation would use GPS-specific HAL extension
        pps_locked = false;
        pps_accuracy_ns = 0;
        return false;
    }
    
private:
    bool configureReceiver() {
        // Configure receiver for aviation use
        struct AviationConfig {
            uint8_t dynamic_model = 8;      // Airborne <4g
            uint16_t position_mask = 0x07;  // 3D fix required
            uint32_t time_mask = 0x01;      // UTC time required
            uint8_t min_satellites = 5;     // For RAIM
            uint8_t min_cnr = 28;           // Minimum carrier-to-noise ratio
        } aviation_config;
        
        return sendReceiverCommand("CFG-AVIATION", &aviation_config);
    }
    
    bool sendReceiverCommand(const std::string& command, const void* data) {
        // Implementation would send actual commands to GPS receiver
        // Command sending not available through generic HAL interface
        // Production implementation would use GPS-specific HAL extension
        (void)command;
        (void)data;
        return true;
    }
    
    bool parseGPSData(const hal::RawSensorData& raw_data, GPSData& gps_data) {
        // Parse NMEA or binary protocol data
        // This is a simplified implementation
        
        // Extract position
        gps_data.latitude_deg = extractDouble(raw_data, "LAT");
        gps_data.longitude_deg = extractDouble(raw_data, "LON");
        gps_data.altitude_msl_m = extractDouble(raw_data, "ALT_MSL");
        gps_data.altitude_wgs84_m = extractDouble(raw_data, "ALT_WGS84");
        
        // Extract velocity
        gps_data.velocity_north_ms = extractDouble(raw_data, "VEL_N");
        gps_data.velocity_east_ms = extractDouble(raw_data, "VEL_E");
        gps_data.velocity_down_ms = extractDouble(raw_data, "VEL_D");
        
        // Calculate ground speed and track
        gps_data.ground_speed_ms = std::sqrt(
            gps_data.velocity_north_ms * gps_data.velocity_north_ms +
            gps_data.velocity_east_ms * gps_data.velocity_east_ms);
        
        gps_data.track_angle_deg = std::atan2(gps_data.velocity_east_ms, 
                                              gps_data.velocity_north_ms) * 180.0 / M_PI;
        if (gps_data.track_angle_deg < 0) {
            gps_data.track_angle_deg += 360.0;
        }
        
        // Extract accuracy estimates
        gps_data.horizontal_accuracy_m = extractDouble(raw_data, "HACC");
        gps_data.vertical_accuracy_m = extractDouble(raw_data, "VACC");
        gps_data.speed_accuracy_ms = extractDouble(raw_data, "SACC");
        
        // Extract DOP values
        gps_data.hdop = extractFloat(raw_data, "HDOP");
        gps_data.vdop = extractFloat(raw_data, "VDOP");
        gps_data.pdop = extractFloat(raw_data, "PDOP");
        
        // Extract fix information
        gps_data.fix_type = static_cast<GPSFixType>(extractInt(raw_data, "FIX_TYPE"));
        gps_data.quality_indicator = static_cast<GPSQualityIndicator>(extractInt(raw_data, "QUALITY"));
        
        // Extract satellite information
        parseSatelliteInfo(raw_data, gps_data);
        
        // Extract receiver status
        parseReceiverStatus(raw_data, gps_data.receiver_status);
        
        // Extract time information
        gps_data.gps_week = extractInt(raw_data, "GPS_WEEK");
        gps_data.gps_time_of_week_ms = extractInt(raw_data, "GPS_TOW");
        gps_data.leap_seconds_known = extractBool(raw_data, "LEAP_VALID");
        gps_data.utc_offset_seconds = extractInt(raw_data, "UTC_OFFSET");
        
        return true;
    }
    
    void performFaultDetection() {
        // Position jump detection
        if (last_valid_data_.fix_type >= GPSFixType::FIX_3D) {
            double position_change = calculatePositionChange(current_data_, last_valid_data_);
            double time_delta = (current_data_.fix_age_ms - last_valid_data_.fix_age_ms) / 1000.0;
            
            if (time_delta > 0 && position_change / time_delta > FaultDetection::MAX_POSITION_JUMP_M) {
                updateFailureMode(GPSSensorFailureMode::POSITION_JUMP);
                statistics_.position_jumps++;
            }
        }
        
        // Velocity reasonableness check
        double total_velocity = std::sqrt(
            current_data_.velocity_north_ms * current_data_.velocity_north_ms +
            current_data_.velocity_east_ms * current_data_.velocity_east_ms +
            current_data_.velocity_down_ms * current_data_.velocity_down_ms);
        
        if (total_velocity > FaultDetection::MAX_VELOCITY_MS) {
            updateFailureMode(GPSSensorFailureMode::VELOCITY_UNREALISTIC);
            statistics_.velocity_spikes++;
        }
        
        // Satellite geometry check
        if (current_data_.hdop > FaultDetection::MAX_HDOP) {
            updateFailureMode(GPSSensorFailureMode::SATELLITE_GEOMETRY_POOR);
        }
        
        // Age check
        if (current_data_.fix_age_ms > FaultDetection::MAX_AGE_MS) {
            updateFailureMode(GPSSensorFailureMode::RECEIVER_FAULT);
        }
        
        // Multipath detection
        detectMultipath();
        
        // Jamming/spoofing detection
        detectJammingSpoofing();
        
        // Antenna fault detection
        if (current_data_.receiver_status.antenna_open || 
            current_data_.receiver_status.antenna_short) {
            updateFailureMode(GPSSensorFailureMode::ANTENNA_FAULT);
        }
        
        // Clock drift detection
        if (std::abs(statistics_.clock_drift_rate_ms_per_s) > FaultDetection::MAX_CLOCK_DRIFT_MS) {
            updateFailureMode(GPSSensorFailureMode::CLOCK_DRIFT_EXCESSIVE);
        }
    }
    
    void detectMultipath() {
        uint32_t low_elevation_high_cnr = 0;
        uint32_t high_elevation_low_cnr = 0;
        
        for (uint8_t i = 0; i < current_data_.satellite_count; i++) {
            const auto& sat = current_data_.satellites[i];
            
            if (sat.elevation_deg < FaultDetection::MULTIPATH_ELEVATION_THRESHOLD_DEG &&
                sat.snr_db > FaultDetection::MULTIPATH_CNO_THRESHOLD_DB) {
                low_elevation_high_cnr++;
            }
            
            if (sat.elevation_deg > 45 && sat.snr_db < FaultDetection::MIN_SNR_DB) {
                high_elevation_low_cnr++;
            }
        }
        
        // Multipath typically shows high signal strength at low elevations
        if (low_elevation_high_cnr > 3 || high_elevation_low_cnr > 2) {
            updateFailureMode(GPSSensorFailureMode::MULTIPATH_EXCESSIVE);
        }
    }
    
    void detectJammingSpoofing() {
        // Jamming detection - sudden loss of satellites
        if (last_valid_data_.receiver_status.satellites_visible > 8 &&
            current_data_.receiver_status.satellites_visible < 4) {
            updateFailureMode(GPSSensorFailureMode::JAMMING_DETECTED);
        }
        
        // Spoofing detection - all satellites have similar signal strength
        if (current_data_.satellite_count > 6) {
            double snr_sum = 0;
            double snr_squared_sum = 0;
            
            for (uint8_t i = 0; i < current_data_.satellite_count; i++) {
                double snr = current_data_.satellites[i].snr_db;
                snr_sum += snr;
                snr_squared_sum += snr * snr;
            }
            
            double mean_snr = snr_sum / current_data_.satellite_count;
            double variance = (snr_squared_sum / current_data_.satellite_count) - (mean_snr * mean_snr);
            double std_dev = std::sqrt(variance);
            
            // Suspiciously low variance in signal strengths
            if (std_dev < 2.0 && mean_snr > 40.0) {
                updateFailureMode(GPSSensorFailureMode::SPOOFING_SUSPECTED);
            }
        }
    }
    
    double calculateHorizontalProtectionLevel() {
        // Simplified HPL calculation based on satellite geometry
        // In practice, this would use the full RAIM algorithm
        double k_factor = 5.33;  // For 10^-7 probability
        double sigma_uere = 5.0;  // User equivalent range error
        
        return k_factor * current_data_.hdop * sigma_uere;
    }
    
    double calculateVerticalProtectionLevel() {
        // Simplified VPL calculation
        double k_factor = 5.33;
        double sigma_uere = 7.5;  // Larger for vertical
        
        return k_factor * current_data_.vdop * sigma_uere;
    }
    
    double calculatePositionChange(const GPSData& current, const GPSData& last) {
        // Calculate great circle distance
        double lat1 = last.latitude_deg * M_PI / 180.0;
        double lat2 = current.latitude_deg * M_PI / 180.0;
        double dLat = lat2 - lat1;
        double dLon = (current.longitude_deg - last.longitude_deg) * M_PI / 180.0;
        
        double a = std::sin(dLat/2) * std::sin(dLat/2) +
                  std::cos(lat1) * std::cos(lat2) *
                  std::sin(dLon/2) * std::sin(dLon/2);
        
        double c = 2 * std::atan2(std::sqrt(a), std::sqrt(1-a));
        double distance_m = 6371000 * c;  // Earth radius in meters
        
        // Add vertical component
        double dAlt = current.altitude_msl_m - last.altitude_msl_m;
        
        return std::sqrt(distance_m * distance_m + dAlt * dAlt);
    }
    
    void updateStatistics() {
        // Update position and velocity history
        statistics_.position_history_m[statistics_.history_index] = 
            calculatePositionChange(current_data_, last_valid_data_);
        
        statistics_.velocity_history_ms[statistics_.history_index] = 
            current_data_.ground_speed_ms;
        
        statistics_.history_index = (statistics_.history_index + 1) % 10;
        
        // Calculate variances
        double pos_sum = 0, pos_sq_sum = 0;
        double vel_sum = 0, vel_sq_sum = 0;
        
        for (int i = 0; i < 10; i++) {
            pos_sum += statistics_.position_history_m[i];
            pos_sq_sum += statistics_.position_history_m[i] * statistics_.position_history_m[i];
            
            vel_sum += statistics_.velocity_history_ms[i];
            vel_sq_sum += statistics_.velocity_history_ms[i] * statistics_.velocity_history_ms[i];
        }
        
        statistics_.position_variance_m2 = (pos_sq_sum / 10) - (pos_sum / 10) * (pos_sum / 10);
        statistics_.velocity_variance_ms2 = (vel_sq_sum / 10) - (vel_sum / 10) * (vel_sum / 10);
    }
    
    void updateFailureMode(GPSSensorFailureMode mode) {
        if (mode != GPSSensorFailureMode::NONE && 
            current_failure_mode_ == GPSSensorFailureMode::NONE) {
            current_failure_mode_ = mode;
        }
    }
    
    void parseSatelliteInfo(const hal::RawSensorData& raw_data, GPSData& gps_data) {
        // Parse satellite information from raw data
        // Implementation depends on GPS protocol (NMEA, UBX, etc.)
        gps_data.satellite_count = std::min(
            static_cast<uint8_t>(extractInt(raw_data, "SAT_COUNT")), 
            static_cast<uint8_t>(32));
        
        for (uint8_t i = 0; i < gps_data.satellite_count; i++) {
            // Extract satellite data for each satellite
            // This is protocol-specific
        }
    }
    
    void parseReceiverStatus(const hal::RawSensorData& raw_data, GPSReceiverStatus& status) {
        status.receiver_ok = extractBool(raw_data, "RECV_OK");
        status.antenna_ok = extractBool(raw_data, "ANT_OK");
        status.antenna_short = extractBool(raw_data, "ANT_SHORT");
        status.antenna_open = extractBool(raw_data, "ANT_OPEN");
        status.cpu_overload = extractBool(raw_data, "CPU_OVERLOAD");
        status.temperature_warning = extractBool(raw_data, "TEMP_WARN");
        status.voltage_warning = extractBool(raw_data, "VOLT_WARN");
        
        status.satellites_visible = extractInt(raw_data, "SAT_VIS");
        status.satellites_tracked = extractInt(raw_data, "SAT_TRACK");
        status.satellites_used = extractInt(raw_data, "SAT_USED");
        
        status.dgps_available = extractBool(raw_data, "DGPS_AVAIL");
        status.dgps_station_id = extractInt(raw_data, "DGPS_ID");
        status.dgps_age_ms = extractInt(raw_data, "DGPS_AGE");
    }
    
    // Helper functions for data extraction from HAL RawSensorData
    // Per IR-SIF-02 INS/GPS data via ARINC 429 or equivalent high speed data bus
    // Supports both named field access and ARINC 429 label decoding

    double extractDouble(const hal::RawSensorData& data, const std::string& field) {
        // Priority 1: Check named fields from GPS receiver protocol
        const auto* field_data = data.getField(field.c_str());
        if (field_data && field_data->valid) {
            if (field_data->type == hal::RawSensorData::FieldData::Type::DOUBLE) {
                return field_data->value.double_value;
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::FLOAT) {
                return static_cast<double>(field_data->value.float_value);
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::INT) {
                return static_cast<double>(field_data->value.int_value);
            }
        }

        // Priority 2: Check for ARINC 429 GPS labels per ARINC 743A
        // Map common field names to ARINC 429 label numbers
        uint8_t arinc_label = 0;
        double scale_factor = 1.0;

        if (field == "LAT") {
            arinc_label = 0110;
            scale_factor = 180.0 / 8388608.0;
        } else if (field == "LON") {
            arinc_label = 0112;
            scale_factor = 180.0 / 8388608.0;
        } else if (field == "ALT_MSL") {
            arinc_label = 0370;
            scale_factor = 0.125;
        } else if (field == "VEL_N" || field == "VEL_E" || field == "VEL_D") {
            arinc_label = (field == "VEL_N") ? 0174 : ((field == "VEL_E") ? 0175 : 0176);
            scale_factor = 0.0078125;
        } else if (field == "HACC" || field == "VACC") {
            arinc_label = (field == "HACC") ? 0101 : 0247;
            scale_factor = 0.01;
        }

        if (arinc_label != 0) {
            const auto* arinc_word = data.getARINCWord(arinc_label);
            if (arinc_word && arinc_word->data_valid) {
                // BNR format: sign bit + 18 bits data
                int32_t signed_data = static_cast<int32_t>(arinc_word->data);
                if (signed_data & 0x40000) {
                    signed_data |= 0xFFF80000;
                }
                return static_cast<double>(signed_data) * scale_factor;
            }
        }

        return 0.0;
    }

    float extractFloat(const hal::RawSensorData& data, const std::string& field) {
        // Check named fields first
        const auto* field_data = data.getField(field.c_str());
        if (field_data && field_data->valid) {
            if (field_data->type == hal::RawSensorData::FieldData::Type::FLOAT) {
                return field_data->value.float_value;
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::DOUBLE) {
                return static_cast<float>(field_data->value.double_value);
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::INT) {
                return static_cast<float>(field_data->value.int_value);
            }
        }

        // Map DOP fields to ARINC 429 labels per ARINC 743A
        uint8_t arinc_label = 0;
        float scale_factor = 1.0f;

        if (field == "HDOP") {
            arinc_label = 0377;
            scale_factor = 0.01f;
        } else if (field == "VDOP") {
            arinc_label = 0374;
            scale_factor = 0.01f;
        } else if (field == "PDOP") {
            arinc_label = 0375;
            scale_factor = 0.01f;
        } else if (field == "SACC") {
            arinc_label = 0247;
            scale_factor = 0.01f;
        }

        if (arinc_label != 0) {
            const auto* arinc_word = data.getARINCWord(arinc_label);
            if (arinc_word && arinc_word->data_valid) {
                uint32_t unsigned_data = arinc_word->data & 0x7FFFF;
                return static_cast<float>(unsigned_data) * scale_factor;
            }
        }

        return 0.0f;
    }

    int extractInt(const hal::RawSensorData& data, const std::string& field) {
        // Check named fields first
        const auto* field_data = data.getField(field.c_str());
        if (field_data && field_data->valid) {
            if (field_data->type == hal::RawSensorData::FieldData::Type::INT) {
                return field_data->value.int_value;
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::FLOAT) {
                return static_cast<int>(field_data->value.float_value);
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::DOUBLE) {
                return static_cast<int>(field_data->value.double_value);
            }
        }

        // Map status and count fields to ARINC 429 labels
        uint8_t arinc_label = 0;

        if (field == "FIX_TYPE") {
            arinc_label = 0272;
        } else if (field == "QUALITY") {
            arinc_label = 0270;
        } else if (field == "SAT_VIS" || field == "SAT_USED") {
            arinc_label = (field == "SAT_VIS") ? 0273 : 0274;
        } else if (field == "GPS_WEEK") {
            arinc_label = 0260;
        } else if (field == "UTC_OFFSET") {
            arinc_label = 0266;
        } else if (field == "DGPS_ID") {
            arinc_label = 0352;
        } else if (field == "DGPS_AGE") {
            arinc_label = 0353;
        }

        if (arinc_label != 0) {
            const auto* arinc_word = data.getARINCWord(arinc_label);
            if (arinc_word && arinc_word->data_valid) {
                return static_cast<int>(arinc_word->data & 0x7FFFF);
            }
        }

        return 0;
    }

    bool extractBool(const hal::RawSensorData& data, const std::string& field) {
        // Check named fields first
        const auto* field_data = data.getField(field.c_str());
        if (field_data && field_data->valid) {
            if (field_data->type == hal::RawSensorData::FieldData::Type::BOOL) {
                return field_data->value.bool_value;
            }
            if (field_data->type == hal::RawSensorData::FieldData::Type::INT) {
                return field_data->value.int_value != 0;
            }
        }

        // Map boolean flags to ARINC 429 discrete bits
        // Status labels typically use bits within the data field
        uint8_t arinc_label = 0;
        uint8_t bit_position = 0;

        if (field == "ANT_OK") {
            arinc_label = 0271;
            bit_position = 0;
        } else if (field == "FIX_VALID") {
            arinc_label = 0271;
            bit_position = 1;
        } else if (field == "DIFF_VALID") {
            arinc_label = 0271;
            bit_position = 2;
        } else if (field == "LEAP_VALID") {
            arinc_label = 0271;
            bit_position = 3;
        } else if (field == "RAIM_OK") {
            arinc_label = 0275;
            bit_position = 0;
        } else if (field == "DGPS_AVAIL") {
            arinc_label = 0354;
            bit_position = 0;
        } else if (field == "VOLT_WARN") {
            arinc_label = 0271;
            bit_position = 8;
        }

        if (arinc_label != 0) {
            const auto* arinc_word = data.getARINCWord(arinc_label);
            if (arinc_word && arinc_word->data_valid) {
                return (arinc_word->data & (1U << bit_position)) != 0;
            }
        }

        // Check discrete inputs for hardware status flags
        if (field == "ANT_OK" || field == "FIX_VALID") {
            return data.getDiscreteInput(0);
        }

        return false;
    }
};

} // namespace sensors
} // namespace autopilot
