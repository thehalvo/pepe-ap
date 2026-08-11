#include "../../../include/sensors/pitot_static_interface.h"
#include "../../../include/hal/sensor_hal_interface.h"
#include "../../../include/hal/hal_types.h"
#include "../../../include/hal/pressure_sensor_adc_interface.h"
#include "../../../include/sensors/frozen_pitot_detector.h"
#include "../../../include/sensors/frozen_pitot_physics_validator.h"
#include "../../../include/arinc429_air_data_labels.h"
#include "sensor_interface_board_do254_compliance.h"
#include <cmath>
#include <algorithm>
#include <numeric>

// ARINC 429 air data labels now defined in arinc429_air_data_labels.h per IR-SIF-01 compliance
// IR-SIF-01: Pitot static data via ARINC 429 data bus
// IR-SIF-03: Angle of attack sensor data via dedicated analog or digital interfaces
namespace {
    // ARINC 429 label aliases for backward compatibility
    // Centralized definitions are in ap::arinc429_air_data_labels namespace
    // These aliases preserve the original label assignments used by the pitot static driver
    using namespace ap::arinc429_air_data_labels;
    constexpr uint8_t ARINC_LABEL_PITOT_PRESSURE = LABEL_BARO_CORRECTED_ALTITUDE;  // Label 203 octal
    constexpr uint8_t ARINC_LABEL_STATIC_PRESSURE = LABEL_PRESSURE_ALTITUDE;       // Label 204 octal
    constexpr uint8_t ARINC_LABEL_TOTAL_AIR_TEMP = LABEL_TOTAL_AIR_TEMPERATURE;    // Label 213 octal
    constexpr uint8_t ARINC_LABEL_PROBE_TEMP = LABEL_STATIC_AIR_TEMPERATURE;       // Label 214 octal
    constexpr uint8_t ARINC_LABEL_HEATER_STATUS = LABEL_ADC_DISCRETE_1;            // Label 271 octal
    constexpr uint8_t ARINC_LABEL_PRESSURE_ALT = LABEL_COMPUTED_AIRSPEED;          // Label 206 octal
    constexpr uint8_t ARINC_LABEL_IMPACT_PRESSURE = LABEL_MACH_NUMBER;

    // ADC channel assignments for analog pressure sensors
    // Per IR-SIF-03 dedicated analog interfaces
    constexpr uint8_t ADC_CHANNEL_PITOT_PRESSURE = 0;
    constexpr uint8_t ADC_CHANNEL_STATIC_PRESSURE_1 = 1;
    constexpr uint8_t ADC_CHANNEL_STATIC_PRESSURE_2 = 2;
    constexpr uint8_t ADC_CHANNEL_TOTAL_TEMPERATURE = 3;
    constexpr uint8_t ADC_CHANNEL_PROBE_TEMPERATURE = 4;
    constexpr uint8_t ADC_CHANNEL_HEATER_CURRENT = 5;

    // Pressure sensor scaling factors (ADC voltage to pressure)
    // Based on typical 0 to 15 PSI absolute pressure transducer with 0.5V to 4.5V output
    constexpr float PRESSURE_SCALE_PA_PER_V = 25862.0f;   // (15 PSI * 6894.76 Pa/PSI) / 4.0V span
    constexpr float PRESSURE_OFFSET_V = 0.5f;              // Zero pressure offset voltage
    constexpr float PRESSURE_MIN_PA = 0.0f;
    constexpr float PRESSURE_MAX_PA = 103421.0f;           // 15 PSI in Pascals

    // Temperature sensor scaling (RTD or thermocouple interface)
    // PT100 RTD with signal conditioning: 0V = -50C, 5V = +100C
    constexpr float TEMP_SCALE_C_PER_V = 30.0f;            // 150C span / 5V
    constexpr float TEMP_OFFSET_C = -50.0f;

    // Heater current sensing (0.1V per amp shunt)
    constexpr float CURRENT_SCALE_A_PER_V = 10.0f;
}

namespace autopilot {
namespace sensors {

class PitotStaticDriver : public PitotStaticSystem {
private:
    hal::SensorHALInterface* hal_interface_;
    PitotStaticConfig config_;
    PitotStaticCalibration calibration_;
    AirDataMeasurements current_air_data_;
    
    // Probe management
    std::vector<PitotProbeStatus> probe_status_;
    std::vector<hal::SensorHALInterface*> probe_interfaces_;
    uint8_t active_pitot_probe_ = 0;
    uint8_t active_static_port_ = 0;
    
    // Fault detection state
    struct FaultDetectionState {
        std::array<float, 10> pressure_history_pa;
        std::array<float, 10> altitude_history_ft;
        uint8_t history_index = 0;
        uint32_t blockage_detection_counter = 0;
        uint32_t disagreement_counter = 0;
        std::chrono::steady_clock::time_point last_heater_check;
        bool icing_conditions_detected = false;
    } fault_state_;
    
    // DO-178C performance monitoring
    struct PerformanceMetrics {
        uint32_t update_count = 0;
        uint32_t missed_updates = 0;
        float max_latency_ms = 0.0f;
        float avg_latency_ms = 0.0f;
        std::chrono::steady_clock::time_point last_update;
    } performance_;

    // Frozen pitot detection components
    std::unique_ptr<SystemFrozenPitotDetector> frozen_pitot_detector_;
    std::unique_ptr<FrozenPitotPhysicsValidator> physics_validator_;
    std::unique_ptr<FrozenPitotTrendAnalyzer> trend_analyzer_;

    // State for frozen pitot detection
    std::vector<ap::AircraftState> aircraft_state_history_;
    std::vector<AirDataMeasurements> air_data_history_;
    static constexpr size_t MAX_HISTORY_FOR_TREND = 50; // 1 second at 50Hz

    // State flags
    bool valid_ = false;
    bool initialized_ = false;

    std::shared_ptr<ap::HardwareComplianceTracker> hardware_compliance_tracker_;
    std::unique_ptr<ap::hardware::SensorInterfaceBoardDO254Compliance>
        hardware_compliance_manager_;
    
    // Constants for fault detection
    static constexpr float BLOCKAGE_RATE_THRESHOLD_PA_S = 10.0f;
    static constexpr float PROBE_AGREEMENT_THRESHOLD_PA = 50.0f;
    static constexpr float HEATER_CURRENT_MIN_A = 0.5f;
    static constexpr float HEATER_CURRENT_MAX_A = 5.0f;
    static constexpr float ICING_TEMP_THRESHOLD_C = 10.0f;
    static constexpr float LEAK_RATE_THRESHOLD_PA_S = 5.0f;

    ap::StatusCode initializeHardwareCompliance() {
        if (hardware_compliance_manager_) {
            return ap::StatusCode::SUCCESS;
        }

        const std::string board_id = "SIB-PITOT-001";
        const std::vector<std::string> requirement_ids = {
            "HW-SIB-001", "HW-SIB-002", "HW-SIB-003"};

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
        board.board_name = "Pitot Static Sensor Interface Board";
        board.board_type = ap::hardware::SensorInterfaceBoardType::AIR_DATA_INTERFACE;
        board.part_number = "SIB-PITOT-001";
        board.hardware_revision = "1";
        board.assigned_dal = ap::HardwareDAL::LEVEL_A;
        board.dal_justification = "Loss of air data can affect flight control decisions";
        board.failure_condition_category = "catastrophic";
        board.compliance_status = ap::HardwareComplianceStatus::PENDING_VERIFICATION;
        board.current_phase = ap::hardware::DO254LifecyclePhase::PLANNING;
        board.compliance_percentage = 0.0;
        board.requirement_ids = requirement_ids;
        board.connected_sensor_ids = {"PITOT_STATIC"};
        board.connected_software_components = {"PitotStaticDriver"};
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
            requirement.created_by = "PitotStaticDriver";
            requirement.is_verified = false;

            auto requirement_status = hardware_compliance_manager_->addRequirement(requirement);
            if (requirement_status != ap::StatusCode::SUCCESS) {
                return requirement_status;
            }
            return hardware_compliance_manager_->linkRequirementToBoard(board_id, id);
        };

        status = add_requirement(
            "HW-SIB-001",
            "Pitot and static signal integrity",
            "The interface board shall preserve valid pitot and static pressure signals across the sensor input range.",
            "SR-SIF-03",
            "All qualified input channels remain within the approved signal tolerance.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-002",
            "Air data acquisition timing",
            "The interface board shall acquire redundant pressure data at the required sensor processing rate with bounded latency.",
            "IR-SIF-01",
            "Acquisition rate and latency remain within the approved interface limits.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        status = add_requirement(
            "HW-SIB-003",
            "Pitot interface built in test",
            "The interface board shall provide power up and continuous detection of pressure input, heater, and communication faults.",
            "SR-SIF-04",
            "All board self test cases detect injected interface faults and pass nominal checks.");
        if (status != ap::StatusCode::SUCCESS) {
            return reset_compliance(status);
        }

        ap::HardwareSoftwareInterface interface{};
        interface.interface_id = board_id + "-SOFTWARE";
        interface.hardware_component_id = board_id;
        interface.software_component_id = "PitotStaticDriver";
        interface.interface_specification_id = "IR-SIF-01";
        interface.crc_protection = true;
        interface.redundant_transmission = true;
        interface.time_stamping = true;
        interface.sequence_numbering = true;
        interface.max_latency_ms = 50.0;
        interface.min_update_rate_hz = 40.0;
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
    PitotStaticDriver(hal::SensorHALInterface* hal_interface)
        : PitotStaticSystem(), hal_interface_(hal_interface) {
        // Default configuration
        config_.num_pitot_probes = 3;  // Triple redundancy
        config_.num_static_ports = 2;  // Dual redundancy
        config_.has_aoa_vanes = true;
        config_.has_probe_heating = true;
        config_.has_drain_system = true;
        config_.redundancy_mode = PitotStaticConfig::RedundancyMode::VOTING;

        // Initialize probe status
        probe_status_.resize(config_.num_pitot_probes);
        probe_interfaces_.resize(config_.num_pitot_probes);

        // Initialize frozen pitot detection components
        frozen_pitot_detector_ = std::make_unique<SystemFrozenPitotDetector>();
        physics_validator_ = std::make_unique<FrozenPitotPhysicsValidator>();
        trend_analyzer_ = std::make_unique<FrozenPitotTrendAnalyzer>();
    }
    
    ap::StatusCode initialize() override {
        if (!hal_interface_) {
            return ap::StatusCode::ERROR_NOT_INITIALIZED;
        }

        if (initializeHardwareCompliance() != ap::StatusCode::SUCCESS) {
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        // Initialize each probe interface
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            // Create HAL interface for each probe using available configuration
            hal::SensorHALInterface::SensorHardwareConfig hal_config;
            hal_config.sensor_id = "PITOT_PROBE_" + std::to_string(i);
            hal_config.sampling_rate_hz = PitotStaticConfig::UPDATE_RATE_HZ;
            hal_config.channel_id = i;

            // Initialize probe
            if (probe_interfaces_[i] && probe_interfaces_[i]->initialize(hal_config) != hal::HALResult::SUCCESS) {
                valid_ = false;
                return ap::StatusCode::ERROR_HARDWARE_FAILURE;
            }

            // Initialize probe status
            probe_status_[i].probe_id = i;
            probe_status_[i].is_active = (i == 0);  // First probe active by default
            probe_status_[i].is_valid = true;
            probe_status_[i].heater_on = false;
            probe_status_[i].heater_fault = false;
            probe_status_[i].last_valid_time = std::chrono::steady_clock::now();
        }

        // Enable probe heating if available
        if (config_.has_probe_heating) {
            for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
                enableProbeHeating(i, true);
            }
        }

        // Load default calibration
        loadDefaultCalibration();

        // Perform initial system test
        if (!performSystemTest()) {
            valid_ = false;
            return ap::StatusCode::ERROR_SELF_TEST_FAILURE;
        }

        if (hardware_compliance_manager_->updateBoardPhase(
                "SIB-PITOT-001", ap::hardware::DO254LifecyclePhase::VERIFICATION) !=
            ap::StatusCode::SUCCESS) {
            valid_ = false;
            return ap::StatusCode::ERROR_HARDWARE_FAILURE;
        }

        valid_ = true;
        initialized_ = true;
        performance_.last_update = std::chrono::steady_clock::now();

        return ap::StatusCode::SUCCESS;
    }
    
    ap::StatusCode read() override {
        auto start_time = std::chrono::steady_clock::now();

        // Read from all probes
        std::vector<AirDataMeasurements> probe_measurements;
        probe_measurements.reserve(config_.num_pitot_probes);

        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            AirDataMeasurements measurement;
            if (readProbe(i, measurement)) {
                probe_measurements.push_back(measurement);
            }
        }

        // Check if we have enough valid measurements
        if (probe_measurements.size() < 1) {
            valid_ = false;
            performance_.missed_updates++;
            return ap::StatusCode::ERROR_SENSOR_FAILURE;
        }

        // Process redundant measurements
        PitotStaticRedundancyManager::RedundancyStatus redundancy_status;
        current_air_data_ = PitotStaticRedundancyManager::processRedundantMeasurements(
            probe_measurements, config_.redundancy_mode, redundancy_status);

        // Update active probe based on redundancy manager selection
        active_pitot_probe_ = redundancy_status.selected_probe;

        // Perform fault detection
        performFaultDetection(probe_measurements, redundancy_status);

        // Check for icing conditions
        checkIcingConditions();

        // Update performance metrics
        updatePerformanceMetrics(start_time);
        valid_ = current_air_data_.data_valid;

        return ap::StatusCode::SUCCESS;
    }
    
    bool isValid() const override {
        return valid_ && initialized_ &&
               current_air_data_.data_valid &&
               current_air_data_.num_valid_probes >= 1;
    }

    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return performance_.last_update;
    }

    bool configureRedundancy(PitotStaticConfig::RedundancyMode mode) override {
        config_.redundancy_mode = mode;
        return true;
    }
    
    bool selectPitotProbe(uint8_t probe_id) override {
        if (probe_id >= config_.num_pitot_probes) {
            return false;
        }
        
        // Only allow manual selection in SINGLE_SELECT mode
        if (config_.redundancy_mode != PitotStaticConfig::RedundancyMode::SINGLE_SELECT) {
            return false;
        }
        
        active_pitot_probe_ = probe_id;
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            probe_status_[i].is_active = (i == probe_id);
        }
        
        return true;
    }
    
    bool selectStaticPort(uint8_t port_id) override {
        if (port_id >= config_.num_static_ports) {
            return false;
        }
        
        active_static_port_ = port_id;
        return true;
    }
    
    bool enableProbeHeating(uint8_t probe_id, bool enable) override {
        if (probe_id >= config_.num_pitot_probes || !config_.has_probe_heating) {
            return false;
        }

        // Heater control not available through generic HAL interface
        // Production implementation would use pitot-specific HAL extension
        probe_status_[probe_id].heater_on = enable;
        return true;
    }
    
    AirDataMeasurements getAirData() const override {
        return current_air_data_;
    }
    
    PitotProbeStatus getProbeStatus(uint8_t probe_id) const override {
        if (probe_id < probe_status_.size()) {
            return probe_status_[probe_id];
        }
        return PitotProbeStatus{};
    }
    
    std::vector<PitotProbeStatus> getAllProbeStatus() const override {
        return probe_status_;
    }
    
    bool loadCalibration(const PitotStaticCalibration& calibration) override {
        calibration_ = calibration;
        
        // Validate calibration data
        if (calibration_.position_error.num_points < 2) {
            return false;
        }
        
        // Verify calibration dates
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            if (calibration_.probe_calibrations[i].is_valid) {
                auto age = std::chrono::system_clock::now() - 
                          calibration_.probe_calibrations[i].calibration_date;
                
                // Warn if calibration is older than 1 year
                if (age > std::chrono::hours(24 * 365)) {
                    // Log warning about old calibration
                }
            }
        }
        
        return true;
    }
    
    bool performGroundCalibration() override {
        // This would typically be done with ground support equipment
        // providing known reference pressures
        
        // For each probe, measure offset at zero differential pressure
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            hal::RawSensorData raw_data;
            if (probe_interfaces_[i]->readSensor(raw_data)) {
                // Extract pressure readings
                float pitot_pressure = extractPitotPressure(raw_data);
                float static_pressure = extractStaticPressure(raw_data);
                
                // At zero airspeed, pitot should equal static
                calibration_.probe_calibrations[i].pressure_offset_pa = 
                    pitot_pressure - static_pressure;
                
                calibration_.probe_calibrations[i].calibration_date = 
                    std::chrono::system_clock::now();
                    
                calibration_.probe_calibrations[i].is_valid = true;
            }
        }
        
        return true;
    }
    
    bool updatePositionError(float ias_kts, float cas_correction_kts) override {
        // Add new calibration point to position error table
        auto& pos_error = calibration_.position_error;
        
        if (pos_error.num_points >= pos_error.ias_points_kts.size()) {
            return false;  // Table full
        }
        
        // Insert in sorted order
        uint8_t insert_idx = 0;
        while (insert_idx < pos_error.num_points && 
               pos_error.ias_points_kts[insert_idx] < ias_kts) {
            insert_idx++;
        }
        
        // Shift existing points
        for (uint8_t i = pos_error.num_points; i > insert_idx; i--) {
            pos_error.ias_points_kts[i] = pos_error.ias_points_kts[i-1];
            pos_error.cas_corrections_kts[i] = pos_error.cas_corrections_kts[i-1];
        }
        
        // Insert new point
        pos_error.ias_points_kts[insert_idx] = ias_kts;
        pos_error.cas_corrections_kts[insert_idx] = cas_correction_kts;
        pos_error.num_points++;
        
        return true;
    }
    
    bool performSystemTest() override {
        bool all_tests_passed = true;
        
        // Test each probe
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            // Check probe communication
            hal::RawSensorData raw_data;
            if (!probe_interfaces_[i]->readSensor(raw_data)) {
                probe_status_[i].is_valid = false;
                all_tests_passed = false;
                continue;
            }
            
            // Check pressure sensor ranges
            float pitot_pressure = extractPitotPressure(raw_data);
            float static_pressure = extractStaticPressure(raw_data);
            
            if (pitot_pressure < 0 || pitot_pressure > 200000 ||  // 0-2 bar
                static_pressure < 10000 || static_pressure > 110000) {  // 0.1-1.1 bar
                probe_status_[i].is_valid = false;
                all_tests_passed = false;
            }
            
            // Check heater if equipped
            if (config_.has_probe_heating) {
                if (!testProbeHeater(i)) {
                    probe_status_[i].heater_fault = true;
                    all_tests_passed = false;
                }
            }
        }
        
        // Test for leaks
        if (!checkForLeaks()) {
            current_air_data_.failure_mode = PitotStaticFailureMode::LEAK_DETECTED;
            all_tests_passed = false;
        }
        
        return all_tests_passed;
    }
    
    bool checkForBlockage() override {
        // Monitor pressure rate of change
        float current_static = current_air_data_.static_pressure_pa;
        float last_static = fault_state_.pressure_history_pa[
            (fault_state_.history_index + 9) % 10];
        
        float pressure_rate = std::abs(current_static - last_static) / 0.2f;  // 5Hz update
        
        // Static blockage shows no pressure change with altitude
        if (pressure_rate < BLOCKAGE_RATE_THRESHOLD_PA_S && 
            std::abs(current_air_data_.filtered_vs_ft_min) > 100) {
            fault_state_.blockage_detection_counter++;
            
            if (fault_state_.blockage_detection_counter > 10) {
                current_air_data_.failure_mode = PitotStaticFailureMode::STATIC_BLOCKAGE;
                return true;
            }
        } else {
            fault_state_.blockage_detection_counter = 0;
        }
        
        // Pitot blockage shows constant airspeed despite power changes
        // This would need throttle position input for full implementation
        
        return false;
    }
    
    bool checkForLeaks() override {
        // Perform leak check by monitoring pressure decay
        // This is typically done on ground with sealed system
        
        if (current_air_data_.indicated_airspeed_kts > 5.0f) {
            return true;  // Can't check for leaks in flight
        }
        
        // Monitor static pressure stability
        float pressure_variance = calculatePressureVariance();
        
        return pressure_variance < LEAK_RATE_THRESHOLD_PA_S;
    }
    
    float getSystemLeakRate() const override {
        // Return current leak rate estimate
        return calculatePressureVariance();
    }
    
    bool injectFault(uint8_t probe_id, PitotStaticFailureMode fault) override {
        if (probe_id >= config_.num_pitot_probes) {
            return false;
        }
        
        // For testing purposes - inject specified fault
        probe_status_[probe_id].fault_flags |= (1 << static_cast<uint32_t>(fault));
        return true;
    }
    
    bool clearFault(uint8_t probe_id) override {
        if (probe_id >= config_.num_pitot_probes) {
            return false;
        }
        
        probe_status_[probe_id].fault_flags = 0;
        return true;
    }
    
private:
    bool readProbe(uint8_t probe_id, AirDataMeasurements& measurement) {
        if (probe_id >= config_.num_pitot_probes) {
            return false;
        }
        
        // Read raw data from probe
        hal::RawSensorData raw_data;
        if (!probe_interfaces_[probe_id]->readSensor(raw_data)) {
            probe_status_[probe_id].is_valid = false;
            return false;
        }
        
        // Extract pressures and temperature
        float pitot_pressure = extractPitotPressure(raw_data);
        float static_pressure = extractStaticPressure(raw_data);
        float total_temperature = extractTotalTemperature(raw_data);
        
        // Apply probe-specific calibration
        if (calibration_.probe_calibrations[probe_id].is_valid) {
            pitot_pressure -= calibration_.probe_calibrations[probe_id].pressure_offset_pa;
            pitot_pressure *= calibration_.probe_calibrations[probe_id].pressure_scale;
            total_temperature -= calibration_.probe_calibrations[probe_id].temperature_offset_c;
        }
        
        // Update probe status
        probe_status_[probe_id].differential_pressure_pa = pitot_pressure - static_pressure;
        probe_status_[probe_id].static_pressure_pa = static_pressure;
        probe_status_[probe_id].probe_temperature_c = extractProbeTemperature(raw_data);
        probe_status_[probe_id].heater_current_a = extractHeaterCurrent(raw_data);
        
        // Compute air data using ADC
        measurement = AirDataComputer::computeAirData(
            pitot_pressure, static_pressure, total_temperature, 
            calibration_, AirDataComputer::ADCConfig());
        
        // Add probe-specific metadata
        measurement.active_pitot_probe = probe_id;
        measurement.data_valid = probe_status_[probe_id].is_valid;
        
        return true;
    }
    
    void performFaultDetection(const std::vector<AirDataMeasurements>& measurements,
                               const PitotStaticRedundancyManager::RedundancyStatus& redundancy_status) {
        // Update history
        fault_state_.pressure_history_pa[fault_state_.history_index] =
            current_air_data_.static_pressure_pa;
        fault_state_.altitude_history_ft[fault_state_.history_index] =
            current_air_data_.pressure_altitude_ft;
        fault_state_.history_index = (fault_state_.history_index + 1) % 10;

        // Check for blockages
        checkForBlockage();

        // Check probe agreement
        if (redundancy_status.probe_agreement_score < 0.8f) {
            fault_state_.disagreement_counter++;
            if (fault_state_.disagreement_counter > 50) {  // 1 second at 50Hz
                current_air_data_.failure_mode =
                    PitotStaticFailureMode::CROSS_PROBE_DISAGREEMENT;
            }
        } else {
            fault_state_.disagreement_counter = 0;
        }

        // Check individual probe health
        for (const auto& probe : probe_status_) {
            // Heater fault detection
            if (probe.heater_on &&
                (probe.heater_current_a < HEATER_CURRENT_MIN_A ||
                 probe.heater_current_a > HEATER_CURRENT_MAX_A)) {
                const_cast<PitotProbeStatus&>(probe).heater_fault = true;
                current_air_data_.failure_mode = PitotStaticFailureMode::PROBE_HEATER_FAILURE;
            }

            // Temperature range check
            if (probe.probe_temperature_c < -55 || probe.probe_temperature_c > 85) {
                current_air_data_.failure_mode =
                    PitotStaticFailureMode::TEMPERATURE_OUT_OF_RANGE;
            }
        }

        // Use redundancy manager for system-wide fault detection
        PitotStaticFailureMode detected_fault =
            PitotStaticRedundancyManager::detectSystemFault(probe_status_, measurements);

        if (detected_fault != PitotStaticFailureMode::NONE) {
            current_air_data_.failure_mode = detected_fault;
        }
    }

public:
    /**
     * @brief Perform frozen pitot detection with full aircraft state
     *
     * This method should be called by a higher-level system that has access
     * to the full AircraftState (INS, GPS, etc)
     *
     * @param aircraft_state Current aircraft state from all sensors
     * @return True if frozen pitot detected
     */
    bool detectFrozenPitot(const ap::AircraftState& aircraft_state) {
        if (!frozen_pitot_detector_ || !physics_validator_) {
            return false;
        }

        // Add current data to history
        aircraft_state_history_.push_back(aircraft_state);
        air_data_history_.push_back(current_air_data_);

        // Maintain history size
        if (aircraft_state_history_.size() > MAX_HISTORY_FOR_TREND) {
            aircraft_state_history_.erase(aircraft_state_history_.begin());
            air_data_history_.erase(air_data_history_.begin());
        }

        // Get all probe measurements for system-wide detection
        std::vector<AirDataMeasurements> probe_measurements;
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            AirDataMeasurements measurement;
            if (readProbe(i, measurement)) {
                probe_measurements.push_back(measurement);
            }
        }

        // Run frozen pitot detection
        auto system_result = frozen_pitot_detector_->detectSystemWide(
            probe_measurements, aircraft_state, probe_status_);

        bool frozen_detected = false;

        // Check if frozen pitot is confirmed
        if (system_result.system_wide_frozen || system_result.num_affected_probes > 0) {
            frozen_detected = true;

            // Update failure mode
            if (current_air_data_.failure_mode == PitotStaticFailureMode::NONE) {
                current_air_data_.failure_mode = PitotStaticFailureMode::PITOT_BLOCKAGE;
            }

            // Log detection details
            for (const auto& probe_result : system_result.probe_results) {
                if (probe_result.status == FrozenPitotDetector::DetectionStatus::CONFIRMED ||
                    probe_result.status == FrozenPitotDetector::DetectionStatus::CRITICAL) {
                    // Log: Frozen pitot detected on probe X with confidence Y
                    // Time to detect: Z ms
                }
            }
        }

        // Run physics validation
        auto physics_result = physics_validator_->validate(aircraft_state, current_air_data_);
        if (!physics_result.passed) {
            // Check for frozen pitot specific signature
            float anomaly_score = 0;
            if (physics_validator_->checkFrozenPitotSignature(aircraft_state,
                                                               current_air_data_,
                                                               anomaly_score)) {
                if (anomaly_score > 0.7f) {
                    frozen_detected = true;
                    if (current_air_data_.failure_mode == PitotStaticFailureMode::NONE) {
                        current_air_data_.failure_mode = PitotStaticFailureMode::PITOT_BLOCKAGE;
                    }
                }
            }
        }

        // Run trend analysis if we have enough history
        if (aircraft_state_history_.size() >= 20) {
            auto trend_result = trend_analyzer_->analyzeTrends(aircraft_state_history_,
                                                              air_data_history_);
            if (trend_result.frozen_pitot_trend_detected && trend_result.trend_confidence > 0.8f) {
                frozen_detected = true;
                if (current_air_data_.failure_mode == PitotStaticFailureMode::NONE) {
                    current_air_data_.failure_mode = PitotStaticFailureMode::PITOT_BLOCKAGE;
                }
            }
        }

        return frozen_detected;
    }

    /**
     * @brief Get frozen pitot detection results for diagnostics
     */
    std::vector<FrozenPitotDetector::DetectionResult> getFrozenPitotHistory() const {
        if (!frozen_pitot_detector_) {
            return {};
        }
        // Would need to aggregate from all detectors
        return {};
    }

private:
    
    void checkIcingConditions() {
        // Check for icing conditions
        bool in_visible_moisture = current_air_data_.static_air_temperature_c < ICING_TEMP_THRESHOLD_C &&
                                  current_air_data_.static_air_temperature_c > -40;
        
        if (in_visible_moisture) {
            fault_state_.icing_conditions_detected = true;
            
            // Ensure all heaters are on
            for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
                if (!probe_status_[i].heater_on && config_.has_probe_heating) {
                    enableProbeHeating(i, true);
                }
            }
        }
        
        // Check heater effectiveness
        auto now = std::chrono::steady_clock::now();
        if (now - fault_state_.last_heater_check > std::chrono::seconds(10)) {
            fault_state_.last_heater_check = now;
            
            for (const auto& probe : probe_status_) {
                if (probe.heater_on && probe.probe_temperature_c < 10.0f) {
                    // Heater not maintaining temperature
                    current_air_data_.failure_mode = PitotStaticFailureMode::ICING_CONDITIONS;
                }
            }
        }
    }
    
    void updatePerformanceMetrics(std::chrono::steady_clock::time_point start_time) {
        auto end_time = std::chrono::steady_clock::now();
        auto latency_ms = std::chrono::duration<float, std::milli>(
            end_time - start_time).count();
        
        performance_.update_count++;
        performance_.max_latency_ms = std::max(performance_.max_latency_ms, latency_ms);
        performance_.avg_latency_ms = 
            (performance_.avg_latency_ms * (performance_.update_count - 1) + latency_ms) / 
            performance_.update_count;
        
        // Check DO-178C timing requirements
        if (latency_ms > PitotStaticConfig::MAX_LATENCY_MS) {
            performance_.missed_updates++;
            // Log timing violation
        }
        
        performance_.last_update = end_time;
    }
    
    void loadDefaultCalibration() {
        // Load default position error correction
        calibration_.position_error.num_points = 5;
        calibration_.position_error.ias_points_kts = {0, 100, 200, 300, 400};
        calibration_.position_error.cas_corrections_kts = {0, 0, -1, -2, -3};
        
        // Default probe calibrations
        for (uint8_t i = 0; i < config_.num_pitot_probes; i++) {
            calibration_.probe_calibrations[i].pressure_offset_pa = 0;
            calibration_.probe_calibrations[i].pressure_scale = 1.0;
            calibration_.probe_calibrations[i].temperature_offset_c = 0;
            calibration_.probe_calibrations[i].is_valid = true;
        }
        
        // System lag constants
        calibration_.altitude_lag_constant_s = 0.5f;
        calibration_.airspeed_lag_constant_s = 0.3f;
    }
    
    bool testProbeHeater(uint8_t probe_id) {
        // Test heater by enabling and monitoring current draw
        enableProbeHeating(probe_id, true);
        
        // Wait for heater to stabilize
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        
        // Check current draw
        return probe_status_[probe_id].heater_current_a > HEATER_CURRENT_MIN_A &&
               probe_status_[probe_id].heater_current_a < HEATER_CURRENT_MAX_A;
    }
    
    float calculatePressureVariance() const {
        // Calculate variance in pressure history
        float sum = 0, sum_sq = 0;
        for (int i = 0; i < 10; i++) {
            sum += fault_state_.pressure_history_pa[i];
            sum_sq += fault_state_.pressure_history_pa[i] * fault_state_.pressure_history_pa[i];
        }
        
        float mean = sum / 10;
        float variance = (sum_sq / 10) - (mean * mean);
        
        return std::sqrt(variance);
    }
    
    // Data extraction helpers for HAL hardware integration
    // Per IR-SIF-01, IR-SIF-03 sensor interface requirements

    float extractPitotPressure(const hal::RawSensorData& data) {
        // Priority 1: Check for ARINC 429 air data computer input per IR-SIF-01
        const auto* arinc_word = data.getARINCWord(ARINC_LABEL_PITOT_PRESSURE);
        if (arinc_word && arinc_word->data_valid) {
            // ARINC 429 BNR format: 19 bit data field with sign
            // Resolution: 0.5 Pa, Range: 0 to 131072 Pa (above sea level)
            int32_t signed_data = static_cast<int32_t>(arinc_word->data);
            if (signed_data & 0x40000) {
                signed_data |= 0xFFF80000;
            }
            float pressure_pa = static_cast<float>(signed_data) * 0.5f;
            if (pressure_pa >= PRESSURE_MIN_PA && pressure_pa <= PRESSURE_MAX_PA) {
                return pressure_pa;
            }
        }

        // Priority 2: Check for direct ADC channel input per IR-SIF-03
        const auto* adc_data = data.getADCChannel(ADC_CHANNEL_PITOT_PRESSURE);
        if (adc_data && adc_data->valid && !adc_data->overrange && !adc_data->underrange) {
            float pressure_pa = (adc_data->voltage_v - PRESSURE_OFFSET_V) * PRESSURE_SCALE_PA_PER_V;
            if (pressure_pa >= PRESSURE_MIN_PA && pressure_pa <= PRESSURE_MAX_PA) {
                return pressure_pa;
            }
        }

        // Fallback: Return sea level pressure as default safe value
        return 101325.0f;
    }

    float extractStaticPressure(const hal::RawSensorData& data) {
        // Priority 1: ARINC 429 static pressure from air data computer
        const auto* arinc_word = data.getARINCWord(ARINC_LABEL_STATIC_PRESSURE);
        if (arinc_word && arinc_word->data_valid) {
            int32_t signed_data = static_cast<int32_t>(arinc_word->data);
            if (signed_data & 0x40000) {
                signed_data |= 0xFFF80000;
            }
            float pressure_pa = static_cast<float>(signed_data) * 0.5f;
            if (pressure_pa >= PRESSURE_MIN_PA && pressure_pa <= PRESSURE_MAX_PA) {
                return pressure_pa;
            }
        }

        // Priority 2: Direct ADC channel for analog static pressure sensor
        const auto* adc_data = data.getADCChannel(ADC_CHANNEL_STATIC_PRESSURE_1);
        if (adc_data && adc_data->valid && !adc_data->overrange && !adc_data->underrange) {
            float pressure_pa = (adc_data->voltage_v - PRESSURE_OFFSET_V) * PRESSURE_SCALE_PA_PER_V;
            if (pressure_pa >= PRESSURE_MIN_PA && pressure_pa <= PRESSURE_MAX_PA) {
                return pressure_pa;
            }
        }

        // Priority 3: Secondary static port as backup
        const auto* adc_data_backup = data.getADCChannel(ADC_CHANNEL_STATIC_PRESSURE_2);
        if (adc_data_backup && adc_data_backup->valid && !adc_data_backup->overrange) {
            float pressure_pa = (adc_data_backup->voltage_v - PRESSURE_OFFSET_V) * PRESSURE_SCALE_PA_PER_V;
            if (pressure_pa >= PRESSURE_MIN_PA && pressure_pa <= PRESSURE_MAX_PA) {
                return pressure_pa;
            }
        }

        return 101325.0f;
    }

    float extractTotalTemperature(const hal::RawSensorData& data) {
        // Priority 1: ARINC 429 total air temperature
        const auto* arinc_word = data.getARINCWord(ARINC_LABEL_TOTAL_AIR_TEMP);
        if (arinc_word && arinc_word->data_valid) {
            // ARINC 429 BNR format for temperature: Resolution 0.015625 deg C
            int32_t signed_data = static_cast<int32_t>(arinc_word->data);
            if (signed_data & 0x40000) {
                signed_data |= 0xFFF80000;
            }
            float temp_c = static_cast<float>(signed_data) * 0.015625f;
            if (temp_c >= -70.0f && temp_c <= 85.0f) {
                return temp_c;
            }
        }

        // Priority 2: Direct ADC from temperature sensor
        const auto* adc_data = data.getADCChannel(ADC_CHANNEL_TOTAL_TEMPERATURE);
        if (adc_data && adc_data->valid && !adc_data->overrange && !adc_data->underrange) {
            float temp_c = (adc_data->voltage_v * TEMP_SCALE_C_PER_V) + TEMP_OFFSET_C;
            if (temp_c >= -70.0f && temp_c <= 85.0f) {
                return temp_c;
            }
        }

        // Fallback: ISA sea level temperature
        return 15.0f;
    }

    float extractProbeTemperature(const hal::RawSensorData& data) {
        // Priority 1: ARINC 429 probe temperature for heater control
        const auto* arinc_word = data.getARINCWord(ARINC_LABEL_PROBE_TEMP);
        if (arinc_word && arinc_word->data_valid) {
            int32_t signed_data = static_cast<int32_t>(arinc_word->data);
            if (signed_data & 0x40000) {
                signed_data |= 0xFFF80000;
            }
            float temp_c = static_cast<float>(signed_data) * 0.015625f;
            if (temp_c >= -60.0f && temp_c <= 200.0f) {
                return temp_c;
            }
        }

        // Priority 2: Direct ADC from probe temperature sensor
        const auto* adc_data = data.getADCChannel(ADC_CHANNEL_PROBE_TEMPERATURE);
        if (adc_data && adc_data->valid && !adc_data->overrange && !adc_data->underrange) {
            float temp_c = (adc_data->voltage_v * TEMP_SCALE_C_PER_V) + TEMP_OFFSET_C;
            if (temp_c >= -60.0f && temp_c <= 200.0f) {
                return temp_c;
            }
        }

        // Fallback: ambient temperature estimate
        return 20.0f;
    }

    float extractHeaterCurrent(const hal::RawSensorData& data) {
        // Priority 1: ARINC 429 discrete word with heater status bits
        const auto* arinc_word = data.getARINCWord(ARINC_LABEL_HEATER_STATUS);
        if (arinc_word && arinc_word->data_valid) {
            // Heater current encoded in bits 10 to 17 (8 bits, 0.05A resolution)
            uint8_t current_code = static_cast<uint8_t>((arinc_word->data >> 0) & 0xFF);
            float current_a = static_cast<float>(current_code) * 0.05f;
            if (current_a >= 0.0f && current_a <= 10.0f) {
                return current_a;
            }
        }

        // Priority 2: Direct ADC from heater current sense shunt
        const auto* adc_data = data.getADCChannel(ADC_CHANNEL_HEATER_CURRENT);
        if (adc_data && adc_data->valid && !adc_data->overrange && !adc_data->underrange) {
            float current_a = adc_data->voltage_v * CURRENT_SCALE_A_PER_V;
            if (current_a >= 0.0f && current_a <= 10.0f) {
                return current_a;
            }
        }

        // Priority 3: Check discrete input for heater on/off status
        if (data.getDiscreteInput(0)) {
            return 2.0f;
        }

        return 0.0f;
    }
};

// Air Data Computer implementation
AirDataMeasurements AirDataComputer::computeAirData(
    float pitot_pressure_pa,
    float static_pressure_pa,
    float total_temperature_c,
    const PitotStaticCalibration& calibration,
    const ADCConfig& config) {
    
    AirDataMeasurements result;
    
    // Basic pressure calculations
    result.static_pressure_pa = static_pressure_pa;
    result.impact_pressure_pa = pitot_pressure_pa;
    result.dynamic_pressure_pa = pitot_pressure_pa - static_pressure_pa;
    
    // Compute airspeeds
    result.indicated_airspeed_kts = computeIndicatedAirspeed(result.dynamic_pressure_pa);
    result.calibrated_airspeed_kts = computeCalibratedAirspeed(
        result.indicated_airspeed_kts, calibration);
    
    // Compute altitude
    result.pressure_altitude_ft = computePressureAltitude(
        static_pressure_pa, config.sea_level_pressure_hpa);
    
    // Apply static source error correction
    if (config.enable_mach_calc) {
        result.mach_number = computeMachNumber(pitot_pressure_pa, static_pressure_pa);
        
        if (config.enable_ssec) {
            float correction = applyStaticSourceError(
                result.pressure_altitude_ft, result.mach_number, calibration);
            result.pressure_altitude_ft += correction;
        }
    }
    
    // Temperature calculations
    result.total_air_temperature_c = total_temperature_c;
    result.static_air_temperature_c = computeStaticAirTemperature(
        total_temperature_c, result.mach_number);
    
    // True airspeed
    if (config.enable_true_airspeed_calc) {
        result.true_airspeed_kts = computeTrueAirspeed(
            result.calibrated_airspeed_kts, 
            result.pressure_altitude_ft,
            result.static_air_temperature_c);
    }
    
    // Density altitude
    result.density_altitude_ft = computeDensityAltitude(
        result.pressure_altitude_ft, result.static_air_temperature_c);
    
    // Air density
    float pressure_ratio = static_pressure_pa / 101325.0f;  // Sea level standard
    float temperature_k = result.static_air_temperature_c + 273.15f;
    result.air_density_kg_m3 = (pressure_ratio * 101325.0f) / (287.05f * temperature_k);
    
    // Accuracy estimates (simplified)
    result.airspeed_accuracy_kts = 2.0f + 0.02f * result.calibrated_airspeed_kts;
    result.altitude_accuracy_ft = 50.0f + 0.001f * result.pressure_altitude_ft;
    result.vs_accuracy_ft_min = 50.0f;
    
    result.data_valid = validateAirspeed(result.indicated_airspeed_kts, result.pressure_altitude_ft) &&
                       validateAltitude(result.pressure_altitude_ft) &&
                       validateMachNumber(result.mach_number, result.pressure_altitude_ft);
    
    return result;
}

float AirDataComputer::computeIndicatedAirspeed(float dynamic_pressure_pa) {
    // IAS from dynamic pressure using standard formula
    if (dynamic_pressure_pa < 0) return 0;
    
    const float rho0 = 1.225f;  // Sea level air density kg/m³
    float velocity_ms = std::sqrt(2.0f * dynamic_pressure_pa / rho0);
    
    // Convert m/s to knots
    return velocity_ms * 1.94384f;
}

float AirDataComputer::computeCalibratedAirspeed(float ias_kts, 
                                                 const PitotStaticCalibration& cal) {
    return ias_kts + applyPositionError(ias_kts, cal);
}

float AirDataComputer::computeTrueAirspeed(float cas_kts, float pressure_altitude_ft, 
                                          float sat_c) {
    // TAS = CAS * sqrt(rho0/rho)
    // Where rho is actual air density, rho0 is sea level standard
    
    float temperature_k = sat_c + 273.15f;
    float pressure_ratio = std::pow(1.0f - 0.0065f * pressure_altitude_ft * 0.3048f / 288.15f, 5.256f);
    float density_ratio = pressure_ratio * 288.15f / temperature_k;
    
    return cas_kts / std::sqrt(density_ratio);
}

float AirDataComputer::computeMachNumber(float impact_pressure_pa, float static_pressure_pa) {
    if (static_pressure_pa <= 0) return 0;
    
    float pressure_ratio = impact_pressure_pa / static_pressure_pa;
    
    // Subsonic Mach calculation (Rayleigh formula)
    // M = sqrt(5 * ((Pt/Ps)^(2/7) - 1))
    float mach = std::sqrt(5.0f * (std::pow(pressure_ratio, 2.0f/7.0f) - 1.0f));
    
    // Limit to reasonable range
    return std::min(mach, 1.0f);
}

float AirDataComputer::computePressureAltitude(float static_pressure_pa, float qnh_hpa) {
    float qnh_pa = qnh_hpa * 100.0f;
    
    // International Standard Atmosphere formula
    // H = 44330 * (1 - (P/P0)^(1/5.256))
    float altitude_m = 44330.0f * (1.0f - std::pow(static_pressure_pa / qnh_pa, 1.0f/5.256f));
    
    // Convert to feet
    return altitude_m * 3.28084f;
}

float AirDataComputer::computeDensityAltitude(float pressure_altitude_ft, float sat_c) {
    // ISA temperature at pressure altitude
    float isa_temp_c = 15.0f - 0.00198f * pressure_altitude_ft;
    
    // Temperature deviation from ISA
    float temp_dev_c = sat_c - isa_temp_c;
    
    // Density altitude correction: ~120 ft per degree C
    return pressure_altitude_ft + 120.0f * temp_dev_c;
}

float AirDataComputer::computeStaticAirTemperature(float total_temp_c, float mach) {
    // SAT = TAT / (1 + 0.2 * M^2)
    // Recovery factor assumed to be 1.0
    
    float recovery_factor = 1.0f;
    float temp_rise_factor = 1.0f + 0.2f * recovery_factor * mach * mach;
    
    return total_temp_c / temp_rise_factor;
}

float AirDataComputer::applyPositionError(float ias_kts, const PitotStaticCalibration& cal) {
    const auto& pe = cal.position_error;
    
    if (pe.num_points < 2) return 0;
    
    // Linear interpolation
    for (uint8_t i = 1; i < pe.num_points; i++) {
        if (ias_kts <= pe.ias_points_kts[i]) {
            float x0 = pe.ias_points_kts[i-1];
            float x1 = pe.ias_points_kts[i];
            float y0 = pe.cas_corrections_kts[i-1];
            float y1 = pe.cas_corrections_kts[i];
            
            return y0 + (y1 - y0) * (ias_kts - x0) / (x1 - x0);
        }
    }
    
    // Extrapolate beyond last point
    return pe.cas_corrections_kts[pe.num_points - 1];
}

float AirDataComputer::applyStaticSourceError(float altitude_ft, float mach,
                                             const PitotStaticCalibration& cal) {
    // Bilinear interpolation on Mach/altitude table per DR-FCC-04 deterministic scheduling
    const auto& sse = cal.static_source_error;

    // Find Mach interpolation indices and fraction
    int mach_idx = 0;
    float mach_frac = 0.0f;
    for (int i = 0; i < 9; ++i) {
        if (mach >= sse.mach_points[i] && mach < sse.mach_points[i + 1]) {
            mach_idx = i;
            float delta = sse.mach_points[i + 1] - sse.mach_points[i];
            mach_frac = (delta > 1e-6f) ? (mach - sse.mach_points[i]) / delta : 0.0f;
            break;
        }
        if (i == 8) {
            mach_idx = (mach < sse.mach_points[0]) ? 0 : 8;
            mach_frac = (mach < sse.mach_points[0]) ? 0.0f : 1.0f;
        }
    }

    // Find altitude interpolation indices and fraction
    int alt_idx = 0;
    float alt_frac = 0.0f;
    for (int i = 0; i < 9; ++i) {
        if (altitude_ft >= sse.altitude_points_ft[i] && altitude_ft < sse.altitude_points_ft[i + 1]) {
            alt_idx = i;
            float delta = sse.altitude_points_ft[i + 1] - sse.altitude_points_ft[i];
            alt_frac = (delta > 1e-6f) ? (altitude_ft - sse.altitude_points_ft[i]) / delta : 0.0f;
            break;
        }
        if (i == 8) {
            alt_idx = (altitude_ft < sse.altitude_points_ft[0]) ? 0 : 8;
            alt_frac = (altitude_ft < sse.altitude_points_ft[0]) ? 0.0f : 1.0f;
        }
    }

    // Bilinear interpolation of correction values
    float c00 = sse.corrections_ft[mach_idx][alt_idx];
    float c10 = sse.corrections_ft[mach_idx + 1][alt_idx];
    float c01 = sse.corrections_ft[mach_idx][alt_idx + 1];
    float c11 = sse.corrections_ft[mach_idx + 1][alt_idx + 1];

    float c0 = c00 + mach_frac * (c10 - c00);
    float c1 = c01 + mach_frac * (c11 - c01);

    return c0 + alt_frac * (c1 - c0);
}

bool AirDataComputer::validateAirspeed(float ias_kts, float altitude_ft) {
    // Check reasonable bounds
    if (ias_kts < 0 || ias_kts > 600) return false;
    
    // Check against altitude (max TAS decreases with altitude)
    float max_tas_kts = 600 - altitude_ft / 100;  // Simplified
    
    return ias_kts < max_tas_kts;
}

bool AirDataComputer::validateAltitude(float altitude_ft) {
    // Reasonable bounds for aircraft operation
    return altitude_ft > -2000 && altitude_ft < 60000;
}

bool AirDataComputer::validateVerticalSpeed(float vs_ft_min) {
    // Maximum realistic vertical speeds
    return std::abs(vs_ft_min) < 10000;
}

bool AirDataComputer::validateMachNumber(float mach, float altitude_ft) {
    if (mach < 0 || mach > 1.0) return false;
    
    // Mach number should increase with altitude for constant TAS
    // This is a simplified check
    return true;
}

// Redundancy Manager implementation
AirDataMeasurements PitotStaticRedundancyManager::processRedundantMeasurements(
    const std::vector<AirDataMeasurements>& measurements,
    PitotStaticConfig::RedundancyMode mode,
    RedundancyStatus& status) {
    
    status.num_valid_probes = measurements.size();
    status.redundancy_available = (measurements.size() > 1);
    status.failover_occurred = false;
    
    if (measurements.empty()) {
        return AirDataMeasurements{};
    }
    
    // Single measurement - no redundancy processing needed
    if (measurements.size() == 1) {
        status.selected_probe = measurements[0].active_pitot_probe;
        status.probe_agreement_score = 1.0f;
        return measurements[0];
    }
    
    AirDataMeasurements result;
    
    switch (mode) {
        case PitotStaticConfig::RedundancyMode::SINGLE_SELECT:
            // Use first valid measurement
            result = measurements[0];
            status.selected_probe = result.active_pitot_probe;
            break;
            
        case PitotStaticConfig::RedundancyMode::AVERAGING:
            // Average all valid measurements
            result = averageMeasurements(measurements);
            status.selected_probe = 0xFF;  // No single probe selected
            break;
            
        case PitotStaticConfig::RedundancyMode::VOTING:
            // Median select for fault tolerance
            result = medianSelectMeasurements(measurements);
            status.selected_probe = result.active_pitot_probe;
            break;
            
        case PitotStaticConfig::RedundancyMode::MONITOR_COMPARE:
            // Compare and flag disagreements
            result = measurements[0];  // Use primary
            status.selected_probe = result.active_pitot_probe;
            
            // Check agreement with monitor
            if (measurements.size() > 1) {
                bool agree = compareProbes(measurements[0], measurements[1]);
                if (!agree) {
                    status.detected_failure = PitotStaticFailureMode::CROSS_PROBE_DISAGREEMENT;
                }
            }
            break;
    }
    
    // Calculate probe agreement score
    status.probe_agreement_score = calculateAgreementScore(measurements);
    
    // Set number of valid probes in result
    result.num_valid_probes = status.num_valid_probes;
    
    return result;
}

bool PitotStaticRedundancyManager::compareProbes(const AirDataMeasurements& probe1,
                                                const AirDataMeasurements& probe2,
                                                float tolerance_kts,
                                                float altitude_tolerance_ft) {
    // Compare key parameters
    float airspeed_diff = std::abs(probe1.calibrated_airspeed_kts - 
                                  probe2.calibrated_airspeed_kts);
    float altitude_diff = std::abs(probe1.pressure_altitude_ft - 
                                  probe2.pressure_altitude_ft);
    
    return (airspeed_diff <= tolerance_kts) && 
           (altitude_diff <= altitude_tolerance_ft);
}

PitotStaticFailureMode PitotStaticRedundancyManager::detectSystemFault(
    const std::vector<PitotProbeStatus>& probe_status,
    const std::vector<AirDataMeasurements>& measurements) {
    
    // Check for common failure modes across all probes
    uint32_t heater_failures = 0;
    uint32_t invalid_probes = 0;
    
    for (const auto& probe : probe_status) {
        if (probe.heater_fault) heater_failures++;
        if (!probe.is_valid) invalid_probes++;
    }
    
    // All heaters failed - likely power issue
    if (heater_failures == probe_status.size()) {
        return PitotStaticFailureMode::ELECTRICAL_FAILURE;
    }
    
    // All probes invalid - system-wide issue
    if (invalid_probes == probe_status.size()) {
        return PitotStaticFailureMode::PRESSURE_SENSOR_FAILURE;
    }
    
    // Check for common-mode blockage (all reading same despite altitude change)
    if (measurements.size() > 1) {
        bool all_similar = true;
        for (size_t i = 1; i < measurements.size(); i++) {
            if (!compareProbes(measurements[0], measurements[i], 1.0f, 10.0f)) {
                all_similar = false;
                break;
            }
        }
        
        if (all_similar && std::abs(measurements[0].filtered_vs_ft_min) > 100) {
            return PitotStaticFailureMode::STATIC_BLOCKAGE;
        }
    }
    
    return PitotStaticFailureMode::NONE;
}

uint8_t PitotStaticRedundancyManager::selectBestProbe(
    const std::vector<PitotProbeStatus>& probe_status) {
    
    uint8_t best_probe = 0;
    float best_score = -1.0f;
    
    for (uint8_t i = 0; i < probe_status.size(); i++) {
        float score = 0.0f;
        
        // Score based on validity
        if (probe_status[i].is_valid) score += 50.0f;
        
        // Score based on heater status
        if (!probe_status[i].heater_fault) score += 20.0f;
        if (probe_status[i].heater_on) score += 10.0f;
        
        // Score based on time since last valid
        auto time_since_valid = std::chrono::steady_clock::now() - 
                               probe_status[i].last_valid_time;
        if (time_since_valid < std::chrono::seconds(1)) score += 20.0f;
        
        // Penalize fault flags
        score -= __builtin_popcount(probe_status[i].fault_flags) * 10.0f;
        
        if (score > best_score) {
            best_score = score;
            best_probe = i;
        }
    }
    
    return best_probe;
}

// Helper function for averaging measurements
AirDataMeasurements PitotStaticRedundancyManager::averageMeasurements(
    const std::vector<AirDataMeasurements>& measurements) {
    
    AirDataMeasurements result = measurements[0];
    
    if (measurements.size() == 1) return result;
    
    // Average key parameters
    float sum_ias = 0, sum_cas = 0, sum_tas = 0;
    float sum_alt = 0, sum_vs = 0, sum_mach = 0;
    
    for (const auto& m : measurements) {
        sum_ias += m.indicated_airspeed_kts;
        sum_cas += m.calibrated_airspeed_kts;
        sum_tas += m.true_airspeed_kts;
        sum_alt += m.pressure_altitude_ft;
        sum_vs += m.filtered_vs_ft_min;
        sum_mach += m.mach_number;
    }
    
    float n = measurements.size();
    result.indicated_airspeed_kts = sum_ias / n;
    result.calibrated_airspeed_kts = sum_cas / n;
    result.true_airspeed_kts = sum_tas / n;
    result.pressure_altitude_ft = sum_alt / n;
    result.filtered_vs_ft_min = sum_vs / n;
    result.mach_number = sum_mach / n;
    
    return result;
}

// Helper function for median selection
AirDataMeasurements PitotStaticRedundancyManager::medianSelectMeasurements(
    const std::vector<AirDataMeasurements>& measurements) {
    
    if (measurements.size() < 3) {
        return averageMeasurements(measurements);
    }
    
    // For 3 probes, select the middle value
    std::vector<float> airspeeds, altitudes;
    for (const auto& m : measurements) {
        airspeeds.push_back(m.calibrated_airspeed_kts);
        altitudes.push_back(m.pressure_altitude_ft);
    }
    
    std::sort(airspeeds.begin(), airspeeds.end());
    std::sort(altitudes.begin(), altitudes.end());
    
    // Find measurement closest to median values
    size_t median_idx = measurements.size() / 2;
    float median_airspeed = airspeeds[median_idx];
    float median_altitude = altitudes[median_idx];
    
    size_t best_idx = 0;
    float best_distance = std::numeric_limits<float>::max();
    
    for (size_t i = 0; i < measurements.size(); i++) {
        float distance = std::abs(measurements[i].calibrated_airspeed_kts - median_airspeed) +
                        std::abs(measurements[i].pressure_altitude_ft - median_altitude) / 100.0f;
        
        if (distance < best_distance) {
            best_distance = distance;
            best_idx = i;
        }
    }
    
    return measurements[best_idx];
}

// Helper function to calculate agreement score
float PitotStaticRedundancyManager::calculateAgreementScore(
    const std::vector<AirDataMeasurements>& measurements) {
    
    if (measurements.size() < 2) return 1.0f;
    
    float total_score = 0.0f;
    float comparisons = 0;
    
    for (size_t i = 0; i < measurements.size(); i++) {
        for (size_t j = i + 1; j < measurements.size(); j++) {
            // Calculate normalized difference
            float airspeed_diff = std::abs(measurements[i].calibrated_airspeed_kts - 
                                          measurements[j].calibrated_airspeed_kts);
            float altitude_diff = std::abs(measurements[i].pressure_altitude_ft - 
                                          measurements[j].pressure_altitude_ft);
            
            // Normalize to 0-1 score
            float airspeed_score = 1.0f - std::min(airspeed_diff / 20.0f, 1.0f);
            float altitude_score = 1.0f - std::min(altitude_diff / 200.0f, 1.0f);
            
            total_score += (airspeed_score + altitude_score) / 2.0f;
            comparisons++;
        }
    }
    
    return total_score / comparisons;
}

} // namespace sensors
} // namespace autopilot
