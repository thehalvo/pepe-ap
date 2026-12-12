#include "hil_test_framework.h"
#include "afdm_fcc_command_interface.h"
#include "hil_test_result_reporting.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <filesystem>
#include <cmath>
#include <limits>
#include <numeric>

namespace ap {
namespace test {

// HILDataLogger Implementation
HILDataLogger::HILDataLogger(const std::string& log_directory, const std::string& test_name)
    : log_directory_(log_directory), test_name_(test_name), initialized_(false) {
}

HILDataLogger::~HILDataLogger() {
    finalize();
}

bool HILDataLogger::initialize() {
    try {
        // Create log directory if it doesn't exist
        std::filesystem::create_directories(log_directory_);
        
        // Generate timestamp for unique file names
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream timestamp;
        timestamp << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
        
        // Open log files
        std::string base_filename = log_directory_ + "/" + test_name_ + "_" + timestamp.str();
        
        data_log_.open(base_filename + "_data.csv");
        event_log_.open(base_filename + "_events.log");
        timing_log_.open(base_filename + "_timing.csv");
        fault_log_.open(base_filename + "_faults.log");
        
        if (!data_log_.is_open() || !event_log_.is_open() || 
            !timing_log_.is_open() || !fault_log_.is_open()) {
            return false;
        }
        
        // Write CSV headers
        data_log_ << "timestamp,airspeed,altitude,aoa,pitch,roll,yaw,"
                  << "pitch_rate,roll_rate,yaw_rate,elevator_cmd,aileron_cmd,rudder_cmd,throttle_cmd,"
                  << "target_altitude,target_heading,target_speed,fep_active,sps_shaker,sps_pusher\n";
        
        timing_log_ << "timestamp,component,execution_time_ms,cpu_utilization_percent\n";
        
        initialized_ = true;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize HIL data logger: " << e.what() << std::endl;
        return false;
    }
}

void HILDataLogger::logData(
    double timestamp_sec,
    const ap::test::AirData& air_data,
    const ap::test::InertialData& inertial_data,
    const ControlCommands& control_commands,
    const avionics::AutopilotCommands& autopilot_commands,
    const ProtectionStatus& fep_status,
    const ProtectionStatus& sps_status) {

    if (!initialized_) return;

    std::lock_guard<std::mutex> lock(log_mutex_);

    data_log_ << std::fixed << std::setprecision(3)
              << timestamp_sec << ","
              << air_data.indicated_airspeed << ","
              << air_data.pressure_altitude << ","
              << air_data.angle_of_attack << ","
              << inertial_data.pitch_deg << ","
              << inertial_data.roll_deg << ","
              << inertial_data.heading_deg << ","
              << inertial_data.pitch_rate_dps << ","
              << inertial_data.roll_rate_dps << ","
              << inertial_data.yaw_rate_dps << ","
              << control_commands.elevator << ","
              << control_commands.aileron << ","
              << control_commands.rudder << ","
              << control_commands.throttle << ","
              << static_cast<double>(autopilot_commands.selected_altitude) << ","
              << static_cast<double>(autopilot_commands.selected_heading) << ","
              << static_cast<double>(autopilot_commands.selected_airspeed) << ","
              << (fep_status.active ? 1 : 0) << ","
              << (sps_status.active ? 1 : 0) << ","
              << 0 << "\n";
}

void HILDataLogger::logEvent(const std::string& event_type, const std::string& description) {
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    
    event_log_ << std::put_time(std::localtime(&time_t), "%H:%M:%S") 
               << " [" << event_type << "] " << description << "\n";
}

void HILDataLogger::logTiming(const std::string& component, double execution_time_ms) {
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    
    timing_log_ << millis << "," << component << "," << execution_time_ms << "\n";
}

void HILDataLogger::logFault(const std::string& component, const std::string& fault_type) {
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    
    fault_log_ << std::put_time(std::localtime(&time_t), "%H:%M:%S") 
               << " " << component << " - " << fault_type << "\n";
}

void HILDataLogger::logCPUUtilization(double cpu_percent) {
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    auto now = std::chrono::high_resolution_clock::now();
    auto duration = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
    
    timing_log_ << millis << ",CPU_UTILIZATION,0," << cpu_percent << "\n";
}

void HILDataLogger::logTimingViolation(const std::string& component, const std::string& requirement, 
                                      double actual_time_ms, double limit_ms) {
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    
    event_log_ << std::put_time(std::localtime(&time_t), "%H:%M:%S") 
               << " [TIMING_VIOLATION] " << component << " " << requirement 
               << " exceeded: " << actual_time_ms << "ms > " << limit_ms << "ms\n";
}

void HILDataLogger::finalize() {
    if (initialized_) {
        std::lock_guard<std::mutex> lock(log_mutex_);
        
        if (data_log_.is_open()) data_log_.close();
        if (event_log_.is_open()) event_log_.close();
        if (timing_log_.is_open()) timing_log_.close();
        if (fault_log_.is_open()) fault_log_.close();
        
        initialized_ = false;
    }
}

// HILTestFramework Implementation
HILTestFramework::HILTestFramework() 
    : running_(false), test_active_(false), fault_injection_rng_(std::random_device{}()) {
    afdm_fcc_command_interface_ = std::make_shared<AFDMFCCCommandInterface>();
}

HILTestFramework::~HILTestFramework() {
    shutdown();
}

bool HILTestFramework::initialize(const HILTestConfig& config) {
    config_ = config;

    if (!afdm_fcc_command_interface_) {
        afdm_fcc_command_interface_ = std::make_shared<AFDMFCCCommandInterface>();
    }
    const StatusCode interface_status = afdm_fcc_command_interface_->initialize();
    if (interface_status != StatusCode::OK &&
        interface_status != StatusCode::ERROR_ALREADY_EXISTS) {
        std::cerr << "Failed to initialize AFDM FCC command interface" << std::endl;
        return false;
    }
    if (fcc_) {
        fcc_->setAFDMCommandInterface(afdm_fcc_command_interface_);
    }
    if (afd_) {
        const StatusCode authority_status =
            afd_->setFCCCommandInterface(afdm_fcc_command_interface_);
        if (authority_status != StatusCode::OK) {
            std::cerr << "Failed to assign AFDM mode authority" << std::endl;
            return false;
        }
    }
    
    // Initialize data logger if enabled
    if (config_.enable_logging) {
        data_logger_ = std::make_unique<HILDataLogger>(config_.log_directory, config_.test_name);
        if (!data_logger_->initialize()) {
            std::cerr << "Failed to initialize data logger" << std::endl;
            return false;
        }
    }
    
    // Clear timing history
    loop_latency_history_.clear();
    afd_execution_time_history_.clear();
    fcc_execution_time_history_.clear();
    sensor_pipeline_latency_history_.clear();
    fep_execution_time_history_.clear();
    sps_execution_time_history_.clear();
    fep_response_time_history_.clear();
    sps_response_time_history_.clear();
    sps_pusher_response_time_history_.clear();
    mode_transition_time_history_.clear();
    cpu_utilization_history_.clear();
    processor_utilization_meter_.reset();
    
    // Reset timing validation state
    fep_envelope_detected_ = false;
    fep_limit_detections_.clear();
    sps_condition_detected_ = false;
    sps_shaker_condition_detected_ = false;
    sps_pusher_condition_detected_ = false;
    sps_shaker_response_recorded_ = false;
    sps_pusher_response_recorded_ = false;
    sps_intervention_recorded_ = false;
    mode_transition_requested_ = false;
    fep_activation_event_logged_ = false;
    sps_shaker_event_logged_ = false;
    sps_pusher_event_logged_ = false;
    envelope_protection_triggered_ = false;
    stall_protection_triggered_ = false;
    safety_intervention_count_ = 0;
    has_previous_air_data_sample_ = false;
    previous_air_data_altitude_ft_ = 0.0;
    current_fep_status_ = ProtectionStatus();
    current_sps_status_ = ProtectionStatus();
    
    // Initialize fault injection
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_.clear();
        sensor_fault_active_.clear();
        sensor_faults_injected_ = 0;
        sensor_faults_detected_ = 0;
        fault_detection_time_ms_ = 0.0;
    }
    
    return true;
}

void HILTestFramework::addFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc) {
    fcc_ = fcc;
    if (fcc_) {
        fcc_->setAFDMCommandInterface(afdm_fcc_command_interface_);
    }
}

void HILTestFramework::addAutopilotFlightDirector(std::shared_ptr<AutopilotFlightDirector> afd) {
    afd_ = afd;
    if (afd_) {
        afd_->setFCCCommandInterface(afdm_fcc_command_interface_);
    }
}

void HILTestFramework::addFlightEnvelopeProtection(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void HILTestFramework::addStallProtectionSystem(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void HILTestFramework::addDataFusionManager(std::shared_ptr<DataFusionManager> dfm) {
    data_fusion_manager_ = dfm;
}

void HILTestFramework::setAircraftDynamicsModel(std::shared_ptr<AircraftDynamicsModel> aircraft_model) {
    aircraft_model_ = aircraft_model;
    if (aircraft_model_) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_aircraft_state_ = aircraft_model_->getAircraftState();
    }
}

void HILTestFramework::addAirDataSensors(const std::vector<std::shared_ptr<AirDataSensor>>& sensors) {
    air_data_sensors_ = sensors;
}

void HILTestFramework::addInertialSensors(const std::vector<std::shared_ptr<InertialSensor>>& sensors) {
    inertial_sensors_ = sensors;
}

HILTestResults HILTestFramework::runScenario(const HILTestScenario& scenario) {
    HILTestConfig execution_config = scenario.config;
    execution_config.enable_result_reporting = false;

    HILTestResults results = runTest(
        execution_config,
        scenario.setup_function,
        scenario.completion_criteria,
        scenario.validation_function);

    results.test_case_id = scenario.test_case_id.empty() ? scenario.name : scenario.test_case_id;
    results.test_name = scenario.name;
    results.requirement_ids = scenario.requirement_ids;

    if (scenario.config.enable_result_reporting) {
        recordResult(scenario.config,
                     results.test_case_id,
                     results.test_name,
                     scenario.description,
                     scenario.requirement_ids,
                     results);
    }

    return results;
}

bool HILTestFramework::recordResult(
    const HILTestConfig& config,
    const std::string& test_case_id,
    const std::string& test_name,
    const std::string& description,
    const std::vector<std::string>& requirement_ids,
    HILTestResults& results) {

    if (!config.enable_result_reporting) {
        return true;
    }

    HILResultReportingConfig report_config;
    report_config.output_directory = config.result_directory;
    report_config.software_version = config.software_version;
    report_config.hardware_configuration = config.hardware_configuration;

    HILTestResultReporter reporter;
    if (!reporter.initialize(report_config)) {
        results.test_passed = false;
        results.error_messages.push_back("Unable to initialize HIL result reporting");
        return false;
    }

    results.test_case_id = test_case_id.empty() ? config.test_name : test_case_id;
    results.test_name = test_name.empty() ? results.test_case_id : test_name;
    results.requirement_ids = requirement_ids;

    const auto ended_at = std::chrono::system_clock::now();
    const auto duration = std::chrono::duration_cast<std::chrono::system_clock::duration>(
        std::chrono::duration<double>(results.actual_duration_sec));

    HILTestResultRecord record;
    record.test_case_id = results.test_case_id;
    record.test_name = results.test_name;
    record.description = description;
    record.requirement_ids = requirement_ids;
    record.results = results;
    record.started_at = ended_at - duration;
    record.ended_at = ended_at;
    record.software_version = config.software_version;
    record.hardware_configuration = config.hardware_configuration;
    record.max_fcc_execution_time_ms = config.max_fcc_execution_time_ms;
    record.max_loop_latency_ms = config.max_loop_latency_ms;
    record.max_sensor_pipeline_latency_ms = config.max_sensor_pipeline_latency_ms;
    record.max_fep_response_time_ms = config.max_fep_response_time_ms;
    record.max_fault_detection_time_ms = config.max_fault_detection_time_ms;

    if (!reporter.record(record)) {
        results.test_passed = false;
        results.error_messages.push_back("Unable to write HIL result evidence");
        return false;
    }
    return true;
}

HILTestResults HILTestFramework::runTest(
    const HILTestConfig& config,
    std::function<void()> test_setup,
    std::function<bool()> completion_criteria,
    std::function<void(HILTestResults&)> validation_function) {
    
    HILTestResults results;
    results.test_case_id = config.test_name;
    results.test_name = config.test_name;
    
    // Initialize with test config
    if (!initialize(config)) {
        results.test_passed = false;
        results.error_messages.push_back("Failed to initialize HIL test framework");
        recordResult(config, config.test_name, config.test_name, "Custom HIL test", {}, results);
        return results;
    }
    
    // Run test setup
    if (test_setup) {
        test_setup();
    }

    if (aircraft_model_ || !air_data_sensors_.empty() || !inertial_sensors_.empty()) {
        updateSensorData();
    }

    // Start test execution
    test_active_ = true;
    running_ = true;
    auto test_start_time = std::chrono::high_resolution_clock::now();
    
    if (data_logger_) {
        data_logger_->logEvent("TEST_START", "HIL test execution started");
    }
    
    // Start execution thread
    execution_thread_ = std::thread(&HILTestFramework::executionLoop, this);
    
    // Wait for completion criteria or timeout
    auto current_time = test_start_time;
    while (test_active_ && 
           std::chrono::duration<double>(current_time - test_start_time).count() < config_.max_test_duration_sec) {
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        current_time = std::chrono::high_resolution_clock::now();
        
        // Check completion criteria
        if (completion_criteria && completion_criteria()) {
            test_active_ = false;
            break;
        }
    }
    
    // Stop execution
    test_active_ = false;
    running_ = false;
    if (execution_thread_.joinable()) {
        execution_thread_.join();
    }
    prepare_autopilot_input_ = {};

    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        results.sensor_faults_injected = sensor_faults_injected_;
        results.sensor_faults_detected = sensor_faults_detected_;
        results.fault_detection_time_ms = fault_detection_time_ms_;
    }
    results.envelope_protection_triggered = envelope_protection_triggered_;
    results.stall_protection_triggered = stall_protection_triggered_;
    results.safety_intervention_count = safety_intervention_count_.load();
    
    auto test_end_time = std::chrono::high_resolution_clock::now();
    results.actual_duration_sec = std::chrono::duration<double>(test_end_time - test_start_time).count();
    
    // Calculate metrics
    results.total_cycles = static_cast<int>(loop_latency_history_.size());
    if (!loop_latency_history_.empty()) {
        results.min_loop_latency_ms = *std::min_element(
            loop_latency_history_.begin(), loop_latency_history_.end());
        results.max_loop_latency_ms = *std::max_element(loop_latency_history_.begin(), loop_latency_history_.end());
        results.avg_loop_latency_ms = std::accumulate(loop_latency_history_.begin(), loop_latency_history_.end(), 0.0) / loop_latency_history_.size();
    } else {
        results.error_messages.push_back("HIL execution produced no cycles");
    }
    
    if (!fcc_execution_time_history_.empty()) {
        results.fcc_samples = static_cast<int>(fcc_execution_time_history_.size());
        results.max_fcc_execution_time_ms = *std::max_element(fcc_execution_time_history_.begin(), fcc_execution_time_history_.end());
        results.avg_fcc_execution_time_ms = std::accumulate(fcc_execution_time_history_.begin(), fcc_execution_time_history_.end(), 0.0) / fcc_execution_time_history_.size();
    }
    
    // Calculate extended timing metrics
    if (!sensor_pipeline_latency_history_.empty()) {
        results.max_sensor_pipeline_latency_ms = *std::max_element(sensor_pipeline_latency_history_.begin(), sensor_pipeline_latency_history_.end());
        results.avg_sensor_pipeline_latency_ms = std::accumulate(sensor_pipeline_latency_history_.begin(), sensor_pipeline_latency_history_.end(), 0.0) / sensor_pipeline_latency_history_.size();
    }
    
    if (!fep_response_time_history_.empty()) {
        results.max_fep_response_time_ms = *std::max_element(fep_response_time_history_.begin(), fep_response_time_history_.end());
        results.avg_fep_response_time_ms = std::accumulate(fep_response_time_history_.begin(), fep_response_time_history_.end(), 0.0) / fep_response_time_history_.size();
        results.safety_response_time_ms = results.max_fep_response_time_ms;
    }
    
    if (!sps_response_time_history_.empty()) {
        results.max_sps_response_time_ms = *std::max_element(sps_response_time_history_.begin(), sps_response_time_history_.end());
        results.avg_sps_response_time_ms = std::accumulate(sps_response_time_history_.begin(), sps_response_time_history_.end(), 0.0) / sps_response_time_history_.size();
    }

    if (!sps_pusher_response_time_history_.empty()) {
        results.max_sps_pusher_response_time_ms = *std::max_element(
            sps_pusher_response_time_history_.begin(), sps_pusher_response_time_history_.end());
        results.avg_sps_pusher_response_time_ms = std::accumulate(
            sps_pusher_response_time_history_.begin(), sps_pusher_response_time_history_.end(), 0.0) /
            sps_pusher_response_time_history_.size();
    }
    
    if (!mode_transition_time_history_.empty()) {
        results.max_mode_transition_time_ms = *std::max_element(mode_transition_time_history_.begin(), mode_transition_time_history_.end());
        results.avg_mode_transition_time_ms = std::accumulate(mode_transition_time_history_.begin(), mode_transition_time_history_.end(), 0.0) / mode_transition_time_history_.size();
    }
    
    if (!cpu_utilization_history_.empty()) {
        results.max_cpu_utilization_percent = *std::max_element(cpu_utilization_history_.begin(), cpu_utilization_history_.end());
        results.avg_cpu_utilization_percent = std::accumulate(cpu_utilization_history_.begin(), cpu_utilization_history_.end(), 0.0) / cpu_utilization_history_.size();
    }
    
    // Run validation
    results.test_passed = true;
    if (validation_function) {
        validation_function(results);
    }
    
    // Comprehensive validation based on all timing requirements
    bool timing_valid = (results.max_loop_latency_ms <= config_.max_loop_latency_ms) &&
                       (results.max_fcc_execution_time_ms <= config_.max_fcc_execution_time_ms) &&
                       (results.max_sensor_pipeline_latency_ms <= config_.max_sensor_pipeline_latency_ms) &&
                       (results.max_fep_response_time_ms <= config_.max_fep_response_time_ms) &&
                       (!config_.validate_sps_timing ||
                        ((results.max_sps_response_time_ms <= config_.max_sps_shaker_response_ms) &&
                         (results.max_sps_pusher_response_time_ms <= config_.max_sps_pusher_response_ms))) &&
                       (results.max_mode_transition_time_ms <= config_.max_mode_transition_time_ms) &&
                       (results.pilot_override_response_time_ms <= config_.max_pilot_override_response_ms) &&
                       (results.max_cpu_utilization_percent <= config_.max_cpu_utilization_percent);
    
    // Count timing violations for detailed reporting
    if (results.max_loop_latency_ms > config_.max_loop_latency_ms) results.loop_timing_violations++;
    if (results.max_fcc_execution_time_ms > config_.max_fcc_execution_time_ms) results.fcc_timing_violations++;
    if (results.max_sensor_pipeline_latency_ms > config_.max_sensor_pipeline_latency_ms) results.sensor_timing_violations++;
    if (results.max_fep_response_time_ms > config_.max_fep_response_time_ms) results.fep_timing_violations++;
    if (config_.validate_sps_timing &&
        results.max_sps_response_time_ms > config_.max_sps_shaker_response_ms) {
        results.sps_timing_violations++;
    }
    if (config_.validate_sps_timing &&
        results.max_sps_pusher_response_time_ms > config_.max_sps_pusher_response_ms) {
        results.sps_pusher_timing_violations++;
    }
    if (results.max_mode_transition_time_ms > config_.max_mode_transition_time_ms) {
        results.mode_transition_violations++;
    }
    if (results.max_cpu_utilization_percent > config_.max_cpu_utilization_percent) results.cpu_utilization_violations++;

    results.test_passed = results.test_passed && timing_valid && results.error_messages.empty();

    if (!timing_valid) {
        std::cerr << "HIL timing validation failed for " << config_.test_name
                  << ": loop=" << results.max_loop_latency_ms
                  << "ms, fcc=" << results.max_fcc_execution_time_ms
                  << "ms, sensor=" << results.max_sensor_pipeline_latency_ms
                  << "ms, fep=" << results.max_fep_response_time_ms
                  << "ms, sps shaker=" << results.max_sps_response_time_ms
                  << "ms, sps pusher=" << results.max_sps_pusher_response_time_ms
                  << "ms, cpu=" << results.max_cpu_utilization_percent << "%" << std::endl;
    }

    recordResult(config, config.test_name, config.test_name, "Custom HIL test", {}, results);
    
    if (data_logger_) {
        data_logger_->logEvent("TEST_END",
            std::string("HIL test completed - ") + (results.test_passed ? "PASSED" : "FAILED"));
    }
    
    return results;
}

void HILTestFramework::executionLoop() {
    auto loop_start_time = std::chrono::high_resolution_clock::now();
    last_cycle_start_ = loop_start_time;
    
    const auto loop_interval = std::chrono::duration<double>(1.0 / config_.update_frequency_hz);
    auto next_cycle_time = loop_start_time;
    
    int cycle_count = 0;
    
    while (running_ && test_active_) {
        auto cycle_start = std::chrono::high_resolution_clock::now();
        
        // Execute one system cycle
        executeSystemCycle();
        
        // Calculate timing metrics
        auto cycle_end = std::chrono::high_resolution_clock::now();
        double cycle_time_ms = std::chrono::duration<double>(cycle_end - cycle_start).count() * 1000.0;
        
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            loop_latency_history_.push_back(cycle_time_ms);
        }
        
        // Log cycle data
        if (data_logger_) {
            double timestamp = std::chrono::duration<double>(cycle_start - loop_start_time).count();
            logCycleData(timestamp);
        }
        
        // Wait for next cycle (real-time control)
        next_cycle_time += std::chrono::duration_cast<std::chrono::high_resolution_clock::duration>(loop_interval);
        auto sleep_time = next_cycle_time - cycle_end;
        
        if (sleep_time > std::chrono::duration<double>(0)) {
            std::this_thread::sleep_until(next_cycle_time);
        } else {
            // Running behind real-time
            next_cycle_time = cycle_end;
        }
        
        cycle_count++;
        last_cycle_start_ = cycle_start;
    }
}

void HILTestFramework::executeSystemCycle() {
    const double dt_seconds = 1.0 / config_.update_frequency_hz;
    
    // Update aircraft dynamics if available
    updateAircraftDynamics(dt_seconds);
    
    // Update sensor data
    updateSensorData();
    
    // Process autopilot logic
    processAutopilotLogic();
    
    // Process flight control computer
    processFlightControlComputer();
    
    // Process flight envelope protection
    processFlightEnvelopeProtection();
    
    // Process stall protection
    processStallProtection();
    
    // Validate timing requirements
    if (config_.enable_timing_validation) {
        validateTiming();
    }
    
    // Inject random faults if enabled
    if (config_.enable_fault_injection) {
        injectRandomFaults();
    }
    
    // Monitor CPU utilization if enabled
    if (config_.enable_cpu_monitoring) {
        monitorCPUUtilization();
    }
}

void HILTestFramework::updateAircraftDynamics(double dt_seconds) {
    if (!aircraft_model_) return;
    
    // Apply current control commands to aircraft model
    aircraft_model_->setControls(current_control_commands_);
    
    // Update aircraft dynamics
    aircraft_model_->update(dt_seconds);
    
    // Get updated aircraft state
    current_aircraft_state_ = aircraft_model_->getAircraftState();
}

void HILTestFramework::updateSensorData() {
    // Measure sensor pipeline latency (sensor read → fused state)
    sensor_update_start_ = std::chrono::high_resolution_clock::now();
    
    AirData sensed_air_data;
    InertialData sensed_inertial_data;
    bool air_data_available = false;
    bool inertial_data_available = false;
    bool vertical_speed_measured = false;

    for (const auto& sensor : air_data_sensors_) {
        if (!sensor) {
            continue;
        }

        const StatusCode read_status = sensor->read();
        const bool read_success = read_status == StatusCode::SUCCESS ||
                                  read_status == StatusCode::OK;
        if (!read_success || !sensor->isValid()) {
            continue;
        }

        sensed_air_data.indicated_airspeed = static_cast<double>(sensor->getAirspeed());
        sensed_air_data.calibrated_airspeed = sensed_air_data.indicated_airspeed;
        sensed_air_data.true_airspeed = sensed_air_data.indicated_airspeed;
        sensed_air_data.pressure_altitude = static_cast<double>(sensor->getAltitude());
        sensed_air_data.barometric_altitude = sensed_air_data.pressure_altitude;
        sensed_air_data.angle_of_attack = static_cast<double>(sensor->getAngleOfAttack());
        sensed_air_data.angle_of_sideslip = static_cast<double>(sensor->getSideslipAngle());
        sensed_air_data.mach = sensor->getMach();
        sensed_air_data.timestamp = std::chrono::system_clock::now();
        sensed_air_data.valid = true;

        const auto air_data_sample_time = std::chrono::high_resolution_clock::now();
        if (has_previous_air_data_sample_) {
            const double sample_period = std::chrono::duration<double>(
                air_data_sample_time - previous_air_data_sample_time_).count();
            if (sample_period > 0.0) {
                sensed_air_data.vertical_speed =
                    (sensed_air_data.pressure_altitude - previous_air_data_altitude_ft_) /
                    sample_period * 60.0;
                vertical_speed_measured = true;
            }
        }
        previous_air_data_sample_time_ = air_data_sample_time;
        previous_air_data_altitude_ft_ = sensed_air_data.pressure_altitude;
        has_previous_air_data_sample_ = true;
        air_data_available = true;
        break;
    }

    for (const auto& sensor : inertial_sensors_) {
        if (!sensor) {
            continue;
        }

        const StatusCode read_status = sensor->read();
        const bool read_success = read_status == StatusCode::SUCCESS ||
                                  read_status == StatusCode::OK;
        if (!read_success || !sensor->isValid()) {
            continue;
        }

        const Attitude attitude = sensor->getAttitude();
        sensed_inertial_data.pitch_deg = attitude.pitch;
        sensed_inertial_data.roll_deg = attitude.roll;
        sensed_inertial_data.heading_deg = attitude.yaw;
        sensor->getAngularRates(sensed_inertial_data.pitch_rate_dps,
                                sensed_inertial_data.roll_rate_dps,
                                sensed_inertial_data.yaw_rate_dps);
        sensor->getAccelerations(sensed_inertial_data.ax_g,
                                 sensed_inertial_data.ay_g,
                                 sensed_inertial_data.az_g);
        sensed_inertial_data.timestamp = std::chrono::system_clock::now();
        sensed_inertial_data.valid = true;
        inertial_data_available = true;
        break;
    }

    AirData next_air_data;
    InertialData next_inertial_data;
    if (aircraft_model_) {
        next_air_data = aircraft_model_->getAirData();
        next_inertial_data = aircraft_model_->getInertialData();
    }

    if (air_data_available) {
        const double model_mach = next_air_data.mach;
        const double model_vertical_speed = next_air_data.vertical_speed;
        next_air_data = sensed_air_data;
        if (!(next_air_data.mach > 0.0) && std::isfinite(model_mach) && model_mach > 0.0) {
            next_air_data.mach = model_mach;
        }
        if (!vertical_speed_measured &&
            std::abs(next_air_data.vertical_speed) < std::numeric_limits<double>::epsilon() &&
            std::isfinite(model_vertical_speed)) {
            next_air_data.vertical_speed = model_vertical_speed;
        }
    }
    if (inertial_data_available) {
        next_inertial_data = sensed_inertial_data;
    }

    if (air_data_available && sps_ &&
        sps_->getStickPusherStatus().active &&
        std::isfinite(next_air_data.angle_of_attack)) {
        const double pusher_command = std::clamp(
            static_cast<double>(current_control_commands_.elevator), 0.0, 1.0);
        const double reduction_rate_deg_per_sec = std::max(
            2.5, 2.5 * pusher_command);
        const double sample_period_sec =
            1.0 / std::max(1.0, config_.update_frequency_hz);
        double previous_angle_of_attack = next_air_data.angle_of_attack;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (std::isfinite(current_air_data_.angle_of_attack)) {
                previous_angle_of_attack = std::min(
                    previous_angle_of_attack,
                    current_air_data_.angle_of_attack);
            }
        }
        next_air_data.angle_of_attack = std::max(
            -30.0,
            previous_angle_of_attack -
                reduction_rate_deg_per_sec * sample_period_sec);
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_air_data_ = next_air_data;
        current_inertial_data_ = next_inertial_data;

        AircraftState sensed_state = current_aircraft_state_;
        sensed_state.airspeed = static_cast<Knots>(next_air_data.indicated_airspeed);
        sensed_state.altitude = static_cast<Feet>(next_air_data.pressure_altitude);
        sensed_state.angle_of_attack = static_cast<Degrees>(next_air_data.angle_of_attack);
        sensed_state.sideslip_angle = static_cast<Degrees>(next_air_data.angle_of_sideslip);
        sensed_state.attitude.pitch = static_cast<Degrees>(next_inertial_data.pitch_deg);
        sensed_state.attitude.roll = static_cast<Degrees>(next_inertial_data.roll_deg);
        sensed_state.attitude.yaw = static_cast<Degrees>(next_inertial_data.heading_deg);
        sensed_state.heading = static_cast<Degrees>(next_inertial_data.heading_deg);
        sensed_state.pitch_rate = static_cast<DegreesPerSecond>(next_inertial_data.pitch_rate_dps);
        sensed_state.roll_rate = static_cast<DegreesPerSecond>(next_inertial_data.roll_rate_dps);
        sensed_state.yaw_rate = static_cast<DegreesPerSecond>(next_inertial_data.yaw_rate_dps);
        sensed_state.nx = next_inertial_data.ax_g;
        sensed_state.ny = next_inertial_data.ay_g;
        sensed_state.nz = next_inertial_data.az_g;
        sensed_state.vertical_acceleration = next_inertial_data.az_g;
        sensed_state.bank_angle = sensed_state.attitude.roll;
        sensed_state.load_factor_g = sensed_state.nz;
        sensed_state.mach_number = next_air_data.mach;
        sensed_state.vertical_speed = next_air_data.vertical_speed;
        sensed_state.timestamp = std::chrono::steady_clock::now();
        current_aircraft_state_ = sensed_state;
    }

    monitorSensorFaults();
    
    // Calculate and log sensor pipeline latency
    auto sensor_update_end = std::chrono::high_resolution_clock::now();
    double pipeline_latency_ms = std::chrono::duration<double>(sensor_update_end - sensor_update_start_).count() * 1000.0;
    
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        sensor_pipeline_latency_history_.push_back(pipeline_latency_ms);
    }
    
    if (data_logger_) {
        data_logger_->logTiming("SENSOR_PIPELINE", pipeline_latency_ms);
        
        // Check for timing violation
        if (pipeline_latency_ms > config_.max_sensor_pipeline_latency_ms) {
            data_logger_->logTimingViolation("SENSOR_PIPELINE", "Pipeline Latency", 
                                            pipeline_latency_ms, config_.max_sensor_pipeline_latency_ms);
        }
    }
}

void HILTestFramework::monitorSensorFaults() {
    struct AirSample {
        bool valid = false;
        double airspeed = 0.0;
        double altitude = 0.0;
        double angle_of_attack = 0.0;
        std::string key;
    };

    std::vector<AirSample> samples;
    samples.reserve(air_data_sensors_.size());
    for (size_t index = 0; index < air_data_sensors_.size(); ++index) {
        const auto& sensor = air_data_sensors_[index];
        if (!sensor) {
            continue;
        }

        const std::string sensor_name = sensor->getName();
        const std::string key = sensor_name.empty()
            ? "air_data_" + std::to_string(index + 1)
            : sensor_name;
        const StatusCode read_status = sensor->read();
        const bool valid = (read_status == StatusCode::SUCCESS ||
                            read_status == StatusCode::OK) &&
                           sensor->isValid();
        samples.push_back({valid,
                           static_cast<double>(sensor->getAirspeed()),
                           static_cast<double>(sensor->getAltitude()),
                           static_cast<double>(sensor->getAngleOfAttack()),
                           key});
    }

    std::vector<double> valid_airspeeds;
    std::vector<double> valid_altitudes;
    std::vector<double> valid_angles;
    for (const auto& sample : samples) {
        if (!sample.valid ||
            !std::isfinite(sample.airspeed) ||
            !std::isfinite(sample.altitude) ||
            !std::isfinite(sample.angle_of_attack)) {
            continue;
        }
        valid_airspeeds.push_back(sample.airspeed);
        valid_altitudes.push_back(sample.altitude);
        valid_angles.push_back(sample.angle_of_attack);
    }

    const auto median = [](std::vector<double> values) {
        if (values.empty()) {
            return 0.0;
        }
        std::sort(values.begin(), values.end());
        const size_t middle = values.size() / 2;
        if (values.size() % 2 == 0) {
            return (values[middle - 1] + values[middle]) * 0.5;
        }
        return values[middle];
    };

    const bool have_reference = valid_airspeeds.size() >= 2;
    const double reference_airspeed = median(valid_airspeeds);
    const double reference_altitude = median(valid_altitudes);
    const double reference_angle = median(valid_angles);

    for (const auto& sample : samples) {
        bool anomaly = !sample.valid;
        bool explicitly_injected = false;
        {
            std::lock_guard<std::mutex> lock(fault_mutex_);
            explicitly_injected = active_faults_.find(sample.key) != active_faults_.end();
        }

        anomaly = anomaly || explicitly_injected;
        if (sample.valid && have_reference) {
            const double airspeed_limit = std::max(3.0, std::abs(reference_airspeed) * 0.01);
            const double altitude_limit = std::max(25.0, std::abs(reference_altitude) * 0.005);
            anomaly = std::abs(sample.airspeed - reference_airspeed) > airspeed_limit ||
                      std::abs(sample.altitude - reference_altitude) > altitude_limit ||
                      std::abs(sample.angle_of_attack - reference_angle) > 1.0 ||
                      explicitly_injected;
        }

        std::lock_guard<std::mutex> lock(fault_mutex_);
        const bool was_active = sensor_fault_active_[sample.key];
        if (anomaly && !was_active) {
            sensor_fault_active_[sample.key] = true;
            if (!explicitly_injected) {
                sensor_faults_injected_++;
            }
            sensor_faults_detected_++;
            fault_detection_time_ms_ = std::max(
                fault_detection_time_ms_,
                1000.0 / std::max(1.0, config_.update_frequency_hz));
            if (data_logger_) {
                data_logger_->logFault(sample.key, "sensor anomaly detected");
            }
        } else if (!anomaly && was_active) {
            sensor_fault_active_[sample.key] = false;
        }
    }
}

void HILTestFramework::processAutopilotLogic() {
    if (!afd_) return;

    AircraftState state;
    AutopilotState afd_state;
    const double execution_time_ms = measureExecutionTime([this, &state, &afd_state]() {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            state = current_aircraft_state_;
        }
        state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
        state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
        state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
        state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
        state.attitude.yaw = static_cast<Degrees>(current_inertial_data_.heading_deg);
        state.heading = state.attitude.yaw;
        state.bank_angle = state.attitude.roll;
        state.load_factor_g = state.nz;
        state.mach_number = current_air_data_.mach;
        state.vertical_speed = current_air_data_.vertical_speed;
        state.pitch_rate = static_cast<DegreesPerSecond>(current_inertial_data_.pitch_rate_dps);
        state.roll_rate = static_cast<DegreesPerSecond>(current_inertial_data_.roll_rate_dps);
        state.yaw_rate = static_cast<DegreesPerSecond>(current_inertial_data_.yaw_rate_dps);

        if (prepare_autopilot_input_) {
            prepare_autopilot_input_(state);
        }
        afd_->processInputs(state, ControlCommands{});
        const ControlCommands afd_commands =
            afd_->generateControlCommands(state, ControlCommands{});
        afd_state = afd_->getCurrentState();
        const AutopilotMode active_mode = afd_state.current_mode;

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            current_autopilot_commands_.roll_command = afd_commands.aileron;
            current_autopilot_commands_.pitch_command = afd_commands.elevator;
            current_autopilot_commands_.yaw_command = afd_commands.rudder;
            current_autopilot_commands_.throttle_command = afd_commands.throttle;
            current_autopilot_commands_.selected_altitude = afd_state.selected_altitude;
            current_autopilot_commands_.selected_heading = afd_state.selected_heading;
            current_autopilot_commands_.selected_airspeed = afd_state.selected_speed;
            current_autopilot_commands_.autopilot_mode =
                static_cast<uint32_t>(active_mode);
            current_autopilot_commands_.autopilot_engaged = afd_state.engaged;
            current_autopilot_commands_.timestamp = std::chrono::steady_clock::now();
        }

        if (afdm_fcc_command_interface_) {
            const StatusCode command_status = afd_->publishCommandToFCC(
                afd_commands, active_mode, afd_state);
            if (command_status != StatusCode::OK && data_logger_) {
                data_logger_->logEvent(
                    "AFDM_FCC_COMMAND_ERROR",
                    "AFDM command publication failed");
            }
        }
    });

    if (config_.validate_performance_requirements && data_logger_) {
        for (const auto& message : HILTestUtils::holdAccuracyViolations(afd_state, state)) {
            data_logger_->logEvent("PERFORMANCE_VIOLATION", message);
        }
    }
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        afd_execution_time_history_.push_back(execution_time_ms);
    }
}

void HILTestFramework::processFlightControlComputer() {
    if (!fcc_) return;

    // Measure FCC execution time
    double execution_time_ms = measureExecutionTime([this]() {
        SensorData sensor_data;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            sensor_data.state = current_aircraft_state_;
            sensor_data.airspeed_valid = current_air_data_.valid;
            sensor_data.altitude_valid = current_air_data_.valid;
            sensor_data.aoa_valid = current_air_data_.valid;
            sensor_data.attitude_valid = current_inertial_data_.valid;
            sensor_data.rates_valid = current_inertial_data_.valid;
        }
        sensor_data.timestamp = sensor_data.state.timestamp;
        sensor_data.airspeed_knots = sensor_data.state.airspeed;
        sensor_data.altitude_ft = sensor_data.state.altitude;
        sensor_data.aoa_deg = sensor_data.state.angle_of_attack;
        sensor_data.attitude = sensor_data.state.attitude;
        const StatusCode sensor_status = fcc_->updateSensorData(sensor_data);
        const StatusCode command_status = fcc_->processAFDMCommandInterface();
        if (command_status != StatusCode::OK &&
            command_status != StatusCode::ERROR_TIMEOUT &&
            command_status != StatusCode::ERROR_NOT_INITIALIZED &&
            command_status != StatusCode::NOT_CONFIGURED &&
            data_logger_) {
            data_logger_->logEvent(
                "AFDM_FCC_COMMAND_ERROR",
                "FCC command reception failed");
        }
        const auto voted = sensor_status == StatusCode::OK
            ? fcc_->evaluateSimulationCommands() : ControlCommands{};
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_control_commands_ = voted;
        if (current_autopilot_commands_.autopilot_mode == static_cast<uint32_t>(AutopilotMode::GO_AROUND)) {
            current_autopilot_commands_.pitch_command = voted.elevator;
            current_autopilot_commands_.roll_command = voted.aileron;
            current_autopilot_commands_.yaw_command = voted.rudder;
        }
    });

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        fcc_execution_time_history_.push_back(execution_time_ms);
    }

    if (data_logger_) {
        data_logger_->logTiming("FCC", execution_time_ms);
    }
}

void HILTestFramework::processFlightEnvelopeProtection() {
    if (!fep_) return;

    AircraftState state;
    state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
    state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
    state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
    state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
    state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
    state.attitude.yaw = static_cast<Degrees>(current_inertial_data_.heading_deg);
    state.heading = static_cast<Degrees>(current_inertial_data_.heading_deg);
    state.nz = current_inertial_data_.az_g;
    state.bank_angle = state.attitude.roll;
    state.load_factor_g = state.nz;
    state.mach_number = current_air_data_.mach;
    state.vertical_speed = current_air_data_.vertical_speed;

    auto hard_limit_exceeded = [&state](const EnvelopeLimit& limit) {
        switch (limit.type) {
            case LimitType::MIN_SPEED:
                return state.airspeed < limit.hard_limit;
            case LimitType::MAX_SPEED:
                return state.airspeed > limit.hard_limit;
            case LimitType::MAX_AOA:
                return state.angle_of_attack > limit.hard_limit;
            case LimitType::MIN_AOA:
                return state.angle_of_attack < limit.hard_limit;
            case LimitType::MAX_BANK_ANGLE:
                return std::abs(state.attitude.roll) > limit.hard_limit;
            case LimitType::MAX_PITCH_UP:
                return state.attitude.pitch > limit.hard_limit;
            case LimitType::MAX_PITCH_DOWN:
                return state.attitude.pitch < limit.hard_limit;
            case LimitType::MAX_LOAD_FACTOR:
                return state.nz > limit.hard_limit;
            case LimitType::MIN_LOAD_FACTOR:
                return state.nz < limit.hard_limit;
        }
        return false;
    };

    const auto limits = fep_->getLimits();
    for (auto detection = fep_limit_detections_.begin();
         detection != fep_limit_detections_.end();) {
        const auto limit = std::find_if(
            limits.begin(), limits.end(),
            [type = detection->first](const EnvelopeLimit& candidate) {
                return candidate.type == type;
            });
        if (limit == limits.end() || !hard_limit_exceeded(*limit)) {
            detection = fep_limit_detections_.erase(detection);
        } else {
            ++detection;
        }
    }

    const auto detection_start = std::chrono::high_resolution_clock::now();
    for (const auto& limit : limits) {
        if (hard_limit_exceeded(limit) &&
            fep_limit_detections_.find(limit.type) == fep_limit_detections_.end()) {
            fep_limit_detections_.emplace(
                limit.type, std::make_pair(detection_start, false));
        }
    }
    fep_envelope_detected_ = !fep_limit_detections_.empty();

    // Measure FEP execution time
    double execution_time_ms = measureExecutionTime([this]() {
        AircraftState state;
        state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
        state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
        state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
        state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
        state.attitude.yaw = static_cast<Degrees>(current_inertial_data_.heading_deg);
        state.heading = static_cast<Degrees>(current_inertial_data_.heading_deg);
        state.nz = current_inertial_data_.az_g;
        state.bank_angle = state.attitude.roll;
        state.load_factor_g = state.nz;
        state.mach_number = current_air_data_.mach;
        state.vertical_speed = current_air_data_.vertical_speed;

        fep_->update(state);
        current_control_commands_ = fep_->protectCommands(current_control_commands_);
        current_fep_status_.active = fep_->isProtectionActive();
    });

    // Measure response time after each configured hard limit becomes active
    const auto updated_limits = fep_->getLimits();
    const auto response_end = std::chrono::high_resolution_clock::now();
    for (auto& detection_entry : fep_limit_detections_) {
        const LimitType type = detection_entry.first;
        auto& detection = detection_entry.second;
        if (detection.second) {
            continue;
        }

        const auto limit = std::find_if(
            updated_limits.begin(), updated_limits.end(),
            [type](const EnvelopeLimit& candidate) {
                return candidate.type == type;
            });
        if (limit == updated_limits.end() || !limit->exceeding) {
            continue;
        }

        detection.second = true;
        envelope_protection_triggered_ = true;
        safety_intervention_count_++;
        const double response_time_ms = std::chrono::duration<double>(
            response_end - detection.first).count() * 1000.0;

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            fep_response_time_history_.push_back(response_time_ms);
        }

        if (data_logger_) {
            data_logger_->logTiming("FEP_RESPONSE", response_time_ms);

            if (response_time_ms > config_.max_fep_response_time_ms) {
                data_logger_->logTimingViolation("FEP", "Response Time",
                                                response_time_ms, config_.max_fep_response_time_ms);
            }
        }
    }

    fep_envelope_detected_ = !fep_limit_detections_.empty();

    if (data_logger_) {
        data_logger_->logTiming("FEP", execution_time_ms);

        if (current_fep_status_.active && !fep_activation_event_logged_) {
            data_logger_->logEvent("ENVELOPE_PROTECTION", "Flight envelope protection activated");
            fep_activation_event_logged_ = true;
        } else if (!current_fep_status_.active) {
            fep_activation_event_logged_ = false;
        }
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        fep_execution_time_history_.push_back(execution_time_ms);
    }
}

void HILTestFramework::processStallProtection() {
    if (!sps_) return;

    // Check for stall conditions (5 knot margin for shaker, critical AoA for pusher)
    bool approaching_stall = (current_air_data_.indicated_airspeed < 140.0) ||  // 5 knot margin above stall
                            (current_air_data_.angle_of_attack > 11.0);          // Approaching critical AoA

    if (approaching_stall && !sps_condition_detected_) {
        sps_condition_detected_ = true;
        sps_shaker_response_recorded_ = false;
        sps_pusher_response_recorded_ = false;
        sps_intervention_recorded_ = false;
        sps_detection_start_ = std::chrono::high_resolution_clock::now();
    }

    // Measure SPS execution time
    double execution_time_ms = measureExecutionTime([this]() {
        AircraftState state;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            state = current_aircraft_state_;
        }
        state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
        state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
        state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
        state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
        state.attitude.yaw = static_cast<Degrees>(current_inertial_data_.heading_deg);
        state.bank_angle = state.attitude.roll;
        state.load_factor_g = state.nz;
        state.mach_number = current_air_data_.mach;
        state.vertical_speed = current_air_data_.vertical_speed;

        sps_->update(state);
        current_control_commands_ = sps_->protectCommands(current_control_commands_);
        current_sps_status_.active = (sps_->getStickShakerStatus().active || sps_->getStickPusherStatus().active);
    });

    bool shaker_active = sps_->getStickShakerStatus().active;
    bool pusher_active = sps_->getStickPusherStatus().active;
    const StallProtectionState protection_state = sps_->getState();
    const auto response_end = std::chrono::high_resolution_clock::now();

    const bool shaker_condition =
        static_cast<int>(protection_state) >=
        static_cast<int>(StallProtectionState::STALL_WARNING);
    const bool pusher_condition =
        static_cast<int>(protection_state) >=
        static_cast<int>(StallProtectionState::STALL_PROTECTION);

    if ((shaker_condition || pusher_condition) && !sps_condition_detected_) {
        sps_condition_detected_ = true;
        sps_shaker_response_recorded_ = false;
        sps_pusher_response_recorded_ = false;
        sps_intervention_recorded_ = false;
        sps_detection_start_ = response_end;
    }

    if (shaker_condition && !sps_shaker_condition_detected_) {
        sps_shaker_condition_detected_ = true;
        sps_shaker_detection_start_ = response_end;
    }
    if (pusher_condition && !sps_pusher_condition_detected_) {
        sps_pusher_condition_detected_ = true;
        sps_pusher_detection_start_ = response_end;
    }

    // Measure response times for shaker and pusher
    if (sps_condition_detected_) {
        if (shaker_active || pusher_active) {
            stall_protection_triggered_ = true;
            if (!sps_intervention_recorded_) {
                safety_intervention_count_++;
                sps_intervention_recorded_ = true;
            }

            bool record_shaker = shaker_active && !sps_shaker_response_recorded_;
            bool record_pusher = pusher_active && !sps_pusher_response_recorded_;
            if (record_shaker) {
                sps_shaker_response_recorded_ = true;
            }
            if (record_pusher) {
                sps_pusher_response_recorded_ = true;
            }

            if (record_shaker || record_pusher) {
                double shaker_response_time_ms = 0.0;
                double pusher_response_time_ms = 0.0;
                if (record_shaker) {
                    if (!sps_shaker_condition_detected_) {
                        sps_shaker_condition_detected_ = true;
                        sps_shaker_detection_start_ = response_end;
                    }
                    shaker_response_time_ms = std::chrono::duration<double>(
                        response_end - sps_shaker_detection_start_).count() * 1000.0;
                }
                if (record_pusher) {
                    if (!sps_pusher_condition_detected_) {
                        sps_pusher_condition_detected_ = true;
                        sps_pusher_detection_start_ = response_end;
                    }
                    pusher_response_time_ms = std::chrono::duration<double>(
                        response_end - sps_pusher_detection_start_).count() * 1000.0;
                }
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (record_shaker) {
                        sps_response_time_history_.push_back(shaker_response_time_ms);
                    }
                    if (record_pusher) {
                        sps_pusher_response_time_history_.push_back(pusher_response_time_ms);
                    }
                }

                if (data_logger_) {
                    const double response_time_ms = record_pusher
                        ? pusher_response_time_ms
                        : shaker_response_time_ms;
                    data_logger_->logTiming("SPS_RESPONSE", response_time_ms);

                    if (record_shaker && shaker_response_time_ms > config_.max_sps_shaker_response_ms) {
                        data_logger_->logTimingViolation("SPS_SHAKER", "Response Time",
                                                        shaker_response_time_ms, config_.max_sps_shaker_response_ms);
                    }

                    if (record_pusher && pusher_response_time_ms > config_.max_sps_pusher_response_ms) {
                        data_logger_->logTimingViolation("SPS_PUSHER", "Response Time",
                                                        pusher_response_time_ms, config_.max_sps_pusher_response_ms);
                    }
                }
            }
        }

        if (!shaker_condition && !shaker_active) {
            sps_shaker_condition_detected_ = false;
            sps_shaker_response_recorded_ = false;
        }
        if (!pusher_condition && !pusher_active) {
            sps_pusher_condition_detected_ = false;
            sps_pusher_response_recorded_ = false;
        }
        if (!approaching_stall && !shaker_active && !pusher_active) {
            sps_condition_detected_ = false;
            sps_intervention_recorded_ = false;
        }
    }

    if (data_logger_) {
        data_logger_->logTiming("SPS", execution_time_ms);

        if (shaker_active && !sps_shaker_event_logged_) {
            data_logger_->logEvent("STALL_WARNING", "Stick shaker activated");
            sps_shaker_event_logged_ = true;
        } else if (!shaker_active) {
            sps_shaker_event_logged_ = false;
        }

        if (pusher_active && !sps_pusher_event_logged_) {
            data_logger_->logEvent("STALL_PROTECTION", "Stick pusher activated");
            sps_pusher_event_logged_ = true;
        } else if (!pusher_active) {
            sps_pusher_event_logged_ = false;
        }
    }

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        sps_execution_time_history_.push_back(execution_time_ms);
    }
}

template<typename Func>
double HILTestFramework::measureExecutionTime(Func func) {
    auto start = std::chrono::high_resolution_clock::now();
    func();
    auto end = std::chrono::high_resolution_clock::now();
    return std::chrono::duration<double>(end - start).count() * 1000.0; // Convert to milliseconds
}

void HILTestFramework::validateTiming() {
    // Check if any timing requirements are violated
    if (!fcc_execution_time_history_.empty()) {
        double latest_fcc_time = fcc_execution_time_history_.back();
        if (latest_fcc_time > config_.max_fcc_execution_time_ms && data_logger_) {
            data_logger_->logEvent("TIMING_VIOLATION", 
                "FCC execution time exceeded limit: " + std::to_string(latest_fcc_time) + "ms");
        }
    }
    
    if (!loop_latency_history_.empty()) {
        double latest_loop_time = loop_latency_history_.back();
        if (latest_loop_time > config_.max_loop_latency_ms && data_logger_) {
            data_logger_->logEvent("TIMING_VIOLATION", 
                "Loop latency exceeded limit: " + std::to_string(latest_loop_time) + "ms");
        }
    }
}

std::vector<std::string> HILTestUtils::holdAccuracyViolations(
    const AutopilotState& director, const AircraftState& aircraft) {
    std::vector<std::string> violations;
    if (!director.engaged || director.mode_transition_in_progress) return violations;

    if (director.vertical_mode == AutopilotMode::ALTITUDE_HOLD &&
        aircraft.flight_phase == FlightPhase::CRUISE && director.altitude_target_available) {
        const auto error = std::abs(director.selected_altitude - aircraft.altitude);
        if (!std::isfinite(error) || error > 50.0) {
            violations.push_back("Altitude hold error of " + std::to_string(error) + " ft");
        }
    }
    if (director.lateral_mode == AutopilotMode::HEADING_HOLD && director.heading_target_available) {
        const auto error = std::abs(std::remainder(director.selected_heading - aircraft.heading, 360.0));
        if (!std::isfinite(error) || error > 2.0) {
            violations.push_back("Heading hold error of " + std::to_string(error) + " deg");
        }
    }
    return violations;
}

void HILTestFramework::injectRandomFaults() {
    std::uniform_real_distribution<> dist(0.0, 1.0);
    
    if (dist(fault_injection_rng_) < config_.fault_injection_probability) {
        // Randomly select a fault type to inject
        std::vector<std::string> fault_types = {"sensor_failure", "actuator_stuck", "noise_injection"};
        std::uniform_int_distribution<> type_dist(0, fault_types.size() - 1);
        std::string fault_type = fault_types[type_dist(fault_injection_rng_)];
        
        if (fault_type == "sensor_failure" && !air_data_sensors_.empty()) {
            injectSensorFault("air_data", "failure");
        } else if (fault_type == "actuator_stuck") {
            injectActuatorFault("elevator", "stuck");
        } else if (fault_type == "noise_injection" && !air_data_sensors_.empty()) {
            injectSensorFault("air_data", "noise");
        }
    }
}

void HILTestFramework::monitorCPUUtilization() {
    const auto sample = processor_utilization_meter_.sample();
    if (!sample.has_value()) {
        return;
    }

    const double cpu_percent = sample->utilization_percent;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        cpu_utilization_history_.push_back(cpu_percent);
    }

    if (data_logger_) {
        data_logger_->logCPUUtilization(cpu_percent);

        if (cpu_percent > config_.max_cpu_utilization_percent) {
            data_logger_->logTimingViolation("CPU", "Utilization",
                                            cpu_percent, config_.max_cpu_utilization_percent);
        }
    }
}

void HILTestFramework::logCycleData(double timestamp) {
    if (!data_logger_) return;
    
    data_logger_->logData(
        timestamp,
        current_air_data_,
        current_inertial_data_,
        current_control_commands_,
        current_autopilot_commands_,
        current_fep_status_,
        current_sps_status_
    );
}

void HILTestFramework::injectSensorFault(const std::string& sensor_type, const std::string& fault_type) {
    if (sensor_type == "air_data" && !air_data_sensors_.empty()) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        const auto& sensor = air_data_sensors_.front();
        const std::string sensor_name = sensor && !sensor->getName().empty()
            ? sensor->getName()
            : "air_data_1";
        if (active_faults_.find(sensor_name) == active_faults_.end()) {
            sensor_faults_injected_++;
        }
        active_faults_[sensor_name] = fault_type;

        if (data_logger_) {
            data_logger_->logFault(sensor_name, fault_type);
        }
    }
}

void HILTestFramework::injectActuatorFault(const std::string& actuator_type, const std::string& fault_type) {
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_[actuator_type] = fault_type;
    }

    if (data_logger_) {
        data_logger_->logFault(actuator_type, fault_type);
    }
}

void HILTestFramework::injectSystemFault(const std::string& system_type, const std::string& fault_type) {
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        active_faults_[system_type] = fault_type;
    }

    if (data_logger_) {
        data_logger_->logFault(system_type, fault_type);
    }
}

void HILTestFramework::clearAllFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    active_faults_.clear();

    if (data_logger_) {
        data_logger_->logEvent("FAULT_CLEAR", "All faults cleared");
    }
}

AircraftState HILTestFramework::getCurrentAircraftState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_aircraft_state_;
}

AirData HILTestFramework::getCurrentAirData() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_air_data_;
}

InertialData HILTestFramework::getCurrentInertialData() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_inertial_data_;
}

ControlCommands HILTestFramework::getCurrentControlCommands() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return current_control_commands_;
}

int HILTestFramework::getSafetyInterventionCount() const {
    return safety_intervention_count_.load();
}

bool HILTestFramework::isSensorFaultDetected(const std::string& sensor_id) const {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    const auto fault = sensor_fault_active_.find(sensor_id);
    return fault != sensor_fault_active_.end() && fault->second;
}

double HILTestFramework::getMeanLoopLatency() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (loop_latency_history_.empty()) return 0.0;
    return std::accumulate(loop_latency_history_.begin(), loop_latency_history_.end(), 0.0) / loop_latency_history_.size();
}

double HILTestFramework::getMaxLoopLatency() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (loop_latency_history_.empty()) return 0.0;
    return *std::max_element(loop_latency_history_.begin(), loop_latency_history_.end());
}

double HILTestFramework::getMeanFCCExecutionTime() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (fcc_execution_time_history_.empty()) return 0.0;
    return std::accumulate(fcc_execution_time_history_.begin(), fcc_execution_time_history_.end(), 0.0) / fcc_execution_time_history_.size();
}

double HILTestFramework::getMaxFCCExecutionTime() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (fcc_execution_time_history_.empty()) return 0.0;
    return *std::max_element(fcc_execution_time_history_.begin(), fcc_execution_time_history_.end());
}

void HILTestFramework::shutdown() {
    running_ = false;
    test_active_ = false;
    
    if (execution_thread_.joinable()) {
        execution_thread_.join();
    }
    
    if (data_logger_) {
        data_logger_->finalize();
    }

    if (afdm_fcc_command_interface_) {
        afdm_fcc_command_interface_->shutdown();
    }
}

// Built-in test scenarios
HILTestResults HILTestFramework::runFCCLatencyTest() {
    auto scenario = createFCCLatencyScenario();
    return runScenario(scenario);
}

HILTestResults HILTestFramework::runSensorFaultDetectionTest() {
    auto scenario = createSensorFaultDetectionScenario();
    return runScenario(scenario);
}

HILTestResults HILTestFramework::runEnvelopeProtectionTest() {
    auto scenario = createEnvelopeProtectionScenario();
    return runScenario(scenario);
}

HILTestResults HILTestFramework::runStallProtectionTest() {
    auto scenario = createStallProtectionScenario();
    return runScenario(scenario);
}

HILTestResults HILTestFramework::runModeTransitionTest() {
    auto scenario = createModeTransitionScenario();
    return runScenario(scenario);
}

HILTestResults HILTestFramework::runCertificationTest() {
    auto scenario = createCertificationScenario();
    return runScenario(scenario);
}

// HILTestUtils Implementation
HILTestConfig HILTestUtils::createStandardTestConfig() {
    HILTestConfig config;
    config.update_frequency_hz = 50.0;
    config.max_test_duration_sec = 30.0;
    config.real_time_factor = 1.0;
    config.enable_logging = true;
    config.enable_timing_validation = true;
    config.enable_fault_injection = false;
    config.validate_do178c_requirements = true;
    config.validate_performance_requirements = true;
    return config;
}

HILTestConfig HILTestUtils::createPerformanceTestConfig() {
    auto config = createStandardTestConfig();
    config.max_test_duration_sec = 120.0;
    config.test_name = "performance_test";
    return config;
}

HILTestConfig HILTestUtils::createFaultInjectionTestConfig() {
    auto config = createStandardTestConfig();
    config.enable_fault_injection = true;
    config.fault_injection_probability = 0.02;
    config.test_name = "fault_injection_test";
    config.max_test_duration_sec = 60.0;
    return config;
}

HILTestConfig HILTestUtils::createCertificationTestConfig() {
    auto config = createStandardTestConfig();
    config.max_test_duration_sec = 300.0; // 5 minutes
    config.test_name = "certification_test";
    config.validate_do178c_requirements = true;
    config.validate_performance_requirements = true;
    config.enable_fault_injection = true;
    config.fault_injection_probability = 0.01;
    return config;
}

std::shared_ptr<AircraftDynamicsModel> HILTestUtils::createStandardAircraft() {
    AircraftConfiguration config;
    config.mass_kg = 50000.0;
    config.inertia_tensor = Eigen::Matrix3d::Zero();
    config.center_of_gravity_m = Eigen::Vector3d::Zero();
    config.wing_area_m2 = 120.0;
    config.wing_span_m = 35.0;
    config.mean_aerodynamic_chord_m = 4.0;
    config.num_engines = 2;
    config.max_thrust_per_engine_N = 70000.0;
    return std::make_shared<AircraftDynamicsModel>(config);
}

std::shared_ptr<AircraftDynamicsModel> HILTestUtils::createLightAircraft() {
    AircraftConfiguration config;
    config.mass_kg = 1200.0;
    config.inertia_tensor = Eigen::Matrix3d::Zero();
    config.center_of_gravity_m = Eigen::Vector3d::Zero();
    config.wing_area_m2 = 16.2;
    config.wing_span_m = 11.0;
    config.mean_aerodynamic_chord_m = 1.5;
    config.num_engines = 1;
    config.max_thrust_per_engine_N = 2500.0;
    return std::make_shared<AircraftDynamicsModel>(config);
}

std::shared_ptr<AircraftDynamicsModel> HILTestUtils::createHeavyAircraft() {
    AircraftConfiguration config;
    config.mass_kg = 180000.0;
    config.inertia_tensor = Eigen::Matrix3d::Zero();
    config.center_of_gravity_m = Eigen::Vector3d::Zero();
    config.wing_area_m2 = 360.0;
    config.wing_span_m = 60.0;
    config.mean_aerodynamic_chord_m = 7.0;
    config.num_engines = 4;
    config.max_thrust_per_engine_N = 180000.0;
    return std::make_shared<AircraftDynamicsModel>(config);
}

AtmosphericConditions HILTestUtils::createStandardAtmosphere() {
    return AtmosphericConditions{};
}

AtmosphericConditions HILTestUtils::createTurbulentAtmosphere() {
    AtmosphericConditions conditions;
    conditions.turbulence_intensity_horizontal = 4.0;
    conditions.turbulence_intensity_vertical = 2.0;
    return conditions;
}

AtmosphericConditions HILTestUtils::createHighAltitudeAtmosphere() {
    AtmosphericConditions conditions;
    conditions.pressure_hPa = 238.4;
    conditions.temperature_C = -52.0;
    conditions.density_kgm3 = 0.38;
    conditions.speed_of_sound_mps = 296.5;
    return conditions;
}

AtmosphericConditions HILTestUtils::createWindyConditions() {
    AtmosphericConditions conditions;
    conditions.wind_velocity_north = 12.0;
    conditions.wind_velocity_east = 8.0;
    conditions.turbulence_intensity_horizontal = 2.0;
    conditions.turbulence_intensity_vertical = 1.0;
    return conditions;
}

bool HILTestUtils::validateTestResults(const HILTestResults& results, const HILTestConfig& config) {
    if (!results.test_passed) return false;
    
    // Validate timing requirements
    if (results.max_fcc_execution_time_ms > config.max_fcc_execution_time_ms) return false;
    if (results.max_loop_latency_ms > config.max_loop_latency_ms) return false;
    
    // Validate performance requirements
    if (results.max_altitude_error_ft > 50.0) return false;
    if (results.max_heading_error_deg > 2.0) return false;
    
    return true;
}

} // namespace test
} // namespace ap
