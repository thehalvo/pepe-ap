#include "hil_test_framework.h"
#include <iostream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <filesystem>
#include <cmath>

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
}

HILTestFramework::~HILTestFramework() {
    shutdown();
}

bool HILTestFramework::initialize(const HILTestConfig& config) {
    config_ = config;
    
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
    fcc_execution_time_history_.clear();
    sensor_pipeline_latency_history_.clear();
    fep_response_time_history_.clear();
    sps_response_time_history_.clear();
    mode_transition_time_history_.clear();
    cpu_utilization_history_.clear();
    
    // Reset timing validation state
    fep_envelope_detected_ = false;
    sps_condition_detected_ = false;
    mode_transition_requested_ = false;
    
    // Initialize fault injection
    active_faults_.clear();
    
    return true;
}

void HILTestFramework::addFlightControlComputer(std::shared_ptr<FlightControlComputer> fcc) {
    fcc_ = fcc;
}

void HILTestFramework::addAutopilotFlightDirector(std::shared_ptr<AutopilotFlightDirector> afd) {
    afd_ = afd;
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
}

void HILTestFramework::addAirDataSensors(const std::vector<std::shared_ptr<AirDataSensor>>& sensors) {
    air_data_sensors_ = sensors;
}

void HILTestFramework::addInertialSensors(const std::vector<std::shared_ptr<InertialSensor>>& sensors) {
    inertial_sensors_ = sensors;
}

HILTestResults HILTestFramework::runScenario(const HILTestScenario& scenario) {
    return runTest(scenario.config, scenario.setup_function, 
                   scenario.completion_criteria, scenario.validation_function);
}

HILTestResults HILTestFramework::runTest(
    const HILTestConfig& config,
    std::function<void()> test_setup,
    std::function<bool()> completion_criteria,
    std::function<void(HILTestResults&)> validation_function) {
    
    HILTestResults results;
    
    // Initialize with test config
    if (!initialize(config)) {
        results.test_passed = false;
        results.error_messages.push_back("Failed to initialize HIL test framework");
        return results;
    }
    
    // Run test setup
    if (test_setup) {
        test_setup();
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
    
    auto test_end_time = std::chrono::high_resolution_clock::now();
    results.actual_duration_sec = std::chrono::duration<double>(test_end_time - test_start_time).count();
    
    // Calculate metrics
    results.total_cycles = static_cast<int>(loop_latency_history_.size());
    if (!loop_latency_history_.empty()) {
        results.max_loop_latency_ms = *std::max_element(loop_latency_history_.begin(), loop_latency_history_.end());
        results.avg_loop_latency_ms = std::accumulate(loop_latency_history_.begin(), loop_latency_history_.end(), 0.0) / loop_latency_history_.size();
    }
    
    if (!fcc_execution_time_history_.empty()) {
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
    }
    
    if (!sps_response_time_history_.empty()) {
        results.max_sps_response_time_ms = *std::max_element(sps_response_time_history_.begin(), sps_response_time_history_.end());
        results.avg_sps_response_time_ms = std::accumulate(sps_response_time_history_.begin(), sps_response_time_history_.end(), 0.0) / sps_response_time_history_.size();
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
    if (validation_function) {
        validation_function(results);
    }
    
    // Comprehensive validation based on all timing requirements
    bool timing_valid = (results.max_loop_latency_ms <= config_.max_loop_latency_ms) &&
                       (results.max_fcc_execution_time_ms <= config_.max_fcc_execution_time_ms) &&
                       (results.max_sensor_pipeline_latency_ms <= config_.max_sensor_pipeline_latency_ms) &&
                       (results.max_fep_response_time_ms <= config_.max_fep_response_time_ms) &&
                       (results.max_sps_response_time_ms <= config_.max_sps_shaker_response_ms) &&
                       (results.max_cpu_utilization_percent <= config_.max_cpu_utilization_percent);
    
    // Count timing violations for detailed reporting
    if (results.max_fcc_execution_time_ms > config_.max_fcc_execution_time_ms) results.fcc_timing_violations++;
    if (results.max_sensor_pipeline_latency_ms > config_.max_sensor_pipeline_latency_ms) results.sensor_timing_violations++;
    if (results.max_fep_response_time_ms > config_.max_fep_response_time_ms) results.fep_timing_violations++;
    if (results.max_sps_response_time_ms > config_.max_sps_shaker_response_ms) results.sps_timing_violations++;
    if (results.max_cpu_utilization_percent > config_.max_cpu_utilization_percent) results.cpu_utilization_violations++;
    
    results.test_passed = timing_valid && results.error_messages.empty();
    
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
    
    // Validate performance requirements
    if (config_.validate_performance_requirements) {
        validatePerformance();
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
    
    // Update air data from aircraft model or sensors
    if (aircraft_model_) {
        current_air_data_ = aircraft_model_->getAirData();
        current_inertial_data_ = aircraft_model_->getInertialData();
    } else if (!air_data_sensors_.empty()) {
        // Read individual sensor values and populate air data
        current_air_data_.indicated_airspeed = static_cast<double>(air_data_sensors_[0]->getAirspeed());
        current_air_data_.pressure_altitude = static_cast<double>(air_data_sensors_[0]->getAltitude());
        current_air_data_.angle_of_attack = static_cast<double>(air_data_sensors_[0]->getAngleOfAttack());
    }
    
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

void HILTestFramework::processAutopilotLogic() {
    if (!afd_) return;

    // Process autopilot flight director via processInputs
    AircraftState state;
    state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
    state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
    state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
    state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
    state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
    state.heading = static_cast<Degrees>(current_inertial_data_.heading_deg);
    state.pitch_rate = static_cast<DegreesPerSecond>(current_inertial_data_.pitch_rate_dps);
    state.roll_rate = static_cast<DegreesPerSecond>(current_inertial_data_.roll_rate_dps);
    state.yaw_rate = static_cast<DegreesPerSecond>(current_inertial_data_.yaw_rate_dps);

    afd_->processInputs(state, ControlCommands{});
}

void HILTestFramework::processFlightControlComputer() {
    if (!fcc_) return;

    // Measure FCC execution time
    double execution_time_ms = measureExecutionTime([this]() {
        SensorData sensor_data;
        sensor_data.airspeed_knots = static_cast<Knots>(current_air_data_.indicated_airspeed);
        sensor_data.altitude_ft = static_cast<Feet>(current_air_data_.pressure_altitude);
        sensor_data.aoa_deg = static_cast<Degrees>(current_air_data_.angle_of_attack);
        sensor_data.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        sensor_data.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
        sensor_data.state.heading = static_cast<Degrees>(current_inertial_data_.heading_deg);
        sensor_data.state.pitch_rate = static_cast<DegreesPerSecond>(current_inertial_data_.pitch_rate_dps);
        sensor_data.state.roll_rate = static_cast<DegreesPerSecond>(current_inertial_data_.roll_rate_dps);
        sensor_data.state.yaw_rate = static_cast<DegreesPerSecond>(current_inertial_data_.yaw_rate_dps);
        sensor_data.airspeed_valid = true;
        sensor_data.altitude_valid = true;
        sensor_data.attitude_valid = true;
        sensor_data.aoa_valid = true;
        sensor_data.rates_valid = true;
        fcc_->updateSensorData(sensor_data);
        current_control_commands_ = fcc_->getControlCommands();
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

    // Check for envelope violation detection
    bool envelope_violation = (current_air_data_.indicated_airspeed > 330.0) ||  // Overspeed
                             (current_air_data_.angle_of_attack > 12.0) ||       // High AoA
                             (std::abs(current_inertial_data_.roll_deg) > 60.0); // High bank

    // Start timing if envelope violation detected
    if (envelope_violation && !fep_envelope_detected_) {
        fep_envelope_detected_ = true;
        fep_detection_start_ = std::chrono::high_resolution_clock::now();
    }

    // Measure FEP execution time
    double execution_time_ms = measureExecutionTime([this]() {
        AircraftState state;
        state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
        state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
        state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
        state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);
        state.heading = static_cast<Degrees>(current_inertial_data_.heading_deg);

        fep_->update(state);
        current_control_commands_ = fep_->protectCommands(current_control_commands_);
        current_fep_status_.active = fep_->isProtectionActive();
    });

    // Measure response time if protection activated
    if (fep_envelope_detected_ && current_fep_status_.active) {
        auto response_end = std::chrono::high_resolution_clock::now();
        double response_time_ms = std::chrono::duration<double>(response_end - fep_detection_start_).count() * 1000.0;

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            fep_response_time_history_.push_back(response_time_ms);
        }

        if (data_logger_) {
            data_logger_->logTiming("FEP_RESPONSE", response_time_ms);

            // Check for timing violation (200ms requirement)
            if (response_time_ms > config_.max_fep_response_time_ms) {
                data_logger_->logTimingViolation("FEP", "Response Time",
                                                response_time_ms, config_.max_fep_response_time_ms);
            }
        }

        fep_envelope_detected_ = false;  // Reset for next detection
    }

    if (data_logger_) {
        data_logger_->logTiming("FEP", execution_time_ms);

        if (current_fep_status_.active) {
            data_logger_->logEvent("ENVELOPE_PROTECTION", "Flight envelope protection activated");
        }
    }
}

void HILTestFramework::processStallProtection() {
    if (!sps_) return;

    // Check for stall conditions (5 knot margin for shaker, critical AoA for pusher)
    bool approaching_stall = (current_air_data_.indicated_airspeed < 140.0) ||  // 5 knot margin above stall
                            (current_air_data_.angle_of_attack > 11.0);          // Approaching critical AoA

    // Start timing if approaching stall detected
    if (approaching_stall && !sps_condition_detected_) {
        sps_condition_detected_ = true;
        sps_detection_start_ = std::chrono::high_resolution_clock::now();
    }

    // Measure SPS execution time
    double execution_time_ms = measureExecutionTime([this]() {
        AircraftState state;
        state.airspeed = static_cast<Knots>(current_air_data_.indicated_airspeed);
        state.altitude = static_cast<Feet>(current_air_data_.pressure_altitude);
        state.angle_of_attack = static_cast<Degrees>(current_air_data_.angle_of_attack);
        state.attitude.pitch = static_cast<Degrees>(current_inertial_data_.pitch_deg);
        state.attitude.roll = static_cast<Degrees>(current_inertial_data_.roll_deg);

        sps_->update(state);
        current_control_commands_ = sps_->protectCommands(current_control_commands_);
        current_sps_status_.active = (sps_->getStickShakerStatus().active || sps_->getStickPusherStatus().active);
    });

    bool shaker_active = sps_->getStickShakerStatus().active;
    bool pusher_active = sps_->getStickPusherStatus().active;

    // Measure response times for shaker and pusher
    if (sps_condition_detected_) {
        auto response_end = std::chrono::high_resolution_clock::now();
        double response_time_ms = std::chrono::duration<double>(response_end - sps_detection_start_).count() * 1000.0;

        if (shaker_active || pusher_active) {
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                sps_response_time_history_.push_back(response_time_ms);
            }

            if (data_logger_) {
                data_logger_->logTiming("SPS_RESPONSE", response_time_ms);

                // Check timing requirements
                if (shaker_active && response_time_ms > config_.max_sps_shaker_response_ms) {
                    data_logger_->logTimingViolation("SPS_SHAKER", "Response Time",
                                                    response_time_ms, config_.max_sps_shaker_response_ms);
                }

                if (pusher_active && response_time_ms > config_.max_sps_pusher_response_ms) {
                    data_logger_->logTimingViolation("SPS_PUSHER", "Response Time",
                                                    response_time_ms, config_.max_sps_pusher_response_ms);
                }
            }

            sps_condition_detected_ = false;  // Reset for next detection
        }
    }

    if (data_logger_) {
        data_logger_->logTiming("SPS", execution_time_ms);

        if (shaker_active) {
            data_logger_->logEvent("STALL_WARNING", "Stick shaker activated");
        }

        if (pusher_active) {
            data_logger_->logEvent("STALL_PROTECTION", "Stick pusher activated");
        }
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

void HILTestFramework::validatePerformance() {
    // Validate autopilot performance against requirements
    if (current_autopilot_commands_.autopilot_engaged) {
        double altitude_error = std::abs(static_cast<double>(current_autopilot_commands_.selected_altitude) - current_air_data_.pressure_altitude);
        if (altitude_error > 50.0 && data_logger_) {
            data_logger_->logEvent("PERFORMANCE_VIOLATION",
                "Altitude error exceeded limit: " + std::to_string(altitude_error) + " ft");
        }

        double heading_error = std::abs(static_cast<double>(current_autopilot_commands_.selected_heading) - current_inertial_data_.heading_deg);
        if (heading_error > 180.0) heading_error = 360.0 - heading_error;
        if (heading_error > 2.0 && data_logger_) {
            data_logger_->logEvent("PERFORMANCE_VIOLATION",
                "Heading error exceeded limit: " + std::to_string(heading_error) + " deg");
        }
    }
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
    // Simple CPU utilization estimation based on cycle timing
    // In a real implementation, this would use system calls or performance counters
    
    if (!loop_latency_history_.empty()) {
        double latest_cycle_time = loop_latency_history_.back();
        double target_cycle_time = 1000.0 / config_.update_frequency_hz; // ms
        
        // Estimate CPU utilization as ratio of actual to target cycle time
        double estimated_cpu_percent = (latest_cycle_time / target_cycle_time) * 100.0;
        estimated_cpu_percent = std::min(100.0, estimated_cpu_percent); // Cap at 100%
        
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            cpu_utilization_history_.push_back(estimated_cpu_percent);
        }
        
        if (data_logger_) {
            data_logger_->logCPUUtilization(estimated_cpu_percent);
            
            // Check for CPU utilization violation (70% requirement)
            if (estimated_cpu_percent > config_.max_cpu_utilization_percent) {
                data_logger_->logTimingViolation("CPU", "Utilization", 
                                                estimated_cpu_percent, config_.max_cpu_utilization_percent);
            }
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
        active_faults_[sensor_type] = fault_type;

        if (data_logger_) {
            data_logger_->logFault(sensor_type, fault_type);
        }
    }
}

void HILTestFramework::injectActuatorFault(const std::string& actuator_type, const std::string& fault_type) {
    active_faults_[actuator_type] = fault_type;

    if (data_logger_) {
        data_logger_->logFault(actuator_type, fault_type);
    }
}

void HILTestFramework::injectSystemFault(const std::string& system_type, const std::string& fault_type) {
    active_faults_[system_type] = fault_type;

    if (data_logger_) {
        data_logger_->logFault(system_type, fault_type);
    }
}

void HILTestFramework::clearAllFaults() {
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