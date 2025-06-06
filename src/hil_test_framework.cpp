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
        
        timing_log_ << "timestamp,component,execution_time_ms\n";
        
        initialized_ = true;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to initialize HIL data logger: " << e.what() << std::endl;
        return false;
    }
}

void HILDataLogger::logData(
    double timestamp_sec,
    const AirData& air_data,
    const InertialData& inertial_data,
    const ControlCommands& control_commands,
    const AutopilotCommands& autopilot_commands,
    const FlightEnvelopeProtectionStatus& fep_status,
    const StallProtectionStatus& sps_status) {
    
    if (!initialized_) return;
    
    std::lock_guard<std::mutex> lock(log_mutex_);
    
    data_log_ << std::fixed << std::setprecision(3)
              << timestamp_sec << ","
              << air_data.indicated_airspeed << ","
              << air_data.pressure_altitude << ","
              << air_data.angle_of_attack << ","
              << inertial_data.pitch << ","
              << inertial_data.roll << ","
              << inertial_data.yaw << ","
              << inertial_data.pitch_rate << ","
              << inertial_data.roll_rate << ","
              << inertial_data.yaw_rate << ","
              << control_commands.elevator_command << ","
              << control_commands.aileron_command << ","
              << control_commands.rudder_command << ","
              << control_commands.throttle_command << ","
              << autopilot_commands.target_altitude << ","
              << autopilot_commands.target_heading << ","
              << autopilot_commands.target_speed << ","
              << (fep_status.protection_active ? 1 : 0) << ","
              << (sps_status.stick_shaker_active ? 1 : 0) << ","
              << (sps_status.stick_pusher_active ? 1 : 0) << "\n";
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
    
    // Run validation
    if (validation_function) {
        validation_function(results);
    }
    
    // Default validation based on timing requirements
    bool timing_valid = (results.max_loop_latency_ms <= config_.max_loop_latency_ms) &&
                       (results.max_fcc_execution_time_ms <= config_.max_fcc_execution_time_ms);
    
    results.test_passed = timing_valid && results.error_messages.empty();
    
    if (data_logger_) {
        data_logger_->logEvent("TEST_END", 
            "HIL test completed - " + (results.test_passed ? "PASSED" : "FAILED"));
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
        next_cycle_time += loop_interval;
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
    // Update air data from aircraft model or sensors
    if (aircraft_model_) {
        current_air_data_ = aircraft_model_->getAirData();
        current_inertial_data_ = aircraft_model_->getInertialData();
    } else if (!air_data_sensors_.empty() && !inertial_sensors_.empty()) {
        // Use first available sensors
        current_air_data_ = air_data_sensors_[0]->read();
        current_inertial_data_ = inertial_sensors_[0]->read();
    }
    
    // Process through data fusion if available
    if (data_fusion_manager_) {
        // Data fusion manager would process multiple sensors
        auto fused_data = data_fusion_manager_->get_fused_data();
        current_air_data_ = fused_data.air_data;
        current_inertial_data_ = fused_data.inertial_data;
    }
}

void HILTestFramework::processAutopilotLogic() {
    if (!afd_) return;
    
    // Process autopilot flight director
    current_autopilot_commands_ = afd_->compute_commands(current_air_data_, current_inertial_data_);
}

void HILTestFramework::processFlightControlComputer() {
    if (!fcc_) return;
    
    // Measure FCC execution time
    double execution_time_ms = measureExecutionTime([this]() {
        current_control_commands_ = fcc_->compute_control_commands(
            current_air_data_, current_inertial_data_, current_autopilot_commands_);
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
    
    // Measure FEP execution time
    double execution_time_ms = measureExecutionTime([this]() {
        current_control_commands_ = fep_->protect_commands(
            current_air_data_, current_inertial_data_, current_control_commands_);
        current_fep_status_ = fep_->get_status();
    });
    
    if (data_logger_) {
        data_logger_->logTiming("FEP", execution_time_ms);
        
        if (current_fep_status_.protection_active) {
            data_logger_->logEvent("ENVELOPE_PROTECTION", "Flight envelope protection activated");
        }
    }
}

void HILTestFramework::processStallProtection() {
    if (!sps_) return;
    
    // Measure SPS execution time
    double execution_time_ms = measureExecutionTime([this]() {
        current_sps_status_ = sps_->process(current_air_data_);
    });
    
    if (data_logger_) {
        data_logger_->logTiming("SPS", execution_time_ms);
        
        if (current_sps_status_.stick_shaker_active) {
            data_logger_->logEvent("STALL_WARNING", "Stick shaker activated");
        }
        
        if (current_sps_status_.stick_pusher_active) {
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
    if (current_autopilot_commands_.altitude_mode_active) {
        double altitude_error = std::abs(current_autopilot_commands_.target_altitude - current_air_data_.pressure_altitude);
        if (altitude_error > 50.0 && data_logger_) { // ±50 ft requirement
            data_logger_->logEvent("PERFORMANCE_VIOLATION", 
                "Altitude error exceeded limit: " + std::to_string(altitude_error) + " ft");
        }
    }
    
    if (current_autopilot_commands_.heading_mode_active) {
        double heading_error = std::abs(current_autopilot_commands_.target_heading - current_inertial_data_.yaw);
        if (heading_error > 180.0) heading_error = 360.0 - heading_error; // Handle wraparound
        if (heading_error > 2.0 && data_logger_) { // ±2° requirement
            data_logger_->logEvent("PERFORMANCE_VIOLATION", 
                "Heading error exceeded limit: " + std::to_string(heading_error) + "°");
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
        auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(air_data_sensors_[0]);
        if (mock_sensor) {
            if (fault_type == "failure") {
                mock_sensor->simulateFailure();
            } else if (fault_type == "noise") {
                mock_sensor->enableNoise(true, 0.1); // 10% noise
            }
            
            active_faults_[sensor_type] = fault_type;
            
            if (data_logger_) {
                data_logger_->logFault(sensor_type, fault_type);
            }
        }
    }
}

void HILTestFramework::injectActuatorFault(const std::string& actuator_type, const std::string& fault_type) {
    auto mock_fcc = std::dynamic_pointer_cast<MockFlightControlComputer>(fcc_);
    if (mock_fcc) {
        mock_fcc->injectFault(actuator_type, fault_type);
        
        active_faults_[actuator_type] = fault_type;
        
        if (data_logger_) {
            data_logger_->logFault(actuator_type, fault_type);
        }
    }
}

void HILTestFramework::injectSystemFault(const std::string& system_type, const std::string& fault_type) {
    if (system_type == "fcc") {
        auto mock_fcc = std::dynamic_pointer_cast<MockFlightControlComputer>(fcc_);
        if (mock_fcc) {
            mock_fcc->injectFault("fcc", fault_type);
            
            active_faults_[system_type] = fault_type;
            
            if (data_logger_) {
                data_logger_->logFault(system_type, fault_type);
            }
        }
    }
}

void HILTestFramework::clearAllFaults() {
    // Clear sensor faults
    for (auto& sensor : air_data_sensors_) {
        auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
        if (mock_sensor) {
            mock_sensor->setValid(true);
            mock_sensor->enableNoise(false);
        }
    }
    
    for (auto& sensor : inertial_sensors_) {
        auto mock_sensor = std::dynamic_pointer_cast<MockInertialSensor>(sensor);
        if (mock_sensor) {
            mock_sensor->setValid(true);
            mock_sensor->enableNoise(false);
        }
    }
    
    // Clear actuator and system faults
    auto mock_fcc = std::dynamic_pointer_cast<MockFlightControlComputer>(fcc_);
    if (mock_fcc) {
        mock_fcc->clearFaults();
    }
    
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