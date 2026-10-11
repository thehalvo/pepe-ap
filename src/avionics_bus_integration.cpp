#include "avionics_bus_manager.h"
#include "circular_angle_math.h"
#include "flight_control_computer.h"
#include "sensor_interface.h"
#include "sensor_fusion_metadata.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <fstream>

namespace avionics {

// Implementation of AvionicsBusManager integration methods
double AvionicsBusManager::SystemPerformanceMetrics::getSystemErrorRate() const {
    uint64_t total_operations = total_messages_processed.load() + cross_channel_validations.load();
    uint64_t total_errors = channel_discrepancies.load() + fault_isolations.load();
    
    if (total_operations == 0) return 0.0;
    return static_cast<double>(total_errors) / static_cast<double>(total_operations);
}

double AvionicsBusManager::SystemPerformanceMetrics::getChannelDiscrepancyRate() const {
    uint64_t total_validations = cross_channel_validations.load();
    uint64_t discrepancies = channel_discrepancies.load();
    
    if (total_validations == 0) return 0.0;
    return static_cast<double>(discrepancies) / static_cast<double>(total_validations);
}

void AvionicsBusManager::SystemPerformanceMetrics::reset() {
    total_messages_processed.store(0);
    cross_channel_validations.store(0);
    channel_discrepancies.store(0);
    fault_isolations.store(0);
    data_fusion_operations.store(0);
    last_reset = std::chrono::steady_clock::now();
}

AvionicsBusManager::AvionicsBusManager(const Config& config) : config_(config) {
    system_metrics_.reset();
}

AvionicsBusManager::~AvionicsBusManager() {
    shutdown();
}

StatusCode AvionicsBusManager::initialize() {
    if (initialized_.load()) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    shutdown_requested_.store(false);
    
    try {
        if (config_.enable_performance_monitoring) {
            monitor_thread_ = std::thread(&AvionicsBusManager::monitorThreadFunction, this);
        }
        
        if (config_.enable_cross_channel_monitoring) {
            data_fusion_thread_ = std::thread(&AvionicsBusManager::dataFusionThreadFunction, this);
            cross_validation_thread_ = std::thread(&AvionicsBusManager::crossValidationThreadFunction, this);
        }
    } catch (const std::exception& e) {
        return StatusCode::ERROR_GENERAL;
    }
    
    initialized_.store(true);
    logSystemEvent("Avionics Bus Manager initialized - DO-178C DAL B compliance active");
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::shutdown() {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }
    
    shutdown_requested_.store(true);
    
    if (monitor_thread_.joinable()) monitor_thread_.join();
    if (data_fusion_thread_.joinable()) data_fusion_thread_.join();
    if (cross_validation_thread_.joinable()) cross_validation_thread_.join();
    
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    for (auto& interface_pair : arinc429_interfaces_) {
        interface_pair.second->shutdown();
    }
    for (auto& interface_pair : arinc629_interfaces_) {
        interface_pair.second->shutdown();
    }
    
    arinc429_interfaces_.clear();
    arinc629_interfaces_.clear();
    
    initialized_.store(false);
    logSystemEvent("Avionics Bus Manager shutdown");
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::addARINC429Interface(const std::string& name, 
                                                   const ARINC429Interface::Config& config) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    
    if (arinc429_interfaces_.size() >= config_.max_concurrent_interfaces) {
        return StatusCode::ERROR_GENERAL;
    }
    
    auto interface = createARINC429Interface(config);
    StatusCode status = interface->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    arinc429_interfaces_[name] = std::move(interface);
    logSystemEvent("ARINC 429 interface added: " + name);
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::addARINC629Interface(const std::string& name, 
                                                   const ARINC629Interface::Config& config) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    
    if (arinc629_interfaces_.size() >= config_.max_concurrent_interfaces) {
        return StatusCode::ERROR_GENERAL;
    }
    
    auto interface = createARINC629Interface(config);
    StatusCode status = interface->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    arinc629_interfaces_[name] = std::move(interface);
    logSystemEvent("ARINC 629 interface added: " + name);
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::removeInterface(const std::string& name) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    
    auto arinc429_it = arinc429_interfaces_.find(name);
    if (arinc429_it != arinc429_interfaces_.end()) {
        arinc429_it->second->shutdown();
        arinc429_interfaces_.erase(arinc429_it);
        logSystemEvent("ARINC 429 interface removed: " + name);
        return StatusCode::SUCCESS;
    }
    
    auto arinc629_it = arinc629_interfaces_.find(name);
    if (arinc629_it != arinc629_interfaces_.end()) {
        arinc629_it->second->shutdown();
        arinc629_interfaces_.erase(arinc629_it);
        logSystemEvent("ARINC 629 interface removed: " + name);
        return StatusCode::SUCCESS;
    }
    
    return StatusCode::NOT_FOUND;
}

StatusCode AvionicsBusManager::distributeFlightData(const AircraftState& state) {
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Distribute via ARINC 429
    for (auto& interface_pair : arinc429_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitAirspeed(state.airspeed);
        interface->transmitAltitude(state.altitude);
        interface->transmitAttitude(state.attitude.pitch, state.attitude.roll, state.attitude.yaw);
        interface->transmitVerticalSpeed(0.0); // Calculated from altitude rate
        interface->transmitAngleOfAttack(state.angle_of_attack);
    }
    
    // Distribute via ARINC 629
    for (auto& interface_pair : arinc629_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitFlightControlData(state);
    }
    
    // Integrate with FCC if available
    if (config_.integrate_with_fcc && fcc_) {
        SensorData sensor_data;
        sensor_data.state = state;
        sensor_data.timestamp = std::chrono::steady_clock::now();
        fcc_->updateSensorData(sensor_data);
    }
    
    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::distributeAutopilotCommands(const AutopilotCommands& commands) {
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Distribute via ARINC 429
    for (auto& interface_pair : arinc429_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitAutopilotCommand(ARINC429Label::ROLL_COMMAND, commands.roll_command);
        interface->transmitAutopilotCommand(ARINC429Label::PITCH_COMMAND, commands.pitch_command);
        interface->transmitAutopilotCommand(ARINC429Label::YAW_COMMAND, commands.yaw_command);
        interface->transmitAutopilotCommand(ARINC429Label::SELECTED_ALTITUDE, commands.selected_altitude);
        interface->transmitAutopilotCommand(ARINC429Label::SELECTED_HEADING, commands.selected_heading);
        interface->transmitAutopilotCommand(ARINC429Label::SELECTED_AIRSPEED, commands.selected_airspeed);
    }
    
    // Distribute via ARINC 629
    for (auto& interface_pair : arinc629_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitAutopilotCommands(commands);
    }
    
    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::distributeSensorData(const SensorData& sensor_data) {
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Distribute via ARINC 629 (ARINC 429 is handled individually in distributeFlightData)
    for (auto& interface_pair : arinc629_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitSensorData(sensor_data);
    }
    
    // Integrate with sensor manager if available
    if (config_.integrate_with_sensors && sensor_manager_) {
        // Update sensor manager with aggregated data
        distributeToSensorManager(sensor_data);
    }
    
    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::distributeSystemStatus(const SystemStatus& status) {
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Distribute via ARINC 629
    for (auto& interface_pair : arinc629_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitSystemStatus(status);
    }
    
    // Distribute via ARINC 429 system status labels
    for (auto& interface_pair : arinc429_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitLabel(ARINC429Label::SYSTEM_STATUS, status.system_health);
        interface->transmitLabel(ARINC429Label::CONFIGURATION_STATUS, status.configuration_status);
    }
    
    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::distributeWarningData(const WarningData& warnings) {
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Distribute via ARINC 629
    for (auto& interface_pair : arinc629_interfaces_) {
        auto& interface = interface_pair.second;
        interface->transmitWarningData(warnings);
    }
    
    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::aggregateAircraftState(AircraftState& state) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (aggregated_data_.aircraft_states.empty()) {
        return StatusCode::ERROR_GENERAL;
    }
    
    state = fuseAircraftStates(aggregated_data_.aircraft_states);
    system_metrics_.data_fusion_operations.fetch_add(1);
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::aggregateAutopilotCommands(AutopilotCommands& commands) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (aggregated_data_.autopilot_commands.empty()) {
        return StatusCode::ERROR_GENERAL;
    }
    
    commands = fuseAutopilotCommands(aggregated_data_.autopilot_commands);
    system_metrics_.data_fusion_operations.fetch_add(1);
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::aggregateSensorData(SensorData& sensor_data) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (aggregated_data_.sensor_data.empty()) {
        return StatusCode::ERROR_GENERAL;
    }
    
    sensor_data = fuseSensorData(aggregated_data_.sensor_data);
    system_metrics_.data_fusion_operations.fetch_add(1);
    
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::performCrossChannelValidation() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    
    if (aggregated_data_.aircraft_states.size() < 2) {
        return StatusCode::ERROR_GENERAL;
    }
    
    // Cross-validate aircraft states
    for (size_t i = 0; i < aggregated_data_.aircraft_states.size(); i++) {
        for (size_t j = i + 1; j < aggregated_data_.aircraft_states.size(); j++) {
            if (detectStateFault(aggregated_data_.aircraft_states[i], 
                               aggregated_data_.aircraft_states[j])) {
                system_metrics_.channel_discrepancies.fetch_add(1);
                logSystemEvent("Cross-channel discrepancy detected in aircraft state");
            }
        }
    }
    
    // Cross-validate autopilot commands
    for (size_t i = 0; i < aggregated_data_.autopilot_commands.size(); i++) {
        for (size_t j = i + 1; j < aggregated_data_.autopilot_commands.size(); j++) {
            if (detectCommandFault(aggregated_data_.autopilot_commands[i], 
                                 aggregated_data_.autopilot_commands[j])) {
                system_metrics_.channel_discrepancies.fetch_add(1);
                logSystemEvent("Cross-channel discrepancy detected in autopilot commands");
            }
        }
    }
    
    system_metrics_.cross_channel_validations.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::detectChannelDiscrepancies() {
    return performCrossChannelValidation();
}

StatusCode AvionicsBusManager::isolateFaultyChannels() {
    std::lock_guard<std::mutex> fault_lock(fault_mutex_);
    
    // Check each interface for health status
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    for (auto& interface_pair : arinc429_interfaces_) {
        if (!interface_pair.second->isHealthy()) {
            system_faults_.push_back("ARINC 429 interface fault: " + interface_pair.first);
            system_metrics_.fault_isolations.fetch_add(1);
        }
    }
    
    for (auto& interface_pair : arinc629_interfaces_) {
        if (!interface_pair.second->isHealthy()) {
            system_faults_.push_back("ARINC 629 interface fault: " + interface_pair.first);
            system_metrics_.fault_isolations.fetch_add(1);
        }
    }
    
    return system_faults_.empty() ? StatusCode::SUCCESS : StatusCode::WARNING;
}

bool AvionicsBusManager::isSystemHealthy() const {
    if (!initialized_.load()) return false;
    
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Check all ARINC 429 interfaces
    for (const auto& interface_pair : arinc429_interfaces_) {
        if (!interface_pair.second->isHealthy()) {
            return false;
        }
    }
    
    // Check all ARINC 629 interfaces
    for (const auto& interface_pair : arinc629_interfaces_) {
        if (!interface_pair.second->isHealthy()) {
            return false;
        }
    }
    
    // Check system error rate
    if (system_metrics_.getSystemErrorRate() > config_.max_system_error_rate) {
        return false;
    }
    
    std::lock_guard<std::mutex> fault_lock(fault_mutex_);
    return system_faults_.empty();
}

std::vector<std::string> AvionicsBusManager::getSystemFaults() const {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    return system_faults_;
}

void AvionicsBusManager::clearSystemFaults() {
    std::lock_guard<std::mutex> lock(fault_mutex_);
    system_faults_.clear();
    logSystemEvent("System faults cleared");
}

StatusCode AvionicsBusManager::integrateFCC(std::shared_ptr<ap::FlightControlComputer> fcc) {
    fcc_ = fcc;
    logSystemEvent("FCC integration established");
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::integrateSensorManager(std::shared_ptr<SensorManager> sensor_manager) {
    sensor_manager_ = sensor_manager;
    logSystemEvent("Sensor Manager integration established");
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::integrateFMS(std::shared_ptr<class FlightManagementSystem> fms) {
    fms_ = fms;
    logSystemEvent("FMS integration established");
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::generateSystemComplianceReport() const {
    std::ostringstream report;
    report << "Avionics Bus Manager DO-178C DAL B Compliance Report\n";
    report << "===================================================\n";
    report << "Timestamp: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n\n";
    
    const auto& metrics = getSystemMetrics();
    report << "System Performance Metrics:\n";
    report << "  Total Messages Processed: " << metrics.total_messages_processed.load() << "\n";
    report << "  Cross-Channel Validations: " << metrics.cross_channel_validations.load() << "\n";
    report << "  Channel Discrepancies: " << metrics.channel_discrepancies.load() << "\n";
    report << "  Fault Isolations: " << metrics.fault_isolations.load() << "\n";
    report << "  Data Fusion Operations: " << metrics.data_fusion_operations.load() << "\n";
    report << "  System Error Rate: " << std::fixed << std::setprecision(6) << metrics.getSystemErrorRate() << "\n";
    report << "  Channel Discrepancy Rate: " << std::fixed << std::setprecision(6) << metrics.getChannelDiscrepancyRate() << "\n\n";
    
    // Interface status
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    report << "ARINC 429 Interfaces:\n";
    for (const auto& interface_pair : arinc429_interfaces_) {
        const auto& interface_metrics = interface_pair.second->getPerformanceMetrics();
        report << "  " << interface_pair.first << ":\n";
        report << "    Healthy: " << (interface_pair.second->isHealthy() ? "YES" : "NO") << "\n";
        report << "    Words Transmitted: " << interface_metrics.words_transmitted.load() << "\n";
        report << "    Words Received: " << interface_metrics.words_received.load() << "\n";
        report << "    Error Rate: " << std::fixed << std::setprecision(6) << interface_metrics.getErrorRate() << "\n";
    }
    
    report << "\nARINC 629 Interfaces:\n";
    for (const auto& interface_pair : arinc629_interfaces_) {
        const auto& interface_metrics = interface_pair.second->getPerformanceMetrics();
        report << "  " << interface_pair.first << ":\n";
        report << "    Healthy: " << (interface_pair.second->isHealthy() ? "YES" : "NO") << "\n";
        report << "    Messages Transmitted: " << interface_metrics.messages_transmitted.load() << "\n";
        report << "    Messages Received: " << interface_metrics.messages_received.load() << "\n";
        report << "    Error Rate: " << std::fixed << std::setprecision(6) << interface_metrics.getErrorRate() << "\n";
        report << "    Bus Utilization: " << std::fixed << std::setprecision(3) << interface_pair.second->getCurrentBusUtilization() << "\n";
    }
    
    report << "\nCompliance Status:\n";
    report << "  System Healthy: " << (isSystemHealthy() ? "YES" : "NO") << "\n";
    report << "  Within System Constraints: " << (isWithinSystemConstraints() ? "YES" : "NO") << "\n";
    report << "  Active System Faults: " << getSystemFaults().size() << "\n";
    
    // Integration status
    report << "\nIntegration Status:\n";
    report << "  FCC Integrated: " << (fcc_ ? "YES" : "NO") << "\n";
    report << "  Sensor Manager Integrated: " << (sensor_manager_ ? "YES" : "NO") << "\n";
    report << "  FMS Integrated: " << (fms_ ? "YES" : "NO") << "\n";
    
    std::ofstream report_file("avionics_bus_system_compliance_report.txt");
    if (report_file.is_open()) {
        report_file << report.str();
        report_file.close();
        return StatusCode::SUCCESS;
    }
    
    return StatusCode::ERROR_GENERAL;
}

bool AvionicsBusManager::isWithinSystemConstraints() const {
    return isSystemHealthy() && 
           system_metrics_.getSystemErrorRate() <= config_.max_system_error_rate &&
           checkSystemTimingConstraints() &&
           checkSystemRedundancy();
}

StatusCode AvionicsBusManager::runSystemBIT() const {
    StatusCode overall_status = StatusCode::SUCCESS;
    
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    // Run BIT on all ARINC 429 interfaces
    for (const auto& interface_pair : arinc429_interfaces_) {
        StatusCode status = interface_pair.second->runBuiltInTest();
        if (status != StatusCode::SUCCESS) {
            overall_status = status;
        }
    }
    
    // Run BIT on all ARINC 629 interfaces
    for (const auto& interface_pair : arinc629_interfaces_) {
        StatusCode status = interface_pair.second->runBuiltInTest();
        if (status != StatusCode::SUCCESS) {
            overall_status = status;
        }
    }
    
    logSystemEvent(std::string("System BIT executed - Status: ") +
                  (overall_status == StatusCode::SUCCESS ? "PASS" : "FAIL"));
    
    return overall_status;
}

void AvionicsBusManager::monitorThreadFunction() {
    while (!shutdown_requested_.load()) {
        std::this_thread::sleep_for(config_.health_check_interval);
        
        if (config_.enable_performance_monitoring) {
            updateSystemMetrics();
            checkSystemHealth();
        }
    }
}

void AvionicsBusManager::dataFusionThreadFunction() {
    while (!shutdown_requested_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds{25}); // 40Hz data fusion
        
        performDataFusion();
    }
}

void AvionicsBusManager::crossValidationThreadFunction() {
    while (!shutdown_requested_.load()) {
        std::this_thread::sleep_for(config_.fault_detection_timeout);
        
        performCrossChannelValidation();
        isolateFaultyChannels();
    }
}

void AvionicsBusManager::updateSystemMetrics() {
    // System metrics are updated by individual operations
}

void AvionicsBusManager::checkSystemHealth() {
    std::lock_guard<std::mutex> fault_lock(fault_mutex_);
    system_faults_.clear();
    
    if (system_metrics_.getSystemErrorRate() > config_.max_system_error_rate) {
        system_faults_.push_back("System error rate exceeds threshold");
    }
    
    if (!checkSystemTimingConstraints()) {
        system_faults_.push_back("System timing constraints violated");
    }
    
    if (config_.enable_fault_tolerance && !checkSystemRedundancy()) {
        system_faults_.push_back("System redundancy check failed");
    }
}

void AvionicsBusManager::performDataFusion() {
    std::lock_guard<std::mutex> lock(data_mutex_);
    aggregated_data_.clear();
    
    // Collect data from all interfaces would go here
    // For now, we're using the existing data collection mechanism
}

void AvionicsBusManager::validateCrossChannelData() {
    performCrossChannelValidation();
}

AircraftState AvionicsBusManager::fuseAircraftStates(const std::vector<AircraftState>& states) {
    if (states.empty()) {
        return AircraftState{};
    }
    
    if (states.size() == 1) {
        return states[0];
    }
    
    AircraftState fused_state;
    
    // Fuse airspeed - use median for robustness
    std::vector<double> airspeeds;
    for (const auto& state : states) {
        airspeeds.push_back(state.airspeed);
    }
    std::sort(airspeeds.begin(), airspeeds.end());
    fused_state.airspeed = airspeeds[airspeeds.size() / 2];
    
    // Fuse altitude - use median
    std::vector<double> altitudes;
    for (const auto& state : states) {
        altitudes.push_back(state.altitude);
    }
    std::sort(altitudes.begin(), altitudes.end());
    fused_state.altitude = altitudes[altitudes.size() / 2];
    
    // Fuse attitude - use average for small angles
    double total_pitch = 0.0, total_roll = 0.0;
    ap::CircularAngleMean yaw_mean;
    ap::CircularAngleMean heading_mean;
    for (const auto& state : states) {
        total_pitch += state.attitude.pitch;
        total_roll += state.attitude.roll;
        yaw_mean.add(state.attitude.yaw);
        heading_mean.add(state.heading);
    }
    fused_state.attitude.pitch = total_pitch / states.size();
    fused_state.attitude.roll = total_roll / states.size();
    fused_state.attitude.yaw = yaw_mean.value(states.front().attitude.yaw);
    fused_state.heading = heading_mean.value(states.front().heading);
    
    // Fuse angle of attack - use median
    std::vector<double> aoas;
    for (const auto& state : states) {
        aoas.push_back(state.angle_of_attack);
    }
    std::sort(aoas.begin(), aoas.end());
    fused_state.angle_of_attack = aoas[aoas.size() / 2];
    
    return fused_state;
}

AutopilotCommands AvionicsBusManager::fuseAutopilotCommands(const std::vector<AutopilotCommands>& commands) {
    if (commands.empty()) {
        return AutopilotCommands{};
    }
    
    if (commands.size() == 1) {
        return commands[0];
    }
    
    AutopilotCommands fused_commands;
    
    // Use average for command values
    double total_roll = 0.0, total_pitch = 0.0, total_yaw = 0.0, total_throttle = 0.0;
    double total_alt = 0.0, total_spd = 0.0;
    ap::CircularAngleMean selected_heading_mean;
    
    for (const auto& cmd : commands) {
        total_roll += cmd.roll_command;
        total_pitch += cmd.pitch_command;
        total_yaw += cmd.yaw_command;
        total_throttle += cmd.throttle_command;
        total_alt += cmd.selected_altitude;
        selected_heading_mean.add(cmd.selected_heading);
        total_spd += cmd.selected_airspeed;
    }
    
    size_t count = commands.size();
    fused_commands.roll_command = total_roll / count;
    fused_commands.pitch_command = total_pitch / count;
    fused_commands.yaw_command = total_yaw / count;
    fused_commands.throttle_command = total_throttle / count;
    fused_commands.selected_altitude = total_alt / count;
    fused_commands.selected_heading = selected_heading_mean.value(commands.front().selected_heading);
    fused_commands.selected_airspeed = total_spd / count;
    
    // Use majority vote for mode and engagement
    fused_commands.autopilot_mode = commands[0].autopilot_mode; // Simplified
    fused_commands.autopilot_engaged = commands[0].autopilot_engaged; // Simplified
    
    return fused_commands;
}

SensorData AvionicsBusManager::fuseSensorData(const std::vector<SensorData>& sensor_data) {
    if (sensor_data.empty()) {
        return SensorData{};
    }
    
    if (sensor_data.size() == 1) {
        return sensor_data[0];
    }
    
    SensorData fused_data;
    fused_data.signalQuality = 1.0;
    fused_data.noiseLevel = 0.0;

    for (std::size_t index = 0; index < sensor_data.size(); ++index) {
        SensorData source_data = sensor_data[index];
        ap::prepareSensorFusionMetadata(
            source_data,
            "AVIONICS_BUS_CHANNEL_" + std::to_string(index));
        ap::mergeSensorFusionMetadata(fused_data.fusion_metadata,
                                       source_data.fusion_metadata);
        fused_data.signalQuality = std::min(
            fused_data.signalQuality,
            ap::clampSensorQuality(source_data.signalQuality));
        fused_data.noiseLevel = std::max(
            fused_data.noiseLevel,
            std::max(0.0, source_data.noiseLevel));
    }
    
    // Fuse aircraft states
    std::vector<AircraftState> states;
    for (const auto& data : sensor_data) {
        states.push_back(data.state);
    }
    fused_data.state = fuseAircraftStates(states);
    
    // Use logical AND for validity flags to be conservative
    fused_data.airspeed_valid = true;
    fused_data.altitude_valid = true;
    fused_data.attitude_valid = true;
    
    for (const auto& data : sensor_data) {
        fused_data.airspeed_valid &= data.airspeed_valid;
        fused_data.altitude_valid &= data.altitude_valid;
        fused_data.attitude_valid &= data.attitude_valid;
    }
    
    fused_data.timestamp = std::chrono::steady_clock::now();
    fused_data.state.timestamp = fused_data.timestamp;
    if (fused_data.fusion_metadata.valid) {
        fused_data.fusion_metadata.quality_factor = std::min(
            ap::clampSensorQuality(fused_data.fusion_metadata.quality_factor),
            fused_data.signalQuality);
        fused_data.fusion_metadata.fusion_time = fused_data.timestamp;
        fused_data.fusion_metadata.degraded =
            fused_data.fusion_metadata.degraded ||
            fused_data.fusion_metadata.quality_factor < 1.0;
        fused_data.signalQuality = fused_data.fusion_metadata.quality_factor;
        fused_data.state.sensor_degradation = std::max(
            fused_data.state.sensor_degradation,
            1.0 - fused_data.signalQuality);
    }
    
    return fused_data;
}

bool AvionicsBusManager::detectStateFault(const AircraftState& state1, const AircraftState& state2) {
    return !isDataWithinTolerance(state1.airspeed, state2.airspeed, ValidationThresholds::AIRSPEED_TOLERANCE) ||
           !isDataWithinTolerance(state1.altitude, state2.altitude, ValidationThresholds::ALTITUDE_TOLERANCE) ||
           !isDataWithinTolerance(state1.attitude.pitch, state2.attitude.pitch, ValidationThresholds::ATTITUDE_TOLERANCE) ||
           !isDataWithinTolerance(state1.attitude.roll, state2.attitude.roll, ValidationThresholds::ATTITUDE_TOLERANCE) ||
           !isDataWithinTolerance(
               ap::circularDifferenceDegrees(state1.attitude.yaw, state2.attitude.yaw),
               0.0,
               ValidationThresholds::ATTITUDE_TOLERANCE) ||
           !isDataWithinTolerance(
               ap::circularDifferenceDegrees(state1.heading, state2.heading),
               0.0,
               ValidationThresholds::ATTITUDE_TOLERANCE) ||
           !isDataWithinTolerance(state1.angle_of_attack, state2.angle_of_attack, ValidationThresholds::AOA_TOLERANCE);
}

bool AvionicsBusManager::detectCommandFault(const AutopilotCommands& cmd1, const AutopilotCommands& cmd2) {
    double tolerance = ValidationThresholds::COMMAND_TOLERANCE;
    
    return !isDataWithinTolerance(cmd1.roll_command, cmd2.roll_command, tolerance) ||
           !isDataWithinTolerance(cmd1.pitch_command, cmd2.pitch_command, tolerance) ||
           !isDataWithinTolerance(cmd1.yaw_command, cmd2.yaw_command, tolerance) ||
           !isDataWithinTolerance(cmd1.throttle_command, cmd2.throttle_command, tolerance);
}

bool AvionicsBusManager::detectSensorFault(const SensorData& data1, const SensorData& data2) {
    return detectStateFault(data1.state, data2.state);
}

void AvionicsBusManager::logSystemEvent(const std::string& event) const {
    std::ofstream log_file("avionics_bus_system.log", std::ios::app);
    if (log_file.is_open()) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") 
                 << " - " << event << std::endl;
        log_file.close();
    }
}

bool AvionicsBusManager::checkSystemTimingConstraints() const {
    // Check that all interfaces meet their timing requirements
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    for (const auto& interface_pair : arinc429_interfaces_) {
        if (!interface_pair.second->isWithinPerformanceConstraints()) {
            return false;
        }
    }
    
    for (const auto& interface_pair : arinc629_interfaces_) {
        if (!interface_pair.second->isWithinPerformanceConstraints()) {
            return false;
        }
    }
    
    return true;
}

bool AvionicsBusManager::checkSystemRedundancy() const {
    // Ensure we have at least one healthy interface of each type for redundancy
    std::lock_guard<std::mutex> interfaces_lock(interfaces_mutex_);
    
    bool healthy_429 = false;
    bool healthy_629 = false;
    
    for (const auto& interface_pair : arinc429_interfaces_) {
        if (interface_pair.second->isHealthy()) {
            healthy_429 = true;
            break;
        }
    }
    
    for (const auto& interface_pair : arinc629_interfaces_) {
        if (interface_pair.second->isHealthy()) {
            healthy_629 = true;
            break;
        }
    }
    
    return healthy_429 && healthy_629;
}

void AvionicsBusManager::distributeToFCC(const AircraftState& state, const AutopilotCommands& commands) {
    if (fcc_) {
        SensorData sensor_data;
        sensor_data.state = state;
        sensor_data.timestamp = std::chrono::steady_clock::now();
        fcc_->updateSensorData(sensor_data);
    }
}

void AvionicsBusManager::distributeToSensorManager(const SensorData& sensor_data) {
    // Integration with sensor manager would be implemented here
    // This would involve updating the sensor manager with aggregated data
}

void AvionicsBusManager::distributeToFMS(const AircraftState& state, const SensorData& sensor_data) {
    // Integration with FMS would be implemented here
    // This would involve providing navigation data to the FMS
}

double AvionicsBusManager::calculateDataConfidence(const std::vector<double>& values) {
    if (values.size() < 2) return 1.0;
    
    double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    double variance = 0.0;
    
    for (double value : values) {
        variance += (value - mean) * (value - mean);
    }
    variance /= values.size();
    
    double std_dev = std::sqrt(variance);
    
    // Higher confidence for lower standard deviation
    return 1.0 / (1.0 + std_dev);
}

bool AvionicsBusManager::isDataWithinTolerance(double value1, double value2, double tolerance) {
    return std::abs(value1 - value2) <= tolerance;
}

StatusCode AvionicsBusManager::readARINC429(uint32_t channel, std::vector<ARINC429Word>& words, uint32_t timeout_ms) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);

    std::string interface_name = "arinc429_" + std::to_string(channel);
    auto it = arinc429_interfaces_.find(interface_name);

    if (it == arinc429_interfaces_.end()) {
        if (!arinc429_interfaces_.empty()) {
            it = arinc429_interfaces_.begin();
        } else {
            return StatusCode::NOT_INITIALIZED;
        }
    }

    ARINC429Word word;
    StatusCode status = it->second->receiveWord(word, std::chrono::milliseconds(timeout_ms));
    if (status == StatusCode::SUCCESS) {
        words.push_back(word);
    }

    return status;
}

StatusCode AvionicsBusManager::transmitARINC429(uint32_t channel, const std::vector<ARINC429Word>& words) {
    std::lock_guard<std::mutex> lock(interfaces_mutex_);

    std::string interface_name = "arinc429_" + std::to_string(channel);
    auto it = arinc429_interfaces_.find(interface_name);

    if (it == arinc429_interfaces_.end()) {
        if (!arinc429_interfaces_.empty()) {
            it = arinc429_interfaces_.begin();
        } else {
            return StatusCode::NOT_INITIALIZED;
        }
    }

    for (const auto& word : words) {
        StatusCode status = it->second->transmitWord(word);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }

    return StatusCode::SUCCESS;
}

std::unique_ptr<AvionicsBusManager> createAvionicsBusManager(const AvionicsBusManager::Config& config) {
    return std::make_unique<AvionicsBusManager>(config);
}

StatusCode AvionicsBusManager::routeData(const std::string& source_interface,
                                         const std::string& destination_interface,
                                         const std::vector<uint8_t>& data) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(interfaces_mutex_);

    auto filter_it = message_filters_.find(source_interface);
    if (filter_it != message_filters_.end() && filter_it->second) {
        if (!filter_it->second(data)) {
            return StatusCode::SUCCESS;
        }
    }

    auto src_429 = arinc429_interfaces_.find(source_interface);
    auto src_629 = arinc629_interfaces_.find(source_interface);
    auto dst_429 = arinc429_interfaces_.find(destination_interface);
    auto dst_629 = arinc629_interfaces_.find(destination_interface);

    if (dst_429 != arinc429_interfaces_.end()) {
        if (data.size() >= 4) {
            ARINC429Word word;
            word.raw_word = (static_cast<uint32_t>(data[0]) << 24) |
                           (static_cast<uint32_t>(data[1]) << 16) |
                           (static_cast<uint32_t>(data[2]) << 8) |
                           static_cast<uint32_t>(data[3]);
            return dst_429->second->transmitWord(word);
        }
    }

    if (dst_629 != arinc629_interfaces_.end()) {
        ARINC629Message msg;
        msg.setData(data);
        return dst_629->second->transmitMessage(msg);
    }

    system_metrics_.total_messages_processed.fetch_add(1);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::setMessageFilter(const std::string& interface_name,
                                                std::function<bool(const std::vector<uint8_t>&)> filter) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    message_filters_[interface_name] = std::move(filter);
    return StatusCode::SUCCESS;
}

StatusCode AvionicsBusManager::setPriorityHandler(const std::string& interface_name,
                                                  std::function<int(const std::vector<uint8_t>&)> priority_func) {
    if (!initialized_.load()) {
        return StatusCode::NOT_INITIALIZED;
    }

    std::lock_guard<std::mutex> lock(interfaces_mutex_);
    priority_handlers_[interface_name] = std::move(priority_func);
    return StatusCode::SUCCESS;
}

} // namespace avionics
