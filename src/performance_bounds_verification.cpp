#include "performance_bounds_verification.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <sstream>

namespace ap {

//---------------------------------------------------------------------
// BoundsViolation Implementation
//---------------------------------------------------------------------

std::string BoundsViolation::toString() const {
    std::stringstream ss;
    ss << "[" << bound_id << "] " << subsystem << "::" << operation 
       << " - Measured: " << std::fixed << std::setprecision(3) << measured_value
       << ", Limit: " << bound_limit
       << ", Severity: ";
    
    switch (severity) {
        case ViolationSeverity::MINOR: ss << "MINOR"; break;
        case ViolationSeverity::MAJOR: ss << "MAJOR"; break;
        case ViolationSeverity::CRITICAL: ss << "CRITICAL"; break;
        case ViolationSeverity::CATASTROPHIC: ss << "CATASTROPHIC"; break;
    }
    
    if (under_fault_conditions) {
        ss << " (UNDER FAULT)";
    }
    
    if (!context.empty()) {
        ss << " - " << context;
    }
    
    return ss.str();
}

//---------------------------------------------------------------------
// SubsystemBoundsMonitor Implementation
//---------------------------------------------------------------------

SubsystemBoundsMonitor::SubsystemBoundsMonitor(const std::string& subsystem_name)
    : subsystem_name_(subsystem_name) {
}

//---------------------------------------------------------------------
// FCCBoundsMonitor Implementation
//---------------------------------------------------------------------

FCCBoundsMonitor::FCCBoundsMonitor() 
    : SubsystemBoundsMonitor("FlightControlComputer") {
}

StatusCode FCCBoundsMonitor::initialize() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing FCC Performance Bounds Monitor");
    
    bounds_.clear();
    operation_stats_.clear();
    
    setupFCCBounds();
    
    return StatusCode::OK;
}

void FCCBoundsMonitor::setupFCCBounds() {
    // FCC cycle time bound (20ms maximum)
    PerformanceBound cycle_time_bound;
    cycle_time_bound.id = "FCC-BOUND-001";
    cycle_time_bound.description = "FCC control loop execution time";
    cycle_time_bound.subsystem = subsystem_name_;
    cycle_time_bound.operation = "controlLoop";
    cycle_time_bound.type = BoundType::HARD_REAL_TIME;
    cycle_time_bound.limit = 20.0;
    cycle_time_bound.unit = MetricUnit::MILLISECONDS;
    cycle_time_bound.severity = ViolationSeverity::CRITICAL;
    cycle_time_bound.enabled = true;
    cycle_time_bound.requirement_id = "FCC-REQ-001";
    cycle_time_bound.dal_level = "DAL-A";
    cycle_time_bound.degraded_limit = 25.0; // 25% degradation allowed under fault
    cycle_time_bound.recovery_time_limit = 100.0; // Must recover within 100ms
    bounds_["controlLoop"] = cycle_time_bound;
    
    // Sensor to actuator latency bound (40ms maximum)
    PerformanceBound latency_bound;
    latency_bound.id = "FCC-BOUND-002";
    latency_bound.description = "Sensor input to actuator command latency";
    latency_bound.subsystem = subsystem_name_;
    latency_bound.operation = "sensorToActuator";
    latency_bound.type = BoundType::HARD_REAL_TIME;
    latency_bound.limit = 40.0;
    latency_bound.unit = MetricUnit::MILLISECONDS;
    latency_bound.severity = ViolationSeverity::CRITICAL;
    latency_bound.enabled = true;
    latency_bound.requirement_id = "FCC-REQ-002";
    latency_bound.dal_level = "DAL-A";
    latency_bound.degraded_limit = 50.0;
    latency_bound.recovery_time_limit = 200.0;
    bounds_["sensorToActuator"] = latency_bound;
    
    // CPU utilization bound (70% maximum)
    PerformanceBound cpu_bound;
    cpu_bound.id = "FCC-BOUND-003";
    cpu_bound.description = "FCC CPU utilization";
    cpu_bound.subsystem = subsystem_name_;
    cpu_bound.operation = "cpuUtilization";
    cpu_bound.type = BoundType::STATISTICAL;
    cpu_bound.limit = 70.0;
    cpu_bound.unit = MetricUnit::PERCENTAGE;
    cpu_bound.severity = ViolationSeverity::MAJOR;
    cpu_bound.enabled = true;
    cpu_bound.requirement_id = "FCC-REQ-003";
    cpu_bound.dal_level = "DAL-A";
    cpu_bound.degraded_limit = 85.0;
    cpu_bound.recovery_time_limit = 1000.0;
    bounds_["cpuUtilization"] = cpu_bound;
    
    // Altitude tracking accuracy (±50 ft)
    PerformanceBound altitude_accuracy_bound;
    altitude_accuracy_bound.id = "FCC-BOUND-004";
    altitude_accuracy_bound.description = "Altitude hold tracking accuracy";
    altitude_accuracy_bound.subsystem = subsystem_name_;
    altitude_accuracy_bound.operation = "altitudeTracking";
    altitude_accuracy_bound.type = BoundType::ACCURACY;
    altitude_accuracy_bound.limit = 50.0;
    altitude_accuracy_bound.unit = MetricUnit::FEET;
    altitude_accuracy_bound.severity = ViolationSeverity::MAJOR;
    altitude_accuracy_bound.enabled = true;
    altitude_accuracy_bound.requirement_id = "FCC-REQ-004";
    altitude_accuracy_bound.dal_level = "DAL-B";
    altitude_accuracy_bound.degraded_limit = 75.0;
    altitude_accuracy_bound.recovery_time_limit = 5000.0;
    bounds_["altitudeTracking"] = altitude_accuracy_bound;
    
    // Heading tracking accuracy (±2°)
    PerformanceBound heading_accuracy_bound;
    heading_accuracy_bound.id = "FCC-BOUND-005";
    heading_accuracy_bound.description = "Heading hold tracking accuracy";
    heading_accuracy_bound.subsystem = subsystem_name_;
    heading_accuracy_bound.operation = "headingTracking";
    heading_accuracy_bound.type = BoundType::ACCURACY;
    heading_accuracy_bound.limit = 2.0;
    heading_accuracy_bound.unit = MetricUnit::DEGREES;
    heading_accuracy_bound.severity = ViolationSeverity::MAJOR;
    heading_accuracy_bound.enabled = true;
    heading_accuracy_bound.requirement_id = "FCC-REQ-005";
    heading_accuracy_bound.dal_level = "DAL-B";
    heading_accuracy_bound.degraded_limit = 3.0;
    heading_accuracy_bound.recovery_time_limit = 3000.0;
    bounds_["headingTracking"] = heading_accuracy_bound;
}

StatusCode FCCBoundsMonitor::addBound(const PerformanceBound& bound) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    bounds_[bound.operation] = bound;
    return StatusCode::OK;
}

StatusCode FCCBoundsMonitor::recordMeasurement(const std::string& operation, 
                                              double value, 
                                              MetricUnit unit,
                                              const std::string& context) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    // Update statistics
    auto it = operation_stats_.find(operation);
    if (it == operation_stats_.end()) {
        it = operation_stats_.emplace(operation, MetricsStatistics(1000)).first;
    }
    it->second.addSample(value);
    
    return StatusCode::OK;
}

std::vector<BoundsViolation> FCCBoundsMonitor::checkBounds() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    std::vector<BoundsViolation> violations;
    
    for (const auto& [operation, bound] : bounds_) {
        if (!bound.enabled) continue;
        
        auto stats_it = operation_stats_.find(operation);
        if (stats_it == operation_stats_.end()) continue;
        
        const MetricsStatistics& stats = stats_it->second;
        if (stats.getSampleCount() == 0) continue;
        
        double current_limit = fault_mode_active_ ? bound.degraded_limit : bound.limit;
        bool violation_detected = false;
        double measured_value = 0.0;
        
        switch (bound.type) {
            case BoundType::HARD_REAL_TIME:
            case BoundType::SOFT_REAL_TIME:
                measured_value = stats.getMaximum();
                violation_detected = measured_value > current_limit;
                break;
                
            case BoundType::STATISTICAL:
                measured_value = stats.get95thPercentile();
                violation_detected = measured_value > current_limit;
                break;
                
            case BoundType::AVERAGE:
                measured_value = stats.getAverage();
                violation_detected = measured_value > current_limit;
                break;
                
            case BoundType::ACCURACY:
                measured_value = stats.getMaximum(); // Error magnitude
                violation_detected = measured_value > current_limit;
                break;
                
            default:
                continue;
        }
        
        if (violation_detected) {
            BoundsViolation violation;
            violation.bound_id = bound.id;
            violation.subsystem = bound.subsystem;
            violation.operation = bound.operation;
            violation.timestamp = std::chrono::steady_clock::now();
            violation.measured_value = measured_value;
            violation.bound_limit = current_limit;
            violation.severity = bound.severity;
            violation.context = "Statistical analysis of " + std::to_string(stats.getSampleCount()) + " samples";
            violation.under_fault_conditions = fault_mode_active_;
            violation.recovery_time = 0.0; // Would need time tracking for this
            
            violations.push_back(violation);
        }
    }
    
    return violations;
}

StatusCode FCCBoundsMonitor::setFaultMode(bool fault_active) {
    fault_mode_active_ = fault_active;
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, 
               "FCC bounds monitor fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    return StatusCode::OK;
}

StatusCode FCCBoundsMonitor::recordControlLoopTime(double execution_time_ms) {
    return recordMeasurement("controlLoop", execution_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode FCCBoundsMonitor::recordSensorToActuatorLatency(double latency_ms) {
    return recordMeasurement("sensorToActuator", latency_ms, MetricUnit::MILLISECONDS);
}

StatusCode FCCBoundsMonitor::recordCPUUtilization(double utilization_percent) {
    return recordMeasurement("cpuUtilization", utilization_percent, MetricUnit::PERCENTAGE);
}

StatusCode FCCBoundsMonitor::recordTrackingAccuracy(const std::string& parameter, double error_value) {
    return recordMeasurement(parameter + "Tracking", error_value, 
                           parameter == "altitude" ? MetricUnit::FEET : MetricUnit::DEGREES);
}

//---------------------------------------------------------------------
// FEPBoundsMonitor Implementation
//---------------------------------------------------------------------

FEPBoundsMonitor::FEPBoundsMonitor() 
    : SubsystemBoundsMonitor("FlightEnvelopeProtection") {
}

StatusCode FEPBoundsMonitor::initialize() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Initializing FEP Performance Bounds Monitor");
    
    bounds_.clear();
    operation_stats_.clear();
    
    setupFEPBounds();
    
    return StatusCode::OK;
}

void FEPBoundsMonitor::setupFEPBounds() {
    // FEP intervention timing bound (200ms maximum)
    PerformanceBound intervention_bound;
    intervention_bound.id = "FEP-BOUND-001";
    intervention_bound.description = "FEP envelope protection intervention time";
    intervention_bound.subsystem = subsystem_name_;
    intervention_bound.operation = "interventionTime";
    intervention_bound.type = BoundType::HARD_REAL_TIME;
    intervention_bound.limit = 200.0;
    intervention_bound.unit = MetricUnit::MILLISECONDS;
    intervention_bound.severity = ViolationSeverity::CRITICAL;
    intervention_bound.enabled = true;
    intervention_bound.requirement_id = "FEP-REQ-001";
    intervention_bound.dal_level = "DAL-A";
    intervention_bound.degraded_limit = 300.0;
    intervention_bound.recovery_time_limit = 500.0;
    bounds_["interventionTime"] = intervention_bound;
    
    // AoA accuracy bound (±0.5°)
    PerformanceBound aoa_accuracy_bound;
    aoa_accuracy_bound.id = "FEP-BOUND-002";
    aoa_accuracy_bound.description = "FEP AoA control accuracy";
    aoa_accuracy_bound.subsystem = subsystem_name_;
    aoa_accuracy_bound.operation = "aoaAccuracy";
    aoa_accuracy_bound.type = BoundType::ACCURACY;
    aoa_accuracy_bound.limit = 0.5;
    aoa_accuracy_bound.unit = MetricUnit::DEGREES;
    aoa_accuracy_bound.severity = ViolationSeverity::MAJOR;
    aoa_accuracy_bound.enabled = true;
    aoa_accuracy_bound.requirement_id = "FEP-REQ-002";
    aoa_accuracy_bound.dal_level = "DAL-A";
    aoa_accuracy_bound.degraded_limit = 1.0;
    aoa_accuracy_bound.recovery_time_limit = 2000.0;
    bounds_["aoaAccuracy"] = aoa_accuracy_bound;
    
    // Override latency bound
    PerformanceBound override_bound;
    override_bound.id = "FEP-BOUND-003";
    override_bound.description = "FEP autopilot override latency";
    override_bound.subsystem = subsystem_name_;
    override_bound.operation = "overrideLatency";
    override_bound.type = BoundType::HARD_REAL_TIME;
    override_bound.limit = 50.0;
    override_bound.unit = MetricUnit::MILLISECONDS;
    override_bound.severity = ViolationSeverity::CRITICAL;
    override_bound.enabled = true;
    override_bound.requirement_id = "FEP-REQ-003";
    override_bound.dal_level = "DAL-A";
    override_bound.degraded_limit = 75.0;
    override_bound.recovery_time_limit = 200.0;
    bounds_["overrideLatency"] = override_bound;
}

StatusCode FEPBoundsMonitor::addBound(const PerformanceBound& bound) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    bounds_[bound.operation] = bound;
    return StatusCode::OK;
}

StatusCode FEPBoundsMonitor::recordMeasurement(const std::string& operation, 
                                              double value, 
                                              MetricUnit unit,
                                              const std::string& context) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    auto it = operation_stats_.find(operation);
    if (it == operation_stats_.end()) {
        it = operation_stats_.emplace(operation, MetricsStatistics(1000)).first;
    }
    it->second.addSample(value);

    return StatusCode::OK;
}

std::vector<BoundsViolation> FEPBoundsMonitor::checkBounds() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    std::vector<BoundsViolation> violations;
    
    for (const auto& [operation, bound] : bounds_) {
        if (!bound.enabled) continue;
        
        auto stats_it = operation_stats_.find(operation);
        if (stats_it == operation_stats_.end() || stats_it->second.getSampleCount() == 0) continue;
        
        const MetricsStatistics& stats = stats_it->second;
        double current_limit = fault_mode_active_ ? bound.degraded_limit : bound.limit;
        double measured_value = stats.getMaximum();
        
        if (measured_value > current_limit) {
            BoundsViolation violation;
            violation.bound_id = bound.id;
            violation.subsystem = bound.subsystem;
            violation.operation = bound.operation;
            violation.timestamp = std::chrono::steady_clock::now();
            violation.measured_value = measured_value;
            violation.bound_limit = current_limit;
            violation.severity = bound.severity;
            violation.context = "FEP performance violation";
            violation.under_fault_conditions = fault_mode_active_;
            violation.recovery_time = 0.0;
            
            violations.push_back(violation);
        }
    }
    
    return violations;
}

StatusCode FEPBoundsMonitor::setFaultMode(bool fault_active) {
    fault_mode_active_ = fault_active;
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, 
               "FEP bounds monitor fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    return StatusCode::OK;
}

StatusCode FEPBoundsMonitor::recordInterventionTime(double intervention_time_ms) {
    return recordMeasurement("interventionTime", intervention_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode FEPBoundsMonitor::recordAoAAccuracy(double aoa_error_degrees) {
    return recordMeasurement("aoaAccuracy", std::abs(aoa_error_degrees), MetricUnit::DEGREES);
}

StatusCode FEPBoundsMonitor::recordOverrideLatency(double override_latency_ms) {
    return recordMeasurement("overrideLatency", override_latency_ms, MetricUnit::MILLISECONDS);
}

//---------------------------------------------------------------------
// SensorInterfaceBoundsMonitor Implementation
//---------------------------------------------------------------------

SensorInterfaceBoundsMonitor::SensorInterfaceBoundsMonitor() 
    : SubsystemBoundsMonitor("SensorInterface") {
}

StatusCode SensorInterfaceBoundsMonitor::initialize() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, "Initializing Sensor Interface Performance Bounds Monitor");
    
    bounds_.clear();
    operation_stats_.clear();
    
    setupSensorBounds();
    
    return StatusCode::OK;
}

void SensorInterfaceBoundsMonitor::setupSensorBounds() {
    // Sensor update rate bound (≥40 Hz)
    PerformanceBound update_rate_bound;
    update_rate_bound.id = "SENS-BOUND-001";
    update_rate_bound.description = "Sensor data update rate";
    update_rate_bound.subsystem = subsystem_name_;
    update_rate_bound.operation = "updateRate";
    update_rate_bound.type = BoundType::THROUGHPUT;
    update_rate_bound.limit = 40.0;
    update_rate_bound.unit = MetricUnit::HERTZ;
    update_rate_bound.severity = ViolationSeverity::CRITICAL;
    update_rate_bound.enabled = true;
    update_rate_bound.requirement_id = "SENS-REQ-001";
    update_rate_bound.dal_level = "DAL-A";
    update_rate_bound.degraded_limit = 30.0;
    update_rate_bound.recovery_time_limit = 1000.0;
    bounds_["updateRate"] = update_rate_bound;
    
    // Pipeline latency bound (50ms maximum)
    PerformanceBound pipeline_latency_bound;
    pipeline_latency_bound.id = "SENS-BOUND-002";
    pipeline_latency_bound.description = "End-to-end sensor pipeline latency";
    pipeline_latency_bound.subsystem = subsystem_name_;
    pipeline_latency_bound.operation = "pipelineLatency";
    pipeline_latency_bound.type = BoundType::HARD_REAL_TIME;
    pipeline_latency_bound.limit = 50.0;
    pipeline_latency_bound.unit = MetricUnit::MILLISECONDS;
    pipeline_latency_bound.severity = ViolationSeverity::CRITICAL;
    pipeline_latency_bound.enabled = true;
    pipeline_latency_bound.requirement_id = "SENS-REQ-002";
    pipeline_latency_bound.dal_level = "DAL-A";
    pipeline_latency_bound.degraded_limit = 75.0;
    pipeline_latency_bound.recovery_time_limit = 200.0;
    bounds_["pipelineLatency"] = pipeline_latency_bound;
    
    // Fault detection time bound (200ms maximum)
    PerformanceBound fault_detection_bound;
    fault_detection_bound.id = "SENS-BOUND-003";
    fault_detection_bound.description = "Invalid sensor data detection time";
    fault_detection_bound.subsystem = subsystem_name_;
    fault_detection_bound.operation = "faultDetectionTime";
    fault_detection_bound.type = BoundType::HARD_REAL_TIME;
    fault_detection_bound.limit = 200.0;
    fault_detection_bound.unit = MetricUnit::MILLISECONDS;
    fault_detection_bound.severity = ViolationSeverity::MAJOR;
    fault_detection_bound.enabled = true;
    fault_detection_bound.requirement_id = "SENS-REQ-003";
    fault_detection_bound.dal_level = "DAL-A";
    fault_detection_bound.degraded_limit = 300.0;
    fault_detection_bound.recovery_time_limit = 500.0;
    bounds_["faultDetectionTime"] = fault_detection_bound;
}

StatusCode SensorInterfaceBoundsMonitor::addBound(const PerformanceBound& bound) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    bounds_[bound.operation] = bound;
    return StatusCode::OK;
}

StatusCode SensorInterfaceBoundsMonitor::recordMeasurement(const std::string& operation, 
                                                          double value, 
                                                          MetricUnit unit,
                                                          const std::string& context) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);

    auto it = operation_stats_.find(operation);
    if (it == operation_stats_.end()) {
        it = operation_stats_.emplace(operation, MetricsStatistics(1000)).first;
    }
    it->second.addSample(value);

    return StatusCode::OK;
}

std::vector<BoundsViolation> SensorInterfaceBoundsMonitor::checkBounds() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    std::vector<BoundsViolation> violations;
    
    for (const auto& [operation, bound] : bounds_) {
        if (!bound.enabled) continue;
        
        auto stats_it = operation_stats_.find(operation);
        if (stats_it == operation_stats_.end() || stats_it->second.getSampleCount() == 0) continue;
        
        const MetricsStatistics& stats = stats_it->second;
        double current_limit = fault_mode_active_ ? bound.degraded_limit : bound.limit;
        bool violation_detected = false;
        double measured_value = 0.0;
        
        if (bound.type == BoundType::THROUGHPUT) {
            measured_value = stats.getMinimum(); // For throughput, check minimum rate
            violation_detected = measured_value < current_limit;
        } else {
            measured_value = stats.getMaximum();
            violation_detected = measured_value > current_limit;
        }
        
        if (violation_detected) {
            BoundsViolation violation;
            violation.bound_id = bound.id;
            violation.subsystem = bound.subsystem;
            violation.operation = bound.operation;
            violation.timestamp = std::chrono::steady_clock::now();
            violation.measured_value = measured_value;
            violation.bound_limit = current_limit;
            violation.severity = bound.severity;
            violation.context = "Sensor interface performance violation";
            violation.under_fault_conditions = fault_mode_active_;
            violation.recovery_time = 0.0;
            
            violations.push_back(violation);
        }
    }
    
    return violations;
}

StatusCode SensorInterfaceBoundsMonitor::setFaultMode(bool fault_active) {
    fault_mode_active_ = fault_active;
    AP_LOG_INFO(Subsystem::SENSOR_INTERFACE, 
               "Sensor interface bounds monitor fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    return StatusCode::OK;
}

StatusCode SensorInterfaceBoundsMonitor::recordSensorUpdateRate(const std::string& sensor_type, double rate_hz) {
    return recordMeasurement("updateRate", rate_hz, MetricUnit::HERTZ, sensor_type);
}

StatusCode SensorInterfaceBoundsMonitor::recordPipelineLatency(double latency_ms) {
    return recordMeasurement("pipelineLatency", latency_ms, MetricUnit::MILLISECONDS);
}

StatusCode SensorInterfaceBoundsMonitor::recordFaultDetectionTime(double detection_time_ms) {
    return recordMeasurement("faultDetectionTime", detection_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode SensorInterfaceBoundsMonitor::recordDataAccuracy(const std::string& sensor_type, double accuracy_error) {
    return recordMeasurement(sensor_type + "Accuracy", accuracy_error, MetricUnit::PERCENTAGE, sensor_type);
}

//---------------------------------------------------------------------
// StallProtectionBoundsMonitor Implementation
//---------------------------------------------------------------------

StallProtectionBoundsMonitor::StallProtectionBoundsMonitor() 
    : SubsystemBoundsMonitor("StallProtection") {
}

StatusCode StallProtectionBoundsMonitor::initialize() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    AP_LOG_INFO(Subsystem::STALL_PROTECTION, "Initializing Stall Protection Performance Bounds Monitor");
    
    bounds_.clear();
    operation_stats_.clear();
    
    setupStallProtectionBounds();
    
    return StatusCode::OK;
}

void StallProtectionBoundsMonitor::setupStallProtectionBounds() {
    // Stick pusher activation time bound (1s maximum)
    PerformanceBound pusher_time_bound;
    pusher_time_bound.id = "SPS-BOUND-001";
    pusher_time_bound.description = "Stick pusher activation time";
    pusher_time_bound.subsystem = subsystem_name_;
    pusher_time_bound.operation = "pusherActivationTime";
    pusher_time_bound.type = BoundType::HARD_REAL_TIME;
    pusher_time_bound.limit = 1000.0;
    pusher_time_bound.unit = MetricUnit::MILLISECONDS;
    pusher_time_bound.severity = ViolationSeverity::CRITICAL;
    pusher_time_bound.enabled = true;
    pusher_time_bound.requirement_id = "SPS-REQ-001";
    pusher_time_bound.dal_level = "DAL-A";
    pusher_time_bound.degraded_limit = 1500.0;
    pusher_time_bound.recovery_time_limit = 2000.0;
    bounds_["pusherActivationTime"] = pusher_time_bound;
    
    // Stick shaker activation time
    PerformanceBound shaker_time_bound;
    shaker_time_bound.id = "SPS-BOUND-002";
    shaker_time_bound.description = "Stick shaker activation time";
    shaker_time_bound.subsystem = subsystem_name_;
    shaker_time_bound.operation = "shakerActivationTime";
    shaker_time_bound.type = BoundType::HARD_REAL_TIME;
    shaker_time_bound.limit = 500.0;
    shaker_time_bound.unit = MetricUnit::MILLISECONDS;
    shaker_time_bound.severity = ViolationSeverity::MAJOR;
    shaker_time_bound.enabled = true;
    shaker_time_bound.requirement_id = "SPS-REQ-002";
    shaker_time_bound.dal_level = "DAL-A";
    shaker_time_bound.degraded_limit = 750.0;
    shaker_time_bound.recovery_time_limit = 1000.0;
    bounds_["shakerActivationTime"] = shaker_time_bound;
    
    // Speed margin bound (≥5 knots)
    PerformanceBound speed_margin_bound;
    speed_margin_bound.id = "SPS-BOUND-003";
    speed_margin_bound.description = "Stall warning speed margin";
    speed_margin_bound.subsystem = subsystem_name_;
    speed_margin_bound.operation = "speedMargin";
    speed_margin_bound.type = BoundType::ACCURACY;
    speed_margin_bound.limit = 5.0;
    speed_margin_bound.unit = MetricUnit::COUNT; // knots
    speed_margin_bound.severity = ViolationSeverity::MAJOR;
    speed_margin_bound.enabled = true;
    speed_margin_bound.requirement_id = "SPS-REQ-003";
    speed_margin_bound.dal_level = "DAL-A";
    speed_margin_bound.degraded_limit = 3.0;
    speed_margin_bound.recovery_time_limit = 3000.0;
    bounds_["speedMargin"] = speed_margin_bound;
}

StatusCode StallProtectionBoundsMonitor::addBound(const PerformanceBound& bound) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    bounds_[bound.operation] = bound;
    return StatusCode::OK;
}

StatusCode StallProtectionBoundsMonitor::recordMeasurement(const std::string& operation,
                                                          double value,
                                                          MetricUnit unit,
                                                          const std::string& context) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);

    auto it = operation_stats_.find(operation);
    if (it == operation_stats_.end()) {
        it = operation_stats_.emplace(operation, MetricsStatistics(1000)).first;
    }
    it->second.addSample(value);

    return StatusCode::OK;
}

std::vector<BoundsViolation> StallProtectionBoundsMonitor::checkBounds() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    std::vector<BoundsViolation> violations;
    
    for (const auto& [operation, bound] : bounds_) {
        if (!bound.enabled) continue;
        
        auto stats_it = operation_stats_.find(operation);
        if (stats_it == operation_stats_.end() || stats_it->second.getSampleCount() == 0) continue;
        
        const MetricsStatistics& stats = stats_it->second;
        double current_limit = fault_mode_active_ ? bound.degraded_limit : bound.limit;
        bool violation_detected = false;
        double measured_value = 0.0;
        
        if (operation == "speedMargin") {
            measured_value = stats.getMinimum(); // For margins, check minimum
            violation_detected = measured_value < current_limit;
        } else {
            measured_value = stats.getMaximum();
            violation_detected = measured_value > current_limit;
        }
        
        if (violation_detected) {
            BoundsViolation violation;
            violation.bound_id = bound.id;
            violation.subsystem = bound.subsystem;
            violation.operation = bound.operation;
            violation.timestamp = std::chrono::steady_clock::now();
            violation.measured_value = measured_value;
            violation.bound_limit = current_limit;
            violation.severity = bound.severity;
            violation.context = "Stall protection performance violation";
            violation.under_fault_conditions = fault_mode_active_;
            violation.recovery_time = 0.0;
            
            violations.push_back(violation);
        }
    }
    
    return violations;
}

StatusCode StallProtectionBoundsMonitor::setFaultMode(bool fault_active) {
    fault_mode_active_ = fault_active;
    AP_LOG_INFO(Subsystem::STALL_PROTECTION, 
               "Stall protection bounds monitor fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    return StatusCode::OK;
}

StatusCode StallProtectionBoundsMonitor::recordShakerActivationTime(double activation_time_ms) {
    return recordMeasurement("shakerActivationTime", activation_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode StallProtectionBoundsMonitor::recordPusherActivationTime(double activation_time_ms) {
    return recordMeasurement("pusherActivationTime", activation_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode StallProtectionBoundsMonitor::recordSpeedMargin(double margin_knots) {
    return recordMeasurement("speedMargin", margin_knots, MetricUnit::COUNT);
}

StatusCode StallProtectionBoundsMonitor::recordAoAMargin(double margin_degrees) {
    return recordMeasurement("aoaMargin", margin_degrees, MetricUnit::DEGREES);
}

//---------------------------------------------------------------------
// AutopilotFlightDirectorBoundsMonitor Implementation
//---------------------------------------------------------------------

AutopilotFlightDirectorBoundsMonitor::AutopilotFlightDirectorBoundsMonitor() 
    : SubsystemBoundsMonitor("AutopilotFlightDirector") {
}

StatusCode AutopilotFlightDirectorBoundsMonitor::initialize() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    
    AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR, "Initializing AFD Performance Bounds Monitor");
    
    bounds_.clear();
    operation_stats_.clear();
    
    setupAFDBounds();
    
    return StatusCode::OK;
}

void AutopilotFlightDirectorBoundsMonitor::setupAFDBounds() {
    // Mode transition time bound (1s maximum)
    PerformanceBound mode_transition_bound;
    mode_transition_bound.id = "AFD-BOUND-001";
    mode_transition_bound.description = "Autopilot mode transition time";
    mode_transition_bound.subsystem = subsystem_name_;
    mode_transition_bound.operation = "modeTransitionTime";
    mode_transition_bound.type = BoundType::SOFT_REAL_TIME;
    mode_transition_bound.limit = 1000.0;
    mode_transition_bound.unit = MetricUnit::MILLISECONDS;
    mode_transition_bound.severity = ViolationSeverity::MAJOR;
    mode_transition_bound.enabled = true;
    mode_transition_bound.requirement_id = "AFD-REQ-001";
    mode_transition_bound.dal_level = "DAL-B";
    mode_transition_bound.degraded_limit = 1500.0;
    mode_transition_bound.recovery_time_limit = 2000.0;
    bounds_["modeTransitionTime"] = mode_transition_bound;
    
    // Pilot override response bound (100ms maximum)
    PerformanceBound pilot_override_bound;
    pilot_override_bound.id = "AFD-BOUND-002";
    pilot_override_bound.description = "Pilot override recognition time";
    pilot_override_bound.subsystem = subsystem_name_;
    pilot_override_bound.operation = "pilotOverrideResponse";
    pilot_override_bound.type = BoundType::HARD_REAL_TIME;
    pilot_override_bound.limit = 100.0;
    pilot_override_bound.unit = MetricUnit::MILLISECONDS;
    pilot_override_bound.severity = ViolationSeverity::CRITICAL;
    pilot_override_bound.enabled = true;
    pilot_override_bound.requirement_id = "AFD-REQ-002";
    pilot_override_bound.dal_level = "DAL-A";
    pilot_override_bound.degraded_limit = 150.0;
    pilot_override_bound.recovery_time_limit = 500.0;
    bounds_["pilotOverrideResponse"] = pilot_override_bound;
    
    // Annunciation update bound (0.5s maximum)
    PerformanceBound annunciation_bound;
    annunciation_bound.id = "AFD-BOUND-003";
    annunciation_bound.description = "Mode annunciation update time";
    annunciation_bound.subsystem = subsystem_name_;
    annunciation_bound.operation = "annunciationUpdate";
    annunciation_bound.type = BoundType::SOFT_REAL_TIME;
    annunciation_bound.limit = 500.0;
    annunciation_bound.unit = MetricUnit::MILLISECONDS;
    annunciation_bound.severity = ViolationSeverity::MINOR;
    annunciation_bound.enabled = true;
    annunciation_bound.requirement_id = "AFD-REQ-003";
    annunciation_bound.dal_level = "DAL-B";
    annunciation_bound.degraded_limit = 750.0;
    annunciation_bound.recovery_time_limit = 1000.0;
    bounds_["annunciationUpdate"] = annunciation_bound;
}

StatusCode AutopilotFlightDirectorBoundsMonitor::addBound(const PerformanceBound& bound) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    bounds_[bound.operation] = bound;
    return StatusCode::OK;
}

StatusCode AutopilotFlightDirectorBoundsMonitor::recordMeasurement(const std::string& operation,
                                                                  double value,
                                                                  MetricUnit unit,
                                                                  const std::string& context) {
    std::lock_guard<std::mutex> lock(bounds_mutex_);

    auto it = operation_stats_.find(operation);
    if (it == operation_stats_.end()) {
        it = operation_stats_.emplace(operation, MetricsStatistics(1000)).first;
    }
    it->second.addSample(value);

    return StatusCode::OK;
}

std::vector<BoundsViolation> AutopilotFlightDirectorBoundsMonitor::checkBounds() {
    std::lock_guard<std::mutex> lock(bounds_mutex_);
    std::vector<BoundsViolation> violations;
    
    for (const auto& [operation, bound] : bounds_) {
        if (!bound.enabled) continue;
        
        auto stats_it = operation_stats_.find(operation);
        if (stats_it == operation_stats_.end() || stats_it->second.getSampleCount() == 0) continue;
        
        const MetricsStatistics& stats = stats_it->second;
        double current_limit = fault_mode_active_ ? bound.degraded_limit : bound.limit;
        double measured_value = stats.getMaximum();
        
        if (measured_value > current_limit) {
            BoundsViolation violation;
            violation.bound_id = bound.id;
            violation.subsystem = bound.subsystem;
            violation.operation = bound.operation;
            violation.timestamp = std::chrono::steady_clock::now();
            violation.measured_value = measured_value;
            violation.bound_limit = current_limit;
            violation.severity = bound.severity;
            violation.context = "AFD performance violation";
            violation.under_fault_conditions = fault_mode_active_;
            violation.recovery_time = 0.0;
            
            violations.push_back(violation);
        }
    }
    
    return violations;
}

StatusCode AutopilotFlightDirectorBoundsMonitor::setFaultMode(bool fault_active) {
    fault_mode_active_ = fault_active;
    AP_LOG_INFO(Subsystem::AUTOPILOT_DIRECTOR, 
               "AFD bounds monitor fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    return StatusCode::OK;
}

StatusCode AutopilotFlightDirectorBoundsMonitor::recordModeTransitionTime(const std::string& from_mode, 
                                                                        const std::string& to_mode, 
                                                                        double transition_time_ms) {
    return recordMeasurement("modeTransitionTime", transition_time_ms, MetricUnit::MILLISECONDS, 
                           from_mode + " -> " + to_mode);
}

StatusCode AutopilotFlightDirectorBoundsMonitor::recordPilotOverrideResponse(double response_time_ms) {
    return recordMeasurement("pilotOverrideResponse", response_time_ms, MetricUnit::MILLISECONDS);
}

StatusCode AutopilotFlightDirectorBoundsMonitor::recordAnnunciationUpdate(double update_time_ms) {
    return recordMeasurement("annunciationUpdate", update_time_ms, MetricUnit::MILLISECONDS);
}

//---------------------------------------------------------------------
// PerformanceBoundsVerificationManager Implementation
//---------------------------------------------------------------------

PerformanceBoundsVerificationManager& PerformanceBoundsVerificationManager::getInstance() {
    static PerformanceBoundsVerificationManager instance;
    return instance;
}

PerformanceBoundsVerificationManager::PerformanceBoundsVerificationManager()
    : performance_monitor_(nullptr) {
}

StatusCode PerformanceBoundsVerificationManager::initialize() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (initialized_) {
        return StatusCode::OK;
    }
    
    AP_LOG_INFO(Subsystem::GENERAL, "Initializing Performance Bounds Verification Manager");
    
    // Clear existing data
    subsystem_monitors_.clear();
    violation_history_.clear();
    total_measurements_ = 0;
    total_violations_ = 0;
    
    // Create subsystem monitors
    auto fcc_monitor = std::make_unique<FCCBoundsMonitor>();
    fcc_monitor->initialize();
    subsystem_monitors_["FlightControlComputer"] = std::move(fcc_monitor);
    
    auto fep_monitor = std::make_unique<FEPBoundsMonitor>();
    fep_monitor->initialize();
    subsystem_monitors_["FlightEnvelopeProtection"] = std::move(fep_monitor);
    
    auto sensor_monitor = std::make_unique<SensorInterfaceBoundsMonitor>();
    sensor_monitor->initialize();
    subsystem_monitors_["SensorInterface"] = std::move(sensor_monitor);
    
    auto stall_monitor = std::make_unique<StallProtectionBoundsMonitor>();
    stall_monitor->initialize();
    subsystem_monitors_["StallProtection"] = std::move(stall_monitor);
    
    auto afd_monitor = std::make_unique<AutopilotFlightDirectorBoundsMonitor>();
    afd_monitor->initialize();
    subsystem_monitors_["AutopilotFlightDirector"] = std::move(afd_monitor);
    
    // Get reference to performance monitor
    performance_monitor_ = &PerformanceMetricsManager::getInstance().getMonitor();
    
    initialized_ = true;
    
    AP_LOG_INFO(Subsystem::GENERAL, "Performance Bounds Verification Manager initialized with " + 
               std::to_string(subsystem_monitors_.size()) + " subsystem monitors");
    
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::shutdown() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    AP_LOG_INFO(Subsystem::GENERAL, "Shutting down Performance Bounds Verification Manager");
    
    subsystem_monitors_.clear();
    real_time_monitoring_enabled_ = false;
    initialized_ = false;
    
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::registerSubsystemMonitor(std::unique_ptr<SubsystemBoundsMonitor> monitor) {
    if (!monitor) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    std::string subsystem_name = monitor->getSubsystemName();
    subsystem_monitors_[subsystem_name] = std::move(monitor);
    
    AP_LOG_INFO(Subsystem::GENERAL, "Registered bounds monitor for subsystem: " + subsystem_name);
    
    return StatusCode::OK;
}

SubsystemBoundsMonitor* PerformanceBoundsVerificationManager::getSubsystemMonitor(const std::string& subsystem) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    auto it = subsystem_monitors_.find(subsystem);
    if (it != subsystem_monitors_.end()) {
        return it->second.get();
    }
    
    return nullptr;
}

StatusCode PerformanceBoundsVerificationManager::performSystemWideCheck() {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    
    std::vector<BoundsViolation> all_violations;
    
    // Check all subsystem monitors
    for (const auto& [subsystem_name, monitor] : subsystem_monitors_) {
        auto violations = monitor->checkBounds();
        all_violations.insert(all_violations.end(), violations.begin(), violations.end());
    }
    
    // Process violations
    {
        std::lock_guard<std::mutex> violation_lock(violation_history_mutex_);
        for (const auto& violation : all_violations) {
            violation_history_.push_back(violation);
            total_violations_++;
            processViolation(violation);
        }
    }
    
    return all_violations.empty() ? StatusCode::OK : StatusCode::ERROR_TIMING_VIOLATION;
}

std::vector<BoundsViolation> PerformanceBoundsVerificationManager::getAllViolations() const {
    std::lock_guard<std::mutex> lock(violation_history_mutex_);
    return violation_history_;
}

StatusCode PerformanceBoundsVerificationManager::clearViolationHistory() {
    std::lock_guard<std::mutex> lock(violation_history_mutex_);
    violation_history_.clear();
    total_violations_ = 0;
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::setSystemFaultMode(bool fault_active) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    for (const auto& [subsystem_name, monitor] : subsystem_monitors_) {
        monitor->setFaultMode(fault_active);
    }
    
    AP_LOG_INFO(Subsystem::GENERAL, 
               "System-wide fault mode: " + std::string(fault_active ? "ACTIVE" : "INACTIVE"));
    
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::setSubsystemFaultMode(const std::string& subsystem, bool fault_active) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    
    auto it = subsystem_monitors_.find(subsystem);
    if (it != subsystem_monitors_.end()) {
        it->second->setFaultMode(fault_active);
        return StatusCode::OK;
    }
    
    return StatusCode::ERROR_INVALID_PARAMETER;
}

void PerformanceBoundsVerificationManager::processViolation(const BoundsViolation& violation) {
    // Log the violation
    std::string log_message = "PERFORMANCE BOUNDS VIOLATION: " + violation.toString();
    
    switch (violation.severity) {
        case ViolationSeverity::MINOR:
            AP_LOG_INFO(Subsystem::GENERAL, log_message);
            break;
        case ViolationSeverity::MAJOR:
            AP_WARNING(ErrorCode::TIMING_CONSTRAINT_VIOLATED, Subsystem::GENERAL, 
                      ErrorCategory::TIMING, log_message);
            break;
        case ViolationSeverity::CRITICAL:
            AP_ERROR(ErrorCode::TIMING_CONSTRAINT_VIOLATED, Subsystem::GENERAL, 
                    ErrorCategory::TIMING, log_message);
            break;
        case ViolationSeverity::CATASTROPHIC:
            AP_CRITICAL(ErrorCode::TIMING_CONSTRAINT_VIOLATED, Subsystem::GENERAL, 
                       ErrorCategory::TIMING, log_message);
            break;
    }
    
    // Call violation callback if registered
    if (violation_callback_) {
        violation_callback_(violation);
    }
    
    // Update performance monitor if available
    if (performance_monitor_) {
        performance_monitor_->recordMetric(
            MetricType::COMPLIANCE_STATUS,
            0.0, // Non-compliant
            MetricUnit::BOOLEAN,
            violation.subsystem,
            violation.operation
        );
    }
}

StatusCode PerformanceBoundsVerificationManager::generateBoundsComplianceReport(const std::string& file_path) const {
    std::ofstream report(file_path);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::GENERAL, "Failed to create bounds compliance report: " + file_path);
        return StatusCode::ERROR_GENERAL;
    }
    
    report << "======================================================\n";
    report << "       PERFORMANCE BOUNDS COMPLIANCE REPORT          \n";
    report << "======================================================\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    auto stats = getSystemStats();
    
    report << "SYSTEM OVERVIEW:\n";
    report << "----------------\n";
    report << "Total Measurements: " << stats.total_measurements << "\n";
    report << "Total Violations: " << stats.total_violations << "\n";
    report << "Critical Violations: " << stats.critical_violations << "\n";
    report << "System Availability: " << std::fixed << std::setprecision(2) 
           << stats.system_availability_percent << "%\n\n";
    
    report << "VIOLATIONS BY SUBSYSTEM:\n";
    report << "------------------------\n";
    for (const auto& [subsystem, count] : stats.violations_by_subsystem) {
        report << "  " << subsystem << ": " << count << "\n";
    }
    report << "\n";
    
    report << "VIOLATIONS BY SEVERITY:\n";
    report << "-----------------------\n";
    for (const auto& [severity, count] : stats.violations_by_severity) {
        report << "  ";
        switch (severity) {
            case ViolationSeverity::MINOR: report << "MINOR"; break;
            case ViolationSeverity::MAJOR: report << "MAJOR"; break;
            case ViolationSeverity::CRITICAL: report << "CRITICAL"; break;
            case ViolationSeverity::CATASTROPHIC: report << "CATASTROPHIC"; break;
        }
        report << ": " << count << "\n";
    }
    report << "\n";
    
    // Detailed violation history
    std::lock_guard<std::mutex> lock(violation_history_mutex_);
    if (!violation_history_.empty()) {
        report << "RECENT VIOLATIONS:\n";
        report << "------------------\n";
        
        // Show last 20 violations
        size_t start_idx = violation_history_.size() > 20 ? violation_history_.size() - 20 : 0;
        for (size_t i = start_idx; i < violation_history_.size(); ++i) {
            report << violation_history_[i].toString() << "\n";
        }
    }
    
    report << "\n======================================================\n";
    
    report.close();
    
    AP_LOG_INFO(Subsystem::GENERAL, "Bounds compliance report generated: " + file_path);
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::exportViolationsToCSV(
    const std::string& file_path) const {
    std::ofstream output(file_path);
    if (!output.is_open()) {
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed to create bounds violations CSV: " + file_path);
        return StatusCode::ERROR_GENERAL;
    }

    const auto quote = [](const std::string& value) {
        std::string escaped;
        escaped.reserve(value.size() + 2);
        escaped.push_back('"');
        for (const char character : value) {
            if (character == '"') {
                escaped.push_back('"');
            }
            escaped.push_back(character);
        }
        escaped.push_back('"');
        return escaped;
    };

    const auto severityName = [](ViolationSeverity severity) {
        switch (severity) {
            case ViolationSeverity::MINOR: return "MINOR";
            case ViolationSeverity::MAJOR: return "MAJOR";
            case ViolationSeverity::CRITICAL: return "CRITICAL";
            case ViolationSeverity::CATASTROPHIC: return "CATASTROPHIC";
        }
        return "UNKNOWN";
    };

    output << "timestamp_ns,bound_id,subsystem,operation,measured_value,bound_limit,"
              "severity,context,under_fault_conditions,recovery_time\n";

    std::lock_guard<std::mutex> lock(violation_history_mutex_);
    for (const auto& violation : violation_history_) {
        const auto timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            violation.timestamp.time_since_epoch()).count();
        output << timestamp_ns << ','
               << quote(violation.bound_id) << ','
               << quote(violation.subsystem) << ','
               << quote(violation.operation) << ','
               << violation.measured_value << ','
               << violation.bound_limit << ','
               << severityName(violation.severity) << ','
               << quote(violation.context) << ','
               << (violation.under_fault_conditions ? "true" : "false") << ','
               << violation.recovery_time << '\n';
    }

    if (!output.good()) {
        AP_LOG_ERROR(Subsystem::GENERAL,
                     "Failed while writing bounds violations CSV: " + file_path);
        return StatusCode::ERROR_GENERAL;
    }

    return StatusCode::OK;
}

PerformanceBoundsVerificationManager::SystemPerformanceStats 
PerformanceBoundsVerificationManager::getSystemStats() const {
    std::lock_guard<std::mutex> stats_lock(stats_mutex_);
    std::lock_guard<std::mutex> violation_lock(violation_history_mutex_);
    
    SystemPerformanceStats stats;
    stats.total_measurements = total_measurements_;
    stats.total_violations = total_violations_;
    stats.critical_violations = 0;
    
    // Count violations by subsystem and severity
    for (const auto& violation : violation_history_) {
        stats.violations_by_subsystem[violation.subsystem]++;
        stats.violations_by_severity[violation.severity]++;
        
        if (violation.severity == ViolationSeverity::CRITICAL || 
            violation.severity == ViolationSeverity::CATASTROPHIC) {
            stats.critical_violations++;
            stats.last_critical_violation = violation.timestamp;
        }
    }
    
    // Calculate availability
    if (stats.total_measurements > 0) {
        stats.system_availability_percent = 100.0 * (1.0 - (double)stats.total_violations / stats.total_measurements);
    } else {
        stats.system_availability_percent = 100.0;
    }
    
    // Calculate MTBV (Mean Time Between Violations)
    if (stats.total_violations > 1 && !violation_history_.empty()) {
        auto duration = violation_history_.back().timestamp - violation_history_.front().timestamp;
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
        stats.mean_time_between_violations = (double)duration_ms / (stats.total_violations - 1);
    } else {
        stats.mean_time_between_violations = 0.0;
    }
    
    return stats;
}

StatusCode PerformanceBoundsVerificationManager::enableRealTimeMonitoring(bool enable) {
    real_time_monitoring_enabled_ = enable;
    AP_LOG_INFO(Subsystem::GENERAL, 
               "Real-time bounds monitoring: " + std::string(enable ? "ENABLED" : "DISABLED"));
    return StatusCode::OK;
}

StatusCode PerformanceBoundsVerificationManager::setViolationCallback(std::function<void(const BoundsViolation&)> callback) {
    violation_callback_ = callback;
    return StatusCode::OK;
}

//---------------------------------------------------------------------
// BoundsValidationUtilities Implementation
//---------------------------------------------------------------------

bool BoundsValidationUtilities::isWithinStatisticalBound(const std::vector<double>& measurements,
                                                        double bound_limit,
                                                        double confidence_level) {
    if (measurements.empty()) return true;
    
    std::vector<double> sorted_measurements = measurements;
    std::sort(sorted_measurements.begin(), sorted_measurements.end());
    
    size_t index = static_cast<size_t>(sorted_measurements.size() * confidence_level);
    if (index >= sorted_measurements.size()) {
        index = sorted_measurements.size() - 1;
    }
    
    return sorted_measurements[index] <= bound_limit;
}

double BoundsValidationUtilities::calculateTrendSlope(const std::vector<double>& measurements,
                                                     const std::vector<TimePoint>& timestamps) {
    if (measurements.size() != timestamps.size() || measurements.size() < 2) {
        return 0.0;
    }
    
    // Convert timestamps to milliseconds since first timestamp
    std::vector<double> time_values;
    auto first_time = timestamps[0];
    for (const auto& timestamp : timestamps) {
        auto duration = timestamp - first_time;
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
        time_values.push_back(static_cast<double>(ms));
    }
    
    // Calculate linear regression slope
    size_t n = measurements.size();
    double sum_x = std::accumulate(time_values.begin(), time_values.end(), 0.0);
    double sum_y = std::accumulate(measurements.begin(), measurements.end(), 0.0);
    double sum_xy = 0.0;
    double sum_x2 = 0.0;
    
    for (size_t i = 0; i < n; ++i) {
        sum_xy += time_values[i] * measurements[i];
        sum_x2 += time_values[i] * time_values[i];
    }
    
    double denominator = n * sum_x2 - sum_x * sum_x;
    if (std::abs(denominator) < 1e-10) {
        return 0.0; // Avoid division by zero
    }
    
    return (n * sum_xy - sum_x * sum_y) / denominator;
}

double BoundsValidationUtilities::calculateSystemReliability(const std::vector<BoundsViolation>& violations,
                                                           const TimePoint& analysis_start,
                                                           const TimePoint& analysis_end) {
    if (violations.empty()) {
        return 1.0; // 100% reliability
    }
    
    // Count violations within the analysis period
    size_t violations_in_period = 0;
    for (const auto& violation : violations) {
        if (violation.timestamp >= analysis_start && violation.timestamp <= analysis_end) {
            violations_in_period++;
        }
    }
    
    // Simple reliability calculation: R = e^(-λt)
    // where λ is the failure rate and t is the time period
    auto period_duration = analysis_end - analysis_start;
    auto period_hours = std::chrono::duration_cast<std::chrono::hours>(period_duration).count();
    
    if (period_hours <= 0) {
        return 1.0;
    }
    
    double failure_rate = static_cast<double>(violations_in_period) / period_hours;
    return std::exp(-failure_rate * period_hours);
}

bool BoundsValidationUtilities::validateDO178CCompliance(const std::string& subsystem,
                                                        const std::vector<BoundsViolation>& violations) {
    // Count critical and catastrophic violations for this subsystem
    size_t critical_violations = 0;
    
    for (const auto& violation : violations) {
        if (violation.subsystem == subsystem && 
            (violation.severity == ViolationSeverity::CRITICAL || 
             violation.severity == ViolationSeverity::CATASTROPHIC)) {
            critical_violations++;
        }
    }
    
    // For DO-178C DAL A/B compliance, we should have zero critical violations
    return critical_violations == 0;
}

double BoundsValidationUtilities::calculateSafetyMargin(double measured_value,
                                                       double bound_limit,
                                                       bool higher_is_better) {
    if (higher_is_better) {
        return (measured_value - bound_limit) / bound_limit * 100.0;
    } else {
        return (bound_limit - measured_value) / bound_limit * 100.0;
    }
}

} // namespace ap
