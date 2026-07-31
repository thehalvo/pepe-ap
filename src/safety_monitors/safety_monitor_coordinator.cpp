#include "safety_monitor_coordinator.h"
#include <algorithm>
#include <sstream>

namespace ap {

SafetyMonitorCoordinator::SafetyMonitorCoordinator(const SafetyCoordinatorConfig& config)
    : config_(config),
      last_update_time_(std::chrono::steady_clock::now()),
      last_health_report_time_(std::chrono::steady_clock::now()),
      system_start_time_(std::chrono::steady_clock::now()) {
    
    // Initialize health report
    latest_health_report_.overall_status = SystemSafetyStatus::NORMAL;
    latest_health_report_.control_surfaces = {false, 0, 1.0};
    latest_health_report_.actuators = {false, 0, 1.0};
    latest_health_report_.power_supplies = {false, 0, 1.0};
    latest_health_report_.environmental = {false, 0, 1.0};
    latest_health_report_.total_active_alerts = 0;
    latest_health_report_.unacknowledged_alerts = 0;
    latest_health_report_.system_availability = 1.0;
    latest_health_report_.safety_margin = 1.0;
    latest_health_report_.report_timestamp = std::chrono::steady_clock::now();
}

void SafetyMonitorCoordinator::setControlSurfaceMonitor(
    std::shared_ptr<ControlSurfaceFeedbackMonitor> monitor) {
    control_surface_monitor_ = monitor;
}

void SafetyMonitorCoordinator::setActuatorMonitor(
    std::shared_ptr<ActuatorHealthMonitor> monitor) {
    actuator_monitor_ = monitor;
}

void SafetyMonitorCoordinator::setPowerMonitor(
    std::shared_ptr<PowerSupplyFaultMonitor> monitor) {
    power_monitor_ = monitor;
}

void SafetyMonitorCoordinator::setEnvironmentalMonitor(
    std::shared_ptr<EnvironmentalConditionsMonitor> monitor) {
    environmental_monitor_ = monitor;
}

void SafetyMonitorCoordinator::setFlightDataRecorder(
    std::shared_ptr<FlightDataRecorderInterface> fdr) {
    fdr_ = fdr;
}

void SafetyMonitorCoordinator::setMaintenanceComputer(
    std::shared_ptr<MaintenanceComputerInterface> maint) {
    maintenance_computer_ = maint;
}

void SafetyMonitorCoordinator::update([[maybe_unused]] double dt) {
    auto now = std::chrono::steady_clock::now();
    
    // Check all monitors
    checkControlSurfaceMonitor();
    checkActuatorMonitor();
    checkPowerMonitor();
    checkEnvironmentalMonitor();
    
    // Correlate faults across systems
    correlateFaults();
    
    // Deduplicate alerts
    deduplicateAlerts();
    
    // Update system status
    updateSystemStatus();
    
    // Generate health report at specified frequency
    auto report_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - last_health_report_time_).count();
    if (report_elapsed > 1000.0 / config_.health_report_frequency_hz) {
        latest_health_report_ = getHealthReport();
        last_health_report_time_ = now;
        
        // Log to flight data recorder if enabled
        if (config_.enable_fdr_logging && fdr_) {
            // In real implementation, format and send health report to FDR
        }
        
        // Send to maintenance computer if enabled
        if (config_.enable_maintenance_interface && maintenance_computer_) {
            MaintenanceMessage maint_msg;
            maint_msg.message_id = "SAFETY_MONITOR_HEALTH";
            maint_msg.type = MaintenanceMessageType::SYSTEM_STATUS;
            maint_msg.priority = (current_status_ == SystemSafetyStatus::NORMAL) ?
                                 MaintenancePriority::ROUTINE : MaintenancePriority::ADVISORY;
            maint_msg.description = "System health report generated";
            maint_msg.ata_chapter = "22";
            maint_msg.active = true;
            maintenance_computer_->reportFault(maint_msg);
        }
    }
    
    // Clean up old alerts
    active_alerts_.erase(
        std::remove_if(active_alerts_.begin(), active_alerts_.end(),
            [now](const AlertData& alert) {
                return !alert.active && 
                       std::chrono::duration_cast<std::chrono::minutes>(
                           now - alert.last_updated).count() > 10;
            }),
        active_alerts_.end());
    
    // Maintain alert history size
    while (alert_history_.size() > config_.alert_history_size) {
        alert_history_.pop_front();
    }
    
    last_update_time_ = now;
}

SystemSafetyStatus SafetyMonitorCoordinator::getSystemStatus() const {
    return current_status_;
}

SystemHealthReport SafetyMonitorCoordinator::getHealthReport() const {
    SystemHealthReport report;
    report.overall_status = current_status_;
    report.report_timestamp = std::chrono::steady_clock::now();
    
    // Control surfaces
    if (control_surface_monitor_) {
        report.control_surfaces.available = true;
        auto faults = control_surface_monitor_->getActiveFaults();
        report.control_surfaces.active_faults = faults.size();
        
        auto all_health = control_surface_monitor_->getAllSurfaceHealth();
        double total_score = 0.0;
        for (const auto& health : all_health) {
            total_score += health.health_score;
        }
        report.control_surfaces.health_score = all_health.empty() ? 1.0 : 
                                               total_score / all_health.size();
    }
    
    // Actuators
    if (actuator_monitor_) {
        report.actuators.available = true;
        auto all_health = actuator_monitor_->getAllActuatorHealth();
        uint32_t fault_count = 0;
        double total_score = 0.0;
        
        for (const auto& health : all_health) {
            if (health.primary_fault != ActuatorFault::NONE) {
                fault_count++;
            }
            total_score += health.health_score;
        }
        
        report.actuators.active_faults = fault_count;
        report.actuators.health_score = all_health.empty() ? 1.0 : 
                                       total_score / all_health.size();
        
        // Collect maintenance items
        auto maint_required = actuator_monitor_->getMaintenanceRequired();
        for ([[maybe_unused]] const auto& actuator : maint_required) {
            report.maintenance_items.push_back("Actuator maintenance required");
        }
    }
    
    // Power supplies
    if (power_monitor_) {
        report.power_supplies.available = true;
        auto all_health = power_monitor_->getAllPowerHealth();
        uint32_t fault_count = 0;
        double total_score = 0.0;
        
        for (const auto& health : all_health) {
            if (health.primary_fault != PowerFault::NONE) {
                fault_count++;
            }
            total_score += health.health_score;
            
            if (health.requires_maintenance) {
                report.maintenance_items.push_back("Power supply maintenance: " + 
                                                 health.maintenance_reason);
            }
        }
        
        report.power_supplies.active_faults = fault_count;
        report.power_supplies.health_score = all_health.empty() ? 1.0 : 
                                           total_score / all_health.size();
    }
    
    // Environmental
    if (environmental_monitor_) {
        report.environmental.available = true;
        auto all_health = environmental_monitor_->getAllZoneHealth();
        uint32_t condition_count = 0;
        double total_score = 0.0;
        
        for (const auto& health : all_health) {
            if (health.primary_fault != EnvironmentalFault::NONE) {
                condition_count++;
            }
            total_score += health.health_score;
        }
        
        report.environmental.active_conditions = condition_count;
        report.environmental.health_score = all_health.empty() ? 1.0 : 
                                          total_score / all_health.size();
    }
    
    // System metrics
    report.total_active_alerts = 0;
    report.unacknowledged_alerts = 0;
    for (const auto& alert : active_alerts_) {
        if (alert.active) {
            report.total_active_alerts++;
            if (!alert.alert.acknowledged) {
                report.unacknowledged_alerts++;
            }
        }
    }
    
    // Calculate system availability
    int available_systems = 0;
    int total_systems = 4;
    if (report.control_surfaces.available) available_systems++;
    if (report.actuators.available) available_systems++;
    if (report.power_supplies.available) available_systems++;
    if (report.environmental.available) available_systems++;
    report.system_availability = static_cast<double>(available_systems) / total_systems;
    
    // Calculate safety margin
    report.safety_margin = calculateSafetyMargin();
    
    return report;
}

std::vector<SafetyAlert> SafetyMonitorCoordinator::getActiveAlerts() const {
    std::vector<SafetyAlert> alerts;
    
    for (const auto& alert_data : active_alerts_) {
        if (alert_data.active) {
            alerts.push_back(alert_data.alert);
        }
    }
    
    // Sort by priority and timestamp
    std::sort(alerts.begin(), alerts.end(),
        [](const SafetyAlert& a, const SafetyAlert& b) {
            if (a.priority != b.priority) {
                return a.priority > b.priority;
            }
            return a.timestamp > b.timestamp;
        });
    
    return alerts;
}

std::vector<SafetyAlert> SafetyMonitorCoordinator::getAlertHistory(Duration duration) const {
    std::vector<SafetyAlert> history;
    auto cutoff_time = std::chrono::steady_clock::now() - duration;
    
    for (const auto& alert : alert_history_) {
        if (alert.timestamp >= cutoff_time) {
            history.push_back(alert);
        }
    }
    
    return history;
}

bool SafetyMonitorCoordinator::acknowledgeAlert(uint32_t alert_id) {
    for (auto& alert_data : active_alerts_) {
        if (alert_data.alert.alert_id == alert_id) {
            alert_data.alert.acknowledged = true;
            return true;
        }
    }
    return false;
}

void SafetyMonitorCoordinator::registerAlertCallback(SafetyAlertCallback callback) {
    alert_callbacks_.push_back(callback);
}

bool SafetyMonitorCoordinator::performSafetyCheck() {
    safety_checks_performed_++;
    
    bool all_passed = true;
    
    // Check each monitor
    if (control_surface_monitor_ && !control_surface_monitor_->performBuiltInTest()) {
        all_passed = false;
    }
    
    if (actuator_monitor_ && !actuator_monitor_->performBuiltInTest()) {
        all_passed = false;
    }
    
    if (power_monitor_ && !power_monitor_->performBuiltInTest()) {
        all_passed = false;
    }
    
    if (environmental_monitor_ && !environmental_monitor_->performBuiltInTest()) {
        all_passed = false;
    }
    
    if (!all_passed) {
        generateAlert(SafetyAlertType::SYSTEM_DEGRADATION, SafetyAlertPriority::WARNING,
                     "SafetyMonitorCoordinator", "Safety check failed",
                     "Review individual monitor status");
    }
    
    return all_passed;
}

double SafetyMonitorCoordinator::getSafetyMargin() const {
    return calculateSafetyMargin();
}

bool SafetyMonitorCoordinator::isMaintenanceRequired() const {
    return !getMaintenanceRequirements().empty();
}

std::vector<std::string> SafetyMonitorCoordinator::getMaintenanceRequirements() const {
    std::vector<std::string> requirements;
    
    if (actuator_monitor_) {
        auto actuator_maint = actuator_monitor_->getMaintenanceRequired();
        for ([[maybe_unused]] const auto& actuator : actuator_maint) {
            requirements.push_back("Actuator maintenance required");
        }
    }
    
    if (power_monitor_) {
        auto power_health = power_monitor_->getAllPowerHealth();
        for (const auto& health : power_health) {
            if (health.requires_maintenance) {
                requirements.push_back("Power supply: " + health.maintenance_reason);
            }
        }
    }
    
    return requirements;
}

void SafetyMonitorCoordinator::resetAllFaults() {
    if (control_surface_monitor_) {
        control_surface_monitor_->resetFaults();
    }
    
    if (actuator_monitor_) {
        for (int i = 0; i < 12; ++i) {
            actuator_monitor_->resetFaults(static_cast<ActuatorType>(i));
        }
    }
    
    if (power_monitor_) {
        for (int i = 0; i < 12; ++i) {
            power_monitor_->resetFaultHistory(static_cast<PowerSupplyType>(i));
        }
    }
    
    if (environmental_monitor_) {
        for (int i = 0; i < 12; ++i) {
            environmental_monitor_->resetFaultHistory(static_cast<EnvironmentalZone>(i));
        }
    }
    
    // Clear active alerts
    active_alerts_.clear();
    total_alerts_generated_ = 0;
    critical_alerts_count_ = 0;
    
    logSafetyEvent("All faults reset", "INFO");
}

void SafetyMonitorCoordinator::checkControlSurfaceMonitor() {
    if (!control_surface_monitor_) return;
    
    auto faults = control_surface_monitor_->getActiveFaults();
    
    for (const auto& [surface, fault] : faults) {
        std::string description = "Control surface fault: ";
        std::string action = "Check control surface ";
        
        switch (fault) {
            case ControlSurfaceFault::POSITION_MISMATCH:
                description += "Position mismatch";
                action += "calibration and feedback sensor";
                break;
            case ControlSurfaceFault::STUCK_SURFACE:
                description += "Surface stuck";
                action += "for mechanical obstruction";
                break;
            case ControlSurfaceFault::OSCILLATION:
                description += "Surface oscillating";
                action += "control law stability";
                break;
            default:
                description += "Unknown fault";
                action += "system status";
                break;
        }
        
        SafetyAlertPriority priority = (fault == ControlSurfaceFault::STUCK_SURFACE) ?
                                       SafetyAlertPriority::CRITICAL : SafetyAlertPriority::WARNING;
        
        generateAlert(SafetyAlertType::CONTROL_SURFACE_FAULT, priority,
                     "ControlSurfaceMonitor", description, action);
    }
}

void SafetyMonitorCoordinator::checkActuatorMonitor() {
    if (!actuator_monitor_) return;
    
    if (actuator_monitor_->hasCriticalFault()) {
        generateAlert(SafetyAlertType::ACTUATOR_FAULT, SafetyAlertPriority::CRITICAL,
                     "ActuatorMonitor", "Critical actuator fault detected",
                     "Check actuator health status immediately");
    }
    
    auto maintenance = actuator_monitor_->getMaintenanceRequired();
    if (!maintenance.empty()) {
        generateAlert(SafetyAlertType::MAINTENANCE_REQUIRED, SafetyAlertPriority::CAUTION,
                     "ActuatorMonitor", "Actuator maintenance required",
                     "Schedule maintenance at next opportunity");
    }
}

void SafetyMonitorCoordinator::checkPowerMonitor() {
    if (!power_monitor_) return;
    
    if (power_monitor_->hasCriticalFault()) {
        generateAlert(SafetyAlertType::POWER_FAULT, SafetyAlertPriority::CRITICAL,
                     "PowerMonitor", "Critical power supply fault",
                     "Check power system status and redundancy");
    }
    
    // Check specific redundancy pairs
    if (!power_monitor_->checkRedundancy(PowerSupplyType::MAIN_28V_BUS_1,
                                        PowerSupplyType::MAIN_28V_BUS_2)) {
        generateAlert(SafetyAlertType::REDUNDANCY_LOSS, SafetyAlertPriority::CRITICAL,
                     "PowerMonitor", "Main bus redundancy lost",
                     "Both main power buses have faults");
    }
}

void SafetyMonitorCoordinator::checkEnvironmentalMonitor() {
    if (!environmental_monitor_) return;
    
    if (environmental_monitor_->hasCriticalCondition()) {
        generateAlert(SafetyAlertType::ENVIRONMENTAL_HAZARD, SafetyAlertPriority::WARNING,
                     "EnvironmentalMonitor", "Critical environmental condition",
                     "Check environmental status for affected zones");
    }
}

void SafetyMonitorCoordinator::correlateFaults() {
    // Check for cascading failures
    bool power_issues = power_monitor_ && power_monitor_->hasCriticalFault();
    bool actuator_issues = actuator_monitor_ && actuator_monitor_->hasCriticalFault();
    bool environmental_issues = environmental_monitor_ && 
                               environmental_monitor_->hasCriticalCondition();
    
    // Power affecting actuators
    if (power_issues && actuator_issues) {
        if (!correlation_state_.power_affecting_actuators) {
            correlation_state_.power_affecting_actuators = true;
            correlation_state_.correlation_start = std::chrono::steady_clock::now();
            
            generateAlert(SafetyAlertType::SYSTEM_DEGRADATION, SafetyAlertPriority::CRITICAL,
                         "SafetyCoordinator", "Power faults affecting actuators",
                         "Check power distribution to actuator systems");
        }
    } else {
        correlation_state_.power_affecting_actuators = false;
    }
    
    // Environmental affecting systems
    if (environmental_issues && (power_issues || actuator_issues)) {
        if (!correlation_state_.environmental_affecting_systems) {
            correlation_state_.environmental_affecting_systems = true;
            
            generateAlert(SafetyAlertType::SYSTEM_DEGRADATION, SafetyAlertPriority::WARNING,
                         "SafetyCoordinator", "Environmental conditions affecting systems",
                         "Check temperature and vibration in equipment bays");
        }
    } else {
        correlation_state_.environmental_affecting_systems = false;
    }
}

void SafetyMonitorCoordinator::generateAlert(SafetyAlertType type, SafetyAlertPriority priority,
                                            const std::string& source, const std::string& description,
                                            const std::string& action) {
    SafetyAlert alert;
    alert.type = type;
    alert.priority = priority;
    alert.source = source;
    alert.description = description;
    alert.recommended_action = action;
    alert.timestamp = std::chrono::steady_clock::now();
    alert.acknowledged = false;
    alert.alert_id = next_alert_id_++;
    
    // Check if similar alert already exists
    bool found = false;
    for (auto& alert_data : active_alerts_) {
        if (alert_data.alert.type == type && 
            alert_data.alert.source == source &&
            alert_data.alert.description == description) {
            alert_data.occurrence_count++;
            alert_data.last_updated = alert.timestamp;
            found = true;
            break;
        }
    }
    
    if (!found) {
        AlertData alert_data;
        alert_data.alert = alert;
        alert_data.active = true;
        alert_data.last_updated = alert.timestamp;
        alert_data.occurrence_count = 1;
        
        active_alerts_.push_back(alert_data);
        alert_history_.push_back(alert);
        
        total_alerts_generated_++;
        if (priority == SafetyAlertPriority::CRITICAL || 
            priority == SafetyAlertPriority::EMERGENCY) {
            critical_alerts_count_++;
        }
        
        // Notify callbacks
        for (const auto& callback : alert_callbacks_) {
            callback(alert);
        }
        
        // Send crew alert if enabled
        if (config_.enable_crew_alerting) {
            sendCrewAlert(alert);
        }
        
        // Record in FDR
        if (config_.enable_fdr_logging) {
            recordAlert(alert);
        }
    }
}

void SafetyMonitorCoordinator::updateSystemStatus() {
    auto health_report = latest_health_report_;
    
    // Determine overall status based on active alerts and health scores
    if (health_report.unacknowledged_alerts > 0 &&
        std::any_of(active_alerts_.begin(), active_alerts_.end(),
            [](const AlertData& a) { 
                return a.active && (a.alert.priority == SafetyAlertPriority::CRITICAL ||
                                   a.alert.priority == SafetyAlertPriority::EMERGENCY);
            })) {
        current_status_ = SystemSafetyStatus::CRITICAL;
    } else if (health_report.safety_margin < 0.3) {
        current_status_ = SystemSafetyStatus::WARNING;
    } else if (health_report.safety_margin < 0.5 || 
               health_report.system_availability < 0.75) {
        current_status_ = SystemSafetyStatus::DEGRADED;
    } else {
        current_status_ = SystemSafetyStatus::NORMAL;
    }
}

double SafetyMonitorCoordinator::calculateSystemHealth() const {
    double health = 1.0;
    auto report = latest_health_report_;
    
    // Weighted average of subsystem health
    double weighted_health = 0.0;
    double total_weight = 0.0;
    
    if (report.control_surfaces.available) {
        weighted_health += report.control_surfaces.health_score * config_.control_surface_weight;
        total_weight += config_.control_surface_weight;
    }
    
    if (report.actuators.available) {
        weighted_health += report.actuators.health_score * config_.actuator_weight;
        total_weight += config_.actuator_weight;
    }
    
    if (report.power_supplies.available) {
        weighted_health += report.power_supplies.health_score * config_.power_weight;
        total_weight += config_.power_weight;
    }
    
    if (report.environmental.available) {
        weighted_health += report.environmental.health_score * config_.environmental_weight;
        total_weight += config_.environmental_weight;
    }
    
    if (total_weight > 0) {
        health = weighted_health / total_weight;
    }
    
    return health;
}

double SafetyMonitorCoordinator::calculateSafetyMargin() const {
    double margin = calculateSystemHealth();
    
    // Apply penalties for active faults
    for (const auto& alert_data : active_alerts_) {
        if (!alert_data.active) continue;
        
        switch (alert_data.alert.priority) {
            case SafetyAlertPriority::CRITICAL:
            case SafetyAlertPriority::EMERGENCY:
                margin -= config_.critical_fault_penalty;
                break;
            case SafetyAlertPriority::WARNING:
                margin -= config_.warning_fault_penalty;
                break;
            default:
                margin -= config_.warning_fault_penalty * 0.5;
                break;
        }
    }
    
    return std::max(0.0, std::min(1.0, margin));
}

void SafetyMonitorCoordinator::deduplicateAlerts() {
    // Mark duplicate alerts as inactive
    for (size_t i = 0; i < active_alerts_.size(); ++i) {
        if (!active_alerts_[i].active) continue;
        
        for (size_t j = i + 1; j < active_alerts_.size(); ++j) {
            if (active_alerts_[j].active &&
                active_alerts_[i].alert.type == active_alerts_[j].alert.type &&
                active_alerts_[i].alert.description == active_alerts_[j].alert.description) {
                active_alerts_[j].active = false;
            }
        }
    }
}

void SafetyMonitorCoordinator::logSafetyEvent([[maybe_unused]] const std::string& event,
                                              [[maybe_unused]] const std::string& severity) {
}

void SafetyMonitorCoordinator::sendCrewAlert([[maybe_unused]] const SafetyAlert& alert) {
}

void SafetyMonitorCoordinator::recordAlert([[maybe_unused]] const SafetyAlert& alert) {
    if (fdr_) {
        // Format alert for flight data recorder
        // In real implementation, this would follow specific FDR format
    }
}

} // namespace ap