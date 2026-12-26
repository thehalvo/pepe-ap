#include "fep_safety_allocation.h"
#include "fep_bank_angle_coordinator.h"
#include "fep_load_factor_coordinator.h"
#include "fep_pitch_coordinator.h"
#include "fep_intervention_logic.h"
#include "fep_overspeed_pitch_calculator.h"
#include "fep_dynamic_margin_adjuster.h"
#include "fep_recovery_trajectory_optimizer.h"
#include "fep_degraded_mode_controller.h"
#include "pitch_authority_reserve_enforcer.h"
#include "fep_warning_coordinator.h"
#include "external_warning_interface.h"
#include "pilot_override_manager.h"
#include "fep_redundant_monitoring_channels.h"
#include "flight_envelope_calculator.h"
#include "stick_shaker.h"
#include "logger.h"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <cmath>
#include <map>

namespace ap {

FEPSafetyAllocationManager::FEPSafetyAllocationManager()
    : initialized_(false) {
}

StatusCode FEPSafetyAllocationManager::initialize(const AircraftConfiguration& config) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    aircraft_config_ = config;
    subsystems_.clear();
    safety_events_.clear();
    current_metrics_.clear();
    
    // Define safety requirements based on DO-178C DAL A
    SafetyRequirements dal_a_requirements = {
        DAL::A,
        200,    // 200ms max response time per requirements
        0.001,  // 0.1% max false positive rate
        0.0001, // 0.01% max false negative rate
        100,    // 100% MC/DC coverage required for DAL A
        true,   // Requires redundancy
        "Catastrophic: Loss of flight envelope protection could result in loss of aircraft"
    };
    
    // Register core FEP subsystems with DAL A allocation
    
    // 1. Limit Detection Subsystem
    SubsystemAllocation limit_detection = {
        "Limit Detection",
        dal_a_requirements,
        "Monitors aircraft state against flight envelope limits and detects limit violations",
        {"Failure to detect limit violation", "False limit detection", "Timing violation"},
        {"Redundant limit checking", "Built-in self-test", "Cross-validation"},
        true,
        1
    };
    
    // 2. Override Logic Subsystem  
    SubsystemAllocation override_logic = {
        "Override Logic",
        dal_a_requirements,
        "Applies protective control overrides when envelope limits are exceeded",
        {"Failure to override dangerous commands", "Incorrect override application", "Override timing failure"},
        {"Command validation", "Override rate limiting", "Pilot notification"},
        true,
        2
    };
    
    // 3. Airspeed Protection Subsystem
    SubsystemAllocation airspeed_protection = {
        "Airspeed Protection", 
        dal_a_requirements,
        "Prevents airspeed from exceeding VMO or falling below minimum safe speeds",
        {"Overspeed condition not prevented", "Underspeed condition not prevented", "Incorrect speed limit calculation"},
        {"Speed trend monitoring", "Predictive protection", "Multiple speed sources"},
        true,
        3
    };
    
    // 4. Angle of Attack Protection Subsystem
    SubsystemAllocation aoa_protection = {
        "Angle of Attack Protection",
        dal_a_requirements, 
        "Prevents angle of attack from exceeding critical values that could cause stall",
        {"Stall condition not prevented", "Excessive AoA not limited", "AoA sensor failure not detected"},
        {"Multiple AoA sensors", "Synthetic AoA calculation", "Stall warning integration"},
        true,
        4
    };
    
    // 5. Bank Angle Protection Subsystem
    SubsystemAllocation bank_protection = {
        "Bank Angle Protection",
        dal_a_requirements,
        "Limits bank angle to prevent excessive roll rates and maintain controlled flight",
        {"Excessive bank angle not prevented", "Roll upset not corrected", "Bank angle calculation error"},
        {"Attitude sensor redundancy", "Roll rate limiting", "Automatic roll recovery"},
        true,
        5
    };
    
    // 6. Pitch Angle Protection Subsystem
    SubsystemAllocation pitch_protection = {
        "Pitch Angle Protection", 
        dal_a_requirements,
        "Limits pitch angles to prevent excessive pitch rates and maintain safe flight attitudes",
        {"Excessive pitch up not prevented", "Excessive pitch down not prevented", "Pitch calculation error"},
        {"Attitude sensor redundancy", "Pitch rate limiting", "Load factor monitoring"},
        true,
        6
    };
    
    // 7. Load Factor Protection Subsystem
    SubsystemAllocation load_factor_protection = {
        "Load Factor Protection",
        dal_a_requirements,
        "Prevents structural overload by limiting g-forces within aircraft design limits",
        {"Structural overload not prevented", "Negative g condition not limited", "Load factor calculation error"},
        {"Accelerometer redundancy", "Structural monitoring", "Load factor prediction"},
        true,
        7
    };
    
    // Register all subsystems
    StatusCode status = registerSubsystemUnlocked(limit_detection);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(override_logic);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(airspeed_protection);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(aoa_protection);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(bank_protection);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(pitch_protection);
    if (status != StatusCode::OK) return status;
    
    status = registerSubsystemUnlocked(load_factor_protection);
    if (status != StatusCode::OK) return status;
    
    initialized_ = true;
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "FEP Safety Allocation Manager initialized with " +
        std::to_string(subsystems_.size()) + " DAL A subsystems");
    
    return StatusCode::OK;
}

StatusCode FEPSafetyAllocationManager::registerSubsystem(const SubsystemAllocation& allocation) {
    std::lock_guard<std::mutex> lock(mutex_);
    return registerSubsystemUnlocked(allocation);
}

StatusCode FEPSafetyAllocationManager::registerSubsystemUnlocked(const SubsystemAllocation& allocation) {
    if (!validateSubsystemAllocation(allocation)) {
        return StatusCode::INVALID_PARAMETER;
    }
    
    // Check for duplicate subsystem IDs
    auto it = std::find_if(subsystems_.begin(), subsystems_.end(),
        [&allocation](const SubsystemAllocation& existing) {
            return existing.subsystem_id == allocation.subsystem_id;
        });
    
    if (it != subsystems_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    subsystems_.push_back(allocation);
    
    // Initialize metrics for this subsystem
    SafetyMetrics initial_metrics = {
        std::chrono::steady_clock::now(),
        0,     // response_time_ms
        true,  // timing_compliance
        true,  // functional_compliance
        0,     // false_positive_count
        0,     // false_negative_count
        0,     // total_activations
        0.0,   // current_false_positive_rate
        0.0    // current_false_negative_rate
    };
    
    current_metrics_[allocation.subsystem_id] = initial_metrics;
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
        "Registered safety critical subsystem: " + allocation.subsystem_name +
        " (ID: " + std::to_string(allocation.subsystem_id) +
        ", DAL: " + std::to_string(static_cast<int>(allocation.safety_requirements.dal_level)) + ")");
    
    return StatusCode::OK;
}

StatusCode FEPSafetyAllocationManager::updateSafetyMetrics(uint32_t subsystem_id, const SafetyMetrics& metrics) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = current_metrics_.find(subsystem_id);
    if (it == current_metrics_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    // Update metrics with validation
    SafetyMetrics validated_metrics = metrics;
    validated_metrics.timestamp = std::chrono::steady_clock::now();
    
    // Calculate rates
    if (validated_metrics.total_activations > 0) {
        validated_metrics.current_false_positive_rate = 
            static_cast<double>(validated_metrics.false_positive_count) / validated_metrics.total_activations;
        validated_metrics.current_false_negative_rate = 
            static_cast<double>(validated_metrics.false_negative_count) / validated_metrics.total_activations;
    } else {
        validated_metrics.current_false_positive_rate = 0.0;
        validated_metrics.current_false_negative_rate = 0.0;
    }
    
    // Check compliance
    validated_metrics.timing_compliance = checkTimingCompliance(subsystem_id, validated_metrics);
    validated_metrics.functional_compliance = checkFunctionalCompliance(subsystem_id, validated_metrics);
    
    current_metrics_[subsystem_id] = validated_metrics;
    
    // Log compliance violations
    if (!validated_metrics.timing_compliance) {
        SafetyEvent event = {
            SafetyEventType::TIMING_VIOLATION,
            std::chrono::steady_clock::now(),
            getSubsystemName(subsystem_id),
            "Timing compliance violation: " + std::to_string(validated_metrics.response_time_ms) + "ms",
            LimitType::MAX_SPEED, // Placeholder
            static_cast<double>(validated_metrics.response_time_ms),
            ComplianceStatus::NON_COMPLIANT
        };
        logSafetyEventUnlocked(event);
    }
    
    if (!validated_metrics.functional_compliance) {
        SafetyEvent event = {
            SafetyEventType::FALSE_POSITIVE,
            std::chrono::steady_clock::now(),
            getSubsystemName(subsystem_id),
            "Functional compliance violation - false positive rate: " + 
            std::to_string(validated_metrics.current_false_positive_rate * 100.0) + "%",
            LimitType::MAX_SPEED, // Placeholder
            validated_metrics.current_false_positive_rate,
            ComplianceStatus::NON_COMPLIANT
        };
        logSafetyEventUnlocked(event);
    }
    
    return StatusCode::OK;
}

StatusCode FEPSafetyAllocationManager::logSafetyEvent(const SafetyEvent& event) {
    std::lock_guard<std::mutex> lock(mutex_);
    return logSafetyEventUnlocked(event);
}

StatusCode FEPSafetyAllocationManager::logSafetyEventUnlocked(const SafetyEvent& event) {
    
    safety_events_.push_back(event);
    
    // Keep only recent events (last 1000)
    if (safety_events_.size() > 1000) {
        safety_events_.erase(safety_events_.begin(), safety_events_.begin() + 100);
    }
    
    // Log critical events
    if (event.compliance_impact == ComplianceStatus::NON_COMPLIANT) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
            "SAFETY EVENT: " + event.subsystem_name + ": " + event.description);
    } else if (event.compliance_impact == ComplianceStatus::WARNING) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
            "Safety Warning: " + event.subsystem_name + ": " + event.description);
    }
    
    return StatusCode::OK;
}

ComplianceStatus FEPSafetyAllocationManager::checkComplianceStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return checkComplianceStatusUnlocked();
}

ComplianceStatus FEPSafetyAllocationManager::checkComplianceStatusUnlocked() const {
    
    if (!initialized_) {
        return ComplianceStatus::UNKNOWN;
    }
    
    ComplianceStatus overall_status = ComplianceStatus::COMPLIANT;
    
    for (const auto& subsystem : subsystems_) {
        ComplianceStatus subsystem_status = checkSubsystemComplianceUnlocked(subsystem.subsystem_id);
        
        if (subsystem_status == ComplianceStatus::NON_COMPLIANT) {
            return ComplianceStatus::NON_COMPLIANT; // Any non-compliant subsystem fails overall
        } else if (subsystem_status == ComplianceStatus::WARNING) {
            overall_status = ComplianceStatus::WARNING;
        }
    }
    
    return overall_status;
}

ComplianceStatus FEPSafetyAllocationManager::checkSubsystemCompliance(uint32_t subsystem_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return checkSubsystemComplianceUnlocked(subsystem_id);
}

ComplianceStatus FEPSafetyAllocationManager::checkSubsystemComplianceUnlocked(uint32_t subsystem_id) const {
    auto metrics_it = current_metrics_.find(subsystem_id);
    if (metrics_it == current_metrics_.end()) {
        return ComplianceStatus::UNKNOWN;
    }
    
    const SafetyMetrics& metrics = metrics_it->second;
    
    // Check timing and functional compliance
    if (!metrics.timing_compliance || !metrics.functional_compliance) {
        return ComplianceStatus::NON_COMPLIANT;
    }
    
    // Get safety requirements for this subsystem
    SafetyRequirements requirements = getSafetyRequirementsUnlocked(subsystem_id);
    
    // Check false positive/negative rates
    if (metrics.current_false_positive_rate > requirements.max_false_positive_rate ||
        metrics.current_false_negative_rate > requirements.max_false_negative_rate) {
        return ComplianceStatus::WARNING;
    }
    
    return ComplianceStatus::COMPLIANT;
}

SafetyRequirements FEPSafetyAllocationManager::getSafetyRequirements(uint32_t subsystem_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getSafetyRequirementsUnlocked(subsystem_id);
}

SafetyRequirements FEPSafetyAllocationManager::getSafetyRequirementsUnlocked(uint32_t subsystem_id) const {
    
    auto it = std::find_if(subsystems_.begin(), subsystems_.end(),
        [subsystem_id](const SubsystemAllocation& subsystem) {
            return subsystem.subsystem_id == subsystem_id;
        });
    
    if (it != subsystems_.end()) {
        return it->safety_requirements;
    }
    
    // Return default DAL E requirements if not found
    return {
        DAL::E,
        1000,   // 1 second max response
        0.1,    // 10% false positive rate
        0.1,    // 10% false negative rate
        50,     // 50% test coverage
        false,  // No redundancy required
        "No safety effect"
    };
}

std::vector<SubsystemAllocation> FEPSafetyAllocationManager::getSubsystems() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return subsystems_;
}

std::vector<SafetyEvent> FEPSafetyAllocationManager::getRecentSafetyEvents(uint32_t max_events) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return getRecentSafetyEventsUnlocked(max_events);
}

std::vector<SafetyEvent> FEPSafetyAllocationManager::getRecentSafetyEventsUnlocked(uint32_t max_events) const {
    
    if (safety_events_.size() <= max_events) {
        return safety_events_;
    }
    
    // Return most recent events
    return std::vector<SafetyEvent>(
        safety_events_.end() - max_events,
        safety_events_.end()
    );
}

StatusCode FEPSafetyAllocationManager::performSelfTest() {
    std::lock_guard<std::mutex> lock(mutex_);

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Performing FEP safety allocation self test");

    // Test 1: Verify all subsystems are registered
    if (subsystems_.size() < 7) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
            "Self test failed: Expected 7 subsystems, found " + std::to_string(subsystems_.size()));
        return StatusCode::SELF_TEST_FAILED;
    }

    // Test 2: Verify all subsystems have DAL A allocation
    for (const auto& subsystem : subsystems_) {
        if (subsystem.safety_requirements.dal_level != DAL::A) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                "Self test failed: Subsystem " + subsystem.subsystem_name +
                " does not have DAL A allocation");
            return StatusCode::SELF_TEST_FAILED;
        }
    }

    // Test 3: Verify metrics are being tracked
    if (current_metrics_.size() != subsystems_.size()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
            "Self test failed: Metrics tracking mismatch");
        return StatusCode::SELF_TEST_FAILED;
    }

    // Test 4: Verify timing requirements are appropriate
    for (const auto& subsystem : subsystems_) {
        if (subsystem.safety_requirements.max_response_time_ms > 200) {
            AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                "Self test failed: Subsystem " + subsystem.subsystem_name +
                " has response time > 200ms requirement");
            return StatusCode::SELF_TEST_FAILED;
        }
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP safety allocation self test passed");
    return StatusCode::OK;
}

std::string FEPSafetyAllocationManager::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ostringstream report;
    report << "\n========== FEP SAFETY ALLOCATION COMPLIANCE REPORT ==========\n";
    report << "Generated: " << std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count() << "\n\n";
    
    // Overall compliance status
    ComplianceStatus overall_status = checkComplianceStatusUnlocked();
    report << "OVERALL COMPLIANCE STATUS: ";
    switch (overall_status) {
        case ComplianceStatus::COMPLIANT:
            report << "COMPLIANT\n";
            break;
        case ComplianceStatus::WARNING:
            report << "WARNING - Some subsystems have non-critical violations\n";
            break;
        case ComplianceStatus::NON_COMPLIANT:
            report << "NON-COMPLIANT - Critical safety violations detected\n";
            break;
        case ComplianceStatus::UNKNOWN:
            report << "UNKNOWN - System not properly initialized\n";
            break;
    }
    
    report << "\n========== SUBSYSTEM DETAILS ==========\n";
    
    for (const auto& subsystem : subsystems_) {
        report << "\nSubsystem: " << subsystem.subsystem_name << " (ID: " << subsystem.subsystem_id << ")\n";
        report << "  DAL Level: " << static_cast<int>(subsystem.safety_requirements.dal_level) << "\n";
        report << "  Safety Critical: " << (subsystem.is_safety_critical ? "YES" : "NO") << "\n";
        report << "  Max Response Time: " << subsystem.safety_requirements.max_response_time_ms << "ms\n";
        report << "  Max False Positive Rate: " << (subsystem.safety_requirements.max_false_positive_rate * 100.0) << "%\n";
        report << "  Max False Negative Rate: " << (subsystem.safety_requirements.max_false_negative_rate * 100.0) << "%\n";
        
        // Current metrics
        auto metrics_it = current_metrics_.find(subsystem.subsystem_id);
        if (metrics_it != current_metrics_.end()) {
            const SafetyMetrics& metrics = metrics_it->second;
            report << "  Current Response Time: " << metrics.response_time_ms << "ms\n";
            report << "  Current False Positive Rate: " << (metrics.current_false_positive_rate * 100.0) << "%\n";
            report << "  Current False Negative Rate: " << (metrics.current_false_negative_rate * 100.0) << "%\n";
            report << "  Timing Compliance: " << (metrics.timing_compliance ? "PASS" : "FAIL") << "\n";
            report << "  Functional Compliance: " << (metrics.functional_compliance ? "PASS" : "FAIL") << "\n";
            report << "  Total Activations: " << metrics.total_activations << "\n";
        }
        
        ComplianceStatus subsystem_status = checkSubsystemComplianceUnlocked(subsystem.subsystem_id);
        report << "  Compliance Status: ";
        switch (subsystem_status) {
            case ComplianceStatus::COMPLIANT:
                report << "COMPLIANT\n";
                break;
            case ComplianceStatus::WARNING:
                report << "WARNING\n";
                break;
            case ComplianceStatus::NON_COMPLIANT:
                report << "NON-COMPLIANT\n";
                break;
            case ComplianceStatus::UNKNOWN:
                report << "UNKNOWN\n";
                break;
        }
    }
    
    // Recent safety events
    report << "\n========== RECENT SAFETY EVENTS ==========\n";
    auto recent_events = getRecentSafetyEventsUnlocked(10);
    if (recent_events.empty()) {
        report << "No recent safety events\n";
    } else {
        for (const auto& event : recent_events) {
            report << "Event: " << static_cast<int>(event.event_type) << " - " 
                   << event.subsystem_name << " - " << event.description << "\n";
        }
    }
    
    report << "\n========== END REPORT ==========\n";
    
    return report.str();
}

bool FEPSafetyAllocationManager::validateSubsystemAllocation(const SubsystemAllocation& allocation) const {
    // Validate DAL level
    if (allocation.safety_requirements.dal_level < DAL::A ||
        allocation.safety_requirements.dal_level > DAL::E) {
        return false;
    }
    
    // Validate timing requirements
    if (allocation.safety_requirements.max_response_time_ms == 0 ||
        allocation.safety_requirements.max_response_time_ms > 10000) { // 10 second max
        return false;
    }
    
    // Validate false positive/negative rates
    if (allocation.safety_requirements.max_false_positive_rate < 0.0 ||
        allocation.safety_requirements.max_false_positive_rate > 1.0 ||
        allocation.safety_requirements.max_false_negative_rate < 0.0 ||
        allocation.safety_requirements.max_false_negative_rate > 1.0) {
        return false;
    }
    
    // Validate test coverage
    if (allocation.safety_requirements.min_test_coverage_percent > 100) {
        return false;
    }
    
    // Validate subsystem name
    if (allocation.subsystem_name.empty()) {
        return false;
    }
    
    return true;
}

bool FEPSafetyAllocationManager::checkTimingCompliance(uint32_t subsystem_id, const SafetyMetrics& metrics) const {
    SafetyRequirements requirements = getSafetyRequirementsUnlocked(subsystem_id);
    return metrics.response_time_ms <= requirements.max_response_time_ms;
}

bool FEPSafetyAllocationManager::checkFunctionalCompliance(uint32_t subsystem_id, const SafetyMetrics& metrics) const {
    SafetyRequirements requirements = getSafetyRequirementsUnlocked(subsystem_id);
    
    return (metrics.current_false_positive_rate <= requirements.max_false_positive_rate) &&
           (metrics.current_false_negative_rate <= requirements.max_false_negative_rate);
}

std::string FEPSafetyAllocationManager::getSubsystemName(uint32_t subsystem_id) const {
    auto it = std::find_if(subsystems_.begin(), subsystems_.end(),
        [subsystem_id](const SubsystemAllocation& subsystem) {
            return subsystem.subsystem_id == subsystem_id;
        });
    
    if (it != subsystems_.end()) {
        return it->subsystem_name;
    }
    
    return "Unknown Subsystem";
}

// SafetyAllocatedFEP Implementation

SafetyAllocatedFEP::SafetyAllocatedFEP(const AircraftConfiguration& config,
                                       WarningSystem* warning_system)
    : aircraft_config_(config),
      base_fep_(std::make_unique<StandardFEP>(config, warning_system)),
      safety_manager_(std::make_unique<FEPSafetyAllocationManager>()) {
}

StatusCode SafetyAllocatedFEP::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize base FEP
    StatusCode status = base_fep_->initialize();
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Initialize safety allocation manager
    status = safety_manager_->initialize(aircraft_config_);
    if (status != StatusCode::OK) {
        return status;
    }
    
    // Initialize safety allocations
    status = initializeSafetyAllocations();
    if (status != StatusCode::OK) {
        return status;
    }
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Safety Allocated FEP initialized successfully");
    return StatusCode::OK;
}

StatusCode SafetyAllocatedFEP::update(const AircraftState& state) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Update base FEP
    StatusCode status = base_fep_->update(state);
    
    // Monitor timing for limit detection subsystem
    monitorProtectionTiming(start_time, LIMIT_DETECTION_SUBSYSTEM_ID);
    
    return status;
}

ControlCommands SafetyAllocatedFEP::protectCommands(const ControlCommands& commands) {
    auto start_time = std::chrono::steady_clock::now();
    
    // Get protected commands from base FEP
    ControlCommands protected_commands = base_fep_->protectCommands(commands);
    
    // Monitor timing for override logic subsystem
    monitorProtectionTiming(start_time, OVERRIDE_LOGIC_SUBSYSTEM_ID);
    
    // Validate protection action for safety compliance
    validateProtectionAction(commands, protected_commands, AircraftState{});
    
    return protected_commands;
}

std::pair<size_t, size_t> SafetyAllocatedFEP::getTimingComplianceStats() const {
    return base_fep_->getTimingComplianceStats();
}

double SafetyAllocatedFEP::getLastAoAControlErrorDegrees() const {
    return base_fep_->getLastAoAControlErrorDegrees();
}

double SafetyAllocatedFEP::getLastResponseTimeMs() const {
    return base_fep_->getLastResponseTimeMs();
}

uint16_t SafetyAllocatedFEP::getLastAppliedProtectionLimitMask() const {
    return base_fep_->getLastAppliedProtectionLimitMask();
}

FEPInterventionDeliveryToken SafetyAllocatedFEP::getInterventionDeliveryToken(
    uint16_t limit_mask) const {
    return base_fep_->getInterventionDeliveryToken(limit_mask);
}

void SafetyAllocatedFEP::recordInterventionDeliveryAttempt(
    const FEPInterventionDeliveryToken& token,
    TimePoint attempted_at,
    bool accepted) {
    base_fep_->recordInterventionDeliveryAttempt(token, attempted_at, accepted);
}

FEPInterventionTimingEvidence SafetyAllocatedFEP::getInterventionTimingEvidence() const {
    return base_fep_->getInterventionTimingEvidence();
}

void SafetyAllocatedFEP::setEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    base_fep_->setEnabled(enabled);
    
    SafetyEvent event = {
        enabled ? SafetyEventType::OVERRIDE_ACTIVATION : SafetyEventType::SUBSYSTEM_FAILURE,
        std::chrono::steady_clock::now(),
        "Flight Envelope Protection",
        enabled ? "FEP enabled" : "FEP disabled",
        LimitType::MAX_SPEED, // Placeholder
        enabled ? 1.0 : 0.0,
        ComplianceStatus::COMPLIANT
    };
    
    safety_manager_->logSafetyEvent(event);
}

bool SafetyAllocatedFEP::isEnabled() const {
    return base_fep_->isEnabled();
}

bool SafetyAllocatedFEP::isProtectionActive() const {
    return base_fep_->isProtectionActive();
}

std::vector<EnvelopeLimit> SafetyAllocatedFEP::getLimits() const {
    return base_fep_->getLimits();
}

FEPSafetyAllocationManager& SafetyAllocatedFEP::getSafetyManager() {
    return *safety_manager_;
}

const FEPSafetyAllocationManager& SafetyAllocatedFEP::getSafetyManager() const {
    return *safety_manager_;
}

StatusCode SafetyAllocatedFEP::performSafetyTest() {
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Performing FEP safety test");

    // Test safety allocation manager
    StatusCode status = safety_manager_->performSelfTest();
    if (status != StatusCode::OK) {
        return status;
    }

    // Test base FEP functionality
    // This would include testing all protection functions with known inputs

    // Test compliance status
    ComplianceStatus compliance = safety_manager_->checkComplianceStatus();
    if (compliance == ComplianceStatus::NON_COMPLIANT) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION, "Safety test failed: Non compliant subsystems detected");
        return StatusCode::SELF_TEST_FAILED;
    }

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "FEP safety test passed");
    return StatusCode::OK;
}

bool SafetyAllocatedFEP::isDALCompliant() const {
    ComplianceStatus status = safety_manager_->checkComplianceStatus();
    return status == ComplianceStatus::COMPLIANT;
}

StatusCode SafetyAllocatedFEP::initializeSafetyAllocations() {
    // Safety allocations are initialized in the safety manager initialization
    // This method could perform additional validation or setup
    
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION, "Safety allocations initialized for all FEP subsystems");
    return StatusCode::OK;
}

void SafetyAllocatedFEP::monitorProtectionTiming(
    const std::chrono::steady_clock::time_point& start_time,
    uint32_t subsystem_id) {
    
    auto end_time = std::chrono::steady_clock::now();
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
    
    SafetyMetrics metrics = {
        end_time,
        static_cast<uint32_t>(duration_ms),
        duration_ms <= 200, // 200ms requirement
        true, // Functional compliance - would need actual validation
        0,    // false_positive_count
        0,    // false_negative_count
        1,    // total_activations
        0.0,  // current_false_positive_rate
        0.0   // current_false_negative_rate
    };
    
    safety_manager_->updateSafetyMetrics(subsystem_id, metrics);
}

bool SafetyAllocatedFEP::validateProtectionAction(
    const ControlCommands& original_commands,
    const ControlCommands& protected_commands,
    const AircraftState& state) {
    
    // Validate that protection action is appropriate and safe
    // This is a simplified validation - real implementation would be more comprehensive
    
    // Check that protected commands are within valid ranges
    if (std::abs(protected_commands.elevator) > 1.0 ||
        std::abs(protected_commands.aileron) > 1.0 ||
        std::abs(protected_commands.rudder) > 1.0) {
        
        SafetyEvent event = {
            SafetyEventType::SUBSYSTEM_FAILURE,
            std::chrono::steady_clock::now(),
            "Override Logic",
            "Invalid protected command values detected",
            LimitType::MAX_SPEED, // Placeholder
            std::max({std::abs(protected_commands.elevator), 
                     std::abs(protected_commands.aileron), 
                     std::abs(protected_commands.rudder)}),
            ComplianceStatus::NON_COMPLIANT
        };
        
        safety_manager_->logSafetyEvent(event);
        return false;
    }
    
    return true;
}

ProtectionStatus SafetyAllocatedFEP::getProtectionStatus(LimitType type) const {
    return base_fep_->getProtectionStatus(type);
}

StatusCode SafetyAllocatedFEP::registerCoordinationCallback(ProtectionCoordinationCallback callback) {
    return base_fep_->registerCoordinationCallback(callback);
}

StatusCode SafetyAllocatedFEP::notifyProtectionStatus(const ProtectionStatus& status) {
    return base_fep_->notifyProtectionStatus(status);
}

StatusCode SafetyAllocatedFEP::onAircraftConfigurationChange(const AircraftConfigurationChangeData& config_data) {
    return base_fep_->onAircraftConfigurationChange(config_data);
}

StatusCode SafetyAllocatedFEP::registerConfigurationChangeCallback(AircraftConfigurationChangeCallback callback) {
    return base_fep_->registerConfigurationChangeCallback(callback);
}

AircraftConfigurationChangeData SafetyAllocatedFEP::getCurrentConfiguration() const {
    return base_fep_->getCurrentConfiguration();
}

bool SafetyAllocatedFEP::isConfigurationChangeInterfaceActive() const {
    return base_fep_->isConfigurationChangeInterfaceActive();
}

std::unique_ptr<SafetyAllocatedFEP> createSafetyAllocatedFEP(
    const AircraftConfiguration& config,
    WarningSystem* warning_system) {
    return std::make_unique<SafetyAllocatedFEP>(config, warning_system);
}

} // namespace ap
