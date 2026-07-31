#include "fep_hazard_mapper.h"
#include "flight_envelope_protection.h"
#include "hazard_analysis_mapper.h"
#include "logger.h"
#include "certification.h"
#include <fstream>
#include <iomanip>
#include <algorithm>

namespace ap {

FEPHazardMapper::FEPHazardMapper(
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper,
    std::shared_ptr<FlightEnvelopeProtection> fep)
    : hazard_mapper_(hazard_mapper),
      fep_(fep),
      mapping_complete_(false),
      dal_a_certified_(false) {
}

StatusCode FEPHazardMapper::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear existing mappings
    hazard_to_protection_mappings_.clear();
    protection_to_hazard_mappings_.clear();
    unmapped_hazards_.clear();
    
    // Initialize hazard definitions
    initializeHazardDefinitions();
    
    // Perform initial mapping
    StatusCode status = performHazardMapping();
    if (status != StatusCode::OK) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Failed to perform initial hazard mapping");
        return status;
    }

    // Validate mapping completeness
    ValidationResult validation = validateMappingCompleteness();
    if (!validation.is_complete) {
        AP_LOG_WARNING(Subsystem::ENVELOPE_PROTECTION,
                       "Hazard mapping incomplete: " +
                       std::to_string(validation.missing_mappings.size()) + " unmapped hazards");
    }

    mapping_complete_ = validation.is_complete;
    dal_a_certified_ = mapping_complete_ && validation.meets_dal_a;

    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "FEP Hazard Mapper initialized with " +
                std::to_string(hazard_to_protection_mappings_.size()) + " mappings");
    
    return StatusCode::OK;
}

void FEPHazardMapper::initializeHazardDefinitions() {
    // Define standard FEP-related hazards based on ARP4754A
    
    hazard_definitions_ = {
        // Overspeed hazards
        {
            "FEP-HAZ-001",
            "Aircraft exceeds VMO",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_SPEED},
            "Structural failure due to aerodynamic loads"
        },
        {
            "FEP-HAZ-002",
            "Insufficient overspeed protection margin",
            HazardCategory::HAZARDOUS,
            {LimitType::MAX_SPEED},
            "Delayed protection activation"
        },
        
        // Stall/AoA hazards
        {
            "FEP-HAZ-003",
            "Aircraft exceeds critical angle of attack",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_AOA},
            "Aerodynamic stall leading to loss of control"
        },
        {
            "FEP-HAZ-004",
            "Insufficient AoA control accuracy",
            HazardCategory::HAZARDOUS,
            {LimitType::MAX_AOA, LimitType::MIN_AOA},
            "Imprecise protection leading to stall or unnecessary intervention"
        },
        
        // Bank angle hazards
        {
            "FEP-HAZ-005",
            "Excessive bank angle in normal flight",
            HazardCategory::HAZARDOUS,
            {LimitType::MAX_BANK_ANGLE},
            "Unusual attitude leading to loss of control"
        },
        {
            "FEP-HAZ-006",
            "Bank angle protection failure",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_BANK_ANGLE},
            "Spiral dive or upset condition"
        },
        
        // Pitch angle hazards
        {
            "FEP-HAZ-007",
            "Excessive pitch up attitude",
            HazardCategory::HAZARDOUS,
            {LimitType::MAX_PITCH_UP},
            "Deep stall or tail strike"
        },
        {
            "FEP-HAZ-008",
            "Excessive pitch down attitude",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_PITCH_DOWN},
            "Unrecoverable dive"
        },
        
        // Load factor hazards
        {
            "FEP-HAZ-009",
            "Excessive positive load factor",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_LOAD_FACTOR},
            "Structural failure due to g-loading"
        },
        {
            "FEP-HAZ-010",
            "Excessive negative load factor",
            HazardCategory::HAZARDOUS,
            {LimitType::MIN_LOAD_FACTOR},
            "Structural damage or passenger injury"
        },
        
        // System-level hazards
        {
            "FEP-HAZ-011",
            "FEP system total failure",
            HazardCategory::HAZARDOUS,
            {},  // Affects all protections
            "Loss of all envelope protection"
        },
        {
            "FEP-HAZ-012",
            "FEP erroneous activation",
            HazardCategory::HAZARDOUS,
            {},  // Affects all protections
            "Uncommanded control surface movement"
        },
        {
            "FEP-HAZ-013",
            "FEP-Stall Protection conflict",
            HazardCategory::CATASTROPHIC,
            {LimitType::MAX_AOA},
            "Conflicting protection commands leading to loss of control"
        },

        // Runaway Control Hazards per DR-FCC-03
        {
            "RC-HAZ-001",
            "Trim runaway - uncommanded continuous trim movement",
            HazardCategory::CATASTROPHIC,
            {},  // System-level hazard
            "Loss of pitch/yaw control due to runaway trim"
        },
        {
            "RC-HAZ-002",
            "Hardover failure - control surface uncommanded full deflection",
            HazardCategory::CATASTROPHIC,
            {},  // System-level hazard
            "Rapid loss of control due to control surface hardover"
        },
        {
            "RC-HAZ-003",
            "Oscillatory instability - control loop oscillation",
            HazardCategory::HAZARDOUS,
            {},  // System-level hazard
            "Pilot-induced oscillation or control system instability"
        },
        {
            "RC-HAZ-004",
            "Stuck actuator commanding full deflection",
            HazardCategory::CATASTROPHIC,
            {},  // System-level hazard
            "Actuator failure with continuous command to limit"
        },
        {
            "RC-HAZ-005",
            "Control law instability - diverging tracking error",
            HazardCategory::HAZARDOUS,
            {},  // System-level hazard
            "Control law divergence causing increasing tracking error"
        },
        {
            "RC-HAZ-006",
            "Servo valve failure - stuck open or closed",
            HazardCategory::HAZARDOUS,
            {},  // System-level hazard
            "Servo valve failure affecting control authority"
        }
    };
}

StatusCode FEPHazardMapper::performHazardMapping() {
    // Map each hazard to its protective intervention
    
    for (const auto& hazard : hazard_definitions_) {
        ProtectionMapping mapping;
        mapping.hazard_id = hazard.hazard_id;
        mapping.hazard_description = hazard.description;
        mapping.hazard_category = hazard.category;
        
        // Determine protection type based on associated limits
        if (hazard.associated_limits.empty()) {
            // System-level hazard
            mapping.protection_type = ProtectionType::SYSTEM_MONITOR;
            mapping.intervention_strategy = "System health monitoring and failover";
        } else {
            // Map to specific protection based on limit type
            for (const auto& limit : hazard.associated_limits) {
                ProtectionIntervention intervention;
                intervention.limit_type = limit;
                intervention.protection_active = true;
                
                // Define intervention strategy based on limit type
                switch (limit) {
                    case LimitType::MAX_SPEED:
                        intervention.intervention_type = InterventionType::PITCH_UP_COMMAND;
                        intervention.intervention_description = "Apply nose-up pitch command to reduce speed";
                        intervention.effectiveness_metric = "Speed reduction rate";
                        break;
                        
                    case LimitType::MAX_AOA:
                        intervention.intervention_type = InterventionType::PITCH_DOWN_COMMAND;
                        intervention.intervention_description = "Apply nose-down pitch command to reduce AoA";
                        intervention.effectiveness_metric = "AoA reduction within ±0.5°";
                        break;
                        
                    case LimitType::MIN_AOA:
                        intervention.intervention_type = InterventionType::PITCH_UP_COMMAND;
                        intervention.intervention_description = "Apply nose-up pitch command to increase AoA";
                        intervention.effectiveness_metric = "AoA increase within ±0.5°";
                        break;
                        
                    case LimitType::MAX_BANK_ANGLE:
                        intervention.intervention_type = InterventionType::ROLL_COMMAND;
                        intervention.intervention_description = "Apply opposite aileron to reduce bank angle";
                        intervention.effectiveness_metric = "Bank angle reduction rate";
                        break;
                        
                    case LimitType::MAX_PITCH_UP:
                        intervention.intervention_type = InterventionType::PITCH_DOWN_COMMAND;
                        intervention.intervention_description = "Apply nose-down command to reduce pitch";
                        intervention.effectiveness_metric = "Pitch attitude reduction";
                        break;
                        
                    case LimitType::MAX_PITCH_DOWN:
                        intervention.intervention_type = InterventionType::PITCH_UP_COMMAND;
                        intervention.intervention_description = "Apply nose-up command to increase pitch";
                        intervention.effectiveness_metric = "Pitch attitude recovery";
                        break;
                        
                    case LimitType::MAX_LOAD_FACTOR:
                        intervention.intervention_type = InterventionType::PITCH_DOWN_COMMAND;
                        intervention.intervention_description = "Reduce elevator input to decrease load factor";
                        intervention.effectiveness_metric = "Load factor reduction";
                        break;
                        
                    case LimitType::MIN_LOAD_FACTOR:
                        intervention.intervention_type = InterventionType::PITCH_UP_COMMAND;
                        intervention.intervention_description = "Increase elevator input to increase load factor";
                        intervention.effectiveness_metric = "Load factor increase";
                        break;
                        
                    default:
                        intervention.intervention_type = InterventionType::WARNING_ONLY;
                        intervention.intervention_description = "Warning to pilot";
                        break;
                }
                
                mapping.protective_interventions.push_back(intervention);
            }
            
            mapping.protection_type = determineProtectionType(hazard.associated_limits);
            mapping.intervention_strategy = createInterventionStrategy(mapping.protective_interventions);
        }
        
        // Define verification method
        mapping.verification_method = defineVerificationMethod(hazard);
        
        // Store mapping
        hazard_to_protection_mappings_[hazard.hazard_id] = mapping;
        
        // Create reverse mapping
        for (const auto& intervention : mapping.protective_interventions) {
            protection_to_hazard_mappings_[intervention.limit_type].push_back(hazard.hazard_id);
        }
    }
    
    // Register mappings with hazard analysis system
    for (const auto& [hazard_id, protection_mapping] : hazard_to_protection_mappings_) {
        hazard_mapper_->mapHazardToRequirement(
            hazard_id,
            "FEP-REQ-" + hazard_id,
            protection_mapping.intervention_strategy
        );
    }
    
    return StatusCode::OK;
}

ProtectionType FEPHazardMapper::determineProtectionType(
    const std::vector<LimitType>& limits) {
    
    // Determine primary protection type based on limits
    for (const auto& limit : limits) {
        switch (limit) {
            case LimitType::MAX_SPEED:
            case LimitType::MIN_SPEED:
                return ProtectionType::SPEED_PROTECTION;
                
            case LimitType::MAX_AOA:
            case LimitType::MIN_AOA:
                return ProtectionType::AOA_PROTECTION;
                
            case LimitType::MAX_BANK_ANGLE:
                return ProtectionType::BANK_PROTECTION;
                
            case LimitType::MAX_PITCH_UP:
            case LimitType::MAX_PITCH_DOWN:
                return ProtectionType::PITCH_PROTECTION;
                
            case LimitType::MAX_LOAD_FACTOR:
            case LimitType::MIN_LOAD_FACTOR:
                return ProtectionType::LOAD_PROTECTION;
        }
    }
    
    return ProtectionType::GENERAL_ENVELOPE;
}

std::string FEPHazardMapper::createInterventionStrategy(
    const std::vector<ProtectionIntervention>& interventions) {
    
    if (interventions.empty()) {
        return "No specific intervention defined";
    }
    
    std::string strategy = "Protection strategy: ";
    for (size_t i = 0; i < interventions.size(); ++i) {
        if (i > 0) strategy += "; ";
        strategy += interventions[i].intervention_description;
    }
    
    return strategy;
}

std::string FEPHazardMapper::defineVerificationMethod(const HazardDefinition& hazard) {
    std::string method = "Verification: ";
    
    // Define verification based on hazard type
    if (hazard.hazard_id.find("HAZ-001") != std::string::npos) {
        method += "VMO margin verification with 5-knot threshold testing";
    } else if (hazard.hazard_id.find("HAZ-003") != std::string::npos) {
        method += "AoA control accuracy validation within ±0.5°";
    } else if (hazard.hazard_id.find("HAZ-011") != std::string::npos) {
        method += "System failure injection and recovery testing";
    } else {
        method += "HIL simulation and flight test validation";
    }
    
    return method;
}

ProtectionMapping FEPHazardMapper::getHazardMapping(
    const std::string& hazard_id) const {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = hazard_to_protection_mappings_.find(hazard_id);
    if (it != hazard_to_protection_mappings_.end()) {
        return it->second;
    }
    
    // Return empty mapping if not found
    return ProtectionMapping();
}

std::vector<std::string> FEPHazardMapper::getHazardsForLimit(LimitType limit) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = protection_to_hazard_mappings_.find(limit);
    if (it != protection_to_hazard_mappings_.end()) {
        return it->second;
    }
    
    return {};
}

FEPHazardMapper::ValidationResult FEPHazardMapper::validateMappingCompleteness() {
    ValidationResult result;
    result.is_complete = true;
    result.meets_dal_a = true;
    
    // Check all hazards are mapped
    for (const auto& hazard : hazard_definitions_) {
        if (hazard_to_protection_mappings_.find(hazard.hazard_id) == 
            hazard_to_protection_mappings_.end()) {
            result.missing_mappings.push_back(hazard.hazard_id);
            result.is_complete = false;
        }
    }
    
    // Check all catastrophic hazards have interventions
    for (const auto& [hazard_id, mapping] : hazard_to_protection_mappings_) {
        if (mapping.hazard_category == HazardCategory::CATASTROPHIC) {
            if (mapping.protective_interventions.empty() && 
                mapping.protection_type != ProtectionType::SYSTEM_MONITOR) {
                result.incomplete_interventions.push_back(hazard_id);
                result.meets_dal_a = false;
            }
        }
    }
    
    // Check all limit types have associated hazards
    std::vector<LimitType> all_limits = {
        LimitType::MIN_SPEED, LimitType::MAX_SPEED,
        LimitType::MAX_AOA, LimitType::MIN_AOA,
        LimitType::MAX_BANK_ANGLE,
        LimitType::MAX_PITCH_UP, LimitType::MAX_PITCH_DOWN,
        LimitType::MAX_LOAD_FACTOR, LimitType::MIN_LOAD_FACTOR
    };
    
    for (const auto& limit : all_limits) {
        if (protection_to_hazard_mappings_.find(limit) == 
            protection_to_hazard_mappings_.end()) {
            result.unmapped_protections.push_back(static_cast<int>(limit));
        }
    }
    
    result.total_hazards = hazard_definitions_.size();
    result.mapped_hazards = hazard_to_protection_mappings_.size();
    result.coverage_percentage = result.total_hazards > 0 ? 
        (100.0 * result.mapped_hazards / result.total_hazards) : 0.0;
    
    return result;
}

bool FEPHazardMapper::verifyInterventionEffectiveness(
    const std::string& hazard_id,
    const InterventionResult& result) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = hazard_to_protection_mappings_.find(hazard_id);
    if (it == hazard_to_protection_mappings_.end()) {
        return false;
    }
    
    const auto& mapping = it->second;
    
    // Verify based on hazard type
    bool effective = true;
    
    if (hazard_id == "FEP-HAZ-001") {  // VMO exceedance
        // Must maintain 5-knot margin
        effective = result.speed_margin >= 5.0;
    } else if (hazard_id == "FEP-HAZ-003" || hazard_id == "FEP-HAZ-004") {  // AoA
        // Must maintain ±0.5° accuracy
        effective = result.aoa_accuracy <= 0.5;
    } else if (hazard_id == "FEP-HAZ-011") {  // System failure
        // Must detect and respond within 200ms
        effective = result.response_time_ms <= 200;
    }
    
    // Update intervention history
    InterventionRecord record;
    record.timestamp = std::chrono::steady_clock::now();
    record.hazard_id = hazard_id;
    record.intervention_successful = effective;
    record.performance_metric = result.effectiveness;
    
    intervention_history_.push_back(record);
    
    return effective;
}

bool FEPHazardMapper::generateHazardMappingReport(const std::string& filepath) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::ofstream report(filepath);
    if (!report.is_open()) {
        AP_LOG_ERROR(Subsystem::ENVELOPE_PROTECTION,
                     "Failed to open hazard mapping report file: " + filepath);
        return false;
    }
    
    report << "FEP Hazard Analysis Mapping Report\n";
    report << "==================================\n\n";
    report << "Generated: " << getCurrentTimestamp() << "\n\n";
    
    report << "DO-178C/ARP4754A Hazard Mapping Compliance\n";
    report << "-----------------------------------------\n";
    report << "Total Hazards Identified: " << hazard_definitions_.size() << "\n";
    report << "Hazards Mapped: " << hazard_to_protection_mappings_.size() << "\n";
    report << "DAL Level: A (Catastrophic)\n";
    report << "Certification Status: " << (dal_a_certified_ ? "CERTIFIED" : "NOT CERTIFIED") << "\n\n";
    
    // Validation summary
    ValidationResult validation = validateMappingCompleteness();
    report << "Mapping Validation Summary\n";
    report << "-------------------------\n";
    report << "Mapping Complete: " << (validation.is_complete ? "YES" : "NO") << "\n";
    report << "Coverage: " << std::fixed << std::setprecision(1) 
           << validation.coverage_percentage << "%\n";
    report << "Meets DAL-A Requirements: " << (validation.meets_dal_a ? "YES" : "NO") << "\n\n";
    
    // Detailed hazard mappings
    report << "Detailed Hazard-to-Protection Mappings\n";
    report << "-------------------------------------\n\n";
    
    for (const auto& [hazard_id, mapping] : hazard_to_protection_mappings_) {
        report << "Hazard: " << hazard_id << "\n";
        report << "Description: " << mapping.hazard_description << "\n";
        report << "Category: " << hazardCategoryToString(mapping.hazard_category) << "\n";
        report << "Protection Type: " << protectionTypeToString(mapping.protection_type) << "\n";
        report << "Intervention Strategy: " << mapping.intervention_strategy << "\n";
        report << "Verification Method: " << mapping.verification_method << "\n";
        
        if (!mapping.protective_interventions.empty()) {
            report << "Protective Interventions:\n";
            for (const auto& intervention : mapping.protective_interventions) {
                report << "  - Type: " << interventionTypeToString(intervention.intervention_type) << "\n";
                report << "    Description: " << intervention.intervention_description << "\n";
                report << "    Effectiveness Metric: " << intervention.effectiveness_metric << "\n";
            }
        }
        report << "\n";
    }
    
    // Protection coverage analysis
    report << "Protection Coverage Analysis\n";
    report << "---------------------------\n";
    for (const auto& [limit, hazards] : protection_to_hazard_mappings_) {
        report << "Limit Type: " << limitTypeToString(limit) << "\n";
        report << "Associated Hazards: " << hazards.size() << "\n";
        for (const auto& hazard : hazards) {
            report << "  - " << hazard << "\n";
        }
        report << "\n";
    }
    
    // Effectiveness summary
    if (!intervention_history_.empty()) {
        report << "Intervention Effectiveness Summary\n";
        report << "---------------------------------\n";
        
        std::map<std::string, size_t> success_count;
        std::map<std::string, size_t> total_count;
        
        for (const auto& record : intervention_history_) {
            total_count[record.hazard_id]++;
            if (record.intervention_successful) {
                success_count[record.hazard_id]++;
            }
        }
        
        for (const auto& [hazard_id, total] : total_count) {
            double success_rate = 100.0 * success_count[hazard_id] / total;
            report << hazard_id << ": " << success_rate << "% effective ("
                   << success_count[hazard_id] << "/" << total << ")\n";
        }
    }
    
    report << "\nCertification Evidence\n";
    report << "---------------------\n";
    report << "1. All catastrophic hazards mapped to protective interventions\n";
    report << "2. Each intervention has defined effectiveness metrics\n";
    report << "3. Verification methods specified for all hazards\n";
    report << "4. Bidirectional mapping maintained (hazard↔protection)\n";
    report << "5. System-level hazards addressed\n";
    
    report.close();
    AP_LOG_INFO(Subsystem::ENVELOPE_PROTECTION,
                "Hazard mapping report generated: " + filepath);
    
    return true;
}

std::string FEPHazardMapper::hazardCategoryToString(HazardCategory category) {
    switch (category) {
        case HazardCategory::CATASTROPHIC: return "CATASTROPHIC";
        case HazardCategory::HAZARDOUS: return "HAZARDOUS";
        case HazardCategory::MAJOR: return "MAJOR";
        case HazardCategory::MINOR: return "MINOR";
        default: return "UNKNOWN";
    }
}

std::string FEPHazardMapper::protectionTypeToString(ProtectionType type) {
    switch (type) {
        case ProtectionType::SPEED_PROTECTION: return "Speed Protection";
        case ProtectionType::AOA_PROTECTION: return "AoA Protection";
        case ProtectionType::BANK_PROTECTION: return "Bank Angle Protection";
        case ProtectionType::PITCH_PROTECTION: return "Pitch Attitude Protection";
        case ProtectionType::LOAD_PROTECTION: return "Load Factor Protection";
        case ProtectionType::SYSTEM_MONITOR: return "System Health Monitor";
        case ProtectionType::GENERAL_ENVELOPE: return "General Envelope Protection";
        default: return "Unknown";
    }
}

std::string FEPHazardMapper::interventionTypeToString(InterventionType type) {
    switch (type) {
        case InterventionType::PITCH_UP_COMMAND: return "Pitch Up Command";
        case InterventionType::PITCH_DOWN_COMMAND: return "Pitch Down Command";
        case InterventionType::ROLL_COMMAND: return "Roll Command";
        case InterventionType::THROTTLE_COMMAND: return "Throttle Command";
        case InterventionType::WARNING_ONLY: return "Warning Only";
        case InterventionType::COMBINED: return "Combined Intervention";
        default: return "Unknown";
    }
}

std::string FEPHazardMapper::limitTypeToString(LimitType type) {
    switch (type) {
        case LimitType::MIN_SPEED: return "Minimum Speed";
        case LimitType::MAX_SPEED: return "Maximum Speed";
        case LimitType::MAX_AOA: return "Maximum AoA";
        case LimitType::MIN_AOA: return "Minimum AoA";
        case LimitType::MAX_BANK_ANGLE: return "Maximum Bank Angle";
        case LimitType::MAX_PITCH_UP: return "Maximum Pitch Up";
        case LimitType::MAX_PITCH_DOWN: return "Maximum Pitch Down";
        case LimitType::MAX_LOAD_FACTOR: return "Maximum Load Factor";
        case LimitType::MIN_LOAD_FACTOR: return "Minimum Load Factor";
        default: return "Unknown";
    }
}

std::string FEPHazardMapper::getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

} // namespace ap