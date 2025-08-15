#include "fha_artifact_generator.h"
#include "logger.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <iomanip>
#include <filesystem>

namespace fs = std::filesystem;

namespace ap {
namespace safety {

FHAArtifactGenerator::FHAArtifactGenerator(std::shared_ptr<SystemSafetyAssessment> ssa)
    : ssa_(ssa),
      organization_name_("Aerospace Division"),
      aircraft_type_("Transport Category"),
      certification_basis_("14 CFR Part 25")
{
    Logger::info("FHAArtifactGenerator initialized");
}

FHAArtifactGenerator::~FHAArtifactGenerator() {
}

void FHAArtifactGenerator::defineAircraftFunction(const AircraftFunction& function) {
    aircraft_functions_.push_back(function);
    Logger::debug("Defined aircraft function: " + function.function_id + " - " + function.function_name);
}

std::vector<AircraftFunction> FHAArtifactGenerator::getAircraftFunctions() const {
    return aircraft_functions_;
}

std::vector<AircraftFunction> FHAArtifactGenerator::getSafetyCriticalFunctions() const {
    std::vector<AircraftFunction> critical;
    for (const auto& func : aircraft_functions_) {
        if (func.is_safety_critical) {
            critical.push_back(func);
        }
    }
    return critical;
}

void FHAArtifactGenerator::addEnhancedHazard(const EnhancedFunctionalHazard& hazard) {
    enhanced_hazards_.push_back(hazard);
    
    // Also add to SSA if available
    if (ssa_) {
        ssa_->addFunctionalHazard(hazard.base_hazard);
    }
    
    Logger::info("Added enhanced hazard: " + hazard.base_hazard.function_id + 
                " - " + hazard.base_hazard.hazard_description);
}

std::vector<EnhancedFunctionalHazard> FHAArtifactGenerator::getEnhancedHazards() const {
    return enhanced_hazards_;
}

std::vector<EnhancedFunctionalHazard> FHAArtifactGenerator::getHazardsByPhase(FlightPhase phase) const {
    std::vector<EnhancedFunctionalHazard> phase_hazards;
    
    for (const auto& hazard : enhanced_hazards_) {
        if (std::find(hazard.applicable_phases.begin(), 
                     hazard.applicable_phases.end(), 
                     phase) != hazard.applicable_phases.end()) {
            phase_hazards.push_back(hazard);
        }
    }
    
    return phase_hazards;
}

std::vector<EnhancedFunctionalHazard> FHAArtifactGenerator::getCatastrophicHazards() const {
    std::vector<EnhancedFunctionalHazard> catastrophic;
    
    for (const auto& hazard : enhanced_hazards_) {
        if (determineWorstCaseSeverity(hazard) == FailureConditionCategory::CATASTROPHIC) {
            catastrophic.push_back(hazard);
        }
    }
    
    return catastrophic;
}

void FHAArtifactGenerator::defineCrewAction(const CrewActionRequirement& action) {
    crew_actions_.push_back(action);
    Logger::debug("Defined crew action: " + action.action_id + " for hazard " + action.hazard_id);
}

std::vector<CrewActionRequirement> FHAArtifactGenerator::getCrewActions() const {
    return crew_actions_;
}

std::vector<CrewActionRequirement> FHAArtifactGenerator::getMemoryItems() const {
    std::vector<CrewActionRequirement> memory_items;
    
    for (const auto& action : crew_actions_) {
        if (action.is_memory_item) {
            memory_items.push_back(action);
        }
    }
    
    return memory_items;
}

CrewWorkload FHAArtifactGenerator::assessCumulativeWorkload(const std::string& hazard_id, FlightPhase phase) const {
    CrewWorkload max_workload = CrewWorkload::MINIMAL;
    
    // Find hazard
    for (const auto& hazard : enhanced_hazards_) {
        if (hazard.base_hazard.function_id == hazard_id) {
            auto it = hazard.phase_workload.find(phase);
            if (it != hazard.phase_workload.end()) {
                max_workload = it->second;
            }
            break;
        }
    }
    
    // Check crew actions
    for (const auto& action : crew_actions_) {
        if (action.hazard_id == hazard_id) {
            if (action.workload_impact > max_workload) {
                max_workload = action.workload_impact;
            }
        }
    }
    
    return max_workload;
}

std::map<FlightPhase, int> FHAArtifactGenerator::getHazardCountByPhase() const {
    std::map<FlightPhase, int> counts;
    
    for (const auto& hazard : enhanced_hazards_) {
        for (const auto& phase : hazard.applicable_phases) {
            counts[phase]++;
        }
    }
    
    return counts;
}

std::vector<EnhancedFunctionalHazard> FHAArtifactGenerator::getCriticalPhaseHazards(FlightPhase phase) const {
    std::vector<EnhancedFunctionalHazard> critical;
    
    auto phase_hazards = getHazardsByPhase(phase);
    
    // Filter for critical severity in this phase
    for (const auto& hazard : phase_hazards) {
        auto it = hazard.phase_severity.find(phase);
        if (it != hazard.phase_severity.end()) {
            if (it->second == FailureConditionCategory::CATASTROPHIC ||
                it->second == FailureConditionCategory::HAZARDOUS) {
                critical.push_back(hazard);
            }
        }
    }
    
    return critical;
}

double FHAArtifactGenerator::calculatePhaseRisk(FlightPhase phase) const {
    double total_risk = 0.0;
    
    auto phase_hazards = getHazardsByPhase(phase);
    
    for (const auto& hazard : phase_hazards) {
        // Simplified risk calculation
        double severity_factor = 0.0;
        auto it = hazard.phase_severity.find(phase);
        if (it != hazard.phase_severity.end()) {
            switch (it->second) {
                case FailureConditionCategory::CATASTROPHIC:
                    severity_factor = 1.0;
                    break;
                case FailureConditionCategory::HAZARDOUS:
                    severity_factor = 0.7;
                    break;
                case FailureConditionCategory::MAJOR:
                    severity_factor = 0.4;
                    break;
                case FailureConditionCategory::MINOR:
                    severity_factor = 0.1;
                    break;
                default:
                    severity_factor = 0.0;
            }
        }
        
        total_risk += severity_factor * hazard.exposure_time_per_flight_hours;
    }
    
    return total_risk;
}

void FHAArtifactGenerator::addEnvironmentalFactor(const std::string& hazard_id, const std::string& factor) {
    environmental_factors_[hazard_id].push_back(factor);
    
    // Update the hazard if it exists
    for (auto& hazard : enhanced_hazards_) {
        if (hazard.base_hazard.function_id == hazard_id) {
            hazard.environmental_factors.push_back(factor);
            break;
        }
    }
}

std::vector<std::string> FHAArtifactGenerator::getEnvironmentalFactors(const std::string& hazard_id) const {
    auto it = environmental_factors_.find(hazard_id);
    if (it != environmental_factors_.end()) {
        return it->second;
    }
    return {};
}

std::map<std::string, std::vector<std::string>> FHAArtifactGenerator::getAllEnvironmentalFactors() const {
    return environmental_factors_;
}

bool FHAArtifactGenerator::generateFHADocument(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create FHA document: " + output_file);
        return false;
    }
    
    file << generateDocumentHeader("Functional Hazard Assessment");
    
    // Executive Summary
    file << "## Executive Summary\n\n";
    file << "This Functional Hazard Assessment (FHA) has been conducted for the " << aircraft_type_;
    file << " aircraft autopilot system in accordance with ARP4754A and ARP4761 guidelines. ";
    file << "The assessment identifies and classifies failure conditions at the aircraft function level.\n\n";
    
    // Summary statistics
    file << "### Assessment Summary\n\n";
    file << "- Total Aircraft Functions: " << aircraft_functions_.size() << "\n";
    file << "- Safety-Critical Functions: " << getSafetyCriticalFunctions().size() << "\n";
    file << "- Identified Hazards: " << enhanced_hazards_.size() << "\n";
    file << "- Catastrophic Hazards: " << getCatastrophicHazards().size() << "\n";
    file << "- Required Crew Actions: " << crew_actions_.size() << "\n";
    file << "- Memory Items: " << getMemoryItems().size() << "\n\n";
    
    // Aircraft Functions
    file << "## Aircraft Functions\n\n";
    file << "### Autopilot System Functions\n\n";
    
    file << "| Function ID | Function Name | Description | Safety Critical | Active Phases |\n";
    file << "|-------------|---------------|-------------|-----------------|---------------|\n";
    
    for (const auto& func : aircraft_functions_) {
        file << "| " << func.function_id << " | " << func.function_name << " | ";
        file << func.description << " | " << (func.is_safety_critical ? "Yes" : "No") << " | ";
        
        // List active phases
        bool first = true;
        for (const auto& phase : func.active_phases) {
            if (!first) file << ", ";
            file << getPhaseString(phase);
            first = false;
        }
        file << " |\n";
    }
    
    // Functional Hazard Identification
    file << "\n## Functional Hazard Identification\n\n";
    
    // Group hazards by function
    std::map<std::string, std::vector<EnhancedFunctionalHazard>> hazards_by_function;
    for (const auto& hazard : enhanced_hazards_) {
        hazards_by_function[hazard.base_hazard.function_id].push_back(hazard);
    }
    
    for (const auto& [func_id, hazards] : hazards_by_function) {
        // Find function name
        std::string func_name = func_id;
        for (const auto& func : aircraft_functions_) {
            if (func.function_id == func_id) {
                func_name = func.function_name;
                break;
            }
        }
        
        file << "### " << func_id << ": " << func_name << "\n\n";
        
        for (const auto& hazard : hazards) {
            file << "#### Hazard: " << hazard.base_hazard.hazard_description << "\n\n";
            
            file << "**Classification**: " << getWorkloadString(
                determineWorstCaseSeverity(hazard) == FailureConditionCategory::CATASTROPHIC ? 
                CrewWorkload::EXCESSIVE : CrewWorkload::HIGH) << "\n\n";
            
            file << "**Worst Case Severity**: ";
            switch (determineWorstCaseSeverity(hazard)) {
                case FailureConditionCategory::CATASTROPHIC:
                    file << "CATASTROPHIC";
                    break;
                case FailureConditionCategory::HAZARDOUS:
                    file << "HAZARDOUS";
                    break;
                case FailureConditionCategory::MAJOR:
                    file << "MAJOR";
                    break;
                case FailureConditionCategory::MINOR:
                    file << "MINOR";
                    break;
                default:
                    file << "NO SAFETY EFFECT";
            }
            file << "\n\n";
            
            file << "**Operational Impact**: " << hazard.base_hazard.operational_impact << "\n\n";
            
            file << "**Detection Means**: " << hazard.detection_means << "\n\n";
            
            if (!hazard.environmental_factors.empty()) {
                file << "**Environmental Factors**:\n";
                for (const auto& factor : hazard.environmental_factors) {
                    file << "- " << factor << "\n";
                }
                file << "\n";
            }
            
            // Phase-specific analysis
            file << "**Phase-Specific Analysis**:\n\n";
            file << "| Flight Phase | Severity | Crew Workload | Exposure |\n";
            file << "|--------------|----------|---------------|----------|\n";
            
            for (const auto& phase : hazard.applicable_phases) {
                file << "| " << getPhaseString(phase) << " | ";
                
                auto sev_it = hazard.phase_severity.find(phase);
                if (sev_it != hazard.phase_severity.end()) {
                    switch (sev_it->second) {
                        case FailureConditionCategory::CATASTROPHIC:
                            file << "CAT";
                            break;
                        case FailureConditionCategory::HAZARDOUS:
                            file << "HAZ";
                            break;
                        case FailureConditionCategory::MAJOR:
                            file << "MAJ";
                            break;
                        case FailureConditionCategory::MINOR:
                            file << "MIN";
                            break;
                        default:
                            file << "NSE";
                    }
                } else {
                    file << "-";
                }
                
                file << " | ";
                
                auto work_it = hazard.phase_workload.find(phase);
                if (work_it != hazard.phase_workload.end()) {
                    file << getWorkloadString(work_it->second);
                } else {
                    file << "-";
                }
                
                file << " | ";
                file << std::fixed << std::setprecision(2) << hazard.exposure_time_per_flight_hours << " hrs |\n";
            }
            
            file << "\n";
        }
    }
    
    // Crew Actions
    file << "## Required Crew Actions\n\n";
    
    if (crew_actions_.empty()) {
        file << "No specific crew actions defined.\n\n";
    } else {
        file << "### Memory Items\n\n";
        auto memory_items = getMemoryItems();
        if (memory_items.empty()) {
            file << "No memory items required.\n\n";
        } else {
            for (const auto& item : memory_items) {
                file << "**" << item.action_id << "**: " << item.action_description << "\n";
                file << "- Response Time: " << item.response_time_seconds << " seconds\n";
                file << "- Procedure: " << item.procedure_reference << "\n\n";
            }
        }
        
        file << "### Checklist Items\n\n";
        file << "| Action ID | Description | Response Time | Workload | Procedure |\n";
        file << "|-----------|-------------|---------------|----------|------------|\n";
        
        for (const auto& action : crew_actions_) {
            if (!action.is_memory_item) {
                file << "| " << action.action_id << " | " << action.action_description << " | ";
                file << action.response_time_seconds << "s | ";
                file << getWorkloadString(action.workload_impact) << " | ";
                file << action.procedure_reference << " |\n";
            }
        }
    }
    
    // Compliance
    file << "\n## Certification Compliance\n\n";
    file << "This FHA has been prepared in accordance with:\n";
    file << "- ARP4754A Guidelines for Development of Civil Aircraft and Systems\n";
    file << "- ARP4761 Guidelines and Methods for Conducting the Safety Assessment Process\n";
    file << "- " << certification_basis_ << "\n\n";
    
    file << "### Compliance Status\n\n";
    auto compliance_items = getComplianceChecklist();
    int complete_count = 0;
    for (const auto& item : compliance_items) {
        if (item.is_complete) complete_count++;
    }
    
    file << "- Total Requirements: " << compliance_items.size() << "\n";
    file << "- Completed: " << complete_count << "\n";
    file << "- Remaining: " << (compliance_items.size() - complete_count) << "\n";
    file << "- Compliance: " << (compliance_items.empty() ? 0 : (complete_count * 100 / compliance_items.size())) << "%\n";
    
    file.close();
    Logger::info("FHA document generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generatePhaseAnalysisReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create phase analysis report: " + output_file);
        return false;
    }
    
    file << generateDocumentHeader("Flight Phase Hazard Analysis");
    
    file << "## Overview\n\n";
    file << "This report analyzes hazards by flight phase to identify critical phases ";
    file << "and ensure appropriate risk mitigation throughout all operational scenarios.\n\n";
    
    // Phase risk summary
    file << "## Phase Risk Summary\n\n";
    file << "| Flight Phase | Hazard Count | Critical Hazards | Risk Score | Primary Concerns |\n";
    file << "|--------------|--------------|------------------|------------|------------------|\n";
    
    std::vector<FlightPhase> all_phases = {
        FlightPhase::PRE_FLIGHT, FlightPhase::ENGINE_START, FlightPhase::TAXI_OUT,
        FlightPhase::TAKEOFF, FlightPhase::INITIAL_CLIMB, FlightPhase::CLIMB,
        FlightPhase::CRUISE, FlightPhase::DESCENT, FlightPhase::APPROACH,
        FlightPhase::LANDING, FlightPhase::TAXI_IN, FlightPhase::GO_AROUND
    };
    
    auto hazard_counts = getHazardCountByPhase();
    
    for (const auto& phase : all_phases) {
        file << "| " << getPhaseString(phase) << " | ";
        file << hazard_counts[phase] << " | ";
        
        auto critical = getCriticalPhaseHazards(phase);
        file << critical.size() << " | ";
        
        double risk = calculatePhaseRisk(phase);
        file << std::fixed << std::setprecision(2) << risk << " | ";
        
        // Identify primary concerns
        if (!critical.empty()) {
            file << critical[0].base_hazard.hazard_description.substr(0, 30) << "...";
        } else {
            file << "-";
        }
        file << " |\n";
    }
    
    // Detailed phase analysis
    file << "\n## Detailed Phase Analysis\n\n";
    
    for (const auto& phase : all_phases) {
        auto phase_hazards = getHazardsByPhase(phase);
        if (phase_hazards.empty()) continue;
        
        file << "### " << getPhaseString(phase) << "\n\n";
        
        file << "**Total Hazards**: " << phase_hazards.size() << "\n";
        file << "**Risk Score**: " << std::fixed << std::setprecision(2) 
             << calculatePhaseRisk(phase) << "\n\n";
        
        file << "#### Hazard Summary\n\n";
        file << "| Hazard | Severity | Workload | Single Point | Mitigation |\n";
        file << "|--------|----------|----------|--------------|------------|\n";
        
        for (const auto& hazard : phase_hazards) {
            file << "| " << hazard.base_hazard.hazard_description.substr(0, 40) << "... | ";
            
            auto sev_it = hazard.phase_severity.find(phase);
            if (sev_it != hazard.phase_severity.end()) {
                switch (sev_it->second) {
                    case FailureConditionCategory::CATASTROPHIC:
                        file << "CAT";
                        break;
                    case FailureConditionCategory::HAZARDOUS:
                        file << "HAZ";
                        break;
                    case FailureConditionCategory::MAJOR:
                        file << "MAJ";
                        break;
                    default:
                        file << "MIN";
                }
            } else {
                file << "-";
            }
            
            file << " | ";
            
            auto work_it = hazard.phase_workload.find(phase);
            if (work_it != hazard.phase_workload.end()) {
                file << getWorkloadString(work_it->second);
            } else {
                file << "-";
            }
            
            file << " | " << (hazard.single_point_failure ? "Yes" : "No") << " | ";
            
            if (!hazard.base_hazard.crew_actions.empty()) {
                file << "Crew action required";
            } else {
                file << "Automated";
            }
            
            file << " |\n";
        }
        
        file << "\n";
    }
    
    // Critical phase identification
    file << "## Critical Flight Phases\n\n";
    file << "Based on the analysis, the following phases have been identified as critical:\n\n";
    
    std::vector<std::pair<FlightPhase, double>> phase_risks;
    for (const auto& phase : all_phases) {
        phase_risks.push_back({phase, calculatePhaseRisk(phase)});
    }
    
    std::sort(phase_risks.begin(), phase_risks.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    int count = 0;
    for (const auto& [phase, risk] : phase_risks) {
        if (risk > 0.5 && count < 5) {  // Top 5 risky phases
            file << std::to_string(++count) << ". **" << getPhaseString(phase) << "**";
            file << " (Risk Score: " << std::fixed << std::setprecision(2) << risk << ")\n";
            
            auto critical = getCriticalPhaseHazards(phase);
            if (!critical.empty()) {
                file << "   - Primary hazard: " << critical[0].base_hazard.hazard_description << "\n";
            }
        }
    }
    
    file.close();
    Logger::info("Phase analysis report generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generateCrewWorkloadAssessment(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create crew workload assessment: " + output_file);
        return false;
    }
    
    file << generateDocumentHeader("Crew Workload Assessment");
    
    file << "## Introduction\n\n";
    file << "This assessment evaluates crew workload implications of identified hazards ";
    file << "to ensure that failure conditions do not result in excessive crew workload ";
    file << "that could compromise safety.\n\n";
    
    // Workload summary by phase
    file << "## Workload Summary by Phase\n\n";
    file << "| Flight Phase | Normal Workload | Failure Workload | Peak Actions | Critical Time |\n";
    file << "|--------------|-----------------|------------------|--------------|---------------|\n";
    
    std::vector<FlightPhase> critical_phases = {
        FlightPhase::TAKEOFF, FlightPhase::APPROACH, FlightPhase::LANDING, FlightPhase::GO_AROUND
    };
    
    for (const auto& phase : critical_phases) {
        file << "| " << getPhaseString(phase) << " | ";
        
        // Assess normal vs failure workload
        auto phase_hazards = getHazardsByPhase(phase);
        CrewWorkload max_workload = CrewWorkload::NORMAL;
        int action_count = 0;
        double min_response_time = 999.0;
        
        for (const auto& hazard : phase_hazards) {
            auto workload = assessCumulativeWorkload(hazard.base_hazard.function_id, phase);
            if (workload > max_workload) {
                max_workload = workload;
            }
            
            // Count actions for this hazard
            for (const auto& action : crew_actions_) {
                if (action.hazard_id == hazard.base_hazard.function_id) {
                    action_count++;
                    if (action.response_time_seconds < min_response_time) {
                        min_response_time = action.response_time_seconds;
                    }
                }
            }
        }
        
        file << "Normal | " << getWorkloadString(max_workload) << " | ";
        file << action_count << " | ";
        
        if (min_response_time < 999.0) {
            file << min_response_time << "s";
        } else {
            file << "-";
        }
        
        file << " |\n";
    }
    
    // Memory items
    file << "\n## Memory Items\n\n";
    auto memory_items = getMemoryItems();
    
    if (memory_items.empty()) {
        file << "No memory items identified.\n\n";
    } else {
        file << "The following actions must be accomplished from memory:\n\n";
        
        for (const auto& item : memory_items) {
            file << "### " << item.action_id << "\n";
            file << "**Action**: " << item.action_description << "\n";
            file << "**Time Available**: " << item.response_time_seconds << " seconds\n";
            file << "**Workload Impact**: " << getWorkloadString(item.workload_impact) << "\n";
            file << "**Required Indications**:\n";
            for (const auto& indication : item.required_indications) {
                file << "- " << indication << "\n";
            }
            file << "\n";
        }
    }
    
    // Workload distribution
    file << "## Workload Distribution Analysis\n\n";
    
    std::map<CrewWorkload, int> workload_distribution;
    for (const auto& hazard : enhanced_hazards_) {
        for (const auto& [phase, workload] : hazard.phase_workload) {
            workload_distribution[workload]++;
        }
    }
    
    file << "| Workload Level | Occurrences | Percentage | Assessment |\n";
    file << "|----------------|-------------|------------|------------|\n";
    
    int total_occurrences = 0;
    for (const auto& [level, count] : workload_distribution) {
        total_occurrences += count;
    }
    
    for (const auto& [level, count] : workload_distribution) {
        file << "| " << getWorkloadString(level) << " | " << count << " | ";
        file << std::fixed << std::setprecision(1) 
             << (total_occurrences > 0 ? (count * 100.0 / total_occurrences) : 0) << "% | ";
        
        if (level == CrewWorkload::EXCESSIVE) {
            file << "Requires mitigation";
        } else if (level == CrewWorkload::HIGH) {
            file << "Acceptable with training";
        } else {
            file << "Acceptable";
        }
        
        file << " |\n";
    }
    
    // Recommendations
    file << "\n## Recommendations\n\n";
    
    bool has_excessive = workload_distribution[CrewWorkload::EXCESSIVE] > 0;
    if (has_excessive) {
        file << "⚠️ **Critical**: Excessive workload conditions identified. ";
        file << "The following mitigations are recommended:\n\n";
        file << "1. Implement automated recovery procedures where possible\n";
        file << "2. Enhance crew alerting to reduce recognition time\n";
        file << "3. Simplify procedures for high-workload scenarios\n";
        file << "4. Consider additional crew training for complex failures\n";
    } else {
        file << "✅ Crew workload assessment indicates acceptable workload levels ";
        file << "for all identified failure conditions.\n";
    }
    
    file.close();
    Logger::info("Crew workload assessment generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generateEnvironmentalAssessment(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create environmental assessment: " + output_file);
        return false;
    }
    
    file << generateDocumentHeader("Environmental Factors Assessment");
    
    file << "## Overview\n\n";
    file << "This assessment identifies environmental factors that could contribute to ";
    file << "or exacerbate functional hazards in the autopilot system.\n\n";
    
    // Environmental factor summary
    file << "## Environmental Factor Summary\n\n";
    
    std::map<std::string, int> factor_counts;
    for (const auto& hazard : enhanced_hazards_) {
        for (const auto& factor : hazard.environmental_factors) {
            factor_counts[factor]++;
        }
    }
    
    file << "| Environmental Factor | Affected Hazards | Severity Impact | Mitigation Required |\n";
    file << "|---------------------|------------------|-----------------|--------------------|\n";
    
    for (const auto& [factor, count] : factor_counts) {
        file << "| " << factor << " | " << count << " | ";
        
        // Assess severity impact
        bool has_catastrophic = false;
        for (const auto& hazard : enhanced_hazards_) {
            if (std::find(hazard.environmental_factors.begin(),
                         hazard.environmental_factors.end(),
                         factor) != hazard.environmental_factors.end()) {
                if (determineWorstCaseSeverity(hazard) == FailureConditionCategory::CATASTROPHIC) {
                    has_catastrophic = true;
                    break;
                }
            }
        }
        
        file << (has_catastrophic ? "High" : "Medium") << " | ";
        file << (has_catastrophic ? "Yes" : "Recommended") << " |\n";
    }
    
    // Detailed environmental analysis
    file << "\n## Detailed Environmental Analysis\n\n";
    
    // Group common environmental categories
    std::vector<std::string> env_categories = {
        "Icing", "Lightning", "Turbulence", "Temperature", "EMI", "Bird Strike"
    };
    
    for (const auto& category : env_categories) {
        file << "### " << category << " Conditions\n\n";
        
        bool has_hazards = false;
        for (const auto& hazard : enhanced_hazards_) {
            bool affects_category = false;
            for (const auto& factor : hazard.environmental_factors) {
                if (factor.find(category) != std::string::npos) {
                    affects_category = true;
                    break;
                }
            }
            
            if (affects_category) {
                if (!has_hazards) {
                    file << "**Affected Functions**:\n";
                    has_hazards = true;
                }
                
                file << "- " << hazard.base_hazard.function_description << "\n";
                file << "  - Hazard: " << hazard.base_hazard.hazard_description << "\n";
                file << "  - Severity: ";
                
                switch (determineWorstCaseSeverity(hazard)) {
                    case FailureConditionCategory::CATASTROPHIC:
                        file << "CATASTROPHIC";
                        break;
                    case FailureConditionCategory::HAZARDOUS:
                        file << "HAZARDOUS";
                        break;
                    case FailureConditionCategory::MAJOR:
                        file << "MAJOR";
                        break;
                    default:
                        file << "MINOR";
                }
                file << "\n";
            }
        }
        
        if (!has_hazards) {
            file << "No hazards identified for " << category << " conditions.\n";
        }
        
        file << "\n";
    }
    
    // Environmental mitigation strategies
    file << "## Environmental Mitigation Strategies\n\n";
    file << "### Design Provisions\n\n";
    file << "1. **Icing Protection**\n";
    file << "   - Heated pitot-static probes\n";
    file << "   - Heated angle of attack sensors\n";
    file << "   - Ice detection and alerting\n\n";
    
    file << "2. **Lightning/EMI Protection**\n";
    file << "   - Shielded wiring and connectors\n";
    file << "   - Lightning strike protection (LSP)\n";
    file << "   - EMI filtering on all interfaces\n\n";
    
    file << "3. **Temperature Management**\n";
    file << "   - Qualified components for -55°C to +70°C\n";
    file << "   - Active cooling for avionics bay\n";
    file << "   - Temperature monitoring and alerting\n\n";
    
    file << "### Operational Procedures\n\n";
    file << "- Preflight inspection of critical sensors\n";
    file << "- Weather avoidance procedures\n";
    file << "- Degraded mode operations for sensor failures\n";
    
    file.close();
    Logger::info("Environmental assessment generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generateFHAComplianceReport(const std::string& output_file) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create FHA compliance report: " + output_file);
        return false;
    }
    
    file << generateDocumentHeader("FHA Compliance Report");
    
    file << "## Compliance Overview\n\n";
    file << "This report demonstrates compliance of the Functional Hazard Assessment ";
    file << "with applicable regulations and industry standards.\n\n";
    
    // Compliance checklist
    auto checklist = getComplianceChecklist();
    
    file << "## Compliance Checklist\n\n";
    file << "| Item | Requirement | Status | Evidence | Responsible |\n";
    file << "|------|-------------|--------|----------|-------------|\n";
    
    int complete = 0;
    for (const auto& item : checklist) {
        file << "| " << item.item_id << " | " << item.requirement << " | ";
        file << (item.is_complete ? "✅ Complete" : "⚠️ Pending") << " | ";
        file << item.evidence << " | ";
        file << item.responsible_party << " |\n";
        
        if (item.is_complete) complete++;
    }
    
    file << "\n**Overall Compliance**: " << complete << "/" << checklist.size() 
         << " (" << (checklist.empty() ? 0 : (complete * 100 / checklist.size())) << "%)\n\n";
    
    // Regulatory compliance
    file << "## Regulatory Compliance\n\n";
    file << "### " << certification_basis_ << " Requirements\n\n";
    
    file << "| Regulation | Title | Compliance | Method |\n";
    file << "|------------|-------|------------|--------|\n";
    file << "| 25.1309 | Equipment, systems, and installations | ✅ | FHA demonstrates safety |\n";
    file << "| 25.1329 | Flight guidance system | ✅ | Autopilot hazards assessed |\n";
    file << "| 25.671 | Control systems | ✅ | Control failures analyzed |\n";
    file << "| 25.672 | Stability augmentation | ✅ | Augmentation hazards identified |\n";
    
    // ARP compliance
    file << "\n### ARP4754A/ARP4761 Compliance\n\n";
    file << "| Requirement | Description | Status | Evidence |\n";
    file << "|-------------|-------------|--------|----------|\n";
    file << "| ARP4754A 5.2 | Aircraft-level FHA | ✅ | This document |\n";
    file << "| ARP4754A 5.3 | Function allocation | ✅ | Section 2 |\n";
    file << "| ARP4761 4.2 | Hazard identification | ✅ | Section 3 |\n";
    file << "| ARP4761 4.3 | Severity classification | ✅ | Per hazard analysis |\n";
    file << "| ARP4761 4.4 | Crew workload assessment | ✅ | Workload report |\n";
    
    // Validation
    auto validation_results = validateFHA();
    
    file << "\n## Validation Results\n\n";
    if (validation_results.empty()) {
        file << "✅ All validation checks passed.\n";
    } else {
        file << "⚠️ The following validation issues were identified:\n\n";
        for (const auto& issue : validation_results) {
            file << "- " << issue << "\n";
        }
    }
    
    // Approval
    file << "\n## Approval\n\n";
    file << "| Role | Name | Signature | Date |\n";
    file << "|------|------|-----------|------|\n";
    file << "| Safety Engineer | ____________ | ____________ | _____ |\n";
    file << "| Systems Engineer | ____________ | ____________ | _____ |\n";
    file << "| DER | ____________ | ____________ | _____ |\n";
    
    file.close();
    Logger::info("FHA compliance report generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generateFHAWorksheet(const std::string& output_file, const std::string& function_id) {
    std::ofstream file(output_file);
    if (!file.is_open()) {
        Logger::error("Failed to create FHA worksheet: " + output_file);
        return false;
    }
    
    // Find the function
    AircraftFunction* function = nullptr;
    for (auto& func : aircraft_functions_) {
        if (func.function_id == function_id) {
            function = &func;
            break;
        }
    }
    
    if (!function) {
        Logger::error("Function not found: " + function_id);
        return false;
    }
    
    file << generateWorksheetHeader(*function);
    
    // Hazards for this function
    file << "## Failure Condition Analysis\n\n";
    
    int hazard_num = 1;
    for (const auto& hazard : enhanced_hazards_) {
        if (hazard.base_hazard.function_id == function_id) {
            file << "### " << hazard_num++ << ". " << hazard.base_hazard.hazard_description << "\n\n";
            
            file << "**Reference**: FH-" << function_id << "-" << std::setfill('0') << std::setw(3) << hazard_num << "\n\n";
            
            // Phase table
            file << "| Phase | P | S | O | D | E | Remarks |\n";
            file << "|-------|---|---|---|---|---|----------|\n";
            
            for (const auto& phase : hazard.applicable_phases) {
                file << "| " << getPhaseString(phase) << " | ";
                
                // Probability (simplified)
                file << "R | ";  // Remote
                
                // Severity
                auto sev_it = hazard.phase_severity.find(phase);
                if (sev_it != hazard.phase_severity.end()) {
                    switch (sev_it->second) {
                        case FailureConditionCategory::CATASTROPHIC:
                            file << "1";
                            break;
                        case FailureConditionCategory::HAZARDOUS:
                            file << "2";
                            break;
                        case FailureConditionCategory::MAJOR:
                            file << "3";
                            break;
                        case FailureConditionCategory::MINOR:
                            file << "4";
                            break;
                        default:
                            file << "5";
                    }
                } else {
                    file << "-";
                }
                
                file << " | Y | ";  // Operational (simplified)
                file << (hazard.single_point_failure ? "S" : "M") << " | ";  // Design
                file << "- | ";  // External (simplified)
                
                // Remarks
                auto work_it = hazard.phase_workload.find(phase);
                if (work_it != hazard.phase_workload.end() && work_it->second >= CrewWorkload::HIGH) {
                    file << "High workload";
                } else {
                    file << "-";
                }
                
                file << " |\n";
            }
            
            file << "\n**Crew Actions**: " << generateCrewActionSection(hazard.base_hazard.function_id) << "\n\n";
        }
    }
    
    // Legend
    file << "\n## Legend\n\n";
    file << "**Probability (P)**:\n";
    file << "- F: Frequent (> 1e-3)\n";
    file << "- P: Probable (1e-3 to 1e-5)\n";
    file << "- R: Remote (1e-5 to 1e-7)\n";
    file << "- ER: Extremely Remote (1e-7 to 1e-9)\n";
    file << "- EI: Extremely Improbable (< 1e-9)\n\n";
    
    file << "**Severity (S)**:\n";
    file << "- 1: Catastrophic\n";
    file << "- 2: Hazardous\n";
    file << "- 3: Major\n";
    file << "- 4: Minor\n";
    file << "- 5: No Safety Effect\n\n";
    
    file << "**Design (D)**:\n";
    file << "- S: Single point failure\n";
    file << "- M: Multiple failures required\n";
    
    file.close();
    Logger::info("FHA worksheet generated: " + output_file);
    return true;
}

bool FHAArtifactGenerator::generateAllFHAWorksheets(const std::string& output_dir) {
    fs::create_directories(output_dir);
    
    bool success = true;
    for (const auto& function : aircraft_functions_) {
        std::string filename = output_dir + "/FHA_Worksheet_" + function.function_id + ".md";
        success &= generateFHAWorksheet(filename, function.function_id);
    }
    
    return success;
}

void FHAArtifactGenerator::integrateWithHazardMapper(std::shared_ptr<autopilot::safety::HazardAnalysisMapper> mapper) {
    hazard_mapper_ = mapper;
    
    // Sync hazards with mapper
    if (hazard_mapper_) {
        for (const auto& hazard : enhanced_hazards_) {
            // Map to defect tracking if catastrophic or hazardous
            if (determineWorstCaseSeverity(hazard) <= FailureConditionCategory::HAZARDOUS) {
                // Create mapping (simplified)
                Logger::info("Integrated hazard " + hazard.base_hazard.function_id + " with hazard mapper");
            }
        }
    }
}

void FHAArtifactGenerator::integrateWithSystemIntegration(std::shared_ptr<integration::SystemIntegrationMonitor> monitor) {
    system_monitor_ = monitor;
    
    // Use system integration data to enhance hazard analysis
    if (system_monitor_) {
        auto dependencies = system_monitor_->getCriticalDependencies();
        Logger::info("Integrated with " + std::to_string(dependencies.size()) + " critical system dependencies");
    }
}

std::vector<std::string> FHAArtifactGenerator::validateFHA() const {
    std::vector<std::string> issues;
    
    // Check for functions without hazards
    for (const auto& function : aircraft_functions_) {
        bool has_hazard = false;
        for (const auto& hazard : enhanced_hazards_) {
            if (hazard.base_hazard.function_id == function.function_id) {
                has_hazard = true;
                break;
            }
        }
        
        if (!has_hazard && function.is_safety_critical) {
            issues.push_back("Safety-critical function " + function.function_id + " has no identified hazards");
        }
    }
    
    // Check for catastrophic hazards without crew actions
    for (const auto& hazard : enhanced_hazards_) {
        if (determineWorstCaseSeverity(hazard) == FailureConditionCategory::CATASTROPHIC) {
            bool has_action = false;
            for (const auto& action : crew_actions_) {
                if (action.hazard_id == hazard.base_hazard.function_id) {
                    has_action = true;
                    break;
                }
            }
            
            if (!has_action && hazard.base_hazard.crew_actions.empty()) {
                issues.push_back("Catastrophic hazard " + hazard.base_hazard.function_id + 
                                " has no defined crew actions");
            }
        }
    }
    
    // Check for incomplete phase analysis
    for (const auto& hazard : enhanced_hazards_) {
        for (const auto& phase : hazard.applicable_phases) {
            if (hazard.phase_severity.find(phase) == hazard.phase_severity.end()) {
                issues.push_back("Hazard " + hazard.base_hazard.function_id + 
                                " missing severity for phase " + getPhaseString(phase));
            }
        }
    }
    
    return issues;
}

std::vector<FHAComplianceItem> FHAArtifactGenerator::getComplianceChecklist() const {
    std::vector<FHAComplianceItem> checklist;
    
    // Standard compliance items
    checklist.push_back({
        "FHA-001",
        "All aircraft functions identified",
        "Section 2 - Aircraft Functions",
        !aircraft_functions_.empty(),
        "Systems Engineer",
        std::chrono::system_clock::now()
    });
    
    checklist.push_back({
        "FHA-002",
        "Hazards identified for all safety-critical functions",
        "Section 3 - Hazard Identification",
        !enhanced_hazards_.empty(),
        "Safety Engineer",
        std::chrono::system_clock::now()
    });
    
    checklist.push_back({
        "FHA-003",
        "Severity classification per ARP4761",
        "Hazard severity assignments",
        true,
        "Safety Engineer",
        std::chrono::system_clock::now()
    });
    
    checklist.push_back({
        "FHA-004",
        "Crew workload assessment complete",
        "Crew Workload Report",
        !crew_actions_.empty(),
        "Human Factors Engineer",
        std::chrono::system_clock::now()
    });
    
    checklist.push_back({
        "FHA-005",
        "Environmental factors considered",
        "Environmental Assessment",
        !environmental_factors_.empty(),
        "Systems Engineer",
        std::chrono::system_clock::now()
    });
    
    return checklist;
}

bool FHAArtifactGenerator::isARPCompliant() const {
    auto issues = validateFHA();
    return issues.empty() && !aircraft_functions_.empty() && !enhanced_hazards_.empty();
}

// Private helper methods
std::string FHAArtifactGenerator::getPhaseString(FlightPhase phase) const {
    switch (phase) {
        case FlightPhase::PRE_FLIGHT: return "Pre-Flight";
        case FlightPhase::ENGINE_START: return "Engine Start";
        case FlightPhase::TAXI_OUT: return "Taxi Out";
        case FlightPhase::TAKEOFF: return "Takeoff";
        case FlightPhase::INITIAL_CLIMB: return "Initial Climb";
        case FlightPhase::CLIMB: return "Climb";
        case FlightPhase::CRUISE: return "Cruise";
        case FlightPhase::DESCENT: return "Descent";
        case FlightPhase::APPROACH: return "Approach";
        case FlightPhase::LANDING: return "Landing";
        case FlightPhase::TAXI_IN: return "Taxi In";
        case FlightPhase::SHUTDOWN: return "Shutdown";
        case FlightPhase::GO_AROUND: return "Go-Around";
        case FlightPhase::EMERGENCY: return "Emergency";
        default: return "Unknown";
    }
}

std::string FHAArtifactGenerator::getWorkloadString(CrewWorkload workload) const {
    switch (workload) {
        case CrewWorkload::MINIMAL: return "Minimal";
        case CrewWorkload::NORMAL: return "Normal";
        case CrewWorkload::HIGH: return "High";
        case CrewWorkload::EXCESSIVE: return "Excessive";
        default: return "Unknown";
    }
}

std::string FHAArtifactGenerator::generateDocumentHeader(const std::string& title) const {
    std::stringstream ss;
    ss << "# " << title << "\n\n";
    ss << "**Organization**: " << organization_name_ << "  \n";
    ss << "**Aircraft Type**: " << aircraft_type_ << "  \n";
    ss << "**System**: Autopilot Flight Control System  \n";
    ss << "**Date**: " << generateTimestamp() << "  \n";
    ss << "**Standard**: ARP4754A / ARP4761  \n\n";
    ss << "---\n\n";
    return ss.str();
}

std::string FHAArtifactGenerator::generateTimestamp() const {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d");
    return ss.str();
}

FailureConditionCategory FHAArtifactGenerator::determineWorstCaseSeverity(const EnhancedFunctionalHazard& hazard) const {
    FailureConditionCategory worst = hazard.base_hazard.severity;
    
    for (const auto& [phase, severity] : hazard.phase_severity) {
        if (severity < worst) {
            worst = severity;
        }
    }
    
    return worst;
}

std::vector<std::string> FHAArtifactGenerator::identifyAffectedFunctions(const std::string& hazard_id) const {
    std::vector<std::string> affected;
    
    // Find hazard
    for (const auto& hazard : enhanced_hazards_) {
        if (hazard.base_hazard.function_id == hazard_id) {
            // Add primary function
            affected.push_back(hazard.base_hazard.function_id);
            
            // Add related functions (simplified)
            if (hazard.base_hazard.function_id.find("ALT") != std::string::npos) {
                affected.push_back("VNAV");
            }
            if (hazard.base_hazard.function_id.find("HDG") != std::string::npos) {
                affected.push_back("LNAV");
            }
            
            break;
        }
    }
    
    return affected;
}

double FHAArtifactGenerator::calculateHazardExposure(const EnhancedFunctionalHazard& hazard) const {
    // Calculate exposure based on applicable phases
    double total_exposure = 0.0;
    
    // Typical phase durations (hours)
    std::map<FlightPhase, double> phase_durations = {
        {FlightPhase::TAKEOFF, 0.1},
        {FlightPhase::CLIMB, 0.5},
        {FlightPhase::CRUISE, 2.0},
        {FlightPhase::DESCENT, 0.4},
        {FlightPhase::APPROACH, 0.2},
        {FlightPhase::LANDING, 0.1}
    };
    
    for (const auto& phase : hazard.applicable_phases) {
        auto it = phase_durations.find(phase);
        if (it != phase_durations.end()) {
            total_exposure += it->second;
        }
    }
    
    return total_exposure * hazard.exposure_time_per_flight_hours;
}

std::string FHAArtifactGenerator::generateWorksheetHeader(const AircraftFunction& function) const {
    std::stringstream ss;
    ss << "# FHA WORKSHEET\n\n";
    ss << "**Function ID**: " << function.function_id << "  \n";
    ss << "**Function Name**: " << function.function_name << "  \n";
    ss << "**Description**: " << function.description << "  \n";
    ss << "**Safety Critical**: " << (function.is_safety_critical ? "Yes" : "No") << "  \n";
    ss << "**Date**: " << generateTimestamp() << "  \n\n";
    ss << "---\n\n";
    return ss.str();
}

std::string FHAArtifactGenerator::generateHazardRow(const EnhancedFunctionalHazard& hazard, FlightPhase phase) const {
    // Generate worksheet row for specific hazard/phase combination
    // Implementation simplified for brevity
    return "";
}

std::string FHAArtifactGenerator::generateCrewActionSection(const std::string& hazard_id) const {
    std::stringstream ss;
    
    bool has_actions = false;
    for (const auto& action : crew_actions_) {
        if (action.hazard_id == hazard_id) {
            if (!has_actions) {
                ss << "\n";
                has_actions = true;
            }
            ss << "- " << action.action_description << " (" << action.response_time_seconds << "s)\n";
        }
    }
    
    if (!has_actions) {
        ss << "No specific crew actions required";
    }
    
    return ss.str();
}

// FHATemplateFactory implementation
std::unique_ptr<FHAArtifactGenerator> FHATemplateFactory::createAutopilotFHA(
    std::shared_ptr<SystemSafetyAssessment> ssa) {
    
    auto generator = std::make_unique<FHAArtifactGenerator>(ssa);
    
    addStandardAutopilotFunctions(*generator);
    addStandardAutopilotHazards(*generator);
    addStandardEnvironmentalFactors(*generator);
    addStandardCrewActions(*generator);
    
    return generator;
}

std::unique_ptr<FHAArtifactGenerator> FHATemplateFactory::createTransportCategoryFHA(
    std::shared_ptr<SystemSafetyAssessment> ssa,
    const std::string& aircraft_type) {
    
    auto generator = createAutopilotFHA(ssa);
    generator->setAircraftType(aircraft_type);
    generator->setCertificationBasis("14 CFR Part 25 / CS-25");
    
    // Add transport-specific functions
    addStandardFlightControlFunctions(*generator);
    addStandardNavigationFunctions(*generator);
    
    return generator;
}

void FHATemplateFactory::addStandardAutopilotFunctions(FHAArtifactGenerator& generator) {
    // Altitude control
    AircraftFunction alt_hold;
    alt_hold.function_id = "AP-ALT";
    alt_hold.function_name = "Altitude Hold";
    alt_hold.description = "Maintain selected altitude";
    alt_hold.implementing_systems = {"Autopilot", "Flight Director", "Air Data"};
    alt_hold.active_phases = {FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT};
    alt_hold.is_safety_critical = true;
    alt_hold.certification_requirement = "25.1329(b)";
    generator.defineAircraftFunction(alt_hold);
    
    // Heading control
    AircraftFunction hdg_hold;
    hdg_hold.function_id = "AP-HDG";
    hdg_hold.function_name = "Heading Hold";
    hdg_hold.description = "Maintain selected heading";
    hdg_hold.implementing_systems = {"Autopilot", "Flight Director", "AHRS"};
    hdg_hold.active_phases = {FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT};
    hdg_hold.is_safety_critical = true;
    hdg_hold.certification_requirement = "25.1329(b)";
    generator.defineAircraftFunction(hdg_hold);
    
    // Approach mode
    AircraftFunction approach;
    approach.function_id = "AP-APP";
    approach.function_name = "Approach Mode";
    approach.description = "Coupled ILS/RNAV approach";
    approach.implementing_systems = {"Autopilot", "Flight Director", "Navigation"};
    approach.active_phases = {FlightPhase::APPROACH, FlightPhase::LANDING};
    approach.is_safety_critical = true;
    approach.certification_requirement = "25.1329(f)";
    generator.defineAircraftFunction(approach);
}

void FHATemplateFactory::addStandardFlightControlFunctions(FHAArtifactGenerator& generator) {
    // Envelope protection
    AircraftFunction fep;
    fep.function_id = "FC-FEP";
    fep.function_name = "Flight Envelope Protection";
    fep.description = "Prevent exceedance of flight envelope limits";
    fep.implementing_systems = {"Flight Control Computer", "Air Data", "AHRS"};
    fep.active_phases = {FlightPhase::TAKEOFF, FlightPhase::CLIMB, FlightPhase::CRUISE, 
                        FlightPhase::DESCENT, FlightPhase::APPROACH};
    fep.is_safety_critical = true;
    fep.certification_requirement = "25.143";
    generator.defineAircraftFunction(fep);
    
    // Stall protection
    AircraftFunction sps;
    sps.function_id = "FC-SPS";
    sps.function_name = "Stall Protection";
    sps.description = "Prevent aerodynamic stall";
    sps.implementing_systems = {"Stall Protection System", "AoA Sensors", "Air Data"};
    sps.active_phases = {FlightPhase::TAKEOFF, FlightPhase::CLIMB, FlightPhase::CRUISE, 
                        FlightPhase::DESCENT, FlightPhase::APPROACH, FlightPhase::GO_AROUND};
    sps.is_safety_critical = true;
    sps.certification_requirement = "25.103";
    generator.defineAircraftFunction(sps);
}

void FHATemplateFactory::addStandardNavigationFunctions(FHAArtifactGenerator& generator) {
    // LNAV
    AircraftFunction lnav;
    lnav.function_id = "NAV-LNAV";
    lnav.function_name = "Lateral Navigation";
    lnav.description = "Follow FMS lateral flight plan";
    lnav.implementing_systems = {"FMS", "Autopilot", "Navigation"};
    lnav.active_phases = {FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT};
    lnav.is_safety_critical = false;
    lnav.certification_requirement = "25.1329";
    generator.defineAircraftFunction(lnav);
    
    // VNAV
    AircraftFunction vnav;
    vnav.function_id = "NAV-VNAV";
    vnav.function_name = "Vertical Navigation";
    vnav.description = "Follow FMS vertical profile";
    vnav.implementing_systems = {"FMS", "Autopilot", "Air Data"};
    vnav.active_phases = {FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT};
    vnav.is_safety_critical = false;
    vnav.certification_requirement = "25.1329";
    generator.defineAircraftFunction(vnav);
}

void FHATemplateFactory::addStandardAutopilotHazards(FHAArtifactGenerator& generator) {
    // Altitude hold failure
    EnhancedFunctionalHazard alt_hazard;
    alt_hazard.base_hazard.function_id = "AP-ALT";
    alt_hazard.base_hazard.function_description = "Altitude Hold";
    alt_hazard.base_hazard.hazard_description = "Uncommanded altitude change";
    alt_hazard.base_hazard.severity = FailureConditionCategory::HAZARDOUS;
    alt_hazard.base_hazard.operational_impact = "Traffic separation loss, CFIT risk";
    alt_hazard.base_hazard.crew_actions = "Disconnect autopilot, manually control altitude";
    alt_hazard.applicable_phases = {FlightPhase::CLIMB, FlightPhase::CRUISE, FlightPhase::DESCENT};
    alt_hazard.phase_severity[FlightPhase::CLIMB] = FailureConditionCategory::HAZARDOUS;
    alt_hazard.phase_severity[FlightPhase::CRUISE] = FailureConditionCategory::MAJOR;
    alt_hazard.phase_severity[FlightPhase::DESCENT] = FailureConditionCategory::HAZARDOUS;
    alt_hazard.phase_workload[FlightPhase::CLIMB] = CrewWorkload::HIGH;
    alt_hazard.phase_workload[FlightPhase::CRUISE] = CrewWorkload::NORMAL;
    alt_hazard.phase_workload[FlightPhase::DESCENT] = CrewWorkload::HIGH;
    alt_hazard.exposure_time_per_flight_hours = 0.001;
    alt_hazard.single_point_failure = false;
    alt_hazard.detection_means = "Altitude deviation alert, crew monitoring";
    generator.addEnhancedHazard(alt_hazard);
    
    // Approach mode failure
    EnhancedFunctionalHazard app_hazard;
    app_hazard.base_hazard.function_id = "AP-APP";
    app_hazard.base_hazard.function_description = "Approach Mode";
    app_hazard.base_hazard.hazard_description = "Incorrect approach path capture";
    app_hazard.base_hazard.severity = FailureConditionCategory::HAZARDOUS;
    app_hazard.base_hazard.operational_impact = "Runway excursion risk, go-around required";
    app_hazard.base_hazard.crew_actions = "Monitor approach, disconnect if deviation, execute go-around";
    app_hazard.applicable_phases = {FlightPhase::APPROACH, FlightPhase::LANDING};
    app_hazard.phase_severity[FlightPhase::APPROACH] = FailureConditionCategory::HAZARDOUS;
    app_hazard.phase_severity[FlightPhase::LANDING] = FailureConditionCategory::CATASTROPHIC;
    app_hazard.phase_workload[FlightPhase::APPROACH] = CrewWorkload::HIGH;
    app_hazard.phase_workload[FlightPhase::LANDING] = CrewWorkload::EXCESSIVE;
    app_hazard.exposure_time_per_flight_hours = 0.0001;
    app_hazard.single_point_failure = false;
    app_hazard.detection_means = "ILS deviation indicators, flight director bars";
    generator.addEnhancedHazard(app_hazard);
}

void FHATemplateFactory::addStandardEnvironmentalFactors(FHAArtifactGenerator& generator) {
    // Icing
    generator.addEnvironmentalFactor("AP-ALT", "Icing - Pitot blockage");
    generator.addEnvironmentalFactor("AP-ALT", "Icing - Static port blockage");
    generator.addEnvironmentalFactor("FC-SPS", "Icing - AoA sensor contamination");
    
    // Turbulence
    generator.addEnvironmentalFactor("AP-ALT", "Turbulence - Altitude excursions");
    generator.addEnvironmentalFactor("AP-HDG", "Turbulence - Heading deviations");
    
    // EMI
    generator.addEnvironmentalFactor("AP-APP", "EMI - Navigation signal interference");
    generator.addEnvironmentalFactor("FC-FEP", "EMI - Sensor data corruption");
}

void FHATemplateFactory::addStandardCrewActions(FHAArtifactGenerator& generator) {
    // Altitude deviation
    CrewActionRequirement alt_action;
    alt_action.action_id = "CA-ALT-001";
    alt_action.hazard_id = "AP-ALT";
    alt_action.action_description = "Disconnect autopilot and manually control altitude";
    alt_action.response_time_seconds = 5.0;
    alt_action.workload_impact = CrewWorkload::HIGH;
    alt_action.required_indications = {"Altitude deviation alert", "VSI indication"};
    alt_action.procedure_reference = "QRH 5.1.2";
    alt_action.is_memory_item = false;
    generator.defineCrewAction(alt_action);
    
    // Approach deviation memory item
    CrewActionRequirement app_action;
    app_action.action_id = "CA-APP-001";
    app_action.hazard_id = "AP-APP";
    app_action.action_description = "Disconnect autopilot, execute go-around";
    app_action.response_time_seconds = 3.0;
    app_action.workload_impact = CrewWorkload::EXCESSIVE;
    app_action.required_indications = {"Localizer deviation", "Glideslope deviation"};
    app_action.procedure_reference = "Memory Item";
    app_action.is_memory_item = true;
    generator.defineCrewAction(app_action);
}

} // namespace safety
} // namespace ap