#include "common_mode_analysis.h"
#include "logger.h"
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace ap {
namespace safety {

CommonModeAnalysis::CommonModeAnalysis()
    : min_separation_distance_(1.0),  // 1 meter default
      severity_threshold_(FailureConditionCategory::MAJOR),
      auto_detection_enabled_(true)
{
    Logger::info("CommonModeAnalysis initialized");
}

CommonModeAnalysis::~CommonModeAnalysis() {
}

void CommonModeAnalysis::registerComponent(const std::string& component_id, const ComponentLocation& location) {
    component_locations_[component_id] = location;
    Logger::debug("Registered component: " + component_id + " in zone " + std::to_string(static_cast<int>(location.zone)));
}

void CommonModeAnalysis::updateComponentLocation(const std::string& component_id, const ComponentLocation& location) {
    if (component_locations_.find(component_id) != component_locations_.end()) {
        component_locations_[component_id] = location;
        Logger::debug("Updated location for component: " + component_id);
    } else {
        Logger::warning("Attempted to update location for unregistered component: " + component_id);
    }
}

ComponentLocation CommonModeAnalysis::getComponentLocation(const std::string& component_id) const {
    auto it = component_locations_.find(component_id);
    if (it != component_locations_.end()) {
        return it->second;
    }
    return ComponentLocation{};
}

void CommonModeAnalysis::setZoneEnvironment(ZoneType zone, const EnvironmentalExposure& exposure) {
    zone_environments_[zone] = exposure;
    Logger::debug("Set environmental data for zone: " + std::to_string(static_cast<int>(zone)));
}

EnvironmentalExposure CommonModeAnalysis::getZoneEnvironment(ZoneType zone) const {
    auto it = zone_environments_.find(zone);
    if (it != zone_environments_.end()) {
        return it->second;
    }
    return EnvironmentalExposure{};
}

void CommonModeAnalysis::addCommonModeScenario(const CommonModeScenario& scenario) {
    scenarios_.push_back(scenario);
    Logger::info("Added common mode scenario: " + scenario.scenario_id);
}

std::vector<CommonModeScenario> CommonModeAnalysis::getScenarios() const {
    return scenarios_;
}

std::vector<CommonModeScenario> CommonModeAnalysis::getScenariosByCategory(CommonModeCategory category) const {
    std::vector<CommonModeScenario> filtered;
    for (const auto& scenario : scenarios_) {
        if (scenario.category == category) {
            filtered.push_back(scenario);
        }
    }
    return filtered;
}

std::vector<CommonModeScenario> CommonModeAnalysis::getCatastrophicScenarios() const {
    std::vector<CommonModeScenario> filtered;
    for (const auto& scenario : scenarios_) {
        if (scenario.severity_if_all_fail == FailureConditionCategory::CATASTROPHIC) {
            filtered.push_back(scenario);
        }
    }
    return filtered;
}

IndependenceVerification CommonModeAnalysis::verifyIndependence(
    const std::string& component_1,
    const std::string& component_2) {
    
    IndependenceVerification result;
    result.component_1 = component_1;
    result.component_2 = component_2;
    result.component_pair_id = component_1 + "_" + component_2;
    
    // Check physical independence
    auto loc1 = getComponentLocation(component_1);
    auto loc2 = getComponentLocation(component_2);
    double separation = calculatePhysicalSeparation(loc1, loc2);
    
    result.independence_achieved[IndependenceType::PHYSICAL] = 
        (separation >= min_separation_distance_);
    
    if (separation < min_separation_distance_) {
        result.independence_violations.push_back(
            "Physical separation " + std::to_string(separation) + "m < required " + 
            std::to_string(min_separation_distance_) + "m");
    }
    
    // Check zone independence
    bool different_zones = (loc1.zone != loc2.zone);
    if (!different_zones) {
        result.independence_violations.push_back(
            "Components in same zone: " + std::to_string(static_cast<int>(loc1.zone)));
    }
    
    // Check electrical independence
    result.independence_achieved[IndependenceType::ELECTRICAL] = 
        checkElectricalIsolation(component_1, component_2);
    
    // Check data independence
    result.independence_achieved[IndependenceType::DATA] = 
        !sharesDataSource(component_1, component_2);
    
    // Calculate overall score
    int independent_count = 0;
    for (const auto& [type, achieved] : result.independence_achieved) {
        if (achieved) independent_count++;
    }
    
    result.overall_independence_score = 
        static_cast<double>(independent_count) / result.independence_achieved.size();
    
    result.meets_requirements = result.independence_violations.empty();
    
    // Cache result
    independence_results_[result.component_pair_id] = result;
    
    return result;
}

std::vector<IndependenceVerification> CommonModeAnalysis::verifySystemIndependence(
    const std::vector<std::string>& critical_components) {
    
    std::vector<IndependenceVerification> results;
    
    // Check all pairs
    for (size_t i = 0; i < critical_components.size(); ++i) {
        for (size_t j = i + 1; j < critical_components.size(); ++j) {
            results.push_back(verifyIndependence(critical_components[i], critical_components[j]));
        }
    }
    
    return results;
}

bool CommonModeAnalysis::checkPhysicalSeparation(
    const std::string& component_1,
    const std::string& component_2,
    double required_separation_m) {
    
    auto loc1 = getComponentLocation(component_1);
    auto loc2 = getComponentLocation(component_2);
    
    double actual_separation = calculatePhysicalSeparation(loc1, loc2);
    return actual_separation >= required_separation_m;
}

bool CommonModeAnalysis::checkElectricalIsolation(
    const std::string& component_1,
    const std::string& component_2) {
    
    // Simplified check - in real implementation would check:
    // - Power supply independence
    // - Grounding scheme
    // - EMI coupling
    // - Circuit protection
    
    return !sharesPowerSource(component_1, component_2);
}

void CommonModeAnalysis::addMitigation(const CommonModeMitigation& mitigation) {
    mitigations_.push_back(mitigation);
    Logger::info("Added mitigation: " + mitigation.mitigation_id + " for scenario: " + mitigation.scenario_id);
}

std::vector<CommonModeMitigation> CommonModeAnalysis::getMitigations() const {
    return mitigations_;
}

std::vector<CommonModeMitigation> CommonModeAnalysis::getMitigationsForScenario(const std::string& scenario_id) const {
    std::vector<CommonModeMitigation> filtered;
    for (const auto& mitigation : mitigations_) {
        if (mitigation.scenario_id == scenario_id) {
            filtered.push_back(mitigation);
        }
    }
    return filtered;
}

double CommonModeAnalysis::calculateMitigationEffectiveness(const std::string& scenario_id) const {
    auto mitigations = getMitigationsForScenario(scenario_id);
    if (mitigations.empty()) return 0.0;
    
    // Combined effectiveness (simplified - assumes independent mitigations)
    double combined_ineffectiveness = 1.0;
    for (const auto& mit : mitigations) {
        if (mit.verified) {
            combined_ineffectiveness *= (1.0 - mit.effectiveness_factor);
        }
    }
    
    return 1.0 - combined_ineffectiveness;
}

std::vector<CommonModeScenario> CommonModeAnalysis::performZonalAnalysis(ZoneType zone) {
    std::vector<CommonModeScenario> zone_scenarios;
    
    // Get all components in the zone
    auto components_in_zone = getComponentsInZone(zone);
    
    if (components_in_zone.size() < 2) {
        return zone_scenarios;  // No common mode possible with single component
    }
    
    // Check environmental threats
    auto env = getZoneEnvironment(zone);
    
    // Temperature extremes
    if (env.temperature_max_c > 85 || env.temperature_min_c < -55) {
        CommonModeScenario temp_scenario;
        temp_scenario.scenario_id = "ENV_TEMP_" + std::to_string(static_cast<int>(zone));
        temp_scenario.description = "Extreme temperature in zone";
        temp_scenario.category = CommonModeCategory::ENVIRONMENTAL;
        temp_scenario.affected_components = components_in_zone;
        temp_scenario.affected_zones = {zone};
        temp_scenario.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
        temp_scenario.contributing_factors = {"Temperature beyond component ratings"};
        zone_scenarios.push_back(temp_scenario);
    }
    
    // Fire zone
    if (env.fire_zone) {
        CommonModeScenario fire_scenario;
        fire_scenario.scenario_id = "ENV_FIRE_" + std::to_string(static_cast<int>(zone));
        fire_scenario.description = "Fire in zone affecting all components";
        fire_scenario.category = CommonModeCategory::ENVIRONMENTAL;
        fire_scenario.affected_components = components_in_zone;
        fire_scenario.affected_zones = {zone};
        fire_scenario.severity_if_all_fail = FailureConditionCategory::CATASTROPHIC;
        fire_scenario.contributing_factors = {"Fire zone exposure"};
        zone_scenarios.push_back(fire_scenario);
    }
    
    // Vibration
    if (env.vibration_g_rms > 5.0) {
        CommonModeScenario vib_scenario;
        vib_scenario.scenario_id = "ENV_VIB_" + std::to_string(static_cast<int>(zone));
        vib_scenario.description = "High vibration affecting multiple components";
        vib_scenario.category = CommonModeCategory::ENVIRONMENTAL;
        vib_scenario.affected_components = components_in_zone;
        vib_scenario.affected_zones = {zone};
        vib_scenario.severity_if_all_fail = FailureConditionCategory::MAJOR;
        vib_scenario.contributing_factors = {"Vibration fatigue", "Connector loosening"};
        zone_scenarios.push_back(vib_scenario);
    }
    
    return zone_scenarios;
}

std::vector<CommonModeScenario> CommonModeAnalysis::identifyEnvironmentalThreats() {
    std::vector<CommonModeScenario> threats;
    
    // Analyze each zone
    for (const auto& [zone, env] : zone_environments_) {
        auto zone_threats = performZonalAnalysis(zone);
        threats.insert(threats.end(), zone_threats.begin(), zone_threats.end());
    }
    
    // Add system-wide environmental threats
    CommonModeScenario lightning;
    lightning.scenario_id = "ENV_LIGHTNING_001";
    lightning.description = "Lightning strike affecting multiple systems";
    lightning.category = CommonModeCategory::ENVIRONMENTAL;
    lightning.severity_if_all_fail = FailureConditionCategory::CATASTROPHIC;
    lightning.contributing_factors = {"Direct strike", "Induced currents", "EMI"};
    lightning.detection_methods = {"Lightning detection system", "Surge monitors"};
    threats.push_back(lightning);
    
    CommonModeScenario icing;
    icing.scenario_id = "ENV_ICING_001";
    icing.description = "Icing conditions affecting sensors";
    icing.category = CommonModeCategory::ENVIRONMENTAL;
    icing.affected_components = {"PITOT_1", "PITOT_2", "AOA_1", "AOA_2"};
    icing.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
    icing.contributing_factors = {"Ice accumulation", "Heater failure"};
    threats.push_back(icing);
    
    return threats;
}

std::vector<CommonModeScenario> CommonModeAnalysis::identifyDesignCommonalities() {
    std::vector<CommonModeScenario> design_scenarios;
    
    // Software common modes
    CommonModeScenario sw_bug;
    sw_bug.scenario_id = "DES_SW_001";
    sw_bug.description = "Common software defect in redundant channels";
    sw_bug.category = CommonModeCategory::DESIGN;
    sw_bug.affected_components = {"FCC_A_SW", "FCC_B_SW"};
    sw_bug.severity_if_all_fail = FailureConditionCategory::CATASTROPHIC;
    sw_bug.contributing_factors = {"Same algorithm", "Common libraries", "Compiler bug"};
    sw_bug.detection_methods = {"Diverse implementation review", "Formal methods"};
    design_scenarios.push_back(sw_bug);
    
    // Hardware design
    CommonModeScenario hw_defect;
    hw_defect.scenario_id = "DES_HW_001";
    hw_defect.description = "Common hardware design flaw";
    hw_defect.category = CommonModeCategory::DESIGN;
    hw_defect.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
    hw_defect.contributing_factors = {"Design error", "Component derating"};
    design_scenarios.push_back(hw_defect);
    
    return design_scenarios;
}

std::vector<CommonModeScenario> CommonModeAnalysis::identifyInstallationRisks() {
    std::vector<CommonModeScenario> install_scenarios;
    
    // Check for components that are too close
    auto violations = findProximityViolations(min_separation_distance_);
    
    for (const auto& [comp1, comp2] : violations) {
        CommonModeScenario proximity;
        proximity.scenario_id = "INST_PROX_" + comp1 + "_" + comp2;
        proximity.description = "Insufficient separation between redundant components";
        proximity.category = CommonModeCategory::INSTALLATION;
        proximity.affected_components = {comp1, comp2};
        proximity.severity_if_all_fail = FailureConditionCategory::MAJOR;
        proximity.contributing_factors = {"Physical damage propagation", "Common EMI exposure"};
        install_scenarios.push_back(proximity);
    }
    
    // Wiring bundle risks
    CommonModeScenario wiring;
    wiring.scenario_id = "INST_WIRE_001";
    wiring.description = "Common wiring bundle for redundant systems";
    wiring.category = CommonModeCategory::INSTALLATION;
    wiring.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
    wiring.contributing_factors = {"Bundle damage", "Chafing", "Arc fault"};
    install_scenarios.push_back(wiring);
    
    return install_scenarios;
}

std::vector<CommonModeScenario> CommonModeAnalysis::detectCommonModes(
    const std::vector<std::string>& component_list) {
    
    std::vector<CommonModeScenario> detected;
    
    if (auto_detection_enabled_) {
        // Environmental analysis
        auto env_threats = identifyEnvironmentalThreats();
        detected.insert(detected.end(), env_threats.begin(), env_threats.end());
        
        // Design commonalities
        auto design_threats = identifyDesignCommonalities();
        detected.insert(detected.end(), design_threats.begin(), design_threats.end());
        
        // Installation risks
        auto install_risks = identifyInstallationRisks();
        detected.insert(detected.end(), install_risks.begin(), install_risks.end());
        
        // Filter by component list if provided
        if (!component_list.empty()) {
            std::vector<CommonModeScenario> filtered;
            for (const auto& scenario : detected) {
                bool affects_listed_component = false;
                for (const auto& comp : scenario.affected_components) {
                    if (std::find(component_list.begin(), component_list.end(), comp) != component_list.end()) {
                        affects_listed_component = true;
                        break;
                    }
                }
                if (affects_listed_component) {
                    filtered.push_back(scenario);
                }
            }
            return filtered;
        }
    }
    
    return detected;
}

std::vector<std::pair<std::string, std::string>> CommonModeAnalysis::findProximityViolations(
    double min_separation_m) {
    
    std::vector<std::pair<std::string, std::string>> violations;
    
    // Check all component pairs
    for (auto it1 = component_locations_.begin(); it1 != component_locations_.end(); ++it1) {
        for (auto it2 = std::next(it1); it2 != component_locations_.end(); ++it2) {
            double separation = calculatePhysicalSeparation(it1->second, it2->second);
            if (separation < min_separation_m) {
                violations.push_back({it1->first, it2->first});
            }
        }
    }
    
    return violations;
}

std::vector<std::string> CommonModeAnalysis::findCommonPowerDependencies() {
    std::vector<std::string> dependencies;
    
    // Group components by power source
    std::map<std::string, std::vector<std::string>> power_groups;
    
    // Simplified - in real implementation would query actual power architecture
    power_groups["ESS_BUS_1"] = {"FCC_A", "SENSOR_GROUP_A", "DISPLAY_1"};
    power_groups["ESS_BUS_2"] = {"FCC_B", "SENSOR_GROUP_B", "DISPLAY_2"};
    
    for (const auto& [power_source, components] : power_groups) {
        if (components.size() > 1) {
            dependencies.push_back("Power source " + power_source + " supplies " + 
                                 std::to_string(components.size()) + " components");
        }
    }
    
    return dependencies;
}

std::vector<std::string> CommonModeAnalysis::findCommonDataDependencies() {
    std::vector<std::string> dependencies;
    
    // Check for components using same data sources
    // Simplified implementation
    dependencies.push_back("FMS data used by multiple consumers");
    dependencies.push_back("GPS constellation dependency");
    
    return dependencies;
}

double CommonModeAnalysis::calculateCommonModeRisk(const CommonModeScenario& scenario) const {
    // Risk = Probability × Severity
    // Simplified calculation
    
    double severity_factor;
    switch (scenario.severity_if_all_fail) {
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
    
    // Apply mitigation effectiveness
    double mitigation_factor = 1.0 - calculateMitigationEffectiveness(scenario.scenario_id);
    
    return scenario.probability_estimate * severity_factor * mitigation_factor;
}

std::map<std::string, double> CommonModeAnalysis::calculateSystemCommonModeRisks() const {
    std::map<std::string, double> risks;
    
    for (const auto& scenario : scenarios_) {
        risks[scenario.scenario_id] = calculateCommonModeRisk(scenario);
    }
    
    return risks;
}

std::string CommonModeAnalysis::generateCommonModeReport() const {
    std::stringstream ss;
    
    ss << "COMMON MODE ANALYSIS REPORT\n";
    ss << "===========================\n\n";
    ss << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    ss << "1. SUMMARY\n";
    ss << "----------\n";
    ss << "Total Scenarios Identified: " << scenarios_.size() << "\n";
    ss << "Catastrophic Scenarios: " << getCatastrophicScenarios().size() << "\n";
    ss << "Total Mitigations: " << mitigations_.size() << "\n\n";
    
    ss << "2. SCENARIOS BY CATEGORY\n";
    ss << "------------------------\n";
    
    // Group by category
    std::map<CommonModeCategory, std::vector<CommonModeScenario>> by_category;
    for (const auto& scenario : scenarios_) {
        by_category[scenario.category].push_back(scenario);
    }
    
    for (const auto& [category, scenarios] : by_category) {
        ss << "\n" << static_cast<int>(category) << ". ";
        switch (category) {
            case CommonModeCategory::ENVIRONMENTAL:
                ss << "Environmental";
                break;
            case CommonModeCategory::DESIGN:
                ss << "Design";
                break;
            case CommonModeCategory::MANUFACTURING:
                ss << "Manufacturing";
                break;
            case CommonModeCategory::INSTALLATION:
                ss << "Installation";
                break;
            case CommonModeCategory::MAINTENANCE:
                ss << "Maintenance";
                break;
            case CommonModeCategory::POWER:
                ss << "Power";
                break;
            case CommonModeCategory::DATA:
                ss << "Data";
                break;
            case CommonModeCategory::HUMAN_FACTORS:
                ss << "Human Factors";
                break;
        }
        ss << " (" << scenarios.size() << " scenarios)\n";
        
        for (const auto& scenario : scenarios) {
            ss << "  - " << scenario.scenario_id << ": " << scenario.description << "\n";
            ss << "    Severity: ";
            switch (scenario.severity_if_all_fail) {
                case FailureConditionCategory::CATASTROPHIC:
                    ss << "CATASTROPHIC";
                    break;
                case FailureConditionCategory::HAZARDOUS:
                    ss << "HAZARDOUS";
                    break;
                case FailureConditionCategory::MAJOR:
                    ss << "MAJOR";
                    break;
                case FailureConditionCategory::MINOR:
                    ss << "MINOR";
                    break;
                default:
                    ss << "NO EFFECT";
            }
            ss << "\n";
            ss << "    Mitigation Effectiveness: " 
               << std::fixed << std::setprecision(1) 
               << (calculateMitigationEffectiveness(scenario.scenario_id) * 100) << "%\n";
        }
    }
    
    ss << "\n3. INDEPENDENCE VERIFICATION\n";
    ss << "---------------------------\n";
    int violations = 0;
    for (const auto& [pair_id, verification] : independence_results_) {
        if (!verification.meets_requirements) {
            violations++;
            ss << "VIOLATION: " << verification.component_1 << " - " << verification.component_2 << "\n";
            for (const auto& violation : verification.independence_violations) {
                ss << "  - " << violation << "\n";
            }
        }
    }
    
    if (violations == 0) {
        ss << "All component pairs meet independence requirements.\n";
    }
    
    ss << "\n4. RISK ASSESSMENT\n";
    ss << "------------------\n";
    auto risks = calculateSystemCommonModeRisks();
    
    // Sort by risk level
    std::vector<std::pair<std::string, double>> sorted_risks(risks.begin(), risks.end());
    std::sort(sorted_risks.begin(), sorted_risks.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    
    ss << "Top Risk Scenarios:\n";
    int count = 0;
    for (const auto& [scenario_id, risk] : sorted_risks) {
        if (count++ >= 5) break;  // Top 5
        ss << "  " << scenario_id << ": Risk Score = " 
           << std::scientific << std::setprecision(2) << risk << "\n";
    }
    
    return ss.str();
}

std::string CommonModeAnalysis::generateZonalSafetyReport(ZoneType zone) const {
    std::stringstream ss;
    
    ss << "ZONAL SAFETY ANALYSIS - ZONE " << static_cast<int>(zone) << "\n";
    ss << "=====================================\n\n";
    
    auto components = getComponentsInZone(zone);
    ss << "Components in Zone: " << components.size() << "\n";
    for (const auto& comp : components) {
        ss << "  - " << comp << "\n";
    }
    
    auto env = getZoneEnvironment(zone);
    ss << "\nEnvironmental Conditions:\n";
    ss << "  Temperature: " << env.temperature_min_c << "°C to " << env.temperature_max_c << "°C\n";
    ss << "  Vibration: " << env.vibration_g_rms << " g RMS\n";
    ss << "  Fire Zone: " << (env.fire_zone ? "YES" : "NO") << "\n";
    ss << "  Lightning Exposure: " << (env.lightning_exposure ? "YES" : "NO") << "\n";
    
    // Find scenarios affecting this zone
    ss << "\nCommon Mode Scenarios:\n";
    for (const auto& scenario : scenarios_) {
        bool affects_zone = false;
        for (const auto& z : scenario.affected_zones) {
            if (z == zone) {
                affects_zone = true;
                break;
            }
        }
        if (affects_zone) {
            ss << "  - " << scenario.scenario_id << ": " << scenario.description << "\n";
        }
    }
    
    return ss.str();
}

std::string CommonModeAnalysis::generateIndependenceReport() const {
    std::stringstream ss;
    
    ss << "INDEPENDENCE VERIFICATION REPORT\n";
    ss << "================================\n\n";
    
    int total_pairs = independence_results_.size();
    int compliant_pairs = 0;
    
    for (const auto& [pair_id, result] : independence_results_) {
        if (result.meets_requirements) {
            compliant_pairs++;
        }
    }
    
    ss << "Summary:\n";
    ss << "  Total Component Pairs: " << total_pairs << "\n";
    ss << "  Compliant Pairs: " << compliant_pairs << "\n";
    ss << "  Non-Compliant Pairs: " << (total_pairs - compliant_pairs) << "\n";
    ss << "  Compliance Rate: " << std::fixed << std::setprecision(1) 
       << (total_pairs > 0 ? (compliant_pairs * 100.0 / total_pairs) : 0) << "%\n\n";
    
    ss << "Detailed Results:\n";
    for (const auto& [pair_id, result] : independence_results_) {
        ss << "\n" << result.component_1 << " <-> " << result.component_2 << "\n";
        ss << "  Overall Score: " << std::fixed << std::setprecision(2) 
           << result.overall_independence_score << "\n";
        ss << "  Status: " << (result.meets_requirements ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        
        if (!result.independence_violations.empty()) {
            ss << "  Violations:\n";
            for (const auto& violation : result.independence_violations) {
                ss << "    - " << violation << "\n";
            }
        }
    }
    
    return ss.str();
}

std::string CommonModeAnalysis::generateMitigationStatusReport() const {
    std::stringstream ss;
    
    ss << "MITIGATION STATUS REPORT\n";
    ss << "========================\n\n";
    
    // Group mitigations by scenario
    std::map<std::string, std::vector<CommonModeMitigation>> by_scenario;
    for (const auto& mit : mitigations_) {
        by_scenario[mit.scenario_id].push_back(mit);
    }
    
    ss << "Mitigation Summary:\n";
    ss << "  Total Mitigations: " << mitigations_.size() << "\n";
    
    int verified_count = 0;
    for (const auto& mit : mitigations_) {
        if (mit.verified) verified_count++;
    }
    ss << "  Verified: " << verified_count << "\n";
    ss << "  Pending Verification: " << (mitigations_.size() - verified_count) << "\n\n";
    
    ss << "Mitigation by Scenario:\n";
    for (const auto& [scenario_id, mits] : by_scenario) {
        ss << "\n" << scenario_id << ":\n";
        double effectiveness = calculateMitigationEffectiveness(scenario_id);
        ss << "  Combined Effectiveness: " << std::fixed << std::setprecision(1) 
           << (effectiveness * 100) << "%\n";
        
        for (const auto& mit : mits) {
            ss << "  - " << mit.mitigation_id << ": " << mit.description << "\n";
            ss << "    Effectiveness: " << (mit.effectiveness_factor * 100) << "%\n";
            ss << "    Status: " << mit.implementation_status << "\n";
            ss << "    Verified: " << (mit.verified ? "YES" : "NO") << "\n";
        }
    }
    
    return ss.str();
}

void CommonModeAnalysis::syncWithSystemSafetyAssessment(std::shared_ptr<SystemSafetyAssessment> ssa) {
    if (!ssa) return;
    
    // Export all scenarios as common cause failures
    for (const auto& scenario : scenarios_) {
        CommonCauseFailure ccf;
        ccf.id = scenario.scenario_id;
        ccf.description = scenario.description;
        ccf.affected_items = scenario.affected_components;
        ccf.severity = scenario.severity_if_all_fail;
        
        // Get mitigations for this scenario
        auto mits = getMitigationsForScenario(scenario.scenario_id);
        for (const auto& mit : mits) {
            ccf.mitigations.push_back(mit.description);
        }
        
        ccf.adequately_mitigated = (calculateMitigationEffectiveness(scenario.scenario_id) > 0.9);
        
        ssa->addCommonCauseFailure(ccf);
    }
    
    Logger::info("Synchronized " + std::to_string(scenarios_.size()) + " scenarios with SSA");
}

std::vector<CommonCauseFailure> CommonModeAnalysis::exportToSSAFormat() const {
    std::vector<CommonCauseFailure> ccf_list;
    
    for (const auto& scenario : scenarios_) {
        CommonCauseFailure ccf;
        ccf.id = scenario.scenario_id;
        ccf.description = scenario.description;
        ccf.affected_items = scenario.affected_components;
        ccf.severity = scenario.severity_if_all_fail;
        
        auto mits = getMitigationsForScenario(scenario.scenario_id);
        for (const auto& mit : mits) {
            ccf.mitigations.push_back(mit.description);
        }
        
        ccf.adequately_mitigated = (calculateMitigationEffectiveness(scenario.scenario_id) > 0.9);
        
        ccf_list.push_back(ccf);
    }
    
    return ccf_list;
}

bool CommonModeAnalysis::verifyARP4754ACompliance() const {
    // Check key compliance requirements
    
    // 1. All catastrophic scenarios must be mitigated
    auto catastrophic = getCatastrophicScenarios();
    for (const auto& scenario : catastrophic) {
        if (calculateMitigationEffectiveness(scenario.scenario_id) < 0.99) {
            return false;
        }
    }
    
    // 2. Independence verification must be complete
    if (independence_results_.empty() && !component_locations_.empty()) {
        return false;  // No independence verification performed
    }
    
    // 3. All identified scenarios must have mitigations defined
    for (const auto& scenario : scenarios_) {
        if (scenario.severity_if_all_fail <= FailureConditionCategory::MAJOR) {
            if (getMitigationsForScenario(scenario.scenario_id).empty()) {
                return false;
            }
        }
    }
    
    return true;
}

std::vector<std::string> CommonModeAnalysis::getComplianceGaps() const {
    std::vector<std::string> gaps;
    
    // Check catastrophic scenario mitigation
    auto catastrophic = getCatastrophicScenarios();
    for (const auto& scenario : catastrophic) {
        double effectiveness = calculateMitigationEffectiveness(scenario.scenario_id);
        if (effectiveness < 0.99) {
            gaps.push_back("Catastrophic scenario " + scenario.scenario_id + 
                          " insufficiently mitigated (" + 
                          std::to_string(static_cast<int>(effectiveness * 100)) + "%)");
        }
    }
    
    // Check independence violations
    for (const auto& [pair_id, result] : independence_results_) {
        if (!result.meets_requirements) {
            gaps.push_back("Independence violation: " + result.component_1 + 
                          " - " + result.component_2);
        }
    }
    
    // Check unmitigated scenarios
    for (const auto& scenario : scenarios_) {
        if (scenario.severity_if_all_fail <= FailureConditionCategory::MAJOR) {
            if (getMitigationsForScenario(scenario.scenario_id).empty()) {
                gaps.push_back("No mitigation defined for scenario: " + scenario.scenario_id);
            }
        }
    }
    
    return gaps;
}

// Helper functions implementation
double CommonModeAnalysis::calculatePhysicalSeparation(const ComponentLocation& loc1, const ComponentLocation& loc2) const {
    double dx = loc1.x_position - loc2.x_position;
    double dy = loc1.y_position - loc2.y_position;
    double dz = loc1.z_position - loc2.z_position;
    
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

bool CommonModeAnalysis::isInSameZone(const std::string& comp1, const std::string& comp2) const {
    auto loc1 = getComponentLocation(comp1);
    auto loc2 = getComponentLocation(comp2);
    
    return loc1.zone == loc2.zone;
}

bool CommonModeAnalysis::sharesPowerSource(const std::string& comp1, const std::string& comp2) const {
    // Simplified implementation
    // In real system would check actual power architecture
    
    // Example: Components ending with 'A' on one bus, 'B' on another
    if (comp1.empty() || comp2.empty()) return false;
    
    char suffix1 = comp1.back();
    char suffix2 = comp2.back();
    
    return suffix1 == suffix2;
}

bool CommonModeAnalysis::sharesDataSource(const std::string& comp1, const std::string& comp2) const {
    // Simplified implementation
    // Check if components share common data sources
    
    // Example: FMS data dependency
    if ((comp1.find("FMS") != std::string::npos) && 
        (comp2.find("FMS") != std::string::npos)) {
        return true;
    }
    
    return false;
}

std::vector<std::string> CommonModeAnalysis::getComponentsInZone(ZoneType zone) const {
    std::vector<std::string> components;
    
    for (const auto& [comp_id, location] : component_locations_) {
        if (location.zone == zone) {
            components.push_back(comp_id);
        }
    }
    
    return components;
}

CommonModeCategory CommonModeAnalysis::categorizeEnvironmentalThreat(const EnvironmentalExposure& exposure) const {
    // All environmental threats fall under ENVIRONMENTAL category
    return CommonModeCategory::ENVIRONMENTAL;
}

// SoftwareCommonModeAnalyzer implementation
void SoftwareCommonModeAnalyzer::registerSoftwareComponent(const SoftwareComponent& component) {
    software_components_[component.component_id] = component;
}

SoftwareCommonModeAnalyzer::SoftwareDiversity SoftwareCommonModeAnalyzer::analyzeDiversity(
    const std::string& comp1, const std::string& comp2) {
    
    SoftwareDiversity diversity;
    diversity.component_pair_id = comp1 + "_" + comp2;
    
    auto it1 = software_components_.find(comp1);
    auto it2 = software_components_.find(comp2);
    
    if (it1 == software_components_.end() || it2 == software_components_.end()) {
        return diversity;  // Components not found
    }
    
    const auto& sw1 = it1->second;
    const auto& sw2 = it2->second;
    
    // Algorithm diversity
    std::set<std::string> alg1(sw1.algorithms_used.begin(), sw1.algorithms_used.end());
    std::set<std::string> alg2(sw2.algorithms_used.begin(), sw2.algorithms_used.end());
    std::vector<std::string> common_alg;
    std::set_intersection(alg1.begin(), alg1.end(), alg2.begin(), alg2.end(),
                         std::back_inserter(common_alg));
    
    diversity.algorithm_diversity = 1.0 - (common_alg.size() / 
                                          static_cast<double>(std::max(alg1.size(), alg2.size())));
    
    // Implementation diversity
    diversity.implementation_diversity = (sw1.version != sw2.version) ? 0.5 : 0.0;
    diversity.implementation_diversity += (sw1.compiler != sw2.compiler) ? 0.5 : 0.0;
    
    // Team diversity
    diversity.team_diversity = (sw1.development_team != sw2.development_team) ? 1.0 : 0.0;
    
    // Tool diversity
    diversity.tool_diversity = (sw1.compiler != sw2.compiler) ? 1.0 : 0.0;
    
    // Overall score
    diversity.overall_diversity_score = (diversity.algorithm_diversity + 
                                       diversity.implementation_diversity +
                                       diversity.team_diversity +
                                       diversity.tool_diversity) / 4.0;
    
    // Common elements
    diversity.common_elements = common_alg;
    if (sw1.compiler == sw2.compiler) {
        diversity.common_elements.push_back("Compiler: " + sw1.compiler);
    }
    
    // Common libraries
    std::set<std::string> lib1(sw1.libraries_used.begin(), sw1.libraries_used.end());
    std::set<std::string> lib2(sw2.libraries_used.begin(), sw2.libraries_used.end());
    std::vector<std::string> common_lib;
    std::set_intersection(lib1.begin(), lib1.end(), lib2.begin(), lib2.end(),
                         std::back_inserter(common_lib));
    
    for (const auto& lib : common_lib) {
        diversity.common_elements.push_back("Library: " + lib);
    }
    
    return diversity;
}

std::vector<std::string> SoftwareCommonModeAnalyzer::findCommonSoftwareElements() {
    std::vector<std::string> common_elements;
    
    // Find elements common to multiple components
    std::map<std::string, int> algorithm_count;
    std::map<std::string, int> library_count;
    std::map<std::string, int> compiler_count;
    
    for (const auto& [id, comp] : software_components_) {
        for (const auto& alg : comp.algorithms_used) {
            algorithm_count[alg]++;
        }
        for (const auto& lib : comp.libraries_used) {
            library_count[lib]++;
        }
        compiler_count[comp.compiler]++;
    }
    
    // Report elements used by multiple components
    for (const auto& [alg, count] : algorithm_count) {
        if (count > 1) {
            common_elements.push_back("Algorithm '" + alg + "' used by " + 
                                    std::to_string(count) + " components");
        }
    }
    
    for (const auto& [lib, count] : library_count) {
        if (count > 1) {
            common_elements.push_back("Library '" + lib + "' used by " + 
                                    std::to_string(count) + " components");
        }
    }
    
    for (const auto& [compiler, count] : compiler_count) {
        if (count > 1) {
            common_elements.push_back("Compiler '" + compiler + "' used by " + 
                                    std::to_string(count) + " components");
        }
    }
    
    return common_elements;
}

std::vector<CommonModeScenario> SoftwareCommonModeAnalyzer::identifySoftwareCommonModes() {
    std::vector<CommonModeScenario> scenarios;
    
    auto common_elements = findCommonSoftwareElements();
    
    // Create scenarios for significant commonalities
    if (!common_elements.empty()) {
        CommonModeScenario sw_common;
        sw_common.scenario_id = "SW_COMMON_001";
        sw_common.description = "Common software elements across redundant channels";
        sw_common.category = CommonModeCategory::DESIGN;
        sw_common.severity_if_all_fail = FailureConditionCategory::CATASTROPHIC;
        sw_common.contributing_factors = common_elements;
        
        // Find affected components
        for (const auto& [id, comp] : software_components_) {
            sw_common.affected_components.push_back(id);
        }
        
        scenarios.push_back(sw_common);
    }
    
    // Check for insufficient diversity
    if (software_components_.size() >= 2) {
        auto it1 = software_components_.begin();
        auto it2 = std::next(it1);
        
        auto diversity = analyzeDiversity(it1->first, it2->first);
        if (diversity.overall_diversity_score < 0.7) {
            CommonModeScenario low_diversity;
            low_diversity.scenario_id = "SW_DIVERSITY_001";
            low_diversity.description = "Insufficient software diversity between redundant channels";
            low_diversity.category = CommonModeCategory::DESIGN;
            low_diversity.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
            low_diversity.affected_components = {it1->first, it2->first};
            low_diversity.contributing_factors = diversity.common_elements;
            
            scenarios.push_back(low_diversity);
        }
    }
    
    return scenarios;
}

// CommonModeAnalysisFactory implementation
std::unique_ptr<CommonModeAnalysis> CommonModeAnalysisFactory::createForDualRedundantSystem() {
    auto cma = std::make_unique<CommonModeAnalysis>();
    
    // Configure for dual redundancy
    cma->setMinimumSeparationDistance(2.0);  // 2 meters
    cma->setSeverityThreshold(FailureConditionCategory::HAZARDOUS);
    
    // Add standard dual-channel components
    ComponentLocation fcc_a_loc = {"FCC_A", ZoneType::AVIONICS_BAY, 1.0, 0.0, 0.0, 2.0};
    ComponentLocation fcc_b_loc = {"FCC_B", ZoneType::AVIONICS_BAY, 3.0, 0.0, 0.0, 2.0};
    
    cma->registerComponent("FCC_A", fcc_a_loc);
    cma->registerComponent("FCC_B", fcc_b_loc);
    
    addStandardEnvironmentalData(*cma);
    addStandardMitigations(*cma);
    
    return cma;
}

std::unique_ptr<CommonModeAnalysis> CommonModeAnalysisFactory::createForTripleRedundantSystem() {
    auto cma = std::make_unique<CommonModeAnalysis>();
    
    // Configure for triple redundancy
    cma->setMinimumSeparationDistance(1.5);  // Can be closer with triple redundancy
    cma->setSeverityThreshold(FailureConditionCategory::CATASTROPHIC);
    
    // Add triple-channel components
    ComponentLocation fcc_a_loc = {"FCC_A", ZoneType::AVIONICS_BAY, 1.0, 0.0, 0.0, 1.5};
    ComponentLocation fcc_b_loc = {"FCC_B", ZoneType::AVIONICS_BAY, 2.5, 0.0, 0.0, 1.5};
    ComponentLocation fcc_c_loc = {"FCC_C", ZoneType::AFT_FUSELAGE, 10.0, 0.0, 0.0, 1.5};
    
    cma->registerComponent("FCC_A", fcc_a_loc);
    cma->registerComponent("FCC_B", fcc_b_loc);
    cma->registerComponent("FCC_C", fcc_c_loc);
    
    addStandardEnvironmentalData(*cma);
    addStandardMitigations(*cma);
    
    return cma;
}

std::unique_ptr<CommonModeAnalysis> CommonModeAnalysisFactory::createForAutopilotSystem() {
    auto cma = createForDualRedundantSystem();
    
    // Add autopilot-specific components
    ComponentLocation sensor_group_a = {"SENSOR_GROUP_A", ZoneType::NOSE, 0.0, 0.0, 0.0, 1.0};
    ComponentLocation sensor_group_b = {"SENSOR_GROUP_B", ZoneType::NOSE, 0.0, 1.0, 0.0, 1.0};
    ComponentLocation mode_panel = {"MODE_CONTROL_PANEL", ZoneType::COCKPIT, 0.0, 0.0, 1.0, 0.5};
    
    cma->registerComponent("SENSOR_GROUP_A", sensor_group_a);
    cma->registerComponent("SENSOR_GROUP_B", sensor_group_b);
    cma->registerComponent("MODE_CONTROL_PANEL", mode_panel);
    
    // Add autopilot-specific scenarios
    CommonModeScenario pitot_ice;
    pitot_ice.scenario_id = "AP_PITOT_ICE";
    pitot_ice.description = "Pitot tube icing affecting all airspeed sources";
    pitot_ice.category = CommonModeCategory::ENVIRONMENTAL;
    pitot_ice.affected_components = {"PITOT_1", "PITOT_2", "PITOT_3"};
    pitot_ice.severity_if_all_fail = FailureConditionCategory::HAZARDOUS;
    pitot_ice.probability_estimate = 1e-5;
    pitot_ice.contributing_factors = {"Icing conditions", "Heater failure"};
    
    cma->addCommonModeScenario(pitot_ice);
    
    return cma;
}

void CommonModeAnalysisFactory::addStandardEnvironmentalData(CommonModeAnalysis& cma) {
    // Avionics bay
    EnvironmentalExposure avionics_env;
    avionics_env.zone = ZoneType::AVIONICS_BAY;
    avionics_env.temperature_max_c = 70;
    avionics_env.temperature_min_c = -40;
    avionics_env.vibration_g_rms = 2.0;
    avionics_env.humidity_percent_max = 95;
    avionics_env.altitude_max_ft = 45000;
    avionics_env.electromagnetic_field_v_per_m = 200;
    avionics_env.lightning_exposure = true;
    avionics_env.fluid_exposure = false;
    avionics_env.fire_zone = false;
    
    cma.setZoneEnvironment(ZoneType::AVIONICS_BAY, avionics_env);
    
    // Engine zones
    EnvironmentalExposure engine_env;
    engine_env.zone = ZoneType::LEFT_ENGINE;
    engine_env.temperature_max_c = 150;
    engine_env.temperature_min_c = -55;
    engine_env.vibration_g_rms = 10.0;
    engine_env.humidity_percent_max = 100;
    engine_env.altitude_max_ft = 45000;
    engine_env.electromagnetic_field_v_per_m = 100;
    engine_env.lightning_exposure = false;
    engine_env.fluid_exposure = true;
    engine_env.fire_zone = true;
    
    cma.setZoneEnvironment(ZoneType::LEFT_ENGINE, engine_env);
    cma.setZoneEnvironment(ZoneType::RIGHT_ENGINE, engine_env);
}

void CommonModeAnalysisFactory::addStandardMitigations(CommonModeAnalysis& cma) {
    // Lightning protection
    CommonModeMitigation lightning_mit;
    lightning_mit.mitigation_id = "MIT_LIGHT_001";
    lightning_mit.scenario_id = "ENV_LIGHTNING_001";
    lightning_mit.description = "Lightning protection via shielding and surge suppression";
    lightning_mit.addresses_category = CommonModeCategory::ENVIRONMENTAL;
    lightning_mit.provides_independence = {IndependenceType::ELECTRICAL};
    lightning_mit.effectiveness_factor = 0.95;
    lightning_mit.implementation_status = "Implemented";
    lightning_mit.verification_method = "Lightning test per DO-160";
    lightning_mit.verified = true;
    
    cma.addMitigation(lightning_mit);
    
    // Physical separation
    CommonModeMitigation separation_mit;
    separation_mit.mitigation_id = "MIT_SEP_001";
    separation_mit.scenario_id = "INST_PROX_001";
    separation_mit.description = "Physical separation of redundant components";
    separation_mit.addresses_category = CommonModeCategory::INSTALLATION;
    separation_mit.provides_independence = {IndependenceType::PHYSICAL};
    separation_mit.effectiveness_factor = 0.90;
    separation_mit.implementation_status = "Implemented";
    separation_mit.verification_method = "Installation inspection";
    separation_mit.verified = true;
    
    cma.addMitigation(separation_mit);
    
    // Software diversity
    CommonModeMitigation sw_diversity;
    sw_diversity.mitigation_id = "MIT_SW_001";
    sw_diversity.scenario_id = "DES_SW_001";
    sw_diversity.description = "Diverse software implementation and V&V";
    sw_diversity.addresses_category = CommonModeCategory::DESIGN;
    sw_diversity.provides_independence = {IndependenceType::SOFTWARE, IndependenceType::FUNCTIONAL};
    sw_diversity.effectiveness_factor = 0.85;
    sw_diversity.implementation_status = "Partial";
    sw_diversity.verification_method = "Independent code review";
    sw_diversity.verified = false;
    
    cma.addMitigation(sw_diversity);
}

} // namespace safety
} // namespace ap