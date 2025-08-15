#ifndef COMMON_MODE_ANALYSIS_H
#define COMMON_MODE_ANALYSIS_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <set>
#include "system_safety_assessment.h"
#include "ap_types.h"

namespace ap {
namespace safety {

/**
 * @brief Common Mode Analysis (CMA) engine for ARP4754A compliance
 * 
 * This class implements comprehensive Common Mode Analysis to identify
 * and evaluate potential common cause failures that could affect multiple
 * systems or components simultaneously. It provides:
 * - Zonal safety analysis
 * - Particular risk assessment 
 * - Common cause failure identification
 * - Independence verification
 * - Mitigation effectiveness evaluation
 */

// Common mode failure categories
enum class CommonModeCategory {
    ENVIRONMENTAL,      // Temperature, vibration, EMI, moisture
    DESIGN,            // Common design errors, software bugs
    MANUFACTURING,     // Component batch defects, assembly errors
    INSTALLATION,      // Wiring errors, proximity issues
    MAINTENANCE,       // Common maintenance errors
    POWER,            // Power supply failures
    DATA,             // Common data source errors
    HUMAN_FACTORS     // Crew errors, procedures
};

// Zone types for zonal analysis
enum class ZoneType {
    NOSE,
    COCKPIT,
    FORWARD_FUSELAGE,
    CENTER_FUSELAGE,
    AFT_FUSELAGE,
    LEFT_WING,
    RIGHT_WING,
    LEFT_ENGINE,
    RIGHT_ENGINE,
    TAIL,
    AVIONICS_BAY,
    WHEEL_WELL
};

// Independence types
enum class IndependenceType {
    PHYSICAL,          // Physical separation
    ELECTRICAL,        // Electrical isolation
    DATA,             // Data path independence
    SOFTWARE,         // Software diversity
    FUNCTIONAL,       // Functional independence
    TEMPORAL          // Time-based independence
};

/**
 * @brief Component location for zonal analysis
 */
struct ComponentLocation {
    std::string component_id;
    ZoneType zone;
    double x_position;      // Position in aircraft coordinates
    double y_position;
    double z_position;
    double separation_distance;  // Minimum separation from redundant components
    std::chrono::system_clock::time_point last_updated;
};

/**
 * @brief Environmental exposure data
 */
struct EnvironmentalExposure {
    ZoneType zone;
    double temperature_max_c;
    double temperature_min_c;
    double vibration_g_rms;
    double humidity_percent_max;
    double altitude_max_ft;
    double electromagnetic_field_v_per_m;
    bool lightning_exposure;
    bool fluid_exposure;
    bool fire_zone;
};

/**
 * @brief Common mode failure scenario
 */
struct CommonModeScenario {
    std::string scenario_id;
    std::string description;
    CommonModeCategory category;
    std::vector<std::string> affected_components;
    std::vector<ZoneType> affected_zones;
    FailureConditionCategory severity_if_all_fail;
    double probability_estimate;
    std::vector<std::string> contributing_factors;
    std::vector<std::string> detection_methods;
    std::chrono::system_clock::time_point identified_date;
};

/**
 * @brief Independence verification result
 */
struct IndependenceVerification {
    std::string component_pair_id;
    std::string component_1;
    std::string component_2;
    std::map<IndependenceType, bool> independence_achieved;
    std::vector<std::string> independence_violations;
    double overall_independence_score;  // 0.0 to 1.0
    bool meets_requirements;
    std::string verification_evidence;
};

/**
 * @brief Mitigation strategy for common mode failures
 */
struct CommonModeMitigation {
    std::string mitigation_id;
    std::string scenario_id;  // Links to CommonModeScenario
    std::string description;
    CommonModeCategory addresses_category;
    std::vector<IndependenceType> provides_independence;
    double effectiveness_factor;  // 0.0 to 1.0
    std::string implementation_status;
    std::string verification_method;
    bool verified;
};

/**
 * @brief Common Mode Analysis engine
 */
class CommonModeAnalysis {
public:
    CommonModeAnalysis();
    ~CommonModeAnalysis();
    
    // Component registration and location
    void registerComponent(const std::string& component_id, const ComponentLocation& location);
    void updateComponentLocation(const std::string& component_id, const ComponentLocation& location);
    ComponentLocation getComponentLocation(const std::string& component_id) const;
    
    // Environmental data
    void setZoneEnvironment(ZoneType zone, const EnvironmentalExposure& exposure);
    EnvironmentalExposure getZoneEnvironment(ZoneType zone) const;
    
    // Common mode scenario analysis
    void addCommonModeScenario(const CommonModeScenario& scenario);
    std::vector<CommonModeScenario> getScenarios() const;
    std::vector<CommonModeScenario> getScenariosByCategory(CommonModeCategory category) const;
    std::vector<CommonModeScenario> getCatastrophicScenarios() const;
    
    // Independence verification
    IndependenceVerification verifyIndependence(
        const std::string& component_1,
        const std::string& component_2);
    
    std::vector<IndependenceVerification> verifySystemIndependence(
        const std::vector<std::string>& critical_components);
    
    bool checkPhysicalSeparation(
        const std::string& component_1,
        const std::string& component_2,
        double required_separation_m);
    
    bool checkElectricalIsolation(
        const std::string& component_1,
        const std::string& component_2);
    
    // Mitigation management
    void addMitigation(const CommonModeMitigation& mitigation);
    std::vector<CommonModeMitigation> getMitigations() const;
    std::vector<CommonModeMitigation> getMitigationsForScenario(const std::string& scenario_id) const;
    double calculateMitigationEffectiveness(const std::string& scenario_id) const;
    
    // Analysis functions
    std::vector<CommonModeScenario> performZonalAnalysis(ZoneType zone);
    std::vector<CommonModeScenario> identifyEnvironmentalThreats();
    std::vector<CommonModeScenario> identifyDesignCommonalities();
    std::vector<CommonModeScenario> identifyInstallationRisks();
    
    // Automated common mode detection
    std::vector<CommonModeScenario> detectCommonModes(
        const std::vector<std::string>& component_list);
    
    std::vector<std::pair<std::string, std::string>> findProximityViolations(
        double min_separation_m);
    
    std::vector<std::string> findCommonPowerDependencies();
    std::vector<std::string> findCommonDataDependencies();
    
    // Risk assessment
    double calculateCommonModeRisk(const CommonModeScenario& scenario) const;
    std::map<std::string, double> calculateSystemCommonModeRisks() const;
    
    // Reporting
    std::string generateCommonModeReport() const;
    std::string generateZonalSafetyReport(ZoneType zone) const;
    std::string generateIndependenceReport() const;
    std::string generateMitigationStatusReport() const;
    
    // Integration with SSA
    void syncWithSystemSafetyAssessment(std::shared_ptr<SystemSafetyAssessment> ssa);
    std::vector<CommonCauseFailure> exportToSSAFormat() const;
    
    // Compliance checking
    bool verifyARP4754ACompliance() const;
    std::vector<std::string> getComplianceGaps() const;
    
    // Configuration
    void setMinimumSeparationDistance(double distance_m) { min_separation_distance_ = distance_m; }
    void setSeverityThreshold(FailureConditionCategory threshold) { severity_threshold_ = threshold; }
    void enableAutomaticDetection(bool enable) { auto_detection_enabled_ = enable; }

private:
    // Component and location data
    std::map<std::string, ComponentLocation> component_locations_;
    std::map<ZoneType, EnvironmentalExposure> zone_environments_;
    
    // Analysis data
    std::vector<CommonModeScenario> scenarios_;
    std::vector<CommonModeMitigation> mitigations_;
    std::map<std::string, IndependenceVerification> independence_results_;
    
    // Configuration
    double min_separation_distance_;
    FailureConditionCategory severity_threshold_;
    bool auto_detection_enabled_;
    
    // Helper functions
    double calculatePhysicalSeparation(const ComponentLocation& loc1, const ComponentLocation& loc2) const;
    bool isInSameZone(const std::string& comp1, const std::string& comp2) const;
    bool sharesPowerSource(const std::string& comp1, const std::string& comp2) const;
    bool sharesDataSource(const std::string& comp1, const std::string& comp2) const;
    std::vector<std::string> getComponentsInZone(ZoneType zone) const;
    CommonModeCategory categorizeEnvironmentalThreat(const EnvironmentalExposure& exposure) const;
    
    // Analysis algorithms
    void analyzeProximityRisks(std::vector<CommonModeScenario>& scenarios);
    void analyzeEnvironmentalRisks(std::vector<CommonModeScenario>& scenarios);
    void analyzeInstallationRisks(std::vector<CommonModeScenario>& scenarios);
    void analyzeMaintenanceRisks(std::vector<CommonModeScenario>& scenarios);
};

/**
 * @brief Specialized analyzer for software common modes
 */
class SoftwareCommonModeAnalyzer {
public:
    struct SoftwareComponent {
        std::string component_id;
        std::string version;
        std::string compiler;
        std::string development_team;
        std::vector<std::string> algorithms_used;
        std::vector<std::string> libraries_used;
        std::string development_process;
        bool formal_methods_used;
    };
    
    struct SoftwareDiversity {
        std::string component_pair_id;
        double algorithm_diversity;     // 0.0 to 1.0
        double implementation_diversity;
        double team_diversity;
        double tool_diversity;
        double overall_diversity_score;
        std::vector<std::string> common_elements;
    };
    
    void registerSoftwareComponent(const SoftwareComponent& component);
    SoftwareDiversity analyzeDiversity(const std::string& comp1, const std::string& comp2);
    std::vector<std::string> findCommonSoftwareElements();
    std::vector<CommonModeScenario> identifySoftwareCommonModes();
    
private:
    std::map<std::string, SoftwareComponent> software_components_;
};

/**
 * @brief Factory for creating standard common mode analyses
 */
class CommonModeAnalysisFactory {
public:
    static std::unique_ptr<CommonModeAnalysis> createForDualRedundantSystem();
    static std::unique_ptr<CommonModeAnalysis> createForTripleRedundantSystem();
    static std::unique_ptr<CommonModeAnalysis> createForAutopilotSystem();
    
    static void addStandardEnvironmentalData(CommonModeAnalysis& cma);
    static void addStandardMitigations(CommonModeAnalysis& cma);
};

} // namespace safety
} // namespace ap

#endif // COMMON_MODE_ANALYSIS_H