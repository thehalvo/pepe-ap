#ifndef FHA_ARTIFACT_GENERATOR_H
#define FHA_ARTIFACT_GENERATOR_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <functional>
#include <chrono>
#include "system_safety_assessment.h"
#include "hazard_analysis_mapper.h"
#include "aircraft_system_integration.h"

namespace ap {
namespace safety {

/**
 * @brief FHA Artifact Generator for ARP4754A compliance
 * 
 * Generates Functional Hazard Assessment artifacts including:
 * - Aircraft-level function identification
 * - Failure condition classification
 * - Operational phase analysis
 * - Crew workload assessment
 * - Environmental considerations
 * - Compliance documentation
 */

// Aircraft operational phases
enum class FlightPhase {
    PRE_FLIGHT,
    ENGINE_START,
    TAXI_OUT,
    TAKEOFF,
    INITIAL_CLIMB,
    CLIMB,
    CRUISE,
    DESCENT,
    APPROACH,
    LANDING,
    TAXI_IN,
    SHUTDOWN,
    GO_AROUND,
    EMERGENCY
};

// Crew workload levels
enum class CrewWorkload {
    MINIMAL,      // Normal operations
    NORMAL,       // Standard procedures
    HIGH,         // Increased attention required
    EXCESSIVE     // Potentially overwhelming
};

/**
 * @brief Enhanced functional hazard with phase-specific analysis
 */
struct EnhancedFunctionalHazard {
    FunctionalHazard base_hazard;
    std::vector<FlightPhase> applicable_phases;
    std::map<FlightPhase, FailureConditionCategory> phase_severity;
    std::map<FlightPhase, CrewWorkload> phase_workload;
    std::vector<std::string> environmental_factors;
    std::vector<std::string> latent_factors;
    double exposure_time_per_flight_hours;
    bool single_point_failure;
    std::string detection_means;
    std::chrono::system_clock::time_point assessment_date;
};

/**
 * @brief Aircraft function definition for FHA
 */
struct AircraftFunction {
    std::string function_id;
    std::string function_name;
    std::string description;
    std::vector<std::string> implementing_systems;
    std::vector<FlightPhase> active_phases;
    bool is_safety_critical;
    std::string certification_requirement;  // e.g., "14 CFR 25.1329"
};

/**
 * @brief Crew action requirement
 */
struct CrewActionRequirement {
    std::string action_id;
    std::string hazard_id;
    std::string action_description;
    double response_time_seconds;
    CrewWorkload workload_impact;
    std::vector<std::string> required_indications;
    std::string procedure_reference;
    bool is_memory_item;
};

/**
 * @brief FHA compliance checklist item
 */
struct FHAComplianceItem {
    std::string item_id;
    std::string requirement;
    std::string evidence;
    bool is_complete;
    std::string responsible_party;
    std::chrono::system_clock::time_point due_date;
};

/**
 * @brief FHA Artifact Generator
 */
class FHAArtifactGenerator {
public:
    FHAArtifactGenerator(std::shared_ptr<SystemSafetyAssessment> ssa);
    ~FHAArtifactGenerator();
    
    // Aircraft function management
    void defineAircraftFunction(const AircraftFunction& function);
    std::vector<AircraftFunction> getAircraftFunctions() const;
    std::vector<AircraftFunction> getSafetyCriticalFunctions() const;
    
    // Enhanced hazard analysis
    void addEnhancedHazard(const EnhancedFunctionalHazard& hazard);
    std::vector<EnhancedFunctionalHazard> getEnhancedHazards() const;
    std::vector<EnhancedFunctionalHazard> getHazardsByPhase(FlightPhase phase) const;
    std::vector<EnhancedFunctionalHazard> getCatastrophicHazards() const;
    
    // Crew action analysis
    void defineCrewAction(const CrewActionRequirement& action);
    std::vector<CrewActionRequirement> getCrewActions() const;
    std::vector<CrewActionRequirement> getMemoryItems() const;
    CrewWorkload assessCumulativeWorkload(const std::string& hazard_id, FlightPhase phase) const;
    
    // Phase-specific analysis
    std::map<FlightPhase, int> getHazardCountByPhase() const;
    std::vector<EnhancedFunctionalHazard> getCriticalPhaseHazards(FlightPhase phase) const;
    double calculatePhaseRisk(FlightPhase phase) const;
    
    // Environmental analysis
    void addEnvironmentalFactor(const std::string& hazard_id, const std::string& factor);
    std::vector<std::string> getEnvironmentalFactors(const std::string& hazard_id) const;
    std::map<std::string, std::vector<std::string>> getAllEnvironmentalFactors() const;
    
    // FHA document generation
    bool generateFHADocument(const std::string& output_file);
    bool generatePhaseAnalysisReport(const std::string& output_file);
    bool generateCrewWorkloadAssessment(const std::string& output_file);
    bool generateEnvironmentalAssessment(const std::string& output_file);
    bool generateFHAComplianceReport(const std::string& output_file);
    
    // FHA worksheets (per ARP4761)
    bool generateFHAWorksheet(const std::string& output_file, const std::string& function_id);
    bool generateAllFHAWorksheets(const std::string& output_dir);
    
    // Integration with other assessments
    void integrateWithHazardMapper(std::shared_ptr<autopilot::safety::HazardAnalysisMapper> mapper);
    void integrateWithSystemIntegration(std::shared_ptr<integration::SystemIntegrationMonitor> monitor);
    
    // Validation and compliance
    std::vector<std::string> validateFHA() const;
    std::vector<FHAComplianceItem> getComplianceChecklist() const;
    bool isARPCompliant() const;
    
    // Configuration
    void setOrganizationName(const std::string& name) { organization_name_ = name; }
    void setAircraftType(const std::string& type) { aircraft_type_ = type; }
    void setCertificationBasis(const std::string& basis) { certification_basis_ = basis; }

private:
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<integration::SystemIntegrationMonitor> system_monitor_;
    
    // FHA data
    std::vector<AircraftFunction> aircraft_functions_;
    std::vector<EnhancedFunctionalHazard> enhanced_hazards_;
    std::vector<CrewActionRequirement> crew_actions_;
    std::map<std::string, std::vector<std::string>> environmental_factors_;
    
    // Configuration
    std::string organization_name_;
    std::string aircraft_type_;
    std::string certification_basis_;
    
    // Helper methods
    std::string getPhaseString(FlightPhase phase) const;
    std::string getWorkloadString(CrewWorkload workload) const;
    std::string generateDocumentHeader(const std::string& title) const;
    std::string generateTimestamp() const;
    
    // Analysis methods
    FailureConditionCategory determineWorstCaseSeverity(const EnhancedFunctionalHazard& hazard) const;
    std::vector<std::string> identifyAffectedFunctions(const std::string& hazard_id) const;
    double calculateHazardExposure(const EnhancedFunctionalHazard& hazard) const;
    
    // Worksheet generation
    std::string generateWorksheetHeader(const AircraftFunction& function) const;
    std::string generateHazardRow(const EnhancedFunctionalHazard& hazard, FlightPhase phase) const;
    std::string generateCrewActionSection(const std::string& hazard_id) const;
};

/**
 * @brief Standard FHA templates factory
 */
class FHATemplateFactory {
public:
    // Create standard autopilot FHA
    static std::unique_ptr<FHAArtifactGenerator> createAutopilotFHA(
        std::shared_ptr<SystemSafetyAssessment> ssa);
    
    // Create transport category aircraft FHA
    static std::unique_ptr<FHAArtifactGenerator> createTransportCategoryFHA(
        std::shared_ptr<SystemSafetyAssessment> ssa,
        const std::string& aircraft_type);
    
    // Add standard aircraft functions
    static void addStandardAutopilotFunctions(FHAArtifactGenerator& generator);
    static void addStandardFlightControlFunctions(FHAArtifactGenerator& generator);
    static void addStandardNavigationFunctions(FHAArtifactGenerator& generator);
    
    // Add standard hazards
    static void addStandardAutopilotHazards(FHAArtifactGenerator& generator);
    static void addStandardEnvironmentalFactors(FHAArtifactGenerator& generator);
    static void addStandardCrewActions(FHAArtifactGenerator& generator);
};

} // namespace safety
} // namespace ap

#endif // FHA_ARTIFACT_GENERATOR_H