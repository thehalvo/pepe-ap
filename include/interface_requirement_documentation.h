#ifndef INTERFACE_REQUIREMENT_DOCUMENTATION_H
#define INTERFACE_REQUIREMENT_DOCUMENTATION_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include "system_safety_assessment.h"
#include "arp4754a_ssa_integration.h"
#include "certification.h"

namespace ap {
namespace certification {

/**
 * @brief Interface Requirement Documentation Framework for ARP4754A
 *
 * This framework provides comprehensive interface requirement documentation
 * between system components as required by ARP4754A. It ensures complete
 * definition, validation, and verification of all interfaces including:
 * - Data interfaces (ARINC 429, CAN, Ethernet)
 * - Power interfaces
 * - Control interfaces
 * - Timing and synchronization interfaces
 */

/**
 * @brief Interface type enumeration
 */
enum class InterfaceType {
    DATA,           ///< Data communication interface
    POWER,          ///< Power supply interface
    CONTROL,        ///< Control/command interface
    TIMING,         ///< Timing/synchronization interface
    DISCRETE,       ///< Discrete signal interface
    ANALOG,         ///< Analog signal interface
    MECHANICAL      ///< Mechanical interface
};

/**
 * @brief Data interface protocol types
 */
enum class DataProtocol {
    ARINC429,       ///< ARINC 429 aviation data bus
    ARINC664,       ///< ARINC 664 (AFDX)
    CANBUS,         ///< CAN bus
    ETHERNET,       ///< Standard Ethernet
    MIL_STD_1553,   ///< Military standard data bus
    RS232,          ///< Serial RS-232
    RS485,          ///< Serial RS-485
    CUSTOM          ///< Custom protocol
};

/**
 * @brief Interface criticality level
 */
enum class InterfaceCriticality {
    SAFETY_CRITICAL,    ///< Loss would have safety impact
    MISSION_CRITICAL,   ///< Loss would affect mission
    OPERATIONAL,        ///< Loss would affect operations
    NON_CRITICAL       ///< Loss has minimal impact
};

/**
 * @brief Detailed interface specification
 */
struct InterfaceSpecification {
    std::string spec_id;
    std::string interface_id;
    InterfaceType type;

    // Data interface specifics
    std::optional<DataProtocol> data_protocol;
    std::optional<uint32_t> data_rate_bps;
    std::optional<uint32_t> max_latency_ms;
    std::optional<double> bit_error_rate;

    // Power interface specifics
    std::optional<double> voltage_nominal;
    std::optional<double> voltage_tolerance_percent;
    std::optional<double> current_max_amps;
    std::optional<double> power_max_watts;

    // Timing interface specifics
    std::optional<double> frequency_hz;
    std::optional<double> jitter_max_us;
    std::optional<double> accuracy_ppm;

    // General specifications
    std::map<std::string, std::string> custom_specs;
    std::vector<std::string> standards_compliance; ///< e.g., "DO-160G", "MIL-STD-461"
};

/**
 * @brief Interface validation test case
 */
struct InterfaceTestCase {
    std::string test_id;
    std::string interface_id;
    std::string test_name;
    std::string test_description;
    std::string test_procedure;
    std::vector<std::string> prerequisites;
    std::map<std::string, std::string> expected_results;
    std::map<std::string, std::string> actual_results;
    bool passed;
    std::string performed_by;
    std::chrono::system_clock::time_point test_date;
    std::string test_evidence_path; ///< Path to test logs/data
};

/**
 * @brief Interface Control Document (ICD) reference
 */
struct ICDReference {
    std::string icd_id;
    std::string document_number;
    std::string revision;
    std::string title;
    std::chrono::system_clock::time_point issue_date;
    std::vector<std::string> interface_ids; ///< Interfaces covered by this ICD
    std::string document_location;
    bool is_approved;
    std::string approved_by;
};

/**
 * @brief Interface compatibility matrix entry
 */
struct InterfaceCompatibility {
    std::string source_interface_id;
    std::string target_interface_id;
    bool is_compatible;
    std::vector<std::string> compatibility_issues;
    std::vector<std::string> required_adaptations;
    bool verified;
    std::string verification_method;
};

/**
 * @brief Interface failure mode
 */
struct InterfaceFailureMode {
    std::string failure_id;
    std::string interface_id;
    std::string failure_description;
    safety::FailureConditionCategory impact_category;
    double failure_rate_per_hour;
    std::vector<std::string> failure_effects;
    std::vector<std::string> detection_methods;
    std::vector<std::string> mitigations;
    bool is_latent;
};

/**
 * @brief Interface monitoring requirement
 */
struct InterfaceMonitoring {
    std::string monitoring_id;
    std::string interface_id;
    std::string parameter_name;
    std::string monitoring_method;
    double sampling_rate_hz;
    std::pair<double, double> normal_range;
    std::pair<double, double> alert_thresholds;
    std::string alert_action;
    bool continuous_monitoring;
};

/**
 * @brief Enhanced interface requirement with complete documentation
 */
struct EnhancedInterfaceRequirement {
    safety::InterfaceRequirement base_requirement;
    InterfaceSpecification specification;
    InterfaceCriticality criticality;
    std::vector<InterfaceTestCase> test_cases;
    std::vector<InterfaceFailureMode> failure_modes;
    std::vector<InterfaceMonitoring> monitoring_requirements;
    std::string icd_reference;
    certification::DesignAssuranceLevel interface_dal;
    std::map<std::string, std::string> performance_requirements;
    std::map<std::string, std::string> environmental_requirements;
};

/**
 * @brief Interface Requirement Documentation Manager
 */
class InterfaceRequirementDocumentation {
public:
    /**
     * @brief Constructor
     * @param ssa System Safety Assessment reference
     * @param integration SSA Integration reference
     */
    InterfaceRequirementDocumentation(
        std::shared_ptr<safety::SystemSafetyAssessment> ssa,
        std::shared_ptr<safety::ARP4754ASSAIntegration> integration);

    ~InterfaceRequirementDocumentation();

    // Interface requirement management
    void defineInterfaceRequirement(const EnhancedInterfaceRequirement& requirement);
    EnhancedInterfaceRequirement getInterfaceRequirement(const std::string& interface_id) const;
    std::vector<EnhancedInterfaceRequirement> getAllInterfaceRequirements() const;
    std::vector<EnhancedInterfaceRequirement> getInterfacesByType(InterfaceType type) const;
    std::vector<EnhancedInterfaceRequirement> getInterfacesByCriticality(InterfaceCriticality criticality) const;

    // Interface specification
    void defineInterfaceSpecification(const std::string& interface_id, const InterfaceSpecification& spec);
    InterfaceSpecification getInterfaceSpecification(const std::string& interface_id) const;
    bool validateSpecificationCompleteness(const std::string& interface_id) const;

    // Test case management
    void addTestCase(const std::string& interface_id, const InterfaceTestCase& test_case);
    void updateTestResult(const std::string& test_id, bool passed, const std::map<std::string, std::string>& results);
    std::vector<InterfaceTestCase> getTestCases(const std::string& interface_id) const;
    double getTestCoverage(const std::string& interface_id) const;

    // ICD management
    void registerICD(const ICDReference& icd);
    std::vector<ICDReference> getAllICDs() const;
    ICDReference getICDForInterface(const std::string& interface_id) const;
    std::vector<std::string> getInterfacesWithoutICD() const;

    // Compatibility analysis
    void defineCompatibility(const InterfaceCompatibility& compatibility);
    bool checkCompatibility(const std::string& source_id, const std::string& target_id) const;
    std::vector<InterfaceCompatibility> getAllCompatibilityIssues() const;
    std::map<std::pair<std::string, std::string>, bool> generateCompatibilityMatrix() const;

    // Failure analysis
    void defineFailureMode(const std::string& interface_id, const InterfaceFailureMode& failure_mode);
    std::vector<InterfaceFailureMode> getFailureModes(const std::string& interface_id) const;
    double calculateInterfaceReliability(const std::string& interface_id) const;
    std::vector<InterfaceFailureMode> getCriticalFailureModes() const;

    // Monitoring requirements
    void defineMonitoringRequirement(const std::string& interface_id, const InterfaceMonitoring& monitoring);
    std::vector<InterfaceMonitoring> getMonitoringRequirements(const std::string& interface_id) const;
    bool validateMonitoringCoverage(const std::string& interface_id) const;

    // Analysis and validation
    std::vector<std::string> performInterfaceCompletionCheck() const;
    std::vector<std::string> performInterfaceConsistencyCheck() const;
    std::vector<std::string> performInterfaceHazardAnalysis() const;
    bool validateAllInterfaces() const;

    // Report generation
    bool generateInterfaceRequirementReport(const std::string& output_file);
    bool generateInterfaceSpecificationDocument(const std::string& output_file);
    bool generateInterfaceTestReport(const std::string& output_file);
    bool generateICDTraceabilityMatrix(const std::string& output_file);
    bool generateInterfaceCompatibilityReport(const std::string& output_file);
    bool generateInterfaceFailureAnalysis(const std::string& output_file);
    bool generateInterfaceMonitoringPlan(const std::string& output_file);

    // Comprehensive documentation
    bool generateComprehensiveInterfaceDocumentation(const std::string& output_dir);

    // Data import/export
    bool exportInterfaceData(const std::string& file_path) const;
    bool importInterfaceData(const std::string& file_path);

    // Metrics and statistics
    struct InterfaceMetrics {
        int total_interfaces;
        std::map<InterfaceType, int> interfaces_by_type;
        std::map<InterfaceCriticality, int> interfaces_by_criticality;
        int interfaces_with_complete_specs;
        int interfaces_fully_tested;
        int interfaces_with_icd;
        double average_test_coverage;
        int unresolved_compatibility_issues;
        int critical_failure_modes;
    };

    InterfaceMetrics calculateMetrics() const;

    // Configuration
    void setProjectName(const std::string& name) { project_name_ = name; }
    void setRequireICD(bool require) { require_icd_ = require; }
    void setMinTestCoverage(double coverage) { min_test_coverage_ = coverage; }

private:
    std::shared_ptr<safety::SystemSafetyAssessment> ssa_;
    std::shared_ptr<safety::ARP4754ASSAIntegration> integration_;

    // Interface data
    std::map<std::string, EnhancedInterfaceRequirement> interface_requirements_;
    std::vector<ICDReference> icd_documents_;
    std::map<std::pair<std::string, std::string>, InterfaceCompatibility> compatibility_matrix_;

    // Configuration
    std::string project_name_;
    bool require_icd_;
    double min_test_coverage_;

    // Helper methods
    std::string generateTimestamp() const;
    std::string interfaceTypeToString(InterfaceType type) const;
    std::string protocolToString(DataProtocol protocol) const;
    std::string criticalityToString(InterfaceCriticality criticality) const;

    // Validation helpers
    bool isSpecificationComplete(const InterfaceSpecification& spec) const;
    bool areInterfacesCompatible(const EnhancedInterfaceRequirement& source,
                                 const EnhancedInterfaceRequirement& target) const;
    bool hasAdequateMonitoring(const std::string& interface_id) const;

    // Analysis helpers
    std::vector<std::string> findOrphanInterfaces() const;
    std::vector<std::string> findUntestedInterfaces() const;
    std::vector<std::string> findHighRiskInterfaces() const;
};

/**
 * @brief Factory for creating standard interface requirements
 */
class InterfaceRequirementFactory {
public:
    // Create standard autopilot interface requirements
    static std::unique_ptr<InterfaceRequirementDocumentation> createAutopilotInterfaces(
        std::shared_ptr<safety::SystemSafetyAssessment> ssa,
        std::shared_ptr<safety::ARP4754ASSAIntegration> integration);

    // Add standard interface types
    static void addDataInterfaces(InterfaceRequirementDocumentation& doc);
    static void addPowerInterfaces(InterfaceRequirementDocumentation& doc);
    static void addControlInterfaces(InterfaceRequirementDocumentation& doc);

    // Add standard test cases
    static void addDataInterfaceTests(InterfaceRequirementDocumentation& doc);
    static void addPowerInterfaceTests(InterfaceRequirementDocumentation& doc);
    static void addTimingTests(InterfaceRequirementDocumentation& doc);

    // Add standard failure modes
    static void addCommonFailureModes(InterfaceRequirementDocumentation& doc);
};

/**
 * @brief Interface analyzer for system-wide interface analysis
 */
class InterfaceAnalyzer {
public:
    /**
     * @brief Analyze interface complexity
     * @param doc Interface documentation
     * @return Complexity metrics
     */
    static std::map<std::string, double> analyzeComplexity(
        const InterfaceRequirementDocumentation& doc);

    /**
     * @brief Analyze interface reliability
     * @param doc Interface documentation
     * @return Reliability predictions by interface
     */
    static std::map<std::string, double> analyzeReliability(
        const InterfaceRequirementDocumentation& doc);

    /**
     * @brief Generate interface dependency graph
     * @param doc Interface documentation
     * @return Adjacency list representation of dependencies
     */
    static std::map<std::string, std::vector<std::string>> generateDependencyGraph(
        const InterfaceRequirementDocumentation& doc);

    /**
     * @brief Identify critical interface paths
     * @param doc Interface documentation
     * @return List of critical paths through interfaces
     */
    static std::vector<std::vector<std::string>> identifyCriticalPaths(
        const InterfaceRequirementDocumentation& doc);
};

} // namespace certification
} // namespace ap

#endif // INTERFACE_REQUIREMENT_DOCUMENTATION_H