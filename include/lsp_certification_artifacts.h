#ifndef LSP_CERTIFICATION_ARTIFACTS_H
#define LSP_CERTIFICATION_ARTIFACTS_H

#include "loadable_software_parts_manager.h"
#include "certification_artifacts_generator.h"
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>

namespace autopilot {

struct LSPCertificationData {
    // DO-178C Software Life Cycle Data
    struct SoftwareLifeCycleData {
        std::string software_requirements;
        std::string design_description;
        std::string source_code_listing;
        std::string executable_object_code;
        std::string verification_cases_procedures;
        std::string verification_results;
        std::string problem_reports;
        std::string configuration_index;
        std::string accomplishment_summary;
    };
    
    // ARINC 665 Compliance Data
    struct ARINC665ComplianceData {
        std::string load_header_definition;
        std::string target_hardware_identification;
        std::string data_load_initialization;
        std::string load_verification_check_values;
        std::string compatibility_check_data;
        std::string load_operation_manual;
    };
    
    // Verification Evidence
    struct VerificationEvidence {
        std::map<std::string, bool> requirements_coverage;
        std::map<std::string, float> structural_coverage;
        std::vector<std::string> test_cases_executed;
        std::vector<std::string> test_results;
        std::chrono::system_clock::time_point verification_date;
        std::string verification_environment;
    };
    
    // Certification Status
    struct CertificationStatus {
        std::string part_number;
        std::string software_version;
        std::string certification_level;  // DAL-A, DAL-B, etc.
        std::string certification_authority;  // FAA, EASA, etc.
        std::string approval_number;
        std::chrono::system_clock::time_point approval_date;
        std::chrono::system_clock::time_point expiration_date;
        bool is_certified{false};
    };
    
    SoftwareLifeCycleData lifecycle_data;
    ARINC665ComplianceData arinc665_data;
    VerificationEvidence verification_evidence;
    CertificationStatus certification_status;
};

class LSPCertificationArtifactsGenerator {
public:
    LSPCertificationArtifactsGenerator();
    ~LSPCertificationArtifactsGenerator();
    
    // Artifact generation
    bool generateSoftwareCertificationPlan(const std::string& output_path);
    bool generateSoftwareVerificationPlan(const std::string& output_path);
    bool generateSoftwareConfigurationManagementPlan(const std::string& output_path);
    bool generateSoftwareQualityAssurancePlan(const std::string& output_path);
    
    // DO-178C artifacts
    bool generateSoftwareRequirementsData(const LSPHeader& header,
                                        const std::string& output_path);
    bool generateSoftwareDesignDescription(const LSPHeader& header,
                                         const std::string& output_path);
    bool generateVerificationCasesAndProcedures(const LSPHeader& header,
                                              const std::string& output_path);
    bool generateVerificationResults(const LSPLoadResult& result,
                                   const std::string& output_path);
    bool generateAccomplishmentSummary(const LSPCertificationData& data,
                                     const std::string& output_path);
    
    // ARINC 665 artifacts
    bool generateARINC665LoadConfiguration(const LSPHeader& header,
                                         const std::string& output_path);
    bool generateTargetHardwareIdentification(const std::string& output_path);
    bool generateLoadOperationManual(const std::string& output_path);
    
    // Traceability
    struct TraceabilityMatrix {
        std::map<std::string, std::vector<std::string>> req_to_design;
        std::map<std::string, std::vector<std::string>> design_to_code;
        std::map<std::string, std::vector<std::string>> req_to_test;
        std::map<std::string, std::vector<std::string>> test_to_results;
    };
    
    bool generateTraceabilityMatrix(const TraceabilityMatrix& matrix,
                                  const std::string& output_path);
    
    // Coverage analysis
    struct CoverageReport {
        float statement_coverage{0.0f};
        float decision_coverage{0.0f};
        float mcdc_coverage{0.0f};
        std::map<std::string, float> file_coverage;
        std::vector<std::string> uncovered_requirements;
    };
    
    bool generateCoverageReport(const CoverageReport& coverage,
                              const std::string& output_path);
    
    // Problem reporting
    struct ProblemReport {
        std::string problem_id;
        std::string description;
        std::string classification;  // Category 1, 2, 3
        std::string status;  // Open, Closed, Deferred
        std::string resolution;
        std::chrono::system_clock::time_point reported_date;
        std::chrono::system_clock::time_point resolved_date;
    };
    
    bool generateProblemReportLog(const std::vector<ProblemReport>& reports,
                                const std::string& output_path);
    
    // Configuration management
    struct ConfigurationItem {
        std::string item_id;
        std::string name;
        std::string version;
        std::string baseline;
        std::chrono::system_clock::time_point baseline_date;
        std::vector<std::string> dependencies;
    };
    
    bool generateConfigurationIndex(const std::vector<ConfigurationItem>& items,
                                  const std::string& output_path);
    
    // Certification package
    bool generateCompleteCertificationPackage(const LSPCertificationData& data,
                                            const std::string& output_dir);
    
    // Validation
    bool validateCertificationArtifacts(const std::string& artifacts_dir);
    std::vector<std::string> getMissingArtifacts(const std::string& artifacts_dir);
    
    // Templates
    void loadCertificationTemplates(const std::string& templates_dir);
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Compliance checker for LSP certification
class LSPComplianceChecker {
public:
    struct ComplianceResult {
        bool is_compliant{false};
        std::vector<std::string> violations;
        std::vector<std::string> warnings;
        std::map<std::string, bool> objective_compliance;
        float overall_compliance_score{0.0f};
    };
    
    // DO-178C compliance checking
    ComplianceResult checkDO178CCompliance(const LSPCertificationData& data,
                                          const std::string& dal_level);
    
    // ARINC 665 compliance checking
    ComplianceResult checkARINC665Compliance(const LSPHeader& header,
                                           const ARINC665ComplianceData& data);
    
    // ARP4754A system compliance
    ComplianceResult checkSystemCompliance(const LSPCertificationData& data);
    
    // Tool qualification
    bool checkToolQualification(const std::string& tool_name,
                              const std::string& tool_version);
    
    // Environmental qualification
    bool checkEnvironmentalQualification(const std::string& hardware_id);
    
private:
    std::map<std::string, std::vector<std::string>> do178c_objectives_;
    std::map<std::string, std::vector<std::string>> arinc665_requirements_;
};

// Certification evidence collector
class LSPCertificationEvidenceCollector {
public:
    LSPCertificationEvidenceCollector();
    ~LSPCertificationEvidenceCollector();
    
    // Evidence collection
    void startEvidenceCollection(const std::string& part_number);
    void recordLoadEvent(const LSPLoadResult& result);
    void recordVerificationActivity(const std::string& activity,
                                  const std::string& result);
    void recordTestExecution(const std::string& test_id,
                           bool passed,
                           const std::string& details);
    void stopEvidenceCollection();
    
    // Evidence retrieval
    LSPCertificationData getCertificationData() const;
    std::vector<std::string> getEvidenceFiles() const;
    
    // Evidence export
    bool exportEvidence(const std::string& output_dir);
    bool generateEvidenceReport(const std::string& output_path);
    
    // Chain of custody
    struct CustodyRecord {
        std::string evidence_id;
        std::string custodian;
        std::chrono::system_clock::time_point timestamp;
        std::string action;  // Created, Modified, Reviewed, Approved
        std::string hash;    // SHA-256 of evidence
    };
    
    void recordCustodyEvent(const CustodyRecord& record);
    std::vector<CustodyRecord> getCustodyChain(const std::string& evidence_id) const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Factory for certification tools
class CertificationToolsFactory {
public:
    static std::unique_ptr<LSPCertificationArtifactsGenerator> 
        createArtifactsGenerator(const std::string& dal_level);
    
    static std::unique_ptr<LSPComplianceChecker> 
        createComplianceChecker(const std::string& standard);
    
    static std::unique_ptr<LSPCertificationEvidenceCollector>
        createEvidenceCollector();
};

}  // namespace autopilot

#endif  // LSP_CERTIFICATION_ARTIFACTS_H