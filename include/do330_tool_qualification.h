#pragma once

#include <mutex>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <optional>
#include <functional>
#include <set>

namespace ap {

/**
 * DO-330 Tool Qualification Documentation Framework
 *
 * Per DO-178C Section 12.2, tools whose output is used without independent
 * verification require qualification per DO-330. This module provides the
 * framework for generating and managing Tool Qualification Data (TQD) packages
 * for Python certification tools used in DAL A verification.
 *
 * Qualified tools requiring TQD packages:
 *   mcdc_proof_generator.py       : MC/DC coverage proof generation (TQL-2)
 *   mcdc_analysis_tool.py         : MC/DC coverage analysis (TQL-2)
 *   requirements_traceability_tool.py : RTM verification (TQL-3)
 *   automated_rtm_generator.py    : RTM generation (TQL-3)
 *   structural_coverage_analyzer.py : Structural coverage analysis (TQL-2)
 *   comprehensive_certification_report_generator.py : Report generation (TQL-5)
 *
 * Requirements addressed:
 *   CR-SW-01: DAL A MC/DC coverage verification
 *   CR-SW-02: DAL B decision coverage verification
 *   CR-SW-03: Verification artifact traceability
 *   CR-DEL-01: Requirements Traceability Matrix production
 *   CR-DEL-02: Structural Coverage Analysis Report production
 *   VR-FCC-02: Structural coverage analysis per DO-178C
 *   VR-FCC-05: Requirements traceability maintenance
 */

/**
 * DO-330 Tool Qualification Level definitions
 * TQL determines which qualification objectives apply
 */
enum class ToolQualificationLevel {
    TQL_1,  // Output becomes part of airborne software, could insert errors
    TQL_2,  // Verifies/tests airborne software, could fail to detect errors
    TQL_3,  // Generates data that directly becomes verification evidence
    TQL_4,  // Automates processes that could fail to detect errors
    TQL_5   // Automates processes with no impact on airborne software
};

/**
 * DO-330 Qualification Objective Categories
 */
enum class QualificationObjectiveCategory {
    TOOL_PLANNING,              // Tool qualification planning
    TOOL_REQUIREMENTS,          // Tool operational requirements
    TOOL_DEVELOPMENT,           // Tool development processes
    TOOL_VERIFICATION,          // Tool verification activities
    TOOL_CONFIGURATION_MGMT,    // Tool configuration management
    TOOL_QUALITY_ASSURANCE,     // Tool quality assurance
    TOOL_ACCOMPLISHMENT_SUMMARY // Final accomplishment documentation
};

/**
 * DO-330 Individual Qualification Objective
 */
struct DO330QualificationObjective {
    std::string objective_id;
    std::string objective_name;
    std::string description;
    QualificationObjectiveCategory category;
    bool applicable_tql_1;
    bool applicable_tql_2;
    bool applicable_tql_3;
    bool applicable_tql_4;
    bool applicable_tql_5;
    std::string verification_method;
    std::string acceptance_criteria;
    bool satisfied;
    std::string evidence_reference;
    std::string satisfying_activity;
    std::chrono::system_clock::time_point completion_date;
    std::string reviewer;
    std::string review_notes;
};

/**
 * Tool Operational Requirements (TOR) Document
 * Specifies each tool's intended function and operational environment
 */
struct ToolOperationalRequirements {
    std::string tor_document_id;
    std::string tool_name;
    std::string tool_version;
    std::string tool_identification;
    std::chrono::system_clock::time_point creation_date;
    std::string author;
    std::string approval_status;

    std::string tool_purpose;
    std::string functional_description;
    std::vector<std::string> intended_uses;
    std::vector<std::string> operational_constraints;

    struct OperationalEnvironment {
        std::string operating_system;
        std::string os_version_minimum;
        std::string python_version;
        std::vector<std::string> required_libraries;
        std::vector<std::string> required_tools;
        std::string memory_requirements;
        std::string storage_requirements;
    } operational_environment;

    struct InputSpecification {
        std::string input_name;
        std::string input_format;
        std::string input_description;
        std::string validation_criteria;
        bool required;
    };
    std::vector<InputSpecification> input_specifications;

    struct OutputSpecification {
        std::string output_name;
        std::string output_format;
        std::string output_description;
        std::string correctness_criteria;
        bool certification_relevant;
    };
    std::vector<OutputSpecification> output_specifications;

    std::vector<std::string> known_limitations;
    std::vector<std::string> usage_restrictions;
    std::string error_handling_behavior;
    std::vector<std::string> installation_instructions;
    std::vector<std::string> configuration_instructions;
};

/**
 * Tool Qualification Plan (TQP)
 * Details the qualification approach and activities for each tool
 */
struct ToolQualificationPlan {
    std::string tqp_document_id;
    std::string tool_name;
    std::string tool_version;
    ToolQualificationLevel target_tql;
    std::chrono::system_clock::time_point plan_date;
    std::string author;
    std::string approval_status;
    std::string approver;
    std::chrono::system_clock::time_point approval_date;

    std::string qualification_scope;
    std::string qualification_approach;
    std::vector<std::string> qualification_activities;
    std::vector<std::string> verification_methods;

    struct QualificationMilestone {
        std::string milestone_id;
        std::string milestone_name;
        std::string description;
        std::chrono::system_clock::time_point planned_date;
        std::chrono::system_clock::time_point actual_date;
        std::string status;
        std::vector<std::string> deliverables;
    };
    std::vector<QualificationMilestone> milestones;

    struct ResourceRequirement {
        std::string resource_type;
        std::string resource_description;
        std::string allocation;
    };
    std::vector<ResourceRequirement> resource_requirements;

    std::vector<std::string> applicable_do330_objectives;
    std::map<std::string, std::string> objective_satisfaction_approach;
    std::vector<std::string> verification_environment;
    std::string configuration_management_approach;
    std::string quality_assurance_approach;
    std::vector<std::string> problem_reporting_procedures;
};

/**
 * Qualification Test Case for demonstrating tool correct output
 */
struct QualificationTestCase {
    std::string test_case_id;
    std::string test_name;
    std::string description;
    std::string tool_name;
    std::string tool_version;
    ToolQualificationLevel applicable_tql;

    std::string test_objective;
    std::vector<std::string> requirements_verified;
    std::string test_category;

    struct TestInput {
        std::string input_name;
        std::string input_value;
        std::string input_source;
    };
    std::vector<TestInput> test_inputs;

    struct ExpectedResult {
        std::string result_name;
        std::string expected_value;
        std::string tolerance;
        std::string comparison_method;
    };
    std::vector<ExpectedResult> expected_results;

    std::string test_procedure;
    std::vector<std::string> preconditions;
    std::vector<std::string> postconditions;
    std::string pass_criteria;
    std::string fail_criteria;

    std::string execution_status;
    std::chrono::system_clock::time_point execution_date;
    std::string executed_by;
    std::vector<std::string> actual_results;
    std::string test_verdict;
    std::string failure_analysis;
    std::string evidence_artifact;
};

/**
 * DO-330 Objectives Checklist
 * Shows which objectives have been satisfied for each tool
 */
struct DO330ObjectivesChecklist {
    std::string checklist_id;
    std::string tool_name;
    std::string tool_version;
    ToolQualificationLevel tql;
    std::chrono::system_clock::time_point checklist_date;
    std::string prepared_by;
    std::string reviewed_by;
    std::string approval_status;

    struct ObjectiveEntry {
        std::string objective_id;
        std::string objective_description;
        bool applicable;
        bool satisfied;
        std::string satisfaction_method;
        std::string evidence_reference;
        std::string notes;
    };
    std::vector<ObjectiveEntry> planning_objectives;
    std::vector<ObjectiveEntry> requirements_objectives;
    std::vector<ObjectiveEntry> development_objectives;
    std::vector<ObjectiveEntry> verification_objectives;
    std::vector<ObjectiveEntry> configuration_objectives;
    std::vector<ObjectiveEntry> qa_objectives;

    int total_applicable_objectives;
    int total_satisfied_objectives;
    double compliance_percentage;
    std::string overall_status;
    std::vector<std::string> open_items;
};

/**
 * Tool Qualification Data (TQD) Package
 * Complete qualification package for each tool
 */
struct ToolQualificationData {
    std::string tqd_package_id;
    std::string tool_name;
    std::string tool_version;
    ToolQualificationLevel tql;
    std::chrono::system_clock::time_point package_date;
    std::string package_version;

    ToolOperationalRequirements tor_document;
    ToolQualificationPlan tqp_document;
    DO330ObjectivesChecklist objectives_checklist;
    std::vector<QualificationTestCase> qualification_tests;

    struct ToolVerificationResults {
        std::string verification_report_id;
        std::chrono::system_clock::time_point verification_date;
        int total_tests_executed;
        int tests_passed;
        int tests_failed;
        double pass_rate;
        std::vector<std::string> failed_test_ids;
        std::vector<std::string> observations;
        std::string overall_verdict;
    } verification_results;

    struct ToolAccomplishmentSummary {
        std::string summary_id;
        std::chrono::system_clock::time_point summary_date;
        std::string tool_identification;
        ToolQualificationLevel achieved_tql;
        std::string qualification_scope_summary;
        std::vector<std::string> qualification_activities_completed;
        std::vector<std::string> compliance_statement;
        std::vector<std::string> deviations;
        std::vector<std::string> open_problem_reports;
        std::string certification_basis;
        std::string approval_status;
        std::string approver;
        std::chrono::system_clock::time_point approval_date;
    } accomplishment_summary;

    bool qualification_complete;
    bool certification_credit_available;
    std::string certification_credit_scope;
    std::chrono::system_clock::time_point qualification_expiration;
};

/**
 * Certification Tool Registry Entry
 * Registration information for tools requiring DO-330 qualification
 */
struct CertificationToolEntry {
    std::string tool_id;
    std::string tool_name;
    std::string tool_path;
    std::string tool_version;
    std::string tool_description;
    ToolQualificationLevel required_tql;
    std::vector<std::string> dal_applications;
    std::vector<std::string> certification_dependencies;
    bool qualification_required;
    bool independent_verification_available;
    std::string tqd_package_reference;
    std::string qualification_status;
};

/**
 * DO-330 Tool Qualification Manager
 * Manages qualification data and evidence for all certification tools
 */
class DO330ToolQualificationManager {
public:
    static DO330ToolQualificationManager& getInstance();

    DO330ToolQualificationManager(const DO330ToolQualificationManager&) = delete;
    DO330ToolQualificationManager& operator=(const DO330ToolQualificationManager&) = delete;

    /**
     * Register a certification tool requiring qualification
     */
    bool registerCertificationTool(const CertificationToolEntry& tool_entry);

    /**
     * Get list of all registered certification tools
     */
    std::vector<CertificationToolEntry> getRegisteredTools() const;

    /**
     * Create Tool Operational Requirements document
     */
    ToolOperationalRequirements createTOR(
        const std::string& tool_name,
        const std::string& tool_version,
        const std::string& purpose,
        const std::vector<std::string>& intended_uses);

    /**
     * Create Tool Qualification Plan
     */
    ToolQualificationPlan createTQP(
        const std::string& tool_name,
        const std::string& tool_version,
        ToolQualificationLevel target_tql,
        const std::vector<std::string>& qualification_activities);

    /**
     * Generate DO-330 objectives checklist for specified TQL
     */
    DO330ObjectivesChecklist generateObjectivesChecklist(
        const std::string& tool_name,
        const std::string& tool_version,
        ToolQualificationLevel tql);

    /**
     * Create qualification test case
     */
    QualificationTestCase createQualificationTest(
        const std::string& tool_name,
        const std::string& test_name,
        const std::string& test_objective,
        const std::vector<std::string>& requirements_verified);

    /**
     * Execute qualification test case and record results
     */
    bool executeQualificationTest(
        QualificationTestCase& test_case,
        const std::function<bool(const QualificationTestCase&)>& test_executor);

    /**
     * Generate complete TQD package for a tool
     */
    ToolQualificationData generateTQDPackage(
        const std::string& tool_name,
        const std::string& tool_version,
        ToolQualificationLevel tql);

    /**
     * Verify qualification status of a tool
     */
    bool verifyToolQualification(const std::string& tool_name) const;

    /**
     * Get TQD package for a tool
     */
    std::optional<ToolQualificationData> getTQDPackage(
        const std::string& tool_name) const;

    /**
     * Update objective satisfaction status
     */
    bool updateObjectiveStatus(
        const std::string& tool_name,
        const std::string& objective_id,
        bool satisfied,
        const std::string& evidence_reference);

    /**
     * Generate Tool Accomplishment Summary
     */
    ToolQualificationData::ToolAccomplishmentSummary generateAccomplishmentSummary(
        const std::string& tool_name);

    /**
     * Export TQD package to files
     */
    bool exportTQDPackage(
        const std::string& tool_name,
        const std::string& output_directory);

    /**
     * Generate certification evidence report for all tools
     */
    std::string generateCertificationEvidenceReport() const;

    /**
     * Check compliance with DO-330 objectives for TQL
     */
    std::pair<bool, std::vector<std::string>> checkDO330Compliance(
        const std::string& tool_name,
        ToolQualificationLevel required_tql) const;

    /**
     * Get standard DO-330 objectives for TQL level
     */
    std::vector<DO330QualificationObjective> getApplicableObjectives(
        ToolQualificationLevel tql) const;

    /**
     * Initialize pre built TOR for MC/DC Proof Generator
     */
    ToolOperationalRequirements createMCDCProofGeneratorTOR();

    /**
     * Initialize pre built TOR for MC/DC Analysis Tool
     */
    ToolOperationalRequirements createMCDCAnalysisToolTOR();

    /**
     * Initialize pre built TOR for Requirements Traceability Tool
     */
    ToolOperationalRequirements createRequirementsTraceabilityToolTOR();

    /**
     * Initialize pre built TOR for Automated RTM Generator
     */
    ToolOperationalRequirements createAutomatedRTMGeneratorTOR();

    /**
     * Initialize pre built TOR for Structural Coverage Analyzer
     */
    ToolOperationalRequirements createStructuralCoverageAnalyzerTOR();

    /**
     * Initialize pre built TOR for Certification Report Generator
     */
    ToolOperationalRequirements createCertificationReportGeneratorTOR();

    /**
     * Initialize all Python certification tools with TQD packages
     */
    bool initializeAllCertificationTools();

    /**
     * Generate qualification test suite for a tool
     */
    std::vector<QualificationTestCase> generateQualificationTestSuite(
        const std::string& tool_name,
        ToolQualificationLevel tql);

    /**
     * Execute full qualification test suite for a tool
     */
    ToolQualificationData::ToolVerificationResults executeQualificationTestSuite(
        const std::string& tool_name);

    /**
     * Generate XML manifest for TQD package
     */
    std::string generateTQDManifestXML(const std::string& tool_name) const;

    /**
     * Generate HTML summary report for TQD package
     */
    std::string generateTQDSummaryHTML(const std::string& tool_name) const;

private:
    DO330ToolQualificationManager();

    std::map<std::string, CertificationToolEntry> registered_tools_;
    std::map<std::string, ToolQualificationData> tqd_packages_;
    std::map<std::string, ToolOperationalRequirements> tor_documents_;
    std::map<std::string, ToolQualificationPlan> tqp_documents_;
    std::map<std::string, std::vector<QualificationTestCase>> qualification_tests_;
    std::vector<DO330QualificationObjective> all_do330_objectives_;
    mutable std::mutex mutex_;

    void initializeDO330Objectives();
    std::string generateDocumentId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    bool validateTORDocument(const ToolOperationalRequirements& tor) const;
    bool validateTQPDocument(const ToolQualificationPlan& tqp) const;
    std::vector<std::string> getApplicableObjectiveIds(ToolQualificationLevel tql) const;
};

/**
 * Helper function to convert TQL to string representation
 */
inline std::string tqlToString(ToolQualificationLevel tql) {
    switch (tql) {
        case ToolQualificationLevel::TQL_1: return "TQL-1";
        case ToolQualificationLevel::TQL_2: return "TQL-2";
        case ToolQualificationLevel::TQL_3: return "TQL-3";
        case ToolQualificationLevel::TQL_4: return "TQL-4";
        case ToolQualificationLevel::TQL_5: return "TQL-5";
        default: return "Unknown";
    }
}

/**
 * Helper function to parse TQL from string
 */
inline ToolQualificationLevel stringToTQL(const std::string& str) {
    if (str == "TQL-1" || str == "TQL1") return ToolQualificationLevel::TQL_1;
    if (str == "TQL-2" || str == "TQL2") return ToolQualificationLevel::TQL_2;
    if (str == "TQL-3" || str == "TQL3") return ToolQualificationLevel::TQL_3;
    if (str == "TQL-4" || str == "TQL4") return ToolQualificationLevel::TQL_4;
    if (str == "TQL-5" || str == "TQL5") return ToolQualificationLevel::TQL_5;
    return ToolQualificationLevel::TQL_5;
}

/**
 * Get TQL required for tool based on DAL and tool type
 */
inline ToolQualificationLevel getTQLForDAL(
    const std::string& dal,
    bool output_is_airborne_software,
    bool tool_can_insert_errors) {

    if (output_is_airborne_software && tool_can_insert_errors) {
        return ToolQualificationLevel::TQL_1;
    }
    if (output_is_airborne_software) {
        return ToolQualificationLevel::TQL_2;
    }
    if (dal == "A" || dal == "B") {
        return ToolQualificationLevel::TQL_3;
    }
    return ToolQualificationLevel::TQL_5;
}

}  // namespace ap
