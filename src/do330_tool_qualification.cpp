#include "do330_tool_qualification.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <filesystem>
#include <random>
#include <ctime>

namespace ap {

DO330ToolQualificationManager& DO330ToolQualificationManager::getInstance() {
    static DO330ToolQualificationManager instance;
    return instance;
}

DO330ToolQualificationManager::DO330ToolQualificationManager() {
    initializeDO330Objectives();
}

void DO330ToolQualificationManager::initializeDO330Objectives() {
    // DO-330 Table A-1: Tool Planning Process Objectives
    all_do330_objectives_.push_back({
        "TQP-1", "Tool Qualification Planning",
        "Tool qualification planning activities are defined and documented",
        QualificationObjectiveCategory::TOOL_PLANNING,
        true, true, true, true, false,
        "Review", "Planning documents exist and are complete",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TQP-2", "Tool Qualification Plan Development",
        "Tool Qualification Plan has been developed",
        QualificationObjectiveCategory::TOOL_PLANNING,
        true, true, true, true, false,
        "Review", "TQP document is complete and approved",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TQP-3", "Transition Criteria Definition",
        "Transition criteria between qualification phases are defined",
        QualificationObjectiveCategory::TOOL_PLANNING,
        true, true, false, false, false,
        "Review", "Transition criteria are documented",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-2: Tool Requirements Process Objectives
    all_do330_objectives_.push_back({
        "TOR-1", "Tool Operational Requirements Definition",
        "Tool Operational Requirements are developed and documented",
        QualificationObjectiveCategory::TOOL_REQUIREMENTS,
        true, true, true, true, false,
        "Review", "TOR document is complete",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TOR-2", "Requirements Accuracy",
        "Tool requirements are accurate and unambiguous",
        QualificationObjectiveCategory::TOOL_REQUIREMENTS,
        true, true, true, false, false,
        "Review/Analysis", "Requirements are verifiable",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TOR-3", "Requirements Traceability",
        "Tool requirements are traceable to certification basis",
        QualificationObjectiveCategory::TOOL_REQUIREMENTS,
        true, true, false, false, false,
        "Review", "Traceability matrix is complete",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TOR-4", "Requirements Completeness",
        "Tool requirements are complete for intended use",
        QualificationObjectiveCategory::TOOL_REQUIREMENTS,
        true, true, true, false, false,
        "Review", "All use cases are covered",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-3: Tool Development Process Objectives (TQL-1 only)
    all_do330_objectives_.push_back({
        "TDE-1", "Tool Design Development",
        "Tool design is developed and documented",
        QualificationObjectiveCategory::TOOL_DEVELOPMENT,
        true, false, false, false, false,
        "Review", "Design documents are complete",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TDE-2", "Tool Coding Standards",
        "Tool coding standards are defined and followed",
        QualificationObjectiveCategory::TOOL_DEVELOPMENT,
        true, false, false, false, false,
        "Review", "Standards are documented and code complies",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TDE-3", "Tool Source Code Review",
        "Tool source code is reviewed",
        QualificationObjectiveCategory::TOOL_DEVELOPMENT,
        true, false, false, false, false,
        "Review", "Code review records exist",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-4: Tool Verification Process Objectives
    all_do330_objectives_.push_back({
        "TVE-1", "Verification Plan Development",
        "Tool verification plan is developed",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, true, true, true, false,
        "Review", "Verification plan is approved",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TVE-2", "Test Case Development",
        "Test cases are developed for tool requirements",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, true, true, true, false,
        "Review", "Test cases trace to requirements",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TVE-3", "Test Procedure Development",
        "Test procedures are developed and documented",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, true, true, false, false,
        "Review", "Test procedures are executable",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TVE-4", "Test Execution",
        "Tool tests are executed and results recorded",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, true, true, true, false,
        "Test", "All tests pass",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TVE-5", "Tool Output Verification",
        "Tool outputs are verified for correctness",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, true, true, false, false,
        "Analysis/Test", "Output matches expected results",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TVE-6", "Structural Coverage Analysis",
        "Structural coverage analysis of tool tests is performed",
        QualificationObjectiveCategory::TOOL_VERIFICATION,
        true, false, false, false, false,
        "Analysis", "Coverage meets objectives",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-5: Configuration Management Process Objectives
    all_do330_objectives_.push_back({
        "TCM-1", "Configuration Identification",
        "Tool and qualification data are uniquely identified",
        QualificationObjectiveCategory::TOOL_CONFIGURATION_MGMT,
        true, true, true, true, false,
        "Review", "Version control is in place",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TCM-2", "Baseline Management",
        "Baselines are established for tool qualification data",
        QualificationObjectiveCategory::TOOL_CONFIGURATION_MGMT,
        true, true, true, false, false,
        "Review", "Baselines are documented",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TCM-3", "Problem Reporting",
        "Tool problems are reported and tracked",
        QualificationObjectiveCategory::TOOL_CONFIGURATION_MGMT,
        true, true, true, true, false,
        "Review", "Problem reports exist",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TCM-4", "Change Control",
        "Changes to tool and qualification data are controlled",
        QualificationObjectiveCategory::TOOL_CONFIGURATION_MGMT,
        true, true, true, false, false,
        "Review", "Change records exist",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-6: Quality Assurance Process Objectives
    all_do330_objectives_.push_back({
        "TQA-1", "QA Plan Development",
        "Tool QA plan is developed",
        QualificationObjectiveCategory::TOOL_QUALITY_ASSURANCE,
        true, true, false, false, false,
        "Review", "QA plan is approved",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TQA-2", "Process Conformance",
        "Tool qualification processes conform to plans",
        QualificationObjectiveCategory::TOOL_QUALITY_ASSURANCE,
        true, true, true, false, false,
        "Audit", "Audit records show conformance",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TQA-3", "Product Conformance",
        "Tool qualification products conform to requirements",
        QualificationObjectiveCategory::TOOL_QUALITY_ASSURANCE,
        true, true, false, false, false,
        "Audit", "Product audits pass",
        false, "", "", {}, "", ""
    });

    // DO-330 Table A-7: Accomplishment Summary Objectives
    all_do330_objectives_.push_back({
        "TAS-1", "Accomplishment Summary Development",
        "Tool Accomplishment Summary is developed",
        QualificationObjectiveCategory::TOOL_ACCOMPLISHMENT_SUMMARY,
        true, true, true, true, false,
        "Review", "Summary document is complete",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TAS-2", "Deviations Documentation",
        "Deviations from plans are documented",
        QualificationObjectiveCategory::TOOL_ACCOMPLISHMENT_SUMMARY,
        true, true, true, false, false,
        "Review", "All deviations are listed",
        false, "", "", {}, "", ""
    });

    all_do330_objectives_.push_back({
        "TAS-3", "Compliance Statement",
        "Compliance with DO-330 is stated",
        QualificationObjectiveCategory::TOOL_ACCOMPLISHMENT_SUMMARY,
        true, true, true, true, false,
        "Review", "Compliance statement is documented",
        false, "", "", {}, "", ""
    });
}

std::string DO330ToolQualificationManager::generateDocumentId(const std::string& prefix) const {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::tm tm = *std::localtime(&time_t);

    std::ostringstream oss;
    oss << prefix << "-"
        << std::put_time(&tm, "%Y%m%d") << "-"
        << std::setfill('0') << std::setw(4)
        << (std::rand() % 10000);
    return oss.str();
}

std::string DO330ToolQualificationManager::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::tm tm = *std::localtime(&time_t);

    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S");
    return oss.str();
}

bool DO330ToolQualificationManager::registerCertificationTool(
    const CertificationToolEntry& tool_entry) {

    std::lock_guard<std::mutex> lock(mutex_);
    registered_tools_[tool_entry.tool_name] = tool_entry;
    return true;
}

std::vector<CertificationToolEntry> DO330ToolQualificationManager::getRegisteredTools() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CertificationToolEntry> tools;
    for (const auto& [name, entry] : registered_tools_) {
        tools.push_back(entry);
    }
    return tools;
}

ToolOperationalRequirements DO330ToolQualificationManager::createTOR(
    const std::string& tool_name,
    const std::string& tool_version,
    const std::string& purpose,
    const std::vector<std::string>& intended_uses) {

    ToolOperationalRequirements tor;
    tor.tor_document_id = generateDocumentId("TOR");
    tor.tool_name = tool_name;
    tor.tool_version = tool_version;
    tor.tool_identification = tool_name + " v" + tool_version;
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "DO-330 Qualification Manager";
    tor.approval_status = "Draft";
    tor.tool_purpose = purpose;
    tor.intended_uses = intended_uses;

    return tor;
}

ToolQualificationPlan DO330ToolQualificationManager::createTQP(
    const std::string& tool_name,
    const std::string& tool_version,
    ToolQualificationLevel target_tql,
    const std::vector<std::string>& qualification_activities) {

    ToolQualificationPlan tqp;
    tqp.tqp_document_id = generateDocumentId("TQP");
    tqp.tool_name = tool_name;
    tqp.tool_version = tool_version;
    tqp.target_tql = target_tql;
    tqp.plan_date = std::chrono::system_clock::now();
    tqp.author = "DO-330 Qualification Manager";
    tqp.approval_status = "Draft";
    tqp.qualification_activities = qualification_activities;

    tqp.applicable_do330_objectives = getApplicableObjectiveIds(target_tql);

    return tqp;
}

std::vector<std::string> DO330ToolQualificationManager::getApplicableObjectiveIds(
    ToolQualificationLevel tql) const {

    std::vector<std::string> applicable_ids;

    for (const auto& obj : all_do330_objectives_) {
        bool applicable = false;
        switch (tql) {
            case ToolQualificationLevel::TQL_1:
                applicable = obj.applicable_tql_1;
                break;
            case ToolQualificationLevel::TQL_2:
                applicable = obj.applicable_tql_2;
                break;
            case ToolQualificationLevel::TQL_3:
                applicable = obj.applicable_tql_3;
                break;
            case ToolQualificationLevel::TQL_4:
                applicable = obj.applicable_tql_4;
                break;
            case ToolQualificationLevel::TQL_5:
                applicable = obj.applicable_tql_5;
                break;
        }

        if (applicable) {
            applicable_ids.push_back(obj.objective_id);
        }
    }

    return applicable_ids;
}

DO330ObjectivesChecklist DO330ToolQualificationManager::generateObjectivesChecklist(
    const std::string& tool_name,
    const std::string& tool_version,
    ToolQualificationLevel tql) {

    DO330ObjectivesChecklist checklist;
    checklist.checklist_id = generateDocumentId("CHK");
    checklist.tool_name = tool_name;
    checklist.tool_version = tool_version;
    checklist.tql = tql;
    checklist.checklist_date = std::chrono::system_clock::now();
    checklist.prepared_by = "DO-330 Qualification Manager";
    checklist.approval_status = "Draft";

    int total_applicable = 0;

    for (const auto& obj : all_do330_objectives_) {
        bool applicable = false;
        switch (tql) {
            case ToolQualificationLevel::TQL_1:
                applicable = obj.applicable_tql_1;
                break;
            case ToolQualificationLevel::TQL_2:
                applicable = obj.applicable_tql_2;
                break;
            case ToolQualificationLevel::TQL_3:
                applicable = obj.applicable_tql_3;
                break;
            case ToolQualificationLevel::TQL_4:
                applicable = obj.applicable_tql_4;
                break;
            case ToolQualificationLevel::TQL_5:
                applicable = obj.applicable_tql_5;
                break;
        }

        if (!applicable) continue;

        total_applicable++;

        DO330ObjectivesChecklist::ObjectiveEntry entry;
        entry.objective_id = obj.objective_id;
        entry.objective_description = obj.description;
        entry.applicable = true;
        entry.satisfied = false;
        entry.satisfaction_method = obj.verification_method;
        entry.evidence_reference = "";
        entry.notes = "";

        switch (obj.category) {
            case QualificationObjectiveCategory::TOOL_PLANNING:
                checklist.planning_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_REQUIREMENTS:
                checklist.requirements_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_DEVELOPMENT:
                checklist.development_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_VERIFICATION:
                checklist.verification_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_CONFIGURATION_MGMT:
                checklist.configuration_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_QUALITY_ASSURANCE:
                checklist.qa_objectives.push_back(entry);
                break;
            case QualificationObjectiveCategory::TOOL_ACCOMPLISHMENT_SUMMARY:
                checklist.qa_objectives.push_back(entry);
                break;
        }
    }

    checklist.total_applicable_objectives = total_applicable;
    checklist.total_satisfied_objectives = 0;
    checklist.compliance_percentage = 0.0;
    checklist.overall_status = "In Progress";

    return checklist;
}

QualificationTestCase DO330ToolQualificationManager::createQualificationTest(
    const std::string& tool_name,
    const std::string& test_name,
    const std::string& test_objective,
    const std::vector<std::string>& requirements_verified) {

    QualificationTestCase test;
    test.test_case_id = generateDocumentId("TC");
    test.test_name = test_name;
    test.tool_name = tool_name;
    test.test_objective = test_objective;
    test.requirements_verified = requirements_verified;
    test.execution_status = "Not Executed";
    test.test_verdict = "Pending";

    return test;
}

bool DO330ToolQualificationManager::executeQualificationTest(
    QualificationTestCase& test_case,
    const std::function<bool(const QualificationTestCase&)>& test_executor) {

    test_case.execution_status = "Executing";
    test_case.execution_date = std::chrono::system_clock::now();

    bool result = test_executor(test_case);

    test_case.execution_status = "Completed";
    test_case.test_verdict = result ? "Pass" : "Fail";

    return result;
}

ToolQualificationData DO330ToolQualificationManager::generateTQDPackage(
    const std::string& tool_name,
    const std::string& tool_version,
    ToolQualificationLevel tql) {

    std::lock_guard<std::mutex> lock(mutex_);

    ToolQualificationData tqd;
    tqd.tqd_package_id = generateDocumentId("TQD");
    tqd.tool_name = tool_name;
    tqd.tool_version = tool_version;
    tqd.tql = tql;
    tqd.package_date = std::chrono::system_clock::now();
    tqd.package_version = "1.0.0";

    // Generate TOR if not already exists
    auto tor_it = tor_documents_.find(tool_name);
    if (tor_it != tor_documents_.end()) {
        tqd.tor_document = tor_it->second;
    } else {
        tqd.tor_document = createTOR(
            tool_name, tool_version,
            "Certification verification tool",
            {"DO-178C DAL A verification", "Certification evidence generation"});
    }

    // Generate TQP if not already exists
    auto tqp_it = tqp_documents_.find(tool_name);
    if (tqp_it != tqp_documents_.end()) {
        tqd.tqp_document = tqp_it->second;
    } else {
        std::vector<std::string> activities = {
            "Tool Operational Requirements definition",
            "Test case development and execution",
            "Tool output verification",
            "Configuration management verification",
            "Accomplishment summary generation"
        };
        tqd.tqp_document = createTQP(tool_name, tool_version, tql, activities);
    }

    // Generate objectives checklist
    tqd.objectives_checklist = generateObjectivesChecklist(tool_name, tool_version, tql);

    // Copy qualification tests
    auto tests_it = qualification_tests_.find(tool_name);
    if (tests_it != qualification_tests_.end()) {
        tqd.qualification_tests = tests_it->second;
    }

    // Initialize verification results
    tqd.verification_results.verification_report_id = generateDocumentId("TVR");
    tqd.verification_results.verification_date = std::chrono::system_clock::now();
    tqd.verification_results.total_tests_executed = 0;
    tqd.verification_results.tests_passed = 0;
    tqd.verification_results.tests_failed = 0;
    tqd.verification_results.pass_rate = 0.0;
    tqd.verification_results.overall_verdict = "Pending";

    // Initialize accomplishment summary
    tqd.accomplishment_summary.summary_id = generateDocumentId("TAS");
    tqd.accomplishment_summary.summary_date = std::chrono::system_clock::now();
    tqd.accomplishment_summary.tool_identification = tool_name + " v" + tool_version;
    tqd.accomplishment_summary.achieved_tql = tql;
    tqd.accomplishment_summary.approval_status = "Draft";

    tqd.qualification_complete = false;
    tqd.certification_credit_available = false;

    tqd_packages_[tool_name] = tqd;

    return tqd;
}

bool DO330ToolQualificationManager::verifyToolQualification(const std::string& tool_name) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return false;
    }

    return it->second.qualification_complete;
}

std::optional<ToolQualificationData> DO330ToolQualificationManager::getTQDPackage(
    const std::string& tool_name) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return std::nullopt;
    }

    return it->second;
}

bool DO330ToolQualificationManager::updateObjectiveStatus(
    const std::string& tool_name,
    const std::string& objective_id,
    bool satisfied,
    const std::string& evidence_reference) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return false;
    }

    auto& checklist = it->second.objectives_checklist;
    auto update_entry = [&](std::vector<DO330ObjectivesChecklist::ObjectiveEntry>& objectives) {
        for (auto& entry : objectives) {
            if (entry.objective_id == objective_id) {
                entry.satisfied = satisfied;
                entry.evidence_reference = evidence_reference;
                return true;
            }
        }
        return false;
    };

    if (update_entry(checklist.planning_objectives)) return true;
    if (update_entry(checklist.requirements_objectives)) return true;
    if (update_entry(checklist.development_objectives)) return true;
    if (update_entry(checklist.verification_objectives)) return true;
    if (update_entry(checklist.configuration_objectives)) return true;
    if (update_entry(checklist.qa_objectives)) return true;

    return false;
}

ToolQualificationData::ToolAccomplishmentSummary DO330ToolQualificationManager::generateAccomplishmentSummary(
    const std::string& tool_name) {

    std::lock_guard<std::mutex> lock(mutex_);

    ToolQualificationData::ToolAccomplishmentSummary summary;

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        summary.summary_id = generateDocumentId("TAS");
        summary.approval_status = "Error: Tool not found";
        return summary;
    }

    auto& tqd = it->second;
    summary = tqd.accomplishment_summary;

    // Update with current status
    summary.summary_date = std::chrono::system_clock::now();

    // Calculate compliance
    auto& checklist = tqd.objectives_checklist;
    int satisfied = 0;
    auto count_satisfied = [&](const std::vector<DO330ObjectivesChecklist::ObjectiveEntry>& objectives) {
        for (const auto& entry : objectives) {
            if (entry.satisfied) satisfied++;
        }
    };

    count_satisfied(checklist.planning_objectives);
    count_satisfied(checklist.requirements_objectives);
    count_satisfied(checklist.development_objectives);
    count_satisfied(checklist.verification_objectives);
    count_satisfied(checklist.configuration_objectives);
    count_satisfied(checklist.qa_objectives);

    checklist.total_satisfied_objectives = satisfied;
    if (checklist.total_applicable_objectives > 0) {
        checklist.compliance_percentage =
            (static_cast<double>(satisfied) / checklist.total_applicable_objectives) * 100.0;
    }

    summary.compliance_statement.push_back(
        "DO-330 " + tqlToString(tqd.tql) + " objectives compliance: " +
        std::to_string(static_cast<int>(checklist.compliance_percentage)) + "%");

    if (checklist.compliance_percentage >= 100.0) {
        summary.approval_status = "Ready for Approval";
        tqd.qualification_complete = true;
        tqd.certification_credit_available = true;
    } else {
        summary.approval_status = "Incomplete";
    }

    return summary;
}

ToolOperationalRequirements DO330ToolQualificationManager::createMCDCProofGeneratorTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-MCDC-PG");
    tor.tool_name = "mcdc_proof_generator.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "MC/DC Proof Generator v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Generate formal proofs of MC/DC coverage for DO-178C DAL A certification by "
                       "analyzing test execution paths and verifying that all conditions independently "
                       "affect decision outcomes";

    tor.functional_description = "The tool extracts all decisions and conditions from source files, "
                                 "loads test execution data, analyzes test vectors for each decision, "
                                 "generates independence proofs for each condition, validates all proofs, "
                                 "and produces certification evidence packages";

    tor.intended_uses = {
        "DO-178C DAL A MC/DC coverage proof generation",
        "Certification evidence generation for structural coverage",
        "Independence verification for all conditions within decisions",
        "Truth table generation for complex decisions",
        "Test vector analysis and validation"
    };

    tor.operational_constraints = {
        "Tool shall be executed in a controlled development environment",
        "Tool shall be used with properly instrumented source code",
        "Tool shall be configured to analyze only safety critical modules",
        "Tool output shall be reviewed by qualified personnel"
    };

    tor.operational_environment.operating_system = "Linux/macOS/Windows";
    tor.operational_environment.os_version_minimum = "Linux 4.x, macOS 10.14, Windows 10";
    tor.operational_environment.python_version = "3.8 or higher";
    tor.operational_environment.required_libraries = {
        "argparse", "json", "pathlib", "dataclasses", "xml.etree.ElementTree"
    };
    tor.operational_environment.memory_requirements = "Minimum 4GB RAM";
    tor.operational_environment.storage_requirements = "500MB available space";

    tor.input_specifications = {
        {"source_files", "C/C++ source files", "Source code containing decisions to analyze", "Valid C/C++ syntax", true},
        {"build_dir", "Directory path", "Directory containing build artifacts", "Valid path exists", true},
        {"gcov_data", "GCOV files", "Test execution coverage data", "Valid GCOV format", false}
    };

    tor.output_specifications = {
        {"proofs", "JSON/XML", "Formal MC/DC coverage proofs", "All conditions have independence proofs", true},
        {"truth_tables", "JSON", "Truth tables for all decisions", "Complete for all decisions", true},
        {"evidence_package", "Directory", "Certification evidence artifacts", "Contains all required documents", true}
    };

    tor.known_limitations = {
        "Does not support assembly language analysis",
        "Requires GCOV compatible compiler for execution data",
        "Maximum decision complexity of 16 conditions",
        "Does not analyze dynamically generated code"
    };

    tor.usage_restrictions = {
        "Tool shall only be used for verification, not for modifying source code",
        "Results shall be independently reviewed for DAL A applications",
        "Tool configuration shall be baseline controlled"
    };

    tor.error_handling_behavior = "Tool reports all errors to stderr and returns non zero exit code. "
                                  "Partial results are not generated on error.";

    tor_documents_["mcdc_proof_generator.py"] = tor;
    return tor;
}

ToolOperationalRequirements DO330ToolQualificationManager::createMCDCAnalysisToolTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-MCDC-AT");
    tor.tool_name = "mcdc_analysis_tool.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "MC/DC Analysis Tool v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Analyze GCOV coverage data to verify MC/DC coverage requirements for "
                       "DAL A components including Flight Envelope Protection 200ms timing validation";

    tor.functional_description = "The tool parses GCOV coverage data, identifies all decisions "
                                 "and conditions in analyzed source files, determines MC/DC "
                                 "coverage status for each condition, and generates DO-178C "
                                 "compliant coverage reports";

    tor.intended_uses = {
        "DO-178C DAL A MC/DC coverage analysis",
        "FEP intervention timing validation (200ms requirement)",
        "Stall protection state transition coverage verification",
        "Stick shaker activation logic coverage verification",
        "Certification timing validation"
    };

    tor.operational_constraints = {
        "Tool shall process GCOV data from instrumented builds only",
        "Tool shall analyze components classified as DAL A",
        "Analysis results shall trace to specific requirement IDs",
        "Tool output shall indicate gaps requiring resolution"
    };

    tor.operational_environment.operating_system = "Linux/macOS/Windows";
    tor.operational_environment.os_version_minimum = "Linux 4.x, macOS 10.14, Windows 10";
    tor.operational_environment.python_version = "3.8 or higher";
    tor.operational_environment.required_libraries = {
        "argparse", "json", "re", "subprocess", "pathlib", "dataclasses"
    };
    tor.operational_environment.required_tools = {"gcov", "lcov"};
    tor.operational_environment.memory_requirements = "Minimum 8GB RAM";
    tor.operational_environment.storage_requirements = "1GB available space";

    tor.input_specifications = {
        {"build_dir", "Directory path", "Build directory with coverage data", "Contains .gcda/.gcno files", true},
        {"output", "File path", "Output report path", "Valid writable path", true}
    };

    tor.output_specifications = {
        {"coverage_report", "JSON", "MC/DC coverage analysis report", "Contains coverage metrics for all components", true},
        {"gaps_report", "JSON", "Uncovered paths report", "Lists all uncovered decisions and conditions", true}
    };

    tor.known_limitations = {
        "Requires GCC compatible compiler with gcov support",
        "Does not support LLVM coverage format directly",
        "Analysis time scales with codebase size"
    };

    tor.error_handling_behavior = "Tool validates all inputs before processing. Invalid inputs "
                                  "result in error message and non zero exit code.";

    tor_documents_["mcdc_analysis_tool.py"] = tor;
    return tor;
}

ToolOperationalRequirements DO330ToolQualificationManager::createRequirementsTraceabilityToolTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-RTM");
    tor.tool_name = "requirements_traceability_tool.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "Requirements Traceability Tool v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Verify bidirectional traceability between high level requirements, "
                       "software requirements, design data, verification cases, and test results "
                       "as required by DO-178C Section 6.3.1 for DAL A systems";

    tor.functional_description = "The tool scans source code for requirement annotations, "
                                 "parses requirements database, builds traceability matrix, "
                                 "identifies gaps in bidirectional traceability, and generates "
                                 "certification compliant reports";

    tor.intended_uses = {
        "DO-178C DAL A bidirectional traceability verification",
        "Requirements coverage analysis for CR-DEL-01 compliance",
        "Design to requirement traceability verification",
        "Test case to requirement traceability verification",
        "Orphan code detection"
    };

    tor.input_specifications = {
        {"source_dir", "Directory path", "Source code directory", "Valid path with source files", true},
        {"requirements", "YAML file", "Requirements database", "Valid YAML format", true},
        {"output", "File path", "Output report path", "Valid writable path", true}
    };

    tor.output_specifications = {
        {"traceability_report", "JSON", "Bidirectional traceability analysis", "Complete RTM data", true},
        {"coverage_summary", "JSON", "Requirements coverage summary", "Coverage percentage per component", true},
        {"gaps_list", "JSON", "Traceability gaps", "All identified gaps", true}
    };

    tor_documents_["requirements_traceability_tool.py"] = tor;
    return tor;
}

ToolOperationalRequirements DO330ToolQualificationManager::createAutomatedRTMGeneratorTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-ARTM");
    tor.tool_name = "automated_rtm_generator.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "Automated RTM Generator v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Scan codebase for AP_REQUIREMENT_TRACE annotations and generate "
                       "Requirements Traceability Matrix for DO-178C compliance";

    tor.functional_description = "The tool scans all source files for requirement trace "
                                 "annotations, extracts traceability data, maps to component "
                                 "and DAL level assignments, generates RTM in multiple formats "
                                 "including JSON, CSV, and Excel";

    tor.intended_uses = {
        "CR-DEL-01 Requirements Traceability Matrix generation",
        "CR-SW-05 to CR-SW-08 traceability verification",
        "VR-FCC-05 requirements traceability maintenance",
        "Automated RTM generation for certification reviews"
    };

    tor.output_specifications = {
        {"rtm_json", "JSON", "Requirements traceability data", "Complete trace data", true},
        {"rtm_csv", "CSV", "Spreadsheet format RTM", "Human readable format", true},
        {"rtm_xlsx", "Excel", "Excel workbook RTM", "Formatted for review", true}
    };

    tor_documents_["automated_rtm_generator.py"] = tor;
    return tor;
}

ToolOperationalRequirements DO330ToolQualificationManager::createStructuralCoverageAnalyzerTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-SCA");
    tor.tool_name = "structural_coverage_analyzer.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "Structural Coverage Analyzer v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Provide structural coverage analysis including statement, decision, "
                       "MC/DC, function, call graph, and data flow analysis for DO-178C compliance";

    tor.functional_description = "The tool integrates with gcov for coverage data collection, "
                                 "performs multi level coverage analysis, generates DAL specific "
                                 "coverage reports, identifies uncovered paths, and produces "
                                 "certification evidence";

    tor.intended_uses = {
        "CR-SW-01 DAL A MC/DC coverage verification",
        "CR-SW-02 DAL B decision coverage verification",
        "CR-DEL-02 Structural Coverage Analysis Report generation",
        "VR-FCC-02 structural coverage analysis per DO-178C"
    };

    tor.output_specifications = {
        {"coverage_report", "JSON", "Multi level coverage analysis", "Statement, decision, MC/DC metrics", true},
        {"html_report", "HTML", "Visual coverage report", "Interactive coverage visualization", false}
    };

    tor_documents_["structural_coverage_analyzer.py"] = tor;
    return tor;
}

ToolOperationalRequirements DO330ToolQualificationManager::createCertificationReportGeneratorTOR() {
    ToolOperationalRequirements tor;

    tor.tor_document_id = generateDocumentId("TOR-CRG");
    tor.tool_name = "comprehensive_certification_report_generator.py";
    tor.tool_version = "1.0.0";
    tor.tool_identification = "Certification Report Generator v1.0.0";
    tor.creation_date = std::chrono::system_clock::now();
    tor.author = "Certification Engineering";
    tor.approval_status = "Draft";

    tor.tool_purpose = "Integrate all coverage analysis tools to generate certification "
                       "reports for DAL A compliance including requirements traceability, "
                       "structural coverage, MC/DC analysis, and verification evidence";

    tor.functional_description = "The tool orchestrates execution of specialized analysis tools, "
                                 "aggregates results into unified reports, verifies DO-178C "
                                 "objectives compliance, identifies gaps, and generates multi "
                                 "format certification evidence packages";

    tor.intended_uses = {
        "CR-DEL-06 Software Accomplishment Summary generation",
        "CR-DEL-03 System Safety Assessment artifact generation",
        "DO-178C objectives compliance verification",
        "Certification gap analysis and remediation guidance"
    };

    tor.output_specifications = {
        {"certification_report", "JSON", "Full certification analysis", "Complete compliance data", true},
        {"html_summary", "HTML", "Executive summary report", "High level compliance status", true},
        {"evidence_package", "Directory", "Certification evidence", "All artifacts for submission", true}
    };

    tor_documents_["comprehensive_certification_report_generator.py"] = tor;
    return tor;
}

bool DO330ToolQualificationManager::initializeAllCertificationTools() {
    // Register all Python certification tools
    std::vector<CertificationToolEntry> tools = {
        {
            "MCDC-PG-001", "mcdc_proof_generator.py", "tools/mcdc_proof_generator.py",
            "1.0.0", "MC/DC Coverage Proof Generator",
            ToolQualificationLevel::TQL_2, {"A", "B"}, {"CR-SW-01", "VR-FCC-02"},
            true, false, "", "Requires Qualification"
        },
        {
            "MCDC-AT-001", "mcdc_analysis_tool.py", "tools/mcdc_analysis_tool.py",
            "1.0.0", "MC/DC Coverage Analysis Tool",
            ToolQualificationLevel::TQL_2, {"A", "B"}, {"CR-SW-01", "CR-SW-02"},
            true, false, "", "Requires Qualification"
        },
        {
            "RTM-VT-001", "requirements_traceability_tool.py", "tools/requirements_traceability_tool.py",
            "1.0.0", "Requirements Traceability Matrix Verification Tool",
            ToolQualificationLevel::TQL_3, {"A", "B", "C"}, {"CR-DEL-01", "VR-FCC-05"},
            true, false, "", "Requires Qualification"
        },
        {
            "RTM-AG-001", "automated_rtm_generator.py", "tools/automated_rtm_generator.py",
            "1.0.0", "Automated RTM Generator",
            ToolQualificationLevel::TQL_3, {"A", "B", "C"}, {"CR-DEL-01", "CR-SW-05"},
            true, false, "", "Requires Qualification"
        },
        {
            "SCA-001", "structural_coverage_analyzer.py", "tools/structural_coverage_analyzer.py",
            "1.0.0", "Structural Coverage Analyzer",
            ToolQualificationLevel::TQL_2, {"A", "B"}, {"CR-DEL-02", "CR-SW-01", "CR-SW-02"},
            true, false, "", "Requires Qualification"
        },
        {
            "CRG-001", "comprehensive_certification_report_generator.py",
            "tools/comprehensive_certification_report_generator.py",
            "1.0.0", "Certification Report Generator",
            ToolQualificationLevel::TQL_5, {"A", "B", "C", "D"}, {"CR-DEL-06"},
            false, true, "", "No Qualification Required"
        }
    };

    for (const auto& tool : tools) {
        registerCertificationTool(tool);
    }

    // Create TOR documents for all tools
    createMCDCProofGeneratorTOR();
    createMCDCAnalysisToolTOR();
    createRequirementsTraceabilityToolTOR();
    createAutomatedRTMGeneratorTOR();
    createStructuralCoverageAnalyzerTOR();
    createCertificationReportGeneratorTOR();

    // Generate TQD packages for tools requiring qualification
    for (const auto& tool : tools) {
        if (tool.qualification_required) {
            generateTQDPackage(tool.tool_name, tool.tool_version, tool.required_tql);
            generateQualificationTestSuite(tool.tool_name, tool.required_tql);
        }
    }

    return true;
}

std::vector<QualificationTestCase> DO330ToolQualificationManager::generateQualificationTestSuite(
    const std::string& tool_name,
    ToolQualificationLevel tql) {

    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<QualificationTestCase> tests;

    // Common test cases for all TQL levels
    QualificationTestCase tc1;
    tc1.test_case_id = generateDocumentId("TC");
    tc1.test_name = "Valid Input Processing";
    tc1.description = "Verify tool correctly processes valid input files";
    tc1.tool_name = tool_name;
    tc1.applicable_tql = tql;
    tc1.test_objective = "Demonstrate tool produces correct output for valid inputs";
    tc1.requirements_verified = {"TOR-1", "TVE-5"};
    tc1.test_category = "Functional";
    tc1.pass_criteria = "Tool output matches expected reference output";
    tc1.execution_status = "Not Executed";
    tc1.test_verdict = "Pending";
    tests.push_back(tc1);

    QualificationTestCase tc2;
    tc2.test_case_id = generateDocumentId("TC");
    tc2.test_name = "Invalid Input Handling";
    tc2.description = "Verify tool correctly handles invalid input files";
    tc2.tool_name = tool_name;
    tc2.applicable_tql = tql;
    tc2.test_objective = "Demonstrate tool reports errors for invalid inputs";
    tc2.requirements_verified = {"TOR-4"};
    tc2.test_category = "Robustness";
    tc2.pass_criteria = "Tool reports error and exits with non zero code";
    tc2.execution_status = "Not Executed";
    tc2.test_verdict = "Pending";
    tests.push_back(tc2);

    QualificationTestCase tc3;
    tc3.test_case_id = generateDocumentId("TC");
    tc3.test_name = "Output Format Verification";
    tc3.description = "Verify tool output conforms to specified format";
    tc3.tool_name = tool_name;
    tc3.applicable_tql = tql;
    tc3.test_objective = "Demonstrate tool output format is correct";
    tc3.requirements_verified = {"TOR-2"};
    tc3.test_category = "Format";
    tc3.pass_criteria = "Output validates against schema";
    tc3.execution_status = "Not Executed";
    tc3.test_verdict = "Pending";
    tests.push_back(tc3);

    // Tool specific test cases
    if (tool_name == "mcdc_proof_generator.py" || tool_name == "mcdc_analysis_tool.py") {
        QualificationTestCase tc4;
        tc4.test_case_id = generateDocumentId("TC");
        tc4.test_name = "MC/DC Independence Verification";
        tc4.description = "Verify tool correctly identifies condition independence";
        tc4.tool_name = tool_name;
        tc4.applicable_tql = tql;
        tc4.test_objective = "Demonstrate correct MC/DC independence analysis";
        tc4.requirements_verified = {"CR-SW-01", "TVE-5"};
        tc4.test_category = "Accuracy";
        tc4.pass_criteria = "All independence pairs correctly identified";
        tc4.execution_status = "Not Executed";
        tc4.test_verdict = "Pending";
        tests.push_back(tc4);

        QualificationTestCase tc5;
        tc5.test_case_id = generateDocumentId("TC");
        tc5.test_name = "Complex Decision Analysis";
        tc5.description = "Verify tool handles decisions with multiple conditions";
        tc5.tool_name = tool_name;
        tc5.applicable_tql = tql;
        tc5.test_objective = "Demonstrate correct handling of complex decisions";
        tc5.requirements_verified = {"CR-SW-01"};
        tc5.test_category = "Boundary";
        tc5.pass_criteria = "Correct analysis for decisions up to 16 conditions";
        tc5.execution_status = "Not Executed";
        tc5.test_verdict = "Pending";
        tests.push_back(tc5);
    }

    if (tool_name == "requirements_traceability_tool.py" || tool_name == "automated_rtm_generator.py") {
        QualificationTestCase tc4;
        tc4.test_case_id = generateDocumentId("TC");
        tc4.test_name = "Bidirectional Traceability Verification";
        tc4.description = "Verify tool correctly identifies bidirectional traces";
        tc4.tool_name = tool_name;
        tc4.applicable_tql = tql;
        tc4.test_objective = "Demonstrate complete bidirectional traceability analysis";
        tc4.requirements_verified = {"CR-DEL-01", "CR-SW-05"};
        tc4.test_category = "Accuracy";
        tc4.pass_criteria = "All traces correctly identified in both directions";
        tc4.execution_status = "Not Executed";
        tc4.test_verdict = "Pending";
        tests.push_back(tc4);

        QualificationTestCase tc5;
        tc5.test_case_id = generateDocumentId("TC");
        tc5.test_name = "Orphan Detection";
        tc5.description = "Verify tool correctly identifies untraced code";
        tc5.tool_name = tool_name;
        tc5.applicable_tql = tql;
        tc5.test_objective = "Demonstrate correct orphan code detection";
        tc5.requirements_verified = {"CR-DEL-01"};
        tc5.test_category = "Completeness";
        tc5.pass_criteria = "All orphan code correctly identified";
        tc5.execution_status = "Not Executed";
        tc5.test_verdict = "Pending";
        tests.push_back(tc5);
    }

    if (tool_name == "structural_coverage_analyzer.py") {
        QualificationTestCase tc4;
        tc4.test_case_id = generateDocumentId("TC");
        tc4.test_name = "Statement Coverage Accuracy";
        tc4.description = "Verify tool correctly calculates statement coverage";
        tc4.tool_name = tool_name;
        tc4.applicable_tql = tql;
        tc4.test_objective = "Demonstrate accurate statement coverage calculation";
        tc4.requirements_verified = {"CR-DEL-02"};
        tc4.test_category = "Accuracy";
        tc4.pass_criteria = "Coverage matches reference calculation within 0.1%";
        tc4.execution_status = "Not Executed";
        tc4.test_verdict = "Pending";
        tests.push_back(tc4);

        QualificationTestCase tc5;
        tc5.test_case_id = generateDocumentId("TC");
        tc5.test_name = "Decision Coverage Accuracy";
        tc5.description = "Verify tool correctly calculates decision coverage";
        tc5.tool_name = tool_name;
        tc5.applicable_tql = tql;
        tc5.test_objective = "Demonstrate accurate decision coverage calculation";
        tc5.requirements_verified = {"CR-SW-02", "CR-DEL-02"};
        tc5.test_category = "Accuracy";
        tc5.pass_criteria = "Coverage matches reference calculation within 0.1%";
        tc5.execution_status = "Not Executed";
        tc5.test_verdict = "Pending";
        tests.push_back(tc5);
    }

    qualification_tests_[tool_name] = tests;
    return tests;
}

ToolQualificationData::ToolVerificationResults DO330ToolQualificationManager::executeQualificationTestSuite(
    const std::string& tool_name) {

    std::lock_guard<std::mutex> lock(mutex_);

    ToolQualificationData::ToolVerificationResults results;
    results.verification_report_id = generateDocumentId("TVR");
    results.verification_date = std::chrono::system_clock::now();

    auto tests_it = qualification_tests_.find(tool_name);
    if (tests_it == qualification_tests_.end()) {
        results.overall_verdict = "Error: No test suite found";
        return results;
    }

    auto& tests = tests_it->second;
    results.total_tests_executed = static_cast<int>(tests.size());
    results.tests_passed = 0;
    results.tests_failed = 0;

    // In actual implementation, tests would be executed here
    // For now, mark all as requiring execution
    for (auto& test : tests) {
        test.execution_status = "Ready for Execution";
    }

    results.overall_verdict = "Test Suite Ready";
    return results;
}

std::pair<bool, std::vector<std::string>> DO330ToolQualificationManager::checkDO330Compliance(
    const std::string& tool_name,
    ToolQualificationLevel required_tql) const {

    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<std::string> gaps;

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        gaps.push_back("No TQD package exists for " + tool_name);
        return {false, gaps};
    }

    const auto& tqd = it->second;
    const auto& checklist = tqd.objectives_checklist;

    auto check_objectives = [&](const std::vector<DO330ObjectivesChecklist::ObjectiveEntry>& objectives,
                                const std::string& category) {
        for (const auto& obj : objectives) {
            if (obj.applicable && !obj.satisfied) {
                gaps.push_back(category + ": " + obj.objective_id + " not satisfied");
            }
        }
    };

    check_objectives(checklist.planning_objectives, "Planning");
    check_objectives(checklist.requirements_objectives, "Requirements");
    check_objectives(checklist.development_objectives, "Development");
    check_objectives(checklist.verification_objectives, "Verification");
    check_objectives(checklist.configuration_objectives, "Configuration");
    check_objectives(checklist.qa_objectives, "QA");

    return {gaps.empty(), gaps};
}

std::vector<DO330QualificationObjective> DO330ToolQualificationManager::getApplicableObjectives(
    ToolQualificationLevel tql) const {

    std::vector<DO330QualificationObjective> applicable;

    for (const auto& obj : all_do330_objectives_) {
        bool is_applicable = false;
        switch (tql) {
            case ToolQualificationLevel::TQL_1:
                is_applicable = obj.applicable_tql_1;
                break;
            case ToolQualificationLevel::TQL_2:
                is_applicable = obj.applicable_tql_2;
                break;
            case ToolQualificationLevel::TQL_3:
                is_applicable = obj.applicable_tql_3;
                break;
            case ToolQualificationLevel::TQL_4:
                is_applicable = obj.applicable_tql_4;
                break;
            case ToolQualificationLevel::TQL_5:
                is_applicable = obj.applicable_tql_5;
                break;
        }

        if (is_applicable) {
            applicable.push_back(obj);
        }
    }

    return applicable;
}

bool DO330ToolQualificationManager::exportTQDPackage(
    const std::string& tool_name,
    const std::string& output_directory) {

    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return false;
    }

    const auto& tqd = it->second;

    std::filesystem::path out_dir(output_directory);
    std::filesystem::create_directories(out_dir);

    // Export TOR document
    std::ofstream tor_file(out_dir / "TOR.json");
    if (tor_file.is_open()) {
        tor_file << "{\n";
        tor_file << "  \"document_id\": \"" << tqd.tor_document.tor_document_id << "\",\n";
        tor_file << "  \"tool_name\": \"" << tqd.tor_document.tool_name << "\",\n";
        tor_file << "  \"tool_version\": \"" << tqd.tor_document.tool_version << "\",\n";
        tor_file << "  \"purpose\": \"" << tqd.tor_document.tool_purpose << "\",\n";
        tor_file << "  \"intended_uses\": [\n";
        for (size_t i = 0; i < tqd.tor_document.intended_uses.size(); i++) {
            tor_file << "    \"" << tqd.tor_document.intended_uses[i] << "\"";
            if (i < tqd.tor_document.intended_uses.size() - 1) tor_file << ",";
            tor_file << "\n";
        }
        tor_file << "  ]\n";
        tor_file << "}\n";
        tor_file.close();
    }

    // Export TQP document
    std::ofstream tqp_file(out_dir / "TQP.json");
    if (tqp_file.is_open()) {
        tqp_file << "{\n";
        tqp_file << "  \"document_id\": \"" << tqd.tqp_document.tqp_document_id << "\",\n";
        tqp_file << "  \"tool_name\": \"" << tqd.tqp_document.tool_name << "\",\n";
        tqp_file << "  \"target_tql\": \"" << tqlToString(tqd.tqp_document.target_tql) << "\",\n";
        tqp_file << "  \"qualification_activities\": [\n";
        for (size_t i = 0; i < tqd.tqp_document.qualification_activities.size(); i++) {
            tqp_file << "    \"" << tqd.tqp_document.qualification_activities[i] << "\"";
            if (i < tqd.tqp_document.qualification_activities.size() - 1) tqp_file << ",";
            tqp_file << "\n";
        }
        tqp_file << "  ]\n";
        tqp_file << "}\n";
        tqp_file.close();
    }

    // Export objectives checklist
    std::ofstream checklist_file(out_dir / "DO330_Checklist.json");
    if (checklist_file.is_open()) {
        const auto& checklist = tqd.objectives_checklist;
        checklist_file << "{\n";
        checklist_file << "  \"checklist_id\": \"" << checklist.checklist_id << "\",\n";
        checklist_file << "  \"tql\": \"" << tqlToString(checklist.tql) << "\",\n";
        checklist_file << "  \"total_applicable\": " << checklist.total_applicable_objectives << ",\n";
        checklist_file << "  \"total_satisfied\": " << checklist.total_satisfied_objectives << ",\n";
        checklist_file << "  \"compliance_percentage\": " << checklist.compliance_percentage << ",\n";
        checklist_file << "  \"status\": \"" << checklist.overall_status << "\"\n";
        checklist_file << "}\n";
        checklist_file.close();
    }

    return true;
}

std::string DO330ToolQualificationManager::generateCertificationEvidenceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "DO-330 Tool Qualification Certification Evidence Report\n";
    report << "========================================================\n\n";
    report << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";

    report << "Registered Certification Tools:\n";
    report << "-------------------------------\n";

    for (const auto& [name, entry] : registered_tools_) {
        report << "\nTool: " << name << "\n";
        report << "  ID: " << entry.tool_id << "\n";
        report << "  Version: " << entry.tool_version << "\n";
        report << "  Required TQL: " << tqlToString(entry.required_tql) << "\n";
        report << "  Qualification Required: " << (entry.qualification_required ? "Yes" : "No") << "\n";
        report << "  Status: " << entry.qualification_status << "\n";

        auto tqd_it = tqd_packages_.find(name);
        if (tqd_it != tqd_packages_.end()) {
            const auto& tqd = tqd_it->second;
            report << "  TQD Package: " << tqd.tqd_package_id << "\n";
            report << "  Qualification Complete: " << (tqd.qualification_complete ? "Yes" : "No") << "\n";
            report << "  Objectives Compliance: "
                   << tqd.objectives_checklist.compliance_percentage << "%\n";
        }
    }

    report << "\n\nDO-330 Compliance Summary:\n";
    report << "--------------------------\n";

    int total_tools = 0;
    int qualified_tools = 0;
    for (const auto& [name, entry] : registered_tools_) {
        if (entry.qualification_required) {
            total_tools++;
            auto tqd_it = tqd_packages_.find(name);
            if (tqd_it != tqd_packages_.end() && tqd_it->second.qualification_complete) {
                qualified_tools++;
            }
        }
    }

    report << "Tools Requiring Qualification: " << total_tools << "\n";
    report << "Tools Qualified: " << qualified_tools << "\n";
    if (total_tools > 0) {
        report << "Overall Compliance: "
               << (static_cast<double>(qualified_tools) / total_tools * 100.0) << "%\n";
    }

    return report.str();
}

std::string DO330ToolQualificationManager::generateTQDManifestXML(const std::string& tool_name) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return "<?xml version=\"1.0\"?><error>Tool not found</error>";
    }

    const auto& tqd = it->second;

    std::ostringstream xml;
    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<ToolQualificationData xmlns=\"http://rtca.org/do330\">\n";
    xml << "  <PackageID>" << tqd.tqd_package_id << "</PackageID>\n";
    xml << "  <ToolName>" << tqd.tool_name << "</ToolName>\n";
    xml << "  <ToolVersion>" << tqd.tool_version << "</ToolVersion>\n";
    xml << "  <TQL>" << tqlToString(tqd.tql) << "</TQL>\n";
    xml << "  <PackageDate>" << formatTimestamp(tqd.package_date) << "</PackageDate>\n";
    xml << "  <QualificationStatus>\n";
    xml << "    <Complete>" << (tqd.qualification_complete ? "true" : "false") << "</Complete>\n";
    xml << "    <CertificationCreditAvailable>"
        << (tqd.certification_credit_available ? "true" : "false")
        << "</CertificationCreditAvailable>\n";
    xml << "  </QualificationStatus>\n";
    xml << "  <Documents>\n";
    xml << "    <TOR id=\"" << tqd.tor_document.tor_document_id << "\"/>\n";
    xml << "    <TQP id=\"" << tqd.tqp_document.tqp_document_id << "\"/>\n";
    xml << "    <Checklist id=\"" << tqd.objectives_checklist.checklist_id << "\"/>\n";
    xml << "  </Documents>\n";
    xml << "</ToolQualificationData>\n";

    return xml.str();
}

std::string DO330ToolQualificationManager::generateTQDSummaryHTML(const std::string& tool_name) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = tqd_packages_.find(tool_name);
    if (it == tqd_packages_.end()) {
        return "<html><body><h1>Error: Tool not found</h1></body></html>";
    }

    const auto& tqd = it->second;
    const auto& checklist = tqd.objectives_checklist;

    std::ostringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "  <title>TQD Summary: " << tool_name << "</title>\n";
    html << "  <style>\n";
    html << "    body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "    h1 { color: #333; }\n";
    html << "    table { border-collapse: collapse; width: 100%; }\n";
    html << "    th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "    th { background-color: #4CAF50; color: white; }\n";
    html << "    .pass { color: green; }\n";
    html << "    .fail { color: red; }\n";
    html << "    .pending { color: orange; }\n";
    html << "  </style>\n";
    html << "</head>\n<body>\n";

    html << "  <h1>Tool Qualification Data Summary</h1>\n";
    html << "  <h2>" << tool_name << " v" << tqd.tool_version << "</h2>\n";

    html << "  <h3>Package Information</h3>\n";
    html << "  <table>\n";
    html << "    <tr><td><strong>Package ID</strong></td><td>" << tqd.tqd_package_id << "</td></tr>\n";
    html << "    <tr><td><strong>TQL Level</strong></td><td>" << tqlToString(tqd.tql) << "</td></tr>\n";
    html << "    <tr><td><strong>Package Date</strong></td><td>" << formatTimestamp(tqd.package_date) << "</td></tr>\n";
    html << "    <tr><td><strong>Qualification Status</strong></td><td class=\""
         << (tqd.qualification_complete ? "pass" : "pending") << "\">"
         << (tqd.qualification_complete ? "Complete" : "In Progress") << "</td></tr>\n";
    html << "  </table>\n";

    html << "  <h3>DO-330 Objectives Compliance</h3>\n";
    html << "  <table>\n";
    html << "    <tr><td><strong>Total Applicable Objectives</strong></td><td>"
         << checklist.total_applicable_objectives << "</td></tr>\n";
    html << "    <tr><td><strong>Objectives Satisfied</strong></td><td>"
         << checklist.total_satisfied_objectives << "</td></tr>\n";
    html << "    <tr><td><strong>Compliance Percentage</strong></td><td>"
         << checklist.compliance_percentage << "%</td></tr>\n";
    html << "  </table>\n";

    html << "  <h3>Document References</h3>\n";
    html << "  <ul>\n";
    html << "    <li><strong>TOR:</strong> " << tqd.tor_document.tor_document_id << "</li>\n";
    html << "    <li><strong>TQP:</strong> " << tqd.tqp_document.tqp_document_id << "</li>\n";
    html << "    <li><strong>Checklist:</strong> " << checklist.checklist_id << "</li>\n";
    html << "  </ul>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

bool DO330ToolQualificationManager::validateTORDocument(
    const ToolOperationalRequirements& tor) const {

    if (tor.tool_name.empty()) return false;
    if (tor.tool_version.empty()) return false;
    if (tor.tool_purpose.empty()) return false;
    if (tor.intended_uses.empty()) return false;

    return true;
}

bool DO330ToolQualificationManager::validateTQPDocument(
    const ToolQualificationPlan& tqp) const {

    if (tqp.tool_name.empty()) return false;
    if (tqp.tool_version.empty()) return false;
    if (tqp.qualification_activities.empty()) return false;
    if (tqp.applicable_do330_objectives.empty()) return false;

    return true;
}

}  // namespace ap
