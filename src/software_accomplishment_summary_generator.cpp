#include "software_accomplishment_summary_generator.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <numeric>
#include <regex>
#include <mutex>
#include <uuid/uuid.h>

namespace ap {
namespace certification {

/**
 * @brief Implementation class for SoftwareAccomplishmentSummaryGenerator
 */
class SoftwareAccomplishmentSummaryGenerator::Impl {
public:
    SASGeneratorConfig config_;
    std::map<std::string, DO178CObjective> objectives_;
    std::map<std::string, SoftwareLifecycleDataRef> lifecycle_data_;
    std::map<std::string, ComplianceDeviation> deviations_;
    mutable std::mutex mutex_;

    // Tool integrations
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    std::shared_ptr<StructuralCoverageAnalyzer> coverage_analyzer_;
    std::shared_ptr<IssueAnomalyTracker> issue_tracker_;
    std::shared_ptr<IssueAndAnomalyLogGenerator> issue_log_generator_;
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator_;

    // Signatory information
    std::string der_name_;
    std::string der_designation_;
    std::string der_organization_;

    std::string sqa_name_;
    std::string sqa_title_;
    std::string sqa_organization_;

    std::string scm_name_;
    std::string scm_title_;
    std::string scm_organization_;

    bool initialized_ = false;

    std::string generateId(const std::string& prefix) {
        uuid_t uuid;
        uuid_generate(uuid);
        char uuid_str[37];
        uuid_unparse(uuid, uuid_str);
        return prefix + "-" + std::string(uuid_str).substr(0, 8);
    }

    std::string getCurrentTimestamp() {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%dT%H:%M:%SZ");
        return ss.str();
    }

    std::string formatDate(const std::chrono::system_clock::time_point& time) {
        auto time_t = std::chrono::system_clock::to_time_t(time);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
        return ss.str();
    }

    bool isObjectiveApplicable(const DO178CObjective& obj, DesignAssuranceLevel dal) const {
        switch (dal) {
            case DesignAssuranceLevel::A: return obj.applicability.dal_a;
            case DesignAssuranceLevel::B: return obj.applicability.dal_b;
            case DesignAssuranceLevel::C: return obj.applicability.dal_c;
            case DesignAssuranceLevel::D: return obj.applicability.dal_d;
            case DesignAssuranceLevel::E: return false;
            default: return false;
        }
    }
};

// String conversion functions
std::string DO178CTableToString(DO178CTable table) {
    switch (table) {
        case DO178CTable::TABLE_A1: return "TABLE_A1";
        case DO178CTable::TABLE_A2: return "TABLE_A2";
        case DO178CTable::TABLE_A3: return "TABLE_A3";
        case DO178CTable::TABLE_A4: return "TABLE_A4";
        case DO178CTable::TABLE_A5: return "TABLE_A5";
        case DO178CTable::TABLE_A6: return "TABLE_A6";
        case DO178CTable::TABLE_A7: return "TABLE_A7";
        case DO178CTable::TABLE_A8: return "TABLE_A8";
        case DO178CTable::TABLE_A9: return "TABLE_A9";
        case DO178CTable::TABLE_A10: return "TABLE_A10";
        default: return "UNKNOWN";
    }
}

DO178CTable StringToDO178CTable(const std::string& str) {
    if (str == "TABLE_A1") return DO178CTable::TABLE_A1;
    if (str == "TABLE_A2") return DO178CTable::TABLE_A2;
    if (str == "TABLE_A3") return DO178CTable::TABLE_A3;
    if (str == "TABLE_A4") return DO178CTable::TABLE_A4;
    if (str == "TABLE_A5") return DO178CTable::TABLE_A5;
    if (str == "TABLE_A6") return DO178CTable::TABLE_A6;
    if (str == "TABLE_A7") return DO178CTable::TABLE_A7;
    if (str == "TABLE_A8") return DO178CTable::TABLE_A8;
    if (str == "TABLE_A9") return DO178CTable::TABLE_A9;
    if (str == "TABLE_A10") return DO178CTable::TABLE_A10;
    return DO178CTable::TABLE_A1;
}

std::string ObjectiveStatusToString(ObjectiveStatus status) {
    switch (status) {
        case ObjectiveStatus::SATISFIED: return "SATISFIED";
        case ObjectiveStatus::PARTIALLY_SATISFIED: return "PARTIALLY_SATISFIED";
        case ObjectiveStatus::NOT_SATISFIED: return "NOT_SATISFIED";
        case ObjectiveStatus::NOT_APPLICABLE: return "NOT_APPLICABLE";
        case ObjectiveStatus::ALTERNATIVE_MEANS: return "ALTERNATIVE_MEANS";
        default: return "UNKNOWN";
    }
}

ObjectiveStatus StringToObjectiveStatus(const std::string& str) {
    if (str == "SATISFIED") return ObjectiveStatus::SATISFIED;
    if (str == "PARTIALLY_SATISFIED") return ObjectiveStatus::PARTIALLY_SATISFIED;
    if (str == "NOT_SATISFIED") return ObjectiveStatus::NOT_SATISFIED;
    if (str == "NOT_APPLICABLE") return ObjectiveStatus::NOT_APPLICABLE;
    if (str == "ALTERNATIVE_MEANS") return ObjectiveStatus::ALTERNATIVE_MEANS;
    return ObjectiveStatus::NOT_SATISFIED;
}

std::string SASExportFormatToString(SASExportFormat format) {
    switch (format) {
        case SASExportFormat::HTML: return "HTML";
        case SASExportFormat::XML: return "XML";
        case SASExportFormat::JSON: return "JSON";
        case SASExportFormat::PDF_READY: return "PDF_READY";
        case SASExportFormat::CSV: return "CSV";
        default: return "UNKNOWN";
    }
}

// SoftwareAccomplishmentSummaryGenerator Implementation
SoftwareAccomplishmentSummaryGenerator::SoftwareAccomplishmentSummaryGenerator()
    : pImpl_(std::make_unique<Impl>()) {}

SoftwareAccomplishmentSummaryGenerator::~SoftwareAccomplishmentSummaryGenerator() = default;

StatusCode SoftwareAccomplishmentSummaryGenerator::initialize(const SASGeneratorConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_name.empty() || config.system_name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    // Set defaults for optional fields
    if (pImpl_->config_.document_number.empty()) {
        pImpl_->config_.document_number = "SAS-" + config.project_name + "-001";
    }

    if (pImpl_->config_.revision.empty()) {
        pImpl_->config_.revision = "A";
    }

    // Initialize objectives for the configured DAL level
    initializeObjectivesForDAL(config.dal_level);

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

void SoftwareAccomplishmentSummaryGenerator::initializeObjectivesForDAL(DesignAssuranceLevel dal) {
    // Clear existing objectives
    pImpl_->objectives_.clear();

    // Initialize all DO-178C Table A objectives
    initializeTableA1Objectives();
    initializeTableA2Objectives();
    initializeTableA3Objectives();
    initializeTableA4Objectives();
    initializeTableA5Objectives();
    initializeTableA6Objectives();
    initializeTableA7Objectives();
    initializeTableA8Objectives();
    initializeTableA9Objectives();
    initializeTableA10Objectives();

    // Mark non-applicable objectives based on DAL
    for (auto& [id, obj] : pImpl_->objectives_) {
        if (!pImpl_->isObjectiveApplicable(obj, dal)) {
            obj.status = ObjectiveStatus::NOT_APPLICABLE;
        }
    }
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA1Objectives() {
    // Table A-1: Software Planning Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_only = {true, true, false, false, false};
    ObjectiveApplicability a_only = {true, false, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-1.1", "Software development and integral process activities are defined",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.2", "Software development environment is defined",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.3", "Software development standards are defined",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.4", "Software plans comply with DO-178C",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.5", "Development and revision of software plans are coordinated",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.6", "PSAC is developed",
           DO178CTable::TABLE_A1, all_dals);
    addObj("A-1.7", "Transition criteria are defined",
           DO178CTable::TABLE_A1, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA2Objectives() {
    // Table A-2: Software Development Process - Requirements
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-2.1", "High-level requirements are developed",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.2", "Derived high-level requirements are defined and provided to system process",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.3", "High-level requirements are traceable to system requirements",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.4", "High-level requirements conform to standards",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.5", "High-level requirements are verifiable",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.6", "High-level requirements are consistent",
           DO178CTable::TABLE_A2, all_dals);
    addObj("A-2.7", "Algorithms are accurate",
           DO178CTable::TABLE_A2, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA3Objectives() {
    // Table A-3: Software Development Process - Design
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_only = {true, true, false, false, false};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-3.1", "Low-level requirements are developed",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.2", "Derived low-level requirements are defined and provided to system process",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.3", "Low-level requirements are traceable to high-level requirements",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.4", "Low-level requirements conform to standards",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.5", "Low-level requirements are verifiable",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.6", "Low-level requirements are consistent",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.7", "Algorithms are accurate",
           DO178CTable::TABLE_A3, ab_only);
    addObj("A-3.8", "Software architecture is developed",
           DO178CTable::TABLE_A3, all_dals);
    addObj("A-3.9", "Software architecture is consistent and compatible",
           DO178CTable::TABLE_A3, abc_only);
    addObj("A-3.10", "Software architecture is verifiable",
           DO178CTable::TABLE_A3, abc_only);
    addObj("A-3.11", "Software architecture conforms to standards",
           DO178CTable::TABLE_A3, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA4Objectives() {
    // Table A-4: Software Development Process - Coding
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_only = {true, true, false, false, false};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-4.1", "Source code is developed",
           DO178CTable::TABLE_A4, all_dals);
    addObj("A-4.2", "Source code is traceable to low-level requirements",
           DO178CTable::TABLE_A4, ab_only);
    addObj("A-4.3", "Source code is verifiable",
           DO178CTable::TABLE_A4, all_dals);
    addObj("A-4.4", "Source code conforms to standards",
           DO178CTable::TABLE_A4, all_dals);
    addObj("A-4.5", "Source code is accurate and consistent",
           DO178CTable::TABLE_A4, all_dals);
    addObj("A-4.6", "Output of software integration is complete and correct",
           DO178CTable::TABLE_A4, abc_only);
    addObj("A-4.7", "Parameter data item file is correct and complete",
           DO178CTable::TABLE_A4, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA5Objectives() {
    // Table A-5: Verification of Outputs of Software Requirements Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};
    ObjectiveApplicability a_ind = {true, false, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-5.1", "High-level requirements comply with system requirements",
           DO178CTable::TABLE_A5, all_dals);
    addObj("A-5.2", "High-level requirements are accurate and consistent",
           DO178CTable::TABLE_A5, all_dals);
    addObj("A-5.3", "High-level requirements are compatible with target computer",
           DO178CTable::TABLE_A5, all_dals);
    addObj("A-5.4", "High-level requirements are verifiable",
           DO178CTable::TABLE_A5, all_dals);
    addObj("A-5.5", "High-level requirements conform to standards",
           DO178CTable::TABLE_A5, all_dals);
    addObj("A-5.6", "High-level requirements are traceable to system requirements",
           DO178CTable::TABLE_A5, ab_ind);
    addObj("A-5.7", "Algorithms are accurate",
           DO178CTable::TABLE_A5, a_ind);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA6Objectives() {
    // Table A-6: Verification of Outputs of Software Design Process
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_only = {true, true, false, false, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};
    ObjectiveApplicability a_ind = {true, false, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-6.1", "Low-level requirements comply with high-level requirements",
           DO178CTable::TABLE_A6, ab_only);
    addObj("A-6.2", "Low-level requirements are accurate and consistent",
           DO178CTable::TABLE_A6, ab_only);
    addObj("A-6.3", "Low-level requirements are compatible with target computer",
           DO178CTable::TABLE_A6, ab_only);
    addObj("A-6.4", "Low-level requirements are verifiable",
           DO178CTable::TABLE_A6, ab_only);
    addObj("A-6.5", "Low-level requirements conform to standards",
           DO178CTable::TABLE_A6, ab_only);
    addObj("A-6.6", "Low-level requirements are traceable to high-level requirements",
           DO178CTable::TABLE_A6, ab_ind);
    addObj("A-6.7", "Algorithms are accurate",
           DO178CTable::TABLE_A6, a_ind);
    addObj("A-6.8", "Software architecture is compatible with high-level requirements",
           DO178CTable::TABLE_A6, abc_only);
    addObj("A-6.9", "Software architecture is consistent",
           DO178CTable::TABLE_A6, abc_only);
    addObj("A-6.10", "Software architecture is compatible with target computer",
           DO178CTable::TABLE_A6, abc_only);
    addObj("A-6.11", "Software architecture is verifiable",
           DO178CTable::TABLE_A6, abc_only);
    addObj("A-6.12", "Software architecture conforms to standards",
           DO178CTable::TABLE_A6, abc_only);
    addObj("A-6.13", "Software partitioning integrity is confirmed",
           DO178CTable::TABLE_A6, ab_ind);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA7Objectives() {
    // Table A-7: Verification of Outputs of Software Coding & Integration Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_only = {true, true, false, false, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};
    ObjectiveApplicability a_only = {true, false, false, false, false};
    ObjectiveApplicability a_ind = {true, false, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-7.1", "Source code complies with low-level requirements",
           DO178CTable::TABLE_A7, ab_only);
    addObj("A-7.2", "Source code complies with software architecture",
           DO178CTable::TABLE_A7, abc_only);
    addObj("A-7.3", "Source code is verifiable",
           DO178CTable::TABLE_A7, abc_only);
    addObj("A-7.4", "Source code conforms to standards",
           DO178CTable::TABLE_A7, abc_only);
    addObj("A-7.5", "Source code is traceable to low-level requirements",
           DO178CTable::TABLE_A7, ab_ind);
    addObj("A-7.6", "Source code is accurate and consistent",
           DO178CTable::TABLE_A7, a_ind);
    addObj("A-7.7", "Output of software integration process is complete and correct",
           DO178CTable::TABLE_A7, all_dals);
    addObj("A-7.8", "Parameter data item file is verified",
           DO178CTable::TABLE_A7, all_dals);
    addObj("A-7.9", "Verification of verification procedures and results is achieved",
           DO178CTable::TABLE_A7, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA8Objectives() {
    // Table A-8: Software Configuration Management Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability abc_only = {true, true, true, false, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-8.1", "Configuration items are identified",
           DO178CTable::TABLE_A8, all_dals);
    addObj("A-8.2", "Baselines and traceability are established",
           DO178CTable::TABLE_A8, all_dals);
    addObj("A-8.3", "Problem reporting, change control, change review, and configuration status accounting are established",
           DO178CTable::TABLE_A8, all_dals);
    addObj("A-8.4", "Archive, retrieval, and release are established",
           DO178CTable::TABLE_A8, all_dals);
    addObj("A-8.5", "Software load control is established",
           DO178CTable::TABLE_A8, all_dals);
    addObj("A-8.6", "Software life cycle environment control is established",
           DO178CTable::TABLE_A8, abc_only);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA9Objectives() {
    // Table A-9: Software Quality Assurance Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};
    ObjectiveApplicability ab_ind = {true, true, false, false, true};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-9.1", "Assurance is obtained that software development and integral processes comply with approved plans",
           DO178CTable::TABLE_A9, all_dals);
    addObj("A-9.2", "Assurance is obtained that software development and integral processes comply with approved standards",
           DO178CTable::TABLE_A9, all_dals);
    addObj("A-9.3", "Software conformity review is conducted",
           DO178CTable::TABLE_A9, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::initializeTableA10Objectives() {
    // Table A-10: Certification Liaison Process
    ObjectiveApplicability all_dals = {true, true, true, true, false};

    auto addObj = [this](const std::string& id, const std::string& text,
                         DO178CTable table, ObjectiveApplicability app) {
        DO178CObjective obj;
        obj.objective_id = id;
        obj.objective_text = text;
        obj.table = table;
        obj.applicability = app;
        obj.status = ObjectiveStatus::NOT_SATISFIED;
        pImpl_->objectives_[id] = obj;
    };

    addObj("A-10.1", "Communication and understanding between applicant and certification authority is established",
           DO178CTable::TABLE_A10, all_dals);
    addObj("A-10.2", "The means of compliance is proposed and agreement is obtained",
           DO178CTable::TABLE_A10, all_dals);
    addObj("A-10.3", "Compliance substantiation is provided",
           DO178CTable::TABLE_A10, all_dals);
}

void SoftwareAccomplishmentSummaryGenerator::integrateRTM(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->rtm_ = rtm;
}

void SoftwareAccomplishmentSummaryGenerator::integrateCoverageAnalyzer(
    std::shared_ptr<StructuralCoverageAnalyzer> coverage) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->coverage_analyzer_ = coverage;
}

void SoftwareAccomplishmentSummaryGenerator::integrateIssueTracker(
    std::shared_ptr<IssueAnomalyTracker> tracker) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->issue_tracker_ = tracker;
}

void SoftwareAccomplishmentSummaryGenerator::integrateIssueLogGenerator(
    std::shared_ptr<IssueAndAnomalyLogGenerator> log_generator) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->issue_log_generator_ = log_generator;
}

void SoftwareAccomplishmentSummaryGenerator::integrateSCIGenerator(
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->sci_generator_ = sci_generator;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::updateObjectiveStatus(
    const std::string& objective_id,
    ObjectiveStatus status,
    const std::vector<std::string>& evidence) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->objectives_.find(objective_id);
    if (it == pImpl_->objectives_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    it->second.status = status;
    it->second.evidence_documents.insert(
        it->second.evidence_documents.end(),
        evidence.begin(), evidence.end());

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::addComplianceEvidence(
    const std::string& objective_id,
    const std::string& evidence_ref,
    const std::string& compliance_statement) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->objectives_.find(objective_id);
    if (it == pImpl_->objectives_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    it->second.evidence_documents.push_back(evidence_ref);
    if (!compliance_statement.empty()) {
        it->second.compliance_statement = compliance_statement;
    }

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::registerLifecycleData(
    const SoftwareLifecycleDataRef& document) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (document.document_id.empty() || document.document_title.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->lifecycle_data_[document.document_id] = document;
    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::registerDeviation(
    const ComplianceDeviation& deviation) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (deviation.objective_id.empty() || deviation.description.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    ComplianceDeviation new_deviation = deviation;
    if (new_deviation.deviation_id.empty()) {
        new_deviation.deviation_id = pImpl_->generateId("DEV");
    }

    pImpl_->deviations_[new_deviation.deviation_id] = new_deviation;

    // Update the affected objective
    auto obj_it = pImpl_->objectives_.find(deviation.objective_id);
    if (obj_it != pImpl_->objectives_.end()) {
        obj_it->second.deviation_description = deviation.description;
        if (deviation.deviation_type == "Alternative Means") {
            obj_it->second.alternative_means_description = deviation.description;
            obj_it->second.status = ObjectiveStatus::ALTERNATIVE_MEANS;
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::approveDeviation(
    const std::string& deviation_id,
    const std::string& approval_authority,
    const std::string& approval_reference) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->deviations_.find(deviation_id);
    if (it == pImpl_->deviations_.end()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    it->second.is_approved = true;
    it->second.approval_authority = approval_authority;
    it->second.approval_reference = approval_reference;
    it->second.approval_date = pImpl_->getCurrentTimestamp();

    return StatusCode::SUCCESS;
}

SASStatistics SoftwareAccomplishmentSummaryGenerator::calculateStatistics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    SASStatistics stats = {};
    stats.generated_at = std::chrono::system_clock::now();

    // Count objectives by status
    for (const auto& [id, obj] : pImpl_->objectives_) {
        // Skip non-applicable objectives in count
        if (obj.status == ObjectiveStatus::NOT_APPLICABLE) {
            stats.not_applicable++;
            continue;
        }

        stats.total_objectives++;
        stats.objectives_by_table[obj.table]++;

        switch (obj.status) {
            case ObjectiveStatus::SATISFIED:
                stats.satisfied_objectives++;
                stats.satisfied_by_table[obj.table]++;
                break;
            case ObjectiveStatus::PARTIALLY_SATISFIED:
                stats.partially_satisfied++;
                break;
            case ObjectiveStatus::NOT_SATISFIED:
                stats.not_satisfied++;
                break;
            case ObjectiveStatus::ALTERNATIVE_MEANS:
                stats.alternative_means++;
                stats.satisfied_by_table[obj.table]++;
                break;
            default:
                break;
        }
    }

    // Get RTM coverage if available
    if (pImpl_->rtm_) {
        auto rtm_stats = pImpl_->rtm_->calculateCoverageStatistics();
        stats.total_requirements = rtm_stats.total_requirements;
        stats.verified_requirements = rtm_stats.verified_requirements;
        stats.requirements_coverage_percent = rtm_stats.implementation_coverage * 100.0;
    }

    // Get issue statistics if available
    if (pImpl_->issue_tracker_) {
        auto issues = pImpl_->issue_tracker_->getAllIssues();
        stats.total_issues_found = issues.size();
        for (const auto& issue : issues) {
            if (issue.status == IssueStatus::CLOSED) {
                stats.closed_issues++;
            } else if (issue.status == IssueStatus::DEFERRED) {
                stats.deferred_issues++;
            } else {
                stats.open_issues++;
            }
        }
    }

    // Count lifecycle data
    stats.lifecycle_data_count = pImpl_->lifecycle_data_.size();
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        if (doc.is_approved) {
            stats.approved_documents++;
        }
    }

    // Count deviations
    stats.total_deviations = pImpl_->deviations_.size();
    for (const auto& [id, dev] : pImpl_->deviations_) {
        if (dev.is_approved) {
            stats.approved_deviations++;
        }
    }

    return stats;
}

SASComplianceResult SoftwareAccomplishmentSummaryGenerator::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    SASComplianceResult result;
    result.assessment_date = pImpl_->getCurrentTimestamp();
    result.assessor_name = pImpl_->der_name_;
    result.assessor_organization = pImpl_->der_organization_;

    auto stats = calculateStatistics();

    // Calculate compliance percentage
    size_t effective_satisfied = stats.satisfied_objectives + stats.alternative_means;
    if (stats.total_objectives > 0) {
        result.compliance_percentage =
            (static_cast<double>(effective_satisfied) / stats.total_objectives) * 100.0;
    } else {
        result.compliance_percentage = 0.0;
    }

    // Check for unsatisfied objectives
    for (const auto& [id, obj] : pImpl_->objectives_) {
        if (obj.status == ObjectiveStatus::NOT_APPLICABLE) {
            continue;
        }

        if (obj.status == ObjectiveStatus::NOT_SATISFIED ||
            obj.status == ObjectiveStatus::PARTIALLY_SATISFIED) {
            result.unsatisfied_objectives.push_back(id + ": " + obj.objective_text);
        }

        // Check for missing evidence
        if (obj.status == ObjectiveStatus::SATISFIED &&
            obj.evidence_documents.empty()) {
            result.missing_evidence.push_back(id + ": No evidence documented");
        }
    }

    // Check for unapproved deviations
    for (const auto& [id, dev] : pImpl_->deviations_) {
        if (!dev.is_approved) {
            result.open_deviations.push_back(
                dev.deviation_id + ": " + dev.objective_id + " - " + dev.description);
        }
    }

    // Check for unapproved documents
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        if (!doc.is_approved) {
            result.pending_approvals.push_back(doc.document_id + ": " + doc.document_title);
        }
    }

    // Determine overall compliance
    result.is_compliant = result.unsatisfied_objectives.empty() &&
                          result.open_deviations.empty();

    result.is_certification_ready = result.is_compliant &&
                                    result.pending_approvals.empty() &&
                                    result.missing_evidence.empty();

    // Generate compliance statement
    if (result.is_certification_ready) {
        result.compliance_statement =
            "CERTIFICATION READY: All applicable DO-178C objectives for " +
            formatDAL(pImpl_->config_.dal_level) + " have been satisfied. " +
            "Software development and verification processes comply with the approved PSAC. " +
            "The Software Accomplishment Summary demonstrates full compliance with CR-DEL-06.";
    } else if (result.is_compliant) {
        result.compliance_statement =
            "COMPLIANT WITH CONDITIONS: All DO-178C objectives satisfied but " +
            std::to_string(result.pending_approvals.size()) + " document(s) pending approval. " +
            "Complete document approvals before certification submission.";
    } else {
        result.compliance_statement =
            "NOT CERTIFICATION READY: " +
            std::to_string(result.unsatisfied_objectives.size()) + " objective(s) not satisfied, " +
            std::to_string(result.open_deviations.size()) + " deviation(s) not approved. " +
            "Resolve all open items before certification submission per CR-DEL-06.";
    }

    return result;
}

bool SoftwareAccomplishmentSummaryGenerator::validateCertificationReadiness() const {
    auto compliance = assessCompliance();
    return compliance.is_certification_ready;
}

std::vector<std::string> SoftwareAccomplishmentSummaryGenerator::getUnsatisfiedObjectives() const {
    auto compliance = assessCompliance();
    return compliance.unsatisfied_objectives;
}

std::string SoftwareAccomplishmentSummaryGenerator::formatTimestamp(
    const std::chrono::system_clock::time_point& time) const {
    auto time_t = std::chrono::system_clock::to_time_t(time);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d %H:%M:%S UTC");
    return ss.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::formatTable(DO178CTable table) const {
    switch (table) {
        case DO178CTable::TABLE_A1: return "Table A-1: Software Planning Process";
        case DO178CTable::TABLE_A2: return "Table A-2: Software Development Process (Requirements)";
        case DO178CTable::TABLE_A3: return "Table A-3: Software Development Process (Design)";
        case DO178CTable::TABLE_A4: return "Table A-4: Software Development Process (Coding)";
        case DO178CTable::TABLE_A5: return "Table A-5: Verification of Software Requirements";
        case DO178CTable::TABLE_A6: return "Table A-6: Verification of Software Design";
        case DO178CTable::TABLE_A7: return "Table A-7: Verification of Software Coding & Integration";
        case DO178CTable::TABLE_A8: return "Table A-8: Software Configuration Management";
        case DO178CTable::TABLE_A9: return "Table A-9: Software Quality Assurance";
        case DO178CTable::TABLE_A10: return "Table A-10: Certification Liaison Process";
        default: return "Unknown Table";
    }
}

std::string SoftwareAccomplishmentSummaryGenerator::formatObjectiveStatus(ObjectiveStatus status) const {
    switch (status) {
        case ObjectiveStatus::SATISFIED: return "Satisfied";
        case ObjectiveStatus::PARTIALLY_SATISFIED: return "Partially Satisfied";
        case ObjectiveStatus::NOT_SATISFIED: return "Not Satisfied";
        case ObjectiveStatus::NOT_APPLICABLE: return "Not Applicable";
        case ObjectiveStatus::ALTERNATIVE_MEANS: return "Alternative Means";
        default: return "Unknown";
    }
}

std::string SoftwareAccomplishmentSummaryGenerator::formatDAL(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::A: return "DAL A";
        case DesignAssuranceLevel::B: return "DAL B";
        case DesignAssuranceLevel::C: return "DAL C";
        case DesignAssuranceLevel::D: return "DAL D";
        case DesignAssuranceLevel::E: return "DAL E";
        default: return "Unknown";
    }
}

std::string SoftwareAccomplishmentSummaryGenerator::generateHTMLHeader(const std::string& title) const {
    std::stringstream html;
    html << "<!DOCTYPE html>\n";
    html << "<html lang=\"en\">\n";
    html << "<head>\n";
    html << "  <meta charset=\"UTF-8\">\n";
    html << "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n";
    html << "  <title>" << title << "</title>\n";
    html << "  <style>\n";
    html << "    body { font-family: 'Segoe UI', Arial, sans-serif; margin: 20px; line-height: 1.6; }\n";
    html << "    h1 { color: #003366; border-bottom: 3px solid #003366; padding-bottom: 10px; }\n";
    html << "    h2 { color: #004080; border-bottom: 1px solid #004080; padding-bottom: 5px; margin-top: 30px; }\n";
    html << "    h3 { color: #005599; }\n";
    html << "    table { border-collapse: collapse; width: 100%; margin: 15px 0; }\n";
    html << "    th, td { border: 1px solid #ccc; padding: 10px; text-align: left; }\n";
    html << "    th { background-color: #003366; color: white; }\n";
    html << "    tr:nth-child(even) { background-color: #f9f9f9; }\n";
    html << "    tr:hover { background-color: #e8f4f8; }\n";
    html << "    .status-satisfied { background-color: #d4edda; color: #155724; }\n";
    html << "    .status-partial { background-color: #fff3cd; color: #856404; }\n";
    html << "    .status-notsatisfied { background-color: #f8d7da; color: #721c24; }\n";
    html << "    .status-na { background-color: #e2e3e5; color: #383d41; }\n";
    html << "    .status-alternative { background-color: #cce5ff; color: #004085; }\n";
    html << "    .compliant { background-color: #d4edda; border-left: 5px solid #28a745; padding: 15px; margin: 15px 0; }\n";
    html << "    .non-compliant { background-color: #f8d7da; border-left: 5px solid #dc3545; padding: 15px; margin: 15px 0; }\n";
    html << "    .warning { background-color: #fff3cd; border-left: 5px solid #ffc107; padding: 15px; margin: 15px 0; }\n";
    html << "    .header-info { background-color: #e9ecef; padding: 15px; border-radius: 5px; margin-bottom: 20px; }\n";
    html << "    .header-info p { margin: 5px 0; }\n";
    html << "    .statistics-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 15px; margin: 15px 0; }\n";
    html << "    .stat-card { background-color: #f8f9fa; padding: 15px; border-radius: 5px; border: 1px solid #dee2e6; text-align: center; }\n";
    html << "    .stat-value { font-size: 2em; font-weight: bold; color: #003366; }\n";
    html << "    .stat-label { color: #666; font-size: 0.9em; }\n";
    html << "    .signature-block { margin-top: 50px; border-top: 1px solid #ccc; padding-top: 20px; }\n";
    html << "    .signature-line { border-bottom: 1px solid #000; width: 300px; display: inline-block; margin: 20px 50px 5px 0; }\n";
    html << "    .toc { background-color: #f8f9fa; padding: 20px; border-radius: 5px; margin: 20px 0; }\n";
    html << "    .toc ul { list-style-type: none; padding-left: 20px; }\n";
    html << "    .toc a { color: #003366; text-decoration: none; }\n";
    html << "    .toc a:hover { text-decoration: underline; }\n";
    html << "    @media print { body { margin: 0; } .no-print { display: none; } }\n";
    html << "  </style>\n";
    html << "</head>\n";
    html << "<body>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateHTMLFooter() const {
    return "</body>\n</html>\n";
}

std::string SoftwareAccomplishmentSummaryGenerator::generateSignatureBlockHTML() const {
    std::stringstream html;
    html << "<div class=\"signature-block\">\n";
    html << "  <h2>Certification Signatures</h2>\n";
    html << "  <p>This Software Accomplishment Summary certifies that the software identified herein has been developed in accordance with DO-178C and the approved Plan for Software Aspects of Certification.</p>\n";
    html << "  <br>\n";

    // Software Development
    html << "  <h3>Software Development</h3>\n";
    html << "  <p><span class=\"signature-line\"></span><span class=\"signature-line\"></span></p>\n";
    html << "  <p>Signature: <span style=\"width: 300px; display: inline-block;\"></span> Date:</p>\n";
    html << "  <p>Name: " << pImpl_->der_name_ << "</p>\n";
    html << "  <p>Title: " << pImpl_->der_designation_ << "</p>\n";
    html << "  <p>Organization: " << pImpl_->der_organization_ << "</p>\n";
    html << "  <br>\n";

    // Software Quality Assurance
    html << "  <h3>Software Quality Assurance</h3>\n";
    html << "  <p><span class=\"signature-line\"></span><span class=\"signature-line\"></span></p>\n";
    html << "  <p>Signature: <span style=\"width: 300px; display: inline-block;\"></span> Date:</p>\n";
    html << "  <p>Name: " << pImpl_->sqa_name_ << "</p>\n";
    html << "  <p>Title: " << pImpl_->sqa_title_ << "</p>\n";
    html << "  <p>Organization: " << pImpl_->sqa_organization_ << "</p>\n";
    html << "  <br>\n";

    // Software Configuration Management
    html << "  <h3>Software Configuration Management</h3>\n";
    html << "  <p><span class=\"signature-line\"></span><span class=\"signature-line\"></span></p>\n";
    html << "  <p>Signature: <span style=\"width: 300px; display: inline-block;\"></span> Date:</p>\n";
    html << "  <p>Name: " << pImpl_->scm_name_ << "</p>\n";
    html << "  <p>Title: " << pImpl_->scm_title_ << "</p>\n";
    html << "  <p>Organization: " << pImpl_->scm_organization_ << "</p>\n";

    html << "</div>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateStatisticsHTML(
    const SASStatistics& stats) const {

    std::stringstream html;
    html << "<div class=\"statistics-grid\">\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << stats.total_objectives << "</div>\n";
    html << "    <div class=\"stat-label\">Total Objectives</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: #28a745;\">" << stats.satisfied_objectives << "</div>\n";
    html << "    <div class=\"stat-label\">Satisfied</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: " << (stats.not_satisfied > 0 ? "#dc3545" : "#28a745") << ";\">"
         << stats.not_satisfied << "</div>\n";
    html << "    <div class=\"stat-label\">Not Satisfied</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << stats.alternative_means << "</div>\n";
    html << "    <div class=\"stat-label\">Alternative Means</div>\n";
    html << "  </div>\n";

    size_t effective = stats.satisfied_objectives + stats.alternative_means;
    double pct = stats.total_objectives > 0 ?
        (static_cast<double>(effective) / stats.total_objectives * 100.0) : 0.0;

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\" style=\"color: " << (pct >= 100.0 ? "#28a745" : "#dc3545") << ";\">"
         << std::fixed << std::setprecision(1) << pct << "%</div>\n";
    html << "    <div class=\"stat-label\">Compliance</div>\n";
    html << "  </div>\n";

    html << "  <div class=\"stat-card\">\n";
    html << "    <div class=\"stat-value\">" << stats.lifecycle_data_count << "</div>\n";
    html << "    <div class=\"stat-label\">Lifecycle Documents</div>\n";
    html << "  </div>\n";

    html << "</div>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateComplianceStatementHTML(
    const SASComplianceResult& result) const {

    std::stringstream html;
    std::string compliance_class = result.is_certification_ready ? "compliant" :
                                   (result.is_compliant ? "warning" : "non-compliant");

    html << "<div class=\"" << compliance_class << "\">\n";
    html << "  <h3>Certification Compliance Status: "
         << (result.is_certification_ready ? "READY" :
             (result.is_compliant ? "CONDITIONAL" : "NOT READY")) << "</h3>\n";
    html << "  <p>" << result.compliance_statement << "</p>\n";
    html << "  <p><strong>Compliance Percentage:</strong> "
         << std::fixed << std::setprecision(1) << result.compliance_percentage << "%</p>\n";
    html << "</div>\n";

    if (!result.unsatisfied_objectives.empty()) {
        html << "<div class=\"non-compliant\">\n";
        html << "  <h4>Unsatisfied Objectives (BLOCKING)</h4>\n";
        html << "  <ul>\n";
        for (const auto& obj : result.unsatisfied_objectives) {
            html << "    <li>" << obj << "</li>\n";
        }
        html << "  </ul>\n";
        html << "</div>\n";
    }

    if (!result.open_deviations.empty()) {
        html << "<div class=\"warning\">\n";
        html << "  <h4>Unapproved Deviations</h4>\n";
        html << "  <ul>\n";
        for (const auto& dev : result.open_deviations) {
            html << "    <li>" << dev << "</li>\n";
        }
        html << "  </ul>\n";
        html << "</div>\n";
    }

    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateObjectiveTableHTML(
    const std::vector<DO178CObjective>& objectives) const {

    std::stringstream html;
    html << "<table>\n";
    html << "  <thead>\n";
    html << "    <tr>\n";
    html << "      <th>Objective ID</th>\n";
    html << "      <th>Description</th>\n";
    html << "      <th>Status</th>\n";
    html << "      <th>Evidence</th>\n";
    html << "      <th>Compliance Statement</th>\n";
    html << "    </tr>\n";
    html << "  </thead>\n";
    html << "  <tbody>\n";

    for (const auto& obj : objectives) {
        std::string status_class;
        switch (obj.status) {
            case ObjectiveStatus::SATISFIED: status_class = "status-satisfied"; break;
            case ObjectiveStatus::PARTIALLY_SATISFIED: status_class = "status-partial"; break;
            case ObjectiveStatus::NOT_SATISFIED: status_class = "status-notsatisfied"; break;
            case ObjectiveStatus::NOT_APPLICABLE: status_class = "status-na"; break;
            case ObjectiveStatus::ALTERNATIVE_MEANS: status_class = "status-alternative"; break;
        }

        html << "    <tr>\n";
        html << "      <td>" << obj.objective_id << "</td>\n";
        html << "      <td>" << obj.objective_text << "</td>\n";
        html << "      <td class=\"" << status_class << "\">" << formatObjectiveStatus(obj.status) << "</td>\n";
        html << "      <td>";
        for (size_t i = 0; i < obj.evidence_documents.size(); ++i) {
            if (i > 0) html << ", ";
            html << obj.evidence_documents[i];
        }
        html << "</td>\n";
        html << "      <td>" << obj.compliance_statement << "</td>\n";
        html << "    </tr>\n";
    }

    html << "  </tbody>\n";
    html << "</table>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateLifecycleDataTableHTML(
    const std::vector<SoftwareLifecycleDataRef>& docs) const {

    std::stringstream html;
    html << "<table>\n";
    html << "  <thead>\n";
    html << "    <tr>\n";
    html << "      <th>Document ID</th>\n";
    html << "      <th>Title</th>\n";
    html << "      <th>Document Number</th>\n";
    html << "      <th>Revision</th>\n";
    html << "      <th>Date</th>\n";
    html << "      <th>Status</th>\n";
    html << "    </tr>\n";
    html << "  </thead>\n";
    html << "  <tbody>\n";

    for (const auto& doc : docs) {
        html << "    <tr>\n";
        html << "      <td>" << doc.document_id << "</td>\n";
        html << "      <td>" << doc.document_title << "</td>\n";
        html << "      <td>" << doc.document_number << "</td>\n";
        html << "      <td>" << doc.revision << "</td>\n";
        html << "      <td>" << doc.date << "</td>\n";
        html << "      <td class=\"" << (doc.is_approved ? "status-satisfied" : "status-partial") << "\">"
             << (doc.is_approved ? "Approved" : "Pending") << "</td>\n";
        html << "    </tr>\n";
    }

    html << "  </tbody>\n";
    html << "</table>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateDeviationTableHTML(
    const std::vector<ComplianceDeviation>& deviations) const {

    std::stringstream html;
    html << "<table>\n";
    html << "  <thead>\n";
    html << "    <tr>\n";
    html << "      <th>Deviation ID</th>\n";
    html << "      <th>Objective</th>\n";
    html << "      <th>Type</th>\n";
    html << "      <th>Description</th>\n";
    html << "      <th>Approval Status</th>\n";
    html << "      <th>Authority</th>\n";
    html << "    </tr>\n";
    html << "  </thead>\n";
    html << "  <tbody>\n";

    for (const auto& dev : deviations) {
        html << "    <tr>\n";
        html << "      <td>" << dev.deviation_id << "</td>\n";
        html << "      <td>" << dev.objective_id << "</td>\n";
        html << "      <td>" << dev.deviation_type << "</td>\n";
        html << "      <td>" << dev.description << "</td>\n";
        html << "      <td class=\"" << (dev.is_approved ? "status-satisfied" : "status-notsatisfied") << "\">"
             << (dev.is_approved ? "Approved" : "Pending") << "</td>\n";
        html << "      <td>" << dev.approval_authority << "</td>\n";
        html << "    </tr>\n";
    }

    html << "  </tbody>\n";
    html << "</table>\n";
    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateHTMLSummary() const {
    std::stringstream html;

    html << generateHTMLHeader("Software Accomplishment Summary - " + pImpl_->config_.project_name);

    // Title and document info
    html << "<h1>Software Accomplishment Summary</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>System:</strong> " << pImpl_->config_.system_name << "</p>\n";
    html << "  <p><strong>Version:</strong> " << pImpl_->config_.project_version << "</p>\n";
    html << "  <p><strong>DAL Level:</strong> " << formatDAL(pImpl_->config_.dal_level) << "</p>\n";
    html << "  <p><strong>Certification Authority:</strong> " << pImpl_->config_.certification_authority << "</p>\n";
    html << "  <p><strong>Document Number:</strong> " << pImpl_->config_.document_number << " Rev " << pImpl_->config_.revision << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    // Table of contents
    html << "<div class=\"toc\">\n";
    html << "  <h2>Table of Contents</h2>\n";
    html << "  <ul>\n";
    html << "    <li><a href=\"#section1\">1. Introduction and Software Overview</a></li>\n";
    html << "    <li><a href=\"#section2\">2. Certification Basis</a></li>\n";
    html << "    <li><a href=\"#section3\">3. Software Identification</a></li>\n";
    html << "    <li><a href=\"#section4\">4. Compliance Assessment</a></li>\n";
    html << "    <li><a href=\"#section5\">5. DO-178C Objectives Compliance Matrix</a></li>\n";
    html << "    <li><a href=\"#section6\">6. Software Lifecycle Data</a></li>\n";
    html << "    <li><a href=\"#section7\">7. Deviations and Alternative Means of Compliance</a></li>\n";
    html << "    <li><a href=\"#section8\">8. Open Problem Reports</a></li>\n";
    html << "    <li><a href=\"#section9\">9. Compliance Declaration</a></li>\n";
    html << "  </ul>\n";
    html << "</div>\n";

    // Section 1: Introduction
    html << "<h2 id=\"section1\">1. Introduction and Software Overview</h2>\n";
    html << "<p>This Software Accomplishment Summary (SAS) is prepared in accordance with DO-178C, ";
    html << "\"Software Considerations in Airborne Systems and Equipment Certification.\" ";
    html << "It summarizes the software development and verification activities performed for the ";
    html << pImpl_->config_.project_name << " software and demonstrates compliance with all applicable ";
    html << "DO-178C objectives for " << formatDAL(pImpl_->config_.dal_level) << ".</p>\n";
    html << "<p>This document satisfies the requirements of CR-DEL-06: Software Accomplishment Summary ";
    html << "shall be produced documenting compliance with all DO-178C objectives.</p>\n";

    // Section 2: Certification Basis
    html << "<h2 id=\"section2\">2. Certification Basis</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Item</th><th>Value</th></tr>\n";
    html << "  <tr><td>Certification Authority</td><td>" << pImpl_->config_.certification_basis.certification_authority << "</td></tr>\n";
    html << "  <tr><td>Certification Type</td><td>" << pImpl_->config_.certification_basis.certification_type << "</td></tr>\n";
    html << "  <tr><td>Certification Project</td><td>" << pImpl_->config_.certification_basis.certification_project << "</td></tr>\n";
    html << "  <tr><td>Regulation Reference</td><td>" << pImpl_->config_.certification_basis.regulation_reference << "</td></tr>\n";
    html << "  <tr><td>Compliance Document</td><td>" << pImpl_->config_.certification_basis.compliance_document << "</td></tr>\n";
    html << "  <tr><td>PSAC Reference</td><td>" << pImpl_->config_.certification_basis.psac_reference << "</td></tr>\n";
    html << "</table>\n";

    // Section 3: Software Identification
    html << "<h2 id=\"section3\">3. Software Identification</h2>\n";
    html << "<table>\n";
    html << "  <tr><th>Item</th><th>Value</th></tr>\n";
    html << "  <tr><td>Software Name</td><td>" << pImpl_->config_.software_id.software_name << "</td></tr>\n";
    html << "  <tr><td>Part Number</td><td>" << pImpl_->config_.software_id.part_number << "</td></tr>\n";
    html << "  <tr><td>Version</td><td>" << pImpl_->config_.software_id.version << "</td></tr>\n";
    html << "  <tr><td>Build ID</td><td>" << pImpl_->config_.software_id.build_id << "</td></tr>\n";
    html << "  <tr><td>Baseline ID</td><td>" << pImpl_->config_.software_id.baseline_id << "</td></tr>\n";
    html << "  <tr><td>DAL Level</td><td>" << formatDAL(pImpl_->config_.software_id.dal_level) << "</td></tr>\n";
    html << "  <tr><td>Aircraft Type</td><td>" << pImpl_->config_.software_id.aircraft_type << "</td></tr>\n";
    html << "  <tr><td>ATA Chapter</td><td>" << pImpl_->config_.software_id.ata_chapter << "</td></tr>\n";
    html << "  <tr><td>Function Description</td><td>" << pImpl_->config_.software_id.function_description << "</td></tr>\n";
    html << "</table>\n";

    // Section 4: Compliance Assessment
    html << "<h2 id=\"section4\">4. Compliance Assessment</h2>\n";
    auto compliance = assessCompliance();
    html << generateComplianceStatementHTML(compliance);

    auto stats = calculateStatistics();
    html << "<h3>4.1 Compliance Statistics</h3>\n";
    html << generateStatisticsHTML(stats);

    // Section 5: DO-178C Objectives Compliance Matrix
    html << "<h2 id=\"section5\">5. DO-178C Objectives Compliance Matrix</h2>\n";

    // Group objectives by table
    std::map<DO178CTable, std::vector<DO178CObjective>> by_table;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        by_table[obj.table].push_back(obj);
    }

    for (const auto& [table, objs] : by_table) {
        html << "<h3>" << formatTable(table) << "</h3>\n";

        // Sort objectives by ID
        auto sorted_objs = objs;
        std::sort(sorted_objs.begin(), sorted_objs.end(),
            [](const DO178CObjective& a, const DO178CObjective& b) {
                return a.objective_id < b.objective_id;
            });

        html << generateObjectiveTableHTML(sorted_objs);
    }

    // Section 6: Software Lifecycle Data
    html << "<h2 id=\"section6\">6. Software Lifecycle Data</h2>\n";
    html << "<p>The following software lifecycle data items have been produced in accordance with the approved PSAC:</p>\n";

    std::vector<SoftwareLifecycleDataRef> all_docs;
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        all_docs.push_back(doc);
    }
    std::sort(all_docs.begin(), all_docs.end(),
        [](const SoftwareLifecycleDataRef& a, const SoftwareLifecycleDataRef& b) {
            return a.document_id < b.document_id;
        });

    html << generateLifecycleDataTableHTML(all_docs);

    // Section 7: Deviations
    html << "<h2 id=\"section7\">7. Deviations and Alternative Means of Compliance</h2>\n";
    if (pImpl_->deviations_.empty()) {
        html << "<p>No deviations from DO-178C objectives have been identified.</p>\n";
    } else {
        std::vector<ComplianceDeviation> all_devs;
        for (const auto& [id, dev] : pImpl_->deviations_) {
            all_devs.push_back(dev);
        }
        html << generateDeviationTableHTML(all_devs);
    }

    // Section 8: Open Problem Reports
    html << "<h2 id=\"section8\">8. Open Problem Reports</h2>\n";
    if (pImpl_->issue_log_generator_) {
        auto issue_compliance = pImpl_->issue_log_generator_->assessCompliance();
        if (issue_compliance.certification_ready) {
            html << "<div class=\"compliant\">\n";
            html << "  <p>No open catastrophic or hazardous problem reports exist per CR-DEL-04.</p>\n";
            html << "</div>\n";
        } else {
            html << "<div class=\"non-compliant\">\n";
            html << "  <p>Open problem reports require resolution before certification. See Issue and Anomaly Log.</p>\n";
            html << "</div>\n";
        }
    } else {
        html << "<p>Refer to the Issue and Anomaly Log (CR-DEL-04) for complete problem report status.</p>\n";
    }

    // Section 9: Compliance Declaration
    html << "<h2 id=\"section9\">9. Compliance Declaration</h2>\n";
    html << "<p>Based on the software development and verification activities summarized in this document, ";
    html << "the undersigned certify that the " << pImpl_->config_.project_name << " software has been ";
    html << "developed in accordance with DO-178C and satisfies all applicable objectives for ";
    html << formatDAL(pImpl_->config_.dal_level) << ".</p>\n";

    html << generateSignatureBlockHTML();

    // Footer
    html << "<footer style=\"margin-top: 30px; padding-top: 15px; border-top: 1px solid #ccc; font-size: 0.9em; color: #666;\">\n";
    html << "  <p>Document Number: " << pImpl_->config_.document_number << " Rev " << pImpl_->config_.revision << "</p>\n";
    html << "  <p>Generated per DO-178C Software Accomplishment Summary requirements (CR-DEL-06)</p>\n";
    html << "</footer>\n";

    html << generateHTMLFooter();

    return html.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateXMLSummary() const {
    std::stringstream xml;
    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<SoftwareAccomplishmentSummary xmlns=\"urn:do178c:sas\">\n";

    // Document info
    xml << "  <DocumentInfo>\n";
    xml << "    <ProjectName>" << pImpl_->config_.project_name << "</ProjectName>\n";
    xml << "    <SystemName>" << pImpl_->config_.system_name << "</SystemName>\n";
    xml << "    <Version>" << pImpl_->config_.project_version << "</Version>\n";
    xml << "    <DALLevel>" << formatDAL(pImpl_->config_.dal_level) << "</DALLevel>\n";
    xml << "    <DocumentNumber>" << pImpl_->config_.document_number << "</DocumentNumber>\n";
    xml << "    <Revision>" << pImpl_->config_.revision << "</Revision>\n";
    xml << "    <GeneratedDate>" << pImpl_->getCurrentTimestamp() << "</GeneratedDate>\n";
    xml << "    <CertificationAuthority>" << pImpl_->config_.certification_authority << "</CertificationAuthority>\n";
    xml << "  </DocumentInfo>\n";

    // Compliance status
    xml << "  <ComplianceStatus>\n";
    xml << "    <CertificationReady>" << (compliance.is_certification_ready ? "true" : "false") << "</CertificationReady>\n";
    xml << "    <CompliancePercentage>" << std::fixed << std::setprecision(1) << compliance.compliance_percentage << "</CompliancePercentage>\n";
    xml << "    <Statement><![CDATA[" << compliance.compliance_statement << "]]></Statement>\n";
    xml << "  </ComplianceStatus>\n";

    // Statistics
    xml << "  <Statistics>\n";
    xml << "    <TotalObjectives>" << stats.total_objectives << "</TotalObjectives>\n";
    xml << "    <SatisfiedObjectives>" << stats.satisfied_objectives << "</SatisfiedObjectives>\n";
    xml << "    <NotSatisfied>" << stats.not_satisfied << "</NotSatisfied>\n";
    xml << "    <AlternativeMeans>" << stats.alternative_means << "</AlternativeMeans>\n";
    xml << "    <NotApplicable>" << stats.not_applicable << "</NotApplicable>\n";
    xml << "  </Statistics>\n";

    // Objectives
    xml << "  <Objectives>\n";
    for (const auto& [id, obj] : pImpl_->objectives_) {
        xml << "    <Objective>\n";
        xml << "      <ObjectiveId>" << obj.objective_id << "</ObjectiveId>\n";
        xml << "      <Text><![CDATA[" << obj.objective_text << "]]></Text>\n";
        xml << "      <Table>" << DO178CTableToString(obj.table) << "</Table>\n";
        xml << "      <Status>" << ObjectiveStatusToString(obj.status) << "</Status>\n";
        xml << "      <Evidence>\n";
        for (const auto& ev : obj.evidence_documents) {
            xml << "        <Document>" << ev << "</Document>\n";
        }
        xml << "      </Evidence>\n";
        xml << "      <ComplianceStatement><![CDATA[" << obj.compliance_statement << "]]></ComplianceStatement>\n";
        xml << "    </Objective>\n";
    }
    xml << "  </Objectives>\n";

    // Lifecycle data
    xml << "  <LifecycleData>\n";
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        xml << "    <Document>\n";
        xml << "      <DocumentId>" << doc.document_id << "</DocumentId>\n";
        xml << "      <Title><![CDATA[" << doc.document_title << "]]></Title>\n";
        xml << "      <DocumentNumber>" << doc.document_number << "</DocumentNumber>\n";
        xml << "      <Revision>" << doc.revision << "</Revision>\n";
        xml << "      <Date>" << doc.date << "</Date>\n";
        xml << "      <Approved>" << (doc.is_approved ? "true" : "false") << "</Approved>\n";
        xml << "    </Document>\n";
    }
    xml << "  </LifecycleData>\n";

    // Deviations
    xml << "  <Deviations>\n";
    for (const auto& [id, dev] : pImpl_->deviations_) {
        xml << "    <Deviation>\n";
        xml << "      <DeviationId>" << dev.deviation_id << "</DeviationId>\n";
        xml << "      <ObjectiveId>" << dev.objective_id << "</ObjectiveId>\n";
        xml << "      <Type>" << dev.deviation_type << "</Type>\n";
        xml << "      <Description><![CDATA[" << dev.description << "]]></Description>\n";
        xml << "      <Approved>" << (dev.is_approved ? "true" : "false") << "</Approved>\n";
        xml << "      <ApprovalAuthority>" << dev.approval_authority << "</ApprovalAuthority>\n";
        xml << "    </Deviation>\n";
    }
    xml << "  </Deviations>\n";

    xml << "</SoftwareAccomplishmentSummary>\n";

    return xml.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateJSONSummary() const {
    std::stringstream json;
    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    json << "{\n";
    json << "  \"documentInfo\": {\n";
    json << "    \"projectName\": \"" << pImpl_->config_.project_name << "\",\n";
    json << "    \"systemName\": \"" << pImpl_->config_.system_name << "\",\n";
    json << "    \"version\": \"" << pImpl_->config_.project_version << "\",\n";
    json << "    \"dalLevel\": \"" << formatDAL(pImpl_->config_.dal_level) << "\",\n";
    json << "    \"documentNumber\": \"" << pImpl_->config_.document_number << "\",\n";
    json << "    \"revision\": \"" << pImpl_->config_.revision << "\",\n";
    json << "    \"generatedDate\": \"" << pImpl_->getCurrentTimestamp() << "\"\n";
    json << "  },\n";

    json << "  \"complianceStatus\": {\n";
    json << "    \"certificationReady\": " << (compliance.is_certification_ready ? "true" : "false") << ",\n";
    json << "    \"compliancePercentage\": " << std::fixed << std::setprecision(1) << compliance.compliance_percentage << ",\n";
    json << "    \"statement\": \"" << compliance.compliance_statement << "\"\n";
    json << "  },\n";

    json << "  \"statistics\": {\n";
    json << "    \"totalObjectives\": " << stats.total_objectives << ",\n";
    json << "    \"satisfiedObjectives\": " << stats.satisfied_objectives << ",\n";
    json << "    \"notSatisfied\": " << stats.not_satisfied << ",\n";
    json << "    \"alternativeMeans\": " << stats.alternative_means << ",\n";
    json << "    \"notApplicable\": " << stats.not_applicable << "\n";
    json << "  },\n";

    json << "  \"objectives\": [\n";
    size_t count = 0;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        json << "    {\n";
        json << "      \"objectiveId\": \"" << obj.objective_id << "\",\n";
        json << "      \"text\": \"" << obj.objective_text << "\",\n";
        json << "      \"table\": \"" << DO178CTableToString(obj.table) << "\",\n";
        json << "      \"status\": \"" << ObjectiveStatusToString(obj.status) << "\"\n";
        json << "    }" << (++count < pImpl_->objectives_.size() ? "," : "") << "\n";
    }
    json << "  ]\n";
    json << "}\n";

    return json.str();
}

std::string SoftwareAccomplishmentSummaryGenerator::generateCSVSummary() const {
    std::stringstream csv;

    csv << "Objective ID,Table,Description,Status,Evidence,Compliance Statement\n";

    for (const auto& [id, obj] : pImpl_->objectives_) {
        csv << "\"" << obj.objective_id << "\",";
        csv << "\"" << formatTable(obj.table) << "\",";
        csv << "\"" << obj.objective_text << "\",";
        csv << "\"" << formatObjectiveStatus(obj.status) << "\",";
        csv << "\"";
        for (size_t i = 0; i < obj.evidence_documents.size(); ++i) {
            if (i > 0) csv << "; ";
            csv << obj.evidence_documents[i];
        }
        csv << "\",";
        csv << "\"" << obj.compliance_statement << "\"\n";
    }

    return csv.str();
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateSAS(
    SASExportFormat format,
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::string content;
    switch (format) {
        case SASExportFormat::HTML:
        case SASExportFormat::PDF_READY:
            content = generateHTMLSummary();
            break;
        case SASExportFormat::XML:
            content = generateXMLSummary();
            break;
        case SASExportFormat::JSON:
            content = generateJSONSummary();
            break;
        case SASExportFormat::CSV:
            content = generateCSVSummary();
            break;
        default:
            return StatusCode::ERROR_NOT_SUPPORTED;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << content;
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateExecutiveSummary(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    auto stats = calculateStatistics();
    auto compliance = assessCompliance();

    std::stringstream html;
    html << generateHTMLHeader("Software Accomplishment Summary - Executive Summary");

    html << "<h1>Software Accomplishment Summary - Executive Summary</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>System:</strong> " << pImpl_->config_.system_name << "</p>\n";
    html << "  <p><strong>Version:</strong> " << pImpl_->config_.project_version << "</p>\n";
    html << "  <p><strong>DAL Level:</strong> " << formatDAL(pImpl_->config_.dal_level) << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    html << "<h2>Certification Compliance Status</h2>\n";
    html << generateComplianceStatementHTML(compliance);

    html << "<h2>Key Metrics</h2>\n";
    html << generateStatisticsHTML(stats);

    html << "<h2>Summary Assessment</h2>\n";
    if (compliance.is_certification_ready) {
        html << "<div class=\"compliant\">\n";
        html << "  <p><strong>RECOMMENDATION: PROCEED TO CERTIFICATION</strong></p>\n";
        html << "  <p>All DO-178C objectives for " << formatDAL(pImpl_->config_.dal_level)
             << " have been satisfied. The Software Accomplishment Summary meets CR-DEL-06 requirements.</p>\n";
        html << "</div>\n";
    } else {
        html << "<div class=\"non-compliant\">\n";
        html << "  <p><strong>RECOMMENDATION: DO NOT PROCEED TO CERTIFICATION</strong></p>\n";
        html << "  <p>The following items must be resolved before certification:</p>\n";
        if (!compliance.unsatisfied_objectives.empty()) {
            html << "  <ul>\n";
            for (const auto& item : compliance.unsatisfied_objectives) {
                html << "    <li>" << item << "</li>\n";
            }
            html << "  </ul>\n";
        }
        html << "</div>\n";
    }

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateComplianceMatrix(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;
    html << generateHTMLHeader("DO-178C Objectives Compliance Matrix");

    html << "<h1>DO-178C Objectives Compliance Matrix</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>DAL Level:</strong> " << formatDAL(pImpl_->config_.dal_level) << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    // Group by table
    std::map<DO178CTable, std::vector<DO178CObjective>> by_table;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        by_table[obj.table].push_back(obj);
    }

    for (const auto& [table, objs] : by_table) {
        html << "<h2>" << formatTable(table) << "</h2>\n";

        auto sorted_objs = objs;
        std::sort(sorted_objs.begin(), sorted_objs.end(),
            [](const DO178CObjective& a, const DO178CObjective& b) {
                return a.objective_id < b.objective_id;
            });

        html << generateObjectiveTableHTML(sorted_objs);
    }

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateLifecycleDataIndex(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;
    html << generateHTMLHeader("Software Lifecycle Data Index");

    html << "<h1>Software Lifecycle Data Index</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    std::vector<SoftwareLifecycleDataRef> all_docs;
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        all_docs.push_back(doc);
    }
    std::sort(all_docs.begin(), all_docs.end(),
        [](const SoftwareLifecycleDataRef& a, const SoftwareLifecycleDataRef& b) {
            return a.document_id < b.document_id;
        });

    html << generateLifecycleDataTableHTML(all_docs);

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateDeviationReport(
    const std::string& output_path) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;
    html << generateHTMLHeader("Deviations and Alternative Means of Compliance");

    html << "<h1>Deviations and Alternative Means of Compliance</h1>\n";
    html << "<div class=\"header-info\">\n";
    html << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
    html << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
    html << "</div>\n";

    if (pImpl_->deviations_.empty()) {
        html << "<p>No deviations from DO-178C objectives have been identified.</p>\n";
    } else {
        std::vector<ComplianceDeviation> all_devs;
        for (const auto& [id, dev] : pImpl_->deviations_) {
            all_devs.push_back(dev);
        }
        html << generateDeviationTableHTML(all_devs);

        // Detailed deviation descriptions
        html << "<h2>Detailed Deviation Descriptions</h2>\n";
        for (const auto& dev : all_devs) {
            html << "<div style=\"border: 1px solid #ccc; padding: 15px; margin: 15px 0; border-radius: 5px;\">\n";
            html << "  <h3>" << dev.deviation_id << " - " << dev.objective_id << "</h3>\n";
            html << "  <p><strong>Type:</strong> " << dev.deviation_type << "</p>\n";
            html << "  <p><strong>Description:</strong> " << dev.description << "</p>\n";
            html << "  <p><strong>Justification:</strong> " << dev.justification << "</p>\n";
            html << "  <p><strong>Safety Impact Analysis:</strong> " << dev.safety_impact_analysis << "</p>\n";
            html << "  <p><strong>Mitigation Measures:</strong> " << dev.mitigation_measures << "</p>\n";
            html << "  <p><strong>Approval Status:</strong> " << (dev.is_approved ? "Approved" : "Pending") << "</p>\n";
            if (dev.is_approved) {
                html << "  <p><strong>Approval Authority:</strong> " << dev.approval_authority << "</p>\n";
                html << "  <p><strong>Approval Reference:</strong> " << dev.approval_reference << "</p>\n";
                html << "  <p><strong>Approval Date:</strong> " << dev.approval_date << "</p>\n";
            }
            html << "</div>\n";
        }
    }

    html << generateHTMLFooter();

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::ERROR_GENERAL;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateCertificationEvidencePackage(
    const std::string& output_directory) const {

    // Create output directory
    std::string mkdir_cmd = "mkdir -p " + output_directory;
    system(mkdir_cmd.c_str());

    StatusCode status;

    // Generate main SAS in multiple formats
    status = generateSAS(SASExportFormat::HTML,
        output_directory + "/software_accomplishment_summary.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateSAS(SASExportFormat::XML,
        output_directory + "/software_accomplishment_summary.xml");
    if (status != StatusCode::SUCCESS) return status;

    status = generateSAS(SASExportFormat::JSON,
        output_directory + "/software_accomplishment_summary.json");
    if (status != StatusCode::SUCCESS) return status;

    // Generate executive summary
    status = generateExecutiveSummary(
        output_directory + "/executive_summary.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate compliance matrix
    status = generateComplianceMatrix(
        output_directory + "/compliance_matrix.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate lifecycle data index
    status = generateLifecycleDataIndex(
        output_directory + "/lifecycle_data_index.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate deviation report
    status = generateDeviationReport(
        output_directory + "/deviation_report.html");
    if (status != StatusCode::SUCCESS) return status;

    // Export CSV for analysis
    status = exportToCSV(
        output_directory + "/objectives_data.csv");
    if (status != StatusCode::SUCCESS) return status;

    // Generate index file
    std::ofstream index(output_directory + "/index.html");
    if (index.is_open()) {
        index << generateHTMLHeader("Software Accomplishment Summary - Certification Evidence Package");
        index << "<h1>Software Accomplishment Summary - Certification Evidence Package</h1>\n";
        index << "<div class=\"header-info\">\n";
        index << "  <p><strong>Project:</strong> " << pImpl_->config_.project_name << "</p>\n";
        index << "  <p><strong>Document Number:</strong> " << pImpl_->config_.document_number << "</p>\n";
        index << "  <p><strong>Generated:</strong> " << pImpl_->getCurrentTimestamp() << "</p>\n";
        index << "</div>\n";
        index << "<h2>Package Contents</h2>\n";
        index << "<ul>\n";
        index << "  <li><a href=\"executive_summary.html\">Executive Summary</a></li>\n";
        index << "  <li><a href=\"software_accomplishment_summary.html\">Software Accomplishment Summary (HTML)</a></li>\n";
        index << "  <li><a href=\"software_accomplishment_summary.xml\">Software Accomplishment Summary (XML)</a></li>\n";
        index << "  <li><a href=\"software_accomplishment_summary.json\">Software Accomplishment Summary (JSON)</a></li>\n";
        index << "  <li><a href=\"compliance_matrix.html\">DO-178C Objectives Compliance Matrix</a></li>\n";
        index << "  <li><a href=\"lifecycle_data_index.html\">Software Lifecycle Data Index</a></li>\n";
        index << "  <li><a href=\"deviation_report.html\">Deviations and Alternative Means</a></li>\n";
        index << "  <li><a href=\"objectives_data.csv\">Objectives Data (CSV Export)</a></li>\n";
        index << "</ul>\n";
        index << generateHTMLFooter();
        index.close();
    }

    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::exportToCSV(const std::string& output_path) const {
    return generateSAS(SASExportFormat::CSV, output_path);
}

std::vector<DO178CObjective> SoftwareAccomplishmentSummaryGenerator::getAllObjectives() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<DO178CObjective> result;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        result.push_back(obj);
    }
    return result;
}

std::vector<DO178CObjective> SoftwareAccomplishmentSummaryGenerator::getObjectivesByTable(
    DO178CTable table) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<DO178CObjective> result;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        if (obj.table == table) {
            result.push_back(obj);
        }
    }
    return result;
}

std::vector<DO178CObjective> SoftwareAccomplishmentSummaryGenerator::getObjectivesByStatus(
    ObjectiveStatus status) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<DO178CObjective> result;
    for (const auto& [id, obj] : pImpl_->objectives_) {
        if (obj.status == status) {
            result.push_back(obj);
        }
    }
    return result;
}

std::optional<DO178CObjective> SoftwareAccomplishmentSummaryGenerator::getObjective(
    const std::string& objective_id) const {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->objectives_.find(objective_id);
    if (it != pImpl_->objectives_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<SoftwareLifecycleDataRef> SoftwareAccomplishmentSummaryGenerator::getAllLifecycleData() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<SoftwareLifecycleDataRef> result;
    for (const auto& [id, doc] : pImpl_->lifecycle_data_) {
        result.push_back(doc);
    }
    return result;
}

std::vector<ComplianceDeviation> SoftwareAccomplishmentSummaryGenerator::getAllDeviations() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<ComplianceDeviation> result;
    for (const auto& [id, dev] : pImpl_->deviations_) {
        result.push_back(dev);
    }
    return result;
}

const SASGeneratorConfig& SoftwareAccomplishmentSummaryGenerator::getConfig() const {
    return pImpl_->config_;
}

void SoftwareAccomplishmentSummaryGenerator::setDER(
    const std::string& name,
    const std::string& designation,
    const std::string& organization) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->der_name_ = name;
    pImpl_->der_designation_ = designation;
    pImpl_->der_organization_ = organization;
}

void SoftwareAccomplishmentSummaryGenerator::setSQASignatory(
    const std::string& name,
    const std::string& title,
    const std::string& organization) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->sqa_name_ = name;
    pImpl_->sqa_title_ = title;
    pImpl_->sqa_organization_ = organization;
}

void SoftwareAccomplishmentSummaryGenerator::setSCMSignatory(
    const std::string& name,
    const std::string& title,
    const std::string& organization) {

    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->scm_name_ = name;
    pImpl_->scm_title_ = title;
    pImpl_->scm_organization_ = organization;
}

// Factory implementations
DO178CObjective SASEntryFactory::createObjective(
    const std::string& objective_id,
    const std::string& text,
    DO178CTable table,
    const ObjectiveApplicability& applicability) {

    DO178CObjective obj;
    obj.objective_id = objective_id;
    obj.objective_text = text;
    obj.table = table;
    obj.applicability = applicability;
    obj.status = ObjectiveStatus::NOT_SATISFIED;
    return obj;
}

SoftwareLifecycleDataRef SASEntryFactory::createLifecycleDataRef(
    const std::string& doc_id,
    const std::string& title,
    const std::string& location) {

    SoftwareLifecycleDataRef doc;
    doc.document_id = doc_id;
    doc.document_title = title;
    doc.location = location;
    doc.is_approved = false;

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
    doc.date = ss.str();

    return doc;
}

ComplianceDeviation SASEntryFactory::createDeviation(
    const std::string& objective_id,
    const std::string& deviation_type,
    const std::string& description,
    const std::string& justification) {

    ComplianceDeviation dev;
    dev.objective_id = objective_id;
    dev.deviation_type = deviation_type;
    dev.description = description;
    dev.justification = justification;
    dev.is_approved = false;

    return dev;
}

CertificationBasis SASEntryFactory::createFAACertificationBasis(
    const std::string& project_name,
    const std::string& tc_number,
    DesignAssuranceLevel dal) {

    CertificationBasis basis;
    basis.certification_authority = "FAA";
    basis.certification_type = "Type Certificate";
    basis.certification_project = tc_number;
    basis.regulation_reference = "14 CFR 25.1309";
    basis.compliance_document = "DO-178C";
    return basis;
}

CertificationBasis SASEntryFactory::createEASACertificationBasis(
    const std::string& project_name,
    const std::string& tc_number,
    DesignAssuranceLevel dal) {

    CertificationBasis basis;
    basis.certification_authority = "EASA";
    basis.certification_type = "Type Certificate";
    basis.certification_project = tc_number;
    basis.regulation_reference = "CS 25.1309";
    basis.compliance_document = "ED-12C";
    return basis;
}

// Utility implementations
std::vector<std::string> SASUtils::validateCRDEL06Compliance(
    const SoftwareAccomplishmentSummaryGenerator& sas_generator) {

    std::vector<std::string> findings;

    auto compliance = sas_generator.assessCompliance();

    if (!compliance.unsatisfied_objectives.empty()) {
        findings.push_back("CR-DEL-06 VIOLATION: " +
            std::to_string(compliance.unsatisfied_objectives.size()) +
            " DO-178C objective(s) not satisfied");
    }

    if (!compliance.open_deviations.empty()) {
        findings.push_back("CR-DEL-06 WARNING: " +
            std::to_string(compliance.open_deviations.size()) +
            " deviation(s) not approved");
    }

    if (!compliance.missing_evidence.empty()) {
        findings.push_back("CR-DEL-06 WARNING: " +
            std::to_string(compliance.missing_evidence.size()) +
            " objective(s) missing evidence");
    }

    if (findings.empty()) {
        findings.push_back("CR-DEL-06 COMPLIANT: Software Accomplishment Summary documents compliance with all DO-178C objectives");
    }

    return findings;
}

std::vector<std::string> SASUtils::getRequiredObjectivesForDAL(DesignAssuranceLevel dal) {
    std::vector<std::string> required;

    // This would return the list of objective IDs required for the given DAL
    // Based on DO-178C Table A-1 through A-10 applicability

    // For DAL A, all objectives are required
    // For DAL B, most are required except some Table A-7 objectives
    // For DAL C, fewer objectives, mainly planning and basic verification
    // For DAL D, minimal objectives

    return required;
}

double SASUtils::calculateCompliancePercentage(size_t satisfied, size_t total) {
    if (total == 0) return 0.0;
    return (static_cast<double>(satisfied) / total) * 100.0;
}

std::map<std::string, std::string> SASUtils::getStandardLifecycleDocuments() {
    return {
        {"PSAC", "Plan for Software Aspects of Certification"},
        {"SDP", "Software Development Plan"},
        {"SVP", "Software Verification Plan"},
        {"SCMP", "Software Configuration Management Plan"},
        {"SQAP", "Software Quality Assurance Plan"},
        {"SRD", "Software Requirements Document"},
        {"SDD", "Software Design Document"},
        {"SCS", "Software Coding Standards"},
        {"SVCP", "Software Verification Cases and Procedures"},
        {"SVR", "Software Verification Results"},
        {"SCI", "Software Configuration Index"},
        {"SAS", "Software Accomplishment Summary"},
        {"RTM", "Requirements Traceability Matrix"}
    };
}

bool SASUtils::validateObjectiveId(const std::string& objective_id) {
    // Valid format: A-X.Y where X is table number and Y is objective number
    std::regex pattern("A-[0-9]{1,2}\\.[0-9]{1,2}");
    return std::regex_match(objective_id, pattern);
}

std::string SASUtils::getTableName(DO178CTable table) {
    switch (table) {
        case DO178CTable::TABLE_A1: return "A-1";
        case DO178CTable::TABLE_A2: return "A-2";
        case DO178CTable::TABLE_A3: return "A-3";
        case DO178CTable::TABLE_A4: return "A-4";
        case DO178CTable::TABLE_A5: return "A-5";
        case DO178CTable::TABLE_A6: return "A-6";
        case DO178CTable::TABLE_A7: return "A-7";
        case DO178CTable::TABLE_A8: return "A-8";
        case DO178CTable::TABLE_A9: return "A-9";
        case DO178CTable::TABLE_A10: return "A-10";
        default: return "Unknown";
    }
}

std::string SASUtils::getTableDescription(DO178CTable table) {
    switch (table) {
        case DO178CTable::TABLE_A1: return "Software Planning Process";
        case DO178CTable::TABLE_A2: return "Software Development Process (Requirements)";
        case DO178CTable::TABLE_A3: return "Software Development Process (Design)";
        case DO178CTable::TABLE_A4: return "Software Development Process (Coding)";
        case DO178CTable::TABLE_A5: return "Verification of Outputs of Software Requirements Process";
        case DO178CTable::TABLE_A6: return "Verification of Outputs of Software Design Process";
        case DO178CTable::TABLE_A7: return "Verification of Outputs of Software Coding & Integration Process";
        case DO178CTable::TABLE_A8: return "Software Configuration Management Process";
        case DO178CTable::TABLE_A9: return "Software Quality Assurance Process";
        case DO178CTable::TABLE_A10: return "Certification Liaison Process";
        default: return "Unknown";
    }
}

} // namespace certification
} // namespace ap
