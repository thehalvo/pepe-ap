#include "do254_coverage_analysis_evidence_collector.h"
#include "logger.h"
#include "certification.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <filesystem>
#include <random>
#include <openssl/sha.h>

namespace ap {
namespace hardware {
namespace evidence {

namespace fs = std::filesystem;

CoverageAnalysisEvidenceCollector::CoverageAnalysisEvidenceCollector()
    : initialized_(false) {
}

CoverageAnalysisEvidenceCollector::~CoverageAnalysisEvidenceCollector() {
    if (initialized_) {
        shutdown();
    }
}

StatusCode CoverageAnalysisEvidenceCollector::initialize(
    const CoverageAnalysisCollectorConfig& config,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Initialize coverage analysis evidence collector");

    config_ = config;
    evidence_aggregator_ = evidence_aggregator;

    if (!config_.output_directory.empty()) {
        createDirectory(config_.output_directory);
        createDirectory(config_.output_directory + "/" + config_.evidence_archive_directory);
    }

    initialized_ = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Coverage analysis evidence collector initialized");

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::shutdown() {
    initialized_ = false;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Coverage analysis evidence collector shutdown");

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::recordAnalysisRun(
    const CoverageAnalysisRun& run) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Record coverage analysis run");

    std::lock_guard<std::mutex> lock(data_mutex_);

    analysis_runs_[run.run_id] = run;

    for (const auto& module_id : run.module_ids) {
        component_runs_[module_id].push_back(run.run_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded coverage analysis run: " + run.run_id +
                " with overall statement coverage: " +
                std::to_string(static_cast<int>(run.overall_statement_coverage)) + "%");

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::updateAnalysisRunStatus(
    const std::string& run_id,
    const std::string& status,
    bool analysis_complete) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = analysis_runs_.find(run_id);
    if (it == analysis_runs_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.run_status = status;
    it->second.analysis_complete = analysis_complete;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated analysis run status: " + run_id + " to " + status);

    return StatusCode::OK;
}

std::optional<CoverageAnalysisRun> CoverageAnalysisEvidenceCollector::getAnalysisRun(
    const std::string& run_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = analysis_runs_.find(run_id);
    if (it != analysis_runs_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<CoverageAnalysisRun> CoverageAnalysisEvidenceCollector::getAnalysisRunsForComponent(
    const std::string& component_id) const {

    std::vector<CoverageAnalysisRun> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = component_runs_.find(component_id);
    if (it != component_runs_.end()) {
        for (const auto& run_id : it->second) {
            auto run_it = analysis_runs_.find(run_id);
            if (run_it != analysis_runs_.end()) {
                results.push_back(run_it->second);
            }
        }
    }

    return results;
}

std::string CoverageAnalysisEvidenceCollector::importCoverageData(
    const std::string& coverage_db_path,
    CoverageToolType tool_type,
    const std::string& component_id) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Import coverage data from tool");

    CoverageAnalysisRun run;
    run.run_id = generateUniqueId("COV_RUN");
    run.run_name = "Imported from " + toolTypeToString(tool_type);
    run.run_date = std::chrono::system_clock::now();
    run.run_by = "System";
    run.tool_type = tool_type;
    run.tool_name = toolTypeToString(tool_type);
    run.coverage_database_path = coverage_db_path;
    run.run_status = "IMPORTED";
    run.analysis_complete = true;
    run.module_ids.push_back(component_id);

    recordAnalysisRun(run);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Imported coverage data: " + run.run_id + " from " + coverage_db_path);

    return run.run_id;
}

StatusCode CoverageAnalysisEvidenceCollector::recordModuleCoverage(
    const ModuleCoverageSummary& summary) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Record module coverage summary");

    std::lock_guard<std::mutex> lock(data_mutex_);

    module_coverages_[summary.module_id] = summary;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded module coverage: " + summary.module_name +
                " statement: " + std::to_string(static_cast<int>(summary.statement_coverage)) + "%" +
                " branch: " + std::to_string(static_cast<int>(summary.branch_coverage)) + "%" +
                " toggle: " + std::to_string(static_cast<int>(summary.toggle_coverage)) + "%");

    return StatusCode::OK;
}

std::optional<ModuleCoverageSummary> CoverageAnalysisEvidenceCollector::getModuleCoverage(
    const std::string& module_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = module_coverages_.find(module_id);
    if (it != module_coverages_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<ModuleCoverageSummary> CoverageAnalysisEvidenceCollector::getModuleCoveragesForComponent(
    const std::string& component_id) const {

    std::vector<ModuleCoverageSummary> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = component_modules_.find(component_id);
    if (it != component_modules_.end()) {
        for (const auto& module_id : it->second) {
            auto mod_it = module_coverages_.find(module_id);
            if (mod_it != module_coverages_.end()) {
                results.push_back(mod_it->second);
            }
        }
    } else {
        for (const auto& [id, summary] : module_coverages_) {
            results.push_back(summary);
        }
    }

    return results;
}

std::map<std::string, double> CoverageAnalysisEvidenceCollector::calculateAggregateCoverage(
    const std::string& component_id) const {

    std::map<std::string, double> coverage;

    auto modules = getModuleCoveragesForComponent(component_id);
    if (modules.empty()) {
        return coverage;
    }

    double total_statement = 0.0, total_branch = 0.0, total_toggle = 0.0;
    double total_fsm_state = 0.0, total_fsm_transition = 0.0, total_functional = 0.0;

    for (const auto& mod : modules) {
        total_statement += mod.statement_coverage;
        total_branch += mod.branch_coverage;
        total_toggle += mod.toggle_coverage;
        total_fsm_state += mod.fsm_state_coverage;
        total_fsm_transition += mod.fsm_transition_coverage;
        total_functional += mod.functional_coverage;
    }

    size_t count = modules.size();
    coverage["statement_coverage"] = total_statement / count;
    coverage["branch_coverage"] = total_branch / count;
    coverage["toggle_coverage"] = total_toggle / count;
    coverage["fsm_state_coverage"] = total_fsm_state / count;
    coverage["fsm_transition_coverage"] = total_fsm_transition / count;
    coverage["functional_coverage"] = total_functional / count;

    return coverage;
}

StatusCode CoverageAnalysisEvidenceCollector::recordCoverageGap(
    const CoverageGapRecord& gap) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Record coverage gap");

    std::lock_guard<std::mutex> lock(data_mutex_);

    coverage_gaps_[gap.gap_id] = gap;
    module_gaps_[gap.module_id].push_back(gap.gap_id);

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded coverage gap: " + gap.gap_id +
                " in module " + gap.module_id +
                " type: " + metricTypeToString(gap.metric_type));

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::updateGapResolution(
    const std::string& gap_id,
    const std::string& resolution_type,
    const std::string& resolution_description,
    const std::string& resolution_evidence) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_gaps_.find(gap_id);
    if (it == coverage_gaps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.resolution_type = resolution_type;
    it->second.resolution_description = resolution_description;
    it->second.resolution_evidence = resolution_evidence;
    it->second.resolved = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Updated gap resolution: " + gap_id + " type: " + resolution_type);

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::approveGapExclusion(
    const std::string& gap_id,
    const std::string& justification,
    const std::string& safety_assessment,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_gaps_.find(gap_id);
    if (it == coverage_gaps_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.exclusion_justification = justification;
    it->second.safety_impact_assessment = safety_assessment;
    it->second.exclusion_approved = true;
    it->second.exclusion_approver = approver;
    it->second.exclusion_date = std::chrono::system_clock::now();
    it->second.resolved = true;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Approved gap exclusion: " + gap_id + " by " + approver);

    return StatusCode::OK;
}

std::optional<CoverageGapRecord> CoverageAnalysisEvidenceCollector::getCoverageGap(
    const std::string& gap_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = coverage_gaps_.find(gap_id);
    if (it != coverage_gaps_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<CoverageGapRecord> CoverageAnalysisEvidenceCollector::getGapsForModule(
    const std::string& module_id) const {

    std::vector<CoverageGapRecord> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = module_gaps_.find(module_id);
    if (it != module_gaps_.end()) {
        for (const auto& gap_id : it->second) {
            auto gap_it = coverage_gaps_.find(gap_id);
            if (gap_it != coverage_gaps_.end()) {
                results.push_back(gap_it->second);
            }
        }
    }

    return results;
}

std::vector<CoverageGapRecord> CoverageAnalysisEvidenceCollector::getUnresolvedGaps(
    const std::string& component_id) const {

    std::vector<CoverageGapRecord> results;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, gap] : coverage_gaps_) {
        if (!gap.resolved) {
            results.push_back(gap);
        }
    }

    return results;
}

std::vector<std::string> CoverageAnalysisEvidenceCollector::analyzeDeadCodeGaps(
    const std::string& component_id) const {

    std::vector<std::string> dead_code_gaps;

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, gap] : coverage_gaps_) {
        if (gap.is_dead_code) {
            dead_code_gaps.push_back(id);
        }
    }

    return dead_code_gaps;
}

StatusCode CoverageAnalysisEvidenceCollector::recordCoverageClosure(
    const CoverageClosureRecord& closure) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Record coverage closure");

    std::lock_guard<std::mutex> lock(data_mutex_);

    closure_records_[closure.closure_id] = closure;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Recorded coverage closure: " + closure.closure_id +
                " for component " + closure.component_id +
                " meets DAL: " + (closure.meets_dal_requirements ? "YES" : "NO"));

    return StatusCode::OK;
}

StatusCode CoverageAnalysisEvidenceCollector::approveCoverageClosure(
    const std::string& closure_id,
    const std::string& approver,
    const std::string& comments) {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = closure_records_.find(closure_id);
    if (it == closure_records_.end()) {
        return StatusCode::ERROR_NOT_FOUND;
    }

    it->second.approved = true;
    it->second.approver = approver;
    it->second.approval_date = std::chrono::system_clock::now();
    it->second.approval_comments = comments;

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Approved coverage closure: " + closure_id + " by " + approver);

    return StatusCode::OK;
}

std::optional<CoverageClosureRecord> CoverageAnalysisEvidenceCollector::getCoverageClosure(
    const std::string& closure_id) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    auto it = closure_records_.find(closure_id);
    if (it != closure_records_.end()) {
        return it->second;
    }
    return std::nullopt;
}

bool CoverageAnalysisEvidenceCollector::isCoverageClosureAchieved(
    const std::string& component_id,
    HardwareDAL dal) const {

    std::lock_guard<std::mutex> lock(data_mutex_);

    for (const auto& [id, closure] : closure_records_) {
        if (closure.component_id == component_id &&
            closure.dal_level == dal &&
            closure.approved &&
            closure.meets_dal_requirements) {
            return true;
        }
    }

    return false;
}

EvidenceFileRecord CoverageAnalysisEvidenceCollector::collectCoverageReportEvidence(
    const std::string& run_id,
    const std::string& report_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Collect coverage report as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            report_path,
            DO254EvidenceCategory::COVERAGE_ANALYSIS,
            "Coverage Analysis Report: " + run_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-03");
        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-DEL-02");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = report_path;
        record.original_filename = fs::path(report_path).filename().string();
        record.file_hash = calculateFileHash(report_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "Coverage Analysis Report: " + run_id;
        record.category = DO254EvidenceCategory::COVERAGE_ANALYSIS;
        record.linked_requirements.push_back("CR-HW-03");
        record.linked_requirements.push_back("CR-DEL-02");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = analysis_runs_.find(run_id);
        if (it != analysis_runs_.end()) {
            it->second.coverage_report_path = report_path;
            it->second.evidence_file_ids.push_back(record.file_id);
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected coverage report evidence: " + record.file_id);

    return record;
}

EvidenceFileRecord CoverageAnalysisEvidenceCollector::collectCoverageDatabaseEvidence(
    const std::string& run_id,
    const std::string& db_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Collect coverage database as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            db_path,
            DO254EvidenceCategory::COVERAGE_ANALYSIS,
            "Coverage Database: " + run_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-DEL-02");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = db_path;
        record.original_filename = fs::path(db_path).filename().string();
        record.file_hash = calculateFileHash(db_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "Coverage Database: " + run_id;
        record.category = DO254EvidenceCategory::COVERAGE_ANALYSIS;
        record.linked_requirements.push_back("CR-DEL-02");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);

        auto it = analysis_runs_.find(run_id);
        if (it != analysis_runs_.end()) {
            it->second.evidence_file_ids.push_back(record.file_id);
        }
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected coverage database evidence: " + record.file_id);

    return record;
}

EvidenceFileRecord CoverageAnalysisEvidenceCollector::collectGapJustificationEvidence(
    const std::string& gap_id,
    const std::string& justification_path,
    const std::string& collected_by) {

    AP_REQUIREMENT_TRACE("CR-HW-03", "Collect gap justification as evidence");

    EvidenceFileRecord record;

    if (evidence_aggregator_) {
        record = evidence_aggregator_->collectEvidenceFile(
            justification_path,
            DO254EvidenceCategory::COVERAGE_ANALYSIS,
            "Coverage Gap Justification: " + gap_id,
            collected_by);

        evidence_aggregator_->linkEvidenceToRequirement(record.file_id, "CR-HW-03");
    } else {
        record.file_id = generateUniqueId("EVD");
        record.file_path = justification_path;
        record.original_filename = fs::path(justification_path).filename().string();
        record.file_hash = calculateFileHash(justification_path);
        record.collected_date = std::chrono::system_clock::now();
        record.collected_by = collected_by;
        record.status = EvidenceItemStatus::COLLECTED;
        record.description = "Coverage Gap Justification: " + gap_id;
        record.category = DO254EvidenceCategory::COVERAGE_ANALYSIS;
        record.linked_requirements.push_back("CR-HW-03");
    }

    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        collected_evidence_ids_.insert(record.file_id);
    }

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Collected gap justification evidence: " + record.file_id);

    return record;
}

CoverageAnalysisEvidenceSummary CoverageAnalysisEvidenceCollector::generateEvidenceSummary(
    const std::string& component_id) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Generate coverage analysis evidence summary");

    CoverageAnalysisEvidenceSummary summary;
    summary.component_id = component_id;
    summary.last_update = std::chrono::system_clock::now();

    std::lock_guard<std::mutex> lock(data_mutex_);

    int completed_runs = 0;
    std::chrono::system_clock::time_point latest_run;
    bool first = true;

    for (const auto& [id, run] : analysis_runs_) {
        summary.total_analysis_runs++;
        if (run.analysis_complete) {
            completed_runs++;
            if (first || run.run_date > latest_run) {
                latest_run = run.run_date;
                first = false;
            }
        }
    }
    summary.completed_analysis_runs = completed_runs;
    summary.last_analysis_date = latest_run;

    auto coverage = calculateAggregateCoverage(component_id);
    if (!coverage.empty()) {
        summary.current_statement_coverage = coverage["statement_coverage"];
        summary.current_branch_coverage = coverage["branch_coverage"];
        summary.current_toggle_coverage = coverage["toggle_coverage"];
        summary.current_functional_coverage = coverage["functional_coverage"];
    }

    for (const auto& [id, mod] : module_coverages_) {
        summary.dal_level = mod.dal_level;
        break;
    }

    summary.required_coverage_percent = getRequiredCoverageForDAL(
        summary.dal_level, CoverageMetricType::STATEMENT);

    int resolved = 0;
    int excluded = 0;
    for (const auto& [id, gap] : coverage_gaps_) {
        summary.total_gaps_identified++;
        if (gap.resolved) {
            if (gap.exclusion_approved) {
                excluded++;
            } else {
                resolved++;
            }
        }
    }
    summary.gaps_resolved = resolved;
    summary.gaps_excluded = excluded;
    summary.gaps_pending = summary.total_gaps_identified - resolved - excluded;

    for (const auto& [id, closure] : closure_records_) {
        if (closure.component_id == component_id && closure.approved) {
            summary.closure_achieved = true;
            summary.closure_record_id = id;
            break;
        }
    }

    summary.total_evidence_files = static_cast<int>(collected_evidence_ids_.size());

    summary.meets_dal_requirements =
        summary.current_statement_coverage >= summary.required_coverage_percent;

    auto gaps = validateDALCompliance(component_id, summary.dal_level);
    summary.compliance_gaps = gaps;

    summary.phase_complete = summary.closure_achieved &&
                             summary.meets_dal_requirements &&
                             summary.gaps_pending == 0;

    return summary;
}

StatusCode CoverageAnalysisEvidenceCollector::generateStructuralCoverageReport(
    const std::string& component_id,
    const std::string& output_path) {

    AP_REQUIREMENT_TRACE("CR-DEL-02", "Generate structural coverage analysis report");

    std::string content = generateStructuralCoverageReportContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode CoverageAnalysisEvidenceCollector::generateHTMLReport(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateHTMLReportContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode CoverageAnalysisEvidenceCollector::generateJSONSummary(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateJSONContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode CoverageAnalysisEvidenceCollector::generateGapAnalysisReport(
    const std::string& component_id,
    const std::string& output_path) {

    std::string content = generateGapAnalysisReportContent(component_id);
    return writeToFile(content, output_path);
}

StatusCode CoverageAnalysisEvidenceCollector::exportCoverageAnalysisEvidence(
    const std::string& component_id,
    const std::string& output_directory) {

    createDirectory(output_directory);
    createDirectory(output_directory + "/reports");
    createDirectory(output_directory + "/gaps");

    generateHTMLReport(component_id, output_directory + "/reports/coverage_analysis_report.html");
    generateJSONSummary(component_id, output_directory + "/reports/coverage_analysis_summary.json");
    generateStructuralCoverageReport(component_id, output_directory + "/reports/structural_coverage_report.html");
    generateGapAnalysisReport(component_id, output_directory + "/gaps/gap_analysis_report.html");

    std::ofstream manifest(output_directory + "/MANIFEST.txt");
    manifest << "DO-254 Coverage Analysis Evidence Package\n";
    manifest << "=========================================\n\n";
    manifest << "Component ID: " << component_id << "\n";
    manifest << "Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "\n\n";
    manifest << "Contents:\n";
    manifest << "  Coverage Analysis Reports\n";
    manifest << "  Structural Coverage Analysis Report (CR-DEL-02)\n";
    manifest << "  Gap Analysis Reports\n";
    manifest << "  Coverage Closure Evidence\n";
    manifest.close();

    AP_LOG_INFO(Subsystem::SENSOR_FUSION,
                "Exported coverage analysis evidence to: " + output_directory);

    return StatusCode::OK;
}

std::vector<std::string> CoverageAnalysisEvidenceCollector::validateDALCompliance(
    const std::string& component_id,
    HardwareDAL dal) const {

    std::vector<std::string> gaps;

    auto coverage = calculateAggregateCoverage(component_id);
    if (coverage.empty()) {
        gaps.push_back("No coverage data available");
        return gaps;
    }

    double required_statement = getRequiredCoverageForDAL(dal, CoverageMetricType::STATEMENT);
    double required_branch = getRequiredCoverageForDAL(dal, CoverageMetricType::BRANCH);
    double required_toggle = getRequiredCoverageForDAL(dal, CoverageMetricType::TOGGLE);

    if (coverage["statement_coverage"] < required_statement) {
        gaps.push_back("Statement coverage " + std::to_string(static_cast<int>(coverage["statement_coverage"])) +
                      "% below required " + std::to_string(static_cast<int>(required_statement)) + "%");
    }

    if (coverage["branch_coverage"] < required_branch) {
        gaps.push_back("Branch coverage " + std::to_string(static_cast<int>(coverage["branch_coverage"])) +
                      "% below required " + std::to_string(static_cast<int>(required_branch)) + "%");
    }

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (coverage["toggle_coverage"] < required_toggle) {
            gaps.push_back("Toggle coverage " + std::to_string(static_cast<int>(coverage["toggle_coverage"])) +
                          "% below required " + std::to_string(static_cast<int>(required_toggle)) + "%");
        }
    }

    auto unresolved = getUnresolvedGaps(component_id);
    if (!unresolved.empty()) {
        gaps.push_back(std::to_string(unresolved.size()) + " unresolved coverage gaps");
    }

    if (config_.require_gap_justification) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (const auto& [id, gap] : coverage_gaps_) {
            if (gap.exclusion_approved && gap.exclusion_justification.empty()) {
                gaps.push_back("Gap " + id + " excluded without justification");
            }
        }
    }

    bool closure_found = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (const auto& [id, closure] : closure_records_) {
            if (closure.component_id == component_id && closure.approved) {
                closure_found = true;
                break;
            }
        }
    }
    if (!closure_found) {
        gaps.push_back("No approved coverage closure record");
    }

    return gaps;
}

double CoverageAnalysisEvidenceCollector::getRequiredCoverageForDAL(
    HardwareDAL dal,
    CoverageMetricType metric_type) const {

    switch (dal) {
        case HardwareDAL::LEVEL_A:
            switch (metric_type) {
                case CoverageMetricType::STATEMENT: return config_.dal_a_statement_coverage;
                case CoverageMetricType::BRANCH: return config_.dal_a_branch_coverage;
                case CoverageMetricType::TOGGLE: return config_.dal_a_toggle_coverage;
                default: return 100.0;
            }
        case HardwareDAL::LEVEL_B:
            switch (metric_type) {
                case CoverageMetricType::STATEMENT: return config_.dal_b_statement_coverage;
                case CoverageMetricType::BRANCH: return config_.dal_b_branch_coverage;
                case CoverageMetricType::TOGGLE: return config_.dal_b_toggle_coverage;
                default: return 95.0;
            }
        case HardwareDAL::LEVEL_C:
            switch (metric_type) {
                case CoverageMetricType::STATEMENT: return config_.dal_c_statement_coverage;
                default: return 80.0;
            }
        default:
            return 0.0;
    }
}

bool CoverageAnalysisEvidenceCollector::isCoveragePhaseComplete(
    const std::string& component_id) {

    auto summary = generateEvidenceSummary(component_id);
    return summary.phase_complete;
}

double CoverageAnalysisEvidenceCollector::getPhaseCompletionPercent(
    const std::string& component_id) const {

    double total_items = 5.0;
    double completed = 0.0;

    std::lock_guard<std::mutex> lock(data_mutex_);

    bool has_completed_run = false;
    for (const auto& [id, run] : analysis_runs_) {
        if (run.analysis_complete) {
            has_completed_run = true;
            break;
        }
    }
    if (has_completed_run) {
        completed += 1.0;
    }

    if (!module_coverages_.empty()) {
        completed += 1.0;
    }

    int unresolved = 0;
    for (const auto& [id, gap] : coverage_gaps_) {
        if (!gap.resolved) {
            unresolved++;
        }
    }
    if (unresolved == 0 && !coverage_gaps_.empty()) {
        completed += 1.0;
    } else if (coverage_gaps_.empty()) {
        completed += 1.0;
    }

    bool has_closure = false;
    for (const auto& [id, closure] : closure_records_) {
        if (closure.approved) {
            has_closure = true;
            break;
        }
    }
    if (has_closure) {
        completed += 1.0;
    }

    if (!collected_evidence_ids_.empty()) {
        completed += 1.0;
    }

    return (completed / total_items) * 100.0;
}

std::map<std::string, double> CoverageAnalysisEvidenceCollector::getCoverageStatistics(
    const std::string& component_id) const {

    std::map<std::string, double> stats;

    stats = calculateAggregateCoverage(component_id);

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_analysis_runs"] = static_cast<double>(analysis_runs_.size());
    stats["total_modules_analyzed"] = static_cast<double>(module_coverages_.size());
    stats["total_gaps_identified"] = static_cast<double>(coverage_gaps_.size());

    int resolved = 0;
    for (const auto& [id, gap] : coverage_gaps_) {
        if (gap.resolved) {
            resolved++;
        }
    }
    stats["gaps_resolved"] = static_cast<double>(resolved);
    stats["gaps_pending"] = static_cast<double>(coverage_gaps_.size() - resolved);

    return stats;
}

std::map<std::string, double> CoverageAnalysisEvidenceCollector::getOverallStatistics() const {
    std::map<std::string, double> stats;

    std::lock_guard<std::mutex> lock(data_mutex_);

    stats["total_analysis_runs"] = static_cast<double>(analysis_runs_.size());
    stats["total_modules_analyzed"] = static_cast<double>(module_coverages_.size());
    stats["total_gaps_identified"] = static_cast<double>(coverage_gaps_.size());
    stats["total_closure_records"] = static_cast<double>(closure_records_.size());
    stats["total_evidence_files"] = static_cast<double>(collected_evidence_ids_.size());

    return stats;
}

std::string CoverageAnalysisEvidenceCollector::generateUniqueId(const std::string& prefix) const {
    static std::random_device rd;
    static std::mt19937 gen(rd());
    static std::uniform_int_distribution<> dis(10000, 99999);

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);

    std::stringstream ss;
    ss << prefix << "_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S")
       << "_" << dis(gen);
    return ss.str();
}

std::string CoverageAnalysisEvidenceCollector::formatTimestamp(
    std::chrono::system_clock::time_point tp) const {

    auto time_t = std::chrono::system_clock::to_time_t(tp);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%dT%H:%M:%S");
    return ss.str();
}

std::string CoverageAnalysisEvidenceCollector::calculateFileHash(
    const std::string& file_path) const {

    std::ifstream file(file_path, std::ios::binary);
    if (!file.is_open()) {
        return "";
    }

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_CTX sha256;
    SHA256_Init(&sha256);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }
    if (file.gcount() > 0) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }

    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(hash[i]);
    }

    return ss.str();
}

std::string CoverageAnalysisEvidenceCollector::dalToString(HardwareDAL dal) const {
    switch (dal) {
        case HardwareDAL::LEVEL_A: return "A";
        case HardwareDAL::LEVEL_B: return "B";
        case HardwareDAL::LEVEL_C: return "C";
        case HardwareDAL::LEVEL_D: return "D";
        case HardwareDAL::LEVEL_E: return "E";
        default: return "?";
    }
}

std::string CoverageAnalysisEvidenceCollector::metricTypeToString(CoverageMetricType type) const {
    switch (type) {
        case CoverageMetricType::STATEMENT: return "STATEMENT";
        case CoverageMetricType::BRANCH: return "BRANCH";
        case CoverageMetricType::CONDITION: return "CONDITION";
        case CoverageMetricType::MCDC: return "MCDC";
        case CoverageMetricType::TOGGLE: return "TOGGLE";
        case CoverageMetricType::FSM_STATE: return "FSM_STATE";
        case CoverageMetricType::FSM_TRANSITION: return "FSM_TRANSITION";
        case CoverageMetricType::FUNCTIONAL: return "FUNCTIONAL";
        case CoverageMetricType::ASSERTION: return "ASSERTION";
        case CoverageMetricType::REQUIREMENTS: return "REQUIREMENTS";
        default: return "UNKNOWN";
    }
}

std::string CoverageAnalysisEvidenceCollector::coverageStatusToString(CoverageStatus status) const {
    switch (status) {
        case CoverageStatus::FULLY_COVERED: return "FULLY_COVERED";
        case CoverageStatus::PARTIALLY_COVERED: return "PARTIALLY_COVERED";
        case CoverageStatus::NOT_COVERED: return "NOT_COVERED";
        case CoverageStatus::EXCLUDED: return "EXCLUDED";
        case CoverageStatus::WAIVED: return "WAIVED";
        case CoverageStatus::IN_PROGRESS: return "IN_PROGRESS";
        default: return "UNKNOWN";
    }
}

std::string CoverageAnalysisEvidenceCollector::toolTypeToString(CoverageToolType type) const {
    switch (type) {
        case CoverageToolType::MODELSIM: return "ModelSim";
        case CoverageToolType::QUESTA: return "Questa";
        case CoverageToolType::VCS: return "VCS";
        case CoverageToolType::XCELIUM: return "Xcelium";
        case CoverageToolType::VIVADO: return "Vivado";
        case CoverageToolType::ACTIVE_HDL: return "Active-HDL";
        case CoverageToolType::RIVIERA_PRO: return "Riviera-PRO";
        case CoverageToolType::CUSTOM: return "Custom";
        default: return "Unknown";
    }
}

std::string CoverageAnalysisEvidenceCollector::generateHTMLReportContent(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>DO-254 Coverage Analysis Evidence Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; text-align: center; }\n";
    html << ".section { margin: 20px 0; padding: 15px; background-color: #ecf0f1; border-radius: 5px; }\n";
    html << ".pass { color: #27ae60; font-weight: bold; }\n";
    html << ".fail { color: #e74c3c; font-weight: bold; }\n";
    html << ".warning { color: #f39c12; font-weight: bold; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".metric { display: inline-block; margin: 10px; padding: 15px; background-color: #f8f9fa; border-radius: 5px; text-align: center; min-width: 120px; }\n";
    html << ".metric-value { font-size: 24px; font-weight: bold; }\n";
    html << ".progress-bar { width: 100%; background-color: #e0e0e0; border-radius: 5px; }\n";
    html << ".progress { height: 20px; border-radius: 5px; }\n";
    html << ".progress-good { background-color: #27ae60; }\n";
    html << ".progress-warning { background-color: #f39c12; }\n";
    html << ".progress-bad { background-color: #e74c3c; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>DO-254 Coverage Analysis Evidence Report</h1>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Coverage Statistics</h2>\n";
    auto stats = getCoverageStatistics(component_id);
    for (const auto& [name, value] : stats) {
        html << "<div class=\"metric\"><div class=\"metric-value\">"
             << std::fixed << std::setprecision(1) << value;
        if (name.find("coverage") != std::string::npos) {
            html << "%";
        }
        html << "</div>" << name << "</div>\n";
    }
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Module Coverage Summary</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Module</th><th>Statement</th><th>Branch</th><th>Toggle</th><th>FSM</th><th>DAL</th><th>Meets DAL</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, mod] : module_coverages_) {
        html << "<tr>\n";
        html << "<td>" << mod.module_name << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.statement_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.branch_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.toggle_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.fsm_state_coverage << "%</td>\n";
        html << "<td>" << dalToString(mod.dal_level) << "</td>\n";
        html << "<td class=\"" << (mod.meets_dal_requirements ? "pass" : "fail") << "\">"
             << (mod.meets_dal_requirements ? "YES" : "NO") << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Coverage Gaps</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Gap ID</th><th>Module</th><th>Type</th><th>Description</th><th>Resolved</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, gap] : coverage_gaps_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << gap.module_id << "</td>\n";
        html << "<td>" << metricTypeToString(gap.metric_type) << "</td>\n";
        html << "<td>" << gap.description << "</td>\n";
        html << "<td class=\"" << (gap.resolved ? "pass" : "fail") << "\">"
             << (gap.resolved ? "YES" : "NO") << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Analysis Runs</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Run ID</th><th>Tool</th><th>Date</th><th>Statement %</th><th>Branch %</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, run] : analysis_runs_) {
        html << "<tr>\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << run.tool_name << "</td>\n";
        html << "<td>" << formatTimestamp(run.run_date) << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << run.overall_statement_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << run.overall_branch_coverage << "%</td>\n";
        html << "<td>" << run.run_status << "</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>Generated by DO-254 Coverage Analysis Evidence Collector</p>\n";
    html << "<p>Requirements: CR-HW-03, CR-DEL-02</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string CoverageAnalysisEvidenceCollector::generateJSONContent(
    const std::string& component_id) const {

    std::stringstream json;
    json << "{\n";
    json << "  \"component_id\": \"" << component_id << "\",\n";
    json << "  \"generation_date\": \"" << formatTimestamp(std::chrono::system_clock::now()) << "\",\n";

    auto stats = getCoverageStatistics(component_id);
    json << "  \"coverage_statistics\": {\n";
    bool first = true;
    for (const auto& [name, value] : stats) {
        if (!first) json << ",\n";
        json << "    \"" << name << "\": " << std::fixed << std::setprecision(2) << value;
        first = false;
    }
    json << "\n  },\n";

    json << "  \"module_coverages\": [\n";
    first = true;
    for (const auto& [id, mod] : module_coverages_) {
        if (!first) json << ",\n";
        json << "    {\n";
        json << "      \"module_id\": \"" << id << "\",\n";
        json << "      \"module_name\": \"" << mod.module_name << "\",\n";
        json << "      \"statement_coverage\": " << std::fixed << std::setprecision(1) << mod.statement_coverage << ",\n";
        json << "      \"branch_coverage\": " << std::fixed << std::setprecision(1) << mod.branch_coverage << ",\n";
        json << "      \"toggle_coverage\": " << std::fixed << std::setprecision(1) << mod.toggle_coverage << ",\n";
        json << "      \"dal_level\": \"" << dalToString(mod.dal_level) << "\",\n";
        json << "      \"meets_dal_requirements\": " << (mod.meets_dal_requirements ? "true" : "false") << "\n";
        json << "    }";
        first = false;
    }
    json << "\n  ],\n";

    json << "  \"gap_summary\": {\n";
    int total = 0, resolved = 0;
    for (const auto& [id, gap] : coverage_gaps_) {
        total++;
        if (gap.resolved) resolved++;
    }
    json << "    \"total_gaps\": " << total << ",\n";
    json << "    \"resolved_gaps\": " << resolved << ",\n";
    json << "    \"pending_gaps\": " << (total - resolved) << "\n";
    json << "  }\n";

    json << "}\n";

    return json.str();
}

std::string CoverageAnalysisEvidenceCollector::generateStructuralCoverageReportContent(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Structural Coverage Analysis Report (CR-DEL-02)</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << ".section { margin: 20px 0; padding: 15px; background-color: #f9f9f9; border: 1px solid #ddd; }\n";
    html << ".pass { color: #27ae60; }\n";
    html << ".fail { color: #e74c3c; }\n";
    html << "table { width: 100%; border-collapse: collapse; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".compliance-box { padding: 20px; border-radius: 5px; margin: 10px 0; }\n";
    html << ".compliant { background-color: #d4edda; border: 1px solid #c3e6cb; }\n";
    html << ".non-compliant { background-color: #f8d7da; border: 1px solid #f5c6cb; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>Structural Coverage Analysis Report</h1>\n";
    html << "<h2>DO-254 Compliance Evidence for CR-DEL-02</h2>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "<p>Generated: " << formatTimestamp(std::chrono::system_clock::now()) << "</p>\n";
    html << "</div>\n";

    HardwareDAL dal = HardwareDAL::LEVEL_B;
    for (const auto& [id, mod] : module_coverages_) {
        dal = mod.dal_level;
        break;
    }

    auto gaps = validateDALCompliance(component_id, dal);
    bool compliant = gaps.empty();

    html << "<div class=\"compliance-box " << (compliant ? "compliant" : "non-compliant") << "\">\n";
    html << "<h2>DAL " << dalToString(dal) << " Compliance Status: "
         << (compliant ? "<span class=\"pass\">COMPLIANT</span>" : "<span class=\"fail\">NOT COMPLIANT</span>")
         << "</h2>\n";
    if (!compliant) {
        html << "<h3>Compliance Gaps:</h3>\n<ul>\n";
        for (const auto& gap : gaps) {
            html << "<li>" << gap << "</li>\n";
        }
        html << "</ul>\n";
    }
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Coverage Requirements for DAL " << dalToString(dal) << "</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Coverage Type</th><th>Required</th><th>Achieved</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";

    auto coverage = calculateAggregateCoverage(component_id);
    double req_statement = getRequiredCoverageForDAL(dal, CoverageMetricType::STATEMENT);
    double req_branch = getRequiredCoverageForDAL(dal, CoverageMetricType::BRANCH);
    double req_toggle = getRequiredCoverageForDAL(dal, CoverageMetricType::TOGGLE);

    double achieved_statement = coverage.count("statement_coverage") > 0 ? coverage["statement_coverage"] : 0.0;
    double achieved_branch = coverage.count("branch_coverage") > 0 ? coverage["branch_coverage"] : 0.0;
    double achieved_toggle = coverage.count("toggle_coverage") > 0 ? coverage["toggle_coverage"] : 0.0;

    html << "<tr>\n";
    html << "<td>Statement Coverage</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << req_statement << "%</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << achieved_statement << "%</td>\n";
    html << "<td class=\"" << (achieved_statement >= req_statement ? "pass" : "fail") << "\">"
         << (achieved_statement >= req_statement ? "PASS" : "FAIL") << "</td>\n";
    html << "</tr>\n";

    html << "<tr>\n";
    html << "<td>Branch Coverage</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << req_branch << "%</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << achieved_branch << "%</td>\n";
    html << "<td class=\"" << (achieved_branch >= req_branch ? "pass" : "fail") << "\">"
         << (achieved_branch >= req_branch ? "PASS" : "FAIL") << "</td>\n";
    html << "</tr>\n";

    html << "<tr>\n";
    html << "<td>Toggle Coverage</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << req_toggle << "%</td>\n";
    html << "<td>" << std::fixed << std::setprecision(1) << achieved_toggle << "%</td>\n";
    html << "<td class=\"" << (achieved_toggle >= req_toggle ? "pass" : "fail") << "\">"
         << (achieved_toggle >= req_toggle ? "PASS" : "FAIL") << "</td>\n";
    html << "</tr>\n";

    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<div class=\"section\">\n";
    html << "<h2>Module Level Coverage</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Module</th><th>Statement</th><th>Branch</th><th>Condition</th><th>Toggle</th><th>FSM State</th><th>FSM Trans</th></tr></thead>\n";
    html << "<tbody>\n";
    for (const auto& [id, mod] : module_coverages_) {
        html << "<tr>\n";
        html << "<td>" << mod.module_name << "</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.statement_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.branch_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.condition_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.toggle_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.fsm_state_coverage << "%</td>\n";
        html << "<td>" << std::fixed << std::setprecision(1) << mod.fsm_transition_coverage << "%</td>\n";
        html << "</tr>\n";
    }
    html << "</tbody></table>\n";
    html << "</div>\n";

    html << "<footer>\n";
    html << "<p>This report satisfies DO-254 CR-DEL-02: Structural Coverage Analysis Report</p>\n";
    html << "</footer>\n";

    html << "</body>\n</html>\n";

    return html.str();
}

std::string CoverageAnalysisEvidenceCollector::generateGapAnalysisReportContent(
    const std::string& component_id) const {

    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Coverage Gap Analysis Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << ".header { background-color: #2c3e50; color: white; padding: 20px; }\n";
    html << "table { width: 100%; border-collapse: collapse; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #f2f2f2; }\n";
    html << ".resolved { background-color: #d4edda; }\n";
    html << ".pending { background-color: #f8d7da; }\n";
    html << ".excluded { background-color: #fff3cd; }\n";
    html << "</style>\n</head>\n<body>\n";

    html << "<div class=\"header\">\n";
    html << "<h1>Coverage Gap Analysis Report</h1>\n";
    html << "<p>Component: " << component_id << "</p>\n";
    html << "</div>\n";

    int total = 0, resolved = 0, excluded = 0, pending = 0;
    for (const auto& [id, gap] : coverage_gaps_) {
        total++;
        if (gap.resolved) {
            if (gap.exclusion_approved) {
                excluded++;
            } else {
                resolved++;
            }
        } else {
            pending++;
        }
    }

    html << "<h2>Gap Summary</h2>\n";
    html << "<p>Total Gaps: " << total << " | Resolved: " << resolved
         << " | Excluded: " << excluded << " | Pending: " << pending << "</p>\n";

    html << "<h2>Gap Details</h2>\n";
    html << "<table>\n";
    html << "<thead><tr><th>Gap ID</th><th>Module</th><th>Type</th><th>Description</th><th>Category</th><th>Resolution</th><th>Status</th></tr></thead>\n";
    html << "<tbody>\n";

    for (const auto& [id, gap] : coverage_gaps_) {
        std::string row_class;
        std::string status;
        if (gap.resolved) {
            if (gap.exclusion_approved) {
                row_class = "excluded";
                status = "EXCLUDED";
            } else {
                row_class = "resolved";
                status = "RESOLVED";
            }
        } else {
            row_class = "pending";
            status = "PENDING";
        }

        html << "<tr class=\"" << row_class << "\">\n";
        html << "<td>" << id << "</td>\n";
        html << "<td>" << gap.module_id << "</td>\n";
        html << "<td>" << metricTypeToString(gap.metric_type) << "</td>\n";
        html << "<td>" << gap.description << "</td>\n";
        html << "<td>" << gap.gap_category << "</td>\n";
        html << "<td>" << (gap.resolved ? gap.resolution_type : "N/A") << "</td>\n";
        html << "<td>" << status << "</td>\n";
        html << "</tr>\n";
    }

    html << "</tbody></table>\n";
    html << "</body>\n</html>\n";

    return html.str();
}

bool CoverageAnalysisEvidenceCollector::validateModuleCoverageForDAL(
    const ModuleCoverageSummary& summary, HardwareDAL dal) const {

    double req_statement = getRequiredCoverageForDAL(dal, CoverageMetricType::STATEMENT);
    double req_branch = getRequiredCoverageForDAL(dal, CoverageMetricType::BRANCH);
    double req_toggle = getRequiredCoverageForDAL(dal, CoverageMetricType::TOGGLE);

    if (summary.statement_coverage < req_statement) return false;
    if (summary.branch_coverage < req_branch) return false;
    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (summary.toggle_coverage < req_toggle) return false;
    }

    return true;
}

bool CoverageAnalysisEvidenceCollector::validateGapJustification(
    const CoverageGapRecord& gap, HardwareDAL dal) const {

    if (!gap.exclusion_approved) return false;
    if (gap.exclusion_justification.empty()) return false;

    if (dal == HardwareDAL::LEVEL_A || dal == HardwareDAL::LEVEL_B) {
        if (gap.safety_impact_assessment.empty()) return false;
    }

    return true;
}

StatusCode CoverageAnalysisEvidenceCollector::createDirectory(const std::string& path) const {
    try {
        fs::create_directories(path);
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to create directory: " + path + " " + e.what());
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
}

StatusCode CoverageAnalysisEvidenceCollector::writeToFile(
    const std::string& content,
    const std::string& path) const {

    std::ofstream file(path);
    if (!file.is_open()) {
        AP_LOG_ERROR(Subsystem::SENSOR_FUSION,
                    "Failed to open file for writing: " + path);
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    file << content;
    file.close();

    return StatusCode::OK;
}

std::unique_ptr<CoverageAnalysisEvidenceCollector>
CoverageAnalysisEvidenceCollectorFactory::createDALACollector(const std::string& output_directory) {

    auto collector = std::make_unique<CoverageAnalysisEvidenceCollector>();

    CoverageAnalysisCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.dal_a_statement_coverage = 100.0;
    config.dal_a_branch_coverage = 100.0;
    config.dal_a_toggle_coverage = 100.0;
    config.dal_b_statement_coverage = 100.0;
    config.dal_b_branch_coverage = 100.0;
    config.dal_b_toggle_coverage = 95.0;
    config.dal_c_statement_coverage = 80.0;
    config.require_gap_justification = true;
    config.require_safety_impact_assessment = true;
    config.require_exclusion_approval = true;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_coverage_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<CoverageAnalysisEvidenceCollector>
CoverageAnalysisEvidenceCollectorFactory::createDALBCollector(const std::string& output_directory) {

    auto collector = std::make_unique<CoverageAnalysisEvidenceCollector>();

    CoverageAnalysisCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_B;
    config.enforce_dal_requirements = true;
    config.dal_a_statement_coverage = 100.0;
    config.dal_a_branch_coverage = 100.0;
    config.dal_a_toggle_coverage = 100.0;
    config.dal_b_statement_coverage = 100.0;
    config.dal_b_branch_coverage = 100.0;
    config.dal_b_toggle_coverage = 95.0;
    config.dal_c_statement_coverage = 80.0;
    config.require_gap_justification = true;
    config.require_safety_impact_assessment = false;
    config.require_exclusion_approval = true;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_coverage_matrix = true;

    collector->initialize(config);
    return collector;
}

std::unique_ptr<CoverageAnalysisEvidenceCollector>
CoverageAnalysisEvidenceCollectorFactory::createIntegratedCollector(
    const std::string& output_directory,
    std::shared_ptr<HardwareEvidenceAggregator> evidence_aggregator) {

    auto collector = std::make_unique<CoverageAnalysisEvidenceCollector>();

    CoverageAnalysisCollectorConfig config;
    config.output_directory = output_directory;
    config.minimum_dal = HardwareDAL::LEVEL_A;
    config.enforce_dal_requirements = true;
    config.dal_a_statement_coverage = 100.0;
    config.dal_a_branch_coverage = 100.0;
    config.dal_a_toggle_coverage = 100.0;
    config.dal_b_statement_coverage = 100.0;
    config.dal_b_branch_coverage = 100.0;
    config.dal_b_toggle_coverage = 95.0;
    config.dal_c_statement_coverage = 80.0;
    config.require_gap_justification = true;
    config.require_safety_impact_assessment = true;
    config.require_exclusion_approval = true;
    config.generate_html_reports = true;
    config.generate_json_summaries = true;
    config.generate_coverage_matrix = true;

    collector->initialize(config, evidence_aggregator);
    return collector;
}

} // namespace evidence
} // namespace hardware
} // namespace ap
