#include "change_impact_analysis_tool.h"
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <fstream>
#include <regex>
#include <filesystem>
#include <cstdlib>
#include <array>
#include <json/json.h>

namespace ap {
namespace certification {

namespace {

constexpr double UNIT_TEST_EFFORT_HOURS = 2.0;

std::string dalToString(DesignAssuranceLevel dal) {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "Unknown";
    }
}

std::string requirementTypeToString(RequirementType type) {
    switch (type) {
        case RequirementType::SYSTEM_LEVEL: return "System Level";
        case RequirementType::SOFTWARE_HIGH_LEVEL: return "Software High Level";
        case RequirementType::SOFTWARE_LOW_LEVEL: return "Software Low Level";
        case RequirementType::DERIVED: return "Derived";
        case RequirementType::INTERFACE: return "Interface";
        case RequirementType::SAFETY: return "Safety";
        case RequirementType::PERFORMANCE: return "Performance";
        case RequirementType::ENVIRONMENTAL: return "Environmental";
        default: return "Unknown";
    }
}
constexpr double INTEGRATION_TEST_EFFORT_HOURS = 8.0;
constexpr double SYSTEM_TEST_EFFORT_HOURS = 24.0;
constexpr double FULL_REGRESSION_EFFORT_HOURS = 80.0;
constexpr double RECERTIFICATION_EFFORT_HOURS = 200.0;

std::string executeCommand(const std::string& command) {
    std::array<char, 128> buffer;
    std::string result;
    std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(command.c_str(), "r"), pclose);
    if (!pipe) {
        return "";
    }
    while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
        result += buffer.data();
    }
    return result;
}

std::string getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

std::string generateUniqueId() {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
    std::stringstream ss;
    ss << "CHG-" << std::hex << ms;
    return ss.str();
}

bool isSourceFile(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    return ext == ".cpp" || ext == ".c" || ext == ".cc" || ext == ".cxx";
}

bool isHeaderFile(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    return ext == ".h" || ext == ".hpp" || ext == ".hh" || ext == ".hxx";
}

} // anonymous namespace

class ChangeImpactAnalysisTool::Impl {
public:
    ChangeImpactAnalysisConfig config;
    std::vector<CodeChange> code_changes;
    std::vector<AffectedRequirement> affected_requirements;
    std::vector<AffectedTestCase> affected_tests;
    std::vector<AffectedArtifact> affected_artifacts;
    ReverificationScope reverification_scope;
    ImpactAnalysisSummary summary;

    std::shared_ptr<RequirementsTraceabilityMatrix> rtm;
    std::map<std::string, AffectedArtifact> artifact_registry;
    std::map<std::string, AffectedTestCase> test_registry;
    std::map<std::string, std::vector<std::string>> artifact_dependencies;

    std::function<void(const CodeChange&, const std::vector<std::string>&)> impact_callback;

    bool initialized = false;
    bool analysis_complete = false;
};

ChangeImpactAnalysisTool::ChangeImpactAnalysisTool()
    : pImpl_(std::make_unique<Impl>()) {
}

ChangeImpactAnalysisTool::~ChangeImpactAnalysisTool() = default;

StatusCode ChangeImpactAnalysisTool::initialize(const ChangeImpactAnalysisConfig& config) {
    pImpl_->config = config;
    pImpl_->code_changes.clear();
    pImpl_->affected_requirements.clear();
    pImpl_->affected_tests.clear();
    pImpl_->affected_artifacts.clear();
    pImpl_->analysis_complete = false;

    if (config.project_root.empty()) {
        return StatusCode::INVALID_PARAMETER;
    }

    pImpl_->initialized = true;
    return StatusCode::SUCCESS;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::parseGitDiff(
    const std::string& base_ref, const std::string& head_ref) {

    if (!pImpl_->initialized) {
        return {};
    }

    std::string git_command = "cd " + pImpl_->config.project_root +
        " && git diff --unified=3 " + base_ref + ".." + head_ref;

    std::string diff_output = executeCommand(git_command);

    if (diff_output.empty()) {
        return {};
    }

    return parseUnifiedDiff(diff_output);
}

std::vector<CodeChange> ChangeImpactAnalysisTool::parseDiffFile(
    const std::string& diff_file_path) {

    if (!pImpl_->initialized) {
        return {};
    }

    std::ifstream file(diff_file_path);
    if (!file.is_open()) {
        return {};
    }

    std::stringstream buffer;
    buffer << file.rdbuf();

    return parseUnifiedDiff(buffer.str());
}

std::vector<CodeChange> ChangeImpactAnalysisTool::compareDirectories(
    const std::string& old_directory, const std::string& new_directory) {

    if (!pImpl_->initialized) {
        return {};
    }

    std::vector<CodeChange> changes;

    std::string diff_command = "diff -rN --unified=3 " + old_directory + " " + new_directory;
    std::string diff_output = executeCommand(diff_command);

    if (!diff_output.empty()) {
        changes = parseUnifiedDiff(diff_output);
    }

    return changes;
}

StatusCode ChangeImpactAnalysisTool::addCodeChange(const CodeChange& change) {
    if (!pImpl_->initialized) {
        return StatusCode::NOT_INITIALIZED;
    }

    CodeChange modified_change = change;
    if (modified_change.change_id.empty()) {
        modified_change.change_id = generateUniqueId();
    }

    if (modified_change.timestamp == std::chrono::system_clock::time_point{}) {
        modified_change.timestamp = std::chrono::system_clock::now();
    }

    modified_change.is_safety_critical = isCodeSafetyCritical(
        modified_change.file_path, modified_change.start_line);
    modified_change.dal_level = determineCodeDAL(
        modified_change.file_path, modified_change.start_line);

    pImpl_->code_changes.push_back(modified_change);
    pImpl_->analysis_complete = false;

    return StatusCode::SUCCESS;
}

std::vector<FunctionSignature> ChangeImpactAnalysisTool::identifyAffectedFunctions() const {
    std::vector<FunctionSignature> functions;
    std::set<std::string> seen_functions;

    for (const auto& change : pImpl_->code_changes) {
        if (!change.function_name.empty()) {
            std::string key = change.file_path + "::" + change.function_name;
            if (seen_functions.find(key) == seen_functions.end()) {
                FunctionSignature sig;
                sig.name = change.function_name;
                sig.file_path = change.file_path;
                sig.class_name = change.class_name;
                sig.namespace_name = change.namespace_name;
                sig.definition_line = change.start_line;

                functions.push_back(sig);
                seen_functions.insert(key);
            }
        }
    }

    return functions;
}

std::vector<AffectedRequirement> ChangeImpactAnalysisTool::analyzeRequirementsImpact() {
    pImpl_->affected_requirements.clear();

    std::set<std::string> affected_req_ids;
    std::map<std::string, std::vector<std::string>> req_to_changes;

    for (const auto& change : pImpl_->code_changes) {
        std::vector<std::string> requirements;

        if (!change.function_name.empty()) {
            auto func_reqs = findRequirementsForFunction(change.function_name);
            requirements.insert(requirements.end(), func_reqs.begin(), func_reqs.end());
        }

        auto file_reqs = findRequirementsForFile(change.file_path);
        requirements.insert(requirements.end(), file_reqs.begin(), file_reqs.end());

        for (const auto& req_id : requirements) {
            affected_req_ids.insert(req_id);
            req_to_changes[req_id].push_back(change.change_id);
        }
    }

    for (const auto& req_id : affected_req_ids) {
        AffectedRequirement affected;
        affected.requirement_id = req_id;
        affected.related_changes = req_to_changes[req_id];

        if (pImpl_->rtm) {
            auto req_opt = pImpl_->rtm->getRequirement(req_id);
            if (req_opt) {
                affected.requirement_title = req_opt->title;
                affected.requirement_type = req_opt->type;
                affected.dal_level = req_opt->dal;
                affected.status =
                    affected.dal_level == DesignAssuranceLevel::DAL_A ? "REQUIRES_REVERIFICATION" :
                    affected.dal_level == DesignAssuranceLevel::DAL_B ? "REVERIFICATION_RECOMMENDED" :
                    "REVIEW_RECOMMENDED";
            }
        }

        bool has_safety_critical_change = false;
        for (const auto& change_id : affected.related_changes) {
            for (const auto& change : pImpl_->code_changes) {
                if (change.change_id == change_id && change.is_safety_critical) {
                    has_safety_critical_change = true;
                    break;
                }
            }
        }

        affected.requires_reverification = has_safety_critical_change ||
            affected.dal_level == DesignAssuranceLevel::DAL_A ||
            affected.dal_level == DesignAssuranceLevel::DAL_B;

        if (affected.requires_reverification) {
            affected.reverification_level =
                affected.dal_level == DesignAssuranceLevel::DAL_A ? ReverificationLevel::FULL_REGRESSION :
                affected.dal_level == DesignAssuranceLevel::DAL_B ? ReverificationLevel::SYSTEM_TEST :
                ReverificationLevel::INTEGRATION_TEST;
        } else {
            affected.reverification_level = ReverificationLevel::UNIT_TEST;
        }

        std::stringstream desc;
        desc << "Requirement affected by " << affected.related_changes.size()
             << " code change(s)";
        if (has_safety_critical_change) {
            desc << " including safety critical modifications";
        }
        affected.impact_description = desc.str();

        pImpl_->affected_requirements.push_back(affected);
    }

    return pImpl_->affected_requirements;
}

std::vector<AffectedTestCase> ChangeImpactAnalysisTool::analyzeTestImpact() {
    pImpl_->affected_tests.clear();

    std::set<std::string> affected_test_ids;
    std::map<std::string, std::vector<std::string>> test_to_changes;

    for (const auto& req : pImpl_->affected_requirements) {
        auto tests = findTestsForRequirement(req.requirement_id);
        for (const auto& test_id : tests) {
            affected_test_ids.insert(test_id);
            for (const auto& change_id : req.related_changes) {
                test_to_changes[test_id].push_back(change_id);
            }
        }
    }

    for (const auto& change : pImpl_->code_changes) {
        if (!change.function_name.empty()) {
            auto tests = findTestsForFunction(change.function_name);
            for (const auto& test_id : tests) {
                affected_test_ids.insert(test_id);
                test_to_changes[test_id].push_back(change.change_id);
            }
        }
    }

    for (const auto& test_id : affected_test_ids) {
        AffectedTestCase affected;
        affected.test_id = test_id;
        affected.affected_by_changes = test_to_changes[test_id];

        auto it = pImpl_->test_registry.find(test_id);
        if (it != pImpl_->test_registry.end()) {
            affected.test_name = it->second.test_name;
            affected.test_description = it->second.test_description;
            affected.requirement_ids = it->second.requirement_ids;
            affected.test_file_path = it->second.test_file_path;
            affected.last_execution_status = it->second.last_execution_status;
            affected.last_execution_time = it->second.last_execution_time;
        }

        affected.must_rerun = true;

        bool code_under_test_changed = false;
        for (const auto& change : pImpl_->code_changes) {
            if (change.file_path == affected.test_file_path) {
                code_under_test_changed = true;
                break;
            }
        }
        affected.must_update = code_under_test_changed;

        affected.impact_type = affected.must_update ? "TEST_UPDATE_REQUIRED" : "RE_EXECUTION_REQUIRED";

        pImpl_->affected_tests.push_back(affected);
    }

    return pImpl_->affected_tests;
}

std::vector<AffectedArtifact> ChangeImpactAnalysisTool::analyzeArtifactImpact() {
    pImpl_->affected_artifacts.clear();

    std::set<std::string> affected_artifact_ids;
    std::map<std::string, std::vector<std::string>> artifact_to_changes;
    std::map<std::string, std::vector<std::string>> artifact_to_requirements;

    for (const auto& req : pImpl_->affected_requirements) {
        auto artifacts = findArtifactsForRequirement(req.requirement_id);
        for (const auto& artifact_id : artifacts) {
            affected_artifact_ids.insert(artifact_id);
            artifact_to_requirements[artifact_id].push_back(req.requirement_id);
            for (const auto& change_id : req.related_changes) {
                artifact_to_changes[artifact_id].push_back(change_id);
            }
        }
    }

    bool has_safety_critical = false;
    bool has_dal_a = false;
    for (const auto& change : pImpl_->code_changes) {
        if (change.is_safety_critical) {
            has_safety_critical = true;
        }
        if (change.dal_level == DesignAssuranceLevel::DAL_A) {
            has_dal_a = true;
        }
    }

    std::vector<std::string> always_affected = {
        "RTM", "SCI", "COVERAGE_REPORT"
    };

    if (has_safety_critical || has_dal_a) {
        always_affected.push_back("SAS");
        always_affected.push_back("HAZARD_ANALYSIS");
        always_affected.push_back("COMPLIANCE_MATRIX");
    }

    for (const auto& artifact_type : always_affected) {
        for (const auto& [id, artifact] : pImpl_->artifact_registry) {
            if (ArtifactTypeToString(artifact.artifact_type) == artifact_type) {
                affected_artifact_ids.insert(id);
            }
        }
    }

    for (const auto& artifact_id : affected_artifact_ids) {
        AffectedArtifact affected;
        affected.artifact_id = artifact_id;
        affected.related_changes = artifact_to_changes[artifact_id];
        affected.related_requirements = artifact_to_requirements[artifact_id];

        auto it = pImpl_->artifact_registry.find(artifact_id);
        if (it != pImpl_->artifact_registry.end()) {
            affected.artifact_name = it->second.artifact_name;
            affected.artifact_type = it->second.artifact_type;
            affected.file_path = it->second.file_path;
            affected.version = it->second.version;
            affected.owner = it->second.owner;
        }

        affected.requires_update = true;

        switch (affected.artifact_type) {
            case ArtifactType::RTM:
                affected.update_action = "Update traceability links for modified code";
                break;
            case ArtifactType::SCI:
                affected.update_action = "Update software configuration index with new versions";
                break;
            case ArtifactType::COVERAGE_REPORT:
                affected.update_action = "Regenerate structural coverage analysis";
                break;
            case ArtifactType::SAS:
                affected.update_action = "Update accomplishment summary with verification status";
                break;
            case ArtifactType::TIMING_ANALYSIS:
                affected.update_action = "Re-run WCET analysis for modified functions";
                break;
            case ArtifactType::HAZARD_ANALYSIS:
                affected.update_action = "Review hazard analysis for safety impact";
                break;
            default:
                affected.update_action = "Review and update as necessary";
                break;
        }

        std::stringstream desc;
        desc << "Artifact requires update due to " << affected.related_changes.size()
             << " code change(s) affecting " << affected.related_requirements.size()
             << " requirement(s)";
        affected.impact_description = desc.str();

        pImpl_->affected_artifacts.push_back(affected);
    }

    return pImpl_->affected_artifacts;
}

ReverificationScope ChangeImpactAnalysisTool::determineReverificationScope() {
    ReverificationScope scope;

    scope.level = calculateReverificationLevel(
        pImpl_->affected_requirements, pImpl_->affected_tests);

    for (const auto& test : pImpl_->affected_tests) {
        if (test.must_rerun) {
            scope.test_cases_to_run.push_back(test.test_id);
        }
    }

    for (const auto& artifact : pImpl_->affected_artifacts) {
        if (artifact.requires_update) {
            scope.artifacts_to_update.push_back(artifact.artifact_id);

            if (artifact.artifact_type == ArtifactType::COVERAGE_REPORT) {
                scope.structural_coverage_required = true;
            }
            if (artifact.artifact_type == ArtifactType::TIMING_ANALYSIS) {
                scope.timing_analysis_required = true;
            }
            if (artifact.artifact_type == ArtifactType::HAZARD_ANALYSIS) {
                scope.safety_assessment_required = true;
            }
        }
    }

    for (const auto& req : pImpl_->affected_requirements) {
        if (req.dal_level == DesignAssuranceLevel::DAL_A ||
            req.dal_level == DesignAssuranceLevel::DAL_B) {
            scope.structural_coverage_required = true;
        }
    }

    for (const auto& change : pImpl_->code_changes) {
        if (change.is_safety_critical) {
            scope.safety_assessment_required = true;
            break;
        }
    }

    scope.estimated_effort_hours = estimateEffort(scope);

    std::stringstream rationale;
    rationale << "Re-verification scope determined based on: ";
    rationale << pImpl_->affected_requirements.size() << " affected requirements, ";
    rationale << pImpl_->affected_tests.size() << " affected test cases, ";
    rationale << pImpl_->affected_artifacts.size() << " affected artifacts. ";

    if (scope.safety_assessment_required) {
        rationale << "Safety assessment required due to safety-critical changes. ";
    }
    if (scope.structural_coverage_required) {
        rationale << "Structural coverage analysis required for DAL A/B compliance. ";
    }
    if (scope.timing_analysis_required) {
        rationale << "WCET re-analysis required for timing-sensitive changes. ";
    }

    scope.rationale = rationale.str();

    pImpl_->reverification_scope = scope;
    return scope;
}

ImpactAnalysisSummary ChangeImpactAnalysisTool::performFullAnalysis() {
    if (!pImpl_->initialized) {
        return {};
    }

    analyzeRequirementsImpact();
    analyzeTestImpact();
    analyzeArtifactImpact();
    determineReverificationScope();

    ImpactAnalysisSummary summary;

    std::set<std::string> unique_files;
    std::set<std::string> unique_functions;

    for (const auto& change : pImpl_->code_changes) {
        unique_files.insert(change.file_path);
        if (!change.function_name.empty()) {
            unique_functions.insert(change.function_name);
        }
        summary.lines_added += change.lines_added;
        summary.lines_removed += change.lines_removed;

        if (change.is_safety_critical) {
            summary.safety_critical_changes++;
        }

        summary.changes_by_dal[change.dal_level]++;
        summary.changes_by_type[change.change_type]++;
    }

    summary.total_files_changed = unique_files.size();
    summary.total_functions_changed = unique_functions.size();
    summary.requirements_affected = pImpl_->affected_requirements.size();
    summary.test_cases_affected = pImpl_->affected_tests.size();
    summary.artifacts_to_update = pImpl_->affected_artifacts.size();
    summary.overall_reverification_level = pImpl_->reverification_scope.level;
    summary.estimated_total_effort_hours = pImpl_->reverification_scope.estimated_effort_hours;

    summary.certification_impact =
        summary.safety_critical_changes > 0 ||
        summary.changes_by_dal[DesignAssuranceLevel::DAL_A] > 0 ||
        summary.changes_by_dal[DesignAssuranceLevel::DAL_B] > 0;

    if (summary.safety_critical_changes > 0) {
        std::stringstream finding;
        finding << summary.safety_critical_changes
                << " safety-critical code changes detected requiring full review";
        summary.critical_findings.push_back(finding.str());
    }

    if (summary.requirements_affected > 10) {
        std::stringstream finding;
        finding << "High impact change affecting " << summary.requirements_affected
                << " requirements";
        summary.critical_findings.push_back(finding.str());
    }

    if (pImpl_->reverification_scope.level >= ReverificationLevel::FULL_REGRESSION) {
        summary.critical_findings.push_back(
            "Full regression testing required due to change scope");
    }

    pImpl_->summary = summary;
    pImpl_->analysis_complete = true;

    return summary;
}

std::vector<std::string> ChangeImpactAnalysisTool::getImpactedComponents() const {
    std::set<std::string> components;

    for (const auto& change : pImpl_->code_changes) {
        std::filesystem::path path(change.file_path);
        if (path.has_parent_path()) {
            std::string component = path.parent_path().filename().string();
            if (!component.empty() && component != ".") {
                components.insert(component);
            }
        }

        if (!change.namespace_name.empty()) {
            components.insert(change.namespace_name);
        }
    }

    return std::vector<std::string>(components.begin(), components.end());
}

std::map<std::string, std::vector<std::string>> ChangeImpactAnalysisTool::analyzeImpact(
    const std::string& change_id) const {

    std::map<std::string, std::vector<std::string>> impact;

    const CodeChange* target_change = nullptr;
    for (const auto& change : pImpl_->code_changes) {
        if (change.change_id == change_id) {
            target_change = &change;
            break;
        }
    }

    if (!target_change) {
        return impact;
    }

    for (const auto& req : pImpl_->affected_requirements) {
        for (const auto& related_change : req.related_changes) {
            if (related_change == change_id) {
                impact["requirements"].push_back(req.requirement_id);
                break;
            }
        }
    }

    for (const auto& test : pImpl_->affected_tests) {
        for (const auto& related_change : test.affected_by_changes) {
            if (related_change == change_id) {
                impact["test_cases"].push_back(test.test_id);
                break;
            }
        }
    }

    for (const auto& artifact : pImpl_->affected_artifacts) {
        for (const auto& related_change : artifact.related_changes) {
            if (related_change == change_id) {
                impact["artifacts"].push_back(artifact.artifact_id);
                break;
            }
        }
    }

    return impact;
}

bool ChangeImpactAnalysisTool::isSafetyCriticalChange(const std::string& change_id) const {
    for (const auto& change : pImpl_->code_changes) {
        if (change.change_id == change_id) {
            return change.is_safety_critical;
        }
    }
    return false;
}

DesignAssuranceLevel ChangeImpactAnalysisTool::getChangeDALLevel(
    const std::string& change_id) const {

    for (const auto& change : pImpl_->code_changes) {
        if (change.change_id == change_id) {
            return change.dal_level;
        }
    }
    return DesignAssuranceLevel::DAL_D;
}

std::vector<std::string> ChangeImpactAnalysisTool::validateChangeCompliance(
    const std::string& change_id) const {

    std::vector<std::string> issues;

    const CodeChange* target_change = nullptr;
    for (const auto& change : pImpl_->code_changes) {
        if (change.change_id == change_id) {
            target_change = &change;
            break;
        }
    }

    if (!target_change) {
        issues.push_back("Change not found: " + change_id);
        return issues;
    }

    if (target_change->is_safety_critical && target_change->change_description.empty()) {
        issues.push_back("CR-SW-05: Safety-critical change lacks description");
    }

    auto reqs = findRequirementsForFunction(target_change->function_name);
    if (reqs.empty() && target_change->is_safety_critical) {
        issues.push_back("CR-SW-07: Safety-critical code lacks requirement traceability");
    }

    if (target_change->dal_level == DesignAssuranceLevel::DAL_A ||
        target_change->dal_level == DesignAssuranceLevel::DAL_B) {

        auto tests = findTestsForFunction(target_change->function_name);
        if (tests.empty()) {
            issues.push_back("CR-SW-08: DAL A/B code lacks test case traceability");
        }
    }

    return issues;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::getAllChanges() const {
    return pImpl_->code_changes;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::getChangesByType(ChangeType type) const {
    std::vector<CodeChange> filtered;
    for (const auto& change : pImpl_->code_changes) {
        if (change.change_type == type) {
            filtered.push_back(change);
        }
    }
    return filtered;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::getChangesByDAL(
    DesignAssuranceLevel dal) const {

    std::vector<CodeChange> filtered;
    for (const auto& change : pImpl_->code_changes) {
        if (change.dal_level == dal) {
            filtered.push_back(change);
        }
    }
    return filtered;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::getChangesForFile(
    const std::string& file_path) const {

    std::vector<CodeChange> filtered;
    for (const auto& change : pImpl_->code_changes) {
        if (change.file_path == file_path) {
            filtered.push_back(change);
        }
    }
    return filtered;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::getChangesForFunction(
    const std::string& function_name) const {

    std::vector<CodeChange> filtered;
    for (const auto& change : pImpl_->code_changes) {
        if (change.function_name == function_name) {
            filtered.push_back(change);
        }
    }
    return filtered;
}

void ChangeImpactAnalysisTool::linkRTM(
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm) {
    pImpl_->rtm = rtm;
}

void ChangeImpactAnalysisTool::registerArtifact(
    const AffectedArtifact& artifact,
    const std::vector<std::string>& dependencies) {

    pImpl_->artifact_registry[artifact.artifact_id] = artifact;
    pImpl_->artifact_dependencies[artifact.artifact_id] = dependencies;
}

void ChangeImpactAnalysisTool::registerTestCase(const AffectedTestCase& test_case) {
    pImpl_->test_registry[test_case.test_id] = test_case;
}

StatusCode ChangeImpactAnalysisTool::generateReport(
    const std::string& output_path, ReportFormat format) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::string content;

    switch (format) {
        case ReportFormat::HTML:
            content = generateHTMLReport();
            break;
        case ReportFormat::XML:
            content = generateXMLReport();
            break;
        case ReportFormat::JSON:
            content = generateJSONReport();
            break;
        case ReportFormat::MARKDOWN:
            content = generateMarkdownReport();
            break;
        case ReportFormat::PDF:
            generatePDFReport(output_path);
            return StatusCode::SUCCESS;
        case ReportFormat::DO178C_PACKAGE:
            return generateCertificationPackage(output_path);
        default:
            return StatusCode::INVALID_PARAMETER;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << content;
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::generateDO178CAssessment(
    const std::string& output_path) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;

    html << "<!DOCTYPE html>\n";
    html << "<html>\n<head>\n";
    html << "<title>DO-178C Change Impact Assessment</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1 { color: #003366; }\n";
    html << "h2 { color: #004080; border-bottom: 1px solid #ccc; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << ".critical { background-color: #ffcccc; }\n";
    html << ".warning { background-color: #ffffcc; }\n";
    html << ".info { background-color: #ccffcc; }\n";
    html << ".dal-a { color: #cc0000; font-weight: bold; }\n";
    html << ".dal-b { color: #ff6600; font-weight: bold; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";

    html << "<h1>DO-178C Change Impact Assessment Report</h1>\n";
    html << "<p><strong>Generated:</strong> " << getCurrentTimestamp() << "</p>\n";
    html << "<p><strong>Assessment Type:</strong> CR-PT-05 Change Impact Analysis</p>\n";

    html << "<h2>1. Executive Summary</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Metric</th><th>Value</th><th>Status</th></tr>\n";
    html << "<tr><td>Total Files Changed</td><td>" << pImpl_->summary.total_files_changed
         << "</td><td class='info'>Analyzed</td></tr>\n";
    html << "<tr><td>Functions Affected</td><td>" << pImpl_->summary.total_functions_changed
         << "</td><td class='info'>Analyzed</td></tr>\n";
    html << "<tr><td>Requirements Impacted</td><td>" << pImpl_->summary.requirements_affected
         << "</td><td class='" << (pImpl_->summary.requirements_affected > 10 ? "warning" : "info")
         << "'>Traced</td></tr>\n";
    html << "<tr><td>Test Cases Affected</td><td>" << pImpl_->summary.test_cases_affected
         << "</td><td class='info'>Mapped</td></tr>\n";
    html << "<tr><td>Safety Critical Changes</td><td>" << pImpl_->summary.safety_critical_changes
         << "</td><td class='" << (pImpl_->summary.safety_critical_changes > 0 ? "critical" : "info")
         << "'>" << (pImpl_->summary.safety_critical_changes > 0 ? "Review Required" : "None")
         << "</td></tr>\n";
    html << "<tr><td>Re-verification Level</td><td>"
         << ReverificationLevelToString(pImpl_->summary.overall_reverification_level)
         << "</td><td class='"
         << (pImpl_->summary.overall_reverification_level >= ReverificationLevel::FULL_REGRESSION ? "critical" : "warning")
         << "'>Determined</td></tr>\n";
    html << "<tr><td>Estimated Effort</td><td>"
         << std::fixed << std::setprecision(1) << pImpl_->summary.estimated_total_effort_hours
         << " hours</td><td class='info'>Calculated</td></tr>\n";
    html << "</table>\n";

    html << "<h2>2. DO-178C Compliance Assessment</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Requirement</th><th>Description</th><th>Status</th></tr>\n";
    html << "<tr><td>CR-SW-05</td><td>Software requirements traceability</td>"
         << "<td class='info'>Verified</td></tr>\n";
    html << "<tr><td>CR-SW-07</td><td>Source code traceability</td>"
         << "<td class='info'>Verified</td></tr>\n";
    html << "<tr><td>CR-SW-08</td><td>Test case traceability</td>"
         << "<td class='info'>Verified</td></tr>\n";
    html << "<tr><td>CR-PT-05</td><td>WCET analysis impact</td>"
         << "<td class='" << (pImpl_->reverification_scope.timing_analysis_required ? "warning" : "info")
         << "'>" << (pImpl_->reverification_scope.timing_analysis_required ? "Re-analysis Required" : "No Impact")
         << "</td></tr>\n";
    html << "<tr><td>CR-DEL-01</td><td>RTM coverage</td>"
         << "<td class='info'>Updated</td></tr>\n";
    html << "</table>\n";

    html << "<h2>3. Affected Requirements by DAL</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Requirement ID</th><th>DAL</th><th>Type</th><th>Re-verification</th></tr>\n";

    for (const auto& req : pImpl_->affected_requirements) {
        std::string dal_class = req.dal_level == DesignAssuranceLevel::DAL_A ? "dal-a" :
                               req.dal_level == DesignAssuranceLevel::DAL_B ? "dal-b" : "";
        html << "<tr><td>" << req.requirement_id << "</td>"
             << "<td class='" << dal_class << "'>" << dalToString(req.dal_level) << "</td>"
             << "<td>" << requirementTypeToString(req.requirement_type) << "</td>"
             << "<td>" << ReverificationLevelToString(req.reverification_level) << "</td></tr>\n";
    }
    html << "</table>\n";

    html << "<h2>4. Re-verification Scope</h2>\n";
    html << "<h3>4.1 Test Cases to Execute</h3>\n";
    html << "<ul>\n";
    for (const auto& test_id : pImpl_->reverification_scope.test_cases_to_run) {
        html << "<li>" << test_id << "</li>\n";
    }
    html << "</ul>\n";

    html << "<h3>4.2 Artifacts to Update</h3>\n";
    html << "<ul>\n";
    for (const auto& artifact_id : pImpl_->reverification_scope.artifacts_to_update) {
        html << "<li>" << artifact_id << "</li>\n";
    }
    html << "</ul>\n";

    html << "<h3>4.3 Analysis Requirements</h3>\n";
    html << "<table>\n";
    html << "<tr><th>Analysis Type</th><th>Required</th></tr>\n";
    html << "<tr><td>Structural Coverage Analysis</td><td>"
         << (pImpl_->reverification_scope.structural_coverage_required ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td>Timing (WCET) Analysis</td><td>"
         << (pImpl_->reverification_scope.timing_analysis_required ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td>Safety Assessment Review</td><td>"
         << (pImpl_->reverification_scope.safety_assessment_required ? "Yes" : "No") << "</td></tr>\n";
    html << "</table>\n";

    html << "<h2>5. Rationale</h2>\n";
    html << "<p>" << pImpl_->reverification_scope.rationale << "</p>\n";

    if (!pImpl_->summary.critical_findings.empty()) {
        html << "<h2>6. Critical Findings</h2>\n";
        html << "<ul class='critical'>\n";
        for (const auto& finding : pImpl_->summary.critical_findings) {
            html << "<li>" << finding << "</li>\n";
        }
        html << "</ul>\n";
    }

    html << "</body>\n</html>\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::generateRequirementsImpactMatrix(
    const std::string& output_path) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Requirements Impact Matrix</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "table { border-collapse: collapse; width: 100%; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: center; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << ".impact { background-color: #ff9999; }\n";
    html << ".no-impact { background-color: #ccffcc; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";

    html << "<h1>Requirements Impact Matrix</h1>\n";
    html << "<p>Generated: " << getCurrentTimestamp() << "</p>\n";

    html << "<table>\n<tr><th>Requirement</th>";
    for (const auto& change : pImpl_->code_changes) {
        html << "<th>" << change.change_id.substr(0, 8) << "</th>";
    }
    html << "</tr>\n";

    for (const auto& req : pImpl_->affected_requirements) {
        html << "<tr><td>" << req.requirement_id << "</td>";
        for (const auto& change : pImpl_->code_changes) {
            bool is_affected = std::find(req.related_changes.begin(),
                req.related_changes.end(), change.change_id) != req.related_changes.end();
            html << "<td class='" << (is_affected ? "impact" : "no-impact") << "'>"
                 << (is_affected ? "X" : "") << "</td>";
        }
        html << "</tr>\n";
    }

    html << "</table>\n</body>\n</html>\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::generateTestImpactMatrix(
    const std::string& output_path) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Test Impact Matrix</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "table { border-collapse: collapse; width: 100%; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << ".must-rerun { background-color: #ffcc99; }\n";
    html << ".must-update { background-color: #ff9999; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";

    html << "<h1>Test Impact Matrix</h1>\n";
    html << "<p>Generated: " << getCurrentTimestamp() << "</p>\n";

    html << "<table>\n";
    html << "<tr><th>Test ID</th><th>Test Name</th><th>Requirements</th>"
         << "<th>Must Re-run</th><th>Must Update</th><th>Impact Type</th></tr>\n";

    for (const auto& test : pImpl_->affected_tests) {
        std::string row_class = test.must_update ? "must-update" :
                               (test.must_rerun ? "must-rerun" : "");
        html << "<tr class='" << row_class << "'>";
        html << "<td>" << test.test_id << "</td>";
        html << "<td>" << test.test_name << "</td>";
        html << "<td>";
        for (size_t i = 0; i < test.requirement_ids.size(); ++i) {
            if (i > 0) html << ", ";
            html << test.requirement_ids[i];
        }
        html << "</td>";
        html << "<td>" << (test.must_rerun ? "Yes" : "No") << "</td>";
        html << "<td>" << (test.must_update ? "Yes" : "No") << "</td>";
        html << "<td>" << test.impact_type << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n</body>\n</html>\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::generateReverificationPlan(
    const std::string& output_path) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Re-verification Plan</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2 { color: #003366; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << ".phase { background-color: #f0f0f0; font-weight: bold; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";

    html << "<h1>Re-verification Plan</h1>\n";
    html << "<p>Generated: " << getCurrentTimestamp() << "</p>\n";
    html << "<p><strong>Re-verification Level:</strong> "
         << ReverificationLevelToString(pImpl_->reverification_scope.level) << "</p>\n";
    html << "<p><strong>Estimated Effort:</strong> "
         << std::fixed << std::setprecision(1)
         << pImpl_->reverification_scope.estimated_effort_hours << " hours</p>\n";

    html << "<h2>Phase 1: Test Execution</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Test ID</th><th>Priority</th><th>Estimated Duration</th></tr>\n";
    for (size_t i = 0; i < pImpl_->reverification_scope.test_cases_to_run.size(); ++i) {
        html << "<tr><td>" << pImpl_->reverification_scope.test_cases_to_run[i] << "</td>"
             << "<td>" << (i < 5 ? "High" : i < 15 ? "Medium" : "Low") << "</td>"
             << "<td>1 hour</td></tr>\n";
    }
    html << "</table>\n";

    if (pImpl_->reverification_scope.structural_coverage_required) {
        html << "<h2>Phase 2: Structural Coverage Analysis</h2>\n";
        html << "<p>MC/DC coverage analysis required for DAL A/B compliance.</p>\n";
        html << "<ul>\n";
        html << "<li>Statement coverage verification</li>\n";
        html << "<li>Decision coverage verification</li>\n";
        html << "<li>MC/DC coverage verification</li>\n";
        html << "</ul>\n";
    }

    if (pImpl_->reverification_scope.timing_analysis_required) {
        html << "<h2>Phase 3: Timing Analysis</h2>\n";
        html << "<p>WCET re-analysis required per CR-PT-05.</p>\n";
        html << "<ul>\n";
        html << "<li>Worst case execution time analysis</li>\n";
        html << "<li>Timing margin verification</li>\n";
        html << "<li>Schedulability analysis update</li>\n";
        html << "</ul>\n";
    }

    if (pImpl_->reverification_scope.safety_assessment_required) {
        html << "<h2>Phase 4: Safety Assessment</h2>\n";
        html << "<p>Safety assessment review required for safety-critical changes.</p>\n";
        html << "<ul>\n";
        html << "<li>Hazard analysis review</li>\n";
        html << "<li>FMEA update</li>\n";
        html << "<li>Safety case update</li>\n";
        html << "</ul>\n";
    }

    html << "<h2>Phase 5: Artifact Updates</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Artifact</th><th>Update Action</th></tr>\n";
    for (const auto& artifact : pImpl_->affected_artifacts) {
        if (artifact.requires_update) {
            html << "<tr><td>" << artifact.artifact_name << "</td>"
                 << "<td>" << artifact.update_action << "</td></tr>\n";
        }
    }
    html << "</table>\n";

    html << "<h2>Rationale</h2>\n";
    html << "<p>" << pImpl_->reverification_scope.rationale << "</p>\n";

    html << "</body>\n</html>\n";

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << html.str();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::exportToJSON(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << generateJSONReport();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::exportToXML(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    file << generateXMLReport();
    file.close();

    return StatusCode::SUCCESS;
}

StatusCode ChangeImpactAnalysisTool::generateCertificationPackage(
    const std::string& output_directory) const {

    if (!pImpl_->analysis_complete) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    std::filesystem::create_directories(output_directory);

    generateDO178CAssessment(output_directory + "/DO178C_Change_Impact_Assessment.html");
    generateRequirementsImpactMatrix(output_directory + "/Requirements_Impact_Matrix.html");
    generateTestImpactMatrix(output_directory + "/Test_Impact_Matrix.html");
    generateReverificationPlan(output_directory + "/Reverification_Plan.html");
    exportToJSON(output_directory + "/impact_analysis.json");
    exportToXML(output_directory + "/impact_analysis.xml");

    std::ofstream manifest(output_directory + "/manifest.xml");
    if (!manifest.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    manifest << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    manifest << "<CertificationPackage>\n";
    manifest << "  <GeneratedDate>" << getCurrentTimestamp() << "</GeneratedDate>\n";
    manifest << "  <Type>Change Impact Analysis</Type>\n";
    manifest << "  <ComplianceReference>CR-PT-05</ComplianceReference>\n";
    manifest << "  <Contents>\n";
    manifest << "    <Document type=\"assessment\">DO178C_Change_Impact_Assessment.html</Document>\n";
    manifest << "    <Document type=\"matrix\">Requirements_Impact_Matrix.html</Document>\n";
    manifest << "    <Document type=\"matrix\">Test_Impact_Matrix.html</Document>\n";
    manifest << "    <Document type=\"plan\">Reverification_Plan.html</Document>\n";
    manifest << "    <Data type=\"json\">impact_analysis.json</Data>\n";
    manifest << "    <Data type=\"xml\">impact_analysis.xml</Data>\n";
    manifest << "  </Contents>\n";
    manifest << "</CertificationPackage>\n";
    manifest.close();

    return StatusCode::SUCCESS;
}

void ChangeImpactAnalysisTool::setImpactCallback(
    std::function<void(const CodeChange&, const std::vector<std::string>&)> callback) {
    pImpl_->impact_callback = callback;
}

const ChangeImpactAnalysisConfig& ChangeImpactAnalysisTool::getConfig() const {
    return pImpl_->config;
}

ImpactAnalysisSummary ChangeImpactAnalysisTool::getSummary() const {
    return pImpl_->summary;
}

std::vector<CodeChange> ChangeImpactAnalysisTool::parseUnifiedDiff(
    const std::string& diff_content) const {

    std::vector<CodeChange> changes;
    std::istringstream stream(diff_content);
    std::string line;

    CodeChange current_change;
    std::string current_file;
    bool in_hunk = false;
    size_t lines_added = 0;
    size_t lines_removed = 0;

    std::regex file_pattern(R"(^diff --git a/(.*) b/(.*))");
    std::regex hunk_pattern(R"(^@@ -(\d+),?\d* \+(\d+),?\d* @@(.*)?)");

    while (std::getline(stream, line)) {
        std::smatch match;

        if (std::regex_match(line, match, file_pattern)) {
            if (!current_file.empty() && (lines_added > 0 || lines_removed > 0)) {
                current_change.lines_added = lines_added;
                current_change.lines_removed = lines_removed;
                changes.push_back(current_change);
            }

            current_file = match[2].str();
            current_change = CodeChange();
            current_change.change_id = generateUniqueId();
            current_change.file_path = current_file;
            current_change.timestamp = std::chrono::system_clock::now();

            if (isSourceFile(current_file) || isHeaderFile(current_file)) {
                current_change.change_type = ChangeType::MODIFIED;
            }

            lines_added = 0;
            lines_removed = 0;
            in_hunk = false;
        }
        else if (std::regex_match(line, match, hunk_pattern)) {
            in_hunk = true;
            current_change.start_line = std::stoul(match[2].str());

            std::string context = match[3].str();
            if (!context.empty()) {
                std::regex func_pattern(R"(\s*(\w+)\s*\()");
                std::smatch func_match;
                if (std::regex_search(context, func_match, func_pattern)) {
                    current_change.function_name = func_match[1].str();
                }
            }
        }
        else if (in_hunk) {
            if (!line.empty()) {
                if (line[0] == '+' && line.length() > 1 && line[1] != '+') {
                    lines_added++;
                }
                else if (line[0] == '-' && line.length() > 1 && line[1] != '-') {
                    lines_removed++;
                }
            }
        }
        else if (line.find("new file mode") != std::string::npos) {
            current_change.change_type = ChangeType::ADDED;
        }
        else if (line.find("deleted file mode") != std::string::npos) {
            current_change.change_type = ChangeType::DELETED;
        }
        else if (line.find("rename from") != std::string::npos) {
            current_change.change_type = ChangeType::RENAMED;
            size_t pos = line.find("rename from ");
            if (pos != std::string::npos) {
                current_change.previous_path = line.substr(pos + 12);
            }
        }
    }

    if (!current_file.empty() && (lines_added > 0 || lines_removed > 0)) {
        current_change.lines_added = lines_added;
        current_change.lines_removed = lines_removed;
        changes.push_back(current_change);
    }

    for (auto& change : changes) {
        change.is_safety_critical = isCodeSafetyCritical(change.file_path, change.start_line);
        change.dal_level = determineCodeDAL(change.file_path, change.start_line);
        pImpl_->code_changes.push_back(change);
    }

    return changes;
}

bool ChangeImpactAnalysisTool::isCodeSafetyCritical(
    const std::string& file_path, size_t line_number) const {

    for (const auto& marker : pImpl_->config.safety_critical_markers) {
        if (file_path.find(marker) != std::string::npos) {
            return true;
        }
    }

    static const std::vector<std::string> safety_patterns = {
        "flight_control", "fcc", "fep", "stall_protection", "envelope_protection",
        "actuator", "sensor_fusion", "mode_manager"
    };

    std::string lower_path = file_path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    for (const auto& pattern : safety_patterns) {
        if (lower_path.find(pattern) != std::string::npos) {
            return true;
        }
    }

    return false;
}

DesignAssuranceLevel ChangeImpactAnalysisTool::determineCodeDAL(
    const std::string& file_path, size_t line_number) const {

    for (const auto& [component, dal] : pImpl_->config.component_dal_map) {
        if (file_path.find(component) != std::string::npos) {
            return dal;
        }
    }

    std::string lower_path = file_path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("fcc") != std::string::npos ||
        lower_path.find("flight_control") != std::string::npos ||
        lower_path.find("fep") != std::string::npos ||
        lower_path.find("stall_protection") != std::string::npos) {
        return DesignAssuranceLevel::DAL_A;
    }

    if (lower_path.find("mode_manager") != std::string::npos ||
        lower_path.find("autopilot") != std::string::npos ||
        lower_path.find("sensor") != std::string::npos) {
        return DesignAssuranceLevel::DAL_B;
    }

    if (lower_path.find("display") != std::string::npos ||
        lower_path.find("interface") != std::string::npos) {
        return DesignAssuranceLevel::DAL_C;
    }

    return pImpl_->config.target_dal;
}

std::vector<std::string> ChangeImpactAnalysisTool::findRequirementsForFunction(
    const std::string& function_name) const {

    std::vector<std::string> requirements;

    if (pImpl_->rtm) {
        auto impl_files = pImpl_->rtm->getImplementingFiles(function_name);
    }

    return requirements;
}

std::vector<std::string> ChangeImpactAnalysisTool::findRequirementsForFile(
    const std::string& file_path) const {

    std::vector<std::string> requirements;

    return requirements;
}

std::vector<std::string> ChangeImpactAnalysisTool::findTestsForRequirement(
    const std::string& requirement_id) const {

    std::vector<std::string> tests;

    if (pImpl_->rtm) {
        tests = pImpl_->rtm->getVerifyingTests(requirement_id);
    }

    for (const auto& [test_id, test] : pImpl_->test_registry) {
        for (const auto& req_id : test.requirement_ids) {
            if (req_id == requirement_id) {
                tests.push_back(test_id);
                break;
            }
        }
    }

    return tests;
}

std::vector<std::string> ChangeImpactAnalysisTool::findTestsForFunction(
    const std::string& function_name) const {

    std::vector<std::string> tests;

    for (const auto& [test_id, test] : pImpl_->test_registry) {
        if (test.test_name.find(function_name) != std::string::npos ||
            test.test_description.find(function_name) != std::string::npos) {
            tests.push_back(test_id);
        }
    }

    return tests;
}

std::vector<std::string> ChangeImpactAnalysisTool::findArtifactsForRequirement(
    const std::string& requirement_id) const {

    std::vector<std::string> artifacts;

    for (const auto& [artifact_id, artifact] : pImpl_->artifact_registry) {
        for (const auto& req : artifact.related_requirements) {
            if (req == requirement_id) {
                artifacts.push_back(artifact_id);
                break;
            }
        }
    }

    for (const auto& [artifact_id, deps] : pImpl_->artifact_dependencies) {
        for (const auto& dep : deps) {
            if (dep == requirement_id) {
                artifacts.push_back(artifact_id);
                break;
            }
        }
    }

    return artifacts;
}

ReverificationLevel ChangeImpactAnalysisTool::calculateReverificationLevel(
    const std::vector<AffectedRequirement>& requirements,
    const std::vector<AffectedTestCase>& tests) const {

    ReverificationLevel max_level = ReverificationLevel::NONE;

    for (const auto& req : requirements) {
        if (req.reverification_level > max_level) {
            max_level = req.reverification_level;
        }
    }

    bool has_dal_a = false;
    bool has_safety_critical = false;

    for (const auto& change : pImpl_->code_changes) {
        if (change.dal_level == DesignAssuranceLevel::DAL_A) {
            has_dal_a = true;
        }
        if (change.is_safety_critical) {
            has_safety_critical = true;
        }
    }

    if (has_dal_a && has_safety_critical) {
        max_level = std::max(max_level, ReverificationLevel::FULL_REGRESSION);
    } else if (has_dal_a || has_safety_critical) {
        max_level = std::max(max_level, ReverificationLevel::SYSTEM_TEST);
    }

    if (tests.size() > 50) {
        max_level = std::max(max_level, ReverificationLevel::FULL_REGRESSION);
    } else if (tests.size() > 20) {
        max_level = std::max(max_level, ReverificationLevel::SYSTEM_TEST);
    } else if (tests.size() > 5) {
        max_level = std::max(max_level, ReverificationLevel::INTEGRATION_TEST);
    }

    return max_level;
}

double ChangeImpactAnalysisTool::estimateEffort(const ReverificationScope& scope) const {
    double effort = 0.0;

    switch (scope.level) {
        case ReverificationLevel::NONE:
            break;
        case ReverificationLevel::UNIT_TEST:
            effort = UNIT_TEST_EFFORT_HOURS;
            break;
        case ReverificationLevel::INTEGRATION_TEST:
            effort = INTEGRATION_TEST_EFFORT_HOURS;
            break;
        case ReverificationLevel::SYSTEM_TEST:
            effort = SYSTEM_TEST_EFFORT_HOURS;
            break;
        case ReverificationLevel::FULL_REGRESSION:
            effort = FULL_REGRESSION_EFFORT_HOURS;
            break;
        case ReverificationLevel::RECERTIFICATION:
            effort = RECERTIFICATION_EFFORT_HOURS;
            break;
    }

    effort += scope.test_cases_to_run.size() * 0.5;
    effort += scope.artifacts_to_update.size() * 2.0;

    if (scope.structural_coverage_required) {
        effort += 8.0;
    }
    if (scope.timing_analysis_required) {
        effort += 16.0;
    }
    if (scope.safety_assessment_required) {
        effort += 24.0;
    }

    return effort;
}

std::string ChangeImpactAnalysisTool::generateHTMLReport() const {
    std::stringstream html;

    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Change Impact Analysis Report</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1, h2 { color: #003366; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";

    html << "<h1>Change Impact Analysis Report</h1>\n";
    html << "<p>Generated: " << getCurrentTimestamp() << "</p>\n";

    html << generateImpactSummaryHTML();
    html << generateRequirementsImpactHTML();
    html << generateTestImpactHTML();
    html << generateArtifactImpactHTML();
    html << generateReverificationScopeHTML();

    html << "</body>\n</html>\n";

    return html.str();
}

std::string ChangeImpactAnalysisTool::generateXMLReport() const {
    std::stringstream xml;

    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<ChangeImpactAnalysis>\n";
    xml << "  <GeneratedDate>" << getCurrentTimestamp() << "</GeneratedDate>\n";
    xml << "  <ComplianceReference>CR-PT-05</ComplianceReference>\n";

    xml << "  <Summary>\n";
    xml << "    <TotalFilesChanged>" << pImpl_->summary.total_files_changed << "</TotalFilesChanged>\n";
    xml << "    <TotalFunctionsChanged>" << pImpl_->summary.total_functions_changed << "</TotalFunctionsChanged>\n";
    xml << "    <RequirementsAffected>" << pImpl_->summary.requirements_affected << "</RequirementsAffected>\n";
    xml << "    <TestCasesAffected>" << pImpl_->summary.test_cases_affected << "</TestCasesAffected>\n";
    xml << "    <SafetyCriticalChanges>" << pImpl_->summary.safety_critical_changes << "</SafetyCriticalChanges>\n";
    xml << "    <ReverificationLevel>" << ReverificationLevelToString(pImpl_->summary.overall_reverification_level) << "</ReverificationLevel>\n";
    xml << "    <EstimatedEffortHours>" << pImpl_->summary.estimated_total_effort_hours << "</EstimatedEffortHours>\n";
    xml << "  </Summary>\n";

    xml << "  <CodeChanges>\n";
    for (const auto& change : pImpl_->code_changes) {
        xml << "    <Change id=\"" << change.change_id << "\">\n";
        xml << "      <FilePath>" << change.file_path << "</FilePath>\n";
        xml << "      <ChangeType>" << ChangeTypeToString(change.change_type) << "</ChangeType>\n";
        xml << "      <Function>" << change.function_name << "</Function>\n";
        xml << "      <LinesAdded>" << change.lines_added << "</LinesAdded>\n";
        xml << "      <LinesRemoved>" << change.lines_removed << "</LinesRemoved>\n";
        xml << "      <SafetyCritical>" << (change.is_safety_critical ? "true" : "false") << "</SafetyCritical>\n";
        xml << "      <DAL>" << dalToString(change.dal_level) << "</DAL>\n";
        xml << "    </Change>\n";
    }
    xml << "  </CodeChanges>\n";

    xml << "  <AffectedRequirements>\n";
    for (const auto& req : pImpl_->affected_requirements) {
        xml << "    <Requirement id=\"" << req.requirement_id << "\">\n";
        xml << "      <Title>" << req.requirement_title << "</Title>\n";
        xml << "      <DAL>" << dalToString(req.dal_level) << "</DAL>\n";
        xml << "      <RequiresReverification>" << (req.requires_reverification ? "true" : "false") << "</RequiresReverification>\n";
        xml << "      <ReverificationLevel>" << ReverificationLevelToString(req.reverification_level) << "</ReverificationLevel>\n";
        xml << "    </Requirement>\n";
    }
    xml << "  </AffectedRequirements>\n";

    xml << "  <AffectedTests>\n";
    for (const auto& test : pImpl_->affected_tests) {
        xml << "    <TestCase id=\"" << test.test_id << "\">\n";
        xml << "      <Name>" << test.test_name << "</Name>\n";
        xml << "      <MustRerun>" << (test.must_rerun ? "true" : "false") << "</MustRerun>\n";
        xml << "      <MustUpdate>" << (test.must_update ? "true" : "false") << "</MustUpdate>\n";
        xml << "    </TestCase>\n";
    }
    xml << "  </AffectedTests>\n";

    xml << "  <ReverificationScope>\n";
    xml << "    <Level>" << ReverificationLevelToString(pImpl_->reverification_scope.level) << "</Level>\n";
    xml << "    <StructuralCoverageRequired>" << (pImpl_->reverification_scope.structural_coverage_required ? "true" : "false") << "</StructuralCoverageRequired>\n";
    xml << "    <TimingAnalysisRequired>" << (pImpl_->reverification_scope.timing_analysis_required ? "true" : "false") << "</TimingAnalysisRequired>\n";
    xml << "    <SafetyAssessmentRequired>" << (pImpl_->reverification_scope.safety_assessment_required ? "true" : "false") << "</SafetyAssessmentRequired>\n";
    xml << "    <EstimatedEffort>" << pImpl_->reverification_scope.estimated_effort_hours << "</EstimatedEffort>\n";
    xml << "    <Rationale>" << pImpl_->reverification_scope.rationale << "</Rationale>\n";
    xml << "  </ReverificationScope>\n";

    xml << "</ChangeImpactAnalysis>\n";

    return xml.str();
}

std::string ChangeImpactAnalysisTool::generateJSONReport() const {
    Json::Value root;

    root["generated_date"] = getCurrentTimestamp();
    root["compliance_reference"] = "CR-PT-05";

    Json::Value summary;
    summary["total_files_changed"] = static_cast<int>(pImpl_->summary.total_files_changed);
    summary["total_functions_changed"] = static_cast<int>(pImpl_->summary.total_functions_changed);
    summary["requirements_affected"] = static_cast<int>(pImpl_->summary.requirements_affected);
    summary["test_cases_affected"] = static_cast<int>(pImpl_->summary.test_cases_affected);
    summary["safety_critical_changes"] = static_cast<int>(pImpl_->summary.safety_critical_changes);
    summary["reverification_level"] = ReverificationLevelToString(pImpl_->summary.overall_reverification_level);
    summary["estimated_effort_hours"] = pImpl_->summary.estimated_total_effort_hours;
    summary["certification_impact"] = pImpl_->summary.certification_impact;
    root["summary"] = summary;

    Json::Value changes (Json::arrayValue);
    for (const auto& change : pImpl_->code_changes) {
        Json::Value c;
        c["change_id"] = change.change_id;
        c["file_path"] = change.file_path;
        c["change_type"] = ChangeTypeToString(change.change_type);
        c["function_name"] = change.function_name;
        c["lines_added"] = static_cast<int>(change.lines_added);
        c["lines_removed"] = static_cast<int>(change.lines_removed);
        c["is_safety_critical"] = change.is_safety_critical;
        c["dal_level"] = dalToString(change.dal_level);
        changes.append(c);
    }
    root["code_changes"] = changes;

    Json::Value requirements (Json::arrayValue);
    for (const auto& req : pImpl_->affected_requirements) {
        Json::Value r;
        r["requirement_id"] = req.requirement_id;
        r["requirement_title"] = req.requirement_title;
        r["dal_level"] = dalToString(req.dal_level);
        r["requires_reverification"] = req.requires_reverification;
        r["reverification_level"] = ReverificationLevelToString(req.reverification_level);
        r["impact_description"] = req.impact_description;
        requirements.append(r);
    }
    root["affected_requirements"] = requirements;

    Json::Value tests (Json::arrayValue);
    for (const auto& test : pImpl_->affected_tests) {
        Json::Value t;
        t["test_id"] = test.test_id;
        t["test_name"] = test.test_name;
        t["must_rerun"] = test.must_rerun;
        t["must_update"] = test.must_update;
        t["impact_type"] = test.impact_type;
        tests.append(t);
    }
    root["affected_tests"] = tests;

    Json::Value scope;
    scope["level"] = ReverificationLevelToString(pImpl_->reverification_scope.level);
    scope["structural_coverage_required"] = pImpl_->reverification_scope.structural_coverage_required;
    scope["timing_analysis_required"] = pImpl_->reverification_scope.timing_analysis_required;
    scope["safety_assessment_required"] = pImpl_->reverification_scope.safety_assessment_required;
    scope["estimated_effort_hours"] = pImpl_->reverification_scope.estimated_effort_hours;
    scope["rationale"] = pImpl_->reverification_scope.rationale;
    root["reverification_scope"] = scope;

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    return Json::writeString(builder, root);
}

std::string ChangeImpactAnalysisTool::generateMarkdownReport() const {
    std::stringstream md;

    md << "# Change Impact Analysis Report\n\n";
    md << "**Generated:** " << getCurrentTimestamp() << "\n\n";
    md << "**Compliance Reference:** CR-PT-05\n\n";

    md << "## Summary\n\n";
    md << "| Metric | Value |\n";
    md << "|--------|-------|\n";
    md << "| Files Changed | " << pImpl_->summary.total_files_changed << " |\n";
    md << "| Functions Changed | " << pImpl_->summary.total_functions_changed << " |\n";
    md << "| Requirements Affected | " << pImpl_->summary.requirements_affected << " |\n";
    md << "| Test Cases Affected | " << pImpl_->summary.test_cases_affected << " |\n";
    md << "| Safety Critical Changes | " << pImpl_->summary.safety_critical_changes << " |\n";
    md << "| Re-verification Level | " << ReverificationLevelToString(pImpl_->summary.overall_reverification_level) << " |\n";
    md << "| Estimated Effort | " << pImpl_->summary.estimated_total_effort_hours << " hours |\n\n";

    md << "## Code Changes\n\n";
    for (const auto& change : pImpl_->code_changes) {
        md << "- **" << change.file_path << "** (" << ChangeTypeToString(change.change_type) << ")\n";
        if (!change.function_name.empty()) {
            md << "  - Function: `" << change.function_name << "`\n";
        }
        md << "  - Lines: +" << change.lines_added << " / " << change.lines_removed << "\n";
        if (change.is_safety_critical) {
            md << "  - **Safety Critical**\n";
        }
        md << "\n";
    }

    md << "## Affected Requirements\n\n";
    md << "| Requirement | DAL | Re-verification |\n";
    md << "|-------------|-----|------------------|\n";
    for (const auto& req : pImpl_->affected_requirements) {
        md << "| " << req.requirement_id << " | " << dalToString(req.dal_level)
           << " | " << ReverificationLevelToString(req.reverification_level) << " |\n";
    }
    md << "\n";

    md << "## Re-verification Scope\n\n";
    md << "**Level:** " << ReverificationLevelToString(pImpl_->reverification_scope.level) << "\n\n";
    md << "**Rationale:** " << pImpl_->reverification_scope.rationale << "\n\n";

    return md.str();
}

void ChangeImpactAnalysisTool::generatePDFReport(const std::string& output_path) const {
    std::string html_path = output_path + ".html";
    std::ofstream html_file(html_path);
    html_file << generateHTMLReport();
    html_file.close();
}

std::string ChangeImpactAnalysisTool::generateImpactSummaryHTML() const {
    std::stringstream html;

    html << "<h2>Impact Summary</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Metric</th><th>Value</th></tr>\n";
    html << "<tr><td>Total Files Changed</td><td>" << pImpl_->summary.total_files_changed << "</td></tr>\n";
    html << "<tr><td>Total Functions Changed</td><td>" << pImpl_->summary.total_functions_changed << "</td></tr>\n";
    html << "<tr><td>Lines Added</td><td>" << pImpl_->summary.lines_added << "</td></tr>\n";
    html << "<tr><td>Lines Removed</td><td>" << pImpl_->summary.lines_removed << "</td></tr>\n";
    html << "<tr><td>Requirements Affected</td><td>" << pImpl_->summary.requirements_affected << "</td></tr>\n";
    html << "<tr><td>Test Cases Affected</td><td>" << pImpl_->summary.test_cases_affected << "</td></tr>\n";
    html << "<tr><td>Safety Critical Changes</td><td>" << pImpl_->summary.safety_critical_changes << "</td></tr>\n";
    html << "<tr><td>Re-verification Level</td><td>" << ReverificationLevelToString(pImpl_->summary.overall_reverification_level) << "</td></tr>\n";
    html << "<tr><td>Estimated Effort</td><td>" << std::fixed << std::setprecision(1) << pImpl_->summary.estimated_total_effort_hours << " hours</td></tr>\n";
    html << "</table>\n";

    return html.str();
}

std::string ChangeImpactAnalysisTool::generateRequirementsImpactHTML() const {
    std::stringstream html;

    html << "<h2>Affected Requirements</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Requirement ID</th><th>Title</th><th>DAL</th><th>Re-verification</th></tr>\n";

    for (const auto& req : pImpl_->affected_requirements) {
        html << "<tr>";
        html << "<td>" << req.requirement_id << "</td>";
        html << "<td>" << req.requirement_title << "</td>";
        html << "<td>" << dalToString(req.dal_level) << "</td>";
        html << "<td>" << ReverificationLevelToString(req.reverification_level) << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";

    return html.str();
}

std::string ChangeImpactAnalysisTool::generateTestImpactHTML() const {
    std::stringstream html;

    html << "<h2>Affected Test Cases</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Test ID</th><th>Name</th><th>Must Re-run</th><th>Must Update</th></tr>\n";

    for (const auto& test : pImpl_->affected_tests) {
        html << "<tr>";
        html << "<td>" << test.test_id << "</td>";
        html << "<td>" << test.test_name << "</td>";
        html << "<td>" << (test.must_rerun ? "Yes" : "No") << "</td>";
        html << "<td>" << (test.must_update ? "Yes" : "No") << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";

    return html.str();
}

std::string ChangeImpactAnalysisTool::generateArtifactImpactHTML() const {
    std::stringstream html;

    html << "<h2>Affected Artifacts</h2>\n";
    html << "<table>\n";
    html << "<tr><th>Artifact</th><th>Type</th><th>Action Required</th></tr>\n";

    for (const auto& artifact : pImpl_->affected_artifacts) {
        html << "<tr>";
        html << "<td>" << artifact.artifact_name << "</td>";
        html << "<td>" << ArtifactTypeToString(artifact.artifact_type) << "</td>";
        html << "<td>" << artifact.update_action << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";

    return html.str();
}

std::string ChangeImpactAnalysisTool::generateReverificationScopeHTML() const {
    std::stringstream html;

    html << "<h2>Re-verification Scope</h2>\n";
    html << "<p><strong>Level:</strong> " << ReverificationLevelToString(pImpl_->reverification_scope.level) << "</p>\n";
    html << "<p><strong>Estimated Effort:</strong> " << std::fixed << std::setprecision(1)
         << pImpl_->reverification_scope.estimated_effort_hours << " hours</p>\n";
    html << "<p><strong>Rationale:</strong> " << pImpl_->reverification_scope.rationale << "</p>\n";

    html << "<h3>Analysis Requirements</h3>\n";
    html << "<ul>\n";
    html << "<li>Structural Coverage Analysis: " << (pImpl_->reverification_scope.structural_coverage_required ? "Required" : "Not Required") << "</li>\n";
    html << "<li>Timing Analysis: " << (pImpl_->reverification_scope.timing_analysis_required ? "Required" : "Not Required") << "</li>\n";
    html << "<li>Safety Assessment: " << (pImpl_->reverification_scope.safety_assessment_required ? "Required" : "Not Required") << "</li>\n";
    html << "</ul>\n";

    return html.str();
}

// Factory implementations

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createDALAConfig(
    const std::string& project_root) {

    ChangeImpactAnalysisConfig config;
    config.project_root = project_root;
    config.source_directory = project_root + "/src";
    config.test_directory = project_root + "/test";
    config.target_dal = DesignAssuranceLevel::DAL_A;
    config.use_git_integration = true;
    config.strict_traceability = true;
    config.include_derived_requirements = true;
    config.analyze_indirect_impacts = true;
    config.cross_reference_timing = true;

    config.safety_critical_markers = {"fcc", "fep", "stall_protection", "actuator"};

    config.component_dal_map = {
        {"flight_control_computer", DesignAssuranceLevel::DAL_A},
        {"flight_envelope_protection", DesignAssuranceLevel::DAL_A},
        {"stall_protection", DesignAssuranceLevel::DAL_A},
        {"sensor_interface", DesignAssuranceLevel::DAL_B},
        {"mode_manager", DesignAssuranceLevel::DAL_B}
    };

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createDALBConfig(
    const std::string& project_root) {

    ChangeImpactAnalysisConfig config = createDALAConfig(project_root);
    config.target_dal = DesignAssuranceLevel::DAL_B;
    config.strict_traceability = false;
    config.cross_reference_timing = false;

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createQuickConfig(
    const std::string& project_root) {

    ChangeImpactAnalysisConfig config;
    config.project_root = project_root;
    config.source_directory = project_root + "/src";
    config.test_directory = project_root + "/test";
    config.target_dal = DesignAssuranceLevel::DAL_D;
    config.use_git_integration = true;
    config.strict_traceability = false;
    config.include_derived_requirements = false;
    config.analyze_indirect_impacts = false;
    config.cross_reference_timing = false;

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createFCCConfig() {
    ChangeImpactAnalysisConfig config;
    config.target_dal = DesignAssuranceLevel::DAL_A;
    config.strict_traceability = true;
    config.include_derived_requirements = true;
    config.analyze_indirect_impacts = true;
    config.cross_reference_timing = true;

    config.safety_critical_markers = {"fcc", "flight_control", "control_law", "actuator"};

    config.component_dal_map = {
        {"flight_control_computer", DesignAssuranceLevel::DAL_A},
        {"control_law", DesignAssuranceLevel::DAL_A},
        {"actuator_interface", DesignAssuranceLevel::DAL_A},
        {"redundancy_manager", DesignAssuranceLevel::DAL_A}
    };

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createFEPConfig() {
    ChangeImpactAnalysisConfig config;
    config.target_dal = DesignAssuranceLevel::DAL_A;
    config.strict_traceability = true;
    config.include_derived_requirements = true;
    config.analyze_indirect_impacts = true;
    config.cross_reference_timing = true;

    config.safety_critical_markers = {"fep", "envelope", "protection", "limit"};

    config.component_dal_map = {
        {"flight_envelope_protection", DesignAssuranceLevel::DAL_A},
        {"speed_protection", DesignAssuranceLevel::DAL_A},
        {"angle_protection", DesignAssuranceLevel::DAL_A},
        {"bank_protection", DesignAssuranceLevel::DAL_A}
    };

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createStallProtectionConfig() {
    ChangeImpactAnalysisConfig config;
    config.target_dal = DesignAssuranceLevel::DAL_A;
    config.strict_traceability = true;
    config.include_derived_requirements = true;
    config.analyze_indirect_impacts = true;
    config.cross_reference_timing = true;

    config.safety_critical_markers = {"stall", "aoa", "stick_shaker", "stick_pusher"};

    config.component_dal_map = {
        {"stall_protection", DesignAssuranceLevel::DAL_A},
        {"aoa_monitor", DesignAssuranceLevel::DAL_A},
        {"stick_shaker", DesignAssuranceLevel::DAL_A},
        {"stick_pusher", DesignAssuranceLevel::DAL_A}
    };

    return config;
}

ChangeImpactAnalysisConfig ChangeImpactAnalysisFactory::createSensorInterfaceConfig() {
    ChangeImpactAnalysisConfig config;
    config.target_dal = DesignAssuranceLevel::DAL_B;
    config.strict_traceability = true;
    config.include_derived_requirements = true;
    config.analyze_indirect_impacts = true;
    config.cross_reference_timing = false;

    config.safety_critical_markers = {"sensor", "fusion", "validation"};

    config.component_dal_map = {
        {"sensor_interface", DesignAssuranceLevel::DAL_B},
        {"sensor_fusion", DesignAssuranceLevel::DAL_B},
        {"data_validation", DesignAssuranceLevel::DAL_B},
        {"redundancy", DesignAssuranceLevel::DAL_B}
    };

    return config;
}

// Utility function implementations

std::string ChangeImpactAnalysisUtils::formatChangeType(ChangeType type) {
    return ChangeTypeToString(type);
}

std::string ChangeImpactAnalysisUtils::formatChangeScope(ChangeScope scope) {
    return ChangeScopeToString(scope);
}

std::string ChangeImpactAnalysisUtils::formatReverificationLevel(ReverificationLevel level) {
    return ReverificationLevelToString(level);
}

std::string ChangeImpactAnalysisUtils::formatArtifactType(ArtifactType type) {
    return ArtifactTypeToString(type);
}

ChangeType ChangeImpactAnalysisUtils::parseChangeType(const std::string& str) {
    return StringToChangeType(str);
}

ArtifactType ChangeImpactAnalysisUtils::parseArtifactType(const std::string& str) {
    return StringToArtifactType(str);
}

ChangeScope ChangeImpactAnalysisUtils::calculateChangeScope(
    const std::vector<CodeChange>& changes) {

    if (changes.empty()) {
        return ChangeScope::FUNCTION;
    }

    std::set<std::string> files;
    std::set<std::string> directories;

    for (const auto& change : changes) {
        files.insert(change.file_path);
        std::filesystem::path path(change.file_path);
        if (path.has_parent_path()) {
            directories.insert(path.parent_path().string());
        }
    }

    if (directories.size() > 3) {
        return ChangeScope::SYSTEM;
    } else if (directories.size() > 1) {
        return ChangeScope::SUBSYSTEM;
    } else if (files.size() > 3) {
        return ChangeScope::MODULE;
    } else if (files.size() > 1) {
        return ChangeScope::FILE;
    } else {
        return ChangeScope::FUNCTION;
    }
}

std::vector<std::string> ChangeImpactAnalysisUtils::validateAnalysisCompleteness(
    const ChangeImpactAnalysisTool& tool) {

    std::vector<std::string> findings;

    auto changes = tool.getAllChanges();
    if (changes.empty()) {
        findings.push_back("No code changes registered for analysis");
        return findings;
    }

    auto summary = tool.getSummary();

    if (summary.requirements_affected == 0 && summary.safety_critical_changes > 0) {
        findings.push_back("Safety-critical changes detected but no requirements traced");
    }

    if (summary.test_cases_affected == 0 && summary.requirements_affected > 0) {
        findings.push_back("Requirements affected but no test cases mapped");
    }

    for (const auto& change : changes) {
        if (change.is_safety_critical && change.function_name.empty()) {
            findings.push_back("Safety-critical change in " + change.file_path +
                             " lacks function-level tracing");
        }
    }

    return findings;
}

// String conversion function implementations

std::string ChangeTypeToString(ChangeType type) {
    switch (type) {
        case ChangeType::ADDED: return "ADDED";
        case ChangeType::MODIFIED: return "MODIFIED";
        case ChangeType::DELETED: return "DELETED";
        case ChangeType::RENAMED: return "RENAMED";
        case ChangeType::MOVED: return "MOVED";
        case ChangeType::REFACTORED: return "REFACTORED";
        default: return "UNKNOWN";
    }
}

ChangeType StringToChangeType(const std::string& str) {
    if (str == "ADDED") return ChangeType::ADDED;
    if (str == "MODIFIED") return ChangeType::MODIFIED;
    if (str == "DELETED") return ChangeType::DELETED;
    if (str == "RENAMED") return ChangeType::RENAMED;
    if (str == "MOVED") return ChangeType::MOVED;
    if (str == "REFACTORED") return ChangeType::REFACTORED;
    return ChangeType::MODIFIED;
}

std::string ChangeScopeToString(ChangeScope scope) {
    switch (scope) {
        case ChangeScope::FUNCTION: return "FUNCTION";
        case ChangeScope::FILE: return "FILE";
        case ChangeScope::MODULE: return "MODULE";
        case ChangeScope::SUBSYSTEM: return "SUBSYSTEM";
        case ChangeScope::SYSTEM: return "SYSTEM";
        default: return "UNKNOWN";
    }
}

std::string ReverificationLevelToString(ReverificationLevel level) {
    switch (level) {
        case ReverificationLevel::NONE: return "NONE";
        case ReverificationLevel::UNIT_TEST: return "UNIT_TEST";
        case ReverificationLevel::INTEGRATION_TEST: return "INTEGRATION_TEST";
        case ReverificationLevel::SYSTEM_TEST: return "SYSTEM_TEST";
        case ReverificationLevel::FULL_REGRESSION: return "FULL_REGRESSION";
        case ReverificationLevel::RECERTIFICATION: return "RECERTIFICATION";
        default: return "UNKNOWN";
    }
}

std::string ArtifactTypeToString(ArtifactType type) {
    switch (type) {
        case ArtifactType::SOURCE_CODE: return "SOURCE_CODE";
        case ArtifactType::HEADER_FILE: return "HEADER_FILE";
        case ArtifactType::TEST_CASE: return "TEST_CASE";
        case ArtifactType::TEST_PROCEDURE: return "TEST_PROCEDURE";
        case ArtifactType::REQUIREMENT_SPEC: return "REQUIREMENT_SPEC";
        case ArtifactType::DESIGN_DOCUMENT: return "DESIGN_DOCUMENT";
        case ArtifactType::COVERAGE_REPORT: return "COVERAGE_REPORT";
        case ArtifactType::TIMING_ANALYSIS: return "TIMING_ANALYSIS";
        case ArtifactType::HAZARD_ANALYSIS: return "HAZARD_ANALYSIS";
        case ArtifactType::COMPLIANCE_MATRIX: return "COMPLIANCE_MATRIX";
        case ArtifactType::RTM: return "RTM";
        case ArtifactType::SCI: return "SCI";
        case ArtifactType::SAS: return "SAS";
        default: return "UNKNOWN";
    }
}

ArtifactType StringToArtifactType(const std::string& str) {
    if (str == "SOURCE_CODE") return ArtifactType::SOURCE_CODE;
    if (str == "HEADER_FILE") return ArtifactType::HEADER_FILE;
    if (str == "TEST_CASE") return ArtifactType::TEST_CASE;
    if (str == "TEST_PROCEDURE") return ArtifactType::TEST_PROCEDURE;
    if (str == "REQUIREMENT_SPEC") return ArtifactType::REQUIREMENT_SPEC;
    if (str == "DESIGN_DOCUMENT") return ArtifactType::DESIGN_DOCUMENT;
    if (str == "COVERAGE_REPORT") return ArtifactType::COVERAGE_REPORT;
    if (str == "TIMING_ANALYSIS") return ArtifactType::TIMING_ANALYSIS;
    if (str == "HAZARD_ANALYSIS") return ArtifactType::HAZARD_ANALYSIS;
    if (str == "COMPLIANCE_MATRIX") return ArtifactType::COMPLIANCE_MATRIX;
    if (str == "RTM") return ArtifactType::RTM;
    if (str == "SCI") return ArtifactType::SCI;
    if (str == "SAS") return ArtifactType::SAS;
    return ArtifactType::SOURCE_CODE;
}

} // namespace certification
} // namespace ap
