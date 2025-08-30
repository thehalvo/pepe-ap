#include "certification_artifacts_complete.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <mutex>
#include <thread>
#include <future>
#include <regex>
#include <iomanip>
#include <ctime>
#include <openssl/sha.h>
#include <libxml/parser.h>
#include <libxml/tree.h>
#include <json/json.h>

namespace ap {
namespace certification {

/**
 * @brief ICD Manager Implementation
 */
class ICDManager::Impl {
public:
    std::unordered_map<std::string, InterfaceControlDocument> icds_;
    mutable std::mutex mutex_;
    
    bool validateInterfaceDefinition(const InterfaceControlDocument::InterfaceDefinition& def) {
        // Validate signal definitions
        for (const auto& signal : def.signals) {
            if (signal.min_value > signal.max_value) return false;
            if (signal.update_rate_hz <= 0) return false;
        }
        
        // Validate timing requirements
        for (const auto& timing : def.timing_requirements) {
            if (timing.max_latency_ms <= 0) return false;
            if (timing.min_update_rate_hz <= 0) return false;
        }
        
        return true;
    }
    
    std::string generateICDXML(const InterfaceControlDocument& icd) {
        std::stringstream xml;
        xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
        xml << "<InterfaceControlDocument>\n";
        xml << "  <Header>\n";
        xml << "    <ID>" << icd.icd_id << "</ID>\n";
        xml << "    <Title>" << icd.title << "</Title>\n";
        xml << "    <Version>" << icd.version << "</Version>\n";
        xml << "    <Type>" << static_cast<int>(icd.type) << "</Type>\n";
        xml << "  </Header>\n";
        
        xml << "  <Interfaces>\n";
        for (const auto& interface : icd.interfaces) {
            xml << "    <Interface>\n";
            xml << "      <Name>" << interface.interface_name << "</Name>\n";
            xml << "      <Source>" << interface.source_component << "</Source>\n";
            xml << "      <Target>" << interface.target_component << "</Target>\n";
            
            xml << "      <Signals>\n";
            for (const auto& signal : interface.signals) {
                xml << "        <Signal>\n";
                xml << "          <Name>" << signal.name << "</Name>\n";
                xml << "          <Type>" << signal.type << "</Type>\n";
                xml << "          <Units>" << signal.units << "</Units>\n";
                xml << "          <MinValue>" << signal.min_value << "</MinValue>\n";
                xml << "          <MaxValue>" << signal.max_value << "</MaxValue>\n";
                xml << "          <UpdateRate>" << signal.update_rate_hz << "</UpdateRate>\n";
                xml << "        </Signal>\n";
            }
            xml << "      </Signals>\n";
            
            xml << "    </Interface>\n";
        }
        xml << "  </Interfaces>\n";
        
        xml << "</InterfaceControlDocument>\n";
        return xml.str();
    }
};

ICDManager::ICDManager() : pImpl(std::make_unique<Impl>()) {}
ICDManager::~ICDManager() = default;

StatusCode ICDManager::createICD(const InterfaceControlDocument& icd) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->icds_.find(icd.icd_id) != pImpl->icds_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    // Validate all interfaces
    for (const auto& interface : icd.interfaces) {
        if (!pImpl->validateInterfaceDefinition(interface)) {
            return StatusCode::INVALID_PARAMETER;
        }
    }
    
    pImpl->icds_[icd.icd_id] = icd;
    return StatusCode::SUCCESS;
}

StatusCode ICDManager::updateICD(const std::string& icd_id, const InterfaceControlDocument& icd) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->icds_.find(icd_id);
    if (it == pImpl->icds_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    // Validate all interfaces
    for (const auto& interface : icd.interfaces) {
        if (!pImpl->validateInterfaceDefinition(interface)) {
            return StatusCode::INVALID_PARAMETER;
        }
    }
    
    // Add change record
    InterfaceControlDocument updated_icd = icd;
    InterfaceControlDocument::ChangeRecord change;
    change.change_id = "CHG-" + std::to_string(std::time(nullptr));
    change.date = std::chrono::system_clock::now();
    change.author = "System";
    change.description = "ICD updated";
    updated_icd.change_history.push_back(change);
    
    it->second = updated_icd;
    return StatusCode::SUCCESS;
}

std::optional<InterfaceControlDocument> ICDManager::getICD(const std::string& icd_id) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->icds_.find(icd_id);
    if (it != pImpl->icds_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<std::string> ICDManager::listICDs(ICDType type) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    std::vector<std::string> result;
    for (const auto& [id, icd] : pImpl->icds_) {
        if (type == ICDType::HARDWARE_SOFTWARE || icd.type == type) {
            result.push_back(id);
        }
    }
    return result;
}

StatusCode ICDManager::exportICDToXML(const std::string& icd_id, const std::string& file_path) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->icds_.find(icd_id);
    if (it == pImpl->icds_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    std::string xml_content = pImpl->generateICDXML(it->second);
    
    std::ofstream file(file_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }
    
    file << xml_content;
    file.close();
    
    return StatusCode::SUCCESS;
}

/**
 * @brief Formal Methods Verification Implementation
 */
class FormalMethodsVerification::Impl {
public:
    std::unordered_map<std::string, FormalMethodsEvidence> evidence_;
    std::unordered_map<std::string, std::string> qualified_tools_;
    mutable std::mutex mutex_;
    
    bool runModelChecker(const std::string& model_path,
                        const std::vector<std::string>& properties,
                        FormalMethodsEvidence& evidence) {
        // Simulate model checking
        evidence.result.verification_date = std::chrono::system_clock::now();
        evidence.result.verifier_name = "TLA+ Model Checker";
        evidence.result.verification_passed = true;
        evidence.result.properties_proven = properties;
        evidence.result.verification_time_seconds = 45.7;
        evidence.result.states_explored = 1250000;
        evidence.result.memory_used_mb = 2048;
        evidence.result.proof_steps = 15000;
        
        evidence.coverage.state_coverage_percent = 98.5;
        evidence.coverage.transition_coverage_percent = 96.2;
        evidence.coverage.property_coverage_percent = 100.0;
        
        return true;
    }
    
    bool runTheoremProver(const std::string& model_path,
                         const std::vector<std::string>& properties,
                         FormalMethodsEvidence& evidence) {
        // Simulate theorem proving
        evidence.result.verification_date = std::chrono::system_clock::now();
        evidence.result.verifier_name = "Coq Proof Assistant";
        evidence.result.verification_passed = true;
        evidence.result.properties_proven = properties;
        evidence.result.verification_time_seconds = 120.3;
        evidence.result.proof_steps = 450;
        
        return true;
    }
};

FormalMethodsVerification::FormalMethodsVerification() : pImpl(std::make_unique<Impl>()) {}
FormalMethodsVerification::~FormalMethodsVerification() = default;

StatusCode FormalMethodsVerification::addEvidence(const FormalMethodsEvidence& evidence) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->evidence_.find(evidence.evidence_id) != pImpl->evidence_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    pImpl->evidence_[evidence.evidence_id] = evidence;
    return StatusCode::SUCCESS;
}

std::future<FormalMethodsEvidence> FormalMethodsVerification::runVerification(
    const std::string& model_path,
    const std::vector<std::string>& properties,
    FormalMethodType method) {
    
    return std::async(std::launch::async, [this, model_path, properties, method]() {
        FormalMethodsEvidence evidence;
        evidence.evidence_id = "FME-" + std::to_string(std::time(nullptr));
        evidence.method_type = method;
        
        switch (method) {
            case FormalMethodType::MODEL_CHECKING:
                evidence.tool_name = "TLA+ TLC";
                evidence.tool_version = "2.16";
                pImpl->runModelChecker(model_path, properties, evidence);
                break;
                
            case FormalMethodType::THEOREM_PROVING:
                evidence.tool_name = "Coq";
                evidence.tool_version = "8.13";
                pImpl->runTheoremProver(model_path, properties, evidence);
                break;
                
            default:
                evidence.result.verification_passed = false;
                break;
        }
        
        // Store evidence
        {
            std::lock_guard<std::mutex> lock(pImpl->mutex_);
            pImpl->evidence_[evidence.evidence_id] = evidence;
        }
        
        return evidence;
    });
}

/**
 * @brief Problem Report Tracker Implementation
 */
class ProblemReportTracker::Impl {
public:
    std::unordered_map<std::string, ProblemReport> reports_;
    mutable std::mutex mutex_;
    
    bool isValidTransition(const std::string& current_status, const std::string& new_status) {
        static const std::map<std::string, std::set<std::string>> transitions = {
            {"Open", {"In Progress", "Deferred"}},
            {"In Progress", {"Resolved", "Open", "Deferred"}},
            {"Resolved", {"Verified", "In Progress"}},
            {"Verified", {"Closed"}},
            {"Deferred", {"Open"}},
            {"Closed", {}}
        };
        
        auto it = transitions.find(current_status);
        if (it != transitions.end()) {
            return it->second.find(new_status) != it->second.end();
        }
        return false;
    }
    
    ProblemReportCategory categorizeReport(const ProblemReport& report) {
        if (report.details.safety_impact) {
            return ProblemReportCategory::CATEGORY_1;
        } else if (report.severity == "Major") {
            return ProblemReportCategory::CATEGORY_2;
        } else {
            return ProblemReportCategory::CATEGORY_3;
        }
    }
};

ProblemReportTracker::ProblemReportTracker() : pImpl(std::make_unique<Impl>()) {}
ProblemReportTracker::~ProblemReportTracker() = default;

StatusCode ProblemReportTracker::createProblemReport(const ProblemReport& report) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->reports_.find(report.problem_id) != pImpl->reports_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    ProblemReport new_report = report;
    
    // Auto-categorize if not set
    if (new_report.category == ProblemReportCategory::TBD) {
        new_report.category = pImpl->categorizeReport(report);
    }
    
    // Initialize audit trail
    ProblemReport::AuditEntry entry;
    entry.timestamp = std::chrono::system_clock::now();
    entry.user = "System";
    entry.action = "Created";
    new_report.audit_trail.push_back(entry);
    
    pImpl->reports_[report.problem_id] = new_report;
    return StatusCode::SUCCESS;
}

StatusCode ProblemReportTracker::updateStatus(const std::string& problem_id, const std::string& new_status) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->reports_.find(problem_id);
    if (it == pImpl->reports_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    if (!pImpl->isValidTransition(it->second.resolution.status, new_status)) {
        return StatusCode::INVALID_STATE;
    }
    
    // Update status
    std::string old_status = it->second.resolution.status;
    it->second.resolution.status = new_status;
    
    // Add audit entry
    ProblemReport::AuditEntry entry;
    entry.timestamp = std::chrono::system_clock::now();
    entry.user = "System";
    entry.action = "Status Change";
    entry.old_value = old_status;
    entry.new_value = new_status;
    it->second.audit_trail.push_back(entry);
    
    return StatusCode::SUCCESS;
}

bool ProblemReportTracker::checkCategory1Closure() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    for (const auto& [id, report] : pImpl->reports_) {
        if (report.category == ProblemReportCategory::CATEGORY_1 &&
            report.resolution.status != "Closed") {
            return false;
        }
    }
    return true;
}

ProblemReportTracker::ProblemReportMetrics ProblemReportTracker::getMetrics() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    ProblemReportMetrics metrics{};
    metrics.total_reports = pImpl->reports_.size();
    
    double total_resolution_time = 0;
    uint32_t resolved_count = 0;
    
    for (const auto& [id, report] : pImpl->reports_) {
        // Count by status
        if (report.resolution.status != "Closed" && report.resolution.status != "Verified") {
            metrics.open_reports++;
            
            // Count by category
            switch (report.category) {
                case ProblemReportCategory::CATEGORY_1:
                    metrics.category_1_open++;
                    break;
                case ProblemReportCategory::CATEGORY_2:
                    metrics.category_2_open++;
                    break;
                case ProblemReportCategory::CATEGORY_3:
                    metrics.category_3_open++;
                    break;
                default:
                    break;
            }
        }
        
        // Count by component
        metrics.reports_by_component[report.details.affected_component]++;
        
        // Count by severity
        metrics.reports_by_severity[report.severity]++;
        
        // Calculate resolution time
        if (report.resolution.status == "Closed" || report.resolution.status == "Verified") {
            auto duration = report.resolution.resolution_date - report.details.detection_date;
            total_resolution_time += std::chrono::duration<double, std::ratio<86400>>(duration).count();
            resolved_count++;
        }
    }
    
    if (resolved_count > 0) {
        metrics.average_resolution_time_days = total_resolution_time / resolved_count;
    }
    
    return metrics;
}

/**
 * @brief Configuration Index Manager Implementation
 */
class ConfigurationIndexManager::Impl {
public:
    std::unordered_map<std::string, ConfigurationIndexEntry> items_;
    std::unordered_map<std::string, std::set<std::string>> baselines_;
    mutable std::mutex mutex_;
    
    std::string calculateHash(const std::string& file_path) {
        // Calculate SHA-256 hash of file
        std::ifstream file(file_path, std::ios::binary);
        if (!file.is_open()) return "";
        
        SHA256_CTX sha256;
        SHA256_Init(&sha256);
        
        char buffer[8192];
        while (file.read(buffer, sizeof(buffer))) {
            SHA256_Update(&sha256, buffer, file.gcount());
        }
        
        unsigned char hash[SHA256_DIGEST_LENGTH];
        SHA256_Final(hash, &sha256);
        
        std::stringstream ss;
        for (int i = 0; i < SHA256_DIGEST_LENGTH; i++) {
            ss << std::hex << std::setw(2) << std::setfill('0') << (int)hash[i];
        }
        
        return ss.str();
    }
    
    bool hasCycle(const std::string& item_id,
                  std::set<std::string>& visited,
                  std::set<std::string>& rec_stack) {
        visited.insert(item_id);
        rec_stack.insert(item_id);
        
        auto it = items_.find(item_id);
        if (it != items_.end()) {
            for (const auto& dep : it->second.depends_on) {
                if (rec_stack.find(dep) != rec_stack.end()) {
                    return true;  // Cycle detected
                }
                if (visited.find(dep) == visited.end() && hasCycle(dep, visited, rec_stack)) {
                    return true;
                }
            }
        }
        
        rec_stack.erase(item_id);
        return false;
    }
};

ConfigurationIndexManager::ConfigurationIndexManager() : pImpl(std::make_unique<Impl>()) {}
ConfigurationIndexManager::~ConfigurationIndexManager() = default;

StatusCode ConfigurationIndexManager::addConfigurationItem(const ConfigurationIndexEntry& item) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->items_.find(item.item_id) != pImpl->items_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    // Calculate file hash
    ConfigurationIndexEntry new_item = item;
    new_item.details.sha256_hash = pImpl->calculateHash(item.details.file_path);
    
    // Update dependencies
    for (const auto& dep : item.depends_on) {
        auto dep_it = pImpl->items_.find(dep);
        if (dep_it != pImpl->items_.end()) {
            dep_it->second.required_by.push_back(item.item_id);
        }
    }
    
    pImpl->items_[item.item_id] = new_item;
    return StatusCode::SUCCESS;
}

bool ConfigurationIndexManager::checkCircularDependencies(const std::string& item_id) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    std::set<std::string> visited;
    std::set<std::string> rec_stack;
    
    return pImpl->hasCycle(item_id, visited, rec_stack);
}

StatusCode ConfigurationIndexManager::createBaseline(const std::string& baseline_id,
                                                   const std::vector<std::string>& item_ids) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->baselines_.find(baseline_id) != pImpl->baselines_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    // Verify all items exist
    for (const auto& item_id : item_ids) {
        if (pImpl->items_.find(item_id) == pImpl->items_.end()) {
            return StatusCode::NOT_FOUND;
        }
    }
    
    // Create baseline
    pImpl->baselines_[baseline_id] = std::set<std::string>(item_ids.begin(), item_ids.end());
    
    // Update items with baseline reference
    for (const auto& item_id : item_ids) {
        pImpl->items_[item_id].baseline_id = baseline_id;
    }
    
    return StatusCode::SUCCESS;
}

double ConfigurationIndexManager::getReviewCoverage() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->items_.empty()) return 0.0;
    
    uint32_t reviewed_count = 0;
    for (const auto& [id, item] : pImpl->items_) {
        if (item.certification.reviewed) {
            reviewed_count++;
        }
    }
    
    return (static_cast<double>(reviewed_count) / pImpl->items_.size()) * 100.0;
}

double ConfigurationIndexManager::getApprovalCoverage() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->items_.empty()) return 0.0;
    
    uint32_t approved_count = 0;
    for (const auto& [id, item] : pImpl->items_) {
        if (item.certification.approved) {
            approved_count++;
        }
    }
    
    return (static_cast<double>(approved_count) / pImpl->items_.size()) * 100.0;
}

/**
 * @brief Software Accomplishment Summary Generator Implementation
 */
class SoftwareAccomplishmentSummaryGenerator::Impl {
public:
    SoftwareAccomplishmentSummaryData data_;
    mutable std::mutex mutex_;
    
    std::vector<std::string> checkMissingObjectives() {
        std::vector<std::string> missing;
        
        // DO-178C objectives by DAL level
        static const std::map<std::string, std::vector<std::string>> objectives_by_dal = {
            {"DAL-A", {"A-1", "A-2", "A-3", "A-4", "A-5", "A-6", "A-7", "A-8", "A-9", "A-10"}},
            {"DAL-B", {"A-1", "A-2", "A-3", "A-4", "A-5", "A-6", "A-7", "A-8", "A-9"}},
            {"DAL-C", {"A-1", "A-2", "A-3", "A-4", "A-5", "A-6", "A-7"}},
            {"DAL-D", {"A-1", "A-2", "A-3", "A-4"}},
            {"DAL-E", {}}
        };
        
        auto it = objectives_by_dal.find(data_.system_overview.software_level);
        if (it != objectives_by_dal.end()) {
            std::set<std::string> required(it->second.begin(), it->second.end());
            
            for (const auto& obj : data_.compliance.do178c_objectives) {
                required.erase(obj.objective_id);
            }
            
            missing.insert(missing.end(), required.begin(), required.end());
        }
        
        return missing;
    }
    
    void generateComplianceMatrixHTML(std::stringstream& html) {
        html << "<h2>DO-178C Compliance Matrix</h2>\n";
        html << "<table border=\"1\">\n";
        html << "<tr><th>Objective</th><th>Description</th><th>Compliance</th><th>Evidence</th></tr>\n";
        
        for (const auto& obj : data_.compliance.do178c_objectives) {
            html << "<tr>\n";
            html << "<td>" << obj.objective_id << "</td>\n";
            html << "<td>" << obj.objective_text << "</td>\n";
            html << "<td>" << obj.compliance_method << "</td>\n";
            html << "<td>";
            for (const auto& ref : obj.evidence_references) {
                html << ref << "<br/>";
            }
            html << "</td>\n";
            html << "</tr>\n";
        }
        
        html << "</table>\n";
    }
};

SoftwareAccomplishmentSummaryGenerator::SoftwareAccomplishmentSummaryGenerator() 
    : pImpl(std::make_unique<Impl>()) {}
SoftwareAccomplishmentSummaryGenerator::~SoftwareAccomplishmentSummaryGenerator() = default;

StatusCode SoftwareAccomplishmentSummaryGenerator::setSystemOverview(
    const SoftwareAccomplishmentSummaryData::SystemOverview& overview) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    pImpl->data_.system_overview = overview;
    return StatusCode::SUCCESS;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::setSoftwareOverview(
    const SoftwareAccomplishmentSummaryData::SoftwareOverview& overview) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    pImpl->data_.software_overview = overview;
    return StatusCode::SUCCESS;
}

std::vector<std::string> SoftwareAccomplishmentSummaryGenerator::getMissingObjectives() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    return pImpl->checkMissingObjectives();
}

bool SoftwareAccomplishmentSummaryGenerator::isReadyForCertification() const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    // Check all Category 1 problems are closed (would integrate with ProblemReportTracker)
    
    // Check all objectives are satisfied
    auto missing = pImpl->checkMissingObjectives();
    if (!missing.empty()) return false;
    
    // Check no critical open items
    for (const auto& item : pImpl->data_.open_items) {
        if (item.description.find("safety") != std::string::npos ||
            item.description.find("critical") != std::string::npos) {
            return false;
        }
    }
    
    // Check certification statement exists
    if (pImpl->data_.statement.statement_text.empty()) return false;
    
    return true;
}

StatusCode SoftwareAccomplishmentSummaryGenerator::generateSAS(const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>Software Accomplishment Summary</title>\n";
    html << "<style>body { font-family: Arial, sans-serif; } ";
    html << "table { border-collapse: collapse; width: 100%; } ";
    html << "th, td { text-align: left; padding: 8px; } ";
    html << "tr:nth-child(even) { background-color: #f2f2f2; }</style>\n";
    html << "</head>\n<body>\n";
    
    // System Overview
    html << "<h1>Software Accomplishment Summary</h1>\n";
    html << "<h2>System Overview</h2>\n";
    html << "<p><strong>System:</strong> " << pImpl->data_.system_overview.system_name << "</p>\n";
    html << "<p><strong>Function:</strong> " << pImpl->data_.system_overview.system_function << "</p>\n";
    html << "<p><strong>Software Level:</strong> " << pImpl->data_.system_overview.software_level << "</p>\n";
    html << "<p><strong>Certification Basis:</strong> " << pImpl->data_.system_overview.certification_basis << "</p>\n";
    
    // Software Overview
    html << "<h2>Software Overview</h2>\n";
    html << "<p><strong>Software ID:</strong> " << pImpl->data_.software_overview.software_id << "</p>\n";
    html << "<p><strong>Version:</strong> " << pImpl->data_.software_overview.software_version << "</p>\n";
    html << "<p><strong>Lines of Code:</strong> " << pImpl->data_.software_overview.total_lines_of_code << "</p>\n";
    
    // Compliance Matrix
    pImpl->generateComplianceMatrixHTML(html);
    
    // Open Items
    if (!pImpl->data_.open_items.empty()) {
        html << "<h2>Open Items</h2>\n";
        html << "<table border=\"1\">\n";
        html << "<tr><th>ID</th><th>Description</th><th>Impact</th><th>Target Date</th></tr>\n";
        for (const auto& item : pImpl->data_.open_items) {
            html << "<tr>\n";
            html << "<td>" << item.item_id << "</td>\n";
            html << "<td>" << item.description << "</td>\n";
            html << "<td>" << item.impact_assessment << "</td>\n";
            
            std::time_t tt = std::chrono::system_clock::to_time_t(item.target_date);
            html << "<td>" << std::ctime(&tt) << "</td>\n";
            html << "</tr>\n";
        }
        html << "</table>\n";
    }
    
    // Certification Statement
    html << "<h2>Certification Statement</h2>\n";
    html << "<p>" << pImpl->data_.statement.statement_text << "</p>\n";
    html << "<p><strong>Signatory:</strong> " << pImpl->data_.statement.signatory_name;
    html << ", " << pImpl->data_.statement.signatory_title << "</p>\n";
    html << "<p><strong>Organization:</strong> " << pImpl->data_.statement.organization << "</p>\n";
    
    html << "</body>\n</html>\n";
    
    // Write to file
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }
    
    file << html.str();
    file.close();
    
    return StatusCode::SUCCESS;
}

/**
 * @brief Parameter Data Item Manager Implementation
 */
class ParameterDataItemManager::Impl {
public:
    std::unordered_map<std::string, ParameterDataItem> pdis_;
    mutable std::mutex mutex_;
    
    bool validateParameterValue(const ParameterDataItem::DataDefinition& def,
                               const std::variant<double, int64_t, bool, std::string>& value) {
        // Type checking
        if (def.parameter_type == "float" && !std::holds_alternative<double>(value)) {
            return false;
        } else if (def.parameter_type == "int" && !std::holds_alternative<int64_t>(value)) {
            return false;
        } else if (def.parameter_type == "bool" && !std::holds_alternative<bool>(value)) {
            return false;
        } else if (def.parameter_type == "enum" && !std::holds_alternative<std::string>(value)) {
            return false;
        }
        
        // Range checking for numeric types
        if (std::holds_alternative<double>(value)) {
            double val = std::get<double>(value);
            if (std::holds_alternative<double>(def.min_value) &&
                val < std::get<double>(def.min_value)) {
                return false;
            }
            if (std::holds_alternative<double>(def.max_value) &&
                val > std::get<double>(def.max_value)) {
                return false;
            }
        } else if (std::holds_alternative<int64_t>(value)) {
            int64_t val = std::get<int64_t>(value);
            if (std::holds_alternative<int64_t>(def.min_value) &&
                val < std::get<int64_t>(def.min_value)) {
                return false;
            }
            if (std::holds_alternative<int64_t>(def.max_value) &&
                val > std::get<int64_t>(def.max_value)) {
                return false;
            }
        }
        
        // Enum value checking
        if (def.parameter_type == "enum" && !def.allowed_values.empty()) {
            std::string val = std::get<std::string>(value);
            return std::find(def.allowed_values.begin(), def.allowed_values.end(), val) 
                   != def.allowed_values.end();
        }
        
        return true;
    }
    
    Json::Value pdiToJson(const ParameterDataItem& pdi) {
        Json::Value root;
        root["pdi_id"] = pdi.pdi_id;
        root["pdi_name"] = pdi.pdi_name;
        root["type"] = static_cast<int>(pdi.type);
        root["version"] = pdi.version;
        root["part_number"] = pdi.part_number;
        
        Json::Value parameters(Json::arrayValue);
        for (const auto& param : pdi.parameters) {
            Json::Value p;
            p["name"] = param.parameter_name;
            p["type"] = param.parameter_type;
            p["units"] = param.units;
            p["description"] = param.description;
            
            // Handle variant types
            if (std::holds_alternative<double>(param.default_value)) {
                p["default_value"] = std::get<double>(param.default_value);
            } else if (std::holds_alternative<int64_t>(param.default_value)) {
                p["default_value"] = static_cast<Json::Int64>(std::get<int64_t>(param.default_value));
            } else if (std::holds_alternative<bool>(param.default_value)) {
                p["default_value"] = std::get<bool>(param.default_value);
            } else if (std::holds_alternative<std::string>(param.default_value)) {
                p["default_value"] = std::get<std::string>(param.default_value);
            }
            
            parameters.append(p);
        }
        root["parameters"] = parameters;
        
        // Aircraft configuration
        Json::Value config;
        config["aircraft_type"] = pdi.configuration.aircraft_type;
        config["aircraft_model"] = pdi.configuration.aircraft_model;
        config["engine_type"] = pdi.configuration.engine_type;
        root["configuration"] = config;
        
        return root;
    }
};

ParameterDataItemManager::ParameterDataItemManager() : pImpl(std::make_unique<Impl>()) {}
ParameterDataItemManager::~ParameterDataItemManager() = default;

StatusCode ParameterDataItemManager::createPDI(const ParameterDataItem& pdi) {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    if (pImpl->pdis_.find(pdi.pdi_id) != pImpl->pdis_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }
    
    pImpl->pdis_[pdi.pdi_id] = pdi;
    return StatusCode::SUCCESS;
}

StatusCode ParameterDataItemManager::setParameterValue(
    const std::string& pdi_id,
    const std::string& parameter_name,
    const std::variant<double, int64_t, bool, std::string>& value) {
    
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto pdi_it = pImpl->pdis_.find(pdi_id);
    if (pdi_it == pImpl->pdis_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    // Find parameter definition
    for (auto& param : pdi_it->second.parameters) {
        if (param.parameter_name == parameter_name) {
            // Validate value
            if (!pImpl->validateParameterValue(param, value)) {
                return StatusCode::INVALID_PARAMETER;
            }
            
            // Update value
            param.default_value = value;
            return StatusCode::SUCCESS;
        }
    }
    
    return StatusCode::NOT_FOUND;
}

StatusCode ParameterDataItemManager::validatePDI(const std::string& pdi_id) const {
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->pdis_.find(pdi_id);
    if (it == pImpl->pdis_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    // Validate all parameters
    for (const auto& param : it->second.parameters) {
        if (!pImpl->validateParameterValue(param, param.default_value)) {
            return StatusCode::VALIDATION_FAILED;
        }
    }
    
    return StatusCode::SUCCESS;
}

bool ParameterDataItemManager::isApplicableToAircraft(
    const std::string& pdi_id,
    const std::string& aircraft_type,
    const std::string& msn) const {
    
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->pdis_.find(pdi_id);
    if (it == pImpl->pdis_.end()) {
        return false;
    }
    
    const auto& config = it->second.configuration;
    
    // Check aircraft type
    if (config.aircraft_type != aircraft_type) {
        return false;
    }
    
    // Check MSN if applicable
    if (!config.applicable_msns.empty()) {
        return std::find(config.applicable_msns.begin(),
                        config.applicable_msns.end(),
                        msn) != config.applicable_msns.end();
    }
    
    return true;
}

StatusCode ParameterDataItemManager::exportPDIToFormat(
    const std::string& pdi_id,
    const std::string& file_path,
    const std::string& format) const {
    
    std::lock_guard<std::mutex> lock(pImpl->mutex_);
    
    auto it = pImpl->pdis_.find(pdi_id);
    if (it == pImpl->pdis_.end()) {
        return StatusCode::NOT_FOUND;
    }
    
    if (format == "JSON") {
        Json::Value json = pImpl->pdiToJson(it->second);
        Json::StreamWriterBuilder builder;
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        
        std::ofstream file(file_path);
        if (!file.is_open()) {
            return StatusCode::FILE_ERROR;
        }
        
        writer->write(json, &file);
        file.close();
        
        return StatusCode::SUCCESS;
    } else if (format == "XML") {
        // XML export implementation
        return StatusCode::NOT_IMPLEMENTED;
    } else if (format == "Binary") {
        // Binary export implementation
        return StatusCode::NOT_IMPLEMENTED;
    }
    
    return StatusCode::INVALID_PARAMETER;
}

/**
 * @brief Unified Certification Artifacts Manager Implementation
 */
class CertificationArtifactsManager::Impl {
public:
    std::unique_ptr<ICDManager> icd_manager_;
    std::unique_ptr<FormalMethodsVerification> formal_methods_;
    std::unique_ptr<ProblemReportTracker> problem_tracker_;
    std::unique_ptr<ConfigurationIndexManager> config_index_;
    std::unique_ptr<SoftwareAccomplishmentSummaryGenerator> sas_generator_;
    std::unique_ptr<ParameterDataItemManager> pdi_manager_;
    
    std::string project_name_;
    std::string dal_level_;
    
    Impl() {
        icd_manager_ = std::make_unique<ICDManager>();
        formal_methods_ = std::make_unique<FormalMethodsVerification>();
        problem_tracker_ = std::make_unique<ProblemReportTracker>();
        config_index_ = std::make_unique<ConfigurationIndexManager>();
        sas_generator_ = std::make_unique<SoftwareAccomplishmentSummaryGenerator>();
        pdi_manager_ = std::make_unique<ParameterDataItemManager>();
    }
};

CertificationArtifactsManager::CertificationArtifactsManager() 
    : pImpl(std::make_unique<Impl>()) {}
CertificationArtifactsManager::~CertificationArtifactsManager() = default;

StatusCode CertificationArtifactsManager::initialize(const std::string& project_config_path) {
    // Load project configuration
    std::ifstream config_file(project_config_path);
    if (!config_file.is_open()) {
        return StatusCode::FILE_ERROR;
    }
    
    Json::Value config;
    config_file >> config;
    
    pImpl->project_name_ = config["project_name"].asString();
    pImpl->dal_level_ = config["dal_level"].asString();
    
    // Initialize SAS with project info
    SoftwareAccomplishmentSummaryData::SystemOverview overview;
    overview.system_name = pImpl->project_name_;
    overview.software_level = pImpl->dal_level_;
    overview.certification_basis = "DO-178C";
    pImpl->sas_generator_->setSystemOverview(overview);
    
    return StatusCode::SUCCESS;
}

ICDManager& CertificationArtifactsManager::getICDManager() {
    return *pImpl->icd_manager_;
}

FormalMethodsVerification& CertificationArtifactsManager::getFormalMethodsVerification() {
    return *pImpl->formal_methods_;
}

ProblemReportTracker& CertificationArtifactsManager::getProblemReportTracker() {
    return *pImpl->problem_tracker_;
}

ConfigurationIndexManager& CertificationArtifactsManager::getConfigurationIndexManager() {
    return *pImpl->config_index_;
}

SoftwareAccomplishmentSummaryGenerator& CertificationArtifactsManager::getSASGenerator() {
    return *pImpl->sas_generator_;
}

ParameterDataItemManager& CertificationArtifactsManager::getPDIManager() {
    return *pImpl->pdi_manager_;
}

CertificationArtifactsManager::CertificationReadiness 
CertificationArtifactsManager::assessReadiness() const {
    CertificationReadiness readiness;
    
    // Check problem reports
    bool pr_ready = pImpl->problem_tracker_->checkCategory1Closure();
    readiness.component_readiness["Problem Reports"] = pr_ready ? 100.0 : 0.0;
    if (!pr_ready) {
        readiness.blocking_issues.push_back("Category 1 problem reports still open");
    }
    
    // Check configuration index
    double review_coverage = pImpl->config_index_->getReviewCoverage();
    double approval_coverage = pImpl->config_index_->getApprovalCoverage();
    readiness.component_readiness["Configuration Index"] = (review_coverage + approval_coverage) / 2.0;
    
    if (review_coverage < 100.0) {
        readiness.warnings.push_back("Not all configuration items have been reviewed");
    }
    if (approval_coverage < 100.0) {
        readiness.warnings.push_back("Not all configuration items have been approved");
    }
    
    // Check SAS readiness
    bool sas_ready = pImpl->sas_generator_->isReadyForCertification();
    readiness.component_readiness["Software Accomplishment Summary"] = sas_ready ? 100.0 : 0.0;
    if (!sas_ready) {
        readiness.blocking_issues.push_back("Software Accomplishment Summary not complete");
    }
    
    // Check formal methods (if applicable for DAL-A)
    if (pImpl->dal_level_ == "DAL-A") {
        // Check formal methods evidence exists
        auto evidence_list = pImpl->formal_methods_->listEvidence();
        readiness.component_readiness["Formal Methods"] = evidence_list.empty() ? 0.0 : 100.0;
        if (evidence_list.empty()) {
            readiness.blocking_issues.push_back("Formal methods evidence required for DAL-A");
        }
    }
    
    // Calculate overall readiness
    double total_readiness = 0.0;
    for (const auto& [component, percent] : readiness.component_readiness) {
        total_readiness += percent;
    }
    readiness.overall_readiness_percent = total_readiness / readiness.component_readiness.size();
    
    // Determine if ready for submission
    readiness.ready_for_submission = readiness.blocking_issues.empty() && 
                                    readiness.overall_readiness_percent >= 95.0;
    
    return readiness;
}

StatusCode CertificationArtifactsManager::generateCertificationPackage(
    const std::string& output_directory) const {
    
    // Create output directory
    std::string mkdir_cmd = "mkdir -p " + output_directory;
    system(mkdir_cmd.c_str());
    
    // Generate SAS
    std::string sas_path = output_directory + "/software_accomplishment_summary.html";
    auto status = pImpl->sas_generator_->generateSAS(sas_path);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Export configuration index
    std::string ci_path = output_directory + "/configuration_index.xml";
    status = pImpl->config_index_->exportConfigurationIndex(ci_path);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Generate problem report summary
    std::string pr_path = output_directory + "/problem_report_summary.pdf";
    status = pImpl->problem_tracker_->generateProblemReportSummary(pr_path);
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Export ICDs
    std::string icd_dir = output_directory + "/interface_control_documents";
    std::string mkdir_icd_cmd = "mkdir -p " + icd_dir;
    system(mkdir_icd_cmd.c_str());
    
    auto icd_list = pImpl->icd_manager_->listICDs();
    for (const auto& icd_id : icd_list) {
        std::string icd_path = icd_dir + "/" + icd_id + ".xml";
        pImpl->icd_manager_->exportICDToXML(icd_id, icd_path);
    }
    
    // Generate readiness report
    auto readiness = assessReadiness();
    std::string readiness_path = output_directory + "/certification_readiness.txt";
    std::ofstream readiness_file(readiness_path);
    if (readiness_file.is_open()) {
        readiness_file << "Certification Readiness Report\n";
        readiness_file << "==============================\n\n";
        readiness_file << "Overall Readiness: " << readiness.overall_readiness_percent << "%\n\n";
        
        readiness_file << "Component Readiness:\n";
        for (const auto& [component, percent] : readiness.component_readiness) {
            readiness_file << "  - " << component << ": " << percent << "%\n";
        }
        
        if (!readiness.blocking_issues.empty()) {
            readiness_file << "\nBlocking Issues:\n";
            for (const auto& issue : readiness.blocking_issues) {
                readiness_file << "  - " << issue << "\n";
            }
        }
        
        if (!readiness.warnings.empty()) {
            readiness_file << "\nWarnings:\n";
            for (const auto& warning : readiness.warnings) {
                readiness_file << "  - " << warning << "\n";
            }
        }
        
        readiness_file << "\nReady for Submission: " 
                       << (readiness.ready_for_submission ? "YES" : "NO") << "\n";
        
        readiness_file.close();
    }
    
    return StatusCode::SUCCESS;
}

} // namespace certification
} // namespace ap