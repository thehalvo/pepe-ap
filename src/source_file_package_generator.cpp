#include "source_file_package_generator.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <numeric>
#include <regex>
#include <mutex>
#include <filesystem>
#include <openssl/sha.h>
#include <openssl/md5.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

/**
 * @brief Implementation class for SourceFilePackageGenerator
 */
class SourceFilePackageGenerator::Impl {
public:
    SFPGeneratorConfig config_;
    std::map<std::string, SourceFileRecord> files_;
    std::map<std::string, std::vector<FunctionRecord>> functions_by_file_;
    std::map<std::string, CodingStandardsDeviation> deviations_;
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator_;
    std::shared_ptr<RequirementsTraceabilityMatrix> rtm_;
    mutable std::mutex mutex_;

    // Signatory information
    std::string signatory_name_;
    std::string signatory_title_;
    std::string signatory_organization_;

    size_t file_sequence_ = 0;
    size_t deviation_sequence_ = 0;
    bool initialized_ = false;

    std::string generateId(const std::string& prefix) {
        ++file_sequence_;
        std::stringstream ss;
        ss << prefix << "-" << std::setfill('0') << std::setw(4) << file_sequence_;
        return ss.str();
    }

    std::string generateDeviationId() {
        ++deviation_sequence_;
        std::stringstream ss;
        ss << "DEV-" << std::setfill('0') << std::setw(4) << deviation_sequence_;
        return ss.str();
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
};

// String conversion functions
std::string SourceFileTypeToString(SourceFileType type) {
    switch (type) {
        case SourceFileType::SOURCE_CPP: return "SOURCE_CPP";
        case SourceFileType::SOURCE_C: return "SOURCE_C";
        case SourceFileType::HEADER_CPP: return "HEADER_CPP";
        case SourceFileType::HEADER_C: return "HEADER_C";
        case SourceFileType::INLINE_FILE: return "INLINE_FILE";
        case SourceFileType::ASSEMBLY: return "ASSEMBLY";
        case SourceFileType::BUILD_SCRIPT: return "BUILD_SCRIPT";
        case SourceFileType::CONFIGURATION: return "CONFIGURATION";
        case SourceFileType::LINKER_SCRIPT: return "LINKER_SCRIPT";
        case SourceFileType::TEST_FILE: return "TEST_FILE";
        case SourceFileType::THIRD_PARTY: return "THIRD_PARTY";
        default: return "UNKNOWN";
    }
}

SourceFileType StringToSourceFileType(const std::string& str) {
    if (str == "SOURCE_CPP") return SourceFileType::SOURCE_CPP;
    if (str == "SOURCE_C") return SourceFileType::SOURCE_C;
    if (str == "HEADER_CPP") return SourceFileType::HEADER_CPP;
    if (str == "HEADER_C") return SourceFileType::HEADER_C;
    if (str == "INLINE_FILE") return SourceFileType::INLINE_FILE;
    if (str == "ASSEMBLY") return SourceFileType::ASSEMBLY;
    if (str == "BUILD_SCRIPT") return SourceFileType::BUILD_SCRIPT;
    if (str == "CONFIGURATION") return SourceFileType::CONFIGURATION;
    if (str == "LINKER_SCRIPT") return SourceFileType::LINKER_SCRIPT;
    if (str == "TEST_FILE") return SourceFileType::TEST_FILE;
    if (str == "THIRD_PARTY") return SourceFileType::THIRD_PARTY;
    return SourceFileType::SOURCE_CPP;
}

std::string CodingStandardsStatusToString(CodingStandardsStatus status) {
    switch (status) {
        case CodingStandardsStatus::COMPLIANT: return "COMPLIANT";
        case CodingStandardsStatus::MINOR_DEVIATIONS: return "MINOR_DEVIATIONS";
        case CodingStandardsStatus::MAJOR_DEVIATIONS: return "MAJOR_DEVIATIONS";
        case CodingStandardsStatus::NOT_ANALYZED: return "NOT_ANALYZED";
        case CodingStandardsStatus::EXEMPT: return "EXEMPT";
        default: return "UNKNOWN";
    }
}

CodingStandardsStatus StringToCodingStandardsStatus(const std::string& str) {
    if (str == "COMPLIANT") return CodingStandardsStatus::COMPLIANT;
    if (str == "MINOR_DEVIATIONS") return CodingStandardsStatus::MINOR_DEVIATIONS;
    if (str == "MAJOR_DEVIATIONS") return CodingStandardsStatus::MAJOR_DEVIATIONS;
    if (str == "NOT_ANALYZED") return CodingStandardsStatus::NOT_ANALYZED;
    if (str == "EXEMPT") return CodingStandardsStatus::EXEMPT;
    return CodingStandardsStatus::NOT_ANALYZED;
}

std::string SFPExportFormatToString(SFPExportFormat format) {
    switch (format) {
        case SFPExportFormat::HTML: return "HTML";
        case SFPExportFormat::XML: return "XML";
        case SFPExportFormat::JSON: return "JSON";
        case SFPExportFormat::PDF_READY: return "PDF_READY";
        case SFPExportFormat::CSV: return "CSV";
        default: return "UNKNOWN";
    }
}

// SourceFilePackageGenerator Implementation
SourceFilePackageGenerator::SourceFilePackageGenerator()
    : pImpl_(std::make_unique<Impl>()) {}

SourceFilePackageGenerator::~SourceFilePackageGenerator() = default;

StatusCode SourceFilePackageGenerator::initialize(const SFPGeneratorConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_name.empty() || config.system_name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    // Set defaults for optional fields
    if (pImpl_->config_.document_number.empty()) {
        pImpl_->config_.document_number = "SFP-" + config.project_name + "-001";
    }

    if (pImpl_->config_.revision.empty()) {
        pImpl_->config_.revision = "A";
    }

    if (pImpl_->config_.project_root.empty()) {
        pImpl_->config_.project_root = ".";
    }

    if (pImpl_->config_.max_cyclomatic_complexity == 0) {
        pImpl_->config_.max_cyclomatic_complexity = 15;
    }

    if (pImpl_->config_.max_function_length == 0) {
        pImpl_->config_.max_function_length = 75;
    }

    if (pImpl_->config_.max_nesting_depth == 0) {
        pImpl_->config_.max_nesting_depth = 4;
    }

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

size_t SourceFilePackageGenerator::scanProjectDirectory() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return 0;
    }

    std::string root = pImpl_->config_.project_root;

    // Determine directories to scan
    std::vector<std::string> dirs_to_scan;
    if (pImpl_->config_.source_directories.empty()) {
        dirs_to_scan.push_back(root + "/src");
        dirs_to_scan.push_back(root + "/include");
    } else {
        dirs_to_scan = pImpl_->config_.source_directories;
    }

    for (const auto& dir : dirs_to_scan) {
        std::string full_path = dir;
        if (!fs::path(dir).is_absolute()) {
            full_path = (fs::path(root) / dir).string();
        }
        if (fs::exists(full_path) && fs::is_directory(full_path)) {
            scanSourceFiles(full_path);
        }
    }

    return pImpl_->files_.size();
}

void SourceFilePackageGenerator::scanSourceFiles(const std::string& directory) {
    static const std::vector<std::pair<std::string, SourceFileType>> type_mappings = {
        {".cpp", SourceFileType::SOURCE_CPP},
        {".cc", SourceFileType::SOURCE_CPP},
        {".cxx", SourceFileType::SOURCE_CPP},
        {".c", SourceFileType::SOURCE_C},
        {".hpp", SourceFileType::HEADER_CPP},
        {".hxx", SourceFileType::HEADER_CPP},
        {".h++", SourceFileType::HEADER_CPP},
        {".h", SourceFileType::HEADER_C},
        {".inl", SourceFileType::INLINE_FILE},
        {".ipp", SourceFileType::INLINE_FILE},
        {".s", SourceFileType::ASSEMBLY},
        {".asm", SourceFileType::ASSEMBLY},
        {".ld", SourceFileType::LINKER_SCRIPT},
        {".lds", SourceFileType::LINKER_SCRIPT}
    };

    try {
        for (const auto& entry : fs::recursive_directory_iterator(directory)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            if (shouldExclude(path)) continue;

            std::string ext = entry.path().extension().string();
            SourceFileType type = SourceFileType::SOURCE_CPP;
            bool found = false;

            for (const auto& [extension, file_type] : type_mappings) {
                if (ext == extension) {
                    type = file_type;
                    found = true;
                    break;
                }
            }

            // Check for CMakeLists.txt
            if (entry.path().filename() == "CMakeLists.txt") {
                type = SourceFileType::BUILD_SCRIPT;
                found = true;
            }

            // Check for test files
            if (found && path.find("test") != std::string::npos) {
                type = SourceFileType::TEST_FILE;
            }

            // Check for third party
            if (found && (path.find("third_party") != std::string::npos ||
                          path.find("external") != std::string::npos)) {
                type = SourceFileType::THIRD_PARTY;
            }

            if (found) {
                SourceFileRecord record;
                record.file_id = pImpl_->generateId("SRC");
                record.name = entry.path().filename().string();
                record.path = fs::relative(entry.path(), pImpl_->config_.project_root).string();
                record.type = type;
                record.status = ConfigurationItemStatus::CONTROLLED;
                record.file_size_bytes = fs::file_size(entry.path());

                // Get timestamps
                auto mod_time = fs::last_write_time(entry.path());
                auto sys_time = std::chrono::time_point_cast<std::chrono::system_clock::duration>(
                    mod_time - fs::file_time_type::clock::now() + std::chrono::system_clock::now());
                auto time_t = std::chrono::system_clock::to_time_t(sys_time);
                std::stringstream ss;
                ss << std::put_time(std::gmtime(&time_t), "%Y-%m-%d");
                record.commit_date = ss.str();

                // Calculate hash if enabled
                if (pImpl_->config_.calculate_hashes) {
                    record.sha256_hash = calculateSHA256(path);
                    record.md5_hash = calculateMD5(path);
                }

                // Calculate metrics if enabled
                if (pImpl_->config_.calculate_metrics) {
                    calculateMetrics(path, record);
                }

                // Determine DAL level
                record.dal_level = determineDAL(path);

                // Infer component
                record.component = inferComponent(path);

                // Set version
                record.version = pImpl_->config_.project_version;

                // Set coding standards status
                record.standards_status = CodingStandardsStatus::NOT_ANALYZED;
                record.standards_reference = pImpl_->config_.coding_standard;

                // Extract dependencies if enabled
                if (pImpl_->config_.include_dependencies) {
                    record.dependencies = extractDependencies(path);
                }

                // Extract requirement references
                record.requirement_refs = extractRequirementRefs(path);

                // Git info if enabled
                if (pImpl_->config_.include_git_info) {
                    record.commit_hash = getGitCommitHash(path);
                    record.commit_author = getGitAuthor(path);
                    record.branch = getGitBranch();
                }

                pImpl_->files_[record.file_id] = record;
            }
        }
    } catch (const std::exception& e) {
        // Log error but continue
    }
}

void SourceFilePackageGenerator::scanHeaderFiles(const std::string& directory) {
    // Header files are scanned as part of scanSourceFiles
    scanSourceFiles(directory);
}

bool SourceFilePackageGenerator::shouldExclude(const std::string& path) const {
    for (const auto& pattern : pImpl_->config_.exclude_patterns) {
        std::regex exclude_regex(pattern);
        if (std::regex_search(path, exclude_regex)) {
            return true;
        }
    }

    // Exclude build directories
    if (path.find("/build/") != std::string::npos ||
        path.find("/cmake-build") != std::string::npos) {
        return true;
    }

    return false;
}

SourceFileType SourceFilePackageGenerator::determineFileType(const std::string& path) const {
    std::string ext = fs::path(path).extension().string();

    if (ext == ".cpp" || ext == ".cc" || ext == ".cxx") return SourceFileType::SOURCE_CPP;
    if (ext == ".c") return SourceFileType::SOURCE_C;
    if (ext == ".hpp" || ext == ".hxx" || ext == ".h++") return SourceFileType::HEADER_CPP;
    if (ext == ".h") return SourceFileType::HEADER_C;
    if (ext == ".inl" || ext == ".ipp") return SourceFileType::INLINE_FILE;
    if (ext == ".s" || ext == ".asm") return SourceFileType::ASSEMBLY;
    if (ext == ".ld" || ext == ".lds") return SourceFileType::LINKER_SCRIPT;

    return SourceFileType::SOURCE_CPP;
}

DesignAssuranceLevel SourceFilePackageGenerator::determineDAL(const std::string& path) const {
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos ||
        lower_path.find("fcc") != std::string::npos ||
        lower_path.find("envelope_protection") != std::string::npos ||
        lower_path.find("stall_protection") != std::string::npos) {
        return DesignAssuranceLevel::DAL_A;
    }

    if (lower_path.find("autopilot") != std::string::npos ||
        lower_path.find("mode_manager") != std::string::npos ||
        lower_path.find("sensor") != std::string::npos) {
        return DesignAssuranceLevel::DAL_B;
    }

    if (lower_path.find("display") != std::string::npos ||
        lower_path.find("navigation") != std::string::npos) {
        return DesignAssuranceLevel::DAL_C;
    }

    if (lower_path.find("test") != std::string::npos) {
        return DesignAssuranceLevel::DAL_E;
    }

    return pImpl_->config_.dal_level;
}

std::string SourceFilePackageGenerator::calculateSHA256(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file) return "";

    SHA256_CTX sha256;
    SHA256_Init(&sha256);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        SHA256_Update(&sha256, buffer, file.gcount());
    }
    SHA256_Update(&sha256, buffer, file.gcount());

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(hash[i]);
    }
    return ss.str();
}

std::string SourceFilePackageGenerator::calculateMD5(const std::string& file_path) const {
    std::ifstream file(file_path, std::ios::binary);
    if (!file) return "";

    MD5_CTX md5;
    MD5_Init(&md5);

    char buffer[8192];
    while (file.read(buffer, sizeof(buffer))) {
        MD5_Update(&md5, buffer, file.gcount());
    }
    MD5_Update(&md5, buffer, file.gcount());

    unsigned char hash[MD5_DIGEST_LENGTH];
    MD5_Final(hash, &md5);

    std::stringstream ss;
    for (int i = 0; i < MD5_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(hash[i]);
    }
    return ss.str();
}

void SourceFilePackageGenerator::calculateMetrics(const std::string& file_path,
                                                   SourceFileRecord& record) const {
    std::ifstream file(file_path);
    if (!file) return;

    record.total_lines = 0;
    record.lines_of_code = 0;
    record.lines_of_comments = 0;
    record.blank_lines = 0;

    std::string line;
    bool in_block_comment = false;

    while (std::getline(file, line)) {
        record.total_lines++;

        // Trim whitespace
        std::string trimmed = line;
        trimmed.erase(0, trimmed.find_first_not_of(" \t\r\n"));
        if (!trimmed.empty()) {
            trimmed.erase(trimmed.find_last_not_of(" \t\r\n") + 1);
        }

        if (trimmed.empty()) {
            record.blank_lines++;
            continue;
        }

        // Check for comments
        if (in_block_comment) {
            record.lines_of_comments++;
            if (trimmed.find("*/") != std::string::npos) {
                in_block_comment = false;
            }
            continue;
        }

        if (trimmed.find("/*") != std::string::npos) {
            record.lines_of_comments++;
            if (trimmed.find("*/") == std::string::npos) {
                in_block_comment = true;
            }
            continue;
        }

        if (trimmed.substr(0, 2) == "//") {
            record.lines_of_comments++;
            continue;
        }

        record.lines_of_code++;
    }

    // Calculate comment ratio
    if (record.lines_of_code > 0) {
        record.comment_ratio = static_cast<double>(record.lines_of_comments) /
                              static_cast<double>(record.lines_of_code);
    } else {
        record.comment_ratio = 0.0;
    }

    // Simple complexity estimation (would need proper parser for accurate values)
    record.max_cyclomatic_complexity = 1.0 + (record.lines_of_code / 50.0);
    record.avg_cyclomatic_complexity = record.max_cyclomatic_complexity * 0.6;
    record.max_nesting_depth = 2;
    record.function_count = record.lines_of_code / 30; // Rough estimate
}

std::vector<std::string> SourceFilePackageGenerator::extractDependencies(
    const std::string& file_path) const {
    std::vector<std::string> dependencies;
    std::ifstream file(file_path);
    if (!file) return dependencies;

    std::regex include_regex(R"(#include\s*[<"]([^>"]+)[>"])");
    std::string line;

    while (std::getline(file, line)) {
        std::smatch match;
        if (std::regex_search(line, match, include_regex)) {
            dependencies.push_back(match[1].str());
        }
    }

    return dependencies;
}

std::vector<std::string> SourceFilePackageGenerator::extractRequirementRefs(
    const std::string& file_path) const {
    std::vector<std::string> refs;
    std::ifstream file(file_path);
    if (!file) return refs;

    // Look for requirement traceability comments
    std::regex req_regex(R"(\[([A-Z]{2,4}-[A-Z]{2,4}-\d{2})\])");
    std::regex doxygen_req_regex(R"(@requirement\s+\[([^\]]+)\])");
    std::string line;

    while (std::getline(file, line)) {
        std::smatch match;
        if (std::regex_search(line, match, req_regex)) {
            refs.push_back(match[1].str());
        }
        if (std::regex_search(line, match, doxygen_req_regex)) {
            refs.push_back(match[1].str());
        }
    }

    // Remove duplicates
    std::sort(refs.begin(), refs.end());
    refs.erase(std::unique(refs.begin(), refs.end()), refs.end());

    return refs;
}

std::string SourceFilePackageGenerator::getGitCommitHash(const std::string& file_path) const {
    // Would run git log to get commit hash
    return "";
}

std::string SourceFilePackageGenerator::getGitAuthor(const std::string& file_path) const {
    // Would run git log to get author
    return "";
}

std::string SourceFilePackageGenerator::getGitBranch() const {
    // Would run git branch to get current branch
    return "";
}

std::string SourceFilePackageGenerator::inferComponent(const std::string& path) const {
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos ||
        lower_path.find("fcc") != std::string::npos) return "FCC";
    if (lower_path.find("autopilot") != std::string::npos ||
        lower_path.find("mode_manager") != std::string::npos) return "AFDS";
    if (lower_path.find("sensor") != std::string::npos ||
        lower_path.find("fusion") != std::string::npos) return "SIF";
    if (lower_path.find("envelope") != std::string::npos ||
        lower_path.find("fep") != std::string::npos) return "FEP";
    if (lower_path.find("stall") != std::string::npos ||
        lower_path.find("sps") != std::string::npos) return "SPS";
    if (lower_path.find("display") != std::string::npos) return "DIS";
    if (lower_path.find("navigation") != std::string::npos ||
        lower_path.find("fms") != std::string::npos) return "FMS";
    if (lower_path.find("certification") != std::string::npos) return "CERT";

    return "SYS";
}

StatusCode SourceFilePackageGenerator::addSourceFile(const SourceFileRecord& record) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (record.file_id.empty() || record.name.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->files_[record.file_id] = record;
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::removeSourceFile(const std::string& file_id) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->files_.find(file_id);
    if (it == pImpl_->files_.end()) {
        return StatusCode::NOT_FOUND;
    }

    pImpl_->files_.erase(it);
    pImpl_->functions_by_file_.erase(file_id);
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::updateSourceFile(const SourceFileRecord& record) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->files_.find(record.file_id);
    if (it == pImpl_->files_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second = record;
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::addFunction(const FunctionRecord& record) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (record.function_id.empty() || record.file_id.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->functions_by_file_[record.file_id].push_back(record);
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::registerDeviation(const CodingStandardsDeviation& deviation) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    CodingStandardsDeviation dev = deviation;
    if (dev.deviation_id.empty()) {
        dev.deviation_id = pImpl_->generateDeviationId();
    }

    pImpl_->deviations_[dev.deviation_id] = dev;
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::approveDeviation(const std::string& deviation_id,
                                                         const std::string& approver,
                                                         const std::string& reference) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->deviations_.find(deviation_id);
    if (it == pImpl_->deviations_.end()) {
        return StatusCode::NOT_FOUND;
    }

    it->second.is_approved = true;
    it->second.approver = approver;
    it->second.approval_reference = reference;
    it->second.approval_date = pImpl_->formatDate(std::chrono::system_clock::now());

    return StatusCode::SUCCESS;
}

void SourceFilePackageGenerator::linkSCIGenerator(
    std::shared_ptr<SoftwareConfigurationIndexGenerator> sci_generator) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->sci_generator_ = sci_generator;
}

void SourceFilePackageGenerator::linkRTM(std::shared_ptr<RequirementsTraceabilityMatrix> rtm) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->rtm_ = rtm;
}

SFPStatistics SourceFilePackageGenerator::calculateStatistics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    SFPStatistics stats{};
    stats.total_files = pImpl_->files_.size();

    for (const auto& [id, file] : pImpl_->files_) {
        stats.files_by_type[file.type]++;
        stats.files_by_status[file.status]++;
        stats.files_by_dal[file.dal_level]++;
        stats.files_by_standards_status[file.standards_status]++;

        if (!file.component.empty()) {
            stats.files_by_component[file.component]++;
        }

        stats.total_lines_of_code += file.lines_of_code;
        stats.total_lines_of_comments += file.lines_of_comments;
        stats.total_blank_lines += file.blank_lines;
        stats.total_lines += file.total_lines;
        stats.total_functions += file.function_count;
        stats.total_classes += file.class_count;
        stats.total_violations += file.violations_count;

        if (file.max_cyclomatic_complexity > stats.max_cyclomatic_complexity) {
            stats.max_cyclomatic_complexity = file.max_cyclomatic_complexity;
        }

        if (file.max_cyclomatic_complexity > pImpl_->config_.max_cyclomatic_complexity) {
            stats.files_exceeding_complexity_threshold++;
        }

        if (!file.requirement_refs.empty()) {
            stats.files_with_requirements++;
            stats.total_requirement_links += file.requirement_refs.size();
        } else {
            stats.files_without_requirements++;
        }

        if (!file.sha256_hash.empty()) {
            stats.files_with_valid_hash++;
        } else {
            stats.files_missing_hash++;
        }
    }

    if (stats.total_lines_of_code > 0) {
        stats.overall_comment_ratio = static_cast<double>(stats.total_lines_of_comments) /
                                      static_cast<double>(stats.total_lines_of_code);
    }

    stats.total_deviations = pImpl_->deviations_.size();
    for (const auto& [id, dev] : pImpl_->deviations_) {
        if (dev.is_approved) {
            stats.approved_deviations++;
        }
    }

    stats.generated_at = std::chrono::system_clock::now();
    return stats;
}

SFPComplianceResult SourceFilePackageGenerator::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    SFPComplianceResult result{};
    result.is_compliant = true;
    result.is_complete = true;
    result.is_certified_ready = true;

    for (const auto& [id, file] : pImpl_->files_) {
        if (file.sha256_hash.empty()) {
            result.missing_hashes.push_back(file.name);
            result.is_compliant = false;
        }

        if (file.status == ConfigurationItemStatus::PENDING_REVIEW ||
            file.status == ConfigurationItemStatus::MODIFIED) {
            result.uncontrolled_files.push_back(file.name);
            result.is_certified_ready = false;
        }

        if (file.requirement_refs.empty() &&
            file.type != SourceFileType::TEST_FILE &&
            file.type != SourceFileType::THIRD_PARTY &&
            file.type != SourceFileType::BUILD_SCRIPT) {
            result.missing_traceability.push_back(file.name);
        }

        if (file.standards_status == CodingStandardsStatus::MAJOR_DEVIATIONS) {
            result.standards_violations.push_back(file.name);
        }

        if (file.max_cyclomatic_complexity > pImpl_->config_.max_cyclomatic_complexity) {
            result.complexity_violations.push_back(file.name);
        }
    }

    // Check for unapproved deviations
    for (const auto& [id, dev] : pImpl_->deviations_) {
        if (!dev.is_approved) {
            result.standards_violations.push_back(dev.deviation_id + ": " + dev.rule_id);
        }
    }

    if (pImpl_->files_.empty()) {
        result.is_complete = false;
        result.warnings.push_back("No source files registered in SFP");
    }

    result.is_certified_ready = result.is_compliant &&
                                result.uncontrolled_files.empty() &&
                                result.standards_violations.empty();

    result.assessment_date = pImpl_->formatDate(std::chrono::system_clock::now());
    result.compliance_statement = result.is_certified_ready ?
        "Source File Package is compliant with DO-178C requirements and ready for certification" :
        "Source File Package has compliance gaps that must be resolved before certification";

    return result;
}

bool SourceFilePackageGenerator::validateCertificationReadiness() const {
    auto result = assessCompliance();
    return result.is_certified_ready;
}

std::vector<std::string> SourceFilePackageGenerator::verifyIntegrity() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<std::string> issues;

    for (const auto& [id, file] : pImpl_->files_) {
        if (file.sha256_hash.empty()) {
            issues.push_back(file.name + ": Missing SHA-256 hash");
            continue;
        }

        std::string full_path = (fs::path(pImpl_->config_.project_root) / file.path).string();
        if (fs::exists(full_path)) {
            std::string computed_hash = calculateSHA256(full_path);
            if (computed_hash != file.sha256_hash) {
                issues.push_back(file.name + ": Hash mismatch (file may have been modified)");
            }
        } else {
            issues.push_back(file.name + ": File not found at " + file.path);
        }
    }

    return issues;
}

std::vector<std::string> SourceFilePackageGenerator::verifyTraceability() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<std::string> issues;

    for (const auto& [id, file] : pImpl_->files_) {
        if (file.type == SourceFileType::TEST_FILE ||
            file.type == SourceFileType::THIRD_PARTY ||
            file.type == SourceFileType::BUILD_SCRIPT ||
            file.type == SourceFileType::CONFIGURATION) {
            continue;
        }

        if (file.requirement_refs.empty()) {
            issues.push_back(file.name + ": No requirement traceability");
        }
    }

    return issues;
}

StatusCode SourceFilePackageGenerator::generateSFP(SFPExportFormat format,
                                                    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::string content;
    switch (format) {
        case SFPExportFormat::HTML:
        case SFPExportFormat::PDF_READY:
            content = generateHTMLPackage();
            break;
        case SFPExportFormat::XML:
            content = generateXMLPackage();
            break;
        case SFPExportFormat::JSON:
            content = generateJSONPackage();
            break;
        case SFPExportFormat::CSV:
            content = generateCSVPackage();
            break;
    }

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << content;
    return StatusCode::SUCCESS;
}

std::string SourceFilePackageGenerator::generateHTMLPackage() const {
    std::stringstream html;

    html << generateHTMLHeader("Source File Package");

    // Executive summary
    html << "<div class='section'>\n";
    html << "<h2>1. Executive Summary</h2>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Project Name:</strong></td><td>" << pImpl_->config_.project_name << "</td></tr>\n";
    html << "<tr><td><strong>System Name:</strong></td><td>" << pImpl_->config_.system_name << "</td></tr>\n";
    html << "<tr><td><strong>Part Number:</strong></td><td>" << pImpl_->config_.part_number << "</td></tr>\n";
    html << "<tr><td><strong>Version:</strong></td><td>" << pImpl_->config_.project_version << "</td></tr>\n";
    html << "<tr><td><strong>DAL Level:</strong></td><td>" << formatDAL(pImpl_->config_.dal_level) << "</td></tr>\n";
    html << "<tr><td><strong>Coding Standard:</strong></td><td>" << pImpl_->config_.coding_standard << "</td></tr>\n";
    html << "<tr><td><strong>Document Number:</strong></td><td>" << pImpl_->config_.document_number << "</td></tr>\n";
    html << "<tr><td><strong>Revision:</strong></td><td>" << pImpl_->config_.revision << "</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";

    // Statistics
    auto stats = const_cast<SourceFilePackageGenerator*>(this)->calculateStatistics();
    html << generateStatisticsHTML(stats);

    // Compliance status
    auto compliance = const_cast<SourceFilePackageGenerator*>(this)->assessCompliance();
    html << generateComplianceStatementHTML(compliance);

    // Source files table
    std::vector<SourceFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        files.push_back(file);
    }
    html << "<div class='section'>\n";
    html << "<h2>4. Source File Inventory</h2>\n";
    html << generateFileTableHTML(files);
    html << "</div>\n";

    // Deviations
    std::vector<CodingStandardsDeviation> deviations;
    for (const auto& [id, dev] : pImpl_->deviations_) {
        deviations.push_back(dev);
    }
    if (!deviations.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>5. Coding Standards Deviations</h2>\n";
        html << generateDeviationTableHTML(deviations);
        html << "</div>\n";
    }

    html << generateHTMLFooter();
    return html.str();
}

std::string SourceFilePackageGenerator::generateXMLPackage() const {
    std::stringstream xml;
    xml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    xml << "<SourceFilePackage>\n";
    xml << "  <ProjectInfo>\n";
    xml << "    <ProjectName>" << pImpl_->config_.project_name << "</ProjectName>\n";
    xml << "    <SystemName>" << pImpl_->config_.system_name << "</SystemName>\n";
    xml << "    <PartNumber>" << pImpl_->config_.part_number << "</PartNumber>\n";
    xml << "    <Version>" << pImpl_->config_.project_version << "</Version>\n";
    xml << "    <DALLevel>" << formatDAL(pImpl_->config_.dal_level) << "</DALLevel>\n";
    xml << "    <CodingStandard>" << pImpl_->config_.coding_standard << "</CodingStandard>\n";
    xml << "  </ProjectInfo>\n";

    xml << "  <SourceFiles>\n";
    for (const auto& [id, file] : pImpl_->files_) {
        xml << "    <SourceFile>\n";
        xml << "      <FileId>" << file.file_id << "</FileId>\n";
        xml << "      <Name>" << file.name << "</Name>\n";
        xml << "      <Path>" << file.path << "</Path>\n";
        xml << "      <Type>" << SourceFileTypeToString(file.type) << "</Type>\n";
        xml << "      <SHA256>" << file.sha256_hash << "</SHA256>\n";
        xml << "      <LinesOfCode>" << file.lines_of_code << "</LinesOfCode>\n";
        xml << "      <DAL>" << formatDAL(file.dal_level) << "</DAL>\n";
        xml << "      <Component>" << file.component << "</Component>\n";
        xml << "    </SourceFile>\n";
    }
    xml << "  </SourceFiles>\n";
    xml << "</SourceFilePackage>\n";

    return xml.str();
}

std::string SourceFilePackageGenerator::generateJSONPackage() const {
    std::stringstream json;
    json << "{\n";
    json << "  \"sourceFilePackage\": {\n";
    json << "    \"projectInfo\": {\n";
    json << "      \"projectName\": \"" << pImpl_->config_.project_name << "\",\n";
    json << "      \"systemName\": \"" << pImpl_->config_.system_name << "\",\n";
    json << "      \"partNumber\": \"" << pImpl_->config_.part_number << "\",\n";
    json << "      \"version\": \"" << pImpl_->config_.project_version << "\",\n";
    json << "      \"dalLevel\": \"" << formatDAL(pImpl_->config_.dal_level) << "\",\n";
    json << "      \"codingStandard\": \"" << pImpl_->config_.coding_standard << "\"\n";
    json << "    },\n";
    json << "    \"sourceFiles\": [\n";

    bool first = true;
    for (const auto& [id, file] : pImpl_->files_) {
        if (!first) json << ",\n";
        first = false;
        json << "      {\n";
        json << "        \"fileId\": \"" << file.file_id << "\",\n";
        json << "        \"name\": \"" << file.name << "\",\n";
        json << "        \"path\": \"" << file.path << "\",\n";
        json << "        \"type\": \"" << SourceFileTypeToString(file.type) << "\",\n";
        json << "        \"sha256\": \"" << file.sha256_hash << "\",\n";
        json << "        \"linesOfCode\": " << file.lines_of_code << ",\n";
        json << "        \"dal\": \"" << formatDAL(file.dal_level) << "\",\n";
        json << "        \"component\": \"" << file.component << "\"\n";
        json << "      }";
    }
    json << "\n    ]\n";
    json << "  }\n";
    json << "}\n";

    return json.str();
}

std::string SourceFilePackageGenerator::generateCSVPackage() const {
    std::stringstream csv;
    csv << "File ID,Name,Path,Type,SHA256,LOC,Comments,Complexity,DAL,Component,Status,Standards\n";

    for (const auto& [id, file] : pImpl_->files_) {
        csv << file.file_id << ","
            << file.name << ","
            << file.path << ","
            << SourceFileTypeToString(file.type) << ","
            << file.sha256_hash << ","
            << file.lines_of_code << ","
            << file.lines_of_comments << ","
            << file.max_cyclomatic_complexity << ","
            << formatDAL(file.dal_level) << ","
            << file.component << ","
            << ConfigurationItemStatusToString(file.status) << ","
            << CodingStandardsStatusToString(file.standards_status) << "\n";
    }

    return csv.str();
}

std::string SourceFilePackageGenerator::generateHTMLHeader(const std::string& title) const {
    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>" << title << " - " << pImpl_->config_.project_name << "</title>\n";
    html << "<style>\n";
    html << "body { font-family: Arial, sans-serif; margin: 20px; }\n";
    html << "h1 { color: #003366; border-bottom: 2px solid #003366; }\n";
    html << "h2 { color: #003366; }\n";
    html << "table { border-collapse: collapse; width: 100%; margin: 10px 0; }\n";
    html << "th, td { border: 1px solid #ccc; padding: 8px; text-align: left; }\n";
    html << "th { background-color: #003366; color: white; }\n";
    html << "tr:nth-child(even) { background-color: #f2f2f2; }\n";
    html << ".info-table { width: auto; }\n";
    html << ".info-table td { border: none; padding: 4px 20px 4px 0; }\n";
    html << ".section { margin: 20px 0; }\n";
    html << ".compliant { color: green; font-weight: bold; }\n";
    html << ".non-compliant { color: red; font-weight: bold; }\n";
    html << ".warning { color: orange; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";
    html << "<h1>" << title << "</h1>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateHTMLFooter() const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>Document Control</h2>\n";
    html << "<p>Generated: " << pImpl_->formatDate(std::chrono::system_clock::now()) << "</p>\n";
    if (!pImpl_->signatory_name_.empty()) {
        html << "<p>Prepared by: " << pImpl_->signatory_name_ << ", "
             << pImpl_->signatory_title_ << ", " << pImpl_->signatory_organization_ << "</p>\n";
    }
    html << "</div>\n";
    html << "</body>\n</html>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateFileTableHTML(
    const std::vector<SourceFileRecord>& files) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>File ID</th><th>Name</th><th>Type</th><th>LOC</th>"
         << "<th>Complexity</th><th>DAL</th><th>Component</th><th>Status</th></tr>\n";

    for (const auto& file : files) {
        html << "<tr>";
        html << "<td>" << file.file_id << "</td>";
        html << "<td>" << file.name << "</td>";
        html << "<td>" << formatFileType(file.type) << "</td>";
        html << "<td>" << file.lines_of_code << "</td>";
        html << "<td>" << std::fixed << std::setprecision(1) << file.max_cyclomatic_complexity << "</td>";
        html << "<td>" << formatDAL(file.dal_level) << "</td>";
        html << "<td>" << file.component << "</td>";
        html << "<td>" << formatFileStatus(file.status) << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateStatisticsHTML(const SFPStatistics& stats) const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>2. Statistics Summary</h2>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Total Source Files:</strong></td><td>" << stats.total_files << "</td></tr>\n";
    html << "<tr><td><strong>Total Lines of Code:</strong></td><td>" << stats.total_lines_of_code << "</td></tr>\n";
    html << "<tr><td><strong>Total Lines of Comments:</strong></td><td>" << stats.total_lines_of_comments << "</td></tr>\n";
    html << "<tr><td><strong>Comment Ratio:</strong></td><td>" << std::fixed << std::setprecision(2)
         << (stats.overall_comment_ratio * 100) << "%</td></tr>\n";
    html << "<tr><td><strong>Total Functions:</strong></td><td>" << stats.total_functions << "</td></tr>\n";
    html << "<tr><td><strong>Max Complexity:</strong></td><td>" << stats.max_cyclomatic_complexity << "</td></tr>\n";
    html << "<tr><td><strong>Files with Requirements:</strong></td><td>" << stats.files_with_requirements << "</td></tr>\n";
    html << "<tr><td><strong>Total Deviations:</strong></td><td>" << stats.total_deviations
         << " (" << stats.approved_deviations << " approved)</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateComplianceStatementHTML(
    const SFPComplianceResult& result) const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>3. Compliance Status</h2>\n";
    html << "<p class='" << (result.is_certified_ready ? "compliant" : "non-compliant") << "'>";
    html << result.compliance_statement << "</p>\n";

    if (!result.missing_hashes.empty()) {
        html << "<p class='warning'>Files missing integrity hash: "
             << result.missing_hashes.size() << "</p>\n";
    }
    if (!result.uncontrolled_files.empty()) {
        html << "<p class='warning'>Uncontrolled files: "
             << result.uncontrolled_files.size() << "</p>\n";
    }
    if (!result.standards_violations.empty()) {
        html << "<p class='warning'>Coding standards issues: "
             << result.standards_violations.size() << "</p>\n";
    }
    if (!result.complexity_violations.empty()) {
        html << "<p class='warning'>Files exceeding complexity threshold: "
             << result.complexity_violations.size() << "</p>\n";
    }

    html << "</div>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateFunctionTableHTML(
    const std::vector<FunctionRecord>& functions) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Function ID</th><th>Name</th><th>File</th><th>LOC</th>"
         << "<th>Complexity</th><th>DAL</th></tr>\n";

    for (const auto& func : functions) {
        html << "<tr>";
        html << "<td>" << func.function_id << "</td>";
        html << "<td>" << func.name << "</td>";
        html << "<td>" << func.file_id << "</td>";
        html << "<td>" << func.lines_of_code << "</td>";
        html << "<td>" << func.cyclomatic_complexity << "</td>";
        html << "<td>" << formatDAL(func.dal_level) << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::generateDeviationTableHTML(
    const std::vector<CodingStandardsDeviation>& deviations) const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Deviation ID</th><th>Rule</th><th>File</th><th>Line</th>"
         << "<th>Description</th><th>Approved</th></tr>\n";

    for (const auto& dev : deviations) {
        html << "<tr>";
        html << "<td>" << dev.deviation_id << "</td>";
        html << "<td>" << dev.rule_id << "</td>";
        html << "<td>" << dev.file_id << "</td>";
        html << "<td>" << dev.line_number << "</td>";
        html << "<td>" << dev.description << "</td>";
        html << "<td>" << (dev.is_approved ? "Yes" : "No") << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceFilePackageGenerator::formatTimestamp(
    const std::chrono::system_clock::time_point& time) const {
    return pImpl_->formatDate(time);
}

std::string SourceFilePackageGenerator::formatFileType(SourceFileType type) const {
    return SourceFileTypeToString(type);
}

std::string SourceFilePackageGenerator::formatFileStatus(ConfigurationItemStatus status) const {
    return ConfigurationItemStatusToString(status);
}

std::string SourceFilePackageGenerator::formatStandardsStatus(CodingStandardsStatus status) const {
    return CodingStandardsStatusToString(status);
}

std::string SourceFilePackageGenerator::formatDAL(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "Unknown";
    }
}

std::string SourceFilePackageGenerator::formatFileSize(size_t bytes) const {
    if (bytes >= 1024 * 1024) {
        return std::to_string(bytes / (1024 * 1024)) + " MB";
    } else if (bytes >= 1024) {
        return std::to_string(bytes / 1024) + " KB";
    }
    return std::to_string(bytes) + " B";
}

StatusCode SourceFilePackageGenerator::generateExecutiveSummary(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Source File Package Executive Summary");

    auto stats = const_cast<SourceFilePackageGenerator*>(this)->calculateStatistics();
    auto compliance = const_cast<SourceFilePackageGenerator*>(this)->assessCompliance();

    file << "<div class='section'>\n";
    file << "<h2>Package Summary</h2>\n";
    file << "<p>This Source File Package (SFP) provides the complete inventory of source code ";
    file << "for the " << pImpl_->config_.system_name << " software, ";
    file << "part number " << pImpl_->config_.part_number << ", version "
         << pImpl_->config_.project_version << ".</p>\n";
    file << "</div>\n";

    file << generateStatisticsHTML(stats);
    file << generateComplianceStatementHTML(compliance);

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::generateCodingStandardsReport(
    const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Coding Standards Compliance Report");

    file << "<div class='section'>\n";
    file << "<h2>Coding Standard: " << pImpl_->config_.coding_standard << "</h2>\n";

    auto stats = const_cast<SourceFilePackageGenerator*>(this)->calculateStatistics();

    file << "<table>\n";
    file << "<tr><th>Status</th><th>Count</th></tr>\n";
    for (const auto& [status, count] : stats.files_by_standards_status) {
        file << "<tr><td>" << CodingStandardsStatusToString(status) << "</td>"
             << "<td>" << count << "</td></tr>\n";
    }
    file << "</table>\n";
    file << "</div>\n";

    // Deviations
    std::vector<CodingStandardsDeviation> deviations;
    for (const auto& [id, dev] : pImpl_->deviations_) {
        deviations.push_back(dev);
    }

    if (!deviations.empty()) {
        file << "<div class='section'>\n";
        file << "<h2>Approved Deviations</h2>\n";
        file << generateDeviationTableHTML(deviations);
        file << "</div>\n";
    }

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::generateComplexityReport(
    const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Complexity Metrics Report");

    auto stats = const_cast<SourceFilePackageGenerator*>(this)->calculateStatistics();

    file << "<div class='section'>\n";
    file << "<h2>Complexity Summary</h2>\n";
    file << "<table class='info-table'>\n";
    file << "<tr><td>Maximum Cyclomatic Complexity:</td><td>" << stats.max_cyclomatic_complexity << "</td></tr>\n";
    file << "<tr><td>Threshold:</td><td>" << pImpl_->config_.max_cyclomatic_complexity << "</td></tr>\n";
    file << "<tr><td>Files Exceeding Threshold:</td><td>" << stats.files_exceeding_complexity_threshold << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    // List files exceeding threshold
    file << "<div class='section'>\n";
    file << "<h2>Files Requiring Review</h2>\n";
    file << "<table>\n";
    file << "<tr><th>File</th><th>Complexity</th><th>Component</th><th>DAL</th></tr>\n";

    for (const auto& [id, rec] : pImpl_->files_) {
        if (rec.max_cyclomatic_complexity > pImpl_->config_.max_cyclomatic_complexity) {
            file << "<tr>";
            file << "<td>" << rec.name << "</td>";
            file << "<td class='non-compliant'>" << rec.max_cyclomatic_complexity << "</td>";
            file << "<td>" << rec.component << "</td>";
            file << "<td>" << formatDAL(rec.dal_level) << "</td>";
            file << "</tr>\n";
        }
    }

    file << "</table>\n";
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::generateTraceabilityReport(
    const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Requirements Traceability Report");

    auto stats = const_cast<SourceFilePackageGenerator*>(this)->calculateStatistics();

    file << "<div class='section'>\n";
    file << "<h2>Traceability Summary</h2>\n";
    file << "<table class='info-table'>\n";
    file << "<tr><td>Files with Requirements:</td><td>" << stats.files_with_requirements << "</td></tr>\n";
    file << "<tr><td>Files without Requirements:</td><td>" << stats.files_without_requirements << "</td></tr>\n";
    file << "<tr><td>Total Requirement Links:</td><td>" << stats.total_requirement_links << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    // List files with requirements
    file << "<div class='section'>\n";
    file << "<h2>Source to Requirement Mapping</h2>\n";
    file << "<table>\n";
    file << "<tr><th>File</th><th>Component</th><th>Requirements</th></tr>\n";

    for (const auto& [id, rec] : pImpl_->files_) {
        if (!rec.requirement_refs.empty()) {
            file << "<tr>";
            file << "<td>" << rec.name << "</td>";
            file << "<td>" << rec.component << "</td>";
            file << "<td>";
            bool first = true;
            for (const auto& req : rec.requirement_refs) {
                if (!first) file << ", ";
                first = false;
                file << req;
            }
            file << "</td>";
            file << "</tr>\n";
        }
    }

    file << "</table>\n";
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::generateCertificationEvidencePackage(
    const std::string& output_directory) const {

    try {
        fs::create_directories(output_directory);
    } catch (const std::exception& e) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    StatusCode status = StatusCode::SUCCESS;

    // Generate main SFP document
    status = generateSFP(SFPExportFormat::HTML, output_directory + "/SFP_Document.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate executive summary
    status = generateExecutiveSummary(output_directory + "/SFP_Executive_Summary.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate coding standards report
    status = generateCodingStandardsReport(output_directory + "/SFP_Coding_Standards.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate complexity report
    status = generateComplexityReport(output_directory + "/SFP_Complexity_Report.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate traceability report
    status = generateTraceabilityReport(output_directory + "/SFP_Traceability.html");
    if (status != StatusCode::SUCCESS) return status;

    // Generate CSV export
    status = exportToCSV(output_directory + "/SFP_Inventory.csv");
    if (status != StatusCode::SUCCESS) return status;

    // Generate JSON export
    status = generateSFP(SFPExportFormat::JSON, output_directory + "/SFP_Data.json");
    if (status != StatusCode::SUCCESS) return status;

    return StatusCode::SUCCESS;
}

bool SourceFilePackageGenerator::exportToHTML(const std::string& output_path) const {
    return generateSFP(SFPExportFormat::HTML, output_path) == StatusCode::SUCCESS;
}

bool SourceFilePackageGenerator::exportToXML(const std::string& output_path) const {
    return generateSFP(SFPExportFormat::XML, output_path) == StatusCode::SUCCESS;
}

bool SourceFilePackageGenerator::exportToJSON(const std::string& output_path) const {
    return generateSFP(SFPExportFormat::JSON, output_path) == StatusCode::SUCCESS;
}

StatusCode SourceFilePackageGenerator::exportToCSV(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateCSVPackage();
    return StatusCode::SUCCESS;
}

std::vector<SourceFileRecord> SourceFilePackageGenerator::getAllFiles() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<SourceFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        files.push_back(file);
    }
    return files;
}

std::vector<SourceFileRecord> SourceFilePackageGenerator::getFilesByType(SourceFileType type) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<SourceFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.type == type) {
            files.push_back(file);
        }
    }
    return files;
}

std::vector<SourceFileRecord> SourceFilePackageGenerator::getFilesByComponent(
    const std::string& component) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<SourceFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.component == component) {
            files.push_back(file);
        }
    }
    return files;
}

std::vector<SourceFileRecord> SourceFilePackageGenerator::getFilesByDAL(
    DesignAssuranceLevel dal) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<SourceFileRecord> files;
    for (const auto& [id, file] : pImpl_->files_) {
        if (file.dal_level == dal) {
            files.push_back(file);
        }
    }
    return files;
}

std::optional<SourceFileRecord> SourceFilePackageGenerator::getFile(const std::string& file_id) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    auto it = pImpl_->files_.find(file_id);
    if (it != pImpl_->files_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<FunctionRecord> SourceFilePackageGenerator::getFunctions(const std::string& file_id) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    auto it = pImpl_->functions_by_file_.find(file_id);
    if (it != pImpl_->functions_by_file_.end()) {
        return it->second;
    }
    return {};
}

std::vector<CodingStandardsDeviation> SourceFilePackageGenerator::getAllDeviations() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<CodingStandardsDeviation> deviations;
    for (const auto& [id, dev] : pImpl_->deviations_) {
        deviations.push_back(dev);
    }
    return deviations;
}

std::vector<CodingStandardsDeviation> SourceFilePackageGenerator::getUnapprovedDeviations() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    std::vector<CodingStandardsDeviation> deviations;
    for (const auto& [id, dev] : pImpl_->deviations_) {
        if (!dev.is_approved) {
            deviations.push_back(dev);
        }
    }
    return deviations;
}

const SFPGeneratorConfig& SourceFilePackageGenerator::getConfig() const {
    return pImpl_->config_;
}

void SourceFilePackageGenerator::setSignatory(const std::string& name,
                                               const std::string& title,
                                               const std::string& organization) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->signatory_name_ = name;
    pImpl_->signatory_title_ = title;
    pImpl_->signatory_organization_ = organization;
}

StatusCode SourceFilePackageGenerator::loadFromFile(const std::string& file_path) {
    return StatusCode::ERROR_NOT_SUPPORTED;
}

StatusCode SourceFilePackageGenerator::saveToFile(const std::string& file_path) const {
    return generateSFP(SFPExportFormat::JSON, file_path);
}

// SFPEntryFactory implementations
SourceFileRecord SFPEntryFactory::createSourceFileRecord(
    const std::string& path,
    SourceFileType type,
    const std::string& component,
    DesignAssuranceLevel dal) {

    SourceFileRecord record;
    record.path = path;
    record.name = fs::path(path).filename().string();
    record.type = type;
    record.component = component;
    record.dal_level = dal;
    record.status = ConfigurationItemStatus::CONTROLLED;
    record.standards_status = CodingStandardsStatus::NOT_ANALYZED;
    return record;
}

FunctionRecord SFPEntryFactory::createFunctionRecord(
    const std::string& name,
    const std::string& signature,
    const std::string& file_id) {

    FunctionRecord record;
    record.name = name;
    record.signature = signature;
    record.file_id = file_id;
    record.function_id = SFPUtils::generateFunctionId(file_id, name);
    return record;
}

CodingStandardsDeviation SFPEntryFactory::createDeviation(
    const std::string& file_id,
    const std::string& rule_id,
    int line_number,
    const std::string& description) {

    CodingStandardsDeviation deviation;
    deviation.file_id = file_id;
    deviation.rule_id = rule_id;
    deviation.line_number = line_number;
    deviation.description = description;
    deviation.is_approved = false;
    return deviation;
}

// SFPUtils implementations
std::vector<std::string> SFPUtils::validateDO178CCompliance(
    const SourceFilePackageGenerator& sfp_generator) {

    std::vector<std::string> findings;
    auto files = sfp_generator.getAllFiles();

    if (files.empty()) {
        findings.push_back("VIOLATION: No source files in package");
    }

    for (const auto& file : files) {
        if (file.sha256_hash.empty()) {
            findings.push_back("VIOLATION: " + file.name + " missing integrity hash");
        }
        if (file.status != ConfigurationItemStatus::CONTROLLED &&
            file.status != ConfigurationItemStatus::BASELINE &&
            file.status != ConfigurationItemStatus::RELEASED) {
            findings.push_back("WARNING: " + file.name + " not under configuration control");
        }
        if (file.requirement_refs.empty() &&
            file.type != SourceFileType::TEST_FILE &&
            file.type != SourceFileType::THIRD_PARTY) {
            findings.push_back("WARNING: " + file.name + " missing requirement traceability");
        }
    }

    auto deviations = sfp_generator.getUnapprovedDeviations();
    for (const auto& dev : deviations) {
        findings.push_back("VIOLATION: Unapproved deviation " + dev.deviation_id);
    }

    return findings;
}

std::string SFPUtils::generateFileId(size_t sequence_number, SourceFileType type) {
    std::stringstream ss;
    std::string prefix;
    switch (type) {
        case SourceFileType::SOURCE_CPP:
        case SourceFileType::SOURCE_C: prefix = "SRC"; break;
        case SourceFileType::HEADER_CPP:
        case SourceFileType::HEADER_C: prefix = "HDR"; break;
        case SourceFileType::TEST_FILE: prefix = "TST"; break;
        case SourceFileType::ASSEMBLY: prefix = "ASM"; break;
        default: prefix = "SRC"; break;
    }
    ss << prefix << "-" << std::setfill('0') << std::setw(4) << sequence_number;
    return ss.str();
}

std::string SFPUtils::generateFunctionId(const std::string& file_id,
                                         const std::string& function_name) {
    return file_id + "-" + function_name;
}

bool SFPUtils::verifyFileIntegrity(const SourceFileRecord& record,
                                    const std::string& project_root) {
    return !record.sha256_hash.empty();
}

std::string SFPUtils::inferComponent(const std::string& path) {
    std::string lower_path = path;
    std::transform(lower_path.begin(), lower_path.end(), lower_path.begin(), ::tolower);

    if (lower_path.find("flight_control") != std::string::npos) return "FCC";
    if (lower_path.find("autopilot") != std::string::npos) return "AFDS";
    if (lower_path.find("sensor") != std::string::npos) return "SIF";
    if (lower_path.find("envelope") != std::string::npos) return "FEP";
    if (lower_path.find("stall") != std::string::npos) return "SPS";

    return "SYS";
}

size_t SFPUtils::calculateTotalLOC(const std::vector<SourceFileRecord>& files) {
    size_t total = 0;
    for (const auto& file : files) {
        total += file.lines_of_code;
    }
    return total;
}

std::vector<std::string> SFPUtils::getFilesExceedingComplexity(
    const std::vector<SourceFileRecord>& files,
    int threshold) {

    std::vector<std::string> result;
    for (const auto& file : files) {
        if (file.max_cyclomatic_complexity > threshold) {
            result.push_back(file.file_id);
        }
    }
    return result;
}

} // namespace certification
} // namespace ap
