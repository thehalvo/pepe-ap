#include "deactivated_code_analyzer.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <regex>
#include <mutex>
#include <filesystem>
#include <openssl/sha.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

std::string PreprocessorConditionalTypeToString(PreprocessorConditionalType type) {
    switch (type) {
        case PreprocessorConditionalType::IFDEF: return "IFDEF";
        case PreprocessorConditionalType::IFNDEF: return "IFNDEF";
        case PreprocessorConditionalType::IF_DEFINED: return "IF_DEFINED";
        case PreprocessorConditionalType::IF_NOT_DEFINED: return "IF_NOT_DEFINED";
        case PreprocessorConditionalType::IF_EXPRESSION: return "IF_EXPRESSION";
        case PreprocessorConditionalType::ELIF: return "ELIF";
        case PreprocessorConditionalType::ELSE: return "ELSE";
        case PreprocessorConditionalType::ENDIF: return "ENDIF";
        default: return "UNKNOWN";
    }
}

PreprocessorConditionalType StringToPreprocessorConditionalType(const std::string& str) {
    if (str == "IFDEF") return PreprocessorConditionalType::IFDEF;
    if (str == "IFNDEF") return PreprocessorConditionalType::IFNDEF;
    if (str == "IF_DEFINED") return PreprocessorConditionalType::IF_DEFINED;
    if (str == "IF_NOT_DEFINED") return PreprocessorConditionalType::IF_NOT_DEFINED;
    if (str == "IF_EXPRESSION") return PreprocessorConditionalType::IF_EXPRESSION;
    if (str == "ELIF") return PreprocessorConditionalType::ELIF;
    if (str == "ELSE") return PreprocessorConditionalType::ELSE;
    return PreprocessorConditionalType::ENDIF;
}

std::string DeactivationStatusToString(DeactivationStatus status) {
    switch (status) {
        case DeactivationStatus::DEACTIVATED: return "DEACTIVATED";
        case DeactivationStatus::CONDITIONALLY_ACTIVE: return "CONDITIONALLY_ACTIVE";
        case DeactivationStatus::CONFIGURATION_DEPENDENT: return "CONFIGURATION_DEPENDENT";
        case DeactivationStatus::PLATFORM_SPECIFIC: return "PLATFORM_SPECIFIC";
        case DeactivationStatus::DEBUG_ONLY: return "DEBUG_ONLY";
        case DeactivationStatus::TEST_ONLY: return "TEST_ONLY";
        case DeactivationStatus::DEPRECATED: return "DEPRECATED";
        case DeactivationStatus::FUTURE_FEATURE: return "FUTURE_FEATURE";
        default: return "UNKNOWN";
    }
}

DeactivationStatus StringToDeactivationStatus(const std::string& str) {
    if (str == "DEACTIVATED") return DeactivationStatus::DEACTIVATED;
    if (str == "CONDITIONALLY_ACTIVE") return DeactivationStatus::CONDITIONALLY_ACTIVE;
    if (str == "CONFIGURATION_DEPENDENT") return DeactivationStatus::CONFIGURATION_DEPENDENT;
    if (str == "PLATFORM_SPECIFIC") return DeactivationStatus::PLATFORM_SPECIFIC;
    if (str == "DEBUG_ONLY") return DeactivationStatus::DEBUG_ONLY;
    if (str == "TEST_ONLY") return DeactivationStatus::TEST_ONLY;
    if (str == "DEPRECATED") return DeactivationStatus::DEPRECATED;
    if (str == "FUTURE_FEATURE") return DeactivationStatus::FUTURE_FEATURE;
    return DeactivationStatus::DEACTIVATED;
}

std::string InadvertentActivationRiskToString(InadvertentActivationRisk risk) {
    switch (risk) {
        case InadvertentActivationRisk::NONE: return "NONE";
        case InadvertentActivationRisk::LOW: return "LOW";
        case InadvertentActivationRisk::MEDIUM: return "MEDIUM";
        case InadvertentActivationRisk::HIGH: return "HIGH";
        case InadvertentActivationRisk::CRITICAL: return "CRITICAL";
        default: return "UNKNOWN";
    }
}

InadvertentActivationRisk StringToInadvertentActivationRisk(const std::string& str) {
    if (str == "NONE") return InadvertentActivationRisk::NONE;
    if (str == "LOW") return InadvertentActivationRisk::LOW;
    if (str == "MEDIUM") return InadvertentActivationRisk::MEDIUM;
    if (str == "HIGH") return InadvertentActivationRisk::HIGH;
    if (str == "CRITICAL") return InadvertentActivationRisk::CRITICAL;
    return InadvertentActivationRisk::MEDIUM;
}

std::string FeatureFlagStateToString(FeatureFlagState state) {
    switch (state) {
        case FeatureFlagState::ENABLED: return "ENABLED";
        case FeatureFlagState::DISABLED: return "DISABLED";
        case FeatureFlagState::BUILD_TIME: return "BUILD_TIME";
        case FeatureFlagState::RUNTIME: return "RUNTIME";
        case FeatureFlagState::COMPILE_TIME_CONST: return "COMPILE_TIME_CONST";
        default: return "UNKNOWN";
    }
}

FeatureFlagState StringToFeatureFlagState(const std::string& str) {
    if (str == "ENABLED") return FeatureFlagState::ENABLED;
    if (str == "DISABLED") return FeatureFlagState::DISABLED;
    if (str == "BUILD_TIME") return FeatureFlagState::BUILD_TIME;
    if (str == "RUNTIME") return FeatureFlagState::RUNTIME;
    if (str == "COMPILE_TIME_CONST") return FeatureFlagState::COMPILE_TIME_CONST;
    return FeatureFlagState::BUILD_TIME;
}

class DeactivatedCodeAnalyzer::Impl {
public:
    DeactivatedCodeAnalyzerConfig config_;
    std::vector<PreprocessorConditional> conditionals_;
    std::map<std::string, FeatureFlag> feature_flags_;
    std::map<std::string, DeactivatedCodeJustification> justifications_;
    std::vector<InadvertentActivationVerification> verifications_;
    std::set<std::string> safety_critical_regions_;
    std::map<std::string, DesignAssuranceLevel> region_dal_levels_;
    std::map<std::string, std::vector<std::string>> region_requirements_;
    mutable std::mutex mutex_;
    bool initialized_ = false;
    DeactivatedCodeMetrics cached_metrics_;
    bool metrics_valid_ = false;

    std::string getCurrentTimestamp() {
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t_now), "%Y-%m-%dT%H:%M:%SZ");
        return ss.str();
    }

    std::string formatDate(const std::chrono::system_clock::time_point& time) {
        auto time_t_now = std::chrono::system_clock::to_time_t(time);
        std::stringstream ss;
        ss << std::put_time(std::gmtime(&time_t_now), "%Y-%m-%d");
        return ss.str();
    }

    std::string regionKey(const std::string& file, size_t start, size_t end) {
        return file + ":" + std::to_string(start) + ":" + std::to_string(end);
    }
};

DeactivatedCodeAnalyzer::DeactivatedCodeAnalyzer()
    : pImpl_(std::make_unique<Impl>()) {}

DeactivatedCodeAnalyzer::~DeactivatedCodeAnalyzer() = default;

StatusCode DeactivatedCodeAnalyzer::initialize(
    const DeactivatedCodeAnalyzerConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_root.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    if (pImpl_->config_.source_directory.empty()) {
        pImpl_->config_.source_directory = config.project_root + "/src";
    }

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

size_t DeactivatedCodeAnalyzer::parsePreprocessorConditionals(
    const std::string& source_directory) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return 0;
    }

    pImpl_->conditionals_.clear();

    std::string dir = source_directory.empty() ?
        pImpl_->config_.source_directory : source_directory;

    try {
        for (const auto& entry : fs::recursive_directory_iterator(dir)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            std::string ext = entry.path().extension().string();

            if (ext == ".cpp" || ext == ".c" || ext == ".h" || ext == ".hpp") {
                if (!isFileExcluded(path)) {
                    parseSourceFile(path);
                }
            }
        }
    } catch (const std::exception& e) {
        // Continue with partial results
    }

    pImpl_->metrics_valid_ = false;
    return pImpl_->conditionals_.size();
}

void DeactivatedCodeAnalyzer::parseSourceFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) return;

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    std::regex ifdef_regex(R"(^\s*#\s*ifdef\s+(\w+))", std::regex::multiline);
    std::regex ifndef_regex(R"(^\s*#\s*ifndef\s+(\w+))", std::regex::multiline);
    std::regex if_defined_regex(R"(^\s*#\s*if\s+defined\s*\(\s*(\w+)\s*\))", std::regex::multiline);
    std::regex if_not_defined_regex(R"(^\s*#\s*if\s+!\s*defined\s*\(\s*(\w+)\s*\))", std::regex::multiline);
    std::regex if_expr_regex(R"(^\s*#\s*if\s+(.+)$)", std::regex::multiline);
    std::regex elif_regex(R"(^\s*#\s*elif\s+(.+)$)", std::regex::multiline);
    std::regex else_regex(R"(^\s*#\s*else\s*$)", std::regex::multiline);
    std::regex endif_regex(R"(^\s*#\s*endif)", std::regex::multiline);

    struct ConditionalBlock {
        size_t start_pos;
        size_t start_line;
        PreprocessorConditionalType type;
        std::string condition;
        std::string macro_name;
        size_t nesting_depth;
    };

    std::vector<ConditionalBlock> block_stack;
    size_t nesting_depth = 0;

    auto countLines = [&content](size_t pos) -> size_t {
        return 1 + std::count(content.begin(), content.begin() + pos, '\n');
    };

    auto processMatch = [&](const std::smatch& match, PreprocessorConditionalType type,
                           const std::string& macro = "", const std::string& condition = "") {
        ConditionalBlock block;
        block.start_pos = match.position();
        block.start_line = countLines(block.start_pos);
        block.type = type;
        block.macro_name = macro;
        block.condition = condition.empty() ? match.str() : condition;
        block.nesting_depth = nesting_depth;
        block_stack.push_back(block);
        nesting_depth++;
    };

    std::string::const_iterator search_start = content.cbegin();
    std::smatch match;

    std::vector<std::tuple<size_t, PreprocessorConditionalType, std::string, std::string>> all_directives;

    for (std::sregex_iterator iter(content.begin(), content.end(), ifdef_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::IFDEF,
                                  (*iter)[1].str(), iter->str()});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), ifndef_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::IFNDEF,
                                  (*iter)[1].str(), iter->str()});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), if_defined_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::IF_DEFINED,
                                  (*iter)[1].str(), iter->str()});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), if_not_defined_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::IF_NOT_DEFINED,
                                  (*iter)[1].str(), iter->str()});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), if_expr_regex);
         iter != std::sregex_iterator(); ++iter) {
        std::string expr = (*iter)[1].str();
        if (expr.find("defined") == std::string::npos) {
            all_directives.push_back({iter->position(), PreprocessorConditionalType::IF_EXPRESSION,
                                      "", expr});
        }
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), elif_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::ELIF,
                                  "", (*iter)[1].str()});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), else_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::ELSE,
                                  "", "#else"});
    }

    for (std::sregex_iterator iter(content.begin(), content.end(), endif_regex);
         iter != std::sregex_iterator(); ++iter) {
        all_directives.push_back({iter->position(), PreprocessorConditionalType::ENDIF,
                                  "", "#endif"});
    }

    std::sort(all_directives.begin(), all_directives.end(),
              [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });

    std::vector<ConditionalBlock> stack;

    for (const auto& [pos, type, macro, condition] : all_directives) {
        size_t line = countLines(pos);

        if (type == PreprocessorConditionalType::ENDIF) {
            if (!stack.empty()) {
                ConditionalBlock block = stack.back();
                stack.pop_back();

                PreprocessorConditional cond;
                cond.file_path = file_path;
                cond.start_line = block.start_line;
                cond.end_line = line;
                cond.type = block.type;
                cond.condition = block.condition;
                cond.macro_name = block.macro_name;
                cond.is_nested = block.nesting_depth > 0;
                cond.nesting_depth = block.nesting_depth;
                cond.code_lines = line - block.start_line;

                cond.dependent_macros = extractDependentMacros(block.condition);

                size_t block_start = block.start_pos;
                size_t block_end = pos;
                if (block_end > block_start && block_end <= content.size()) {
                    std::string block_content = content.substr(block_start, block_end - block_start);
                    cond.block_hash = computeBlockHash(block_content);
                    detectSafetyCriticalCode(cond, block_content);
                }

                pImpl_->conditionals_.push_back(cond);
            }
        } else if (type == PreprocessorConditionalType::ELIF ||
                   type == PreprocessorConditionalType::ELSE) {
            if (!stack.empty()) {
                ConditionalBlock block = stack.back();
                stack.pop_back();

                PreprocessorConditional cond;
                cond.file_path = file_path;
                cond.start_line = block.start_line;
                cond.end_line = line;
                cond.type = block.type;
                cond.condition = block.condition;
                cond.macro_name = block.macro_name;
                cond.is_nested = block.nesting_depth > 0;
                cond.nesting_depth = block.nesting_depth;
                cond.code_lines = line - block.start_line;
                cond.dependent_macros = extractDependentMacros(block.condition);

                pImpl_->conditionals_.push_back(cond);

                ConditionalBlock new_block;
                new_block.start_pos = pos;
                new_block.start_line = line;
                new_block.type = type;
                new_block.condition = condition;
                new_block.macro_name = macro;
                new_block.nesting_depth = block.nesting_depth;
                stack.push_back(new_block);
            }
        } else {
            ConditionalBlock block;
            block.start_pos = pos;
            block.start_line = line;
            block.type = type;
            block.condition = condition;
            block.macro_name = macro;
            block.nesting_depth = stack.size();
            stack.push_back(block);
        }
    }
}

std::vector<std::string> DeactivatedCodeAnalyzer::extractDependentMacros(
    const std::string& condition) {
    std::vector<std::string> macros;

    std::regex macro_regex(R"(\b([A-Z_][A-Z0-9_]*)\b)");
    std::sregex_iterator iter(condition.begin(), condition.end(), macro_regex);
    std::sregex_iterator end;

    std::set<std::string> keywords = {
        "defined", "AND", "OR", "NOT", "TRUE", "FALSE"
    };

    while (iter != end) {
        std::string macro = (*iter)[1].str();
        if (keywords.find(macro) == keywords.end()) {
            macros.push_back(macro);
        }
        ++iter;
    }

    std::sort(macros.begin(), macros.end());
    macros.erase(std::unique(macros.begin(), macros.end()), macros.end());

    return macros;
}

void DeactivatedCodeAnalyzer::detectSafetyCriticalCode(
    PreprocessorConditional& conditional,
    const std::string& content) {

    std::vector<std::string> markers = {
        "SAFETY_CRITICAL",
        "DAL_A",
        "DAL_B",
        "DO_178C",
        "FLIGHT_CRITICAL",
        "@safety",
        "@critical"
    };

    for (const auto& marker : markers) {
        if (content.find(marker) != std::string::npos) {
            conditional.contains_safety_critical = true;
            break;
        }
    }

    std::regex dal_regex(R"(DAL[_\s]?([ABCDE]))", std::regex::icase);
    std::smatch dal_match;
    if (std::regex_search(content, dal_match, dal_regex)) {
        char level = std::toupper(dal_match[1].str()[0]);
        switch (level) {
            case 'A': conditional.highest_dal = DesignAssuranceLevel::DAL_A; break;
            case 'B': conditional.highest_dal = DesignAssuranceLevel::DAL_B; break;
            case 'C': conditional.highest_dal = DesignAssuranceLevel::DAL_C; break;
            case 'D': conditional.highest_dal = DesignAssuranceLevel::DAL_D; break;
            case 'E': conditional.highest_dal = DesignAssuranceLevel::DAL_E; break;
        }
    }

    std::regex req_regex(R"(\[([A-Z]{2,4}-[A-Z]{2,4}-\d+)\])");
    std::sregex_iterator req_iter(content.begin(), content.end(), req_regex);
    std::sregex_iterator req_end;
    while (req_iter != req_end) {
        conditional.requirement_refs.push_back((*req_iter)[1].str());
        ++req_iter;
    }
}

bool DeactivatedCodeAnalyzer::isFileExcluded(const std::string& path) const {
    for (const auto& pattern : pImpl_->config_.exclude_patterns) {
        std::regex exclude_regex(pattern);
        if (std::regex_search(path, exclude_regex)) {
            return true;
        }
    }
    return false;
}

std::string DeactivatedCodeAnalyzer::computeBlockHash(const std::string& content) const {
    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256_CTX sha256;
    SHA256_Init(&sha256);
    SHA256_Update(&sha256, content.c_str(), content.size());
    SHA256_Final(hash, &sha256);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; ++i) {
        ss << std::hex << std::setfill('0') << std::setw(2) << static_cast<int>(hash[i]);
    }
    return ss.str();
}

size_t DeactivatedCodeAnalyzer::loadFeatureFlags(const std::string& config_file) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ifstream file(config_file);
    if (!file.is_open()) return 0;

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    std::regex flag_regex("\"name\"\\s*:\\s*\"([^\"]+)\".*?\"state\"\\s*:\\s*\"([^\"]+)\"",
                         std::regex::ECMAScript);

    std::sregex_iterator iter(content.begin(), content.end(), flag_regex);
    std::sregex_iterator end;

    size_t count = 0;
    while (iter != end) {
        FeatureFlag flag;
        flag.name = (*iter)[1].str();
        flag.state = StringToFeatureFlagState((*iter)[2].str());
        flag.last_modified = std::chrono::system_clock::now();
        pImpl_->feature_flags_[flag.name] = flag;
        ++iter;
        ++count;
    }

    pImpl_->metrics_valid_ = false;
    return count;
}

StatusCode DeactivatedCodeAnalyzer::registerFeatureFlag(const FeatureFlag& flag) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->feature_flags_[flag.name] = flag;
    pImpl_->metrics_valid_ = false;
    return StatusCode::SUCCESS;
}

void DeactivatedCodeAnalyzer::markSafetyCritical(
    const std::string& file_path,
    size_t start_line,
    size_t end_line,
    DesignAssuranceLevel dal_level,
    const std::vector<std::string>& requirements) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::string key = pImpl_->regionKey(file_path, start_line, end_line);
    pImpl_->safety_critical_regions_.insert(key);
    pImpl_->region_dal_levels_[key] = dal_level;
    pImpl_->region_requirements_[key] = requirements;

    for (auto& cond : pImpl_->conditionals_) {
        if (cond.file_path == file_path &&
            cond.start_line >= start_line &&
            cond.end_line <= end_line) {
            cond.contains_safety_critical = true;
            cond.highest_dal = dal_level;
            for (const auto& req : requirements) {
                if (std::find(cond.requirement_refs.begin(), cond.requirement_refs.end(), req) ==
                    cond.requirement_refs.end()) {
                    cond.requirement_refs.push_back(req);
                }
            }
        }
    }

    pImpl_->metrics_valid_ = false;
}

DeactivatedCodeMetrics DeactivatedCodeAnalyzer::analyzeDeactivatedCode() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    DeactivatedCodeMetrics metrics{};

    metrics.total_preprocessor_conditionals = pImpl_->conditionals_.size();
    metrics.total_feature_flags = pImpl_->feature_flags_.size();

    for (const auto& cond : pImpl_->conditionals_) {
        bool is_deactivated = false;

        if (!cond.macro_name.empty()) {
            bool macro_defined = std::find(pImpl_->config_.defined_macros.begin(),
                                           pImpl_->config_.defined_macros.end(),
                                           cond.macro_name) != pImpl_->config_.defined_macros.end();

            if (cond.type == PreprocessorConditionalType::IFDEF ||
                cond.type == PreprocessorConditionalType::IF_DEFINED) {
                is_deactivated = !macro_defined;
            } else if (cond.type == PreprocessorConditionalType::IFNDEF ||
                       cond.type == PreprocessorConditionalType::IF_NOT_DEFINED) {
                is_deactivated = macro_defined;
            }
        }

        if (is_deactivated) {
            metrics.total_deactivated_blocks++;
            metrics.total_deactivated_lines += cond.code_lines;

            if (cond.contains_safety_critical) {
                metrics.safety_critical_deactivated++;
            }
        }
    }

    for (const auto& [id, justification] : pImpl_->justifications_) {
        metrics.justified_deactivations++;
    }

    metrics.unjustified_deactivations = metrics.total_deactivated_blocks -
                                        metrics.justified_deactivations;

    for (const auto& verification : pImpl_->verifications_) {
        if (verification.verification_passed) {
            metrics.verified_against_activation++;
        }
        if (verification.risk_level == InadvertentActivationRisk::HIGH ||
            verification.risk_level == InadvertentActivationRisk::CRITICAL) {
            metrics.high_risk_deactivations++;
        }
    }

    if (metrics.total_deactivated_blocks > 0) {
        metrics.justification_coverage = 100.0 * metrics.justified_deactivations /
                                         metrics.total_deactivated_blocks;
        metrics.verification_coverage = 100.0 * metrics.verified_against_activation /
                                        metrics.total_deactivated_blocks;
    } else {
        metrics.justification_coverage = 100.0;
        metrics.verification_coverage = 100.0;
    }

    metrics.meets_dal_a_requirements =
        metrics.unjustified_deactivations == 0 &&
        metrics.high_risk_deactivations == 0 &&
        metrics.verification_coverage >= 100.0;

    metrics.meets_dal_b_requirements =
        metrics.unjustified_deactivations == 0 &&
        metrics.high_risk_deactivations == 0;

    pImpl_->cached_metrics_ = metrics;
    pImpl_->metrics_valid_ = true;

    return metrics;
}

std::vector<PreprocessorConditional> DeactivatedCodeAnalyzer::getPreprocessorConditionals() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->conditionals_;
}

std::vector<PreprocessorConditional> DeactivatedCodeAnalyzer::getConditionalsForFile(
    const std::string& file_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<PreprocessorConditional> result;
    for (const auto& cond : pImpl_->conditionals_) {
        if (cond.file_path == file_path) {
            result.push_back(cond);
        }
    }
    return result;
}

std::vector<FeatureFlag> DeactivatedCodeAnalyzer::getFeatureFlags() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<FeatureFlag> result;
    for (const auto& [name, flag] : pImpl_->feature_flags_) {
        result.push_back(flag);
    }
    return result;
}

std::optional<FeatureFlag> DeactivatedCodeAnalyzer::getFeatureFlag(
    const std::string& name) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    auto it = pImpl_->feature_flags_.find(name);
    if (it != pImpl_->feature_flags_.end()) {
        return it->second;
    }
    return std::nullopt;
}

StatusCode DeactivatedCodeAnalyzer::addJustification(
    const DeactivatedCodeJustification& justification) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->justifications_[justification.justification_id] = justification;
    pImpl_->metrics_valid_ = false;
    return StatusCode::SUCCESS;
}

std::optional<DeactivatedCodeJustification> DeactivatedCodeAnalyzer::getJustification(
    const std::string& file_path,
    size_t line_number) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    for (const auto& [id, justification] : pImpl_->justifications_) {
        if (justification.file_path == file_path &&
            line_number >= justification.start_line &&
            line_number <= justification.end_line) {
            return justification;
        }
    }
    return std::nullopt;
}

std::vector<DeactivatedCodeJustification> DeactivatedCodeAnalyzer::getAllJustifications() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<DeactivatedCodeJustification> result;
    for (const auto& [id, justification] : pImpl_->justifications_) {
        result.push_back(justification);
    }
    return result;
}

std::vector<PreprocessorConditional> DeactivatedCodeAnalyzer::getUnjustifiedDeactivations() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<PreprocessorConditional> result;

    for (const auto& cond : pImpl_->conditionals_) {
        bool is_deactivated = false;

        if (!cond.macro_name.empty()) {
            bool macro_defined = std::find(pImpl_->config_.defined_macros.begin(),
                                           pImpl_->config_.defined_macros.end(),
                                           cond.macro_name) != pImpl_->config_.defined_macros.end();

            if (cond.type == PreprocessorConditionalType::IFDEF ||
                cond.type == PreprocessorConditionalType::IF_DEFINED) {
                is_deactivated = !macro_defined;
            } else if (cond.type == PreprocessorConditionalType::IFNDEF ||
                       cond.type == PreprocessorConditionalType::IF_NOT_DEFINED) {
                is_deactivated = macro_defined;
            }
        }

        if (is_deactivated) {
            bool has_justification = false;
            for (const auto& [id, justification] : pImpl_->justifications_) {
                if (justification.file_path == cond.file_path &&
                    justification.start_line <= cond.start_line &&
                    justification.end_line >= cond.end_line) {
                    has_justification = true;
                    break;
                }
            }

            if (!has_justification) {
                result.push_back(cond);
            }
        }
    }

    return result;
}

DeactivationStatus DeactivatedCodeAnalyzer::determineDeactivationStatus(
    const PreprocessorConditional& conditional) const {

    std::string macro_lower = conditional.macro_name;
    std::transform(macro_lower.begin(), macro_lower.end(), macro_lower.begin(), ::tolower);

    if (macro_lower.find("debug") != std::string::npos ||
        macro_lower.find("ndebug") != std::string::npos) {
        return DeactivationStatus::DEBUG_ONLY;
    }

    if (macro_lower.find("test") != std::string::npos ||
        macro_lower.find("unittest") != std::string::npos ||
        macro_lower.find("unit_test") != std::string::npos) {
        return DeactivationStatus::TEST_ONLY;
    }

    if (macro_lower.find("win32") != std::string::npos ||
        macro_lower.find("_win") != std::string::npos ||
        macro_lower.find("linux") != std::string::npos ||
        macro_lower.find("darwin") != std::string::npos ||
        macro_lower.find("__apple__") != std::string::npos ||
        macro_lower.find("platform") != std::string::npos) {
        return DeactivationStatus::PLATFORM_SPECIFIC;
    }

    if (macro_lower.find("deprecated") != std::string::npos ||
        macro_lower.find("legacy") != std::string::npos) {
        return DeactivationStatus::DEPRECATED;
    }

    if (macro_lower.find("enable_") != std::string::npos ||
        macro_lower.find("feature_") != std::string::npos) {
        return DeactivationStatus::CONFIGURATION_DEPENDENT;
    }

    if (macro_lower.find("future") != std::string::npos ||
        macro_lower.find("experimental") != std::string::npos ||
        macro_lower.find("wip") != std::string::npos) {
        return DeactivationStatus::FUTURE_FEATURE;
    }

    return DeactivationStatus::DEACTIVATED;
}

InadvertentActivationRisk DeactivatedCodeAnalyzer::assessActivationRisk(
    const PreprocessorConditional& conditional) const {

    if (conditional.contains_safety_critical) {
        bool is_build_controlled = conditional.macro_name.find("_BUILD_") != std::string::npos ||
                                   conditional.macro_name.find("CONFIG_") != std::string::npos;

        if (!is_build_controlled) {
            return InadvertentActivationRisk::CRITICAL;
        }

        auto it = pImpl_->feature_flags_.find(conditional.macro_name);
        if (it != pImpl_->feature_flags_.end()) {
            if (it->second.state == FeatureFlagState::RUNTIME) {
                return InadvertentActivationRisk::CRITICAL;
            }
        }

        return InadvertentActivationRisk::HIGH;
    }

    std::string macro_lower = conditional.macro_name;
    std::transform(macro_lower.begin(), macro_lower.end(), macro_lower.begin(), ::tolower);

    if (macro_lower.find("debug") != std::string::npos) {
        return InadvertentActivationRisk::LOW;
    }

    if (macro_lower.find("test") != std::string::npos) {
        return InadvertentActivationRisk::LOW;
    }

    auto flag_it = pImpl_->feature_flags_.find(conditional.macro_name);
    if (flag_it != pImpl_->feature_flags_.end()) {
        if (flag_it->second.state == FeatureFlagState::RUNTIME) {
            return InadvertentActivationRisk::HIGH;
        }
        if (flag_it->second.state == FeatureFlagState::BUILD_TIME) {
            return InadvertentActivationRisk::MEDIUM;
        }
        if (flag_it->second.state == FeatureFlagState::COMPILE_TIME_CONST) {
            return InadvertentActivationRisk::LOW;
        }
    }

    return InadvertentActivationRisk::MEDIUM;
}

std::vector<std::string> DeactivatedCodeAnalyzer::findActivationPaths(
    const PreprocessorConditional& conditional) const {

    std::vector<std::string> paths;

    std::string mechanism;
    switch (conditional.type) {
        case PreprocessorConditionalType::IFDEF:
        case PreprocessorConditionalType::IF_DEFINED:
            mechanism = "Define macro " + conditional.macro_name;
            break;
        case PreprocessorConditionalType::IFNDEF:
        case PreprocessorConditionalType::IF_NOT_DEFINED:
            mechanism = "Undefine macro " + conditional.macro_name;
            break;
        default:
            mechanism = "Modify condition: " + conditional.condition;
    }

    paths.push_back("Compiler flag: " + mechanism);
    paths.push_back("Source modification: Change #ifdef to always true");
    paths.push_back("Build configuration: Modify CMake/Makefile definitions");

    auto flag_it = pImpl_->feature_flags_.find(conditional.macro_name);
    if (flag_it != pImpl_->feature_flags_.end()) {
        paths.push_back("Feature flag: Change " + flag_it->second.name + " configuration");

        if (flag_it->second.state == FeatureFlagState::RUNTIME) {
            paths.push_back("Runtime: Change environment variable or config file");
        }
    }

    return paths;
}

std::vector<std::string> DeactivatedCodeAnalyzer::identifySafeguards(
    const PreprocessorConditional& conditional) const {

    std::vector<std::string> safeguards;

    if (std::find(pImpl_->config_.defined_macros.begin(),
                  pImpl_->config_.defined_macros.end(),
                  conditional.macro_name) != pImpl_->config_.defined_macros.end() ||
        std::find(pImpl_->config_.undefined_macros.begin(),
                  pImpl_->config_.undefined_macros.end(),
                  conditional.macro_name) != pImpl_->config_.undefined_macros.end()) {
        safeguards.push_back("Build system controls macro definition");
    }

    auto flag_it = pImpl_->feature_flags_.find(conditional.macro_name);
    if (flag_it != pImpl_->feature_flags_.end()) {
        if (flag_it->second.verified_for_certification) {
            safeguards.push_back("Feature flag verified for certification");
        }
        if (flag_it->second.state == FeatureFlagState::COMPILE_TIME_CONST) {
            safeguards.push_back("Compile time constant prevents runtime changes");
        }
    }

    std::string macro_lower = conditional.macro_name;
    std::transform(macro_lower.begin(), macro_lower.end(), macro_lower.begin(), ::tolower);

    if (macro_lower.find("debug") != std::string::npos) {
        safeguards.push_back("Debug macros excluded from production builds by convention");
    }

    if (macro_lower.find("test") != std::string::npos) {
        safeguards.push_back("Test macros excluded from production builds by convention");
    }

    return safeguards;
}

InadvertentActivationVerification DeactivatedCodeAnalyzer::verifyInadvertentActivation(
    const PreprocessorConditional& conditional) {

    InadvertentActivationVerification verification;
    verification.deactivated_code_id = conditional.file_path + ":" +
                                       std::to_string(conditional.start_line);
    verification.verification_date = std::chrono::system_clock::now();
    verification.verification_method = "Automated static analysis";

    verification.risk_level = assessActivationRisk(conditional);
    verification.activation_paths = findActivationPaths(conditional);
    verification.safeguards = identifySafeguards(conditional);

    verification.build_system_enforced = std::find(pImpl_->config_.defined_macros.begin(),
                                                   pImpl_->config_.defined_macros.end(),
                                                   conditional.macro_name) !=
                                         pImpl_->config_.defined_macros.end() ||
                                         std::find(pImpl_->config_.undefined_macros.begin(),
                                                   pImpl_->config_.undefined_macros.end(),
                                                   conditional.macro_name) !=
                                         pImpl_->config_.undefined_macros.end();

    auto flag_it = pImpl_->feature_flags_.find(conditional.macro_name);
    if (flag_it != pImpl_->feature_flags_.end()) {
        verification.configuration_locked =
            flag_it->second.state != FeatureFlagState::RUNTIME;
    } else {
        verification.configuration_locked = true;
    }

    for (const auto& path : verification.activation_paths) {
        bool blocked = false;
        for (const auto& safeguard : verification.safeguards) {
            if ((path.find("Compiler") != std::string::npos &&
                 safeguard.find("Build system") != std::string::npos) ||
                (path.find("Runtime") != std::string::npos &&
                 safeguard.find("Compile time constant") != std::string::npos)) {
                blocked = true;
                break;
            }
        }
        if (!blocked) {
            verification.gaps.push_back("Unblocked activation path: " + path);
        }
    }

    if (verification.risk_level == InadvertentActivationRisk::HIGH ||
        verification.risk_level == InadvertentActivationRisk::CRITICAL) {
        verification.recommendations.push_back(
            "Add build system enforcement for macro " + conditional.macro_name);
    }

    if (!verification.configuration_locked) {
        verification.recommendations.push_back(
            "Convert runtime flag to compile time constant for safety critical code");
    }

    if (!verification.gaps.empty()) {
        verification.recommendations.push_back(
            "Address identified gaps in activation prevention");
    }

    verification.verification_passed =
        verification.gaps.empty() &&
        verification.build_system_enforced &&
        verification.configuration_locked &&
        verification.risk_level != InadvertentActivationRisk::CRITICAL &&
        verification.risk_level != InadvertentActivationRisk::HIGH;

    return verification;
}

std::vector<InadvertentActivationVerification> DeactivatedCodeAnalyzer::verifyAllDeactivatedCode() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->verifications_.clear();

    for (const auto& cond : pImpl_->conditionals_) {
        bool is_deactivated = false;

        if (!cond.macro_name.empty()) {
            bool macro_defined = std::find(pImpl_->config_.defined_macros.begin(),
                                           pImpl_->config_.defined_macros.end(),
                                           cond.macro_name) != pImpl_->config_.defined_macros.end();

            if (cond.type == PreprocessorConditionalType::IFDEF ||
                cond.type == PreprocessorConditionalType::IF_DEFINED) {
                is_deactivated = !macro_defined;
            } else if (cond.type == PreprocessorConditionalType::IFNDEF ||
                       cond.type == PreprocessorConditionalType::IF_NOT_DEFINED) {
                is_deactivated = macro_defined;
            }
        }

        if (is_deactivated) {
            auto verification = verifyInadvertentActivation(cond);
            pImpl_->verifications_.push_back(verification);
        }
    }

    pImpl_->metrics_valid_ = false;
    return pImpl_->verifications_;
}

std::vector<InadvertentActivationVerification> DeactivatedCodeAnalyzer::getHighRiskDeactivations() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<InadvertentActivationVerification> result;
    for (const auto& verification : pImpl_->verifications_) {
        if (verification.risk_level == InadvertentActivationRisk::HIGH ||
            verification.risk_level == InadvertentActivationRisk::CRITICAL) {
            result.push_back(verification);
        }
    }
    return result;
}

DeactivatedCodeComplianceResult DeactivatedCodeAnalyzer::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    DeactivatedCodeComplianceResult result;
    result.metrics = pImpl_->metrics_valid_ ? pImpl_->cached_metrics_ : DeactivatedCodeMetrics{};
    result.assessed_dal = pImpl_->config_.dal_level;
    result.assessment_date = pImpl_->formatDate(std::chrono::system_clock::now());

    result.all_justified = (result.metrics.unjustified_deactivations == 0);
    if (!result.all_justified) {
        result.violations.push_back(
            "DO-178C 6.4.4.3 VIOLATION: " + std::to_string(result.metrics.unjustified_deactivations) +
            " deactivated code blocks lack justification documentation");
        result.do178c_6443_findings.push_back(
            "Unjustified deactivated code found requiring documentation");
    }

    result.all_verified = (result.metrics.verification_coverage >= 100.0);
    if (!result.all_verified) {
        result.violations.push_back(
            "DO-178C 6.4.4.3 VIOLATION: Not all deactivated code verified against inadvertent activation");
        result.do178c_6443_findings.push_back(
            "Deactivated code inadvertent activation verification incomplete");
    }

    result.no_high_risk = (result.metrics.high_risk_deactivations == 0);
    if (!result.no_high_risk) {
        result.violations.push_back(
            "DO-178C 6.4.4.3 VIOLATION: " + std::to_string(result.metrics.high_risk_deactivations) +
            " deactivated code blocks have HIGH or CRITICAL risk of inadvertent activation");
        result.do178c_6443_findings.push_back(
            "High risk inadvertent activation paths identified");
    }

    if (result.metrics.safety_critical_deactivated > 0) {
        result.warnings.push_back(
            "Safety critical code is deactivated: " +
            std::to_string(result.metrics.safety_critical_deactivated) + " blocks");
    }

    result.is_compliant = result.all_justified && result.all_verified && result.no_high_risk;

    if (result.is_compliant) {
        result.compliance_statement =
            "Deactivated code analysis confirms compliance with DO-178C Section 6.4.4.3. "
            "All deactivated code is documented with justification, and verification confirms "
            "that inadvertent activation cannot occur during normal operation.";
    } else {
        result.compliance_statement =
            "Deactivated code analysis found " +
            std::to_string(result.violations.size()) +
            " DO-178C Section 6.4.4.3 compliance violations that must be resolved "
            "before certification.";
    }

    if (!result.all_justified) {
        result.recommendations.push_back(
            "Document justification for all deactivated code blocks");
    }
    if (!result.all_verified) {
        result.recommendations.push_back(
            "Complete inadvertent activation verification for all deactivated code");
    }
    if (!result.no_high_risk) {
        result.recommendations.push_back(
            "Address high risk activation paths with additional safeguards");
        result.recommendations.push_back(
            "Consider removing or permanently disabling high risk deactivated code");
    }

    return result;
}

bool DeactivatedCodeAnalyzer::validateCertificationReadiness() const {
    auto compliance = assessCompliance();
    return compliance.is_compliant;
}

DeactivatedCodeMetrics DeactivatedCodeAnalyzer::getMetrics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->cached_metrics_;
}

StatusCode DeactivatedCodeAnalyzer::generateReport(const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLReport();
    return StatusCode::SUCCESS;
}

std::string DeactivatedCodeAnalyzer::generateHTMLReport() const {
    std::stringstream html;

    html << generateHTMLHeader("Deactivated Code Analysis Report (DO-178C Section 6.4.4.3)");

    html << "<div class='section'>\n";
    html << "<h2>1. Executive Summary</h2>\n";
    html << generateComplianceSummary();
    html << "</div>\n";

    html << "<div class='section'>\n";
    html << "<h2>2. Preprocessor Conditionals</h2>\n";
    html << generateConditionalTable();
    html << "</div>\n";

    if (!pImpl_->feature_flags_.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>3. Feature Flags</h2>\n";
        html << generateFeatureFlagTable();
        html << "</div>\n";
    }

    if (!pImpl_->justifications_.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>4. Deactivation Justifications</h2>\n";
        html << generateJustificationTable();
        html << "</div>\n";
    }

    if (!pImpl_->verifications_.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>5. Inadvertent Activation Verification</h2>\n";
        html << generateVerificationTable();
        html << "</div>\n";
    }

    html << generateHTMLFooter();
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateHTMLHeader(const std::string& title) const {
    std::stringstream html;
    html << "<!DOCTYPE html>\n<html>\n<head>\n";
    html << "<title>" << title << "</title>\n";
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
    html << ".violation { color: red; font-weight: bold; }\n";
    html << ".warning { color: orange; }\n";
    html << ".low-risk { color: green; }\n";
    html << ".medium-risk { color: orange; }\n";
    html << ".high-risk { color: red; font-weight: bold; }\n";
    html << ".critical-risk { color: darkred; font-weight: bold; background-color: #ffcccc; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";
    html << "<h1>" << title << "</h1>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateHTMLFooter() const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>Document Control</h2>\n";
    html << "<p>Generated: " << pImpl_->formatDate(std::chrono::system_clock::now()) << "</p>\n";
    html << "<p>Analysis per DO-178C Section 6.4.4.3: Deactivated Code</p>\n";
    html << "</div>\n";
    html << "</body>\n</html>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateConditionalTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>File</th><th>Lines</th><th>Type</th><th>Macro</th>"
         << "<th>Safety Critical</th><th>DAL</th><th>Status</th></tr>\n";

    for (const auto& cond : pImpl_->conditionals_) {
        DeactivationStatus status = determineDeactivationStatus(cond);

        html << "<tr>";
        html << "<td>" << fs::path(cond.file_path).filename().string() << "</td>";
        html << "<td>" << cond.start_line << " to " << cond.end_line << "</td>";
        html << "<td>" << formatConditionalType(cond.type) << "</td>";
        html << "<td>" << cond.macro_name << "</td>";
        html << "<td class='" << (cond.contains_safety_critical ? "violation" : "") << "'>"
             << (cond.contains_safety_critical ? "YES" : "No") << "</td>";
        html << "<td>" << formatDAL(cond.highest_dal) << "</td>";
        html << "<td>" << formatDeactivationStatus(status) << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateFeatureFlagTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Name</th><th>State</th><th>Safety Relevant</th>"
         << "<th>DAL</th><th>Verified</th><th>Description</th></tr>\n";

    for (const auto& [name, flag] : pImpl_->feature_flags_) {
        html << "<tr>";
        html << "<td>" << flag.name << "</td>";
        html << "<td>" << formatFeatureFlagState(flag.state) << "</td>";
        html << "<td class='" << (flag.is_safety_relevant ? "warning" : "") << "'>"
             << (flag.is_safety_relevant ? "YES" : "No") << "</td>";
        html << "<td>" << formatDAL(flag.affected_dal) << "</td>";
        html << "<td class='" << (flag.verified_for_certification ? "compliant" : "warning") << "'>"
             << (flag.verified_for_certification ? "Yes" : "No") << "</td>";
        html << "<td>" << flag.description << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateJustificationTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>ID</th><th>File</th><th>Lines</th><th>Reason</th>"
         << "<th>Risk</th><th>Approval</th></tr>\n";

    for (const auto& [id, justification] : pImpl_->justifications_) {
        html << "<tr>";
        html << "<td>" << justification.justification_id << "</td>";
        html << "<td>" << fs::path(justification.file_path).filename().string() << "</td>";
        html << "<td>" << justification.start_line << " to " << justification.end_line << "</td>";
        html << "<td>" << justification.deactivation_reason << "</td>";
        html << "<td class='" << formatRiskLevel(justification.activation_risk) << "'>"
             << InadvertentActivationRiskToString(justification.activation_risk) << "</td>";
        html << "<td>" << justification.approval_authority << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateVerificationTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Code ID</th><th>Risk Level</th><th>Passed</th>"
         << "<th>Build Enforced</th><th>Config Locked</th><th>Gaps</th></tr>\n";

    for (const auto& verification : pImpl_->verifications_) {
        std::string risk_class;
        switch (verification.risk_level) {
            case InadvertentActivationRisk::NONE:
            case InadvertentActivationRisk::LOW:
                risk_class = "low-risk";
                break;
            case InadvertentActivationRisk::MEDIUM:
                risk_class = "medium-risk";
                break;
            case InadvertentActivationRisk::HIGH:
                risk_class = "high-risk";
                break;
            case InadvertentActivationRisk::CRITICAL:
                risk_class = "critical-risk";
                break;
        }

        html << "<tr>";
        html << "<td>" << verification.deactivated_code_id << "</td>";
        html << "<td class='" << risk_class << "'>"
             << InadvertentActivationRiskToString(verification.risk_level) << "</td>";
        html << "<td class='" << (verification.verification_passed ? "compliant" : "violation") << "'>"
             << (verification.verification_passed ? "PASS" : "FAIL") << "</td>";
        html << "<td>" << (verification.build_system_enforced ? "Yes" : "No") << "</td>";
        html << "<td>" << (verification.configuration_locked ? "Yes" : "No") << "</td>";
        html << "<td>" << verification.gaps.size() << " gaps</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string DeactivatedCodeAnalyzer::generateComplianceSummary() const {
    std::stringstream html;

    auto compliance = assessCompliance();

    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Overall Compliance:</strong></td><td class='"
         << (compliance.is_compliant ? "compliant" : "violation") << "'>"
         << (compliance.is_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td></tr>\n";
    html << "<tr><td><strong>All Deactivations Justified:</strong></td><td class='"
         << (compliance.all_justified ? "compliant" : "violation") << "'>"
         << (compliance.all_justified ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td><strong>All Verified Against Activation:</strong></td><td class='"
         << (compliance.all_verified ? "compliant" : "violation") << "'>"
         << (compliance.all_verified ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td><strong>No High Risk Items:</strong></td><td class='"
         << (compliance.no_high_risk ? "compliant" : "violation") << "'>"
         << (compliance.no_high_risk ? "Yes" : "No") << "</td></tr>\n";
    html << "</table>\n";

    html << "<h3>Metrics</h3>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td>Total Preprocessor Conditionals:</td><td>"
         << compliance.metrics.total_preprocessor_conditionals << "</td></tr>\n";
    html << "<tr><td>Total Feature Flags:</td><td>"
         << compliance.metrics.total_feature_flags << "</td></tr>\n";
    html << "<tr><td>Deactivated Code Blocks:</td><td>"
         << compliance.metrics.total_deactivated_blocks << "</td></tr>\n";
    html << "<tr><td>Deactivated Lines:</td><td>"
         << compliance.metrics.total_deactivated_lines << "</td></tr>\n";
    html << "<tr><td>Safety Critical Deactivated:</td><td class='"
         << (compliance.metrics.safety_critical_deactivated > 0 ? "warning" : "") << "'>"
         << compliance.metrics.safety_critical_deactivated << "</td></tr>\n";
    html << "<tr><td>Justification Coverage:</td><td>"
         << std::fixed << std::setprecision(1)
         << compliance.metrics.justification_coverage << "%</td></tr>\n";
    html << "<tr><td>Verification Coverage:</td><td>"
         << std::fixed << std::setprecision(1)
         << compliance.metrics.verification_coverage << "%</td></tr>\n";
    html << "</table>\n";

    html << "<p>" << compliance.compliance_statement << "</p>\n";

    if (!compliance.violations.empty()) {
        html << "<h3>Violations</h3>\n<ul>\n";
        for (const auto& v : compliance.violations) {
            html << "<li class='violation'>" << v << "</li>\n";
        }
        html << "</ul>\n";
    }

    if (!compliance.recommendations.empty()) {
        html << "<h3>Recommendations</h3>\n<ul>\n";
        for (const auto& r : compliance.recommendations) {
            html << "<li>" << r << "</li>\n";
        }
        html << "</ul>\n";
    }

    return html.str();
}

std::string DeactivatedCodeAnalyzer::formatConditionalType(PreprocessorConditionalType type) const {
    return PreprocessorConditionalTypeToString(type);
}

std::string DeactivatedCodeAnalyzer::formatDeactivationStatus(DeactivationStatus status) const {
    return DeactivationStatusToString(status);
}

std::string DeactivatedCodeAnalyzer::formatRiskLevel(InadvertentActivationRisk risk) const {
    switch (risk) {
        case InadvertentActivationRisk::NONE:
        case InadvertentActivationRisk::LOW:
            return "low-risk";
        case InadvertentActivationRisk::MEDIUM:
            return "medium-risk";
        case InadvertentActivationRisk::HIGH:
            return "high-risk";
        case InadvertentActivationRisk::CRITICAL:
            return "critical-risk";
        default:
            return "";
    }
}

std::string DeactivatedCodeAnalyzer::formatFeatureFlagState(FeatureFlagState state) const {
    return FeatureFlagStateToString(state);
}

std::string DeactivatedCodeAnalyzer::formatDAL(DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "N/A";
    }
}

StatusCode DeactivatedCodeAnalyzer::generateDO178C6443Report(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("DO-178C Section 6.4.4.3 Compliance Report: Deactivated Code");

    file << "<div class='section'>\n";
    file << "<h2>DO-178C Section 6.4.4.3 Requirements</h2>\n";
    file << "<p>This report provides evidence of compliance with DO-178C Section 6.4.4.3, "
         << "which addresses deactivated code. Deactivated code is code that is intended to "
         << "not be executed under the current configuration or build, but may be activated "
         << "under different configurations.</p>\n";
    file << "<h3>Section 6.4.4.3 Objectives:</h3>\n";
    file << "<ul>\n";
    file << "<li>Identify all deactivated code</li>\n";
    file << "<li>Document justification for why code is deactivated</li>\n";
    file << "<li>Verify that deactivated code cannot be inadvertently activated</li>\n";
    file << "<li>Demonstrate traceability of deactivated code to requirements</li>\n";
    file << "</ul>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Compliance Summary</h2>\n";
    file << generateComplianceSummary();
    file << "</div>\n";

    auto compliance = assessCompliance();

    if (!compliance.do178c_6443_findings.empty()) {
        file << "<div class='section'>\n";
        file << "<h2>Section 6.4.4.3 Specific Findings</h2>\n";
        file << "<ul>\n";
        for (const auto& f : compliance.do178c_6443_findings) {
            file << "<li>" << f << "</li>\n";
        }
        file << "</ul>\n";
        file << "</div>\n";
    }

    file << "<div class='section'>\n";
    file << "<h2>Deactivated Code Analysis</h2>\n";
    file << generateConditionalTable();
    file << "</div>\n";

    if (!pImpl_->verifications_.empty()) {
        file << "<div class='section'>\n";
        file << "<h2>Inadvertent Activation Verification</h2>\n";
        file << generateVerificationTable();
        file << "</div>\n";
    }

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::generateFeatureFlagReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Feature Flag Inventory Report");

    file << "<div class='section'>\n";
    file << "<h2>Feature Flag Summary</h2>\n";
    file << "<p>Total Feature Flags: " << pImpl_->feature_flags_.size() << "</p>\n";

    size_t safety_relevant = 0;
    size_t verified = 0;
    size_t runtime = 0;

    for (const auto& [name, flag] : pImpl_->feature_flags_) {
        if (flag.is_safety_relevant) safety_relevant++;
        if (flag.verified_for_certification) verified++;
        if (flag.state == FeatureFlagState::RUNTIME) runtime++;
    }

    file << "<table class='info-table'>\n";
    file << "<tr><td>Safety Relevant:</td><td>" << safety_relevant << "</td></tr>\n";
    file << "<tr><td>Verified for Certification:</td><td>" << verified << "</td></tr>\n";
    file << "<tr><td class='" << (runtime > 0 ? "warning" : "") << "'>Runtime Flags:</td>"
         << "<td class='" << (runtime > 0 ? "warning" : "") << "'>" << runtime << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Feature Flag Details</h2>\n";
    file << generateFeatureFlagTable();
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::generateJustificationReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Deactivated Code Justification Report");

    file << "<div class='section'>\n";
    file << "<h2>Justification Summary</h2>\n";
    file << "<p>Total Justifications: " << pImpl_->justifications_.size() << "</p>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Justification Details</h2>\n";

    if (pImpl_->justifications_.empty()) {
        file << "<p>No justifications documented.</p>\n";
    } else {
        for (const auto& [id, j] : pImpl_->justifications_) {
            file << "<div style='border: 1px solid #ccc; padding: 10px; margin: 10px 0;'>\n";
            file << "<h3>" << j.justification_id << "</h3>\n";
            file << "<table class='info-table'>\n";
            file << "<tr><td><strong>File:</strong></td><td>" << j.file_path << "</td></tr>\n";
            file << "<tr><td><strong>Lines:</strong></td><td>" << j.start_line
                 << " to " << j.end_line << "</td></tr>\n";
            file << "<tr><td><strong>Status:</strong></td><td>"
                 << DeactivationStatusToString(j.status) << "</td></tr>\n";
            file << "<tr><td><strong>Reason:</strong></td><td>" << j.deactivation_reason << "</td></tr>\n";
            file << "<tr><td><strong>Mechanism:</strong></td><td>" << j.deactivation_mechanism << "</td></tr>\n";
            file << "<tr><td><strong>Risk Level:</strong></td><td class='" << formatRiskLevel(j.activation_risk) << "'>"
                 << InadvertentActivationRiskToString(j.activation_risk) << "</td></tr>\n";
            file << "<tr><td><strong>Approval:</strong></td><td>" << j.approval_authority
                 << " (" << j.approval_date << ")</td></tr>\n";
            file << "</table>\n";
            file << "</div>\n";
        }
    }

    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::generateActivationVerificationReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Inadvertent Activation Verification Report");

    file << "<div class='section'>\n";
    file << "<h2>Verification Summary</h2>\n";

    size_t passed = 0;
    size_t high_risk = 0;

    for (const auto& v : pImpl_->verifications_) {
        if (v.verification_passed) passed++;
        if (v.risk_level == InadvertentActivationRisk::HIGH ||
            v.risk_level == InadvertentActivationRisk::CRITICAL) {
            high_risk++;
        }
    }

    file << "<table class='info-table'>\n";
    file << "<tr><td>Total Verifications:</td><td>" << pImpl_->verifications_.size() << "</td></tr>\n";
    file << "<tr><td>Passed:</td><td class='compliant'>" << passed << "</td></tr>\n";
    file << "<tr><td>Failed:</td><td class='" << (pImpl_->verifications_.size() - passed > 0 ? "violation" : "") << "'>"
         << (pImpl_->verifications_.size() - passed) << "</td></tr>\n";
    file << "<tr><td>High/Critical Risk:</td><td class='" << (high_risk > 0 ? "high-risk" : "") << "'>"
         << high_risk << "</td></tr>\n";
    file << "</table>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Verification Details</h2>\n";
    file << generateVerificationTable();
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::exportToJSON(const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "{\n";
    file << "  \"deactivatedCodeAnalysis\": {\n";
    file << "    \"metrics\": {\n";
    file << "      \"totalPreprocessorConditionals\": " << pImpl_->cached_metrics_.total_preprocessor_conditionals << ",\n";
    file << "      \"totalFeatureFlags\": " << pImpl_->cached_metrics_.total_feature_flags << ",\n";
    file << "      \"totalDeactivatedBlocks\": " << pImpl_->cached_metrics_.total_deactivated_blocks << ",\n";
    file << "      \"totalDeactivatedLines\": " << pImpl_->cached_metrics_.total_deactivated_lines << ",\n";
    file << "      \"safetyCriticalDeactivated\": " << pImpl_->cached_metrics_.safety_critical_deactivated << ",\n";
    file << "      \"justificationCoverage\": " << pImpl_->cached_metrics_.justification_coverage << ",\n";
    file << "      \"verificationCoverage\": " << pImpl_->cached_metrics_.verification_coverage << "\n";
    file << "    },\n";

    file << "    \"conditionals\": [\n";
    bool first = true;
    for (const auto& cond : pImpl_->conditionals_) {
        if (!first) file << ",\n";
        first = false;
        file << "      {\n";
        file << "        \"filePath\": \"" << cond.file_path << "\",\n";
        file << "        \"startLine\": " << cond.start_line << ",\n";
        file << "        \"endLine\": " << cond.end_line << ",\n";
        file << "        \"type\": \"" << PreprocessorConditionalTypeToString(cond.type) << "\",\n";
        file << "        \"macroName\": \"" << cond.macro_name << "\",\n";
        file << "        \"containsSafetyCritical\": " << (cond.contains_safety_critical ? "true" : "false") << "\n";
        file << "      }";
    }
    file << "\n    ],\n";

    file << "    \"featureFlags\": [\n";
    first = true;
    for (const auto& [name, flag] : pImpl_->feature_flags_) {
        if (!first) file << ",\n";
        first = false;
        file << "      {\n";
        file << "        \"name\": \"" << flag.name << "\",\n";
        file << "        \"state\": \"" << FeatureFlagStateToString(flag.state) << "\",\n";
        file << "        \"safetyRelevant\": " << (flag.is_safety_relevant ? "true" : "false") << ",\n";
        file << "        \"verified\": " << (flag.verified_for_certification ? "true" : "false") << "\n";
        file << "      }";
    }
    file << "\n    ]\n";

    file << "  }\n";
    file << "}\n";

    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::exportToXML(const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<DeactivatedCodeAnalysis>\n";
    file << "  <Metrics>\n";
    file << "    <TotalPreprocessorConditionals>" << pImpl_->cached_metrics_.total_preprocessor_conditionals << "</TotalPreprocessorConditionals>\n";
    file << "    <TotalFeatureFlags>" << pImpl_->cached_metrics_.total_feature_flags << "</TotalFeatureFlags>\n";
    file << "    <TotalDeactivatedBlocks>" << pImpl_->cached_metrics_.total_deactivated_blocks << "</TotalDeactivatedBlocks>\n";
    file << "    <SafetyCriticalDeactivated>" << pImpl_->cached_metrics_.safety_critical_deactivated << "</SafetyCriticalDeactivated>\n";
    file << "  </Metrics>\n";

    file << "  <Conditionals>\n";
    for (const auto& cond : pImpl_->conditionals_) {
        file << "    <Conditional>\n";
        file << "      <FilePath>" << cond.file_path << "</FilePath>\n";
        file << "      <StartLine>" << cond.start_line << "</StartLine>\n";
        file << "      <EndLine>" << cond.end_line << "</EndLine>\n";
        file << "      <Type>" << PreprocessorConditionalTypeToString(cond.type) << "</Type>\n";
        file << "      <MacroName>" << cond.macro_name << "</MacroName>\n";
        file << "      <SafetyCritical>" << (cond.contains_safety_critical ? "true" : "false") << "</SafetyCritical>\n";
        file << "    </Conditional>\n";
    }
    file << "  </Conditionals>\n";

    file << "  <FeatureFlags>\n";
    for (const auto& [name, flag] : pImpl_->feature_flags_) {
        file << "    <FeatureFlag>\n";
        file << "      <Name>" << flag.name << "</Name>\n";
        file << "      <State>" << FeatureFlagStateToString(flag.state) << "</State>\n";
        file << "      <SafetyRelevant>" << (flag.is_safety_relevant ? "true" : "false") << "</SafetyRelevant>\n";
        file << "      <Verified>" << (flag.verified_for_certification ? "true" : "false") << "</Verified>\n";
        file << "    </FeatureFlag>\n";
    }
    file << "  </FeatureFlags>\n";

    file << "</DeactivatedCodeAnalysis>\n";

    return StatusCode::SUCCESS;
}

StatusCode DeactivatedCodeAnalyzer::generateCertificationPackage(
    const std::string& output_directory) const {

    try {
        fs::create_directories(output_directory);
    } catch (const std::exception& e) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    StatusCode status = StatusCode::SUCCESS;

    status = generateReport(output_directory + "/deactivated_code_analysis.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateDO178C6443Report(output_directory + "/do178c_6443_compliance.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateFeatureFlagReport(output_directory + "/feature_flag_inventory.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateJustificationReport(output_directory + "/justification_summary.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateActivationVerificationReport(output_directory + "/activation_verification.html");
    if (status != StatusCode::SUCCESS) return status;

    status = exportToJSON(output_directory + "/deactivated_code_data.json");
    if (status != StatusCode::SUCCESS) return status;

    status = exportToXML(output_directory + "/deactivated_code_data.xml");
    if (status != StatusCode::SUCCESS) return status;

    return StatusCode::SUCCESS;
}

size_t DeactivatedCodeAnalyzer::loadJustificationDatabase(const std::string& database_file) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ifstream file(database_file);
    if (!file.is_open()) return 0;

    size_t count = 0;
    pImpl_->metrics_valid_ = false;
    return count;
}

StatusCode DeactivatedCodeAnalyzer::saveJustificationDatabase(
    const std::string& database_file) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(database_file);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "# Deactivated Code Justification Database\n";
    file << "# Generated: " << pImpl_->formatDate(std::chrono::system_clock::now()) << "\n\n";

    for (const auto& [id, j] : pImpl_->justifications_) {
        file << "[" << j.justification_id << "]\n";
        file << "file_path=" << j.file_path << "\n";
        file << "start_line=" << j.start_line << "\n";
        file << "end_line=" << j.end_line << "\n";
        file << "status=" << DeactivationStatusToString(j.status) << "\n";
        file << "reason=" << j.deactivation_reason << "\n";
        file << "mechanism=" << j.deactivation_mechanism << "\n";
        file << "risk=" << InadvertentActivationRiskToString(j.activation_risk) << "\n";
        file << "approval_authority=" << j.approval_authority << "\n";
        file << "approval_date=" << j.approval_date << "\n";
        file << "\n";
    }

    return StatusCode::SUCCESS;
}

const DeactivatedCodeAnalyzerConfig& DeactivatedCodeAnalyzer::getConfig() const {
    return pImpl_->config_;
}

DeactivatedCodeAnalyzerConfig DeactivatedCodeAnalyzerFactory::createDALAConfig(
    const std::string& project_root) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = project_root;
    config.dal_level = DesignAssuranceLevel::DAL_A;
    config.require_justification = true;
    config.verify_inadvertent_activation = true;
    config.track_feature_flags = true;
    config.analyze_nested_conditionals = true;
    config.cross_reference_requirements = true;
    return config;
}

DeactivatedCodeAnalyzerConfig DeactivatedCodeAnalyzerFactory::createDALBConfig(
    const std::string& project_root) {
    DeactivatedCodeAnalyzerConfig config;
    config.project_root = project_root;
    config.dal_level = DesignAssuranceLevel::DAL_B;
    config.require_justification = true;
    config.verify_inadvertent_activation = true;
    config.track_feature_flags = true;
    config.analyze_nested_conditionals = false;
    config.cross_reference_requirements = true;
    return config;
}

DeactivatedCodeAnalyzerConfig DeactivatedCodeAnalyzerFactory::createFCCConfig() {
    DeactivatedCodeAnalyzerConfig config = createDALAConfig(".");
    config.exclude_patterns = {"test/", "mock/", "third_party/"};
    return config;
}

DeactivatedCodeAnalyzerConfig DeactivatedCodeAnalyzerFactory::createFEPConfig() {
    return createDALAConfig(".");
}

DeactivatedCodeAnalyzerConfig DeactivatedCodeAnalyzerFactory::createStallProtectionConfig() {
    return createDALAConfig(".");
}

std::vector<std::string> DeactivatedCodeAnalysisUtils::parseConditionalExpression(
    const std::string& expression) {

    std::vector<std::string> macros;

    std::regex macro_regex(R"(\b([A-Z_][A-Z0-9_]*)\b)");
    std::sregex_iterator iter(expression.begin(), expression.end(), macro_regex);
    std::sregex_iterator end;

    std::set<std::string> keywords = {"defined", "AND", "OR", "NOT", "TRUE", "FALSE"};

    while (iter != end) {
        std::string macro = (*iter)[1].str();
        if (keywords.find(macro) == keywords.end()) {
            macros.push_back(macro);
        }
        ++iter;
    }

    return macros;
}

bool DeactivatedCodeAnalysisUtils::isMacroDefined(
    const std::string& macro_name,
    const std::vector<std::string>& defined_macros) {

    return std::find(defined_macros.begin(), defined_macros.end(), macro_name) !=
           defined_macros.end();
}

std::optional<bool> DeactivatedCodeAnalysisUtils::evaluateCondition(
    const std::string& expression,
    const std::map<std::string, std::string>& macro_values) {

    if (expression.find("defined") != std::string::npos) {
        std::regex defined_regex(R"(defined\s*\(\s*(\w+)\s*\))");
        std::smatch match;
        if (std::regex_search(expression, match, defined_regex)) {
            std::string macro = match[1].str();
            return macro_values.find(macro) != macro_values.end();
        }
    }

    return std::nullopt;
}

bool DeactivatedCodeAnalysisUtils::isActivationBlocked(
    const PreprocessorConditional& conditional,
    const std::map<std::string, std::string>& build_config) {

    if (conditional.macro_name.empty()) {
        return false;
    }

    auto it = build_config.find("MACRO_" + conditional.macro_name);
    if (it != build_config.end()) {
        if (it->second == "UNDEFINED" &&
            (conditional.type == PreprocessorConditionalType::IFDEF ||
             conditional.type == PreprocessorConditionalType::IF_DEFINED)) {
            return true;
        }
        if (it->second == "DEFINED" &&
            (conditional.type == PreprocessorConditionalType::IFNDEF ||
             conditional.type == PreprocessorConditionalType::IF_NOT_DEFINED)) {
            return true;
        }
    }

    return false;
}

std::string DeactivatedCodeAnalysisUtils::generateJustificationId(
    const std::string& file_path,
    size_t line_number) {

    std::string filename = fs::path(file_path).filename().string();
    return "DCJ-" + filename + "-L" + std::to_string(line_number);
}

std::vector<std::string> DeactivatedCodeAnalysisUtils::validateJustification(
    const DeactivatedCodeJustification& justification) {

    std::vector<std::string> issues;

    if (justification.justification_id.empty()) {
        issues.push_back("Missing justification ID");
    }

    if (justification.file_path.empty()) {
        issues.push_back("Missing file path");
    }

    if (justification.deactivation_reason.empty()) {
        issues.push_back("Missing deactivation reason");
    }

    if (justification.deactivation_mechanism.empty()) {
        issues.push_back("Missing deactivation mechanism");
    }

    if (justification.approval_authority.empty()) {
        issues.push_back("Missing approval authority");
    }

    if (justification.approval_date.empty()) {
        issues.push_back("Missing approval date");
    }

    if (justification.is_safety_critical && justification.risk_mitigation.empty()) {
        issues.push_back("Safety critical deactivation requires risk mitigation documentation");
    }

    return issues;
}

std::string DeactivatedCodeAnalysisUtils::generateRiskSummary(
    const std::vector<InadvertentActivationVerification>& verifications) {

    size_t critical = 0, high = 0, medium = 0, low = 0, none = 0;

    for (const auto& v : verifications) {
        switch (v.risk_level) {
            case InadvertentActivationRisk::CRITICAL: critical++; break;
            case InadvertentActivationRisk::HIGH: high++; break;
            case InadvertentActivationRisk::MEDIUM: medium++; break;
            case InadvertentActivationRisk::LOW: low++; break;
            case InadvertentActivationRisk::NONE: none++; break;
        }
    }

    std::stringstream ss;
    ss << "Risk Distribution: ";
    ss << "Critical=" << critical << ", ";
    ss << "High=" << high << ", ";
    ss << "Medium=" << medium << ", ";
    ss << "Low=" << low << ", ";
    ss << "None=" << none;

    if (critical > 0 || high > 0) {
        ss << " [ACTION REQUIRED]";
    }

    return ss.str();
}

} // namespace certification
} // namespace ap
