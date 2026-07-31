#include "source_object_correspondence_analyzer.h"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <ctime>
#include <regex>
#include <mutex>
#include <filesystem>
#include <array>
#include <openssl/sha.h>

namespace ap {
namespace certification {

namespace fs = std::filesystem;

// String conversion functions
std::string CorrespondenceStatusToString(CorrespondenceStatus status) {
    switch (status) {
        case CorrespondenceStatus::VERIFIED: return "VERIFIED";
        case CorrespondenceStatus::PARTIAL_MATCH: return "PARTIAL_MATCH";
        case CorrespondenceStatus::MISMATCH: return "MISMATCH";
        case CorrespondenceStatus::MISSING_SYMBOL: return "MISSING_SYMBOL";
        case CorrespondenceStatus::OPTIMIZATION_REMOVED: return "OPTIMIZATION_REMOVED";
        case CorrespondenceStatus::INLINED: return "INLINED";
        case CorrespondenceStatus::ANALYSIS_ERROR: return "ANALYSIS_ERROR";
        case CorrespondenceStatus::NOT_ANALYZED: return "NOT_ANALYZED";
        default: return "UNKNOWN";
    }
}

CorrespondenceStatus StringToCorrespondenceStatus(const std::string& str) {
    if (str == "VERIFIED") return CorrespondenceStatus::VERIFIED;
    if (str == "PARTIAL_MATCH") return CorrespondenceStatus::PARTIAL_MATCH;
    if (str == "MISMATCH") return CorrespondenceStatus::MISMATCH;
    if (str == "MISSING_SYMBOL") return CorrespondenceStatus::MISSING_SYMBOL;
    if (str == "OPTIMIZATION_REMOVED") return CorrespondenceStatus::OPTIMIZATION_REMOVED;
    if (str == "INLINED") return CorrespondenceStatus::INLINED;
    if (str == "ANALYSIS_ERROR") return CorrespondenceStatus::ANALYSIS_ERROR;
    return CorrespondenceStatus::NOT_ANALYZED;
}

std::string SymbolTypeToString(SymbolType type) {
    switch (type) {
        case SymbolType::FUNCTION: return "FUNCTION";
        case SymbolType::GLOBAL_VARIABLE: return "GLOBAL_VARIABLE";
        case SymbolType::STATIC_VARIABLE: return "STATIC_VARIABLE";
        case SymbolType::LOCAL_VARIABLE: return "LOCAL_VARIABLE";
        case SymbolType::CONSTANT: return "CONSTANT";
        case SymbolType::TYPE_INFO: return "TYPE_INFO";
        case SymbolType::VTABLE: return "VTABLE";
        case SymbolType::EXCEPTION_HANDLER: return "EXCEPTION_HANDLER";
        case SymbolType::SECTION: return "SECTION";
        default: return "UNKNOWN";
    }
}

std::string SymbolBindingToString(SymbolBinding binding) {
    switch (binding) {
        case SymbolBinding::GLOBAL: return "GLOBAL";
        case SymbolBinding::LOCAL: return "LOCAL";
        case SymbolBinding::WEAK: return "WEAK";
        case SymbolBinding::UNDEFINED: return "UNDEFINED";
        case SymbolBinding::ABSOLUTE: return "ABSOLUTE";
        default: return "UNKNOWN";
    }
}

/**
 * Basic block representation for CFG analysis
 */
struct CFGBasicBlock {
    std::string id;
    size_t start_line;
    size_t end_line;
    uint64_t start_address;
    uint64_t end_address;
    std::vector<std::string> successors;
    std::vector<std::string> predecessors;
    bool is_entry;
    bool is_exit;
    bool is_loop_header;
    std::string block_type;
    std::vector<std::string> statements;
    size_t instruction_count;
};

/**
 * Control Flow Graph representation
 */
struct ControlFlowGraphData {
    std::string function_name;
    std::map<std::string, CFGBasicBlock> blocks;
    std::string entry_block_id;
    std::vector<std::string> exit_block_ids;
    std::vector<std::pair<std::string, std::string>> edges;
    size_t total_blocks;
    size_t total_edges;
    std::map<std::string, int> loop_headers;
};

/**
 * Implementation class for SourceObjectCorrespondenceAnalyzer
 */
class SourceObjectCorrespondenceAnalyzer::Impl {
public:
    CorrespondenceAnalyzerConfig config_;
    std::map<std::string, SourceSymbol> source_symbols_;
    std::map<std::string, ObjectSymbol> object_symbols_;
    std::map<std::string, SymbolCorrespondence> correspondences_;
    std::vector<DeadCodeDetection> dead_code_detections_;
    std::vector<OptimizationDetection> optimization_detections_;
    std::map<std::string, ControlFlowCorrespondence> control_flow_results_;
    std::set<std::string> safety_critical_functions_;
    std::map<std::string, DesignAssuranceLevel> function_dal_levels_;
    std::map<std::string, std::vector<std::string>> function_requirements_;
    std::shared_ptr<ObjectFilePackageGenerator> ofp_generator_;
    mutable std::mutex mutex_;
    bool initialized_ = false;
    CorrespondenceMetrics cached_metrics_;
    bool metrics_valid_ = false;

    std::map<std::string, ControlFlowGraphData> source_cfgs_;
    std::map<std::string, ControlFlowGraphData> object_cfgs_;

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

    std::string executeCommand(const std::string& command) {
        std::array<char, 4096> buffer;
        std::string result;
        std::unique_ptr<FILE, decltype(&pclose)> pipe(popen(command.c_str(), "r"), pclose);
        if (pipe) {
            while (fgets(buffer.data(), buffer.size(), pipe.get()) != nullptr) {
                result += buffer.data();
            }
        }
        return result;
    }
};

SourceObjectCorrespondenceAnalyzer::SourceObjectCorrespondenceAnalyzer()
    : pImpl_(std::make_unique<Impl>()) {}

SourceObjectCorrespondenceAnalyzer::~SourceObjectCorrespondenceAnalyzer() = default;

StatusCode SourceObjectCorrespondenceAnalyzer::initialize(
    const CorrespondenceAnalyzerConfig& config) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (config.project_root.empty()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    pImpl_->config_ = config;

    // Set default tool paths if not specified
    if (pImpl_->config_.nm_path.empty()) {
        pImpl_->config_.nm_path = "nm";
    }
    if (pImpl_->config_.objdump_path.empty()) {
        pImpl_->config_.objdump_path = "objdump";
    }
    if (pImpl_->config_.readelf_path.empty()) {
        pImpl_->config_.readelf_path = "readelf";
    }
    if (pImpl_->config_.cppfilt_path.empty()) {
        pImpl_->config_.cppfilt_path = "c++filt";
    }

    // Set default directories
    if (pImpl_->config_.source_directory.empty()) {
        pImpl_->config_.source_directory = config.project_root + "/src";
    }
    if (pImpl_->config_.build_directory.empty()) {
        pImpl_->config_.build_directory = config.project_root + "/build";
    }

    pImpl_->initialized_ = true;
    return StatusCode::SUCCESS;
}

size_t SourceObjectCorrespondenceAnalyzer::parseSourceFiles(
    const std::string& source_directory) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return 0;
    }

    size_t count = 0;
    std::string dir = source_directory.empty() ?
        pImpl_->config_.source_directory : source_directory;

    try {
        for (const auto& entry : fs::recursive_directory_iterator(dir)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            std::string ext = entry.path().extension().string();

            if (ext == ".cpp" || ext == ".c" || ext == ".h" || ext == ".hpp") {
                if (!isSourceFileExcluded(path)) {
                    parseSourceFile(path);
                    count++;
                }
            }
        }
    } catch (const std::exception& e) {
        // Continue with partial results
    }

    pImpl_->metrics_valid_ = false;
    return pImpl_->source_symbols_.size();
}

void SourceObjectCorrespondenceAnalyzer::parseSourceFile(const std::string& file_path) {
    std::ifstream file(file_path);
    if (!file.is_open()) return;

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    // Regular expressions for function detection
    std::regex function_regex(
        R"((?:(?:inline|static|virtual|explicit|constexpr|extern)\s+)*)"
        R"((?:[\w:]+(?:<[^>]*>)?(?:\s*\*|\s*&)?)\s+)"
        R"(([\w:~]+)\s*\([^)]*\)\s*(?:const|noexcept|override|final|\s)*\s*\{)",
        std::regex::ECMAScript);

    // Regex for class method detection
    std::regex method_regex(
        R"((\w+)::(\w+)\s*\([^)]*\))",
        std::regex::ECMAScript);

    std::smatch match;
    std::string::const_iterator search_start = content.cbegin();
    size_t line_number = 1;

    while (std::regex_search(search_start, content.cend(), match, function_regex)) {
        SourceSymbol symbol;
        symbol.name = match[1].str();
        symbol.file_path = file_path;
        symbol.type = SymbolType::FUNCTION;
        symbol.is_inline = content.find("inline", match.position()) != std::string::npos;
        symbol.is_static = content.find("static", match.position()) != std::string::npos;

        // Calculate line number
        size_t pos = match.position();
        line_number = 1 + std::count(content.begin(), content.begin() + pos, '\n');
        symbol.line_number = line_number;

        // Compute source hash for this function
        size_t func_end = content.find('}', pos);
        if (func_end != std::string::npos) {
            std::string func_content = content.substr(pos, func_end - pos + 1);
            symbol.source_hash = computeSourceHash(func_content);
            symbol.source_line_count = std::count(func_content.begin(),
                                                   func_content.end(), '\n') + 1;
        }

        // Check for safety critical markers
        detectSafetyCriticalMarkers(symbol, content);

        // Check for class membership
        std::smatch class_match;
        std::string context = content.substr(std::max((size_t)0, pos - 100), 100);
        if (std::regex_search(context, class_match, method_regex)) {
            symbol.parent_class = class_match[1].str();
        }

        // Generate unique ID
        std::string symbol_id = symbol.file_path + ":" + std::to_string(symbol.line_number) +
                                ":" + symbol.name;
        pImpl_->source_symbols_[symbol_id] = symbol;

        search_start = match.suffix().first;
    }
}

void SourceObjectCorrespondenceAnalyzer::detectSafetyCriticalMarkers(
    SourceSymbol& symbol, const std::string& content) {

    // Check for safety critical comment markers
    std::vector<std::string> markers = {
        "SAFETY_CRITICAL",
        "DAL_A",
        "DAL_B",
        "DO_178C",
        "FLIGHT_CRITICAL",
        "@safety",
        "@critical"
    };

    size_t func_start = content.find(symbol.name);
    if (func_start == std::string::npos) return;

    // Look backwards for comments
    size_t search_start = func_start > 200 ? func_start - 200 : 0;
    std::string context = content.substr(search_start, func_start - search_start);

    for (const auto& marker : markers) {
        if (context.find(marker) != std::string::npos) {
            symbol.is_safety_critical = true;
            break;
        }
    }

    // Parse DAL level from comments
    std::regex dal_regex(R"(DAL[_\s]?([ABCDE]))", std::regex::icase);
    std::smatch dal_match;
    if (std::regex_search(context, dal_match, dal_regex)) {
        char level = std::toupper(dal_match[1].str()[0]);
        switch (level) {
            case 'A': symbol.dal_level = DesignAssuranceLevel::DAL_A; break;
            case 'B': symbol.dal_level = DesignAssuranceLevel::DAL_B; break;
            case 'C': symbol.dal_level = DesignAssuranceLevel::DAL_C; break;
            case 'D': symbol.dal_level = DesignAssuranceLevel::DAL_D; break;
            case 'E': symbol.dal_level = DesignAssuranceLevel::DAL_E; break;
        }
    }

    // Parse requirement references
    std::regex req_regex(R"(\[([A-Z]{2,4}-[A-Z]{2,4}-\d+)\])", std::regex::ECMAScript);
    std::sregex_iterator iter(context.begin(), context.end(), req_regex);
    std::sregex_iterator end;
    while (iter != end) {
        symbol.requirement_refs.push_back((*iter)[1].str());
        ++iter;
    }
}

bool SourceObjectCorrespondenceAnalyzer::isSourceFileExcluded(
    const std::string& path) const {
    for (const auto& pattern : pImpl_->config_.exclude_patterns) {
        std::regex exclude_regex(pattern);
        if (std::regex_search(path, exclude_regex)) {
            return true;
        }
    }
    return false;
}

std::string SourceObjectCorrespondenceAnalyzer::computeSourceHash(
    const std::string& content) const {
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

size_t SourceObjectCorrespondenceAnalyzer::parseObjectFiles(
    const std::string& object_directory) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    if (!pImpl_->initialized_) {
        return 0;
    }

    std::string dir = object_directory.empty() ?
        pImpl_->config_.build_directory : object_directory;

    try {
        for (const auto& entry : fs::recursive_directory_iterator(dir)) {
            if (!entry.is_regular_file()) continue;

            std::string path = entry.path().string();
            std::string ext = entry.path().extension().string();

            if (ext == ".o" || ext == ".obj" || ext == ".a" || ext == ".so" ||
                ext == ".dylib" || ext == "" && fs::status(path).permissions() != fs::perms::none) {
                parseObjectFile(path);
            }
        }
    } catch (const std::exception& e) {
        // Continue with partial results
    }

    pImpl_->metrics_valid_ = false;
    return pImpl_->object_symbols_.size();
}

void SourceObjectCorrespondenceAnalyzer::parseObjectFile(const std::string& file_path) {
    std::vector<ObjectSymbol> symbols = extractSymbolsWithNm(file_path);

    for (auto& symbol : symbols) {
        symbol.object_file = file_path;

        // Get disassembly for functions
        if (symbol.type == SymbolType::FUNCTION && symbol.is_defined) {
            std::string disasm = getDisassembly(file_path, symbol.name);
            if (!disasm.empty()) {
                symbol.disassembly_hash = computeSourceHash(disasm);
                // Count instructions
                symbol.instruction_count = std::count(disasm.begin(), disasm.end(), '\n');
            }
        }

        std::string symbol_id = file_path + ":" + symbol.name;
        pImpl_->object_symbols_[symbol_id] = symbol;
    }

    // Extract debug info if available
    if (pImpl_->config_.use_debug_info) {
        auto debug_info = extractDebugInfo(file_path);
        for (auto& [id, symbol] : pImpl_->object_symbols_) {
            if (symbol.object_file == file_path) {
                auto it = debug_info.find(symbol.name);
                if (it != debug_info.end()) {
                    symbol.debug_info["source_file"] = it->second;
                }
            }
        }
    }
}

std::vector<ObjectSymbol> SourceObjectCorrespondenceAnalyzer::extractSymbolsWithNm(
    const std::string& object_path) {
    std::vector<ObjectSymbol> symbols;

    std::string nm_command = pImpl_->config_.nm_path + " -C -g " + object_path + " 2>/dev/null";
    std::string output = pImpl_->executeCommand(nm_command);

    std::istringstream stream(output);
    std::string line;

    while (std::getline(stream, line)) {
        if (line.empty()) continue;

        ObjectSymbol symbol;
        std::istringstream line_stream(line);

        // Parse nm output format: address type name
        std::string addr_str, type_str, name;
        if (!(line_stream >> addr_str >> type_str)) continue;
        std::getline(line_stream >> std::ws, name);

        if (name.empty()) continue;

        // Parse address
        try {
            if (addr_str.length() > 0 && addr_str[0] != ' ') {
                symbol.address = std::stoull(addr_str, nullptr, 16);
            }
        } catch (...) {
            symbol.address = 0;
        }

        // Parse symbol type from nm output
        char type_char = type_str[0];
        switch (std::toupper(type_char)) {
            case 'T':
            case 't':
                symbol.type = SymbolType::FUNCTION;
                symbol.section = ".text";
                break;
            case 'D':
            case 'd':
                symbol.type = SymbolType::GLOBAL_VARIABLE;
                symbol.section = ".data";
                break;
            case 'B':
            case 'b':
                symbol.type = SymbolType::GLOBAL_VARIABLE;
                symbol.section = ".bss";
                break;
            case 'R':
            case 'r':
                symbol.type = SymbolType::CONSTANT;
                symbol.section = ".rodata";
                break;
            case 'U':
                symbol.type = SymbolType::FUNCTION;
                symbol.binding = SymbolBinding::UNDEFINED;
                break;
            case 'W':
            case 'w':
                symbol.type = SymbolType::FUNCTION;
                symbol.binding = SymbolBinding::WEAK;
                break;
            case 'V':
            case 'v':
                symbol.type = SymbolType::VTABLE;
                break;
            default:
                symbol.type = SymbolType::UNKNOWN;
        }

        symbol.is_defined = (type_char != 'U');
        if (std::islower(type_char)) {
            symbol.binding = SymbolBinding::LOCAL;
        } else if (symbol.binding != SymbolBinding::UNDEFINED &&
                   symbol.binding != SymbolBinding::WEAK) {
            symbol.binding = SymbolBinding::GLOBAL;
        }

        symbol.name = name;
        symbol.demangled_name = demangleName(name);

        symbols.push_back(symbol);
    }

    return symbols;
}

std::string SourceObjectCorrespondenceAnalyzer::getDisassembly(
    const std::string& object_path, const std::string& symbol_name) {

    std::string cmd = pImpl_->config_.objdump_path + " -d --demangle " +
                      object_path + " 2>/dev/null | grep -A 50 \"<" +
                      symbol_name + ">:\"";

    return pImpl_->executeCommand(cmd);
}

std::map<std::string, std::string> SourceObjectCorrespondenceAnalyzer::extractDebugInfo(
    const std::string& object_path) {
    std::map<std::string, std::string> debug_info;

    std::string cmd = pImpl_->config_.readelf_path + " --debug-dump=info " +
                      object_path + " 2>/dev/null";
    std::string output = pImpl_->executeCommand(cmd);

    // Parse DWARF debug info for source file mappings
    std::regex file_regex(R"(DW_AT_decl_file\s*:\s*(\d+))", std::regex::ECMAScript);
    std::regex name_regex(R"(DW_AT_name\s*:\s*(.+))", std::regex::ECMAScript);

    // Simplified parsing to get function to source file mapping
    std::istringstream stream(output);
    std::string line;
    std::string current_name;

    while (std::getline(stream, line)) {
        std::smatch match;
        if (std::regex_search(line, match, name_regex)) {
            current_name = match[1].str();
        } else if (std::regex_search(line, match, file_regex) && !current_name.empty()) {
            debug_info[current_name] = match[1].str();
            current_name.clear();
        }
    }

    return debug_info;
}

std::string SourceObjectCorrespondenceAnalyzer::demangleName(const std::string& mangled_name) {
    if (mangled_name.empty() || mangled_name[0] != '_') {
        return mangled_name;
    }

    std::string cmd = "echo '" + mangled_name + "' | " + pImpl_->config_.cppfilt_path;
    std::string result = pImpl_->executeCommand(cmd);

    // Remove trailing newline
    if (!result.empty() && result.back() == '\n') {
        result.pop_back();
    }

    return result.empty() ? mangled_name : result;
}

StatusCode SourceObjectCorrespondenceAnalyzer::addSourceSymbol(const SourceSymbol& symbol) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::string id = symbol.file_path + ":" + std::to_string(symbol.line_number) +
                     ":" + symbol.name;
    pImpl_->source_symbols_[id] = symbol;
    pImpl_->metrics_valid_ = false;
    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::addObjectSymbol(const ObjectSymbol& symbol) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::string id = symbol.object_file + ":" + symbol.name;
    pImpl_->object_symbols_[id] = symbol;
    pImpl_->metrics_valid_ = false;
    return StatusCode::SUCCESS;
}

void SourceObjectCorrespondenceAnalyzer::markSafetyCritical(
    const std::string& function_name,
    DesignAssuranceLevel dal_level,
    const std::vector<std::string>& requirement_refs) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->safety_critical_functions_.insert(function_name);
    pImpl_->function_dal_levels_[function_name] = dal_level;
    pImpl_->function_requirements_[function_name] = requirement_refs;

    // Update source symbols
    for (auto& [id, symbol] : pImpl_->source_symbols_) {
        if (symbol.name == function_name ||
            symbol.demangled_name.find(function_name) != std::string::npos) {
            symbol.is_safety_critical = true;
            symbol.dal_level = dal_level;
            symbol.requirement_refs = requirement_refs;
        }
    }

    pImpl_->metrics_valid_ = false;
}

CorrespondenceMetrics SourceObjectCorrespondenceAnalyzer::analyzeCorrespondence() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->correspondences_.clear();
    pImpl_->dead_code_detections_.clear();
    pImpl_->optimization_detections_.clear();

    CorrespondenceMetrics metrics{};
    metrics.total_source_symbols = pImpl_->source_symbols_.size();
    metrics.total_object_symbols = pImpl_->object_symbols_.size();

    // Build map of object symbol names for matching
    std::map<std::string, std::vector<std::string>> object_by_name;
    for (const auto& [id, symbol] : pImpl_->object_symbols_) {
        object_by_name[symbol.name].push_back(id);
        if (!symbol.demangled_name.empty() && symbol.demangled_name != symbol.name) {
            object_by_name[symbol.demangled_name].push_back(id);
        }
    }

    // Match source symbols to object symbols
    for (const auto& [source_id, source] : pImpl_->source_symbols_) {
        if (source.type != SymbolType::FUNCTION) continue;

        SymbolCorrespondence corr;
        corr.source_symbol_id = source_id;
        corr.source_info = source;
        corr.analysis_time = std::chrono::system_clock::now();

        // Try to find matching object symbol
        std::vector<std::string> potential_matches = findPotentialMatches(source);

        if (potential_matches.empty()) {
            // Check if function was inlined
            if (source.is_inline || detectInlining(source)) {
                corr.status = CorrespondenceStatus::INLINED;
                corr.findings.push_back("Function appears to be inlined by compiler");
                metrics.inlined_functions++;
            } else if (detectDeadCodeElimination(source)) {
                corr.status = CorrespondenceStatus::OPTIMIZATION_REMOVED;
                corr.findings.push_back("Function may have been removed by dead code elimination");
                metrics.optimized_out_paths++;

                DeadCodeDetection dcd;
                dcd.symbol_name = source.name;
                dcd.file_path = source.file_path;
                dcd.line_number = source.line_number;
                dcd.in_source_not_object = true;
                dcd.is_safety_critical = source.is_safety_critical;
                dcd.dal_level = source.dal_level;
                dcd.requirement_refs = source.requirement_refs;
                dcd.detection_reason = "No matching object symbol found";
                pImpl_->dead_code_detections_.push_back(dcd);

                if (source.is_safety_critical) {
                    metrics.safety_critical_issues++;
                }
            } else {
                corr.status = CorrespondenceStatus::MISSING_SYMBOL;
                corr.findings.push_back("No matching object symbol found");
            }
            metrics.missing_correspondences++;
        } else {
            // Found potential match(es)
            std::string best_match;
            double best_confidence = 0.0;

            for (const auto& obj_id : potential_matches) {
                const auto& object = pImpl_->object_symbols_[obj_id];
                double confidence = calculateConfidence(source, object);
                if (confidence > best_confidence) {
                    best_confidence = confidence;
                    best_match = obj_id;
                }
            }

            if (!best_match.empty()) {
                corr.object_symbol_id = best_match;
                corr.object_info = pImpl_->object_symbols_[best_match];
                corr.confidence_score = best_confidence;
                corr.status = matchSymbols(source, corr.object_info);

                if (corr.status == CorrespondenceStatus::VERIFIED) {
                    metrics.verified_correspondences++;
                    if (source.is_safety_critical) {
                        metrics.safety_critical_verified++;
                    }
                } else if (corr.status == CorrespondenceStatus::PARTIAL_MATCH) {
                    metrics.partial_correspondences++;
                }
            }
        }

        if (corr.status == CorrespondenceStatus::VERIFIED &&
            corr.confidence_score >= pImpl_->config_.minimum_confidence) {
            corr.requires_manual_review = false;
        } else {
            corr.requires_manual_review = true;
        }

        pImpl_->correspondences_[source_id] = corr;
    }

    // Count safety critical symbols
    for (const auto& [id, symbol] : pImpl_->source_symbols_) {
        if (symbol.is_safety_critical ||
            pImpl_->safety_critical_functions_.count(symbol.name) > 0) {
            auto it = pImpl_->correspondences_.find(id);
            if (it != pImpl_->correspondences_.end()) {
                if (it->second.status != CorrespondenceStatus::VERIFIED) {
                    metrics.safety_critical_issues++;
                }
            }
        }
    }

    // Calculate rates
    if (metrics.total_source_symbols > 0) {
        metrics.overall_correspondence_rate =
            100.0 * metrics.verified_correspondences / metrics.total_source_symbols;
    }

    size_t total_safety_critical = metrics.safety_critical_verified + metrics.safety_critical_issues;
    if (total_safety_critical > 0) {
        metrics.safety_critical_rate =
            100.0 * metrics.safety_critical_verified / total_safety_critical;
    } else {
        metrics.safety_critical_rate = 100.0;
    }

    // Determine DAL compliance
    metrics.meets_dal_a_requirements =
        metrics.safety_critical_rate >= 100.0 && metrics.safety_critical_issues == 0;
    metrics.meets_dal_b_requirements =
        metrics.safety_critical_rate >= 95.0;

    pImpl_->cached_metrics_ = metrics;
    pImpl_->metrics_valid_ = true;

    return metrics;
}

std::vector<std::string> SourceObjectCorrespondenceAnalyzer::findPotentialMatches(
    const SourceSymbol& source) {
    std::vector<std::string> matches;

    for (const auto& [id, object] : pImpl_->object_symbols_) {
        if (object.type != SymbolType::FUNCTION) continue;
        if (!object.is_defined) continue;

        // Direct name match
        if (object.name == source.name ||
            object.demangled_name == source.name) {
            matches.push_back(id);
            continue;
        }

        // Check for qualified name match (class::method)
        if (!source.parent_class.empty()) {
            std::string qualified = source.parent_class + "::" + source.name;
            if (object.demangled_name.find(qualified) != std::string::npos) {
                matches.push_back(id);
                continue;
            }
        }

        // Check for partial match in demangled name
        if (object.demangled_name.find(source.name) != std::string::npos) {
            matches.push_back(id);
        }
    }

    return matches;
}

CorrespondenceStatus SourceObjectCorrespondenceAnalyzer::matchSymbols(
    const SourceSymbol& source, const ObjectSymbol& object) {

    // Check for full match
    if (source.name == object.name || source.name == object.demangled_name) {
        if (signatureMatches(source, object)) {
            return CorrespondenceStatus::VERIFIED;
        } else {
            return CorrespondenceStatus::PARTIAL_MATCH;
        }
    }

    // Check for qualified name match
    if (!source.parent_class.empty()) {
        std::string qualified = source.parent_class + "::" + source.name;
        if (object.demangled_name.find(qualified) != std::string::npos) {
            return CorrespondenceStatus::VERIFIED;
        }
    }

    // Partial match if name is contained
    if (object.demangled_name.find(source.name) != std::string::npos) {
        return CorrespondenceStatus::PARTIAL_MATCH;
    }

    return CorrespondenceStatus::MISMATCH;
}

double SourceObjectCorrespondenceAnalyzer::calculateConfidence(
    const SourceSymbol& source, const ObjectSymbol& object) {
    double confidence = 0.0;

    // Exact name match
    if (source.name == object.name || source.name == object.demangled_name) {
        confidence += 0.5;
    } else if (object.demangled_name.find(source.name) != std::string::npos) {
        confidence += 0.3;
    }

    // Signature match
    if (signatureMatches(source, object)) {
        confidence += 0.3;
    }

    // Section match (functions should be in .text)
    if (source.type == SymbolType::FUNCTION && object.section == ".text") {
        confidence += 0.1;
    }

    // Debug info match
    if (object.debug_info.count("source_file") > 0) {
        if (object.debug_info.at("source_file").find(
                fs::path(source.file_path).filename().string()) != std::string::npos) {
            confidence += 0.1;
        }
    }

    return std::min(1.0, confidence);
}

bool SourceObjectCorrespondenceAnalyzer::signatureMatches(
    const SourceSymbol& source, const ObjectSymbol& object) const {

    if (!pImpl_->config_.require_exact_signature) {
        return true;
    }

    // Compare return type and parameters if available
    // This is a simplified check; full signature comparison would require
    // parsing the demangled name
    return object.demangled_name.find(source.name) != std::string::npos;
}

bool SourceObjectCorrespondenceAnalyzer::detectInlining(const SourceSymbol& source) {
    // Check if function is marked inline
    if (source.is_inline) return true;

    // Check if function is small (likely candidate for inlining)
    if (source.source_line_count > 0 && source.source_line_count <= 10) {
        return true;
    }

    // Check for inline hints
    if (source.signature.find("inline") != std::string::npos) {
        return true;
    }

    return false;
}

bool SourceObjectCorrespondenceAnalyzer::detectDeadCodeElimination(
    const SourceSymbol& source) {

    // Static functions that aren't called may be eliminated
    if (source.is_static) return true;

    // Functions in anonymous namespaces
    if (source.namespace_scope.find("anonymous") != std::string::npos) {
        return true;
    }

    return false;
}

std::vector<DeadCodeDetection> SourceObjectCorrespondenceAnalyzer::detectDeadCode() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    // Run analysis if not already done
    if (!pImpl_->metrics_valid_) {
        analyzeCorrespondence();
    }

    return pImpl_->dead_code_detections_;
}

std::vector<OptimizationDetection> SourceObjectCorrespondenceAnalyzer::detectOptimizations() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    pImpl_->optimization_detections_.clear();

    for (const auto& [id, corr] : pImpl_->correspondences_) {
        if (corr.status == CorrespondenceStatus::INLINED) {
            OptimizationDetection opt;
            opt.function_name = corr.source_info.name;
            opt.optimization_type = "FUNCTION_INLINING";
            opt.description = "Function was inlined by compiler";
            opt.affects_safety_critical = corr.source_info.is_safety_critical;
            opt.is_acceptable = pImpl_->config_.allow_inlining;
            opt.acceptance_rationale = opt.is_acceptable ?
                "Inlining is acceptable per project configuration" :
                "Inlining may affect traceability for safety critical code";
            opt.evidence.push_back("Source function not found in object symbol table");
            pImpl_->optimization_detections_.push_back(opt);
        }

        if (corr.status == CorrespondenceStatus::OPTIMIZATION_REMOVED) {
            OptimizationDetection opt;
            opt.function_name = corr.source_info.name;
            opt.optimization_type = "DEAD_CODE_ELIMINATION";
            opt.description = "Function was removed by dead code elimination";
            opt.affects_safety_critical = corr.source_info.is_safety_critical;
            opt.is_acceptable = !corr.source_info.is_safety_critical;
            opt.acceptance_rationale = opt.is_acceptable ?
                "Dead code elimination acceptable for non safety critical code" :
                "VIOLATION: Safety critical code was removed by optimizer";
            opt.evidence.push_back("No matching object code found for source function");
            pImpl_->optimization_detections_.push_back(opt);
        }
    }

    return pImpl_->optimization_detections_;
}

std::vector<std::string> SourceObjectCorrespondenceAnalyzer::verifySafetyCriticalPresence() {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<std::string> missing;

    for (const auto& func_name : pImpl_->safety_critical_functions_) {
        bool found = false;
        for (const auto& [id, obj] : pImpl_->object_symbols_) {
            if (obj.type == SymbolType::FUNCTION && obj.is_defined) {
                if (obj.name == func_name ||
                    obj.demangled_name.find(func_name) != std::string::npos) {
                    found = true;
                    break;
                }
            }
        }
        if (!found) {
            missing.push_back(func_name);
        }
    }

    return missing;
}

CorrespondenceComplianceResult SourceObjectCorrespondenceAnalyzer::assessCompliance() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    CorrespondenceComplianceResult result{};
    result.metrics = pImpl_->metrics_valid_ ? pImpl_->cached_metrics_ : CorrespondenceMetrics{};
    result.assessed_dal = pImpl_->config_.dal_level;
    result.assessment_date = pImpl_->formatDate(std::chrono::system_clock::now());

    // Check safety critical verification
    result.all_safety_critical_verified = (result.metrics.safety_critical_issues == 0);
    if (!result.all_safety_critical_verified) {
        result.violations.push_back(
            "CR-SW-07 VIOLATION: " + std::to_string(result.metrics.safety_critical_issues) +
            " safety critical functions have correspondence issues");
        result.cr_sw_07_findings.push_back(
            "Not all safety critical source functions verified in object code");
    }

    // Check for unexpected code removal
    result.no_unexpected_removals = (result.metrics.optimized_out_paths == 0);
    if (!result.no_unexpected_removals) {
        for (const auto& dcd : pImpl_->dead_code_detections_) {
            if (dcd.is_safety_critical) {
                result.violations.push_back(
                    "CR-SW-07 VIOLATION: Safety critical function '" + dcd.symbol_name +
                    "' removed by compiler optimization");
            }
        }
    }

    // Check optimization acceptability
    result.optimization_acceptable = true;
    for (const auto& opt : pImpl_->optimization_detections_) {
        if (!opt.is_acceptable) {
            result.optimization_acceptable = false;
            result.violations.push_back(
                "Unacceptable optimization detected: " + opt.optimization_type +
                " on function '" + opt.function_name + "'");
        }
    }

    // Overall compliance
    result.is_compliant = result.all_safety_critical_verified &&
                          result.no_unexpected_removals &&
                          result.optimization_acceptable;

    // Generate compliance statement
    if (result.is_compliant) {
        result.compliance_statement =
            "Source to object code correspondence analysis confirms compliance with "
            "DO-178C CR-SW-07 requirements. All safety critical source code has been "
            "verified to exist in compiled object code with no unauthorized "
            "compiler optimization removals.";
    } else {
        result.compliance_statement =
            "Source to object code correspondence analysis found " +
            std::to_string(result.violations.size()) +
            " compliance violations that must be resolved before certification.";
    }

    // Add recommendations
    if (!result.all_safety_critical_verified) {
        result.recommendations.push_back(
            "Review and resolve all safety critical correspondence issues");
    }
    if (!result.no_unexpected_removals) {
        result.recommendations.push_back(
            "Disable aggressive compiler optimizations for safety critical code paths");
        result.recommendations.push_back(
            "Use __attribute__((used)) or volatile to prevent dead code elimination");
    }
    if (!result.optimization_acceptable) {
        result.recommendations.push_back(
            "Review compiler optimization settings and disable unsafe optimizations");
    }

    // DR-FCC-01 findings
    if (pImpl_->config_.dal_level == DesignAssuranceLevel::DAL_A &&
        !result.metrics.meets_dal_a_requirements) {
        result.dr_fcc_01_findings.push_back(
            "DAL A correspondence requirements not fully met");
    }

    return result;
}

bool SourceObjectCorrespondenceAnalyzer::validateCertificationReadiness() const {
    auto compliance = assessCompliance();
    return compliance.is_compliant && compliance.all_safety_critical_verified;
}

std::vector<SymbolCorrespondence> SourceObjectCorrespondenceAnalyzer::getAllCorrespondences() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<SymbolCorrespondence> result;
    for (const auto& [id, corr] : pImpl_->correspondences_) {
        result.push_back(corr);
    }
    return result;
}

std::vector<SymbolCorrespondence> SourceObjectCorrespondenceAnalyzer::getCorrespondencesWithIssues() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::vector<SymbolCorrespondence> result;
    for (const auto& [id, corr] : pImpl_->correspondences_) {
        if (corr.status != CorrespondenceStatus::VERIFIED) {
            result.push_back(corr);
        }
    }
    return result;
}

std::optional<SymbolCorrespondence> SourceObjectCorrespondenceAnalyzer::getCorrespondence(
    const std::string& symbol_name) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    for (const auto& [id, corr] : pImpl_->correspondences_) {
        if (corr.source_info.name == symbol_name) {
            return corr;
        }
    }
    return std::nullopt;
}

CorrespondenceMetrics SourceObjectCorrespondenceAnalyzer::getMetrics() const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    return pImpl_->cached_metrics_;
}

void SourceObjectCorrespondenceAnalyzer::linkOFPGenerator(
    std::shared_ptr<ObjectFilePackageGenerator> ofp_generator) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);
    pImpl_->ofp_generator_ = ofp_generator;
}

SymbolCorrespondence SourceObjectCorrespondenceAnalyzer::analyzeFunction(
    const std::string& function_name) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    for (const auto& [id, corr] : pImpl_->correspondences_) {
        if (corr.source_info.name == function_name) {
            return corr;
        }
    }

    // Not in cache, look up source symbol
    SymbolCorrespondence result;
    result.status = CorrespondenceStatus::NOT_ANALYZED;

    for (const auto& [id, source] : pImpl_->source_symbols_) {
        if (source.name == function_name) {
            result.source_symbol_id = id;
            result.source_info = source;
            result.analysis_time = std::chrono::system_clock::now();

            // Try to find match
            std::vector<std::string> matches = findPotentialMatches(source);
            if (!matches.empty()) {
                result.object_symbol_id = matches[0];
                result.object_info = pImpl_->object_symbols_[matches[0]];
                result.status = matchSymbols(source, result.object_info);
                result.confidence_score = calculateConfidence(source, result.object_info);
            } else {
                result.status = CorrespondenceStatus::MISSING_SYMBOL;
            }

            pImpl_->correspondences_[id] = result;
            break;
        }
    }

    return result;
}

ControlFlowCorrespondence SourceObjectCorrespondenceAnalyzer::verifyControlFlow(
    const std::string& function_name) {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    ControlFlowCorrespondence result;
    result.function_name = function_name;
    result.cfg_matches = false;
    result.structural_similarity = 0.0;
    result.source_basic_blocks = 0;
    result.object_basic_blocks = 0;
    result.source_edges = 0;
    result.object_edges = 0;

    buildSourceCFG(function_name);
    buildObjectCFG(function_name);

    auto source_it = pImpl_->source_cfgs_.find(function_name);
    auto object_it = pImpl_->object_cfgs_.find(function_name);

    if (source_it == pImpl_->source_cfgs_.end()) {
        result.missing_paths.push_back("Source CFG not available for " + function_name);
        return result;
    }

    if (object_it == pImpl_->object_cfgs_.end()) {
        result.missing_paths.push_back("Object CFG not available for " + function_name);
        return result;
    }

    const auto& source_cfg = source_it->second;
    const auto& object_cfg = object_it->second;

    result.source_basic_blocks = source_cfg.total_blocks;
    result.object_basic_blocks = object_cfg.total_blocks;
    result.source_edges = source_cfg.total_edges;
    result.object_edges = object_cfg.total_edges;

    result.structural_similarity = computeCFGSimilarity(function_name);

    auto missing = findMissingPaths(function_name);
    result.missing_paths = missing;

    for (const auto& [src_id, src_block] : source_cfg.blocks) {
        for (const auto& [obj_id, obj_block] : object_cfg.blocks) {
            if (src_block.block_type == obj_block.block_type) {
                result.block_mapping[src_id] = obj_id;
                break;
            }
        }
    }

    double block_ratio = 0.0;
    if (source_cfg.total_blocks > 0) {
        block_ratio = static_cast<double>(object_cfg.total_blocks) /
                      static_cast<double>(source_cfg.total_blocks);
    }

    double edge_ratio = 0.0;
    if (source_cfg.total_edges > 0) {
        edge_ratio = static_cast<double>(object_cfg.total_edges) /
                     static_cast<double>(source_cfg.total_edges);
    }

    bool block_count_acceptable = (block_ratio >= 0.7 && block_ratio <= 1.5) ||
                                   (source_cfg.total_blocks == 0 && object_cfg.total_blocks == 0);
    bool edge_count_acceptable = (edge_ratio >= 0.7 && edge_ratio <= 1.5) ||
                                  (source_cfg.total_edges == 0 && object_cfg.total_edges == 0);

    result.cfg_matches = block_count_acceptable && edge_count_acceptable &&
                         result.structural_similarity >= pImpl_->config_.minimum_confidence &&
                         result.missing_paths.empty();

    pImpl_->control_flow_results_[function_name] = result;

    return result;
}

void SourceObjectCorrespondenceAnalyzer::buildSourceCFG(const std::string& function_name) {
    ControlFlowGraphData cfg;
    cfg.function_name = function_name;
    cfg.total_blocks = 0;
    cfg.total_edges = 0;

    const SourceSymbol* source = nullptr;
    for (const auto& [id, symbol] : pImpl_->source_symbols_) {
        if (symbol.name == function_name ||
            symbol.demangled_name == function_name) {
            source = &symbol;
            break;
        }
    }

    if (!source) {
        return;
    }

    std::ifstream file(source->file_path);
    if (!file.is_open()) {
        pImpl_->source_cfgs_[function_name] = cfg;
        return;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();

    size_t func_start = content.find(function_name);
    if (func_start == std::string::npos) {
        pImpl_->source_cfgs_[function_name] = cfg;
        return;
    }

    size_t brace_start = content.find('{', func_start);
    if (brace_start == std::string::npos) {
        pImpl_->source_cfgs_[function_name] = cfg;
        return;
    }

    int brace_count = 1;
    size_t pos = brace_start + 1;
    size_t func_end = std::string::npos;
    while (pos < content.size() && brace_count > 0) {
        if (content[pos] == '{') brace_count++;
        else if (content[pos] == '}') brace_count--;
        if (brace_count == 0) {
            func_end = pos;
        }
        pos++;
    }

    if (func_end == std::string::npos) {
        pImpl_->source_cfgs_[function_name] = cfg;
        return;
    }

    std::string func_body = content.substr(brace_start, func_end - brace_start + 1);

    CFGBasicBlock entry_block;
    entry_block.id = "BB_entry";
    entry_block.is_entry = true;
    entry_block.is_exit = false;
    entry_block.is_loop_header = false;
    entry_block.block_type = "ENTRY";
    entry_block.start_line = source->line_number;
    entry_block.instruction_count = 0;
    cfg.blocks[entry_block.id] = entry_block;
    cfg.entry_block_id = entry_block.id;

    int block_counter = 0;
    std::string current_block_id = "BB_entry";
    std::vector<std::string> pending_edges;

    std::regex if_regex(R"(\bif\s*\()");
    std::regex else_regex(R"(\belse\b)");
    std::regex while_regex(R"(\bwhile\s*\()");
    std::regex for_regex(R"(\bfor\s*\()");
    std::regex do_regex(R"(\bdo\s*\{)");
    std::regex switch_regex(R"(\bswitch\s*\()");
    std::regex case_regex(R"(\bcase\s+)");
    std::regex return_regex(R"(\breturn\b)");
    std::regex break_regex(R"(\bbreak\b)");
    std::regex continue_regex(R"(\bcontinue\b)");
    std::regex goto_regex(R"(\bgoto\s+\w+)");

    std::sregex_iterator iter_end;
    size_t line_num = source->line_number;

    std::sregex_iterator if_iter(func_body.begin(), func_body.end(), if_regex);
    while (if_iter != iter_end) {
        block_counter++;
        CFGBasicBlock block;
        block.id = "BB_if_" + std::to_string(block_counter);
        block.is_entry = false;
        block.is_exit = false;
        block.is_loop_header = false;
        block.block_type = "CONDITIONAL";
        block.start_line = line_num + std::count(func_body.begin(),
                                                   func_body.begin() + if_iter->position(), '\n');
        block.instruction_count = 1;
        cfg.blocks[block.id] = block;

        cfg.edges.push_back({current_block_id, block.id});
        cfg.blocks[current_block_id].successors.push_back(block.id);
        cfg.blocks[block.id].predecessors.push_back(current_block_id);

        block_counter++;
        CFGBasicBlock then_block;
        then_block.id = "BB_then_" + std::to_string(block_counter);
        then_block.is_entry = false;
        then_block.is_exit = false;
        then_block.is_loop_header = false;
        then_block.block_type = "THEN";
        then_block.instruction_count = 1;
        cfg.blocks[then_block.id] = then_block;
        cfg.edges.push_back({block.id, then_block.id});
        cfg.blocks[block.id].successors.push_back(then_block.id);
        cfg.blocks[then_block.id].predecessors.push_back(block.id);

        block_counter++;
        CFGBasicBlock else_block;
        else_block.id = "BB_else_" + std::to_string(block_counter);
        else_block.is_entry = false;
        else_block.is_exit = false;
        else_block.is_loop_header = false;
        else_block.block_type = "ELSE";
        else_block.instruction_count = 1;
        cfg.blocks[else_block.id] = else_block;
        cfg.edges.push_back({block.id, else_block.id});
        cfg.blocks[block.id].successors.push_back(else_block.id);
        cfg.blocks[else_block.id].predecessors.push_back(block.id);

        ++if_iter;
    }

    std::sregex_iterator while_iter(func_body.begin(), func_body.end(), while_regex);
    while (while_iter != iter_end) {
        block_counter++;
        CFGBasicBlock block;
        block.id = "BB_while_" + std::to_string(block_counter);
        block.is_entry = false;
        block.is_exit = false;
        block.is_loop_header = true;
        block.block_type = "LOOP_HEADER";
        block.start_line = line_num + std::count(func_body.begin(),
                                                   func_body.begin() + while_iter->position(), '\n');
        block.instruction_count = 1;
        cfg.blocks[block.id] = block;
        cfg.loop_headers[block.id] = block_counter;

        block_counter++;
        CFGBasicBlock body_block;
        body_block.id = "BB_loop_body_" + std::to_string(block_counter);
        body_block.is_entry = false;
        body_block.is_exit = false;
        body_block.is_loop_header = false;
        body_block.block_type = "LOOP_BODY";
        body_block.instruction_count = 1;
        cfg.blocks[body_block.id] = body_block;
        cfg.edges.push_back({block.id, body_block.id});
        cfg.blocks[block.id].successors.push_back(body_block.id);
        cfg.blocks[body_block.id].predecessors.push_back(block.id);

        cfg.edges.push_back({body_block.id, block.id});
        cfg.blocks[body_block.id].successors.push_back(block.id);
        cfg.blocks[block.id].predecessors.push_back(body_block.id);

        ++while_iter;
    }

    std::sregex_iterator for_iter(func_body.begin(), func_body.end(), for_regex);
    while (for_iter != iter_end) {
        block_counter++;
        CFGBasicBlock block;
        block.id = "BB_for_" + std::to_string(block_counter);
        block.is_entry = false;
        block.is_exit = false;
        block.is_loop_header = true;
        block.block_type = "LOOP_HEADER";
        block.start_line = line_num + std::count(func_body.begin(),
                                                   func_body.begin() + for_iter->position(), '\n');
        block.instruction_count = 1;
        cfg.blocks[block.id] = block;
        cfg.loop_headers[block.id] = block_counter;

        block_counter++;
        CFGBasicBlock body_block;
        body_block.id = "BB_for_body_" + std::to_string(block_counter);
        body_block.is_entry = false;
        body_block.is_exit = false;
        body_block.is_loop_header = false;
        body_block.block_type = "LOOP_BODY";
        body_block.instruction_count = 1;
        cfg.blocks[body_block.id] = body_block;
        cfg.edges.push_back({block.id, body_block.id});
        cfg.blocks[block.id].successors.push_back(body_block.id);
        cfg.blocks[body_block.id].predecessors.push_back(block.id);

        cfg.edges.push_back({body_block.id, block.id});
        cfg.blocks[body_block.id].successors.push_back(block.id);
        cfg.blocks[block.id].predecessors.push_back(body_block.id);

        ++for_iter;
    }

    std::sregex_iterator switch_iter(func_body.begin(), func_body.end(), switch_regex);
    while (switch_iter != iter_end) {
        block_counter++;
        CFGBasicBlock block;
        block.id = "BB_switch_" + std::to_string(block_counter);
        block.is_entry = false;
        block.is_exit = false;
        block.is_loop_header = false;
        block.block_type = "SWITCH";
        block.start_line = line_num + std::count(func_body.begin(),
                                                   func_body.begin() + switch_iter->position(), '\n');
        block.instruction_count = 1;
        cfg.blocks[block.id] = block;
        ++switch_iter;
    }

    std::sregex_iterator return_iter(func_body.begin(), func_body.end(), return_regex);
    std::vector<std::string> exit_blocks;
    while (return_iter != iter_end) {
        block_counter++;
        CFGBasicBlock block;
        block.id = "BB_return_" + std::to_string(block_counter);
        block.is_entry = false;
        block.is_exit = true;
        block.is_loop_header = false;
        block.block_type = "RETURN";
        block.start_line = line_num + std::count(func_body.begin(),
                                                   func_body.begin() + return_iter->position(), '\n');
        block.instruction_count = 1;
        cfg.blocks[block.id] = block;
        exit_blocks.push_back(block.id);
        ++return_iter;
    }

    if (exit_blocks.empty()) {
        block_counter++;
        CFGBasicBlock exit_block;
        exit_block.id = "BB_exit";
        exit_block.is_entry = false;
        exit_block.is_exit = true;
        exit_block.is_loop_header = false;
        exit_block.block_type = "EXIT";
        exit_block.instruction_count = 0;
        cfg.blocks[exit_block.id] = exit_block;
        exit_blocks.push_back(exit_block.id);
    }

    cfg.exit_block_ids = exit_blocks;
    cfg.total_blocks = cfg.blocks.size();
    cfg.total_edges = cfg.edges.size();

    pImpl_->source_cfgs_[function_name] = cfg;
}

void SourceObjectCorrespondenceAnalyzer::buildObjectCFG(const std::string& function_name) {
    ControlFlowGraphData cfg;
    cfg.function_name = function_name;
    cfg.total_blocks = 0;
    cfg.total_edges = 0;

    const ObjectSymbol* object = nullptr;
    std::string object_file;
    for (const auto& [id, symbol] : pImpl_->object_symbols_) {
        if (symbol.type == SymbolType::FUNCTION && symbol.is_defined) {
            if (symbol.name == function_name ||
                symbol.demangled_name == function_name ||
                symbol.demangled_name.find(function_name) != std::string::npos) {
                object = &symbol;
                object_file = symbol.object_file;
                break;
            }
        }
    }

    if (!object || object_file.empty()) {
        pImpl_->object_cfgs_[function_name] = cfg;
        return;
    }

    std::string disasm = getDisassembly(object_file, function_name);
    if (disasm.empty()) {
        pImpl_->object_cfgs_[function_name] = cfg;
        return;
    }

    CFGBasicBlock entry_block;
    entry_block.id = "OBJ_BB_entry";
    entry_block.is_entry = true;
    entry_block.is_exit = false;
    entry_block.is_loop_header = false;
    entry_block.block_type = "ENTRY";
    entry_block.start_address = object->address;
    entry_block.instruction_count = 0;
    cfg.blocks[entry_block.id] = entry_block;
    cfg.entry_block_id = entry_block.id;

    int block_counter = 0;
    std::string current_block_id = entry_block.id;
    uint64_t current_address = object->address;

    std::istringstream stream(disasm);
    std::string line;

    std::regex addr_regex(R"(^\s*([0-9a-fA-F]+):)");
    std::regex jmp_regex(R"(\b(jmp|je|jne|jz|jnz|jg|jge|jl|jle|ja|jae|jb|jbe|jc|jnc|jo|jno|js|jns|jp|jnp|jcxz|jecxz|jrcxz|loop|loope|loopne|loopnz|loopz)\b)", std::regex::icase);
    std::regex call_regex(R"(\bcall\b)", std::regex::icase);
    std::regex ret_regex(R"(\b(ret|retn|retf)\b)", std::regex::icase);
    std::regex branch_regex(R"(\bb\b|\bbl\b|\bbeq\b|\bbne\b|\bbgt\b|\bblt\b|\bble\b|\bbge\b|\bcbz\b|\bcbnz\b)", std::regex::icase);

    std::vector<std::string> exit_blocks;
    bool in_function = false;

    while (std::getline(stream, line)) {
        if (line.find("<" + function_name + ">:") != std::string::npos ||
            line.find("<" + object->demangled_name + ">:") != std::string::npos) {
            in_function = true;
            continue;
        }

        if (!in_function) continue;

        if (line.empty() || (line.find("<") != std::string::npos &&
            line.find(">:") != std::string::npos &&
            line.find(function_name) == std::string::npos)) {
            break;
        }

        std::smatch addr_match;
        if (std::regex_search(line, addr_match, addr_regex)) {
            try {
                current_address = std::stoull(addr_match[1].str(), nullptr, 16);
            } catch (...) {
            }
        }

        cfg.blocks[current_block_id].instruction_count++;

        std::smatch jmp_match;
        if (std::regex_search(line, jmp_match, jmp_regex)) {
            block_counter++;
            std::string jump_type = jmp_match[1].str();
            std::transform(jump_type.begin(), jump_type.end(), jump_type.begin(), ::tolower);

            bool is_conditional = (jump_type != "jmp");
            bool is_loop = (jump_type.substr(0, 4) == "loop");

            CFGBasicBlock branch_block;
            branch_block.id = "OBJ_BB_" + std::to_string(block_counter);
            branch_block.is_entry = false;
            branch_block.is_exit = false;
            branch_block.is_loop_header = is_loop;
            branch_block.block_type = is_conditional ? "CONDITIONAL" : "UNCONDITIONAL";
            branch_block.start_address = current_address;
            branch_block.instruction_count = 1;
            cfg.blocks[branch_block.id] = branch_block;

            cfg.edges.push_back({current_block_id, branch_block.id});
            cfg.blocks[current_block_id].successors.push_back(branch_block.id);
            cfg.blocks[branch_block.id].predecessors.push_back(current_block_id);

            if (is_conditional) {
                block_counter++;
                CFGBasicBlock target_block;
                target_block.id = "OBJ_BB_target_" + std::to_string(block_counter);
                target_block.is_entry = false;
                target_block.is_exit = false;
                target_block.is_loop_header = false;
                target_block.block_type = "TARGET";
                target_block.instruction_count = 0;
                cfg.blocks[target_block.id] = target_block;
                cfg.edges.push_back({branch_block.id, target_block.id});
                cfg.blocks[branch_block.id].successors.push_back(target_block.id);
                cfg.blocks[target_block.id].predecessors.push_back(branch_block.id);

                block_counter++;
                CFGBasicBlock fallthrough_block;
                fallthrough_block.id = "OBJ_BB_fall_" + std::to_string(block_counter);
                fallthrough_block.is_entry = false;
                fallthrough_block.is_exit = false;
                fallthrough_block.is_loop_header = false;
                fallthrough_block.block_type = "FALLTHROUGH";
                fallthrough_block.instruction_count = 0;
                cfg.blocks[fallthrough_block.id] = fallthrough_block;
                cfg.edges.push_back({branch_block.id, fallthrough_block.id});
                cfg.blocks[branch_block.id].successors.push_back(fallthrough_block.id);
                cfg.blocks[fallthrough_block.id].predecessors.push_back(branch_block.id);

                current_block_id = fallthrough_block.id;
            } else {
                current_block_id = branch_block.id;
            }

            if (is_loop) {
                cfg.loop_headers[branch_block.id] = block_counter;
            }
        }

        std::smatch branch_match;
        if (std::regex_search(line, branch_match, branch_regex)) {
            block_counter++;
            CFGBasicBlock branch_block;
            branch_block.id = "OBJ_BB_arm_" + std::to_string(block_counter);
            branch_block.is_entry = false;
            branch_block.is_exit = false;
            branch_block.is_loop_header = false;
            branch_block.block_type = "CONDITIONAL";
            branch_block.start_address = current_address;
            branch_block.instruction_count = 1;
            cfg.blocks[branch_block.id] = branch_block;

            cfg.edges.push_back({current_block_id, branch_block.id});
            cfg.blocks[current_block_id].successors.push_back(branch_block.id);
            cfg.blocks[branch_block.id].predecessors.push_back(current_block_id);

            current_block_id = branch_block.id;
        }

        std::smatch ret_match;
        if (std::regex_search(line, ret_match, ret_regex)) {
            block_counter++;
            CFGBasicBlock ret_block;
            ret_block.id = "OBJ_BB_ret_" + std::to_string(block_counter);
            ret_block.is_entry = false;
            ret_block.is_exit = true;
            ret_block.is_loop_header = false;
            ret_block.block_type = "RETURN";
            ret_block.start_address = current_address;
            ret_block.instruction_count = 1;
            cfg.blocks[ret_block.id] = ret_block;

            cfg.edges.push_back({current_block_id, ret_block.id});
            cfg.blocks[current_block_id].successors.push_back(ret_block.id);
            cfg.blocks[ret_block.id].predecessors.push_back(current_block_id);

            exit_blocks.push_back(ret_block.id);
            current_block_id = ret_block.id;
        }

        std::smatch call_match;
        if (std::regex_search(line, call_match, call_regex)) {
            block_counter++;
            CFGBasicBlock call_block;
            call_block.id = "OBJ_BB_call_" + std::to_string(block_counter);
            call_block.is_entry = false;
            call_block.is_exit = false;
            call_block.is_loop_header = false;
            call_block.block_type = "CALL";
            call_block.start_address = current_address;
            call_block.instruction_count = 1;
            cfg.blocks[call_block.id] = call_block;

            cfg.edges.push_back({current_block_id, call_block.id});
            cfg.blocks[current_block_id].successors.push_back(call_block.id);
            cfg.blocks[call_block.id].predecessors.push_back(current_block_id);

            current_block_id = call_block.id;
        }
    }

    if (exit_blocks.empty()) {
        block_counter++;
        CFGBasicBlock exit_block;
        exit_block.id = "OBJ_BB_exit";
        exit_block.is_entry = false;
        exit_block.is_exit = true;
        exit_block.is_loop_header = false;
        exit_block.block_type = "EXIT";
        exit_block.instruction_count = 0;
        cfg.blocks[exit_block.id] = exit_block;

        cfg.edges.push_back({current_block_id, exit_block.id});
        exit_blocks.push_back(exit_block.id);
    }

    cfg.exit_block_ids = exit_blocks;
    cfg.total_blocks = cfg.blocks.size();
    cfg.total_edges = cfg.edges.size();

    pImpl_->object_cfgs_[function_name] = cfg;
}

double SourceObjectCorrespondenceAnalyzer::computeCFGSimilarity(
    const std::string& function_name) {

    auto source_it = pImpl_->source_cfgs_.find(function_name);
    auto object_it = pImpl_->object_cfgs_.find(function_name);

    if (source_it == pImpl_->source_cfgs_.end() ||
        object_it == pImpl_->object_cfgs_.end()) {
        return 0.0;
    }

    const auto& source_cfg = source_it->second;
    const auto& object_cfg = object_it->second;

    if (source_cfg.total_blocks == 0 && object_cfg.total_blocks == 0) {
        return 1.0;
    }

    if (source_cfg.total_blocks == 0 || object_cfg.total_blocks == 0) {
        return 0.0;
    }

    double block_similarity = 0.0;
    size_t max_blocks = std::max(source_cfg.total_blocks, object_cfg.total_blocks);
    size_t min_blocks = std::min(source_cfg.total_blocks, object_cfg.total_blocks);
    block_similarity = static_cast<double>(min_blocks) / static_cast<double>(max_blocks);

    double edge_similarity = 0.0;
    size_t max_edges = std::max(source_cfg.total_edges, object_cfg.total_edges);
    size_t min_edges = std::min(source_cfg.total_edges, object_cfg.total_edges);
    if (max_edges > 0) {
        edge_similarity = static_cast<double>(min_edges) / static_cast<double>(max_edges);
    } else {
        edge_similarity = 1.0;
    }

    size_t source_conditionals = 0;
    size_t source_loops = 0;
    size_t source_returns = 0;
    for (const auto& [id, block] : source_cfg.blocks) {
        if (block.block_type == "CONDITIONAL") source_conditionals++;
        if (block.block_type == "LOOP_HEADER") source_loops++;
        if (block.block_type == "RETURN") source_returns++;
    }

    size_t object_conditionals = 0;
    size_t object_loops = 0;
    size_t object_returns = 0;
    for (const auto& [id, block] : object_cfg.blocks) {
        if (block.block_type == "CONDITIONAL") object_conditionals++;
        if (block.block_type == "LOOP_HEADER") object_loops++;
        if (block.block_type == "RETURN") object_returns++;
    }

    double conditional_similarity = 0.0;
    if (source_conditionals + object_conditionals > 0) {
        size_t max_cond = std::max(source_conditionals, object_conditionals);
        size_t min_cond = std::min(source_conditionals, object_conditionals);
        conditional_similarity = static_cast<double>(min_cond) / static_cast<double>(max_cond);
    } else {
        conditional_similarity = 1.0;
    }

    double loop_similarity = 0.0;
    if (source_loops + object_loops > 0) {
        size_t max_loop = std::max(source_loops, object_loops);
        size_t min_loop = std::min(source_loops, object_loops);
        loop_similarity = static_cast<double>(min_loop) / static_cast<double>(max_loop);
    } else {
        loop_similarity = 1.0;
    }

    double return_similarity = 0.0;
    if (source_returns + object_returns > 0) {
        size_t max_ret = std::max(source_returns, object_returns);
        size_t min_ret = std::min(source_returns, object_returns);
        return_similarity = static_cast<double>(min_ret) / static_cast<double>(max_ret);
    } else {
        return_similarity = 1.0;
    }

    double structural_similarity = (block_similarity * 0.25) +
                                    (edge_similarity * 0.25) +
                                    (conditional_similarity * 0.20) +
                                    (loop_similarity * 0.20) +
                                    (return_similarity * 0.10);

    return std::min(1.0, std::max(0.0, structural_similarity));
}

std::vector<std::string> SourceObjectCorrespondenceAnalyzer::findMissingPaths(
    const std::string& function_name) {

    std::vector<std::string> missing_paths;

    auto source_it = pImpl_->source_cfgs_.find(function_name);
    auto object_it = pImpl_->object_cfgs_.find(function_name);

    if (source_it == pImpl_->source_cfgs_.end()) {
        missing_paths.push_back("Source CFG unavailable");
        return missing_paths;
    }

    if (object_it == pImpl_->object_cfgs_.end()) {
        missing_paths.push_back("Object CFG unavailable");
        return missing_paths;
    }

    const auto& source_cfg = source_it->second;
    const auto& object_cfg = object_it->second;

    size_t source_conditionals = 0;
    size_t object_conditionals = 0;

    for (const auto& [id, block] : source_cfg.blocks) {
        if (block.block_type == "CONDITIONAL") {
            source_conditionals++;
        }
    }

    for (const auto& [id, block] : object_cfg.blocks) {
        if (block.block_type == "CONDITIONAL") {
            object_conditionals++;
        }
    }

    if (source_conditionals > object_conditionals) {
        size_t diff = source_conditionals - object_conditionals;
        missing_paths.push_back("Potential missing conditional branches: " +
                                std::to_string(diff) +
                                " source conditionals not found in object code");
    }

    size_t source_loops = source_cfg.loop_headers.size();
    size_t object_loops = object_cfg.loop_headers.size();

    if (source_loops > object_loops) {
        size_t diff = source_loops - object_loops;
        missing_paths.push_back("Potential missing loop structures: " +
                                std::to_string(diff) +
                                " source loops not found in object code");
    }

    if (source_cfg.exit_block_ids.size() > object_cfg.exit_block_ids.size()) {
        missing_paths.push_back("Potential missing return paths: " +
                                std::to_string(source_cfg.exit_block_ids.size()) +
                                " source returns vs " +
                                std::to_string(object_cfg.exit_block_ids.size()) +
                                " object returns");
    }

    for (const auto& [id, block] : source_cfg.blocks) {
        if (block.successors.size() >= 2 && block.block_type == "CONDITIONAL") {
            bool found_matching = false;
            for (const auto& [obj_id, obj_block] : object_cfg.blocks) {
                if (obj_block.block_type == "CONDITIONAL" &&
                    obj_block.successors.size() >= 2) {
                    found_matching = true;
                    break;
                }
            }
            if (!found_matching && missing_paths.size() < 10) {
                missing_paths.push_back("Source decision point " + id +
                                        " may not have corresponding object code branch");
            }
        }
    }

    return missing_paths;
}

StatusCode SourceObjectCorrespondenceAnalyzer::generateReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLReport();
    return StatusCode::SUCCESS;
}

std::string SourceObjectCorrespondenceAnalyzer::generateHTMLReport() const {
    std::stringstream html;

    html << generateHTMLHeader("Source to Object Correspondence Analysis Report");

    // Executive Summary
    html << "<div class='section'>\n";
    html << "<h2>1. Executive Summary</h2>\n";
    html << generateComplianceSummary();
    html << "</div>\n";

    // Metrics
    html << "<div class='section'>\n";
    html << "<h2>2. Analysis Metrics</h2>\n";
    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Total Source Symbols:</strong></td><td>"
         << pImpl_->cached_metrics_.total_source_symbols << "</td></tr>\n";
    html << "<tr><td><strong>Total Object Symbols:</strong></td><td>"
         << pImpl_->cached_metrics_.total_object_symbols << "</td></tr>\n";
    html << "<tr><td><strong>Verified Correspondences:</strong></td><td>"
         << pImpl_->cached_metrics_.verified_correspondences << "</td></tr>\n";
    html << "<tr><td><strong>Safety Critical Verified:</strong></td><td>"
         << pImpl_->cached_metrics_.safety_critical_verified << "</td></tr>\n";
    html << "<tr><td><strong>Safety Critical Issues:</strong></td><td>"
         << pImpl_->cached_metrics_.safety_critical_issues << "</td></tr>\n";
    html << "<tr><td><strong>Overall Correspondence Rate:</strong></td><td>"
         << std::fixed << std::setprecision(1)
         << pImpl_->cached_metrics_.overall_correspondence_rate << "%</td></tr>\n";
    html << "</table>\n";
    html << "</div>\n";

    // Correspondence Table
    html << "<div class='section'>\n";
    html << "<h2>3. Symbol Correspondence Details</h2>\n";
    html << generateCorrespondenceTable();
    html << "</div>\n";

    // Dead Code Detections
    if (!pImpl_->dead_code_detections_.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>4. Dead Code Detections</h2>\n";
        html << generateDeadCodeTable();
        html << "</div>\n";
    }

    // Optimization Detections
    if (!pImpl_->optimization_detections_.empty()) {
        html << "<div class='section'>\n";
        html << "<h2>5. Compiler Optimization Detections</h2>\n";
        html << generateOptimizationTable();
        html << "</div>\n";
    }

    html << generateHTMLFooter();
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateHTMLHeader(
    const std::string& title) const {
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
    html << ".verified { color: green; font-weight: bold; }\n";
    html << ".issue { color: red; font-weight: bold; }\n";
    html << ".warning { color: orange; }\n";
    html << ".partial { color: #cc7000; }\n";
    html << "</style>\n";
    html << "</head>\n<body>\n";
    html << "<h1>" << title << "</h1>\n";
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateHTMLFooter() const {
    std::stringstream html;
    html << "<div class='section'>\n";
    html << "<h2>Document Control</h2>\n";
    html << "<p>Generated: " << pImpl_->formatDate(std::chrono::system_clock::now()) << "</p>\n";
    html << "<p>Analysis per DO-178C CR-SW-07: Source code to design/requirements traceability</p>\n";
    html << "</div>\n";
    html << "</body>\n</html>\n";
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateCorrespondenceTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Source Symbol</th><th>File</th><th>Line</th><th>Object Symbol</th>"
         << "<th>Status</th><th>Confidence</th><th>Safety Critical</th></tr>\n";

    for (const auto& [id, corr] : pImpl_->correspondences_) {
        html << "<tr>";
        html << "<td>" << corr.source_info.name << "</td>";
        html << "<td>" << fs::path(corr.source_info.file_path).filename().string() << "</td>";
        html << "<td>" << corr.source_info.line_number << "</td>";
        html << "<td>" << (corr.object_symbol_id.empty() ? "N/A" : corr.object_info.demangled_name) << "</td>";
        html << "<td class='" << (corr.status == CorrespondenceStatus::VERIFIED ? "verified" :
                                   corr.status == CorrespondenceStatus::PARTIAL_MATCH ? "partial" : "issue") << "'>"
             << formatStatus(corr.status) << "</td>";
        html << "<td>" << std::fixed << std::setprecision(0)
             << (corr.confidence_score * 100) << "%</td>";
        html << "<td>" << (corr.source_info.is_safety_critical ? "Yes" : "No") << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateDeadCodeTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Symbol</th><th>File</th><th>Line</th><th>Safety Critical</th>"
         << "<th>DAL</th><th>Reason</th></tr>\n";

    for (const auto& dcd : pImpl_->dead_code_detections_) {
        html << "<tr>";
        html << "<td>" << dcd.symbol_name << "</td>";
        html << "<td>" << fs::path(dcd.file_path).filename().string() << "</td>";
        html << "<td>" << dcd.line_number << "</td>";
        html << "<td class='" << (dcd.is_safety_critical ? "issue" : "") << "'>"
             << (dcd.is_safety_critical ? "YES" : "No") << "</td>";
        html << "<td>" << formatDAL(dcd.dal_level) << "</td>";
        html << "<td>" << dcd.detection_reason << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateOptimizationTable() const {
    std::stringstream html;
    html << "<table>\n";
    html << "<tr><th>Function</th><th>Optimization</th><th>Affects Safety</th>"
         << "<th>Acceptable</th><th>Rationale</th></tr>\n";

    for (const auto& opt : pImpl_->optimization_detections_) {
        html << "<tr>";
        html << "<td>" << opt.function_name << "</td>";
        html << "<td>" << opt.optimization_type << "</td>";
        html << "<td class='" << (opt.affects_safety_critical ? "issue" : "") << "'>"
             << (opt.affects_safety_critical ? "YES" : "No") << "</td>";
        html << "<td class='" << (opt.is_acceptable ? "verified" : "issue") << "'>"
             << (opt.is_acceptable ? "Yes" : "NO") << "</td>";
        html << "<td>" << opt.acceptance_rationale << "</td>";
        html << "</tr>\n";
    }

    html << "</table>\n";
    return html.str();
}

std::string SourceObjectCorrespondenceAnalyzer::generateComplianceSummary() const {
    std::stringstream html;

    auto compliance = assessCompliance();

    html << "<table class='info-table'>\n";
    html << "<tr><td><strong>Overall Compliance:</strong></td><td class='"
         << (compliance.is_compliant ? "verified" : "issue") << "'>"
         << (compliance.is_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "</td></tr>\n";
    html << "<tr><td><strong>All Safety Critical Verified:</strong></td><td class='"
         << (compliance.all_safety_critical_verified ? "verified" : "issue") << "'>"
         << (compliance.all_safety_critical_verified ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td><strong>No Unexpected Removals:</strong></td><td class='"
         << (compliance.no_unexpected_removals ? "verified" : "issue") << "'>"
         << (compliance.no_unexpected_removals ? "Yes" : "No") << "</td></tr>\n";
    html << "<tr><td><strong>Optimizations Acceptable:</strong></td><td class='"
         << (compliance.optimization_acceptable ? "verified" : "issue") << "'>"
         << (compliance.optimization_acceptable ? "Yes" : "No") << "</td></tr>\n";
    html << "</table>\n";

    html << "<p>" << compliance.compliance_statement << "</p>\n";

    if (!compliance.violations.empty()) {
        html << "<h3>Violations</h3>\n<ul>\n";
        for (const auto& v : compliance.violations) {
            html << "<li class='issue'>" << v << "</li>\n";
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

std::string SourceObjectCorrespondenceAnalyzer::formatStatus(
    CorrespondenceStatus status) const {
    return CorrespondenceStatusToString(status);
}

std::string SourceObjectCorrespondenceAnalyzer::formatDAL(
    DesignAssuranceLevel dal) const {
    switch (dal) {
        case DesignAssuranceLevel::DAL_A: return "DAL A";
        case DesignAssuranceLevel::DAL_B: return "DAL B";
        case DesignAssuranceLevel::DAL_C: return "DAL C";
        case DesignAssuranceLevel::DAL_D: return "DAL D";
        case DesignAssuranceLevel::DAL_E: return "DAL E";
        default: return "Unknown";
    }
}

StatusCode SourceObjectCorrespondenceAnalyzer::generateCRSW07Report(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("DO-178C CR-SW-07 Compliance Report");

    file << "<div class='section'>\n";
    file << "<h2>CR-SW-07: Source Code to Object Code Correspondence</h2>\n";
    file << "<p>This report provides evidence of compliance with DO-178C CR-SW-07, "
         << "which requires verification that source code corresponds to object code.</p>\n";
    file << "</div>\n";

    auto compliance = assessCompliance();

    file << "<div class='section'>\n";
    file << "<h2>Compliance Summary</h2>\n";
    file << generateComplianceSummary();
    file << "</div>\n";

    if (!compliance.cr_sw_07_findings.empty()) {
        file << "<div class='section'>\n";
        file << "<h2>CR-SW-07 Specific Findings</h2>\n";
        file << "<ul>\n";
        for (const auto& f : compliance.cr_sw_07_findings) {
            file << "<li>" << f << "</li>\n";
        }
        file << "</ul>\n";
        file << "</div>\n";
    }

    file << "<div class='section'>\n";
    file << "<h2>Analysis Details</h2>\n";
    file << generateCorrespondenceTable();
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::generateDeadCodeReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Dead Code Analysis Report");

    file << "<div class='section'>\n";
    file << "<h2>Dead Code Detection Summary</h2>\n";
    file << "<p>Total dead code detections: " << pImpl_->dead_code_detections_.size() << "</p>\n";

    size_t safety_critical_count = 0;
    for (const auto& dcd : pImpl_->dead_code_detections_) {
        if (dcd.is_safety_critical) safety_critical_count++;
    }

    file << "<p class='" << (safety_critical_count > 0 ? "issue" : "verified") << "'>"
         << "Safety critical code affected: " << safety_critical_count << "</p>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Dead Code Detections</h2>\n";
    file << generateDeadCodeTable();
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::generateOptimizationReport(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << generateHTMLHeader("Compiler Optimization Analysis Report");

    file << "<div class='section'>\n";
    file << "<h2>Optimization Detection Summary</h2>\n";
    file << "<p>Total optimizations detected: " << pImpl_->optimization_detections_.size() << "</p>\n";

    size_t unacceptable_count = 0;
    for (const auto& opt : pImpl_->optimization_detections_) {
        if (!opt.is_acceptable) unacceptable_count++;
    }

    file << "<p class='" << (unacceptable_count > 0 ? "issue" : "verified") << "'>"
         << "Unacceptable optimizations: " << unacceptable_count << "</p>\n";
    file << "</div>\n";

    file << "<div class='section'>\n";
    file << "<h2>Optimization Details</h2>\n";
    file << generateOptimizationTable();
    file << "</div>\n";

    file << generateHTMLFooter();
    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::exportToJSON(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "{\n";
    file << "  \"correspondenceAnalysis\": {\n";
    file << "    \"metrics\": {\n";
    file << "      \"totalSourceSymbols\": " << pImpl_->cached_metrics_.total_source_symbols << ",\n";
    file << "      \"totalObjectSymbols\": " << pImpl_->cached_metrics_.total_object_symbols << ",\n";
    file << "      \"verifiedCorrespondences\": " << pImpl_->cached_metrics_.verified_correspondences << ",\n";
    file << "      \"safetyCriticalVerified\": " << pImpl_->cached_metrics_.safety_critical_verified << ",\n";
    file << "      \"safetyCriticalIssues\": " << pImpl_->cached_metrics_.safety_critical_issues << ",\n";
    file << "      \"overallCorrespondenceRate\": " << pImpl_->cached_metrics_.overall_correspondence_rate << "\n";
    file << "    },\n";
    file << "    \"correspondences\": [\n";

    bool first = true;
    for (const auto& [id, corr] : pImpl_->correspondences_) {
        if (!first) file << ",\n";
        first = false;
        file << "      {\n";
        file << "        \"sourceSymbol\": \"" << corr.source_info.name << "\",\n";
        file << "        \"sourceFile\": \"" << corr.source_info.file_path << "\",\n";
        file << "        \"objectSymbol\": \"" << corr.object_info.name << "\",\n";
        file << "        \"status\": \"" << formatStatus(corr.status) << "\",\n";
        file << "        \"confidence\": " << corr.confidence_score << ",\n";
        file << "        \"safetyCritical\": " << (corr.source_info.is_safety_critical ? "true" : "false") << "\n";
        file << "      }";
    }

    file << "\n    ]\n";
    file << "  }\n";
    file << "}\n";

    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::exportToXML(
    const std::string& output_path) const {
    std::lock_guard<std::mutex> lock(pImpl_->mutex_);

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    file << "<CorrespondenceAnalysis>\n";
    file << "  <Metrics>\n";
    file << "    <TotalSourceSymbols>" << pImpl_->cached_metrics_.total_source_symbols << "</TotalSourceSymbols>\n";
    file << "    <TotalObjectSymbols>" << pImpl_->cached_metrics_.total_object_symbols << "</TotalObjectSymbols>\n";
    file << "    <VerifiedCorrespondences>" << pImpl_->cached_metrics_.verified_correspondences << "</VerifiedCorrespondences>\n";
    file << "    <SafetyCriticalVerified>" << pImpl_->cached_metrics_.safety_critical_verified << "</SafetyCriticalVerified>\n";
    file << "    <SafetyCriticalIssues>" << pImpl_->cached_metrics_.safety_critical_issues << "</SafetyCriticalIssues>\n";
    file << "  </Metrics>\n";
    file << "  <Correspondences>\n";

    for (const auto& [id, corr] : pImpl_->correspondences_) {
        file << "    <Correspondence>\n";
        file << "      <SourceSymbol>" << corr.source_info.name << "</SourceSymbol>\n";
        file << "      <SourceFile>" << corr.source_info.file_path << "</SourceFile>\n";
        file << "      <ObjectSymbol>" << corr.object_info.name << "</ObjectSymbol>\n";
        file << "      <Status>" << formatStatus(corr.status) << "</Status>\n";
        file << "      <Confidence>" << corr.confidence_score << "</Confidence>\n";
        file << "      <SafetyCritical>" << (corr.source_info.is_safety_critical ? "true" : "false") << "</SafetyCritical>\n";
        file << "    </Correspondence>\n";
    }

    file << "  </Correspondences>\n";
    file << "</CorrespondenceAnalysis>\n";

    return StatusCode::SUCCESS;
}

StatusCode SourceObjectCorrespondenceAnalyzer::generateCertificationPackage(
    const std::string& output_directory) const {

    try {
        fs::create_directories(output_directory);
    } catch (const std::exception& e) {
        return StatusCode::FILE_WRITE_ERROR;
    }

    StatusCode status = StatusCode::SUCCESS;

    status = generateReport(output_directory + "/correspondence_report.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateCRSW07Report(output_directory + "/cr_sw_07_compliance.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateDeadCodeReport(output_directory + "/dead_code_analysis.html");
    if (status != StatusCode::SUCCESS) return status;

    status = generateOptimizationReport(output_directory + "/optimization_analysis.html");
    if (status != StatusCode::SUCCESS) return status;

    status = exportToJSON(output_directory + "/correspondence_data.json");
    if (status != StatusCode::SUCCESS) return status;

    status = exportToXML(output_directory + "/correspondence_data.xml");
    if (status != StatusCode::SUCCESS) return status;

    return StatusCode::SUCCESS;
}

const CorrespondenceAnalyzerConfig& SourceObjectCorrespondenceAnalyzer::getConfig() const {
    return pImpl_->config_;
}

// Factory implementations
CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createDALAConfig(
    const std::string& project_root) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = project_root;
    config.dal_level = DesignAssuranceLevel::DAL_A;
    config.analyze_all_symbols = true;
    config.detect_dead_code = true;
    config.detect_optimizations = true;
    config.verify_control_flow = true;
    config.use_debug_info = true;
    config.cross_reference_requirements = true;
    config.minimum_confidence = 0.9;
    config.require_exact_signature = true;
    config.allow_inlining = false;
    return config;
}

CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createDALBConfig(
    const std::string& project_root) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = project_root;
    config.dal_level = DesignAssuranceLevel::DAL_B;
    config.analyze_all_symbols = true;
    config.detect_dead_code = true;
    config.detect_optimizations = true;
    config.verify_control_flow = false;
    config.use_debug_info = true;
    config.cross_reference_requirements = true;
    config.minimum_confidence = 0.8;
    config.require_exact_signature = false;
    config.allow_inlining = true;
    return config;
}

CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createMinimalConfig(
    const std::string& project_root) {
    CorrespondenceAnalyzerConfig config;
    config.project_root = project_root;
    config.dal_level = DesignAssuranceLevel::DAL_C;
    config.analyze_all_symbols = false;
    config.detect_dead_code = false;
    config.detect_optimizations = false;
    config.verify_control_flow = false;
    config.use_debug_info = false;
    config.cross_reference_requirements = false;
    config.minimum_confidence = 0.5;
    config.require_exact_signature = false;
    config.allow_inlining = true;
    return config;
}

CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createFCCConfig() {
    CorrespondenceAnalyzerConfig config = createDALAConfig(".");
    config.exclude_patterns = {"test/", "mock/", "third_party/"};
    return config;
}

CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createFEPConfig() {
    return createDALAConfig(".");
}

CorrespondenceAnalyzerConfig CorrespondenceAnalyzerFactory::createStallProtectionConfig() {
    return createDALAConfig(".");
}

// CorrespondenceAnalysisUtils implementations
std::vector<std::string> CorrespondenceAnalysisUtils::validateCorrespondence(
    const SourceSymbol& source, const ObjectSymbol& object) {
    std::vector<std::string> findings;

    if (source.name != object.name && source.name != object.demangled_name) {
        findings.push_back("Symbol names do not match exactly");
    }

    if (source.type == SymbolType::FUNCTION && object.section != ".text") {
        findings.push_back("Function symbol not in .text section");
    }

    if (!object.is_defined) {
        findings.push_back("Object symbol is undefined (external reference)");
    }

    return findings;
}

bool CorrespondenceAnalysisUtils::isOptimizationAcceptable(
    const std::string& optimization, DesignAssuranceLevel dal) {

    static const std::set<std::string> never_acceptable = {
        "DEAD_CODE_ELIMINATION",
        "UNREACHABLE_CODE_REMOVAL"
    };

    if (never_acceptable.count(optimization) > 0) {
        return false;
    }

    static const std::set<std::string> dal_a_unacceptable = {
        "AGGRESSIVE_INLINING",
        "LOOP_UNROLLING",
        "TAIL_CALL_OPTIMIZATION"
    };

    if (dal == DesignAssuranceLevel::DAL_A && dal_a_unacceptable.count(optimization) > 0) {
        return false;
    }

    return true;
}

std::string CorrespondenceAnalysisUtils::generateCorrespondenceId(
    const std::string& source_name, const std::string& object_file) {
    return source_name + "@" + fs::path(object_file).filename().string();
}

StatusCode CorrespondenceAnalysisUtils::mergeAnalysisResults(
    const std::vector<std::string>& results, const std::string& output_file) {
    // Implementation for merging multiple analysis results
    return StatusCode::ERROR_NOT_SUPPORTED;
}

std::string CorrespondenceAnalysisUtils::compareAnalysisResults(
    const std::string& baseline, const std::string& current) {
    // Implementation for comparing analysis results
    return "Comparison not yet implemented";
}

std::string CorrespondenceAnalysisUtils::normalizeSignature(
    const std::string& function_declaration) {
    std::string normalized = function_declaration;
    // Remove whitespace variations
    std::regex ws_regex(R"(\s+)");
    normalized = std::regex_replace(normalized, ws_regex, " ");
    return normalized;
}

bool CorrespondenceAnalysisUtils::detectInlining(
    const SourceSymbol& source_symbol,
    const std::vector<ObjectSymbol>& object_symbols) {

    for (const auto& obj : object_symbols) {
        if (obj.name == source_symbol.name ||
            obj.demangled_name == source_symbol.name) {
            return false;
        }
    }
    return source_symbol.is_inline || source_symbol.source_line_count <= 10;
}

// CompilerCorrespondenceIntegration implementations
std::map<std::string, std::string> CompilerCorrespondenceIntegration::generateBuildMapping(
    const std::string& source_file,
    const std::string& object_file,
    const std::vector<std::string>& compiler_options) {
    std::map<std::string, std::string> mapping;
    mapping["source"] = source_file;
    mapping["object"] = object_file;
    mapping["timestamp"] = std::to_string(std::chrono::system_clock::now().time_since_epoch().count());
    return mapping;
}

std::vector<std::string> CompilerCorrespondenceIntegration::verifyCompilerOptions(
    const std::vector<std::string>& options, DesignAssuranceLevel dal) {
    std::vector<std::string> unsafe;

    static const std::set<std::string> dal_a_unsafe = {
        "-O3", "-Ofast", "-Os",
        "-funroll-loops",
        "-fomit-frame-pointer",
        "-finline-functions",
        "-fno-strict-aliasing",
        "-ffast-math"
    };

    for (const auto& opt : options) {
        if (dal == DesignAssuranceLevel::DAL_A && dal_a_unsafe.count(opt) > 0) {
            unsafe.push_back(opt);
        }
    }

    return unsafe;
}

std::vector<std::string> CompilerCorrespondenceIntegration::getRecommendedOptions(
    DesignAssuranceLevel dal, const std::string& compiler) {
    std::vector<std::string> options;

    if (dal == DesignAssuranceLevel::DAL_A) {
        options = {"-O1", "-g", "-fno-inline", "-fno-strict-aliasing"};
    } else if (dal == DesignAssuranceLevel::DAL_B) {
        options = {"-O2", "-g"};
    } else {
        options = {"-O2"};
    }

    return options;
}

std::vector<std::string> CompilerCorrespondenceIntegration::detectAggressiveOptimizations(
    const std::vector<std::string>& options) {
    std::vector<std::string> aggressive;

    static const std::set<std::string> aggressive_opts = {
        "-O3", "-Ofast", "-Os",
        "-funroll-loops", "-funroll-all-loops",
        "-finline-functions", "-finline-limit=",
        "-ffast-math", "-funsafe-math-optimizations",
        "-fno-trapping-math", "-fno-signed-zeros",
        "-fassociative-math", "-freciprocal-math",
        "-fmerge-all-constants"
    };

    for (const auto& opt : options) {
        for (const auto& agg : aggressive_opts) {
            if (opt.find(agg) != std::string::npos) {
                aggressive.push_back(opt);
                break;
            }
        }
    }

    return aggressive;
}

} // namespace certification
} // namespace ap
