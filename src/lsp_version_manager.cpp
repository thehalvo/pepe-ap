#include "lsp_version_manager.h"
#include <algorithm>
#include <sstream>
#include <fstream>
#include <regex>
#include <iomanip>
#include <json/json.h>

namespace autopilot {

// SemanticVersion implementation
bool SemanticVersion::operator<(const SemanticVersion& other) const {
    if (major != other.major) return major < other.major;
    if (minor != other.minor) return minor < other.minor;
    if (patch != other.patch) return patch < other.patch;
    
    // Pre-release versions have lower precedence
    if (!pre_release.empty() && other.pre_release.empty()) return true;
    if (pre_release.empty() && !other.pre_release.empty()) return false;
    
    return pre_release < other.pre_release;
}

bool SemanticVersion::operator==(const SemanticVersion& other) const {
    return major == other.major && 
           minor == other.minor && 
           patch == other.patch &&
           pre_release == other.pre_release;
}

bool SemanticVersion::operator>(const SemanticVersion& other) const {
    return !(*this < other) && !(*this == other);
}

std::string SemanticVersion::toString() const {
    std::stringstream ss;
    ss << major << "." << minor << "." << patch;
    if (!pre_release.empty()) {
        ss << "-" << pre_release;
    }
    if (!build_metadata.empty()) {
        ss << "+" << build_metadata;
    }
    return ss.str();
}

SemanticVersion SemanticVersion::parse(const std::string& version_string) {
    SemanticVersion version;
    
    // Regex for semantic versioning
    std::regex version_regex(R"(^(\d+)\.(\d+)\.(\d+)(?:-([a-zA-Z0-9.-]+))?(?:\+([a-zA-Z0-9.-]+))?$)");
    std::smatch matches;
    
    if (std::regex_match(version_string, matches, version_regex)) {
        version.major = std::stoul(matches[1]);
        version.minor = std::stoul(matches[2]);
        version.patch = std::stoul(matches[3]);
        
        if (matches[4].matched) {
            version.pre_release = matches[4];
        }
        if (matches[5].matched) {
            version.build_metadata = matches[5];
        }
    }
    
    return version;
}

// LSPVersionManager implementation
class LSPVersionManager::Impl {
public:
    Impl() {
        loadDefaultConfiguration();
    }
    
    bool registerInstalledPart(const InstalledPart& part) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check for conflicts before registering
        for (const auto& [pn, installed] : installed_parts_) {
            if (hasConflict(part.part_number, pn)) {
                return false;
            }
        }
        
        installed_parts_[part.part_number] = part;
        updateDependencyGraph();
        
        // Record in history
        VersionHistoryEntry entry;
        entry.part_number = part.part_number;
        entry.to_version = part.version;
        entry.timestamp = std::chrono::system_clock::now();
        entry.success = true;
        entry.notes = "Part registered";
        version_history_.push_back(entry);
        
        return true;
    }
    
    bool unregisterPart(const std::string& part_number) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        // Check if other parts depend on this
        for (const auto& [pn, part] : installed_parts_) {
            if (pn == part_number) continue;
            
            for (const auto& dep : part.dependencies) {
                if (dep == part_number) {
                    return false; // Cannot remove, has dependents
                }
            }
        }
        
        auto it = installed_parts_.find(part_number);
        if (it != installed_parts_.end()) {
            // Record in history
            VersionHistoryEntry entry;
            entry.part_number = part_number;
            entry.from_version = it->second.version;
            entry.timestamp = std::chrono::system_clock::now();
            entry.success = true;
            entry.notes = "Part unregistered";
            version_history_.push_back(entry);
            
            installed_parts_.erase(it);
            updateDependencyGraph();
            return true;
        }
        
        return false;
    }
    
    CompatibilityLevel checkCompatibility(const std::string& part_number,
                                        const SemanticVersion& new_version) const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        auto it = installed_parts_.find(part_number);
        if (it == installed_parts_.end()) {
            return CompatibilityLevel::FULLY_COMPATIBLE; // New part
        }
        
        const auto& current = it->second.version;
        
        // Major version change = incompatible
        if (new_version.major != current.major) {
            return CompatibilityLevel::MAJOR_INCOMPATIBLE;
        }
        
        // Minor version increase = backward compatible
        if (new_version.minor > current.minor) {
            return CompatibilityLevel::BACKWARD_COMPATIBLE;
        }
        
        // Same minor, patch increase = fully compatible
        if (new_version.minor == current.minor && new_version.patch > current.patch) {
            return CompatibilityLevel::FULLY_COMPATIBLE;
        }
        
        // Downgrade scenarios
        if (new_version < current) {
            return CompatibilityLevel::MINOR_INCOMPATIBLE;
        }
        
        return CompatibilityLevel::FULLY_COMPATIBLE;
    }
    
    bool checkDependencies(const std::string& part_number,
                         const std::vector<DependencyInfo>& dependencies) const {
        for (const auto& dep : dependencies) {
            auto it = installed_parts_.find(dep.part_number);
            
            if (dep.is_required && it == installed_parts_.end()) {
                return false; // Required dependency not installed
            }
            
            if (it != installed_parts_.end()) {
                for (const auto& constraint : dep.constraints) {
                    if (!isVersionCompatible(it->second.version, {constraint})) {
                        return false; // Version constraint not met
                    }
                }
            }
        }
        
        return true;
    }
    
    UpdatePlan planUpdate(const std::string& part_number,
                         const SemanticVersion& target_version,
                         const CompatibilityMatrix& matrix) const {
        UpdatePlan plan;
        plan.target_versions[part_number] = target_version;
        plan.parts_to_update.push_back(part_number);
        
        // Check compatibility
        auto compat = checkCompatibility(part_number, target_version);
        
        if (compat == CompatibilityLevel::MAJOR_INCOMPATIBLE) {
            plan.warnings.push_back("Major version change - may require significant modifications");
            plan.risks.push_back("Potential breaking changes in API/functionality");
        }
        
        // Check dependencies
        for (const auto& dep : matrix.dependencies) {
            if (!checkDependencies(part_number, {dep})) {
                auto it = installed_parts_.find(dep.part_number);
                if (it == installed_parts_.end()) {
                    plan.dependencies_to_install.push_back(dep.part_number);
                } else {
                    plan.parts_to_update.push_back(dep.part_number);
                    // Find compatible version for dependency
                    // This is simplified - real implementation would resolve versions
                }
            }
        }
        
        // Check for conflicts
        for (const auto& conflict : matrix.conflicts) {
            if (installed_parts_.find(conflict) != installed_parts_.end()) {
                plan.parts_to_remove.push_back(conflict);
                plan.warnings.push_back("Conflicting part will be removed: " + conflict);
            }
        }
        
        // Safety assessment
        plan.is_safe = plan.risks.empty() && compat != CompatibilityLevel::INCOMPATIBLE;
        
        return plan;
    }
    
    std::string createRollbackPoint(const std::string& description) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        RollbackPoint point;
        point.id = generateRollbackId();
        point.created = std::chrono::system_clock::now();
        point.parts_snapshot = installed_parts_;
        point.description = description;
        
        rollback_points_.push_back(point);
        
        // Prune old rollback points if needed
        if (rollback_points_.size() > max_rollback_points_) {
            rollback_points_.erase(rollback_points_.begin());
        }
        
        return point.id;
    }
    
    bool rollbackToPoint(const std::string& rollback_id) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        auto it = std::find_if(rollback_points_.begin(), rollback_points_.end(),
                              [&](const RollbackPoint& p) { return p.id == rollback_id; });
        
        if (it == rollback_points_.end()) {
            return false;
        }
        
        // Record rollback in history
        for (const auto& [pn, current] : installed_parts_) {
            auto snapshot_it = it->parts_snapshot.find(pn);
            if (snapshot_it != it->parts_snapshot.end()) {
                if (current.version != snapshot_it->second.version) {
                    VersionHistoryEntry entry;
                    entry.part_number = pn;
                    entry.from_version = current.version;
                    entry.to_version = snapshot_it->second.version;
                    entry.timestamp = std::chrono::system_clock::now();
                    entry.success = true;
                    entry.notes = "Rollback to: " + rollback_id;
                    version_history_.push_back(entry);
                }
            }
        }
        
        // Restore snapshot
        installed_parts_ = it->parts_snapshot;
        updateDependencyGraph();
        
        return true;
    }
    
    bool isVersionCompatible(const SemanticVersion& version,
                           const std::vector<VersionConstraint>& constraints) const {
        for (const auto& constraint : constraints) {
            switch (constraint.type) {
                case VersionConstraint::EXACT:
                    if (version != constraint.version) return false;
                    break;
                    
                case VersionConstraint::MINIMUM:
                    if (version < constraint.version) return false;
                    break;
                    
                case VersionConstraint::MAXIMUM:
                    if (version > constraint.version) return false;
                    break;
                    
                case VersionConstraint::RANGE:
                    if (version < constraint.version || version > constraint.max_version) return false;
                    break;
                    
                case VersionConstraint::COMPATIBLE:
                    if (version.major != constraint.version.major) return false;
                    break;
                    
                case VersionConstraint::EXCLUDE:
                    if (version == constraint.version) return false;
                    break;
            }
        }
        return true;
    }
    
    VersionReport generateVersionReport() const {
        std::lock_guard<std::mutex> lock(mutex_);
        
        VersionReport report;
        report.current_parts = installed_parts_;
        report.dependency_graph = dependency_graph_;
        
        // Check for outdated parts
        for (const auto& [pn, part] : installed_parts_) {
            // Check if part is older than 6 months
            auto age = std::chrono::system_clock::now() - part.install_time;
            if (age > std::chrono::hours(24 * 180)) {
                report.outdated_parts.push_back(pn);
            }
            
            // Check certification warnings
            if (!part.is_certified) {
                report.certification_warnings.push_back(pn + " is not certified");
            }
        }
        
        return report;
    }
    
    bool exportVersionReport(const std::string& output_path,
                           const std::string& format) const {
        auto report = generateVersionReport();
        
        if (format == "json") {
            Json::Value root;
            
            // Export current parts
            Json::Value parts;
            for (const auto& [pn, part] : report.current_parts) {
                Json::Value part_json;
                part_json["part_number"] = pn;
                part_json["version"] = part.version.toString();
                part_json["description"] = part.description;
                part_json["is_active"] = part.is_active;
                part_json["is_certified"] = part.is_certified;
                parts[pn] = part_json;
            }
            root["installed_parts"] = parts;
            
            // Export dependency graph
            Json::Value deps;
            for (const auto& [pn, dep_list] : report.dependency_graph) {
                Json::Value dep_array(Json::arrayValue);
                for (const auto& dep : dep_list) {
                    dep_array.append(dep);
                }
                deps[pn] = dep_array;
            }
            root["dependencies"] = deps;
            
            // Export warnings
            Json::Value warnings(Json::arrayValue);
            for (const auto& warning : report.certification_warnings) {
                warnings.append(warning);
            }
            root["warnings"] = warnings;
            
            // Write to file
            std::ofstream file(output_path);
            if (file.is_open()) {
                Json::StreamWriterBuilder builder;
                std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
                writer->write(root, &file);
                file.close();
                return true;
            }
        }
        
        return false;
    }
    
private:
    mutable std::mutex mutex_;
    std::map<std::string, InstalledPart> installed_parts_;
    std::vector<VersionHistoryEntry> version_history_;
    std::vector<RollbackPoint> rollback_points_;
    std::map<std::string, std::vector<std::string>> dependency_graph_;
    
    ConflictResolver conflict_resolver_;
    std::shared_ptr<VersionPolicy> version_policy_;
    
    size_t max_rollback_points_{10};
    
    void loadDefaultConfiguration() {
        // Load default configuration settings
    }
    
    void updateDependencyGraph() {
        dependency_graph_.clear();
        
        for (const auto& [pn, part] : installed_parts_) {
            dependency_graph_[pn] = part.dependencies;
        }
    }
    
    bool hasConflict(const std::string& part1, const std::string& part2) const {
        // Check if parts conflict
        // This would use a conflict database in real implementation
        return false;
    }
    
    std::string generateRollbackId() const {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << "rollback_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
        return ss.str();
    }
};

// Main class implementation
LSPVersionManager::LSPVersionManager() : pImpl(std::make_unique<Impl>()) {}
LSPVersionManager::~LSPVersionManager() = default;

bool LSPVersionManager::registerInstalledPart(const InstalledPart& part) {
    return pImpl->registerInstalledPart(part);
}

bool LSPVersionManager::unregisterPart(const std::string& part_number) {
    return pImpl->unregisterPart(part_number);
}

CompatibilityLevel LSPVersionManager::checkCompatibility(const std::string& part_number,
                                                       const SemanticVersion& new_version) const {
    return pImpl->checkCompatibility(part_number, new_version);
}

bool LSPVersionManager::checkDependencies(const std::string& part_number,
                                        const std::vector<DependencyInfo>& dependencies) const {
    return pImpl->checkDependencies(part_number, dependencies);
}

LSPVersionManager::UpdatePlan LSPVersionManager::planUpdate(const std::string& part_number,
                                                           const SemanticVersion& target_version,
                                                           const CompatibilityMatrix& matrix) const {
    return pImpl->planUpdate(part_number, target_version, matrix);
}

std::string LSPVersionManager::createRollbackPoint(const std::string& description) {
    return pImpl->createRollbackPoint(description);
}

bool LSPVersionManager::rollbackToPoint(const std::string& rollback_id) {
    return pImpl->rollbackToPoint(rollback_id);
}

LSPVersionManager::VersionReport LSPVersionManager::generateVersionReport() const {
    return pImpl->generateVersionReport();
}

bool LSPVersionManager::exportVersionReport(const std::string& output_path,
                                          const std::string& format) const {
    return pImpl->exportVersionReport(output_path, format);
}

// DO178CVersionPolicy implementation
bool DO178CVersionPolicy::isUpdateAllowed(const InstalledPart& current,
                                        const SemanticVersion& target) {
    // DAL-A/B: Only allow updates with same major version
    if (certification_level_ == "DAL-A" || certification_level_ == "DAL-B") {
        return target.major == current.version.major && target >= current.version;
    }
    
    // DAL-C/D: Allow minor version updates
    return target >= current.version;
}

bool DO178CVersionPolicy::isRollbackAllowed(const InstalledPart& current,
                                          const SemanticVersion& target) {
    // Only allow rollback to previously certified versions
    return current.is_certified && meetsCertificationRequirements(current.part_number, target);
}

SemanticVersion DO178CVersionPolicy::getMinimumVersion(const std::string& part_number) {
    auto it = minimum_versions_.find(part_number);
    if (it != minimum_versions_.end()) {
        return it->second;
    }
    return SemanticVersion::parse("1.0.0");
}

bool DO178CVersionPolicy::meetsCertificationRequirements(const std::string& part_number,
                                                        const SemanticVersion& version) {
    // Check against certification database
    // This is simplified - real implementation would check certification records
    return version.major >= 1;
}

}  // namespace autopilot