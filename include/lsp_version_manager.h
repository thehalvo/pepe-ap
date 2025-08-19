#ifndef LSP_VERSION_MANAGER_H
#define LSP_VERSION_MANAGER_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>

namespace autopilot {

struct SemanticVersion {
    uint32_t major{0};
    uint32_t minor{0};
    uint32_t patch{0};
    std::string pre_release;
    std::string build_metadata;
    
    bool operator<(const SemanticVersion& other) const;
    bool operator==(const SemanticVersion& other) const;
    bool operator>(const SemanticVersion& other) const;
    std::string toString() const;
    static SemanticVersion parse(const std::string& version_string);
};

enum class CompatibilityLevel {
    FULLY_COMPATIBLE,        // No changes required
    BACKWARD_COMPATIBLE,     // New features added, old features work
    FORWARD_COMPATIBLE,      // Can work with newer versions
    MINOR_INCOMPATIBLE,      // Small changes needed
    MAJOR_INCOMPATIBLE,      // Significant changes required
    INCOMPATIBLE            // Cannot be made compatible
};

struct InstalledPart {
    std::string part_number;
    SemanticVersion version;
    std::string description;
    std::chrono::system_clock::time_point install_time;
    std::chrono::system_clock::time_point last_verified;
    std::vector<std::string> dependencies;
    std::map<std::string, std::string> metadata;
    bool is_active{true};
    bool is_certified{true};
};

struct VersionConstraint {
    enum Type {
        EXACT,           // Must be exactly this version
        MINIMUM,         // Must be at least this version
        MAXIMUM,         // Must be at most this version
        RANGE,           // Must be within range
        COMPATIBLE,      // Must be compatible (same major)
        EXCLUDE         // Must not be this version
    };
    
    Type type;
    SemanticVersion version;
    SemanticVersion max_version;  // For RANGE type
    std::string description;
};

struct DependencyInfo {
    std::string part_number;
    std::vector<VersionConstraint> constraints;
    bool is_required{true};
    std::string description;
};

struct CompatibilityMatrix {
    std::map<std::string, std::vector<VersionConstraint>> hardware_requirements;
    std::map<std::string, std::vector<VersionConstraint>> software_requirements;
    std::vector<DependencyInfo> dependencies;
    std::vector<std::string> conflicts;  // Part numbers that conflict
};

class LSPVersionManager {
public:
    using ConflictResolver = std::function<bool(const std::string& part1, 
                                               const std::string& part2)>;
    
    LSPVersionManager();
    ~LSPVersionManager();
    
    // Version tracking
    bool registerInstalledPart(const InstalledPart& part);
    bool unregisterPart(const std::string& part_number);
    std::vector<InstalledPart> getInstalledParts() const;
    InstalledPart getInstalledPart(const std::string& part_number) const;
    
    // Version comparison and compatibility
    CompatibilityLevel checkCompatibility(const std::string& part_number,
                                        const SemanticVersion& new_version) const;
    bool isVersionCompatible(const SemanticVersion& version,
                           const std::vector<VersionConstraint>& constraints) const;
    
    // Dependency management
    bool checkDependencies(const std::string& part_number,
                         const std::vector<DependencyInfo>& dependencies) const;
    std::vector<std::string> getMissingDependencies(const std::string& part_number) const;
    std::vector<std::string> getConflictingParts(const std::string& part_number) const;
    
    // Update planning
    struct UpdatePlan {
        std::vector<std::string> parts_to_update;
        std::vector<std::string> parts_to_remove;
        std::vector<std::string> dependencies_to_install;
        std::map<std::string, SemanticVersion> target_versions;
        bool is_safe{true};
        std::vector<std::string> warnings;
        std::vector<std::string> risks;
    };
    
    UpdatePlan planUpdate(const std::string& part_number,
                         const SemanticVersion& target_version,
                         const CompatibilityMatrix& matrix) const;
    
    // Version history
    struct VersionHistoryEntry {
        std::string part_number;
        SemanticVersion from_version;
        SemanticVersion to_version;
        std::chrono::system_clock::time_point timestamp;
        bool success{true};
        std::string notes;
    };
    
    void recordVersionChange(const VersionHistoryEntry& entry);
    std::vector<VersionHistoryEntry> getVersionHistory() const;
    std::vector<VersionHistoryEntry> getVersionHistory(const std::string& part_number) const;
    
    // Rollback support
    struct RollbackPoint {
        std::string id;
        std::chrono::system_clock::time_point created;
        std::map<std::string, InstalledPart> parts_snapshot;
        std::string description;
    };
    
    std::string createRollbackPoint(const std::string& description);
    bool rollbackToPoint(const std::string& rollback_id);
    std::vector<RollbackPoint> getRollbackPoints() const;
    void pruneOldRollbackPoints(size_t max_points);
    
    // Configuration management
    bool loadConfiguration(const std::string& config_path);
    bool saveConfiguration(const std::string& config_path) const;
    
    // Certification support
    bool validateCertificationCompatibility(const std::string& part_number,
                                          const std::string& cert_level) const;
    std::vector<std::string> getCertificationImpacts(const UpdatePlan& plan) const;
    
    // Conflict resolution
    void setConflictResolver(ConflictResolver resolver);
    bool resolveConflicts(const std::vector<std::string>& conflicting_parts);
    
    // Reporting
    struct VersionReport {
        std::map<std::string, InstalledPart> current_parts;
        std::map<std::string, std::vector<std::string>> dependency_graph;
        std::vector<std::string> outdated_parts;
        std::vector<std::string> security_updates_available;
        std::vector<std::string> certification_warnings;
    };
    
    VersionReport generateVersionReport() const;
    bool exportVersionReport(const std::string& output_path,
                           const std::string& format = "json") const;
    
private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

// Version policy enforcement
class VersionPolicy {
public:
    virtual ~VersionPolicy() = default;
    
    // Check if an update is allowed
    virtual bool isUpdateAllowed(const InstalledPart& current,
                               const SemanticVersion& target) = 0;
    
    // Check if a rollback is allowed
    virtual bool isRollbackAllowed(const InstalledPart& current,
                                 const SemanticVersion& target) = 0;
    
    // Get minimum required version for a part
    virtual SemanticVersion getMinimumVersion(const std::string& part_number) = 0;
    
    // Check if version meets certification requirements
    virtual bool meetsCertificationRequirements(const std::string& part_number,
                                              const SemanticVersion& version) = 0;
};

// DO-178C compliant version policy
class DO178CVersionPolicy : public VersionPolicy {
public:
    bool isUpdateAllowed(const InstalledPart& current,
                       const SemanticVersion& target) override;
    
    bool isRollbackAllowed(const InstalledPart& current,
                         const SemanticVersion& target) override;
    
    SemanticVersion getMinimumVersion(const std::string& part_number) override;
    
    bool meetsCertificationRequirements(const std::string& part_number,
                                      const SemanticVersion& version) override;
    
    void setCertificationLevel(const std::string& level);
    
private:
    std::string certification_level_{"DAL-B"};
    std::map<std::string, SemanticVersion> minimum_versions_;
};

// Factory for creating version managers with specific policies
class VersionManagerFactory {
public:
    static std::unique_ptr<LSPVersionManager> createWithPolicy(
        std::shared_ptr<VersionPolicy> policy);
    
    static std::unique_ptr<LSPVersionManager> createForDAL_A();
    static std::unique_ptr<LSPVersionManager> createForDAL_B();
    static std::unique_ptr<LSPVersionManager> createForMaintenance();
};

}  // namespace autopilot

#endif  // LSP_VERSION_MANAGER_H