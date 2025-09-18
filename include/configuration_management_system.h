#pragma once

#include <string>
#include <map>
#include <vector>
#include <memory>
#include <chrono>
#include <mutex>
#include <functional>
#include <variant>
#include <json/json.h>
#include <fstream>
#include "ap_types.h"
#include "aircraft_configuration.h"

namespace ap {
namespace config {

/**
 * @brief Configuration Management System with Version Control
 *
 * This system provides centralized configuration management for the autopilot
 * system with full version control, change tracking, validation, and
 * certification compliance features.
 *
 * Features:
 * - Version control for all configuration parameters
 * - Change tracking and audit trail
 * - Configuration validation and constraints
 * - Rollback capabilities
 * - Configuration profiles for different aircraft types
 * - Real-time configuration updates
 * - Certification evidence generation
 *
 * DO-178C Compliance:
 * - Traceability of configuration changes
 * - Configuration control per Section 7.2
 * - Change impact analysis
 */

// Forward declarations
class ConfigurationVersion;
class ConfigurationValidator;
class ConfigurationAuditor;

/**
 * @brief Types of configuration parameters
 */
enum class ParameterType {
    BOOLEAN,
    INTEGER,
    DOUBLE,
    STRING,
    ENUM,
    ARRAY,
    OBJECT,
    BINARY
};

/**
 * @brief Configuration parameter metadata
 */
struct ParameterMetadata {
    std::string name;
    std::string description;
    ParameterType type;
    std::string units;
    bool safety_critical;
    std::string requirement_id;
    std::string category;

    // Constraints
    std::variant<bool, int, double, std::string> default_value;
    std::variant<bool, int, double, std::string> min_value;
    std::variant<bool, int, double, std::string> max_value;
    std::vector<std::string> allowed_values; // For enums

    // Certification data
    bool requires_validation;
    std::string validation_method;
    std::vector<std::string> affected_components;
};

/**
 * @brief Configuration parameter value with metadata
 */
struct ParameterValue {
    std::variant<bool, int, double, std::string, std::vector<double>, Json::Value> value;
    std::chrono::system_clock::time_point timestamp;
    std::string modified_by;
    std::string change_reason;
    bool validated;
};

/**
 * @brief Configuration change record
 */
struct ConfigurationChange {
    std::string change_id;
    std::string parameter_path;
    ParameterValue old_value;
    ParameterValue new_value;
    std::chrono::system_clock::time_point change_time;
    std::string changed_by;
    std::string change_reason;
    std::string approval_status;
    std::vector<std::string> approvers;
    bool is_rolled_back;
};

/**
 * @brief Configuration version information
 */
class ConfigurationVersion {
public:
    ConfigurationVersion(const std::string& version_id,
                        const std::string& description);

    // Version metadata
    const std::string& getVersionId() const { return version_id_; }
    const std::string& getDescription() const { return description_; }
    std::chrono::system_clock::time_point getCreatedTime() const { return created_time_; }
    const std::string& getCreatedBy() const { return created_by_; }

    // Version comparison
    bool isNewerThan(const ConfigurationVersion& other) const;
    bool isCompatibleWith(const ConfigurationVersion& other) const;

    // Serialization
    Json::Value toJson() const;
    static ConfigurationVersion fromJson(const Json::Value& json);

private:
    std::string version_id_;        // Semantic version (e.g., "1.2.3")
    std::string description_;
    std::chrono::system_clock::time_point created_time_;
    std::string created_by_;
    std::string parent_version_;    // Previous version
    std::vector<std::string> tags_; // Version tags (e.g., "release", "test")
};

/**
 * @brief Configuration profile for specific aircraft or scenarios
 */
class ConfigurationProfile {
public:
    ConfigurationProfile(const std::string& name,
                        const std::string& description,
                        AircraftType aircraft_type);

    // Profile management
    void addParameter(const std::string& path, const ParameterValue& value);
    bool hasParameter(const std::string& path) const;
    ParameterValue getParameter(const std::string& path) const;

    // Profile metadata
    const std::string& getName() const { return name_; }
    const std::string& getDescription() const { return description_; }
    AircraftType getAircraftType() const { return aircraft_type_; }
    bool isActive() const { return active_; }
    void setActive(bool active) { active_ = active; }

    // Validation
    bool validate(const ConfigurationValidator& validator) const;
    std::vector<std::string> getValidationErrors() const;

    // Serialization
    Json::Value toJson() const;
    static ConfigurationProfile fromJson(const Json::Value& json);

private:
    std::string name_;
    std::string description_;
    AircraftType aircraft_type_;
    bool active_{true};
    std::map<std::string, ParameterValue> parameters_;
    std::vector<std::string> validation_errors_;
};

/**
 * @brief Configuration validator for constraint checking
 */
class ConfigurationValidator {
public:
    ConfigurationValidator();

    // Register parameter constraints
    void registerParameter(const ParameterMetadata& metadata);

    // Validation methods
    bool validateParameter(const std::string& path,
                          const ParameterValue& value) const;

    bool validateConfiguration(const std::map<std::string, ParameterValue>& config) const;

    bool validateChange(const ConfigurationChange& change) const;

    // Constraint checking
    bool checkRange(const std::string& path, double value) const;
    bool checkEnum(const std::string& path, const std::string& value) const;
    bool checkDependencies(const std::string& path,
                          const std::map<std::string, ParameterValue>& config) const;

    // Impact analysis
    std::vector<std::string> getImpactedComponents(const std::string& path) const;
    bool isSafetyCritical(const std::string& path) const;

    // Get validation errors
    const std::vector<std::string>& getValidationErrors() const { return validation_errors_; }

private:
    std::map<std::string, ParameterMetadata> parameter_metadata_;
    mutable std::vector<std::string> validation_errors_;

    bool validateType(const ParameterMetadata& metadata,
                     const ParameterValue& value) const;
    bool validateConstraints(const ParameterMetadata& metadata,
                           const ParameterValue& value) const;
};

/**
 * @brief Configuration change auditor for compliance tracking
 */
class ConfigurationAuditor {
public:
    ConfigurationAuditor();

    // Audit logging
    void logChange(const ConfigurationChange& change);
    void logAccess(const std::string& parameter_path,
                  const std::string& accessed_by,
                  const std::string& access_type);
    void logValidation(const std::string& parameter_path,
                      bool validation_result,
                      const std::vector<std::string>& errors);

    // Audit queries
    std::vector<ConfigurationChange> getChangeHistory(
        const std::string& parameter_path) const;

    std::vector<ConfigurationChange> getChangesByUser(
        const std::string& user) const;

    std::vector<ConfigurationChange> getChangesByTimeRange(
        std::chrono::system_clock::time_point start,
        std::chrono::system_clock::time_point end) const;

    std::vector<ConfigurationChange> getSafetyCriticalChanges() const;

    // Compliance reporting
    void generateComplianceReport(const std::string& filename) const;
    void generateChangeReport(const std::string& filename,
                            const ConfigurationChange& change) const;

    // Audit trail export
    void exportAuditTrail(const std::string& filename) const;
    Json::Value getAuditTrailJson() const;

private:
    std::vector<ConfigurationChange> change_history_;
    std::map<std::string, std::vector<std::pair<std::string, std::chrono::system_clock::time_point>>> access_log_;
    std::map<std::string, std::vector<std::pair<bool, std::chrono::system_clock::time_point>>> validation_log_;

    mutable std::mutex audit_mutex_;
};

/**
 * @brief Main Configuration Management System
 */
class ConfigurationManagementSystem {
public:
    ConfigurationManagementSystem();
    ~ConfigurationManagementSystem();

    // Initialization
    StatusCode initialize(const std::string& config_file = "");
    void shutdown();

    // Parameter registration
    void registerParameter(const ParameterMetadata& metadata);
    void registerParameterGroup(const std::string& group_name,
                               const std::vector<ParameterMetadata>& parameters);

    // Configuration access
    template<typename T>
    T getParameter(const std::string& path) const;

    ParameterValue getParameterValue(const std::string& path) const;
    std::map<std::string, ParameterValue> getAllParameters() const;

    // Configuration modification
    StatusCode setParameter(const std::string& path,
                           const ParameterValue& value,
                           const std::string& changed_by,
                           const std::string& reason);

    StatusCode setMultipleParameters(
        const std::map<std::string, ParameterValue>& parameters,
        const std::string& changed_by,
        const std::string& reason);

    // Version control
    StatusCode createVersion(const std::string& version_id,
                           const std::string& description);

    StatusCode loadVersion(const std::string& version_id);
    std::vector<ConfigurationVersion> getVersionHistory() const;
    const ConfigurationVersion& getCurrentVersion() const;

    // Rollback capabilities
    StatusCode rollbackChange(const std::string& change_id);
    StatusCode rollbackToVersion(const std::string& version_id);
    StatusCode rollbackToTimestamp(std::chrono::system_clock::time_point timestamp);

    // Profile management
    StatusCode createProfile(const ConfigurationProfile& profile);
    StatusCode loadProfile(const std::string& profile_name);
    std::vector<std::string> getAvailableProfiles() const;
    const ConfigurationProfile* getActiveProfile() const;

    // Validation
    bool validateCurrentConfiguration() const;
    std::vector<std::string> getValidationErrors() const;
    bool validateProposedChange(const std::string& path,
                               const ParameterValue& value) const;

    // Change management
    std::string proposeChange(const std::string& path,
                             const ParameterValue& value,
                             const std::string& proposer,
                             const std::string& reason);

    StatusCode approveChange(const std::string& change_id,
                            const std::string& approver);

    StatusCode rejectChange(const std::string& change_id,
                           const std::string& rejector,
                           const std::string& reason);

    std::vector<ConfigurationChange> getPendingChanges() const;

    // Persistence
    StatusCode saveConfiguration(const std::string& filename) const;
    StatusCode loadConfiguration(const std::string& filename);
    StatusCode exportConfiguration(const std::string& filename,
                                  const std::string& format = "json") const;
    StatusCode importConfiguration(const std::string& filename);

    // Monitoring and callbacks
    using ChangeCallback = std::function<void(const ConfigurationChange&)>;
    void registerChangeCallback(const std::string& parameter_path,
                               ChangeCallback callback);
    void unregisterChangeCallback(const std::string& parameter_path);

    // Audit and compliance
    const ConfigurationAuditor& getAuditor() const { return *auditor_; }
    void generateComplianceReport(const std::string& filename) const;
    void generateConfigurationReport(const std::string& filename) const;

    // Statistics
    struct Statistics {
        int total_parameters;
        int safety_critical_parameters;
        int total_changes;
        int pending_changes;
        int rollback_count;
        std::chrono::system_clock::time_point last_change_time;
        std::string last_changed_by;
    };

    Statistics getStatistics() const;

private:
    // Internal data structures
    std::map<std::string, ParameterValue> current_configuration_;
    std::map<std::string, ParameterMetadata> parameter_registry_;
    std::map<std::string, ConfigurationVersion> version_history_;
    std::map<std::string, ConfigurationProfile> profiles_;
    std::map<std::string, ConfigurationChange> pending_changes_;

    // Current state
    std::unique_ptr<ConfigurationVersion> current_version_;
    std::unique_ptr<ConfigurationProfile> active_profile_;

    // Components
    std::unique_ptr<ConfigurationValidator> validator_;
    std::unique_ptr<ConfigurationAuditor> auditor_;

    // Callbacks
    std::map<std::string, std::vector<ChangeCallback>> change_callbacks_;

    // Thread safety
    mutable std::mutex config_mutex_;
    std::atomic<bool> initialized_{false};

    // Helper methods
    ConfigurationChange createChangeRecord(const std::string& path,
                                         const ParameterValue& old_value,
                                         const ParameterValue& new_value,
                                         const std::string& changed_by,
                                         const std::string& reason) const;

    void notifyChangeCallbacks(const ConfigurationChange& change);
    StatusCode applyChange(const ConfigurationChange& change);
    void updateVersion(const std::string& description);

    // Persistence helpers
    Json::Value configurationToJson() const;
    StatusCode loadFromJson(const Json::Value& json);

    // Validation helpers
    bool isPathValid(const std::string& path) const;
    bool hasWritePermission(const std::string& path,
                           const std::string& user) const;
};

/**
 * @brief Configuration file format handler
 */
class ConfigurationFileHandler {
public:
    // File operations
    static StatusCode saveToFile(const std::string& filename,
                               const Json::Value& config);

    static StatusCode loadFromFile(const std::string& filename,
                                 Json::Value& config);

    // Format conversion
    static StatusCode convertToXML(const Json::Value& config,
                                  const std::string& xml_file);

    static StatusCode convertFromXML(const std::string& xml_file,
                                   Json::Value& config);

    // Encryption support
    static StatusCode saveEncrypted(const std::string& filename,
                                  const Json::Value& config,
                                  const std::string& key);

    static StatusCode loadEncrypted(const std::string& filename,
                                  Json::Value& config,
                                  const std::string& key);

    // Checksum validation
    static std::string calculateChecksum(const Json::Value& config);
    static bool validateChecksum(const Json::Value& config,
                               const std::string& expected_checksum);
};

/**
 * @brief Configuration difference analyzer
 */
class ConfigurationDiff {
public:
    struct Difference {
        std::string path;
        ParameterValue old_value;
        ParameterValue new_value;
        std::string change_type; // "added", "modified", "removed"
    };

    // Diff calculation
    static std::vector<Difference> calculateDiff(
        const std::map<std::string, ParameterValue>& config1,
        const std::map<std::string, ParameterValue>& config2);

    // Diff visualization
    static void generateDiffReport(const std::vector<Difference>& diff,
                                 const std::string& filename);

    static std::string generateDiffSummary(const std::vector<Difference>& diff);

    // Impact analysis
    static std::vector<std::string> analyzeImpact(
        const std::vector<Difference>& diff,
        const ConfigurationValidator& validator);
};

/**
 * @brief Configuration migration utilities
 */
class ConfigurationMigrator {
public:
    // Version migration
    static StatusCode migrateConfiguration(
        const ConfigurationVersion& from_version,
        const ConfigurationVersion& to_version,
        std::map<std::string, ParameterValue>& config);

    // Schema migration
    static StatusCode applyMigrationScript(
        const std::string& script_file,
        std::map<std::string, ParameterValue>& config);

    // Backward compatibility
    static bool isBackwardCompatible(
        const ConfigurationVersion& old_version,
        const ConfigurationVersion& new_version);

    // Migration validation
    static bool validateMigration(
        const std::map<std::string, ParameterValue>& old_config,
        const std::map<std::string, ParameterValue>& new_config);
};

} // namespace config
} // namespace ap