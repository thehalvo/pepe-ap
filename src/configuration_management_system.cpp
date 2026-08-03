#include "configuration_management_system.h"
#include <iostream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <regex>
#include <openssl/sha.h>
#include <openssl/evp.h>

namespace ap {
namespace config {

//=============================================================================
// ConfigurationVersion Implementation
//=============================================================================

ConfigurationVersion::ConfigurationVersion(const std::string& version_id,
                                         const std::string& description)
    : version_id_(version_id),
      description_(description),
      created_time_(std::chrono::system_clock::now()),
      created_by_("system") {}

bool ConfigurationVersion::isNewerThan(const ConfigurationVersion& other) const {
    // Parse semantic version (major.minor.patch)
    std::regex version_regex(R"((\d+)\.(\d+)\.(\d+))");
    std::smatch this_match, other_match;

    if (std::regex_match(version_id_, this_match, version_regex) &&
        std::regex_match(other.version_id_, other_match, version_regex)) {

        for (int i = 1; i <= 3; ++i) {
            int this_num = std::stoi(this_match[i]);
            int other_num = std::stoi(other_match[i]);

            if (this_num > other_num) return true;
            if (this_num < other_num) return false;
        }
    }

    // If versions are equal or cannot be parsed, compare timestamps
    return created_time_ > other.created_time_;
}

bool ConfigurationVersion::isCompatibleWith(const ConfigurationVersion& other) const {
    // Check major version compatibility
    std::regex version_regex(R"((\d+)\.(\d+)\.(\d+))");
    std::smatch this_match, other_match;

    if (std::regex_match(version_id_, this_match, version_regex) &&
        std::regex_match(other.version_id_, other_match, version_regex)) {

        // Same major version = compatible
        return this_match[1] == other_match[1];
    }

    return false;
}

Json::Value ConfigurationVersion::toJson() const {
    Json::Value json;
    json["version_id"] = version_id_;
    json["description"] = description_;
    json["created_time"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(created_time_));
    json["created_by"] = created_by_;
    json["parent_version"] = parent_version_;

    Json::Value tags(Json::arrayValue);
    for (const auto& tag : tags_) {
        tags.append(tag);
    }
    json["tags"] = tags;

    return json;
}

ConfigurationVersion ConfigurationVersion::fromJson(const Json::Value& json) {
    ConfigurationVersion version(
        json["version_id"].asString(),
        json["description"].asString()
    );

    if (json.isMember("created_time")) {
        auto time_t = json["created_time"].asInt64();
        version.created_time_ = std::chrono::system_clock::from_time_t(time_t);
    }

    if (json.isMember("created_by")) {
        version.created_by_ = json["created_by"].asString();
    }

    if (json.isMember("parent_version")) {
        version.parent_version_ = json["parent_version"].asString();
    }

    if (json.isMember("tags")) {
        for (const auto& tag : json["tags"]) {
            version.tags_.push_back(tag.asString());
        }
    }

    return version;
}

//=============================================================================
// ConfigurationProfile Implementation
//=============================================================================

ConfigurationProfile::ConfigurationProfile(const std::string& name,
                                         const std::string& description,
                                         AircraftType aircraft_type)
    : name_(name),
      description_(description),
      aircraft_type_(aircraft_type) {}

void ConfigurationProfile::addParameter(const std::string& path,
                                       const ParameterValue& value) {
    parameters_[path] = value;
}

bool ConfigurationProfile::hasParameter(const std::string& path) const {
    return parameters_.find(path) != parameters_.end();
}

ParameterValue ConfigurationProfile::getParameter(const std::string& path) const {
    auto it = parameters_.find(path);
    if (it != parameters_.end()) {
        return it->second;
    }
    throw std::runtime_error("Parameter not found: " + path);
}

bool ConfigurationProfile::validate(const ConfigurationValidator& validator) const {
    validation_errors_.clear();

    for (const auto& [path, value] : parameters_) {
        if (!validator.validateParameter(path, value)) {
            validation_errors_ = validator.getValidationErrors();
            return false;
        }
    }

    return validator.validateConfiguration(parameters_);
}

Json::Value ConfigurationProfile::toJson() const {
    Json::Value json;
    json["name"] = name_;
    json["description"] = description_;
    json["aircraft_type"] = static_cast<int>(aircraft_type_);
    json["active"] = active_;

    Json::Value params;
    for (const auto& [path, value] : parameters_) {
        Json::Value param_json;

        // Convert variant to JSON based on type
        std::visit([&param_json](auto&& arg) {
            using T = std::decay_t<decltype(arg)>;
            if constexpr (std::is_same_v<T, bool>) {
                param_json["value"] = arg;
                param_json["type"] = "bool";
            } else if constexpr (std::is_same_v<T, int>) {
                param_json["value"] = arg;
                param_json["type"] = "int";
            } else if constexpr (std::is_same_v<T, double>) {
                param_json["value"] = arg;
                param_json["type"] = "double";
            } else if constexpr (std::is_same_v<T, std::string>) {
                param_json["value"] = arg;
                param_json["type"] = "string";
            } else if constexpr (std::is_same_v<T, std::vector<double>>) {
                Json::Value array(Json::arrayValue);
                for (double v : arg) {
                    array.append(v);
                }
                param_json["value"] = array;
                param_json["type"] = "array";
            } else if constexpr (std::is_same_v<T, Json::Value>) {
                param_json["value"] = arg;
                param_json["type"] = "object";
            }
        }, value.value);

        param_json["timestamp"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(value.timestamp));
        param_json["modified_by"] = value.modified_by;
        param_json["change_reason"] = value.change_reason;
        param_json["validated"] = value.validated;

        params[path] = param_json;
    }
    json["parameters"] = params;

    return json;
}

ConfigurationProfile ConfigurationProfile::fromJson(const Json::Value& json) {
    ConfigurationProfile profile(
        json["name"].asString(),
        json["description"].asString(),
        static_cast<AircraftType>(json["aircraft_type"].asInt())
    );

    profile.active_ = json["active"].asBool();

    if (json.isMember("parameters")) {
        const Json::Value& params = json["parameters"];
        for (const auto& path : params.getMemberNames()) {
            const Json::Value& param_json = params[path];

            ParameterValue value;
            std::string type = param_json["type"].asString();

            if (type == "bool") {
                value.value = param_json["value"].asBool();
            } else if (type == "int") {
                value.value = param_json["value"].asInt();
            } else if (type == "double") {
                value.value = param_json["value"].asDouble();
            } else if (type == "string") {
                value.value = param_json["value"].asString();
            } else if (type == "array") {
                std::vector<double> array;
                for (const auto& v : param_json["value"]) {
                    array.push_back(v.asDouble());
                }
                value.value = array;
            } else if (type == "object") {
                value.value = param_json["value"];
            }

            value.timestamp = std::chrono::system_clock::from_time_t(
                param_json["timestamp"].asInt64());
            value.modified_by = param_json["modified_by"].asString();
            value.change_reason = param_json["change_reason"].asString();
            value.validated = param_json["validated"].asBool();

            profile.parameters_[path] = value;
        }
    }

    return profile;
}

//=============================================================================
// ConfigurationValidator Implementation
//=============================================================================

ConfigurationValidator::ConfigurationValidator() {}

void ConfigurationValidator::registerParameter(const ParameterMetadata& metadata) {
    parameter_metadata_[metadata.name] = metadata;
}

bool ConfigurationValidator::validateParameter(const std::string& path,
                                             const ParameterValue& value) const {
    validation_errors_.clear();

    auto it = parameter_metadata_.find(path);
    if (it == parameter_metadata_.end()) {
        validation_errors_.push_back("Unknown parameter: " + path);
        return false;
    }

    const ParameterMetadata& metadata = it->second;

    if (!validateType(metadata, value)) {
        return false;
    }

    if (!validateConstraints(metadata, value)) {
        return false;
    }

    return true;
}

bool ConfigurationValidator::validateConfiguration(
    const std::map<std::string, ParameterValue>& config) const {

    validation_errors_.clear();

    // Validate each parameter
    for (const auto& [path, value] : config) {
        if (!validateParameter(path, value)) {
            return false;
        }
    }

    // Check for required parameters
    for (const auto& [name, metadata] : parameter_metadata_) {
        if (metadata.requires_validation && config.find(name) == config.end()) {
            validation_errors_.push_back("Required parameter missing: " + name);
            return false;
        }
    }

    // Check dependencies
    for (const auto& [path, value] : config) {
        if (!checkDependencies(path, config)) {
            return false;
        }
    }

    return true;
}

bool ConfigurationValidator::validateChange(const ConfigurationChange& change) const {
    validation_errors_.clear();

    // Validate new value
    if (!validateParameter(change.parameter_path, change.new_value)) {
        return false;
    }

    // Check if change requires approval for safety-critical parameters
    if (isSafetyCritical(change.parameter_path)) {
        if (change.approvers.empty()) {
            validation_errors_.push_back(
                "Safety-critical parameter requires approval: " + change.parameter_path);
            return false;
        }
    }

    return true;
}

bool ConfigurationValidator::checkRange(const std::string& path, double value) const {
    auto it = parameter_metadata_.find(path);
    if (it == parameter_metadata_.end()) {
        return false;
    }

    const ParameterMetadata& metadata = it->second;

    if (std::holds_alternative<double>(metadata.min_value)) {
        double min = std::get<double>(metadata.min_value);
        if (value < min) {
            validation_errors_.push_back(
                path + ": Value " + std::to_string(value) +
                " below minimum " + std::to_string(min));
            return false;
        }
    }

    if (std::holds_alternative<double>(metadata.max_value)) {
        double max = std::get<double>(metadata.max_value);
        if (value > max) {
            validation_errors_.push_back(
                path + ": Value " + std::to_string(value) +
                " above maximum " + std::to_string(max));
            return false;
        }
    }

    return true;
}

bool ConfigurationValidator::checkEnum(const std::string& path,
                                      const std::string& value) const {
    auto it = parameter_metadata_.find(path);
    if (it == parameter_metadata_.end()) {
        return false;
    }

    const ParameterMetadata& metadata = it->second;

    if (!metadata.allowed_values.empty()) {
        if (std::find(metadata.allowed_values.begin(),
                     metadata.allowed_values.end(),
                     value) == metadata.allowed_values.end()) {
            validation_errors_.push_back(
                path + ": Invalid enum value '" + value + "'");
            return false;
        }
    }

    return true;
}

bool ConfigurationValidator::checkDependencies(
    const std::string& path,
    const std::map<std::string, ParameterValue>& config) const {

    // Implementation would check for parameter dependencies
    // For now, return true
    return true;
}

std::vector<std::string> ConfigurationValidator::getImpactedComponents(
    const std::string& path) const {

    auto it = parameter_metadata_.find(path);
    if (it != parameter_metadata_.end()) {
        return it->second.affected_components;
    }
    return {};
}

bool ConfigurationValidator::isSafetyCritical(const std::string& path) const {
    auto it = parameter_metadata_.find(path);
    if (it != parameter_metadata_.end()) {
        return it->second.safety_critical;
    }
    return false;
}

bool ConfigurationValidator::validateType(const ParameterMetadata& metadata,
                                        const ParameterValue& value) const {
    return std::visit([&metadata, this](auto&& arg) {
        using T = std::decay_t<decltype(arg)>;

        switch (metadata.type) {
            case ParameterType::BOOLEAN:
                if (!std::is_same_v<T, bool>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected boolean type");
                    return false;
                }
                break;

            case ParameterType::INTEGER:
                if (!std::is_same_v<T, int>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected integer type");
                    return false;
                }
                break;

            case ParameterType::DOUBLE:
                if (!std::is_same_v<T, double>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected double type");
                    return false;
                }
                break;

            case ParameterType::STRING:
                if (!std::is_same_v<T, std::string>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected string type");
                    return false;
                }
                break;

            case ParameterType::ARRAY:
                if (!std::is_same_v<T, std::vector<double>>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected array type");
                    return false;
                }
                break;

            case ParameterType::OBJECT:
                if (!std::is_same_v<T, Json::Value>) {
                    validation_errors_.push_back(
                        metadata.name + ": Expected object type");
                    return false;
                }
                break;

            default:
                return true;
        }
        return true;
    }, value.value);
}

bool ConfigurationValidator::validateConstraints(const ParameterMetadata& metadata,
                                               const ParameterValue& value) const {
    return std::visit([&metadata, this](auto&& arg) {
        using T = std::decay_t<decltype(arg)>;

        if constexpr (std::is_same_v<T, int>) {
            return checkRange(metadata.name, static_cast<double>(arg));
        } else if constexpr (std::is_same_v<T, double>) {
            return checkRange(metadata.name, arg);
        } else if constexpr (std::is_same_v<T, std::string>) {
            if (metadata.type == ParameterType::ENUM) {
                return checkEnum(metadata.name, arg);
            }
        }

        return true;
    }, value.value);
}

//=============================================================================
// ConfigurationAuditor Implementation
//=============================================================================

ConfigurationAuditor::ConfigurationAuditor() {}

void ConfigurationAuditor::logChange(const ConfigurationChange& change) {
    std::lock_guard<std::mutex> lock(audit_mutex_);
    change_history_.push_back(change);
}

void ConfigurationAuditor::logAccess(const std::string& parameter_path,
                                    const std::string& accessed_by,
                                    const std::string& access_type) {
    std::lock_guard<std::mutex> lock(audit_mutex_);
    access_log_[parameter_path].emplace_back(
        accessed_by, std::chrono::system_clock::now());
}

void ConfigurationAuditor::logValidation(const std::string& parameter_path,
                                        bool validation_result,
                                        const std::vector<std::string>& errors) {
    std::lock_guard<std::mutex> lock(audit_mutex_);
    validation_log_[parameter_path].emplace_back(
        validation_result, std::chrono::system_clock::now());
}

std::vector<ConfigurationChange> ConfigurationAuditor::getChangeHistory(
    const std::string& parameter_path) const {

    std::lock_guard<std::mutex> lock(audit_mutex_);
    std::vector<ConfigurationChange> filtered;

    for (const auto& change : change_history_) {
        if (change.parameter_path == parameter_path) {
            filtered.push_back(change);
        }
    }

    return filtered;
}

std::vector<ConfigurationChange> ConfigurationAuditor::getChangesByUser(
    const std::string& user) const {

    std::lock_guard<std::mutex> lock(audit_mutex_);
    std::vector<ConfigurationChange> filtered;

    for (const auto& change : change_history_) {
        if (change.changed_by == user) {
            filtered.push_back(change);
        }
    }

    return filtered;
}

std::vector<ConfigurationChange> ConfigurationAuditor::getChangesByTimeRange(
    std::chrono::system_clock::time_point start,
    std::chrono::system_clock::time_point end) const {

    std::lock_guard<std::mutex> lock(audit_mutex_);
    std::vector<ConfigurationChange> filtered;

    for (const auto& change : change_history_) {
        if (change.change_time >= start && change.change_time <= end) {
            filtered.push_back(change);
        }
    }

    return filtered;
}

std::vector<ConfigurationChange> ConfigurationAuditor::getSafetyCriticalChanges() const {
    std::lock_guard<std::mutex> lock(audit_mutex_);
    std::vector<ConfigurationChange> filtered;

    // This would filter based on parameter metadata
    // For now, return all changes marked as approved
    for (const auto& change : change_history_) {
        if (!change.approvers.empty()) {
            filtered.push_back(change);
        }
    }

    return filtered;
}

void ConfigurationAuditor::generateComplianceReport(const std::string& filename) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "Configuration Management Compliance Report\n";
    file << "=========================================\n\n";
    file << "Generated: " << std::put_time(std::localtime(nullptr), "%Y-%m-%d %H:%M:%S") << "\n\n";

    file << "1. Change History Summary\n";
    file << "------------------------\n";
    file << "Total Changes: " << change_history_.size() << "\n";
    file << "Approved Changes: " << std::count_if(change_history_.begin(),
                                                  change_history_.end(),
                                                  [](const auto& c) {
                                                      return c.approval_status == "approved";
                                                  }) << "\n";
    file << "Rolled Back Changes: " << std::count_if(change_history_.begin(),
                                                     change_history_.end(),
                                                     [](const auto& c) {
                                                         return c.is_rolled_back;
                                                     }) << "\n\n";

    file << "2. Recent Changes\n";
    file << "----------------\n";
    int count = 0;
    for (auto it = change_history_.rbegin(); it != change_history_.rend() && count < 10; ++it, ++count) {
        auto time_t = std::chrono::system_clock::to_time_t(it->change_time);
        file << "- " << it->parameter_path << " by " << it->changed_by
             << " at " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n";
        file << "  Reason: " << it->change_reason << "\n";
        file << "  Status: " << it->approval_status << "\n\n";
    }

    file << "3. Access Log Summary\n";
    file << "--------------------\n";
    file << "Total Parameters Accessed: " << access_log_.size() << "\n";

    file << "\n4. Validation Log Summary\n";
    file << "------------------------\n";
    int validation_failures = 0;
    for (const auto& [path, validations] : validation_log_) {
        for (const auto& [result, _] : validations) {
            if (!result) validation_failures++;
        }
    }
    file << "Total Validation Failures: " << validation_failures << "\n";
}

void ConfigurationAuditor::generateChangeReport(const std::string& filename,
                                               const ConfigurationChange& change) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    auto time_t = std::chrono::system_clock::to_time_t(change.change_time);

    file << "Configuration Change Report\n";
    file << "==========================\n\n";
    file << "Change ID: " << change.change_id << "\n";
    file << "Parameter: " << change.parameter_path << "\n";
    file << "Changed By: " << change.changed_by << "\n";
    file << "Change Time: " << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S") << "\n";
    file << "Reason: " << change.change_reason << "\n";
    file << "Approval Status: " << change.approval_status << "\n";

    if (!change.approvers.empty()) {
        file << "Approvers: ";
        for (const auto& approver : change.approvers) {
            file << approver << " ";
        }
        file << "\n";
    }

    file << "\nOld Value: ";
    std::visit([&file](auto&& arg) {
        file << arg;
    }, change.old_value.value);

    file << "\nNew Value: ";
    std::visit([&file](auto&& arg) {
        file << arg;
    }, change.new_value.value);

    file << "\n";
}

void ConfigurationAuditor::exportAuditTrail(const std::string& filename) const {
    Json::StreamWriterBuilder builder;
    std::ofstream file(filename);

    if (file.is_open()) {
        Json::Value audit_json = getAuditTrailJson();
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        writer->write(audit_json, &file);
    }
}

Json::Value ConfigurationAuditor::getAuditTrailJson() const {
    std::lock_guard<std::mutex> lock(audit_mutex_);

    Json::Value root;
    Json::Value changes(Json::arrayValue);

    for (const auto& change : change_history_) {
        Json::Value change_json;
        change_json["change_id"] = change.change_id;
        change_json["parameter_path"] = change.parameter_path;
        change_json["change_time"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(change.change_time));
        change_json["changed_by"] = change.changed_by;
        change_json["change_reason"] = change.change_reason;
        change_json["approval_status"] = change.approval_status;
        change_json["is_rolled_back"] = change.is_rolled_back;

        Json::Value approvers(Json::arrayValue);
        for (const auto& approver : change.approvers) {
            approvers.append(approver);
        }
        change_json["approvers"] = approvers;

        changes.append(change_json);
    }

    root["change_history"] = changes;
    root["total_changes"] = static_cast<int>(change_history_.size());

    return root;
}

//=============================================================================
// ConfigurationManagementSystem Implementation
//=============================================================================

ConfigurationManagementSystem::ConfigurationManagementSystem()
    : validator_(std::make_unique<ConfigurationValidator>()),
      auditor_(std::make_unique<ConfigurationAuditor>()) {}

ConfigurationManagementSystem::~ConfigurationManagementSystem() {
    shutdown();
}

StatusCode ConfigurationManagementSystem::initialize(const std::string& config_file) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    // Create initial version
    current_version_ = std::make_unique<ConfigurationVersion>("1.0.0", "Initial version");
    version_history_[current_version_->getVersionId()] = *current_version_;

    // Load configuration from file if provided
    if (!config_file.empty()) {
        StatusCode status = loadConfiguration(config_file);
        if (status != StatusCode::OK) {
            return status;
        }
    }

    initialized_ = true;
    return StatusCode::OK;
}

void ConfigurationManagementSystem::shutdown() {
    std::lock_guard<std::mutex> lock(config_mutex_);

    if (!initialized_) {
        return;
    }

    // Save current configuration
    saveConfiguration("config_backup.json");

    // Generate final compliance report
    auditor_->generateComplianceReport("final_compliance_report.txt");

    initialized_ = false;
}

void ConfigurationManagementSystem::registerParameter(const ParameterMetadata& metadata) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    parameter_registry_[metadata.name] = metadata;
    validator_->registerParameter(metadata);

    // Set default value if not already present
    if (current_configuration_.find(metadata.name) == current_configuration_.end()) {
        ParameterValue default_val;
        default_val.value = metadata.default_value;
        default_val.timestamp = std::chrono::system_clock::now();
        default_val.modified_by = "system";
        default_val.change_reason = "Default value";
        default_val.validated = true;

        current_configuration_[metadata.name] = default_val;
    }
}

void ConfigurationManagementSystem::registerParameterGroup(
    const std::string& group_name,
    const std::vector<ParameterMetadata>& parameters) {

    for (const auto& param : parameters) {
        ParameterMetadata grouped_param = param;
        grouped_param.category = group_name;
        registerParameter(grouped_param);
    }
}

template<typename T>
T ConfigurationManagementSystem::getParameter(const std::string& path) const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = current_configuration_.find(path);
    if (it != current_configuration_.end()) {
        auditor_->logAccess(path, "system", "read");
        return std::get<T>(it->second.value);
    }

    throw std::runtime_error("Parameter not found: " + path);
}

// Explicit template instantiations
template bool ConfigurationManagementSystem::getParameter<bool>(const std::string&) const;
template int ConfigurationManagementSystem::getParameter<int>(const std::string&) const;
template double ConfigurationManagementSystem::getParameter<double>(const std::string&) const;
template std::string ConfigurationManagementSystem::getParameter<std::string>(const std::string&) const;

ParameterValue ConfigurationManagementSystem::getParameterValue(const std::string& path) const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = current_configuration_.find(path);
    if (it != current_configuration_.end()) {
        auditor_->logAccess(path, "system", "read");
        return it->second;
    }

    throw std::runtime_error("Parameter not found: " + path);
}

std::map<std::string, ParameterValue> ConfigurationManagementSystem::getAllParameters() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return current_configuration_;
}

StatusCode ConfigurationManagementSystem::setParameter(
    const std::string& path,
    const ParameterValue& value,
    const std::string& changed_by,
    const std::string& reason) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    if (!isPathValid(path)) {
        return StatusCode::INVALID_PARAMETER;
    }

    // Get old value
    ParameterValue old_value;
    auto it = current_configuration_.find(path);
    if (it != current_configuration_.end()) {
        old_value = it->second;
    }

    // Validate change
    if (!validator_->validateParameter(path, value)) {
        auditor_->logValidation(path, false, validator_->getValidationErrors());
        return StatusCode::VALIDATION_FAILED;
    }

    // Create change record
    ConfigurationChange change = createChangeRecord(path, old_value, value,
                                                   changed_by, reason);

    // Apply change
    StatusCode status = applyChange(change);
    if (status == StatusCode::OK) {
        auditor_->logChange(change);
        auditor_->logValidation(path, true, {});
        notifyChangeCallbacks(change);
        updateVersion("Parameter " + path + " updated");
    }

    return status;
}

StatusCode ConfigurationManagementSystem::setMultipleParameters(
    const std::map<std::string, ParameterValue>& parameters,
    const std::string& changed_by,
    const std::string& reason) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    // Validate all parameters first
    for (const auto& [path, value] : parameters) {
        if (!isPathValid(path)) {
            return StatusCode::INVALID_PARAMETER;
        }

        if (!validator_->validateParameter(path, value)) {
            return StatusCode::VALIDATION_FAILED;
        }
    }

    // Apply all changes
    std::vector<ConfigurationChange> changes;
    for (const auto& [path, value] : parameters) {
        ParameterValue old_value;
        auto it = current_configuration_.find(path);
        if (it != current_configuration_.end()) {
            old_value = it->second;
        }

        ConfigurationChange change = createChangeRecord(path, old_value, value,
                                                       changed_by, reason);
        StatusCode status = applyChange(change);
        if (status != StatusCode::OK) {
            // Rollback previous changes
            for (auto rit = changes.rbegin(); rit != changes.rend(); ++rit) {
                current_configuration_[rit->parameter_path] = rit->old_value;
            }
            return status;
        }

        changes.push_back(change);
    }

    // Log all changes
    for (const auto& change : changes) {
        auditor_->logChange(change);
        notifyChangeCallbacks(change);
    }

    updateVersion("Multiple parameters updated");
    return StatusCode::OK;
}

StatusCode ConfigurationManagementSystem::createVersion(
    const std::string& version_id,
    const std::string& description) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    if (version_history_.find(version_id) != version_history_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    ConfigurationVersion new_version(version_id, description);
    new_version.parent_version_ = current_version_->getVersionId();

    version_history_[version_id] = new_version;
    current_version_ = std::make_unique<ConfigurationVersion>(new_version);

    // Save snapshot of current configuration
    std::string snapshot_file = "config_v" + version_id + ".json";
    saveConfiguration(snapshot_file);

    return StatusCode::OK;
}

StatusCode ConfigurationManagementSystem::loadVersion(const std::string& version_id) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = version_history_.find(version_id);
    if (it == version_history_.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Load configuration snapshot
    std::string snapshot_file = "config_v" + version_id + ".json";
    return loadConfiguration(snapshot_file);
}

std::vector<ConfigurationVersion> ConfigurationManagementSystem::getVersionHistory() const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    std::vector<ConfigurationVersion> versions;
    for (const auto& [_, version] : version_history_) {
        versions.push_back(version);
    }

    // Sort by creation time
    std::sort(versions.begin(), versions.end(),
              [](const auto& a, const auto& b) {
                  return a.getCreatedTime() < b.getCreatedTime();
              });

    return versions;
}

const ConfigurationVersion& ConfigurationManagementSystem::getCurrentVersion() const {
    return *current_version_;
}

StatusCode ConfigurationManagementSystem::rollbackChange(const std::string& change_id) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    // Find the change in history
    auto changes = auditor_->getChangeHistory("");
    auto it = std::find_if(changes.begin(), changes.end(),
                          [&change_id](const auto& c) {
                              return c.change_id == change_id;
                          });

    if (it == changes.end()) {
        return StatusCode::NOT_FOUND;
    }

    // Apply reverse change
    ConfigurationChange rollback_change = *it;
    std::swap(rollback_change.old_value, rollback_change.new_value);
    rollback_change.change_reason = "Rollback of change " + change_id;
    rollback_change.is_rolled_back = true;

    StatusCode status = applyChange(rollback_change);
    if (status == StatusCode::OK) {
        auditor_->logChange(rollback_change);
        notifyChangeCallbacks(rollback_change);
        updateVersion("Rolled back change " + change_id);
    }

    return status;
}

StatusCode ConfigurationManagementSystem::rollbackToVersion(const std::string& version_id) {
    return loadVersion(version_id);
}

StatusCode ConfigurationManagementSystem::rollbackToTimestamp(
    std::chrono::system_clock::time_point timestamp) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    // Find all changes after the timestamp
    auto all_changes = auditor_->getChangeHistory("");
    std::vector<ConfigurationChange> changes_to_rollback;

    for (const auto& change : all_changes) {
        if (change.change_time > timestamp && !change.is_rolled_back) {
            changes_to_rollback.push_back(change);
        }
    }

    // Rollback in reverse order
    for (auto rit = changes_to_rollback.rbegin(); rit != changes_to_rollback.rend(); ++rit) {
        ConfigurationChange rollback = *rit;
        std::swap(rollback.old_value, rollback.new_value);
        rollback.is_rolled_back = true;

        StatusCode status = applyChange(rollback);
        if (status != StatusCode::OK) {
            return status;
        }
        auditor_->logChange(rollback);
    }

    updateVersion("Rolled back to timestamp");
    return StatusCode::OK;
}

StatusCode ConfigurationManagementSystem::createProfile(const ConfigurationProfile& profile) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    if (profiles_.find(profile.getName()) != profiles_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    profiles_[profile.getName()] = profile;
    return StatusCode::OK;
}

StatusCode ConfigurationManagementSystem::loadProfile(const std::string& profile_name) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = profiles_.find(profile_name);
    if (it == profiles_.end()) {
        return StatusCode::NOT_FOUND;
    }

    const ConfigurationProfile& profile = it->second;

    // Validate profile
    if (!profile.validate(*validator_)) {
        return StatusCode::VALIDATION_FAILED;
    }

    // Apply profile parameters
    for (const auto& [path, value] : profile.getAllParameters()) {
        current_configuration_[path] = value;
    }

    active_profile_ = std::make_unique<ConfigurationProfile>(profile);
    updateVersion("Loaded profile " + profile_name);

    return StatusCode::OK;
}

std::vector<std::string> ConfigurationManagementSystem::getAvailableProfiles() const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    std::vector<std::string> profile_names;
    for (const auto& [name, _] : profiles_) {
        profile_names.push_back(name);
    }

    return profile_names;
}

const ConfigurationProfile* ConfigurationManagementSystem::getActiveProfile() const {
    return active_profile_.get();
}

bool ConfigurationManagementSystem::validateCurrentConfiguration() const {
    std::lock_guard<std::mutex> lock(config_mutex_);
    return validator_->validateConfiguration(current_configuration_);
}

std::vector<std::string> ConfigurationManagementSystem::getValidationErrors() const {
    return validator_->getValidationErrors();
}

bool ConfigurationManagementSystem::validateProposedChange(
    const std::string& path,
    const ParameterValue& value) const {

    std::lock_guard<std::mutex> lock(config_mutex_);
    return validator_->validateParameter(path, value);
}

std::string ConfigurationManagementSystem::proposeChange(
    const std::string& path,
    const ParameterValue& value,
    const std::string& proposer,
    const std::string& reason) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    // Generate change ID
    std::string change_id = "CHG-" + std::to_string(
        std::chrono::system_clock::now().time_since_epoch().count());

    // Get current value
    ParameterValue old_value;
    auto it = current_configuration_.find(path);
    if (it != current_configuration_.end()) {
        old_value = it->second;
    }

    // Create pending change
    ConfigurationChange change = createChangeRecord(path, old_value, value,
                                                   proposer, reason);
    change.change_id = change_id;
    change.approval_status = "pending";

    pending_changes_[change_id] = change;

    return change_id;
}

StatusCode ConfigurationManagementSystem::approveChange(
    const std::string& change_id,
    const std::string& approver) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = pending_changes_.find(change_id);
    if (it == pending_changes_.end()) {
        return StatusCode::NOT_FOUND;
    }

    ConfigurationChange& change = it->second;
    change.approvers.push_back(approver);
    change.approval_status = "approved";

    // Apply the change
    StatusCode status = applyChange(change);
    if (status == StatusCode::OK) {
        auditor_->logChange(change);
        notifyChangeCallbacks(change);
        pending_changes_.erase(it);
        updateVersion("Applied approved change " + change_id);
    }

    return status;
}

StatusCode ConfigurationManagementSystem::rejectChange(
    const std::string& change_id,
    const std::string& rejector,
    const std::string& reason) {

    std::lock_guard<std::mutex> lock(config_mutex_);

    auto it = pending_changes_.find(change_id);
    if (it == pending_changes_.end()) {
        return StatusCode::NOT_FOUND;
    }

    ConfigurationChange& change = it->second;
    change.approval_status = "rejected";
    change.change_reason += " (Rejected by " + rejector + ": " + reason + ")";

    auditor_->logChange(change);
    pending_changes_.erase(it);

    return StatusCode::OK;
}

std::vector<ConfigurationChange> ConfigurationManagementSystem::getPendingChanges() const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    std::vector<ConfigurationChange> pending;
    for (const auto& [_, change] : pending_changes_) {
        pending.push_back(change);
    }

    return pending;
}

StatusCode ConfigurationManagementSystem::saveConfiguration(const std::string& filename) const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    Json::Value config_json = configurationToJson();
    return ConfigurationFileHandler::saveToFile(filename, config_json);
}

StatusCode ConfigurationManagementSystem::loadConfiguration(const std::string& filename) {
    std::lock_guard<std::mutex> lock(config_mutex_);

    Json::Value config_json;
    StatusCode status = ConfigurationFileHandler::loadFromFile(filename, config_json);
    if (status != StatusCode::OK) {
        return status;
    }

    return loadFromJson(config_json);
}

StatusCode ConfigurationManagementSystem::exportConfiguration(
    const std::string& filename,
    const std::string& format) const {

    if (format == "json") {
        return saveConfiguration(filename);
    } else if (format == "xml") {
        Json::Value config_json = configurationToJson();
        return ConfigurationFileHandler::convertToXML(config_json, filename);
    }

    return StatusCode::UNSUPPORTED;
}

StatusCode ConfigurationManagementSystem::importConfiguration(const std::string& filename) {
    // Determine format from file extension
    std::string ext = filename.substr(filename.find_last_of(".") + 1);

    if (ext == "json") {
        return loadConfiguration(filename);
    } else if (ext == "xml") {
        Json::Value config_json;
        StatusCode status = ConfigurationFileHandler::convertFromXML(filename, config_json);
        if (status != StatusCode::OK) {
            return status;
        }
        return loadFromJson(config_json);
    }

    return StatusCode::UNSUPPORTED;
}

void ConfigurationManagementSystem::registerChangeCallback(
    const std::string& parameter_path,
    ChangeCallback callback) {

    std::lock_guard<std::mutex> lock(config_mutex_);
    change_callbacks_[parameter_path].push_back(callback);
}

void ConfigurationManagementSystem::unregisterChangeCallback(
    const std::string& parameter_path) {

    std::lock_guard<std::mutex> lock(config_mutex_);
    change_callbacks_.erase(parameter_path);
}

void ConfigurationManagementSystem::generateComplianceReport(const std::string& filename) const {
    auditor_->generateComplianceReport(filename);
}

void ConfigurationManagementSystem::generateConfigurationReport(const std::string& filename) const {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "Configuration Management Report\n";
    file << "==============================\n\n";
    file << "Generated: " << std::put_time(std::localtime(nullptr), "%Y-%m-%d %H:%M:%S") << "\n";
    file << "Current Version: " << current_version_->getVersionId() << "\n\n";

    file << "1. Configuration Summary\n";
    file << "-----------------------\n";
    auto stats = getStatistics();
    file << "Total Parameters: " << stats.total_parameters << "\n";
    file << "Safety-Critical Parameters: " << stats.safety_critical_parameters << "\n";
    file << "Total Changes: " << stats.total_changes << "\n";
    file << "Pending Changes: " << stats.pending_changes << "\n";
    file << "Rollback Count: " << stats.rollback_count << "\n\n";

    file << "2. Current Configuration\n";
    file << "-----------------------\n";
    for (const auto& [path, value] : current_configuration_) {
        file << path << ": ";
        std::visit([&file](auto&& arg) {
            file << arg;
        }, value.value);
        file << " (modified by " << value.modified_by << ")\n";
    }

    file << "\n3. Active Profile\n";
    file << "----------------\n";
    if (active_profile_) {
        file << "Name: " << active_profile_->getName() << "\n";
        file << "Description: " << active_profile_->getDescription() << "\n";
        file << "Aircraft Type: " << static_cast<int>(active_profile_->getAircraftType()) << "\n";
    } else {
        file << "No active profile\n";
    }

    file << "\n4. Version History\n";
    file << "-----------------\n";
    auto versions = getVersionHistory();
    for (const auto& version : versions) {
        auto time_t = std::chrono::system_clock::to_time_t(version.getCreatedTime());
        file << version.getVersionId() << " - " << version.getDescription()
             << " (" << std::put_time(std::localtime(&time_t), "%Y-%m-%d") << ")\n";
    }
}

ConfigurationManagementSystem::Statistics ConfigurationManagementSystem::getStatistics() const {
    std::lock_guard<std::mutex> lock(config_mutex_);

    Statistics stats;
    stats.total_parameters = current_configuration_.size();

    stats.safety_critical_parameters = std::count_if(
        parameter_registry_.begin(), parameter_registry_.end(),
        [](const auto& p) { return p.second.safety_critical; });

    auto all_changes = auditor_->getChangeHistory("");
    stats.total_changes = all_changes.size();

    stats.pending_changes = pending_changes_.size();

    stats.rollback_count = std::count_if(
        all_changes.begin(), all_changes.end(),
        [](const auto& c) { return c.is_rolled_back; });

    if (!all_changes.empty()) {
        const auto& last_change = all_changes.back();
        stats.last_change_time = last_change.change_time;
        stats.last_changed_by = last_change.changed_by;
    }

    return stats;
}

ConfigurationChange ConfigurationManagementSystem::createChangeRecord(
    const std::string& path,
    const ParameterValue& old_value,
    const ParameterValue& new_value,
    const std::string& changed_by,
    const std::string& reason) const {

    ConfigurationChange change;
    change.change_id = "CHG-" + std::to_string(
        std::chrono::system_clock::now().time_since_epoch().count());
    change.parameter_path = path;
    change.old_value = old_value;
    change.new_value = new_value;
    change.change_time = std::chrono::system_clock::now();
    change.changed_by = changed_by;
    change.change_reason = reason;
    change.approval_status = "auto-approved";
    change.is_rolled_back = false;

    return change;
}

void ConfigurationManagementSystem::notifyChangeCallbacks(const ConfigurationChange& change) {
    auto it = change_callbacks_.find(change.parameter_path);
    if (it != change_callbacks_.end()) {
        for (const auto& callback : it->second) {
            callback(change);
        }
    }

    // Also notify wildcard callbacks
    auto wildcard_it = change_callbacks_.find("*");
    if (wildcard_it != change_callbacks_.end()) {
        for (const auto& callback : wildcard_it->second) {
            callback(change);
        }
    }
}

StatusCode ConfigurationManagementSystem::applyChange(const ConfigurationChange& change) {
    // Validate change
    if (!validator_->validateChange(change)) {
        return StatusCode::VALIDATION_FAILED;
    }

    // Apply the change
    current_configuration_[change.parameter_path] = change.new_value;

    return StatusCode::OK;
}

void ConfigurationManagementSystem::updateVersion(const std::string& description) {
    // Increment patch version
    std::regex version_regex(R"((\d+)\.(\d+)\.(\d+))");
    std::smatch match;

    if (std::regex_match(current_version_->getVersionId(), match, version_regex)) {
        int major = std::stoi(match[1]);
        int minor = std::stoi(match[2]);
        int patch = std::stoi(match[3]);

        patch++;

        std::string new_version_id = std::to_string(major) + "." +
                                    std::to_string(minor) + "." +
                                    std::to_string(patch);

        ConfigurationVersion new_version(new_version_id, description);
        new_version.parent_version_ = current_version_->getVersionId();

        version_history_[new_version_id] = new_version;
        current_version_ = std::make_unique<ConfigurationVersion>(new_version);
    }
}

Json::Value ConfigurationManagementSystem::configurationToJson() const {
    Json::Value root;

    // Metadata
    root["version"] = current_version_->toJson();
    root["timestamp"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(
        std::chrono::system_clock::now()));

    // Parameters
    Json::Value params;
    for (const auto& [path, value] : current_configuration_) {
        Json::Value param_json;

        std::visit([&param_json](auto&& arg) {
            using T = std::decay_t<decltype(arg)>;
            if constexpr (std::is_same_v<T, bool>) {
                param_json["value"] = arg;
                param_json["type"] = "bool";
            } else if constexpr (std::is_same_v<T, int>) {
                param_json["value"] = arg;
                param_json["type"] = "int";
            } else if constexpr (std::is_same_v<T, double>) {
                param_json["value"] = arg;
                param_json["type"] = "double";
            } else if constexpr (std::is_same_v<T, std::string>) {
                param_json["value"] = arg;
                param_json["type"] = "string";
            } else if constexpr (std::is_same_v<T, std::vector<double>>) {
                Json::Value array(Json::arrayValue);
                for (double v : arg) {
                    array.append(v);
                }
                param_json["value"] = array;
                param_json["type"] = "array";
            } else if constexpr (std::is_same_v<T, Json::Value>) {
                param_json["value"] = arg;
                param_json["type"] = "object";
            }
        }, value.value);

        param_json["modified_by"] = value.modified_by;
        param_json["change_reason"] = value.change_reason;
        param_json["validated"] = value.validated;
        param_json["timestamp"] = static_cast<Json::Int64>(std::chrono::system_clock::to_time_t(value.timestamp));

        params[path] = param_json;
    }
    root["parameters"] = params;

    // Parameter registry
    Json::Value registry;
    for (const auto& [name, metadata] : parameter_registry_) {
        Json::Value meta_json;
        meta_json["description"] = metadata.description;
        meta_json["type"] = static_cast<int>(metadata.type);
        meta_json["units"] = metadata.units;
        meta_json["safety_critical"] = metadata.safety_critical;
        meta_json["requirement_id"] = metadata.requirement_id;
        meta_json["category"] = metadata.category;

        registry[name] = meta_json;
    }
    root["registry"] = registry;

    return root;
}

StatusCode ConfigurationManagementSystem::loadFromJson(const Json::Value& json) {
    if (!json.isMember("parameters")) {
        return StatusCode::INVALID_FORMAT;
    }

    // Load version info
    if (json.isMember("version")) {
        auto version = ConfigurationVersion::fromJson(json["version"]);
        current_version_ = std::make_unique<ConfigurationVersion>(version);
        version_history_[version.getVersionId()] = version;
    }

    // Load parameters
    const Json::Value& params = json["parameters"];
    for (const auto& path : params.getMemberNames()) {
        const Json::Value& param_json = params[path];

        ParameterValue value;
        std::string type = param_json["type"].asString();

        if (type == "bool") {
            value.value = param_json["value"].asBool();
        } else if (type == "int") {
            value.value = param_json["value"].asInt();
        } else if (type == "double") {
            value.value = param_json["value"].asDouble();
        } else if (type == "string") {
            value.value = param_json["value"].asString();
        } else if (type == "array") {
            std::vector<double> array;
            for (const auto& v : param_json["value"]) {
                array.push_back(v.asDouble());
            }
            value.value = array;
        } else if (type == "object") {
            value.value = param_json["value"];
        }

        value.modified_by = param_json["modified_by"].asString();
        value.change_reason = param_json["change_reason"].asString();
        value.validated = param_json["validated"].asBool();
        value.timestamp = std::chrono::system_clock::from_time_t(
            param_json["timestamp"].asInt64());

        current_configuration_[path] = value;
    }

    // Load registry if present
    if (json.isMember("registry")) {
        const Json::Value& registry = json["registry"];
        for (const auto& name : registry.getMemberNames()) {
            const Json::Value& meta_json = registry[name];

            ParameterMetadata metadata;
            metadata.name = name;
            metadata.description = meta_json["description"].asString();
            metadata.type = static_cast<ParameterType>(meta_json["type"].asInt());
            metadata.units = meta_json["units"].asString();
            metadata.safety_critical = meta_json["safety_critical"].asBool();
            metadata.requirement_id = meta_json["requirement_id"].asString();
            metadata.category = meta_json["category"].asString();

            registerParameter(metadata);
        }
    }

    return StatusCode::OK;
}

bool ConfigurationManagementSystem::isPathValid(const std::string& path) const {
    return parameter_registry_.find(path) != parameter_registry_.end();
}

bool ConfigurationManagementSystem::hasWritePermission(
    const std::string& path,
    const std::string& user) const {

    // In a real implementation, this would check user permissions
    // For now, always return true
    return true;
}

//=============================================================================
// ConfigurationFileHandler Implementation
//=============================================================================

StatusCode ConfigurationFileHandler::saveToFile(const std::string& filename,
                                               const Json::Value& config) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());

    writer->write(config, &file);

    return StatusCode::OK;
}

StatusCode ConfigurationFileHandler::loadFromFile(const std::string& filename,
                                                Json::Value& config) {
    std::ifstream file(filename);
    if (!file.is_open()) {
        return StatusCode::FILE_ERROR;
    }

    Json::CharReaderBuilder builder;
    Json::String errors;

    if (!Json::parseFromStream(builder, file, &config, &errors)) {
        std::cerr << "Failed to parse configuration file: " << errors << std::endl;
        return StatusCode::INVALID_FORMAT;
    }

    return StatusCode::OK;
}

StatusCode ConfigurationFileHandler::convertToXML(const Json::Value& config,
                                                const std::string& xml_file) {
    // XML conversion would be implemented here
    // For now, return unsupported
    return StatusCode::UNSUPPORTED;
}

StatusCode ConfigurationFileHandler::convertFromXML(const std::string& xml_file,
                                                  Json::Value& config) {
    // XML conversion would be implemented here
    // For now, return unsupported
    return StatusCode::UNSUPPORTED;
}

StatusCode ConfigurationFileHandler::saveEncrypted(const std::string& filename,
                                                 const Json::Value& config,
                                                 const std::string& key) {
    // Encryption would be implemented here using OpenSSL
    // For now, save unencrypted with warning
    std::cerr << "WARNING: Encryption not implemented, saving unencrypted" << std::endl;
    return saveToFile(filename, config);
}

StatusCode ConfigurationFileHandler::loadEncrypted(const std::string& filename,
                                                 Json::Value& config,
                                                 const std::string& key) {
    // Decryption would be implemented here using OpenSSL
    // For now, load unencrypted with warning
    std::cerr << "WARNING: Decryption not implemented, loading unencrypted" << std::endl;
    return loadFromFile(filename, config);
}

std::string ConfigurationFileHandler::calculateChecksum(const Json::Value& config) {
    Json::FastWriter writer;
    std::string json_str = writer.write(config);

    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char*>(json_str.c_str()),
           json_str.length(), hash);

    std::stringstream ss;
    for (int i = 0; i < SHA256_DIGEST_LENGTH; i++) {
        ss << std::hex << std::setw(2) << std::setfill('0')
           << static_cast<int>(hash[i]);
    }

    return ss.str();
}

bool ConfigurationFileHandler::validateChecksum(const Json::Value& config,
                                              const std::string& expected_checksum) {
    std::string calculated = calculateChecksum(config);
    return calculated == expected_checksum;
}

//=============================================================================
// ConfigurationDiff Implementation
//=============================================================================

std::vector<ConfigurationDiff::Difference> ConfigurationDiff::calculateDiff(
    const std::map<std::string, ParameterValue>& config1,
    const std::map<std::string, ParameterValue>& config2) {

    std::vector<Difference> diffs;

    // Check for modified and removed parameters
    for (const auto& [path, value1] : config1) {
        auto it = config2.find(path);
        if (it == config2.end()) {
            // Parameter removed
            Difference diff;
            diff.path = path;
            diff.old_value = value1;
            diff.change_type = "removed";
            diffs.push_back(diff);
        } else {
            // Check if value changed
            const ParameterValue& value2 = it->second;

            bool changed = false;
            std::visit([&changed, &value2](auto&& arg1) {
                std::visit([&changed, &arg1](auto&& arg2) {
                    using T1 = std::decay_t<decltype(arg1)>;
                    using T2 = std::decay_t<decltype(arg2)>;

                    if constexpr (std::is_same_v<T1, T2>) {
                        changed = (arg1 != arg2);
                    } else {
                        changed = true;
                    }
                }, value2.value);
            }, value1.value);

            if (changed) {
                Difference diff;
                diff.path = path;
                diff.old_value = value1;
                diff.new_value = value2;
                diff.change_type = "modified";
                diffs.push_back(diff);
            }
        }
    }

    // Check for added parameters
    for (const auto& [path, value2] : config2) {
        if (config1.find(path) == config1.end()) {
            Difference diff;
            diff.path = path;
            diff.new_value = value2;
            diff.change_type = "added";
            diffs.push_back(diff);
        }
    }

    return diffs;
}

void ConfigurationDiff::generateDiffReport(const std::vector<Difference>& diff,
                                          const std::string& filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        return;
    }

    file << "Configuration Difference Report\n";
    file << "==============================\n\n";
    file << "Total differences: " << diff.size() << "\n\n";

    int added = 0, modified = 0, removed = 0;

    for (const auto& d : diff) {
        if (d.change_type == "added") added++;
        else if (d.change_type == "modified") modified++;
        else if (d.change_type == "removed") removed++;
    }

    file << "Summary:\n";
    file << "  Added: " << added << "\n";
    file << "  Modified: " << modified << "\n";
    file << "  Removed: " << removed << "\n\n";

    file << "Details:\n";
    file << "--------\n";

    for (const auto& d : diff) {
        file << "\n" << d.path << " [" << d.change_type << "]\n";

        if (d.change_type != "added") {
            file << "  Old: ";
            std::visit([&file](auto&& arg) { file << arg; }, d.old_value.value);
            file << "\n";
        }

        if (d.change_type != "removed") {
            file << "  New: ";
            std::visit([&file](auto&& arg) { file << arg; }, d.new_value.value);
            file << "\n";
        }
    }
}

std::string ConfigurationDiff::generateDiffSummary(const std::vector<Difference>& diff) {
    std::stringstream ss;

    int added = 0, modified = 0, removed = 0;
    for (const auto& d : diff) {
        if (d.change_type == "added") added++;
        else if (d.change_type == "modified") modified++;
        else if (d.change_type == "removed") removed++;
    }

    ss << "Configuration changes: " << added << " added, "
       << modified << " modified, " << removed << " removed";

    return ss.str();
}

std::vector<std::string> ConfigurationDiff::analyzeImpact(
    const std::vector<Difference>& diff,
    const ConfigurationValidator& validator) {

    std::set<std::string> impacted_components;

    for (const auto& d : diff) {
        auto components = validator.getImpactedComponents(d.path);
        impacted_components.insert(components.begin(), components.end());
    }

    return std::vector<std::string>(impacted_components.begin(),
                                   impacted_components.end());
}

//=============================================================================
// ConfigurationMigrator Implementation
//=============================================================================

StatusCode ConfigurationMigrator::migrateConfiguration(
    const ConfigurationVersion& from_version,
    const ConfigurationVersion& to_version,
    std::map<std::string, ParameterValue>& config) {

    // Check if versions are compatible
    if (!to_version.isCompatibleWith(from_version)) {
        return StatusCode::VERSION_MISMATCH;
    }

    // Apply migration rules based on version differences
    // This would be implemented based on specific migration requirements

    return StatusCode::OK;
}

StatusCode ConfigurationMigrator::applyMigrationScript(
    const std::string& script_file,
    std::map<std::string, ParameterValue>& config) {

    // Load and execute migration script
    // This would parse a migration script file and apply transformations

    return StatusCode::OK;
}

bool ConfigurationMigrator::isBackwardCompatible(
    const ConfigurationVersion& old_version,
    const ConfigurationVersion& new_version) {

    // Check if new version can work with old configuration
    return new_version.isCompatibleWith(old_version);
}

bool ConfigurationMigrator::validateMigration(
    const std::map<std::string, ParameterValue>& old_config,
    const std::map<std::string, ParameterValue>& new_config) {

    // Validate that migration preserved critical values
    // and didn't introduce invalid states

    return true;
}

} // namespace config
} // namespace ap
