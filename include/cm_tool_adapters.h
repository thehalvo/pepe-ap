#ifndef CM_TOOL_ADAPTERS_H
#define CM_TOOL_ADAPTERS_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <optional>
#include <chrono>
#include <functional>
#include <variant>

#include "ap_types.h"
#include "certification.h"
#include "requirements_traceability_matrix.h"

namespace ap {
namespace cm {

/**
 * @brief Supported CM tool types for requirements management
 *
 * Traces to CR-DEL-01: Requirements Traceability Matrix shall be produced
 * showing coverage of every functional, safety, and performance requirement
 */
enum class CMToolType {
    DOORS,              // IBM Rational DOORS
    DOORS_NEXT,         // IBM DOORS Next Generation
    POLARION,           // Siemens Polarion ALM
    JAMA_CONNECT,       // Jama Connect
    CODEBEAMER,         // PTC Codebeamer
    REQIF,              // ReqIF standard format (ISO 29148)
    OSLC,               // Open Services for Lifecycle Collaboration
    INTERNAL            // Internal JSON/Markdown based system
};

/**
 * @brief Connection configuration for CM tools
 */
struct CMToolConnectionConfig {
    CMToolType tool_type;
    std::string server_url;
    std::string username;
    std::string api_token;
    std::string project_id;
    std::string module_path;

    int connection_timeout_ms = 30000;
    int request_timeout_ms = 60000;
    bool verify_ssl = true;

    std::map<std::string, std::string> custom_headers;
    std::map<std::string, std::string> proxy_settings;
};

/**
 * @brief Requirement exchange format for CM tool interoperability
 */
struct CMRequirement {
    std::string id;
    std::string external_id;
    std::string title;
    std::string description;
    std::string requirement_type;
    std::string status;
    std::string priority;

    certification::DesignAssuranceLevel dal;
    certification::RequirementType type;

    std::string rationale;
    std::string source;
    std::string version;
    std::string created_by;
    std::string modified_by;
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point modified_date;

    std::vector<std::string> parent_ids;
    std::vector<std::string> child_ids;
    std::vector<std::string> linked_test_cases;
    std::vector<std::string> linked_artifacts;

    std::map<std::string, std::string> custom_attributes;

    bool is_safety_critical = false;
    bool is_derived = false;
    bool requires_verification = true;
};

/**
 * @brief Traceability link for CM tool synchronization
 */
struct CMTraceabilityLink {
    std::string source_id;
    std::string source_type;
    std::string target_id;
    std::string target_type;
    std::string link_type;
    std::string description;

    bool bidirectional = true;
    bool suspect = false;

    std::chrono::system_clock::time_point created_date;
    std::string created_by;
};

/**
 * @brief Synchronization result for CM tool operations
 */
struct CMSyncResult {
    bool success;

    size_t requirements_imported;
    size_t requirements_exported;
    size_t requirements_updated;
    size_t links_synchronized;

    std::vector<std::string> created_ids;
    std::vector<std::string> updated_ids;
    std::vector<std::string> failed_ids;
    std::vector<std::string> warnings;
    std::vector<std::string> errors;

    std::chrono::system_clock::time_point sync_timestamp;
    std::string sync_log;
};

/**
 * @brief ReqIF exchange format specification (ISO 29148 compliant)
 */
struct ReqIFSpecification {
    std::string identifier;
    std::string long_name;
    std::string description;
    std::string last_change;

    struct DataType {
        std::string identifier;
        std::string long_name;
        std::string type;
        std::vector<std::string> enum_values;
    };

    struct SpecType {
        std::string identifier;
        std::string long_name;
        std::vector<std::string> attribute_definitions;
    };

    std::vector<DataType> data_types;
    std::vector<SpecType> spec_types;
    std::vector<CMRequirement> spec_objects;
    std::vector<CMTraceabilityLink> spec_relations;
};

/**
 * @brief OSLC resource representation
 */
struct OSLCResource {
    std::string about;
    std::string resource_type;
    std::string title;
    std::string description;
    std::string identifier;
    std::string creator;
    std::string contributor;
    std::string created;
    std::string modified;

    std::vector<std::string> subject;
    std::map<std::string, std::string> properties;
    std::vector<OSLCResource> links;
};

/**
 * @brief Abstract base class for CM tool adapters
 *
 * Traces to VR-FCC-05: Requirements traceability shall be maintained
 * from system requirements through test cases
 */
class CMToolAdapter {
public:
    virtual ~CMToolAdapter() = default;

    virtual bool connect(const CMToolConnectionConfig& config) = 0;
    virtual bool disconnect() = 0;
    virtual bool isConnected() const = 0;

    virtual CMSyncResult importRequirements(const std::string& module_path) = 0;
    virtual CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) = 0;

    virtual CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) = 0;

    virtual std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const = 0;
    virtual std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const = 0;

    virtual bool updateRequirement(const CMRequirement& requirement) = 0;
    virtual bool deleteRequirement(const std::string& req_id) = 0;

    virtual std::string generateCertificationReport() const = 0;

    virtual CMToolType getToolType() const = 0;
    virtual std::string getToolName() const = 0;
    virtual std::string getToolVersion() const = 0;
};

/**
 * @brief IBM Rational DOORS adapter for requirements management
 *
 * Provides integration with DOORS via DXL scripting interface
 * and DOORS Web Access REST API
 */
class DOORSAdapter : public CMToolAdapter {
public:
    DOORSAdapter();
    ~DOORSAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::DOORS; }
    std::string getToolName() const override { return "IBM Rational DOORS"; }
    std::string getToolVersion() const override;

    bool executeDXLScript(const std::string& script);
    std::string generateDXLImportScript(const std::string& module_path) const;
    std::string generateDXLExportScript(const std::string& module_path) const;

    void setAttributeMapping(
        const std::map<std::string, std::string>& mapping);
    void setLinkTypeMapping(
        const std::map<std::string, std::string>& mapping);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief IBM DOORS Next Generation adapter using REST API
 */
class DOORSNextAdapter : public CMToolAdapter {
public:
    DOORSNextAdapter();
    ~DOORSNextAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::DOORS_NEXT; }
    std::string getToolName() const override { return "IBM DOORS Next Generation"; }
    std::string getToolVersion() const override;

    std::vector<OSLCResource> queryOSLCResources(
        const std::string& query_capability,
        const std::string& oslc_where) const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Siemens Polarion ALM adapter
 */
class PolarionAdapter : public CMToolAdapter {
public:
    PolarionAdapter();
    ~PolarionAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::POLARION; }
    std::string getToolName() const override { return "Siemens Polarion ALM"; }
    std::string getToolVersion() const override;

    void setWorkItemType(const std::string& work_item_type);
    void setLiveDocumentPath(const std::string& document_path);
    void setBaselineName(const std::string& baseline_name);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Jama Connect adapter
 */
class JamaConnectAdapter : public CMToolAdapter {
public:
    JamaConnectAdapter();
    ~JamaConnectAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::JAMA_CONNECT; }
    std::string getToolName() const override { return "Jama Connect"; }
    std::string getToolVersion() const override;

    void setItemType(const std::string& item_type);
    void setRelationshipType(const std::string& relationship_type);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief PTC Codebeamer adapter
 */
class CodebeamerAdapter : public CMToolAdapter {
public:
    CodebeamerAdapter();
    ~CodebeamerAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::CODEBEAMER; }
    std::string getToolName() const override { return "PTC Codebeamer"; }
    std::string getToolVersion() const override;

    void setTrackerId(int tracker_id);
    void setBaselineId(int baseline_id);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief ReqIF adapter for standard requirements exchange (ISO 29148)
 *
 * Provides import/export of requirements in ReqIF format for
 * interoperability between different requirements management tools
 */
class ReqIFAdapter : public CMToolAdapter {
public:
    ReqIFAdapter();
    ~ReqIFAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override { return true; }

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::REQIF; }
    std::string getToolName() const override { return "ReqIF (ISO 29148)"; }
    std::string getToolVersion() const override { return "1.2"; }

    ReqIFSpecification parseReqIFFile(const std::string& file_path) const;
    bool writeReqIFFile(
        const ReqIFSpecification& spec,
        const std::string& file_path) const;

    static std::string generateReqIFXML(
        const std::vector<CMRequirement>& requirements,
        const std::vector<CMTraceabilityLink>& links);

    static std::vector<CMRequirement> parseReqIFXML(
        const std::string& xml_content);

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief OSLC (Open Services for Lifecycle Collaboration) adapter
 *
 * Provides standards based integration using OSLC RM (Requirements Management)
 * specification for tool interoperability
 */
class OSLCAdapter : public CMToolAdapter {
public:
    OSLCAdapter();
    ~OSLCAdapter() override;

    bool connect(const CMToolConnectionConfig& config) override;
    bool disconnect() override;
    bool isConnected() const override;

    CMSyncResult importRequirements(const std::string& module_path) override;
    CMSyncResult exportRequirements(
        const std::vector<CMRequirement>& requirements,
        const std::string& module_path) override;

    CMSyncResult syncTraceabilityLinks(
        const std::vector<CMTraceabilityLink>& links) override;

    std::optional<CMRequirement> getRequirement(
        const std::string& req_id) const override;
    std::vector<CMRequirement> queryRequirements(
        const std::map<std::string, std::string>& filters) const override;

    bool updateRequirement(const CMRequirement& requirement) override;
    bool deleteRequirement(const std::string& req_id) override;

    std::string generateCertificationReport() const override;

    CMToolType getToolType() const override { return CMToolType::OSLC; }
    std::string getToolName() const override { return "OSLC RM Provider"; }
    std::string getToolVersion() const override;

    OSLCResource discoverServiceProvider(
        const std::string& catalog_url) const;
    std::vector<OSLCResource> queryRequirementsCollection(
        const std::string& query_url,
        const std::string& oslc_select,
        const std::string& oslc_where) const;

    bool createRequirementResource(
        const std::string& creation_factory,
        const OSLCResource& resource);
    bool updateRequirementResource(
        const std::string& resource_url,
        const OSLCResource& resource);

    std::string getOSLCRMNamespace() const {
        return "http://open-services.net/ns/rm#";
    }

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Factory for creating CM tool adapters
 */
class CMToolAdapterFactory {
public:
    static std::unique_ptr<CMToolAdapter> create(CMToolType tool_type);

    static std::unique_ptr<CMToolAdapter> createFromConfig(
        const std::string& config_file);

    static std::vector<CMToolType> getSupportedTools();

    static std::string getToolName(CMToolType tool_type);
};

/**
 * @brief CM tool synchronization manager
 *
 * Manages bidirectional synchronization between internal requirements
 * and external CM tools for DO-178C compliance
 */
class CMToolSyncManager {
public:
    CMToolSyncManager();
    ~CMToolSyncManager();

    bool initialize(const CMToolConnectionConfig& config);

    void setAdapter(std::unique_ptr<CMToolAdapter> adapter);
    CMToolAdapter* getAdapter() const;

    CMSyncResult synchronize(
        certification::RequirementsTraceabilityMatrix& rtm,
        const std::string& module_path);

    CMSyncResult importToRTM(
        certification::RequirementsTraceabilityMatrix& rtm,
        const std::string& module_path);

    CMSyncResult exportFromRTM(
        const certification::RequirementsTraceabilityMatrix& rtm,
        const std::string& module_path);

    void setConflictResolutionStrategy(
        std::function<CMRequirement(
            const CMRequirement& local,
            const CMRequirement& remote)> resolver);

    void enableAutoSync(
        std::chrono::seconds interval,
        std::function<void(const CMSyncResult&)> callback);
    void disableAutoSync();

    std::string generateSyncReport() const;
    std::string generateAuditTrail() const;

    struct SyncStatistics {
        size_t total_syncs;
        size_t successful_syncs;
        size_t failed_syncs;
        size_t total_requirements_processed;
        size_t total_links_processed;
        std::chrono::system_clock::time_point last_sync_time;
        std::chrono::milliseconds average_sync_duration;
    };

    SyncStatistics getStatistics() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Conversion utilities for CM requirements
 */
class CMRequirementConverter {
public:
    static CMRequirement fromRTMRecord(
        const certification::RequirementRecord& record);

    static certification::RequirementRecord toRTMRecord(
        const CMRequirement& cm_req);

    static CMRequirement fromOSLCResource(const OSLCResource& resource);

    static OSLCResource toOSLCResource(const CMRequirement& cm_req);

    static CMRequirement fromReqIFObject(
        const std::map<std::string, std::string>& attributes);

    static std::map<std::string, std::string> toReqIFAttributes(
        const CMRequirement& cm_req);

    static certification::DesignAssuranceLevel parseDAL(
        const std::string& dal_string);

    static std::string formatDAL(certification::DesignAssuranceLevel dal);

    static certification::RequirementType parseRequirementType(
        const std::string& type_string);

    static std::string formatRequirementType(
        certification::RequirementType type);
};

/**
 * @brief Certification evidence generator for CM tool traceability
 *
 * Generates certification artifacts demonstrating requirements traceability
 * per CR-DEL-01 and CR-SW-05 through CR-SW-08
 */
class CMCertificationEvidenceGenerator {
public:
    CMCertificationEvidenceGenerator();
    ~CMCertificationEvidenceGenerator();

    void setProjectName(const std::string& project_name);
    void setCertificationBasis(const std::string& certification_basis);
    void setToolAdapter(CMToolAdapter* adapter);

    struct CertificationEvidence {
        std::string document_id;
        std::string document_type;
        std::string title;
        std::string content;
        std::chrono::system_clock::time_point generated_date;
        std::string generated_by;
        std::vector<std::string> referenced_requirements;
    };

    CertificationEvidence generateTraceabilityMatrixReport(
        const certification::RequirementsTraceabilityMatrix& rtm) const;

    CertificationEvidence generateBidirectionalTraceReport(
        const certification::RequirementsTraceabilityMatrix& rtm) const;

    CertificationEvidence generateRequirementsCoverageReport(
        const certification::RequirementsTraceabilityMatrix& rtm) const;

    CertificationEvidence generateSyncAuditReport(
        const CMToolSyncManager& sync_manager) const;

    bool exportEvidencePackage(
        const std::vector<CertificationEvidence>& evidence,
        const std::string& output_directory) const;

private:
    class Implementation;
    std::unique_ptr<Implementation> impl_;
};

} // namespace cm
} // namespace ap

#endif // CM_TOOL_ADAPTERS_H
