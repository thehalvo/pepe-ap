#ifndef IVV_TRACKING_SYSTEM_H
#define IVV_TRACKING_SYSTEM_H

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <chrono>
#include <functional>
#include <set>
#include "ap_types.h"
#include "certification.h"

/**
 * @file ivv_tracking_system.h
 * @brief Independent Verification and Validation (IV&V) Tracking System
 *
 * This module provides a framework for tracking independent V&V activities
 * and verifying independence of test personnel per DO-178C Section 6.
 * It ensures proper separation between development and verification roles
 * to maintain objectivity required for safety critical software.
 *
 * Key Features:
 * - Personnel role tracking and independence verification
 * - V&V activity registration and tracking by lifecycle phase
 * - Independence conflict detection between authors and reviewers
 * - Qualification tracking for V&V personnel
 * - Certification evidence generation for IV&V compliance
 * - Audit trail for all V&V activities
 * - Requirements traceability for V&V activities
 *
 * DO-178C Compliance:
 * - Section 6.1: Software Verification Process
 * - Section 6.2: Software Verification Independence
 * - Table A-3 through A-7: Verification Objectives
 * - Section 12.3: Qualification of Tools
 *
 * Requirements Addressed:
 * - [CR-SW-03]: Verification artifacts shall trace back to requirements
 * - [CR-SW-08]: Test cases shall be traceable to software requirements
 * - [VR-FCC-02]: Structural coverage analysis per DO-178C DAL A/B
 * - [VR-FCC-05]: Requirements traceability through test cases
 */

namespace ap {
namespace certification {

/**
 * @brief Personnel roles in the software development lifecycle
 */
enum class PersonnelRole {
    SOFTWARE_DEVELOPER,         // Writes source code
    SOFTWARE_ARCHITECT,         // Designs software architecture
    REQUIREMENTS_AUTHOR,        // Authors software requirements
    TEST_DEVELOPER,            // Develops test cases
    TEST_EXECUTOR,             // Executes tests
    CODE_REVIEWER,             // Reviews source code
    REQUIREMENTS_REVIEWER,     // Reviews requirements
    DESIGN_REVIEWER,           // Reviews design documents
    VERIFICATION_ENGINEER,     // Performs verification activities
    VALIDATION_ENGINEER,       // Performs validation activities
    QUALITY_ASSURANCE,         // QA oversight
    CONFIGURATION_MANAGER,     // Configuration management
    CERTIFICATION_LIAISON,     // DER or certification authority interface
    PROJECT_MANAGER,           // Project management
    SAFETY_ENGINEER            // Safety analysis
};

/**
 * @brief V&V activity types per DO-178C
 */
enum class VVActivityType {
    // Requirements Review Activities
    REQUIREMENTS_REVIEW,           // Review of high level requirements
    LLR_REVIEW,                    // Review of low level requirements
    TRACEABILITY_ANALYSIS,         // Requirements traceability review

    // Design Review Activities
    ARCHITECTURE_REVIEW,           // Software architecture review
    DESIGN_REVIEW,                 // Detailed design review
    INTERFACE_REVIEW,              // Interface definition review

    // Code Review Activities
    CODE_REVIEW,                   // Source code inspection
    CODE_WALKTHROUGH,              // Code walkthrough session
    STATIC_ANALYSIS,               // Automated static analysis

    // Test Activities
    REQUIREMENTS_BASED_TEST,       // Test derived from requirements
    ROBUSTNESS_TEST,               // Boundary and abnormal condition testing
    COMPATIBILITY_TEST,            // Hardware/software integration testing
    STRUCTURAL_COVERAGE_TEST,      // Coverage analysis testing

    // Analysis Activities
    COVERAGE_ANALYSIS,             // Structural coverage analysis
    TIMING_ANALYSIS,               // WCET and timing verification
    MEMORY_ANALYSIS,               // Stack and memory usage analysis
    DATA_COUPLING_ANALYSIS,        // Data and control coupling analysis

    // Configuration Management Activities
    BASELINE_AUDIT,                // Configuration baseline audit
    TRACEABILITY_VERIFICATION,     // Full traceability verification

    // Formal Methods (if applicable)
    FORMAL_PROOF,                  // Formal methods verification
    MODEL_CHECKING                 // Model checking verification
};

/**
 * @brief V&V lifecycle phases per DO-178C
 */
enum class VVPhase {
    PLANNING,                 // Software planning phase
    REQUIREMENTS,             // Requirements development phase
    DESIGN,                   // Software design phase
    CODING,                   // Coding and unit testing phase
    INTEGRATION,              // Software integration phase
    VERIFICATION,             // Software verification phase
    CONFIGURATION_MANAGEMENT, // Configuration management activities
    CERTIFICATION             // Certification activities
};

/**
 * @brief Independence levels per DO-178C Section 6.2
 */
enum class IndependenceLevel {
    NONE,                     // No independence required (DAL D/E)
    SEPARATION,               // Separation of roles (DAL C)
    INDEPENDENCE,             // Independent personnel (DAL B)
    FULL_INDEPENDENCE         // Full independence with oversight (DAL A)
};

/**
 * @brief V&V activity status
 */
enum class VVActivityStatus {
    PLANNED,                  // Activity is planned
    IN_PROGRESS,              // Activity is in progress
    COMPLETED,                // Activity completed
    REVIEWED,                 // Activity has been reviewed
    APPROVED,                 // Activity approved
    REJECTED,                 // Activity rejected, needs rework
    DEFERRED,                 // Activity deferred
    NOT_APPLICABLE            // Activity not applicable
};

/**
 * @brief Personnel qualification record
 */
struct PersonnelQualification {
    std::string personnel_id;
    std::string name;
    std::string organization;
    std::string employee_id;

    // Roles this person is qualified for
    std::vector<PersonnelRole> qualified_roles;

    // Training and certifications
    std::vector<std::string> training_records;
    std::vector<std::string> certifications;
    std::chrono::system_clock::time_point qualification_date;
    std::chrono::system_clock::time_point expiration_date;

    // Experience
    int years_experience;
    std::vector<std::string> relevant_projects;

    // Tool qualifications
    std::vector<std::string> qualified_tools;

    // Independence restrictions
    // Lists personnel IDs this person cannot independently verify
    std::set<std::string> independence_restrictions;
};

/**
 * @brief V&V activity record
 */
struct VVActivityRecord {
    std::string activity_id;
    VVActivityType activity_type;
    VVPhase phase;
    VVActivityStatus status;
    IndependenceLevel required_independence;

    std::string title;
    std::string description;
    std::string artifact_reference;    // Document or code being verified

    // Personnel involvement
    std::string author_id;             // Who created the artifact
    std::string verifier_id;           // Who is verifying
    std::vector<std::string> reviewer_ids;
    std::string approver_id;

    // Traceability
    std::vector<std::string> requirement_ids;
    std::vector<std::string> related_activities;
    std::vector<std::string> input_artifacts;
    std::vector<std::string> output_artifacts;

    // Timing
    std::chrono::system_clock::time_point planned_date;
    std::chrono::system_clock::time_point start_date;
    std::chrono::system_clock::time_point completion_date;
    std::chrono::system_clock::time_point approval_date;

    // Results
    bool passed;
    std::string findings_summary;
    std::vector<std::string> problem_reports;
    std::string evidence_reference;

    // DAL level for this activity
    DAL dal_level;
};

/**
 * @brief Independence conflict record
 */
struct IndependenceConflict {
    std::string conflict_id;
    std::string activity_id;
    std::string personnel_id;

    std::string conflict_type;         // e.g., "author_reviewer_same", "organizational"
    std::string conflict_description;
    IndependenceLevel required_level;
    IndependenceLevel actual_level;

    std::chrono::system_clock::time_point detected_date;
    bool resolved;
    std::string resolution_action;
    std::chrono::system_clock::time_point resolution_date;
};

/**
 * @brief V&V metrics for a component or project
 */
struct VVMetrics {
    std::string component_name;
    DAL dal_level;

    // Activity counts by status
    int total_activities;
    int completed_activities;
    int approved_activities;
    int rejected_activities;
    int in_progress_activities;

    // Activity counts by type
    std::map<VVActivityType, int> activities_by_type;
    std::map<VVPhase, int> activities_by_phase;

    // Independence metrics
    int independence_conflicts_detected;
    int independence_conflicts_resolved;
    double independence_compliance_rate;

    // Requirements coverage
    int total_requirements;
    int requirements_verified;
    double requirements_coverage_rate;

    // Timing
    std::chrono::system_clock::time_point metrics_timestamp;
};

/**
 * @brief Configuration for independence requirements by DAL
 */
struct IndependenceConfiguration {
    DAL dal_level;

    // Which activities require independence
    std::map<VVActivityType, IndependenceLevel> activity_independence;

    // Organizational independence requirements
    bool require_different_team;
    bool require_different_organization;
    bool require_oversight;

    // Role restrictions
    // Maps role to list of roles that cannot be performed by same person
    std::map<PersonnelRole, std::vector<PersonnelRole>> role_restrictions;
};

/**
 * @brief IV&V Tracking System
 *
 * Central system for tracking all independent V&V activities,
 * verifying personnel independence, and generating certification evidence.
 */
class IVVTrackingSystem {
public:
    IVVTrackingSystem();
    ~IVVTrackingSystem();

    /**
     * @brief Initialize the IV&V tracking system
     * @param project_name Project identifier
     * @param dal_level Default DAL level for the project
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name, DAL dal_level);

    // Personnel Management

    /**
     * @brief Register personnel for V&V activities
     * @param personnel Personnel qualification record
     * @return Status code
     */
    StatusCode registerPersonnel(const PersonnelQualification& personnel);

    /**
     * @brief Update personnel qualifications
     * @param personnel_id Personnel identifier
     * @param personnel Updated qualification record
     * @return Status code
     */
    StatusCode updatePersonnel(const std::string& personnel_id,
                               const PersonnelQualification& personnel);

    /**
     * @brief Get personnel record
     * @param personnel_id Personnel identifier
     * @return Personnel qualification record
     */
    PersonnelQualification getPersonnel(const std::string& personnel_id) const;

    /**
     * @brief Get all registered personnel
     * @return List of personnel records
     */
    std::vector<PersonnelQualification> getAllPersonnel() const;

    /**
     * @brief Check if personnel is qualified for a role
     * @param personnel_id Personnel identifier
     * @param role Role to check
     * @return true if qualified
     */
    bool isQualifiedForRole(const std::string& personnel_id, PersonnelRole role) const;

    /**
     * @brief Add independence restriction between personnel
     * @param personnel_id Personnel who cannot verify
     * @param restricted_personnel_id Personnel whose work cannot be verified
     * @param reason Reason for restriction
     * @return Status code
     */
    StatusCode addIndependenceRestriction(const std::string& personnel_id,
                                          const std::string& restricted_personnel_id,
                                          const std::string& reason);

    // V&V Activity Management

    /**
     * @brief Register a new V&V activity
     * @param activity V&V activity record
     * @return Activity ID
     */
    std::string registerActivity(const VVActivityRecord& activity);

    /**
     * @brief Update V&V activity status
     * @param activity_id Activity identifier
     * @param status New status
     * @param notes Status update notes
     * @return Status code
     */
    StatusCode updateActivityStatus(const std::string& activity_id,
                                    VVActivityStatus status,
                                    const std::string& notes);

    /**
     * @brief Assign verifier to activity
     * @param activity_id Activity identifier
     * @param verifier_id Verifier personnel ID
     * @return Status code (will fail if independence violated)
     */
    StatusCode assignVerifier(const std::string& activity_id,
                              const std::string& verifier_id);

    /**
     * @brief Record activity completion
     * @param activity_id Activity identifier
     * @param passed Whether verification passed
     * @param findings Summary of findings
     * @param evidence_reference Reference to evidence artifacts
     * @return Status code
     */
    StatusCode recordActivityCompletion(const std::string& activity_id,
                                        bool passed,
                                        const std::string& findings,
                                        const std::string& evidence_reference);

    /**
     * @brief Get V&V activity record
     * @param activity_id Activity identifier
     * @return Activity record
     */
    VVActivityRecord getActivity(const std::string& activity_id) const;

    /**
     * @brief Get activities by phase
     * @param phase V&V phase
     * @return List of activities in that phase
     */
    std::vector<VVActivityRecord> getActivitiesByPhase(VVPhase phase) const;

    /**
     * @brief Get activities by type
     * @param type Activity type
     * @return List of activities of that type
     */
    std::vector<VVActivityRecord> getActivitiesByType(VVActivityType type) const;

    /**
     * @brief Get activities for a requirement
     * @param requirement_id Requirement identifier
     * @return List of activities verifying that requirement
     */
    std::vector<VVActivityRecord> getActivitiesForRequirement(
        const std::string& requirement_id) const;

    // Independence Verification

    /**
     * @brief Verify independence for an activity
     * @param activity_id Activity identifier
     * @return true if independence requirements are met
     */
    bool verifyIndependence(const std::string& activity_id) const;

    /**
     * @brief Check if assignment would violate independence
     * @param activity_id Activity identifier
     * @param verifier_id Proposed verifier
     * @return List of conflicts (empty if no conflicts)
     */
    std::vector<IndependenceConflict> checkIndependenceConflicts(
        const std::string& activity_id,
        const std::string& verifier_id) const;

    /**
     * @brief Get all independence conflicts
     * @return List of all detected conflicts
     */
    std::vector<IndependenceConflict> getAllConflicts() const;

    /**
     * @brief Get unresolved independence conflicts
     * @return List of unresolved conflicts
     */
    std::vector<IndependenceConflict> getUnresolvedConflicts() const;

    /**
     * @brief Resolve an independence conflict
     * @param conflict_id Conflict identifier
     * @param resolution_action Action taken to resolve
     * @return Status code
     */
    StatusCode resolveConflict(const std::string& conflict_id,
                               const std::string& resolution_action);

    // Configuration

    /**
     * @brief Set independence configuration for DAL level
     * @param config Independence configuration
     * @return Status code
     */
    StatusCode setIndependenceConfiguration(const IndependenceConfiguration& config);

    /**
     * @brief Get independence configuration for DAL level
     * @param dal DAL level
     * @return Independence configuration
     */
    IndependenceConfiguration getIndependenceConfiguration(DAL dal) const;

    /**
     * @brief Get required independence level for activity type
     * @param activity_type Activity type
     * @param dal DAL level
     * @return Required independence level
     */
    IndependenceLevel getRequiredIndependence(VVActivityType activity_type,
                                               DAL dal) const;

    // Metrics and Reporting

    /**
     * @brief Calculate V&V metrics
     * @param component_name Component to calculate metrics for (empty for all)
     * @return V&V metrics
     */
    VVMetrics calculateMetrics(const std::string& component_name = "") const;

    /**
     * @brief Generate IV&V status report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateStatusReport(const std::string& output_file) const;

    /**
     * @brief Generate independence verification report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateIndependenceReport(const std::string& output_file) const;

    /**
     * @brief Generate personnel qualifications report
     * @param output_file Output file path
     * @return true if successful
     */
    bool generatePersonnelReport(const std::string& output_file) const;

    /**
     * @brief Generate V&V activity matrix
     * @param output_file Output file path
     * @return true if successful
     */
    bool generateActivityMatrix(const std::string& output_file) const;

    /**
     * @brief Generate certification evidence package
     * @param output_dir Output directory
     * @return List of generated files
     */
    std::vector<std::string> generateCertificationEvidence(
        const std::string& output_dir) const;

    // Audit Trail

    /**
     * @brief Get audit trail for activity
     * @param activity_id Activity identifier
     * @return List of audit entries
     */
    std::vector<std::tuple<std::chrono::system_clock::time_point,
                           std::string, std::string, std::string>>
        getActivityAuditTrail(const std::string& activity_id) const;

    /**
     * @brief Export full audit trail
     * @param output_file Output file path
     * @return true if successful
     */
    bool exportAuditTrail(const std::string& output_file) const;

    // Integration

    /**
     * @brief Link to certification evidence database
     * @param db Certification evidence database
     * @return Status code
     */
    StatusCode linkEvidenceDatabase(
        std::shared_ptr<CertificationEvidenceDatabase> db);

    /**
     * @brief Sync activities to evidence database
     * @return Number of activities synced
     */
    int syncToEvidenceDatabase();

private:
    std::string project_name_;
    DAL default_dal_;
    bool initialized_;

    // Personnel data
    std::map<std::string, PersonnelQualification> personnel_;

    // Activity data
    std::map<std::string, VVActivityRecord> activities_;

    // Conflict tracking
    std::map<std::string, IndependenceConflict> conflicts_;

    // Independence configuration by DAL
    std::map<DAL, IndependenceConfiguration> independence_config_;

    // Audit trail
    std::vector<std::tuple<std::chrono::system_clock::time_point,
                           std::string, std::string, std::string>> audit_trail_;

    // Evidence database integration
    std::shared_ptr<CertificationEvidenceDatabase> evidence_db_;

    // ID generation
    int next_activity_id_;
    int next_conflict_id_;

    // Helper methods
    std::string generateActivityId();
    std::string generateConflictId();
    void initializeDefaultConfigurations();
    void recordAuditEntry(const std::string& activity_id,
                          const std::string& action,
                          const std::string& details);

    // Independence checking helpers
    bool checkRoleIndependence(const std::string& author_id,
                               const std::string& verifier_id,
                               VVActivityType activity_type,
                               DAL dal) const;
    bool checkOrganizationalIndependence(const std::string& author_id,
                                         const std::string& verifier_id,
                                         DAL dal) const;
    bool hasDirectRestriction(const std::string& personnel_id,
                              const std::string& restricted_id) const;

    // Reporting helpers
    std::string formatActivityType(VVActivityType type) const;
    std::string formatPhase(VVPhase phase) const;
    std::string formatStatus(VVActivityStatus status) const;
    std::string formatIndependenceLevel(IndependenceLevel level) const;
    std::string formatRole(PersonnelRole role) const;
    std::string formatDAL(DAL dal) const;

    // JSON generation for reports
    std::string generateStatusReportJson() const;
    std::string generateIndependenceReportJson() const;
    std::string generatePersonnelReportJson() const;
};

/**
 * @brief Factory for creating independence configurations
 */
class IndependenceConfigurationFactory {
public:
    /**
     * @brief Create default DAL A independence configuration
     * @return Independence configuration
     */
    static IndependenceConfiguration createDALA();

    /**
     * @brief Create default DAL B independence configuration
     * @return Independence configuration
     */
    static IndependenceConfiguration createDALB();

    /**
     * @brief Create default DAL C independence configuration
     * @return Independence configuration
     */
    static IndependenceConfiguration createDALC();

    /**
     * @brief Create default DAL D independence configuration
     * @return Independence configuration
     */
    static IndependenceConfiguration createDALD();
};

/**
 * @brief V&V activity builder for convenient activity creation
 */
class VVActivityBuilder {
public:
    VVActivityBuilder();

    VVActivityBuilder& setType(VVActivityType type);
    VVActivityBuilder& setPhase(VVPhase phase);
    VVActivityBuilder& setTitle(const std::string& title);
    VVActivityBuilder& setDescription(const std::string& description);
    VVActivityBuilder& setArtifact(const std::string& artifact_reference);
    VVActivityBuilder& setAuthor(const std::string& author_id);
    VVActivityBuilder& setDAL(DAL dal);
    VVActivityBuilder& addRequirement(const std::string& requirement_id);
    VVActivityBuilder& addRequirements(const std::vector<std::string>& requirement_ids);
    VVActivityBuilder& setPlannedDate(std::chrono::system_clock::time_point date);

    VVActivityRecord build() const;

private:
    VVActivityRecord activity_;
};

/**
 * @brief Independence verifier for checking activity assignments
 */
class IndependenceVerifier {
public:
    /**
     * @brief Constructor
     * @param tracking_system IV&V tracking system reference
     */
    explicit IndependenceVerifier(const IVVTrackingSystem& tracking_system);

    /**
     * @brief Verify that proposed assignment meets independence requirements
     * @param activity Activity record
     * @param verifier_id Proposed verifier
     * @return List of violations (empty if compliant)
     */
    std::vector<std::string> verifyAssignment(
        const VVActivityRecord& activity,
        const std::string& verifier_id) const;

    /**
     * @brief Suggest suitable verifiers for an activity
     * @param activity Activity record
     * @return List of qualified and independent personnel IDs
     */
    std::vector<std::string> suggestVerifiers(
        const VVActivityRecord& activity) const;

    /**
     * @brief Check if all activities in a phase have proper independence
     * @param phase V&V phase
     * @return Map of activity ID to list of violations
     */
    std::map<std::string, std::vector<std::string>> verifyPhaseIndependence(
        VVPhase phase) const;

private:
    const IVVTrackingSystem& tracking_system_;
};

} // namespace certification
} // namespace ap

#endif // IVV_TRACKING_SYSTEM_H
