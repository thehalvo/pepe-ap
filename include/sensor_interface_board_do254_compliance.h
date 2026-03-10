#ifndef SENSOR_INTERFACE_BOARD_DO254_COMPLIANCE_H
#define SENSOR_INTERFACE_BOARD_DO254_COMPLIANCE_H

/**
 * @file sensor_interface_board_do254_compliance.h
 * @brief DO-254 Hardware Compliance Framework for Sensor Interface Boards
 *
 * This component implements DO-254 hardware compliance tracking and validation
 * for sensor interface boards per requirements SR-SIF-02 and SR-SIF-03:
 *
 * - SR-SIF-02: Software performing advanced corrections affecting safety shall
 *              meet DO-178C DAL A for functions with direct effect on safety.
 *
 * - SR-SIF-03: Hardware boards interfacing with sensors shall align with DO-254
 *              guidelines for Level A or Level B hardware if custom designed.
 *
 * The framework provides:
 * - Hardware requirements traceability to system requirements (CR-HW-02)
 * - Hardware design verification against requirements (CR-HW-03)
 * - Configuration management artifacts for certification
 * - Verification results documentation
 * - DO-254 compliance evidence generation
 * - FPGA/ASIC synthesis tracking integration (see fpga_synthesis_compliance_tracker.h)
 *
 * Reference Standards:
 * - DO-254 Design Assurance Guidance for Airborne Electronic Hardware
 * - DO-178C Software Considerations in Airborne Systems
 * - ARP4754A Guidelines for Development of Civil Aircraft and Systems
 * - ARP4761 Guidelines and Methods for Conducting Safety Assessment Process
 */

#include "hardware_compliance_tracker.h"
#include "hal/hardware_board_compliance_verification.h"
#include "certification.h"
#include "ap_types.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <chrono>
#include <mutex>
#include <functional>
#include <optional>

namespace ap {
namespace hardware {

/**
 * @brief DO-254 hardware lifecycle phase
 */
enum class DO254LifecyclePhase {
    PLANNING,               ///< Hardware planning phase
    REQUIREMENTS_CAPTURE,   ///< Requirements capture and validation
    CONCEPTUAL_DESIGN,      ///< Conceptual design phase
    DETAILED_DESIGN,        ///< Detailed design phase
    IMPLEMENTATION,         ///< Implementation phase (PCB, FPGA/ASIC synthesis tracked via FPGASynthesisComplianceTracker)
    VERIFICATION,           ///< Verification and testing phase
    PRODUCTION,             ///< Production transition phase
    OPERATION               ///< Operational phase
};

/**
 * @brief DO-254 process category
 */
enum class DO254ProcessCategory {
    HARDWARE_PLANNING,              ///< PHAC (Plan for Hardware Aspects of Certification)
    HARDWARE_REQUIREMENTS,          ///< Hardware requirements capture
    HARDWARE_DESIGN,                ///< Hardware design process
    HARDWARE_VERIFICATION,          ///< Verification process
    CONFIGURATION_MANAGEMENT,       ///< Configuration management
    PROCESS_ASSURANCE,              ///< Process assurance
    CERTIFICATION_LIAISON           ///< Certification authority liaison
};

/**
 * @brief DO-254 verification method
 */
enum class DO254VerificationMethod {
    ANALYSIS,               ///< Analysis/calculation
    SIMULATION,             ///< Simulation/modeling
    TEST,                   ///< Physical testing
    INSPECTION,             ///< Visual/physical inspection
    REVIEW,                 ///< Design review
    FORMAL_VERIFICATION     ///< Formal methods verification
};

/**
 * @brief Sensor interface board type classification
 */
enum class SensorInterfaceBoardType {
    AIR_DATA_INTERFACE,             ///< Pitot-static and air data sensors
    INERTIAL_INTERFACE,             ///< IMU and AHRS interfaces
    AOA_INTERFACE,                  ///< Angle of attack sensor interface
    GPS_GNSS_INTERFACE,             ///< GPS/GNSS receiver interface
    RADIO_ALTIMETER_INTERFACE,      ///< Radio altimeter interface
    WEATHER_RADAR_INTERFACE,        ///< Weather radar interface
    MULTI_SENSOR_INTERFACE,         ///< Combined multi-sensor interface
    ANALOG_SIGNAL_CONDITIONING,     ///< Analog signal conditioning board
    DIGITAL_INTERFACE_CONTROLLER,   ///< Digital interface controller
    ARINC_429_INTERFACE,            ///< ARINC 429 specific interface
    CAN_INTERFACE,                  ///< CAN bus interface board
    CUSTOM_INTERFACE                ///< Custom sensor interface
};

/**
 * @brief Hardware requirement for DO-254 traceability
 */
struct HardwareRequirement {
    std::string requirement_id;                 ///< Unique requirement ID (e.g., "HW-SIB-001")
    std::string title;                          ///< Short requirement title
    std::string description;                    ///< Full requirement description
    std::string parent_system_requirement_id;   ///< Parent system requirement (SR-SIF-xx)
    HardwareDAL dal_level;                      ///< Required DAL level
    std::string verification_method;            ///< Required verification method
    std::string acceptance_criteria;            ///< Pass/fail criteria
    std::string rationale;                      ///< Requirement rationale
    bool is_derived;                            ///< True if derived requirement
    std::chrono::system_clock::time_point created_date;
    std::string created_by;
    bool is_verified;                           ///< Verification status
    std::string verification_evidence_id;       ///< Link to verification evidence
};

/**
 * @brief Hardware design artifact for DO-254 compliance
 */
struct HardwareDesignArtifact {
    std::string artifact_id;
    std::string artifact_type;          ///< "schematic", "layout", "hdl", "simulation", etc.
    std::string file_path;
    std::string version;
    std::string description;
    std::vector<std::string> implements_requirements; ///< Requirements this artifact implements
    std::chrono::system_clock::time_point created_date;
    std::chrono::system_clock::time_point last_modified;
    std::string reviewed_by;
    bool review_passed;
    std::string review_findings;
};

/**
 * @brief Hardware verification result for DO-254 evidence
 */
struct HardwareVerificationResult {
    std::string result_id;
    std::string requirement_id;                 ///< Requirement being verified
    DO254VerificationMethod method;             ///< Verification method used
    std::string test_procedure_id;              ///< Test procedure reference
    std::chrono::system_clock::time_point execution_date;
    std::string executed_by;
    bool passed;
    std::string pass_fail_criteria;
    std::string actual_result;
    std::string deviation_analysis;             ///< Analysis if result deviates
    std::vector<std::string> evidence_files;    ///< Supporting evidence file paths
    std::string configuration_id;               ///< Hardware configuration tested
    std::string environmental_conditions;       ///< Test environment (temp, altitude, etc.)
};

/**
 * @brief Configuration management record for DO-254
 */
struct ConfigurationManagementRecord {
    std::string baseline_id;
    std::string baseline_type;          ///< "design", "verification", "production"
    std::chrono::system_clock::time_point establishment_date;
    std::vector<std::string> included_items;
    std::string approved_by;
    std::string change_authority;
    std::vector<std::string> change_history_ids;
};

/**
 * @brief Sensor interface board compliance record
 */
struct SensorInterfaceBoardRecord {
    // Identification
    std::string board_id;
    std::string board_name;
    SensorInterfaceBoardType board_type;
    std::string part_number;
    std::string serial_number;
    std::string hardware_revision;
    std::string manufacturer;

    // DO-254 Classification
    HardwareDAL assigned_dal;
    std::string dal_justification;
    std::string failure_condition_category;     ///< "catastrophic", "hazardous", "major", etc.

    // Compliance Status
    HardwareComplianceStatus compliance_status;
    DO254LifecyclePhase current_phase;
    double compliance_percentage;               ///< 0-100% complete

    // Requirements and Design
    std::vector<std::string> requirement_ids;
    std::vector<std::string> design_artifact_ids;
    std::vector<std::string> verification_result_ids;

    // Configuration Management
    std::string current_baseline_id;
    std::chrono::system_clock::time_point last_verification_date;
    std::chrono::system_clock::time_point certification_target_date;

    // Connected Sensors
    std::vector<std::string> connected_sensor_ids;
    std::vector<std::string> connected_software_components;

    // Environmental Qualification
    bool do160g_qualified;
    std::string do160g_categories;              ///< Temperature, altitude, vibration categories

    // FPGA/ASIC Synthesis Tracking (for programmable logic boards)
    bool contains_fpga;                         ///< Board contains FPGA/CPLD
    bool contains_asic;                         ///< Board contains custom ASIC
    std::string fpga_part_number;               ///< FPGA device part number
    std::string asic_part_number;               ///< ASIC device part number
    std::string synthesis_project_id;           ///< Link to FPGA synthesis project
    std::string hdl_baseline_id;                ///< HDL design baseline identifier
    std::string bitstream_version;              ///< Current bitstream/configuration version
    std::string bitstream_checksum;             ///< Bitstream integrity checksum
    bool synthesis_timing_closed;               ///< Timing closure achieved
    bool synthesis_reviewed;                    ///< Synthesis results reviewed and approved
    std::chrono::system_clock::time_point last_synthesis_date;
};

/**
 * @brief DO-254 compliance summary for reporting
 */
struct DO254ComplianceSummary {
    // Overall statistics
    size_t total_boards;
    size_t dal_a_boards;
    size_t dal_b_boards;
    size_t compliant_boards;
    size_t partially_compliant_boards;
    size_t non_compliant_boards;

    // Requirements coverage
    size_t total_requirements;
    size_t verified_requirements;
    size_t pending_verification;
    double requirements_coverage_percent;

    // Verification status
    size_t total_verification_activities;
    size_t passed_verifications;
    size_t failed_verifications;
    size_t pending_verifications;

    // Issues
    std::vector<std::string> blocking_issues;
    std::vector<std::string> warnings;
    std::vector<std::string> recommendations;

    // Certification readiness
    bool certification_ready;
    std::string certification_status;
    std::vector<std::string> remaining_activities;
};

/**
 * @brief DO-254 Hardware Compliance Manager for Sensor Interface Boards
 *
 * This class manages DO-254 compliance for all sensor interface hardware boards
 * in the autopilot system. It tracks requirements, design artifacts, verification
 * results, and configuration management artifacts required for certification.
 *
 * Implements requirements:
 * - SR-SIF-03: Hardware boards interfacing with sensors shall align with DO-254
 *              guidelines for Level A or Level B hardware
 * - CR-HW-01: Custom hardware boards interfacing with safety-critical sensors
 *             shall align with DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance with
 *             all hardware requirements
 */
class SensorInterfaceBoardDO254Compliance {
public:
    SensorInterfaceBoardDO254Compliance();
    ~SensorInterfaceBoardDO254Compliance();

    /**
     * @brief Initialize the compliance manager
     * @param tracker Hardware compliance tracker for integration
     * @return Status code
     */
    StatusCode initialize(std::shared_ptr<HardwareComplianceTracker> tracker);

    /**
     * @brief Shutdown the compliance manager
     * @return Status code
     */
    StatusCode shutdown();

    // =========================================================================
    // Board Registration and Management
    // =========================================================================

    /**
     * @brief Register a sensor interface board
     * @param record Board compliance record
     * @return Status code
     */
    StatusCode registerBoard(const SensorInterfaceBoardRecord& record);

    /**
     * @brief Unregister a board
     * @param board_id Board identifier
     * @return Status code
     */
    StatusCode unregisterBoard(const std::string& board_id);

    /**
     * @brief Get board record
     * @param board_id Board identifier
     * @return Board record if found
     */
    std::optional<SensorInterfaceBoardRecord> getBoardRecord(
        const std::string& board_id) const;

    /**
     * @brief Get all registered boards
     * @return Vector of all board records
     */
    std::vector<SensorInterfaceBoardRecord> getAllBoards() const;

    /**
     * @brief Get boards by DAL level
     * @param dal DAL level to filter
     * @return Vector of matching board records
     */
    std::vector<SensorInterfaceBoardRecord> getBoardsByDAL(HardwareDAL dal) const;

    /**
     * @brief Get boards by type
     * @param type Board type to filter
     * @return Vector of matching board records
     */
    std::vector<SensorInterfaceBoardRecord> getBoardsByType(
        SensorInterfaceBoardType type) const;

    /**
     * @brief Update board lifecycle phase
     * @param board_id Board identifier
     * @param phase New lifecycle phase
     * @return Status code
     */
    StatusCode updateBoardPhase(const std::string& board_id,
                                DO254LifecyclePhase phase);

    // =========================================================================
    // Requirements Management (CR-HW-02)
    // =========================================================================

    /**
     * @brief Add hardware requirement
     * @param requirement Hardware requirement record
     * @return Status code
     */
    StatusCode addRequirement(const HardwareRequirement& requirement);

    /**
     * @brief Get requirement by ID
     * @param requirement_id Requirement identifier
     * @return Requirement if found
     */
    std::optional<HardwareRequirement> getRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Get requirements for a board
     * @param board_id Board identifier
     * @return Vector of requirements
     */
    std::vector<HardwareRequirement> getBoardRequirements(
        const std::string& board_id) const;

    /**
     * @brief Get requirements traced from system requirement
     * @param system_requirement_id System requirement ID (e.g., "SR-SIF-03")
     * @return Vector of derived hardware requirements
     */
    std::vector<HardwareRequirement> getRequirementsByParent(
        const std::string& system_requirement_id) const;

    /**
     * @brief Link requirement to board
     * @param board_id Board identifier
     * @param requirement_id Requirement identifier
     * @return Status code
     */
    StatusCode linkRequirementToBoard(const std::string& board_id,
                                      const std::string& requirement_id);

    // =========================================================================
    // Design Artifact Management
    // =========================================================================

    /**
     * @brief Add design artifact
     * @param artifact Design artifact record
     * @return Status code
     */
    StatusCode addDesignArtifact(const HardwareDesignArtifact& artifact);

    /**
     * @brief Get design artifact
     * @param artifact_id Artifact identifier
     * @return Artifact if found
     */
    std::optional<HardwareDesignArtifact> getDesignArtifact(
        const std::string& artifact_id) const;

    /**
     * @brief Get design artifacts for requirement
     * @param requirement_id Requirement identifier
     * @return Vector of implementing artifacts
     */
    std::vector<HardwareDesignArtifact> getArtifactsForRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Link artifact to board
     * @param board_id Board identifier
     * @param artifact_id Artifact identifier
     * @return Status code
     */
    StatusCode linkArtifactToBoard(const std::string& board_id,
                                   const std::string& artifact_id);

    // =========================================================================
    // Verification Management (CR-HW-03)
    // =========================================================================

    /**
     * @brief Add verification result
     * @param result Verification result record
     * @return Status code
     */
    StatusCode addVerificationResult(const HardwareVerificationResult& result);

    /**
     * @brief Get verification result
     * @param result_id Result identifier
     * @return Result if found
     */
    std::optional<HardwareVerificationResult> getVerificationResult(
        const std::string& result_id) const;

    /**
     * @brief Get verification results for requirement
     * @param requirement_id Requirement identifier
     * @return Vector of verification results
     */
    std::vector<HardwareVerificationResult> getVerificationResultsForRequirement(
        const std::string& requirement_id) const;

    /**
     * @brief Get verification results for board
     * @param board_id Board identifier
     * @return Vector of verification results
     */
    std::vector<HardwareVerificationResult> getVerificationResultsForBoard(
        const std::string& board_id) const;

    /**
     * @brief Update requirement verification status
     * @param requirement_id Requirement identifier
     * @param is_verified Verification status
     * @param evidence_id Evidence reference
     * @return Status code
     */
    StatusCode updateRequirementVerificationStatus(
        const std::string& requirement_id,
        bool is_verified,
        const std::string& evidence_id);

    // =========================================================================
    // Configuration Management
    // =========================================================================

    /**
     * @brief Establish configuration baseline
     * @param record Configuration management record
     * @return Status code
     */
    StatusCode establishBaseline(const ConfigurationManagementRecord& record);

    /**
     * @brief Get current baseline for board
     * @param board_id Board identifier
     * @return Baseline record if found
     */
    std::optional<ConfigurationManagementRecord> getCurrentBaseline(
        const std::string& board_id) const;

    /**
     * @brief Record configuration change
     * @param board_id Board identifier
     * @param change_description Change description
     * @param change_rationale Rationale for change
     * @return Change ID
     */
    std::string recordConfigurationChange(const std::string& board_id,
                                          const std::string& change_description,
                                          const std::string& change_rationale);

    // =========================================================================
    // Compliance Assessment
    // =========================================================================

    /**
     * @brief Assess board compliance status
     * @param board_id Board identifier
     * @return Updated compliance status
     */
    HardwareComplianceStatus assessBoardCompliance(const std::string& board_id);

    /**
     * @brief Check if board meets DAL requirements
     * @param board_id Board identifier
     * @param required_dal Required DAL level
     * @return true if board meets requirements
     */
    bool checkDALCompliance(const std::string& board_id, HardwareDAL required_dal) const;

    /**
     * @brief Validate requirements traceability (CR-HW-02)
     * @param board_id Board identifier
     * @return Vector of traceability issues
     */
    std::vector<std::string> validateRequirementsTraceability(
        const std::string& board_id) const;

    /**
     * @brief Validate design verification (CR-HW-03)
     * @param board_id Board identifier
     * @return Vector of verification gaps
     */
    std::vector<std::string> validateDesignVerification(
        const std::string& board_id) const;

    /**
     * @brief Get compliance summary
     * @return Overall compliance summary
     */
    DO254ComplianceSummary getComplianceSummary() const;

    // =========================================================================
    // Certification Support
    // =========================================================================

    /**
     * @brief Generate hardware accomplishment summary
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateHardwareAccomplishmentSummary(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate requirements traceability matrix
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateRequirementsTraceabilityMatrix(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate verification status report
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateVerificationStatusReport(
        const std::string& board_id,
        const std::string& output_path);

    /**
     * @brief Generate certification evidence package
     * @param board_id Board identifier
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& board_id,
        const std::string& output_directory);

    /**
     * @brief Generate DO-254 compliance report for all boards
     * @return Compliance report string
     */
    std::string generateComplianceReport() const;

    // =========================================================================
    // FPGA/ASIC Synthesis Integration
    // =========================================================================

    /**
     * @brief Link board to FPGA synthesis project
     * @param board_id Board identifier
     * @param synthesis_project_id Synthesis project identifier from FPGASynthesisComplianceTracker
     * @param fpga_part_number FPGA device part number
     * @return Status code
     */
    StatusCode linkFPGASynthesisProject(
        const std::string& board_id,
        const std::string& synthesis_project_id,
        const std::string& fpga_part_number);

    /**
     * @brief Update board FPGA bitstream information
     * @param board_id Board identifier
     * @param bitstream_version Bitstream version identifier
     * @param bitstream_checksum Bitstream integrity checksum
     * @param timing_closed Whether timing closure was achieved
     * @return Status code
     */
    StatusCode updateFPGABitstreamInfo(
        const std::string& board_id,
        const std::string& bitstream_version,
        const std::string& bitstream_checksum,
        bool timing_closed);

    /**
     * @brief Mark FPGA synthesis as reviewed and approved
     * @param board_id Board identifier
     * @param reviewer Reviewer identifier
     * @return Status code
     */
    StatusCode approveFPGASynthesis(
        const std::string& board_id,
        const std::string& reviewer);

    /**
     * @brief Get boards containing FPGA/programmable logic
     * @return Vector of board records containing FPGA
     */
    std::vector<SensorInterfaceBoardRecord> getFPGABoards() const;

    /**
     * @brief Get boards with pending FPGA synthesis review
     * @return Vector of board records pending synthesis review
     */
    std::vector<SensorInterfaceBoardRecord> getPendingSynthesisReview() const;

    /**
     * @brief Validate FPGA synthesis compliance for board
     *
     * Checks that all FPGA synthesis requirements are met including:
     * - Synthesis project linked and tracked
     * - Timing closure achieved
     * - Synthesis results reviewed and approved
     * - Bitstream integrity verified
     *
     * @param board_id Board identifier
     * @return Vector of synthesis compliance issues
     */
    std::vector<std::string> validateFPGASynthesisCompliance(
        const std::string& board_id) const;

    /**
     * @brief Generate FPGA synthesis status report for board
     * @param board_id Board identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateFPGASynthesisStatusReport(
        const std::string& board_id,
        const std::string& output_path);

    // =========================================================================
    // Callbacks and Notifications
    // =========================================================================

    /**
     * @brief Set compliance status change callback
     * @param callback Function called on status changes
     */
    void setComplianceStatusCallback(
        std::function<void(const std::string& board_id,
                          HardwareComplianceStatus old_status,
                          HardwareComplianceStatus new_status)> callback);

    /**
     * @brief Set verification failure callback
     * @param callback Function called on verification failures
     */
    void setVerificationFailureCallback(
        std::function<void(const std::string& board_id,
                          const std::string& requirement_id,
                          const std::string& failure_details)> callback);

private:
    // Initialization state
    bool initialized_;
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker_;

    // Data storage
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, SensorInterfaceBoardRecord> boards_;
    std::unordered_map<std::string, HardwareRequirement> requirements_;
    std::unordered_map<std::string, HardwareDesignArtifact> artifacts_;
    std::unordered_map<std::string, HardwareVerificationResult> verification_results_;
    std::unordered_map<std::string, ConfigurationManagementRecord> baselines_;
    std::unordered_map<std::string, std::vector<std::string>> board_to_requirements_;
    std::unordered_map<std::string, std::vector<std::string>> board_to_artifacts_;
    std::unordered_map<std::string, std::vector<std::string>> board_to_verifications_;

    // Configuration change history
    std::vector<std::tuple<std::string, std::string, std::string,
                          std::chrono::system_clock::time_point>> change_history_;

    // Callbacks
    std::function<void(const std::string&, HardwareComplianceStatus,
                      HardwareComplianceStatus)> compliance_callback_;
    std::function<void(const std::string&, const std::string&,
                      const std::string&)> verification_failure_callback_;

    // Internal helper methods
    double calculateBoardCompliancePercentage(const std::string& board_id) const;
    std::vector<std::string> getUnverifiedRequirements(const std::string& board_id) const;
    std::vector<std::string> getMissingDesignArtifacts(const std::string& board_id) const;
    bool validateDALObjectives(const std::string& board_id, HardwareDAL dal) const;
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string dalToString(HardwareDAL dal) const;
    std::string phaseToString(DO254LifecyclePhase phase) const;
    std::string verificationMethodToString(DO254VerificationMethod method) const;
    std::string boardTypeToString(SensorInterfaceBoardType type) const;
    std::string complianceStatusToString(HardwareComplianceStatus status) const;
};

/**
 * @brief Factory for creating DO-254 compliance infrastructure
 */
class SensorInterfaceBoardDO254Factory {
public:
    /**
     * @brief Create compliance manager for DAL A sensor interface boards
     * @return Unique pointer to compliance manager
     */
    static std::unique_ptr<SensorInterfaceBoardDO254Compliance> createDALACompliance();

    /**
     * @brief Create compliance manager for DAL B sensor interface boards
     * @return Unique pointer to compliance manager
     */
    static std::unique_ptr<SensorInterfaceBoardDO254Compliance> createDALBCompliance();

    /**
     * @brief Create standard sensor interface board record for common board types
     * @param board_type Type of sensor interface board
     * @param board_id Unique board identifier
     * @param part_number Part number
     * @return Pre-configured board record
     */
    static SensorInterfaceBoardRecord createStandardBoardRecord(
        SensorInterfaceBoardType board_type,
        const std::string& board_id,
        const std::string& part_number);

    /**
     * @brief Add standard hardware requirements for board type
     * @param compliance Compliance manager
     * @param board_type Board type
     * @param board_id Board identifier
     */
    static void addStandardRequirements(
        SensorInterfaceBoardDO254Compliance& compliance,
        SensorInterfaceBoardType board_type,
        const std::string& board_id);
};

} // namespace hardware
} // namespace ap

#endif // SENSOR_INTERFACE_BOARD_DO254_COMPLIANCE_H
