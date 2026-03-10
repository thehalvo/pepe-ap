#ifndef FPGA_SYNTHESIS_COMPLIANCE_TRACKER_H
#define FPGA_SYNTHESIS_COMPLIANCE_TRACKER_H

/**
 * @file fpga_synthesis_compliance_tracker.h
 * @brief FPGA/ASIC Synthesis Compliance Tracking for DO-254 Certification
 *
 * This component implements dedicated FPGA synthesis tracking for DO-254
 * hardware compliance. It provides tracking and verification for:
 *
 * - Synthesis logs and tool outputs
 * - Tool versions and configurations
 * - Optimization parameters and constraints
 * - Timing closure verification
 * - Place and route results
 *
 * Requirements implemented:
 * - CR-HW-01: Custom hardware boards interfacing with safety critical sensors
 *             shall align with DO-254 guidelines for Level A or Level B hardware
 * - CR-HW-02: Hardware requirements shall be traceable to system requirements
 * - CR-HW-03: Hardware design verification shall demonstrate compliance with
 *             all hardware requirements
 * - SR-SIF-03: Hardware boards interfacing with sensors shall align with DO-254
 *              guidelines for Level A or Level B hardware if custom designed
 *
 * Reference Standards:
 * - DO-254 Design Assurance Guidance for Airborne Electronic Hardware
 * - RTCA DO-254 Appendix B: FPGA Design Process
 * - ARP4754A Guidelines for Development of Civil Aircraft and Systems
 */

#include "hardware_compliance_tracker.h"
#include "sensor_interface_board_do254_compliance.h"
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
 * @brief FPGA/ASIC synthesis tool vendors
 */
enum class FPGASynthesisTool {
    XILINX_VIVADO,          ///< Xilinx Vivado Design Suite
    XILINX_ISE,             ///< Xilinx ISE (legacy)
    INTEL_QUARTUS,          ///< Intel (Altera) Quartus Prime
    LATTICE_DIAMOND,        ///< Lattice Diamond
    LATTICE_RADIANT,        ///< Lattice Radiant
    MICROSEMI_LIBERO,       ///< Microsemi (Microchip) Libero
    SYNOPSYS_SYNPLIFY,      ///< Synopsys Synplify Pro
    SYNOPSYS_DC,            ///< Synopsys Design Compiler (ASIC)
    CADENCE_GENUS,          ///< Cadence Genus Synthesis (ASIC)
    MENTOR_PRECISION,       ///< Mentor Precision RTL
    ACHRONIX_ACE,           ///< Achronix ACE Design Tools
    CUSTOM_TOOL             ///< Custom or other synthesis tool
};

/**
 * @brief FPGA device family classification
 */
enum class FPGADeviceFamily {
    XILINX_ARTIX,           ///< Xilinx Artix series
    XILINX_KINTEX,          ///< Xilinx Kintex series
    XILINX_VIRTEX,          ///< Xilinx Virtex series
    XILINX_ZYNQ,            ///< Xilinx Zynq SoC
    XILINX_VERSAL,          ///< Xilinx Versal ACAP
    INTEL_CYCLONE,          ///< Intel Cyclone series
    INTEL_ARRIA,            ///< Intel Arria series
    INTEL_STRATIX,          ///< Intel Stratix series
    INTEL_AGILEX,           ///< Intel Agilex series
    LATTICE_ECP,            ///< Lattice ECP series
    LATTICE_ICE,            ///< Lattice iCE series
    LATTICE_CROSSLINK,      ///< Lattice CrossLink series
    MICROSEMI_POLARFIRE,    ///< Microsemi PolarFire
    MICROSEMI_RTAX,         ///< Microsemi RTAX (radiation tolerant)
    MICROSEMI_RTG4,         ///< Microsemi RTG4 (radiation tolerant)
    ASIC_CUSTOM,            ///< Custom ASIC
    OTHER                   ///< Other device family
};

/**
 * @brief Synthesis optimization strategy
 */
enum class SynthesisOptimizationStrategy {
    AREA_OPTIMIZED,         ///< Minimize resource utilization
    SPEED_OPTIMIZED,        ///< Maximize clock frequency
    BALANCED,               ///< Balance area and speed
    POWER_OPTIMIZED,        ///< Minimize power consumption
    TIMING_CLOSURE,         ///< Focus on meeting timing constraints
    SAFETY_CRITICAL,        ///< Conservative settings for safety critical designs
    NONE                    ///< No optimization (for verification)
};

/**
 * @brief Timing constraint type
 */
enum class TimingConstraintType {
    CLOCK_PERIOD,           ///< Clock period constraint
    INPUT_DELAY,            ///< Input path delay
    OUTPUT_DELAY,           ///< Output path delay
    MAX_DELAY,              ///< Maximum combinational delay
    MIN_DELAY,              ///< Minimum delay (hold time)
    MULTICYCLE_PATH,        ///< Multicycle path exception
    FALSE_PATH,             ///< False path exception
    MAX_SKEW,               ///< Maximum clock skew
    GENERATED_CLOCK,        ///< Generated clock definition
    CLOCK_UNCERTAINTY,      ///< Clock uncertainty
    SET_DISABLE_TIMING,     ///< Disabled timing arc
    CUSTOM                  ///< Custom constraint
};

/**
 * @brief Synthesis log severity level
 */
enum class SynthesisLogSeverity {
    INFO,                   ///< Informational message
    WARNING,                ///< Warning condition
    CRITICAL_WARNING,       ///< Critical warning requiring review
    ERROR,                  ///< Error condition
    FATAL                   ///< Fatal error preventing completion
};

/**
 * @brief Synthesis phase identifier
 */
enum class SynthesisPhase {
    RTL_ELABORATION,        ///< RTL code elaboration
    SYNTHESIS,              ///< Logic synthesis
    OPTIMIZATION,           ///< Design optimization
    TECHNOLOGY_MAPPING,     ///< Technology mapping
    PLACEMENT,              ///< Component placement
    ROUTING,                ///< Signal routing
    TIMING_ANALYSIS,        ///< Static timing analysis
    BITSTREAM_GENERATION,   ///< Bitstream/netlist generation
    DRC_CHECK,              ///< Design rule checking
    POWER_ANALYSIS,         ///< Power analysis
    COMPLETE                ///< All phases complete
};

/**
 * @brief FPGA synthesis tool version record
 */
struct FPGAToolVersion {
    FPGASynthesisTool tool;
    std::string tool_name;                  ///< Full tool name
    std::string version_major;              ///< Major version
    std::string version_minor;              ///< Minor version
    std::string version_patch;              ///< Patch version
    std::string version_full;               ///< Full version string
    std::string build_number;               ///< Tool build number
    std::string installation_path;          ///< Installation path
    std::string license_type;               ///< License type (node locked, floating, etc.)
    std::chrono::system_clock::time_point installation_date;
    std::chrono::system_clock::time_point verification_date;
    bool is_qualified;                      ///< Tool is qualified for DO-254 use
    std::string qualification_evidence_id;  ///< Reference to qualification evidence
    std::string checksum;                   ///< Executable checksum for integrity
};

/**
 * @brief Synthesis log entry record
 */
struct SynthesisLogEntry {
    std::string log_id;
    std::string project_id;                 ///< Associated project/design
    SynthesisPhase phase;                   ///< Synthesis phase
    SynthesisLogSeverity severity;          ///< Log severity level
    std::string message_code;               ///< Tool message code
    std::string message_text;               ///< Full message text
    std::string source_file;                ///< Source file reference
    int source_line;                        ///< Source line number
    std::string module_name;                ///< Module/entity name
    std::chrono::system_clock::time_point timestamp;
    bool reviewed;                          ///< Log entry has been reviewed
    std::string review_disposition;         ///< Disposition (accepted, action required, etc.)
    std::string reviewer;                   ///< Reviewer name
    std::chrono::system_clock::time_point review_date;
};

/**
 * @brief Synthesis optimization parameters record
 */
struct SynthesisOptimizationParameters {
    std::string parameter_set_id;
    std::string project_id;
    SynthesisOptimizationStrategy strategy;
    FPGASynthesisTool tool;

    // General optimization settings
    bool flatten_hierarchy;                 ///< Flatten design hierarchy
    bool resource_sharing;                  ///< Enable resource sharing
    bool register_balancing;                ///< Enable register balancing/retiming
    bool fsm_encoding_auto;                 ///< Automatic FSM encoding
    std::string fsm_encoding_style;         ///< FSM encoding style if specified
    bool keep_hierarchy;                    ///< Preserve hierarchy for debug
    bool safe_implementation;               ///< Use safe FSM implementation

    // Timing optimization
    bool timing_driven;                     ///< Enable timing driven synthesis
    int effort_level;                       ///< Optimization effort (1-5)
    bool register_duplication;              ///< Allow register duplication
    bool logic_duplication;                 ///< Allow logic duplication
    double target_clock_mhz;                ///< Target clock frequency in MHz

    // Area optimization
    bool lut_combining;                     ///< Enable LUT combining
    bool carry_chain_optimization;          ///< Optimize carry chains
    bool bram_inference;                    ///< Infer block RAM
    bool dsp_inference;                     ///< Infer DSP blocks

    // Power optimization
    bool clock_gating;                      ///< Enable clock gating
    bool power_optimization;                ///< Enable power optimization

    // Safety critical settings (DO-254)
    bool disable_optimization;              ///< Disable all optimization
    bool preserve_boundaries;               ///< Preserve module boundaries
    bool no_retiming;                       ///< Disable retiming
    bool traceability_mode;                 ///< Enable RTL to gate traceability

    // Version control
    std::chrono::system_clock::time_point created_date;
    std::string created_by;
    std::string approval_status;
    std::string approved_by;
    std::chrono::system_clock::time_point approval_date;
};

/**
 * @brief Timing constraint record
 */
struct TimingConstraint {
    std::string constraint_id;
    TimingConstraintType type;
    std::string constraint_name;            ///< Constraint name/identifier
    std::string target_object;              ///< Target clock, port, or path
    double value_ns;                        ///< Constraint value in nanoseconds
    double uncertainty_ns;                  ///< Uncertainty value in nanoseconds
    std::string source_object;              ///< Source for path constraints
    std::string destination_object;         ///< Destination for path constraints
    std::string constraint_text;            ///< Full constraint text (SDC/XDC)
    std::string rationale;                  ///< Constraint rationale
    std::string linked_requirement_id;      ///< Linked hardware requirement
    bool is_derived;                        ///< Constraint is derived
    std::chrono::system_clock::time_point created_date;
};

/**
 * @brief Timing path analysis result
 */
struct TimingPathResult {
    std::string path_id;
    std::string source_register;            ///< Source register/port
    std::string destination_register;       ///< Destination register/port
    std::string clock_domain;               ///< Clock domain
    double required_time_ns;                ///< Required arrival time
    double arrival_time_ns;                 ///< Actual arrival time
    double slack_ns;                        ///< Timing slack (positive = met)
    int logic_levels;                       ///< Number of logic levels
    double logic_delay_ns;                  ///< Logic delay component
    double routing_delay_ns;                ///< Routing delay component
    double clock_skew_ns;                   ///< Clock skew
    bool is_critical;                       ///< Path is on critical path
    bool timing_met;                        ///< Timing constraint met
    std::vector<std::string> path_elements; ///< Path element names
};

/**
 * @brief Timing closure verification result
 */
struct TimingClosureResult {
    std::string result_id;
    std::string project_id;
    std::string build_id;                   ///< Synthesis build identifier
    std::chrono::system_clock::time_point analysis_date;

    // Overall timing status
    bool timing_closure_achieved;           ///< All timing constraints met
    double worst_negative_slack_ns;         ///< Worst negative slack (WNS)
    double total_negative_slack_ns;         ///< Total negative slack (TNS)
    double worst_hold_slack_ns;             ///< Worst hold slack (WHS)
    double total_hold_slack_ns;             ///< Total hold slack (THS)
    int failing_endpoints;                  ///< Number of failing endpoints

    // Clock domain analysis
    std::vector<std::string> clock_domains;
    std::unordered_map<std::string, double> clock_frequencies_mhz;
    std::unordered_map<std::string, bool> clock_domain_timing_met;

    // Critical path information
    std::vector<TimingPathResult> critical_paths;
    std::vector<TimingPathResult> failing_paths;

    // Timing constraints summary
    int total_constraints;
    int met_constraints;
    int violated_constraints;
    int ignored_constraints;

    // Verification status
    bool reviewed;
    std::string reviewer;
    std::chrono::system_clock::time_point review_date;
    std::string review_disposition;
    std::vector<std::string> open_issues;
};

/**
 * @brief Resource utilization record
 */
struct ResourceUtilization {
    std::string utilization_id;
    std::string project_id;
    std::string build_id;
    FPGADeviceFamily device_family;
    std::string device_part_number;

    // Logic resources
    int luts_used;
    int luts_available;
    double lut_utilization_percent;
    int registers_used;
    int registers_available;
    double register_utilization_percent;

    // Memory resources
    int bram_used;
    int bram_available;
    double bram_utilization_percent;
    int uram_used;                          ///< UltraRAM (if available)
    int uram_available;
    int distributed_ram_bits;

    // DSP resources
    int dsp_used;
    int dsp_available;
    double dsp_utilization_percent;

    // I/O resources
    int io_used;
    int io_available;
    double io_utilization_percent;

    // Clock resources
    int global_clocks_used;
    int global_clocks_available;
    int pll_used;
    int pll_available;

    // Power estimate
    double static_power_mw;
    double dynamic_power_mw;
    double total_power_mw;

    // Verification thresholds (for safety margin)
    double max_lut_utilization_threshold;   ///< Maximum allowed LUT utilization
    double max_bram_utilization_threshold;
    double max_dsp_utilization_threshold;
    bool within_utilization_limits;
};

/**
 * @brief Place and route result record
 */
struct PlaceAndRouteResult {
    std::string result_id;
    std::string project_id;
    std::string build_id;
    FPGASynthesisTool tool;
    FPGADeviceFamily device_family;
    std::string device_part_number;
    std::chrono::system_clock::time_point completion_time;

    // Placement results
    bool placement_successful;
    int placement_iterations;
    double placement_runtime_seconds;
    std::string placement_strategy;
    double placement_congestion_level;      ///< 0.0 to 1.0

    // Routing results
    bool routing_successful;
    bool routing_fully_routed;
    int routing_iterations;
    double routing_runtime_seconds;
    std::string routing_strategy;
    int unrouted_nets;
    int routing_congestion_hotspots;

    // Resource utilization
    ResourceUtilization utilization;

    // Timing after place and route
    TimingClosureResult post_route_timing;

    // Design Rule Check results
    bool drc_passed;
    int drc_errors;
    int drc_warnings;
    std::vector<std::string> drc_violations;

    // Bitstream/netlist generation
    bool bitstream_generated;
    std::string bitstream_file_path;
    std::string bitstream_checksum;         ///< MD5/SHA hash
    size_t bitstream_size_bytes;

    // Overall status
    bool build_successful;
    std::vector<std::string> build_warnings;
    std::vector<std::string> build_errors;

    // Verification status
    bool reviewed;
    std::string reviewer;
    std::chrono::system_clock::time_point review_date;
    std::string approval_status;
};

/**
 * @brief Synthesis run configuration
 */
struct SynthesisRunConfiguration {
    std::string config_id;
    std::string project_id;
    std::string project_name;
    FPGASynthesisTool tool;
    FPGAToolVersion tool_version;
    FPGADeviceFamily device_family;
    std::string device_part_number;
    std::string top_module;                 ///< Top level module name

    // Source files
    std::vector<std::string> hdl_source_files;
    std::vector<std::string> constraint_files;
    std::vector<std::string> ip_core_files;

    // Parameters
    SynthesisOptimizationParameters optimization;
    std::vector<TimingConstraint> timing_constraints;

    // Environment
    std::string operating_system;
    std::string host_machine;
    std::string user_name;

    // Configuration control
    std::string baseline_id;
    std::string configuration_version;
    std::chrono::system_clock::time_point created_date;
    std::string created_by;
    bool is_approved;
    std::string approved_by;
    std::chrono::system_clock::time_point approval_date;
};

/**
 * @brief Synthesis compliance summary
 */
struct SynthesisComplianceSummary {
    // Project identification
    std::string project_id;
    std::string project_name;
    HardwareDAL dal_level;

    // Tool qualification status
    bool tool_qualified;
    size_t qualified_tool_versions;
    std::vector<std::string> unqualified_tools;

    // Synthesis status
    size_t total_builds;
    size_t successful_builds;
    size_t timing_closed_builds;
    std::string latest_build_id;
    std::chrono::system_clock::time_point latest_build_date;

    // Log review status
    size_t total_log_entries;
    size_t reviewed_entries;
    size_t critical_warnings_open;
    size_t errors_open;

    // Timing status
    bool timing_requirements_met;
    double worst_timing_margin_ns;
    size_t failing_timing_paths;

    // Utilization status
    bool utilization_within_limits;
    double max_resource_utilization_percent;

    // Compliance status
    bool traceability_complete;
    bool all_constraints_documented;
    bool all_logs_reviewed;
    bool certification_ready;

    // Issues
    std::vector<std::string> blocking_issues;
    std::vector<std::string> warnings;
    std::vector<std::string> recommendations;
};

/**
 * @brief FPGA Synthesis Compliance Tracker
 *
 * This class manages FPGA/ASIC synthesis compliance tracking for DO-254
 * certification. It provides:
 *
 * - Synthesis tool version management and qualification tracking
 * - Synthesis log capture and review workflow
 * - Optimization parameter configuration control
 * - Timing closure verification and reporting
 * - Place and route result tracking
 * - Requirements traceability for synthesis artifacts
 *
 * Implements requirements:
 * - CR-HW-01: DO-254 Level A/B compliance for safety critical hardware
 * - CR-HW-02: Hardware requirements traceability
 * - CR-HW-03: Hardware design verification
 */
class FPGASynthesisComplianceTracker {
public:
    FPGASynthesisComplianceTracker();
    ~FPGASynthesisComplianceTracker();

    /**
     * @brief Initialize the tracker
     * @param compliance_tracker Hardware compliance tracker for integration
     * @param project_id Project identifier
     * @return Status code
     */
    StatusCode initialize(
        std::shared_ptr<HardwareComplianceTracker> compliance_tracker,
        const std::string& project_id);

    /**
     * @brief Shutdown the tracker
     * @return Status code
     */
    StatusCode shutdown();

    /**
     * @brief Check if tracker is initialized
     * @return true if initialized
     */
    bool isInitialized() const { return initialized_; }

    // =========================================================================
    // Tool Version Management
    // =========================================================================

    /**
     * @brief Register a synthesis tool version
     * @param tool_version Tool version record
     * @return Status code
     */
    StatusCode registerToolVersion(const FPGAToolVersion& tool_version);

    /**
     * @brief Get registered tool version
     * @param tool Tool type
     * @param version Version string
     * @return Tool version record if found
     */
    std::optional<FPGAToolVersion> getToolVersion(
        FPGASynthesisTool tool,
        const std::string& version) const;

    /**
     * @brief Get all registered tool versions
     * @return Vector of tool version records
     */
    std::vector<FPGAToolVersion> getAllToolVersions() const;

    /**
     * @brief Qualify a tool version for DO-254 use
     * @param tool Tool type
     * @param version Version string
     * @param qualification_evidence_id Qualification evidence reference
     * @return Status code
     */
    StatusCode qualifyToolVersion(
        FPGASynthesisTool tool,
        const std::string& version,
        const std::string& qualification_evidence_id);

    /**
     * @brief Check if tool version is qualified
     * @param tool Tool type
     * @param version Version string
     * @return true if tool is qualified
     */
    bool isToolQualified(FPGASynthesisTool tool, const std::string& version) const;

    // =========================================================================
    // Synthesis Log Management
    // =========================================================================

    /**
     * @brief Add synthesis log entry
     * @param entry Log entry record
     * @return Status code
     */
    StatusCode addLogEntry(const SynthesisLogEntry& entry);

    /**
     * @brief Import synthesis log file
     * @param tool Tool type
     * @param log_file_path Path to log file
     * @param project_id Project identifier
     * @return Number of entries imported
     */
    size_t importLogFile(
        FPGASynthesisTool tool,
        const std::string& log_file_path,
        const std::string& project_id);

    /**
     * @brief Get log entries for project
     * @param project_id Project identifier
     * @param severity_filter Optional severity filter
     * @return Vector of log entries
     */
    std::vector<SynthesisLogEntry> getLogEntries(
        const std::string& project_id,
        std::optional<SynthesisLogSeverity> severity_filter = std::nullopt) const;

    /**
     * @brief Get unreviewed log entries
     * @param project_id Project identifier
     * @return Vector of unreviewed entries
     */
    std::vector<SynthesisLogEntry> getUnreviewedLogEntries(
        const std::string& project_id) const;

    /**
     * @brief Review log entry
     * @param log_id Log entry identifier
     * @param disposition Review disposition
     * @param reviewer Reviewer name
     * @return Status code
     */
    StatusCode reviewLogEntry(
        const std::string& log_id,
        const std::string& disposition,
        const std::string& reviewer);

    /**
     * @brief Get critical warnings requiring action
     * @param project_id Project identifier
     * @return Vector of critical warning entries
     */
    std::vector<SynthesisLogEntry> getCriticalWarnings(
        const std::string& project_id) const;

    // =========================================================================
    // Optimization Parameter Management
    // =========================================================================

    /**
     * @brief Add optimization parameter set
     * @param parameters Optimization parameters
     * @return Status code
     */
    StatusCode addOptimizationParameters(
        const SynthesisOptimizationParameters& parameters);

    /**
     * @brief Get optimization parameters
     * @param parameter_set_id Parameter set identifier
     * @return Parameters if found
     */
    std::optional<SynthesisOptimizationParameters> getOptimizationParameters(
        const std::string& parameter_set_id) const;

    /**
     * @brief Get optimization parameters for project
     * @param project_id Project identifier
     * @return Vector of parameter sets
     */
    std::vector<SynthesisOptimizationParameters> getProjectOptimizationParameters(
        const std::string& project_id) const;

    /**
     * @brief Approve optimization parameter set
     * @param parameter_set_id Parameter set identifier
     * @param approver Approver name
     * @return Status code
     */
    StatusCode approveOptimizationParameters(
        const std::string& parameter_set_id,
        const std::string& approver);

    /**
     * @brief Create safety critical parameter set
     *
     * Creates a parameter set with conservative settings suitable for
     * DO-254 DAL A/B designs with full traceability.
     *
     * @param project_id Project identifier
     * @param tool Synthesis tool
     * @return Created parameter set
     */
    SynthesisOptimizationParameters createSafetyCriticalParameters(
        const std::string& project_id,
        FPGASynthesisTool tool);

    // =========================================================================
    // Timing Constraint Management
    // =========================================================================

    /**
     * @brief Add timing constraint
     * @param constraint Timing constraint
     * @return Status code
     */
    StatusCode addTimingConstraint(const TimingConstraint& constraint);

    /**
     * @brief Get timing constraints for project
     * @param project_id Project identifier
     * @return Vector of timing constraints
     */
    std::vector<TimingConstraint> getTimingConstraints(
        const std::string& project_id) const;

    /**
     * @brief Link timing constraint to requirement
     * @param constraint_id Constraint identifier
     * @param requirement_id Hardware requirement ID
     * @return Status code
     */
    StatusCode linkConstraintToRequirement(
        const std::string& constraint_id,
        const std::string& requirement_id);

    /**
     * @brief Export timing constraints to file (SDC/XDC format)
     * @param project_id Project identifier
     * @param output_path Output file path
     * @param format File format ("sdc" or "xdc")
     * @return Status code
     */
    StatusCode exportTimingConstraints(
        const std::string& project_id,
        const std::string& output_path,
        const std::string& format);

    // =========================================================================
    // Timing Closure Verification
    // =========================================================================

    /**
     * @brief Add timing closure result
     * @param result Timing closure result
     * @return Status code
     */
    StatusCode addTimingClosureResult(const TimingClosureResult& result);

    /**
     * @brief Get timing closure result
     * @param result_id Result identifier
     * @return Result if found
     */
    std::optional<TimingClosureResult> getTimingClosureResult(
        const std::string& result_id) const;

    /**
     * @brief Get timing closure results for project
     * @param project_id Project identifier
     * @return Vector of timing results
     */
    std::vector<TimingClosureResult> getProjectTimingResults(
        const std::string& project_id) const;

    /**
     * @brief Get latest timing closure result for project
     * @param project_id Project identifier
     * @return Latest result if found
     */
    std::optional<TimingClosureResult> getLatestTimingResult(
        const std::string& project_id) const;

    /**
     * @brief Verify timing closure meets requirements
     * @param project_id Project identifier
     * @return Vector of timing violations
     */
    std::vector<std::string> verifyTimingClosure(
        const std::string& project_id) const;

    /**
     * @brief Review timing closure result
     * @param result_id Result identifier
     * @param reviewer Reviewer name
     * @param disposition Review disposition
     * @return Status code
     */
    StatusCode reviewTimingClosureResult(
        const std::string& result_id,
        const std::string& reviewer,
        const std::string& disposition);

    // =========================================================================
    // Place and Route Management
    // =========================================================================

    /**
     * @brief Add place and route result
     * @param result Place and route result
     * @return Status code
     */
    StatusCode addPlaceAndRouteResult(const PlaceAndRouteResult& result);

    /**
     * @brief Get place and route result
     * @param result_id Result identifier
     * @return Result if found
     */
    std::optional<PlaceAndRouteResult> getPlaceAndRouteResult(
        const std::string& result_id) const;

    /**
     * @brief Get place and route results for project
     * @param project_id Project identifier
     * @return Vector of results
     */
    std::vector<PlaceAndRouteResult> getProjectPnRResults(
        const std::string& project_id) const;

    /**
     * @brief Get latest successful build
     * @param project_id Project identifier
     * @return Latest successful result if found
     */
    std::optional<PlaceAndRouteResult> getLatestSuccessfulBuild(
        const std::string& project_id) const;

    /**
     * @brief Verify resource utilization within limits
     * @param result_id Result identifier
     * @param max_lut_percent Maximum LUT utilization threshold
     * @param max_bram_percent Maximum BRAM utilization threshold
     * @param max_dsp_percent Maximum DSP utilization threshold
     * @return Vector of utilization violations
     */
    std::vector<std::string> verifyResourceUtilization(
        const std::string& result_id,
        double max_lut_percent = 80.0,
        double max_bram_percent = 80.0,
        double max_dsp_percent = 80.0) const;

    /**
     * @brief Review place and route result
     * @param result_id Result identifier
     * @param reviewer Reviewer name
     * @param approval_status Approval status
     * @return Status code
     */
    StatusCode reviewPlaceAndRouteResult(
        const std::string& result_id,
        const std::string& reviewer,
        const std::string& approval_status);

    // =========================================================================
    // Run Configuration Management
    // =========================================================================

    /**
     * @brief Add synthesis run configuration
     * @param config Run configuration
     * @return Status code
     */
    StatusCode addRunConfiguration(const SynthesisRunConfiguration& config);

    /**
     * @brief Get run configuration
     * @param config_id Configuration identifier
     * @return Configuration if found
     */
    std::optional<SynthesisRunConfiguration> getRunConfiguration(
        const std::string& config_id) const;

    /**
     * @brief Get configurations for project
     * @param project_id Project identifier
     * @return Vector of configurations
     */
    std::vector<SynthesisRunConfiguration> getProjectConfigurations(
        const std::string& project_id) const;

    /**
     * @brief Approve run configuration
     * @param config_id Configuration identifier
     * @param approver Approver name
     * @return Status code
     */
    StatusCode approveRunConfiguration(
        const std::string& config_id,
        const std::string& approver);

    // =========================================================================
    // Compliance Assessment
    // =========================================================================

    /**
     * @brief Get compliance summary for project
     * @param project_id Project identifier
     * @return Compliance summary
     */
    SynthesisComplianceSummary getComplianceSummary(
        const std::string& project_id) const;

    /**
     * @brief Check if project is certification ready
     * @param project_id Project identifier
     * @return true if all compliance criteria met
     */
    bool isCertificationReady(const std::string& project_id) const;

    /**
     * @brief Validate synthesis traceability
     * @param project_id Project identifier
     * @return Vector of traceability gaps
     */
    std::vector<std::string> validateSynthesisTraceability(
        const std::string& project_id) const;

    // =========================================================================
    // Reporting
    // =========================================================================

    /**
     * @brief Generate synthesis compliance report
     * @param project_id Project identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateSynthesisComplianceReport(
        const std::string& project_id,
        const std::string& output_path);

    /**
     * @brief Generate timing closure report
     * @param project_id Project identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateTimingClosureReport(
        const std::string& project_id,
        const std::string& output_path);

    /**
     * @brief Generate tool qualification report
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateToolQualificationReport(const std::string& output_path);

    /**
     * @brief Generate log review report
     * @param project_id Project identifier
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateLogReviewReport(
        const std::string& project_id,
        const std::string& output_path);

    /**
     * @brief Generate certification evidence package
     * @param project_id Project identifier
     * @param output_directory Output directory
     * @return Status code
     */
    StatusCode generateCertificationEvidencePackage(
        const std::string& project_id,
        const std::string& output_directory);

    // =========================================================================
    // Callbacks
    // =========================================================================

    /**
     * @brief Set timing violation callback
     * @param callback Function called when timing violations detected
     */
    void setTimingViolationCallback(
        std::function<void(const std::string& project_id,
                          const std::vector<TimingPathResult>& failing_paths)> callback);

    /**
     * @brief Set critical warning callback
     * @param callback Function called on critical warnings
     */
    void setCriticalWarningCallback(
        std::function<void(const SynthesisLogEntry& entry)> callback);

    /**
     * @brief Set build completion callback
     * @param callback Function called on build completion
     */
    void setBuildCompletionCallback(
        std::function<void(const std::string& project_id,
                          const PlaceAndRouteResult& result)> callback);

private:
    // Initialization state
    bool initialized_;
    std::string project_id_;
    std::shared_ptr<HardwareComplianceTracker> compliance_tracker_;

    // Data storage
    mutable std::mutex data_mutex_;
    std::unordered_map<std::string, FPGAToolVersion> tool_versions_;
    std::unordered_map<std::string, SynthesisLogEntry> log_entries_;
    std::unordered_map<std::string, SynthesisOptimizationParameters> optimization_params_;
    std::unordered_map<std::string, TimingConstraint> timing_constraints_;
    std::unordered_map<std::string, TimingClosureResult> timing_results_;
    std::unordered_map<std::string, PlaceAndRouteResult> pnr_results_;
    std::unordered_map<std::string, SynthesisRunConfiguration> run_configs_;

    // Index maps for efficient lookup
    std::unordered_map<std::string, std::vector<std::string>> project_to_logs_;
    std::unordered_map<std::string, std::vector<std::string>> project_to_timing_;
    std::unordered_map<std::string, std::vector<std::string>> project_to_pnr_;
    std::unordered_map<std::string, std::vector<std::string>> project_to_configs_;

    // Callbacks
    std::function<void(const std::string&,
                      const std::vector<TimingPathResult>&)> timing_violation_callback_;
    std::function<void(const SynthesisLogEntry&)> critical_warning_callback_;
    std::function<void(const std::string&,
                      const PlaceAndRouteResult&)> build_completion_callback_;

    // Internal helper methods
    std::string generateUniqueId(const std::string& prefix) const;
    std::string formatTimestamp(std::chrono::system_clock::time_point tp) const;
    std::string synthesisToolToString(FPGASynthesisTool tool) const;
    std::string deviceFamilyToString(FPGADeviceFamily family) const;
    std::string optimizationStrategyToString(SynthesisOptimizationStrategy strategy) const;
    std::string synthesisPhaseToString(SynthesisPhase phase) const;
    std::string logSeverityToString(SynthesisLogSeverity severity) const;
    std::string constraintTypeToString(TimingConstraintType type) const;
    SynthesisLogSeverity parseSeverityFromMessage(
        FPGASynthesisTool tool,
        const std::string& message) const;
    std::vector<SynthesisLogEntry> parseVivadoLog(
        const std::string& log_content,
        const std::string& project_id) const;
    std::vector<SynthesisLogEntry> parseQuartusLog(
        const std::string& log_content,
        const std::string& project_id) const;
    bool validateToolVersion(const FPGAToolVersion& version) const;
    bool checkComplianceReadiness(const std::string& project_id) const;
};

/**
 * @brief Factory for creating FPGA synthesis compliance infrastructure
 */
class FPGASynthesisComplianceFactory {
public:
    /**
     * @brief Create compliance tracker for DAL A hardware
     * @param project_id Project identifier
     * @return Unique pointer to tracker
     */
    static std::unique_ptr<FPGASynthesisComplianceTracker> createDALATracker(
        const std::string& project_id);

    /**
     * @brief Create compliance tracker for DAL B hardware
     * @param project_id Project identifier
     * @return Unique pointer to tracker
     */
    static std::unique_ptr<FPGASynthesisComplianceTracker> createDALBTracker(
        const std::string& project_id);

    /**
     * @brief Create standard tool version record
     * @param tool Synthesis tool
     * @param version Full version string
     * @return Pre-configured tool version record
     */
    static FPGAToolVersion createStandardToolVersion(
        FPGASynthesisTool tool,
        const std::string& version);

    /**
     * @brief Create safety critical optimization parameters
     *
     * Creates conservative optimization settings for DO-254 DAL A/B
     * designs with disabled optimizations that could affect traceability.
     *
     * @param tool Synthesis tool
     * @param project_id Project identifier
     * @return Pre-configured optimization parameters
     */
    static SynthesisOptimizationParameters createSafetyCriticalParameters(
        FPGASynthesisTool tool,
        const std::string& project_id);

    /**
     * @brief Create standard timing constraint set
     * @param clock_frequency_mhz Target clock frequency
     * @param project_id Project identifier
     * @return Vector of standard timing constraints
     */
    static std::vector<TimingConstraint> createStandardTimingConstraints(
        double clock_frequency_mhz,
        const std::string& project_id);
};

} // namespace hardware
} // namespace ap

#endif // FPGA_SYNTHESIS_COMPLIANCE_TRACKER_H
