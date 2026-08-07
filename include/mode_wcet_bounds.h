#ifndef MODE_WCET_BOUNDS_H
#define MODE_WCET_BOUNDS_H

#include "ap_types.h"
#include "fep_safety_allocation.h"
#include "wcet_analysis_tools.h"
#include "formal_wcet_analysis.h"
#include "certification.h"
#include <chrono>
#include <map>
#include <vector>
#include <string>
#include <mutex>
#include <atomic>
#include <functional>
#include <optional>

namespace ap {

/**
 * @brief Per mode WCET bound definition for autopilot mode processing
 *
 * Defines worst case execution time bounds for individual autopilot modes
 * to ensure timing compliance per PR-FCC-01 (20ms cycle), PR-AFDM-01 (1s engagement),
 * DR-FCC-04 (deterministic scheduling), and CR-PT-05 (WCET analysis for all functions)
 */
struct ModeWCETBound {
    AutopilotMode mode;                      // Autopilot mode this bound applies to
    std::string mode_name;                   // Human readable mode name

    // Execution time bounds in nanoseconds
    double mode_processing_wcet_ns;          // WCET for mode state machine processing
    double mode_engagement_wcet_ns;          // WCET for mode engagement sequence
    double mode_disengagement_wcet_ns;       // WCET for mode disengagement sequence
    double control_law_computation_wcet_ns;  // WCET for mode specific control law computation
    double guidance_computation_wcet_ns;     // WCET for flight director guidance cues
    double safety_check_wcet_ns;             // WCET for mode specific safety checks

    // Transition timing bounds
    double transition_in_wcet_ns;            // WCET for transitioning INTO this mode
    double transition_out_wcet_ns;           // WCET for transitioning OUT OF this mode

    // Total cycle contribution
    double total_mode_cycle_wcet_ns;         // Total WCET contribution per FCC cycle

    // DO-178C certification information
    DesignAssuranceLevel dal;           // DAL for this mode's functions
    std::string requirement_id;              // Primary requirement ID (FR-AFDM-XX)
    std::vector<std::string> traced_requirements; // All traced requirements

    // Validation state
    bool validated;                          // True if WCET has been validated
    double measured_max_ns;                  // Maximum measured execution time
    double safety_margin;                    // Safety margin applied (0.0 to 1.0)
    std::string validation_evidence_path;   // Path to validation evidence artifact

    // Runtime evidence collected by the live mode manager
    uint64_t measurement_sample_count = 0;
    std::string measurement_source = "none";
};

/**
 * @brief Mode transition WCET bound definition
 *
 * Defines worst case execution time for specific mode to mode transitions
 * to ensure smooth handover per PR-AFDM-02 (no uncommanded attitude changes)
 */
struct ModeTransitionWCETBound {
    AutopilotMode from_mode;                 // Source mode
    AutopilotMode to_mode;                   // Target mode
    std::string transition_id;               // Unique transition identifier

    // Transition timing bounds in nanoseconds
    double validation_check_wcet_ns;         // WCET for transition validation checks
    double state_transfer_wcet_ns;           // WCET for state transfer between modes
    double control_law_handover_wcet_ns;     // WCET for control law blending/handover
    double annunciation_wcet_ns;             // WCET for mode annunciation update
    double total_transition_wcet_ns;         // Total transition WCET

    // DO-178C compliance
    DesignAssuranceLevel dal;
    std::string requirement_id;

    // Validation
    bool validated;
    double measured_max_ns;
    uint64_t measurement_sample_count = 0;
};

/**
 * @brief WCET measurement sample for mode execution
 */
struct ModeWCETSample {
    AutopilotMode mode;
    std::chrono::steady_clock::time_point sample_time;
    double execution_time_ns;
    std::string execution_path;              // Description of code path taken
    bool was_transition;                     // True if sample includes transition
    AutopilotMode previous_mode;             // Previous mode if transition
    uint64_t sequence_number;
};

/**
 * @brief Mode WCET compliance result
 */
struct ModeWCETComplianceResult {
    AutopilotMode mode;
    bool compliant;
    double wcet_bound_ns;
    double measured_max_ns;
    double margin_remaining_ns;
    double margin_percentage;
    std::string requirement_id;
    std::vector<std::string> violations;
    std::chrono::system_clock::time_point assessment_time;
    bool measurement_available = false;
    bool observed_within_bound = false;
    bool evidence_validated = false;
    size_t sample_count = 0;
};

/**
 * @brief Per mode WCET bounds specification configuration
 */
struct ModeWCETBoundsConfig {
    double default_safety_margin;            // Default safety margin (e.g., 0.2 for 20%)
    double cycle_time_budget_ns;             // Total FCC cycle time budget (20ms = 20e6 ns)
    double mode_processing_budget_ns;        // Budget for mode processing portion
    double transition_budget_ns;             // Budget for mode transitions
    bool enable_runtime_monitoring;          // Enable runtime WCET violation monitoring
    bool generate_certification_evidence;    // Generate DO-178C evidence artifacts
    std::string evidence_output_directory;   // Output directory for evidence
};

/**
 * @brief Mode WCET Bounds Specification
 *
 * Provides per mode worst case execution time bounds for the autopilot
 * flight director and mode manager. Ensures timing compliance with:
 *   PR-FCC-01: 20ms cycle time
 *   PR-AFDM-01: 1 second mode engagement
 *   PR-AFDM-05: 100ms pilot override recognition
 *   DR-FCC-04: Deterministic real time scheduling with WCET analysis
 *   CR-PT-05: WCET analysis for all time critical functions
 *
 * DAL: B (hazardous failure condition) for mode management functions
 * DAL: A for safety critical modes (GO_AROUND, WINDSHEAR_ESCAPE, EMERGENCY_DESCENT)
 */
class ModeWCETBoundsSpecification {
public:
    /**
     * @brief Get singleton instance
     * @return Reference to the singleton instance
     */
    static ModeWCETBoundsSpecification& getInstance();

    /**
     * @brief Initialize with configuration
     * @param config Configuration parameters
     * @return Status code
     */
    StatusCode initialize(const ModeWCETBoundsConfig& config);

    /**
     * @brief Register default WCET bounds for all autopilot modes
     *
     * Registers WCET bounds derived from timing analysis for all modes
     * defined in AutopilotMode enum
     */
    void registerDefaultModeBounds();

    /**
     * @brief Register default transition WCET bounds
     *
     * Registers WCET bounds for all valid mode transitions
     */
    void registerDefaultTransitionBounds();

    /**
     * @brief Register a specific mode WCET bound
     * @param bound Mode WCET bound specification
     * @return Status code
     */
    StatusCode registerModeBound(const ModeWCETBound& bound);

    /**
     * @brief Register a mode transition WCET bound
     * @param bound Transition WCET bound specification
     * @return Status code
     */
    StatusCode registerTransitionBound(const ModeTransitionWCETBound& bound);

    /**
     * @brief Get WCET bound for a specific mode
     * @param mode Autopilot mode
     * @return Optional containing the bound if found
     */
    std::optional<ModeWCETBound> getModeBound(AutopilotMode mode) const;

    /**
     * @brief Get WCET bound for a specific transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @return Optional containing the bound if found
     */
    std::optional<ModeTransitionWCETBound> getTransitionBound(
        AutopilotMode from_mode,
        AutopilotMode to_mode) const;

    /**
     * @brief Get all registered mode bounds
     * @return Map of mode to WCET bounds
     */
    std::map<AutopilotMode, ModeWCETBound> getAllModeBounds() const;

    /**
     * @brief Get all registered transition bounds
     * @return Vector of all transition bounds
     */
    std::vector<ModeTransitionWCETBound> getAllTransitionBounds() const;

    /**
     * @brief Record a mode execution time sample
     * @param sample WCET measurement sample
     */
    void recordExecutionSample(const ModeWCETSample& sample);

    void recordTransitionExecutionSample(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        double execution_time_ns,
        const std::string& execution_path = "");

    /**
     * @brief Start WCET measurement for a mode
     * @param mode Mode being executed
     * @return Measurement handle for stopping
     */
    uint64_t startModeMeasurement(AutopilotMode mode);

    /**
     * @brief Stop WCET measurement and record sample
     * @param handle Measurement handle from startModeMeasurement
     * @param execution_path Description of execution path
     */
    void stopModeMeasurement(uint64_t handle, const std::string& execution_path = "");

    /**
     * @brief Check if mode execution time violates WCET bound
     * @param mode Mode to check
     * @param execution_time_ns Actual execution time in nanoseconds
     * @return True if execution time exceeds WCET bound
     */
    bool isWCETViolation(AutopilotMode mode, double execution_time_ns) const;

    /**
     * @brief Check if transition time violates WCET bound
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param execution_time_ns Actual execution time in nanoseconds
     * @return True if execution time exceeds WCET bound
     */
    bool isTransitionWCETViolation(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        double execution_time_ns) const;

    /**
     * @brief Assess compliance for a specific mode
     * @param mode Mode to assess
     * @return Compliance assessment result
     */
    ModeWCETComplianceResult assessModeCompliance(AutopilotMode mode) const;

    /**
     * @brief Assess compliance for all modes
     * @return Vector of compliance results for all modes
     */
    std::vector<ModeWCETComplianceResult> assessAllModesCompliance() const;

    /**
     * @brief Verify total cycle time budget is met
     * @param active_mode Currently active mode
     * @param pending_transition True if mode transition is pending
     * @return True if total WCET fits within cycle budget
     */
    bool verifyCycleTimeBudget(AutopilotMode active_mode, bool pending_transition = false) const;

    /**
     * @brief Get total WCET for a mode cycle
     * @param mode Mode to compute total for
     * @param include_transition Include transition overhead
     * @return Total WCET in nanoseconds
     */
    double getTotalModeWCET(AutopilotMode mode, bool include_transition = false) const;

    /**
     * @brief Register with WCET analysis tools for formal verification
     * @param wcet_tools Reference to WCET analysis tools instance
     */
    void registerWithWCETTools(WCETAnalysisTools& wcet_tools);

    /**
     * @brief Register with formal WCET analysis for proof generation
     * @param formal_wcet Reference to formal WCET analysis instance
     */
    void registerWithFormalWCET(FormalWCETAnalysis& formal_wcet);

    /**
     * @brief Generate DO-178C certification evidence for mode WCET
     * @param output_path Output directory path
     * @return Status code
     */
    StatusCode generateCertificationEvidence(const std::string& output_path);

    /**
     * @brief Generate requirements traceability matrix for mode WCET
     * @param output_path Output file path
     * @return Status code
     */
    StatusCode generateRequirementsTraceability(const std::string& output_path);

    /**
     * @brief Get WCET violations detected during runtime
     * @return Map of mode to violation count
     */
    std::map<AutopilotMode, uint32_t> getWCETViolations() const;

    /**
     * @brief Clear recorded WCET violations
     */
    void clearViolations();

    /**
     * @brief Set callback for WCET violation notification
     * @param callback Function called when WCET violation is detected
     */
    void setViolationCallback(
        std::function<void(AutopilotMode, double, double)> callback);

    /**
     * @brief Enable or disable runtime WCET monitoring
     * @param enabled True to enable monitoring
     */
    void setRuntimeMonitoringEnabled(bool enabled);

    /**
     * @brief Check if runtime monitoring is enabled
     * @return True if monitoring is enabled
     */
    bool isRuntimeMonitoringEnabled() const;

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    ModeWCETBoundsConfig getConfig() const;

    /**
     * @brief Update mode WCET bound after validation
     * @param mode Mode to update
     * @param measured_max_ns Maximum measured execution time
     * @param evidence_path Path to validation evidence
     * @return Status code
     */
    StatusCode updateValidatedBound(
        AutopilotMode mode,
        double measured_max_ns,
        const std::string& evidence_path);

private:
    ModeWCETBoundsSpecification();
    ~ModeWCETBoundsSpecification() = default;
    ModeWCETBoundsSpecification(const ModeWCETBoundsSpecification&) = delete;
    ModeWCETBoundsSpecification& operator=(const ModeWCETBoundsSpecification&) = delete;

    // Helper methods
    std::string getModeNameString(AutopilotMode mode) const;
    DesignAssuranceLevel getModeDAL(AutopilotMode mode) const;
    std::string getRequirementIdForMode(AutopilotMode mode) const;
    std::vector<std::string> getTracedRequirementsForMode(AutopilotMode mode) const;
    double computeDefaultModeWCET(AutopilotMode mode) const;
    double computeDefaultTransitionWCET(AutopilotMode from, AutopilotMode to) const;

    // Generate WCET requirement ID for mode
    std::string generateModeWCETRequirementId(AutopilotMode mode) const;

    // Compute safe WCET bound with margin
    double applyWCETSafetyMargin(double base_wcet_ns, DesignAssuranceLevel dal) const;

    // Internal measurement state
    struct MeasurementState {
        AutopilotMode mode;
        std::chrono::steady_clock::time_point start_time;
        uint64_t sequence;
        bool active;
    };

    // Data members
    mutable std::mutex data_mutex_;
    ModeWCETBoundsConfig config_;
    bool initialized_;

    // Mode WCET bounds
    std::map<AutopilotMode, ModeWCETBound> mode_bounds_;

    // Transition WCET bounds (key is "from_mode:to_mode")
    std::map<std::string, ModeTransitionWCETBound> transition_bounds_;

    // Runtime measurement data
    std::map<AutopilotMode, std::vector<ModeWCETSample>> execution_samples_;
    std::map<std::string, std::vector<ModeWCETSample>> transition_execution_samples_;
    std::map<uint64_t, MeasurementState> active_measurements_;
    std::atomic<uint64_t> measurement_sequence_{0};

    // Violation tracking
    std::map<AutopilotMode, uint32_t> wcet_violations_;
    std::function<void(AutopilotMode, double, double)> violation_callback_;

    // Runtime monitoring state
    std::atomic<bool> runtime_monitoring_enabled_{false};
};

/**
 * @brief RAII wrapper for mode WCET measurement
 *
 * Automatically starts and stops WCET measurement for a mode execution scope
 */
class ScopedModeWCETMeasurement {
public:
    /**
     * @brief Constructor starts measurement
     * @param mode Mode being executed
     * @param execution_path Optional description of execution path
     */
    explicit ScopedModeWCETMeasurement(
        AutopilotMode mode,
        const std::string& execution_path = "");

    /**
     * @brief Destructor stops measurement and records sample
     */
    ~ScopedModeWCETMeasurement();

    /**
     * @brief Set execution path description
     * @param path Description of code path taken
     */
    void setExecutionPath(const std::string& path);

    // Non-copyable
    ScopedModeWCETMeasurement(const ScopedModeWCETMeasurement&) = delete;
    ScopedModeWCETMeasurement& operator=(const ScopedModeWCETMeasurement&) = delete;

private:
    uint64_t handle_;
    std::string execution_path_;
};

class ScopedModeTransitionWCETMeasurement {
public:
    ScopedModeTransitionWCETMeasurement(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& execution_path = "");

    ~ScopedModeTransitionWCETMeasurement();

    ScopedModeTransitionWCETMeasurement(const ScopedModeTransitionWCETMeasurement&) = delete;
    ScopedModeTransitionWCETMeasurement& operator=(
        const ScopedModeTransitionWCETMeasurement&) = delete;

private:
    AutopilotMode from_mode_;
    AutopilotMode to_mode_;
    std::chrono::steady_clock::time_point start_time_;
    std::string execution_path_;
};

/**
 * @brief Utility class for mode WCET integration with autopilot
 */
class ModeWCETIntegration {
public:
    /**
     * @brief Initialize mode WCET bounds and register with WCET tools
     * @param wcet_tools WCET analysis tools instance
     * @param formal_wcet Formal WCET analysis instance
     */
    static void initializeModeBounds(
        WCETAnalysisTools& wcet_tools,
        FormalWCETAnalysis& formal_wcet);

    /**
     * @brief Register all mode WCET requirements with WCET analysis tools
     * @param wcet_tools WCET analysis tools instance
     */
    static void registerModeWCETRequirements(WCETAnalysisTools& wcet_tools);

    /**
     * @brief Register formal timing constraints for mode WCET
     * @param formal_wcet Formal WCET analysis instance
     */
    static void registerFormalModeConstraints(FormalWCETAnalysis& formal_wcet);

    /**
     * @brief Generate certification package for mode WCET bounds
     * @param output_dir Output directory
     * @return Status code
     */
    static StatusCode generateCertificationPackage(const std::string& output_dir);

    /**
     * @brief Verify all mode WCET bounds meet requirements
     * @return True if all bounds are compliant
     */
    static bool verifyAllModeBounds();
};

// Convenience macro for scoped mode WCET measurement
#define MODE_WCET_MEASURE(mode) \
    ap::ScopedModeWCETMeasurement _mode_wcet_measure(mode, __FUNCTION__)

#define MODE_WCET_MEASURE_PATH(mode, path) \
    ap::ScopedModeWCETMeasurement _mode_wcet_measure(mode, path)

} // namespace ap

#endif // MODE_WCET_BOUNDS_H
