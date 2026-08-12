#ifndef RUNAWAY_CONTROL_ANALYZER_H
#define RUNAWAY_CONTROL_ANALYZER_H

#include "ap_types.h"
#include "certification.h"
#include "control_surface_feedback_monitor.h"
#include <array>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Runaway control scenario types per ARP4754A/DO-178C analysis
 */
enum class RunawayScenarioType {
    NONE,
    TRIM_RUNAWAY,              // Uncommanded trim movement (pitch/yaw trim)
    HARDOVER_FAILURE,          // Control surface goes to full deflection
    OSCILLATORY_INSTABILITY,   // Control loop instability causing oscillation
    STUCK_COMMANDING_FULL,     // Stuck actuator commanding full deflection
    CONTROL_LAW_INSTABILITY,   // Control law divergence
    SERVO_VALVE_FAILURE        // Servo valve stuck open/closed
};

/**
 * @brief Runaway detection severity levels
 */
enum class RunawaySeverity {
    NONE,
    WARNING,       // Approaching runaway condition
    CAUTION,       // Runaway condition developing
    CRITICAL,      // Active runaway requiring intervention
    EMERGENCY      // Catastrophic runaway requiring immediate action
};

/**
 * @brief Trim runaway specific data
 */
struct TrimRunawayData {
    ControlSurfaceType trim_surface;
    double rate_deg_per_sec;           // Current trim rate
    double acceleration_deg_per_sec2;  // Trim rate acceleration
    double current_position_deg;       // Current trim position
    double commanded_position_deg;     // Commanded trim position
    double time_to_limit_sec;          // Estimated time to reach limit
    bool uncommanded_movement;         // Movement without pilot command
    int8_t direction;                  // +1 nose up/right, -1 nose down/left
    double accumulated_uncommanded_deg;// Total uncommanded movement
};

/**
 * @brief Hardover failure specific data
 */
struct HardoverData {
    ControlSurfaceType surface;
    double position_deg;              // Current position
    double full_deflection_deg;       // Full deflection limit
    double percent_to_limit;          // Percentage toward full deflection
    double rate_toward_limit_deg_s;   // Rate of movement toward limit
    double time_at_high_deflection_ms;// Time surface has been near limit
    bool sustained_full_deflection;   // Sustained at or near limit
    bool uncommanded;                 // Hardover without command
};

/**
 * @brief Oscillatory instability specific data
 */
struct OscillatoryInstabilityData {
    ControlSurfaceType surface;
    double frequency_hz;              // Detected oscillation frequency
    double amplitude_deg;             // Oscillation amplitude
    double damping_ratio;             // Estimated damping ratio (< 0 = growing)
    uint32_t cycle_count;             // Number of oscillation cycles
    bool pilot_induced;               // PIO detected
    bool limit_cycle;                 // Limit cycle oscillation
    double phase_lag_deg;             // Command-response phase lag
    double energy_growth_rate;        // Rate of oscillation energy growth
};

/**
 * @brief Control law instability data
 */
struct ControlLawInstabilityData {
    std::string affected_axis;        // pitch, roll, yaw
    double gain_margin_db;            // Current gain margin estimate
    double phase_margin_deg;          // Current phase margin estimate
    double tracking_error_deg;        // Accumulated tracking error
    double divergence_rate;           // Rate of error growth
    bool output_saturating;           // Control output at saturation
    bool integrator_windup;           // Integrator windup detected
};

/**
 * @brief Runaway detection result
 */
struct RunawayDetectionResult {
    RunawayScenarioType scenario;
    RunawaySeverity severity;
    ControlSurfaceType affected_surface;
    double confidence;                // Detection confidence 0.0-1.0
    std::string description;
    TimePoint detection_time;

    // Scenario-specific data (only one will be valid based on scenario type)
    std::optional<TrimRunawayData> trim_data;
    std::optional<HardoverData> hardover_data;
    std::optional<OscillatoryInstabilityData> oscillatory_data;
    std::optional<ControlLawInstabilityData> control_law_data;

    // ARP4754A traceability
    std::string hazard_id;            // Associated hazard ID
    std::string mitigation_action;    // Recommended mitigation
};

/**
 * @brief Runaway control analyzer configuration
 *
 * DAL: A (catastrophic failure condition)
 */
struct RunawayAnalyzerConfig {
    // Trim runaway thresholds
    double trim_runaway_rate_threshold_deg_s = 0.3;         // Uncommanded trim rate threshold
    double trim_runaway_accel_threshold_deg_s2 = 0.1;       // Rate acceleration threshold
    double trim_uncommanded_movement_threshold_deg = 0.5;   // Movement without command
    double trim_time_to_limit_warning_sec = 10.0;           // Warning when close to limit

    // Hardover thresholds
    double hardover_position_threshold_percent = 85.0;      // % of full deflection
    double hardover_rate_threshold_deg_s = 20.0;            // Rapid movement toward limit
    double hardover_sustained_time_ms = 500.0;              // Time at near-limit for confirmation

    // Oscillatory instability thresholds
    double oscillation_frequency_min_hz = 0.2;              // Minimum frequency to detect
    double oscillation_frequency_max_hz = 5.0;              // Maximum frequency (structural)
    double oscillation_amplitude_threshold_deg = 2.0;       // Amplitude threshold
    double damping_ratio_warning_threshold = 0.1;           // Warning when damping low
    double damping_ratio_critical_threshold = 0.0;          // Critical when undamped
    uint32_t oscillation_cycle_threshold = 3;               // Cycles before detection

    // Control law instability thresholds
    double gain_margin_warning_db = 6.0;                    // Warning threshold
    double phase_margin_warning_deg = 30.0;                 // Warning threshold
    double tracking_error_threshold_deg = 5.0;              // Persistent error threshold
    double divergence_rate_threshold = 0.5;                 // Error growth rate threshold

    // Analysis parameters
    Hertz analysis_frequency_hz = 50.0;                     // Analysis rate
    size_t position_history_size = 100;                     // Samples for frequency analysis
    double detection_persistence_ms = 200.0;                // Time fault must persist

    // Surface limits (degrees)
    struct SurfaceLimits {
        double elevator_max = 25.0;
        double elevator_min = -15.0;
        double aileron_max = 25.0;
        double rudder_max = 30.0;
        double elevator_trim_max = 14.0;  // Nose down
        double elevator_trim_min = -4.0;  // Nose up
        double rudder_trim_max = 20.0;
    } surface_limits;
};

/**
 * @brief Callback for runaway detection events
 */
using RunawayDetectionCallback = std::function<void(const RunawayDetectionResult&)>;

/**
 * @brief Runaway Control Scenario Analyzer
 *
 * Provides detection and analysis of runaway control scenarios per DR-FCC-03:
 * - Trim runaway (uncommanded trim movement)
 * - Hardover failures (control surface to full deflection)
 * - Oscillatory instabilities (control loop oscillation)
 * - Stuck actuator commanding full deflection
 * - Control law instability
 *
 * Implements ARP4754A system-level safety analysis requirements for
 * loss-of-control and runaway control scenario hazard mitigations.
 *
 * DAL: A (catastrophic failure condition)
 *
 * @note Integrates with FEP hazard mapper for hazard-to-protection mapping
 * @note Provides data for System Safety Assessment documentation
 */
class RunawayControlAnalyzer {
public:
    /**
     * @brief Constructor
     * @param config Analyzer configuration
     */
    explicit RunawayControlAnalyzer(const RunawayAnalyzerConfig& config);

    /**
     * @brief Destructor
     */
    ~RunawayControlAnalyzer() = default;

    /**
     * @brief Initialize the analyzer
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Update analysis with new control data
     * @param commands Current control commands
     * @param feedback Control surface position feedback
     * @param pilot_inputs Current pilot control inputs
     * @param dt Time since last update
     */
    void update(const ControlCommands& commands,
                const std::vector<ControlSurfacePosition>& feedback,
                const ControlInputs& pilot_inputs,
                double dt);

    /**
     * @brief Check for trim runaway condition
     * @param trim_surface Trim surface type to check
     * @return Detection result if runaway detected
     */
    std::optional<RunawayDetectionResult> checkTrimRunaway(
        ControlSurfaceType trim_surface);

    /**
     * @brief Check for hardover failure
     * @param surface Surface to check
     * @return Detection result if hardover detected
     */
    std::optional<RunawayDetectionResult> checkHardoverFailure(
        ControlSurfaceType surface);

    /**
     * @brief Check for oscillatory instability
     * @param surface Surface to check
     * @return Detection result if instability detected
     */
    std::optional<RunawayDetectionResult> checkOscillatoryInstability(
        ControlSurfaceType surface);

    /**
     * @brief Check for control law instability
     * @param axis Control axis ("pitch", "roll", "yaw")
     * @return Detection result if instability detected
     */
    std::optional<RunawayDetectionResult> checkControlLawInstability(
        const std::string& axis);

    /**
     * @brief Get all active runaway detections
     * @return Vector of active detection results
     */
    std::vector<RunawayDetectionResult> getActiveDetections() const;

    /**
     * @brief Get most severe active detection
     * @return Most severe detection if any active
     */
    std::optional<RunawayDetectionResult> getMostSevereDetection() const;

    /**
     * @brief Check if any runaway condition is active
     * @return true if any runaway detected
     */
    bool hasActiveRunaway() const;

    /**
     * @brief Get current runaway severity
     * @return Highest severity of any active runaway
     */
    RunawaySeverity getCurrentSeverity() const;

    /**
     * @brief Register detection callback
     * @param callback Function to call on new detections
     */
    void registerDetectionCallback(RunawayDetectionCallback callback);

    /**
     * @brief Clear a specific detection (after mitigation)
     * @param scenario Scenario type to clear
     * @param surface Affected surface
     */
    void clearDetection(RunawayScenarioType scenario, ControlSurfaceType surface);

    /**
     * @brief Reset all detections
     */
    void resetDetections();

    /**
     * @brief Get detection history
     * @param duration Time duration to retrieve
     * @return Vector of historical detections
     */
    std::vector<RunawayDetectionResult> getDetectionHistory(Duration duration) const;

    /**
     * @brief Generate ARP4754A compliance report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateComplianceReport(const std::string& filepath);

    /**
     * @brief Get configuration
     * @return Current configuration
     */
    const RunawayAnalyzerConfig& getConfig() const { return config_; }

    /**
     * @brief Perform built-in test
     * @return true if BIT passed
     */
    bool performBuiltInTest();

private:
    /**
     * @brief Surface analysis state
     */
    struct SurfaceAnalysisState {
        // Position tracking
        std::deque<double> position_history;
        std::deque<double> rate_history;
        std::deque<TimePoint> timestamp_history;

        // Trim runaway state
        double last_commanded_trim = 0.0;
        double accumulated_uncommanded = 0.0;
        TimePoint last_command_time;
        bool pilot_commanding = false;

        // Hardover state
        TimePoint high_deflection_start;
        bool at_high_deflection = false;
        double peak_position = 0.0;
        double accumulated_high_deflection_ms = 0.0;

        // Oscillation state
        std::deque<double> oscillation_peaks;
        std::deque<double> oscillation_troughs;
        uint32_t zero_crossing_count = 0;
        double last_zero_crossing_position = 0.0;
        TimePoint last_zero_crossing_time;
        double zero_crossing_elapsed_sec = 0.0;
        double estimated_frequency = 0.0;
        double estimated_amplitude = 0.0;
        double estimated_damping = 1.0;

        // General state
        double current_position = 0.0;
        double current_rate = 0.0;
        double current_acceleration = 0.0;
        double previous_rate = 0.0;
        bool detection_active = false;
        RunawayScenarioType active_scenario = RunawayScenarioType::NONE;
        TimePoint detection_start_time;
    };

    /**
     * @brief Control axis analysis state
     */
    struct AxisAnalysisState {
        double tracking_error = 0.0;
        double integrated_error = 0.0;
        double error_rate = 0.0;
        double command_history[50] = {0.0};
        double response_history[50] = {0.0};
        size_t history_index = 0;
        bool saturating = false;
        bool windup_detected = false;
    };

    /**
     * @brief Update surface analysis state
     */
    void updateSurfaceState(ControlSurfaceType surface,
                            double position,
                            double commanded,
                            bool pilot_active,
                            double dt);

    /**
     * @brief Perform frequency analysis using zero-crossing method
     */
    void performFrequencyAnalysis(SurfaceAnalysisState& state, double dt);

    /**
     * @brief Estimate damping ratio from amplitude history
     */
    double estimateDampingRatio(const SurfaceAnalysisState& state);

    /**
     * @brief Calculate time to reach limit
     */
    double calculateTimeToLimit(ControlSurfaceType surface,
                                double position,
                                double rate);

    /**
     * @brief Get surface full deflection limit
     */
    double getSurfaceLimit(ControlSurfaceType surface, bool positive_direction);

    /**
     * @brief Create detection result with hazard mapping
     */
    RunawayDetectionResult createDetectionResult(
        RunawayScenarioType scenario,
        RunawaySeverity severity,
        ControlSurfaceType surface,
        const std::string& description,
        double confidence);

    /**
     * @brief Get hazard ID for scenario type
     */
    std::string getHazardIdForScenario(RunawayScenarioType scenario);

    /**
     * @brief Get mitigation action for scenario
     */
    std::string getMitigationAction(RunawayScenarioType scenario,
                                    ControlSurfaceType surface);

    /**
     * @brief Notify detection callbacks
     */
    void notifyCallbacks(const RunawayDetectionResult& result);

    /**
     * @brief Log detection event
     */
    void logDetection(const RunawayDetectionResult& result);

    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();

    // Configuration
    RunawayAnalyzerConfig config_;

    // Surface analysis states (indexed by ControlSurfaceType)
    std::array<SurfaceAnalysisState, 12> surface_states_;

    // Axis analysis states
    std::map<std::string, AxisAnalysisState> axis_states_;

    // Active detections
    std::vector<RunawayDetectionResult> active_detections_;
    mutable std::mutex detections_mutex_;

    // Detection history
    std::deque<RunawayDetectionResult> detection_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 1000;

    // Callbacks
    std::vector<RunawayDetectionCallback> detection_callbacks_;

    // Timing
    TimePoint last_update_time_;
    TimePoint initialization_time_;

    // Statistics
    struct Statistics {
        uint32_t total_detections = 0;
        uint32_t trim_runaway_count = 0;
        uint32_t hardover_count = 0;
        uint32_t oscillation_count = 0;
        uint32_t control_law_count = 0;
        uint32_t false_positive_cleared = 0;
        uint32_t bit_pass_count = 0;
        uint32_t bit_fail_count = 0;
    } stats_;

    // Initialization flag
    bool initialized_ = false;
};

} // namespace ap

AP_REQUIREMENT_TRACE("DR-FCC-03",
    "Runaway control analysis covers loss of control hazard scenarios");
AP_REQUIREMENT_TRACE("DR-FCC-03",
    "Runaway detection results retain hazard and mitigation traceability");

#endif // RUNAWAY_CONTROL_ANALYZER_H
