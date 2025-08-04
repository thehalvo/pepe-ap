#ifndef CONTROL_SURFACE_FEEDBACK_MONITOR_H
#define CONTROL_SURFACE_FEEDBACK_MONITOR_H

#include "ap_types.h"
#include "hal/hal_types.h"
#include "redundancy_manager.h"
#include <array>
#include <chrono>
#include <memory>
#include <optional>

namespace ap {

/**
 * @brief Control surface types for monitoring
 */
enum class ControlSurfaceType {
    ELEVATOR,
    AILERON_LEFT,
    AILERON_RIGHT,
    RUDDER,
    ELEVATOR_TRIM,
    RUDDER_TRIM,
    SPOILER_LEFT,
    SPOILER_RIGHT,
    FLAP_LEFT,
    FLAP_RIGHT,
    SLAT_LEFT,
    SLAT_RIGHT
};

/**
 * @brief Control surface position data
 */
struct ControlSurfacePosition {
    ControlSurfaceType type;
    double commanded_position;      // Commanded position (-1.0 to 1.0 for primary surfaces)
    double actual_position;         // Actual position from feedback sensor
    double position_error;          // Position error (commanded - actual)
    TimePoint timestamp;
    bool sensor_valid;              // Feedback sensor validity
    uint32_t sensor_id;            // Hardware sensor identifier
};

/**
 * @brief Control surface fault types
 */
enum class ControlSurfaceFault {
    NONE,
    POSITION_MISMATCH,          // Commanded vs actual position mismatch
    STUCK_SURFACE,              // Surface not responding to commands
    OSCILLATION,                // Surface oscillating
    RATE_LIMIT_EXCEEDED,        // Surface moving too fast
    SENSOR_FAILURE,             // Position sensor failure
    ASYMMETRIC_DEPLOYMENT,      // Left/right surface mismatch
    TRIM_RUNAWAY,               // Trim moving uncommanded
    HYDRAULIC_PRESSURE_LOSS,    // Loss of hydraulic pressure
    ACTUATOR_OVERLOAD          // Actuator current/force overload
};

/**
 * @brief Control surface health status
 */
struct ControlSurfaceHealth {
    ControlSurfaceType type;
    ControlSurfaceFault fault;
    double health_score;            // 0.0 (failed) to 1.0 (healthy)
    uint32_t fault_count;          // Cumulative fault count
    TimePoint last_fault_time;
    bool degraded_mode;            // Operating in degraded mode
    std::string fault_description;
};

/**
 * @brief Control surface monitoring configuration
 * 
 * DAL: A (catastrophic failure condition)
 */
struct ControlSurfaceMonitorConfig {
    // Position error thresholds
    double position_error_warning_deg = 2.0;     // Warning threshold in degrees
    double position_error_fault_deg = 5.0;       // Fault threshold in degrees
    
    // Rate limits (degrees per second)
    double max_elevator_rate = 40.0;
    double max_aileron_rate = 80.0;
    double max_rudder_rate = 30.0;
    double max_trim_rate = 0.5;
    
    // Stuck surface detection
    double stuck_threshold_deg = 0.5;           // Movement threshold
    Milliseconds stuck_timeout_ms = 1000.0;     // Time before declaring stuck
    
    // Oscillation detection
    double oscillation_threshold_deg = 1.0;     // Oscillation amplitude
    uint32_t oscillation_count_threshold = 5;   // Number of oscillations
    
    // Asymmetry thresholds
    double aileron_asymmetry_limit_deg = 3.0;
    double flap_asymmetry_limit_deg = 5.0;
    double spoiler_asymmetry_limit_deg = 5.0;
    
    // Monitoring rates
    Hertz monitor_frequency_hz = 50.0;          // Position monitoring rate
    Hertz fault_detection_frequency_hz = 100.0; // Fault detection rate
};

/**
 * @brief Control surface position feedback monitor
 * 
 * Monitors control surface positions, detects faults, and provides
 * health status for all control surfaces. Complies with DO-178C DAL A
 * requirements for flight-critical monitoring.
 * 
 * @note This monitor runs at high frequency to detect rapid faults
 * @note All position comparisons account for sensor accuracy and dynamics
 * 
 * DAL: A (catastrophic failure condition)
 */
class ControlSurfaceFeedbackMonitor {
public:
    /**
     * @brief Constructor
     * @param config Monitor configuration
     */
    explicit ControlSurfaceFeedbackMonitor(const ControlSurfaceMonitorConfig& config);
    
    /**
     * @brief Destructor
     */
    ~ControlSurfaceFeedbackMonitor() = default;
    
    /**
     * @brief Update control surface positions
     * @param commands Current control commands
     * @param feedback Position feedback from sensors
     * @param dt Time since last update
     */
    void update(const ControlCommands& commands, 
                const std::vector<ControlSurfacePosition>& feedback,
                double dt);
    
    /**
     * @brief Get position for a specific surface
     * @param type Control surface type
     * @return Surface position data if available
     */
    std::optional<ControlSurfacePosition> getSurfacePosition(ControlSurfaceType type) const;
    
    /**
     * @brief Get health status for a specific surface
     * @param type Control surface type
     * @return Surface health status
     */
    ControlSurfaceHealth getSurfaceHealth(ControlSurfaceType type) const;
    
    /**
     * @brief Get all surface health statuses
     * @return Vector of all surface health statuses
     */
    std::vector<ControlSurfaceHealth> getAllSurfaceHealth() const;
    
    /**
     * @brief Check if any critical fault is active
     * @return true if critical fault detected
     */
    bool hasCriticalFault() const;
    
    /**
     * @brief Get list of active faults
     * @return Vector of surfaces with active faults
     */
    std::vector<std::pair<ControlSurfaceType, ControlSurfaceFault>> getActiveFaults() const;
    
    /**
     * @brief Reset fault counters and history
     */
    void resetFaults();
    
    /**
     * @brief Enable/disable specific surface monitoring
     * @param type Control surface type
     * @param enabled true to enable monitoring
     */
    void setSurfaceMonitoringEnabled(ControlSurfaceType type, bool enabled);
    
    /**
     * @brief Set redundancy manager for cross-channel comparison
     * @param redundancy_mgr Redundancy manager instance
     */
    void setRedundancyManager(std::shared_ptr<RedundancyManager> redundancy_mgr);
    
    /**
     * @brief Get monitor configuration
     * @return Current configuration
     */
    const ControlSurfaceMonitorConfig& getConfig() const { return config_; }
    
    /**
     * @brief Perform built-in test
     * @return true if BIT passed
     */
    bool performBuiltInTest();

private:
    /**
     * @brief Surface monitoring state
     */
    struct SurfaceMonitorState {
        ControlSurfacePosition position;
        ControlSurfaceHealth health;
        bool monitoring_enabled = true;
        
        // Stuck detection state
        TimePoint last_movement_time;
        double last_position = 0.0;
        
        // Oscillation detection state
        std::array<double, 10> position_history = {0.0};
        size_t history_index = 0;
        uint32_t oscillation_count = 0;
        
        // Rate calculation
        double position_rate = 0.0;
        double previous_position = 0.0;
        
        // Filtering
        double filtered_position = 0.0;
        double filtered_error = 0.0;
    };
    
    /**
     * @brief Check for position mismatch fault
     * @param state Surface monitor state
     * @param commanded Commanded position
     * @param actual Actual position
     * @return Detected fault type
     */
    ControlSurfaceFault checkPositionMismatch(SurfaceMonitorState& state,
                                              double commanded, double actual);
    
    /**
     * @brief Check for stuck surface fault
     * @param state Surface monitor state
     * @param current_position Current position
     * @param dt Time delta
     * @return Detected fault type
     */
    ControlSurfaceFault checkStuckSurface(SurfaceMonitorState& state,
                                          double current_position, double dt);
    
    /**
     * @brief Check for oscillation fault
     * @param state Surface monitor state
     * @param current_position Current position
     * @return Detected fault type
     */
    ControlSurfaceFault checkOscillation(SurfaceMonitorState& state,
                                         double current_position);
    
    /**
     * @brief Check for rate limit fault
     * @param state Surface monitor state
     * @param type Surface type
     * @param dt Time delta
     * @return Detected fault type
     */
    ControlSurfaceFault checkRateLimit(SurfaceMonitorState& state,
                                       ControlSurfaceType type, double dt);
    
    /**
     * @brief Check for asymmetric deployment
     * @param left_type Left surface type
     * @param right_type Right surface type
     * @return true if asymmetry detected
     */
    bool checkAsymmetry(ControlSurfaceType left_type, ControlSurfaceType right_type);
    
    /**
     * @brief Update surface health score
     * @param state Surface monitor state
     */
    void updateHealthScore(SurfaceMonitorState& state);
    
    /**
     * @brief Apply position filtering
     * @param state Surface monitor state
     * @param raw_position Raw position reading
     * @return Filtered position
     */
    double filterPosition(SurfaceMonitorState& state, double raw_position);
    
    /**
     * @brief Get maximum rate for surface type
     * @param type Surface type
     * @return Maximum rate in deg/s
     */
    double getMaxRate(ControlSurfaceType type) const;
    
    /**
     * @brief Log fault occurrence
     * @param type Surface type
     * @param fault Fault type
     * @param details Additional details
     */
    void logFault(ControlSurfaceType type, ControlSurfaceFault fault,
                  const std::string& details);

    // Configuration
    ControlSurfaceMonitorConfig config_;
    
    // Monitor states for each surface
    std::array<SurfaceMonitorState, 12> surface_states_;
    
    // Redundancy management
    std::shared_ptr<RedundancyManager> redundancy_manager_;
    
    // Timing
    TimePoint last_update_time_;
    TimePoint last_fault_check_time_;
    
    // Statistics
    uint32_t total_fault_count_ = 0;
    uint32_t bit_pass_count_ = 0;
    uint32_t bit_fail_count_ = 0;
};

} // namespace ap

#endif // CONTROL_SURFACE_FEEDBACK_MONITOR_H