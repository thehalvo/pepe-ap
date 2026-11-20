#ifndef CONTROL_SURFACE_ACTUATOR_MANAGER_H
#define CONTROL_SURFACE_ACTUATOR_MANAGER_H

#include "ap_types.h"
#include "actuator_interface.h"
#include "control_surface_mixer.h"
#include <memory>
#include <map>
#include <vector>

namespace ap {

/**
 * @brief Actuator binding - maps a control surface to one or more actuators
 */
struct ActuatorBinding {
    ControlSurfaceType surface_type;
    std::vector<std::shared_ptr<ActuatorInterface>> actuators;
    bool redundant = false;  // true if multiple actuators control same surface
    bool cross_channel = false;  // true if actuators are from different FCC channels
};

/**
 * @brief Actuator command with additional metadata
 */
struct ExtendedActuatorCommand {
    ActuatorCommand command;
    ControlSurfaceType surface_type;
    std::string actuator_id;
    std::string bus_device;
    uint32_t channel_number = 0;
    bool redundant_path = false;
    bool command_valid = true;
    bool actuator_healthy = true;
    bool failover_transient_constrained = false;
    Degrees requested_position = 0.0;
    Degrees failover_reference_position = 0.0;
    std::string fault_description;
};

/**
 * @brief Actuator feedback aggregated from multiple actuators
 */
struct AggregatedActuatorFeedback {
    ControlSurfaceType surface_type;
    Degrees actual_position = 0.0;
    Degrees commanded_position = 0.0;
    Degrees position_error = 0.0;
    Degrees actual_rate = 0.0;
    bool position_valid = true;
    bool any_actuator_failed = false;
    int num_healthy_actuators = 0;
    int total_actuators = 0;
    TimePoint timestamp;

    AggregatedActuatorFeedback() : timestamp(std::chrono::steady_clock::now()) {}
};

/**
 * @brief Actuator command resolution constant per PR-FCC-07
 *
 * The system shall maintain actuator command resolution of at least 0.1 degrees
 * of control surface deflection. All outgoing actuator commands are quantized
 * to this resolution to ensure deterministic behavior and compliance with
 * DO-178C DAL A requirements.
 */
constexpr double ACTUATOR_COMMAND_RESOLUTION_DEG = 0.1;

constexpr double PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG = 2.0;

/**
 * @brief Resolution enforcement statistics for certification
 */
struct ActuatorResolutionMetrics {
    size_t total_commands_quantized = 0;         // Total commands processed through quantization
    size_t commands_modified_by_quantization = 0; // Commands where quantization changed the value
    double max_quantization_adjustment_deg = 0.0; // Maximum adjustment made by quantization
    double accumulated_quantization_error_deg = 0.0; // Total accumulated quantization error

    void reset() {
        total_commands_quantized = 0;
        commands_modified_by_quantization = 0;
        max_quantization_adjustment_deg = 0.0;
        accumulated_quantization_error_deg = 0.0;
    }
};

struct PhysicalFailoverTransientMetrics {
    size_t failover_events = 0;
    size_t surfaces_checked = 0;
    size_t constrained_commands = 0;
    double max_requested_step_deg = 0.0;
    double max_applied_step_deg = 0.0;
    double max_excess_step_deg = 0.0;
    bool all_steps_within_limit = true;

    void reset() {
        failover_events = 0;
        surfaces_checked = 0;
        constrained_commands = 0;
        max_requested_step_deg = 0.0;
        max_applied_step_deg = 0.0;
        max_excess_step_deg = 0.0;
        all_steps_within_limit = true;
    }
};

/**
 * @brief Control Surface Actuator Manager
 *
 * Manages all control surface actuators and converts control surface
 * deflection angles into actuator commands. Handles redundant actuators,
 * health monitoring, and fault detection.
 *
 * This implements the actuator management layer as specified in the
 * FCC requirements for converting control surface deflections into
 * actual hardware commands over CAN-FD or other bus protocols.
 *
 * PR-FCC-07 Compliance: All actuator commands are quantized to 0.1 degree
 * resolution before transmission to ensure consistent command granularity.
 *
 * DAL: A (catastrophic failure condition)
 */
class ControlSurfaceActuatorManager {
public:
    /**
     * @brief Constructor
     */
    ControlSurfaceActuatorManager();

    /**
     * @brief Destructor
     */
    ~ControlSurfaceActuatorManager() = default;

    /**
     * @brief Initialize the actuator manager
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Add an actuator for a specific control surface
     * @param surface_type Control surface type
     * @param actuator Actuator interface
     * @param redundant true if this is a redundant actuator for the surface
     * @return Status code
     */
    StatusCode addActuator(ControlSurfaceType surface_type,
                          std::shared_ptr<ActuatorInterface> actuator,
                          bool redundant = false);

    /**
     * @brief Remove an actuator
     * @param surface_type Control surface type
     * @param actuator_id Actuator identifier
     * @return Status code
     */
    StatusCode removeActuator(ControlSurfaceType surface_type,
                             const std::string& actuator_id);

    /**
     * @brief Get the number of configured actuator paths
     * @return Number of actuator interfaces registered with the manager
     */
    size_t getConfiguredActuatorCount() const;

    /**
     * @brief Get the configured control surfaces
     * @return Surface types with at least one actuator path
     */
    std::vector<ControlSurfaceType> getConfiguredSurfaces() const;

    /**
     * @brief Check whether a surface has independent actuator paths
     * @param surface_type Control surface type
     * @return true when at least two actuator paths are configured
     */
    bool hasRedundantPath(ControlSurfaceType surface_type) const;

    /**
     * @brief Check whether hardware reports two independent actuator paths
     * @param surface_type Surface to check
     * @return true only when every path has a distinct verified hardware identity
     */
    bool hasIndependentPhysicalPaths(ControlSurfaceType surface_type) const;

    /**
     * @brief Check independent physical actuator paths for every configured surface
     * @return true only when every surface is physically redundant
     */
    bool hasIndependentPhysicalPaths() const;

    std::vector<ActuatorHardwareIdentity> getHardwareIdentities() const;

    /**
     * @brief Send deflection commands to all actuators
     * @param deflections Control surface deflections from mixer
     * @return Status code
     */
    StatusCode sendCommands(const ControlSurfaceDeflections& deflections);

    StatusCode sendFailoverCommands(const ControlSurfaceDeflections& deflections);

    /**
     * @brief Get actuator feedback for a specific surface
     * @param surface_type Control surface type
     * @return Aggregated feedback from all actuators for that surface
     */
    AggregatedActuatorFeedback getFeedback(ControlSurfaceType surface_type) const;

    /**
     * @brief Get feedback for all surfaces
     * @return Map of surface type to aggregated feedback
     */
    std::map<ControlSurfaceType, AggregatedActuatorFeedback> getAllFeedback() const;

    /**
     * @brief Check if all actuators are healthy
     * @return true if all actuators are operational
     */
    bool areAllActuatorsHealthy() const;

    /**
     * @brief Get list of failed actuators
     * @return Vector of actuator IDs that have failed
     */
    std::vector<std::string> getFailedActuators() const;

    /**
     * @brief Perform self-test on all actuators
     * @return Status code (OK if all pass, FAILURE if any fail)
     */
    StatusCode performSelfTest();

    /**
     * @brief Enable or disable a specific actuator
     * @param actuator_id Actuator identifier
     * @param enable true to enable, false to disable
     * @return Status code
     */
    StatusCode setActuatorEnabled(const std::string& actuator_id, bool enable);

    /**
     * @brief Get current actuator commands (for logging/debugging)
     * @return Vector of extended actuator commands
     */
    std::vector<ExtendedActuatorCommand> getCurrentCommands() const;

    /**
     * @brief Get health status of all actuators
     * @return Map of actuator ID to health status
     */
    std::map<std::string, ActuatorHealth> getActuatorHealthStatus() const;

    /**
     * @brief Get timing metrics for certification
     * @return Map of metric name to value (in milliseconds)
     */
    std::map<std::string, double> getTimingMetrics() const;

    /**
     * @brief Generate certification report
     * @return Detailed report for DO-178C compliance
     */
    std::string getCertificationReport() const;

    /**
     * @brief Get resolution metrics for PR-FCC-07 compliance verification
     * @return Resolution enforcement metrics
     */
    const ActuatorResolutionMetrics& getResolutionMetrics() const;

    /**
     * @brief Reset resolution metrics (for testing or new certification period)
     */
    void resetResolutionMetrics();

    /**
     * @brief Get the actuator command resolution in degrees
     * @return Command resolution (0.1 degrees per PR-FCC-07)
     */
    static constexpr double getCommandResolution() { return ACTUATOR_COMMAND_RESOLUTION_DEG; }

    static constexpr double getFailoverTransientLimit() {
        return PHYSICAL_FAILOVER_TRANSIENT_LIMIT_DEG;
    }

    const PhysicalFailoverTransientMetrics& getFailoverTransientMetrics() const;

    void resetFailoverTransientMetrics();

    /**
     * @brief Reset all actuators to neutral position
     * @return Status code
     */
    StatusCode resetToNeutral();

    /**
     * @brief Emergency shutdown - disable all actuators
     * @return Status code
     */
    StatusCode emergencyShutdown();

private:
    StatusCode sendCommandsInternal(const ControlSurfaceDeflections& deflections,
                                    bool failover_command);

    Degrees limitFailoverDeflection(ControlSurfaceType surface_type,
                                    Degrees requested_deflection,
                                    Degrees& reference_position,
                                    bool& constrained);

    /**
     * @brief Convert surface deflection angle to actuator command
     * @param surface_type Surface type
     * @param deflection_deg Deflection angle in degrees
     * @return Actuator command structure
     *
     * PR-FCC-07: Commands are quantized to 0.1 degree resolution
     */
    ActuatorCommand createActuatorCommand(ControlSurfaceType surface_type,
                                         Degrees deflection_deg);

    /**
     * @brief Quantize deflection angle to command resolution per PR-FCC-07
     * @param deflection_deg Raw deflection angle in degrees
     * @return Quantized deflection angle (multiple of 0.1 degrees)
     *
     * This method ensures all actuator position commands maintain the
     * minimum resolution of 0.1 degrees as required by PR-FCC-07.
     * Uses banker's rounding (round half to even) to minimize cumulative
     * bias in quantization.
     */
    Degrees quantizeToResolution(Degrees deflection_deg);

    /**
     * @brief Send command to a single actuator with error handling
     * @param actuator Actuator interface
     * @param command Actuator command
     * @param surface_type Surface type for logging
     * @return Status code
     */
    StatusCode sendCommandToActuator(std::shared_ptr<ActuatorInterface> actuator,
                                     const ActuatorCommand& command,
                                     ControlSurfaceType surface_type);

    /**
     * @brief Handle redundant actuator voting
     * @param bindings Actuator bindings for a surface
     * @return Consolidated feedback
     */
    AggregatedActuatorFeedback consolidateFeedback(
        const std::vector<std::shared_ptr<ActuatorInterface>>& actuators,
        ControlSurfaceType surface_type) const;

    /**
     * @brief Check actuator health and update status
     * @param actuator Actuator to check
     * @return true if actuator is healthy
     */
    bool checkActuatorHealth(std::shared_ptr<ActuatorInterface> actuator);

    /**
     * @brief Convert surface type to string for logging
     * @param type Surface type
     * @return String representation
     */
    std::string surfaceTypeToString(ControlSurfaceType type) const;

    /**
     * @brief Get actuator configuration limits for a surface type
     * @param type Surface type
     * @return Actuator configuration
     */
    ActuatorConfig getDefaultActuatorConfig(ControlSurfaceType type) const;

    // Actuator bindings
    std::map<ControlSurfaceType, std::vector<std::shared_ptr<ActuatorInterface>>> actuator_map_;

    // Last commanded positions for each surface
    std::map<ControlSurfaceType, Degrees> last_commanded_positions_;

    bool failover_transient_active_ = false;

    // Current commands for logging
    mutable std::vector<ExtendedActuatorCommand> current_commands_;

    // Actuator health tracking
    std::map<std::string, ActuatorHealth> actuator_health_;

    // Last health poll for each actuator path
    std::map<std::string, TimePoint> last_health_check_times_;

    // Registration metadata used to preserve path redundancy during initialization
    std::map<const ActuatorInterface*, bool> actuator_redundancy_flags_;

    // Timing metrics
    mutable std::map<std::string, double> timing_metrics_;

    // Initialization flag
    bool initialized_;

    // Certification metrics
    mutable size_t total_commands_sent_;
    mutable size_t failed_commands_;
    mutable size_t actuator_failures_;
    mutable TimePoint last_command_time_;

    // PR-FCC-07: Resolution enforcement metrics
    mutable ActuatorResolutionMetrics resolution_metrics_;

    mutable PhysicalFailoverTransientMetrics failover_transient_metrics_;
};

/**
 * @brief Factory for creating standard actuator manager configurations
 */
class ControlSurfaceActuatorManagerFactory {
public:
    /**
     * @brief Create an actuator manager with simulated actuators for testing
     * @return Configured actuator manager
     */
    static std::unique_ptr<ControlSurfaceActuatorManager> createSimulatedConfiguration();

    /**
     * @brief Create an actuator manager with CAN-FD actuators
     * @param can_device CAN device identifier
     * @return Configured actuator manager
     */
    static std::unique_ptr<ControlSurfaceActuatorManager> createCANFDConfiguration(
        const std::string& can_device);

    /**
     * @brief Create an actuator manager with redundant actuators
     * @param primary_device Primary bus device
     * @param redundant_device Redundant bus device
     * @return Configured actuator manager with redundancy
     */
    static std::unique_ptr<ControlSurfaceActuatorManager> createRedundantConfiguration(
        const std::string& primary_device,
        const std::string& redundant_device);
};

} // namespace ap

#endif // CONTROL_SURFACE_ACTUATOR_MANAGER_H
