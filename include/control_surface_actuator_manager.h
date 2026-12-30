#ifndef CONTROL_SURFACE_ACTUATOR_MANAGER_H
#define CONTROL_SURFACE_ACTUATOR_MANAGER_H

#include "ap_types.h"
#include "actuator_interface.h"
#include "control_surface_mixer.h"
#include "physical_failover.h"
#include <memory>
#include <map>
#include <mutex>
#include <optional>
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

struct ActuatorPathStatus {
    ControlSurfaceType surface;
    std::string actuator_id;
    bool operational = false;
    ActuatorStatus feedback;
    ActuatorHealth health = ActuatorHealth::UNKNOWN;
    Degrees commanded_position = 0.0;
};

struct ActuatorInventoryEntry {
    ControlSurfaceType surface;
    std::string actuator_id;
    bool identity_valid = false;
    std::optional<StatusCode> self_test_status;
    std::shared_ptr<const ActuatorInterface> actuator;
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
    size_t feedback_disagreements = 0;
    size_t missing_measurements = 0;
    size_t tracking_errors = 0;
    size_t measured_violations = 0;
    Degrees max_tracking_error_deg = 0.0;
    Degrees max_measured_displacement_deg = 0.0;
    Degrees max_cumulative_travel_deg = 0.0;
    bool all_steps_within_limit = true;

    void reset() {
        *this = {};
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

    std::vector<ActuatorInventoryEntry> getConfiguredActuatorInventory() const;
    static bool readHealthyFeedback(ActuatorInterface& actuator, ActuatorStatus& status);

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

    StatusCode sendFailoverCommands(const ControlSurfaceDeflections& deflections,
                                    const ControlSurfaceDeflections& last_accepted);

    // The last complete frame accepted on at least one path per configured surface.
    std::optional<ControlSurfaceDeflections> getLastAcceptedDeflections() const;
    bool tryGetLastAcceptedDeflections(std::optional<ControlSurfaceDeflections>& result,
                                       TimePoint deadline) const;

    // Includes partial deliveries for tracking error and rate calculations.
    std::optional<ControlSurfaceDeflections> getFailoverReference() const;

    // Borrow the predicate only for this call. A revoked command cannot resume mid frame.
    template<class Permit>
    StatusCode trySendCommands(const ControlSurfaceDeflections& deflections,
                               bool failover,
                               const ControlSurfaceDeflections* last_accepted,
                               const Permit& permit,
                               TimePoint* accepted_command_time = nullptr,
                               TimePoint deadline = TimePoint::max(),
                               failover::FeedbackExchange::Release release = {}) {
        if (accepted_command_time) *accepted_command_time = TimePoint{};
        SendPermit guard{&permit, [](const void* context) {
            return static_cast<bool>((*static_cast<const Permit*>(context))());
        }, accepted_command_time, deadline, release};
        return sendCommandsInternal(deflections, failover, last_accepted, &guard);
    }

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

    bool hasOperationalPathToEachSurface() const;
    std::vector<ActuatorPathStatus> inspectActuatorPaths() const;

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

    std::vector<ActuatorInventoryEntry> performSelfTests();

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
    ActuatorResolutionMetrics getResolutionMetrics() const;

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

    PhysicalFailoverTransientMetrics getFailoverTransientMetrics() const;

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
    struct SurfaceHistory {
        Degrees position = 0.0;
        TimePoint timestamp{};
        bool recovering = false;
        bool slewing = false;
        std::optional<failover::PositionRange> origin;
        failover::TransferWindow window;
        bool exceeded = false;
        bool disagreement = false;
        failover::TravelMonitor low_movement;
        failover::TravelMonitor high_movement;
    };

    struct PathHistory {
        TimePoint sample_time{};
        failover::TravelMonitor movement;
    };

    struct SurfaceDecision {
        Degrees target;
        Degrees reference;
        Degrees measured;
        bool constrained = false;
        const char* fault = nullptr;
    };

    struct SendPermit {
        const void* context;
        bool (*predicate)(const void*);
        TimePoint* accepted_command_time;
        TimePoint deadline;
        failover::FeedbackExchange::Release release;
        bool revoked = false;

        bool check() {
            if (!revoked) {
                revoked = std::chrono::steady_clock::now() >= deadline || !predicate(context);
            }
            return !revoked;
        }
    };

    bool independentPathsLocked(ControlSurfaceType surface_type) const;
    void invalidateCommands(const std::string* actuator_id = nullptr);
    std::vector<ActuatorInventoryEntry> performSelfTestsLocked();

    StatusCode sendCommandsInternal(const ControlSurfaceDeflections& deflections,
                                    bool failover_command,
                                    const ControlSurfaceDeflections* last_accepted = nullptr,
                                    SendPermit* permit = nullptr);

    using SurfaceActuators = std::vector<std::shared_ptr<ActuatorInterface>>;
    SurfaceDecision limitFailoverDeflection(
        SurfaceHistory& history, const SurfaceActuators& actuators,
        size_t begin, Degrees requested, TimePoint command_start,
        bool transfer, Degrees previous, TimePoint previous_time,
        const failover::SurfaceFeedback& feedback);

    /**
     * @brief Convert surface deflection angle to actuator command
     * @param position Rate reference for this surface
     * @param previous_time Time of the prior command
     * @param deflection_deg Deflection angle in degrees
     * @param timestamp Common time of the command frame
     * @return Actuator command structure
     *
     * PR-FCC-07: Commands are quantized to 0.1 degree resolution
     */
    ActuatorCommand createActuatorCommand(Degrees position,
                                         TimePoint previous_time,
                                         Degrees deflection_deg,
                                         TimePoint timestamp);

    /**
     * @brief Quantize deflection angle to command resolution per PR-FCC-07
     * @param deflection_deg Raw deflection angle in degrees
     * @return Quantized deflection angle (multiple of 0.1 degrees)
     *
     * This method ensures all actuator position commands maintain the
     * minimum resolution of 0.1 degrees as required by PR-FCC-07.
     * Ties are rounded away from zero.
     */
    Degrees quantizeToResolution(Degrees deflection_deg);

    /**
     * @brief Send command to a single actuator with error handling
     * @param actuator Actuator interface
     * @param command Actuator command
     * @param path Feedback sampled at the command boundary
     * @param permit Optional authority check before the driver call
     * @return Status code
     */
    StatusCode sendCommandToActuator(ActuatorInterface& actuator,
                                    const ActuatorCommand& command,
                                    ActuatorPathStatus& path,
                                    SendPermit* permit);

    void clearFeedbackSnapshot();
    static bool availableForEachSurface(const std::vector<ActuatorPathStatus>& paths);
    static void includeFeedback(AggregatedActuatorFeedback& feedback,
                                const ActuatorPathStatus& path);

    std::string surfaceTypeToString(ControlSurfaceType type) const;

    /**
     * @brief Get actuator configuration limits for a surface type
     * @param type Surface type
     * @return Actuator configuration
     */
    ActuatorConfig getDefaultActuatorConfig(ControlSurfaceType type) const;

    // Actuator bindings
    std::map<ControlSurfaceType, SurfaceActuators> actuator_map_;

    mutable std::mutex topology_mutex_;
    mutable std::mutex operation_mutex_;
    std::map<ControlSurfaceType, SurfaceHistory> delivery_history_;
    std::vector<PathHistory> path_history_;
    failover::FeedbackFrame measurements_{};
    std::vector<ExtendedActuatorCommand> pending_commands_;
    std::vector<ActuatorPathStatus> pending_feedback_;

    // Readers can inspect the completed frame while drivers process the next one.
    mutable std::mutex snapshot_mutex_;
    std::vector<ExtendedActuatorCommand> current_commands_;
    std::vector<ActuatorPathStatus> current_feedback_;
    TimePoint feedback_time_{};
    struct TransmissionMetrics {
        ActuatorResolutionMetrics resolution;
        PhysicalFailoverTransientMetrics failover;
        size_t total = 0;
        size_t failed = 0;
        size_t actuator_failures = 0;
        size_t degraded_surfaces = 0;
        double duration_ms = 0.0;

        std::map<std::string, double> asMap() const;
    };
    TransmissionMetrics published_metrics_;
    std::optional<ControlSurfaceDeflections> last_accepted_;
    std::optional<ControlSurfaceDeflections> failover_reference_;

    // Actuator health tracking
    std::map<std::string, ActuatorHealth> actuator_health_;

    // Registration metadata used to preserve path redundancy during initialization
    std::map<const ActuatorInterface*, bool> actuator_redundancy_flags_;

    // Initialization flag
    bool initialized_;

    // Certification metrics
    size_t total_commands_sent_;
    size_t failed_commands_;
    size_t actuator_failures_;

    // PR-FCC-07: Resolution enforcement metrics
    ActuatorResolutionMetrics resolution_metrics_;

    PhysicalFailoverTransientMetrics failover_transient_metrics_;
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
