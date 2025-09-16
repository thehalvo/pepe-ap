#ifndef CROSS_SYSTEM_COORDINATION_FRAMEWORK_H
#define CROSS_SYSTEM_COORDINATION_FRAMEWORK_H

#include <memory>
#include <vector>
#include <map>
#include <chrono>
#include <functional>
#include <string>
#include <mutex>
#include <atomic>

#include "ap_types.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "autopilot_flight_director_mode_manager.h"
#include "sensor_fusion_interface.h"
#include "certification.h"

namespace ap {

/**
 * @brief Coordination priority levels for resolving conflicts
 */
enum class CoordinationPriority {
    CRITICAL_SAFETY = 0,      // Highest priority - immediate safety concerns
    ENVELOPE_PROTECTION = 1,  // Flight envelope protection
    STALL_PROTECTION = 2,     // Stall protection specific
    MODE_MANAGEMENT = 3,      // Autopilot mode requirements
    OPTIMIZATION = 4          // Performance optimization (lowest priority)
};

/**
 * @brief Types of coordination events
 */
enum class CoordinationEventType {
    COMMAND_ARBITRATION,      // Arbitrating between conflicting commands
    SENSOR_DATA_FUSION,       // Coordinating sensor data interpretation
    MODE_TRANSITION,          // Managing mode transition coordination
    PROTECTION_ACTIVATION,    // Protection system activation coordination
    PRIORITY_RESOLUTION,      // Resolving priority conflicts
    TIMING_SYNCHRONIZATION    // Synchronizing timing between systems
};

/**
 * @brief Coordination state between systems
 */
struct CoordinationState {
    bool active;
    CoordinationEventType type;
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point last_update;
    std::vector<std::string> participating_systems;
    CoordinationPriority current_priority;
    std::string description;
};

/**
 * @brief Result of coordination between systems
 */
struct CoordinationResult {
    bool success;
    ControlCommands coordinated_commands;
    std::map<std::string, double> authority_allocation; // System -> authority percentage
    std::vector<std::string> active_protections;
    std::chrono::microseconds coordination_latency;
    std::string resolution_strategy;
};

/**
 * @brief Sensor coordination data structure
 */
struct SensorCoordinationData {
    std::string sensor_type;
    std::map<std::string, double> system_readings; // System -> sensor value
    double arbitrated_value;
    double confidence_level;
    std::string arbitration_method;
    std::chrono::steady_clock::time_point timestamp;
};

/**
 * @brief Cross-system coordination request
 */
struct CoordinationRequest {
    std::string requesting_system;
    CoordinationEventType event_type;
    CoordinationPriority priority;
    ControlCommands requested_commands;
    std::map<std::string, double> sensor_data;
    std::chrono::milliseconds max_response_time;
    std::string context;
};

/**
 * @brief Base interface for system coordinators
 *
 * This interface must be implemented by each system that participates
 * in cross-system coordination (FCC, FEP, SPS, AFD, etc.)
 */
class ISystemCoordinator {
public:
    virtual ~ISystemCoordinator() = default;

    /**
     * @brief Get the system identifier
     * @return System identifier string
     */
    virtual std::string getSystemId() const = 0;

    /**
     * @brief Get current system priority based on state
     * @return Current coordination priority
     */
    virtual CoordinationPriority getCurrentPriority() const = 0;

    /**
     * @brief Process coordination request from another system
     * @param request Coordination request
     * @return Coordination result
     */
    virtual CoordinationResult processCoordinationRequest(const CoordinationRequest& request) = 0;

    /**
     * @brief Get current system state for coordination
     * @return Map of state variables
     */
    virtual std::map<std::string, double> getCoordinationState() const = 0;

    /**
     * @brief Check if system can yield authority
     * @param to_system System requesting authority
     * @param percentage Percentage of authority requested
     * @return true if can yield, false otherwise
     */
    virtual bool canYieldAuthority(const std::string& to_system, double percentage) const = 0;

    /**
     * @brief Get timing constraints for this system
     * @return Maximum allowable coordination latency in milliseconds
     */
    virtual std::chrono::milliseconds getTimingConstraints() const = 0;
};

/**
 * @brief Cross-System Coordination Framework
 *
 * Central coordinator that manages real-time coordination between
 * FCC, FEP, SPS, AFD, and sensor systems to ensure coherent and
 * safe operation while meeting DO-178C timing requirements.
 *
 * Key responsibilities:
 * - Command arbitration between conflicting systems
 * - Sensor data fusion and distribution
 * - Priority-based conflict resolution
 * - Timing synchronization and validation
 * - Certification compliance tracking
 *
 * DAL: A (critical for system integration)
 */
class CrossSystemCoordinationFramework {
public:
    /**
     * @brief Configuration for the coordination framework
     */
    struct Configuration {
        std::chrono::milliseconds max_coordination_latency{40}; // DO-178C requirement
        bool enable_predictive_coordination{true};
        bool enable_timing_validation{true};
        bool enable_certification_tracking{true};
        double min_authority_threshold{0.1}; // Minimum 10% authority
    };

    /**
     * @brief Constructor
     * @param config Framework configuration
     */
    explicit CrossSystemCoordinationFramework(const Configuration& config = Configuration{});

    ~CrossSystemCoordinationFramework() = default;

    /**
     * @brief Register a system for coordination
     * @param coordinator System coordinator implementation
     * @return Status code
     */
    StatusCode registerSystem(std::shared_ptr<ISystemCoordinator> coordinator);

    /**
     * @brief Coordinate control commands across all systems
     * @param base_commands Base commands (typically from FCC)
     * @param state Current aircraft state
     * @return Coordinated result
     */
    CoordinationResult coordinateCommands(
        const ControlCommands& base_commands,
        const AircraftState& state);

    /**
     * @brief Coordinate sensor data across systems
     * @param sensor_type Type of sensor data
     * @param readings Map of system -> sensor reading
     * @return Coordinated sensor data
     */
    SensorCoordinationData coordinateSensorData(
        const std::string& sensor_type,
        const std::map<std::string, double>& readings);

    /**
     * @brief Notify framework of mode transition
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param initiating_system System initiating transition
     * @return Status code
     */
    StatusCode notifyModeTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& initiating_system);

    /**
     * @brief Get current coordination state
     * @return Current coordination state
     */
    CoordinationState getCurrentState() const;

    /**
     * @brief Get coordination history
     * @return Vector of past coordination states
     */
    std::vector<CoordinationState> getCoordinationHistory() const;

    /**
     * @brief Check if framework meets timing requirements
     * @return true if all timing requirements are met
     */
    bool meetsTimingRequirements() const;

    /**
     * @brief Get performance metrics
     * @return Map of metric name -> value
     */
    std::map<std::string, double> getPerformanceMetrics() const;

    /**
     * @brief Generate coordination report for certification
     * @return Detailed coordination report
     */
    std::string generateCoordinationReport() const;

    /**
     * @brief Enable/disable specific coordination
     * @param system_id System identifier
     * @param enabled true to enable, false to disable
     */
    void setSystemCoordinationEnabled(const std::string& system_id, bool enabled);

    /**
     * @brief Set coordination strategy
     * @param strategy Strategy identifier
     */
    void setCoordinationStrategy(const std::string& strategy);

    /**
     * @brief Register callback for coordination events
     * @param callback Callback function
     */
    void registerCoordinationCallback(
        std::function<void(const CoordinationState&)> callback);

private:
    /**
     * @brief Arbitrate between conflicting commands
     * @param requests Vector of coordination requests
     * @param state Current aircraft state
     * @return Arbitrated commands
     */
    ControlCommands arbitrateCommands(
        const std::vector<CoordinationRequest>& requests,
        const AircraftState& state);

    /**
     * @brief Apply priority-based resolution
     * @param conflicts Detected conflicts
     * @return Resolution result
     */
    CoordinationResult applyPriorityResolution(
        const std::vector<std::pair<std::string, CoordinationRequest>>& conflicts);

    /**
     * @brief Fuse sensor data using configured method
     * @param readings Sensor readings from different systems
     * @param method Fusion method to use
     * @return Fused sensor value and confidence
     */
    std::pair<double, double> fuseSensorData(
        const std::map<std::string, double>& readings,
        const std::string& method);

    /**
     * @brief Validate timing constraints
     * @param start_time Coordination start time
     * @return true if timing is valid
     */
    bool validateTiming(std::chrono::steady_clock::time_point start_time) const;

    /**
     * @brief Update performance metrics
     * @param result Coordination result
     */
    void updateMetrics(const CoordinationResult& result);

    /**
     * @brief Record coordination event
     * @param state Coordination state to record
     */
    void recordCoordinationEvent(const CoordinationState& state);

    /**
     * @brief Detect conflicts between systems
     * @param requests Current requests
     * @return Vector of detected conflicts
     */
    std::vector<std::pair<std::string, std::string>> detectConflicts(
        const std::map<std::string, CoordinationRequest>& requests);

    /**
     * @brief Calculate authority distribution
     * @param priorities System priorities
     * @param conflicts Active conflicts
     * @return Authority distribution map
     */
    std::map<std::string, double> calculateAuthorityDistribution(
        const std::map<std::string, CoordinationPriority>& priorities,
        const std::vector<std::pair<std::string, std::string>>& conflicts);

    /**
     * @brief Apply predictive coordination if enabled
     * @param state Current aircraft state
     * @param commands Current commands
     * @return Predictively adjusted commands
     */
    ControlCommands applyPredictiveCoordination(
        const AircraftState& state,
        const ControlCommands& commands);

    // Configuration
    Configuration config_;
    std::string coordination_strategy_;

    // Registered systems
    std::map<std::string, std::shared_ptr<ISystemCoordinator>> systems_;
    std::map<std::string, bool> system_enabled_;

    // Current state
    CoordinationState current_state_;
    std::vector<CoordinationState> coordination_history_;
    std::atomic<bool> coordination_active_;

    // Performance tracking
    std::map<std::string, double> performance_metrics_;
    std::chrono::steady_clock::time_point last_coordination_time_;
    size_t total_coordinations_;
    size_t timing_violations_;

    // Sensor fusion state
    std::map<std::string, SensorCoordinationData> latest_sensor_data_;

    // Callbacks
    std::vector<std::function<void(const CoordinationState&)>> callbacks_;

    // Thread safety
    mutable std::mutex mutex_;

    // Certification tracking
    struct CertificationData {
        size_t total_arbitrations;
        size_t successful_arbitrations;
        size_t timing_compliant_arbitrations;
        std::map<std::string, size_t> system_yields;
        std::map<CoordinationPriority, size_t> priority_activations;
        double average_latency_ms;
        double max_latency_ms;
    } cert_data_;
};

/**
 * @brief Factory to create coordination framework
 * @param config Configuration
 * @return Unique pointer to framework
 */
std::unique_ptr<CrossSystemCoordinationFramework> createCoordinationFramework(
    const CrossSystemCoordinationFramework::Configuration& config =
        CrossSystemCoordinationFramework::Configuration{});

} // namespace ap

#endif // CROSS_SYSTEM_COORDINATION_FRAMEWORK_H