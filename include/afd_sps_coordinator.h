#ifndef AFD_SPS_COORDINATOR_H
#define AFD_SPS_COORDINATOR_H

#include "cross_system_coordination_framework.h"
#include "autopilot_flight_director.h"
#include "stall_protection.h"
#include <memory>
#include <chrono>

namespace ap {

/**
 * @brief AFD-SPS coordination state
 */
struct AFDSPSCoordinationState {
    bool stall_protection_active;
    StallProtectionState sps_state;
    AutopilotMode current_mode;
    AutopilotMode degraded_mode;
    bool mode_degradation_active;
    double sps_command_authority;
    double afd_command_authority;
    std::chrono::steady_clock::time_point coordination_start_time;
    std::vector<std::string> coordination_actions;
    bool pilot_override_detected;
    bool sps_update_failed{false};
};

/**
 * @brief AFD Mode Manager Coordinator
 */
class AFDCoordinator : public ISystemCoordinator {
public:
    explicit AFDCoordinator(std::shared_ptr<AutopilotFlightDirector> afd);

    std::string getSystemId() const override { return "AFD"; }

    CoordinationPriority getCurrentPriority() const override;

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override;

    std::map<std::string, double> getCoordinationState() const override;

    bool canYieldAuthority(const std::string& to_system, double percentage) const override;

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(1000); // AFD 1s mode transition
    }

private:
    std::shared_ptr<AutopilotFlightDirector> afd_;
    mutable std::mutex state_mutex_;
};

/**
 * @brief SPS Coordinator
 */
class SPSCoordinator : public ISystemCoordinator {
public:
    explicit SPSCoordinator(std::shared_ptr<StallProtectionSystem> sps);

    std::string getSystemId() const override { return "SPS"; }

    CoordinationPriority getCurrentPriority() const override;

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override;

    std::map<std::string, double> getCoordinationState() const override;

    bool canYieldAuthority(const std::string& to_system, double percentage) const override;

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(1000); // SPS 1s pusher activation
    }

private:
    std::shared_ptr<StallProtectionSystem> sps_;
    mutable std::mutex state_mutex_;
};

/**
 * @brief Mode degradation strategy for stall protection
 */
struct ModeDegradationStrategy {
    AutopilotMode from_mode;
    AutopilotMode to_mode;
    StallProtectionState trigger_state;
    std::string reason;
    bool requires_pilot_action;
    std::chrono::milliseconds max_transition_time;
};

/**
 * @brief AFD-SPS Coordination Module
 *
 * Manages coordination between Autopilot Flight Director Mode Manager
 * and Stall Protection System to ensure safe mode transitions and
 * appropriate mode degradation during stall conditions.
 *
 * Key features:
 * - Automatic mode degradation during stall approach
 * - Coordinated disengagement when stick pusher activates
 * - Mode transition validation for stall safety
 * - Pilot override detection and response
 * - Performance metrics for certification
 *
 * DAL: A (critical for stall safety)
 */
class AFDSPSCoordinationModule {
public:
    /**
     * @brief Configuration
     */
    struct Configuration {
        bool enable_auto_mode_degradation = true;
        bool enable_pusher_disengagement = true;
        double stall_margin_for_degradation = 5.0; // knots above stall
        double recovery_margin = 10.0; // knots above stall for recovery
        std::chrono::milliseconds mode_transition_timeout{2000};
        bool enable_predictive_degradation = true;
    };

    /**
     * @brief Constructor
     * @param afd Autopilot Flight Director Mode Manager
     * @param sps Stall Protection System
     * @param framework Cross-system coordination framework
     * @param config Configuration
     */
    AFDSPSCoordinationModule(
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<StallProtectionSystem> sps,
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        const Configuration& config);

    AFDSPSCoordinationModule(
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<StallProtectionSystem> sps,
        std::shared_ptr<CrossSystemCoordinationFramework> framework);

    /**
     * @brief Initialize the coordination module
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Coordinate AFD and SPS
     * @param state Current aircraft state
     * @return Status code
     */
    StatusCode coordinate(const AircraftState& state);
    void invalidateSPSUpdate();

    /**
     * @brief Get current coordination state
     * @return Current state
     */
    AFDSPSCoordinationState getCurrentState() const;

    /**
     * @brief Check if mode degradation is active
     * @return true if degraded
     */
    bool isModeDegradationActive() const;

    /**
     * @brief Get recommended mode for current conditions
     * @param state Current aircraft state
     * @return Recommended autopilot mode
     */
    AutopilotMode getRecommendedMode(const AircraftState& state) const;

    /**
     * @brief Register mode degradation strategy
     * @param strategy Degradation strategy
     */
    void registerDegradationStrategy(const ModeDegradationStrategy& strategy);

    /**
     * @brief Get performance metrics
     * @return Map of metrics
     */
    std::map<std::string, double> getMetrics() const;

    /**
     * @brief Generate coordination report
     * @return Report string
     */
    std::string generateReport() const;

    /**
     * @brief Enable/disable coordination
     * @param enabled true to enable
     */
    void setEnabled(bool enabled) { enabled_ = enabled; }

private:
    /**
     * @brief Check if mode degradation is needed
     * @param state Aircraft state
     * @param sps_state SPS state
     * @return true if degradation needed
     */
    bool shouldDegradeMode(const AircraftState& state, StallProtectionState sps_state);

    /**
     * @brief Execute mode degradation
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @param reason Reason for degradation
     * @return Status code
     */
    StatusCode executeModeDegradation(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const std::string& reason);

    /**
     * @brief Handle stick pusher activation
     * @param state Aircraft state
     * @return Status code
     */
    StatusCode handleStickPusherActivation(const AircraftState& state);

    /**
     * @brief Validate mode transition for stall safety
     * @param from_mode Source mode
     * @param to_mode Target mode
     * @param state Aircraft state
     * @return true if transition is safe
     */
    bool validateModeTransition(
        AutopilotMode from_mode,
        AutopilotMode to_mode,
        const AircraftState& state);

    /**
     * @brief Detect pilot override
     * @param state Aircraft state
     * @return true if pilot override detected
     */
    bool detectPilotOverride(const AircraftState& state);

    /**
     * @brief Update coordination metrics
     * @param coord_state Current coordination state
     */
    void updateMetrics(const AFDSPSCoordinationState& coord_state);

    /**
     * @brief Get degradation strategy for current conditions
     * @param current_mode Current mode
     * @param sps_state SPS state
     * @return Applicable strategy or nullptr
     */
    const ModeDegradationStrategy* getDegradationStrategy(
        AutopilotMode current_mode,
        StallProtectionState sps_state) const;

    // Components
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<StallProtectionSystem> sps_;
    std::shared_ptr<CrossSystemCoordinationFramework> framework_;
    std::shared_ptr<AFDCoordinator> afd_coordinator_;
    std::shared_ptr<SPSCoordinator> sps_coordinator_;

    // Configuration
    Configuration config_;
    bool enabled_;
    std::vector<ModeDegradationStrategy> degradation_strategies_;

    // State
    AFDSPSCoordinationState current_state_;
    bool afd_was_engaged_{false};
    std::chrono::steady_clock::time_point last_update_time_;
    AircraftState previous_state_;

    // Performance tracking
    struct Metrics {
        size_t total_coordinations;
        size_t mode_degradations;
        size_t pusher_disengagements;
        size_t pilot_overrides;
        size_t timing_violations;
        double average_degradation_time_ms;
        double average_recovery_time_ms;
        size_t false_degradations;
    } metrics_;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create AFD-SPS coordinator
 */
std::unique_ptr<AFDSPSCoordinationModule> createAFDSPSCoordinator(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const AFDSPSCoordinationModule::Configuration& config);

std::unique_ptr<AFDSPSCoordinationModule> createAFDSPSCoordinator(
    std::shared_ptr<AutopilotFlightDirector> afd,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<CrossSystemCoordinationFramework> framework);

/**
 * @brief Create default mode degradation strategies
 * @return Vector of strategies
 */
std::vector<ModeDegradationStrategy> createDefaultDegradationStrategies();

} // namespace ap

#endif // AFD_SPS_COORDINATOR_H
