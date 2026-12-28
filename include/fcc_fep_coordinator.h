#ifndef FCC_FEP_COORDINATOR_H
#define FCC_FEP_COORDINATOR_H

#include "cross_system_coordination_framework.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <memory>

namespace ap {

/**
 * @brief FCC-FEP coordination state tracking
 */
struct FCCFEPCoordinationState {
    bool fep_override_active;
    double fep_command_authority;  // 0.0 to 1.0
    double fcc_command_authority;  // 0.0 to 1.0
    ProtectionStatus active_protection;
    std::chrono::steady_clock::time_point override_start_time;
    std::chrono::milliseconds override_duration;
    std::vector<LimitType> violated_limits;
    ControlCommands fcc_commanded;
    ControlCommands fep_commanded;
    ControlCommands blended_output;
};

/**
 * @brief FCC Coordinator implementation for cross-system coordination
 *
 * Implements the ISystemCoordinator interface for the Flight Control Computer
 * to participate in the cross-system coordination framework.
 */
class FCCCoordinator : public ISystemCoordinator {
public:
    explicit FCCCoordinator(std::shared_ptr<FlightControlComputer> fcc);

    std::string getSystemId() const override { return "FCC"; }

    CoordinationPriority getCurrentPriority() const override;

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override;

    std::map<std::string, double> getCoordinationState() const override;

    bool canYieldAuthority(const std::string& to_system, double percentage) const override;

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(20); // FCC 20ms cycle time
    }

private:
    std::weak_ptr<FlightControlComputer> fcc_;
    mutable std::mutex state_mutex_;
};

/**
 * @brief FEP Coordinator implementation for cross-system coordination
 *
 * Implements the ISystemCoordinator interface for the Flight Envelope Protection
 * to participate in the cross-system coordination framework.
 */
class FEPCoordinator : public ISystemCoordinator {
public:
    explicit FEPCoordinator(std::shared_ptr<FlightEnvelopeProtection> fep);

    std::string getSystemId() const override { return "FEP"; }

    CoordinationPriority getCurrentPriority() const override;

    CoordinationResult processCoordinationRequest(const CoordinationRequest& request) override;

    std::map<std::string, double> getCoordinationState() const override;

    bool canYieldAuthority(const std::string& to_system, double percentage) const override;

    std::chrono::milliseconds getTimingConstraints() const override {
        return std::chrono::milliseconds(200); // FEP 200ms intervention requirement
    }

private:
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    mutable std::mutex state_mutex_;
};

/**
 * @brief FCC-FEP Coordination Module
 *
 * Manages the specific coordination between Flight Control Computer and
 * Flight Envelope Protection system, ensuring smooth command blending
 * and proper override behavior per DO-178C requirements.
 *
 * Key features:
 * - Gradual command blending during FEP intervention
 * - Authority transfer management
 * - Timing validation (FEP must override within 200ms)
 * - Hysteresis to prevent oscillation
 * - Performance metrics for certification
 *
 * DAL: A (critical for flight safety)
 */
class FCCFEPCoordinationModule {
public:
    /**
     * @brief Configuration for FCC-FEP coordination
     */
    struct Configuration {
        double blend_time_constant_ms = 500.0;     // Time constant for command blending
        double min_fcc_authority = 0.1;            // Minimum FCC authority during FEP override
        double fep_activation_threshold = 0.95;    // Threshold for FEP activation (% of limit)
        double fep_deactivation_threshold = 0.85;  // Threshold for FEP deactivation (hysteresis)
        bool enable_predictive_blending = true;    // Enable predictive command blending
        bool enable_smooth_transitions = true;     // Enable smooth authority transitions
    };

    /**
     * @brief Constructor
     * @param fcc Flight Control Computer
     * @param fep Flight Envelope Protection
     * @param framework Cross-system coordination framework
     * @param config Configuration
     */
    FCCFEPCoordinationModule(
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<CrossSystemCoordinationFramework> framework,
        const Configuration& config);

    FCCFEPCoordinationModule(
        std::shared_ptr<FlightControlComputer> fcc,
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<CrossSystemCoordinationFramework> framework);

    /**
     * @brief Initialize the coordination module
     * @return Status code
     */
    StatusCode initialize();

    /**
     * @brief Coordinate FCC and FEP commands
     * @param fcc_commands Commands from FCC
     * @param state Current aircraft state
     * @return Coordinated commands
     */
    ControlCommands coordinate(
        const ControlCommands& fcc_commands,
        const AircraftState& state,
        FEPCommandDecision* decision = nullptr);

    ControlCommands coordinateEvaluated(
        const ControlCommands& fcc_commands,
        const AircraftState& state,
        const FEPCommandDecision& decision);

    /**
     * @brief Get current coordination state
     * @return Current FCC-FEP coordination state
     */
    FCCFEPCoordinationState getCurrentState() const;

    /**
     * @brief Check if FEP override is active
     * @return true if FEP is overriding FCC
     */
    bool isFEPOverrideActive() const;

    /**
     * @brief Get FEP command authority
     * @return Authority factor (0.0 to 1.0)
     */
    double getFEPAuthority() const;

    /**
     * @brief Get performance metrics
     * @return Map of metric name to value
     */
    std::map<std::string, double> getMetrics() const;

    /**
     * @brief Generate coordination report
     * @return Detailed report string
     */
    std::string generateReport() const;

    /**
     * @brief Enable/disable coordination
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);
    bool isConfiguredFor(const FlightEnvelopeProtection* fep) const;

private:
    /**
     * @brief Calculate blended commands
     * @param fcc_cmds FCC commands
     * @param fep_cmds FEP commands
     * @param blend_factor Blend factor (0=FCC, 1=FEP)
     * @return Blended commands
     */
    ControlCommands blendCommands(
        const ControlCommands& fcc_cmds,
        const ControlCommands& fep_cmds,
        double blend_factor);

    void updateAuthorityAllocation(const ProtectionStatus& fep_status,
                                   const std::vector<EnvelopeLimit>& limits);

    ControlCommands coordinateEvaluatedUnlocked(
        const ControlCommands& fcc_commands,
        const AircraftState& state,
        const FEPCommandDecision& decision,
        std::chrono::steady_clock::time_point start_time);

    /**
     * @brief Apply smooth transitions
     * @param target_authority Target authority level
     * @param current_authority Current authority level
     * @param dt Time step
     * @return Smoothed authority level
     */
    double applySmoothTransition(
        double target_authority,
        double current_authority,
        double dt);

    /**
     * @brief Validate coordination timing
     * @param start_time Start time of coordination
     * @return true if timing is valid
     */
    bool validateTiming(std::chrono::steady_clock::time_point start_time);

    /**
     * @brief Update performance metrics
     * @param coord_state Current coordination state
     */
    void updateMetrics(const FCCFEPCoordinationState& coord_state);

    // Components
    std::weak_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<CrossSystemCoordinationFramework> framework_;
    std::shared_ptr<FCCCoordinator> fcc_coordinator_;
    std::shared_ptr<FEPCoordinator> fep_coordinator_;

    // Configuration
    Configuration config_;
    bool enabled_;

    // State
    FCCFEPCoordinationState current_state_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point last_transition_time_{};

    // Performance tracking
    struct Metrics {
        size_t total_coordinations;
        size_t fep_overrides;
        size_t timing_violations;
        double average_blend_time_ms;
        double max_blend_time_ms;
        double average_override_duration_ms;
        size_t authority_oscillations;
    } metrics_;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create FCC-FEP coordination module
 */
std::unique_ptr<FCCFEPCoordinationModule> createFCCFEPCoordinator(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const FCCFEPCoordinationModule::Configuration& config);

std::unique_ptr<FCCFEPCoordinationModule> createFCCFEPCoordinator(
    std::shared_ptr<FlightControlComputer> fcc,
    std::shared_ptr<FlightEnvelopeProtection> fep,
    std::shared_ptr<CrossSystemCoordinationFramework> framework);

} // namespace ap

#endif // FCC_FEP_COORDINATOR_H
