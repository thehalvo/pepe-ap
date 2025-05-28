#include "autopilot_flight_director.h"
#include "fep_afd_coordination.h"
#include "logger.h"
#include <memory>

namespace ap {

/**
 * @brief Enhanced Autopilot Flight Director with integrated FEP coordination
 * 
 * This class demonstrates deep integration between AFD and FEP systems
 * with coordinated mode transitions and graceful degradation.
 * 
 * DAL: B (hazardous failure condition) with DAL A FEP integration
 */
class EnhancedAFDWithFEPIntegration : public AutopilotFlightDirector {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     * @param fep Flight envelope protection instance
     */
    explicit EnhancedAFDWithFEPIntegration(const AircraftConfiguration& config,
                                           std::shared_ptr<FlightEnvelopeProtection> fep)
        : AutopilotFlightDirector(config), aircraft_config_(config) {
        
        // Create FEP-AFD coordinator
        auto self_ptr = std::shared_ptr<AutopilotFlightDirector>(this, [](AutopilotFlightDirector*){});
        fep_coordinator_ = createFEPAFDCoordinator(fep, self_ptr);
        
        // Set up coordination callbacks
        setupCoordinationCallbacks();
    }
    
    ~EnhancedAFDWithFEPIntegration() override = default;
    
    /**
     * @brief Initialize the enhanced AFD with FEP integration
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override {
        // Initialize base AFD
        StatusCode status = AutopilotFlightDirector::initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize base AFD");
            return status;
        }
        
        // Initialize FEP coordinator
        status = fep_coordinator_->initialize();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Failed to initialize FEP coordinator");
            return status;
        }
        
        Logger::getInstance().log(LogLevel::INFO, "Enhanced AFD with FEP integration initialized successfully");
        return StatusCode::OK;
    }
    
    /**
     * @brief Process inputs with FEP coordination
     * @param state Current aircraft state
     * @param pilot_input Current pilot control inputs
     * @return Status code indicating success or failure
     */
    StatusCode processInputs(const AircraftState& state, const ControlCommands& pilot_input) override {
        // Process base AFD inputs first
        StatusCode status = AutopilotFlightDirector::processInputs(state, pilot_input);
        if (status != StatusCode::OK) {
            return status;
        }
        
        // Update FEP coordinator with current state
        status = fep_coordinator_->update(state);
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::WARNING, "FEP coordinator update failed");
        }
        
        // Check for mode transitions needed due to FEP interventions
        processCoordinatedModeTransitions(state, pilot_input);
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Generate control commands with FEP coordination
     * @param state Current aircraft state
     * @param pilot_input Current pilot inputs
     * @return Coordinated control commands
     */
    ControlCommands generateControlCommands(const AircraftState& state, 
                                          const ControlCommands& pilot_input) override {
        // Get base autopilot commands
        ControlCommands autopilot_commands = AutopilotFlightDirector::generateControlCommands(state, pilot_input);
        
        // Apply coordinated FEP protection
        return fep_coordinator_->applyCoordinatedProtection(autopilot_commands, getActiveMode(), pilot_input);
    }
    
    /**
     * @brief Engage mode with FEP coordination check
     * @param mode Mode to engage
     * @return Status code indicating success or failure
     */
    StatusCode engageMode(AutopilotMode mode) override {
        // Check if mode is compatible with current FEP state
        if (fep_coordinator_->isFEPInterventionActive()) {
            FEPInterventionEvent current_intervention = fep_coordinator_->getCurrentIntervention();
            
            // Determine if mode engagement is safe during intervention
            if (!isModeEngagementSafeDuringIntervention(mode, current_intervention)) {
                Logger::getInstance().log(LogLevel::WARNING,
                    "Mode engagement blocked due to active FEP intervention");
                return StatusCode::ERROR_INVALID_STATE;
            }
        }
        
        // Check if mode transition requires FEP coordination
        AutopilotMode current_mode = getActiveMode();
        if (requiresFEPCoordination(current_mode, mode)) {
            return performCoordinatedModeTransition(mode);
        }
        
        // Perform normal mode engagement
        return AutopilotFlightDirector::engageMode(mode);
    }
    
    /**
     * @brief Get FEP coordinator for direct access
     * @return Reference to FEP coordinator
     */
    FEPAFDCoordinator& getFEPCoordinator() {
        return *fep_coordinator_;
    }
    
    /**
     * @brief Check if system is operating within coordinated parameters
     * @return true if coordination is optimal, false if degraded
     */
    bool isCoordinationOptimal() const {
        return fep_coordinator_->meetsTimingRequirements() && !isInDegradedMode();
    }
    
    /**
     * @brief Get comprehensive coordination metrics
     * @return Map of all coordination and performance metrics
     */
    std::map<std::string, double> getComprehensiveMetrics() const {
        auto afd_metrics = getTimingMetrics();
        auto coordination_metrics = fep_coordinator_->getCoordinationMetrics();
        
        // Merge metrics
        std::map<std::string, double> comprehensive_metrics;
        
        // Add AFD metrics with prefix
        for (const auto& metric : afd_metrics) {
            comprehensive_metrics["afd_" + metric.first] = metric.second;
        }
        
        // Add coordination metrics with prefix
        for (const auto& metric : coordination_metrics) {
            comprehensive_metrics["coordination_" + metric.first] = metric.second;
        }
        
        // Add integration-specific metrics
        comprehensive_metrics["integration_active"] = fep_coordinator_->isCoordinationEnabled() ? 1.0 : 0.0;
        comprehensive_metrics["degraded_mode_active"] = isInDegradedMode() ? 1.0 : 0.0;
        comprehensive_metrics["fep_intervention_active"] = fep_coordinator_->isFEPInterventionActive() ? 1.0 : 0.0;
        
        return comprehensive_metrics;
    }
    
    /**
     * @brief Generate comprehensive integration report
     * @return String containing detailed integration status
     */
    std::string generateIntegrationReport() const {
        std::ostringstream report;
        
        report << "========== ENHANCED AFD-FEP INTEGRATION REPORT ==========\n\n";
        
        // AFD status
        report << "Autopilot Flight Director Status:\n";
        report << "  Active Mode: " << static_cast<int>(getActiveMode()) << "\n";
        report << "  Flight Phase: " << static_cast<int>(getCurrentFlightPhase()) << "\n";
        report << "  Pilot Override Active: " << (isPilotOverrideActive() ? "YES" : "NO") << "\n";
        report << "  Degraded Mode: " << (isInDegradedMode() ? "YES" : "NO") << "\n\n";
        
        // Coordination status
        report << "FEP-AFD Coordination Status:\n";
        report << "  Coordination Enabled: " << (fep_coordinator_->isCoordinationEnabled() ? "YES" : "NO") << "\n";
        report << "  FEP Intervention Active: " << (fep_coordinator_->isFEPInterventionActive() ? "YES" : "NO") << "\n";
        report << "  Timing Requirements Met: " << (fep_coordinator_->meetsTimingRequirements() ? "YES" : "NO") << "\n";
        report << "  Coordination Optimal: " << (isCoordinationOptimal() ? "YES" : "NO") << "\n\n";
        
        // Current intervention details
        if (fep_coordinator_->isFEPInterventionActive()) {
            FEPInterventionEvent intervention = fep_coordinator_->getCurrentIntervention();
            report << "Active FEP Intervention:\n";
            report << "  Event ID: " << intervention.event_id << "\n";
            report << "  Type: " << static_cast<int>(intervention.intervention_type) << "\n";
            report << "  Level: " << static_cast<int>(intervention.intervention_level) << "\n";
            report << "  Affected Mode: " << static_cast<int>(intervention.affected_mode) << "\n";
            report << "  Description: " << intervention.description << "\n\n";
        }
        
        // Performance metrics
        report << "Performance Metrics:\n";
        auto metrics = getComprehensiveMetrics();
        for (const auto& metric : metrics) {
            report << "  " << metric.first << ": " << metric.second << "\n";
        }
        report << "\n";
        
        // FEP coordinator detailed report
        report << fep_coordinator_->generateCoordinationReport();
        
        report << "\n========== END INTEGRATION REPORT ==========\n";
        
        return report.str();
    }
    
    /**
     * @brief Perform comprehensive integration self-test
     * @return Status code indicating test results
     */
    StatusCode performIntegrationSelfTest() {
        Logger::getInstance().log(LogLevel::INFO, "Performing comprehensive AFD-FEP integration self-test");
        
        // Test 1: Verify base AFD functionality
        StatusCode status = testBasicAFDFunctions();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Basic AFD function test failed");
            return status;
        }
        
        // Test 2: Verify FEP coordinator functionality
        status = testFEPCoordinatorFunctions();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "FEP coordinator test failed");
            return status;
        }
        
        // Test 3: Verify mode transition coordination
        status = testCoordinatedModeTransitions();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Coordinated mode transition test failed");
            return status;
        }
        
        // Test 4: Verify timing compliance
        status = testTimingCompliance();
        if (status != StatusCode::OK) {
            Logger::getInstance().log(LogLevel::ERROR, "Timing compliance test failed");
            return status;
        }
        
        Logger::getInstance().log(LogLevel::INFO, "Integration self-test passed successfully");
        return StatusCode::OK;
    }

private:
    /**
     * @brief Set up coordination callbacks for FEP-AFD communication
     */
    void setupCoordinationCallbacks() {
        // Set FEP intervention callback
        fep_coordinator_->setFEPInterventionCallback([this](const FEPInterventionEvent& event) {
            handleFEPIntervention(event);
        });
        
        // Set AFD coordination callback
        fep_coordinator_->setAFDCoordinationCallback([this](const FEPInterventionEvent& event) {
            return determineAFDResponse(event);
        });
    }
    
    /**
     * @brief Handle FEP intervention event
     * @param event FEP intervention event
     */
    void handleFEPIntervention(const FEPInterventionEvent& event) {
        Logger::getInstance().log(LogLevel::WARNING,
            "Handling FEP intervention: " + event.description +
            " affecting mode " + std::to_string(static_cast<int>(event.affected_mode)));
        
        // Update internal state
        last_fep_intervention_time_ = std::chrono::steady_clock::now();
        
        // Trigger mode-specific response if needed
        switch (event.intervention_level) {
            case FEPInterventionLevel::OVERRIDE:
                // Full override may require immediate mode change
                if (event.affected_mode == AutopilotMode::APPROACH) {
                    // Approach override typically means go-around
                    Logger::getInstance().log(LogLevel::CRITICAL, "Approach FEP override - executing go-around");
                    engageMode(AutopilotMode::GO_AROUND);
                }
                break;
                
            case FEPInterventionLevel::LIMITING:
                // Limiting intervention may require mode degradation
                degraded_mode_active_ = true;
                degraded_mode_reason_ = "FEP limiting intervention: " + event.description;
                break;
                
            default:
                // Warning and advisory levels don't require immediate action
                break;
        }
    }
    
    /**
     * @brief Determine AFD response to FEP intervention
     * @param event FEP intervention event
     * @return Coordination response
     */
    AFDCoordinationResponse determineAFDResponse(const FEPInterventionEvent& event) {
        // Mode-specific response logic
        switch (event.affected_mode) {
            case AutopilotMode::APPROACH:
                // Approach interventions are critical
                if (event.intervention_level >= FEPInterventionLevel::LIMITING) {
                    return AFDCoordinationResponse::EMERGENCY_MODE; // Go-around
                }
                return AFDCoordinationResponse::MAINTAIN_MODE;
                
            case AutopilotMode::CLIMB:
            case AutopilotMode::DESCENT:
                // Vertical mode interventions
                if (event.intervention_level >= FEPInterventionLevel::OVERRIDE) {
                    return AFDCoordinationResponse::DEGRADE_GRACEFULLY; // Switch to altitude hold
                }
                return AFDCoordinationResponse::MAINTAIN_MODE;
                
            case AutopilotMode::HEADING_HOLD:
            case AutopilotMode::ALTITUDE_HOLD:
                // Basic modes can usually continue with FEP protection
                if (event.intervention_level >= FEPInterventionLevel::OVERRIDE) {
                    return AFDCoordinationResponse::DEGRADE_GRACEFULLY;
                }
                return AFDCoordinationResponse::MAINTAIN_MODE;
                
            case AutopilotMode::GO_AROUND:
                // Go-around is already emergency mode, maintain unless critical
                if (event.intervention_level >= FEPInterventionLevel::OVERRIDE) {
                    return AFDCoordinationResponse::DISENGAGE; // Let pilot take control
                }
                return AFDCoordinationResponse::MAINTAIN_MODE;
                
            default:
                return AFDCoordinationResponse::MAINTAIN_MODE;
        }
    }
    
    /**
     * @brief Process coordinated mode transitions based on flight state
     * @param state Current aircraft state
     * @param pilot_input Current pilot inputs
     */
    void processCoordinatedModeTransitions(const AircraftState& state, const ControlCommands& pilot_input) {
        // Check for automatic mode transitions that require FEP coordination
        AutopilotMode current_mode = getActiveMode();
        
        // Example: If in degraded mode, check if we can recover
        if (degraded_mode_active_) {
            // Check if conditions have improved
            if (!fep_coordinator_->isFEPInterventionActive()) {
                // FEP intervention cleared, check if we can restore normal mode
                auto time_since_intervention = std::chrono::steady_clock::now() - last_fep_intervention_time_;
                if (time_since_intervention > std::chrono::seconds(5)) {
                    // Clear degraded mode after 5 seconds of normal operation
                    degraded_mode_active_ = false;
                    degraded_mode_reason_.clear();
                    Logger::getInstance().log(LogLevel::INFO, "Degraded mode cleared - normal operation restored");
                }
            }
        }
    }
    
    /**
     * @brief Check if mode engagement is safe during FEP intervention
     * @param mode Mode to engage
     * @param intervention Current FEP intervention
     * @return true if safe to engage, false otherwise
     */
    bool isModeEngagementSafeDuringIntervention(AutopilotMode mode, const FEPInterventionEvent& intervention) const {
        // Never allow mode changes during critical interventions
        if (intervention.intervention_level >= FEPInterventionLevel::OVERRIDE) {
            return false;
        }
        
        // Mode-specific safety checks
        switch (intervention.intervention_type) {
            case FEPInterventionType::AIRSPEED_LOW:
            case FEPInterventionType::AIRSPEED_HIGH:
                // Airspeed interventions may affect all modes
                return mode == AutopilotMode::NONE || mode == AutopilotMode::GO_AROUND;
                
            case FEPInterventionType::AOA_HIGH:
                // High AoA intervention affects pitch modes
                return mode != AutopilotMode::CLIMB && mode != AutopilotMode::APPROACH;
                
            case FEPInterventionType::BANK_ANGLE_HIGH:
                // Bank angle intervention affects lateral modes
                return mode != AutopilotMode::HEADING_HOLD;
                
            default:
                // Conservative approach - allow only emergency modes
                return mode == AutopilotMode::NONE || mode == AutopilotMode::GO_AROUND;
        }
    }
    
    /**
     * @brief Check if mode transition requires FEP coordination
     * @param from_mode Current mode
     * @param to_mode Target mode
     * @return true if coordination required, false otherwise
     */
    bool requiresFEPCoordination(AutopilotMode from_mode, AutopilotMode to_mode) const {
        // Critical mode transitions always require coordination
        if (to_mode == AutopilotMode::APPROACH || to_mode == AutopilotMode::GO_AROUND) {
            return true;
        }
        
        // Transitions from approach always require coordination
        if (from_mode == AutopilotMode::APPROACH) {
            return true;
        }
        
        // Any transition during active FEP intervention requires coordination
        if (fep_coordinator_->isFEPInterventionActive()) {
            return true;
        }
        
        return false;
    }
    
    /**
     * @brief Perform coordinated mode transition with FEP integration
     * @param mode Target mode
     * @return Status code indicating success or failure
     */
    StatusCode performCoordinatedModeTransition(AutopilotMode mode) {
        auto start_time = std::chrono::steady_clock::now();
        
        Logger::getInstance().log(LogLevel::INFO,
            "Performing coordinated mode transition to mode " + std::to_string(static_cast<int>(mode)));
        
        // Pre-transition coordination
        if (fep_coordinator_->isFEPInterventionActive()) {
            FEPInterventionEvent intervention = fep_coordinator_->getCurrentIntervention();
            AFDCoordinationResponse response = determineAFDResponse(intervention);
            
            // Verify the transition is compatible with coordination response
            if (response == AFDCoordinationResponse::DISENGAGE && mode != AutopilotMode::NONE) {
                Logger::getInstance().log(LogLevel::WARNING, "Mode transition blocked by coordination response");
                return StatusCode::ERROR_INVALID_STATE;
            }
        }
        
        // Perform the mode transition
        StatusCode result = AutopilotFlightDirector::engageMode(mode);
        
        // Post-transition coordination
        if (result == StatusCode::OK) {
            // Apply mode-specific FEP configuration
            auto mode_configs = createDefaultModeConfigurations();
            std::vector<ModeSpecificFEPConfig> config_vector;
            for (const auto& config : mode_configs) {
                if (config.mode == mode) {
                    config_vector.push_back(config);
                    break;
                }
            }
            fep_coordinator_->configureModeSpecificFEP(config_vector);
        }
        
        // Check timing compliance (should complete within 1 second)
        auto end_time = std::chrono::steady_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        
        if (duration_ms > 1000) {
            Logger::getInstance().log(LogLevel::WARNING,
                "Coordinated mode transition timing violation: " + std::to_string(duration_ms) + "ms");
        }
        
        return result;
    }
    
    /**
     * @brief Check if system is in degraded mode
     * @return true if in degraded mode, false otherwise
     */
    bool isInDegradedMode() const {
        return degraded_mode_active_;
    }
    
    /**
     * @brief Test basic AFD functions
     * @return Status code indicating test result
     */
    StatusCode testBasicAFDFunctions() {
        // Test mode engagement and disengagement
        StatusCode status = engageMode(AutopilotMode::ALTITUDE_HOLD);
        if (status != StatusCode::OK) return status;
        
        if (getActiveMode() != AutopilotMode::ALTITUDE_HOLD) {
            return StatusCode::SELF_TEST_FAILED;
        }
        
        status = disengageAll();
        if (status != StatusCode::OK) return status;
        
        if (getActiveMode() != AutopilotMode::NONE) {
            return StatusCode::SELF_TEST_FAILED;
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Test FEP coordinator functions
     * @return Status code indicating test result
     */
    StatusCode testFEPCoordinatorFunctions() {
        // Test coordinator initialization
        if (!fep_coordinator_->isCoordinationEnabled()) {
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test metrics collection
        auto metrics = fep_coordinator_->getCoordinationMetrics();
        if (metrics.empty()) {
            return StatusCode::SELF_TEST_FAILED;
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Test coordinated mode transitions
     * @return Status code indicating test result
     */
    StatusCode testCoordinatedModeTransitions() {
        // Test normal mode transition
        StatusCode status = engageMode(AutopilotMode::HEADING_HOLD);
        if (status != StatusCode::OK) return status;
        
        // Test transition to approach mode (requires coordination)
        status = engageMode(AutopilotMode::APPROACH);
        if (status != StatusCode::OK) return status;
        
        // Clean up
        disengageAll();
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Test timing compliance
     * @return Status code indicating test result
     */
    StatusCode testTimingCompliance() {
        // Test mode engagement timing
        auto start_time = std::chrono::steady_clock::now();
        StatusCode status = engageMode(AutopilotMode::ALTITUDE_HOLD);
        auto end_time = std::chrono::steady_clock::now();
        
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        if (duration_ms > 1000) { // 1 second requirement
            return StatusCode::ERROR_TIMING_VIOLATION;
        }
        
        // Clean up
        disengageAll();
        
        return status;
    }
    
    AircraftConfiguration aircraft_config_;
    std::unique_ptr<FEPAFDCoordinator> fep_coordinator_;
    
    // Degraded mode state
    bool degraded_mode_active_ = false;
    std::string degraded_mode_reason_;
    std::chrono::steady_clock::time_point last_fep_intervention_time_;
};

/**
 * @brief Factory function to create enhanced AFD with FEP integration
 * @param config Aircraft configuration
 * @param fep Flight envelope protection instance
 * @return Unique pointer to enhanced AFD instance
 */
std::unique_ptr<EnhancedAFDWithFEPIntegration> createEnhancedAFDWithFEPIntegration(
    const AircraftConfiguration& config,
    std::shared_ptr<FlightEnvelopeProtection> fep) {
    return std::make_unique<EnhancedAFDWithFEPIntegration>(config, fep);
}

} // namespace ap