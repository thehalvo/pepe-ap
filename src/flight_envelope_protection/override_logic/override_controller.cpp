#include "flight_envelope_protection.h"
#include "fep_safety_allocation.h"
#include "logger.h"
#include <cmath>
#include <iostream>
#include <chrono>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Safety-allocated override controller for flight envelope protection
 * 
 * Implements the logic for overriding control inputs when flight envelope limits
 * are exceeded or approaching. Includes comprehensive safety monitoring, timing
 * validation, and compliance tracking per DO-178C DAL A requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class SafetyOverrideController {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     * @param safety_manager Reference to safety allocation manager
     */
    explicit SafetyOverrideController(FlightEnvelopeProtection& fep, FEPSafetyAllocationManager& safety_manager)
        : fep_(fep),
          safety_manager_(safety_manager),
          override_active_(false),
          last_override_time_(std::chrono::steady_clock::now()),
          override_count_(0),
          false_override_count_(0),
          missed_override_count_(0),
          last_response_time_ms_(0),
          subsystem_id_(2), // OVERRIDE_LOGIC_SUBSYSTEM_ID
          pilot_notification_sent_(false) {
        
        // Initialize safety requirements
        safety_requirements_ = safety_manager_.getSafetyRequirements(subsystem_id_);
        
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, 
            "Safety Override Controller initialized with DAL A requirements");
    }
    
    /**
     * @brief Update the override controller
     * @param state Current aircraft state
     * @param commands Current control commands
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, const ControlCommands& commands) {
        auto start_time = std::chrono::steady_clock::now();
        
        // Perform override assessment with safety monitoring
        StatusCode result = performOverrideAssessment(state, commands);
        
        // Calculate response time
        auto end_time = std::chrono::steady_clock::now();
        last_response_time_ms_ = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        // Update safety metrics
        updateSafetyMetrics();
        
        // Perform safety validation
        validateSafetyCompliance();
        
        return result;
    }
    
    /**
     * @brief Apply the appropriate override action based on the current limits
     * @param original_commands Original control commands
     * @param state Current aircraft state
     * @return Modified control commands
     */
    ControlCommands applyOverride(const ControlCommands& original_commands, const AircraftState& state) {
        auto start_time = std::chrono::steady_clock::now();
        
        if (!override_active_) {
            return original_commands; // No override needed
        }
        
        // Apply safety-validated override
        ControlCommands protected_commands = applySafetyValidatedOverride(original_commands, state);
        
        // Log override action
        logOverrideAction(original_commands, protected_commands, state);
        
        // Calculate and log timing
        auto end_time = std::chrono::steady_clock::now();
        auto override_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            end_time - start_time).count();
        
        if (override_time_ms > safety_requirements_.max_response_time_ms) {
            SafetyEvent event = {
                SafetyEventType::TIMING_VIOLATION,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Override timing violation: " + std::to_string(override_time_ms) + "ms",
                LimitType::MAX_SPEED, // Placeholder
                static_cast<double>(override_time_ms),
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
        
        return protected_commands;
    }
    
    /**
     * @brief Perform built-in self-test for override logic
     * @return Status code indicating test results
     */
    StatusCode performBuiltInTest() {
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Performing override controller built-in test");
        
        // Test 1: Validate override response time
        auto test_start = std::chrono::steady_clock::now();
        AircraftState test_state{};
        ControlCommands test_commands{};
        
        // Simulate override condition
        override_active_ = true;
        ControlCommands result = applyOverride(test_commands, test_state);
        
        auto test_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - test_start).count();
        
        if (test_duration > safety_requirements_.max_response_time_ms) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Built-in test failed: Override response time " + std::to_string(test_duration) + 
                "ms exceeds requirement " + std::to_string(safety_requirements_.max_response_time_ms) + "ms");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test 2: Validate override logic with known dangerous commands
        StatusCode override_test = testOverrideLogic();
        if (override_test != StatusCode::OK) {
            return override_test;
        }
        
        // Test 3: Validate command validation logic
        StatusCode validation_test = testCommandValidation();
        if (validation_test != StatusCode::OK) {
            return validation_test;
        }
        
        override_active_ = false; // Reset test state
        
        Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Override controller built-in test passed");
        return StatusCode::OK;
    }
    
    /**
     * @brief Get current override statistics
     * @return Override statistics structure
     */
    struct OverrideStatistics {
        uint32_t total_overrides;
        uint32_t false_overrides;
        uint32_t missed_overrides;
        double false_override_rate;
        double missed_override_rate;
        uint32_t last_response_time_ms;
        bool timing_compliant;
        bool functional_compliant;
        bool currently_active;
    };
    
    OverrideStatistics getOverrideStatistics() const {
        OverrideStatistics stats;
        stats.total_overrides = override_count_;
        stats.false_overrides = false_override_count_;
        stats.missed_overrides = missed_override_count_;
        stats.false_override_rate = override_count_ > 0 ? 
            static_cast<double>(false_override_count_) / override_count_ : 0.0;
        stats.missed_override_rate = override_count_ > 0 ? 
            static_cast<double>(missed_override_count_) / override_count_ : 0.0;
        stats.last_response_time_ms = last_response_time_ms_;
        stats.timing_compliant = last_response_time_ms_ <= safety_requirements_.max_response_time_ms;
        stats.functional_compliant = 
            stats.false_override_rate <= safety_requirements_.max_false_positive_rate &&
            stats.missed_override_rate <= safety_requirements_.max_false_negative_rate;
        stats.currently_active = override_active_;
        
        return stats;
    }
    
    /**
     * @brief Check if override is active
     * @return true if override is active, false otherwise
     */
    bool isOverrideActive() const {
        return override_active_;
    }
    
    /**
     * @brief Get the time of the last override
     * @return Time of the last override
     */
    std::chrono::steady_clock::time_point getLastOverrideTime() const {
        return last_override_time_;
    }

private:
    /**
     * @brief Perform comprehensive override assessment
     * @param state Current aircraft state
     * @param commands Current control commands
     * @return Status code indicating assessment results
     */
    StatusCode performOverrideAssessment(const AircraftState& state, const ControlCommands& commands) {
        // Get the current limits
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check if any limits are exceeded
        bool any_exceeded = false;
        bool any_approaching = false;
        LimitType critical_limit_type = LimitType::MAX_SPEED; // Default
        
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                any_exceeded = true;
                critical_limit_type = limit.type;
                break;
            } else if (limit.approaching) {
                any_approaching = true;
                critical_limit_type = limit.type;
            }
        }
        
        // Determine if override should be active
        bool should_be_active = any_exceeded || (any_approaching && assessCommandDanger(commands, state));
        
        // Update override status with hysteresis to prevent oscillation
        if (should_be_active && !override_active_) {
            // Activate override
            override_active_ = true;
            override_count_++;
            pilot_notification_sent_ = false;
            
            SafetyEvent event = {
                SafetyEventType::OVERRIDE_ACTIVATION,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Override activated for limit: " + getLimitTypeName(critical_limit_type),
                critical_limit_type,
                1.0,
                ComplianceStatus::COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
            
            Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION, "Flight envelope protection override ACTIVATED");
            
        } else if (!should_be_active && override_active_ && !any_approaching) {
            // Deactivate override (only if not even approaching limits)
            override_active_ = false;
            
            SafetyEvent event = {
                SafetyEventType::OVERRIDE_ACTIVATION,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Override deactivated - aircraft within safe envelope",
                critical_limit_type,
                0.0,
                ComplianceStatus::COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
            
            Logger::getInstance().log(LogLevel::INFO, Subsystem::ENVELOPE_PROTECTION, "Flight envelope protection override deactivated");
        }
        
        // Update last override time if active
        if (override_active_) {
            auto current_time = std::chrono::steady_clock::now();
            auto override_interval = std::chrono::seconds(2); // Only log overrides every 2 seconds
            
            if (current_time - last_override_time_ > override_interval) {
                if (!pilot_notification_sent_) {
                    Logger::getInstance().log(LogLevel::WARNING, Subsystem::ENVELOPE_PROTECTION, "OVERRIDE ACTIVE: Flight envelope protection engaged");
                    pilot_notification_sent_ = true;
                }
                last_override_time_ = current_time;
            }
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Apply safety-validated override to control commands
     * @param original_commands Original control commands
     * @param state Current aircraft state
     * @return Protected control commands
     */
    ControlCommands applySafetyValidatedOverride(const ControlCommands& original_commands, const AircraftState& state) {
        // Get protected commands from the FEP
        ControlCommands protected_commands = fep_.protectCommands(original_commands);
        
        // Validate that the protected commands are safe
        if (!validateProtectedCommands(protected_commands, state)) {
            // If protected commands are invalid, apply emergency safe commands
            protected_commands = generateEmergencySafeCommands(state);
            
            SafetyEvent event = {
                SafetyEventType::SUBSYSTEM_FAILURE,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Invalid protected commands detected - applying emergency safe commands",
                LimitType::MAX_SPEED, // Placeholder
                1.0,
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
        
        return protected_commands;
    }
    
    /**
     * @brief Assess if control commands are dangerous given current state
     * @param commands Control commands to assess
     * @param state Current aircraft state
     * @return true if commands are dangerous, false otherwise
     */
    bool assessCommandDanger(const ControlCommands& commands, const AircraftState& state) {
        // Predictive analysis - will these commands lead to limit violation?
        
        // Simple prediction based on current trends
        double prediction_time = 2.0; // 2 second prediction horizon
        
        // Predict airspeed change
        double predicted_airspeed = state.airspeed;
        if (commands.elevator < -0.5) { // Significant pull-up
            predicted_airspeed -= 10.0; // Rough airspeed loss estimate
        } else if (commands.elevator > 0.5) { // Significant push-down
            predicted_airspeed += 10.0; // Rough airspeed gain estimate
        }
        
        // Predict AoA change
        double predicted_aoa = state.angle_of_attack;
        if (commands.elevator < -0.5) { // Pull-up
            predicted_aoa += 5.0; // Rough AoA increase estimate
        } else if (commands.elevator > 0.5) { // Push-down
            predicted_aoa -= 2.0; // Rough AoA decrease estimate
        }
        
        // Check against limits with safety margins
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        for (const auto& limit : limits) {
            switch (limit.type) {
                case LimitType::MAX_SPEED:
                    if (predicted_airspeed > limit.soft_limit * 0.9) return true;
                    break;
                case LimitType::MIN_SPEED:
                    if (predicted_airspeed < limit.soft_limit * 1.1) return true;
                    break;
                case LimitType::MAX_AOA:
                    if (predicted_aoa > limit.soft_limit * 0.9) return true;
                    break;
                case LimitType::MIN_AOA:
                    if (predicted_aoa < limit.soft_limit * 1.1) return true;
                    break;
                default:
                    break;
            }
        }
        
        return false;
    }
    
    /**
     * @brief Validate that protected commands are within safe ranges
     * @param commands Commands to validate
     * @param state Current aircraft state
     * @return true if commands are valid, false otherwise
     */
    bool validateProtectedCommands(const ControlCommands& commands, const AircraftState& state) {
        // Check command ranges
        if (std::abs(commands.elevator) > 1.0 ||
            std::abs(commands.aileron) > 1.0 ||
            std::abs(commands.rudder) > 1.0) {
            return false;
        }
        
        // Check for NaN or infinity
        if (!std::isfinite(commands.elevator) ||
            !std::isfinite(commands.aileron) ||
            !std::isfinite(commands.rudder)) {
            return false;
        }
        
        // Check for unreasonable command magnitudes
        double total_command_magnitude = std::abs(commands.elevator) + 
                                       std::abs(commands.aileron) + 
                                       std::abs(commands.rudder);
        if (total_command_magnitude > 2.5) { // Arbitrary safety limit
            return false;
        }
        
        return true;
    }
    
    /**
     * @brief Generate emergency safe commands when normal protection fails
     * @param state Current aircraft state
     * @return Emergency safe control commands
     */
    ControlCommands generateEmergencySafeCommands(const AircraftState& state) {
        ControlCommands safe_commands{};
        
        // Apply minimal, conservative commands
        safe_commands.elevator = 0.0;   // Neutral elevator
        safe_commands.aileron = 0.0;    // Wings level
        safe_commands.rudder = 0.0;     // Coordinated flight
        
        // Small adjustments for obvious dangerous conditions
        if (state.angle_of_attack > 15.0) {
            safe_commands.elevator = 0.1; // Small nose-down
        } else if (state.angle_of_attack < -5.0) {
            safe_commands.elevator = -0.1; // Small nose-up
        }
        
        if (std::abs(state.attitude.roll) > 30.0) {
            safe_commands.aileron = state.attitude.roll > 0 ? -0.1 : 0.1; // Level wings
        }
        
        Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION, 
            "Emergency safe commands applied - elevator: " + std::to_string(safe_commands.elevator) +
            ", aileron: " + std::to_string(safe_commands.aileron) +
            ", rudder: " + std::to_string(safe_commands.rudder));
        
        return safe_commands;
    }
    
    /**
     * @brief Log override action for safety monitoring
     * @param original_commands Original commands
     * @param protected_commands Protected commands
     * @param state Aircraft state
     */
    void logOverrideAction(const ControlCommands& original_commands, 
                          const ControlCommands& protected_commands, 
                          const AircraftState& state) {
        
        // Calculate command differences
        double elevator_diff = std::abs(protected_commands.elevator - original_commands.elevator);
        double aileron_diff = std::abs(protected_commands.aileron - original_commands.aileron);
        double rudder_diff = std::abs(protected_commands.rudder - original_commands.rudder);
        
        double total_diff = elevator_diff + aileron_diff + rudder_diff;
        
        if (total_diff > 0.1) { // Significant override
            SafetyEvent event = {
                SafetyEventType::OVERRIDE_ACTIVATION,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Significant override applied - total command change: " + std::to_string(total_diff),
                LimitType::MAX_SPEED, // Placeholder
                total_diff,
                ComplianceStatus::COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
    }
    
    /**
     * @brief Get human-readable limit type name
     * @param type Limit type
     * @return Limit type name
     */
    std::string getLimitTypeName(LimitType type) {
        switch (type) {
            case LimitType::MIN_SPEED: return "Minimum Speed";
            case LimitType::MAX_SPEED: return "Maximum Speed";
            case LimitType::MIN_AOA: return "Minimum AoA";
            case LimitType::MAX_AOA: return "Maximum AoA";
            case LimitType::MAX_BANK_ANGLE: return "Maximum Bank Angle";
            case LimitType::MAX_PITCH_UP: return "Maximum Pitch Up";
            case LimitType::MAX_PITCH_DOWN: return "Maximum Pitch Down";
            case LimitType::MIN_LOAD_FACTOR: return "Minimum Load Factor";
            case LimitType::MAX_LOAD_FACTOR: return "Maximum Load Factor";
        }
        return "Unknown Limit";
    }
    
    /**
     * @brief Update safety metrics for this subsystem
     */
    void updateSafetyMetrics() {
        SafetyMetrics metrics = {
            std::chrono::steady_clock::now(),
            last_response_time_ms_,
            last_response_time_ms_ <= safety_requirements_.max_response_time_ms,
            calculateFunctionalCompliance(),
            false_override_count_,
            missed_override_count_,
            override_count_,
            override_count_ > 0 ? static_cast<double>(false_override_count_) / override_count_ : 0.0,
            override_count_ > 0 ? static_cast<double>(missed_override_count_) / override_count_ : 0.0
        };
        
        safety_manager_.updateSafetyMetrics(subsystem_id_, metrics);
    }
    
    /**
     * @brief Calculate functional compliance status
     * @return true if functionally compliant, false otherwise
     */
    bool calculateFunctionalCompliance() {
        if (override_count_ == 0) return true;
        
        double false_rate = static_cast<double>(false_override_count_) / override_count_;
        double missed_rate = static_cast<double>(missed_override_count_) / override_count_;
        
        return (false_rate <= safety_requirements_.max_false_positive_rate) &&
               (missed_rate <= safety_requirements_.max_false_negative_rate);
    }
    
    /**
     * @brief Validate safety compliance and take corrective action if needed
     */
    void validateSafetyCompliance() {
        // Check timing compliance
        if (last_response_time_ms_ > safety_requirements_.max_response_time_ms) {
            SafetyEvent event = {
                SafetyEventType::TIMING_VIOLATION,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Timing violation: " + std::to_string(last_response_time_ms_) + "ms exceeds " +
                std::to_string(safety_requirements_.max_response_time_ms) + "ms",
                LimitType::MAX_SPEED, // Placeholder
                static_cast<double>(last_response_time_ms_),
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
        
        // Check functional compliance
        if (!calculateFunctionalCompliance()) {
            SafetyEvent event = {
                SafetyEventType::FALSE_POSITIVE,
                std::chrono::steady_clock::now(),
                "Override Logic",
                "Functional compliance violation - false positive/negative rates exceeded",
                LimitType::MAX_SPEED, // Placeholder
                static_cast<double>(false_override_count_),
                ComplianceStatus::NON_COMPLIANT
            };
            safety_manager_.logSafetyEvent(event);
        }
    }
    
    /**
     * @brief Test override logic with known inputs
     * @return Status code indicating test results
     */
    StatusCode testOverrideLogic() {
        // Test dangerous command detection
        AircraftState test_state{};
        test_state.airspeed = 200.0;
        test_state.angle_of_attack = 8.0;
        
        ControlCommands dangerous_commands{};
        dangerous_commands.elevator = -0.8; // Aggressive pull-up
        
        bool detected_danger = assessCommandDanger(dangerous_commands, test_state);
        if (!detected_danger) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Override logic test failed: Dangerous commands not detected");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test safe command generation
        ControlCommands safe_commands = generateEmergencySafeCommands(test_state);
        if (!validateProtectedCommands(safe_commands, test_state)) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Override logic test failed: Emergency safe commands invalid");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Test command validation logic
     * @return Status code indicating test results
     */
    StatusCode testCommandValidation() {
        AircraftState test_state{};
        
        // Test valid commands
        ControlCommands valid_commands{0.5, 0.3, -0.2};
        if (!validateProtectedCommands(valid_commands, test_state)) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Command validation test failed: Valid commands rejected");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        // Test invalid commands
        ControlCommands invalid_commands{2.0, 0.0, 0.0}; // Out of range
        if (validateProtectedCommands(invalid_commands, test_state)) {
            Logger::getInstance().log(LogLevel::ERROR, Subsystem::ENVELOPE_PROTECTION,
                "Command validation test failed: Invalid commands accepted");
            return StatusCode::SELF_TEST_FAILED;
        }
        
        return StatusCode::OK;
    }
    
    FlightEnvelopeProtection& fep_;
    FEPSafetyAllocationManager& safety_manager_;
    SafetyRequirements safety_requirements_;
    bool override_active_;
    std::chrono::steady_clock::time_point last_override_time_;
    uint32_t override_count_;
    uint32_t false_override_count_;
    uint32_t missed_override_count_;
    uint32_t last_response_time_ms_;
    uint32_t subsystem_id_;
    bool pilot_notification_sent_;
};

/**
 * @brief Legacy override controller for backward compatibility
 * 
 * Simple wrapper that provides the original interface
 * 
 * DAL: A (catastrophic failure condition)
 */
class OverrideController {
public:
    /**
     * @brief Constructor
     * @param fep Reference to the flight envelope protection
     */
    explicit OverrideController(FlightEnvelopeProtection& fep)
        : fep_(fep),
          override_active_(false),
          last_override_time_(std::chrono::steady_clock::now()) {
    }
    
    /**
     * @brief Update the override controller
     * @param state Current aircraft state
     * @param commands Current control commands
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state, const ControlCommands& commands) {
        // Get the current limits
        std::vector<EnvelopeLimit> limits = fep_.getLimits();
        
        // Check if any limits are exceeded
        bool any_exceeded = false;
        for (const auto& limit : limits) {
            if (limit.exceeding) {
                any_exceeded = true;
                break;
            }
        }
        
        // Update override status
        override_active_ = any_exceeded;
        
        // If override is active, log the override event
        if (override_active_) {
            auto current_time = std::chrono::steady_clock::now();
            auto override_interval = std::chrono::seconds(2); // Only log overrides every 2 seconds
            
            if (current_time - last_override_time_ > override_interval) {
                std::cerr << "OVERRIDE ACTIVE: Flight envelope protection activated" << std::endl;
                last_override_time_ = current_time;
            }
        }
        
        return StatusCode::OK;
    }
    
    /**
     * @brief Apply the appropriate override action based on the current limits
     * @param original_commands Original control commands
     * @param state Current aircraft state
     * @return Modified control commands
     */
    ControlCommands applyOverride(const ControlCommands& original_commands, const AircraftState& state) {
        if (!override_active_) {
            return original_commands; // No override needed
        }
        
        // Get protected commands from the FEP
        return fep_.protectCommands(original_commands);
    }
    
    /**
     * @brief Check if override is active
     * @return true if override is active, false otherwise
     */
    bool isOverrideActive() const {
        return override_active_;
    }
    
    /**
     * @brief Get the time of the last override
     * @return Time of the last override
     */
    std::chrono::steady_clock::time_point getLastOverrideTime() const {
        return last_override_time_;
    }

private:
    FlightEnvelopeProtection& fep_;
    bool override_active_;
    std::chrono::steady_clock::time_point last_override_time_;
};

/**
 * @brief Create a safety-allocated override controller
 * @param fep Reference to the flight envelope protection
 * @param safety_manager Reference to safety allocation manager
 * @return Unique pointer to the safety override controller
 */
std::unique_ptr<SafetyOverrideController> createSafetyOverrideController(
    FlightEnvelopeProtection& fep, 
    FEPSafetyAllocationManager& safety_manager) {
    return std::make_unique<SafetyOverrideController>(fep, safety_manager);
}

/**
 * @brief Create an override controller (legacy interface)
 * @param fep Reference to the flight envelope protection
 * @return Unique pointer to the override controller
 */
std::unique_ptr<OverrideController> createOverrideController(FlightEnvelopeProtection& fep) {
    return std::make_unique<OverrideController>(fep);
}

} // namespace ap