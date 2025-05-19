#ifndef FLIGHT_ENVELOPE_PROTECTION_H
#define FLIGHT_ENVELOPE_PROTECTION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Flight envelope limit types
 */
enum class LimitType {
    MIN_SPEED,          // Minimum airspeed limit
    MAX_SPEED,          // Maximum airspeed (VMO)
    MAX_AOA,            // Maximum angle of attack
    MIN_AOA,            // Minimum angle of attack
    MAX_BANK_ANGLE,     // Maximum bank angle
    MAX_PITCH_UP,       // Maximum pitch up angle
    MAX_PITCH_DOWN,     // Maximum pitch down angle
    MAX_LOAD_FACTOR,    // Maximum load factor (g)
    MIN_LOAD_FACTOR     // Minimum load factor (g)
};

/**
 * @brief Flight envelope limit structure
 */
struct EnvelopeLimit {
    LimitType type;
    double soft_limit;     // Warning/soft limit
    double hard_limit;     // Hard limit (will trigger override)
    double current_value;  // Current value
    bool approaching;      // Approaching limit flag
    bool exceeding;        // Exceeding limit flag
    std::string name;      // Limit name
};

/**
 * @brief Flight envelope protection override actions
 */
enum class ProtectionAction {
    NONE,                  // No action
    WARNING,               // Warning only
    LIMIT_CONTROL_RANGE,   // Limit control surface range
    FULL_OVERRIDE          // Override with protective action
};

/**
 * @brief Flight Envelope Protection interface
 * 
 * Defines the interface for different FEP implementations
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightEnvelopeProtection {
public:
    virtual ~FlightEnvelopeProtection() = default;
    
    /**
     * @brief Initialize the FEP
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Update the FEP with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const AircraftState& state) = 0;
    
    /**
     * @brief Apply FEP to control commands
     * @param commands Original control commands
     * @return Protected control commands
     */
    virtual ControlCommands protectCommands(const ControlCommands& commands) = 0;
    
    /**
     * @brief Enable or disable the FEP
     * @param enabled true to enable, false to disable
     */
    virtual void setEnabled(bool enabled) = 0;
    
    /**
     * @brief Check if the FEP is enabled
     * @return true if enabled, false if disabled
     */
    virtual bool isEnabled() const = 0;
    
    /**
     * @brief Check if any protection is active
     * @return true if any protection is active, false otherwise
     */
    virtual bool isProtectionActive() const = 0;
    
    /**
     * @brief Get all current envelope limits
     * @return Vector of envelope limits
     */
    virtual std::vector<EnvelopeLimit> getLimits() const = 0;
};

/**
 * @brief Standard Flight Envelope Protection implementation
 * 
 * DAL: A (catastrophic failure condition)
 */
class StandardFEP : public FlightEnvelopeProtection {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit StandardFEP(const AircraftConfiguration& config);
    
    ~StandardFEP() override = default;
    
    /**
     * @brief Initialize the FEP
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update the FEP with current aircraft state
     * @param state Current aircraft state
     * @return Status code indicating success or failure
     */
    StatusCode update(const AircraftState& state) override;
    
    /**
     * @brief Apply FEP to control commands
     * @param commands Original control commands
     * @return Protected control commands
     */
    ControlCommands protectCommands(const ControlCommands& commands) override;
    
    /**
     * @brief Enable or disable the FEP
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled) override;
    
    /**
     * @brief Check if the FEP is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const override;
    
    /**
     * @brief Check if any protection is active
     * @return true if any protection is active, false otherwise
     */
    bool isProtectionActive() const override;
    
    /**
     * @brief Get all current envelope limits
     * @return Vector of envelope limits
     */
    std::vector<EnvelopeLimit> getLimits() const override;
    
    /**
     * @brief Set a specific envelope limit
     * @param type Limit type
     * @param soft_limit Soft limit value
     * @param hard_limit Hard limit value
     */
    void setLimit(LimitType type, double soft_limit, double hard_limit);

private:
    /**
     * @brief Update a specific limit with the current aircraft state
     * @param limit Limit to update
     * @param state Current aircraft state
     */
    void updateLimit(EnvelopeLimit& limit, const AircraftState& state);
    
    /**
     * @brief Apply protections for airspeed
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyAirspeedProtections(ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Apply protections for angle of attack
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyAoAProtections(ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Apply protections for bank angle
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyBankAngleProtections(ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Apply protections for pitch angle
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyPitchAngleProtections(ControlCommands& commands, const AircraftState& state);
    
    /**
     * @brief Apply protections for load factor
     * @param commands Control commands to protect
     * @param state Current aircraft state
     */
    void applyLoadFactorProtections(ControlCommands& commands, const AircraftState& state);

    bool enabled_;
    AircraftState current_state_;
    std::vector<EnvelopeLimit> limits_;
    AircraftConfiguration aircraft_config_;
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create FEP instance
 * @param config Aircraft configuration
 * @return Unique pointer to FEP instance
 */
std::unique_ptr<FlightEnvelopeProtection> createFEP(const AircraftConfiguration& config);

} // namespace ap

#endif // FLIGHT_ENVELOPE_PROTECTION_H