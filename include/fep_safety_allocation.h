#ifndef FEP_SAFETY_ALLOCATION_H
#define FEP_SAFETY_ALLOCATION_H

#include "ap_types.h"
#include "flight_envelope_protection.h"
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <functional>

namespace ap {

/**
 * @brief Safety requirements for FEP subsystems per DO-178C DAL A
 */
struct SafetyRequirements {
    DAL dal_level;
    uint32_t max_response_time_ms;        // Maximum response time (200ms for FEP)
    double max_false_positive_rate;       // Maximum false positive rate
    double max_false_negative_rate;       // Maximum false negative rate  
    uint32_t min_test_coverage_percent;   // Minimum test coverage (MC/DC for DAL A)
    bool requires_redundancy;             // Requires redundant implementation
    std::string hazard_classification;    // Associated hazard classification
};

/**
 * @brief Safety subsystem allocation structure
 */
struct SubsystemAllocation {
    std::string subsystem_name;
    SafetyRequirements safety_requirements;
    std::string functional_description;
    std::vector<std::string> failure_modes;
    std::vector<std::string> mitigation_strategies;
    bool is_safety_critical;
    uint32_t subsystem_id;
};

/**
 * @brief Safety monitoring data structure
 */
struct SafetyMetrics {
    std::chrono::steady_clock::time_point timestamp;
    uint32_t response_time_ms;
    bool timing_compliance;
    bool functional_compliance;
    uint32_t false_positive_count;
    uint32_t false_negative_count;
    uint32_t total_activations;
    double current_false_positive_rate;
    double current_false_negative_rate;
};

/**
 * @brief Safety compliance status
 */
enum class ComplianceStatus {
    COMPLIANT,
    WARNING,
    NON_COMPLIANT,
    UNKNOWN
};

/**
 * @brief Safety event types for logging and monitoring
 */
enum class SafetyEventType {
    LIMIT_DETECTION,
    OVERRIDE_ACTIVATION,
    TIMING_VIOLATION,
    FALSE_POSITIVE,
    FALSE_NEGATIVE,
    SUBSYSTEM_FAILURE,
    SELF_TEST_FAILURE,
    REDUNDANCY_LOSS
};

/**
 * @brief Safety event structure
 */
struct SafetyEvent {
    SafetyEventType event_type;
    std::chrono::steady_clock::time_point timestamp;
    std::string subsystem_name;
    std::string description;
    LimitType affected_limit;
    double event_value;
    ComplianceStatus compliance_impact;
};

/**
 * @brief Safety Allocation Manager for Flight Envelope Protection
 * 
 * Manages safety requirements allocation and compliance monitoring for all
 * FEP subsystems per DO-178C DAL A requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPSafetyAllocationManager {
public:
    /**
     * @brief Constructor
     */
    FEPSafetyAllocationManager();
    
    /**
     * @brief Initialize safety allocation with aircraft configuration
     * @param config Aircraft configuration
     * @return Status code indicating success or failure
     */
    StatusCode initialize(const AircraftConfiguration& config);
    
    /**
     * @brief Register a safety-critical subsystem
     * @param allocation Subsystem allocation details
     * @return Status code indicating success or failure
     */
    StatusCode registerSubsystem(const SubsystemAllocation& allocation);
    
    /**
     * @brief Update safety metrics for a subsystem
     * @param subsystem_id Subsystem identifier
     * @param metrics Current safety metrics
     * @return Status code indicating success or failure
     */
    StatusCode updateSafetyMetrics(uint32_t subsystem_id, const SafetyMetrics& metrics);
    
    /**
     * @brief Log a safety event
     * @param event Safety event to log
     * @return Status code indicating success or failure
     */
    StatusCode logSafetyEvent(const SafetyEvent& event);
    
    /**
     * @brief Check compliance status for all subsystems
     * @return Overall compliance status
     */
    ComplianceStatus checkComplianceStatus() const;
    
    /**
     * @brief Check compliance status for a specific subsystem
     * @param subsystem_id Subsystem identifier
     * @return Compliance status for the subsystem
     */
    ComplianceStatus checkSubsystemCompliance(uint32_t subsystem_id) const;
    
    /**
     * @brief Get safety requirements for a subsystem
     * @param subsystem_id Subsystem identifier
     * @return Safety requirements
     */
    SafetyRequirements getSafetyRequirements(uint32_t subsystem_id) const;
    
    /**
     * @brief Get all registered subsystems
     * @return Vector of subsystem allocations
     */
    std::vector<SubsystemAllocation> getSubsystems() const;
    
    /**
     * @brief Get recent safety events
     * @param max_events Maximum number of events to return
     * @return Vector of recent safety events
     */
    std::vector<SafetyEvent> getRecentSafetyEvents(uint32_t max_events = 100) const;
    
    /**
     * @brief Perform self-test of safety allocation system
     * @return Status code indicating test results
     */
    StatusCode performSelfTest();
    
    /**
     * @brief Generate safety compliance report
     * @return String containing detailed compliance report
     */
    std::string generateComplianceReport() const;

private:
    StatusCode registerSubsystemUnlocked(const SubsystemAllocation& allocation);
    StatusCode logSafetyEventUnlocked(const SafetyEvent& event);
    ComplianceStatus checkComplianceStatusUnlocked() const;
    ComplianceStatus checkSubsystemComplianceUnlocked(uint32_t subsystem_id) const;
    SafetyRequirements getSafetyRequirementsUnlocked(uint32_t subsystem_id) const;
    std::vector<SafetyEvent> getRecentSafetyEventsUnlocked(uint32_t max_events) const;

    /**
     * @brief Get subsystem name by ID
     * @param subsystem_id Subsystem identifier
     * @return Subsystem name
     */
    std::string getSubsystemName(uint32_t subsystem_id) const;
    /**
     * @brief Validate subsystem allocation against DO-178C requirements
     * @param allocation Subsystem allocation to validate
     * @return true if valid, false otherwise
     */
    bool validateSubsystemAllocation(const SubsystemAllocation& allocation) const;
    
    /**
     * @brief Check timing compliance for a subsystem
     * @param subsystem_id Subsystem identifier
     * @param metrics Current metrics
     * @return true if compliant, false otherwise
     */
    bool checkTimingCompliance(uint32_t subsystem_id, const SafetyMetrics& metrics) const;
    
    /**
     * @brief Check functional compliance for a subsystem
     * @param subsystem_id Subsystem identifier
     * @param metrics Current metrics
     * @return true if compliant, false otherwise
     */
    bool checkFunctionalCompliance(uint32_t subsystem_id, const SafetyMetrics& metrics) const;
    
    std::vector<SubsystemAllocation> subsystems_;
    std::vector<SafetyEvent> safety_events_;
    std::map<uint32_t, SafetyMetrics> current_metrics_;
    AircraftConfiguration aircraft_config_;
    mutable std::mutex mutex_;
    bool initialized_;
};

/**
 * @brief Enhanced Flight Envelope Protection with Safety Allocation
 * 
 * Extends the standard FEP with detailed safety allocation and monitoring
 * per DO-178C DAL A requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class SafetyAllocatedFEP : public FlightEnvelopeProtection {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit SafetyAllocatedFEP(const AircraftConfiguration& config,
                                WarningSystem* warning_system = nullptr);
    
    ~SafetyAllocatedFEP() override = default;
    
    // Inherited FlightEnvelopeProtection interface
    StatusCode initialize() override;
    StatusCode update(const AircraftState& state) override;
    ControlCommands protectCommands(const ControlCommands& commands) override;
    std::pair<size_t, size_t> getTimingComplianceStats() const override;
    double getLastResponseTimeMs() const override;
    double getLastAoAControlErrorDegrees() const override;
    uint16_t getLastAppliedProtectionLimitMask() const override;
    FEPInterventionDeliveryToken getInterventionDeliveryToken(
        uint16_t limit_mask) const override;
    void recordInterventionDeliveryAttempt(
        const FEPInterventionDeliveryToken& token,
        TimePoint attempted_at,
        bool accepted) override;
    FEPInterventionTimingEvidence getInterventionTimingEvidence() const override;
    void setEnabled(bool enabled) override;
    bool isEnabled() const override;
    bool isProtectionActive() const override;
    std::vector<EnvelopeLimit> getLimits() const override;
    ProtectionStatus getProtectionStatus(LimitType type) const override;
    StatusCode registerCoordinationCallback(ProtectionCoordinationCallback callback) override;
    StatusCode notifyProtectionStatus(const ProtectionStatus& status) override;
    StatusCode onAircraftConfigurationChange(const AircraftConfigurationChangeData& config_data) override;
    StatusCode registerConfigurationChangeCallback(AircraftConfigurationChangeCallback callback) override;
    AircraftConfigurationChangeData getCurrentConfiguration() const override;
    bool isConfigurationChangeInterfaceActive() const override;

    /**
     * @brief Get safety allocation manager
     * @return Reference to safety allocation manager
     */
    FEPSafetyAllocationManager& getSafetyManager();
    
    /**
     * @brief Get safety allocation manager (const)
     * @return Const reference to safety allocation manager
     */
    const FEPSafetyAllocationManager& getSafetyManager() const;
    
    /**
     * @brief Perform comprehensive safety self-test
     * @return Status code indicating test results
     */
    StatusCode performSafetyTest();
    
    /**
     * @brief Check if system meets DAL A requirements
     * @return true if compliant, false otherwise
     */
    bool isDALCompliant() const;

private:
    /**
     * @brief Initialize safety subsystem allocations
     * @return Status code indicating success or failure
     */
    StatusCode initializeSafetyAllocations();
    
    /**
     * @brief Monitor protection timing for compliance
     * @param start_time Start time of protection operation
     * @param subsystem_id Subsystem identifier
     */
    void monitorProtectionTiming(
        const std::chrono::steady_clock::time_point& start_time,
        uint32_t subsystem_id
    );
    
    /**
     * @brief Validate protection action for safety compliance
     * @param original_commands Original commands
     * @param protected_commands Protected commands
     * @param state Aircraft state
     * @return true if valid protection, false otherwise
     */
    bool validateProtectionAction(
        const ControlCommands& original_commands,
        const ControlCommands& protected_commands,
        const AircraftState& state
    );
    
    AircraftConfiguration aircraft_config_;
    std::unique_ptr<FlightEnvelopeProtection> base_fep_;
    std::unique_ptr<FEPSafetyAllocationManager> safety_manager_;
    mutable std::mutex mutex_;
    
    // Subsystem IDs for safety allocation
    static constexpr uint32_t LIMIT_DETECTION_SUBSYSTEM_ID = 1;
    static constexpr uint32_t OVERRIDE_LOGIC_SUBSYSTEM_ID = 2;
    static constexpr uint32_t AIRSPEED_PROTECTION_SUBSYSTEM_ID = 3;
    static constexpr uint32_t AOA_PROTECTION_SUBSYSTEM_ID = 4;
    static constexpr uint32_t BANK_PROTECTION_SUBSYSTEM_ID = 5;
    static constexpr uint32_t PITCH_PROTECTION_SUBSYSTEM_ID = 6;
    static constexpr uint32_t LOAD_FACTOR_PROTECTION_SUBSYSTEM_ID = 7;
};

/**
 * @brief Factory function to create safety-allocated FEP instance
 * @param config Aircraft configuration
 * @return Unique pointer to safety-allocated FEP instance
 */
std::unique_ptr<SafetyAllocatedFEP> createSafetyAllocatedFEP(
    const AircraftConfiguration& config,
    WarningSystem* warning_system = nullptr);

} // namespace ap

#endif // FEP_SAFETY_ALLOCATION_H
