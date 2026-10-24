#ifndef FEP_VMO_MARGIN_VERIFIER_H
#define FEP_VMO_MARGIN_VERIFIER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <deque>
#include <mutex>
#include <atomic>

namespace ap {

/**
 * @brief VMO protection effectiveness metrics
 */
struct ProtectionEffectiveness {
    double intervention_success_rate = 0.0;
    double average_response_time = 0.0;
    double average_deceleration_rate = 0.0;
    double margin_maintenance_rate = 0.0;
};

/**
 * @brief Result of VMO protection verification
 */
struct VMOVerificationResult {
    std::chrono::steady_clock::time_point timestamp;
    bool is_valid = true;
    bool meets_requirement = false;
    bool protection_active = false;
    bool protection_applied = false;
    bool margin_configuration_valid = false;
    bool trigger_margin_verified = false;
    
    double current_airspeed = 0.0;
    double vmo = 0.0;
    double required_margin = 0.0;
    double configured_margin = 0.0;
    double protection_threshold = 0.0;
    double actual_margin = 0.0;
    double nose_up_command_magnitude = 0.0;
    
    ProtectionEffectiveness effectiveness;
    std::vector<std::string> verification_errors;
};

/**
 * @brief FEP VMO Margin Implementation Verifier
 * 
 * Verifies complete implementation of 5-knot VMO margin
 * as required by DO-178C Section 4.2
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPVMOMarginVerifier {
public:
    /**
     * @brief Constructor
     * @param config Aircraft configuration
     */
    explicit FEPVMOMarginVerifier(const AircraftConfiguration& config);
    
    /**
     * @brief Initialize the verifier
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Verify VMO protection implementation
     * @param state Current aircraft state
     * @param original_commands Original control commands
     * @param protected_commands FEP-protected control commands
     * @return Verification result
     */
    VMOVerificationResult verifyVMOProtection(
        const AircraftState& state,
        const ControlCommands& original_commands,
        const ControlCommands& protected_commands);
    
    /**
     * @brief Verify margin configuration meets requirement
     * @param configured_margin Margin in knots below VMO
     * @return true if configuration meets requirement
     */
    bool verifyMarginConfiguration(double configured_margin);
    
    /**
     * @brief Get protection effectiveness metrics
     * @return Current effectiveness analysis
     */
    ProtectionEffectiveness getEffectivenessMetrics() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return analyzeProtectionEffectiveness();
    }
    
    /**
     * @brief Get total verifications performed
     * @return Total verification count
     */
    size_t getTotalVerifications() const { return total_verifications_; }
    
    /**
     * @brief Get margin violations count
     * @return Number of margin violations
     */
    size_t getMarginViolations() const { return margin_violations_count_; }
    
    /**
     * @brief Get false positive count
     * @return Number of false positive protections
     */
    size_t getFalsePositives() const { return false_positives_; }
    
    /**
     * @brief Get false negative count
     * @return Number of false negative (missed) protections
     */
    size_t getFalseNegatives() const { return false_negatives_; }
    
    /**
     * @brief Generate certification report
     * @param filepath Path for report file
     * @return true if successful
     */
    bool generateCertificationReport(const std::string& filepath);
    
    /**
     * @brief Check if verifier is DAL-A certified
     * @return true if certified
     */
    bool isDALACertified() const { return dal_a_certified_; }
    
    /**
     * @brief Set VMO speed
     * @param vmo_knots VMO in knots
     */
    void setVMO(double vmo_knots);
    
    /**
     * @brief Set margin requirement
     * @param margin_knots Required margin in knots
     */
    void setMarginRequirement(double margin_knots);

private:
    /**
     * @brief Margin violation record
     */
    struct MarginViolation {
        std::chrono::steady_clock::time_point timestamp;
        double airspeed;
        double vmo_exceedance;
        double required_margin_shortfall;
        bool protection_active;
        AircraftState state;
        ControlCommands commands;
    };
    
    /**
     * @brief Intervention event record
     */
    struct InterventionEvent {
        std::chrono::steady_clock::time_point timestamp;
        double trigger_airspeed;
        double margin_at_trigger;
        double elevator_command;
        double nose_up_magnitude;
        bool intervention_success;
    };
    
    /**
     * @brief Calculate nose up command magnitude
     */
    double calculateNoseUpCommand(
        const ControlCommands& original,
        const ControlCommands& protected_cmds);

    /**
     * @brief Check if protection was applied
     */
    bool isProtectionApplied(
        const ControlCommands& original,
        const ControlCommands& protected_cmds);

    bool isMarginConfigurationValid(double vmo_knots, double margin_knots) const;
    
    /**
     * @brief Add result to verification history
     */
    void addToHistory(const VMOVerificationResult& result);
    
    /**
     * @brief Analyze protection effectiveness
     */
    ProtectionEffectiveness analyzeProtectionEffectiveness() const;
    
    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();
    
    /**
     * @brief Format time point as string
     */
    std::string formatTimestamp(const std::chrono::steady_clock::time_point& tp);
    
    AircraftConfiguration aircraft_config_;
    double vmo_speed_;
    double vmo_margin_requirement_;
    double current_margin_setting_;
    std::atomic<bool> verification_active_;
    std::atomic<bool> dal_a_certified_;
    bool margin_configuration_valid_;
    bool protection_engagement_active_;
    bool protection_engagement_margin_verified_;
    
    // Verification tracking
    std::atomic<size_t> total_verifications_;
    std::atomic<size_t> margin_violations_count_;
    std::atomic<size_t> false_positives_;
    std::atomic<size_t> false_negatives_;
    
    // Verification history
    mutable std::mutex mutex_;
    std::deque<VMOVerificationResult> verification_history_;
    std::vector<MarginViolation> margin_violations_;
    std::vector<InterventionEvent> intervention_events_;
    size_t verification_window_size_;
};

} // namespace ap

#endif // FEP_VMO_MARGIN_VERIFIER_H
