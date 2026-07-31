#ifndef FEP_ENHANCED_INTEGRATION_H
#define FEP_ENHANCED_INTEGRATION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "stall_protection.h"
#include "hazard_analysis_mapper.h"
#include <memory>
#include <vector>
#include <chrono>
#include <string>

namespace ap {

// Forward declarations
class FlightEnvelopeProtection;
class FEPAoAAccuracyValidator;
class FEPVMOMarginVerifier;
class FEPOverspeedPitchCalculator;
class FEPHazardMapper;
class FEP_ARP4754A_Mapping;

namespace safety {
    class SystemSafetyAssessment;
}  // namespace safety

/**
 * @brief Enhanced protection result with certification metrics
 */
struct EnhancedProtectionResult {
    std::chrono::steady_clock::time_point timestamp;
    ControlCommands protected_commands;
    bool protection_applied = false;
    
    // AoA accuracy metrics
    bool aoa_accuracy_verified = false;
    double aoa_control_error = 0.0;
    
    // VMO margin metrics
    bool vmo_protection_verified = false;
    double vmo_margin_maintained = 0.0;
    
    // Overspeed pitch command
    bool overspeed_nose_up_applied = false;
    double overspeed_pitch_command = 0.0;
    
    // Hazard mitigation
    std::vector<std::pair<std::string, bool>> hazards_mitigated;

    // ARP4754A compliance
    bool arp4754a_compliant = false;
    std::vector<std::string> arp4754a_hazards_tracked;
};

/**
 * @brief FEP Enhanced Integration
 * 
 * Integrates all enhanced FEP components to provide complete
 * DO-178C Section 4.2 compliant envelope protection
 * 
 * DAL: A (catastrophic failure condition)
 */
class FEPEnhancedIntegration {
public:
    /**
     * @brief Constructor
     * @param fep Flight envelope protection system
     * @param hazard_mapper System hazard analysis mapper
     * @param ssa System safety assessment
     * @param config Aircraft configuration
     */
    FEPEnhancedIntegration(
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper,
        std::shared_ptr<safety::SystemSafetyAssessment> ssa,
        const AircraftConfiguration& config);
    
    /**
     * @brief Initialize the enhanced integration
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Process control commands with enhanced protection
     * @param state Current aircraft state
     * @param original_commands Original control commands
     * @return Enhanced protection result
     */
    EnhancedProtectionResult processWithEnhancedProtection(
        const AircraftState& state,
        const ControlCommands& original_commands);
    
    /**
     * @brief Generate complete certification package
     * @param output_dir Directory for certification reports
     * @return true if successful
     */
    bool generateCertificationPackage(const std::string& output_dir);
    
    /**
     * @brief Check if integration is active
     * @return true if active
     */
    bool isActive() const { return integration_active_; }

private:
    /**
     * @brief Check if protection was applied
     */
    bool isProtectionApplied(
        const ControlCommands& original,
        const ControlCommands& protected_cmds);
    
    /**
     * @brief Verify hazard mitigation effectiveness
     */
    void verifyHazardMitigation(
        const AircraftState& state,
        EnhancedProtectionResult& result);
    
    /**
     * @brief Handle protection status updates
     */
    void handleProtectionStatusUpdate(const ProtectionStatus& status);
    
    /**
     * @brief Generate summary certification report
     */
    bool generateSummaryReport(const std::string& filepath);
    
    /**
     * @brief Convert protection system enum to string
     */
    std::string protectionSystemToString(ProtectionSystem system);
    
    /**
     * @brief Get current timestamp as string
     */
    std::string getCurrentTimestamp();
    
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<autopilot::safety::HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<safety::SystemSafetyAssessment> ssa_;
    AircraftConfiguration aircraft_config_;
    
    // Enhanced components
    std::unique_ptr<FEPAoAAccuracyValidator> aoa_validator_;
    std::unique_ptr<FEPVMOMarginVerifier> vmo_verifier_;
    std::unique_ptr<FEPOverspeedPitchCalculator> pitch_calculator_;
    std::shared_ptr<FEPHazardMapper> fep_hazard_mapper_;
    std::unique_ptr<FEP_ARP4754A_Mapping> arp4754a_mapper_;

    bool integration_active_;
};

} // namespace ap

#endif // FEP_ENHANCED_INTEGRATION_H