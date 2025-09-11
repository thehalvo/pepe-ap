#pragma once

#include "aural_alert_system.h"
#include "ap_types.h"
#include <chrono>
#include <string>

namespace ap {

/**
 * @brief Aural Alert Integration Extensions
 * 
 * Additional methods for complete aural alert system integration
 * with autopilot modes, envelope protection, and stall protection.
 */
class AuralAlertIntegration {
public:
    // Initialize mode-specific alerts
    static StatusCode initializeModeAlerts(AuralAlertSystem& alert_system);
    
    // Handle mode transition alerts
    static StatusCode handleModeTransition(AuralAlertSystem& alert_system,
                                         AutopilotMode from_mode,
                                         AutopilotMode to_mode);
    
    // Flight envelope protection alerts
    static StatusCode handleEnvelopeAlert(AuralAlertSystem& alert_system,
                                        const std::string& alert_type,
                                        double current_value,
                                        double limit_value);
    
    // Stall protection alerts
    static StatusCode handleStallAlert(AuralAlertSystem& alert_system,
                                     double aoa_margin,
                                     bool stick_shaker_active,
                                     bool stick_pusher_active);
    
    // Process alert with DO-178C timing compliance
    static StatusCode processAlertWithTiming(AuralAlertSystem& alert_system,
                                           const std::string& alert_id,
                                           AuralAlertSystem::AlertPriority priority);
    
    // Update timing metrics for compliance tracking
    static void updateTimingMetrics(AuralAlertSystem& alert_system,
                                  AuralAlertSystem::AlertPriority priority,
                                  std::chrono::milliseconds latency,
                                  std::chrono::milliseconds max_allowed);
    
    // Generate DO-178C compliance report
    static std::string generateComplianceReport(const AuralAlertSystem& alert_system);
    
private:
    // Initialize special alerts (altitude, bank angle, etc.)
    static void initializeSpecialAlerts(AuralAlertSystem& alert_system);
    
    // Log timing violations for certification
    static void logTimingViolation(const std::string& alert_id,
                                 AuralAlertSystem::AlertPriority priority,
                                 std::chrono::milliseconds actual,
                                 std::chrono::milliseconds required);
};

} // namespace ap