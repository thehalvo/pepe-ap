#pragma once

#include "flight_envelope_protection.h"
#include <memory>

namespace ap {

// Factory function for enhanced FEP with validation capabilities
std::unique_ptr<FlightEnvelopeProtection> createEnhancedFEPWithValidation(
    const AircraftConfiguration& config, 
    WarningSystem* warning_system = nullptr);

// Factory function for FEP with comprehensive performance validation
std::unique_ptr<FlightEnvelopeProtection> createFEPWithPerformanceValidation(
    const AircraftConfiguration& config,
    WarningSystem* warning_system = nullptr);

// Factory function for FEP with complete monitoring (timing + VMO + load factor)
std::unique_ptr<FlightEnvelopeProtection> createFEPWithCompleteMonitoring(
    const AircraftConfiguration& config,
    WarningSystem* warning_system = nullptr);

// Enhanced stick shaker system with comprehensive integration
class EnhancedStickShakerSystem {
public:
    enum class ShakerMode {
        OFF,
        TEST,
        ARMED,
        ACTIVE_LOW,
        ACTIVE_MEDIUM,
        ACTIVE_HIGH,
        FAULT
    };
    
    struct IntegrationStatus {
        bool fep_coordinated;
        bool warning_system_synced;
        bool aural_alert_active;
        bool visual_alert_active;
        bool tactile_feedback_active;
        std::chrono::steady_clock::time_point last_sync_time;
    };
    
    struct OperationalStats {
        size_t activation_count;
        double total_active_time_sec;
        size_t margin_violations;
        size_t timing_violations;
        StickShaker::HealthStatus health_status;
    };
    
    virtual ~EnhancedStickShakerSystem() = default;
    
    // Main update function with comprehensive validation
    virtual StatusCode updateWithValidation(
        const AircraftState& state, 
        double aoa_margin,
        double filtered_aoa_margin,
        bool predicted_stall,
        double prediction_confidence,
        double predicted_time_to_stall) = 0;
    
    // Coordination interfaces
    virtual void coordinateWithFEP(bool fep_active, double envelope_margin) = 0;
    virtual void syncWithWarningSystem(bool visual_active, bool aural_active) = 0;
    
    // Status queries
    virtual bool isActive() const = 0;
    virtual ShakerMode getMode() const = 0;
    virtual double getIntensity() const = 0;
    virtual IntegrationStatus getIntegrationStatus() const = 0;
    virtual OperationalStats getStats() const = 0;
};

// Factory function for enhanced stick shaker system
std::unique_ptr<EnhancedStickShakerSystem> createEnhancedStickShakerSystem(
    const AircraftConfiguration& config);

} // namespace ap