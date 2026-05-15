#ifndef FEP_DISPLAY_STATUS_BUILDER_H
#define FEP_DISPLAY_STATUS_BUILDER_H

#include "cockpit_display_status_interface.h"
#include "flight_envelope_protection.h"
#include "fep_intervention_logic.h"
#include "fep_degraded_mode_controller.h"
#include "fep_warning_coordinator.h"
#include <memory>
#include <vector>

namespace ap {

/**
 * @brief Builder for FEP detailed display status
 *
 * Aggregates data from various FEP subsystems to create a complete
 * FEPDetailedDisplayStatus for cockpit display transmission per IR-FEP-03.
 *
 * This class bridges the internal FEP implementation with the cockpit
 * display interface, translating internal state to display status.
 *
 * DAL: B (same as cockpit display interface)
 *
 * Requirements traced:
 * - IR-FEP-03: FEP status to cockpit display
 * - FR-FEP-09: Graduated protection response
 * - SR-FEP-06: Degradation mode visibility
 */
class FEPDisplayStatusBuilder {
public:
    /**
     * @brief Constructor
     * @param fep Pointer to flight envelope protection system
     */
    explicit FEPDisplayStatusBuilder(FlightEnvelopeProtection* fep);

    ~FEPDisplayStatusBuilder() = default;

    /**
     * @brief Build complete FEP detailed display status
     * @param state Current aircraft state
     * @return Complete FEP detailed display status
     *
     * Aggregates all FEP subsystem data into a single status structure
     * suitable for transmission to cockpit displays.
     */
    FEPDetailedDisplayStatus build(const AircraftState& state);

    /**
     * @brief Set intervention logic for authority data
     * @param logic Pointer to intervention logic
     */
    void setInterventionLogic(FEPInterventionLogic* logic);

    /**
     * @brief Set degraded mode controller for degradation status
     * @param controller Pointer to degraded mode controller
     */
    void setDegradedModeController(FEPDegradedModeController* controller);

    /**
     * @brief Set warning coordinator for intensity data
     * @param coordinator Pointer to warning coordinator
     */
    void setWarningCoordinator(FEPWarningCoordinator* coordinator);

private:
    /**
     * @brief Build speed margins from envelope limits
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return Speed margins for display
     */
    FEPSpeedMargins buildSpeedMargins(const std::vector<EnvelopeLimit>& limits,
                                      const AircraftState& state);

    /**
     * @brief Build AoA margins from envelope limits
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return AoA margins for display
     */
    FEPAoAMargins buildAoAMargins(const std::vector<EnvelopeLimit>& limits,
                                  const AircraftState& state);

    /**
     * @brief Build attitude margins from envelope limits
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return Attitude margins for display
     */
    FEPAttitudeMargins buildAttitudeMargins(const std::vector<EnvelopeLimit>& limits,
                                            const AircraftState& state);

    /**
     * @brief Build load factor margins from envelope limits
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return Load factor margins for display
     */
    FEPLoadFactorMargins buildLoadFactorMargins(const std::vector<EnvelopeLimit>& limits,
                                                const AircraftState& state);

    /**
     * @brief Build protection authority from intervention logic
     * @param limits Current envelope limits
     * @return Protection authority for display
     */
    FEPProtectionAuthority buildProtectionAuthority(const std::vector<EnvelopeLimit>& limits);

    /**
     * @brief Build warning intensity from warning coordinator
     * @param limits Current envelope limits
     * @param state Current aircraft state
     * @return Warning intensity for display
     */
    FEPWarningIntensity buildWarningIntensity(const std::vector<EnvelopeLimit>& limits,
                                              const AircraftState& state);

    /**
     * @brief Build degradation status from degraded mode controller
     * @return Degradation status for display
     */
    FEPDegradationStatus buildDegradationStatus();

    /**
     * @brief Convert envelope limit to margin data
     * @param limit Envelope limit
     * @return Margin data for display
     */
    EnvelopeMarginData limitToMarginData(const EnvelopeLimit& limit);

    /**
     * @brief Calculate margin percentage from limit
     * @param current Current value
     * @param soft Soft limit
     * @param hard Hard limit
     * @return Percentage of margin remaining (0-100)
     */
    double calculateMarginPercentage(double current, double soft, double hard);

    /**
     * @brief Calculate warning intensity from limit proximity
     * @param limit Envelope limit
     * @return Warning intensity (0.0-1.0)
     */
    double calculateWarningIntensity(const EnvelopeLimit& limit);

    /**
     * @brief Find limit by type in limits vector
     * @param limits Vector of envelope limits
     * @param type Limit type to find
     * @return Pointer to limit if found, nullptr otherwise
     */
    const EnvelopeLimit* findLimit(const std::vector<EnvelopeLimit>& limits, LimitType type);

    // FEP subsystem pointers
    FlightEnvelopeProtection* fep_;
    FEPInterventionLogic* intervention_logic_;
    FEPDegradedModeController* degraded_mode_controller_;
    FEPWarningCoordinator* warning_coordinator_;

    // Sequence tracking
    uint32_t sequence_number_;
};

/**
 * @brief Factory function to create FEP display status builder
 * @param fep Pointer to flight envelope protection system
 * @return Unique pointer to builder instance
 */
std::unique_ptr<FEPDisplayStatusBuilder> createFEPDisplayStatusBuilder(
    FlightEnvelopeProtection* fep);

} // namespace ap

#endif // FEP_DISPLAY_STATUS_BUILDER_H
