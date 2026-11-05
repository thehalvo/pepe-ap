#ifndef SPS_AUTOPILOT_INTERFACE_H
#define SPS_AUTOPILOT_INTERFACE_H

#include "stall_protection.h"

#include <memory>

namespace ap {

class AutopilotFlightDirector;
class FlightControlComputer;

/**
 * Connects SPS coordination to the configured AFDM and FCC instances.
 */
class AFDMFCCSPSAutopilotInterface final : public IAutopilotInterface {
public:
    AFDMFCCSPSAutopilotInterface(
        std::shared_ptr<StallProtectionSystem> sps,
        std::shared_ptr<AutopilotFlightDirector> afdm,
        std::shared_ptr<FlightControlComputer> fcc);

    bool isConfigured() const;

    bool isAutopilotEngaged() const override;
    AutopilotMode getCurrentMode() const override;
    double getAutopilotPitchCommand() const override;
    StatusCode requestDisconnect(AutopilotDisconnectReason reason) override;
    StatusCode notifyOverrideActivation(
        SPSOverrideAuthority authority,
        double sps_pitch_command) override;
    StatusCode notifyOverrideDeactivation() override;
    StatusCode requestModeChange(
        AutopilotMode target_mode,
        const std::string& reason) override;

private:
    bool isFCCProtectionPathConnected() const;

    std::weak_ptr<StallProtectionSystem> sps_;
    std::weak_ptr<AutopilotFlightDirector> afdm_;
    std::weak_ptr<FlightControlComputer> fcc_;
};

} // namespace ap

#endif
