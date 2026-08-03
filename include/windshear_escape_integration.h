#pragma once

#include "ap_types.h"

#include <map>
#include <memory>
#include <string>
#include <thread>

namespace ap {

class AuralAlertSystem;
class AutopilotFlightDirector;
class FlightControlComputer;
class FlightEnvelopeProtection;
class ModeLogic;
class SensorInterface;
class StallProtectionSystem;
class WeatherRadarInterface;
class WindshearEscapeGuidance;

class WindshearEscapeIntegration {
public:
    static StatusCode initializeIntegration(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape,
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<FlightControlComputer> fcc);

    static StatusCode connectEnvelopeProtection(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape,
        std::shared_ptr<FlightEnvelopeProtection> fep,
        std::shared_ptr<StallProtectionSystem> sps);

    static StatusCode connectSensorSystems(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape,
        std::shared_ptr<WeatherRadarInterface> weather_radar,
        std::shared_ptr<AuralAlertSystem> aural_alerts);

    static std::unique_ptr<std::thread> createMonitoringThread(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape,
        std::shared_ptr<SensorInterface> sensor_interface,
        double update_rate_hz = 50.0);

    static StatusCode configureModeLogic(ModeLogic* mode_logic);

    static bool performIntegratedTest(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape,
        std::shared_ptr<AutopilotFlightDirector> afd,
        std::shared_ptr<FlightControlComputer> fcc);

    static std::map<std::string, std::string> generateCertificationEvidence(
        std::shared_ptr<WindshearEscapeGuidance> windshear_escape);
};

} // namespace ap
