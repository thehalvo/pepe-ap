#include "timing_validation.h"
#include "weather_radar_interface.h"
#include "predictive_stall_detector.h"
#include "autopilot_flight_director.h"
#include "stall_protection.h"
#include "mode_annunciation_timing_validator.h"

namespace ap {

bool LogicalPartitionManager::detectUnauthorizedInterference(unsigned int, unsigned int, const std::string&) { return false; }

ModeAnnunciationManager::~ModeAnnunciationManager() = default;

WeatherRadarMode WeatherRadarInterface::getCurrentMode() const { return WeatherRadarMode::STANDBY; }
bool WeatherRadarInterface::isWeatherHazardOnFlightPath(double) const { return false; }

PredictiveStallDetector::PredictiveStallDetector() = default;
void PredictiveStallDetector::setPredictionWindow(double) {}
bool PredictiveStallDetector::update(const AircraftState&, KalmanFilter*) { return true; }
double PredictiveStallDetector::getStallAoA() const { return 15.0; }
double PredictiveStallDetector::getTimeToStall() const { return 10.0; }
double PredictiveStallDetector::getPredictionConfidence() const { return 1.0; }
bool PredictiveStallDetector::isPredictedStallDetected() const { return false; }
double PredictiveStallDetector::getPredictedStallMarginPercent() const { return 100.0; }

std::unique_ptr<PredictiveStallDetector> createPredictiveStallDetector() {
    return std::make_unique<PredictiveStallDetector>();
}

} // namespace ap
