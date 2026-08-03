#include "timing_validation.h"
#include "fcc_loop_delay_validator.h"
#include "fcc_certification_manager.h"
#include "fcc_cpu_utilization_monitor.h"
#include "fcc_tracking_accuracy_validator.h"
#include "weather_radar_interface.h"
#include "predictive_stall_detector.h"
#include "autopilot_flight_director.h"
#include "stall_protection.h"
#include "mode_annunciation_timing_validator.h"
#include "redundancy_manager.h"

namespace ap {

StatusCode FCCLoopDelayValidator::recordTimestamp(uint64_t, DelayMeasurementPoint, const std::chrono::steady_clock::time_point&) { return StatusCode::OK; }
StatusCode FCCLoopDelayValidator::startMeasurement(uint64_t) { return StatusCode::OK; }
StatusCode FCCLoopDelayValidator::completeMeasurement(uint64_t, FlightPhase, AutopilotMode, bool) { return StatusCode::OK; }

FCCCertificationManager::FCCCertificationManager() = default;
StatusCode FCCCertificationManager::initialize() { return StatusCode::OK; }
void FCCCertificationManager::setContinuousValidation(bool) {}

bool LogicalPartitionManager::detectUnauthorizedInterference(unsigned int, unsigned int, const std::string&) { return false; }

ModeAnnunciationManager::~ModeAnnunciationManager() = default;

StatusCode FCCCpuUtilizationMonitor::recordSample(FlightPhase, AutopilotMode, bool, double) { return StatusCode::OK; }

StatusCode FCCTrackingAccuracyValidator::recordSample(double, double, double, double, FlightPhase, double, const WindConditions&) { return StatusCode::OK; }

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

bool RedundancyManager::isHealthy() const { return true; }

} // namespace ap
