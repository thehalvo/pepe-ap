#include "autopilot_performance_metrics.h"
#include "logger.h"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {

double unknownMetric() {
    return std::numeric_limits<double>::quiet_NaN();
}

double mapMetric(const std::map<std::string, double>& values,
                 const std::string& name) {
    const auto it = values.find(name);
    return it == values.end() ? unknownMetric() : it->second;
}

bool finitePositive(double value) {
    return std::isfinite(value) && value > 0.0;
}

}

namespace ap {

AutopilotPerformanceMetrics::AutopilotPerformanceMetrics()
    : perfTools_(PerformanceMeasurementTools::getInstance())
    , measuring_(false)
    , realTimeAlertsEnabled_(false) {
    
    // Register all autopilot components with performance measurement tools
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::FCC, 
                                "Flight Control Computer", DesignAssuranceLevel::DAL_A);
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::AFD_MODE_MANAGER,
                                "Autopilot Flight Director", DesignAssuranceLevel::DAL_B);
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::SENSOR_INTERFACE,
                                "Sensor Interface", DesignAssuranceLevel::DAL_A);
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::DATA_FUSION,
                                "Data Fusion", DesignAssuranceLevel::DAL_A);
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::FEP,
                                "Flight Envelope Protection", DesignAssuranceLevel::DAL_A);
    perfTools_.registerComponent(PerformanceMeasurementTools::ComponentType::STALL_PROTECTION,
                                "Stall Protection System", DesignAssuranceLevel::DAL_A);
    
    // Register DO-178C performance requirements
    auto fccReqs = DO178CPerformanceRequirements::getFCCRequirements();
    for (const auto& req : fccReqs) {
        perfTools_.registerRequirement(req);
    }
    
    auto afdReqs = DO178CPerformanceRequirements::getAFDRequirements();
    for (const auto& req : afdReqs) {
        perfTools_.registerRequirement(req);
    }
    
    auto sensorReqs = DO178CPerformanceRequirements::getSensorInterfaceRequirements();
    for (const auto& req : sensorReqs) {
        perfTools_.registerRequirement(req);
    }
    
    auto fepReqs = DO178CPerformanceRequirements::getFEPRequirements();
    for (const auto& req : fepReqs) {
        perfTools_.registerRequirement(req);
    }
    
    auto stallReqs = DO178CPerformanceRequirements::getStallProtectionRequirements();
    for (const auto& req : stallReqs) {
        perfTools_.registerRequirement(req);
    }
}

AutopilotPerformanceMetrics::~AutopilotPerformanceMetrics() {
    if (measuring_) {
        stopMeasurement();
    }
}

void AutopilotPerformanceMetrics::registerFCC(std::shared_ptr<FlightControlComputer> fcc) {
    fcc_ = fcc;
}

void AutopilotPerformanceMetrics::registerAFD(std::shared_ptr<AutopilotFlightDirector> afd) {
    afd_ = afd;
}

void AutopilotPerformanceMetrics::registerSensorInterface(std::shared_ptr<SensorInterface> sensors) {
    sensors_ = sensors;
}

void AutopilotPerformanceMetrics::registerFEP(std::shared_ptr<FlightEnvelopeProtection> fep) {
    fep_ = fep;
}

void AutopilotPerformanceMetrics::registerStallProtection(std::shared_ptr<StallProtectionSystem> sps) {
    sps_ = sps;
}

void AutopilotPerformanceMetrics::startMeasurement() {
    measuring_ = true;
    measurementStartTime_ = std::chrono::high_resolution_clock::now();
    lastCycleTime_ = measurementStartTime_;
    
    // Clear historical data
    fccHistory_.clear();
    afdHistory_.clear();
    sensorHistory_.clear();
    fepHistory_.clear();
    stallHistory_.clear();

    currentProfile_ = SystemPerformanceProfile{};
    currentProfile_.fccMetrics.cycleTime = unknownMetric();
    currentProfile_.fccMetrics.sensorToActuatorLatency = unknownMetric();
    currentProfile_.fccMetrics.cpuUtilization = unknownMetric();
    currentProfile_.fccMetrics.altitudeHoldAccuracy = unknownMetric();
    currentProfile_.fccMetrics.headingHoldAccuracy = unknownMetric();
    currentProfile_.afdMetrics.modeTransitionTime = unknownMetric();
    currentProfile_.afdMetrics.pilotOverrideResponseTime = unknownMetric();
    currentProfile_.afdMetrics.annunciationUpdateTime = unknownMetric();
    currentProfile_.sensorMetrics.updateRate = unknownMetric();
    currentProfile_.sensorMetrics.invalidDataDetectionTime = unknownMetric();
    currentProfile_.sensorMetrics.endToEndLatency = unknownMetric();
    currentProfile_.sensorMetrics.airspeedAccuracy = unknownMetric();
    currentProfile_.sensorMetrics.positionAccuracy = unknownMetric();
    currentProfile_.fepMetrics.interventionTiming = unknownMetric();
    currentProfile_.fepMetrics.aoaControlAccuracy = unknownMetric();
    currentProfile_.fepMetrics.overspeedPreventionMargin = unknownMetric();
    currentProfile_.stallMetrics.warningMargin = unknownMetric();
    currentProfile_.stallMetrics.stickPusherResponseTime = unknownMetric();
    currentProfile_.stallMetrics.warningToStallTime = unknownMetric();
    currentProfile_.pilotInputToControlSurfaceLatency = unknownMetric();
    currentProfile_.sensorToProtectionResponseLatency = unknownMetric();
    currentProfile_.systemCpuUtilization = unknownMetric();
    currentProfile_.systemMemoryUsage = unknownMetric();
    
    // Start component-specific monitoring
    perfTools_.startCPUProfiling();
    perfTools_.startMemoryProfiling();
    
    Logger::info("Performance measurement started");
}

void AutopilotPerformanceMetrics::stopMeasurement() {
    measuring_ = false;
    
    perfTools_.stopCPUProfiling();
    perfTools_.stopMemoryProfiling();
    
    Logger::info("Performance measurement stopped");
}

void AutopilotPerformanceMetrics::recordCycle() {
    if (!measuring_) return;

    std::lock_guard<std::mutex> lock(metricsMutex_);
    
    // Update timestamp
    currentProfile_.timestamp = std::chrono::system_clock::now();
    
    // Measure each component
    measureFCCPerformance();
    measureAFDPerformance();
    measureSensorPerformance();
    measureFEPPerformance();
    measureStallProtectionPerformance();
    measureEndToEndLatency();
    
    // Check DO-178C compliance
    currentProfile_.meetsDO178CRequirements = checkDO178CCompliance();
    currentProfile_.violations = getDO178CViolations();
    
    lastCycleTime_ = std::chrono::high_resolution_clock::now();
    
    // Alert on violations if enabled
    if (realTimeAlertsEnabled_ && !currentProfile_.violations.empty()) {
        for (const auto& violation : currentProfile_.violations) {
            if (alertCallback_) {
                alertCallback_(violation);
            }
        }
    }
}

void AutopilotPerformanceMetrics::measureFCCPerformance() {
    FCCPerformanceData& metrics = currentProfile_.fccMetrics;

    metrics.measurementAvailable = false;
    if (!fcc_) {
        metrics.meetsDALRequirements = false;
        return;
    }

    metrics.cycleTime = fcc_->getLastExecutionDuration();
    metrics.sensorToActuatorLatency = fcc_->getInputToOutputLatency();
    metrics.cpuUtilization = fcc_->getCpuUtilization();
    metrics.altitudeHoldAccuracy = std::abs(fcc_->getAltitudeTrackingError());
    metrics.headingHoldAccuracy = std::abs(fcc_->getHeadingTrackingError());
    metrics.missedDeadlines = metrics.cycleTime > RequirementThresholds::MAX_FCC_CYCLE_TIME_MS ? 1 : 0;

    const auto cpuProfile = perfTools_.getCPUProfile(PerformanceMeasurementTools::ComponentType::FCC);
    metrics.measurementAvailable = cpuProfile.sampleCount > 0 &&
                                   finitePositive(metrics.cycleTime) &&
                                   std::isfinite(metrics.sensorToActuatorLatency) &&
                                   metrics.sensorToActuatorLatency >= 0.0 &&
                                   std::isfinite(metrics.cpuUtilization) &&
                                   std::isfinite(metrics.altitudeHoldAccuracy) &&
                                   std::isfinite(metrics.headingHoldAccuracy);
    metrics.meetsDALRequirements = metrics.measurementAvailable &&
        metrics.cycleTime <= RequirementThresholds::MAX_FCC_CYCLE_TIME_MS &&
        metrics.sensorToActuatorLatency <= RequirementThresholds::MAX_SENSOR_TO_ACTUATOR_LATENCY_MS &&
        metrics.cpuUtilization <= RequirementThresholds::MAX_CPU_UTILIZATION_PERCENT &&
        metrics.altitudeHoldAccuracy <= RequirementThresholds::MAX_ALTITUDE_ERROR_FT &&
        metrics.headingHoldAccuracy <= RequirementThresholds::MAX_HEADING_ERROR_DEG;
    
    fccHistory_.push_back(metrics);
}

void AutopilotPerformanceMetrics::measureAFDPerformance() {
    AFDPerformanceData& metrics = currentProfile_.afdMetrics;

    metrics.measurementAvailable = false;
    metrics.smoothTransitions = false;
    if (!afd_) {
        return;
    }

    const auto timing = afd_->getTimingMetrics();
    const auto overrides = afd_->getOverrideMetrics();

    metrics.modeTransitionTime = mapMetric(timing, "mode_engagement_time_ms");
    metrics.pilotOverrideResponseTime = mapMetric(timing, "pilot_override_time_ms");
    if (!finitePositive(metrics.pilotOverrideResponseTime)) {
        metrics.pilotOverrideResponseTime = mapMetric(overrides, "detection_time_ms");
    }
    metrics.annunciationUpdateTime = mapMetric(timing, "annunciation_delivery_confirmed") == 1.0
        ? mapMetric(timing, "annunciation_time_ms") : unknownMetric();
    metrics.modeTransitionCount = static_cast<size_t>(std::max(
        0.0, mapMetric(timing, "successful_transitions_count")));
    metrics.pilotOverrideCount = static_cast<size_t>(std::max(
        0.0, mapMetric(overrides, "override_count")));

    const auto handover = timing.find("handover_validation_passed");
    const auto transition_violations = timing.find("timing_violations_count");
    metrics.smoothTransitions = handover != timing.end() && handover->second > 0.0 &&
                                (transition_violations == timing.end() ||
                                 transition_violations->second == 0.0);
    metrics.measurementAvailable = finitePositive(metrics.modeTransitionTime) &&
                                   finitePositive(metrics.pilotOverrideResponseTime) &&
                                   finitePositive(metrics.annunciationUpdateTime);
    
    afdHistory_.push_back(metrics);
}

void AutopilotPerformanceMetrics::measureSensorPerformance() {
    SensorPerformanceData& metrics = currentProfile_.sensorMetrics;

    metrics.measurementAvailable = false;
    if (!sensors_) {
        return;
    }

    const auto sensor_metrics = sensors_->getPerformanceMetrics();
    metrics.updateRate = sensor_metrics.avg_update_rate_hz;
    metrics.invalidDataDetectionTime = sensor_metrics.fault_detection_latency_ms;
    metrics.endToEndLatency = sensor_metrics.max_pipeline_latency_ms;
    metrics.airspeedAccuracy = sensor_metrics.max_airspeed_error_knots;
    metrics.positionAccuracy = sensor_metrics.max_position_error_m;
    metrics.dataDropouts = static_cast<size_t>(std::max(0, sensor_metrics.rate_violations));
    metrics.failoverEvents = static_cast<size_t>(std::max(0, sensor_metrics.fault_detections));
    metrics.measurementAvailable = sensor_metrics.total_updates > 0 &&
                                   sensor_metrics.airspeed_accuracy_measurement_available &&
                                   sensor_metrics.position_accuracy_measurement_available &&
                                   finitePositive(metrics.updateRate) &&
                                   finitePositive(metrics.invalidDataDetectionTime) &&
                                   finitePositive(metrics.endToEndLatency);
    
    sensorHistory_.push_back(metrics);
}

void AutopilotPerformanceMetrics::measureFEPPerformance() {
    FEPPerformanceData& metrics = currentProfile_.fepMetrics;

    metrics = {};
    metrics.interventionTiming = unknownMetric();
    metrics.aoaControlAccuracy = unknownMetric();
    metrics.overspeedPreventionMargin = unknownMetric();
    if (!fep_) {
        return;
    }

    const auto timing = fep_->getInterventionTimingEvidence();
    metrics.interventionTiming = timing.latest_response_time_ms;
    metrics.aoaControlAccuracy = fep_->getLastAoAControlErrorDegrees();
    metrics.interventionCount = timing.delivered_events;
    metrics.pendingInterventions = timing.pending_events;
    metrics.timingViolations = timing.timing_violations;

    for (const auto& limit : fep_->getLimits()) {
        if (limit.type == LimitType::MAX_SPEED &&
            std::isfinite(limit.current_value) && limit.current_value > 0.0 &&
            std::isfinite(limit.hard_limit)) {
            metrics.overspeedPreventionMargin = limit.hard_limit - limit.current_value;
            break;
        }
    }

    metrics.measurementAvailable = metrics.interventionCount > 0 &&
                                   metrics.pendingInterventions == 0 &&
                                   std::isfinite(metrics.interventionTiming) &&
                                   std::isfinite(metrics.aoaControlAccuracy) &&
                                   std::isfinite(metrics.overspeedPreventionMargin);
    metrics.meetsTimingRequirements = metrics.measurementAvailable &&
        metrics.timingViolations == 0 &&
        metrics.interventionTiming <= RequirementThresholds::MAX_FEP_INTERVENTION_TIME_MS;
    
    fepHistory_.push_back(metrics);
}

void AutopilotPerformanceMetrics::measureStallProtectionPerformance() {
    StallProtectionPerformanceData& metrics = currentProfile_.stallMetrics;

    metrics.measurementAvailable = false;
    metrics.nuisanceWarnings = false;
    if (!sps_) {
        return;
    }

    const auto stall_metrics = sps_->getPerformanceMetrics();
    metrics.warningMargin = mapMetric(stall_metrics, "last_activation_margin");
    metrics.stickPusherResponseTime = mapMetric(stall_metrics, "last_pusher_response_time_ms");
    metrics.warningToStallTime = mapMetric(stall_metrics, "average_warning_lead_time_sec");
    metrics.warningActivations = static_cast<size_t>(std::max(
        0.0, mapMetric(stall_metrics, "warning_activation_count")));
    metrics.pusherActivations = static_cast<size_t>(std::max(
        0.0, mapMetric(stall_metrics, "pusher_activation_count")));
    metrics.nuisanceWarnings = mapMetric(stall_metrics, "total_nuisance_activations") > 0.0;
    metrics.measurementAvailable = finitePositive(mapMetric(stall_metrics, "total_updates")) &&
                                   finitePositive(metrics.warningMargin) &&
                                   finitePositive(metrics.stickPusherResponseTime) &&
                                   finitePositive(metrics.warningToStallTime) &&
                                   metrics.warningActivations > 0;
    
    stallHistory_.push_back(metrics);
}

void AutopilotPerformanceMetrics::measureEndToEndLatency() {
    currentProfile_.pilotInputToControlSurfaceLatency = unknownMetric();
    if (currentProfile_.afdMetrics.measurementAvailable &&
        currentProfile_.fccMetrics.measurementAvailable) {
        currentProfile_.pilotInputToControlSurfaceLatency =
            currentProfile_.afdMetrics.pilotOverrideResponseTime +
            currentProfile_.fccMetrics.cycleTime;
    }

    // The intervention interval already begins at the contributing sensor sample.
    currentProfile_.sensorToProtectionResponseLatency =
        currentProfile_.fepMetrics.interventionTiming;

    currentProfile_.systemCpuUtilization = currentProfile_.fccMetrics.measurementAvailable
        ? currentProfile_.fccMetrics.cpuUtilization
        : unknownMetric();
    
    auto memProfile = perfTools_.getMemoryProfile(PerformanceMeasurementTools::ComponentType::FCC);
    currentProfile_.systemMemoryUsage = memProfile.currentHeapUsage / (1024.0 * 1024.0); // Convert to MB
}

AutopilotPerformanceMetrics::SystemPerformanceProfile 
AutopilotPerformanceMetrics::getCurrentProfile() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_;
}

AutopilotPerformanceMetrics::FCCPerformanceData 
AutopilotPerformanceMetrics::getFCCMetrics() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_.fccMetrics;
}

AutopilotPerformanceMetrics::AFDPerformanceData 
AutopilotPerformanceMetrics::getAFDMetrics() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_.afdMetrics;
}

AutopilotPerformanceMetrics::SensorPerformanceData 
AutopilotPerformanceMetrics::getSensorMetrics() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_.sensorMetrics;
}

AutopilotPerformanceMetrics::FEPPerformanceData 
AutopilotPerformanceMetrics::getFEPMetrics() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_.fepMetrics;
}

AutopilotPerformanceMetrics::StallProtectionPerformanceData 
AutopilotPerformanceMetrics::getStallMetrics() const {
    std::lock_guard<std::mutex> lock(metricsMutex_);
    return currentProfile_.stallMetrics;
}

bool AutopilotPerformanceMetrics::checkDO178CCompliance() const {
    return verifyFCCRequirements() &&
           verifyAFDRequirements() &&
           verifySensorRequirements() &&
           verifyFEPRequirements() &&
           verifyStallProtectionRequirements();
}

std::vector<std::string> AutopilotPerformanceMetrics::getDO178CViolations() const {
    std::vector<std::string> violations;
    
    // Check FCC requirements
    if (!verifyFCCRequirements()) {
        if (!currentProfile_.fccMetrics.measurementAvailable) {
            violations.push_back("FCC timing measurement is unavailable");
        }
        if (currentProfile_.fccMetrics.cycleTime > RequirementThresholds::MAX_FCC_CYCLE_TIME_MS) {
            violations.push_back("FCC cycle time exceeds 20ms limit: " + 
                               std::to_string(currentProfile_.fccMetrics.cycleTime) + "ms");
        }
        if (currentProfile_.fccMetrics.sensorToActuatorLatency > RequirementThresholds::MAX_SENSOR_TO_ACTUATOR_LATENCY_MS) {
            violations.push_back("Sensor-to-actuator latency exceeds 40ms limit: " +
                               std::to_string(currentProfile_.fccMetrics.sensorToActuatorLatency) + "ms");
        }
        if (currentProfile_.fccMetrics.cpuUtilization > RequirementThresholds::MAX_CPU_UTILIZATION_PERCENT) {
            violations.push_back("CPU utilization exceeds 70% limit: " +
                               std::to_string(currentProfile_.fccMetrics.cpuUtilization) + "%");
        }
    }
    
    // Check AFD requirements
    if (!verifyAFDRequirements()) {
        if (!currentProfile_.afdMetrics.measurementAvailable) {
            violations.push_back("AFD timing measurement is unavailable");
        }
        if (currentProfile_.afdMetrics.modeTransitionTime > RequirementThresholds::MAX_MODE_TRANSITION_TIME_MS) {
            violations.push_back("AFD mode transition time exceeds 1s limit: " +
                               std::to_string(currentProfile_.afdMetrics.modeTransitionTime) + "ms");
        }
        if (currentProfile_.afdMetrics.pilotOverrideResponseTime > RequirementThresholds::MAX_PILOT_OVERRIDE_RESPONSE_MS) {
            violations.push_back("Pilot override response time exceeds 100ms limit: " +
                               std::to_string(currentProfile_.afdMetrics.pilotOverrideResponseTime) + "ms");
        }
    }
    
    // Check sensor requirements
    if (!verifySensorRequirements()) {
        if (!currentProfile_.sensorMetrics.measurementAvailable) {
            violations.push_back("Sensor timing or accuracy measurement is unavailable");
        }
        if (currentProfile_.sensorMetrics.updateRate < RequirementThresholds::MIN_SENSOR_UPDATE_RATE_HZ) {
            violations.push_back("Sensor update rate below 40Hz minimum: " +
                               std::to_string(currentProfile_.sensorMetrics.updateRate) + "Hz");
        }
        if (currentProfile_.sensorMetrics.endToEndLatency > RequirementThresholds::MAX_SENSOR_PIPELINE_LATENCY_MS) {
            violations.push_back("Sensor pipeline latency exceeds 50ms limit: " +
                               std::to_string(currentProfile_.sensorMetrics.endToEndLatency) + "ms");
        }
    }
    
    // Check FEP requirements
    if (!verifyFEPRequirements()) {
        if (!currentProfile_.fepMetrics.measurementAvailable) {
            violations.push_back("FEP timing or accuracy measurement is unavailable");
        }
        if (currentProfile_.fepMetrics.timingViolations > 0) {
            violations.push_back(std::to_string(currentProfile_.fepMetrics.timingViolations) +
                                 " FEP interventions exceeded the 200 ms deadline");
        }
    }
    
    // Check stall protection requirements
    if (!verifyStallProtectionRequirements()) {
        if (!currentProfile_.stallMetrics.measurementAvailable) {
            violations.push_back("Stall protection timing measurement is unavailable");
        }
        if (currentProfile_.stallMetrics.warningMargin < RequirementThresholds::MIN_STALL_WARNING_MARGIN_KTS) {
            violations.push_back("Stall warning margin below 5 knot minimum: " +
                               std::to_string(currentProfile_.stallMetrics.warningMargin) + " knots");
        }
        if (currentProfile_.stallMetrics.stickPusherResponseTime > RequirementThresholds::MAX_STICK_PUSHER_RESPONSE_MS) {
            violations.push_back("Stick pusher response time exceeds 1s limit: " +
                               std::to_string(currentProfile_.stallMetrics.stickPusherResponseTime) + "ms");
        }
    }
    
    return violations;
}

bool AutopilotPerformanceMetrics::verifyFCCRequirements() const {
    return currentProfile_.fccMetrics.measurementAvailable &&
           currentProfile_.fccMetrics.cycleTime <= RequirementThresholds::MAX_FCC_CYCLE_TIME_MS &&
           currentProfile_.fccMetrics.sensorToActuatorLatency <= RequirementThresholds::MAX_SENSOR_TO_ACTUATOR_LATENCY_MS &&
           currentProfile_.fccMetrics.cpuUtilization <= RequirementThresholds::MAX_CPU_UTILIZATION_PERCENT &&
           currentProfile_.fccMetrics.altitudeHoldAccuracy <= RequirementThresholds::MAX_ALTITUDE_ERROR_FT &&
           currentProfile_.fccMetrics.headingHoldAccuracy <= RequirementThresholds::MAX_HEADING_ERROR_DEG;
}

bool AutopilotPerformanceMetrics::verifyAFDRequirements() const {
    return currentProfile_.afdMetrics.measurementAvailable &&
           currentProfile_.afdMetrics.modeTransitionTime <= RequirementThresholds::MAX_MODE_TRANSITION_TIME_MS &&
           currentProfile_.afdMetrics.pilotOverrideResponseTime <= RequirementThresholds::MAX_PILOT_OVERRIDE_RESPONSE_MS &&
           currentProfile_.afdMetrics.annunciationUpdateTime <= RequirementThresholds::MAX_ANNUNCIATION_UPDATE_MS &&
           currentProfile_.afdMetrics.smoothTransitions;
}

bool AutopilotPerformanceMetrics::verifySensorRequirements() const {
    return currentProfile_.sensorMetrics.measurementAvailable &&
           currentProfile_.sensorMetrics.updateRate >= RequirementThresholds::MIN_SENSOR_UPDATE_RATE_HZ &&
           currentProfile_.sensorMetrics.invalidDataDetectionTime <= RequirementThresholds::MAX_INVALID_DATA_DETECTION_MS &&
           currentProfile_.sensorMetrics.endToEndLatency <= RequirementThresholds::MAX_SENSOR_PIPELINE_LATENCY_MS &&
           currentProfile_.sensorMetrics.airspeedAccuracy <= RequirementThresholds::MAX_AIRSPEED_ERROR_KTS &&
           currentProfile_.sensorMetrics.positionAccuracy <= RequirementThresholds::MAX_POSITION_ERROR_M;
}

bool AutopilotPerformanceMetrics::verifyFEPRequirements() const {
    return currentProfile_.fepMetrics.measurementAvailable &&
           currentProfile_.fepMetrics.interventionTiming <= RequirementThresholds::MAX_FEP_INTERVENTION_TIME_MS &&
           currentProfile_.fepMetrics.aoaControlAccuracy <= RequirementThresholds::MAX_AOA_CONTROL_ERROR_DEG &&
           currentProfile_.fepMetrics.overspeedPreventionMargin >= RequirementThresholds::MIN_OVERSPEED_PREVENTION_MARGIN_KTS &&
           currentProfile_.fepMetrics.meetsTimingRequirements;
}

bool AutopilotPerformanceMetrics::verifyStallProtectionRequirements() const {
    return currentProfile_.stallMetrics.measurementAvailable &&
           currentProfile_.stallMetrics.warningMargin >= RequirementThresholds::MIN_STALL_WARNING_MARGIN_KTS &&
           currentProfile_.stallMetrics.stickPusherResponseTime <= RequirementThresholds::MAX_STICK_PUSHER_RESPONSE_MS &&
           currentProfile_.stallMetrics.warningToStallTime >= RequirementThresholds::MIN_WARNING_TO_STALL_TIME_S &&
           !currentProfile_.stallMetrics.nuisanceWarnings;
}

void AutopilotPerformanceMetrics::generatePerformanceReport(const std::string& filename) const {
    std::ofstream report(filename);
    if (!report.is_open()) {
        Logger::error("Failed to open performance report file: " + filename);
        return;
    }
    
    report << "=== Pepe Autopilot Performance Report ===\n";
    report << "Generated: " << std::chrono::system_clock::now().time_since_epoch().count() << "\n\n";
    
    auto profile = getCurrentProfile();
    
    // FCC Performance
    report << "1. Flight Control Computer (FCC) Performance\n";
    report << "   Cycle Time: " << profile.fccMetrics.cycleTime << " ms (Limit: " 
           << RequirementThresholds::MAX_FCC_CYCLE_TIME_MS << " ms)\n";
    report << "   Sensor-to-Actuator Latency: " << profile.fccMetrics.sensorToActuatorLatency 
           << " ms (Limit: " << RequirementThresholds::MAX_SENSOR_TO_ACTUATOR_LATENCY_MS << " ms)\n";
    report << "   CPU Utilization: " << profile.fccMetrics.cpuUtilization 
           << "% (Limit: " << RequirementThresholds::MAX_CPU_UTILIZATION_PERCENT << "%)\n";
    report << "   Altitude Hold Accuracy: ±" << profile.fccMetrics.altitudeHoldAccuracy << " ft\n";
    report << "   Heading Hold Accuracy: ±" << profile.fccMetrics.headingHoldAccuracy << "°\n";
    report << "   Meets DAL Requirements: " << (profile.fccMetrics.meetsDALRequirements ? "YES" : "NO") << "\n\n";
    
    // AFD Performance
    report << "2. Autopilot Flight Director (AFD) Performance\n";
    report << "   Mode Transition Time: " << profile.afdMetrics.modeTransitionTime 
           << " ms (Limit: " << RequirementThresholds::MAX_MODE_TRANSITION_TIME_MS << " ms)\n";
    report << "   Pilot Override Response: " << profile.afdMetrics.pilotOverrideResponseTime 
           << " ms (Limit: " << RequirementThresholds::MAX_PILOT_OVERRIDE_RESPONSE_MS << " ms)\n";
    report << "   Annunciation Update: " << profile.afdMetrics.annunciationUpdateTime 
           << " ms (Limit: " << RequirementThresholds::MAX_ANNUNCIATION_UPDATE_MS << " ms)\n";
    report << "   Mode Transitions: " << profile.afdMetrics.modeTransitionCount << "\n";
    report << "   Pilot Overrides: " << profile.afdMetrics.pilotOverrideCount << "\n\n";
    
    // Sensor Performance
    report << "3. Sensor Interface Performance\n";
    report << "   Update Rate: " << profile.sensorMetrics.updateRate 
           << " Hz (Min: " << RequirementThresholds::MIN_SENSOR_UPDATE_RATE_HZ << " Hz)\n";
    report << "   Invalid Data Detection: " << profile.sensorMetrics.invalidDataDetectionTime 
           << " ms (Limit: " << RequirementThresholds::MAX_INVALID_DATA_DETECTION_MS << " ms)\n";
    report << "   End-to-End Latency: " << profile.sensorMetrics.endToEndLatency 
           << " ms (Limit: " << RequirementThresholds::MAX_SENSOR_PIPELINE_LATENCY_MS << " ms)\n";
    report << "   Airspeed Accuracy: ±" << profile.sensorMetrics.airspeedAccuracy << " knots\n";
    report << "   Position Accuracy: ±" << profile.sensorMetrics.positionAccuracy << " meters\n\n";
    
    // FEP Performance
    report << "4. Flight Envelope Protection (FEP) Performance\n";
    report << "   Intervention Timing: " << profile.fepMetrics.interventionTiming 
           << " ms (Limit: " << RequirementThresholds::MAX_FEP_INTERVENTION_TIME_MS << " ms)\n";
    report << "   AoA Control Accuracy: ±" << profile.fepMetrics.aoaControlAccuracy << "°\n";
    report << "   Overspeed Prevention Margin: " << profile.fepMetrics.overspeedPreventionMargin << " knots\n";
    report << "   Interventions: " << profile.fepMetrics.interventionCount << "\n";
    report << "   Awaiting delivery: " << profile.fepMetrics.pendingInterventions << "\n";
    report << "   Missed deadlines: " << profile.fepMetrics.timingViolations << "\n";
    report << "   False Positives: " << profile.fepMetrics.falsePositives << "\n\n";
    
    // Stall Protection Performance
    report << "5. Stall Protection Performance\n";
    report << "   Warning Margin: " << profile.stallMetrics.warningMargin 
           << " knots (Min: " << RequirementThresholds::MIN_STALL_WARNING_MARGIN_KTS << " knots)\n";
    report << "   Stick Pusher Response: " << profile.stallMetrics.stickPusherResponseTime 
           << " ms (Limit: " << RequirementThresholds::MAX_STICK_PUSHER_RESPONSE_MS << " ms)\n";
    report << "   Warning-to-Stall Time: " << profile.stallMetrics.warningToStallTime << " seconds\n";
    report << "   Warning Activations: " << profile.stallMetrics.warningActivations << "\n";
    report << "   Pusher Activations: " << profile.stallMetrics.pusherActivations << "\n\n";
    
    // System-wide Performance
    report << "6. System-wide Performance\n";
    report << "   Pilot Input to Control Surface Latency: " 
           << profile.pilotInputToControlSurfaceLatency << " ms\n";
    report << "   Sensor to Protection Response Latency: " 
           << profile.sensorToProtectionResponseLatency << " ms\n";
    report << "   System CPU Utilization: " << profile.systemCpuUtilization << "%\n";
    report << "   System Memory Usage: " << profile.systemMemoryUsage << " MB\n\n";
    
    // DO-178C Compliance
    report << "7. DO-178C Compliance Status\n";
    report << "   Overall Compliance: " << (profile.meetsDO178CRequirements ? "PASS" : "FAIL") << "\n";
    if (!profile.violations.empty()) {
        report << "   Violations:\n";
        for (const auto& violation : profile.violations) {
            report << "   - " << violation << "\n";
        }
    }
    
    report.close();
    Logger::info("Performance report generated: " + filename);
}

void AutopilotPerformanceMetrics::generateComplianceMatrix(const std::string& filename) const {
    std::ofstream matrix(filename);
    if (!matrix.is_open()) {
        Logger::error("Failed to open compliance matrix file: " + filename);
        return;
    }
    
    matrix << "Requirement ID,Description,Limit,Measured,Status\n";
    
    auto profile = getCurrentProfile();
    
    // FCC Requirements
    matrix << "FCC-PERF-001,FCC cycle time,<20ms," 
           << profile.fccMetrics.cycleTime << "ms,"
           << (profile.fccMetrics.cycleTime <= 20.0 ? "PASS" : "FAIL") << "\n";
    
    matrix << "FCC-PERF-002,Sensor-to-actuator latency,<40ms,"
           << profile.fccMetrics.sensorToActuatorLatency << "ms,"
           << (profile.fccMetrics.sensorToActuatorLatency <= 40.0 ? "PASS" : "FAIL") << "\n";
    
    matrix << "FCC-PERF-003,CPU utilization,<70%,"
           << profile.fccMetrics.cpuUtilization << "%,"
           << (profile.fccMetrics.cpuUtilization <= 70.0 ? "PASS" : "FAIL") << "\n";
    
    // AFD Requirements
    matrix << "AFD-PERF-001,Mode transition time,<1000ms,"
           << profile.afdMetrics.modeTransitionTime << "ms,"
           << (profile.afdMetrics.modeTransitionTime <= 1000.0 ? "PASS" : "FAIL") << "\n";
    
    matrix << "AFD-PERF-002,Pilot override response,<100ms,"
           << profile.afdMetrics.pilotOverrideResponseTime << "ms,"
           << (profile.afdMetrics.pilotOverrideResponseTime <= 100.0 ? "PASS" : "FAIL") << "\n";
    
    // Continue for all requirements...
    
    matrix.close();
    Logger::info("Compliance matrix generated: " + filename);
}

void AutopilotPerformanceMetrics::exportDetailedMetrics(const std::string& filename) const {
    // Export to performance measurement tools
    perfTools_.exportMetricsToCSV(filename);
}

void AutopilotPerformanceMetrics::enableRealTimeAlerts(bool enable) {
    realTimeAlertsEnabled_ = enable;
    perfTools_.enableRealTimeMonitoring(enable);
}

void AutopilotPerformanceMetrics::setPerformanceAlertCallback(std::function<void(const std::string&)> callback) {
    alertCallback_ = callback;
    perfTools_.setAlertCallback(callback);
}

// AutopilotPerformanceTestScenarios implementation
std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getFCCTestScenarios() {
    std::vector<PerformanceTestHarness::TestScenario> scenarios;
    
    // FCC Cycle Time Test
    scenarios.push_back({
        "FCC_CycleTime_NominalLoad",
        []() { /* setup */ },
        []() { /* execute FCC cycle */ },
        []() { /* teardown */ },
        {{"execution_time_ms", 20.0}},
        DesignAssuranceLevel::DAL_A
    });
    
    // FCC High Load Test
    scenarios.push_back({
        "FCC_CycleTime_HighLoad",
        []() { /* setup high load */ },
        []() { /* execute FCC cycle with multiple control laws active */ },
        []() { /* teardown */ },
        {{"execution_time_ms", 20.0}, {"cpu_utilization", 70.0}},
        DesignAssuranceLevel::DAL_A
    });
    
    return scenarios;
}

std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getAFDTestScenarios() {
    std::vector<PerformanceTestHarness::TestScenario> scenarios;
    
    // Mode Transition Test
    scenarios.push_back({
        "AFD_ModeTransition_ALT_to_HDG",
        []() { /* setup */ },
        []() { /* execute mode transition */ },
        []() { /* teardown */ },
        {{"transition_time_ms", 1000.0}},
        DesignAssuranceLevel::DAL_B
    });
    
    // Pilot Override Test
    scenarios.push_back({
        "AFD_PilotOverride_Response",
        []() { /* setup */ },
        []() { /* simulate pilot override */ },
        []() { /* teardown */ },
        {{"response_time_ms", 100.0}},
        DesignAssuranceLevel::DAL_A
    });
    
    return scenarios;
}

std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getSensorTestScenarios() {
    return {
        {
            "Sensor_UpdateRate_Nominal",
            []() { /* setup */ },
            []() { /* measure sensor update rate */ },
            []() { /* teardown */ },
            {{"update_rate_hz", 40.0}},
            DesignAssuranceLevel::DAL_A
        },
        {
            "Sensor_InvalidDataDetection",
            []() { /* setup with invalid data */ },
            []() { /* measure detection time */ },
            []() { /* teardown */ },
            {{"detection_time_ms", 200.0}},
            DesignAssuranceLevel::DAL_A
        }
    };
}

std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getFEPTestScenarios() {
    return {
        {
            "FEP_InterventionTiming",
            []() { /* setup envelope violation */ },
            []() { /* measure intervention response */ },
            []() { /* teardown */ },
            {{"intervention_time_ms", 200.0}},
            DesignAssuranceLevel::DAL_A
        }
    };
}

std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getStallProtectionTestScenarios() {
    return {
        {
            "StallProtection_WarningTiming",
            []() { /* setup approach to stall */ },
            []() { /* measure warning activation */ },
            []() { /* teardown */ },
            {{"warning_margin_kts", 5.0}},
            DesignAssuranceLevel::DAL_A
        },
        {
            "StallProtection_PusherResponse",
            []() { /* setup stall condition */ },
            []() { /* measure pusher response */ },
            []() { /* teardown */ },
            {{"pusher_response_ms", 1000.0}},
            DesignAssuranceLevel::DAL_A
        }
    };
}

std::vector<PerformanceTestHarness::TestScenario> 
AutopilotPerformanceTestScenarios::getEndToEndTestScenarios() {
    return {
        {
            "EndToEnd_PilotToControlSurface",
            []() { /* setup */ },
            []() { /* measure full chain latency */ },
            []() { /* teardown */ },
            {{"total_latency_ms", 120.0}},
            DesignAssuranceLevel::DAL_A
        },
        {
            "EndToEnd_SensorToProtection",
            []() { /* setup */ },
            []() { /* measure sensor to protection chain */ },
            []() { /* teardown */ },
            {{"total_latency_ms", 250.0}},
            DesignAssuranceLevel::DAL_A
        }
    };
}

} // namespace ap
