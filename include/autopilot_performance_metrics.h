#pragma once

#include "performance_measurement_tools.h"
#include "flight_control_computer.h"
#include "autopilot_flight_director.h"
#include "sensor_interface.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include <chrono>
#include <memory>

namespace ap {

class AutopilotPerformanceMetrics {
public:
    // FCC Performance Metrics
    struct FCCPerformanceData {
        double cycleTime;           // ms
        double sensorToActuatorLatency; // ms
        double cpuUtilization;      // percentage
        double altitudeHoldAccuracy; // feet
        double headingHoldAccuracy;  // degrees
        size_t missedDeadlines;
        bool meetsDALRequirements;
        bool measurementAvailable = false;
    };

    // AFD Performance Metrics
    struct AFDPerformanceData {
        double modeTransitionTime;   // ms
        double pilotOverrideResponseTime; // ms
        double annunciationUpdateTime; // ms
        size_t modeTransitionCount;
        size_t pilotOverrideCount;
        bool smoothTransitions;
        bool measurementAvailable = false;
    };

    // Sensor Interface Performance Metrics
    struct SensorPerformanceData {
        double updateRate;           // Hz
        double invalidDataDetectionTime; // ms
        double endToEndLatency;      // ms
        double airspeedAccuracy;     // knots
        double positionAccuracy;     // meters
        size_t dataDropouts;
        size_t failoverEvents;
        bool measurementAvailable = false;
    };

    // FEP Performance Metrics
    struct FEPPerformanceData {
        double interventionTiming;   // ms
        double aoaControlAccuracy;   // degrees
        double overspeedPreventionMargin; // knots
        size_t interventionCount;
        size_t falsePositives;
        bool meetsTimingRequirements;
        bool measurementAvailable = false;
        size_t pendingInterventions = 0;
        size_t timingViolations = 0;
    };

    // Stall Protection Performance Metrics
    struct StallProtectionPerformanceData {
        double warningMargin;        // knots or degrees
        double stickPusherResponseTime; // ms
        double warningToStallTime;   // seconds
        size_t warningActivations;
        size_t pusherActivations;
        bool nuisanceWarnings;
        bool measurementAvailable = false;
    };

    // System-wide performance metrics
    struct SystemPerformanceProfile {
        std::chrono::system_clock::time_point timestamp;
        FCCPerformanceData fccMetrics;
        AFDPerformanceData afdMetrics;
        SensorPerformanceData sensorMetrics;
        FEPPerformanceData fepMetrics;
        StallProtectionPerformanceData stallMetrics;
        
        // End-to-end metrics
        double pilotInputToControlSurfaceLatency; // ms
        double sensorToProtectionResponseLatency; // ms
        double systemCpuUtilization; // percentage
        double systemMemoryUsage; // MB
        
        // Certification compliance
        bool meetsDO178CRequirements;
        std::vector<std::string> violations;
    };

public:
    AutopilotPerformanceMetrics();
    ~AutopilotPerformanceMetrics();

    // Component registration
    void registerFCC(std::shared_ptr<FlightControlComputer> fcc);
    void registerAFD(std::shared_ptr<AutopilotFlightDirector> afd);
    void registerSensorInterface(std::shared_ptr<SensorInterface> sensors);
    void registerFEP(std::shared_ptr<FlightEnvelopeProtection> fep);
    void registerStallProtection(std::shared_ptr<StallProtectionSystem> sps);

    // Performance measurement
    void startMeasurement();
    void stopMeasurement();
    void recordCycle();

    // Performance analysis
    SystemPerformanceProfile getCurrentProfile() const;
    FCCPerformanceData getFCCMetrics() const;
    AFDPerformanceData getAFDMetrics() const;
    SensorPerformanceData getSensorMetrics() const;
    FEPPerformanceData getFEPMetrics() const;
    StallProtectionPerformanceData getStallMetrics() const;

    // DO-178C compliance checking
    bool checkDO178CCompliance() const;
    std::vector<std::string> getDO178CViolations() const;

    // Performance requirement verification
    bool verifyFCCRequirements() const;
    bool verifyAFDRequirements() const;
    bool verifySensorRequirements() const;
    bool verifyFEPRequirements() const;
    bool verifyStallProtectionRequirements() const;

    // Reporting
    void generatePerformanceReport(const std::string& filename) const;
    void generateComplianceMatrix(const std::string& filename) const;
    void exportDetailedMetrics(const std::string& filename) const;

    // Real-time monitoring
    void enableRealTimeAlerts(bool enable);
    void setPerformanceAlertCallback(std::function<void(const std::string&)> callback);

private:
    // Helper methods for measuring component-specific metrics
    void measureFCCPerformance();
    void measureAFDPerformance();
    void measureSensorPerformance();
    void measureFEPPerformance();
    void measureStallProtectionPerformance();
    void measureEndToEndLatency();

    // Performance tracking
    std::chrono::high_resolution_clock::time_point lastCycleTime_;
    std::chrono::high_resolution_clock::time_point measurementStartTime_;
    
    // Component references
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<SensorInterface> sensors_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;

    // Current metrics
    mutable std::mutex metricsMutex_;
    SystemPerformanceProfile currentProfile_{};
    
    // Historical data for analysis
    std::vector<FCCPerformanceData> fccHistory_;
    std::vector<AFDPerformanceData> afdHistory_;
    std::vector<SensorPerformanceData> sensorHistory_;
    std::vector<FEPPerformanceData> fepHistory_;
    std::vector<StallProtectionPerformanceData> stallHistory_;

    // Performance measurement tools integration
    PerformanceMeasurementTools& perfTools_;
    
    // Configuration
    bool measuring_;
    bool realTimeAlertsEnabled_;
    std::function<void(const std::string&)> alertCallback_;

    // DO-178C requirement thresholds
    struct RequirementThresholds {
        // FCC thresholds
        static constexpr double MAX_FCC_CYCLE_TIME_MS = 20.0;
        static constexpr double MAX_SENSOR_TO_ACTUATOR_LATENCY_MS = 40.0;
        static constexpr double MAX_CPU_UTILIZATION_PERCENT = 70.0;
        static constexpr double MAX_ALTITUDE_ERROR_FT = 50.0;
        static constexpr double MAX_HEADING_ERROR_DEG = 2.0;

        // AFD thresholds
        static constexpr double MAX_MODE_TRANSITION_TIME_MS = 1000.0;
        static constexpr double MAX_PILOT_OVERRIDE_RESPONSE_MS = 100.0;
        static constexpr double MAX_ANNUNCIATION_UPDATE_MS = 500.0;

        // Sensor thresholds
        static constexpr double MIN_SENSOR_UPDATE_RATE_HZ = 40.0;
        static constexpr double MAX_INVALID_DATA_DETECTION_MS = 200.0;
        static constexpr double MAX_SENSOR_PIPELINE_LATENCY_MS = 50.0;
        static constexpr double MAX_AIRSPEED_ERROR_KTS = 3.0;
        static constexpr double MAX_POSITION_ERROR_M = 10.0;

        // FEP thresholds
        static constexpr double MAX_FEP_INTERVENTION_TIME_MS = 200.0;
        static constexpr double MAX_AOA_CONTROL_ERROR_DEG = 0.5;
        static constexpr double MIN_OVERSPEED_PREVENTION_MARGIN_KTS = 5.0;

        // Stall protection thresholds
        static constexpr double MIN_STALL_WARNING_MARGIN_KTS = 5.0;
        static constexpr double MAX_STICK_PUSHER_RESPONSE_MS = 1000.0;
        static constexpr double MIN_WARNING_TO_STALL_TIME_S = 3.0;
    };
};

// Performance measurement macros for autopilot components
#define MEASURE_FCC_CYCLE(fcc_ptr) \
    TRACK_EXECUTION("FCC_Cycle", PerformanceMeasurementTools::ComponentType::FCC)

#define MEASURE_AFD_MODE_TRANSITION(afd_ptr, mode) \
    TRACK_EXECUTION("AFD_ModeTransition_" + std::string(mode), \
                    PerformanceMeasurementTools::ComponentType::AFD_MODE_MANAGER)

#define MEASURE_SENSOR_FUSION(sensor_ptr) \
    TRACK_EXECUTION("Sensor_DataFusion", PerformanceMeasurementTools::ComponentType::DATA_FUSION)

#define MEASURE_FEP_INTERVENTION(fep_ptr) \
    TRACK_EXECUTION("FEP_Intervention", PerformanceMeasurementTools::ComponentType::FEP)

#define MEASURE_STALL_PROTECTION(sps_ptr) \
    TRACK_EXECUTION("StallProtection", PerformanceMeasurementTools::ComponentType::STALL_PROTECTION)

// Performance test scenarios for certification
class AutopilotPerformanceTestScenarios {
public:
    static std::vector<PerformanceTestHarness::TestScenario> getFCCTestScenarios();
    static std::vector<PerformanceTestHarness::TestScenario> getAFDTestScenarios();
    static std::vector<PerformanceTestHarness::TestScenario> getSensorTestScenarios();
    static std::vector<PerformanceTestHarness::TestScenario> getFEPTestScenarios();
    static std::vector<PerformanceTestHarness::TestScenario> getStallProtectionTestScenarios();
    static std::vector<PerformanceTestHarness::TestScenario> getEndToEndTestScenarios();
};

} // namespace ap
