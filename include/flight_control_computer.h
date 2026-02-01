#ifndef FLIGHT_CONTROL_COMPUTER_H
#define FLIGHT_CONTROL_COMPUTER_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "cockpit_display_status_interface.h"
#include "control_laws.h"
#include "jitter_analysis.h"
#include "watchdog_monitor.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>

namespace ap {

// Forward declarations
class ControlLawManager;
class RedundancyManager;
class FaultDetector;
class FlightEnvelopeProtection;
class StallProtectionSystem;
class ControlSurfaceMixer;
class ControlSurfaceActuatorManager;
class FCCFMSNavigationInterface;
class CockpitDisplayStatusInterface;

// Hardware status enumeration
enum class HardwareStatus {
    NORMAL,
    DEGRADED,
    OVERHEATING,
    POWER_ISSUE,
    COMMUNICATION_FAULT,
    CRITICAL_FAILURE
};

// Power status enumeration
enum class PowerStatus {
    NORMAL,
    LOW_VOLTAGE,
    HIGH_VOLTAGE,
    UNSTABLE,
    FAILURE
};

// Built-in test result enumeration (from sensor BIT module)
enum class BITResult {
    PASS,
    FAIL,
    INCONCLUSIVE,
    NOT_EXECUTED
};

/**
 * @brief Flight Control Computer (FCC) class
 * 
 * Implements the main real-time control loop for the autopilot system.
 * Meets requirements from section 1.1 to 1.4 of the specification.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FlightControlComputer {
public:
    /**
     * @brief Constructor
     * @param update_rate Control loop update rate in Hertz (nominally 50Hz)
     */
    explicit FlightControlComputer(Hertz update_rate = 50.0);
    
    /**
     * @brief Destructor
     */
    ~FlightControlComputer();
    
    /**
     * @brief Initialize the FCC
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start the FCC control loop
     * @return Status code indicating success or failure
     */
    StatusCode start();
    
    /**
     * @brief Stop the FCC control loop
     * @return Status code indicating success or failure
     */
    StatusCode stop();
    
    /**
     * @brief Set the active autopilot mode
     * @param mode The autopilot mode to set
     * @return Status code indicating success or failure
     */
    StatusCode setMode(AutopilotMode mode);
    
    /**
     * @brief Get the current autopilot mode
     * @return Current autopilot mode
     */
    AutopilotMode getMode() const;
    
    /**
     * @brief Update sensor data
     * @param data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode updateSensorData(const SensorData& data);
    
    /**
     * @brief Get the current control commands
     * @return Current control commands
     */
    ControlCommands getControlCommands() const;
    
    /**
     * @brief Set control commands (for autopilot integration)
     * @param commands Control commands to apply
     * @return Status code indicating success or failure
     */
    StatusCode setControlCommands(const ControlCommands& commands);
    
    /**
     * @brief Set automatic brake command
     * @param brake_command Brake command (0.0 to 1.0)
     * @return Status code indicating success or failure
     */
    StatusCode setAutoBrake(double brake_command);
    
    /**
     * @brief Get the FCC health status
     * @return true if FCC is healthy, false otherwise
     */
    bool isHealthy() const;
    
    /**
     * @brief Get the current CPU utilization
     * @return CPU utilization as a percentage (0-100)
     */
    double getCpuUtilization() const;
    
    /**
     * @brief Get the last cycle execution time
     * @return Last cycle execution time in milliseconds
     */
    Milliseconds getLastCycleTime() const;
    
    /**
     * @brief Set aircraft configuration
     * @param config Aircraft configuration
     */
    void setAircraftConfiguration(const AircraftConfiguration& config);
    
    /**
     * @brief Set target values for control laws
     * @param altitude Target altitude in feet (for altitude hold)
     * @param heading Target heading in degrees (for heading hold)
     * @param vertical_speed Target vertical speed in ft/min (for climb/descent)
     */
    void setTargets(Feet altitude, Degrees heading, double vertical_speed = 0.0);
    
    /**
     * @brief Get altitude tracking accuracy
     * @return Altitude tracking error in feet
     */
    Feet getAltitudeTrackingError() const;
    
    /**
     * @brief Get heading tracking accuracy
     * @return Heading tracking error in degrees
     */
    Degrees getHeadingTrackingError() const;
    
    /**
     * @brief Get input-to-output latency
     * @return Latency in milliseconds
     */
    Milliseconds getInputToOutputLatency() const;
    
    /**
     * @brief Validate altitude hold accuracy meets ±50 ft requirement
     * @return true if altitude accuracy is within specification
     */
    bool validateAltitudeAccuracy() const;
    
    /**
     * @brief Validate heading hold accuracy meets ±2° requirement
     * @return true if heading accuracy is within specification
     */
    bool validateHeadingAccuracy() const;
    
    /**
     * @brief Validate input-to-output latency meets 40ms requirement
     * @return true if latency is within specification
     */
    bool validateLatencyRequirement() const;
    
    /**
     * @brief Validate CPU utilization meets 70% threshold requirement
     * @return true if CPU utilization is within specification
     */
    bool validateCpuUtilization() const;
    
    /**
     * @brief Get jitter statistics for the control loop
     * @param jitter_type Type of jitter to analyze
     * @return Jitter statistics
     */
    JitterStats getJitterStats(JitterType jitter_type = JitterType::ABSOLUTE) const;
    
    /**
     * @brief Validate jitter is within acceptable limits
     * @return true if jitter is within specification
     */
    bool validateJitterRequirements() const;
    
    /**
     * @brief Generate jitter report for the control loop
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateJitterReport(const std::string& filename) const;

    /**
     * @brief Generate sensor timing compliance report
     * @param filename Output file name
     * @return true if report was generated successfully
     */
    bool generateSensorTimingReport(const std::string& filename) const;
    
    /**
     * @brief Set flight envelope protection system
     * @param fep Flight envelope protection system
     */
    void setFEP(std::shared_ptr<FlightEnvelopeProtection> fep);
    
    /**
     * @brief Set stall protection system
     * @param sps Stall protection system
     */
    void setSPS(std::shared_ptr<StallProtectionSystem> sps);

    /**
     * @brief Set watchdog monitor for control loop monitoring
     *
     * The watchdog monitor is used to detect software lockup conditions
     * in the FCC control loop per requirement [SR-FCC-08].
     *
     * @param watchdog Watchdog monitor instance
     */
    void setWatchdogMonitor(std::shared_ptr<WatchdogMonitor> watchdog);

    /**
     * @brief Get current watchdog status
     * @return WatchdogStatus containing current watchdog state
     */
    WatchdogStatus getWatchdogStatus() const;
    
    /**
     * @brief Get current flight phase
     * @return Current flight phase
     */
    FlightPhase getFlightPhase() const;
    
    /**
     * @brief Set flight phase manually
     * @param phase Flight phase to set
     */
    void setFlightPhase(FlightPhase phase);

    /**
     * @brief Get control surface mixer
     * @return Pointer to control surface mixer
     */
    ControlSurfaceMixer* getControlSurfaceMixer() const;

    /**
     * @brief Get control surface actuator manager
     * @return Pointer to control surface actuator manager
     */
    ControlSurfaceActuatorManager* getControlSurfaceActuatorManager() const;

    /**
     * @brief Get current control surface deflections
     * @return Current control surface deflections in degrees
     */
    struct ControlSurfaceDeflections getCurrentSurfaceDeflections() const;

    /**
     * @brief Set FMS navigation interface for direct FMS-FCC communication
     * @param fms_nav_interface FMS navigation interface instance
     */
    void setFMSNavigationInterface(std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface);

    /**
     * @brief Get FMS navigation interface
     * @return Shared pointer to FMS navigation interface
     */
    std::shared_ptr<FCCFMSNavigationInterface> getFMSNavigationInterface() const;

    /**
     * @brief Check if FMS navigation data is available and valid
     * @return True if FMS navigation guidance can be used
     */
    bool isFMSNavigationValid() const;

    /**
     * @brief Get cross-track error from FMS navigation
     * @return Cross-track error in nautical miles (positive = right of course)
     */
    double getFMSCrossTrackError() const;

    /**
     * @brief Get vertical deviation from FMS navigation
     * @return Vertical deviation in feet
     */
    double getFMSVerticalDeviation() const;

    /**
     * @brief Set cockpit display status interface for status transmission [IR-FCC-04]
     *
     * The cockpit display status interface transmits status and health
     * information to the cockpit display system at a minimum rate of 10 Hz
     * per requirement IR-FCC-04.
     *
     * @param display_status_interface Cockpit display status interface instance
     */
    void setCockpitDisplayStatusInterface(
        std::shared_ptr<CockpitDisplayStatusInterface> display_status_interface);

    /**
     * @brief Get cockpit display status interface
     * @return Shared pointer to cockpit display status interface
     */
    std::shared_ptr<CockpitDisplayStatusInterface> getCockpitDisplayStatusInterface() const;

    /**
     * @brief Check if cockpit display status transmission is compliant with IR-FCC-04
     * @return True if status is being transmitted at 10 Hz or higher
     */
    bool isCockpitDisplayStatusCompliant() const;

    /**
     * @brief Get the current display status data being transmitted
     * @return Current display status data
     */
    DisplayStatusData getCurrentDisplayStatus() const;

    /**
     * @brief Generate cockpit display status compliance report for IR-FCC-04
     * @return Compliance report string
     */
    std::string generateDisplayStatusComplianceReport() const;

private:
    /**
     * @brief Main control loop function
     */
    void controlLoop();
    
    /**
     * @brief Process sensor data and update internal state
     * @param sensor_data Sensor data to process
     * @return Status code indicating success or failure
     */
    StatusCode processSensorData(const SensorData& sensor_data);
    
    /**
     * @brief Generate control commands based on current mode and state
     * @return Generated control commands
     */
    ControlCommands generateControlCommands();
    
    /**
     * @brief Check for failures and update health status
     */
    void performHealthCheck();
    
    /**
     * @brief Perform comprehensive fault detection with cross-channel analysis
     * @param sensor_data Current sensor data
     * @param cycle_time_ms Current cycle execution time in milliseconds
     */
    void performComprehensiveFaultDetection(const SensorData& sensor_data, Milliseconds cycle_time_ms);
    
    // Hardware monitoring and BIT methods
    
    /**
     * @brief Validate current sensor data for validity and timing
     * @return true if sensor data is valid
     */
    bool validateCurrentSensorData();
    
    /**
     * @brief Check hardware status of FCC components
     * @return Hardware status enumeration
     */
    HardwareStatus checkHardwareStatus();
    
    /**
     * @brief Execute built-in tests for FCC components
     * @return BIT result enumeration
     */
    BITResult executeBuiltInTests();
    
    /**
     * @brief Validate timing requirements are met
     * @return true if timing requirements are satisfied
     */
    bool validateTimingRequirements();
    
    /**
     * @brief Check health of all subcomponents
     * @return true if all subcomponents are healthy
     */
    bool checkSubcomponentHealth();
    
    // Hardware monitoring helper methods
    double getMemoryUsage();
    double getCpuTemperature();
    PowerStatus getPowerStatus();
    bool checkCommunicationInterfaces();
    
    // Individual BIT test methods
    bool executeMemoryTest();
    bool executeProcessorTest();
    bool executeIOTest();
    bool executeControlLawIntegrityTest();
    
    // Status string conversion helpers
    std::string hardwareStatusToString(HardwareStatus status);
    std::string powerStatusToString(PowerStatus status);

    // Control loop parameters
    Hertz update_rate_;
    Milliseconds cycle_time_ms_;
    
    // Current mode and state
    AutopilotMode current_mode_;
    AircraftState current_state_;
    
    // Target values for control laws
    Feet target_altitude_;
    Degrees target_heading_;
    double target_vertical_speed_;
    
    // Tracking accuracy metrics
    std::atomic<Feet> current_altitude_error_;
    std::atomic<Degrees> current_heading_error_;
    std::atomic<Milliseconds> current_input_output_latency_;
    
    // Aircraft configuration
    AircraftConfiguration aircraft_config_;
    
    // Control commands and sensor data
    ControlCommands control_commands_;
    SensorData current_sensor_data_;
    
    // Metrics and status
    std::atomic<bool> healthy_;
    std::atomic<bool> running_;
    std::atomic<double> cpu_utilization_;
    std::atomic<Milliseconds> last_cycle_time_;
    
    // Thread and synchronization
    std::unique_ptr<std::thread> control_thread_;
    mutable std::mutex data_mutex_;
    
    // Subcomponents
    std::unique_ptr<ControlLawManager> control_law_;
    std::unique_ptr<RedundancyManager> redundancy_manager_;
    std::unique_ptr<FaultDetector> fault_detector_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;

    // Control surface deflection components
    std::unique_ptr<ControlSurfaceMixer> control_surface_mixer_;
    std::unique_ptr<ControlSurfaceActuatorManager> control_surface_actuator_manager_;

    // Last execution timestamp
    TimePoint last_execution_time_;
    
    // Jitter analysis parameters
    std::string control_loop_name_;
    std::atomic<double> max_observed_jitter_ns_;
    TimePoint scheduled_execution_time_;
    TimePoint actual_execution_time_;
    
    // Performance validation helpers
    void validatePerformanceRequirements();
    void recordAccuracyMetrics();
    void checkComplianceThresholds();
    void recordJitterMetrics(const TimePoint& scheduled_time, const TimePoint& actual_time);

    /**
     * @brief Update cockpit display status data [IR-FCC-04]
     *
     * Called each control loop iteration to update the display status
     * interface with current FCC status and health information. The interface
     * handles the 10 Hz transmission rate independently.
     */
    void updateCockpitDisplayStatus();
    
    // Certification manager
    std::shared_ptr<class FCCCertificationManager> certification_manager_;

    // Watchdog monitor for control loop lockup detection [SR-FCC-08]
    std::shared_ptr<WatchdogMonitor> watchdog_monitor_;

    // FMS navigation interface for direct FMS-FCC communication [IR-FCC-06]
    std::shared_ptr<FCCFMSNavigationInterface> fms_nav_interface_;

    // Cockpit display status interface for 10 Hz status transmission [IR-FCC-04]
    std::shared_ptr<CockpitDisplayStatusInterface> display_status_interface_;

public:
    /**
     * @brief Get certification manager
     * @return Shared pointer to certification manager
     */
    std::shared_ptr<class FCCCertificationManager> getCertificationManager() const {
        return certification_manager_;
    }
};

} // namespace ap

#endif // FLIGHT_CONTROL_COMPUTER_H