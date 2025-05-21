#ifndef VISUALIZATION_H
#define VISUALIZATION_H

#include "ap_types.h"
#include "aircraft_configuration.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "error_management.h"
#include "sensor_interface.h"
#include "stall_protection.h"
#include "data_fusion.h"

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <array>
#include <map>

namespace ap {

/**
 * @brief Types of data that can be visualized
 */
enum class VisualizationType {
    FLIGHT_DATA,         // Altitude, airspeed, attitude, etc.
    SYSTEM_STATE,        // Autopilot mode, health status, etc.
    CONTROL_COMMANDS,    // Elevator, aileron, rudder, throttle
    ENVELOPE_LIMITS,     // Flight envelope limits and current values
    SENSOR_DATA,         // Raw sensor data
    ERRORS_WARNINGS      // System errors and warnings
};

/**
 * @brief Visualization data point with timestamp
 */
struct VisualizationDataPoint {
    TimePoint timestamp;        // Data timestamp
    std::string name;           // Data element name
    double value;               // Data value
    std::string unit;           // Unit of measurement
    VisualizationType type;     // Type of data
};

/**
 * @brief Flight data time history for visualization
 */
struct FlightDataSeries {
    std::string name;                           // Name of the data series
    std::string unit;                           // Unit of measurement
    std::vector<TimePoint> timestamps;          // Timestamps
    std::vector<double> values;                 // Data values
    size_t max_points;                          // Maximum number of points to store
};

/**
 * @brief Interface for a visualization component
 * 
 * DAL: E (no safety effect)
 */
class VisualizationComponent {
public:
    virtual ~VisualizationComponent() = default;
    
    /**
     * @brief Initialize the visualization component
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Update the visualization with new data
     * @param data_point New data point to add
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const VisualizationDataPoint& data_point) = 0;
    
    /**
     * @brief Generate visualization output
     * @param output_path Path to save visualization output (optional)
     * @return Status code indicating success or failure
     */
    virtual StatusCode generateOutput(const std::string& output_path = "") = 0;
    
    /**
     * @brief Get the visualization type
     * @return Visualization type
     */
    virtual VisualizationType getType() const = 0;
    
    /**
     * @brief Get the visualization component name
     * @return Component name
     */
    virtual std::string getName() const = 0;
};

/**
 * @brief Flight data visualization component
 * 
 * This component visualizes flight data such as altitude, airspeed, attitude, etc.
 * 
 * DAL: E (no safety effect)
 */
class FlightDataVisualization : public VisualizationComponent {
public:
    /**
     * @brief Constructor
     * @param max_data_points Maximum number of data points to store per series
     */
    explicit FlightDataVisualization(size_t max_data_points = 1000);
    
    ~FlightDataVisualization() override = default;
    
    /**
     * @brief Initialize the visualization component
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update the visualization with new flight data
     * @param data_point New data point to add
     * @return Status code indicating success or failure
     */
    StatusCode update(const VisualizationDataPoint& data_point) override;
    
    /**
     * @brief Generate flight data visualization output
     * @param output_path Path to save visualization output (optional)
     * @return Status code indicating success or failure
     */
    StatusCode generateOutput(const std::string& output_path = "") override;
    
    /**
     * @brief Get the visualization type
     * @return VisualizationType::FLIGHT_DATA
     */
    VisualizationType getType() const override;
    
    /**
     * @brief Get the visualization component name
     * @return "Flight Data Visualization"
     */
    std::string getName() const override;
    
    /**
     * @brief Add a new flight data series
     * @param name Series name
     * @param unit Unit of measurement
     * @return Status code indicating success or failure
     */
    StatusCode addDataSeries(const std::string& name, const std::string& unit);
    
    /**
     * @brief Get a specific data series
     * @param name Series name
     * @return Pointer to the data series, or nullptr if not found
     */
    const FlightDataSeries* getDataSeries(const std::string& name) const;
    
private:
    std::map<std::string, FlightDataSeries> data_series_;
    size_t max_data_points_;
    mutable std::mutex mutex_;
};

/**
 * @brief System state visualization component
 * 
 * This component visualizes system states such as autopilot mode, health status, etc.
 * 
 * DAL: E (no safety effect)
 */
class SystemStateVisualization : public VisualizationComponent {
public:
    SystemStateVisualization();
    ~SystemStateVisualization() override = default;
    
    /**
     * @brief Initialize the visualization component
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update the visualization with new system state data
     * @param data_point New data point to add
     * @return Status code indicating success or failure
     */
    StatusCode update(const VisualizationDataPoint& data_point) override;
    
    /**
     * @brief Generate system state visualization output
     * @param output_path Path to save visualization output (optional)
     * @return Status code indicating success or failure
     */
    StatusCode generateOutput(const std::string& output_path = "") override;
    
    /**
     * @brief Get the visualization type
     * @return VisualizationType::SYSTEM_STATE
     */
    VisualizationType getType() const override;
    
    /**
     * @brief Get the visualization component name
     * @return "System State Visualization"
     */
    std::string getName() const override;
    
    /**
     * @brief Set the current autopilot mode
     * @param mode Current autopilot mode
     * @return Status code indicating success or failure
     */
    StatusCode setAutopilotMode(AutopilotMode mode);
    
    /**
     * @brief Set the FCC health status
     * @param healthy true if FCC is healthy, false otherwise
     * @return Status code indicating success or failure
     */
    StatusCode setFCCHealth(bool healthy);
    
    /**
     * @brief Set the active control laws
     * @param control_laws Names of active control laws
     * @return Status code indicating success or failure
     */
    StatusCode setActiveControlLaws(const std::vector<std::string>& control_laws);
    
    /**
     * @brief Set the active protections
     * @param protections Names of active protections
     * @return Status code indicating success or failure
     */
    StatusCode setActiveProtections(const std::vector<std::string>& protections);
    
private:
    struct SystemState {
        AutopilotMode autopilot_mode = AutopilotMode::NONE;
        bool fcc_healthy = true;
        std::vector<std::string> active_control_laws;
        std::vector<std::string> active_protections;
        TimePoint timestamp;
    };
    
    SystemState current_state_;
    std::vector<SystemState> state_history_;
    size_t max_history_size_ = 100;
    mutable std::mutex mutex_;
};

/**
 * @brief Envelope limits visualization component
 * 
 * This component visualizes flight envelope limits and current values.
 * 
 * DAL: E (no safety effect)
 */
class EnvelopeLimitsVisualization : public VisualizationComponent {
public:
    EnvelopeLimitsVisualization();
    ~EnvelopeLimitsVisualization() override = default;
    
    /**
     * @brief Initialize the visualization component
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Update the visualization with new envelope limit data
     * @param data_point New data point to add
     * @return Status code indicating success or failure
     */
    StatusCode update(const VisualizationDataPoint& data_point) override;
    
    /**
     * @brief Generate envelope limits visualization output
     * @param output_path Path to save visualization output (optional)
     * @return Status code indicating success or failure
     */
    StatusCode generateOutput(const std::string& output_path = "") override;
    
    /**
     * @brief Get the visualization type
     * @return VisualizationType::ENVELOPE_LIMITS
     */
    VisualizationType getType() const override;
    
    /**
     * @brief Get the visualization component name
     * @return "Envelope Limits Visualization"
     */
    std::string getName() const override;
    
    /**
     * @brief Set the current envelope limits
     * @param limits Vector of envelope limits
     * @return Status code indicating success or failure
     */
    StatusCode setEnvelopeLimits(const std::vector<EnvelopeLimit>& limits);
    
private:
    std::vector<EnvelopeLimit> current_limits_;
    mutable std::mutex mutex_;
};

/**
 * @brief Main visualization manager
 * 
 * This class manages all visualization components and provides a unified interface
 * for system visualization.
 * 
 * DAL: E (no safety effect)
 */
class VisualizationManager {
public:
    /**
     * @brief Get the singleton instance of the visualization manager
     * @return Reference to the visualization manager
     */
    static VisualizationManager& getInstance();
    
    /**
     * @brief Initialize the visualization manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Add a visualization component
     * @param component Pointer to the component to add
     * @return Status code indicating success or failure
     */
    StatusCode addComponent(std::unique_ptr<VisualizationComponent> component);
    
    /**
     * @brief Update all visualizations with new data
     * @param state Current aircraft state
     * @param commands Current control commands
     * @param fcc Pointer to the flight control computer
     * @param fep Pointer to the flight envelope protection
     * @param sensor_interface Pointer to the sensor interface
     * @return Status code indicating success or failure
     */
    StatusCode update(
        const AircraftState& state, 
        const ControlCommands& commands,
        const FlightControlComputer* fcc = nullptr,
        const FlightEnvelopeProtection* fep = nullptr,
        const SensorInterface* sensor_interface = nullptr);
    
    /**
     * @brief Generate all visualization outputs
     * @param output_path Base path for saving visualization outputs (optional)
     * @return Status code indicating success or failure
     */
    StatusCode generateOutputs(const std::string& output_path = "");
    
    /**
     * @brief Add a data point to a specific visualization component
     * @param data_point Data point to add
     * @return Status code indicating success or failure
     */
    StatusCode addDataPoint(const VisualizationDataPoint& data_point);
    
    /**
     * @brief Get a visualization component by type
     * @param type Type of the component to retrieve
     * @return Pointer to the component, or nullptr if not found
     */
    VisualizationComponent* getComponent(VisualizationType type);
    
    /**
     * @brief Check if visualization is enabled
     * @return true if enabled, false if disabled
     */
    bool isEnabled() const;
    
    /**
     * @brief Enable or disable visualization
     * @param enabled true to enable, false to disable
     */
    void setEnabled(bool enabled);
    
private:
    // Private constructor for singleton
    VisualizationManager();
    ~VisualizationManager() = default;
    VisualizationManager(const VisualizationManager&) = delete;
    VisualizationManager& operator=(const VisualizationManager&) = delete;
    
    /**
     * @brief Create data points from state and commands
     * @param state Current aircraft state
     * @param commands Current control commands
     * @return Vector of data points
     */
    std::vector<VisualizationDataPoint> createDataPoints(
        const AircraftState& state, 
        const ControlCommands& commands);
    
    std::vector<std::unique_ptr<VisualizationComponent>> components_;
    bool enabled_ = true;
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // VISUALIZATION_H