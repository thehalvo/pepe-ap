#pragma once

#include "ap_types.h"
#include "aircraft_configuration.h"
#include <chrono>
#include <vector>
#include <array>
#include <mutex>
#include <atomic>
#include <functional>
#include <random>

namespace ap {

/**
 * @brief Force-Based Pilot Override Detector
 * 
 * Implements sophisticated force threshold detection for pilot override.
 * Complies with DO-178C DAL B requirements for < 100ms detection time.
 */
class ForceBasedOverrideDetector {
public:
    // Force sensor data structure
    struct ForceSensorData {
        double elevator_force_newtons;     // Positive = pull/nose up
        double aileron_force_newtons;      // Positive = right
        double rudder_force_newtons;       // Positive = right
        double throttle_force_newtons;     // Positive = forward/increase
        std::chrono::steady_clock::time_point timestamp;
    };

    // Force threshold configuration
    struct ForceThresholdConfig {
        double base_elevator_threshold_N;   // Base threshold in Newtons
        double base_aileron_threshold_N;
        double base_rudder_threshold_N;
        double base_throttle_threshold_N;
        
        // Adaptive threshold multipliers by flight phase
        std::map<FlightPhase, double> phase_multipliers;
        
        // Dynamic adjustment factors
        double turbulence_compensation_factor;
        double airspeed_scaling_factor;
        double altitude_scaling_factor;
        
        // Timing parameters
        std::chrono::milliseconds detection_window;
        std::chrono::milliseconds confirmation_time;
        std::chrono::milliseconds rejection_time;
    };

    // Detection result
    struct ForceDetectionResult {
        bool override_detected;
        double max_force_ratio;  // Max force / threshold
        std::string primary_axis;  // Which control had highest force
        std::chrono::milliseconds detection_time;
        std::vector<std::string> triggered_axes;
        double confidence_score;  // 0.0 to 1.0
    };

    // Force pattern recognition
    struct ForcePattern {
        std::string pattern_name;
        std::function<bool(const std::vector<ForceSensorData>&)> matcher;
        double weight;  // Contribution to confidence score
    };

    ForceBasedOverrideDetector();

    // Initialize with aircraft-specific parameters
    StatusCode initialize(const AircraftConfiguration& config);

    // Process force sensor data
    ForceDetectionResult processForceData(const ForceSensorData& data,
                                         const AircraftState& aircraft_state,
                                         FlightPhase flight_phase);

    // Configure thresholds
    void setForceThresholds(const ForceThresholdConfig& config);
    
    // Get current effective thresholds
    ForceThresholdConfig getEffectiveThresholds(FlightPhase phase,
                                               const AircraftState& state) const;

    // Calibration and learning
    StatusCode startCalibration();
    StatusCode completeCalibration();
    bool isCalibrating() const { return calibrating_; }

    // Pattern detection
    void registerForcePattern(const ForcePattern& pattern);
    
    // Get detection metrics
    struct DetectionMetrics {
        size_t total_detections;
        size_t true_positives;
        size_t false_positives;
        size_t false_negatives;
        double average_detection_time_ms;
        double min_detection_time_ms;
        double max_detection_time_ms;
        std::map<std::string, size_t> detections_by_axis;
    };
    DetectionMetrics getMetrics() const;

    // DO-178C compliance reporting
    std::string generateComplianceReport() const;

private:
    // Core detection algorithms
    bool detectForceThresholdExceeded(const ForceSensorData& data,
                                     const ForceThresholdConfig& thresholds);
    
    bool detectForceRateOfChange(const ForceSensorData& data);
    
    bool detectMultiAxisInput(const ForceSensorData& data);
    
    bool detectForcePattern(const std::vector<ForceSensorData>& history);
    
    // Threshold adaptation
    ForceThresholdConfig adaptThresholdsForConditions(
        const ForceThresholdConfig& base_config,
        FlightPhase phase,
        const AircraftState& state) const;
    
    double calculateTurbulenceCompensation(const AircraftState& state) const;
    
    double calculateAirspeedScaling(double airspeed) const;
    
    double calculateAltitudeScaling(double altitude) const;
    
    // Force filtering and processing
    ForceSensorData filterForceData(const ForceSensorData& raw_data) const;
    
    void updateForceHistory(const ForceSensorData& data);
    
    double calculateForceDerivative(const std::string& axis) const;
    
    // Pattern matching helpers
    bool matchSuddenPullPattern(const std::vector<ForceSensorData>& history) const;
    bool matchSmoothOverridePattern(const std::vector<ForceSensorData>& history) const;
    bool matchEmergencyPattern(const std::vector<ForceSensorData>& history) const;

    // Register default force patterns
    void registerDefaultPatterns();
    
    // Member variables
    ForceThresholdConfig base_config_;
    AircraftConfiguration aircraft_config_;
    
    // Force history buffer
    static constexpr size_t HISTORY_SIZE = 100;  // 100 samples at 100Hz = 1 second
    std::array<ForceSensorData, HISTORY_SIZE> force_history_;
    size_t history_index_ = 0;
    
    // Detection state
    std::atomic<bool> override_detected_{false};
    std::chrono::steady_clock::time_point detection_start_time_;
    std::chrono::steady_clock::time_point last_detection_time_;
    
    // Calibration
    std::atomic<bool> calibrating_{false};
    std::vector<ForceSensorData> calibration_data_;
    
    // Pattern matchers
    std::vector<ForcePattern> force_patterns_;
    
    // Metrics
    mutable std::mutex metrics_mutex_;
    DetectionMetrics detection_metrics_;
    
    // Filtering
    struct FilterState {
        double prev_elevator = 0.0;
        double prev_aileron = 0.0;
        double prev_rudder = 0.0;
        double prev_throttle = 0.0;
    } filter_state_;
};

/**
 * @brief Force Sensor Interface
 * 
 * Hardware abstraction for force sensors on control surfaces
 */
class ForceSensorInterface {
public:
    virtual ~ForceSensorInterface() = default;
    
    // Read current force values
    virtual ForceBasedOverrideDetector::ForceSensorData readForces() = 0;
    
    // Sensor health check
    virtual bool isSensorHealthy() const = 0;
    
    // Calibration
    virtual StatusCode calibrateSensors() = 0;
    
    // Get sensor specifications
    struct SensorSpecs {
        double max_force_newtons;
        double resolution_newtons;
        double noise_floor_newtons;
        double sampling_rate_hz;
    };
    virtual SensorSpecs getSpecs() const = 0;
};

/**
 * @brief Simulated Force Sensor for Testing
 */
class SimulatedForceSensor : public ForceSensorInterface {
public:
    SimulatedForceSensor();
    
    ForceBasedOverrideDetector::ForceSensorData readForces() override;
    bool isSensorHealthy() const override { return true; }
    StatusCode calibrateSensors() override { return StatusCode::OK; }
    SensorSpecs getSpecs() const override;
    
    // Simulation controls
    void simulateForce(double elevator, double aileron, double rudder, double throttle);
    void addNoise(double amplitude);
    
private:
    ForceBasedOverrideDetector::ForceSensorData simulated_forces_;
    double noise_amplitude_ = 0.5;  // Newtons
    std::mt19937 rng_;
};

} // namespace ap