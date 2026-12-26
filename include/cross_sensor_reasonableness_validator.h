#pragma once

#include <vector>
#include <memory>
#include <unordered_map>
#include <chrono>
#include <optional>
#include <functional>
#include <deque>
#include <cmath>
#include <algorithm>
#include <numeric>

#include "ap_types.h"
#include "sensor_validation_manager.h"
#include "analytical_redundancy_models.h"
#include "sensor_reasonableness_bounds.h"

namespace ap {
class Sensor;
}

namespace autopilot {

using Sensor = ap::Sensor;
using FlightPhase = ap::FlightPhase;

/**
 * @brief Simplified sensor data for cross validation frameworks
 *
 * Provides a common interface for sensor data used by cross sensor
 * validation, correlation analysis, and anomaly detection components.
 */
struct SensorData {
    std::chrono::steady_clock::time_point timestamp;
    bool valid{false};
    double value{0.0};
    double signalQuality{0.0};
    double noiseLevel{0.0};
    double updateRate{0.0};
};

/**
 * @brief Advanced cross-sensor reasonableness validation framework
 *
 * Implements sophisticated cross-sensor validation using:
 * - Physics-based consistency checks
 * - Multi-sensor correlation analysis
 * - Advanced anomaly detection algorithms
 * - Predictive sensor health monitoring
 *
 * Meets DO-178C Section 3.1 requirements for comprehensive sensor validation
 * DAL B certified component for critical cross-sensor validation
 */
class CrossSensorReasonablenessValidator {
public:
    /**
     * @brief Cross-sensor validation result
     */
    struct ValidationResult {
        bool passed{true};
        double confidenceScore{1.0};  // 0.0 to 1.0
        std::string failureReason;
        std::vector<std::string> warnings;
        std::chrono::steady_clock::time_point timestamp;

        // Expected value from cross sensor validation
        double expectedValue{0.0};

        // Detailed metrics
        std::unordered_map<std::string, double> correlationScores;
        std::unordered_map<std::string, double> physicsConsistencyScores;
        std::unordered_map<std::string, double> anomalyScores;
    };

    /**
     * @brief Physics-based relationship types for cross-validation
     */
    enum class PhysicsRelationship {
        AIRSPEED_ALTITUDE_TEMPERATURE,     // Standard atmosphere relationships
        MACH_AIRSPEED_TEMPERATURE,          // Mach number relationships
        LIFT_AOA_AIRSPEED,                  // Aerodynamic relationships
        TURN_RATE_BANK_ANGLE,               // Coordinated turn physics
        VERTICAL_SPEED_PITCH_AIRSPEED,      // Energy management
        WIND_GROUNDSPEED_AIRSPEED,          // Wind triangle relationships
        ACCELERATION_FORCE_BALANCE,          // Newton's laws
        ANGULAR_RATE_ATTITUDE_CHANGE,       // Rotational kinematics
        GPS_INS_POSITION_VELOCITY,          // Navigation consistency
        FUEL_FLOW_MASS_CHANGE,              // Mass conservation
        PRESSURE_ALTITUDE_CONSISTENCY,       // Barometric relationships
        TEMPERATURE_ALTITUDE_GRADIENT        // Atmospheric lapse rate
    };

    /**
     * @brief Sensor health status with predictive monitoring
     */
    struct SensorHealthStatus {
        double healthScore{1.0};            // Current health (0.0 to 1.0)
        double predictedLifetime{1e6};      // Predicted hours to failure
        double degradationRate{0.0};        // Health degradation per hour
        std::vector<std::string> degradationIndicators;
        std::chrono::steady_clock::time_point lastHealthCheck;

        // Trend analysis
        std::deque<double> healthHistory;   // Recent health scores
        double healthVariance{0.0};         // Health score variance
        bool degradationDetected{false};
    };

    /**
     * @brief Configuration for cross-sensor validation
     */
    struct Config {
        // Physics-based validation thresholds
        double airspeedAltitudeTolerance{0.05};      // 5% tolerance
        double machNumberTolerance{0.02};             // 2% tolerance
        double turnRateTolerance{0.1};                // 10% tolerance
        double energyBalanceTolerance{0.15};          // 15% tolerance
        double windTriangleTolerance{5.0};            // 5 knots
        double accelerationTolerance{0.1};            // 0.1g
        double attitudeRateTolerance{0.05};           // 5% tolerance
        double positionVelocityTolerance{0.02};       // 2% tolerance
        double massBalanceTolerance{0.01};            // 1% tolerance
        double pressureAltitudeTolerance{50.0};       // 50 feet
        double temperatureGradientTolerance{0.002};   // 2°C/1000ft deviation

        // Correlation analysis parameters
        size_t correlationWindowSize{100};            // Samples for correlation
        double minCorrelationCoefficient{0.8};        // Minimum expected correlation
        double maxCorrelationLag{10};                 // Maximum lag samples

        // Anomaly detection parameters
        size_t anomalyWindowSize{200};                // Samples for anomaly detection
        double anomalyZScoreThreshold{3.0};           // Standard deviations
        double mahalanobisThreshold{9.21};            // Chi-squared 99% confidence
        size_t minAnomalyConsecutive{3};              // Consecutive anomalies

        // Health monitoring parameters
        size_t healthHistorySize{1000};               // Health score history
        double healthDegradationThreshold{0.9};       // Health warning threshold
        double criticalHealthThreshold{0.7};          // Critical health level
        double healthVarianceThreshold{0.1};          // Acceptable variance

        // Timing constraints (DO-178C compliance)
        std::chrono::milliseconds maxValidationLatency{50};    // Maximum validation time
        std::chrono::milliseconds healthCheckInterval{1000};   // Health check period
        std::chrono::milliseconds correlationUpdateInterval{100}; // Correlation update
    };

    /**
     * @brief Anomaly detection algorithm types
     */
    enum class AnomalyDetectionMethod {
        STATISTICAL_ZSCORE,           // Z-score based outlier detection
        MAHALANOBIS_DISTANCE,        // Multivariate outlier detection
        LOCAL_OUTLIER_FACTOR,        // Density-based outlier detection
        ISOLATION_FOREST,            // Tree-based anomaly detection
        ONE_CLASS_SVM,               // Support vector machine
        AUTOENCODER_RECONSTRUCTION,   // Neural network based
        DBSCAN_CLUSTERING,           // Density-based clustering
        KALMAN_INNOVATION            // Kalman filter innovation monitoring
    };

    CrossSensorReasonablenessValidator();
    explicit CrossSensorReasonablenessValidator(const Config& config);
    ~CrossSensorReasonablenessValidator() = default;

    /**
     * @brief Perform comprehensive cross-sensor validation
     * @param sensors All available sensors
     * @param flightPhase Current flight phase
     * @return Validation result with detailed metrics
     */
    ValidationResult validateCrossSensorConsistency(
        const std::vector<std::shared_ptr<Sensor>>& sensors,
        FlightPhase flightPhase);

    ValidationResult validateCandidateData(
        const ap::SensorData& sensor_data,
        FlightPhase flightPhase) const;

    /**
     * @brief Validate specific physics-based relationship
     * @param relationship Type of physics relationship to validate
     * @param sensors Relevant sensors for this relationship
     * @return Validation result for this relationship
     */
    ValidationResult validatePhysicsRelationship(
        PhysicsRelationship relationship,
        const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Perform multi-sensor correlation analysis
     * @param sensors Sensors to analyze
     * @return Correlation matrix and validation result
     */
    std::pair<std::vector<std::vector<double>>, ValidationResult>
        analyzeMultiSensorCorrelation(const std::vector<std::shared_ptr<Sensor>>& sensors);

    /**
     * @brief Detect anomalies using advanced algorithms
     * @param method Detection method to use
     * @param sensorData Recent sensor data history
     * @return Anomaly scores and detected anomalies
     */
    std::vector<double> detectAnomalies(
        AnomalyDetectionMethod method,
        const std::vector<std::vector<double>>& sensorData);

    /**
     * @brief Monitor and predict sensor health
     * @param sensor Sensor to monitor
     * @return Current and predicted health status
     */
    SensorHealthStatus monitorSensorHealth(const std::shared_ptr<Sensor>& sensor);

    /**
     * @brief Update sensor health model with new data
     * @param sensor Sensor to update
     * @param validationResult Recent validation result
     */
    void updateSensorHealthModel(
        const std::shared_ptr<Sensor>& sensor,
        const ValidationResult& validationResult);

    /**
     * @brief Get comprehensive validation report
     * @return Detailed validation status and metrics
     */
    std::string generateValidationReport() const;

    /**
     * @brief Get current configuration
     */
    const Config& getConfig() const { return config_; }

    /**
     * @brief Update configuration
     */
    void updateConfig(const Config& newConfig) { config_ = newConfig; }

    /**
     * @brief Enable/disable specific physics relationships
     */
    void setPhysicsRelationshipEnabled(PhysicsRelationship relationship, bool enabled);

    /**
     * @brief Set custom validation function for specific sensor combinations
     */
    void setCustomValidator(
        const std::string& name,
        std::function<ValidationResult(const std::vector<std::shared_ptr<Sensor>>&)> validator);

private:
    Config config_;

    // Validation state
    std::unordered_map<std::string, ValidationResult> lastValidationResults_;
    std::unordered_map<std::string, SensorHealthStatus> sensorHealthStatus_;
    std::chrono::steady_clock::time_point lastHealthCheck_;

    // Physics relationship validators
    std::unordered_map<PhysicsRelationship, bool> enabledRelationships_;
    std::unordered_map<PhysicsRelationship,
        std::function<ValidationResult(const std::vector<std::shared_ptr<Sensor>>&)>>
        physicsValidators_;

    // Custom validators
    std::unordered_map<std::string,
        std::function<ValidationResult(const std::vector<std::shared_ptr<Sensor>>&)>>
        customValidators_;

    // Sensor data history for analysis
    struct SensorDataHistory {
        std::deque<double> values;
        std::deque<std::chrono::steady_clock::time_point> timestamps;
        size_t maxSize{1000};

        void addSample(double value, std::chrono::steady_clock::time_point time);
        std::vector<double> getRecentValues(size_t count) const;
        double getMean() const;
        double getStdDev() const;
        double getTrend() const;  // Linear regression slope
    };

    std::unordered_map<std::string, SensorDataHistory> sensorHistory_;

    // Internal validation methods
    ValidationResult validateAirspeedAltitudeTemperature(
        const std::shared_ptr<Sensor>& airspeedSensor,
        const std::shared_ptr<Sensor>& altitudeSensor,
        const std::shared_ptr<Sensor>& temperatureSensor) const;

    ValidationResult validateMachNumberConsistency(
        const std::shared_ptr<Sensor>& airspeedSensor,
        const std::shared_ptr<Sensor>& altitudeSensor,
        const std::shared_ptr<Sensor>& temperatureSensor) const;

    ValidationResult validateCoordinatedTurn(
        const std::shared_ptr<Sensor>& bankAngleSensor,
        const std::shared_ptr<Sensor>& turnRateSensor,
        const std::shared_ptr<Sensor>& airspeedSensor) const;

    ValidationResult validateEnergyBalance(
        const std::shared_ptr<Sensor>& airspeedSensor,
        const std::shared_ptr<Sensor>& altitudeSensor,
        const std::shared_ptr<Sensor>& verticalSpeedSensor,
        const std::shared_ptr<Sensor>& pitchSensor);

    ValidationResult validateWindTriangle(
        const std::shared_ptr<Sensor>& airspeedSensor,
        const std::shared_ptr<Sensor>& groundspeedSensor,
        const std::shared_ptr<Sensor>& headingSensor,
        const std::shared_ptr<Sensor>& trackSensor);

    ValidationResult validateAccelerationForceBalance(
        const std::shared_ptr<Sensor>& accelerometerSensor,
        const std::shared_ptr<Sensor>& attitudeSensor,
        const std::shared_ptr<Sensor>& airspeedSensor);

    ValidationResult validateAngularKinematics(
        const std::shared_ptr<Sensor>& angularRateSensor,
        const std::shared_ptr<Sensor>& attitudeSensor);

    ValidationResult validateNavigationConsistency(
        const std::shared_ptr<Sensor>& gpsSensor,
        const std::shared_ptr<Sensor>& insSensor);

    // Helper methods
    double calculateCorrelation(const std::vector<double>& x, const std::vector<double>& y);
    double calculateMahalanobisDistance(
        const std::vector<double>& point,
        const std::vector<double>& mean,
        const std::vector<std::vector<double>>& covarianceInv);
    std::vector<std::vector<double>> calculateCovarianceMatrix(
        const std::vector<std::vector<double>>& data);
    bool isPositiveDefinite(const std::vector<std::vector<double>>& matrix);
    std::vector<std::vector<double>> invertMatrix(const std::vector<std::vector<double>>& matrix);

    // Initialize physics validators
    void initializePhysicsValidators();

    // Update sensor history
    void updateSensorHistory(const std::shared_ptr<Sensor>& sensor);

    // Timing validation
    bool validateTiming(std::chrono::steady_clock::time_point start) const;
};

} // namespace autopilot