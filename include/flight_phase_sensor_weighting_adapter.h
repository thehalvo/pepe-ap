#ifndef FLIGHT_PHASE_SENSOR_WEIGHTING_ADAPTER_H
#define FLIGHT_PHASE_SENSOR_WEIGHTING_ADAPTER_H

#include "ap_types.h"
#include "sensor_voting_algorithms.h"
#include <array>
#include <chrono>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Sensor type enumeration for weight configuration
 *
 * Represents the primary sensor categories used in sensor fusion.
 * Each sensor type may have different reliability characteristics
 * across different flight phases.
 */
enum class SensorType {
    GPS_POSITION,           // GPS position (latitude, longitude)
    GPS_VELOCITY,           // GPS velocity
    INS_POSITION,           // Inertial Navigation System position
    INS_VELOCITY,           // INS velocity
    INS_ATTITUDE,           // INS attitude (roll, pitch, yaw)
    INS_ANGULAR_RATES,      // INS angular rates
    PITOT_AIRSPEED,         // Pitot static airspeed
    STATIC_ALTITUDE,        // Static pressure altitude
    AOA_VANE,               // Angle of attack vane sensor
    SIDESLIP_VANE,          // Sideslip angle vane sensor
    RADAR_ALTITUDE,         // Radio/radar altimeter
    MAGNETOMETER,           // Magnetic heading sensor
    ACCELEROMETER,          // Body frame accelerometers
    BAROMETRIC_RATE,        // Barometric vertical speed
    TOTAL_AIR_TEMPERATURE,  // Total air temperature sensor
    COUNT                   // Total number of sensor types
};

/**
 * @brief Flight dynamics state for dynamic weight adjustment
 *
 * Captures the current flight dynamics that may affect sensor
 * reliability and optimal weighting.
 */
struct FlightDynamicsState {
    double airspeed_kts = 150.0;            // Current airspeed in knots
    double altitude_ft = 10000.0;           // Current altitude in feet AGL
    double vertical_speed_fpm = 0.0;        // Vertical speed in feet per minute
    double bank_angle_deg = 0.0;            // Bank angle in degrees
    double pitch_angle_deg = 0.0;           // Pitch angle in degrees
    double load_factor_g = 1.0;             // Load factor in g
    double heading_rate_dps = 0.0;          // Heading rate in degrees per second
    double acceleration_g = 0.0;            // Body acceleration magnitude in g
    bool on_ground = false;                 // Aircraft on ground
    bool gear_down = false;                 // Landing gear extended
    bool high_alpha_regime = false;         // High angle of attack flight
    bool turbulence_detected = false;       // Turbulence conditions detected
    double gps_dilution_of_precision = 1.0; // GPS DOP value
    bool gps_available = true;              // GPS signal available
    TimePoint timestamp = std::chrono::steady_clock::now();
};

/**
 * @brief Sensor weight configuration for a single sensor type
 */
struct SensorWeightConfig {
    double base_weight = 1.0;               // Base weight (0.0 to 1.0)
    double min_weight = 0.1;                // Minimum allowed weight
    double max_weight = 1.0;                // Maximum allowed weight
    double reliability_factor = 1.0;        // Current reliability factor
    double dynamics_adjustment = 0.0;       // Adjustment based on flight dynamics
    bool enabled = true;                    // Sensor type enabled for fusion
};

/**
 * @brief Flight phase sensor weight profile
 *
 * Contains weight configurations for all sensor types
 * optimized for a specific flight phase.
 */
struct FlightPhaseWeightProfile {
    FlightPhase phase = FlightPhase::CRUISE;
    std::array<SensorWeightConfig, static_cast<size_t>(SensorType::COUNT)> sensor_weights;
    std::string rationale;                  // Documentation of weight rationale
    double transition_time_sec = 2.0;       // Time to transition from previous phase weights
};

/**
 * @brief Weight transition state for smooth blending between phases
 */
struct WeightTransitionState {
    FlightPhase from_phase = FlightPhase::CRUISE;
    FlightPhase to_phase = FlightPhase::CRUISE;
    double transition_progress = 1.0;       // 0.0 = from_phase, 1.0 = to_phase
    TimePoint transition_start;
    double transition_duration_sec = 2.0;
    bool transition_active = false;
};

/**
 * @brief Computed effective weights for current conditions
 */
struct EffectiveSensorWeights {
    std::array<double, static_cast<size_t>(SensorType::COUNT)> weights;
    FlightPhase current_phase = FlightPhase::CRUISE;
    bool transition_active = false;
    double transition_progress = 1.0;
    TimePoint computation_time;
    std::string adjustment_notes;
};

/**
 * @brief Flight Phase Sensor Weighting Adapter
 *
 * Provides adaptive sensor weighting based on flight phase and flight dynamics.
 * This class implements requirement DR-SIF-03 for configurable sensor weighting
 * in fusion algorithms, and addresses the gap in flight phase based weight
 * adaptation identified in the sensor fusion implementation.
 *
 * Key features:
 * - Predefined weight profiles for each flight phase (TAXI through EMERGENCY)
 * - Smooth weight transitions between flight phases
 * - Dynamic weight adjustment based on flight dynamics
 * - Integration points for sensor voting and fusion algorithms
 * - Certification evidence generation for DO-178C compliance
 *
 * Weight philosophy per flight phase:
 * - TAXI: High GPS position weight, low INS integration, radar altimeter primary
 * - TAKEOFF: Increased INS weight, pitot critical, reduced GPS velocity reliance
 * - CLIMB: Balanced GPS/INS, high pitot/static weight
 * - CRUISE: Optimal GPS/INS blend, standard air data weights
 * - DESCENT: Similar to climb with altitude emphasis
 * - APPROACH: Increased INS for precision, radar altimeter critical
 * - LANDING: Radar altimeter dominant, INS primary for attitude, reduced GPS
 * - EMERGENCY: Conservative weights with redundancy emphasis
 *
 * DAL: B (hazardous failure condition due to impact on sensor fusion accuracy)
 *
 * @requirement [DR-SIF-03] Configurable sensor weighting for fusion algorithms
 * @requirement [FR-SIF-05] Data fusion using Kalman filtering or equivalent
 * @requirement [PR-SIF-01] Process sensor data at minimum 40 Hz
 */
class FlightPhaseSensorWeightingAdapter {
public:
    /**
     * @brief Configuration for the weighting adapter
     */
    struct Configuration {
        bool enable_dynamic_adjustment = true;       // Enable flight dynamics based adjustment
        bool enable_smooth_transitions = true;       // Enable gradual weight transitions
        double default_transition_time_sec = 2.0;    // Default transition duration
        double dynamics_adjustment_rate = 0.1;       // Rate of dynamics based adjustment
        double min_weight_floor = 0.05;              // Absolute minimum weight
        double gps_degradation_threshold = 5.0;      // DOP threshold for GPS degradation
        double high_dynamics_threshold_g = 0.3;      // Acceleration threshold for dynamics
        double turbulence_weight_reduction = 0.2;    // Weight reduction during turbulence
        bool enable_certification_logging = true;    // Log weight changes for certification
    };

    /**
     * @brief Certification evidence record for weight changes
     */
    struct WeightChangeRecord {
        TimePoint timestamp;
        FlightPhase phase;
        SensorType sensor;
        double previous_weight;
        double new_weight;
        std::string reason;
        FlightDynamicsState dynamics;
    };

    /**
     * @brief Performance metrics for certification compliance
     */
    struct PerformanceMetrics {
        size_t total_weight_computations = 0;
        size_t phase_transitions = 0;
        size_t dynamics_adjustments = 0;
        double avg_computation_time_us = 0.0;
        double max_computation_time_us = 0.0;
        size_t weight_change_records = 0;
        bool timing_compliance = true;              // Meets 40 Hz requirement
    };

    FlightPhaseSensorWeightingAdapter();
    explicit FlightPhaseSensorWeightingAdapter(const Configuration& config);
    ~FlightPhaseSensorWeightingAdapter() = default;

    /**
     * @brief Initialize the weighting adapter with default phase profiles
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Set custom weight profile for a flight phase
     * @param profile Weight profile to set
     * @return Status code
     */
    StatusCode setPhaseWeightProfile(const FlightPhaseWeightProfile& profile);

    /**
     * @brief Get weight profile for a specific flight phase
     * @param phase Flight phase
     * @return Weight profile for the phase
     */
    FlightPhaseWeightProfile getPhaseWeightProfile(FlightPhase phase) const;

    /**
     * @brief Update current flight phase
     * @param new_phase New flight phase
     * @param immediate If true, apply weights immediately without transition
     */
    void setCurrentFlightPhase(FlightPhase new_phase, bool immediate = false);

    /**
     * @brief Update flight dynamics state
     * @param dynamics Current flight dynamics
     */
    void updateFlightDynamics(const FlightDynamicsState& dynamics);

    /**
     * @brief Update from sensor data (convenience method)
     * @param sensor_data Current sensor data
     */
    void updateFromSensorData(const SensorData& sensor_data);

    /**
     * @brief Get effective sensor weights for current conditions
     * @return Computed effective weights
     */
    EffectiveSensorWeights getEffectiveWeights() const;

    /**
     * @brief Get weight for a specific sensor type
     * @param sensor_type Sensor type
     * @return Effective weight for the sensor
     */
    double getSensorWeight(SensorType sensor_type) const;

    /**
     * @brief Get weights as a map for integration with voting algorithms
     * @return Map of sensor type name to weight
     */
    std::map<std::string, double> getWeightsAsMap() const;

    /**
     * @brief Convert SensorType to string name
     * @param type Sensor type
     * @return String name of sensor type
     */
    static std::string sensorTypeToString(SensorType type);

    /**
     * @brief Convert string name to SensorType
     * @param name String name
     * @return Sensor type (defaults to GPS_POSITION if unknown)
     */
    static SensorType stringToSensorType(const std::string& name);

    /**
     * @brief Check if adapter is properly initialized
     * @return true if initialized
     */
    bool isInitialized() const;

    /**
     * @brief Get current flight phase
     * @return Current flight phase
     */
    FlightPhase getCurrentPhase() const;

    /**
     * @brief Get transition state
     * @return Current weight transition state
     */
    WeightTransitionState getTransitionState() const;

    /**
     * @brief Get performance metrics
     * @return Performance metrics for certification
     */
    PerformanceMetrics getPerformanceMetrics() const;

    /**
     * @brief Get weight change history for certification evidence
     * @param max_records Maximum number of records to return
     * @return Vector of weight change records
     */
    std::vector<WeightChangeRecord> getWeightChangeHistory(size_t max_records = 1000) const;

    /**
     * @brief Generate certification evidence report
     * @return JSON formatted certification report
     */
    std::string generateCertificationReport() const;

    /**
     * @brief Clear weight change history
     */
    void clearHistory();

    /**
     * @brief Set configuration
     * @param config New configuration
     */
    void setConfiguration(const Configuration& config);

    /**
     * @brief Get current configuration
     * @return Current configuration
     */
    Configuration getConfiguration() const;

    /**
     * @brief Validate weight profiles against certification requirements
     * @return true if all profiles meet requirements
     */
    bool validateWeightProfiles() const;

private:
    /**
     * @brief Initialize default weight profiles for all flight phases
     */
    void initializeDefaultProfiles();

    /**
     * @brief Initialize weight profile for TAXI phase
     */
    void initializeTaxiProfile();

    /**
     * @brief Initialize weight profile for TAKEOFF phase
     */
    void initializeTakeoffProfile();

    /**
     * @brief Initialize weight profile for CLIMB phase
     */
    void initializeClimbProfile();

    /**
     * @brief Initialize weight profile for CRUISE phase
     */
    void initializeCruiseProfile();

    /**
     * @brief Initialize weight profile for DESCENT phase
     */
    void initializeDescentProfile();

    /**
     * @brief Initialize weight profile for APPROACH phase
     */
    void initializeApproachProfile();

    /**
     * @brief Initialize weight profile for LANDING phase
     */
    void initializeLandingProfile();

    /**
     * @brief Initialize weight profile for EMERGENCY phase
     */
    void initializeEmergencyProfile();

    /**
     * @brief Update weight transition progress
     */
    void updateTransition();

    /**
     * @brief Apply flight dynamics adjustments to weights
     * @param base_weights Base weights from phase profile
     * @return Adjusted weights
     */
    std::array<double, static_cast<size_t>(SensorType::COUNT)> applyDynamicsAdjustment(
        const std::array<double, static_cast<size_t>(SensorType::COUNT)>& base_weights) const;

    /**
     * @brief Blend weights between two phases based on transition progress
     * @param from_weights Weights from source phase
     * @param to_weights Weights for target phase
     * @param progress Transition progress (0.0 to 1.0)
     * @return Blended weights
     */
    std::array<double, static_cast<size_t>(SensorType::COUNT)> blendWeights(
        const std::array<double, static_cast<size_t>(SensorType::COUNT)>& from_weights,
        const std::array<double, static_cast<size_t>(SensorType::COUNT)>& to_weights,
        double progress) const;

    /**
     * @brief Record weight change for certification evidence
     * @param sensor Sensor type
     * @param previous_weight Previous weight value
     * @param new_weight New weight value
     * @param reason Reason for change
     */
    void recordWeightChange(SensorType sensor, double previous_weight,
                           double new_weight, const std::string& reason);

    /**
     * @brief Update performance metrics
     * @param computation_time_us Computation time in microseconds
     */
    void updateMetrics(double computation_time_us);

    // Configuration
    Configuration config_;

    // State
    bool initialized_ = false;
    FlightPhase current_phase_ = FlightPhase::CRUISE;
    FlightDynamicsState current_dynamics_;
    WeightTransitionState transition_state_;

    // Weight profiles for each flight phase
    std::map<FlightPhase, FlightPhaseWeightProfile> phase_profiles_;

    // Cached effective weights
    mutable EffectiveSensorWeights cached_weights_;
    mutable bool weights_dirty_ = true;

    // Certification evidence
    std::vector<WeightChangeRecord> weight_change_history_;
    static constexpr size_t MAX_HISTORY_SIZE = 10000;

    // Performance tracking
    PerformanceMetrics metrics_;
    std::vector<double> computation_times_;
    static constexpr size_t MAX_TIMING_SAMPLES = 1000;

    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Factory function to create default configured weighting adapter
 * @return Unique pointer to initialized adapter
 */
std::unique_ptr<FlightPhaseSensorWeightingAdapter> createDefaultWeightingAdapter();

/**
 * @brief Utility to detect flight phase from aircraft state
 * @param state Current aircraft state
 * @return Detected flight phase
 */
FlightPhase detectFlightPhaseFromState(const AircraftState& state);

/**
 * @brief Utility to create flight dynamics state from sensor data
 * @param sensor_data Current sensor data
 * @return Flight dynamics state
 */
FlightDynamicsState createFlightDynamicsFromSensorData(const SensorData& sensor_data);

} // namespace ap

#endif // FLIGHT_PHASE_SENSOR_WEIGHTING_ADAPTER_H
