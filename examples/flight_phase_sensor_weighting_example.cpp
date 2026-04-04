/**
 * @file flight_phase_sensor_weighting_example.cpp
 * @brief Example demonstrating integration of FlightPhaseSensorWeightingAdapter
 *        with existing sensor fusion components
 *
 * This example shows how to:
 * 1. Initialize the flight phase sensor weighting adapter
 * 2. Integrate with SensorVotingAlgorithms for weighted voting
 * 3. Integrate with DataFusionManager for state estimation
 * 4. Update weights based on flight phase changes
 * 5. Apply dynamic adjustments based on flight conditions
 *
 * @requirement [DR-SIF-03] Configurable sensor weighting for fusion algorithms
 * @requirement [FR-SIF-05] Data fusion using Kalman filtering or equivalent
 */

#include "flight_phase_sensor_weighting_adapter.h"
#include "sensor_voting_algorithms.h"
#include "sensor_data_coordinator.h"
#include "data_fusion.h"
#include <iostream>
#include <iomanip>

namespace ap {
namespace examples {

/**
 * @brief Demonstrates basic usage of the flight phase sensor weighting adapter
 */
void demonstrateBasicUsage() {
    std::cout << "=== Basic Flight Phase Sensor Weighting Usage ===\n\n";

    // Create and initialize the adapter
    auto adapter = createDefaultWeightingAdapter();

    // Get current weights (default is CRUISE phase)
    auto weights = adapter->getEffectiveWeights();
    std::cout << "Default phase: CRUISE\n";
    std::cout << "GPS Position weight: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "INS Attitude weight: " << weights.weights[static_cast<size_t>(SensorType::INS_ATTITUDE)] << "\n";
    std::cout << "Radar Altitude weight: " << weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] << "\n\n";

    // Change to APPROACH phase
    adapter->setCurrentFlightPhase(FlightPhase::APPROACH, true);
    weights = adapter->getEffectiveWeights();
    std::cout << "Changed to phase: APPROACH\n";
    std::cout << "GPS Position weight: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "INS Attitude weight: " << weights.weights[static_cast<size_t>(SensorType::INS_ATTITUDE)] << "\n";
    std::cout << "Radar Altitude weight: " << weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] << "\n\n";

    // Change to LANDING phase
    adapter->setCurrentFlightPhase(FlightPhase::LANDING, true);
    weights = adapter->getEffectiveWeights();
    std::cout << "Changed to phase: LANDING\n";
    std::cout << "GPS Position weight: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "INS Attitude weight: " << weights.weights[static_cast<size_t>(SensorType::INS_ATTITUDE)] << "\n";
    std::cout << "Radar Altitude weight: " << weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] << "\n\n";
}

/**
 * @brief Demonstrates integration with sensor voting algorithms
 */
void demonstrateVotingIntegration() {
    std::cout << "=== Integration with Sensor Voting Algorithms ===\n\n";

    // Create weighting adapter
    auto weighting_adapter = createDefaultWeightingAdapter();

    // Create voting algorithms
    SensorVotingAlgorithms voting;
    SensorVotingAlgorithms::VotingConfiguration config;
    config.enable_adaptive_thresholds = true;
    voting.initialize(config);

    // Simulate sensor measurements with quality factors
    std::vector<SensorMeasurement> airspeed_measurements;

    SensorMeasurement pitot1;
    pitot1.sensor_id = "PITOT_1";
    pitot1.value = 250.5;
    pitot1.quality_factor = 0.95;
    pitot1.timestamp = std::chrono::steady_clock::now();
    airspeed_measurements.push_back(pitot1);

    SensorMeasurement pitot2;
    pitot2.sensor_id = "PITOT_2";
    pitot2.value = 251.2;
    pitot2.quality_factor = 0.92;
    pitot2.timestamp = std::chrono::steady_clock::now();
    airspeed_measurements.push_back(pitot2);

    SensorMeasurement pitot3;
    pitot3.sensor_id = "PITOT_3";
    pitot3.value = 249.8;
    pitot3.quality_factor = 0.88;
    pitot3.timestamp = std::chrono::steady_clock::now();
    airspeed_measurements.push_back(pitot3);

    // Get phase-specific weight for pitot airspeed
    double pitot_weight_cruise = weighting_adapter->getSensorWeight(SensorType::PITOT_AIRSPEED);
    std::cout << "Cruise phase pitot weight: " << pitot_weight_cruise << "\n";

    // Apply weighted voting
    auto result = voting.weightedAverageVoting(airspeed_measurements);
    std::cout << "Voted airspeed: " << result.voted_value << " kts (confidence: " << result.confidence << ")\n\n";

    // Change to turbulence conditions and see weight change
    FlightDynamicsState turbulent;
    turbulent.turbulence_detected = true;
    weighting_adapter->updateFlightDynamics(turbulent);

    double pitot_weight_turbulent = weighting_adapter->getSensorWeight(SensorType::PITOT_AIRSPEED);
    std::cout << "Turbulent conditions pitot weight: " << pitot_weight_turbulent << "\n";
    std::cout << "Weight reduction due to turbulence: "
              << (pitot_weight_cruise - pitot_weight_turbulent) * 100 << "%\n\n";
}

/**
 * @brief Demonstrates dynamic adjustment based on flight conditions
 */
void demonstrateDynamicAdjustment() {
    std::cout << "=== Dynamic Weight Adjustment ===\n\n";

    auto adapter = createDefaultWeightingAdapter();
    adapter->setCurrentFlightPhase(FlightPhase::CRUISE, true);

    std::cout << "Scenario: Normal cruise conditions\n";
    FlightDynamicsState normal;
    normal.gps_available = true;
    normal.gps_dilution_of_precision = 1.5;
    normal.turbulence_detected = false;
    normal.high_alpha_regime = false;
    adapter->updateFlightDynamics(normal);

    auto weights = adapter->getEffectiveWeights();
    std::cout << "  GPS Position: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "  INS Position: " << weights.weights[static_cast<size_t>(SensorType::INS_POSITION)] << "\n\n";

    std::cout << "Scenario: GPS degraded (high DOP)\n";
    FlightDynamicsState gps_degraded;
    gps_degraded.gps_available = true;
    gps_degraded.gps_dilution_of_precision = 12.0;  // High DOP
    gps_degraded.turbulence_detected = false;
    adapter->updateFlightDynamics(gps_degraded);

    weights = adapter->getEffectiveWeights();
    std::cout << "  GPS Position: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "  INS Position: " << weights.weights[static_cast<size_t>(SensorType::INS_POSITION)]
              << " (increased to compensate)\n\n";

    std::cout << "Scenario: GPS denied (spoofing detected)\n";
    FlightDynamicsState gps_denied;
    gps_denied.gps_available = false;
    gps_denied.turbulence_detected = false;
    adapter->updateFlightDynamics(gps_denied);

    weights = adapter->getEffectiveWeights();
    std::cout << "  GPS Position: " << weights.weights[static_cast<size_t>(SensorType::GPS_POSITION)] << "\n";
    std::cout << "  INS Position: " << weights.weights[static_cast<size_t>(SensorType::INS_POSITION)]
              << " (primary navigation source)\n\n";
}

/**
 * @brief Demonstrates smooth transition between flight phases
 */
void demonstrateSmoothTransition() {
    std::cout << "=== Smooth Phase Transition ===\n\n";

    auto adapter = createDefaultWeightingAdapter();
    adapter->setCurrentFlightPhase(FlightPhase::CRUISE, true);

    std::cout << "Starting in CRUISE phase\n";
    double cruise_radar = adapter->getSensorWeight(SensorType::RADAR_ALTITUDE);
    std::cout << "  Radar altimeter weight: " << cruise_radar << "\n\n";

    // Start smooth transition to APPROACH (not immediate)
    std::cout << "Initiating smooth transition to APPROACH...\n";
    adapter->setCurrentFlightPhase(FlightPhase::APPROACH, false);  // false = smooth transition

    auto transition = adapter->getTransitionState();
    std::cout << "  Transition active: " << (transition.transition_active ? "Yes" : "No") << "\n";
    std::cout << "  Duration: " << transition.transition_duration_sec << " seconds\n\n";

    // Simulate time passing and show weight interpolation
    for (int i = 0; i <= 4; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        auto weights = adapter->getEffectiveWeights();
        transition = adapter->getTransitionState();
        std::cout << "  Progress: " << std::fixed << std::setprecision(0)
                  << (transition.transition_progress * 100) << "% "
                  << "Radar weight: " << std::setprecision(3)
                  << weights.weights[static_cast<size_t>(SensorType::RADAR_ALTITUDE)] << "\n";
    }
    std::cout << "\n";
}

/**
 * @brief Demonstrates automatic phase detection from sensor data
 */
void demonstrateAutoPhaseDetection() {
    std::cout << "=== Automatic Phase Detection from Sensor Data ===\n\n";

    auto adapter = createDefaultWeightingAdapter();

    // Simulate taxi
    SensorData taxi_data;
    taxi_data.airspeed_valid = true;
    taxi_data.altitude_valid = true;
    taxi_data.attitude_valid = true;
    taxi_data.rates_valid = true;
    taxi_data.gps_valid = true;
    taxi_data.state.on_ground = true;
    taxi_data.state.airspeed = 15.0;
    taxi_data.state.altitude = 100.0;

    adapter->updateFromSensorData(taxi_data);
    std::cout << "Taxi conditions: Phase detected as "
              << static_cast<int>(adapter->getCurrentPhase()) << " (TAXI=0)\n";

    // Simulate climb
    SensorData climb_data = taxi_data;
    climb_data.state.on_ground = false;
    climb_data.state.airspeed = 280.0;
    climb_data.state.altitude = 15000.0;
    climb_data.state.vertical_speed = 2000.0;

    adapter->updateFromSensorData(climb_data);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << "Climb conditions: Phase detected as "
              << static_cast<int>(adapter->getCurrentPhase()) << " (CLIMB=3)\n";

    // Simulate cruise
    SensorData cruise_data = climb_data;
    cruise_data.state.altitude = 35000.0;
    cruise_data.state.vertical_speed = 0.0;

    adapter->updateFromSensorData(cruise_data);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << "Cruise conditions: Phase detected as "
              << static_cast<int>(adapter->getCurrentPhase()) << " (CRUISE=4)\n\n";
}

/**
 * @brief Demonstrates certification evidence generation
 */
void demonstrateCertificationEvidence() {
    std::cout << "=== Certification Evidence Generation ===\n\n";

    FlightPhaseSensorWeightingAdapter::Configuration config;
    config.enable_certification_logging = true;
    config.enable_dynamic_adjustment = true;

    FlightPhaseSensorWeightingAdapter adapter(config);
    adapter.initialize();

    // Perform various operations to generate evidence
    adapter.setCurrentFlightPhase(FlightPhase::TAKEOFF_ROLL, true);
    adapter.getEffectiveWeights();
    adapter.setCurrentFlightPhase(FlightPhase::CLIMB, true);
    adapter.getEffectiveWeights();
    adapter.setCurrentFlightPhase(FlightPhase::CRUISE, true);
    adapter.getEffectiveWeights();

    // Get metrics
    auto metrics = adapter.getPerformanceMetrics();
    std::cout << "Performance Metrics:\n";
    std::cout << "  Total weight computations: " << metrics.total_weight_computations << "\n";
    std::cout << "  Phase transitions: " << metrics.phase_transitions << "\n";
    std::cout << "  Avg computation time: " << metrics.avg_computation_time_us << " us\n";
    std::cout << "  Max computation time: " << metrics.max_computation_time_us << " us\n";
    std::cout << "  40 Hz timing compliance: " << (metrics.timing_compliance ? "PASS" : "FAIL") << "\n\n";

    // Generate report (truncated for display)
    std::string report = adapter.generateCertificationReport();
    std::cout << "Certification Report (first 500 chars):\n";
    std::cout << report.substr(0, std::min(size_t(500), report.size())) << "...\n\n";
}

} // namespace examples
} // namespace ap

int main() {
    std::cout << "Flight Phase Sensor Weighting Adapter Examples\n";
    std::cout << "===============================================\n\n";

    ap::examples::demonstrateBasicUsage();
    ap::examples::demonstrateDynamicAdjustment();
    ap::examples::demonstrateAutoPhaseDetection();
    ap::examples::demonstrateCertificationEvidence();

    // These require threading support
    // ap::examples::demonstrateSmoothTransition();
    // ap::examples::demonstrateVotingIntegration();

    std::cout << "Examples completed successfully.\n";
    return 0;
}
