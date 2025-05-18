#include <gtest/gtest.h>
#include <memory>
#include <chrono>
#include <thread>
#include <vector>
#include <string>
#include <fstream>
#include <iostream>

#include "mock_aircraft_simulation.h"
#include "enhanced_sensor_models.h"
#include "autopilot_flight_director.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "stall_protection.h"
#include "test_fixtures.h"

namespace ap {
namespace test {

/**
 * @brief Flight dynamics certification test fixture
 * 
 * This test fixture provides a framework for testing autopilot systems
 * against certification requirements using realistic flight dynamics.
 */
class FlightDynamicsCertificationTest : public ::testing::Test {
protected:
    // Mock aircraft simulation
    std::unique_ptr<MockAircraftSimulation> aircraft_sim_;
    
    // Autopilot components
    std::shared_ptr<AutopilotFlightDirector> afd_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<FlightEnvelopeProtection> fep_;
    std::shared_ptr<StallProtectionSystem> sps_;
    
    // Data recording
    struct DataPoint {
        TimePoint timestamp;
        AircraftState aircraft_state;
        AirData air_data;
        InertialData inertial_data;
        ControlCommands control_commands;
        bool stall_protection_active;
        bool envelope_protection_active;
    };
    
    std::vector<DataPoint> recorded_data_;
    std::vector<SimulationEvent> events_;
    
    // Test parameters
    double test_duration_seconds_ = 60.0;
    double data_recording_rate_hz_ = 10.0;
    
    // Certification test results
    struct CertificationTestResult {
        bool passed = false;
        std::string test_name;
        std::string description;
        std::string requirement_reference;
        std::string result_details;
    };
    
    std::vector<CertificationTestResult> test_results_;
    
    void SetUp() override {
        // Create aircraft simulation with realistic dynamics
        aircraft_sim_ = std::make_unique<MockAircraftSimulation>();
        
        // Configure aircraft
        AircraftConfiguration config;
        config.mass_kg = 50000.0;  // Medium-sized commercial aircraft
        config.wing_area_m2 = 120.0;
        config.wing_span_m = 35.0;
        config.mean_aerodynamic_chord_m = 4.0;
        config.num_engines = 2;
        config.max_thrust_per_engine_N = 70000.0;
        
        aircraft_sim_->configureAircraft(config);
        
        // Configure atmospheric conditions
        AtmosphericConditions atmos;
        atmos.pressure_hPa = 1013.25;    // Standard sea level pressure
        atmos.temperature_C = 15.0;      // Standard temperature
        
        aircraft_sim_->configureAtmosphere(atmos);
        
        // Create autopilot components
        afd_ = std::make_shared<AutopilotFlightDirector>();
        fep_ = std::make_shared<FlightEnvelopeProtection>();
        sps_ = std::make_shared<StallProtectionSystem>();
        
        // Initialize components
        ASSERT_TRUE(afd_->initialize());
        ASSERT_TRUE(fep_->initialize());
        ASSERT_TRUE(sps_->initialize());
        
        // Initialize aircraft simulation
        ASSERT_TRUE(aircraft_sim_->initialize());
        
        // Set up event recording
        aircraft_sim_->addEventCallback([this](const SimulationEvent& event) {
            events_.push_back(event);
        });
    }
    
    void TearDown() override {
        // Stop simulation
        if (aircraft_sim_) {
            aircraft_sim_->stop();
        }
    }
    
    // Run a test scenario for a specified duration
    void runTestScenario(double duration_seconds) {
        // Clear previous data
        recorded_data_.clear();
        events_.clear();
        
        // Start the simulation
        aircraft_sim_->start();
        
        // Recording interval
        const auto recording_interval = std::chrono::milliseconds(
            static_cast<int>(1000.0 / data_recording_rate_hz_));
        
        // Test start time
        auto start_time = std::chrono::steady_clock::now();
        
        // Record data loop
        while (std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start_time).count() < duration_seconds) {
            
            // Record data point
            DataPoint data_point;
            data_point.timestamp = std::chrono::system_clock::now();
            data_point.aircraft_state = aircraft_sim_->getAircraftState();
            data_point.air_data = aircraft_sim_->getAirDataSensors()[0]->read();
            data_point.inertial_data = aircraft_sim_->getInertialSensors()[0]->read();
            
            // Process autopilot and protection systems
            auto fcc = aircraft_sim_->getFlightControlComputer();
            AutopilotCommands autopilot_cmds = afd_->generate_commands(
                data_point.air_data, data_point.inertial_data);
            
            // Compute FCC commands
            data_point.control_commands = fcc->compute_control_commands(
                data_point.air_data, data_point.inertial_data, autopilot_cmds);
            
            // Process through protection systems
            ControlCommands protected_cmds = fep_->protect_commands(
                data_point.air_data, data_point.inertial_data, data_point.control_commands);
            
            // Process stall protection
            StallProtectionStatus sps_status = sps_->process(data_point.air_data);
            
            // Record protection status
            data_point.stall_protection_active = sps_status.stick_shaker_active || sps_status.stick_pusher_active;
            data_point.envelope_protection_active = 
                (protected_cmds.elevator != data_point.control_commands.elevator) ||
                (protected_cmds.aileron != data_point.control_commands.aileron) ||
                (protected_cmds.rudder != data_point.control_commands.rudder);
            
            // Apply protected commands to aircraft
            aircraft_sim_->setControlInputs(protected_cmds);
            
            // Add data point to recorded data
            recorded_data_.push_back(data_point);
            
            // Sleep until next recording interval
            std::this_thread::sleep_for(recording_interval);
        }
        
        // Stop the simulation
        aircraft_sim_->stop();
        
        // Get any additional events
        auto sim_events = aircraft_sim_->getEvents();
        for (const auto& event : sim_events) {
            if (std::find_if(events_.begin(), events_.end(), 
                    [&](const auto& e) { 
                        return e.type == event.type && e.description == event.description; 
                    }) == events_.end()) {
                events_.push_back(event);
            }
        }
    }
    
    // Evaluate execution time and latency requirements
    CertificationTestResult evaluateExecutionTimeRequirement() {
        CertificationTestResult result;
        result.test_name = "FCC Execution Time";
        result.requirement_reference = "Section 1.2 - Execution Time & Latency";
        result.description = "Each FCC iteration cycle shall complete within 20 ms";
        
        // Measure execution time of FCC
        auto fcc = aircraft_sim_->getFlightControlComputer();
        AirData air_data = aircraft_sim_->getAirDataSensors()[0]->read();
        InertialData inertial_data = aircraft_sim_->getInertialSensors()[0]->read();
        AutopilotCommands autopilot_cmds;
        
        // Measure multiple times
        const int num_iterations = 20;
        std::vector<double> execution_times_ms;
        
        for (int i = 0; i < num_iterations; i++) {
            auto start_time = std::chrono::high_resolution_clock::now();
            fcc->compute_control_commands(air_data, inertial_data, autopilot_cmds);
            auto end_time = std::chrono::high_resolution_clock::now();
            
            double exec_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
            execution_times_ms.push_back(exec_time_ms);
        }
        
        // Calculate statistics
        double max_time = *std::max_element(execution_times_ms.begin(), execution_times_ms.end());
        double avg_time = 0.0;
        for (const auto& time : execution_times_ms) {
            avg_time += time;
        }
        avg_time /= num_iterations;
        
        // Evaluate against requirement
        result.passed = max_time <= 20.0;
        result.result_details = "Maximum execution time: " + std::to_string(max_time) +
                               " ms, Average: " + std::to_string(avg_time) + " ms";
        
        return result;
    }
    
    // Evaluate altitude hold accuracy requirement
    CertificationTestResult evaluateAltitudeHoldAccuracy() {
        CertificationTestResult result;
        result.test_name = "Altitude Hold Accuracy";
        result.requirement_reference = "Section 1.2 - Tracking Accuracy";
        result.description = "Altitude hold accuracy: ±50 ft of target altitude in steady cruise conditions";
        
        // Set up altitude hold mode
        afd_->set_mode(AutopilotMode::ALTITUDE_HOLD);
        afd_->set_target_altitude(10000.0); // 10,000 ft
        
        // Run test scenario
        runTestScenario(30.0); // 30 seconds
        
        // Analyze altitude hold accuracy
        double max_altitude_error = 0.0;
        double avg_altitude_error = 0.0;
        int steady_state_samples = 0;
        
        // Only analyze the latter half of the data (after settling)
        size_t start_idx = recorded_data_.size() / 2;
        
        for (size_t i = start_idx; i < recorded_data_.size(); i++) {
            double altitude = recorded_data_[i].air_data.pressure_altitude;
            double error = std::abs(altitude - 10000.0);
            
            max_altitude_error = std::max(max_altitude_error, error);
            avg_altitude_error += error;
            steady_state_samples++;
        }
        
        if (steady_state_samples > 0) {
            avg_altitude_error /= steady_state_samples;
        }
        
        // Evaluate against requirement
        result.passed = max_altitude_error <= 50.0;
        result.result_details = "Maximum altitude error: " + std::to_string(max_altitude_error) +
                               " ft, Average: " + std::to_string(avg_altitude_error) + " ft";
        
        return result;
    }
    
    // Evaluate heading hold accuracy requirement
    CertificationTestResult evaluateHeadingHoldAccuracy() {
        CertificationTestResult result;
        result.test_name = "Heading Hold Accuracy";
        result.requirement_reference = "Section 1.2 - Tracking Accuracy";
        result.description = "Heading hold accuracy: ±2° in nominal flight envelope";
        
        // Set up heading hold mode
        afd_->set_mode(AutopilotMode::HEADING_HOLD);
        afd_->set_target_heading(90.0); // East
        
        // Run test scenario
        runTestScenario(30.0); // 30 seconds
        
        // Analyze heading hold accuracy
        double max_heading_error = 0.0;
        double avg_heading_error = 0.0;
        int steady_state_samples = 0;
        
        // Only analyze the latter half of the data (after settling)
        size_t start_idx = recorded_data_.size() / 2;
        
        for (size_t i = start_idx; i < recorded_data_.size(); i++) {
            double heading = recorded_data_[i].inertial_data.yaw;
            
            // Handle wrap-around at 0/360
            double error = std::abs(heading - 90.0);
            if (error > 180.0) {
                error = 360.0 - error;
            }
            
            max_heading_error = std::max(max_heading_error, error);
            avg_heading_error += error;
            steady_state_samples++;
        }
        
        if (steady_state_samples > 0) {
            avg_heading_error /= steady_state_samples;
        }
        
        // Evaluate against requirement
        result.passed = max_heading_error <= 2.0;
        result.result_details = "Maximum heading error: " + std::to_string(max_heading_error) +
                               "°, Average: " + std::to_string(avg_heading_error) + "°";
        
        return result;
    }
    
    // Evaluate mode transition timing requirement
    CertificationTestResult evaluateModeTransitionTiming() {
        CertificationTestResult result;
        result.test_name = "Mode Transition Timing";
        result.requirement_reference = "Section 2.2 - Mode Transition Timing";
        result.description = "Engaging a new mode shall occur within 1 second after pilot selection";
        
        // Measure mode transition time
        auto start_time = std::chrono::high_resolution_clock::now();
        afd_->set_mode(AutopilotMode::ALTITUDE_HOLD);
        auto end_time = std::chrono::high_resolution_clock::now();
        
        double transition_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        
        // Evaluate against requirement (1 second = 1000 ms)
        result.passed = transition_time_ms <= 1000.0;
        result.result_details = "Mode transition time: " + std::to_string(transition_time_ms) + " ms";
        
        return result;
    }
    
    // Evaluate pilot override detection requirement
    CertificationTestResult evaluatePilotOverrideDetection() {
        CertificationTestResult result;
        result.test_name = "Pilot Override Detection";
        result.requirement_reference = "Section 2.1 - Pilot Control Inputs";
        result.description = "Pilot override shall be recognized immediately (< 100 ms)";
        
        // Set up autopilot mode
        afd_->set_mode(AutopilotMode::ALTITUDE_HOLD);
        
        // Measure override detection time
        auto start_time = std::chrono::high_resolution_clock::now();
        afd_->process_pilot_input(true); // Simulate pilot input
        auto end_time = std::chrono::high_resolution_clock::now();
        
        double detection_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        
        // Check if mode changed due to override
        bool mode_changed = afd_->get_current_mode() != AutopilotMode::ALTITUDE_HOLD;
        
        // Evaluate against requirement
        result.passed = detection_time_ms <= 100.0 && mode_changed;
        result.result_details = "Override detection time: " + std::to_string(detection_time_ms) +
                               " ms, Mode changed: " + (mode_changed ? "Yes" : "No");
        
        return result;
    }
    
    // Evaluate sensor fusion pipeline latency requirement
    CertificationTestResult evaluateSensorFusionLatency() {
        CertificationTestResult result;
        result.test_name = "Sensor Fusion Pipeline Latency";
        result.requirement_reference = "Section 3.2 - Timing Bounds";
        result.description = "End-to-end sensor pipeline latency must be < 50 ms";
        
        // Create data fusion manager
        auto data_fusion = std::make_shared<DataFusionManager>();
        
        // Initialize with sensors
        data_fusion->initialize(aircraft_sim_->getAirDataSensors(), aircraft_sim_->getInertialSensors());
        
        // Measure fusion latency
        auto start_time = std::chrono::high_resolution_clock::now();
        data_fusion->get_fused_data();
        auto end_time = std::chrono::high_resolution_clock::now();
        
        double fusion_time_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
        
        // Evaluate against requirement
        result.passed = fusion_time_ms <= 50.0;
        result.result_details = "Sensor fusion latency: " + std::to_string(fusion_time_ms) + " ms";
        
        return result;
    }
    
    // Evaluate stall protection warning threshold
    CertificationTestResult evaluateStallWarningThreshold() {
        CertificationTestResult result;
        result.test_name = "Stall Warning Threshold";
        result.requirement_reference = "Section 5.2 - Stall Warning Threshold";
        result.description = "The threshold for pre-stall warning must activate at least 5 knots above actual stall speed";
        
        // Configure for approach to stall
        runStallApproachScenario();
        
        // Analyze data to find when stall warning activated
        double warning_airspeed = 0.0;
        double warning_aoa = 0.0;
        bool warning_activated = false;
        
        for (const auto& data_point : recorded_data_) {
            // Check for stall warning events
            for (const auto& event : events_) {
                if (event.type == SimulationEventType::STALL_WARNING) {
                    warning_activated = true;
                    warning_airspeed = data_point.air_data.indicated_airspeed;
                    warning_aoa = data_point.air_data.angle_of_attack;
                    break;
                }
            }
            
            if (warning_activated) {
                break;
            }
        }
        
        // Stall speed is typically around 100 knots for our simulated aircraft
        const double estimated_stall_speed = 100.0;
        
        // Evaluate against requirement
        bool airspeed_margin_adequate = warning_airspeed >= (estimated_stall_speed + 5.0);
        
        result.passed = warning_activated && airspeed_margin_adequate;
        result.result_details = "Warning activated: " + (warning_activated ? "Yes" : "No") +
                               ", Warning airspeed: " + std::to_string(warning_airspeed) +
                               " knots, Warning AoA: " + std::to_string(warning_aoa) + "°";
        
        return result;
    }
    
    // Evaluate stall protection response time
    CertificationTestResult evaluateStallProtectionResponseTime() {
        CertificationTestResult result;
        result.test_name = "Stall Protection Response Time";
        result.requirement_reference = "Section 5.2 - Stick Pusher Timing";
        result.description = "A stick pusher command shall activate within 1 second of sustained critical AoA exceedance";
        
        // Run stall protection scenario
        runStallApproachScenario();
        
        // Find events for analysis
        TimePoint critical_aoa_time;
        TimePoint pusher_active_time;
        bool critical_aoa_reached = false;
        bool pusher_activated = false;
        
        // Find when critical AoA was reached (above 15 degrees)
        for (const auto& data_point : recorded_data_) {
            if (data_point.air_data.angle_of_attack > 15.0 && !critical_aoa_reached) {
                critical_aoa_reached = true;
                critical_aoa_time = data_point.timestamp;
            }
            
            // Check for stall protection active events
            for (const auto& event : events_) {
                if (event.type == SimulationEventType::STALL_PROTECTION_ACTIVE && !pusher_activated) {
                    pusher_activated = true;
                    pusher_active_time = event.timestamp;
                    break;
                }
            }
            
            if (critical_aoa_reached && pusher_activated) {
                break;
            }
        }
        
        // Calculate response time
        double response_time_ms = 0.0;
        if (critical_aoa_reached && pusher_activated) {
            response_time_ms = std::chrono::duration<double, std::milli>(
                pusher_active_time - critical_aoa_time).count();
        }
        
        // Evaluate against requirement (1 second = 1000 ms)
        result.passed = critical_aoa_reached && pusher_activated && response_time_ms <= 1000.0;
        result.result_details = "Critical AoA reached: " + (critical_aoa_reached ? "Yes" : "No") +
                               ", Pusher activated: " + (pusher_activated ? "Yes" : "No") +
                               ", Response time: " + std::to_string(response_time_ms) + " ms";
        
        return result;
    }
    
    // Evaluate envelope protection intervention timing
    CertificationTestResult evaluateEnvelopeProtectionTiming() {
        CertificationTestResult result;
        result.test_name = "Envelope Protection Intervention Timing";
        result.requirement_reference = "Section 4.2 - Intervention Timing";
        result.description = "From detection of an envelope exceedance condition to override command shall occur within 200 ms";
        
        // Configure for overspeed
        runOverspeedScenario();
        
        // Find events for analysis
        TimePoint exceedance_time;
        TimePoint intervention_time;
        bool exceedance_detected = false;
        bool intervention_occurred = false;
        
        // Find when overspeed condition was reached
        for (const auto& data_point : recorded_data_) {
            if (data_point.air_data.indicated_airspeed > 350.0 && !exceedance_detected) {
                exceedance_detected = true;
                exceedance_time = data_point.timestamp;
            }
            
            // Check if envelope protection intervened
            if (exceedance_detected && data_point.envelope_protection_active && !intervention_occurred) {
                intervention_occurred = true;
                intervention_time = data_point.timestamp;
                break;
            }
        }
        
        // Calculate intervention time
        double intervention_time_ms = 0.0;
        if (exceedance_detected && intervention_occurred) {
            intervention_time_ms = std::chrono::duration<double, std::milli>(
                intervention_time - exceedance_time).count();
        }
        
        // Evaluate against requirement
        result.passed = exceedance_detected && intervention_occurred && intervention_time_ms <= 200.0;
        result.result_details = "Exceedance detected: " + (exceedance_detected ? "Yes" : "No") +
                               ", Intervention occurred: " + (intervention_occurred ? "Yes" : "No") +
                               ", Intervention time: " + std::to_string(intervention_time_ms) + " ms";
        
        return result;
    }
    
    // Run all certification tests
    void runAllCertificationTests() {
        test_results_.clear();
        
        // Execute all tests
        test_results_.push_back(evaluateExecutionTimeRequirement());
        test_results_.push_back(evaluateAltitudeHoldAccuracy());
        test_results_.push_back(evaluateHeadingHoldAccuracy());
        test_results_.push_back(evaluateModeTransitionTiming());
        test_results_.push_back(evaluatePilotOverrideDetection());
        test_results_.push_back(evaluateSensorFusionLatency());
        test_results_.push_back(evaluateStallWarningThreshold());
        test_results_.push_back(evaluateStallProtectionResponseTime());
        test_results_.push_back(evaluateEnvelopeProtectionTiming());
        
        // Print test results
        printTestResults();
    }
    
    // Helper to run stall approach scenario
    void runStallApproachScenario() {
        // Reset simulation and recorded data
        recorded_data_.clear();
        events_.clear();
        
        // Configure aircraft for approach to stall
        AircraftState state = aircraft_sim_->getAircraftState();
        
        // Configure airspeed to gradually decrease and AoA to increase
        auto air_sensors = aircraft_sim_->getAirDataSensors();
        for (const auto& sensor : air_sensors) {
            auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                // Set initial values
                AirData data;
                data.indicated_airspeed = 150.0;     // Start at 150 knots
                data.calibrated_airspeed = 150.0;
                data.true_airspeed = 150.0;
                data.angle_of_attack = 5.0;          // Start at moderate AoA
                data.pressure_altitude = 10000.0;
                mock_sensor->setAirData(data);
                
                // Configure dynamic parameters
                mock_sensor->setDynamicParameter("indicated_airspeed", 
                    [](double current, double elapsed_sec) {
                        return std::max(80.0, current - (elapsed_sec * 3.0)); // Decrease by 3 knots per second
                    });
                
                mock_sensor->setDynamicParameter("angle_of_attack", 
                    [](double current, double elapsed_sec) {
                        return std::min(20.0, current + (elapsed_sec * 0.8)); // Increase by 0.8 degrees per second
                    });
            }
        }
        
        // Run scenario
        runTestScenario(20.0); // 20 seconds
    }
    
    // Helper to run overspeed scenario
    void runOverspeedScenario() {
        // Reset simulation and recorded data
        recorded_data_.clear();
        events_.clear();
        
        // Configure aircraft for overspeed
        AircraftState state = aircraft_sim_->getAircraftState();
        
        // Configure airspeed to gradually increase
        auto air_sensors = aircraft_sim_->getAirDataSensors();
        for (const auto& sensor : air_sensors) {
            auto mock_sensor = std::dynamic_pointer_cast<MockAirDataSensor>(sensor);
            if (mock_sensor) {
                // Set initial values
                AirData data;
                data.indicated_airspeed = 300.0;     // Start at 300 knots
                data.calibrated_airspeed = 300.0;
                data.true_airspeed = 300.0;
                data.angle_of_attack = 2.0;          // Low AoA
                data.pressure_altitude = 30000.0;    // High altitude
                mock_sensor->setAirData(data);
                
                // Configure dynamic parameters
                mock_sensor->setDynamicParameter("indicated_airspeed", 
                    [](double current, double elapsed_sec) {
                        return std::min(400.0, current + (elapsed_sec * 5.0)); // Increase by 5 knots per second
                    });
            }
        }
        
        // Run scenario
        runTestScenario(20.0); // 20 seconds
    }
    
    // Print test results summary
    void printTestResults() {
        std::cout << "===== CERTIFICATION TEST RESULTS =====" << std::endl;
        
        int passed_count = 0;
        int total_count = test_results_.size();
        
        for (const auto& result : test_results_) {
            std::cout << result.test_name << " (" << result.requirement_reference << "): " 
                      << (result.passed ? "PASSED" : "FAILED") << std::endl;
            std::cout << "  Description: " << result.description << std::endl;
            std::cout << "  Details: " << result.result_details << std::endl;
            std::cout << std::endl;
            
            if (result.passed) {
                passed_count++;
            }
        }
        
        double pass_percentage = (static_cast<double>(passed_count) / total_count) * 100.0;
        
        std::cout << "Summary: " << passed_count << " / " << total_count 
                  << " tests passed (" << pass_percentage << "%)" << std::endl;
        std::cout << "=====================================" << std::endl;
    }
    
    // Export test results to CSV
    void exportTestResultsToCSV(const std::string& filename) {
        std::ofstream file(filename);
        
        if (file.is_open()) {
            // Header
            file << "Test Name,Requirement Reference,Description,Result,Details" << std::endl;
            
            // Data
            for (const auto& result : test_results_) {
                file << result.test_name << ","
                     << result.requirement_reference << ","
                     << "\"" << result.description << "\","
                     << (result.passed ? "PASS" : "FAIL") << ","
                     << "\"" << result.result_details << "\"" << std::endl;
            }
            
            file.close();
        }
    }
};

/**
 * @brief Test case for executing all certification requirements
 */
TEST_F(FlightDynamicsCertificationTest, AllCertificationRequirements) {
    // Run all certification tests
    runAllCertificationTests();
    
    // Export results
    exportTestResultsToCSV("certification_test_results.csv");
    
    // Check overall certification status
    int passed_count = 0;
    for (const auto& result : test_results_) {
        if (result.passed) {
            passed_count++;
        }
    }
    
    // At least 80% of tests must pass for overall certification
    double pass_percentage = (static_cast<double>(passed_count) / test_results_.size()) * 100.0;
    EXPECT_GE(pass_percentage, 80.0) << "Certification requires at least 80% of tests to pass";
}

/**
 * @brief Test case for altitude hold accuracy
 */
TEST_F(FlightDynamicsCertificationTest, AltitudeHoldAccuracy) {
    // Run specific altitude hold test
    auto result = evaluateAltitudeHoldAccuracy();
    EXPECT_TRUE(result.passed) << "Altitude hold accuracy test failed: " << result.result_details;
}

/**
 * @brief Test case for heading hold accuracy
 */
TEST_F(FlightDynamicsCertificationTest, HeadingHoldAccuracy) {
    // Run specific heading hold test
    auto result = evaluateHeadingHoldAccuracy();
    EXPECT_TRUE(result.passed) << "Heading hold accuracy test failed: " << result.result_details;
}

/**
 * @brief Test case for stall protection response
 */
TEST_F(FlightDynamicsCertificationTest, StallProtectionResponse) {
    // Run specific stall protection tests
    auto threshold_result = evaluateStallWarningThreshold();
    auto response_result = evaluateStallProtectionResponseTime();
    
    EXPECT_TRUE(threshold_result.passed) 
        << "Stall warning threshold test failed: " << threshold_result.result_details;
    
    EXPECT_TRUE(response_result.passed) 
        << "Stall protection response time test failed: " << response_result.result_details;
}

/**
 * @brief Test case for envelope protection timing
 */
TEST_F(FlightDynamicsCertificationTest, EnvelopeProtectionTiming) {
    // Run specific envelope protection test
    auto result = evaluateEnvelopeProtectionTiming();
    EXPECT_TRUE(result.passed) << "Envelope protection timing test failed: " << result.result_details;
}

} // namespace test
} // namespace ap