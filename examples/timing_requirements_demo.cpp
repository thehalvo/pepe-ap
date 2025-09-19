#include "timing_requirements_verification.h"
#include "flight_control_computer.h"
#include "sensor_pipeline_latency.h"
#include "autopilot_flight_director.h"
#include "force_based_override_detector.h"
#include "comprehensive_fault_injection_framework.h"
#include "performance_dashboard.h"
#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <random>
#include <csignal>
#include <atomic>

using namespace ap;
using namespace std::chrono;
using namespace std::chrono_literals;

// Global flag for clean shutdown
std::atomic<bool> g_running{true};

void signalHandler(int signum) {
    std::cout << "\nShutting down timing verification demo..." << std::endl;
    g_running = false;
}

/**
 * @brief Simulates realistic FCC operation with timing measurements
 */
void simulateFCCOperation(TimingRequirementsVerification& verifier,
                         FlightControlComputer& fcc,
                         const std::string& fcc_id) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> cycle_dist(18.0, 2.0); // Mean 18ms, std 2ms

    while (g_running) {
        // Record cycle start
        MEASURE_FCC_CYCLE(verifier, fcc_id);

        // Simulate FCC processing with variable load
        auto processing_time = std::max(10.0, cycle_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(processing_time)));

        // Occasionally simulate a timing spike
        if (rand() % 100 < 5) { // 5% chance
            std::this_thread::sleep_for(milliseconds(5));
        }
    }
}

/**
 * @brief Simulates sensor-to-actuator data flow with latency tracking
 */
void simulateSensorToActuatorFlow(TimingRequirementsVerification& verifier) {
    std::vector<std::string> sensors = {"AIRSPEED", "ALTITUDE", "AOA", "PITCH_RATE"};
    std::vector<std::string> actuators = {"ELEVATOR", "AILERON", "RUDDER", "THROTTLE"};

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> sensor_dist(0, sensors.size() - 1);
    std::uniform_int_distribution<> actuator_dist(0, actuators.size() - 1);
    std::normal_distribution<> latency_dist(30.0, 5.0); // Mean 30ms, std 5ms

    while (g_running) {
        auto sensor_id = sensors[sensor_dist(gen)];
        auto actuator_id = actuators[actuator_dist(gen)];

        // Record sensor read
        auto sensor_time = steady_clock::now();
        verifier.recordSensorRead(sensor_id, sensor_time);

        // Simulate processing and transmission latency
        auto latency = std::max(15.0, latency_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(latency)));

        // Record actuator command
        verifier.recordActuatorCommand(actuator_id, sensor_id, steady_clock::now());

        std::this_thread::sleep_for(100ms); // Sensor sampling rate
    }
}

/**
 * @brief Simulates fault injection and detection scenarios
 */
void simulateFaultDetection(TimingRequirementsVerification& verifier,
                           ComprehensiveFaultInjectionFramework& fault_framework) {
    std::vector<std::string> fault_types = {
        "SENSOR_FREEZE", "SENSOR_DRIFT", "ACTUATOR_STUCK",
        "COMM_LOSS", "CPU_OVERLOAD", "MEMORY_CORRUPTION"
    };

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> fault_dist(0, fault_types.size() - 1);
    std::normal_distribution<> detection_dist(150.0, 30.0); // Mean 150ms, std 30ms

    while (g_running) {
        auto fault_type = fault_types[fault_dist(gen)];

        // Inject fault
        auto inject_time = steady_clock::now();
        verifier.recordFaultInjection(fault_type, inject_time);

        // Simulate fault detection time
        auto detection_time = std::max(50.0, detection_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(detection_time)));

        // Record detection
        verifier.recordFaultDetection(fault_type, steady_clock::now());

        std::this_thread::sleep_for(2s); // Time between fault injections
    }
}

/**
 * @brief Simulates autopilot mode engagement requests
 */
void simulateModeEngagement(TimingRequirementsVerification& verifier,
                           AutopilotFlightDirector& autopilot) {
    std::vector<AutopilotMode> modes = {
        AutopilotMode::ALTITUDE_HOLD,
        AutopilotMode::HEADING_HOLD,
        AutopilotMode::VERTICAL_SPEED,
        AutopilotMode::APPROACH,
        AutopilotMode::GO_AROUND
    };

    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> mode_dist(0, modes.size() - 1);
    std::normal_distribution<> engagement_dist(600.0, 200.0); // Mean 600ms, std 200ms

    while (g_running) {
        auto mode = modes[mode_dist(gen)];

        // Request mode
        MEASURE_MODE_ENGAGEMENT(verifier, mode);

        // Simulate mode engagement process
        auto engagement_time = std::max(200.0, engagement_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(engagement_time)));

        // Record engagement
        verifier.recordModeEngaged(mode, steady_clock::now());

        std::this_thread::sleep_for(5s); // Time between mode changes
    }
}

/**
 * @brief Simulates pilot override detection
 */
void simulatePilotOverride(TimingRequirementsVerification& verifier,
                          ForceBasedOverrideDetector& override_detector) {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> detection_dist(75.0, 15.0); // Mean 75ms, std 15ms

    while (g_running) {
        // Simulate force application
        verifier.recordForceApplication(steady_clock::now());

        // Simulate detection processing
        auto detection_time = std::max(30.0, detection_dist(gen));
        std::this_thread::sleep_for(milliseconds(static_cast<int>(detection_time)));

        // Record detection
        verifier.recordOverrideDetected(steady_clock::now());

        std::this_thread::sleep_for(3s); // Time between override events
    }
}

/**
 * @brief Display real-time timing statistics
 */
void displayTimingDashboard(TimingRequirementsVerification& verifier) {
    while (g_running) {
        system("clear"); // Clear screen (use "cls" on Windows)

        std::cout << "=== REAL-TIME TIMING REQUIREMENTS VERIFICATION ===" << std::endl;
        std::cout << "Press Ctrl+C to stop\n" << std::endl;

        // Display current status
        std::cout << "Overall Status: "
                  << (verifier.allRequirementsMet() ? "\033[32mALL REQUIREMENTS MET\033[0m"
                                                    : "\033[31mVIOLATIONS DETECTED\033[0m")
                  << std::endl << std::endl;

        // Display timing statistics for each requirement
        std::vector<std::pair<std::string, Milliseconds>> requirements = {
            {"FCC_CYCLE_TIME", CriticalTimingRequirements::FCC_CYCLE_TIME},
            {"SENSOR_TO_ACTUATOR_LATENCY", CriticalTimingRequirements::SENSOR_TO_ACTUATOR_LATENCY},
            {"FAULT_DETECTION_TIME", CriticalTimingRequirements::FAULT_DETECTION_TIME},
            {"MODE_ENGAGEMENT_TIME", CriticalTimingRequirements::MODE_ENGAGEMENT_TIME},
            {"PILOT_OVERRIDE_DETECTION", CriticalTimingRequirements::PILOT_OVERRIDE_DETECTION}
        };

        std::cout << std::left << std::setw(30) << "Requirement"
                  << std::setw(15) << "Limit (ms)"
                  << std::setw(15) << "Current (ms)"
                  << std::setw(15) << "Max (ms)"
                  << std::setw(15) << "Mean (ms)"
                  << std::setw(15) << "Samples"
                  << "Status" << std::endl;
        std::cout << std::string(110, '-') << std::endl;

        for (const auto& [req_name, limit] : requirements) {
            auto stats = verifier.getTimingStatistics(req_name);

            std::cout << std::left << std::setw(30) << req_name
                      << std::setw(15) << std::fixed << std::setprecision(1) << limit
                      << std::setw(15) << (stats.sample_count > 0 ? stats.percentile_95 : 0.0)
                      << std::setw(15) << stats.max_time
                      << std::setw(15) << stats.mean_time
                      << std::setw(15) << stats.sample_count;

            if (stats.sample_count > 0) {
                if (stats.max_time <= limit) {
                    std::cout << "\033[32mPASS\033[0m";
                } else {
                    std::cout << "\033[31mFAIL\033[0m";
                }
            } else {
                std::cout << "\033[33mN/A\033[0m";
            }
            std::cout << std::endl;
        }

        // Display recent violations
        std::cout << "\n\nRecent Violations:" << std::endl;
        std::cout << std::string(110, '-') << std::endl;

        auto violations = verifier.getCurrentViolations();
        int violation_count = 0;
        for (auto it = violations.rbegin(); it != violations.rend() && violation_count < 5; ++it, ++violation_count) {
            auto time_since = duration_cast<seconds>(steady_clock::now() - it->violation_time).count();
            std::cout << "[" << time_since << "s ago] "
                      << it->requirement_name << " - "
                      << "Measured: " << std::fixed << std::setprecision(1) << it->measured_value << "ms, "
                      << "Limit: " << it->limit_value << "ms, "
                      << "Excess: " << it->excess << "ms"
                      << (it->critical ? " [CRITICAL]" : "") << std::endl;
        }

        if (violation_count == 0) {
            std::cout << "No recent violations" << std::endl;
        }

        // Display mode engagement queue
        std::cout << "\n\nMode Engagement Queue:" << std::endl;
        std::cout << std::string(110, '-') << std::endl;

        auto mode_queue = verifier.getModeQueue();
        for (const auto& req : mode_queue) {
            if (!req.completed) {
                auto elapsed = duration_cast<milliseconds>(steady_clock::now() - req.request_time).count();
                std::cout << "Mode: " << static_cast<int>(req.requested_mode)
                          << ", Elapsed: " << elapsed << "ms"
                          << (req.timed_out ? " [TIMEOUT]" : " [PENDING]") << std::endl;
            }
        }

        std::this_thread::sleep_for(1s); // Update every second
    }
}

int main() {
    std::cout << "Timing Requirements Verification Demo" << std::endl;
    std::cout << "=====================================" << std::endl;

    // Set up signal handler for clean shutdown
    signal(SIGINT, signalHandler);

    try {
        // Create verification system
        auto verifier = std::make_unique<TimingRequirementsVerification>();

        // Create system components
        auto fcc = std::make_shared<FlightControlComputer>(50.0); // 50Hz
        auto sensor_pipeline = std::make_shared<SensorPipelineLatency>();
        auto autopilot = std::make_shared<AutopilotFlightDirector>();
        auto override_detector = std::make_shared<ForceBasedOverrideDetector>();
        auto fault_framework = std::make_unique<ComprehensiveFaultInjectionFramework>();

        // Initialize components
        AircraftConfiguration config;
        config.aircraft_type = "Boeing 737-800";
        config.max_altitude_ft = 41000;
        config.max_airspeed_kts = 340;

        fcc->initialize();
        autopilot->initialize(config);
        override_detector->initialize(config);
        fault_framework->initialize(CertificationLevel::DAL_A);

        // Register components with verifier
        verifier->registerFCC(fcc);
        verifier->registerSensorPipeline(sensor_pipeline);
        verifier->registerAutopilot(autopilot);
        verifier->registerOverrideDetector(override_detector);

        // Configure monitoring
        TimingMonitorConfig monitor_config;
        monitor_config.warning_threshold_percent = 80.0;
        monitor_config.critical_threshold_percent = 90.0;

        // Set up violation callback
        verifier->setViolationCallback([](const TimingViolation& violation) {
            if (violation.critical) {
                std::cerr << "\n\033[31mCRITICAL TIMING VIOLATION: "
                          << violation.requirement_name
                          << " exceeded by " << violation.excess << "ms\033[0m" << std::endl;
            }
        });

        // Initialize and start monitoring
        if (verifier->initialize(monitor_config) != StatusCode::OK) {
            std::cerr << "Failed to initialize timing verification system" << std::endl;
            return 1;
        }

        if (verifier->startMonitoring() != StatusCode::OK) {
            std::cerr << "Failed to start timing monitoring" << std::endl;
            return 1;
        }

        std::cout << "\nStarting timing verification simulation..." << std::endl;
        std::cout << "All timing requirements will be monitored in real-time.\n" << std::endl;

        // Start simulation threads
        std::vector<std::thread> simulation_threads;

        // FCC timing simulation
        simulation_threads.emplace_back(simulateFCCOperation, std::ref(*verifier), std::ref(*fcc), "FCC1");

        // Sensor-to-actuator latency simulation
        simulation_threads.emplace_back(simulateSensorToActuatorFlow, std::ref(*verifier));

        // Fault detection simulation
        simulation_threads.emplace_back(simulateFaultDetection, std::ref(*verifier), std::ref(*fault_framework));

        // Mode engagement simulation
        simulation_threads.emplace_back(simulateModeEngagement, std::ref(*verifier), std::ref(*autopilot));

        // Pilot override simulation
        simulation_threads.emplace_back(simulatePilotOverride, std::ref(*verifier), std::ref(*override_detector));

        // Display dashboard
        std::thread dashboard_thread(displayTimingDashboard, std::ref(*verifier));

        // Wait for all threads to complete
        dashboard_thread.join();
        for (auto& thread : simulation_threads) {
            if (thread.joinable()) {
                thread.join();
            }
        }

        // Generate final certification report
        std::cout << "\nGenerating certification evidence report..." << std::endl;

        auto report = verifier->generateCertificationReport();
        std::cout << "\nCertification Report ID: " << report.report_id << std::endl;
        std::cout << "Software Version: " << report.software_version << std::endl;
        std::cout << "Hardware Platform: " << report.hardware_platform << std::endl;

        std::cout << "\nCompliance Summary:" << std::endl;
        for (const auto& [requirement, compliant] : report.compliance_summary) {
            std::cout << "  " << requirement << ": "
                      << (compliant ? "\033[32mCOMPLIANT\033[0m" : "\033[31mNON-COMPLIANT\033[0m")
                      << std::endl;
        }

        // Export timing data
        std::cout << "\nExporting timing data..." << std::endl;
        if (verifier->exportTimingData("timing_verification_results.csv", "CSV") == StatusCode::OK) {
            std::cout << "Timing data exported to timing_verification_results.csv" << std::endl;
        }

        // Export certification evidence
        auto evidence_status = verifier->generateCertificationReport();
        std::cout << "\nCertification evidence generated successfully." << std::endl;

        // Get worst-case analysis
        std::cout << "\nWorst-Case Timing Analysis:" << std::endl;
        std::cout << std::string(80, '-') << std::endl;

        auto worst_case = verifier->getWorstCaseAnalysis();
        for (const auto& [name, result] : worst_case) {
            std::cout << name << ": "
                      << std::fixed << std::setprecision(2) << result.measured_value << "ms "
                      << "(limit: " << result.required_value << "ms) - "
                      << (result.requirement_met ? "PASS" : "FAIL") << std::endl;
        }

        // Stop monitoring
        verifier->stopMonitoring();

        std::cout << "\n\nTiming verification demo completed successfully!" << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}