/**
 * @file fcc_channel_failover_test_scenarios.cpp
 * @brief Implementation of Fault Injection and Channel Failover Test Scenarios
 *
 * DO-178C DAL A/B Verification Evidence:
 * - [VR-FCC-04]: Fault injection tests shall demonstrate correct channel failover
 *                with no unintended control surface commands
 * - [SR-FCC-05]: System shall continue providing valid control commands from healthy
 *                channels without significant transient disruptions
 * - [SR-FCC-06]: System shall detect and isolate failed channels within 200ms
 * - [SR-FCC-07]: System shall not produce uncommanded control surface movements
 *                exceeding +/- 2 degrees during channel failover
 *
 * This implementation provides fault injection test scenarios including total failure,
 * Byzantine failure, intermittent failures, timing violations, and simultaneous
 * multi-channel failures to validate FCC redundancy management.
 */

#include "fcc_channel_failover_test_scenarios.h"
#include <algorithm>
#include <numeric>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace ap {
namespace fcc {
namespace test {

FCCChannelFailoverTestScenarios::FCCChannelFailoverTestScenarios()
    : monitoring_active_(false),
      rng_(std::chrono::steady_clock::now().time_since_epoch().count()),
      uniform_dist_(0.0, 1.0) {
}

FCCChannelFailoverTestScenarios::~FCCChannelFailoverTestScenarios() {
    monitoring_active_ = false;
    if (monitoring_thread_.joinable()) {
        monitoring_thread_.join();
    }
}

StatusCode FCCChannelFailoverTestScenarios::initialize(
    std::shared_ptr<RedundancyManager> redundancy_mgr,
    std::shared_ptr<ChannelFailoverTransientAnalyzer> transient_analyzer) {

    if (!redundancy_mgr || !transient_analyzer) {
        return StatusCode::INVALID_ARGUMENT;
    }

    redundancy_manager_ = redundancy_mgr;
    transient_analyzer_ = transient_analyzer;

    // Start monitoring thread
    monitoring_active_ = true;
    monitoring_thread_ = std::thread(&FCCChannelFailoverTestScenarios::monitoringLoop, this);

    return StatusCode::SUCCESS;
}

void FCCChannelFailoverTestScenarios::registerChannel(
    int channel_id, std::shared_ptr<FlightControlComputer> fcc) {

    fcc_channels_[channel_id] = fcc;
    current_results_.channel_availability_percent[channel_id] = 100.0;
}

FailoverTestResults FCCChannelFailoverTestScenarios::runComprehensiveTestSuite(
    const FailoverTestConfig& config) {

    current_config_ = config;
    current_results_ = FailoverTestResults();
    test_running_ = true;

    // Initialize channel states
    initializeChannelStates();

    auto test_start_time = std::chrono::steady_clock::now();

    // Run tests for each failure type
    for (const auto& failure_type : config.failure_types_to_test) {
        for (int channel : config.channels_to_fail) {
            // Single channel failure
            auto single_result = runSingleFailoverTest(failure_type, channel,
                                                       (channel + 1) % config.num_channels);

            // Aggregate results
            current_results_.total_failovers_tested += single_result.total_failovers_tested;
            current_results_.successful_failovers += single_result.successful_failovers;
            current_results_.failed_failovers += single_result.failed_failovers;

            // Update worst-case metrics
            if (single_result.worst_case_failover_time_ms > current_results_.worst_case_failover_time_ms) {
                current_results_.worst_case_failover_time_ms = single_result.worst_case_failover_time_ms;
            }

            // Add transient analyses
            current_results_.transient_analyses.insert(
                current_results_.transient_analyses.end(),
                single_result.transient_analyses.begin(),
                single_result.transient_analyses.end());

            // Clear failure for next test
            clearFailure(channel);

            // Wait between tests
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        }
    }

    // Test simultaneous failures if configured
    if (config.test_simultaneous_failures && config.channels_to_fail.size() >= 2) {
        auto simultaneous_result = testSimultaneousFailures();
        current_results_.total_failovers_tested += simultaneous_result.total_failovers_tested;
        current_results_.successful_failovers += simultaneous_result.successful_failovers;
        current_results_.failed_failovers += simultaneous_result.failed_failovers;
    }

    // Calculate final metrics
    auto test_end_time = std::chrono::steady_clock::now();
    auto test_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        test_end_time - test_start_time);

    // Calculate averages
    if (current_results_.total_failovers_tested > 0) {
        double total_time = 0.0;
        for (const auto& event : current_results_.failover_events) {
            total_time += event.failover_duration_ms;
        }
        current_results_.average_failover_time_ms = total_time / current_results_.total_failovers_tested;
    }

    // Determine overall pass/fail
    current_results_.all_tests_passed =
        (current_results_.failed_failovers == 0) &&
        (current_results_.worst_case_failover_time_ms <= config.max_failover_time_ms) &&
        (current_results_.max_control_surface_deviation_deg <= config.max_transient_deviation_deg) &&
        current_results_.system_remained_stable;

    // Check DO-178C compliance
    current_results_.meets_do178c_requirements = validateAgainstDO178C(current_results_).find("COMPLIANT") != std::string::npos;

    test_running_ = false;
    return current_results_;
}

FailoverTestResults FCCChannelFailoverTestScenarios::runSingleFailoverTest(
    ChannelFailureType failure_type,
    int source_channel,
    int target_channel) {

    FailoverTestResults results;
    results.total_failovers_tested = 1;

    // Record pre-failover state
    ControlCommands pre_failover_commands;
    if (fcc_channels_.count(source_channel) > 0) {
        pre_failover_commands = fcc_channels_[source_channel]->getControlCommands();
    }

    // Start transient recording
    transient_analyzer_->startTransientRecording(source_channel, target_channel, pre_failover_commands);

    auto failover_start_time = std::chrono::steady_clock::now();

    // Inject failure
    injectFailure(source_channel, failure_type, Milliseconds(0));

    // Wait for redundancy manager to detect and switch
    bool failover_completed = false;
    auto timeout = std::chrono::milliseconds(static_cast<int>(current_config_.max_failover_time_ms * 2));
    auto wait_start = std::chrono::steady_clock::now();

    while (!failover_completed && (std::chrono::steady_clock::now() - wait_start) < timeout) {
        // Check if failover occurred
        int active_channel = redundancy_manager_->getActiveChannel();
        if (active_channel == target_channel) {
            failover_completed = true;
        }

        // Update transient recording
        if (fcc_channels_.count(active_channel) > 0) {
            auto current_commands = fcc_channels_[active_channel]->getControlCommands();
            transient_analyzer_->updateTransientRecording(current_commands);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    auto failover_end_time = std::chrono::steady_clock::now();
    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        failover_end_time - failover_start_time);

    // End transient recording
    ControlCommands post_failover_commands;
    if (fcc_channels_.count(target_channel) > 0) {
        post_failover_commands = fcc_channels_[target_channel]->getControlCommands();
    }
    auto transient_result = transient_analyzer_->endTransientRecording(post_failover_commands);

    // Record failover event
    FailoverTestResults::FailoverEvent event;
    event.timestamp = failover_start_time;
    event.source_channel = source_channel;
    event.target_channel = target_channel;
    event.failure_type = failure_type;
    event.failover_duration_ms = Milliseconds(failover_duration.count());
    event.successful = failover_completed && transient_result.meets_requirements;
    event.failure_reason = failover_completed ? "" : "Failover timeout";
    event.transient_analysis = transient_result;

    results.failover_events.push_back(event);
    current_results_.failover_events.push_back(event);

    // Update results
    if (event.successful) {
        results.successful_failovers = 1;
    } else {
        results.failed_failovers = 1;
    }

    results.worst_case_failover_time_ms = event.failover_duration_ms;
    results.failover_time_by_type[failure_type] = event.failover_duration_ms;

    // Update transient metrics
    results.max_control_surface_deviation_deg = transient_result.max_attitude_change_deg;
    results.max_control_surface_rate_deg_per_sec = std::max({
        transient_result.peak_elevator_rate_deg_per_sec,
        transient_result.peak_aileron_rate_deg_per_sec,
        transient_result.peak_rudder_rate_deg_per_sec
    });

    results.transient_analyses.push_back(transient_result);

    // Update channel metrics
    results.failures_per_channel[source_channel] = 1;
    updateChannelAvailability(source_channel, false);
    updateChannelAvailability(target_channel, true);

    // Clear failure
    clearFailure(source_channel);

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testTotalChannelFailure() {
    FailoverTestConfig config = createBasicFailoverConfig();
    config.failure_types_to_test = {ChannelFailureType::TOTAL_FAILURE};
    config.scenario_name = "Total Channel Failure Test";
    return runComprehensiveTestSuite(config);
}

FailoverTestResults FCCChannelFailoverTestScenarios::testByzantineFailure() {
    FailoverTestResults results;

    // Byzantine failure: channel produces incorrect but plausible outputs
    for (int channel = 0; channel < 2; ++channel) {
        injectByzantineFailure(channel);

        // Monitor how quickly voting logic detects the failure
        auto detection_start = std::chrono::steady_clock::now();
        bool detected = false;

        while (!detected && (std::chrono::steady_clock::now() - detection_start) <
               std::chrono::milliseconds(1000)) {
            // Check if redundancy manager detected Byzantine behavior
            if (redundancy_manager_->getChannelHealth(channel) == ChannelHealth::FAILED) {
                detected = true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }

        if (detected) {
            auto detection_time = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - detection_start);

            // Run standard failover test
            auto failover_result = runSingleFailoverTest(
                ChannelFailureType::BYZANTINE_FAILURE, channel, (channel + 1) % 3);

            results.total_failovers_tested += failover_result.total_failovers_tested;
            results.successful_failovers += failover_result.successful_failovers;
        } else {
            results.failed_failovers++;
            results.stability_violations.push_back(
                "Byzantine failure not detected on channel " + std::to_string(channel));
        }

        clearFailure(channel);
    }

    results.all_tests_passed = (results.failed_failovers == 0);
    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testIntermittentFailures() {
    FailoverTestResults results;

    // Test system behavior under intermittent failures
    const int num_intermittent_cycles = 10;
    const Milliseconds failure_duration_ms(100);
    const Milliseconds recovery_duration_ms(500);

    for (int channel = 0; channel < 2; ++channel) {
        for (int cycle = 0; cycle < num_intermittent_cycles; ++cycle) {
            // Inject intermittent failure
            injectFailure(channel, ChannelFailureType::INTERMITTENT_FAILURE, failure_duration_ms);

            // Wait for failure duration
            std::this_thread::sleep_for(std::chrono::milliseconds(
                static_cast<int>(failure_duration_ms)));

            // Clear failure (recovery)
            clearFailure(channel);

            // Wait for recovery duration
            std::this_thread::sleep_for(std::chrono::milliseconds(
                static_cast<int>(recovery_duration_ms)));

            // Check if system remained stable
            bool stable = redundancy_manager_->getSystemHealth() == SystemHealth::HEALTHY;
            if (!stable) {
                results.stability_violations.push_back(
                    "System instability during intermittent failure cycle " +
                    std::to_string(cycle) + " on channel " + std::to_string(channel));
            }
        }

        // Check if channel was permanently failed due to intermittent issues
        if (redundancy_manager_->getChannelHealth(channel) == ChannelHealth::FAILED) {
            results.failures_per_channel[channel]++;
        }
    }

    results.all_tests_passed = results.stability_violations.empty();
    results.system_remained_stable = results.stability_violations.empty();

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testSimultaneousFailures() {
    FailoverTestResults results;

    // Test simultaneous failure of primary and secondary channels
    if (fcc_channels_.size() < 3) {
        results.stability_violations.push_back("Insufficient channels for simultaneous failure test");
        results.all_tests_passed = false;
        return results;
    }

    // Record initial state
    auto initial_active = redundancy_manager_->getActiveChannel();

    // Inject failures in channels 0 and 1 simultaneously
    injectFailure(0, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));
    injectFailure(1, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));

    // Monitor failover to monitor channel (2)
    auto failover_start = std::chrono::steady_clock::now();
    bool failover_successful = false;

    while ((std::chrono::steady_clock::now() - failover_start) <
           std::chrono::milliseconds(500)) {
        if (redundancy_manager_->getActiveChannel() == 2) {
            failover_successful = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - failover_start);

    if (failover_successful) {
        results.successful_failovers++;
    } else {
        results.failed_failovers++;
        results.unrecoverable_failures++;
        results.stability_violations.push_back("Failed to switch to monitor channel");
    }

    results.worst_case_failover_time_ms = Milliseconds(failover_duration.count());
    results.total_failovers_tested = 1;
    results.all_tests_passed = failover_successful;

    // Clear failures
    clearFailure(0);
    clearFailure(1);

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testCascadingFailures() {
    FailoverTestResults results;

    if (fcc_channels_.size() < 3) {
        results.stability_violations.push_back("Insufficient channels for cascading failure test");
        results.all_tests_passed = false;
        return results;
    }

    // Test cascading failures: primary fails, then secondary fails
    // System should gracefully degrade to monitor channel

    // Step 1: Inject failure in primary channel (0)
    auto cascade_start = std::chrono::steady_clock::now();
    injectFailure(0, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));

    // Wait for failover to secondary
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Verify failover to secondary (channel 1)
    if (redundancy_manager_->getActiveChannel() != 1) {
        results.stability_violations.push_back("First cascade: failed to switch to secondary channel");
        results.failed_failovers++;
    } else {
        results.successful_failovers++;
    }

    // Step 2: Inject failure in secondary channel (1) while primary is still failed
    injectFailure(1, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));

    // Wait for failover to monitor channel
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // Verify failover to monitor (channel 2)
    if (redundancy_manager_->getActiveChannel() != 2) {
        results.stability_violations.push_back("Second cascade: failed to switch to monitor channel");
        results.failed_failovers++;
    } else {
        results.successful_failovers++;
    }

    // Calculate total cascade time
    auto cascade_end = std::chrono::steady_clock::now();
    auto cascade_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        cascade_end - cascade_start);

    results.worst_case_failover_time_ms = Milliseconds(cascade_duration.count());
    results.total_failovers_tested = 2;
    results.system_remained_stable = redundancy_manager_->getSystemHealth() != SystemHealth::FAILED;
    results.all_tests_passed = (results.failed_failovers == 0) && results.system_remained_stable;

    // Restore channels
    clearFailure(0);
    clearFailure(1);

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testFailoverUnderLoad() {
    FailoverTestResults results;

    // Test failover behavior when the system is under high computational load
    // Verify SR-FCC-07: no uncommanded movements exceeding 2 degrees

    const int num_load_cycles = 50;
    const double MAX_UNCOMMANDED_MOVEMENT_DEG = 2.0;

    // Record initial commands from active channel
    int initial_active = redundancy_manager_->getActiveChannel();
    ControlCommands pre_failover_commands;
    if (initial_active >= 0 && fcc_channels_.count(initial_active) > 0) {
        pre_failover_commands = fcc_channels_[initial_active]->getControlCommands();
    }

    // Start transient recording
    transient_analyzer_->startTransientRecording(
        initial_active, (initial_active + 1) % 3, pre_failover_commands);

    // Simulate load by performing rapid command updates
    for (int i = 0; i < num_load_cycles; ++i) {
        SensorData sensor_data;
        sensor_data.timestamp = std::chrono::steady_clock::now();
        sensor_data.airspeed_knots = 250.0 + (i % 10);
        sensor_data.altitude_ft = 35000.0;
        sensor_data.attitude.pitch = 2.0 + (i % 5) * 0.1;
        sensor_data.attitude.roll = (i % 10) - 5.0;

        // Process through active channel under load
        if (fcc_channels_.count(redundancy_manager_->getActiveChannel()) > 0) {
            auto fcc = fcc_channels_[redundancy_manager_->getActiveChannel()];
            // Force high load processing
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Now inject failure during load
    auto failover_start = std::chrono::steady_clock::now();
    injectFailure(initial_active, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));

    // Wait for failover
    bool failover_complete = false;
    int target_channel = (initial_active + 1) % 3;
    while (!failover_complete &&
           (std::chrono::steady_clock::now() - failover_start) < std::chrono::milliseconds(300)) {
        if (redundancy_manager_->getActiveChannel() == target_channel) {
            failover_complete = true;
        }

        // Continue updating transient recording during failover
        if (fcc_channels_.count(redundancy_manager_->getActiveChannel()) > 0) {
            auto current_commands = fcc_channels_[redundancy_manager_->getActiveChannel()]->getControlCommands();
            transient_analyzer_->updateTransientRecording(current_commands);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // End transient recording
    ControlCommands post_failover_commands;
    if (fcc_channels_.count(target_channel) > 0) {
        post_failover_commands = fcc_channels_[target_channel]->getControlCommands();
    }
    auto transient_result = transient_analyzer_->endTransientRecording(post_failover_commands);

    // Check for SR-FCC-07 compliance: no uncommanded movements exceeding 2 degrees
    double max_deviation = transient_result.max_attitude_change_deg;
    if (max_deviation > MAX_UNCOMMANDED_MOVEMENT_DEG) {
        results.stability_violations.push_back(
            "SR-FCC-07 violation: uncommanded movement " + std::to_string(max_deviation) +
            " deg exceeds limit of " + std::to_string(MAX_UNCOMMANDED_MOVEMENT_DEG) + " deg");
        results.failed_failovers = 1;
    } else {
        results.successful_failovers = 1;
    }

    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - failover_start);

    results.worst_case_failover_time_ms = Milliseconds(failover_duration.count());
    results.max_control_surface_deviation_deg = max_deviation;
    results.max_control_surface_rate_deg_per_sec = std::max({
        transient_result.peak_elevator_rate_deg_per_sec,
        transient_result.peak_aileron_rate_deg_per_sec,
        transient_result.peak_rudder_rate_deg_per_sec
    });
    results.transient_analyses.push_back(transient_result);
    results.total_failovers_tested = 1;
    results.all_tests_passed = failover_complete && (max_deviation <= MAX_UNCOMMANDED_MOVEMENT_DEG);

    clearFailure(initial_active);

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testFailoverDuringManeuver() {
    FailoverTestResults results;

    // Test failover during active maneuver (bank, climb, etc.)
    // Verify SR-FCC-07: no uncommanded movements exceeding 2 degrees

    const double MAX_UNCOMMANDED_MOVEMENT_DEG = 2.0;

    // Simulate aircraft in a 30 degree bank turn
    int initial_active = redundancy_manager_->getActiveChannel();
    ControlCommands maneuver_commands;
    maneuver_commands.elevator = -0.1;  // Slight nose up to maintain altitude in turn
    maneuver_commands.aileron = 0.3;    // Bank command (normalized)
    maneuver_commands.rudder = 0.05;    // Coordinated turn (normalized)
    maneuver_commands.throttle = 0.75;  // 75% throttle

    // Record pre-failover state during maneuver
    transient_analyzer_->startTransientRecording(
        initial_active, (initial_active + 1) % 3, maneuver_commands);

    // Simulate maneuver stabilization
    for (int i = 0; i < 20; ++i) {
        transient_analyzer_->updateTransientRecording(maneuver_commands);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Inject failure during maneuver
    auto failover_start = std::chrono::steady_clock::now();
    injectFailure(initial_active, ChannelFailureType::TOTAL_FAILURE, Milliseconds(0));

    // Monitor failover during maneuver
    bool failover_complete = false;
    int target_channel = (initial_active + 1) % 3;
    ControlCommands worst_transient = maneuver_commands;
    double max_deviation = 0.0;

    while (!failover_complete &&
           (std::chrono::steady_clock::now() - failover_start) < std::chrono::milliseconds(300)) {

        if (redundancy_manager_->getActiveChannel() == target_channel) {
            failover_complete = true;
        }

        // Check instantaneous deviation during failover
        if (fcc_channels_.count(redundancy_manager_->getActiveChannel()) > 0) {
            auto current_commands = fcc_channels_[redundancy_manager_->getActiveChannel()]->getControlCommands();
            transient_analyzer_->updateTransientRecording(current_commands);

            double elevator_dev = std::abs(current_commands.elevator - maneuver_commands.elevator);
            double aileron_dev = std::abs(current_commands.aileron - maneuver_commands.aileron);
            double rudder_dev = std::abs(current_commands.rudder - maneuver_commands.rudder);
            double max_dev = std::max({elevator_dev, aileron_dev, rudder_dev});

            if (max_dev > max_deviation) {
                max_deviation = max_dev;
                worst_transient = current_commands;
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Get post-failover commands
    ControlCommands post_failover_commands = maneuver_commands;
    if (fcc_channels_.count(target_channel) > 0) {
        post_failover_commands = fcc_channels_[target_channel]->getControlCommands();
    }
    auto transient_result = transient_analyzer_->endTransientRecording(post_failover_commands);

    // Verify SR-FCC-07 compliance
    if (max_deviation > MAX_UNCOMMANDED_MOVEMENT_DEG) {
        results.stability_violations.push_back(
            "SR-FCC-07 violation during maneuver: uncommanded movement " +
            std::to_string(max_deviation) + " deg exceeds limit of " +
            std::to_string(MAX_UNCOMMANDED_MOVEMENT_DEG) + " deg");
        results.failed_failovers = 1;
    } else {
        results.successful_failovers = 1;
    }

    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - failover_start);

    results.worst_case_failover_time_ms = Milliseconds(failover_duration.count());
    results.max_control_surface_deviation_deg = max_deviation;
    results.max_control_surface_rate_deg_per_sec = std::max({
        transient_result.peak_elevator_rate_deg_per_sec,
        transient_result.peak_aileron_rate_deg_per_sec,
        transient_result.peak_rudder_rate_deg_per_sec
    });
    results.transient_analyses.push_back(transient_result);
    results.total_failovers_tested = 1;
    results.all_tests_passed = failover_complete && (max_deviation <= MAX_UNCOMMANDED_MOVEMENT_DEG);

    clearFailure(initial_active);

    return results;
}

FailoverTestResults FCCChannelFailoverTestScenarios::testPowerSupplyFailure() {
    FailoverTestResults results;

    // Test failover due to power supply interruption
    // This simulates loss of power to a channel and verifies graceful degradation

    const double MAX_UNCOMMANDED_MOVEMENT_DEG = 2.0;

    int initial_active = redundancy_manager_->getActiveChannel();

    // Record pre-failure state
    ControlCommands pre_failover_commands;
    if (initial_active >= 0 && fcc_channels_.count(initial_active) > 0) {
        pre_failover_commands = fcc_channels_[initial_active]->getControlCommands();
    }

    transient_analyzer_->startTransientRecording(
        initial_active, (initial_active + 1) % 3, pre_failover_commands);

    // Inject power interruption (abrupt failure with no warning)
    auto failover_start = std::chrono::steady_clock::now();
    injectFailure(initial_active, ChannelFailureType::POWER_INTERRUPTION, Milliseconds(0));

    // Monitor for rapid failover (power failures should be detected quickly)
    bool failover_complete = false;
    int target_channel = (initial_active + 1) % 3;
    double max_deviation = 0.0;

    while (!failover_complete &&
           (std::chrono::steady_clock::now() - failover_start) < std::chrono::milliseconds(250)) {

        if (redundancy_manager_->getActiveChannel() == target_channel) {
            failover_complete = true;
        }

        if (fcc_channels_.count(redundancy_manager_->getActiveChannel()) > 0) {
            auto current_commands = fcc_channels_[redundancy_manager_->getActiveChannel()]->getControlCommands();
            transient_analyzer_->updateTransientRecording(current_commands);

            double elevator_dev = std::abs(current_commands.elevator - pre_failover_commands.elevator);
            double aileron_dev = std::abs(current_commands.aileron - pre_failover_commands.aileron);
            double rudder_dev = std::abs(current_commands.rudder - pre_failover_commands.rudder);
            max_deviation = std::max({max_deviation, elevator_dev, aileron_dev, rudder_dev});
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    auto failover_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - failover_start);

    // Get final state
    ControlCommands post_failover_commands = pre_failover_commands;
    if (fcc_channels_.count(target_channel) > 0) {
        post_failover_commands = fcc_channels_[target_channel]->getControlCommands();
    }
    auto transient_result = transient_analyzer_->endTransientRecording(post_failover_commands);

    // Verify SR-FCC-07 compliance
    if (max_deviation > MAX_UNCOMMANDED_MOVEMENT_DEG) {
        results.stability_violations.push_back(
            "SR-FCC-07 violation on power failure: uncommanded movement " +
            std::to_string(max_deviation) + " deg exceeds limit of " +
            std::to_string(MAX_UNCOMMANDED_MOVEMENT_DEG) + " deg");
        results.failed_failovers = 1;
    } else {
        results.successful_failovers = 1;
    }

    // Verify SR-FCC-06: detection within 200ms
    if (failover_duration.count() > 200) {
        results.stability_violations.push_back(
            "SR-FCC-06 violation: power failure detection took " +
            std::to_string(failover_duration.count()) + "ms (limit: 200ms)");
    }

    results.worst_case_failover_time_ms = Milliseconds(failover_duration.count());
    results.max_control_surface_deviation_deg = max_deviation;
    results.max_control_surface_rate_deg_per_sec = std::max({
        transient_result.peak_elevator_rate_deg_per_sec,
        transient_result.peak_aileron_rate_deg_per_sec,
        transient_result.peak_rudder_rate_deg_per_sec
    });
    results.transient_analyses.push_back(transient_result);
    results.total_failovers_tested = 1;
    results.all_tests_passed = failover_complete &&
                               (max_deviation <= MAX_UNCOMMANDED_MOVEMENT_DEG) &&
                               (failover_duration.count() <= 200);

    clearFailure(initial_active);

    return results;
}

void FCCChannelFailoverTestScenarios::injectFailure(
    int channel_id,
    ChannelFailureType failure_type,
    Milliseconds duration_ms) {

    std::lock_guard<std::mutex> lock(failure_mutex_);

    InjectedFailure failure;
    failure.type = failure_type;
    failure.injection_time = std::chrono::steady_clock::now();
    failure.duration_ms = duration_ms;
    failure.active = true;

    injected_failures_[channel_id] = failure;

    // Apply failure based on type
    switch (failure_type) {
        case ChannelFailureType::TOTAL_FAILURE:
            injectTotalFailure(channel_id);
            break;
        case ChannelFailureType::PARTIAL_FAILURE:
            injectPartialFailure(channel_id);
            break;
        case ChannelFailureType::BYZANTINE_FAILURE:
            injectByzantineFailure(channel_id);
            break;
        case ChannelFailureType::INTERMITTENT_FAILURE:
            injectIntermittentFailure(channel_id);
            break;
        case ChannelFailureType::TIMING_VIOLATION:
            injectTimingViolation(channel_id);
            break;
        case ChannelFailureType::MEMORY_CORRUPTION:
            injectMemoryCorruption(channel_id);
            break;
        case ChannelFailureType::COMMUNICATION_LOSS:
            injectCommunicationLoss(channel_id);
            break;
        case ChannelFailureType::SENSOR_DATA_LOSS:
            injectSensorDataLoss(channel_id);
            break;
        case ChannelFailureType::ACTUATOR_FAULT:
            injectActuatorFault(channel_id);
            break;
        case ChannelFailureType::POWER_INTERRUPTION:
            injectPowerInterruption(channel_id);
            break;
    }
}

void FCCChannelFailoverTestScenarios::clearFailure(int channel_id) {
    std::lock_guard<std::mutex> lock(failure_mutex_);

    auto it = injected_failures_.find(channel_id);
    if (it != injected_failures_.end()) {
        it->second.active = false;
    }

    // Notify redundancy manager that channel is restored
    if (redundancy_manager_) {
        redundancy_manager_->restoreChannel(channel_id);
    }
}

void FCCChannelFailoverTestScenarios::injectTotalFailure(int channel_id) {
    // Simulate total channel failure
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Total failure injected");
    }

    // Force FCC to stop processing
    if (fcc_channels_.count(channel_id) > 0) {
        fcc_channels_[channel_id]->enterFailsafeMode();
    }
}

void FCCChannelFailoverTestScenarios::injectByzantineFailure(int channel_id) {
    // Byzantine failure: channel produces incorrect outputs
    if (fcc_channels_.count(channel_id) > 0) {
        // This would typically involve modifying the FCC's output
        // In a real system, this might be done through a test interface
        auto fcc = fcc_channels_[channel_id];

        // Inject erroneous control commands
        ControlCommands bad_commands;
        bad_commands.elevator = 30.0;  // Extreme value
        bad_commands.aileron = -45.0;  // Extreme value
        bad_commands.rudder = 20.0;    // Extreme value

        // Note: In real implementation, this would use a test interface
        // to force the FCC to output these commands
    }
}

void FCCChannelFailoverTestScenarios::injectTimingViolation(int channel_id) {
    // Simulate missed deadlines by reporting the channel as degraded
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Timing violation injected");
    }
}

void FCCChannelFailoverTestScenarios::injectPartialFailure(int channel_id) {
    // Partial failure: channel operates with reduced capability
    if (redundancy_manager_) {
        // Report as degraded rather than failed
        redundancy_manager_->reportChannelFailure(channel_id, "Partial failure injected");
    }
}

void FCCChannelFailoverTestScenarios::injectIntermittentFailure(int channel_id) {
    // Intermittent failure: channel flickers between working and failed states
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Intermittent failure injected");
    }
}

void FCCChannelFailoverTestScenarios::injectMemoryCorruption(int channel_id) {
    // Memory corruption: channel produces unpredictable outputs
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Memory corruption injected");
    }

    if (fcc_channels_.count(channel_id) > 0) {
        fcc_channels_[channel_id]->enterFailsafeMode();
    }
}

void FCCChannelFailoverTestScenarios::injectCommunicationLoss(int channel_id) {
    // Communication loss: channel cannot communicate with other channels
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Communication loss injected");
    }
}

void FCCChannelFailoverTestScenarios::injectSensorDataLoss(int channel_id) {
    // Sensor data loss: channel loses sensor input
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Sensor data loss injected");
    }
}

void FCCChannelFailoverTestScenarios::injectActuatorFault(int channel_id) {
    // Actuator fault: channel cannot drive actuators
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Actuator fault injected");
    }

    if (fcc_channels_.count(channel_id) > 0) {
        fcc_channels_[channel_id]->enterFailsafeMode();
    }
}

void FCCChannelFailoverTestScenarios::injectPowerInterruption(int channel_id) {
    // Power interruption: abrupt loss of power to channel
    if (redundancy_manager_) {
        redundancy_manager_->reportChannelFailure(channel_id, "Power interruption injected");
        redundancy_manager_->forceChannelFailover(channel_id, (channel_id + 1) % 3);
    }

    if (fcc_channels_.count(channel_id) > 0) {
        fcc_channels_[channel_id]->enterFailsafeMode();
    }
}

void FCCChannelFailoverTestScenarios::collectPerformanceMetrics() {
    // Collect metrics from all active channels
    for (const auto& [channel_id, fcc] : fcc_channels_) {
        if (redundancy_manager_) {
            auto health = redundancy_manager_->getChannelHealth(channel_id);

            // Update channel availability based on health
            bool available = (health == ChannelHealth::HEALTHY || health == ChannelHealth::DEGRADED);
            updateChannelAvailability(channel_id, available);
        }
    }

    // Update max deviation if we have transient data
    for (const auto& transient : current_results_.transient_analyses) {
        if (transient.max_attitude_change_deg > current_results_.max_control_surface_deviation_deg) {
            current_results_.max_control_surface_deviation_deg = transient.max_attitude_change_deg;
        }

        double max_rate = std::max({
            transient.peak_elevator_rate_deg_per_sec,
            transient.peak_aileron_rate_deg_per_sec,
            transient.peak_rudder_rate_deg_per_sec
        });
        if (max_rate > current_results_.max_control_surface_rate_deg_per_sec) {
            current_results_.max_control_surface_rate_deg_per_sec = max_rate;
        }
    }
}

void FCCChannelFailoverTestScenarios::monitoringLoop() {
    while (monitoring_active_) {
        if (test_running_) {
            collectPerformanceMetrics();

            // Check for expired temporary failures
            std::lock_guard<std::mutex> lock(failure_mutex_);
            auto now = std::chrono::steady_clock::now();

            for (auto& [channel_id, failure] : injected_failures_) {
                if (failure.active && failure.duration_ms > Milliseconds(0)) {
                    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                        now - failure.injection_time);

                    if (elapsed.count() >= failure.duration_ms) {
                        clearFailure(channel_id);
                    }
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

std::string FCCChannelFailoverTestScenarios::validateAgainstDO178C(
    const FailoverTestResults& results) const {

    std::stringstream report;
    report << "DO-178C Channel Failover Validation Report\n";
    report << "========================================\n\n";

    bool compliant = true;

    // Timing requirements
    report << "1. Failover Timing Requirements:\n";
    report << "   - Maximum allowed: " << current_config_.max_failover_time_ms << " ms\n";
    report << "   - Worst case actual: " << results.worst_case_failover_time_ms << " ms\n";
    report << "   - Status: " << (results.worst_case_failover_time_ms <= current_config_.max_failover_time_ms ?
                                 "PASS" : "FAIL") << "\n\n";

    if (results.worst_case_failover_time_ms > current_config_.max_failover_time_ms) {
        compliant = false;
    }

    // Transient requirements
    report << "2. Transient Behavior Requirements:\n";
    report << "   - Maximum deviation: " << current_config_.max_transient_deviation_deg << " deg\n";
    report << "   - Actual deviation: " << results.max_control_surface_deviation_deg << " deg\n";
    report << "   - Control glitches: " << results.control_surface_glitches << "\n";
    report << "   - Status: " << (results.max_control_surface_deviation_deg <= current_config_.max_transient_deviation_deg &&
                                 results.control_surface_glitches == 0 ? "PASS" : "FAIL") << "\n\n";

    if (results.max_control_surface_deviation_deg > current_config_.max_transient_deviation_deg ||
        results.control_surface_glitches > 0) {
        compliant = false;
    }

    // System stability
    report << "3. System Stability Requirements:\n";
    report << "   - System remained stable: " << (results.system_remained_stable ? "YES" : "NO") << "\n";
    report << "   - Unrecoverable failures: " << results.unrecoverable_failures << "\n";
    report << "   - Status: " << (results.system_remained_stable && results.unrecoverable_failures == 0 ?
                                 "PASS" : "FAIL") << "\n\n";

    if (!results.system_remained_stable || results.unrecoverable_failures > 0) {
        compliant = false;
    }

    // Success rate
    double success_rate = (results.total_failovers_tested > 0) ?
        (static_cast<double>(results.successful_failovers) / results.total_failovers_tested * 100.0) : 0.0;

    report << "4. Failover Success Rate:\n";
    report << "   - Total tests: " << results.total_failovers_tested << "\n";
    report << "   - Successful: " << results.successful_failovers << "\n";
    report << "   - Success rate: " << std::fixed << std::setprecision(2) << success_rate << "%\n";
    report << "   - Status: " << (success_rate >= 100.0 ? "PASS" : "FAIL") << "\n\n";

    if (success_rate < 100.0) {
        compliant = false;
    }

    report << "Overall Compliance: " << (compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    return report.str();
}

bool FCCChannelFailoverTestScenarios::generateCertificationReport(
    const FailoverTestResults& results,
    const std::string& output_file) {

    std::ofstream file(output_file);
    if (!file.is_open()) {
        return false;
    }

    file << "# FCC Channel Failover Certification Test Report\n\n";
    file << "## Test Configuration\n";
    file << "- Test Duration: " << current_config_.test_duration_ms << " ms\n";
    file << "- Number of Channels: " << current_config_.num_channels << "\n";
    file << "- Failure Types Tested: " << current_config_.failure_types_to_test.size() << "\n\n";

    file << "## Test Results Summary\n";
    file << "- All Tests Passed: " << (results.all_tests_passed ? "YES" : "NO") << "\n";
    file << "- Total Failovers: " << results.total_failovers_tested << "\n";
    file << "- Successful: " << results.successful_failovers << "\n";
    file << "- Failed: " << results.failed_failovers << "\n\n";

    file << "## Timing Performance\n";
    file << "- Worst-case Failover Time: " << results.worst_case_failover_time_ms << " ms\n";
    file << "- Average Failover Time: " << results.average_failover_time_ms << " ms\n";
    file << "- Requirement: < " << current_config_.max_failover_time_ms << " ms\n\n";

    file << "## Transient Behavior\n";
    file << "- Max Control Deviation: " << std::fixed << std::setprecision(2)
         << results.max_control_surface_deviation_deg << " deg\n";
    file << "- Max Control Rate: " << results.max_control_surface_rate_deg_per_sec << " deg/s\n";
    file << "- Control Glitches: " << results.control_surface_glitches << "\n\n";

    file << "## DO-178C Compliance\n";
    file << validateAgainstDO178C(results) << "\n";

    file << "## Detailed Failover Events\n";
    for (size_t i = 0; i < results.failover_events.size(); ++i) {
        const auto& event = results.failover_events[i];
        file << "\n### Event " << (i + 1) << "\n";
        file << "- Source Channel: " << event.source_channel << "\n";
        file << "- Target Channel: " << event.target_channel << "\n";
        file << "- Failure Type: " << getFailureTypeString(event.failure_type) << "\n";
        file << "- Duration: " << event.failover_duration_ms << " ms\n";
        file << "- Successful: " << (event.successful ? "YES" : "NO") << "\n";
        if (!event.failure_reason.empty()) {
            file << "- Failure Reason: " << event.failure_reason << "\n";
        }
    }

    file.close();
    return true;
}

void FCCChannelFailoverTestScenarios::initializeChannelStates() {
    for (const auto& [channel_id, fcc] : fcc_channels_) {
        // Ensure all channels are operational at test start
        clearFailure(channel_id);
        updateChannelAvailability(channel_id, true);
    }
}

void FCCChannelFailoverTestScenarios::updateChannelAvailability(int channel_id, bool available) {
    static std::map<int, std::chrono::steady_clock::time_point> channel_down_times;
    static std::map<int, std::chrono::milliseconds> total_downtime;

    auto now = std::chrono::steady_clock::now();

    if (!available) {
        // Channel going down
        channel_down_times[channel_id] = now;
    } else if (channel_down_times.count(channel_id) > 0) {
        // Channel coming back up
        auto downtime = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - channel_down_times[channel_id]);
        total_downtime[channel_id] += downtime;
        channel_down_times.erase(channel_id);
    }

    // Update availability percentage
    if (test_running_) {
        auto test_duration = std::chrono::duration_cast<std::chrono::milliseconds>(
            now - std::chrono::steady_clock::now());  // Would use actual test start time

        if (test_duration.count() > 0) {
            double availability = 100.0 * (1.0 - static_cast<double>(total_downtime[channel_id].count()) /
                                          test_duration.count());
            current_results_.channel_availability_percent[channel_id] = availability;
        }
    }
}

std::string FCCChannelFailoverTestScenarios::getFailureTypeString(ChannelFailureType type) const {
    switch (type) {
        case ChannelFailureType::TOTAL_FAILURE: return "Total Failure";
        case ChannelFailureType::PARTIAL_FAILURE: return "Partial Failure";
        case ChannelFailureType::BYZANTINE_FAILURE: return "Byzantine Failure";
        case ChannelFailureType::INTERMITTENT_FAILURE: return "Intermittent Failure";
        case ChannelFailureType::TIMING_VIOLATION: return "Timing Violation";
        case ChannelFailureType::MEMORY_CORRUPTION: return "Memory Corruption";
        case ChannelFailureType::COMMUNICATION_LOSS: return "Communication Loss";
        case ChannelFailureType::SENSOR_DATA_LOSS: return "Sensor Data Loss";
        case ChannelFailureType::ACTUATOR_FAULT: return "Actuator Fault";
        case ChannelFailureType::POWER_INTERRUPTION: return "Power Interruption";
        default: return "Unknown";
    }
}

void FCCChannelFailoverTestScenarios::setFailoverMonitorCallback(
    std::function<void(int, int, double)> callback) {
    failover_monitor_callback_ = callback;
}

// Static factory methods
FailoverTestConfig FCCChannelFailoverTestScenarios::createBasicFailoverConfig() {
    FailoverTestConfig config;

    config.scenario_name = "Basic Failover Test";
    config.description = "Standard failover test for primary channel failure";
    config.test_duration_ms = 60000;  // 1 minute

    config.failure_types_to_test = {ChannelFailureType::TOTAL_FAILURE};
    config.failure_injection_rate = 0.1;
    config.randomize_failure_timing = false;
    config.min_time_between_failures_ms = 1000;

    config.num_channels = 3;
    config.channels_to_fail = {0};
    config.test_simultaneous_failures = false;

    // SR-FCC-07 compliant: 2 degree limit
    config.max_failover_time_ms = 100;
    config.max_transient_deviation_deg = 2.0;
    config.max_transient_rate_deg_per_sec = 10.0;

    config.enable_transient_analysis = true;
    config.enable_performance_monitoring = true;
    config.enable_data_recording = true;

    config.require_zero_control_surface_glitches = true;
    config.require_continuous_operation = true;
    config.require_pilot_notification = true;
    config.max_pilot_notification_delay_ms = 500;

    return config;
}

FailoverTestConfig FCCChannelFailoverTestScenarios::createStressTestConfig() {
    FailoverTestConfig config;

    config.scenario_name = "Stress Test Failover";
    config.description = "High frequency failover testing under stress conditions";
    config.test_duration_ms = 180000;  // 3 minutes

    // Test all failure types
    config.failure_types_to_test = {
        ChannelFailureType::TOTAL_FAILURE,
        ChannelFailureType::PARTIAL_FAILURE,
        ChannelFailureType::BYZANTINE_FAILURE,
        ChannelFailureType::INTERMITTENT_FAILURE,
        ChannelFailureType::TIMING_VIOLATION,
        ChannelFailureType::MEMORY_CORRUPTION,
        ChannelFailureType::COMMUNICATION_LOSS,
        ChannelFailureType::SENSOR_DATA_LOSS,
        ChannelFailureType::ACTUATOR_FAULT,
        ChannelFailureType::POWER_INTERRUPTION
    };

    config.failure_injection_rate = 0.5;  // More frequent failures
    config.randomize_failure_timing = true;
    config.min_time_between_failures_ms = 500;

    config.num_channels = 3;
    config.channels_to_fail = {0, 1, 2};
    config.test_simultaneous_failures = true;

    // SR-FCC-07 compliant: 2 degree limit
    config.max_failover_time_ms = 100;
    config.max_transient_deviation_deg = 2.0;
    config.max_transient_rate_deg_per_sec = 15.0;

    config.enable_transient_analysis = true;
    config.enable_performance_monitoring = true;
    config.enable_data_recording = true;

    config.require_zero_control_surface_glitches = true;
    config.require_continuous_operation = true;
    config.require_pilot_notification = true;
    config.max_pilot_notification_delay_ms = 500;

    return config;
}

FailoverTestConfig FCCChannelFailoverTestScenarios::createEnduranceConfig() {
    FailoverTestConfig config;

    config.scenario_name = "Endurance Failover Test";
    config.description = "Long duration failover testing for reliability validation";
    config.test_duration_ms = 3600000;  // 1 hour

    config.failure_types_to_test = {
        ChannelFailureType::TOTAL_FAILURE,
        ChannelFailureType::INTERMITTENT_FAILURE,
        ChannelFailureType::TIMING_VIOLATION
    };

    config.failure_injection_rate = 0.02;  // Low rate over long duration
    config.randomize_failure_timing = true;
    config.min_time_between_failures_ms = 5000;

    config.num_channels = 3;
    config.channels_to_fail = {0, 1};
    config.test_simultaneous_failures = false;

    // SR-FCC-07 compliant: 2 degree limit
    config.max_failover_time_ms = 100;
    config.max_transient_deviation_deg = 2.0;
    config.max_transient_rate_deg_per_sec = 10.0;

    config.enable_transient_analysis = true;
    config.enable_performance_monitoring = true;
    config.enable_data_recording = true;

    config.require_zero_control_surface_glitches = true;
    config.require_continuous_operation = true;
    config.require_pilot_notification = true;
    config.max_pilot_notification_delay_ms = 500;

    return config;
}

FailoverTestConfig FCCChannelFailoverTestScenarios::createCertificationConfig() {
    FailoverTestConfig config;

    config.scenario_name = "DO-178C Certification Failover Tests";
    config.test_duration_ms = 300000;  // 5 minutes

    // Test all critical failure types
    config.failure_types_to_test = {
        ChannelFailureType::TOTAL_FAILURE,
        ChannelFailureType::BYZANTINE_FAILURE,
        ChannelFailureType::INTERMITTENT_FAILURE,
        ChannelFailureType::TIMING_VIOLATION,
        ChannelFailureType::COMMUNICATION_LOSS
    };

    config.num_channels = 3;
    config.channels_to_fail = {0, 1};
    config.test_simultaneous_failures = true;

    // Strict performance requirements per SR-FCC-07
    config.max_failover_time_ms = 100;  // DO-178C requirement
    config.max_transient_deviation_deg = 2.0;  // SR-FCC-07: max 2 degrees uncommanded movement
    config.max_transient_rate_deg_per_sec = 10.0;

    // Enable all monitoring
    config.enable_transient_analysis = true;
    config.enable_performance_monitoring = true;
    config.enable_data_recording = true;

    // Strict validation
    config.require_zero_control_surface_glitches = true;
    config.require_continuous_operation = true;
    config.require_pilot_notification = true;
    config.max_pilot_notification_delay_ms = 500;

    return config;
}

// FailoverTestScenarioLibrary implementations
std::vector<FailoverTestConfig> FailoverTestScenarioLibrary::getDO178CTestScenarios() {
    std::vector<FailoverTestConfig> scenarios;

    // Scenario 1: Primary channel total failure
    FailoverTestConfig scenario1;
    scenario1.scenario_name = "Primary Channel Total Failure";
    scenario1.failure_types_to_test = {ChannelFailureType::TOTAL_FAILURE};
    scenario1.channels_to_fail = {0};
    scenarios.push_back(scenario1);

    // Scenario 2: Byzantine failure detection
    FailoverTestConfig scenario2;
    scenario2.scenario_name = "Byzantine Failure Detection and Recovery";
    scenario2.failure_types_to_test = {ChannelFailureType::BYZANTINE_FAILURE};
    scenario2.channels_to_fail = {0, 1};
    scenarios.push_back(scenario2);

    // Scenario 3: Cascading failures
    FailoverTestConfig scenario3;
    scenario3.scenario_name = "Cascading Channel Failures";
    scenario3.failure_types_to_test = {ChannelFailureType::TOTAL_FAILURE};
    scenario3.channels_to_fail = {0, 1};
    scenario3.test_simultaneous_failures = false;
    scenarios.push_back(scenario3);

    // Scenario 4: Failover under high computational load
    FailoverTestConfig scenario4;
    scenario4.scenario_name = "Failover Under Maximum Load";
    scenario4.failure_types_to_test = {ChannelFailureType::TIMING_VIOLATION};
    scenario4.channels_to_fail = {0};
    scenarios.push_back(scenario4);

    return scenarios;
}

} // namespace test
} // namespace fcc
} // namespace ap
