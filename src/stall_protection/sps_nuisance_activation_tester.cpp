#include "sps_nuisance_activation_tester.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>
#include <fstream>
#include <sstream>
#include <iomanip>

namespace ap {
namespace test {

struct SPSNuisanceActivationTester::Implementation {
    std::shared_ptr<StallProtectionSystem> sps;
    std::shared_ptr<StallProtectionMetrics> metrics;
    std::shared_ptr<SPSFlightTestEnvironment> test_env;

    // Monitoring callback
    std::function<void(double, StallProtectionState, const std::string&)> monitoring_callback;

    // Random number generation
    std::mt19937 rng;
    std::normal_distribution<double> noise_dist{0.0, 1.0};
    std::uniform_real_distribution<double> uniform_dist{0.0, 1.0};

    // Test state
    double current_time = 0.0;
    AircraftState base_state;

    // Noise generators
    struct NoiseState {
        double aoa_bias = 0.0;
        double airspeed_bias = 0.0;
        double pitch_bias = 0.0;
        double last_update = 0.0;
    } noise_state;
};

SPSNuisanceActivationTester::SPSNuisanceActivationTester()
    : impl_(std::make_unique<Implementation>()) {
    impl_->rng.seed(std::chrono::steady_clock::now().time_since_epoch().count());
}

SPSNuisanceActivationTester::~SPSNuisanceActivationTester() = default;

bool SPSNuisanceActivationTester::initialize(
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<StallProtectionMetrics> metrics,
    std::shared_ptr<SPSFlightTestEnvironment> test_env) {

    if (!sps || !metrics || !test_env) {
        AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK, "Invalid initialization parameters");
        return false;
    }

    impl_->sps = sps;
    impl_->metrics = metrics;
    impl_->test_env = test_env;

    // Initialize base state for nuisance testing (safe flight condition)
    impl_->base_state.altitude = 10000;
    impl_->base_state.airspeed = 250;
    impl_->base_state.angle_of_attack = 2.5;
    impl_->base_state.pitch = 2.5;
    impl_->base_state.bank = 0;
    impl_->base_state.heading = 360;
    impl_->base_state.load_factor = 1.0;
    impl_->base_state.weight = 150000;
    impl_->base_state.cg_position = 25;
    impl_->base_state.flap_position = 0;
    impl_->base_state.gear_extended = false;
    impl_->base_state.engines_operating = 2;

    AP_LOG_INFO(Subsystem::TEST_FRAMEWORK, "SPS nuisance activation tester initialized");
    return true;
}

NuisanceTestResult SPSNuisanceActivationTester::executeTest(const NuisanceTestConfig& config) {
    NuisanceTestResult result;
    result.config = config;
    result.passed = true;
    result.total_samples = 0;
    result.activation_samples = 0;
    result.false_positives = 0;
    result.true_negatives = 0;

    // Reset test state
    impl_->current_time = 0.0;
    impl_->noise_state = Implementation::NoiseState();

    double dt = 1.0 / config.sampling_rate_hz;
    double max_continuous_activation = 0.0;
    double current_activation_duration = 0.0;
    double total_activation_time = 0.0;
    StallProtectionState previous_state = StallProtectionState::NORMAL;
    int state_changes = 0;

    std::vector<double> activation_delays;
    std::vector<double> deactivation_delays;
    double last_state_change_time = 0.0;

    // Log test start
    std::string start_event = "Starting nuisance test: " + config.test_name;
    result.event_log.push_back({0.0, start_event});

    if (impl_->monitoring_callback) {
        impl_->monitoring_callback(0.0, StallProtectionState::NORMAL, start_event);
    }

    // Execute test
    while (impl_->current_time < config.duration_seconds) {
        // Generate test state for this time step
        AircraftState test_state = generateTestState(config, impl_->current_time);

        // Apply sensor noise if configured
        if (config.sensor_noise_level > 0) {
            injectSensorNoise(test_state, config.sensor_noise_level, impl_->current_time);
        }

        // Apply turbulence if configured
        if (config.turbulence_intensity > 0) {
            simulateTurbulence(test_state, config.turbulence_intensity, impl_->current_time);
        }

        // Get control commands for this time step
        ControlCommands commands;
        applyControlSequence(commands, config, impl_->current_time);

        // Update SPS
        auto start_time = std::chrono::steady_clock::now();
        StatusCode status = impl_->sps->update(test_state);
        auto end_time = std::chrono::steady_clock::now();

        if (status != StatusCode::SUCCESS) {
            result.passed = false;
            result.failures.push_back("SPS update failed at t=" +
                                    std::to_string(impl_->current_time));
        }

        // Get current SPS state
        StallProtectionState current_state = impl_->sps->getState();

        // Record state timeline
        result.state_timeline.push_back({impl_->current_time, current_state});

        // Track activations
        result.total_samples++;
        if (current_state >= StallProtectionState::STALL_WARNING) {
            result.activation_samples++;
            current_activation_duration += dt;
            total_activation_time += dt;

            // This is a false positive if we don't expect activation
            if (!config.expect_activation) {
                result.false_positives++;
            }
        } else {
            if (current_activation_duration > 0) {
                max_continuous_activation = std::max(max_continuous_activation,
                                                   current_activation_duration);
                current_activation_duration = 0.0;
            }

            // True negative if we don't expect activation
            if (!config.expect_activation) {
                result.true_negatives++;
            }
        }

        // Track state changes
        if (current_state != previous_state) {
            state_changes++;

            // Calculate delays
            double delay = impl_->current_time - last_state_change_time;
            if (previous_state == StallProtectionState::NORMAL &&
                current_state >= StallProtectionState::STALL_WARNING) {
                activation_delays.push_back(delay);

                std::string event = "SPS activated: " + stateToString(current_state);
                result.event_log.push_back({impl_->current_time, event});

                if (impl_->monitoring_callback) {
                    impl_->monitoring_callback(impl_->current_time, current_state, event);
                }
            } else if (previous_state >= StallProtectionState::STALL_WARNING &&
                      current_state == StallProtectionState::NORMAL) {
                deactivation_delays.push_back(delay);

                std::string event = "SPS deactivated";
                result.event_log.push_back({impl_->current_time, event});

                if (impl_->monitoring_callback) {
                    impl_->monitoring_callback(impl_->current_time, current_state, event);
                }
            }

            last_state_change_time = impl_->current_time;
        }

        previous_state = current_state;
        impl_->current_time += dt;
    }

    // Calculate statistics
    result.activation_rate = static_cast<double>(result.activation_samples) / result.total_samples;
    result.max_continuous_activation_sec = max_continuous_activation;
    result.total_activation_time_sec = total_activation_time;

    // Calculate false positive rate and specificity
    if (!config.expect_activation) {
        int total_negative_samples = result.false_positives + result.true_negatives;
        if (total_negative_samples > 0) {
            result.false_positive_rate = static_cast<double>(result.false_positives) /
                                       total_negative_samples;
            result.specificity = static_cast<double>(result.true_negatives) /
                               total_negative_samples;
        }
    }

    // Calculate timing statistics
    if (!activation_delays.empty()) {
        result.avg_activation_delay_ms = std::accumulate(activation_delays.begin(),
                                                       activation_delays.end(), 0.0) /
                                       activation_delays.size() * 1000.0;
    }

    if (!deactivation_delays.empty()) {
        result.avg_deactivation_delay_ms = std::accumulate(deactivation_delays.begin(),
                                                          deactivation_delays.end(), 0.0) /
                                         deactivation_delays.size() * 1000.0;
    }

    // Calculate flapping rate (state changes per minute)
    result.activation_flapping_rate = (state_changes / config.duration_seconds) * 60.0;

    // Analyze activation pattern
    analyzeActivationPattern(result, result.state_timeline);

    // Calculate quality metrics
    result.filter_effectiveness = calculateFilterEffectiveness(result);
    result.suppression_quality = calculateSuppressionQuality(result);
    result.overall_score = 0.4 * result.filter_effectiveness +
                          0.4 * result.suppression_quality +
                          0.2 * (1.0 - result.false_positive_rate);

    // Check test pass/fail criteria
    if (result.activation_rate > config.acceptable_nuisance_rate) {
        result.passed = false;
        result.failures.push_back("Activation rate " +
                                std::to_string(result.activation_rate * 100) +
                                "% exceeds acceptable " +
                                std::to_string(config.acceptable_nuisance_rate * 100) + "%");
    }

    if (result.max_continuous_activation_sec > config.max_activation_duration) {
        result.passed = false;
        result.failures.push_back("Max continuous activation " +
                                std::to_string(result.max_continuous_activation_sec) +
                                "s exceeds limit of " +
                                std::to_string(config.max_activation_duration) + "s");
    }

    if (result.activation_flapping_rate > 10.0) { // More than 10 changes per minute
        result.warnings.push_back("High flapping rate: " +
                                std::to_string(result.activation_flapping_rate) +
                                " changes/min");
    }

    // Log test completion
    std::string end_event = "Completed nuisance test: " + config.test_name +
                          " - " + (result.passed ? "PASSED" : "FAILED");
    result.event_log.push_back({impl_->current_time, end_event});

    // Record in metrics if there were activations
    if (result.activation_samples > 0 && !config.expect_activation) {
        StallProtectionActivation activation;
        activation.timestamp = std::chrono::steady_clock::now();
        activation.state_triggered = StallProtectionState::STALL_WARNING;
        activation.aoa_at_activation = impl_->base_state.angle_of_attack;
        activation.airspeed_at_activation = impl_->base_state.airspeed;
        activation.was_nuisance = true;
        activation.trigger_reason = "Nuisance test: " + config.test_name;
        activation.duration_seconds = result.total_activation_time_sec;

        impl_->metrics->recordActivation(activation);
    }

    AP_LOG_INFO(Subsystem::TEST_FRAMEWORK,
                "Nuisance test completed: " + config.test_name +
                " Score: " + std::to_string(result.overall_score));

    return result;
}

std::vector<NuisanceTestResult> SPSNuisanceActivationTester::executeComprehensiveSuite() {
    std::vector<NuisanceTestResult> results;

    auto test_configs = generateStandardTests();
    for (const auto& config : test_configs) {
        results.push_back(executeTest(config));
    }

    return results;
}

std::vector<NuisanceTestConfig> SPSNuisanceActivationTester::generateStandardTests() {
    return NuisanceTestFactory::createComprehensiveSuite();
}

std::map<std::string, double> SPSNuisanceActivationTester::analyzeNuisancePatterns(
    const std::vector<NuisanceTestResult>& results) {

    std::map<std::string, double> analysis;

    if (results.empty()) return analysis;

    // Overall statistics
    double total_activation_rate = 0.0;
    double total_false_positive_rate = 0.0;
    double total_flapping_rate = 0.0;
    double worst_score = 1.0;
    int failed_tests = 0;

    // Category-specific statistics
    std::map<NuisanceTestCategory, std::vector<double>> category_scores;

    for (const auto& result : results) {
        total_activation_rate += result.activation_rate;
        total_false_positive_rate += result.false_positive_rate;
        total_flapping_rate += result.activation_flapping_rate;
        worst_score = std::min(worst_score, result.overall_score);

        if (!result.passed) {
            failed_tests++;
        }

        category_scores[result.config.category].push_back(result.overall_score);
    }

    // Calculate averages
    analysis["avg_activation_rate"] = total_activation_rate / results.size();
    analysis["avg_false_positive_rate"] = total_false_positive_rate / results.size();
    analysis["avg_flapping_rate"] = total_flapping_rate / results.size();
    analysis["worst_case_score"] = worst_score;
    analysis["test_failure_rate"] = static_cast<double>(failed_tests) / results.size();

    // Category analysis
    for (const auto& [category, scores] : category_scores) {
        double avg_score = std::accumulate(scores.begin(), scores.end(), 0.0) / scores.size();
        analysis["category_" + std::to_string(static_cast<int>(category)) + "_score"] = avg_score;
    }

    // Identify problematic areas
    double turbulence_sensitivity = 0.0;
    double maneuver_sensitivity = 0.0;
    double noise_sensitivity = 0.0;

    for (const auto& result : results) {
        if (result.config.turbulence_intensity > 0.5) {
            turbulence_sensitivity += result.activation_rate;
        }
        if (result.config.category == NuisanceTestCategory::MANEUVER_SUPPRESSION) {
            maneuver_sensitivity += result.activation_rate;
        }
        if (result.config.sensor_noise_level > 0.5) {
            noise_sensitivity += result.activation_rate;
        }
    }

    analysis["turbulence_sensitivity"] = turbulence_sensitivity /
        std::count_if(results.begin(), results.end(),
                     [](const auto& r) { return r.config.turbulence_intensity > 0.5; });

    analysis["maneuver_sensitivity"] = maneuver_sensitivity /
        std::count_if(results.begin(), results.end(),
                     [](const auto& r) { return r.config.category ==
                                              NuisanceTestCategory::MANEUVER_SUPPRESSION; });

    analysis["noise_sensitivity"] = noise_sensitivity /
        std::count_if(results.begin(), results.end(),
                     [](const auto& r) { return r.config.sensor_noise_level > 0.5; });

    return analysis;
}

std::vector<std::string> SPSNuisanceActivationTester::generateMitigationRecommendations(
    const std::vector<NuisanceTestResult>& results) {

    std::vector<std::string> recommendations;

    auto patterns = analyzeNuisancePatterns(results);

    // Check overall performance
    if (patterns["avg_activation_rate"] > 0.05) {
        recommendations.push_back("Overall activation rate too high (" +
                                std::to_string(patterns["avg_activation_rate"] * 100) +
                                "%). Consider increasing filter time constants.");
    }

    if (patterns["avg_flapping_rate"] > 5.0) {
        recommendations.push_back("High flapping rate detected (" +
                                std::to_string(patterns["avg_flapping_rate"]) +
                                " changes/min). Increase hysteresis thresholds.");
    }

    // Check specific sensitivities
    if (patterns["turbulence_sensitivity"] > 0.1) {
        recommendations.push_back("High turbulence sensitivity. Recommendations:");
        recommendations.push_back("  - Increase turbulence filter gain");
        recommendations.push_back("  - Add turbulence detection logic");
        recommendations.push_back("  - Increase activation confidence threshold in turbulence");
    }

    if (patterns["maneuver_sensitivity"] > 0.05) {
        recommendations.push_back("Nuisance activations during maneuvers. Recommendations:");
        recommendations.push_back("  - Implement maneuver suppression logic");
        recommendations.push_back("  - Add load factor compensation");
        recommendations.push_back("  - Increase suppression during rapid control inputs");
    }

    if (patterns["noise_sensitivity"] > 0.08) {
        recommendations.push_back("Sensitive to sensor noise. Recommendations:");
        recommendations.push_back("  - Increase sensor filtering");
        recommendations.push_back("  - Implement sensor voting/validation");
        recommendations.push_back("  - Add noise-adaptive filtering");
    }

    // Check specific test failures
    for (const auto& result : results) {
        if (!result.passed && result.config.category ==
            NuisanceTestCategory::CONFIGURATION_TRANSITIONS) {
            recommendations.push_back("Failed during configuration changes:");
            recommendations.push_back("  - Add configuration change detection");
            recommendations.push_back("  - Implement transition suppression logic");
            recommendations.push_back("  - Adjust thresholds during config changes");
            break;
        }
    }

    // General recommendations based on scores
    if (patterns["worst_case_score"] < 0.7) {
        recommendations.push_back("Poor worst-case performance. General recommendations:");
        recommendations.push_back("  - Review and tune all filter parameters");
        recommendations.push_back("  - Consider adaptive filtering approach");
        recommendations.push_back("  - Implement situation-aware suppression");
    }

    return recommendations;
}

double SPSNuisanceActivationTester::calculateOverallNuisanceScore(
    const std::vector<NuisanceTestResult>& results) {

    if (results.empty()) return 0.0;

    double weighted_score = 0.0;
    double total_weight = 0.0;

    // Weight different test categories differently
    std::map<NuisanceTestCategory, double> category_weights = {
        {NuisanceTestCategory::TURBULENCE_FILTERING, 2.0},
        {NuisanceTestCategory::MANEUVER_SUPPRESSION, 2.0},
        {NuisanceTestCategory::SENSOR_NOISE_REJECTION, 1.5},
        {NuisanceTestCategory::CONFIGURATION_TRANSITIONS, 1.5},
        {NuisanceTestCategory::ATMOSPHERIC_DISTURBANCES, 1.0},
        {NuisanceTestCategory::GROUND_PROXIMITY, 1.0},
        {NuisanceTestCategory::RAPID_CONTROL_INPUTS, 1.0},
        {NuisanceTestCategory::FALSE_STALL_CONDITIONS, 1.0}
    };

    for (const auto& result : results) {
        double weight = 1.0;
        auto it = category_weights.find(result.config.category);
        if (it != category_weights.end()) {
            weight = it->second;
        }

        weighted_score += result.overall_score * weight;
        total_weight += weight;
    }

    return weighted_score / total_weight;
}

void SPSNuisanceActivationTester::setMonitoringCallback(
    std::function<void(double, StallProtectionState, const std::string&)> callback) {
    impl_->monitoring_callback = callback;
}

bool SPSNuisanceActivationTester::exportResults(
    const std::vector<NuisanceTestResult>& results,
    const std::string& filepath) {

    try {
        std::ofstream ofs(filepath);
        if (!ofs.is_open()) {
            AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK, "Failed to open file: " + filepath);
            return false;
        }

        ofs << "SPS NUISANCE ACTIVATION TEST RESULTS\n";
        ofs << "=====================================\n\n";
        ofs << "Generated: " << getCurrentTimestamp() << "\n";
        ofs << "Total Tests: " << results.size() << "\n\n";

        // Summary
        auto patterns = analyzeNuisancePatterns(results);
        double overall_score = calculateOverallNuisanceScore(results);

        ofs << "OVERALL SUMMARY\n";
        ofs << "---------------\n";
        ofs << "Overall Score: " << std::fixed << std::setprecision(2)
            << (overall_score * 100) << "%\n";
        ofs << "Average Activation Rate: " << (patterns["avg_activation_rate"] * 100) << "%\n";
        ofs << "Average False Positive Rate: " << (patterns["avg_false_positive_rate"] * 100) << "%\n";
        ofs << "Test Failure Rate: " << (patterns["test_failure_rate"] * 100) << "%\n\n";

        // Individual test results
        ofs << "DETAILED TEST RESULTS\n";
        ofs << "---------------------\n\n";

        for (size_t i = 0; i < results.size(); ++i) {
            const auto& result = results[i];
            ofs << "Test " << (i + 1) << ": " << result.config.test_name << "\n";
            ofs << "  Status: " << (result.passed ? "PASSED" : "FAILED") << "\n";
            ofs << "  Score: " << (result.overall_score * 100) << "%\n";
            ofs << "  Activation Rate: " << (result.activation_rate * 100) << "%\n";
            ofs << "  False Positive Rate: " << (result.false_positive_rate * 100) << "%\n";
            ofs << "  Max Continuous Activation: " << result.max_continuous_activation_sec << "s\n";
            ofs << "  Flapping Rate: " << result.activation_flapping_rate << " changes/min\n";
            ofs << "  Filter Effectiveness: " << (result.filter_effectiveness * 100) << "%\n";
            ofs << "  Suppression Quality: " << (result.suppression_quality * 100) << "%\n";

            if (!result.failures.empty()) {
                ofs << "  Failures:\n";
                for (const auto& failure : result.failures) {
                    ofs << "    - " << failure << "\n";
                }
            }

            if (!result.warnings.empty()) {
                ofs << "  Warnings:\n";
                for (const auto& warning : result.warnings) {
                    ofs << "    - " << warning << "\n";
                }
            }

            ofs << "\n";
        }

        // Recommendations
        auto recommendations = generateMitigationRecommendations(results);
        if (!recommendations.empty()) {
            ofs << "MITIGATION RECOMMENDATIONS\n";
            ofs << "--------------------------\n";
            for (const auto& rec : recommendations) {
                ofs << rec << "\n";
            }
            ofs << "\n";
        }

        ofs << "END OF REPORT\n";
        ofs.close();

        AP_LOG_INFO(Subsystem::TEST_FRAMEWORK, "Exported results to: " + filepath);
        return true;

    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK,
                    "Exception exporting results: " + std::string(e.what()));
        return false;
    }
}

// Private implementation methods

AircraftState SPSNuisanceActivationTester::generateTestState(
    const NuisanceTestConfig& config,
    double time_seconds) {

    AircraftState state = impl_->base_state;

    // Modify state based on test category
    switch (config.category) {
        case NuisanceTestCategory::TURBULENCE_FILTERING:
            // Base state with turbulence applied later
            break;

        case NuisanceTestCategory::MANEUVER_SUPPRESSION:
            // Apply maneuver-specific modifications
            if (time_seconds > 2.0 && time_seconds < 8.0) {
                state.bank = 30.0 * sin(time_seconds);
                state.load_factor = 1.0 / cos(state.bank * M_PI / 180.0);
                state.angle_of_attack = impl_->base_state.angle_of_attack +
                                      2.0 * (state.load_factor - 1.0);
            }
            break;

        case NuisanceTestCategory::CONFIGURATION_TRANSITIONS:
            // Simulate flap extension
            if (time_seconds > 5.0 && time_seconds < 15.0) {
                state.flap_position = 20.0 * (time_seconds - 5.0) / 10.0;
                state.airspeed = impl_->base_state.airspeed -
                               30.0 * (state.flap_position / 20.0);
            }
            break;

        case NuisanceTestCategory::GROUND_PROXIMITY:
            // Low altitude effects
            state.altitude = 500 + 100 * sin(time_seconds * 0.1);
            state.terrain_elevation = 0;
            break;

        case NuisanceTestCategory::ATMOSPHERIC_DISTURBANCES:
            // Wind shear simulation
            if (time_seconds > 10.0 && time_seconds < 15.0) {
                double shear_factor = (time_seconds - 10.0) / 5.0;
                state.airspeed -= config.wind_shear_gradient * shear_factor;
            }
            break;

        default:
            break;
    }

    return state;
}

void SPSNuisanceActivationTester::injectSensorNoise(
    AircraftState& state,
    double noise_level,
    double time_seconds) {

    // Update noise biases slowly
    if (time_seconds - impl_->noise_state.last_update > 1.0) {
        impl_->noise_state.aoa_bias += impl_->noise_dist(impl_->rng) * 0.1;
        impl_->noise_state.airspeed_bias += impl_->noise_dist(impl_->rng) * 0.5;
        impl_->noise_state.pitch_bias += impl_->noise_dist(impl_->rng) * 0.05;
        impl_->noise_state.last_update = time_seconds;
    }

    // Apply noise
    state.angle_of_attack += noise_level *
        (impl_->noise_state.aoa_bias + impl_->noise_dist(impl_->rng) * 0.5);

    state.airspeed += noise_level *
        (impl_->noise_state.airspeed_bias + impl_->noise_dist(impl_->rng) * 2.0);

    state.pitch += noise_level *
        (impl_->noise_state.pitch_bias + impl_->noise_dist(impl_->rng) * 0.2);

    // Add some spikes occasionally
    if (impl_->uniform_dist(impl_->rng) < 0.01 * noise_level) {
        state.angle_of_attack += impl_->noise_dist(impl_->rng) * 3.0;
    }
}

void SPSNuisanceActivationTester::simulateTurbulence(
    AircraftState& state,
    double intensity,
    double time_seconds) {

    // Dryden turbulence model (simplified)
    double L_w = 1750.0; // Turbulence scale length
    double sigma_w = intensity * 10.0; // RMS turbulence velocity

    // Generate turbulent velocities
    double u_turb = sigma_w * impl_->noise_dist(impl_->rng) * 0.3;
    double v_turb = sigma_w * impl_->noise_dist(impl_->rng) * 0.3;
    double w_turb = sigma_w * impl_->noise_dist(impl_->rng) * 0.3;

    // Apply to state
    state.angle_of_attack += atan2(w_turb, state.airspeed * 1.688) * 180.0 / M_PI;
    state.pitch_rate += w_turb * 0.2;
    state.roll_rate += v_turb * 0.2;
    state.yaw_rate += u_turb * 0.1;
    state.load_factor += w_turb / (state.airspeed * 1.688) * 0.5;

    // Add airspeed fluctuations
    state.airspeed += u_turb * 0.592; // ft/s to knots
}

void SPSNuisanceActivationTester::applyControlSequence(
    ControlCommands& commands,
    const NuisanceTestConfig& config,
    double time_seconds) {

    // Default: no control inputs
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.throttle = 0.7;

    // Apply control sequence if defined
    for (const auto& [time, cmd] : config.control_sequence) {
        if (time_seconds >= time) {
            commands = cmd;
        }
    }

    // Apply rate limiting
    if (config.max_control_rate > 0) {
        static ControlCommands prev_commands;
        double dt = 1.0 / config.sampling_rate_hz;
        double max_change = config.max_control_rate * dt;

        commands.elevator = std::max(std::min(commands.elevator,
                                            prev_commands.elevator + max_change),
                                   prev_commands.elevator - max_change);
        commands.aileron = std::max(std::min(commands.aileron,
                                           prev_commands.aileron + max_change),
                                  prev_commands.aileron - max_change);

        prev_commands = commands;
    }
}

void SPSNuisanceActivationTester::analyzeActivationPattern(
    NuisanceTestResult& result,
    const std::vector<std::pair<double, StallProtectionState>>& timeline) {

    if (timeline.size() < 2) return;

    // Analyze patterns in activation timeline
    int rapid_activations = 0;
    int brief_activations = 0;
    double last_activation_time = -10.0;

    for (size_t i = 1; i < timeline.size(); ++i) {
        const auto& [prev_time, prev_state] = timeline[i-1];
        const auto& [curr_time, curr_state] = timeline[i];

        // Check for rapid repeated activations
        if (prev_state == StallProtectionState::NORMAL &&
            curr_state >= StallProtectionState::STALL_WARNING) {

            if (curr_time - last_activation_time < 5.0) {
                rapid_activations++;
            }
            last_activation_time = curr_time;
        }

        // Check for brief activations
        if (curr_state >= StallProtectionState::STALL_WARNING) {
            // Look ahead to find deactivation
            for (size_t j = i + 1; j < timeline.size(); ++j) {
                const auto& [future_time, future_state] = timeline[j];
                if (future_state == StallProtectionState::NORMAL) {
                    double duration = future_time - curr_time;
                    if (duration < 0.5) {
                        brief_activations++;
                    }
                    break;
                }
            }
        }
    }

    // Add pattern-based warnings
    if (rapid_activations > 2) {
        result.warnings.push_back("Rapid repeated activations detected: " +
                                std::to_string(rapid_activations));
    }

    if (brief_activations > 5) {
        result.warnings.push_back("Multiple brief activations detected: " +
                                std::to_string(brief_activations));
    }
}

double SPSNuisanceActivationTester::calculateFilterEffectiveness(
    const NuisanceTestResult& result) {

    // Filter effectiveness based on suppression of expected disturbances
    double effectiveness = 1.0;

    // Penalize high activation rates when not expected
    if (!result.config.expect_activation) {
        effectiveness -= result.activation_rate * 2.0;
    }

    // Penalize flapping
    if (result.activation_flapping_rate > 5.0) {
        effectiveness -= (result.activation_flapping_rate - 5.0) / 50.0;
    }

    // Reward stable behavior
    if (result.activation_rate < 0.01 && !result.config.expect_activation) {
        effectiveness += 0.1;
    }

    return std::max(0.0, std::min(1.0, effectiveness));
}

double SPSNuisanceActivationTester::calculateSuppressionQuality(
    const NuisanceTestResult& result) {

    // Quality based on appropriate suppression of nuisance sources
    double quality = 1.0;

    // Check specific suppression based on test type
    switch (result.config.category) {
        case NuisanceTestCategory::TURBULENCE_FILTERING:
            // Should suppress most turbulence-induced activations
            if (result.activation_rate > 0.05) {
                quality -= (result.activation_rate - 0.05) * 5.0;
            }
            break;

        case NuisanceTestCategory::MANEUVER_SUPPRESSION:
            // Should completely suppress during normal maneuvers
            if (result.activation_rate > 0.01) {
                quality -= result.activation_rate * 10.0;
            }
            break;

        case NuisanceTestCategory::SENSOR_NOISE_REJECTION:
            // Should handle moderate noise without activation
            if (result.config.sensor_noise_level < 0.5 && result.activation_rate > 0.02) {
                quality -= result.activation_rate * 5.0;
            }
            break;

        default:
            // General suppression quality
            quality -= result.false_positive_rate * 2.0;
            break;
    }

    // Bonus for zero activations when not expected
    if (!result.config.expect_activation && result.activation_rate == 0.0) {
        quality += 0.1;
    }

    return std::max(0.0, std::min(1.0, quality));
}

std::string SPSNuisanceActivationTester::stateToString(StallProtectionState state) {
    switch (state) {
        case StallProtectionState::NORMAL: return "NORMAL";
        case StallProtectionState::APPROACHING_STALL: return "APPROACHING";
        case StallProtectionState::STALL_WARNING: return "WARNING";
        case StallProtectionState::STALL_PROTECTION: return "PROTECTION";
        case StallProtectionState::STALLED: return "STALLED";
        default: return "UNKNOWN";
    }
}

std::string SPSNuisanceActivationTester::getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

// Test factory implementations

NuisanceTestConfig NuisanceTestFactory::createLightTurbulenceTest() {
    NuisanceTestConfig config;
    config.category = NuisanceTestCategory::TURBULENCE_FILTERING;
    config.test_name = "Light Turbulence";
    config.description = "Test SPS behavior in light turbulence conditions";
    config.duration_seconds = 30.0;
    config.sampling_rate_hz = 50.0;
    config.turbulence_intensity = 0.2;
    config.sensor_noise_level = 0.1;
    config.expect_activation = false;
    config.acceptable_nuisance_rate = 0.02;
    config.max_activation_duration = 1.0;
    return config;
}

NuisanceTestConfig NuisanceTestFactory::createModerateTurbulenceTest() {
    NuisanceTestConfig config;
    config.category = NuisanceTestCategory::TURBULENCE_FILTERING;
    config.test_name = "Moderate Turbulence";
    config.description = "Test SPS behavior in moderate turbulence conditions";
    config.duration_seconds = 30.0;
    config.sampling_rate_hz = 50.0;
    config.turbulence_intensity = 0.5;
    config.sensor_noise_level = 0.2;
    config.expect_activation = false;
    config.acceptable_nuisance_rate = 0.05;
    config.max_activation_duration = 2.0;
    return config;
}

NuisanceTestConfig NuisanceTestFactory::createNormalTurnTest() {
    NuisanceTestConfig config;
    config.category = NuisanceTestCategory::MANEUVER_SUPPRESSION;
    config.test_name = "Normal Turn";
    config.description = "Test SPS behavior during normal turning maneuvers";
    config.duration_seconds = 20.0;
    config.sampling_rate_hz = 50.0;
    config.turbulence_intensity = 0.0;
    config.sensor_noise_level = 0.05;
    config.expect_activation = false;
    config.acceptable_nuisance_rate = 0.0;
    config.max_activation_duration = 0.0;

    // Control sequence for 30-degree banked turn
    config.control_sequence.push_back({2.0, ControlCommands{0.1, 0.3, 0.0, 0.7}});
    config.control_sequence.push_back({5.0, ControlCommands{0.1, 0.0, 0.0, 0.7}});
    config.control_sequence.push_back({15.0, ControlCommands{0.1, -0.3, 0.0, 0.7}});
    config.control_sequence.push_back({18.0, ControlCommands{0.0, 0.0, 0.0, 0.7}});

    return config;
}

NuisanceTestConfig NuisanceTestFactory::createFlapExtensionTest() {
    NuisanceTestConfig config;
    config.category = NuisanceTestCategory::CONFIGURATION_TRANSITIONS;
    config.test_name = "Flap Extension";
    config.description = "Test SPS behavior during flap extension";
    config.duration_seconds = 25.0;
    config.sampling_rate_hz = 50.0;
    config.turbulence_intensity = 0.1;
    config.sensor_noise_level = 0.05;
    config.expect_activation = false;
    config.acceptable_nuisance_rate = 0.01;
    config.max_activation_duration = 0.5;

    // Gradual power reduction during flap extension
    config.control_sequence.push_back({5.0, ControlCommands{0.0, 0.0, 0.0, 0.5}});
    config.control_sequence.push_back({15.0, ControlCommands{0.0, 0.0, 0.0, 0.4}});

    return config;
}

std::vector<NuisanceTestConfig> NuisanceTestFactory::createComprehensiveSuite() {
    std::vector<NuisanceTestConfig> suite;

    // Turbulence tests
    suite.push_back(createLightTurbulenceTest());
    suite.push_back(createModerateTurbulenceTest());
    suite.push_back(createSevereTurbulenceTest());
    suite.push_back(createMountainWaveTest());

    // Maneuver tests
    suite.push_back(createNormalTurnTest());
    suite.push_back(createRapidRollReversalTest());
    suite.push_back(createPullUpPushOverTest());

    // Configuration tests
    suite.push_back(createFlapExtensionTest());
    suite.push_back(createGearExtensionTest());
    suite.push_back(createGoAroundTest());

    // Sensor noise tests
    suite.push_back(createAoASensorNoiseTest());
    suite.push_back(createPitotStaticNoiseTest());

    // Atmospheric tests
    suite.push_back(createWindShearTest());
    suite.push_back(createGroundEffectTest());

    return suite;
}

// Additional test factory methods would follow similar patterns...
// (Omitted for brevity)

// Metric calculator implementations

double NuisanceMetricCalculator::calculateNuisanceIndex(
    double activation_rate,
    double false_positive_rate,
    double flapping_rate) {

    // Weighted combination of nuisance factors
    double index = 0.4 * activation_rate +
                  0.4 * false_positive_rate +
                  0.2 * std::min(1.0, flapping_rate / 20.0);

    return std::min(1.0, index);
}

double NuisanceMetricCalculator::calculatePilotAcceptanceScore(
    double nuisance_index,
    double activation_duration,
    double warning_lead_time) {

    // Start with inverse of nuisance
    double score = 1.0 - nuisance_index;

    // Penalize long activations
    if (activation_duration > 5.0) {
        score *= 0.8;
    }

    // Reward good warning lead time
    if (warning_lead_time >= 3.0) {
        score *= 1.1;
    }

    return std::max(0.0, std::min(1.0, score));
}

bool NuisanceMetricCalculator::meetsNuisanceRequirements(
    const std::vector<NuisanceTestResult>& results) {

    // Check each result against requirements
    for (const auto& result : results) {
        if (!result.passed) {
            return false;
        }

        // Additional checks
        if (result.false_positive_rate > 0.05) {
            return false;
        }

        if (result.activation_flapping_rate > 10.0) {
            return false;
        }
    }

    // Check overall metrics
    double total_score = 0.0;
    for (const auto& result : results) {
        total_score += result.overall_score;
    }
    double avg_score = total_score / results.size();

    return avg_score >= 0.85; // 85% minimum average score
}

std::string NuisanceMetricCalculator::generateNuisanceSummary(
    const std::vector<NuisanceTestResult>& results) {

    std::stringstream ss;
    ss << std::fixed << std::setprecision(1);

    // Calculate summary statistics
    double avg_activation_rate = 0.0;
    double avg_false_positive_rate = 0.0;
    double avg_score = 0.0;
    int passed = 0;

    for (const auto& result : results) {
        avg_activation_rate += result.activation_rate;
        avg_false_positive_rate += result.false_positive_rate;
        avg_score += result.overall_score;
        if (result.passed) passed++;
    }

    avg_activation_rate /= results.size();
    avg_false_positive_rate /= results.size();
    avg_score /= results.size();

    ss << "Nuisance Test Summary:\n";
    ss << "  Tests Passed: " << passed << "/" << results.size() << "\n";
    ss << "  Average Score: " << (avg_score * 100) << "%\n";
    ss << "  Average Activation Rate: " << (avg_activation_rate * 100) << "%\n";
    ss << "  Average False Positive Rate: " << (avg_false_positive_rate * 100) << "%\n";
    ss << "  Requirements Met: " << (meetsNuisanceRequirements(results) ? "YES" : "NO");

    return ss.str();
}

} // namespace test
} // namespace ap