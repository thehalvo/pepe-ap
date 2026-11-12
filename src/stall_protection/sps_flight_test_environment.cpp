#include "sps_flight_test_environment.h"
#include "stall_protection/simplified_elevator_model.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <random>

namespace ap {
namespace test {

struct SPSFlightTestEnvironment::Implementation {
    AircraftConfiguration aircraft_config;
    std::shared_ptr<StallProtectionSystem> sps;
    std::shared_ptr<StallProtectionMetrics> metrics;
    std::shared_ptr<certification::IssueAnomalyTracker> anomaly_tracker;

    // Callbacks
    std::function<void(const SPSTestDataPoint&)> safety_callback;
    std::function<void(const SPSTestDataPoint&)> monitoring_callback;

    // Flight dynamics model
    bool dynamics_enabled = true;
    std::string dynamics_model_type = "standard";

    // Random number generation for turbulence
    std::mt19937 rng;
    std::normal_distribution<double> turbulence_dist{0.0, 1.0};

    // Aerodynamic coefficients (simplified)
    struct AeroCoefficients {
        double CL_alpha = 5.73;      // per radian
        double CL_0 = 0.24;
        double CL_max = 1.4;
        double CD_0 = 0.025;
        double CD_alpha2 = 0.04;
        double Cm_alpha = -1.0;      // per radian
        double Cm_q = -12.0;         // per radian
    } aero;

    // Test state tracking
    double current_time = 0.0;
    size_t data_point_count = 0;
};

SPSFlightTestEnvironment::SPSFlightTestEnvironment()
    : impl_(std::make_unique<Implementation>()) {
    impl_->rng.seed(std::chrono::steady_clock::now().time_since_epoch().count());
}

SPSFlightTestEnvironment::~SPSFlightTestEnvironment() = default;

bool SPSFlightTestEnvironment::initialize(
    const AircraftConfiguration& config,
    std::shared_ptr<StallProtectionSystem> sps,
    std::shared_ptr<StallProtectionMetrics> metrics) {

    if (!sps || !metrics) {
        AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK, "Invalid SPS or metrics instance");
        return false;
    }

    impl_->aircraft_config = config;
    impl_->sps = sps;
    impl_->metrics = metrics;

    // Initialize SPS
    StatusCode status = impl_->sps->initialize();
    if (status != StatusCode::SUCCESS) {
        AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK, "Failed to initialize SPS");
        return false;
    }

    AP_LOG_INFO(Subsystem::TEST_FRAMEWORK, "SPS flight test environment initialized");
    return true;
}

SPSTestResult SPSFlightTestEnvironment::executeScenario(
    const SPSTestScenarioConfig& scenario) {

    SPSTestResult result;
    result.scenario = scenario;
    result.test_passed = true;

    // Initialize aircraft state
    AircraftState state;
    state.altitude = scenario.initial_altitude_ft;
    state.airspeed = scenario.initial_airspeed_kts;
    state.angle_of_attack = scenario.initial_aoa_deg;
    state.pitch = scenario.initial_pitch_deg;
    state.bank = scenario.initial_bank_deg;
    state.flap_position = scenario.flap_position_deg;
    state.gear_extended = scenario.gear_extended;
    state.weight = scenario.weight_lbs;
    state.cg_position = scenario.cg_percent_mac;
    state.engines_operating = scenario.engines_operating;

    // Test execution
    impl_->current_time = 0.0;
    impl_->data_point_count = 0;

    double dt = 1.0 / scenario.data_rate_hz;
    size_t pilot_input_index = 0;

    // Tracking variables for requirement validation
    double warning_start_time = -1.0;
    double pusher_start_time = -1.0;
    double stall_time = -1.0;
    double recovery_time = -1.0;
    double max_aoa_reached = 0.0;
    double min_airspeed_reached = 999.0;
    bool warning_activated = false;
    bool pusher_activated = false;
    bool stall_occurred = false;

    while (impl_->current_time < scenario.test_duration_seconds) {
        SPSTestDataPoint data_point;
        data_point.time_seconds = impl_->current_time;

        // Get pilot commands for this time
        ControlCommands pilot_commands;
        if (pilot_input_index < scenario.pilot_inputs.size() &&
            impl_->current_time >= scenario.pilot_inputs[pilot_input_index].first) {
            pilot_commands = scenario.pilot_inputs[pilot_input_index].second;
            pilot_input_index++;
        }

        // Apply environmental effects
        applyEnvironmentalEffects(state, scenario, impl_->current_time);

        // Update SPS
        auto start_time = std::chrono::steady_clock::now();
        StatusCode status = impl_->sps->update(state);
        auto end_time = std::chrono::steady_clock::now();

        if (status != StatusCode::SUCCESS) {
            result.test_passed = false;
            result.failures.push_back("SPS update failed at time " +
                                    std::to_string(impl_->current_time));
        }

        // Get protected commands
        ControlCommands protected_commands = impl_->sps->protectCommands(pilot_commands);

        // Calculate response time
        double response_time_ms = std::chrono::duration<double, std::milli>(
            end_time - start_time).count();

        // Record test point
        recordTestPoint(data_point, state, pilot_commands, protected_commands, *impl_->sps);
        data_point.response_time_ms = response_time_ms;

        // Track warning/pusher activation times
        if (!warning_activated && data_point.sps_state >= StallProtectionState::STALL_WARNING) {
            warning_activated = true;
            warning_start_time = impl_->current_time;
            result.actual_warning_aoa_deg = state.angle_of_attack;
        }

        if (!pusher_activated && data_point.stick_pusher.active) {
            pusher_activated = true;
            pusher_start_time = impl_->current_time;
            result.actual_pusher_aoa_deg = state.angle_of_attack;
        }

        // Track stall occurrence
        if (!stall_occurred && data_point.sps_state >= StallProtectionState::STALLED) {
            stall_occurred = true;
            stall_time = impl_->current_time;
        }

        // Track recovery
        if (stall_occurred && recovery_time < 0 &&
            data_point.sps_state < StallProtectionState::STALL_WARNING) {
            recovery_time = impl_->current_time;
        }

        // Track extremes
        max_aoa_reached = std::max(max_aoa_reached, state.angle_of_attack);
        min_airspeed_reached = std::min(min_airspeed_reached, state.airspeed);

        // Check safety limits
        if (!checkSafetyLimits(state, scenario)) {
            result.test_passed = false;
            result.failures.push_back("Safety limits exceeded at time " +
                                    std::to_string(impl_->current_time));
            if (impl_->safety_callback) {
                impl_->safety_callback(data_point);
            }
            break;
        }

        // Monitoring callback
        if (impl_->monitoring_callback) {
            impl_->monitoring_callback(data_point);
        }

        // Store data point
        result.data_points.push_back(data_point);

        // Simulate aircraft dynamics for next step
        if (impl_->dynamics_enabled) {
            state = simulateAerodynamics(state, protected_commands, scenario, dt);
        }

        impl_->current_time += dt;
        impl_->data_point_count++;
    }

    // Calculate timing metrics
    if (warning_activated && stall_occurred) {
        result.actual_warning_lead_time_sec = stall_time - warning_start_time;
    }

    if (stall_occurred && recovery_time > 0) {
        result.actual_recovery_time_sec = recovery_time - stall_time;
    }

    // Analyze results
    analyzeTestResults(result, result.data_points);

    // Check requirement compliance
    result.warning_margin_met = validateWarningMargin(result);
    result.warning_duration_met = validateWarningDuration(result);
    result.pusher_timing_met = validatePusherTiming(result);
    result.aoa_reduction_rate_met = validateAoAReductionRate(result);

    // Detect nuisance activations
    detectNuisanceActivations(result, result.data_points);

    // Record metrics
    if (warning_activated || pusher_activated) {
        StallProtectionActivation activation;
        activation.timestamp = std::chrono::steady_clock::now();
        activation.state_triggered = pusher_activated ?
            StallProtectionState::STALL_PROTECTION : StallProtectionState::STALL_WARNING;
        activation.aoa_at_activation = result.actual_warning_aoa_deg;
        activation.airspeed_at_activation = min_airspeed_reached;
        activation.margin_at_activation = max_aoa_reached - result.actual_warning_aoa_deg;
        activation.was_nuisance = result.nuisance_activation_occurred;
        activation.trigger_reason = scenario.name;
        activation.duration_seconds = recovery_time > 0 ? recovery_time - warning_start_time : 0;
        activation.pilot_corrected = recovery_time > 0;

        impl_->metrics->recordActivation(activation);
    }

    // Report anomalies
    if (impl_->anomaly_tracker && !result.test_passed) {
        for (const auto& failure : result.failures) {
            impl_->anomaly_tracker->recordIssue(
                "SPS Test Failure",
                failure,
                certification::IssueSeverity::MAJOR,
                "SPSFlightTest");
        }
    }

    // Generate evidence path
    result.certification_evidence_path = generateEvidenceFilename(scenario);

    AP_LOG_INFO(Subsystem::TEST_FRAMEWORK,
                "Completed SPS test scenario: " + scenario.name +
                " - " + (result.test_passed ? "PASSED" : "FAILED"));

    return result;
}

std::vector<SPSTestResult> SPSFlightTestEnvironment::executeAllCertificationScenarios() {
    std::vector<SPSTestResult> results;

    auto scenarios = generateCertificationScenarios();
    for (const auto& scenario : scenarios) {
        results.push_back(executeScenario(scenario));
    }

    return results;
}

std::vector<SPSTestScenarioConfig> SPSFlightTestEnvironment::generateCertificationScenarios() {
    return SPSTestScenarioFactory::createAllCertificationScenarios();
}

std::vector<SPSTestScenarioConfig> SPSFlightTestEnvironment::generateNuisanceTestScenarios() {
    return SPSTestScenarioFactory::createAllNuisanceScenarios();
}

void SPSFlightTestEnvironment::setSafetyMonitorCallback(
    std::function<void(const SPSTestDataPoint&)> callback) {
    impl_->safety_callback = callback;
}

void SPSFlightTestEnvironment::setMonitoringCallback(
    std::function<void(const SPSTestDataPoint&)> callback) {
    impl_->monitoring_callback = callback;
}

void SPSFlightTestEnvironment::enableFlightDynamicsModel(const std::string& model_type) {
    impl_->dynamics_enabled = true;
    impl_->dynamics_model_type = model_type;
}

std::map<std::string, bool> SPSFlightTestEnvironment::validateCertificationRequirements(
    const std::vector<SPSTestResult>& results) {

    std::map<std::string, bool> requirements;

    // Check overall pass rate
    int passed = std::count_if(results.begin(), results.end(),
        [](const SPSTestResult& r) { return r.test_passed; });
    requirements["All_Tests_Passed"] = (passed == results.size());

    // Check specific requirements across all tests
    bool all_warning_margins_met = true;
    bool all_warning_durations_met = true;
    bool all_pusher_timings_met = true;
    bool all_aoa_rates_met = true;
    double max_nuisance_score = 0.0;

    for (const auto& result : results) {
        all_warning_margins_met &= result.warning_margin_met;
        all_warning_durations_met &= result.warning_duration_met;
        all_pusher_timings_met &= result.pusher_timing_met;
        all_aoa_rates_met &= result.aoa_reduction_rate_met;
        max_nuisance_score = std::max(max_nuisance_score, result.nuisance_score);
    }

    requirements["5_Knot_Warning_Margin"] = all_warning_margins_met;
    requirements["3_Second_Warning_Duration"] = all_warning_durations_met;
    requirements["1_Second_Pusher_Timing"] = all_pusher_timings_met;
    requirements["2_Degree_Per_Second_AoA_Reduction"] = all_aoa_rates_met;
    requirements["Nuisance_Activation_Limit"] = (max_nuisance_score < 0.05); // 5% max

    // Response time requirements
    double max_response_time = 0.0;
    for (const auto& result : results) {
        max_response_time = std::max(max_response_time, result.max_response_time_ms);
    }
    requirements["200ms_Response_Time"] = (max_response_time <= 200.0);

    return requirements;
}

bool SPSFlightTestEnvironment::generateCertificationEvidence(
    const std::vector<SPSTestResult>& results,
    const std::string& output_path) {

    try {
        // Create main evidence document
        std::string evidence_file = output_path + "/sps_certification_evidence.txt";
        std::ofstream ofs(evidence_file);
        if (!ofs.is_open()) {
            AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK, "Failed to create evidence file");
            return false;
        }

        ofs << "STALL PROTECTION SYSTEM CERTIFICATION EVIDENCE\n";
        ofs << "==============================================\n\n";
        ofs << "Generated: " << getCurrentTimestamp() << "\n";
        ofs << "Total Scenarios Tested: " << results.size() << "\n\n";

        // Summary statistics
        ofs << "SUMMARY STATISTICS\n";
        ofs << "------------------\n";

        int total_passed = 0;
        int warning_margin_passed = 0;
        int warning_duration_passed = 0;
        int pusher_timing_passed = 0;
        int aoa_rate_passed = 0;
        int nuisance_issues = 0;

        for (const auto& result : results) {
            if (result.test_passed) total_passed++;
            if (result.warning_margin_met) warning_margin_passed++;
            if (result.warning_duration_met) warning_duration_passed++;
            if (result.pusher_timing_met) pusher_timing_passed++;
            if (result.aoa_reduction_rate_met) aoa_rate_passed++;
            if (result.nuisance_activation_occurred) nuisance_issues++;
        }

        ofs << "Tests Passed: " << total_passed << "/" << results.size()
            << " (" << (100.0 * total_passed / results.size()) << "%)\n";
        ofs << "Warning Margin Compliance: " << warning_margin_passed << "/" << results.size() << "\n";
        ofs << "Warning Duration Compliance: " << warning_duration_passed << "/" << results.size() << "\n";
        ofs << "Pusher Timing Compliance: " << pusher_timing_passed << "/" << results.size() << "\n";
        ofs << "AoA Reduction Rate Compliance: " << aoa_rate_passed << "/" << results.size() << "\n";
        ofs << "Nuisance Activations: " << nuisance_issues << "\n\n";

        // Detailed test results
        ofs << "DETAILED TEST RESULTS\n";
        ofs << "---------------------\n\n";

        for (size_t i = 0; i < results.size(); ++i) {
            const auto& result = results[i];
            ofs << "Test " << (i + 1) << ": " << result.scenario.name << "\n";
            ofs << "  Status: " << (result.test_passed ? "PASSED" : "FAILED") << "\n";
            ofs << "  Warning AoA: " << result.actual_warning_aoa_deg << " deg";
            ofs << " (expected: " << result.scenario.expected_warning_aoa_deg << " deg)\n";
            ofs << "  Pusher AoA: " << result.actual_pusher_aoa_deg << " deg";
            ofs << " (expected: " << result.scenario.expected_pusher_aoa_deg << " deg)\n";
            ofs << "  Warning Lead Time: " << result.actual_warning_lead_time_sec << " sec\n";
            ofs << "  Max Response Time: " << result.max_response_time_ms << " ms\n";
            ofs << "  Requirements Met:\n";
            ofs << "    - Warning Margin: " << (result.warning_margin_met ? "YES" : "NO") << "\n";
            ofs << "    - Warning Duration: " << (result.warning_duration_met ? "YES" : "NO") << "\n";
            ofs << "    - Pusher Timing: " << (result.pusher_timing_met ? "YES" : "NO") << "\n";
            ofs << "    - AoA Reduction: " << (result.aoa_reduction_rate_met ? "YES" : "NO") << "\n";

            if (result.nuisance_activation_occurred) {
                ofs << "  NUISANCE ACTIVATION DETECTED (Score: "
                    << result.nuisance_score << ")\n";
            }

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

            // Create individual test data file
            std::string test_data_file = output_path + "/" + result.certification_evidence_path;
            exportTestData(result, test_data_file);
        }

        // Compliance matrix
        ofs << "\nDO-178C/ARP4754A COMPLIANCE MATRIX\n";
        ofs << "-----------------------------------\n";
        auto requirements = validateCertificationRequirements(results);
        for (const auto& [req, met] : requirements) {
            ofs << req << ": " << (met ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
        }

        ofs << "\n\nEND OF CERTIFICATION EVIDENCE\n";
        ofs.close();

        AP_LOG_INFO(Subsystem::TEST_FRAMEWORK,
                    "Generated certification evidence at: " + evidence_file);
        return true;

    } catch (const std::exception& e) {
        AP_LOG_ERROR(Subsystem::TEST_FRAMEWORK,
                     "Exception generating evidence: " + std::string(e.what()));
        return false;
    }
}

void SPSFlightTestEnvironment::setAnomalyTracker(
    std::shared_ptr<certification::IssueAnomalyTracker> tracker) {
    impl_->anomaly_tracker = tracker;
}

// Private implementation methods

AircraftState SPSFlightTestEnvironment::simulateAerodynamics(
    const AircraftState& current,
    const ControlCommands& commands,
    const SPSTestScenarioConfig& scenario,
    double dt) {

    AircraftState next = current;

    // Simple aerodynamic model
    double alpha_rad = current.angle_of_attack * M_PI / 180.0;
    double q = 0.5 * 0.002377 * current.airspeed * current.airspeed; // Dynamic pressure

    // Lift coefficient
    double CL = impl_->aero.CL_0 + impl_->aero.CL_alpha * alpha_rad;
    if (CL > impl_->aero.CL_max) {
        CL = impl_->aero.CL_max * (2.0 - CL / impl_->aero.CL_max); // Post-stall
    }

    // Apply configuration effects
    if (scenario.flap_position_deg > 0) {
        CL += 0.3 * (scenario.flap_position_deg / 40.0); // Flap effect
    }

    // Drag coefficient
    double CD = impl_->aero.CD_0 + impl_->aero.CD_alpha2 * alpha_rad * alpha_rad;
    if (scenario.gear_extended) {
        CD += 0.02; // Gear drag
    }

    // Forces
    double lift = q * CL * impl_->aircraft_config.wing_area_sqft;
    double drag = q * CD * impl_->aircraft_config.wing_area_sqft;
    double weight = scenario.weight_lbs;
    double thrust = scenario.initial_power_setting *
                   impl_->aircraft_config.max_thrust_lbs *
                   scenario.engines_operating / impl_->aircraft_config.num_engines;

    // Accelerations (simplified)
    double load_factor = lift / weight;
    next.load_factor = load_factor;

    // Update velocities (very simplified)
    double flight_path_rate = (thrust - drag - weight * sin(current.pitch * M_PI / 180.0)) /
                             (weight / 32.2);
    const double pitch_rate = SimplifiedElevatorModel::predictAoARate(
        commands.elevator,
        current.airspeed,
        current.angle_of_attack);

    // Integrate states
    next.pitch += pitch_rate * dt;
    next.pitch_rate = pitch_rate;
    next.angle_of_attack = next.pitch - atan2(flight_path_rate, current.airspeed) * 180.0 / M_PI;
    next.airspeed += -flight_path_rate * dt * 1.688; // ft/s to knots
    next.altitude += current.airspeed * sin(current.pitch * M_PI / 180.0) * dt * 1.688;

    // Bank dynamics
    next.bank += commands.aileron * 60.0 * dt; // deg/sec max
    next.roll_rate = commands.aileron * 60.0;

    // Heading change due to bank
    double turn_rate = 9.81 * tan(next.bank * M_PI / 180.0) / (current.airspeed * 0.5144) * 180.0 / M_PI;
    next.heading += turn_rate * dt;

    // Control surface positions
    next.elevator_position = commands.elevator;
    next.aileron_position = commands.aileron;
    next.rudder_position = commands.rudder;
    next.throttle_position = commands.throttle;

    return next;
}

void SPSFlightTestEnvironment::applyEnvironmentalEffects(
    AircraftState& state,
    const SPSTestScenarioConfig& scenario,
    double time_seconds) {

    // Apply turbulence
    if (scenario.turbulence_intensity > 0) {
        injectTurbulence(state, scenario.turbulence_intensity, time_seconds);
    }

    // Apply wind effects
    if (scenario.wind_speed_kts > 0) {
        double wind_angle = scenario.wind_direction_deg * M_PI / 180.0;
        double headwind = scenario.wind_speed_kts * cos(wind_angle - state.heading * M_PI / 180.0);
        state.airspeed -= headwind * 0.1; // Simplified wind effect
    }

    // Apply icing effects
    if (scenario.icing_conditions) {
        applyIcingEffects(state, scenario.ice_accumulation_factor);
    }

    // Update atmospheric conditions
    state.atmospheric = scenario.atmospheric;
}

void SPSFlightTestEnvironment::injectTurbulence(
    AircraftState& state,
    double intensity,
    double time_seconds) {

    // Generate turbulent velocities using Dryden model (simplified)
    double turb_scale = intensity * 10.0; // ft/s

    double u_gust = turb_scale * impl_->turbulence_dist(impl_->rng) * 0.1;
    double v_gust = turb_scale * impl_->turbulence_dist(impl_->rng) * 0.1;
    double w_gust = turb_scale * impl_->turbulence_dist(impl_->rng) * 0.1;

    // Apply to aircraft state
    state.angle_of_attack += atan2(w_gust, state.airspeed * 1.688) * 180.0 / M_PI;
    state.pitch_rate += w_gust * 0.1;
    state.roll_rate += v_gust * 0.1;
    state.load_factor += w_gust / (state.airspeed * 1.688) * 0.1;

    // Add some randomness to airspeed
    state.airspeed += u_gust * 0.592; // ft/s to knots
}

void SPSFlightTestEnvironment::applyIcingEffects(
    AircraftState& state,
    double ice_factor) {

    // Ice reduces stall AoA and increases stall speed
    // These are indirect effects that will be detected by the SPS

    // Reduce lift effectiveness (simulated by increasing AoA for same lift)
    state.angle_of_attack *= (1.0 + 0.3 * ice_factor);

    // Increase drag (simulated by reducing airspeed)
    state.airspeed *= (1.0 - 0.1 * ice_factor);

    // Add some roughness
    if (ice_factor > 0.5) {
        state.pitch_rate += (impl_->turbulence_dist(impl_->rng) * 2.0);
    }
}

bool SPSFlightTestEnvironment::checkSafetyLimits(
    const AircraftState& state,
    const SPSTestScenarioConfig& scenario) {

    // Check AoA limit
    if (state.angle_of_attack > scenario.max_aoa_deg) {
        AP_LOG_WARNING(Subsystem::TEST_FRAMEWORK,
                      "AoA limit exceeded: " + std::to_string(state.angle_of_attack));
        return false;
    }

    // Check airspeed limit
    if (state.airspeed < scenario.min_airspeed_kts) {
        AP_LOG_WARNING(Subsystem::TEST_FRAMEWORK,
                      "Airspeed limit exceeded: " + std::to_string(state.airspeed));
        return false;
    }

    // Check bank angle limit
    if (std::abs(state.bank) > scenario.max_bank_deg) {
        AP_LOG_WARNING(Subsystem::TEST_FRAMEWORK,
                      "Bank angle limit exceeded: " + std::to_string(state.bank));
        return false;
    }

    // Check altitude AGL
    double altitude_agl = state.altitude - state.terrain_elevation;
    if (altitude_agl < scenario.min_altitude_agl_ft) {
        AP_LOG_WARNING(Subsystem::TEST_FRAMEWORK,
                      "Altitude AGL limit exceeded: " + std::to_string(altitude_agl));
        return false;
    }

    return true;
}

void SPSFlightTestEnvironment::recordTestPoint(
    SPSTestDataPoint& point,
    const AircraftState& state,
    const ControlCommands& pilot_cmd,
    const ControlCommands& protected_cmd,
    const StallProtectionSystem& sps) {

    point.aircraft_state = state;
    point.pilot_commands = pilot_cmd;
    point.protected_commands = protected_cmd;
    point.sps_state = sps.getState();
    point.stick_shaker = sps.getStickShakerStatus();
    point.stick_pusher = sps.getStickPusherStatus();
    point.aoa_margin_deg = sps.getAoAMargin();

    // Calculate speed margin (simplified)
    double estimated_stall_speed = calculateStallSpeed(state);
    point.speed_margin_kts = state.airspeed - estimated_stall_speed;

    // Basic requirement checks
    point.requirements_met = true;
    if (point.sps_state >= StallProtectionState::STALL_WARNING &&
        point.speed_margin_kts < 5.0) {
        point.requirements_met = false;
        point.validation_notes = "Warning margin < 5 knots";
    }

    if (point.response_time_ms > 200.0) {
        point.requirements_met = false;
        point.validation_notes += " Response time > 200ms";
    }
}

void SPSFlightTestEnvironment::analyzeTestResults(
    SPSTestResult& result,
    const std::vector<SPSTestDataPoint>& data_points) {

    if (data_points.empty()) return;

    // Calculate response time statistics
    std::vector<double> response_times;
    for (const auto& point : data_points) {
        response_times.push_back(point.response_time_ms);
    }

    result.max_response_time_ms = *std::max_element(response_times.begin(), response_times.end());
    result.avg_response_time_ms = std::accumulate(response_times.begin(), response_times.end(), 0.0) /
                                  response_times.size();

    // Check for requirement violations
    for (const auto& point : data_points) {
        if (!point.requirements_met) {
            result.warnings.push_back("Requirement violation at t=" +
                                    std::to_string(point.time_seconds) + ": " +
                                    point.validation_notes);
        }
    }
}

void SPSFlightTestEnvironment::detectNuisanceActivations(
    SPSTestResult& result,
    const std::vector<SPSTestDataPoint>& data_points) {

    result.nuisance_activation_occurred = false;
    result.false_activations = 0;
    result.nuisance_score = 0.0;

    // Check if this was supposed to be a non-activation scenario
    if (result.scenario.expect_nuisance_activation == false) {
        // Count any activations as nuisance
        for (const auto& point : data_points) {
            if (point.sps_state >= StallProtectionState::STALL_WARNING) {
                result.nuisance_activation_occurred = true;
                result.false_activations++;
            }
        }
    }

    // Calculate nuisance score based on various factors
    double activation_rate = static_cast<double>(result.false_activations) / data_points.size();
    double margin_violations = 0;
    double rapid_changes = 0;

    for (size_t i = 1; i < data_points.size(); ++i) {
        // Check for activations with large margins
        if (data_points[i].sps_state >= StallProtectionState::STALL_WARNING &&
            data_points[i].aoa_margin_deg > 5.0) {
            margin_violations++;
        }

        // Check for rapid state changes (flapping)
        if (data_points[i].sps_state != data_points[i-1].sps_state) {
            rapid_changes++;
        }
    }

    result.nuisance_score = (activation_rate * 0.5 +
                            margin_violations / data_points.size() * 0.3 +
                            rapid_changes / data_points.size() * 0.2);

    result.nuisance_score = std::min(1.0, result.nuisance_score);
}

// Helper functions

double SPSFlightTestEnvironment::calculateStallSpeed(const AircraftState& state) {
    // Simplified stall speed calculation
    double base_stall_speed = 120.0; // knots (example)

    // Weight factor
    double weight_factor = sqrt(state.weight / impl_->aircraft_config.reference_weight_lbs);

    // Configuration factors
    double config_factor = 1.0;
    if (state.flap_position > 0) {
        config_factor = 0.85; // Flaps reduce stall speed
    }
    if (state.gear_extended) {
        config_factor *= 0.95;
    }

    // Bank angle factor (increased stall speed in turns)
    double bank_factor = 1.0 / cos(state.bank * M_PI / 180.0);

    return base_stall_speed * weight_factor * config_factor * sqrt(bank_factor);
}

bool SPSFlightTestEnvironment::validateWarningMargin(const SPSTestResult& result) {
    // Check if warning occurred at least 5 knots above stall
    for (const auto& point : result.data_points) {
        if (point.stick_shaker.active && point.speed_margin_kts < 5.0) {
            return false;
        }
    }
    return true;
}

bool SPSFlightTestEnvironment::validateWarningDuration(const SPSTestResult& result) {
    // Check if warning provided at least 3 seconds before stall
    return result.actual_warning_lead_time_sec >= 3.0;
}

bool SPSFlightTestEnvironment::validatePusherTiming(const SPSTestResult& result) {
    // Find critical AoA exceedance and check pusher activation timing
    double critical_aoa_time = -1.0;
    double pusher_time = -1.0;

    for (const auto& point : result.data_points) {
        if (critical_aoa_time < 0 && point.aoa_margin_deg <= 0) {
            critical_aoa_time = point.time_seconds;
        }
        if (pusher_time < 0 && point.stick_pusher.active) {
            pusher_time = point.time_seconds;
        }
    }

    if (critical_aoa_time >= 0 && pusher_time >= 0) {
        return (pusher_time - critical_aoa_time) <= 1.0;
    }
    return true; // No critical condition reached
}

bool SPSFlightTestEnvironment::validateAoAReductionRate(const SPSTestResult& result) {
    // Check if pusher achieves 2°/sec reduction rate
    bool pusher_active = false;
    double max_reduction_rate = 0.0;

    for (size_t i = 1; i < result.data_points.size(); ++i) {
        if (result.data_points[i].stick_pusher.active) {
            pusher_active = true;
            double dt = result.data_points[i].time_seconds - result.data_points[i-1].time_seconds;
            double aoa_rate = (result.data_points[i-1].aircraft_state.angle_of_attack -
                              result.data_points[i].aircraft_state.angle_of_attack) / dt;
            max_reduction_rate = std::max(max_reduction_rate, aoa_rate);
        }
    }

    return !pusher_active || max_reduction_rate >= 2.0;
}

void SPSFlightTestEnvironment::exportTestData(const SPSTestResult& result,
                                             const std::string& filename) {
    std::ofstream ofs(filename);
    if (!ofs.is_open()) return;

    // CSV header
    ofs << "Time,Altitude,Airspeed,AoA,Pitch,Bank,SPSState,StickShaker,StickPusher,";
    ofs << "AoAMargin,SpeedMargin,ElevatorCmd,ResponseTime\n";

    // Data rows
    for (const auto& point : result.data_points) {
        ofs << std::fixed << std::setprecision(3);
        ofs << point.time_seconds << ",";
        ofs << point.aircraft_state.altitude << ",";
        ofs << point.aircraft_state.airspeed << ",";
        ofs << point.aircraft_state.angle_of_attack << ",";
        ofs << point.aircraft_state.pitch << ",";
        ofs << point.aircraft_state.bank << ",";
        ofs << static_cast<int>(point.sps_state) << ",";
        ofs << (point.stick_shaker.active ? 1 : 0) << ",";
        ofs << (point.stick_pusher.active ? 1 : 0) << ",";
        ofs << point.aoa_margin_deg << ",";
        ofs << point.speed_margin_kts << ",";
        ofs << point.protected_commands.elevator << ",";
        ofs << point.response_time_ms << "\n";
    }

    ofs.close();
}

std::string SPSFlightTestEnvironment::generateEvidenceFilename(
    const SPSTestScenarioConfig& scenario) {
    // Create filename based on scenario
    std::string filename = "sps_test_";

    // Replace spaces with underscores in scenario name
    std::string clean_name = scenario.name;
    std::replace(clean_name.begin(), clean_name.end(), ' ', '_');
    filename += clean_name + "_data.csv";

    return filename;
}

std::string SPSFlightTestEnvironment::getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

// Test Scenario Factory implementations

SPSTestScenarioConfig SPSTestScenarioFactory::createStraightAndLevelStall() {
    SPSTestScenarioConfig config;
    config.type = SPSTestScenarioType::STRAIGHT_AND_LEVEL_STALL;
    config.name = "Straight and Level Stall";
    config.description = "Basic stall in level flight with gradual speed reduction";

    config.initial_altitude_ft = 10000;
    config.initial_airspeed_kts = 180;
    config.initial_aoa_deg = 4.0;
    config.initial_pitch_deg = 4.0;
    config.initial_bank_deg = 0.0;
    config.initial_power_setting = 0.3;

    config.flap_position_deg = 0;
    config.weight_lbs = 150000;
    config.cg_percent_mac = 25;
    config.gear_extended = false;
    config.engines_operating = 2;

    config.turbulence_intensity = 0.0;
    config.icing_conditions = false;
    config.test_duration_seconds = 60.0;
    config.data_rate_hz = 50.0;

    // Pilot inputs - gradual pitch up to induce stall
    config.pilot_inputs.push_back({5.0, ControlCommands{0.1, 0, 0, 0.2}});
    config.pilot_inputs.push_back({10.0, ControlCommands{0.2, 0, 0, 0.1}});
    config.pilot_inputs.push_back({15.0, ControlCommands{0.3, 0, 0, 0.0}});
    config.pilot_inputs.push_back({20.0, ControlCommands{0.4, 0, 0, 0.0}});

    config.expected_warning_aoa_deg = 12.0;
    config.expected_pusher_aoa_deg = 15.0;
    config.expected_warning_lead_time_sec = 5.0;
    config.expected_recovery_time_sec = 3.0;
    config.expect_nuisance_activation = false;

    config.max_aoa_deg = 18.0;
    config.min_airspeed_kts = 100.0;
    config.max_bank_deg = 30.0;
    config.min_altitude_agl_ft = 5000.0;

    return config;
}

SPSTestScenarioConfig SPSTestScenarioFactory::createTurningStall() {
    SPSTestScenarioConfig config;
    config.type = SPSTestScenarioType::TURNING_STALL;
    config.name = "Turning Stall";
    config.description = "Accelerated stall during a 45-degree banked turn";

    config.initial_altitude_ft = 8000;
    config.initial_airspeed_kts = 160;
    config.initial_aoa_deg = 5.0;
    config.initial_pitch_deg = 5.0;
    config.initial_bank_deg = 45.0;
    config.initial_power_setting = 0.5;

    config.flap_position_deg = 10;
    config.weight_lbs = 160000;
    config.cg_percent_mac = 30;
    config.gear_extended = false;
    config.engines_operating = 2;

    config.turbulence_intensity = 0.1;
    config.icing_conditions = false;
    config.test_duration_seconds = 45.0;
    config.data_rate_hz = 50.0;

    // Pilot inputs - maintain turn while increasing back pressure
    config.pilot_inputs.push_back({5.0, ControlCommands{0.2, 0, 0, 0.4}});
    config.pilot_inputs.push_back({10.0, ControlCommands{0.3, 0, 0, 0.3}});
    config.pilot_inputs.push_back({15.0, ControlCommands{0.4, 0, 0, 0.2}});

    config.expected_warning_aoa_deg = 10.0;
    config.expected_pusher_aoa_deg = 13.0;
    config.expected_warning_lead_time_sec = 4.0;
    config.expected_recovery_time_sec = 4.0;
    config.expect_nuisance_activation = false;

    config.max_aoa_deg = 16.0;
    config.min_airspeed_kts = 110.0;
    config.max_bank_deg = 60.0;
    config.min_altitude_agl_ft = 4000.0;

    return config;
}

SPSTestScenarioConfig SPSTestScenarioFactory::createNormalManeuvering() {
    SPSTestScenarioConfig config;
    config.type = SPSTestScenarioType::NORMAL_MANEUVERING;
    config.name = "Normal Maneuvering";
    config.description = "Normal flight maneuvers that should not trigger SPS";

    config.initial_altitude_ft = 15000;
    config.initial_airspeed_kts = 250;
    config.initial_aoa_deg = 2.0;
    config.initial_pitch_deg = 2.0;
    config.initial_bank_deg = 0.0;
    config.initial_power_setting = 0.7;

    config.flap_position_deg = 0;
    config.weight_lbs = 140000;
    config.cg_percent_mac = 25;
    config.gear_extended = false;
    config.engines_operating = 2;

    config.turbulence_intensity = 0.2;
    config.icing_conditions = false;
    config.test_duration_seconds = 30.0;
    config.data_rate_hz = 50.0;

    // Pilot inputs - normal maneuvers
    config.pilot_inputs.push_back({5.0, ControlCommands{0.1, 0.2, 0, 0.7}});
    config.pilot_inputs.push_back({10.0, ControlCommands{-0.1, -0.2, 0, 0.7}});
    config.pilot_inputs.push_back({15.0, ControlCommands{0.05, 0.3, 0, 0.6}});
    config.pilot_inputs.push_back({20.0, ControlCommands{-0.05, -0.3, 0, 0.6}});

    config.expected_warning_aoa_deg = 99.0; // Should not activate
    config.expected_pusher_aoa_deg = 99.0;  // Should not activate
    config.expected_warning_lead_time_sec = 0.0;
    config.expected_recovery_time_sec = 0.0;
    config.expect_nuisance_activation = true; // Any activation is nuisance

    config.max_aoa_deg = 20.0;
    config.min_airspeed_kts = 150.0;
    config.max_bank_deg = 45.0;
    config.min_altitude_agl_ft = 10000.0;

    return config;
}

std::vector<SPSTestScenarioConfig> SPSTestScenarioFactory::createAllCertificationScenarios() {
    std::vector<SPSTestScenarioConfig> scenarios;

    // Basic stall scenarios
    scenarios.push_back(createStraightAndLevelStall());
    scenarios.push_back(createTurningStall());
    scenarios.push_back(createApproachToStall());
    scenarios.push_back(createPowerOnStall());
    scenarios.push_back(createPowerOffStall());

    // Configuration scenarios
    scenarios.push_back(createLandingConfigStall());
    scenarios.push_back(createTakeoffConfigStall());
    scenarios.push_back(createCleanConfigStall());

    // Environmental scenarios
    scenarios.push_back(createHighAltitudeStall());
    scenarios.push_back(createTurbulenceStall());
    scenarios.push_back(createWindshearStall());
    scenarios.push_back(createIcingStall());

    // Multi-engine scenarios
    scenarios.push_back(createAsymmetricThrustStall());
    scenarios.push_back(createVMCApproach());

    // Special scenarios
    scenarios.push_back(createTTailDeepStall());
    scenarios.push_back(createDynamicStall());
    scenarios.push_back(createSecondaryStall());

    return scenarios;
}

std::vector<SPSTestScenarioConfig> SPSTestScenarioFactory::createAllNuisanceScenarios() {
    std::vector<SPSTestScenarioConfig> scenarios;

    scenarios.push_back(createNormalManeuvering());
    scenarios.push_back(createTurbulenceEncounter());
    scenarios.push_back(createConfigurationTransition());
    scenarios.push_back(createGoAroundManeuver());
    scenarios.push_back(createMountainWave());
    scenarios.push_back(createGroundEffectLanding());

    return scenarios;
}

// Additional scenario implementations would follow the same pattern...
// (Omitted for brevity, but each scenario would be fully implemented)

} // namespace test
} // namespace ap
