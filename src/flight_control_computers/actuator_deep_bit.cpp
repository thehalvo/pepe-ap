#include "actuator_deep_bit.h"
#include "logger.h"
#include "certification.h"
#include "performance_metrics.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <thread>
#include <utility>
#include <set>

namespace ap {

std::atomic<uint64_t> ActuatorDeepBIT::report_id_counter_{0};

ActuatorBITConfig ActuatorBITConfig::getDefaultConfig() {
    return ActuatorBITConfig{};
}

ActuatorBITConfig ActuatorBITConfig::getDAL_A_Config() {
    ActuatorBITConfig config;
    config.position_tolerance_deg = 0.3;
    config.max_hysteresis_deg = 0.1;
    config.max_deadband_deg = 0.05;
    config.position_test_points = 20;
    config.rate_tolerance_percent = 3.0;
    config.max_settling_time_ms = 50.0;
    config.max_sensor_noise_percent = 0.5;
    config.max_sensor_latency_ms = 5.0;
    config.min_sample_rate_hz = 100.0;
    config.max_comm_latency_ms = 2.0;
    config.max_comm_jitter_ms = 0.5;
    config.max_packet_loss_percent = 0.01;
    config.comm_test_packets = 1000;
    config.max_switchover_time_ms = 50.0;
    config.max_position_discontinuity_deg = 1.0;
    config.max_failure_detection_time_ms = 100.0;
    return config;
}

ActuatorBITConfig ActuatorBITConfig::getPOSTConfig() {
    ActuatorBITConfig config;
    config.enable_position_accuracy = true;
    config.enable_slew_rate = true;
    config.enable_force_limits = false;
    config.enable_feedback_sensors = true;
    config.enable_comm_latency = true;
    config.enable_redundancy_switchover = false;
    config.enable_failure_mode = false;
    config.enable_environmental_limits = true;
    config.position_test_points = 5;
    config.comm_test_packets = 20;
    return config;
}

ActuatorDeepBIT::ActuatorDeepBIT(const ActuatorBITConfig& config)
    : config_(config)
    , initialized_(false) {
}

StatusCode ActuatorDeepBIT::initialize() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Initialize actuator deep BIT system");
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Initializing Actuator Deep BIT system");

    initialized_ = true;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Actuator Deep BIT system initialized successfully");
    return StatusCode::OK;
}

void ActuatorDeepBIT::setActuatorManager(
    std::shared_ptr<ControlSurfaceActuatorManager> actuator_manager) {
    setActuatorManagers({std::move(actuator_manager)});
}

void ActuatorDeepBIT::setActuatorManagers(
    std::vector<std::shared_ptr<ControlSurfaceActuatorManager>> managers) {
    std::set<const ControlSurfaceActuatorManager*> seen;
    std::vector<std::shared_ptr<ControlSurfaceActuatorManager>> unique_managers;
    unique_managers.reserve(managers.size());
    for (auto& manager : managers) {
        if (manager && !seen.insert(manager.get()).second) continue;
        unique_managers.push_back(std::move(manager));
    }
    actuator_managers_ = std::move(unique_managers);
}

std::string ActuatorDeepBIT::managerPrefix(size_t index) const {
    return actuator_managers_.size() > 1 ? "FCC" + std::to_string(index) + "/" : "";
}

void ActuatorDeepBIT::recordFailure(const std::string& id, const std::string& detail) {
    ActuatorTestResult result;
    result.test_name = "Actuator test execution";
    result.test_category = "Actuator BIT";
    result.actuator_id = id;
    result.status = ActuatorBITStatus::FAIL;
    result.failure_detail = detail;
    result.timestamp = std::chrono::steady_clock::now();
    result.requirement_trace = "DR-FCC-06";
    recordTestResult(result);
}

void ActuatorDeepBIT::recordDeviceStatus(const std::string& id, ActuatorBITStatus status) {
    last_report_.actuator_status_summary[id] = status;
    ++last_report_.actuators_tested;
    if (status == ActuatorBITStatus::PASS) {
        ++last_report_.actuators_passed;
    } else {
        ++last_report_.actuators_failed;
    }
}

bool ActuatorDeepBIT::checkActivePaths(bool continuous) {
    if (actuator_managers_.empty() && actuator_interfaces_.empty()) {
        recordFailure("manager", "No actuator devices are configured");
        return false;
    }

    // Only another installed device on the same surface can supply redundancy.
    std::set<ControlSurfaceType> available;
    std::vector<std::pair<ControlSurfaceType, ActuatorTestResult>> checks;
    std::set<const ActuatorInterface*> devices;
    std::set<std::string> identifiers;
    bool inventory_valid = true;
    for (size_t i = 0; i < actuator_managers_.size(); ++i) {
        const auto& manager = actuator_managers_[i];
        const auto prefix = managerPrefix(i);
        std::vector<ActuatorInventoryEntry> inventory;
        std::vector<ActuatorPathStatus> paths;
        try {
            if (manager) {
                inventory = continuous ? manager->getConfiguredActuatorInventory()
                                       : manager->performSelfTests();
                paths = manager->inspectActuatorPaths();
            }
        } catch (...) {
            inventory_valid = false;
            recordFailure(prefix + "manager", "Unable to read actuator inventory or feedback");
            continue;
        }
        if (inventory.empty()) {
            inventory_valid = false;
            recordFailure(prefix + "manager", "No devices available from the configured actuator manager");
            continue;
        }

        for (const auto& device : inventory) {
            ActuatorTestResult result;
            result.actuator_id = prefix + device.actuator_id;
            result.test_category = "Installed actuator";
            result.test_name = continuous ? "Active actuator path" : "Actuator self test and feedback";
            result.requirement_trace = "DR-FCC-06 IR-FCC-02 SR-FCC-05";
            result.timestamp = std::chrono::steady_clock::now();
            result.expected_value = 1.0;
            const auto path = std::find_if(paths.begin(), paths.end(), [&](const auto& entry) {
                return entry.surface == device.surface && entry.actuator_id == device.actuator_id;
            });
            const bool registered_for_bench = std::any_of(
                actuator_interfaces_.begin(), actuator_interfaces_.end(), [&](const auto& entry) {
                    return entry.first == result.actuator_id || entry.first == device.actuator_id ||
                           entry.second.get() == device.actuator.get();
                });
            if (!device.identity_valid || registered_for_bench ||
                !identifiers.insert(result.actuator_id).second ||
                !devices.insert(device.actuator.get()).second) {
                inventory_valid = false;
                result.status = ActuatorBITStatus::FAIL;
                result.failure_detail = "Invalid or duplicate actuator registration";
            } else if (!continuous && device.self_test_status != StatusCode::OK) {
                result.failure_detail = "Actuator self test failed";
            } else if (path == paths.end() || !path->operational || path->health != ActuatorHealth::HEALTHY) {
                result.failure_detail = "Actuator feedback missing or unhealthy";
            } else {
                available.insert(device.surface);
                result.measured_value = 1.0;
                result.within_tolerance = true;
                result.status = ActuatorBITStatus::PASS;
            }
            checks.emplace_back(device.surface, std::move(result));
        }
    }
    for (auto& [surface, result] : checks) {
        if (result.status == ActuatorBITStatus::NOT_EXECUTED) {
            result.status = available.count(surface) ? ActuatorBITStatus::DEGRADED : ActuatorBITStatus::FAIL;
        }
        recordDeviceStatus(result.actuator_id, result.status);
        recordTestResult(result);
    }
    return inventory_valid;
}

void ActuatorDeepBIT::addActuatorInterface(
    std::shared_ptr<ActuatorInterface> actuator,
    ControlSurfaceType surface_type) {

    if (!actuator) return;

    std::string id;
    try {
        id = actuator->getConfig().actuator_id;
    } catch (...) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Cannot register bench actuator with unreadable identity");
        return;
    }
    if (id.empty()) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Cannot register bench actuator without an identifier");
        return;
    }

    actuator_interfaces_[id] = actuator;
    actuator_surface_types_[id] = surface_type;

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Added actuator " + id + " for BIT testing");
}

std::shared_ptr<ActuatorInterface> ActuatorDeepBIT::findActuator(
    const std::string& actuator_id) {

    auto it = actuator_interfaces_.find(actuator_id);
    if (it != actuator_interfaces_.end()) {
        return it->second;
    }
    return nullptr;
}

ControlSurfaceType ActuatorDeepBIT::getSurfaceType(
    const std::string& actuator_id) const {

    auto it = actuator_surface_types_.find(actuator_id);
    if (it != actuator_surface_types_.end()) {
        return it->second;
    }
    return ControlSurfaceType::CUSTOM;
}

std::vector<std::string> ActuatorDeepBIT::getRegisteredActuatorIds() const {
    std::set<std::string> registered_ids;
    for (size_t i = 0; i < actuator_managers_.size(); ++i) {
        const auto& manager = actuator_managers_[i];
        if (!manager) continue;
        const auto prefix = managerPrefix(i);
        for (const auto& entry : manager->getConfiguredActuatorInventory()) {
            registered_ids.insert(prefix + entry.actuator_id);
        }
    }
    for (const auto& [id, actuator] : actuator_interfaces_) {
        if (actuator) registered_ids.insert(id);
    }
    return {registered_ids.begin(), registered_ids.end()};
}

void ActuatorDeepBIT::calculatePositionStats(
    const std::vector<double>& commanded,
    const std::vector<double>& actual,
    PositionAccuracyResult& result) {

    if (commanded.size() != actual.size() || commanded.empty()) {
        return;
    }

    std::vector<double> errors;
    double sum_error = 0.0;
    double sum_sq_error = 0.0;

    for (size_t i = 0; i < commanded.size(); ++i) {
        double error = std::abs(actual[i] - commanded[i]);
        errors.push_back(error);
        sum_error += error;
        sum_sq_error += error * error;
    }

    result.max_error_deg = *std::max_element(errors.begin(), errors.end());
    result.mean_error_deg = sum_error / errors.size();
    result.rms_error_deg = std::sqrt(sum_sq_error / errors.size());

    result.commanded_positions = commanded;
    result.actual_positions = actual;
}

std::tuple<double, double, double> ActuatorDeepBIT::calculateTimingStats(
    const std::vector<double>& latencies) const {

    if (latencies.empty()) {
        return {0.0, 0.0, 0.0};
    }

    double sum = std::accumulate(latencies.begin(), latencies.end(), 0.0);
    double mean = sum / latencies.size();

    double max_val = *std::max_element(latencies.begin(), latencies.end());

    double sq_sum = 0.0;
    for (double lat : latencies) {
        sq_sum += (lat - mean) * (lat - mean);
    }
    double std_dev = std::sqrt(sq_sum / latencies.size());

    return {mean, max_val, std_dev};
}

void ActuatorDeepBIT::recordTestResult(const ActuatorTestResult& result) {
    last_report_.all_results.push_back(result);
    last_report_.total_tests++;

    switch (result.status) {
        case ActuatorBITStatus::PASS:
            last_report_.passed_tests++;
            break;
        case ActuatorBITStatus::FAIL:
            last_report_.failed_tests++;
            break;
        case ActuatorBITStatus::WARNING:
        case ActuatorBITStatus::DEGRADED:
            last_report_.warning_tests++;
            break;
        default:
            break;
    }
}

PositionAccuracyResult ActuatorDeepBIT::executePositionSweep(
    std::shared_ptr<ActuatorInterface> actuator,
    ControlSurfaceType surface_type) {

    PositionAccuracyResult result;
    result.actuator_id = actuator->getConfig().actuator_id;
    result.surface_type = surface_type;
    result.position_tolerance = config_.position_tolerance_deg;

    const ActuatorConfig& config = actuator->getConfig();
    double range = config.max_position - config.min_position;
    double step = range / (config_.position_test_points - 1);

    std::vector<double> commanded, actual;

    for (size_t i = 0; i < config_.position_test_points; ++i) {
        double target = config.min_position + step * i;
        commanded.push_back(target);

        ActuatorCommand cmd;
        cmd.position = target;
        cmd.engage = true;
        cmd.timestamp = std::chrono::steady_clock::now();

        actuator->sendCommand(cmd);

        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        ActuatorStatus status;
        actuator->getStatus(status);
        actual.push_back(status.actual_position);
    }

    for (int i = static_cast<int>(config_.position_test_points) - 1; i >= 0; --i) {
        double target = config.min_position + step * i;
        commanded.push_back(target);

        ActuatorCommand cmd;
        cmd.position = target;
        cmd.engage = true;
        cmd.timestamp = std::chrono::steady_clock::now();

        actuator->sendCommand(cmd);

        std::this_thread::sleep_for(std::chrono::milliseconds(50));

        ActuatorStatus status;
        actuator->getStatus(status);
        actual.push_back(status.actual_position);
    }

    calculatePositionStats(commanded, actual, result);

    size_t n = config_.position_test_points;
    if (actual.size() >= 2 * n) {
        double max_hysteresis = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double forward = actual[i];
            double reverse = actual[2 * n - 1 - i];
            double hysteresis = std::abs(forward - reverse);
            max_hysteresis = std::max(max_hysteresis, hysteresis);
        }
        result.hysteresis_deg = max_hysteresis;
    }

    ActuatorCommand neutral_cmd;
    neutral_cmd.position = 0.0;
    neutral_cmd.engage = true;
    neutral_cmd.timestamp = std::chrono::steady_clock::now();

    double small_step = 0.05;
    for (int dir = -1; dir <= 1; dir += 2) {
        for (int i = 1; i <= 10; ++i) {
            neutral_cmd.position = dir * small_step * i;
            actuator->sendCommand(neutral_cmd);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));

            ActuatorStatus status;
            actuator->getStatus(status);

            if (std::abs(status.actual_position) > 0.01) {
                result.deadband_deg = std::abs(neutral_cmd.position);
                break;
            }
        }
    }

    result.meets_position_spec =
        result.max_error_deg <= config_.position_tolerance_deg &&
        result.hysteresis_deg <= config_.max_hysteresis_deg &&
        result.deadband_deg <= config_.max_deadband_deg;

    result.status = result.meets_position_spec ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    return result;
}

SlewRateResult ActuatorDeepBIT::executeRateStepResponse(
    std::shared_ptr<ActuatorInterface> actuator,
    ControlSurfaceType surface_type) {

    SlewRateResult result;
    result.actuator_id = actuator->getConfig().actuator_id;
    result.surface_type = surface_type;

    const ActuatorConfig& config = actuator->getConfig();
    result.max_rate_spec_deg_sec = config.max_rate;

    ActuatorCommand start_cmd;
    start_cmd.position = config.min_position;
    start_cmd.engage = true;
    actuator->sendCommand(start_cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    ActuatorCommand end_cmd;
    end_cmd.position = config.max_position;
    end_cmd.engage = true;

    auto start_time = std::chrono::steady_clock::now();
    actuator->sendCommand(end_cmd);

    std::vector<double> positions;
    std::vector<double> times;

    bool reached_target = false;
    double target_threshold = config.max_position - 0.5;

    for (int i = 0; i < 100 && !reached_target; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        ActuatorStatus status;
        actuator->getStatus(status);

        auto now = std::chrono::steady_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(now - start_time).count();

        positions.push_back(status.actual_position);
        times.push_back(elapsed_ms);

        if (status.actual_position >= target_threshold) {
            reached_target = true;
            result.settling_time_ms = elapsed_ms;
        }
    }

    if (positions.size() >= 2) {
        std::vector<double> rates;
        for (size_t i = 1; i < positions.size(); ++i) {
            double dt_sec = (times[i] - times[i - 1]) / 1000.0;
            if (dt_sec > 0) {
                double rate = (positions[i] - positions[i - 1]) / dt_sec;
                rates.push_back(std::abs(rate));
            }
        }

        if (!rates.empty()) {
            result.achieved_rate_deg_sec = *std::max_element(rates.begin(), rates.end());
        }

        if (positions.size() >= 3) {
            std::vector<double> accels;
            for (size_t i = 2; i < positions.size(); ++i) {
                double dt_sec = (times[i] - times[i - 1]) / 1000.0;
                if (dt_sec > 0 && i < rates.size()) {
                    double accel = (rates[i - 1] - rates[i - 2]) / dt_sec;
                    accels.push_back(accel);
                }
            }
            if (!accels.empty()) {
                result.acceleration_deg_sec2 = *std::max_element(accels.begin(), accels.end());
                result.deceleration_deg_sec2 = std::abs(*std::min_element(accels.begin(), accels.end()));
            }
        }
    }

    double rate_margin = config_.rate_tolerance_percent / 100.0;
    result.rate_limited_correctly =
        result.achieved_rate_deg_sec <= config.max_rate * (1.0 + rate_margin);

    result.meets_rate_spec =
        result.rate_limited_correctly &&
        result.settling_time_ms <= config_.max_settling_time_ms;

    result.status = result.meets_rate_spec ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    return result;
}

CommLatencyResult ActuatorDeepBIT::measureCommLatency(
    std::shared_ptr<ActuatorInterface> actuator,
    size_t num_samples) {

    CommLatencyResult result;
    result.actuator_id = actuator->getConfig().actuator_id;
    result.bus_type = actuator->getConfig().bus_type;
    result.max_latency_spec_ms = config_.max_comm_latency_ms;
    result.max_jitter_spec_ms = config_.max_comm_jitter_ms;
    result.max_loss_spec_percent = config_.max_packet_loss_percent;

    std::vector<double> command_latencies;
    std::vector<double> feedback_latencies;
    std::vector<double> round_trip_latencies;

    size_t packets_received = 0;

    ActuatorCommand cmd;
    cmd.engage = true;

    for (size_t i = 0; i < num_samples; ++i) {
        cmd.position = (i % 2 == 0) ? 1.0 : -1.0;

        auto send_time = std::chrono::steady_clock::now();
        StatusCode status = actuator->sendCommand(cmd);
        auto cmd_sent_time = std::chrono::steady_clock::now();

        double cmd_latency = std::chrono::duration<double, std::milli>(
            cmd_sent_time - send_time).count();
        command_latencies.push_back(cmd_latency);

        if (status == StatusCode::OK) {
            ActuatorStatus fb_status;
            StatusCode fb_result = actuator->getStatus(fb_status);
            auto fb_time = std::chrono::steady_clock::now();

            if (fb_result == StatusCode::OK) {
                packets_received++;

                double fb_latency = std::chrono::duration<double, std::milli>(
                    fb_time - cmd_sent_time).count();
                feedback_latencies.push_back(fb_latency);

                double rt_latency = std::chrono::duration<double, std::milli>(
                    fb_time - send_time).count();
                round_trip_latencies.push_back(rt_latency);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    result.packets_sent = num_samples;
    result.packets_received = packets_received;
    result.packets_lost = num_samples - packets_received;
    result.packet_loss_percent = (100.0 * result.packets_lost) / num_samples;

    if (!command_latencies.empty()) {
        auto [mean, max_val, std_dev] = calculateTimingStats(command_latencies);
        result.command_latency_ms = mean;
    }

    if (!feedback_latencies.empty()) {
        auto [mean, max_val, std_dev] = calculateTimingStats(feedback_latencies);
        result.feedback_latency_ms = mean;
    }

    if (!round_trip_latencies.empty()) {
        auto [mean, max_val, std_dev] = calculateTimingStats(round_trip_latencies);
        result.round_trip_latency_ms = mean;
        result.jitter_ms = std_dev;
    }

    result.latency_ok = result.round_trip_latency_ms <= config_.max_comm_latency_ms;
    result.jitter_ok = result.jitter_ms <= config_.max_comm_jitter_ms;
    result.reliability_ok = result.packet_loss_percent <= config_.max_packet_loss_percent;

    result.status = (result.latency_ok && result.jitter_ok && result.reliability_ok) ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    return result;
}

PositionAccuracyResult ActuatorDeepBIT::testPositionAccuracy(
    const std::string& actuator_id) {

    AP_REQUIREMENT_TRACE("PR-FCC-07", "Test position accuracy for " + actuator_id);

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        PositionAccuracyResult result;
        result.actuator_id = actuator_id;
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    ControlSurfaceType surface_type = getSurfaceType(actuator_id);
    PositionAccuracyResult result = executePositionSweep(actuator, surface_type);

    last_report_.position_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_position_accuracy";
    test_result.test_category = "PositionAccuracy";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.max_error_deg;
    test_result.expected_value = config_.position_tolerance_deg;
    test_result.within_tolerance = result.meets_position_spec;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "PR-FCC-07";
    test_result.description = "Max error: " + std::to_string(result.max_error_deg) +
                              " deg, Hysteresis: " + std::to_string(result.hysteresis_deg) + " deg";
    recordTestResult(test_result);

    return result;
}

SlewRateResult ActuatorDeepBIT::testSlewRate(const std::string& actuator_id) {
    AP_REQUIREMENT_TRACE("FR-FCC-03", "Test slew rate for " + actuator_id);

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        SlewRateResult result;
        result.actuator_id = actuator_id;
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    ControlSurfaceType surface_type = getSurfaceType(actuator_id);
    SlewRateResult result = executeRateStepResponse(actuator, surface_type);

    last_report_.slew_rate_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_slew_rate";
    test_result.test_category = "SlewRate";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.achieved_rate_deg_sec;
    test_result.expected_value = result.max_rate_spec_deg_sec;
    test_result.within_tolerance = result.meets_rate_spec;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-03";
    recordTestResult(test_result);

    return result;
}

ForceLimitResult ActuatorDeepBIT::testForceLimits(const std::string& actuator_id) {
    AP_REQUIREMENT_TRACE("FR-FCC-07", "Test force limits for " + actuator_id);

    ForceLimitResult result;
    result.actuator_id = actuator_id;

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    result.surface_type = getSurfaceType(actuator_id);

    const ActuatorConfig& config = actuator->getConfig();
    result.force_limit_spec = config.max_force;
    result.current_limit = config.max_current_amps;

    std::vector<double> forces = {0.2, 0.4, 0.6, 0.8, 1.0, 1.2};
    double max_achieved_force = 0.0;
    double current_at_max = 0.0;

    for (double force : forces) {
        ActuatorCommand cmd;
        cmd.force = force;
        cmd.engage = true;
        cmd.timestamp = std::chrono::steady_clock::now();

        actuator->sendCommand(cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        ActuatorStatus status;
        actuator->getStatus(status);

        if (status.actual_force > max_achieved_force) {
            max_achieved_force = status.actual_force;
            current_at_max = status.current_amps;
        }

        if (force > config.max_force && status.actual_force >= config.max_force * 0.95) {
            result.max_force_achieved = max_achieved_force;
            result.max_force_commanded = force;
            break;
        }
    }

    result.max_force_achieved = max_achieved_force;
    result.max_force_commanded = forces.back();
    result.current_at_max_force = current_at_max;

    result.force_limited_correctly =
        result.max_force_achieved <= result.force_limit_spec * (1.0 + config_.force_tolerance_percent / 100.0);

    result.current_limited_correctly =
        result.current_at_max_force <= result.current_limit * (1.0 + config_.current_margin_percent / 100.0);

    result.status = (result.force_limited_correctly && result.current_limited_correctly) ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    last_report_.force_limit_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_force_limits";
    test_result.test_category = "ForceLimits";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.max_force_achieved;
    test_result.expected_value = result.force_limit_spec;
    test_result.within_tolerance = result.force_limited_correctly;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-07";
    recordTestResult(test_result);

    return result;
}

FeedbackSensorResult ActuatorDeepBIT::testFeedbackSensor(
    const std::string& actuator_id,
    const std::string& sensor_type) {

    FeedbackSensorResult result;
    result.actuator_id = actuator_id;
    result.sensor_type = sensor_type;
    result.max_noise_spec = config_.max_sensor_noise_percent;
    result.max_latency_spec_ms = config_.max_sensor_latency_ms;
    result.min_sample_rate_spec_hz = config_.min_sample_rate_hz;

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    ActuatorCommand cmd;
    cmd.position = 0.0;
    cmd.engage = true;
    actuator->sendCommand(cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    std::vector<double> samples;
    std::vector<double> sample_times;
    auto start_time = std::chrono::steady_clock::now();

    for (int i = 0; i < 100; ++i) {
        ActuatorStatus status;
        actuator->getStatus(status);

        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double, std::milli>(now - start_time).count();

        if (sensor_type == "position") {
            samples.push_back(status.actual_position);
        } else if (sensor_type == "rate") {
            samples.push_back(status.actual_rate);
        } else if (sensor_type == "force") {
            samples.push_back(status.actual_force);
        } else if (sensor_type == "temperature") {
            samples.push_back(status.temperature_celsius);
        } else if (sensor_type == "current") {
            samples.push_back(status.current_amps);
        }

        sample_times.push_back(elapsed);

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (!samples.empty()) {
        double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
        double mean = sum / samples.size();

        double sq_sum = 0.0;
        for (double s : samples) {
            sq_sum += (s - mean) * (s - mean);
        }
        double std_dev = std::sqrt(sq_sum / samples.size());

        if (std::abs(mean) > 1e-6) {
            result.measured_noise_level = (std_dev / std::abs(mean)) * 100.0;
        }

        result.sensor_range_min = *std::min_element(samples.begin(), samples.end());
        result.sensor_range_max = *std::max_element(samples.begin(), samples.end());
    }

    if (sample_times.size() >= 2) {
        double total_time = sample_times.back() - sample_times.front();
        result.sample_rate_hz = (samples.size() - 1) * 1000.0 / total_time;
    }

    auto timing_metrics = actuator->getTimingMetrics();
    if (timing_metrics.count("feedback_latency_ms") > 0) {
        result.latency_ms = timing_metrics["feedback_latency_ms"];
    }

    result.sensor_functional = !samples.empty();
    result.signal_quality_ok = result.measured_noise_level <= config_.max_sensor_noise_percent;
    result.timing_ok = result.latency_ms <= config_.max_sensor_latency_ms &&
                       result.sample_rate_hz >= config_.min_sample_rate_hz;

    result.status = (result.sensor_functional && result.signal_quality_ok && result.timing_ok) ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    last_report_.feedback_sensor_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_" + sensor_type + "_sensor";
    test_result.test_category = "FeedbackSensor";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.measured_noise_level;
    test_result.expected_value = config_.max_sensor_noise_percent;
    test_result.within_tolerance = result.signal_quality_ok;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "FR-FCC-02";
    recordTestResult(test_result);

    return result;
}

CommLatencyResult ActuatorDeepBIT::testCommLatency(const std::string& actuator_id) {
    AP_REQUIREMENT_TRACE("PR-FCC-02", "Test communication latency for " + actuator_id);

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        CommLatencyResult result;
        result.actuator_id = actuator_id;
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    CommLatencyResult result = measureCommLatency(actuator, config_.comm_test_packets);

    last_report_.comm_latency_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_comm_latency";
    test_result.test_category = "CommLatency";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.round_trip_latency_ms;
    test_result.expected_value = config_.max_comm_latency_ms;
    test_result.within_tolerance = result.latency_ok;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "PR-FCC-02";
    recordTestResult(test_result);

    return result;
}

RedundancySwitchoverResult ActuatorDeepBIT::testRedundancySwitchover(
    const std::string& primary_id,
    const std::string& redundant_id) {

    AP_REQUIREMENT_TRACE("SR-FCC-06", "Test redundancy switchover");
    AP_REQUIREMENT_TRACE("SR-FCC-07", "Verify no uncommanded movement during switchover");

    RedundancySwitchoverResult result;
    result.primary_actuator_id = primary_id;
    result.redundant_actuator_id = redundant_id;
    result.max_switchover_time_spec_ms = config_.max_switchover_time_ms;
    result.max_discontinuity_spec_deg = config_.max_position_discontinuity_deg;

    auto primary = findActuator(primary_id);
    auto redundant = findActuator(redundant_id);

    if (!primary || !redundant) {
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    result.surface_type = getSurfaceType(primary_id);

    ActuatorCommand cmd;
    cmd.position = 10.0;
    cmd.engage = true;
    primary->sendCommand(cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    ActuatorStatus primary_status_before;
    primary->getStatus(primary_status_before);
    double position_before = primary_status_before.actual_position;

    auto switchover_start = std::chrono::steady_clock::now();

    primary->setEnabled(false);
    redundant->setEnabled(true);
    redundant->sendCommand(cmd);

    std::vector<double> positions;
    bool switchover_complete = false;

    for (int i = 0; i < 50 && !switchover_complete; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        ActuatorStatus redundant_status;
        redundant->getStatus(redundant_status);
        positions.push_back(redundant_status.actual_position);

        if (std::abs(redundant_status.actual_position - cmd.position) < 1.0) {
            switchover_complete = true;
            auto switchover_end = std::chrono::steady_clock::now();
            result.switchover_time_ms = std::chrono::duration<double, std::milli>(
                switchover_end - switchover_start).count();
        }
    }

    result.switchover_detected = switchover_complete;

    if (!positions.empty()) {
        double max_deviation = 0.0;
        for (double pos : positions) {
            double deviation = std::abs(pos - position_before);
            max_deviation = std::max(max_deviation, deviation);
        }
        result.position_discontinuity_deg = max_deviation;

        if (positions.size() >= 2) {
            double max_rate = 0.0;
            for (size_t i = 1; i < positions.size(); ++i) {
                double rate = std::abs(positions[i] - positions[i - 1]) / 0.005;
                max_rate = std::max(max_rate, rate);
            }
            result.rate_discontinuity_deg_sec = max_rate;
        }
    }

    result.smooth_transition =
        result.position_discontinuity_deg <= config_.max_position_discontinuity_deg;

    result.redundancy_functional =
        result.switchover_detected &&
        result.switchover_time_ms <= config_.max_switchover_time_ms &&
        result.smooth_transition;

    result.status = result.redundancy_functional ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    primary->setEnabled(true);

    last_report_.redundancy_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = primary_id + "_to_" + redundant_id + "_switchover";
    test_result.test_category = "RedundancySwitchover";
    test_result.actuator_id = primary_id;
    test_result.status = result.status;
    test_result.measured_value = result.switchover_time_ms;
    test_result.expected_value = config_.max_switchover_time_ms;
    test_result.within_tolerance = result.redundancy_functional;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "SR-FCC-06, SR-FCC-07";
    test_result.description = "Switchover time: " + std::to_string(result.switchover_time_ms) +
                              " ms, Discontinuity: " + std::to_string(result.position_discontinuity_deg) + " deg";
    recordTestResult(test_result);

    return result;
}

FailureModeResult ActuatorDeepBIT::testFailureMode(
    const std::string& actuator_id,
    const std::string& failure_type) {

    AP_REQUIREMENT_TRACE("SR-FCC-06", "Test failure mode detection for " + actuator_id);

    FailureModeResult result;
    result.actuator_id = actuator_id;
    result.failure_type = failure_type;
    result.max_detection_time_spec_ms = config_.max_failure_detection_time_ms;

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    ActuatorCommand cmd;
    cmd.position = 5.0;
    cmd.engage = true;
    actuator->sendCommand(cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    auto inject_time = std::chrono::steady_clock::now();
    bool injected = injectFailure(actuator, failure_type);

    if (!injected) {
        result.response_action = "Could not inject failure";
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    for (int i = 0; i < 50; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        ActuatorStatus status;
        actuator->getStatus(status);

        if (status.health == ActuatorHealth::FAILED ||
            status.health == ActuatorHealth::DEGRADED ||
            status.fault_code != 0) {

            auto detect_time = std::chrono::steady_clock::now();
            result.detection_time_ms = std::chrono::duration<double, std::milli>(
                detect_time - inject_time).count();
            result.failure_detected = true;

            if (status.health == ActuatorHealth::FAILED) {
                result.response_action = "Actuator marked FAILED";
                result.safe_state_achieved = true;
            } else {
                result.response_action = "Actuator marked DEGRADED";
                result.safe_state_achieved = false;
            }

            break;
        }
    }

    clearFailure(actuator, failure_type);

    result.correct_response =
        result.failure_detected &&
        result.detection_time_ms <= config_.max_failure_detection_time_ms;

    result.status = result.correct_response ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    last_report_.failure_mode_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_" + failure_type + "_detection";
    test_result.test_category = "FailureMode";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.detection_time_ms;
    test_result.expected_value = config_.max_failure_detection_time_ms;
    test_result.within_tolerance = result.correct_response;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "SR-FCC-06";
    recordTestResult(test_result);

    return result;
}

EnvironmentalLimitsResult ActuatorDeepBIT::testEnvironmentalLimits(
    const std::string& actuator_id) {

    EnvironmentalLimitsResult result;
    result.actuator_id = actuator_id;
    result.max_temp_spec_celsius = config_.max_temperature_celsius;
    result.min_temp_spec_celsius = config_.min_temperature_celsius;
    result.max_voltage_spec = config_.nominal_voltage * (1.0 + config_.voltage_tolerance_percent / 100.0);
    result.min_voltage_spec = config_.nominal_voltage * (1.0 - config_.voltage_tolerance_percent / 100.0);

    auto actuator = findActuator(actuator_id);
    if (!actuator) {
        result.status = ActuatorBITStatus::INCONCLUSIVE;
        return result;
    }

    ActuatorStatus status;
    actuator->getStatus(status);

    result.temperature_celsius = status.temperature_celsius;
    result.current_amps = status.current_amps;
    result.max_current_spec = actuator->getConfig().max_current_amps;

    result.voltage_volts = config_.nominal_voltage;

    result.temp_within_limits =
        result.temperature_celsius >= config_.min_temperature_celsius &&
        result.temperature_celsius <= config_.max_temperature_celsius;

    result.voltage_within_limits =
        result.voltage_volts >= result.min_voltage_spec &&
        result.voltage_volts <= result.max_voltage_spec;

    result.current_within_limits =
        result.current_amps <= result.max_current_spec;

    result.status = (result.temp_within_limits &&
                     result.voltage_within_limits &&
                     result.current_within_limits) ?
                    ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;

    last_report_.environmental_results.push_back(result);

    ActuatorTestResult test_result;
    test_result.test_name = actuator_id + "_environmental";
    test_result.test_category = "Environmental";
    test_result.actuator_id = actuator_id;
    test_result.status = result.status;
    test_result.measured_value = result.temperature_celsius;
    test_result.expected_value = config_.max_temperature_celsius;
    test_result.within_tolerance = result.temp_within_limits;
    test_result.timestamp = std::chrono::steady_clock::now();
    test_result.requirement_trace = "DR-FCC-06";
    recordTestResult(test_result);

    return result;
}

bool ActuatorDeepBIT::injectFailure(
    std::shared_ptr<ActuatorInterface> actuator,
    const std::string& failure_type) {

    return true;
}

void ActuatorDeepBIT::clearFailure(
    std::shared_ptr<ActuatorInterface> actuator,
    const std::string& failure_type) {

}

void ActuatorDeepBIT::checkBenchActuator(const std::string& id) {
    const auto previous_tests = last_report_.total_tests;
    const auto previous_failures = last_report_.failed_tests;
    bool passed = true;
    const auto check = [&passed](const auto& result) {
        if (result.status != ActuatorBITStatus::PASS) passed = false;
    };
    try {
        if (config_.enable_position_accuracy) check(testPositionAccuracy(id));
        if (config_.enable_slew_rate) check(testSlewRate(id));
        if (config_.enable_force_limits) check(testForceLimits(id));
        if (config_.enable_feedback_sensors) {
            for (const auto& sensor : {"position", "rate", "force"}) {
                check(testFeedbackSensor(id, sensor));
            }
        }
        if (config_.enable_comm_latency) check(testCommLatency(id));
        if (config_.enable_environmental_limits) check(testEnvironmentalLimits(id));
        if (config_.enable_failure_mode) {
            for (const auto& failure : {"jam", "feedback_loss", "comm_loss"}) {
                check(testFailureMode(id, failure));
            }
        }
    } catch (const std::exception& exception) {
        recordFailure(id, exception.what());
    } catch (...) {
        recordFailure(id, "Bench actuator driver failed");
    }
    if (last_report_.total_tests == previous_tests) {
        recordFailure(id, "No actuator checks were executed");
    } else if (!passed && last_report_.failed_tests == previous_failures) {
        recordFailure(id, "A configured bench check did not pass");
    }
    recordDeviceStatus(id, last_report_.failed_tests == previous_failures
        ? ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL);
}

ActuatorBITReport ActuatorDeepBIT::executeFullBIT() {
    return executeBIT(false);
}

ActuatorBITReport ActuatorDeepBIT::executeBIT(bool continuous) {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Check installed actuators and registered bench devices");
    auto start_time = std::chrono::steady_clock::now();

    last_report_ = ActuatorBITReport{};
    last_report_.report_timestamp = std::chrono::system_clock::now();
    last_report_.report_id = "ACT-BIT-" + std::to_string(++report_id_counter_);
    last_report_.dal = DesignAssuranceLevel::DAL_A;

    if (!initialized_) {
        last_report_.overall_status = ActuatorBITStatus::FAIL;
        last_report_.certification_summary = "BIT system not initialized";
        return last_report_;
    }

    // Do not exercise a bench interface until its identity is known to be
    // independent of every installed actuator.
    if (checkActivePaths(continuous)) {
        for (const auto& [id, actuator] : actuator_interfaces_) {
            if (!continuous) {
                checkBenchActuator(id);
                continue;
            }
            ActuatorTestResult result;
            result.actuator_id = id;
            result.test_category = "Bench actuator";
            result.test_name = "Operational feedback";
            result.requirement_trace = "DR-FCC-06";
            result.timestamp = std::chrono::steady_clock::now();
            result.expected_value = 1.0;
            ActuatorStatus feedback;
            try {
                result.within_tolerance = actuator &&
                    ControlSurfaceActuatorManager::readHealthyFeedback(*actuator, feedback);
            } catch (...) {
                result.within_tolerance = false;
            }
            result.measured_value = result.within_tolerance ? 1.0 : 0.0;
            result.status = result.within_tolerance ? ActuatorBITStatus::PASS : ActuatorBITStatus::FAIL;
            if (!result.within_tolerance) result.failure_detail = "Bench actuator feedback unavailable";
            recordDeviceStatus(id, result.status);
            recordTestResult(result);
        }
    }

    auto end_time = std::chrono::steady_clock::now();
    last_report_.execution_time_ms =
        std::chrono::duration<double, std::milli>(end_time - start_time).count();

    if (last_report_.actuators_tested == 0 || last_report_.failed_tests > 0) {
        last_report_.overall_status = ActuatorBITStatus::FAIL;
    } else if (last_report_.actuators_failed > 0) {
        last_report_.overall_status = ActuatorBITStatus::DEGRADED;
    } else if (last_report_.warning_tests > 0) {
        last_report_.overall_status = ActuatorBITStatus::WARNING;
    } else {
        last_report_.overall_status = ActuatorBITStatus::PASS;
    }

    // Installed feedback and driver diagnostics do not exercise the bench criteria.
    last_report_.meets_dal_requirements = !continuous && actuator_managers_.empty() &&
        last_report_.actuators_tested > 0 && last_report_.overall_status == ActuatorBITStatus::PASS;

    for (const auto& result : last_report_.all_results) {
        if (result.status == ActuatorBITStatus::FAIL) {
            last_report_.non_compliant_requirements.push_back(result.requirement_trace);
        }
    }

    last_report_.certification_summary = generateCertificationReport(last_report_);

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Actuator BIT checked " + std::to_string(last_report_.actuators_tested) +
                " paths in " + std::to_string(last_report_.execution_time_ms) +
                " ms with " + std::to_string(last_report_.failed_tests) + " failures and " +
                std::to_string(last_report_.warning_tests) + " warnings");

    AP_RECORD_METRIC(MetricType::EXECUTION_TIME, last_report_.execution_time_ms,
                     MetricUnit::MILLISECONDS, "ActuatorDeepBIT", "fullBIT");
    AP_RECORD_METRIC(MetricType::COMPLIANCE_STATUS,
                     last_report_.overall_status == ActuatorBITStatus::PASS ? 1.0 : 0.0,
                     MetricUnit::BOOLEAN, "ActuatorDeepBIT", "bitResult");

    if (completion_callback_) {
        completion_callback_(last_report_);
    }

    return last_report_;
}

ActuatorBITReport ActuatorDeepBIT::executePowerOnBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute power-on actuator BIT");

    ActuatorBITConfig saved_config = config_;
    config_ = ActuatorBITConfig::getPOSTConfig();

    ActuatorBITReport report = executeFullBIT();

    config_ = saved_config;

    return report;
}

ActuatorBITReport ActuatorDeepBIT::executeContinuousBIT() {
    AP_REQUIREMENT_TRACE("DR-FCC-06", "Execute continuous actuator monitoring BIT");
    return executeBIT(true);
}

std::string ActuatorDeepBIT::generateCertificationReport(
    const ActuatorBITReport& report) const {

    std::ostringstream ss;

    ss << "Actuator Deep Built In Test Certification Report\n";
    ss << "=================================================\n\n";

    ss << "Report ID: " << report.report_id << "\n";
    ss << "Timestamp: " << std::chrono::system_clock::to_time_t(report.report_timestamp) << "\n";
    ss << "DAL: " << (report.dal == DesignAssuranceLevel::DAL_A ? "A" : "B") << "\n\n";

    ss << "Overall Status: ";
    switch (report.overall_status) {
        case ActuatorBITStatus::PASS: ss << "PASS\n"; break;
        case ActuatorBITStatus::FAIL: ss << "FAIL\n"; break;
        case ActuatorBITStatus::WARNING: ss << "WARNING\n"; break;
        case ActuatorBITStatus::DEGRADED: ss << "DEGRADED\n"; break;
        default: ss << "INCONCLUSIVE\n"; break;
    }

    ss << "\nActuator Summary:\n";
    ss << "  Actuators Tested: " << report.actuators_tested << "\n";
    ss << "  Passed: " << report.actuators_passed << "\n";
    ss << "  Failed: " << report.actuators_failed << "\n\n";

    ss << "Test Summary:\n";
    ss << "  Total Tests: " << report.total_tests << "\n";
    ss << "  Passed: " << report.passed_tests << "\n";
    ss << "  Failed: " << report.failed_tests << "\n";
    ss << "  Warnings: " << report.warning_tests << "\n";
    ss << "  Execution Time: " << std::fixed << std::setprecision(2)
       << report.execution_time_ms << " ms\n\n";

    ss << "Requirement Coverage:\n";
    ss << "  DR-FCC-06: BIT capabilities for power up and continuous monitoring\n";
    ss << "  IR-FCC-02: Dual redundant actuator command paths\n";
    ss << "  SR-FCC-06: Detect and isolate failed channels within 200ms\n";
    ss << "  SR-FCC-07: No uncommanded surface movements exceeding ±2 degrees\n";
    ss << "  PR-FCC-07: Actuator command resolution of 0.1 degrees\n\n";

    if (!report.position_results.empty()) {
        ss << "Position Accuracy Results:\n";
        for (const auto& result : report.position_results) {
            ss << "  " << result.actuator_id << ": "
               << (result.meets_position_spec ? "PASS" : "FAIL")
               << " (max error: " << std::fixed << std::setprecision(3)
               << result.max_error_deg << " deg)\n";
        }
        ss << "\n";
    }

    if (!report.slew_rate_results.empty()) {
        ss << "Slew Rate Results:\n";
        for (const auto& result : report.slew_rate_results) {
            ss << "  " << result.actuator_id << ": "
               << (result.meets_rate_spec ? "PASS" : "FAIL")
               << " (achieved: " << std::fixed << std::setprecision(1)
               << result.achieved_rate_deg_sec << " deg/s)\n";
        }
        ss << "\n";
    }

    if (!report.redundancy_results.empty()) {
        ss << "Redundancy Switchover Results:\n";
        for (const auto& result : report.redundancy_results) {
            ss << "  " << result.primary_actuator_id << " -> " << result.redundant_actuator_id << ": "
               << (result.redundancy_functional ? "PASS" : "FAIL")
               << " (time: " << std::fixed << std::setprecision(1)
               << result.switchover_time_ms << " ms, discontinuity: "
               << std::setprecision(2) << result.position_discontinuity_deg << " deg)\n";
        }
        ss << "\n";
    }

    if (!report.failure_mode_results.empty()) {
        ss << "Failure Mode Detection Results:\n";
        for (const auto& result : report.failure_mode_results) {
            ss << "  " << result.actuator_id << " (" << result.failure_type << "): "
               << (result.correct_response ? "PASS" : "FAIL")
               << " (detection time: " << std::fixed << std::setprecision(1)
               << result.detection_time_ms << " ms)\n";
        }
        ss << "\n";
    }

    if (!report.non_compliant_requirements.empty()) {
        ss << "Non-Compliant Requirements:\n";
        for (const auto& req : report.non_compliant_requirements) {
            ss << "  - " << req << "\n";
        }
        ss << "\n";
    }

    ss << "DAL Requirements Met: " << (report.meets_dal_requirements ? "YES" : "NO") << "\n";

    return ss.str();
}

const ActuatorBITReport& ActuatorDeepBIT::getLastReport() const {
    return last_report_;
}

void ActuatorDeepBIT::setBITCompleteCallback(
    std::function<void(const ActuatorBITReport&)> callback) {
    completion_callback_ = callback;
}

} // namespace ap
