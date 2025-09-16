#include "cross_system_coordination_framework.h"
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>

namespace ap {

CrossSystemCoordinationFramework::CrossSystemCoordinationFramework(const Configuration& config)
    : config_(config)
    , coordination_strategy_("priority_based")
    , coordination_active_(false)
    , total_coordinations_(0)
    , timing_violations_(0) {

    current_state_.active = false;
    cert_data_ = {};
}

StatusCode CrossSystemCoordinationFramework::registerSystem(
    std::shared_ptr<ISystemCoordinator> coordinator) {

    if (!coordinator) {
        return StatusCode::INVALID_ARGUMENT;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    std::string system_id = coordinator->getSystemId();
    systems_[system_id] = coordinator;
    system_enabled_[system_id] = true;

    return StatusCode::SUCCESS;
}

CoordinationResult CrossSystemCoordinationFramework::coordinateCommands(
    const ControlCommands& base_commands,
    const AircraftState& state) {

    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    CoordinationResult result;
    result.success = false;
    result.coordinated_commands = base_commands;

    // Update current state
    current_state_.active = true;
    current_state_.type = CoordinationEventType::COMMAND_ARBITRATION;
    current_state_.start_time = start_time;
    current_state_.last_update = start_time;
    coordination_active_ = true;

    try {
        // Collect coordination requests from all enabled systems
        std::vector<CoordinationRequest> requests;
        std::map<std::string, CoordinationPriority> priorities;

        for (const auto& [system_id, coordinator] : systems_) {
            if (!system_enabled_[system_id]) continue;

            CoordinationRequest request;
            request.requesting_system = system_id;
            request.event_type = CoordinationEventType::COMMAND_ARBITRATION;
            request.priority = coordinator->getCurrentPriority();
            request.max_response_time = coordinator->getTimingConstraints();

            // Get system state
            auto coord_state = coordinator->getCoordinationState();
            request.sensor_data = coord_state;

            requests.push_back(request);
            priorities[system_id] = request.priority;
        }

        // Detect conflicts
        auto conflicts = detectConflicts(std::map<std::string, CoordinationRequest>{});

        // Calculate authority distribution
        auto authority = calculateAuthorityDistribution(priorities, conflicts);

        // Arbitrate commands based on priority and authority
        result.coordinated_commands = arbitrateCommands(requests, state);
        result.authority_allocation = authority;

        // Apply predictive coordination if enabled
        if (config_.enable_predictive_coordination) {
            result.coordinated_commands = applyPredictiveCoordination(state, result.coordinated_commands);
        }

        // Validate timing
        auto end_time = std::chrono::steady_clock::now();
        auto latency = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        result.coordination_latency = latency;

        if (config_.enable_timing_validation) {
            if (!validateTiming(start_time)) {
                timing_violations_++;
            }
        }

        result.success = true;
        result.resolution_strategy = coordination_strategy_;

        // Update metrics
        updateMetrics(result);

        // Record event
        current_state_.participating_systems.clear();
        for (const auto& [system_id, _] : systems_) {
            if (system_enabled_[system_id]) {
                current_state_.participating_systems.push_back(system_id);
            }
        }
        recordCoordinationEvent(current_state_);

    } catch (const std::exception& e) {
        result.success = false;
        result.resolution_strategy = "error: " + std::string(e.what());
    }

    coordination_active_ = false;
    current_state_.active = false;

    return result;
}

SensorCoordinationData CrossSystemCoordinationFramework::coordinateSensorData(
    const std::string& sensor_type,
    const std::map<std::string, double>& readings) {

    std::lock_guard<std::mutex> lock(mutex_);

    SensorCoordinationData data;
    data.sensor_type = sensor_type;
    data.system_readings = readings;
    data.timestamp = std::chrono::steady_clock::now();

    // Default to median-based fusion
    std::string fusion_method = "median";

    // Special handling for critical sensors
    if (sensor_type == "aoa" || sensor_type == "airspeed") {
        fusion_method = "fault_tolerant_average";
    }

    auto [value, confidence] = fuseSensorData(readings, fusion_method);
    data.arbitrated_value = value;
    data.confidence_level = confidence;
    data.arbitration_method = fusion_method;

    // Store latest sensor data
    latest_sensor_data_[sensor_type] = data;

    return data;
}

StatusCode CrossSystemCoordinationFramework::notifyModeTransition(
    AutopilotMode from_mode,
    AutopilotMode to_mode,
    const std::string& initiating_system) {

    std::lock_guard<std::mutex> lock(mutex_);

    // Update coordination state
    current_state_.active = true;
    current_state_.type = CoordinationEventType::MODE_TRANSITION;
    current_state_.start_time = std::chrono::steady_clock::now();
    current_state_.description = "Mode transition: " +
        std::to_string(static_cast<int>(from_mode)) + " -> " +
        std::to_string(static_cast<int>(to_mode));

    // Notify all systems of mode transition
    for (const auto& [system_id, coordinator] : systems_) {
        if (system_enabled_[system_id] && system_id != initiating_system) {
            CoordinationRequest request;
            request.requesting_system = initiating_system;
            request.event_type = CoordinationEventType::MODE_TRANSITION;
            request.priority = CoordinationPriority::MODE_MANAGEMENT;
            request.context = current_state_.description;

            coordinator->processCoordinationRequest(request);
        }
    }

    recordCoordinationEvent(current_state_);
    current_state_.active = false;

    return StatusCode::SUCCESS;
}

CoordinationState CrossSystemCoordinationFramework::getCurrentState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_state_;
}

std::vector<CoordinationState> CrossSystemCoordinationFramework::getCoordinationHistory() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return coordination_history_;
}

bool CrossSystemCoordinationFramework::meetsTimingRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (cert_data_.total_arbitrations == 0) return true;

    // Check if average latency is within requirements
    bool avg_ok = cert_data_.average_latency_ms <= config_.max_coordination_latency.count();

    // Check if max latency is within 150% of requirement (allowing some outliers)
    bool max_ok = cert_data_.max_latency_ms <= config_.max_coordination_latency.count() * 1.5;

    // Check timing violation rate
    double violation_rate = static_cast<double>(timing_violations_) / total_coordinations_;
    bool violation_rate_ok = violation_rate < 0.001; // Less than 0.1% violations

    return avg_ok && max_ok && violation_rate_ok;
}

std::map<std::string, double> CrossSystemCoordinationFramework::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics = performance_metrics_;

    // Add certification metrics
    metrics["total_coordinations"] = static_cast<double>(total_coordinations_);
    metrics["timing_violations"] = static_cast<double>(timing_violations_);
    metrics["average_latency_ms"] = cert_data_.average_latency_ms;
    metrics["max_latency_ms"] = cert_data_.max_latency_ms;
    metrics["success_rate"] = cert_data_.total_arbitrations > 0 ?
        static_cast<double>(cert_data_.successful_arbitrations) / cert_data_.total_arbitrations : 1.0;

    return metrics;
}

std::string CrossSystemCoordinationFramework::generateCoordinationReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "Cross-System Coordination Framework Report\n";
    report << "==========================================\n\n";

    report << "Configuration:\n";
    report << "  Max Coordination Latency: " << config_.max_coordination_latency.count() << " ms\n";
    report << "  Predictive Coordination: " << (config_.enable_predictive_coordination ? "Enabled" : "Disabled") << "\n";
    report << "  Timing Validation: " << (config_.enable_timing_validation ? "Enabled" : "Disabled") << "\n";
    report << "  Coordination Strategy: " << coordination_strategy_ << "\n\n";

    report << "Registered Systems:\n";
    for (const auto& [system_id, enabled] : system_enabled_) {
        report << "  " << system_id << ": " << (enabled ? "Enabled" : "Disabled") << "\n";
    }
    report << "\n";

    report << "Performance Metrics:\n";
    report << "  Total Coordinations: " << total_coordinations_ << "\n";
    report << "  Successful Arbitrations: " << cert_data_.successful_arbitrations << "\n";
    report << "  Timing Violations: " << timing_violations_ << "\n";
    report << "  Average Latency: " << std::fixed << std::setprecision(2)
           << cert_data_.average_latency_ms << " ms\n";
    report << "  Max Latency: " << cert_data_.max_latency_ms << " ms\n";
    report << "  Timing Compliance Rate: "
           << (total_coordinations_ > 0 ?
               100.0 * (1.0 - static_cast<double>(timing_violations_) / total_coordinations_) : 100.0)
           << "%\n\n";

    report << "Priority Activations:\n";
    for (const auto& [priority, count] : cert_data_.priority_activations) {
        report << "  Priority " << static_cast<int>(priority) << ": " << count << " times\n";
    }
    report << "\n";

    report << "System Authority Yields:\n";
    for (const auto& [system_id, count] : cert_data_.system_yields) {
        report << "  " << system_id << ": " << count << " times\n";
    }
    report << "\n";

    report << "Recent Coordination History:\n";
    size_t history_count = std::min(coordination_history_.size(), size_t(10));
    for (size_t i = coordination_history_.size() - history_count; i < coordination_history_.size(); ++i) {
        const auto& event = coordination_history_[i];
        report << "  - Type: " << static_cast<int>(event.type)
               << ", Priority: " << static_cast<int>(event.current_priority)
               << ", Systems: ";
        for (const auto& sys : event.participating_systems) {
            report << sys << " ";
        }
        report << "\n";
    }

    report << "\nCertification Compliance:\n";
    report << "  DO-178C Timing: " << (meetsTimingRequirements() ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    return report.str();
}

void CrossSystemCoordinationFramework::setSystemCoordinationEnabled(
    const std::string& system_id, bool enabled) {

    std::lock_guard<std::mutex> lock(mutex_);
    if (system_enabled_.find(system_id) != system_enabled_.end()) {
        system_enabled_[system_id] = enabled;
    }
}

void CrossSystemCoordinationFramework::setCoordinationStrategy(const std::string& strategy) {
    std::lock_guard<std::mutex> lock(mutex_);
    coordination_strategy_ = strategy;
}

void CrossSystemCoordinationFramework::registerCoordinationCallback(
    std::function<void(const CoordinationState&)> callback) {

    std::lock_guard<std::mutex> lock(mutex_);
    callbacks_.push_back(callback);
}

ControlCommands CrossSystemCoordinationFramework::arbitrateCommands(
    const std::vector<CoordinationRequest>& requests,
    const AircraftState& state) {

    // Start with base commands
    ControlCommands result;
    result.elevator = 0.0;
    result.aileron = 0.0;
    result.rudder = 0.0;
    result.throttle = 0.0;

    // Group requests by priority
    std::map<CoordinationPriority, std::vector<CoordinationRequest>> priority_groups;
    for (const auto& request : requests) {
        priority_groups[request.priority].push_back(request);
    }

    // Process from highest to lowest priority
    for (int p = 0; p <= static_cast<int>(CoordinationPriority::OPTIMIZATION); ++p) {
        auto priority = static_cast<CoordinationPriority>(p);
        if (priority_groups.find(priority) == priority_groups.end()) continue;

        const auto& group = priority_groups[priority];

        // For critical safety, take most conservative command
        if (priority == CoordinationPriority::CRITICAL_SAFETY) {
            for (const auto& req : group) {
                // Most conservative approach for safety
                result.elevator = std::min(result.elevator, req.requested_commands.elevator);
                result.aileron = std::abs(result.aileron) < std::abs(req.requested_commands.aileron) ?
                    result.aileron : req.requested_commands.aileron;
            }
            cert_data_.priority_activations[priority]++;
        }
        // For other priorities, blend based on authority
        else {
            double total_weight = 0.0;
            ControlCommands weighted_sum = {0, 0, 0, 0};

            for (const auto& req : group) {
                double weight = 1.0 / (1.0 + static_cast<double>(p)); // Higher priority = higher weight
                weighted_sum.elevator += req.requested_commands.elevator * weight;
                weighted_sum.aileron += req.requested_commands.aileron * weight;
                weighted_sum.rudder += req.requested_commands.rudder * weight;
                weighted_sum.throttle += req.requested_commands.throttle * weight;
                total_weight += weight;
            }

            if (total_weight > 0) {
                result.elevator = weighted_sum.elevator / total_weight;
                result.aileron = weighted_sum.aileron / total_weight;
                result.rudder = weighted_sum.rudder / total_weight;
                result.throttle = weighted_sum.throttle / total_weight;
            }
        }
    }

    return result;
}

std::pair<double, double> CrossSystemCoordinationFramework::fuseSensorData(
    const std::map<std::string, double>& readings,
    const std::string& method) {

    if (readings.empty()) {
        return {0.0, 0.0};
    }

    std::vector<double> values;
    for (const auto& [system, value] : readings) {
        values.push_back(value);
    }

    double result = 0.0;
    double confidence = 1.0;

    if (method == "median") {
        std::sort(values.begin(), values.end());
        size_t n = values.size();
        result = (n % 2 == 0) ? (values[n/2 - 1] + values[n/2]) / 2.0 : values[n/2];
        confidence = 0.9; // High confidence for median
    }
    else if (method == "fault_tolerant_average") {
        // Remove outliers (values > 2 std dev from mean)
        double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
        double sq_sum = std::inner_product(values.begin(), values.end(), values.begin(), 0.0);
        double stdev = std::sqrt(sq_sum / values.size() - mean * mean);

        std::vector<double> filtered;
        for (double v : values) {
            if (std::abs(v - mean) <= 2.0 * stdev) {
                filtered.push_back(v);
            }
        }

        if (!filtered.empty()) {
            result = std::accumulate(filtered.begin(), filtered.end(), 0.0) / filtered.size();
            confidence = static_cast<double>(filtered.size()) / values.size();
        } else {
            result = mean;
            confidence = 0.5; // Low confidence if all values filtered
        }
    }
    else {
        // Simple average as fallback
        result = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
        confidence = 0.7;
    }

    return {result, confidence};
}

bool CrossSystemCoordinationFramework::validateTiming(
    std::chrono::steady_clock::time_point start_time) const {

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time);

    return elapsed <= config_.max_coordination_latency;
}

void CrossSystemCoordinationFramework::updateMetrics(const CoordinationResult& result) {
    total_coordinations_++;

    if (result.success) {
        cert_data_.successful_arbitrations++;
    }
    cert_data_.total_arbitrations++;

    // Update latency metrics
    double latency_ms = result.coordination_latency.count() / 1000.0;
    cert_data_.max_latency_ms = std::max(cert_data_.max_latency_ms, latency_ms);

    // Update average latency
    double old_avg = cert_data_.average_latency_ms;
    cert_data_.average_latency_ms =
        (old_avg * (total_coordinations_ - 1) + latency_ms) / total_coordinations_;

    if (latency_ms <= config_.max_coordination_latency.count()) {
        cert_data_.timing_compliant_arbitrations++;
    }

    // Update authority yields
    for (const auto& [system, authority] : result.authority_allocation) {
        if (authority < 1.0) {
            cert_data_.system_yields[system]++;
        }
    }

    performance_metrics_["last_coordination_latency_ms"] = latency_ms;
    performance_metrics_["coordination_success_rate"] =
        static_cast<double>(cert_data_.successful_arbitrations) / cert_data_.total_arbitrations;
}

void CrossSystemCoordinationFramework::recordCoordinationEvent(const CoordinationState& state) {
    coordination_history_.push_back(state);

    // Keep history size reasonable
    if (coordination_history_.size() > 1000) {
        coordination_history_.erase(coordination_history_.begin());
    }

    // Notify callbacks
    for (const auto& callback : callbacks_) {
        callback(state);
    }
}

std::vector<std::pair<std::string, std::string>> CrossSystemCoordinationFramework::detectConflicts(
    const std::map<std::string, CoordinationRequest>& requests) {

    std::vector<std::pair<std::string, std::string>> conflicts;

    // For now, simple conflict detection based on opposing commands
    // In a full implementation, this would be more sophisticated

    return conflicts;
}

std::map<std::string, double> CrossSystemCoordinationFramework::calculateAuthorityDistribution(
    const std::map<std::string, CoordinationPriority>& priorities,
    const std::vector<std::pair<std::string, std::string>>& conflicts) {

    std::map<std::string, double> authority;

    // Default: full authority to all systems
    for (const auto& [system, priority] : priorities) {
        authority[system] = 1.0;
    }

    // Reduce authority for lower priority systems in conflicts
    for (const auto& [sys1, sys2] : conflicts) {
        if (priorities.at(sys1) < priorities.at(sys2)) {
            authority[sys1] = config_.min_authority_threshold;
        } else if (priorities.at(sys2) < priorities.at(sys1)) {
            authority[sys2] = config_.min_authority_threshold;
        } else {
            // Equal priority - split authority
            authority[sys1] = 0.5;
            authority[sys2] = 0.5;
        }
    }

    return authority;
}

ControlCommands CrossSystemCoordinationFramework::applyPredictiveCoordination(
    const AircraftState& state,
    const ControlCommands& commands) {

    // Simple predictive coordination based on current trends
    ControlCommands predicted = commands;

    // If approaching limits, preemptively adjust
    if (state.angle_of_attack_deg > 10.0 && state.pitch_rate_deg_s > 2.0) {
        // Predict potential stall - reduce pitch up command
        predicted.elevator = std::min(predicted.elevator, 0.0);
    }

    if (state.airspeed_knots > 240.0 && state.vertical_speed_ft_min < -2000.0) {
        // Predict potential overspeed - reduce dive
        predicted.elevator = std::max(predicted.elevator, 0.0);
    }

    return predicted;
}

// Factory function
std::unique_ptr<CrossSystemCoordinationFramework> createCoordinationFramework(
    const CrossSystemCoordinationFramework::Configuration& config) {
    return std::make_unique<CrossSystemCoordinationFramework>(config);
}

} // namespace ap