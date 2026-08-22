#include "sensor_data_coordinator.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>
#include <iomanip>
#include <set>

namespace ap {

// SensorDataCoordinator Implementation
SensorDataCoordinator::SensorDataCoordinator(std::shared_ptr<DataFusionManager> fusion_mgr)
    : fusion_mgr_(fusion_mgr) {}

CoordinationResult SensorDataCoordinator::processCoordinationRequest(const CoordinationRequest& request) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    CoordinationResult result;
    result.success = true;

    if (request.event_type == CoordinationEventType::SENSOR_DATA_FUSION) {
        // Process sensor fusion request
        result.resolution_strategy = "sensor_arbitration_complete";
    }

    return result;
}

std::map<std::string, double> SensorDataCoordinator::getCoordinationState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);

    std::map<std::string, double> state;

    if (fusion_mgr_) {
        state["sensor_sources_active"] =
            static_cast<double>(fusion_mgr_->getValidFilterCount());
        state["fusion_confidence"] = fusion_mgr_->isValid() ? 1.0 : 0.0;
        state["sensor_failures"] = fusion_mgr_->isValid() ? 0.0 : 1.0;
    }

    return state;
}

// SensorDataCoordinationModule Implementation
SensorDataCoordinationModule::SensorDataCoordinationModule(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const Configuration& config)
    : SensorDataCoordinationModule(framework, nullptr, config) {}

SensorDataCoordinationModule::SensorDataCoordinationModule(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    std::shared_ptr<DataFusionManager> fusion_mgr,
    const Configuration& config)
    : framework_(framework)
    , fusion_mgr_(std::move(fusion_mgr))
    , config_(config) {

    metrics_ = {};
    last_conflict_check_ = std::chrono::steady_clock::now();

    // Set default arbitration methods if not specified
    if (config_.sensor_methods.empty()) {
        config_ = createDefaultSensorConfiguration();
    }
}

StatusCode SensorDataCoordinationModule::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Create and register sensor coordinator
    if (!framework_) {
        return StatusCode::INVALID_ARGUMENT;
    }

    sensor_coordinator_ = std::make_shared<SensorDataCoordinator>(fusion_mgr_);

    auto status = framework_->registerSystem(sensor_coordinator_);
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    return StatusCode::SUCCESS;
}

StatusCode SensorDataCoordinationModule::registerSensorSource(
    const std::string& system_id,
    std::shared_ptr<ISensorDataProvider> sensor_interface) {

    if (!sensor_interface) {
        return StatusCode::INVALID_ARGUMENT;
    }

    std::lock_guard<std::mutex> lock(mutex_);

    sensor_sources_[system_id] = sensor_interface;
    source_enabled_[system_id] = true;

    // Initialize quality metrics for this source's sensors
    auto available_sensors = sensor_interface->getAvailableSensors();
    for (const auto& sensor_type : available_sensors) {
        SensorQualityMetrics metrics;
        metrics.confidence_level = 1.0;
        metrics.noise_level = 0.0;
        metrics.update_rate_hz = 0.0;
        metrics.last_update = std::chrono::steady_clock::now();
        metrics.data_valid = true;
        metrics.consecutive_failures = 0;
        metrics.drift_rate = 0.0;

        quality_metrics_[{system_id, sensor_type}] = metrics;
    }

    return StatusCode::SUCCESS;
}

CoordinatedSensorResult SensorDataCoordinationModule::coordinateSensorData(
    const std::string& sensor_type,
    std::chrono::steady_clock::time_point timestamp) {

    auto start_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);

    CoordinatedSensorResult result;
    result.sensor_type = sensor_type;
    result.arbitrated_value = 0.0;
    result.confidence = 0.0;
    result.meets_accuracy_requirements = false;

    // Collect readings from all enabled sources
    auto readings = collectSensorReadings(sensor_type, timestamp);

    if (readings.empty()) {
        result.confidence = 0.0;
        return result;
    }

    // Get quality metrics for each source
    std::map<std::string, SensorQualityMetrics> current_quality;
    for (const auto& [system_id, value] : readings) {
        auto key = std::make_pair(system_id, sensor_type);
        if (quality_metrics_.find(key) != quality_metrics_.end()) {
            current_quality[system_id] = quality_metrics_[key];
        }
    }

    // Determine arbitration method
    SensorArbitrationMethod method = SensorArbitrationMethod::MEDIAN_SELECT;
    if (config_.sensor_methods.find(sensor_type) != config_.sensor_methods.end()) {
        method = config_.sensor_methods[sensor_type];
    }

    // Apply arbitration
    result = applyArbitration(readings, method, current_quality);

    // Check accuracy requirements
    result.meets_accuracy_requirements = checkAccuracyRequirements(result, sensor_type);

    // Update metrics
    auto end_time = std::chrono::steady_clock::now();
    result.arbitration_time = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);

    metrics_.total_arbitrations++;
    if (result.confidence >= config_.min_confidence_threshold) {
        metrics_.successful_arbitrations++;
    }
    if (!result.meets_accuracy_requirements) {
        metrics_.accuracy_violations++;
    }

    // Update average arbitration time
    double time_us = result.arbitration_time.count();
    metrics_.max_arbitration_time_us = std::max(metrics_.max_arbitration_time_us, time_us);
    double old_avg = metrics_.average_arbitration_time_us;
    metrics_.average_arbitration_time_us =
        (old_avg * (metrics_.total_arbitrations - 1) + time_us) / metrics_.total_arbitrations;

    metrics_.method_usage[method]++;

    // Use framework for final coordination
    SensorCoordinationData coord_data = framework_->coordinateSensorData(sensor_type, readings);
    result.arbitrated_value = coord_data.arbitrated_value;
    result.confidence = coord_data.confidence_level;

    return result;
}

SensorQualityMetrics SensorDataCoordinationModule::getSensorQuality(
    const std::string& system_id,
    const std::string& sensor_type) const {

    std::lock_guard<std::mutex> lock(mutex_);

    auto key = std::make_pair(system_id, sensor_type);
    if (quality_metrics_.find(key) != quality_metrics_.end()) {
        return quality_metrics_.at(key);
    }

    SensorQualityMetrics empty_metrics = {};
    return empty_metrics;
}

std::vector<SensorConflict> SensorDataCoordinationModule::detectSensorConflicts() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<SensorConflict> conflicts;

    // Check each sensor type
    std::set<std::string> sensor_types;
    for (const auto& [key, _] : quality_metrics_) {
        sensor_types.insert(key.second);
    }

    for (const auto& sensor_type : sensor_types) {
        // Collect current readings
        std::map<std::string, double> readings;
        for (const auto& [system_id, source] : sensor_sources_) {
            if (source_enabled_.at(system_id) && source->isSensorHealthy(sensor_type)) {
                auto [value, _] = source->getSensorReading(sensor_type);
                readings[system_id] = value;
            }
        }

        if (readings.size() < 2) continue;

        // Calculate statistics
        std::vector<double> values;
        for (const auto& [_, value] : readings) {
            values.push_back(value);
        }

        double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
        double max_val = *std::max_element(values.begin(), values.end());
        double min_val = *std::min_element(values.begin(), values.end());
        double range = max_val - min_val;
        double range_percent = (mean != 0) ? (range / std::abs(mean)) * 100.0 : 0.0;

        // Check if deviation exceeds threshold
        if (range_percent > config_.max_sensor_deviation_percent) {
            SensorConflict conflict;
            conflict.sensor_type = sensor_type;
            conflict.max_deviation = range_percent;
            conflict.threshold_exceeded_by = range_percent - config_.max_sensor_deviation_percent;
            conflict.detection_time = std::chrono::steady_clock::now();

            // Find conflicting systems
            for (const auto& [system_id, value] : readings) {
                if (std::abs(value - mean) > (config_.max_sensor_deviation_percent * mean / 100.0)) {
                    conflict.conflicting_systems.push_back(system_id);
                }
            }

            conflict.recommended_action = "Investigate " + sensor_type + " discrepancy";
            conflicts.push_back(conflict);

            metrics_.conflict_detections++;
        }
    }

    return conflicts;
}

void SensorDataCoordinationModule::setArbitrationMethod(
    const std::string& sensor_type,
    SensorArbitrationMethod method) {

    std::lock_guard<std::mutex> lock(mutex_);
    config_.sensor_methods[sensor_type] = method;
}

std::map<std::string, double> SensorDataCoordinationModule::getMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, double> metrics;
    metrics["total_arbitrations"] = static_cast<double>(metrics_.total_arbitrations);
    metrics["successful_arbitrations"] = static_cast<double>(metrics_.successful_arbitrations);
    metrics["timing_violations"] = static_cast<double>(metrics_.timing_violations);
    metrics["accuracy_violations"] = static_cast<double>(metrics_.accuracy_violations);
    metrics["conflict_detections"] = static_cast<double>(metrics_.conflict_detections);
    metrics["average_arbitration_time_us"] = metrics_.average_arbitration_time_us;
    metrics["max_arbitration_time_us"] = metrics_.max_arbitration_time_us;

    // Add outlier rejection counts
    for (const auto& [system_id, count] : metrics_.outlier_rejections) {
        metrics["outliers_" + system_id] = static_cast<double>(count);
    }

    return metrics;
}

std::string SensorDataCoordinationModule::generateReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;
    report << "Sensor Data Coordination Module Report\n";
    report << "=====================================\n\n";

    report << "Configuration:\n";
    report << "  Max Deviation: " << config_.max_sensor_deviation_percent << "%\n";
    report << "  Outlier Threshold: " << config_.outlier_threshold_sigma << " sigma\n";
    report << "  Min Confidence: " << config_.min_confidence_threshold << "\n";
    report << "  Min Valid Sources: " << config_.min_valid_sources << "\n\n";

    report << "Registered Sources:\n";
    for (const auto& [system_id, enabled] : source_enabled_) {
        report << "  " << system_id << ": " << (enabled ? "Enabled" : "Disabled") << "\n";
    }
    report << "\n";

    report << "Arbitration Methods:\n";
    for (const auto& [sensor_type, method] : config_.sensor_methods) {
        report << "  " << sensor_type << ": " << static_cast<int>(method) << "\n";
    }
    report << "\n";

    report << "Performance Metrics:\n";
    report << "  Total Arbitrations: " << metrics_.total_arbitrations << "\n";
    report << "  Successful: " << metrics_.successful_arbitrations << "\n";
    report << "  Success Rate: " << std::fixed << std::setprecision(1)
           << (metrics_.total_arbitrations > 0 ?
               100.0 * metrics_.successful_arbitrations / metrics_.total_arbitrations : 100.0) << "%\n";
    report << "  Timing Violations: " << metrics_.timing_violations << "\n";
    report << "  Accuracy Violations: " << metrics_.accuracy_violations << "\n";
    report << "  Conflict Detections: " << metrics_.conflict_detections << "\n";
    report << "  Avg Arbitration Time: " << std::setprecision(2)
           << metrics_.average_arbitration_time_us << " µs\n";
    report << "  Max Arbitration Time: " << metrics_.max_arbitration_time_us << " µs\n\n";

    report << "Method Usage:\n";
    for (const auto& [method, count] : metrics_.method_usage) {
        report << "  Method " << static_cast<int>(method) << ": " << count << " times\n";
    }
    report << "\n";

    report << "Outlier Rejections:\n";
    for (const auto& [system_id, count] : metrics_.outlier_rejections) {
        report << "  " << system_id << ": " << count << " times\n";
    }

    report << "\nActive Conflicts: " << active_conflicts_.size() << "\n";
    for (const auto& conflict : active_conflicts_) {
        report << "  - " << conflict.sensor_type << ": "
               << conflict.max_deviation << "% deviation\n";
    }

    return report.str();
}

void SensorDataCoordinationModule::setSensorSourceEnabled(const std::string& system_id, bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (source_enabled_.find(system_id) != source_enabled_.end()) {
        source_enabled_[system_id] = enabled;
    }
}

std::map<std::string, double> SensorDataCoordinationModule::collectSensorReadings(
    const std::string& sensor_type,
    std::chrono::steady_clock::time_point timestamp) {

    std::map<std::string, double> readings;
    std::map<std::string, std::pair<double, std::chrono::steady_clock::time_point>> raw_readings;

    // Collect from all enabled sources
    for (const auto& [system_id, source] : sensor_sources_) {
        if (!source_enabled_[system_id]) continue;

        if (source->isSensorHealthy(sensor_type)) {
            auto [value, read_time] = source->getSensorReading(sensor_type);
            raw_readings[system_id] = {value, read_time};

            // Update quality metrics
            updateQualityMetrics(system_id, sensor_type, value);
        }
    }

    // Synchronize timestamps if needed
    readings = synchronizeSensorData(raw_readings, timestamp);

    return readings;
}

CoordinatedSensorResult SensorDataCoordinationModule::applyArbitration(
    const std::map<std::string, double>& readings,
    SensorArbitrationMethod method,
    const std::map<std::string, SensorQualityMetrics>& quality_metrics) {

    CoordinatedSensorResult result;
    result.method_used = method;

    if (readings.empty()) {
        result.arbitrated_value = 0.0;
        result.confidence = 0.0;
        return result;
    }

    // Detect outliers first
    auto outliers = detectOutliers(readings, config_.outlier_threshold_sigma);
    for (const auto& outlier : outliers) {
        result.rejected_sources.push_back(outlier);
        metrics_.outlier_rejections[outlier]++;
    }

    // Filter out outliers
    std::map<std::string, double> filtered_readings;
    for (const auto& [system_id, value] : readings) {
        if (outliers.find(system_id) == outliers.end()) {
            filtered_readings[system_id] = value;
        }
    }

    // Apply arbitration method
    switch (method) {
        case SensorArbitrationMethod::MEDIAN_SELECT: {
            std::vector<double> values;
            for (const auto& [_, value] : filtered_readings) {
                values.push_back(value);
            }
            std::sort(values.begin(), values.end());
            size_t n = values.size();
            if (n > 0) {
                result.arbitrated_value = (n % 2 == 0) ?
                    (values[n/2 - 1] + values[n/2]) / 2.0 : values[n/2];
                result.confidence = 0.9;
            }
            break;
        }

        case SensorArbitrationMethod::FAULT_TOLERANT_AVERAGE: {
            if (!filtered_readings.empty()) {
                double sum = 0.0;
                for (const auto& [_, value] : filtered_readings) {
                    sum += value;
                }
                result.arbitrated_value = sum / filtered_readings.size();
                result.confidence = static_cast<double>(filtered_readings.size()) / readings.size();
            }
            break;
        }

        case SensorArbitrationMethod::WEIGHTED_FUSION: {
            auto [value, confidence] = calculateWeightedFusion(filtered_readings, quality_metrics);
            result.arbitrated_value = value;
            result.confidence = confidence;
            break;
        }

        case SensorArbitrationMethod::KALMAN_FUSION: {
            auto [value, confidence] = applyKalmanFusion(filtered_readings, quality_metrics);
            result.arbitrated_value = value;
            result.confidence = confidence;
            break;
        }

        case SensorArbitrationMethod::MIN_SELECT: {
            if (!filtered_readings.empty()) {
                result.arbitrated_value = std::min_element(
                    filtered_readings.begin(),
                    filtered_readings.end(),
                    [](const auto& a, const auto& b) { return a.second < b.second; }
                )->second;
                result.confidence = 0.8; // Conservative selection
            }
            break;
        }

        case SensorArbitrationMethod::MAX_SELECT: {
            if (!filtered_readings.empty()) {
                result.arbitrated_value = std::max_element(
                    filtered_readings.begin(),
                    filtered_readings.end(),
                    [](const auto& a, const auto& b) { return a.second < b.second; }
                )->second;
                result.confidence = 0.8; // Conservative selection
            }
            break;
        }

        default:
            // Fallback to simple average
            if (!filtered_readings.empty()) {
                double sum = 0.0;
                for (const auto& [_, value] : filtered_readings) {
                    sum += value;
                }
                result.arbitrated_value = sum / filtered_readings.size();
                result.confidence = 0.7;
            }
    }

    // Record system contributions
    double total_weight = filtered_readings.size();
    for (const auto& [system_id, _] : filtered_readings) {
        result.system_contributions[system_id] = 1.0 / total_weight;
    }

    return result;
}

std::set<std::string> SensorDataCoordinationModule::detectOutliers(
    const std::map<std::string, double>& readings,
    double threshold_sigma) {

    std::set<std::string> outliers;

    if (readings.size() < 3) {
        // Need at least 3 readings for outlier detection
        return outliers;
    }

    // Calculate mean and standard deviation
    std::vector<double> values;
    for (const auto& [_, value] : readings) {
        values.push_back(value);
    }

    double mean = std::accumulate(values.begin(), values.end(), 0.0) / values.size();
    double sq_sum = std::inner_product(values.begin(), values.end(), values.begin(), 0.0);
    double stdev = std::sqrt(sq_sum / values.size() - mean * mean);

    // Mark outliers
    for (const auto& [system_id, value] : readings) {
        if (std::abs(value - mean) > threshold_sigma * stdev) {
            outliers.insert(system_id);
        }
    }

    return outliers;
}

void SensorDataCoordinationModule::updateQualityMetrics(
    const std::string& system_id,
    const std::string& sensor_type,
    double reading) {

    auto key = std::make_pair(system_id, sensor_type);
    auto& metrics = quality_metrics_[key];

    // Update timing
    auto now = std::chrono::steady_clock::now();
    auto time_since_last = std::chrono::duration_cast<std::chrono::milliseconds>(
        now - metrics.last_update).count();

    if (time_since_last > 0) {
        metrics.update_rate_hz = 1000.0 / time_since_last;
    }
    metrics.last_update = now;

    // Update noise level (simple running estimate)
    static std::map<std::pair<std::string, std::string>, double> last_values;
    auto value_key = std::make_pair(system_id, sensor_type);

    if (last_values.find(value_key) != last_values.end()) {
        double diff = std::abs(reading - last_values[value_key]);
        metrics.noise_level = 0.9 * metrics.noise_level + 0.1 * diff;
    }
    last_values[value_key] = reading;

    // Store history for drift detection
    auto history_key = system_id + "_" + sensor_type;
    sensor_history_[history_key].push_back(reading);

    // Keep history size manageable
    if (sensor_history_[history_key].size() > 100) {
        sensor_history_[history_key].erase(sensor_history_[history_key].begin());
    }

    // Simple drift detection
    if (sensor_history_[history_key].size() >= 10) {
        // Linear regression for drift
        size_t n = sensor_history_[history_key].size();
        double sum_x = 0, sum_y = 0, sum_xy = 0, sum_xx = 0;

        for (size_t i = 0; i < n; ++i) {
            sum_x += i;
            sum_y += sensor_history_[history_key][i];
            sum_xy += i * sensor_history_[history_key][i];
            sum_xx += i * i;
        }

        double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
        metrics.drift_rate = slope;
    }

    // Update confidence based on metrics
    metrics.confidence_level = 1.0;

    // Reduce confidence for high noise
    if (metrics.noise_level > config_.max_noise_threshold) {
        metrics.confidence_level *= 0.8;
    }

    // Reduce confidence for significant drift
    if (std::abs(metrics.drift_rate) > 0.1) {
        metrics.confidence_level *= 0.9;
    }

    // Reduce confidence for low update rate
    if (metrics.update_rate_hz < 10.0) {
        metrics.confidence_level *= 0.7;
    }
}

std::map<std::string, double> SensorDataCoordinationModule::synchronizeSensorData(
    const std::map<std::string, std::pair<double, std::chrono::steady_clock::time_point>>& readings,
    std::chrono::steady_clock::time_point target_time) {

    std::map<std::string, double> synchronized;

    for (const auto& [system_id, data] : readings) {
        auto [value, timestamp] = data;

        // Check if data is too old
        auto age = std::chrono::duration_cast<std::chrono::milliseconds>(target_time - timestamp);
        if (age > config_.max_sensor_age) {
            continue; // Skip old data
        }

        // For now, simple zero-order hold
        // In real implementation, could extrapolate based on trend
        synchronized[system_id] = value;
    }

    return synchronized;
}

std::pair<double, double> SensorDataCoordinationModule::applyKalmanFusion(
    const std::map<std::string, double>& readings,
    const std::map<std::string, SensorQualityMetrics>& quality_metrics) {

    // Simplified Kalman fusion
    // In real implementation, would have full Kalman filter per sensor

    double fused_value = 0.0;
    double total_weight = 0.0;

    for (const auto& [system_id, value] : readings) {
        double weight = 1.0;

        // Weight by confidence
        if (quality_metrics.find(system_id) != quality_metrics.end()) {
            weight = quality_metrics.at(system_id).confidence_level;
        }

        fused_value += value * weight;
        total_weight += weight;
    }

    if (total_weight > 0) {
        fused_value /= total_weight;
    }

    double confidence = std::min(1.0, total_weight / readings.size());

    return {fused_value, confidence};
}

std::pair<double, double> SensorDataCoordinationModule::calculateWeightedFusion(
    const std::map<std::string, double>& readings,
    const std::map<std::string, SensorQualityMetrics>& quality_metrics) {

    double weighted_sum = 0.0;
    double weight_sum = 0.0;

    for (const auto& [system_id, value] : readings) {
        double weight = 1.0;

        if (quality_metrics.find(system_id) != quality_metrics.end()) {
            const auto& metrics = quality_metrics.at(system_id);

            // Weight based on multiple factors
            weight = metrics.confidence_level;

            // Penalize high noise
            if (metrics.noise_level > 0) {
                weight *= 1.0 / (1.0 + metrics.noise_level);
            }

            // Penalize low update rate
            if (metrics.update_rate_hz < 50.0) {
                weight *= metrics.update_rate_hz / 50.0;
            }
        }

        weighted_sum += value * weight;
        weight_sum += weight;
    }

    double result = (weight_sum > 0) ? weighted_sum / weight_sum : 0.0;
    double confidence = (readings.size() > 0) ? weight_sum / readings.size() : 0.0;

    return {result, confidence};
}

bool SensorDataCoordinationModule::checkAccuracyRequirements(
    const CoordinatedSensorResult& result,
    const std::string& sensor_type) {

    // Check confidence threshold
    if (result.confidence < config_.min_confidence_threshold) {
        return false;
    }

    // Check minimum sources
    if (result.system_contributions.size() < config_.min_valid_sources) {
        return false;
    }

    // Sensor-specific accuracy requirements
    // These would come from DO-178C requirements in real implementation
    if (sensor_type == "airspeed") {
        // Airspeed must be within ±3 knots (from requirements)
        // Check variance among contributing systems
        if (!result.rejected_sources.empty()) {
            return false; // Any outlier in airspeed is concerning
        }
    } else if (sensor_type == "aoa") {
        // AoA must be within ±0.5 degrees
        // High confidence required
        if (result.confidence < 0.9) {
            return false;
        }
    } else if (sensor_type == "altitude") {
        // Altitude must be within ±10 feet
        // At least 2 valid sources required
        if (result.system_contributions.size() < 2) {
            return false;
        }
    }

    return true;
}

// Factory functions
std::unique_ptr<SensorDataCoordinationModule> createSensorCoordinator(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    const SensorDataCoordinationModule::Configuration& config) {

    return std::make_unique<SensorDataCoordinationModule>(framework, config);
}

std::unique_ptr<SensorDataCoordinationModule> createSensorCoordinator(
    std::shared_ptr<CrossSystemCoordinationFramework> framework,
    std::shared_ptr<DataFusionManager> fusion_mgr,
    const SensorDataCoordinationModule::Configuration& config) {

    return std::make_unique<SensorDataCoordinationModule>(
        framework, std::move(fusion_mgr), config);
}

SensorDataCoordinationModule::Configuration createDefaultSensorConfiguration() {
    SensorDataCoordinationModule::Configuration config;

    // Set default arbitration methods
    config.sensor_methods["airspeed"] = SensorArbitrationMethod::FAULT_TOLERANT_AVERAGE;
    config.sensor_methods["altitude"] = SensorArbitrationMethod::MEDIAN_SELECT;
    config.sensor_methods["aoa"] = SensorArbitrationMethod::WEIGHTED_FUSION;
    config.sensor_methods["pitch"] = SensorArbitrationMethod::KALMAN_FUSION;
    config.sensor_methods["roll"] = SensorArbitrationMethod::KALMAN_FUSION;
    config.sensor_methods["yaw"] = SensorArbitrationMethod::MEDIAN_SELECT;
    config.sensor_methods["vertical_speed"] = SensorArbitrationMethod::FAULT_TOLERANT_AVERAGE;

    // Conservative settings for safety
    config.max_sensor_deviation_percent = 5.0;
    config.outlier_threshold_sigma = 3.0;
    config.min_confidence_threshold = 0.7;
    config.min_valid_sources = 2;

    return config;
}

} // namespace ap
