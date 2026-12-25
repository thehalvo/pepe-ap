#include "time_synchronization.h"
#include "circular_angle_math.h"
#include "sensor_fusion_metadata.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <utility>

namespace ap {

TimeSynchronizationManager::TimeSynchronizationManager()
    : initialized_(false)
    , sync_sequence_counter_(0)
    , last_sync_time_(std::chrono::steady_clock::now())
    , initialization_time_(std::chrono::steady_clock::now()) {
    
    // Initialize performance metrics
    performance_metrics_.avg_sync_latency_ms = 0.0;
    performance_metrics_.max_sync_latency_ms = 0.0;
    performance_metrics_.min_sync_latency_ms = std::numeric_limits<double>::max();
    performance_metrics_.sync_success_rate = 0.0;
    performance_metrics_.total_sync_operations = 0;
    performance_metrics_.failed_sync_operations = 0;
    performance_metrics_.clock_drift_detections = 0;
    performance_metrics_.timing_compliance = true;
}

TimeSynchronizationManager::~TimeSynchronizationManager() {
    sensor_timing_map_.clear();
}

StatusCode TimeSynchronizationManager::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Clear any existing sensor registrations
    sensor_timing_map_.clear();
    
    // Reset metrics
    performance_metrics_ = SyncPerformanceMetrics{};
    performance_metrics_.min_sync_latency_ms = std::numeric_limits<double>::max();
    performance_metrics_.timing_compliance = true;
    
    sync_sequence_counter_ = 0;
    last_sync_time_ = std::chrono::steady_clock::now();
    initialization_time_ = last_sync_time_;
    
    initialized_ = true;
    
    return StatusCode::OK;
}

StatusCode TimeSynchronizationManager::registerSensor(const std::string& sensor_id, double nominal_rate_hz) {
    if (sensor_id.empty() || nominal_rate_hz <= 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if sensor is already registered
    if (sensor_timing_map_.find(sensor_id) != sensor_timing_map_.end()) {
        std::cerr << "WARNING: Sensor " << sensor_id << " already registered" << std::endl;
        return StatusCode::ERROR_ALREADY_EXISTS;
    }
    
    // Create new sensor timing info
    auto sensor_info = std::make_unique<SensorTimingInfo>(sensor_id, nominal_rate_hz);
    sensor_timing_map_[sensor_id] = std::move(sensor_info);
    
    std::cout << "Registered sensor " << sensor_id << " with nominal rate " << nominal_rate_hz << " Hz" << std::endl;
    
    return StatusCode::OK;
}

StatusCode TimeSynchronizationManager::addSensorData(const TimestampedSensorData& sensor_data) {
    auto arrival_time = std::chrono::steady_clock::now();
    
    if (sensor_data.sensor_id.empty() || !sensor_data.is_valid) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find sensor timing info
    auto sensor_it = sensor_timing_map_.find(sensor_data.sensor_id);
    if (sensor_it == sensor_timing_map_.end()) {
        std::cerr << "ERROR: Sensor " << sensor_data.sensor_id << " not registered" << std::endl;
        return StatusCode::ERROR_NOT_FOUND;
    }
    
    auto& sensor_info = sensor_it->second;
    
    // Create timestamped data with actual arrival time
    TimestampedSensorData timestamped_data = sensor_data;
    timestamped_data.arrival_time = arrival_time;
    
    // Add to sensor buffer
    sensor_info->data_buffer.push(timestamped_data);
    sensor_info->total_measurements++;
    sensor_info->last_update_time = arrival_time;
    
    // Limit buffer size to prevent memory buildup
    while (sensor_info->data_buffer.size() > MAX_BUFFER_SIZE) {
        sensor_info->data_buffer.pop();
    }
    
    // Detect clock drift periodically
    if (sensor_info->total_measurements % 10 == 0) {
        detectClockDrift(sensor_data.sensor_id);
    }
    
    return StatusCode::OK;
}

SynchronizedSensorData TimeSynchronizationManager::getSynchronizedData(
    std::chrono::steady_clock::time_point target_time) {
    
    auto sync_start_time = std::chrono::steady_clock::now();
    
    SynchronizedSensorData result;
    result.sync_sequence_number = ++sync_sequence_counter_;
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_ || sensor_timing_map_.empty()) {
        result.sync_quality_acceptable = false;
        updatePerformanceMetrics(0.0, false);
        return result;
    }
    
    std::vector<TimestampedSensorData> synchronized_data;
    double max_time_offset = 0.0;
    auto effective_target_time = target_time;

    size_t active_sensor_count = 0;
    bool all_active_sensors_have_data = true;
    std::vector<std::chrono::steady_clock::time_point> latest_sensor_times;
    for (const auto& [sensor_id, sensor_info] : sensor_timing_map_) {
        if (!sensor_info->is_active) {
            continue;
        }

        ++active_sensor_count;
        if (sensor_info->data_buffer.empty()) {
            all_active_sensors_have_data = false;
            continue;
        }

        latest_sensor_times.push_back(sensor_info->data_buffer.back().timestamp);
    }

    if (all_active_sensors_have_data &&
        latest_sensor_times.size() == active_sensor_count &&
        !latest_sensor_times.empty()) {
        const auto oldest_latest_time = *std::min_element(
            latest_sensor_times.begin(), latest_sensor_times.end());
        const auto newest_latest_time = *std::max_element(
            latest_sensor_times.begin(), latest_sensor_times.end());
        const double oldest_sample_age_ms = std::chrono::duration<double, std::milli>(
            target_time - oldest_latest_time).count();
        const double latest_sample_spread_ms = std::chrono::duration<double, std::milli>(
            newest_latest_time - oldest_latest_time).count();

        if (oldest_sample_age_ms > MAX_SYNC_WINDOW_MS &&
            oldest_sample_age_ms <= MAX_LATENCY_MS &&
            latest_sample_spread_ms <= MAX_SYNC_WINDOW_MS) {
            effective_target_time = oldest_latest_time;
        }
    }

    result.sync_timestamp = effective_target_time;
    
    // Collect data from all active sensors
    for (auto& [sensor_id, sensor_info] : sensor_timing_map_) {
        if (!sensor_info->is_active || sensor_info->data_buffer.empty()) {
            continue;
        }
        
        // Find data closest to target time
        TimestampedSensorData closest_data;
        double min_time_diff = std::numeric_limits<double>::max();
        bool found_data = false;
        
        // Search through buffered data
        std::queue<TimestampedSensorData> temp_buffer = sensor_info->data_buffer;
        while (!temp_buffer.empty()) {
            const auto& data = temp_buffer.front();
            
            double time_diff_ms = std::abs(std::chrono::duration<double, std::milli>(
                data.timestamp - effective_target_time).count());
            
            if (time_diff_ms < min_time_diff && time_diff_ms <= MAX_SYNC_WINDOW_MS) {
                min_time_diff = time_diff_ms;
                closest_data = data;
                found_data = true;
            }
            
            temp_buffer.pop();
        }
        
        if (found_data) {
            synchronized_data.push_back(closest_data);
            result.contributing_sensors.push_back(sensor_id);
            max_time_offset = std::max(max_time_offset, min_time_diff);
        }
    }
    
    result.max_time_offset_ms = max_time_offset;
    
    // Check if we have sufficient data for synchronization
    if (synchronized_data.empty()) {
        result.sync_quality_acceptable = false;
        updatePerformanceMetrics(0.0, false);
        return result;
    }
    
    // Combine sensor data from multiple sources
    result.fused_data = combineSensorData(synchronized_data);
    
    // Validate synchronization quality
    result.sync_quality_acceptable = validateSynchronizationQuality(result);
    
    // Calculate synchronization latency
    auto sync_end_time = std::chrono::steady_clock::now();
    double sync_latency_ms = std::chrono::duration<double, std::milli>(
        sync_end_time - sync_start_time).count();
    
    // Update performance metrics
    updatePerformanceMetrics(sync_latency_ms, result.sync_quality_acceptable);
    
    last_sync_time_ = sync_end_time;
    
    return result;
}

bool TimeSynchronizationManager::isSynchronizationValid() const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (!initialized_) {
        return false;
    }
    
    // Check if we have active sensors
    int active_sensor_count = 0;
    for (const auto& [sensor_id, sensor_info] : sensor_timing_map_) {
        if (sensor_info->is_active && !sensor_info->data_buffer.empty()) {
            active_sensor_count++;
        }
    }
    
    // Check timing compliance and sync success rate
    return active_sensor_count > 0 && 
           performance_metrics_.timing_compliance &&
           performance_metrics_.sync_success_rate > 0.8; // 80% success rate threshold
}

TimeSynchronizationManager::SyncPerformanceMetrics TimeSynchronizationManager::getPerformanceMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return performance_metrics_;
}

void TimeSynchronizationManager::clearOldData(double max_age_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto cutoff_time = std::chrono::steady_clock::now() - 
                      std::chrono::milliseconds(static_cast<int>(max_age_ms));
    
    for (auto& [sensor_id, sensor_info] : sensor_timing_map_) {
        // Remove old data from buffer
        while (!sensor_info->data_buffer.empty() && 
               sensor_info->data_buffer.front().timestamp < cutoff_time) {
            sensor_info->data_buffer.pop();
        }
    }
    
    // Clear old latency history
    if (latency_history_.size() > 1000) {
        latency_history_.resize(500);
    }
}

void TimeSynchronizationManager::detectClockDrift(const std::string& sensor_id) {
    auto sensor_it = sensor_timing_map_.find(sensor_id);
    if (sensor_it == sensor_timing_map_.end()) {
        return;
    }
    
    auto& sensor_info = sensor_it->second;
    
    // Simple drift detection based on expected vs actual timing
    auto current_time = std::chrono::steady_clock::now();
    double expected_interval_ms = 1000.0 / sensor_info->nominal_rate_hz;
    double actual_interval_ms = std::chrono::duration<double, std::milli>(
        current_time - sensor_info->last_update_time).count();
    
    double drift_ms = actual_interval_ms - expected_interval_ms;
    
    // Low-pass filter for drift estimation
    sensor_info->estimated_drift_ms = 0.9 * sensor_info->estimated_drift_ms + 0.1 * drift_ms;
    
    // Check if drift exceeds threshold
    if (std::abs(sensor_info->estimated_drift_ms) > CLOCK_DRIFT_THRESHOLD_MS) {
        performance_metrics_.clock_drift_detections++;
        performance_metrics_.sensor_drift_ms[sensor_id] = sensor_info->estimated_drift_ms;
        
        std::cerr << "WARNING: Clock drift detected for sensor " << sensor_id 
                  << ": " << sensor_info->estimated_drift_ms << "ms" << std::endl;
    }
}

bool TimeSynchronizationManager::validateSynchronizationQuality(const SynchronizedSensorData& sync_data) {
    // Check basic requirements
    if (sync_data.contributing_sensors.empty()) {
        return false;
    }
    
    // Check time offset within acceptable range
    if (sync_data.max_time_offset_ms > MAX_SYNC_WINDOW_MS) {
        return false;
    }
    
    // Validate sensor data reasonableness (reuse existing validation)
    // This would typically check sensor data ranges and consistency
    
    return true;
}

void TimeSynchronizationManager::updatePerformanceMetrics(double sync_latency_ms, bool sync_success) {
    performance_metrics_.total_sync_operations++;
    
    if (!sync_success) {
        performance_metrics_.failed_sync_operations++;
    }
    
    // Update success rate
    performance_metrics_.sync_success_rate = 
        1.0 - (static_cast<double>(performance_metrics_.failed_sync_operations) / 
               performance_metrics_.total_sync_operations);
    
    if (sync_success && sync_latency_ms > 0.0) {
        // Update latency metrics
        latency_history_.push_back(sync_latency_ms);
        
        performance_metrics_.max_sync_latency_ms = 
            std::max(performance_metrics_.max_sync_latency_ms, sync_latency_ms);
        
        performance_metrics_.min_sync_latency_ms = 
            std::min(performance_metrics_.min_sync_latency_ms, sync_latency_ms);
        
        // Calculate rolling average
        if (latency_history_.size() > 100) {
            latency_history_.erase(latency_history_.begin());
        }
        
        performance_metrics_.avg_sync_latency_ms = 
            std::accumulate(latency_history_.begin(), latency_history_.end(), 0.0) / 
            latency_history_.size();
        
        // Check timing compliance
        if (sync_latency_ms > MAX_LATENCY_MS) {
            performance_metrics_.timing_compliance = false;
        }
    }
}

SensorData TimeSynchronizationManager::combineSensorData(const std::vector<TimestampedSensorData>& sensor_data_list) {
    if (sensor_data_list.empty()) {
        return SensorData{};
    }
    
    if (sensor_data_list.size() == 1) {
        SensorData combined_data = sensor_data_list[0].data;
        combined_data.timestamp = sensor_data_list[0].timestamp;
        combined_data.state.timestamp = combined_data.timestamp;
        const auto source_oldest = combined_data.state.oldest_contributing_sample;
        combined_data.state.oldest_contributing_sample =
            source_oldest == std::chrono::steady_clock::time_point{}
                ? combined_data.timestamp
                : std::min(source_oldest, combined_data.timestamp);
        prepareSensorFusionMetadata(combined_data,
                                     sensor_data_list[0].sensor_id);
        addSensorSourceQuality(combined_data.fusion_metadata,
                               sensor_data_list[0].sensor_id,
                               combined_data.signalQuality,
                               sensorDataHasValidFields(combined_data));
        combined_data.fusion_metadata.valid =
            combined_data.fusion_metadata.valid ||
            sensor_data_list[0].is_valid;
        combined_data.fusion_metadata.fusion_time = combined_data.timestamp;
        return combined_data;
    }
    
    // Combine multiple sensor readings using weighted averaging
    SensorData combined_data;
    combined_data.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_data.state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    combined_data.fusion_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    
    // Initialize accumulators
    double total_weight = 0.0;
    double airspeed_weight = 0.0;
    double altitude_weight = 0.0;
    double attitude_weight = 0.0;
    double aoa_weight = 0.0;
    double sideslip_weight = 0.0;
    double rates_weight = 0.0;
    double weighted_airspeed = 0.0;
    double weighted_altitude = 0.0;
    double weighted_pitch = 0.0;
    double weighted_roll = 0.0;
    CircularAngleMean yaw_mean;
    CircularAngleMean heading_mean;
    double weighted_aoa = 0.0;
    double weighted_sideslip = 0.0;
    double weighted_pitch_rate = 0.0;
    double weighted_roll_rate = 0.0;
    double weighted_yaw_rate = 0.0;
    double weighted_nx = 0.0;
    double weighted_ny = 0.0;
    double weighted_nz = 0.0;
    double weighted_quality = 0.0;
    double weighted_confidence = 0.0;
    double weighted_uncertainty = 0.0;
    SensorFusionMetadata combined_metadata;
    combined_metadata.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    auto latest_timestamp = std::chrono::steady_clock::time_point{};
    auto oldest_contributing_sample = std::chrono::steady_clock::time_point{};
    
    // Validity flags
    bool any_airspeed_valid = false;
    bool any_altitude_valid = false;
    bool any_attitude_valid = false;
    bool any_aoa_valid = false;
    bool any_rates_valid = false;
    
    // Combine data with weights based on data quality/age
    for (const auto& timestamped_data : sensor_data_list) {
        SensorData data = timestamped_data.data;
        prepareSensorFusionMetadata(data, timestamped_data.sensor_id);
        const bool data_is_valid = sensorDataHasValidFields(data) ||
                                   timestamped_data.is_valid;
        mergeSensorFusionMetadata(combined_metadata, data.fusion_metadata);
        addSensorSourceQuality(combined_metadata,
                               timestamped_data.sensor_id,
                               data.fusion_metadata.quality_factor,
                               data_is_valid);
        combined_metadata.valid = combined_metadata.valid || data_is_valid;
        if (timestamped_data.timestamp > latest_timestamp) {
            latest_timestamp = timestamped_data.timestamp;
        }
        const auto source_oldest = data.state.oldest_contributing_sample ==
                std::chrono::steady_clock::time_point{}
            ? timestamped_data.timestamp
            : std::min(data.state.oldest_contributing_sample,
                       timestamped_data.timestamp);
        if (oldest_contributing_sample == std::chrono::steady_clock::time_point{} ||
            source_oldest < oldest_contributing_sample) {
            oldest_contributing_sample = source_oldest;
        }
        
        // Weight based on data freshness (newer data gets higher weight)
        double age_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - timestamped_data.timestamp).count();
        double weight = std::exp(-age_ms / 1000.0); // Exponential decay with 1 second time constant
        
        total_weight += weight;
        const double data_quality = clampSensorQuality(
            data.fusion_metadata.quality_factor > 0.0
                ? data.fusion_metadata.quality_factor
                : data.signalQuality);
        const double data_confidence = clampSensorQuality(
            data.fusion_metadata.confidence > 0.0
                ? data.fusion_metadata.confidence
                : data_quality);
        weighted_quality += weight * data_quality;
        weighted_confidence += weight * data_confidence;
        weighted_uncertainty += weight * std::max(
            0.0,
            std::isfinite(data.fusion_metadata.uncertainty)
                ? data.fusion_metadata.uncertainty
                : data.noiseLevel);
        
        if (data.airspeed_valid) {
            weighted_airspeed += weight * data.state.airspeed;
            airspeed_weight += weight;
            any_airspeed_valid = true;
        }
        
        if (data.altitude_valid) {
            weighted_altitude += weight * data.state.altitude;
            altitude_weight += weight;
            any_altitude_valid = true;
        }
        
        if (data.attitude_valid) {
            weighted_pitch += weight * data.state.attitude.pitch;
            weighted_roll += weight * data.state.attitude.roll;
            yaw_mean.add(data.state.attitude.yaw, weight);
            const double heading = data.state.heading == 0.0 &&
                                           data.state.attitude.yaw != 0.0
                                       ? data.state.attitude.yaw
                                       : data.state.heading;
            heading_mean.add(heading, weight);
            attitude_weight += weight;
            any_attitude_valid = true;
        }
        
        if (data.aoa_valid) {
            weighted_aoa += weight * data.state.angle_of_attack;
            aoa_weight += weight;
            any_aoa_valid = true;
        }

        if (data.sideslip_valid) {
            weighted_sideslip += weight * data.state.sideslip_angle;
            sideslip_weight += weight;
        }
        
        if (data.rates_valid) {
            weighted_pitch_rate += weight * data.state.pitch_rate;
            weighted_roll_rate += weight * data.state.roll_rate;
            weighted_yaw_rate += weight * data.state.yaw_rate;
            weighted_nx += weight * data.state.nx;
            weighted_ny += weight * data.state.ny;
            weighted_nz += weight * data.state.nz;
            rates_weight += weight;
            any_rates_valid = true;
        }
    }
    
    // Normalize weighted values
    if (total_weight > 0.0) {
        if (any_airspeed_valid) {
            combined_data.state.airspeed = weighted_airspeed / airspeed_weight;
            combined_data.airspeed_valid = true;
        }
        
        if (any_altitude_valid) {
            combined_data.state.altitude = weighted_altitude / altitude_weight;
            combined_data.altitude_valid = true;
        }
        
        if (any_attitude_valid) {
            combined_data.state.attitude.pitch = weighted_pitch / attitude_weight;
            combined_data.state.attitude.roll = weighted_roll / attitude_weight;
            combined_data.state.attitude.yaw = yaw_mean.value();
            combined_data.state.heading = heading_mean.value(
                combined_data.state.attitude.yaw);
            combined_data.attitude_valid = true;
        }
        
        if (any_aoa_valid) {
            combined_data.state.angle_of_attack = weighted_aoa / aoa_weight;
            combined_data.aoa_valid = true;
        }

        if (sideslip_weight > 0.0) {
            combined_data.state.sideslip_angle = weighted_sideslip / sideslip_weight;
            combined_data.sideslip_valid = true;
        }

        if (any_rates_valid) {
            combined_data.state.pitch_rate = weighted_pitch_rate / rates_weight;
            combined_data.state.roll_rate = weighted_roll_rate / rates_weight;
            combined_data.state.yaw_rate = weighted_yaw_rate / rates_weight;
            combined_data.state.nx = weighted_nx / rates_weight;
            combined_data.state.ny = weighted_ny / rates_weight;
            combined_data.state.nz = weighted_nz / rates_weight;
            combined_data.rates_valid = true;
        }
    }

    combined_data.timestamp = latest_timestamp;
    combined_data.state.timestamp = latest_timestamp;
    combined_data.state.oldest_contributing_sample = oldest_contributing_sample;
    if (combined_metadata.valid) {
        combined_metadata.quality_factor = clampSensorQuality(
            weighted_quality / total_weight);
        combined_metadata.confidence = clampSensorQuality(
            weighted_confidence / total_weight);
        combined_metadata.uncertainty = std::max(
            combined_metadata.uncertainty,
            std::max(0.0, weighted_uncertainty / total_weight));
        combined_metadata.fusion_time = latest_timestamp;
        combined_metadata.degraded = combined_metadata.degraded ||
                                     combined_metadata.quality_factor < 1.0;
        combined_data.fusion_metadata = std::move(combined_metadata);
        combined_data.signalQuality = combined_data.fusion_metadata.quality_factor;
        combined_data.state.sensor_degradation = std::max(
            combined_data.state.sensor_degradation,
            1.0 - combined_data.signalQuality);
    }
    
    return combined_data;
}

// ClockDriftDetector implementation

ClockDriftDetector::ClockDriftDetector(const std::string& sensor_id)
    : sensor_id_(sensor_id)
    , estimated_drift_ms_(0.0) {
}

void ClockDriftDetector::addTimingMeasurement(
    std::chrono::steady_clock::time_point measurement_time,
    std::chrono::steady_clock::time_point arrival_time) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    timing_window_.emplace(measurement_time, arrival_time);
    
    // Limit window size
    while (timing_window_.size() > DRIFT_WINDOW_SIZE) {
        timing_window_.pop();
    }
    
    // Calculate drift if we have sufficient data
    if (timing_window_.size() >= 10) {
        calculateDrift();
    }
}

double ClockDriftDetector::getEstimatedDrift() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return estimated_drift_ms_;
}

bool ClockDriftDetector::isDriftAcceptable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::abs(estimated_drift_ms_) <= (MAX_DRIFT_RATE_MS_PER_SEC * 1000.0); // Convert to ms/s
}

void ClockDriftDetector::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    while (!timing_window_.empty()) {
        timing_window_.pop();
    }
    estimated_drift_ms_ = 0.0;
}

void ClockDriftDetector::calculateDrift() {
    if (timing_window_.size() < 2) {
        return;
    }
    
    // Simple linear regression to estimate drift rate
    std::vector<double> latencies;
    std::vector<double> times;
    
    std::queue<TimingMeasurement> temp_window = timing_window_;
    auto start_time = temp_window.front().measurement_time;
    
    while (!temp_window.empty()) {
        const auto& measurement = temp_window.front();
        
        double time_since_start = std::chrono::duration<double>(
            measurement.measurement_time - start_time).count();
        
        latencies.push_back(measurement.latency_ms);
        times.push_back(time_since_start);
        
        temp_window.pop();
    }
    
    // Calculate linear regression slope (drift rate)
    size_t n = latencies.size();
    if (n < 2) return;
    
    double sum_x = std::accumulate(times.begin(), times.end(), 0.0);
    double sum_y = std::accumulate(latencies.begin(), latencies.end(), 0.0);
    double sum_xy = 0.0;
    double sum_x2 = 0.0;
    
    for (size_t i = 0; i < n; ++i) {
        sum_xy += times[i] * latencies[i];
        sum_x2 += times[i] * times[i];
    }
    
    double denominator = n * sum_x2 - sum_x * sum_x;
    if (std::abs(denominator) > 1e-10) {
        double slope = (n * sum_xy - sum_x * sum_y) / denominator;
        estimated_drift_ms_ = slope * 1000.0; // Convert to ms/s
    }
}

} // namespace ap
