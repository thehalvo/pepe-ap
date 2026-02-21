#include "sensor_accuracy_validation.h"
#include <cmath>
#include <algorithm>
#include <numeric>

namespace ap {

SensorAccuracyValidation::SensorAccuracyValidation() {
    // Initialize accuracy status
    current_status_.airspeed_accurate = true;
    current_status_.gps_position_accurate = true;
    current_status_.altitude_accurate = true;
    current_status_.heading_accurate = true;
    current_status_.roll_accurate = true;
    current_status_.pitch_accurate = true;
    current_status_.attitude_accurate = true;
    current_status_.overall_accurate = true;

    current_status_.airspeed_error_knots = 0.0;
    current_status_.gps_position_error_meters = 0.0;
    current_status_.altitude_error_feet = 0.0;
    current_status_.heading_error_degrees = 0.0;
    current_status_.roll_error_degrees = 0.0;
    current_status_.pitch_error_degrees = 0.0;

    current_status_.consecutive_airspeed_violations = 0;
    current_status_.consecutive_gps_violations = 0;
    current_status_.consecutive_altitude_violations = 0;
    current_status_.consecutive_heading_violations = 0;
    current_status_.consecutive_roll_violations = 0;
    current_status_.consecutive_pitch_violations = 0;

    current_status_.last_validation_time = std::chrono::steady_clock::now();

    // Initialize error history maps
    error_history_["airspeed"] = ErrorHistory();
    error_history_["gps"] = ErrorHistory();
    error_history_["altitude"] = ErrorHistory();
    error_history_["heading"] = ErrorHistory();
    error_history_["roll"] = ErrorHistory();
    error_history_["pitch"] = ErrorHistory();
}

bool SensorAccuracyValidation::validateAirspeedAccuracy(Knots measured_airspeed, Knots reference_airspeed) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    double error = std::abs(measured_airspeed - reference_airspeed);
    current_status_.airspeed_error_knots = error;
    
    bool accurate = error <= AIRSPEED_ACCURACY_TOLERANCE_KNOTS;
    
    if (!accurate) {
        current_status_.consecutive_airspeed_violations++;
    } else {
        current_status_.consecutive_airspeed_violations = 0;
    }
    
    current_status_.airspeed_accurate = accurate;
    updateAccuracyHistory("airspeed", error);
    
    return accurate;
}

bool SensorAccuracyValidation::validateGPSPositionAccuracy(const GPSPosition& gps_position) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Use reported GPS accuracy if available
    bool accurate = gps_position.horizontal_accuracy_meters <= GPS_POSITION_ACCURACY_TOLERANCE_METERS;
    
    current_status_.gps_position_error_meters = gps_position.horizontal_accuracy_meters;
    
    if (!accurate) {
        current_status_.consecutive_gps_violations++;
    } else {
        current_status_.consecutive_gps_violations = 0;
    }
    
    current_status_.gps_position_accurate = accurate;
    updateAccuracyHistory("gps", gps_position.horizontal_accuracy_meters);
    
    return accurate;
}

bool SensorAccuracyValidation::validateGPSPositionAccuracy(const GPSPosition& measured_position, 
                                                          const GPSPosition& reference_position) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    double distance = calculateGPSDistance(measured_position, reference_position);
    current_status_.gps_position_error_meters = distance;
    
    bool accurate = distance <= GPS_POSITION_ACCURACY_TOLERANCE_METERS;
    
    if (!accurate) {
        current_status_.consecutive_gps_violations++;
    } else {
        current_status_.consecutive_gps_violations = 0;
    }
    
    current_status_.gps_position_accurate = accurate;
    updateAccuracyHistory("gps", distance);
    
    return accurate;
}

bool SensorAccuracyValidation::validateAltitudeAccuracy(Feet measured_altitude, Feet reference_altitude) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    double error = std::abs(measured_altitude - reference_altitude);
    current_status_.altitude_error_feet = error;
    
    bool accurate = error <= ALTITUDE_ACCURACY_TOLERANCE_FEET;
    
    if (!accurate) {
        current_status_.consecutive_altitude_violations++;
    } else {
        current_status_.consecutive_altitude_violations = 0;
    }
    
    current_status_.altitude_accurate = accurate;
    updateAccuracyHistory("altitude", error);
    
    return accurate;
}

bool SensorAccuracyValidation::validateHeadingAccuracy(Degrees measured_heading, Degrees reference_heading) {
    std::lock_guard<std::mutex> lock(mutex_);

    double diff = measured_heading - reference_heading;
    double error = std::abs(normalizeHeadingDifference(diff));
    current_status_.heading_error_degrees = error;

    bool accurate = error <= HEADING_ACCURACY_TOLERANCE_DEGREES;

    if (!accurate) {
        current_status_.consecutive_heading_violations++;
    } else {
        current_status_.consecutive_heading_violations = 0;
    }

    current_status_.heading_accurate = accurate;
    updateAccuracyHistory("heading", error);

    return accurate;
}

bool SensorAccuracyValidation::validateRollAccuracy(Degrees measured_roll, Degrees reference_roll) {
    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_roll - reference_roll);
    current_status_.roll_error_degrees = error;

    bool accurate = error <= ATTITUDE_ACCURACY_TOLERANCE_DEGREES;

    if (!accurate) {
        current_status_.consecutive_roll_violations++;
    } else {
        current_status_.consecutive_roll_violations = 0;
    }

    current_status_.roll_accurate = accurate;
    updateAccuracyHistory("roll", error);

    // Update combined attitude accuracy
    current_status_.attitude_accurate = current_status_.roll_accurate && current_status_.pitch_accurate;

    return accurate;
}

bool SensorAccuracyValidation::validatePitchAccuracy(Degrees measured_pitch, Degrees reference_pitch) {
    std::lock_guard<std::mutex> lock(mutex_);

    double error = std::abs(measured_pitch - reference_pitch);
    current_status_.pitch_error_degrees = error;

    bool accurate = error <= ATTITUDE_ACCURACY_TOLERANCE_DEGREES;

    if (!accurate) {
        current_status_.consecutive_pitch_violations++;
    } else {
        current_status_.consecutive_pitch_violations = 0;
    }

    current_status_.pitch_accurate = accurate;
    updateAccuracyHistory("pitch", error);

    // Update combined attitude accuracy
    current_status_.attitude_accurate = current_status_.roll_accurate && current_status_.pitch_accurate;

    return accurate;
}

bool SensorAccuracyValidation::validateAttitudeAccuracy(const Attitude& measured_attitude,
                                                         const Attitude& reference_attitude) {
    // Validate roll and pitch separately per PR-SIF-06
    // Note: We unlock and relock between calls since each method takes the lock
    bool roll_accurate = validateRollAccuracy(measured_attitude.roll, reference_attitude.roll);
    bool pitch_accurate = validatePitchAccuracy(measured_attitude.pitch, reference_attitude.pitch);

    return roll_accurate && pitch_accurate;
}

SensorAccuracyValidation::AccuracyStatus SensorAccuracyValidation::validateAllAccuracy(
    const SensorData& sensor_data, const SensorData* reference_data) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_status_.last_validation_time = std::chrono::steady_clock::now();
    
    // If reference data is provided, validate against it
    if (reference_data) {
        if (sensor_data.airspeed_valid && reference_data->airspeed_valid) {
            validateAirspeedAccuracy(sensor_data.airspeed_knots, reference_data->airspeed_knots);
        }
        
        if (sensor_data.altitude_valid && reference_data->altitude_valid) {
            validateAltitudeAccuracy(sensor_data.altitude_ft, reference_data->altitude_ft);
        }
        
        if (sensor_data.attitude_valid && reference_data->attitude_valid) {
            validateHeadingAccuracy(sensor_data.attitude.yaw_deg, reference_data->attitude.yaw_deg);
        }
    }
    
    // Update overall accuracy status including attitude per PR-SIF-06
    current_status_.overall_accurate = current_status_.airspeed_accurate &&
                                     current_status_.gps_position_accurate &&
                                     current_status_.altitude_accurate &&
                                     current_status_.heading_accurate &&
                                     current_status_.attitude_accurate;

    return current_status_;
}

SensorAccuracyValidation::AccuracyStatus SensorAccuracyValidation::getAccuracyStatus() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_status_;
}

void SensorAccuracyValidation::resetViolationCounters() {
    std::lock_guard<std::mutex> lock(mutex_);

    current_status_.consecutive_airspeed_violations = 0;
    current_status_.consecutive_gps_violations = 0;
    current_status_.consecutive_altitude_violations = 0;
    current_status_.consecutive_heading_violations = 0;
    current_status_.consecutive_roll_violations = 0;
    current_status_.consecutive_pitch_violations = 0;
}

bool SensorAccuracyValidation::meetsAccuracyRequirements() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return current_status_.overall_accurate;
}

SensorAccuracyValidation::AccuracyTrend SensorAccuracyValidation::getAccuracyTrend() const {
    std::lock_guard<std::mutex> lock(mutex_);

    AccuracyTrend trend;
    trend.airspeed_error_trend = calculateErrorTrend("airspeed");
    trend.gps_error_trend = calculateErrorTrend("gps");
    trend.altitude_error_trend = calculateErrorTrend("altitude");
    trend.heading_error_trend = calculateErrorTrend("heading");
    trend.roll_error_trend = calculateErrorTrend("roll");
    trend.pitch_error_trend = calculateErrorTrend("pitch");

    // Check if any parameter shows degrading accuracy (including attitude per PR-SIF-06)
    trend.degrading_accuracy = (trend.airspeed_error_trend > TREND_THRESHOLD ||
                               trend.gps_error_trend > TREND_THRESHOLD ||
                               trend.altitude_error_trend > TREND_THRESHOLD ||
                               trend.heading_error_trend > TREND_THRESHOLD ||
                               trend.roll_error_trend > TREND_THRESHOLD ||
                               trend.pitch_error_trend > TREND_THRESHOLD);

    return trend;
}

double SensorAccuracyValidation::calculateGPSDistance(const GPSPosition& pos1, const GPSPosition& pos2) const {
    // Haversine formula for great circle distance
    const double R = 6371000.0; // Earth radius in meters
    
    double lat1_rad = pos1.latitude_deg * M_PI / 180.0;
    double lat2_rad = pos2.latitude_deg * M_PI / 180.0;
    double dlat_rad = (pos2.latitude_deg - pos1.latitude_deg) * M_PI / 180.0;
    double dlon_rad = (pos2.longitude_deg - pos1.longitude_deg) * M_PI / 180.0;
    
    double a = sin(dlat_rad/2) * sin(dlat_rad/2) +
               cos(lat1_rad) * cos(lat2_rad) *
               sin(dlon_rad/2) * sin(dlon_rad/2);
    
    double c = 2 * atan2(sqrt(a), sqrt(1-a));
    
    return R * c;
}

double SensorAccuracyValidation::normalizeHeadingDifference(double heading_diff) const {
    // Normalize to [-180, 180] range
    while (heading_diff > 180.0) {
        heading_diff -= 360.0;
    }
    while (heading_diff < -180.0) {
        heading_diff += 360.0;
    }
    return heading_diff;
}

void SensorAccuracyValidation::updateAccuracyHistory(const std::string& parameter, double error) {
    auto& history = error_history_[parameter];
    auto now = std::chrono::steady_clock::now();
    
    // Add new value
    history.values.push_back(error);
    history.timestamps.push_back(now);
    
    // Remove old values beyond history size
    while (history.values.size() > ACCURACY_HISTORY_SIZE) {
        history.values.pop_front();
        history.timestamps.pop_front();
    }
    
    // Remove values older than the time window
    auto cutoff_time = now - std::chrono::seconds(static_cast<int>(ACCURACY_CHECK_WINDOW_SECONDS));
    while (!history.timestamps.empty() && history.timestamps.front() < cutoff_time) {
        history.values.pop_front();
        history.timestamps.pop_front();
    }
}

double SensorAccuracyValidation::calculateErrorTrend(const std::string& parameter) const {
    auto it = error_history_.find(parameter);
    if (it == error_history_.end() || it->second.values.size() < MIN_SAMPLES_FOR_TREND) {
        return 0.0; // Not enough data for trend
    }
    
    const auto& values = it->second.values;
    
    // Simple linear regression to find trend
    int n = values.size();
    double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_xx = 0.0;
    
    for (int i = 0; i < n; ++i) {
        double x = static_cast<double>(i);
        double y = values[i];
        sum_x += x;
        sum_y += y;
        sum_xy += x * y;
        sum_xx += x * x;
    }
    
    double slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x);
    
    // Normalize slope to percentage change
    double avg_error = sum_y / n;
    if (avg_error > 0.0) {
        return slope / avg_error;
    }
    
    return 0.0;
}

} // namespace ap