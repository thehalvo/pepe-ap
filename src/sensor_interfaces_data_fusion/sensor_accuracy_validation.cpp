#include "sensor_accuracy_validation.h"
#include "circular_angle_math.h"
#include <cmath>
#include <algorithm>
#include <limits>
#include <numeric>

namespace ap {

namespace {

bool validGPSCoordinates(double latitude_deg, double longitude_deg) {
    return std::isfinite(latitude_deg) && std::isfinite(longitude_deg) &&
           std::abs(latitude_deg) <= 90.0 &&
           std::abs(longitude_deg) <= 180.0;
}

SensorData normalizeAccuracyInput(const SensorData& input) {
    SensorData normalized = input;

    if (normalized.airspeed_valid && normalized.airspeed_knots == 0.0 &&
        normalized.state.airspeed != 0.0) {
        normalized.airspeed_knots = normalized.state.airspeed;
    }
    if (normalized.altitude_valid && normalized.altitude_ft == 0.0 &&
        normalized.state.altitude != 0.0) {
        normalized.altitude_ft = normalized.state.altitude;
    }
    if (normalized.attitude_valid && normalized.attitude.roll == 0.0 &&
        normalized.attitude.pitch == 0.0 && normalized.attitude.yaw == 0.0 &&
        (normalized.state.attitude.roll != 0.0 ||
         normalized.state.attitude.pitch != 0.0 ||
         normalized.state.attitude.yaw != 0.0)) {
        normalized.attitude = normalized.state.attitude;
    }
    if (normalized.aoa_valid && normalized.aoa_deg == 0.0 &&
        normalized.state.angle_of_attack != 0.0) {
        normalized.aoa_deg = normalized.state.angle_of_attack;
    }
    if (normalized.gps_valid && normalized.gps_latitude_deg == 0.0 &&
        normalized.gps_longitude_deg == 0.0 &&
        (normalized.state.position.latitude != 0.0 ||
         normalized.state.position.longitude != 0.0)) {
        normalized.gps_latitude_deg = normalized.state.position.latitude;
        normalized.gps_longitude_deg = normalized.state.position.longitude;
    }

    return normalized;
}

}

SensorAccuracyValidation::SensorAccuracyValidation() {
    // Initialize accuracy status
    current_status_.airspeed_accurate = false;
    current_status_.gps_position_accurate = true;
    current_status_.altitude_accurate = true;
    current_status_.heading_accurate = true;
    current_status_.roll_accurate = true;
    current_status_.pitch_accurate = true;
    current_status_.attitude_accurate = true;
    current_status_.aoa_accurate = true;
    current_status_.overall_accurate = false;

    current_status_.reference_data_available = false;
    current_status_.reference_based_compliance = false;
    current_status_.airspeed_reference_available = false;
    current_status_.gps_reference_available = false;
    current_status_.gps_accuracy_measurement_available = false;
    current_status_.gps_accuracy_input_valid = false;
    current_status_.altitude_reference_available = false;
    current_status_.heading_reference_available = false;
    current_status_.roll_reference_available = false;
    current_status_.pitch_reference_available = false;
    current_status_.aoa_reference_available = false;

    current_status_.airspeed_error_knots = 0.0;
    current_status_.gps_position_error_meters = 0.0;
    current_status_.altitude_error_feet = 0.0;
    current_status_.heading_error_degrees = 0.0;
    current_status_.roll_error_degrees = 0.0;
    current_status_.pitch_error_degrees = 0.0;
    current_status_.aoa_error_degrees = 0.0;

    current_status_.consecutive_airspeed_violations = 0;
    current_status_.consecutive_gps_violations = 0;
    current_status_.consecutive_altitude_violations = 0;
    current_status_.consecutive_heading_violations = 0;
    current_status_.consecutive_roll_violations = 0;
    current_status_.consecutive_pitch_violations = 0;
    current_status_.consecutive_aoa_violations = 0;

    current_status_.last_validation_time = std::chrono::steady_clock::now();

    // Initialize error history maps
    error_history_["airspeed"] = ErrorHistory();
    error_history_["gps"] = ErrorHistory();
    error_history_["altitude"] = ErrorHistory();
    error_history_["heading"] = ErrorHistory();
    error_history_["roll"] = ErrorHistory();
    error_history_["pitch"] = ErrorHistory();
    error_history_["aoa"] = ErrorHistory();
}

SensorAccuracyValidation::ReferenceAssessment
SensorAccuracyValidation::assessReferenceSample(
    const SensorData& reference,
    const SensorFusionMetadata& measured,
    TimePoint measured_timestamp,
    TimePoint now) {
    ReferenceAssessment assessment;
    const auto& metadata = reference.fusion_metadata;
    assessment.source_id = metadata.source_id;

    const auto reference_quality = std::find_if(
        metadata.source_quality.begin(), metadata.source_quality.end(),
        [&assessment](const SensorSourceQuality& value) {
            return value.source_id == assessment.source_id;
        });
    const bool quality_valid =
        std::isfinite(reference.signalQuality) && reference.signalQuality > 0.0 &&
        reference.signalQuality <= 1.0 && metadata.valid &&
        metadata.origin == reference.origin &&
        std::isfinite(metadata.quality_factor) &&
        metadata.quality_factor > 0.0 && metadata.quality_factor <= 1.0 &&
        std::isfinite(metadata.confidence) && metadata.confidence > 0.0 &&
        metadata.confidence <= 1.0 && std::isfinite(metadata.uncertainty) &&
        metadata.uncertainty >= 0.0 &&
        reference_quality != metadata.source_quality.end() &&
        reference_quality->valid &&
        std::isfinite(reference_quality->quality_factor) &&
        reference_quality->quality_factor > 0.0 &&
        reference_quality->quality_factor <= 1.0;
    const bool provenance_valid = !assessment.source_id.empty() &&
        std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(),
                  assessment.source_id) == metadata.rejected_sources.end() &&
        std::find(metadata.contributing_sources.begin(),
                  metadata.contributing_sources.end(), assessment.source_id) !=
            metadata.contributing_sources.end();
    if (!quality_valid || !provenance_valid) {
        assessment.status = ReferenceStatus::INVALID;
        return assessment;
    }

    const auto acquired = reference.state.oldest_contributing_sample == TimePoint{}
        ? reference.timestamp : reference.state.oldest_contributing_sample;
    if (reference.timestamp == TimePoint{} || measured_timestamp == TimePoint{} ||
        now == TimePoint{} || reference.timestamp > now || measured_timestamp > now ||
        acquired > reference.timestamp || acquired <= now - MAX_REFERENCE_AGE ||
        measured_timestamp <= now - MAX_REFERENCE_AGE) {
        assessment.status = ReferenceStatus::STALE;
        return assessment;
    }
    const auto time_skew = reference.timestamp >= measured_timestamp
        ? reference.timestamp - measured_timestamp
        : measured_timestamp - reference.timestamp;
    if (time_skew > MAX_REFERENCE_SKEW) {
        assessment.status = ReferenceStatus::STALE;
        return assessment;
    }

    const auto& contributors = measured.contributing_sources;
    const bool shared_source = (measured.source_id.empty() && contributors.empty()) ||
        std::any_of(metadata.contributing_sources.begin(), metadata.contributing_sources.end(),
            [&](const std::string& id) {
                return id.empty() || id == measured.source_id ||
                    std::find(contributors.begin(), contributors.end(), id) != contributors.end();
            });
    assessment.status = shared_source
        ? ReferenceStatus::NON_INDEPENDENT
        : ReferenceStatus::VALID;
    return assessment;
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

    const bool input_valid =
        validGPSCoordinates(gps_position.latitude_deg,
                            gps_position.longitude_deg) &&
        std::isfinite(gps_position.horizontal_accuracy_meters) &&
        gps_position.horizontal_accuracy_meters >= 0.0;
    const double error = input_valid
        ? gps_position.horizontal_accuracy_meters
        : std::numeric_limits<double>::infinity();
    const bool accurate = input_valid &&
        error <= GPS_POSITION_ACCURACY_TOLERANCE_METERS;

    current_status_.gps_accuracy_measurement_available = true;
    current_status_.gps_accuracy_input_valid = input_valid;
    current_status_.gps_position_error_meters = error;
    
    if (!accurate) {
        current_status_.consecutive_gps_violations++;
    } else {
        current_status_.consecutive_gps_violations = 0;
    }
    
    current_status_.gps_position_accurate = accurate;
    updateAccuracyHistory(
        "gps", input_valid ? error : GPS_POSITION_ACCURACY_TOLERANCE_METERS + 1.0);
    
    return accurate;
}

bool SensorAccuracyValidation::validateGPSPositionAccuracy(const GPSPosition& measured_position, 
                                                          const GPSPosition& reference_position) {
    std::lock_guard<std::mutex> lock(mutex_);

    const bool input_valid =
        validGPSCoordinates(measured_position.latitude_deg,
                            measured_position.longitude_deg) &&
        validGPSCoordinates(reference_position.latitude_deg,
                            reference_position.longitude_deg);
    const double distance = input_valid
        ? calculateGPSDistance(measured_position, reference_position)
        : std::numeric_limits<double>::infinity();
    current_status_.gps_position_error_meters = distance;
    current_status_.gps_accuracy_measurement_available = true;
    current_status_.gps_accuracy_input_valid = input_valid;

    const bool accurate = input_valid &&
        std::isfinite(distance) &&
        distance <= GPS_POSITION_ACCURACY_TOLERANCE_METERS;
    
    if (!accurate) {
        current_status_.consecutive_gps_violations++;
    } else {
        current_status_.consecutive_gps_violations = 0;
    }
    
    current_status_.gps_position_accurate = accurate;
    updateAccuracyHistory(
        "gps", std::isfinite(distance)
            ? distance
            : GPS_POSITION_ACCURACY_TOLERANCE_METERS + 1.0);
    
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

    const bool input_valid = std::isfinite(measured_roll) &&
                             std::isfinite(reference_roll);
    const double error = input_valid
        ? std::abs(circularDifferenceDegrees(measured_roll, reference_roll))
        : std::numeric_limits<double>::infinity();
    current_status_.roll_error_degrees = error;

    const bool accurate = error <= ATTITUDE_ACCURACY_TOLERANCE_DEGREES;

    if (!accurate) {
        current_status_.consecutive_roll_violations++;
    } else {
        current_status_.consecutive_roll_violations = 0;
    }

    current_status_.roll_accurate = accurate;
    if (std::isfinite(error)) {
        updateAccuracyHistory("roll", error);
    }

    // Update combined attitude accuracy
    current_status_.attitude_accurate = current_status_.roll_accurate && current_status_.pitch_accurate;

    return accurate;
}

bool SensorAccuracyValidation::validatePitchAccuracy(Degrees measured_pitch, Degrees reference_pitch) {
    std::lock_guard<std::mutex> lock(mutex_);

    const bool input_valid = std::isfinite(measured_pitch) &&
                             std::isfinite(reference_pitch);
    const double error = input_valid
        ? std::abs(measured_pitch - reference_pitch)
        : std::numeric_limits<double>::infinity();
    current_status_.pitch_error_degrees = error;

    const bool accurate = error <= ATTITUDE_ACCURACY_TOLERANCE_DEGREES;

    if (!accurate) {
        current_status_.consecutive_pitch_violations++;
    } else {
        current_status_.consecutive_pitch_violations = 0;
    }

    current_status_.pitch_accurate = accurate;
    if (std::isfinite(error)) {
        updateAccuracyHistory("pitch", error);
    }

    // Update combined attitude accuracy
    current_status_.attitude_accurate = current_status_.roll_accurate && current_status_.pitch_accurate;

    return accurate;
}

bool SensorAccuracyValidation::validateAoAAccuracy(Degrees measured_aoa, Degrees reference_aoa) {
    std::lock_guard<std::mutex> lock(mutex_);

    const double error = std::abs(measured_aoa - reference_aoa);
    current_status_.aoa_error_degrees = error;

    const bool accurate = error <= AOA_ACCURACY_TOLERANCE_DEGREES;
    if (!accurate) {
        current_status_.consecutive_aoa_violations++;
    } else {
        current_status_.consecutive_aoa_violations = 0;
    }

    current_status_.aoa_accurate = accurate;
    updateAccuracyHistory("aoa", error);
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

    const SensorData measured = normalizeAccuracyInput(sensor_data);
    std::optional<SensorData> normalized_reference;
    if (reference_data) {
        normalized_reference = normalizeAccuracyInput(*reference_data);
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        current_status_.last_validation_time = std::chrono::steady_clock::now();
        current_status_.reference_data_available = reference_data != nullptr;
        current_status_.reference_based_compliance = false;
        current_status_.airspeed_reference_available = false;
        current_status_.gps_reference_available = false;
        current_status_.gps_accuracy_measurement_available = false;
        current_status_.gps_accuracy_input_valid = false;
        current_status_.altitude_reference_available = false;
        current_status_.heading_reference_available = false;
        current_status_.roll_reference_available = false;
        current_status_.pitch_reference_available = false;
        current_status_.aoa_reference_available = false;

        current_status_.airspeed_accurate = false;
        current_status_.gps_position_accurate = !measured.gps_valid;
        current_status_.altitude_accurate = !measured.altitude_valid;
        current_status_.heading_accurate = !measured.attitude_valid;
        current_status_.roll_accurate = !measured.attitude_valid;
        current_status_.pitch_accurate = !measured.attitude_valid;
        current_status_.attitude_accurate = !measured.attitude_valid;
        current_status_.aoa_accurate = !measured.aoa_valid;
    }

    if (!normalized_reference) {
        std::lock_guard<std::mutex> lock(mutex_);
        current_status_.overall_accurate = false;
        return current_status_;
    }

    bool reference_fields_complete = true;
    bool overall_accurate = true;

    if (measured.airspeed_valid) {
        const auto assessment = assessReferenceSample(
            *normalized_reference, measured.fusion_metadata, measured.timestamp,
            std::chrono::steady_clock::now());
        if (normalized_reference->airspeed_valid &&
            assessment.status == ReferenceStatus::VALID) {
            const bool accurate = validateAirspeedAccuracy(
                measured.airspeed_knots, normalized_reference->airspeed_knots);
            std::lock_guard<std::mutex> lock(mutex_);
            current_status_.airspeed_reference_available = true;
            reference_fields_complete = reference_fields_complete && accurate;
            overall_accurate = overall_accurate && accurate;
        } else {
            reference_fields_complete = false;
            overall_accurate = false;
        }
    }

    if (measured.gps_valid) {
        if (normalized_reference->gps_valid) {
            GPSPosition measured_position;
            measured_position.latitude_deg = measured.gps_latitude_deg;
            measured_position.longitude_deg = measured.gps_longitude_deg;
            measured_position.altitude_meters = 0.0;
            measured_position.horizontal_accuracy_meters = 0.0;
            measured_position.vertical_accuracy_meters = 0.0;
            measured_position.timestamp = std::chrono::steady_clock::now();

            GPSPosition reference_position;
            reference_position.latitude_deg = normalized_reference->gps_latitude_deg;
            reference_position.longitude_deg = normalized_reference->gps_longitude_deg;
            reference_position.altitude_meters = 0.0;
            reference_position.horizontal_accuracy_meters = 0.0;
            reference_position.vertical_accuracy_meters = 0.0;
            reference_position.timestamp = std::chrono::steady_clock::now();

            const bool accurate = validateGPSPositionAccuracy(
                measured_position, reference_position);
            std::lock_guard<std::mutex> lock(mutex_);
            current_status_.gps_reference_available = true;
            reference_fields_complete = reference_fields_complete && accurate;
            overall_accurate = overall_accurate && accurate;
        } else {
            reference_fields_complete = false;
            overall_accurate = false;
        }
    }

    if (measured.altitude_valid) {
        if (normalized_reference->altitude_valid) {
            const bool accurate = validateAltitudeAccuracy(
                measured.altitude_ft, normalized_reference->altitude_ft);
            std::lock_guard<std::mutex> lock(mutex_);
            current_status_.altitude_reference_available = true;
            reference_fields_complete = reference_fields_complete && accurate;
            overall_accurate = overall_accurate && accurate;
        } else {
            reference_fields_complete = false;
            overall_accurate = false;
        }
    }

    if (measured.attitude_valid) {
        if (normalized_reference->attitude_valid) {
            const bool roll_accurate = validateRollAccuracy(
                measured.attitude.roll, normalized_reference->attitude.roll);
            const bool pitch_accurate = validatePitchAccuracy(
                measured.attitude.pitch, normalized_reference->attitude.pitch);
            const bool heading_accurate = validateHeadingAccuracy(
                measured.attitude.yaw, normalized_reference->attitude.yaw);
            std::lock_guard<std::mutex> lock(mutex_);
            current_status_.roll_reference_available = true;
            current_status_.pitch_reference_available = true;
            current_status_.heading_reference_available = true;
            reference_fields_complete = reference_fields_complete &&
                                        roll_accurate && pitch_accurate &&
                                        heading_accurate;
            overall_accurate = overall_accurate && roll_accurate &&
                               pitch_accurate && heading_accurate;
        } else {
            reference_fields_complete = false;
            overall_accurate = false;
        }
    }

    if (measured.aoa_valid) {
        if (normalized_reference->aoa_valid) {
            const bool accurate = validateAoAAccuracy(
                measured.aoa_deg, normalized_reference->aoa_deg);
            std::lock_guard<std::mutex> lock(mutex_);
            current_status_.aoa_reference_available = true;
            reference_fields_complete = reference_fields_complete && accurate;
            overall_accurate = overall_accurate && accurate;
        } else {
            reference_fields_complete = false;
            overall_accurate = false;
        }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    current_status_.overall_accurate = overall_accurate &&
        (measured.airspeed_valid || measured.gps_valid || measured.altitude_valid ||
         measured.attitude_valid || measured.aoa_valid);
    current_status_.reference_based_compliance =
        reference_fields_complete &&
        (current_status_.airspeed_reference_available ||
         current_status_.gps_reference_available ||
         current_status_.altitude_reference_available ||
         current_status_.heading_reference_available ||
         current_status_.roll_reference_available ||
         current_status_.pitch_reference_available ||
         current_status_.aoa_reference_available) &&
        current_status_.overall_accurate;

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
    current_status_.consecutive_aoa_violations = 0;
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
    if (!validGPSCoordinates(pos1.latitude_deg, pos1.longitude_deg) ||
        !validGPSCoordinates(pos2.latitude_deg, pos2.longitude_deg)) {
        return std::numeric_limits<double>::infinity();
    }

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
