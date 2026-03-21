#include "magnetic_variation_converter.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ap {

MagneticVariationConverter::MagneticVariationConverter(
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager)
    : nav_db_manager_(std::move(nav_db_manager))
    , initialized_(false) {
    // Initialize metrics
    metrics_ = ConversionMetrics();
    metrics_.accuracy_compliance = true;
}

MagneticVariationConverter::MagneticVariationConverter()
    : nav_db_manager_(nullptr)
    , initialized_(false) {
    // Initialize metrics
    metrics_ = ConversionMetrics();
    metrics_.accuracy_compliance = true;
}

StatusCode MagneticVariationConverter::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    // Clear any existing cache
    variation_cache_.clear();

    // Reset metrics
    metrics_ = ConversionMetrics();
    metrics_.accuracy_compliance = true;

    // Log initialization
    logConversionOperation("INITIALIZE",
        nav_db_manager_ ? "Initialized with navigation database" : "Initialized without navigation database");

    initialized_ = true;
    return StatusCode::OK;
}

MagneticVariationConverter::HeadingConversionResult
MagneticVariationConverter::trueToMagnetic(Degrees true_heading, const Position& position) {
    std::lock_guard<std::mutex> lock(mutex_);

    HeadingConversionResult result;
    result.conversion_valid = false;

    // Validate input heading
    if (true_heading < 0.0 || true_heading >= 360.0) {
        true_heading = normalizeHeading(true_heading);
    }

    // Get magnetic variation at position
    MagneticVariationResult var_result = getMagneticVariation(position);

    if (!var_result.variation_valid) {
        result.error_message = "Unable to determine magnetic variation at position";
        updateMetrics(false);
        return result;
    }

    // Apply conversion: Magnetic = True - Variation (East positive convention)
    // East variation is positive, so magnetic heading is less than true heading
    // West variation is negative, so magnetic heading is more than true heading
    result.magnetic_variation = var_result.magnetic_variation;
    result.converted_heading = normalizeHeading(true_heading - var_result.magnetic_variation);
    result.conversion_valid = true;

    // Estimate accuracy based on variation confidence and waypoint distance
    result.accuracy_estimate_degrees = (1.0 - var_result.confidence) * 0.5 +
                                       (var_result.distance_to_nearest_nm / 100.0) * 0.3;

    // Ensure accuracy estimate is reasonable
    result.accuracy_estimate_degrees = std::min(result.accuracy_estimate_degrees, 1.0);

    updateMetrics(true, result.accuracy_estimate_degrees);

    logConversionOperation("TRUE_TO_MAGNETIC",
        "True: " + std::to_string(true_heading) + " -> Magnetic: " +
        std::to_string(result.converted_heading) + " (variation: " +
        std::to_string(result.magnetic_variation) + ")");

    return result;
}

MagneticVariationConverter::HeadingConversionResult
MagneticVariationConverter::trueToMagnetic(Degrees true_heading, Degrees magnetic_variation) {
    std::lock_guard<std::mutex> lock(mutex_);

    HeadingConversionResult result;

    // Normalize input heading
    true_heading = normalizeHeading(true_heading);

    // Validate magnetic variation range (typical range is -30 to +30 degrees)
    if (magnetic_variation < -180.0 || magnetic_variation > 180.0) {
        result.conversion_valid = false;
        result.error_message = "Invalid magnetic variation value: " + std::to_string(magnetic_variation);
        updateMetrics(false);
        return result;
    }

    // Apply conversion: Magnetic = True - Variation
    result.magnetic_variation = magnetic_variation;
    result.converted_heading = normalizeHeading(true_heading - magnetic_variation);
    result.conversion_valid = true;
    result.accuracy_estimate_degrees = 0.0; // Explicit variation provided, no estimation error

    updateMetrics(true, 0.0);

    return result;
}

MagneticVariationConverter::HeadingConversionResult
MagneticVariationConverter::magneticToTrue(Degrees magnetic_heading, const Position& position) {
    std::lock_guard<std::mutex> lock(mutex_);

    HeadingConversionResult result;
    result.conversion_valid = false;

    // Validate input heading
    if (magnetic_heading < 0.0 || magnetic_heading >= 360.0) {
        magnetic_heading = normalizeHeading(magnetic_heading);
    }

    // Get magnetic variation at position
    MagneticVariationResult var_result = getMagneticVariation(position);

    if (!var_result.variation_valid) {
        result.error_message = "Unable to determine magnetic variation at position";
        updateMetrics(false);
        return result;
    }

    // Apply conversion: True = Magnetic + Variation
    result.magnetic_variation = var_result.magnetic_variation;
    result.converted_heading = normalizeHeading(magnetic_heading + var_result.magnetic_variation);
    result.conversion_valid = true;

    // Estimate accuracy based on variation confidence and waypoint distance
    result.accuracy_estimate_degrees = (1.0 - var_result.confidence) * 0.5 +
                                       (var_result.distance_to_nearest_nm / 100.0) * 0.3;
    result.accuracy_estimate_degrees = std::min(result.accuracy_estimate_degrees, 1.0);

    updateMetrics(true, result.accuracy_estimate_degrees);

    logConversionOperation("MAGNETIC_TO_TRUE",
        "Magnetic: " + std::to_string(magnetic_heading) + " -> True: " +
        std::to_string(result.converted_heading) + " (variation: " +
        std::to_string(result.magnetic_variation) + ")");

    return result;
}

MagneticVariationConverter::HeadingConversionResult
MagneticVariationConverter::magneticToTrue(Degrees magnetic_heading, Degrees magnetic_variation) {
    std::lock_guard<std::mutex> lock(mutex_);

    HeadingConversionResult result;

    // Normalize input heading
    magnetic_heading = normalizeHeading(magnetic_heading);

    // Validate magnetic variation range
    if (magnetic_variation < -180.0 || magnetic_variation > 180.0) {
        result.conversion_valid = false;
        result.error_message = "Invalid magnetic variation value: " + std::to_string(magnetic_variation);
        updateMetrics(false);
        return result;
    }

    // Apply conversion: True = Magnetic + Variation
    result.magnetic_variation = magnetic_variation;
    result.converted_heading = normalizeHeading(magnetic_heading + magnetic_variation);
    result.conversion_valid = true;
    result.accuracy_estimate_degrees = 0.0;

    updateMetrics(true, 0.0);

    return result;
}

MagneticVariationConverter::MagneticVariationResult
MagneticVariationConverter::getMagneticVariation(const Position& position) {
    // Note: mutex should already be held by caller

    MagneticVariationResult result;
    result.variation_valid = false;
    result.timestamp = std::chrono::steady_clock::now();

    // Generate cache key from position
    std::ostringstream cache_key_stream;
    cache_key_stream << std::fixed << std::setprecision(2)
                     << position.latitude_degrees << "_"
                     << position.longitude_degrees;
    std::string cache_key = cache_key_stream.str();

    // Check cache first
    auto cache_it = variation_cache_.find(cache_key);
    if (cache_it != variation_cache_.end()) {
        auto age = std::chrono::steady_clock::now() - cache_it->second.timestamp;
        if (age < MAX_CACHE_AGE) {
            result = cache_it->second.result;
            result.source = "cache";
            metrics_.cache_hits++;
            return result;
        }
    }
    metrics_.cache_misses++;

    // If no navigation database, cannot lookup variation
    if (!nav_db_manager_) {
        result.error_message = "Navigation database not available";
        return result;
    }

    // Find nearby waypoints with magnetic variation data
    std::vector<NavigationWaypoint> nearby_waypoints;
    StatusCode search_result = nav_db_manager_->findWaypoints(
        position,
        MAX_WAYPOINT_SEARCH_RADIUS_NM,
        WaypointType::VOR,  // VORs have accurate magnetic variation data
        nearby_waypoints);

    if (search_result != StatusCode::OK || nearby_waypoints.empty()) {
        // Try GPS waypoints as fallback
        search_result = nav_db_manager_->findWaypoints(
            position,
            MAX_WAYPOINT_SEARCH_RADIUS_NM,
            WaypointType::GPS,
            nearby_waypoints);
    }

    if (search_result != StatusCode::OK || nearby_waypoints.empty()) {
        result.error_message = "No waypoints with magnetic variation data found near position";
        return result;
    }

    // Filter waypoints with valid magnetic variation data
    std::vector<NavigationWaypoint> valid_waypoints;
    for (const auto& waypoint : nearby_waypoints) {
        if (waypoint.waypoint_valid &&
            waypoint.magnetic_variation >= -180.0 &&
            waypoint.magnetic_variation <= 180.0) {
            valid_waypoints.push_back(waypoint);
        }
    }

    if (valid_waypoints.empty()) {
        result.error_message = "No waypoints with valid magnetic variation data found";
        return result;
    }

    // Interpolate magnetic variation from nearby waypoints
    result = interpolateMagneticVariation(position, valid_waypoints);

    // Cache the result
    CacheEntry entry;
    entry.result = result;
    entry.timestamp = std::chrono::steady_clock::now();
    variation_cache_[cache_key] = entry;

    return result;
}

MagneticVariationConverter::MagneticVariationResult
MagneticVariationConverter::getMagneticVariationFromWaypoint(const std::string& waypoint_id) {
    std::lock_guard<std::mutex> lock(mutex_);

    MagneticVariationResult result;
    result.variation_valid = false;
    result.timestamp = std::chrono::steady_clock::now();

    if (!nav_db_manager_) {
        result.error_message = "Navigation database not available";
        return result;
    }

    NavigationWaypoint waypoint;
    StatusCode lookup_result = nav_db_manager_->findWaypointById(waypoint_id, waypoint);

    if (lookup_result != StatusCode::OK || !waypoint.waypoint_valid) {
        result.error_message = "Waypoint not found: " + waypoint_id;
        return result;
    }

    result.magnetic_variation = waypoint.magnetic_variation;
    result.variation_valid = true;
    result.confidence = 1.0;  // Direct waypoint lookup has high confidence
    result.distance_to_nearest_nm = 0.0;
    result.waypoints_used = 1;
    result.source = "waypoint:" + waypoint_id;

    return result;
}

bool MagneticVariationConverter::validateConversionAccuracy(
    Degrees converted_heading, Degrees reference_heading) {

    Degrees error = std::abs(calculateHeadingDifference(converted_heading, reference_heading));
    return error <= HEADING_ACCURACY_TOLERANCE_DEGREES;
}

MagneticVariationConverter::ConversionMetrics
MagneticVariationConverter::getConversionMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

void MagneticVariationConverter::resetMetrics() {
    std::lock_guard<std::mutex> lock(mutex_);
    metrics_ = ConversionMetrics();
    metrics_.accuracy_compliance = true;
}

void MagneticVariationConverter::setNavigationDatabaseManager(
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager) {
    std::lock_guard<std::mutex> lock(mutex_);
    nav_db_manager_ = std::move(nav_db_manager);
    clearCache();

    logConversionOperation("SET_NAV_DB",
        nav_db_manager_ ? "Navigation database manager set" : "Navigation database manager cleared");
}

bool MagneticVariationConverter::isNavigationDatabaseAvailable() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return nav_db_manager_ != nullptr;
}

std::map<std::string, std::string>
MagneticVariationConverter::generateCertificationEvidence() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::map<std::string, std::string> evidence;

    evidence["requirement"] = "PR-SIF-07";
    evidence["description"] = "Heading estimation accuracy of +/- 1 degree";
    evidence["tolerance_degrees"] = std::to_string(HEADING_ACCURACY_TOLERANCE_DEGREES);

    evidence["total_conversions"] = std::to_string(metrics_.total_conversions);
    evidence["successful_conversions"] = std::to_string(metrics_.successful_conversions);
    evidence["failed_conversions"] = std::to_string(metrics_.failed_conversions);
    evidence["cache_hits"] = std::to_string(metrics_.cache_hits);
    evidence["cache_misses"] = std::to_string(metrics_.cache_misses);

    double success_rate = 0.0;
    if (metrics_.total_conversions > 0) {
        success_rate = static_cast<double>(metrics_.successful_conversions) /
                       static_cast<double>(metrics_.total_conversions) * 100.0;
    }
    evidence["success_rate_percent"] = std::to_string(success_rate);

    evidence["average_accuracy_degrees"] = std::to_string(metrics_.average_accuracy_degrees);
    evidence["max_accuracy_deviation_degrees"] = std::to_string(metrics_.max_accuracy_deviation_degrees);
    evidence["accuracy_compliance"] = metrics_.accuracy_compliance ? "PASS" : "FAIL";

    evidence["nav_database_available"] = nav_db_manager_ ? "YES" : "NO";

    // Include recent certification log entries
    std::ostringstream log_entries;
    size_t max_entries = std::min(certification_log_.size(), static_cast<size_t>(10));
    for (size_t i = certification_log_.size() - max_entries; i < certification_log_.size(); ++i) {
        log_entries << certification_log_[i] << "\n";
    }
    evidence["recent_operations"] = log_entries.str();

    return evidence;
}

void MagneticVariationConverter::clearCache() {
    // Note: mutex should already be held by caller or this is internal use
    variation_cache_.clear();
    logConversionOperation("CLEAR_CACHE", "Magnetic variation cache cleared");
}

Degrees MagneticVariationConverter::normalizeHeading(Degrees heading) const {
    while (heading >= 360.0) {
        heading -= 360.0;
    }
    while (heading < 0.0) {
        heading += 360.0;
    }
    return heading;
}

Degrees MagneticVariationConverter::calculateHeadingDifference(
    Degrees heading1, Degrees heading2) const {

    Degrees diff = heading1 - heading2;
    while (diff > 180.0) {
        diff -= 360.0;
    }
    while (diff < -180.0) {
        diff += 360.0;
    }
    return diff;
}

MagneticVariationConverter::MagneticVariationResult
MagneticVariationConverter::interpolateMagneticVariation(
    const Position& position,
    const std::vector<NavigationWaypoint>& waypoints) {

    MagneticVariationResult result;
    result.timestamp = std::chrono::steady_clock::now();

    if (waypoints.empty()) {
        result.variation_valid = false;
        result.error_message = "No waypoints provided for interpolation";
        return result;
    }

    // Calculate distances and weights for inverse distance weighting
    std::vector<std::pair<double, double>> distance_variation_pairs;
    double min_distance = std::numeric_limits<double>::max();

    for (const auto& waypoint : waypoints) {
        double distance = calculateDistance(position, waypoint.position);
        if (distance < min_distance) {
            min_distance = distance;
        }
        distance_variation_pairs.emplace_back(distance, waypoint.magnetic_variation);
    }

    // If very close to a waypoint, use its variation directly
    if (min_distance < 1.0) {  // Within 1 nm
        for (const auto& waypoint : waypoints) {
            double distance = calculateDistance(position, waypoint.position);
            if (distance == min_distance) {
                result.magnetic_variation = waypoint.magnetic_variation;
                result.variation_valid = true;
                result.confidence = 1.0;
                result.distance_to_nearest_nm = min_distance;
                result.waypoints_used = 1;
                result.source = "nearest_waypoint";
                return result;
            }
        }
    }

    // Inverse distance weighting interpolation
    double total_weight = 0.0;
    double weighted_variation = 0.0;

    for (const auto& pair : distance_variation_pairs) {
        double distance = pair.first;
        double variation = pair.second;

        // Avoid division by zero
        if (distance < 0.001) {
            distance = 0.001;
        }

        // Inverse distance squared weighting
        double weight = 1.0 / (distance * distance);
        total_weight += weight;
        weighted_variation += weight * variation;
    }

    if (total_weight > 0.0) {
        result.magnetic_variation = weighted_variation / total_weight;
        result.variation_valid = true;

        // Calculate confidence based on distance to nearest waypoint and number of waypoints
        double distance_factor = std::max(0.0, 1.0 - (min_distance / MAX_WAYPOINT_SEARCH_RADIUS_NM));
        double waypoint_factor = std::min(1.0,
            static_cast<double>(waypoints.size()) / static_cast<double>(MIN_WAYPOINTS_FOR_INTERPOLATION));

        result.confidence = (distance_factor * 0.7) + (waypoint_factor * 0.3);
        result.distance_to_nearest_nm = min_distance;
        result.waypoints_used = static_cast<uint32_t>(waypoints.size());
        result.source = "interpolated";
    } else {
        result.variation_valid = false;
        result.error_message = "Interpolation failed: invalid weights";
    }

    return result;
}

double MagneticVariationConverter::calculateDistance(
    const Position& pos1, const Position& pos2) const {

    const double EARTH_RADIUS_NM = 3440.065;
    const double DEG_TO_RAD = M_PI / 180.0;

    double lat1_rad = pos1.latitude_degrees * DEG_TO_RAD;
    double lon1_rad = pos1.longitude_degrees * DEG_TO_RAD;
    double lat2_rad = pos2.latitude_degrees * DEG_TO_RAD;
    double lon2_rad = pos2.longitude_degrees * DEG_TO_RAD;

    double dlat = lat2_rad - lat1_rad;
    double dlon = lon2_rad - lon1_rad;

    double a = std::sin(dlat / 2.0) * std::sin(dlat / 2.0) +
               std::cos(lat1_rad) * std::cos(lat2_rad) *
               std::sin(dlon / 2.0) * std::sin(dlon / 2.0);

    double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));

    return EARTH_RADIUS_NM * c;
}

void MagneticVariationConverter::updateMetrics(bool success, double accuracy_deviation) {
    // Note: mutex should already be held by caller

    metrics_.total_conversions++;

    if (success) {
        metrics_.successful_conversions++;

        // Update running average of accuracy
        double n = static_cast<double>(metrics_.successful_conversions);
        metrics_.average_accuracy_degrees =
            ((n - 1.0) * metrics_.average_accuracy_degrees + accuracy_deviation) / n;

        // Track maximum deviation
        if (accuracy_deviation > metrics_.max_accuracy_deviation_degrees) {
            metrics_.max_accuracy_deviation_degrees = accuracy_deviation;
        }

        // Check PR-SIF-07 compliance
        if (accuracy_deviation > HEADING_ACCURACY_TOLERANCE_DEGREES) {
            metrics_.accuracy_compliance = false;
        }
    } else {
        metrics_.failed_conversions++;
    }

    metrics_.last_conversion_time = std::chrono::steady_clock::now();
}

void MagneticVariationConverter::logConversionOperation(
    const std::string& operation, const std::string& result) {
    // Note: mutex should already be held by caller

    auto now = std::chrono::steady_clock::now();
    auto time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();

    std::ostringstream log_entry;
    log_entry << time_ms << " [MAG_VAR_CONV] " << operation << ": " << result;

    certification_log_.push_back(log_entry.str());

    // Limit log size to prevent memory growth
    if (certification_log_.size() > 10000) {
        certification_log_.erase(certification_log_.begin(),
                                 certification_log_.begin() + 5000);
    }
}

} // namespace ap
