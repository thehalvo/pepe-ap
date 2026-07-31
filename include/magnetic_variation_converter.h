#ifndef MAGNETIC_VARIATION_CONVERTER_H
#define MAGNETIC_VARIATION_CONVERTER_H

#include "ap_types.h"
#include "navigation_database.h"
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace ap {

/**
 * @brief Magnetic variation conversion system for PR-SIF-07 compliance
 *
 * Provides conversion between true and magnetic headings using magnetic variation
 * (declination) data from the navigation database. Supports waypoint based lookups
 * and position interpolation for accurate heading conversion across the flight envelope.
 *
 * DO-178C Requirements Traceability:
 * - [PR-SIF-07]: System shall maintain heading estimation accuracy of +/- 1 degree
 * - [FR-SIF-08]: System shall provide fused state estimates including attitude and air data
 * - [VR-SIF-03]: Acceptance testing shall verify fused attitude across test flight envelope
 *
 * Magnetic variation is the angular difference between true north and magnetic north
 * at a given location. East variation is positive, west variation is negative.
 *
 * Conversions:
 * - Magnetic Heading = True Heading - Magnetic Variation (East variation)
 * - Magnetic Heading = True Heading + |Magnetic Variation| (West variation)
 * - Simplified: Magnetic Heading = True Heading - Magnetic Variation (using signed convention)
 *
 * DAL: B (hazardous failure condition)
 */
class MagneticVariationConverter {
public:
    /**
     * @brief Accuracy tolerance for heading conversion per PR-SIF-07
     * System shall maintain heading estimation accuracy of +/- 1 degree
     */
    static constexpr double HEADING_ACCURACY_TOLERANCE_DEGREES = 1.0;

    /**
     * @brief Maximum search radius for waypoint magnetic variation lookup
     */
    static constexpr double MAX_WAYPOINT_SEARCH_RADIUS_NM = 100.0;

    /**
     * @brief Minimum number of waypoints required for interpolation
     */
    static constexpr uint32_t MIN_WAYPOINTS_FOR_INTERPOLATION = 3;

    /**
     * @brief Maximum age of cached magnetic variation data before refresh
     */
    static constexpr std::chrono::seconds MAX_CACHE_AGE{3600};

    /**
     * @brief Magnetic variation lookup result with quality metrics
     */
    struct MagneticVariationResult {
        Degrees magnetic_variation = 0.0;       // Magnetic variation (declination) in degrees
        bool variation_valid = false;           // True if variation data is valid
        double confidence = 0.0;                // Confidence level (0.0 to 1.0)
        double distance_to_nearest_nm = 0.0;    // Distance to nearest waypoint used
        uint32_t waypoints_used = 0;            // Number of waypoints used in interpolation
        std::string source;                     // Source of variation data
        std::string error_message;              // Error message if lookup failed
        std::chrono::steady_clock::time_point timestamp;
    };

    /**
     * @brief Heading conversion result with validation status
     */
    struct HeadingConversionResult {
        Degrees converted_heading = 0.0;        // Resulting heading after conversion
        Degrees magnetic_variation = 0.0;       // Magnetic variation applied
        bool conversion_valid = false;          // True if conversion was successful
        double accuracy_estimate_degrees = 0.0; // Estimated accuracy of conversion
        std::string error_message;              // Error message if conversion failed
    };

    /**
     * @brief Conversion metrics for certification compliance
     */
    struct ConversionMetrics {
        uint64_t total_conversions = 0;
        uint64_t successful_conversions = 0;
        uint64_t failed_conversions = 0;
        uint64_t cache_hits = 0;
        uint64_t cache_misses = 0;
        double average_accuracy_degrees = 0.0;
        double max_accuracy_deviation_degrees = 0.0;
        std::chrono::steady_clock::time_point last_conversion_time;
        bool accuracy_compliance = true;        // PR-SIF-07 compliance status
    };

    /**
     * @brief Constructor
     * @param nav_db_manager Navigation database manager for waypoint lookups
     */
    explicit MagneticVariationConverter(std::shared_ptr<NavigationDatabaseManager> nav_db_manager);

    /**
     * @brief Default constructor for use without navigation database
     */
    MagneticVariationConverter();

    ~MagneticVariationConverter() = default;

    /**
     * @brief Initialize the magnetic variation converter
     * @return Status code indicating success or failure
     */
    StatusCode initialize();

    /**
     * @brief Convert true heading to magnetic heading
     * @param true_heading True heading in degrees (0-360)
     * @param position Geographic position for magnetic variation lookup
     * @return Conversion result with magnetic heading
     *
     * @requirement [PR-SIF-07] Heading estimation accuracy of +/- 1 degree
     */
    HeadingConversionResult trueToMagnetic(Degrees true_heading, const Position& position);

    /**
     * @brief Convert true heading to magnetic heading using explicit variation
     * @param true_heading True heading in degrees (0-360)
     * @param magnetic_variation Magnetic variation in degrees (East positive)
     * @return Conversion result with magnetic heading
     */
    HeadingConversionResult trueToMagnetic(Degrees true_heading, Degrees magnetic_variation);

    /**
     * @brief Convert magnetic heading to true heading
     * @param magnetic_heading Magnetic heading in degrees (0-360)
     * @param position Geographic position for magnetic variation lookup
     * @return Conversion result with true heading
     *
     * @requirement [PR-SIF-07] Heading estimation accuracy of +/- 1 degree
     */
    HeadingConversionResult magneticToTrue(Degrees magnetic_heading, const Position& position);

    /**
     * @brief Convert magnetic heading to true heading using explicit variation
     * @param magnetic_heading Magnetic heading in degrees (0-360)
     * @param magnetic_variation Magnetic variation in degrees (East positive)
     * @return Conversion result with true heading
     */
    HeadingConversionResult magneticToTrue(Degrees magnetic_heading, Degrees magnetic_variation);

    /**
     * @brief Get magnetic variation at a specific position
     * @param position Geographic position
     * @return Magnetic variation result with quality metrics
     */
    MagneticVariationResult getMagneticVariation(const Position& position);

    /**
     * @brief Get magnetic variation from a specific waypoint
     * @param waypoint_id Waypoint identifier
     * @return Magnetic variation result
     */
    MagneticVariationResult getMagneticVariationFromWaypoint(const std::string& waypoint_id);

    /**
     * @brief Validate heading conversion accuracy per PR-SIF-07
     * @param converted_heading Converted heading result
     * @param reference_heading Reference heading for validation
     * @return True if within +/- 1 degree tolerance
     */
    bool validateConversionAccuracy(Degrees converted_heading, Degrees reference_heading);

    /**
     * @brief Get conversion metrics for certification
     * @return Current conversion metrics
     */
    ConversionMetrics getConversionMetrics() const;

    /**
     * @brief Reset conversion metrics
     */
    void resetMetrics();

    /**
     * @brief Set the navigation database manager
     * @param nav_db_manager Navigation database manager
     */
    void setNavigationDatabaseManager(std::shared_ptr<NavigationDatabaseManager> nav_db_manager);

    /**
     * @brief Check if navigation database is available for lookups
     * @return True if navigation database is available
     */
    bool isNavigationDatabaseAvailable() const;

    /**
     * @brief Generate certification evidence for DO-178C compliance
     * @return Map of certification evidence data
     */
    std::map<std::string, std::string> generateCertificationEvidence() const;

    /**
     * @brief Clear the magnetic variation cache
     */
    void clearCache();

private:
    /**
     * @brief Normalize heading to [0, 360) range
     * @param heading Heading in degrees
     * @return Normalized heading
     */
    Degrees normalizeHeading(Degrees heading) const;

    /**
     * @brief Calculate heading difference handling wraparound
     * @param heading1 First heading in degrees
     * @param heading2 Second heading in degrees
     * @return Heading difference in degrees (-180 to 180)
     */
    Degrees calculateHeadingDifference(Degrees heading1, Degrees heading2) const;

    /**
     * @brief Interpolate magnetic variation from nearby waypoints
     * @param position Position for interpolation
     * @param waypoints Nearby waypoints with magnetic variation data
     * @return Interpolated magnetic variation result
     */
    MagneticVariationResult interpolateMagneticVariation(
        const Position& position,
        const std::vector<NavigationWaypoint>& waypoints);

    /**
     * @brief Calculate distance between two positions
     * @param pos1 First position
     * @param pos2 Second position
     * @return Distance in nautical miles
     */
    double calculateDistance(const Position& pos1, const Position& pos2) const;

    /**
     * @brief Update conversion metrics
     * @param success Whether conversion was successful
     * @param accuracy_deviation Accuracy deviation in degrees
     */
    void updateMetrics(bool success, double accuracy_deviation = 0.0);

    /**
     * @brief Log conversion operation for certification traceability
     * @param operation Operation description
     * @param result Result description
     */
    void logConversionOperation(const std::string& operation, const std::string& result);

    // Navigation database manager for waypoint lookups
    std::shared_ptr<NavigationDatabaseManager> nav_db_manager_;

    // Magnetic variation cache (position hash -> variation result)
    struct CacheEntry {
        MagneticVariationResult result;
        std::chrono::steady_clock::time_point timestamp;
    };
    std::map<std::string, CacheEntry> variation_cache_;

    // Conversion metrics
    ConversionMetrics metrics_;

    // Certification log
    std::vector<std::string> certification_log_;

    // Thread safety
    mutable std::mutex mutex_;

    // Initialization status
    bool initialized_ = false;
};

} // namespace ap

#endif // MAGNETIC_VARIATION_CONVERTER_H
