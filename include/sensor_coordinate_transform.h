#ifndef SENSOR_COORDINATE_TRANSFORM_H
#define SENSOR_COORDINATE_TRANSFORM_H

#include <cmath>

namespace ap::sensor_coordinates {

struct Vector3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct GeodeticPosition {
    double latitude_deg{0.0};
    double longitude_deg{0.0};
    double altitude_m{0.0};
};

constexpr double WGS84_SEMI_MAJOR_AXIS_M = 6378137.0;
constexpr double WGS84_FLATTENING = 1.0 / 298.257223563;
constexpr double WGS84_ECCENTRICITY_SQUARED =
    WGS84_FLATTENING * (2.0 - WGS84_FLATTENING);
constexpr double METERS_PER_FOOT = 0.3048;
constexpr double DEGREES_TO_RADIANS = 3.14159265358979323846 / 180.0;
constexpr double RADIANS_TO_DEGREES = 180.0 / 3.14159265358979323846;

inline bool groundTrackDegrees(double north, double east, double& track) {
    track = 0.0;
    if (!std::isfinite(north) || !std::isfinite(east) || (north == 0.0 && east == 0.0)) {
        return false;
    }
    track = std::atan2(east, north) * RADIANS_TO_DEGREES;
    if (track < 0.0) track += 360.0;
    return true;
}

inline bool geodeticToEcef(double latitude_deg,
                           double longitude_deg,
                           double altitude_m,
                           Vector3& position) {
    if (!std::isfinite(latitude_deg) || !std::isfinite(longitude_deg) ||
        !std::isfinite(altitude_m) || std::abs(latitude_deg) > 90.0 ||
        std::abs(longitude_deg) > 180.0) {
        return false;
    }

    const double latitude = latitude_deg * DEGREES_TO_RADIANS;
    const double longitude = longitude_deg * DEGREES_TO_RADIANS;
    const double sin_latitude = std::sin(latitude);
    const double cos_latitude = std::cos(latitude);
    const double prime_vertical_radius = WGS84_SEMI_MAJOR_AXIS_M /
        std::sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED *
                            sin_latitude * sin_latitude);

    position.x = (prime_vertical_radius + altitude_m) * cos_latitude *
                 std::cos(longitude);
    position.y = (prime_vertical_radius + altitude_m) * cos_latitude *
                 std::sin(longitude);
    position.z = (prime_vertical_radius *
                      (1.0 - WGS84_ECCENTRICITY_SQUARED) + altitude_m) *
                 sin_latitude;
    return std::isfinite(position.x) && std::isfinite(position.y) &&
           std::isfinite(position.z);
}

inline bool ecefToGeodetic(const Vector3& position,
                           GeodeticPosition& geodetic) {
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z)) {
        return false;
    }

    const double longitude = std::atan2(position.y, position.x);
    const double horizontal_distance = std::hypot(position.x, position.y);
    if (horizontal_distance < 1.0e-9) {
        const double semi_minor_axis = WGS84_SEMI_MAJOR_AXIS_M *
                                       (1.0 - WGS84_FLATTENING);
        geodetic.latitude_deg = std::copysign(90.0, position.z);
        geodetic.longitude_deg = 0.0;
        geodetic.altitude_m = std::abs(position.z) - semi_minor_axis;
        return true;
    }

    double latitude = std::atan2(
        position.z,
        horizontal_distance * (1.0 - WGS84_ECCENTRICITY_SQUARED));
    double altitude_m = 0.0;
    for (int iteration = 0; iteration < 8; ++iteration) {
        const double sin_latitude = std::sin(latitude);
        const double prime_vertical_radius = WGS84_SEMI_MAJOR_AXIS_M /
            std::sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED *
                                sin_latitude * sin_latitude);
        altitude_m = horizontal_distance / std::cos(latitude) -
                     prime_vertical_radius;
        const double denominator = horizontal_distance *
            (1.0 - WGS84_ECCENTRICITY_SQUARED *
                       prime_vertical_radius /
                       (prime_vertical_radius + altitude_m));
        latitude = std::atan2(position.z, denominator);
    }

    const double sin_latitude = std::sin(latitude);
    const double prime_vertical_radius = WGS84_SEMI_MAJOR_AXIS_M /
        std::sqrt(1.0 - WGS84_ECCENTRICITY_SQUARED *
                            sin_latitude * sin_latitude);
    altitude_m = horizontal_distance / std::cos(latitude) -
                 prime_vertical_radius;

    geodetic.latitude_deg = latitude * RADIANS_TO_DEGREES;
    geodetic.longitude_deg = longitude * RADIANS_TO_DEGREES;
    geodetic.altitude_m = altitude_m;
    return std::isfinite(geodetic.latitude_deg) &&
           std::isfinite(geodetic.longitude_deg) &&
           std::isfinite(geodetic.altitude_m);
}

inline bool nedVelocityToEcef(double latitude_deg,
                              double longitude_deg,
                              const Vector3& velocity_ned,
                              Vector3& velocity_ecef) {
    if (!std::isfinite(latitude_deg) || !std::isfinite(longitude_deg) ||
        std::abs(latitude_deg) > 90.0 || std::abs(longitude_deg) > 180.0 ||
        !std::isfinite(velocity_ned.x) || !std::isfinite(velocity_ned.y) ||
        !std::isfinite(velocity_ned.z)) {
        return false;
    }

    const double latitude = latitude_deg * DEGREES_TO_RADIANS;
    const double longitude = longitude_deg * DEGREES_TO_RADIANS;
    const double sin_latitude = std::sin(latitude);
    const double cos_latitude = std::cos(latitude);
    const double sin_longitude = std::sin(longitude);
    const double cos_longitude = std::cos(longitude);

    velocity_ecef.x = -sin_latitude * cos_longitude * velocity_ned.x -
                      sin_longitude * velocity_ned.y -
                      cos_latitude * cos_longitude * velocity_ned.z;
    velocity_ecef.y = -sin_latitude * sin_longitude * velocity_ned.x +
                      cos_longitude * velocity_ned.y -
                      cos_latitude * sin_longitude * velocity_ned.z;
    velocity_ecef.z = cos_latitude * velocity_ned.x -
                      sin_latitude * velocity_ned.z;
    return std::isfinite(velocity_ecef.x) &&
           std::isfinite(velocity_ecef.y) &&
           std::isfinite(velocity_ecef.z);
}

inline bool ecefVelocityToNed(double latitude_deg,
                              double longitude_deg,
                              const Vector3& velocity_ecef,
                              Vector3& velocity_ned) {
    if (!std::isfinite(latitude_deg) || !std::isfinite(longitude_deg) ||
        std::abs(latitude_deg) > 90.0 || std::abs(longitude_deg) > 180.0 ||
        !std::isfinite(velocity_ecef.x) || !std::isfinite(velocity_ecef.y) ||
        !std::isfinite(velocity_ecef.z)) {
        return false;
    }

    const double latitude = latitude_deg * DEGREES_TO_RADIANS;
    const double longitude = longitude_deg * DEGREES_TO_RADIANS;
    const double sin_latitude = std::sin(latitude);
    const double cos_latitude = std::cos(latitude);
    const double sin_longitude = std::sin(longitude);
    const double cos_longitude = std::cos(longitude);

    velocity_ned.x = -sin_latitude * cos_longitude * velocity_ecef.x -
                     sin_latitude * sin_longitude * velocity_ecef.y +
                     cos_latitude * velocity_ecef.z;
    velocity_ned.y = -sin_longitude * velocity_ecef.x +
                     cos_longitude * velocity_ecef.y;
    velocity_ned.z = -cos_latitude * cos_longitude * velocity_ecef.x -
                     cos_latitude * sin_longitude * velocity_ecef.y -
                     sin_latitude * velocity_ecef.z;
    return std::isfinite(velocity_ned.x) && std::isfinite(velocity_ned.y) &&
           std::isfinite(velocity_ned.z);
}

}

#endif
