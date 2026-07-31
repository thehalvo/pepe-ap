#ifndef WEATHER_INTERFACE_H
#define WEATHER_INTERFACE_H

#include <string>
#include <chrono>
#include <vector>
#include <optional>

namespace avionics {

/**
 * @brief Weather condition data
 */
struct WeatherData {
    std::string station_id;
    std::chrono::system_clock::time_point observation_time;

    // Wind data
    double wind_direction_deg = 0.0;
    double wind_speed_knots = 0.0;
    double wind_gust_knots = 0.0;

    // Visibility
    double visibility_sm = 10.0;

    // Ceiling and clouds
    double ceiling_ft = 0.0;
    std::vector<std::string> cloud_layers;

    // Temperature and pressure
    double temperature_c = 15.0;
    double dewpoint_c = 10.0;
    double altimeter_inhg = 29.92;

    // Raw text
    std::string metar_text;
    std::string taf_text;

    // Validity
    bool is_valid = false;
    std::chrono::system_clock::time_point expiration_time;
};

/**
 * @brief Weather data interface
 */
class WeatherInterface {
public:
    virtual ~WeatherInterface() = default;

    /**
     * @brief Get current weather for a location
     * @param station_id ICAO station identifier
     * @return Weather data or nullopt if unavailable
     */
    virtual std::optional<WeatherData> get_weather(const std::string& station_id) = 0;

    /**
     * @brief Check if weather data is stale
     * @param data Weather data to check
     * @return true if data is stale
     */
    virtual bool is_stale(const WeatherData& data) const = 0;

    /**
     * @brief Update weather cache
     */
    virtual void update_cache() = 0;
};

} // namespace avionics

#endif // WEATHER_INTERFACE_H
