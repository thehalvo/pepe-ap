#include "sensor_interface.h"
#include <random>
#include <chrono>

namespace ap {

/**
 * @brief Sample weather radar sensor implementation for testing and simulation
 * 
 * Provides simulated weather radar data with realistic weather patterns
 * and timing characteristics for DO-178C compliance testing.
 * 
 * DAL: B (hazardous failure condition - weather avoidance is safety critical)
 */
class SampleWeatherRadarSensor : public WeatherRadarSensor {
public:
    SampleWeatherRadarSensor(const std::string& name = "WeatherRadar-1") 
        : name_(name)
        , initialized_(false)
        , valid_(true)
        , radar_mode_("WEATHER")
        , radar_range_nm_(160.0)
        , radar_tilt_(0.0)
        , generator_(std::chrono::steady_clock::now().time_since_epoch().count()) {
        last_update_time_ = std::chrono::steady_clock::now();
    }
    
    StatusCode initialize() override {
        initialized_ = true;
        valid_ = true;
        
        // Generate some sample weather cells for simulation
        generateSampleWeatherCells();
        
        return StatusCode::OK;
    }
    
    StatusCode read() override {
        if (!initialized_) {
            return StatusCode::ERROR_NOT_INITIALIZED;
        }
        
        // Update timestamp
        last_update_time_ = std::chrono::steady_clock::now();
        
        // Periodically update weather patterns (every few seconds)
        static auto last_pattern_update = std::chrono::steady_clock::now();
        auto now = std::chrono::steady_clock::now();
        auto time_since_update = std::chrono::duration_cast<std::chrono::seconds>(now - last_pattern_update);
        
        if (time_since_update.count() > 5) {  // Update every 5 seconds
            generateSampleWeatherCells();
            last_pattern_update = now;
        }
        
        return StatusCode::OK;
    }
    
    bool isValid() const override {
        return valid_ && initialized_;
    }
    
    std::string getName() const override {
        return name_;
    }
    
    std::chrono::steady_clock::time_point getLastUpdateTime() const override {
        return last_update_time_;
    }
    
    std::vector<WeatherCell> getWeatherCells() const override {
        return weather_cells_;
    }
    
    std::string getRadarMode() const override {
        return radar_mode_;
    }
    
    double getRadarRange() const override {
        return radar_range_nm_;
    }
    
    Degrees getRadarTilt() const override {
        return radar_tilt_;
    }
    
    bool isWeatherHazardOnPath(double flight_path_azimuth, double lookahead_distance) const override {
        // Check if any weather cells intersect with flight path
        for (const auto& cell : weather_cells_) {
            // Simple collision detection within ±10 degrees of flight path
            double azimuth_diff = std::abs(cell.azimuth_deg - flight_path_azimuth);
            if (azimuth_diff > 180.0) {
                azimuth_diff = 360.0 - azimuth_diff;  // Handle wrap-around
            }
            
            if (azimuth_diff <= 10.0 && cell.range_nm <= lookahead_distance && cell.intensity_level >= 4) {
                return true;  // Hazardous weather on path
            }
        }
        return false;
    }
    
    int getMaxIntensityInSector(double azimuth_center, double azimuth_width, double max_range) const override {
        int max_intensity = 0;
        
        double half_width = azimuth_width / 2.0;
        double sector_min = azimuth_center - half_width;
        double sector_max = azimuth_center + half_width;
        
        for (const auto& cell : weather_cells_) {
            if (cell.range_nm <= max_range) {
                // Check if cell is within sector
                double azimuth = cell.azimuth_deg;
                if (azimuth >= sector_min && azimuth <= sector_max) {
                    max_intensity = std::max(max_intensity, cell.intensity_level);
                }
            }
        }
        
        return max_intensity;
    }
    
    // Configuration methods for testing
    void setRadarMode(const std::string& mode) {
        radar_mode_ = mode;
    }
    
    void setRadarRange(double range_nm) {
        radar_range_nm_ = range_nm;
    }
    
    void setRadarTilt(Degrees tilt) {
        radar_tilt_ = tilt;
    }
    
    void setValid(bool valid) {
        valid_ = valid;
    }

private:
    void generateSampleWeatherCells() {
        weather_cells_.clear();
        
        // Generate 3-8 weather cells at random locations
        std::uniform_int_distribution<int> cell_count_dist(3, 8);
        std::uniform_real_distribution<double> range_dist(10.0, 120.0);
        std::uniform_real_distribution<double> azimuth_dist(0.0, 360.0);
        std::uniform_real_distribution<double> elevation_dist(-5.0, 15.0);
        std::uniform_int_distribution<int> intensity_dist(0, 7);
        std::uniform_real_distribution<double> altitude_dist(5000.0, 40000.0);
        std::bernoulli_distribution turbulence_dist(0.3);  // 30% chance of turbulence
        
        int num_cells = cell_count_dist(generator_);
        
        for (int i = 0; i < num_cells; ++i) {
            WeatherCell cell;
            cell.range_nm = range_dist(generator_);
            cell.azimuth_deg = azimuth_dist(generator_);
            cell.elevation_deg = elevation_dist(generator_);
            cell.intensity_level = intensity_dist(generator_);
            cell.turbulence_detected = turbulence_dist(generator_);
            
            // Generate realistic cell altitudes
            cell.cell_base_altitude_ft = altitude_dist(generator_);
            cell.cell_top_altitude_ft = cell.cell_base_altitude_ft + 
                std::uniform_real_distribution<double>(2000.0, 15000.0)(generator_);
            
            weather_cells_.push_back(cell);
        }
    }
    
    std::string name_;
    bool initialized_;
    bool valid_;
    std::string radar_mode_;
    double radar_range_nm_;
    Degrees radar_tilt_;
    std::vector<WeatherCell> weather_cells_;
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Random number generation for simulation
    mutable std::default_random_engine generator_;
};

} // namespace ap