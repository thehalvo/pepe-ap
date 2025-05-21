#include "visualization.h"
#include "logger.h"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>

// Use Eigen for math and plotting
#include <Eigen/Core>

// Check if matplotlib support is enabled
#ifdef HAVE_MATPLOTLIB
#if HAVE_MATPLOTLIB
#include "matplotlibcpp.h" // If matplotlib-cpp is available
namespace plt = matplotlibcpp;
#endif
#endif

namespace ap {

FlightDataVisualization::FlightDataVisualization(size_t max_data_points)
    : max_data_points_(max_data_points) {
}

StatusCode FlightDataVisualization::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize with common flight data series
    addDataSeries("Altitude", "ft");
    addDataSeries("Airspeed", "kts");
    addDataSeries("Angle of Attack", "deg");
    addDataSeries("Pitch", "deg");
    addDataSeries("Roll", "deg");
    addDataSeries("Yaw", "deg");
    addDataSeries("Pitch Rate", "deg/s");
    addDataSeries("Roll Rate", "deg/s");
    addDataSeries("Yaw Rate", "deg/s");
    
    // Log initialization
    AP_INFO(Subsystem::GENERAL, ErrorCategory::GENERAL, "Flight data visualization initialized");
    
    return StatusCode::OK;
}

StatusCode FlightDataVisualization::update(const VisualizationDataPoint& data_point) {
    if (data_point.type != VisualizationType::FLIGHT_DATA) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find or create the data series
    auto it = data_series_.find(data_point.name);
    if (it == data_series_.end()) {
        // Series not found, create it
        FlightDataSeries series;
        series.name = data_point.name;
        series.unit = data_point.unit;
        series.max_points = max_data_points_;
        
        auto result = data_series_.emplace(data_point.name, series);
        if (!result.second) {
            return StatusCode::ERROR_GENERAL;
        }
        it = result.first;
    }
    
    // Add the data point
    FlightDataSeries& series = it->second;
    series.timestamps.push_back(data_point.timestamp);
    series.values.push_back(data_point.value);
    
    // Trim if exceeding the maximum size
    if (series.timestamps.size() > max_data_points_) {
        series.timestamps.erase(series.timestamps.begin());
        series.values.erase(series.values.begin());
    }
    
    return StatusCode::OK;
}

StatusCode FlightDataVisualization::generateOutput(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Generate CSV output
        std::string csv_path = output_path.empty() ? "flight_data.csv" : output_path + "/flight_data.csv";
        std::ofstream csv_file(csv_path);
        
        if (!csv_file.is_open()) {
            AP_ERROR(ErrorCode::HARDWARE_FAILURE, Subsystem::GENERAL, ErrorCategory::HARDWARE, 
                     "Failed to open file for flight data output: " + csv_path);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        
        // Write CSV header
        csv_file << "Timestamp";
        for (const auto& series_pair : data_series_) {
            const FlightDataSeries& series = series_pair.second;
            csv_file << "," << series.name << " (" << series.unit << ")";
        }
        csv_file << std::endl;
        
        // Collect all timestamps
        std::vector<TimePoint> all_timestamps;
        for (const auto& series_pair : data_series_) {
            const FlightDataSeries& series = series_pair.second;
            all_timestamps.insert(all_timestamps.end(), series.timestamps.begin(), series.timestamps.end());
        }
        
        // Remove duplicates and sort
        std::sort(all_timestamps.begin(), all_timestamps.end());
        all_timestamps.erase(std::unique(all_timestamps.begin(), all_timestamps.end()), all_timestamps.end());
        
        // Write data rows
        for (const auto& timestamp : all_timestamps) {
            // Convert timestamp to string
            auto time_since_epoch = timestamp.time_since_epoch();
            auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time_since_epoch).count();
            auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_epoch).count() % 1000;
            
            csv_file << seconds << "." << std::setfill('0') << std::setw(3) << milliseconds;
            
            // Write data point for each series at this timestamp
            for (const auto& series_pair : data_series_) {
                const FlightDataSeries& series = series_pair.second;
                
                // Find the data point with this timestamp
                auto timestamp_it = std::find(series.timestamps.begin(), series.timestamps.end(), timestamp);
                if (timestamp_it != series.timestamps.end()) {
                    size_t index = std::distance(series.timestamps.begin(), timestamp_it);
                    csv_file << "," << series.values[index];
                } else {
                    csv_file << ",";  // No data for this series at this timestamp
                }
            }
            
            csv_file << std::endl;
        }
        
        csv_file.close();
        
        // Generate plots if matplotlib is available
#ifdef HAVE_MATPLOTLIB
#if HAVE_MATPLOTLIB
        // Group related flight data for plotting
        std::map<std::string, std::vector<std::string>> plot_groups = {
            {"Position", {"Altitude"}},
            {"Speed", {"Airspeed"}},
            {"Attitude", {"Pitch", "Roll", "Yaw"}},
            {"Angle of Attack", {"Angle of Attack"}},
            {"Angular Rates", {"Pitch Rate", "Roll Rate", "Yaw Rate"}}
        };
        
        for (const auto& group : plot_groups) {
            plt::figure_size(1200, 800);
            
            for (const auto& series_name : group.second) {
                auto it = data_series_.find(series_name);
                if (it != data_series_.end()) {
                    const FlightDataSeries& series = it->second;
                    
                    // Convert timestamps to seconds from start
                    std::vector<double> time_seconds;
                    if (!series.timestamps.empty()) {
                        auto start_time = series.timestamps.front();
                        for (const auto& timestamp : series.timestamps) {
                            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                                timestamp - start_time).count() / 1000.0;
                            time_seconds.push_back(duration);
                        }
                        
                        // Plot the data
                        plt::named_plot(series.name, time_seconds, series.values);
                    }
                }
            }
            
            plt::title(group.first);
            plt::xlabel("Time (s)");
            plt::legend();
            plt::grid(true);
            
            // Save the plot
            std::string plot_path = output_path.empty() ? 
                group.first + ".png" : 
                output_path + "/" + group.first + ".png";
            plt::save(plot_path);
        }
#endif
#endif
        
        return StatusCode::OK;
    } catch (const std::exception& e) {
        AP_ERROR(ErrorCode::GENERAL, Subsystem::GENERAL, ErrorCategory::GENERAL, 
                 std::string("Exception in generateOutput: ") + e.what());
        return StatusCode::ERROR_GENERAL;
    }
}

VisualizationType FlightDataVisualization::getType() const {
    return VisualizationType::FLIGHT_DATA;
}

std::string FlightDataVisualization::getName() const {
    return "Flight Data Visualization";
}

StatusCode FlightDataVisualization::addDataSeries(const std::string& name, const std::string& unit) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Check if series already exists
    if (data_series_.find(name) != data_series_.end()) {
        return StatusCode::OK;  // Already exists, no error
    }
    
    // Create the new data series
    FlightDataSeries series;
    series.name = name;
    series.unit = unit;
    series.max_points = max_data_points_;
    
    data_series_.emplace(name, series);
    
    return StatusCode::OK;
}

const FlightDataSeries* FlightDataVisualization::getDataSeries(const std::string& name) const {
    std::lock_guard<std::mutex> lock(mutex_);
    
    auto it = data_series_.find(name);
    if (it != data_series_.end()) {
        return &(it->second);
    }
    
    return nullptr;
}

} // namespace ap