#include "visualization.h"
#include "logger.h"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>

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

EnvelopeLimitsVisualization::EnvelopeLimitsVisualization() {
}

StatusCode EnvelopeLimitsVisualization::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Log initialization
    AP_INFO(Subsystem::GENERAL, ErrorCategory::GENERAL, "Envelope limits visualization initialized");
    
    return StatusCode::OK;
}

StatusCode EnvelopeLimitsVisualization::update(const VisualizationDataPoint& data_point) {
    if (data_point.type != VisualizationType::ENVELOPE_LIMITS) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Find the limit with matching name
    for (auto& limit : current_limits_) {
        if (limit.name == data_point.name) {
            // Update the current value
            limit.current_value = data_point.value;
            
            // Update approaching/exceeding flags
            limit.approaching = (limit.current_value > limit.soft_limit * 0.9);
            limit.exceeding = (limit.current_value > limit.hard_limit);
            
            return StatusCode::OK;
        }
    }
    
    // Limit not found - this could be normal if the update refers to a value not in current limits
    return StatusCode::OK;
}

StatusCode EnvelopeLimitsVisualization::generateOutput(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Generate CSV output
        std::string csv_path = output_path.empty() ? "envelope_limits.csv" : output_path + "/envelope_limits.csv";
        std::ofstream csv_file(csv_path);
        
        if (!csv_file.is_open()) {
            AP_ERROR(ErrorCode::HARDWARE_FAILURE, Subsystem::GENERAL, ErrorCategory::HARDWARE, 
                     "Failed to open file for envelope limits output: " + csv_path);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        
        // Write CSV header
        csv_file << "LimitName,SoftLimit,HardLimit,CurrentValue,Approaching,Exceeding\n";
        
        // Write data rows
        for (const auto& limit : current_limits_) {
            csv_file << limit.name << ","
                     << limit.soft_limit << ","
                     << limit.hard_limit << ","
                     << limit.current_value << ","
                     << (limit.approaching ? "YES" : "NO") << ","
                     << (limit.exceeding ? "YES" : "NO") << std::endl;
        }
        
        csv_file.close();
        
        // Generate plots if matplotlib is available
#ifdef HAVE_MATPLOTLIB
#if HAVE_MATPLOTLIB
        plt::figure_size(1200, 800);
        
        // Group limits by type
        std::map<LimitType, std::vector<EnvelopeLimit>> limit_groups;
        
        for (const auto& limit : current_limits_) {
            limit_groups[limit.type].push_back(limit);
        }
        
        // Create a radar/spider chart for each limit group
        for (const auto& group_pair : limit_groups) {
            const auto& limits = group_pair.second;
            
            if (limits.empty()) continue;
            
            plt::figure_size(800, 800);
            
            // Radar chart needs angles (in radians) and values (normalized)
            std::vector<double> angles;
            std::vector<double> normalized_values;
            std::vector<double> normalized_soft_limits;
            std::vector<double> normalized_hard_limits;
            std::vector<std::string> labels;
            
            const double angle_step = 2.0 * M_PI / limits.size();
            
            for (size_t i = 0; i < limits.size(); ++i) {
                const auto& limit = limits[i];
                
                // Angle for this limit
                angles.push_back(i * angle_step);
                
                // Normalize value to percentage of hard limit
                double normalized_value = limit.current_value / limit.hard_limit;
                normalized_values.push_back(normalized_value);
                
                // Normalize soft limit
                double normalized_soft = limit.soft_limit / limit.hard_limit;
                normalized_soft_limits.push_back(normalized_soft);
                
                // Hard limit is always 100%
                normalized_hard_limits.push_back(1.0);
                
                // Label for this limit
                labels.push_back(limit.name);
            }
            
            // Close the loop by duplicating the first point
            angles.push_back(angles.front());
            normalized_values.push_back(normalized_values.front());
            normalized_soft_limits.push_back(normalized_soft_limits.front());
            normalized_hard_limits.push_back(normalized_hard_limits.front());
            
            // Convert angles to degrees for plotting
            std::vector<double> degrees;
            for (double angle : angles) {
                degrees.push_back(angle * 180.0 / M_PI);
            }
            
            // Set up polar plot
            plt::subplot_polar(111);
            
            // Plot hard limits (always at 100%)
            plt::plot(degrees, normalized_hard_limits, "r--");
            
            // Plot soft limits
            plt::plot(degrees, normalized_soft_limits, "y--");
            
            // Plot current values
            plt::plot(degrees, normalized_values, "b-");
            plt::fill(degrees, normalized_values, "b", {{"alpha", "0.3"}});
            
            // Set labels
            std::string title;
            switch (group_pair.first) {
                case LimitType::MIN_SPEED:
                case LimitType::MAX_SPEED:
                    title = "Speed Limits";
                    break;
                case LimitType::MIN_AOA:
                case LimitType::MAX_AOA:
                    title = "Angle of Attack Limits";
                    break;
                case LimitType::MAX_BANK_ANGLE:
                    title = "Bank Angle Limits";
                    break;
                case LimitType::MAX_PITCH_UP:
                case LimitType::MAX_PITCH_DOWN:
                    title = "Pitch Angle Limits";
                    break;
                case LimitType::MAX_LOAD_FACTOR:
                case LimitType::MIN_LOAD_FACTOR:
                    title = "Load Factor Limits";
                    break;
                default:
                    title = "Envelope Limits";
            }
            
            plt::title(title);
            
            // Set tick labels
            plt::xticks(degrees, labels);
            
            // Save the plot
            std::string plot_path = output_path.empty() ? 
                title + ".png" : 
                output_path + "/" + title + ".png";
            
            // Replace spaces with underscores in filename
            std::replace(plot_path.begin(), plot_path.end(), ' ', '_');
            
            plt::save(plot_path);
            plt::close();
        }
        
        // Also create a comprehensive plot with all limits
        if (!current_limits_.empty()) {
            plt::figure_size(1200, 600);
            
            std::vector<std::string> labels;
            std::vector<double> values;
            std::vector<double> soft_limits;
            std::vector<double> hard_limits;
            
            for (const auto& limit : current_limits_) {
                labels.push_back(limit.name);
                values.push_back(limit.current_value);
                soft_limits.push_back(limit.soft_limit);
                hard_limits.push_back(limit.hard_limit);
            }
            
            // Set x positions
            std::vector<double> x(labels.size());
            for (size_t i = 0; i < x.size(); ++i) {
                x[i] = i;
            }
            
            // Plot bars
            plt::bar(x, values);
            
            // Plot limit lines
            plt::plot(x, soft_limits, "y--", {{"label", "Soft Limits"}});
            plt::plot(x, hard_limits, "r--", {{"label", "Hard Limits"}});
            
            plt::title("Flight Envelope Limits");
            plt::xticks(x, labels);
            plt::legend();
            plt::grid(true);
            
            // Save the plot
            std::string plot_path = output_path.empty() ? 
                "all_envelope_limits.png" : 
                output_path + "/all_envelope_limits.png";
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

VisualizationType EnvelopeLimitsVisualization::getType() const {
    return VisualizationType::ENVELOPE_LIMITS;
}

std::string EnvelopeLimitsVisualization::getName() const {
    return "Envelope Limits Visualization";
}

StatusCode EnvelopeLimitsVisualization::setEnvelopeLimits(const std::vector<EnvelopeLimit>& limits) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_limits_ = limits;
    
    return StatusCode::OK;
}

} // namespace ap