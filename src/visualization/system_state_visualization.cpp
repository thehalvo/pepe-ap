#include "visualization.h"
#include "logger.h"

#include <fstream>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <map>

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

SystemStateVisualization::SystemStateVisualization() {
}

StatusCode SystemStateVisualization::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Initialize the system state with default values
    current_state_.autopilot_mode = AutopilotMode::NONE;
    current_state_.fcc_healthy = true;
    current_state_.active_control_laws.clear();
    current_state_.active_protections.clear();
    current_state_.timestamp = std::chrono::steady_clock::now();
    
    // Add the initial state to history
    state_history_.push_back(current_state_);
    
    // Log initialization
    AP_INFO(Subsystem::GENERAL, ErrorCategory::GENERAL, "System state visualization initialized");
    
    return StatusCode::OK;
}

StatusCode SystemStateVisualization::update(const VisualizationDataPoint& data_point) {
    if (data_point.type != VisualizationType::SYSTEM_STATE) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Update timestamp
    current_state_.timestamp = data_point.timestamp;
    
    // Handle different data point names
    if (data_point.name == "AutopilotMode") {
        current_state_.autopilot_mode = static_cast<AutopilotMode>(static_cast<int>(data_point.value));
    } else if (data_point.name == "FCCHealth") {
        current_state_.fcc_healthy = (data_point.value > 0.5);
    } else {
        // Unknown data point
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Add the updated state to history
    state_history_.push_back(current_state_);
    
    // Trim history if it exceeds the maximum size
    if (state_history_.size() > max_history_size_) {
        state_history_.erase(state_history_.begin());
    }
    
    return StatusCode::OK;
}

StatusCode SystemStateVisualization::generateOutput(const std::string& output_path) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    try {
        // Generate CSV output
        std::string csv_path = output_path.empty() ? "system_state.csv" : output_path + "/system_state.csv";
        std::ofstream csv_file(csv_path);
        
        if (!csv_file.is_open()) {
            AP_ERROR(ErrorCode::HARDWARE_FAILURE, Subsystem::GENERAL, ErrorCategory::HARDWARE, 
                     "Failed to open file for system state output: " + csv_path);
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        
        // Mapping for autopilot modes
        std::map<AutopilotMode, std::string> mode_names = {
            {AutopilotMode::NONE, "NONE"},
            {AutopilotMode::ALTITUDE_HOLD, "ALT HOLD"},
            {AutopilotMode::HEADING_HOLD, "HDG HOLD"},
            {AutopilotMode::APPROACH, "APPROACH"},
            {AutopilotMode::GO_AROUND, "GO AROUND"},
            {AutopilotMode::CLIMB, "CLIMB"},
            {AutopilotMode::DESCENT, "DESCENT"}
        };
        
        // Write CSV header
        csv_file << "Timestamp,AutopilotMode,FCCHealth,ActiveControlLaws,ActiveProtections\n";
        
        // Write data rows
        for (const auto& state : state_history_) {
            // Convert timestamp to string
            auto time_since_epoch = state.timestamp.time_since_epoch();
            auto seconds = std::chrono::duration_cast<std::chrono::seconds>(time_since_epoch).count();
            auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(time_since_epoch).count() % 1000;
            
            csv_file << seconds << "." << std::setfill('0') << std::setw(3) << milliseconds << ",";
            
            // Write autopilot mode
            auto mode_it = mode_names.find(state.autopilot_mode);
            if (mode_it != mode_names.end()) {
                csv_file << mode_it->second << ",";
            } else {
                csv_file << "UNKNOWN,";
            }
            
            // Write FCC health
            csv_file << (state.fcc_healthy ? "HEALTHY" : "DEGRADED") << ",";
            
            // Write active control laws
            csv_file << "\"";
            for (size_t i = 0; i < state.active_control_laws.size(); ++i) {
                if (i > 0) csv_file << ";";
                csv_file << state.active_control_laws[i];
            }
            csv_file << "\",";
            
            // Write active protections
            csv_file << "\"";
            for (size_t i = 0; i < state.active_protections.size(); ++i) {
                if (i > 0) csv_file << ";";
                csv_file << state.active_protections[i];
            }
            csv_file << "\"";
            
            csv_file << std::endl;
        }
        
        csv_file.close();
        
        // Generate plots if matplotlib is available
#ifdef HAVE_MATPLOTLIB
#if HAVE_MATPLOTLIB
        plt::figure_size(1200, 800);
        
        // Plot autopilot mode history
        std::vector<double> timestamps;
        std::vector<double> mode_values;
        std::vector<std::string> mode_labels;
        
        if (!state_history_.empty()) {
            auto start_time = state_history_.front().timestamp;
            
            for (const auto& state : state_history_) {
                // Time in seconds from start
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
                    state.timestamp - start_time).count() / 1000.0;
                timestamps.push_back(duration);
                
                // Mode as integer value
                mode_values.push_back(static_cast<int>(state.autopilot_mode));
                
                // Get mode name for labels
                auto mode_it = mode_names.find(state.autopilot_mode);
                if (mode_it != mode_names.end()) {
                    mode_labels.push_back(mode_it->second);
                } else {
                    mode_labels.push_back("UNKNOWN");
                }
            }
            
            // Plot mode history
            plt::plot(timestamps, mode_values, "b-o");
            plt::title("Autopilot Mode History");
            plt::xlabel("Time (s)");
            plt::ylabel("Mode");
            
            // Set y-axis ticks to mode names
            std::vector<double> yticks;
            std::vector<std::string> ylabels;
            for (const auto& mode_pair : mode_names) {
                yticks.push_back(static_cast<int>(mode_pair.first));
                ylabels.push_back(mode_pair.second);
            }
            plt::yticks(yticks, ylabels);
            
            plt::grid(true);
            
            // Save the plot
            std::string plot_path = output_path.empty() ? 
                "autopilot_mode_history.png" : 
                output_path + "/autopilot_mode_history.png";
            plt::save(plot_path);
            plt::close();
            
            // Plot FCC health
            plt::figure_size(1200, 800);
            std::vector<double> health_values;
            
            for (const auto& state : state_history_) {
                health_values.push_back(state.fcc_healthy ? 1.0 : 0.0);
            }
            
            plt::plot(timestamps, health_values, "g-");
            plt::title("FCC Health Status");
            plt::xlabel("Time (s)");
            plt::ylabel("Health Status");
            std::vector<double> ytick_positions = {0, 1};
            std::vector<std::string> ytick_labels = {"DEGRADED", "HEALTHY"};
            plt::yticks(ytick_positions, ytick_labels);
            plt::grid(true);
            
            // Save the plot
            plot_path = output_path.empty() ? 
                "fcc_health_history.png" : 
                output_path + "/fcc_health_history.png";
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

VisualizationType SystemStateVisualization::getType() const {
    return VisualizationType::SYSTEM_STATE;
}

std::string SystemStateVisualization::getName() const {
    return "System State Visualization";
}

StatusCode SystemStateVisualization::setAutopilotMode(AutopilotMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_state_.autopilot_mode = mode;
    current_state_.timestamp = std::chrono::steady_clock::now();
    
    // Add the updated state to history
    state_history_.push_back(current_state_);
    
    // Trim history if it exceeds the maximum size
    if (state_history_.size() > max_history_size_) {
        state_history_.erase(state_history_.begin());
    }
    
    return StatusCode::OK;
}

StatusCode SystemStateVisualization::setFCCHealth(bool healthy) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_state_.fcc_healthy = healthy;
    current_state_.timestamp = std::chrono::steady_clock::now();
    
    // Add the updated state to history
    state_history_.push_back(current_state_);
    
    // Trim history if it exceeds the maximum size
    if (state_history_.size() > max_history_size_) {
        state_history_.erase(state_history_.begin());
    }
    
    return StatusCode::OK;
}

StatusCode SystemStateVisualization::setActiveControlLaws(const std::vector<std::string>& control_laws) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_state_.active_control_laws = control_laws;
    current_state_.timestamp = std::chrono::steady_clock::now();
    
    // Add the updated state to history
    state_history_.push_back(current_state_);
    
    // Trim history if it exceeds the maximum size
    if (state_history_.size() > max_history_size_) {
        state_history_.erase(state_history_.begin());
    }
    
    return StatusCode::OK;
}

StatusCode SystemStateVisualization::setActiveProtections(const std::vector<std::string>& protections) {
    std::lock_guard<std::mutex> lock(mutex_);
    
    current_state_.active_protections = protections;
    current_state_.timestamp = std::chrono::steady_clock::now();
    
    // Add the updated state to history
    state_history_.push_back(current_state_);
    
    // Trim history if it exceeds the maximum size
    if (state_history_.size() > max_history_size_) {
        state_history_.erase(state_history_.begin());
    }
    
    return StatusCode::OK;
}

} // namespace ap