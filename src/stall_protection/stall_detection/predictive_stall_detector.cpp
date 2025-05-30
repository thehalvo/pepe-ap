#include "stall_protection.h"
#include "data_fusion.h"
#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <numeric>
#include <deque>

namespace ap {

/**
 * @brief Predictive Stall Detector class
 * 
 * Implements advanced stall detection algorithms with predictive capabilities.
 * Uses time-series analysis of AoA, airspeed, and pitch rate to predict future
 * stall conditions before they occur.
 * 
 * DAL: A (catastrophic failure condition)
 */
class PredictiveStallDetector {
public:
    /**
     * @brief Constructor
     */
    PredictiveStallDetector()
        : stall_aoa_(15.0),
          stall_detected_(false),
          approach_to_stall_detected_(false),
          predicted_stall_detected_(false),
          prediction_confidence_(0.0),
          last_update_time_(std::chrono::steady_clock::now()) {
        
        // Initialize parameters for stall detection
        approach_thresholds_.push_back(0.25); // 25% margin
        approach_thresholds_.push_back(0.20); // 20% margin
        approach_thresholds_.push_back(0.15); // 15% margin
        approach_thresholds_.push_back(0.10); // 10% margin
        approach_thresholds_.push_back(0.05); // 5% margin
        
        // Initialize prediction parameters
        prediction_window_sec_ = 3.0; // Look ahead 3 seconds by default
        prediction_min_samples_ = 10; // Minimum samples for reliable prediction
        aoa_rate_threshold_deg_sec_ = 2.0; // AoA rate for prediction activation
        prediction_threshold_ = 0.7; // Confidence threshold for predictions
        
        // Initialize history tracking
        aoa_history_.reserve(100);
        airspeed_history_.reserve(100);
        pitch_rate_history_.reserve(100);
        time_history_.reserve(100);
        
        // Initialize prediction metrics
        metrics_.prediction_activated_count = 0;
        metrics_.prediction_to_actual_avg_time_sec = 0.0;
        metrics_.prediction_accuracy = 0.0;
        metrics_.false_positive_count = 0;
        metrics_.false_negative_count = 0;
        metrics_.prediction_lead_time_sec = 0.0;
    }
    
    /**
     * @brief Update the stall detector with current aircraft state
     * @param state Current aircraft state
     * @param kalman_filter Optional pointer to Kalman filter for state prediction
     * @return true if a stall is detected or predicted, false otherwise
     */
    bool update(const AircraftState& state, KalmanFilter* kalman_filter = nullptr) {
        auto current_time = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(current_time - last_update_time_).count();
        last_update_time_ = current_time;
        
        // Store previous state
        bool prev_stall_detected = stall_detected_;
        bool prev_approach_detected = approach_to_stall_detected_;
        bool prev_predicted_stall = predicted_stall_detected_;
        
        // Update history with current values
        updateStateHistory(state, current_time);
        
        // Adjust stall AoA based on flight conditions
        adjustStallAoA(state);
        
        // Check for current stall conditions (reactive detection)
        stall_detected_ = detectStall(state);
        approach_to_stall_detected_ = detectApproachToStall(state);
        
        // Perform predictive stall detection
        predicted_stall_detected_ = false;
        time_to_stall_sec_ = std::numeric_limits<double>::max();
        prediction_confidence_ = 0.0;
        
        if (aoa_history_.size() >= prediction_min_samples_) {
            // First, try Kalman filter prediction if available
            if (kalman_filter != nullptr && kalman_filter->isValid()) {
                predictStallUsingKalmanFilter(state, kalman_filter);
            }
            
            // If Kalman prediction not available or confidence is low, use time-series analysis
            if (prediction_confidence_ < prediction_threshold_) {
                predictStallUsingTimeSeries(state);
            }
        }
        
        // Log state changes
        if (stall_detected_ && !prev_stall_detected) {
            std::cerr << "STALL DETECTED" << std::endl;
            
            // If we previously predicted this stall, record the prediction accuracy
            if (prev_predicted_stall) {
                // Record successful prediction metrics
                updatePredictionMetrics(true);
            } else {
                // False negative (failed to predict an actual stall)
                metrics_.false_negative_count++;
            }
        } else if (!stall_detected_ && prev_stall_detected) {
            std::cerr << "STALL CONDITION CLEARED" << std::endl;
        }
        
        if (approach_to_stall_detected_ && !prev_approach_detected) {
            std::cerr << "APPROACH TO STALL DETECTED" << std::endl;
        } else if (!approach_to_stall_detected_ && prev_approach_detected) {
            std::cerr << "APPROACH TO STALL CLEARED" << std::endl;
        }
        
        if (predicted_stall_detected_ && !prev_predicted_stall) {
            std::cerr << "PREDICTIVE STALL WARNING: Projected stall in " 
                      << time_to_stall_sec_ << " seconds (confidence: " 
                      << prediction_confidence_ * 100.0 << "%)" << std::endl;
            
            metrics_.prediction_activated_count++;
            predicted_stall_activation_time_ = current_time;
        } else if (!predicted_stall_detected_ && prev_predicted_stall) {
            std::cerr << "PREDICTIVE STALL WARNING CLEARED" << std::endl;
            
            // If we predicted a stall but it didn't occur, record as false positive
            if (!stall_detected_) {
                // Check if enough time has passed based on our prediction window
                double elapsed = std::chrono::duration<double>(current_time - predicted_stall_activation_time_).count();
                if (elapsed > prediction_window_sec_ * 1.5) {  // 1.5x the prediction window
                    metrics_.false_positive_count++;
                    updatePredictionMetrics(false);
                }
            }
        }
        
        return stall_detected_ || predicted_stall_detected_;
    }
    
    /**
     * @brief Check if a stall is currently detected
     * @return true if a stall is detected, false otherwise
     */
    bool isStallDetected() const {
        return stall_detected_;
    }
    
    /**
     * @brief Check if an approach to stall is currently detected
     * @return true if approaching stall, false otherwise
     */
    bool isApproachToStallDetected() const {
        return approach_to_stall_detected_;
    }
    
    /**
     * @brief Check if a stall is predicted to occur within the prediction window
     * @return true if stall is predicted, false otherwise
     */
    bool isPredictedStallDetected() const {
        return predicted_stall_detected_;
    }
    
    /**
     * @brief Get the predicted time to stall
     * @return Time to stall in seconds, or max double if no stall predicted
     */
    double getTimeToStall() const {
        return time_to_stall_sec_;
    }
    
    /**
     * @brief Get the current stall AoA
     * @return Stall AoA in degrees
     */
    double getStallAoA() const {
        return stall_aoa_;
    }
    
    /**
     * @brief Get the prediction confidence
     * @return Prediction confidence (0.0-1.0)
     */
    double getPredictionConfidence() const {
        return prediction_confidence_;
    }
    
    /**
     * @brief Set the base stall AoA
     * @param aoa Base stall AoA in degrees
     */
    void setBaseStallAoA(double aoa) {
        stall_aoa_ = aoa;
    }
    
    /**
     * @brief Set the prediction window
     * @param window_sec Prediction window in seconds
     */
    void setPredictionWindow(double window_sec) {
        prediction_window_sec_ = std::max(1.0, std::min(10.0, window_sec));
    }
    
    /**
     * @brief Get stall margin as a percentage
     * @param state Current aircraft state
     * @return Stall margin as a percentage (0-100%)
     */
    double getStallMarginPercent(const AircraftState& state) const {
        double margin = stall_aoa_ - state.angle_of_attack;
        return (margin / stall_aoa_) * 100.0;
    }
    
    /**
     * @brief Get predicted stall margin as a percentage
     * @return Predicted stall margin as a percentage (0-100%)
     */
    double getPredictedStallMarginPercent() const {
        return predicted_stall_margin_percent_;
    }
    
    /**
     * @brief Get stall warning level
     * @param state Current aircraft state
     * @return Warning level (0-5, with 5 being most severe)
     */
    int getWarningLevel(const AircraftState& state) const {
        double margin_percent = getStallMarginPercent(state) / 100.0;
        
        for (size_t i = 0; i < approach_thresholds_.size(); ++i) {
            if (margin_percent <= approach_thresholds_[i]) {
                return static_cast<int>(i + 1);
            }
        }
        
        return 0; // No warning
    }
    
    /**
     * @brief Get prediction metrics
     * @return Struct containing prediction performance metrics
     */
    struct PredictionMetrics {
        int prediction_activated_count;         // Number of times prediction was activated
        double prediction_to_actual_avg_time_sec; // Average time from prediction to actual stall
        double prediction_accuracy;             // Accuracy of predictions (0.0-1.0)
        int false_positive_count;               // Number of false positive predictions
        int false_negative_count;               // Number of false negative predictions (missed actual stalls)
        double prediction_lead_time_sec;        // Average lead time for successful predictions
    };
    
    /**
     * @brief Get prediction performance metrics
     * @return Prediction metrics
     */
    PredictionMetrics getPredictionMetrics() const {
        return metrics_;
    }

private:
    /**
     * @brief Update state history for prediction
     * @param state Current aircraft state
     * @param current_time Current time point
     */
    void updateStateHistory(const AircraftState& state, const std::chrono::steady_clock::time_point& current_time) {
        // Add current state to history
        aoa_history_.push_back(state.angle_of_attack);
        airspeed_history_.push_back(state.airspeed);
        pitch_rate_history_.push_back(state.pitch_rate);
        time_history_.push_back(current_time);
        
        // Limit history size
        const size_t max_history = 100;
        if (aoa_history_.size() > max_history) {
            aoa_history_.erase(aoa_history_.begin());
            airspeed_history_.erase(airspeed_history_.begin());
            pitch_rate_history_.erase(pitch_rate_history_.begin());
            time_history_.erase(time_history_.begin());
        }
    }
    
    /**
     * @brief Adjust the stall AoA based on flight conditions
     * @param state Current aircraft state
     */
    void adjustStallAoA(const AircraftState& state) {
        // In a real implementation, stall AoA would be adjusted based on:
        // - Flap/slat configuration
        // - Mach number (compressibility effects)
        // - Center of gravity position
        // - Aircraft configuration (gear, speedbrakes, etc.)
        // - Icing conditions
        
        // For this simplified example, adjust based only on airspeed
        double base_aoa = 15.0; // Base stall AoA in clean configuration
        
        // Reduce stall AoA at higher speeds (compressibility effects)
        if (state.airspeed > 250.0) {
            base_aoa -= (state.airspeed - 250.0) * 0.02;
        }
        
        // Increase stall AoA at lower speeds (within reason)
        if (state.airspeed < 120.0) {
            base_aoa += (120.0 - state.airspeed) * 0.05;
        }
        
        // Limit to reasonable range
        stall_aoa_ = std::max(10.0, std::min(20.0, base_aoa));
    }
    
    /**
     * @brief Detect if the aircraft is stalled
     * @param state Current aircraft state
     * @return true if stalled, false otherwise
     */
    bool detectStall(const AircraftState& state) {
        // Primary stall indication is AoA exceeding stall AoA
        if (state.angle_of_attack >= stall_aoa_) {
            return true;
        }
        
        // Secondary indications (would be used in a real system):
        // - Sudden airspeed decrease
        // - Roll-off tendency
        // - Pitch-down tendency
        // - Buffet
        
        return false;
    }
    
    /**
     * @brief Detect if the aircraft is approaching a stall
     * @param state Current aircraft state
     * @return true if approaching stall, false otherwise
     */
    bool detectApproachToStall(const AircraftState& state) {
        // Check if AoA is within a margin of stall AoA
        double margin = stall_aoa_ - state.angle_of_attack;
        double margin_percent = (margin / stall_aoa_);
        
        // Approach to stall if within 25% of stall AoA
        if (margin_percent <= 0.25) {
            return true;
        }
        
        return false;
    }
    
    /**
     * @brief Predict stall using Kalman filter state prediction
     * @param state Current aircraft state
     * @param kalman_filter Pointer to Kalman filter
     */
    void predictStallUsingKalmanFilter(const AircraftState& state, KalmanFilter* kalman_filter) {
        // Use Kalman filter to predict future AoA based on current trends
        // This leverages the filter's ability to predict future states
        
        // Get current filtered state
        AircraftState filtered_state = kalman_filter->getFilteredState();
        
        // Calculate current AoA trend using the filter's estimate
        double aoa_rate = filtered_state.pitch_rate - filtered_state.velocity_z / 
                         std::max(1.0, filtered_state.airspeed) * 
                         (180.0 / M_PI); // Simplified AoA rate estimate
        
        // Skip prediction if rate is too low (not trending toward stall)
        if (aoa_rate < aoa_rate_threshold_deg_sec_) {
            return;
        }
        
        // Predict future AoA at different time horizons
        std::vector<double> future_aoa_values;
        std::vector<double> time_horizons = {1.0, 2.0, 3.0, 4.0, 5.0}; // seconds
        
        for (double t : time_horizons) {
            if (t > prediction_window_sec_) {
                break;
            }
            
            // Simple linear prediction using current rate
            double predicted_aoa = filtered_state.angle_of_attack + aoa_rate * t;
            future_aoa_values.push_back(predicted_aoa);
            
            // Check if this predicted AoA exceeds stall threshold
            if (predicted_aoa >= stall_aoa_) {
                // Stall predicted at this time horizon
                predicted_stall_detected_ = true;
                time_to_stall_sec_ = t;
                
                // Calculate confidence based on:
                // 1. Filter innovation magnitude (lower is better)
                // 2. Consistency of AoA trend
                // 3. Prediction horizon (shorter horizon = higher confidence)
                
                double innovation_factor = std::max(0.0, 1.0 - kalman_filter->getPerformanceMetrics().innovation_magnitude / 10.0);
                double horizon_factor = std::max(0.0, 1.0 - (t / prediction_window_sec_));
                double trend_factor = calculateTrendConsistency();
                
                // Combine factors for overall confidence
                prediction_confidence_ = (innovation_factor * 0.4 + horizon_factor * 0.3 + trend_factor * 0.3);
                
                // Calculate predicted margin
                predicted_stall_margin_percent_ = ((stall_aoa_ - predicted_aoa) / stall_aoa_) * 100.0;
                
                break;
            }
        }
    }
    
    /**
     * @brief Predict stall using time-series analysis of historical data
     * @param state Current aircraft state
     */
    void predictStallUsingTimeSeries(const AircraftState& state) {
        // Ensure we have enough history for trend analysis
        if (aoa_history_.size() < prediction_min_samples_) {
            return;
        }
        
        // Calculate AoA trend using linear regression
        double aoa_slope = calculateLinearTrend(aoa_history_);
        
        // Skip prediction if AoA is not increasing fast enough
        if (aoa_slope < aoa_rate_threshold_deg_sec_) {
            return;
        }
        
        // Calculate airspeed trend
        double airspeed_slope = calculateLinearTrend(airspeed_history_);
        
        // Predict future AoA at different time horizons
        double current_aoa = state.angle_of_attack;
        std::vector<double> time_horizons = {1.0, 2.0, 3.0, 4.0, 5.0}; // seconds
        
        for (double t : time_horizons) {
            if (t > prediction_window_sec_) {
                break;
            }
            
            // Predict future AoA using current trend
            double predicted_aoa = current_aoa + aoa_slope * t;
            
            // Adjust prediction based on airspeed trend (decreasing airspeed accelerates stall)
            if (airspeed_slope < 0) {
                double airspeed_factor = std::min(1.0, std::abs(airspeed_slope) / 10.0);
                predicted_aoa += airspeed_factor * 2.0 * t; // Additional AoA increase
            }
            
            // Check if this predicted AoA exceeds stall threshold
            if (predicted_aoa >= stall_aoa_) {
                // Stall predicted at this time horizon
                predicted_stall_detected_ = true;
                time_to_stall_sec_ = t;
                
                // Calculate confidence based on:
                // 1. Consistency of AoA trend
                // 2. Prediction horizon (shorter horizon = higher confidence)
                // 3. Sample size
                
                double trend_factor = calculateTrendConsistency();
                double horizon_factor = std::max(0.0, 1.0 - (t / prediction_window_sec_));
                double sample_factor = std::min(1.0, static_cast<double>(aoa_history_.size()) / 50.0);
                
                // Combine factors for overall confidence
                prediction_confidence_ = (trend_factor * 0.5 + horizon_factor * 0.3 + sample_factor * 0.2);
                
                // Calculate predicted margin
                predicted_stall_margin_percent_ = ((stall_aoa_ - predicted_aoa) / stall_aoa_) * 100.0;
                
                break;
            }
        }
    }
    
    /**
     * @brief Calculate linear trend of a time series
     * @param data Vector of data points
     * @return Slope of the linear trend (units per second)
     */
    double calculateLinearTrend(const std::vector<double>& data) {
        if (data.size() < 2 || data.size() != time_history_.size()) {
            return 0.0;
        }
        
        // Convert time points to seconds relative to most recent point
        std::vector<double> times;
        auto latest_time = time_history_.back();
        
        for (const auto& time_point : time_history_) {
            double seconds = -std::chrono::duration<double>(latest_time - time_point).count();
            times.push_back(seconds);
        }
        
        // Calculate linear regression using least squares method
        double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_xx = 0.0;
        size_t n = data.size();
        
        for (size_t i = 0; i < n; ++i) {
            sum_x += times[i];
            sum_y += data[i];
            sum_xy += times[i] * data[i];
            sum_xx += times[i] * times[i];
        }
        
        // Calculate slope (units per second)
        double slope = 0.0;
        double denominator = n * sum_xx - sum_x * sum_x;
        
        if (std::abs(denominator) > 1e-10) {
            slope = (n * sum_xy - sum_x * sum_y) / denominator;
        }
        
        return slope;
    }
    
    /**
     * @brief Calculate the consistency of the AoA trend
     * @return Consistency factor (0.0-1.0)
     */
    double calculateTrendConsistency() {
        if (aoa_history_.size() < prediction_min_samples_) {
            return 0.0;
        }
        
        // Calculate AoA differences between consecutive samples
        std::vector<double> differences;
        for (size_t i = 1; i < aoa_history_.size(); ++i) {
            differences.push_back(aoa_history_[i] - aoa_history_[i-1]);
        }
        
        // Calculate mean and standard deviation of differences
        double mean = std::accumulate(differences.begin(), differences.end(), 0.0) / differences.size();
        
        double variance = 0.0;
        for (double diff : differences) {
            variance += (diff - mean) * (diff - mean);
        }
        variance /= differences.size();
        
        double std_dev = std::sqrt(variance);
        
        // Calculate coefficient of variation (normalized measure of dispersion)
        double cv = (mean != 0.0) ? std_dev / std::abs(mean) : std::numeric_limits<double>::max();
        
        // Low CV means more consistent trend
        // Map CV to a 0-1 consistency factor (lower CV = higher consistency)
        double consistency = std::max(0.0, 1.0 - std::min(1.0, cv));
        
        return consistency;
    }
    
    /**
     * @brief Update prediction performance metrics
     * @param successful Whether the prediction was successful (true) or a false positive (false)
     */
    void updatePredictionMetrics(bool successful) {
        if (successful) {
            // Calculate time from prediction to actual stall
            auto stall_time = std::chrono::steady_clock::now();
            double prediction_to_actual = std::chrono::duration<double>(
                stall_time - predicted_stall_activation_time_).count();
            
            // Update running average of prediction-to-actual time
            if (metrics_.prediction_activated_count > 0) {
                double prev_total = metrics_.prediction_to_actual_avg_time_sec * 
                                   (metrics_.prediction_activated_count - 1);
                metrics_.prediction_to_actual_avg_time_sec = 
                    (prev_total + prediction_to_actual) / metrics_.prediction_activated_count;
            } else {
                metrics_.prediction_to_actual_avg_time_sec = prediction_to_actual;
            }
            
            // Update lead time metric
            metrics_.prediction_lead_time_sec = 
                (metrics_.prediction_lead_time_sec * (metrics_.prediction_activated_count - 1) + 
                prediction_to_actual) / metrics_.prediction_activated_count;
        }
        
        // Update accuracy metric
        int total_predictions = metrics_.prediction_activated_count;
        int correct_predictions = total_predictions - metrics_.false_positive_count - metrics_.false_negative_count;
        metrics_.prediction_accuracy = (total_predictions > 0) ? 
            static_cast<double>(correct_predictions) / total_predictions : 0.0;
    }

    double stall_aoa_;                        // Current stall AoA (degrees)
    bool stall_detected_;                     // Current stall detection status
    bool approach_to_stall_detected_;         // Current approach to stall status
    bool predicted_stall_detected_;           // Predicted stall status
    double prediction_confidence_;            // Confidence in prediction (0.0-1.0)
    double time_to_stall_sec_;                // Predicted time to stall in seconds
    double predicted_stall_margin_percent_;   // Predicted stall margin as percentage
    std::vector<double> approach_thresholds_; // Thresholds for approach detection
    std::chrono::steady_clock::time_point last_update_time_; // Time of last update
    std::chrono::steady_clock::time_point predicted_stall_activation_time_; // When prediction was activated
    
    // Prediction parameters
    double prediction_window_sec_;            // Look-ahead window in seconds
    size_t prediction_min_samples_;           // Minimum samples for prediction
    double aoa_rate_threshold_deg_sec_;       // Minimum AoA rate for prediction
    double prediction_threshold_;             // Confidence threshold for predictions
    
    // History tracking for prediction
    std::vector<double> aoa_history_;          // History of AoA values
    std::vector<double> airspeed_history_;     // History of airspeed values
    std::vector<double> pitch_rate_history_;   // History of pitch rate values
    std::vector<std::chrono::steady_clock::time_point> time_history_; // Timestamps
    
    // Prediction performance metrics
    PredictionMetrics metrics_;
};

/**
 * @brief Create a predictive stall detector
 * @return Unique pointer to the stall detector
 */
std::unique_ptr<PredictiveStallDetector> createPredictiveStallDetector() {
    return std::make_unique<PredictiveStallDetector>();
}

} // namespace ap