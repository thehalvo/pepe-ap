#ifndef PREDICTIVE_STALL_DETECTOR_H
#define PREDICTIVE_STALL_DETECTOR_H

#include "ap_types.h"
#include "data_fusion.h"
#include <chrono>
#include <vector>
#include <memory>

namespace ap {

/**
 * @brief Predictive Stall Detector class
 *
 * Implements advanced stall detection algorithms with predictive capabilities.
 * Uses time series analysis of AoA, airspeed, and pitch rate to predict future
 * stall conditions before they occur.
 *
 * DAL: A (catastrophic failure condition)
 */
class PredictiveStallDetector {
public:
    /**
     * @brief Prediction performance metrics
     */
    struct PredictionMetrics {
        int prediction_activated_count{0};
        double prediction_to_actual_avg_time_sec{0.0};
        double prediction_accuracy{0.0};
        int false_positive_count{0};
        int false_negative_count{0};
        double prediction_lead_time_sec{0.0};
    };

    PredictiveStallDetector();
    virtual ~PredictiveStallDetector() = default;

    /**
     * @brief Update the stall detector with current aircraft state
     * @param state Current aircraft state
     * @param kalman_filter Optional pointer to Kalman filter for state prediction
     * @return true if a stall is detected or predicted, false otherwise
     */
    bool update(const AircraftState& state, KalmanFilter* kalman_filter = nullptr);

    /**
     * @brief Check if a stall is currently detected
     */
    bool isStallDetected() const;

    /**
     * @brief Check if an approach to stall is currently detected
     */
    bool isApproachToStallDetected() const;

    /**
     * @brief Check if a stall is predicted to occur within the prediction window
     */
    bool isPredictedStallDetected() const;

    /**
     * @brief Get the predicted time to stall
     * @return Time to stall in seconds, or max double if no stall predicted
     */
    double getTimeToStall() const;

    /**
     * @brief Get the current stall AoA
     * @return Stall AoA in degrees
     */
    double getStallAoA() const;

    /**
     * @brief Get the prediction confidence
     * @return Prediction confidence (0.0 to 1.0)
     */
    double getPredictionConfidence() const;

    /**
     * @brief Set the base stall AoA
     * @param aoa Base stall AoA in degrees
     */
    void setBaseStallAoA(double aoa);

    /**
     * @brief Set the prediction window
     * @param window_sec Prediction window in seconds
     */
    void setPredictionWindow(double window_sec);

    /**
     * @brief Get stall margin as a percentage
     * @param state Current aircraft state
     * @return Stall margin as a percentage (0 to 100%)
     */
    double getStallMarginPercent(const AircraftState& state) const;

    /**
     * @brief Get predicted stall margin as a percentage
     * @return Predicted stall margin as a percentage (0 to 100%)
     */
    double getPredictedStallMarginPercent() const;

    /**
     * @brief Get stall warning level
     * @param state Current aircraft state
     * @return Warning level (0 to 5, with 5 being most severe)
     */
    int getWarningLevel(const AircraftState& state) const;

    /**
     * @brief Get prediction performance metrics
     */
    PredictionMetrics getPredictionMetrics() const;

protected:
    void updateStateHistory(const AircraftState& state, const std::chrono::steady_clock::time_point& current_time);
    void adjustStallAoA(const AircraftState& state);
    bool detectStall(const AircraftState& state) const;
    bool detectApproachToStall(const AircraftState& state) const;
    void predictStallUsingKalmanFilter(const AircraftState& state, KalmanFilter* kalman_filter);
    void predictStallUsingTimeSeries(const AircraftState& state);
    void updatePredictionMetrics(bool successful_prediction);

    double stall_aoa_;
    bool stall_detected_;
    bool approach_to_stall_detected_;
    bool predicted_stall_detected_;
    double prediction_confidence_;
    double time_to_stall_sec_;
    double predicted_stall_margin_percent_;
    std::chrono::steady_clock::time_point last_update_time_;
    std::chrono::steady_clock::time_point predicted_stall_activation_time_;

    std::vector<double> approach_thresholds_;
    double prediction_window_sec_;
    size_t prediction_min_samples_;
    double aoa_rate_threshold_deg_sec_;
    double prediction_threshold_;

    std::vector<double> aoa_history_;
    std::vector<double> airspeed_history_;
    std::vector<double> pitch_rate_history_;
    std::vector<std::chrono::steady_clock::time_point> time_history_;

    PredictionMetrics metrics_;
};

std::unique_ptr<PredictiveStallDetector> createPredictiveStallDetector();

} // namespace ap

#endif // PREDICTIVE_STALL_DETECTOR_H
