#ifndef DATA_FUSION_H
#define DATA_FUSION_H

#include "ap_types.h"
#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

namespace ap {

/**
 * @brief Interface for a data fusion filter
 * 
 * DAL: B (hazardous failure condition)
 */
class DataFusionFilter {
public:
    virtual ~DataFusionFilter() = default;
    
    /**
     * @brief Initialize the filter
     * @return Status code indicating success or failure
     */
    virtual StatusCode initialize() = 0;
    
    /**
     * @brief Reset the filter state
     */
    virtual void reset() = 0;
    
    /**
     * @brief Update the filter with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    virtual StatusCode update(const SensorData& sensor_data) = 0;
    
    /**
     * @brief Get the filtered aircraft state
     * @return Filtered aircraft state
     */
    virtual AircraftState getFilteredState() const = 0;
    
    /**
     * @brief Check if the filter is valid
     * @return true if the filter is valid, false otherwise
     */
    virtual bool isValid() const = 0;
};

/**
 * @brief Kalman filter for data fusion
 * 
 * DAL: B (hazardous failure condition)
 */
class KalmanFilter : public DataFusionFilter {
public:
    KalmanFilter();
    ~KalmanFilter() override = default;
    
    /**
     * @brief Initialize the Kalman filter
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Reset the Kalman filter state
     */
    void reset() override;
    
    /**
     * @brief Update the Kalman filter with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data) override;
    
    /**
     * @brief Get the filtered aircraft state
     * @return Filtered aircraft state
     */
    AircraftState getFilteredState() const override;
    
    /**
     * @brief Check if the filter is valid
     * @return true if the filter is valid, false otherwise
     */
    bool isValid() const override;
    
    /**
     * @brief Set the process noise covariance
     * @param process_noise Process noise covariance
     */
    void setProcessNoise(double process_noise);
    
    /**
     * @brief Set the measurement noise covariance
     * @param measurement_noise Measurement noise covariance
     */
    void setMeasurementNoise(double measurement_noise);

private:
    AircraftState filtered_state_;
    
    // Kalman filter parameters
    double process_noise_;
    double measurement_noise_;
    
    // State and covariance matrices
    // In a real implementation, these would be proper matrices
    std::vector<double> state_;
    std::vector<double> covariance_;
    
    // Filter status
    bool initialized_;
    bool valid_;
    
    // Last update time
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Complementary filter for data fusion
 * 
 * A simpler alternative to Kalman filtering
 * 
 * DAL: B (hazardous failure condition)
 */
class ComplementaryFilter : public DataFusionFilter {
public:
    ComplementaryFilter();
    ~ComplementaryFilter() override = default;
    
    /**
     * @brief Initialize the complementary filter
     * @return Status code indicating success or failure
     */
    StatusCode initialize() override;
    
    /**
     * @brief Reset the complementary filter state
     */
    void reset() override;
    
    /**
     * @brief Update the complementary filter with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data) override;
    
    /**
     * @brief Get the filtered aircraft state
     * @return Filtered aircraft state
     */
    AircraftState getFilteredState() const override;
    
    /**
     * @brief Check if the filter is valid
     * @return true if the filter is valid, false otherwise
     */
    bool isValid() const override;
    
    /**
     * @brief Set the filter time constant
     * @param time_constant Time constant in seconds
     */
    void setTimeConstant(double time_constant);

private:
    AircraftState filtered_state_;
    
    // Complementary filter parameters
    double alpha_; // Filter coefficient
    
    // Filter status
    bool initialized_;
    bool valid_;
    
    // Last update time
    std::chrono::steady_clock::time_point last_update_time_;
    
    // Thread safety
    mutable std::mutex mutex_;
};

/**
 * @brief Data Fusion manager
 * 
 * Manages multiple data fusion filters and provides a unified interface
 * 
 * DAL: B (hazardous failure condition)
 */
class DataFusionManager {
public:
    DataFusionManager();
    ~DataFusionManager();
    
    /**
     * @brief Initialize the data fusion manager
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Update the data fusion with new sensor data
     * @param sensor_data New sensor data
     * @return Status code indicating success or failure
     */
    StatusCode update(const SensorData& sensor_data);
    
    /**
     * @brief Get the fused aircraft state
     * @return Fused aircraft state
     */
    AircraftState getFusedState() const;
    
    /**
     * @brief Add a new data fusion filter
     * @param filter Pointer to the filter to add
     * @return Status code indicating success or failure
     */
    StatusCode addFilter(std::unique_ptr<DataFusionFilter> filter);
    
    /**
     * @brief Get the number of valid filters
     * @return Number of valid filters
     */
    int getValidFilterCount() const;
    
    /**
     * @brief Check if the data fusion is valid
     * @return true if the data fusion is valid, false otherwise
     */
    bool isValid() const;

private:
    /**
     * @brief Combine states from multiple filters
     * @param states Vector of aircraft states from different filters
     * @return Combined aircraft state
     */
    AircraftState combineStates(const std::vector<AircraftState>& states) const;

    std::vector<std::unique_ptr<DataFusionFilter>> filters_;
    AircraftState fused_state_;
    bool initialized_;
    mutable std::mutex mutex_;
};

} // namespace ap

#endif // DATA_FUSION_H