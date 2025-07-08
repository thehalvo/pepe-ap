#include "fuel_management_interface.h"
#include "logger.h"
#include <algorithm>
#include <sstream>
#include <iomanip>

namespace ap {

/**
 * @brief Fuel Monitoring System - Additional monitoring and analysis capabilities
 * 
 * Provides advanced fuel system monitoring, trend analysis, and predictive capabilities
 * to enhance the fuel management interface.
 * 
 * DAL: B (hazardous failure condition)
 */
class FuelMonitoringSystem {
public:
    struct TrendData {
        std::vector<double> fuel_quantities;
        std::vector<double> fuel_flows;
        std::vector<std::chrono::steady_clock::time_point> timestamps;
        double consumption_rate_trend = 0.0;
        double efficiency_trend = 0.0;
        bool trend_valid = false;
    };
    
    struct PredictiveData {
        std::chrono::milliseconds predicted_fuel_exhaustion;
        double predicted_range_nm = 0.0;
        double fuel_efficiency_gph_per_nm = 0.0;
        bool prediction_valid = false;
    };
    
    explicit FuelMonitoringSystem(std::shared_ptr<FuelManagementInterface> fuel_interface)
        : fuel_interface_(fuel_interface)
        , monitoring_active_(false)
        , trend_analysis_enabled_(true)
        , predictive_analysis_enabled_(true)
    {
        trend_data_.fuel_quantities.reserve(1000);
        trend_data_.fuel_flows.reserve(1000);
        trend_data_.timestamps.reserve(1000);
    }
    
    StatusCode initialize() {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        
        if (!fuel_interface_) {
            return StatusCode::INVALID_PARAMETER;
        }
        
        monitoring_active_ = true;
        last_monitoring_time_ = std::chrono::steady_clock::now();
        
        return StatusCode::SUCCESS;
    }
    
    StatusCode updateMonitoring() {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        
        if (!monitoring_active_) {
            return StatusCode::SYSTEM_NOT_OPERATIONAL;
        }
        
        auto current_time = std::chrono::steady_clock::now();
        
        // Get current fuel system data
        FuelSystemData fuel_data = fuel_interface_->getFuelSystemData();
        
        if (fuel_data.data_valid) {
            // Update trend data
            updateTrendData(fuel_data, current_time);
            
            // Perform trend analysis
            if (trend_analysis_enabled_) {
                analyzeTrends();
            }
            
            // Perform predictive analysis
            if (predictive_analysis_enabled_) {
                performPredictiveAnalysis(fuel_data);
            }
            
            // Check for anomalies
            checkFuelAnomalies(fuel_data);
            
            last_monitoring_time_ = current_time;
        }
        
        return StatusCode::SUCCESS;
    }
    
    TrendData getTrendData() const {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        return trend_data_;
    }
    
    PredictiveData getPredictiveData() const {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        return predictive_data_;
    }
    
    std::vector<std::string> getMonitoringAlerts() const {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        return monitoring_alerts_;
    }
    
    void enableTrendAnalysis(bool enable) {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        trend_analysis_enabled_ = enable;
    }
    
    void enablePredictiveAnalysis(bool enable) {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        predictive_analysis_enabled_ = enable;
    }
    
    StatusCode generateMonitoringReport() const {
        std::lock_guard<std::mutex> lock(monitoring_mutex_);
        
        std::ostringstream report;
        report << "=== FUEL MONITORING SYSTEM REPORT ===\n";
        report << "Timestamp: " << std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count() << " ms\n";
        
        // Trend analysis section
        if (trend_data_.trend_valid) {
            report << "\nTREND ANALYSIS:\n";
            report << "  Consumption Rate Trend: " << std::fixed << std::setprecision(2) 
                   << trend_data_.consumption_rate_trend << " GPH/hr\n";
            report << "  Efficiency Trend: " << std::fixed << std::setprecision(2) 
                   << trend_data_.efficiency_trend << "%\n";
            report << "  Data Points: " << trend_data_.fuel_quantities.size() << "\n";
        }
        
        // Predictive analysis section
        if (predictive_data_.prediction_valid) {
            report << "\nPREDICTIVE ANALYSIS:\n";
            report << "  Predicted Fuel Exhaustion: " 
                   << predictive_data_.predicted_fuel_exhaustion.count() / 60000 << " minutes\n";
            report << "  Predicted Range: " << std::fixed << std::setprecision(1) 
                   << predictive_data_.predicted_range_nm << " nm\n";
            report << "  Fuel Efficiency: " << std::fixed << std::setprecision(2) 
                   << predictive_data_.fuel_efficiency_gph_per_nm << " GPH/nm\n";
        }
        
        // Alerts section
        if (!monitoring_alerts_.empty()) {
            report << "\nACTIVE MONITORING ALERTS:\n";
            for (const auto& alert : monitoring_alerts_) {
                report << "  - " << alert << "\n";
            }
        }
        
        // Log the report
        Logger::getInstance().log(LogLevel::INFO, "FuelMonitoringSystem", report.str());
        
        return StatusCode::SUCCESS;
    }

private:
    void updateTrendData(const FuelSystemData& fuel_data, std::chrono::steady_clock::time_point current_time) {
        // Add new data points
        trend_data_.fuel_quantities.push_back(fuel_data.total_fuel_quantity_gallons);
        trend_data_.fuel_flows.push_back(fuel_data.total_fuel_flow_gph);
        trend_data_.timestamps.push_back(current_time);
        
        // Limit trend data size to last 1000 points (approximately 16-17 minutes at 1Hz)
        if (trend_data_.fuel_quantities.size() > 1000) {
            trend_data_.fuel_quantities.erase(trend_data_.fuel_quantities.begin());
            trend_data_.fuel_flows.erase(trend_data_.fuel_flows.begin());
            trend_data_.timestamps.erase(trend_data_.timestamps.begin());
        }
    }
    
    void analyzeTrends() {
        if (trend_data_.fuel_quantities.size() < 10) {
            trend_data_.trend_valid = false;
            return;
        }
        
        // Calculate fuel consumption rate trend using linear regression
        trend_data_.consumption_rate_trend = calculateLinearTrend(trend_data_.fuel_flows);
        
        // Calculate efficiency trend (simplified)
        if (trend_data_.fuel_flows.size() >= 2) {
            double recent_avg = calculateRecentAverage(trend_data_.fuel_flows, 10);
            double historical_avg = calculateHistoricalAverage(trend_data_.fuel_flows);
            
            if (historical_avg > 0.0) {
                trend_data_.efficiency_trend = ((recent_avg - historical_avg) / historical_avg) * 100.0;
            }
        }
        
        trend_data_.trend_valid = true;
    }
    
    void performPredictiveAnalysis(const FuelSystemData& fuel_data) {
        if (!trend_data_.trend_valid || fuel_data.total_fuel_flow_gph <= 0.0) {
            predictive_data_.prediction_valid = false;
            return;
        }
        
        // Predict fuel exhaustion time based on current flow rate and trend
        double predicted_flow_rate = fuel_data.total_fuel_flow_gph + trend_data_.consumption_rate_trend;
        predicted_flow_rate = std::max(0.1, predicted_flow_rate); // Prevent division by zero
        
        double hours_remaining = fuel_data.total_fuel_quantity_gallons / predicted_flow_rate;
        predictive_data_.predicted_fuel_exhaustion = 
            std::chrono::milliseconds(static_cast<int64_t>(hours_remaining * 3600000));
        
        // Calculate fuel efficiency (simplified - would need aircraft performance data in real system)
        predictive_data_.fuel_efficiency_gph_per_nm = predicted_flow_rate / 120.0; // Assume 120 knots average speed
        predictive_data_.predicted_range_nm = fuel_data.total_fuel_quantity_gallons / predictive_data_.fuel_efficiency_gph_per_nm;
        
        predictive_data_.prediction_valid = true;
    }
    
    void checkFuelAnomalies(const FuelSystemData& fuel_data) {
        monitoring_alerts_.clear();
        
        // Check for sudden fuel consumption changes
        if (trend_data_.fuel_flows.size() >= 5) {
            double recent_flow = calculateRecentAverage(trend_data_.fuel_flows, 3);
            double baseline_flow = calculateRecentAverage(trend_data_.fuel_flows, 10);
            
            if (baseline_flow > 0.0) {
                double change_percent = ((recent_flow - baseline_flow) / baseline_flow) * 100.0;
                
                if (change_percent > 25.0) {
                    monitoring_alerts_.push_back("ANOMALY: Fuel consumption increased by " + 
                                                std::to_string(static_cast<int>(change_percent)) + "%");
                } else if (change_percent < -25.0) {
                    monitoring_alerts_.push_back("ANOMALY: Fuel consumption decreased by " + 
                                                std::to_string(static_cast<int>(-change_percent)) + "%");
                }
            }
        }
        
        // Check for fuel quantity inconsistencies
        double total_tank_capacity = 0.0;
        for (const auto& tank : fuel_data.tank_data) {
            total_tank_capacity += tank.max_capacity_lbs;
            
            // Check individual tank anomalies
            if (tank.quantity_data.data_valid && tank.flow_data.data_valid) {
                if (tank.quantity_data.fuel_quantity_lbs > tank.max_capacity_lbs * 1.05) {
                    monitoring_alerts_.push_back("ANOMALY: Tank " + tank.tank_identifier + " quantity exceeds capacity");
                }
            }
        }
        
        // Check for rapid fuel quantity changes that don't match flow rates
        if (trend_data_.fuel_quantities.size() >= 3) {
            size_t size = trend_data_.fuel_quantities.size();
            double quantity_change = trend_data_.fuel_quantities[size-1] - trend_data_.fuel_quantities[size-3];
            auto time_delta = std::chrono::duration_cast<std::chrono::seconds>(
                trend_data_.timestamps[size-1] - trend_data_.timestamps[size-3]);
            
            if (time_delta.count() > 0) {
                double expected_change = -(fuel_data.total_fuel_flow_gph * time_delta.count() / 3600.0);
                double change_difference = std::abs(quantity_change - expected_change);
                
                if (change_difference > 5.0) { // 5 gallon threshold
                    monitoring_alerts_.push_back("ANOMALY: Fuel quantity change doesn't match flow rate");
                }
            }
        }
        
        // Check sensor consistency
        uint32_t operational_qty_sensors = fuel_interface_->getOperationalQuantitySensorCount();
        uint32_t operational_flow_sensors = fuel_interface_->getOperationalFlowSensorCount();
        
        if (operational_qty_sensors < 2) {
            monitoring_alerts_.push_back("WARNING: Insufficient fuel quantity sensor redundancy");
        }
        
        if (operational_flow_sensors < 2) {
            monitoring_alerts_.push_back("WARNING: Insufficient fuel flow sensor redundancy");
        }
    }
    
    double calculateLinearTrend(const std::vector<double>& data) const {
        if (data.size() < 2) return 0.0;
        
        size_t n = data.size();
        double sum_x = 0.0, sum_y = 0.0, sum_xy = 0.0, sum_x2 = 0.0;
        
        for (size_t i = 0; i < n; ++i) {
            double x = static_cast<double>(i);
            double y = data[i];
            sum_x += x;
            sum_y += y;
            sum_xy += x * y;
            sum_x2 += x * x;
        }
        
        double denominator = n * sum_x2 - sum_x * sum_x;
        if (std::abs(denominator) < 1e-10) return 0.0;
        
        return (n * sum_xy - sum_x * sum_y) / denominator;
    }
    
    double calculateRecentAverage(const std::vector<double>& data, size_t num_points) const {
        if (data.empty()) return 0.0;
        
        size_t start_index = (data.size() > num_points) ? data.size() - num_points : 0;
        double sum = 0.0;
        size_t count = 0;
        
        for (size_t i = start_index; i < data.size(); ++i) {
            sum += data[i];
            count++;
        }
        
        return (count > 0) ? sum / count : 0.0;
    }
    
    double calculateHistoricalAverage(const std::vector<double>& data) const {
        if (data.empty()) return 0.0;
        
        double sum = 0.0;
        for (double value : data) {
            sum += value;
        }
        
        return sum / data.size();
    }
    
    std::shared_ptr<FuelManagementInterface> fuel_interface_;
    mutable std::mutex monitoring_mutex_;
    
    bool monitoring_active_;
    bool trend_analysis_enabled_;
    bool predictive_analysis_enabled_;
    
    TrendData trend_data_;
    PredictiveData predictive_data_;
    std::vector<std::string> monitoring_alerts_;
    
    std::chrono::steady_clock::time_point last_monitoring_time_;
};

/**
 * @brief Factory function to create fuel monitoring system
 */
std::unique_ptr<FuelMonitoringSystem> createFuelMonitoringSystem(
    std::shared_ptr<FuelManagementInterface> fuel_interface) {
    return std::make_unique<FuelMonitoringSystem>(fuel_interface);
}

} // namespace ap