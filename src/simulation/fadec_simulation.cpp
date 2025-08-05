#include "fadec_interface.h"
#include <random>
#include <cmath>
#include <algorithm>

namespace avionics {
namespace systems {
namespace simulation {

class FADECSimulation : public FADECInterface {
private:
    FADECConfig config_;
    EngineParameters params_;
    FADECStatus status_;
    ThrustLeverPosition lever_position_;
    EngineLimits limits_;
    FADECCommand last_command_;
    FADECPerformanceMetrics metrics_;
    
    bool initialized_ = false;
    bool engine_running_ = false;
    float current_n1_ = 0.0f;
    float current_n2_ = 0.0f;
    float current_egt_ = 100.0f;
    float current_fuel_flow_ = 0.0f;
    
    std::vector<ParameterCallback> param_callbacks_;
    std::vector<StatusCallback> status_callbacks_;
    std::vector<FaultCallback> fault_callbacks_;
    
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> noise_{0.0f, 0.1f};
    
    void updateEngineModel() {
        auto now = std::chrono::steady_clock::now();
        
        // Simple engine dynamics simulation
        if (engine_running_) {
            float target_n1 = last_command_.thrust_command_percent * 0.95f + 5.0f;
            current_n1_ += (target_n1 - current_n1_) * 0.1f;
            current_n2_ = current_n1_ * 1.05f + noise_(rng_);
            current_egt_ = 400.0f + current_n1_ * 5.0f + noise_(rng_) * 10.0f;
            current_fuel_flow_ = 500.0f + current_n1_ * 50.0f;
        } else {
            current_n1_ *= 0.95f;
            current_n2_ *= 0.94f;
            current_egt_ = std::max(100.0f, current_egt_ - 5.0f);
            current_fuel_flow_ = 0.0f;
        }
        
        // Update parameters
        params_.n1_percent = current_n1_ + noise_(rng_);
        params_.n2_percent = current_n2_ + noise_(rng_);
        params_.egt_celsius = current_egt_;
        params_.fuel_flow_kg_hr = current_fuel_flow_;
        params_.thrust_n = current_n1_ * 10000.0f;
        
        params_.oil_pressure_psi = engine_running_ ? 50.0f + noise_(rng_) * 2.0f : 0.0f;
        params_.oil_temperature_c = engine_running_ ? 80.0f + noise_(rng_) * 5.0f : 25.0f;
        params_.fuel_pressure_psi = engine_running_ ? 30.0f + noise_(rng_) : 0.0f;
        params_.vibration_n1_ips = 0.5f + std::abs(noise_(rng_)) * 0.2f;
        params_.vibration_n2_ips = 0.4f + std::abs(noise_(rng_)) * 0.15f;
        
        params_.engine_running = engine_running_;
        params_.data_valid = true;
        params_.timestamp = now;
        
        // Notify callbacks
        for (const auto& cb : param_callbacks_) {
            cb(params_);
        }
    }
    
public:
    bool initialize(const FADECConfig& config) override {
        config_ = config;
        
        // Initialize limits
        limits_.n1_max_percent = 104.5f;
        limits_.n2_max_percent = 105.0f;
        limits_.egt_max_celsius = 950.0f;
        limits_.egt_max_continuous_c = 925.0f;
        limits_.oil_pressure_min_psi = 25.0f;
        limits_.oil_pressure_max_psi = 90.0f;
        limits_.oil_temp_max_celsius = 140.0f;
        limits_.vibration_caution_ips = 1.5f;
        limits_.vibration_warning_ips = 2.0f;
        
        // Initialize status
        status_.current_mode = EngineMode::SHUTDOWN;
        status_.fadec_operative = true;
        status_.alternate_mode = false;
        status_.manual_mode = false;
        status_.thrust_locked = false;
        status_.maintenance_required = false;
        status_.fault_code = 0;
        status_.fault_description = "No faults";
        
        initialized_ = true;
        return true;
    }
    
    bool configure(const FADECConfig& config) override {
        config_ = config;
        return true;
    }
    
    FADECConfig getConfiguration() const override {
        return config_;
    }
    
    bool sendCommand(const FADECCommand& command) override {
        last_command_ = command;
        status_.current_mode = command.requested_mode;
        
        // Update metrics
        metrics_.command_latency_ms = 0.5f;
        metrics_.control_cycles++;
        
        updateEngineModel();
        return true;
    }
    
    bool setEngineMode(EngineMode mode) override {
        status_.current_mode = mode;
        
        if (mode == EngineMode::SHUTDOWN) {
            engine_running_ = false;
        }
        
        for (const auto& cb : status_callbacks_) {
            cb(status_);
        }
        
        return true;
    }
    
    bool setThrustTarget(float thrust_percent) override {
        last_command_.thrust_command_percent = std::clamp(thrust_percent, 0.0f, 100.0f);
        updateEngineModel();
        return true;
    }
    
    EngineParameters getEngineParameters() const override {
        return params_;
    }
    
    FADECStatus getFADECStatus() const override {
        return status_;
    }
    
    ThrustLeverPosition getThrustLeverPosition() const override {
        ThrustLeverPosition pos = lever_position_;
        pos.angle_deg = last_command_.thrust_command_percent * 0.9f - 10.0f;
        pos.resolver_1_deg = pos.angle_deg + noise_(const_cast<FADECSimulation*>(this)->rng_) * 0.1f;
        pos.resolver_2_deg = pos.angle_deg + noise_(const_cast<FADECSimulation*>(this)->rng_) * 0.1f;
        pos.data_valid = true;
        pos.timestamp = std::chrono::steady_clock::now();
        return pos;
    }
    
    EngineLimits getEngineLimits() const override {
        return limits_;
    }
    
    bool initiateStart() override {
        if (!engine_running_) {
            engine_running_ = true;
            status_.current_mode = EngineMode::STARTING;
            current_n1_ = 5.0f;
            current_n2_ = 7.0f;
            current_egt_ = 200.0f;
            updateEngineModel();
        }
        return true;
    }
    
    bool abortStart() override {
        if (status_.current_mode == EngineMode::STARTING) {
            engine_running_ = false;
            status_.current_mode = EngineMode::SHUTDOWN;
            updateEngineModel();
        }
        return true;
    }
    
    bool confirmLightOff() override {
        if (status_.current_mode == EngineMode::STARTING && current_egt_ > 150.0f) {
            return true;
        }
        return false;
    }
    
    bool initiateShutdown() override {
        engine_running_ = false;
        status_.current_mode = EngineMode::SHUTDOWN;
        updateEngineModel();
        return true;
    }
    
    bool emergencyShutdown() override {
        engine_running_ = false;
        status_.current_mode = EngineMode::SHUTDOWN;
        current_fuel_flow_ = 0.0f;
        updateEngineModel();
        return true;
    }
    
    bool enableSurgeProtection(bool enable) override {
        config_.surge_protection_enabled = enable;
        return true;
    }
    
    bool enableOverspeedProtection(bool enable) override {
        config_.overspeed_protection_enabled = enable;
        return true;
    }
    
    bool enableOvertempProtection(bool enable) override {
        config_.overtemp_protection_enabled = enable;
        return true;
    }
    
    bool deployReverser() override {
        if (engine_running_ && status_.current_mode != EngineMode::REVERSE) {
            status_.current_mode = EngineMode::REVERSE;
            params_.reverse_deployed = true;
            return true;
        }
        return false;
    }
    
    bool stowReverser() override {
        if (params_.reverse_deployed) {
            params_.reverse_deployed = false;
            status_.current_mode = EngineMode::GROUND_IDLE;
            return true;
        }
        return false;
    }
    
    bool isReverserDeployed() const override {
        return params_.reverse_deployed;
    }
    
    bool isHealthy() const override {
        return status_.fadec_operative && status_.fault_code == 0;
    }
    
    bool runBuiltInTest() override {
        metrics_.control_cycles++;
        return true;
    }
    
    std::vector<std::string> getActiveFaults() const override {
        std::vector<std::string> faults;
        if (status_.fault_code != 0) {
            faults.push_back(status_.fault_description);
        }
        return faults;
    }
    
    void clearFault(uint32_t fault_code) override {
        if (status_.fault_code == fault_code) {
            status_.fault_code = 0;
            status_.fault_description = "No faults";
        }
    }
    
    FADECPerformanceMetrics getPerformanceMetrics() const override {
        return metrics_;
    }
    
    void resetPerformanceMetrics() override {
        metrics_ = FADECPerformanceMetrics{};
    }
    
    void registerParameterCallback(ParameterCallback callback) override {
        param_callbacks_.push_back(callback);
    }
    
    void registerStatusCallback(StatusCallback callback) override {
        status_callbacks_.push_back(callback);
    }
    
    void registerFaultCallback(FaultCallback callback) override {
        fault_callbacks_.push_back(callback);
    }
};

// FADEC System Manager implementation
class FADECSystemManagerSimulation : public FADECSystemManager {
private:
    std::map<EnginePosition, std::shared_ptr<FADECInterface>> engines_;
    bool autothrottle_active_ = false;
    std::string autothrottle_mode_ = "SPEED";
    
public:
    bool registerEngine(EnginePosition position, 
                       std::shared_ptr<FADECInterface> fadec) override {
        engines_[position] = fadec;
        return true;
    }
    
    bool unregisterEngine(EnginePosition position) override {
        engines_.erase(position);
        return true;
    }
    
    bool setAllEnginesMode(EngineMode mode) override {
        for (auto& [pos, engine] : engines_) {
            engine->setEngineMode(mode);
        }
        return true;
    }
    
    bool setSymmetricThrust(float thrust_percent) override {
        for (auto& [pos, engine] : engines_) {
            engine->setThrustTarget(thrust_percent);
        }
        return true;
    }
    
    bool performAutostart() override {
        for (auto& [pos, engine] : engines_) {
            engine->initiateStart();
        }
        return true;
    }
    
    bool performAutoshutdown() override {
        for (auto& [pos, engine] : engines_) {
            engine->initiateShutdown();
        }
        return true;
    }
    
    std::map<EnginePosition, EngineParameters> getAllEngineParameters() const override {
        std::map<EnginePosition, EngineParameters> params;
        for (const auto& [pos, engine] : engines_) {
            params[pos] = engine->getEngineParameters();
        }
        return params;
    }
    
    std::map<EnginePosition, FADECStatus> getAllFADECStatus() const override {
        std::map<EnginePosition, FADECStatus> status;
        for (const auto& [pos, engine] : engines_) {
            status[pos] = engine->getFADECStatus();
        }
        return status;
    }
    
    bool enableThrustAsymmetryProtection(bool enable) override {
        return true;
    }
    
    bool enableAutoRelight(bool enable) override {
        return true;
    }
    
    float getThrustAsymmetry() const override {
        if (engines_.size() < 2) return 0.0f;
        
        float min_thrust = 100000.0f;
        float max_thrust = 0.0f;
        
        for (const auto& [pos, engine] : engines_) {
            float thrust = engine->getEngineParameters().thrust_n;
            min_thrust = std::min(min_thrust, thrust);
            max_thrust = std::max(max_thrust, thrust);
        }
        
        return (max_thrust - min_thrust) / max_thrust * 100.0f;
    }
    
    bool isSystemHealthy() const override {
        for (const auto& [pos, engine] : engines_) {
            if (!engine->isHealthy()) return false;
        }
        return true;
    }
    
    std::vector<std::string> getSystemFaults() const override {
        std::vector<std::string> all_faults;
        for (const auto& [pos, engine] : engines_) {
            auto faults = engine->getActiveFaults();
            all_faults.insert(all_faults.end(), faults.begin(), faults.end());
        }
        return all_faults;
    }
    
    bool setAutothrottleActive(bool active) override {
        autothrottle_active_ = active;
        return true;
    }
    
    bool setAutothrottleMode(const std::string& mode) override {
        autothrottle_mode_ = mode;
        return true;
    }
    
    float getComputedThrustCommand() const override {
        // Simple simulation of autothrottle
        if (!autothrottle_active_) return 0.0f;
        
        if (autothrottle_mode_ == "SPEED") {
            return 75.0f;  // Cruise thrust
        } else if (autothrottle_mode_ == "TOGA") {
            return 100.0f;  // Takeoff thrust
        }
        
        return 50.0f;  // Default
    }
};

} // namespace simulation
} // namespace systems
} // namespace avionics