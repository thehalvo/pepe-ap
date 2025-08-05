#include "cabin_pressure_interface.h"
#include <random>
#include <cmath>
#include <algorithm>

namespace avionics {
namespace systems {
namespace simulation {

class CabinPressureSimulation : public CabinPressureInterface {
private:
    CabinPressureConfig config_;
    std::map<CabinZone, CabinPressureData> zone_pressures_;
    std::vector<PressureValveStatus> valves_;
    PressurizationSchedule schedule_;
    PressureControllerStatus controller_status_;
    CabinPressureHealth health_;
    PressureSystemMetrics metrics_;
    
    bool initialized_ = false;
    bool auto_mode_ = true;
    float current_cabin_altitude_ = 0.0f;
    float target_cabin_altitude_ = 0.0f;
    float current_rate_ = 0.0f;
    float target_rate_ = 300.0f;  // Normal rate 300 fpm
    float aircraft_altitude_ = 0.0f;
    float outside_pressure_psi_ = 14.7f;  // Sea level
    
    std::vector<PressureCallback> pressure_callbacks_;
    std::vector<WarningCallback> warning_callbacks_;
    std::vector<ModeChangeCallback> mode_callbacks_;
    
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> noise_{0.0f, 10.0f};
    std::normal_distribution<float> small_noise_{0.0f, 0.5f};
    
    float altitudeToPressure(float altitude_ft) {
        // Standard atmosphere pressure calculation
        return 14.7f * std::pow(1.0f - (altitude_ft / 145442.0f), 5.255f);
    }
    
    float pressureToAltitude(float pressure_psi) {
        // Inverse of altitude to pressure
        return 145442.0f * (1.0f - std::pow(pressure_psi / 14.7f, 1.0f / 5.255f));
    }
    
    void updateCabinModel() {
        auto now = std::chrono::steady_clock::now();
        
        // Simple cabin pressure dynamics
        float altitude_error = target_cabin_altitude_ - current_cabin_altitude_;
        float desired_rate = std::clamp(altitude_error * 0.1f, -target_rate_, target_rate_);
        
        // Rate limiting
        float rate_change = (desired_rate - current_rate_) * 0.1f;
        current_rate_ += rate_change;
        
        // Update cabin altitude
        current_cabin_altitude_ += current_rate_ / 60.0f;  // Convert fpm to feet per second
        current_cabin_altitude_ = std::max(0.0f, current_cabin_altitude_);
        
        // Calculate pressures
        float cabin_pressure = altitudeToPressure(current_cabin_altitude_);
        float differential = cabin_pressure - outside_pressure_psi_;
        
        // Update all zones with slight variations
        for (auto& [zone, data] : zone_pressures_) {
            data.cabin_altitude_ft = current_cabin_altitude_ + noise_(rng_);
            data.cabin_pressure_psi = cabin_pressure + small_noise_(rng_) * 0.1f;
            data.differential_pressure_psi = differential;
            data.rate_of_change_fpm = current_rate_ + small_noise_(rng_) * 10.0f;
            data.temperature_celsius = 22.0f + small_noise_(rng_) * 2.0f;
            data.humidity_percent = 40.0f + small_noise_(rng_) * 5.0f;
            
            // Air quality simulation
            data.oxygen_percent = 20.9f - (current_cabin_altitude_ / 50000.0f);
            data.co2_ppm = 400.0f + std::abs(noise_(rng_)) * 100.0f;
            data.co_ppm = 0.5f + std::abs(small_noise_(rng_)) * 0.5f;
            
            // Flow rates
            data.inflow_rate_cfm = 1000.0f + noise_(rng_) * 50.0f;
            data.outflow_rate_cfm = data.inflow_rate_cfm - 50.0f;  // Slight positive pressure
            data.leak_rate_cfm = 10.0f + std::abs(small_noise_(rng_)) * 5.0f;
            
            // Status checks
            data.pressure_normal = (differential > 0.1f && differential < config_.max_differential_pressure_psi);
            data.rate_normal = std::abs(current_rate_) < config_.rapid_depress_rate_fpm;
            data.air_quality_good = data.oxygen_percent > 19.5f && data.co2_ppm < 1000.0f;
            
            // Warning levels
            if (current_cabin_altitude_ > config_.high_altitude_warning_ft) {
                data.warning_level = PressureWarningLevel::WARNING;
            } else if (current_cabin_altitude_ > 8000.0f) {
                data.warning_level = PressureWarningLevel::CAUTION;
            } else {
                data.warning_level = PressureWarningLevel::NORMAL;
            }
            
            data.timestamp = now;
            
            // Notify callbacks
            for (const auto& cb : pressure_callbacks_) {
                cb(data);
            }
        }
        
        // Update valve positions based on control
        float outflow_position = 50.0f + (altitude_error * 0.01f);
        outflow_position = std::clamp(outflow_position, 0.0f, 100.0f);
        
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::OUTFLOW_VALVE_FWD ||
                valve.type == PressureValveType::OUTFLOW_VALVE_AFT) {
                valve.position_percent = outflow_position + small_noise_(rng_);
                valve.commanded_position = outflow_position;
                valve.motor_running = std::abs(valve.position_percent - valve.commanded_position) > 1.0f;
            }
            valve.timestamp = now;
        }
        
        // Update health status
        health_.system_operative = true;
        health_.auto_control_available = true;
        health_.manual_control_available = true;
        health_.all_valves_operative = true;
        health_.sensors_valid = true;
        health_.within_limits = zone_pressures_[CabinZone::MID_CABIN].pressure_normal;
        health_.active_warnings = (current_cabin_altitude_ > 8000.0f) ? 1 : 0;
        health_.timestamp = now;
        
        // Update metrics
        metrics_.control_accuracy_ft = std::abs(target_cabin_altitude_ - current_cabin_altitude_);
        metrics_.rate_accuracy_fpm = std::abs(target_rate_ - current_rate_);
        metrics_.response_time_s = 2.0f + small_noise_(rng_) * 0.5f;
    }
    
public:
    bool initialize(const CabinPressureConfig& config) override {
        config_ = config;
        
        // Initialize zones
        std::vector<CabinZone> zones = {
            CabinZone::COCKPIT, CabinZone::FORWARD_CABIN,
            CabinZone::MID_CABIN, CabinZone::AFT_CABIN
        };
        
        for (auto zone : zones) {
            zone_pressures_[zone] = CabinPressureData{};
        }
        
        // Initialize valves
        valves_.clear();
        std::vector<PressureValveType> valve_types = {
            PressureValveType::OUTFLOW_VALVE_FWD,
            PressureValveType::OUTFLOW_VALVE_AFT,
            PressureValveType::SAFETY_VALVE,
            PressureValveType::NEGATIVE_RELIEF_VALVE
        };
        
        for (auto type : valve_types) {
            PressureValveStatus valve;
            valve.type = type;
            valve.position_percent = (type == PressureValveType::OUTFLOW_VALVE_FWD ||
                                    type == PressureValveType::OUTFLOW_VALVE_AFT) ? 50.0f : 0.0f;
            valve.commanded_position = valve.position_percent;
            valve.motor_running = false;
            valve.position_valid = true;
            valve.motor_current_amps = 0.0f;
            valve.temperature_celsius = 25.0f;
            valve.cycle_count = 1000;
            valve.manual_override_active = false;
            valve.fault_flags = 0;
            valves_.push_back(valve);
        }
        
        // Initialize schedule
        schedule_.takeoff_elevation_ft = 0.0f;
        schedule_.landing_elevation_ft = 0.0f;
        schedule_.cruise_altitude_ft = 35000.0f;
        schedule_.max_cabin_altitude_ft = 8000.0f;
        schedule_.max_differential_psi = 8.5f;
        schedule_.normal_rate_fpm = 300.0f;
        schedule_.max_rate_fpm = 500.0f;
        schedule_.emergency_descent_rate_fpm = 2000.0f;
        
        // Initialize controller status
        controller_status_.current_mode = PressurizationMode::GROUND;
        controller_status_.auto_mode_active = true;
        controller_status_.manual_mode_active = false;
        controller_status_.active_controller = 1;
        controller_status_.controller_1_healthy = true;
        controller_status_.controller_2_healthy = true;
        controller_status_.active_schedule = schedule_;
        controller_status_.target_cabin_altitude_ft = 0.0f;
        controller_status_.target_rate_fpm = 300.0f;
        controller_status_.fault_flags = 0;
        controller_status_.status_message = "Normal operation";
        
        initialized_ = true;
        updateCabinModel();
        
        return true;
    }
    
    bool configure(const CabinPressureConfig& config) override {
        config_ = config;
        return true;
    }
    
    CabinPressureConfig getConfiguration() const override {
        return config_;
    }
    
    CabinPressureData getPressureData(CabinZone zone) const override {
        auto it = zone_pressures_.find(zone);
        if (it != zone_pressures_.end()) {
            return it->second;
        }
        return CabinPressureData{};
    }
    
    std::map<CabinZone, CabinPressureData> getAllZonePressures() const override {
        return zone_pressures_;
    }
    
    float getCabinAltitude() const override {
        return current_cabin_altitude_;
    }
    
    float getDifferentialPressure() const override {
        auto it = zone_pressures_.find(CabinZone::MID_CABIN);
        if (it != zone_pressures_.end()) {
            return it->second.differential_pressure_psi;
        }
        return 0.0f;
    }
    
    float getRateOfChange() const override {
        return current_rate_;
    }
    
    bool setMode(PressurizationMode mode) override {
        PressurizationMode old_mode = controller_status_.current_mode;
        controller_status_.current_mode = mode;
        
        // Adjust targets based on mode
        switch (mode) {
            case PressurizationMode::GROUND:
                target_cabin_altitude_ = 0.0f;
                target_rate_ = 500.0f;
                break;
            case PressurizationMode::TAKEOFF:
                target_cabin_altitude_ = 0.0f;
                target_rate_ = 300.0f;
                break;
            case PressurizationMode::CLIMB:
                target_cabin_altitude_ = std::min(8000.0f, aircraft_altitude_ * 0.25f);
                target_rate_ = 300.0f;
                break;
            case PressurizationMode::CRUISE:
                target_cabin_altitude_ = 8000.0f;
                target_rate_ = 100.0f;
                break;
            case PressurizationMode::DESCENT:
                target_cabin_altitude_ = schedule_.landing_elevation_ft;
                target_rate_ = 300.0f;
                break;
            case PressurizationMode::EMERGENCY_DESCENT:
                target_cabin_altitude_ = aircraft_altitude_;
                target_rate_ = 2000.0f;
                break;
            default:
                break;
        }
        
        // Notify callbacks
        for (const auto& cb : mode_callbacks_) {
            cb(old_mode, mode);
        }
        
        updateCabinModel();
        return true;
    }
    
    PressurizationMode getCurrentMode() const override {
        return controller_status_.current_mode;
    }
    
    bool setAutoMode(bool enable) override {
        auto_mode_ = enable;
        controller_status_.auto_mode_active = enable;
        controller_status_.manual_mode_active = !enable;
        return true;
    }
    
    bool isAutoModeActive() const override {
        return auto_mode_;
    }
    
    bool setPressurizationSchedule(const PressurizationSchedule& schedule) override {
        schedule_ = schedule;
        controller_status_.active_schedule = schedule;
        return true;
    }
    
    PressurizationSchedule getActiveSchedule() const override {
        return schedule_;
    }
    
    bool updateFlightPlan(float takeoff_elev_ft, float landing_elev_ft, float cruise_alt_ft) override {
        schedule_.takeoff_elevation_ft = takeoff_elev_ft;
        schedule_.landing_elevation_ft = landing_elev_ft;
        schedule_.cruise_altitude_ft = cruise_alt_ft;
        return true;
    }
    
    std::vector<PressureValveStatus> getValveStatus() const override {
        return valves_;
    }
    
    bool setOutflowValvePosition(PressureValveType valve, float position_percent) override {
        for (auto& v : valves_) {
            if (v.type == valve) {
                v.commanded_position = std::clamp(position_percent, 0.0f, 100.0f);
                return true;
            }
        }
        return false;
    }
    
    bool openDumpValves() override {
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::DUMP_VALVE) {
                valve.position_percent = 100.0f;
                valve.commanded_position = 100.0f;
            }
        }
        return true;
    }
    
    bool closeDumpValves() override {
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::DUMP_VALVE) {
                valve.position_percent = 0.0f;
                valve.commanded_position = 0.0f;
            }
        }
        return true;
    }
    
    bool testSafetyValve() override {
        // Simulate safety valve test
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::SAFETY_VALVE) {
                valve.cycle_count++;
            }
        }
        return true;
    }
    
    bool setTargetAltitude(float altitude_ft) override {
        target_cabin_altitude_ = std::clamp(altitude_ft, 0.0f, config_.max_cabin_altitude_ft);
        controller_status_.target_cabin_altitude_ft = target_cabin_altitude_;
        updateCabinModel();
        return true;
    }
    
    bool setTargetRate(float rate_fpm) override {
        target_rate_ = std::clamp(std::abs(rate_fpm), 0.0f, config_.max_rate_fpm);
        controller_status_.target_rate_fpm = target_rate_;
        return true;
    }
    
    float getTargetAltitude() const override {
        return target_cabin_altitude_;
    }
    
    float getTargetRate() const override {
        return target_rate_;
    }
    
    bool initiateEmergencyDescent() override {
        setMode(PressurizationMode::EMERGENCY_DESCENT);
        deployOxygenMasks();
        
        for (const auto& cb : warning_callbacks_) {
            cb(PressureWarningLevel::EMERGENCY, "Emergency descent initiated");
        }
        
        return true;
    }
    
    bool initiateDitchingMode() override {
        setMode(PressurizationMode::DITCHING);
        // Close all outflow valves
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::OUTFLOW_VALVE_FWD ||
                valve.type == PressureValveType::OUTFLOW_VALVE_AFT) {
                valve.commanded_position = 0.0f;
            }
        }
        return true;
    }
    
    bool performRapidDepressurization() override {
        // Open all outflow valves fully
        for (auto& valve : valves_) {
            if (valve.type == PressureValveType::OUTFLOW_VALVE_FWD ||
                valve.type == PressureValveType::OUTFLOW_VALVE_AFT) {
                valve.commanded_position = 100.0f;
            }
        }
        current_rate_ = -2000.0f;  // Rapid descent
        deployOxygenMasks();
        return true;
    }
    
    bool deployOxygenMasks() override {
        for (const auto& cb : warning_callbacks_) {
            cb(PressureWarningLevel::EMERGENCY, "Oxygen masks deployed");
        }
        return true;
    }
    
    PressureControllerStatus getControllerStatus() const override {
        return controller_status_;
    }
    
    bool switchController() override {
        controller_status_.active_controller = (controller_status_.active_controller == 1) ? 2 : 1;
        return true;
    }
    
    bool resetController() override {
        controller_status_.fault_flags = 0;
        controller_status_.status_message = "Normal operation";
        return true;
    }
    
    CabinPressureHealth getHealthStatus() const override {
        return health_;
    }
    
    bool isSystemHealthy() const override {
        return health_.system_operative && health_.active_faults == 0;
    }
    
    bool runBuiltInTest() override {
        testSafetyValve();
        metrics_.valve_cycles++;
        return true;
    }
    
    std::vector<std::string> getActiveWarnings() const override {
        std::vector<std::string> warnings;
        if (current_cabin_altitude_ > config_.high_altitude_warning_ft) {
            warnings.push_back("High cabin altitude");
        }
        if (std::abs(current_rate_) > config_.rapid_depress_rate_fpm) {
            warnings.push_back("Rapid pressure change");
        }
        return warnings;
    }
    
    std::vector<std::string> getActiveFaults() const override {
        return health_.fault_descriptions;
    }
    
    void acknowledgeFault(uint32_t fault_id) override {
        // Clear fault
    }
    
    PressureSystemMetrics getPerformanceMetrics() const override {
        return metrics_;
    }
    
    void resetPerformanceMetrics() override {
        metrics_ = PressureSystemMetrics{};
    }
    
    bool isAirQualityGood() const override {
        auto it = zone_pressures_.find(CabinZone::MID_CABIN);
        return it != zone_pressures_.end() && it->second.air_quality_good;
    }
    
    float getOxygenLevel() const override {
        auto it = zone_pressures_.find(CabinZone::MID_CABIN);
        return it != zone_pressures_.end() ? it->second.oxygen_percent : 20.9f;
    }
    
    float getCO2Level() const override {
        auto it = zone_pressures_.find(CabinZone::MID_CABIN);
        return it != zone_pressures_.end() ? it->second.co2_ppm : 400.0f;
    }
    
    void registerPressureCallback(PressureCallback callback) override {
        pressure_callbacks_.push_back(callback);
    }
    
    void registerWarningCallback(WarningCallback callback) override {
        warning_callbacks_.push_back(callback);
    }
    
    void registerModeChangeCallback(ModeChangeCallback callback) override {
        mode_callbacks_.push_back(callback);
    }
};

} // namespace simulation
} // namespace systems
} // namespace avionics