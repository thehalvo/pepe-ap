#ifndef THERMAL_TIMING_ANALYSIS_H
#define THERMAL_TIMING_ANALYSIS_H

#include <cstdint>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <functional>
#include <array>

namespace autopilot {
namespace performance {

enum class ThermalZone {
    CPU_CORE,
    GPU,
    MEMORY_CONTROLLER,
    POWER_SUPPLY,
    SENSOR_INTERFACE,
    NETWORK_INTERFACE,
    STORAGE_CONTROLLER,
    AMBIENT
};

enum class CoolingMethod {
    PASSIVE,          // Heat sinks only
    ACTIVE_AIR,       // Fans
    LIQUID_COOLED,    // Liquid cooling
    PHASE_CHANGE,     // Phase change materials
    HYBRID            // Combination
};

enum class ThermalState {
    NORMAL,           // Operating within normal range
    ELEVATED,         // Slightly above normal
    WARNING,          // Approaching limits
    THROTTLING,       // Performance reduced
    CRITICAL,         // Shutdown imminent
    EMERGENCY         // Emergency shutdown
};

struct ThermalCharacteristics {
    double thermal_resistance;      // °C/W
    double thermal_capacitance;     // J/°C
    double max_operating_temp;      // °C
    double warning_temp;            // °C
    double throttle_temp;           // °C
    double shutdown_temp;           // °C
    double ambient_temp;            // °C
    CoolingMethod cooling;
};

struct ProcessorThermalModel {
    // Static power (leakage)
    double static_power_base;       // Watts at reference temp
    double leakage_temp_coefficient; // Exponential factor
    
    // Dynamic power
    double capacitance;             // Effective switching capacitance
    double voltage;                 // Operating voltage
    double activity_factor;         // Average switching activity
    
    // Thermal parameters
    double junction_to_case;        // °C/W
    double case_to_ambient;         // °C/W
    double thermal_time_constant;   // Seconds
};

struct TimingDegradation {
    double clock_freq_reduction;    // Percentage
    double propagation_delay_increase; // Percentage
    double setup_time_increase;     // Percentage
    double hold_time_increase;      // Percentage
    double memory_access_slowdown;  // Percentage
};

struct ThermalTimingResult {
    std::chrono::microseconds nominal_wcet;
    std::chrono::microseconds thermal_wcet;
    double temperature_rise;        // °C
    double timing_degradation;      // Percentage
    ThermalState thermal_state;
    bool meets_timing_requirements;
    std::map<ThermalZone, double> zone_temperatures;
    std::vector<std::string> thermal_violations;
};

class ThermalTimingAnalyzer {
public:
    ThermalTimingAnalyzer();
    ~ThermalTimingAnalyzer();

    // Configuration
    void setThermalCharacteristics(ThermalZone zone, const ThermalCharacteristics& chars);
    void setProcessorModel(const ProcessorThermalModel& model);
    void setAmbientTemperature(double temp_celsius);
    void setAltitude(double altitude_meters); // Affects cooling efficiency
    
    // Power modeling
    double calculateStaticPower(double temperature) const;
    double calculateDynamicPower(double frequency, double utilization) const;
    double calculateTotalPower(double frequency, double utilization, double temperature) const;
    
    // Temperature analysis
    double predictSteadyStateTemperature(double power_watts) const;
    std::vector<double> calculateTemperatureProfile(
        const std::vector<double>& power_profile,
        std::chrono::milliseconds time_step) const;
    
    // Timing impact analysis
    TimingDegradation calculateTimingDegradation(double temperature) const;
    std::chrono::microseconds adjustWCETForTemperature(
        std::chrono::microseconds nominal_wcet,
        double temperature) const;
    
    // System-level thermal analysis
    ThermalTimingResult analyzeTaskThermalImpact(
        const std::string& task_name,
        std::chrono::microseconds nominal_wcet,
        double cpu_utilization,
        std::chrono::milliseconds period) const;
    
    // Multi-core thermal analysis
    struct CoreThermalState {
        uint32_t core_id;
        double temperature;
        double power_consumption;
        double utilization;
        ThermalState state;
    };
    
    std::vector<CoreThermalState> analyzeMultiCoreThermal(
        const std::vector<double>& core_utilizations) const;
    
    // Thermal-aware scheduling
    struct ThermalSchedulingAdvice {
        std::map<uint32_t, double> recommended_frequencies; // Core -> frequency
        std::map<std::string, uint32_t> task_to_core_mapping;
        double predicted_max_temperature;
        bool requires_throttling;
        std::chrono::microseconds worst_case_response_time;
    };
    
    ThermalSchedulingAdvice optimizeThermalScheduling(
        const std::vector<std::string>& task_names,
        const std::vector<std::chrono::microseconds>& wcets,
        const std::vector<double>& utilizations) const;
    
    // Long-duration mission analysis
    struct MissionThermalProfile {
        std::chrono::hours mission_duration;
        std::vector<double> hourly_temperatures;
        double peak_temperature;
        std::chrono::hours time_to_peak;
        double average_temperature;
        uint32_t thermal_cycles;
        double estimated_lifetime_impact; // Percentage reduction
    };
    
    MissionThermalProfile analyzeMissionThermalProfile(
        const std::vector<double>& hourly_workloads,
        std::chrono::hours duration) const;
    
    // Environmental effects
    double calculateAltitudeDerate(double altitude_meters) const;
    double calculateCoolingEfficiency(double altitude_meters, double airspeed_knots) const;
    
    // DO-178C thermal compliance
    struct ThermalCertificationReport {
        std::map<std::string, ThermalTimingResult> task_thermal_analysis;
        MissionThermalProfile mission_profile;
        std::vector<std::string> violations;
        std::map<std::string, double> thermal_margins;
        bool meets_do178c_thermal_requirements;
        double worst_case_temperature;
        double worst_case_timing_degradation;
    };
    
    ThermalCertificationReport generateThermalCertificationReport(
        const std::vector<std::string>& critical_tasks) const;
    
    // Real-time thermal monitoring
    void recordTemperature(ThermalZone zone, double temperature);
    void recordPowerConsumption(double power_watts);
    std::vector<std::string> detectThermalAnomalies() const;
    
    // Thermal mitigation strategies
    struct ThermalMitigation {
        enum Strategy {
            FREQUENCY_SCALING,
            TASK_MIGRATION,
            LOAD_SHEDDING,
            COOLING_BOOST,
            POWER_GATING
        };
        
        Strategy strategy;
        std::map<std::string, double> parameters;
        double temperature_reduction;
        double performance_impact;
    };
    
    std::vector<ThermalMitigation> recommendMitigationStrategies(
        double current_temperature,
        double target_temperature) const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    
    // Thermal modeling helpers
    double calculateThermalResistance(ThermalZone zone) const;
    double modelHeatTransfer(double power, double ambient_temp, 
                            double thermal_resistance) const;
    
    // Timing model helpers
    double calculateDelayScaling(double temperature, double reference_temp) const;
    double calculateFrequencyScaling(double temperature) const;
    
    // Power state modeling
    double estimateLeakagePower(double temperature) const;
    double estimateSwitchingPower(double frequency, double activity) const;
};

// Specialized analyzer for avionics thermal environments
class AvionicsThermalAnalyzer {
public:
    AvionicsThermalAnalyzer();
    ~AvionicsThermalAnalyzer();
    
    enum class FlightPhase {
        GROUND,
        TAXI,
        TAKEOFF,
        CLIMB,
        CRUISE,
        DESCENT,
        APPROACH,
        LANDING
    };
    
    struct EnvironmentalConditions {
        double altitude_ft;
        double outside_air_temp;    // °C
        double cabin_temp;          // °C
        double airspeed_knots;
        FlightPhase phase;
        double solar_radiation;     // W/m²
    };
    
    struct AvionicsBoxThermal {
        std::string box_name;
        double power_dissipation;   // Watts
        double surface_area;        // m²
        double thermal_mass;        // J/°C
        bool has_forced_cooling;
        double cooling_flow_rate;   // CFM
    };
    
    // Environmental modeling
    void setFlightProfile(const std::vector<EnvironmentalConditions>& profile);
    double calculateAmbientTemperature(const EnvironmentalConditions& conditions) const;
    
    // Box-level thermal analysis
    double predictBoxTemperature(const AvionicsBoxThermal& box,
                                const EnvironmentalConditions& conditions) const;
    
    // Integrated Modular Avionics (IMA) thermal analysis
    struct IMAThermalAnalysis {
        std::map<std::string, double> module_temperatures;
        double chassis_temperature;
        double max_junction_temp;
        std::vector<std::string> thermal_warnings;
        bool cooling_adequate;
    };
    
    IMAThermalAnalysis analyzeIMATemperatures(
        const std::vector<AvionicsBoxThermal>& modules,
        const EnvironmentalConditions& conditions) const;
    
    // Reliability impact
    double calculateMTBFReduction(double operating_temp, double rated_temp) const;
    double estimateComponentLifetime(double average_temp, double temp_cycles) const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Cache-specific thermal effects analyzer
class CacheThermalAnalyzer {
public:
    CacheThermalAnalyzer();
    ~CacheThermalAnalyzer();
    
    struct CacheThermalEffects {
        double access_time_increase;    // Percentage
        double leakage_power_increase;  // Percentage
        double bit_error_rate_increase; // Orders of magnitude
        double refresh_rate_increase;   // For dynamic structures
    };
    
    // Temperature-dependent cache timing
    CacheThermalEffects analyzeCacheEffects(double temperature) const;
    
    // WCET adjustment for cache thermal effects
    std::chrono::microseconds adjustCacheWCET(
        std::chrono::microseconds nominal_wcet,
        double cache_hit_rate,
        double temperature) const;
    
    // Thermal-aware cache policies
    struct ThermalCachePolicy {
        bool enable_way_shutdown;       // Disable cache ways to reduce power
        uint32_t active_ways;           // Number of active cache ways
        bool enable_dvfs;               // Dynamic voltage/frequency scaling
        double target_frequency;        // MHz
        bool enable_refresh_adjustment; // For eDRAM/STT-RAM caches
    };
    
    ThermalCachePolicy recommendCachePolicy(double temperature, 
                                           double performance_requirement) const;
    
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace performance
} // namespace autopilot

#endif // THERMAL_TIMING_ANALYSIS_H