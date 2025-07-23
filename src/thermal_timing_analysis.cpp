#include "thermal_timing_analysis.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <sstream>

namespace autopilot {
namespace performance {

// ThermalTimingAnalyzer implementation
struct ThermalTimingAnalyzer::Impl {
    std::map<ThermalZone, ThermalCharacteristics> thermal_chars;
    ProcessorThermalModel processor_model;
    double ambient_temperature = 25.0; // Default 25°C
    double altitude_meters = 0.0; // Sea level default
    
    // Real-time monitoring data
    std::map<ThermalZone, std::vector<double>> temperature_history;
    std::vector<double> power_history;
    
    // Thermal constants
    const double BOLTZMANN_CONSTANT = 1.380649e-23;
    const double REFERENCE_TEMP = 25.0; // °C
    const double ALTITUDE_TEMP_GRADIENT = -0.0065; // °C/m
    
    // Timing degradation coefficients
    const double DELAY_TEMP_COEFFICIENT = 0.002; // 0.2% per °C
    const double SETUP_TIME_COEFFICIENT = 0.0025; // 0.25% per °C
    const double FREQ_TEMP_COEFFICIENT = -0.001; // -0.1% per °C
    const double MEMORY_TEMP_COEFFICIENT = 0.003; // 0.3% per °C
};

ThermalTimingAnalyzer::ThermalTimingAnalyzer() : impl_(std::make_unique<Impl>()) {
    // Initialize default processor model
    impl_->processor_model.static_power_base = 5.0; // 5W at 25°C
    impl_->processor_model.leakage_temp_coefficient = 0.02; // 2% per °C
    impl_->processor_model.capacitance = 1e-9; // 1nF effective
    impl_->processor_model.voltage = 1.2; // 1.2V
    impl_->processor_model.activity_factor = 0.3; // 30% average activity
    impl_->processor_model.junction_to_case = 0.5; // °C/W
    impl_->processor_model.case_to_ambient = 2.0; // °C/W
    impl_->processor_model.thermal_time_constant = 10.0; // 10 seconds
}

ThermalTimingAnalyzer::~ThermalTimingAnalyzer() = default;

void ThermalTimingAnalyzer::setThermalCharacteristics(ThermalZone zone, 
                                                     const ThermalCharacteristics& chars) {
    impl_->thermal_chars[zone] = chars;
}

void ThermalTimingAnalyzer::setProcessorModel(const ProcessorThermalModel& model) {
    impl_->processor_model = model;
}

void ThermalTimingAnalyzer::setAmbientTemperature(double temp_celsius) {
    impl_->ambient_temperature = temp_celsius;
}

void ThermalTimingAnalyzer::setAltitude(double altitude_meters) {
    impl_->altitude_meters = altitude_meters;
}

double ThermalTimingAnalyzer::calculateStaticPower(double temperature) const {
    // Leakage power increases exponentially with temperature
    double temp_diff = temperature - impl_->REFERENCE_TEMP;
    return impl_->processor_model.static_power_base * 
           std::exp(impl_->processor_model.leakage_temp_coefficient * temp_diff);
}

double ThermalTimingAnalyzer::calculateDynamicPower(double frequency, double utilization) const {
    // P = C * V² * f * α
    return impl_->processor_model.capacitance * 
           std::pow(impl_->processor_model.voltage, 2) * 
           frequency * 1e6 * // Convert MHz to Hz
           impl_->processor_model.activity_factor * 
           utilization;
}

double ThermalTimingAnalyzer::calculateTotalPower(double frequency, double utilization, 
                                                 double temperature) const {
    return calculateStaticPower(temperature) + calculateDynamicPower(frequency, utilization);
}

double ThermalTimingAnalyzer::predictSteadyStateTemperature(double power_watts) const {
    // T_junction = T_ambient + P * (R_jc + R_ca)
    double total_thermal_resistance = impl_->processor_model.junction_to_case + 
                                     impl_->processor_model.case_to_ambient;
    
    // Adjust ambient temperature for altitude
    double altitude_adjusted_ambient = impl_->ambient_temperature + 
        (impl_->ALTITUDE_TEMP_GRADIENT * impl_->altitude_meters);
    
    return altitude_adjusted_ambient + (power_watts * total_thermal_resistance);
}

std::vector<double> ThermalTimingAnalyzer::calculateTemperatureProfile(
    const std::vector<double>& power_profile,
    std::chrono::milliseconds time_step) const {
    
    std::vector<double> temperature_profile;
    temperature_profile.reserve(power_profile.size());
    
    double current_temp = impl_->ambient_temperature;
    double time_step_seconds = time_step.count() / 1000.0;
    
    for (double power : power_profile) {
        // First-order thermal model: dT/dt = (P*R - (T-T_amb))/(R*C)
        double steady_state_temp = predictSteadyStateTemperature(power);
        double temp_diff = steady_state_temp - current_temp;
        
        // Exponential approach to steady state
        double time_ratio = time_step_seconds / impl_->processor_model.thermal_time_constant;
        current_temp += temp_diff * (1.0 - std::exp(-time_ratio));
        
        temperature_profile.push_back(current_temp);
    }
    
    return temperature_profile;
}

TimingDegradation ThermalTimingAnalyzer::calculateTimingDegradation(double temperature) const {
    TimingDegradation degradation;
    
    double temp_diff = temperature - impl_->REFERENCE_TEMP;
    
    // All delays increase with temperature
    degradation.propagation_delay_increase = impl_->DELAY_TEMP_COEFFICIENT * temp_diff * 100;
    degradation.setup_time_increase = impl_->SETUP_TIME_COEFFICIENT * temp_diff * 100;
    degradation.hold_time_increase = impl_->SETUP_TIME_COEFFICIENT * temp_diff * 100;
    degradation.memory_access_slowdown = impl_->MEMORY_TEMP_COEFFICIENT * temp_diff * 100;
    
    // Clock frequency must be reduced to maintain timing margins
    degradation.clock_freq_reduction = -impl_->FREQ_TEMP_COEFFICIENT * temp_diff * 100;
    
    return degradation;
}

std::chrono::microseconds ThermalTimingAnalyzer::adjustWCETForTemperature(
    std::chrono::microseconds nominal_wcet, double temperature) const {
    
    auto degradation = calculateTimingDegradation(temperature);
    
    // Apply worst-case degradation
    double worst_degradation = std::max({
        degradation.propagation_delay_increase,
        degradation.setup_time_increase,
        degradation.memory_access_slowdown
    });
    
    double scaling_factor = 1.0 + (worst_degradation / 100.0);
    
    return std::chrono::microseconds(
        static_cast<int64_t>(nominal_wcet.count() * scaling_factor)
    );
}

ThermalTimingResult ThermalTimingAnalyzer::analyzeTaskThermalImpact(
    const std::string& task_name,
    std::chrono::microseconds nominal_wcet,
    double cpu_utilization,
    std::chrono::milliseconds period) const {
    
    ThermalTimingResult result;
    result.nominal_wcet = nominal_wcet;
    
    // Calculate average power during task execution
    double frequency = 1000.0; // Assume 1GHz nominal
    double active_power = calculateDynamicPower(frequency, cpu_utilization);
    
    // Predict temperature rise
    double initial_temp = impl_->ambient_temperature;
    double steady_state_temp = predictSteadyStateTemperature(active_power);
    result.temperature_rise = steady_state_temp - initial_temp;
    
    // Determine thermal state
    auto cpu_zone = impl_->thermal_chars.find(ThermalZone::CPU_CORE);
    if (cpu_zone != impl_->thermal_chars.end()) {
        const auto& chars = cpu_zone->second;
        
        if (steady_state_temp >= chars.shutdown_temp) {
            result.thermal_state = ThermalState::EMERGENCY;
        } else if (steady_state_temp >= chars.throttle_temp) {
            result.thermal_state = ThermalState::THROTTLING;
        } else if (steady_state_temp >= chars.warning_temp) {
            result.thermal_state = ThermalState::WARNING;
        } else if (steady_state_temp > chars.max_operating_temp * 0.8) {
            result.thermal_state = ThermalState::ELEVATED;
        } else {
            result.thermal_state = ThermalState::NORMAL;
        }
    }
    
    // Calculate thermal WCET
    result.thermal_wcet = adjustWCETForTemperature(nominal_wcet, steady_state_temp);
    
    // Calculate timing degradation percentage
    result.timing_degradation = 
        ((double)(result.thermal_wcet.count() - result.nominal_wcet.count()) / 
         result.nominal_wcet.count()) * 100.0;
    
    // Update zone temperatures
    result.zone_temperatures[ThermalZone::CPU_CORE] = steady_state_temp;
    
    // Add other zones with estimated temperatures
    for (const auto& [zone, chars] : impl_->thermal_chars) {
        if (zone != ThermalZone::CPU_CORE) {
            // Simplified: other zones see reduced heating
            double zone_power = active_power * 0.1; // 10% of CPU power
            double zone_temp = impl_->ambient_temperature + 
                             (zone_power * chars.thermal_resistance);
            result.zone_temperatures[zone] = zone_temp;
        }
    }
    
    // Check timing requirements
    result.meets_timing_requirements = result.thermal_wcet <= period;
    
    // Check for violations
    if (result.thermal_state >= ThermalState::THROTTLING) {
        result.thermal_violations.push_back("CPU thermal throttling active");
    }
    
    if (!result.meets_timing_requirements) {
        std::stringstream ss;
        ss << "Task " << task_name << " thermal WCET (" 
           << result.thermal_wcet.count() << "µs) exceeds period ("
           << period.count() << "ms)";
        result.thermal_violations.push_back(ss.str());
    }
    
    return result;
}

std::vector<ThermalTimingAnalyzer::CoreThermalState> 
ThermalTimingAnalyzer::analyzeMultiCoreThermal(
    const std::vector<double>& core_utilizations) const {
    
    std::vector<CoreThermalState> states;
    
    // Model thermal coupling between cores
    const double CORE_COUPLING_FACTOR = 0.1; // 10% thermal coupling
    
    for (size_t i = 0; i < core_utilizations.size(); ++i) {
        CoreThermalState state;
        state.core_id = i;
        state.utilization = core_utilizations[i];
        
        // Calculate core power
        double frequency = 1000.0; // 1GHz
        state.power_consumption = calculateDynamicPower(frequency, state.utilization);
        
        // Add static power
        state.temperature = impl_->ambient_temperature; // Initial guess
        state.power_consumption += calculateStaticPower(state.temperature);
        
        // Account for thermal coupling from other cores
        double coupled_power = 0.0;
        for (size_t j = 0; j < core_utilizations.size(); ++j) {
            if (i != j) {
                double other_power = calculateDynamicPower(frequency, core_utilizations[j]);
                coupled_power += other_power * CORE_COUPLING_FACTOR;
            }
        }
        
        // Calculate temperature with coupling
        double total_power = state.power_consumption + coupled_power;
        state.temperature = predictSteadyStateTemperature(total_power);
        
        // Update power with temperature-dependent static power
        state.power_consumption = calculateTotalPower(frequency, state.utilization, 
                                                     state.temperature);
        
        // Determine thermal state
        auto cpu_zone = impl_->thermal_chars.find(ThermalZone::CPU_CORE);
        if (cpu_zone != impl_->thermal_chars.end()) {
            const auto& chars = cpu_zone->second;
            
            if (state.temperature >= chars.throttle_temp) {
                state.state = ThermalState::THROTTLING;
            } else if (state.temperature >= chars.warning_temp) {
                state.state = ThermalState::WARNING;
            } else if (state.temperature > chars.max_operating_temp * 0.8) {
                state.state = ThermalState::ELEVATED;
            } else {
                state.state = ThermalState::NORMAL;
            }
        }
        
        states.push_back(state);
    }
    
    return states;
}

ThermalTimingAnalyzer::ThermalSchedulingAdvice 
ThermalTimingAnalyzer::optimizeThermalScheduling(
    const std::vector<std::string>& task_names,
    const std::vector<std::chrono::microseconds>& wcets,
    const std::vector<double>& utilizations) const {
    
    ThermalSchedulingAdvice advice;
    
    // Simple thermal-aware scheduling: spread high-utilization tasks
    size_t num_cores = 4; // Assume quad-core
    std::vector<double> core_loads(num_cores, 0.0);
    std::vector<double> core_temps(num_cores, impl_->ambient_temperature);
    
    // Sort tasks by utilization (descending)
    std::vector<size_t> task_indices(task_names.size());
    std::iota(task_indices.begin(), task_indices.end(), 0);
    std::sort(task_indices.begin(), task_indices.end(),
              [&utilizations](size_t a, size_t b) {
                  return utilizations[a] > utilizations[b];
              });
    
    // Assign tasks to cores using thermal-aware bin packing
    for (size_t idx : task_indices) {
        // Find coolest core with capacity
        size_t best_core = 0;
        double min_temp_increase = std::numeric_limits<double>::max();
        
        for (size_t core = 0; core < num_cores; ++core) {
            if (core_loads[core] + utilizations[idx] <= 1.0) {
                // Estimate temperature increase
                double new_load = core_loads[core] + utilizations[idx];
                double power = calculateDynamicPower(1000.0, new_load);
                double new_temp = predictSteadyStateTemperature(power);
                double temp_increase = new_temp - core_temps[core];
                
                if (temp_increase < min_temp_increase) {
                    min_temp_increase = temp_increase;
                    best_core = core;
                }
            }
        }
        
        // Assign task to best core
        advice.task_to_core_mapping[task_names[idx]] = best_core;
        core_loads[best_core] += utilizations[idx];
        
        // Update core temperature
        double power = calculateDynamicPower(1000.0, core_loads[best_core]);
        core_temps[best_core] = predictSteadyStateTemperature(power);
    }
    
    // Determine core frequencies based on temperature
    advice.predicted_max_temperature = 0.0;
    for (size_t core = 0; core < num_cores; ++core) {
        double temp = core_temps[core];
        advice.predicted_max_temperature = std::max(advice.predicted_max_temperature, temp);
        
        // Adjust frequency to maintain thermal limits
        double freq = 1000.0; // Start at 1GHz
        
        auto cpu_zone = impl_->thermal_chars.find(ThermalZone::CPU_CORE);
        if (cpu_zone != impl_->thermal_chars.end()) {
            const auto& chars = cpu_zone->second;
            
            if (temp > chars.warning_temp) {
                // Reduce frequency to lower temperature
                double temp_margin = temp - chars.warning_temp;
                double freq_reduction = temp_margin * 10.0; // 10MHz per °C
                freq = std::max(500.0, freq - freq_reduction); // Min 500MHz
                advice.requires_throttling = true;
            }
        }
        
        advice.recommended_frequencies[core] = freq;
    }
    
    // Calculate worst-case response time with thermal effects
    std::chrono::microseconds max_wcet{0};
    for (size_t i = 0; i < task_names.size(); ++i) {
        uint32_t core = advice.task_to_core_mapping[task_names[i]];
        double core_temp = core_temps[core];
        auto thermal_wcet = adjustWCETForTemperature(wcets[i], core_temp);
        
        // Adjust for frequency scaling
        double freq_scale = 1000.0 / advice.recommended_frequencies[core];
        thermal_wcet = std::chrono::microseconds(
            static_cast<int64_t>(thermal_wcet.count() * freq_scale)
        );
        
        max_wcet = std::max(max_wcet, thermal_wcet);
    }
    
    advice.worst_case_response_time = max_wcet;
    
    return advice;
}

ThermalTimingAnalyzer::MissionThermalProfile 
ThermalTimingAnalyzer::analyzeMissionThermalProfile(
    const std::vector<double>& hourly_workloads,
    std::chrono::hours duration) const {
    
    MissionThermalProfile profile;
    profile.mission_duration = duration;
    
    double current_temp = impl_->ambient_temperature;
    profile.peak_temperature = current_temp;
    profile.time_to_peak = std::chrono::hours(0);
    
    double temp_sum = 0.0;
    double last_temp = current_temp;
    profile.thermal_cycles = 0;
    
    // Simulate hourly temperature variations
    for (size_t hour = 0; hour < hourly_workloads.size() && hour < duration.count(); ++hour) {
        // Calculate power for this hour's workload
        double power = calculateTotalPower(1000.0, hourly_workloads[hour], current_temp);
        
        // Update temperature (with thermal time constant)
        double steady_temp = predictSteadyStateTemperature(power);
        double temp_diff = steady_temp - current_temp;
        
        // Temperature changes over the hour
        current_temp += temp_diff * (1.0 - std::exp(-3600.0 / 
                                   impl_->processor_model.thermal_time_constant));
        
        profile.hourly_temperatures.push_back(current_temp);
        temp_sum += current_temp;
        
        // Track peak
        if (current_temp > profile.peak_temperature) {
            profile.peak_temperature = current_temp;
            profile.time_to_peak = std::chrono::hours(hour);
        }
        
        // Count thermal cycles (temperature reversals)
        if (hour > 0 && 
            ((current_temp > last_temp && profile.hourly_temperatures[hour-1] < last_temp) ||
             (current_temp < last_temp && profile.hourly_temperatures[hour-1] > last_temp))) {
            profile.thermal_cycles++;
        }
        
        last_temp = current_temp;
    }
    
    // Calculate average temperature
    profile.average_temperature = temp_sum / profile.hourly_temperatures.size();
    
    // Estimate lifetime impact using Arrhenius equation
    // Every 10°C increase roughly halves lifetime
    double temp_above_nominal = profile.average_temperature - impl_->REFERENCE_TEMP;
    profile.estimated_lifetime_impact = 
        (1.0 - std::pow(0.5, temp_above_nominal / 10.0)) * 100.0;
    
    return profile;
}

double ThermalTimingAnalyzer::calculateAltitudeDerate(double altitude_meters) const {
    // Air density decreases with altitude, reducing cooling efficiency
    // Standard atmosphere model
    const double SEA_LEVEL_PRESSURE = 101325.0; // Pa
    const double TEMP_LAPSE_RATE = 0.0065; // K/m
    const double GAS_CONSTANT = 8.31432; // J/(mol·K)
    const double MOLAR_MASS = 0.0289644; // kg/mol
    const double GRAVITY = 9.80665; // m/s²
    
    double temp_ratio = 1.0 - (TEMP_LAPSE_RATE * altitude_meters / 288.15);
    double pressure_ratio = std::pow(temp_ratio, 
        (GRAVITY * MOLAR_MASS) / (GAS_CONSTANT * TEMP_LAPSE_RATE));
    
    // Cooling efficiency proportional to air density (pressure)
    return pressure_ratio;
}

double ThermalTimingAnalyzer::calculateCoolingEfficiency(double altitude_meters, 
                                                        double airspeed_knots) const {
    // Base efficiency from altitude
    double altitude_efficiency = calculateAltitudeDerate(altitude_meters);
    
    // Forced convection improvement from airspeed
    double airspeed_ms = airspeed_knots * 0.514444; // Convert to m/s
    double reynolds_number = airspeed_ms * 0.1 / 1.5e-5; // Characteristic length 0.1m
    
    // Nusselt number correlation for forced convection
    double nusselt = 0.664 * std::sqrt(reynolds_number) * std::pow(0.7, 1.0/3.0);
    double convection_factor = 1.0 + (nusselt / 10.0); // Normalized improvement
    
    return altitude_efficiency * convection_factor;
}

ThermalTimingAnalyzer::ThermalCertificationReport 
ThermalTimingAnalyzer::generateThermalCertificationReport(
    const std::vector<std::string>& critical_tasks) const {
    
    ThermalCertificationReport report;
    
    // Analyze each critical task
    for (const auto& task : critical_tasks) {
        // Assume worst-case: max utilization, nominal WCET
        auto result = analyzeTaskThermalImpact(task, 
                                              std::chrono::microseconds(10000), // 10ms
                                              0.8, // 80% utilization
                                              std::chrono::milliseconds(20)); // 20ms period
        
        report.task_thermal_analysis[task] = result;
        
        // Track worst cases
        if (result.temperature_rise > report.worst_case_temperature) {
            report.worst_case_temperature = result.temperature_rise;
        }
        
        if (result.timing_degradation > report.worst_case_timing_degradation) {
            report.worst_case_timing_degradation = result.timing_degradation;
        }
        
        // Check for violations
        for (const auto& violation : result.thermal_violations) {
            report.violations.push_back(task + ": " + violation);
        }
    }
    
    // Analyze mission profile
    std::vector<double> mission_workload(168, 0.6); // 1 week at 60% average
    report.mission_profile = analyzeMissionThermalProfile(mission_workload, 
                                                         std::chrono::hours(168));
    
    // Calculate thermal margins
    auto cpu_zone = impl_->thermal_chars.find(ThermalZone::CPU_CORE);
    if (cpu_zone != impl_->thermal_chars.end()) {
        const auto& chars = cpu_zone->second;
        
        double max_operating_temp = impl_->ambient_temperature + report.worst_case_temperature;
        report.thermal_margins["warning_margin"] = 
            (chars.warning_temp - max_operating_temp) / chars.warning_temp;
        report.thermal_margins["throttle_margin"] = 
            (chars.throttle_temp - max_operating_temp) / chars.throttle_temp;
        report.thermal_margins["shutdown_margin"] = 
            (chars.shutdown_temp - max_operating_temp) / chars.shutdown_temp;
    }
    
    // DO-178C compliance check
    report.meets_do178c_thermal_requirements = 
        report.violations.empty() &&
        report.worst_case_timing_degradation < 20.0 && // Less than 20% degradation
        report.thermal_margins["warning_margin"] > 0.1; // At least 10% margin
    
    return report;
}

void ThermalTimingAnalyzer::recordTemperature(ThermalZone zone, double temperature) {
    impl_->temperature_history[zone].push_back(temperature);
    
    // Keep last 1000 samples
    if (impl_->temperature_history[zone].size() > 1000) {
        impl_->temperature_history[zone].erase(impl_->temperature_history[zone].begin());
    }
}

void ThermalTimingAnalyzer::recordPowerConsumption(double power_watts) {
    impl_->power_history.push_back(power_watts);
    
    // Keep last 1000 samples
    if (impl_->power_history.size() > 1000) {
        impl_->power_history.erase(impl_->power_history.begin());
    }
}

std::vector<std::string> ThermalTimingAnalyzer::detectThermalAnomalies() const {
    std::vector<std::string> anomalies;
    
    // Check for rapid temperature increases
    for (const auto& [zone, history] : impl_->temperature_history) {
        if (history.size() >= 10) {
            double recent_increase = history.back() - history[history.size() - 10];
            if (recent_increase > 10.0) { // 10°C in 10 samples
                std::stringstream ss;
                ss << "Rapid temperature increase in zone " << static_cast<int>(zone)
                   << ": " << recent_increase << "°C";
                anomalies.push_back(ss.str());
            }
        }
        
        // Check against limits
        auto chars_it = impl_->thermal_chars.find(zone);
        if (chars_it != impl_->thermal_chars.end() && !history.empty()) {
            const auto& chars = chars_it->second;
            double current_temp = history.back();
            
            if (current_temp > chars.warning_temp) {
                std::stringstream ss;
                ss << "Zone " << static_cast<int>(zone) 
                   << " temperature (" << current_temp 
                   << "°C) exceeds warning threshold";
                anomalies.push_back(ss.str());
            }
        }
    }
    
    // Check for sustained high power
    if (impl_->power_history.size() >= 100) {
        double avg_power = std::accumulate(impl_->power_history.end() - 100,
                                         impl_->power_history.end(), 0.0) / 100.0;
        if (avg_power > 50.0) { // 50W sustained
            anomalies.push_back("Sustained high power consumption: " + 
                              std::to_string(avg_power) + "W");
        }
    }
    
    return anomalies;
}

std::vector<ThermalTimingAnalyzer::ThermalMitigation> 
ThermalTimingAnalyzer::recommendMitigationStrategies(
    double current_temperature, double target_temperature) const {
    
    std::vector<ThermalMitigation> strategies;
    
    double temp_reduction_needed = current_temperature - target_temperature;
    
    if (temp_reduction_needed <= 0) {
        return strategies; // No mitigation needed
    }
    
    // Frequency scaling
    if (temp_reduction_needed < 10.0) {
        ThermalMitigation freq_scaling;
        freq_scaling.strategy = ThermalMitigation::FREQUENCY_SCALING;
        freq_scaling.parameters["frequency_reduction"] = temp_reduction_needed * 20.0; // MHz
        freq_scaling.temperature_reduction = temp_reduction_needed * 0.8;
        freq_scaling.performance_impact = temp_reduction_needed * 2.0; // % performance loss
        strategies.push_back(freq_scaling);
    }
    
    // Task migration for multi-core systems
    if (temp_reduction_needed < 15.0) {
        ThermalMitigation migration;
        migration.strategy = ThermalMitigation::TASK_MIGRATION;
        migration.parameters["migrate_percentage"] = temp_reduction_needed * 5.0;
        migration.temperature_reduction = temp_reduction_needed * 0.6;
        migration.performance_impact = 5.0; // Migration overhead
        strategies.push_back(migration);
    }
    
    // Load shedding for severe cases
    if (temp_reduction_needed > 10.0) {
        ThermalMitigation load_shed;
        load_shed.strategy = ThermalMitigation::LOAD_SHEDDING;
        load_shed.parameters["shed_percentage"] = temp_reduction_needed * 2.0;
        load_shed.temperature_reduction = temp_reduction_needed * 0.9;
        load_shed.performance_impact = temp_reduction_needed * 3.0;
        strategies.push_back(load_shed);
    }
    
    // Cooling boost if available
    auto cpu_zone = impl_->thermal_chars.find(ThermalZone::CPU_CORE);
    if (cpu_zone != impl_->thermal_chars.end()) {
        if (cpu_zone->second.cooling == CoolingMethod::ACTIVE_AIR ||
            cpu_zone->second.cooling == CoolingMethod::LIQUID_COOLED) {
            ThermalMitigation cooling;
            cooling.strategy = ThermalMitigation::COOLING_BOOST;
            cooling.parameters["fan_speed_increase"] = 20.0; // %
            cooling.temperature_reduction = 5.0; // Fixed benefit
            cooling.performance_impact = 0.0; // No performance impact
            strategies.push_back(cooling);
        }
    }
    
    // Power gating for idle cores
    ThermalMitigation power_gate;
    power_gate.strategy = ThermalMitigation::POWER_GATING;
    power_gate.parameters["cores_to_gate"] = 1.0;
    power_gate.temperature_reduction = 3.0;
    power_gate.performance_impact = 25.0; // Assumes 4-core system
    strategies.push_back(power_gate);
    
    // Sort by efficiency (temp reduction / performance impact)
    std::sort(strategies.begin(), strategies.end(),
              [](const auto& a, const auto& b) {
                  double eff_a = a.performance_impact > 0 ? 
                                a.temperature_reduction / a.performance_impact : 100.0;
                  double eff_b = b.performance_impact > 0 ? 
                                b.temperature_reduction / b.performance_impact : 100.0;
                  return eff_a > eff_b;
              });
    
    return strategies;
}

double ThermalTimingAnalyzer::calculateThermalResistance(ThermalZone zone) const {
    auto it = impl_->thermal_chars.find(zone);
    if (it != impl_->thermal_chars.end()) {
        return it->second.thermal_resistance;
    }
    return 1.0; // Default 1°C/W
}

double ThermalTimingAnalyzer::modelHeatTransfer(double power, double ambient_temp, 
                                               double thermal_resistance) const {
    // Simple steady-state model: T = T_ambient + P * R
    return ambient_temp + (power * thermal_resistance);
}

double ThermalTimingAnalyzer::calculateDelayScaling(double temperature, 
                                                   double reference_temp) const {
    // Delay increases with temperature
    double temp_diff = temperature - reference_temp;
    return 1.0 + (impl_->DELAY_TEMP_COEFFICIENT * temp_diff);
}

double ThermalTimingAnalyzer::calculateFrequencyScaling(double temperature) const {
    // Frequency must be reduced at high temperatures
    double temp_diff = temperature - impl_->REFERENCE_TEMP;
    return 1.0 + (impl_->FREQ_TEMP_COEFFICIENT * temp_diff);
}

double ThermalTimingAnalyzer::estimateLeakagePower(double temperature) const {
    return calculateStaticPower(temperature);
}

double ThermalTimingAnalyzer::estimateSwitchingPower(double frequency, double activity) const {
    return calculateDynamicPower(frequency, activity);
}

// AvionicsThermalAnalyzer implementation
struct AvionicsThermalAnalyzer::Impl {
    std::vector<EnvironmentalConditions> flight_profile;
    
    // Environmental constants
    const double STEFAN_BOLTZMANN = 5.67e-8; // W/(m²·K⁴)
    const double CONVECTION_COEFFICIENT = 10.0; // W/(m²·K)
};

AvionicsThermalAnalyzer::AvionicsThermalAnalyzer() : impl_(std::make_unique<Impl>()) {}
AvionicsThermalAnalyzer::~AvionicsThermalAnalyzer() = default;

void AvionicsThermalAnalyzer::setFlightProfile(
    const std::vector<EnvironmentalConditions>& profile) {
    impl_->flight_profile = profile;
}

double AvionicsThermalAnalyzer::calculateAmbientTemperature(
    const EnvironmentalConditions& conditions) const {
    
    // Start with outside air temperature
    double ambient = conditions.outside_air_temp;
    
    // Adjust for cabin temperature in pressurized areas
    if (conditions.phase != FlightPhase::GROUND && conditions.phase != FlightPhase::TAXI) {
        // Blend between outside and cabin based on altitude
        double cabin_factor = std::min(1.0, conditions.altitude_ft / 10000.0);
        ambient = ambient * (1.0 - cabin_factor) + conditions.cabin_temp * cabin_factor;
    }
    
    // Add solar heating effect
    double solar_factor = conditions.solar_radiation / 1000.0; // Normalize
    ambient += solar_factor * 5.0; // Up to 5°C from solar
    
    return ambient;
}

double AvionicsThermalAnalyzer::predictBoxTemperature(
    const AvionicsBoxThermal& box,
    const EnvironmentalConditions& conditions) const {
    
    double ambient = calculateAmbientTemperature(conditions);
    
    // Natural convection
    double natural_heat_transfer = impl_->CONVECTION_COEFFICIENT * box.surface_area;
    
    // Forced convection if applicable
    if (box.has_forced_cooling) {
        // CFM to m³/s
        double flow_rate_m3s = box.cooling_flow_rate * 0.000471947;
        
        // Enhanced heat transfer with forced air
        double forced_coefficient = 50.0 * std::sqrt(flow_rate_m3s);
        natural_heat_transfer += forced_coefficient * box.surface_area;
    }
    
    // Radiation heat transfer (small but included for completeness)
    double radiation_transfer = impl_->STEFAN_BOLTZMANN * box.surface_area * 0.8; // Emissivity
    
    // Total thermal resistance
    double total_resistance = 1.0 / (natural_heat_transfer + radiation_transfer);
    
    // Steady-state temperature
    return ambient + (box.power_dissipation * total_resistance);
}

AvionicsThermalAnalyzer::IMAThermalAnalysis 
AvionicsThermalAnalyzer::analyzeIMATemperatures(
    const std::vector<AvionicsBoxThermal>& modules,
    const EnvironmentalConditions& conditions) const {
    
    IMAThermalAnalysis analysis;
    
    // Calculate individual module temperatures
    double total_power = 0.0;
    double max_temp = 0.0;
    
    for (const auto& module : modules) {
        double temp = predictBoxTemperature(module, conditions);
        analysis.module_temperatures[module.box_name] = temp;
        total_power += module.power_dissipation;
        max_temp = std::max(max_temp, temp);
        
        // Check temperature limits
        if (temp > 70.0) { // Typical avionics limit
            analysis.thermal_warnings.push_back(module.box_name + 
                " temperature exceeds 70°C limit");
        }
    }
    
    // Chassis temperature (affected by all modules)
    double ambient = calculateAmbientTemperature(conditions);
    analysis.chassis_temperature = ambient + (total_power * 0.1); // Simplified
    
    // Junction temperature (semiconductor limit)
    analysis.max_junction_temp = max_temp + 20.0; // Typical junction-to-case
    
    // Check cooling adequacy
    analysis.cooling_adequate = analysis.max_junction_temp < 125.0 && // Junction limit
                               analysis.thermal_warnings.empty();
    
    return analysis;
}

double AvionicsThermalAnalyzer::calculateMTBFReduction(double operating_temp, 
                                                       double rated_temp) const {
    // Arrhenius model: MTBF halves every 10°C above rated
    double temp_excess = std::max(0.0, operating_temp - rated_temp);
    return std::pow(0.5, temp_excess / 10.0);
}

double AvionicsThermalAnalyzer::estimateComponentLifetime(double average_temp, 
                                                         double temp_cycles) const {
    // Base lifetime at 25°C
    const double BASE_LIFETIME_HOURS = 100000.0; // 11.4 years
    
    // Temperature acceleration factor
    double temp_factor = calculateMTBFReduction(average_temp, 25.0);
    
    // Thermal cycling factor (Coffin-Manson model)
    double cycle_factor = std::pow(temp_cycles / 1000.0, -0.33);
    
    return BASE_LIFETIME_HOURS * temp_factor * cycle_factor;
}

// CacheThermalAnalyzer implementation
struct CacheThermalAnalyzer::Impl {
    // Temperature coefficients for cache effects
    const double ACCESS_TIME_TEMP_COEFF = 0.003; // 0.3% per °C
    const double LEAKAGE_TEMP_COEFF = 0.04; // 4% per °C
    const double BER_TEMP_COEFF = 0.1; // Order of magnitude per 20°C
    const double REFRESH_TEMP_COEFF = 0.02; // 2% per °C
};

CacheThermalAnalyzer::CacheThermalAnalyzer() : impl_(std::make_unique<Impl>()) {}
CacheThermalAnalyzer::~CacheThermalAnalyzer() = default;

CacheThermalAnalyzer::CacheThermalEffects 
CacheThermalAnalyzer::analyzeCacheEffects(double temperature) const {
    CacheThermalEffects effects;
    
    const double REFERENCE_TEMP = 25.0;
    double temp_diff = temperature - REFERENCE_TEMP;
    
    // Access time increases with temperature
    effects.access_time_increase = impl_->ACCESS_TIME_TEMP_COEFF * temp_diff * 100.0;
    
    // Leakage power increases exponentially
    effects.leakage_power_increase = 
        (std::exp(impl_->LEAKAGE_TEMP_COEFF * temp_diff) - 1.0) * 100.0;
    
    // Bit error rate increases
    effects.bit_error_rate_increase = temp_diff / 20.0; // Orders of magnitude
    
    // Refresh rate must increase for dynamic structures
    effects.refresh_rate_increase = impl_->REFRESH_TEMP_COEFF * temp_diff * 100.0;
    
    return effects;
}

std::chrono::microseconds CacheThermalAnalyzer::adjustCacheWCET(
    std::chrono::microseconds nominal_wcet,
    double cache_hit_rate,
    double temperature) const {
    
    auto effects = analyzeCacheEffects(temperature);
    
    // Calculate cache contribution to WCET
    // Assume cache saves 90% of memory access time
    double cache_contribution = cache_hit_rate * 0.9;
    
    // Thermal impact on cache timing
    double cache_slowdown = effects.access_time_increase / 100.0;
    
    // Adjust WCET
    double thermal_factor = 1.0 + (cache_contribution * cache_slowdown);
    
    return std::chrono::microseconds(
        static_cast<int64_t>(nominal_wcet.count() * thermal_factor)
    );
}

CacheThermalAnalyzer::ThermalCachePolicy 
CacheThermalAnalyzer::recommendCachePolicy(double temperature, 
                                          double performance_requirement) const {
    ThermalCachePolicy policy;
    
    // Default: all features enabled
    policy.enable_way_shutdown = false;
    policy.active_ways = 8; // Assume 8-way cache
    policy.enable_dvfs = false;
    policy.target_frequency = 1000.0; // 1GHz
    policy.enable_refresh_adjustment = false;
    
    // Temperature-based adjustments
    if (temperature > 85.0) {
        // High temperature - aggressive power reduction
        policy.enable_way_shutdown = true;
        policy.active_ways = 4; // Reduce to 4 ways
        policy.enable_dvfs = true;
        policy.target_frequency = 800.0; // Reduce to 800MHz
        policy.enable_refresh_adjustment = true;
    } else if (temperature > 70.0) {
        // Moderate temperature - balanced approach
        policy.enable_dvfs = true;
        policy.target_frequency = 900.0; // Slight reduction
        
        // Only reduce cache if performance allows
        if (performance_requirement < 0.8) {
            policy.enable_way_shutdown = true;
            policy.active_ways = 6;
        }
    }
    
    return policy;
}

} // namespace performance
} // namespace autopilot