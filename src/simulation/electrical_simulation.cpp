#include "electrical_bus_interface.h"
#include <random>
#include <cmath>
#include <algorithm>

namespace avionics {
namespace systems {
namespace simulation {

class ElectricalBusSimulation : public ElectricalBusInterface {
private:
    ElectricalSystemConfig config_;
    std::map<BusType, BusStatus> bus_status_;
    std::map<PowerSourceType, PowerSourceStatus> source_status_;
    std::vector<ContactorStatus> contactors_;
    std::vector<ElectricalLoad> loads_;
    ElectricalHealthStatus health_;
    ElectricalPerformanceMetrics metrics_;
    
    bool initialized_ = false;
    
    std::vector<BusStatusCallback> bus_callbacks_;
    std::vector<SourceStatusCallback> source_callbacks_;
    std::vector<FaultCallback> fault_callbacks_;
    std::vector<LoadShedCallback> loadshed_callbacks_;
    
    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> noise_{0.0f, 0.5f};
    
    void initializeBuses() {
        // Initialize all bus types
        std::vector<BusType> buses = {
            BusType::AC_BUS_1, BusType::AC_BUS_2, BusType::AC_ESS_BUS,
            BusType::DC_BUS_1, BusType::DC_BUS_2, BusType::DC_ESS_BUS
        };
        
        for (auto bus : buses) {
            BusStatus status;
            status.bus_type = bus;
            status.is_powered = false;
            status.is_available = true;
            status.active_source = PowerSourceType::EXTERNAL_POWER;
            status.priority = (bus == BusType::AC_ESS_BUS || bus == BusType::DC_ESS_BUS) 
                             ? BusPriority::ESSENTIAL : BusPriority::NORMAL;
            status.load_percent = 0.0f;
            status.overload_warning = false;
            status.undervoltage_warning = false;
            status.overvoltage_warning = false;
            status.ground_fault_detected = false;
            status.fault_flags = 0;
            bus_status_[bus] = status;
        }
    }
    
    void initializeSources() {
        // Initialize power sources
        std::vector<std::pair<PowerSourceType, float>> sources = {
            {PowerSourceType::ENGINE_GENERATOR_1, 90.0f},
            {PowerSourceType::ENGINE_GENERATOR_2, 90.0f},
            {PowerSourceType::APU_GENERATOR, 90.0f},
            {PowerSourceType::EXTERNAL_POWER, 90.0f},
            {PowerSourceType::BATTERY_1, 28.0f},
            {PowerSourceType::BATTERY_2, 28.0f}
        };
        
        for (const auto& [type, capacity] : sources) {
            PowerSourceStatus status;
            status.type = type;
            status.is_available = true;
            status.is_connected = false;
            status.is_synchronized = false;
            status.capacity_kva = capacity;
            status.current_load_kva = 0.0f;
            status.temperature_celsius = 25.0f;
            status.operating_hours = 1000;
            status.fault_flags = 0;
            status.status_message = "Normal";
            source_status_[type] = status;
        }
    }
    
    void updateBusParameters(BusType bus) {
        auto& status = bus_status_[bus];
        auto now = std::chrono::steady_clock::now();
        
        ElectricalParameters& params = status.parameters;
        
        if (status.is_powered) {
            // AC buses
            if (bus <= BusType::AC_EMER_BUS) {
                params.voltage_rms_v = config_.ac_nominal_voltage_v + noise_(rng_);
                params.current_rms_a = status.load_percent * 100.0f + noise_(rng_) * 5.0f;
                params.frequency_hz = config_.ac_nominal_frequency_hz + noise_(rng_) * 0.1f;
                params.power_factor = 0.85f + noise_(rng_) * 0.05f;
                params.real_power_kw = params.voltage_rms_v * params.current_rms_a * 
                                      params.power_factor / 1000.0f;
                params.apparent_power_kva = params.voltage_rms_v * params.current_rms_a / 1000.0f;
                params.reactive_power_kvar = std::sqrt(params.apparent_power_kva * params.apparent_power_kva - 
                                                      params.real_power_kw * params.real_power_kw);
                
                // 3-phase parameters
                for (int i = 0; i < 3; i++) {
                    params.phase_voltages_v[i] = params.voltage_rms_v + noise_(rng_) * 2.0f;
                    params.phase_currents_a[i] = params.current_rms_a / 3.0f + noise_(rng_);
                }
                
                params.voltage_imbalance_percent = std::abs(noise_(rng_)) * 0.5f;
                params.total_harmonic_distortion_percent = 2.0f + std::abs(noise_(rng_)) * 0.5f;
            }
            // DC buses
            else {
                params.dc_voltage_v = config_.dc_nominal_voltage_v + noise_(rng_) * 0.5f;
                params.dc_current_a = status.load_percent * 200.0f + noise_(rng_) * 10.0f;
                params.dc_power_kw = params.dc_voltage_v * params.dc_current_a / 1000.0f;
                params.ripple_voltage_v = 0.1f + std::abs(noise_(rng_)) * 0.05f;
            }
            
            // Check limits
            params.voltage_in_limits = true;
            params.frequency_in_limits = true;
            params.current_in_limits = status.load_percent < 100.0f;
            params.power_quality_good = true;
        } else {
            // Bus not powered
            params = ElectricalParameters{};
        }
        
        params.timestamp = now;
        status.parameters = params;
        
        // Notify callbacks
        for (const auto& cb : bus_callbacks_) {
            cb(status);
        }
    }
    
public:
    bool initialize(const ElectricalSystemConfig& config) override {
        config_ = config;
        
        initializeBuses();
        initializeSources();
        
        // Initialize contactors
        contactors_.clear();
        std::vector<std::string> contactor_names = {
            "GEN1_LINE", "GEN2_LINE", "APU_LINE", "EXT_PWR",
            "BUS_TIE_1", "BUS_TIE_2", "ESS_FEED", "EMER_FEED"
        };
        
        for (size_t i = 0; i < contactor_names.size(); i++) {
            ContactorStatus contactor;
            contactor.contactor_id = i + 1;
            contactor.name = contactor_names[i];
            contactor.is_closed = false;
            contactor.is_commanded_closed = false;
            contactor.position_feedback_valid = true;
            contactor.contact_resistance_mohm = 0.1f;
            contactor.temperature_celsius = 25.0f;
            contactor.operation_count = 1000 + i * 100;
            contactor.arc_fault_detected = false;
            contactor.welded_contacts = false;
            contactors_.push_back(contactor);
        }
        
        // Initialize loads
        loads_.clear();
        std::vector<std::tuple<std::string, BusType, float, BusPriority>> load_list = {
            {"Flight Controls", BusType::AC_ESS_BUS, 5.0f, BusPriority::ESSENTIAL},
            {"Avionics", BusType::DC_ESS_BUS, 3.0f, BusPriority::ESSENTIAL},
            {"Hydraulic Pumps", BusType::AC_BUS_1, 20.0f, BusPriority::NORMAL},
            {"Fuel Pumps", BusType::AC_BUS_2, 10.0f, BusPriority::NORMAL},
            {"Galley", BusType::AC_BUS_1, 15.0f, BusPriority::GALLEY},
            {"Cabin Lighting", BusType::AC_BUS_2, 5.0f, BusPriority::NON_ESSENTIAL}
        };
        
        uint32_t load_id = 1;
        for (const auto& [name, bus, power, priority] : load_list) {
            ElectricalLoad load;
            load.load_id = load_id++;
            load.name = name;
            load.connected_bus = bus;
            load.rated_power_kw = power;
            load.current_power_kw = power * 0.8f;
            load.power_factor = 0.85f;
            load.priority = priority;
            load.is_shed_enabled = (priority >= BusPriority::NON_ESSENTIAL);
            load.is_active = true;
            load.is_faulted = false;
            loads_.push_back(load);
        }
        
        initialized_ = true;
        
        // Power up external power by default
        source_status_[PowerSourceType::EXTERNAL_POWER].is_connected = true;
        transferBusToSource(BusType::AC_BUS_1, PowerSourceType::EXTERNAL_POWER);
        
        return true;
    }
    
    bool configure(const ElectricalSystemConfig& config) override {
        config_ = config;
        return true;
    }
    
    ElectricalSystemConfig getConfiguration() const override {
        return config_;
    }
    
    BusStatus getBusStatus(BusType bus) const override {
        auto it = bus_status_.find(bus);
        if (it != bus_status_.end()) {
            return it->second;
        }
        return BusStatus{};
    }
    
    std::map<BusType, BusStatus> getAllBusStatus() const override {
        return bus_status_;
    }
    
    bool isBusPowered(BusType bus) const override {
        auto it = bus_status_.find(bus);
        return it != bus_status_.end() && it->second.is_powered;
    }
    
    ElectricalParameters getBusParameters(BusType bus) const override {
        auto it = bus_status_.find(bus);
        if (it != bus_status_.end()) {
            return it->second.parameters;
        }
        return ElectricalParameters{};
    }
    
    PowerSourceStatus getSourceStatus(PowerSourceType source) const override {
        auto it = source_status_.find(source);
        if (it != source_status_.end()) {
            return it->second;
        }
        return PowerSourceStatus{};
    }
    
    std::map<PowerSourceType, PowerSourceStatus> getAllSourceStatus() const override {
        return source_status_;
    }
    
    bool isSourceAvailable(PowerSourceType source) const override {
        auto it = source_status_.find(source);
        return it != source_status_.end() && it->second.is_available;
    }
    
    std::vector<ContactorStatus> getContactorStatus() const override {
        return contactors_;
    }
    
    bool closeContactor(uint32_t contactor_id) override {
        if (contactor_id > 0 && contactor_id <= contactors_.size()) {
            contactors_[contactor_id - 1].is_closed = true;
            contactors_[contactor_id - 1].is_commanded_closed = true;
            return true;
        }
        return false;
    }
    
    bool openContactor(uint32_t contactor_id) override {
        if (contactor_id > 0 && contactor_id <= contactors_.size()) {
            contactors_[contactor_id - 1].is_closed = false;
            contactors_[contactor_id - 1].is_commanded_closed = false;
            return true;
        }
        return false;
    }
    
    bool isContactorClosed(uint32_t contactor_id) const override {
        if (contactor_id > 0 && contactor_id <= contactors_.size()) {
            return contactors_[contactor_id - 1].is_closed;
        }
        return false;
    }
    
    bool transferBusToSource(BusType bus, PowerSourceType source) override {
        if (bus_status_.count(bus) && source_status_.count(source)) {
            auto& bus_stat = bus_status_[bus];
            auto& source_stat = source_status_[source];
            
            if (source_stat.is_available) {
                bus_stat.active_source = source;
                bus_stat.is_powered = true;
                source_stat.is_connected = true;
                
                // Calculate load
                float total_load = 0.0f;
                for (const auto& load : loads_) {
                    if (load.connected_bus == bus && load.is_active) {
                        total_load += load.current_power_kw;
                    }
                }
                
                bus_stat.load_percent = (total_load / source_stat.capacity_kva) * 100.0f;
                source_stat.current_load_kva = total_load;
                
                updateBusParameters(bus);
                return true;
            }
        }
        return false;
    }
    
    bool performAutoTransfer(BusType bus) override {
        // Find available source and transfer
        std::vector<PowerSourceType> priority_sources = {
            PowerSourceType::ENGINE_GENERATOR_1,
            PowerSourceType::ENGINE_GENERATOR_2,
            PowerSourceType::APU_GENERATOR,
            PowerSourceType::EXTERNAL_POWER,
            PowerSourceType::BATTERY_1
        };
        
        for (auto source : priority_sources) {
            if (isSourceAvailable(source)) {
                return transferBusToSource(bus, source);
            }
        }
        return false;
    }
    
    bool connectBusTie(BusType bus1, BusType bus2) override {
        // Simulate bus tie connection
        closeContactor(5); // BUS_TIE_1
        return true;
    }
    
    bool disconnectBusTie(BusType bus1, BusType bus2) override {
        openContactor(5); // BUS_TIE_1
        return true;
    }
    
    std::vector<ElectricalLoad> getConnectedLoads(BusType bus) const override {
        std::vector<ElectricalLoad> bus_loads;
        for (const auto& load : loads_) {
            if (load.connected_bus == bus) {
                bus_loads.push_back(load);
            }
        }
        return bus_loads;
    }
    
    bool shedLoad(uint32_t load_id) override {
        for (auto& load : loads_) {
            if (load.load_id == load_id && load.is_shed_enabled) {
                load.is_active = false;
                return true;
            }
        }
        return false;
    }
    
    bool restoreLoad(uint32_t load_id) override {
        for (auto& load : loads_) {
            if (load.load_id == load_id) {
                load.is_active = true;
                return true;
            }
        }
        return false;
    }
    
    bool performAutoLoadShedding(float target_reduction_kw) override {
        std::vector<uint32_t> shed_loads;
        float total_shed = 0.0f;
        
        // Sort loads by priority (lowest priority first)
        std::sort(loads_.begin(), loads_.end(), 
                  [](const ElectricalLoad& a, const ElectricalLoad& b) {
                      return a.priority > b.priority;
                  });
        
        for (auto& load : loads_) {
            if (load.is_shed_enabled && load.is_active) {
                load.is_active = false;
                shed_loads.push_back(load.load_id);
                total_shed += load.current_power_kw;
                
                if (total_shed >= target_reduction_kw) {
                    break;
                }
            }
        }
        
        // Notify callbacks
        for (const auto& cb : loadshed_callbacks_) {
            cb(shed_loads);
        }
        
        return total_shed > 0;
    }
    
    bool resetProtection(BusType bus) override {
        if (bus_status_.count(bus)) {
            bus_status_[bus].fault_flags = 0;
            return true;
        }
        return false;
    }
    
    bool testGroundFault(BusType bus) override {
        // Simulate ground fault test
        return true;
    }
    
    bool isolateFault(BusType bus) override {
        if (bus_status_.count(bus)) {
            bus_status_[bus].is_powered = false;
            bus_status_[bus].is_available = false;
            return true;
        }
        return false;
    }
    
    bool activateEmergencyConfiguration() override {
        // Power essential buses from batteries
        transferBusToSource(BusType::DC_ESS_BUS, PowerSourceType::BATTERY_1);
        transferBusToSource(BusType::DC_EMER_BUS, PowerSourceType::EMERGENCY_BATTERY);
        
        // Shed non-essential loads
        performAutoLoadShedding(50.0f);
        
        health_.emergency_configuration = true;
        return true;
    }
    
    bool performEmergencyPowerTransfer() override {
        return activateEmergencyConfiguration();
    }
    
    bool connectRAT() override {
        source_status_[PowerSourceType::RAM_AIR_TURBINE].is_available = true;
        source_status_[PowerSourceType::RAM_AIR_TURBINE].is_connected = true;
        return transferBusToSource(BusType::AC_ESS_BUS, PowerSourceType::RAM_AIR_TURBINE);
    }
    
    bool activateBatteryOnly() override {
        // Disconnect all generators
        for (auto& [type, status] : source_status_) {
            if (type != PowerSourceType::BATTERY_1 && 
                type != PowerSourceType::BATTERY_2 &&
                type != PowerSourceType::EMERGENCY_BATTERY) {
                status.is_connected = false;
            }
        }
        
        // Power essential buses from batteries
        transferBusToSource(BusType::DC_ESS_BUS, PowerSourceType::BATTERY_1);
        transferBusToSource(BusType::DC_EMER_BUS, PowerSourceType::BATTERY_2);
        
        return true;
    }
    
    ElectricalHealthStatus getHealthStatus() const override {
        ElectricalHealthStatus status = health_;
        
        // Count powered buses
        status.powered_bus_count = 0;
        for (const auto& [bus, stat] : bus_status_) {
            if (stat.is_powered) status.powered_bus_count++;
        }
        
        // Count available sources
        status.available_sources = 0;
        for (const auto& [src, stat] : source_status_) {
            if (stat.is_available) status.available_sources++;
        }
        
        // Calculate total load
        status.total_load_kw = 0.0f;
        status.total_capacity_kw = 0.0f;
        for (const auto& [src, stat] : source_status_) {
            if (stat.is_connected) {
                status.total_load_kw += stat.current_load_kva;
                status.total_capacity_kw += stat.capacity_kva;
            }
        }
        
        status.load_margin_percent = ((status.total_capacity_kw - status.total_load_kw) / 
                                     status.total_capacity_kw) * 100.0f;
        
        status.all_essential_buses_powered = isBusPowered(BusType::AC_ESS_BUS) && 
                                           isBusPowered(BusType::DC_ESS_BUS);
        
        status.timestamp = std::chrono::steady_clock::now();
        return status;
    }
    
    bool isSystemHealthy() const override {
        auto status = getHealthStatus();
        return status.all_essential_buses_powered && status.active_faults == 0;
    }
    
    bool runBuiltInTest() override {
        metrics_.protection_trips++;
        return true;
    }
    
    std::vector<std::string> getActiveFaults() const override {
        return health_.fault_descriptions;
    }
    
    void acknowledgeFault(uint32_t fault_id) override {
        // Clear fault
    }
    
    ElectricalPerformanceMetrics getPerformanceMetrics() const override {
        return metrics_;
    }
    
    float getTotalPowerConsumption() const override {
        float total = 0.0f;
        for (const auto& load : loads_) {
            if (load.is_active) {
                total += load.current_power_kw;
            }
        }
        return total;
    }
    
    void resetPerformanceMetrics() override {
        metrics_ = ElectricalPerformanceMetrics{};
    }
    
    void registerBusStatusCallback(BusStatusCallback callback) override {
        bus_callbacks_.push_back(callback);
    }
    
    void registerSourceStatusCallback(SourceStatusCallback callback) override {
        source_callbacks_.push_back(callback);
    }
    
    void registerFaultCallback(FaultCallback callback) override {
        fault_callbacks_.push_back(callback);
    }
    
    void registerLoadShedCallback(LoadShedCallback callback) override {
        loadshed_callbacks_.push_back(callback);
    }
};

} // namespace simulation
} // namespace systems
} // namespace avionics