#pragma once

#include <string>
#include <vector>
#include <memory>
#include <map>
#include <chrono>
#include <functional>
#include <optional>
#include "certification_base.h"
#include "navigation_database.h"
#include "fms_interface.h"
#include "weather_interface.h"

namespace avionics {

enum class EFBDataType {
    CHART_DATA,
    WEIGHT_BALANCE,
    PERFORMANCE_DATA,
    WEATHER_DATA,
    NOTAMS,
    FLIGHT_PLAN,
    AIRCRAFT_CONFIG,
    CHECKLIST,
    MAINTENANCE_DATA,
    FUEL_PLANNING
};

enum class EFBSyncStatus {
    SYNCHRONIZED,
    SYNCING,
    DISCONNECTED,
    ERROR,
    PARTIAL_SYNC
};

enum class ChartType {
    AIRPORT_DIAGRAM,
    SID,
    STAR,
    APPROACH,
    ENROUTE_HIGH,
    ENROUTE_LOW,
    TAXI_CHART,
    GATE_CHART
};

struct ChartData {
    std::string chart_id;
    ChartType type;
    std::string airport_icao;
    std::string procedure_name;
    std::chrono::system_clock::time_point effective_date;
    std::chrono::system_clock::time_point expiration_date;
    std::vector<uint8_t> chart_data;  // PDF or image data
    std::string revision;
    bool georeferenced;
    struct GeoReference {
        double top_lat, left_lon, bottom_lat, right_lon;
        std::vector<std::pair<double, double>> calibration_points;
    } geo_ref;
};

struct WeightBalanceData {
    double basic_empty_weight_kg;
    double zero_fuel_weight_kg;
    double max_zero_fuel_weight_kg;
    double takeoff_weight_kg;
    double max_takeoff_weight_kg;
    double landing_weight_kg;
    double max_landing_weight_kg;
    double fuel_weight_kg;
    struct CGEnvelope {
        std::vector<std::pair<double, double>> forward_limit;  // weight vs CG%
        std::vector<std::pair<double, double>> aft_limit;
    } cg_envelope;
    double current_cg_percent;
    std::map<std::string, double> station_weights;  // station name -> weight
};

struct PerformanceData {
    struct TakeoffPerformance {
        double v1_speed_kts;
        double vr_speed_kts;
        double v2_speed_kts;
        double takeoff_distance_m;
        double accelerate_stop_distance_m;
        double climb_gradient_percent;
        std::string runway_condition;
        double temperature_c;
        double pressure_altitude_ft;
        double wind_component_kts;  // positive = headwind
    } takeoff;

    struct LandingPerformance {
        double vref_speed_kts;
        double vapp_speed_kts;
        double landing_distance_m;
        double go_around_climb_gradient_percent;
        std::string runway_condition;
        double temperature_c;
        double pressure_altitude_ft;
        double wind_component_kts;
    } landing;

    struct CruisePerformance {
        double optimal_altitude_ft;
        double optimal_mach;
        double fuel_burn_kg_per_hr;
        double true_airspeed_kts;
        double specific_range_nm_per_kg;
    } cruise;
};

struct NOTAMData {
    std::string notam_id;
    std::string location_icao;
    std::chrono::system_clock::time_point effective_time;
    std::chrono::system_clock::time_point expiration_time;
    std::string series;
    std::string type;
    std::string text;
    bool flight_plan_relevant;
    double radius_nm;  // affected area radius
};

struct EFBMessage {
    EFBDataType type;
    std::chrono::system_clock::time_point timestamp;
    std::string message_id;
    uint32_t sequence_number;
    std::vector<uint8_t> payload;
    uint32_t checksum;
};

class EFBDataExchange {
public:
    struct Config {
        std::string efb_address;
        uint16_t efb_port = 8443;
        bool use_encryption = true;
        std::chrono::milliseconds sync_interval{5000};
        std::chrono::milliseconds timeout{30000};
        size_t max_message_size = 10 * 1024 * 1024;  // 10MB
        bool enable_compression = true;
        std::string aircraft_id;
        std::string operator_id;
    };

    struct Statistics {
        size_t messages_sent = 0;
        size_t messages_received = 0;
        size_t bytes_sent = 0;
        size_t bytes_received = 0;
        size_t sync_failures = 0;
        std::chrono::milliseconds average_latency{0};
        double sync_success_rate = 0.0;
        std::chrono::system_clock::time_point last_sync_time;
    };

    using DataCallback = std::function<void(EFBDataType, const std::vector<uint8_t>&)>;
    using StatusCallback = std::function<void(EFBSyncStatus)>;

    virtual ~EFBDataExchange() = default;

    // Connection management
    virtual bool connect() = 0;
    virtual void disconnect() = 0;
    virtual bool is_connected() const = 0;
    virtual EFBSyncStatus get_sync_status() const = 0;

    // Data exchange
    virtual bool send_data(EFBDataType type, const std::vector<uint8_t>& data) = 0;
    virtual bool request_data(EFBDataType type, const std::string& query = "") = 0;
    virtual bool sync_flight_plan(const FlightPlan& plan) = 0;
    virtual std::optional<FlightPlan> get_efb_flight_plan() = 0;

    // Chart management
    virtual bool request_chart(const std::string& airport_icao, ChartType type) = 0;
    virtual std::vector<ChartData> get_available_charts(const std::string& airport_icao) = 0;
    virtual std::optional<ChartData> get_chart(const std::string& chart_id) = 0;

    // Weight & Balance
    virtual bool update_weight_balance(const WeightBalanceData& data) = 0;
    virtual std::optional<WeightBalanceData> get_weight_balance() = 0;

    // Performance data
    virtual bool update_performance_data(const PerformanceData& data) = 0;
    virtual std::optional<PerformanceData> get_performance_data() = 0;

    // Weather integration
    virtual bool sync_weather_data(const WeatherData& data) = 0;
    virtual std::vector<NOTAMData> get_relevant_notams(const FlightPlan& plan) = 0;

    // Callbacks
    virtual void register_data_callback(DataCallback callback) = 0;
    virtual void register_status_callback(StatusCallback callback) = 0;

    // Statistics and monitoring
    virtual Statistics get_statistics() const = 0;
    virtual void reset_statistics() = 0;

    // Configuration
    virtual Config get_config() const = 0;
    virtual void update_config(const Config& config) = 0;
};

class EFBInterface : public CertificationBase, public EFBDataExchange {
public:
    explicit EFBInterface(const Config& config);
    ~EFBInterface() override;

    // EFBDataExchange implementation
    bool connect() override;
    void disconnect() override;
    bool is_connected() const override;
    EFBSyncStatus get_sync_status() const override;

    bool send_data(EFBDataType type, const std::vector<uint8_t>& data) override;
    bool request_data(EFBDataType type, const std::string& query = "") override;
    bool sync_flight_plan(const FlightPlan& plan) override;
    std::optional<FlightPlan> get_efb_flight_plan() override;

    bool request_chart(const std::string& airport_icao, ChartType type) override;
    std::vector<ChartData> get_available_charts(const std::string& airport_icao) override;
    std::optional<ChartData> get_chart(const std::string& chart_id) override;

    bool update_weight_balance(const WeightBalanceData& data) override;
    std::optional<WeightBalanceData> get_weight_balance() override;

    bool update_performance_data(const PerformanceData& data) override;
    std::optional<PerformanceData> get_performance_data() override;

    bool sync_weather_data(const WeatherData& data) override;
    std::vector<NOTAMData> get_relevant_notams(const FlightPlan& plan) override;

    void register_data_callback(DataCallback callback) override;
    void register_status_callback(StatusCallback callback) override;

    Statistics get_statistics() const override;
    void reset_statistics() override;

    Config get_config() const override;
    void update_config(const Config& config) override;

    // Integration with avionics systems
    void set_navigation_database(std::shared_ptr<NavigationDatabase> nav_db);
    void set_fms_interface(std::shared_ptr<FMSInterface> fms);
    void set_weather_interface(std::shared_ptr<WeatherInterface> weather);

    // Safety monitoring
    bool validate_chart_currency(const ChartData& chart) const;
    bool validate_weight_balance_limits(const WeightBalanceData& wb) const;
    bool validate_performance_data(const PerformanceData& perf) const;

    // CertificationBase implementation
    void generate_certification_evidence() const override;
    bool meets_dal_requirements(DAL level) const override;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl;
};

class EFBSafetyMonitor {
public:
    struct SafetyConfig {
        std::chrono::milliseconds max_data_age{300000};  // 5 minutes
        bool require_chart_currency = true;
        bool require_weight_balance_validation = true;
        bool require_performance_crosscheck = true;
        double max_cg_deviation_percent = 2.0;
        double max_weight_deviation_kg = 100.0;
        double max_speed_deviation_kts = 5.0;
    };

    struct SafetyStatus {
        bool data_current = false;
        bool charts_valid = false;
        bool weight_balance_valid = false;
        bool performance_valid = false;
        std::vector<std::string> warnings;
        std::vector<std::string> cautions;
        std::chrono::system_clock::time_point last_validation;
    };

    explicit EFBSafetyMonitor(const SafetyConfig& config);

    // Validation methods
    SafetyStatus validate_efb_data(const EFBInterface& efb) const;
    bool validate_flight_plan_consistency(const FlightPlan& efb_plan,
                                        const FlightPlan& fms_plan) const;
    bool validate_chart_currency(const ChartData& chart) const;
    bool validate_weight_balance(const WeightBalanceData& wb,
                               const WeightBalanceData& calculated) const;
    bool validate_performance(const PerformanceData& efb_perf,
                            const PerformanceData& calculated) const;

    // Monitoring
    void monitor_data_age(const EFBInterface& efb);
    void monitor_sync_status(const EFBInterface& efb);
    std::vector<std::string> get_active_warnings() const;

    // Configuration
    SafetyConfig get_config() const { return config_; }
    void update_config(const SafetyConfig& config) { config_ = config; }

private:
    SafetyConfig config_;
    mutable SafetyStatus current_status_;
    mutable std::vector<std::string> active_warnings_;
};

}  // namespace avionics