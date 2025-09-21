#include "efb_interface.h"
#include "efb_chart_manager.h"
#include "navigation_database.h"
#include "fms_interface.h"
#include "weather_interface.h"
#include <algorithm>
#include <cmath>

namespace avionics {

class EFBAvionicsIntegrator {
public:
    EFBAvionicsIntegrator(std::shared_ptr<EFBInterface> efb,
                         std::shared_ptr<NavigationDatabase> nav_db,
                         std::shared_ptr<FMSInterface> fms,
                         std::shared_ptr<WeatherInterface> weather)
        : efb_interface_(efb),
          nav_database_(nav_db),
          fms_interface_(fms),
          weather_interface_(weather),
          chart_manager_(std::make_unique<EFBChartManager>()) {

        // Set up EFB interface connections
        efb_interface_->set_navigation_database(nav_db);
        efb_interface_->set_fms_interface(fms);
        efb_interface_->set_weather_interface(weather);

        // Set up chart manager
        chart_manager_->set_efb_interface(efb);

        // Register callbacks
        register_callbacks();

        // Start synchronization thread
        sync_thread_ = std::thread(&EFBAvionicsIntegrator::synchronization_loop, this);
    }

    ~EFBAvionicsIntegrator() {
        stop_flag_ = true;
        if (sync_thread_.joinable()) {
            sync_thread_.join();
        }
    }

    // Flight plan synchronization
    bool sync_flight_plan_to_efb() {
        if (!fms_interface_ || !efb_interface_) return false;

        auto fms_plan = fms_interface_->get_active_flight_plan();
        if (!fms_plan) return false;

        // Enhance flight plan with additional data before sending to EFB
        FlightPlan enhanced_plan = *fms_plan;

        // Add navigation database information for each waypoint
        for (auto& waypoint : enhanced_plan.waypoints) {
            auto nav_data = nav_database_->get_waypoint(waypoint.id);
            if (nav_data) {
                waypoint.name = nav_data->name;
                waypoint.latitude = nav_data->latitude;
                waypoint.longitude = nav_data->longitude;
                waypoint.magnetic_variation = nav_data->magnetic_variation;
            }
        }

        // Add current weather data
        if (weather_interface_) {
            auto dep_weather = weather_interface_->get_airport_weather(
                enhanced_plan.departure_airport);
            auto dest_weather = weather_interface_->get_airport_weather(
                enhanced_plan.destination_airport);
            // Weather data would be included in the enhanced plan
        }

        // Send to EFB
        return efb_interface_->sync_flight_plan(enhanced_plan);
    }

    bool sync_flight_plan_from_efb() {
        if (!efb_interface_ || !fms_interface_) return false;

        auto efb_plan = efb_interface_->get_efb_flight_plan();
        if (!efb_plan) return false;

        // Validate the flight plan
        if (!validate_efb_flight_plan(*efb_plan)) {
            return false;
        }

        // Load into FMS
        return fms_interface_->load_flight_plan(*efb_plan);
    }

    // Performance data synchronization
    bool sync_performance_data() {
        if (!efb_interface_) return false;

        // Get current aircraft state
        auto aircraft_state = get_current_aircraft_state();

        // Calculate performance data
        PerformanceData perf_data = calculate_performance_data(aircraft_state);

        // Send to EFB
        return efb_interface_->update_performance_data(perf_data);
    }

    // Weight and balance synchronization
    bool sync_weight_balance() {
        if (!efb_interface_) return false;

        // Get weight and balance from EFB
        auto efb_wb = efb_interface_->get_weight_balance();
        if (!efb_wb) return false;

        // Validate against aircraft limits
        if (!validate_weight_balance(*efb_wb)) {
            return false;
        }

        // Update FMS with new weight and balance
        if (fms_interface_) {
            // FMS would use this for performance calculations
            current_weight_balance_ = *efb_wb;
        }

        return true;
    }

    // Chart management
    void prefetch_route_charts() {
        if (!fms_interface_ || !chart_manager_) return;

        auto flight_plan = fms_interface_->get_active_flight_plan();
        if (!flight_plan) return;

        // Prefetch charts for the entire route
        chart_manager_->prefetch_flight_plan_charts(*flight_plan);
    }

    std::optional<ChartData> get_current_chart() {
        if (!fms_interface_ || !chart_manager_) return std::nullopt;

        // Determine appropriate chart based on flight phase
        auto phase = fms_interface_->get_flight_phase();
        auto position = fms_interface_->get_current_position();

        switch (phase) {
            case FlightPhase::PREFLIGHT:
            case FlightPhase::TAXI_OUT: {
                // Get taxi chart for departure airport
                auto plan = fms_interface_->get_active_flight_plan();
                if (plan) {
                    auto charts = chart_manager_->get_charts_for_airport(
                        plan->departure_airport);
                    for (const auto& metadata : charts) {
                        if (metadata.type == ChartType::TAXI_CHART) {
                            return chart_manager_->get_chart(metadata.chart_id);
                        }
                    }
                }
                break;
            }

            case FlightPhase::TAKEOFF:
            case FlightPhase::DEPARTURE: {
                // Get SID chart
                auto plan = fms_interface_->get_active_flight_plan();
                if (plan && !plan->sid_name.empty()) {
                    auto charts = chart_manager_->get_charts_for_airport(
                        plan->departure_airport);
                    for (const auto& metadata : charts) {
                        if (metadata.type == ChartType::SID &&
                            metadata.procedure_name == plan->sid_name) {
                            return chart_manager_->get_chart(metadata.chart_id);
                        }
                    }
                }
                break;
            }

            case FlightPhase::CRUISE: {
                // Get appropriate enroute chart based on position and altitude
                return get_enroute_chart(position.latitude, position.longitude,
                                       position.altitude_ft);
            }

            case FlightPhase::DESCENT:
            case FlightPhase::ARRIVAL: {
                // Get STAR chart
                auto plan = fms_interface_->get_active_flight_plan();
                if (plan && !plan->star_name.empty()) {
                    auto charts = chart_manager_->get_charts_for_airport(
                        plan->destination_airport);
                    for (const auto& metadata : charts) {
                        if (metadata.type == ChartType::STAR &&
                            metadata.procedure_name == plan->star_name) {
                            return chart_manager_->get_chart(metadata.chart_id);
                        }
                    }
                }
                break;
            }

            case FlightPhase::APPROACH:
            case FlightPhase::LANDING: {
                // Get approach chart
                auto plan = fms_interface_->get_active_flight_plan();
                if (plan && !plan->approach_name.empty()) {
                    auto charts = chart_manager_->get_charts_for_airport(
                        plan->destination_airport);
                    for (const auto& metadata : charts) {
                        if (metadata.type == ChartType::APPROACH &&
                            metadata.procedure_name == plan->approach_name) {
                            return chart_manager_->get_chart(metadata.chart_id);
                        }
                    }
                }
                break;
            }

            case FlightPhase::TAXI_IN: {
                // Get taxi chart for destination airport
                auto plan = fms_interface_->get_active_flight_plan();
                if (plan) {
                    auto charts = chart_manager_->get_charts_for_airport(
                        plan->destination_airport);
                    for (const auto& metadata : charts) {
                        if (metadata.type == ChartType::TAXI_CHART) {
                            return chart_manager_->get_chart(metadata.chart_id);
                        }
                    }
                }
                break;
            }

            default:
                break;
        }

        return std::nullopt;
    }

    // NOTAM integration
    std::vector<NOTAMData> get_relevant_notams() {
        if (!fms_interface_ || !efb_interface_) return {};

        auto flight_plan = fms_interface_->get_active_flight_plan();
        if (!flight_plan) return {};

        return efb_interface_->get_relevant_notams(*flight_plan);
    }

    // Weather integration
    bool sync_weather_data() {
        if (!weather_interface_ || !efb_interface_) return false;

        // Get current weather from aircraft systems
        WeatherData current_weather;
        current_weather.timestamp = std::chrono::system_clock::now();

        // Get weather radar data
        if (auto radar_data = weather_interface_->get_radar_data()) {
            current_weather.radar_data = *radar_data;
        }

        // Get METAR/TAF data for relevant airports
        if (auto flight_plan = fms_interface_->get_active_flight_plan()) {
            current_weather.departure_metar = weather_interface_->get_metar(
                flight_plan->departure_airport);
            current_weather.destination_metar = weather_interface_->get_metar(
                flight_plan->destination_airport);
            current_weather.departure_taf = weather_interface_->get_taf(
                flight_plan->departure_airport);
            current_weather.destination_taf = weather_interface_->get_taf(
                flight_plan->destination_airport);
        }

        // Sync with EFB
        return efb_interface_->sync_weather_data(current_weather);
    }

    // Data validation
    bool validate_data_consistency() {
        bool consistent = true;

        // Check flight plan consistency
        if (fms_interface_ && efb_interface_) {
            auto fms_plan = fms_interface_->get_active_flight_plan();
            auto efb_plan = efb_interface_->get_efb_flight_plan();

            if (fms_plan && efb_plan) {
                consistent &= validate_flight_plan_consistency(*fms_plan, *efb_plan);
            }
        }

        // Check performance data consistency
        if (efb_interface_) {
            auto efb_perf = efb_interface_->get_performance_data();
            if (efb_perf) {
                auto calculated_perf = calculate_performance_data(
                    get_current_aircraft_state());
                consistent &= validate_performance_consistency(*efb_perf,
                                                             calculated_perf);
            }
        }

        return consistent;
    }

    // Statistics
    struct IntegrationStatistics {
        size_t flight_plan_syncs = 0;
        size_t performance_syncs = 0;
        size_t weight_balance_syncs = 0;
        size_t weather_syncs = 0;
        size_t validation_failures = 0;
        std::chrono::system_clock::time_point last_sync;
    };

    IntegrationStatistics get_statistics() const {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        return statistics_;
    }

private:
    std::shared_ptr<EFBInterface> efb_interface_;
    std::shared_ptr<NavigationDatabase> nav_database_;
    std::shared_ptr<FMSInterface> fms_interface_;
    std::shared_ptr<WeatherInterface> weather_interface_;
    std::unique_ptr<EFBChartManager> chart_manager_;

    // Current state
    std::optional<WeightBalanceData> current_weight_balance_;

    // Threading
    std::thread sync_thread_;
    std::atomic<bool> stop_flag_{false};

    // Statistics
    mutable std::mutex stats_mutex_;
    IntegrationStatistics statistics_;

    void register_callbacks() {
        // Register EFB data callback
        efb_interface_->register_data_callback(
            [this](EFBDataType type, const std::vector<uint8_t>& data) {
                handle_efb_data(type, data);
            });

        // Register EFB status callback
        efb_interface_->register_status_callback(
            [this](EFBSyncStatus status) {
                handle_efb_status(status);
            });
    }

    void handle_efb_data(EFBDataType type, const std::vector<uint8_t>& data) {
        switch (type) {
            case EFBDataType::FLIGHT_PLAN:
                // New flight plan from EFB
                sync_flight_plan_from_efb();
                break;

            case EFBDataType::WEIGHT_BALANCE:
                // New weight and balance from EFB
                sync_weight_balance();
                break;

            case EFBDataType::PERFORMANCE_DATA:
                // Performance data update from EFB
                // Validate and apply if appropriate
                break;

            default:
                break;
        }
    }

    void handle_efb_status(EFBSyncStatus status) {
        switch (status) {
            case EFBSyncStatus::SYNCHRONIZED:
                // Resume normal synchronization
                break;

            case EFBSyncStatus::DISCONNECTED:
                // Handle disconnection - stop sync, notify crew
                break;

            case EFBSyncStatus::ERROR:
                // Handle error - attempt recovery
                break;

            default:
                break;
        }
    }

    void synchronization_loop() {
        while (!stop_flag_) {
            auto start_time = std::chrono::steady_clock::now();

            // Perform synchronization tasks
            if (efb_interface_->is_connected()) {
                // Sync flight plan
                if (sync_flight_plan_to_efb()) {
                    std::lock_guard<std::mutex> lock(stats_mutex_);
                    statistics_.flight_plan_syncs++;
                }

                // Sync performance data
                if (sync_performance_data()) {
                    std::lock_guard<std::mutex> lock(stats_mutex_);
                    statistics_.performance_syncs++;
                }

                // Sync weather
                if (sync_weather_data()) {
                    std::lock_guard<std::mutex> lock(stats_mutex_);
                    statistics_.weather_syncs++;
                }

                // Validate data consistency
                if (!validate_data_consistency()) {
                    std::lock_guard<std::mutex> lock(stats_mutex_);
                    statistics_.validation_failures++;
                }

                // Update last sync time
                {
                    std::lock_guard<std::mutex> lock(stats_mutex_);
                    statistics_.last_sync = std::chrono::system_clock::now();
                }
            }

            // Wait for next sync cycle
            auto elapsed = std::chrono::steady_clock::now() - start_time;
            auto wait_time = std::chrono::seconds(5) - elapsed;
            if (wait_time > std::chrono::seconds(0)) {
                std::this_thread::sleep_for(wait_time);
            }
        }
    }

    bool validate_efb_flight_plan(const FlightPlan& plan) {
        // Validate waypoints exist in navigation database
        for (const auto& waypoint : plan.waypoints) {
            if (!nav_database_->get_waypoint(waypoint.id)) {
                return false;
            }
        }

        // Validate airports
        if (!nav_database_->get_airport(plan.departure_airport) ||
            !nav_database_->get_airport(plan.destination_airport)) {
            return false;
        }

        // Validate procedures if specified
        if (!plan.sid_name.empty()) {
            auto sids = nav_database_->get_procedures(plan.departure_airport,
                                                     ProcedureType::SID);
            bool found = false;
            for (const auto& sid : sids) {
                if (sid.name == plan.sid_name) {
                    found = true;
                    break;
                }
            }
            if (!found) return false;
        }

        return true;
    }

    bool validate_weight_balance(const WeightBalanceData& wb) {
        // Check against aircraft limits
        if (wb.takeoff_weight_kg > wb.max_takeoff_weight_kg) {
            return false;
        }

        if (wb.landing_weight_kg > wb.max_landing_weight_kg) {
            return false;
        }

        if (wb.zero_fuel_weight_kg > wb.max_zero_fuel_weight_kg) {
            return false;
        }

        // Check CG limits
        // Would need to interpolate CG envelope for current weight
        // and verify CG is within limits

        return true;
    }

    bool validate_flight_plan_consistency(const FlightPlan& fms_plan,
                                        const FlightPlan& efb_plan) {
        // Check key fields match
        if (fms_plan.departure_airport != efb_plan.departure_airport ||
            fms_plan.destination_airport != efb_plan.destination_airport) {
            return false;
        }

        // Check waypoint consistency
        if (fms_plan.waypoints.size() != efb_plan.waypoints.size()) {
            return false;
        }

        for (size_t i = 0; i < fms_plan.waypoints.size(); i++) {
            if (fms_plan.waypoints[i].id != efb_plan.waypoints[i].id) {
                return false;
            }
        }

        return true;
    }

    bool validate_performance_consistency(const PerformanceData& efb_perf,
                                        const PerformanceData& calc_perf) {
        // Allow some tolerance for calculated vs EFB values
        const double speed_tolerance = 5.0;  // knots
        const double distance_tolerance = 100.0;  // meters

        // Check takeoff speeds
        if (std::abs(efb_perf.takeoff.v1_speed_kts - calc_perf.takeoff.v1_speed_kts)
            > speed_tolerance) {
            return false;
        }

        // Check takeoff distance
        if (std::abs(efb_perf.takeoff.takeoff_distance_m -
                    calc_perf.takeoff.takeoff_distance_m) > distance_tolerance) {
            return false;
        }

        // Similar checks for other performance parameters

        return true;
    }

    struct AircraftState {
        double weight_kg;
        double cg_percent;
        double altitude_ft;
        double temperature_c;
        double qnh_hpa;
        std::string runway;
        double runway_elevation_ft;
        double wind_speed_kts;
        double wind_direction_deg;
    };

    AircraftState get_current_aircraft_state() {
        AircraftState state{};

        // Get from various aircraft systems
        if (current_weight_balance_) {
            state.weight_kg = current_weight_balance_->takeoff_weight_kg;
            state.cg_percent = current_weight_balance_->current_cg_percent;
        }

        // Get atmospheric conditions
        // Would interface with air data computer, etc.

        return state;
    }

    PerformanceData calculate_performance_data(const AircraftState& state) {
        PerformanceData perf{};

        // Simplified performance calculations
        // In reality, these would use detailed aircraft performance models

        // Takeoff performance
        perf.takeoff.temperature_c = state.temperature_c;
        perf.takeoff.pressure_altitude_ft = state.altitude_ft;

        // V-speeds (simplified)
        double weight_factor = state.weight_kg / 50000.0;  // Normalized weight
        perf.takeoff.v1_speed_kts = 120 + 20 * weight_factor;
        perf.takeoff.vr_speed_kts = perf.takeoff.v1_speed_kts + 5;
        perf.takeoff.v2_speed_kts = perf.takeoff.vr_speed_kts + 10;

        // Takeoff distance (simplified)
        double density_altitude_factor = 1.0 + (state.altitude_ft / 10000.0) * 0.2;
        perf.takeoff.takeoff_distance_m = 1500 * weight_factor * density_altitude_factor;

        // Landing performance
        perf.landing.vref_speed_kts = 110 + 15 * weight_factor;
        perf.landing.vapp_speed_kts = perf.landing.vref_speed_kts + 5;
        perf.landing.landing_distance_m = 1200 * weight_factor;

        // Cruise performance
        perf.cruise.optimal_altitude_ft = 35000 + (1 - weight_factor) * 4000;
        perf.cruise.optimal_mach = 0.78;
        perf.cruise.fuel_burn_kg_per_hr = 2500 + 500 * weight_factor;

        return perf;
    }

    std::optional<ChartData> get_enroute_chart(double lat, double lon, double altitude_ft) {
        // Determine appropriate enroute chart based on position and altitude
        ChartType chart_type = altitude_ft > 18000 ?
            ChartType::ENROUTE_HIGH : ChartType::ENROUTE_LOW;

        // Get all enroute charts
        auto charts = chart_manager_->get_charts_by_type(chart_type);

        // Find chart that contains current position
        for (const auto& metadata : charts) {
            auto chart = chart_manager_->get_chart(metadata.chart_id);
            if (chart && chart->georeferenced) {
                // Check if position is within chart bounds
                if (lat >= chart->geo_ref.bottom_lat &&
                    lat <= chart->geo_ref.top_lat &&
                    lon >= chart->geo_ref.left_lon &&
                    lon <= chart->geo_ref.right_lon) {
                    return chart;
                }
            }
        }

        return std::nullopt;
    }
};

// Factory function for creating integrated EFB system
std::unique_ptr<EFBAvionicsIntegrator> create_efb_integration(
    const EFBInterface::Config& efb_config,
    std::shared_ptr<NavigationDatabase> nav_db,
    std::shared_ptr<FMSInterface> fms,
    std::shared_ptr<WeatherInterface> weather) {

    auto efb = std::make_shared<EFBInterface>(efb_config);

    if (!efb->connect()) {
        return nullptr;
    }

    return std::make_unique<EFBAvionicsIntegrator>(efb, nav_db, fms, weather);
}

}  // namespace avionics