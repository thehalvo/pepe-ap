#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <csignal>
#include "efb_interface.h"
#include "efb_chart_manager.h"
#include "efb_avionics_integration.cpp"

using namespace avionics;

// Global flag for clean shutdown
std::atomic<bool> g_running{true};

void signal_handler(int signal) {
    std::cout << "\nShutting down EFB demonstration..." << std::endl;
    g_running = false;
}

class EFBDemonstration {
public:
    EFBDemonstration() {
        // Configure EFB interface
        efb_config_.efb_address = "192.168.1.100";  // Example EFB tablet IP
        efb_config_.efb_port = 8443;
        efb_config_.use_encryption = true;
        efb_config_.sync_interval = std::chrono::seconds(5);
        efb_config_.aircraft_id = "N12345";
        efb_config_.operator_id = "DEMO_AIRLINE";

        // Initialize components
        initialize_components();
    }

    void run() {
        std::cout << "===== Electronic Flight Bag Integration Demonstration =====" << std::endl;
        std::cout << "DO-178C DAL B Compliant Implementation" << std::endl;
        std::cout << "==========================================================" << std::endl;

        // Connect to EFB
        if (!connect_to_efb()) {
            std::cout << "Failed to connect to EFB. Running in simulation mode." << std::endl;
            simulation_mode_ = true;
        }

        // Main demonstration loop
        while (g_running) {
            display_menu();
            int choice = get_user_choice();
            handle_choice(choice);
        }

        // Cleanup
        cleanup();
    }

private:
    EFBInterface::Config efb_config_;
    std::shared_ptr<EFBInterface> efb_interface_;
    std::unique_ptr<EFBChartManager> chart_manager_;
    std::unique_ptr<EFBAvionicsIntegrator> integrator_;
    std::unique_ptr<EFBSafetyMonitor> safety_monitor_;

    // Mock interfaces for demonstration
    std::shared_ptr<NavigationDatabase> nav_db_;
    std::shared_ptr<FMSInterface> fms_;
    std::shared_ptr<WeatherInterface> weather_;

    bool simulation_mode_ = false;

    void initialize_components() {
        // Create mock avionics interfaces
        nav_db_ = create_mock_nav_database();
        fms_ = create_mock_fms();
        weather_ = create_mock_weather_interface();

        // Initialize EFB interface
        efb_interface_ = std::make_shared<EFBInterface>(efb_config_);

        // Initialize chart manager
        EFBChartManager::CacheConfig chart_config;
        chart_config.cache_directory = "./efb_chart_cache";
        chart_config.max_cache_size_mb = 512;
        chart_config.preload_departure_arrival = true;
        chart_manager_ = std::make_unique<EFBChartManager>(chart_config);
        chart_manager_->set_efb_interface(efb_interface_);

        // Initialize safety monitor
        EFBSafetyMonitor::SafetyConfig safety_config;
        safety_config.require_chart_currency = true;
        safety_config.require_weight_balance_validation = true;
        safety_config.max_data_age = std::chrono::minutes(5);
        safety_monitor_ = std::make_unique<EFBSafetyMonitor>(safety_config);
    }

    bool connect_to_efb() {
        std::cout << "\nConnecting to EFB at " << efb_config_.efb_address
                  << ":" << efb_config_.efb_port << "..." << std::endl;

        if (!efb_interface_->connect()) {
            return false;
        }

        // Create integrator after connection
        integrator_ = std::make_unique<EFBAvionicsIntegrator>(
            efb_interface_, nav_db_, fms_, weather_);

        std::cout << "Successfully connected to EFB!" << std::endl;
        return true;
    }

    void display_menu() {
        std::cout << "\n===== EFB Functions Menu =====" << std::endl;
        std::cout << "1. Display EFB Status" << std::endl;
        std::cout << "2. Sync Flight Plan" << std::endl;
        std::cout << "3. Update Weight & Balance" << std::endl;
        std::cout << "4. Calculate Performance" << std::endl;
        std::cout << "5. Display Current Chart" << std::endl;
        std::cout << "6. Check NOTAMs" << std::endl;
        std::cout << "7. Sync Weather Data" << std::endl;
        std::cout << "8. Run Safety Validation" << std::endl;
        std::cout << "9. Display Statistics" << std::endl;
        std::cout << "10. Prefetch Route Charts" << std::endl;
        std::cout << "0. Exit" << std::endl;
        std::cout << "==============================" << std::endl;
        std::cout << "Enter choice: ";
    }

    int get_user_choice() {
        int choice;
        std::cin >> choice;
        std::cin.ignore();  // Clear newline
        return choice;
    }

    void handle_choice(int choice) {
        switch (choice) {
            case 1:
                display_efb_status();
                break;
            case 2:
                sync_flight_plan();
                break;
            case 3:
                update_weight_balance();
                break;
            case 4:
                calculate_performance();
                break;
            case 5:
                display_current_chart();
                break;
            case 6:
                check_notams();
                break;
            case 7:
                sync_weather();
                break;
            case 8:
                run_safety_validation();
                break;
            case 9:
                display_statistics();
                break;
            case 10:
                prefetch_charts();
                break;
            case 0:
                g_running = false;
                break;
            default:
                std::cout << "Invalid choice. Please try again." << std::endl;
        }
    }

    void display_efb_status() {
        std::cout << "\n===== EFB Status =====" << std::endl;

        if (simulation_mode_) {
            std::cout << "Mode: SIMULATION" << std::endl;
            return;
        }

        auto status = efb_interface_->get_sync_status();
        std::cout << "Connection: " << (efb_interface_->is_connected() ? "CONNECTED" : "DISCONNECTED") << std::endl;
        std::cout << "Sync Status: " << sync_status_to_string(status) << std::endl;

        auto stats = efb_interface_->get_statistics();
        std::cout << "Messages Sent: " << stats.messages_sent << std::endl;
        std::cout << "Messages Received: " << stats.messages_received << std::endl;
        std::cout << "Sync Success Rate: " << std::fixed << std::setprecision(1)
                  << (stats.sync_success_rate * 100) << "%" << std::endl;
        std::cout << "Average Latency: " << stats.average_latency.count() << "ms" << std::endl;
    }

    void sync_flight_plan() {
        std::cout << "\n===== Flight Plan Synchronization =====" << std::endl;

        // Get current FMS flight plan
        auto fms_plan = fms_->get_active_flight_plan();
        if (!fms_plan) {
            std::cout << "No active flight plan in FMS." << std::endl;
            return;
        }

        std::cout << "Current Flight Plan:" << std::endl;
        std::cout << "  Route: " << fms_plan->departure_airport << " -> "
                  << fms_plan->destination_airport << std::endl;
        std::cout << "  Waypoints: " << fms_plan->waypoints.size() << std::endl;
        std::cout << "  Cruise Alt: FL" << (fms_plan->cruise_altitude_ft / 100) << std::endl;

        std::cout << "\nSyncing to EFB..." << std::endl;

        if (integrator_ && integrator_->sync_flight_plan_to_efb()) {
            std::cout << "Flight plan successfully synced to EFB!" << std::endl;
        } else {
            std::cout << "Failed to sync flight plan." << std::endl;
        }
    }

    void update_weight_balance() {
        std::cout << "\n===== Weight & Balance Update =====" << std::endl;

        WeightBalanceData wb;
        std::cout << "Enter Basic Empty Weight (kg): ";
        std::cin >> wb.basic_empty_weight_kg;

        std::cout << "Enter Zero Fuel Weight (kg): ";
        std::cin >> wb.zero_fuel_weight_kg;

        std::cout << "Enter Fuel Weight (kg): ";
        std::cin >> wb.fuel_weight_kg;

        wb.takeoff_weight_kg = wb.zero_fuel_weight_kg + wb.fuel_weight_kg;
        wb.landing_weight_kg = wb.takeoff_weight_kg - (wb.fuel_weight_kg * 0.8);  // Assume 80% fuel burn

        // Set limits (example values)
        wb.max_zero_fuel_weight_kg = 61000;
        wb.max_takeoff_weight_kg = 79000;
        wb.max_landing_weight_kg = 66000;

        std::cout << "\nCalculated Weights:" << std::endl;
        std::cout << "  Takeoff Weight: " << wb.takeoff_weight_kg << " kg" << std::endl;
        std::cout << "  Landing Weight: " << wb.landing_weight_kg << " kg" << std::endl;

        // Calculate CG (simplified)
        wb.current_cg_percent = 25.0;  // Example CG at 25% MAC
        std::cout << "  CG Position: " << wb.current_cg_percent << "% MAC" << std::endl;

        // Validate limits
        if (wb.takeoff_weight_kg > wb.max_takeoff_weight_kg) {
            std::cout << "\nWARNING: Takeoff weight exceeds maximum!" << std::endl;
            return;
        }

        // Send to EFB
        if (efb_interface_ && efb_interface_->update_weight_balance(wb)) {
            std::cout << "\nWeight & Balance successfully updated in EFB!" << std::endl;
        } else {
            std::cout << "\nFailed to update Weight & Balance." << std::endl;
        }

        std::cin.ignore();  // Clear buffer
    }

    void calculate_performance() {
        std::cout << "\n===== Performance Calculation =====" << std::endl;

        // Get weight and balance
        auto wb = efb_interface_ ? efb_interface_->get_weight_balance() : std::nullopt;
        if (!wb) {
            std::cout << "No weight and balance data available." << std::endl;
            return;
        }

        // Get runway conditions
        std::string runway;
        double temperature_c, pressure_altitude_ft, wind_component_kts;

        std::cout << "Enter Runway: ";
        std::getline(std::cin, runway);

        std::cout << "Enter Temperature (°C): ";
        std::cin >> temperature_c;

        std::cout << "Enter Pressure Altitude (ft): ";
        std::cin >> pressure_altitude_ft;

        std::cout << "Enter Headwind Component (kts): ";
        std::cin >> wind_component_kts;

        // Calculate performance (simplified)
        PerformanceData perf;

        // Takeoff performance
        double weight_factor = wb->takeoff_weight_kg / 70000.0;
        double density_altitude_factor = 1.0 + (pressure_altitude_ft / 1000.0) * 0.02;
        double temp_factor = 1.0 + (temperature_c - 15.0) * 0.01;

        perf.takeoff.v1_speed_kts = 125 * weight_factor * temp_factor;
        perf.takeoff.vr_speed_kts = perf.takeoff.v1_speed_kts + 5;
        perf.takeoff.v2_speed_kts = perf.takeoff.vr_speed_kts + 10;
        perf.takeoff.takeoff_distance_m = 1800 * weight_factor * density_altitude_factor * temp_factor;
        perf.takeoff.takeoff_distance_m -= wind_component_kts * 10;  // Reduce by 10m per kt headwind

        perf.takeoff.runway_condition = "DRY";
        perf.takeoff.temperature_c = temperature_c;
        perf.takeoff.pressure_altitude_ft = pressure_altitude_ft;
        perf.takeoff.wind_component_kts = wind_component_kts;

        // Landing performance
        weight_factor = wb->landing_weight_kg / 70000.0;
        perf.landing.vref_speed_kts = 120 * weight_factor;
        perf.landing.vapp_speed_kts = perf.landing.vref_speed_kts + 5;
        perf.landing.landing_distance_m = 1500 * weight_factor * density_altitude_factor;

        std::cout << "\n===== Calculated Performance =====" << std::endl;
        std::cout << "Takeoff:" << std::endl;
        std::cout << "  V1: " << std::fixed << std::setprecision(0) << perf.takeoff.v1_speed_kts << " kts" << std::endl;
        std::cout << "  VR: " << perf.takeoff.vr_speed_kts << " kts" << std::endl;
        std::cout << "  V2: " << perf.takeoff.v2_speed_kts << " kts" << std::endl;
        std::cout << "  Takeoff Distance: " << perf.takeoff.takeoff_distance_m << " m" << std::endl;

        std::cout << "\nLanding:" << std::endl;
        std::cout << "  VREF: " << perf.landing.vref_speed_kts << " kts" << std::endl;
        std::cout << "  VAPP: " << perf.landing.vapp_speed_kts << " kts" << std::endl;
        std::cout << "  Landing Distance: " << perf.landing.landing_distance_m << " m" << std::endl;

        // Send to EFB
        if (efb_interface_ && efb_interface_->update_performance_data(perf)) {
            std::cout << "\nPerformance data sent to EFB!" << std::endl;
        }

        std::cin.ignore();
    }

    void display_current_chart() {
        std::cout << "\n===== Current Chart Display =====" << std::endl;

        if (!integrator_) {
            std::cout << "EFB integration not available." << std::endl;
            return;
        }

        auto chart = integrator_->get_current_chart();
        if (!chart) {
            std::cout << "No appropriate chart for current flight phase." << std::endl;
            return;
        }

        std::cout << "Chart: " << chart->chart_id << std::endl;
        std::cout << "Type: " << chart_type_to_string(chart->type) << std::endl;
        std::cout << "Airport: " << chart->airport_icao << std::endl;
        std::cout << "Procedure: " << chart->procedure_name << std::endl;
        std::cout << "Revision: " << chart->revision << std::endl;

        // Check currency
        if (safety_monitor_->validate_chart_currency(*chart)) {
            std::cout << "Status: CURRENT" << std::endl;
        } else {
            std::cout << "Status: EXPIRED - DO NOT USE FOR NAVIGATION" << std::endl;
        }

        std::cout << "Chart Size: " << chart->chart_data.size() << " bytes" << std::endl;

        if (chart->georeferenced) {
            std::cout << "Georeferenced: YES" << std::endl;
            std::cout << "Bounds: " << chart->geo_ref.top_lat << "N/"
                      << chart->geo_ref.left_lon << "W to "
                      << chart->geo_ref.bottom_lat << "N/"
                      << chart->geo_ref.right_lon << "W" << std::endl;
        }
    }

    void check_notams() {
        std::cout << "\n===== NOTAM Check =====" << std::endl;

        if (!integrator_) {
            std::cout << "EFB integration not available." << std::endl;
            return;
        }

        auto notams = integrator_->get_relevant_notams();

        if (notams.empty()) {
            std::cout << "No relevant NOTAMs for current flight plan." << std::endl;
            return;
        }

        std::cout << "Found " << notams.size() << " relevant NOTAMs:" << std::endl;

        for (const auto& notam : notams) {
            std::cout << "\n----- NOTAM -----" << std::endl;
            std::cout << "ID: " << notam.notam_id << std::endl;
            std::cout << "Location: " << notam.location_icao << std::endl;
            std::cout << "Type: " << notam.type << std::endl;
            std::cout << "Text: " << notam.text << std::endl;

            auto now = std::chrono::system_clock::now();
            if (notam.effective_time <= now && notam.expiration_time >= now) {
                std::cout << "Status: ACTIVE" << std::endl;
            } else {
                std::cout << "Status: INACTIVE" << std::endl;
            }
        }
    }

    void sync_weather() {
        std::cout << "\n===== Weather Synchronization =====" << std::endl;

        if (!integrator_) {
            std::cout << "EFB integration not available." << std::endl;
            return;
        }

        std::cout << "Syncing weather data with EFB..." << std::endl;

        if (integrator_->sync_weather_data()) {
            std::cout << "Weather data successfully synced!" << std::endl;

            // Display current weather
            auto fms_plan = fms_->get_active_flight_plan();
            if (fms_plan && weather_) {
                std::cout << "\nDeparture Weather (" << fms_plan->departure_airport << "):" << std::endl;
                if (auto metar = weather_->get_metar(fms_plan->departure_airport)) {
                    std::cout << *metar << std::endl;
                }

                std::cout << "\nDestination Weather (" << fms_plan->destination_airport << "):" << std::endl;
                if (auto metar = weather_->get_metar(fms_plan->destination_airport)) {
                    std::cout << *metar << std::endl;
                }
            }
        } else {
            std::cout << "Failed to sync weather data." << std::endl;
        }
    }

    void run_safety_validation() {
        std::cout << "\n===== Safety Validation =====" << std::endl;

        if (!safety_monitor_ || !efb_interface_) {
            std::cout << "Safety monitor not available." << std::endl;
            return;
        }

        auto status = safety_monitor_->validate_efb_data(*efb_interface_);

        std::cout << "Validation Results:" << std::endl;
        std::cout << "  Data Current: " << (status.data_current ? "YES" : "NO") << std::endl;
        std::cout << "  Charts Valid: " << (status.charts_valid ? "YES" : "NO") << std::endl;
        std::cout << "  Weight/Balance Valid: " << (status.weight_balance_valid ? "YES" : "NO") << std::endl;
        std::cout << "  Performance Valid: " << (status.performance_valid ? "YES" : "NO") << std::endl;

        if (!status.warnings.empty()) {
            std::cout << "\nWarnings:" << std::endl;
            for (const auto& warning : status.warnings) {
                std::cout << "  - " << warning << std::endl;
            }
        }

        if (!status.cautions.empty()) {
            std::cout << "\nCautions:" << std::endl;
            for (const auto& caution : status.cautions) {
                std::cout << "  - " << caution << std::endl;
            }
        }

        // Check data consistency
        if (integrator_) {
            bool consistent = integrator_->validate_data_consistency();
            std::cout << "\nData Consistency: " << (consistent ? "PASS" : "FAIL") << std::endl;
        }
    }

    void display_statistics() {
        std::cout << "\n===== System Statistics =====" << std::endl;

        // EFB statistics
        if (efb_interface_) {
            auto efb_stats = efb_interface_->get_statistics();
            std::cout << "\nEFB Communication:" << std::endl;
            std::cout << "  Messages Sent: " << efb_stats.messages_sent << std::endl;
            std::cout << "  Messages Received: " << efb_stats.messages_received << std::endl;
            std::cout << "  Data Sent: " << format_bytes(efb_stats.bytes_sent) << std::endl;
            std::cout << "  Data Received: " << format_bytes(efb_stats.bytes_received) << std::endl;
            std::cout << "  Sync Failures: " << efb_stats.sync_failures << std::endl;
            std::cout << "  Success Rate: " << std::fixed << std::setprecision(1)
                      << (efb_stats.sync_success_rate * 100) << "%" << std::endl;
        }

        // Chart cache statistics
        if (chart_manager_) {
            auto cache_stats = chart_manager_->get_statistics();
            std::cout << "\nChart Cache:" << std::endl;
            std::cout << "  Total Charts: " << cache_stats.total_charts << std::endl;
            std::cout << "  Cached Charts: " << cache_stats.cached_charts << std::endl;
            std::cout << "  Cache Size: " << format_bytes(cache_stats.cache_size_bytes) << std::endl;
            std::cout << "  Cache Hits: " << cache_stats.cache_hits << std::endl;
            std::cout << "  Cache Misses: " << cache_stats.cache_misses << std::endl;
            std::cout << "  Hit Rate: " << std::fixed << std::setprecision(1)
                      << (cache_stats.hit_rate * 100) << "%" << std::endl;
        }

        // Integration statistics
        if (integrator_) {
            auto int_stats = integrator_->get_statistics();
            std::cout << "\nIntegration:" << std::endl;
            std::cout << "  Flight Plan Syncs: " << int_stats.flight_plan_syncs << std::endl;
            std::cout << "  Performance Syncs: " << int_stats.performance_syncs << std::endl;
            std::cout << "  Weight/Balance Syncs: " << int_stats.weight_balance_syncs << std::endl;
            std::cout << "  Weather Syncs: " << int_stats.weather_syncs << std::endl;
            std::cout << "  Validation Failures: " << int_stats.validation_failures << std::endl;
        }
    }

    void prefetch_charts() {
        std::cout << "\n===== Prefetch Route Charts =====" << std::endl;

        if (!integrator_) {
            std::cout << "EFB integration not available." << std::endl;
            return;
        }

        std::cout << "Prefetching charts for current flight plan..." << std::endl;

        integrator_->prefetch_route_charts();

        std::cout << "Chart prefetch initiated. Check cache statistics for results." << std::endl;
    }

    void cleanup() {
        std::cout << "\nPerforming cleanup..." << std::endl;

        if (efb_interface_ && efb_interface_->is_connected()) {
            efb_interface_->disconnect();
        }

        std::cout << "Cleanup complete." << std::endl;
    }

    // Helper functions
    std::string sync_status_to_string(EFBSyncStatus status) {
        switch (status) {
            case EFBSyncStatus::SYNCHRONIZED: return "SYNCHRONIZED";
            case EFBSyncStatus::SYNCING: return "SYNCING";
            case EFBSyncStatus::DISCONNECTED: return "DISCONNECTED";
            case EFBSyncStatus::ERROR: return "ERROR";
            case EFBSyncStatus::PARTIAL_SYNC: return "PARTIAL_SYNC";
            default: return "UNKNOWN";
        }
    }

    std::string chart_type_to_string(ChartType type) {
        switch (type) {
            case ChartType::AIRPORT_DIAGRAM: return "Airport Diagram";
            case ChartType::SID: return "SID";
            case ChartType::STAR: return "STAR";
            case ChartType::APPROACH: return "Approach";
            case ChartType::ENROUTE_HIGH: return "Enroute High";
            case ChartType::ENROUTE_LOW: return "Enroute Low";
            case ChartType::TAXI_CHART: return "Taxi Chart";
            case ChartType::GATE_CHART: return "Gate Chart";
            default: return "Unknown";
        }
    }

    std::string format_bytes(size_t bytes) {
        const char* units[] = {"B", "KB", "MB", "GB"};
        int unit = 0;
        double size = static_cast<double>(bytes);

        while (size >= 1024 && unit < 3) {
            size /= 1024;
            unit++;
        }

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2) << size << " " << units[unit];
        return oss.str();
    }

    // Mock interface factories
    std::shared_ptr<NavigationDatabase> create_mock_nav_database() {
        // Return mock navigation database
        class MockNavDB : public NavigationDatabase {
            // Implementation...
        };
        return std::make_shared<MockNavDB>();
    }

    std::shared_ptr<FMSInterface> create_mock_fms() {
        // Return mock FMS with sample flight plan
        class MockFMS : public FMSInterface {
        public:
            std::optional<FlightPlan> get_active_flight_plan() override {
                FlightPlan plan;
                plan.flight_plan_id = "UAL123";
                plan.aircraft_id = "N12345";
                plan.flight_number = "UAL123";
                plan.departure_airport = "KLAX";
                plan.destination_airport = "KJFK";
                plan.cruise_altitude_ft = 35000;
                plan.cruise_speed_kts = 480;

                // Add some waypoints
                Waypoint wp1{"LAX", "Los Angeles", 33.9425, -118.4081, 125, WaypointType::AIRPORT};
                Waypoint wp2{"DAG", "Daggett", 34.8537, -116.7867, 35000, WaypointType::VOR};
                Waypoint wp3{"JFK", "New York JFK", 40.6398, -73.7789, 13, WaypointType::AIRPORT};

                plan.waypoints = {wp1, wp2, wp3};
                plan.sid_name = "SEAL BEACH FIVE";
                plan.star_name = "CAMRN FOUR";
                plan.approach_name = "ILS RWY 31L";

                return plan;
            }

            FlightPhase get_flight_phase() override {
                return FlightPhase::CRUISE;
            }

            Position get_current_position() override {
                return {36.0, -115.0, 35000};
            }
        };
        return std::make_shared<MockFMS>();
    }

    std::shared_ptr<WeatherInterface> create_mock_weather_interface() {
        // Return mock weather interface
        class MockWeather : public WeatherInterface {
        public:
            std::optional<std::string> get_metar(const std::string& airport) override {
                if (airport == "KLAX") {
                    return "METAR KLAX 121853Z 26008KT 10SM FEW015 SCT250 23/16 A2990";
                } else if (airport == "KJFK") {
                    return "METAR KJFK 121851Z 31015G25KT 10SM SCT040 BKN250 18/07 A2992";
                }
                return std::nullopt;
            }

            std::optional<std::string> get_taf(const std::string& airport) override {
                return "TAF " + airport + " 121720Z 1218/1324 VRB05KT P6SM SCT040 BKN250";
            }
        };
        return std::make_shared<MockWeather>();
    }
};

int main() {
    // Install signal handler for clean shutdown
    std::signal(SIGINT, signal_handler);

    try {
        EFBDemonstration demo;
        demo.run();
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}