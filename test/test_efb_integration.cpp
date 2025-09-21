#include <gtest/gtest.h>
#include "efb_interface.h"
#include "efb_protocol.h"
#include "efb_chart_manager.h"
#include "efb_avionics_integration.cpp"
#include <thread>
#include <chrono>

using namespace avionics;
using namespace efb_protocol;

class EFBIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Set up test configuration
        efb_config_.efb_address = "127.0.0.1";
        efb_config_.efb_port = 8443;
        efb_config_.use_encryption = false;  // Disable for testing
        efb_config_.sync_interval = std::chrono::milliseconds(100);

        // Create mock interfaces
        nav_db_ = std::make_shared<MockNavigationDatabase>();
        fms_ = std::make_shared<MockFMSInterface>();
        weather_ = std::make_shared<MockWeatherInterface>();
    }

    void TearDown() override {
        // Cleanup
    }

    EFBInterface::Config efb_config_;
    std::shared_ptr<MockNavigationDatabase> nav_db_;
    std::shared_ptr<MockFMSInterface> fms_;
    std::shared_ptr<MockWeatherInterface> weather_;
};

// Test EFB protocol
TEST_F(EFBIntegrationTest, ProtocolPacketCreation) {
    ProtocolHandler::Config config;
    config.enable_encryption = false;
    config.enable_compression = false;

    ProtocolHandler handler(config);

    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04};
    auto packet = handler.create_packet(MessageType::DATA_PUSH, test_data);

    ASSERT_TRUE(packet.has_value());
    EXPECT_GE(packet->size(), sizeof(PacketHeader) + test_data.size());
}

TEST_F(EFBIntegrationTest, ProtocolPacketParsing) {
    ProtocolHandler::Config config;
    config.enable_encryption = false;
    config.enable_compression = false;

    ProtocolHandler handler(config);

    std::vector<uint8_t> test_data = {0x01, 0x02, 0x03, 0x04};
    auto packet_data = handler.create_packet(MessageType::DATA_PUSH, test_data);
    ASSERT_TRUE(packet_data.has_value());

    auto parsed = handler.parse_packet(*packet_data);
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->payload, test_data);
}

TEST_F(EFBIntegrationTest, DataSerialization) {
    // Test flight plan serialization
    FlightPlan plan;
    plan.flight_plan_id = "TEST123";
    plan.aircraft_id = "N12345";
    plan.departure_airport = "KLAX";
    plan.destination_airport = "KJFK";

    Waypoint wp1;
    wp1.id = "LAX";
    wp1.name = "Los Angeles";
    wp1.latitude = 33.9425;
    wp1.longitude = -118.4081;
    wp1.altitude_ft = 125;
    plan.waypoints.push_back(wp1);

    auto serialized = DataSerializer::serialize_flight_plan(plan);
    EXPECT_GT(serialized.size(), 0);

    auto deserialized = DataSerializer::deserialize_flight_plan(serialized);
    ASSERT_TRUE(deserialized.has_value());
    EXPECT_EQ(deserialized->flight_plan_id, plan.flight_plan_id);
    EXPECT_EQ(deserialized->departure_airport, plan.departure_airport);
    EXPECT_EQ(deserialized->waypoints.size(), plan.waypoints.size());
}

TEST_F(EFBIntegrationTest, WeightBalanceSerialization) {
    WeightBalanceData wb;
    wb.basic_empty_weight_kg = 30000;
    wb.takeoff_weight_kg = 65000;
    wb.max_takeoff_weight_kg = 70000;
    wb.current_cg_percent = 25.5;

    auto serialized = DataSerializer::serialize_weight_balance(wb);
    EXPECT_GT(serialized.size(), 0);

    auto deserialized = DataSerializer::deserialize_weight_balance(serialized);
    ASSERT_TRUE(deserialized.has_value());
    EXPECT_DOUBLE_EQ(deserialized->takeoff_weight_kg, wb.takeoff_weight_kg);
    EXPECT_DOUBLE_EQ(deserialized->current_cg_percent, wb.current_cg_percent);
}

TEST_F(EFBIntegrationTest, PerformanceDataSerialization) {
    PerformanceData perf;
    perf.takeoff.v1_speed_kts = 145;
    perf.takeoff.vr_speed_kts = 150;
    perf.takeoff.v2_speed_kts = 160;
    perf.takeoff.takeoff_distance_m = 2500;

    auto serialized = DataSerializer::serialize_performance_data(perf);
    EXPECT_GT(serialized.size(), 0);

    auto deserialized = DataSerializer::deserialize_performance_data(serialized);
    ASSERT_TRUE(deserialized.has_value());
    EXPECT_DOUBLE_EQ(deserialized->takeoff.v1_speed_kts, perf.takeoff.v1_speed_kts);
    EXPECT_DOUBLE_EQ(deserialized->takeoff.takeoff_distance_m,
                     perf.takeoff.takeoff_distance_m);
}

// Test chart manager
TEST_F(EFBIntegrationTest, ChartManagerBasicOperations) {
    EFBChartManager::CacheConfig config;
    config.cache_directory = "./test_cache";
    config.max_cache_size_mb = 10;

    EFBChartManager manager(config);

    ChartData chart;
    chart.chart_id = "KLAX_10-2A";
    chart.type = ChartType::SID;
    chart.airport_icao = "KLAX";
    chart.procedure_name = "SEAL BEACH FIVE";
    chart.effective_date = std::chrono::system_clock::now() - std::chrono::hours(24);
    chart.expiration_date = std::chrono::system_clock::now() + std::chrono::hours(24 * 30);
    chart.chart_data = {0x01, 0x02, 0x03, 0x04};  // Mock data

    EXPECT_TRUE(manager.add_chart(chart));

    auto retrieved = manager.get_chart(chart.chart_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->chart_id, chart.chart_id);

    auto airport_charts = manager.get_charts_for_airport("KLAX");
    EXPECT_EQ(airport_charts.size(), 1);
}

TEST_F(EFBIntegrationTest, ChartCurrency) {
    EFBChartManager manager;

    ChartData expired_chart;
    expired_chart.chart_id = "EXPIRED";
    expired_chart.effective_date = std::chrono::system_clock::now() - std::chrono::hours(24 * 60);
    expired_chart.expiration_date = std::chrono::system_clock::now() - std::chrono::hours(24);

    EXPECT_FALSE(manager.validate_chart_currency(expired_chart.chart_id));

    ChartData current_chart;
    current_chart.chart_id = "CURRENT";
    current_chart.effective_date = std::chrono::system_clock::now() - std::chrono::hours(24);
    current_chart.expiration_date = std::chrono::system_clock::now() + std::chrono::hours(24 * 30);

    manager.add_chart(current_chart);
    EXPECT_TRUE(manager.validate_chart_currency(current_chart.chart_id));
}

// Test safety monitor
TEST_F(EFBIntegrationTest, SafetyMonitorWeightBalance) {
    EFBSafetyMonitor::SafetyConfig config;
    config.max_weight_deviation_kg = 100;
    config.max_cg_deviation_percent = 1.0;

    EFBSafetyMonitor monitor(config);

    WeightBalanceData efb_wb;
    efb_wb.takeoff_weight_kg = 65000;
    efb_wb.max_takeoff_weight_kg = 70000;
    efb_wb.current_cg_percent = 25.0;

    WeightBalanceData calculated_wb;
    calculated_wb.takeoff_weight_kg = 65050;  // Within tolerance
    calculated_wb.max_takeoff_weight_kg = 70000;
    calculated_wb.current_cg_percent = 25.5;  // Within tolerance

    EXPECT_TRUE(monitor.validate_weight_balance(efb_wb, calculated_wb));

    calculated_wb.takeoff_weight_kg = 65200;  // Exceeds tolerance
    EXPECT_FALSE(monitor.validate_weight_balance(efb_wb, calculated_wb));
}

TEST_F(EFBIntegrationTest, SafetyMonitorPerformance) {
    EFBSafetyMonitor::SafetyConfig config;
    config.max_speed_deviation_kts = 3.0;

    EFBSafetyMonitor monitor(config);

    PerformanceData efb_perf;
    efb_perf.takeoff.v1_speed_kts = 145;
    efb_perf.takeoff.vr_speed_kts = 150;
    efb_perf.takeoff.v2_speed_kts = 160;

    PerformanceData calc_perf;
    calc_perf.takeoff.v1_speed_kts = 147;  // Within tolerance
    calc_perf.takeoff.vr_speed_kts = 152;  // Within tolerance
    calc_perf.takeoff.v2_speed_kts = 158;  // Within tolerance

    EXPECT_TRUE(monitor.validate_performance(efb_perf, calc_perf));

    calc_perf.takeoff.v1_speed_kts = 150;  // Exceeds tolerance
    EXPECT_FALSE(monitor.validate_performance(efb_perf, calc_perf));
}

TEST_F(EFBIntegrationTest, SafetyMonitorFlightPlanConsistency) {
    EFBSafetyMonitor monitor({});

    FlightPlan efb_plan;
    efb_plan.departure_airport = "KLAX";
    efb_plan.destination_airport = "KJFK";

    Waypoint wp1;
    wp1.id = "LAX";
    wp1.latitude = 33.9425;
    wp1.longitude = -118.4081;
    efb_plan.waypoints.push_back(wp1);

    FlightPlan fms_plan = efb_plan;  // Identical plan
    EXPECT_TRUE(monitor.validate_flight_plan_consistency(efb_plan, fms_plan));

    fms_plan.destination_airport = "KORD";  // Different destination
    EXPECT_FALSE(monitor.validate_flight_plan_consistency(efb_plan, fms_plan));
}

// Test message queue
TEST_F(EFBIntegrationTest, MessageQueueOperations) {
    MessageQueue queue;

    MessageQueue::QueuedMessage msg1;
    msg1.type = MessageType::DATA_PUSH;
    msg1.data = {0x01, 0x02};
    msg1.queued_time = std::chrono::system_clock::now();

    queue.enqueue(msg1);
    EXPECT_EQ(queue.size(), 1);

    auto dequeued = queue.dequeue();
    ASSERT_TRUE(dequeued.has_value());
    EXPECT_EQ(dequeued->type, msg1.type);
    EXPECT_EQ(dequeued->data, msg1.data);
    EXPECT_EQ(queue.size(), 0);
}

// Integration tests with mock EFB server
class MockEFBServer {
public:
    MockEFBServer(uint16_t port) : port_(port) {
        start();
    }

    ~MockEFBServer() {
        stop();
    }

    void start() {
        server_thread_ = std::thread(&MockEFBServer::server_loop, this);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    void stop() {
        running_ = false;
        if (server_thread_.joinable()) {
            server_thread_.join();
        }
    }

private:
    void server_loop() {
        // Mock server implementation
        // Would listen on socket and respond to EFB protocol messages
        running_ = true;
        while (running_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    uint16_t port_;
    std::thread server_thread_;
    std::atomic<bool> running_{false};
};

TEST_F(EFBIntegrationTest, DISABLED_EndToEndCommunication) {
    // This test would require a full mock server implementation
    // Disabled by default but shows the structure

    MockEFBServer server(8443);

    auto efb = std::make_shared<EFBInterface>(efb_config_);
    ASSERT_TRUE(efb->connect());

    // Test flight plan sync
    FlightPlan test_plan;
    test_plan.flight_plan_id = "TEST123";
    test_plan.departure_airport = "KLAX";
    test_plan.destination_airport = "KJFK";

    EXPECT_TRUE(efb->sync_flight_plan(test_plan));

    // Wait for sync
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    auto stats = efb->get_statistics();
    EXPECT_GT(stats.messages_sent, 0);

    efb->disconnect();
}

// Performance tests
TEST_F(EFBIntegrationTest, SerializationPerformance) {
    const int iterations = 10000;

    FlightPlan plan;
    plan.flight_plan_id = "PERF_TEST";
    plan.departure_airport = "KLAX";
    plan.destination_airport = "KJFK";

    // Add 100 waypoints
    for (int i = 0; i < 100; i++) {
        Waypoint wp;
        wp.id = "WP" + std::to_string(i);
        wp.latitude = 30.0 + i * 0.1;
        wp.longitude = -100.0 + i * 0.1;
        plan.waypoints.push_back(wp);
    }

    auto start = std::chrono::high_resolution_clock::now();

    for (int i = 0; i < iterations; i++) {
        auto serialized = DataSerializer::serialize_flight_plan(plan);
        auto deserialized = DataSerializer::deserialize_flight_plan(serialized);
    }

    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    std::cout << "Serialization performance: " << iterations << " iterations in "
              << duration.count() << "ms ("
              << (duration.count() / static_cast<double>(iterations))
              << "ms per iteration)" << std::endl;

    EXPECT_LT(duration.count() / iterations, 1);  // Less than 1ms per iteration
}

// Stress tests
TEST_F(EFBIntegrationTest, ChartManagerStressTest) {
    EFBChartManager::CacheConfig config;
    config.cache_directory = "./stress_test_cache";
    config.max_cache_size_mb = 1;  // Small cache to force evictions

    EFBChartManager manager(config);

    // Add many charts
    const int num_charts = 100;
    for (int i = 0; i < num_charts; i++) {
        ChartData chart;
        chart.chart_id = "CHART_" + std::to_string(i);
        chart.type = ChartType::SID;
        chart.airport_icao = "KTEST";
        chart.chart_data.resize(100000);  // 100KB per chart

        EXPECT_TRUE(manager.add_chart(chart));
    }

    // Cache should have evicted old charts
    auto stats = manager.get_statistics();
    EXPECT_LT(stats.cache_size_bytes, config.max_cache_size_mb * 1024 * 1024);

    // All charts should still be retrievable (from cache or re-fetched)
    for (int i = 0; i < num_charts; i++) {
        auto chart = manager.get_chart("CHART_" + std::to_string(i));
        // Would check if chart exists once EFB interface is mocked
    }
}

// Certification compliance tests
TEST_F(EFBIntegrationTest, DO178C_Compliance) {
    auto efb = std::make_shared<EFBInterface>(efb_config_);

    // Verify DAL requirements
    EXPECT_TRUE(efb->meets_dal_requirements(DAL::B));
    EXPECT_FALSE(efb->meets_dal_requirements(DAL::A));  // EFB is DAL B

    // Generate certification evidence
    efb->generate_certification_evidence();
    // Would verify evidence files are created
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

// Mock implementations for testing
class MockNavigationDatabase : public NavigationDatabase {
public:
    std::optional<WaypointData> get_waypoint(const std::string& id) override {
        WaypointData wp;
        wp.id = id;
        wp.name = "Mock " + id;
        wp.latitude = 30.0;
        wp.longitude = -100.0;
        return wp;
    }

    std::optional<AirportData> get_airport(const std::string& icao) override {
        AirportData airport;
        airport.icao = icao;
        airport.name = "Mock " + icao;
        return airport;
    }

    std::vector<Procedure> get_procedures(const std::string& airport,
                                        ProcedureType type) override {
        return {};
    }
};

class MockFMSInterface : public FMSInterface {
public:
    std::optional<FlightPlan> get_active_flight_plan() override {
        FlightPlan plan;
        plan.departure_airport = "KLAX";
        plan.destination_airport = "KJFK";
        return plan;
    }

    bool load_flight_plan(const FlightPlan& plan) override {
        return true;
    }

    FlightPhase get_flight_phase() override {
        return FlightPhase::CRUISE;
    }

    Position get_current_position() override {
        return {34.0, -118.0, 35000};
    }
};

class MockWeatherInterface : public WeatherInterface {
public:
    std::optional<std::string> get_metar(const std::string& airport) override {
        return "METAR " + airport + " 121750Z 27015G25KT 10SM FEW030 SCT250";
    }

    std::optional<std::string> get_taf(const std::string& airport) override {
        return "TAF " + airport + " 121720Z 1218/1324 27015G25KT P6SM SCT030 BKN100";
    }

    std::optional<WeatherData> get_airport_weather(const std::string& airport) override {
        return WeatherData{};
    }

    std::optional<RadarData> get_radar_data() override {
        return std::nullopt;
    }
};