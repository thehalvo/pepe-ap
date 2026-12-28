#include "fcc_hil_test_framework_integration.h"

#include <gtest/gtest.h>

#include <limits>
#include <map>
#include <set>
#include <thread>

namespace ap {
namespace fcc {
namespace test {
namespace {

class MockHardwareInterfaceDevice final : public FCCHILHardwareInterfaceTestDevice {
public:
    std::set<std::string> unavailable_interfaces;
    std::map<std::string, std::set<size_t>> failed_attempts;
    std::map<std::string, std::set<size_t>> corrupt_attempts;
    std::map<std::string, size_t> call_counts;
    std::chrono::microseconds delay{25};

    bool isInterfaceAvailable(const std::string& interface_name) const override {
        return unavailable_interfaces.count(interface_name) == 0;
    }

    bool exchange(
        const std::string& interface_name,
        const std::vector<uint8_t>& request,
        std::vector<uint8_t>& response,
        std::chrono::microseconds,
        std::string& failure_reason) override {
        const size_t attempt = call_counts[interface_name]++;
        std::this_thread::sleep_for(delay);
        if (failed_attempts[interface_name].count(attempt) != 0) {
            failure_reason = "Injected hardware exchange fault";
            return false;
        }

        response = request;
        if (corrupt_attempts[interface_name].count(attempt) != 0 && !response.empty()) {
            if (interface_name == "analog_io" && response.size() == 4) {
                const uint32_t millivolts = static_cast<uint32_t>(response[0]) |
                    (static_cast<uint32_t>(response[1]) << 8U) |
                    (static_cast<uint32_t>(response[2]) << 16U) |
                    (static_cast<uint32_t>(response[3]) << 24U);
                const uint32_t faulty_sample = millivolts + 500U;
                response[0] = static_cast<uint8_t>(faulty_sample & 0xFFU);
                response[1] = static_cast<uint8_t>((faulty_sample >> 8U) & 0xFFU);
                response[2] = static_cast<uint8_t>((faulty_sample >> 16U) & 0xFFU);
                response[3] = static_cast<uint8_t>((faulty_sample >> 24U) & 0xFFU);
            } else {
                response.front() ^= 0xFFU;
            }
        }
        return true;
    }
};

struct InitializedFramework {
    FCCHILTestFrameworkIntegration framework;

    explicit InitializedFramework(const std::vector<std::string>& interfaces,
                                  size_t probe_count = 5, double latency_limit_ms = 20.0) {
        FCCHILTestConfig config;
        config.enable_logging = false;
        config.enable_result_reporting = false;
        config.hardware_interfaces_to_test = interfaces;
        config.hardware_interface_probe_count = probe_count;
        config.max_hardware_interface_latency_ms = latency_limit_ms;
        EXPECT_EQ(framework.initialize(config), StatusCode::SUCCESS);
    }
};

TEST(FCCHILHardwareInterfaceTest, LateResponsesFailEvenWithMatchingData) {
    RecordProperty("requirements", "VR-FCC-03");
    InitializedFramework fixture({"can_bus"}, 2, 1.0);
    auto device = std::make_shared<MockHardwareInterfaceDevice>();
    device->delay = std::chrono::milliseconds(3);
    fixture.framework.registerHardwareInterfaceTestDevice(device);
    const auto result = fixture.framework.runHardwareInterfaceTests();
    EXPECT_FALSE(result.test_passed);
    EXPECT_GE(result.hardware_metrics.interface_latencies_ms.at("can_bus"), 1.0);
    EXPECT_EQ(result.hardware_metrics.interface_failed_probe_counts.at("can_bus"), 2U);
    EXPECT_DOUBLE_EQ(result.hardware_metrics.interface_error_rates.at("can_bus"), 1.0);
}

TEST(FCCHILHardwareInterfaceTest, InvalidRequestsCannotPassOrFabricateResults) {
    for (const auto& names : std::vector<std::vector<std::string>>{
             {}, {"unknown"}, {"arinc429", "arinc429"}}) {
        InitializedFramework fixture(names);
        fixture.framework.registerHardwareInterfaceTestDevice(
            std::make_shared<MockHardwareInterfaceDevice>());
        const auto result = fixture.framework.runHardwareInterfaceTests();
        EXPECT_FALSE(result.test_passed);
        EXPECT_FALSE(result.error_messages.empty());
    }
    for (const auto& [count, latency] : std::vector<std::pair<size_t, double>>{
             {5, 0.0}, {5, std::numeric_limits<double>::quiet_NaN()}, {0, 20.0}}) {
        InitializedFramework fixture({"analog_io"}, count, latency);
        auto device = std::make_shared<MockHardwareInterfaceDevice>();
        fixture.framework.registerHardwareInterfaceTestDevice(device);
        const auto result = fixture.framework.runHardwareInterfaceTests();
        EXPECT_FALSE(result.test_passed);
        EXPECT_TRUE(result.hardware_metrics.interface_latencies_ms.empty());
        EXPECT_TRUE(device->call_counts.empty());
    }
}

TEST(FCCHILHardwareInterfaceTest, WorkingInterfacesProduceMeasuredEvidence) {
    InitializedFramework fixture({"arinc429", "arinc664", "discrete_io", "analog_io", "can_bus"});
    auto device = std::make_shared<MockHardwareInterfaceDevice>();
    fixture.framework.registerHardwareInterfaceTestDevice(device);

    const auto results = fixture.framework.runHardwareInterfaceTests();

    EXPECT_TRUE(results.test_passed);
    EXPECT_TRUE(results.hardware_metrics.all_interfaces_operational);
    EXPECT_FALSE(results.hardware_metrics.physical_hardware);
    EXPECT_EQ(results.hardware_metrics.interface_test_results.size(), 5U);
    for (const auto& entry : results.hardware_metrics.interface_test_results) {
        EXPECT_TRUE(entry.second) << entry.first;
        EXPECT_EQ(results.hardware_metrics.interface_probe_counts.at(entry.first), 5U);
        EXPECT_EQ(results.hardware_metrics.interface_failed_probe_counts.at(entry.first), 0U);
        EXPECT_GT(results.hardware_metrics.interface_latencies_ms.at(entry.first), 0.0);
        EXPECT_LE(results.hardware_metrics.interface_max_latencies_ms.at(entry.first), 20.0);
        EXPECT_DOUBLE_EQ(results.hardware_metrics.interface_error_rates.at(entry.first), 0.0);
        EXPECT_EQ(device->call_counts.at(entry.first), 5U);
    }
}

TEST(FCCHILHardwareInterfaceTest, FaultyTransfersAndBadSamplesFailWithObservedRates) {
    InitializedFramework fixture({"arinc429", "analog_io", "can_bus"}, 4);
    auto device = std::make_shared<MockHardwareInterfaceDevice>();
    device->failed_attempts["arinc429"].insert(1);
    device->corrupt_attempts["analog_io"].insert(2);
    fixture.framework.registerHardwareInterfaceTestDevice(device);

    const auto results = fixture.framework.runHardwareInterfaceTests();

    EXPECT_FALSE(results.test_passed);
    EXPECT_FALSE(results.hardware_metrics.interface_test_results.at("arinc429"));
    EXPECT_FALSE(results.hardware_metrics.interface_test_results.at("analog_io"));
    EXPECT_TRUE(results.hardware_metrics.interface_test_results.at("can_bus"));
    EXPECT_EQ(results.hardware_metrics.interface_failed_probe_counts.at("arinc429"), 1U);
    EXPECT_EQ(results.hardware_metrics.interface_failed_probe_counts.at("analog_io"), 1U);
    EXPECT_EQ(results.hardware_metrics.interface_failed_probe_counts.at("can_bus"), 0U);
    EXPECT_DOUBLE_EQ(results.hardware_metrics.interface_error_rates.at("arinc429"), 0.25);
    EXPECT_DOUBLE_EQ(results.hardware_metrics.interface_error_rates.at("analog_io"), 0.25);
    EXPECT_DOUBLE_EQ(results.hardware_metrics.interface_error_rates.at("can_bus"), 0.0);
    EXPECT_FALSE(results.error_messages.empty());
}

TEST(FCCHILHardwareInterfaceTest, UnavailableInterfaceHasNoFabricatedMeasurements) {
    InitializedFramework fixture({"arinc664"}, 4);
    auto device = std::make_shared<MockHardwareInterfaceDevice>();
    device->unavailable_interfaces.insert("arinc664");
    fixture.framework.registerHardwareInterfaceTestDevice(device);

    const auto results = fixture.framework.runHardwareInterfaceTests();

    EXPECT_FALSE(results.test_passed);
    EXPECT_FALSE(results.hardware_metrics.interface_test_results.at("arinc664"));
    EXPECT_EQ(results.hardware_metrics.interface_probe_counts.at("arinc664"), 0U);
    EXPECT_EQ(results.hardware_metrics.interface_failed_probe_counts.at("arinc664"), 0U);
    EXPECT_EQ(results.hardware_metrics.interface_latencies_ms.count("arinc664"), 0U);
    EXPECT_EQ(results.hardware_metrics.interface_error_rates.count("arinc664"), 0U);
    EXPECT_FALSE(results.hardware_metrics.interface_failure_reasons.at("arinc664").empty());
    EXPECT_EQ(device->call_counts.count("arinc664"), 0U);
}

TEST(FCCHILHardwareInterfaceTest, MissingDeviceFailsWithoutMeasurementEvidence) {
    InitializedFramework fixture({"arinc429"}, 4);

    const auto results = fixture.framework.runHardwareInterfaceTests();

    EXPECT_FALSE(results.test_passed);
    EXPECT_FALSE(results.hardware_metrics.physical_hardware);
    EXPECT_FALSE(results.hardware_metrics.interface_test_results.at("arinc429"));
    EXPECT_EQ(results.hardware_metrics.interface_probe_counts.at("arinc429"), 0U);
    EXPECT_EQ(results.hardware_metrics.interface_latencies_ms.count("arinc429"), 0U);
    EXPECT_EQ(results.hardware_metrics.interface_error_rates.count("arinc429"), 0U);
}

} // namespace
} // namespace test
} // namespace fcc
} // namespace ap
