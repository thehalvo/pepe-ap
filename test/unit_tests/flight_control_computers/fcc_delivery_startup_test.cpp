#include "bit_scheduler.h"
#include "fcc_memory_protection_test_support.h"
#include "flight_control_computer.h"
#include "logger.h"
#include "sensor_interface.h"

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <thread>

namespace ap::test {

TEST(FCCDeliveryStartupTest, SlowInputDiagnosticsCannotBlockActuatorStatus) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-04 PR-FCC-01 VR-FCC-04");
    using namespace std::chrono_literals;
    FlightControlComputer candidate;
    auto& logger = Logger::getInstance();
    const auto check = [&](const std::string& prefix, auto action) {
        SCOPED_TRACE(prefix);
        std::promise<void> entered;
        auto started = entered.get_future();
        std::promise<void> resume;
        auto release = resume.get_future().share();
        std::atomic<unsigned> entries{0};
        const int handler = logger.addLogHandler([&](const LogMessage& message) {
            if (message.source != Subsystem::FLIGHT_CONTROL ||
                message.message.compare(0, prefix.size(), prefix) != 0) return;
            if (entries.fetch_add(1) == 0) entered.set_value();
            release.wait_for(250ms);
        }, LogLevel::DEBUG);
        std::thread writer(action);
        const bool waiting = started.wait_for(500ms) == std::future_status::ready;
        if (waiting) {
            const auto start = std::chrono::steady_clock::now();
            const auto receipt = candidate.getActuatorDelivery();
            const auto elapsed = std::chrono::steady_clock::now() - start;
            EXPECT_EQ(receipt.source, FCCActuatorSource::NONE);
            EXPECT_LT(elapsed, 20ms);
        }
        resume.set_value();
        writer.join();
        EXPECT_TRUE(logger.removeLogHandler(handler));
        EXPECT_TRUE(waiting);
        EXPECT_EQ(entries.load(), 1U);
    };
    check("Pilot inputs received", [&] { candidate.setPilotInputs(ControlCommands{}); });
    check("Pilot override state updated", [&] {
        candidate.setPilotOverrideState(true, false, 1.0);
        candidate.setPilotOverrideState(true, false, 1.0);
    });
    check("Control inputs integrated", [&] { candidate.integrateControlInputs(AircraftState{}); });
    check("Pilot input integration mode set", [&] {
        candidate.setPilotInputIntegrationMode(PilotInputIntegrationMode::AUTOPILOT_ONLY);
    });
}

TEST(FCCDeliveryStartupTest, ChecksCurrentAndRunningComputersAndEverySensorInterface) {
    RecordProperty("requirements", "FR-FCC-03 DR-FCC-05 DR-FCC-06 SR-FCC-09 VR-FCC-04");
    FlightControlComputer candidate;
    FlightControlComputer peer;
    for (auto* fcc : {&candidate, &peer}) {
        ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
        ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    }
    auto& scheduler = BITScheduler::getInstance();
    ASSERT_EQ(peer.start(), StatusCode::OK);
    ASSERT_EQ(scheduler.executeStartupChecks(candidate), BITResult::PASS);
    ASSERT_TRUE(peer.triggerManualSafeState());
    ASSERT_FALSE(peer.isHealthy());
    EXPECT_EQ(candidate.start(), StatusCode::ERROR_BIT_FAILURE);
    EXPECT_FALSE(candidate.isMemoryProtectionEnabled());
    EXPECT_EQ(candidate.getActuatorDelivery().source, FCCActuatorSource::NONE);
    ASSERT_EQ(peer.stop(), StatusCode::OK);

    // A stopped peer cannot veto startup. Its own health still fails its checks.
    EXPECT_EQ(scheduler.executeStartupChecks(candidate), BITResult::PASS);
    EXPECT_EQ(scheduler.executeStartupChecks(peer), BITResult::FAIL);

    // A registered sensor interface without data sources cannot pass BIT.
    auto unavailable = std::make_shared<SensorInterface>();
    ASSERT_FALSE(unavailable->runBuiltInTests());
    ASSERT_EQ(scheduler.registerSensorInterface(unavailable), StatusCode::OK);
    EXPECT_EQ(scheduler.executeStartupChecks(candidate), BITResult::FAIL);
    EXPECT_EQ(candidate.start(), StatusCode::ERROR_BIT_FAILURE);
    EXPECT_FALSE(candidate.isMemoryProtectionEnabled());
    EXPECT_EQ(candidate.getActuatorDelivery().source, FCCActuatorSource::NONE);
}

}
