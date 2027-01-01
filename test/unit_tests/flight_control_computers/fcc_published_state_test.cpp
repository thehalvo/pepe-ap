#include "afdm_fcc_command_interface.h"
#include "afdm_sensor_input_validator.h"
#include "application_sensor_registration.h"
#include "arinc429_sensor_input_adapter.h"
#include "arinc_429_interface.h"
#include "arinc429_ins_gps_labels.h"
#include "arinc_629_interface.h"
#include "autopilot_flight_director.h"
#include "data_fusion.h"
#include "control_surface_actuator_manager.h"
#include "cockpit_display_status_interface.h"
#include "fault_detector.h"
#include "fcc_actuator_timing.h"
#include "fcc_loop_delay_validator.h"
#include "fcc_fms_navigation_interface.h"
#include "fcc_hardware_configuration_provider.h"
#include "fcc_memory_protection_test_support.h"
#include "timing_validation.h"
#include "flight_control_computer.h"
#include "flight_envelope_protection.h"
#include "multi_fcc_hardware_architecture.h"
#include "periodic_release.h"
#include "pilot_interfaces/mode_control_panel.h"
#include "pilot_control_input_adapter.h"
#include "rtos_integration.h"
#include "sensor_interface.h"
#include "stall_protection.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <thread>
#include <utility>
#include <vector>

namespace ap::test {
namespace {
using namespace std::chrono_literals;

StatusCode sendVelocity(avionics::ARINC429Interface& bus, uint8_t label, float knots) {
    constexpr float scale = static_cast<float>(
        1.0 / ARINC429INSGPSScaling::VELOCITY_COMPONENT_SCALE_KTS);
    return bus.transmitLabel(static_cast<avionics::ARINC429Label>(label),
        avionics::ARINC429Interface::encodeFloatToARINC429(knots, scale));
}

class RuntimeFailureFusionFilter final : public DataFusionFilter {
public:
    explicit RuntimeFailureFusionFilter(unsigned successful_updates = 1)
        : successful_updates_(successful_updates) {}
    StatusCode initialize() override { return StatusCode::OK; }
    void reset() override { calls_ = 0; }
    StatusCode update(const SensorData& sensor_data) override {
        if (calls_++ >= successful_updates_) return StatusCode::ERROR_SENSOR_FAILURE;
        state_ = sensor_data.state;
        state_.timestamp = sensor_data.timestamp;
        return StatusCode::OK;
    }
    AircraftState getFilteredState() const override { return state_; }
    bool isValid() const override { return true; }

private:
    unsigned successful_updates_;
    unsigned calls_ = 0;
    AircraftState state_;
};

class StaleControlFusionFilter final : public DataFusionFilter {
public:
    StatusCode initialize() override { return StatusCode::OK; }
    void reset() override {
        calls_ = 0;
        state_ = {};
    }
    StatusCode update(const SensorData& sensor_data) override {
        state_ = sensor_data.state;
        if (calls_++ == 0) {
            state_.timestamp = sensor_data.timestamp;
        } else {
            state_.timestamp = sensor_data.timestamp - 100ms;
            state_.airspeed = 50.0;
        }
        return StatusCode::OK;
    }
    AircraftState getFilteredState() const override { return state_; }
    bool isValid() const override { return true; }

private:
    unsigned calls_ = 0;
    AircraftState state_;
};

class FCCPublishedStateTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_EQ(fusion.initialize(), StatusCode::OK);
        for (std::size_t i = 0; i < channels.size(); ++i) {
            auto& input = channels[i];
            input.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
            input.state.origin = input.origin;
            input.fusion_metadata.origin = input.origin;
            input.fusion_metadata.source_id = sources[i];
            input.fusion_metadata.contributing_sources = {sources[i]};
            input.fusion_metadata.valid = true;
            input.fusion_metadata.quality_factor = 1.0;
            input.fusion_metadata.confidence = 1.0;
            input.airspeed_valid = input.altitude_valid = input.attitude_valid = true;
            input.aoa_valid = input.rates_valid = true;
            input.airspeed_knots = input.state.airspeed = 155.0 + i;
            input.altitude_ft = input.state.altitude = 1350.0 + 5.0 * i;
            input.state.attitude.pitch = 10.0 + 0.4 * i;
            input.state.attitude.yaw = input.state.heading = input.state.track = 90.0;
            input.state.track_valid = true;
            input.attitude = input.state.attitude;
            input.aoa_deg = input.state.angle_of_attack = 3.0;
            input.state.roll_rate = 0.1 + 0.2 * i;
            input.state.vertical_speed = -420.0;
            input.state.ground_speed = 150.0;
            input.state.mach_number = 0.24;
            input.state.gear_down = true;
            input.state.sensor_validity_flags = 0x3FU;
            input.state.sensor_status.aoa_primary_sensor_id = "left_vane";
            input.state.sensor_status.aoa_secondary_sensor_id = "right_vane";
            input.state.sensor_status.aoa_primary_reading_available = true;
            input.state.sensor_status.aoa_secondary_reading_available = true;
            input.state.sensor_status.aoa_primary_deg = 2.9;
            input.state.sensor_status.aoa_secondary_deg = 3.1;
        }
    }

    void publish(std::chrono::milliseconds primary_age = 1ms, bool primary_available = true,
                 bool registered_probes = false) {
        const auto now = std::chrono::steady_clock::now();
        for (std::size_t i = 0; i < channels.size(); ++i) {
            auto& input = channels[i];
            input.timestamp = now - (i == 0 ? primary_age : 0ms);
            input.state.timestamp = input.timestamp;
            input.fusion_metadata.fusion_time = input.timestamp;
            input.state.sensor_status.aoa_primary_timestamp = input.timestamp;
            input.state.sensor_status.aoa_secondary_timestamp = input.timestamp;
            if (registered_probes) {
                auto probes = input.state.sensor_status.physicalAoAChannels();
                for (const auto& probe : probes) probe.clear();
                probes[0].sensor_id = i == 0 ? "left_vane" : "right_vane";
                probes[0].reading_available = true;
                probes[0].valid = input.aoa_valid;
                probes[0].value = input.aoa_deg;
                probes[0].quality = 1.0;
                probes[0].timestamp = input.timestamp;
                input.state.sensor_status.updateAggregateStatus();
            }
        }
        const auto status = fusion.updateWithIndependentSources({
            {sources[0], channels[0], primary_available, registered_probes ? "left_vane" : ""},
            {sources[1], channels[1], true, registered_probes ? "right_vane" : ""}});
        ASSERT_EQ(status, StatusCode::OK)
            << "Last publication " << publication.state.timestamp.time_since_epoch().count()
            << " primary " << channels[0].timestamp.time_since_epoch().count()
            << " secondary " << channels[1].timestamp.time_since_epoch().count()
            << " primary interval in microseconds "
            << std::chrono::duration_cast<std::chrono::microseconds>(
                   channels[0].timestamp - publication.state.timestamp).count();
        const auto latest = fusion.getLatestPublishedState();
        ASSERT_TRUE(latest);
        publication = *latest;
    }

    void configureArchitecture(FlightControlComputer& fcc) {
        auto provider = createSimulationFCCHardwareConfigurationProvider();
        ASSERT_TRUE(provider);
        std::vector<FCCHardwareConfig> configs;
        ASSERT_EQ(provider->createChannels(config, 50.0, sources, configs), StatusCode::OK);
        architecture = std::make_shared<MultiFCCHardwareArchitecture>(
            2, FCCHardwareExecutionMode::SIMULATION);
        ASSERT_EQ(architecture->initialize(configs), StatusCode::OK);
        ASSERT_EQ(fcc.setMultiFCCHardwareArchitecture(architecture), StatusCode::OK);
    }

    void startBuses(avionics::ARINC429SensorInputAdapter& adapter,
                    std::vector<std::shared_ptr<avionics::ARINC429Interface>>& buses) {
        for (const auto& source : sources) {
            avionics::ARINC429Interface::Config bus_config;
            bus_config.data_rate = avionics::ARINC429DataRate::HIGH_SPEED;
            bus_config.port_name = source;
            auto bus = std::make_shared<avionics::ARINC429Interface>(bus_config);
            ASSERT_EQ(bus->initialize(), StatusCode::OK);
            ASSERT_TRUE(bus->usesSimulationBackend());
            ASSERT_EQ(adapter.connectARINC429Interface(source, bus), StatusCode::OK);
            buses.push_back(bus);
        }
        ASSERT_EQ(adapter.startReception(), StatusCode::OK);
    }

    AircraftConfiguration config;
    DataFusionManager fusion;
    const std::vector<std::string> sources{"primary_bus", "secondary_bus"};
    std::vector<SensorData> channels = std::vector<SensorData>(2);
    AircraftStatePublication publication;
    std::shared_ptr<MultiFCCHardwareArchitecture> architecture;
};

class DeliveryProtection final : public StandardFEP {
public:
    explicit DeliveryProtection(const AircraftConfiguration& config) : StandardFEP(config) {}

    StatusCode update(const AircraftState& state) override {
        if (hold_update.load()) {
            entered = std::chrono::steady_clock::now();
            blocked = true;
            if (timed_stall) {
                timed_stall(entered);
                hold_update = false;
            } else {
                while (hold_update.load() && std::chrono::steady_clock::now() < entered + 500ms) {
                    std::this_thread::sleep_for(1ms);
                }
            }
            blocked = false;
        }
        if (fail_update.load()) {
            ++failed_updates;
            return StatusCode::ERROR_SENSOR_FAILURE;
        }
        airspeed = state.airspeed;
        return StatusCode::OK;
    }

    ControlCommands protectCommands(const ControlCommands& request) override {
        ++applications;
        auto protected_commands = request;
        if (nonfinite.load()) {
            protected_commands.elevator = std::numeric_limits<double>::quiet_NaN();
        } else if (airspeed < 50.0) {
            protected_commands.elevator = -0.25;
            ++low_speed_applications;
        }
        return protected_commands;
    }

    std::atomic<bool> fail_update{false};
    std::atomic<bool> nonfinite{false};
    std::function<void(TimePoint)> timed_stall;
    std::atomic<bool> hold_update{false};
    std::atomic<bool> blocked{false};
    TimePoint entered{};
    std::atomic<unsigned> failed_updates{0};
    std::atomic<unsigned> applications{0};
    std::atomic<unsigned> low_speed_applications{0};

private:
    Knots airspeed = 0.0;
};

class FCCDeliveryTest : public FCCPublishedStateTest, public ::testing::WithParamInterface<bool> {
protected:
    void SetUp() override {
        ASSERT_NO_FATAL_FAILURE(FCCPublishedStateTest::SetUp());
        if (GetParam()) {
            ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
            ASSERT_EQ(architecture->startAll(), StatusCode::OK);
        }
        ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
        SafeStateBehavior behavior;
        behavior.min_stable_time_for_recovery = 60.0;
        behavior.commands.elevator_deg = 3.0;
        fcc.configureSafeStateBehavior(behavior);
        fcc.setFEP(protection);
        ASSERT_EQ(fcc.initialize(), StatusCode::OK);
        ASSERT_EQ(fcc.setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
        fcc.setTargets(1352.0, 115.0);
        actuators = fcc.getControlSurfaceActuatorManager();
        ASSERT_NE(actuators, nullptr);
    }

    void TearDown() override {
        protection->hold_update = false;
        EXPECT_EQ(fcc.stop(), StatusCode::OK);
        if (architecture) EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
    }

    void submit() {
        ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }

    void start() {
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_EQ(fcc.start(), StatusCode::OK);
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
        EXPECT_TRUE(std::isfinite(fcc.getInputToOutputLatency()));
        EXPECT_TRUE(fcc.validateLatencyRequirement());
    }

    void verifyDeliveryTiming(bool compliant) {
        const auto delay = std::chrono::duration<double, std::milli>(
            last.accepted_at - last.sample_time).count();
        EXPECT_NEAR(fcc.getInputToOutputLatency(), delay, 0.001);
        EXPECT_EQ(fcc.validateLatencyRequirement(), compliant);

        // The timing record is published after the actuator receipt and safety events.
        auto timing = FCCTimingValidation::getLatestBreakdown();
        const auto deadline = std::chrono::steady_clock::now() + 5ms;
        while ((!timing.loopDelayMeasured || timing.sensorInputTime != last.sample_time ||
                std::abs(timing.totalLoopDelay - delay) > 0.001) &&
               std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(100us);
            timing = FCCTimingValidation::getLatestBreakdown();
        }
        EXPECT_TRUE(timing.loopDelayMeasured);
        EXPECT_EQ(timing.sensorInputTime, last.sample_time);
        EXPECT_NEAR(timing.totalLoopDelay, delay, 0.001);
        EXPECT_EQ(timing.loopDelayCompliant, compliant);
    }

    void awaitFrame(FCCActuatorSource source, uint32_t mask, bool refresh = true,
                    TimePoint required_sample = {}) {
        const auto deadline = std::chrono::steady_clock::now() + 200ms;
        auto next_input = std::chrono::steady_clock::now() + 15ms;
        FCCActuatorDelivery frame;
        TimePoint observed_command{};
        uint64_t superseded_cycle = 0;
        do {
            frame = fcc.getActuatorDelivery();
            if (frame.cycle_id > std::max(last.cycle_id, superseded_cycle) &&
                frame.source == source && frame.channel_mask == mask &&
                (required_sample == TimePoint{} || frame.sample_time == required_sample)) {
                auto batch = actuators->getCurrentCommands();
                ASSERT_EQ(batch.size(), 10U) << "FCC cycle " << frame.cycle_id;
                observed_command = batch.front().command.timestamp;
                for (const auto& path : batch) {
                    ASSERT_EQ(path.command.timestamp, observed_command)
                        << "Mixed actuator frame on " << path.actuator_id
                        << " in FCC cycle " << frame.cycle_id
                        << " first path " << observed_command.time_since_epoch().count()
                        << " observed " << path.command.timestamp.time_since_epoch().count();
                }
                ASSERT_GE(observed_command, frame.command_time)
                    << "Driver snapshot predates accepted cycle " << frame.cycle_id
                    << " by " << (frame.command_time - observed_command).count() << " clock ticks";
                if (observed_command > frame.command_time) {
                    // The next frame reached every driver between the two reads.
                    // Require its own receipt before considering it for verification.
                    superseded_cycle = frame.cycle_id;
                    continue;
                }
                EXPECT_GT(frame.accepted_at, last.accepted_at);
                EXPECT_GT(frame.command_time, last.command_time);
                EXPECT_LE(frame.command_time, frame.accepted_at);
                if (source == FCCActuatorSource::CHANNEL_VOTE) {
                    EXPECT_GT(frame.input_sequence, last.input_sequence);
                    EXPECT_LE(frame.sample_time, frame.accepted_at);
                    EXPECT_LT(frame.accepted_at - frame.sample_time, FlightControlComputer::maximum_publication_age);
                    EXPECT_TRUE(fcc.getAutopilotCommands().valid);
                } else {
                    EXPECT_EQ(frame.input_sequence, 0U);
                    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
                }
                accepted_paths = std::move(batch);
                last = frame;
                return;
            }
            if (refresh && std::chrono::steady_clock::now() >= next_input) {
                ASSERT_NO_FATAL_FAILURE(submit());
                next_input = std::chrono::steady_clock::now() + 20ms;
            }
            std::this_thread::sleep_for(1ms);
        } while (std::chrono::steady_clock::now() < deadline);
        FCCSafetyEvent event;
        while (fcc.tryReadSafetyEvent(event)) {
            if (event.code == FCCSafetyEventCode::ACTUATOR_DEADLINE_TRANSFER) {
                std::cerr << "FCC transfer cycle " << event.cycle_id
                          << " timer elapsed ms " << event.value
                          << " delivery elapsed ms " << event.auxiliary_value << std::endl;
            } else if (event.code == FCCSafetyEventCode::CYCLE_TIME_VIOLATION) {
                std::cerr << "FCC overrun cycle " << event.cycle_id
                          << " elapsed ms " << event.value << std::endl;
            }
        }
        const auto watchdog = fcc.getWatchdogStatus();
        FAIL() << "Expected source " << static_cast<int>(source) << " mask " << mask
               << " after cycle " << last.cycle_id << " observed source " << static_cast<int>(frame.source)
               << " mask " << frame.channel_mask << " cycle " << frame.cycle_id
               << " superseded cycle " << superseded_cycle
               << " driver time " << observed_command.time_since_epoch().count()
               << " accepted command time " << frame.command_time.time_since_epoch().count()
               << " required sample " << required_sample.time_since_epoch().count()
               << " received sample " << frame.sample_time.time_since_epoch().count()
               << " safe state condition " << static_cast<int>(fcc.getSafeStateEntryCondition())
               << " overruns " << fcc.getExecutionBudgetOverrunCount()
               << " watchdog kicks " << watchdog.kick_count
               << " missed deadlines " << watchdog.missed_deadline_count;
    }

    void verifyLinks() {
        const auto& batch = accepted_paths;
        ASSERT_EQ(batch.size(), 10U);
        std::map<ControlSurfaceType, unsigned> links;
        std::map<ControlSurfaceType, std::pair<uint32_t, uint32_t>> channel_numbers;
        for (const auto& output : batch) {
            EXPECT_TRUE(output.command_valid) << output.actuator_id;
            EXPECT_EQ(output.command.timestamp, last.command_time);
            EXPECT_TRUE(output.actuator_healthy) << output.actuator_id;
            EXPECT_TRUE(std::isfinite(output.command.position));
            auto& previous = positions[output.actuator_id];
            if (previous.timestamp != TimePoint{} && previous_frame) {
                EXPECT_GT(output.command.timestamp, previous.timestamp);
                EXPECT_LE(std::abs(output.command.position - previous.position), 2.0);
            }
            previous = output.command;
            links[output.surface_type] |= output.redundant_path ? 2U : 1U;
            EXPECT_EQ(output.bus_device, output.redundant_path
                ? "FCC_SECONDARY_CONTROL_SURFACE_BUS" : "FCC_PRIMARY_CONTROL_SURFACE_BUS");
            auto& pair = channel_numbers[output.surface_type];
            (output.redundant_path ? pair.second : pair.first) = output.channel_number;
        }
        EXPECT_EQ(links.size(), 5U);
        for (const auto& entry : links) EXPECT_EQ(entry.second, 3U);
        for (const auto& entry : channel_numbers) {
            EXPECT_NE(entry.second.first, 0U);
            EXPECT_NE(entry.second.second, 0U);
            EXPECT_NE(entry.second.first, entry.second.second);
        }
        previous_frame = true;
    }

    void failChannel(int channel) {
        if (architecture) {
            ASSERT_EQ(architecture->getInstance(channel)->stop(), StatusCode::OK);
        } else {
            fcc.getRedundancyManager()->reportChannelFailure(channel, "Delivery test");
        }
    }

    // End the stall on the blocked thread. Polling for another thread to
    // release it can turn a cycle overrun into an unrelated watchdog timeout.
    void timedStall(TimePoint entered) {
        waitForPeriodicRelease(entered + 24ms);
        stalled_cycle = fcc.getActuatorDelivery().cycle_id;
        stalled_sends = actuators->getTimingMetrics().at("total_commands_sent");
    }

    std::atomic<uint64_t> stalled_cycle{0};
    std::atomic<double> stalled_sends{0};

    void holdProtection() {
        const auto previous = last;
        const auto sends = actuators->getTimingMetrics().at("total_commands_sent");
        ASSERT_NO_FATAL_FAILURE(verifyLinks());
        protection->hold_update = true;
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, false));
        ASSERT_TRUE(protection->blocked.load());
        EXPECT_EQ(last.cycle_id, previous.cycle_id + 1U);
        EXPECT_GT(last.accepted_at, protection->entered);
        EXPECT_LT(last.accepted_at, protection->entered + 20ms);
        EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::TIMING_VIOLATION);
        EXPECT_FALSE(fcc.getControlCommands().valid);
        EXPECT_FALSE(fcc.isHealthy());
        EXPECT_FALSE(fcc.attemptSafeStateRecovery());
        EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends + 10.0);
        ASSERT_NO_FATAL_FAILURE(verifyLinks());
    }

    FlightControlComputer fcc{config};
    std::shared_ptr<DeliveryProtection> protection = std::make_shared<DeliveryProtection>(config);
    ControlSurfaceActuatorManager* actuators = nullptr;
    FCCActuatorDelivery last;
    std::vector<ExtendedActuatorCommand> accepted_paths;
    std::map<std::string, ActuatorCommand> positions;
    bool previous_frame = false;
};

TEST_P(FCCDeliveryTest, SurvivingVoteReachesEveryLinkUntilBothChannelsFail) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 IR-FCC-05 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    const auto first_sample = last.sample_time;
    const auto first_latency = fcc.getInputToOutputLatency();
    std::this_thread::sleep_for(1ms);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false));
    EXPECT_EQ(last.sample_time, first_sample);
    EXPECT_GT(fcc.getInputToOutputLatency(), first_latency + 5.0);
    verifyDeliveryTiming(true);
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    const auto first_aileron = fcc.getAutopilotCommands().aileron;
    ASSERT_NO_FATAL_FAILURE(failChannel(0));
    fcc.setTargets(1352.0, 65.0);
    const auto before = last;
    for (int i = 0; i < 25; ++i) {
        const auto previous = last;
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 2U));
        EXPECT_EQ(last.cycle_id, previous.cycle_id + 1);
        EXPECT_EQ(last.input_sequence, previous.input_sequence + 1);
        ASSERT_NO_FATAL_FAILURE(verifyLinks());
        ASSERT_FALSE(fcc.isInSafeState());
    }
    EXPECT_LT(first_aileron * fcc.getAutopilotCommands().aileron, 0.0);
    EXPECT_EQ(last.cycle_id - before.cycle_id, 25U);
    EXPECT_EQ(fcc.getExecutionBudgetOverrunCount(), 0U);
    EXPECT_GT(actuators->getFailoverTransientMetrics().failover_events, 0U);
    ASSERT_NO_FATAL_FAILURE(failChannel(1));
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    EXPECT_EQ(fcc.getSafeStatePhase(), SafeStatePhase::CREW_ALERTED);
    EXPECT_FALSE(fcc.isHealthy());
}

TEST_P(FCCDeliveryTest, RepeatedDeliveryLatencyRecordsAndRecoversAtTheLimit) {
    RecordProperty("requirements", "PR-FCC-02 CR-PT-01 CR-PT-02 CR-PT-05");
    ASSERT_NO_FATAL_FAILURE(start());
    constexpr Milliseconds delay_limit = FCCLoopDelayValidator::MAX_LOOP_DELAY_REQUIREMENT;

    for (int crossing = 0; crossing < 2; ++crossing) {
        SCOPED_TRACE(crossing);
        if (crossing != 0) {
            // Aim for 45 ms at the second release, allowing for time spent observing the first.
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - last.accepted_at);
            ASSERT_NO_FATAL_FAILURE(publish(5ms + elapsed, true, true));
            ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
            ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false,
                                               publication.state.oldest_contributing_sample));
        }
        verifyDeliveryTiming(true);
        const auto sample = last.sample_time;
        do {
            const auto age = std::chrono::duration<double, std::milli>(last.accepted_at - sample);
            SCOPED_TRACE(::testing::Message() << "Awaiting repeat after cycle " << last.cycle_id
                << " with input age " << age.count() << " ms");
            ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false, sample));
        } while (last.accepted_at - sample <= std::chrono::duration<double, std::milli>(delay_limit));

        ASSERT_LT(last.accepted_at - sample, FlightControlComputer::maximum_publication_age);
        verifyDeliveryTiming(false);

        FCCSafetyEvent event;
        size_t over_limit_events = 0;
        while (fcc.tryReadSafetyEvent(event)) {
            if (event.code != FCCSafetyEventCode::INPUT_OUTPUT_LATENCY_LIMIT_EXCEEDED) continue;
            ++over_limit_events;
            EXPECT_EQ(event.cycle_id, static_cast<uint32_t>(last.cycle_id));
            const auto delay = std::chrono::duration<double, std::milli>(last.accepted_at - sample);
            EXPECT_NEAR(event.value, delay.count(), 0.001);
            EXPECT_DOUBLE_EQ(event.auxiliary_value, delay_limit);
        }
        EXPECT_EQ(over_limit_events, 1U);
    }
}

TEST_P(FCCDeliveryTest, FusedDeliveryLatencyUsesOldestContributingSample) {
    RecordProperty("requirements", "PR-FCC-02 VR-FCC-03");
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    const auto oldest_sample = publication.state.oldest_contributing_sample;
    ASSERT_NE(oldest_sample, TimePoint{});
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false,
                                       oldest_sample));

    ASSERT_EQ(last.sample_time, oldest_sample);
    EXPECT_NE(last.actuator_path_mask, 0U);
    const double expected_latency = std::chrono::duration<double, std::milli>(
        last.accepted_at - oldest_sample).count();
    EXPECT_NEAR(fcc.getInputToOutputLatency(), expected_latency, 0.001);
    EXPECT_LE(fcc.getInputToOutputLatency(), 40.0);
}

TEST(HardwareVoterHealthTest, HardwareCandidatesDoNotPublishRecoveryBeforeTheVote) {
    RecordProperty("requirements", "SR-FCC-05 SR-FCC-09");
    FCCSafeStateMonitor monitor;
    ASSERT_EQ(monitor.initialize(2), StatusCode::OK);
    EXPECT_EQ(monitor.assessHardwareChannels(3U, 3U), 0U);
    EXPECT_EQ(monitor.checkEntryConditions(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);

    EXPECT_EQ(monitor.assessHardwareChannels(3U, std::nullopt), 3U);
    EXPECT_EQ(monitor.getFailedChannelCount(), 2);
    monitor.updateExternalPartitionHealth(7U, 0, false, "Primary partition lost");
    EXPECT_EQ(monitor.assessHardwareChannels(3U, 0U), 2U);
    EXPECT_EQ(monitor.getFailedChannelCount(), 1);
    EXPECT_EQ(monitor.assessHardwareChannels(1U, std::nullopt), 0U);
    EXPECT_EQ(monitor.checkEntryConditions(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);

    monitor.updateExternalPartitionHealth(7U, 0, true, "");
    EXPECT_EQ(monitor.assessHardwareChannels(3U, 0U), 3U);
    EXPECT_EQ(monitor.getFailedChannelCount(), 0);
}

class FCCHardwareDeliveryTest : public FCCDeliveryTest {};
INSTANTIATE_TEST_SUITE_P(Hardware, FCCHardwareDeliveryTest, ::testing::Values(true));

TEST_P(FCCHardwareDeliveryTest, ActiveVoterLossEntersSafeStateWhileBoardsRemainHealthy) {
    RecordProperty("requirements", "SR-FCC-09 VR-FCC-04");

    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_NE(architecture, nullptr);
    ASSERT_EQ(architecture->getHealthyChannelMask(), 3U);
    ASSERT_TRUE(architecture->getInstance(0)->isHardwareHealthy());
    ASSERT_TRUE(architecture->getInstance(1)->isHardwareHealthy());

    ASSERT_EQ(architecture->getInstance(0)->executeHardwareBIT(), BITResult::PASS);
    ASSERT_EQ(architecture->getInstance(1)->executeHardwareBIT(), BITResult::PASS);
    ASSERT_EQ(architecture->getChannelSync()->stopSync(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, false));

    EXPECT_TRUE(architecture->getInstance(0)->isHardwareHealthy());
    EXPECT_TRUE(architecture->getInstance(1)->isHardwareHealthy());
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);

    auto* monitor = fcc.getSafeStateMonitor();
    ASSERT_NE(monitor, nullptr);
    EXPECT_EQ(monitor->getFailedChannelCount(), 2);
    EXPECT_EQ(monitor->checkEntryConditions(),
              SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    EXPECT_EQ(fcc.getSafeStateEntryCondition(),
              SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);

    ASSERT_EQ(architecture->getChannelSync()->startSync(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(monitor->getFailedChannelCount(), 0);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 3U);
}

TEST_P(FCCDeliveryTest, SelectedChannelAuthorityControlsDispatchAndHealth) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 IR-FCC-05 SR-FCC-05 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    auto* manager = fcc.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    manager->reportChannelFailure(0, "Independent manager disagreement");
    manager->reportChannelFailure(1, "Independent manager disagreement");
    EXPECT_FALSE(manager->isNormal());

    if (!GetParam()) {
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
        EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
        EXPECT_FALSE(fcc.isHealthy());
        EXPECT_TRUE(fcc.isInSafeState());
        return;
    }

    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_TRUE(fcc.isHealthy());

    protection->fail_update = true;
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_GT(protection->failed_updates.load(), 0U);
    EXPECT_TRUE(fcc.isHealthy());
    EXPECT_FALSE(fcc.isInSafeState());
    protection->fail_update = false;
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_FALSE(manager->isNormal());

    ASSERT_NO_FATAL_FAILURE(failChannel(0));
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 2U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_TRUE(fcc.isHealthy());
    ASSERT_NO_FATAL_FAILURE(verifyLinks());

    ASSERT_NO_FATAL_FAILURE(failChannel(1));
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
    EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::MULTIPLE_CHANNEL_FAILURE);
    EXPECT_FALSE(fcc.isHealthy());
    EXPECT_FALSE(manager->isNormal());
}

TEST_P(FCCDeliveryTest, FailoverIdentityFollowsTheConfiguredVoter) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 SR-FCC-07 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    auto* manager = fcc.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    const auto failover_events = actuators->getFailoverTransientMetrics().failover_events;

    ASSERT_TRUE(manager->forceChannelFailover(0, 1));
    EXPECT_EQ(manager->getFailoverCount(), 1);
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    ASSERT_NO_FATAL_FAILURE(verifyLinks());

    const auto events_after_vote =
        actuators->getFailoverTransientMetrics().failover_events;
    if (GetParam()) {
        EXPECT_EQ(events_after_vote, failover_events);
    } else {
        EXPECT_GT(events_after_vote, failover_events);
    }
}

TEST_P(FCCDeliveryTest, TransientSourceLossUsesAcceptedMask) {
    RecordProperty("requirements", "CR-SYS-05 FR-FCC-03 IR-FCC-02 SR-FCC-05 SR-FCC-07 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    auto* manager = fcc.getRedundancyManager();
    ASSERT_NE(manager, nullptr);
    const int manager_failover_count = manager->getFailoverCount();
    const auto initial_events =
        actuators->getFailoverTransientMetrics().failover_events;

    ASSERT_NO_FATAL_FAILURE(publish(1ms, false, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 2U, false));
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    EXPECT_EQ(manager->getFailoverCount(), manager_failover_count);
    auto* monitor = fcc.getSafeStateMonitor();
    ASSERT_NE(monitor, nullptr);
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(monitor->getFailedChannelCount(), 1);
    if (GetParam()) {
        EXPECT_TRUE(architecture->getInstance(0)->isHardwareHealthy());
        EXPECT_TRUE(architecture->getInstance(1)->isHardwareHealthy());
    }
    const auto single_channel_events =
        actuators->getFailoverTransientMetrics().failover_events;
    EXPECT_GT(single_channel_events, initial_events);

    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false));
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    EXPECT_EQ(manager->getFailoverCount(), manager_failover_count);
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(monitor->getFailedChannelCount(), 0);
    const auto recovered_events =
        actuators->getFailoverTransientMetrics().failover_events;
    EXPECT_EQ(manager->getDeadlineEnforcer().getStatistics().total_failovers, 0U);
    EXPECT_GT(recovered_events, single_channel_events);
}

TEST_P(FCCDeliveryTest, FailedFEPUpdateKeepsTheChannelVoteAndRecoversProtection) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-07 IR-FCC-02 IR-FEP-02 PR-FCC-02 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    const auto applications = protection->applications.load();
    protection->fail_update = true;
    for (unsigned i = 0; i < 6; ++i) {
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
        ASSERT_NO_FATAL_FAILURE(verifyLinks());
        EXPECT_TRUE(fcc.isHealthy());
        EXPECT_FALSE(fcc.isInSafeState());
        EXPECT_EQ(fcc.getMode(), AutopilotMode::HEADING_HOLD);
    }
    EXPECT_EQ(protection->applications.load(), applications);
    EXPECT_GE(protection->failed_updates.load(), 6U);
    protection->fail_update = false;
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_GT(protection->applications.load(), applications);
    EXPECT_TRUE(std::isfinite(fcc.getInputToOutputLatency()));
    EXPECT_TRUE(fcc.validateLatencyRequirement());
}

TEST(FCCActuatorTimingTest, ControlAllocationStartsAfterSensorAndHealthProcessing) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 DR-FCC-04 CR-PT-01");
    const auto release = TimePoint{} + 100ms;
    const auto initial = fcc_actuator_timing::initialDeadline(release, release + 20ms);
    EXPECT_EQ(initial, release + 15ms);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release), release + 8ms);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release + 4ms), release + 12ms);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release + 7ms), initial);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release + 12ms), initial);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release + 21ms), initial);
}

TEST(FCCActuatorTimingTest, NeitherPhaseCanExtendAnEarlierWatchdogDeadline) {
    RecordProperty("requirements", "PR-FCC-01 SR-FCC-08 SR-FCC-09 VR-FCC-04");
    const auto release = TimePoint{} + 100ms;
    const auto initial = fcc_actuator_timing::initialDeadline(release, release + 10ms);
    EXPECT_EQ(initial, release + 9ms);
    EXPECT_EQ(fcc_actuator_timing::controlDeadline(initial, release + 2ms), initial);
    EXPECT_EQ(fcc_actuator_timing::initialDeadline(release, release + 1ms), release);
    EXPECT_EQ(fcc_actuator_timing::initialDeadline(release, release), release);
    EXPECT_EQ(fcc_actuator_timing::initialDeadline(release, TimePoint{}), release);
}

TEST(FCCActuatorTimingTest, ProcessorAndBoardDeadlinesKeepTheirAllocatedReserves) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    const auto release = TimePoint{} + 100ms;
    const auto full_control = release + 8ms;
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(full_control, release), release + 5ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(full_control, release), release + 3ms);

    const auto earlier_control = release + 6ms;
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(earlier_control, release), release + 3ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(earlier_control, release), release + 3ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(earlier_control, release + 3ms), release + 4ms);

    EXPECT_EQ(fcc_actuator_timing::processorDeadline(TimePoint::max(), release), release + 5ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(TimePoint::max(), release), release + 3ms);
}

TEST(FCCActuatorTimingTest, ProcessorAndBoardDeadlinesHandleExpiredAndTruncatedBudgets) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    const auto release = TimePoint{} + 100ms;
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(release - 1ms, release), release);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(release - 1ms, release), release);
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(release + 2ms, release), release);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(release + 1ms, release), release);

    const auto truncated_control = release + 7500us;
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(truncated_control, release), release + 4500us);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(truncated_control, release), release + 3ms);
}

TEST(FCCActuatorTimingTest, ProcessorAndBoardDeadlinesStayWithinTimePointLimits) {
    RecordProperty("requirements", "PR-FCC-01 PR-FCC-02 SR-FCC-05 SR-FCC-06 SR-FCC-08");
    const auto earliest = TimePoint::min();
    const auto latest = TimePoint::max();
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(latest, earliest), earliest + 5ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(latest, earliest), earliest + 3ms);
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(earliest, earliest), earliest);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(earliest, earliest), earliest);
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(latest, latest), latest);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(latest, latest), latest);
    EXPECT_EQ(fcc_actuator_timing::processorDeadline(latest, latest - 1ms), latest - 1ms);
    EXPECT_EQ(fcc_actuator_timing::boardDeadline(latest, latest - 1ms), latest - 1ms);
}

TEST_P(FCCDeliveryTest, DeadlineTransfersOnceBeforeBlockedProtectionReturns) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 IR-FCC-02 SR-FCC-07 SR-FCC-09 VR-FCC-04");
    protection->timed_stall = [this](TimePoint entered) { timedStall(entered); };
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_NO_FATAL_FAILURE(holdProtection());
    const auto safe = last;
    const auto sends = actuators->getTimingMetrics().at("total_commands_sent");
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
    EXPECT_EQ(stalled_cycle.load(), safe.cycle_id);
    EXPECT_EQ(stalled_sends.load(), sends);
    EXPECT_EQ(last.cycle_id, safe.cycle_id + 1U);
    EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends + 10.0);
    EXPECT_GT(fcc.getExecutionBudgetOverrunCount(), 0U);
    EXPECT_EQ(fcc.getSafeStatePhase(), SafeStatePhase::CREW_ALERTED);
    FCCSafetyEvent event;
    unsigned transfers = 0;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code != FCCSafetyEventCode::ACTUATOR_DEADLINE_TRANSFER) continue;
        ++transfers;
        EXPECT_EQ(event.cycle_id, safe.cycle_id);
        EXPECT_GT(event.value, 0.0);
        EXPECT_GE(event.auxiliary_value, event.value);
        EXPECT_LT(event.auxiliary_value, 20.0);
    }
    EXPECT_EQ(transfers, 1U);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_GT(last.sample_time, safe.accepted_at);
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
}

TEST_P(FCCDeliveryTest, DeadlineTransfersBeforeBlockedNavigationReturns) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 IR-FCC-02 IR-FCC-06 SR-FCC-07 VR-FCC-04");
    struct NavigationDelay {
        std::atomic<bool> hold{false};
        std::atomic<bool> blocked{false};
        TimePoint entered{};
    };
    auto delay = std::make_shared<NavigationDelay>();
    auto navigation = std::make_shared<FCCFMSNavigationInterface>();
    ASSERT_EQ(navigation->initialize(), StatusCode::OK);
    navigation->registerDataUpdateCallback([this, delay](FCCFMSDataStatus) {
        if (!delay->hold.exchange(false)) return;
        delay->entered = std::chrono::steady_clock::now();
        delay->blocked = true;
        timedStall(delay->entered);
        delay->blocked = false;
    });
    fcc.setFMSNavigationInterface(navigation);
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    const auto previous = last;
    const auto sends = actuators->getTimingMetrics().at("total_commands_sent");
    delay->hold = true;
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, false));
    ASSERT_TRUE(delay->blocked.load());
    EXPECT_EQ(last.cycle_id, previous.cycle_id + 1U);
    EXPECT_GT(last.command_time, delay->entered);
    EXPECT_LT(last.accepted_at, delay->entered + 20ms);
    EXPECT_LT(last.accepted_at, previous.accepted_at + 40ms);
    EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::TIMING_VIOLATION);
    EXPECT_FALSE(fcc.getControlCommands().valid);
    EXPECT_FALSE(fcc.isHealthy());
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
    EXPECT_EQ(stalled_cycle.load(), previous.cycle_id + 1U);
    EXPECT_EQ(stalled_sends.load(), sends + 10.0);
    EXPECT_EQ(last.cycle_id, previous.cycle_id + 2U);
    EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends + 20.0);
    EXPECT_GT(fcc.getExecutionBudgetOverrunCount(), 0U);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getMode(), AutopilotMode::NONE);
}

TEST_P(FCCDeliveryTest, BlockedProtectionCannotResumeAfterWatchdog) {
    RecordProperty("requirements", "FR-FCC-03 PR-FCC-01 SR-FCC-08 SR-FCC-09 VR-FCC-04");
    auto watchdog = std::make_shared<SoftwareWatchdogMonitor>();
    fcc.setWatchdogMonitor(watchdog);
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_NO_FATAL_FAILURE(holdProtection());
    const auto sends = actuators->getTimingMetrics().at("total_commands_sent");
    const auto limit = std::chrono::steady_clock::now() + 100ms;
    while (fcc.getActuatorDelivery().source != FCCActuatorSource::NONE &&
           std::chrono::steady_clock::now() < limit) {
        std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(watchdog->wasDeadlineMissed());
    EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    protection->hold_update = false;
    for (int i = 0; i < 4; ++i) {
        ASSERT_NO_FATAL_FAILURE(submit());
        std::this_thread::sleep_for(20ms);
        EXPECT_FALSE(fcc.getControlCommands().valid);
        EXPECT_FALSE(fcc.getAutopilotCommands().valid);
        EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    }
    EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends);
    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getSafeStatePhase(), SafeStatePhase::CREW_ALERTED);
}

TEST_P(FCCDeliveryTest, ShutdownDisarmsPendingReleaseBeforeRestart) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 PR-FCC-02 SR-FCC-08 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    protection->hold_update = true;
    ASSERT_NO_FATAL_FAILURE(submit());
    const auto limit = std::chrono::steady_clock::now() + 100ms;
    while (!protection->blocked && std::chrono::steady_clock::now() < limit) {
        std::this_thread::sleep_for(1ms);
    }
    ASSERT_TRUE(protection->blocked);
    const auto sends = actuators->getTimingMetrics().at("total_commands_sent");
    std::thread release([source = protection] {
        std::this_thread::sleep_for(40ms);
        source->hold_update = false;
    });
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    release.join();
    EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    EXPECT_TRUE(std::isnan(fcc.getInputToOutputLatency()));
    EXPECT_FALSE(fcc.validateLatencyRequirement());
    EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends);
    last = {};
    ASSERT_NO_FATAL_FAILURE(start());
    EXPECT_EQ(last.cycle_id, 1U);
    EXPECT_EQ(actuators->getTimingMetrics().at("total_commands_sent"), sends + 10.0);
    EXPECT_FALSE(fcc.isInSafeState());
}

TEST_P(FCCDeliveryTest, NonfiniteProtectionOutputCannotEstablishAuthority) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-07 IR-FEP-02 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    protection->nonfinite = true;
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    EXPECT_TRUE(fcc.isHealthy());
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_EQ(fcc.getMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(fcc.getControlCommands().valid);
    FCCSafetyEvent event;
    bool rejection_recorded = false;
    while (fcc.tryReadSafetyEvent(event)) {
        rejection_recorded = rejection_recorded ||
            event.code == FCCSafetyEventCode::PROTECTION_COMMAND_REJECTED;
    }
    EXPECT_TRUE(rejection_recorded);
}

TEST_P(FCCDeliveryTest, CriticalAirspeedKeepsTheCurrentProtectionAndVote) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-02 IR-FCC-02 FR-FEP-01 FR-FEP-05 VR-FCC-04");
    for (auto& input : channels) input.airspeed_knots = input.state.airspeed = 51.44;
    ASSERT_NO_FATAL_FAILURE(start());
    for (int i = 1; i <= 18; ++i) {
        std::this_thread::sleep_until(channels[1].timestamp + 20ms);
        for (auto& input : channels) input.airspeed_knots = input.state.airspeed = 51.44 - 0.16 * i;
        ASSERT_NO_FATAL_FAILURE(submit());
        ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U, false,
                                            publication.state.oldest_contributing_sample));
        ASSERT_NO_FATAL_FAILURE(verifyLinks());
    }
    EXPECT_GT(protection->low_speed_applications.load(), 0U);
    EXPECT_DOUBLE_EQ(fcc.getControlCommands().elevator, -0.25);
    EXPECT_FALSE(fcc.isInSafeState());
    FCCSafetyEvent event;
    bool observed_critical = false;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code == FCCSafetyEventCode::FAULT_DETECTED &&
            event.value == static_cast<double>(FaultSeverity::CRITICAL)) {
            observed_critical = true;
        }
    }
    EXPECT_TRUE(observed_critical);
}

TEST_P(FCCDeliveryTest, ExpiryAndRejectedPublicationsCannotRefreshOutput) {
    RecordProperty("requirements", "FR-FCC-03 FR-FCC-02 FR-SIF-06 PR-FCC-02 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    const auto original = last;
    std::this_thread::sleep_until(original.valid_until);
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, false));
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    EXPECT_FALSE(fcc.getControlCommands().valid);
    EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::SENSOR_COMPLETE_FAILURE);
    EXPECT_TRUE(std::isnan(fcc.getInputToOutputLatency()));
    EXPECT_FALSE(fcc.validateLatencyRequirement());
    ASSERT_NO_FATAL_FAILURE(verifyLinks());
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_GT(last.sample_time, original.sample_time);
    EXPECT_GT(last.input_sequence, original.input_sequence);
    EXPECT_TRUE(std::isfinite(fcc.getInputToOutputLatency()));
    EXPECT_TRUE(fcc.validateLatencyRequirement());
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    publication.state.airspeed += 100.0;
    EXPECT_NE(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
    EXPECT_NE(fcc.getActuatorDelivery().source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_TRUE(std::isnan(fcc.getInputToOutputLatency()));
    EXPECT_FALSE(fcc.validateLatencyRequirement());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U, false));
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    EXPECT_FALSE(fcc.isInSafeState());
    EXPECT_TRUE(std::isfinite(fcc.getInputToOutputLatency()));
    EXPECT_TRUE(fcc.validateLatencyRequirement());
}

TEST_P(FCCDeliveryTest, FullSurfaceLossCannotAcknowledgeTransfer) {
    RecordProperty("requirements", "FR-FCC-03 IR-FCC-02 PR-FCC-02 SR-FCC-05 SR-FCC-09 VR-FCC-04");
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_EQ(actuators->setActuatorEnabled("FCC_ELEVATOR_LEFT_PRIMARY", false), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::CHANNEL_VOTE, 3U));
    ASSERT_EQ(actuators->setActuatorEnabled("FCC_ELEVATOR_LEFT_SECONDARY", false), StatusCode::OK);
    // Once both paths are disabled the reference cannot advance between reads.
    const auto accepted = actuators->getLastAcceptedDeflections();
    ASSERT_TRUE(accepted);
    EXPECT_GE(accepted->timestamp, last.command_time);
    ASSERT_NO_FATAL_FAILURE(failChannel(0));
    ASSERT_NO_FATAL_FAILURE(submit());
    const auto deadline = std::chrono::steady_clock::now() + 200ms;
    while (!fcc.isInSafeState() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
    }
    EXPECT_EQ(fcc.getSafeStateEntryCondition(), SafeStateEntryCondition::ACTUATOR_COMPLETE_FAILURE);
    EXPECT_FALSE(fcc.getControlCommands().valid);
    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
    EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
    EXPECT_TRUE(std::isnan(fcc.getInputToOutputLatency()));
    EXPECT_FALSE(fcc.validateLatencyRequirement());
    const auto unchanged = actuators->getLastAcceptedDeflections();
    ASSERT_TRUE(unchanged);
    EXPECT_EQ(unchanged->timestamp, accepted->timestamp);
    ASSERT_EQ(actuators->setActuatorEnabled("FCC_ELEVATOR_LEFT_SECONDARY", true), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(submit());
    ASSERT_NO_FATAL_FAILURE(awaitFrame(FCCActuatorSource::SAFE_STATE, 0U));
    EXPECT_FALSE(fcc.isHealthy());
    EXPECT_TRUE(std::isnan(fcc.getInputToOutputLatency()));
    EXPECT_FALSE(fcc.validateLatencyRequirement());
}

TEST_P(FCCDeliveryTest, StartupBITRunsAgainAfterStop) {
    RecordProperty("requirements", "IR-FCC-04 SR-FCC-05");
    ASSERT_NO_FATAL_FAILURE(start());
    ASSERT_EQ(fcc.stop(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(start());
    EXPECT_TRUE(fcc.isHealthy());
}

INSTANTIATE_TEST_SUITE_P(Architectures, FCCDeliveryTest, ::testing::Bool(),
    [](const ::testing::TestParamInfo<bool>& info) {
        return info.param ? "SimulatedInstances" : "SoftwareChannels";
    });

TEST_F(FCCPublishedStateTest, DirectorAndBothControlArchitecturesUseTheSamePublication) {
    RecordProperty("requirements", "FR-FCC-02 FR-FCC-05 IR-FCC-05 FR-SIF-08 IR-SIF-04 IR-AFDM-06");
    for (const bool use_hardware_model : {false, true}) {
        SCOPED_TRACE(use_hardware_model);
        FlightControlComputer fcc(config);
        if (use_hardware_model) {
            ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
        }
        ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
        ASSERT_EQ(fcc.initialize(), StatusCode::OK);
        auto link = std::make_shared<AFDMFCCCommandInterface>();
        ASSERT_EQ(link->initialize(), StatusCode::OK);
        AutopilotFlightDirector director(config);
        ASSERT_EQ(director.initialize(), StatusCode::OK);
        ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
        fcc.setAFDMCommandInterface(link);
        for (auto& channel : channels) channel.state.flight_phase = FlightPhase::APPROACH;

        std::map<TimePoint, std::array<SensorData, 2>> delivered;
        auto deliver = [&]() {
            ASSERT_NO_FATAL_FAILURE(publish());
            ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
            const auto snapshot = fcc.getPublishedAircraftState();
            ASSERT_TRUE(snapshot);
            EXPECT_EQ(snapshot->timestamp, publication.state.timestamp);
            EXPECT_EQ(snapshot->oldest_contributing_sample, channels.front().timestamp);
            EXPECT_DOUBLE_EQ(snapshot->attitude.pitch, publication.state.attitude.pitch);
            EXPECT_GT(snapshot->attitude.pitch, channels[0].state.attitude.pitch);
            EXPECT_LT(snapshot->attitude.pitch, channels[1].state.attitude.pitch);
            ASSERT_EQ(director.updateScheduledInputSnapshot(*snapshot, {}), StatusCode::OK);
            if (delivered.empty()) {
                ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
            }
            delivered.emplace(snapshot->oldest_contributing_sample,
                              std::array<SensorData, 2>{channels[0], channels[1]});
            if (link->getStatistics().queue_depth == 0U) {
                const auto cue = director.generateControlCommands(*snapshot, {});
                ASSERT_TRUE(cue.valid);
                ASSERT_EQ(director.publishCommandToFCC(cue, AutopilotMode::GO_AROUND),
                          StatusCode::OK);
            }
        };

        ASSERT_NO_FATAL_FAILURE(deliver());
        ASSERT_EQ(fcc.start(), StatusCode::OK);
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        uint64_t sequences[2]{};
        SensorData inputs[2];
        CrossChannelData calculations[2];
        ControlCommands voted;
        FCCActuatorDelivery receipt;
        bool captured = false;
        while (std::chrono::steady_clock::now() < deadline) {
            receipt = fcc.getActuatorDelivery();
            if (link->getStatistics().received_messages >= 5U &&
                receipt.source == FCCActuatorSource::CHANNEL_VOTE &&
                receipt.channel_mask == 3U && receipt.input_sequence >= 5U) {
                for (int i = 0; i < 2; ++i) {
                    if (architecture) {
                        ASSERT_EQ(architecture->getHealthyInstanceCount(), 2);
                        auto instance = architecture->getInstance(i);
                        ASSERT_TRUE(instance->getLastSensorData(inputs[i], sequences[i]));
                        calculations[i] = instance->getCrossChannelData();
                    } else {
                        const auto& manager = fcc.getRedundancyManager();
                        ASSERT_TRUE(manager->getChannelInputSnapshot(i, inputs[i], sequences[i]));
                        ASSERT_TRUE(manager->getChannelCrossChannelData(i, calculations[i]));
                    }
                }
                voted = fcc.getAutopilotCommands();
                captured = sequences[0] == receipt.input_sequence &&
                           sequences[1] == receipt.input_sequence &&
                           calculations[0].input_sequence == receipt.input_sequence &&
                           calculations[1].input_sequence == receipt.input_sequence &&
                           fcc.getActuatorDelivery().cycle_id == receipt.cycle_id;
                if (captured) break;
            }
            std::this_thread::sleep_for(10ms);
            ASSERT_NO_FATAL_FAILURE(deliver());
        }
        ASSERT_TRUE(captured) << "Accepted input " << receipt.input_sequence
                              << " compared with " << sequences[0] << " and " << sequences[1];
        ASSERT_TRUE(voted.valid);
        EXPECT_EQ(fcc.getMode(), AutopilotMode::GO_AROUND);
        ASSERT_EQ(fcc.stop(), StatusCode::OK);
        EXPECT_EQ(fcc.getActuatorDelivery().source, FCCActuatorSource::NONE);
        ASSERT_GE(link->getStatistics().received_messages, 5U);
        ASSERT_EQ(delivered.count(receipt.sample_time), 1U);
        const auto& measured = delivered.at(receipt.sample_time);
        for (int i = 0; i < 2; ++i) {
            const auto& computed = calculations[i];
            const auto& input = inputs[i];
            EXPECT_EQ(input.timestamp, measured[i].timestamp);
            EXPECT_EQ(input.state.timestamp, measured[i].timestamp);
            EXPECT_EQ(input.state.origin, SensorDataOrigin::VALIDATED_SENSOR_SELECTION);
            EXPECT_EQ(input.origin, input.state.origin);
            EXPECT_EQ(input.fusion_metadata.origin, input.origin);
            EXPECT_EQ(input.fusion_metadata.source_id, sources[i]);
            EXPECT_EQ(input.fusion_metadata.contributing_sources,
                      std::vector<std::string>{sources[i]});
            EXPECT_TRUE(input.fusion_metadata.valid);
            EXPECT_DOUBLE_EQ(input.airspeed_knots, measured[i].airspeed_knots);
            EXPECT_DOUBLE_EQ(input.altitude_ft, measured[i].altitude_ft);
            EXPECT_DOUBLE_EQ(input.attitude.pitch, measured[i].attitude.pitch);
            EXPECT_DOUBLE_EQ(input.state.vertical_speed, -420.0);
            EXPECT_DOUBLE_EQ(input.state.ground_speed, 150.0);
            EXPECT_DOUBLE_EQ(input.state.mach_number, 0.24);
            EXPECT_TRUE(input.state.gear_down);
            EXPECT_EQ(input.state.sensor_validity_flags, 0x3FU);
            EXPECT_EQ(input.state.sensor_status.countValidPhysicalAoASensors(), 2);
            EXPECT_TRUE(input.state.sensor_status.aoa_primary_reading_available);
            EXPECT_TRUE(input.state.sensor_status.aoa_secondary_reading_available);
            EXPECT_DOUBLE_EQ(input.state.sensor_status.aoa_primary_deg, 2.9);
            EXPECT_DOUBLE_EQ(input.state.sensor_status.aoa_secondary_deg, 3.1);
            EXPECT_FALSE(input.gps_valid);
            EXPECT_FALSE(input.inertial_velocity_valid);
            ASSERT_TRUE(computed.valid);
            EXPECT_EQ(computed.input_sequence, sequences[i]);
            EXPECT_DOUBLE_EQ(computed.pitch_error,
                             voted.pitch_angle_command - measured[i].attitude.pitch);
        }
        EXPECT_EQ(sequences[0], sequences[1]);
        EXPECT_EQ(inputs[1].state.timestamp - inputs[0].state.timestamp, 1ms);
        EXPECT_NE(calculations[0].pitch_error, calculations[1].pitch_error);
        EXPECT_DOUBLE_EQ(voted.elevator,
                         (calculations[0].commands.elevator + calculations[1].commands.elevator) / 2.0);
        if (architecture) {
            EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
        }
        EXPECT_EQ(link->shutdown(), StatusCode::OK);
    }
}

TEST_F(FCCPublishedStateTest, ChecksEachSourceQualityAndValidityFieldIndependently) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 DR-SIF-01 VR-SIF-02");
    ASSERT_NO_FATAL_FAILURE(publish());
    const auto& reference = channels.front();
    const auto now = std::chrono::steady_clock::now();
    const auto check = [&](const SensorData& sample) {
        return AircraftStatePublisher::validateControlSource(
            sample, reference.fusion_metadata.source_id, now);
    };
    ASSERT_EQ(check(reference), StatusCode::OK);
    const auto reject = [&](auto change) {
        auto sample = reference;
        change(sample);
        EXPECT_EQ(check(sample), StatusCode::ERROR_SENSOR_FAILURE);
    };
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double infinity = std::numeric_limits<double>::infinity();
    for (double value : {0.0, -0.1, 1.1, nan, infinity}) {
        reject([&](auto& s) { s.fusion_metadata.quality_factor = value; });
        reject([&](auto& s) { s.fusion_metadata.confidence = value; });
        reject([&](auto& s) { s.signalQuality = value; });
    }
    reject([](auto& s) { s.fusion_metadata.valid = false; });
    reject([](auto& s) { s.fusion_metadata.unresolved_disagreement = true; });
    reject([](auto& s) { s.fusion_metadata.uncertainty = -0.1; });
    reject([&](auto& s) { s.fusion_metadata.uncertainty = infinity; });
    reject([](auto& s) { s.airspeed_valid = false; });
    reject([](auto& s) { s.altitude_valid = false; });
    reject([](auto& s) { s.attitude_valid = false; });
    reject([](auto& s) { s.aoa_valid = false; });
    reject([](auto& s) { s.rates_valid = false; });
    reject([](auto& s) { s.airspeed_knots += 1.0; });
    reject([](auto& s) { s.altitude_ft += 1.0; });
    reject([](auto& s) { s.aoa_deg += 1.0; });
    reject([](auto& s) { s.attitude.pitch += 1.0; });
    reject([](auto& s) { s.attitude.roll += 1.0; });
    reject([](auto& s) { s.attitude.yaw += 1.0; });
    reject([&](auto& s) { s.gps_valid = true; s.gps_latitude_deg = nan; });
    reject([&](auto& s) { s.gps_valid = true; s.gps_longitude_deg = nan; });
    auto no_fix = reference;
    no_fix.gps_valid = false;
    no_fix.gps_latitude_deg = no_fix.gps_longitude_deg = nan;
    EXPECT_EQ(check(no_fix), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, RejectsBadProvenanceStatusQualityAndIndependentMeasurements) {
    RecordProperty("requirements", "FR-FCC-02 SR-FCC-02 FR-SIF-06 IR-SIF-04");
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish());
    const auto reject = [&](auto corrupt) {
        auto candidate = publication;
        auto inputs = channels;
        corrupt(candidate, inputs);
        EXPECT_NE(fcc.updatePublishedAircraftState(candidate, inputs), StatusCode::OK);
        EXPECT_FALSE(fcc.getPublishedAircraftState());
        EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
    };
    reject([](auto& p, auto&) { p.state.origin = SensorDataOrigin::DIRECT_SENSOR_CHANNEL; });
    reject([](auto& p, auto&) { p.metadata.valid = false; });
    reject([](auto& p, auto&) { p.metadata.confidence = 0.0; });
    reject([](auto& p, auto&) { p.metadata.source_quality[0].valid = false; });
    reject([](auto& p, auto&) {
        p.metadata.source_quality.push_back(p.metadata.source_quality.front());
    });
    reject([](auto& p, auto&) { p.metadata.contributing_sources[1] = "unknown"; });
    reject([](auto& p, auto&) { p.metadata.rejected_sources.push_back("primary_bus"); });
    reject([](auto& p, auto&) { p.state.sensor_validity_flags = 0; });
    reject([](auto& p, auto&) { p.state.sensor_status.all_aoa_invalid = true; });
    reject([](auto& p, auto&) { p.state.sensor_status.any_airspeed_valid = false; });
    reject([](auto& p, auto&) { p.state.vertical_speed = std::numeric_limits<double>::infinity(); });
    reject([](auto& p, auto&) { p.state.attitude.pitch = 45.0; });
    reject([](auto& p, auto&) { p.sequence_number = 0; });
    reject([](auto& p, auto&) { p.published_at += 1s; });
    reject([](auto& p, auto&) { p.metadata.fusion_time += 1ms; });
    reject([](auto& p, auto&) { p.state.oldest_contributing_sample = p.state.timestamp; });
    reject([](auto& p, auto&) { p.state.oldest_contributing_sample = TimePoint{}; });
    reject([](auto& p, auto&) { p.state.airspeed += 8.0; });
    reject([](auto&, auto& inputs) { inputs[1].state.airspeed -= 10.0; });
    reject([](auto&, auto& inputs) { inputs[0].fusion_metadata.confidence = 0.5; });
    reject([](auto&, auto& inputs) { inputs[0].signalQuality = 0.5; });
    reject([](auto&, auto& inputs) { inputs[0].fusion_metadata.fusion_time += 1ms; });
    reject([](auto&, auto& inputs) { inputs[0].state.timestamp += 1ms; });
    reject([](auto&, auto& inputs) { inputs[0].timestamp = TimePoint{}; });
    reject([](auto&, auto& inputs) { inputs[0].rates_valid = false; });
    reject([](auto&, auto& inputs) { inputs[1].state.attitude.pitch = 45.0; });
    reject([](auto&, auto& inputs) { inputs[1] = inputs[0]; });
    reject([](auto&, auto& inputs) { inputs[0].state.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE; });
    reject([](auto&, auto& inputs) { inputs.pop_back(); });

    ASSERT_NO_FATAL_FAILURE(publish());
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    EXPECT_EQ(fcc.updateSensorData(channels.front()), StatusCode::ERROR_INVALID_SOURCE);
    EXPECT_EQ(fcc.updateRedundantSensorData(channels), StatusCode::ERROR_INVALID_SOURCE);
    ASSERT_TRUE(fcc.getPublishedAircraftState());
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, channels),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    ASSERT_NO_FATAL_FAILURE(publish());
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, NormalSensorInputAcceptsValidatedFusedPublication) {
    RecordProperty("requirements", "IR-SIF-04 FR-SIF-08 FR-FCC-02");
    for (auto& channel : channels) {
        channel.gps_valid = true;
        channel.inertial_velocity_valid = true;
        channel.gps_latitude_deg = channel.state.position.latitude = 37.62;
        channel.gps_longitude_deg = channel.state.position.longitude = -122.38;
        channel.state.position.altitude = 1350.0;
        channel.state.position_x = 1234.0;
        channel.state.position_y = 2345.0;
        channel.state.position_z = 3456.0;
        channel.state.velocity_x = 102.0;
        channel.state.velocity_y = 4.5;
        channel.state.velocity_z = -1.2;
        channel.state.pitch_rate = 0.75;
        channel.state.roll_rate = 1.25;
        channel.state.yaw_rate = -0.5;
    }

    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fcc.updateSensorData(publication, channels), StatusCode::OK);

    const auto accepted = fcc.getPublishedAircraftState();
    ASSERT_TRUE(accepted);
    EXPECT_EQ(accepted->origin, SensorDataOrigin::FUSED_STATE_ESTIMATE);
    EXPECT_EQ(accepted->sensor_status.countValidPhysicalAoASensors(), 2);
    EXPECT_DOUBLE_EQ(accepted->position.latitude, publication.state.position.latitude);
    EXPECT_DOUBLE_EQ(accepted->position.longitude, publication.state.position.longitude);
    EXPECT_DOUBLE_EQ(accepted->position_x, publication.state.position_x);
    EXPECT_DOUBLE_EQ(accepted->position_y, publication.state.position_y);
    EXPECT_DOUBLE_EQ(accepted->position_z, publication.state.position_z);
    EXPECT_DOUBLE_EQ(accepted->velocity_x, publication.state.velocity_x);
    EXPECT_DOUBLE_EQ(accepted->velocity_y, publication.state.velocity_y);
    EXPECT_DOUBLE_EQ(accepted->velocity_z, publication.state.velocity_z);
    EXPECT_DOUBLE_EQ(accepted->attitude.pitch, publication.state.attitude.pitch);
    EXPECT_DOUBLE_EQ(accepted->attitude.roll, publication.state.attitude.roll);
    EXPECT_DOUBLE_EQ(accepted->attitude.yaw, publication.state.attitude.yaw);
    EXPECT_DOUBLE_EQ(accepted->pitch_rate, publication.state.pitch_rate);
    EXPECT_DOUBLE_EQ(accepted->roll_rate, publication.state.roll_rate);
    EXPECT_DOUBLE_EQ(accepted->yaw_rate, publication.state.yaw_rate);
    EXPECT_DOUBLE_EQ(accepted->airspeed, publication.state.airspeed);
    EXPECT_DOUBLE_EQ(accepted->altitude, publication.state.altitude);

    EXPECT_EQ(fcc.updateSensorData(publication, channels), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(fcc.getPublishedAircraftState());

    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    SensorData fused_input;
    fused_input.state = publication.state;
    fused_input.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    fused_input.fusion_metadata = publication.metadata;
    fused_input.timestamp = publication.state.timestamp;
    fused_input.airspeed_valid = true;
    fused_input.altitude_valid = true;
    fused_input.attitude_valid = true;
    fused_input.aoa_valid = true;
    fused_input.rates_valid = true;
    fused_input.gps_valid = true;
    fused_input.inertial_velocity_valid = true;
    fused_input.airspeed_knots = publication.state.airspeed;
    fused_input.altitude_ft = publication.state.altitude;
    fused_input.attitude = publication.state.attitude;
    fused_input.gps_latitude_deg = publication.state.position.latitude;
    fused_input.gps_longitude_deg = publication.state.position.longitude;
    fused_input.aoa_deg = publication.state.angle_of_attack;
    fused_input.signalQuality = publication.metadata.quality_factor;
    const FlightControlComputer::PublicationEvidence evidence{
        publication.sequence_number, publication.published_at, channels};
    ASSERT_EQ(fcc.updateSensorData(fused_input, evidence), StatusCode::OK);
    const auto fused_input_state = fcc.getPublishedAircraftState();
    ASSERT_TRUE(fused_input_state);
    EXPECT_DOUBLE_EQ(fused_input_state->position.latitude, publication.state.position.latitude);
    EXPECT_DOUBLE_EQ(fused_input_state->velocity_x, publication.state.velocity_x);
    EXPECT_DOUBLE_EQ(fused_input_state->pitch_rate, publication.state.pitch_rate);

    auto inconsistent = fused_input;
    inconsistent.gps_longitude_deg += 1.0;
    EXPECT_EQ(fcc.updateSensorData(inconsistent, evidence), StatusCode::ERROR_INVALID_SOURCE);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    EXPECT_EQ(fcc.updateSensorData(fused_input), StatusCode::ERROR_INVALID_SOURCE);
}

TEST_F(FCCPublishedStateTest, ReportsLatencyWhenPublishedInputMismatchIsRejectedBeforeControlLoop) {
    RecordProperty("requirements", "SR-FCC-03 FR-FCC-02");
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish());

    FCCSafetyEvent event;
    while (fcc.tryReadSafetyEvent(event)) {
    }

    const TimePoint occurrence_time = std::chrono::steady_clock::now() - 120ms;
    channels[0].fault_occurrence_time = occurrence_time;
    channels[0].state.airspeed += 20.0;
    channels[0].airspeed_knots += 20.0;
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, channels),
              StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);

    bool timing_violation_recorded = false;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code == FCCSafetyEventCode::FAULT_DETECTOR_TIMING_VIOLATION) {
            timing_violation_recorded = true;
            EXPECT_GT(event.value, 100.0);
            EXPECT_DOUBLE_EQ(event.auxiliary_value, 100.0);
        }
    }
    EXPECT_TRUE(timing_violation_recorded);

    // Retrying the same rejected publication must not report the same deadline twice.
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, channels),
              StatusCode::ERROR_SENSOR_FAILURE);
    timing_violation_recorded = false;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code == FCCSafetyEventCode::FAULT_DETECTOR_TIMING_VIOLATION) {
            timing_violation_recorded = true;
        }
    }
    EXPECT_FALSE(timing_violation_recorded);
    const auto timing = fcc.getSensorReasonablenessStatistics();
    EXPECT_EQ(timing.at("timed_discrepancies"), 1.0);
    EXPECT_GE(timing.at("max_discrepancy_detection_ms"), 120.0);
}

TEST_F(FCCPublishedStateTest, DetectsFreshRedundantSensorMismatchBeforeControlLoop) {
    RecordProperty("requirements", "SR-FCC-03 FR-FCC-02");
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);

    FCCSafetyEvent event;
    while (fcc.tryReadSafetyEvent(event)) {
    }

    const TimePoint sample_time = std::chrono::steady_clock::now();
    for (auto& sample : channels) {
        sample.timestamp = sample_time;
        sample.state.timestamp = sample_time;
    }
    channels[1].fault_occurrence_time = sample_time - 120ms;
    channels[1].state.airspeed += 20.0;
    channels[1].airspeed_knots += 20.0;

    EXPECT_EQ(fcc.updateRedundantSensorData(channels),
              StatusCode::ERROR_SENSOR_FAILURE);

    bool timing_violation_recorded = false;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code == FCCSafetyEventCode::FAULT_DETECTOR_TIMING_VIOLATION) {
            timing_violation_recorded = true;
            EXPECT_GT(event.value, 100.0);
            EXPECT_DOUBLE_EQ(event.auxiliary_value, 100.0);
        }
    }
    EXPECT_TRUE(timing_violation_recorded);
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
}

TEST_F(FCCPublishedStateTest, RecordsRejectedRedundantInputLatencyAndAcceptsHealthyPeer) {
    RecordProperty("requirements", "SR-FCC-03 FR-FCC-02");
    for (size_t bad = 0; bad < channels.size(); ++bad) {
        SCOPED_TRACE(bad);
        FlightControlComputer fcc(config);
        ASSERT_EQ(fcc.initialize(), StatusCode::OK);
        auto samples = channels;
        const TimePoint sample_time = std::chrono::steady_clock::now();
        for (auto& sample : samples) {
            sample.timestamp = sample_time;
            sample.state.timestamp = sample_time;
        }
        samples[bad].fault_occurrence_time = sample_time - 120ms;
        samples[bad].state.airspeed = std::numeric_limits<double>::quiet_NaN();

        SensorData accepted;
        for (int retry = 0; retry < 2; ++retry) {
            ASSERT_EQ(fcc.updateRedundantSensorData(samples, &accepted), StatusCode::OK);
            EXPECT_EQ(accepted.fusion_metadata.source_id, samples[1 - bad].fusion_metadata.source_id);
        }
        FCCSafetyEvent event;
        int deadline_events = 0;
        bool rejected = false;
        while (fcc.tryReadSafetyEvent(event)) {
            if (event.code == FCCSafetyEventCode::FAULT_DETECTOR_TIMING_VIOLATION) {
                ++deadline_events;
                EXPECT_GT(event.value, 100.0);
            } else if (event.code == FCCSafetyEventCode::SENSOR_DATA_REJECTED) {
                rejected = true;
            }
        }
        EXPECT_EQ(deadline_events, 1);
        EXPECT_TRUE(rejected);
    }
}

TEST_F(FCCPublishedStateTest, PreservesAChannelReadingOlderThanItsFrame) {
    RecordProperty("requirements", "PR-SIF-04 FR-FCC-02");
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    const auto oldest = std::chrono::steady_clock::now() - 15ms;
    channels[1].state.oldest_contributing_sample = oldest;
    ASSERT_NO_FATAL_FAILURE(publish(2ms, true, true));
    ASSERT_EQ(publication.state.oldest_contributing_sample, oldest);
    EXPECT_EQ(publication.state.timestamp, channels[1].timestamp);
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    const auto limit = oldest + AircraftStatePublisher::maximum_control_state_age;
    EXPECT_TRUE(fusion.isLatestPublishedStateFresh(50ms, limit - 1ns));
    EXPECT_FALSE(fusion.isLatestPublishedStateFresh(50ms, limit));
}

TEST_F(FCCPublishedStateTest, DirectorRechecksOldestSampleBeforeUsingScheduledState) {
    RecordProperty("requirements", "FR-FCC-02 IR-AFDM-06 PR-SIF-04 FR-SIF-06");
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    for (auto& channel : channels) channel.state.flight_phase = FlightPhase::APPROACH;
    ASSERT_NO_FATAL_FAILURE(publish(20ms));
    const auto& state = publication.state;
    ASSERT_EQ(state.oldest_contributing_sample, channels[0].timestamp);
    ASSERT_EQ(state.timestamp, channels[1].timestamp);
    ASSERT_EQ(director.updateScheduledInputSnapshot(state, {}), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    ASSERT_TRUE(director.areSensorInputsValid());
    ASSERT_TRUE(director.generateControlCommands(state, {}).valid);
    const auto limit = state.oldest_contributing_sample + FlightControlComputer::maximum_publication_age;
    EXPECT_TRUE(AircraftStatePublisher::isFreshForControl(state, limit - 1ns));
    EXPECT_FALSE(AircraftStatePublisher::isFreshForControl(state, limit));
    std::this_thread::sleep_until(limit);
    EXPECT_FALSE(director.areSensorInputsValid());
    EXPECT_DOUBLE_EQ(director.getSensorDataConfidence(), 0.0);
    EXPECT_FALSE(director.generateControlCommands(state, {}).valid);
    ASSERT_EQ(director.disengageAll(), StatusCode::OK);
    EXPECT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(director.areSensorInputsValid());
    EXPECT_EQ(director.processInputs(state, {}), StatusCode::ERROR_INVALID_STATE);
    EXPECT_FALSE(director.areSensorInputsValid());
    EXPECT_EQ(director.updateScheduledInputSnapshot(state, {}), StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_EQ(director.updateFMSGuidance(state), StatusCode::ERROR_TIMING_VIOLATION);
    const auto result = director.validateSensorInputs(state);
    EXPECT_FALSE(result.critical_valid);
    EXPECT_NE(std::find(result.failures.begin(), result.failures.end(),
                        AFDMSensorInputValidator::ValidationFailureType::STALE_DATA),
              result.failures.end());
}

TEST_F(FCCPublishedStateTest, DirectorUsesAcquisitionIntervalsForRatesAttitudeAndEnergy) {
    RecordProperty("requirements", "FR-FCC-02 IR-AFDM-06 SR-FCC-03 DR-SIF-01");
    AFDMSensorInputValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish());
    auto first = publication.state;
    first.timestamp -= 28ms;
    first.oldest_contributing_sample -= 28ms;
    first.pitch_rate = 2.0;
    first.vertical_speed = 600.0;
    ASSERT_TRUE(validator.validateAircraftState(first).all_valid);

    auto second = first;
    second.timestamp += 20ms;
    second.oldest_contributing_sample += 20ms;
    second.airspeed += 0.375;
    second.altitude += 0.2;
    second.attitude.pitch += 0.04;
    const auto result = validator.validateAircraftState(second);
    EXPECT_TRUE(result.attitude_rate_consistent);
    EXPECT_TRUE(result.energy_balance_valid);
    ASSERT_TRUE(result.all_valid);

    using Failure = AFDMSensorInputValidator::ValidationFailureType;
    for (const auto& replay : {second, first}) {
        const auto rejected = validator.validateAircraftState(replay);
        EXPECT_FALSE(rejected.critical_valid);
        EXPECT_NE(std::find(rejected.failures.begin(), rejected.failures.end(), Failure::STALE_DATA),
                  rejected.failures.end());
    }
    auto jump = second;
    jump.timestamp += 2ms;
    jump.oldest_contributing_sample += 2ms;
    jump.airspeed += 0.125;
    jump.altitude += 0.02;
    jump.attitude.pitch += 0.004;
    std::this_thread::sleep_for(8ms);
    const auto excessive = validator.validateAircraftState(jump);
    EXPECT_FALSE(excessive.all_valid);
    EXPECT_NE(std::find(excessive.failures.begin(), excessive.failures.end(), Failure::RATE_EXCEEDED),
              excessive.failures.end());
    jump.timestamp += 4ms;
    jump.oldest_contributing_sample += 4ms;
    jump.altitude += 0.04;
    jump.attitude.pitch += 0.008;
    EXPECT_TRUE(validator.validateAircraftState(jump).all_valid);
}

struct SchedulerLifetime {
    ~SchedulerLifetime() {
        if (getRTOSIntegrationManager().isRunning()) EXPECT_TRUE(stopRTOS());
    }
};

TEST_F(FCCPublishedStateTest, BusyStallTaskCannotDelayOrReuseAnObservationForControl) {
    RecordProperty("requirements", "CR-SYS-03 CR-SYS-05 SR-FCC-05 SR-SP-07");
    struct SlowSPS final : StandardSPS {
        using StandardSPS::StandardSPS;
        std::atomic<bool> active{false};
        std::atomic<bool> release{false};
        std::atomic<unsigned> commands{0};

        StatusCode update(const AircraftState& state) override {
            active.store(true);
            const auto limit = std::chrono::steady_clock::now() + 1s;
            while (!release.load() && std::chrono::steady_clock::now() < limit) {
                std::this_thread::sleep_for(1ms);
            }
            return StandardSPS::update(state);
        }

        ControlCommands protectCommands(const ControlCommands& request) override {
            ++commands;
            return request;
        }
    };
    ASSERT_TRUE(initializeRTOS());
    SchedulerLifetime lifetime;
    auto stall = std::make_shared<SlowSPS>(config);
    ASSERT_EQ(stall->initialize(), StatusCode::OK);
    FlightControlComputer fcc(config);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    fcc.setSPS(stall);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish(0ms, true, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_EQ(fcc.startWithRTOS(), StatusCode::OK);
    uint64_t last_cycle = 0;
    unsigned delivered = 0;
    const auto limit = std::chrono::steady_clock::now() + 300ms;
    while (delivered < 4 && std::chrono::steady_clock::now() < limit) {
        std::this_thread::sleep_for(10ms);
        ASSERT_NO_FATAL_FAILURE(publish(0ms, true, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
        const auto delivery = fcc.getActuatorDelivery();
        if (stall->active.load() && delivery.cycle_id > last_cycle &&
            delivery.source == FCCActuatorSource::CHANNEL_VOTE) {
            last_cycle = delivery.cycle_id;
            ++delivered;
        }
    }
    EXPECT_TRUE(stall->active.load());
    EXPECT_EQ(delivered, 4U);
    EXPECT_TRUE(fcc.stallTaskOverdue());
    EXPECT_EQ(stall->commands.load(), 0U);
    EXPECT_FALSE(fcc.isInSafeState());
    stall->release.store(true);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    bool reported = false;
    FCCSafetyEvent event;
    while (fcc.tryReadSafetyEvent(event)) {
        if (event.code == FCCSafetyEventCode::PROTECTION_UPDATE_FAILURE) reported = true;
    }
    EXPECT_TRUE(reported);
}

TEST_F(FCCPublishedStateTest, ScheduledTasksReadTheCurrentFCCStateIndependentlyOfPilotUpdates) {
    RecordProperty("requirements", "FR-FCC-02 FR-FCC-05 FR-FCC-06 FR-AFDM-07 FR-AFDM-08 IR-AFDM-06 DR-AFDM-03");
    auto fcc = std::make_shared<FlightControlComputer>(config);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_TRUE(initializeRTOS());
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto& channel : channels) channel.state.flight_phase = FlightPhase::APPROACH;
    EXPECT_EQ(director.setScheduledAircraftStateSource(nullptr), StatusCode::ERROR_INVALID_PARAMETER);
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);
    ASSERT_EQ(director.registerWithScheduler(), StatusCode::OK);
    ASSERT_TRUE(director.areSchedulerTasksRegistered());
    ControlCommands pilot;
    EXPECT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::ERROR_INVALID_PARAMETER);
    pilot.valid = true;
    pilot.aileron = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::ERROR_INVALID_PARAMETER);
    pilot.aileron = 0.0;

    // A takeover observation can expire while waiting for the first scheduled read.
    auto takeover = pilot;
    takeover.elevator = 0.9;
    takeover.aileron = 0.9;
    const auto received = std::chrono::steady_clock::now() - 300ms;
    const auto sample = PilotInputSample::simultaneous(takeover, received);
    ASSERT_EQ(director.updateScheduledPilotInputSample(sample), StatusCode::OK);
    EXPECT_EQ(director.updateScheduledPilotInputSample(sample), StatusCode::ERROR_TIMING_VIOLATION);
    std::this_thread::sleep_until(received + 500ms);

    const auto feed = [&](std::chrono::milliseconds interval, bool pilot_available) {
        const auto end = std::chrono::steady_clock::now() + interval;
        do {
            ASSERT_NO_FATAL_FAILURE(publish());
            ASSERT_EQ(fcc->updatePublishedAircraftState(publication, channels), StatusCode::OK);
            if (pilot_available) {
                ASSERT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::OK);
            }
            std::this_thread::sleep_for(8ms);
        } while (std::chrono::steady_clock::now() < end);
    };
    ASSERT_NO_FATAL_FAILURE(feed(1ms, false));
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(director.updateScheduledInputSnapshot(publication.state, pilot),
              StatusCode::ERROR_INVALID_STATE);
    SchedulerLifetime scheduler_lifetime;
    ASSERT_TRUE(startRTOS());
    ASSERT_NO_FATAL_FAILURE(feed(225ms, false));
    const auto initial = link->getStatistics();
    ASSERT_GE(initial.published_messages, 2U);
    EXPECT_EQ(director.getTimingMetrics().at("pilot_override_time_ms"), 0.0);
    EXPECT_EQ(director.getSensorValidationStatistics().failed_validations, 0U);
    AFDMFCCCommandMessage cue;
    ASSERT_EQ(link->receiveLatest(cue), StatusCode::OK);
    EXPECT_EQ(cue.active_mode, static_cast<uint32_t>(AutopilotMode::GO_AROUND));
    EXPECT_TRUE(cue.guidance_commands.valid);

    for (auto& channel : channels) channel.state.track = 270.0;
    ASSERT_NO_FATAL_FAILURE(feed(125ms, false));
    const auto blocked = link->getStatistics().published_messages;
    ASSERT_NO_FATAL_FAILURE(feed(125ms, false));
    EXPECT_EQ(link->getStatistics().published_messages, blocked);
    EXPECT_GT(director.getSensorValidationStatistics().consistency_failures, 0U);

    for (auto& channel : channels) channel.state.track = 90.0;
    ASSERT_NO_FATAL_FAILURE(feed(250ms, true));
    EXPECT_GT(link->getStatistics().published_messages, blocked);
    EXPECT_GT(director.getTimingMetrics().at("pilot_override_time_ms"), 0.0);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    const auto previous_reversions = director.getModeReversionHistory().size();

    const auto expires = publication.state.oldest_contributing_sample +
                         FlightControlComputer::maximum_publication_age;
    std::this_thread::sleep_until(expires + 10ms);
    EXPECT_FALSE(fcc->getPublishedAircraftState());
    const auto expired = link->getStatistics().published_messages;
    std::this_thread::sleep_for(150ms);
    EXPECT_EQ(link->getStatistics().published_messages, expired);
    EXPECT_FALSE(director.areSensorInputsValid());
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    const auto loss_reversions = director.getModeReversionHistory();
    ASSERT_EQ(loss_reversions.size(), previous_reversions + 1U);
    EXPECT_EQ(loss_reversions.back().from_mode, AutopilotMode::GO_AROUND);
    EXPECT_EQ(loss_reversions.back().failure_type,
              SystemFailureType::AIRCRAFT_STATE_UNAVAILABLE);
    EXPECT_TRUE(loss_reversions.back().successful);

    ASSERT_NO_FATAL_FAILURE(feed(80ms, false));
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(director.getModeReversionHistory().size(), loss_reversions.size());

    pilot.elevator = 0.9;
    pilot.aileron = 0.9;
    ASSERT_EQ(director.updateScheduledPilotInput(pilot), StatusCode::OK);
    std::this_thread::sleep_for(50ms);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    EXPECT_GT(director.getOverrideMetrics().at("override_count"), 0.0);
    EXPECT_TRUE(stopRTOS());
}

TEST_F(FCCPublishedStateTest, ScheduledPilotInputRecognizesTransientOverrideFromReceptionTime) {
    RecordProperty("requirements", "PR-AFDM-05 FR-AFDM-06 SR-AFDM-06");
    auto fcc = std::make_shared<FlightControlComputer>(config);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    auto link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(link->initialize(), StatusCode::OK);
    ASSERT_TRUE(initializeRTOS());
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(link), StatusCode::OK);
    for (auto& channel : channels) channel.state.flight_phase = FlightPhase::APPROACH;
    ASSERT_NO_FATAL_FAILURE(publish());
    ASSERT_EQ(fcc->updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);
    ASSERT_EQ(director.registerWithScheduler(), StatusCode::OK);
    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);

    PilotControlInputAdapter adapter;
    TimePoint prior_reception{};
    const auto send_elevator = [&](int32_t value) {
        ReceivedDisplayMessage message{};
        message.type = DisplayMessageType::PILOT_INPUT;
        do {
            message.reception_time = std::chrono::steady_clock::now();
        } while (message.reception_time <= prior_reception);
        prior_reception = message.reception_time;
        message.crc_valid = true;
        message.sequence_valid = true;
        message.payload.pilot_input.input_type =
            static_cast<uint8_t>(PilotInputType::CONTROL_AXIS);
        message.payload.pilot_input.input_code =
            static_cast<uint16_t>(PilotControlAxisCode::ELEVATOR);
        message.payload.pilot_input.input_value = value;
        EXPECT_EQ(adapter.apply(message), PilotControlInputUpdateStatus::APPLIED);
        const auto input = adapter.takeUpdate();
        EXPECT_TRUE(input);
        if (!input) return TimePoint{};
        EXPECT_EQ(fcc->setPilotInputSample(*input), StatusCode::OK);
        EXPECT_EQ(director.updateScheduledPilotInputSample(*input), StatusCode::OK);
        return message.reception_time;
    };

    for (std::size_t i = 0U; i < 64U; ++i) {
        ASSERT_NE(send_elevator(0), TimePoint{});
    }
    const TimePoint takeover_received = send_elevator(500);
    ASSERT_NE(takeover_received, TimePoint{});
    ASSERT_NE(send_elevator(0), TimePoint{});

    SchedulerLifetime scheduler_lifetime;
    ASSERT_TRUE(startRTOS());
    const auto deadline = std::chrono::steady_clock::now() + 125ms;
    TimePoint override_observed{};
    do {
        ASSERT_NO_FATAL_FAILURE(publish());
        ASSERT_EQ(fcc->updatePublishedAircraftState(publication, channels), StatusCode::OK);
        if (override_observed == TimePoint{} && director.isPilotOverrideActive()) {
            override_observed = std::chrono::steady_clock::now();
        }
        std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);

    ASSERT_TRUE(director.isPilotOverrideActive());
    ASSERT_NE(override_observed, TimePoint{});
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    EXPECT_FALSE(director.canReengageAutopilot());
    const auto metrics = director.getOverrideMetrics();
    EXPECT_EQ(metrics.at("override_count"), 1.0);
    EXPECT_GT(metrics.at("detection_time_ms"), 0.0);
    EXPECT_LE(metrics.at("detection_time_ms"), 100.0);
    const double observed_latency_ms = std::chrono::duration<double, std::milli>(
        override_observed - takeover_received).count();
    EXPECT_NEAR(metrics.at("detection_time_ms"), observed_latency_ms, 10.0);
    EXPECT_TRUE(stopRTOS());
}

TEST_F(FCCPublishedStateTest, ScheduledPanelSelectionsReachBothChannelsThroughDirectorIPC) {
    RecordProperty("requirements", "FR-AFDM-01 FR-AFDM-03 IR-AFDM-01 IR-AFDM-02 IR-AFDM-06 SR-AFDM-06 FR-FCC-05");
    auto fcc = std::make_shared<FlightControlComputer>(config);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    std::shared_ptr<AFDMFCCCommandInterface> publisher, receiver;
    ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(publisher, receiver), StatusCode::OK);
    ASSERT_EQ(publisher->initialize(), StatusCode::OK);
    ASSERT_EQ(receiver->initialize(), StatusCode::OK);
    fcc->setAFDMCommandInterface(receiver);
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(publisher), StatusCode::OK);
    ASSERT_TRUE(initializeRTOS());
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);
    ASSERT_EQ(director.registerWithScheduler(), StatusCode::OK);
    pilot_interfaces::ModeControlPanel panel;
    panel.initialize(&director, &director.getAnnunciationManager());
    pilot_interfaces::MCPModeRequest selection;
    selection.requested_mode = AutopilotMode::HEADING_HOLD;
    selection.target_type = pilot_interfaces::MCPModeTargetType::BOTH;
    selection.target_heading_deg = 45;
    selection.target_altitude_ft = 6000;
    selection.target_vertical_speed_fpm = 500;
    ASSERT_TRUE(panel.enqueueModeRequest(selection));
    panel.update(0.02);
    EXPECT_FALSE(panel.getState().cmd_a_engaged.load());
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::NONE);

    const auto submit = [&] {
        ASSERT_NO_FATAL_FAILURE(publish());
        ASSERT_EQ(fcc->updatePublishedAircraftState(publication, channels), StatusCode::OK);
    };
    ASSERT_NO_FATAL_FAILURE(submit());
    SchedulerLifetime scheduler_lifetime;
    ASSERT_TRUE(startRTOS());
    const auto awaitSelection = [&](AutopilotMode mode, uint16_t heading,
                                    uint32_t altitude, int16_t vertical_speed) {
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        do {
            std::this_thread::sleep_for(10ms);
            ASSERT_NO_FATAL_FAILURE(submit());
            AFDMFCCCommandMessage frame;
            const auto status = receiver->peek(frame);
            if (status == StatusCode::ERROR_TIMEOUT) continue;
            ASSERT_EQ(status, StatusCode::OK);
            ASSERT_EQ(fcc->processAFDMCommandInterface(), StatusCode::OK);
            if (fcc->getMode() != mode) continue;
            if (mode == AutopilotMode::NONE) return;
            if (frame.target_heading_deg != heading || frame.target_altitude_ft != altitude ||
                frame.target_vertical_speed_fpm != vertical_speed) continue;
            constexpr auto targets = AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID |
                                     AFDMFCCCommandInterface::FLAG_TARGET_ALTITUDE_VALID |
                                     AFDMFCCCommandInterface::FLAG_TARGET_VERTICAL_SPEED_VALID;
            ASSERT_EQ(frame.flags & targets, targets);
            ASSERT_TRUE(fcc->evaluateSimulationCommands().valid);
            for (int channel = 0; channel < 2; ++channel) {
                CrossChannelData output;
                ASSERT_TRUE(fcc->getRedundancyManager()->getChannelCrossChannelData(channel, output));
                EXPECT_EQ(output.mode_commands.active_mode, mode);
                EXPECT_DOUBLE_EQ(output.mode_commands.target_heading_deg, heading);
                EXPECT_DOUBLE_EQ(output.mode_commands.target_altitude_ft, altitude);
                EXPECT_DOUBLE_EQ(output.mode_commands.target_vertical_speed_fpm, vertical_speed);
            }
            return;
        } while (std::chrono::steady_clock::now() < deadline);
        FAIL() << "No scheduled command for heading " << heading
               << ", altitude " << altitude << " and vertical speed " << vertical_speed;
    };
    ASSERT_NO_FATAL_FAILURE(awaitSelection(AutopilotMode::NONE, 0, 0, 0));
    ASSERT_TRUE(panel.enqueueModeRequest(selection));
    panel.update(0.02);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::HEADING_HOLD);
    ASSERT_NO_FATAL_FAILURE(awaitSelection(AutopilotMode::HEADING_HOLD, 45, 6000, 500));
    const auto selectTargets = [&](uint16_t heading, uint32_t altitude, int16_t vertical_speed) {
        panel.setSelectedHeading(heading);
        panel.setSelectedAltitude(altitude);
        panel.setSelectedVerticalSpeed(vertical_speed);
        awaitSelection(AutopilotMode::HEADING_HOLD, heading, altitude, vertical_speed);
    };
    ASSERT_NO_FATAL_FAILURE(selectTargets(0, 0, 0));
    ASSERT_NO_FATAL_FAILURE(selectTargets(90, 8000, -700));
    ASSERT_NO_FATAL_FAILURE(selectTargets(0, 0, 0));
    selection.action = pilot_interfaces::MCPModeAction::DISENGAGE;
    ASSERT_TRUE(panel.enqueueModeRequest(selection));
    panel.update(0.02);
    ASSERT_EQ(director.getActiveMode(), AutopilotMode::NONE);
    ASSERT_NO_FATAL_FAILURE(awaitSelection(AutopilotMode::NONE, 0, 0, 0));
    EXPECT_EQ(receiver->getStatistics().rejected_messages, 0U);
}

TEST_F(FCCPublishedStateTest, OldestContributorLimitsAcceptanceAndContinuedUse) {
    RecordProperty("requirements", "FR-FCC-02 PR-FCC-02 FR-SIF-06 PR-SIF-04");
    FlightControlComputer fcc(config);
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc.setTargets(1352.0, 90.0);
    ASSERT_NO_FATAL_FAILURE(publish(20ms));
    ASSERT_EQ(publication.state.oldest_contributing_sample, channels[0].timestamp);
    std::this_thread::sleep_until(channels[0].timestamp + FlightControlComputer::maximum_publication_age);
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, channels),
              StatusCode::ERROR_TIMING_VIOLATION);
    EXPECT_FALSE(fcc.isHealthy());
    ASSERT_NO_FATAL_FAILURE(publish(5ms));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    EXPECT_TRUE(fcc.isHealthy());
    ASSERT_TRUE(fcc.evaluateSimulationCommands().valid);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (!fcc.getAutopilotCommands().valid && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
        ASSERT_NO_FATAL_FAILURE(publish(5ms));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }
    ASSERT_TRUE(fcc.getAutopilotCommands().valid);
    std::this_thread::sleep_until(channels[0].timestamp + FlightControlComputer::maximum_publication_age);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    EXPECT_FALSE(fcc.isHealthy());
    while (fcc.getAutopilotCommands().valid && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(2ms);
    }
    EXPECT_FALSE(fcc.getAutopilotCommands().valid);
    EXPECT_FALSE(fcc.getControlCommands().valid);
    ASSERT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(fcc.evaluateSimulationCommands().valid);
}

TEST_F(FCCPublishedStateTest, RoutesDirectInputsByConfiguredSourceIdentity) {
    RecordProperty("requirements", "FR-FCC-02 PR-FCC-02 SR-FCC-04 SR-FCC-05 CR-PT-02");
    FlightControlComputer fcc(config);
    ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    channels[1].airspeed_knots = channels[1].state.airspeed = 157.0;
    const auto now = std::chrono::steady_clock::now() - 20ms;
    for (auto& sample : channels) {
        sample.timestamp = sample.state.timestamp = sample.fusion_metadata.fusion_time = now;
    }

    channels[1].state.oldest_contributing_sample = now - 10ms;
    SensorData accepted;
    ASSERT_EQ(fcc.updateRedundantSensorData({channels[1], channels[0]}, &accepted), StatusCode::OK);
    EXPECT_EQ(accepted.fusion_metadata.source_id, sources[0]);
    EXPECT_EQ(accepted.timestamp, now);
    EXPECT_EQ(accepted.state.oldest_contributing_sample, now - 10ms);
    channels[0].fusion_metadata.valid = false;
    channels[0].timestamp = TimePoint{};
    channels[0].state.oldest_contributing_sample = now - 20ms;
    channels[1].state.oldest_contributing_sample = now + 10ms;
    channels[1].timestamp = channels[1].state.timestamp =
        channels[1].fusion_metadata.fusion_time = now + 20ms;
    ASSERT_EQ(fcc.updateRedundantSensorData({channels[1], channels[0]}, &accepted), StatusCode::OK);
    EXPECT_EQ(accepted.fusion_metadata.source_id, sources[1]);
    EXPECT_EQ(accepted.state.oldest_contributing_sample, now + 10ms);
    EXPECT_DOUBLE_EQ(accepted.state.airspeed, channels[1].state.airspeed);
    EXPECT_DOUBLE_EQ(fcc.getLastReasonablenessResults().at("airspeed").actual_rate, 0.0);

    EXPECT_EQ(fcc.updateRedundantSensorData({channels[1], channels[1]}, &accepted),
              StatusCode::ERROR_INVALID_SOURCE);
    channels[0].fusion_metadata.source_id = "unknown_bus";
    EXPECT_EQ(fcc.updateRedundantSensorData(channels, &accepted), StatusCode::ERROR_INVALID_SOURCE);
    EXPECT_EQ(accepted.fusion_metadata.source_id, sources[1]);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, CriticalAoAMonitoringSurvivesRejectedFCCInputs) {
    RecordProperty("requirements", "SR-FEP-04 DR-FEP-04 SR-FEP-06");
    FlightControlComputer fcc(config);
    ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    auto fep = std::make_shared<StandardFEP>(config);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    fcc.setFEP(fep);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    for (auto& channel : channels) {
        channel.aoa_deg = channel.state.angle_of_attack = 18.0;
        channel.state.sensor_status.aoa_primary_deg = 18.0;
        channel.state.sensor_status.aoa_secondary_deg = 18.0;
    }
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fep->updateFromValidatedPublication(publication), StatusCode::OK);
    EXPECT_TRUE(fep->getProtectionStatus(LimitType::MAX_AOA).active);

    auto invalid = channels;
    invalid[0] = channels[1];
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, invalid), StatusCode::ERROR_INVALID_SOURCE);
    invalid[1].fusion_metadata.source_id = "unknown";
    EXPECT_EQ(fcc.updatePublishedAircraftState(publication, invalid), StatusCode::ERROR_INVALID_SOURCE);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    EXPECT_TRUE(fep->isProtectionStateCurrentFor(publication.state));
    EXPECT_TRUE(fep->getProtectionStatus(LimitType::MAX_AOA).active);
    EXPECT_EQ(fep->getInterventionTimingEvidence().delivered_events, 0U);

    auto reversed = channels;
    std::swap(reversed[0], reversed[1]);
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, reversed), StatusCode::OK);
    const auto accepted = fcc.getPublishedAircraftState();
    ASSERT_TRUE(accepted);
    EXPECT_TRUE(fep->isProtectionStateCurrentFor(*accepted));
}

TEST(FCCDisplayModesTest, InvalidEngagementClearsBothAxesWithoutHidingProtection) {
    RecordProperty("requirements", "IR-AFDM-03 SR-AFDM-05 IR-FCC-04");
    class DisplayBus final : public avionics::ARINC429Interface {
    public:
        DisplayBus() : ARINC429Interface(Config{}) {}
        StatusCode transmitWord(const avionics::ARINC429Word& word) override {
            if (word.getLabel() == static_cast<uint8_t>(DisplayStatusLabel::ACTIVE_LATERAL_MODE) ||
                word.getLabel() == static_cast<uint8_t>(DisplayStatusLabel::ACTIVE_VERTICAL_MODE) ||
                word.getLabel() == static_cast<uint8_t>(DisplayStatusLabel::ARMED_MODES)) {
                modes.emplace(word.getLabel(), word);
            }
            return ARINC429Interface::transmitWord(word);
        }
        std::map<uint8_t, avionics::ARINC429Word> modes;
    };

    CockpitDisplayStatusInterface display;
    DisplayStatusConfig config;
    config.update_interval = 20ms;
    ASSERT_EQ(display.initialize(config), StatusCode::OK);
    auto bus = std::make_shared<DisplayBus>();
    ASSERT_TRUE(bus->usesSimulationBackend());
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    display.setARINC429Interface(bus);
    DisplayStatusData status;
    status.data_valid = true;
    status.health_status.status.bits.data_valid = 1;
    status.health_status.status.bits.secondary_channel_ok = 1;
    auto& engagement = status.engagement_status.status.bits;
    engagement.ap_engaged = 1;
    engagement.fd_active = 1;
    engagement.stall_warning = 1;
    engagement.data_valid = 1;
    status.active_vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    status.active_lateral_mode = AutopilotMode::HEADING_HOLD;
    status.armed_vertical_mode = AutopilotMode::VNAV;
    status.armed_lateral_mode = AutopilotMode::LNAV;
    ASSERT_EQ(display.updateStatusData(status), StatusCode::OK);
    EXPECT_TRUE(CockpitDisplayStatusInterface::hasUsableModeStatus(display.getCurrentStatus()));

    engagement.fcc_fault = 1;
    ASSERT_EQ(display.updateStatusData(status), StatusCode::OK);
    const auto cleared = display.getCurrentStatus();
    EXPECT_TRUE(cleared.engagement_status.status.bits.stall_warning);
    EXPECT_TRUE(cleared.health_status.status.bits.secondary_channel_ok);
    EXPECT_FALSE(cleared.engagement_status.status.bits.ap_engaged);
    EXPECT_FALSE(cleared.engagement_status.status.bits.fd_active);
    EXPECT_FALSE(cleared.engagement_status.status.bits.data_valid);
    EXPECT_EQ(cleared.active_vertical_mode, AutopilotMode::NONE);
    EXPECT_EQ(cleared.active_lateral_mode, AutopilotMode::NONE);
    EXPECT_EQ(cleared.armed_vertical_mode, AutopilotMode::NONE);
    EXPECT_EQ(cleared.armed_lateral_mode, AutopilotMode::NONE);

    ASSERT_EQ(display.start(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (display.getMetrics().total_updates.load() == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    ASSERT_EQ(display.stop(), StatusCode::OK);
    EXPECT_EQ(display.getMetrics().failed_transmissions.load(), 0U);
    EXPECT_GT(display.getMetrics().successful_transmissions.load(), 0U);
    ASSERT_EQ(bus->modes.size(), 3U);
    for (const auto& entry : bus->modes) {
        EXPECT_EQ(entry.second.getSSM(), static_cast<uint8_t>(avionics::ARINC429SSM::NO_COMPUTED_DATA));
        EXPECT_EQ(entry.second.getData(), 0U);
        EXPECT_TRUE(entry.second.validateParity());
        EXPECT_FALSE(entry.second.isValid());
    }
    auto corrupted = bus->modes.begin()->second;
    corrupted.raw_word ^= avionics::ARINC429Word::PARITY_MASK;
    EXPECT_EQ(bus->transmitWord(corrupted), StatusCode::INVALID_PARAMETER);
    auto nonempty = bus->modes.begin()->second;
    nonempty.setData(1U);
    nonempty.calculateParity();
    EXPECT_EQ(bus->transmitWord(nonempty), StatusCode::INVALID_PARAMETER);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
    engagement.fcc_fault = 0;
    status.timestamp = std::chrono::steady_clock::now();
    ASSERT_EQ(display.updateStatusData(status), StatusCode::OK);
    EXPECT_EQ(display.getCurrentStatus().armed_lateral_mode, AutopilotMode::LNAV);
}

TEST_F(FCCPublishedStateTest, MissingPrimaryRetainsSecondaryIdentityAndSingleChannelControl) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-05 SR-FCC-03 SR-FCC-05 FR-SIF-07 IR-SIF-04");
    FlightControlComputer fcc(config);
    ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    fcc.setCockpitDisplayStatusInterface(display);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc.setTargets(1355.0, 90.0);
    ASSERT_NO_FATAL_FAILURE(publish(200ms, false, true));
    ASSERT_EQ(publication.metadata.contributing_sources, std::vector<std::string>{sources[1]});
    ASSERT_EQ(publication.state.oldest_contributing_sample, channels[1].timestamp);
    const auto& status = publication.state.sensor_status;
    EXPECT_EQ(status.countValidPhysicalAoASensors(), 1);
    EXPECT_FALSE(status.aoa_primary_valid);
    EXPECT_FALSE(status.aoa_primary_reading_available);
    EXPECT_FALSE(status.airspeed_primary_valid);
    EXPECT_FALSE(status.airspeed_standby_valid);
    EXPECT_TRUE(status.aoa_secondary_valid && status.airspeed_secondary_valid);
    EXPECT_TRUE(status.aoa_degraded && status.airspeed_degraded);
    EXPECT_EQ(status.aoa_secondary_sensor_id, "right_vane");
    auto swapped = channels;
    std::swap(swapped[0], swapped[1]);
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, swapped), StatusCode::OK);
    const auto timing = fcc.getSensorReasonablenessStatistics();
    EXPECT_EQ(timing.at("timed_discrepancies"), 1.0);
    EXPECT_GE(timing.at("max_discrepancy_detection_ms"), 200.0);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    while (!fcc.getAutopilotCommands().valid && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
        ASSERT_NO_FATAL_FAILURE(publish(200ms, false, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }
    DisplayStatusData display_status;
    const auto status_deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < status_deadline) {
        display_status = fcc.getCurrentDisplayStatus();
        if (!display_status.health_status.status.bits.primary_channel_ok &&
            display_status.health_status.status.bits.secondary_channel_ok) {
            break;
        }
        std::this_thread::sleep_for(5ms);
        ASSERT_NO_FATAL_FAILURE(publish(200ms, false, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }
    EXPECT_FALSE(display_status.health_status.status.bits.primary_channel_ok);
    EXPECT_TRUE(display_status.health_status.status.bits.secondary_channel_ok);
    EXPECT_TRUE(display_status.engagement_status.status.bits.ap_single_channel);
    EXPECT_FALSE(display_status.engagement_status.status.bits.ap_dual_channel);
    EXPECT_TRUE(fcc.isHealthy());
    ASSERT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_TRUE(fcc.getAutopilotCommands().valid);
    display_status = fcc.getCurrentDisplayStatus();
    EXPECT_TRUE(display_status.engagement_status.status.bits.fcc_fault);
    EXPECT_FALSE(display_status.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(display_status.health_status.status.bits.secondary_channel_ok);
    EXPECT_EQ(architecture->getHealthyInstanceCount(), 1);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0x02U);
    EXPECT_FALSE(architecture->meetsRedundancyRequirements());
    SensorData input;
    uint64_t sequence{};
    EXPECT_FALSE(architecture->getInstance(0)->getLastSensorData(input, sequence));
    ASSERT_TRUE(architecture->getInstance(1)->getLastSensorData(input, sequence));
    EXPECT_EQ(input.origin, SensorDataOrigin::VALIDATED_SENSOR_SELECTION);
    EXPECT_EQ(input.fusion_metadata.origin, input.origin);
    EXPECT_EQ(input.fusion_metadata.source_id, sources[1]);
    EXPECT_DOUBLE_EQ(input.state.airspeed, channels[1].state.airspeed);
    EXPECT_EQ(architecture->stopAll(), StatusCode::OK);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, ZeroHardwareChannelsOverridesHealthyParentVoter) {
    RecordProperty("requirements", "IR-FCC-04 SR-FCC-05 VR-FCC-04");
    FlightControlComputer fcc(config);
    ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    auto display = std::make_shared<CockpitDisplayStatusInterface>();
    ASSERT_EQ(display->initialize(DisplayStatusConfig{}), StatusCode::OK);
    fcc.setCockpitDisplayStatusInterface(display);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc.setTargets(1350.0, 90.0);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    ASSERT_TRUE(fcc.isHealthy());

    ASSERT_EQ(architecture->startAll(), StatusCode::SUCCESS);
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    const auto first_vote_deadline = std::chrono::steady_clock::now() + 500ms;
    auto next_input = std::chrono::steady_clock::now() + 20ms;
    while (fcc.getActuatorDelivery().channel_mask != 0x03U &&
           std::chrono::steady_clock::now() < first_vote_deadline) {
        std::this_thread::sleep_until(next_input);
        ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
        next_input = channels[1].timestamp + 20ms;
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }
    ASSERT_EQ(fcc.getActuatorDelivery().channel_mask, 0x03U);

    ASSERT_EQ(architecture->getInstance(0)->stop(), StatusCode::OK);
    ASSERT_EQ(architecture->getInstance(1)->stop(), StatusCode::OK);

    DisplayStatusData status;
    status = fcc.getCurrentDisplayStatus();
    EXPECT_FALSE(status.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(status.health_status.status.bits.secondary_channel_ok);
    EXPECT_TRUE(status.engagement_status.status.bits.fcc_fault);
    EXPECT_FALSE(status.engagement_status.status.bits.ap_engaged);
    EXPECT_EQ(architecture->getHealthyChannelMask(), 0U);
    EXPECT_EQ(architecture->getHealthyInstanceCount(), 0);
    EXPECT_FALSE(fcc.isHealthy());
    const auto safe_state_deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < safe_state_deadline) {
        status = fcc.getCurrentDisplayStatus();
        if (fcc.isInSafeState() && status.engagement_status.status.bits.fcc_fault &&
            !status.health_status.status.bits.primary_channel_ok &&
            !status.health_status.status.bits.secondary_channel_ok) {
            break;
        }
        std::this_thread::sleep_for(5ms);
        ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    }
    EXPECT_TRUE(fcc.isInSafeState());
    EXPECT_TRUE(status.engagement_status.status.bits.fcc_fault);
    EXPECT_FALSE(status.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(status.health_status.status.bits.secondary_channel_ok);
    EXPECT_FALSE(status.health_status.status.bits.overall_healthy);
    DisplayStatusData output_status;
    const auto output_status_deadline = std::chrono::steady_clock::now() + 500ms;
    while (std::chrono::steady_clock::now() < output_status_deadline) {
        output_status = display->getCurrentStatus();
        if (!output_status.health_status.status.bits.primary_channel_ok &&
            !output_status.health_status.status.bits.secondary_channel_ok &&
            !output_status.engagement_status.status.bits.ap_engaged) {
            break;
        }
        std::this_thread::sleep_for(5ms);
    }
    EXPECT_FALSE(output_status.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(output_status.health_status.status.bits.secondary_channel_ok);
    EXPECT_FALSE(output_status.engagement_status.status.bits.ap_engaged);
    EXPECT_EQ(fcc.stop(), StatusCode::OK);
    EXPECT_FALSE(fcc.isHealthy());
    status = fcc.getCurrentDisplayStatus();
    EXPECT_FALSE(status.health_status.status.bits.primary_channel_ok);
    EXPECT_FALSE(status.health_status.status.bits.secondary_channel_ok);
    EXPECT_EQ(architecture->stopAll(), StatusCode::SUCCESS);
    EXPECT_EQ(display->shutdown(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, IsolatesFailedSourceBeforeFilteringAndResumesDualVoting) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-05 SR-FCC-05 FR-SIF-06 FR-SIF-07 DR-SIF-02");
    FlightControlComputer fcc(config);
    ASSERT_NO_FATAL_FAILURE(configureArchitecture(fcc));
    ASSERT_TRUE(connectSimulationMemoryProtection(fcc));
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(fcc.setMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    fcc.setTargets(1352.0, 90.0);
    const auto original = channels;
    auto next_frame = std::chrono::steady_clock::now();
    const auto deliver = [&] {
        // Keep both acquisition clocks advancing across a change of survivor.
        std::this_thread::sleep_until(next_frame);
        ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
        next_frame = channels[1].timestamp + 20ms;
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    };
    ASSERT_NO_FATAL_FAILURE(deliver());
    ASSERT_EQ(fcc.start(), StatusCode::OK);
    const auto waitForVote = [&](int count, int survivor) {
        const auto start = std::chrono::steady_clock::now();
        const auto deadline = start + 500ms;
        while (std::chrono::steady_clock::now() < deadline) {
            ASSERT_NO_FATAL_FAILURE(deliver());
            SensorData input;
            uint64_t sequence{};
            if (architecture->getHealthyInstanceCount() == count &&
                architecture->getInstance(survivor)->getLastSensorData(input, sequence) &&
                input.state.timestamp >= start && fcc.getAutopilotCommands().valid) {
                if (architecture) {
                    EXPECT_EQ(input.fusion_metadata.contributing_sources,
                              std::vector<std::string>{sources[survivor]});
                    EXPECT_EQ(input.state.sensor_status.countValidPhysicalAoASensors(), 1);
                    EXPECT_FALSE(input.fusion_metadata.degraded);
                    EXPECT_TRUE(input.fusion_metadata.rejected_sources.empty());
                    EXPECT_DOUBLE_EQ(input.state.airspeed, original[survivor].state.airspeed);
                } else {
                    EXPECT_EQ(input.fusion_metadata.contributing_sources.size(),
                              static_cast<size_t>(count));
                    EXPECT_EQ(input.state.sensor_status.countValidPhysicalAoASensors(), count);
                    if (count == 1) {
                        EXPECT_TRUE(input.fusion_metadata.degraded);
                        EXPECT_EQ(input.fusion_metadata.source_id, sources[survivor]);
                        EXPECT_EQ(input.fusion_metadata.rejected_sources,
                                  std::vector<std::string>{sources[1 - survivor]});
                        EXPECT_DOUBLE_EQ(input.state.airspeed,
                                         original[survivor].state.airspeed);
                    }
                }
                return;
            }
        }
        FAIL() << "No current vote for the expected number of channels " << count;
    };
    ASSERT_NO_FATAL_FAILURE(waitForVote(2, 0));
    channels[0].state.airspeed = std::numeric_limits<double>::quiet_NaN();
    ASSERT_NO_FATAL_FAILURE(waitForVote(1, 1));
    channels = original;
    ASSERT_NO_FATAL_FAILURE(waitForVote(2, 0));
    channels[1].fusion_metadata.valid = false;
    ASSERT_NO_FATAL_FAILURE(waitForVote(1, 0));
    channels = original;
    ASSERT_NO_FATAL_FAILURE(waitForVote(2, 1));
    ASSERT_EQ(fcc.stop(), StatusCode::OK);
    ASSERT_EQ(architecture->stopAll(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, ExcludedProbeCannotVoteAtStallProtectionUntilItRecovers) {
    RecordProperty("requirements", "FR-SIF-04 FR-SIF-05 FR-SIF-06 FR-FCC-02 SR-SP-05");
    FlightControlComputer fcc(config);
    StandardSPS sps(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);
    for (auto& channel : channels) {
        channel.state.roll_rate = 0.0;
        channel.state.sensor_status = SensorStatus{};
    }

    const auto deliver = [&](double primary_aoa, int expected_probes) {
        channels[0].aoa_deg = channels[0].state.angle_of_attack = primary_aoa;
        ASSERT_NO_FATAL_FAILURE(publish(0ms, true, true));
        ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
        const auto state = fcc.getPublishedAircraftState();
        ASSERT_TRUE(state);
        ASSERT_EQ(sps.update(*state), StatusCode::OK);
        EXPECT_EQ(sps.getFusedSensorData().valid_aoa_sensor_count, expected_probes);
        const auto vote = sps.getAoASensorVotingResult();
        EXPECT_EQ(vote.valid_sensor_count, expected_probes);
        EXPECT_EQ(vote.primary_contributed, expected_probes == 2);
        EXPECT_TRUE(vote.secondary_contributed);
        EXPECT_FALSE(vote.tertiary_contributed);
        EXPECT_EQ(state->sensor_status.aoa_primary_reading_available, expected_probes == 2);
        EXPECT_TRUE(state->sensor_status.aoa_secondary_reading_available);
        EXPECT_EQ(state->sensor_status.aoa_secondary_sensor_id, "right_vane");
        EXPECT_DOUBLE_EQ(state->sensor_status.aoa_secondary_deg, channels[1].aoa_deg);
    };

    ASSERT_NO_FATAL_FAILURE(deliver(2.9, 2));
    ASSERT_NO_FATAL_FAILURE(deliver(20.0, 1));
    EXPECT_EQ(publication.metadata.rejected_sources, std::vector<std::string>{sources[0]});
    EXPECT_EQ(publication.metadata.contributing_sources, std::vector<std::string>{sources[1]});
    EXPECT_DOUBLE_EQ(sps.getFusedSensorData().aoa_deg, channels[1].aoa_deg);
    ASSERT_NO_FATAL_FAILURE(deliver(2.9, 2));
    EXPECT_TRUE(publication.metadata.rejected_sources.empty());
}

AircraftState publishedStateWithConflictingProbes() {
    AircraftState published;
    published.origin = SensorDataOrigin::FUSED_STATE_ESTIMATE;
    published.timestamp = std::chrono::steady_clock::now();
    published.oldest_contributing_sample = published.timestamp;
    published.airspeed = 180.0;
    published.angle_of_attack = 4.0;
    auto& status = published.sensor_status;
    status.aoa_primary_reading_available = true;
    status.aoa_secondary_reading_available = true;
    status.aoa_primary_sensor_id = "left_vane";
    status.aoa_secondary_sensor_id = "right_vane";
    status.aoa_primary_timestamp = published.timestamp;
    status.aoa_secondary_timestamp = published.timestamp;
    status.aoa_primary_deg = 25.0;
    status.aoa_secondary_deg = 25.1;
    status.aoa_tertiary_sensor_id = "standby_vane";
    status.aoa_tertiary_timestamp = published.timestamp;
    status.aoa_tertiary_reading_available = true;
    status.aoa_tertiary_valid = true;
    status.aoa_tertiary_quality = 1.0;
    status.aoa_tertiary_deg = 25.2;
    status.aoa_degraded = true;
    status.airspeed_primary_kts = published.airspeed;
    status.airspeed_secondary_kts = published.airspeed;
    status.airspeed_standby_installed = false;
    status.airspeed_degraded = true;
    status.updateAggregateStatus();
    return published;
}

TEST_F(FCCPublishedStateTest, FEPUsesAcceptedAoAWhenDegradedPhysicalAndMonitorValuesDiffer) {
    RecordProperty("requirements", "FR-SIF-08 IR-FEP-01 IR-AFDM-06");
    StandardFEP fep(config);
    ASSERT_EQ(fep.initialize(), StatusCode::OK);
    fep.setLimit(LimitType::MAX_AOA, 12.0, 15.0);
    fep.setRedundantMonitoringEnabled(true);
    ASSERT_TRUE(fep.isRedundantMonitoringAvailable());

    AircraftState primary;
    primary.airspeed = 180.0;
    primary.angle_of_attack = 24.0;
    primary.attitude.roll = 0.0;
    AircraftState secondary = primary;
    secondary.angle_of_attack = 25.0;
    ASSERT_EQ(fep.updateRedundantMonitoring({primary, secondary}), StatusCode::OK);
    ASSERT_NEAR(fep.getRedundantMonitoring()->getVotedAOA(), 24.5, 0.5);

    const auto published = publishedStateWithConflictingProbes();
    ASSERT_EQ(fep.update(published), StatusCode::OK);
    ASSERT_TRUE(fep.isInDegradedMode());
    const auto limits = fep.getLimits();
    const auto max_aoa = std::find_if(limits.begin(), limits.end(), [](const auto& limit) {
        return limit.type == LimitType::MAX_AOA;
    });
    ASSERT_NE(max_aoa, limits.end());
    EXPECT_DOUBLE_EQ(max_aoa->current_value, published.angle_of_attack);

    ControlCommands request;
    request.elevator = -0.8;
    request.valid = true;
    const ControlCommands protected_commands = fep.protectCommands(request);
    EXPECT_DOUBLE_EQ(protected_commands.elevator, request.elevator);
}

TEST_F(FCCPublishedStateTest, SPSUsesAcceptedAoAForStallProtectionWithDegradedProbeVotes) {
    RecordProperty("requirements", "FR-SIF-08 IR-SP-01 IR-SP-02");
    StandardSPS sps(config);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    const auto published = publishedStateWithConflictingProbes();
    ASSERT_EQ(sps.update(published), StatusCode::OK);
    const AoASensorVotingResult vote = sps.getAoASensorVotingResult();
    ASSERT_TRUE(vote.voting_valid);
    EXPECT_EQ(vote.valid_sensor_count, 3);
    EXPECT_GT(vote.voted_aoa_deg, 24.0);
    EXPECT_EQ(sps.getState(), StallProtectionState::NORMAL);
    EXPECT_GT(sps.getAoAMargin(), 5.0);
}

TEST_F(FCCPublishedStateTest, FirstFusedCriticalAoAUsesSPSOnBothElevatorPaths) {
    RecordProperty("requirements",
        "FR-SP-05 PR-SP-03 IR-SP-04 IR-SP-05 SR-SP-05");
    auto fcc = std::make_shared<FlightControlComputer>(config);
    auto sps = std::make_shared<StandardSPS>(config);
    ASSERT_EQ(sps->initialize(), StatusCode::OK);
    ASSERT_TRUE(connectSimulationMemoryProtection(*fcc));
    fcc->setSPS(sps);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    auto* actuator_manager = fcc->getControlSurfaceActuatorManager();
    ASSERT_NE(actuator_manager, nullptr);

    auto adapter = avionics::ARINC429SensorInputAdapterFactory::createDualRedundant(sources);
    ASSERT_TRUE(adapter);
    ASSERT_EQ(adapter->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter->connectFCC(fcc,
        avionics::ARINC429SensorInputAdapter::FCCConnection::MONITORING_ONLY), StatusCode::OK);

    for (auto& channel : channels) {
        channel.aoa_deg = channel.state.angle_of_attack = 21.0;
    }
    ASSERT_NO_FATAL_FAILURE(publish(0ms, true, true));
    ASSERT_DOUBLE_EQ(publication.state.angle_of_attack, 21.0);
    const TimePoint critical_aoa_time = publication.state.timestamp;
    ASSERT_EQ(adapter->updateFCCWithPublishedState(publication, channels), StatusCode::OK);
    ControlCommands neutral_pilot_input;
    neutral_pilot_input.elevator = 0.0;
    neutral_pilot_input.valid = true;
    ASSERT_EQ(fcc->setPilotInputs(neutral_pilot_input), StatusCode::OK);
    ASSERT_EQ(fcc->start(), StatusCode::OK);

    const auto deadline = critical_aoa_time + 1s;
    FCCActuatorDelivery delivery;
    while (std::chrono::steady_clock::now() < deadline) {
        delivery = fcc->getActuatorDelivery();
        if (delivery.cycle_id != 0U) break;
        std::this_thread::sleep_for(1ms);
    }

    ASSERT_NE(delivery.cycle_id, 0U);
    EXPECT_FALSE(sps->getStickPusherStatus().active);

    std::this_thread::sleep_for(20ms);
    ASSERT_NO_FATAL_FAILURE(publish(0ms, true, true));
    const TimePoint second_critical_aoa_time = publication.state.timestamp;
    ASSERT_GT(second_critical_aoa_time, critical_aoa_time);
    ASSERT_EQ(fcc->setPilotInputs(neutral_pilot_input), StatusCode::OK);
    ASSERT_EQ(adapter->updateFCCWithPublishedState(publication, channels), StatusCode::OK);

    while (std::chrono::steady_clock::now() < deadline) {
        delivery = fcc->getActuatorDelivery();
        const auto current_commands = fcc->getControlCommands();
        if (sps->getStickPusherStatus().active &&
            delivery.sample_time == second_critical_aoa_time &&
            current_commands.valid && current_commands.elevator > 0.0) {
            break;
        }
        std::this_thread::sleep_for(1ms);
    }

    delivery = fcc->getActuatorDelivery();
    const auto pusher = sps->getStickPusherStatus();
    const auto commands = fcc->getControlCommands();
    const auto outputs = actuator_manager->getCurrentCommands();
    std::map<ControlSurfaceType, unsigned> elevator_paths;
    for (const auto& output : outputs) {
        if (output.surface_type != ControlSurfaceType::ELEVATOR_LEFT &&
            output.surface_type != ControlSurfaceType::ELEVATOR_RIGHT) {
            continue;
        }
        EXPECT_TRUE(output.command_valid);
        EXPECT_TRUE(output.actuator_healthy);
        EXPECT_TRUE(std::isfinite(output.command.position));
        EXPECT_GT(output.command.position, 0.0);
        elevator_paths[output.surface_type] |= output.redundant_path ? 2U : 1U;
    }
    EXPECT_TRUE(fcc->isHealthy());
    EXPECT_FALSE(fcc->isInSafeState());
    EXPECT_EQ(fcc->getMode(), AutopilotMode::NONE);
    EXPECT_TRUE(pusher.active);
    EXPECT_FALSE(pusher.activation_failed);
    EXPECT_GE(pusher.start_time, second_critical_aoa_time);
    EXPECT_LE(pusher.start_time - critical_aoa_time, 1s);
    EXPECT_EQ(delivery.source, FCCActuatorSource::CHANNEL_VOTE);
    EXPECT_EQ(delivery.channel_mask, 3U);
    EXPECT_EQ(delivery.sample_time, second_critical_aoa_time);
    EXPECT_GE(delivery.accepted_at, second_critical_aoa_time);
    EXPECT_LE(delivery.accepted_at - critical_aoa_time, 1s);
    EXPECT_NE(delivery.actuator_path_mask, 0U);
    EXPECT_EQ(elevator_paths[ControlSurfaceType::ELEVATOR_LEFT], 3U);
    EXPECT_EQ(elevator_paths[ControlSurfaceType::ELEVATOR_RIGHT], 3U);
    ASSERT_TRUE(commands.valid);
    EXPECT_TRUE(std::isfinite(commands.elevator));
    EXPECT_GT(commands.elevator, 0.0);
    EXPECT_GT(actuator_manager->getTimingMetrics().at("total_commands_sent"), 0.0);
    EXPECT_EQ(fcc->stop(), StatusCode::OK);
    EXPECT_EQ(adapter->shutdown(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, SPSDoesNotRevivePublishedAoAAfterEveryProbeWasRejected) {
    RecordProperty("requirements", "FR-SIF-08 IR-SP-01 IR-SP-02");
    StandardSPS sps(config);
    ASSERT_EQ(sps.initialize(), StatusCode::OK);

    auto published = publishedStateWithConflictingProbes();
    published.airspeed = 0.0;
    published.sensor_status.any_airspeed_valid = false;
    published.sensor_status.any_aoa_valid = false;
    published.sensor_status.all_aoa_invalid = true;

    ASSERT_EQ(sps.update(published), StatusCode::OK);
    EXPECT_TRUE(sps.getAoASensorVotingResult().voting_valid);
    EXPECT_GT(sps.getAoASensorVotingResult().voted_aoa_deg, 24.0);
    EXPECT_DOUBLE_EQ(sps.getAoAMargin(), 0.0);
}

TEST_F(FCCPublishedStateTest, LosingTheNewestSourceCannotRepublishAnOlderSurvivor) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-05 SR-FCC-05 FR-SIF-06 FR-SIF-07 DR-SIF-02");
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    const auto last = publication;
    ASSERT_EQ(last.state.timestamp, channels[1].timestamp);
    ASSERT_LT(channels[0].timestamp, last.state.timestamp);
    channels[1].fusion_metadata.valid = false;
    EXPECT_EQ(fusion.updateWithIndependentSources({
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}}), StatusCode::ERROR_INVALID_STATE);
    const auto retained = fusion.getLatestPublishedState();
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained->sequence_number, last.sequence_number);
    EXPECT_EQ(retained->published_at, last.published_at);
    EXPECT_EQ(retained->state.timestamp, last.state.timestamp);

    std::this_thread::sleep_until(last.state.timestamp + 20ms);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    EXPECT_EQ(publication.sequence_number, last.sequence_number + 1);
    EXPECT_GT(publication.state.timestamp, last.state.timestamp);
    EXPECT_EQ(publication.state.timestamp, channels[0].timestamp);
    EXPECT_EQ(publication.state.oldest_contributing_sample, channels[0].timestamp);
    EXPECT_EQ(publication.metadata.contributing_sources, std::vector<std::string>{sources[0]});
}

TEST_F(FCCPublishedStateTest, FilterFailurePublishesOnlyFreshValidatedAgreeingSource) {
    RecordProperty("requirements", "FR-AFDM-08 FR-FCC-02 IR-FCC-05 SR-FCC-05 FR-SIF-06");
    for (auto& channel : channels) channel.state.flight_phase = FlightPhase::APPROACH;

    auto fcc = std::make_shared<FlightControlComputer>(config);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    ASSERT_EQ(fcc->setMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    fcc->setTargets(1352.0, 90.0);
    auto director_link = std::make_shared<AFDMFCCCommandInterface>();
    ASSERT_EQ(director_link->initialize(), StatusCode::OK);
    AutopilotFlightDirector director(config);
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    ASSERT_EQ(director.setFCCCommandInterface(director_link), StatusCode::OK);
    ASSERT_EQ(director.setScheduledAircraftStateSource(fcc), StatusCode::OK);

    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));

    DataFusionManager failed_filter_fusion;
    ASSERT_EQ(failed_filter_fusion.addFilter(
                  std::make_unique<RuntimeFailureFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(failed_filter_fusion.addFilter(
                  std::make_unique<RuntimeFailureFusionFilter>(2)), StatusCode::OK);
    ASSERT_EQ(failed_filter_fusion.initialize(), StatusCode::OK);
    const std::vector<DataFusionManager::SensorChannelInput> startup_inputs{
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(failed_filter_fusion.updateWithIndependentSources(startup_inputs), StatusCode::OK);
    ASSERT_EQ(failed_filter_fusion.getLatestPublishedState()->metadata.contributing_sources.size(), 2U);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    std::vector<DataFusionManager::SensorChannelInput> inputs{
        {sources[0], channels[0], false, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(failed_filter_fusion.updateWithIndependentSources(inputs), StatusCode::OK);
    const auto single_source = failed_filter_fusion.getLatestPublishedState();
    ASSERT_TRUE(single_source);
    ASSERT_EQ(single_source->metadata.contributing_sources.size(), 1U);
    EXPECT_EQ(single_source->metadata.contributing_sources.front(), sources[1]);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    inputs = {{sources[0], channels[0], false, "left_vane"},
              {sources[1], channels[1], true, "right_vane"}};
    const std::vector<SensorData> runtime_channels{channels[0], channels[1]};
    ASSERT_EQ(failed_filter_fusion.updateWithIndependentSources(inputs), StatusCode::OK);
    const auto degraded = failed_filter_fusion.getLatestPublishedState();
    ASSERT_TRUE(degraded);
    ASSERT_TRUE(AircraftStatePublisher::isFreshForControl(degraded->state));
    ASSERT_TRUE(AircraftStatePublisher::isValidPublication(
        degraded->state, degraded->metadata));
    ASSERT_TRUE(AircraftStatePublisher::hasValidCriticalSensors(degraded->state));
    EXPECT_TRUE(degraded->metadata.degraded);
    ASSERT_EQ(degraded->metadata.contributing_sources.size(), 1U);
    EXPECT_EQ(degraded->metadata.contributing_sources.front(), sources[1]);
    EXPECT_EQ(degraded->metadata.rejected_sources, std::vector<std::string>{sources[0]});
    EXPECT_EQ(degraded->state.sensor_status.countValidPhysicalAoASensors(), 1);
    EXPECT_TRUE(degraded->state.sensor_status.aoa_degraded);
    EXPECT_TRUE(degraded->state.sensor_status.airspeed_degraded);
    EXPECT_EQ(degraded->state.timestamp, channels[1].timestamp);
    EXPECT_EQ(degraded->state.oldest_contributing_sample, channels[1].timestamp);

    ASSERT_EQ(fcc->updatePublishedAircraftState(*degraded, runtime_channels), StatusCode::OK);
    const auto accepted = fcc->getPublishedAircraftState();
    ASSERT_TRUE(accepted);
    EXPECT_EQ(accepted->timestamp, degraded->state.timestamp);
    EXPECT_TRUE(accepted->sensor_status.aoa_degraded);
    EXPECT_TRUE(accepted->sensor_status.airspeed_degraded);
    EXPECT_TRUE(fcc->evaluateSimulationCommands().valid);

    ASSERT_EQ(director.engageMode(AutopilotMode::GO_AROUND), StatusCode::OK);
    EXPECT_EQ(director.getActiveMode(), AutopilotMode::GO_AROUND);
    EXPECT_GT(director.getSensorValidationStatistics().successful_validations, 0U);

    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    inputs = {{sources[0], channels[0], false, "left_vane"},
              {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(failed_filter_fusion.updateWithIndependentSources(inputs), StatusCode::OK);
    const auto consecutive_degraded = failed_filter_fusion.getLatestPublishedState();
    ASSERT_TRUE(consecutive_degraded);
    EXPECT_GT(consecutive_degraded->state.timestamp, degraded->state.timestamp);
    EXPECT_EQ(consecutive_degraded->metadata.contributing_sources,
              std::vector<std::string>{sources[1]});
    EXPECT_EQ(failed_filter_fusion.updateWithIndependentSources(inputs),
              StatusCode::ERROR_TIMING_VIOLATION);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    inputs = {{sources[0], channels[0], false, "left_vane"},
              {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(failed_filter_fusion.setFilterWeight(1U, 0.0), StatusCode::OK);
    EXPECT_EQ(failed_filter_fusion.updateWithIndependentSources(inputs), StatusCode::ERROR_SENSOR_FAILURE);
    ASSERT_EQ(failed_filter_fusion.setFilterWeight(1U, 1.0), StatusCode::OK);

    auto discrepant_inputs = inputs;
    discrepant_inputs[0].valid = true;
    discrepant_inputs[0].sensor_data.state.airspeed =
        discrepant_inputs[1].sensor_data.state.airspeed + FaultDetector::SENSOR_TOLERANCE_AIRSPEED + 1.0;
    discrepant_inputs[0].sensor_data.airspeed_knots =
        discrepant_inputs[0].sensor_data.state.airspeed;
    EXPECT_EQ(failed_filter_fusion.updateWithIndependentSources(discrepant_inputs),
              StatusCode::ERROR_SENSOR_FAILURE);
    const auto retained = failed_filter_fusion.getLatestPublishedState();
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained->sequence_number, consecutive_degraded->sequence_number);

    DataFusionManager stale_filter_fusion;
    ASSERT_EQ(stale_filter_fusion.addFilter(
                  std::make_unique<StaleControlFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(stale_filter_fusion.addFilter(
                  std::make_unique<StaleControlFusionFilter>()), StatusCode::OK);
    ASSERT_EQ(stale_filter_fusion.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    const std::vector<DataFusionManager::SensorChannelInput> fresh_startup_inputs{
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(stale_filter_fusion.updateWithIndependentSources(fresh_startup_inputs), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    const std::vector<DataFusionManager::SensorChannelInput> stale_inputs{
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}};
    ASSERT_EQ(stale_filter_fusion.updateWithIndependentSources(stale_inputs), StatusCode::OK);
    const auto stale_recovery = stale_filter_fusion.getLatestPublishedState();
    ASSERT_TRUE(stale_recovery);
    EXPECT_EQ(stale_recovery->state.airspeed, channels[1].state.airspeed);
    EXPECT_NE(stale_recovery->state.airspeed, 50.0);
    EXPECT_EQ(stale_recovery->state.timestamp, channels[1].timestamp);
    EXPECT_TRUE(stale_recovery->metadata.degraded);
}

TEST_F(FCCPublishedStateTest, InvalidProducerCannotRefreshAnEarlierPublication) {
    RecordProperty("requirements", "FR-FCC-02 FR-SIF-06 FR-SIF-08 PR-SIF-04");
    FlightControlComputer fcc(config);
    ASSERT_EQ(fcc.initialize(), StatusCode::OK);
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    const auto before = publication;
    auto bad = channels;
    bad[0].state.attitude.pitch = std::numeric_limits<double>::quiet_NaN();
    bad[1].fusion_metadata.confidence = 0.0;
    EXPECT_NE(fusion.updateWithIndependentSources({
        {sources[0], bad[0], true, "left_vane"}, {sources[1], bad[1], true, "right_vane"}}),
        StatusCode::OK);
    const auto retained = fusion.getLatestPublishedState();
    ASSERT_TRUE(retained);
    EXPECT_EQ(retained->sequence_number, before.sequence_number);
    EXPECT_EQ(retained->published_at, before.published_at);
    std::this_thread::sleep_until(before.state.oldest_contributing_sample +
                                  FlightControlComputer::maximum_publication_age);
    EXPECT_FALSE(fcc.getPublishedAircraftState());
    ASSERT_NO_FATAL_FAILURE(publish(1ms, true, true));
    ASSERT_EQ(fcc.updatePublishedAircraftState(publication, channels), StatusCode::OK);
    EXPECT_TRUE(fcc.getPublishedAircraftState());
}

TEST_F(FCCPublishedStateTest, SerializesOnlyRepresentedSensorFieldsAndTheirValidity) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 IR-FCC-05 FR-SIF-06");
    using namespace avionics;
    auto input = channels[0];
    input.state.sensor_status.aoa_primary_sensor_id = std::string(300, 'x');
    input.state.sensor_status.aoa_primary_valid = false;
    input.state.sensor_status.updateAggregateStatus();
    input.state.pitch_rate = -1.25;
    input.state.yaw_rate = 0.375;
    input.signalQuality = 0.875;
    input.gps_valid = true;
    const auto message = arinc629_utils::createSensorDataMessage(input);
    ASSERT_TRUE(message.isValid());
    ASSERT_EQ(message.header.data_length, 64);
    EXPECT_EQ(message.data[0], 0x43);
    EXPECT_EQ(message.data[1], 0x1B);
    const auto received = ARINC629Message::deserialize(message.serialize());
    const auto output = arinc629_utils::parseSensorDataMessage(received);
    EXPECT_EQ(output.timestamp, received.timestamp);
    EXPECT_EQ(output.origin, input.origin);
    EXPECT_EQ(output.state.sensor_validity_flags, input.state.sensor_validity_flags);
    EXPECT_TRUE(output.airspeed_valid && output.altitude_valid && output.aoa_valid);
    EXPECT_TRUE(output.attitude_valid && output.rates_valid);
    EXPECT_FALSE(output.gps_valid);
    EXPECT_FALSE(output.fusion_metadata.valid);
    EXPECT_FALSE(output.state.sensor_status.aoa_primary_valid);
    EXPECT_TRUE(output.state.sensor_status.aoa_secondary_valid);
    EXPECT_TRUE(output.state.sensor_status.aoa_primary_sensor_id.empty());
    EXPECT_DOUBLE_EQ(output.airspeed_knots, input.state.airspeed);
    EXPECT_DOUBLE_EQ(output.altitude_ft, input.state.altitude);
    EXPECT_DOUBLE_EQ(output.aoa_deg, input.state.angle_of_attack);
    EXPECT_DOUBLE_EQ(output.state.pitch_rate, input.state.pitch_rate);
    EXPECT_DOUBLE_EQ(output.state.yaw_rate, input.state.yaw_rate);
    EXPECT_DOUBLE_EQ(output.signalQuality, input.signalQuality);
    const auto flight = arinc629_utils::createFlightControlMessage(input.state);
    ASSERT_TRUE(flight.isValid());
    ASSERT_EQ(flight.header.data_length, 32);
    EXPECT_TRUE(std::equal(flight.data.begin(), flight.data.begin() + 32, message.data.begin()));
    const auto state = arinc629_utils::parseFlightControlMessage(flight);
    EXPECT_DOUBLE_EQ(state.airspeed, input.state.airspeed);
    EXPECT_DOUBLE_EQ(state.altitude, input.state.altitude);
    EXPECT_DOUBLE_EQ(state.attitude.pitch, input.state.attitude.pitch);
    EXPECT_DOUBLE_EQ(state.pitch_rate, input.state.pitch_rate);
}

TEST_F(FCCPublishedStateTest, RejectsMalformedAndNonfiniteSensorMessages) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 VR-SIF-02");
    using namespace avionics;
    auto message = arinc629_utils::createSensorDataMessage(channels[0]);
    ASSERT_TRUE(message.isValid());
    const auto check = [](const ARINC629Message& candidate) {
        const auto invalid = arinc629_utils::parseSensorDataMessage(candidate);
        EXPECT_FALSE(invalid.airspeed_valid || invalid.altitude_valid ||
                     invalid.attitude_valid || invalid.aoa_valid || invalid.rates_valid);
        EXPECT_EQ(invalid.timestamp, TimePoint{});
        EXPECT_EQ(invalid.state.sensor_validity_flags, 0U);
        EXPECT_FALSE(invalid.state.sensor_status.any_airspeed_valid);
        EXPECT_FALSE(invalid.state.sensor_status.any_aoa_valid);
    };
    auto corrupt = message;
    corrupt.data[4] ^= 1U;
    check(corrupt);
    for (const auto length : {0, 1, 32, 63, 65, 255}) {
        corrupt = message;
        corrupt.header.data_length = static_cast<uint8_t>(length);
        corrupt.calculateCRC();
        check(corrupt);
    }
    for (const auto offset : {0, 32, 36, 40, 44, 48, 52, 60, 61, 62, 63}) {
        corrupt = message;
        corrupt.data[offset] = 0xFF;
        if (offset < 60) corrupt.data[offset + 1] = 0xFF;
        corrupt.calculateCRC();
        check(corrupt);
    }
    const auto with_field = [&](std::size_t offset, uint32_t bits) {
        auto candidate = message;
        for (std::size_t i = 0; i < 4; ++i) {
            candidate.data[offset + i] = static_cast<uint8_t>(bits >> (24 - 8 * i));
        }
        candidate.calculateCRC();
        return candidate;
    };
    check(with_field(48, 0x43B50000U));  // Heading of 362 degrees
    check(with_field(52, 0xBF800000U));  // Quality below zero
    check(with_field(52, 0x40000000U));  // Quality above one
    for (uint32_t value : {0U, 0x3F800000U}) {
        const auto edge = arinc629_utils::parseSensorDataMessage(with_field(52, value));
        EXPECT_EQ(edge.timestamp, message.timestamp);
        EXPECT_DOUBLE_EQ(edge.signalQuality, value == 0 ? 0.0 : 1.0);
    }
    corrupt = message;
    corrupt.header.message_id = static_cast<uint16_t>(ARINC629MessageID::FCC_STATUS);
    corrupt.calculateCRC();
    check(corrupt);
    EXPECT_EQ(arinc629_utils::parseFlightControlMessage(corrupt).sensor_validity_flags, 0U);
    channels[0].state.airspeed = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(arinc629_utils::createSensorDataMessage(channels[0]).isValid());
    EXPECT_FALSE(arinc629_utils::createFlightControlMessage(channels[0].state).isValid());
}

TEST_F(FCCPublishedStateTest, BusQueueCannotRefreshOldOrReplayedMeasurements) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 PR-SIF-04");
    using namespace avionics;
    auto adapter = ARINC429SensorInputAdapterFactory::createSingleChannel();
    ASSERT_EQ(adapter->initialize(), StatusCode::OK);
    ARINC429Interface::Config bus_config;
    bus_config.port_name = sources[0];
    bus_config.data_rate = ARINC429DataRate::HIGH_SPEED;
    auto bus = std::make_shared<ARINC429Interface>(bus_config);
    ASSERT_EQ(bus->initialize(), StatusCode::OK);
    ASSERT_TRUE(bus->usesSimulationBackend());
    ASSERT_EQ(adapter->connectARINC429Interface(sources[0], bus), StatusCode::OK);
    ASSERT_EQ(adapter->startReception(), StatusCode::OK);

    auto speed = arinc429_utils::encodeAirspeed(215.0);
    speed.timestamp = std::chrono::steady_clock::now() - 10ms;
    ASSERT_EQ(bus->transmitWord(speed), StatusCode::OK);
    auto other = arinc429_utils::encodeAirspeed(430.0);
    other.timestamp = speed.timestamp - 1ms;
    ASSERT_EQ(bus->transmitWord(other), StatusCode::OK);
    other.timestamp = speed.timestamp - 1s;
    ASSERT_EQ(bus->transmitWord(other), StatusCode::OK);
    other.timestamp = speed.timestamp + 1s;
    EXPECT_EQ(bus->transmitWord(other), StatusCode::INVALID_PARAMETER);
    other.timestamp = std::chrono::steady_clock::now();
    other.setSSM(static_cast<uint8_t>(ARINC429SSM::FUNCTIONAL_TEST));
    other.calculateParity();
    ASSERT_EQ(bus->transmitWord(other), StatusCode::OK);
    ASSERT_EQ(bus->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
    ASSERT_EQ(bus->transmitAngleOfAttack(3.0), StatusCode::OK);
    for (const auto label : {ARINC429Label::PITCH_RATE, ARINC429Label::ROLL_RATE,
                             ARINC429Label::YAW_RATE}) {
        ASSERT_EQ(bus->transmitLabel(label, ARINC429Interface::encodeFloatToARINC429(0.0F)),
                  StatusCode::OK);
    }
    const auto deadline = std::chrono::steady_clock::now() + 500ms;
    std::optional<SensorData> sample;
    while (!sample && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
        sample = adapter->getValidatedSensorDataForSource(sources[0]);
    }
    ASSERT_TRUE(sample);
    EXPECT_DOUBLE_EQ(sample->state.airspeed, 215.0);
    EXPECT_EQ(sample->timestamp, speed.timestamp);
    EXPECT_EQ(sample->state.timestamp, speed.timestamp);
    EXPECT_EQ(sample->fusion_metadata.fusion_time, speed.timestamp);
    const auto voted = adapter->getCurrentSensorData();
    EXPECT_EQ(voted.airspeed_timestamp, speed.timestamp);
    EXPECT_EQ(voted.sensor_data.state.oldest_contributing_sample, speed.timestamp);
    EXPECT_GT(voted.mapping_timestamp, speed.timestamp);
    const auto stats = adapter->getLabelStatistics(ARINC429Label::COMPUTED_AIRSPEED);
    EXPECT_EQ(stats.last_reception, speed.timestamp);
    EXPECT_EQ(stats.stale_data_events, 1U);
    EXPECT_EQ(stats.ssm_failures, 1U);
    ASSERT_EQ(adapter->shutdown(), StatusCode::OK);
    EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, TrackRequiresFreshHorizontalMeasurementsFromOneBus) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 FR-SIF-06 FR-SIF-08 IR-AFDM-06");
    using namespace avionics;
    using namespace arinc429_ins_labels;
    auto adapter = ARINC429SensorInputAdapterFactory::createDualRedundant(sources);
    ASSERT_TRUE(adapter);
    ASSERT_EQ(adapter->initialize(), StatusCode::OK);
    std::vector<std::shared_ptr<ARINC429Interface>> buses;
    ASSERT_NO_FATAL_FAILURE(startBuses(*adapter, buses));
    const auto received = [&](const auto& predicate) {
        const auto deadline = std::chrono::steady_clock::now() + 500ms;
        while (std::chrono::steady_clock::now() < deadline) {
            if (predicate(adapter->getCurrentSensorData())) return true;
            std::this_thread::sleep_for(1ms);
        }
        return false;
    };

    ASSERT_EQ(sendVelocity(*buses[0], INS_NORTH_SOUTH_VELOCITY, 150.0F), StatusCode::OK);
    ASSERT_EQ(buses[0]->transmitAirspeed(150.0), StatusCode::OK);
    ASSERT_EQ(sendVelocity(*buses[1], INS_EAST_WEST_VELOCITY, 150.0F), StatusCode::OK);
    ASSERT_EQ(buses[1]->transmitLabel(ARINC429Label::GROUND_SPEED,
        ARINC429Interface::encodeFloatToARINC429(150.0F, 1.0F)), StatusCode::OK);
    ASSERT_TRUE(received([](const auto& sample) {
        return sample.airspeed_from_arinc && sample.ground_speed_from_arinc;
    }));
    const auto split = adapter->getCurrentSensorData();
    EXPECT_FALSE(split.sensor_data.state.track_valid);
    EXPECT_FALSE(split.sensor_data.inertial_velocity_valid);
    EXPECT_FALSE(split.north_velocity_from_arinc);
    EXPECT_FALSE(split.east_velocity_from_arinc);

    ASSERT_EQ(sendVelocity(*buses[0], INS_EAST_WEST_VELOCITY, 0.0F), StatusCode::OK);
    ASSERT_TRUE(received([](const auto& sample) {
        return sample.sensor_data.state.track_valid && sample.sensor_data.state.track == 0.0;
    }));
    const auto north = adapter->getCurrentSensorData();
    EXPECT_FALSE(north.sensor_data.inertial_velocity_valid);
    const auto& metadata = north.sensor_data.fusion_metadata;
    EXPECT_TRUE(metadata.degraded);
    EXPECT_NE(std::find(metadata.rejected_sources.begin(), metadata.rejected_sources.end(),
                        sources[1]), metadata.rejected_sources.end());

    ASSERT_EQ(sendVelocity(*buses[0], INS_NORTH_SOUTH_VELOCITY, 0.0F), StatusCode::OK);
    ASSERT_EQ(buses[0]->transmitLabel(static_cast<ARINC429Label>(INS_VERTICAL_VELOCITY),
        ARINC429Interface::encodeFloatToARINC429(0.0F, 1.0F)), StatusCode::OK);
    ASSERT_TRUE(received([](const auto& sample) {
        return sample.sensor_data.inertial_velocity_valid && !sample.sensor_data.state.track_valid;
    }));
    ASSERT_EQ(sendVelocity(*buses[0], INS_EAST_WEST_VELOCITY, -150.0F), StatusCode::OK);
    ASSERT_TRUE(received([](const auto& sample) {
        return sample.sensor_data.state.track_valid && sample.sensor_data.state.track == 270.0;
    }));
    std::this_thread::sleep_for(FlightControlComputer::maximum_publication_age + 1ms);
    EXPECT_FALSE(adapter->getCurrentSensorData().sensor_data.state.track_valid);
    EXPECT_NE(adapter->generateComplianceReport().find("Airspeed from ARINC 429:       NO"),
              std::string::npos);
    ASSERT_EQ(buses[0]->transmitAirspeed(149.0), StatusCode::OK);
    ASSERT_EQ(sendVelocity(*buses[0], INS_NORTH_SOUTH_VELOCITY, 149.0F), StatusCode::OK);
    ASSERT_EQ(buses[0]->transmitAltitude(12000.0), StatusCode::OK);
    ASSERT_TRUE(received([](const auto& sample) { return sample.altitude_from_arinc; }));
    const auto partial = adapter->getCurrentSensorData();
    EXPECT_FALSE(partial.sensor_data.state.track_valid);
    EXPECT_FALSE(partial.sensor_data.inertial_velocity_valid);
    EXPECT_FALSE(partial.east_velocity_from_arinc);
    EXPECT_FALSE(partial.down_velocity_from_arinc);
    ASSERT_EQ(adapter->shutdown(), StatusCode::OK);
    for (const auto& bus : buses) EXPECT_EQ(bus->shutdown(), StatusCode::OK);
}

TEST_F(FCCPublishedStateTest, BusMonitoringFeedsIndependentProtectionWithoutReplacingThePublication) {
    RecordProperty("requirements", "FR-FCC-02 IR-FCC-01 SR-FEP-04 FR-SIF-08 IR-SIF-04 IR-AFDM-06");
    auto fcc = std::make_shared<FlightControlComputer>(config);
    ASSERT_EQ(fcc->initialize(), StatusCode::OK);
    auto fep = std::make_shared<StandardFEP>(config);
    ASSERT_EQ(fep->initialize(), StatusCode::OK);
    fep->setRedundantMonitoringEnabled(true);
    ASSERT_TRUE(fep->isRedundantMonitoringAvailable());
    fcc->setFEP(fep);
    auto adapter = avionics::ARINC429SensorInputAdapterFactory::createDualRedundant(sources);
    ASSERT_TRUE(adapter);
    ASSERT_EQ(adapter->initialize(), StatusCode::OK);
    auto sensors = std::make_shared<SensorInterface>();
    ASSERT_EQ(registerApplicationBusSensors(*sensors, sources[0], sources[1],
                                            "left_vane", "right_vane"), StatusCode::OK);
    ASSERT_EQ(sensors->initialize(), StatusCode::OK);
    ASSERT_EQ(adapter->connectSensorInterface(sensors), StatusCode::OK);
    ASSERT_EQ(adapter->connectFCC(fcc,
        avionics::ARINC429SensorInputAdapter::FCCConnection::SCHEDULED_FUSION), StatusCode::OK);
    AFDMSensorInputValidator validator;
    ASSERT_EQ(validator.initialize(), StatusCode::OK);
    std::vector<std::shared_ptr<avionics::ARINC429Interface>> buses;
    ASSERT_NO_FATAL_FAILURE(startBuses(*adapter, buses));
    auto* monitoring = fep->getRedundantMonitoring();
    ASSERT_NE(monitoring, nullptr);
    const auto descent_start = std::chrono::steady_clock::now();
    const auto transmit_complete_frame = [&] {
        // Model a gradual acceleration during the descent so the registered
        // air data sensors continue reporting fresh, changing measurements.
        const double seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - descent_start).count();
        for (std::size_t i = 0; i < buses.size(); ++i) {
            const auto& bus = buses[i];
            ASSERT_EQ(bus->transmitAirspeed(215.0 + 2.0 * i + seconds), StatusCode::OK);
            ASSERT_EQ(bus->transmitAltitude(12000.0 - 350.0 * seconds / 60.0), StatusCode::OK);
            ASSERT_EQ(bus->transmitAttitude(2.0, 1.0, 90.0), StatusCode::OK);
            ASSERT_EQ(bus->transmitAngleOfAttack(3.0), StatusCode::OK);
            ASSERT_EQ(bus->transmitVerticalSpeed(-350.0), StatusCode::OK);
            ASSERT_EQ(bus->transmitLabel(avionics::ARINC429Label::GROUND_SPEED,
                avionics::ARINC429Interface::encodeFloatToARINC429(216.0F, 1.0F)), StatusCode::OK);
            ASSERT_EQ(sendVelocity(*bus, arinc429_ins_labels::INS_NORTH_SOUTH_VELOCITY, 0.0F),
                      StatusCode::OK);
            ASSERT_EQ(sendVelocity(*bus, arinc429_ins_labels::INS_EAST_WEST_VELOCITY, 216.0F),
                      StatusCode::OK);
            ASSERT_EQ(bus->transmitLabel(static_cast<avionics::ARINC429Label>(
                arinc429_ins_labels::INS_VERTICAL_VELOCITY),
                avionics::ARINC429Interface::encodeFloatToARINC429(-350.0F, 1.0F)), StatusCode::OK);
            for (auto label : {avionics::ARINC429Label::PITCH_RATE,
                               avionics::ARINC429Label::ROLL_RATE,
                               avionics::ARINC429Label::YAW_RATE}) {
                ASSERT_EQ(bus->transmitLabel(label,
                    avionics::ARINC429Interface::encodeFloatToARINC429(0.0F)), StatusCode::OK);
            }
        }
    };
    avionics::ARINC429SensorInputAdapter::ValidatedAcquisition acquisition;
    const auto deadline = std::chrono::steady_clock::now() + 1s;
    while (std::chrono::steady_clock::now() < deadline) {
        transmit_complete_frame();
        std::this_thread::sleep_for(10ms);
        const auto candidate = adapter->acquireForFusion();
        const auto counts = monitoring->getStatistics().channel_update_counts;
        if (candidate && candidate->size() == sources.size() &&
            (*candidate)[0].inertial_velocity_valid && (*candidate)[1].inertial_velocity_valid &&
            counts[0] >= 2U && counts[1] >= 2U) {
            acquisition = candidate;
            channels = *candidate;
            break;
        }
    }
    ASSERT_TRUE(acquisition);
    ASSERT_EQ(channels[0].state.sensor_status.aoa_primary_sensor_id, "left_vane");
    ASSERT_EQ(channels[1].state.sensor_status.aoa_primary_sensor_id, "right_vane");
    for (const auto& channel : channels) {
        EXPECT_TRUE(channel.state.sensor_status.aoa_primary_reading_available);
        EXPECT_TRUE(channel.state.track_valid);
        EXPECT_DOUBLE_EQ(channel.state.track, 90.0);
    }
    const auto voted = adapter->getCurrentSensorData();
    EXPECT_TRUE(voted.sensor_data.state.track_valid);
    EXPECT_DOUBLE_EQ(voted.sensor_data.state.track, 90.0);
    EXPECT_DOUBLE_EQ(fcc->getSensorReasonablenessStatistics().at("total_checks"), 0.0);
    ASSERT_EQ(fusion.updateWithIndependentSources({
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "left_vane"}}), StatusCode::ERROR_INVALID_SOURCE);
    ASSERT_EQ(fusion.updateWithIndependentSources({
        {sources[0], channels[0], true, "left_vane"},
        {sources[1], channels[1], true, "right_vane"}}), StatusCode::OK);
    const auto latest = fusion.getLatestPublishedState();
    ASSERT_TRUE(latest);
    EXPECT_EQ(adapter->updateFCCWithPublishedState(*latest, channels), StatusCode::ERROR_SENSOR_FAILURE);
    ASSERT_EQ(adapter->updateFCCWithPublishedState(*latest, acquisition), StatusCode::OK);
    const auto initial_delivery = adapter->getComplianceStatus();
    ASSERT_EQ(initial_delivery.total_fcc_updates, 1U);
    EXPECT_EQ(initial_delivery.current_update_rate_hz, 0.0);
    EXPECT_FALSE(initial_delivery.minimum_rate_met);
    const auto snapshot = fcc->getPublishedAircraftState();
    ASSERT_TRUE(snapshot);
    EXPECT_DOUBLE_EQ(snapshot->airspeed, latest->state.airspeed);
    EXPECT_GT(snapshot->airspeed, channels[0].state.airspeed);
    EXPECT_LT(snapshot->airspeed, channels[1].state.airspeed);
    EXPECT_NEAR(snapshot->vertical_speed, -350.0, 0.5);
    EXPECT_DOUBLE_EQ(snapshot->ground_speed, 216.0);
    EXPECT_TRUE(snapshot->track_valid);
    EXPECT_DOUBLE_EQ(snapshot->track, 90.0);
    EXPECT_TRUE(validator.validateAircraftState(*snapshot).all_valid);
    auto missing = *snapshot;
    missing.heading = missing.track = 0.0;
    missing.track_valid = false;
    EXPECT_FALSE(validator.validateAircraftState(missing).ground_track_heading_consistent);
    auto inconsistent = *snapshot;
    inconsistent.track = 270.0;
    EXPECT_FALSE(validator.validateAircraftState(inconsistent).ground_track_heading_consistent);
    EXPECT_EQ(snapshot->timestamp, std::max(channels[0].timestamp, channels[1].timestamp));
    EXPECT_EQ(snapshot->sensor_status.countValidPhysicalAoASensors(), 2);
    EXPECT_EQ(snapshot->sensor_status.aoa_primary_sensor_id, "left_vane");
    EXPECT_EQ(snapshot->sensor_status.aoa_secondary_sensor_id, "right_vane");
    EXPECT_DOUBLE_EQ(snapshot->sensor_status.aoa_primary_deg, channels[0].state.angle_of_attack);
    EXPECT_DOUBLE_EQ(snapshot->sensor_status.aoa_secondary_deg, channels[1].state.angle_of_attack);
    EXPECT_DOUBLE_EQ(snapshot->sensor_status.airspeed_primary_kts, channels[0].state.airspeed);
    EXPECT_DOUBLE_EQ(snapshot->sensor_status.airspeed_secondary_kts, channels[1].state.airspeed);
    EXPECT_FALSE(snapshot->sensor_status.airspeed_standby_valid);

    EXPECT_NE(adapter->updateFCCWithPublishedState(*latest, acquisition), StatusCode::OK);
    EXPECT_EQ(adapter->getComplianceStatus().total_fcc_updates, 1U);

    auto last_primary_timestamp = channels[0].timestamp;
    auto last_secondary_timestamp = channels[1].timestamp;
    auto last_publication_timestamp = latest->state.timestamp;
    const auto run_fresh_publications_for = [&](std::chrono::milliseconds duration) {
        const auto run_deadline = std::chrono::steady_clock::now() + duration;
        while (std::chrono::steady_clock::now() < run_deadline) {
            transmit_complete_frame();
            std::this_thread::sleep_for(10ms);
            const auto fresh_acquisition = adapter->acquireForFusion();
            if (!fresh_acquisition || fresh_acquisition->size() != sources.size()) {
                continue;
            }
            const auto& fresh_channels = *fresh_acquisition;
            if (fresh_channels[0].timestamp <= last_primary_timestamp ||
                fresh_channels[1].timestamp <= last_secondary_timestamp) {
                continue;
            }
            const auto fusion_status = fusion.updateWithIndependentSources({
                {sources[0], fresh_channels[0], true, "left_vane"},
                {sources[1], fresh_channels[1], true, "right_vane"}});
            if (fusion_status != StatusCode::OK) {
                continue;
            }
            const auto fresh_publication = fusion.getLatestPublishedState();
            if (!fresh_publication ||
                fresh_publication->state.timestamp <= last_publication_timestamp) {
                continue;
            }
            if (adapter->updateFCCWithPublishedState(*fresh_publication, fresh_acquisition) ==
                StatusCode::OK) {
                last_primary_timestamp = fresh_channels[0].timestamp;
                last_secondary_timestamp = fresh_channels[1].timestamp;
                last_publication_timestamp = fresh_publication->state.timestamp;
            }
        }
    };

    run_fresh_publications_for(1100ms);
    const auto sustained = adapter->getComplianceStatus();
    EXPECT_GT(sustained.total_fcc_updates, 30U);
    EXPECT_GE(sustained.current_update_rate_hz, 50.0);
    EXPECT_TRUE(sustained.minimum_rate_met);

    const uint64_t accepted_before_stall = sustained.total_fcc_updates;
    std::this_thread::sleep_for(130ms);
    const auto stalled = adapter->getComplianceStatus();
    EXPECT_EQ(stalled.total_fcc_updates, accepted_before_stall);
    EXPECT_LT(stalled.current_update_rate_hz, 50.0);
    EXPECT_FALSE(stalled.minimum_rate_met);

    run_fresh_publications_for(250ms);
    const auto recovered = adapter->getComplianceStatus();
    EXPECT_GT(recovered.total_fcc_updates, accepted_before_stall);
    EXPECT_GE(recovered.current_update_rate_hz, 50.0);
    EXPECT_TRUE(recovered.minimum_rate_met);

    ASSERT_EQ(adapter->stopReception(), StatusCode::OK);
    ASSERT_EQ(adapter->shutdown(), StatusCode::OK);
    for (const auto& bus : buses) {
        EXPECT_EQ(bus->shutdown(), StatusCode::OK);
    }
}

}
}
