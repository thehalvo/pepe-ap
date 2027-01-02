#include "afdm_fcc_command_interface.h"
#include "application_fcc.h"
#include "application_runtime_configuration.h"
#include "autopilot_flight_director.h"
#include "autopilot_rtos_scheduler.h"
#include "flight_control_computer.h"
#include "pilot_interfaces/cockpit_display_coordinator.h"
#include "pilot_interfaces/mode_control_panel.h"
#include "rtos_integration.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace ap::test {
namespace {

using namespace std::chrono_literals;

class AFDMApplicationScenariosTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_EQ(setenv("AP_HARDWARE_MODE", "simulation", 1), 0);
        ASSERT_EQ(setenv("AP_ARINC653_MODE", "disabled", 1), 0);
        ASSERT_EQ(setenv("AP_SENSOR_ARINC429_PRIMARY", "simulation_sensor_bus_primary", 1), 0);
        ASSERT_EQ(setenv("AP_SENSOR_ARINC429_SECONDARY", "simulation_sensor_bus_secondary", 1), 0);
        ASSERT_EQ(setenv("AP_FMS_ARINC429", "simulation_fms_bus", 1), 0);
        ASSERT_EQ(setenv("AP_DISPLAY_ARINC429", "simulation_display_status_bus", 1), 0);
        ASSERT_EQ(setenv("AP_SENSOR_AOA_PRIMARY_ID", "SIM_AOA_PRIMARY", 1), 0);
        ASSERT_EQ(setenv("AP_SENSOR_AOA_SECONDARY_ID", "SIM_AOA_SECONDARY", 1), 0);

        auto& manager = AircraftConfigurationManager::getInstance();
        ASSERT_TRUE(manager.loadConfiguration(AircraftType::GENERIC_NARROW_BODY));
        runtime_config_ = ApplicationRuntimeConfiguration::fromEnvironment(
            manager.getConfiguration());
        std::string configuration_error;
        ASSERT_TRUE(runtime_config_.validate(configuration_error)) << configuration_error;
        ASSERT_EQ(fusion_.initialize(), StatusCode::OK);

        auto application = createApplicationFCC(runtime_config_);
        ASSERT_TRUE(application);
        application_fcc_ = std::move(*application);
        fcc_ = application_fcc_.computer;
        ASSERT_EQ(fcc_->initialize(), StatusCode::OK);
        ASSERT_EQ(application_fcc_.architecture->startAll(), StatusCode::OK);

        ASSERT_EQ(AFDMFCCCommandInterface::createConnectedEndpoints(
                      publisher_, receiver_), StatusCode::OK);
        ASSERT_EQ(publisher_->initialize(), StatusCode::OK);
        ASSERT_EQ(receiver_->initialize(), StatusCode::OK);
        fcc_->setAFDMCommandInterface(receiver_);

        director_ = std::make_unique<AutopilotFlightDirector>(runtime_config_.aircraft);
        ASSERT_EQ(director_->initialize(), StatusCode::OK);
        ASSERT_EQ(director_->initializeARINC653Partitioning(false), StatusCode::OK);
        ASSERT_EQ(director_->setFCCCommandInterface(publisher_), StatusCode::OK);

        if (!getRTOSIntegrationManager().isInitialized()) {
            ASSERT_FALSE(director_->areSchedulerTasksRegistered());
        }
        ASSERT_TRUE(initializeRTOS());
        auto& scheduler = getAutopilotRTOSScheduler();
        const auto first_acquisition = std::chrono::steady_clock::now();
        ASSERT_EQ(scheduler.registerTaskFunctions(
                      {{"data_fusion", [this] {
                            const auto status = publishFreshAircraftState();
                            if (status != StatusCode::OK) producer_error_ = status;
                        }},
                       {"flight_envelope_protection", [] {}}},
                      first_acquisition, &producer_owner_),
                  TaskRegistrationStatus::SUCCESS);
        ASSERT_EQ(registerApplicationDirectorWithFCC(*director_, fcc_), StatusCode::OK);

        panel_.initialize(director_.get(), &director_->getAnnunciationManager());
    }

    void TearDown() override {
        if (getRTOSIntegrationManager().isRunning()) EXPECT_TRUE(stopRTOS());
        EXPECT_EQ(producer_error_.load(), StatusCode::OK);
        if (director_) {
            director_->disengageAll();
            director_.reset();
        }
        if (fcc_) {
            fcc_->setAFDMCommandInterface(nullptr);
            fcc_->stop();
        }
        if (application_fcc_.architecture) {
            application_fcc_.architecture->stopAll();
        }
        if (publisher_) publisher_->shutdown();
        if (receiver_) receiver_->shutdown();
        auto& scheduler = getAutopilotRTOSScheduler();
        scheduler.unregisterTaskFunctions(
            {"data_fusion", "flight_envelope_protection"}, &producer_owner_);
    }

    StatusCode publishFreshAircraftState() {
        const auto now = std::chrono::steady_clock::now();
        const std::string source_ids[] = {
            runtime_config_.primary_sensor_bus,
            runtime_config_.secondary_sensor_bus};
        const std::string vane_ids[] = {
            runtime_config_.primary_aoa_sensor_id,
            runtime_config_.secondary_aoa_sensor_id};

        // Integrate a constant yaw acceleration for one second, then hold
        // the turn rate. Both sensor channels observe the same motion.
        const double elapsed = turn_start_ == TimePoint{} ? 0.0 :
            std::chrono::duration<double>(now - turn_start_).count();
        const double acceleration_time = std::min(1.0, elapsed);
        const double yaw_rate = 8.0 * acceleration_time;
        const double yaw = 90.0 + yaw_rate * (elapsed - 0.5 * acceleration_time);
        auto channels = std::make_shared<std::vector<SensorData>>(2);
        for (std::size_t index = 0; index < channels->size(); ++index) {
            auto& sample = (*channels)[index];
            sample.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
            sample.state.origin = sample.origin;
            sample.state.timestamp = now;
            sample.state.oldest_contributing_sample = now;
            sample.state.flight_phase = FlightPhase::CRUISE;
            sample.state.sensor_validity_flags = 0x3FU;
            sample.state.airspeed = 180.0;
            sample.state.altitude = 10000.0;
            sample.state.angle_of_attack = 3.0;
            sample.state.attitude.pitch = 1.0;
            sample.state.attitude.roll = 0.0;
            sample.state.attitude.yaw = yaw;
            sample.state.yaw_rate = yaw_rate;
            sample.state.heading = yaw;
            sample.state.track = yaw;
            sample.state.track_valid = true;
            sample.state.ground_speed = 180.0;
            sample.state.engine_operating = true;
            auto& sensor_status = sample.state.sensor_status;
            sensor_status.aoa_primary_valid = true;
            sensor_status.aoa_primary_reading_available = true;
            sensor_status.aoa_primary_sensor_id = vane_ids[index];
            sensor_status.aoa_primary_deg = 3.0;
            sensor_status.aoa_primary_quality = 1.0;
            sensor_status.aoa_primary_timestamp = now;
            sensor_status.airspeed_primary_valid = true;
            sensor_status.airspeed_primary_kts = 180.0;
            sensor_status.updateAggregateStatus();
            sensor_status.last_update = now;

            sample.airspeed_valid = true;
            sample.altitude_valid = true;
            sample.attitude_valid = true;
            sample.aoa_valid = true;
            sample.rates_valid = true;
            sample.airspeed_knots = sample.state.airspeed;
            sample.altitude_ft = sample.state.altitude;
            sample.attitude = sample.state.attitude;
            sample.aoa_deg = sample.state.angle_of_attack;
            sample.timestamp = now;
            sample.signalQuality = 1.0;
            sample.fusion_metadata.source_id = source_ids[index];
            sample.fusion_metadata.contributing_sources = {source_ids[index]};
            sample.fusion_metadata.quality_factor = 1.0;
            sample.fusion_metadata.confidence = 1.0;
            sample.fusion_metadata.valid = true;
            sample.fusion_metadata.origin = sample.origin;
            sample.fusion_metadata.fusion_time = now;
        }

        const auto inputs = collectIndependentFusionInputs(runtime_config_, channels);
        const StatusCode fusion_status = fusion_.updateWithIndependentSources(inputs);
        if (fusion_status != StatusCode::OK) return fusion_status;
        const auto publication = fusion_.getLatestPublishedState();
        return publication
            ? fcc_->updatePublishedAircraftState(*publication, *channels)
            : StatusCode::ERROR_INVALID_STATE;
    }

    ApplicationRuntimeConfiguration runtime_config_ = ApplicationRuntimeConfiguration(
        AircraftConfiguration{});
    DataFusionManager fusion_;
    ApplicationFCC application_fcc_;
    std::shared_ptr<FlightControlComputer> fcc_;
    std::shared_ptr<AFDMFCCCommandInterface> publisher_;
    std::shared_ptr<AFDMFCCCommandInterface> receiver_;
    std::unique_ptr<AutopilotFlightDirector> director_;
    pilot_interfaces::ModeControlPanel panel_;
    int producer_owner_ = 0;
    std::atomic<StatusCode> producer_error_{StatusCode::OK};
    TimePoint turn_start_{};
};

TEST_F(AFDMApplicationScenariosTest, LateRegistrationRejectsEarlyEngagementAndTransmitsHeadingZero) {
    RecordProperty("requirements", "VR-AFDM-01 FR-AFDM-01 FR-AFDM-03 IR-AFDM-01 IR-AFDM-02 IR-AFDM-06 PR-AFDM-01 PR-AFDM-03 SR-AFDM-05 SR-AFDM-06");
    auto& scheduler = getAutopilotRTOSScheduler();
    EXPECT_TRUE(director_->areSchedulerTasksRegistered());
    EXPECT_TRUE(scheduler.ownsTaskFunctions(
        {"data_fusion", "flight_envelope_protection"}, &producer_owner_, false));
    EXPECT_TRUE(scheduler.ownsTaskFunctions(
        {"autopilot_mode_manager", "flight_director", "pilot_input_processing",
         "mode_transition_manager"}, director_.get(), false));

    pilot_interfaces::MCPModeRequest early_selection;
    early_selection.requested_mode = AutopilotMode::HEADING_HOLD;
    early_selection.target_type = pilot_interfaces::MCPModeTargetType::LATERAL;
    early_selection.action = pilot_interfaces::MCPModeAction::ENGAGE;
    early_selection.target_heading_deg = 0U;
    ASSERT_TRUE(panel_.enqueueModeRequest(early_selection));
    panel_.update(0.02);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    AFDMFCCCommandMessage frame;
    EXPECT_EQ(receiver_->peek(frame), StatusCode::ERROR_TIMEOUT);

    ASSERT_EQ(publishFreshAircraftState(), StatusCode::OK);
    const auto selected_at = std::chrono::steady_clock::now();
    ASSERT_TRUE(panel_.enqueueModeRequest(early_selection));
    panel_.update(0.02);
    ASSERT_EQ(director_->getActiveMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_FALSE(director_->getCockpitState().mode_status_valid);
    EXPECT_TRUE(director_->getModeAnnunciations().empty());
    EXPECT_EQ(director_->getAnnunciationManager().requestModeAnnunciation(
                  AutopilotMode::HEADING_HOLD, true, false), StatusCode::ERROR_ACCESS_DENIED);
    ASSERT_TRUE(startRTOS());
    ASSERT_TRUE(director_->areSchedulerTasksRunning());
    StatusCode received;
    while ((received = receiver_->peek(frame)) == StatusCode::ERROR_TIMEOUT &&
           std::chrono::steady_clock::now() < selected_at + 1s) {
        std::this_thread::sleep_for(1ms);
    }
    ASSERT_EQ(received, StatusCode::OK);
    EXPECT_EQ(frame.active_mode, static_cast<uint32_t>(AutopilotMode::HEADING_HOLD));
    EXPECT_EQ(frame.active_lateral_mode, static_cast<uint32_t>(AutopilotMode::HEADING_HOLD));
    EXPECT_EQ(frame.active_vertical_mode, static_cast<uint32_t>(AutopilotMode::NONE));
    EXPECT_TRUE(frame.flags & AFDMFCCCommandInterface::FLAG_MODE_STATUS_VALID);
    EXPECT_TRUE(frame.flags & AFDMFCCCommandInterface::FLAG_TARGET_HEADING_VALID);
    EXPECT_DOUBLE_EQ(frame.target_heading_deg, 0.0);
    EXPECT_FALSE(director_->getCockpitState().engaged);
    EXPECT_TRUE(director_->getModeAnnunciations().empty());
    auto& manager = director_->getAnnunciationManager();
    const auto presentation = std::make_shared<std::shared_ptr<AnnunciationDelivery>>();
    const auto callback = manager.registerDisplayUpdateCallback(
        [presentation](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
            std::atomic_store(presentation.get(), event.delivery);
            return StatusCode::OK;
        });
    ASSERT_GT(callback, 0);
    const auto before_acceptance = std::chrono::steady_clock::now();
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_LE(std::chrono::steady_clock::now() - selected_at, 1s);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(receiver_->getStatistics().rejected_messages, 0U);
    ASSERT_EQ(director_->processTimingEnforcement(), StatusCode::OK);
    const auto pending = manager.getModeAnnunciation(AutopilotMode::HEADING_HOLD);
    EXPECT_TRUE(pending.annunciation_pending);
    EXPECT_FALSE(pending.timing_compliant);
    EXPECT_EQ(pending.annunciation_display_time, TimePoint{});
    const auto receipt = std::atomic_load(presentation.get());
    ASSERT_NE(receipt, nullptr);
    EXPECT_EQ(receipt->transitionTime(), pending.annunciation_request_time);
    EXPECT_GE(receipt->transitionTime(), before_acceptance - 1us);
    const auto visible_at = std::chrono::steady_clock::now();
    ASSERT_TRUE(receipt->confirm(visible_at));
    ASSERT_EQ(director_->processTimingEnforcement(), StatusCode::OK);
    EXPECT_TRUE(manager.unregisterDisplayUpdateCallback(callback));
    const auto annunciation = manager.getModeAnnunciation(AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(annunciation.annunciation_display_time, visible_at);
    EXPECT_TRUE(annunciation.active);
    EXPECT_TRUE(annunciation.timing_compliant);
    EXPECT_GE(annunciation.annunciation_display_time, before_acceptance);
    EXPECT_LE(annunciation.annunciation_display_time - before_acceptance, 500ms);
    EXPECT_LE(annunciation.actual_display_time_ms, 500.0);
    const auto displayed = director_->getCockpitState();
    EXPECT_TRUE(displayed.mode_status_valid);
    EXPECT_TRUE(displayed.guidance_confirmed);
    EXPECT_EQ(displayed.lateral_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(displayed.vertical_mode, AutopilotMode::NONE);
    EXPECT_EQ(displayed.current_mode, fcc_->getMode());
}

TEST_F(AFDMApplicationScenariosTest, ArmedModeDisagreementPersistsUntilTheFCCConfirmsBothAxes) {
    RecordProperty("requirements", "IR-AFDM-03 PR-AFDM-03 SR-AFDM-04 SR-AFDM-05");
    pilot_interfaces::CockpitDisplayCoordinator cockpit;
    cockpit.initialize(director_.get(), nullptr, nullptr, nullptr, nullptr, nullptr,
                       nullptr, nullptr);
    const auto mode_alerts = [&cockpit] {
        cockpit.update(0.02);
        std::vector<std::string> messages;
        for (const auto& alert : cockpit.getActiveAlerts()) {
            if (alert.source_id == "FCC_MODE_STATUS") messages.push_back(alert.message);
        }
        return messages;
    };
    EXPECT_EQ(mode_alerts(), std::vector<std::string>{"FCC MODE STATUS UNAVAILABLE"});
    ASSERT_EQ(director_->publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_TRUE(director_->getCockpitState().mode_status_valid);
    ASSERT_EQ(director_->armMode(AutopilotMode::APPROACH), StatusCode::OK);
    const auto pending = director_->getCockpitState();
    EXPECT_FALSE(pending.mode_discrepancy);
    EXPECT_EQ(pending.armed_lateral_mode, AutopilotMode::NONE);
    EXPECT_EQ(pending.armed_vertical_mode, AutopilotMode::NONE);
    EXPECT_TRUE(director_->getModeAnnunciations().empty());
    EXPECT_TRUE(mode_alerts().empty());
    const auto check_displays = [&cockpit](bool valid, AutopilotMode armed) {
        const auto& pfd = cockpit.getPFD()->getDisplayData().autopilot;
        const auto& nd = cockpit.getND()->getDisplayData().autopilot;
        EXPECT_EQ(pfd.mode_status_valid, valid);
        EXPECT_EQ(nd.mode_status_valid, valid);
        EXPECT_EQ(pfd.mode_status_timestamp, nd.mode_status_timestamp);
        EXPECT_EQ(pfd.mode_status_timestamp != TimePoint{}, valid);
        EXPECT_EQ(pfd.armed_lateral_mode, armed);
        EXPECT_EQ(nd.armed_lateral_mode, armed);
        EXPECT_EQ(pfd.armed_vertical_mode, armed);
        EXPECT_EQ(nd.armed_vertical_mode, armed);
        EXPECT_EQ(pfd.lateral_mode, AutopilotMode::NONE);
        EXPECT_EQ(nd.lateral_mode, AutopilotMode::NONE);
        EXPECT_EQ(pfd.vertical_mode, AutopilotMode::NONE);
        EXPECT_EQ(nd.vertical_mode, AutopilotMode::NONE);
    };
    check_displays(true, AutopilotMode::NONE);

    std::this_thread::sleep_for(MODE_STATUS_DISCREPANCY_DWELL);
    ASSERT_TRUE(director_->getCockpitState().mode_discrepancy);
    EXPECT_FALSE(director_->isModeStatusIntegrityHealthy());
    EXPECT_EQ(mode_alerts(), std::vector<std::string>{"FCC MODE DISAGREE"});
    ASSERT_EQ(director_->publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    EXPECT_TRUE(director_->getCockpitState().mode_discrepancy);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    ASSERT_EQ(director_->processTimingEnforcement(), StatusCode::OK);
    const auto accepted = director_->getCockpitState();
    EXPECT_TRUE(accepted.mode_status_valid);
    EXPECT_FALSE(accepted.mode_discrepancy);
    EXPECT_TRUE(director_->isModeStatusIntegrityHealthy());
    EXPECT_TRUE(mode_alerts().empty());
    check_displays(true, AutopilotMode::APPROACH);
    EXPECT_EQ(accepted.armed_lateral_mode, AutopilotMode::APPROACH);
    EXPECT_EQ(accepted.armed_vertical_mode, AutopilotMode::APPROACH);
    const auto indications = director_->getModeAnnunciations();
    ASSERT_EQ(indications.size(), 1U);
    EXPECT_EQ(indications.front().mode, AutopilotMode::APPROACH);
    EXPECT_TRUE(indications.front().armed);
    EXPECT_FALSE(indications.front().active);

    ASSERT_TRUE(fcc_->triggerManualSafeState());
    ASSERT_EQ(director_->publishCommandToFCC({}, AutopilotMode::NONE), StatusCode::OK);
    ASSERT_EQ(fcc_->processAFDMCommandInterface(), StatusCode::OK);
    EXPECT_EQ(mode_alerts(), std::vector<std::string>{"FCC MODE STATUS UNAVAILABLE"});
    check_displays(false, AutopilotMode::NONE);
    EXPECT_TRUE(director_->getModeAnnunciations().empty());

    ASSERT_EQ(director_->setFCCCommandInterface(nullptr), StatusCode::OK);
    EXPECT_FALSE(director_->getCockpitState().mode_status_valid);
    EXPECT_TRUE(director_->getModeAnnunciations().empty());
    EXPECT_EQ(mode_alerts(), std::vector<std::string>{"FCC MODE STATUS UNAVAILABLE"});
    EXPECT_TRUE(director_->isModeArmed(AutopilotMode::APPROACH));
}

TEST_F(AFDMApplicationScenariosTest, QueuedEngagementExpiresBeforeDelayedFreshMeasurements) {
    RecordProperty("requirements", "VR-AFDM-01 FR-AFDM-01 IR-AFDM-06 PR-AFDM-01 SR-AFDM-06");
    ASSERT_EQ(publishFreshAircraftState(), StatusCode::OK);
    ASSERT_EQ(director_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);
    const auto requested_at = std::chrono::steady_clock::now();
    ASSERT_EQ(director_->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::NONE);

    std::this_thread::sleep_until(requested_at + 1050ms);
    ASSERT_EQ(publishFreshAircraftState(), StatusCode::OK);
    ASSERT_EQ(director_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);
    EXPECT_EQ(director_->processTimingEnforcement(), StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(director_->processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::NONE);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::NONE);
    EXPECT_EQ(publisher_->getStatistics().published_messages, 0U);
    AFDMFCCCommandMessage frame;
    EXPECT_EQ(receiver_->peek(frame), StatusCode::ERROR_TIMEOUT);

    ASSERT_EQ(director_->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_EQ(director_->processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::HEADING_HOLD);
}

TEST_F(AFDMApplicationScenariosTest, ScheduledHandoverKeepsFCCModeUntilCompletion) {
    RecordProperty("requirements", "FR-AFDM-05 FR-AFDM-07 PR-AFDM-02 VR-AFDM-02");
    turn_start_ = std::chrono::steady_clock::now();
    ASSERT_EQ(publishFreshAircraftState(), StatusCode::OK);
    ASSERT_EQ(director_->setModeTarget(AutopilotMode::HEADING_HOLD, 90.0), StatusCode::OK);
    ASSERT_EQ(director_->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    const auto next_selection = std::chrono::steady_clock::now() +
        TimingConstraints::MODE_TRANSITION_DELAY;
    ASSERT_TRUE(startRTOS());

    const auto process_fcc = [this] {
        const auto status = fcc_->processAFDMCommandInterface();
        return status == StatusCode::OK || status == StatusCode::ERROR_TIMEOUT;
    };
    const auto wait_for_mode = [this, &process_fcc](AutopilotMode mode,
                                                    std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        do {
            if (!process_fcc()) return false;
            if (fcc_->getMode() == mode) return true;
            std::this_thread::sleep_for(2ms);
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    };
    const auto wait_for_handover = [this, &process_fcc](AutopilotMode target,
                                                        AutopilotMode retained,
                                                        std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        do {
            if (!process_fcc() || fcc_->getMode() != retained) return false;
            const auto handover = director_->getHandoverState();
            if (director_->getActiveMode() == target && handover.handover_in_progress) {
                return true;
            }
            std::this_thread::sleep_for(2ms);
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    };
    const auto wait_for_handover_end = [this, &process_fcc](AutopilotMode retained,
                                                            std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        do {
            if (!director_->getHandoverState().handover_in_progress) return true;
            if (!process_fcc()) return false;
            if (fcc_->getMode() != retained) {
                return !director_->getHandoverState().handover_in_progress;
            }
            std::this_thread::sleep_for(2ms);
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
    };

    ASSERT_TRUE(wait_for_mode(AutopilotMode::HEADING_HOLD, 1s));
    std::this_thread::sleep_until(next_selection);
    ASSERT_EQ(director_->setModeTarget(AutopilotMode::ALTITUDE_HOLD, 10000.0),
              StatusCode::OK);
    const auto handover_requested_at = std::chrono::steady_clock::now();
    ASSERT_EQ(director_->requestModeEngagement(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    ASSERT_TRUE(wait_for_handover(
        AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD, 1s));
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::HEADING_HOLD);
    const auto pending = director_->getCurrentState();
    ASSERT_TRUE(pending.mode_transition_in_progress);
    const auto displayed = director_->getCockpitState();
    EXPECT_EQ(displayed.current_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(displayed.lateral_mode, AutopilotMode::HEADING_HOLD);
    EXPECT_EQ(displayed.vertical_mode, AutopilotMode::NONE);
    EXPECT_FALSE(displayed.guidance_confirmed);
    const auto publications_before_handover =
        publisher_->getStatistics().published_messages;
    ASSERT_TRUE(wait_for_handover_end(AutopilotMode::HEADING_HOLD, 1200ms));
    EXPECT_GT(publisher_->getStatistics().published_messages,
              publications_before_handover + 1U);
    EXPECT_FALSE(fcc_->getAFDMCommunicationLossStatus().latched);
    const auto successful_handover = director_->getHandoverState();
    EXPECT_TRUE(successful_handover.validation_passed);
    EXPECT_LE(successful_handover.max_yaw_deviation, 5.0);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    ASSERT_TRUE(wait_for_mode(AutopilotMode::ALTITUDE_HOLD, 1s));
    EXPECT_EQ(director_->getCockpitState().current_mode, AutopilotMode::ALTITUDE_HOLD);
    EXPECT_LE(std::chrono::steady_clock::now() - handover_requested_at, 1s);
    EXPECT_NE(director_->getCurrentState().mode_generation, pending.mode_generation);
    EXPECT_NE(director_->publishCommandToFCC({}, pending.current_mode, pending), StatusCode::OK);

    ASSERT_EQ(director_->requestModeEngagement(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(wait_for_handover(
        AutopilotMode::HEADING_HOLD, AutopilotMode::ALTITUDE_HOLD, 1s));
    // At the established rate the second handover crosses five degrees.
    ASSERT_TRUE(wait_for_handover_end(AutopilotMode::ALTITUDE_HOLD, 1s));
    const auto failed_handover = director_->getHandoverState();
    EXPECT_FALSE(failed_handover.validation_passed);
    EXPECT_GT(failed_handover.max_yaw_deviation, 5.0);
    EXPECT_TRUE(director_->areSensorInputsValid());
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::ALTITUDE_HOLD);

    // Returning to the mode that still owns the FCC cancels the pending selection.
    ASSERT_EQ(director_->engageMode(AutopilotMode::HEADING_HOLD), StatusCode::OK);
    ASSERT_TRUE(director_->getHandoverState().handover_in_progress);
    ASSERT_EQ(director_->engageMode(AutopilotMode::ALTITUDE_HOLD), StatusCode::OK);
    EXPECT_FALSE(director_->getHandoverState().handover_in_progress);
    EXPECT_FALSE(director_->getCurrentState().mode_transition_in_progress);
    EXPECT_EQ(director_->getActiveMode(), AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(fcc_->getMode(), AutopilotMode::ALTITUDE_HOLD);
}

}
}
