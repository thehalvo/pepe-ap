#include "audio_output_monitor.h"
#include "autopilot_flight_director_test_support.h"
#include "hal/platform/platform_hal.h"
#include <cstdlib>

#include <gtest/gtest.h>

#include <atomic>
#include <memory>
#include <utility>

namespace ap {
namespace {

class FakeAudioOutputMonitor final : public AudioOutputMonitor {
public:
    struct State {
        std::atomic<bool> active{true};
    };

    class FakeRegistration final : public Registration {
    public:
        explicit FakeRegistration(std::shared_ptr<State> state)
            : state_(std::move(state)) {}

        void cancel() noexcept override {
            state_->active.store(false);
        }

    private:
        std::shared_ptr<State> state_;
    };

    std::unique_ptr<Registration> arm(
        const AudioOutputRequest& request,
        ObservationCallback callback) override {
        request_ = request;
        callback_ = std::move(callback);
        state_ = std::make_shared<State>();
        return std::make_unique<FakeRegistration>(state_);
    }

    void emit(const AudioOutputObservation& observation) {
        if (state_ && state_->active.load() && callback_) {
            callback_(observation);
        }
    }

    const AudioOutputRequest& request() const {
        return request_;
    }

private:
    AudioOutputRequest request_{};
    ObservationCallback callback_;
    std::shared_ptr<State> state_;
};

AudioOutputRequest makeRequest(const AnnunciationDelivery& delivery) {
    AudioOutputRequest request;
    request.request_id = 29;
    request.output_device_id = 71;
    request.device_type = AudioDeviceType::COCKPIT_SPEAKER;
    request.source_format = AudioFormat::PCM_16BIT_MONO;
    request.source_sample_rate = 48000;
    request.output_sample_rate = 48000;
    request.output_channels = 1;
    request.sample_count = 64;
    request.payload_fingerprint = 987654321;
    request.effective_gain = 0.8;
    request.contains_nonzero_samples = true;
    request.transition_time = delivery.transitionTime();
    return request;
}

AudioOutputObservation makeObservation(
    const AudioOutputRequest& request,
    TimePoint observed_at) {
    AudioOutputObservation observation;
    observation.request_id = request.request_id;
    observation.output_device_id = request.output_device_id;
    observation.observed_at = observed_at;
    observation.observed_sample_frames = 8;
    observation.audible_output_detected = true;
    return observation;
}

TEST(AudioOutputDeviceFeedback, ConfirmsOnlyMatchingAudibleDeviceObservation) {
    const auto transition_time =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(5);
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    const AudioOutputRequest request = makeRequest(*delivery);
    AudioOutputDeliveryGate gate(request, delivery);
    auto monitor = std::make_shared<FakeAudioOutputMonitor>();
    auto registration = monitor->arm(
        request,
        [&gate](const AudioOutputObservation& observation) {
            gate.observe(observation);
        });

    EXPECT_EQ(request.request_id, monitor->request().request_id);
    EXPECT_EQ(request.output_device_id, monitor->request().output_device_id);

    const auto dispatch_time = std::chrono::steady_clock::now();
    ASSERT_TRUE(gate.markStarted(dispatch_time));

    auto wrong_request = makeObservation(request, std::chrono::steady_clock::now());
    wrong_request.request_id += 1;
    monitor->emit(wrong_request);

    auto wrong_device = makeObservation(request, std::chrono::steady_clock::now());
    wrong_device.output_device_id += 1;
    monitor->emit(wrong_device);

    auto silent = makeObservation(request, std::chrono::steady_clock::now());
    silent.audible_output_detected = false;
    monitor->emit(silent);

    auto empty = makeObservation(request, std::chrono::steady_clock::now());
    empty.observed_sample_frames = 0;
    monitor->emit(empty);

    auto stale = makeObservation(
        request, transition_time + std::chrono::milliseconds(1));
    monitor->emit(stale);

    auto future = makeObservation(
        request, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    monitor->emit(future);

    EXPECT_FALSE(delivery->outputTime().has_value());

    const auto output_time = std::chrono::steady_clock::now();
    monitor->emit(makeObservation(request, output_time));
    ASSERT_TRUE(delivery->outputTime().has_value());
    EXPECT_EQ(output_time, *delivery->outputTime());

    monitor->emit(makeObservation(request, output_time));
    EXPECT_EQ(output_time, *delivery->outputTime());

    registration->cancel();
    monitor->emit(makeObservation(request, std::chrono::steady_clock::now()));
    EXPECT_EQ(output_time, *delivery->outputTime());
}

TEST(AudioOutputDeviceFeedback, RejectsMutedSilentAndExpiredRequests) {
    const auto transition_time =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(5);
    auto muted_delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    auto muted_request = makeRequest(*muted_delivery);
    muted_request.effective_gain = 0.0;
    AudioOutputDeliveryGate muted_gate(muted_request, muted_delivery);
    EXPECT_FALSE(muted_gate.markStarted(std::chrono::steady_clock::now()));
    EXPECT_FALSE(muted_delivery->outputTime().has_value());

    auto silent_delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    auto silent_request = makeRequest(*silent_delivery);
    silent_request.contains_nonzero_samples = false;
    AudioOutputDeliveryGate silent_gate(silent_request, silent_delivery);
    EXPECT_FALSE(silent_gate.markStarted(std::chrono::steady_clock::now()));
    EXPECT_FALSE(silent_delivery->outputTime().has_value());

    const auto expired_transition =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(501);
    auto expired_delivery =
        std::make_shared<AnnunciationDelivery>(expired_transition);
    AudioOutputDeliveryGate expired_gate(
        makeRequest(*expired_delivery), expired_delivery);
    EXPECT_FALSE(expired_gate.markStarted(std::chrono::steady_clock::now()));
    EXPECT_FALSE(expired_delivery->outputTime().has_value());
}

TEST(AudioOutputDeviceFeedback, CancellationBlocksLaterObservations) {
    const auto transition_time =
        std::chrono::steady_clock::now() - std::chrono::milliseconds(5);
    auto delivery = std::make_shared<AnnunciationDelivery>(transition_time);
    const AudioOutputRequest request = makeRequest(*delivery);
    AudioOutputDeliveryGate gate(request, delivery);
    auto monitor = std::make_shared<FakeAudioOutputMonitor>();
    auto registration = monitor->arm(
        request,
        [&gate](const AudioOutputObservation& observation) {
            gate.observe(observation);
        });

    ASSERT_TRUE(gate.markStarted(std::chrono::steady_clock::now()));
    gate.cancel();
    monitor->emit(makeObservation(request, std::chrono::steady_clock::now()));

    EXPECT_FALSE(delivery->outputTime().has_value());
    registration->cancel();
}

#if defined(AP_TEST_HAS_SDL3)
class InstrumentedPlatform final : public autopilot::hal::platform::SimulationHAL,
                                   public AudioOutputMonitorProvider {
public:
    std::shared_ptr<AudioOutputMonitor> getAudioOutputMonitor() override {
        return monitor;
    }
    std::shared_ptr<FakeAudioOutputMonitor> monitor = std::make_shared<FakeAudioOutputMonitor>();
};

TEST(AudioOutputDeviceFeedback, DirectorCorrelatesDisplayAndDeviceForTheSameTransition) {
    RecordProperty("requirements", "PR AFDM 03 PR AFDM 04 SR AFDM 04 VR AFDM 03");
    ASSERT_STREQ(std::getenv("SDL_AUDIO_DRIVER"), "dummy");
    ASSERT_STREQ(std::getenv("AP_AUDIO_BACKEND"), "system");
    auto platform = std::make_shared<InstrumentedPlatform>();
    ASSERT_TRUE(autopilot::hal::platform::PlatformHALProviderRegistry::install(platform));

    AutopilotFlightDirector director(AircraftConfiguration{});
    ASSERT_EQ(director.initialize(), StatusCode::OK);
    AircraftState state{};
    state.flight_phase = FlightPhase::CLIMB;
    state.altitude = 5000.0;
    state.airspeed = 180.0;
    state.vertical_speed = 1000.0;
    state.angle_of_attack = 5.0;
    ASSERT_EQ(test::submitCurrentAircraftState(director, state, {}), StatusCode::OK);
    auto& manager = director.getAnnunciationManager();
    std::shared_ptr<AnnunciationDelivery> presentation;
    const auto callback = manager.registerDisplayUpdateCallback(
        [&presentation](const ModeAnnunciation& event, const ModeAnnunciationConfig&) {
            presentation = event.delivery;
            return StatusCode::OK;
        });
    ASSERT_GT(callback, 0);
    ASSERT_EQ(director.engageMode(AutopilotMode::CLIMB), StatusCode::OK);
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    ASSERT_TRUE(presentation);
    auto* audio = director.getAuralAlertSystem();
    ASSERT_NE(audio, nullptr);
    ASSERT_EQ(audio->update(0.02), StatusCode::OK);
    const auto& request = platform->monitor->request();
    ASSERT_NE(request.request_id, 0U);
    ASSERT_NE(request.output_device_id, 0U);
    ASSERT_EQ(request.transition_time, presentation->transitionTime());
    EXPECT_EQ(audio->getTimingMetrics().at("mode_change_alerts"), 0.0);

    const auto audible_at = std::chrono::steady_clock::now();
    platform->monitor->emit(makeObservation(request, audible_at));
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(audio->getTimingMetrics().at("mode_change_alerts"), 1.0);
    EXPECT_EQ(director.getTimingMetrics().at("annunciation_delivery_confirmed"), 0.0);
    ASSERT_TRUE(presentation->confirm(std::chrono::steady_clock::now()));
    ASSERT_EQ(director.processTimingEnforcement(), StatusCode::OK);
    EXPECT_EQ(director.getTimingMetrics().at("annunciation_delivery_confirmed"), 1.0);
    EXPECT_EQ(audio->getActiveAlerts().at(audio->getPlaybackStatus().current_alert_id).last_play_time,
              audible_at);
    EXPECT_TRUE(manager.unregisterDisplayUpdateCallback(callback));
}
#endif

} // namespace
} // namespace ap
