#include "fcc_board_control.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

namespace {

using ap::FCCBoardControl;
using ap::FCCBoardOperation;
using ap::FCCBoardReply;
using ap::FCCBoardRequest;
using ap::FCCBoardSensorSample;
using ap::FCCBoardSensorSource;
using ap::SensorData;
using ap::SensorDataOrigin;
using ap::StatusCode;
using autopilot::hal::HALResult;
using autopilot::hal::HALState;
using autopilot::hal::HardwarePlatform;
using autopilot::hal::MemoryProtectionUnit;
using autopilot::hal::platform::FCCMemoryProtectionLayout;

constexpr int kChannelId = 0;
constexpr uint32_t kDeviceId = 0xACED;
constexpr const char* kSourceId = "fcc primary air data";

class TestFCCMemoryProtectionUnit final : public MemoryProtectionUnit {
public:
    HALResult initialize() override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult shutdown() override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult reset() override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult configure_region(const RegionConfig&) override {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult enable_region(uint32_t) override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult disable_region(uint32_t) override { return HALResult::ERROR_NOT_SUPPORTED; }
    RegionConfig get_region_config(uint32_t number) const override {
        return number == region_.region_number ? region_ : RegionConfig{};
    }
    uint32_t get_number_of_regions() const override { return 16; }
    bool is_region_enabled(uint32_t number) const override {
        return mpu_enabled && number == region_.region_number && region_.enable;
    }
    HALResult set_violation_handler(ViolationHandler) override {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    HALResult clear_violation_handler() override {
        return HALResult::ERROR_NOT_SUPPORTED;
    }
    bool is_address_valid(uintptr_t address, AccessPermission permission) const override {
        if (!is_region_enabled(region_.region_number) ||
            address < region_.base_address || address >= region_.base_address + region_.size) {
            return false;
        }
        const auto requested = static_cast<uint8_t>(permission);
        const auto granted = static_cast<uint8_t>(region_.permission);
        return requested != 0 && (granted & requested) == requested;
    }
    uint32_t get_region_for_address(uintptr_t address) const override {
        return is_address_valid(address, AccessPermission::READ_ONLY) ||
               is_address_valid(address, AccessPermission::READ_WRITE)
            ? region_.region_number : UINT32_MAX;
    }
    ViolationInfo get_last_violation() const override { return {}; }
    uint32_t get_violation_count() const override { return 0; }
    HALResult clear_violation_history() override { return HALResult::ERROR_NOT_SUPPORTED; }
    HALResult enable_mpu() override {
        mpu_enabled = true;
        return HALResult::SUCCESS;
    }
    HALResult disable_mpu() override {
        mpu_enabled = false;
        return HALResult::SUCCESS;
    }
    bool is_mpu_enabled() const override { return mpu_enabled; }

    void bind(uintptr_t base, size_t size) {
        region_.region_number = 3;
        region_.base_address = base;
        region_.size = size;
        region_.permission = AccessPermission::READ_WRITE;
        region_.attribute = MemoryAttribute::NORMAL_NONCACHEABLE;
        region_.shareability = ShareabilityDomain::INNER_SHAREABLE;
        region_.enable = true;
        for (bool& disabled : region_.subregion_disable) disabled = false;
    }

    mutable bool mpu_enabled = true;

private:
    RegionConfig region_{};
};

class TestFCCBoardPlatformHAL final : public autopilot::hal::platform::SimulationHAL {
public:
    HALState get_state() const override { return state; }
    HardwarePlatform get_platform() const override { return HardwarePlatform::CORTEX_M7; }
    autopilot::hal::BoardType get_board_type() const override {
        return autopilot::hal::BoardType::FCC_MAIN_BOARD_REV_A;
    }
    uint32_t get_unique_device_id() const override { return device_id; }
    std::shared_ptr<MemoryProtectionUnit> get_mpu() override { return mpu; }
    HALResult perform_self_test() override {
        ++self_test_calls;
        return self_test_result;
    }
    bool get_fcc_memory_protection_layout(FCCMemoryProtectionLayout& result) const override {
        result = layout;
        return layout_available;
    }
    void bindControlLawStorage(const void* base, size_t size) {
        const auto address = reinterpret_cast<uintptr_t>(base);
        layout.physical_hardware = true;
        layout.writable_fcc_payloads = {address, size};
        mpu->bind(address, size);
    }

    HALState state = HALState::READY;
    uint32_t device_id = kDeviceId;
    HALResult self_test_result = HALResult::SUCCESS;
    int self_test_calls = 0;
    bool layout_available = true;
    FCCMemoryProtectionLayout layout;
    std::shared_ptr<TestFCCMemoryProtectionUnit> mpu =
        std::make_shared<TestFCCMemoryProtectionUnit>();
};

class TestFCCBoardSensorSource final : public FCCBoardSensorSource {
public:
    std::string sourceIdentity() const override {
        if (hold_identity_until != ap::TimePoint{}) {
            std::this_thread::sleep_until(hold_identity_until);
        }
        return identity;
    }
    StatusCode read(FCCBoardSensorSample& result,
                    ap::TimePoint requested_sample_time,
                    ap::TimePoint deadline) override {
        ++read_calls;
        last_requested_sample_time = requested_sample_time;
        if (std::chrono::steady_clock::now() >= deadline) {
            return StatusCode::ERROR_TIMEOUT;
        }
        if (read_status != StatusCode::SUCCESS) return read_status;
        if (sample.data.timestamp != requested_sample_time) return StatusCode::ERROR_NOT_FOUND;
        result = sample;
        return StatusCode::SUCCESS;
    }

    std::string identity = kSourceId;
    ap::TimePoint hold_identity_until{};
    FCCBoardSensorSample sample;
    StatusCode read_status = StatusCode::SUCCESS;
    int read_calls = 0;
    ap::TimePoint last_requested_sample_time{};
};

SensorData makeValidSensorData(const std::string& source_id) {
    SensorData data;
    data.timestamp = std::chrono::steady_clock::now();
    data.state.timestamp = data.timestamp;
    data.state.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.state.airspeed = 250.0;
    data.state.altitude = 10000.0;
    data.state.attitude.pitch = 2.0;
    data.state.attitude.roll = 1.0;
    data.state.attitude.yaw = 90.0;
    data.state.angle_of_attack = 3.0;
    data.state.pitch_rate = 0.0;
    data.state.roll_rate = 0.0;
    data.state.yaw_rate = 0.0;
    data.airspeed_knots = data.state.airspeed;
    data.altitude_ft = data.state.altitude;
    data.attitude = data.state.attitude;
    data.aoa_deg = data.state.angle_of_attack;
    data.airspeed_valid = true;
    data.altitude_valid = true;
    data.attitude_valid = true;
    data.aoa_valid = true;
    data.rates_valid = true;
    data.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.fusion_metadata.source_id = source_id;
    data.fusion_metadata.contributing_sources = {source_id};
    data.fusion_metadata.quality_factor = 1.0;
    data.fusion_metadata.confidence = 1.0;
    data.fusion_metadata.uncertainty = 0.0;
    data.fusion_metadata.valid = true;
    data.fusion_metadata.origin = SensorDataOrigin::VALIDATED_SENSOR_SELECTION;
    data.fusion_metadata.fusion_time = data.timestamp;
    return data;
}

class FCCBoardControlTest : public ::testing::Test {
protected:
    void SetUp() override {
        source_->sample.data = makeValidSensorData(kSourceId);
        source_->sample.source_id = kSourceId;
        source_->sample.sequence = 101;
        control_ = std::make_unique<FCCBoardControl>(
            kChannelId, platform_, source_, kSourceId);
    }

    FCCBoardRequest makeRequest(FCCBoardOperation operation) {
        FCCBoardRequest request;
        request.operation = operation;
        request.channel_id = kChannelId;
        request.device_id = kDeviceId;
        request.transaction = next_transaction_++;
        request.deadline = std::chrono::steady_clock::now() +
                           std::chrono::milliseconds(100);
        return request;
    }

    FCCBoardReply initializeBoard() {
        FCCBoardRequest request = makeRequest(FCCBoardOperation::INITIALIZE);
        request.aircraft = &aircraft_;
        request.update_rate_hz = 50.0;
        return control_->handle(request);
    }

    void bindControlLawStorage() {
        const auto storage = control_->controlLawStorageRange();
        ASSERT_NE(storage.first, nullptr);
        ASSERT_GT(storage.second, 0U);
        platform_->bindControlLawStorage(storage.first, storage.second);
    }

    FCCBoardReply startBoard() {
        const auto tested = control_->handle(makeRequest(FCCBoardOperation::SELF_TEST));
        if (tested.status != StatusCode::SUCCESS) return tested;
        bindControlLawStorage();
        return control_->handle(makeRequest(FCCBoardOperation::START));
    }

    FCCBoardRequest makeComputeRequest(uint64_t host_sequence) {
        FCCBoardRequest request = makeRequest(FCCBoardOperation::COMPUTE);
        request.input = &source_->sample.data;
        request.mode = ap::AutopilotMode::ALTITUDE_HOLD;
        request.targets = ap::FCCBoardTargets{10000.0, 90.0, 0.0};
        request.input_sequence = host_sequence;
        return request;
    }

    void publish(uint64_t sensor_sequence) {
        source_->sample.data = makeValidSensorData(kSourceId);
        source_->sample.source_id = kSourceId;
        source_->sample.sequence = sensor_sequence;
    }

    ap::AircraftConfiguration aircraft_;
    std::shared_ptr<TestFCCBoardPlatformHAL> platform_ =
        std::make_shared<TestFCCBoardPlatformHAL>();
    std::shared_ptr<TestFCCBoardSensorSource> source_ =
        std::make_shared<TestFCCBoardSensorSource>();
    std::unique_ptr<FCCBoardControl> control_;
    uint64_t next_transaction_ = 1;
};

class DirectTestPort final : public ap::FCCBoardProcessorPort {
public:
    DirectTestPort(FCCBoardControl& control, TestFCCBoardPlatformHAL& platform)
        : control_(control), platform_(platform) {}

    std::string processorIdentity() const override { return "TEST_CPU"; }

    bool readHealth(ap::FCCBoardHealthSample& sample) const noexcept override {
        sample.channel_id = kChannelId;
        sample.device_id = platform_.device_id;
        sample.sampled_at = std::chrono::steady_clock::now();
        sample.total_ticks = 100;
        sample.busy_ticks = 43;
        sample.hardware_healthy = platform_.state == HALState::READY;
        sample.memory_protected = platform_.mpu->is_mpu_enabled();
        return true;
    }

    StatusCode exchange(const FCCBoardRequest& request, ap::FCCBoardReply& reply) override {
        reply = control_.handle(request);
        last_status = reply.status;
        return StatusCode::OK;
    }

    StatusCode last_status = StatusCode::ERROR_NOT_INITIALIZED;

private:
    FCCBoardControl& control_;
    TestFCCBoardPlatformHAL& platform_;
};

TEST_F(FCCBoardControlTest, HostAcceptsOnlyTheTargetResultForItsCurrentSample) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-03 FR-FCC-05 SR-FCC-06 DR-FCC-05");
    auto port = std::make_shared<DirectTestPort>(*control_, *platform_);
    ap::FCCHardwareConfig channel;
    channel.instance_id = kChannelId;
    channel.physical_resources.channel_id = kChannelId;
    channel.physical_resources.processor.processor_id = port->processorIdentity();
    channel.expected_processor_device_id = kDeviceId;
    channel.aircraft_configuration = aircraft_;
    auto host = ap::createFCCBoardProcessor(channel, port);
    ASSERT_NE(host, nullptr);
    ASSERT_EQ(host->initialize(), StatusCode::OK) << static_cast<int>(port->last_status);
    ASSERT_EQ(host->performBuiltInTest(), StatusCode::OK);
    bindControlLawStorage();
    ASSERT_EQ(host->start(), StatusCode::OK);
    ASSERT_EQ(host->setTargets(10000.0, 90.0, 0.0), StatusCode::OK);
    EXPECT_DOUBLE_EQ(host->getUtilizationPercent(), 43.0);

    publish(101);
    const auto sample = source_->sample.data;
    const auto response = host->processVerifiedInput(
        sample, ap::AutopilotMode::ALTITUDE_HOLD, {}, 9);
    ASSERT_TRUE(response.matches(kChannelId, 9, sample.timestamp))
        << "Target status " << static_cast<int>(port->last_status);
    EXPECT_EQ(source_->last_requested_sample_time, sample.timestamp);
    EXPECT_TRUE(host->isHealthy());

    const auto replay = host->processVerifiedInput(
        sample, ap::AutopilotMode::ALTITUDE_HOLD, {}, 10);
    EXPECT_FALSE(replay.commands.valid);
    EXPECT_EQ(port->last_status, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(host->isHealthy());
    EXPECT_EQ(host->shutdown(), StatusCode::OK);
    EXPECT_EQ(control_->controlLawStorageRange().first, nullptr);
}

TEST_F(FCCBoardControlTest, InitializesTestsProtectsAndProcessesOnTheBoardChannel) {
    RecordProperty("requirements", "FR FCC 01 FR FCC 03 FR FCC 05 IR FCC 05 SR FCC 01 SR FCC 05 SR FCC 06 DR FCC 04 DR FCC 05 DR FCC 06");
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    EXPECT_EQ(platform_->self_test_calls, 0);

    ASSERT_EQ(startBoard().status, StatusCode::SUCCESS);
    EXPECT_EQ(platform_->self_test_calls, 1);

    const auto request = makeComputeRequest(9);
    const auto reply = control_->handle(request);
    ASSERT_EQ(reply.status, StatusCode::SUCCESS);
    EXPECT_TRUE(reply.result.matches(kChannelId, 9, source_->sample.data.timestamp));
    EXPECT_EQ(source_->last_requested_sample_time, source_->sample.data.timestamp);
    EXPECT_EQ(reply.device_id, kDeviceId);
    EXPECT_EQ(reply.transaction, request.transaction);
}

TEST_F(FCCBoardControlTest, PreservesControlLawStateThroughModeChanges) {
    RecordProperty("requirements", "FR-FCC-01 FR-FCC-04 FR-FCC-05");
    using ap::AutopilotMode;
    ASSERT_EQ(initializeBoard().status, StatusCode::OK);
    ASSERT_EQ(startBoard().status, StatusCode::OK);
    ap::FCCChannel reference(kChannelId, aircraft_);
    ASSERT_EQ(reference.initialize(), StatusCode::OK);
    uint64_t cycle = 0;
    for (auto mode : {AutopilotMode::ALTITUDE_HOLD, AutopilotMode::HEADING_HOLD,
                      AutopilotMode::APPROACH, AutopilotMode::GO_AROUND}) {
        SCOPED_TRACE(static_cast<int>(mode));
        ++cycle;
        publish(101 + cycle);
        auto request = makeComputeRequest(cycle);
        request.mode = mode;
        request.targets = ap::FCCBoardTargets{10100.0, 100.0, 0.0};
        const auto axes = ap::getAutopilotModeAxes(mode);
        if (axes.vertical) request.guidance.vertical_mode = mode;
        if (axes.lateral) request.guidance.lateral_mode = mode;
        if (mode == AutopilotMode::APPROACH) {
            auto& guidance = request.guidance;
            guidance.lateral_valid = guidance.vertical_valid = true;
            guidance.vnav_path_mode = true;
            guidance.flight_path_angle_deg = -3.0;
            guidance.cross_track_error_nm = 0.1;
            guidance.vertical_deviation_ft = -25.0;
            guidance.target_heading_deg = guidance.desired_track_deg = 100.0;
            guidance.target_altitude_ft = 10100.0;
            guidance.approach = ap::ApproachReference{-2.5, -1.0};
        }
        if (mode == AutopilotMode::GO_AROUND) request.guidance.go_around_pitch_deg = 10.0;
        reference.setTargets(10100.0, 100.0, 0.0);
        const auto expected = reference.process(source_->sample.data, mode, request.guidance, cycle);
        ASSERT_TRUE(expected.valid);
        const auto reply = control_->handle(request);
        ASSERT_EQ(reply.status, StatusCode::OK);
        ASSERT_TRUE(reply.result.matches(kChannelId, cycle, source_->sample.data.timestamp));
        EXPECT_DOUBLE_EQ(reply.result.commands.elevator, expected.elevator);
        EXPECT_DOUBLE_EQ(reply.result.commands.aileron, expected.aileron);
        EXPECT_DOUBLE_EQ(reply.result.commands.rudder, expected.rudder);
    }
}

TEST_F(FCCBoardControlTest, RejectsMissingOrInconsistentApproachReferencesBeforeControl) {
    RecordProperty("requirements", "FR-FCC-04 FR-FCC-05 SR-FCC-02");
    ASSERT_EQ(initializeBoard().status, StatusCode::OK);
    ASSERT_EQ(startBoard().status, StatusCode::OK);
    auto request = makeComputeRequest(1);
    auto& guidance = request.guidance;
    request.mode = guidance.vertical_mode = guidance.lateral_mode = ap::AutopilotMode::APPROACH;
    guidance.flight_path_angle_deg = -3.0;
    guidance.vnav_path_mode = guidance.vertical_valid = true;
    guidance.lateral_valid = false;
    guidance.approach = ap::ApproachReference{-3.0, 0.0};
    EXPECT_EQ(control_->handle(request).status, StatusCode::ERROR_INVALID_PARAMETER);
    request.transaction = next_transaction_++;
    guidance.lateral_valid = true;
    guidance.vertical_deviation_ft = 50.0;
    EXPECT_EQ(control_->handle(request).status, StatusCode::ERROR_INVALID_PARAMETER);
    request.transaction = next_transaction_++;
    guidance.approach.reset();
    EXPECT_EQ(control_->handle(request).status, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(source_->read_calls, 0);
}

TEST_F(FCCBoardControlTest, RequiresThePrimaryModeToMatchTheSelectedAxes) {
    RecordProperty("requirements", "FR-FCC-05 SR-AFDM-03");
    using ap::AutopilotMode;
    ASSERT_EQ(initializeBoard().status, StatusCode::OK);
    ASSERT_EQ(startBoard().status, StatusCode::OK);
    auto request = makeComputeRequest(1);
    request.guidance.vertical_mode = AutopilotMode::ALTITUDE_HOLD;
    request.guidance.lateral_mode = AutopilotMode::HEADING_HOLD;
    request.mode = AutopilotMode::GO_AROUND;
    EXPECT_EQ(control_->handle(request).status, StatusCode::ERROR_INVALID_PARAMETER);
    EXPECT_EQ(source_->read_calls, 0);
    request.transaction = next_transaction_++;
    request.mode = AutopilotMode::ALTITUDE_HOLD;
    EXPECT_EQ(control_->handle(request).status, StatusCode::OK);
}

TEST_F(FCCBoardControlTest, RejectsFailedDiagnosticAndMissingProtection) {
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    platform_->self_test_result = HALResult::ERROR_SELF_TEST_FAILED;
    EXPECT_EQ(control_->handle(makeRequest(FCCBoardOperation::SELF_TEST)).status,
              StatusCode::ERROR_SELF_TEST_FAILURE);
    EXPECT_EQ(control_->handle(makeRequest(FCCBoardOperation::START)).status,
              StatusCode::ERROR_SELF_TEST_FAILURE);

    platform_->self_test_result = HALResult::SUCCESS;
    ASSERT_EQ(control_->handle(makeRequest(FCCBoardOperation::SELF_TEST)).status,
              StatusCode::SUCCESS);
    EXPECT_EQ(control_->handle(makeRequest(FCCBoardOperation::START)).status,
              StatusCode::ERROR_HARDWARE_FAILURE);
}

TEST_F(FCCBoardControlTest, RejectsWrongIdentitySourceAndZeroSensorSequence) {
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    ASSERT_EQ(startBoard().status, StatusCode::SUCCESS);

    FCCBoardRequest wrong_device = makeComputeRequest(10);
    wrong_device.device_id += 1;
    auto reply = control_->handle(wrong_device);
    EXPECT_NE(reply.status, StatusCode::SUCCESS);
    EXPECT_FALSE(reply.result.commands.valid);

    source_->identity = "another physical source";
    reply = control_->handle(makeComputeRequest(10));
    EXPECT_EQ(reply.status, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(reply.result.commands.valid);

    source_->identity = kSourceId;
    source_->sample.source_id = "another physical source";
    reply = control_->handle(makeComputeRequest(10));
    EXPECT_EQ(reply.status, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(reply.result.commands.valid);

    source_->sample.source_id = kSourceId;
    source_->sample.sequence = 0;
    reply = control_->handle(makeComputeRequest(10));
    EXPECT_EQ(reply.status, StatusCode::ERROR_SENSOR_FAILURE);
    EXPECT_FALSE(reply.result.commands.valid);
}

TEST_F(FCCBoardControlTest, RejectsRepeatedBoardSamplesAndExpiredDeadlines) {
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    ASSERT_EQ(startBoard().status, StatusCode::SUCCESS);

    auto request = makeComputeRequest(10);
    auto reply = control_->handle(request);
    if (reply.status == StatusCode::SUCCESS) {
        request = makeComputeRequest(11);
        reply = control_->handle(request);
        EXPECT_EQ(reply.status, StatusCode::ERROR_SENSOR_FAILURE);
        EXPECT_FALSE(reply.result.commands.valid);
    }

    publish(102);
    request = makeComputeRequest(12);
    request.deadline = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    reply = control_->handle(request);
    EXPECT_EQ(reply.status, StatusCode::ERROR_TIMEOUT);
    EXPECT_FALSE(reply.result.commands.valid);
}

TEST_F(FCCBoardControlTest, ExpiredIdentityCheckDoesNotStartAnotherSensorRead) {
    RecordProperty("requirements", "PR-FCC-01 SR-FCC-06 SR-FCC-08");
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    ASSERT_EQ(startBoard().status, StatusCode::SUCCESS);
    auto request = makeComputeRequest(10);
    request.deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(3);
    source_->hold_identity_until = request.deadline;
    const auto reply = control_->handle(request);
    EXPECT_EQ(reply.status, StatusCode::ERROR_TIMEOUT);
    EXPECT_FALSE(reply.result.commands.valid);
    EXPECT_EQ(source_->read_calls, 0);
}

TEST_F(FCCBoardControlTest, ShutdownReleasesTheChannelAfterHealthAndDeadlineLoss) {
    ASSERT_EQ(initializeBoard().status, StatusCode::SUCCESS);
    ASSERT_EQ(startBoard().status, StatusCode::SUCCESS);
    ASSERT_NE(control_->controlLawStorageRange().first, nullptr);
    platform_->state = HALState::FAULT;

    FCCBoardRequest request = makeRequest(FCCBoardOperation::SHUTDOWN);
    request.deadline = std::chrono::steady_clock::now() - std::chrono::milliseconds(1);
    const auto reply = control_->handle(request);

    EXPECT_EQ(reply.status, StatusCode::ERROR_TIMEOUT);
    EXPECT_EQ(control_->controlLawStorageRange().first, nullptr);
    EXPECT_FALSE(reply.result.commands.valid);
}

}
