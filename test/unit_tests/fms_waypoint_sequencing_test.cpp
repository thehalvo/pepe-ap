#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include "fms_waypoint_sequencing.h"
#include "fms_interface.h"
#include "autopilot_flight_director.h"
#include "timing_requirements_verification.h"
#include <thread>
#include <chrono>

using namespace ap;
using namespace testing;

// Mock FMS Interface
class MockFMSInterface : public FMSInterface {
public:
    explicit MockFMSInterface(const AircraftConfiguration& config) : FMSInterface(config) {}

    MOCK_METHOD(StatusCode, initialize, ());
    MOCK_METHOD(StatusCode, loadFlightPlan, (const FlightPlan&));
    MOCK_METHOD(FlightPlan, getActiveFlightPlan, (), (const));
    MOCK_METHOD(StatusCode, updateCurrentPosition, (const Position&));
    MOCK_METHOD(StatusCode, proceedToNextWaypoint, ());
    MOCK_METHOD(Waypoint, getActiveWaypoint, (), (const));
    MOCK_METHOD(bool, isNavigationModeActive, (FMSNavigationMode), (const));
};

// Mock Timing Verifier
class MockTimingVerifier : public TimingRequirementsVerification {
public:
    MockTimingVerifier() : TimingRequirementsVerification() {}

    void registerTiming(const std::string& name, double target_ms) {
        timing_targets_[name] = target_ms;
    }

    void recordMeasurementValue(const std::string& name, double value) {
        measurements_[name].push_back(value);
    }

private:
    std::map<std::string, double> timing_targets_;
    std::map<std::string, std::vector<double>> measurements_;
};

// Test subclass to expose protected methods for testing
class TestFMSWaypointSequencing : public FMSWaypointSequencing {
public:
    using FMSWaypointSequencing::FMSWaypointSequencing;

    double testCalculateDynamicCaptureRadius(const AircraftState& state) {
        return calculateDynamicCaptureRadius(state);
    }

    void testUpdateSequenceState(const SequencingParameters& params, bool sequenced) {
        updateSequenceState(params, sequenced);
    }
};

class FMSWaypointSequencingTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Create aircraft configuration
        aircraft_config_ = std::make_unique<AircraftConfiguration>();
        aircraft_config_->name = "B737";
        aircraft_config_->aircraft_id = "N12345";

        // Create mocks
        fms_interface_ = std::make_shared<MockFMSInterface>(*aircraft_config_);
        timing_verifier_ = std::make_shared<MockTimingVerifier>();

        // Create system under test
        sequencing_ = std::make_unique<FMSWaypointSequencing>(fms_interface_, timing_verifier_);

        // Create test version that exposes protected methods
        test_sequencing_ = std::make_unique<TestFMSWaypointSequencing>(fms_interface_, timing_verifier_);

        // Create test flight plan
        createTestFlightPlan();

        // Create test aircraft state
        createTestAircraftState();
    }

    void TearDown() override {
        if (sequencing_) {
            sequencing_->stop();
        }
        if (test_sequencing_) {
            test_sequencing_->stop();
        }
    }

    void createTestFlightPlan() {
        test_flight_plan_.flight_plan_id = "TEST001";
        test_flight_plan_.is_valid = true;
        test_flight_plan_.is_active = true;

        // Create waypoints
        Waypoint wpt1;
        wpt1.identifier = "WPT01";
        wpt1.position.latitude_degrees = 37.0;
        wpt1.position.longitude_degrees = -122.0;
        wpt1.position.altitude_msl = 10000.0;
        wpt1.position.position_valid = true;
        wpt1.type = WaypointType::INTERSECTION;
        wpt1.distance_nm = 5.0;
        wpt1.course_to_waypoint = 90.0;
        test_flight_plan_.waypoints.push_back(wpt1);

        Waypoint wpt2;
        wpt2.identifier = "WPT02";
        wpt2.position.latitude_degrees = 37.0;
        wpt2.position.longitude_degrees = -121.9;
        wpt2.position.altitude_msl = 10000.0;
        wpt2.position.position_valid = true;
        wpt2.type = WaypointType::INTERSECTION;
        wpt2.distance_nm = 10.0;
        wpt2.course_to_waypoint = 90.0;
        test_flight_plan_.waypoints.push_back(wpt2);

        Waypoint wpt3;
        wpt3.identifier = "WPT03";
        wpt3.position.latitude_degrees = 37.1;
        wpt3.position.longitude_degrees = -121.8;
        wpt3.position.altitude_msl = 8000.0;
        wpt3.position.position_valid = true;
        wpt3.type = WaypointType::INTERSECTION;
        wpt3.distance_nm = 15.0;
        wpt3.course_to_waypoint = 45.0;  // Turn required
        test_flight_plan_.waypoints.push_back(wpt3);

        test_flight_plan_.active_waypoint_index = 0;
    }

    void createTestAircraftState() {
        test_aircraft_state_.position.latitude = 37.0;
        test_aircraft_state_.position.longitude = -122.05;
        test_aircraft_state_.altitude = 10000.0;
        test_aircraft_state_.ground_speed = 250.0;
        test_aircraft_state_.airspeed = 245.0;
        test_aircraft_state_.vertical_speed = 0.0;
        test_aircraft_state_.attitude.pitch = 2.5;
        test_aircraft_state_.attitude.roll = 0.0;
        test_aircraft_state_.attitude.yaw = 90.0;  // Heading east
    }

    std::unique_ptr<AircraftConfiguration> aircraft_config_;
    std::shared_ptr<MockFMSInterface> fms_interface_;
    std::shared_ptr<MockTimingVerifier> timing_verifier_;
    std::unique_ptr<FMSWaypointSequencing> sequencing_;
    std::unique_ptr<TestFMSWaypointSequencing> test_sequencing_;

    FlightPlan test_flight_plan_;
    AircraftState test_aircraft_state_;
};

// Test initialization
TEST_F(FMSWaypointSequencingTest, InitializeSystem) {
    EXPECT_EQ(sequencing_->initialize(), StatusCode::OK);
}

// Test sequencing parameter calculation
TEST_F(FMSWaypointSequencingTest, CalculateSequencingParameters) {
    sequencing_->initialize();

    SequencingParameters params;
    auto status = sequencing_->calculateSequencingParameters(
        test_aircraft_state_, test_flight_plan_,
        test_flight_plan_.waypoints[0], params);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_GT(params.distance_to_waypoint, 0.0);
    EXPECT_GE(params.bearing_to_waypoint, 0.0);
    EXPECT_LT(params.bearing_to_waypoint, 360.0);
    EXPECT_EQ(params.ground_speed, 250.0);
}

// Test capture radius sequencing
TEST_F(FMSWaypointSequencingTest, CaptureRadiusSequencing) {
    sequencing_->initialize();

    // Position aircraft very close to waypoint
    test_aircraft_state_.position.latitude = 36.9999;
    test_aircraft_state_.position.longitude = -122.0001;

    SequencingParameters params;
    sequencing_->calculateSequencingParameters(
        test_aircraft_state_, test_flight_plan_,
        test_flight_plan_.waypoints[0], params);

    bool should_sequence = false;
    SequenceReason reason = SequenceReason::NONE;

    auto status = sequencing_->evaluateSequencingCriteria(
        test_aircraft_state_, params, should_sequence, reason);

    EXPECT_EQ(status, StatusCode::OK);
    EXPECT_TRUE(should_sequence);
    EXPECT_EQ(reason, SequenceReason::CAPTURE_RADIUS);
}

// Test turn anticipation
TEST_F(FMSWaypointSequencingTest, TurnAnticipationCalculation) {
    sequencing_->initialize();

    // Move to second waypoint approaching turn
    test_flight_plan_.active_waypoint_index = 1;
    test_aircraft_state_.position.latitude = 37.0;
    test_aircraft_state_.position.longitude = -121.92;  // Approaching WPT02
    test_aircraft_state_.ground_speed = 300.0;  // Higher speed

    SequencingParameters params;
    sequencing_->calculateSequencingParameters(
        test_aircraft_state_, test_flight_plan_,
        test_flight_plan_.waypoints[1], params);

    EXPECT_GT(params.turn_anticipation_distance, 0.0);
    EXPECT_LT(params.turn_anticipation_distance, 5.0);  // Reasonable limit
}

// Test abeam waypoint detection
TEST_F(FMSWaypointSequencingTest, AbeamWaypointDetection) {
    sequencing_->initialize();

    // Position aircraft abeam the waypoint
    test_aircraft_state_.position.latitude = 37.01;  // North of waypoint
    test_aircraft_state_.position.longitude = -122.0;
    test_aircraft_state_.attitude.yaw = 90.0;  // Heading east

    SequencingParameters params;
    sequencing_->calculateSequencingParameters(
        test_aircraft_state_, test_flight_plan_,
        test_flight_plan_.waypoints[0], params);

    EXPECT_TRUE(params.is_abeam_waypoint);

    // Test sequencing criteria when abeam with cross-track error
    params.cross_track_distance = 1.5;  // Outside capture radius

    bool should_sequence = false;
    SequenceReason reason = SequenceReason::NONE;

    sequencing_->evaluateSequencingCriteria(
        test_aircraft_state_, params, should_sequence, reason);

    EXPECT_TRUE(should_sequence);
    EXPECT_EQ(reason, SequenceReason::ABEAM_WAYPOINT);
}

// Test waypoint sequence execution
TEST_F(FMSWaypointSequencingTest, ExecuteWaypointSequence) {
    sequencing_->initialize();

    AutopilotFlightDirector autopilot(*aircraft_config_);
    autopilot.initialize();

    EXPECT_CALL(*fms_interface_, proceedToNextWaypoint())
        .WillOnce(Return(StatusCode::OK));

    auto status = sequencing_->executeWaypointSequence(
        test_aircraft_state_, test_flight_plan_,
        SequenceReason::CAPTURE_RADIUS, autopilot);

    EXPECT_EQ(status, StatusCode::OK);

    // Check sequence history
    auto history = sequencing_->getSequenceHistory();
    EXPECT_GE(history.size(), 1);
    if (!history.empty()) {
        EXPECT_EQ(history.back().waypoint_id, "WPT01");
        EXPECT_TRUE(history.back().sequence_successful);
        EXPECT_EQ(history.back().sequence_reason, SequenceReason::CAPTURE_RADIUS);
    }
}

// Test manual sequencing
TEST_F(FMSWaypointSequencingTest, ManualSequencing) {
    sequencing_->initialize();

    EXPECT_EQ(sequencing_->manualWaypointSequence(), StatusCode::OK);

    // Test that manual sequence is triggered
    SequencingParameters params;
    params.distance_to_waypoint = 10.0;  // Far from waypoint

    bool should_sequence = false;
    SequenceReason reason = SequenceReason::NONE;

    sequencing_->evaluateSequencingCriteria(
        test_aircraft_state_, params, should_sequence, reason);

    EXPECT_TRUE(should_sequence);
    EXPECT_EQ(reason, SequenceReason::MANUAL_SEQUENCE);
}

// Test auto-sequencing configuration
TEST_F(FMSWaypointSequencingTest, AutoSequencingConfiguration) {
    sequencing_->initialize();

    EXPECT_TRUE(sequencing_->isAutoSequencingEnabled());

    EXPECT_EQ(sequencing_->setAutoSequencing(false), StatusCode::OK);
    EXPECT_FALSE(sequencing_->isAutoSequencingEnabled());

    EXPECT_EQ(sequencing_->setAutoSequencing(true), StatusCode::OK);
    EXPECT_TRUE(sequencing_->isAutoSequencingEnabled());
}

// Test performance metrics
TEST_F(FMSWaypointSequencingTest, PerformanceMetrics) {
    sequencing_->initialize();

    auto metrics = sequencing_->getPerformanceMetrics();

    EXPECT_TRUE(metrics.find("sequence_success_rate") != metrics.end());
    EXPECT_TRUE(metrics.find("average_capture_distance_nm") != metrics.end());
    EXPECT_TRUE(metrics.find("average_turn_anticipation_nm") != metrics.end());
    EXPECT_TRUE(metrics.find("max_cross_track_error_nm") != metrics.end());
}

// Test cross-track distance calculation
TEST_F(FMSWaypointSequencingTest, CrossTrackDistanceCalculation) {
    sequencing_->initialize();

    // Create a leg from WPT01 to WPT02 (east-west)
    Position leg_start;
    leg_start.latitude_degrees = 37.0;
    leg_start.longitude_degrees = -122.0;

    Position leg_end;
    leg_end.latitude_degrees = 37.0;
    leg_end.longitude_degrees = -121.9;

    // Aircraft north of track
    Position aircraft_pos;
    aircraft_pos.latitude_degrees = 37.01;
    aircraft_pos.longitude_degrees = -121.95;

    SequencingParameters params;
    test_flight_plan_.active_waypoint_index = 1;

    sequencing_->calculateSequencingParameters(
        test_aircraft_state_, test_flight_plan_,
        test_flight_plan_.waypoints[1], params);

    // Cross-track should be positive (right of course) when north of eastbound track
    EXPECT_GT(std::abs(params.cross_track_distance), 0.0);
}

// Test dynamic capture radius
TEST_F(FMSWaypointSequencingTest, DynamicCaptureRadius) {
    test_sequencing_->initialize();

    // Test at different speeds
    test_aircraft_state_.ground_speed = 150.0;  // Low speed
    auto radius_low = test_sequencing_->testCalculateDynamicCaptureRadius(test_aircraft_state_);

    test_aircraft_state_.ground_speed = 400.0;  // High speed
    auto radius_high = test_sequencing_->testCalculateDynamicCaptureRadius(test_aircraft_state_);

    EXPECT_GT(radius_high, radius_low);
    EXPECT_GE(radius_low, 0.3);   // Minimum
    EXPECT_LE(radius_high, 2.0);  // Maximum
}

// Test state transitions
TEST_F(FMSWaypointSequencingTest, SequenceStateTransitions) {
    test_sequencing_->initialize();

    EXPECT_EQ(test_sequencing_->getCurrentSequenceState(), SequenceState::TRACKING_TO_WAYPOINT);

    // Simulate approaching turn anticipation distance
    SequencingParameters params;
    params.distance_to_waypoint = 1.5;
    params.turn_anticipation_distance = 2.0;

    test_sequencing_->testUpdateSequenceState(params, false);
    EXPECT_EQ(test_sequencing_->getCurrentSequenceState(), SequenceState::TURN_ANTICIPATION);

    // Simulate entering capture radius
    params.distance_to_waypoint = 0.4;
    test_sequencing_->testUpdateSequenceState(params, false);
    EXPECT_EQ(test_sequencing_->getCurrentSequenceState(), SequenceState::CAPTURING_WAYPOINT);

    // Simulate waypoint sequence
    test_sequencing_->testUpdateSequenceState(params, true);
    EXPECT_EQ(test_sequencing_->getCurrentSequenceState(), SequenceState::TRACKING_TO_WAYPOINT);
}

// Integration test with full processing
TEST_F(FMSWaypointSequencingTest, FullSequencingProcess) {
    EXPECT_CALL(*fms_interface_, getActiveFlightPlan())
        .WillRepeatedly(Return(test_flight_plan_));

    EXPECT_CALL(*fms_interface_, updateCurrentPosition(_))
        .WillRepeatedly(Return(StatusCode::OK));

    sequencing_->initialize();
    sequencing_->start();

    AutopilotFlightDirector autopilot(*aircraft_config_);
    autopilot.initialize();

    // Process sequencing
    auto status = sequencing_->processWaypointSequencing(test_aircraft_state_, autopilot);
    EXPECT_EQ(status, StatusCode::OK);

    // Move aircraft close to waypoint
    test_aircraft_state_.position.latitude = 36.9999;
    test_aircraft_state_.position.longitude = -122.0001;

    EXPECT_CALL(*fms_interface_, proceedToNextWaypoint())
        .WillOnce(Return(StatusCode::OK));

    // Should trigger sequencing
    status = sequencing_->processWaypointSequencing(test_aircraft_state_, autopilot);
    EXPECT_EQ(status, StatusCode::OK);

    sequencing_->stop();
}

// Test threading and concurrency
TEST_F(FMSWaypointSequencingTest, ThreadSafety) {
    sequencing_->initialize();
    sequencing_->start();

    std::vector<std::thread> threads;

    // Thread 1: Continuous metric queries
    threads.emplace_back([this]() {
        for (int i = 0; i < 100; ++i) {
            auto metrics = sequencing_->getPerformanceMetrics();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    // Thread 2: State queries
    threads.emplace_back([this]() {
        for (int i = 0; i < 100; ++i) {
            auto state = sequencing_->getCurrentSequenceState();
            auto history = sequencing_->getSequenceHistory();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    // Thread 3: Configuration changes
    threads.emplace_back([this]() {
        for (int i = 0; i < 50; ++i) {
            sequencing_->setAutoSequencing(i % 2 == 0);
            sequencing_->manualWaypointSequence();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    // Join all threads
    for (auto& t : threads) {
        t.join();
    }

    sequencing_->stop();
}

// Test error handling
TEST_F(FMSWaypointSequencingTest, ErrorHandling) {
    sequencing_->initialize();

    // Test with invalid flight plan
    FlightPlan invalid_plan;
    invalid_plan.is_valid = false;

    EXPECT_CALL(*fms_interface_, getActiveFlightPlan())
        .WillOnce(Return(invalid_plan));

    AutopilotFlightDirector autopilot(*aircraft_config_);
    auto status = sequencing_->processWaypointSequencing(test_aircraft_state_, autopilot);
    EXPECT_EQ(status, StatusCode::ERROR_INVALID_STATE);

    // Test FMS failure during sequence
    EXPECT_CALL(*fms_interface_, getActiveFlightPlan())
        .WillOnce(Return(test_flight_plan_));

    EXPECT_CALL(*fms_interface_, proceedToNextWaypoint())
        .WillOnce(Return(StatusCode::ERROR_HARDWARE_FAILURE));

    test_aircraft_state_.position.latitude = 36.9999;
    test_aircraft_state_.position.longitude = -122.0001;

    status = sequencing_->processWaypointSequencing(test_aircraft_state_, autopilot);
    EXPECT_NE(status, StatusCode::OK);
}

// Test timing requirements
TEST_F(FMSWaypointSequencingTest, TimingRequirements) {
    sequencing_->initialize();

    EXPECT_CALL(*fms_interface_, getActiveFlightPlan())
        .WillRepeatedly(Return(test_flight_plan_));

    AutopilotFlightDirector autopilot(*aircraft_config_);

    // Run multiple cycles to test timing
    for (int i = 0; i < 10; ++i) {
        auto start = std::chrono::steady_clock::now();
        sequencing_->processWaypointSequencing(test_aircraft_state_, autopilot);
        auto end = std::chrono::steady_clock::now();

        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
        EXPECT_LT(duration.count(), 200);  // Must complete within 200ms
    }
}
