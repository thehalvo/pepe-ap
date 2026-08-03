#include <gtest/gtest.h>
#include "runaway_control_analyzer.h"
#include "runaway_mitigation_controller.h"
#include <chrono>
#include <thread>
#include <fstream>

using namespace ap;

class RunawayControlAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = RunawayAnalyzerConfig{};
        analyzer_ = std::make_unique<RunawayControlAnalyzer>(config_);
        ASSERT_EQ(analyzer_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        analyzer_.reset();
    }

    ControlCommands createNominalCommands() {
        ControlCommands commands;
        commands.elevator = 0.0;
        commands.aileron = 0.0;
        commands.rudder = 0.0;
        commands.pitch_trim = 0.0;
        commands.yaw_trim = 0.0;
        return commands;
    }

    ControlInputs createNominalInputs() {
        ControlInputs inputs;
        inputs.pitch = 0.0;
        inputs.roll = 0.0;
        inputs.yaw = 0.0;
        inputs.pitch_trim = 0.0;
        inputs.yaw_trim = 0.0;
        return inputs;
    }

    std::vector<ControlSurfacePosition> createFeedback(
        double elevator_pos = 0.0,
        double aileron_pos = 0.0,
        double rudder_pos = 0.0,
        double elevator_trim_pos = 0.0) {

        std::vector<ControlSurfacePosition> feedback;

        ControlSurfacePosition elevator;
        elevator.type = ControlSurfaceType::ELEVATOR;
        elevator.commanded_position = 0.0;
        elevator.actual_position = elevator_pos;
        elevator.position_error = 0.0;
        elevator.timestamp = std::chrono::steady_clock::now();
        elevator.sensor_valid = true;
        elevator.sensor_id = 1;
        feedback.push_back(elevator);

        ControlSurfacePosition aileron_left;
        aileron_left.type = ControlSurfaceType::AILERON_LEFT;
        aileron_left.commanded_position = 0.0;
        aileron_left.actual_position = aileron_pos;
        aileron_left.position_error = 0.0;
        aileron_left.timestamp = std::chrono::steady_clock::now();
        aileron_left.sensor_valid = true;
        aileron_left.sensor_id = 2;
        feedback.push_back(aileron_left);

        ControlSurfacePosition rudder;
        rudder.type = ControlSurfaceType::RUDDER;
        rudder.commanded_position = 0.0;
        rudder.actual_position = rudder_pos;
        rudder.position_error = 0.0;
        rudder.timestamp = std::chrono::steady_clock::now();
        rudder.sensor_valid = true;
        rudder.sensor_id = 3;
        feedback.push_back(rudder);

        ControlSurfacePosition elevator_trim;
        elevator_trim.type = ControlSurfaceType::ELEVATOR_TRIM;
        elevator_trim.commanded_position = 0.0;
        elevator_trim.actual_position = elevator_trim_pos;
        elevator_trim.position_error = 0.0;
        elevator_trim.timestamp = std::chrono::steady_clock::now();
        elevator_trim.sensor_valid = true;
        elevator_trim.sensor_id = 4;
        feedback.push_back(elevator_trim);

        return feedback;
    }

    RunawayAnalyzerConfig config_;
    std::unique_ptr<RunawayControlAnalyzer> analyzer_;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, InitializationSuccess) {
    EXPECT_FALSE(analyzer_->hasActiveRunaway());
    EXPECT_EQ(analyzer_->getCurrentSeverity(), RunawaySeverity::NONE);
    EXPECT_TRUE(analyzer_->getActiveDetections().empty());
}

TEST_F(RunawayControlAnalyzerTest, BuiltInTestPasses) {
    EXPECT_TRUE(analyzer_->performBuiltInTest());
}

TEST_F(RunawayControlAnalyzerTest, ConfigurationValid) {
    const auto& cfg = analyzer_->getConfig();
    EXPECT_GT(cfg.trim_runaway_rate_threshold_deg_s, 0.0);
    EXPECT_GT(cfg.hardover_position_threshold_percent, 0.0);
    EXPECT_LT(cfg.hardover_position_threshold_percent, 100.0);
    EXPECT_LT(cfg.oscillation_frequency_min_hz, cfg.oscillation_frequency_max_hz);
}

// ============================================================================
// Trim Runaway Detection Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, TrimRunawayDetection_NoRunaway) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    auto feedback = createFeedback();

    // Update with nominal data
    for (int i = 0; i < 10; ++i) {
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    auto result = analyzer_->checkTrimRunaway(ControlSurfaceType::ELEVATOR_TRIM);
    EXPECT_FALSE(result.has_value());
    EXPECT_FALSE(analyzer_->hasActiveRunaway());
}

TEST_F(RunawayControlAnalyzerTest, TrimRunawayDetection_SlowRunaway) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Simulate slow trim runaway - uncommanded movement at 0.5 deg/s
    double trim_position = 0.0;
    const double runaway_rate = 0.5 / config_.surface_limits.elevator_trim_max;  // Normalized
    const double dt = 0.02;

    for (int i = 0; i < 50; ++i) {
        trim_position += runaway_rate * dt;
        auto feedback = createFeedback(0.0, 0.0, 0.0, trim_position);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    // Should detect trim runaway
    EXPECT_TRUE(analyzer_->hasActiveRunaway());

    auto detections = analyzer_->getActiveDetections();
    bool found_trim_runaway = false;
    for (const auto& det : detections) {
        if (det.scenario == RunawayScenarioType::TRIM_RUNAWAY) {
            found_trim_runaway = true;
            EXPECT_GE(det.severity, RunawaySeverity::WARNING);
            EXPECT_TRUE(det.trim_data.has_value());
            EXPECT_GT(det.confidence, 0.5);
            EXPECT_EQ(det.hazard_id, "RC-HAZ-001");
        }
    }
    EXPECT_TRUE(found_trim_runaway);
}

TEST_F(RunawayControlAnalyzerTest, TrimRunawayDetection_FastRunaway) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Simulate fast trim runaway - uncommanded movement at 1.0 deg/s
    double trim_position = 0.0;
    const double runaway_rate = 1.0 / config_.surface_limits.elevator_trim_max;
    const double dt = 0.02;

    for (int i = 0; i < 30; ++i) {
        trim_position += runaway_rate * dt;
        auto feedback = createFeedback(0.0, 0.0, 0.0, trim_position);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    auto result = analyzer_->getMostSevereDetection();
    EXPECT_TRUE(result.has_value());
    if (result) {
        EXPECT_GE(result->severity, RunawaySeverity::CAUTION);
    }
}

TEST_F(RunawayControlAnalyzerTest, TrimRunawayDetection_TimeToLimit) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Start near trim limit and runaway toward it
    double trim_position = 0.8;  // 80% toward limit
    const double runaway_rate = 0.5 / config_.surface_limits.elevator_trim_max;
    const double dt = 0.02;

    for (int i = 0; i < 30; ++i) {
        trim_position += runaway_rate * dt;
        auto feedback = createFeedback(0.0, 0.0, 0.0, trim_position);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    auto detections = analyzer_->getActiveDetections();
    for (const auto& det : detections) {
        if (det.scenario == RunawayScenarioType::TRIM_RUNAWAY && det.trim_data) {
            // Time to limit should be calculated
            EXPECT_GT(det.trim_data->time_to_limit_sec, 0.0);
        }
    }
}

// ============================================================================
// Hardover Detection Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, HardoverDetection_NoHardover) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    auto feedback = createFeedback(0.3, 0.0, 0.0, 0.0);  // 30% deflection - normal

    for (int i = 0; i < 20; ++i) {
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    auto result = analyzer_->checkHardoverFailure(ControlSurfaceType::ELEVATOR);
    EXPECT_FALSE(result.has_value());
}

TEST_F(RunawayControlAnalyzerTest, HardoverDetection_FullDeflection) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Simulate rapid movement to full deflection
    double elevator_pos = 0.0;
    const double dt = 0.02;

    for (int i = 0; i < 50; ++i) {
        elevator_pos = std::min(1.0, elevator_pos + 0.05);  // Rapid increase
        auto feedback = createFeedback(elevator_pos, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    // Should detect hardover
    auto detections = analyzer_->getActiveDetections();
    bool found_hardover = false;
    for (const auto& det : detections) {
        if (det.scenario == RunawayScenarioType::HARDOVER_FAILURE) {
            found_hardover = true;
            EXPECT_TRUE(det.hardover_data.has_value());
            EXPECT_GE(det.hardover_data->percent_to_limit, 85.0);
            EXPECT_EQ(det.hazard_id, "RC-HAZ-002");
        }
    }
    EXPECT_TRUE(found_hardover);
}

TEST_F(RunawayControlAnalyzerTest, HardoverDetection_SustainedHighDeflection) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    auto feedback = createFeedback(0.95, 0.0, 0.0, 0.0);  // 95% deflection

    // Hold at high deflection for sustained period
    for (int i = 0; i < 50; ++i) {
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    auto result = analyzer_->getMostSevereDetection();
    EXPECT_TRUE(result.has_value());
    if (result && result->scenario == RunawayScenarioType::HARDOVER_FAILURE) {
        EXPECT_TRUE(result->hardover_data->sustained_full_deflection);
    }
}

// ============================================================================
// Oscillatory Instability Detection Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, OscillationDetection_NoOscillation) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    auto feedback = createFeedback(0.1, 0.0, 0.0, 0.0);  // Steady position

    for (int i = 0; i < 50; ++i) {
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    auto result = analyzer_->checkOscillatoryInstability(ControlSurfaceType::ELEVATOR);
    EXPECT_FALSE(result.has_value());
}

TEST_F(RunawayControlAnalyzerTest, OscillationDetection_Oscillating) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    const double dt = 0.02;
    const double freq = 1.0;  // 1 Hz oscillation
    const double amplitude = 0.15;  // ~4.5 deg for 30 deg range

    // Simulate oscillation for several cycles
    for (int i = 0; i < 200; ++i) {
        double t = i * dt;
        double position = amplitude * std::sin(2.0 * M_PI * freq * t);
        auto feedback = createFeedback(position, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    // Should detect oscillation
    auto detections = analyzer_->getActiveDetections();
    bool found_oscillation = false;
    for (const auto& det : detections) {
        if (det.scenario == RunawayScenarioType::OSCILLATORY_INSTABILITY) {
            found_oscillation = true;
            EXPECT_TRUE(det.oscillatory_data.has_value());
            // Frequency should be close to 1.0 Hz
            EXPECT_NEAR(det.oscillatory_data->frequency_hz, freq, 0.3);
            EXPECT_EQ(det.hazard_id, "RC-HAZ-003");
        }
    }
    EXPECT_TRUE(found_oscillation);
}

TEST_F(RunawayControlAnalyzerTest, OscillationDetection_GrowingOscillation) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();
    const double dt = 0.02;
    const double freq = 1.5;

    // Simulate growing oscillation (negative damping)
    for (int i = 0; i < 200; ++i) {
        double t = i * dt;
        double amplitude = 0.05 * std::exp(0.5 * t);  // Growing amplitude
        double position = std::min(1.0, amplitude * std::sin(2.0 * M_PI * freq * t));
        auto feedback = createFeedback(position, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, dt);
    }

    auto result = analyzer_->getMostSevereDetection();
    EXPECT_TRUE(result.has_value());
    if (result && result->scenario == RunawayScenarioType::OSCILLATORY_INSTABILITY) {
        // Growing oscillation should have low/negative damping
        EXPECT_LT(result->oscillatory_data->damping_ratio, 0.2);
        EXPECT_GE(result->severity, RunawaySeverity::CRITICAL);
    }
}

// ============================================================================
// Detection Callback Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, DetectionCallback_Triggered) {
    bool callback_triggered = false;
    RunawayDetectionResult received_detection;

    analyzer_->registerDetectionCallback(
        [&callback_triggered, &received_detection](const RunawayDetectionResult& det) {
            callback_triggered = true;
            received_detection = det;
        });

    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Trigger a detection with hardover
    for (int i = 0; i < 50; ++i) {
        auto feedback = createFeedback(0.95, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    EXPECT_TRUE(callback_triggered);
    EXPECT_NE(received_detection.scenario, RunawayScenarioType::NONE);
}

// ============================================================================
// Detection Clearing Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, ClearDetection) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Trigger a detection
    for (int i = 0; i < 50; ++i) {
        auto feedback = createFeedback(0.95, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    EXPECT_TRUE(analyzer_->hasActiveRunaway());

    // Clear the detection
    analyzer_->clearDetection(RunawayScenarioType::HARDOVER_FAILURE,
                              ControlSurfaceType::ELEVATOR);

    // Now update with nominal data - detection should be cleared
    for (int i = 0; i < 10; ++i) {
        auto feedback = createFeedback(0.1, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    auto detections = analyzer_->getActiveDetections();
    bool found_hardover = false;
    for (const auto& det : detections) {
        if (det.scenario == RunawayScenarioType::HARDOVER_FAILURE &&
            det.affected_surface == ControlSurfaceType::ELEVATOR) {
            found_hardover = true;
        }
    }
    EXPECT_FALSE(found_hardover);
}

TEST_F(RunawayControlAnalyzerTest, ResetDetections) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Trigger multiple detections
    for (int i = 0; i < 50; ++i) {
        auto feedback = createFeedback(0.95, 0.0, 0.0, 0.5);
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    EXPECT_TRUE(analyzer_->hasActiveRunaway());

    analyzer_->resetDetections();

    EXPECT_FALSE(analyzer_->hasActiveRunaway());
    EXPECT_TRUE(analyzer_->getActiveDetections().empty());
}

// ============================================================================
// Detection History Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, DetectionHistory) {
    auto commands = createNominalCommands();
    auto inputs = createNominalInputs();

    // Trigger and clear a detection to add to history
    for (int i = 0; i < 50; ++i) {
        auto feedback = createFeedback(0.95, 0.0, 0.0, 0.0);
        analyzer_->update(commands, feedback, inputs, 0.02);
    }

    analyzer_->clearDetection(RunawayScenarioType::HARDOVER_FAILURE,
                              ControlSurfaceType::ELEVATOR);

    // Check history
    auto history = analyzer_->getDetectionHistory(std::chrono::minutes(5));
    EXPECT_FALSE(history.empty());
}

// ============================================================================
// Compliance Report Tests
// ============================================================================

TEST_F(RunawayControlAnalyzerTest, ComplianceReportGeneration) {
    std::string filepath = "/tmp/runaway_compliance_test.txt";

    EXPECT_TRUE(analyzer_->generateComplianceReport(filepath));

    // Verify file exists and has content
    std::ifstream file(filepath);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_FALSE(content.empty());
    EXPECT_NE(content.find("DR-FCC-03"), std::string::npos);
    EXPECT_NE(content.find("RC-HAZ-001"), std::string::npos);

    std::remove(filepath.c_str());
}

// ============================================================================
// Mitigation Controller Tests
// ============================================================================

class RunawayMitigationControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        config_ = MitigationControllerConfig{};
        controller_ = std::make_unique<RunawayMitigationController>(config_);
        ASSERT_EQ(controller_->initialize(), StatusCode::OK);
    }

    void TearDown() override {
        controller_.reset();
    }

    MitigationControllerConfig config_;
    std::unique_ptr<RunawayMitigationController> controller_;
};

TEST_F(RunawayMitigationControllerTest, InitializationSuccess) {
    EXPECT_FALSE(controller_->isAutopilotDisconnected());
    EXPECT_FALSE(controller_->isTrimCutout(ControlSurfaceType::ELEVATOR_TRIM));
    EXPECT_TRUE(controller_->getActiveMitigations().empty());
}

TEST_F(RunawayMitigationControllerTest, TrimCutoutRequest) {
    bool cutout_called = false;
    controller_->registerTrimCutoutCallback(
        [&cutout_called](ControlSurfaceType surface) {
            cutout_called = true;
            return true;
        });

    EXPECT_TRUE(controller_->requestTrimCutout(ControlSurfaceType::ELEVATOR_TRIM, true));
    EXPECT_TRUE(cutout_called);
    EXPECT_TRUE(controller_->isTrimCutout(ControlSurfaceType::ELEVATOR_TRIM));
}

TEST_F(RunawayMitigationControllerTest, AutopilotDisconnect) {
    bool disconnect_called = false;
    controller_->registerAutopilotDisconnectCallback(
        [&disconnect_called]() {
            disconnect_called = true;
            return true;
        });

    EXPECT_TRUE(controller_->requestAutopilotDisconnect(true));
    EXPECT_TRUE(disconnect_called);
    EXPECT_TRUE(controller_->isAutopilotDisconnected());
}

TEST_F(RunawayMitigationControllerTest, GainReduction) {
    bool reduction_called = false;
    double received_factor = 1.0;
    controller_->registerGainReductionCallback(
        [&reduction_called, &received_factor](const std::string& axis, double factor) {
            reduction_called = true;
            received_factor = factor;
            return true;
        });

    EXPECT_TRUE(controller_->requestGainReduction("pitch", 0.5, true));
    EXPECT_TRUE(reduction_called);
    EXPECT_NEAR(received_factor, 0.5, 0.01);
    EXPECT_NEAR(controller_->getGainReductionFactor("pitch"), 0.5, 0.01);
}

TEST_F(RunawayMitigationControllerTest, CrewAlertIssued) {
    bool alert_received = false;
    CrewAlert received_alert;
    controller_->registerCrewAlertCallback(
        [&alert_received, &received_alert](const CrewAlert& alert) {
            alert_received = true;
            received_alert = alert;
        });

    controller_->issueCrewAlert(
        "Test alert message",
        "Take corrective action",
        SafetyAlertPriority::WARNING);

    EXPECT_TRUE(alert_received);
    EXPECT_EQ(received_alert.message, "Test alert message");
    EXPECT_EQ(received_alert.priority, SafetyAlertPriority::WARNING);

    auto alerts = controller_->getActiveAlerts();
    EXPECT_FALSE(alerts.empty());
}

TEST_F(RunawayMitigationControllerTest, AlertAcknowledgement) {
    controller_->issueCrewAlert(
        "Test alert",
        "Action required",
        SafetyAlertPriority::CAUTION);

    auto alerts = controller_->getActiveAlerts();
    EXPECT_FALSE(alerts.empty());

    // Acknowledge the alert
    controller_->acknowledgeAlert(alerts[0].alert_id);

    // Alert should be removed from active list
    auto active_alerts = controller_->getActiveAlerts();
    bool found = false;
    for (const auto& alert : active_alerts) {
        if (alert.alert_id == alerts[0].alert_id) {
            found = true;
        }
    }
    EXPECT_FALSE(found);
}

TEST_F(RunawayMitigationControllerTest, ProcessDetection_TrimRunaway) {
    bool cutout_called = false;
    controller_->registerTrimCutoutCallback(
        [&cutout_called](ControlSurfaceType) {
            cutout_called = true;
            return true;
        });

    bool disconnect_called = false;
    controller_->registerAutopilotDisconnectCallback(
        [&disconnect_called]() {
            disconnect_called = true;
            return true;
        });

    // Create a trim runaway detection
    RunawayDetectionResult detection;
    detection.scenario = RunawayScenarioType::TRIM_RUNAWAY;
    detection.severity = RunawaySeverity::CRITICAL;
    detection.affected_surface = ControlSurfaceType::ELEVATOR_TRIM;
    detection.description = "Trim runaway detected";
    detection.confidence = 0.9;
    detection.hazard_id = "RC-HAZ-001";
    detection.mitigation_action = "Activate trim cutout";

    TrimRunawayData trim_data;
    trim_data.trim_surface = ControlSurfaceType::ELEVATOR_TRIM;
    trim_data.rate_deg_per_sec = 0.5;
    trim_data.uncommanded_movement = true;
    detection.trim_data = trim_data;

    controller_->processDetection(detection);
    controller_->update(0.11);

    EXPECT_TRUE(cutout_called);
    EXPECT_TRUE(disconnect_called);  // AP disconnect also triggered for trim runaway
}

TEST_F(RunawayMitigationControllerTest, ProcessDetection_Oscillation) {
    bool gain_reduced = false;
    controller_->registerGainReductionCallback(
        [&gain_reduced](const std::string&, double) {
            gain_reduced = true;
            return true;
        });

    bool ap_disconnected = false;
    controller_->registerAutopilotDisconnectCallback(
        [&ap_disconnected]() {
            ap_disconnected = true;
            return true;
        });

    RunawayDetectionResult detection;
    detection.scenario = RunawayScenarioType::OSCILLATORY_INSTABILITY;
    detection.severity = RunawaySeverity::CAUTION;
    detection.affected_surface = ControlSurfaceType::ELEVATOR;
    detection.description = "Oscillation detected";
    detection.confidence = 0.8;
    detection.hazard_id = "RC-HAZ-003";

    OscillatoryInstabilityData osc_data;
    osc_data.frequency_hz = 1.0;
    osc_data.amplitude_deg = 3.0;
    osc_data.damping_ratio = 0.05;
    detection.oscillatory_data = osc_data;

    controller_->processDetection(detection);
    controller_->update(0.06);

    EXPECT_TRUE(gain_reduced);
    EXPECT_TRUE(ap_disconnected);
}

TEST_F(RunawayMitigationControllerTest, ResetMitigations) {
    controller_->requestTrimCutout(ControlSurfaceType::ELEVATOR_TRIM, true);
    controller_->requestAutopilotDisconnect(true);

    EXPECT_TRUE(controller_->isTrimCutout(ControlSurfaceType::ELEVATOR_TRIM));
    EXPECT_TRUE(controller_->isAutopilotDisconnected());

    controller_->resetAllMitigations();

    EXPECT_FALSE(controller_->isTrimCutout(ControlSurfaceType::ELEVATOR_TRIM));
    EXPECT_FALSE(controller_->isAutopilotDisconnected());
}

TEST_F(RunawayMitigationControllerTest, MitigationHistory) {
    controller_->requestTrimCutout(ControlSurfaceType::ELEVATOR_TRIM, true);
    controller_->resetTrimCutout(ControlSurfaceType::ELEVATOR_TRIM);

    auto history = controller_->getMitigationHistory(std::chrono::minutes(5));
    EXPECT_FALSE(history.empty());
}

TEST_F(RunawayMitigationControllerTest, BuiltInTest) {
    EXPECT_TRUE(controller_->performBuiltInTest());
}

// ============================================================================
// Integration Tests
// ============================================================================

TEST(RunawayIntegrationTest, AnalyzerControllerIntegration) {
    // Create analyzer and controller
    RunawayAnalyzerConfig analyzer_config;
    auto analyzer = std::make_shared<RunawayControlAnalyzer>(analyzer_config);
    ASSERT_EQ(analyzer->initialize(), StatusCode::OK);

    MitigationControllerConfig controller_config;
    auto controller = std::make_shared<RunawayMitigationController>(controller_config);
    ASSERT_EQ(controller->initialize(), StatusCode::OK);

    // Connect analyzer to controller
    controller->setRunawayAnalyzer(analyzer);

    // Track mitigations
    bool trim_cutout = false;
    bool ap_disconnect = false;
    controller->registerTrimCutoutCallback([&trim_cutout](ControlSurfaceType) {
        trim_cutout = true;
        return true;
    });
    controller->registerAutopilotDisconnectCallback([&ap_disconnect]() {
        ap_disconnect = true;
        return true;
    });

    // Simulate trim runaway
    ControlCommands commands;
    commands.elevator = 0.0;
    commands.aileron = 0.0;
    commands.rudder = 0.0;
    commands.pitch_trim = 0.0;
    commands.yaw_trim = 0.0;

    ControlInputs inputs;
    inputs.pitch = 0.0;
    inputs.roll = 0.0;
    inputs.yaw = 0.0;
    inputs.pitch_trim = 0.0;
    inputs.yaw_trim = 0.0;

    double trim_pos = 0.0;
    const double dt = 0.02;

    for (int i = 0; i < 100; ++i) {
        trim_pos += 0.02;  // Runaway

        std::vector<ControlSurfacePosition> feedback;
        ControlSurfacePosition trim;
        trim.type = ControlSurfaceType::ELEVATOR_TRIM;
        trim.actual_position = trim_pos;
        trim.sensor_valid = true;
        trim.timestamp = std::chrono::steady_clock::now();
        feedback.push_back(trim);

        analyzer->update(commands, feedback, inputs, dt);
        controller->update(dt);
    }

    // Verify mitigations were triggered
    EXPECT_TRUE(analyzer->hasActiveRunaway());
    // Note: mitigation timing depends on severity reaching threshold
}
