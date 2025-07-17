#include <gtest/gtest.h>
#include "aural_alert_system.h"
#include "warning_system.h"
#include <thread>
#include <chrono>

namespace ap {
namespace test {

class AuralAlertSystemTest : public ::testing::Test {
protected:
    void SetUp() override {
        warning_system_ = createWarningSystem();
        warning_system_->initialize();
        
        aural_system_ = createAuralAlertSystem();
        aural_system_->initialize(warning_system_);
    }
    
    std::shared_ptr<WarningSystem> warning_system_;
    std::unique_ptr<AuralAlertSystem> aural_system_;
};

TEST_F(AuralAlertSystemTest, InitializationTest) {
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_TRUE(status.system_active);
    EXPECT_FALSE(status.currently_playing);
    EXPECT_EQ(status.queue_size, 0);
    EXPECT_GT(status.master_volume, 0.0);
}

TEST_F(AuralAlertSystemTest, ModeAlertTriggerTest) {
    // Trigger alert for altitude hold mode
    StatusCode result = aural_system_->triggerModeAlert(AutopilotMode::ALTITUDE_HOLD);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Update system to process the alert
    aural_system_->update(0.02);
    
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_TRUE(status.currently_playing);
    
    auto active_alerts = aural_system_->getActiveAlerts();
    EXPECT_GT(active_alerts.size(), 0);
}

TEST_F(AuralAlertSystemTest, CriticalAlertPriorityTest) {
    // Trigger low priority alert
    aural_system_->triggerModeAlert(AutopilotMode::ALTITUDE_HOLD);
    
    // Trigger critical alert (go-around)
    aural_system_->triggerModeAlert(AutopilotMode::GO_AROUND);
    
    // Update system
    aural_system_->update(0.02);
    
    // Check that critical alert is playing
    auto active_alerts = aural_system_->getActiveAlerts();
    bool go_around_active = false;
    
    for (const auto& pair : active_alerts) {
        if (pair.second.config.mode == AutopilotMode::GO_AROUND &&
            pair.second.is_playing) {
            go_around_active = true;
            break;
        }
    }
    
    EXPECT_TRUE(go_around_active);
}

TEST_F(AuralAlertSystemTest, CustomAlertTest) {
    StatusCode result = aural_system_->triggerCustomAlert(
        "TEST_ALERT",
        AuralAlertPriority::WARNING,
        "Test warning message");
    
    EXPECT_EQ(result, StatusCode::OK);
    
    aural_system_->update(0.02);
    
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_TRUE(status.currently_playing);
    EXPECT_EQ(status.current_alert_id, "TEST_ALERT");
}

TEST_F(AuralAlertSystemTest, AlertCancellationTest) {
    aural_system_->triggerModeAlert(AutopilotMode::APPROACH);
    aural_system_->update(0.02);
    
    auto active_alerts = aural_system_->getActiveAlerts();
    ASSERT_GT(active_alerts.size(), 0);
    
    std::string alert_id = active_alerts.begin()->first;
    
    StatusCode result = aural_system_->cancelAlert(alert_id);
    EXPECT_EQ(result, StatusCode::OK);
    
    aural_system_->update(0.02);
    
    active_alerts = aural_system_->getActiveAlerts();
    EXPECT_EQ(active_alerts.count(alert_id), 0);
}

TEST_F(AuralAlertSystemTest, MuteAlertTest) {
    aural_system_->triggerModeAlert(AutopilotMode::CLIMB);
    aural_system_->update(0.02);
    
    auto active_alerts = aural_system_->getActiveAlerts();
    ASSERT_GT(active_alerts.size(), 0);
    
    std::string alert_id = active_alerts.begin()->first;
    
    // Mute the alert
    StatusCode result = aural_system_->muteAlert(alert_id, true);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Unmute the alert
    result = aural_system_->muteAlert(alert_id, false);
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(AuralAlertSystemTest, VolumeControlTest) {
    StatusCode result = aural_system_->setMasterVolume(0.5);
    EXPECT_EQ(result, StatusCode::OK);
    
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_EQ(status.master_volume, 0.5);
    
    // Test volume bounds
    result = aural_system_->setMasterVolume(1.5);
    EXPECT_EQ(result, StatusCode::OK);
    
    status = aural_system_->getPlaybackStatus();
    EXPECT_EQ(status.master_volume, 1.0); // Should be clamped to 1.0
}

TEST_F(AuralAlertSystemTest, TimingComplianceTest) {
    // Check initial compliance
    EXPECT_TRUE(aural_system_->isTimingCompliant());
    
    // Trigger critical alert
    aural_system_->triggerModeAlert(AutopilotMode::GO_AROUND);
    
    // Process immediately
    aural_system_->update(0.02);
    
    // Get timing metrics
    auto metrics = aural_system_->getTimingMetrics();
    
    EXPECT_GT(metrics["total_alerts"], 0.0);
    EXPECT_GE(metrics["compliance_rate"], 95.0); // Should maintain high compliance
    
    // Critical alerts should be processed quickly
    if (metrics.count("average_latency_ms") > 0) {
        EXPECT_LT(metrics["average_latency_ms"], 100.0); // Under 100ms for critical
    }
}

TEST_F(AuralAlertSystemTest, AlertConfigurationTest) {
    // Get default configuration for a mode
    auto config = aural_system_->getModeAlertConfig(AutopilotMode::APPROACH);
    ASSERT_TRUE(config.has_value());
    
    EXPECT_EQ(config->mode, AutopilotMode::APPROACH);
    EXPECT_EQ(config->type, AuralAlertType::VOICE);
    EXPECT_EQ(config->priority, AuralAlertPriority::CAUTION);
    
    // Register custom configuration
    AuralAlertConfig custom_config;
    custom_config.mode = AutopilotMode::ALTITUDE_HOLD;
    custom_config.type = AuralAlertType::PATTERN;
    custom_config.priority = AuralAlertPriority::ADVISORY;
    custom_config.frequency_hz = 1200;
    custom_config.duration_ms = 1000;
    custom_config.pattern_count = 5;
    custom_config.pattern_interval_ms = 150;
    custom_config.volume_level = 0.8;
    custom_config.interruptible = true;
    custom_config.repeatable = false;
    custom_config.max_latency = std::chrono::milliseconds(400);
    
    StatusCode result = aural_system_->registerModeAlert(custom_config);
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(AuralAlertSystemTest, CallbackTest) {
    bool callback_triggered = false;
    std::string callback_alert_id;
    std::string callback_event;
    
    int callback_id = aural_system_->registerAlertCallback(
        [&](const std::string& alert_id, const std::string& event) {
            callback_triggered = true;
            callback_alert_id = alert_id;
            callback_event = event;
        });
    
    // Trigger an alert
    aural_system_->triggerModeAlert(AutopilotMode::HEADING_HOLD);
    
    EXPECT_TRUE(callback_triggered);
    EXPECT_EQ(callback_event, "triggered");
    
    // Unregister callback
    bool removed = aural_system_->unregisterAlertCallback(callback_id);
    EXPECT_TRUE(removed);
}

TEST_F(AuralAlertSystemTest, SystemTestMode) {
    // Perform full system test
    StatusCode result = aural_system_->performSystemTest("full");
    EXPECT_EQ(result, StatusCode::OK);
    
    // Test individual components
    result = aural_system_->performSystemTest("tone");
    EXPECT_EQ(result, StatusCode::OK);
    
    result = aural_system_->performSystemTest("voice");
    EXPECT_EQ(result, StatusCode::OK);
    
    result = aural_system_->performSystemTest("pattern");
    EXPECT_EQ(result, StatusCode::OK);
}

TEST_F(AuralAlertSystemTest, VoiceSynthesisConfigTest) {
    StatusCode result = aural_system_->configureVoiceSynthesis("male", 1.2);
    EXPECT_EQ(result, StatusCode::OK);
    
    // Test speech rate bounds
    result = aural_system_->configureVoiceSynthesis("female", 3.0);
    EXPECT_EQ(result, StatusCode::OK); // Should clamp to max rate
}

TEST_F(AuralAlertSystemTest, AlertQueueProcessingTest) {
    // Queue multiple alerts
    for (int i = 0; i < 5; ++i) {
        aural_system_->triggerCustomAlert(
            "ALERT_" + std::to_string(i),
            AuralAlertPriority::STATUS,
            "Test alert " + std::to_string(i));
    }
    
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_EQ(status.queue_size, 5);
    
    // Process alerts
    for (int i = 0; i < 10; ++i) {
        aural_system_->update(0.5); // 500ms updates
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    
    // Queue should be processed
    status = aural_system_->getPlaybackStatus();
    EXPECT_LT(status.queue_size, 5);
}

TEST_F(AuralAlertSystemTest, ResetSystemTest) {
    // Add some alerts
    aural_system_->triggerModeAlert(AutopilotMode::ALTITUDE_HOLD);
    aural_system_->triggerModeAlert(AutopilotMode::HEADING_HOLD);
    
    auto active_alerts = aural_system_->getActiveAlerts();
    EXPECT_GT(active_alerts.size(), 0);
    
    // Reset system
    aural_system_->reset();
    
    active_alerts = aural_system_->getActiveAlerts();
    EXPECT_EQ(active_alerts.size(), 0);
    
    auto status = aural_system_->getPlaybackStatus();
    EXPECT_FALSE(status.currently_playing);
    EXPECT_EQ(status.queue_size, 0);
}

} // namespace test
} // namespace ap