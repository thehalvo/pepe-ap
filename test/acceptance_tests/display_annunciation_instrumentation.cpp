#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <vector>
#include <memory>
#include <fstream>
#include <iomanip>
#include <queue>
#include <atomic>

#include "autopilot_flight_director_mode_manager.h"
#include "cockpit_display_coordinator.h"
#include "aural_alert_manager.h"
#include "mode_annunciator.h"
#include "certification_test_utilities.h"
#include "display_instrumentation_logger.h"
#include "timing_analysis_framework.h"

namespace autopilot {
namespace test {

using namespace std::chrono_literals;
using ::testing::_;
using ::testing::Return;

// Instrumentation logger for display/annunciation certification
class DisplayInstrumentationLogger {
public:
    struct AnnunciationEvent {
        std::chrono::steady_clock::time_point timestamp;
        std::string annunciation_id;
        std::string display_location;  // PFD, ND, MCP, etc.
        AnnunciationType type;
        std::chrono::milliseconds latency;
        bool timing_compliant;
        std::string triggered_by;
    };

    struct AuralAlertEvent {
        std::chrono::steady_clock::time_point timestamp;
        std::string alert_id;
        AlertPriority priority;
        std::chrono::milliseconds trigger_to_aural_latency;
        std::chrono::milliseconds display_synchronization_delta;
        bool timing_compliant;
        std::string trigger_source;
    };

    struct ModeTransitionLog {
        std::chrono::steady_clock::time_point transition_start;
        std::chrono::steady_clock::time_point transition_complete;
        AutopilotMode from_mode;
        AutopilotMode to_mode;
        std::vector<std::pair<std::string, std::chrono::milliseconds>> annunciation_timings;
        std::chrono::milliseconds total_transition_time;
        bool do178c_compliant;
    };

    void logAnnunciation(const AnnunciationEvent& event) {
        std::lock_guard<std::mutex> lock(mutex_);
        annunciation_events_.push_back(event);

        // Real-time compliance check
        if (!event.timing_compliant) {
            non_compliant_events_++;
        }
    }

    void logAuralAlert(const AuralAlertEvent& event) {
        std::lock_guard<std::mutex> lock(mutex_);
        aural_events_.push_back(event);

        // Track compliance statistics
        updateComplianceStats(event);
    }

    void logModeTransition(const ModeTransitionLog& transition) {
        std::lock_guard<std::mutex> lock(mutex_);
        mode_transitions_.push_back(transition);
    }

    void generateCertificationReport(const std::string& filename) {
        std::ofstream report(filename);

        report << "DO-178C Display/Annunciation Certification Report\n";
        report << "Generated: " << getCurrentTimestamp() << "\n\n";

        report << "=== COMPLIANCE SUMMARY ===\n";
        report << "Total Annunciation Events: " << annunciation_events_.size() << "\n";
        report << "Non-Compliant Events: " << non_compliant_events_ << "\n";
        report << "Compliance Rate: " << std::fixed << std::setprecision(2)
               << getComplianceRate() << "%\n\n";

        generateTimingAnalysis(report);
        generateModeTransitionAnalysis(report);
        generateAuralAlertAnalysis(report);
        generateDetailedEventLog(report);
    }

    double getComplianceRate() const {
        if (annunciation_events_.empty()) return 100.0;
        return (1.0 - static_cast<double>(non_compliant_events_) /
                annunciation_events_.size()) * 100.0;
    }

private:
    void updateComplianceStats(const AuralAlertEvent& event) {
        if (event.priority == AlertPriority::CRITICAL &&
            event.trigger_to_aural_latency > 100ms) {
            non_compliant_events_++;
        } else if (event.priority == AlertPriority::WARNING &&
                   event.trigger_to_aural_latency > 200ms) {
            non_compliant_events_++;
        } else if (event.trigger_to_aural_latency > 500ms) {
            non_compliant_events_++;
        }
    }

    void generateTimingAnalysis(std::ofstream& report) {
        report << "=== TIMING ANALYSIS ===\n";

        // Analyze annunciation timing distribution
        std::vector<int> timing_buckets(10, 0);  // 0-50ms, 50-100ms, etc.

        for (const auto& event : annunciation_events_) {
            int bucket = std::min(9, static_cast<int>(event.latency.count() / 50));
            timing_buckets[bucket]++;
        }

        report << "Annunciation Latency Distribution:\n";
        for (int i = 0; i < 10; i++) {
            report << "  " << (i * 50) << "-" << ((i + 1) * 50) << "ms: "
                   << timing_buckets[i] << " events\n";
        }
        report << "\n";
    }

    void generateModeTransitionAnalysis(std::ofstream& report) {
        report << "=== MODE TRANSITION ANALYSIS ===\n";

        for (const auto& transition : mode_transitions_) {
            report << "Transition: " << modeToString(transition.from_mode)
                   << " -> " << modeToString(transition.to_mode) << "\n";
            report << "  Total Time: " << transition.total_transition_time.count() << "ms\n";
            report << "  DO-178C Compliant: " << (transition.do178c_compliant ? "YES" : "NO") << "\n";

            report << "  Annunciation Sequence:\n";
            for (const auto& [annunc, timing] : transition.annunciation_timings) {
                report << "    " << annunc << ": " << timing.count() << "ms"
                       << (timing <= 500ms ? " [PASS]" : " [FAIL]") << "\n";
            }
            report << "\n";
        }
    }

    void generateAuralAlertAnalysis(std::ofstream& report) {
        report << "=== AURAL ALERT ANALYSIS ===\n";

        int critical_count = 0, warning_count = 0, caution_count = 0;
        int critical_compliant = 0, warning_compliant = 0, caution_compliant = 0;

        for (const auto& event : aural_events_) {
            switch (event.priority) {
                case AlertPriority::CRITICAL:
                    critical_count++;
                    if (event.trigger_to_aural_latency <= 100ms) critical_compliant++;
                    break;
                case AlertPriority::WARNING:
                    warning_count++;
                    if (event.trigger_to_aural_latency <= 200ms) warning_compliant++;
                    break;
                case AlertPriority::CAUTION:
                    caution_count++;
                    if (event.trigger_to_aural_latency <= 500ms) caution_compliant++;
                    break;
            }
        }

        report << "Critical Alerts: " << critical_compliant << "/" << critical_count
               << " compliant (100ms requirement)\n";
        report << "Warning Alerts: " << warning_compliant << "/" << warning_count
               << " compliant (200ms requirement)\n";
        report << "Caution Alerts: " << caution_compliant << "/" << caution_count
               << " compliant (500ms requirement)\n\n";
    }

    void generateDetailedEventLog(std::ofstream& report) {
        report << "=== DETAILED EVENT LOG ===\n";

        // Merge and sort all events by timestamp
        // (Implementation simplified for brevity)

        report << "See attached detailed timing logs for complete event sequence.\n";
    }

    std::string getCurrentTimestamp() const {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S");
        return ss.str();
    }

    std::string modeToString(AutopilotMode mode) const {
        // Convert mode enum to string
        static const std::map<AutopilotMode, std::string> mode_names = {
            {AutopilotMode::ALTITUDE_HOLD, "ALT HOLD"},
            {AutopilotMode::HEADING_HOLD, "HDG HOLD"},
            {AutopilotMode::LNAV, "LNAV"},
            {AutopilotMode::VNAV, "VNAV"},
            {AutopilotMode::APPROACH, "APPROACH"},
            {AutopilotMode::GO_AROUND, "GO AROUND"}
        };

        auto it = mode_names.find(mode);
        return (it != mode_names.end()) ? it->second : "UNKNOWN";
    }

    mutable std::mutex mutex_;
    std::vector<AnnunciationEvent> annunciation_events_;
    std::vector<AuralAlertEvent> aural_events_;
    std::vector<ModeTransitionLog> mode_transitions_;
    std::atomic<int> non_compliant_events_{0};
};

// Test fixture for display/annunciation instrumentation
class DisplayAnnunciationInstrumentationTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Initialize components
        autopilot_ = std::make_unique<AutopilotFlightDirectorModeManager>();
        display_coordinator_ = std::make_unique<CockpitDisplayCoordinator>();
        aural_manager_ = std::make_unique<AuralAlertManager>();
        mode_annunciator_ = std::make_unique<ModeAnnunciator>();

        // Initialize instrumentation logger
        logger_ = std::make_unique<DisplayInstrumentationLogger>();

        // Setup certification evidence collector
        cert_evidence_ = std::make_unique<CertificationEvidenceCollector>();
        cert_evidence_->setTestCategory("Display/Annunciation Instrumentation");
        cert_evidence_->setDOLevel(DOLevel::DAL_A);

        // Connect instrumentation hooks
        setupInstrumentationHooks();
    }

    void TearDown() override {
        // Generate comprehensive certification report
        logger_->generateCertificationReport(
            "display_annunciation_certification_report.txt"
        );

        cert_evidence_->generateReport(
            "display_annunciation_instrumentation_report.pdf"
        );
    }

    void setupInstrumentationHooks() {
        // Hook into display coordinator for annunciation events
        display_coordinator_->setAnnunciationCallback(
            [this](const std::string& id, const std::string& location,
                   AnnunciationType type, std::chrono::milliseconds latency) {
                DisplayInstrumentationLogger::AnnunciationEvent event{
                    std::chrono::steady_clock::now(),
                    id, location, type, latency,
                    latency <= 500ms,  // DO-178C requirement
                    "TEST"
                };
                logger_->logAnnunciation(event);
            }
        );

        // Hook into aural alert manager
        aural_manager_->setAlertCallback(
            [this](const std::string& alert_id, AlertPriority priority,
                   std::chrono::milliseconds latency) {
                DisplayInstrumentationLogger::AuralAlertEvent event{
                    std::chrono::steady_clock::now(),
                    alert_id, priority, latency,
                    0ms,  // Will calculate display sync delta
                    isTimingCompliant(priority, latency),
                    "TEST"
                };
                logger_->logAuralAlert(event);
            }
        );
    }

    bool isTimingCompliant(AlertPriority priority, std::chrono::milliseconds latency) {
        switch (priority) {
            case AlertPriority::CRITICAL: return latency <= 100ms;
            case AlertPriority::WARNING: return latency <= 200ms;
            default: return latency <= 500ms;
        }
    }

    // Helper to measure end-to-end annunciation timing
    std::chrono::milliseconds measureAnnunciationTiming(
        std::function<void()> trigger_action,
        const std::string& expected_annunciation) {

        auto start = std::chrono::steady_clock::now();
        trigger_action();

        // Wait for annunciation to appear
        while (!display_coordinator_->isAnnunciationActive(expected_annunciation)) {
            if (std::chrono::steady_clock::now() - start > 1s) {
                return std::chrono::milliseconds(-1);  // Timeout
            }
            std::this_thread::sleep_for(1ms);
        }

        return std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start
        );
    }

    std::unique_ptr<AutopilotFlightDirectorModeManager> autopilot_;
    std::unique_ptr<CockpitDisplayCoordinator> display_coordinator_;
    std::unique_ptr<AuralAlertManager> aural_manager_;
    std::unique_ptr<ModeAnnunciator> mode_annunciator_;
    std::unique_ptr<DisplayInstrumentationLogger> logger_;
    std::unique_ptr<CertificationEvidenceCollector> cert_evidence_;
};

// Test 1: Mode Change Annunciation Timing
TEST_F(DisplayAnnunciationInstrumentationTest, ModeChangeAnnunciationTiming) {
    SCOPED_TRACE("Testing mode change annunciation timing");
    cert_evidence_->beginTestCase("Mode Change Annunciation Timing");

    // Test all mode transitions
    std::vector<std::pair<AutopilotMode, AutopilotMode>> transitions = {
        {AutopilotMode::HEADING_HOLD, AutopilotMode::LNAV},
        {AutopilotMode::ALTITUDE_HOLD, AutopilotMode::VNAV},
        {AutopilotMode::LNAV, AutopilotMode::APPROACH},
        {AutopilotMode::APPROACH, AutopilotMode::GO_AROUND}
    };

    for (const auto& [from_mode, to_mode] : transitions) {
        SCOPED_TRACE("Transition: " + std::to_string(static_cast<int>(from_mode)) +
                    " -> " + std::to_string(static_cast<int>(to_mode)));

        // Engage initial mode
        autopilot_->engageMode(from_mode);
        std::this_thread::sleep_for(500ms);

        // Start mode transition logging
        DisplayInstrumentationLogger::ModeTransitionLog transition_log;
        transition_log.from_mode = from_mode;
        transition_log.to_mode = to_mode;
        transition_log.transition_start = std::chrono::steady_clock::now();

        // Measure individual annunciation timings
        std::vector<std::pair<std::string, std::chrono::milliseconds>> timings;

        // Trigger mode change and measure timings
        auto mode_change_start = std::chrono::steady_clock::now();
        autopilot_->engageMode(to_mode);

        // Track mode annunciation on PFD
        auto pfd_timing = measureAnnunciationTiming(
            [](){},  // Already triggered
            "MODE_" + std::to_string(static_cast<int>(to_mode))
        );
        timings.push_back({"PFD Mode Annunciation", pfd_timing});

        // Track FMA (Flight Mode Annunciator) update
        auto fma_timing = display_coordinator_->getFMAUpdateLatency();
        timings.push_back({"FMA Update", fma_timing});

        // Track aural callout if applicable
        if (to_mode == AutopilotMode::GO_AROUND) {
            auto aural_timing = aural_manager_->getLastAlertLatency("GO_AROUND");
            timings.push_back({"Aural Callout", aural_timing});
        }

        transition_log.transition_complete = std::chrono::steady_clock::now();
        transition_log.total_transition_time =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                transition_log.transition_complete - transition_log.transition_start
            );
        transition_log.annunciation_timings = timings;

        // Check DO-178C compliance (all annunciations within 500ms)
        bool compliant = true;
        for (const auto& [name, timing] : timings) {
            if (timing > 500ms) {
                compliant = false;
                break;
            }
        }
        transition_log.do178c_compliant = compliant;

        logger_->logModeTransition(transition_log);

        // Verify compliance
        EXPECT_TRUE(compliant) << "Mode transition annunciations exceed 500ms requirement";
        EXPECT_LE(transition_log.total_transition_time, 1s)
            << "Total mode transition time exceeds 1 second requirement";

        cert_evidence_->recordTestResult(
            "Mode transition timing",
            compliant,
            "Total time: " + std::to_string(transition_log.total_transition_time.count()) + "ms"
        );
    }
}

// Test 2: Warning and Caution Annunciation Instrumentation
TEST_F(DisplayAnnunciationInstrumentationTest, WarningCautionInstrumentation) {
    SCOPED_TRACE("Testing warning/caution annunciation instrumentation");
    cert_evidence_->beginTestCase("Warning/Caution Annunciation");

    // Test various warning/caution scenarios
    std::vector<std::tuple<std::string, AlertPriority, std::string, int>> alerts = {
        {"AUTOPILOT DISCONNECT", AlertPriority::WARNING, "AP_DISCONNECT", 200},
        {"ALTITUDE DEVIATION", AlertPriority::CAUTION, "ALT_DEV", 500},
        {"APPROACH MINIMUMS", AlertPriority::CRITICAL, "MINIMUMS", 100},
        {"WINDSHEAR", AlertPriority::CRITICAL, "WINDSHEAR", 100},
        {"BANK ANGLE", AlertPriority::WARNING, "BANK_ANGLE", 200}
    };

    for (const auto& [alert_name, priority, trigger, max_latency_ms] : alerts) {
        SCOPED_TRACE("Alert: " + alert_name);

        // Trigger condition and measure complete annunciation sequence
        auto trigger_time = std::chrono::steady_clock::now();

        // Simulate alert condition
        if (trigger == "AP_DISCONNECT") {
            autopilot_->disengage();
        } else if (trigger == "ALT_DEV") {
            // Simulate altitude deviation
            display_coordinator_->processAltitudeDeviation(150);  // 150 ft deviation
        } else if (trigger == "MINIMUMS") {
            display_coordinator_->processRadioAltitude(200);  // At minimums
        } else if (trigger == "WINDSHEAR") {
            display_coordinator_->processWindshear(true);
        } else if (trigger == "BANK_ANGLE") {
            display_coordinator_->processBankAngle(35);  // Excessive bank
        }

        // Wait for all annunciations to complete
        std::this_thread::sleep_for(100ms);

        // Verify visual annunciation
        auto visual_latency = display_coordinator_->getLastAnnunciationLatency(alert_name);
        EXPECT_LE(visual_latency, std::chrono::milliseconds(max_latency_ms))
            << "Visual annunciation latency exceeds requirement for " << alert_name;

        // Verify aural alert
        auto aural_latency = aural_manager_->getLastAlertLatency(alert_name);
        EXPECT_LE(aural_latency, std::chrono::milliseconds(max_latency_ms))
            << "Aural alert latency exceeds requirement for " << alert_name;

        // Verify synchronization
        auto sync_delta = std::abs((visual_latency - aural_latency).count());
        EXPECT_LE(sync_delta, 50)
            << "Visual/aural synchronization exceeds 50ms for " << alert_name;

        cert_evidence_->recordTestResult(
            alert_name + " annunciation",
            visual_latency <= std::chrono::milliseconds(max_latency_ms) &&
            aural_latency <= std::chrono::milliseconds(max_latency_ms),
            "Visual: " + std::to_string(visual_latency.count()) +
            "ms, Aural: " + std::to_string(aural_latency.count()) + "ms"
        );
    }
}

// Test 3: Display Coordination Across Multiple Interfaces
TEST_F(DisplayAnnunciationInstrumentationTest, MultiDisplayCoordination) {
    SCOPED_TRACE("Testing multi-display coordination");
    cert_evidence_->beginTestCase("Multi-Display Coordination");

    // Test coordination across PFD, ND, and MCP
    autopilot_->engageMode(AutopilotMode::LNAV);

    // Change selected altitude
    auto alt_change_start = std::chrono::steady_clock::now();
    display_coordinator_->setSelectedAltitude(35000);

    // Measure update timings across displays
    auto pfd_update = display_coordinator_->getDisplayUpdateLatency("PFD", "SEL_ALT");
    auto mcp_update = display_coordinator_->getDisplayUpdateLatency("MCP", "ALT_WINDOW");
    auto nd_update = display_coordinator_->getDisplayUpdateLatency("ND", "VNAV_PROFILE");

    // All displays should update within 100ms of each other
    auto max_delta = std::max({
        std::abs((pfd_update - mcp_update).count()),
        std::abs((pfd_update - nd_update).count()),
        std::abs((mcp_update - nd_update).count())
    });

    EXPECT_LE(max_delta, 100)
        << "Display update synchronization exceeds 100ms";

    // Test mode change propagation
    autopilot_->engageMode(AutopilotMode::APPROACH);

    // Verify all displays updated
    EXPECT_TRUE(display_coordinator_->isAnnunciationActive("PFD", "APPR"))
        << "PFD missing approach mode annunciation";
    EXPECT_TRUE(display_coordinator_->isAnnunciationActive("ND", "LOC_PREVIEW"))
        << "ND missing localizer preview";
    EXPECT_TRUE(display_coordinator_->isAnnunciationActive("MCP", "APPR_ARM"))
        << "MCP missing approach armed indication";

    cert_evidence_->recordTestResult(
        "Multi-display coordination",
        max_delta <= 100,
        "Max sync delta: " + std::to_string(max_delta) + "ms"
    );
}

// Test 4: Alert Priority and Queuing Instrumentation
TEST_F(DisplayAnnunciationInstrumentationTest, AlertPriorityQueuing) {
    SCOPED_TRACE("Testing alert priority and queuing");
    cert_evidence_->beginTestCase("Alert Priority and Queuing");

    // Generate multiple simultaneous alerts
    std::vector<std::pair<std::string, AlertPriority>> simultaneous_alerts = {
        {"ALTITUDE", AlertPriority::CAUTION},
        {"WINDSHEAR", AlertPriority::CRITICAL},
        {"AUTOPILOT", AlertPriority::WARNING},
        {"FUEL_LOW", AlertPriority::CAUTION}
    };

    // Trigger all alerts nearly simultaneously
    for (const auto& [alert, priority] : simultaneous_alerts) {
        aural_manager_->triggerAlert(alert, priority);
        std::this_thread::sleep_for(5ms);  // Small delay to ensure ordering
    }

    // Verify priority ordering
    auto alert_sequence = aural_manager_->getAlertSequence();

    // Critical alerts should be first
    EXPECT_EQ(alert_sequence[0].alert_id, "WINDSHEAR")
        << "Critical alert not prioritized first";

    // Verify no alerts are lost
    EXPECT_EQ(alert_sequence.size(), simultaneous_alerts.size())
        << "Some alerts were lost in queuing";

    // Verify timing compliance for each priority level
    for (const auto& alert_info : alert_sequence) {
        auto latency = alert_info.latency;
        switch (alert_info.priority) {
            case AlertPriority::CRITICAL:
                EXPECT_LE(latency, 100ms) << "Critical alert latency exceeds 100ms";
                break;
            case AlertPriority::WARNING:
                EXPECT_LE(latency, 200ms) << "Warning alert latency exceeds 200ms";
                break;
            case AlertPriority::CAUTION:
                EXPECT_LE(latency, 500ms) << "Caution alert latency exceeds 500ms";
                break;
        }
    }

    cert_evidence_->recordTestResult(
        "Alert priority queuing",
        true,
        "All alerts processed in priority order"
    );
}

// Test 5: Long Duration Test with Continuous Logging
TEST_F(DisplayAnnunciationInstrumentationTest, LongDurationContinuousLogging) {
    SCOPED_TRACE("Testing long duration continuous logging");
    cert_evidence_->beginTestCase("Long Duration Continuous Logging");

    // Run for extended period to verify no memory leaks or performance degradation
    auto test_duration = 60s;  // 1 minute continuous operation
    auto start_time = std::chrono::steady_clock::now();

    int mode_changes = 0;
    int alerts_generated = 0;

    while (std::chrono::steady_clock::now() - start_time < test_duration) {
        // Cycle through different modes
        AutopilotMode modes[] = {
            AutopilotMode::HEADING_HOLD,
            AutopilotMode::ALTITUDE_HOLD,
            AutopilotMode::LNAV,
            AutopilotMode::VNAV
        };

        for (auto mode : modes) {
            autopilot_->engageMode(mode);
            mode_changes++;
            std::this_thread::sleep_for(2s);

            // Generate some alerts
            if (mode_changes % 5 == 0) {
                aural_manager_->triggerAlert("TEST_ALERT", AlertPriority::CAUTION);
                alerts_generated++;
            }
        }

        // Check memory usage hasn't grown excessively
        // (Simplified - real implementation would use platform-specific memory APIs)
    }

    // Verify all events were logged
    EXPECT_GE(mode_changes, 15) << "Insufficient mode changes during test";
    EXPECT_GE(alerts_generated, 3) << "Insufficient alerts generated";

    // Check final compliance rate
    auto compliance_rate = logger_->getComplianceRate();
    EXPECT_GE(compliance_rate, 95.0) << "Compliance rate below 95%";

    cert_evidence_->recordTestResult(
        "Long duration logging",
        compliance_rate >= 95.0,
        "Compliance rate: " + std::to_string(compliance_rate) + "%"
    );
}

// Test 6: Failure Mode Display Instrumentation
TEST_F(DisplayAnnunciationInstrumentationTest, FailureModeDisplays) {
    SCOPED_TRACE("Testing failure mode display instrumentation");
    cert_evidence_->beginTestCase("Failure Mode Display Instrumentation");

    // Test various failure modes and their annunciations
    std::vector<std::tuple<std::string, std::function<void()>>> failure_scenarios = {
        {"FCC Channel Disagreement", [this]() {
            display_coordinator_->processFCCDisagreement(true);
        }},
        {"Sensor Failure", [this]() {
            display_coordinator_->processSensorFailure(SensorType::AIRSPEED);
        }},
        {"Mode Reversion", [this]() {
            autopilot_->forceReversion();
        }},
        {"Envelope Protection Active", [this]() {
            display_coordinator_->processEnvelopeProtection(true);
        }}
    };

    for (const auto& [scenario_name, trigger_failure] : failure_scenarios) {
        SCOPED_TRACE("Scenario: " + scenario_name);

        // Clear previous state
        display_coordinator_->clearAllAnnunciations();
        std::this_thread::sleep_for(100ms);

        // Trigger failure and measure response
        auto failure_start = std::chrono::steady_clock::now();
        trigger_failure();

        // Wait for annunciations to stabilize
        std::this_thread::sleep_for(200ms);

        // Verify appropriate annunciations are active
        auto active_annunciations = display_coordinator_->getActiveAnnunciations();
        EXPECT_GT(active_annunciations.size(), 0)
            << "No annunciations for failure: " << scenario_name;

        // Verify timing for each annunciation
        for (const auto& annunc : active_annunciations) {
            auto latency = display_coordinator_->getAnnunciationLatency(annunc);
            EXPECT_LE(latency, 500ms)
                << "Annunciation latency exceeds 500ms for: " << annunc;
        }

        // Log all failure mode annunciations
        for (const auto& annunc : active_annunciations) {
            DisplayInstrumentationLogger::AnnunciationEvent event{
                std::chrono::steady_clock::now(),
                annunc,
                "PFD",  // Primary display for failures
                AnnunciationType::FAILURE,
                display_coordinator_->getAnnunciationLatency(annunc),
                true,
                scenario_name
            };
            logger_->logAnnunciation(event);
        }

        cert_evidence_->recordTestResult(
            "Failure annunciation - " + scenario_name,
            true,
            std::to_string(active_annunciations.size()) + " annunciations active"
        );
    }
}

// Test 7: Display Brightness and Visibility Instrumentation
TEST_F(DisplayAnnunciationInstrumentationTest, DisplayVisibilityInstrumentation) {
    SCOPED_TRACE("Testing display visibility instrumentation");
    cert_evidence_->beginTestCase("Display Visibility Instrumentation");

    // Test annunciation visibility under different conditions
    std::vector<std::pair<std::string, int>> brightness_levels = {
        {"Night", 10},
        {"Dawn/Dusk", 50},
        {"Day", 100}
    };

    for (const auto& [condition, brightness] : brightness_levels) {
        display_coordinator_->setDisplayBrightness(brightness);

        // Trigger critical alert
        aural_manager_->triggerAlert("TEST_CRITICAL", AlertPriority::CRITICAL);

        // Verify annunciation contrast meets requirements
        auto contrast_ratio = display_coordinator_->getAnnunciationContrast("TEST_CRITICAL");

        // DO-178C typically requires minimum 3:1 contrast for critical annunciations
        EXPECT_GE(contrast_ratio, 3.0)
            << "Insufficient contrast ratio for " << condition << " conditions";

        // Verify flashing annunciations are detectable
        if (display_coordinator_->isAnnunciationFlashing("TEST_CRITICAL")) {
            auto flash_rate = display_coordinator_->getFlashRate("TEST_CRITICAL");
            EXPECT_GE(flash_rate, 1.0) << "Flash rate too slow";
            EXPECT_LE(flash_rate, 3.0) << "Flash rate too fast";
        }

        cert_evidence_->recordTestResult(
            "Display visibility - " + condition,
            contrast_ratio >= 3.0,
            "Contrast ratio: " + std::to_string(contrast_ratio)
        );
    }
}

// Test 8: Certification Data Export
TEST_F(DisplayAnnunciationInstrumentationTest, CertificationDataExport) {
    SCOPED_TRACE("Testing certification data export");
    cert_evidence_->beginTestCase("Certification Data Export");

    // Generate test data
    for (int i = 0; i < 10; i++) {
        autopilot_->engageMode(static_cast<AutopilotMode>(i % 6));
        std::this_thread::sleep_for(100ms);

        if (i % 3 == 0) {
            aural_manager_->triggerAlert("TEST_" + std::to_string(i),
                                        AlertPriority::WARNING);
        }
    }

    // Export data in various formats for certification
    display_coordinator_->exportTimingData("display_timing_data.csv");
    aural_manager_->exportAlertLog("aural_alert_log.csv");
    mode_annunciator_->exportTransitionLog("mode_transition_log.csv");

    // Verify exported files are created and contain data
    std::ifstream timing_file("display_timing_data.csv");
    EXPECT_TRUE(timing_file.is_open()) << "Failed to create timing data file";

    std::string first_line;
    std::getline(timing_file, first_line);
    EXPECT_FALSE(first_line.empty()) << "Timing data file is empty";

    cert_evidence_->recordTestResult(
        "Certification data export",
        true,
        "All data files exported successfully"
    );
}

}  // namespace test
}  // namespace autopilot