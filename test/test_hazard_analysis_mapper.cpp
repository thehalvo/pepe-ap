#include <gtest/gtest.h>
#include "hazard_analysis_mapper.h"
#include "system_safety_assessment.h"
#include "issue_anomaly_tracker.h"
#include "certification_integration.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace autopilot::safety;
using namespace autopilot::certification;

class HazardAnalysisMapperTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>();
        defect_tracker_ = std::make_shared<IssueAnomalyTracker>();
        cert_integration_ = std::make_shared<CertificationIntegration>();
        
        factory_ = std::make_unique<AutopilotSafetyAssessmentFactory>();
        factory_->createStandardSSA(*ssa_);
        
        mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, defect_tracker_, cert_integration_);
    }
    
    std::string createCatastrophicDefect(const std::string& title, const std::string& component) {
        return defect_tracker_->createIssue(
            title,
            "Critical defect in " + component,
            IssueAnomalyTracker::Severity::CATASTROPHIC,
            IssueAnomalyTracker::Priority::CRITICAL,
            component,
            {"safety-critical", "hazard-related"}
        );
    }
    
    std::string createHazardousDefect(const std::string& title, const std::string& component) {
        return defect_tracker_->createIssue(
            title,
            "Hazardous defect in " + component,
            IssueAnomalyTracker::Severity::HAZARDOUS,
            IssueAnomalyTracker::Priority::HIGH,
            component,
            {"safety-critical"}
        );
    }
    
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<IssueAnomalyTracker> defect_tracker_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> mapper_;
    std::unique_ptr<AutopilotSafetyAssessmentFactory> factory_;
};

TEST_F(HazardAnalysisMapperTest, MapHazardToDefect) {
    std::string defect_id = createCatastrophicDefect("Control Law Error", "FCC");
    
    bool result = mapper_->mapHazardToDefect(
        "HAZ-001",  
        defect_id,
        "Defect can lead to loss of control",
        "Implement control law bounds checking"
    );
    
    EXPECT_TRUE(result);
    
    auto defects = mapper_->getDefectsForHazard("HAZ-001");
    EXPECT_EQ(defects.size(), 1);
    EXPECT_EQ(defects[0], defect_id);
    
    auto hazards = mapper_->getHazardsForDefect(defect_id);
    EXPECT_EQ(hazards.size(), 1);
    EXPECT_EQ(hazards[0], "HAZ-001");
}

TEST_F(HazardAnalysisMapperTest, MapHazardToRequirement) {
    bool result = mapper_->mapHazardToRequirement(
        "HAZ-001",
        "REQ-FCC-001",
        "Requirement implements hazard mitigation"
    );
    
    EXPECT_TRUE(result);
    
    auto status = mapper_->getHazardTrackingStatus("HAZ-001");
    EXPECT_FALSE(status.mitigation_requirement_ids.empty());
    EXPECT_EQ(status.mitigation_requirement_ids[0], "REQ-FCC-001");
}

TEST_F(HazardAnalysisMapperTest, GetUnmitigatedHazards) {
    auto unmitigated = mapper_->getUnmitigatedHazards();
    
    EXPECT_GT(unmitigated.size(), 0);
    
    for (const auto& hazard : unmitigated) {
        EXPECT_TRUE(hazard.state == HazardTrackingStatus::UNTRACKED ||
                   hazard.state == HazardTrackingStatus::TRACKED);
    }
}

TEST_F(HazardAnalysisMapperTest, GetCatastrophicHazards) {
    auto catastrophic = mapper_->getCatastrophicHazards();
    
    EXPECT_GT(catastrophic.size(), 0);
    
    const auto& ssa_hazards = ssa_->getFunctionalHazards();
    int expected_count = 0;
    for (const auto& hazard : ssa_hazards) {
        if (hazard.severity == SystemSafetyAssessment::SeverityCategory::CATASTROPHIC) {
            expected_count++;
        }
    }
    
    EXPECT_EQ(catastrophic.size(), expected_count);
}

TEST_F(HazardAnalysisMapperTest, PerformGapAnalysis) {
    bool result = mapper_->performAutomatedGapAnalysis();
    EXPECT_TRUE(result);
    
    auto gap_analysis = mapper_->getLastGapAnalysis();
    
    EXPECT_GT(gap_analysis.unmapped_hazards.size(), 0);
    
    EXPECT_GE(gap_analysis.overall_coverage_percentage, 0.0);
    EXPECT_LE(gap_analysis.overall_coverage_percentage, 100.0);
}

TEST_F(HazardAnalysisMapperTest, HazardTrackingStateTransitions) {
    std::string defect_id = createCatastrophicDefect("Critical Error", "FCC");
    
    auto initial_status = mapper_->getHazardTrackingStatus("HAZ-001");
    EXPECT_EQ(initial_status.state, HazardTrackingStatus::UNTRACKED);
    
    mapper_->mapHazardToDefect("HAZ-001", defect_id, "Test", "Test mitigation");
    
    auto tracked_status = mapper_->getHazardTrackingStatus("HAZ-001");
    EXPECT_EQ(tracked_status.state, HazardTrackingStatus::TRACKED);
    
    mapper_->mapHazardToRequirement("HAZ-001", "REQ-001", "Coverage");
    
    defect_tracker_->updateIssue(defect_id, "", "", 
        IssueAnomalyTracker::Severity::CATASTROPHIC,
        IssueAnomalyTracker::Priority::CRITICAL,
        IssueAnomalyTracker::Status::CLOSED);
    
    mapper_->syncWithDefectTracker();
    
    auto final_status = mapper_->getHazardTrackingStatus("HAZ-001");
    EXPECT_TRUE(final_status.state == HazardTrackingStatus::MITIGATED ||
               final_status.state == HazardTrackingStatus::VERIFIED);
}

TEST_F(HazardAnalysisMapperTest, ValidateMappingCompleteness) {
    auto validation = mapper_->validateMappingCompleteness();
    
    EXPECT_FALSE(validation.is_valid);
    
    EXPECT_FALSE(validation.errors.empty());
}

TEST_F(HazardAnalysisMapperTest, ValidateCriticalHazardCoverage) {
    auto validation = mapper_->validateCriticalHazardCoverage();
    
    EXPECT_FALSE(validation.is_valid);
    
    EXPECT_FALSE(validation.errors.empty());
}

TEST_F(HazardAnalysisMapperTest, CalculateHazardRiskScores) {
    auto risk_scores = mapper_->calculateHazardRiskScores();
    
    EXPECT_FALSE(risk_scores.empty());
    
    const auto& hazards = ssa_->getFunctionalHazards();
    EXPECT_EQ(risk_scores.size(), hazards.size());
    
    for (const auto& [hazard_id, score] : risk_scores) {
        EXPECT_GE(score, 0.0);
        EXPECT_LE(score, 25.0);  
    }
}

TEST_F(HazardAnalysisMapperTest, PrioritizeDefectsByHazardSeverity) {
    std::string defect_id = createHazardousDefect("Minor Issue", "Sensor");
    
    mapper_->mapHazardToDefect("HAZ-001", defect_id, "Test", "Test");
    
    bool result = mapper_->prioritizeDefectsByHazardSeverity();
    EXPECT_TRUE(result);
    
    auto defect = defect_tracker_->getIssue(defect_id);
    ASSERT_NE(defect, nullptr);
}

TEST_F(HazardAnalysisMapperTest, GenerateReports) {
    std::string mapping_report = "/tmp/hazard_mapping_report.md";
    std::string catastrophic_report = "/tmp/catastrophic_hazard_report.md";
    
    bool result1 = mapper_->generateHazardMappingReport(mapping_report);
    EXPECT_TRUE(result1);
    
    bool result2 = mapper_->generateCatastrophicHazardReport(catastrophic_report);
    EXPECT_TRUE(result2);
}

TEST_F(HazardAnalysisMapperTest, AutomaticHazardDetection) {
    bool callback_triggered = false;
    std::string mapped_hazard_id;
    std::string mapped_defect_id;
    
    mapper_->setAutoMappingCallback(
        [&](const std::string& hazard, const std::string& defect) {
            callback_triggered = true;
            mapped_hazard_id = hazard;
            mapped_defect_id = defect;
        });
    
    mapper_->enableAutomaticHazardDetection(true);
    
    std::string defect_id = createCatastrophicDefect("Auto-detected issue", "FCC");
    mapper_->mapHazardToDefect("HAZ-001", defect_id, "Auto", "Auto");
    
    EXPECT_TRUE(callback_triggered);
    EXPECT_EQ(mapped_hazard_id, "HAZ-001");
    EXPECT_EQ(mapped_defect_id, defect_id);
}

class CatastrophicHazardMonitorTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>();
        defect_tracker_ = std::make_shared<IssueAnomalyTracker>();
        cert_integration_ = std::make_shared<CertificationIntegration>();
        
        factory_ = std::make_unique<AutopilotSafetyAssessmentFactory>();
        factory_->createStandardSSA(*ssa_);
        
        mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, defect_tracker_, cert_integration_);
        monitor_ = std::make_unique<CatastrophicHazardMonitor>(mapper_);
    }
    
    void TearDown() override {
        monitor_->stopMonitoring();
    }
    
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<IssueAnomalyTracker> defect_tracker_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> mapper_;
    std::unique_ptr<CatastrophicHazardMonitor> monitor_;
    std::unique_ptr<AutopilotSafetyAssessmentFactory> factory_;
};

TEST_F(CatastrophicHazardMonitorTest, StartStopMonitoring) {
    monitor_->startMonitoring(std::chrono::milliseconds(100));
    
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    monitor_->stopMonitoring();
    
    auto metrics = monitor_->getMetrics();
    EXPECT_GT(metrics.total_catastrophic_hazards, 0);
}

TEST_F(CatastrophicHazardMonitorTest, AlertGeneration) {
    bool alert_received = false;
    std::string alerted_hazard_id;
    
    monitor_->setAlertCallback(
        [&](const CatastrophicHazardMonitor::CatastrophicHazardAlert& alert) {
            alert_received = true;
            alerted_hazard_id = alert.hazard_id;
        });
    
    monitor_->startMonitoring(std::chrono::milliseconds(100));
    
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    auto alerts = monitor_->getActiveAlerts();
    EXPECT_FALSE(alerts.empty());
}

TEST_F(CatastrophicHazardMonitorTest, AcknowledgeAlert) {
    monitor_->startMonitoring(std::chrono::milliseconds(100));
    
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    auto alerts = monitor_->getActiveAlerts();
    if (!alerts.empty()) {
        bool ack_result = monitor_->acknowledgeAlert(alerts[0].hazard_id);
        EXPECT_TRUE(ack_result);
        
        auto updated_alerts = monitor_->getActiveAlerts();
        for (const auto& alert : updated_alerts) {
            if (alert.hazard_id == alerts[0].hazard_id) {
                EXPECT_TRUE(alert.acknowledged);
            }
        }
    }
}

TEST_F(CatastrophicHazardMonitorTest, GetMetrics) {
    auto metrics = monitor_->getMetrics();
    
    EXPECT_GE(metrics.total_catastrophic_hazards, 0);
    EXPECT_GE(metrics.unmitigated_catastrophic_hazards, 0);
    EXPECT_LE(metrics.unmitigated_catastrophic_hazards, metrics.total_catastrophic_hazards);
    EXPECT_GE(metrics.average_mitigation_coverage, 0.0);
    EXPECT_LE(metrics.average_mitigation_coverage, 100.0);
}

TEST_F(CatastrophicHazardMonitorTest, GenerateComplianceEvidence) {
    std::string evidence_path = "/tmp/catastrophic_hazard_compliance.md";
    
    bool result = monitor_->generateComplianceEvidence(evidence_path);
    EXPECT_TRUE(result);
}

class HazardMapperIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        ssa_ = std::make_shared<SystemSafetyAssessment>();
        defect_tracker_ = std::make_shared<IssueAnomalyTracker>();
        cert_integration_ = std::make_shared<CertificationIntegration>();
        
        factory_ = std::make_unique<AutopilotSafetyAssessmentFactory>();
        factory_->createStandardSSA(*ssa_);
        
        mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, defect_tracker_, cert_integration_);
    }
    
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<IssueAnomalyTracker> defect_tracker_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> mapper_;
    std::unique_ptr<AutopilotSafetyAssessmentFactory> factory_;
};

TEST_F(HazardMapperIntegrationTest, EndToEndHazardTracking) {
    std::string defect_id = defect_tracker_->createIssue(
        "Loss of sensor data",
        "Sensor fusion fails under specific conditions",
        IssueAnomalyTracker::Severity::CATASTROPHIC,
        IssueAnomalyTracker::Priority::CRITICAL,
        "SensorFusion",
        {"safety-critical", "hazard-related"}
    );
    
    bool map_result = mapper_->mapHazardToDefect(
        "HAZ-003",  
        defect_id,
        "Sensor failure can cause incorrect attitude determination",
        "Implement sensor redundancy checking"
    );
    EXPECT_TRUE(map_result);
    
    bool req_result = mapper_->mapHazardToRequirement(
        "HAZ-003",
        "REQ-SENSOR-001",
        "Triple redundancy for critical sensors"
    );
    EXPECT_TRUE(req_result);
    
    mapper_->performAutomatedGapAnalysis();
    auto gap_analysis = mapper_->getLastGapAnalysis();
    
    auto hazard_defects = mapper_->getDefectsForHazard("HAZ-003");
    EXPECT_EQ(hazard_defects.size(), 1);
    
    auto defect_hazards = mapper_->getHazardsForDefect(defect_id);
    EXPECT_EQ(defect_hazards.size(), 1);
    
    auto tracking_status = mapper_->getHazardTrackingStatus("HAZ-003");
    EXPECT_NE(tracking_status.state, HazardTrackingStatus::UNTRACKED);
    EXPECT_GT(tracking_status.coverage_percentage, 0.0);
    
    defect_tracker_->updateIssue(
        defect_id, "", "",
        IssueAnomalyTracker::Severity::CATASTROPHIC,
        IssueAnomalyTracker::Priority::CRITICAL,
        IssueAnomalyTracker::Status::CLOSED
    );
    
    mapper_->syncWithDefectTracker();
    
    auto final_status = mapper_->getHazardTrackingStatus("HAZ-003");
    EXPECT_GE(final_status.coverage_percentage, tracking_status.coverage_percentage);
}

TEST_F(HazardMapperIntegrationTest, CertificationIntegration) {
    std::string defect_id = defect_tracker_->createIssue(
        "FEP Logic Error",
        "Envelope protection fails to engage",
        IssueAnomalyTracker::Severity::CATASTROPHIC,
        IssueAnomalyTracker::Priority::CRITICAL,
        "EnvelopeProtection",
        {"safety-critical"}
    );
    
    mapper_->mapHazardToDefect("HAZ-002", defect_id, 
        "FEP failure", "Fix FEP logic");
    
    auto traceability = cert_integration_->getTraceability("HAZARD-HAZ-002");
    EXPECT_FALSE(traceability.empty());
    
    bool found_defect_trace = false;
    for (const auto& trace : traceability) {
        if (trace.target_id == "DEFECT-" + defect_id &&
            trace.type == CertificationIntegration::TraceabilityType::HazardToDefect) {
            found_defect_trace = true;
            break;
        }
    }
    EXPECT_TRUE(found_defect_trace);
}

TEST_F(HazardMapperIntegrationTest, ComplianceValidation) {
    auto catastrophic_hazards = mapper_->getCatastrophicHazards();
    
    for (size_t i = 0; i < std::min(size_t(3), catastrophic_hazards.size()); ++i) {
        std::string defect_id = defect_tracker_->createIssue(
            "Test Defect " + std::to_string(i),
            "Test description",
            IssueAnomalyTracker::Severity::CATASTROPHIC,
            IssueAnomalyTracker::Priority::CRITICAL,
            "TestComponent",
            {"safety-critical"}
        );
        
        mapper_->mapHazardToDefect(
            catastrophic_hazards[i].hazard_id,
            defect_id,
            "Test mapping",
            "Test mitigation"
        );
        
        mapper_->mapHazardToRequirement(
            catastrophic_hazards[i].hazard_id,
            "REQ-TEST-" + std::to_string(i),
            "Test requirement"
        );
    }
    
    auto validation = mapper_->validateCriticalHazardCoverage();
    
    EXPECT_FALSE(validation.errors.empty() && validation.warnings.empty());
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}