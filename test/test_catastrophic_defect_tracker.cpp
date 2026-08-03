#include <gtest/gtest.h>
#include "catastrophic_defect_tracker.h"
#include "hazard_analysis_mapper.h"
#include "system_safety_assessment.h"
#include "issue_anomaly_tracker.h"
#include "certification_integration.h"
#include <memory>
#include <chrono>
#include <thread>

using namespace ap::safety;
using namespace ap::certification;
using namespace autopilot::safety;

class CatastrophicDefectTrackerTest : public ::testing::Test {
protected:
    void SetUp() override {
        base_tracker_ = std::make_shared<IssueAnomalyTracker>();
        auto ssa_ptr = AutopilotSafetyAssessmentFactory::createAutopilotSSA();
        ssa_ = std::shared_ptr<SystemSafetyAssessment>(std::move(ssa_ptr));
        cert_integration_ = std::make_shared<CertificationIntegration>();

        hazard_mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, base_tracker_, cert_integration_);

        tracker_ = std::make_shared<CatastrophicDefectTracker>(
            base_tracker_, hazard_mapper_, ssa_, cert_integration_);
    }

    std::string createTestDefect(const std::string& title,
                                IssueSeverity severity) {
        IssueRecord issue;
        issue.title = title;
        issue.description = "Test defect description";
        issue.severity = severity;
        issue.category = IssueCategory::SAFETY_CONCERN;
        issue.component = "TestComponent";
        issue.status = IssueStatus::OPEN;
        return base_tracker_->createIssue(issue);
    }
    
    CatastrophicDefectTracker::CatastrophicDefect::ImpactAssessment createTestImpact(
        bool flight_control = false,
        bool envelope = false,
        bool stall = false) {
        
        CatastrophicDefectTracker::CatastrophicDefect::ImpactAssessment impact;
        impact.affects_flight_control = flight_control;
        impact.affects_envelope_protection = envelope;
        impact.affects_stall_protection = stall;
        impact.affects_sensor_fusion = false;
        impact.affects_mode_management = false;
        impact.safety_impact_score = 0.0;  
        impact.worst_case_scenario = "Test scenario";
        
        return impact;
    }
    
    std::shared_ptr<IssueAnomalyTracker> base_tracker_;
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<CatastrophicDefectTracker> tracker_;
};

TEST_F(CatastrophicDefectTrackerTest, RegisterCatastrophicDefect) {
    std::string defect_id = createTestDefect("Critical FCC Error", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    
    bool result = tracker_->registerCatastrophicDefect(
        defect_id,
        {"HAZ-001", "HAZ-002"},
        impact
    );
    
    EXPECT_TRUE(result);
    
    auto defect = tracker_->getDefect(defect_id);
    ASSERT_NE(defect, nullptr);
    EXPECT_EQ(defect->defect_id, defect_id);
    EXPECT_EQ(defect->linked_hazard_ids.size(), 2);
    EXPECT_TRUE(defect->impact.affects_flight_control);
    EXPECT_GT(defect->impact.safety_impact_score, 0.0);
    EXPECT_TRUE(defect->is_blocking_certification);
    EXPECT_TRUE(defect->requires_faa_notification);
}

TEST_F(CatastrophicDefectTrackerTest, RegisterHazardousDefect) {
    std::string defect_id = createTestDefect("Hazardous Sensor Issue", 
        IssueSeverity::HAZARDOUS);
    
    auto impact = createTestImpact(false, true, false);
    
    bool result = tracker_->registerCatastrophicDefect(
        defect_id,
        {"HAZ-003"},
        impact
    );
    
    EXPECT_TRUE(result);
    
    auto defect = tracker_->getDefect(defect_id);
    ASSERT_NE(defect, nullptr);
    EXPECT_EQ(defect->severity, IssueSeverity::HAZARDOUS);
    EXPECT_FALSE(defect->is_blocking_certification);  
    EXPECT_TRUE(defect->requires_faa_notification);   
}

TEST_F(CatastrophicDefectTrackerTest, RejectNonCriticalDefect) {
    std::string defect_id = createTestDefect("Minor Issue", 
        IssueSeverity::MINOR);
    
    auto impact = createTestImpact();
    
    bool result = tracker_->registerCatastrophicDefect(
        defect_id,
        {"HAZ-001"},
        impact
    );
    
    EXPECT_FALSE(result);
}

TEST_F(CatastrophicDefectTrackerTest, UpdateDefectImpactAssessment) {
    std::string defect_id = createTestDefect("Test Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto initial_impact = createTestImpact(false, false, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, initial_impact);
    
    auto defect = tracker_->getDefect(defect_id);
    ASSERT_NE(defect, nullptr);
    bool was_blocking = defect->is_blocking_certification;
    
    auto updated_impact = createTestImpact(true, true, true);
    bool result = tracker_->updateDefectImpactAssessment(defect_id, updated_impact);
    
    EXPECT_TRUE(result);
    
    defect = tracker_->getDefect(defect_id);
    EXPECT_TRUE(defect->impact.affects_flight_control);
    EXPECT_TRUE(defect->impact.affects_envelope_protection);
    EXPECT_TRUE(defect->impact.affects_stall_protection);
    EXPECT_GT(defect->impact.safety_impact_score, 5.0);
}

TEST_F(CatastrophicDefectTrackerTest, UpdateMitigationStatus) {
    std::string defect_id = createTestDefect("Test Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    CatastrophicDefectTracker::CatastrophicDefect::MitigationStatus mitigation;
    mitigation.active_mitigations = {"Software patch deployed", "Operational procedure updated"};
    mitigation.planned_mitigations = {"Hardware redundancy upgrade"};
    mitigation.mitigation_effectiveness = 0.85;
    mitigation.target_resolution_date = std::chrono::system_clock::now() + std::chrono::hours(72);
    mitigation.has_workaround = true;
    mitigation.workaround_description = "Disable affected mode temporarily";
    
    bool result = tracker_->updateMitigationStatus(defect_id, mitigation);
    
    EXPECT_TRUE(result);
    
    auto defect = tracker_->getDefect(defect_id);
    ASSERT_NE(defect, nullptr);
    EXPECT_EQ(defect->mitigation.active_mitigations.size(), 2);
    EXPECT_EQ(defect->mitigation.mitigation_effectiveness, 0.85);
    EXPECT_TRUE(defect->mitigation.has_workaround);
}

TEST_F(CatastrophicDefectTrackerTest, UpdateVerificationStatus) {
    std::string defect_id = createTestDefect("Test Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    CatastrophicDefectTracker::CatastrophicDefect::VerificationStatus verification;
    verification.test_case_exists = true;
    verification.test_passed = true;
    verification.regression_test_added = true;
    verification.mc_dc_coverage = 100.0;
    verification.verification_evidence = {"Test report #123", "Coverage analysis #456"};
    
    bool result = tracker_->updateVerificationStatus(defect_id, verification);
    
    EXPECT_TRUE(result);
    
    auto defect = tracker_->getDefect(defect_id);
    ASSERT_NE(defect, nullptr);
    EXPECT_TRUE(defect->verification.test_passed);
    EXPECT_EQ(defect->verification.mc_dc_coverage, 100.0);
}

TEST_F(CatastrophicDefectTrackerTest, GetOpenCatastrophicDefects) {
    std::string defect1 = createTestDefect("Open Defect 1", 
        IssueSeverity::CATASTROPHIC);
    std::string defect2 = createTestDefect("Open Defect 2", 
        IssueSeverity::CATASTROPHIC);
    std::string defect3 = createTestDefect("Closed Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    
    tracker_->registerCatastrophicDefect(defect1, {"HAZ-001"}, impact);
    tracker_->registerCatastrophicDefect(defect2, {"HAZ-002"}, impact);
    tracker_->registerCatastrophicDefect(defect3, {"HAZ-003"}, impact);
    
    IssueRecord closeUpdate;
    closeUpdate.severity = IssueSeverity::CATASTROPHIC;
    closeUpdate.status = IssueStatus::CLOSED;
    base_tracker_->updateIssue(defect3, closeUpdate);

    auto open_defects = tracker_->getOpenCatastrophicDefects();
    
    EXPECT_EQ(open_defects.size(), 2);
    
    for (const auto& defect : open_defects) {
        EXPECT_NE(defect.current_status, IssueStatus::CLOSED);
    }
}

TEST_F(CatastrophicDefectTrackerTest, GetDefectsBlockingCertification) {
    std::string blocking = createTestDefect("Blocking Defect", 
        IssueSeverity::CATASTROPHIC);
    std::string non_blocking = createTestDefect("Non-blocking Defect", 
        IssueSeverity::HAZARDOUS);
    
    auto high_impact = createTestImpact(true, true, true);
    auto low_impact = createTestImpact(false, false, false);
    
    tracker_->registerCatastrophicDefect(blocking, {"HAZ-001"}, high_impact);
    tracker_->registerCatastrophicDefect(non_blocking, {"HAZ-002"}, low_impact);
    
    auto blocking_defects = tracker_->getDefectsBlockingCertification();
    
    EXPECT_GE(blocking_defects.size(), 1);
    
    bool found_blocking = false;
    for (const auto& defect : blocking_defects) {
        if (defect.defect_id == blocking) {
            found_blocking = true;
            break;
        }
    }
    EXPECT_TRUE(found_blocking);
}

TEST_F(CatastrophicDefectTrackerTest, GetOverdueDefects) {
    tracker_->setSLAThresholds(std::chrono::hours(1), std::chrono::hours(2));
    
    std::string defect_id = createTestDefect("Overdue Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    
    auto overdue = tracker_->getOverdueDefects();
}

TEST_F(CatastrophicDefectTrackerTest, CalculateMetrics) {
    std::string cat1 = createTestDefect("Cat 1", 
        IssueSeverity::CATASTROPHIC);
    std::string cat2 = createTestDefect("Cat 2", 
        IssueSeverity::CATASTROPHIC);
    std::string haz1 = createTestDefect("Haz 1", 
        IssueSeverity::HAZARDOUS);
    
    auto impact = createTestImpact(true, false, false);
    
    tracker_->registerCatastrophicDefect(cat1, {"HAZ-001"}, impact);
    tracker_->registerCatastrophicDefect(cat2, {"HAZ-002"}, impact);
    tracker_->registerCatastrophicDefect(haz1, {"HAZ-003"}, impact);
    
    IssueRecord closeCat2;
    closeCat2.severity = IssueSeverity::CATASTROPHIC;
    closeCat2.status = IssueStatus::CLOSED;
    base_tracker_->updateIssue(cat2, closeCat2);

    auto metrics = tracker_->calculateMetrics();
    
    EXPECT_EQ(metrics.total_catastrophic_defects, 2);
    EXPECT_EQ(metrics.total_hazardous_defects, 1);
    EXPECT_EQ(metrics.open_catastrophic_defects, 1);
    EXPECT_EQ(metrics.open_hazardous_defects, 1);
}

TEST_F(CatastrophicDefectTrackerTest, PerformSafetyImpactAnalysis) {
    std::string defect_id = createTestDefect("FCC Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact();
    
    CatastrophicDefectTracker::CatastrophicDefect defect;
    defect.defect_id = defect_id;
    defect.affected_dal_a_components = {"FlightControlComputer", "EnvelopeProtection"};
    
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    auto registered_defect = tracker_->getDefect(defect_id);
    registered_defect->affected_dal_a_components = {"FlightControlComputer", "EnvelopeProtection"};
    
    bool result = tracker_->performSafetyImpactAnalysis(defect_id);
    
    EXPECT_TRUE(result);
    
    auto analyzed_defect = tracker_->getDefect(defect_id);
    ASSERT_NE(analyzed_defect, nullptr);
    EXPECT_TRUE(analyzed_defect->impact.affects_flight_control);
    EXPECT_TRUE(analyzed_defect->impact.affects_envelope_protection);
}

TEST_F(CatastrophicDefectTrackerTest, CalculateDefectRiskScore) {
    std::string defect_id = createTestDefect("High Risk Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, true, true);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    CatastrophicDefectTracker::CatastrophicDefect::MitigationStatus mitigation;
    mitigation.mitigation_effectiveness = 0.3;
    tracker_->updateMitigationStatus(defect_id, mitigation);
    
    double risk_score = tracker_->calculateDefectRiskScore(defect_id);
    
    EXPECT_GT(risk_score, 0.0);
    EXPECT_LE(risk_score, 100.0);
}

TEST_F(CatastrophicDefectTrackerTest, ValidateCompliance) {
    std::string compliant = createTestDefect("Compliant Defect", 
        IssueSeverity::CATASTROPHIC);
    std::string non_compliant = createTestDefect("Non-compliant Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    
    tracker_->registerCatastrophicDefect(compliant, {"HAZ-001"}, impact);
    
    CatastrophicDefectTracker::CatastrophicDefect::MitigationStatus mitigation;
    mitigation.active_mitigations = {"Mitigation applied"};
    tracker_->updateMitigationStatus(compliant, mitigation);
    
    CatastrophicDefectTracker::CatastrophicDefect::VerificationStatus verification;
    verification.test_case_exists = true;
    tracker_->updateVerificationStatus(compliant, verification);
    
    tracker_->registerCatastrophicDefect(non_compliant, {}, impact);
    
    auto validation = tracker_->validateCompliance();
    
    EXPECT_FALSE(validation.all_catastrophic_tracked);
    EXPECT_FALSE(validation.compliance_gaps.empty());
}

TEST_F(CatastrophicDefectTrackerTest, GenerateReports) {
    std::string defect_id = createTestDefect("Report Test Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, true, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001", "HAZ-002"}, impact);
    
    bool do178c_result = tracker_->generateDO178CComplianceReport("/tmp/do178c_compliance.md");
    EXPECT_TRUE(do178c_result);
    
    bool faa_result = tracker_->generateFAANotificationReport("/tmp/faa_notification.md");
    EXPECT_TRUE(faa_result);
    
    bool exec_result = tracker_->generateExecutiveSafetyReport("/tmp/executive_safety.md");
    EXPECT_TRUE(exec_result);
}

TEST_F(CatastrophicDefectTrackerTest, ExportImportJSON) {
    std::string defect_id = createTestDefect("JSON Test Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, false, false);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    std::string json_path = "/tmp/catastrophic_defects.json";
    
    bool export_result = tracker_->exportToJSON(json_path);
    EXPECT_TRUE(export_result);
}

TEST_F(CatastrophicDefectTrackerTest, RealTimeMonitoring) {
    bool notification_received = false;
    std::string notified_defect_id;
    std::string notification_event;
    
    tracker_->setNotificationCallback(
        [&](const CatastrophicDefectTracker::CatastrophicDefect& defect, 
            const std::string& event) {
            notification_received = true;
            notified_defect_id = defect.defect_id;
            notification_event = event;
        });
    
    tracker_->enableRealTimeMonitoring(true);
    
    std::string defect_id = createTestDefect("Monitored Defect", 
        IssueSeverity::CATASTROPHIC);
    
    auto impact = createTestImpact(true, true, true);
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    EXPECT_TRUE(notification_received);
    EXPECT_EQ(notified_defect_id, defect_id);
    EXPECT_EQ(notification_event, "NEW_CATASTROPHIC_DEFECT");
    
    tracker_->enableRealTimeMonitoring(false);
}

class CatastrophicDefectAnalyzerTest : public ::testing::Test {
protected:
    void SetUp() override {
        base_tracker_ = std::make_shared<IssueAnomalyTracker>();
        auto ssa_ptr = AutopilotSafetyAssessmentFactory::createAutopilotSSA();
        ssa_ = std::shared_ptr<SystemSafetyAssessment>(std::move(ssa_ptr));
        cert_integration_ = std::make_shared<CertificationIntegration>();

        hazard_mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, base_tracker_, cert_integration_);

        tracker_ = std::make_shared<CatastrophicDefectTracker>(
            base_tracker_, hazard_mapper_, ssa_, cert_integration_);

        analyzer_ = std::make_unique<CatastrophicDefectAnalyzer>(tracker_, ssa_);
    }
    
    void createTestDefects() {
        auto impact = CatastrophicDefectTracker::CatastrophicDefect::ImpactAssessment();
        impact.affects_flight_control = true;
        
        for (int i = 0; i < 5; ++i) {
            IssueRecord testIssue;
            testIssue.title = "Test Defect " + std::to_string(i);
            testIssue.description = "Description";
            testIssue.severity = IssueSeverity::CATASTROPHIC;
            testIssue.category = IssueCategory::SAFETY_CONCERN;
            testIssue.component = "FlightControlComputer";
            testIssue.status = IssueStatus::OPEN;
            std::string defect_id = base_tracker_->createIssue(testIssue);

            tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);

            if (i % 2 == 0) {
                IssueRecord closeIt;
                closeIt.severity = IssueSeverity::CATASTROPHIC;
                closeIt.status = IssueStatus::CLOSED;
                base_tracker_->updateIssue(defect_id, closeIt);
            }
        }
    }
    
    std::shared_ptr<IssueAnomalyTracker> base_tracker_;
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<CatastrophicDefectTracker> tracker_;
    std::unique_ptr<CatastrophicDefectAnalyzer> analyzer_;
};

TEST_F(CatastrophicDefectAnalyzerTest, AnalyzeTrends) {
    createTestDefects();
    
    auto start = std::chrono::system_clock::now() - std::chrono::hours(24);
    auto end = std::chrono::system_clock::now() + std::chrono::hours(24);
    
    auto trends = analyzer_->analyzeTrends(start, end);
    
    EXPECT_GT(trends.defect_introduction_rate, 0.0);
    EXPECT_GT(trends.defect_resolution_rate, 0.0);
    EXPECT_FALSE(trends.defect_density_by_component.empty());
}

TEST_F(CatastrophicDefectAnalyzerTest, PerformRootCauseAnalysis) {
    auto impact = CatastrophicDefectTracker::CatastrophicDefect::ImpactAssessment();
    impact.affects_sensor_fusion = true;
    impact.affects_flight_control = true;

    IssueRecord rcaIssue;
    rcaIssue.title = "RCA Test Defect";
    rcaIssue.description = "Complex defect for RCA";
    rcaIssue.severity = IssueSeverity::CATASTROPHIC;
    rcaIssue.category = IssueCategory::SAFETY_CONCERN;
    rcaIssue.component = "SensorFusion";
    rcaIssue.status = IssueStatus::OPEN;
    std::string defect_id = base_tracker_->createIssue(rcaIssue);
    
    tracker_->registerCatastrophicDefect(defect_id, {"HAZ-001"}, impact);
    
    auto defect = tracker_->getDefect(defect_id);
    defect->affected_dal_a_components = {"Component1", "Component2", "Component3"};
    
    auto rca = analyzer_->performRootCauseAnalysis(defect_id);
    
    EXPECT_EQ(rca.defect_id, defect_id);
    EXPECT_FALSE(rca.root_causes.empty());
    EXPECT_FALSE(rca.contributing_factors.empty());
    EXPECT_FALSE(rca.primary_failure_mode.empty());
    EXPECT_FALSE(rca.recommended_actions.empty());
    EXPECT_GT(rca.recurrence_probability, 0.0);
}

TEST_F(CatastrophicDefectAnalyzerTest, AssessSystemSafetyRisk) {
    createTestDefects();
    
    auto assessment = analyzer_->assessSystemSafetyRisk();
    
    EXPECT_FALSE(assessment.component_risk_scores.empty());
    EXPECT_GT(assessment.overall_system_risk_score, 0.0);
    EXPECT_LE(assessment.overall_system_risk_score, 100.0);
}

TEST_F(CatastrophicDefectAnalyzerTest, GenerateParetoAnalysis) {
    createTestDefects();
    
    std::string pareto_path = "/tmp/defect_pareto_analysis.md";
    bool result = analyzer_->generateParetoAnalysis(pareto_path);
    
    EXPECT_TRUE(result);
}

TEST_F(CatastrophicDefectAnalyzerTest, GenerateDefectHeatMap) {
    createTestDefects();
    
    std::string heatmap_path = "/tmp/defect_heatmap.md";
    bool result = analyzer_->generateDefectHeatMap(heatmap_path);
    
    EXPECT_TRUE(result);
}

TEST_F(CatastrophicDefectAnalyzerTest, PredictHighRiskComponents) {
    createTestDefects();
    
    auto high_risk = analyzer_->predictHighRiskComponents();
    
    EXPECT_FALSE(high_risk.empty());
}

TEST_F(CatastrophicDefectAnalyzerTest, CalculateDefectEscapeProbability) {
    createTestDefects();
    
    double escape_prob = analyzer_->calculateDefectEscapeProbability("FlightControlComputer");
    
    EXPECT_GE(escape_prob, 0.0);
    EXPECT_LE(escape_prob, 1.0);
}

class SSADefectIntegrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        base_tracker_ = std::make_shared<IssueAnomalyTracker>();
        auto ssa_ptr = AutopilotSafetyAssessmentFactory::createAutopilotSSA();
        ssa_ = std::shared_ptr<SystemSafetyAssessment>(std::move(ssa_ptr));
        cert_integration_ = std::make_shared<CertificationIntegration>();

        hazard_mapper_ = std::make_shared<HazardAnalysisMapper>(ssa_, base_tracker_, cert_integration_);

        catastrophic_tracker_ = std::make_shared<CatastrophicDefectTracker>(
            base_tracker_, hazard_mapper_, ssa_, cert_integration_);

        monitor_ = std::make_unique<CatastrophicHazardMonitor>(hazard_mapper_);
    }

    std::shared_ptr<IssueAnomalyTracker> base_tracker_;
    std::shared_ptr<SystemSafetyAssessment> ssa_;
    std::shared_ptr<CertificationIntegration> cert_integration_;
    std::shared_ptr<HazardAnalysisMapper> hazard_mapper_;
    std::shared_ptr<CatastrophicDefectTracker> catastrophic_tracker_;
    std::unique_ptr<CatastrophicHazardMonitor> monitor_;
};

TEST_F(SSADefectIntegrationTest, EndToEndSSADefectTracking) {
    auto catastrophic_hazards = hazard_mapper_->getCatastrophicHazards();
    ASSERT_FALSE(catastrophic_hazards.empty());

    std::string hazard_id = catastrophic_hazards[0].hazard_id;

    IssueRecord e2eIssue;
    e2eIssue.title = "Critical defect related to " + hazard_id;
    e2eIssue.description = "This defect can trigger the hazard condition";
    e2eIssue.severity = IssueSeverity::CATASTROPHIC;
    e2eIssue.category = IssueCategory::SAFETY_CONCERN;
    e2eIssue.component = "FlightControlComputer";
    e2eIssue.status = IssueStatus::OPEN;
    std::string defect_id = base_tracker_->createIssue(e2eIssue);

    CatastrophicDefectTracker::CatastrophicDefect::ImpactAssessment impact;
    impact.affects_flight_control = true;
    impact.affects_envelope_protection = true;
    impact.worst_case_scenario = "Loss of control";
    
    bool register_result = catastrophic_tracker_->registerCatastrophicDefect(
        defect_id, {hazard_id}, impact);
    EXPECT_TRUE(register_result);
    
    auto defect_hazards = hazard_mapper_->getHazardsForDefect(defect_id);
    EXPECT_EQ(defect_hazards.size(), 1);
    EXPECT_EQ(defect_hazards[0], hazard_id);
    
    auto hazard_defects = hazard_mapper_->getDefectsForHazard(hazard_id);
    EXPECT_FALSE(hazard_defects.empty());
    
    hazard_mapper_->performAutomatedGapAnalysis();
    auto gap_analysis = hazard_mapper_->getLastGapAnalysis();
    
    auto tracking_status = hazard_mapper_->getHazardTrackingStatus(hazard_id);
    EXPECT_NE(tracking_status.state, HazardTrackingStatus::UNTRACKED);
    
    CatastrophicDefectTracker::CatastrophicDefect::MitigationStatus mitigation;
    mitigation.active_mitigations = {"Software fix implemented"};
    mitigation.mitigation_effectiveness = 0.9;
    catastrophic_tracker_->updateMitigationStatus(defect_id, mitigation);
    
    IssueRecord closeE2e;
    closeE2e.severity = IssueSeverity::CATASTROPHIC;
    closeE2e.status = IssueStatus::CLOSED;
    base_tracker_->updateIssue(defect_id, closeE2e);

    hazard_mapper_->syncWithDefectTracker();
    
    auto final_tracking = hazard_mapper_->getHazardTrackingStatus(hazard_id);
    EXPECT_GT(final_tracking.coverage_percentage, 0.0);
}

TEST_F(SSADefectIntegrationTest, CatastrophicHazardMonitoring) {
    bool alert_received = false;
    std::string alerted_hazard;
    
    monitor_->setAlertCallback(
        [&](const CatastrophicHazardMonitor::CatastrophicHazardAlert& alert) {
            alert_received = true;
            alerted_hazard = alert.hazard_id;
        });
    
    monitor_->startMonitoring(std::chrono::milliseconds(100));
    
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    
    auto alerts = monitor_->getActiveAlerts();
    EXPECT_FALSE(alerts.empty());
    
    monitor_->stopMonitoring();
}

TEST_F(SSADefectIntegrationTest, ComplianceValidation) {
    auto cat_defects = catastrophic_tracker_->getDefectsBlockingCertification();
    
    auto mapper_validation = hazard_mapper_->validateCriticalHazardCoverage();
    auto tracker_validation = catastrophic_tracker_->validateCompliance();
    
    EXPECT_FALSE(mapper_validation.errors.empty() || 
                tracker_validation.compliance_gaps.empty());
    
    std::string compliance_report = "/tmp/integrated_compliance.md";
    bool report_result = monitor_->generateComplianceEvidence(compliance_report);
    EXPECT_TRUE(report_result);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}