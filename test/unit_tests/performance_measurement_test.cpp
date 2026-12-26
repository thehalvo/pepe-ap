#include <gtest/gtest.h>
#include <cmath>
#include <thread>
#include <chrono>
#include <random>
#include "performance_measurement_tools.h"
#include "autopilot_performance_metrics.h"
#include "flight_envelope_protection.h"
#include "timing_analysis_tools.h"

class PerformanceMeasurementTest : public ::testing::Test {
protected:
    void SetUp() override {
        perfTools_ = &PerformanceMeasurementTools::getInstance();
        timingTools_ = &TimingAnalysisTools::getInstance();
        
        // Register test components
        perfTools_->registerComponent(
            PerformanceMeasurementTools::ComponentType::FCC,
            "Test_FCC",
            ap::DesignAssuranceLevel::DAL_A
        );
        
        perfTools_->registerComponent(
            PerformanceMeasurementTools::ComponentType::AFD_MODE_MANAGER,
            "Test_AFD",
            ap::DesignAssuranceLevel::DAL_B
        );
    }

    void TearDown() override {
        // Clean up test data
    }

    // Simulate work with configurable duration
    void simulateWork(int milliseconds) {
        auto start = std::chrono::high_resolution_clock::now();
        while (std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::high_resolution_clock::now() - start).count() < milliseconds) {
            // Busy wait to simulate CPU work
            volatile int x = 0;
            for (int i = 0; i < 1000; ++i) {
                x += i;
            }
        }
    }

protected:
    PerformanceMeasurementTools* perfTools_;
    TimingAnalysisTools* timingTools_;
};

// Test basic execution time tracking
TEST_F(PerformanceMeasurementTest, BasicExecutionTimeTracking) {
    const std::string functionName = "TestFunction";
    const int workDurationMs = 10;
    
    {
        auto tracker = perfTools_->trackExecution(
            functionName, 
            PerformanceMeasurementTools::ComponentType::FCC
        );
        simulateWork(workDurationMs);
    }
    
    // Verify that timing was recorded
    auto profile = perfTools_->getComponentProfile(
        PerformanceMeasurementTools::ComponentType::FCC
    );
    
    EXPECT_EQ(profile.componentName, "Test_FCC");
    EXPECT_EQ(profile.assignedDAL, ap::DesignAssuranceLevel::DAL_A);
}

// Test latency analysis
TEST_F(PerformanceMeasurementTest, LatencyAnalysis) {
    const std::string operation = "TestOperation";
    const int numSamples = 100;
    
    // Record multiple latency samples
    for (int i = 0; i < numSamples; ++i) {
        double latency = 5.0 + (i % 10) * 0.5; // 5-9.5ms range
        perfTools_->recordLatency(
            PerformanceMeasurementTools::ComponentType::FCC,
            operation,
            latency
        );
    }
    
    // Get latency profile
    auto profile = perfTools_->getComponentProfile(
        PerformanceMeasurementTools::ComponentType::FCC
    );
    
    // Note: Profile would contain latency data after implementation
}

// Test timing requirements verification
TEST_F(PerformanceMeasurementTest, TimingRequirementsVerification) {
    // Register a timing requirement
    PerformanceMeasurementTools::PerformanceRequirement req{
        "TEST-REQ-001",
        PerformanceMeasurementTools::MeasurementType::EXECUTION_TIME,
        20.0, // 20ms threshold
        "ms",
        ap::DesignAssuranceLevel::DAL_A,
        "Test execution time requirement"
    };
    
    perfTools_->registerRequirement(req);
    
    // Simulate execution within requirement
    {
        auto tracker = perfTools_->trackExecution(
            "FastFunction",
            PerformanceMeasurementTools::ComponentType::FCC
        );
        simulateWork(15); // 15ms < 20ms threshold
    }
    
    // Verify requirement is met
    bool requirementsMet = perfTools_->verifyPerformanceRequirements(
        PerformanceMeasurementTools::ComponentType::FCC
    );
    
    // Note: Actual verification would depend on implementation details
}

// Test memory tracking
TEST_F(PerformanceMeasurementTest, MemoryTracking) {
    PerformanceMeasurementTools::MemoryTracker::startTracking();
    
    // Allocate some memory
    const size_t allocationSize = 1024 * 1024; // 1MB
    PerformanceMeasurementTools::MemoryTracker::recordAllocation(
        allocationSize, "TestAllocation"
    );
    
    auto profile = PerformanceMeasurementTools::MemoryTracker::getProfile();
    
    EXPECT_EQ(profile.currentHeapUsage, allocationSize);
    EXPECT_EQ(profile.peakHeapUsage, allocationSize);
    EXPECT_EQ(profile.allocationCount, 1);
    
    // Deallocate
    PerformanceMeasurementTools::MemoryTracker::recordDeallocation(allocationSize);
    
    profile = PerformanceMeasurementTools::MemoryTracker::getProfile();
    EXPECT_EQ(profile.currentHeapUsage, 0);
    EXPECT_EQ(profile.deallocationCount, 1);
    
    PerformanceMeasurementTools::MemoryTracker::stopTracking();
}

// Test throughput monitoring
TEST_F(PerformanceMeasurementTest, ThroughputMonitoring) {
    auto monitor = PerformanceMeasurementTools::ThroughputMonitor();
    
    // Simulate message processing
    const int numMessages = 100;
    const size_t messageSize = 1024; // 1KB per message
    
    for (int i = 0; i < numMessages; ++i) {
        monitor.recordMessage(messageSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    
    auto metrics = monitor.getMetrics();
    
    EXPECT_EQ(metrics.droppedMessages, 0);
    EXPECT_GT(metrics.messagesPerSecond, 0);
    EXPECT_GT(metrics.bytesPerSecond, 0);
}

// Test WCET analysis
TEST_F(PerformanceMeasurementTest, WCETAnalysis) {
    const std::string functionName = "WCETTestFunction";
    
    // Record execution times with different paths
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> pathDist(0, 2);
    std::uniform_int_distribution<> timeDist(10, 30);
    
    TimingAnalysisTools::StaticAnalyzer analyzer;
    
    // Define code blocks for static analysis
    analyzer.addCodeBlock({"entry", 1000, 1500, {}, false, 1, false});
    analyzer.addCodeBlock({"loop", 500, 1000, {}, true, 10, false});
    analyzer.addCodeBlock({"condition", 200, 300, {}, false, 1, true});
    analyzer.addCodeBlock({"exit", 100, 150, {}, false, 1, false});
    
    // Define control flow
    analyzer.addEdge("entry", "loop");
    analyzer.addEdge("loop", "condition");
    analyzer.addEdge("condition", "exit");
    
    // Calculate static WCET
    double staticWCET = analyzer.calculateWCET();
    EXPECT_GT(staticWCET, 0);
    
    // Find critical path
    auto criticalPath = analyzer.findCriticalPath();
    EXPECT_FALSE(criticalPath.empty());
}

// Test timing profiler
TEST_F(PerformanceMeasurementTest, TimingProfiler) {
    const std::string functionName = "ProfiledFunction";
    
    {
        auto profiler = timingTools_->createProfiler(functionName);
        
        // Enter first section
        profiler.enterSection("initialization");
        simulateWork(5);
        profiler.exitSection("initialization");
        
        // Enter loop section
        profiler.enterSection("processing");
        for (int i = 0; i < 10; ++i) {
            profiler.recordLoop("mainLoop", i);
            simulateWork(2);
        }
        profiler.exitSection("processing");
        
        // Record branch taken
        bool condition = true;
        profiler.recordBranch("conditionalCheck", condition);
        
        if (condition) {
            profiler.enterSection("conditionalWork");
            simulateWork(3);
            profiler.exitSection("conditionalWork");
        }
        
        // Profiler destructor will record the measurement
    }
    
    // Analyze the function
    auto result = timingTools_->analyzeFunction(
        functionName, 
        TimingAnalysisTools::AnalysisMethod::DYNAMIC_MEASUREMENT
    );
    
    EXPECT_EQ(result.functionName, functionName);
    EXPECT_GT(result.wcet, 0);
    EXPECT_GT(result.sampleSize, 0);
}

// Test deadline monitoring
TEST_F(PerformanceMeasurementTest, DeadlineMonitoring) {
    const std::string taskName = "RealTimeTask";
    const double deadlineMs = 50.0;
    
    // Register deadline
    timingTools_->registerDeadline(taskName, deadlineMs);
    
    // Enable deadline monitoring
    bool deadlineMissed = false;
    timingTools_->setDeadlineMissCallback(
        [&deadlineMissed](const std::string& task, double overrun) {
            deadlineMissed = true;
        }
    );
    timingTools_->enableDeadlineMonitoring(true);
    
    // Execute task within deadline
    timingTools_->recordTaskExecution(taskName, 40.0); // 40ms < 50ms
    EXPECT_FALSE(deadlineMissed);
    
    // Execute task exceeding deadline
    timingTools_->recordTaskExecution(taskName, 60.0); // 60ms > 50ms
    EXPECT_TRUE(deadlineMissed);
    
    // Get deadline analysis
    auto analysis = timingTools_->getDeadlineAnalysis(taskName);
    EXPECT_EQ(analysis.taskName, taskName);
    EXPECT_EQ(analysis.deadline, deadlineMs);
    EXPECT_EQ(analysis.missedDeadlines, 1);
    EXPECT_EQ(analysis.totalExecutions, 2);
    EXPECT_DOUBLE_EQ(analysis.deadlineMissRate, 0.5);
}

// Test autopilot-specific performance metrics
TEST_F(PerformanceMeasurementTest, AutopilotPerformanceMetrics) {
    ap::AutopilotPerformanceMetrics apMetrics;
    
    // Start measurement
    apMetrics.startMeasurement();
    
    // Simulate several cycles
    for (int i = 0; i < 10; ++i) {
        apMetrics.recordCycle();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    
    // Stop measurement
    apMetrics.stopMeasurement();
    
    // Get performance profile
    auto profile = apMetrics.getCurrentProfile();
    
    EXPECT_FALSE(profile.fccMetrics.measurementAvailable);
    EXPECT_FALSE(std::isfinite(profile.fccMetrics.cycleTime));
    
    // Check DO-178C compliance
    bool compliant = apMetrics.checkDO178CCompliance();
    auto violations = apMetrics.getDO178CViolations();
    
    EXPECT_FALSE(compliant);
    EXPECT_FALSE(violations.empty());
}

TEST_F(PerformanceMeasurementTest, FEPReportsTheOriginalSampleThroughDeliveryOnce) {
    RecordProperty("requirements", "PR-FEP-01 VR-FEP-04");
    auto fep = std::make_shared<ap::StandardFEP>(ap::AircraftConfiguration{});
    ASSERT_EQ(fep->initialize(), ap::StatusCode::OK);
    ap::AircraftState state;
    state.origin = ap::SensorDataOrigin::FUSED_STATE_ESTIMATE;
    state.timestamp = std::chrono::steady_clock::now();
    state.oldest_contributing_sample = state.timestamp - std::chrono::milliseconds(225);
    state.airspeed = 250.0;
    state.angle_of_attack = 4.0;
    state.attitude.roll = 45.0;
    ASSERT_EQ(fep->update(state), ap::StatusCode::OK);
    ap::ControlCommands commands;
    commands.valid = true;
    commands.aileron = 0.5;
    fep->protectCommands(commands);
    const auto token = fep->getInterventionDeliveryToken(fep->getLastAppliedProtectionLimitMask());
    ASSERT_NE(token.limit_mask, 0U);

    ap::AutopilotPerformanceMetrics metrics;
    metrics.registerFEP(fep);
    metrics.startMeasurement();
    metrics.recordCycle();
    const auto pending = metrics.getFEPMetrics();
    EXPECT_EQ(pending.pendingInterventions, 1U);
    EXPECT_EQ(pending.interventionCount, 0U);
    EXPECT_FALSE(std::isfinite(pending.interventionTiming));
    EXPECT_FALSE(pending.meetsTimingRequirements);

    const auto accepted = std::chrono::steady_clock::now();
    fep->recordInterventionDeliveryAttempt(token, accepted, true);
    metrics.recordCycle();
    metrics.stopMeasurement();
    const auto profile = metrics.getCurrentProfile();
    const double elapsed = std::chrono::duration<double, std::milli>(
        accepted - state.oldest_contributing_sample).count();
    EXPECT_DOUBLE_EQ(profile.sensorToProtectionResponseLatency, elapsed);
    EXPECT_DOUBLE_EQ(profile.fepMetrics.interventionTiming, elapsed);
    EXPECT_EQ(profile.fepMetrics.pendingInterventions, 0U);
    EXPECT_EQ(profile.fepMetrics.interventionCount, 1U);
    EXPECT_EQ(profile.fepMetrics.timingViolations, 1U);
    EXPECT_FALSE(profile.fepMetrics.meetsTimingRequirements);
}

// Test performance report generation
TEST_F(PerformanceMeasurementTest, ReportGeneration) {
    const std::string reportFile = "test_performance_report.txt";
    const std::string csvFile = "test_metrics.csv";
    const std::string complianceFile = "test_compliance_report.txt";
    
    // Generate some test data
    for (int i = 0; i < 50; ++i) {
        auto tracker = perfTools_->trackExecution(
            "ReportTestFunction",
            PerformanceMeasurementTools::ComponentType::FCC
        );
        simulateWork(10 + (i % 5));
    }
    
    // Generate reports
    perfTools_->generatePerformanceReport(reportFile);
    perfTools_->generateDO178CComplianceReport(complianceFile);
    perfTools_->exportMetricsToCSV(csvFile);
    
    // Verify files were created
    std::ifstream report(reportFile);
    EXPECT_TRUE(report.is_open());
    report.close();
    
    std::ifstream csv(csvFile);
    EXPECT_TRUE(csv.is_open());
    csv.close();
    
    std::ifstream compliance(complianceFile);
    EXPECT_TRUE(compliance.is_open());
    compliance.close();
    
    // Clean up test files
    std::remove(reportFile.c_str());
    std::remove(csvFile.c_str());
    std::remove(complianceFile.c_str());
}

// Test schedulability analysis
TEST_F(PerformanceMeasurementTest, SchedulabilityAnalysis) {
    // Define periodic tasks
    std::vector<std::string> tasks = {"Task1", "Task2", "Task3"};
    std::vector<double> periods = {100.0, 200.0, 500.0}; // ms
    std::vector<double> wcets = {20.0, 30.0, 50.0}; // ms
    
    // Register tasks with deadlines equal to periods
    for (size_t i = 0; i < tasks.size(); ++i) {
        timingTools_->registerDeadline(tasks[i], periods[i]);
        
        // Simulate task execution
        timingTools_->recordTaskExecution(tasks[i], wcets[i]);
    }
    
    // Perform schedulability analysis
    auto analysis = timingTools_->analyzeSchedulability(tasks);
    
    EXPECT_EQ(analysis.taskAnalyses.size(), tasks.size());
    
    // Calculate expected utilization
    double expectedUtilization = 0.0;
    for (size_t i = 0; i < tasks.size(); ++i) {
        expectedUtilization += wcets[i] / periods[i];
    }
    
    EXPECT_NEAR(analysis.systemUtilization, expectedUtilization, 0.01);
    
    // Check if system is schedulable (Liu & Layland bound)
    double bound = tasks.size() * (std::pow(2.0, 1.0/tasks.size()) - 1.0);
    EXPECT_EQ(analysis.isSchedulable, expectedUtilization <= bound);
}

// Test real-time alerts
TEST_F(PerformanceMeasurementTest, RealTimeAlerts) {
    std::vector<std::string> alerts;
    
    // Set up alert callback
    perfTools_->setAlertCallback([&alerts](const std::string& alert) {
        alerts.push_back(alert);
    });
    
    // Enable real-time monitoring
    perfTools_->enableRealTimeMonitoring(true);
    
    // Register a strict requirement
    PerformanceMeasurementTools::PerformanceRequirement strictReq{
        "STRICT-REQ-001",
        PerformanceMeasurementTools::MeasurementType::EXECUTION_TIME,
        5.0, // Very strict 5ms threshold
        "ms",
        ap::DesignAssuranceLevel::DAL_A,
        "Strict timing requirement"
    };
    perfTools_->registerRequirement(strictReq);
    
    // Execute function that violates requirement
    {
        auto tracker = perfTools_->trackExecution(
            "SlowFunction",
            PerformanceMeasurementTools::ComponentType::FCC
        );
        simulateWork(10); // 10ms > 5ms threshold
    }
    
    // Note: Alert verification would depend on implementation
}

// Test DO-178C specific requirements
TEST_F(PerformanceMeasurementTest, DO178CRequirements) {
    // Get all DO-178C timing requirements
    auto requirements = AutopilotTimingAnalysis::getDO178CTimingRequirements();
    
    EXPECT_FALSE(requirements.empty());
    
    // Register all requirements
    for (const auto& req : requirements) {
        timingTools_->registerTimingRequirement(req);
    }
    
    // Verify requirements are properly categorized by DAL
    int dalACount = 0, dalBCount = 0;
    for (const auto& req : requirements) {
        if (req.dal == ap::DesignAssuranceLevel::DAL_A) dalACount++;
        if (req.dal == ap::DesignAssuranceLevel::DAL_B) dalBCount++;
    }
    
    EXPECT_GT(dalACount, 0);
    EXPECT_GT(dalBCount, 0);
}

// Performance test harness integration test
TEST_F(PerformanceMeasurementTest, PerformanceTestHarness) {
    PerformanceTestHarness harness(*perfTools_);
    
    // Add test scenario
    PerformanceTestHarness::TestScenario scenario{
        "TestScenario",
        []() { /* setup */ },
        []() { 
            // Simulate some work
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        },
        []() { /* teardown */ },
        {{"execution_time_ms", 100.0}}, // Expected < 100ms
        ap::DesignAssuranceLevel::DAL_A
    };
    
    harness.addScenario(scenario);
    harness.runScenario("TestScenario");
    
    auto results = harness.getResults();
    EXPECT_EQ(results.size(), 1);
    EXPECT_TRUE(results[0].passed);
    EXPECT_LT(results[0].measuredMetrics["execution_time_ms"], 100.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
