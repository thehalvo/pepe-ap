#include <gtest/gtest.h>
#include "fpga_synthesis_compliance_tracker.h"
#include "hardware_compliance_tracker.h"
#include <memory>
#include <chrono>

using namespace ap;
using namespace ap::hardware;

/**
 * @brief Test fixture for FPGA Synthesis Compliance Tracker
 *
 * Tests verify DO-254 compliance tracking for FPGA synthesis including:
 * - Tool version management and qualification
 * - Synthesis log tracking and review
 * - Optimization parameter management
 * - Timing closure verification
 * - Place and route result tracking
 *
 * Requirements verified:
 * - CR-HW-01: DO-254 Level A/B compliance
 * - CR-HW-02: Hardware requirements traceability
 * - CR-HW-03: Hardware design verification
 */
class FPGASynthesisComplianceTrackerTest : public ::testing::Test {
protected:
    void SetUp() override {
        hardware_tracker_ = std::make_shared<HardwareComplianceTracker>();
        DO254ComplianceConfig config;
        config.enforce_dal_a_compliance = true;
        config.require_hardware_software_integration_testing = true;
        hardware_tracker_->initialize(config);

        tracker_ = std::make_unique<FPGASynthesisComplianceTracker>();
        tracker_->initialize(hardware_tracker_, "TEST-PROJECT-001");
    }

    void TearDown() override {
        if (tracker_) {
            tracker_->shutdown();
        }
    }

    FPGAToolVersion createTestToolVersion(
        FPGASynthesisTool tool,
        const std::string& version,
        bool qualified = false) {

        FPGAToolVersion tool_version;
        tool_version.tool = tool;
        tool_version.version_full = version;
        tool_version.version_major = "2023";
        tool_version.version_minor = "2";
        tool_version.version_patch = "0";
        tool_version.build_number = "123456";
        tool_version.installation_path = "/opt/tools";
        tool_version.license_type = "node_locked";
        tool_version.installation_date = std::chrono::system_clock::now();
        tool_version.verification_date = std::chrono::system_clock::now();
        tool_version.is_qualified = qualified;
        tool_version.checksum = "abc123def456";

        if (tool == FPGASynthesisTool::XILINX_VIVADO) {
            tool_version.tool_name = "Xilinx Vivado Design Suite";
        } else if (tool == FPGASynthesisTool::INTEL_QUARTUS) {
            tool_version.tool_name = "Intel Quartus Prime";
        } else {
            tool_version.tool_name = "Generic Synthesis Tool";
        }

        return tool_version;
    }

    SynthesisLogEntry createTestLogEntry(
        const std::string& project_id,
        SynthesisPhase phase,
        SynthesisLogSeverity severity,
        const std::string& message) {

        SynthesisLogEntry entry;
        entry.log_id = "LOG-" + std::to_string(log_counter_++);
        entry.project_id = project_id;
        entry.phase = phase;
        entry.severity = severity;
        entry.message_code = "SYNTH-001";
        entry.message_text = message;
        entry.source_file = "test_module.vhd";
        entry.source_line = 100;
        entry.module_name = "test_module";
        entry.timestamp = std::chrono::system_clock::now();
        entry.reviewed = false;

        return entry;
    }

    SynthesisOptimizationParameters createTestOptimizationParams(
        const std::string& project_id,
        SynthesisOptimizationStrategy strategy) {

        SynthesisOptimizationParameters params;
        params.parameter_set_id = "OPT-" + std::to_string(param_counter_++);
        params.project_id = project_id;
        params.strategy = strategy;
        params.tool = FPGASynthesisTool::XILINX_VIVADO;

        // General settings
        params.flatten_hierarchy = false;
        params.resource_sharing = true;
        params.register_balancing = false;
        params.fsm_encoding_auto = false;
        params.fsm_encoding_style = "one_hot";
        params.keep_hierarchy = true;
        params.safe_implementation = true;

        // Timing settings
        params.timing_driven = true;
        params.effort_level = 3;
        params.register_duplication = false;
        params.logic_duplication = false;
        params.target_clock_mhz = 100.0;

        // Safety critical settings
        if (strategy == SynthesisOptimizationStrategy::SAFETY_CRITICAL) {
            params.disable_optimization = true;
            params.preserve_boundaries = true;
            params.no_retiming = true;
            params.traceability_mode = true;
        }

        params.created_date = std::chrono::system_clock::now();
        params.created_by = "test_engineer";
        params.approval_status = "pending";

        return params;
    }

    TimingConstraint createTestTimingConstraint(
        TimingConstraintType type,
        const std::string& name,
        double value_ns) {

        TimingConstraint constraint;
        constraint.constraint_id = "TC-" + std::to_string(constraint_counter_++);
        constraint.type = type;
        constraint.constraint_name = name;
        constraint.value_ns = value_ns;
        constraint.uncertainty_ns = 0.1;
        constraint.rationale = "Test constraint for verification";
        constraint.is_derived = false;
        constraint.created_date = std::chrono::system_clock::now();

        return constraint;
    }

    TimingClosureResult createTestTimingResult(
        const std::string& project_id,
        bool timing_met,
        double wns_ns) {

        TimingClosureResult result;
        result.result_id = "TR-" + std::to_string(timing_counter_++);
        result.project_id = project_id;
        result.build_id = "BUILD-001";
        result.analysis_date = std::chrono::system_clock::now();

        result.timing_closure_achieved = timing_met;
        result.worst_negative_slack_ns = wns_ns;
        result.total_negative_slack_ns = wns_ns < 0 ? wns_ns * 5 : 0.0;
        result.worst_hold_slack_ns = 0.5;
        result.total_hold_slack_ns = 0.0;
        result.failing_endpoints = timing_met ? 0 : 10;

        result.clock_domains.push_back("clk_100");
        result.clock_frequencies_mhz["clk_100"] = 100.0;
        result.clock_domain_timing_met["clk_100"] = timing_met;

        result.total_constraints = 50;
        result.met_constraints = timing_met ? 50 : 45;
        result.violated_constraints = timing_met ? 0 : 5;
        result.ignored_constraints = 0;

        result.reviewed = false;

        return result;
    }

    PlaceAndRouteResult createTestPnRResult(
        const std::string& project_id,
        bool successful) {

        PlaceAndRouteResult result;
        result.result_id = "PNR-" + std::to_string(pnr_counter_++);
        result.project_id = project_id;
        result.build_id = "BUILD-001";
        result.tool = FPGASynthesisTool::XILINX_VIVADO;
        result.device_family = FPGADeviceFamily::XILINX_KINTEX;
        result.device_part_number = "XC7K325T-2FFG900";
        result.completion_time = std::chrono::system_clock::now();

        // Placement results
        result.placement_successful = successful;
        result.placement_iterations = 5;
        result.placement_runtime_seconds = 120.5;
        result.placement_strategy = "Performance_Explore";
        result.placement_congestion_level = 0.3;

        // Routing results
        result.routing_successful = successful;
        result.routing_fully_routed = successful;
        result.routing_iterations = 3;
        result.routing_runtime_seconds = 180.2;
        result.routing_strategy = "Default";
        result.unrouted_nets = successful ? 0 : 5;
        result.routing_congestion_hotspots = successful ? 0 : 2;

        // Resource utilization
        result.utilization.luts_used = 50000;
        result.utilization.luts_available = 203800;
        result.utilization.lut_utilization_percent = 24.5;
        result.utilization.registers_used = 45000;
        result.utilization.registers_available = 407600;
        result.utilization.register_utilization_percent = 11.0;
        result.utilization.bram_used = 100;
        result.utilization.bram_available = 445;
        result.utilization.bram_utilization_percent = 22.5;
        result.utilization.dsp_used = 50;
        result.utilization.dsp_available = 840;
        result.utilization.dsp_utilization_percent = 6.0;
        result.utilization.within_utilization_limits = true;

        // DRC
        result.drc_passed = successful;
        result.drc_errors = successful ? 0 : 3;
        result.drc_warnings = 5;

        // Bitstream
        result.bitstream_generated = successful;
        result.bitstream_file_path = "/output/design.bit";
        result.bitstream_checksum = "sha256:abc123";
        result.bitstream_size_bytes = 10485760;

        result.build_successful = successful;
        result.reviewed = false;

        return result;
    }

    std::shared_ptr<HardwareComplianceTracker> hardware_tracker_;
    std::unique_ptr<FPGASynthesisComplianceTracker> tracker_;
    int log_counter_ = 0;
    int param_counter_ = 0;
    int constraint_counter_ = 0;
    int timing_counter_ = 0;
    int pnr_counter_ = 0;
};

// ============================================================================
// Initialization Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, InitializationSucceeds) {
    EXPECT_TRUE(tracker_->isInitialized());
}

TEST_F(FPGASynthesisComplianceTrackerTest, ShutdownSucceeds) {
    EXPECT_EQ(tracker_->shutdown(), StatusCode::SUCCESS);
    EXPECT_FALSE(tracker_->isInitialized());
}

TEST_F(FPGASynthesisComplianceTrackerTest, DoubleInitializationHandled) {
    // Second initialization should handle gracefully
    auto result = tracker_->initialize(hardware_tracker_, "TEST-PROJECT-002");
    // Implementation may return already initialized or reinitialize
    EXPECT_TRUE(result == StatusCode::SUCCESS ||
                result == StatusCode::ALREADY_INITIALIZED);
}

// ============================================================================
// Tool Version Management Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, RegisterToolVersion) {
    auto tool_version = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0");

    auto result = tracker_->registerToolVersion(tool_version);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto retrieved = tracker_->getToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->version_full, "2023.2.0");
}

TEST_F(FPGASynthesisComplianceTrackerTest, RegisterMultipleToolVersions) {
    auto vivado = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0");
    auto quartus = createTestToolVersion(
        FPGASynthesisTool::INTEL_QUARTUS, "23.1");

    EXPECT_EQ(tracker_->registerToolVersion(vivado), StatusCode::SUCCESS);
    EXPECT_EQ(tracker_->registerToolVersion(quartus), StatusCode::SUCCESS);

    auto all_versions = tracker_->getAllToolVersions();
    EXPECT_EQ(all_versions.size(), 2);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ToolQualification) {
    auto tool_version = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0", false);
    tracker_->registerToolVersion(tool_version);

    EXPECT_FALSE(tracker_->isToolQualified(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0"));

    auto result = tracker_->qualifyToolVersion(
        FPGASynthesisTool::XILINX_VIVADO,
        "2023.2.0",
        "TQ-001");
    EXPECT_EQ(result, StatusCode::SUCCESS);

    EXPECT_TRUE(tracker_->isToolQualified(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0"));
}

TEST_F(FPGASynthesisComplianceTrackerTest, UnqualifiedToolDetected) {
    auto tool_version = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0", false);
    tracker_->registerToolVersion(tool_version);

    EXPECT_FALSE(tracker_->isToolQualified(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0"));
}

// ============================================================================
// Synthesis Log Management Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddLogEntry) {
    auto entry = createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::INFO,
        "Synthesis completed successfully");

    auto result = tracker_->addLogEntry(entry);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(FPGASynthesisComplianceTrackerTest, GetLogEntriesByProject) {
    // Add multiple log entries
    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::RTL_ELABORATION,
        SynthesisLogSeverity::INFO,
        "Starting RTL elaboration"));

    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::WARNING,
        "Resource sharing limited"));

    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-002",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::INFO,
        "Different project"));

    auto entries = tracker_->getLogEntries("TEST-PROJECT-001");
    EXPECT_EQ(entries.size(), 2);
}

TEST_F(FPGASynthesisComplianceTrackerTest, FilterLogsBySeverity) {
    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::INFO,
        "Info message"));

    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::WARNING,
        "Warning message"));

    tracker_->addLogEntry(createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::CRITICAL_WARNING,
        "Critical warning"));

    auto warnings = tracker_->getLogEntries(
        "TEST-PROJECT-001",
        SynthesisLogSeverity::WARNING);
    EXPECT_EQ(warnings.size(), 1);

    auto critical = tracker_->getCriticalWarnings("TEST-PROJECT-001");
    EXPECT_EQ(critical.size(), 1);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ReviewLogEntry) {
    auto entry = createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::WARNING,
        "Timing constraint not met");
    tracker_->addLogEntry(entry);

    auto unreviewed = tracker_->getUnreviewedLogEntries("TEST-PROJECT-001");
    EXPECT_EQ(unreviewed.size(), 1);

    auto result = tracker_->reviewLogEntry(
        entry.log_id,
        "Acceptable for this design",
        "test_reviewer");
    EXPECT_EQ(result, StatusCode::SUCCESS);

    unreviewed = tracker_->getUnreviewedLogEntries("TEST-PROJECT-001");
    EXPECT_EQ(unreviewed.size(), 0);
}

// ============================================================================
// Optimization Parameter Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddOptimizationParameters) {
    auto params = createTestOptimizationParams(
        "TEST-PROJECT-001",
        SynthesisOptimizationStrategy::SAFETY_CRITICAL);

    auto result = tracker_->addOptimizationParameters(params);
    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto retrieved = tracker_->getOptimizationParameters(params.parameter_set_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->strategy, SynthesisOptimizationStrategy::SAFETY_CRITICAL);
    EXPECT_TRUE(retrieved->disable_optimization);
    EXPECT_TRUE(retrieved->traceability_mode);
}

TEST_F(FPGASynthesisComplianceTrackerTest, CreateSafetyCriticalParameters) {
    auto params = tracker_->createSafetyCriticalParameters(
        "TEST-PROJECT-001",
        FPGASynthesisTool::XILINX_VIVADO);

    // Verify safety critical settings are applied
    EXPECT_EQ(params.strategy, SynthesisOptimizationStrategy::SAFETY_CRITICAL);
    EXPECT_TRUE(params.disable_optimization);
    EXPECT_TRUE(params.preserve_boundaries);
    EXPECT_TRUE(params.no_retiming);
    EXPECT_TRUE(params.traceability_mode);
    EXPECT_TRUE(params.safe_implementation);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ApproveOptimizationParameters) {
    auto params = createTestOptimizationParams(
        "TEST-PROJECT-001",
        SynthesisOptimizationStrategy::BALANCED);
    tracker_->addOptimizationParameters(params);

    auto result = tracker_->approveOptimizationParameters(
        params.parameter_set_id,
        "chief_engineer");
    EXPECT_EQ(result, StatusCode::SUCCESS);

    auto retrieved = tracker_->getOptimizationParameters(params.parameter_set_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->approval_status, "approved");
    EXPECT_EQ(retrieved->approved_by, "chief_engineer");
}

// ============================================================================
// Timing Constraint Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddTimingConstraint) {
    auto constraint = createTestTimingConstraint(
        TimingConstraintType::CLOCK_PERIOD,
        "clk_100",
        10.0);

    auto result = tracker_->addTimingConstraint(constraint);
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(FPGASynthesisComplianceTrackerTest, LinkConstraintToRequirement) {
    auto constraint = createTestTimingConstraint(
        TimingConstraintType::CLOCK_PERIOD,
        "clk_main",
        10.0);
    tracker_->addTimingConstraint(constraint);

    auto result = tracker_->linkConstraintToRequirement(
        constraint.constraint_id,
        "HW-SIB-TIMING-001");
    EXPECT_EQ(result, StatusCode::SUCCESS);
}

TEST_F(FPGASynthesisComplianceTrackerTest, GetTimingConstraintsForProject) {
    // Add multiple constraints
    auto clock_constraint = createTestTimingConstraint(
        TimingConstraintType::CLOCK_PERIOD,
        "clk_100",
        10.0);
    clock_constraint.target_object = "clk_100";

    auto input_constraint = createTestTimingConstraint(
        TimingConstraintType::INPUT_DELAY,
        "data_in_delay",
        2.0);
    input_constraint.target_object = "data_in[*]";

    tracker_->addTimingConstraint(clock_constraint);
    tracker_->addTimingConstraint(input_constraint);

    auto constraints = tracker_->getTimingConstraints("TEST-PROJECT-001");
    EXPECT_EQ(constraints.size(), 2);
}

// ============================================================================
// Timing Closure Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddTimingClosureResultMet) {
    auto result = createTestTimingResult("TEST-PROJECT-001", true, 0.5);

    auto status = tracker_->addTimingClosureResult(result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getTimingClosureResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->timing_closure_achieved);
    EXPECT_GT(retrieved->worst_negative_slack_ns, 0.0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, AddTimingClosureResultNotMet) {
    auto result = createTestTimingResult("TEST-PROJECT-001", false, -0.5);

    auto status = tracker_->addTimingClosureResult(result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getTimingClosureResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_FALSE(retrieved->timing_closure_achieved);
    EXPECT_LT(retrieved->worst_negative_slack_ns, 0.0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, GetLatestTimingResult) {
    // Add multiple timing results
    auto result1 = createTestTimingResult("TEST-PROJECT-001", false, -1.0);
    auto result2 = createTestTimingResult("TEST-PROJECT-001", true, 0.5);

    tracker_->addTimingClosureResult(result1);
    tracker_->addTimingClosureResult(result2);

    auto latest = tracker_->getLatestTimingResult("TEST-PROJECT-001");
    ASSERT_TRUE(latest.has_value());
    // Latest should be the one added second
    EXPECT_EQ(latest->result_id, result2.result_id);
}

TEST_F(FPGASynthesisComplianceTrackerTest, VerifyTimingClosure) {
    // Add a failing timing result
    auto result = createTestTimingResult("TEST-PROJECT-001", false, -0.5);
    result.failing_paths.push_back(TimingPathResult{
        .path_id = "PATH-001",
        .source_register = "reg_a",
        .destination_register = "reg_b",
        .clock_domain = "clk_100",
        .required_time_ns = 10.0,
        .arrival_time_ns = 10.5,
        .slack_ns = -0.5,
        .logic_levels = 5,
        .timing_met = false
    });
    tracker_->addTimingClosureResult(result);

    auto violations = tracker_->verifyTimingClosure("TEST-PROJECT-001");
    EXPECT_GT(violations.size(), 0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ReviewTimingClosureResult) {
    auto result = createTestTimingResult("TEST-PROJECT-001", true, 0.5);
    tracker_->addTimingClosureResult(result);

    auto status = tracker_->reviewTimingClosureResult(
        result.result_id,
        "timing_reviewer",
        "approved");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getTimingClosureResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->reviewed);
    EXPECT_EQ(retrieved->reviewer, "timing_reviewer");
}

// ============================================================================
// Place and Route Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddPlaceAndRouteResultSuccess) {
    auto result = createTestPnRResult("TEST-PROJECT-001", true);

    auto status = tracker_->addPlaceAndRouteResult(result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getPlaceAndRouteResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->build_successful);
    EXPECT_TRUE(retrieved->placement_successful);
    EXPECT_TRUE(retrieved->routing_successful);
    EXPECT_TRUE(retrieved->bitstream_generated);
}

TEST_F(FPGASynthesisComplianceTrackerTest, AddPlaceAndRouteResultFailure) {
    auto result = createTestPnRResult("TEST-PROJECT-001", false);

    auto status = tracker_->addPlaceAndRouteResult(result);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getPlaceAndRouteResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_FALSE(retrieved->build_successful);
    EXPECT_GT(retrieved->unrouted_nets, 0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, GetLatestSuccessfulBuild) {
    // Add a failed build then a successful build
    auto failed = createTestPnRResult("TEST-PROJECT-001", false);
    auto success = createTestPnRResult("TEST-PROJECT-001", true);

    tracker_->addPlaceAndRouteResult(failed);
    tracker_->addPlaceAndRouteResult(success);

    auto latest = tracker_->getLatestSuccessfulBuild("TEST-PROJECT-001");
    ASSERT_TRUE(latest.has_value());
    EXPECT_TRUE(latest->build_successful);
    EXPECT_EQ(latest->result_id, success.result_id);
}

TEST_F(FPGASynthesisComplianceTrackerTest, VerifyResourceUtilization) {
    auto result = createTestPnRResult("TEST-PROJECT-001", true);
    // Set utilization below thresholds
    result.utilization.lut_utilization_percent = 60.0;
    result.utilization.bram_utilization_percent = 50.0;
    result.utilization.dsp_utilization_percent = 30.0;
    tracker_->addPlaceAndRouteResult(result);

    auto violations = tracker_->verifyResourceUtilization(
        result.result_id,
        80.0,  // max LUT
        80.0,  // max BRAM
        80.0); // max DSP

    EXPECT_EQ(violations.size(), 0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, DetectResourceUtilizationViolation) {
    auto result = createTestPnRResult("TEST-PROJECT-001", true);
    // Set LUT utilization above threshold
    result.utilization.lut_utilization_percent = 85.0;
    tracker_->addPlaceAndRouteResult(result);

    auto violations = tracker_->verifyResourceUtilization(
        result.result_id,
        80.0,  // max LUT threshold
        80.0,
        80.0);

    EXPECT_GT(violations.size(), 0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ReviewPlaceAndRouteResult) {
    auto result = createTestPnRResult("TEST-PROJECT-001", true);
    tracker_->addPlaceAndRouteResult(result);

    auto status = tracker_->reviewPlaceAndRouteResult(
        result.result_id,
        "build_reviewer",
        "approved");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getPlaceAndRouteResult(result.result_id);
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->reviewed);
    EXPECT_EQ(retrieved->approval_status, "approved");
}

// ============================================================================
// Run Configuration Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, AddRunConfiguration) {
    SynthesisRunConfiguration config;
    config.config_id = "CONFIG-001";
    config.project_id = "TEST-PROJECT-001";
    config.project_name = "Test FPGA Design";
    config.tool = FPGASynthesisTool::XILINX_VIVADO;
    config.device_family = FPGADeviceFamily::XILINX_KINTEX;
    config.device_part_number = "XC7K325T-2FFG900";
    config.top_module = "top_level";
    config.hdl_source_files = {"src/top.vhd", "src/module_a.vhd"};
    config.constraint_files = {"constraints/timing.xdc"};
    config.operating_system = "Linux";
    config.host_machine = "build_server_01";
    config.user_name = "build_engineer";
    config.created_date = std::chrono::system_clock::now();
    config.created_by = "build_engineer";
    config.is_approved = false;

    auto status = tracker_->addRunConfiguration(config);
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getRunConfiguration("CONFIG-001");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->project_name, "Test FPGA Design");
    EXPECT_EQ(retrieved->top_module, "top_level");
}

TEST_F(FPGASynthesisComplianceTrackerTest, ApproveRunConfiguration) {
    SynthesisRunConfiguration config;
    config.config_id = "CONFIG-002";
    config.project_id = "TEST-PROJECT-001";
    config.project_name = "Test Design";
    config.tool = FPGASynthesisTool::XILINX_VIVADO;
    config.is_approved = false;
    config.created_date = std::chrono::system_clock::now();
    tracker_->addRunConfiguration(config);

    auto status = tracker_->approveRunConfiguration(
        "CONFIG-002",
        "config_approver");
    EXPECT_EQ(status, StatusCode::SUCCESS);

    auto retrieved = tracker_->getRunConfiguration("CONFIG-002");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_TRUE(retrieved->is_approved);
    EXPECT_EQ(retrieved->approved_by, "config_approver");
}

// ============================================================================
// Compliance Assessment Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, GetComplianceSummaryIncomplete) {
    // Add some data but not complete for certification
    auto tool_version = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0", false);
    tracker_->registerToolVersion(tool_version);

    auto log_entry = createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::CRITICAL_WARNING,
        "Unreviewed critical warning");
    tracker_->addLogEntry(log_entry);

    auto summary = tracker_->getComplianceSummary("TEST-PROJECT-001");

    EXPECT_FALSE(summary.certification_ready);
    EXPECT_FALSE(summary.tool_qualified);
    EXPECT_GT(summary.critical_warnings_open, 0);
}

TEST_F(FPGASynthesisComplianceTrackerTest, GetComplianceSummaryComplete) {
    // Add all required data for certification
    auto tool_version = createTestToolVersion(
        FPGASynthesisTool::XILINX_VIVADO, "2023.2.0", true);
    tracker_->registerToolVersion(tool_version);

    // Add and review log entries
    auto log_entry = createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::WARNING,
        "Minor warning");
    tracker_->addLogEntry(log_entry);
    tracker_->reviewLogEntry(log_entry.log_id, "acceptable", "reviewer");

    // Add timing result that meets requirements
    auto timing = createTestTimingResult("TEST-PROJECT-001", true, 0.5);
    tracker_->addTimingClosureResult(timing);
    tracker_->reviewTimingClosureResult(timing.result_id, "reviewer", "approved");

    // Add successful build
    auto pnr = createTestPnRResult("TEST-PROJECT-001", true);
    tracker_->addPlaceAndRouteResult(pnr);
    tracker_->reviewPlaceAndRouteResult(pnr.result_id, "reviewer", "approved");

    auto summary = tracker_->getComplianceSummary("TEST-PROJECT-001");

    EXPECT_TRUE(summary.tool_qualified);
    EXPECT_TRUE(summary.timing_requirements_met);
    EXPECT_EQ(summary.critical_warnings_open, 0);
    EXPECT_TRUE(summary.all_logs_reviewed);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ValidateSynthesisTraceability) {
    // Add constraint without requirement link
    auto constraint = createTestTimingConstraint(
        TimingConstraintType::CLOCK_PERIOD,
        "clk_main",
        10.0);
    tracker_->addTimingConstraint(constraint);

    auto gaps = tracker_->validateSynthesisTraceability("TEST-PROJECT-001");

    // Should detect missing requirement link
    EXPECT_GT(gaps.size(), 0);
}

// ============================================================================
// Factory Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, FactoryCreateDALATracker) {
    auto dal_a_tracker = FPGASynthesisComplianceFactory::createDALATracker(
        "DAL-A-PROJECT");

    ASSERT_NE(dal_a_tracker, nullptr);
    EXPECT_TRUE(dal_a_tracker->isInitialized());
}

TEST_F(FPGASynthesisComplianceTrackerTest, FactoryCreateDALBTracker) {
    auto dal_b_tracker = FPGASynthesisComplianceFactory::createDALBTracker(
        "DAL-B-PROJECT");

    ASSERT_NE(dal_b_tracker, nullptr);
    EXPECT_TRUE(dal_b_tracker->isInitialized());
}

TEST_F(FPGASynthesisComplianceTrackerTest, FactoryCreateStandardToolVersion) {
    auto tool_version = FPGASynthesisComplianceFactory::createStandardToolVersion(
        FPGASynthesisTool::XILINX_VIVADO,
        "2023.2.0");

    EXPECT_EQ(tool_version.tool, FPGASynthesisTool::XILINX_VIVADO);
    EXPECT_EQ(tool_version.version_full, "2023.2.0");
    EXPECT_FALSE(tool_version.tool_name.empty());
}

TEST_F(FPGASynthesisComplianceTrackerTest, FactoryCreateSafetyCriticalParameters) {
    auto params = FPGASynthesisComplianceFactory::createSafetyCriticalParameters(
        FPGASynthesisTool::XILINX_VIVADO,
        "TEST-PROJECT");

    EXPECT_EQ(params.strategy, SynthesisOptimizationStrategy::SAFETY_CRITICAL);
    EXPECT_TRUE(params.disable_optimization);
    EXPECT_TRUE(params.preserve_boundaries);
    EXPECT_TRUE(params.no_retiming);
    EXPECT_TRUE(params.traceability_mode);
}

TEST_F(FPGASynthesisComplianceTrackerTest, FactoryCreateStandardTimingConstraints) {
    auto constraints = FPGASynthesisComplianceFactory::createStandardTimingConstraints(
        100.0,  // 100 MHz
        "TEST-PROJECT");

    // Should create at least a clock constraint
    EXPECT_GT(constraints.size(), 0);

    // Find the clock constraint
    bool found_clock = false;
    for (const auto& c : constraints) {
        if (c.type == TimingConstraintType::CLOCK_PERIOD) {
            found_clock = true;
            EXPECT_DOUBLE_EQ(c.value_ns, 10.0); // 100 MHz = 10 ns period
        }
    }
    EXPECT_TRUE(found_clock);
}

// ============================================================================
// Callback Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, TimingViolationCallbackInvoked) {
    bool callback_invoked = false;
    std::string callback_project;

    tracker_->setTimingViolationCallback(
        [&](const std::string& project_id,
            const std::vector<TimingPathResult>& paths) {
            callback_invoked = true;
            callback_project = project_id;
        });

    // Add a timing result with violations
    auto result = createTestTimingResult("TEST-PROJECT-001", false, -0.5);
    result.failing_paths.push_back(TimingPathResult{
        .path_id = "PATH-001",
        .slack_ns = -0.5,
        .timing_met = false
    });
    tracker_->addTimingClosureResult(result);

    // Callback should be invoked
    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_project, "TEST-PROJECT-001");
}

TEST_F(FPGASynthesisComplianceTrackerTest, CriticalWarningCallbackInvoked) {
    bool callback_invoked = false;
    std::string callback_message;

    tracker_->setCriticalWarningCallback(
        [&](const SynthesisLogEntry& entry) {
            callback_invoked = true;
            callback_message = entry.message_text;
        });

    // Add a critical warning
    auto entry = createTestLogEntry(
        "TEST-PROJECT-001",
        SynthesisPhase::SYNTHESIS,
        SynthesisLogSeverity::CRITICAL_WARNING,
        "Critical timing violation detected");
    tracker_->addLogEntry(entry);

    EXPECT_TRUE(callback_invoked);
    EXPECT_EQ(callback_message, "Critical timing violation detected");
}

TEST_F(FPGASynthesisComplianceTrackerTest, BuildCompletionCallbackInvoked) {
    bool callback_invoked = false;
    bool build_success = false;

    tracker_->setBuildCompletionCallback(
        [&](const std::string& project_id,
            const PlaceAndRouteResult& result) {
            callback_invoked = true;
            build_success = result.build_successful;
        });

    // Add a build result
    auto result = createTestPnRResult("TEST-PROJECT-001", true);
    tracker_->addPlaceAndRouteResult(result);

    EXPECT_TRUE(callback_invoked);
    EXPECT_TRUE(build_success);
}

// ============================================================================
// Thread Safety Tests
// ============================================================================

TEST_F(FPGASynthesisComplianceTrackerTest, ConcurrentLogAdditions) {
    const int num_threads = 4;
    const int entries_per_thread = 50;
    std::vector<std::thread> threads;

    for (int t = 0; t < num_threads; t++) {
        threads.emplace_back([this, t, entries_per_thread]() {
            for (int i = 0; i < entries_per_thread; i++) {
                auto entry = createTestLogEntry(
                    "TEST-PROJECT-001",
                    SynthesisPhase::SYNTHESIS,
                    SynthesisLogSeverity::INFO,
                    "Thread " + std::to_string(t) + " entry " + std::to_string(i));
                tracker_->addLogEntry(entry);
            }
        });
    }

    for (auto& t : threads) {
        t.join();
    }

    auto entries = tracker_->getLogEntries("TEST-PROJECT-001");
    EXPECT_EQ(entries.size(), num_threads * entries_per_thread);
}

TEST_F(FPGASynthesisComplianceTrackerTest, ConcurrentReadWrite) {
    const int num_iterations = 100;
    std::atomic<int> read_count{0};
    std::atomic<int> write_count{0};

    std::thread writer([this, &write_count, num_iterations]() {
        for (int i = 0; i < num_iterations; i++) {
            auto entry = createTestLogEntry(
                "TEST-PROJECT-001",
                SynthesisPhase::SYNTHESIS,
                SynthesisLogSeverity::INFO,
                "Entry " + std::to_string(i));
            tracker_->addLogEntry(entry);
            write_count++;
        }
    });

    std::thread reader([this, &read_count, num_iterations]() {
        for (int i = 0; i < num_iterations; i++) {
            auto entries = tracker_->getLogEntries("TEST-PROJECT-001");
            read_count++;
        }
    });

    writer.join();
    reader.join();

    EXPECT_EQ(write_count, num_iterations);
    EXPECT_EQ(read_count, num_iterations);
}
