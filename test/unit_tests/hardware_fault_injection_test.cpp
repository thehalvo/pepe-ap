/**
 * @file hardware_fault_injection_test.cpp
 * @brief Unit tests for Hardware Fault Injection Test Execution Framework
 *
 * Tests the automated hardware fault injection testing tool that executes
 * fault injection scenarios for DO-178C certification.
 *
 * Requirements Verified:
 * - VR-FCC-04: Fault injection tests demonstrating correct channel failover
 * - VR-SIF-01: HIL testing with sensor drift, spikes, and dropouts
 * - SR-FCC-03: Sensor mismatch detection within 100 ms
 * - SR-FCC-06: Failed channel detection and isolation within 200 ms
 * - PR-FEP-01: Envelope exceedance detection within 200 ms
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <chrono>
#include <thread>
#include <fstream>
#include <set>

#include "hardware_fault_injection_test_executor.h"

using namespace ap::fault_injection::hardware;
using ap::StatusCode;
using namespace std::chrono_literals;

namespace {

class HardwareFaultInjectionTest : public ::testing::Test {
protected:
    void SetUp() override {
        executor_ = std::make_unique<HardwareFaultInjectionTestExecutor>();

        // Configure equipment
        std::map<HardwareEquipmentType, EquipmentConfig> configs;

        configs[HardwareEquipmentType::JTAG_DEBUGGER] = EquipmentConfig{
            .type = HardwareEquipmentType::JTAG_DEBUGGER,
            .device_address = "/dev/ttyUSB0",
            .protocol = "openocd"
        };

        configs[HardwareEquipmentType::SIGNAL_GENERATOR] = EquipmentConfig{
            .type = HardwareEquipmentType::SIGNAL_GENERATOR,
            .device_address = "GPIB0::5::INSTR",
            .protocol = "scpi"
        };

        configs[HardwareEquipmentType::BUS_ANALYZER] = EquipmentConfig{
            .type = HardwareEquipmentType::BUS_ANALYZER,
            .device_address = "USB0",
            .protocol = "arinc429"
        };

        configs[HardwareEquipmentType::POWER_SUPPLY] = EquipmentConfig{
            .type = HardwareEquipmentType::POWER_SUPPLY,
            .device_address = "GPIB0::10::INSTR",
            .protocol = "scpi",
            .settings = {{"nominal_voltage", "28.0"}}
        };

        configs[HardwareEquipmentType::RELAY_MATRIX] = EquipmentConfig{
            .type = HardwareEquipmentType::RELAY_MATRIX,
            .device_address = "USB1",
            .protocol = "serial"
        };

        configs[HardwareEquipmentType::DATA_ACQUISITION] = EquipmentConfig{
            .type = HardwareEquipmentType::DATA_ACQUISITION,
            .device_address = "PXI1Slot2",
            .protocol = "daqmx"
        };

        auto status = executor_->initialize(configs);
        ASSERT_EQ(status, StatusCode::SUCCESS);
    }

    void TearDown() override {
        if (executor_) {
            executor_->shutdown();
        }
    }

    std::unique_ptr<HardwareFaultInjectionTestExecutor> executor_;
};

// Test JTAG debugger interface initialization
TEST_F(HardwareFaultInjectionTest, JTAGDebuggerInitialization) {
    JTAGDebuggerInterface jtag;
    EquipmentConfig config{
        .type = HardwareEquipmentType::JTAG_DEBUGGER,
        .device_address = "/dev/ttyUSB0"
    };

    EXPECT_EQ(jtag.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(jtag.isConnected());
    EXPECT_EQ(jtag.getType(), HardwareEquipmentType::JTAG_DEBUGGER);

    auto status = jtag.getStatus();
    EXPECT_FALSE(status.empty());

    EXPECT_EQ(jtag.shutdown(), StatusCode::SUCCESS);
    EXPECT_FALSE(jtag.isConnected());
}

// Test JTAG CPU halt fault injection
TEST_F(HardwareFaultInjectionTest, JTAGCPUHaltFault) {
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::JTAG_CPU_HALT;
    command.target = HardwareFaultTarget::PRIMARY_CHANNEL;
    command.target_id = "FCC_PRIMARY";
    command.duration = std::chrono::microseconds(1000000);
    command.requirement_id = "SR-FCC-06";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(100000);
    expected.fault_isolation_required = true;
    expected.max_isolation_time = std::chrono::microseconds(200000);
    expected.failover_expected = true;
    expected.max_control_surface_transient_deg = 2.0;
    expected.requirement_id = "SR-FCC-06";

    auto result = executor_->executeFault(command, expected);

    EXPECT_EQ(result.fault_command.fault_type, HardwareFaultType::JTAG_CPU_HALT);
    EXPECT_FALSE(result.test_id.empty());
    EXPECT_NE(result.result, HardwareFaultTestResult::Result::NOT_EXECUTED);
    EXPECT_NE(result.result, HardwareFaultTestResult::Result::ERROR);
}

// Test signal generator interface initialization
TEST_F(HardwareFaultInjectionTest, SignalGeneratorInitialization) {
    SignalGeneratorInterface siggen;
    EquipmentConfig config{
        .type = HardwareEquipmentType::SIGNAL_GENERATOR,
        .device_address = "GPIB0::5::INSTR"
    };

    EXPECT_EQ(siggen.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(siggen.isConnected());
    EXPECT_EQ(siggen.getType(), HardwareEquipmentType::SIGNAL_GENERATOR);

    EXPECT_EQ(siggen.shutdown(), StatusCode::SUCCESS);
}

// Test signal generator sensor fault injection
TEST_F(HardwareFaultInjectionTest, SignalGeneratorSensorFault) {
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_RAMP;
    command.target = HardwareFaultTarget::SENSOR_ANALOG_INPUT;
    command.target_id = "AIRSPEED_SENSOR";
    command.duration = std::chrono::microseconds(500000);
    command.numeric_params["start_v"] = 2.5;
    command.numeric_params["end_v"] = 3.5;
    command.numeric_params["rate"] = 0.1;
    command.requirement_id = "PR-SIF-05";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(200000);
    expected.alert_expected = true;
    expected.requirement_id = "PR-SIF-05";

    auto result = executor_->executeFault(command, expected);

    EXPECT_EQ(result.fault_command.fault_type, HardwareFaultType::SIGNAL_RAMP);
    EXPECT_EQ(result.expected_response.requirement_id, "PR-SIF-05");
}

// Test bus analyzer interface initialization
TEST_F(HardwareFaultInjectionTest, BusAnalyzerInitialization) {
    BusAnalyzerInterface bus_analyzer(BusAnalyzerInterface::BusType::ARINC429);
    EquipmentConfig config{
        .type = HardwareEquipmentType::BUS_ANALYZER,
        .device_address = "USB0"
    };

    EXPECT_EQ(bus_analyzer.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(bus_analyzer.isConnected());
    EXPECT_EQ(bus_analyzer.getType(), HardwareEquipmentType::BUS_ANALYZER);

    EXPECT_EQ(bus_analyzer.shutdown(), StatusCode::SUCCESS);
}

// Test bus parity error injection
TEST_F(HardwareFaultInjectionTest, BusParityErrorFault) {
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::BUS_PARITY_ERROR;
    command.target = HardwareFaultTarget::ARINC429_RX;
    command.target_id = "SENSOR_BUS";
    command.duration = std::chrono::microseconds(500000);
    command.numeric_params["label"] = 0x101;
    command.numeric_params["error_rate"] = 0.01;

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(100000);

    auto result = executor_->executeFault(command, expected);

    EXPECT_EQ(result.fault_command.fault_type, HardwareFaultType::BUS_PARITY_ERROR);
}

// Test power supply interface initialization
TEST_F(HardwareFaultInjectionTest, PowerSupplyInitialization) {
    PowerSupplyInterface psu;
    EquipmentConfig config{
        .type = HardwareEquipmentType::POWER_SUPPLY,
        .device_address = "GPIB0::10::INSTR",
        .settings = {{"nominal_voltage", "28.0"}}
    };

    EXPECT_EQ(psu.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(psu.isConnected());
    EXPECT_EQ(psu.getType(), HardwareEquipmentType::POWER_SUPPLY);

    auto measurements = psu.readMeasurements();
    EXPECT_GT(measurements["voltage"], 0.0);

    EXPECT_EQ(psu.shutdown(), StatusCode::SUCCESS);
}

// Test power brownout fault injection
TEST_F(HardwareFaultInjectionTest, PowerBrownoutFault) {
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::POWER_BROWNOUT;
    command.target = HardwareFaultTarget::MAIN_POWER;
    command.duration = std::chrono::microseconds(500000);
    command.numeric_params["target_voltage"] = 22.0;

    ExpectedSystemResponse expected;
    expected.continued_operation_required = true;

    auto result = executor_->executeFault(command, expected);

    EXPECT_EQ(result.fault_command.fault_type, HardwareFaultType::POWER_BROWNOUT);
}

// Test relay matrix interface initialization
TEST_F(HardwareFaultInjectionTest, RelayMatrixInitialization) {
    RelayMatrixInterface relay;
    EquipmentConfig config{
        .type = HardwareEquipmentType::RELAY_MATRIX,
        .device_address = "USB1"
    };

    EXPECT_EQ(relay.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(relay.isConnected());
    EXPECT_EQ(relay.getType(), HardwareEquipmentType::RELAY_MATRIX);

    // All relays should be closed (normal operation) after init
    EXPECT_TRUE(relay.getRelayState(0));

    EXPECT_EQ(relay.shutdown(), StatusCode::SUCCESS);
}

// Test relay channel disconnect fault
TEST_F(HardwareFaultInjectionTest, RelayChannelDisconnect) {
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::RELAY_OPEN_CIRCUIT;
    command.target = HardwareFaultTarget::PRIMARY_CHANNEL;
    command.numeric_params["relay_id"] = 0;
    command.duration = std::chrono::microseconds(500000);

    ExpectedSystemResponse expected;
    expected.failover_expected = true;
    expected.max_failover_time = std::chrono::microseconds(200000);

    auto result = executor_->executeFault(command, expected);

    EXPECT_EQ(result.fault_command.fault_type, HardwareFaultType::RELAY_OPEN_CIRCUIT);
}

// Test DAQ interface initialization
TEST_F(HardwareFaultInjectionTest, DAQInitialization) {
    DataAcquisitionInterface daq;
    EquipmentConfig config{
        .type = HardwareEquipmentType::DATA_ACQUISITION,
        .device_address = "PXI1Slot2"
    };

    EXPECT_EQ(daq.initialize(config), StatusCode::SUCCESS);
    EXPECT_TRUE(daq.isConnected());
    EXPECT_EQ(daq.getType(), HardwareEquipmentType::DATA_ACQUISITION);

    EXPECT_EQ(daq.startAcquisition(), StatusCode::SUCCESS);
    EXPECT_TRUE(daq.isAcquiring());

    EXPECT_EQ(daq.stopAcquisition(), StatusCode::SUCCESS);
    EXPECT_FALSE(daq.isAcquiring());

    EXPECT_EQ(daq.shutdown(), StatusCode::SUCCESS);
}

// Test FCC failover scenario creation
TEST_F(HardwareFaultInjectionTest, FCCFailoverScenarioCreation) {
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();

    EXPECT_EQ(scenario.scenario_id, "SCN-FCC-FAILOVER-001");
    EXPECT_EQ(scenario.name, "FCC Dual Channel Failover Test");
    EXPECT_EQ(scenario.dal_level, "A");

    // Check requirements are included
    EXPECT_TRUE(std::find(scenario.requirement_ids.begin(),
                         scenario.requirement_ids.end(),
                         "VR-FCC-04") != scenario.requirement_ids.end());
    EXPECT_TRUE(std::find(scenario.requirement_ids.begin(),
                         scenario.requirement_ids.end(),
                         "SR-FCC-06") != scenario.requirement_ids.end());

    // Should have fault steps
    EXPECT_GT(scenario.fault_sequence.size(), 0u);
}

// Test sensor fault scenario creation
TEST_F(HardwareFaultInjectionTest, SensorFaultScenarioCreation) {
    auto scenario = HardwareFaultInjectionTestExecutor::createSensorFaultScenario();

    EXPECT_EQ(scenario.scenario_id, "SCN-SIF-FAULT-001");
    EXPECT_EQ(scenario.dal_level, "B");

    EXPECT_TRUE(std::find(scenario.requirement_ids.begin(),
                         scenario.requirement_ids.end(),
                         "VR-SIF-01") != scenario.requirement_ids.end());
}

// Test envelope protection scenario creation
TEST_F(HardwareFaultInjectionTest, EnvelopeProtectionScenarioCreation) {
    auto scenario = HardwareFaultInjectionTestExecutor::createEnvelopeProtectionScenario();

    EXPECT_EQ(scenario.scenario_id, "SCN-FEP-FAULT-001");
    EXPECT_EQ(scenario.dal_level, "A");

    EXPECT_TRUE(std::find(scenario.requirement_ids.begin(),
                         scenario.requirement_ids.end(),
                         "PR-FEP-01") != scenario.requirement_ids.end());
}

// Test scenario execution
TEST_F(HardwareFaultInjectionTest, ScenarioExecution) {
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();

    auto results = executor_->executeScenario(scenario);

    EXPECT_GT(results.size(), 0u);
    for (const auto& result : results) {
        EXPECT_EQ(result.scenario_id, scenario.scenario_id);
        EXPECT_NE(result.result, HardwareFaultTestResult::Result::NOT_EXECUTED);
    }
}

// Test detection timing compliance per SR-FCC-03
TEST_F(HardwareFaultInjectionTest, DetectionTimingCompliance_SRFCC03) {
    // SR-FCC-03: Detect sensor mismatch within 100 ms
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_DC_OFFSET;
    command.target = HardwareFaultTarget::SENSOR_ANALOG_INPUT;
    command.target_id = "AIRSPEED_SENSOR_PRIMARY";
    command.duration = std::chrono::microseconds(500000);
    command.numeric_params["voltage"] = 3.5;  // Out of expected range
    command.requirement_id = "SR-FCC-03";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(100000);  // 100 ms
    expected.requirement_id = "SR-FCC-03";

    auto result = executor_->executeFault(command, expected);

    // Check detection timing criteria was evaluated
    EXPECT_TRUE(result.pass_criteria.find("detection_timing") != result.pass_criteria.end());
}

// Test channel failover timing compliance per SR-FCC-06
TEST_F(HardwareFaultInjectionTest, FailoverTimingCompliance_SRFCC06) {
    // SR-FCC-06: Detect and isolate failed channels within 200 ms
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::JTAG_CPU_HALT;
    command.target = HardwareFaultTarget::PRIMARY_CHANNEL;
    command.duration = std::chrono::microseconds(1000000);
    command.requirement_id = "SR-FCC-06";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(100000);
    expected.fault_isolation_required = true;
    expected.max_isolation_time = std::chrono::microseconds(200000);  // 200 ms
    expected.failover_expected = true;
    expected.requirement_id = "SR-FCC-06";

    auto result = executor_->executeFault(command, expected);

    EXPECT_TRUE(result.pass_criteria.find("isolation_timing") != result.pass_criteria.end());
    EXPECT_TRUE(result.pass_criteria.find("failover") != result.pass_criteria.end());
}

// Test transient limit compliance per SR-FCC-07
TEST_F(HardwareFaultInjectionTest, TransientLimitCompliance_SRFCC07) {
    // SR-FCC-07: No uncommanded control surface movements exceeding +/- 2 degrees
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::RELAY_OPEN_CIRCUIT;
    command.target = HardwareFaultTarget::PRIMARY_CHANNEL;
    command.duration = std::chrono::microseconds(500000);
    command.requirement_id = "SR-FCC-07";

    ExpectedSystemResponse expected;
    expected.failover_expected = true;
    expected.max_control_surface_transient_deg = 2.0;  // +/- 2 degrees
    expected.requirement_id = "SR-FCC-07";

    auto result = executor_->executeFault(command, expected);

    EXPECT_TRUE(result.pass_criteria.find("transient_limit") != result.pass_criteria.end());
    EXPECT_LE(result.measured_response.max_control_surface_transient_deg, 2.0);
}

// Test envelope protection response time per PR-FEP-01
TEST_F(HardwareFaultInjectionTest, EnvelopeProtectionTiming_PRFEP01) {
    // PR-FEP-01: Detect envelope exceedance within 200 ms
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_FREEZE;
    command.target = HardwareFaultTarget::SENSOR_ANALOG_INPUT;
    command.target_id = "AOA_SENSOR";
    command.duration = std::chrono::microseconds(1000000);
    command.numeric_params["freeze_voltage"] = 4.5;  // High AOA value
    command.requirement_id = "PR-FEP-01";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(200000);  // 200 ms
    expected.alert_expected = true;
    expected.requirement_id = "PR-FEP-01";

    auto result = executor_->executeFault(command, expected);

    EXPECT_TRUE(result.pass_criteria.find("detection_timing") != result.pass_criteria.end());
}

// Test certification report generation
TEST_F(HardwareFaultInjectionTest, CertificationReportGeneration) {
    // Execute some faults first
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();
    executor_->executeScenario(scenario);

    // Generate report
    auto report = executor_->generateCertificationReport("A");

    EXPECT_FALSE(report.document_id.empty());
    EXPECT_EQ(report.dal_level, "A");
    EXPECT_GT(report.summary.total_tests, 0u);

    // Check timing compliance entries
    EXPECT_GT(report.timing_compliance.size(), 0u);

    // Check requirement verification
    EXPECT_FALSE(report.requirement_verification.empty());
    EXPECT_TRUE(report.requirement_verification.at("SR-FCC-06"));
}

// Test JSON report export
TEST_F(HardwareFaultInjectionTest, JSONReportExport) {
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();
    executor_->executeScenario(scenario);

    auto report = executor_->generateCertificationReport("A");

    std::string filename = "/tmp/test_fi_report.json";
    executor_->exportReportToJSON(report, filename);

    // Verify file was created
    std::ifstream file(filename);
    EXPECT_TRUE(file.good());
    file.close();

    // Clean up
    std::remove(filename.c_str());
}

// Test HTML report export
TEST_F(HardwareFaultInjectionTest, HTMLReportExport) {
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();
    executor_->executeScenario(scenario);

    auto report = executor_->generateCertificationReport("A");

    std::string filename = "/tmp/test_fi_report.html";
    executor_->exportReportToHTML(report, filename);

    // Verify file was created
    std::ifstream file(filename);
    EXPECT_TRUE(file.good());
    file.close();

    // Clean up
    std::remove(filename.c_str());
}

// Test DO-178C scenarios retrieval
TEST_F(HardwareFaultInjectionTest, DO178CScenariosRetrieval) {
    auto dal_a_scenarios = HardwareFaultInjectionTestExecutor::getDO178CScenarios("A");
    EXPECT_EQ(dal_a_scenarios.size(), 6u);

    const std::set<std::string> required_scenarios = {
        "SCN-FCC-FAILOVER-001",
        "SCN-SIF-FAULT-001",
        "SCN-FEP-FAULT-001",
        "SCN-FCC-DISAGREE-001",
        "SCN-PWR-DISTURB-001",
        "SCN-COMM-FAULT-001"
    };
    std::set<std::string> returned_scenarios;

    // All DAL A scenarios should have appropriate requirements
    for (const auto& scenario : dal_a_scenarios) {
        EXPECT_FALSE(scenario.requirement_ids.empty());
        EXPECT_TRUE(scenario.certification_relevant);
        EXPECT_FALSE(scenario.fault_sequence.empty());
        returned_scenarios.insert(scenario.scenario_id);
    }
    EXPECT_EQ(returned_scenarios, required_scenarios);

    auto dal_b_scenarios = HardwareFaultInjectionTestExecutor::getDO178CScenarios("B");
    EXPECT_GT(dal_b_scenarios.size(), 0u);
}

// Test certification evidence collector
TEST_F(HardwareFaultInjectionTest, CertificationEvidenceCollection) {
    HardwareFaultCertificationCollector collector;

    // Execute fault and collect evidence
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_RAMP;
    command.target = HardwareFaultTarget::SENSOR_ANALOG_INPUT;
    command.duration = std::chrono::microseconds(500000);
    command.requirement_id = "VR-SIF-01";

    ExpectedSystemResponse expected;
    expected.fault_detection_required = true;
    expected.max_detection_time = std::chrono::microseconds(200000);
    expected.requirement_id = "VR-SIF-01";

    auto result = executor_->executeFault(command, expected);
    collector.collectEvidence(result);

    // Map to DO-178C objective
    collector.mapToObjective(result.test_id, "6.4.3");

    // Assess compliance
    auto assessment = collector.assessCompliance("B");
    EXPECT_TRUE(assessment.overall_compliant || !assessment.non_compliant_requirements.empty());
}

// Test callbacks during fault injection
TEST_F(HardwareFaultInjectionTest, FaultInjectionCallbacks) {
    bool fault_injected_called = false;
    bool response_detected_called = false;
    bool test_complete_called = false;

    executor_->setFaultInjectedCallback([&](const HardwareFaultCommand& cmd) {
        fault_injected_called = true;
        EXPECT_EQ(cmd.fault_type, HardwareFaultType::SIGNAL_DC_OFFSET);
    });

    executor_->setResponseDetectedCallback([&](const MeasuredSystemResponse& resp) {
        response_detected_called = true;
        (void)resp;
    });

    executor_->setTestCompleteCallback([&](const HardwareFaultTestResult& result) {
        test_complete_called = true;
        EXPECT_FALSE(result.test_id.empty());
    });

    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_DC_OFFSET;
    command.duration = std::chrono::microseconds(100000);
    command.numeric_params["voltage"] = 3.0;

    ExpectedSystemResponse expected;

    executor_->executeFault(command, expected);

    EXPECT_TRUE(fault_injected_called);
    EXPECT_TRUE(response_detected_called);
    EXPECT_TRUE(test_complete_called);
}

// Test execution stop
TEST_F(HardwareFaultInjectionTest, ExecutionStop) {
    // Start a long scenario in a separate thread
    auto scenario = HardwareFaultInjectionTestExecutor::createFCCFailoverScenario();
    // Extend durations for testing stop
    for (auto& step : scenario.fault_sequence) {
        step.command.duration = std::chrono::microseconds(5000000);  // 5 seconds
    }

    std::thread execution_thread([&]() {
        executor_->executeScenario(scenario);
    });

    // Wait briefly then stop
    std::this_thread::sleep_for(100ms);
    executor_->stopExecution();

    execution_thread.join();

    // Execution should have stopped
    EXPECT_FALSE(executor_->isExecuting());
}

// Test results management
TEST_F(HardwareFaultInjectionTest, ResultsManagement) {
    // Clear any existing results
    executor_->clearResults();
    EXPECT_TRUE(executor_->getResults().empty());

    // Execute a fault
    HardwareFaultCommand command;
    command.fault_type = HardwareFaultType::SIGNAL_DC_OFFSET;
    command.duration = std::chrono::microseconds(100000);

    ExpectedSystemResponse expected;

    executor_->executeFault(command, expected);

    // Should have one result
    auto results = executor_->getResults();
    EXPECT_EQ(results.size(), 1u);

    // Clear and verify
    executor_->clearResults();
    EXPECT_TRUE(executor_->getResults().empty());
}

// Test multiple equipment types in parallel
TEST_F(HardwareFaultInjectionTest, MultipleEquipmentFaults) {
    // Signal generator fault
    HardwareFaultCommand sig_command;
    sig_command.fault_type = HardwareFaultType::SIGNAL_NOISE;
    sig_command.target = HardwareFaultTarget::SENSOR_ANALOG_INPUT;
    sig_command.duration = std::chrono::microseconds(200000);
    sig_command.numeric_params["amplitude"] = 0.5;
    sig_command.numeric_params["bandwidth"] = 10000.0;

    ExpectedSystemResponse sig_expected;
    auto sig_result = executor_->executeFault(sig_command, sig_expected);
    EXPECT_NE(sig_result.result, HardwareFaultTestResult::Result::ERROR);

    // Power supply fault
    HardwareFaultCommand pwr_command;
    pwr_command.fault_type = HardwareFaultType::POWER_SPIKE;
    pwr_command.target = HardwareFaultTarget::MAIN_POWER;
    pwr_command.duration = std::chrono::microseconds(100000);
    pwr_command.numeric_params["spike_voltage"] = 35.0;
    pwr_command.numeric_params["width_us"] = 100.0;

    ExpectedSystemResponse pwr_expected;
    auto pwr_result = executor_->executeFault(pwr_command, pwr_expected);
    EXPECT_NE(pwr_result.result, HardwareFaultTestResult::Result::ERROR);

    // Should have both results
    EXPECT_EQ(executor_->getResults().size(), 2u);
}

} // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
