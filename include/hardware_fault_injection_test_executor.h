#pragma once

/**
 * @file hardware_fault_injection_test_executor.h
 * @brief Hardware Fault Injection Test Execution Framework
 *
 * Provides automated execution of hardware fault injection tests for
 * DO-178C DAL A/B certification. Interfaces with hardware test equipment
 * (JTAG debuggers, signal generators, bus analyzers, power supplies) to
 * inject faults and measure system responses.
 *
 * Requirements Addressed:
 * - VR-FCC-04: Fault injection tests demonstrating correct channel failover
 * - VR-SIF-01: HIL testing with sensor drift, spikes, and dropouts
 * - SR-FCC-03: Sensor mismatch detection within 100 ms
 * - SR-FCC-06: Failed channel detection and isolation within 200 ms
 * - PR-FEP-01: Envelope exceedance detection within 200 ms
 * - CR-PT-04: HIL and flight test compliance under fault conditions
 *
 * @author DO-178C Certification Tools
 * @version 1.0.0
 */

#include <functional>
#include <memory>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <optional>
#include <fstream>

#include "ap_types.h"
#include "hil_hardware_interfaces.h"
#include "comprehensive_fault_injection_framework.h"
#include "sensor_fault_injection_framework.h"

namespace ap {
namespace fault_injection {
namespace hardware {

/**
 * @brief Hardware fault injection equipment types
 */
enum class HardwareEquipmentType {
    JTAG_DEBUGGER,          // JTAG/SWD debug interface (OpenOCD, J-Link, etc.)
    SIGNAL_GENERATOR,       // Arbitrary waveform generator
    BUS_ANALYZER,           // ARINC 429/MIL-STD-1553 analyzer
    POWER_SUPPLY,           // Programmable power supply
    RELAY_MATRIX,           // Switch matrix for channel control
    DATA_ACQUISITION,       // DAQ system for measurements
    ENVIRONMENTAL_CHAMBER,  // Temperature/humidity chamber
    VIBRATION_TABLE,        // Vibration test equipment
    EMI_GENERATOR           // EMI/EMC test equipment
};

/**
 * @brief Hardware fault injection target types
 */
enum class HardwareFaultTarget {
    // Processor targets
    CPU_CORE,
    CPU_CACHE,
    CPU_PIPELINE,
    FLOATING_POINT_UNIT,
    INTERRUPT_CONTROLLER,

    // Memory targets
    RAM_ECC,
    RAM_ADDRESS_BUS,
    RAM_DATA_BUS,
    FLASH_MEMORY,
    NVRAM,

    // Communication targets
    ARINC429_TX,
    ARINC429_RX,
    ARINC664_PORT,
    MILSTD1553_BUS,
    CAN_BUS,
    DISCRETE_IO,

    // Power targets
    MAIN_POWER,
    BACKUP_POWER,
    VOLTAGE_REGULATOR,

    // Sensor targets
    SENSOR_ANALOG_INPUT,
    SENSOR_DIGITAL_INPUT,
    SENSOR_EXCITATION,

    // Actuator targets
    ACTUATOR_DRIVER,
    ACTUATOR_FEEDBACK,

    // Channel targets
    PRIMARY_CHANNEL,
    SECONDARY_CHANNEL,
    CROSS_CHANNEL_LINK
};

/**
 * @brief Hardware specific fault types
 */
enum class HardwareFaultType {
    // JTAG injectable faults
    JTAG_CPU_HALT,
    JTAG_BREAKPOINT,
    JTAG_MEMORY_WRITE,
    JTAG_REGISTER_MODIFY,
    JTAG_WATCHDOG_DISABLE,
    JTAG_CLOCK_MANIPULATION,

    // Signal generator faults
    SIGNAL_DC_OFFSET,
    SIGNAL_AC_INJECTION,
    SIGNAL_NOISE,
    SIGNAL_SPIKE,
    SIGNAL_RAMP,
    SIGNAL_STEP,
    SIGNAL_FREEZE,
    SIGNAL_OSCILLATION,

    // Bus faults
    BUS_PARITY_ERROR,
    BUS_TIMING_VIOLATION,
    BUS_DATA_CORRUPTION,
    BUS_PACKET_LOSS,
    BUS_LATENCY_INJECTION,
    BUS_BANDWIDTH_LIMIT,
    BUS_TOTAL_FAILURE,

    // Power faults
    POWER_BROWNOUT,
    POWER_SPIKE,
    POWER_DROPOUT,
    POWER_RIPPLE,
    POWER_SLOW_RAMP,

    // Relay/switch faults
    RELAY_OPEN_CIRCUIT,
    RELAY_SHORT_CIRCUIT,
    RELAY_INTERMITTENT,

    // Environmental faults
    TEMPERATURE_EXTREME,
    VIBRATION_INDUCED,
    EMI_CONDUCTED,
    EMI_RADIATED
};

/**
 * @brief Hardware equipment connection configuration
 */
struct EquipmentConfig {
    HardwareEquipmentType type;
    std::string device_address;         // VISA, COM, USB, etc.
    std::string protocol;               // SCPI, custom, etc.
    std::map<std::string, std::string> settings;

    // Timing parameters
    std::chrono::microseconds response_timeout{100000};
    std::chrono::microseconds command_delay{1000};

    // Safety limits
    double max_voltage{50.0};
    double max_current{10.0};
    double max_power{100.0};
};

/**
 * @brief Hardware fault injection command
 */
struct HardwareFaultCommand {
    HardwareFaultType fault_type;
    HardwareFaultTarget target;
    std::string target_id;              // Specific target identifier

    // Fault parameters
    double magnitude{1.0};              // 0.0 to 1.0 normalized
    std::chrono::microseconds onset_delay{0};
    std::chrono::microseconds duration{1000000};
    std::chrono::microseconds ramp_time{0};

    // Fault specific parameters
    std::map<std::string, double> numeric_params;
    std::map<std::string, std::string> string_params;

    // Repetition
    uint32_t repeat_count{1};
    std::chrono::microseconds repeat_interval{0};

    // Certification metadata
    std::string requirement_id;
    std::string test_case_id;
    std::string description;
};

/**
 * @brief Expected system response specification
 */
struct ExpectedSystemResponse {
    // Detection requirements
    bool fault_detection_required{true};
    std::chrono::microseconds max_detection_time{100000};   // 100 ms default

    // Isolation requirements
    bool fault_isolation_required{true};
    std::chrono::microseconds max_isolation_time{200000};   // 200 ms default

    // Recovery requirements
    bool recovery_required{true};
    std::chrono::microseconds max_recovery_time{500000};    // 500 ms default

    // Failover requirements
    bool failover_expected{false};
    std::chrono::microseconds max_failover_time{200000};

    // Alert requirements
    bool alert_expected{true};
    std::chrono::microseconds max_alert_time{500000};

    // Transient limits (per SR-FCC-07: no more than +/- 2 degrees)
    double max_control_surface_transient_deg{2.0};
    double max_attitude_transient_deg{5.0};

    // Continued operation
    bool continued_operation_required{true};

    // Safety
    std::vector<std::string> prohibited_states;
    std::vector<std::string> required_states;

    // Requirement traceability
    std::string requirement_id;
    std::vector<std::string> related_requirements;
};

/**
 * @brief Measured system response during fault injection
 */
struct MeasuredSystemResponse {
    // Detection
    bool fault_detected{false};
    std::chrono::microseconds detection_time{0};
    std::string detection_mechanism;

    // Isolation
    bool fault_isolated{false};
    std::chrono::microseconds isolation_time{0};
    std::string isolated_component;

    // Recovery
    bool recovery_successful{false};
    std::chrono::microseconds recovery_time{0};
    std::string recovery_action;

    // Failover
    bool failover_occurred{false};
    std::chrono::microseconds failover_time{0};
    std::string active_channel_after;

    // Alerts
    bool alert_generated{false};
    std::chrono::microseconds alert_time{0};
    std::vector<std::string> alert_types;

    // Transients
    double max_control_surface_transient_deg{0.0};
    double max_attitude_transient_deg{0.0};
    std::map<std::string, double> transient_by_surface;

    // Continued operation
    bool operation_continued{false};

    // Safety state
    std::vector<std::string> states_entered;
    std::vector<std::string> safety_violations;

    // Raw data
    std::map<std::string, std::vector<double>> channel_data;
    std::map<std::string, std::chrono::microseconds> event_timestamps;
};

/**
 * @brief Hardware fault injection test result
 */
struct HardwareFaultTestResult {
    // Test identification
    std::string test_id;
    std::string scenario_id;
    std::chrono::system_clock::time_point start_time;
    std::chrono::system_clock::time_point end_time;

    // Configuration
    HardwareFaultCommand fault_command;
    ExpectedSystemResponse expected_response;

    // Results
    MeasuredSystemResponse measured_response;

    // Pass/fail evaluation
    enum class Result { PASSED, FAILED, INCONCLUSIVE, ERROR, NOT_EXECUTED };
    Result result{Result::NOT_EXECUTED};
    std::map<std::string, bool> pass_criteria;
    std::vector<std::string> failure_reasons;

    // Certification evidence
    struct CertificationEvidence {
        std::string requirement_id;
        std::string dal_level;
        bool requirement_verified{false};
        std::map<std::string, std::string> evidence_artifacts;
        std::string test_engineer;
        std::string verification_method;
    } certification;
};

/**
 * @brief Hardware test scenario definition
 */
struct HardwareTestScenario {
    // Identification
    std::string scenario_id;
    std::string name;
    std::string description;
    std::string dal_level;

    // Requirements
    std::vector<std::string> requirement_ids;

    // Preconditions
    std::vector<std::string> preconditions;
    std::vector<HardwareFaultCommand> setup_commands;

    // Fault sequence
    struct FaultStep {
        HardwareFaultCommand command;
        ExpectedSystemResponse expected;
        std::chrono::microseconds delay_from_start{0};
        bool blocking{true};    // Wait for completion before next step
    };
    std::vector<FaultStep> fault_sequence;

    // Postconditions
    std::vector<std::string> postconditions;
    std::vector<HardwareFaultCommand> cleanup_commands;

    // Timeout
    std::chrono::microseconds scenario_timeout{60000000};  // 60 seconds default

    // Certification
    bool certification_relevant{true};
};

/**
 * @brief Abstract hardware equipment interface
 */
class IHardwareEquipment {
public:
    virtual ~IHardwareEquipment() = default;

    virtual StatusCode initialize(const EquipmentConfig& config) = 0;
    virtual StatusCode shutdown() = 0;
    virtual bool isConnected() const = 0;

    virtual StatusCode executeFault(const HardwareFaultCommand& command) = 0;
    virtual StatusCode clearFault() = 0;
    virtual StatusCode clearAllFaults() = 0;

    virtual std::map<std::string, double> readMeasurements() = 0;
    virtual HardwareEquipmentType getType() const = 0;
    virtual std::string getStatus() const = 0;
};

/**
 * @brief JTAG debugger interface for processor fault injection
 */
class JTAGDebuggerInterface : public IHardwareEquipment {
public:
    JTAGDebuggerInterface();
    ~JTAGDebuggerInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override;
    StatusCode clearAllFaults() override;

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::JTAG_DEBUGGER; }
    std::string getStatus() const override;

    // JTAG specific operations
    StatusCode haltCPU();
    StatusCode resumeCPU();
    StatusCode writeMemory(uint32_t address, const uint8_t* data, size_t length);
    StatusCode readMemory(uint32_t address, uint8_t* data, size_t length);
    StatusCode modifyRegister(const std::string& register_name, uint32_t value);
    StatusCode setBreakpoint(uint32_t address);
    StatusCode clearBreakpoint(uint32_t address);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Signal generator interface for analog signal fault injection
 */
class SignalGeneratorInterface : public IHardwareEquipment {
public:
    SignalGeneratorInterface();
    ~SignalGeneratorInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override;
    StatusCode clearAllFaults() override;

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::SIGNAL_GENERATOR; }
    std::string getStatus() const override;

    // Signal generator specific operations
    StatusCode setDCVoltage(uint32_t channel, double voltage);
    StatusCode setACSignal(uint32_t channel, double amplitude, double frequency_hz, double offset);
    StatusCode setNoiseSignal(uint32_t channel, double amplitude, double bandwidth_hz);
    StatusCode setPulse(uint32_t channel, double amplitude, double width_us, double period_us);
    StatusCode setRamp(uint32_t channel, double start_v, double end_v, double rate_v_per_sec);
    StatusCode enableOutput(uint32_t channel, bool enable);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Bus analyzer interface for communication fault injection
 */
class BusAnalyzerInterface : public IHardwareEquipment {
public:
    enum class BusType { ARINC429, ARINC664, MILSTD1553, CAN };

    BusAnalyzerInterface(BusType bus_type);
    ~BusAnalyzerInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override;
    StatusCode clearAllFaults() override;

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::BUS_ANALYZER; }
    std::string getStatus() const override;

    // Bus specific operations
    StatusCode injectParityError(uint32_t label, double error_rate);
    StatusCode injectTimingError(uint32_t channel, double deviation_us);
    StatusCode injectPacketLoss(double loss_rate);
    StatusCode injectLatency(std::chrono::microseconds latency);
    StatusCode injectDataCorruption(uint32_t label, uint32_t bit_mask);
    StatusCode blockChannel(uint32_t channel);
    StatusCode unblockChannel(uint32_t channel);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
    BusType bus_type_;
};

/**
 * @brief Programmable power supply interface
 */
class PowerSupplyInterface : public IHardwareEquipment {
public:
    PowerSupplyInterface();
    ~PowerSupplyInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override;
    StatusCode clearAllFaults() override;

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::POWER_SUPPLY; }
    std::string getStatus() const override;

    // Power supply specific operations
    StatusCode setVoltage(double voltage);
    StatusCode setCurrent(double current);
    StatusCode setOutputEnabled(bool enabled);
    StatusCode createBrownout(double target_voltage, std::chrono::microseconds duration);
    StatusCode createSpike(double spike_voltage, std::chrono::microseconds width);
    StatusCode createDropout(std::chrono::microseconds duration);
    StatusCode createRipple(double amplitude, double frequency_hz);

    double measureVoltage() const;
    double measureCurrent() const;
    double measurePower() const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Relay/switch matrix interface for channel control
 */
class RelayMatrixInterface : public IHardwareEquipment {
public:
    RelayMatrixInterface();
    ~RelayMatrixInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override;
    StatusCode clearAllFaults() override;

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::RELAY_MATRIX; }
    std::string getStatus() const override;

    // Relay matrix specific operations
    StatusCode openRelay(uint32_t relay_id);
    StatusCode closeRelay(uint32_t relay_id);
    StatusCode setRelayState(uint32_t relay_id, bool closed);
    StatusCode openAllRelays();
    StatusCode closeAllRelays();
    StatusCode createIntermittentConnection(uint32_t relay_id,
                                           std::chrono::microseconds on_time,
                                           std::chrono::microseconds off_time);
    bool getRelayState(uint32_t relay_id) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Data acquisition system interface for measurements
 */
class DataAcquisitionInterface : public IHardwareEquipment {
public:
    DataAcquisitionInterface();
    ~DataAcquisitionInterface() override;

    StatusCode initialize(const EquipmentConfig& config) override;
    StatusCode shutdown() override;
    bool isConnected() const override;

    StatusCode executeFault(const HardwareFaultCommand& command) override;
    StatusCode clearFault() override { return StatusCode::SUCCESS; }
    StatusCode clearAllFaults() override { return StatusCode::SUCCESS; }

    std::map<std::string, double> readMeasurements() override;
    HardwareEquipmentType getType() const override { return HardwareEquipmentType::DATA_ACQUISITION; }
    std::string getStatus() const override;

    // DAQ specific operations
    StatusCode startAcquisition();
    StatusCode stopAcquisition();
    bool isAcquiring() const;

    StatusCode configureChannel(uint32_t channel, double range, double sample_rate_hz);
    double readChannel(uint32_t channel) const;
    std::vector<double> readChannelBuffer(uint32_t channel, size_t sample_count);

    // Trigger and event detection
    StatusCode setTrigger(uint32_t channel, double threshold, bool rising_edge);
    bool waitForTrigger(std::chrono::microseconds timeout);
    std::chrono::microseconds getLastTriggerTime() const;

    // Statistics
    struct ChannelStatistics {
        double min;
        double max;
        double mean;
        double rms;
        double peak_to_peak;
    };
    ChannelStatistics getChannelStatistics(uint32_t channel) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

/**
 * @brief Main hardware fault injection test executor
 */
class HardwareFaultInjectionTestExecutor {
public:
    HardwareFaultInjectionTestExecutor();
    ~HardwareFaultInjectionTestExecutor();

    /**
     * @brief Initialize the test executor
     */
    StatusCode initialize(const std::map<HardwareEquipmentType, EquipmentConfig>& equipment_configs);
    StatusCode shutdown();

    /**
     * @brief Register hardware equipment
     */
    StatusCode registerEquipment(HardwareEquipmentType type,
                                std::shared_ptr<IHardwareEquipment> equipment);

    /**
     * @brief Execute a single fault injection
     */
    HardwareFaultTestResult executeFault(const HardwareFaultCommand& command,
                                        const ExpectedSystemResponse& expected);

    /**
     * @brief Execute a complete test scenario
     */
    std::vector<HardwareFaultTestResult> executeScenario(const HardwareTestScenario& scenario);

    /**
     * @brief Stop current test execution
     */
    void stopExecution();
    bool isExecuting() const;

    /**
     * @brief Get test results
     */
    std::vector<HardwareFaultTestResult> getResults() const;
    void clearResults();

    /**
     * @brief Callbacks
     */
    void setFaultInjectedCallback(std::function<void(const HardwareFaultCommand&)> callback);
    void setResponseDetectedCallback(std::function<void(const MeasuredSystemResponse&)> callback);
    void setTestCompleteCallback(std::function<void(const HardwareFaultTestResult&)> callback);

    /**
     * @brief Generate certification evidence
     */
    struct CertificationReport {
        std::string document_id;
        std::string title;
        std::chrono::system_clock::time_point generated;
        std::string dal_level;

        struct Summary {
            uint32_t total_tests;
            uint32_t passed;
            uint32_t failed;
            uint32_t inconclusive;
            uint32_t errors;
            double pass_rate;
        } summary;

        struct TimingCompliance {
            std::string requirement_id;
            std::string description;
            std::chrono::microseconds max_allowed;
            std::chrono::microseconds max_measured;
            bool compliant;
        };
        std::vector<TimingCompliance> timing_compliance;

        std::map<std::string, bool> requirement_verification;
        std::vector<HardwareFaultTestResult> test_results;
    };

    CertificationReport generateCertificationReport(const std::string& dal_level);
    void exportReportToJSON(const CertificationReport& report, const std::string& filename);
    void exportReportToHTML(const CertificationReport& report, const std::string& filename);

    /**
     * @brief Standard test scenario factories
     */
    static HardwareTestScenario createFCCFailoverScenario();
    static HardwareTestScenario createSensorFaultScenario();
    static HardwareTestScenario createEnvelopeProtectionScenario();
    static HardwareTestScenario createChannelDisagreementScenario();
    static HardwareTestScenario createPowerDisturbanceScenario();
    static HardwareTestScenario createCommunicationFaultScenario();

    /**
     * @brief Get standard DO-178C scenarios for DAL level
     */
    static std::vector<HardwareTestScenario> getDO178CScenarios(const std::string& dal_level);

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;

    // Timing requirement constants per requirements document
    static constexpr std::chrono::microseconds SENSOR_MISMATCH_DETECTION_TIME{100000};    // 100 ms (SR-FCC-03)
    static constexpr std::chrono::microseconds CHANNEL_FAILOVER_TIME{200000};              // 200 ms (SR-FCC-06)
    static constexpr std::chrono::microseconds ENVELOPE_PROTECTION_TIME{200000};           // 200 ms (PR-FEP-01)
    static constexpr std::chrono::microseconds SENSOR_FLAG_TIME{200000};                   // 200 ms (PR-SIF-05)
    static constexpr std::chrono::microseconds WATCHDOG_DETECTION_TIME{50000};             // 50 ms (SR-FCC-08)
    static constexpr std::chrono::microseconds STALL_WARNING_TIME{1000000};                // 1 s (PR-SP-03)
    static constexpr double MAX_CHANNEL_FAILOVER_TRANSIENT_DEG{2.0};                       // (SR-FCC-07)
};

/**
 * @brief Factory for creating standard hardware test scenarios
 */
class HardwareTestScenarioFactory {
public:
    /**
     * @brief FCC Channel Failover Test Scenarios
     * Per VR-FCC-04, SR-FCC-05, SR-FCC-06, SR-FCC-07
     */
    static HardwareTestScenario createPrimaryChannelCPUFailure();
    static HardwareTestScenario createSecondaryChannelCPUFailure();
    static HardwareTestScenario createCrossChannelLinkFailure();
    static HardwareTestScenario createDualChannelDisagreement();

    /**
     * @brief Sensor Fault Injection Scenarios
     * Per VR-SIF-01, PR-SIF-05, SR-SIF-06, SR-SIF-07
     */
    static HardwareTestScenario createAirspeedSensorDrift();
    static HardwareTestScenario createAltitudeSensorSpikes();
    static HardwareTestScenario createAOASensorDropout();
    static HardwareTestScenario createPitotIcing();
    static HardwareTestScenario createMultipleSensorFailure();

    /**
     * @brief Envelope Protection Scenarios
     * Per PR-FEP-01, VR-FEP-04, SR-FEP-04
     */
    static HardwareTestScenario createEnvelopeSensorFault();
    static HardwareTestScenario createProtectionChannelFailure();

    /**
     * @brief Communication Fault Scenarios
     * Per IR-FCC-05, SR-FCC-05
     */
    static HardwareTestScenario createARINC429Faults();
    static HardwareTestScenario createMILSTD1553Faults();
    static HardwareTestScenario createCrossChannelCommLoss();

    /**
     * @brief Power Disturbance Scenarios
     */
    static HardwareTestScenario createPowerBrownout();
    static HardwareTestScenario createPowerSpike();
    static HardwareTestScenario createPowerLoss();

    /**
     * @brief Get all DAL A certification scenarios
     */
    static std::vector<HardwareTestScenario> getDALAScenarios();

    /**
     * @brief Get all DAL B certification scenarios
     */
    static std::vector<HardwareTestScenario> getDALBScenarios();
};

/**
 * @brief Certification evidence collector for hardware fault injection
 */
class HardwareFaultCertificationCollector {
public:
    HardwareFaultCertificationCollector();
    ~HardwareFaultCertificationCollector();

    /**
     * @brief Collect evidence from test results
     */
    void collectEvidence(const HardwareFaultTestResult& result);
    void collectScenarioEvidence(const HardwareTestScenario& scenario,
                                const std::vector<HardwareFaultTestResult>& results);

    /**
     * @brief Map tests to DO-178C objectives
     */
    void mapToObjective(const std::string& test_id, const std::string& objective_id);

    /**
     * @brief Generate compliance reports
     */
    void generateDO178CComplianceReport(const std::string& filename);
    void generateARP4761Report(const std::string& filename);
    void generateTraceabilityMatrix(const std::string& filename);

    /**
     * @brief Compliance assessment
     */
    struct ComplianceAssessment {
        bool timing_requirements_met;
        bool detection_requirements_met;
        bool isolation_requirements_met;
        bool recovery_requirements_met;
        bool transient_limits_met;
        std::vector<std::string> non_compliant_requirements;
        std::map<std::string, double> coverage_metrics;
        bool overall_compliant;
    };

    ComplianceAssessment assessCompliance(const std::string& dal_level) const;

private:
    class Impl;
    std::unique_ptr<Impl> pImpl_;
};

} // namespace hardware
} // namespace fault_injection
} // namespace ap
