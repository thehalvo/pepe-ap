#include "fcc_hil_test_framework_integration.h"
#include "fcc_hil_probe_codec.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <thread>
#include <utility>

#if defined(__APPLE__)
#include <mach/mach.h>
#elif defined(__linux__)
#include <fstream>
#include <unistd.h>
#endif

namespace ap::fcc::test {
namespace {

constexpr double kMaximumInterfaceProbeLatencyMs = 20.0;

using probe::encodeLittleEndian32;
using probe::encodeBigEndian32;
using probe::decodeLittleEndian32;

uint32_t reverseLabelBits(uint32_t value) {
    uint32_t reversed = 0;
    for (int bit = 0; bit < 8; ++bit) {
        reversed = (reversed << 1U) | (value & 1U);
        value >>= 1U;
    }
    return reversed;
}

uint32_t makeARINC429ProbeWord(size_t sequence) {
    const uint32_t label = reverseLabelBits(0xA5U);
    const uint32_t data = static_cast<uint32_t>((0x12345U + sequence * 37U) & 0x7FFFFU);
    constexpr uint32_t functional_test_ssm =
        static_cast<uint32_t>(avionics::ARINC429SSM::FUNCTIONAL_TEST);
    uint32_t word = label | (data << 10U) | (functional_test_ssm << 29U);
    uint32_t parity = 0;
    for (uint32_t bit = 0; bit < 31; ++bit) {
        parity ^= (word >> bit) & 1U;
    }
    word |= (parity ^ 1U) << 31U;
    return word;
}

std::vector<uint8_t> makeARINC664Probe(size_t sequence) {
    std::vector<uint8_t> probe = {0xA6U, 0x64U, 0x01U, 0x00U};
    const auto sequence_bytes = encodeBigEndian32(static_cast<uint32_t>(sequence));
    probe.insert(probe.end(), sequence_bytes.begin(), sequence_bytes.end());
    probe.insert(probe.end(), {0x3CU, 0xC3U, 0x5AU, 0xA5U});
    return probe;
}

} // namespace

FCCHILTestFrameworkIntegration::FCCHILTestFrameworkIntegration()
    : test_running_(false) {
    hil_framework_ = std::make_unique<ap::test::HILTestFramework>();
}

FCCHILTestFrameworkIntegration::~FCCHILTestFrameworkIntegration() {
    if (test_running_) {
        test_running_ = false;
        if (load_generation_thread_.joinable()) {
            load_generation_thread_.join();
        }
        if (performance_monitoring_thread_.joinable()) {
            performance_monitoring_thread_.join();
        }
    }
}

StatusCode FCCHILTestFrameworkIntegration::initialize(const FCCHILTestConfig& config) {
    config_ = config;

    // Initialize base HIL framework
    if (!hil_framework_->initialize(config)) {
        return StatusCode::ERROR_GENERAL;
    }

    processor_utilization_meter_.reset();

    // Initialize performance monitor
    performance_monitor_ = std::make_shared<FCCPerformanceRequirementsMonitor>();

    // Initialize transient analyzer
    transient_analyzer_ = std::make_shared<ChannelFailoverTransientAnalyzer>();

    // Start performance monitoring thread
    test_running_ = true;
    performance_monitoring_thread_ = std::thread([this]() {
        while (test_running_) {
            updatePerformanceMetrics();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    });

    return StatusCode::SUCCESS;
}

void FCCHILTestFrameworkIntegration::registerFCCChannels(
    std::shared_ptr<FlightControlComputer> primary_fcc,
    std::shared_ptr<FlightControlComputer> secondary_fcc,
    std::shared_ptr<FlightControlComputer> monitor_fcc) {

    {
        std::lock_guard<std::mutex> lock(metrics_mutex_);
        primary_fcc_ = primary_fcc;
        secondary_fcc_ = secondary_fcc;
        monitor_fcc_ = monitor_fcc;
    }

    // Register with HIL framework
    hil_framework_->addFlightControlComputer(primary_fcc);

    // Performance monitor is initialized separately via initialize() method
    // which takes tracking validator and CPU monitor as dependencies
}

void FCCHILTestFrameworkIntegration::registerRedundancyManager(
    std::shared_ptr<RedundancyManager> redundancy_mgr) {
    redundancy_manager_ = redundancy_mgr;
}

void FCCHILTestFrameworkIntegration::registerCoverageAnalyzer(
    std::shared_ptr<ap::certification::StructuralCoverageAnalyzer> coverage_analyzer) {
    coverage_analyzer_ = coverage_analyzer;
}

void FCCHILTestFrameworkIntegration::registerHardwareInterfaceTestDevice(
    std::shared_ptr<FCCHILHardwareInterfaceTestDevice> device) {
    std::lock_guard<std::mutex> lock(hardware_interface_device_mutex_);
    hardware_interface_test_device_ = std::move(device);
}

FCCHILTestResults FCCHILTestFrameworkIntegration::runHardwareInterfaceTests() {
    FCCHILTestResults results;
    results.test_case_id = "HIL_FCC_HARDWARE_INTERFACE_TEST";
    results.test_name = "FCC Hardware Interface Test";
    results.requirement_ids = {"VR-FCC-01", "VR-FCC-03", "VR-FCC-04"};
    const auto start = std::chrono::steady_clock::now();

    std::shared_ptr<FCCHILHardwareInterfaceTestDevice> device;
    {
        std::lock_guard<std::mutex> lock(hardware_interface_device_mutex_);
        device = hardware_interface_test_device_;
    }

    if (!config_.enable_hardware_interface_testing || config_.hardware_interfaces_to_test.empty()) {
        results.error_messages.push_back("No hardware interface tests enabled");
        test_history_.push_back(results);
        return results;
    }
    for (const auto& interface : config_.hardware_interfaces_to_test) {
        if (results.hardware_metrics.interface_test_results.count(interface)) {
            results.hardware_metrics.interface_test_results[interface] = false;
            results.hardware_metrics.interface_failure_reasons[interface].push_back(
                "Duplicate hardware interface");
            results.error_messages.push_back("Duplicate hardware interface " + interface);
            continue;
        }
        FCCHILHardwareInterfaceTestEvidence evidence;
        if (interface == "arinc429") {
            evidence = testARINC429Interface(device);
        } else if (interface == "arinc664") {
            evidence = testARINC664Interface(device);
        } else if (interface == "discrete_io") {
            evidence = testDiscreteIOInterface(device);
        } else if (interface == "analog_io") {
            evidence = testAnalogIOInterface(device);
        } else if (interface == "can_bus") {
            evidence = testCANBusInterface(device);
        } else {
            evidence.failure_reasons.push_back("Unsupported hardware interface");
        }

        results.hardware_metrics.interface_test_results[interface] = evidence.passed;
        results.hardware_metrics.interface_probe_counts[interface] = evidence.probe_count;
        results.hardware_metrics.interface_failed_probe_counts[interface] =
            evidence.failed_probe_count;
        if (evidence.probe_count > 0) {
            results.hardware_metrics.interface_latencies_ms[interface] =
                evidence.average_latency_ms;
            results.hardware_metrics.interface_max_latencies_ms[interface] =
                evidence.max_latency_ms;
            results.hardware_metrics.interface_error_rates[interface] =
                static_cast<double>(evidence.failed_probe_count) /
                static_cast<double>(evidence.probe_count);
        }
        if (!evidence.failure_reasons.empty()) {
            results.hardware_metrics.interface_failure_reasons[interface] =
                evidence.failure_reasons;
            results.error_messages.push_back(
                "Hardware interface " + interface + " failed its measured probe");
        }
    }

    results.hardware_metrics.all_interfaces_operational =
        !results.hardware_metrics.interface_test_results.empty() &&
        std::all_of(results.hardware_metrics.interface_test_results.begin(),
                    results.hardware_metrics.interface_test_results.end(),
                    [](const auto& pair) { return pair.second; });
    results.hardware_metrics.physical_hardware = device && device->isPhysical();

    results.actual_duration_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    results.test_passed = results.hardware_metrics.all_interfaces_operational;

    test_history_.push_back(results);
    return results;
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::runHardwareInterfaceProbe(
    const std::string& interface_name,
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device,
    const std::function<std::vector<uint8_t>(size_t)>& build_probe,
    const std::function<bool(const std::vector<uint8_t>&,
                             const std::vector<uint8_t>&)>& validate_response) const {

    FCCHILHardwareInterfaceTestEvidence evidence;
    if (!device) {
        evidence.failure_reasons.push_back("Hardware interface test device is not registered");
        return evidence;
    }

    try {
        evidence.available = device->isInterfaceAvailable(interface_name);
    } catch (const std::exception& exception) {
        evidence.failure_reasons.push_back(
            std::string("Unable to query hardware availability: ") + exception.what());
        return evidence;
    } catch (...) {
        evidence.failure_reasons.push_back("Unable to query hardware availability");
        return evidence;
    }

    if (!evidence.available) {
        evidence.failure_reasons.push_back("Hardware interface is unavailable");
        return evidence;
    }
    const bool invalid_tolerance = interface_name == "analog_io" &&
        (!std::isfinite(config_.analog_input_tolerance_volts) ||
         config_.analog_input_tolerance_volts < 0.0);
    if (invalid_tolerance || config_.hardware_interface_probe_count == 0 ||
        !std::isfinite(config_.max_hardware_interface_latency_ms) ||
        config_.max_hardware_interface_latency_ms < 0.001) {
        evidence.failure_reasons.push_back("Hardware interface probe configuration is invalid");
        return evidence;
    }

    const double latency_limit_ms = std::min(
        config_.max_hardware_interface_latency_ms,
        kMaximumInterfaceProbeLatencyMs);
    const auto timeout = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::duration<double, std::milli>(latency_limit_ms));
    double total_latency_ms = 0.0;

    for (size_t sequence = 0; sequence < config_.hardware_interface_probe_count; ++sequence) {
        const auto probe = build_probe(sequence);
        std::vector<uint8_t> response;
        std::string failure_reason;
        bool exchange_succeeded = false;
        const auto start = std::chrono::steady_clock::now();
        try {
            exchange_succeeded = device->exchange(
                interface_name, probe, response, timeout, failure_reason);
        } catch (const std::exception& exception) {
            failure_reason = exception.what();
        } catch (...) {
            failure_reason = "Hardware interface exchange raised an unknown error";
        }
        const double latency_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();

        ++evidence.probe_count;
        total_latency_ms += latency_ms;
        evidence.max_latency_ms = std::max(evidence.max_latency_ms, latency_ms);

        bool probe_failed = false;
        if (!exchange_succeeded) {
            evidence.failure_reasons.push_back(
                failure_reason.empty() ? "Hardware interface exchange failed" : failure_reason);
            probe_failed = true;
        } else if (!validate_response(probe, response)) {
            evidence.failure_reasons.push_back("Hardware interface returned an invalid response");
            probe_failed = true;
        }
        if (latency_ms > latency_limit_ms) {
            evidence.failure_reasons.push_back("Hardware interface probe exceeded its latency limit");
            probe_failed = true;
        }
        if (probe_failed) {
            ++evidence.failed_probe_count;
        }
    }

    if (evidence.probe_count > 0) {
        evidence.average_latency_ms = total_latency_ms /
                                      static_cast<double>(evidence.probe_count);
    }
    evidence.passed = evidence.available &&
                      evidence.probe_count == config_.hardware_interface_probe_count &&
                      evidence.failed_probe_count == 0;
    return evidence;
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::testARINC429Interface(
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const {
    return runHardwareInterfaceProbe(
        "arinc429", device,
        [](size_t sequence) {
            return encodeBigEndian32(makeARINC429ProbeWord(sequence));
        },
        std::equal_to<std::vector<uint8_t>>{});
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::testARINC664Interface(
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const {
    return runHardwareInterfaceProbe(
        "arinc664", device,
        makeARINC664Probe,
        std::equal_to<std::vector<uint8_t>>{});
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::testDiscreteIOInterface(
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const {
    return runHardwareInterfaceProbe(
        "discrete_io", device,
        [](size_t sequence) {
            return std::vector<uint8_t>{static_cast<uint8_t>(sequence & 1U)};
        },
        std::equal_to<std::vector<uint8_t>>{});
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::testAnalogIOInterface(
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const {
    return runHardwareInterfaceProbe(
        "analog_io", device,
        [](size_t sequence) {
            const uint32_t reference_millivolts =
                1000U + static_cast<uint32_t>(sequence % 4U) * 1000U;
            return encodeLittleEndian32(reference_millivolts);
        },
        [this](const std::vector<uint8_t>& expected, const std::vector<uint8_t>& response) {
            uint32_t expected_millivolts = 0;
            uint32_t measured_millivolts = 0;
            if (!decodeLittleEndian32(expected, expected_millivolts) ||
                !decodeLittleEndian32(response, measured_millivolts) ||
                measured_millivolts > 5000U) {
                return false;
            }

            const double error_volts = std::abs(
                static_cast<double>(measured_millivolts) -
                static_cast<double>(expected_millivolts)) / 1000.0;
            return error_volts <= config_.analog_input_tolerance_volts;
        });
}

FCCHILHardwareInterfaceTestEvidence
FCCHILTestFrameworkIntegration::testCANBusInterface(
    const std::shared_ptr<FCCHILHardwareInterfaceTestDevice>& device) const {
    return runHardwareInterfaceProbe(
        "can_bus", device,
        [](size_t sequence) {
            std::vector<uint8_t> request = {0xE5U, 0x50U, 0xFFU, 0x18U, 0x08U};
            for (size_t byte = 0; byte < 8; ++byte) {
                request.push_back(static_cast<uint8_t>((sequence * 11U + byte * 29U) & 0xFFU));
            }
            return request;
        },
        std::equal_to<std::vector<uint8_t>>{});
}

void FCCHILTestFrameworkIntegration::updatePerformanceMetrics() {
    std::lock_guard<std::mutex> lock(metrics_mutex_);

    current_performance_.current_cpu_utilization_percent = calculateCPUUtilization();
    current_performance_.current_memory_usage_mb = calculateMemoryUsage();

    if (primary_fcc_) {
        current_performance_.current_cycle_time_ms = primary_fcc_->getLastCycleTime();
    }
}

double FCCHILTestFrameworkIntegration::calculateCPUUtilization() const {
    const auto sample = processor_utilization_meter_.sample();
    return sample ? sample->utilization_percent : std::numeric_limits<double>::quiet_NaN();
}

double FCCHILTestFrameworkIntegration::calculateMemoryUsage() const {
#if defined(__APPLE__)
    mach_task_basic_info_data_t info{};
    mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
    if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO,
                  reinterpret_cast<task_info_t>(&info), &count) == KERN_SUCCESS) {
        return static_cast<double>(info.resident_size) / 1048576.0;
    }
#elif defined(__linux__)
    std::ifstream statm("/proc/self/statm");
    uint64_t total_pages{}, resident_pages{};
    const long page_size = sysconf(_SC_PAGESIZE);
    if (page_size > 0 && (statm >> total_pages >> resident_pages)) {
        return static_cast<double>(resident_pages) * page_size / 1048576.0;
    }
#endif
    return std::numeric_limits<double>::quiet_NaN();
}

}
