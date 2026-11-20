#include "physical_channel_separation.h"
#include <cmath>
#include <sstream>
#include <algorithm>
#include <iomanip>

namespace ap {

PhysicalChannelSeparation::PhysicalChannelSeparation(
    int num_channels,
    const ChannelSeparationRequirements& requirements)
    : num_channels_(num_channels)
    , requirements_(requirements)
    , validation_cached_(false)
    , last_validation_result_(false) {
}

StatusCode PhysicalChannelSeparation::configurePowerSupply(
    int channel_id, const PowerSupplyConfig& config) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.supply_id.empty() || config.supply_type.empty() ||
        config.power_source.empty() || !std::isfinite(config.voltage_nominal) ||
        !std::isfinite(config.current_max_amps) ||
        !std::isfinite(config.holdover_time_ms)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.voltage_nominal <= 0.0 || config.current_max_amps <= 0.0 ||
        config.holdover_time_ms < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    power_configs_[channel_id] = config;
    validation_cached_ = false;

    return StatusCode::SUCCESS;
}

StatusCode PhysicalChannelSeparation::configureProcessor(
    int channel_id, const ProcessorConfig& config) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.processor_id.empty() || config.processor_type.empty() ||
        config.manufacturer.empty() || config.architecture.empty() ||
        config.memory_type.empty() || !std::isfinite(config.clock_speed_mhz)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.clock_speed_mhz <= 0.0 || config.core_count <= 0 ||
        config.memory_size_mb == 0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    processor_configs_[channel_id] = config;
    validation_cached_ = false;

    return StatusCode::SUCCESS;
}

StatusCode PhysicalChannelSeparation::configurePhysicalLocation(
    int channel_id, const PhysicalLocationConfig& config) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.location_id.empty() || config.avionics_bay.empty() ||
        config.cooling_zone.empty() || !std::isfinite(config.x_position_m) ||
        !std::isfinite(config.y_position_m) ||
        !std::isfinite(config.z_position_m) ||
        !std::isfinite(config.min_separation_m)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.min_separation_m < 0.0) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    location_configs_[channel_id] = config;
    validation_cached_ = false;

    return StatusCode::SUCCESS;
}

StatusCode PhysicalChannelSeparation::configureIOBoard(
    int channel_id, const IOBoardConfig& config) {

    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.board_id.empty() || config.board_type.empty() ||
        config.supported_protocols.empty() ||
        !std::isfinite(config.isolation_voltage)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (config.input_channels <= 0 || config.output_channels <= 0 ||
        (config.galvanic_isolation && config.isolation_voltage <= 0.0) ||
        std::any_of(config.supported_protocols.begin(),
                    config.supported_protocols.end(),
                    [](const std::string& protocol) { return protocol.empty(); })) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    io_configs_[channel_id] = config;
    validation_cached_ = false;

    return StatusCode::SUCCESS;
}

bool PhysicalChannelSeparation::validateSeparation() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return validateSeparationUnlocked();
}

bool PhysicalChannelSeparation::validateSeparationUnlocked() const {

    if (validation_cached_) {
        return last_validation_result_;
    }

    validation_issues_.clear();

    bool all_valid = true;

    if (requirements_.independent_power_required && !validatePowerIndependence()) {
        all_valid = false;
    }

    if (requirements_.diverse_processors_required && !validateProcessorDiversity()) {
        all_valid = false;
    }

    if (requirements_.separate_cooling_zones) {
        for (int first = 0; first < num_channels_; ++first) {
            for (int second = first + 1; second < num_channels_; ++second) {
                const auto first_location = location_configs_.find(first);
                const auto second_location = location_configs_.find(second);
                if (first_location != location_configs_.end() &&
                    second_location != location_configs_.end() &&
                    first_location->second.cooling_zone ==
                        second_location->second.cooling_zone) {
                    validation_issues_.push_back(
                        "Channels share cooling zone: " +
                        first_location->second.cooling_zone);
                    all_valid = false;
                }
            }
        }
    }

    if (!validatePhysicalDistances()) {
        all_valid = false;
    }

    if (requirements_.independent_io_boards && !validateIOIsolation()) {
        all_valid = false;
    }

    if (getCommonModeFailureProbabilityUnlocked() > requirements_.max_common_mode_failure_prob) {
        validation_issues_.push_back(
            "Common mode failure probability exceeds maximum allowed threshold");
        all_valid = false;
    }

    validation_cached_ = true;
    last_validation_result_ = all_valid;

    return all_valid;
}

ChannelIsolationStatus PhysicalChannelSeparation::getIsolationStatus(
    int channel_a, int channel_b) const {

    std::lock_guard<std::mutex> lock(mutex_);

    ChannelIsolationStatus status;
    status.power_isolated = false;
    status.processor_isolated = false;
    status.io_isolated = false;
    status.physically_separated = false;
    status.thermally_isolated = false;
    status.isolation_quality = 0.0;

    if (channel_a < 0 || channel_a >= num_channels_ ||
        channel_b < 0 || channel_b >= num_channels_ ||
        channel_a == channel_b) {
        status.isolation_violations.push_back("Invalid channel IDs specified");
        return status;
    }

    auto power_a = power_configs_.find(channel_a);
    auto power_b = power_configs_.find(channel_b);
    if (power_a != power_configs_.end() && power_b != power_configs_.end()) {
        status.power_isolated = (power_a->second.power_source != power_b->second.power_source);
        if (!status.power_isolated) {
            status.isolation_violations.push_back(
                "Channels share power source: " + power_a->second.power_source);
        }
    } else {
        status.isolation_violations.push_back("Power configuration incomplete");
    }

    auto proc_a = processor_configs_.find(channel_a);
    auto proc_b = processor_configs_.find(channel_b);
    if (proc_a != processor_configs_.end() && proc_b != processor_configs_.end()) {
        bool different_manufacturer = (proc_a->second.manufacturer != proc_b->second.manufacturer);
        bool different_architecture = (proc_a->second.architecture != proc_b->second.architecture);
        status.processor_isolated = different_manufacturer || different_architecture;
        if (!status.processor_isolated) {
            status.isolation_violations.push_back(
                "Processors not diverse: same manufacturer and architecture");
        }
    } else {
        status.isolation_violations.push_back("Processor configuration incomplete");
    }

    auto io_a = io_configs_.find(channel_a);
    auto io_b = io_configs_.find(channel_b);
    if (io_a != io_configs_.end() && io_b != io_configs_.end()) {
        status.io_isolated = (io_a->second.board_id != io_b->second.board_id) &&
                            io_a->second.galvanic_isolation &&
                            io_b->second.galvanic_isolation;
        if (!status.io_isolated) {
            status.isolation_violations.push_back("I/O boards not properly isolated");
        }
    } else {
        status.isolation_violations.push_back("I/O configuration incomplete");
    }

    double separation = getPhysicalSeparationUnlocked(channel_a, channel_b);
    status.physically_separated = (separation >= requirements_.min_physical_separation_m);
    if (!status.physically_separated) {
        std::ostringstream oss;
        oss << "Physical separation " << std::fixed << std::setprecision(2)
            << separation << "m below minimum " << requirements_.min_physical_separation_m << "m";
        status.isolation_violations.push_back(oss.str());
    }

    status.thermally_isolated = areThermallyIsolatedUnlocked(channel_a, channel_b);
    if (!status.thermally_isolated) {
        status.isolation_violations.push_back("Channels share cooling zone");
    }

    int isolation_count = 0;
    if (status.power_isolated) isolation_count++;
    if (status.processor_isolated) isolation_count++;
    if (status.io_isolated) isolation_count++;
    if (status.physically_separated) isolation_count++;
    if (status.thermally_isolated) isolation_count++;
    status.isolation_quality = static_cast<double>(isolation_count) / 5.0;

    return status;
}

bool PhysicalChannelSeparation::hasIndependentPower(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    return hasIndependentPowerUnlocked(channel_a, channel_b);
}

bool PhysicalChannelSeparation::hasIndependentPowerUnlocked(int channel_a, int channel_b) const {

    auto power_a = power_configs_.find(channel_a);
    auto power_b = power_configs_.find(channel_b);

    if (power_a == power_configs_.end() || power_b == power_configs_.end()) {
        return false;
    }

    return power_a->second.power_source != power_b->second.power_source;
}

bool PhysicalChannelSeparation::hasDiverseProcessors(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    return hasDiverseProcessorsUnlocked(channel_a, channel_b);
}

bool PhysicalChannelSeparation::hasDiverseProcessorsUnlocked(int channel_a, int channel_b) const {

    auto proc_a = processor_configs_.find(channel_a);
    auto proc_b = processor_configs_.find(channel_b);

    if (proc_a == processor_configs_.end() || proc_b == processor_configs_.end()) {
        return false;
    }

    return (proc_a->second.manufacturer != proc_b->second.manufacturer) ||
           (proc_a->second.architecture != proc_b->second.architecture) ||
           (proc_a->second.processor_type != proc_b->second.processor_type);
}

double PhysicalChannelSeparation::getPhysicalSeparation(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    return getPhysicalSeparationUnlocked(channel_a, channel_b);
}

double PhysicalChannelSeparation::getPhysicalSeparationUnlocked(int channel_a, int channel_b) const {
    auto loc_a = location_configs_.find(channel_a);
    auto loc_b = location_configs_.find(channel_b);

    if (loc_a == location_configs_.end() || loc_b == location_configs_.end()) {
        return 0.0;
    }

    double dx = loc_a->second.x_position_m - loc_b->second.x_position_m;
    double dy = loc_a->second.y_position_m - loc_b->second.y_position_m;
    double dz = loc_a->second.z_position_m - loc_b->second.z_position_m;

    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool PhysicalChannelSeparation::areThermallyIsolated(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    return areThermallyIsolatedUnlocked(channel_a, channel_b);
}

bool PhysicalChannelSeparation::areThermallyIsolatedUnlocked(int channel_a, int channel_b) const {
    auto loc_a = location_configs_.find(channel_a);
    auto loc_b = location_configs_.find(channel_b);

    if (loc_a == location_configs_.end() || loc_b == location_configs_.end()) {
        return false;
    }

    if (!requirements_.separate_cooling_zones) {
        return true;
    }

    return loc_a->second.cooling_zone != loc_b->second.cooling_zone;
}

double PhysicalChannelSeparation::getCommonModeFailureProbability() const {
    std::lock_guard<std::mutex> lock(mutex_);

    return getCommonModeFailureProbabilityUnlocked();
}

double PhysicalChannelSeparation::getCommonModeFailureProbabilityUnlocked() const {
    double common_mode_prob = 1.0;

    bool power_diverse = power_configs_.size() >= static_cast<size_t>(num_channels_);
    bool processor_diverse = processor_configs_.size() >= static_cast<size_t>(num_channels_);
    bool location_diverse = location_configs_.size() >= static_cast<size_t>(num_channels_);
    bool io_diverse = io_configs_.size() >= static_cast<size_t>(num_channels_);

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            if (!hasIndependentPowerUnlocked(i, j)) {
                power_diverse = false;
            }
            if (!hasDiverseProcessorsUnlocked(i, j)) {
                processor_diverse = false;
            }
            double sep = getPhysicalSeparationUnlocked(i, j);
            if (sep < requirements_.min_physical_separation_m) {
                location_diverse = false;
            }
            if (!areThermallyIsolatedUnlocked(i, j)) {
                location_diverse = false;
            }

            auto io_a = io_configs_.find(i);
            auto io_b = io_configs_.find(j);
            if (io_a != io_configs_.end() && io_b != io_configs_.end()) {
                if (!io_a->second.galvanic_isolation || !io_b->second.galvanic_isolation) {
                    io_diverse = false;
                }
            }
        }
    }

    if (power_diverse) {
        common_mode_prob *= 0.1;
    }
    if (processor_diverse) {
        common_mode_prob *= 0.1;
    }
    if (location_diverse) {
        common_mode_prob *= 0.1;
    }
    if (io_diverse) {
        common_mode_prob *= 0.1;
    }

    double emi_factor = 1.0;
    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            double coupling = calculateEMICoupling(i, j);
            emi_factor *= (1.0 + coupling);
        }
    }
    common_mode_prob *= emi_factor;

    common_mode_prob *= 1e-6;

    return common_mode_prob;
}

std::string PhysicalChannelSeparation::generateComplianceReport() const {
    std::lock_guard<std::mutex> lock(mutex_);

    std::ostringstream report;

    report << "Physical Channel Separation Compliance Report\n";
    report << "=============================================\n\n";

    report << "Configuration Summary\n";
    report << "---------------------\n";
    report << "Number of channels: " << num_channels_ << "\n";
    report << "Minimum physical separation: " << requirements_.min_physical_separation_m << " m\n";
    report << "Independent power required: " << (requirements_.independent_power_required ? "Yes" : "No") << "\n";
    report << "Diverse processors required: " << (requirements_.diverse_processors_required ? "Yes" : "No") << "\n";
    report << "Separate cooling zones: " << (requirements_.separate_cooling_zones ? "Yes" : "No") << "\n";
    report << "Independent I/O boards: " << (requirements_.independent_io_boards ? "Yes" : "No") << "\n";
    report << "Max common mode failure probability: " << std::scientific
           << requirements_.max_common_mode_failure_prob << "\n\n";

    report << "Channel Configurations\n";
    report << "----------------------\n";
    for (int i = 0; i < num_channels_; ++i) {
        report << "\nChannel " << i << ":\n";

        auto power = power_configs_.find(i);
        if (power != power_configs_.end()) {
            report << "  Power Supply: " << power->second.supply_id
                   << " (Source: " << power->second.power_source << ")\n";
            report << "    Voltage: " << power->second.voltage_nominal << " V, "
                   << "Max Current: " << power->second.current_max_amps << " A\n";
            report << "    UPS Backup: " << (power->second.has_ups_backup ? "Yes" : "No");
            if (power->second.has_ups_backup) {
                report << " (Holdover: " << power->second.holdover_time_ms << " ms)";
            }
            report << "\n";
        } else {
            report << "  Power Supply: NOT CONFIGURED\n";
        }

        auto proc = processor_configs_.find(i);
        if (proc != processor_configs_.end()) {
            report << "  Processor: " << proc->second.processor_id << "\n";
            report << "    Type: " << proc->second.processor_type
                   << ", Manufacturer: " << proc->second.manufacturer << "\n";
            report << "    Architecture: " << proc->second.architecture
                   << ", Cores: " << proc->second.core_count
                   << ", Clock: " << proc->second.clock_speed_mhz << " MHz\n";
            report << "    Memory: " << proc->second.memory_size_mb << " MB "
                   << proc->second.memory_type;
            if (proc->second.has_ecc_memory) {
                report << " (ECC)";
            }
            report << "\n";
            report << "    Watchdog: " << (proc->second.has_watchdog ? "Yes" : "No") << "\n";
        } else {
            report << "  Processor: NOT CONFIGURED\n";
        }

        auto loc = location_configs_.find(i);
        if (loc != location_configs_.end()) {
            report << "  Physical Location: " << loc->second.location_id << "\n";
            report << "    Bay: " << loc->second.avionics_bay
                   << ", Position: (" << loc->second.x_position_m << ", "
                   << loc->second.y_position_m << ", " << loc->second.z_position_m << ") m\n";
            report << "    Cooling Zone: " << loc->second.cooling_zone
                   << ", Fire Suppression: " << (loc->second.fire_suppression ? "Yes" : "No") << "\n";
        } else {
            report << "  Physical Location: NOT CONFIGURED\n";
        }

        auto io = io_configs_.find(i);
        if (io != io_configs_.end()) {
            report << "  I/O Board: " << io->second.board_id
                   << " (" << io->second.board_type << ")\n";
            report << "    Inputs: " << io->second.input_channels
                   << ", Outputs: " << io->second.output_channels << "\n";
            report << "    Galvanic Isolation: " << (io->second.galvanic_isolation ? "Yes" : "No");
            if (io->second.galvanic_isolation) {
                report << " (" << io->second.isolation_voltage << " V)";
            }
            report << "\n";
            report << "    Protocols: ";
            for (size_t p = 0; p < io->second.supported_protocols.size(); ++p) {
                if (p > 0) report << ", ";
                report << io->second.supported_protocols[p];
            }
            report << "\n";
        } else {
            report << "  I/O Board: NOT CONFIGURED\n";
        }
    }

    report << "\nChannel Pair Analysis\n";
    report << "---------------------\n";
    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            report << "\nChannels " << i << " <-> " << j << ":\n";

            double separation = getPhysicalSeparationUnlocked(i, j);
            report << "  Physical Separation: " << std::fixed << std::setprecision(2)
                   << separation << " m ";
            if (separation >= requirements_.min_physical_separation_m) {
                report << "[PASS]\n";
            } else {
                report << "[FAIL: below " << requirements_.min_physical_separation_m << " m minimum]\n";
            }

            report << "  Power Independence: ";
            if (hasIndependentPowerUnlocked(i, j)) {
                report << "Yes [PASS]\n";
            } else {
                report << "No [FAIL: shared power source]\n";
            }

            report << "  Processor Diversity: ";
            if (hasDiverseProcessorsUnlocked(i, j)) {
                report << "Yes [PASS]\n";
            } else {
                report << "No [FAIL: insufficient diversity]\n";
            }

            report << "  Thermal Isolation: ";
            if (areThermallyIsolatedUnlocked(i, j)) {
                report << "Yes [PASS]\n";
            } else {
                report << "No [FAIL: shared cooling zone]\n";
            }

            double emi = calculateEMICoupling(i, j);
            report << "  EMI Coupling Factor: " << std::fixed << std::setprecision(4) << emi;
            if (emi < 0.1) {
                report << " [LOW]\n";
            } else if (emi < 0.3) {
                report << " [MODERATE]\n";
            } else {
                report << " [HIGH]\n";
            }
        }
    }

    report << "\nCommon Mode Failure Analysis\n";
    report << "----------------------------\n";
    double cmf_prob = getCommonModeFailureProbabilityUnlocked();
    report << "Estimated Common Mode Failure Probability: " << std::scientific << cmf_prob << "\n";
    report << "Maximum Allowed: " << requirements_.max_common_mode_failure_prob << "\n";
    report << "Status: " << (cmf_prob <= requirements_.max_common_mode_failure_prob ? "[PASS]" : "[FAIL]") << "\n";

    auto shared_modes = identifySharedFailureModes();
    if (!shared_modes.empty()) {
        report << "\nIdentified Shared Failure Modes:\n";
        for (const auto& mode : shared_modes) {
            report << "  - " << mode << "\n";
        }
    }

    report << "\nOverall Validation\n";
    report << "------------------\n";
    bool valid = validateSeparationUnlocked();
    report << "Status: " << (valid ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    if (!validation_issues_.empty()) {
        report << "\nIssues Found:\n";
        for (const auto& issue : validation_issues_) {
            report << "  - " << issue << "\n";
        }
    }

    report << "\nRequirement Traceability\n";
    report << "------------------------\n";
    report << "FCC-1.3.11: Physical Channel Separation Implementation\n";
    report << "FCC-1.3.12: Independent Power Supplies\n";
    report << "FCC-1.3.13: Diverse Processors\n";
    report << "FCC-1.3.14: Physical Location Separation\n";
    report << "FCC-1.3.15: Common Mode Failure Prevention\n";
    report << "SR-FCC-01: Dual redundant configuration for DAL A/B\n";
    report << "SR-FCC-05: Continued operation from healthy channels on failure\n";
    report << "CR-SYS-05: Common cause failure analysis for redundant systems\n";

    return report.str();
}

PowerSupplyConfig PhysicalChannelSeparation::getPowerSupplyConfig(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = power_configs_.find(channel_id);
    if (it != power_configs_.end()) {
        return it->second;
    }

    return PowerSupplyConfig{};
}

ProcessorConfig PhysicalChannelSeparation::getProcessorConfig(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = processor_configs_.find(channel_id);
    if (it != processor_configs_.end()) {
        return it->second;
    }

    return ProcessorConfig{};
}

bool PhysicalChannelSeparation::monitorSeparationIntegrity() {
    std::lock_guard<std::mutex> lock(mutex_);

    bool integrity_maintained = true;

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            double separation = getPhysicalSeparationUnlocked(i, j);
            if (separation < requirements_.min_physical_separation_m) {
                integrity_maintained = false;
            }

            if (requirements_.independent_power_required && !hasIndependentPowerUnlocked(i, j)) {
                integrity_maintained = false;
            }

            if (requirements_.diverse_processors_required && !hasDiverseProcessorsUnlocked(i, j)) {
                integrity_maintained = false;
            }

            if (requirements_.separate_cooling_zones && !areThermallyIsolatedUnlocked(i, j)) {
                integrity_maintained = false;
            }

            auto io_a = io_configs_.find(i);
            auto io_b = io_configs_.find(j);
            if (requirements_.independent_io_boards) {
                if (io_a == io_configs_.end() || io_b == io_configs_.end() ||
                    !io_a->second.galvanic_isolation || !io_b->second.galvanic_isolation) {
                    integrity_maintained = false;
                }
            }
        }
    }

    if (getCommonModeFailureProbabilityUnlocked() > requirements_.max_common_mode_failure_prob) {
        integrity_maintained = false;
    }

    return integrity_maintained;
}

bool PhysicalChannelSeparation::runValidationTests() {
    std::lock_guard<std::mutex> lock(mutex_);

    bool all_tests_pass = true;

    for (int i = 0; i < num_channels_; ++i) {
        if (power_configs_.find(i) == power_configs_.end()) {
            all_tests_pass = false;
        }
        if (processor_configs_.find(i) == processor_configs_.end()) {
            all_tests_pass = false;
        }
        if (location_configs_.find(i) == location_configs_.end()) {
            all_tests_pass = false;
        }
        if (io_configs_.find(i) == io_configs_.end()) {
            all_tests_pass = false;
        }
    }

    if (!validatePowerIndependence()) {
        all_tests_pass = false;
    }

    if (!validateProcessorDiversity()) {
        all_tests_pass = false;
    }

    if (!validatePhysicalDistances()) {
        all_tests_pass = false;
    }

    if (!validateIOIsolation()) {
        all_tests_pass = false;
    }

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            double emi = calculateEMICoupling(i, j);
            if (emi > 0.5) {
                all_tests_pass = false;
            }
        }
    }

    if (getCommonModeFailureProbabilityUnlocked() > requirements_.max_common_mode_failure_prob) {
        all_tests_pass = false;
    }

    return all_tests_pass;
}

bool PhysicalChannelSeparation::validatePowerIndependence() const {
    if (power_configs_.size() < static_cast<size_t>(num_channels_)) {
        validation_issues_.push_back("Power configuration incomplete for all channels");
        return false;
    }

    bool all_independent = true;

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            auto power_a = power_configs_.find(i);
            auto power_b = power_configs_.find(j);

            if (power_a == power_configs_.end() || power_b == power_configs_.end()) {
                continue;
            }

            if (power_a->second.power_source == power_b->second.power_source) {
                std::ostringstream oss;
                oss << "Channels " << i << " and " << j
                    << " share power source: " << power_a->second.power_source;
                validation_issues_.push_back(oss.str());
                all_independent = false;
            }

            if (power_a->second.supply_id == power_b->second.supply_id) {
                std::ostringstream oss;
                oss << "Channels " << i << " and " << j
                    << " share power supply unit: " << power_a->second.supply_id;
                validation_issues_.push_back(oss.str());
                all_independent = false;
            }
        }
    }

    return all_independent;
}

bool PhysicalChannelSeparation::validateProcessorDiversity() const {
    if (processor_configs_.size() < static_cast<size_t>(num_channels_)) {
        validation_issues_.push_back("Processor configuration incomplete for all channels");
        return false;
    }

    bool sufficient_diversity = true;

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            auto proc_a = processor_configs_.find(i);
            auto proc_b = processor_configs_.find(j);

            if (proc_a == processor_configs_.end() || proc_b == processor_configs_.end()) {
                continue;
            }

            bool same_manufacturer = (proc_a->second.manufacturer == proc_b->second.manufacturer);
            bool same_architecture = (proc_a->second.architecture == proc_b->second.architecture);
            bool same_type = (proc_a->second.processor_type == proc_b->second.processor_type);

            if (proc_a->second.processor_id == proc_b->second.processor_id) {
                validation_issues_.push_back(
                    "Channels share processor identity: " + proc_a->second.processor_id);
                sufficient_diversity = false;
            }

            if (same_manufacturer && same_architecture && same_type) {
                std::ostringstream oss;
                oss << "Channels " << i << " and " << j
                    << " have identical processors (manufacturer, architecture, and type)";
                validation_issues_.push_back(oss.str());
                sufficient_diversity = false;
            }
        }
    }

    return sufficient_diversity;
}

bool PhysicalChannelSeparation::validatePhysicalDistances() const {
    if (location_configs_.size() < static_cast<size_t>(num_channels_)) {
        validation_issues_.push_back("Physical location configuration incomplete for all channels");
        return false;
    }

    bool adequate_separation = true;

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            const auto location_a = location_configs_.find(i);
            const auto location_b = location_configs_.find(j);
            if (location_a != location_configs_.end() &&
                location_b != location_configs_.end() &&
                location_a->second.location_id == location_b->second.location_id) {
                validation_issues_.push_back(
                    "Channels share physical location identity: " +
                    location_a->second.location_id);
                adequate_separation = false;
            }

            const double separation = getPhysicalSeparationUnlocked(i, j);

            if (!std::isfinite(separation) ||
                separation < requirements_.min_physical_separation_m) {
                std::ostringstream oss;
                oss << "Channels " << i << " and " << j
                    << " physical separation (" << std::fixed << std::setprecision(2)
                    << separation << " m) below minimum ("
                    << requirements_.min_physical_separation_m << " m)";
                validation_issues_.push_back(oss.str());
                adequate_separation = false;
            }
        }
    }

    return adequate_separation;
}

bool PhysicalChannelSeparation::validateIOIsolation() const {
    if (io_configs_.size() < static_cast<size_t>(num_channels_)) {
        validation_issues_.push_back("I/O configuration incomplete for all channels");
        return false;
    }

    bool adequate_isolation = true;

    for (int i = 0; i < num_channels_; ++i) {
        auto io = io_configs_.find(i);
        if (io == io_configs_.end()) {
            continue;
        }

        if (!io->second.galvanic_isolation) {
            std::ostringstream oss;
            oss << "Channel " << i << " I/O board lacks galvanic isolation";
            validation_issues_.push_back(oss.str());
            adequate_isolation = false;
        }
    }

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            auto io_a = io_configs_.find(i);
            auto io_b = io_configs_.find(j);

            if (io_a == io_configs_.end() || io_b == io_configs_.end()) {
                continue;
            }

            if (io_a->second.board_id == io_b->second.board_id) {
                std::ostringstream oss;
                oss << "Channels " << i << " and " << j
                    << " share I/O board: " << io_a->second.board_id;
                validation_issues_.push_back(oss.str());
                adequate_isolation = false;
            }
        }
    }

    return adequate_isolation;
}

double PhysicalChannelSeparation::calculateEMICoupling(int channel_a, int channel_b) const {
    double separation = getPhysicalSeparationUnlocked(channel_a, channel_b);

    if (separation <= 0.0) {
        return 1.0;
    }

    double base_coupling = 1.0 / (separation * separation);

    auto io_a = io_configs_.find(channel_a);
    auto io_b = io_configs_.find(channel_b);

    double shielding_factor = 1.0;
    if (io_a != io_configs_.end() && io_a->second.galvanic_isolation) {
        shielding_factor *= 0.5;
    }
    if (io_b != io_configs_.end() && io_b->second.galvanic_isolation) {
        shielding_factor *= 0.5;
    }

    auto loc_a = location_configs_.find(channel_a);
    auto loc_b = location_configs_.find(channel_b);
    if (loc_a != location_configs_.end() && loc_b != location_configs_.end()) {
        if (loc_a->second.avionics_bay != loc_b->second.avionics_bay) {
            shielding_factor *= 0.3;
        }
    }

    double coupling = base_coupling * shielding_factor;

    return std::min(1.0, coupling);
}

std::vector<std::string> PhysicalChannelSeparation::identifySharedFailureModes() const {
    std::vector<std::string> shared_modes;

    std::map<std::string, std::vector<int>> power_source_channels;
    for (const auto& power : power_configs_) {
        power_source_channels[power.second.power_source].push_back(power.first);
    }
    for (const auto& entry : power_source_channels) {
        if (entry.second.size() > 1) {
            std::ostringstream oss;
            oss << "Shared power source '" << entry.first << "' affects channels: ";
            for (size_t i = 0; i < entry.second.size(); ++i) {
                if (i > 0) oss << ", ";
                oss << entry.second[i];
            }
            shared_modes.push_back(oss.str());
        }
    }

    std::map<std::string, std::vector<int>> cooling_zone_channels;
    for (const auto& loc : location_configs_) {
        cooling_zone_channels[loc.second.cooling_zone].push_back(loc.first);
    }
    for (const auto& entry : cooling_zone_channels) {
        if (entry.second.size() > 1) {
            std::ostringstream oss;
            oss << "Shared cooling zone '" << entry.first << "' affects channels: ";
            for (size_t i = 0; i < entry.second.size(); ++i) {
                if (i > 0) oss << ", ";
                oss << entry.second[i];
            }
            shared_modes.push_back(oss.str());
        }
    }

    std::map<std::string, std::vector<int>> avionics_bay_channels;
    for (const auto& loc : location_configs_) {
        avionics_bay_channels[loc.second.avionics_bay].push_back(loc.first);
    }
    for (const auto& entry : avionics_bay_channels) {
        if (entry.second.size() > 1) {
            std::ostringstream oss;
            oss << "Shared avionics bay '" << entry.first << "' affects channels: ";
            for (size_t i = 0; i < entry.second.size(); ++i) {
                if (i > 0) oss << ", ";
                oss << entry.second[i];
            }
            shared_modes.push_back(oss.str());
        }
    }

    std::map<std::string, std::vector<int>> processor_family_channels;
    for (const auto& proc : processor_configs_) {
        std::string family = proc.second.manufacturer + "_" +
                            proc.second.architecture + "_" +
                            proc.second.processor_type;
        processor_family_channels[family].push_back(proc.first);
    }
    for (const auto& entry : processor_family_channels) {
        if (entry.second.size() > 1) {
            std::ostringstream oss;
            oss << "Shared processor family '" << entry.first << "' affects channels: ";
            for (size_t i = 0; i < entry.second.size(); ++i) {
                if (i > 0) oss << ", ";
                oss << entry.second[i];
            }
            oss << " (common firmware/silicon bug vulnerability)";
            shared_modes.push_back(oss.str());
        }
    }

    for (int i = 0; i < num_channels_; ++i) {
        for (int j = i + 1; j < num_channels_; ++j) {
            double emi = calculateEMICoupling(i, j);
            if (emi > 0.3) {
                std::ostringstream oss;
                oss << "High EMI coupling (" << std::fixed << std::setprecision(2)
                    << emi << ") between channels " << i << " and " << j;
                shared_modes.push_back(oss.str());
            }
        }
    }

    return shared_modes;
}

} // namespace ap
