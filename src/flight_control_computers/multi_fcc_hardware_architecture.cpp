#include "multi_fcc_hardware_architecture.h"
#include "physical_channel_separation.h"
#include "timing_certification_evidence.h"
#include "sensor_redundancy.h"
#include "logger.h"
#include <iostream>
#include <sstream>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstring>
#include <exception>
#include <limits>
#include <set>

namespace ap {

namespace {

FCCPhysicalChannelConfiguration makePhysicalChannelConfiguration(
    const FCCHardwareConfig& hardware_config) {
    FCCPhysicalChannelConfiguration configuration;
    configuration.channel_id = hardware_config.instance_id;

    configuration.power_supply.supply_id = hardware_config.power_supply_id.empty()
        ? "FCC_PSU_" + std::to_string(hardware_config.instance_id)
        : hardware_config.power_supply_id;
    configuration.power_supply.supply_type = "PRIMARY";
    configuration.power_supply.voltage_nominal = 28.0;
    configuration.power_supply.current_max_amps = 50.0;
    configuration.power_supply.power_source =
        "ENGINE_" + std::to_string(hardware_config.instance_id);
    configuration.power_supply.has_ups_backup = true;
    configuration.power_supply.holdover_time_ms = 1000.0;

    static const char* manufacturers[] = {"Intel", "Texas Instruments", "NXP"};
    static const char* architectures[] = {"x86", "ARM", "PowerPC"};
    const size_t processor_index =
        static_cast<size_t>(hardware_config.instance_id) % 3;
    configuration.processor.processor_id =
        (hardware_config.processor_type.empty()
            ? "FCC_CPU"
            : hardware_config.processor_type) +
        "_" + std::to_string(hardware_config.instance_id);
    configuration.processor.processor_type = hardware_config.processor_type.empty()
        ? "Flight Control Processor"
        : hardware_config.processor_type;
    configuration.processor.manufacturer = manufacturers[processor_index];
    configuration.processor.architecture = architectures[processor_index];
    configuration.processor.core_count = 4;
    configuration.processor.clock_speed_mhz = 1000.0;
    configuration.processor.memory_type = "ECC SDRAM";
    configuration.processor.memory_size_mb = 4096;
    configuration.processor.has_ecc_memory = true;
    configuration.processor.has_watchdog = true;

    configuration.physical_location.location_id = hardware_config.physical_location.empty()
        ? "FCC_LOCATION_" + std::to_string(hardware_config.instance_id)
        : hardware_config.physical_location;
    if (hardware_config.instance_id == 0) {
        configuration.physical_location.avionics_bay = "FORWARD";
    } else if (hardware_config.instance_id == 1) {
        configuration.physical_location.avionics_bay = "CENTER";
    } else {
        configuration.physical_location.avionics_bay = "AFT";
    }
    configuration.physical_location.x_position_m =
        static_cast<double>(hardware_config.instance_id) * 2.0;
    configuration.physical_location.y_position_m = 0.0;
    configuration.physical_location.z_position_m = 0.0;
    configuration.physical_location.min_separation_m = 1.0;
    configuration.physical_location.cooling_zone =
        "FCC_COOLING_" + std::to_string(hardware_config.instance_id);
    configuration.physical_location.fire_suppression = true;

    configuration.io_board.board_id = hardware_config.io_board_id.empty()
        ? "FCC_IO_" + std::to_string(hardware_config.instance_id)
        : hardware_config.io_board_id;
    configuration.io_board.board_type = "Flight Control Interface";
    configuration.io_board.supported_protocols = {"ARINC429", "AFDX"};
    configuration.io_board.input_channels = 16;
    configuration.io_board.output_channels = 8;
    configuration.io_board.galvanic_isolation = true;
    configuration.io_board.isolation_voltage = 500.0;

    return configuration;
}

}

void ByzantineFaultTolerantVoter::initialize() {
}

VotingResult ByzantineFaultTolerantVoter::vote(
    const std::vector<VotingData>& voting_data,
    VotingAlgorithm algorithm) {

    switch (algorithm) {
        case VotingAlgorithm::MAJORITY_VOTE:
            return performMajorityVoting(voting_data);
        case VotingAlgorithm::WEIGHTED_AVERAGE:
            return performWeightedAverage(voting_data);
        case VotingAlgorithm::MEDIAN_SELECT:
            return performMedianVoting(voting_data);
        case VotingAlgorithm::SIMPLE_AVERAGE:
            return performWeightedAverage(voting_data);
        case VotingAlgorithm::ANALYTICAL_REDUNDANCY:
            return performPBFT(voting_data);
    }
    return performMajorityVoting(voting_data);
}

VotingResult ByzantineFaultTolerantVoter::performMajorityVoting(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    std::vector<size_t> valid_indices;
    valid_indices.reserve(voting_data.size());

    for (size_t index = 0; index < voting_data.size(); ++index) {
        const auto& commands = voting_data[index].control_commands;
        if (voting_data[index].is_valid &&
            std::isfinite(commands.elevator) &&
            std::isfinite(commands.aileron) &&
            std::isfinite(commands.rudder) &&
            std::isfinite(commands.throttle)) {
            valid_indices.push_back(index);
        }
    }

    if (valid_indices.empty()) {
        return result;
    }

    const double tolerance = 0.1;
    std::vector<size_t> best_group;

    for (size_t candidate : valid_indices) {
        std::vector<size_t> group;
        for (size_t other : valid_indices) {
            const auto& candidate_commands = voting_data[candidate].control_commands;
            const auto& other_commands = voting_data[other].control_commands;
            if (std::abs(candidate_commands.elevator - other_commands.elevator) <= tolerance &&
                std::abs(candidate_commands.aileron - other_commands.aileron) <= tolerance &&
                std::abs(candidate_commands.rudder - other_commands.rudder) <= tolerance &&
                std::abs(candidate_commands.throttle - other_commands.throttle) <= tolerance) {
                group.push_back(other);
            }
        }

        if (group.size() > best_group.size()) {
            best_group = std::move(group);
        }
    }

    if (best_group.size() >= (valid_indices.size() / 2U) + 1U) {
        for (size_t index : best_group) {
            const auto& commands = voting_data[index].control_commands;
            result.voted_commands.elevator += commands.elevator;
            result.voted_commands.aileron += commands.aileron;
            result.voted_commands.rudder += commands.rudder;
            result.voted_commands.throttle += commands.throttle;
            result.agreeing_channels.push_back(voting_data[index].channel_id);
        }

        const double divisor = static_cast<double>(best_group.size());
        result.voted_commands.elevator /= divisor;
        result.voted_commands.aileron /= divisor;
        result.voted_commands.rudder /= divisor;
        result.voted_commands.throttle /= divisor;
        result.consensus_reached = true;
        result.confidence = divisor / static_cast<double>(valid_indices.size());
    }

    for (size_t index : valid_indices) {
        if (std::find(best_group.begin(), best_group.end(), index) == best_group.end()) {
            result.disagreeing_channels.push_back(voting_data[index].channel_id);
        }
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performWeightedAverage(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    if (voting_data.empty()) {
        return result;
    }

    double total_confidence = 0.0;
    ControlCommands weighted_sum;

    for (const auto& data : voting_data) {
        if (!data.is_valid) continue;

        weighted_sum.elevator += data.control_commands.elevator * data.confidence;
        weighted_sum.aileron += data.control_commands.aileron * data.confidence;
        weighted_sum.rudder += data.control_commands.rudder * data.confidence;
        weighted_sum.throttle += data.control_commands.throttle * data.confidence;
        total_confidence += data.confidence;
        result.agreeing_channels.push_back(data.channel_id);
    }

    if (total_confidence > 0.0) {
        result.voted_commands.elevator = weighted_sum.elevator / total_confidence;
        result.voted_commands.aileron = weighted_sum.aileron / total_confidence;
        result.voted_commands.rudder = weighted_sum.rudder / total_confidence;
        result.voted_commands.throttle = weighted_sum.throttle / total_confidence;
        result.consensus_reached = true;
        result.confidence = total_confidence / voting_data.size();
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performMedianVoting(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    if (voting_data.empty()) {
        return result;
    }

    std::vector<double> elevators, ailerons, rudders, throttles;

    for (const auto& data : voting_data) {
        if (!data.is_valid) continue;

        elevators.push_back(data.control_commands.elevator);
        ailerons.push_back(data.control_commands.aileron);
        rudders.push_back(data.control_commands.rudder);
        throttles.push_back(data.control_commands.throttle);
        result.agreeing_channels.push_back(data.channel_id);
    }

    if (!elevators.empty()) {
        std::sort(elevators.begin(), elevators.end());
        std::sort(ailerons.begin(), ailerons.end());
        std::sort(rudders.begin(), rudders.end());
        std::sort(throttles.begin(), throttles.end());

        size_t mid = elevators.size() / 2;
        result.voted_commands.elevator = elevators[mid];
        result.voted_commands.aileron = ailerons[mid];
        result.voted_commands.rudder = rudders[mid];
        result.voted_commands.throttle = throttles[mid];
        result.consensus_reached = true;
        result.confidence = 1.0;
    }

    return result;
}

VotingResult ByzantineFaultTolerantVoter::performPBFT(
    const std::vector<VotingData>& voting_data) {

    VotingResult result;
    if (voting_data.size() < 3) {
        return performMajorityVoting(voting_data);
    }

    const double tolerance = 0.1;
    size_t n = voting_data.size();
    size_t f = (n - 1) / 3;
    size_t required_agreement = 2 * f + 1;

    std::vector<std::vector<size_t>> agreement_groups;
    std::vector<bool> assigned(n, false);

    for (size_t i = 0; i < n; ++i) {
        if (assigned[i]) continue;

        std::vector<size_t> group;
        group.push_back(i);
        assigned[i] = true;

        for (size_t j = i + 1; j < n; ++j) {
            if (assigned[j]) continue;

            double elevator_diff = std::abs(voting_data[i].control_commands.elevator -
                                           voting_data[j].control_commands.elevator);
            double aileron_diff = std::abs(voting_data[i].control_commands.aileron -
                                          voting_data[j].control_commands.aileron);
            double rudder_diff = std::abs(voting_data[i].control_commands.rudder -
                                         voting_data[j].control_commands.rudder);

            if (elevator_diff <= tolerance && aileron_diff <= tolerance && rudder_diff <= tolerance) {
                group.push_back(j);
                assigned[j] = true;
            }
        }

        agreement_groups.push_back(group);
    }

    for (const auto& group : agreement_groups) {
        if (group.size() >= required_agreement) {
            double sum_elevator = 0.0, sum_aileron = 0.0, sum_rudder = 0.0, sum_throttle = 0.0;

            for (size_t idx : group) {
                sum_elevator += voting_data[idx].control_commands.elevator;
                sum_aileron += voting_data[idx].control_commands.aileron;
                sum_rudder += voting_data[idx].control_commands.rudder;
                sum_throttle += voting_data[idx].control_commands.throttle;
                result.agreeing_channels.push_back(voting_data[idx].channel_id);
            }

            result.voted_commands.elevator = sum_elevator / group.size();
            result.voted_commands.aileron = sum_aileron / group.size();
            result.voted_commands.rudder = sum_rudder / group.size();
            result.voted_commands.throttle = sum_throttle / group.size();
            result.consensus_reached = true;
            result.confidence = static_cast<double>(group.size()) / n;

            for (size_t i = 0; i < n; ++i) {
                bool in_group = false;
                for (size_t idx : group) {
                    if (voting_data[i].channel_id == voting_data[idx].channel_id) {
                        in_group = true;
                        break;
                    }
                }
                if (!in_group) {
                    result.disagreeing_channels.push_back(voting_data[i].channel_id);
                }
            }

            return result;
        }
    }

    return performMajorityVoting(voting_data);
}

FCCHardwareInstance::FCCHardwareInstance(const FCCHardwareConfig& config, Hertz update_rate)
    : config_(config)
    , fcc_(std::make_shared<FlightControlComputer>(
          config.aircraft_configuration, update_rate))
    , control_channel_(std::make_unique<FCCChannel>(
          config.instance_id,
          config.aircraft_configuration,
          makePhysicalChannelConfiguration(config)))
    , hardware_status_(HardwareStatus::NORMAL)
    , power_status_(PowerStatus::NORMAL)
    , processor_utilization_(0.0)
    , temperature_c_(25.0)
    , hardware_healthy_(true)
    , monitoring_(false)
    , initialized_(false)
    , started_(false) {
    
    cross_channel_link_ = std::make_shared<CrossChannelDataLink>(
        config.instance_id,
        CrossChannelLinkConfig{
            .link_type = "AFDX",
            .bandwidth_mbps = 100.0,
            .max_latency_ms = 10.0,
            .target_ber = 1e-9,
            .enable_encryption = true,
            .enable_redundant_paths = true,
            .retry_count = 3,
            .timeout_ms = 50.0
        }
    );

    if (config_.board_support_package) {
        fcc_->setBoardSupportPackage(config_.board_support_package);
    }
    if (config_.platform_hal) {
        fcc_->setPlatformHAL(config_.platform_hal);
    }
}

FCCHardwareInstance::~FCCHardwareInstance() {
    stop();
}

StatusCode FCCHardwareInstance::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }
    
    StatusCode status = control_channel_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }

    // Initialize FCC software
    status = fcc_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    // Initialize cross-channel communication
    status = cross_channel_link_->initialize();
    if (status != StatusCode::SUCCESS) {
        return status;
    }
    
    initialized_ = true;
    monitoring_ = true;
    try {
        monitor_thread_ = std::make_unique<std::thread>(
            &FCCHardwareInstance::monitorHardwareHealth, this);
    } catch (const std::exception& exception) {
        monitoring_ = false;
        initialized_ = false;
        std::cerr << "FCC hardware monitoring thread creation failed: "
                  << exception.what() << std::endl;
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "FCC hardware monitoring thread creation failed: " +
                         std::string(exception.what()));
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    
    return StatusCode::SUCCESS;
}

StatusCode FCCHardwareInstance::start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }
    const StatusCode status = fcc_->start();
    if (status == StatusCode::SUCCESS) {
        started_ = true;
    }
    return status;
}

StatusCode FCCHardwareInstance::stop() {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::SUCCESS;
    }
    
    // Stop monitoring
    monitoring_ = false;
    if (monitor_thread_ && monitor_thread_->joinable()) {
        monitor_thread_->join();
    }
    
    started_ = false;
    const StatusCode status = fcc_->stop();
    initialized_ = false;
    return status == StatusCode::ERROR_NOT_INITIALIZED ? StatusCode::SUCCESS : status;
}

bool FCCHardwareInstance::isHardwareHealthy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return hardware_healthy_ && 
           hardware_status_ != HardwareStatus::CRITICAL_FAILURE &&
           power_status_ != PowerStatus::FAILURE &&
           initialized_ && control_channel_ &&
           control_channel_->getStatus() != ChannelStatus::FAILED;
}

HardwareStatus FCCHardwareInstance::getHardwareStatus() const {
    return hardware_status_.load();
}

PowerStatus FCCHardwareInstance::getPowerStatus() const {
    return power_status_.load();
}

double FCCHardwareInstance::getProcessorUtilization() const {
    return processor_utilization_.load();
}

double FCCHardwareInstance::getTemperature() const {
    return temperature_c_.load();
}

BITResult FCCHardwareInstance::executeHardwareBIT() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    bool all_pass = true;

    if (!fcc_ || !fcc_->runBuiltInTest()) {
        all_pass = false;
    }
    
    // Check processor
    if (!checkProcessor()) {
        all_pass = false;
    }
    
    // Check power supply
    if (checkPowerSupply() == PowerStatus::FAILURE) {
        all_pass = false;
    }
    
    // Check I/O interfaces
    if (!checkIOInterfaces()) {
        all_pass = false;
    }

    if (!control_channel_ || control_channel_->getStatus() == ChannelStatus::FAILED) {
        all_pass = false;
    }
    
    // Check cross-channel link
    if (!cross_channel_link_->getConnectedChannels().empty()) {
        for (int remote_id : cross_channel_link_->getConnectedChannels()) {
            if (!cross_channel_link_->runIntegrityTest(remote_id)) {
                all_pass = false;
            }
        }
    }
    
    return all_pass ? BITResult::PASS : BITResult::FAIL;
}

StatusCode FCCHardwareInstance::sendCrossChannelData(const CrossChannelData& data) {
    // Broadcast to all connected channels
    for (int remote_id : cross_channel_link_->getConnectedChannels()) {
        StatusCode status = cross_channel_link_->sendCrossChannelData(
            data, remote_id, MessagePriority::HIGH);
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    return StatusCode::SUCCESS;
}

StatusCode FCCHardwareInstance::receiveCrossChannelData(int source_instance, 
                                                       CrossChannelData& data) {
    return cross_channel_link_->receiveCrossChannelData(source_instance, data, 100.0);
}

StatusCode FCCHardwareInstance::synchronize(const ChannelSyncData& sync_data) {
    // Send synchronization data via cross-channel link
    CrossChannelMessage msg;
    msg.header.source_channel = config_.instance_id;
    msg.header.message_type = CrossChannelMessageType::SYNC_REQUEST;
    msg.header.priority = MessagePriority::CRITICAL;
    msg.header.timestamp = std::chrono::steady_clock::now();
    
    // Serialize sync data (simplified for this implementation)
    msg.payload.resize(sizeof(sync_data));
    std::memcpy(msg.payload.data(), &sync_data, sizeof(sync_data));
    
    return cross_channel_link_->broadcast(msg);
}

StatusCode FCCHardwareInstance::connectToInstance(int remote_instance_id) {
    return cross_channel_link_->connect(remote_instance_id);
}

ControlCommands FCCHardwareInstance::processSensorData(
    const SensorData& sensor_data, AutopilotMode mode) {
    return processSensorData(sensor_data, mode, 0);
}

ControlCommands FCCHardwareInstance::processSensorData(
    const SensorData& sensor_data, AutopilotMode mode, uint64_t input_sequence) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_ || !control_channel_) {
        return ControlCommands{};
    }
    input_sequence_ = input_sequence;
    return control_channel_->process(sensor_data, mode, FMSGuidanceTargets{}, input_sequence);
}

bool FCCHardwareInstance::getLastSensorData(
    SensorData& sensor_data, uint64_t& input_sequence) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return control_channel_ &&
           control_channel_->getLastSensorData(sensor_data, input_sequence);
}

CrossChannelData FCCHardwareInstance::getCrossChannelData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!control_channel_) {
        return CrossChannelData{};
    }
    return control_channel_->getCrossChannelData();
}

void FCCHardwareInstance::reportHardwareFault() {
    hardware_status_ = HardwareStatus::CRITICAL_FAILURE;
    hardware_healthy_ = false;
    if (control_channel_) {
        control_channel_->setStatus(ChannelStatus::FAILED);
    }
}

void FCCHardwareInstance::monitorHardwareHealth() {
    while (monitoring_.load()) {
        const auto hardware_health = fcc_ ? fcc_->getHardwareHealth()
                                          : FCCHardwareHealth{};
        const bool has_board_support = fcc_ &&
            fcc_->getBoardSupportPackage() != nullptr;
        const double utilization = fcc_ ? fcc_->getCpuUtilization()
                                        : std::numeric_limits<double>::quiet_NaN();
        const bool processor_healthy = std::isfinite(utilization) &&
            utilization >= 0.0 && utilization <= 70.0;
        const PowerStatus power_status = checkPowerSupply();
        const bool io_healthy = checkIOInterfaces();

        processor_utilization_ = utilization;
        power_status_ = power_status;
        if (hardware_health.temperature_measurement_valid) {
            temperature_c_ = hardware_health.cpu_temperature_c;
        } else if (has_board_support) {
            temperature_c_ = std::numeric_limits<double>::quiet_NaN();
        }

        HardwareStatus status = hardware_health.hardware_status;
        if (status == HardwareStatus::NORMAL && !processor_healthy) {
            status = HardwareStatus::DEGRADED;
        }
        if (status == HardwareStatus::NORMAL && power_status != PowerStatus::NORMAL) {
            status = power_status == PowerStatus::FAILURE
                ? HardwareStatus::CRITICAL_FAILURE
                : HardwareStatus::POWER_ISSUE;
        }
        if (status == HardwareStatus::NORMAL && !io_healthy) {
            status = HardwareStatus::COMMUNICATION_FAULT;
        }
        hardware_status_ = status;

        const bool temperature_healthy = !has_board_support ||
            (hardware_health.temperature_measurement_valid &&
             std::isfinite(hardware_health.cpu_temperature_c) &&
             hardware_health.cpu_temperature_c <= config_.operating_temperature_c);
        hardware_healthy_ = status != HardwareStatus::CRITICAL_FAILURE &&
                          power_status != PowerStatus::FAILURE &&
                          processor_healthy && io_healthy &&
                          temperature_healthy && control_channel_ &&
                          control_channel_->getStatus() != ChannelStatus::FAILED;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

PowerStatus FCCHardwareInstance::checkPowerSupply() {
    if (!fcc_) {
        return PowerStatus::FAILURE;
    }

    const auto health = fcc_->getHardwareHealth();
    if (fcc_->getBoardSupportPackage() == nullptr) {
        return PowerStatus::NORMAL;
    }
    return health.power_measurement_valid
        ? health.power_status
        : PowerStatus::FAILURE;
}

bool FCCHardwareInstance::checkProcessor() {
    if (!fcc_) {
        return false;
    }
    const double utilization = fcc_->getCpuUtilization();
    return std::isfinite(utilization) && utilization >= 0.0 &&
           utilization <= 70.0;
}

bool FCCHardwareInstance::checkIOInterfaces() {
    if (!fcc_ || !control_channel_ ||
        control_channel_->getStatus() == ChannelStatus::FAILED) {
        return false;
    }

    auto actuator_manager = fcc_->getControlSurfaceActuatorManager();
    if (!actuator_manager ||
        actuator_manager->getConfiguredActuatorCount() == 0 ||
        !actuator_manager->areAllActuatorsHealthy()) {
        return false;
    }

    if (cross_channel_link_) {
        for (const int remote_id : cross_channel_link_->getConnectedChannels()) {
            if (!cross_channel_link_->isLinkHealthy(remote_id)) {
                return false;
            }
        }
    }

    if (fcc_->getBoardSupportPackage() != nullptr) {
        const auto health = fcc_->getHardwareHealth();
        return health.communication_measurement_valid &&
               health.hardware_status != HardwareStatus::COMMUNICATION_FAULT;
    }

    return true;
}

void FCCHardwareInstance::monitorThermalConditions() {
    if (!fcc_) {
        temperature_c_ = std::numeric_limits<double>::quiet_NaN();
        hardware_status_ = HardwareStatus::CRITICAL_FAILURE;
        return;
    }

    const auto health = fcc_->getHardwareHealth();
    if (health.temperature_measurement_valid) {
        temperature_c_ = health.cpu_temperature_c;
        if (health.cpu_temperature_c > config_.operating_temperature_c ||
            health.hardware_status == HardwareStatus::OVERHEATING) {
            hardware_status_ = HardwareStatus::OVERHEATING;
        }
    }
}

// MultiFCCHardwareArchitecture implementation
MultiFCCHardwareArchitecture::MultiFCCHardwareArchitecture(int num_instances)
    : num_instances_(num_instances)
    , system_healthy_(false)
    , healthy_instance_count_(0) {
    
    channel_separation_ = std::make_shared<PhysicalChannelSeparation>(
        num_instances,
        ChannelSeparationRequirements{
            .min_physical_separation_m = 1.0,
            .independent_power_required = true,
            .diverse_processors_required = true,
            .separate_cooling_zones = true,
            .independent_io_boards = true,
            .max_common_mode_failure_prob = 1e-9
        }
    );
    
    channel_sync_ = std::make_shared<ChannelSynchronization>(
        num_instances,
        TimeSyncConfig{
            .sync_method = SyncMethod::DISTRIBUTED_ALGO,
            .sync_period_ms = 10.0,
            .max_allowed_skew_us = 100.0,
            .sync_timeout_ms = 50.0,
            .enable_drift_compensation = true,
            .enable_outlier_rejection = true,
            .min_channels_for_sync = 2
        }
    );
    
    voter_ = std::make_unique<ByzantineFaultTolerantVoter>();
    
    cert_evidence_ = std::make_shared<TimingCertificationEvidence>(
        CertificationLevel::DAL_A);
}

MultiFCCHardwareArchitecture::~MultiFCCHardwareArchitecture() {
    stopAll();
}

StatusCode MultiFCCHardwareArchitecture::initialize(
    const std::vector<FCCHardwareConfig>& configs) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    if (num_instances_ < 2 ||
        configs.size() != static_cast<size_t>(num_instances_)) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }

    if (!fcc_instances_.empty()) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    input_sequence_ = 0;

    std::set<int> instance_ids;
    std::set<std::string> processor_ids;
    std::set<std::string> power_ids;
    std::set<std::string> location_ids;
    std::set<std::string> network_ids;
    std::set<std::string> io_ids;

    // Create and configure FCC hardware instances
    for (const auto& config : configs) {
        if (config.instance_id < 0 || config.instance_id >= num_instances_ ||
            !instance_ids.insert(config.instance_id).second ||
            config.processor_type.empty() || config.power_supply_id.empty() ||
            config.physical_location.empty() || config.network_interface_id.empty() ||
            config.io_board_id.empty() || config.max_power_watts <= 0.0 ||
            config.operating_temperature_c <= 25.0 ||
            !config.independent_power_supply || !config.independent_cooling) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        const auto physical_config = makePhysicalChannelConfiguration(config);
        if (!processor_ids.insert(physical_config.processor.processor_id).second ||
            !power_ids.insert(physical_config.power_supply.supply_id).second ||
            !location_ids.insert(physical_config.physical_location.location_id).second ||
            !network_ids.insert(config.network_interface_id).second ||
            !io_ids.insert(physical_config.io_board.board_id).second) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }

        auto instance = std::make_shared<FCCHardwareInstance>(config);
        
        // Configure physical separation
        if (channel_separation_->configurePowerSupply(
                config.instance_id, physical_config.power_supply) != StatusCode::SUCCESS ||
            channel_separation_->configureProcessor(
                config.instance_id, physical_config.processor) != StatusCode::SUCCESS ||
            channel_separation_->configurePhysicalLocation(
                config.instance_id, physical_config.physical_location) != StatusCode::SUCCESS ||
            channel_separation_->configureIOBoard(
                config.instance_id, physical_config.io_board) != StatusCode::SUCCESS) {
            return StatusCode::ERROR_INVALID_PARAMETER;
        }
        
        StatusCode status = instance->initialize();
        if (status != StatusCode::SUCCESS) {
            return status;
        }
        
        fcc_instances_.push_back(instance);
    }
    
    // Validate hardware diversity
    if (!validateHardwareDiversity()) {
        return StatusCode::ERROR_INVALID_PARAMETER;
    }
    
    // Initialize voter
    voter_->initialize();
    
    // Initialize channel synchronization
    if (channel_sync_->initialize() != StatusCode::SUCCESS) {
        return StatusCode::ERROR_GENERAL;
    }

    // Establish cross-channel connections
    for (size_t i = 0; i < fcc_instances_.size(); ++i) {
        for (size_t j = i + 1; j < fcc_instances_.size(); ++j) {
            if (fcc_instances_[i]->connectToInstance(
                    fcc_instances_[j]->getInstanceId()) != StatusCode::SUCCESS ||
                fcc_instances_[j]->connectToInstance(
                    fcc_instances_[i]->getInstanceId()) != StatusCode::SUCCESS) {
                return StatusCode::ERROR_HARDWARE_FAILURE;
            }
        }
    }
    
    system_healthy_ = true;
    healthy_instance_count_ = num_instances_;
    
    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::startAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (auto& instance : fcc_instances_) {
        StatusCode status = instance->start();
        if (status != StatusCode::SUCCESS) {
            return status;
        }
    }
    
    // Start channel synchronization
    channel_sync_->startSync();
    
    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::stopAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Stop channel synchronization
    channel_sync_->stopSync();
    
    for (auto& instance : fcc_instances_) {
        instance->stop();
    }
    
    return StatusCode::SUCCESS;
}

ControlCommands MultiFCCHardwareArchitecture::process(
    const SensorData& sensor_data, AutopilotMode mode) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    // Collect commands from all healthy instances
    std::vector<ControlCommands> commands;
    std::vector<int> healthy_ids;
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy_instances;
    const uint64_t input_sequence = ++input_sequence_;
    
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            commands.push_back(instance->processSensorData(
                sensor_data, mode, input_sequence));
            healthy_ids.push_back(instance->getInstanceId());
            healthy_instances.push_back(instance);
        }
    }
    
    healthy_instance_count_ = healthy_ids.size();
    
    // Perform cross-channel data exchange
    const StatusCode exchange_status =
        performCrossChannelDataExchangeUnlocked(healthy_instances);

    // Synchronize instances
    const StatusCode synchronization_status =
        synchronizeAllInstancesUnlocked(healthy_instances);

    detectAndIsolateFaults(commands, healthy_ids);

    // Perform voting
    if (commands.empty()) {
        system_healthy_ = false;
        return ControlCommands(); // Return safe defaults
    }

    system_healthy_ = healthy_ids.size() >= 2 &&
                      exchange_status == StatusCode::SUCCESS &&
                      synchronization_status == StatusCode::SUCCESS;
    return performVoting(commands, healthy_ids);
}

std::shared_ptr<FCCHardwareInstance> MultiFCCHardwareArchitecture::getInstance(
    int instance_id) {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    for (auto& instance : fcc_instances_) {
        if (instance->getInstanceId() == instance_id) {
            return instance;
        }
    }
    
    return nullptr;
}

std::vector<std::shared_ptr<FCCHardwareInstance>> 
MultiFCCHardwareArchitecture::getHealthyInstances() {
    
    std::lock_guard<std::mutex> lock(mutex_);
    
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            healthy.push_back(instance);
        }
    }
    
    return healthy;
}

int MultiFCCHardwareArchitecture::getHealthyInstanceCount() const {
    return healthy_instance_count_.load();
}

bool MultiFCCHardwareArchitecture::meetsRedundancyRequirements() const {
    return getHealthyInstanceCount() >= 2;
}

StatusCode MultiFCCHardwareArchitecture::performCrossChannelDataExchange() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            healthy.push_back(instance);
        }
    }
    return performCrossChannelDataExchangeUnlocked(healthy);
}

StatusCode MultiFCCHardwareArchitecture::synchronizeAllInstances() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::shared_ptr<FCCHardwareInstance>> healthy;
    for (auto& instance : fcc_instances_) {
        if (instance->isHardwareHealthy()) {
            healthy.push_back(instance);
        }
    }
    return synchronizeAllInstancesUnlocked(healthy);
}

StatusCode MultiFCCHardwareArchitecture::performCrossChannelDataExchangeUnlocked(
    const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy_instances) {
    if (healthy_instances.size() < 2) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }

    std::vector<CrossChannelData> sent_data;
    sent_data.reserve(healthy_instances.size());
    for (const auto& source : healthy_instances) {
        const CrossChannelData data = source->getCrossChannelData();
        if (source->sendCrossChannelData(data) != StatusCode::SUCCESS) {
            return StatusCode::ERROR_HARDWARE_FAILURE;
        }
        sent_data.push_back(data);
    }

    for (const auto& destination : healthy_instances) {
        for (size_t source_index = 0; source_index < healthy_instances.size(); ++source_index) {
            const auto& source = healthy_instances[source_index];
            if (source->getInstanceId() == destination->getInstanceId()) {
                continue;
            }
            CrossChannelData received;
            const StatusCode receive_status = destination->receiveCrossChannelData(
                source->getInstanceId(), received);
            if (receive_status != StatusCode::SUCCESS) {
                return receive_status;
            }
            if (received.input_sequence != sent_data[source_index].input_sequence) {
                return StatusCode::ERROR_INVALID_STATE;
            }
        }
    }

    return StatusCode::SUCCESS;
}

StatusCode MultiFCCHardwareArchitecture::synchronizeAllInstancesUnlocked(
    const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy) {
    if (healthy.size() < 2) {
        return StatusCode::ERROR_INSUFFICIENT_REDUNDANCY;
    }
    
    // Update synchronization data for each instance
    for (auto& instance : healthy) {
        ChannelSyncData sync_data;
        sync_data.channel_id = instance->getInstanceId();
        sync_data.local_time = std::chrono::steady_clock::now();
        sync_data.sync_state = SyncState::SYNCHRONIZED;
        
        channel_sync_->updateChannelSync(sync_data);
    }
    
    return StatusCode::SUCCESS;
}

std::shared_ptr<TimingCertificationEvidence> 
MultiFCCHardwareArchitecture::generateCertificationEvidence() {
    
    // Register timing constraints
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-WCET-001",
        .description = "FCC control loop WCET",
        .type = TimingRequirementType::WCET,
        .limit_value = 20.0,
        .rationale = "Must complete within 20ms for 50Hz operation",
        .traced_requirement = "FCC-1.2.1",
        .dal_level = CertificationLevel::DAL_A
    });
    
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-LATENCY-001",
        .description = "Input to output latency",
        .type = TimingRequirementType::LATENCY,
        .limit_value = 40.0,
        .rationale = "Total loop delay shall not exceed 40ms",
        .traced_requirement = "FCC-1.2.2",
        .dal_level = CertificationLevel::DAL_A
    });
    
    cert_evidence_->registerConstraint(TimingConstraint{
        .constraint_id = "FCC-FAILOVER-001",
        .description = "Channel failover time",
        .type = TimingRequirementType::FAILOVER_TIME,
        .limit_value = 100.0,
        .rationale = "Failover must complete within 100ms",
        .traced_requirement = "FCC-1.3.3",
        .dal_level = CertificationLevel::DAL_A
    });
    
    // Collect timing measurements from all instances
    for (auto& instance : fcc_instances_) {
        auto fcc = instance->getFCC();
        
        cert_evidence_->recordMeasurement(TimingMeasurement{
            .task_name = "FCC_" + std::to_string(instance->getInstanceId()),
            .requirement_type = TimingRequirementType::WCET,
            .measured_value = fcc->getLastCycleTime(),
            .required_value = 20.0,
            .margin = 20.0 - fcc->getLastCycleTime(),
            .requirement_met = fcc->getLastCycleTime() <= 20.0,
            .timestamp = std::chrono::steady_clock::now(),
            .test_conditions = "Normal operation",
            .confidence_level = 0.99
        });
    }
    
    return cert_evidence_;
}

bool MultiFCCHardwareArchitecture::runSystemTest() {
    std::lock_guard<std::mutex> lock(mutex_);
    
    bool all_pass = true;
    
    // Test each instance
    for (auto& instance : fcc_instances_) {
        if (instance->executeHardwareBIT() != BITResult::PASS) {
            all_pass = false;
        }
    }
    
    // Test channel separation
    if (!channel_separation_->runValidationTests()) {
        all_pass = false;
    }
    
    // Test synchronization
    if (!channel_sync_->runSyncTest()) {
        all_pass = false;
    }
    
    // Test cross-channel links
    // (Implementation would test actual link integrity)
    
    return all_pass;
}

ControlCommands MultiFCCHardwareArchitecture::performVoting(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& channel_ids) {
    
    if (commands.size() == 1) {
        return commands[0];
    }
    
    // Use Byzantine fault-tolerant voting
    std::vector<VotingData> voting_data;
    for (size_t i = 0; i < commands.size(); ++i) {
        VotingData data;
        data.channel_id = static_cast<size_t>(channel_ids[i]);
        data.control_commands = commands[i];
        data.confidence = 1.0;
        voting_data.push_back(data);
    }
    
    const VotingAlgorithm algorithm = commands.size() >= 3
        ? VotingAlgorithm::MEDIAN_SELECT
        : VotingAlgorithm::WEIGHTED_AVERAGE;
    auto result = voter_->vote(voting_data, algorithm);
    return result.voted_commands;
}

void MultiFCCHardwareArchitecture::detectAndIsolateFaults(
    const std::vector<ControlCommands>& commands,
    const std::vector<int>& channel_ids) {
    
    // Check for Byzantine failures
    if (!detectByzantineFailure(commands) || commands.size() < 3) {
        return;
    }

    const double threshold = 0.1;
    for (size_t index = 0; index < commands.size(); ++index) {
        int deviations = 0;
        for (size_t other = 0; other < commands.size(); ++other) {
            if (index == other) {
                continue;
            }
            const bool differs =
                std::abs(commands[index].elevator - commands[other].elevator) > threshold ||
                std::abs(commands[index].aileron - commands[other].aileron) > threshold ||
                std::abs(commands[index].rudder - commands[other].rudder) > threshold ||
                std::abs(commands[index].throttle - commands[other].throttle) > threshold;
            if (differs) {
                ++deviations;
            }
        }

        if (deviations == static_cast<int>(commands.size() - 1)) {
            for (const auto& instance : fcc_instances_) {
                if (instance->getInstanceId() == channel_ids[index]) {
                    instance->reportHardwareFault();
                    break;
                }
            }
            break;
        }
    }
}

bool MultiFCCHardwareArchitecture::detectByzantineFailure(
    const std::vector<ControlCommands>& commands) {
    
    if (commands.size() < 3) {
        return false;
    }
    
    // Simple Byzantine detection: check if one channel significantly
    // deviates from the others
    const double threshold = 0.1; // 10% deviation threshold
    
    for (size_t i = 0; i < commands.size(); ++i) {
        int deviations = 0;
        
        for (size_t j = 0; j < commands.size(); ++j) {
            if (i != j) {
                double elevator_diff = std::abs(commands[i].elevator - 
                                              commands[j].elevator);
                double aileron_diff = std::abs(commands[i].aileron - 
                                             commands[j].aileron);
                double rudder_diff = std::abs(commands[i].rudder - 
                                            commands[j].rudder);
                
                if (elevator_diff > threshold || 
                    aileron_diff > threshold || 
                    rudder_diff > threshold) {
                    deviations++;
                }
            }
        }
        
        // If this channel deviates from all others, it's Byzantine
        if (deviations == static_cast<int>(commands.size() - 1)) {
            return true;
        }
    }
    
    return false;
}

bool MultiFCCHardwareArchitecture::validateHardwareDiversity() {
    return channel_separation_->validateSeparation();
}

} // namespace ap
