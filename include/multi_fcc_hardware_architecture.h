#ifndef MULTI_FCC_HARDWARE_ARCHITECTURE_H
#define MULTI_FCC_HARDWARE_ARCHITECTURE_H

#include "ap_types.h"
#include "arinc429_aircraft_configuration_codec.h"
#include "flight_control_computer.h"
#include "redundancy_manager.h"
#include "cross_channel_data_link.h"
#include "channel_synchronization.h"
#include "certification.h"
#include <array>
#include <condition_variable>
#include <memory>
#include <vector>
#include <atomic>
#include <thread>

namespace ap {

// Forward declarations
class FCCHardwareInstance;
class FCCProcessorExecution;
class FCCProcessorSupervisor;
class PhysicalChannelSeparation;
class TimingCertificationEvidence;

enum class FCCHardwareExecutionMode {
    PHYSICAL,
    SIMULATION
};

/**
 * @brief Voting data from a single channel
 */
struct VotingData {
    size_t channel_id = 0;
    ControlCommands control_commands;
    double confidence = 1.0;
    bool is_valid = true;
};

/**
 * @brief Result of voting operation
 */
struct VotingResult {
    ControlCommands voted_commands;
    std::vector<size_t> agreeing_channels;
    std::vector<size_t> disagreeing_channels;
    bool consensus_reached = false;
    double confidence = 0.0;
};

bool isCurrentFCCChannelInput(const SensorData& channel_input,
                              const std::string& expected_source_id,
                              TimePoint now);

struct FCCControlProcessorResponse {
    ControlCommands commands;
    int channel_id = -1;
    uint64_t input_sequence = 0;
    TimePoint sample_time{};

    bool matches(int channel, uint64_t sequence, TimePoint sample) const;
};

class FCCControlProcessorHandle {
public:
    virtual ~FCCControlProcessorHandle() = default;
    virtual StatusCode initialize() = 0;
    virtual StatusCode initializeForAircraft(const AircraftConfiguration&, Hertz) {
        return initialize();
    }
    virtual StatusCode performBuiltInTest() = 0;
    virtual StatusCode start() = 0;
    virtual StatusCode shutdown() = 0;
    virtual ControlCommands processSensorData(
        const SensorData& sensor_data,
        AutopilotMode mode,
        const FMSGuidanceTargets& guidance,
        uint64_t input_sequence) = 0;
    // A legacy command alone cannot prove which request the processor completed.
    virtual bool supportsVerifiedResponses() const { return false; }
    virtual FCCControlProcessorResponse processVerifiedInput(
        const SensorData&, AutopilotMode, const FMSGuidanceTargets&, uint64_t) {
        return {};
    }
    virtual FCCControlProcessorResponse processVerifiedInputUntil(
        const SensorData& input, AutopilotMode mode, const FMSGuidanceTargets& guidance,
        uint64_t sequence, TimePoint) {
        return processVerifiedInput(input, mode, guidance, sequence);
    }
    virtual StatusCode setTargets(
        Feet altitude, Degrees heading, double vertical_speed) = 0;
    virtual bool isHealthy() const = 0;
    virtual bool isPhysicalProcessor() const = 0;
    virtual std::string getProcessorIdentity() const = 0;
    virtual double getUtilizationPercent() const = 0;
};

/**
 * @brief Byzantine fault tolerant voter for multi-channel control commands
 *
 * Provides voting algorithms to reach consensus among multiple FCC channels
 * while tolerating Byzantine (arbitrary) failures.
 */
class ByzantineFaultTolerantVoter {
public:
    ByzantineFaultTolerantVoter() = default;
    ~ByzantineFaultTolerantVoter() = default;

    void initialize();
    VotingResult vote(const std::vector<VotingData>& voting_data, VotingAlgorithm algorithm);

private:
    VotingResult performMajorityVoting(const std::vector<VotingData>& voting_data);
    VotingResult performWeightedAverage(const std::vector<VotingData>& voting_data);
    VotingResult performMedianVoting(const std::vector<VotingData>& voting_data);
    VotingResult performPBFT(const std::vector<VotingData>& voting_data);
};

/**
 * @brief Hardware configuration for physical FCC instances
 */
struct FCCHardwareConfig {
    int instance_id = -1;
    Hertz update_rate_hz = 50.0;
    std::string processor_type;
    std::string power_supply_id;
    std::string physical_location;
    double max_power_watts = 0.0;
    double operating_temperature_c = 0.0;
    bool independent_power_supply = false;
    bool independent_cooling = false;
    std::string network_interface_id;
    std::string io_board_id;
    std::string sensor_source_id;
    bool externally_scheduled_control = false;
    CrossChannelTransport cross_channel_transport = CrossChannelTransport::UDP_DATAGRAM;
    std::string cross_channel_bind_address;
    uint16_t cross_channel_bind_port = 0;
    std::vector<CrossChannelPeerEndpoint> cross_channel_peer_endpoints;
    std::shared_ptr<FCCControlProcessorHandle> control_processor;
    FCCPhysicalChannelConfiguration physical_resources;
    uint32_t expected_processor_device_id = 0;
    std::string expected_board_serial_number;
    AircraftConfiguration aircraft_configuration;
    std::shared_ptr<ControlSurfaceActuatorManager> actuator_manager;
    std::shared_ptr<autopilot::hal::BoardSupportPackage> board_support_package;
    std::shared_ptr<autopilot::hal::platform::PlatformHAL> platform_hal;
    // The board package binds the acquisition bus to its installed vane and
    // configuration word format. Environment settings must match this wiring.
    std::string physical_aoa_sensor_id;
    avionics::AircraftConfigurationStatusFormat configuration_status_format =
        avionics::AircraftConfigurationStatusFormat::UNSPECIFIED;
};

/**
 * @brief Physical hardware instance of Flight Control Computer
 * 
 * Represents an actual, physically separated FCC hardware unit with
 * independent processor, power supply, and I/O interfaces.
 * 
 * DAL: A (catastrophic failure condition)
 */
class FCCHardwareInstance {
public:
    /**
     * @brief Constructor
     * @param config Hardware configuration for this instance
     * @param update_rate Control loop update rate in Hertz
     */
    FCCHardwareInstance(const FCCHardwareConfig& config,
                        Hertz update_rate = 50.0,
                        bool require_physical_hardware = false);
    
    ~FCCHardwareInstance();
    
    /**
     * @brief Initialize the hardware instance
     * @return Status code indicating success or failure
     */
    StatusCode initialize();
    
    /**
     * @brief Start the FCC hardware instance
     * @return Status code indicating success or failure
     */
    StatusCode start();
    
    /**
     * @brief Stop the FCC hardware instance
     * @return Status code indicating success or failure
     */
    StatusCode stop();
    
    /**
     * @brief Get the hardware instance ID
     * @return Hardware instance ID
     */
    int getInstanceId() const { return config_.instance_id; }
    
    /**
     * @brief Get the embedded FCC software instance
     * @return Pointer to the FCC software
     */
    std::shared_ptr<FlightControlComputer> getFCC() { return fcc_; }
    
    /**
     * @brief Check if hardware is healthy
     * @return true if hardware is operating normally
     */
    bool isHardwareHealthy(TimePoint deadline = TimePoint::max()) const;

    bool hasIndependentPhysicalActuators() const;
    
    /**
     * @brief Get hardware status
     * @return Current hardware status
     */
    HardwareStatus getHardwareStatus() const;
    
    /**
     * @brief Get power supply status
     * @return Current power supply status
     */
    PowerStatus getPowerStatus() const;
    
    /**
     * @brief Get processor utilization
     * @return CPU utilization percentage (0-100)
     */
    double getProcessorUtilization() const;
    
    /**
     * @brief Get hardware temperature
     * @return Temperature in Celsius
     */
    double getTemperature() const;
    
    /**
     * @brief Execute hardware built-in test
     * @return BIT result
     */
    BITResult executeHardwareBIT();
    
    /**
     * @brief Send data to other FCC instances via cross-channel link
     * @param data Cross-channel data to send
     * @return Status code
     */
    StatusCode sendCrossChannelData(const CrossChannelData& data);
    
    /**
     * @brief Receive data from other FCC instances
     * @param source_instance Source instance ID
     * @param data Received cross-channel data
     * @return Status code
     */
    StatusCode receiveCrossChannelData(int source_instance, CrossChannelData& data);
    
    /**
     * @brief Synchronize with other FCC instances
     * @param sync_data Synchronization data
     * @return Status code
     */
    StatusCode synchronize(const ChannelSyncData& sync_data);

    StatusCode connectToInstance(int remote_instance_id);
    StatusCode connectToInstance(FCCHardwareInstance& remote_instance);

    ControlCommands processSensorData(const SensorData& sensor_data,
                                      AutopilotMode mode);

    ControlCommands processSensorData(const SensorData& sensor_data,
                                      AutopilotMode mode,
                                      uint64_t input_sequence);
    ControlCommands processSensorData(const SensorData& sensor_data,
                                      AutopilotMode mode,
                                      const FMSGuidanceTargets& guidance,
                                      uint64_t input_sequence);
    void setTargets(Feet altitude, Degrees heading, double vertical_speed);

    bool getLastSensorData(SensorData& sensor_data,
                           uint64_t& input_sequence) const;

    CrossChannelData getCrossChannelData(TimePoint deadline = TimePoint::max()) const;

    void reportHardwareFault();
    
    /**
     * @brief Get hardware configuration
     * @return Hardware configuration
     */
    const FCCHardwareConfig& getConfig() const { return config_; }

private:
    friend class MultiFCCHardwareArchitecture;
    // The coordinator keeps this lock from submission through collection.
    // Hardware runs on a separate worker which never takes the instance lock.
    using PendingRequest = std::unique_lock<std::mutex>;
    PendingRequest beginPhysicalControl(const SensorData& input, AutopilotMode mode,
                                        const FMSGuidanceTargets& guidance, uint64_t sequence,
                                        const SensorData* publication, bool update_targets,
                                        TimePoint processor_deadline);
    ControlCommands finishPhysicalControl(PendingRequest pending, const SensorData& input,
                                          AutopilotMode mode, const FMSGuidanceTargets& guidance,
                                          uint64_t sequence);
    PendingRequest beginPhysicalTargets(Feet altitude, Degrees heading, double vertical_speed,
                                        TimePoint processor_deadline);
    bool finishPhysicalTargets(PendingRequest pending);
    bool applyTargets(Feet altitude, Degrees heading, double vertical_speed, TimePoint deadline);
    ControlCommands processChannelInput(const SensorData& channel_data,
                                        AutopilotMode mode,
                                        const FMSGuidanceTargets& guidance,
                                        uint64_t input_sequence,
                                        const SensorData* publication,
                                        TimePoint deadline = TimePoint::max());

    /**
     * @brief Monitor hardware health
     */
    void monitorHardwareHealth();
    
    /**
     * @brief Check power supply health
     * @return Power status
     */
    PowerStatus checkPowerSupply();
    
    /**
     * @brief Check processor health
     * @return true if processor is healthy
     */
    bool checkProcessor();
    
    /**
     * @brief Check I/O interfaces
     * @return true if I/O interfaces are healthy
     */
    bool checkIOInterfaces();
    
    /**
     * @brief Monitor thermal conditions
     */
    void monitorThermalConditions();
    void checkForConfirmedHardwareFault();
    StatusCode stopInternal(bool intentional_shutdown);

    // Hardware configuration
    FCCHardwareConfig config_;
    
    // Embedded FCC software instance
    std::shared_ptr<FlightControlComputer> fcc_;
    std::unique_ptr<FCCChannel> control_channel_;
    std::unique_ptr<FCCProcessorExecution> processor_execution_;
    std::unique_ptr<FCCProcessorSupervisor> processor_supervisor_;
    
    // Hardware status
    std::atomic<HardwareStatus> hardware_status_;
    std::atomic<PowerStatus> power_status_;
    std::atomic<double> processor_utilization_;
    std::atomic<double> temperature_c_;
    std::atomic<bool> hardware_healthy_;
    std::atomic<TimePoint> hardware_fault_time_{TimePoint{}};
    std::atomic<TimePoint> last_hardware_observation_{TimePoint{}};
    static constexpr auto health_interval = std::chrono::milliseconds(100);
    bool hardwareObservationExpired() const;
    
    // Hardware monitoring thread
    std::mutex lifecycle_mutex_;
    std::condition_variable monitor_wakeup_;
    std::unique_ptr<std::thread> monitor_thread_;
    std::atomic<bool> monitoring_;
    std::atomic<bool> initialized_;
    std::atomic<bool> started_;
    bool require_physical_hardware_ = false;
    StatusCode actuator_manager_injection_status_ = StatusCode::OK;
    uint64_t input_sequence_ = 0;
    SensorData last_sensor_data_;
    ControlCommands last_commands_;
    CrossChannelData last_cross_channel_data_;
    bool has_input_snapshot_ = false;
    
    // Cross-channel communication
    std::shared_ptr<CrossChannelDataLink> cross_channel_link_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

/**
 * @brief Multi-FCC Hardware Architecture
 * 
 * Implements multiple physically separated FCC hardware instances
 * with independent processors, power supplies, and cross-channel
 * communication links as per DO-178C DAL A requirements.
 * 
 * DAL: A (catastrophic failure condition)
 */
class MultiFCCHardwareArchitecture {
public:
    /**
     * @brief Constructor
     * @param num_instances Number of FCC hardware instances (typically 3 for triplex)
     */
    explicit MultiFCCHardwareArchitecture(
        int num_instances = 3,
        FCCHardwareExecutionMode execution_mode =
            FCCHardwareExecutionMode::PHYSICAL);
    
    ~MultiFCCHardwareArchitecture();
    
    // Check the entire set before registering providers or starting a processor.
    static StatusCode validateChannelConfigurations(
        const std::vector<FCCHardwareConfig>& configs, FCCHardwareExecutionMode mode);

    /**
     * @brief Initialize all FCC hardware instances
     * @param configs Hardware configurations for each instance
     * @return Status code
     */
    StatusCode initialize(const std::vector<FCCHardwareConfig>& configs);
    
    /**
     * @brief Start all FCC hardware instances
     * @return Status code
     */
    StatusCode startAll();
    
    /**
     * @brief Stop all FCC hardware instances
     * @return Status code
     */
    StatusCode stopAll();
    
    /**
     * @brief Process sensor data across all FCC instances
     * @param sensor_data Input sensor data
     * @param mode Autopilot mode
     * @return Voted control commands
     */
    ControlCommands process(const SensorData& sensor_data, AutopilotMode mode);

    ControlCommands process(const std::vector<SensorData>& channel_sensor_data,
                            AutopilotMode mode);
    ControlCommands process(const std::vector<SensorData>& channel_sensor_data,
                            AutopilotMode mode,
                            const FMSGuidanceTargets& guidance);
    void setTargets(Feet altitude, Degrees heading, double vertical_speed);
    
    /**
     * @brief Get a specific FCC hardware instance
     * @param instance_id Instance ID
     * @return Pointer to FCC hardware instance
     */
    std::shared_ptr<FCCHardwareInstance> getInstance(
        int instance_id, TimePoint deadline = TimePoint::max());
    
    /**
     * @brief Get all healthy FCC instances
     * @return Vector of healthy FCC instances
     */
    std::vector<std::shared_ptr<FCCHardwareInstance>> getHealthyInstances();
    
    /**
     * @brief Get the number of healthy instances
     * @return Number of healthy FCC instances
     */
    int getHealthyInstanceCount() const;

    uint32_t getHealthyChannelMask() const;

    std::array<TimePoint, 2> getDuplexFailureTimes(TimePoint deadline = TimePoint::max());
    
    /**
     * @brief Check if the system meets minimum redundancy requirements
     * @return true if at least 2 FCC instances are healthy
     */
    bool meetsRedundancyRequirements() const;

    bool isPhysicalRedundancyEstablished() const {
        return physical_redundancy_established_.load();
    }
    
    /**
     * @brief Perform cross-channel data exchange
     * @return Status code
     */
    StatusCode performCrossChannelDataExchange();
    
    /**
     * @brief Synchronize all FCC instances
     * @return Status code
     */
    StatusCode synchronizeAllInstances();
    
    /**
     * @brief Get physical channel separation manager
     * @return Pointer to channel separation manager
     */
    std::shared_ptr<PhysicalChannelSeparation> getChannelSeparation() { 
        return channel_separation_; 
    }
    
    /**
     * @brief Get channel synchronization manager
     * @return Pointer to synchronization manager
     */
    std::shared_ptr<ChannelSynchronization> getChannelSync() { 
        return channel_sync_; 
    }
    
    /**
     * @brief Generate timing certification evidence
     * @return Pointer to certification evidence
     */
    std::shared_ptr<TimingCertificationEvidence> generateCertificationEvidence();
    
    /**
     * @brief Run comprehensive system test
     * @return true if all tests pass
     */
    bool runSystemTest();

private:
    friend class FlightControlComputer;
    FCCChannelVote processChannelInputs(const std::vector<SensorData>& channel_data,
                                       AutopilotMode mode,
                                       const FMSGuidanceTargets& guidance,
                                       const SensorData* publication,
                                       uint32_t allowed_channels,
                                       TimePoint deadline = TimePoint::max());
    bool setTargetsUnlocked(Feet altitude, Degrees heading, double vertical_speed,
                            TimePoint deadline = TimePoint::max());

    /**
     * @brief Perform voting on control commands from all instances
     * @param commands Commands from each instance
     * @return Voted control commands
     */
    ControlCommands performVoting(const std::vector<ControlCommands>& commands,
                                  const std::vector<int>& channel_ids,
                                  uint32_t& contributors);
    
    /**
     * @brief Detect and isolate faulty instances
     * @param commands Commands from each instance
     */
    void detectAndIsolateFaults(const std::vector<ControlCommands>& commands,
                                const std::vector<int>& channel_ids);
    
    /**
     * @brief Check for Byzantine failures
     * @param commands Commands from each instance
     * @return true if Byzantine failure detected
     */
    bool detectByzantineFailure(const std::vector<ControlCommands>& commands);
    
    /**
     * @brief Validate hardware diversity requirements
     * @return true if hardware diversity is adequate
     */
    bool validateHardwareDiversity();

    StatusCode performCrossChannelDataExchangeUnlocked(
        const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy_instances,
        std::vector<int>* verified_channel_ids = nullptr,
        std::vector<CrossChannelData>* verified_channel_data = nullptr,
        TimePoint deadline = TimePoint::max());

    StatusCode synchronizeAllInstancesUnlocked(
        const std::vector<std::shared_ptr<FCCHardwareInstance>>& healthy_instances,
        TimePoint deadline = TimePoint::max());
    StatusCode shutDownChannels();

    enum class RunState { UNINITIALIZED, READY, STARTING, ACTIVE, STOPPING, STOPPED };
    RunState run_state_ = RunState::UNINITIALIZED;

    // FCC hardware instances
    std::vector<std::shared_ptr<FCCHardwareInstance>> fcc_instances_;
    int num_instances_;
    FCCHardwareExecutionMode execution_mode_;
    
    // Physical separation and synchronization
    std::shared_ptr<PhysicalChannelSeparation> channel_separation_;
    std::shared_ptr<ChannelSynchronization> channel_sync_;
    
    // Certification evidence generation
    std::shared_ptr<TimingCertificationEvidence> cert_evidence_;
    
    // System status
    std::atomic<bool> system_healthy_;
    std::atomic<uint32_t> usable_channel_mask_{0};
    std::atomic<bool> physical_redundancy_established_{false};
    uint64_t input_sequence_ = 0;
    
    // Voting and fault detection
    std::unique_ptr<class ByzantineFaultTolerantVoter> voter_;

    // The architecture lock protects these buffers for the duration of a vote.
    struct VoteWorkspace {
        std::vector<ControlCommands> commands;
        std::vector<int> healthy_ids;
        std::vector<std::shared_ptr<FCCHardwareInstance>> healthy_instances;
        std::vector<int> exchanged_ids;
        std::vector<CrossChannelData> exchanged_data;
        std::vector<CrossChannelData> sent_data;
        std::vector<ControlCommands> vote_commands;
        std::vector<int> vote_ids;
    } workspace_;

    // The local control law can corroborate one response but cannot issue a vote.
    std::unique_ptr<FCCChannel> command_reference_channel_;
    bool command_reference_stream_trustworthy_ = false;
    bool disagreement_alert_latched_ = false;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.5", "Multi-FCC Hardware Architecture");
AP_REQUIREMENT_TRACE("FCC-1.3.6", "Physical Channel Separation");
AP_REQUIREMENT_TRACE("FCC-1.3.7", "Independent Power Supplies and Processors");
AP_REQUIREMENT_TRACE("FCC-1.3.8", "Cross-Channel Data Links");
AP_REQUIREMENT_TRACE("FCC-1.3.9", "Channel Synchronization");
AP_REQUIREMENT_TRACE("FCC-1.3.10", "Timing Certification Evidence");

#endif // MULTI_FCC_HARDWARE_ARCHITECTURE_H
