#ifndef CHANNEL_SYNCHRONIZATION_H
#define CHANNEL_SYNCHRONIZATION_H

#include "ap_types.h"
#include "certification.h"
#include <chrono>
#include <atomic>
#include <vector>
#include <map>
#include <memory>
#include <thread>
#include <mutex>
#include <condition_variable>

namespace ap {

/**
 * @brief Synchronization method types
 */
enum class SyncMethod {
    HARDWARE_CLOCK,      // Hardware clock synchronization
    SOFTWARE_PTP,        // Precision Time Protocol
    DISTRIBUTED_ALGO,    // Distributed synchronization algorithm
    MASTER_SLAVE,        // Master-slave synchronization
    DEMOCRATIC           // Democratic voting synchronization
};

/**
 * @brief Synchronization state
 */
enum class SyncState {
    NOT_SYNCHRONIZED,
    SYNCHRONIZING,
    SYNCHRONIZED,
    SYNC_LOST,
    SYNC_ERROR
};

/**
 * @brief Channel synchronization data
 */
struct ChannelSyncData {
    int channel_id;
    std::chrono::steady_clock::time_point local_time;
    std::chrono::steady_clock::time_point global_time;
    uint64_t frame_counter;
    uint32_t cycle_counter;
    double clock_drift_ppm;
    double phase_offset_us;
    SyncState sync_state;
};

/**
 * @brief Synchronization quality metrics
 */
struct SyncQualityMetrics {
    double max_skew_us;
    double avg_skew_us;
    double jitter_us;
    double drift_rate_ppm;
    uint64_t sync_losses;
    uint64_t sync_recoveries;
    std::chrono::steady_clock::time_point last_sync_loss;
    double sync_confidence;  // 0.0 to 1.0
};

/**
 * @brief Time synchronization configuration
 */
struct TimeSyncConfig {
    SyncMethod sync_method;
    double sync_period_ms;
    double max_allowed_skew_us;
    double sync_timeout_ms;
    bool enable_drift_compensation;
    bool enable_outlier_rejection;
    int min_channels_for_sync;
};

/**
 * @brief Frame synchronization data
 */
struct FrameSyncData {
    uint64_t major_frame_number;
    uint32_t minor_frame_number;
    Milliseconds frame_duration;
    std::chrono::steady_clock::time_point frame_start_time;
    bool frame_synchronized;
};

/**
 * @brief Channel Synchronization Manager
 * 
 * Provides precise time synchronization between redundant FCC channels
 * to ensure coordinated operation and consistent voting.
 * 
 * DAL: A (catastrophic failure condition)
 */
class ChannelSynchronization {
public:
    /**
     * @brief Constructor
     * @param num_channels Number of channels to synchronize
     * @param config Time synchronization configuration
     */
    ChannelSynchronization(int num_channels, const TimeSyncConfig& config);
    
    ~ChannelSynchronization();
    
    /**
     * @brief Initialize synchronization
     * @return Status code
     */
    StatusCode initialize();
    
    /**
     * @brief Start synchronization process
     * @return Status code
     */
    StatusCode startSync();
    
    /**
     * @brief Stop synchronization process
     * @return Status code
     */
    StatusCode stopSync();

    bool isActive() const noexcept {
        return sync_active_.load(std::memory_order_acquire);
    }
    
    /**
     * @brief Update channel synchronization data
     * @param sync_data Synchronization data from a channel
     * @return Status code
     */
    StatusCode updateChannelSync(const ChannelSyncData& sync_data,
                                 TimePoint deadline = TimePoint::max());
    
    /**
     * @brief Get synchronized global time
     * @return Synchronized global time
     */
    std::chrono::steady_clock::time_point getSynchronizedTime() const;
    
    /**
     * @brief Get channel time offset
     * @param channel_id Channel ID
     * @return Time offset in microseconds
     */
    double getChannelTimeOffset(int channel_id) const;
    
    /**
     * @brief Check if channels are synchronized
     * @return true if all channels are synchronized
     */
    bool areChannelsSynchronized() const;
    
    /**
     * @brief Get synchronization state for a channel
     * @param channel_id Channel ID
     * @return Synchronization state
     */
    SyncState getChannelSyncState(int channel_id) const;
    
    /**
     * @brief Get synchronization quality metrics
     * @return Synchronization quality metrics
     */
    SyncQualityMetrics getSyncQualityMetrics() const;
    
    /**
     * @brief Force resynchronization
     * @return Status code
     */
    StatusCode forceResync();
    
    /**
     * @brief Adjust channel clock
     * @param channel_id Channel ID
     * @param adjustment_us Clock adjustment in microseconds
     * @return Status code
     */
    StatusCode adjustChannelClock(int channel_id, double adjustment_us);
    
    /**
     * @brief Get frame synchronization data
     * @return Current frame synchronization data
     */
    FrameSyncData getFrameSyncData() const;
    
    /**
     * @brief Synchronize to next major frame
     * @return Status code
     */
    StatusCode syncToNextMajorFrame();
    
    /**
     * @brief Check if within synchronization tolerance
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return true if channels are within sync tolerance
     */
    bool isWithinSyncTolerance(int channel_a, int channel_b) const;
    
    /**
     * @brief Set master channel for master-slave sync
     * @param channel_id Master channel ID
     * @return Status code
     */
    StatusCode setMasterChannel(int channel_id);
    
    /**
     * @brief Run synchronization test
     * @return true if test passes
     */
    bool runSyncTest();

private:
    /**
     * @brief Synchronization thread function
     */
    void syncThreadFunction();
    
    /**
     * @brief Perform hardware clock synchronization
     */
    void performHardwareClockSync();
    
    /**
     * @brief Perform software PTP synchronization
     */
    void performSoftwarePTPSync();
    
    /**
     * @brief Perform distributed synchronization algorithm
     */
    void performDistributedSync();
    
    /**
     * @brief Perform master-slave synchronization
     */
    void performMasterSlaveSync();
    
    /**
     * @brief Perform democratic voting synchronization
     */
    void performDemocraticSync();
    
    /**
     * @brief Calculate time skew between channels
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return Time skew in microseconds
     */
    double calculateTimeSkew(int channel_a, int channel_b) const;
    
    /**
     * @brief Detect and compensate for clock drift
     * @param channel_id Channel ID
     */
    void compensateClockDrift(int channel_id);
    
    /**
     * @brief Reject outlier time measurements
     * @param measurements Time measurements
     * @return Filtered measurements
     */
    std::vector<double> rejectOutliers(const std::vector<double>& measurements);
    
    /**
     * @brief Update synchronization quality metrics
     */
    void updateSyncQualityMetrics();
    
    /**
     * @brief Check for synchronization loss
     * @param channel_id Channel ID
     * @return true if sync is lost
     */
    bool checkSyncLoss(int channel_id);
    
    /**
     * @brief Recover from synchronization loss
     * @param channel_id Channel ID
     */
    void recoverFromSyncLoss(int channel_id);
    
    /**
     * @brief Calculate global synchronized time
     * @return Global synchronized time
     */
    TimePoint calculateGlobalTime();

    // Number of channels
    int num_channels_;
    
    // Synchronization configuration
    TimeSyncConfig config_;
    
    // Channel synchronization data
    std::map<int, ChannelSyncData> channel_sync_data_;
    std::vector<TimePoint> synchronized_times_;
    
    // Synchronization state
    std::atomic<bool> initialized_;
    std::atomic<bool> sync_active_;
    std::atomic<SyncState> global_sync_state_;
    
    // Master channel (for master-slave sync)
    int master_channel_id_;
    
    // Frame synchronization
    FrameSyncData frame_sync_data_;
    
    // Quality metrics
    SyncQualityMetrics sync_quality_;
    
    // Synchronization thread
    std::unique_ptr<std::thread> sync_thread_;
    
    // Time references
    std::chrono::steady_clock::time_point sync_epoch_;
    std::atomic<std::chrono::steady_clock::time_point> global_time_;
    
    // Clock drift compensation
    std::map<int, double> drift_rates_;
    std::map<int, std::chrono::steady_clock::time_point> last_drift_update_;
    
    // Synchronization
    mutable std::mutex mutex_;
    std::condition_variable sync_cv_;
};

/**
 * @brief State synchronization manager
 * 
 * Synchronizes internal states (integrators, filters, etc.) between channels
 * to ensure consistent operation after failover.
 * 
 * DAL: A (catastrophic failure condition)
 */
class StateSynchronization {
public:
    /**
     * @brief Constructor
     * @param num_channels Number of channels
     */
    explicit StateSynchronization(int num_channels);
    
    ~StateSynchronization() = default;
    
    /**
     * @brief Register state variable for synchronization
     * @param name State variable name
     * @param size Size in bytes
     * @return Status code
     */
    StatusCode registerStateVariable(const std::string& name, size_t size);
    
    /**
     * @brief Update state variable
     * @param channel_id Channel ID
     * @param name State variable name
     * @param data State data
     * @param size Data size
     * @return Status code
     */
    StatusCode updateState(int channel_id, const std::string& name, 
                         const void* data, size_t size);
    
    /**
     * @brief Get synchronized state
     * @param name State variable name
     * @param data Output data buffer
     * @param size Buffer size
     * @return Status code
     */
    StatusCode getSynchronizedState(const std::string& name, 
                                  void* data, size_t size);
    
    /**
     * @brief Synchronize states between channels
     * @param source_channel Source channel ID
     * @param target_channel Target channel ID
     * @return Status code
     */
    StatusCode synchronizeStates(int source_channel, int target_channel);
    
    /**
     * @brief Check if states are synchronized
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return true if states are synchronized
     */
    bool areStatesSynchronized(int channel_a, int channel_b) const;
    
    /**
     * @brief Get state divergence metric
     * @param channel_a First channel ID
     * @param channel_b Second channel ID
     * @return Divergence metric (0.0 = identical, 1.0 = maximum divergence)
     */
    double getStateDivergence(int channel_a, int channel_b) const;

private:
    /**
     * @brief State variable information
     */
    struct StateVariable {
        std::string name;
        size_t size;
        std::map<int, std::vector<uint8_t>> channel_data;
    };
    
    // Number of channels
    int num_channels_;
    
    // Registered state variables
    std::map<std::string, StateVariable> state_variables_;
    
    // Synchronization
    mutable std::mutex mutex_;
};

} // namespace ap

// Requirement traceability for DO-178C compliance
AP_REQUIREMENT_TRACE("FCC-1.3.21", "Channel Synchronization Mechanism");
AP_REQUIREMENT_TRACE("FCC-1.3.22", "Time Synchronization");
AP_REQUIREMENT_TRACE("FCC-1.3.23", "State Synchronization");
AP_REQUIREMENT_TRACE("FCC-1.3.24", "Frame Synchronization");
AP_REQUIREMENT_TRACE("FCC-1.3.25", "Drift Compensation");

#endif // CHANNEL_SYNCHRONIZATION_H
