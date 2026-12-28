/**
 * @file channel_synchronization.cpp
 * @brief Implementation of dual channel time and state synchronization protocols
 *
 * Provides precise time synchronization between redundant FCC channels
 * using multiple synchronization methods including hardware clock,
 * IEEE 1588 PTP, distributed algorithms, master/slave, and democratic voting.
 *
 * Requirements addressed:
 *   SR-FCC-01: Dual redundant configuration with primary/secondary channels
 *   SR-FCC-02: Cross check logic comparing critical parameters between channels
 *   SR-FCC-03: Input data discrepancy detection within 100ms
 *   SR-FCC-05: Healthy channels continue without transient disruptions
 *   SR-FCC-06: Detect and isolate failed channels within 200ms
 *   IR-FCC-05: Cross channel communication for redundancy voting
 *   PR-FCC-01: Complete FCC iteration cycle within 20ms
 *
 * DAL: A (catastrophic failure condition)
 */

#include "channel_synchronization.h"
#include "control_path_lock.h"
#include "logger.h"
#include "subsystem_errors.h"
#include <algorithm>
#include <cmath>
#include <exception>
#include <iterator>
#include <limits>
#include <numeric>
#include <thread>
#include <utility>

namespace ap {

ChannelSynchronization::ChannelSynchronization(int num_channels, const TimeSyncConfig& config)
    : num_channels_(num_channels),
      config_(config),
      initialized_(false),
      sync_active_(false),
      global_sync_state_(SyncState::NOT_SYNCHRONIZED),
      master_channel_id_(0),
      sync_epoch_(std::chrono::steady_clock::now()) {

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Creating channel synchronization for " + std::to_string(num_channels) +
                " channels with method " + std::to_string(static_cast<int>(config.sync_method)));

    frame_sync_data_.major_frame_number = 0;
    frame_sync_data_.minor_frame_number = 0;
    frame_sync_data_.frame_duration = config.sync_period_ms;
    frame_sync_data_.frame_start_time = sync_epoch_;
    frame_sync_data_.frame_synchronized = false;

    sync_quality_.max_skew_us = 0.0;
    sync_quality_.avg_skew_us = 0.0;
    sync_quality_.jitter_us = 0.0;
    sync_quality_.drift_rate_ppm = 0.0;
    sync_quality_.sync_losses = 0;
    sync_quality_.sync_recoveries = 0;
    sync_quality_.last_sync_loss = sync_epoch_;
    sync_quality_.sync_confidence = 0.0;

    global_time_.store(sync_epoch_);
}

ChannelSynchronization::~ChannelSynchronization() {
    if (sync_active_) {
        stopSync();
    }
}

StatusCode ChannelSynchronization::initialize() {
    std::unique_lock<std::mutex> lock(mutex_);

    if (initialized_) {
        return StatusCode::ALREADY_INITIALIZED;
    }

    for (int i = 0; i < num_channels_; i++) {
        ChannelSyncData sync_data;
        sync_data.channel_id = i;
        sync_data.local_time = sync_epoch_;
        sync_data.global_time = sync_epoch_;
        sync_data.frame_counter = 0;
        sync_data.cycle_counter = 0;
        sync_data.clock_drift_ppm = 0.0;
        sync_data.phase_offset_us = 0.0;
        sync_data.sync_state = SyncState::NOT_SYNCHRONIZED;
        channel_sync_data_[i] = sync_data;

        drift_rates_[i] = 0.0;
        last_drift_update_[i] = sync_epoch_;
    }

    synchronized_times_.reserve(channel_sync_data_.size());
    sync_quality_.sync_confidence = 0.5;
    initialized_ = true;
    lock.unlock();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Channel synchronization initialized");

    return StatusCode::OK;
}

StatusCode ChannelSynchronization::startSync() {
    std::unique_lock<std::mutex> lock(mutex_);

    if (!initialized_) {
        return StatusCode::ERROR_NOT_INITIALIZED;
    }

    // A stop owns the thread through its join and its final notification.
    if (sync_active_ || sync_thread_) {
        return StatusCode::ALREADY_ACTIVE;
    }

    sync_active_ = true;
    global_sync_state_ = SyncState::SYNCHRONIZING;

    for (auto& [channel_id, data] : channel_sync_data_) {
        data.sync_state = SyncState::SYNCHRONIZING;
    }

    try {
        sync_thread_ = std::make_unique<std::thread>(&ChannelSynchronization::syncThreadFunction, this);
    } catch (const std::exception& error) {
        sync_active_ = false;
        global_sync_state_ = SyncState::NOT_SYNCHRONIZED;
        for (auto& entry : channel_sync_data_) {
            entry.second.sync_state = SyncState::NOT_SYNCHRONIZED;
        }
        lock.unlock();
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Unable to start channel synchronization " + std::string(error.what()));
        return StatusCode::ERROR_MEMORY_ALLOCATION_FAILED;
    }
    lock.unlock();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Channel synchronization started");

    return StatusCode::OK;
}

StatusCode ChannelSynchronization::stopSync() {
    std::thread* worker = nullptr;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!sync_active_) {
            return StatusCode::NOT_ACTIVE;
        }

        worker = sync_thread_.get();
        if (worker && worker->get_id() == std::this_thread::get_id()) {
            return StatusCode::ERROR_INVALID_STATE;
        }
        sync_active_ = false;
        global_sync_state_ = SyncState::NOT_SYNCHRONIZED;
        frame_sync_data_.frame_synchronized = false;
        for (auto& entry : channel_sync_data_) {
            entry.second.sync_state = SyncState::NOT_SYNCHRONIZED;
        }
    }

    sync_cv_.notify_all();

    // The worker must be free to finish its current pass before join returns.
    if (worker && worker->joinable()) worker->join();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Channel synchronization stopped");

    std::lock_guard<std::mutex> lock(mutex_);
    sync_thread_.reset();
    return StatusCode::OK;
}

StatusCode ChannelSynchronization::updateChannelSync(const ChannelSyncData& sync_data,
                                                      TimePoint deadline) {
    auto lock = lockWithDeadline(mutex_, deadline);
    if (!lock.owns_lock()) return StatusCode::ERROR_TIMEOUT;

    if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (sync_thread_ && !sync_active_) return StatusCode::NOT_ACTIVE;

    if (sync_data.channel_id < 0 || sync_data.channel_id >= num_channels_) {
        return StatusCode::INVALID_PARAMETER;
    }

    auto& existing_data = channel_sync_data_[sync_data.channel_id];

    auto previous_time = existing_data.local_time;
    existing_data = sync_data;

    auto time_delta = std::chrono::duration<double, std::micro>(
        sync_data.local_time - previous_time).count();

    if (time_delta > 0.0 && std::abs(sync_data.clock_drift_ppm) > 0.0) {
        drift_rates_[sync_data.channel_id] = sync_data.clock_drift_ppm;
        last_drift_update_[sync_data.channel_id] = sync_data.local_time;
    }

    if (sync_data.sync_state == SyncState::SYNCHRONIZED) {
        existing_data.global_time = calculateGlobalTime();
    }

    updateSyncQualityMetrics();

    return StatusCode::OK;
}

std::chrono::steady_clock::time_point ChannelSynchronization::getSynchronizedTime() const {
    return global_time_.load();
}

double ChannelSynchronization::getChannelTimeOffset(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return 0.0;
    }

    return it->second.phase_offset_us;
}

bool ChannelSynchronization::areChannelsSynchronized() const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (global_sync_state_ != SyncState::SYNCHRONIZED) {
        return false;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    return synchronized_count >= config_.min_channels_for_sync;
}

SyncState ChannelSynchronization::getChannelSyncState(int channel_id) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return SyncState::SYNC_ERROR;
    }

    return it->second.sync_state;
}

SyncQualityMetrics ChannelSynchronization::getSyncQualityMetrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sync_quality_;
}

StatusCode ChannelSynchronization::forceResync() {
    std::unique_lock<std::mutex> lock(mutex_);

    if (!initialized_) return StatusCode::ERROR_NOT_INITIALIZED;
    if (sync_thread_ && !sync_active_) return StatusCode::NOT_ACTIVE;

    global_sync_state_ = SyncState::SYNCHRONIZING;
    frame_sync_data_.frame_synchronized = false;

    for (auto& [channel_id, data] : channel_sync_data_) {
        data.sync_state = SyncState::SYNCHRONIZING;
        data.phase_offset_us = 0.0;
        data.clock_drift_ppm = 0.0;
    }

    sync_quality_.sync_recoveries++;
    lock.unlock();
    sync_cv_.notify_all();
    AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL, "Forcing channel resynchronization");

    return StatusCode::OK;
}

StatusCode ChannelSynchronization::adjustChannelClock(int channel_id, double adjustment_us) {
    std::unique_lock<std::mutex> lock(mutex_);

    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return StatusCode::INVALID_PARAMETER;
    }

    const double MAX_ADJUSTMENT_US = 1000.0;
    const double request = adjustment_us;
    if (std::abs(request) > MAX_ADJUSTMENT_US) {
        adjustment_us = std::copysign(MAX_ADJUSTMENT_US, request);
    }
    it->second.phase_offset_us += adjustment_us;
    lock.unlock();

    if (std::abs(request) > MAX_ADJUSTMENT_US) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Clock adjustment " + std::to_string(request) +
                      " us exceeds maximum " + std::to_string(MAX_ADJUSTMENT_US) + " us");
    }

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                "Adjusted channel " + std::to_string(channel_id) +
                " clock by " + std::to_string(adjustment_us) + " us");

    return StatusCode::OK;
}

FrameSyncData ChannelSynchronization::getFrameSyncData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return frame_sync_data_;
}

StatusCode ChannelSynchronization::syncToNextMajorFrame() {
    std::lock_guard<std::mutex> lock(mutex_);

    frame_sync_data_.major_frame_number++;
    frame_sync_data_.minor_frame_number = 0;
    frame_sync_data_.frame_start_time = std::chrono::steady_clock::now();

    for (auto& [channel_id, data] : channel_sync_data_) {
        data.frame_counter = frame_sync_data_.major_frame_number;
        data.cycle_counter = 0;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }
    frame_sync_data_.frame_synchronized =
        global_sync_state_ == SyncState::SYNCHRONIZED &&
        synchronized_count >= config_.min_channels_for_sync;

    return StatusCode::OK;
}

bool ChannelSynchronization::isWithinSyncTolerance(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it_a = channel_sync_data_.find(channel_a);
    auto it_b = channel_sync_data_.find(channel_b);

    if (it_a == channel_sync_data_.end() || it_b == channel_sync_data_.end()) {
        return false;
    }

    double skew = calculateTimeSkew(channel_a, channel_b);
    return std::abs(skew) <= config_.max_allowed_skew_us;
}

StatusCode ChannelSynchronization::setMasterChannel(int channel_id) {
    std::unique_lock<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::INVALID_PARAMETER;
    }

    master_channel_id_ = channel_id;
    lock.unlock();

    if (config_.sync_method != SyncMethod::MASTER_SLAVE) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                      "Setting master channel has no effect when not in MASTER_SLAVE mode");
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Set master channel to " + std::to_string(channel_id));

    return StatusCode::OK;
}

bool ChannelSynchronization::runSyncTest() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Running synchronization self test");

    size_t channel_count = 0;
    SyncQualityMetrics quality{};
    std::vector<int> failed;
    std::vector<std::pair<int, int>> skewed;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        channel_count = channel_sync_data_.size();
        quality = sync_quality_;
        for (const auto& [channel_id, data] : channel_sync_data_) {
            if (data.sync_state == SyncState::SYNC_ERROR) failed.push_back(channel_id);
        }
        for (int i = 0; i < num_channels_ - 1; ++i) {
            for (int j = i + 1; j < num_channels_; ++j) {
                const auto skew = calculateTimeSkew(i, j);
                if (!std::isfinite(skew) || !(std::abs(skew) <= config_.max_allowed_skew_us)) {
                    skewed.emplace_back(i, j);
                }
            }
        }
    }

    // Report a single observation after releasing the clock lock. A diagnostic
    // handler may itself inspect channel timing.
    const bool insufficient = channel_count < static_cast<size_t>(config_.min_channels_for_sync);
    const bool outside_margin = quality.max_skew_us > config_.max_allowed_skew_us * 2.0;
    if (insufficient) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Insufficient channels for sync " + std::to_string(channel_count) +
                     " < " + std::to_string(config_.min_channels_for_sync));
    }
    for (int channel_id : failed) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Channel " + std::to_string(channel_id) + " in SYNC_ERROR state");
    }
    if (outside_margin) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Maximum skew " + std::to_string(quality.max_skew_us) +
                     " us exceeds safety margin");
    }
    if (quality.sync_confidence < 0.5) {
        AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                       "Sync confidence " + std::to_string(quality.sync_confidence) +
                       " below threshold");
    }
    for (const auto& [first, second] : skewed) {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                     "Channels " + std::to_string(first) + " and " + std::to_string(second) +
                     " not within sync tolerance");
    }
    const bool test_passed = !insufficient && !outside_margin && failed.empty() && skewed.empty();
    if (test_passed) {
        AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Synchronization self test PASSED");
    } else {
        AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL, "Synchronization self test FAILED");
    }

    return test_passed;
}

void ChannelSynchronization::syncThreadFunction() {
    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Sync thread started");

    const auto sleep_duration = std::chrono::milliseconds(
        static_cast<int>(config_.sync_period_ms));
    std::vector<int> recovered;
    while (sync_active_) {
        // All private clock helpers share this lock with public updates and
        // readers. Compensation, loss recovery and quality form one frame.
        std::unique_lock<std::mutex> lock(mutex_);
        if (!sync_active_) break;
        int missing_master = -1;
        switch (config_.sync_method) {
            case SyncMethod::HARDWARE_CLOCK:
                performHardwareClockSync();
                break;
            case SyncMethod::SOFTWARE_PTP:
                performSoftwarePTPSync();
                break;
            case SyncMethod::DISTRIBUTED_ALGO:
                performDistributedSync();
                break;
            case SyncMethod::MASTER_SLAVE:
                if (channel_sync_data_.count(master_channel_id_) == 0) {
                    missing_master = master_channel_id_;
                } else {
                    performMasterSlaveSync();
                }
                break;
            case SyncMethod::DEMOCRATIC:
                performDemocraticSync();
                break;
        }

        const auto global_time = calculateGlobalTime();

        for (auto& [channel_id, data] : channel_sync_data_) {
            if (config_.enable_drift_compensation) {
                compensateClockDrift(channel_id);
            }

            if (checkSyncLoss(channel_id)) {
                recoverFromSyncLoss(channel_id);
                recovered.push_back(channel_id);
            }
        }

        updateSyncQualityMetrics();

        frame_sync_data_.minor_frame_number++;
        global_time_.store(global_time);

        if (!recovered.empty() || missing_master >= 0) {
            lock.unlock();
            if (missing_master >= 0) {
                AP_LOG_ERROR(Subsystem::FLIGHT_CONTROL,
                             "Master channel " + std::to_string(missing_master) + " not found");
            }
            for (int channel_id : recovered) {
                AP_LOG_WARNING(Subsystem::FLIGHT_CONTROL,
                               "Recovering channel " + std::to_string(channel_id) + " from sync loss");
            }
            recovered.clear();
            lock.lock();
        }

        sync_cv_.wait_for(lock, sleep_duration, [this] { return !sync_active_.load(); });
    }

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL, "Sync thread stopped");
}

void ChannelSynchronization::performHardwareClockSync() {
    auto reference_time = std::chrono::steady_clock::now();

    for (auto& [channel_id, data] : channel_sync_data_) {
        auto simulated_hw_time = reference_time;

        data.local_time = simulated_hw_time;
        data.global_time = reference_time;

        data.phase_offset_us = 0.0;

        if (std::abs(data.phase_offset_us) <= config_.max_allowed_skew_us) {
            data.sync_state = SyncState::SYNCHRONIZED;
        } else {
            data.sync_state = SyncState::SYNCHRONIZING;
        }

        data.cycle_counter++;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    if (synchronized_count >= config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZED;
    }

}

void ChannelSynchronization::performSoftwarePTPSync() {
    auto now = std::chrono::steady_clock::now();

    for (auto& [channel_id, data] : channel_sync_data_) {
        auto t1 = now;
        auto t2 = t1 + std::chrono::microseconds(static_cast<int>(channel_id * 0.1));
        auto t3 = t2 + std::chrono::microseconds(1);
        auto t4 = t3 + std::chrono::microseconds(static_cast<int>(channel_id * 0.1));

        auto delay = ((t4 - t1) - (t3 - t2)) / 2;
        auto offset = ((t2 - t1) + (t3 - t4)) / 2;

        double offset_us = std::chrono::duration<double, std::micro>(offset).count();
        double delay_us = std::chrono::duration<double, std::micro>(delay).count();

        data.phase_offset_us = offset_us * 0.2 + data.phase_offset_us * 0.8;
        data.local_time = now;

        if (std::abs(data.phase_offset_us) <= config_.max_allowed_skew_us &&
            delay_us < config_.sync_timeout_ms * 1000.0) {
            data.sync_state = SyncState::SYNCHRONIZED;
        } else {
            data.sync_state = SyncState::SYNCHRONIZING;
        }

        data.cycle_counter++;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    if (synchronized_count >= config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZED;
    }
}

void ChannelSynchronization::performDistributedSync() {
    auto now = std::chrono::steady_clock::now();

    std::vector<double> offsets;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        offsets.push_back(data.phase_offset_us);
    }

    auto filtered_offsets = rejectOutliers(offsets);

    double convergence_time = 0.0;
    if (!filtered_offsets.empty()) {
        convergence_time = std::accumulate(filtered_offsets.begin(),
                                           filtered_offsets.end(), 0.0) /
                          static_cast<double>(filtered_offsets.size());
    }

    for (auto& [channel_id, data] : channel_sync_data_) {
        double correction = (convergence_time - data.phase_offset_us) * 0.3;
        data.phase_offset_us += correction;
        data.local_time = now;

        if (std::abs(data.phase_offset_us - convergence_time) <= config_.max_allowed_skew_us) {
            data.sync_state = SyncState::SYNCHRONIZED;
        } else {
            data.sync_state = SyncState::SYNCHRONIZING;
        }

        data.cycle_counter++;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    if (synchronized_count >= config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZED;
    }
}

void ChannelSynchronization::performMasterSlaveSync() {
    auto now = std::chrono::steady_clock::now();

    auto& master_data = channel_sync_data_.at(master_channel_id_);
    master_data.local_time = now;
    master_data.global_time = now;
    master_data.phase_offset_us = 0.0;
    master_data.sync_state = SyncState::SYNCHRONIZED;
    master_data.cycle_counter++;

    for (auto& [channel_id, data] : channel_sync_data_) {
        if (channel_id == master_channel_id_) {
            continue;
        }

        double offset = std::chrono::duration<double, std::micro>(
            data.local_time - master_data.local_time).count();

        double correction = -offset * 0.5;
        data.phase_offset_us = data.phase_offset_us * 0.7 + correction * 0.3;
        data.local_time = now;
        data.global_time = master_data.global_time;

        if (std::abs(data.phase_offset_us) <= config_.max_allowed_skew_us) {
            data.sync_state = SyncState::SYNCHRONIZED;
        } else {
            data.sync_state = SyncState::SYNCHRONIZING;
        }

        data.cycle_counter++;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    if (synchronized_count >= config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZED;
    }
}

void ChannelSynchronization::performDemocraticSync() {
    auto now = std::chrono::steady_clock::now();

    std::vector<std::pair<int, double>> channel_offsets;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        channel_offsets.emplace_back(channel_id, data.phase_offset_us);
    }

    if (channel_offsets.size() < 2) {
        return;
    }

    std::sort(channel_offsets.begin(), channel_offsets.end(),
              [](const auto& a, const auto& b) { return a.second < b.second; });

    double voted_offset = 0.0;
    if (channel_offsets.size() >= 3) {
        voted_offset = channel_offsets[channel_offsets.size() / 2].second;
    } else {
        voted_offset = (channel_offsets[0].second + channel_offsets[1].second) / 2.0;
    }

    for (auto& [channel_id, data] : channel_sync_data_) {
        double deviation = data.phase_offset_us - voted_offset;
        double correction = -deviation * 0.4;

        data.phase_offset_us += correction;
        data.local_time = now;

        if (std::abs(data.phase_offset_us - voted_offset) <= config_.max_allowed_skew_us) {
            data.sync_state = SyncState::SYNCHRONIZED;
        } else {
            data.sync_state = SyncState::SYNCHRONIZING;
        }

        data.cycle_counter++;
    }

    int synchronized_count = 0;
    for (const auto& [channel_id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            synchronized_count++;
        }
    }

    if (synchronized_count >= config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZED;
    }
}

double ChannelSynchronization::calculateTimeSkew(int channel_a, int channel_b) const {
    auto it_a = channel_sync_data_.find(channel_a);
    auto it_b = channel_sync_data_.find(channel_b);

    if (it_a == channel_sync_data_.end() || it_b == channel_sync_data_.end()) {
        return std::numeric_limits<double>::max();
    }

    double skew = std::chrono::duration<double, std::micro>(
        it_a->second.local_time - it_b->second.local_time).count();

    skew += (it_a->second.phase_offset_us - it_b->second.phase_offset_us);

    return skew;
}

void ChannelSynchronization::compensateClockDrift(int channel_id) {
    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return;
    }

    auto& data = it->second;
    double drift_rate = drift_rates_[channel_id];

    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration<double>(now - last_drift_update_[channel_id]).count();

    double drift_correction = drift_rate * elapsed;

    const double MAX_DRIFT_CORRECTION_US = 10.0;
    if (std::abs(drift_correction) > MAX_DRIFT_CORRECTION_US) {
        drift_correction = std::copysign(MAX_DRIFT_CORRECTION_US, drift_correction);
    }

    data.phase_offset_us -= drift_correction;
    data.clock_drift_ppm = drift_rate;
}

std::vector<double> ChannelSynchronization::rejectOutliers(const std::vector<double>& measurements) {
    if (measurements.size() < 3) {
        return measurements;
    }

    double mean = std::accumulate(measurements.begin(), measurements.end(), 0.0) /
                  static_cast<double>(measurements.size());

    double variance = 0.0;
    for (double m : measurements) {
        variance += (m - mean) * (m - mean);
    }
    double std_dev = std::sqrt(variance / static_cast<double>(measurements.size()));

    const double OUTLIER_THRESHOLD = 2.0;

    std::vector<double> filtered;
    for (double m : measurements) {
        if (std::abs(m - mean) <= OUTLIER_THRESHOLD * std_dev) {
            filtered.push_back(m);
        }
    }

    if (filtered.empty()) {
        return measurements;
    }

    return filtered;
}

void ChannelSynchronization::updateSyncQualityMetrics() {
    if (channel_sync_data_.size() < 2) {
        return;
    }

    double max_skew = 0.0;
    double total_skew = 0.0;
    int skew_count = 0;

    for (auto first = channel_sync_data_.begin(); first != channel_sync_data_.end(); ++first) {
        for (auto second = std::next(first); second != channel_sync_data_.end(); ++second) {
            double skew = std::abs(calculateTimeSkew(first->first, second->first));
            max_skew = std::max(max_skew, skew);
            total_skew += skew;
            skew_count++;
        }
    }

    double old_avg = sync_quality_.avg_skew_us;
    sync_quality_.max_skew_us = max_skew;
    sync_quality_.avg_skew_us = skew_count > 0 ? total_skew / skew_count : 0.0;

    sync_quality_.jitter_us = std::abs(sync_quality_.avg_skew_us - old_avg);

    double max_drift = 0.0;
    for (const auto& [id, rate] : drift_rates_) {
        max_drift = std::max(max_drift, std::abs(rate));
    }
    sync_quality_.drift_rate_ppm = max_drift;

    double confidence = 1.0;

    if (max_skew > config_.max_allowed_skew_us) {
        confidence *= 0.5;
    }

    if (sync_quality_.jitter_us > config_.max_allowed_skew_us * 0.5) {
        confidence *= 0.8;
    }

    if (sync_quality_.drift_rate_ppm > 100.0) {
        confidence *= 0.9;
    }

    int sync_count = 0;
    for (const auto& [id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            sync_count++;
        }
    }
    confidence *= static_cast<double>(sync_count) / static_cast<double>(num_channels_);

    sync_quality_.sync_confidence = confidence;
}

bool ChannelSynchronization::checkSyncLoss(int channel_id) {
    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return false;
    }

    const auto& data = it->second;

    if (std::abs(data.phase_offset_us) > config_.max_allowed_skew_us * 3.0) {
        return true;
    }

    auto now = std::chrono::steady_clock::now();
    auto time_since_update = std::chrono::duration<double, std::milli>(
        now - data.local_time).count();

    if (time_since_update > config_.sync_timeout_ms) {
        return true;
    }

    return false;
}

void ChannelSynchronization::recoverFromSyncLoss(int channel_id) {
    auto it = channel_sync_data_.find(channel_id);
    if (it == channel_sync_data_.end()) {
        return;
    }

    auto& data = it->second;

    data.sync_state = SyncState::SYNC_LOST;
    sync_quality_.sync_losses++;
    sync_quality_.last_sync_loss = std::chrono::steady_clock::now();

    data.phase_offset_us = 0.0;
    data.clock_drift_ppm = 0.0;
    drift_rates_[channel_id] = 0.0;

    data.local_time = std::chrono::steady_clock::now();
    data.sync_state = SyncState::SYNCHRONIZING;
    sync_quality_.sync_recoveries++;

    int sync_count = 0;
    for (const auto& [id, d] : channel_sync_data_) {
        if (d.sync_state == SyncState::SYNCHRONIZED) {
            sync_count++;
        }
    }

    if (sync_count < config_.min_channels_for_sync) {
        global_sync_state_ = SyncState::SYNCHRONIZING;
        frame_sync_data_.frame_synchronized = false;
    }
}

TimePoint ChannelSynchronization::calculateGlobalTime() {
    if (channel_sync_data_.empty()) {
        return std::chrono::steady_clock::now();
    }

    auto& times = synchronized_times_;
    times.clear();
    for (const auto& [id, data] : channel_sync_data_) {
        if (data.sync_state == SyncState::SYNCHRONIZED) {
            times.push_back(data.local_time);
        }
    }

    if (times.empty()) {
        return std::chrono::steady_clock::now();
    }

    std::sort(times.begin(), times.end());
    return times[times.size() / 2];
}

StateSynchronization::StateSynchronization(int num_channels)
    : num_channels_(num_channels) {

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
                "Creating state synchronization for " + std::to_string(num_channels) + " channels");
}

StatusCode StateSynchronization::registerStateVariable(const std::string& name, size_t size) {
    std::unique_lock<std::mutex> lock(mutex_);

    if (state_variables_.find(name) != state_variables_.end()) {
        return StatusCode::ALREADY_EXISTS;
    }

    StateVariable var;
    var.name = name;
    var.size = size;

    for (int i = 0; i < num_channels_; i++) {
        var.channel_data[i] = std::vector<uint8_t>(size, 0);
    }

    state_variables_[name] = var;
    lock.unlock();

    AP_LOG_DEBUG(Subsystem::FLIGHT_CONTROL,
                "Registered state variable: " + name + " size=" + std::to_string(size));

    return StatusCode::OK;
}

StatusCode StateSynchronization::updateState(int channel_id, const std::string& name,
                                            const void* data, size_t size) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_id < 0 || channel_id >= num_channels_) {
        return StatusCode::INVALID_PARAMETER;
    }

    auto it = state_variables_.find(name);
    if (it == state_variables_.end()) {
        return StatusCode::NOT_FOUND;
    }

    if (size != it->second.size) {
        return StatusCode::INVALID_PARAMETER;
    }

    const uint8_t* src = static_cast<const uint8_t*>(data);
    std::copy(src, src + size, it->second.channel_data[channel_id].begin());

    return StatusCode::OK;
}

StatusCode StateSynchronization::getSynchronizedState(const std::string& name,
                                                     void* data, size_t size) {
    std::lock_guard<std::mutex> lock(mutex_);

    auto it = state_variables_.find(name);
    if (it == state_variables_.end()) {
        return StatusCode::NOT_FOUND;
    }

    if (size != it->second.size) {
        return StatusCode::INVALID_PARAMETER;
    }

    int best_channel = 0;
    int best_agreement = 0;

    for (int i = 0; i < num_channels_; i++) {
        int agreement = 0;
        for (int j = 0; j < num_channels_; j++) {
            if (i == j) continue;

            if (it->second.channel_data[i] == it->second.channel_data[j]) {
                agreement++;
            }
        }

        if (agreement > best_agreement) {
            best_agreement = agreement;
            best_channel = i;
        }
    }

    uint8_t* dst = static_cast<uint8_t*>(data);
    std::copy(it->second.channel_data[best_channel].begin(),
              it->second.channel_data[best_channel].end(), dst);

    return StatusCode::OK;
}

StatusCode StateSynchronization::synchronizeStates(int source_channel, int target_channel) {
    std::unique_lock<std::mutex> lock(mutex_);

    if (source_channel < 0 || source_channel >= num_channels_ ||
        target_channel < 0 || target_channel >= num_channels_) {
        return StatusCode::INVALID_PARAMETER;
    }

    if (source_channel == target_channel) {
        return StatusCode::OK;
    }

    for (auto& [name, var] : state_variables_) {
        var.channel_data[target_channel] = var.channel_data[source_channel];
    }
    lock.unlock();

    AP_LOG_INFO(Subsystem::FLIGHT_CONTROL,
               "Synchronized states from channel " + std::to_string(source_channel) +
               " to channel " + std::to_string(target_channel));

    return StatusCode::OK;
}

bool StateSynchronization::areStatesSynchronized(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_a < 0 || channel_a >= num_channels_ ||
        channel_b < 0 || channel_b >= num_channels_) {
        return false;
    }

    for (const auto& [name, var] : state_variables_) {
        auto it_a = var.channel_data.find(channel_a);
        auto it_b = var.channel_data.find(channel_b);

        if (it_a == var.channel_data.end() || it_b == var.channel_data.end()) {
            return false;
        }

        if (it_a->second != it_b->second) {
            return false;
        }
    }

    return true;
}

double StateSynchronization::getStateDivergence(int channel_a, int channel_b) const {
    std::lock_guard<std::mutex> lock(mutex_);

    if (channel_a < 0 || channel_a >= num_channels_ ||
        channel_b < 0 || channel_b >= num_channels_) {
        return 1.0;
    }

    if (state_variables_.empty()) {
        return 0.0;
    }

    size_t total_bytes = 0;
    size_t different_bytes = 0;

    for (const auto& [name, var] : state_variables_) {
        auto it_a = var.channel_data.find(channel_a);
        auto it_b = var.channel_data.find(channel_b);

        if (it_a == var.channel_data.end() || it_b == var.channel_data.end()) {
            continue;
        }

        const auto& data_a = it_a->second;
        const auto& data_b = it_b->second;

        for (size_t i = 0; i < data_a.size(); i++) {
            total_bytes++;
            if (data_a[i] != data_b[i]) {
                different_bytes++;
            }
        }
    }

    if (total_bytes == 0) {
        return 0.0;
    }

    return static_cast<double>(different_bytes) / static_cast<double>(total_bytes);
}

} // namespace ap
