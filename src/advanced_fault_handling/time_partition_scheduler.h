#ifndef TIME_PARTITION_SCHEDULER_H
#define TIME_PARTITION_SCHEDULER_H

#include "arinc653_partition_manager.h"
#include "mpu_configuration.h"
#include <chrono>
#include <vector>
#include <queue>
#include <atomic>
#include <thread>
#include <functional>
#include <memory>

namespace autopilot {
namespace scheduler {

using TimePoint = std::chrono::steady_clock::time_point;
using Duration = std::chrono::microseconds;

class TimePartitionScheduler : public arinc653::PartitionManager::SchedulerInterface {
public:
    struct ScheduleWindow {
        arinc653::PartitionId partition_id;
        Duration offset;
        Duration duration;
        bool periodic_processing_start;
        uint32_t priority;
    };
    
    struct MajorFrame {
        Duration duration;
        std::vector<ScheduleWindow> windows;
        uint32_t frame_number;
    };
    
    struct PartitionStatistics {
        Duration total_execution_time;
        Duration allocated_time;
        uint32_t activations;
        uint32_t preemptions;
        uint32_t deadline_misses;
        uint32_t budget_overruns;
        Duration worst_case_execution_time;
        Duration average_execution_time;
        Duration jitter;
    };
    
    class TimerInterface {
    public:
        virtual ~TimerInterface() = default;
        
        virtual bool initialize(Duration resolution) = 0;
        virtual bool start() = 0;
        virtual bool stop() = 0;
        virtual bool set_oneshot_timer(Duration delay, std::function<void()> callback) = 0;
        virtual bool set_periodic_timer(Duration period, std::function<void()> callback) = 0;
        virtual TimePoint get_current_time() = 0;
        virtual Duration get_timer_resolution() = 0;
    };
    
    TimePartitionScheduler();
    ~TimePartitionScheduler();
    
    bool initialize(
        std::unique_ptr<TimerInterface> timer,
        arinc653::PartitionManager* partition_manager,
        mpu::MPUConfiguration* mpu_config
    );
    
    bool load_schedule(const MajorFrame& major_frame);
    bool start_scheduling();
    bool stop_scheduling();
    
    // SchedulerInterface implementation
    void schedule_next_partition() override;
    arinc653::PartitionId get_current_partition() override;
    arinc653::SystemTime get_remaining_budget() override;
    
    // Runtime controls
    bool suspend_partition(arinc653::PartitionId partition_id);
    bool resume_partition(arinc653::PartitionId partition_id);
    bool extend_partition_budget(arinc653::PartitionId partition_id, Duration extension);
    
    // Statistics and monitoring
    PartitionStatistics get_partition_statistics(arinc653::PartitionId partition_id) const;
    void reset_statistics();
    
    // Scheduling hooks
    using ScheduleHook = std::function<void(arinc653::PartitionId, bool)>;
    void register_pre_switch_hook(ScheduleHook hook);
    void register_post_switch_hook(ScheduleHook hook);
    
    // Configuration
    void set_idle_partition(arinc653::PartitionId partition_id);
    void enable_slack_reclamation(bool enable);
    void enable_sporadic_server(bool enable);
    
    enum class SchedulingPolicy {
        STRICT_TIME_PARTITIONING,
        SLACK_STEALING,
        SPORADIC_SERVER,
        ADAPTIVE
    };
    
    void set_scheduling_policy(SchedulingPolicy policy);
    
private:
    struct PartitionContext {
        arinc653::PartitionId id;
        ScheduleWindow window;
        Duration budget_remaining;
        Duration execution_start_time;
        TimePoint activation_time;
        PartitionStatistics statistics;
        bool suspended;
        bool budget_exhausted;
        std::queue<Duration> execution_times;
    };
    
    std::unique_ptr<TimerInterface> timer_;
    arinc653::PartitionManager* partition_manager_;
    mpu::MPUConfiguration* mpu_config_;
    
    MajorFrame current_schedule_;
    std::vector<PartitionContext> partition_contexts_;
    
    std::atomic<bool> scheduling_active_;
    std::atomic<uint32_t> current_window_index_;
    std::atomic<arinc653::PartitionId> current_partition_id_;
    std::atomic<uint32_t> major_frame_counter_;
    
    TimePoint major_frame_start_time_;
    TimePoint current_window_start_time_;
    
    arinc653::PartitionId idle_partition_id_;
    SchedulingPolicy scheduling_policy_;
    bool slack_reclamation_enabled_;
    bool sporadic_server_enabled_;
    
    std::vector<ScheduleHook> pre_switch_hooks_;
    std::vector<ScheduleHook> post_switch_hooks_;
    
    // Internal scheduling methods
    void major_frame_handler();
    void window_timer_handler();
    void switch_partition(arinc653::PartitionId next_partition);
    void handle_budget_exhaustion();
    
    PartitionContext* find_partition_context(arinc653::PartitionId id);
    const ScheduleWindow* get_current_window() const;
    Duration calculate_slack_time() const;
    arinc653::PartitionId select_next_partition();
    
    void update_partition_statistics(PartitionContext& context, Duration execution_time);
    void check_deadline_miss(const PartitionContext& context);
    
    // Slack stealing support
    struct SlackPool {
        Duration available_slack;
        std::map<arinc653::PartitionId, Duration> reclaimed_time;
    };
    
    SlackPool slack_pool_;
    void reclaim_unused_budget(PartitionContext& context);
    bool allocate_slack_time(arinc653::PartitionId partition_id, Duration requested);
    
    // Sporadic server support
    struct SporadicServer {
        Duration capacity;
        Duration replenishment_period;
        TimePoint next_replenishment;
        std::queue<std::pair<arinc653::PartitionId, Duration>> pending_requests;
    };
    
    SporadicServer sporadic_server_;
    void replenish_sporadic_capacity();
    bool request_sporadic_execution(arinc653::PartitionId partition_id, Duration duration);
};

class HighResolutionTimer : public TimePartitionScheduler::TimerInterface {
public:
    HighResolutionTimer();
    ~HighResolutionTimer() override;
    
    bool initialize(Duration resolution) override;
    bool start() override;
    bool stop() override;
    bool set_oneshot_timer(Duration delay, std::function<void()> callback) override;
    bool set_periodic_timer(Duration period, std::function<void()> callback) override;
    TimePoint get_current_time() override;
    Duration get_timer_resolution() override;
    
private:
    struct TimerContext {
        std::function<void()> callback;
#if defined(__linux__)
        timer_t timer_id;
        struct itimerspec its;
#elif defined(_WIN32)
        void* timer_handle;
#endif
    };
    std::unique_ptr<TimerContext> context_;
    Duration resolution_;
    std::atomic<bool> running_;
};

class ScheduleValidator {
public:
    struct ValidationResult {
        bool valid;
        std::vector<std::string> errors;
        std::vector<std::string> warnings;
        
        struct UtilizationInfo {
            double total_utilization;
            double max_utilization;
            std::map<arinc653::PartitionId, double> partition_utilization;
        } utilization;
    };
    
    static ValidationResult validate_schedule(const TimePartitionScheduler::MajorFrame& frame);
    static bool check_schedulability(const TimePartitionScheduler::MajorFrame& frame);
    static Duration calculate_response_time(
        const TimePartitionScheduler::MajorFrame& frame,
        arinc653::PartitionId partition_id
    );
    
private:
    static bool check_window_overlap(const TimePartitionScheduler::MajorFrame& frame);
    static bool check_window_alignment(const TimePartitionScheduler::MajorFrame& frame);
    static bool check_minimum_window_size(const TimePartitionScheduler::MajorFrame& frame);
};

class AdaptiveScheduler {
public:
    struct AdaptationParameters {
        Duration min_window_size;
        Duration max_window_extension;
        double target_cpu_utilization;
        uint32_t adaptation_period_frames;
        bool allow_window_splitting;
        bool allow_window_merging;
    };
    
    void configure(const AdaptationParameters& params);
    
    TimePartitionScheduler::MajorFrame adapt_schedule(
        const TimePartitionScheduler::MajorFrame& current_frame,
        const std::map<arinc653::PartitionId, TimePartitionScheduler::PartitionStatistics>& stats
    );
    
    void enable_adaptation(bool enable) { adaptation_enabled_ = enable; }
    bool is_adaptation_enabled() const { return adaptation_enabled_; }
    
private:
    AdaptationParameters parameters_;
    bool adaptation_enabled_;
    uint32_t adaptation_counter_;
    
    struct PartitionDemand {
        Duration average_execution;
        Duration peak_execution;
        double utilization;
        uint32_t deadline_misses;
    };
    
    std::map<arinc653::PartitionId, PartitionDemand> analyze_demands(
        const std::map<arinc653::PartitionId, TimePartitionScheduler::PartitionStatistics>& stats
    );
    
    TimePartitionScheduler::MajorFrame redistribute_time(
        const TimePartitionScheduler::MajorFrame& frame,
        const std::map<arinc653::PartitionId, PartitionDemand>& demands
    );
};

class WatchdogTimer {
public:
    WatchdogTimer();
    ~WatchdogTimer();
    
    bool initialize(Duration timeout);
    bool start();
    bool stop();
    bool kick();
    
    using TimeoutHandler = std::function<void()>;
    void set_timeout_handler(TimeoutHandler handler);
    
    uint32_t get_timeout_count() const { return timeout_count_; }
    void reset_timeout_count() { timeout_count_ = 0; }
    
private:
    Duration timeout_;
    std::atomic<bool> running_;
    std::atomic<uint32_t> timeout_count_;
    TimeoutHandler timeout_handler_;
    std::thread watchdog_thread_;
    std::atomic<TimePoint> last_kick_time_;
    
    void watchdog_loop();
};

}  // namespace scheduler
}  // namespace autopilot

#endif  // TIME_PARTITION_SCHEDULER_H