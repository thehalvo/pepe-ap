#include "time_partition_scheduler.h"
#include <algorithm>
#include <numeric>
#include <cmath>
#include <sstream>

#if defined(__linux__)
#include <time.h>
#include <signal.h>
#include <pthread.h>
#elif defined(_WIN32)
#include <windows.h>
#endif

namespace autopilot {
namespace scheduler {

TimePartitionScheduler::TimePartitionScheduler()
    : partition_manager_(nullptr)
    , mpu_config_(nullptr)
    , scheduling_active_(false)
    , current_window_index_(0)
    , current_partition_id_(UINT32_MAX)
    , major_frame_counter_(0)
    , idle_partition_id_(UINT32_MAX)
    , scheduling_policy_(SchedulingPolicy::STRICT_TIME_PARTITIONING)
    , slack_reclamation_enabled_(false)
    , sporadic_server_enabled_(false) {
}

TimePartitionScheduler::~TimePartitionScheduler() {
    if (scheduling_active_) {
        stop_scheduling();
    }
}

bool TimePartitionScheduler::initialize(
    std::unique_ptr<TimerInterface> timer,
    arinc653::PartitionManager* partition_manager,
    mpu::MPUConfiguration* mpu_config
) {
    if (!timer || !partition_manager || !mpu_config) {
        return false;
    }
    
    timer_ = std::move(timer);
    partition_manager_ = partition_manager;
    mpu_config_ = mpu_config;
    
    // Initialize timer with 100us resolution for precise scheduling
    if (!timer_->initialize(Duration(100))) {
        return false;
    }
    
    return true;
}

bool TimePartitionScheduler::load_schedule(const MajorFrame& major_frame) {
    if (scheduling_active_) {
        return false;  // Cannot change schedule while active
    }
    
    // Validate schedule
    auto validation = ScheduleValidator::validate_schedule(major_frame);
    if (!validation.valid) {
        return false;
    }
    
    current_schedule_ = major_frame;
    
    // Initialize partition contexts
    partition_contexts_.clear();
    for (const auto& window : major_frame.windows) {
        PartitionContext context;
        context.id = window.partition_id;
        context.window = window;
        context.budget_remaining = window.duration;
        context.suspended = false;
        context.budget_exhausted = false;
        std::memset(&context.statistics, 0, sizeof(context.statistics));
        
        partition_contexts_.push_back(context);
    }
    
    // Initialize slack pool
    slack_pool_.available_slack = Duration::zero();
    slack_pool_.reclaimed_time.clear();
    
    // Initialize sporadic server
    sporadic_server_.capacity = major_frame.duration / 10;  // 10% capacity
    sporadic_server_.replenishment_period = major_frame.duration;
    
    return true;
}

bool TimePartitionScheduler::start_scheduling() {
    if (scheduling_active_ || !timer_) {
        return false;
    }
    
    scheduling_active_ = true;
    major_frame_counter_ = 0;
    current_window_index_ = 0;
    
    // Start with first partition
    if (!current_schedule_.windows.empty()) {
        major_frame_start_time_ = timer_->get_current_time();
        current_window_start_time_ = major_frame_start_time_;
        
        // Switch to first partition
        switch_partition(current_schedule_.windows[0].partition_id);
        
        // Set timer for first window
        timer_->set_oneshot_timer(
            current_schedule_.windows[0].duration,
            [this]() { window_timer_handler(); }
        );
        
        // Set major frame timer
        timer_->set_periodic_timer(
            current_schedule_.duration,
            [this]() { major_frame_handler(); }
        );
    }
    
    return timer_->start();
}

bool TimePartitionScheduler::stop_scheduling() {
    if (!scheduling_active_) {
        return false;
    }
    
    scheduling_active_ = false;
    
    // Stop timer
    if (timer_) {
        timer_->stop();
    }
    
    // Deactivate current partition
    if (current_partition_id_ != UINT32_MAX && partition_manager_) {
        partition_manager_->stop_partition(current_partition_id_);
    }
    
    return true;
}

void TimePartitionScheduler::schedule_next_partition() {
    if (!scheduling_active_) {
        return;
    }
    
    // Called by the partition manager when yielding time
    auto context = find_partition_context(current_partition_id_);
    if (context) {
        auto now = timer_->get_current_time();
        auto execution_time = std::chrono::duration_cast<Duration>(
            now - current_window_start_time_
        );
        
        // Update budget
        context->budget_remaining -= execution_time;
        
        // Reclaim unused time if enabled
        if (slack_reclamation_enabled_) {
            reclaim_unused_budget(*context);
        }
    }
    
    // Find next ready partition
    auto next_partition = select_next_partition();
    if (next_partition != current_partition_id_) {
        switch_partition(next_partition);
    }
}

arinc653::PartitionId TimePartitionScheduler::get_current_partition() {
    return current_partition_id_.load();
}

arinc653::SystemTime TimePartitionScheduler::get_remaining_budget() {
    auto context = find_partition_context(current_partition_id_);
    if (context) {
        return std::chrono::duration_cast<arinc653::SystemTime>(
            context->budget_remaining
        );
    }
    return arinc653::SystemTime::zero();
}

bool TimePartitionScheduler::suspend_partition(arinc653::PartitionId partition_id) {
    auto context = find_partition_context(partition_id);
    if (!context) {
        return false;
    }
    
    context->suspended = true;
    
    // If this is the current partition, switch to another
    if (partition_id == current_partition_id_) {
        schedule_next_partition();
    }
    
    return true;
}

bool TimePartitionScheduler::resume_partition(arinc653::PartitionId partition_id) {
    auto context = find_partition_context(partition_id);
    if (!context) {
        return false;
    }
    
    context->suspended = false;
    return true;
}

bool TimePartitionScheduler::extend_partition_budget(
    arinc653::PartitionId partition_id,
    Duration extension
) {
    auto context = find_partition_context(partition_id);
    if (!context) {
        return false;
    }
    
    // Check if slack is available
    if (slack_reclamation_enabled_ && slack_pool_.available_slack >= extension) {
        context->budget_remaining += extension;
        slack_pool_.available_slack -= extension;
        return true;
    }
    
    return false;
}

TimePartitionScheduler::PartitionStatistics TimePartitionScheduler::get_partition_statistics(
    arinc653::PartitionId partition_id
) const {
    auto it = std::find_if(partition_contexts_.begin(), partition_contexts_.end(),
        [partition_id](const PartitionContext& ctx) {
            return ctx.id == partition_id;
        }
    );
    
    if (it != partition_contexts_.end()) {
        return it->statistics;
    }
    
    return PartitionStatistics{};
}

void TimePartitionScheduler::reset_statistics() {
    for (auto& context : partition_contexts_) {
        std::memset(&context.statistics, 0, sizeof(context.statistics));
        std::queue<Duration>().swap(context.execution_times);
    }
}

void TimePartitionScheduler::register_pre_switch_hook(ScheduleHook hook) {
    pre_switch_hooks_.push_back(hook);
}

void TimePartitionScheduler::register_post_switch_hook(ScheduleHook hook) {
    post_switch_hooks_.push_back(hook);
}

void TimePartitionScheduler::set_idle_partition(arinc653::PartitionId partition_id) {
    idle_partition_id_ = partition_id;
}

void TimePartitionScheduler::enable_slack_reclamation(bool enable) {
    slack_reclamation_enabled_ = enable;
}

void TimePartitionScheduler::enable_sporadic_server(bool enable) {
    sporadic_server_enabled_ = enable;
}

void TimePartitionScheduler::set_scheduling_policy(SchedulingPolicy policy) {
    scheduling_policy_ = policy;
}

void TimePartitionScheduler::major_frame_handler() {
    major_frame_counter_++;
    current_window_index_ = 0;
    major_frame_start_time_ = timer_->get_current_time();
    
    // Reset partition budgets
    for (auto& context : partition_contexts_) {
        context.budget_remaining = context.window.duration;
        context.budget_exhausted = false;
    }
    
    // Replenish sporadic server capacity
    if (sporadic_server_enabled_) {
        replenish_sporadic_capacity();
    }
}

void TimePartitionScheduler::window_timer_handler() {
    if (!scheduling_active_) {
        return;
    }
    
    // Save execution time for current partition
    auto current_context = find_partition_context(current_partition_id_);
    if (current_context) {
        auto now = timer_->get_current_time();
        auto execution_time = std::chrono::duration_cast<Duration>(
            now - current_window_start_time_
        );
        
        update_partition_statistics(*current_context, execution_time);
        
        // Reclaim unused budget if enabled
        if (slack_reclamation_enabled_) {
            reclaim_unused_budget(*current_context);
        }
    }
    
    // Move to next window
    current_window_index_++;
    if (current_window_index_ >= current_schedule_.windows.size()) {
        current_window_index_ = 0;
    }
    
    // Get next window
    const auto& next_window = current_schedule_.windows[current_window_index_];
    
    // Switch to next partition
    switch_partition(next_window.partition_id);
    
    // Set timer for next window
    timer_->set_oneshot_timer(
        next_window.duration,
        [this]() { window_timer_handler(); }
    );
}

void TimePartitionScheduler::switch_partition(arinc653::PartitionId next_partition) {
    if (next_partition == current_partition_id_) {
        return;  // Already running
    }
    
    // Call pre-switch hooks
    for (const auto& hook : pre_switch_hooks_) {
        hook(current_partition_id_, false);  // false = switching out
        hook(next_partition, true);          // true = switching in
    }
    
    // Stop current partition
    if (current_partition_id_ != UINT32_MAX) {
        partition_manager_->stop_partition(current_partition_id_);
        mpu_config_->deactivate_partition(current_partition_id_);
    }
    
    // Start next partition
    current_partition_id_ = next_partition;
    current_window_start_time_ = timer_->get_current_time();
    
    if (next_partition != UINT32_MAX) {
        mpu_config_->activate_partition(next_partition);
        partition_manager_->start_partition(next_partition);
        
        auto context = find_partition_context(next_partition);
        if (context) {
            context->activation_time = current_window_start_time_;
            context->statistics.activations++;
        }
    }
    
    // Call post-switch hooks
    for (const auto& hook : post_switch_hooks_) {
        hook(next_partition, true);
    }
}

void TimePartitionScheduler::handle_budget_exhaustion() {
    auto context = find_partition_context(current_partition_id_);
    if (context) {
        context->budget_exhausted = true;
        context->statistics.budget_overruns++;
        
        // Switch to idle partition or next ready partition
        auto next = select_next_partition();
        switch_partition(next);
    }
}

TimePartitionScheduler::PartitionContext* TimePartitionScheduler::find_partition_context(
    arinc653::PartitionId id
) {
    auto it = std::find_if(partition_contexts_.begin(), partition_contexts_.end(),
        [id](const PartitionContext& ctx) {
            return ctx.id == id;
        }
    );
    
    return (it != partition_contexts_.end()) ? &(*it) : nullptr;
}

const TimePartitionScheduler::ScheduleWindow* TimePartitionScheduler::get_current_window() const {
    if (current_window_index_ < current_schedule_.windows.size()) {
        return &current_schedule_.windows[current_window_index_];
    }
    return nullptr;
}

Duration TimePartitionScheduler::calculate_slack_time() const {
    Duration total_slack = Duration::zero();
    
    for (const auto& context : partition_contexts_) {
        if (context.budget_remaining > Duration::zero() && !context.budget_exhausted) {
            total_slack += context.budget_remaining;
        }
    }
    
    return total_slack;
}

arinc653::PartitionId TimePartitionScheduler::select_next_partition() {
    switch (scheduling_policy_) {
        case SchedulingPolicy::STRICT_TIME_PARTITIONING:
            // Follow the static schedule
            if (current_window_index_ < current_schedule_.windows.size()) {
                return current_schedule_.windows[current_window_index_].partition_id;
            }
            break;
            
        case SchedulingPolicy::SLACK_STEALING:
            // Find partition that can use slack time
            for (auto& context : partition_contexts_) {
                if (!context.suspended && !context.budget_exhausted &&
                    context.budget_remaining > Duration::zero()) {
                    return context.id;
                }
            }
            break;
            
        case SchedulingPolicy::SPORADIC_SERVER:
            // Check sporadic server queue
            if (!sporadic_server_.pending_requests.empty() &&
                sporadic_server_.capacity > Duration::zero()) {
                auto request = sporadic_server_.pending_requests.front();
                return request.first;
            }
            break;
            
        case SchedulingPolicy::ADAPTIVE:
            // Use adaptive algorithm to select best partition
            // This would use historical data and current system state
            break;
    }
    
    // Default to idle partition
    return idle_partition_id_;
}

void TimePartitionScheduler::update_partition_statistics(
    PartitionContext& context,
    Duration execution_time
) {
    context.statistics.total_execution_time += execution_time;
    context.statistics.allocated_time += context.window.duration;
    
    // Track execution times for jitter calculation
    context.execution_times.push(execution_time);
    if (context.execution_times.size() > 100) {
        context.execution_times.pop();
    }
    
    // Update worst case execution time
    if (execution_time > context.statistics.worst_case_execution_time) {
        context.statistics.worst_case_execution_time = execution_time;
    }
    
    // Calculate average
    if (context.statistics.activations > 0) {
        context.statistics.average_execution_time = 
            context.statistics.total_execution_time / context.statistics.activations;
    }
    
    // Calculate jitter
    if (context.execution_times.size() > 1) {
        Duration sum = Duration::zero();
        Duration mean = context.statistics.average_execution_time;
        
        std::queue<Duration> temp = context.execution_times;
        while (!temp.empty()) {
            auto diff = temp.front() - mean;
            sum += Duration(std::abs(diff.count()));
            temp.pop();
        }
        
        context.statistics.jitter = sum / context.execution_times.size();
    }
}

void TimePartitionScheduler::check_deadline_miss(const PartitionContext& context) {
    auto now = timer_->get_current_time();
    auto elapsed = std::chrono::duration_cast<Duration>(now - context.activation_time);
    
    if (elapsed > context.window.duration) {
        const_cast<PartitionContext&>(context).statistics.deadline_misses++;
    }
}

void TimePartitionScheduler::reclaim_unused_budget(PartitionContext& context) {
    if (context.budget_remaining > Duration::zero()) {
        slack_pool_.available_slack += context.budget_remaining;
        slack_pool_.reclaimed_time[context.id] += context.budget_remaining;
        context.budget_remaining = Duration::zero();
    }
}

bool TimePartitionScheduler::allocate_slack_time(
    arinc653::PartitionId partition_id,
    Duration requested
) {
    if (slack_pool_.available_slack >= requested) {
        slack_pool_.available_slack -= requested;
        
        auto context = find_partition_context(partition_id);
        if (context) {
            context->budget_remaining += requested;
            return true;
        }
    }
    
    return false;
}

void TimePartitionScheduler::replenish_sporadic_capacity() {
    sporadic_server_.capacity = current_schedule_.duration / 10;
    sporadic_server_.next_replenishment = timer_->get_current_time() + 
                                         sporadic_server_.replenishment_period;
}

bool TimePartitionScheduler::request_sporadic_execution(
    arinc653::PartitionId partition_id,
    Duration duration
) {
    if (sporadic_server_enabled_ && duration <= sporadic_server_.capacity) {
        sporadic_server_.pending_requests.push({partition_id, duration});
        return true;
    }
    
    return false;
}

// HighResolutionTimer Implementation
#if defined(__linux__)
struct HighResolutionTimer::TimerContext {
    timer_t timer_id;
    std::function<void()> callback;
    struct sigevent sev;
    struct itimerspec its;
};

static void timer_handler(union sigval sv) {
    auto context = static_cast<HighResolutionTimer::TimerContext*>(sv.sival_ptr);
    if (context && context->callback) {
        context->callback();
    }
}
#elif defined(_WIN32)
struct HighResolutionTimer::TimerContext {
    HANDLE timer_handle;
    std::function<void()> callback;
};
#endif

HighResolutionTimer::HighResolutionTimer()
    : context_(std::make_unique<TimerContext>())
    , running_(false) {
}

HighResolutionTimer::~HighResolutionTimer() {
    stop();
}

bool HighResolutionTimer::initialize(Duration resolution) {
    resolution_ = resolution;
    
#if defined(__linux__)
    // Create POSIX timer
    context_->sev.sigev_notify = SIGEV_THREAD;
    context_->sev.sigev_notify_function = timer_handler;
    context_->sev.sigev_value.sival_ptr = context_.get();
    context_->sev.sigev_notify_attributes = nullptr;
    
    if (timer_create(CLOCK_MONOTONIC, &context_->sev, &context_->timer_id) == -1) {
        return false;
    }
#elif defined(_WIN32)
    // Create Windows multimedia timer
    context_->timer_handle = CreateWaitableTimer(NULL, FALSE, NULL);
    if (!context_->timer_handle) {
        return false;
    }
#endif
    
    return true;
}

bool HighResolutionTimer::start() {
    running_ = true;
    return true;
}

bool HighResolutionTimer::stop() {
    if (!running_) {
        return false;
    }
    
    running_ = false;
    
#if defined(__linux__)
    timer_delete(context_->timer_id);
#elif defined(_WIN32)
    if (context_->timer_handle) {
        CancelWaitableTimer(context_->timer_handle);
        CloseHandle(context_->timer_handle);
    }
#endif
    
    return true;
}

bool HighResolutionTimer::set_oneshot_timer(Duration delay, std::function<void()> callback) {
    if (!running_) {
        return false;
    }
    
    context_->callback = callback;
    
#if defined(__linux__)
    context_->its.it_value.tv_sec = std::chrono::duration_cast<std::chrono::seconds>(delay).count();
    context_->its.it_value.tv_nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(
        delay % std::chrono::seconds(1)).count();
    context_->its.it_interval.tv_sec = 0;
    context_->its.it_interval.tv_nsec = 0;
    
    if (timer_settime(context_->timer_id, 0, &context_->its, nullptr) == -1) {
        return false;
    }
#elif defined(_WIN32)
    LARGE_INTEGER due_time;
    due_time.QuadPart = -(std::chrono::duration_cast<std::chrono::microseconds>(delay).count() * 10);
    
    if (!SetWaitableTimer(context_->timer_handle, &due_time, 0, nullptr, nullptr, FALSE)) {
        return false;
    }
#endif
    
    return true;
}

bool HighResolutionTimer::set_periodic_timer(Duration period, std::function<void()> callback) {
    if (!running_) {
        return false;
    }
    
    context_->callback = callback;
    
#if defined(__linux__)
    context_->its.it_value.tv_sec = std::chrono::duration_cast<std::chrono::seconds>(period).count();
    context_->its.it_value.tv_nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(
        period % std::chrono::seconds(1)).count();
    context_->its.it_interval = context_->its.it_value;
    
    if (timer_settime(context_->timer_id, 0, &context_->its, nullptr) == -1) {
        return false;
    }
#elif defined(_WIN32)
    LARGE_INTEGER due_time;
    due_time.QuadPart = -(std::chrono::duration_cast<std::chrono::microseconds>(period).count() * 10);
    
    LONG period_ms = std::chrono::duration_cast<std::chrono::milliseconds>(period).count();
    
    if (!SetWaitableTimer(context_->timer_handle, &due_time, period_ms, nullptr, nullptr, FALSE)) {
        return false;
    }
#endif
    
    return true;
}

TimePoint HighResolutionTimer::get_current_time() {
    return std::chrono::steady_clock::now();
}

Duration HighResolutionTimer::get_timer_resolution() {
    return resolution_;
}

// ScheduleValidator Implementation
ScheduleValidator::ValidationResult ScheduleValidator::validate_schedule(
    const TimePartitionScheduler::MajorFrame& frame
) {
    ValidationResult result;
    result.valid = true;
    
    // Check basic constraints
    if (frame.duration <= Duration::zero()) {
        result.valid = false;
        result.errors.push_back("Major frame duration must be positive");
    }
    
    if (frame.windows.empty()) {
        result.valid = false;
        result.errors.push_back("Schedule must contain at least one window");
    }
    
    // Check window overlap
    if (!check_window_overlap(frame)) {
        result.valid = false;
        result.errors.push_back("Schedule contains overlapping windows");
    }
    
    // Check window alignment
    if (!check_window_alignment(frame)) {
        result.warnings.push_back("Windows are not properly aligned");
    }
    
    // Check minimum window size
    if (!check_minimum_window_size(frame)) {
        result.warnings.push_back("Some windows are below recommended minimum size");
    }
    
    // Calculate utilization
    Duration total_allocated = Duration::zero();
    for (const auto& window : frame.windows) {
        total_allocated += window.duration;
        
        double partition_util = static_cast<double>(window.duration.count()) / 
                               static_cast<double>(frame.duration.count());
        result.utilization.partition_utilization[window.partition_id] = partition_util;
    }
    
    result.utilization.total_utilization = static_cast<double>(total_allocated.count()) / 
                                          static_cast<double>(frame.duration.count());
    
    if (result.utilization.total_utilization > 1.0) {
        result.valid = false;
        result.errors.push_back("Total utilization exceeds 100%");
    }
    
    if (result.utilization.total_utilization > 0.95) {
        result.warnings.push_back("High utilization (>95%) may impact system responsiveness");
    }
    
    return result;
}

bool ScheduleValidator::check_schedulability(const TimePartitionScheduler::MajorFrame& frame) {
    // Rate Monotonic Analysis for fixed priority scheduling
    double total_utilization = 0.0;
    size_t n = frame.windows.size();
    
    for (const auto& window : frame.windows) {
        double u = static_cast<double>(window.duration.count()) / 
                   static_cast<double>(frame.duration.count());
        total_utilization += u;
    }
    
    // Liu & Layland bound
    double bound = n * (std::pow(2.0, 1.0/n) - 1.0);
    
    return total_utilization <= bound;
}

Duration ScheduleValidator::calculate_response_time(
    const TimePartitionScheduler::MajorFrame& frame,
    arinc653::PartitionId partition_id
) {
    // Find the window for this partition
    auto it = std::find_if(frame.windows.begin(), frame.windows.end(),
        [partition_id](const TimePartitionScheduler::ScheduleWindow& w) {
            return w.partition_id == partition_id;
        }
    );
    
    if (it == frame.windows.end()) {
        return Duration::max();
    }
    
    // Worst case response time is offset + duration
    return it->offset + it->duration;
}

bool ScheduleValidator::check_window_overlap(const TimePartitionScheduler::MajorFrame& frame) {
    auto windows = frame.windows;
    std::sort(windows.begin(), windows.end(),
        [](const auto& a, const auto& b) {
            return a.offset < b.offset;
        }
    );
    
    for (size_t i = 0; i < windows.size() - 1; ++i) {
        if (windows[i].offset + windows[i].duration > windows[i + 1].offset) {
            return false;
        }
    }
    
    // Check wrap-around
    if (!windows.empty()) {
        const auto& last = windows.back();
        if (last.offset + last.duration > frame.duration) {
            return false;
        }
    }
    
    return true;
}

bool ScheduleValidator::check_window_alignment(const TimePartitionScheduler::MajorFrame& frame) {
    // Check if windows are aligned to timer resolution boundaries
    Duration resolution(1000);  // 1ms typical resolution
    
    for (const auto& window : frame.windows) {
        if (window.offset.count() % resolution.count() != 0 ||
            window.duration.count() % resolution.count() != 0) {
            return false;
        }
    }
    
    return true;
}

bool ScheduleValidator::check_minimum_window_size(const TimePartitionScheduler::MajorFrame& frame) {
    Duration min_window(1000);  // 1ms minimum recommended
    
    for (const auto& window : frame.windows) {
        if (window.duration < min_window) {
            return false;
        }
    }
    
    return true;
}

// AdaptiveScheduler Implementation
void AdaptiveScheduler::configure(const AdaptationParameters& params) {
    parameters_ = params;
    adaptation_counter_ = 0;
}

TimePartitionScheduler::MajorFrame AdaptiveScheduler::adapt_schedule(
    const TimePartitionScheduler::MajorFrame& current_frame,
    const std::map<arinc653::PartitionId, TimePartitionScheduler::PartitionStatistics>& stats
) {
    if (!adaptation_enabled_) {
        return current_frame;
    }
    
    adaptation_counter_++;
    if (adaptation_counter_ < parameters_.adaptation_period_frames) {
        return current_frame;
    }
    
    adaptation_counter_ = 0;
    
    // Analyze partition demands
    auto demands = analyze_demands(stats);
    
    // Redistribute time based on demands
    return redistribute_time(current_frame, demands);
}

std::map<arinc653::PartitionId, AdaptiveScheduler::PartitionDemand> 
AdaptiveScheduler::analyze_demands(
    const std::map<arinc653::PartitionId, TimePartitionScheduler::PartitionStatistics>& stats
) {
    std::map<arinc653::PartitionId, PartitionDemand> demands;
    
    for (const auto& [id, stat] : stats) {
        PartitionDemand demand;
        demand.average_execution = stat.average_execution_time;
        demand.peak_execution = stat.worst_case_execution_time;
        demand.utilization = static_cast<double>(stat.total_execution_time.count()) /
                           static_cast<double>(stat.allocated_time.count());
        demand.deadline_misses = stat.deadline_misses;
        
        demands[id] = demand;
    }
    
    return demands;
}

TimePartitionScheduler::MajorFrame AdaptiveScheduler::redistribute_time(
    const TimePartitionScheduler::MajorFrame& frame,
    const std::map<arinc653::PartitionId, PartitionDemand>& demands
) {
    auto adapted_frame = frame;
    
    // Calculate total available time for redistribution
    Duration total_slack = Duration::zero();
    std::vector<size_t> underutilized_indices;
    
    for (size_t i = 0; i < adapted_frame.windows.size(); ++i) {
        const auto& window = adapted_frame.windows[i];
        auto it = demands.find(window.partition_id);
        
        if (it != demands.end() && it->second.utilization < 0.8) {
            Duration unused = std::chrono::duration_cast<Duration>(window.duration * (1.0 - it->second.utilization));
            total_slack += unused;
            underutilized_indices.push_back(i);
        }
    }
    
    // Redistribute slack to partitions with deadline misses
    for (auto& window : adapted_frame.windows) {
        auto it = demands.find(window.partition_id);
        
        if (it != demands.end() && it->second.deadline_misses > 0) {
            Duration needed = it->second.peak_execution - window.duration;
            Duration allocation = std::min(needed, total_slack);
            
            if (allocation > Duration::zero()) {
                window.duration += allocation;
                total_slack -= allocation;
            }
        }
    }
    
    // Reduce time from underutilized partitions
    for (size_t idx : underutilized_indices) {
        auto& window = adapted_frame.windows[idx];
        auto it = demands.find(window.partition_id);
        
        if (it != demands.end()) {
            Duration new_duration = std::chrono::duration_cast<Duration>(it->second.average_execution * 1.2);  // 20% margin
            new_duration = std::max(new_duration, parameters_.min_window_size);
            
            if (new_duration < window.duration) {
                window.duration = new_duration;
            }
        }
    }
    
    return adapted_frame;
}

// WatchdogTimer Implementation
WatchdogTimer::WatchdogTimer()
    : running_(false)
    , timeout_count_(0) {
}

WatchdogTimer::~WatchdogTimer() {
    stop();
}

bool WatchdogTimer::initialize(Duration timeout) {
    timeout_ = timeout;
    return true;
}

bool WatchdogTimer::start() {
    if (running_) {
        return false;
    }
    
    running_ = true;
    last_kick_time_ = std::chrono::steady_clock::now();
    
    watchdog_thread_ = std::thread(&WatchdogTimer::watchdog_loop, this);
    
    return true;
}

bool WatchdogTimer::stop() {
    if (!running_) {
        return false;
    }
    
    running_ = false;
    
    if (watchdog_thread_.joinable()) {
        watchdog_thread_.join();
    }
    
    return true;
}

bool WatchdogTimer::kick() {
    last_kick_time_ = std::chrono::steady_clock::now();
    return true;
}

void WatchdogTimer::set_timeout_handler(TimeoutHandler handler) {
    timeout_handler_ = handler;
}

void WatchdogTimer::watchdog_loop() {
    while (running_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<Duration>(
            now - last_kick_time_.load()
        );
        
        if (elapsed > timeout_) {
            timeout_count_++;
            
            if (timeout_handler_) {
                timeout_handler_();
            }
            
            // Reset after timeout to continue monitoring
            last_kick_time_ = now;
        }
    }
}

}  // namespace scheduler
}  // namespace autopilot