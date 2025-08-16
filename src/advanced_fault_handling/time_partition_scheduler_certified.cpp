#include "time_partition_scheduler.h"
#include "arinc653_certification_extensions.cpp"
#include <iostream>
#include <fstream>
#include <iomanip>
#include <algorithm>

namespace autopilot {
namespace scheduler {

/**
 * @brief Certified Time Partition Scheduler Implementation
 * 
 * Implements ARINC 653 time partitioning with DO-178C certification evidence collection
 */
class TimePartitionScheduler::Implementation {
public:
    Implementation() 
        : scheduling_active_(false)
        , current_window_index_(0)
        , current_partition_id_(0)
        , major_frame_counter_(0)
        , idle_partition_id_(0xFFFFFFFF)
        , scheduling_policy_(SchedulingPolicy::STRICT_TIME_PARTITIONING)
        , slack_reclamation_enabled_(false)
        , sporadic_server_enabled_(false) {
        
        // Initialize certification evidence collector
        evidence_collector_ = std::make_unique<arinc653::CertificationEvidenceCollector>();
    }
    
    bool initialize(std::unique_ptr<TimerInterface> timer,
                   arinc653::PartitionManager* partition_manager,
                   mpu::MPUConfiguration* mpu_config) {
        if (!timer || !partition_manager || !mpu_config) {
            return false;
        }
        
        timer_ = std::move(timer);
        partition_manager_ = partition_manager;
        mpu_config_ = mpu_config;
        
        // Initialize high-resolution timer
        if (!timer_->initialize(std::chrono::microseconds(100))) {
            return false;
        }
        
        return true;
    }
    
    bool load_schedule(const MajorFrame& major_frame) {
        // Validate schedule before loading
        auto validation_result = ScheduleValidator::validate_schedule(major_frame);
        if (!validation_result.valid) {
            std::cerr << "Schedule validation failed:\n";
            for (const auto& error : validation_result.errors) {
                std::cerr << "  ERROR: " << error << "\n";
            }
            return false;
        }
        
        current_schedule_ = major_frame;
        
        // Initialize partition contexts
        partition_contexts_.clear();
        for (const auto& window : major_frame.windows) {
            bool found = false;
            for (auto& context : partition_contexts_) {
                if (context.id == window.partition_id) {
                    found = true;
                    break;
                }
            }
            
            if (!found) {
                PartitionContext context;
                context.id = window.partition_id;
                context.window = window;
                context.budget_remaining = window.duration;
                context.suspended = false;
                context.budget_exhausted = false;
                partition_contexts_.push_back(context);
            }
        }
        
        // Log schedule loading for certification
        logScheduleConfiguration(major_frame);
        
        return true;
    }
    
    bool start_scheduling() {
        if (scheduling_active_) {
            return false;
        }
        
        if (current_schedule_.windows.empty()) {
            return false;
        }
        
        scheduling_active_ = true;
        major_frame_counter_ = 0;
        current_window_index_ = 0;
        
        // Record scheduler start time
        scheduler_start_time_ = std::chrono::steady_clock::now();
        major_frame_start_time_ = scheduler_start_time_;
        
        // Start major frame timer
        timer_->set_periodic_timer(current_schedule_.duration, 
            [this]() { major_frame_handler(); });
        
        // Start first window
        start_window(0);
        
        return true;
    }
    
    bool stop_scheduling() {
        if (!scheduling_active_) {
            return false;
        }
        
        scheduling_active_ = false;
        timer_->stop();
        
        // Generate final certification report
        generateCertificationReport();
        
        return true;
    }
    
    void schedule_next_partition() {
        if (!scheduling_active_) {
            return;
        }
        
        // Move to next window
        current_window_index_ = (current_window_index_ + 1) % current_schedule_.windows.size();
        
        if (current_window_index_ == 0) {
            // Completed major frame
            major_frame_handler();
        } else {
            start_window(current_window_index_);
        }
    }
    
    arinc653::PartitionId get_current_partition() {
        return current_partition_id_;
    }
    
    arinc653::SystemTime get_remaining_budget() {
        auto context = find_partition_context(current_partition_id_);
        if (context) {
            return context->budget_remaining;
        }
        return arinc653::SystemTime{0};
    }
    
    void register_pre_switch_hook(ScheduleHook hook) {
        pre_switch_hooks_.push_back(hook);
    }
    
    void register_post_switch_hook(ScheduleHook hook) {
        post_switch_hooks_.push_back(hook);
    }
    
private:
    // Timer and managers
    std::unique_ptr<TimerInterface> timer_;
    arinc653::PartitionManager* partition_manager_;
    mpu::MPUConfiguration* mpu_config_;
    arinc653::CertificationEvidenceCollector* evidence_collector_;
    
    // Scheduling state
    MajorFrame current_schedule_;
    std::vector<PartitionContext> partition_contexts_;
    std::atomic<bool> scheduling_active_;
    std::atomic<uint32_t> current_window_index_;
    std::atomic<arinc653::PartitionId> current_partition_id_;
    std::atomic<uint32_t> major_frame_counter_;
    
    // Timing tracking
    TimePoint scheduler_start_time_;
    TimePoint major_frame_start_time_;
    TimePoint current_window_start_time_;
    TimePoint partition_start_time_;
    
    // Configuration
    arinc653::PartitionId idle_partition_id_;
    SchedulingPolicy scheduling_policy_;
    bool slack_reclamation_enabled_;
    bool sporadic_server_enabled_;
    
    // Hooks
    std::vector<ScheduleHook> pre_switch_hooks_;
    std::vector<ScheduleHook> post_switch_hooks_;
    
    // Slack stealing
    SlackPool slack_pool_;
    
    // Sporadic server
    SporadicServer sporadic_server_;
    
    void major_frame_handler() {
        auto now = std::chrono::steady_clock::now();
        
        // Check for frame overrun
        auto elapsed = std::chrono::duration_cast<Duration>(now - major_frame_start_time_);
        if (elapsed > current_schedule_.duration) {
            recordSchedulingViolation("MAJOR_FRAME_OVERRUN", 0, elapsed);
        }
        
        // Reset for next major frame
        major_frame_counter_++;
        major_frame_start_time_ = now;
        current_window_index_ = 0;
        
        // Reset partition budgets
        for (auto& context : partition_contexts_) {
            context.budget_remaining = context.window.duration;
            context.budget_exhausted = false;
        }
        
        // Replenish sporadic server capacity
        if (sporadic_server_enabled_) {
            replenish_sporadic_capacity();
        }
        
        // Start first window of new frame
        start_window(0);
    }
    
    void start_window(uint32_t window_index) {
        if (window_index >= current_schedule_.windows.size()) {
            return;
        }
        
        const auto& window = current_schedule_.windows[window_index];
        current_window_start_time_ = std::chrono::steady_clock::now();
        
        // Switch to partition
        switch_partition(window.partition_id);
        
        // Set window timer
        timer_->set_oneshot_timer(window.duration, 
            [this]() { window_timer_handler(); });
        
        // Mark periodic processing start if applicable
        if (window.periodic_processing_start) {
            // Signal partition that periodic processing can begin
            auto apex = partition_manager_->get_apex_interface(window.partition_id);
            if (apex) {
                // This would trigger PERIODIC_WAIT release in the partition
            }
        }
    }
    
    void window_timer_handler() {
        // Window time expired
        auto now = std::chrono::steady_clock::now();
        auto window_duration = std::chrono::duration_cast<Duration>(
            now - current_window_start_time_);
        
        // Record partition execution
        recordPartitionExecution(current_partition_id_, window_duration);
        
        // Check for slack time
        if (slack_reclamation_enabled_) {
            auto context = find_partition_context(current_partition_id_);
            if (context && context->budget_remaining > Duration{0}) {
                reclaim_unused_budget(*context);
            }
        }
        
        // Move to next window
        schedule_next_partition();
    }
    
    void switch_partition(arinc653::PartitionId next_partition) {
        auto now = std::chrono::steady_clock::now();
        
        // Execute pre-switch hooks
        for (const auto& hook : pre_switch_hooks_) {
            hook(current_partition_id_, false);  // false = switching out
        }
        
        // Record execution time of current partition
        if (current_partition_id_ != idle_partition_id_) {
            auto execution_time = std::chrono::duration_cast<Duration>(
                now - partition_start_time_);
            
            auto context = find_partition_context(current_partition_id_);
            if (context) {
                update_partition_statistics(*context, execution_time);
                context->budget_remaining -= execution_time;
                
                if (context->budget_remaining < Duration{0}) {
                    handle_budget_exhaustion();
                }
            }
        }
        
        // Configure memory protection for next partition
        if (mpu_config_) {
            configureMemoryProtection(next_partition);
        }
        
        // Perform context switch
        performContextSwitch(current_partition_id_, next_partition);
        
        // Update current partition
        arinc653::PartitionId previous_partition = current_partition_id_;
        current_partition_id_ = next_partition;
        partition_start_time_ = now;
        
        // Execute post-switch hooks
        for (const auto& hook : post_switch_hooks_) {
            hook(next_partition, true);  // true = switching in
        }
        
        // Increment context switch counter
        auto context = find_partition_context(next_partition);
        if (context) {
            context->statistics.activations++;
        }
    }
    
    void handle_budget_exhaustion() {
        // Record budget overrun
        recordSchedulingViolation("BUDGET_OVERRUN", current_partition_id_, Duration{0});
        
        auto context = find_partition_context(current_partition_id_);
        if (context) {
            context->budget_exhausted = true;
            context->statistics.budget_overruns++;
        }
        
        // Switch to idle partition if configured
        if (idle_partition_id_ != 0xFFFFFFFF) {
            switch_partition(idle_partition_id_);
        }
    }
    
    PartitionContext* find_partition_context(arinc653::PartitionId id) {
        for (auto& context : partition_contexts_) {
            if (context.id == id) {
                return &context;
            }
        }
        return nullptr;
    }
    
    void update_partition_statistics(PartitionContext& context, Duration execution_time) {
        context.statistics.total_execution_time += execution_time;
        context.statistics.allocated_time += context.window.duration;
        
        // Update WCET
        if (execution_time > context.statistics.worst_case_execution_time) {
            context.statistics.worst_case_execution_time = execution_time;
        }
        
        // Calculate average
        context.execution_times.push(execution_time);
        if (context.execution_times.size() > 100) {
            context.execution_times.pop();
        }
        
        Duration total{0};
        auto temp_queue = context.execution_times;
        while (!temp_queue.empty()) {
            total += temp_queue.front();
            temp_queue.pop();
        }
        context.statistics.average_execution_time = Duration{
            total.count() / context.execution_times.size()};
        
        // Calculate jitter
        auto expected_start = major_frame_start_time_ + context.window.offset;
        auto actual_start = current_window_start_time_;
        auto jitter = std::chrono::duration_cast<Duration>(
            actual_start - expected_start);
        
        if (std::abs(jitter.count()) > context.statistics.jitter.count()) {
            context.statistics.jitter = Duration{std::abs(jitter.count())};
        }
    }
    
    void reclaim_unused_budget(PartitionContext& context) {
        // Add unused budget to slack pool
        slack_pool_.available_slack += context.budget_remaining;
        slack_pool_.reclaimed_time[context.id] += context.budget_remaining;
        
        // Log slack reclamation
        logSlackReclamation(context.id, context.budget_remaining);
    }
    
    void replenish_sporadic_capacity() {
        sporadic_server_.capacity = sporadic_server_.replenishment_period;
        sporadic_server_.next_replenishment = std::chrono::steady_clock::now() + 
                                             std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                 sporadic_server_.replenishment_period);
    }
    
    void configureMemoryProtection(arinc653::PartitionId partition_id) {
        // Configure MPU regions for partition
        // This would interface with actual MPU hardware
        
        // Log memory protection configuration change
        logMemoryProtectionChange(partition_id);
    }
    
    void performContextSwitch(arinc653::PartitionId from, arinc653::PartitionId to) {
        // Save context of current partition
        // Load context of next partition
        // This would interface with actual RTOS
        
        // Measure context switch time
        auto start = std::chrono::steady_clock::now();
        
        // Actual context switch would happen here
        
        auto end = std::chrono::steady_clock::now();
        auto switch_time = std::chrono::duration_cast<Duration>(end - start);
        
        // Record context switch time
        recordContextSwitchTime(from, to, switch_time);
    }
    
    // Certification evidence recording
    void recordPartitionExecution(arinc653::PartitionId partition_id, Duration execution_time) {
        if (!evidence_collector_) {
            return;
        }
        
        arinc653::CertificationEvidenceCollector::PartitionExecutionRecord record;
        record.partition_id = partition_id;
        record.start_time = current_window_start_time_;
        record.end_time = std::chrono::steady_clock::now();
        
        auto context = find_partition_context(partition_id);
        if (context) {
            record.allocated_budget = context->window.duration;
            record.used_budget = execution_time;
            record.deadline_met = execution_time <= context->window.duration;
            record.preemptions = 0;  // Would track actual preemptions
            record.context_switches = 1;
        }
        
        evidence_collector_->recordPartitionExecution(record);
    }
    
    void recordSchedulingViolation(const std::string& type, arinc653::PartitionId partition_id,
                                 Duration value) {
        if (!evidence_collector_) {
            return;
        }
        
        arinc653::CertificationEvidenceCollector::SchedulingViolation violation;
        violation.partition_id = partition_id;
        violation.timestamp = std::chrono::system_clock::now();
        violation.violation_type = type;
        violation.expected_value = Duration{0};  // Would set based on type
        violation.actual_value = value;
        violation.corrective_action = "Switched to idle partition";
        
        evidence_collector_->recordSchedulingViolation(violation);
    }
    
    void recordContextSwitchTime(arinc653::PartitionId from, arinc653::PartitionId to,
                               Duration switch_time) {
        // Record context switch performance
        static std::ofstream context_switch_log("context_switches.log", std::ios::app);
        
        context_switch_log << std::chrono::steady_clock::now().time_since_epoch().count()
                          << "," << from << "," << to << "," 
                          << switch_time.count() << "\n";
    }
    
    // Logging functions
    void logScheduleConfiguration(const MajorFrame& frame) {
        std::ofstream log("schedule_config.log");
        
        log << "Schedule Configuration\n";
        log << "=====================\n";
        log << "Major Frame Duration: " << frame.duration.count() << " us\n";
        log << "Frame Number: " << frame.frame_number << "\n";
        log << "Windows: " << frame.windows.size() << "\n\n";
        
        for (const auto& window : frame.windows) {
            log << "Window:\n";
            log << "  Partition ID: " << window.partition_id << "\n";
            log << "  Offset: " << window.offset.count() << " us\n";
            log << "  Duration: " << window.duration.count() << " us\n";
            log << "  Priority: " << window.priority << "\n";
            log << "  Periodic Start: " << (window.periodic_processing_start ? "Yes" : "No") << "\n\n";
        }
    }
    
    void logSlackReclamation(arinc653::PartitionId partition_id, Duration slack) {
        static std::ofstream slack_log("slack_reclamation.log", std::ios::app);
        
        slack_log << std::chrono::steady_clock::now().time_since_epoch().count()
                 << "," << partition_id << "," << slack.count() << "\n";
    }
    
    void logMemoryProtectionChange(arinc653::PartitionId partition_id) {
        static std::ofstream mpu_log("mpu_changes.log", std::ios::app);
        
        mpu_log << std::chrono::steady_clock::now().time_since_epoch().count()
               << "," << partition_id << "\n";
    }
    
    void generateCertificationReport() {
        if (!evidence_collector_) {
            return;
        }
        
        // Generate comprehensive certification report
        evidence_collector_->exportToXML("scheduler_certification.xml");
        evidence_collector_->exportTiming("scheduler_timing.csv");
        
        // Generate scheduler-specific reports
        generateSchedulerMetricsReport();
        generateResponseTimeAnalysis();
        generateUtilizationReport();
    }
    
    void generateSchedulerMetricsReport() {
        std::ofstream report("scheduler_metrics.txt");
        
        report << "Time Partition Scheduler Metrics\n";
        report << "================================\n\n";
        
        report << "Major Frames Executed: " << major_frame_counter_ << "\n";
        report << "Total Runtime: " << 
               std::chrono::duration_cast<std::chrono::seconds>(
                   std::chrono::steady_clock::now() - scheduler_start_time_).count() 
               << " seconds\n\n";
        
        report << "Partition Statistics:\n";
        for (const auto& context : partition_contexts_) {
            report << "\nPartition " << context.id << ":\n";
            report << "  Activations: " << context.statistics.activations << "\n";
            report << "  Total Execution Time: " << context.statistics.total_execution_time.count() << " us\n";
            report << "  WCET: " << context.statistics.worst_case_execution_time.count() << " us\n";
            report << "  Average Execution Time: " << context.statistics.average_execution_time.count() << " us\n";
            report << "  Deadline Misses: " << context.statistics.deadline_misses << "\n";
            report << "  Budget Overruns: " << context.statistics.budget_overruns << "\n";
            report << "  Max Jitter: " << context.statistics.jitter.count() << " us\n";
        }
    }
    
    void generateResponseTimeAnalysis() {
        std::ofstream report("response_time_analysis.csv");
        
        report << "Partition,Period(us),WCET(us),Response_Time(us),Utilization(%)\n";
        
        for (const auto& context : partition_contexts_) {
            auto response_time = ScheduleValidator::calculate_response_time(
                current_schedule_, context.id);
            
            double utilization = 0.0;
            if (context.window.duration.count() > 0) {
                utilization = (context.statistics.worst_case_execution_time.count() * 100.0) /
                            context.window.duration.count();
            }
            
            report << context.id << ","
                   << context.window.duration.count() << ","
                   << context.statistics.worst_case_execution_time.count() << ","
                   << response_time.count() << ","
                   << std::fixed << std::setprecision(2) << utilization << "\n";
        }
    }
    
    void generateUtilizationReport() {
        std::ofstream report("utilization_report.txt");
        
        report << "CPU Utilization Analysis\n";
        report << "=======================\n\n";
        
        double total_utilization = 0.0;
        Duration total_allocated{0};
        Duration total_used{0};
        
        for (const auto& context : partition_contexts_) {
            total_allocated += context.statistics.allocated_time;
            total_used += context.statistics.total_execution_time;
        }
        
        if (total_allocated.count() > 0) {
            total_utilization = (total_used.count() * 100.0) / total_allocated.count();
        }
        
        report << "Total CPU Utilization: " << std::fixed << std::setprecision(2) 
               << total_utilization << "%\n\n";
        
        if (slack_reclamation_enabled_) {
            report << "Slack Reclamation:\n";
            report << "  Total Slack Reclaimed: " << slack_pool_.available_slack.count() << " us\n";
            report << "  Slack by Partition:\n";
            for (const auto& [partition_id, slack] : slack_pool_.reclaimed_time) {
                report << "    Partition " << partition_id << ": " << slack.count() << " us\n";
            }
        }
    }
};

// TimePartitionScheduler public interface implementations
TimePartitionScheduler::TimePartitionScheduler() 
    : impl_(std::make_unique<Implementation>()) {}

TimePartitionScheduler::~TimePartitionScheduler() = default;

bool TimePartitionScheduler::initialize(
    std::unique_ptr<TimerInterface> timer,
    arinc653::PartitionManager* partition_manager,
    mpu::MPUConfiguration* mpu_config) {
    return impl_->initialize(std::move(timer), partition_manager, mpu_config);
}

bool TimePartitionScheduler::load_schedule(const MajorFrame& major_frame) {
    return impl_->load_schedule(major_frame);
}

bool TimePartitionScheduler::start_scheduling() {
    return impl_->start_scheduling();
}

bool TimePartitionScheduler::stop_scheduling() {
    return impl_->stop_scheduling();
}

void TimePartitionScheduler::schedule_next_partition() {
    impl_->schedule_next_partition();
}

arinc653::PartitionId TimePartitionScheduler::get_current_partition() {
    return impl_->get_current_partition();
}

arinc653::SystemTime TimePartitionScheduler::get_remaining_budget() {
    return impl_->get_remaining_budget();
}

void TimePartitionScheduler::register_pre_switch_hook(ScheduleHook hook) {
    impl_->register_pre_switch_hook(hook);
}

void TimePartitionScheduler::register_post_switch_hook(ScheduleHook hook) {
    impl_->register_post_switch_hook(hook);
}

// ScheduleValidator implementation
ScheduleValidator::ValidationResult ScheduleValidator::validate_schedule(
    const TimePartitionScheduler::MajorFrame& frame) {
    
    ValidationResult result;
    result.valid = true;
    
    // Check major frame duration
    if (frame.duration <= Duration{0}) {
        result.valid = false;
        result.errors.push_back("Major frame duration must be positive");
    }
    
    // Check for window overlaps
    if (!check_window_overlap(frame)) {
        result.valid = false;
        result.errors.push_back("Schedule contains overlapping windows");
    }
    
    // Check window alignment
    if (!check_window_alignment(frame)) {
        result.valid = false;
        result.errors.push_back("Windows are not properly aligned");
    }
    
    // Check minimum window size
    if (!check_minimum_window_size(frame)) {
        result.valid = false;
        result.warnings.push_back("Some windows are below minimum recommended size");
    }
    
    // Calculate utilization
    Duration total_allocated{0};
    std::map<arinc653::PartitionId, Duration> partition_time;
    
    for (const auto& window : frame.windows) {
        total_allocated += window.duration;
        partition_time[window.partition_id] += window.duration;
    }
    
    result.utilization.total_utilization = (total_allocated.count() * 100.0) / 
                                         frame.duration.count();
    
    if (result.utilization.total_utilization > 100.0) {
        result.valid = false;
        result.errors.push_back("Total window allocation exceeds major frame duration");
    }
    
    for (const auto& [partition_id, time] : partition_time) {
        result.utilization.partition_utilization[partition_id] = 
            (time.count() * 100.0) / frame.duration.count();
    }
    
    result.utilization.max_utilization = result.utilization.total_utilization;
    
    return result;
}

bool ScheduleValidator::check_window_overlap(const TimePartitionScheduler::MajorFrame& frame) {
    for (size_t i = 0; i < frame.windows.size(); ++i) {
        for (size_t j = i + 1; j < frame.windows.size(); ++j) {
            const auto& w1 = frame.windows[i];
            const auto& w2 = frame.windows[j];
            
            auto w1_end = w1.offset + w1.duration;
            auto w2_end = w2.offset + w2.duration;
            
            if ((w1.offset < w2_end) && (w2.offset < w1_end)) {
                return false;  // Overlap detected
            }
        }
    }
    return true;
}

bool ScheduleValidator::check_window_alignment(const TimePartitionScheduler::MajorFrame& frame) {
    // Check that windows don't exceed major frame
    for (const auto& window : frame.windows) {
        if (window.offset + window.duration > frame.duration) {
            return false;
        }
    }
    return true;
}

bool ScheduleValidator::check_minimum_window_size(const TimePartitionScheduler::MajorFrame& frame) {
    constexpr Duration MIN_WINDOW_SIZE{1000};  // 1ms minimum
    
    for (const auto& window : frame.windows) {
        if (window.duration < MIN_WINDOW_SIZE) {
            return false;
        }
    }
    return true;
}

Duration ScheduleValidator::calculate_response_time(
    const TimePartitionScheduler::MajorFrame& frame,
    arinc653::PartitionId partition_id) {
    
    // Find all windows for this partition
    std::vector<const TimePartitionScheduler::ScheduleWindow*> partition_windows;
    for (const auto& window : frame.windows) {
        if (window.partition_id == partition_id) {
            partition_windows.push_back(&window);
        }
    }
    
    if (partition_windows.empty()) {
        return Duration{0};
    }
    
    // Calculate worst-case response time
    // This is simplified - actual calculation would be more complex
    Duration max_response{0};
    
    for (size_t i = 0; i < partition_windows.size(); ++i) {
        Duration response = partition_windows[i]->offset;
        
        // Add interference from higher priority partitions
        for (const auto& window : frame.windows) {
            if (window.priority > partition_windows[i]->priority &&
                window.offset < partition_windows[i]->offset) {
                response += window.duration;
            }
        }
        
        if (response > max_response) {
            max_response = response;
        }
    }
    
    return max_response;
}

} // namespace scheduler
} // namespace autopilot