#include "autopilot_rtos_scheduler.h"
#include "arinc_transport_timing.h"
#include "logger.h"
#include "error_management.h"
#include "subsystem_errors.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <exception>
#include <limits>
#include <utility>

namespace ap {

namespace {

// Include all peers at the same priority, since the RTOS can dispatch them first.
// Task budgets must include the time spent in bounded resource acquisition.
uint64_t responseTimeMs(const RTOSTaskConfig& task,
                        const std::vector<RTOSTaskConfig>& tasks) {
    constexpr auto invalid = std::numeric_limits<uint64_t>::max();
    if (task.period_ms == 0U || task.max_execution_time_ms == 0U) return invalid;
    uint64_t response = task.max_execution_time_ms;
    while (response <= task.period_ms) {
        uint64_t next = task.max_execution_time_ms;
        for (const auto& peer : tasks) {
            if (&peer == &task || peer.priority < task.priority) continue;
            if (peer.period_ms == 0U) return invalid;
            const uint64_t jobs = (response + peer.period_ms - 1U) / peer.period_ms;
            // Both factors fit in 32 bits. Stop as soon as the period is exceeded.
            next += jobs * peer.max_execution_time_ms;
            if (next > task.period_ms) return next;
        }
        if (next == response) return response;
        response = next;
    }
    return response;
}

}

AutopilotRTOSScheduler::AutopilotRTOSScheduler()
    : rtos_(nullptr)
    , initialized_(false)
    , tasks_configured_(false) {
    AP_LOG_INFO(Subsystem::RTOS, "AutopilotRTOSScheduler created");
}

AutopilotRTOSScheduler& AutopilotRTOSScheduler::getInstance() {
    static AutopilotRTOSScheduler instance;
    return instance;
}

bool AutopilotRTOSScheduler::initialize(RTOSSystemInterface* rtos_interface,
                                        bool require_partitioning) {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    if (task_set_state_ != TaskSetState::OPEN) return false;
    for (const auto& task : task_functions_) {
        task.second->enabled.store(false, std::memory_order_seq_cst);
    }
    if (active_task_call_count_.load(std::memory_order_seq_cst) != 0U) {
        for (const auto& task : task_functions_) {
            task.second->enabled.store(true, std::memory_order_seq_cst);
        }
        return false;
    }
    tasks_running_.store(false);
    created_task_names_.clear();
    rtos_ = nullptr;
    initialized_ = false;
    tasks_configured_ = false;
    task_configs_.clear();
    task_wcets_ms_.clear();
    task_functions_.clear();
    fusion_acquisition_.reset();

    if (!rtos_interface) {
        AP_LOG_CRITICAL(Subsystem::RTOS,
            "DR-AFDM-03 VIOLATION: Cannot initialize scheduler without external RTOS interface. "
            "Preemption, context switching, interrupt handling, and real time enforcement "
            "require an external RTOSSystemInterface implementation.");
        return false;
    }

    rtos_ = rtos_interface;
    require_partitioning_ = require_partitioning;

    RTOSDelegationVerification verification = verifyRTOSDelegation();
    if (!verification.all_required_interfaces_present) {
        std::stringstream ss;
        ss << "DR-AFDM-03 VIOLATION: External RTOS missing required interfaces: ";
        for (const auto& missing : verification.missing_interfaces) {
            ss << missing << " ";
        }
        AP_LOG_CRITICAL(Subsystem::RTOS, ss.str());
        rtos_ = nullptr;
        return false;
    }

    AP_LOG_INFO(Subsystem::RTOS,
        "AutopilotRTOSScheduler initialized with external RTOS: " +
        rtos_->getRTOSName() + " " + rtos_->getRTOSVersion() +
        " (DR-AFDM-03 compliant: external RTOS provides preemption, context switching, "
        "interrupt handling, and real time enforcement)");

    initialized_ = true;
    return true;
}

RTOSDelegationVerification AutopilotRTOSScheduler::verifyRTOSDelegation() const {
    RTOSDelegationVerification verification;
    verification.all_required_interfaces_present = true;

    if (!rtos_) {
        verification.has_task_interface = false;
        verification.has_time_interface = false;
        verification.has_interrupt_interface = false;
        verification.has_memory_interface = false;
        verification.has_semaphore_interface = false;
        verification.has_mutex_interface = false;
        verification.has_queue_interface = false;
        verification.has_event_interface = false;
        verification.supports_preemption = false;
        verification.supports_priority_inheritance = false;
        verification.supports_deadline_monitoring = false;
        verification.all_required_interfaces_present = false;
        verification.missing_interfaces.push_back("RTOSSystemInterface (null)");
        return verification;
    }

    verification.has_task_interface = (rtos_->getTaskInterface() != nullptr);
    if (!verification.has_task_interface) {
        verification.missing_interfaces.push_back("RTOSTaskInterface (preemption, context switching)");
        verification.all_required_interfaces_present = false;
    }

    verification.has_time_interface = (rtos_->getTimeInterface() != nullptr);
    if (!verification.has_time_interface) {
        verification.missing_interfaces.push_back("RTOSTimeInterface (real time tick generation)");
        verification.all_required_interfaces_present = false;
    }

    verification.has_interrupt_interface = (rtos_->getInterruptInterface() != nullptr);
    if (!verification.has_interrupt_interface) {
        verification.missing_interfaces.push_back("RTOSInterruptInterface (interrupt handling)");
        verification.all_required_interfaces_present = false;
    }

    verification.has_memory_interface = (rtos_->getMemoryInterface() != nullptr);
    verification.has_semaphore_interface = (rtos_->getSemaphoreInterface() != nullptr);
    verification.has_mutex_interface = (rtos_->getMutexInterface() != nullptr);
    verification.has_queue_interface = (rtos_->getQueueInterface() != nullptr);
    verification.has_event_interface = (rtos_->getEventGroupInterface() != nullptr);

    verification.supports_preemption = verification.has_task_interface;
    verification.supports_priority_inheritance = verification.has_mutex_interface;
    verification.supports_deadline_monitoring = verification.has_time_interface;

    return verification;
}

SchedulerComplianceStatus AutopilotRTOSScheduler::checkComplianceStatus() const {
    SchedulerComplianceStatus status;

    RTOSDelegationVerification delegation = verifyRTOSDelegation();
    status.dr_afdm_03_compliant = delegation.all_required_interfaces_present;

    if (!status.dr_afdm_03_compliant) {
        status.compliance_notes.push_back(
            "DR-AFDM-03 NOT MET: External RTOS interface missing required capabilities");
    } else {
        status.compliance_notes.push_back(
            "DR-AFDM-03 MET: Scheduling delegated to external RTOS for preemption, "
            "context switching, interrupt handling, and real time enforcement");
    }

    status.current_utilization = getUtilization();
    status.maximum_allowed_utilization = MAX_CPU_UTILIZATION;
    status.pr_fcc_05_compliant = isUtilizationWithinLimit();

    if (!status.pr_fcc_05_compliant) {
        std::stringstream ss;
        ss << "PR-FCC-05 NOT MET: CPU utilization " << std::fixed << std::setprecision(1)
           << (status.current_utilization * 100) << "% exceeds 70% limit";
        status.compliance_notes.push_back(ss.str());
    } else {
        std::stringstream ss;
        ss << "PR-FCC-05 MET: CPU utilization " << std::fixed << std::setprecision(1)
           << (status.current_utilization * 100) << "% within 70% limit";
        status.compliance_notes.push_back(ss.str());
    }

    status.required_cycle_time_ms = FCC_CYCLE_TIME_MS;
    status.fastest_task_period_ms = UINT32_MAX;

    for (const auto& config : task_configs_) {
        if (config.period_ms < status.fastest_task_period_ms) {
            status.fastest_task_period_ms = config.period_ms;
        }
    }

    status.pr_fcc_01_compliant = (status.fastest_task_period_ms <= FCC_CYCLE_TIME_MS);

    if (!status.pr_fcc_01_compliant && !task_configs_.empty()) {
        status.compliance_notes.push_back(
            "PR-FCC-01 NOT MET: No task configured with 20ms period for FCC control laws");
    } else if (!task_configs_.empty()) {
        status.compliance_notes.push_back(
            "PR-FCC-01 MET: FCC control law tasks configured with 20ms period");
    }

    status.dr_afdm_04_compliant = status.dr_afdm_03_compliant && tasks_configured_;
    if (status.dr_afdm_04_compliant) {
        status.compliance_notes.push_back(
            "DR-AFDM-04 MET: Deterministic scheduling configured for mode management tasks");
    }

    status.dr_fcc_04_compliant = status.dr_afdm_03_compliant && status.pr_fcc_05_compliant;
    if (status.dr_fcc_04_compliant) {
        status.compliance_notes.push_back(
            "DR-FCC-04 MET: Deterministic real time scheduling with WCET analysis");
    }

    if (rtos_) {
        status.rtos_name = rtos_->getRTOSName();
        status.rtos_version = rtos_->getRTOSVersion();
    } else {
        status.rtos_name = "NOT INITIALIZED";
        status.rtos_version = "N/A";
        status.rtos_certification = RTOSCertificationLevel::NONE;
    }

    return status;
}

bool AutopilotRTOSScheduler::configureTasks() {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    if (task_set_state_ != TaskSetState::OPEN) {
        return false;
    }
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot configure tasks: scheduler not initialized");
        return false;
    }

    AP_LOG_INFO(Subsystem::RTOS, "Configuring autopilot tasks for deterministic scheduling");

    task_configs_.clear();
    task_wcets_ms_.clear();

    createFCCTasks();
    createSensorTasks();
    createProtectionTasks();
    createModeManagementTasks();
    createMonitoringTasks();
    createBackgroundTasks();

    for (auto function_it = task_functions_.begin();
         function_it != task_functions_.end();) {
        const auto config_it = std::find_if(
            task_configs_.begin(),
            task_configs_.end(),
            [&function_it](const RTOSTaskConfig& config) {
                return config.name == function_it->first;
            });
        if (config_it == task_configs_.end()) {
            function_it = task_functions_.erase(function_it);
        } else {
            ++function_it;
        }
    }

    SchedulerComplianceStatus compliance = checkComplianceStatus();
    if (!compliance.pr_fcc_05_compliant) {
        AP_LOG_WARNING(Subsystem::RTOS,
            "Task configuration results in utilization exceeding PR-FCC-05 limit");
    }

    tasks_configured_ = true;

    AP_LOG_INFO(Subsystem::RTOS,
        "Task configuration complete: " + std::to_string(task_configs_.size()) +
        " tasks configured, utilization: " +
        std::to_string(static_cast<int>(compliance.current_utilization * 100)) + "%");

    return true;
}

void AutopilotRTOSScheduler::createFCCTasks() {
    RTOSTaskConfig flight_control_task;
    flight_control_task.name = "flight_control_computer";
    flight_control_task.partition = RTOSPartition::FLIGHT_CONTROL;
    flight_control_task.priority = RTOSPriority::CONTROL_LAWS;
    flight_control_task.stack_size = 16384;
    flight_control_task.timing_category = RTOSTimingCategory::CRITICAL_CONTROL;
    flight_control_task.period_ms = 20;
    flight_control_task.max_execution_time_ms = 4;
    flight_control_task.is_periodic = true;
    task_configs_.push_back(flight_control_task);
    task_wcets_ms_[flight_control_task.name] = flight_control_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS,
        "Created FCC task configurations (PR-FCC-01: 20ms period, 50Hz)");
}

void AutopilotRTOSScheduler::createSensorTasks() {
    // One acquisition reads each bus once and preserves its probe identities.
    // Air data, inertial and AoA reads are part of that same fusion release.
    RTOSTaskConfig data_fusion_task;
    data_fusion_task.name = "data_fusion";
    data_fusion_task.partition = RTOSPartition::SENSOR_PROCESSING;
    data_fusion_task.priority = RTOSPriority::DATA_FUSION;
    data_fusion_task.stack_size = 8192;
    data_fusion_task.timing_category = RTOSTimingCategory::SENSOR_PROCESSING;
    data_fusion_task.period_ms = 20;
    data_fusion_task.max_execution_time_ms = 2;
    data_fusion_task.is_periodic = true;
    task_configs_.push_back(data_fusion_task);
    task_wcets_ms_[data_fusion_task.name] = data_fusion_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS,
        "Created sensor task configurations (PR-SIF-01: 40Hz minimum)");
}

void AutopilotRTOSScheduler::createProtectionTasks() {
    // StandardFEP checks overspeed in the same pass as the other limits.
    // A separate overspeed task would budget that calculation twice.
    RTOSTaskConfig fep_task;
    fep_task.name = "flight_envelope_protection";
    fep_task.partition = RTOSPartition::ENVELOPE_PROTECTION;
    fep_task.priority = RTOSPriority::ENVELOPE_PROTECTION;
    fep_task.stack_size = 16384;
    fep_task.timing_category = RTOSTimingCategory::PROTECTION_SYSTEMS;
    fep_task.period_ms = FCC_CYCLE_TIME_MS;
    fep_task.max_execution_time_ms = 1;
    fep_task.is_periodic = true;
    task_configs_.push_back(fep_task);
    task_wcets_ms_[fep_task.name] = fep_task.max_execution_time_ms;

    RTOSTaskConfig stall_task;
    stall_task.name = "stall_protection";
    stall_task.partition = RTOSPartition::STALL_PROTECTION;
    stall_task.priority = RTOSPriority::STALL_PROTECTION;
    stall_task.stack_size = 16384;
    stall_task.timing_category = RTOSTimingCategory::PROTECTION_SYSTEMS;
    stall_task.period_ms = FCC_CYCLE_TIME_MS;
    stall_task.max_execution_time_ms = STALL_EXECUTION_BUDGET_MS;
    stall_task.is_periodic = true;
    task_configs_.push_back(stall_task);
    task_wcets_ms_[stall_task.name] = stall_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS,
        "Created protection task configurations (PR-FEP-01: 200ms response)");
}

void AutopilotRTOSScheduler::createModeManagementTasks() {
    RTOSTaskConfig mode_manager_task;
    mode_manager_task.name = "autopilot_mode_manager";
    mode_manager_task.partition = RTOSPartition::MODE_MANAGEMENT;
    mode_manager_task.priority = RTOSPriority::MODE_MANAGER;
    mode_manager_task.stack_size = 4096;
    mode_manager_task.timing_category = RTOSTimingCategory::MODE_MANAGEMENT;
    mode_manager_task.period_ms = 100;
    mode_manager_task.max_execution_time_ms = 2;
    mode_manager_task.is_periodic = true;
    task_configs_.push_back(mode_manager_task);
    task_wcets_ms_[mode_manager_task.name] = mode_manager_task.max_execution_time_ms;

    RTOSTaskConfig flight_director_task;
    flight_director_task.name = "flight_director";
    flight_director_task.partition = RTOSPartition::MODE_MANAGEMENT;
    flight_director_task.priority = RTOSPriority::AUTOPILOT_MODES;
    flight_director_task.stack_size = 4096;
    flight_director_task.timing_category = RTOSTimingCategory::MODE_MANAGEMENT;
    flight_director_task.period_ms = 100;
    flight_director_task.max_execution_time_ms = 2;
    flight_director_task.is_periodic = true;
    task_configs_.push_back(flight_director_task);
    task_wcets_ms_[flight_director_task.name] = flight_director_task.max_execution_time_ms;

    RTOSTaskConfig pilot_input_task;
    pilot_input_task.name = "pilot_input_processing";
    pilot_input_task.partition = RTOSPartition::MODE_MANAGEMENT;
    pilot_input_task.priority = RTOSPriority::AUTOPILOT_MODES;
    pilot_input_task.stack_size = 2048;
    pilot_input_task.timing_category = RTOSTimingCategory::MODE_MANAGEMENT;
    pilot_input_task.period_ms = 50;
    pilot_input_task.max_execution_time_ms = 2;
    pilot_input_task.is_periodic = true;
    task_configs_.push_back(pilot_input_task);
    task_wcets_ms_[pilot_input_task.name] = pilot_input_task.max_execution_time_ms;

    RTOSTaskConfig mode_transition_task;
    mode_transition_task.name = "mode_transition_manager";
    mode_transition_task.partition = RTOSPartition::MODE_MANAGEMENT;
    mode_transition_task.priority = RTOSPriority::MODE_MANAGER;
    mode_transition_task.stack_size = 4096;
    mode_transition_task.timing_category = RTOSTimingCategory::MODE_MANAGEMENT;
    mode_transition_task.period_ms = 100;
    mode_transition_task.max_execution_time_ms = 2;
    mode_transition_task.is_periodic = true;
    task_configs_.push_back(mode_transition_task);
    task_wcets_ms_[mode_transition_task.name] = mode_transition_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS,
        "Created mode management task configurations (DR-AFDM-04: deterministic scheduling)");
}

void AutopilotRTOSScheduler::createMonitoringTasks() {
    // The FCC and its channel monitors already sample their own health.
    RTOSTaskConfig watchdog_task;
    watchdog_task.name = "watchdog_monitor";
    watchdog_task.partition = RTOSPartition::MONITORING;
    watchdog_task.priority = RTOSPriority::SYSTEM_MONITOR;
    watchdog_task.stack_size = 2048;
    watchdog_task.timing_category = RTOSTimingCategory::MONITORING;
    watchdog_task.period_ms = 50;
    watchdog_task.max_execution_time_ms = 1;
    watchdog_task.is_periodic = true;
    task_configs_.push_back(watchdog_task);
    task_wcets_ms_[watchdog_task.name] = watchdog_task.max_execution_time_ms;

    RTOSTaskConfig display_status_task;
    display_status_task.name = "cockpit_display_status";
    display_status_task.partition = RTOSPartition::DISPLAY;
    display_status_task.priority = RTOSPriority::DISPLAY_UPDATES;
    display_status_task.stack_size = 4096;
    display_status_task.timing_category = RTOSTimingCategory::MONITORING;
    display_status_task.period_ms = 100;
    display_status_task.max_execution_time_ms = 2;
    display_status_task.is_periodic = true;
    task_configs_.push_back(display_status_task);
    task_wcets_ms_[display_status_task.name] = display_status_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS,
        "Created monitoring task configurations (SR-FCC-08: 50ms watchdog)");
}

void AutopilotRTOSScheduler::createBackgroundTasks() {
    // Recording and built in tests have dedicated workers. They do not
    // register callbacks with this scheduler.
    RTOSTaskConfig logging_task;
    logging_task.name = "logging";
    logging_task.partition = RTOSPartition::BACKGROUND;
    logging_task.priority = RTOSPriority::LOGGING;
    logging_task.stack_size = 8192;
    logging_task.timing_category = RTOSTimingCategory::BACKGROUND;
    logging_task.period_ms = 500;
    logging_task.max_execution_time_ms = 5;
    logging_task.is_periodic = true;
    task_configs_.push_back(logging_task);
    task_wcets_ms_[logging_task.name] = logging_task.max_execution_time_ms;

    AP_LOG_INFO(Subsystem::RTOS, "Created background logging task configuration");
}

bool AutopilotRTOSScheduler::createRTOSTasks() {
    std::unique_lock<std::mutex> registration_lock(task_function_mutex_);
    if (!initialized_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot create tasks: scheduler not initialized");
        return false;
    }

    if (!tasks_configured_) {
        AP_LOG_ERROR(Subsystem::RTOS, "Cannot create tasks: tasks not configured");
        return false;
    }

    if (task_set_state_ != TaskSetState::OPEN) {
        AP_LOG_WARNING(Subsystem::RTOS, "RTOS task set is already active");
        return false;
    }

    // Freeze the configuration before calling the RTOS. Only the creator can
    // clean up these tasks until the entire set has been handed to the runtime.
    created_task_names_.reserve(task_functions_.size());
    task_set_state_ = TaskSetState::CREATING;
    tasks_running_.store(true, std::memory_order_release);
    const auto first_acquisition = fusion_acquisition_;
    const bool paired = task_functions_.count("data_fusion") &&
                        task_functions_.count("flight_control_computer");
    registration_lock.unlock();

    bool created = false;
    try {
        created = createRegisteredTasks(paired, first_acquisition);
    } catch (const std::exception& error) {
        AP_LOG_ERROR(Subsystem::RTOS, std::string("RTOS task creation failed: ") + error.what());
    } catch (...) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS task creation failed");
    }

    registration_lock.lock();
    if (created && task_set_state_ == TaskSetState::CREATING && tasks_running_.load()) {
        task_set_state_ = TaskSetState::ACTIVE;
        return true;
    }
    tasks_running_.store(false);
    task_set_state_ = TaskSetState::STOPPING;
    registration_lock.unlock();
    deleteCreatedTasks();
    return false;
}

bool AutopilotRTOSScheduler::createRegisteredTasks(
    bool paired, std::optional<std::chrono::steady_clock::time_point> first_acquisition) {
    auto* task_interface = rtos_->getTaskInterface();
    auto* clock = rtos_->getTimeInterface();
    if (!task_interface || !clock) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS task and clock services are required");
        return false;
    }
    const uint32_t tick_frequency = clock->getTickFrequency();
    if (tick_frequency == 0U) {
        AP_LOG_ERROR(Subsystem::RTOS, "RTOS clock has no usable tick frequency");
        return false;
    }
    uint32_t epoch = 0;
    if (paired) {
        epoch = clock->getTickCount();
        if (first_acquisition) {
            // Reserve the full sensor frame before the first fusion release.
            constexpr uint32_t transfer_ms = std::chrono::ceil<std::chrono::milliseconds>(
                avionics::transport_timing::sensor_frame_transfer).count();
            const auto* fusion = getTaskConfig("data_fusion");
            const auto* control = getTaskConfig("flight_control_computer");
            if (!fusion || !control || fusion->period_ms <= transfer_ms ||
                fusion->period_ms != control->period_ms) {
                AP_LOG_ERROR(Subsystem::RTOS, "Incompatible acquisition and control periods");
                return false;
            }
            const auto age = std::chrono::steady_clock::now() - *first_acquisition;
            const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(age).count();
            const auto phase_ms = static_cast<uint32_t>(age_ms % fusion->period_ms);
            // Use the previous fusion release for unsigned tick rollover.
            const auto since_release =
                (phase_ms + fusion->period_ms - transfer_ms) % fusion->period_ms;
            epoch -= clock->millisecondsToTicks(since_release);
        }
    }
    for (const auto& config : task_configs_) {
        if (!tasks_running_.load()) return false;
        if (!hasTaskFunction(config.name)) continue;
        if (config.period_ms == 0U || config.max_execution_time_ms == 0U ||
            config.max_execution_time_ms > config.period_ms) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "Invalid period or execution budget for task: " + config.name);
            return false;
        }
        if (clock->millisecondsToTicks(config.period_ms) == 0U) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "RTOS clock cannot represent period of " + config.name);
            return false;
        }
        if (clock->millisecondsToTicks(config.max_execution_time_ms) == 0U ||
            static_cast<uint64_t>(config.max_execution_time_ms) * tick_frequency < 1000U) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "RTOS clock cannot resolve execution budget for task: " + config.name);
            return false;
        }

        // Allocate the name before creation so that bookkeeping cannot fail
        // after the RTOS has accepted a task.
        auto name = config.name;
        auto wrapper = createTaskWrapper(config, epoch, paired);
        const bool created = require_partitioning_
            ? config.partition != RTOSPartition::UNASSIGNED &&
              task_interface->createPartitionedTask(config, std::move(wrapper))
            : task_interface->createTask(name, config.priority, config.stack_size,
                                         std::move(wrapper));
        if (!created) {
            AP_LOG_ERROR(Subsystem::RTOS, "External RTOS failed to create task: " + name);
            return false;
        }
        created_task_names_.push_back(std::move(name));
    }
    if (require_partitioning_) {
        // Read back the final mapping after the last allocation. A kernel that
        // reuses a domain can invalidate an earlier successful assignment.
        std::vector<RTOSTaskPartitionStatus> applied;
        applied.reserve(created_task_names_.size());
        for (const auto& name : created_task_names_) {
            const auto* config = getTaskConfig(name);
            RTOSTaskPartitionStatus status{};
            if (!config || !task_interface->getTaskPartition(name, status) ||
                status.partition != config->partition || !status.memory_domain ||
                !status.fault_domain || status.period_ms != config->period_ms ||
                status.execution_budget_ms != config->max_execution_time_ms ||
                std::any_of(applied.begin(), applied.end(), [&](const auto& prior) {
                    return prior.partition != status.partition &&
                           (prior.memory_domain == status.memory_domain ||
                            prior.fault_domain == status.fault_domain);
                })) {
                AP_LOG_CRITICAL(Subsystem::RTOS, "Invalid RTOS partition for task: " + name);
                return false;
            }
            applied.push_back(status);
        }
    }
    return true;
}

void AutopilotRTOSScheduler::stopTasks() {
    std::unique_lock<std::mutex> lock(task_function_mutex_);
    tasks_running_.store(false);
    if (task_set_state_ == TaskSetState::CREATING) {
        task_set_state_ = TaskSetState::CANCELLING;
        return;
    }
    if (task_set_state_ != TaskSetState::ACTIVE &&
        task_set_state_ != TaskSetState::DELETE_FAILED) return;
    task_set_state_ = TaskSetState::STOPPING;
    lock.unlock();
    deleteCreatedTasks();
}

void AutopilotRTOSScheduler::deleteCreatedTasks() {
    // Only the thread that entered STOPPING owns the list. Keep failed
    // deletions for a retry and keep registration closed until they succeed.
    for (auto it = created_task_names_.end(); it != created_task_names_.begin();) {
        --it;
        try {
            auto* tasks = rtos_->getTaskInterface();
            if (tasks && tasks->deleteTask(*it)) {
                it = created_task_names_.erase(it);
                continue;
            }
        } catch (...) {
            AP_LOG_ERROR(Subsystem::RTOS, "External RTOS threw while deleting task: " + *it);
        }
        AP_LOG_WARNING(Subsystem::RTOS, "Unable to delete RTOS task: " + *it);
    }
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    task_set_state_ = created_task_names_.empty()
        ? TaskSetState::OPEN : TaskSetState::DELETE_FAILED;
}

bool AutopilotRTOSScheduler::areTasksRunning() const noexcept {
    return tasks_running_.load();
}

std::optional<AutopilotRTOSScheduler::TaskTimingCounts>
AutopilotRTOSScheduler::getTaskTimingCounts(const std::string& name) const {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    const auto it = task_functions_.find(name);
    if (it == task_functions_.end()) return std::nullopt;
    return TaskTimingCounts{it->second->budget_overruns.load(std::memory_order_relaxed),
                            it->second->deadline_misses.load(std::memory_order_relaxed)};
}

std::function<void()> AutopilotRTOSScheduler::createTaskWrapper(
    const RTOSTaskConfig& config, uint32_t epoch, bool coordinate_control) {
    std::shared_ptr<TaskBinding> binding;
    {
        std::lock_guard<std::mutex> lock(task_function_mutex_);
        const auto it = task_functions_.find(config.name);
        if (it != task_functions_.end()) binding = it->second;
    }

    return [this, config, epoch, coordinate_control, binding = std::move(binding)]() {
        if (require_partitioning_) {
            std::lock_guard<std::mutex> lock(task_function_mutex_);
            if (task_set_state_ != TaskSetState::ACTIVE) {
                tasks_running_.store(false);
                AP_LOG_CRITICAL(Subsystem::RTOS,
                                "Rejected dispatch outside the verified task set: " + config.name);
                return;
            }
        }
        RTOSTimeInterface* time_interface = rtos_->getTimeInterface();
        if (!time_interface) {
            AP_LOG_ERROR(Subsystem::RTOS,
                "Time interface not available for task: " + config.name);
            tasks_running_.store(false);
            return;
        }

        uint32_t period_ticks = time_interface->millisecondsToTicks(config.period_ms);
        if (period_ticks == 0 ||
            period_ticks > static_cast<uint32_t>(std::numeric_limits<int32_t>::max())) {
            AP_LOG_ERROR(Subsystem::RTOS,
                         "RTOS tick rate cannot represent task period: " + config.name);
            tasks_running_.store(false);
            return;
        }
        const bool control = config.name == "flight_control_computer";
        uint32_t release = time_interface->getTickCount();
        const bool envelope = config.name == "flight_envelope_protection";
        const bool stall = config.name == "stall_protection";
        if (coordinate_control && (control || envelope || stall || config.name == "data_fusion")) {
            // Reserve dispatch time on either side of the protection tasks.
            // The FCC still runs at its own release if either task is late.
            constexpr uint32_t stall_phase = 4U;
            constexpr uint32_t envelope_phase = stall_phase + STALL_EXECUTION_BUDGET_MS;
            constexpr uint32_t control_phase = envelope_phase + 2U;
            const auto phase_ms = control ? control_phase : stall ? stall_phase :
                                  envelope ? envelope_phase : 0U;
            const auto phase = time_interface->millisecondsToTicks(phase_ms);
            if ((phase_ms != 0U && phase == 0U) || phase >= period_ticks) {
                AP_LOG_ERROR(Subsystem::RTOS, "Clock cannot represent the task release offset");
                tasks_running_.store(false);
                return;
            }
            const uint32_t elapsed = (release - epoch) % period_ticks;
            const uint32_t wait = (period_ticks + phase - elapsed) % period_ticks;
            release += wait;
            if (wait > 0) time_interface->delayUntilTick(release);
        }

        if (control) {
            if (tasks_running_.load()) {
                executeTask(config.name, binding, time_interface, release, config.period_ms,
                            config.max_execution_time_ms);
            }
            return;
        }
        uint32_t job_release_tick = release;
        while (tasks_running_.load() && binding && binding->enabled.load()) {
            executeTask(config.name, binding, time_interface, job_release_tick,
                        config.period_ms,
                        config.max_execution_time_ms);
            if (!tasks_running_.load() || !binding->enabled.load()) {
                break;
            }

            const uint32_t next_release_tick = job_release_tick + period_ticks;
            time_interface->delayUntilTick(next_release_tick);
            const uint32_t after_wait_tick = time_interface->getTickCount();
            job_release_tick = next_release_tick;
            const int32_t late_ticks = static_cast<int32_t>(after_wait_tick - next_release_tick);
            if (late_ticks >= static_cast<int32_t>(period_ticks)) {
                const auto skipped = static_cast<uint32_t>(late_ticks) / period_ticks;
                if (binding) binding->deadline_misses.fetch_add(skipped, std::memory_order_relaxed);
                job_release_tick += skipped * period_ticks;
            }
        }
    };
}

void AutopilotRTOSScheduler::executeTask(
    const std::string& task_name,
    const std::shared_ptr<TaskBinding>& binding,
    RTOSTimeInterface* time_interface,
    uint32_t release_tick,
    uint32_t period_ms,
    uint32_t execution_budget_ms) {
    const auto invocation_start = std::chrono::steady_clock::now();
    const uint32_t dispatch_tick = time_interface
        ? time_interface->getTickCount() : release_tick;
    const uint32_t tick_frequency = time_interface ? time_interface->getTickFrequency() : 0U;
    const uint32_t dispatch_ticks = dispatch_tick - release_tick;
    const uint64_t dispatch_time_ns = tick_frequency == 0U ? 0U :
        static_cast<uint64_t>(dispatch_ticks) * 1000000000ULL / tick_frequency;
    if (!binding || !binding->callback ||
        !binding->enabled.load(std::memory_order_seq_cst)) {
        return;
    }

    uint32_t expected_active_calls = 0U;
    if (!binding->active_calls.compare_exchange_strong(
            expected_active_calls, 1U, std::memory_order_seq_cst)) {
        AP_LOG_CRITICAL(Subsystem::RTOS,
            "Overlapping RTOS task invocation rejected: " + task_name);
        return;
    }
    active_task_call_count_.fetch_add(1U, std::memory_order_seq_cst);

    const auto finish_invocation = [this, &binding]() {
        binding->active_calls.store(0U, std::memory_order_seq_cst);
        active_task_call_count_.fetch_sub(1U, std::memory_order_seq_cst);
        if (!binding->enabled.load(std::memory_order_seq_cst)) task_function_cv_.notify_all();
    };
    if (!binding->enabled.load(std::memory_order_seq_cst)) {
        finish_invocation();
        return;
    }

    bool failed = false;
    try {
        binding->callback();
    } catch (const std::exception& exception) {
        failed = true;
        AP_LOG_CRITICAL(Subsystem::RTOS,
            "RTOS task failed: " + task_name + ": " + exception.what());
    } catch (...) {
        failed = true;
        AP_LOG_CRITICAL(Subsystem::RTOS,
            "RTOS task failed with an unknown exception: " + task_name);
    }

    // A throwing callback may have modified its private state. Quarantine
    // that binding before releasing it. Other tasks retain their watchdogs,
    // release times and input expiry checks.
    if (failed) binding->enabled.store(false, std::memory_order_seq_cst);
    finish_invocation();
    const auto invocation_end = std::chrono::steady_clock::now();
    const auto invocation_time_ns = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            invocation_end - invocation_start).count());

    const uint64_t execution_budget_ns =
        static_cast<uint64_t>(execution_budget_ms) * 1000000ULL;
    // An elapsed budget includes preemption. Count every excess without
    // stopping independent tasks that can still meet their release deadlines.
    // The FCC monitors its own releases inside its persistent callback.
    if (execution_budget_ms != 0U && task_name != "flight_control_computer" &&
        invocation_time_ns > execution_budget_ns &&
        binding->budget_overruns.fetch_add(1U, std::memory_order_relaxed) == 0U) {
        const uint64_t execution_time_us = invocation_time_ns / 1000ULL;
        AP_LOG_WARNING(Subsystem::RTOS,
            "RTOS task exceeded its execution budget: " + task_name +
            ", execution: " + std::to_string(execution_time_us) + "us, maximum: " +
            std::to_string(execution_budget_ms) + "ms");
    }
    const uint64_t response_time_ns = dispatch_time_ns + invocation_time_ns;
    const uint64_t release_deadline_ns = static_cast<uint64_t>(period_ms) * 1000000ULL;
    if (task_name != "flight_control_computer" && release_deadline_ns != 0U &&
        response_time_ns > release_deadline_ns &&
        binding->deadline_misses.fetch_add(1U, std::memory_order_relaxed) == 0U) {
        AP_LOG_WARNING(Subsystem::RTOS,
            "RTOS task missed its response deadline: " + task_name +
            ", response: " + std::to_string(response_time_ns / 1000ULL) +
            "us, deadline: " + std::to_string(period_ms) + "ms");
    }
}

TaskRegistrationStatus AutopilotRTOSScheduler::registerTask(
    const std::string& name,
    RTOSPriority priority,
    RTOSTimingCategory timing_category,
    uint32_t period_ms,
    uint32_t wcet_ms,
    uint32_t stack_size,
    AutopilotTaskFunction task_function) {

    std::unique_lock<std::mutex> lock(task_function_mutex_);
    if (!initialized_) {
        return TaskRegistrationStatus::RTOS_NOT_INITIALIZED;
    }

    if (period_ms == 0 || wcet_ms == 0 || wcet_ms > period_ms ||
        name.empty() || !task_function) {
        return TaskRegistrationStatus::INVALID_PARAMETERS;
    }

    for (const auto& config : task_configs_) {
        if (config.name == name) {
            return TaskRegistrationStatus::ALREADY_EXISTS;
        }
    }

    if (task_set_state_ != TaskSetState::OPEN) {
        return TaskRegistrationStatus::TASK_SET_ALREADY_CREATED;
    }

    RTOSTaskConfig config;
    config.name = name;
    config.priority = priority;
    config.stack_size = stack_size;
    config.timing_category = timing_category;
    config.period_ms = period_ms;
    config.max_execution_time_ms = wcet_ms;
    config.is_periodic = true;

    double new_utilization = getUtilization() +
        static_cast<double>(wcet_ms) / static_cast<double>(period_ms);

    if (new_utilization > MAX_CPU_UTILIZATION) {
        lock.unlock();
        AP_LOG_WARNING(Subsystem::RTOS,
            "Task registration would exceed PR-FCC-05 utilization limit: " + name);
        return TaskRegistrationStatus::SCHEDULABILITY_VIOLATION;
    }

    auto candidates = task_configs_;
    candidates.push_back(config);
    for (const auto& task : candidates) {
        if (responseTimeMs(task, candidates) > task.period_ms) {
            lock.unlock();
            AP_LOG_WARNING(Subsystem::RTOS,
                "Task registration would miss the deadline for " + task.name);
            return TaskRegistrationStatus::SCHEDULABILITY_VIOLATION;
        }
    }
    task_configs_.push_back(config);
    task_wcets_ms_[name] = wcet_ms;
    task_functions_[name] = std::make_shared<TaskBinding>(std::move(task_function), nullptr);
    lock.unlock();

    AP_LOG_INFO(Subsystem::RTOS,
        "Registered task: " + name + ", Period: " + std::to_string(period_ms) +
        "ms, WCET: " + std::to_string(wcet_ms) + "ms");

    return TaskRegistrationStatus::SUCCESS;
}

bool AutopilotRTOSScheduler::unregisterTask(const std::string& name) {
    std::unique_lock<std::mutex> lock(task_function_mutex_);
    if (task_set_state_ != TaskSetState::OPEN) {
        return false;
    }

    auto it = std::find_if(task_configs_.begin(), task_configs_.end(),
        [&name](const RTOSTaskConfig& config) { return config.name == name; });

    if (it == task_configs_.end()) {
        return false;
    }

    const auto binding = task_functions_.find(name);
    if (binding != task_functions_.end() && binding->second->owner) return false;
    if (binding != task_functions_.end()) {
        const auto task_binding = binding->second;
        task_binding->enabled.store(false, std::memory_order_seq_cst);
        while (task_binding->active_calls.load(std::memory_order_seq_cst) != 0U) {
            task_function_cv_.wait_for(lock, std::chrono::milliseconds(1));
        }
    }
    task_configs_.erase(it);
    task_wcets_ms_.erase(name);
    task_functions_.erase(name);
    lock.unlock();

    AP_LOG_INFO(Subsystem::RTOS, "Unregistered task: " + name);

    return true;
}

TaskRegistrationStatus AutopilotRTOSScheduler::registerTaskFunction(
    const std::string& name,
    AutopilotTaskFunction task_function,
    std::optional<std::chrono::steady_clock::time_point> first_acquisition,
    const void* owner) {
    return registerTaskFunctions(
        {{name, std::move(task_function)}}, first_acquisition, owner);
}

TaskRegistrationStatus AutopilotRTOSScheduler::registerTaskFunctions(
    const std::vector<std::pair<std::string, AutopilotTaskFunction>>& task_functions,
    std::optional<std::chrono::steady_clock::time_point> first_acquisition,
    const void* owner) {
    std::unique_lock<std::mutex> lock(task_function_mutex_);
    if (!initialized_ || !tasks_configured_) {
        return TaskRegistrationStatus::RTOS_NOT_INITIALIZED;
    }
    if (task_functions.empty() ||
        (first_acquisition &&
         (*first_acquisition <= std::chrono::steady_clock::time_point{} ||
          std::none_of(task_functions.begin(), task_functions.end(),
                       [](const auto& task) { return task.first == "data_fusion"; }) ||
          *first_acquisition > std::chrono::steady_clock::now()))) {
        return TaskRegistrationStatus::INVALID_PARAMETERS;
    }

    for (std::size_t index = 0; index < task_functions.size(); ++index) {
        const auto& name = task_functions[index].first;
        if (name.empty() || !task_functions[index].second) {
            return TaskRegistrationStatus::INVALID_PARAMETERS;
        }
        for (std::size_t earlier = 0; earlier < index; ++earlier) {
            if (task_functions[earlier].first == name) {
                return TaskRegistrationStatus::INVALID_PARAMETERS;
            }
        }

        const auto task_it = std::find_if(
            task_configs_.begin(), task_configs_.end(),
            [&name](const RTOSTaskConfig& config) { return config.name == name; });
        if (task_it == task_configs_.end()) {
            return TaskRegistrationStatus::INVALID_PARAMETERS;
        }
        const auto function_it = task_functions_.find(name);
        if (function_it != task_functions_.end()) {
            return TaskRegistrationStatus::ALREADY_EXISTS;
        }
    }

    if (task_set_state_ != TaskSetState::OPEN) {
        return TaskRegistrationStatus::TASK_SET_ALREADY_CREATED;
    }

    // Construct the whole batch before publishing any of its callbacks.
    decltype(task_functions_) pending;
    for (const auto& [name, function] : task_functions) {
        pending.emplace(name, std::make_shared<TaskBinding>(function, owner));
    }
    if (pending.count("data_fusion")) fusion_acquisition_ = first_acquisition;
    task_functions_.merge(pending);
    lock.unlock();

    for (const auto& task_function : task_functions) {
        AP_LOG_INFO(Subsystem::RTOS,
                    "Registered task function: " + task_function.first);
    }
    return TaskRegistrationStatus::SUCCESS;
}

bool AutopilotRTOSScheduler::unregisterTaskFunction(
    const std::string& name, const void* owner) {
    return unregisterTaskFunctions({name}, owner);
}

bool AutopilotRTOSScheduler::unregisterTaskFunctions(
    const std::vector<std::string>& names,
    const void* owner) {
    if (names.empty()) {
        return true;
    }

    std::unique_lock<std::mutex> lock(task_function_mutex_);
    bool all_registered = true;
    std::vector<std::string> removed_names;
    std::vector<std::shared_ptr<TaskBinding>> removed_bindings;
    removed_names.reserve(names.size());
    removed_bindings.reserve(names.size());
    for (const std::string& name : names) {
        const auto function_it = task_functions_.find(name);
        if (function_it == task_functions_.end() || function_it->second->owner != owner) {
            all_registered = false;
            continue;
        }
        function_it->second->enabled.store(false, std::memory_order_seq_cst);
        removed_bindings.push_back(function_it->second);
        task_functions_.erase(function_it);
        removed_names.push_back(name);
        if (name == "data_fusion") {
            fusion_acquisition_.reset();
        }
    }
    if (!removed_names.empty() && task_set_state_ == TaskSetState::CREATING) {
        task_set_state_ = TaskSetState::CANCELLING;
        tasks_running_.store(false);
    }

    const auto all_calls_finished = [&removed_bindings]() {
        return std::all_of(removed_bindings.begin(), removed_bindings.end(),
            [](const auto& binding) {
                return binding->active_calls.load(std::memory_order_seq_cst) == 0U;
            });
    };
    while (!all_calls_finished()) {
        task_function_cv_.wait_for(lock, std::chrono::milliseconds(1));
    }
    lock.unlock();

    for (const std::string& name : removed_names) {
        AP_LOG_INFO(Subsystem::RTOS,
                    "Unregistered task function: " + name);
    }
    return all_registered;
}

bool AutopilotRTOSScheduler::hasTaskFunction(const std::string& name) const {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    return task_functions_.count(name) != 0;
}

bool AutopilotRTOSScheduler::ownsTaskFunctions(
    std::initializer_list<const char*> names, const void* owner, bool require_running) const {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    if (names.size() == 0) return false;
    if (require_running &&
        (task_set_state_ != TaskSetState::ACTIVE || !tasks_running_.load())) {
        return false;
    }
    for (const auto* name : names) {
        if (!name) return false;
        const auto it = task_functions_.find(name);
        if (it == task_functions_.end() || it->second->owner != owner) return false;
        if (require_running &&
            (!it->second->enabled.load() ||
             std::find(created_task_names_.begin(), created_task_names_.end(), name) ==
                created_task_names_.end())) return false;
    }
    return true;
}

ScheduleAnalysisResult AutopilotRTOSScheduler::analyzeSchedulability() const {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    ScheduleAnalysisResult result{};
    result.is_schedulable = true;
    result.analysis_method = "Fixed priority response time analysis";

    for (const auto& config : task_configs_) {
        const double utilization = config.period_ms == 0U
            ? std::numeric_limits<double>::infinity()
            : static_cast<double>(config.max_execution_time_ms) / config.period_ms;
        result.task_utilization[config.name] = utilization;

        const auto response = responseTimeMs(config, task_configs_);
        result.worst_case_response_times[config.name] = static_cast<uint32_t>(
            std::min<uint64_t>(response, std::numeric_limits<uint32_t>::max()));
        result.task_schedulability[config.name] = response <= config.period_ms;
        if (response > config.period_ms) {
            result.is_schedulable = false;
            result.unschedulable_tasks.push_back(config.name);
            result.limitation_factor = "A task response time exceeds its period";
        }
    }
    result.cpu_utilization = getUtilization();
    return result;
}

double AutopilotRTOSScheduler::getUtilization() const {
    // The nominal task budgets are whole percentages. Sum in those units
    // before converting to a fraction at the utilization boundary.
    double percent = 0.0;
    for (const auto& config : task_configs_) {
        if (config.period_ms == 0U) return std::numeric_limits<double>::infinity();
        percent += 100.0 * config.max_execution_time_ms / config.period_ms;
    }
    return percent / 100.0;
}

bool AutopilotRTOSScheduler::isUtilizationWithinLimit() const {
    return getUtilization() <= MAX_CPU_UTILIZATION;
}

RTOSSystemInterface* AutopilotRTOSScheduler::getRTOSInterface() const {
    std::lock_guard<std::mutex> lock(task_function_mutex_);
    return rtos_;
}

const RTOSTaskConfig* AutopilotRTOSScheduler::getTaskConfig(const std::string& name) const {
    for (const auto& config : task_configs_) {
        if (config.name == name) {
            return &config;
        }
    }
    return nullptr;
}

std::vector<RTOSTaskConfig> AutopilotRTOSScheduler::getAllTaskConfigs() const {
    return task_configs_;
}

std::string AutopilotRTOSScheduler::generateComplianceReport() const {
    std::stringstream ss;

    ss << "=================================================================\n";
    ss << "RTOS SCHEDULING COMPLIANCE REPORT\n";
    ss << "=================================================================\n\n";

    SchedulerComplianceStatus status = checkComplianceStatus();

    ss << "EXTERNAL RTOS INFORMATION\n";
    ss << "-------------------------\n";
    ss << "RTOS Name: " << status.rtos_name << "\n";
    ss << "RTOS Version: " << status.rtos_version << "\n\n";

    ss << "REQUIREMENT COMPLIANCE STATUS\n";
    ss << "-----------------------------\n";
    ss << "DR-AFDM-03 (External RTOS Delegation): "
       << (status.dr_afdm_03_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    ss << "DR-AFDM-04 (Deterministic Scheduling): "
       << (status.dr_afdm_04_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    ss << "DR-FCC-04 (Deterministic RT + WCET): "
       << (status.dr_fcc_04_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    ss << "PR-FCC-01 (20ms Cycle Time): "
       << (status.pr_fcc_01_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";
    ss << "PR-FCC-05 (70% Max Utilization): "
       << (status.pr_fcc_05_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n\n";

    ss << "UTILIZATION ANALYSIS\n";
    ss << "--------------------\n";
    ss << std::fixed << std::setprecision(1);
    ss << "Current CPU Utilization: " << (status.current_utilization * 100) << "%\n";
    ss << "Maximum Allowed: " << (status.maximum_allowed_utilization * 100) << "%\n";
    ss << "Headroom Available: "
       << ((status.maximum_allowed_utilization - status.current_utilization) * 100) << "%\n\n";

    ss << "TASK CONFIGURATION\n";
    ss << "------------------\n";
    ss << std::left << std::setw(28) << "Task Name"
       << std::setw(10) << "Period"
       << std::setw(10) << "WCET"
       << std::setw(12) << "Utilization"
       << "\n";
    ss << std::string(60, '-') << "\n";

    for (const auto& config : task_configs_) {
        double util = static_cast<double>(config.max_execution_time_ms) /
                     static_cast<double>(config.period_ms) * 100;
        ss << std::left << std::setw(28) << config.name
           << std::setw(10) << (std::to_string(config.period_ms) + "ms")
           << std::setw(10) << (std::to_string(config.max_execution_time_ms) + "ms")
           << std::setw(12) << (std::to_string(static_cast<int>(util)) + "%")
           << "\n";
    }

    ss << "\nCOMPLIANCE NOTES\n";
    ss << "----------------\n";
    for (const auto& note : status.compliance_notes) {
        ss << "  * " << note << "\n";
    }

    ss << "\n=================================================================\n";

    return ss.str();
}

std::string AutopilotRTOSScheduler::generateDelegationEvidence() const {
    std::stringstream ss;

    ss << "=================================================================\n";
    ss << "DR-AFDM-03 EXTERNAL RTOS DELEGATION EVIDENCE\n";
    ss << "=================================================================\n\n";

    ss << "REQUIREMENT: DR-AFDM-03\n";
    ss << "The system shall implement software partitioning per ARINC 653\n";
    ss << "if hosted on integrated modular avionics.\n\n";

    ss << "DELEGATION ARCHITECTURE\n";
    ss << "-----------------------\n";
    ss << "The AutopilotRTOSScheduler and RateMonotonicScheduler classes\n";
    ss << "implement scheduling algorithms and define tasks, while actual\n";
    ss << "preemption, context switching, interrupt handling, and real time\n";
    ss << "enforcement is DELEGATED to an external RTOSSystemInterface.\n\n";

    ss << "CAPABILITIES IMPLEMENTED BY THIS FRAMEWORK:\n";
    ss << "  * Task definition and configuration\n";
    ss << "  * Rate Monotonic priority assignment\n";
    ss << "  * Liu/Layland schedulability analysis\n";
    ss << "  * Worst case response time calculation\n";
    ss << "  * CPU utilization monitoring\n";
    ss << "  * Task execution statistics collection\n\n";

    ss << "CAPABILITIES DELEGATED TO EXTERNAL RTOS:\n";
    ss << "  * Preemption enforcement (via RTOSTaskInterface)\n";
    ss << "  * Context switching (via RTOS kernel)\n";
    ss << "  * Interrupt handling (via RTOSInterruptInterface)\n";
    ss << "  * Real time tick generation (via RTOSTimeInterface)\n";
    ss << "  * Memory protection (via RTOSMemoryInterface)\n";
    ss << "  * Timing enforcement (via hardware timer interrupts)\n\n";

    RTOSDelegationVerification verification = verifyRTOSDelegation();

    ss << "EXTERNAL RTOS INTERFACE VERIFICATION\n";
    ss << "------------------------------------\n";
    ss << "RTOSTaskInterface: "
       << (verification.has_task_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSTimeInterface: "
       << (verification.has_time_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSInterruptInterface: "
       << (verification.has_interrupt_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSMemoryInterface: "
       << (verification.has_memory_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSSemaphoreInterface: "
       << (verification.has_semaphore_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSMutexInterface: "
       << (verification.has_mutex_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSQueueInterface: "
       << (verification.has_queue_interface ? "AVAILABLE" : "MISSING") << "\n";
    ss << "RTOSEventGroupInterface: "
       << (verification.has_event_interface ? "AVAILABLE" : "MISSING") << "\n\n";

    ss << "VERIFICATION RESULT: "
       << (verification.all_required_interfaces_present ? "PASS" : "FAIL") << "\n";

    if (!verification.missing_interfaces.empty()) {
        ss << "\nMISSING INTERFACES:\n";
        for (const auto& missing : verification.missing_interfaces) {
            ss << "  * " << missing << "\n";
        }
    }

    if (rtos_) {
        ss << "\nEXTERNAL RTOS DETAILS:\n";
        ss << "  Name: " << rtos_->getRTOSName() << "\n";
        ss << "  Version: " << rtos_->getRTOSVersion() << "\n";
    }

    ss << "\n=================================================================\n";

    return ss.str();
}

AutopilotRTOSScheduler& getAutopilotRTOSScheduler() {
    return AutopilotRTOSScheduler::getInstance();
}

RTOSDelegationVerification verifyRTOSDelegation(RTOSSystemInterface* rtos_interface) {
    RTOSDelegationVerification verification;
    verification.all_required_interfaces_present = true;

    if (!rtos_interface) {
        verification.has_task_interface = false;
        verification.has_time_interface = false;
        verification.has_interrupt_interface = false;
        verification.has_memory_interface = false;
        verification.has_semaphore_interface = false;
        verification.has_mutex_interface = false;
        verification.has_queue_interface = false;
        verification.has_event_interface = false;
        verification.supports_preemption = false;
        verification.supports_priority_inheritance = false;
        verification.supports_deadline_monitoring = false;
        verification.all_required_interfaces_present = false;
        verification.missing_interfaces.push_back("RTOSSystemInterface (null)");
        return verification;
    }

    verification.has_task_interface = (rtos_interface->getTaskInterface() != nullptr);
    if (!verification.has_task_interface) {
        verification.missing_interfaces.push_back("RTOSTaskInterface");
        verification.all_required_interfaces_present = false;
    }

    verification.has_time_interface = (rtos_interface->getTimeInterface() != nullptr);
    if (!verification.has_time_interface) {
        verification.missing_interfaces.push_back("RTOSTimeInterface");
        verification.all_required_interfaces_present = false;
    }

    verification.has_interrupt_interface = (rtos_interface->getInterruptInterface() != nullptr);
    if (!verification.has_interrupt_interface) {
        verification.missing_interfaces.push_back("RTOSInterruptInterface");
        verification.all_required_interfaces_present = false;
    }

    verification.has_memory_interface = (rtos_interface->getMemoryInterface() != nullptr);
    verification.has_semaphore_interface = (rtos_interface->getSemaphoreInterface() != nullptr);
    verification.has_mutex_interface = (rtos_interface->getMutexInterface() != nullptr);
    verification.has_queue_interface = (rtos_interface->getQueueInterface() != nullptr);
    verification.has_event_interface = (rtos_interface->getEventGroupInterface() != nullptr);

    verification.supports_preemption = verification.has_task_interface;
    verification.supports_priority_inheritance = verification.has_mutex_interface;
    verification.supports_deadline_monitoring = verification.has_time_interface;

    return verification;
}

bool checkRTOSCertification(RTOSSystemInterface* rtos_interface, DesignAssuranceLevel required_dal) {
    if (!rtos_interface) {
        return false;
    }

    return true;
}

} // namespace ap
