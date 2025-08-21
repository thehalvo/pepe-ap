/**
 * @file sensor_bist_execution_tracking.h
 * @brief Complete BIST periodic execution tracking with certification evidence
 * 
 * This module provides comprehensive tracking of Built-In Self-Test (BIST)
 * executions for DO-178C compliance. It ensures all BISTs are executed
 * periodically as required and collects certification evidence including:
 * - Power-on self-test completion tracking
 * - Periodic BIST execution scheduling and monitoring
 * - Test coverage and pass/fail statistics
 * - Timing compliance verification
 * - Formal proof generation for certification
 * 
 * Requirements Traceability:
 * - REQ-SENSOR-3.1.3: Complete BIST periodic execution
 * - REQ-SENSOR-3.1.4: BIST results tracking and reporting
 * - REQ-SENSOR-3.3.4: DO-178C DAL B compliance for BIST
 */

#pragma once

#include <memory>
#include <vector>
#include <map>
#include <deque>
#include <chrono>
#include <mutex>
#include <atomic>
#include <string>
#include <functional>
#include <optional>
#include <set>

namespace autopilot {
namespace sensors {

/**
 * @brief BIST test types
 */
enum class BISTType {
    POWER_ON = 0,           // Power-on self-test
    PERIODIC = 1,           // Periodic in-flight test
    CONTINUOUS = 2,         // Continuous background test
    ON_DEMAND = 3,          // User/system requested test
    MAINTENANCE = 4         // Maintenance mode comprehensive test
};

/**
 * @brief BIST test categories
 */
enum class BISTCategory {
    COMMUNICATION = 0,      // Bus/interface communication
    RANGE = 1,              // Sensor range verification
    ACCURACY = 2,           // Accuracy/calibration check
    RESPONSE_TIME = 3,      // Timing verification
    REDUNDANCY = 4,         // Cross-channel comparison
    MEMORY = 5,             // Memory integrity
    POWER = 6,              // Power supply checks
    ENVIRONMENTAL = 7       // Temperature/pressure checks
};

/**
 * @brief BIST execution result
 */
struct BISTExecutionResult {
    std::string test_id;
    std::string sensor_id;
    BISTType test_type;
    BISTCategory test_category;
    
    // Execution details
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    std::chrono::milliseconds execution_duration_ms;
    
    // Test results
    bool passed;
    std::string failure_reason;
    double test_value;
    double expected_value;
    double tolerance;
    
    // Coverage metrics
    std::vector<std::string> test_points_covered;
    double coverage_percentage;
    
    // System impact
    bool system_available_during_test;
    std::vector<std::string> affected_functions;
};

/**
 * @brief BIST scheduling configuration
 */
struct BISTScheduleConfig {
    std::string test_id;
    BISTType test_type;
    BISTCategory test_category;
    std::chrono::seconds period;              // How often to run
    std::chrono::seconds max_delay;           // Max delay from scheduled time
    bool critical;                            // Must run on schedule
    std::set<std::string> prerequisite_tests; // Tests that must pass first
};

/**
 * @brief BIST execution statistics
 */
struct BISTExecutionStatistics {
    // Execution counts
    size_t total_executions{0};
    size_t successful_executions{0};
    size_t failed_executions{0};
    size_t skipped_executions{0};
    
    // Timing statistics
    std::chrono::milliseconds min_duration_ms{std::chrono::milliseconds::max()};
    std::chrono::milliseconds max_duration_ms{0};
    std::chrono::milliseconds mean_duration_ms{0};
    
    // Pass rate by category
    std::map<BISTCategory, double> pass_rate_by_category;
    
    // Schedule compliance
    size_t on_time_executions{0};
    size_t delayed_executions{0};
    size_t missed_executions{0};
    double schedule_compliance_percentage{100.0};
    
    // Coverage
    std::set<std::string> unique_tests_executed;
    double overall_coverage_percentage{0.0};
    
    std::chrono::steady_clock::time_point last_update;
};

/**
 * @brief BIST certification evidence
 */
struct BISTCertificationEvidence {
    // Compliance tracking
    bool meets_periodic_requirements{false};
    bool all_tests_implemented{false};
    bool timing_requirements_met{false};
    
    // Test inventory
    size_t total_required_tests{0};
    size_t implemented_tests{0};
    std::set<std::string> missing_tests;
    
    // Execution evidence
    BISTExecutionStatistics long_term_statistics;
    size_t certification_window_days{30};
    
    // Power-on self-test tracking
    size_t power_cycles_tracked{0};
    size_t successful_power_on_tests{0};
    double power_on_test_reliability{0.0};
    
    // Periodic test compliance
    std::map<std::string, double> test_schedule_compliance;
    double overall_schedule_compliance{0.0};
    
    // Worst-case tracking
    std::chrono::milliseconds worst_case_duration_ms{0};
    std::string worst_case_test_id;
    std::chrono::steady_clock::time_point worst_case_timestamp;
    
    // Formal verification
    bool formal_proof_generated{false};
    std::string proof_hash;
    std::chrono::system_clock::time_point proof_timestamp;
};

/**
 * @brief Configuration for BIST execution tracking
 */
struct BISTTrackingConfig {
    // Scheduling parameters
    bool enable_automatic_scheduling{true};
    std::chrono::seconds scheduling_resolution{1};
    size_t max_concurrent_tests{3};
    
    // Tracking parameters
    size_t execution_history_size{10000};
    bool detailed_logging{true};
    
    // Certification parameters
    bool collect_certification_evidence{true};
    size_t min_executions_for_statistics{100};
    
    // Performance limits
    std::chrono::milliseconds max_test_duration_ms{5000};
    double min_pass_rate_threshold{95.0};
};

/**
 * @brief BIST test executor interface
 */
class IBISTExecutor {
public:
    virtual ~IBISTExecutor() = default;
    
    /**
     * @brief Execute the BIST test
     */
    virtual BISTExecutionResult execute(const std::string& sensor_id) = 0;
    
    /**
     * @brief Get test metadata
     */
    virtual BISTScheduleConfig get_config() const = 0;
    
    /**
     * @brief Check if test can run now
     */
    virtual bool is_ready() const = 0;
};

/**
 * @brief Complete BIST execution tracking system
 * 
 * Manages scheduling, execution, and tracking of all BIST tests
 * with certification evidence collection.
 */
class BISTExecutionTracker {
public:
    BISTExecutionTracker(const BISTTrackingConfig& config = {});
    ~BISTExecutionTracker();
    
    /**
     * @brief Register a BIST test executor
     */
    void register_test(
        const std::string& test_id,
        std::unique_ptr<IBISTExecutor> executor
    );
    
    /**
     * @brief Manually trigger a BIST test
     */
    std::optional<BISTExecutionResult> execute_test(
        const std::string& test_id,
        const std::string& sensor_id
    );
    
    /**
     * @brief Record external BIST execution result
     */
    void record_execution(const BISTExecutionResult& result);
    
    /**
     * @brief Start automatic BIST scheduling
     */
    void start_scheduler();
    
    /**
     * @brief Stop automatic BIST scheduling
     */
    void stop_scheduler();
    
    /**
     * @brief Get execution statistics
     */
    BISTExecutionStatistics get_statistics() const;
    
    /**
     * @brief Get certification evidence
     */
    BISTCertificationEvidence get_certification_evidence() const;
    
    /**
     * @brief Get test execution history
     */
    std::vector<BISTExecutionResult> get_execution_history(
        const std::string& test_id = "",
        size_t max_results = 100
    ) const;
    
    /**
     * @brief Check if specific test is due
     */
    bool is_test_due(const std::string& test_id) const;
    
    /**
     * @brief Get next scheduled test time
     */
    std::optional<std::chrono::steady_clock::time_point> 
    get_next_scheduled_time(const std::string& test_id) const;
    
    /**
     * @brief Generate formal compliance proof
     */
    std::string generate_compliance_proof();
    
    /**
     * @brief Export test coverage report
     */
    std::string export_coverage_report() const;
    
    /**
     * @brief Perform self-test of tracking system
     */
    bool perform_self_test();
    
private:
    BISTTrackingConfig config_;
    mutable std::mutex mutex_;
    
    // Test registry
    std::map<std::string, std::unique_ptr<IBISTExecutor>> test_executors_;
    std::map<std::string, BISTScheduleConfig> test_schedules_;
    
    // Execution tracking
    std::deque<BISTExecutionResult> execution_history_;
    std::map<std::string, std::chrono::steady_clock::time_point> last_execution_times_;
    std::map<std::string, size_t> execution_counts_;
    
    // Statistics
    BISTExecutionStatistics statistics_;
    BISTCertificationEvidence certification_;
    
    // Scheduler
    std::atomic<bool> scheduler_running_{false};
    std::unique_ptr<std::thread> scheduler_thread_;
    std::condition_variable scheduler_cv_;
    
    // Helper methods
    void scheduler_loop();
    void update_statistics(const BISTExecutionResult& result);
    void update_certification(const BISTExecutionResult& result);
    bool check_prerequisites(const std::string& test_id) const;
    void prune_history();
    
    // Compliance checking
    double calculate_schedule_compliance(const std::string& test_id) const;
    bool verify_test_coverage() const;
};

/**
 * @brief Standard BIST test implementations
 */
namespace StandardBIST {

/**
 * @brief Communication test executor
 */
class CommunicationTestExecutor : public IBISTExecutor {
public:
    CommunicationTestExecutor(const BISTScheduleConfig& config);
    
    BISTExecutionResult execute(const std::string& sensor_id) override;
    BISTScheduleConfig get_config() const override { return config_; }
    bool is_ready() const override { return true; }
    
private:
    BISTScheduleConfig config_;
};

/**
 * @brief Range verification test executor
 */
class RangeTestExecutor : public IBISTExecutor {
public:
    RangeTestExecutor(
        const BISTScheduleConfig& config,
        double min_value,
        double max_value
    );
    
    BISTExecutionResult execute(const std::string& sensor_id) override;
    BISTScheduleConfig get_config() const override { return config_; }
    bool is_ready() const override { return true; }
    
private:
    BISTScheduleConfig config_;
    double min_value_;
    double max_value_;
};

/**
 * @brief Response time test executor
 */
class ResponseTimeTestExecutor : public IBISTExecutor {
public:
    ResponseTimeTestExecutor(
        const BISTScheduleConfig& config,
        std::chrono::milliseconds max_response_time
    );
    
    BISTExecutionResult execute(const std::string& sensor_id) override;
    BISTScheduleConfig get_config() const override { return config_; }
    bool is_ready() const override { return true; }
    
private:
    BISTScheduleConfig config_;
    std::chrono::milliseconds max_response_time_;
};

/**
 * @brief Cross-channel comparison test executor
 */
class RedundancyTestExecutor : public IBISTExecutor {
public:
    RedundancyTestExecutor(
        const BISTScheduleConfig& config,
        const std::vector<std::string>& channel_ids,
        double max_deviation
    );
    
    BISTExecutionResult execute(const std::string& sensor_id) override;
    BISTScheduleConfig get_config() const override { return config_; }
    bool is_ready() const override;
    
private:
    BISTScheduleConfig config_;
    std::vector<std::string> channel_ids_;
    double max_deviation_;
};

} // namespace StandardBIST

/**
 * @brief BIST test factory
 */
class BISTTestFactory {
public:
    /**
     * @brief Create standard BIST tests for a sensor type
     */
    static std::vector<std::pair<std::string, std::unique_ptr<IBISTExecutor>>> 
    create_standard_tests(const std::string& sensor_type);
    
    /**
     * @brief Create power-on self-test suite
     */
    static std::vector<std::pair<std::string, std::unique_ptr<IBISTExecutor>>>
    create_power_on_tests();
    
    /**
     * @brief Create periodic test suite
     */
    static std::vector<std::pair<std::string, std::unique_ptr<IBISTExecutor>>>
    create_periodic_tests(const std::string& sensor_type);
};

/**
 * @brief BIST compliance monitor
 */
class BISTComplianceMonitor {
public:
    BISTComplianceMonitor();
    
    /**
     * @brief Check if system meets DO-178C BIST requirements
     */
    bool is_compliant(const BISTCertificationEvidence& evidence) const;
    
    /**
     * @brief Get compliance gaps
     */
    struct ComplianceGap {
        std::string requirement;
        std::string description;
        std::string remediation;
        bool critical;
    };
    
    std::vector<ComplianceGap> identify_gaps(
        const BISTCertificationEvidence& evidence
    ) const;
    
    /**
     * @brief Generate compliance report
     */
    std::string generate_compliance_report(
        const BISTCertificationEvidence& evidence
    ) const;
    
private:
    // DO-178C requirements
    struct Requirement {
        std::string id;
        std::string description;
        std::function<bool(const BISTCertificationEvidence&)> check;
        std::string remediation;
        bool critical;
    };
    
    std::vector<Requirement> requirements_;
    
    void initialize_requirements();
};

} // namespace sensors
} // namespace autopilot