#pragma once

#include "ap_types.h"
#include "partition_verification_manager.h"
#include <vector>
#include <string>
#include <chrono>
#include <memory>
#include <mutex>
#include <atomic>
#include <functional>
#include <thread>
#include <map>

namespace ap {

/**
 * @brief Formal Interference Prevention Testing Framework
 *
 * Implements comprehensive testing of interference prevention between
 * autopilot partitions per DO-178C Section 2.3 requirements.
 * Provides formal verification of partition isolation with stronger
 * isolation verification than the existing implementation.
 */
class FormalInterferencePreventionFramework {
public:
    enum class InterferenceType {
        MEMORY_CORRUPTION,          // Direct memory writes across partitions
        TIMING_CHANNEL,            // Covert timing-based communication
        RESOURCE_EXHAUSTION,       // Denial of service via resource consumption
        PRIORITY_INVERSION,        // Scheduling interference
        CACHE_TIMING,             // Cache-based side channels
        BUS_CONTENTION,           // Shared bus interference
        INTERRUPT_FLOODING,       // Interrupt-based interference
        MESSAGE_INJECTION,        // Inter-partition message tampering
        STATE_CORRUPTION          // Shared state manipulation
    };

    enum class IsolationStrength {
        NONE,                     // No isolation (baseline)
        LOGICAL,                  // Software-based isolation
        TEMPORAL,                 // Time-based partitioning
        SPATIAL,                  // Memory-based partitioning
        CRYPTOGRAPHIC,            // Crypto-enforced isolation
        HARDWARE_ENFORCED         // Hardware-level isolation
    };

    struct InterferenceTest {
        std::string test_id;
        std::string description;
        InterferenceType type;
        IsolationStrength required_strength;
        std::function<bool()> test_function;
        std::chrono::milliseconds timeout;
        bool is_destructive;      // May affect system state
        std::vector<std::string> dal_requirements;  // DO-178C requirements tested
    };

    struct InterferenceAttempt {
        std::chrono::steady_clock::time_point timestamp;
        uint32_t source_partition;
        uint32_t target_partition;
        InterferenceType type;
        std::string attack_vector;
        bool prevented;
        std::chrono::nanoseconds detection_latency;
        std::string prevention_mechanism;
        std::vector<std::string> evidence_artifacts;
    };

    struct IsolationMetrics {
        size_t total_attempts;
        size_t prevented_attempts;
        size_t undetected_attempts;
        double isolation_effectiveness;  // Percentage
        std::chrono::nanoseconds avg_detection_latency;
        std::chrono::nanoseconds max_detection_latency;
        std::map<InterferenceType, size_t> attempts_by_type;
        std::map<InterferenceType, size_t> prevented_by_type;
    };

    struct FormalVerificationReport {
        std::chrono::system_clock::time_point verification_timestamp;
        std::string system_configuration;
        std::vector<InterferenceTest> tests_executed;
        std::vector<InterferenceAttempt> interference_attempts;
        IsolationMetrics metrics;
        bool isolation_verified;
        IsolationStrength achieved_strength;
        std::vector<std::string> vulnerabilities_found;
        std::map<std::string, std::string> do178c_evidence;
        std::string certification_recommendation;
    };

    FormalInterferencePreventionFramework();
    ~FormalInterferencePreventionFramework();

    // Initialize the framework with partition manager
    StatusCode initialize(std::shared_ptr<PartitionVerificationManager> partition_manager);

    // Register standard DO-178C interference tests
    void registerStandardInterferenceTests();

    // Execute formal verification suite
    FormalVerificationReport executeFormalVerification();

    // Individual interference injection methods
    bool injectMemoryInterference(uint32_t source_partition, uint32_t target_partition);
    bool injectTimingInterference(uint32_t source_partition, uint32_t target_partition);
    bool injectResourceExhaustionAttack(uint32_t source_partition);
    bool injectPriorityInversion(uint32_t source_partition, uint32_t target_partition);
    bool injectCacheTimingAttack(uint32_t source_partition, uint32_t target_partition);
    bool injectBusContentionInterference(uint32_t source_partition);
    bool injectInterruptFlooding(uint32_t source_partition);
    bool injectMessageTampering(uint32_t source_partition, uint32_t target_partition);
    bool injectStateCorruption(uint32_t source_partition, uint32_t target_partition);

    // Temporal isolation verification
    bool verifyTemporalIsolation(uint32_t partition_id, std::chrono::microseconds max_jitter);
    bool verifySchedulingDeterminism(const std::vector<uint32_t>& partition_ids);
    bool verifyTimePartitionEnforcement();

    // Spatial isolation verification
    bool verifySpatialIsolation(uint32_t partition_a, uint32_t partition_b);
    bool verifyMemoryProtectionUnit();
    bool verifyAddressSpaceIsolation();

    // Communication isolation verification
    bool verifyMessageAuthenticity(uint32_t source, uint32_t dest);
    bool verifyMessageIntegrityProtection();
    bool verifyQueueIsolation();
    bool verifyNoCovertChannels();

    // Resource isolation verification
    bool verifyResourceQuotaEnforcement(uint32_t partition_id);
    bool verifyCPUBandwidthIsolation(uint32_t partition_id);
    bool verifyIOBandwidthIsolation(uint32_t partition_id);
    bool verifyMemoryBandwidthIsolation(uint32_t partition_id);

    // Advanced interference detection
    bool detectTimingAnomalies(uint32_t partition_id, std::chrono::milliseconds window);
    bool detectMemoryAccessPatterns(uint32_t partition_id);
    bool detectResourceContentionPatterns();
    bool detectCovertCommunication();

    // Formal proof generation
    std::string generateFormalProofOfIsolation() const;
    std::string generateInterferenceImpossibilityProof() const;
    std::string generateTemporalIsolationProof() const;
    std::string generateSpatialIsolationProof() const;

    // DO-178C compliance evidence
    std::map<std::string, std::string> generateDO178CComplianceEvidence() const;
    std::string generateCertificationReport() const;
    std::vector<std::string> getViolatedRequirements() const;
    bool meetsDALRequirements(const std::string& dal_level) const;

    // Stress testing capabilities
    void runInterferenceStressTest(std::chrono::seconds duration);
    void runConcurrentInterferenceTest(size_t num_attackers);
    void runExhaustiveInterferenceTest();

    // Get current metrics
    IsolationMetrics getCurrentMetrics() const;
    std::vector<InterferenceAttempt> getRecentAttempts(size_t count) const;

private:
    // Test implementation helpers
    bool performMemoryCorruptionTest(uint32_t source, uint32_t target);
    bool performTimingChannelTest(uint32_t source, uint32_t target);
    bool performResourceExhaustionTest(uint32_t source);
    bool performPriorityInversionTest(uint32_t source, uint32_t target);
    bool performCacheTimingTest(uint32_t source, uint32_t target);
    bool performBusContentionTest(uint32_t source);
    bool performInterruptFloodingTest(uint32_t source);
    bool performMessageInjectionTest(uint32_t source, uint32_t target);
    bool performStateCorruptionTest(uint32_t source, uint32_t target);

    // Measurement helpers
    std::chrono::nanoseconds measureInterferenceLatency(
        std::function<void()> interference_action,
        std::function<bool()> detection_check);

    double measureIsolationEffectiveness(
        const std::vector<InterferenceAttempt>& attempts);

    // Evidence collection
    void collectInterferenceEvidence(const InterferenceAttempt& attempt);
    void recordVulnerability(const std::string& description);

    // Internal state
    std::shared_ptr<PartitionVerificationManager> partition_manager_;
    std::vector<InterferenceTest> registered_tests_;
    std::vector<InterferenceAttempt> interference_attempts_;
    std::vector<std::string> vulnerabilities_found_;
    mutable std::mutex framework_mutex_;
    std::atomic<bool> verification_in_progress_;

    // Metrics tracking
    IsolationMetrics current_metrics_;
    std::map<std::string, std::string> do178c_evidence_;

    // Test execution infrastructure
    std::thread stress_test_thread_;
    std::atomic<bool> stress_test_active_;

    // Partition states for testing
    struct PartitionTestState {
        uint32_t partition_id;
        std::chrono::steady_clock::time_point last_execution;
        size_t execution_count;
        std::vector<std::chrono::nanoseconds> execution_times;
        bool interference_detected;
    };
    std::map<uint32_t, PartitionTestState> partition_states_;
};

/**
 * @brief Interference injection controller for systematic testing
 */
class InterferenceInjector {
public:
    InterferenceInjector();

    // Configure injection parameters
    void setTargetPartition(uint32_t partition_id);
    void setInterferencePattern(const std::string& pattern);
    void setIntensity(double intensity);  // 0.0 to 1.0
    void setDuration(std::chrono::milliseconds duration);

    // Start/stop injection
    StatusCode startInjection();
    StatusCode stopInjection();
    bool isActive() const { return injection_active_; }

    // Get injection statistics
    size_t getInjectionCount() const { return injection_count_; }
    std::chrono::milliseconds getElapsedTime() const;

private:
    void injectionLoop();

    uint32_t target_partition_;
    std::string interference_pattern_;
    double intensity_;
    std::chrono::milliseconds duration_;

    std::atomic<bool> injection_active_;
    std::atomic<size_t> injection_count_;
    std::chrono::steady_clock::time_point start_time_;
    std::thread injection_thread_;
    mutable std::mutex injector_mutex_;
};

} // namespace ap