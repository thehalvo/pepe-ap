#ifndef NETWORK_DELAY_ANALYSIS_H
#define NETWORK_DELAY_ANALYSIS_H

#include <cstdint>
#include <vector>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <functional>
#include <array>

namespace autopilot {
namespace performance {

enum class NetworkProtocol {
    ARINC429,
    ARINC664,
    MIL_STD_1553,
    CAN_AEROSPACE,
    ETHERNET_AFDX,
    CUSTOM_SERIAL
};

enum class NetworkTopology {
    POINT_TO_POINT,
    BUS,
    STAR,
    RING,
    MESH,
    REDUNDANT_STAR
};

enum class MessagePriority {
    CRITICAL,       // Flight control commands
    HIGH,          // Sensor data
    MEDIUM,        // Status updates
    LOW            // Diagnostic data
};

struct NetworkNode {
    std::string name;
    uint32_t node_id;
    NetworkProtocol protocol;
    uint32_t max_bandwidth_bps;
    std::chrono::microseconds processing_delay;
    bool is_redundant;
    uint32_t queue_size;
};

struct NetworkLink {
    uint32_t source_node_id;
    uint32_t dest_node_id;
    uint32_t bandwidth_bps;
    std::chrono::microseconds propagation_delay;
    double bit_error_rate;
    bool is_redundant;
    NetworkProtocol protocol;
};

struct MessageCharacteristics {
    uint32_t message_id;
    std::string name;
    uint32_t size_bytes;
    MessagePriority priority;
    std::chrono::microseconds period;
    std::chrono::microseconds deadline;
    uint32_t source_node_id;
    std::vector<uint32_t> destination_node_ids;
    bool requires_acknowledgment;
    uint32_t max_retries;
};

struct NetworkDelayResult {
    uint32_t message_id;
    std::chrono::microseconds best_case_delay;
    std::chrono::microseconds worst_case_delay;
    std::chrono::microseconds average_delay;
    std::chrono::microseconds jitter;
    double message_loss_probability;
    bool meets_deadline;
    std::vector<std::string> critical_path;
    std::map<std::string, std::chrono::microseconds> component_delays;
};

struct NetworkUtilization {
    uint32_t link_id;
    double utilization_percentage;
    double peak_utilization;
    std::chrono::microseconds peak_queuing_delay;
    uint32_t max_queue_depth;
    bool is_bottleneck;
};

class NetworkDelayAnalyzer {
public:
    NetworkDelayAnalyzer();
    ~NetworkDelayAnalyzer();

    // Network configuration
    void addNode(const NetworkNode& node);
    void addLink(const NetworkLink& link);
    void addMessage(const MessageCharacteristics& message);
    void setTopology(NetworkTopology topology);

    // Analysis methods
    NetworkDelayResult analyzeMessageDelay(uint32_t message_id) const;
    std::vector<NetworkDelayResult> analyzeAllMessages() const;
    std::map<uint32_t, NetworkUtilization> analyzeNetworkUtilization() const;

    // Worst-case analysis
    std::chrono::microseconds computeWorstCaseDelay(uint32_t message_id) const;
    std::chrono::microseconds computeWorstCaseDelayWithFaults(uint32_t message_id, 
                                                             uint32_t num_node_failures,
                                                             uint32_t num_link_failures) const;

    // Protocol-specific analysis
    std::chrono::microseconds analyzeARINC429Delay(const MessageCharacteristics& msg) const;
    std::chrono::microseconds analyzeARINC664Delay(const MessageCharacteristics& msg) const;
    std::chrono::microseconds analyzeMIL1553Delay(const MessageCharacteristics& msg) const;
    std::chrono::microseconds analyzeCANDelay(const MessageCharacteristics& msg) const;
    std::chrono::microseconds analyzeAFDXDelay(const MessageCharacteristics& msg) const;

    // Schedulability analysis
    bool isSchedulable() const;
    double computeNetworkUtilizationBound() const;
    std::vector<uint32_t> findUnschedulableMessages() const;

    // Fault tolerance analysis
    double computeMessageReliability(uint32_t message_id) const;
    std::vector<std::vector<uint32_t>> findRedundantPaths(uint32_t source, uint32_t dest) const;
    std::chrono::microseconds computeFailoverDelay(uint32_t message_id) const;

    // DO-178C certification support
    struct CertificationReport {
        std::map<uint32_t, NetworkDelayResult> message_delays;
        std::map<uint32_t, NetworkUtilization> link_utilization;
        std::vector<std::string> violations;
        std::map<std::string, double> safety_margins;
        bool meets_do178c_requirements;
    };

    CertificationReport generateCertificationReport() const;
    bool validateTimingRequirements() const;

    // Real-time monitoring interface
    void recordActualDelay(uint32_t message_id, std::chrono::microseconds delay);
    void updateLinkUtilization(uint32_t link_id, double utilization);
    std::vector<std::string> detectTimingAnomalies() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    // Analysis helpers
    std::chrono::microseconds computeQueuingDelay(uint32_t link_id, 
                                                  MessagePriority priority) const;
    std::chrono::microseconds computeProcessingDelay(uint32_t node_id) const;
    std::chrono::microseconds computePropagationDelay(uint32_t link_id) const;
    std::chrono::microseconds computeProtocolOverhead(NetworkProtocol protocol, 
                                                      uint32_t message_size) const;
    
    // Network algorithms
    std::vector<uint32_t> findShortestPath(uint32_t source, uint32_t dest) const;
    std::vector<uint32_t> findCriticalPath(uint32_t message_id) const;
    double computeEndToEndReliability(const std::vector<uint32_t>& path) const;
};

// Distributed system timing constraints
struct DistributedTimingConstraint {
    std::string name;
    std::vector<uint32_t> involved_nodes;
    std::chrono::microseconds max_skew;
    std::chrono::microseconds max_drift_rate;
    bool requires_synchronization;
};

class DistributedSystemAnalyzer {
public:
    DistributedSystemAnalyzer();
    ~DistributedSystemAnalyzer();

    // Clock synchronization analysis
    void addTimingConstraint(const DistributedTimingConstraint& constraint);
    std::chrono::microseconds analyzeClockSkew(uint32_t node1_id, uint32_t node2_id) const;
    std::chrono::microseconds analyzeMaxSystemSkew() const;
    bool validateSynchronizationRequirements() const;

    // Consensus and voting delays
    std::chrono::microseconds analyzeVotingDelay(uint32_t num_voters, 
                                                 uint32_t min_votes_required) const;
    std::chrono::microseconds analyzeByzantineAgreementDelay(uint32_t num_nodes, 
                                                             uint32_t num_faulty) const;

    // Distributed coordination
    std::chrono::microseconds analyzeDistributedLockDelay() const;
    std::chrono::microseconds analyzeDistributedCommitDelay() const;

    // DO-178C distributed system requirements
    bool validateDistributedSystemRequirements() const;
    std::vector<std::string> identifyDistributedHazards() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace performance
} // namespace autopilot

#endif // NETWORK_DELAY_ANALYSIS_H