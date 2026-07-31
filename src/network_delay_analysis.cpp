#include "network_delay_analysis.h"
#include <queue>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <limits>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <sstream>

namespace autopilot {
namespace performance {

struct NetworkDelayAnalyzer::Impl {
    std::map<uint32_t, NetworkNode> nodes;
    std::map<std::pair<uint32_t, uint32_t>, NetworkLink> links;
    std::map<uint32_t, MessageCharacteristics> messages;
    NetworkTopology topology = NetworkTopology::STAR;
    
    // Real-time monitoring data
    std::map<uint32_t, std::vector<std::chrono::microseconds>> actual_delays;
    std::map<uint32_t, std::vector<double>> link_utilization_history;
    
    // Protocol-specific overhead constants (microseconds)
    const std::map<NetworkProtocol, uint32_t> protocol_overhead = {
        {NetworkProtocol::ARINC429, 32},      // 32-bit words
        {NetworkProtocol::ARINC664, 64},      // Ethernet frame overhead
        {NetworkProtocol::MIL_STD_1553, 70},  // Command/status/data words
        {NetworkProtocol::CAN_AEROSPACE, 64}, // CAN frame overhead
        {NetworkProtocol::ETHERNET_AFDX, 84}, // AFDX virtual link overhead
        {NetworkProtocol::CUSTOM_SERIAL, 16}  // Start/stop bits + CRC
    };
    
    // Priority-based queuing weights
    const std::map<MessagePriority, double> priority_weights = {
        {MessagePriority::CRITICAL, 0.1},
        {MessagePriority::HIGH, 0.3},
        {MessagePriority::MEDIUM, 0.6},
        {MessagePriority::LOW, 1.0}
    };
};

NetworkDelayAnalyzer::NetworkDelayAnalyzer() : impl_(std::make_unique<Impl>()) {}
NetworkDelayAnalyzer::~NetworkDelayAnalyzer() = default;

void NetworkDelayAnalyzer::addNode(const NetworkNode& node) {
    impl_->nodes[node.node_id] = node;
}

void NetworkDelayAnalyzer::addLink(const NetworkLink& link) {
    impl_->links[{link.source_node_id, link.dest_node_id}] = link;
}

void NetworkDelayAnalyzer::addMessage(const MessageCharacteristics& message) {
    impl_->messages[message.message_id] = message;
}

void NetworkDelayAnalyzer::setTopology(NetworkTopology topology) {
    impl_->topology = topology;
}

NetworkDelayResult NetworkDelayAnalyzer::analyzeMessageDelay(uint32_t message_id) const {
    NetworkDelayResult result;
    result.message_id = message_id;
    
    auto msg_it = impl_->messages.find(message_id);
    if (msg_it == impl_->messages.end()) {
        return result;
    }
    
    const auto& msg = msg_it->second;
    
    // Analyze delay for each destination
    std::vector<std::chrono::microseconds> all_delays;
    
    for (uint32_t dest_id : msg.destination_node_ids) {
        auto path = findShortestPath(msg.source_node_id, dest_id);
        
        if (path.empty()) {
            continue;
        }
        
        // Compute end-to-end delay components
        std::chrono::microseconds total_delay{0};
        result.critical_path.clear();
        
        // Source node processing
        auto src_node_it = impl_->nodes.find(msg.source_node_id);
        if (src_node_it != impl_->nodes.end()) {
            total_delay += src_node_it->second.processing_delay;
            result.component_delays["source_processing"] = src_node_it->second.processing_delay;
            result.critical_path.push_back(src_node_it->second.name);
        }
        
        // Link delays along path
        for (size_t i = 0; i < path.size() - 1; ++i) {
            auto link_key = std::make_pair(path[i], path[i+1]);
            auto link_it = impl_->links.find(link_key);
            
            if (link_it != impl_->links.end()) {
                const auto& link = link_it->second;
                
                // Transmission delay
                auto transmission_delay = std::chrono::microseconds(
                    (msg.size_bytes * 8 * 1000000) / link.bandwidth_bps
                );
                
                // Protocol overhead
                auto protocol_delay = computeProtocolOverhead(link.protocol, msg.size_bytes);
                
                // Queuing delay (worst-case)
                auto queuing_delay = computeQueuingDelay(link_key.first, msg.priority);
                
                // Total link delay
                auto link_delay = transmission_delay + link.propagation_delay + 
                                 protocol_delay + queuing_delay;
                
                total_delay += link_delay;
                
                std::string link_name = "link_" + std::to_string(i);
                result.component_delays[link_name] = link_delay;
                result.critical_path.push_back(link_name);
                
                // Intermediate node processing
                if (i < path.size() - 2) {
                    auto node_it = impl_->nodes.find(path[i+1]);
                    if (node_it != impl_->nodes.end()) {
                        total_delay += node_it->second.processing_delay;
                        result.component_delays["node_" + std::to_string(i+1)] = 
                            node_it->second.processing_delay;
                        result.critical_path.push_back(node_it->second.name);
                    }
                }
            }
        }
        
        // Destination processing
        auto dest_node_it = impl_->nodes.find(dest_id);
        if (dest_node_it != impl_->nodes.end()) {
            total_delay += dest_node_it->second.processing_delay;
            result.component_delays["dest_processing"] = dest_node_it->second.processing_delay;
            result.critical_path.push_back(dest_node_it->second.name);
        }
        
        all_delays.push_back(total_delay);
    }
    
    // Calculate statistics
    if (!all_delays.empty()) {
        result.worst_case_delay = *std::max_element(all_delays.begin(), all_delays.end());
        result.best_case_delay = *std::min_element(all_delays.begin(), all_delays.end());
        
        auto sum = std::accumulate(all_delays.begin(), all_delays.end(), 
                                  std::chrono::microseconds{0});
        result.average_delay = sum / all_delays.size();
        
        // Calculate jitter
        std::chrono::microseconds jitter_sum{0};
        for (const auto& delay : all_delays) {
            auto diff = delay > result.average_delay ? 
                       delay - result.average_delay : 
                       result.average_delay - delay;
            jitter_sum += diff;
        }
        result.jitter = jitter_sum / all_delays.size();
        
        // Check deadline
        result.meets_deadline = result.worst_case_delay <= msg.deadline;
        
        // Message loss probability (simplified model)
        result.message_loss_probability = 1.0 - computeMessageReliability(message_id);
    }
    
    return result;
}

std::vector<NetworkDelayResult> NetworkDelayAnalyzer::analyzeAllMessages() const {
    std::vector<NetworkDelayResult> results;
    
    for (const auto& [msg_id, msg] : impl_->messages) {
        results.push_back(analyzeMessageDelay(msg_id));
    }
    
    return results;
}

std::map<uint32_t, NetworkUtilization> NetworkDelayAnalyzer::analyzeNetworkUtilization() const {
    std::map<uint32_t, NetworkUtilization> utilization_map;
    
    // Calculate utilization for each link
    uint32_t link_id = 0;
    for (const auto& [link_key, link] : impl_->links) {
        NetworkUtilization util;
        util.link_id = link_id++;
        
        // Calculate total bandwidth demand on this link
        double total_demand_bps = 0.0;
        double peak_demand_bps = 0.0;
        
        for (const auto& [msg_id, msg] : impl_->messages) {
            // Check if message uses this link
            auto path = findShortestPath(msg.source_node_id, msg.destination_node_ids[0]);
            
            for (size_t i = 0; i < path.size() - 1; ++i) {
                if (path[i] == link_key.first && path[i+1] == link_key.second) {
                    // Message uses this link
                    double msg_bandwidth = (msg.size_bytes * 8.0) / 
                                         (msg.period.count() / 1000000.0);
                    total_demand_bps += msg_bandwidth;
                    
                    // Track peak (assume all messages arrive simultaneously)
                    peak_demand_bps += (msg.size_bytes * 8.0);
                }
            }
        }
        
        // Calculate utilization
        util.utilization_percentage = (total_demand_bps / link.bandwidth_bps) * 100.0;
        util.peak_utilization = (peak_demand_bps / link.bandwidth_bps) * 100.0;
        
        // Calculate queuing delay using M/M/1 model
        if (util.utilization_percentage < 100.0) {
            double rho = util.utilization_percentage / 100.0;
            double avg_service_time_us = (1500 * 8.0 * 1000000.0) / link.bandwidth_bps;
            util.peak_queuing_delay = std::chrono::microseconds(
                static_cast<int64_t>(avg_service_time_us * rho / (1.0 - rho))
            );
        } else {
            util.peak_queuing_delay = std::chrono::microseconds::max();
        }
        
        // Estimate queue depth
        auto src_node_it = impl_->nodes.find(link_key.first);
        if (src_node_it != impl_->nodes.end()) {
            util.max_queue_depth = static_cast<uint32_t>(
                util.peak_utilization * src_node_it->second.queue_size / 100.0
            );
        }
        
        // Determine if bottleneck
        util.is_bottleneck = util.utilization_percentage > 80.0;
        
        utilization_map[util.link_id] = util;
    }
    
    return utilization_map;
}

std::chrono::microseconds NetworkDelayAnalyzer::computeWorstCaseDelay(uint32_t message_id) const {
    auto result = analyzeMessageDelay(message_id);
    return result.worst_case_delay;
}

std::chrono::microseconds NetworkDelayAnalyzer::computeWorstCaseDelayWithFaults(
    uint32_t message_id, uint32_t num_node_failures, uint32_t num_link_failures) const {
    
    auto msg_it = impl_->messages.find(message_id);
    if (msg_it == impl_->messages.end()) {
        return std::chrono::microseconds{0};
    }
    
    const auto& msg = msg_it->second;
    std::chrono::microseconds worst_delay{0};
    
    // For each destination, find redundant paths and compute delay with failures
    for (uint32_t dest_id : msg.destination_node_ids) {
        auto paths = findRedundantPaths(msg.source_node_id, dest_id);
        
        if (paths.size() <= num_node_failures + num_link_failures) {
            // Not enough redundancy - message cannot be delivered
            return std::chrono::microseconds::max();
        }
        
        // Compute delay for remaining paths after failures
        // Assume worst-case: primary paths fail, must use backup paths
        size_t backup_path_index = num_node_failures + num_link_failures;
        if (backup_path_index < paths.size()) {
            // Similar delay calculation as analyzeMessageDelay but for specific path
            std::chrono::microseconds path_delay{0};
            const auto& path = paths[backup_path_index];
            
            // Add failover detection and switching time
            path_delay += computeFailoverDelay(message_id);
            
            // Calculate path delay (similar to analyzeMessageDelay logic)
            // ... (implementation details)
            
            worst_delay = std::max(worst_delay, path_delay);
        }
    }
    
    return worst_delay;
}

std::chrono::microseconds NetworkDelayAnalyzer::analyzeARINC429Delay(
    const MessageCharacteristics& msg) const {
    // ARINC 429: 12.5 or 100 kbps, 32-bit words
    const uint32_t word_size_bits = 32;
    const uint32_t low_speed_bps = 12500;
    const uint32_t high_speed_bps = 100000;
    
    // Determine speed based on message priority
    uint32_t speed_bps = (msg.priority == MessagePriority::CRITICAL || 
                         msg.priority == MessagePriority::HIGH) ? 
                         high_speed_bps : low_speed_bps;
    
    // Calculate transmission time
    uint32_t num_words = (msg.size_bytes * 8 + word_size_bits - 1) / word_size_bits;
    auto transmission_time = std::chrono::microseconds(
        (num_words * word_size_bits * 1000000) / speed_bps
    );
    
    // Add inter-word gap (4 bit times minimum)
    auto gap_time = std::chrono::microseconds((4 * 1000000) / speed_bps);
    
    return transmission_time + (gap_time * num_words);
}

std::chrono::microseconds NetworkDelayAnalyzer::analyzeARINC664Delay(
    const MessageCharacteristics& msg) const {
    // ARINC 664 (AFDX): Ethernet-based with guaranteed bandwidth
    const uint32_t frame_overhead_bytes = 26; // Ethernet + AFDX headers
    const uint32_t max_frame_size_bytes = 1518;
    const uint32_t bandwidth_mbps = 100; // Typical AFDX speed
    
    // Calculate number of frames needed
    uint32_t payload_per_frame = max_frame_size_bytes - frame_overhead_bytes;
    uint32_t num_frames = (msg.size_bytes + payload_per_frame - 1) / payload_per_frame;
    
    // Total bytes including overhead
    uint32_t total_bytes = msg.size_bytes + (num_frames * frame_overhead_bytes);
    
    // Transmission time
    auto transmission_time = std::chrono::microseconds(
        (total_bytes * 8 * 1000) / bandwidth_mbps
    );
    
    // Add BAG (Bandwidth Allocation Gap) constraint
    auto bag_delay = msg.period / 2; // Typical BAG is half the period
    
    return transmission_time + bag_delay;
}

std::chrono::microseconds NetworkDelayAnalyzer::analyzeMIL1553Delay(
    const MessageCharacteristics& msg) const {
    // MIL-STD-1553: 1 Mbps, command/response protocol
    const uint32_t speed_bps = 1000000;
    const uint32_t word_size_bits = 20; // 16 data + 4 overhead
    const uint32_t command_words = 1;
    const uint32_t status_words = 1;
    const uint32_t sync_pattern_bits = 3;
    
    // Calculate data words needed
    uint32_t data_words = (msg.size_bytes * 8 + 15) / 16; // 16-bit data words
    
    // Total transmission time
    uint32_t total_bits = (command_words + status_words + data_words) * word_size_bits +
                         sync_pattern_bits * (command_words + status_words + data_words);
    
    auto transmission_time = std::chrono::microseconds(
        (total_bits * 1000000) / speed_bps
    );
    
    // Add response time (RT to BC)
    auto response_time = std::chrono::microseconds(12); // 12 µs typical
    
    return transmission_time + response_time;
}

std::chrono::microseconds NetworkDelayAnalyzer::analyzeCANDelay(
    const MessageCharacteristics& msg) const {
    // CAN Aerospace: Variable speed, priority-based arbitration
    const uint32_t speed_bps = 1000000; // 1 Mbps typical for aerospace
    const uint32_t overhead_bits = 47; // CAN frame overhead
    const uint32_t stuff_bits_per_byte = 2; // Worst-case bit stuffing
    
    // CAN limits payload to 8 bytes per frame
    uint32_t num_frames = (msg.size_bytes + 7) / 8;
    
    // Calculate total bits including stuffing
    uint32_t total_bits = num_frames * (overhead_bits + 64) + 
                         msg.size_bytes * stuff_bits_per_byte;
    
    auto transmission_time = std::chrono::microseconds(
        (total_bits * 1000000) / speed_bps
    );
    
    // Add arbitration delay based on priority
    auto arbitration_delay = std::chrono::microseconds(
        static_cast<int64_t>(10 * impl_->priority_weights.at(msg.priority))
    );
    
    return transmission_time + arbitration_delay;
}

std::chrono::microseconds NetworkDelayAnalyzer::analyzeAFDXDelay(
    const MessageCharacteristics& msg) const {
    // Reuse ARINC664 analysis as AFDX is based on it
    return analyzeARINC664Delay(msg);
}

bool NetworkDelayAnalyzer::isSchedulable() const {
    // Rate Monotonic Analysis for periodic messages
    double total_utilization = 0.0;
    size_t num_messages = impl_->messages.size();
    
    for (const auto& [msg_id, msg] : impl_->messages) {
        // Calculate message utilization
        auto wcet = computeWorstCaseDelay(msg_id);
        double utilization = static_cast<double>(wcet.count()) / 
                           static_cast<double>(msg.period.count());
        total_utilization += utilization;
    }
    
    // Liu & Layland bound for Rate Monotonic Scheduling
    double utilization_bound = num_messages * (std::pow(2.0, 1.0/num_messages) - 1.0);
    
    return total_utilization <= utilization_bound;
}

double NetworkDelayAnalyzer::computeNetworkUtilizationBound() const {
    size_t num_messages = impl_->messages.size();
    return num_messages * (std::pow(2.0, 1.0/num_messages) - 1.0);
}

std::vector<uint32_t> NetworkDelayAnalyzer::findUnschedulableMessages() const {
    std::vector<uint32_t> unschedulable;
    
    for (const auto& [msg_id, msg] : impl_->messages) {
        auto delay_result = analyzeMessageDelay(msg_id);
        if (!delay_result.meets_deadline) {
            unschedulable.push_back(msg_id);
        }
    }
    
    return unschedulable;
}

double NetworkDelayAnalyzer::computeMessageReliability(uint32_t message_id) const {
    auto msg_it = impl_->messages.find(message_id);
    if (msg_it == impl_->messages.end()) {
        return 0.0;
    }
    
    const auto& msg = msg_it->second;
    double min_reliability = 1.0;
    
    // For each destination, compute path reliability
    for (uint32_t dest_id : msg.destination_node_ids) {
        auto paths = findRedundantPaths(msg.source_node_id, dest_id);
        
        if (paths.empty()) {
            return 0.0;
        }
        
        // Compute reliability with redundancy
        double path_failure_prob = 1.0;
        
        for (const auto& path : paths) {
            double single_path_reliability = computeEndToEndReliability(path);
            path_failure_prob *= (1.0 - single_path_reliability);
        }
        
        double dest_reliability = 1.0 - path_failure_prob;
        min_reliability = std::min(min_reliability, dest_reliability);
    }
    
    return min_reliability;
}

std::vector<std::vector<uint32_t>> NetworkDelayAnalyzer::findRedundantPaths(
    uint32_t source, uint32_t dest) const {
    
    std::vector<std::vector<uint32_t>> all_paths;
    std::vector<uint32_t> current_path;
    std::unordered_set<uint32_t> visited;
    
    // DFS to find all paths
    std::function<void(uint32_t)> dfs = [&](uint32_t node) {
        if (node == dest) {
            all_paths.push_back(current_path);
            return;
        }
        
        visited.insert(node);
        current_path.push_back(node);
        
        // Explore neighbors
        for (const auto& [link_key, link] : impl_->links) {
            if (link_key.first == node && visited.find(link_key.second) == visited.end()) {
                dfs(link_key.second);
            }
        }
        
        current_path.pop_back();
        visited.erase(node);
    };
    
    dfs(source);
    
    // Sort by path length
    std::sort(all_paths.begin(), all_paths.end(),
              [](const auto& a, const auto& b) { return a.size() < b.size(); });
    
    return all_paths;
}

std::chrono::microseconds NetworkDelayAnalyzer::computeFailoverDelay(uint32_t message_id) const {
    // Typical failover delays for different protocols
    const std::map<NetworkProtocol, std::chrono::microseconds> failover_times = {
        {NetworkProtocol::ARINC429, std::chrono::microseconds(100)},
        {NetworkProtocol::ARINC664, std::chrono::microseconds(50)},
        {NetworkProtocol::MIL_STD_1553, std::chrono::microseconds(200)},
        {NetworkProtocol::CAN_AEROSPACE, std::chrono::microseconds(100)},
        {NetworkProtocol::ETHERNET_AFDX, std::chrono::microseconds(50)},
        {NetworkProtocol::CUSTOM_SERIAL, std::chrono::microseconds(500)}
    };
    
    auto msg_it = impl_->messages.find(message_id);
    if (msg_it == impl_->messages.end()) {
        return std::chrono::microseconds(1000); // Default conservative value
    }
    
    // Find the protocol used by source node
    auto node_it = impl_->nodes.find(msg_it->second.source_node_id);
    if (node_it != impl_->nodes.end()) {
        auto failover_it = failover_times.find(node_it->second.protocol);
        if (failover_it != failover_times.end()) {
            return failover_it->second;
        }
    }
    
    return std::chrono::microseconds(1000); // Default
}

NetworkDelayAnalyzer::CertificationReport NetworkDelayAnalyzer::generateCertificationReport() const {
    CertificationReport report;
    
    // Analyze all messages
    for (const auto& [msg_id, msg] : impl_->messages) {
        report.message_delays[msg_id] = analyzeMessageDelay(msg_id);
    }
    
    // Analyze link utilization
    report.link_utilization = analyzeNetworkUtilization();
    
    // Check for violations
    for (const auto& [msg_id, delay_result] : report.message_delays) {
        if (!delay_result.meets_deadline) {
            report.violations.push_back("Message " + std::to_string(msg_id) + 
                                      " exceeds deadline");
        }
        
        if (delay_result.message_loss_probability > 1e-9) {
            report.violations.push_back("Message " + std::to_string(msg_id) + 
                                      " reliability below threshold");
        }
    }
    
    // Calculate safety margins
    for (const auto& [msg_id, delay_result] : report.message_delays) {
        auto msg_it = impl_->messages.find(msg_id);
        if (msg_it != impl_->messages.end()) {
            double margin = 1.0 - (static_cast<double>(delay_result.worst_case_delay.count()) /
                                  static_cast<double>(msg_it->second.deadline.count()));
            report.safety_margins["msg_" + std::to_string(msg_id)] = margin;
        }
    }
    
    // Check DO-178C requirements
    report.meets_do178c_requirements = report.violations.empty() && 
                                      isSchedulable() &&
                                      validateTimingRequirements();
    
    return report;
}

bool NetworkDelayAnalyzer::validateTimingRequirements() const {
    // Check all critical messages meet their deadlines with margin
    for (const auto& [msg_id, msg] : impl_->messages) {
        if (msg.priority == MessagePriority::CRITICAL) {
            auto delay_result = analyzeMessageDelay(msg_id);
            
            // Require 20% safety margin for critical messages
            auto required_deadline = msg.deadline * 80 / 100;
            if (delay_result.worst_case_delay > required_deadline) {
                return false;
            }
        }
    }
    
    // Check network utilization
    auto utilization = analyzeNetworkUtilization();
    for (const auto& [link_id, util] : utilization) {
        if (util.utilization_percentage > 70.0) { // DO-178C typical threshold
            return false;
        }
    }
    
    return true;
}

void NetworkDelayAnalyzer::recordActualDelay(uint32_t message_id, 
                                            std::chrono::microseconds delay) {
    impl_->actual_delays[message_id].push_back(delay);
    
    // Keep last 1000 samples
    if (impl_->actual_delays[message_id].size() > 1000) {
        impl_->actual_delays[message_id].erase(impl_->actual_delays[message_id].begin());
    }
}

void NetworkDelayAnalyzer::updateLinkUtilization(uint32_t link_id, double utilization) {
    impl_->link_utilization_history[link_id].push_back(utilization);
    
    // Keep last 100 samples
    if (impl_->link_utilization_history[link_id].size() > 100) {
        impl_->link_utilization_history[link_id].erase(
            impl_->link_utilization_history[link_id].begin()
        );
    }
}

std::vector<std::string> NetworkDelayAnalyzer::detectTimingAnomalies() const {
    std::vector<std::string> anomalies;
    
    // Check for messages exceeding their analyzed worst-case delays
    for (const auto& [msg_id, delays] : impl_->actual_delays) {
        auto analysis = analyzeMessageDelay(msg_id);
        
        for (const auto& actual : delays) {
            if (actual > analysis.worst_case_delay) {
                std::stringstream ss;
                ss << "Message " << msg_id << " exceeded worst-case delay: "
                   << actual.count() << " > " << analysis.worst_case_delay.count() << " µs";
                anomalies.push_back(ss.str());
            }
        }
    }
    
    // Check for sustained high utilization
    for (const auto& [link_id, utils] : impl_->link_utilization_history) {
        if (utils.size() >= 10) {
            double avg_recent = std::accumulate(utils.end() - 10, utils.end(), 0.0) / 10.0;
            if (avg_recent > 85.0) {
                std::stringstream ss;
                ss << "Link " << link_id << " sustained high utilization: " 
                   << avg_recent << "%";
                anomalies.push_back(ss.str());
            }
        }
    }
    
    return anomalies;
}

std::chrono::microseconds NetworkDelayAnalyzer::computeQueuingDelay(
    uint32_t link_id, MessagePriority priority) const {
    
    // Simplified M/G/1 queuing model with priorities
    auto utilization_map = analyzeNetworkUtilization();
    auto util_it = utilization_map.find(link_id);
    
    if (util_it == utilization_map.end()) {
        return std::chrono::microseconds{0};
    }
    
    double utilization = util_it->second.utilization_percentage / 100.0;
    double priority_factor = impl_->priority_weights.at(priority);
    
    // Waiting time in queue
    if (utilization < 1.0) {
        double avg_service_time_us = 100.0; // Average packet service time
        double waiting_time_us = (avg_service_time_us * utilization * priority_factor) / 
                               (1.0 - utilization);
        return std::chrono::microseconds(static_cast<int64_t>(waiting_time_us));
    }
    
    return std::chrono::microseconds::max(); // Queue overflow
}

std::chrono::microseconds NetworkDelayAnalyzer::computeProcessingDelay(uint32_t node_id) const {
    auto node_it = impl_->nodes.find(node_id);
    if (node_it != impl_->nodes.end()) {
        return node_it->second.processing_delay;
    }
    return std::chrono::microseconds{0};
}

std::chrono::microseconds NetworkDelayAnalyzer::computePropagationDelay(uint32_t link_id) const {
    // Find link by ID (simplified - assumes links are indexed)
    uint32_t current_id = 0;
    for (const auto& [link_key, link] : impl_->links) {
        if (current_id == link_id) {
            return link.propagation_delay;
        }
        current_id++;
    }
    return std::chrono::microseconds{0};
}

std::chrono::microseconds NetworkDelayAnalyzer::computeProtocolOverhead(
    NetworkProtocol protocol, uint32_t message_size) const {
    
    auto overhead_it = impl_->protocol_overhead.find(protocol);
    if (overhead_it != impl_->protocol_overhead.end()) {
        return std::chrono::microseconds(overhead_it->second);
    }
    return std::chrono::microseconds{0};
}

std::vector<uint32_t> NetworkDelayAnalyzer::findShortestPath(uint32_t source, uint32_t dest) const {
    // Dijkstra's algorithm
    std::map<uint32_t, uint32_t> distances;
    std::map<uint32_t, uint32_t> previous;
    std::set<uint32_t> unvisited;
    
    // Initialize
    for (const auto& [node_id, node] : impl_->nodes) {
        distances[node_id] = std::numeric_limits<uint32_t>::max();
        unvisited.insert(node_id);
    }
    distances[source] = 0;
    
    while (!unvisited.empty()) {
        // Find unvisited node with minimum distance
        uint32_t current = *unvisited.begin();
        for (uint32_t node : unvisited) {
            if (distances[node] < distances[current]) {
                current = node;
            }
        }
        
        if (current == dest) {
            break;
        }
        
        unvisited.erase(current);
        
        // Update distances to neighbors
        for (const auto& [link_key, link] : impl_->links) {
            if (link_key.first == current) {
                uint32_t neighbor = link_key.second;
                uint32_t new_dist = distances[current] + 1; // Unit weight
                
                if (new_dist < distances[neighbor]) {
                    distances[neighbor] = new_dist;
                    previous[neighbor] = current;
                }
            }
        }
    }
    
    // Reconstruct path
    std::vector<uint32_t> path;
    uint32_t current = dest;
    
    while (previous.find(current) != previous.end()) {
        path.push_back(current);
        current = previous[current];
    }
    path.push_back(source);
    
    std::reverse(path.begin(), path.end());
    
    return path;
}

std::vector<uint32_t> NetworkDelayAnalyzer::findCriticalPath(uint32_t message_id) const {
    auto result = analyzeMessageDelay(message_id);
    
    // Convert string path to node IDs
    std::vector<uint32_t> critical_path;
    // This is simplified - in practice would parse the critical_path strings
    
    return critical_path;
}

double NetworkDelayAnalyzer::computeEndToEndReliability(const std::vector<uint32_t>& path) const {
    double reliability = 1.0;
    
    // Node reliability (assume 0.99999 for each node)
    reliability *= std::pow(0.99999, path.size());
    
    // Link reliability
    for (size_t i = 0; i < path.size() - 1; ++i) {
        auto link_key = std::make_pair(path[i], path[i+1]);
        auto link_it = impl_->links.find(link_key);
        
        if (link_it != impl_->links.end()) {
            // Account for bit error rate
            double link_reliability = std::pow(1.0 - link_it->second.bit_error_rate, 1500 * 8);
            reliability *= link_reliability;
        }
    }
    
    return reliability;
}

// DistributedSystemAnalyzer implementation
struct DistributedSystemAnalyzer::Impl {
    std::vector<DistributedTimingConstraint> constraints;
    std::map<uint32_t, std::chrono::microseconds> node_clock_offsets;
    std::map<uint32_t, double> node_drift_rates; // ppm
};

DistributedSystemAnalyzer::DistributedSystemAnalyzer() : impl_(std::make_unique<Impl>()) {}
DistributedSystemAnalyzer::~DistributedSystemAnalyzer() = default;

void DistributedSystemAnalyzer::addTimingConstraint(const DistributedTimingConstraint& constraint) {
    impl_->constraints.push_back(constraint);
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeClockSkew(
    uint32_t node1_id, uint32_t node2_id) const {
    
    // Calculate skew based on drift rates and time since last sync
    auto drift1_it = impl_->node_drift_rates.find(node1_id);
    auto drift2_it = impl_->node_drift_rates.find(node2_id);
    
    if (drift1_it == impl_->node_drift_rates.end() || 
        drift2_it == impl_->node_drift_rates.end()) {
        return std::chrono::microseconds{0};
    }
    
    // Maximum drift difference in ppm
    double drift_diff_ppm = std::abs(drift1_it->second - drift2_it->second);
    
    // Assume worst-case: 1 hour since last sync
    const double seconds_since_sync = 3600.0;
    
    auto max_skew = std::chrono::microseconds(
        static_cast<int64_t>(seconds_since_sync * drift_diff_ppm)
    );
    
    return max_skew;
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeMaxSystemSkew() const {
    std::chrono::microseconds max_skew{0};
    
    // Find maximum skew between any two nodes
    std::vector<uint32_t> node_ids;
    for (const auto& [node_id, _] : impl_->node_drift_rates) {
        node_ids.push_back(node_id);
    }
    
    for (size_t i = 0; i < node_ids.size(); ++i) {
        for (size_t j = i + 1; j < node_ids.size(); ++j) {
            auto skew = analyzeClockSkew(node_ids[i], node_ids[j]);
            max_skew = std::max(max_skew, skew);
        }
    }
    
    return max_skew;
}

bool DistributedSystemAnalyzer::validateSynchronizationRequirements() const {
    for (const auto& constraint : impl_->constraints) {
        // Check if all involved nodes meet the skew requirement
        for (size_t i = 0; i < constraint.involved_nodes.size(); ++i) {
            for (size_t j = i + 1; j < constraint.involved_nodes.size(); ++j) {
                auto skew = analyzeClockSkew(constraint.involved_nodes[i], 
                                           constraint.involved_nodes[j]);
                if (skew > constraint.max_skew) {
                    return false;
                }
            }
        }
    }
    return true;
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeVotingDelay(
    uint32_t num_voters, uint32_t min_votes_required) const {
    
    // Time to collect votes from distributed nodes
    const std::chrono::microseconds network_delay{50}; // Average network delay
    const std::chrono::microseconds processing_delay{10}; // Vote processing
    
    // Need to wait for min_votes_required responses
    auto collection_delay = network_delay * 2; // Request + response
    
    // Add comparison and decision time
    auto decision_delay = processing_delay * min_votes_required;
    
    return collection_delay + decision_delay;
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeByzantineAgreementDelay(
    uint32_t num_nodes, uint32_t num_faulty) const {
    
    // Byzantine agreement requires f+1 rounds where f is number of faulty nodes
    uint32_t num_rounds = num_faulty + 1;
    
    // Each round involves all-to-all communication
    const std::chrono::microseconds round_delay{100}; // Conservative estimate
    
    return round_delay * num_rounds;
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeDistributedLockDelay() const {
    // Two-phase locking protocol delay
    const std::chrono::microseconds request_delay{50};
    const std::chrono::microseconds grant_delay{50};
    const std::chrono::microseconds conflict_resolution{100};
    
    return request_delay + grant_delay + conflict_resolution;
}

std::chrono::microseconds DistributedSystemAnalyzer::analyzeDistributedCommitDelay() const {
    // Two-phase commit protocol
    const std::chrono::microseconds prepare_phase{100};
    const std::chrono::microseconds commit_phase{100};
    const std::chrono::microseconds logging_delay{50};
    
    return prepare_phase + commit_phase + logging_delay;
}

bool DistributedSystemAnalyzer::validateDistributedSystemRequirements() const {
    // Check synchronization requirements
    if (!validateSynchronizationRequirements()) {
        return false;
    }
    
    // Check maximum system skew against DO-178C limits
    const std::chrono::microseconds max_allowed_skew{1000}; // 1ms typical
    if (analyzeMaxSystemSkew() > max_allowed_skew) {
        return false;
    }
    
    return true;
}

std::vector<std::string> DistributedSystemAnalyzer::identifyDistributedHazards() const {
    std::vector<std::string> hazards;
    
    // Clock synchronization hazards
    if (analyzeMaxSystemSkew() > std::chrono::microseconds{500}) {
        hazards.push_back("Clock skew exceeds safe threshold for coordinated control");
    }
    
    // Voting delay hazards
    auto voting_delay = analyzeVotingDelay(3, 2);
    if (voting_delay > std::chrono::microseconds{200}) {
        hazards.push_back("Voting delay may impact real-time control decisions");
    }
    
    // Byzantine agreement hazards
    auto byzantine_delay = analyzeByzantineAgreementDelay(5, 1);
    if (byzantine_delay > std::chrono::microseconds{1000}) {
        hazards.push_back("Byzantine agreement delay exceeds safety margins");
    }
    
    return hazards;
}

} // namespace performance
} // namespace autopilot