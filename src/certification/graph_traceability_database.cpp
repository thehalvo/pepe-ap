#include "graph_traceability_database.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <filesystem>
#include <regex>
#include <iomanip>
#include <ctime>

namespace ap {
namespace certification {

namespace {

const std::map<std::string, std::pair<std::string, std::string>> REQUIREMENT_PATTERNS = {
    {"FR-FCC", {"Functional Requirement", "FCC"}},
    {"PR-FCC", {"Performance Requirement", "FCC"}},
    {"IR-FCC", {"Interface Requirement", "FCC"}},
    {"SR-FCC", {"Safety Requirement", "FCC"}},
    {"DR-FCC", {"Design Requirement", "FCC"}},
    {"VR-FCC", {"Verification Requirement", "FCC"}},
    {"FR-AFDM", {"Functional Requirement", "AFDM"}},
    {"PR-AFDM", {"Performance Requirement", "AFDM"}},
    {"IR-AFDM", {"Interface Requirement", "AFDM"}},
    {"SR-AFDM", {"Safety Requirement", "AFDM"}},
    {"DR-AFDM", {"Design Requirement", "AFDM"}},
    {"VR-AFDM", {"Verification Requirement", "AFDM"}},
    {"FR-SIF", {"Functional Requirement", "SIF"}},
    {"PR-SIF", {"Performance Requirement", "SIF"}},
    {"IR-SIF", {"Interface Requirement", "SIF"}},
    {"SR-SIF", {"Safety Requirement", "SIF"}},
    {"DR-SIF", {"Design Requirement", "SIF"}},
    {"VR-SIF", {"Verification Requirement", "SIF"}},
    {"FR-FEP", {"Functional Requirement", "FEP"}},
    {"PR-FEP", {"Performance Requirement", "FEP"}},
    {"IR-FEP", {"Interface Requirement", "FEP"}},
    {"SR-FEP", {"Safety Requirement", "FEP"}},
    {"DR-FEP", {"Design Requirement", "FEP"}},
    {"VR-FEP", {"Verification Requirement", "FEP"}},
    {"FR-SP", {"Functional Requirement", "SP"}},
    {"PR-SP", {"Performance Requirement", "SP"}},
    {"IR-SP", {"Interface Requirement", "SP"}},
    {"SR-SP", {"Safety Requirement", "SP"}},
    {"DR-SP", {"Design Requirement", "SP"}},
    {"VR-SP", {"Verification Requirement", "SP"}},
    {"CR-SW", {"Certification Requirement", "SW"}},
    {"CR-SYS", {"Certification Requirement", "SYS"}},
    {"CR-HW", {"Certification Requirement", "HW"}},
    {"CR-PT", {"Certification Requirement", "PT"}},
    {"CR-DEL", {"Certification Requirement", "DEL"}}
};

const std::map<std::string, DesignAssuranceLevel> COMPONENT_DAL_MAPPING = {
    {"FCC", DesignAssuranceLevel::DAL_A},
    {"AFDM", DesignAssuranceLevel::DAL_B},
    {"SIF", DesignAssuranceLevel::DAL_B},
    {"FEP", DesignAssuranceLevel::DAL_A},
    {"SP", DesignAssuranceLevel::DAL_A},
    {"SW", DesignAssuranceLevel::DAL_A},
    {"SYS", DesignAssuranceLevel::DAL_A},
    {"HW", DesignAssuranceLevel::DAL_A},
    {"PT", DesignAssuranceLevel::DAL_A},
    {"DEL", DesignAssuranceLevel::DAL_A}
};

std::string getCurrentTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&time), "%Y-%m-%d %H:%M:%S");
    return ss.str();
}

}  // anonymous namespace

GraphTraceabilityDatabase::GraphTraceabilityDatabase()
    : created_(std::chrono::system_clock::now()),
      modified_(std::chrono::system_clock::now()) {
}

GraphTraceabilityDatabase::~GraphTraceabilityDatabase() = default;

StatusCode GraphTraceabilityDatabase::initialize(const std::string& project_name,
                                                  const std::string& certification_basis) {
    project_name_ = project_name;
    certification_basis_ = certification_basis;
    created_ = std::chrono::system_clock::now();
    modified_ = std::chrono::system_clock::now();
    return StatusCode::SUCCESS;
}

bool GraphTraceabilityDatabase::addNode(const GraphNode& node) {
    if (nodes_.find(node.id) != nodes_.end()) {
        return false;
    }

    nodes_[node.id] = node;
    adjacency_list_[node.id] = {};
    reverse_adjacency_list_[node.id] = {};

    node_index_by_type_[node.type].insert(node.id);
    if (!node.component.empty()) {
        node_index_by_component_[node.component].insert(node.id);
    }
    node_index_by_dal_[node.dal_level].insert(node.id);

    modified_ = std::chrono::system_clock::now();
    return true;
}

bool GraphTraceabilityDatabase::addEdge(const GraphEdge& edge) {
    if (nodes_.find(edge.source_id) == nodes_.end() ||
        nodes_.find(edge.target_id) == nodes_.end()) {
        return false;
    }

    edges_.push_back(edge);
    adjacency_list_[edge.source_id].push_back(edge.target_id);
    reverse_adjacency_list_[edge.target_id].push_back(edge.source_id);

    if (edge.bidirectional) {
        adjacency_list_[edge.target_id].push_back(edge.source_id);
        reverse_adjacency_list_[edge.source_id].push_back(edge.target_id);
    }

    modified_ = std::chrono::system_clock::now();
    return true;
}

bool GraphTraceabilityDatabase::removeNode(const std::string& node_id) {
    auto it = nodes_.find(node_id);
    if (it == nodes_.end()) {
        return false;
    }

    const GraphNode& node = it->second;
    node_index_by_type_[node.type].erase(node_id);
    if (!node.component.empty()) {
        node_index_by_component_[node.component].erase(node_id);
    }
    node_index_by_dal_[node.dal_level].erase(node_id);

    edges_.erase(
        std::remove_if(edges_.begin(), edges_.end(),
            [&node_id](const GraphEdge& e) {
                return e.source_id == node_id || e.target_id == node_id;
            }),
        edges_.end()
    );

    adjacency_list_.erase(node_id);
    reverse_adjacency_list_.erase(node_id);

    for (auto& [id, neighbors] : adjacency_list_) {
        neighbors.erase(
            std::remove(neighbors.begin(), neighbors.end(), node_id),
            neighbors.end()
        );
    }
    for (auto& [id, neighbors] : reverse_adjacency_list_) {
        neighbors.erase(
            std::remove(neighbors.begin(), neighbors.end(), node_id),
            neighbors.end()
        );
    }

    nodes_.erase(it);
    modified_ = std::chrono::system_clock::now();
    return true;
}

bool GraphTraceabilityDatabase::removeEdge(const std::string& source_id,
                                            const std::string& target_id) {
    auto it = std::find_if(edges_.begin(), edges_.end(),
        [&](const GraphEdge& e) {
            return e.source_id == source_id && e.target_id == target_id;
        });

    if (it == edges_.end()) {
        return false;
    }

    bool bidirectional = it->bidirectional;
    edges_.erase(it);

    auto& adj = adjacency_list_[source_id];
    adj.erase(std::remove(adj.begin(), adj.end(), target_id), adj.end());

    auto& rev = reverse_adjacency_list_[target_id];
    rev.erase(std::remove(rev.begin(), rev.end(), source_id), rev.end());

    if (bidirectional) {
        auto& adj2 = adjacency_list_[target_id];
        adj2.erase(std::remove(adj2.begin(), adj2.end(), source_id), adj2.end());

        auto& rev2 = reverse_adjacency_list_[source_id];
        rev2.erase(std::remove(rev2.begin(), rev2.end(), target_id), rev2.end());
    }

    modified_ = std::chrono::system_clock::now();
    return true;
}

std::optional<GraphNode> GraphTraceabilityDatabase::getNode(const std::string& node_id) const {
    auto it = nodes_.find(node_id);
    if (it != nodes_.end()) {
        return it->second;
    }
    return std::nullopt;
}

std::vector<GraphNode> GraphTraceabilityDatabase::getNodesByType(GraphNodeType type) const {
    std::vector<GraphNode> result;
    auto it = node_index_by_type_.find(type);
    if (it != node_index_by_type_.end()) {
        for (const auto& node_id : it->second) {
            auto node_it = nodes_.find(node_id);
            if (node_it != nodes_.end()) {
                result.push_back(node_it->second);
            }
        }
    }
    return result;
}

std::vector<GraphNode> GraphTraceabilityDatabase::getNodesByComponent(
    const std::string& component) const {
    std::vector<GraphNode> result;
    auto it = node_index_by_component_.find(component);
    if (it != node_index_by_component_.end()) {
        for (const auto& node_id : it->second) {
            auto node_it = nodes_.find(node_id);
            if (node_it != nodes_.end()) {
                result.push_back(node_it->second);
            }
        }
    }
    return result;
}

std::vector<GraphNode> GraphTraceabilityDatabase::getNodesByDAL(
    DesignAssuranceLevel dal_level) const {
    std::vector<GraphNode> result;
    auto it = node_index_by_dal_.find(dal_level);
    if (it != node_index_by_dal_.end()) {
        for (const auto& node_id : it->second) {
            auto node_it = nodes_.find(node_id);
            if (node_it != nodes_.end()) {
                result.push_back(node_it->second);
            }
        }
    }
    return result;
}

std::vector<std::string> GraphTraceabilityDatabase::getSuccessors(
    const std::string& node_id,
    std::optional<GraphEdgeType> edge_type) const {

    auto it = adjacency_list_.find(node_id);
    if (it == adjacency_list_.end()) {
        return {};
    }

    if (!edge_type.has_value()) {
        return it->second;
    }

    std::vector<std::string> result;
    for (const auto& target : it->second) {
        for (const auto& edge : edges_) {
            if (edge.source_id == node_id && edge.target_id == target &&
                edge.type == edge_type.value()) {
                result.push_back(target);
                break;
            }
        }
    }
    return result;
}

std::vector<std::string> GraphTraceabilityDatabase::getPredecessors(
    const std::string& node_id,
    std::optional<GraphEdgeType> edge_type) const {

    auto it = reverse_adjacency_list_.find(node_id);
    if (it == reverse_adjacency_list_.end()) {
        return {};
    }

    if (!edge_type.has_value()) {
        return it->second;
    }

    std::vector<std::string> result;
    for (const auto& source : it->second) {
        for (const auto& edge : edges_) {
            if (edge.source_id == source && edge.target_id == node_id &&
                edge.type == edge_type.value()) {
                result.push_back(source);
                break;
            }
        }
    }
    return result;
}

ImpactAnalysisResult GraphTraceabilityDatabase::performImpactAnalysis(
    const std::string& node_id,
    int max_depth) const {

    ImpactAnalysisResult result;
    result.source_node = node_id;
    result.dependency_depth = 0;

    if (nodes_.find(node_id) == nodes_.end()) {
        result.risk_level = "UNKNOWN";
        return result;
    }

    std::set<std::string> visited;
    std::queue<std::tuple<std::string, int, std::vector<std::string>>> queue;
    queue.push({node_id, 0, {node_id}});

    while (!queue.empty()) {
        auto [current, depth, path] = queue.front();
        queue.pop();

        if (visited.count(current) || depth > max_depth) {
            continue;
        }

        visited.insert(current);
        result.dependency_depth = std::max(result.dependency_depth, depth);

        if (current != node_id) {
            result.affected_nodes.push_back(current);
            result.traversal_paths.push_back(path);

            auto node_it = nodes_.find(current);
            if (node_it != nodes_.end()) {
                const auto& node = node_it->second;
                if (node.type == GraphNodeType::TEST_CASE) {
                    result.affected_tests.push_back(current);
                } else if (node.type == GraphNodeType::CODE_ELEMENT) {
                    result.affected_code.push_back(current);
                } else if (node.type == GraphNodeType::SYSTEM_REQUIREMENT ||
                           node.type == GraphNodeType::SOFTWARE_REQUIREMENT ||
                           node.type == GraphNodeType::SAFETY_REQUIREMENT) {
                    result.affected_requirements.push_back(current);
                }
            }
        }

        auto adj_it = adjacency_list_.find(current);
        if (adj_it != adjacency_list_.end()) {
            for (const auto& successor : adj_it->second) {
                if (!visited.count(successor)) {
                    std::vector<std::string> new_path = path;
                    new_path.push_back(successor);
                    queue.push({successor, depth + 1, new_path});
                }
            }
        }
    }

    auto source_node = nodes_.find(node_id);
    if (source_node != nodes_.end()) {
        if (source_node->second.dal_level == DesignAssuranceLevel::DAL_A) {
            result.risk_level = "HIGH";
        } else if (source_node->second.dal_level == DesignAssuranceLevel::DAL_B) {
            result.risk_level = "MEDIUM";
        } else {
            result.risk_level = "LOW";
        }
    } else {
        result.risk_level = "LOW";
    }

    if (result.affected_nodes.size() > 20) {
        result.risk_level = "HIGH";
    } else if (result.affected_nodes.size() > 10 && result.risk_level == "LOW") {
        result.risk_level = "MEDIUM";
    }

    return result;
}

CoveragePathResult GraphTraceabilityDatabase::analyzeCoveragePath(
    const std::string& requirement_id) const {

    CoveragePathResult result;
    result.requirement_id = requirement_id;
    result.coverage_complete = false;
    result.coverage_percentage = 0.0;

    if (nodes_.find(requirement_id) == nodes_.end()) {
        result.missing_links.push_back("Requirement not found in graph");
        return result;
    }

    std::set<std::string> visited;
    std::queue<std::string> queue;
    queue.push(requirement_id);

    while (!queue.empty()) {
        std::string current = queue.front();
        queue.pop();

        if (visited.count(current)) {
            continue;
        }
        visited.insert(current);

        auto adj_it = adjacency_list_.find(current);
        if (adj_it == adjacency_list_.end()) {
            continue;
        }

        for (const auto& successor : adj_it->second) {
            auto node_it = nodes_.find(successor);
            if (node_it == nodes_.end()) {
                continue;
            }

            const auto& node = node_it->second;
            switch (node.type) {
                case GraphNodeType::DESIGN_ELEMENT:
                    result.design_elements.push_back(successor);
                    queue.push(successor);
                    break;
                case GraphNodeType::CODE_ELEMENT:
                    result.code_elements.push_back(successor);
                    queue.push(successor);
                    break;
                case GraphNodeType::TEST_CASE:
                    result.test_cases.push_back(successor);
                    queue.push(successor);
                    break;
                case GraphNodeType::VERIFICATION_EVIDENCE:
                    result.verification_evidence.push_back(successor);
                    break;
                default:
                    break;
            }
        }
    }

    if (result.design_elements.empty()) {
        result.missing_links.push_back("No design elements traced from requirement");
    }
    if (result.code_elements.empty()) {
        result.missing_links.push_back("No code elements traced from requirement");
    }
    if (result.test_cases.empty()) {
        result.missing_links.push_back("No test cases traced from requirement");
    }
    if (result.verification_evidence.empty()) {
        result.missing_links.push_back("No verification evidence traced from requirement");
    }

    double score = 0.0;
    if (!result.design_elements.empty()) score += 25.0;
    if (!result.code_elements.empty()) score += 25.0;
    if (!result.test_cases.empty()) score += 35.0;
    if (!result.verification_evidence.empty()) score += 15.0;

    result.coverage_percentage = score;
    result.coverage_complete = (score >= 100.0);

    return result;
}

TraceabilityGapResult GraphTraceabilityDatabase::findTraceabilityGaps() const {
    TraceabilityGapResult result;

    std::set<GraphNodeType> requirement_types = {
        GraphNodeType::SYSTEM_REQUIREMENT,
        GraphNodeType::SOFTWARE_REQUIREMENT,
        GraphNodeType::SAFETY_REQUIREMENT,
        GraphNodeType::INTERFACE_REQUIREMENT,
        GraphNodeType::PERFORMANCE_REQUIREMENT
    };

    for (const auto& [node_id, node] : nodes_) {
        if (requirement_types.count(node.type)) {
            auto adj_it = adjacency_list_.find(node_id);
            if (adj_it == adjacency_list_.end() || adj_it->second.empty()) {
                result.orphaned_requirements.push_back(node_id);
            } else {
                bool has_test = false;
                for (const auto& succ : adj_it->second) {
                    auto succ_it = nodes_.find(succ);
                    if (succ_it != nodes_.end() &&
                        succ_it->second.type == GraphNodeType::TEST_CASE) {
                        has_test = true;
                        break;
                    }
                }
                if (!has_test) {
                    result.missing_verification.push_back(node_id);
                }
            }
        } else if (node.type == GraphNodeType::CODE_ELEMENT) {
            auto rev_it = reverse_adjacency_list_.find(node_id);
            if (rev_it == reverse_adjacency_list_.end() || rev_it->second.empty()) {
                result.orphaned_code.push_back(node_id);
            } else {
                bool has_requirement = false;
                for (const auto& pred : rev_it->second) {
                    auto pred_it = nodes_.find(pred);
                    if (pred_it != nodes_.end() &&
                        requirement_types.count(pred_it->second.type)) {
                        has_requirement = true;
                        break;
                    }
                }
                if (!has_requirement) {
                    result.orphaned_code.push_back(node_id);
                }
            }
        } else if (node.type == GraphNodeType::TEST_CASE) {
            auto rev_it = reverse_adjacency_list_.find(node_id);
            bool has_requirement = false;
            if (rev_it != reverse_adjacency_list_.end()) {
                for (const auto& pred : rev_it->second) {
                    auto pred_it = nodes_.find(pred);
                    if (pred_it != nodes_.end() &&
                        requirement_types.count(pred_it->second.type)) {
                        has_requirement = true;
                        break;
                    }
                }
            }
            if (!has_requirement) {
                result.orphaned_tests.push_back(node_id);
            }
        }
    }

    for (const auto& edge : edges_) {
        if (edge.bidirectional) {
            bool has_reverse = false;
            for (const auto& other_edge : edges_) {
                if (other_edge.source_id == edge.target_id &&
                    other_edge.target_id == edge.source_id) {
                    has_reverse = true;
                    break;
                }
            }
            if (!has_reverse) {
                auto adj_it = adjacency_list_.find(edge.target_id);
                bool found_in_adj = false;
                if (adj_it != adjacency_list_.end()) {
                    found_in_adj = std::find(adj_it->second.begin(),
                                             adj_it->second.end(),
                                             edge.source_id) != adj_it->second.end();
                }
                if (!found_in_adj) {
                    result.incomplete_bidirectional.emplace_back(
                        edge.source_id, edge.target_id);
                }
            }
        }
    }

    for (const auto& orphan : result.orphaned_requirements) {
        result.broken_chains.emplace_back(orphan, "requirement", "no downstream traces");
    }
    for (const auto& orphan : result.orphaned_code) {
        result.broken_chains.emplace_back(orphan, "code", "no upstream requirement");
    }

    return result;
}

std::vector<std::vector<std::string>> GraphTraceabilityDatabase::findAllPaths(
    const std::string& source_id,
    const std::string& target_id,
    int max_depth) const {

    std::vector<std::vector<std::string>> all_paths;

    if (nodes_.find(source_id) == nodes_.end() ||
        nodes_.find(target_id) == nodes_.end()) {
        return all_paths;
    }

    std::vector<std::string> path;
    std::set<std::string> visited;

    dfsAllPaths(source_id, target_id, path, visited, all_paths, max_depth);

    return all_paths;
}

void GraphTraceabilityDatabase::dfsAllPaths(
    const std::string& current,
    const std::string& target,
    std::vector<std::string>& path,
    std::set<std::string>& visited,
    std::vector<std::vector<std::string>>& all_paths,
    int max_depth) const {

    if (path.size() > static_cast<size_t>(max_depth)) {
        return;
    }

    visited.insert(current);
    path.push_back(current);

    if (current == target) {
        all_paths.push_back(path);
    } else {
        auto adj_it = adjacency_list_.find(current);
        if (adj_it != adjacency_list_.end()) {
            for (const auto& neighbor : adj_it->second) {
                if (!visited.count(neighbor)) {
                    dfsAllPaths(neighbor, target, path, visited, all_paths, max_depth);
                }
            }
        }
    }

    path.pop_back();
    visited.erase(current);
}

std::optional<std::vector<std::string>> GraphTraceabilityDatabase::findShortestPath(
    const std::string& source_id,
    const std::string& target_id) const {

    if (nodes_.find(source_id) == nodes_.end() ||
        nodes_.find(target_id) == nodes_.end()) {
        return std::nullopt;
    }

    std::unordered_map<std::string, std::string> parent;
    std::set<std::string> visited;
    std::queue<std::string> queue;

    queue.push(source_id);
    visited.insert(source_id);
    parent[source_id] = "";

    while (!queue.empty()) {
        std::string current = queue.front();
        queue.pop();

        if (current == target_id) {
            std::vector<std::string> path;
            std::string node = target_id;
            while (!node.empty()) {
                path.push_back(node);
                node = parent[node];
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        auto adj_it = adjacency_list_.find(current);
        if (adj_it != adjacency_list_.end()) {
            for (const auto& neighbor : adj_it->second) {
                if (!visited.count(neighbor)) {
                    visited.insert(neighbor);
                    parent[neighbor] = current;
                    queue.push(neighbor);
                }
            }
        }
    }

    return std::nullopt;
}

std::set<std::string> GraphTraceabilityDatabase::getTransitiveClosure(
    const std::string& node_id,
    bool forward) const {

    std::set<std::string> closure;

    if (nodes_.find(node_id) == nodes_.end()) {
        return closure;
    }

    std::queue<std::string> queue;
    queue.push(node_id);

    while (!queue.empty()) {
        std::string current = queue.front();
        queue.pop();

        const auto& adj_list = forward ? adjacency_list_ : reverse_adjacency_list_;
        auto adj_it = adj_list.find(current);

        if (adj_it != adj_list.end()) {
            for (const auto& neighbor : adj_it->second) {
                if (!closure.count(neighbor) && neighbor != node_id) {
                    closure.insert(neighbor);
                    queue.push(neighbor);
                }
            }
        }
    }

    return closure;
}

std::vector<std::set<std::string>> GraphTraceabilityDatabase::findStronglyConnectedComponents() const {
    std::vector<std::set<std::string>> components;
    std::unordered_map<std::string, int> index;
    std::unordered_map<std::string, int> low_link;
    std::unordered_map<std::string, bool> on_stack;
    std::stack<std::string> stack;
    int current_index = 0;

    for (const auto& [node_id, _] : nodes_) {
        if (index.find(node_id) == index.end()) {
            tarjanSCC(node_id, index, low_link, on_stack, stack, components, current_index);
        }
    }

    return components;
}

void GraphTraceabilityDatabase::tarjanSCC(
    const std::string& node,
    std::unordered_map<std::string, int>& index,
    std::unordered_map<std::string, int>& low_link,
    std::unordered_map<std::string, bool>& on_stack,
    std::stack<std::string>& stack,
    std::vector<std::set<std::string>>& components,
    int& current_index) const {

    index[node] = current_index;
    low_link[node] = current_index;
    current_index++;
    stack.push(node);
    on_stack[node] = true;

    auto adj_it = adjacency_list_.find(node);
    if (adj_it != adjacency_list_.end()) {
        for (const auto& successor : adj_it->second) {
            if (index.find(successor) == index.end()) {
                tarjanSCC(successor, index, low_link, on_stack, stack, components, current_index);
                low_link[node] = std::min(low_link[node], low_link[successor]);
            } else if (on_stack[successor]) {
                low_link[node] = std::min(low_link[node], index[successor]);
            }
        }
    }

    if (low_link[node] == index[node]) {
        std::set<std::string> component;
        std::string w;
        do {
            w = stack.top();
            stack.pop();
            on_stack[w] = false;
            component.insert(w);
        } while (w != node);

        if (component.size() > 1 || hasEdge(node, node)) {
            components.push_back(component);
        }
    }
}

std::vector<std::vector<std::string>> GraphTraceabilityDatabase::findCycles() const {
    std::vector<std::vector<std::string>> cycles;
    auto sccs = findStronglyConnectedComponents();

    for (const auto& scc : sccs) {
        if (scc.size() > 1) {
            std::vector<std::string> cycle(scc.begin(), scc.end());
            cycles.push_back(cycle);
        }
    }

    for (const auto& [node_id, _] : nodes_) {
        if (hasEdge(node_id, node_id)) {
            cycles.push_back({node_id});
        }
    }

    return cycles;
}

bool GraphTraceabilityDatabase::hasEdge(const std::string& source_id,
                                         const std::string& target_id) const {
    auto adj_it = adjacency_list_.find(source_id);
    if (adj_it == adjacency_list_.end()) {
        return false;
    }
    return std::find(adj_it->second.begin(), adj_it->second.end(), target_id) != adj_it->second.end();
}

GraphStatistics GraphTraceabilityDatabase::calculateStatistics() const {
    GraphStatistics stats;
    stats.total_nodes = nodes_.size();
    stats.total_edges = edges_.size();

    for (const auto& [type, node_ids] : node_index_by_type_) {
        stats.nodes_by_type[type] = node_ids.size();
    }

    for (const auto& [component, node_ids] : node_index_by_component_) {
        stats.nodes_by_component[component] = node_ids.size();
    }

    for (const auto& [dal, node_ids] : node_index_by_dal_) {
        stats.nodes_by_dal[dal] = node_ids.size();
    }

    std::map<GraphEdgeType, size_t> edge_counts;
    for (const auto& edge : edges_) {
        edge_counts[edge.type]++;
    }
    stats.edges_by_type = edge_counts;

    if (nodes_.size() > 1) {
        double max_edges = static_cast<double>(nodes_.size()) * (nodes_.size() - 1);
        stats.graph_density = static_cast<double>(edges_.size()) / max_edges;
    } else {
        stats.graph_density = 0.0;
    }

    double total_degree = 0.0;
    for (const auto& [node_id, neighbors] : adjacency_list_) {
        total_degree += neighbors.size();
        auto rev_it = reverse_adjacency_list_.find(node_id);
        if (rev_it != reverse_adjacency_list_.end()) {
            total_degree += rev_it->second.size();
        }
    }
    stats.average_degree = nodes_.empty() ? 0.0 : total_degree / nodes_.size();

    std::set<std::string> all_visited;
    size_t component_count = 0;
    for (const auto& [node_id, _] : nodes_) {
        if (!all_visited.count(node_id)) {
            component_count++;
            std::queue<std::string> queue;
            queue.push(node_id);
            while (!queue.empty()) {
                std::string current = queue.front();
                queue.pop();
                if (all_visited.count(current)) continue;
                all_visited.insert(current);

                auto adj_it = adjacency_list_.find(current);
                if (adj_it != adjacency_list_.end()) {
                    for (const auto& n : adj_it->second) {
                        if (!all_visited.count(n)) queue.push(n);
                    }
                }
                auto rev_it = reverse_adjacency_list_.find(current);
                if (rev_it != reverse_adjacency_list_.end()) {
                    for (const auto& n : rev_it->second) {
                        if (!all_visited.count(n)) queue.push(n);
                    }
                }
            }
        }
    }
    stats.connected_components = component_count;

    auto sccs = findStronglyConnectedComponents();
    stats.strongly_connected_components = sccs.size();

    auto cycles = findCycles();
    stats.cycles_detected = cycles.size();

    return stats;
}

size_t GraphTraceabilityDatabase::scanCodebase(const std::string& root_path) {
    size_t traces_found = 0;
    std::regex trace_pattern(R"(AP_REQUIREMENT_TRACE[:\s]*([A-Z]+-[A-Z0-9-]+))");
    std::regex test_pattern(R"(TEST(?:_CASE|_F)?\s*\(\s*["']?([^"')\s,]+))");
    std::regex class_pattern(R"(class\s+(\w+))");
    std::regex func_pattern(R"((?:void|int|bool|float|double|auto|\w+)\s+(\w+)\s*\([^)]*\)\s*(?:const)?\s*(?:override)?\s*\{?)");

    std::vector<std::string> extensions = {".cpp", ".h", ".hpp", ".cc", ".cxx"};

    for (const auto& entry : std::filesystem::recursive_directory_iterator(root_path)) {
        if (!entry.is_regular_file()) {
            continue;
        }

        std::string path_str = entry.path().string();
        if (path_str.find("/build/") != std::string::npos ||
            path_str.find("/third_party/") != std::string::npos ||
            path_str.find("/.git/") != std::string::npos) {
            continue;
        }

        std::string ext = entry.path().extension().string();
        if (std::find(extensions.begin(), extensions.end(), ext) == extensions.end()) {
            continue;
        }

        std::ifstream file(entry.path());
        if (!file.is_open()) {
            continue;
        }

        std::string content((std::istreambuf_iterator<char>(file)),
                            std::istreambuf_iterator<char>());
        file.close();

        std::istringstream stream(content);
        std::string line;
        int line_num = 0;
        std::string current_class;
        std::string current_function;

        while (std::getline(stream, line)) {
            line_num++;

            std::smatch class_match;
            if (std::regex_search(line, class_match, class_pattern)) {
                current_class = class_match[1].str();
            }

            std::smatch func_match;
            if (std::regex_search(line, func_match, func_pattern)) {
                std::string func_name = func_match[1].str();
                if (func_name != "if" && func_name != "while" &&
                    func_name != "for" && func_name != "switch" && func_name != "catch") {
                    current_function = func_name;
                }
            }

            std::smatch trace_match;
            if (std::regex_search(line, trace_match, trace_pattern)) {
                std::string req_id = trace_match[1].str();

                auto [req_type, component] = classifyRequirement(req_id);
                DesignAssuranceLevel dal = getDALForComponent(component);

                if (!hasNode(req_id)) {
                    GraphNode req_node;
                    req_node.id = req_id;
                    req_node.type = getNodeTypeForRequirement(req_type);
                    req_node.name = req_id;
                    req_node.description = req_type + " for " + component;
                    req_node.dal_level = dal;
                    req_node.component = component;
                    addNode(req_node);
                }

                std::string code_id = "CODE:" + entry.path().filename().string() + ":" +
                                      (current_class.empty() ? "global" : current_class) + ":" +
                                      (current_function.empty() ? "unknown" : current_function);

                if (!hasNode(code_id)) {
                    GraphNode code_node;
                    code_node.id = code_id;
                    code_node.type = GraphNodeType::CODE_ELEMENT;
                    code_node.name = (current_class.empty() ? "" : current_class + ".") + current_function;
                    code_node.source_file = std::filesystem::relative(entry.path(), root_path).string();
                    code_node.line_number = line_num;
                    code_node.component = component;
                    addNode(code_node);
                }

                GraphEdge edge;
                edge.source_id = req_id;
                edge.target_id = code_id;
                edge.type = GraphEdgeType::IMPLEMENTS;
                edge.bidirectional = true;
                edge.rationale = "Implementation trace found in " +
                                 entry.path().filename().string() + ":" + std::to_string(line_num);
                addEdge(edge);

                traces_found++;
            }

            std::smatch test_match;
            if (std::regex_search(line, test_match, test_pattern)) {
                std::string test_name = test_match[1].str();
                std::string test_id = "TEST:" + entry.path().filename().string() + ":" + test_name;

                if (!hasNode(test_id)) {
                    GraphNode test_node;
                    test_node.id = test_id;
                    test_node.type = GraphNodeType::TEST_CASE;
                    test_node.name = test_name;
                    test_node.source_file = std::filesystem::relative(entry.path(), root_path).string();
                    test_node.line_number = line_num;
                    addNode(test_node);
                }
            }
        }
    }

    return traces_found;
}

std::pair<std::string, std::string> GraphTraceabilityDatabase::classifyRequirement(
    const std::string& req_id) const {
    for (const auto& [prefix, info] : REQUIREMENT_PATTERNS) {
        if (req_id.rfind(prefix, 0) == 0) {
            return info;
        }
    }
    return {"Unknown Requirement", "UNKNOWN"};
}

GraphNodeType GraphTraceabilityDatabase::getNodeTypeForRequirement(
    const std::string& req_type) const {
    static const std::map<std::string, GraphNodeType> mapping = {
        {"Functional Requirement", GraphNodeType::SOFTWARE_REQUIREMENT},
        {"Performance Requirement", GraphNodeType::PERFORMANCE_REQUIREMENT},
        {"Interface Requirement", GraphNodeType::INTERFACE_REQUIREMENT},
        {"Safety Requirement", GraphNodeType::SAFETY_REQUIREMENT},
        {"Design Requirement", GraphNodeType::DESIGN_ELEMENT},
        {"Verification Requirement", GraphNodeType::VERIFICATION_EVIDENCE},
        {"Certification Requirement", GraphNodeType::SYSTEM_REQUIREMENT}
    };

    auto it = mapping.find(req_type);
    return it != mapping.end() ? it->second : GraphNodeType::SOFTWARE_REQUIREMENT;
}

DesignAssuranceLevel GraphTraceabilityDatabase::getDALForComponent(
    const std::string& component) const {
    auto it = COMPONENT_DAL_MAPPING.find(component);
    return it != COMPONENT_DAL_MAPPING.end() ? it->second : DesignAssuranceLevel::DAL_C;
}

bool GraphTraceabilityDatabase::exportToJson(const std::string& output_path) const {
    Json::Value root;

    root["metadata"]["project_name"] = project_name_;
    root["metadata"]["certification_basis"] = certification_basis_;
    root["metadata"]["created"] = getCurrentTimestamp();
    root["metadata"]["tool"] = "GraphTraceabilityDatabase";
    root["metadata"]["version"] = "1.0.0";

    auto stats = calculateStatistics();
    root["statistics"]["total_nodes"] = static_cast<Json::UInt64>(stats.total_nodes);
    root["statistics"]["total_edges"] = static_cast<Json::UInt64>(stats.total_edges);
    root["statistics"]["graph_density"] = stats.graph_density;
    root["statistics"]["average_degree"] = stats.average_degree;

    Json::Value nodes_json(Json::objectValue);
    for (const auto& [node_id, node] : nodes_) {
        Json::Value node_json;
        node_json["id"] = node.id;
        node_json["type"] = formatNodeType(node.type);
        node_json["name"] = node.name;
        node_json["description"] = node.description;
        node_json["dal_level"] = formatDAL(node.dal_level);
        node_json["source_file"] = node.source_file;
        node_json["line_number"] = node.line_number;
        node_json["component"] = node.component;
        node_json["version"] = node.version;
        nodes_json[node_id] = node_json;
    }
    root["nodes"] = nodes_json;

    Json::Value edges_json(Json::arrayValue);
    for (const auto& edge : edges_) {
        Json::Value edge_json;
        edge_json["source_id"] = edge.source_id;
        edge_json["target_id"] = edge.target_id;
        edge_json["type"] = formatEdgeType(edge.type);
        edge_json["bidirectional"] = edge.bidirectional;
        edge_json["rationale"] = edge.rationale;
        edges_json.append(edge_json);
    }
    root["edges"] = edges_json;

    std::ofstream file(output_path);
    if (!file.is_open()) {
        return false;
    }

    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &file);

    return true;
}

bool GraphTraceabilityDatabase::exportToGraphML(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return false;
    }

    file << R"(<?xml version="1.0" encoding="UTF-8"?>)" << "\n";
    file << R"(<graphml xmlns="http://graphml.graphdrawing.org/xmlns">)" << "\n";
    file << R"(  <key id="type" for="node" attr.name="type" attr.type="string"/>)" << "\n";
    file << R"(  <key id="name" for="node" attr.name="name" attr.type="string"/>)" << "\n";
    file << R"(  <key id="dal" for="node" attr.name="dal" attr.type="string"/>)" << "\n";
    file << R"(  <key id="edge_type" for="edge" attr.name="edge_type" attr.type="string"/>)" << "\n";
    file << R"(  <graph id="G" edgedefault="directed">)" << "\n";

    for (const auto& [node_id, node] : nodes_) {
        file << "    <node id=\"" << node_id << "\">\n";
        file << "      <data key=\"type\">" << formatNodeType(node.type) << "</data>\n";
        file << "      <data key=\"name\">" << node.name << "</data>\n";
        file << "      <data key=\"dal\">" << formatDAL(node.dal_level) << "</data>\n";
        file << "    </node>\n";
    }

    int edge_id = 0;
    for (const auto& edge : edges_) {
        file << "    <edge id=\"e" << edge_id++ << "\" source=\"" << edge.source_id
             << "\" target=\"" << edge.target_id << "\">\n";
        file << "      <data key=\"edge_type\">" << formatEdgeType(edge.type) << "</data>\n";
        file << "    </edge>\n";
    }

    file << "  </graph>\n";
    file << "</graphml>\n";

    return true;
}

bool GraphTraceabilityDatabase::exportToDot(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return false;
    }

    file << "digraph TraceabilityGraph {\n";
    file << "  rankdir=TB;\n";
    file << "  node [shape=box];\n\n";

    for (const auto& [node_id, node] : nodes_) {
        std::string color = getNodeColor(node.type);
        std::string escaped_id = node_id;
        std::replace(escaped_id.begin(), escaped_id.end(), ':', '_');

        file << "  \"" << escaped_id << "\" [label=\"" << node.name
             << "\\n(" << formatNodeType(node.type) << ")\""
             << " fillcolor=\"" << color << "\" style=filled];\n";
    }

    file << "\n";

    for (const auto& edge : edges_) {
        std::string src = edge.source_id;
        std::string tgt = edge.target_id;
        std::replace(src.begin(), src.end(), ':', '_');
        std::replace(tgt.begin(), tgt.end(), ':', '_');

        file << "  \"" << src << "\" -> \"" << tgt << "\" [label=\""
             << formatEdgeType(edge.type) << "\"];\n";
    }

    file << "}\n";

    return true;
}

bool GraphTraceabilityDatabase::generateCertificationReport(const std::string& output_path) const {
    std::ofstream file(output_path);
    if (!file.is_open()) {
        return false;
    }

    auto stats = calculateStatistics();
    auto gaps = findTraceabilityGaps();

    auto dal_a_nodes = getNodesByDAL(DesignAssuranceLevel::DAL_A);
    int dal_a_complete = 0;
    int dal_a_total = 0;

    for (const auto& node : dal_a_nodes) {
        if (node.type == GraphNodeType::SOFTWARE_REQUIREMENT ||
            node.type == GraphNodeType::SYSTEM_REQUIREMENT ||
            node.type == GraphNodeType::SAFETY_REQUIREMENT) {
            dal_a_total++;
            auto coverage = analyzeCoveragePath(node.id);
            if (coverage.coverage_complete) {
                dal_a_complete++;
            }
        }
    }

    file << "DO-178C Requirements Traceability Certification Report\n";
    file << std::string(60, '=') << "\n\n";

    file << "Generated: " << getCurrentTimestamp() << "\n";
    file << "Project: " << project_name_ << "\n";
    file << "Certification Basis: " << certification_basis_ << "\n";
    file << "Tool: GraphTraceabilityDatabase v1.0.0\n\n";

    file << "Executive Summary\n";
    file << std::string(40, '-') << "\n";
    file << "Total Requirements:        " << (stats.nodes_by_type.count(GraphNodeType::SOFTWARE_REQUIREMENT) ?
        stats.nodes_by_type.at(GraphNodeType::SOFTWARE_REQUIREMENT) : 0) << "\n";
    file << "Total Code Elements:       " << (stats.nodes_by_type.count(GraphNodeType::CODE_ELEMENT) ?
        stats.nodes_by_type.at(GraphNodeType::CODE_ELEMENT) : 0) << "\n";
    file << "Total Test Cases:          " << (stats.nodes_by_type.count(GraphNodeType::TEST_CASE) ?
        stats.nodes_by_type.at(GraphNodeType::TEST_CASE) : 0) << "\n";
    file << "Total Traceability Links:  " << stats.total_edges << "\n\n";

    double dal_a_pct = dal_a_total > 0 ? (100.0 * dal_a_complete / dal_a_total) : 0.0;
    file << "DAL A Requirements Coverage: " << dal_a_complete << "/" << dal_a_total
         << " (" << std::fixed << std::setprecision(1) << dal_a_pct << "%)\n\n";

    file << "Graph Statistics\n";
    file << std::string(40, '-') << "\n";
    file << "Graph Density:             " << std::fixed << std::setprecision(4)
         << stats.graph_density << "\n";
    file << "Average Node Degree:       " << std::setprecision(2)
         << stats.average_degree << "\n";
    file << "Connected Components:      " << stats.connected_components << "\n";
    file << "Cycles Detected:           " << stats.cycles_detected << "\n\n";

    file << "Traceability Gap Analysis\n";
    file << std::string(40, '-') << "\n";
    file << "Orphaned Requirements:     " << gaps.orphaned_requirements.size() << "\n";
    file << "Orphaned Code Elements:    " << gaps.orphaned_code.size() << "\n";
    file << "Orphaned Test Cases:       " << gaps.orphaned_tests.size() << "\n";
    file << "Missing Verification:      " << gaps.missing_verification.size() << "\n";
    file << "Broken Chains:             " << gaps.broken_chains.size() << "\n";
    file << "Incomplete Bidirectional:  " << gaps.incomplete_bidirectional.size() << "\n\n";

    bool is_compliant = gaps.orphaned_requirements.empty() &&
                        gaps.missing_verification.empty() &&
                        (dal_a_complete == dal_a_total);

    file << "Compliance Assessment\n";
    file << std::string(40, '-') << "\n";
    file << "CR-SW-05 (Software to System Traceability):    "
         << (gaps.orphaned_requirements.empty() ? "PASS" : "FAIL") << "\n";
    file << "CR-SW-06 (Design to Requirements Traceability): "
         << (gaps.broken_chains.empty() ? "PASS" : "FAIL") << "\n";
    file << "CR-SW-07 (Code to Design Traceability):         "
         << (gaps.orphaned_code.empty() ? "PASS" : "FAIL") << "\n";
    file << "CR-SW-08 (Test to Requirements Traceability):   "
         << (gaps.missing_verification.empty() ? "PASS" : "FAIL") << "\n";
    file << "VR-FCC-05 (End-to-End Traceability):            "
         << (is_compliant ? "PASS" : "FAIL") << "\n\n";

    file << "Overall Status: " << (is_compliant ? "COMPLIANT" : "NON-COMPLIANT") << "\n";

    return true;
}

void GraphTraceabilityDatabase::clear() {
    nodes_.clear();
    edges_.clear();
    adjacency_list_.clear();
    reverse_adjacency_list_.clear();
    node_index_by_type_.clear();
    node_index_by_component_.clear();
    node_index_by_dal_.clear();
    modified_ = std::chrono::system_clock::now();
}

std::string GraphTraceabilityDatabase::formatNodeType(GraphNodeType type) const {
    static const std::map<GraphNodeType, std::string> names = {
        {GraphNodeType::SYSTEM_REQUIREMENT, "SYSTEM_REQUIREMENT"},
        {GraphNodeType::SOFTWARE_REQUIREMENT, "SOFTWARE_REQUIREMENT"},
        {GraphNodeType::DESIGN_ELEMENT, "DESIGN_ELEMENT"},
        {GraphNodeType::CODE_ELEMENT, "CODE_ELEMENT"},
        {GraphNodeType::TEST_CASE, "TEST_CASE"},
        {GraphNodeType::VERIFICATION_EVIDENCE, "VERIFICATION_EVIDENCE"},
        {GraphNodeType::SAFETY_REQUIREMENT, "SAFETY_REQUIREMENT"},
        {GraphNodeType::INTERFACE_REQUIREMENT, "INTERFACE_REQUIREMENT"},
        {GraphNodeType::PERFORMANCE_REQUIREMENT, "PERFORMANCE_REQUIREMENT"},
        {GraphNodeType::DERIVED_REQUIREMENT, "DERIVED_REQUIREMENT"}
    };
    auto it = names.find(type);
    return it != names.end() ? it->second : "UNKNOWN";
}

std::string GraphTraceabilityDatabase::formatEdgeType(GraphEdgeType type) const {
    static const std::map<GraphEdgeType, std::string> names = {
        {GraphEdgeType::IMPLEMENTS, "IMPLEMENTS"},
        {GraphEdgeType::VERIFIES, "VERIFIES"},
        {GraphEdgeType::DERIVES_FROM, "DERIVES_FROM"},
        {GraphEdgeType::ALLOCATES_TO, "ALLOCATES_TO"},
        {GraphEdgeType::TRACES_TO, "TRACES_TO"},
        {GraphEdgeType::PARENT_OF, "PARENT_OF"},
        {GraphEdgeType::CHILD_OF, "CHILD_OF"},
        {GraphEdgeType::SATISFIES, "SATISFIES"},
        {GraphEdgeType::TESTS, "TESTS"},
        {GraphEdgeType::DOCUMENTS, "DOCUMENTS"},
        {GraphEdgeType::DEPENDS_ON, "DEPENDS_ON"},
        {GraphEdgeType::CONFLICTS_WITH, "CONFLICTS_WITH"},
        {GraphEdgeType::REFINES, "REFINES"}
    };
    auto it = names.find(type);
    return it != names.end() ? it->second : "UNKNOWN";
}

std::string GraphTraceabilityDatabase::formatDAL(DesignAssuranceLevel dal) const {
    static const std::map<DesignAssuranceLevel, std::string> names = {
        {DesignAssuranceLevel::DAL_A, "A"},
        {DesignAssuranceLevel::DAL_B, "B"},
        {DesignAssuranceLevel::DAL_C, "C"},
        {DesignAssuranceLevel::DAL_D, "D"},
        {DesignAssuranceLevel::DAL_E, "E"}
    };
    auto it = names.find(dal);
    return it != names.end() ? it->second : "?";
}

std::string GraphTraceabilityDatabase::getNodeColor(GraphNodeType type) const {
    static const std::map<GraphNodeType, std::string> colors = {
        {GraphNodeType::SYSTEM_REQUIREMENT, "#e74c3c"},
        {GraphNodeType::SOFTWARE_REQUIREMENT, "#3498db"},
        {GraphNodeType::SAFETY_REQUIREMENT, "#9b59b6"},
        {GraphNodeType::INTERFACE_REQUIREMENT, "#e67e22"},
        {GraphNodeType::PERFORMANCE_REQUIREMENT, "#16a085"},
        {GraphNodeType::DERIVED_REQUIREMENT, "#8e44ad"},
        {GraphNodeType::DESIGN_ELEMENT, "#2ecc71"},
        {GraphNodeType::CODE_ELEMENT, "#f39c12"},
        {GraphNodeType::TEST_CASE, "#1abc9c"},
        {GraphNodeType::VERIFICATION_EVIDENCE, "#95a5a6"}
    };
    auto it = colors.find(type);
    return it != colors.end() ? it->second : "#34495e";
}

GraphEdgeType GraphTraceabilityDatabase::getReverseEdgeType(GraphEdgeType type) const {
    static const std::map<GraphEdgeType, GraphEdgeType> reverse = {
        {GraphEdgeType::IMPLEMENTS, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::VERIFIES, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::DERIVES_FROM, GraphEdgeType::PARENT_OF},
        {GraphEdgeType::PARENT_OF, GraphEdgeType::CHILD_OF},
        {GraphEdgeType::CHILD_OF, GraphEdgeType::PARENT_OF},
        {GraphEdgeType::ALLOCATES_TO, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::SATISFIES, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::TESTS, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::DOCUMENTS, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::DEPENDS_ON, GraphEdgeType::TRACES_TO},
        {GraphEdgeType::REFINES, GraphEdgeType::TRACES_TO}
    };
    auto it = reverse.find(type);
    return it != reverse.end() ? it->second : GraphEdgeType::TRACES_TO;
}

// GraphQuery implementation

GraphQuery::GraphQuery(const GraphTraceabilityDatabase& db)
    : db_(db),
      traverse_successors_(false),
      traverse_predecessors_(false),
      max_depth_(1) {
}

GraphQuery& GraphQuery::from(const std::string& node_id) {
    start_nodes_.push_back(node_id);
    return *this;
}

GraphQuery& GraphQuery::whereType(GraphNodeType type) {
    type_filter_ = type;
    return *this;
}

GraphQuery& GraphQuery::whereComponent(const std::string& component) {
    component_filter_ = component;
    return *this;
}

GraphQuery& GraphQuery::whereDAL(DesignAssuranceLevel dal) {
    dal_filter_ = dal;
    return *this;
}

GraphQuery& GraphQuery::follow(GraphEdgeType type) {
    edge_filter_ = type;
    return *this;
}

GraphQuery& GraphQuery::successors() {
    traverse_successors_ = true;
    return *this;
}

GraphQuery& GraphQuery::predecessors() {
    traverse_predecessors_ = true;
    return *this;
}

GraphQuery& GraphQuery::depth(int depth) {
    max_depth_ = depth;
    return *this;
}

std::vector<std::string> GraphQuery::execute() const {
    std::set<std::string> result_set;

    if (start_nodes_.empty()) {
        if (type_filter_.has_value()) {
            auto nodes = db_.getNodesByType(type_filter_.value());
            for (const auto& node : nodes) {
                result_set.insert(node.id);
            }
        } else if (component_filter_.has_value()) {
            auto nodes = db_.getNodesByComponent(component_filter_.value());
            for (const auto& node : nodes) {
                result_set.insert(node.id);
            }
        } else if (dal_filter_.has_value()) {
            auto nodes = db_.getNodesByDAL(dal_filter_.value());
            for (const auto& node : nodes) {
                result_set.insert(node.id);
            }
        }
    } else {
        for (const auto& start_node : start_nodes_) {
            if (traverse_successors_) {
                auto successors = db_.getSuccessors(start_node, edge_filter_);
                result_set.insert(successors.begin(), successors.end());

                if (max_depth_ > 1) {
                    std::set<std::string> current_level(successors.begin(), successors.end());
                    for (int d = 1; d < max_depth_; ++d) {
                        std::set<std::string> next_level;
                        for (const auto& node : current_level) {
                            auto next_successors = db_.getSuccessors(node, edge_filter_);
                            next_level.insert(next_successors.begin(), next_successors.end());
                        }
                        result_set.insert(next_level.begin(), next_level.end());
                        current_level = next_level;
                    }
                }
            }

            if (traverse_predecessors_) {
                auto predecessors = db_.getPredecessors(start_node, edge_filter_);
                result_set.insert(predecessors.begin(), predecessors.end());

                if (max_depth_ > 1) {
                    std::set<std::string> current_level(predecessors.begin(), predecessors.end());
                    for (int d = 1; d < max_depth_; ++d) {
                        std::set<std::string> next_level;
                        for (const auto& node : current_level) {
                            auto next_predecessors = db_.getPredecessors(node, edge_filter_);
                            next_level.insert(next_predecessors.begin(), next_predecessors.end());
                        }
                        result_set.insert(next_level.begin(), next_level.end());
                        current_level = next_level;
                    }
                }
            }
        }
    }

    std::vector<std::string> filtered_result;
    for (const auto& node_id : result_set) {
        auto node = db_.getNode(node_id);
        if (!node.has_value()) continue;

        if (type_filter_.has_value() && node->type != type_filter_.value()) continue;
        if (component_filter_.has_value() && node->component != component_filter_.value()) continue;
        if (dal_filter_.has_value() && node->dal_level != dal_filter_.value()) continue;

        filtered_result.push_back(node_id);
    }

    return filtered_result;
}

std::vector<GraphNode> GraphQuery::executeNodes() const {
    auto node_ids = execute();
    std::vector<GraphNode> result;
    result.reserve(node_ids.size());

    for (const auto& node_id : node_ids) {
        auto node = db_.getNode(node_id);
        if (node.has_value()) {
            result.push_back(node.value());
        }
    }

    return result;
}

size_t GraphQuery::count() const {
    return execute().size();
}

}  // namespace certification
}  // namespace ap
