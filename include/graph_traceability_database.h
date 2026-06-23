#ifndef GRAPH_TRACEABILITY_DATABASE_H
#define GRAPH_TRACEABILITY_DATABASE_H

#include <string>
#include <vector>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <optional>
#include <chrono>
#include <functional>
#include <queue>
#include <stack>
#include <json/json.h>
#include "ap_types.h"
#include "certification.h"

namespace ap {
namespace certification {

/**
 * @brief Types of nodes in the traceability graph
 *
 * Supports all entity types required for DO-178C traceability:
 * System requirements, software requirements, design elements,
 * code elements, test cases, and verification evidence.
 */
enum class GraphNodeType {
    SYSTEM_REQUIREMENT,
    SOFTWARE_REQUIREMENT,
    DESIGN_ELEMENT,
    CODE_ELEMENT,
    TEST_CASE,
    VERIFICATION_EVIDENCE,
    SAFETY_REQUIREMENT,
    INTERFACE_REQUIREMENT,
    PERFORMANCE_REQUIREMENT,
    DERIVED_REQUIREMENT
};

/**
 * @brief Types of edges (relationships) in the traceability graph
 *
 * Defines all relationship types for requirement traceability including
 * implementation, verification, derivation, and allocation relationships.
 */
enum class GraphEdgeType {
    IMPLEMENTS,
    VERIFIES,
    DERIVES_FROM,
    ALLOCATES_TO,
    TRACES_TO,
    PARENT_OF,
    CHILD_OF,
    SATISFIES,
    TESTS,
    DOCUMENTS,
    DEPENDS_ON,
    CONFLICTS_WITH,
    REFINES
};

/**
 * @brief Node in the traceability graph
 *
 * Represents a traceable entity such as a requirement, design element,
 * code component, or test case with full metadata support.
 */
struct GraphNode {
    std::string id;
    GraphNodeType type;
    std::string name;
    std::string description;
    DesignAssuranceLevel dal_level;
    std::string source_file;
    int line_number;
    std::string component;
    std::string version;
    std::chrono::system_clock::time_point created;
    std::chrono::system_clock::time_point modified;
    std::map<std::string, std::string> metadata;

    GraphNode() : type(GraphNodeType::SOFTWARE_REQUIREMENT),
                  dal_level(DesignAssuranceLevel::DAL_C),
                  line_number(0),
                  created(std::chrono::system_clock::now()),
                  modified(std::chrono::system_clock::now()) {}

    GraphNode(const std::string& node_id, GraphNodeType node_type,
              const std::string& node_name)
        : id(node_id), type(node_type), name(node_name),
          dal_level(DesignAssuranceLevel::DAL_C),
          line_number(0),
          created(std::chrono::system_clock::now()),
          modified(std::chrono::system_clock::now()) {}
};

/**
 * @brief Edge in the traceability graph
 *
 * Represents a relationship between two traceable entities
 * with optional bidirectional support and rationale.
 */
struct GraphEdge {
    std::string source_id;
    std::string target_id;
    GraphEdgeType type;
    bool bidirectional;
    std::string rationale;
    std::string verification_method;
    std::chrono::system_clock::time_point created;
    std::map<std::string, std::string> metadata;

    GraphEdge() : type(GraphEdgeType::TRACES_TO),
                  bidirectional(false),
                  created(std::chrono::system_clock::now()) {}

    GraphEdge(const std::string& src, const std::string& tgt, GraphEdgeType edge_type)
        : source_id(src), target_id(tgt), type(edge_type),
          bidirectional(false),
          created(std::chrono::system_clock::now()) {}
};

/**
 * @brief Result of impact analysis query
 */
struct ImpactAnalysisResult {
    std::string source_node;
    std::vector<std::string> affected_nodes;
    std::vector<std::string> affected_tests;
    std::vector<std::string> affected_code;
    std::vector<std::string> affected_requirements;
    int dependency_depth;
    std::vector<std::vector<std::string>> traversal_paths;
    std::string risk_level;
};

/**
 * @brief Result of coverage path analysis
 */
struct CoveragePathResult {
    std::string requirement_id;
    bool coverage_complete;
    std::vector<std::string> design_elements;
    std::vector<std::string> code_elements;
    std::vector<std::string> test_cases;
    std::vector<std::string> verification_evidence;
    std::vector<std::string> missing_links;
    double coverage_percentage;
};

/**
 * @brief Result of traceability gap analysis
 */
struct TraceabilityGapResult {
    std::vector<std::string> orphaned_requirements;
    std::vector<std::string> orphaned_code;
    std::vector<std::string> orphaned_tests;
    std::vector<std::string> missing_verification;
    std::vector<std::tuple<std::string, std::string, std::string>> broken_chains;
    std::vector<std::pair<std::string, std::string>> incomplete_bidirectional;
};

/**
 * @brief Graph statistics for reporting
 */
struct GraphStatistics {
    size_t total_nodes;
    size_t total_edges;
    std::map<GraphNodeType, size_t> nodes_by_type;
    std::map<std::string, size_t> nodes_by_component;
    std::map<DesignAssuranceLevel, size_t> nodes_by_dal;
    std::map<GraphEdgeType, size_t> edges_by_type;
    double graph_density;
    double average_degree;
    size_t connected_components;
    size_t strongly_connected_components;
    size_t cycles_detected;
};

/**
 * @brief Graph-based Requirements Traceability Database
 *
 * Provides a graph database implementation for storing and querying
 * requirement-to-design-to-test relationships. Supports complex
 * traceability queries, impact analysis, and visualization of
 * requirement coverage networks for DO-178C compliance.
 *
 * Addresses the following certification requirements:
 * - CR-DEL-01: Requirements Traceability Matrix production
 * - CR-SW-05: Software requirements traceable to system requirements
 * - CR-SW-06: Software design traceable to software requirements
 * - CR-SW-07: Source code traceable to software design and requirements
 * - CR-SW-08: Test cases traceable to software requirements
 * - VR-FCC-05: Requirements traceability from system requirements through test cases
 */
class GraphTraceabilityDatabase {
public:
    GraphTraceabilityDatabase();
    ~GraphTraceabilityDatabase();

    /**
     * @brief Initialize the database with project configuration
     * @param project_name Name of the project
     * @param certification_basis Certification standard (e.g., "DO-178C DAL A")
     * @return Status code
     */
    StatusCode initialize(const std::string& project_name,
                         const std::string& certification_basis = "DO-178C");

    /**
     * @brief Add a node to the graph
     * @param node Node to add
     * @return true if added successfully, false if node already exists
     */
    bool addNode(const GraphNode& node);

    /**
     * @brief Add an edge to the graph
     * @param edge Edge to add
     * @return true if added successfully, false if source or target not found
     */
    bool addEdge(const GraphEdge& edge);

    /**
     * @brief Remove a node and all its edges
     * @param node_id ID of node to remove
     * @return true if removed successfully
     */
    bool removeNode(const std::string& node_id);

    /**
     * @brief Remove an edge
     * @param source_id Source node ID
     * @param target_id Target node ID
     * @return true if removed successfully
     */
    bool removeEdge(const std::string& source_id, const std::string& target_id);

    /**
     * @brief Get a node by ID
     * @param node_id Node ID
     * @return Optional node if found
     */
    std::optional<GraphNode> getNode(const std::string& node_id) const;

    /**
     * @brief Get all nodes of a specific type
     * @param type Node type to filter by
     * @return Vector of matching nodes
     */
    std::vector<GraphNode> getNodesByType(GraphNodeType type) const;

    /**
     * @brief Get all nodes belonging to a component
     * @param component Component name
     * @return Vector of matching nodes
     */
    std::vector<GraphNode> getNodesByComponent(const std::string& component) const;

    /**
     * @brief Get all nodes with a specific DAL level
     * @param dal_level DAL level to filter by
     * @return Vector of matching nodes
     */
    std::vector<GraphNode> getNodesByDAL(DesignAssuranceLevel dal_level) const;

    /**
     * @brief Get successor nodes (outgoing edges)
     * @param node_id Starting node ID
     * @param edge_type Optional edge type filter
     * @return Vector of successor node IDs
     */
    std::vector<std::string> getSuccessors(const std::string& node_id,
                                           std::optional<GraphEdgeType> edge_type = std::nullopt) const;

    /**
     * @brief Get predecessor nodes (incoming edges)
     * @param node_id Target node ID
     * @param edge_type Optional edge type filter
     * @return Vector of predecessor node IDs
     */
    std::vector<std::string> getPredecessors(const std::string& node_id,
                                             std::optional<GraphEdgeType> edge_type = std::nullopt) const;

    /**
     * @brief Perform impact analysis starting from a node
     *
     * Determines all nodes that would be affected by a change to the given node,
     * following all outgoing edges transitively.
     *
     * @param node_id Starting node ID
     * @param max_depth Maximum traversal depth (default 10)
     * @return Impact analysis result
     */
    ImpactAnalysisResult performImpactAnalysis(const std::string& node_id,
                                                int max_depth = 10) const;

    /**
     * @brief Analyze coverage path for a requirement
     *
     * Traces from requirement through design, code, tests, and verification
     * to determine coverage completeness per DO-178C objectives.
     *
     * @param requirement_id Requirement node ID
     * @return Coverage path result
     */
    CoveragePathResult analyzeCoveragePath(const std::string& requirement_id) const;

    /**
     * @brief Find traceability gaps
     *
     * Identifies orphaned requirements, code without traces, tests without
     * requirement links, missing verification evidence, and broken chains.
     *
     * @return Traceability gap result
     */
    TraceabilityGapResult findTraceabilityGaps() const;

    /**
     * @brief Find all paths between two nodes
     * @param source_id Source node ID
     * @param target_id Target node ID
     * @param max_depth Maximum path length (default 10)
     * @return Vector of paths (each path is a vector of node IDs)
     */
    std::vector<std::vector<std::string>> findAllPaths(const std::string& source_id,
                                                        const std::string& target_id,
                                                        int max_depth = 10) const;

    /**
     * @brief Find shortest path between two nodes
     * @param source_id Source node ID
     * @param target_id Target node ID
     * @return Optional path if one exists
     */
    std::optional<std::vector<std::string>> findShortestPath(const std::string& source_id,
                                                              const std::string& target_id) const;

    /**
     * @brief Get transitive closure of a node
     * @param node_id Starting node ID
     * @param forward true for descendants, false for ancestors
     * @return Set of all reachable node IDs
     */
    std::set<std::string> getTransitiveClosure(const std::string& node_id,
                                                bool forward = true) const;

    /**
     * @brief Find strongly connected components
     * @return Vector of component sets
     */
    std::vector<std::set<std::string>> findStronglyConnectedComponents() const;

    /**
     * @brief Find cycles in the graph
     * @return Vector of cycles (each cycle is a vector of node IDs)
     */
    std::vector<std::vector<std::string>> findCycles() const;

    /**
     * @brief Calculate graph statistics
     * @return Graph statistics structure
     */
    GraphStatistics calculateStatistics() const;

    /**
     * @brief Scan codebase for requirement traces
     * @param root_path Root directory to scan
     * @return Number of traces found
     */
    size_t scanCodebase(const std::string& root_path);

    /**
     * @brief Import from existing RTM JSON format
     * @param json_path Path to RTM JSON file
     * @return Number of nodes imported
     */
    size_t importFromRTMJson(const std::string& json_path);

    /**
     * @brief Export to JSON format
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToJson(const std::string& output_path) const;

    /**
     * @brief Import from JSON format
     * @param input_path Input file path
     * @return true if successful
     */
    bool importFromJson(const std::string& input_path);

    /**
     * @brief Export to GraphML format for external visualization tools
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToGraphML(const std::string& output_path) const;

    /**
     * @brief Export to DOT format for Graphviz visualization
     * @param output_path Output file path
     * @return true if successful
     */
    bool exportToDot(const std::string& output_path) const;

    /**
     * @brief Generate HTML visualization
     * @param output_path Output file path
     * @return true if successful
     */
    bool generateVisualizationHTML(const std::string& output_path) const;

    /**
     * @brief Generate DO-178C certification report
     * @param output_path Output file path
     * @return true if successful
     */
    bool generateCertificationReport(const std::string& output_path) const;

    /**
     * @brief Get node count
     * @return Number of nodes in graph
     */
    size_t getNodeCount() const { return nodes_.size(); }

    /**
     * @brief Get edge count
     * @return Number of edges in graph
     */
    size_t getEdgeCount() const { return edges_.size(); }

    /**
     * @brief Check if node exists
     * @param node_id Node ID to check
     * @return true if node exists
     */
    bool hasNode(const std::string& node_id) const {
        return nodes_.find(node_id) != nodes_.end();
    }

    /**
     * @brief Check if edge exists
     * @param source_id Source node ID
     * @param target_id Target node ID
     * @return true if edge exists
     */
    bool hasEdge(const std::string& source_id, const std::string& target_id) const;

    /**
     * @brief Clear all data
     */
    void clear();

    /**
     * @brief Get project name
     * @return Project name
     */
    const std::string& getProjectName() const { return project_name_; }

    /**
     * @brief Get certification basis
     * @return Certification basis string
     */
    const std::string& getCertificationBasis() const { return certification_basis_; }

private:
    std::unordered_map<std::string, GraphNode> nodes_;
    std::vector<GraphEdge> edges_;

    std::unordered_map<std::string, std::vector<std::string>> adjacency_list_;
    std::unordered_map<std::string, std::vector<std::string>> reverse_adjacency_list_;

    std::unordered_map<GraphNodeType, std::unordered_set<std::string>> node_index_by_type_;
    std::unordered_map<std::string, std::unordered_set<std::string>> node_index_by_component_;
    std::unordered_map<DesignAssuranceLevel, std::unordered_set<std::string>> node_index_by_dal_;

    std::string project_name_;
    std::string certification_basis_;
    std::chrono::system_clock::time_point created_;
    std::chrono::system_clock::time_point modified_;

    GraphEdgeType getReverseEdgeType(GraphEdgeType type) const;
    std::pair<std::string, std::string> classifyRequirement(const std::string& req_id) const;
    GraphNodeType getNodeTypeForRequirement(const std::string& req_type) const;
    DesignAssuranceLevel getDALForComponent(const std::string& component) const;
    std::string getNodeColor(GraphNodeType type) const;
    std::string formatNodeType(GraphNodeType type) const;
    std::string formatEdgeType(GraphEdgeType type) const;
    std::string formatDAL(DesignAssuranceLevel dal) const;

    void dfsAllPaths(const std::string& current,
                     const std::string& target,
                     std::vector<std::string>& path,
                     std::set<std::string>& visited,
                     std::vector<std::vector<std::string>>& all_paths,
                     int max_depth) const;

    void tarjanSCC(const std::string& node,
                   std::unordered_map<std::string, int>& index,
                   std::unordered_map<std::string, int>& low_link,
                   std::unordered_map<std::string, bool>& on_stack,
                   std::stack<std::string>& stack,
                   std::vector<std::set<std::string>>& components,
                   int& current_index) const;
};

/**
 * @brief Query builder for graph traversal
 *
 * Provides a fluent interface for building complex graph queries.
 */
class GraphQuery {
public:
    explicit GraphQuery(const GraphTraceabilityDatabase& db);

    /**
     * @brief Start from specific node
     * @param node_id Starting node ID
     * @return Reference to this query for chaining
     */
    GraphQuery& from(const std::string& node_id);

    /**
     * @brief Filter by node type
     * @param type Node type to filter
     * @return Reference to this query for chaining
     */
    GraphQuery& whereType(GraphNodeType type);

    /**
     * @brief Filter by component
     * @param component Component name
     * @return Reference to this query for chaining
     */
    GraphQuery& whereComponent(const std::string& component);

    /**
     * @brief Filter by DAL level
     * @param dal DAL level
     * @return Reference to this query for chaining
     */
    GraphQuery& whereDAL(DesignAssuranceLevel dal);

    /**
     * @brief Follow edges of specific type
     * @param type Edge type to follow
     * @return Reference to this query for chaining
     */
    GraphQuery& follow(GraphEdgeType type);

    /**
     * @brief Traverse to successors
     * @return Reference to this query for chaining
     */
    GraphQuery& successors();

    /**
     * @brief Traverse to predecessors
     * @return Reference to this query for chaining
     */
    GraphQuery& predecessors();

    /**
     * @brief Limit traversal depth
     * @param depth Maximum depth
     * @return Reference to this query for chaining
     */
    GraphQuery& depth(int depth);

    /**
     * @brief Execute query and return matching nodes
     * @return Vector of matching node IDs
     */
    std::vector<std::string> execute() const;

    /**
     * @brief Execute query and return matching node objects
     * @return Vector of matching nodes
     */
    std::vector<GraphNode> executeNodes() const;

    /**
     * @brief Count matching results without fetching
     * @return Number of matching nodes
     */
    size_t count() const;

private:
    const GraphTraceabilityDatabase& db_;
    std::vector<std::string> start_nodes_;
    std::optional<GraphNodeType> type_filter_;
    std::optional<std::string> component_filter_;
    std::optional<DesignAssuranceLevel> dal_filter_;
    std::optional<GraphEdgeType> edge_filter_;
    bool traverse_successors_;
    bool traverse_predecessors_;
    int max_depth_;
};

} // namespace certification
} // namespace ap

#endif // GRAPH_TRACEABILITY_DATABASE_H
