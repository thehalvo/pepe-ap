#include <gtest/gtest.h>
#include "graph_traceability_database.h"
#include <fstream>
#include <filesystem>

using namespace ap::certification;

class GraphTraceabilityDatabaseTest : public ::testing::Test {
protected:
    void SetUp() override {
        db_.initialize("Test Autopilot System", "DO-178C DAL A");
    }

    void TearDown() override {
        db_.clear();
    }

    GraphTraceabilityDatabase db_;

    GraphNode createRequirementNode(const std::string& id, GraphNodeType type = GraphNodeType::SOFTWARE_REQUIREMENT) {
        GraphNode node;
        node.id = id;
        node.type = type;
        node.name = id;
        node.description = "Test requirement " + id;
        node.dal_level = DesignAssuranceLevel::DAL_A;
        node.component = "FCC";
        return node;
    }

    GraphNode createCodeNode(const std::string& id, const std::string& component = "FCC") {
        GraphNode node;
        node.id = id;
        node.type = GraphNodeType::CODE_ELEMENT;
        node.name = id;
        node.source_file = "test.cpp";
        node.line_number = 100;
        node.component = component;
        return node;
    }

    GraphNode createTestNode(const std::string& id) {
        GraphNode node;
        node.id = id;
        node.type = GraphNodeType::TEST_CASE;
        node.name = id;
        node.source_file = "test_file.cpp";
        node.line_number = 50;
        return node;
    }

    GraphEdge createEdge(const std::string& src, const std::string& tgt,
                         GraphEdgeType type = GraphEdgeType::IMPLEMENTS) {
        GraphEdge edge;
        edge.source_id = src;
        edge.target_id = tgt;
        edge.type = type;
        edge.bidirectional = false;
        return edge;
    }
};

TEST_F(GraphTraceabilityDatabaseTest, InitializesSetsProjectNameAndCertificationBasis) {
    EXPECT_EQ(db_.getProjectName(), "Test Autopilot System");
    EXPECT_EQ(db_.getCertificationBasis(), "DO-178C DAL A");
}

TEST_F(GraphTraceabilityDatabaseTest, AddNodeIncreasesNodeCount) {
    EXPECT_EQ(db_.getNodeCount(), 0);

    auto node = createRequirementNode("FR-FCC-01");
    EXPECT_TRUE(db_.addNode(node));
    EXPECT_EQ(db_.getNodeCount(), 1);

    auto node2 = createRequirementNode("FR-FCC-02");
    EXPECT_TRUE(db_.addNode(node2));
    EXPECT_EQ(db_.getNodeCount(), 2);
}

TEST_F(GraphTraceabilityDatabaseTest, AddDuplicateNodeReturnsFalse) {
    auto node = createRequirementNode("FR-FCC-01");
    EXPECT_TRUE(db_.addNode(node));
    EXPECT_FALSE(db_.addNode(node));
    EXPECT_EQ(db_.getNodeCount(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, GetNodeReturnsCorrectNode) {
    auto node = createRequirementNode("FR-FCC-01");
    node.description = "Flight Control Computer Requirement 01";
    db_.addNode(node);

    auto retrieved = db_.getNode("FR-FCC-01");
    ASSERT_TRUE(retrieved.has_value());
    EXPECT_EQ(retrieved->id, "FR-FCC-01");
    EXPECT_EQ(retrieved->description, "Flight Control Computer Requirement 01");
    EXPECT_EQ(retrieved->dal_level, DesignAssuranceLevel::DAL_A);
}

TEST_F(GraphTraceabilityDatabaseTest, GetNodeReturnsNulloptForNonexistent) {
    auto retrieved = db_.getNode("NONEXISTENT");
    EXPECT_FALSE(retrieved.has_value());
}

TEST_F(GraphTraceabilityDatabaseTest, AddEdgeConnectsNodes) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:checkLimits");
    db_.addNode(req);
    db_.addNode(code);

    auto edge = createEdge("FR-FCC-01", "CODE:test.cpp:FCC:checkLimits");
    EXPECT_TRUE(db_.addEdge(edge));
    EXPECT_EQ(db_.getEdgeCount(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, AddEdgeFailsForNonexistentNodes) {
    auto req = createRequirementNode("FR-FCC-01");
    db_.addNode(req);

    auto edge = createEdge("FR-FCC-01", "NONEXISTENT");
    EXPECT_FALSE(db_.addEdge(edge));
    EXPECT_EQ(db_.getEdgeCount(), 0);
}

TEST_F(GraphTraceabilityDatabaseTest, GetSuccessorsReturnsConnectedNodes) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code1 = createCodeNode("CODE:a.cpp:FCC:func1");
    auto code2 = createCodeNode("CODE:b.cpp:FCC:func2");
    db_.addNode(req);
    db_.addNode(code1);
    db_.addNode(code2);

    db_.addEdge(createEdge("FR-FCC-01", "CODE:a.cpp:FCC:func1"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:b.cpp:FCC:func2"));

    auto successors = db_.getSuccessors("FR-FCC-01");
    EXPECT_EQ(successors.size(), 2);
    EXPECT_TRUE(std::find(successors.begin(), successors.end(), "CODE:a.cpp:FCC:func1") != successors.end());
    EXPECT_TRUE(std::find(successors.begin(), successors.end(), "CODE:b.cpp:FCC:func2") != successors.end());
}

TEST_F(GraphTraceabilityDatabaseTest, GetPredecessorsReturnsConnectedNodes) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    db_.addNode(req);
    db_.addNode(code);

    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    auto predecessors = db_.getPredecessors("CODE:test.cpp:FCC:func");
    EXPECT_EQ(predecessors.size(), 1);
    EXPECT_EQ(predecessors[0], "FR-FCC-01");
}

TEST_F(GraphTraceabilityDatabaseTest, BidirectionalEdgeCreatesBothDirections) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    db_.addNode(req);
    db_.addNode(code);

    GraphEdge edge;
    edge.source_id = "FR-FCC-01";
    edge.target_id = "CODE:test.cpp:FCC:func";
    edge.type = GraphEdgeType::IMPLEMENTS;
    edge.bidirectional = true;
    db_.addEdge(edge);

    auto successors = db_.getSuccessors("FR-FCC-01");
    EXPECT_EQ(successors.size(), 1);

    auto reverse_successors = db_.getSuccessors("CODE:test.cpp:FCC:func");
    EXPECT_EQ(reverse_successors.size(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, RemoveNodeRemovesFromGraph) {
    auto req = createRequirementNode("FR-FCC-01");
    db_.addNode(req);
    EXPECT_EQ(db_.getNodeCount(), 1);

    EXPECT_TRUE(db_.removeNode("FR-FCC-01"));
    EXPECT_EQ(db_.getNodeCount(), 0);
    EXPECT_FALSE(db_.hasNode("FR-FCC-01"));
}

TEST_F(GraphTraceabilityDatabaseTest, RemoveNodeRemovesAssociatedEdges) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    db_.addNode(req);
    db_.addNode(code);
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    EXPECT_EQ(db_.getEdgeCount(), 1);
    db_.removeNode("FR-FCC-01");
    EXPECT_EQ(db_.getEdgeCount(), 0);
}

TEST_F(GraphTraceabilityDatabaseTest, GetNodesByTypeFiltersCorrectly) {
    db_.addNode(createRequirementNode("FR-FCC-01", GraphNodeType::SOFTWARE_REQUIREMENT));
    db_.addNode(createRequirementNode("SR-FCC-01", GraphNodeType::SAFETY_REQUIREMENT));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));

    auto software_reqs = db_.getNodesByType(GraphNodeType::SOFTWARE_REQUIREMENT);
    EXPECT_EQ(software_reqs.size(), 1);
    EXPECT_EQ(software_reqs[0].id, "FR-FCC-01");

    auto safety_reqs = db_.getNodesByType(GraphNodeType::SAFETY_REQUIREMENT);
    EXPECT_EQ(safety_reqs.size(), 1);
    EXPECT_EQ(safety_reqs[0].id, "SR-FCC-01");

    auto code_elements = db_.getNodesByType(GraphNodeType::CODE_ELEMENT);
    EXPECT_EQ(code_elements.size(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, GetNodesByComponentFiltersCorrectly) {
    db_.addNode(createCodeNode("CODE:fcc.cpp:FCC:func", "FCC"));
    db_.addNode(createCodeNode("CODE:fep.cpp:FEP:func", "FEP"));

    auto fcc_nodes = db_.getNodesByComponent("FCC");
    EXPECT_EQ(fcc_nodes.size(), 1);
    EXPECT_EQ(fcc_nodes[0].id, "CODE:fcc.cpp:FCC:func");

    auto fep_nodes = db_.getNodesByComponent("FEP");
    EXPECT_EQ(fep_nodes.size(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, GetNodesByDALFiltersCorrectly) {
    auto dal_a = createRequirementNode("FR-FCC-01");
    dal_a.dal_level = DesignAssuranceLevel::DAL_A;
    db_.addNode(dal_a);

    auto dal_b = createRequirementNode("FR-SIF-01");
    dal_b.dal_level = DesignAssuranceLevel::DAL_B;
    db_.addNode(dal_b);

    auto dal_a_nodes = db_.getNodesByDAL(DesignAssuranceLevel::DAL_A);
    EXPECT_EQ(dal_a_nodes.size(), 1);
    EXPECT_EQ(dal_a_nodes[0].id, "FR-FCC-01");

    auto dal_b_nodes = db_.getNodesByDAL(DesignAssuranceLevel::DAL_B);
    EXPECT_EQ(dal_b_nodes.size(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, ImpactAnalysisFindsAffectedNodes) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    auto test = createTestNode("TEST:test.cpp:TestFunc");

    db_.addNode(req);
    db_.addNode(code);
    db_.addNode(test);

    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func", GraphEdgeType::IMPLEMENTS));
    db_.addEdge(createEdge("CODE:test.cpp:FCC:func", "TEST:test.cpp:TestFunc", GraphEdgeType::VERIFIES));

    auto result = db_.performImpactAnalysis("FR-FCC-01");

    EXPECT_EQ(result.source_node, "FR-FCC-01");
    EXPECT_EQ(result.affected_nodes.size(), 2);
    EXPECT_EQ(result.affected_code.size(), 1);
    EXPECT_EQ(result.affected_tests.size(), 1);
    EXPECT_EQ(result.dependency_depth, 2);
}

TEST_F(GraphTraceabilityDatabaseTest, ImpactAnalysisCalculatesRiskLevel) {
    auto dal_a_req = createRequirementNode("FR-FCC-01");
    dal_a_req.dal_level = DesignAssuranceLevel::DAL_A;
    db_.addNode(dal_a_req);

    auto result = db_.performImpactAnalysis("FR-FCC-01");
    EXPECT_EQ(result.risk_level, "HIGH");

    auto dal_b_req = createRequirementNode("FR-SIF-01");
    dal_b_req.dal_level = DesignAssuranceLevel::DAL_B;
    db_.addNode(dal_b_req);

    result = db_.performImpactAnalysis("FR-SIF-01");
    EXPECT_EQ(result.risk_level, "MEDIUM");
}

TEST_F(GraphTraceabilityDatabaseTest, CoveragePathAnalysisIdentifiesMissingLinks) {
    auto req = createRequirementNode("FR-FCC-01");
    db_.addNode(req);

    auto result = db_.analyzeCoveragePath("FR-FCC-01");

    EXPECT_FALSE(result.coverage_complete);
    EXPECT_EQ(result.coverage_percentage, 0.0);
    EXPECT_EQ(result.missing_links.size(), 4);
}

TEST_F(GraphTraceabilityDatabaseTest, CoveragePathAnalysisCalculatesCoveragePercentage) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    auto test = createTestNode("TEST:test.cpp:TestFunc");

    GraphNode design;
    design.id = "DESIGN:FCC:Module1";
    design.type = GraphNodeType::DESIGN_ELEMENT;
    design.name = "FCC Module 1 Design";

    GraphNode evidence;
    evidence.id = "EVIDENCE:test_results.xml";
    evidence.type = GraphNodeType::VERIFICATION_EVIDENCE;
    evidence.name = "Test Results";

    db_.addNode(req);
    db_.addNode(design);
    db_.addNode(code);
    db_.addNode(test);
    db_.addNode(evidence);

    db_.addEdge(createEdge("FR-FCC-01", "DESIGN:FCC:Module1", GraphEdgeType::ALLOCATES_TO));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func", GraphEdgeType::IMPLEMENTS));
    db_.addEdge(createEdge("FR-FCC-01", "TEST:test.cpp:TestFunc", GraphEdgeType::VERIFIES));
    db_.addEdge(createEdge("TEST:test.cpp:TestFunc", "EVIDENCE:test_results.xml", GraphEdgeType::DOCUMENTS));

    auto result = db_.analyzeCoveragePath("FR-FCC-01");

    EXPECT_TRUE(result.coverage_complete);
    EXPECT_EQ(result.coverage_percentage, 100.0);
    EXPECT_TRUE(result.missing_links.empty());
    EXPECT_EQ(result.design_elements.size(), 1);
    EXPECT_EQ(result.code_elements.size(), 1);
    EXPECT_EQ(result.test_cases.size(), 1);
    EXPECT_EQ(result.verification_evidence.size(), 1);
}

TEST_F(GraphTraceabilityDatabaseTest, FindTraceabilityGapsIdentifiesOrphanedRequirements) {
    auto req = createRequirementNode("FR-FCC-01");
    db_.addNode(req);

    auto gaps = db_.findTraceabilityGaps();

    EXPECT_EQ(gaps.orphaned_requirements.size(), 1);
    EXPECT_EQ(gaps.orphaned_requirements[0], "FR-FCC-01");
}

TEST_F(GraphTraceabilityDatabaseTest, FindTraceabilityGapsIdentifiesOrphanedCode) {
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    db_.addNode(code);

    auto gaps = db_.findTraceabilityGaps();

    EXPECT_EQ(gaps.orphaned_code.size(), 1);
    EXPECT_EQ(gaps.orphaned_code[0], "CODE:test.cpp:FCC:func");
}

TEST_F(GraphTraceabilityDatabaseTest, FindTraceabilityGapsIdentifiesMissingVerification) {
    auto req = createRequirementNode("FR-FCC-01");
    auto code = createCodeNode("CODE:test.cpp:FCC:func");
    db_.addNode(req);
    db_.addNode(code);
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    auto gaps = db_.findTraceabilityGaps();

    EXPECT_EQ(gaps.missing_verification.size(), 1);
    EXPECT_EQ(gaps.missing_verification[0], "FR-FCC-01");
}

TEST_F(GraphTraceabilityDatabaseTest, FindAllPathsReturnsAllPossiblePaths) {
    auto a = createRequirementNode("A");
    auto b = createCodeNode("B");
    auto c = createCodeNode("C");
    auto d = createTestNode("D");

    db_.addNode(a);
    db_.addNode(b);
    db_.addNode(c);
    db_.addNode(d);

    db_.addEdge(createEdge("A", "B"));
    db_.addEdge(createEdge("A", "C"));
    db_.addEdge(createEdge("B", "D"));
    db_.addEdge(createEdge("C", "D"));

    auto paths = db_.findAllPaths("A", "D");

    EXPECT_EQ(paths.size(), 2);
}

TEST_F(GraphTraceabilityDatabaseTest, FindShortestPathReturnsOptimalPath) {
    auto a = createRequirementNode("A");
    auto b = createCodeNode("B");
    auto c = createCodeNode("C");
    auto d = createTestNode("D");

    db_.addNode(a);
    db_.addNode(b);
    db_.addNode(c);
    db_.addNode(d);

    db_.addEdge(createEdge("A", "B"));
    db_.addEdge(createEdge("B", "C"));
    db_.addEdge(createEdge("C", "D"));
    db_.addEdge(createEdge("A", "D"));

    auto path = db_.findShortestPath("A", "D");

    ASSERT_TRUE(path.has_value());
    EXPECT_EQ(path->size(), 2);
    EXPECT_EQ((*path)[0], "A");
    EXPECT_EQ((*path)[1], "D");
}

TEST_F(GraphTraceabilityDatabaseTest, GetTransitiveClosureFindsAllDescendants) {
    auto a = createRequirementNode("A");
    auto b = createCodeNode("B");
    auto c = createCodeNode("C");
    auto d = createTestNode("D");

    db_.addNode(a);
    db_.addNode(b);
    db_.addNode(c);
    db_.addNode(d);

    db_.addEdge(createEdge("A", "B"));
    db_.addEdge(createEdge("B", "C"));
    db_.addEdge(createEdge("C", "D"));

    auto closure = db_.getTransitiveClosure("A", true);

    EXPECT_EQ(closure.size(), 3);
    EXPECT_TRUE(closure.count("B"));
    EXPECT_TRUE(closure.count("C"));
    EXPECT_TRUE(closure.count("D"));
}

TEST_F(GraphTraceabilityDatabaseTest, GetTransitiveClosureFindsAllAncestors) {
    auto a = createRequirementNode("A");
    auto b = createCodeNode("B");
    auto c = createCodeNode("C");
    auto d = createTestNode("D");

    db_.addNode(a);
    db_.addNode(b);
    db_.addNode(c);
    db_.addNode(d);

    db_.addEdge(createEdge("A", "B"));
    db_.addEdge(createEdge("B", "C"));
    db_.addEdge(createEdge("C", "D"));

    auto closure = db_.getTransitiveClosure("D", false);

    EXPECT_EQ(closure.size(), 3);
    EXPECT_TRUE(closure.count("A"));
    EXPECT_TRUE(closure.count("B"));
    EXPECT_TRUE(closure.count("C"));
}

TEST_F(GraphTraceabilityDatabaseTest, FindCyclesDetectsCyclicDependencies) {
    auto a = createRequirementNode("A");
    auto b = createCodeNode("B");
    auto c = createCodeNode("C");

    db_.addNode(a);
    db_.addNode(b);
    db_.addNode(c);

    db_.addEdge(createEdge("A", "B"));
    db_.addEdge(createEdge("B", "C"));
    db_.addEdge(createEdge("C", "A"));

    auto cycles = db_.findCycles();

    EXPECT_FALSE(cycles.empty());
}

TEST_F(GraphTraceabilityDatabaseTest, CalculateStatisticsReturnsCorrectMetrics) {
    db_.addNode(createRequirementNode("FR-FCC-01", GraphNodeType::SOFTWARE_REQUIREMENT));
    db_.addNode(createRequirementNode("FR-FCC-02", GraphNodeType::SOFTWARE_REQUIREMENT));
    db_.addNode(createCodeNode("CODE:a.cpp:FCC:func"));
    db_.addNode(createTestNode("TEST:test.cpp:test1"));

    db_.addEdge(createEdge("FR-FCC-01", "CODE:a.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-02", "CODE:a.cpp:FCC:func"));

    auto stats = db_.calculateStatistics();

    EXPECT_EQ(stats.total_nodes, 4);
    EXPECT_EQ(stats.total_edges, 2);
    EXPECT_EQ(stats.nodes_by_type[GraphNodeType::SOFTWARE_REQUIREMENT], 2);
    EXPECT_EQ(stats.nodes_by_type[GraphNodeType::CODE_ELEMENT], 1);
    EXPECT_EQ(stats.nodes_by_type[GraphNodeType::TEST_CASE], 1);
    EXPECT_GT(stats.graph_density, 0.0);
}

TEST_F(GraphTraceabilityDatabaseTest, ExportToJsonCreatesValidFile) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    std::string test_path = "/tmp/test_graph_export.json";
    EXPECT_TRUE(db_.exportToJson(test_path));

    std::ifstream file(test_path);
    EXPECT_TRUE(file.good());
    file.close();

    std::filesystem::remove(test_path);
}

TEST_F(GraphTraceabilityDatabaseTest, ExportToGraphMLCreatesValidFile) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    std::string test_path = "/tmp/test_graph_export.graphml";
    EXPECT_TRUE(db_.exportToGraphML(test_path));

    std::ifstream file(test_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("graphml") != std::string::npos);
    EXPECT_TRUE(content.find("FR-FCC-01") != std::string::npos);

    file.close();
    std::filesystem::remove(test_path);
}

TEST_F(GraphTraceabilityDatabaseTest, ExportToDotCreatesValidFile) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    std::string test_path = "/tmp/test_graph_export.dot";
    EXPECT_TRUE(db_.exportToDot(test_path));

    std::ifstream file(test_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("digraph") != std::string::npos);

    file.close();
    std::filesystem::remove(test_path);
}

TEST_F(GraphTraceabilityDatabaseTest, GenerateCertificationReportCreatesFile) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addNode(createTestNode("TEST:test.cpp:test1"));

    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "TEST:test.cpp:test1", GraphEdgeType::VERIFIES));

    std::string test_path = "/tmp/test_cert_report.txt";
    EXPECT_TRUE(db_.generateCertificationReport(test_path));

    std::ifstream file(test_path);
    EXPECT_TRUE(file.good());

    std::string content((std::istreambuf_iterator<char>(file)),
                        std::istreambuf_iterator<char>());
    EXPECT_TRUE(content.find("DO-178C") != std::string::npos);
    EXPECT_TRUE(content.find("Compliance Assessment") != std::string::npos);

    file.close();
    std::filesystem::remove(test_path);
}

TEST_F(GraphTraceabilityDatabaseTest, ClearRemovesAllData) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    EXPECT_EQ(db_.getNodeCount(), 2);
    EXPECT_EQ(db_.getEdgeCount(), 1);

    db_.clear();

    EXPECT_EQ(db_.getNodeCount(), 0);
    EXPECT_EQ(db_.getEdgeCount(), 0);
}

TEST_F(GraphTraceabilityDatabaseTest, HasEdgeReturnsCorrectly) {
    db_.addNode(createRequirementNode("FR-FCC-01"));
    db_.addNode(createCodeNode("CODE:test.cpp:FCC:func"));
    db_.addEdge(createEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));

    EXPECT_TRUE(db_.hasEdge("FR-FCC-01", "CODE:test.cpp:FCC:func"));
    EXPECT_FALSE(db_.hasEdge("CODE:test.cpp:FCC:func", "FR-FCC-01"));
    EXPECT_FALSE(db_.hasEdge("FR-FCC-01", "NONEXISTENT"));
}

class GraphQueryTest : public GraphTraceabilityDatabaseTest {
protected:
    void SetUp() override {
        GraphTraceabilityDatabaseTest::SetUp();

        db_.addNode(createRequirementNode("FR-FCC-01", GraphNodeType::SOFTWARE_REQUIREMENT));
        db_.addNode(createRequirementNode("SR-FCC-01", GraphNodeType::SAFETY_REQUIREMENT));
        db_.addNode(createCodeNode("CODE:fcc.cpp:FCC:func1", "FCC"));
        db_.addNode(createCodeNode("CODE:fep.cpp:FEP:func2", "FEP"));
        db_.addNode(createTestNode("TEST:test.cpp:test1"));

        db_.addEdge(createEdge("FR-FCC-01", "CODE:fcc.cpp:FCC:func1"));
        db_.addEdge(createEdge("SR-FCC-01", "CODE:fcc.cpp:FCC:func1"));
        db_.addEdge(createEdge("CODE:fcc.cpp:FCC:func1", "TEST:test.cpp:test1", GraphEdgeType::VERIFIES));
    }
};

TEST_F(GraphQueryTest, QueryByTypeFiltersCorrectly) {
    GraphQuery query(db_);
    auto results = query.whereType(GraphNodeType::SOFTWARE_REQUIREMENT).execute();

    EXPECT_EQ(results.size(), 1);
    EXPECT_EQ(results[0], "FR-FCC-01");
}

TEST_F(GraphQueryTest, QueryByComponentFiltersCorrectly) {
    GraphQuery query(db_);
    auto results = query.whereComponent("FCC").execute();

    EXPECT_EQ(results.size(), 1);
}

TEST_F(GraphQueryTest, QuerySuccessorsReturnsConnectedNodes) {
    GraphQuery query(db_);
    auto results = query.from("FR-FCC-01").successors().execute();

    EXPECT_EQ(results.size(), 1);
    EXPECT_EQ(results[0], "CODE:fcc.cpp:FCC:func1");
}

TEST_F(GraphQueryTest, QueryPredecessorsReturnsConnectedNodes) {
    GraphQuery query(db_);
    auto results = query.from("CODE:fcc.cpp:FCC:func1").predecessors().execute();

    EXPECT_EQ(results.size(), 2);
}

TEST_F(GraphQueryTest, QueryWithDepthTraversesMultipleLevels) {
    GraphQuery query(db_);
    auto results = query.from("FR-FCC-01").successors().depth(2).execute();

    EXPECT_EQ(results.size(), 2);
}

TEST_F(GraphQueryTest, ExecuteNodesReturnsNodeObjects) {
    GraphQuery query(db_);
    auto results = query.whereType(GraphNodeType::SOFTWARE_REQUIREMENT).executeNodes();

    EXPECT_EQ(results.size(), 1);
    EXPECT_EQ(results[0].id, "FR-FCC-01");
    EXPECT_EQ(results[0].type, GraphNodeType::SOFTWARE_REQUIREMENT);
}

TEST_F(GraphQueryTest, CountReturnsCorrectNumber) {
    GraphQuery query(db_);
    auto count = query.whereType(GraphNodeType::CODE_ELEMENT).count();

    EXPECT_EQ(count, 2);
}

TEST(GraphTraceabilityDatabaseIntegrationTest, FullTraceabilityChain) {
    GraphTraceabilityDatabase db;
    db.initialize("Integration Test", "DO-178C DAL A");

    GraphNode sys_req;
    sys_req.id = "SYS-001";
    sys_req.type = GraphNodeType::SYSTEM_REQUIREMENT;
    sys_req.name = "System Level Requirement";
    sys_req.dal_level = DesignAssuranceLevel::DAL_A;
    sys_req.component = "SYS";
    db.addNode(sys_req);

    GraphNode sw_req;
    sw_req.id = "FR-FCC-01";
    sw_req.type = GraphNodeType::SOFTWARE_REQUIREMENT;
    sw_req.name = "Software Requirement";
    sw_req.dal_level = DesignAssuranceLevel::DAL_A;
    sw_req.component = "FCC";
    db.addNode(sw_req);

    GraphNode design;
    design.id = "DESIGN-FCC-001";
    design.type = GraphNodeType::DESIGN_ELEMENT;
    design.name = "FCC Design Element";
    db.addNode(design);

    GraphNode code;
    code.id = "CODE:fcc.cpp:FCC:processInputs";
    code.type = GraphNodeType::CODE_ELEMENT;
    code.name = "processInputs";
    code.source_file = "fcc.cpp";
    code.component = "FCC";
    db.addNode(code);

    GraphNode test;
    test.id = "TEST:test_fcc.cpp:TestProcessInputs";
    test.type = GraphNodeType::TEST_CASE;
    test.name = "TestProcessInputs";
    test.source_file = "test_fcc.cpp";
    db.addNode(test);

    GraphNode evidence;
    evidence.id = "EVIDENCE:test_results_20240101.xml";
    evidence.type = GraphNodeType::VERIFICATION_EVIDENCE;
    evidence.name = "Test Results 2024-01-01";
    db.addNode(evidence);

    db.addEdge({.source_id = "SYS-001", .target_id = "FR-FCC-01",
                .type = GraphEdgeType::DERIVES_FROM, .bidirectional = true});
    db.addEdge({.source_id = "FR-FCC-01", .target_id = "DESIGN-FCC-001",
                .type = GraphEdgeType::ALLOCATES_TO, .bidirectional = true});
    db.addEdge({.source_id = "FR-FCC-01", .target_id = "CODE:fcc.cpp:FCC:processInputs",
                .type = GraphEdgeType::IMPLEMENTS, .bidirectional = true});
    db.addEdge({.source_id = "FR-FCC-01", .target_id = "TEST:test_fcc.cpp:TestProcessInputs",
                .type = GraphEdgeType::VERIFIES, .bidirectional = true});
    db.addEdge({.source_id = "TEST:test_fcc.cpp:TestProcessInputs",
                .target_id = "EVIDENCE:test_results_20240101.xml",
                .type = GraphEdgeType::DOCUMENTS});

    auto coverage = db.analyzeCoveragePath("FR-FCC-01");
    EXPECT_TRUE(coverage.coverage_complete);
    EXPECT_EQ(coverage.coverage_percentage, 100.0);

    auto gaps = db.findTraceabilityGaps();
    EXPECT_TRUE(gaps.orphaned_requirements.empty());
    EXPECT_TRUE(gaps.missing_verification.empty());

    auto impact = db.performImpactAnalysis("SYS-001");
    EXPECT_GE(impact.affected_nodes.size(), 4);
    EXPECT_EQ(impact.risk_level, "HIGH");

    auto stats = db.calculateStatistics();
    EXPECT_EQ(stats.total_nodes, 6);
    EXPECT_EQ(stats.total_edges, 5);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
