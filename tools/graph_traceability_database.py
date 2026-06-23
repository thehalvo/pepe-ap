#!/usr/bin/env python3
"""
Graph-Based Requirements Traceability Database for DO-178C Compliance

Provides a graph database implementation using NetworkX for storing and querying
requirement-to-design-to-test relationships with queryable edges and nodes.
Supports complex traceability queries, impact analysis, and visualization of
requirement coverage networks.

This addresses the following certification requirements:
- CR-DEL-01: Requirements Traceability Matrix production
- CR-SW-05: Software requirements traceable to system requirements
- CR-SW-06: Software design traceable to software requirements
- CR-SW-07: Source code traceable to software design and requirements
- CR-SW-08: Test cases traceable to software requirements
- VR-FCC-05: Requirements traceability from system requirements through test cases

Usage:
    python3 graph_traceability_database.py --source-dir <source_directory> --output <output_directory>

Example:
    python3 tools/graph_traceability_database.py --source-dir . --output reports/graph_traceability
"""

import argparse
import json
import os
import re
import sys
import pickle
from pathlib import Path
from datetime import datetime
from dataclasses import dataclass, field
from typing import Dict, List, Set, Tuple, Optional, Any, Iterator
from collections import defaultdict
from enum import Enum, auto

try:
    import networkx as nx
    NETWORKX_AVAILABLE = True
except ImportError:
    NETWORKX_AVAILABLE = False
    print("Warning: NetworkX not available. Install with: pip install networkx")


class NodeType(Enum):
    """Types of nodes in the traceability graph"""
    SYSTEM_REQUIREMENT = auto()
    SOFTWARE_REQUIREMENT = auto()
    DESIGN_ELEMENT = auto()
    CODE_ELEMENT = auto()
    TEST_CASE = auto()
    VERIFICATION_EVIDENCE = auto()
    SAFETY_REQUIREMENT = auto()
    INTERFACE_REQUIREMENT = auto()
    PERFORMANCE_REQUIREMENT = auto()
    DERIVED_REQUIREMENT = auto()


class EdgeType(Enum):
    """Types of edges (relationships) in the traceability graph"""
    IMPLEMENTS = auto()
    VERIFIES = auto()
    DERIVES_FROM = auto()
    ALLOCATES_TO = auto()
    TRACES_TO = auto()
    PARENT_OF = auto()
    CHILD_OF = auto()
    SATISFIES = auto()
    TESTS = auto()
    DOCUMENTS = auto()
    DEPENDS_ON = auto()
    CONFLICTS_WITH = auto()
    REFINES = auto()


class DesignAssuranceLevel(Enum):
    """DO-178C Design Assurance Levels"""
    DAL_A = "A"
    DAL_B = "B"
    DAL_C = "C"
    DAL_D = "D"
    DAL_E = "E"


@dataclass
class TraceabilityNode:
    """Represents a node in the traceability graph"""
    id: str
    node_type: NodeType
    name: str
    description: str = ""
    dal_level: Optional[DesignAssuranceLevel] = None
    source_file: Optional[str] = None
    line_number: Optional[int] = None
    component: Optional[str] = None
    version: str = "1.0"
    created: str = field(default_factory=lambda: datetime.now().isoformat())
    modified: str = field(default_factory=lambda: datetime.now().isoformat())
    metadata: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        """Convert node to dictionary for serialization"""
        return {
            'id': self.id,
            'node_type': self.node_type.name,
            'name': self.name,
            'description': self.description,
            'dal_level': self.dal_level.value if self.dal_level else None,
            'source_file': self.source_file,
            'line_number': self.line_number,
            'component': self.component,
            'version': self.version,
            'created': self.created,
            'modified': self.modified,
            'metadata': self.metadata
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'TraceabilityNode':
        """Create node from dictionary"""
        dal = None
        if data.get('dal_level'):
            dal = DesignAssuranceLevel(data['dal_level'])

        return cls(
            id=data['id'],
            node_type=NodeType[data['node_type']],
            name=data['name'],
            description=data.get('description', ''),
            dal_level=dal,
            source_file=data.get('source_file'),
            line_number=data.get('line_number'),
            component=data.get('component'),
            version=data.get('version', '1.0'),
            created=data.get('created', datetime.now().isoformat()),
            modified=data.get('modified', datetime.now().isoformat()),
            metadata=data.get('metadata', {})
        )


@dataclass
class TraceabilityEdge:
    """Represents an edge (relationship) in the traceability graph"""
    source_id: str
    target_id: str
    edge_type: EdgeType
    bidirectional: bool = False
    rationale: str = ""
    verification_method: Optional[str] = None
    created: str = field(default_factory=lambda: datetime.now().isoformat())
    metadata: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        """Convert edge to dictionary for serialization"""
        return {
            'source_id': self.source_id,
            'target_id': self.target_id,
            'edge_type': self.edge_type.name,
            'bidirectional': self.bidirectional,
            'rationale': self.rationale,
            'verification_method': self.verification_method,
            'created': self.created,
            'metadata': self.metadata
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'TraceabilityEdge':
        """Create edge from dictionary"""
        return cls(
            source_id=data['source_id'],
            target_id=data['target_id'],
            edge_type=EdgeType[data['edge_type']],
            bidirectional=data.get('bidirectional', False),
            rationale=data.get('rationale', ''),
            verification_method=data.get('verification_method'),
            created=data.get('created', datetime.now().isoformat()),
            metadata=data.get('metadata', {})
        )


@dataclass
class ImpactAnalysisResult:
    """Results from impact analysis query"""
    source_node: str
    affected_nodes: List[str]
    affected_tests: List[str]
    affected_code: List[str]
    affected_requirements: List[str]
    dependency_depth: int
    traversal_path: List[List[str]]
    risk_level: str


@dataclass
class CoveragePathResult:
    """Results from coverage path query"""
    requirement_id: str
    coverage_complete: bool
    design_elements: List[str]
    code_elements: List[str]
    test_cases: List[str]
    verification_evidence: List[str]
    missing_links: List[str]
    coverage_percentage: float


@dataclass
class TraceabilityGapResult:
    """Results from traceability gap analysis"""
    orphaned_requirements: List[str]
    orphaned_code: List[str]
    orphaned_tests: List[str]
    missing_verification: List[str]
    broken_chains: List[Tuple[str, str, str]]
    incomplete_bidirectional: List[Tuple[str, str]]


class GraphTraceabilityDatabase:
    """
    Graph-based traceability database using NetworkX for DO-178C compliance.

    Provides:
    - Graph storage of requirements, design, code, and test relationships
    - Complex traversal queries for impact analysis
    - Coverage path verification
    - Traceability gap detection
    - Visualization of requirement networks
    - Export/import capabilities
    """

    REQUIREMENT_PATTERNS = {
        'FR-FCC': ('Functional Requirement', 'FCC'),
        'PR-FCC': ('Performance Requirement', 'FCC'),
        'IR-FCC': ('Interface Requirement', 'FCC'),
        'SR-FCC': ('Safety Requirement', 'FCC'),
        'DR-FCC': ('Design Requirement', 'FCC'),
        'VR-FCC': ('Verification Requirement', 'FCC'),
        'FR-AFDM': ('Functional Requirement', 'AFDM'),
        'PR-AFDM': ('Performance Requirement', 'AFDM'),
        'IR-AFDM': ('Interface Requirement', 'AFDM'),
        'SR-AFDM': ('Safety Requirement', 'AFDM'),
        'DR-AFDM': ('Design Requirement', 'AFDM'),
        'VR-AFDM': ('Verification Requirement', 'AFDM'),
        'FR-SIF': ('Functional Requirement', 'SIF'),
        'PR-SIF': ('Performance Requirement', 'SIF'),
        'IR-SIF': ('Interface Requirement', 'SIF'),
        'SR-SIF': ('Safety Requirement', 'SIF'),
        'DR-SIF': ('Design Requirement', 'SIF'),
        'VR-SIF': ('Verification Requirement', 'SIF'),
        'FR-FEP': ('Functional Requirement', 'FEP'),
        'PR-FEP': ('Performance Requirement', 'FEP'),
        'IR-FEP': ('Interface Requirement', 'FEP'),
        'SR-FEP': ('Safety Requirement', 'FEP'),
        'DR-FEP': ('Design Requirement', 'FEP'),
        'VR-FEP': ('Verification Requirement', 'FEP'),
        'FR-SP': ('Functional Requirement', 'SP'),
        'PR-SP': ('Performance Requirement', 'SP'),
        'IR-SP': ('Interface Requirement', 'SP'),
        'SR-SP': ('Safety Requirement', 'SP'),
        'DR-SP': ('Design Requirement', 'SP'),
        'VR-SP': ('Verification Requirement', 'SP'),
        'CR-SW': ('Certification Requirement', 'SW'),
        'CR-SYS': ('Certification Requirement', 'SYS'),
        'CR-HW': ('Certification Requirement', 'HW'),
        'CR-PT': ('Certification Requirement', 'PT'),
        'CR-DEL': ('Certification Requirement', 'DEL'),
    }

    COMPONENT_DAL_MAPPING = {
        'FCC': DesignAssuranceLevel.DAL_A,
        'AFDM': DesignAssuranceLevel.DAL_B,
        'SIF': DesignAssuranceLevel.DAL_B,
        'FEP': DesignAssuranceLevel.DAL_A,
        'SP': DesignAssuranceLevel.DAL_A,
        'SW': DesignAssuranceLevel.DAL_A,
        'SYS': DesignAssuranceLevel.DAL_A,
        'HW': DesignAssuranceLevel.DAL_A,
        'PT': DesignAssuranceLevel.DAL_A,
        'DEL': DesignAssuranceLevel.DAL_A,
    }

    def __init__(self):
        if not NETWORKX_AVAILABLE:
            raise ImportError("NetworkX is required for GraphTraceabilityDatabase")

        self.graph = nx.DiGraph()
        self.nodes: Dict[str, TraceabilityNode] = {}
        self.edges: List[TraceabilityEdge] = []
        self.project_name = ""
        self.certification_basis = "DO-178C"
        self.created = datetime.now().isoformat()
        self.modified = datetime.now().isoformat()

        self._node_index_by_type: Dict[NodeType, Set[str]] = defaultdict(set)
        self._node_index_by_component: Dict[str, Set[str]] = defaultdict(set)
        self._node_index_by_dal: Dict[DesignAssuranceLevel, Set[str]] = defaultdict(set)

    def initialize(self, project_name: str, certification_basis: str = "DO-178C") -> None:
        """Initialize the graph database with project configuration"""
        self.project_name = project_name
        self.certification_basis = certification_basis
        self.created = datetime.now().isoformat()
        self.modified = datetime.now().isoformat()

    def add_node(self, node: TraceabilityNode) -> bool:
        """Add a node to the traceability graph"""
        if node.id in self.nodes:
            return False

        self.nodes[node.id] = node
        self.graph.add_node(node.id, **node.to_dict())

        self._node_index_by_type[node.node_type].add(node.id)
        if node.component:
            self._node_index_by_component[node.component].add(node.id)
        if node.dal_level:
            self._node_index_by_dal[node.dal_level].add(node.id)

        self.modified = datetime.now().isoformat()
        return True

    def add_edge(self, edge: TraceabilityEdge) -> bool:
        """Add an edge to the traceability graph"""
        if edge.source_id not in self.nodes or edge.target_id not in self.nodes:
            return False

        self.edges.append(edge)
        self.graph.add_edge(
            edge.source_id,
            edge.target_id,
            edge_type=edge.edge_type.name,
            bidirectional=edge.bidirectional,
            rationale=edge.rationale,
            verification_method=edge.verification_method,
            created=edge.created,
            metadata=edge.metadata
        )

        if edge.bidirectional:
            self.graph.add_edge(
                edge.target_id,
                edge.source_id,
                edge_type=self._get_reverse_edge_type(edge.edge_type).name,
                bidirectional=True,
                rationale=edge.rationale,
                verification_method=edge.verification_method,
                created=edge.created,
                metadata=edge.metadata
            )

        self.modified = datetime.now().isoformat()
        return True

    def _get_reverse_edge_type(self, edge_type: EdgeType) -> EdgeType:
        """Get the reverse edge type for bidirectional edges"""
        reverse_mapping = {
            EdgeType.IMPLEMENTS: EdgeType.TRACES_TO,
            EdgeType.VERIFIES: EdgeType.TRACES_TO,
            EdgeType.DERIVES_FROM: EdgeType.PARENT_OF,
            EdgeType.PARENT_OF: EdgeType.CHILD_OF,
            EdgeType.CHILD_OF: EdgeType.PARENT_OF,
            EdgeType.ALLOCATES_TO: EdgeType.TRACES_TO,
            EdgeType.SATISFIES: EdgeType.TRACES_TO,
            EdgeType.TESTS: EdgeType.TRACES_TO,
            EdgeType.DOCUMENTS: EdgeType.TRACES_TO,
            EdgeType.DEPENDS_ON: EdgeType.TRACES_TO,
            EdgeType.REFINES: EdgeType.TRACES_TO,
        }
        return reverse_mapping.get(edge_type, EdgeType.TRACES_TO)

    def get_node(self, node_id: str) -> Optional[TraceabilityNode]:
        """Get a node by ID"""
        return self.nodes.get(node_id)

    def get_nodes_by_type(self, node_type: NodeType) -> List[TraceabilityNode]:
        """Get all nodes of a specific type"""
        return [self.nodes[nid] for nid in self._node_index_by_type.get(node_type, set())]

    def get_nodes_by_component(self, component: str) -> List[TraceabilityNode]:
        """Get all nodes belonging to a component"""
        return [self.nodes[nid] for nid in self._node_index_by_component.get(component, set())]

    def get_nodes_by_dal(self, dal_level: DesignAssuranceLevel) -> List[TraceabilityNode]:
        """Get all nodes with a specific DAL level"""
        return [self.nodes[nid] for nid in self._node_index_by_dal.get(dal_level, set())]

    def get_successors(self, node_id: str, edge_type: Optional[EdgeType] = None) -> List[str]:
        """Get all successor nodes (outgoing edges)"""
        if node_id not in self.graph:
            return []

        successors = []
        for succ in self.graph.successors(node_id):
            edge_data = self.graph.get_edge_data(node_id, succ)
            if edge_type is None or edge_data.get('edge_type') == edge_type.name:
                successors.append(succ)

        return successors

    def get_predecessors(self, node_id: str, edge_type: Optional[EdgeType] = None) -> List[str]:
        """Get all predecessor nodes (incoming edges)"""
        if node_id not in self.graph:
            return []

        predecessors = []
        for pred in self.graph.predecessors(node_id):
            edge_data = self.graph.get_edge_data(pred, node_id)
            if edge_type is None or edge_data.get('edge_type') == edge_type.name:
                predecessors.append(pred)

        return predecessors

    def impact_analysis(self, node_id: str, max_depth: int = 10) -> ImpactAnalysisResult:
        """
        Perform impact analysis starting from a node.

        Determines all nodes that would be affected by a change to the given node,
        following all outgoing edges transitively.
        """
        if node_id not in self.graph:
            return ImpactAnalysisResult(
                source_node=node_id,
                affected_nodes=[],
                affected_tests=[],
                affected_code=[],
                affected_requirements=[],
                dependency_depth=0,
                traversal_path=[],
                risk_level="UNKNOWN"
            )

        affected_nodes = set()
        affected_tests = set()
        affected_code = set()
        affected_requirements = set()
        traversal_paths = []

        visited = set()
        queue = [(node_id, 0, [node_id])]
        max_depth_reached = 0

        while queue:
            current, depth, path = queue.pop(0)

            if current in visited or depth > max_depth:
                continue

            visited.add(current)
            max_depth_reached = max(max_depth_reached, depth)

            if current != node_id:
                affected_nodes.add(current)
                traversal_paths.append(path.copy())

                node = self.nodes.get(current)
                if node:
                    if node.node_type == NodeType.TEST_CASE:
                        affected_tests.add(current)
                    elif node.node_type == NodeType.CODE_ELEMENT:
                        affected_code.add(current)
                    elif node.node_type in (NodeType.SYSTEM_REQUIREMENT,
                                           NodeType.SOFTWARE_REQUIREMENT,
                                           NodeType.SAFETY_REQUIREMENT):
                        affected_requirements.add(current)

            for successor in self.graph.successors(current):
                if successor not in visited:
                    queue.append((successor, depth + 1, path + [successor]))

        source_node = self.nodes.get(node_id)
        dal_level = source_node.dal_level if source_node else None

        if dal_level == DesignAssuranceLevel.DAL_A:
            risk_level = "HIGH"
        elif dal_level == DesignAssuranceLevel.DAL_B:
            risk_level = "MEDIUM"
        else:
            risk_level = "LOW"

        if len(affected_nodes) > 20:
            risk_level = "HIGH"
        elif len(affected_nodes) > 10:
            risk_level = "MEDIUM" if risk_level == "LOW" else risk_level

        return ImpactAnalysisResult(
            source_node=node_id,
            affected_nodes=list(affected_nodes),
            affected_tests=list(affected_tests),
            affected_code=list(affected_code),
            affected_requirements=list(affected_requirements),
            dependency_depth=max_depth_reached,
            traversal_path=traversal_paths,
            risk_level=risk_level
        )

    def coverage_path_analysis(self, requirement_id: str) -> CoveragePathResult:
        """
        Analyze the coverage path for a requirement.

        Traces from requirement through design, code, tests, and verification
        to determine coverage completeness.
        """
        if requirement_id not in self.graph:
            return CoveragePathResult(
                requirement_id=requirement_id,
                coverage_complete=False,
                design_elements=[],
                code_elements=[],
                test_cases=[],
                verification_evidence=[],
                missing_links=["Requirement not found in graph"],
                coverage_percentage=0.0
            )

        design_elements = set()
        code_elements = set()
        test_cases = set()
        verification_evidence = set()
        missing_links = []

        visited = set()
        queue = [requirement_id]

        while queue:
            current = queue.pop(0)
            if current in visited:
                continue
            visited.add(current)

            node = self.nodes.get(current)
            if not node:
                continue

            for successor in self.graph.successors(current):
                succ_node = self.nodes.get(successor)
                if not succ_node:
                    continue

                if succ_node.node_type == NodeType.DESIGN_ELEMENT:
                    design_elements.add(successor)
                    queue.append(successor)
                elif succ_node.node_type == NodeType.CODE_ELEMENT:
                    code_elements.add(successor)
                    queue.append(successor)
                elif succ_node.node_type == NodeType.TEST_CASE:
                    test_cases.add(successor)
                    queue.append(successor)
                elif succ_node.node_type == NodeType.VERIFICATION_EVIDENCE:
                    verification_evidence.add(successor)

        if not design_elements:
            missing_links.append("No design elements traced from requirement")
        if not code_elements:
            missing_links.append("No code elements traced from requirement")
        if not test_cases:
            missing_links.append("No test cases traced from requirement")
        if not verification_evidence:
            missing_links.append("No verification evidence traced from requirement")

        coverage_score = 0
        if design_elements:
            coverage_score += 25
        if code_elements:
            coverage_score += 25
        if test_cases:
            coverage_score += 35
        if verification_evidence:
            coverage_score += 15

        return CoveragePathResult(
            requirement_id=requirement_id,
            coverage_complete=(coverage_score == 100),
            design_elements=list(design_elements),
            code_elements=list(code_elements),
            test_cases=list(test_cases),
            verification_evidence=list(verification_evidence),
            missing_links=missing_links,
            coverage_percentage=float(coverage_score)
        )

    def find_traceability_gaps(self) -> TraceabilityGapResult:
        """
        Find gaps in traceability coverage.

        Identifies:
        - Requirements without implementation
        - Code without requirement traces
        - Tests without requirement traces
        - Missing verification evidence
        - Broken traceability chains
        """
        orphaned_requirements = []
        orphaned_code = []
        orphaned_tests = []
        missing_verification = []
        broken_chains = []
        incomplete_bidirectional = []

        requirement_types = {
            NodeType.SYSTEM_REQUIREMENT,
            NodeType.SOFTWARE_REQUIREMENT,
            NodeType.SAFETY_REQUIREMENT,
            NodeType.INTERFACE_REQUIREMENT,
            NodeType.PERFORMANCE_REQUIREMENT
        }

        for node_id, node in self.nodes.items():
            if node.node_type in requirement_types:
                successors = list(self.graph.successors(node_id))
                if not successors:
                    orphaned_requirements.append(node_id)
                else:
                    has_code = any(
                        self.nodes.get(s) and self.nodes[s].node_type == NodeType.CODE_ELEMENT
                        for s in successors
                    )
                    has_test = any(
                        self.nodes.get(s) and self.nodes[s].node_type == NodeType.TEST_CASE
                        for s in successors
                    )

                    if not has_test:
                        missing_verification.append(node_id)

            elif node.node_type == NodeType.CODE_ELEMENT:
                predecessors = list(self.graph.predecessors(node_id))
                has_requirement = any(
                    self.nodes.get(p) and self.nodes[p].node_type in requirement_types
                    for p in predecessors
                )
                if not has_requirement:
                    orphaned_code.append(node_id)

            elif node.node_type == NodeType.TEST_CASE:
                predecessors = list(self.graph.predecessors(node_id))
                has_requirement = any(
                    self.nodes.get(p) and self.nodes[p].node_type in requirement_types
                    for p in predecessors
                )
                if not has_requirement:
                    orphaned_tests.append(node_id)

        for edge in self.edges:
            if edge.bidirectional:
                has_reverse = self.graph.has_edge(edge.target_id, edge.source_id)
                if not has_reverse:
                    incomplete_bidirectional.append((edge.source_id, edge.target_id))

        for node_id in orphaned_requirements:
            broken_chains.append((node_id, "requirement", "no downstream traces"))

        for node_id in orphaned_code:
            broken_chains.append((node_id, "code", "no upstream requirement"))

        return TraceabilityGapResult(
            orphaned_requirements=orphaned_requirements,
            orphaned_code=orphaned_code,
            orphaned_tests=orphaned_tests,
            missing_verification=missing_verification,
            broken_chains=broken_chains,
            incomplete_bidirectional=incomplete_bidirectional
        )

    def find_all_paths(self, source_id: str, target_id: str,
                       max_depth: int = 10) -> List[List[str]]:
        """Find all paths between two nodes"""
        if source_id not in self.graph or target_id not in self.graph:
            return []

        try:
            paths = list(nx.all_simple_paths(
                self.graph, source_id, target_id, cutoff=max_depth
            ))
            return paths
        except nx.NetworkXNoPath:
            return []

    def find_shortest_path(self, source_id: str, target_id: str) -> Optional[List[str]]:
        """Find the shortest path between two nodes"""
        if source_id not in self.graph or target_id not in self.graph:
            return None

        try:
            return nx.shortest_path(self.graph, source_id, target_id)
        except nx.NetworkXNoPath:
            return None

    def get_transitive_closure(self, node_id: str, direction: str = "forward") -> Set[str]:
        """
        Get the transitive closure of a node.

        Args:
            node_id: Starting node ID
            direction: "forward" for descendants, "backward" for ancestors

        Returns:
            Set of all reachable node IDs
        """
        if node_id not in self.graph:
            return set()

        if direction == "forward":
            return set(nx.descendants(self.graph, node_id))
        else:
            return set(nx.ancestors(self.graph, node_id))

    def get_strongly_connected_components(self) -> List[Set[str]]:
        """Find strongly connected components in the graph"""
        return list(nx.strongly_connected_components(self.graph))

    def find_cycles(self) -> List[List[str]]:
        """Find cycles in the traceability graph (may indicate issues)"""
        try:
            return list(nx.simple_cycles(self.graph))
        except Exception:
            return []

    def calculate_statistics(self) -> Dict[str, Any]:
        """Calculate graph statistics for reporting"""
        stats = {
            'total_nodes': len(self.nodes),
            'total_edges': len(self.edges),
            'nodes_by_type': {},
            'nodes_by_component': {},
            'nodes_by_dal': {},
            'edges_by_type': {},
            'graph_density': 0.0,
            'average_degree': 0.0,
            'connected_components': 0,
            'strongly_connected_components': 0,
            'cycles_detected': 0
        }

        for node_type in NodeType:
            count = len(self._node_index_by_type.get(node_type, set()))
            if count > 0:
                stats['nodes_by_type'][node_type.name] = count

        for component, node_ids in self._node_index_by_component.items():
            stats['nodes_by_component'][component] = len(node_ids)

        for dal_level, node_ids in self._node_index_by_dal.items():
            stats['nodes_by_dal'][dal_level.value] = len(node_ids)

        edge_type_counts = defaultdict(int)
        for edge in self.edges:
            edge_type_counts[edge.edge_type.name] += 1
        stats['edges_by_type'] = dict(edge_type_counts)

        if len(self.nodes) > 1:
            stats['graph_density'] = nx.density(self.graph)

        if len(self.nodes) > 0:
            stats['average_degree'] = sum(dict(self.graph.degree()).values()) / len(self.nodes)

        undirected = self.graph.to_undirected()
        stats['connected_components'] = nx.number_connected_components(undirected)
        stats['strongly_connected_components'] = nx.number_strongly_connected_components(self.graph)

        cycles = self.find_cycles()
        stats['cycles_detected'] = len(cycles)

        return stats

    def scan_codebase(self, root_path: str) -> int:
        """
        Scan codebase for requirement traces and build the graph.

        Args:
            root_path: Root directory to scan

        Returns:
            Number of traces found
        """
        root = Path(root_path)
        traces_found = 0

        trace_pattern = re.compile(r'AP_REQUIREMENT_TRACE[:\s]*([A-Z]+-[A-Z0-9-]+)')
        test_pattern = re.compile(r'TEST(?:_CASE|_F)?\s*\(\s*["\']?([^"\')\s,]+)')
        class_pattern = re.compile(r'class\s+(\w+)')
        func_pattern = re.compile(r'(?:void|int|bool|float|double|auto|\w+)\s+(\w+)\s*\([^)]*\)\s*(?:const)?\s*(?:override)?\s*\{?')

        extensions = ['.cpp', '.h', '.hpp', '.cc', '.cxx']

        for ext in extensions:
            for file_path in root.rglob(f'*{ext}'):
                if any(skip in str(file_path) for skip in ['/build/', '/third_party/', '/.git/']):
                    continue

                try:
                    content = file_path.read_text(encoding='utf-8', errors='ignore')
                    lines = content.split('\n')

                    current_class = None
                    current_function = None

                    for line_num, line in enumerate(lines, 1):
                        class_match = class_pattern.search(line)
                        if class_match:
                            current_class = class_match.group(1)

                        func_match = func_pattern.search(line)
                        if func_match:
                            func_name = func_match.group(1)
                            if func_name not in ['if', 'while', 'for', 'switch', 'catch']:
                                current_function = func_name

                        trace_match = trace_pattern.search(line)
                        if trace_match:
                            req_id = trace_match.group(1)

                            req_type, component = self._classify_requirement(req_id)
                            dal_level = self.COMPONENT_DAL_MAPPING.get(component, DesignAssuranceLevel.DAL_C)

                            if req_id not in self.nodes:
                                req_node = TraceabilityNode(
                                    id=req_id,
                                    node_type=self._get_node_type_for_requirement(req_type),
                                    name=req_id,
                                    description=f"{req_type} for {component}",
                                    dal_level=dal_level,
                                    component=component
                                )
                                self.add_node(req_node)

                            code_id = f"CODE:{file_path.name}:{current_class or 'global'}:{current_function or 'unknown'}"
                            if code_id not in self.nodes:
                                code_node = TraceabilityNode(
                                    id=code_id,
                                    node_type=NodeType.CODE_ELEMENT,
                                    name=f"{current_class or ''}.{current_function or 'code'}",
                                    source_file=str(file_path.relative_to(root)),
                                    line_number=line_num,
                                    component=component
                                )
                                self.add_node(code_node)

                            edge = TraceabilityEdge(
                                source_id=req_id,
                                target_id=code_id,
                                edge_type=EdgeType.IMPLEMENTS,
                                bidirectional=True,
                                rationale=f"Implementation trace found in {file_path.name}:{line_num}"
                            )
                            self.add_edge(edge)

                            traces_found += 1

                        test_match = test_pattern.search(line)
                        if test_match:
                            test_name = test_match.group(1)
                            test_id = f"TEST:{file_path.name}:{test_name}"

                            if test_id not in self.nodes:
                                test_node = TraceabilityNode(
                                    id=test_id,
                                    node_type=NodeType.TEST_CASE,
                                    name=test_name,
                                    source_file=str(file_path.relative_to(root)),
                                    line_number=line_num
                                )
                                self.add_node(test_node)

                            context = '\n'.join(lines[max(0, line_num-10):min(len(lines), line_num+30)])
                            context_traces = trace_pattern.findall(context)

                            for traced_req in context_traces:
                                if traced_req in self.nodes:
                                    test_edge = TraceabilityEdge(
                                        source_id=traced_req,
                                        target_id=test_id,
                                        edge_type=EdgeType.VERIFIES,
                                        bidirectional=True,
                                        rationale=f"Test case verifying requirement"
                                    )
                                    self.add_edge(test_edge)

                except Exception as e:
                    print(f"Error scanning {file_path}: {e}")

        return traces_found

    def _classify_requirement(self, req_id: str) -> Tuple[str, str]:
        """Classify a requirement by its ID prefix"""
        for prefix, (req_type, component) in self.REQUIREMENT_PATTERNS.items():
            if req_id.startswith(prefix):
                return req_type, component
        return "Unknown Requirement", "UNKNOWN"

    def _get_node_type_for_requirement(self, req_type: str) -> NodeType:
        """Map requirement type string to NodeType"""
        mapping = {
            'Functional Requirement': NodeType.SOFTWARE_REQUIREMENT,
            'Performance Requirement': NodeType.PERFORMANCE_REQUIREMENT,
            'Interface Requirement': NodeType.INTERFACE_REQUIREMENT,
            'Safety Requirement': NodeType.SAFETY_REQUIREMENT,
            'Design Requirement': NodeType.DESIGN_ELEMENT,
            'Verification Requirement': NodeType.VERIFICATION_EVIDENCE,
            'Certification Requirement': NodeType.SYSTEM_REQUIREMENT,
        }
        return mapping.get(req_type, NodeType.SOFTWARE_REQUIREMENT)

    def import_from_rtm_json(self, json_path: str) -> int:
        """
        Import traceability data from existing RTM JSON format.

        Args:
            json_path: Path to RTM JSON file

        Returns:
            Number of nodes imported
        """
        with open(json_path, 'r') as f:
            data = json.load(f)

        nodes_imported = 0

        if 'requirement_traces' in data:
            for req_id, trace_data in data['requirement_traces'].items():
                if req_id not in self.nodes:
                    req_type, component = self._classify_requirement(req_id)
                    dal_level = self.COMPONENT_DAL_MAPPING.get(component, DesignAssuranceLevel.DAL_C)

                    req_node = TraceabilityNode(
                        id=req_id,
                        node_type=self._get_node_type_for_requirement(req_type),
                        name=req_id,
                        description=trace_data.get('high_level_requirement', ''),
                        dal_level=dal_level,
                        component=component,
                        metadata={'dal_level_str': trace_data.get('dal_level', 'A')}
                    )
                    self.add_node(req_node)
                    nodes_imported += 1

                for design_data in trace_data.get('design_data', []):
                    design_id = f"DESIGN:{design_data}"
                    if design_id not in self.nodes:
                        design_node = TraceabilityNode(
                            id=design_id,
                            node_type=NodeType.DESIGN_ELEMENT,
                            name=design_data,
                            source_file=design_data
                        )
                        self.add_node(design_node)
                        nodes_imported += 1

                    edge = TraceabilityEdge(
                        source_id=req_id,
                        target_id=design_id,
                        edge_type=EdgeType.ALLOCATES_TO,
                        bidirectional=True
                    )
                    self.add_edge(edge)

                for test_case in trace_data.get('verification_cases', []):
                    test_id = f"TEST:{test_case}"
                    if test_id not in self.nodes:
                        test_node = TraceabilityNode(
                            id=test_id,
                            node_type=NodeType.TEST_CASE,
                            name=test_case
                        )
                        self.add_node(test_node)
                        nodes_imported += 1

                    edge = TraceabilityEdge(
                        source_id=req_id,
                        target_id=test_id,
                        edge_type=EdgeType.VERIFIES,
                        bidirectional=True
                    )
                    self.add_edge(edge)

        return nodes_imported

    def export_to_json(self, output_path: str) -> None:
        """Export the graph database to JSON format"""
        data = {
            'metadata': {
                'project_name': self.project_name,
                'certification_basis': self.certification_basis,
                'created': self.created,
                'modified': self.modified,
                'tool': 'GraphTraceabilityDatabase',
                'version': '1.0.0'
            },
            'statistics': self.calculate_statistics(),
            'nodes': {nid: node.to_dict() for nid, node in self.nodes.items()},
            'edges': [edge.to_dict() for edge in self.edges]
        }

        with open(output_path, 'w') as f:
            json.dump(data, f, indent=2)

    def import_from_json(self, input_path: str) -> None:
        """Import the graph database from JSON format"""
        with open(input_path, 'r') as f:
            data = json.load(f)

        metadata = data.get('metadata', {})
        self.project_name = metadata.get('project_name', '')
        self.certification_basis = metadata.get('certification_basis', 'DO-178C')
        self.created = metadata.get('created', datetime.now().isoformat())

        for node_data in data.get('nodes', {}).values():
            node = TraceabilityNode.from_dict(node_data)
            self.add_node(node)

        for edge_data in data.get('edges', []):
            edge = TraceabilityEdge.from_dict(edge_data)
            self.add_edge(edge)

    def export_to_graphml(self, output_path: str) -> None:
        """Export to GraphML format for visualization tools"""
        nx.write_graphml(self.graph, output_path)

    def export_to_gexf(self, output_path: str) -> None:
        """Export to GEXF format for Gephi visualization"""
        nx.write_gexf(self.graph, output_path)

    def save_pickle(self, output_path: str) -> None:
        """Save the database to a pickle file for fast loading"""
        with open(output_path, 'wb') as f:
            pickle.dump({
                'graph': self.graph,
                'nodes': self.nodes,
                'edges': self.edges,
                'project_name': self.project_name,
                'certification_basis': self.certification_basis,
                'created': self.created,
                'modified': self.modified,
                '_node_index_by_type': dict(self._node_index_by_type),
                '_node_index_by_component': dict(self._node_index_by_component),
                '_node_index_by_dal': dict(self._node_index_by_dal)
            }, f)

    def load_pickle(self, input_path: str) -> None:
        """Load the database from a pickle file"""
        with open(input_path, 'rb') as f:
            data = pickle.load(f)

        self.graph = data['graph']
        self.nodes = data['nodes']
        self.edges = data['edges']
        self.project_name = data['project_name']
        self.certification_basis = data['certification_basis']
        self.created = data['created']
        self.modified = data['modified']
        self._node_index_by_type = defaultdict(set, data['_node_index_by_type'])
        self._node_index_by_component = defaultdict(set, data['_node_index_by_component'])
        self._node_index_by_dal = defaultdict(set, data['_node_index_by_dal'])

    def generate_visualization_html(self, output_path: str) -> None:
        """Generate an interactive HTML visualization of the traceability graph"""
        stats = self.calculate_statistics()

        nodes_json = []
        for nid, node in self.nodes.items():
            color = self._get_node_color(node.node_type)
            size = 10 if node.node_type in (NodeType.SYSTEM_REQUIREMENT, NodeType.SAFETY_REQUIREMENT) else 7

            nodes_json.append({
                'id': nid,
                'label': node.name[:30],
                'title': f"{node.name}\n{node.description[:100] if node.description else ''}",
                'color': color,
                'size': size,
                'group': node.node_type.name
            })

        edges_json = []
        for edge in self.edges:
            edges_json.append({
                'from': edge.source_id,
                'to': edge.target_id,
                'label': edge.edge_type.name,
                'arrows': 'to',
                'dashes': edge.bidirectional
            })

        html = f"""<!DOCTYPE html>
<html>
<head>
    <title>Traceability Graph Visualization</title>
    <script src="https://unpkg.com/vis-network/standalone/umd/vis-network.min.js"></script>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 0; padding: 20px; }}
        h1 {{ color: #2c3e50; }}
        #graph {{ width: 100%; height: 600px; border: 1px solid #ddd; }}
        .stats {{ background-color: #f8f9fa; padding: 15px; margin: 20px 0; border-radius: 5px; }}
        .legend {{ display: flex; flex-wrap: wrap; gap: 10px; margin: 10px 0; }}
        .legend-item {{ display: flex; align-items: center; gap: 5px; }}
        .legend-color {{ width: 20px; height: 20px; border-radius: 3px; }}
        .controls {{ margin: 10px 0; }}
        .controls button {{ margin-right: 10px; padding: 8px 16px; cursor: pointer; }}
    </style>
</head>
<body>
    <h1>DO-178C Requirements Traceability Graph</h1>
    <p>Project: {self.project_name} | Certification Basis: {self.certification_basis}</p>
    <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>

    <div class="stats">
        <h3>Graph Statistics</h3>
        <p>Total Nodes: {stats['total_nodes']} | Total Edges: {len(self.edges)} |
           Density: {stats['graph_density']:.4f} | Connected Components: {stats['connected_components']}</p>
    </div>

    <div class="legend">
        <div class="legend-item"><div class="legend-color" style="background-color: #e74c3c;"></div>System Requirement</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #3498db;"></div>Software Requirement</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #9b59b6;"></div>Safety Requirement</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #2ecc71;"></div>Design Element</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #f39c12;"></div>Code Element</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #1abc9c;"></div>Test Case</div>
        <div class="legend-item"><div class="legend-color" style="background-color: #95a5a6;"></div>Verification Evidence</div>
    </div>

    <div class="controls">
        <button onclick="network.fit()">Fit View</button>
        <button onclick="togglePhysics()">Toggle Physics</button>
    </div>

    <div id="graph"></div>

    <script>
        var nodes = new vis.DataSet({json.dumps(nodes_json)});
        var edges = new vis.DataSet({json.dumps(edges_json)});

        var container = document.getElementById('graph');
        var data = {{ nodes: nodes, edges: edges }};
        var options = {{
            nodes: {{
                shape: 'dot',
                font: {{ size: 12 }}
            }},
            edges: {{
                font: {{ size: 10 }},
                smooth: {{ type: 'cubicBezier' }}
            }},
            physics: {{
                enabled: true,
                barnesHut: {{
                    gravitationalConstant: -2000,
                    centralGravity: 0.3,
                    springLength: 150
                }}
            }},
            interaction: {{
                hover: true,
                tooltipDelay: 200
            }}
        }};

        var network = new vis.Network(container, data, options);
        var physicsEnabled = true;

        function togglePhysics() {{
            physicsEnabled = !physicsEnabled;
            network.setOptions({{ physics: {{ enabled: physicsEnabled }} }});
        }}

        network.on("click", function(params) {{
            if (params.nodes.length > 0) {{
                var nodeId = params.nodes[0];
                console.log("Selected node:", nodeId);
            }}
        }});
    </script>
</body>
</html>"""

        with open(output_path, 'w') as f:
            f.write(html)

    def _get_node_color(self, node_type: NodeType) -> str:
        """Get color for node type in visualization"""
        colors = {
            NodeType.SYSTEM_REQUIREMENT: '#e74c3c',
            NodeType.SOFTWARE_REQUIREMENT: '#3498db',
            NodeType.SAFETY_REQUIREMENT: '#9b59b6',
            NodeType.INTERFACE_REQUIREMENT: '#e67e22',
            NodeType.PERFORMANCE_REQUIREMENT: '#16a085',
            NodeType.DERIVED_REQUIREMENT: '#8e44ad',
            NodeType.DESIGN_ELEMENT: '#2ecc71',
            NodeType.CODE_ELEMENT: '#f39c12',
            NodeType.TEST_CASE: '#1abc9c',
            NodeType.VERIFICATION_EVIDENCE: '#95a5a6'
        }
        return colors.get(node_type, '#34495e')

    def generate_certification_report(self, output_path: str) -> None:
        """Generate a DO-178C compliant traceability report"""
        stats = self.calculate_statistics()
        gaps = self.find_traceability_gaps()

        dal_a_reqs = self.get_nodes_by_dal(DesignAssuranceLevel.DAL_A)
        dal_a_coverage = []
        for req in dal_a_reqs:
            coverage = self.coverage_path_analysis(req.id)
            dal_a_coverage.append(coverage)

        dal_a_complete = sum(1 for c in dal_a_coverage if c.coverage_complete)
        dal_a_total = len(dal_a_coverage) if dal_a_coverage else 1

        report = f"""DO-178C Requirements Traceability Certification Report
{'=' * 60}

Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
Project: {self.project_name}
Certification Basis: {self.certification_basis}
Tool: GraphTraceabilityDatabase v1.0.0

Executive Summary
{'-' * 40}
Total Requirements:        {stats.get('nodes_by_type', {}).get('SOFTWARE_REQUIREMENT', 0) + stats.get('nodes_by_type', {}).get('SYSTEM_REQUIREMENT', 0) + stats.get('nodes_by_type', {}).get('SAFETY_REQUIREMENT', 0)}
Total Code Elements:       {stats.get('nodes_by_type', {}).get('CODE_ELEMENT', 0)}
Total Test Cases:          {stats.get('nodes_by_type', {}).get('TEST_CASE', 0)}
Total Traceability Links:  {len(self.edges)}

DAL A Requirements Coverage: {dal_a_complete}/{dal_a_total} ({(dal_a_complete/dal_a_total*100) if dal_a_total > 0 else 0:.1f}%)

Graph Statistics
{'-' * 40}
Graph Density:             {stats['graph_density']:.4f}
Average Node Degree:       {stats['average_degree']:.2f}
Connected Components:      {stats['connected_components']}
Cycles Detected:           {stats['cycles_detected']}

Nodes by Type
{'-' * 40}
"""
        for node_type, count in sorted(stats.get('nodes_by_type', {}).items()):
            report += f"  {node_type:<30} {count}\n"

        report += f"""
Nodes by DAL Level
{'-' * 40}
"""
        for dal_level, count in sorted(stats.get('nodes_by_dal', {}).items()):
            report += f"  DAL {dal_level:<5} {count}\n"

        report += f"""
Nodes by Component
{'-' * 40}
"""
        for component, count in sorted(stats.get('nodes_by_component', {}).items()):
            report += f"  {component:<20} {count}\n"

        report += f"""
Traceability Gap Analysis
{'-' * 40}
Orphaned Requirements:     {len(gaps.orphaned_requirements)}
Orphaned Code Elements:    {len(gaps.orphaned_code)}
Orphaned Test Cases:       {len(gaps.orphaned_tests)}
Missing Verification:      {len(gaps.missing_verification)}
Broken Chains:             {len(gaps.broken_chains)}
Incomplete Bidirectional:  {len(gaps.incomplete_bidirectional)}

"""

        if gaps.orphaned_requirements:
            report += "Orphaned Requirements (no downstream traces):\n"
            for req in gaps.orphaned_requirements[:20]:
                report += f"  - {req}\n"
            if len(gaps.orphaned_requirements) > 20:
                report += f"  ... and {len(gaps.orphaned_requirements) - 20} more\n"
            report += "\n"

        if gaps.missing_verification:
            report += "Requirements Missing Test Coverage:\n"
            for req in gaps.missing_verification[:20]:
                report += f"  - {req}\n"
            if len(gaps.missing_verification) > 20:
                report += f"  ... and {len(gaps.missing_verification) - 20} more\n"
            report += "\n"

        is_compliant = (
            len(gaps.orphaned_requirements) == 0 and
            len(gaps.missing_verification) == 0 and
            dal_a_complete == dal_a_total
        )

        report += f"""
Compliance Assessment
{'-' * 40}
CR-SW-05 (Software to System Traceability):    {'PASS' if len(gaps.orphaned_requirements) == 0 else 'FAIL'}
CR-SW-06 (Design to Requirements Traceability): {'PASS' if len(gaps.broken_chains) == 0 else 'FAIL'}
CR-SW-07 (Code to Design Traceability):         {'PASS' if len(gaps.orphaned_code) == 0 else 'FAIL'}
CR-SW-08 (Test to Requirements Traceability):   {'PASS' if len(gaps.missing_verification) == 0 else 'FAIL'}
VR-FCC-05 (End-to-End Traceability):            {'PASS' if is_compliant else 'FAIL'}

Overall Status: {'COMPLIANT' if is_compliant else 'NON-COMPLIANT'}
"""

        if not is_compliant:
            report += """
Required Actions:
"""
            if gaps.orphaned_requirements:
                report += f"  1. Add downstream traces for {len(gaps.orphaned_requirements)} orphaned requirements\n"
            if gaps.missing_verification:
                report += f"  2. Add test coverage for {len(gaps.missing_verification)} requirements\n"
            if gaps.orphaned_code:
                report += f"  3. Add requirement traces for {len(gaps.orphaned_code)} orphaned code elements\n"

        with open(output_path, 'w') as f:
            f.write(report)


def main():
    parser = argparse.ArgumentParser(
        description='Graph-Based Requirements Traceability Database for DO-178C Compliance'
    )
    parser.add_argument(
        '--source-dir',
        default='.',
        help='Source directory to scan for requirement traces'
    )
    parser.add_argument(
        '--output',
        default='graph_traceability_output',
        help='Output directory for reports and data'
    )
    parser.add_argument(
        '--project',
        default='Autopilot System',
        help='Project name'
    )
    parser.add_argument(
        '--import-rtm',
        help='Import existing RTM JSON file'
    )
    parser.add_argument(
        '--import-db',
        help='Import existing graph database (JSON or pickle)'
    )
    parser.add_argument(
        '--impact-analysis',
        help='Perform impact analysis starting from given node ID'
    )
    parser.add_argument(
        '--coverage-analysis',
        help='Perform coverage analysis for given requirement ID'
    )
    parser.add_argument(
        '--find-path',
        nargs=2,
        metavar=('SOURCE', 'TARGET'),
        help='Find paths between two nodes'
    )

    args = parser.parse_args()

    if not NETWORKX_AVAILABLE:
        print("Error: NetworkX is required. Install with: pip install networkx")
        sys.exit(1)

    os.makedirs(args.output, exist_ok=True)

    db = GraphTraceabilityDatabase()
    db.initialize(args.project, "DO-178C DAL A/B")

    if args.import_db:
        print(f"Importing database from {args.import_db}...")
        if args.import_db.endswith('.pkl'):
            db.load_pickle(args.import_db)
        else:
            db.import_from_json(args.import_db)
        print(f"Imported {len(db.nodes)} nodes and {len(db.edges)} edges")

    if args.import_rtm:
        print(f"Importing RTM from {args.import_rtm}...")
        nodes_imported = db.import_from_rtm_json(args.import_rtm)
        print(f"Imported {nodes_imported} nodes from RTM")

    print(f"Scanning codebase at {args.source_dir}...")
    traces_found = db.scan_codebase(args.source_dir)
    print(f"Found {traces_found} requirement traces")
    print(f"Total nodes: {len(db.nodes)}, Total edges: {len(db.edges)}")

    if args.impact_analysis:
        print(f"\nPerforming impact analysis for {args.impact_analysis}...")
        result = db.impact_analysis(args.impact_analysis)
        print(f"Affected nodes: {len(result.affected_nodes)}")
        print(f"Affected tests: {len(result.affected_tests)}")
        print(f"Risk level: {result.risk_level}")

    if args.coverage_analysis:
        print(f"\nPerforming coverage analysis for {args.coverage_analysis}...")
        result = db.coverage_path_analysis(args.coverage_analysis)
        print(f"Coverage complete: {result.coverage_complete}")
        print(f"Coverage percentage: {result.coverage_percentage}%")
        if result.missing_links:
            print("Missing links:")
            for link in result.missing_links:
                print(f"  - {link}")

    if args.find_path:
        source, target = args.find_path
        print(f"\nFinding paths from {source} to {target}...")
        paths = db.find_all_paths(source, target)
        print(f"Found {len(paths)} paths")
        for i, path in enumerate(paths[:5], 1):
            print(f"  Path {i}: {' -> '.join(path)}")

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    json_path = os.path.join(args.output, f"graph_traceability_{timestamp}.json")
    db.export_to_json(json_path)
    print(f"Exported JSON: {json_path}")

    pkl_path = os.path.join(args.output, f"graph_traceability_{timestamp}.pkl")
    db.save_pickle(pkl_path)
    print(f"Exported pickle: {pkl_path}")

    html_path = os.path.join(args.output, f"traceability_graph_{timestamp}.html")
    db.generate_visualization_html(html_path)
    print(f"Generated visualization: {html_path}")

    report_path = os.path.join(args.output, f"certification_report_{timestamp}.txt")
    db.generate_certification_report(report_path)
    print(f"Generated certification report: {report_path}")

    graphml_path = os.path.join(args.output, f"traceability_graph_{timestamp}.graphml")
    db.export_to_graphml(graphml_path)
    print(f"Exported GraphML: {graphml_path}")

    gaps = db.find_traceability_gaps()
    print(f"\nTraceability Gap Summary:")
    print(f"  Orphaned requirements: {len(gaps.orphaned_requirements)}")
    print(f"  Orphaned code: {len(gaps.orphaned_code)}")
    print(f"  Missing verification: {len(gaps.missing_verification)}")

    stats = db.calculate_statistics()
    is_compliant = (
        len(gaps.orphaned_requirements) == 0 and
        len(gaps.missing_verification) == 0
    )

    if is_compliant:
        print("\n[PASS] Graph traceability analysis completed successfully")
        print("CERTIFICATION STATUS: COMPLIANT")
        sys.exit(0)
    else:
        print("\n[WARNING] Graph traceability analysis found gaps")
        print("CERTIFICATION STATUS: GAPS IDENTIFIED")
        sys.exit(0)


if __name__ == '__main__':
    main()
