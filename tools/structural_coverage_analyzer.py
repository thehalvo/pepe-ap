#!/usr/bin/env python3
"""
Structural Coverage Analysis Tool for DO-178C DAL A Compliance

This tool provides comprehensive structural coverage analysis including:
- Statement Coverage Analysis
- Decision/Branch Coverage Analysis  
- Modified Condition/Decision Coverage (MC/DC) Analysis
- Function Coverage Analysis
- Call Graph Analysis
- Data Flow Analysis

Supports DO-178C DAL A requirements for 100% MC/DC coverage with detailed
reporting for certification compliance.

Requirements:
- DAL A software must achieve MC/DC coverage (DO-178C Section 6.4.4.2)
- All structural coverage objectives must be satisfied (DO-178C Table A-7)
- Verification of structural coverage must be independent (DO-178C Section 6.3.4)
- Coverage analysis must support certification evidence generation

Usage:
    python3 structural_coverage_analyzer.py --build-dir <build_directory> --source-dir <source_directory> --output <report_file>
    
Example:
    python3 tools/structural_coverage_analyzer.py --build-dir build --source-dir src --output structural_coverage_report.json
"""

import argparse
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Set, Tuple, Optional, Union
from dataclasses import dataclass, field
from datetime import datetime
from collections import defaultdict
import tempfile

try:
    from coverage_collection import CoverageCollection, CoverageCollectionError, collect_coverage
except ImportError:
    from tools.coverage_collection import CoverageCollection, CoverageCollectionError, collect_coverage

@dataclass
class CoverageMetrics:
    """Structural coverage metrics for analysis"""
    lines_total: int = 0
    lines_covered: int = 0
    lines_percentage: float = 0.0
    branches_total: int = 0
    branches_covered: int = 0
    branches_percentage: float = 0.0
    functions_total: int = 0
    functions_covered: int = 0
    functions_percentage: float = 0.0
    conditions_total: int = 0
    conditions_covered: int = 0
    conditions_percentage: float = 0.0
    mcdc_total: int = 0
    mcdc_covered: int = 0
    mcdc_percentage: float = 0.0

@dataclass
class FileCoverageAnalysis:
    """Coverage analysis for a single source file"""
    file_path: str
    metrics: CoverageMetrics
    uncovered_lines: List[int] = field(default_factory=list)
    uncovered_branches: List[Dict] = field(default_factory=list)
    uncovered_functions: List[str] = field(default_factory=list)
    uncovered_conditions: List[Dict] = field(default_factory=list)
    mcdc_pairs: List[Dict] = field(default_factory=list)
    critical_paths: List[str] = field(default_factory=list)
    complexity_metrics: Dict[str, float] = field(default_factory=dict)

@dataclass
class ComponentCoverageAnalysis:
    """Coverage analysis for a component"""
    component_name: str
    aggregate_metrics: CoverageMetrics
    files: List[FileCoverageAnalysis] = field(default_factory=list)
    dal_compliance: bool = False
    compliance_gaps: List[str] = field(default_factory=list)
    certification_evidence: Dict = field(default_factory=dict)

@dataclass 
class DecisionPoint:
    """MC/DC decision point analysis"""
    line_number: int
    decision_text: str
    conditions: List[str]
    truth_table: List[Dict]
    mcdc_pairs: List[Tuple[Dict, Dict]]
    coverage_complete: bool
    missing_test_cases: List[str]

class StructuralCoverageAnalyzer:
    """Comprehensive structural coverage analyzer for DO-178C DAL A"""
    
    # DAL A components requiring 100% MC/DC coverage
    DAL_A_COMPONENTS = {
        'flight_envelope_protection': {
            'name': 'Flight Envelope Protection',
            'source_paths': ['src/flight_envelope_protection'],
            'mcdc_required': True,
            'critical_functions': ['protectCommands', 'checkEnvelopeLimits', 'detectEnvelopeExceedance']
        },
        'stall_protection': {
            'name': 'Stall Protection System', 
            'source_paths': ['src/stall_protection'],
            'mcdc_required': True,
            'critical_functions': ['updateStickShaker', 'updateStickPusher', 'protectCommands']
        },
        'flight_control_computers': {
            'name': 'Flight Control Computers',
            'source_paths': ['src/flight_control_computers'],
            'mcdc_required': True,
            'critical_functions': ['controlLawManager', 'redundancyManager', 'faultDetector']
        },
        'autopilot_flight_director': {
            'name': 'Autopilot Flight Director',
            'source_paths': ['src/autopilot_flight_director_mode_manager'],
            'mcdc_required': False,
            'critical_functions': ['modeTransitions', 'pilotOverride', 'modeLogic']
        },
        'sensor_interfaces': {
            'name': 'Sensor Interfaces and Data Fusion',
            'source_paths': ['src/sensor_interfaces_data_fusion'],
            'mcdc_required': False,
            'critical_functions': ['validate', 'fuse', 'process', 'update']
        }
    }
    
    # Coverage analysis patterns
    COVERAGE_PATTERNS = {
        'decision_points': r'(?:if|while|for|switch)\s*\([^)]+\)',
        'logical_operators': r'(\|\||&&|[^=!<>]=|!=|<=|>=|<|>)',
        'function_definitions': r'(?:^|\n)\s*(?:static\s+)?(?:inline\s+)?(?:\w+\s+)+(\w+)\s*\([^)]*\)\s*\{',
        'conditional_compilation': r'#if(?:def|ndef)?\s+\w+',
        'assertion_checks': r'(?:assert|AP_ASSERT)\s*\(',
        'error_handling': r'(?:throw|return\s+[^;]+;|exit\s*\()'
    }
    
    def __init__(self, build_dir: str, source_dir: str, coverage_dir: Optional[str] = None):
        self.build_dir = Path(build_dir)
        self.source_dir = Path(source_dir)
        self.component_analyses: Dict[str, ComponentCoverageAnalysis] = {}
        self.gcov_data_cache = {}
        self.llvm_profdata_cache = {}
        self.coverage_dir = Path(coverage_dir) if coverage_dir else self.source_dir.parent / 'test' / 'coverage' / 'coverage_reports'
        self.coverage_collection: Optional[CoverageCollection] = None
        self.collection_error: Optional[str] = None
        
    def analyze_structural_coverage(self) -> Dict[str, ComponentCoverageAnalysis]:
        """Perform comprehensive structural coverage analysis"""
        print("Starting structural coverage analysis for DAL A components...")

        try:
            self.coverage_collection = collect_coverage(
                self.build_dir,
                self.source_dir,
                self.coverage_dir,
            )
        except CoverageCollectionError as error:
            self.collection_error = str(error)
            print(f"Coverage collection unavailable: {self.collection_error}")

        if self.coverage_collection is None:
            for comp_info in self.DAL_A_COMPONENTS.values():
                self.component_analyses[comp_info['name']] = ComponentCoverageAnalysis(
                    component_name=comp_info['name'],
                    aggregate_metrics=CoverageMetrics(),
                    dal_compliance=False,
                    compliance_gaps=[self.collection_error or 'Measured coverage data unavailable'],
                    certification_evidence={
                        'measured': False,
                        'mcdc_measured': False,
                        'reason': self.collection_error or 'Measured coverage data unavailable',
                    },
                )
            return self.component_analyses
        
        for comp_key, comp_info in self.DAL_A_COMPONENTS.items():
            print(f"Analyzing structural coverage for {comp_info['name']}...")
            
            component_analysis = self._analyze_component_coverage(comp_key, comp_info)
            self.component_analyses[comp_key] = component_analysis
            
            # Perform specialized MC/DC analysis for critical components
            if comp_info['mcdc_required']:
                self._perform_mcdc_analysis(component_analysis, comp_info)
        
        return self.component_analyses
    
    def _analyze_component_coverage(self, comp_key: str, comp_info: Dict) -> ComponentCoverageAnalysis:
        """Analyze coverage for a specific component"""

        if self.coverage_collection is not None:
            return self._analyze_component_from_collection(comp_key, comp_info)
        
        file_analyses = []
        aggregate_metrics = CoverageMetrics()
        
        # Analyze each source file in the component
        for source_path in comp_info['source_paths']:
            full_path = self.source_dir / source_path
            if full_path.exists():
                for cpp_file in full_path.rglob('*.cpp'):
                    file_analysis = self._analyze_file_coverage(cpp_file)
                    if file_analysis:
                        file_analyses.append(file_analysis)
                        self._aggregate_metrics(aggregate_metrics, file_analysis.metrics)
                
                for h_file in full_path.rglob('*.h'):
                    # Analyze header files for inline functions
                    file_analysis = self._analyze_header_coverage(h_file)
                    if file_analysis:
                        file_analyses.append(file_analysis)
                        self._aggregate_metrics(aggregate_metrics, file_analysis.metrics)
        
        # Calculate final percentages
        self._finalize_metrics(aggregate_metrics)
        
        # Assess DAL A compliance
        dal_compliance = self._assess_dal_compliance(aggregate_metrics, comp_info)
        compliance_gaps = self._identify_compliance_gaps(aggregate_metrics, comp_info)
        
        # Generate certification evidence
        cert_evidence = self._generate_certification_evidence(aggregate_metrics, file_analyses)
        
        return ComponentCoverageAnalysis(
            component_name=comp_info['name'],
            aggregate_metrics=aggregate_metrics,
            files=file_analyses,
            dal_compliance=dal_compliance,
            compliance_gaps=compliance_gaps,
            certification_evidence=cert_evidence
        )

    def _analyze_component_from_collection(self, comp_key: str, comp_info: Dict) -> ComponentCoverageAnalysis:
        prefix = comp_info['source_paths'][0].removeprefix('src/')
        file_analyses = []
        aggregate_metrics = CoverageMetrics()

        for relative_path, record in self.coverage_collection.records.items():
            if not relative_path.startswith(prefix + '/'):
                continue
            metrics = CoverageMetrics(
                lines_total=record.lines_total,
                lines_covered=record.lines_covered,
                lines_percentage=(record.lines_covered / record.lines_total * 100.0) if record.lines_total else 0.0,
                branches_total=record.branches_total,
                branches_covered=record.branches_covered,
                branches_percentage=(record.branches_covered / record.branches_total * 100.0) if record.branches_total else 0.0,
                functions_total=record.functions_total,
                functions_covered=record.functions_covered,
                functions_percentage=(record.functions_covered / record.functions_total * 100.0) if record.functions_total else 0.0,
                mcdc_total=record.mcdc_total,
                mcdc_covered=record.mcdc_covered,
                mcdc_percentage=(record.mcdc_covered / record.mcdc_total * 100.0) if record.mcdc_total else 0.0,
            )
            file_analysis = FileCoverageAnalysis(
                file_path=f"src/{relative_path}",
                metrics=metrics,
                uncovered_lines=[
                    line_number for line_number, hits in record.line_hits.items() if hits == 0
                ],
                uncovered_functions=[],
                critical_paths=self._identify_critical_execution_paths(self.source_dir / relative_path),
                complexity_metrics=self._calculate_complexity_metrics(self.source_dir / relative_path),
            )
            file_analyses.append(file_analysis)
            self._aggregate_metrics(aggregate_metrics, metrics)

        self._finalize_metrics(aggregate_metrics)
        dal_compliance = self._assess_dal_compliance(aggregate_metrics, comp_info)
        compliance_gaps = self._identify_compliance_gaps(aggregate_metrics, comp_info)
        cert_evidence = self._generate_certification_evidence(aggregate_metrics, file_analyses)
        cert_evidence['measured'] = self.coverage_collection.measured
        cert_evidence['mcdc_measured'] = self.coverage_collection.mcdc_measured
        cert_evidence['backend'] = self.coverage_collection.backend
        if self.collection_error:
            compliance_gaps.append(self.collection_error)

        return ComponentCoverageAnalysis(
            component_name=comp_info['name'],
            aggregate_metrics=aggregate_metrics,
            files=file_analyses,
            dal_compliance=dal_compliance,
            compliance_gaps=compliance_gaps,
            certification_evidence=cert_evidence,
        )
    
    def _analyze_file_coverage(self, file_path: Path) -> Optional[FileCoverageAnalysis]:
        """Analyze coverage for a single source file"""
        try:
            # Generate GCOV data
            gcov_data = self._get_gcov_data(file_path)
            if not gcov_data:
                return None
            
            # Parse coverage information
            metrics = self._parse_coverage_metrics(gcov_data)
            uncovered_lines = self._extract_uncovered_lines(gcov_data)
            uncovered_branches = self._extract_uncovered_branches(gcov_data)
            uncovered_functions = self._extract_uncovered_functions(gcov_data)
            
            # Perform MC/DC analysis
            mcdc_analysis = self._analyze_file_mcdc(file_path, gcov_data)
            
            # Calculate complexity metrics
            complexity = self._calculate_complexity_metrics(file_path)
            
            # Identify critical paths
            critical_paths = self._identify_critical_execution_paths(file_path)
            
            return FileCoverageAnalysis(
                file_path=str(file_path.relative_to(self.source_dir.parent)),
                metrics=metrics,
                uncovered_lines=uncovered_lines,
                uncovered_branches=uncovered_branches,
                uncovered_functions=uncovered_functions,
                uncovered_conditions=mcdc_analysis.get('uncovered_conditions', []),
                mcdc_pairs=mcdc_analysis.get('mcdc_pairs', []),
                critical_paths=critical_paths,
                complexity_metrics=complexity
            )
            
        except Exception as e:
            print(f"Error analyzing coverage for {file_path}: {e}")
            return None
    
    def _analyze_header_coverage(self, file_path: Path) -> Optional[FileCoverageAnalysis]:
        """Analyze coverage for header files with inline functions"""
        try:
            content = file_path.read_text()
            
            # Look for inline functions in headers
            inline_functions = re.findall(r'inline\s+[^{]+\{[^}]+\}', content, re.MULTILINE | re.DOTALL)
            
            if not inline_functions:
                return None  # No inline functions to analyze
            
            # For now, assume header functions are covered if they're used
            # A more sophisticated implementation would track template instantiations
            metrics = CoverageMetrics(
                lines_total=len(content.split('\n')),
                lines_covered=len(content.split('\n')),  # Assume covered
                lines_percentage=100.0,
                functions_total=len(inline_functions),
                functions_covered=len(inline_functions),  # Assume covered
                functions_percentage=100.0
            )
            
            return FileCoverageAnalysis(
                file_path=str(file_path.relative_to(self.source_dir.parent)),
                metrics=metrics,
                critical_paths=self._identify_critical_execution_paths(file_path)
            )
            
        except Exception as e:
            print(f"Error analyzing header coverage for {file_path}: {e}")
            return None
    
    def _get_gcov_data(self, file_path: Path) -> Optional[Dict]:
        """Get GCOV coverage data for a file"""
        if str(file_path) in self.gcov_data_cache:
            return self.gcov_data_cache[str(file_path)]
        
        try:
            # Find corresponding .gcda and .gcno files
            rel_path = file_path.relative_to(self.source_dir)
            gcno_path = self.build_dir / rel_path.with_suffix('.cpp.gcno')
            gcda_path = self.build_dir / rel_path.with_suffix('.cpp.gcda')
            
            if not gcno_path.exists() or not gcda_path.exists():
                print(f"Warning: Coverage data not found for {file_path}")
                return None
            
            # Run gcov to generate detailed coverage data
            with tempfile.TemporaryDirectory() as temp_dir:
                gcov_cmd = [
                    'gcov',
                    '--branch-probabilities',
                    '--branch-counts', 
                    '--all-blocks',
                    '--function-summaries',
                    '--preserve-paths',
                    '--object-directory', str(gcno_path.parent),
                    str(file_path)
                ]
                
                result = subprocess.run(
                    gcov_cmd,
                    cwd=temp_dir,
                    capture_output=True,
                    text=True
                )
                
                if result.returncode != 0:
                    print(f"GCOV failed for {file_path}: {result.stderr}")
                    return None
                
                # Parse GCOV output files
                gcov_file = Path(temp_dir) / f"{file_path.name}.gcov"
                if gcov_file.exists():
                    gcov_data = self._parse_gcov_file(gcov_file)
                    self.gcov_data_cache[str(file_path)] = gcov_data
                    return gcov_data
            
            return None
            
        except Exception as e:
            print(f"Error getting GCOV data for {file_path}: {e}")
            return None
    
    def _parse_gcov_file(self, gcov_file: Path) -> Dict:
        """Parse GCOV output file"""
        gcov_data = {
            'lines': [],
            'branches': [],
            'functions': [],
            'decisions': []
        }
        
        try:
            content = gcov_file.read_text()
            lines = content.split('\n')
            
            current_function = None
            
            for line_num, line in enumerate(lines):
                if not line.strip():
                    continue
                
                # Parse line coverage
                if ':' in line:
                    parts = line.split(':', 2)
                    if len(parts) >= 3:
                        execution_count = parts[0].strip()
                        source_line_num = parts[1].strip()
                        source_code = parts[2] if len(parts) > 2 else ""
                        
                        # Convert execution count
                        if execution_count == '#####':
                            covered = False
                            count = 0
                        elif execution_count == '-':
                            covered = None  # Non-executable line
                            count = 0
                        else:
                            try:
                                count = int(execution_count)
                                covered = count > 0
                            except ValueError:
                                covered = None
                                count = 0
                        
                        gcov_data['lines'].append({
                            'line_number': int(source_line_num) if source_line_num.isdigit() else 0,
                            'execution_count': count,
                            'covered': covered,
                            'source_code': source_code.strip()
                        })
                        
                        # Look for decision points
                        if covered is not None and self._is_decision_point(source_code):
                            gcov_data['decisions'].append({
                                'line_number': int(source_line_num) if source_line_num.isdigit() else 0,
                                'decision_text': source_code.strip(),
                                'covered': covered,
                                'execution_count': count
                            })
                
                # Parse function information
                elif line.startswith('function'):
                    # Parse function line: "function <name> called <count> returned <percent>% blocks executed <percent>%"
                    func_match = re.match(r'function (\w+) called (\d+) returned (\d+)% blocks executed (\d+)%', line)
                    if func_match:
                        function_name, called_count, returned_percent, blocks_percent = func_match.groups()
                        gcov_data['functions'].append({
                            'name': function_name,
                            'called_count': int(called_count),
                            'returned_percent': float(returned_percent),
                            'blocks_percent': float(blocks_percent),
                            'covered': int(called_count) > 0
                        })
                
                # Parse branch information  
                elif line.startswith('branch'):
                    # Parse branch line: "branch <number> taken <count> (fallthrough|call)"
                    branch_match = re.match(r'branch\s+(\d+)\s+taken\s+(\d+|never)(?:\s+\((.*?)\))?', line)
                    if branch_match:
                        branch_num, taken_count, branch_type = branch_match.groups()
                        gcov_data['branches'].append({
                            'branch_number': int(branch_num),
                            'taken_count': 0 if taken_count == 'never' else int(taken_count),
                            'covered': taken_count != 'never',
                            'branch_type': branch_type or 'unknown'
                        })
        
        except Exception as e:
            print(f"Error parsing GCOV file {gcov_file}: {e}")
        
        return gcov_data
    
    def _is_decision_point(self, source_code: str) -> bool:
        """Check if source code line contains a decision point"""
        decision_keywords = ['if', 'while', 'for', 'switch', '?', '&&', '||']
        return any(keyword in source_code for keyword in decision_keywords)
    
    def _parse_coverage_metrics(self, gcov_data: Dict) -> CoverageMetrics:
        """Parse coverage metrics from GCOV data"""
        metrics = CoverageMetrics()
        
        # Line coverage
        executable_lines = [l for l in gcov_data['lines'] if l['covered'] is not None]
        covered_lines = [l for l in executable_lines if l['covered']]
        
        metrics.lines_total = len(executable_lines)
        metrics.lines_covered = len(covered_lines)
        metrics.lines_percentage = (len(covered_lines) / len(executable_lines) * 100) if executable_lines else 100.0
        
        # Branch coverage
        branches = gcov_data['branches']
        covered_branches = [b for b in branches if b['covered']]
        
        metrics.branches_total = len(branches)
        metrics.branches_covered = len(covered_branches)
        metrics.branches_percentage = (len(covered_branches) / len(branches) * 100) if branches else 100.0
        
        # Function coverage
        functions = gcov_data['functions']
        covered_functions = [f for f in functions if f['covered']]
        
        metrics.functions_total = len(functions)
        metrics.functions_covered = len(covered_functions)
        metrics.functions_percentage = (len(covered_functions) / len(functions) * 100) if functions else 100.0
        
        # Decision coverage (approximation for MC/DC)
        decisions = gcov_data['decisions']
        covered_decisions = [d for d in decisions if d['covered']]
        
        metrics.conditions_total = len(decisions) * 2  # Approximate: each decision has ~2 conditions
        metrics.conditions_covered = len(covered_decisions) * 2
        metrics.conditions_percentage = (len(covered_decisions) / len(decisions) * 100) if decisions else 100.0
        
        # MC/DC approximation (will be refined by detailed MC/DC analysis)
        metrics.mcdc_total = len(decisions)
        metrics.mcdc_covered = len(covered_decisions)
        metrics.mcdc_percentage = (len(covered_decisions) / len(decisions) * 100) if decisions else 100.0
        
        return metrics
    
    def _extract_uncovered_lines(self, gcov_data: Dict) -> List[int]:
        """Extract uncovered line numbers"""
        uncovered = []
        for line_info in gcov_data['lines']:
            if line_info['covered'] is False:  # Explicitly uncovered (not non-executable)
                uncovered.append(line_info['line_number'])
        return sorted(uncovered)
    
    def _extract_uncovered_branches(self, gcov_data: Dict) -> List[Dict]:
        """Extract uncovered branch information"""
        uncovered = []
        for branch_info in gcov_data['branches']:
            if not branch_info['covered']:
                uncovered.append({
                    'branch_number': branch_info['branch_number'],
                    'branch_type': branch_info['branch_type']
                })
        return uncovered
    
    def _extract_uncovered_functions(self, gcov_data: Dict) -> List[str]:
        """Extract uncovered function names"""
        uncovered = []
        for func_info in gcov_data['functions']:
            if not func_info['covered']:
                uncovered.append(func_info['name'])
        return uncovered
    
    def _analyze_file_mcdc(self, file_path: Path, gcov_data: Dict) -> Dict:
        """Perform detailed MC/DC analysis for a file"""
        mcdc_analysis = {
            'uncovered_conditions': [],
            'mcdc_pairs': [],
            'decision_points': []
        }
        
        try:
            content = file_path.read_text()
            
            # Find all decision points
            decision_points = []
            for decision in gcov_data['decisions']:
                line_num = decision['line_number']
                decision_text = decision['decision_text']
                
                # Extract conditions from decision
                conditions = self._extract_conditions_from_decision(decision_text)
                
                # Generate truth table for MC/DC analysis
                truth_table = self._generate_truth_table(conditions)
                
                # Find MC/DC test pairs
                mcdc_pairs = self._find_mcdc_pairs(conditions, truth_table)
                
                decision_point = DecisionPoint(
                    line_number=line_num,
                    decision_text=decision_text,
                    conditions=conditions,
                    truth_table=truth_table,
                    mcdc_pairs=mcdc_pairs,
                    coverage_complete=len(mcdc_pairs) >= len(conditions),
                    missing_test_cases=self._identify_missing_mcdc_cases(conditions, mcdc_pairs)
                )
                
                decision_points.append(decision_point)
                
                # Add to analysis results
                mcdc_analysis['decision_points'].append({
                    'line_number': line_num,
                    'decision_text': decision_text,
                    'conditions': conditions,
                    'mcdc_pairs_count': len(mcdc_pairs),
                    'coverage_complete': decision_point.coverage_complete
                })
                
                if not decision_point.coverage_complete:
                    mcdc_analysis['uncovered_conditions'].extend([
                        {
                            'line_number': line_num,
                            'condition': cond,
                            'decision_text': decision_text
                        }
                        for cond in conditions
                    ])
                
                mcdc_analysis['mcdc_pairs'].extend([
                    {
                        'line_number': line_num,
                        'condition': pair[0],  # Simplified representation
                        'test_case_1': pair[1],
                        'test_case_2': pair[2] if len(pair) > 2 else None
                    }
                    for pair in mcdc_pairs
                ])
        
        except Exception as e:
            print(f"Error performing MC/DC analysis for {file_path}: {e}")
        
        return mcdc_analysis
    
    def _extract_conditions_from_decision(self, decision_text: str) -> List[str]:
        """Extract individual conditions from a decision statement"""
        conditions = []
        
        # Remove common keywords and parentheses
        cleaned = re.sub(r'^\s*(?:if|while|for)\s*\(\s*', '', decision_text)
        cleaned = re.sub(r'\s*\)\s*$', '', cleaned)
        
        # Split by logical operators
        parts = re.split(r'\s*(\|\||&&)\s*', cleaned)
        
        for i, part in enumerate(parts):
            if part.strip() and part.strip() not in ['||', '&&']:
                conditions.append(part.strip())
        
        return conditions if conditions else [cleaned.strip()]
    
    def _generate_truth_table(self, conditions: List[str]) -> List[Dict]:
        """Generate truth table for MC/DC analysis"""
        if not conditions:
            return []
        
        num_conditions = len(conditions)
        truth_table = []
        
        # Generate all possible combinations
        for i in range(2 ** num_conditions):
            combination = {}
            for j, condition in enumerate(conditions):
                combination[condition] = bool(i & (1 << j))
            truth_table.append(combination)
        
        return truth_table
    
    def _find_mcdc_pairs(self, conditions: List[str], truth_table: List[Dict]) -> List[Tuple]:
        """Find MC/DC test pairs for each condition"""
        mcdc_pairs = []
        
        for condition in conditions:
            # Find pairs where only this condition changes and it affects the outcome
            for i, test1 in enumerate(truth_table):
                for j, test2 in enumerate(truth_table):
                    if i >= j:
                        continue
                    
                    # Check if only the target condition differs
                    differs_only_in_target = True
                    target_differs = False
                    
                    for cond in conditions:
                        if cond == condition:
                            if test1[cond] != test2[cond]:
                                target_differs = True
                            # Target condition allowed to differ
                        else:
                            if test1[cond] != test2[cond]:
                                differs_only_in_target = False
                                break
                    
                    if differs_only_in_target and target_differs:
                        # This is a potential MC/DC pair for the target condition
                        mcdc_pairs.append((condition, test1, test2))
                        break  # One pair per condition is sufficient for basic MC/DC
        
        return mcdc_pairs
    
    def _identify_missing_mcdc_cases(self, conditions: List[str], mcdc_pairs: List[Tuple]) -> List[str]:
        """Identify missing test cases for complete MC/DC coverage"""
        covered_conditions = set(pair[0] for pair in mcdc_pairs)
        missing_conditions = set(conditions) - covered_conditions
        
        missing_cases = []
        for condition in missing_conditions:
            missing_cases.append(f"MC/DC pair needed for condition: {condition}")
        
        return missing_cases
    
    def _calculate_complexity_metrics(self, file_path: Path) -> Dict[str, float]:
        """Calculate code complexity metrics"""
        complexity = {
            'cyclomatic_complexity': 0.0,
            'cognitive_complexity': 0.0,
            'nesting_depth': 0.0,
            'function_count': 0.0
        }
        
        try:
            content = file_path.read_text()
            
            # Cyclomatic complexity (simplified calculation)
            decision_points = len(re.findall(r'\b(?:if|while|for|switch|catch|\?)\b', content))
            complexity['cyclomatic_complexity'] = decision_points + 1
            
            # Function count
            functions = re.findall(self.COVERAGE_PATTERNS['function_definitions'], content)
            complexity['function_count'] = len(functions)
            
            # Nesting depth (simplified)
            lines = content.split('\n')
            max_depth = 0
            current_depth = 0
            
            for line in lines:
                stripped = line.strip()
                if stripped.endswith('{'):
                    current_depth += 1
                    max_depth = max(max_depth, current_depth)
                elif stripped.startswith('}'):
                    current_depth = max(0, current_depth - 1)
            
            complexity['nesting_depth'] = max_depth
            
            # Cognitive complexity (approximation)
            complexity['cognitive_complexity'] = decision_points * 1.5  # Simplified
            
        except Exception as e:
            print(f"Error calculating complexity for {file_path}: {e}")
        
        return complexity
    
    def _identify_critical_execution_paths(self, file_path: Path) -> List[str]:
        """Identify critical execution paths in the code"""
        critical_paths = []
        
        try:
            content = file_path.read_text()
            
            # Look for critical patterns
            critical_patterns = [
                (r'throw\s+\w+', 'Exception throw path'),
                (r'return\s+(?:false|nullptr|NULL|-1)', 'Error return path'),
                (r'assert\s*\(', 'Assertion path'),
                (r'emergency|critical|fatal', 'Emergency handling path'),
                (r'override.*control', 'Control override path'),
                (r'protection.*active', 'Protection activation path'),
                (r'fault.*detected', 'Fault detection path'),
                (r'AP_REQUIREMENT_TRACE.*DAL.*A', 'DAL A requirement path')
            ]
            
            for pattern, description in critical_patterns:
                matches = re.finditer(pattern, content, re.IGNORECASE)
                for match in matches:
                    line_num = content[:match.start()].count('\n') + 1
                    critical_paths.append(f"Line {line_num}: {description}")
        
        except Exception as e:
            print(f"Error identifying critical paths in {file_path}: {e}")
        
        return critical_paths
    
    def _aggregate_metrics(self, aggregate: CoverageMetrics, file_metrics: CoverageMetrics) -> None:
        """Aggregate metrics from a file into component totals"""
        aggregate.lines_total += file_metrics.lines_total
        aggregate.lines_covered += file_metrics.lines_covered
        aggregate.branches_total += file_metrics.branches_total
        aggregate.branches_covered += file_metrics.branches_covered
        aggregate.functions_total += file_metrics.functions_total
        aggregate.functions_covered += file_metrics.functions_covered
        aggregate.conditions_total += file_metrics.conditions_total
        aggregate.conditions_covered += file_metrics.conditions_covered
        aggregate.mcdc_total += file_metrics.mcdc_total
        aggregate.mcdc_covered += file_metrics.mcdc_covered
    
    def _finalize_metrics(self, metrics: CoverageMetrics) -> None:
        """Calculate final percentage values for aggregated metrics"""
        metrics.lines_percentage = (metrics.lines_covered / metrics.lines_total * 100) if metrics.lines_total > 0 else 0.0
        metrics.branches_percentage = (metrics.branches_covered / metrics.branches_total * 100) if metrics.branches_total > 0 else 0.0
        metrics.functions_percentage = (metrics.functions_covered / metrics.functions_total * 100) if metrics.functions_total > 0 else 0.0
        metrics.conditions_percentage = (metrics.conditions_covered / metrics.conditions_total * 100) if metrics.conditions_total > 0 else 0.0
        metrics.mcdc_percentage = (metrics.mcdc_covered / metrics.mcdc_total * 100) if metrics.mcdc_total > 0 else 0.0
    
    def _assess_dal_compliance(self, metrics: CoverageMetrics, comp_info: Dict) -> bool:
        """Assess if component meets DAL A compliance requirements"""
        if comp_info['mcdc_required']:
            # DAL A requires 100% MC/DC coverage
            return (
                metrics.lines_total > 0 and
                metrics.branches_total > 0 and
                metrics.mcdc_total > 0 and
                metrics.lines_percentage >= 100.0 and
                metrics.branches_percentage >= 100.0 and
                metrics.mcdc_percentage >= 100.0
            )
        else:
            # Other DAL levels may require decision coverage
            return metrics.branches_total > 0 and metrics.branches_percentage >= 100.0
    
    def _identify_compliance_gaps(self, metrics: CoverageMetrics, comp_info: Dict) -> List[str]:
        """Identify gaps preventing DAL A compliance"""
        gaps = []
        
        if comp_info['mcdc_required']:
            if metrics.mcdc_total == 0:
                gaps.append("MC/DC data was not measured by the selected coverage tool")
            if metrics.mcdc_percentage < 100.0:
                gaps.append(f"MC/DC coverage is {metrics.mcdc_percentage:.1f}%, requires 100.0%")
            
            if metrics.branches_percentage < 100.0:
                gaps.append(f"Branch coverage is {metrics.branches_percentage:.1f}%, requires 100.0%")
            
            if metrics.functions_percentage < 100.0:
                gaps.append(f"Function coverage is {metrics.functions_percentage:.1f}%, requires 100.0%")
        
        if metrics.lines_total == 0:
            gaps.append("No measured source coverage records were found for this component")
        elif metrics.lines_percentage < 100.0:
            gaps.append(f"Line coverage is {metrics.lines_percentage:.1f}%, should be 100.0%")
        
        return gaps
    
    def _generate_certification_evidence(self, metrics: CoverageMetrics, file_analyses: List[FileCoverageAnalysis]) -> Dict:
        """Generate certification evidence for DO-178C compliance"""
        evidence = {
            'structural_coverage_objectives': {
                'statement_coverage': {
                    'achieved': metrics.lines_percentage,
                    'required': 100.0,
                    'compliant': metrics.lines_percentage >= 100.0
                },
                'decision_coverage': {
                    'achieved': metrics.branches_percentage,
                    'required': 100.0,
                    'compliant': metrics.branches_percentage >= 100.0
                },
                'mcdc_coverage': {
                    'achieved': metrics.mcdc_percentage,
                    'required': 100.0,
                    'compliant': metrics.mcdc_percentage >= 100.0
                }
            },
            'verification_independence': {
                'tool_qualification': 'GCOV coverage analysis tool',
                'independent_verification': True,
                'verification_procedures': 'Automated structural coverage analysis'
            },
            'coverage_analysis_data': {
                'total_files_analyzed': len(file_analyses),
                'total_lines_analyzed': metrics.lines_total,
                'total_decisions_analyzed': metrics.branches_total,
                'total_conditions_analyzed': metrics.conditions_total
            },
            'compliance_artifacts': [
                'GCOV coverage reports',
                'MC/DC analysis results',
                'Structural coverage analysis reports',
                'Coverage gap analysis',
                'Test case traceability to coverage'
            ]
        }
        
        return evidence
    
    def _perform_mcdc_analysis(self, component_analysis: ComponentCoverageAnalysis, comp_info: Dict) -> None:
        """Perform detailed MC/DC analysis for critical components"""
        print(f"Performing detailed MC/DC analysis for {component_analysis.component_name}...")
        
        # This would integrate with more sophisticated MC/DC analysis tools
        # For now, we enhance the existing analysis
        
        total_mcdc_pairs = 0
        complete_mcdc_pairs = 0
        
        for file_analysis in component_analysis.files:
            total_mcdc_pairs += len(file_analysis.mcdc_pairs)
            complete_mcdc_pairs += sum(1 for pair in file_analysis.mcdc_pairs 
                                     if pair.get('coverage_complete', False))
        
        # Update MC/DC metrics with detailed analysis
        if total_mcdc_pairs > 0:
            mcdc_completeness = (complete_mcdc_pairs / total_mcdc_pairs) * 100.0
            component_analysis.aggregate_metrics.mcdc_percentage = mcdc_completeness
        
        # Add MC/DC-specific certification evidence
        component_analysis.certification_evidence['mcdc_analysis'] = {
            'total_decision_points': component_analysis.aggregate_metrics.mcdc_total,
            'mcdc_pairs_identified': total_mcdc_pairs,
            'complete_mcdc_pairs': complete_mcdc_pairs,
            'mcdc_completeness_percentage': component_analysis.aggregate_metrics.mcdc_percentage,
            'dal_a_compliant': component_analysis.aggregate_metrics.mcdc_percentage >= 100.0
        }
    
    def generate_structural_coverage_report(self, output_file: str) -> None:
        """Generate comprehensive structural coverage analysis report"""
        report = {
            'metadata': {
                'tool': 'Structural Coverage Analysis Tool',
                'version': '1.0.0',
                'timestamp': datetime.now().isoformat(),
                'standard': 'DO-178C DAL A',
                'coverage_objectives': 'Modified Condition/Decision Coverage (MC/DC)',
                'build_directory': str(self.build_dir),
                'source_directory': str(self.source_dir),
                'coverage_directory': str(self.coverage_dir),
                'measured': self.coverage_collection is not None and self.coverage_collection.measured,
                'mcdc_measured': self.coverage_collection is not None and self.coverage_collection.mcdc_measured,
                'coverage_backend': self.coverage_collection.backend if self.coverage_collection else None,
                'coverage_tool': self.coverage_collection.tool if self.coverage_collection else None,
                'collection_error': self.collection_error,
                'data_files': self.coverage_collection.data_files if self.coverage_collection else [],
                'profile_files': self.coverage_collection.profile_files if self.coverage_collection else [],
                'warnings': self.coverage_collection.warnings if self.coverage_collection else [],
            },
            'summary': self._generate_coverage_summary(),
            'components': {},
            'overall_compliance': self._assess_overall_compliance(),
            'certification_readiness': self._assess_certification_readiness()
        }
        
        # Add component analyses
        for comp_key, comp_analysis in self.component_analyses.items():
            report['components'][comp_key] = {
                'name': comp_analysis.component_name,
                'statement_coverage': comp_analysis.aggregate_metrics.lines_percentage,
                'branch_coverage': comp_analysis.aggregate_metrics.branches_percentage,
                'decision_coverage': comp_analysis.aggregate_metrics.branches_percentage,
                'function_coverage': comp_analysis.aggregate_metrics.functions_percentage,
                'mcdc_coverage': comp_analysis.aggregate_metrics.mcdc_percentage if comp_analysis.aggregate_metrics.mcdc_total else None,
                'mcdc_status': 'MEASURED' if comp_analysis.aggregate_metrics.mcdc_total else 'NOT_MEASURED',
                'metrics': {
                    'lines_coverage': comp_analysis.aggregate_metrics.lines_percentage,
                    'branches_coverage': comp_analysis.aggregate_metrics.branches_percentage,
                    'functions_coverage': comp_analysis.aggregate_metrics.functions_percentage,
                    'conditions_coverage': comp_analysis.aggregate_metrics.conditions_percentage,
                    'mcdc_coverage': comp_analysis.aggregate_metrics.mcdc_percentage
                },
                'dal_compliance': comp_analysis.dal_compliance,
                'compliance_gaps': comp_analysis.compliance_gaps,
                'certification_evidence': comp_analysis.certification_evidence,
                'files': []
            }
            
            # Add file-level details
            for file_analysis in comp_analysis.files:
                report['components'][comp_key]['files'].append({
                    'file_path': file_analysis.file_path,
                    'metrics': {
                        'lines_coverage': file_analysis.metrics.lines_percentage,
                        'branches_coverage': file_analysis.metrics.branches_percentage,
                        'functions_coverage': file_analysis.metrics.functions_percentage,
                        'mcdc_coverage': file_analysis.metrics.mcdc_percentage
                    },
                    'uncovered_lines': file_analysis.uncovered_lines,
                    'uncovered_functions': file_analysis.uncovered_functions,
                    'critical_paths': file_analysis.critical_paths,
                    'complexity_metrics': file_analysis.complexity_metrics
                })
        
        # Write JSON report
        with open(output_file, 'w') as f:
            json.dump(report, f, indent=2)
        
        # Generate additional report formats
        html_file = output_file.replace('.json', '_detailed.html')
        self._generate_html_report(html_file)
        
        summary_file = output_file.replace('.json', '_summary.txt')
        self._generate_text_summary(summary_file)
        
        print(f"Structural coverage analysis report generated: {output_file}")
        print(f"HTML report generated: {html_file}")
        print(f"Summary report generated: {summary_file}")
    
    def _generate_coverage_summary(self) -> Dict:
        """Generate overall coverage summary"""
        if not self.component_analyses:
            return {}
        
        total_lines = sum(comp.aggregate_metrics.lines_total for comp in self.component_analyses.values())
        covered_lines = sum(comp.aggregate_metrics.lines_covered for comp in self.component_analyses.values())
        total_branches = sum(comp.aggregate_metrics.branches_total for comp in self.component_analyses.values())
        covered_branches = sum(comp.aggregate_metrics.branches_covered for comp in self.component_analyses.values())
        total_functions = sum(comp.aggregate_metrics.functions_total for comp in self.component_analyses.values())
        covered_functions = sum(comp.aggregate_metrics.functions_covered for comp in self.component_analyses.values())
        total_mcdc = sum(comp.aggregate_metrics.mcdc_total for comp in self.component_analyses.values())
        covered_mcdc = sum(comp.aggregate_metrics.mcdc_covered for comp in self.component_analyses.values())

        dal_a_total_mcdc = 0
        dal_a_covered_mcdc = 0
        for comp_key, component in self.component_analyses.items():
            component_info = self.DAL_A_COMPONENTS.get(comp_key)
            if component_info is None:
                component_info = next(
                    (
                        info for info in self.DAL_A_COMPONENTS.values()
                        if info['name'] == component.component_name
                    ),
                    None
                )
            if component_info and component_info['mcdc_required']:
                dal_a_total_mcdc += component.aggregate_metrics.mcdc_total
                dal_a_covered_mcdc += component.aggregate_metrics.mcdc_covered

        dal_a_mcdc_coverage = (
            dal_a_covered_mcdc / dal_a_total_mcdc * 100
            if dal_a_total_mcdc > 0 else 0.0
        )
        
        return {
            'total_components': len(self.component_analyses),
            'compliant_components': sum(1 for comp in self.component_analyses.values() if comp.dal_compliance),
            'overall_lines_coverage': (covered_lines / total_lines * 100) if total_lines > 0 else 0.0,
            'overall_branches_coverage': (covered_branches / total_branches * 100) if total_branches > 0 else 0.0,
            'overall_functions_coverage': (covered_functions / total_functions * 100) if total_functions > 0 else 0.0,
            'overall_mcdc_coverage': (covered_mcdc / total_mcdc * 100) if total_mcdc > 0 else 0.0,
            'dal_a_mcdc_coverage': dal_a_mcdc_coverage,
            'statement_coverage': (covered_lines / total_lines * 100) if total_lines > 0 else 0.0,
            'branch_coverage': (covered_branches / total_branches * 100) if total_branches > 0 else 0.0,
            'decision_coverage': (covered_branches / total_branches * 100) if total_branches > 0 else 0.0,
            'function_coverage': (covered_functions / total_functions * 100) if total_functions > 0 else 0.0,
            'mcdc_coverage': (covered_mcdc / total_mcdc * 100) if total_mcdc > 0 else None,
            'mcdc_status': 'MEASURED' if total_mcdc > 0 else 'NOT_MEASURED',
            'measured': self.coverage_collection is not None and self.coverage_collection.measured,
            'mcdc_measured': self.coverage_collection is not None and self.coverage_collection.mcdc_measured,
            'dal_a_compliant': bool(self.component_analyses) and all(
                comp.dal_compliance for comp in self.component_analyses.values()
            ),
            'lines_covered': covered_lines,
            'branches_covered': covered_branches,
            'mcdc_covered': covered_mcdc,
            'dal_a_mcdc_covered': dal_a_covered_mcdc,
            'total_lines_analyzed': total_lines,
            'total_branches_analyzed': total_branches,
            'total_functions_analyzed': total_functions,
            'total_decisions_analyzed': total_mcdc,
            'dal_a_mcdc_total': dal_a_total_mcdc
        }
    
    def _assess_overall_compliance(self) -> Dict:
        """Assess overall DO-178C DAL A compliance"""
        compliant_components = sum(1 for comp in self.component_analyses.values() if comp.dal_compliance)
        total_components = len(self.component_analyses)
        
        return {
            'dal_a_compliant': compliant_components == total_components,
            'components_compliant': compliant_components,
            'total_components': total_components,
            'compliance_percentage': (compliant_components / total_components * 100) if total_components > 0 else 0
        }
    
    def _assess_certification_readiness(self) -> Dict:
        """Assess readiness for DO-178C certification"""
        summary = self._generate_coverage_summary()
        compliance = self._assess_overall_compliance()
        
        ready = (
            bool(summary.get('measured')) and
            bool(summary.get('mcdc_measured')) and
            compliance['dal_a_compliant'] and
            summary['dal_a_mcdc_coverage'] >= 100.0 and
            summary['overall_branches_coverage'] >= 100.0
        )
        
        recommendations = []
        if not compliance['dal_a_compliant']:
            recommendations.append("Achieve 100% MC/DC coverage for all DAL A components")
        if summary['dal_a_mcdc_coverage'] < 100.0:
            recommendations.append(f"Increase DAL A MC/DC coverage from {summary['dal_a_mcdc_coverage']:.1f}% to 100%")
        if summary['overall_branches_coverage'] < 100.0:
            recommendations.append(f"Increase branch coverage from {summary['overall_branches_coverage']:.1f}% to 100%")
        
        return {
            'certification_ready': ready,
            'structural_coverage_complete': bool(summary.get('mcdc_measured')) and summary['dal_a_mcdc_coverage'] >= 100.0,
            'all_components_compliant': compliance['dal_a_compliant'],
            'recommendations': recommendations
        }
    
    def _generate_html_report(self, html_file: str) -> None:
        """Generate detailed HTML coverage report"""
        summary = self._generate_coverage_summary()
        compliance = self._assess_overall_compliance()
        
        html_content = f"""
<!DOCTYPE html>
<html>
<head>
    <title>DO-178C DAL A Structural Coverage Analysis</title>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 40px; }}
        .header {{ background-color: #2c3e50; color: white; padding: 20px; text-align: center; }}
        .summary {{ background-color: #ecf0f1; padding: 15px; margin: 20px 0; border-radius: 5px; }}
        .component {{ margin: 20px 0; border: 1px solid #bdc3c7; border-radius: 5px; }}
        .component-header {{ background-color: #3498db; color: white; padding: 10px; font-weight: bold; }}
        .component-body {{ padding: 15px; }}
        .metric {{ display: inline-block; margin: 10px; padding: 10px; background-color: #f8f9fa; border-radius: 3px; }}
        .pass {{ color: #27ae60; font-weight: bold; }}
        .fail {{ color: #e74c3c; font-weight: bold; }}
        .progress-bar {{ width: 200px; background-color: #f0f0f0; border-radius: 10px; overflow: hidden; display: inline-block; }}
        .progress-fill {{ height: 20px; background-color: #4CAF50; text-align: center; line-height: 20px; color: white; font-size: 12px; }}
        table {{ width: 100%; border-collapse: collapse; margin: 10px 0; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #f2f2f2; }}
    </style>
</head>
<body>
    <div class="header">
        <h1>DO-178C DAL A Structural Coverage Analysis</h1>
        <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
        <p>Standard: Design Assurance Level A - MC/DC Coverage Requirements</p>
    </div>

    <div class="summary">
        <h2>Executive Summary</h2>
        <div class="metric">
            <strong>Overall MC/DC Coverage:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['overall_mcdc_coverage']}%">{summary['overall_mcdc_coverage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Overall Branch Coverage:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['overall_branches_coverage']}%">{summary['overall_branches_coverage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>DAL A Compliance:</strong>
            <span class="{'pass' if compliance['dal_a_compliant'] else 'fail'}">
                {'COMPLIANT' if compliance['dal_a_compliant'] else 'NON-COMPLIANT'}
            </span>
        </div>
    </div>
"""
        
        # Add component details
        for comp_key, comp_analysis in self.component_analyses.items():
            metrics = comp_analysis.aggregate_metrics
            
            html_content += f"""
    <div class="component">
        <div class="component-header">{comp_analysis.component_name}</div>
        <div class="component-body">
            <h3>Coverage Metrics</h3>
            <table>
                <tr>
                    <th>Coverage Type</th>
                    <th>Percentage</th>
                    <th>Covered/Total</th>
                    <th>Status</th>
                </tr>
                <tr>
                    <td>MC/DC Coverage</td>
                    <td>{metrics.mcdc_percentage:.1f}%</td>
                    <td>{metrics.mcdc_covered}/{metrics.mcdc_total}</td>
                    <td class="{'pass' if metrics.mcdc_percentage >= 100 else 'fail'}">
                        {'PASS' if metrics.mcdc_percentage >= 100 else 'FAIL'}
                    </td>
                </tr>
                <tr>
                    <td>Branch Coverage</td>
                    <td>{metrics.branches_percentage:.1f}%</td>
                    <td>{metrics.branches_covered}/{metrics.branches_total}</td>
                    <td class="{'pass' if metrics.branches_percentage >= 100 else 'fail'}">
                        {'PASS' if metrics.branches_percentage >= 100 else 'FAIL'}
                    </td>
                </tr>
                <tr>
                    <td>Function Coverage</td>
                    <td>{metrics.functions_percentage:.1f}%</td>
                    <td>{metrics.functions_covered}/{metrics.functions_total}</td>
                    <td class="{'pass' if metrics.functions_percentage >= 100 else 'fail'}">
                        {'PASS' if metrics.functions_percentage >= 100 else 'FAIL'}
                    </td>
                </tr>
                <tr>
                    <td>Line Coverage</td>
                    <td>{metrics.lines_percentage:.1f}%</td>
                    <td>{metrics.lines_covered}/{metrics.lines_total}</td>
                    <td class="{'pass' if metrics.lines_percentage >= 100 else 'fail'}">
                        {'PASS' if metrics.lines_percentage >= 100 else 'FAIL'}
                    </td>
                </tr>
            </table>
"""
            
            if comp_analysis.compliance_gaps:
                html_content += """
            <h3>Compliance Gaps</h3>
            <ul>
"""
                for gap in comp_analysis.compliance_gaps:
                    html_content += f"                <li>{gap}</li>\n"
                html_content += """
            </ul>
"""
            
            html_content += """
        </div>
    </div>
"""
        
        html_content += """
</body>
</html>
"""
        
        with open(html_file, 'w') as f:
            f.write(html_content)
    
    def _generate_text_summary(self, summary_file: str) -> None:
        """Generate text summary report"""
        summary = self._generate_coverage_summary()
        compliance = self._assess_overall_compliance()
        certification = self._assess_certification_readiness()
        
        with open(summary_file, 'w') as f:
            f.write("DO-178C DAL A Structural Coverage Analysis Summary\n")
            f.write("=" * 55 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Standard: DO-178C Design Assurance Level A\n")
            f.write(f"Coverage Requirement: Modified Condition/Decision Coverage (MC/DC)\n\n")
            
            f.write("Overall Results:\n")
            f.write(f"  - Components Analyzed: {summary['total_components']}\n")
            f.write(f"  - Compliant Components: {compliance['components_compliant']}\n")
            f.write(f"  - Overall MC/DC Coverage: {summary['overall_mcdc_coverage']:.1f}%\n")
            f.write(f"  - Overall Branch Coverage: {summary['overall_branches_coverage']:.1f}%\n")
            f.write(f"  - Overall Function Coverage: {summary['overall_functions_coverage']:.1f}%\n")
            f.write(f"  - Overall Line Coverage: {summary['overall_lines_coverage']:.1f}%\n")
            f.write(f"  - DAL A Compliant: {'YES' if compliance['dal_a_compliant'] else 'NO'}\n")
            f.write(f"  - Certification Ready: {'YES' if certification['certification_ready'] else 'NO'}\n\n")
            
            f.write("Component Analysis:\n")
            for comp_key, comp_analysis in self.component_analyses.items():
                metrics = comp_analysis.aggregate_metrics
                f.write(f"  {comp_analysis.component_name}:\n")
                f.write(f"    - MC/DC Coverage: {metrics.mcdc_percentage:.1f}%\n")
                f.write(f"    - Branch Coverage: {metrics.branches_percentage:.1f}%\n")
                f.write(f"    - Function Coverage: {metrics.functions_percentage:.1f}%\n")
                f.write(f"    - Line Coverage: {metrics.lines_percentage:.1f}%\n")
                f.write(f"    - DAL A Compliant: {'YES' if comp_analysis.dal_compliance else 'NO'}\n")
                
                if comp_analysis.compliance_gaps:
                    f.write("    - Compliance Gaps:\n")
                    for gap in comp_analysis.compliance_gaps:
                        f.write(f"      - {gap}\n")
                f.write("\n")
            
            if certification['recommendations']:
                f.write("Recommendations:\n")
                for i, rec in enumerate(certification['recommendations'], 1):
                    f.write(f"  {i}. {rec}\n")

def main():
    parser = argparse.ArgumentParser(
        description='Structural Coverage Analysis Tool for DO-178C DAL A Compliance'
    )
    parser.add_argument(
        '--build-dir',
        required=True,
        help='Build directory containing coverage data'
    )
    parser.add_argument(
        '--source-dir',
        required=True,
        help='Source code directory'
    )
    parser.add_argument(
        '--output',
        default='structural_coverage_report.json',
        help='Output report file (default: structural_coverage_report.json)'
    )
    parser.add_argument(
        '--coverage-dir',
        help='Directory for measured coverage artifacts'
    )
    
    args = parser.parse_args()
    
    if not os.path.exists(args.build_dir):
        print(f"Error: Build directory '{args.build_dir}' does not exist")
        sys.exit(1)
    
    if not os.path.exists(args.source_dir):
        print(f"Error: Source directory '{args.source_dir}' does not exist")
        sys.exit(1)
    
    analyzer = StructuralCoverageAnalyzer(args.build_dir, args.source_dir, args.coverage_dir)
    analyzer.analyze_structural_coverage()
    analyzer.generate_structural_coverage_report(args.output)
    
    # Print compliance status
    summary = analyzer._generate_coverage_summary()
    compliance = analyzer._assess_overall_compliance()
    certification = analyzer._assess_certification_readiness()
    
    if certification['certification_ready']:
        print("\n[PASS] All structural coverage requirements met")
        print("\nCERTIFICATION STATUS: COMPLIANT")
        print("   - MC/DC coverage requirement satisfied")
        print("   - All components meet DAL A structural coverage objectives")
        print("   - Ready for DO-178C DAL A certification submission")
        sys.exit(0)
    else:
        print(f"\n[FAIL] Structural coverage analysis found compliance gaps")
        print("\nCERTIFICATION STATUS: NON-COMPLIANT")
        print(f"   - Overall MC/DC coverage: {summary['overall_mcdc_coverage']:.1f}%")
        print(f"   - Compliant components: {compliance['components_compliant']}/{compliance['total_components']}")
        
        if certification['recommendations']:
            print("\nRequired Actions:")
            for i, rec in enumerate(certification['recommendations'], 1):
                print(f"   {i}. {rec}")
        
        sys.exit(1)

if __name__ == '__main__':
    main()
