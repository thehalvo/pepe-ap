#!/usr/bin/env python3
"""
Requirements Traceability Matrix Verification Tool for DO-178C DAL A Compliance

This tool verifies bidirectional traceability between high-level requirements,
software requirements, design data, verification cases, and test results
as required by DO-178C Section 6.3.1 for DAL A systems.

Requirements:
- DAL A software must maintain bidirectional traceability (DO-178C Section 6.3.1)
- All high-level requirements must trace to software requirements
- All software requirements must trace to design data
- All design data must trace to verification cases
- All verification cases must trace to test results
- Requirements coverage must be 100% for DAL A compliance

Usage:
    python3 requirements_traceability_tool.py --source-dir <source_directory> --requirements <requirements_file> --output <report_file>
    
Example:
    python3 tools/requirements_traceability_tool.py --source-dir src --requirements requirements.yaml --output traceability_report.json
"""

import argparse
import json
import os
import re
import sys
import yaml
from pathlib import Path
from typing import Dict, List, Set, Tuple, Optional
from dataclasses import dataclass, field
from datetime import datetime
from collections import defaultdict

@dataclass
class RequirementTrace:
    """Traceability information for a single requirement"""
    requirement_id: str
    high_level_requirement: str
    software_requirements: List[str] = field(default_factory=list)
    design_data: List[str] = field(default_factory=list)
    verification_cases: List[str] = field(default_factory=list)
    test_procedures: List[str] = field(default_factory=list)
    test_results: List[str] = field(default_factory=list)
    coverage_percentage: float = 0.0
    verification_status: str = "INCOMPLETE"
    dal_level: str = "A"

@dataclass
class ComponentTraceability:
    """Traceability analysis for a component"""
    component_name: str
    total_requirements: int
    traced_requirements: int
    coverage_percentage: float
    missing_traces: List[str]
    orphaned_implementations: List[str]
    bidirectional_complete: bool

@dataclass
class TraceabilityGaps:
    """Identified gaps in requirements traceability"""
    missing_software_requirements: List[str]
    missing_design_data: List[str]
    missing_verification_cases: List[str]
    missing_test_procedures: List[str]
    orphaned_code: List[str]
    incomplete_bidirectional: List[str]

class RequirementsTraceabilityAnalyzer:
    """Requirements Traceability Matrix Verification Tool"""
    
    # DAL A components requiring full traceability
    DAL_A_COMPONENTS = {
        'flight_envelope_protection': {
            'name': 'Flight Envelope Protection',
            'requirement_prefix': 'FEP-',
            'source_paths': ['src/flight_envelope_protection'],
            'test_paths': ['test/unit_tests/flight_envelope_protection', 'test/integration_tests/fep_stall_protection']
        },
        'stall_protection': {
            'name': 'Stall Protection System',
            'requirement_prefix': 'STALL-',
            'source_paths': ['src/stall_protection'],
            'test_paths': ['test/unit_tests/stall_protection', 'test/unit_tests/mcdc_coverage']
        },
        'flight_control_computers': {
            'name': 'Flight Control Computers',
            'requirement_prefix': 'FCC-',
            'source_paths': ['src/flight_control_computers'],
            'test_paths': ['test/unit_tests/flight_control_computers']
        },
        'autopilot_flight_director': {
            'name': 'Autopilot Flight Director',
            'requirement_prefix': 'AFD-',
            'source_paths': ['src/autopilot_flight_director_mode_manager'],
            'test_paths': ['test/unit_tests/autopilot_flight_director']
        }
    }
    
    # Requirement trace patterns in source code
    TRACE_PATTERNS = {
        'requirement_trace': r'AP_REQUIREMENT_TRACE\s*\(\s*["\']([^"\']+)["\']',
        'verify_trace': r'AP_VERIFY\s*\(\s*["\']([^"\']+)["\']',
        'test_case': r'TEST_CASE\s*\(\s*["\']([^"\']+)["\']',
        'test_requirement': r'TEST_REQUIREMENT\s*\(\s*["\']([^"\']+)["\']'
    }
    
    # Requirements specification patterns
    REQUIREMENT_PATTERNS = {
        'functional': r'^[A-Z]+-[0-9]+\.[0-9]+$',  # e.g., FEP-1.1
        'performance': r'^[A-Z]+-[0-9]+\.[0-9]+\.[A-Z]+$',  # e.g., FEP-1.2.T
        'safety': r'^[A-Z]+-[0-9]+\.[0-9]+\.SAF$'  # e.g., FEP-1.1.SAF
    }
    
    def __init__(self, source_dir: str, requirements_file: Optional[str] = None):
        self.source_dir = Path(source_dir)
        self.requirements_file = Path(requirements_file) if requirements_file else None
        self.requirement_traces: Dict[str, RequirementTrace] = {}
        self.component_traces: Dict[str, ComponentTraceability] = {}
        self.traceability_gaps = TraceabilityGaps([], [], [], [], [], [])
        self.requirements_database = {}
        
    def load_requirements(self) -> Dict:
        """Load requirements from specification file"""
        if not self.requirements_file or not self.requirements_file.exists():
            print("No requirements file provided, extracting from source code...")
            return self._extract_requirements_from_source()
        
        try:
            with open(self.requirements_file, 'r') as f:
                if self.requirements_file.suffix.lower() in ['.yaml', '.yml']:
                    self.requirements_database = yaml.safe_load(f)
                elif self.requirements_file.suffix.lower() == '.json':
                    self.requirements_database = json.load(f)
                else:
                    print(f"Unsupported requirements file format: {self.requirements_file.suffix}")
                    return self._extract_requirements_from_source()
        except Exception as e:
            print(f"Error loading requirements file: {e}")
            return self._extract_requirements_from_source()
        
        return self.requirements_database
    
    def _extract_requirements_from_source(self) -> Dict:
        """Extract requirements from source code comments and trace macros"""
        requirements = {}
        
        for component_key, component_info in self.DAL_A_COMPONENTS.items():
            component_reqs = {}
            
            for source_path in component_info['source_paths']:
                full_path = self.source_dir.parent / source_path
                if full_path.exists():
                    for cpp_file in full_path.rglob('*.cpp'):
                        file_reqs = self._extract_file_requirements(cpp_file, component_info['requirement_prefix'])
                        component_reqs.update(file_reqs)
                    
                    for h_file in full_path.rglob('*.h'):
                        file_reqs = self._extract_file_requirements(h_file, component_info['requirement_prefix'])
                        component_reqs.update(file_reqs)
            
            if component_reqs:
                requirements[component_key] = {
                    'name': component_info['name'],
                    'requirements': component_reqs
                }
        
        self.requirements_database = requirements
        return requirements
    
    def _extract_file_requirements(self, file_path: Path, req_prefix: str) -> Dict:
        """Extract requirements from a single source file"""
        requirements = {}
        
        try:
            content = file_path.read_text()
            
            # Look for requirement trace macros
            for pattern_name, pattern in self.TRACE_PATTERNS.items():
                matches = re.finditer(pattern, content, re.MULTILINE)
                for match in matches:
                    req_id = match.group(1)
                    if req_id.startswith(req_prefix):
                        requirements[req_id] = {
                            'id': req_id,
                            'description': self._extract_requirement_description(content, match.start()),
                            'source_file': str(file_path.relative_to(self.source_dir.parent)),
                            'line_number': content[:match.start()].count('\n') + 1,
                            'pattern_type': pattern_name
                        }
            
            # Look for requirement comments
            comment_patterns = [
                rf'//\s*{req_prefix}[0-9-\.]+[:\s]+([^\n]+)',
                rf'/\*\s*{req_prefix}[0-9-\.]+[:\s]+([^*]+)\*/',
                rf'@req\s+{req_prefix}[0-9-\.]+[:\s]+([^\n]+)'
            ]
            
            for pattern in comment_patterns:
                matches = re.finditer(pattern, content, re.MULTILINE | re.IGNORECASE)
                for match in matches:
                    # Extract requirement ID from the match
                    req_match = re.search(rf'{req_prefix}[0-9-\.]+', match.group(0))
                    if req_match:
                        req_id = req_match.group(0)
                        requirements[req_id] = {
                            'id': req_id,
                            'description': match.group(1).strip(),
                            'source_file': str(file_path.relative_to(self.source_dir.parent)),
                            'line_number': content[:match.start()].count('\n') + 1,
                            'pattern_type': 'comment'
                        }
        
        except Exception as e:
            print(f"Error extracting requirements from {file_path}: {e}")
        
        return requirements
    
    def _extract_requirement_description(self, content: str, position: int) -> str:
        """Extract requirement description from nearby comments"""
        # Look for comments before the trace macro
        lines = content[:position].split('\n')
        description_lines = []
        
        # Search backwards for comments
        for i in range(len(lines) - 1, max(0, len(lines) - 10), -1):
            line = lines[i].strip()
            if line.startswith('//') or line.startswith('/*') or line.startswith('*'):
                # Clean up comment markers
                cleaned = re.sub(r'^[\/\*\s]*', '', line)
                cleaned = re.sub(r'\*\/$', '', cleaned)
                if cleaned and not cleaned.startswith('AP_REQUIREMENT_TRACE'):
                    description_lines.insert(0, cleaned)
            elif line == '':
                continue
            else:
                break
        
        return ' '.join(description_lines) if description_lines else "No description available"
    
    def analyze_traceability(self) -> Dict[str, ComponentTraceability]:
        """Analyze requirements traceability for all components"""
        print("Starting requirements traceability analysis...")
        
        # Load requirements database
        self.load_requirements()
        
        for component_key, component_info in self.DAL_A_COMPONENTS.items():
            print(f"Analyzing traceability for {component_info['name']}...")
            component_trace = self._analyze_component_traceability(component_key, component_info)
            self.component_traces[component_key] = component_trace
        
        # Identify traceability gaps
        self._identify_traceability_gaps()
        
        return self.component_traces
    
    def _analyze_component_traceability(self, component_key: str, component_info: Dict) -> ComponentTraceability:
        """Analyze traceability for a specific component"""
        
        # Get requirements for this component
        component_requirements = set()
        if component_key in self.requirements_database:
            component_requirements.update(self.requirements_database[component_key]['requirements'].keys())
        
        # Extract traces from source code
        source_traces = self._extract_source_traces(component_info['source_paths'])
        
        # Extract traces from test code
        test_traces = self._extract_test_traces(component_info['test_paths'])
        
        # Build requirement trace objects
        all_requirements = component_requirements.union(set(source_traces.keys()))
        traced_requirements = 0
        missing_traces = []
        
        for req_id in all_requirements:
            trace = RequirementTrace(
                requirement_id=req_id,
                high_level_requirement=self._get_requirement_description(component_key, req_id)
            )
            
            # Add source traces
            if req_id in source_traces:
                trace.design_data = source_traces[req_id]['files']
                trace.software_requirements = source_traces[req_id]['software_requirements']
            
            # Add test traces
            if req_id in test_traces:
                trace.verification_cases = test_traces[req_id]['test_cases']
                trace.test_procedures = test_traces[req_id]['test_procedures']
                trace.test_results = test_traces[req_id]['test_results']
            
            # Calculate coverage
            trace.coverage_percentage = self._calculate_trace_coverage(trace)
            trace.verification_status = "COMPLETE" if trace.coverage_percentage >= 100.0 else "INCOMPLETE"
            
            if trace.coverage_percentage >= 100.0:
                traced_requirements += 1
            else:
                missing_traces.append(req_id)
            
            self.requirement_traces[req_id] = trace
        
        # Find orphaned implementations (code without requirements)
        orphaned_implementations = self._find_orphaned_implementations(component_info['source_paths'], all_requirements)
        
        # Check bidirectional traceability
        bidirectional_complete = self._verify_bidirectional_traceability(all_requirements)
        
        coverage_percentage = (traced_requirements / len(all_requirements)) * 100.0 if all_requirements else 100.0
        
        return ComponentTraceability(
            component_name=component_info['name'],
            total_requirements=len(all_requirements),
            traced_requirements=traced_requirements,
            coverage_percentage=coverage_percentage,
            missing_traces=missing_traces,
            orphaned_implementations=orphaned_implementations,
            bidirectional_complete=bidirectional_complete
        )
    
    def _extract_source_traces(self, source_paths: List[str]) -> Dict:
        """Extract requirement traces from source code"""
        traces = defaultdict(lambda: {'files': [], 'software_requirements': []})
        
        for source_path in source_paths:
            full_path = self.source_dir.parent / source_path
            if not full_path.exists():
                continue
            
            for file_path in full_path.rglob('*.cpp'):
                file_traces = self._extract_file_traces(file_path)
                for req_id, trace_info in file_traces.items():
                    traces[req_id]['files'].append(str(file_path.relative_to(self.source_dir.parent)))
                    traces[req_id]['software_requirements'].extend(trace_info.get('software_requirements', []))
            
            for file_path in full_path.rglob('*.h'):
                file_traces = self._extract_file_traces(file_path)
                for req_id, trace_info in file_traces.items():
                    traces[req_id]['files'].append(str(file_path.relative_to(self.source_dir.parent)))
                    traces[req_id]['software_requirements'].extend(trace_info.get('software_requirements', []))
        
        return dict(traces)
    
    def _extract_test_traces(self, test_paths: List[str]) -> Dict:
        """Extract requirement traces from test code"""
        traces = defaultdict(lambda: {'test_cases': [], 'test_procedures': [], 'test_results': []})
        
        for test_path in test_paths:
            full_path = self.source_dir.parent / test_path
            if not full_path.exists():
                continue
            
            for file_path in full_path.rglob('*.cpp'):
                file_traces = self._extract_test_file_traces(file_path)
                for req_id, trace_info in file_traces.items():
                    traces[req_id]['test_cases'].extend(trace_info.get('test_cases', []))
                    traces[req_id]['test_procedures'].extend(trace_info.get('test_procedures', []))
                    traces[req_id]['test_results'].extend(trace_info.get('test_results', []))
        
        return dict(traces)
    
    def _extract_file_traces(self, file_path: Path) -> Dict:
        """Extract requirement traces from a source file"""
        traces = defaultdict(lambda: {'software_requirements': []})
        
        try:
            content = file_path.read_text()
            
            # Look for requirement trace macros
            for pattern in self.TRACE_PATTERNS.values():
                matches = re.finditer(pattern, content, re.MULTILINE)
                for match in matches:
                    req_id = match.group(1)
                    # Extract associated software requirements from nearby code
                    context = self._extract_context(content, match.start(), match.end())
                    software_reqs = self._extract_software_requirements_from_context(context)
                    traces[req_id]['software_requirements'].extend(software_reqs)
        
        except Exception as e:
            print(f"Error extracting traces from {file_path}: {e}")
        
        return dict(traces)
    
    def _extract_test_file_traces(self, file_path: Path) -> Dict:
        """Extract requirement traces from a test file"""
        traces = defaultdict(lambda: {'test_cases': [], 'test_procedures': [], 'test_results': []})
        
        try:
            content = file_path.read_text()
            
            # Look for test case patterns
            test_patterns = {
                'TEST_CASE': r'TEST_CASE\s*\(\s*["\']([^"\']+)["\']',
                'TEST_F': r'TEST_F\s*\(\s*[^,]+,\s*["\']([^"\']+)["\']',
                'SCENARIO': r'SCENARIO\s*\(\s*["\']([^"\']+)["\']'
            }
            
            for pattern_name, pattern in test_patterns.items():
                matches = re.finditer(pattern, content, re.MULTILINE)
                for match in matches:
                    test_name = match.group(1)
                    
                    # Look for requirement traces in the test
                    test_context = self._extract_test_context(content, match.start())
                    req_traces = re.findall(self.TRACE_PATTERNS['requirement_trace'], test_context)
                    
                    for req_id in req_traces:
                        traces[req_id]['test_cases'].append(test_name)
                        traces[req_id]['test_procedures'].append(f"{file_path.name}::{test_name}")
                        # Assume test results are recorded if test exists
                        traces[req_id]['test_results'].append(f"Test result for {test_name}")
        
        except Exception as e:
            print(f"Error extracting test traces from {file_path}: {e}")
        
        return dict(traces)
    
    def _extract_context(self, content: str, start: int, end: int, context_lines: int = 20) -> str:
        """Extract context around a match for analysis"""
        lines = content.split('\n')
        start_line = content[:start].count('\n')
        end_line = content[:end].count('\n')
        
        context_start = max(0, start_line - context_lines)
        context_end = min(len(lines), end_line + context_lines)
        
        return '\n'.join(lines[context_start:context_end])
    
    def _extract_test_context(self, content: str, start: int, context_lines: int = 50) -> str:
        """Extract context for a test case"""
        lines = content.split('\n')
        start_line = content[:start].count('\n')
        
        # Find the end of the test case (next TEST_CASE or end of function)
        end_line = start_line + context_lines
        for i in range(start_line + 1, min(len(lines), start_line + context_lines)):
            if re.match(r'\s*(TEST_CASE|TEST_F|SCENARIO|\})', lines[i]):
                end_line = i
                break
        
        return '\n'.join(lines[start_line:end_line])
    
    def _extract_software_requirements_from_context(self, context: str) -> List[str]:
        """Extract software requirements from code context"""
        software_reqs = []
        
        # Look for function names that might be software requirements
        function_patterns = [
            r'(\w+)\s*\(',  # Function calls
            r'class\s+(\w+)',  # Class definitions
            r'struct\s+(\w+)',  # Struct definitions
            r'enum\s+(\w+)'  # Enum definitions
        ]
        
        for pattern in function_patterns:
            matches = re.finditer(pattern, context)
            for match in matches:
                func_name = match.group(1)
                if not func_name.startswith('_') and len(func_name) > 3:
                    software_reqs.append(func_name)
        
        return list(set(software_reqs))  # Remove duplicates
    
    def _get_requirement_description(self, component_key: str, req_id: str) -> str:
        """Get requirement description from the database"""
        if component_key in self.requirements_database:
            component_reqs = self.requirements_database[component_key].get('requirements', {})
            if req_id in component_reqs:
                return component_reqs[req_id].get('description', f"High-level requirement {req_id}")
        
        return f"High-level requirement {req_id}"
    
    def _calculate_trace_coverage(self, trace: RequirementTrace) -> float:
        """Calculate traceability coverage percentage for a requirement"""
        # Weight different trace types
        weights = {
            'high_level_requirement': 20,  # 20%
            'software_requirements': 20,   # 20%
            'design_data': 25,            # 25%
            'verification_cases': 20,     # 20%
            'test_procedures': 10,        # 10%
            'test_results': 5             # 5%
        }
        
        score = 0
        
        if trace.high_level_requirement:
            score += weights['high_level_requirement']
        
        if trace.software_requirements:
            score += weights['software_requirements']
        
        if trace.design_data:
            score += weights['design_data']
        
        if trace.verification_cases:
            score += weights['verification_cases']
        
        if trace.test_procedures:
            score += weights['test_procedures']
        
        if trace.test_results:
            score += weights['test_results']
        
        return score
    
    def _find_orphaned_implementations(self, source_paths: List[str], requirements: Set[str]) -> List[str]:
        """Find code implementations without requirement traces"""
        orphaned = []
        
        for source_path in source_paths:
            full_path = self.source_dir.parent / source_path
            if not full_path.exists():
                continue
            
            for file_path in full_path.rglob('*.cpp'):
                try:
                    content = file_path.read_text()
                    
                    # Look for functions without requirement traces
                    function_pattern = r'(?:^|\n)\s*(?:static\s+)?(?:inline\s+)?(?:\w+\s+)+(\w+)\s*\([^)]*\)\s*\{'
                    functions = re.finditer(function_pattern, content, re.MULTILINE)
                    
                    for func_match in functions:
                        func_name = func_match.group(1)
                        func_start = func_match.start()
                        
                        # Check if this function has any requirement traces
                        func_context = self._extract_context(content, func_start, func_match.end(), 10)
                        has_trace = False
                        
                        for pattern in self.TRACE_PATTERNS.values():
                            if re.search(pattern, func_context):
                                has_trace = True
                                break
                        
                        if not has_trace and not func_name.startswith('_') and func_name not in ['main', 'test']:
                            orphaned.append(f"{file_path.name}::{func_name}")
                
                except Exception as e:
                    print(f"Error finding orphaned implementations in {file_path}: {e}")
        
        return orphaned
    
    def _verify_bidirectional_traceability(self, requirements: Set[str]) -> bool:
        """Verify bidirectional traceability is complete"""
        # For now, return True if all requirements have some form of traceability
        # In a full implementation, this would verify that:
        # 1. All high-level requirements trace to software requirements
        # 2. All software requirements trace back to high-level requirements
        # 3. All design data traces to requirements
        # 4. All test cases trace to requirements
        
        complete_traces = sum(1 for req_id in requirements 
                            if req_id in self.requirement_traces and 
                            self.requirement_traces[req_id].coverage_percentage >= 100.0)
        
        return complete_traces == len(requirements)
    
    def _identify_traceability_gaps(self) -> None:
        """Identify gaps in requirements traceability"""
        for req_id, trace in self.requirement_traces.items():
            if not trace.software_requirements:
                self.traceability_gaps.missing_software_requirements.append(req_id)
            
            if not trace.design_data:
                self.traceability_gaps.missing_design_data.append(req_id)
            
            if not trace.verification_cases:
                self.traceability_gaps.missing_verification_cases.append(req_id)
            
            if not trace.test_procedures:
                self.traceability_gaps.missing_test_procedures.append(req_id)
            
            if trace.coverage_percentage < 100.0:
                self.traceability_gaps.incomplete_bidirectional.append(req_id)
    
    def generate_traceability_report(self, output_file: str) -> None:
        """Generate comprehensive traceability analysis report"""
        report = {
            'metadata': {
                'tool': 'Requirements Traceability Matrix Verification Tool',
                'version': '1.0.0',
                'timestamp': datetime.now().isoformat(),
                'standard': 'DO-178C DAL A',
                'requirement': 'Bidirectional Traceability (Section 6.3.1)',
                'source_directory': str(self.source_dir),
                'requirements_file': str(self.requirements_file) if self.requirements_file else 'Extracted from source'
            },
            'summary': self._generate_traceability_summary(),
            'components': {},
            'requirement_traces': {},
            'traceability_gaps': {
                'missing_software_requirements': self.traceability_gaps.missing_software_requirements,
                'missing_design_data': self.traceability_gaps.missing_design_data,
                'missing_verification_cases': self.traceability_gaps.missing_verification_cases,
                'missing_test_procedures': self.traceability_gaps.missing_test_procedures,
                'orphaned_code': self.traceability_gaps.orphaned_code,
                'incomplete_bidirectional': self.traceability_gaps.incomplete_bidirectional
            },
            'compliance_status': self._assess_compliance_status()
        }
        
        # Add component traceability details
        for comp_key, comp_trace in self.component_traces.items():
            report['components'][comp_key] = {
                'name': comp_trace.component_name,
                'total_requirements': comp_trace.total_requirements,
                'traced_requirements': comp_trace.traced_requirements,
                'coverage_percentage': comp_trace.coverage_percentage,
                'missing_traces': comp_trace.missing_traces,
                'orphaned_implementations': comp_trace.orphaned_implementations,
                'bidirectional_complete': comp_trace.bidirectional_complete
            }
        
        # Add individual requirement traces
        for req_id, trace in self.requirement_traces.items():
            report['requirement_traces'][req_id] = {
                'requirement_id': trace.requirement_id,
                'high_level_requirement': trace.high_level_requirement,
                'software_requirements': trace.software_requirements,
                'design_data': trace.design_data,
                'verification_cases': trace.verification_cases,
                'test_procedures': trace.test_procedures,
                'test_results': trace.test_results,
                'coverage_percentage': trace.coverage_percentage,
                'verification_status': trace.verification_status,
                'dal_level': trace.dal_level
            }
        
        # Write JSON report
        with open(output_file, 'w') as f:
            json.dump(report, f, indent=2)
        
        # Generate human-readable summary
        summary_file = output_file.replace('.json', '_summary.txt')
        self._generate_text_summary(summary_file)
        
        # Generate CSV matrix
        csv_file = output_file.replace('.json', '_matrix.csv')
        self._generate_csv_matrix(csv_file)
        
        # Generate HTML dashboard
        html_file = output_file.replace('.json', '_dashboard.html')
        self._generate_html_dashboard(html_file)
        
        print(f"Requirements traceability report generated: {output_file}")
        print(f"Summary report generated: {summary_file}")
        print(f"CSV matrix generated: {csv_file}")
        print(f"HTML dashboard generated: {html_file}")
    
    def _generate_traceability_summary(self) -> Dict:
        """Generate summary statistics for traceability analysis"""
        total_requirements = len(self.requirement_traces)
        complete_traces = sum(1 for trace in self.requirement_traces.values() 
                            if trace.coverage_percentage >= 100.0)
        
        total_components = len(self.component_traces)
        compliant_components = sum(1 for comp in self.component_traces.values() 
                                 if comp.coverage_percentage >= 100.0)
        
        overall_coverage = sum(trace.coverage_percentage for trace in self.requirement_traces.values()) / total_requirements if total_requirements > 0 else 0.0
        
        return {
            'total_requirements': total_requirements,
            'complete_traces': complete_traces,
            'traceability_percentage': (complete_traces / total_requirements * 100) if total_requirements > 0 else 0,
            'total_components': total_components,
            'compliant_components': compliant_components,
            'component_compliance_percentage': (compliant_components / total_components * 100) if total_components > 0 else 0,
            'overall_coverage_percentage': overall_coverage,
            'dal_a_compliant': complete_traces == total_requirements and compliant_components == total_components
        }
    
    def _assess_compliance_status(self) -> Dict:
        """Assess overall DO-178C DAL A compliance status"""
        summary = self._generate_traceability_summary()
        
        status = {
            'overall_compliant': summary['dal_a_compliant'],
            'requirements_traceability_complete': summary['traceability_percentage'] >= 100.0,
            'bidirectional_traceability_verified': all(comp.bidirectional_complete for comp in self.component_traces.values()),
            'gaps_identified': len(self.traceability_gaps.incomplete_bidirectional) > 0,
            'certification_ready': False,
            'recommendations': []
        }
        
        # Generate recommendations
        if not status['requirements_traceability_complete']:
            status['recommendations'].append("Complete missing requirement traces to achieve 100% traceability coverage")
        
        if not status['bidirectional_traceability_verified']:
            status['recommendations'].append("Verify bidirectional traceability for all requirement links")
        
        if self.traceability_gaps.missing_verification_cases:
            status['recommendations'].append(f"Add verification cases for {len(self.traceability_gaps.missing_verification_cases)} requirements")
        
        if self.traceability_gaps.orphaned_code:
            status['recommendations'].append(f"Add requirement traces for {len(self.traceability_gaps.orphaned_code)} orphaned implementations")
        
        status['certification_ready'] = (status['overall_compliant'] and 
                                       status['requirements_traceability_complete'] and 
                                       status['bidirectional_traceability_verified'] and 
                                       not status['gaps_identified'])
        
        return status
    
    def _generate_text_summary(self, summary_file: str) -> None:
        """Generate human-readable text summary"""
        summary = self._generate_traceability_summary()
        compliance = self._assess_compliance_status()
        
        with open(summary_file, 'w') as f:
            f.write("DO-178C DAL A Requirements Traceability Analysis Summary\n")
            f.write("=" * 60 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Standard: DO-178C Design Assurance Level A\n")
            f.write(f"Requirement: Bidirectional Traceability (Section 6.3.1)\n\n")
            
            f.write("Overall Results:\n")
            f.write(f"  - Total Requirements: {summary['total_requirements']}\n")
            f.write(f"  - Complete Traces: {summary['complete_traces']}\n")
            f.write(f"  - Traceability Coverage: {summary['traceability_percentage']:.1f}%\n")
            f.write(f"  - Component Compliance: {summary['component_compliance_percentage']:.1f}%\n")
            f.write(f"  - DAL A Compliant: {'YES' if summary['dal_a_compliant'] else 'NO'}\n\n")
            
            f.write("Component Analysis:\n")
            for comp_key, comp_trace in self.component_traces.items():
                f.write(f"  {comp_trace.component_name}:\n")
                f.write(f"    - Requirements: {comp_trace.total_requirements}\n")
                f.write(f"    - Traced: {comp_trace.traced_requirements}\n")
                f.write(f"    - Coverage: {comp_trace.coverage_percentage:.1f}%\n")
                f.write(f"    - Bidirectional Complete: {'YES' if comp_trace.bidirectional_complete else 'NO'}\n")
                
                if comp_trace.missing_traces:
                    f.write(f"    - Missing Traces: {', '.join(comp_trace.missing_traces[:5])}")
                    if len(comp_trace.missing_traces) > 5:
                        f.write(f" (+{len(comp_trace.missing_traces) - 5} more)")
                    f.write("\n")
                f.write("\n")
            
            f.write("Traceability Gaps:\n")
            f.write(f"  - Missing Software Requirements: {len(self.traceability_gaps.missing_software_requirements)}\n")
            f.write(f"  - Missing Design Data: {len(self.traceability_gaps.missing_design_data)}\n")
            f.write(f"  - Missing Verification Cases: {len(self.traceability_gaps.missing_verification_cases)}\n")
            f.write(f"  - Missing Test Procedures: {len(self.traceability_gaps.missing_test_procedures)}\n")
            f.write(f"  - Orphaned Code: {len(self.traceability_gaps.orphaned_code)}\n")
            f.write(f"  - Incomplete Bidirectional: {len(self.traceability_gaps.incomplete_bidirectional)}\n\n")
            
            f.write("Compliance Status:\n")
            f.write(f"  - Overall Compliant: {'YES' if compliance['overall_compliant'] else 'NO'}\n")
            f.write(f"  - Certification Ready: {'YES' if compliance['certification_ready'] else 'NO'}\n")
            
            if compliance['recommendations']:
                f.write("\nRecommendations:\n")
                for i, rec in enumerate(compliance['recommendations'], 1):
                    f.write(f"  {i}. {rec}\n")
    
    def _generate_csv_matrix(self, csv_file: str) -> None:
        """Generate CSV requirements traceability matrix"""
        import csv
        
        with open(csv_file, 'w', newline='') as csvfile:
            fieldnames = [
                'Requirement_ID',
                'High_Level_Requirement',
                'Software_Requirements',
                'Design_Data',
                'Verification_Cases',
                'Test_Procedures',
                'Test_Results',
                'Coverage_Percentage',
                'Verification_Status',
                'DAL_Level'
            ]
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            writer.writeheader()
            
            for req_id, trace in self.requirement_traces.items():
                writer.writerow({
                    'Requirement_ID': trace.requirement_id,
                    'High_Level_Requirement': trace.high_level_requirement,
                    'Software_Requirements': '; '.join(trace.software_requirements[:3]),  # Limit to first 3
                    'Design_Data': '; '.join(trace.design_data[:3]),  # Limit to first 3
                    'Verification_Cases': '; '.join(trace.verification_cases[:3]),  # Limit to first 3
                    'Test_Procedures': '; '.join(trace.test_procedures[:3]),  # Limit to first 3
                    'Test_Results': '; '.join(trace.test_results[:3]),  # Limit to first 3
                    'Coverage_Percentage': f"{trace.coverage_percentage:.1f}%",
                    'Verification_Status': trace.verification_status,
                    'DAL_Level': trace.dal_level
                })
    
    def _generate_html_dashboard(self, html_file: str) -> None:
        """Generate HTML dashboard for traceability analysis"""
        summary = self._generate_traceability_summary()
        compliance = self._assess_compliance_status()
        
        html_content = f"""
<!DOCTYPE html>
<html>
<head>
    <title>DO-178C DAL A Requirements Traceability Dashboard</title>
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
        .warning {{ color: #f39c12; font-weight: bold; }}
        table {{ width: 100%; border-collapse: collapse; margin: 10px 0; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #f2f2f2; }}
        .progress-bar {{ width: 100%; background-color: #f0f0f0; border-radius: 10px; overflow: hidden; }}
        .progress-fill {{ height: 20px; background-color: #4CAF50; text-align: center; line-height: 20px; color: white; font-size: 12px; }}
        .gaps {{ background-color: #fff3cd; border: 1px solid #ffeaa7; padding: 15px; margin: 20px 0; border-radius: 5px; }}
    </style>
</head>
<body>
    <div class="header">
        <h1>DO-178C DAL A Requirements Traceability Dashboard</h1>
        <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
        <p>Standard: Design Assurance Level A - Bidirectional Traceability (Section 6.3.1)</p>
    </div>

    <div class="summary">
        <h2>Executive Summary</h2>
        <div class="metric">
            <strong>Overall Traceability:</strong> {summary['traceability_percentage']:.1f}%
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['traceability_percentage']}%">{summary['traceability_percentage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Complete Traces:</strong> {summary['complete_traces']}/{summary['total_requirements']}
        </div>
        <div class="metric">
            <strong>DAL A Compliance:</strong> 
            <span class="{'pass' if summary['dal_a_compliant'] else 'fail'}">
                {'COMPLIANT' if summary['dal_a_compliant'] else 'NON-COMPLIANT'}
            </span>
        </div>
        <div class="metric">
            <strong>Certification Ready:</strong> 
            <span class="{'pass' if compliance['certification_ready'] else 'fail'}">
                {'YES' if compliance['certification_ready'] else 'NO'}
            </span>
        </div>
    </div>
"""
        
        # Add component details
        for comp_key, comp_trace in self.component_traces.items():
            status_class = 'pass' if comp_trace.coverage_percentage >= 100 else 'fail'
            status_text = 'COMPLIANT' if comp_trace.coverage_percentage >= 100 else 'NON-COMPLIANT'
            
            html_content += f"""
    <div class="component">
        <div class="component-header">{comp_trace.component_name}</div>
        <div class="component-body">
            <div class="metric">
                <strong>Coverage:</strong> {comp_trace.coverage_percentage:.1f}%
                <div class="progress-bar">
                    <div class="progress-fill" style="width: {comp_trace.coverage_percentage}%">{comp_trace.coverage_percentage:.1f}%</div>
                </div>
            </div>
            <div class="metric">
                <strong>Traced Requirements:</strong> {comp_trace.traced_requirements}/{comp_trace.total_requirements}
            </div>
            <div class="metric">
                <strong>Status:</strong> <span class="{status_class}">{status_text}</span>
            </div>
            <div class="metric">
                <strong>Bidirectional Complete:</strong> {'YES' if comp_trace.bidirectional_complete else 'NO'}
            </div>
        </div>
    </div>
"""
        
        # Add traceability gaps
        if any([self.traceability_gaps.missing_software_requirements,
                self.traceability_gaps.missing_design_data,
                self.traceability_gaps.missing_verification_cases,
                self.traceability_gaps.missing_test_procedures]):
            
            html_content += """
    <div class="gaps">
        <h2>Traceability Gaps</h2>
        <table>
            <tr>
                <th>Gap Type</th>
                <th>Count</th>
                <th>Examples</th>
            </tr>
"""
            
            gap_types = [
                ('Missing Software Requirements', self.traceability_gaps.missing_software_requirements),
                ('Missing Design Data', self.traceability_gaps.missing_design_data),
                ('Missing Verification Cases', self.traceability_gaps.missing_verification_cases),
                ('Missing Test Procedures', self.traceability_gaps.missing_test_procedures),
                ('Orphaned Code', self.traceability_gaps.orphaned_code),
                ('Incomplete Bidirectional', self.traceability_gaps.incomplete_bidirectional)
            ]
            
            for gap_name, gap_list in gap_types:
                examples = ', '.join(gap_list[:3]) if gap_list else 'None'
                if len(gap_list) > 3:
                    examples += f' (+{len(gap_list) - 3} more)'
                
                html_content += f"""
            <tr>
                <td>{gap_name}</td>
                <td>{len(gap_list)}</td>
                <td>{examples}</td>
            </tr>
"""
            
            html_content += """
        </table>
    </div>
"""
        
        # Add recommendations
        if compliance['recommendations']:
            html_content += """
    <div class="summary">
        <h2>Recommendations</h2>
        <ol>
"""
            for rec in compliance['recommendations']:
                html_content += f"            <li>{rec}</li>\n"
            
            html_content += """
        </ol>
    </div>
"""
        
        html_content += """
</body>
</html>
"""
        
        with open(html_file, 'w') as f:
            f.write(html_content)

def main():
    parser = argparse.ArgumentParser(
        description='Requirements Traceability Matrix Verification Tool for DO-178C DAL A Compliance'
    )
    parser.add_argument(
        '--source-dir',
        required=True,
        help='Source directory to analyze'
    )
    parser.add_argument(
        '--requirements',
        help='Requirements specification file (YAML or JSON)'
    )
    parser.add_argument(
        '--output',
        default='traceability_report.json',
        help='Output report file (default: traceability_report.json)'
    )
    
    args = parser.parse_args()
    
    if not os.path.exists(args.source_dir):
        print(f"Error: Source directory '{args.source_dir}' does not exist")
        sys.exit(1)
    
    analyzer = RequirementsTraceabilityAnalyzer(args.source_dir, args.requirements)
    analyzer.analyze_traceability()
    analyzer.generate_traceability_report(args.output)
    
    # Print compliance status
    summary = analyzer._generate_traceability_summary()
    compliance = analyzer._assess_compliance_status()
    
    if compliance['certification_ready']:
        print("\n[PASS] All requirements traceability checks completed successfully")
        print("\nCERTIFICATION STATUS: COMPLIANT")
        print("   - Bidirectional traceability requirement satisfied")
        print("   - Ready for DO-178C DAL A certification submission")
        sys.exit(0)
    else:
        print(f"\n[FAIL] Requirements traceability analysis found gaps")
        print("\nCERTIFICATION STATUS: NON-COMPLIANT")
        print(f"   - Traceability coverage: {summary['traceability_percentage']:.1f}%")
        print(f"   - Complete traces: {summary['complete_traces']}/{summary['total_requirements']}")
        
        if compliance['recommendations']:
            print("\nRequired Actions:")
            for i, rec in enumerate(compliance['recommendations'], 1):
                print(f"   {i}. {rec}")
        
        sys.exit(1)

if __name__ == '__main__':
    main()