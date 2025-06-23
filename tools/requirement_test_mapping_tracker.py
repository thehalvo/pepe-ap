#!/usr/bin/env python3
"""
Requirement-to-Test Mapping and Verification Status Tracker for DO-178C DAL A Compliance

This tool provides detailed mapping between requirements and test cases with comprehensive
verification status tracking, test execution monitoring, and certification evidence
collection for DAL A compliance.

Features:
- Detailed requirement-to-test case mapping
- Test execution status tracking and monitoring
- Verification evidence collection and validation
- MC/DC coverage tracking per requirement
- Test result analysis and reporting
- Certification compliance verification
- Automated gap identification and remediation guidance

Requirements:
- DAL A software must have complete requirement-to-test traceability
- All test cases must be linked to specific requirements
- Test execution results must be tracked and verified
- Structural coverage must be measured per requirement
- Verification evidence must be comprehensive and auditable

Usage:
    python3 requirement_test_mapping_tracker.py --source-dir <source_directory> --test-dir <test_directory> --build-dir <build_directory> --test-results <results_directory> --output <report_file>
    
Example:
    python3 tools/requirement_test_mapping_tracker.py --source-dir src --test-dir test --build-dir build --test-results test_results --output test_mapping_report.json
"""

import argparse
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Set, Tuple, Optional, Any
from dataclasses import dataclass, field
from datetime import datetime
from collections import defaultdict
import subprocess

@dataclass
class TestCase:
    """Detailed test case information"""
    test_id: str
    test_name: str
    test_file: str
    test_function: str
    test_type: str
    requirements_covered: List[str] = field(default_factory=list)
    execution_status: str = "UNKNOWN"
    execution_time_ms: float = 0.0
    last_executed: str = ""
    pass_count: int = 0
    fail_count: int = 0
    total_runs: int = 0
    verification_evidence: List[str] = field(default_factory=list)
    coverage_data: Dict[str, float] = field(default_factory=dict)
    test_parameters: Dict = field(default_factory=dict)
    expected_results: List[str] = field(default_factory=list)
    actual_results: List[str] = field(default_factory=list)
    test_environment: str = ""
    test_priority: str = "NORMAL"
    automation_status: str = "MANUAL"
    regression_status: str = "STABLE"

@dataclass
class RequirementTestMapping:
    """Comprehensive requirement-to-test mapping"""
    requirement_id: str
    requirement_description: str
    requirement_type: str
    dal_level: str
    safety_critical: bool
    test_cases: List[TestCase] = field(default_factory=list)
    coverage_metrics: Dict[str, float] = field(default_factory=dict)
    verification_status: str = "INCOMPLETE"
    verification_evidence: Dict = field(default_factory=dict)
    test_execution_summary: Dict = field(default_factory=dict)
    compliance_status: str = "PENDING"
    last_verification_date: str = ""
    verification_notes: str = ""
    missing_test_types: List[str] = field(default_factory=list)
    recommended_additional_tests: List[str] = field(default_factory=list)

@dataclass
class TestExecutionResult:
    """Test execution result tracking"""
    test_id: str
    execution_timestamp: str
    execution_status: str
    execution_time_ms: float
    assertions_passed: int
    assertions_failed: int
    assertions_total: int
    coverage_achieved: Dict[str, float]
    error_messages: List[str] = field(default_factory=list)
    warnings: List[str] = field(default_factory=list)
    environment_info: Dict = field(default_factory=dict)
    test_data_used: Dict = field(default_factory=dict)
    verification_points: List[str] = field(default_factory=list)

@dataclass
class VerificationEvidence:
    """Verification evidence collection"""
    evidence_id: str
    evidence_type: str
    requirement_id: str
    test_case_id: str
    evidence_description: str
    evidence_location: str
    verification_method: str
    verification_result: str
    evidence_timestamp: str
    reviewer: str = ""
    approval_status: str = "PENDING"
    certification_relevance: str = "HIGH"

class RequirementTestMappingTracker:
    """Comprehensive requirement-to-test mapping and verification tracker"""
    
    # DAL A components and their test requirements
    DAL_A_TEST_REQUIREMENTS = {
        'flight_envelope_protection': {
            'name': 'Flight Envelope Protection',
            'requirement_prefix': 'FEP-',
            'required_test_types': ['UNIT', 'INTEGRATION', 'MCDC', 'BOUNDARY', 'FAULT_INJECTION'],
            'min_tests_per_requirement': 3,
            'mcdc_coverage_required': 100.0,
            'safety_critical': True
        },
        'stall_protection': {
            'name': 'Stall Protection System',
            'requirement_prefix': 'STALL-',
            'required_test_types': ['UNIT', 'INTEGRATION', 'MCDC', 'TIMING', 'CERTIFICATION'],
            'min_tests_per_requirement': 4,
            'mcdc_coverage_required': 100.0,
            'safety_critical': True
        },
        'flight_control_computers': {
            'name': 'Flight Control Computers',
            'requirement_prefix': 'FCC-',
            'required_test_types': ['UNIT', 'INTEGRATION', 'MCDC', 'REDUNDANCY'],
            'min_tests_per_requirement': 3,
            'mcdc_coverage_required': 100.0,
            'safety_critical': True
        },
        'autopilot_flight_director': {
            'name': 'Autopilot Flight Director',
            'requirement_prefix': 'AFD-',
            'required_test_types': ['UNIT', 'INTEGRATION', 'FUNCTIONAL'],
            'min_tests_per_requirement': 2,
            'mcdc_coverage_required': 0.0,  # DAL B
            'safety_critical': False
        },
        'sensor_interfaces': {
            'name': 'Sensor Interfaces & Data Fusion',
            'requirement_prefix': 'SENSOR-',
            'required_test_types': ['UNIT', 'INTEGRATION', 'DATA_VALIDATION'],
            'min_tests_per_requirement': 2,
            'mcdc_coverage_required': 0.0,  # DAL B
            'safety_critical': False
        }
    }
    
    # Test patterns for different test types
    TEST_TYPE_PATTERNS = {
        'UNIT': r'TEST_(?:CASE|F)\s*\(\s*[^,]*,\s*["\']([^"\']*unit[^"\']*)["\']',
        'INTEGRATION': r'TEST_(?:CASE|F)\s*\(\s*[^,]*,\s*["\']([^"\']*integration[^"\']*)["\']',
        'MCDC': r'(?:MCDC|MC_DC)_TEST\s*\(\s*["\']([^"\']+)["\']',
        'TIMING': r'TIMING_TEST\s*\(\s*["\']([^"\']+)["\']',
        'BOUNDARY': r'BOUNDARY_TEST\s*\(\s*["\']([^"\']+)["\']',
        'FAULT_INJECTION': r'FAULT_TEST\s*\(\s*["\']([^"\']+)["\']',
        'CERTIFICATION': r'CERTIFICATION_TEST\s*\(\s*["\']([^"\']+)["\']',
        'REDUNDANCY': r'REDUNDANCY_TEST\s*\(\s*["\']([^"\']+)["\']',
        'FUNCTIONAL': r'FUNCTIONAL_TEST\s*\(\s*["\']([^"\']+)["\']',
        'DATA_VALIDATION': r'DATA_VALIDATION_TEST\s*\(\s*["\']([^"\']+)["\']'
    }
    
    # Requirement trace patterns
    REQUIREMENT_PATTERNS = {
        'trace': r'AP_REQUIREMENT_TRACE\s*\(\s*["\']([^"\']+)["\']',
        'verify': r'AP_VERIFY\s*\(\s*["\']([^"\']+)["\']',
        'test_req': r'TEST_REQUIREMENT\s*\(\s*["\']([^"\']+)["\']'
    }
    
    # Verification evidence patterns
    EVIDENCE_PATTERNS = {
        'assertion': r'ASSERT_[A-Z_]+\s*\([^)]+\)',
        'expect': r'EXPECT_[A-Z_]+\s*\([^)]+\)',
        'verify': r'VERIFY_[A-Z_]+\s*\([^)]+\)',
        'check': r'CHECK_[A-Z_]+\s*\([^)]+\)',
        'coverage_point': r'COVERAGE_POINT\s*\([^)]+\)',
        'timing_check': r'TIMING_CHECK\s*\([^)]+\)',
        'safety_check': r'SAFETY_CHECK\s*\([^)]+\)'
    }
    
    def __init__(self, source_dir: str, test_dir: str, build_dir: Optional[str] = None, test_results_dir: Optional[str] = None):
        self.source_dir = Path(source_dir)
        self.test_dir = Path(test_dir)
        self.build_dir = Path(build_dir) if build_dir else None
        self.test_results_dir = Path(test_results_dir) if test_results_dir else None
        
        self.requirement_mappings: Dict[str, RequirementTestMapping] = {}
        self.test_cases: Dict[str, TestCase] = {}
        self.test_execution_results: Dict[str, List[TestExecutionResult]] = defaultdict(list)
        self.verification_evidence: Dict[str, List[VerificationEvidence]] = defaultdict(list)
        
    def analyze_requirement_test_mapping(self) -> Dict[str, RequirementTestMapping]:
        """Analyze comprehensive requirement-to-test mapping"""
        print("Starting requirement-to-test mapping analysis...")
        
        # Extract all test cases
        self._extract_test_cases()
        
        # Extract requirements from source code
        self._extract_requirements_from_source()
        
        # Build requirement-to-test mappings
        self._build_requirement_test_mappings()
        
        # Load test execution results
        if self.test_results_dir:
            self._load_test_execution_results()
        
        # Extract coverage data
        if self.build_dir:
            self._extract_coverage_data()
        
        # Collect verification evidence
        self._collect_verification_evidence()
        
        # Analyze verification status
        self._analyze_verification_status()
        
        return self.requirement_mappings
    
    def _extract_test_cases(self) -> None:
        """Extract all test cases from test directory"""
        print("Extracting test cases...")
        
        for test_file in self.test_dir.rglob('*.cpp'):
            self._extract_test_cases_from_file(test_file)
    
    def _extract_test_cases_from_file(self, test_file: Path) -> None:
        """Extract test cases from a single test file"""
        try:
            content = test_file.read_text()
            
            # Extract test cases using various patterns
            for test_type, pattern in self.TEST_TYPE_PATTERNS.items():
                matches = re.finditer(pattern, content, re.MULTILINE | re.IGNORECASE)
                for match in matches:
                    test_name = match.group(1)
                    test_id = f"{test_file.stem}::{test_name}"
                    
                    # Extract test context for additional information
                    test_context = self._extract_test_context(content, match.start())
                    
                    # Extract requirements covered by this test
                    requirements_covered = self._extract_requirements_from_test(test_context)
                    
                    # Extract verification evidence
                    verification_evidence = self._extract_evidence_from_test(test_context)
                    
                    # Extract test parameters and expected results
                    test_params = self._extract_test_parameters(test_context)
                    expected_results = self._extract_expected_results(test_context)
                    
                    # Determine automation status
                    automation_status = self._determine_automation_status(test_context)
                    
                    test_case = TestCase(
                        test_id=test_id,
                        test_name=test_name,
                        test_file=str(test_file.relative_to(self.test_dir.parent)),
                        test_function=self._extract_test_function(test_context),
                        test_type=test_type,
                        requirements_covered=requirements_covered,
                        verification_evidence=verification_evidence,
                        test_parameters=test_params,
                        expected_results=expected_results,
                        automation_status=automation_status,
                        test_priority=self._determine_test_priority(test_context, requirements_covered)
                    )
                    
                    self.test_cases[test_id] = test_case
            
            # Also extract generic TEST_CASE and TEST_F patterns
            generic_patterns = [
                r'TEST_CASE\s*\(\s*["\']([^"\']+)["\']',
                r'TEST_F\s*\(\s*[^,]+,\s*["\']([^"\']+)["\']'
            ]
            
            for pattern in generic_patterns:
                matches = re.finditer(pattern, content, re.MULTILINE)
                for match in matches:
                    test_name = match.group(1)
                    test_id = f"{test_file.stem}::{test_name}"
                    
                    if test_id not in self.test_cases:  # Avoid duplicates
                        test_context = self._extract_test_context(content, match.start())
                        requirements_covered = self._extract_requirements_from_test(test_context)
                        verification_evidence = self._extract_evidence_from_test(test_context)
                        
                        # Determine test type from context
                        test_type = self._infer_test_type_from_context(test_context, test_name)
                        
                        test_case = TestCase(
                            test_id=test_id,
                            test_name=test_name,
                            test_file=str(test_file.relative_to(self.test_dir.parent)),
                            test_function=self._extract_test_function(test_context),
                            test_type=test_type,
                            requirements_covered=requirements_covered,
                            verification_evidence=verification_evidence,
                            test_parameters=self._extract_test_parameters(test_context),
                            expected_results=self._extract_expected_results(test_context),
                            automation_status=self._determine_automation_status(test_context),
                            test_priority=self._determine_test_priority(test_context, requirements_covered)
                        )
                        
                        self.test_cases[test_id] = test_case
        
        except Exception as e:
            print(f"Error extracting test cases from {test_file}: {e}")
    
    def _extract_requirements_from_source(self) -> None:
        """Extract requirements from source code"""
        print("Extracting requirements from source code...")
        
        for source_file in self.source_dir.rglob('*.cpp'):
            self._extract_requirements_from_file(source_file)
        
        for header_file in self.source_dir.rglob('*.h'):
            self._extract_requirements_from_file(header_file)
    
    def _extract_requirements_from_file(self, source_file: Path) -> None:
        """Extract requirements from a single source file"""
        try:
            content = source_file.read_text()
            
            for pattern_name, pattern in self.REQUIREMENT_PATTERNS.items():
                matches = re.finditer(pattern, content, re.MULTILINE)
                for match in matches:
                    req_id = match.group(1)
                    
                    if req_id not in self.requirement_mappings:
                        # Determine component and properties
                        component_info = self._determine_component_info(req_id)
                        
                        req_mapping = RequirementTestMapping(
                            requirement_id=req_id,
                            requirement_description=self._extract_requirement_description(content, match.start()),
                            requirement_type=self._determine_requirement_type(req_id),
                            dal_level=component_info.get('dal_level', 'B'),
                            safety_critical=component_info.get('safety_critical', False)
                        )
                        
                        self.requirement_mappings[req_id] = req_mapping
        
        except Exception as e:
            print(f"Error extracting requirements from {source_file}: {e}")
    
    def _build_requirement_test_mappings(self) -> None:
        """Build comprehensive requirement-to-test mappings"""
        print("Building requirement-to-test mappings...")
        
        # Map test cases to requirements
        for test_case in self.test_cases.values():
            for req_id in test_case.requirements_covered:
                if req_id in self.requirement_mappings:
                    self.requirement_mappings[req_id].test_cases.append(test_case)
        
        # Analyze missing mappings and recommend additional tests
        for req_id, mapping in self.requirement_mappings.items():
            component_info = self._determine_component_info(req_id)
            
            # Check for missing test types
            existing_test_types = set(tc.test_type for tc in mapping.test_cases)
            required_test_types = set(component_info.get('required_test_types', []))
            missing_test_types = required_test_types - existing_test_types
            
            mapping.missing_test_types = list(missing_test_types)
            
            # Generate recommendations for additional tests
            mapping.recommended_additional_tests = self._generate_test_recommendations(req_id, mapping, component_info)
    
    def _load_test_execution_results(self) -> None:
        """Load test execution results from test results directory"""
        if not self.test_results_dir or not self.test_results_dir.exists():
            return
        
        print("Loading test execution results...")
        
        # Look for various test result formats
        for result_file in self.test_results_dir.rglob('*.xml'):
            self._parse_junit_results(result_file)
        
        for result_file in self.test_results_dir.rglob('*.json'):
            self._parse_json_results(result_file)
        
        for result_file in self.test_results_dir.rglob('*.log'):
            self._parse_log_results(result_file)
    
    def _parse_junit_results(self, result_file: Path) -> None:
        """Parse JUnit XML test results"""
        try:
            tree = ET.parse(result_file)
            root = tree.getroot()
            
            for testcase in root.findall('.//testcase'):
                test_name = testcase.get('name', '')
                test_class = testcase.get('classname', '')
                execution_time = float(testcase.get('time', 0))
                
                # Construct test ID
                test_id = f"{test_class}::{test_name}" if test_class else test_name
                
                # Determine execution status
                if testcase.find('failure') is not None:
                    status = 'FAILED'
                    error_messages = [failure.text or failure.get('message', '') for failure in testcase.findall('failure')]
                elif testcase.find('error') is not None:
                    status = 'ERROR'
                    error_messages = [error.text or error.get('message', '') for error in testcase.findall('error')]
                elif testcase.find('skipped') is not None:
                    status = 'SKIPPED'
                    error_messages = []
                else:
                    status = 'PASSED'
                    error_messages = []
                
                # Create execution result
                execution_result = TestExecutionResult(
                    test_id=test_id,
                    execution_timestamp=datetime.now().isoformat(),
                    execution_status=status,
                    execution_time_ms=execution_time * 1000,  # Convert to milliseconds
                    assertions_passed=1 if status == 'PASSED' else 0,
                    assertions_failed=1 if status in ['FAILED', 'ERROR'] else 0,
                    assertions_total=1,
                    coverage_achieved={},
                    error_messages=error_messages,
                    environment_info={'result_file': str(result_file)}
                )
                
                self.test_execution_results[test_id].append(execution_result)
                
                # Update test case execution status
                if test_id in self.test_cases:
                    self.test_cases[test_id].execution_status = status
                    self.test_cases[test_id].execution_time_ms = execution_time * 1000
                    self.test_cases[test_id].last_executed = datetime.now().isoformat()
                    
                    if status == 'PASSED':
                        self.test_cases[test_id].pass_count += 1
                    else:
                        self.test_cases[test_id].fail_count += 1
                    
                    self.test_cases[test_id].total_runs += 1
        
        except Exception as e:
            print(f"Error parsing JUnit results from {result_file}: {e}")
    
    def _parse_json_results(self, result_file: Path) -> None:
        """Parse JSON test results"""
        try:
            with open(result_file, 'r') as f:
                data = json.load(f)
            
            # Handle different JSON formats
            if 'tests' in data:
                for test_info in data['tests']:
                    test_id = test_info.get('id', test_info.get('name', ''))
                    
                    execution_result = TestExecutionResult(
                        test_id=test_id,
                        execution_timestamp=test_info.get('timestamp', datetime.now().isoformat()),
                        execution_status=test_info.get('status', 'UNKNOWN'),
                        execution_time_ms=test_info.get('execution_time_ms', 0),
                        assertions_passed=test_info.get('assertions_passed', 0),
                        assertions_failed=test_info.get('assertions_failed', 0),
                        assertions_total=test_info.get('assertions_total', 0),
                        coverage_achieved=test_info.get('coverage', {}),
                        error_messages=test_info.get('errors', []),
                        warnings=test_info.get('warnings', []),
                        environment_info=test_info.get('environment', {}),
                        verification_points=test_info.get('verification_points', [])
                    )
                    
                    self.test_execution_results[test_id].append(execution_result)
        
        except Exception as e:
            print(f"Error parsing JSON results from {result_file}: {e}")
    
    def _parse_log_results(self, result_file: Path) -> None:
        """Parse log file test results"""
        try:
            content = result_file.read_text()
            
            # Look for test execution patterns in log files
            test_patterns = [
                r'TEST\s+(\S+)\s+:\s+(PASSED|FAILED|ERROR|SKIPPED)',
                r'Running\s+test\s+(\S+)\s+.*\s+(PASSED|FAILED|ERROR|SKIPPED)',
                r'\[([^\]]+)\]\s+(PASSED|FAILED|ERROR|SKIPPED)'
            ]
            
            for pattern in test_patterns:
                matches = re.finditer(pattern, content, re.MULTILINE | re.IGNORECASE)
                for match in matches:
                    test_id = match.group(1)
                    status = match.group(2).upper()
                    
                    execution_result = TestExecutionResult(
                        test_id=test_id,
                        execution_timestamp=datetime.now().isoformat(),
                        execution_status=status,
                        execution_time_ms=0,
                        assertions_passed=1 if status == 'PASSED' else 0,
                        assertions_failed=1 if status in ['FAILED', 'ERROR'] else 0,
                        assertions_total=1,
                        coverage_achieved={},
                        environment_info={'log_file': str(result_file)}
                    )
                    
                    self.test_execution_results[test_id].append(execution_result)
        
        except Exception as e:
            print(f"Error parsing log results from {result_file}: {e}")
    
    def _extract_coverage_data(self) -> None:
        """Extract coverage data from build artifacts"""
        if not self.build_dir or not self.build_dir.exists():
            return
        
        print("Extracting coverage data...")
        
        # Look for GCOV data files
        for gcno_file in self.build_dir.rglob('*.gcno'):
            gcda_file = gcno_file.with_suffix('.gcda')
            if gcda_file.exists():
                self._extract_gcov_coverage(gcno_file.parent, gcno_file.stem)
        
        # Look for LCOV reports
        for lcov_file in self.build_dir.rglob('*.info'):
            self._parse_lcov_coverage(lcov_file)
    
    def _extract_gcov_coverage(self, build_path: Path, file_stem: str) -> None:
        """Extract coverage data using GCOV"""
        try:
            # Run gcov to generate coverage report
            result = subprocess.run([
                'gcov', '-b', '-c', '-u', file_stem
            ], cwd=build_path, capture_output=True, text=True)
            
            if result.returncode == 0:
                # Parse gcov output
                self._parse_gcov_output(result.stdout, file_stem)
        
        except Exception as e:
            print(f"Error extracting GCOV coverage for {file_stem}: {e}")
    
    def _parse_gcov_output(self, gcov_output: str, file_stem: str) -> None:
        """Parse GCOV output for coverage metrics"""
        lines = gcov_output.split('\n')
        
        coverage_data = {
            'line_coverage': 0.0,
            'branch_coverage': 0.0,
            'function_coverage': 0.0
        }
        
        for line in lines:
            if 'Lines executed:' in line:
                match = re.search(r'(\d+\.\d+)%', line)
                if match:
                    coverage_data['line_coverage'] = float(match.group(1))
            elif 'Branches executed:' in line:
                match = re.search(r'(\d+\.\d+)%', line)
                if match:
                    coverage_data['branch_coverage'] = float(match.group(1))
            elif 'Functions executed:' in line:
                match = re.search(r'(\d+\.\d+)%', line)
                if match:
                    coverage_data['function_coverage'] = float(match.group(1))
        
        # Apply coverage data to relevant requirements
        for req_mapping in self.requirement_mappings.values():
            if file_stem in req_mapping.requirement_id.lower():
                req_mapping.coverage_metrics.update(coverage_data)
    
    def _parse_lcov_coverage(self, lcov_file: Path) -> None:
        """Parse LCOV coverage report"""
        try:
            content = lcov_file.read_text()
            
            # Parse LCOV format
            current_file = None
            file_coverage = {}
            
            for line in content.split('\n'):
                if line.startswith('SF:'):
                    current_file = line[3:]
                    file_coverage[current_file] = {'line_coverage': 0.0, 'branch_coverage': 0.0, 'function_coverage': 0.0}
                elif line.startswith('LH:') and current_file:
                    lines_hit = int(line[3:])
                elif line.startswith('LF:') and current_file:
                    lines_found = int(line[3:])
                    if lines_found > 0:
                        file_coverage[current_file]['line_coverage'] = (lines_hit / lines_found) * 100.0
                elif line.startswith('BRH:') and current_file:
                    branches_hit = int(line[4:])
                elif line.startswith('BRF:') and current_file:
                    branches_found = int(line[4:])
                    if branches_found > 0:
                        file_coverage[current_file]['branch_coverage'] = (branches_hit / branches_found) * 100.0
            
            # Apply coverage data to requirements
            for file_path, coverage in file_coverage.items():
                for req_mapping in self.requirement_mappings.values():
                    # Match requirements to files based on naming conventions
                    if any(comp in file_path.lower() for comp in ['fep', 'stall', 'fcc', 'afd', 'sensor'] 
                           if req_mapping.requirement_id.startswith(comp.upper())):
                        req_mapping.coverage_metrics.update(coverage)
        
        except Exception as e:
            print(f"Error parsing LCOV coverage from {lcov_file}: {e}")
    
    def _collect_verification_evidence(self) -> None:
        """Collect comprehensive verification evidence"""
        print("Collecting verification evidence...")
        
        evidence_counter = 0
        
        for req_id, mapping in self.requirement_mappings.items():
            for test_case in mapping.test_cases:
                # Create evidence from test case
                evidence = VerificationEvidence(
                    evidence_id=f"EVD-{evidence_counter:04d}",
                    evidence_type="TEST_EXECUTION",
                    requirement_id=req_id,
                    test_case_id=test_case.test_id,
                    evidence_description=f"Test execution evidence for {test_case.test_name}",
                    evidence_location=test_case.test_file,
                    verification_method="AUTOMATED_TESTING",
                    verification_result=test_case.execution_status,
                    evidence_timestamp=test_case.last_executed or datetime.now().isoformat(),
                    certification_relevance="HIGH" if mapping.safety_critical else "MEDIUM"
                )
                
                self.verification_evidence[req_id].append(evidence)
                evidence_counter += 1
                
                # Create evidence from verification assertions
                for assertion in test_case.verification_evidence:
                    evidence = VerificationEvidence(
                        evidence_id=f"EVD-{evidence_counter:04d}",
                        evidence_type="VERIFICATION_ASSERTION",
                        requirement_id=req_id,
                        test_case_id=test_case.test_id,
                        evidence_description=f"Verification assertion: {assertion}",
                        evidence_location=test_case.test_file,
                        verification_method="ASSERTION_BASED",
                        verification_result="VERIFIED",
                        evidence_timestamp=datetime.now().isoformat(),
                        certification_relevance="HIGH"
                    )
                    
                    self.verification_evidence[req_id].append(evidence)
                    evidence_counter += 1
            
            # Update verification evidence in mapping
            mapping.verification_evidence = {
                'test_execution_evidence': len([e for e in self.verification_evidence[req_id] if e.evidence_type == "TEST_EXECUTION"]),
                'assertion_evidence': len([e for e in self.verification_evidence[req_id] if e.evidence_type == "VERIFICATION_ASSERTION"]),
                'total_evidence': len(self.verification_evidence[req_id])
            }
    
    def _analyze_verification_status(self) -> None:
        """Analyze verification status for all requirements"""
        print("Analyzing verification status...")
        
        for req_id, mapping in self.requirement_mappings.items():
            # Calculate test execution summary
            mapping.test_execution_summary = self._calculate_test_execution_summary(mapping)
            
            # Determine verification status
            mapping.verification_status = self._determine_verification_status(mapping)
            
            # Determine compliance status
            mapping.compliance_status = self._determine_compliance_status(mapping)
            
            # Update last verification date
            if mapping.test_cases:
                last_dates = [tc.last_executed for tc in mapping.test_cases if tc.last_executed]
                if last_dates:
                    mapping.last_verification_date = max(last_dates)
    
    def _calculate_test_execution_summary(self, mapping: RequirementTestMapping) -> Dict:
        """Calculate test execution summary for a requirement"""
        summary = {
            'total_tests': len(mapping.test_cases),
            'passed_tests': 0,
            'failed_tests': 0,
            'skipped_tests': 0,
            'total_executions': 0,
            'success_rate': 0.0,
            'average_execution_time': 0.0,
            'last_execution': '',
            'test_types_covered': set(),
            'automation_coverage': 0.0
        }
        
        total_time = 0.0
        automated_tests = 0
        
        for test_case in mapping.test_cases:
            summary['test_types_covered'].add(test_case.test_type)
            summary['total_executions'] += test_case.total_runs
            
            if test_case.execution_status == 'PASSED':
                summary['passed_tests'] += 1
            elif test_case.execution_status in ['FAILED', 'ERROR']:
                summary['failed_tests'] += 1
            elif test_case.execution_status == 'SKIPPED':
                summary['skipped_tests'] += 1
            
            total_time += test_case.execution_time_ms
            
            if test_case.automation_status == 'AUTOMATED':
                automated_tests += 1
            
            if test_case.last_executed and (not summary['last_execution'] or test_case.last_executed > summary['last_execution']):
                summary['last_execution'] = test_case.last_executed
        
        if summary['total_tests'] > 0:
            summary['success_rate'] = (summary['passed_tests'] / summary['total_tests']) * 100.0
            summary['average_execution_time'] = total_time / summary['total_tests']
            summary['automation_coverage'] = (automated_tests / summary['total_tests']) * 100.0
        
        summary['test_types_covered'] = list(summary['test_types_covered'])
        
        return summary
    
    def _determine_verification_status(self, mapping: RequirementTestMapping) -> str:
        """Determine verification status for a requirement"""
        component_info = self._determine_component_info(mapping.requirement_id)
        
        # Check minimum test requirements
        min_tests = component_info.get('min_tests_per_requirement', 1)
        if len(mapping.test_cases) < min_tests:
            return "INSUFFICIENT_TESTS"
        
        # Check required test types
        required_types = set(component_info.get('required_test_types', []))
        covered_types = set(tc.test_type for tc in mapping.test_cases)
        if not required_types.issubset(covered_types):
            return "MISSING_TEST_TYPES"
        
        # Check test execution status
        failed_tests = [tc for tc in mapping.test_cases if tc.execution_status in ['FAILED', 'ERROR']]
        if failed_tests:
            return "TEST_FAILURES"
        
        # Check coverage requirements
        mcdc_required = component_info.get('mcdc_coverage_required', 0.0)
        if mcdc_required > 0:
            actual_mcdc = mapping.coverage_metrics.get('mcdc_coverage', 0.0)
            if actual_mcdc < mcdc_required:
                return "INSUFFICIENT_COVERAGE"
        
        # Check if all tests have been executed
        unexecuted_tests = [tc for tc in mapping.test_cases if tc.execution_status == 'UNKNOWN']
        if unexecuted_tests:
            return "PENDING_EXECUTION"
        
        return "VERIFIED"
    
    def _determine_compliance_status(self, mapping: RequirementTestMapping) -> str:
        """Determine compliance status for a requirement"""
        if mapping.verification_status == "VERIFIED":
            # Additional checks for DAL A compliance
            if mapping.dal_level == "A":
                # Check verification evidence completeness
                if mapping.verification_evidence.get('total_evidence', 0) < 3:
                    return "PARTIAL_COMPLIANCE"
                
                # Check MC/DC coverage for safety-critical requirements
                if mapping.safety_critical:
                    mcdc_coverage = mapping.coverage_metrics.get('mcdc_coverage', 0.0)
                    if mcdc_coverage < 100.0:
                        return "PARTIAL_COMPLIANCE"
            
            return "COMPLIANT"
        else:
            return "NON_COMPLIANT"
    
    # Utility methods for extracting information from test content
    
    def _extract_test_context(self, content: str, start_pos: int, context_lines: int = 50) -> str:
        """Extract context around a test case"""
        lines = content.split('\n')
        start_line = content[:start_pos].count('\n')
        
        context_start = max(0, start_line - 10)
        context_end = min(len(lines), start_line + context_lines)
        
        return '\n'.join(lines[context_start:context_end])
    
    def _extract_requirements_from_test(self, test_context: str) -> List[str]:
        """Extract requirements referenced in test context"""
        requirements = []
        
        for pattern in self.REQUIREMENT_PATTERNS.values():
            matches = re.findall(pattern, test_context)
            requirements.extend(matches)
        
        return list(set(requirements))
    
    def _extract_evidence_from_test(self, test_context: str) -> List[str]:
        """Extract verification evidence from test context"""
        evidence = []
        
        for evidence_type, pattern in self.EVIDENCE_PATTERNS.items():
            matches = re.findall(pattern, test_context)
            for match in matches:
                evidence.append(f"{evidence_type}: {match}")
        
        return evidence
    
    def _extract_test_parameters(self, test_context: str) -> Dict:
        """Extract test parameters from test context"""
        parameters = {}
        
        # Look for parameter definitions
        param_patterns = [
            r'const\s+\w+\s+(\w+)\s*=\s*([^;]+);',
            r'auto\s+(\w+)\s*=\s*([^;]+);',
            r'(\w+)\s*=\s*([^;]+);'
        ]
        
        for pattern in param_patterns:
            matches = re.finditer(pattern, test_context)
            for match in matches:
                param_name = match.group(1)
                param_value = match.group(2).strip()
                parameters[param_name] = param_value
        
        return parameters
    
    def _extract_expected_results(self, test_context: str) -> List[str]:
        """Extract expected results from test context"""
        expected = []
        
        # Look for expected result patterns
        expected_patterns = [
            r'EXPECT_[A-Z_]+\s*\([^)]+\)',
            r'ASSERT_[A-Z_]+\s*\([^)]+\)',
            r'// Expected:\s*([^\n]+)',
            r'/\* Expected:\s*([^*]+)\*/'
        ]
        
        for pattern in expected_patterns:
            matches = re.findall(pattern, test_context)
            expected.extend(matches)
        
        return expected
    
    def _extract_test_function(self, test_context: str) -> str:
        """Extract the main test function name"""
        # Look for function under test
        function_patterns = [
            r'(\w+)\s*\([^)]*\)\s*;',  # Function calls
            r'auto\s+result\s*=\s*(\w+)\s*\(',  # Result assignments
            r'(\w+)\s*\([^)]*\)\s*\{'  # Function definitions
        ]
        
        for pattern in function_patterns:
            match = re.search(pattern, test_context)
            if match:
                return match.group(1)
        
        return "unknown"
    
    def _determine_automation_status(self, test_context: str) -> str:
        """Determine if test is automated or manual"""
        manual_indicators = ['manual', 'Manual', 'MANUAL', 'interactive', 'Interactive']
        
        for indicator in manual_indicators:
            if indicator in test_context:
                return "MANUAL"
        
        return "AUTOMATED"
    
    def _determine_test_priority(self, test_context: str, requirements_covered: List[str]) -> str:
        """Determine test priority based on context and requirements"""
        high_priority_indicators = ['critical', 'safety', 'dal_a', 'emergency']
        
        for indicator in high_priority_indicators:
            if indicator.lower() in test_context.lower():
                return "HIGH"
        
        # Check if covering safety-critical requirements
        for req_id in requirements_covered:
            if req_id in self.requirement_mappings:
                if self.requirement_mappings[req_id].safety_critical:
                    return "HIGH"
        
        return "NORMAL"
    
    def _infer_test_type_from_context(self, test_context: str, test_name: str) -> str:
        """Infer test type from context and name"""
        test_name_lower = test_name.lower()
        test_context_lower = test_context.lower()
        
        if 'mcdc' in test_name_lower or 'mc_dc' in test_context_lower:
            return "MCDC"
        elif 'integration' in test_name_lower or 'integration' in test_context_lower:
            return "INTEGRATION"
        elif 'timing' in test_name_lower or 'timing' in test_context_lower:
            return "TIMING"
        elif 'boundary' in test_name_lower or 'boundary' in test_context_lower:
            return "BOUNDARY"
        elif 'fault' in test_name_lower or 'fault' in test_context_lower:
            return "FAULT_INJECTION"
        elif 'certification' in test_name_lower or 'certification' in test_context_lower:
            return "CERTIFICATION"
        elif 'redundancy' in test_name_lower or 'redundancy' in test_context_lower:
            return "REDUNDANCY"
        elif 'functional' in test_name_lower or 'functional' in test_context_lower:
            return "FUNCTIONAL"
        elif 'data' in test_name_lower and 'validation' in test_name_lower:
            return "DATA_VALIDATION"
        else:
            return "UNIT"
    
    def _determine_component_info(self, req_id: str) -> Dict:
        """Determine component information for a requirement"""
        for comp_key, comp_info in self.DAL_A_TEST_REQUIREMENTS.items():
            if req_id.startswith(comp_info['requirement_prefix']):
                return {
                    'component': comp_key,
                    'dal_level': 'A' if comp_info['safety_critical'] else 'B',
                    'safety_critical': comp_info['safety_critical'],
                    'required_test_types': comp_info['required_test_types'],
                    'min_tests_per_requirement': comp_info['min_tests_per_requirement'],
                    'mcdc_coverage_required': comp_info['mcdc_coverage_required']
                }
        
        return {
            'component': 'unknown',
            'dal_level': 'B',
            'safety_critical': False,
            'required_test_types': ['UNIT'],
            'min_tests_per_requirement': 1,
            'mcdc_coverage_required': 0.0
        }
    
    def _determine_requirement_type(self, req_id: str) -> str:
        """Determine requirement type from ID"""
        if '-1.' in req_id:
            return "FUNCTIONAL"
        elif '-2.' in req_id:
            return "PERFORMANCE"
        elif '-3.' in req_id:
            return "SAFETY"
        elif '-4.' in req_id:
            return "VERIFICATION"
        else:
            return "FUNCTIONAL"
    
    def _extract_requirement_description(self, content: str, position: int) -> str:
        """Extract requirement description from nearby comments"""
        lines = content[:position].split('\n')
        description_lines = []
        
        for i in range(len(lines) - 1, max(0, len(lines) - 10), -1):
            line = lines[i].strip()
            if line.startswith('//') or line.startswith('/*') or line.startswith('*'):
                cleaned = re.sub(r'^[\/\*\s]*', '', line)
                cleaned = re.sub(r'\*\/$', '', cleaned)
                if cleaned and not cleaned.startswith('AP_REQUIREMENT_TRACE'):
                    description_lines.insert(0, cleaned)
            elif line == '':
                continue
            else:
                break
        
        return ' '.join(description_lines) if description_lines else "No description available"
    
    def _generate_test_recommendations(self, req_id: str, mapping: RequirementTestMapping, component_info: Dict) -> List[str]:
        """Generate recommendations for additional tests"""
        recommendations = []
        
        # Check for missing test types
        for missing_type in mapping.missing_test_types:
            recommendations.append(f"Add {missing_type} test for requirement {req_id}")
        
        # Check test coverage adequacy
        if len(mapping.test_cases) < component_info['min_tests_per_requirement']:
            needed = component_info['min_tests_per_requirement'] - len(mapping.test_cases)
            recommendations.append(f"Add {needed} more test case(s) for requirement {req_id}")
        
        # Check for boundary conditions
        has_boundary_test = any(tc.test_type == 'BOUNDARY' for tc in mapping.test_cases)
        if not has_boundary_test and mapping.requirement_type in ['PERFORMANCE', 'SAFETY']:
            recommendations.append(f"Add boundary condition tests for requirement {req_id}")
        
        # Check for negative test cases
        has_negative_test = any('negative' in tc.test_name.lower() or 'error' in tc.test_name.lower() for tc in mapping.test_cases)
        if not has_negative_test:
            recommendations.append(f"Add negative test cases for requirement {req_id}")
        
        return recommendations
    
    def generate_mapping_report(self, output_file: str) -> None:
        """Generate comprehensive requirement-to-test mapping report"""
        report = {
            'metadata': {
                'tool': 'Requirement-to-Test Mapping and Verification Status Tracker',
                'version': '1.0.0',
                'timestamp': datetime.now().isoformat(),
                'standard': 'DO-178C DAL A',
                'analysis_type': 'Requirement-Test Mapping and Verification Tracking',
                'source_directory': str(self.source_dir),
                'test_directory': str(self.test_dir),
                'build_directory': str(self.build_dir) if self.build_dir else 'Not provided',
                'test_results_directory': str(self.test_results_dir) if self.test_results_dir else 'Not provided'
            },
            'summary': self._generate_mapping_summary(),
            'requirement_mappings': {},
            'test_cases': {},
            'verification_evidence': {},
            'execution_results': {},
            'compliance_assessment': self._generate_compliance_assessment(),
            'recommendations': self._generate_mapping_recommendations()
        }
        
        # Add requirement mappings
        for req_id, mapping in self.requirement_mappings.items():
            report['requirement_mappings'][req_id] = {
                'requirement_id': mapping.requirement_id,
                'requirement_description': mapping.requirement_description,
                'requirement_type': mapping.requirement_type,
                'dal_level': mapping.dal_level,
                'safety_critical': mapping.safety_critical,
                'test_cases': [tc.test_id for tc in mapping.test_cases],
                'coverage_metrics': mapping.coverage_metrics,
                'verification_status': mapping.verification_status,
                'verification_evidence': mapping.verification_evidence,
                'test_execution_summary': mapping.test_execution_summary,
                'compliance_status': mapping.compliance_status,
                'last_verification_date': mapping.last_verification_date,
                'missing_test_types': mapping.missing_test_types,
                'recommended_additional_tests': mapping.recommended_additional_tests
            }
        
        # Add test cases
        for test_id, test_case in self.test_cases.items():
            report['test_cases'][test_id] = {
                'test_id': test_case.test_id,
                'test_name': test_case.test_name,
                'test_file': test_case.test_file,
                'test_function': test_case.test_function,
                'test_type': test_case.test_type,
                'requirements_covered': test_case.requirements_covered,
                'execution_status': test_case.execution_status,
                'execution_time_ms': test_case.execution_time_ms,
                'last_executed': test_case.last_executed,
                'pass_count': test_case.pass_count,
                'fail_count': test_case.fail_count,
                'total_runs': test_case.total_runs,
                'verification_evidence': test_case.verification_evidence,
                'coverage_data': test_case.coverage_data,
                'test_parameters': test_case.test_parameters,
                'expected_results': test_case.expected_results,
                'test_priority': test_case.test_priority,
                'automation_status': test_case.automation_status
            }
        
        # Add verification evidence
        for req_id, evidence_list in self.verification_evidence.items():
            report['verification_evidence'][req_id] = [
                {
                    'evidence_id': ev.evidence_id,
                    'evidence_type': ev.evidence_type,
                    'requirement_id': ev.requirement_id,
                    'test_case_id': ev.test_case_id,
                    'evidence_description': ev.evidence_description,
                    'evidence_location': ev.evidence_location,
                    'verification_method': ev.verification_method,
                    'verification_result': ev.verification_result,
                    'evidence_timestamp': ev.evidence_timestamp,
                    'certification_relevance': ev.certification_relevance
                }
                for ev in evidence_list
            ]
        
        # Add execution results
        for test_id, results_list in self.test_execution_results.items():
            report['execution_results'][test_id] = [
                {
                    'execution_timestamp': result.execution_timestamp,
                    'execution_status': result.execution_status,
                    'execution_time_ms': result.execution_time_ms,
                    'assertions_passed': result.assertions_passed,
                    'assertions_failed': result.assertions_failed,
                    'assertions_total': result.assertions_total,
                    'coverage_achieved': result.coverage_achieved,
                    'error_messages': result.error_messages,
                    'warnings': result.warnings,
                    'verification_points': result.verification_points
                }
                for result in results_list
            ]
        
        # Write JSON report
        with open(output_file, 'w') as f:
            json.dump(report, f, indent=2)
        
        # Generate additional report formats
        self._generate_mapping_html_report(output_file.replace('.json', '_mapping.html'))
        self._generate_mapping_csv_report(output_file.replace('.json', '_mapping.csv'))
        self._generate_mapping_text_summary(output_file.replace('.json', '_summary.txt'))
        
        print(f"Requirement-to-test mapping report generated: {output_file}")
        print(f"HTML mapping report generated: {output_file.replace('.json', '_mapping.html')}")
        print(f"CSV mapping report generated: {output_file.replace('.json', '_mapping.csv')}")
        print(f"Text summary generated: {output_file.replace('.json', '_summary.txt')}")
    
    def _generate_mapping_summary(self) -> Dict:
        """Generate summary of requirement-to-test mapping analysis"""
        total_requirements = len(self.requirement_mappings)
        verified_requirements = sum(1 for m in self.requirement_mappings.values() if m.verification_status == "VERIFIED")
        compliant_requirements = sum(1 for m in self.requirement_mappings.values() if m.compliance_status == "COMPLIANT")
        
        total_tests = len(self.test_cases)
        passed_tests = sum(1 for tc in self.test_cases.values() if tc.execution_status == "PASSED")
        failed_tests = sum(1 for tc in self.test_cases.values() if tc.execution_status in ["FAILED", "ERROR"])
        
        safety_critical_reqs = sum(1 for m in self.requirement_mappings.values() if m.safety_critical)
        verified_safety_critical = sum(1 for m in self.requirement_mappings.values() 
                                     if m.safety_critical and m.verification_status == "VERIFIED")
        
        automated_tests = sum(1 for tc in self.test_cases.values() if tc.automation_status == "AUTOMATED")
        
        return {
            'total_requirements': total_requirements,
            'verified_requirements': verified_requirements,
            'compliant_requirements': compliant_requirements,
            'verification_percentage': (verified_requirements / total_requirements * 100) if total_requirements > 0 else 0,
            'compliance_percentage': (compliant_requirements / total_requirements * 100) if total_requirements > 0 else 0,
            'total_test_cases': total_tests,
            'passed_tests': passed_tests,
            'failed_tests': failed_tests,
            'test_success_rate': (passed_tests / total_tests * 100) if total_tests > 0 else 0,
            'safety_critical_requirements': safety_critical_reqs,
            'verified_safety_critical': verified_safety_critical,
            'safety_critical_verification_rate': (verified_safety_critical / safety_critical_reqs * 100) if safety_critical_reqs > 0 else 100,
            'automated_tests': automated_tests,
            'automation_rate': (automated_tests / total_tests * 100) if total_tests > 0 else 0,
            'total_verification_evidence': sum(len(evidence) for evidence in self.verification_evidence.values()),
            'requirements_without_tests': len([m for m in self.requirement_mappings.values() if not m.test_cases]),
            'tests_without_requirements': len([tc for tc in self.test_cases.values() if not tc.requirements_covered])
        }
    
    def _generate_compliance_assessment(self) -> Dict:
        """Generate compliance assessment"""
        summary = self._generate_mapping_summary()
        
        return {
            'overall_compliance_status': 'COMPLIANT' if summary['compliance_percentage'] >= 100 else 'NON_COMPLIANT',
            'verification_complete': summary['verification_percentage'] >= 100,
            'safety_critical_verified': summary['safety_critical_verification_rate'] >= 100,
            'test_execution_successful': summary['test_success_rate'] >= 95,  # Allow 5% tolerance
            'automation_adequate': summary['automation_rate'] >= 80,  # Recommend 80% automation
            'traceability_gaps': {
                'requirements_without_tests': summary['requirements_without_tests'],
                'tests_without_requirements': summary['tests_without_requirements'],
                'failed_tests': summary['failed_tests']
            },
            'certification_readiness': self._assess_certification_readiness(summary)
        }
    
    def _assess_certification_readiness(self, summary: Dict) -> bool:
        """Assess if the system is ready for certification"""
        return (summary['compliance_percentage'] >= 100 and
                summary['verification_percentage'] >= 100 and
                summary['safety_critical_verification_rate'] >= 100 and
                summary['test_success_rate'] >= 95 and
                summary['requirements_without_tests'] == 0)
    
    def _generate_mapping_recommendations(self) -> List[str]:
        """Generate recommendations for improving mapping and verification"""
        recommendations = []
        summary = self._generate_mapping_summary()
        
        if summary['requirements_without_tests'] > 0:
            recommendations.append(f"Add test cases for {summary['requirements_without_tests']} requirements without tests")
        
        if summary['tests_without_requirements'] > 0:
            recommendations.append(f"Link {summary['tests_without_requirements']} orphaned test cases to requirements")
        
        if summary['failed_tests'] > 0:
            recommendations.append(f"Fix {summary['failed_tests']} failing test cases")
        
        if summary['verification_percentage'] < 100:
            recommendations.append(f"Complete verification for {summary['total_requirements'] - summary['verified_requirements']} requirements")
        
        if summary['automation_rate'] < 80:
            recommendations.append(f"Automate {summary['total_test_cases'] - summary['automated_tests']} manual test cases")
        
        if summary['safety_critical_verification_rate'] < 100:
            recommendations.append(f"Complete verification for {summary['safety_critical_requirements'] - summary['verified_safety_critical']} safety-critical requirements")
        
        # Add specific recommendations for missing test types
        for req_id, mapping in self.requirement_mappings.items():
            if mapping.missing_test_types:
                recommendations.extend(mapping.recommended_additional_tests)
        
        return recommendations[:10]  # Limit to top 10 recommendations
    
    def _generate_mapping_html_report(self, html_file: str) -> None:
        """Generate HTML report for requirement-to-test mapping"""
        summary = self._generate_mapping_summary()
        compliance = self._generate_compliance_assessment()
        
        html_content = f"""
<!DOCTYPE html>
<html>
<head>
    <title>Requirement-to-Test Mapping Report</title>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 40px; }}
        .header {{ background-color: #2c3e50; color: white; padding: 20px; text-align: center; }}
        .summary {{ background-color: #ecf0f1; padding: 15px; margin: 20px 0; border-radius: 5px; }}
        .requirement {{ margin: 10px 0; border: 1px solid #bdc3c7; border-radius: 5px; }}
        .requirement-header {{ background-color: #3498db; color: white; padding: 10px; font-weight: bold; }}
        .requirement-body {{ padding: 15px; }}
        .test-case {{ margin: 5px 0; padding: 5px; background-color: #f8f9fa; border-radius: 3px; }}
        .metric {{ display: inline-block; margin: 10px; padding: 10px; background-color: #f8f9fa; border-radius: 3px; }}
        .pass {{ color: #27ae60; font-weight: bold; }}
        .fail {{ color: #e74c3c; font-weight: bold; }}
        .warning {{ color: #f39c12; font-weight: bold; }}
        .progress-bar {{ width: 200px; background-color: #f0f0f0; border-radius: 10px; overflow: hidden; display: inline-block; }}
        .progress-fill {{ height: 20px; background-color: #4CAF50; text-align: center; line-height: 20px; color: white; font-size: 12px; }}
        table {{ width: 100%; border-collapse: collapse; margin: 10px 0; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #f2f2f2; }}
    </style>
</head>
<body>
    <div class="header">
        <h1>Requirement-to-Test Mapping Report</h1>
        <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
        <p>Standard: DO-178C DAL A - Requirement-Test Mapping and Verification</p>
    </div>

    <div class="summary">
        <h2>Mapping Summary</h2>
        <div class="metric">
            <strong>Verification Coverage:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['verification_percentage']}%">{summary['verification_percentage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Compliance Rate:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['compliance_percentage']}%">{summary['compliance_percentage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Test Success Rate:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['test_success_rate']}%">{summary['test_success_rate']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Automation Rate:</strong>
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['automation_rate']}%">{summary['automation_rate']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Certification Ready:</strong>
            <span class="{'pass' if compliance['certification_readiness'] else 'fail'}">
                {'YES' if compliance['certification_readiness'] else 'NO'}
            </span>
        </div>
    </div>
"""
        
        # Add requirement details
        for req_id, mapping in self.requirement_mappings.items():
            status_class = 'pass' if mapping.compliance_status == 'COMPLIANT' else 'fail'
            
            html_content += f"""
    <div class="requirement">
        <div class="requirement-header">{mapping.requirement_id} - {mapping.requirement_description[:100]}...</div>
        <div class="requirement-body">
            <div class="metric">
                <strong>Type:</strong> {mapping.requirement_type}
            </div>
            <div class="metric">
                <strong>DAL Level:</strong> {mapping.dal_level}
            </div>
            <div class="metric">
                <strong>Safety Critical:</strong> {'YES' if mapping.safety_critical else 'NO'}
            </div>
            <div class="metric">
                <strong>Verification Status:</strong> {mapping.verification_status}
            </div>
            <div class="metric">
                <strong>Compliance:</strong> <span class="{status_class}">{mapping.compliance_status}</span>
            </div>
            
            <h4>Test Cases ({len(mapping.test_cases)})</h4>
"""
            
            for test_case in mapping.test_cases:
                test_status_class = 'pass' if test_case.execution_status == 'PASSED' else 'fail'
                html_content += f"""
            <div class="test-case">
                <strong>{test_case.test_name}</strong> ({test_case.test_type})
                - Status: <span class="{test_status_class}">{test_case.execution_status}</span>
                - File: {test_case.test_file}
            </div>
"""
            
            if mapping.missing_test_types:
                html_content += f"""
            <div class="warning">
                <strong>Missing Test Types:</strong> {', '.join(mapping.missing_test_types)}
            </div>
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
    
    def _generate_mapping_csv_report(self, csv_file: str) -> None:
        """Generate CSV report for requirement-to-test mapping"""
        import csv
        
        with open(csv_file, 'w', newline='') as csvfile:
            fieldnames = [
                'Requirement_ID', 'Requirement_Description', 'Requirement_Type',
                'DAL_Level', 'Safety_Critical', 'Test_Cases_Count',
                'Test_Types_Covered', 'Missing_Test_Types', 'Verification_Status',
                'Compliance_Status', 'Coverage_Line', 'Coverage_Branch', 'Coverage_MCDC',
                'Test_Success_Rate', 'Last_Verification_Date', 'Evidence_Count'
            ]
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            writer.writeheader()
            
            for req_id, mapping in self.requirement_mappings.items():
                test_types = list(set(tc.test_type for tc in mapping.test_cases))
                test_success_rate = 0.0
                if mapping.test_cases:
                    passed = sum(1 for tc in mapping.test_cases if tc.execution_status == 'PASSED')
                    test_success_rate = (passed / len(mapping.test_cases)) * 100.0
                
                writer.writerow({
                    'Requirement_ID': mapping.requirement_id,
                    'Requirement_Description': mapping.requirement_description,
                    'Requirement_Type': mapping.requirement_type,
                    'DAL_Level': mapping.dal_level,
                    'Safety_Critical': 'YES' if mapping.safety_critical else 'NO',
                    'Test_Cases_Count': len(mapping.test_cases),
                    'Test_Types_Covered': '; '.join(test_types),
                    'Missing_Test_Types': '; '.join(mapping.missing_test_types),
                    'Verification_Status': mapping.verification_status,
                    'Compliance_Status': mapping.compliance_status,
                    'Coverage_Line': f"{mapping.coverage_metrics.get('line_coverage', 0):.1f}%",
                    'Coverage_Branch': f"{mapping.coverage_metrics.get('branch_coverage', 0):.1f}%",
                    'Coverage_MCDC': f"{mapping.coverage_metrics.get('mcdc_coverage', 0):.1f}%",
                    'Test_Success_Rate': f"{test_success_rate:.1f}%",
                    'Last_Verification_Date': mapping.last_verification_date,
                    'Evidence_Count': mapping.verification_evidence.get('total_evidence', 0)
                })
    
    def _generate_mapping_text_summary(self, summary_file: str) -> None:
        """Generate text summary for requirement-to-test mapping"""
        summary = self._generate_mapping_summary()
        compliance = self._generate_compliance_assessment()
        recommendations = self._generate_mapping_recommendations()
        
        with open(summary_file, 'w') as f:
            f.write("Requirement-to-Test Mapping and Verification Summary\n")
            f.write("=" * 60 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Standard: DO-178C Design Assurance Level A\n")
            f.write(f"Analysis Type: Requirement-Test Mapping and Verification Tracking\n\n")
            
            f.write("SUMMARY METRICS:\n")
            f.write(f"  - Total Requirements: {summary['total_requirements']}\n")
            f.write(f"  - Verified Requirements: {summary['verified_requirements']}\n")
            f.write(f"  - Compliant Requirements: {summary['compliant_requirements']}\n")
            f.write(f"  - Verification Coverage: {summary['verification_percentage']:.1f}%\n")
            f.write(f"  - Compliance Rate: {summary['compliance_percentage']:.1f}%\n\n")
            
            f.write("TEST EXECUTION METRICS:\n")
            f.write(f"  - Total Test Cases: {summary['total_test_cases']}\n")
            f.write(f"  - Passed Tests: {summary['passed_tests']}\n")
            f.write(f"  - Failed Tests: {summary['failed_tests']}\n")
            f.write(f"  - Test Success Rate: {summary['test_success_rate']:.1f}%\n")
            f.write(f"  - Automation Rate: {summary['automation_rate']:.1f}%\n\n")
            
            f.write("SAFETY-CRITICAL ANALYSIS:\n")
            f.write(f"  - Safety-Critical Requirements: {summary['safety_critical_requirements']}\n")
            f.write(f"  - Verified Safety-Critical: {summary['verified_safety_critical']}\n")
            f.write(f"  - Safety-Critical Verification Rate: {summary['safety_critical_verification_rate']:.1f}%\n\n")
            
            f.write("TRACEABILITY GAPS:\n")
            f.write(f"  - Requirements Without Tests: {summary['requirements_without_tests']}\n")
            f.write(f"  - Tests Without Requirements: {summary['tests_without_requirements']}\n")
            f.write(f"  - Total Verification Evidence: {summary['total_verification_evidence']}\n\n")
            
            f.write("COMPLIANCE ASSESSMENT:\n")
            f.write(f"  - Overall Compliance: {compliance['overall_compliance_status']}\n")
            f.write(f"  - Verification Complete: {'YES' if compliance['verification_complete'] else 'NO'}\n")
            f.write(f"  - Safety-Critical Verified: {'YES' if compliance['safety_critical_verified'] else 'NO'}\n")
            f.write(f"  - Test Execution Successful: {'YES' if compliance['test_execution_successful'] else 'NO'}\n")
            f.write(f"  - Certification Ready: {'YES' if compliance['certification_readiness'] else 'NO'}\n\n")
            
            if recommendations:
                f.write("RECOMMENDATIONS:\n")
                for i, rec in enumerate(recommendations, 1):
                    f.write(f"  {i}. {rec}\n")

def main():
    parser = argparse.ArgumentParser(
        description='Requirement-to-Test Mapping and Verification Status Tracker for DO-178C DAL A'
    )
    parser.add_argument('--source-dir', required=True, help='Source code directory')
    parser.add_argument('--test-dir', required=True, help='Test directory')
    parser.add_argument('--build-dir', help='Build directory with coverage data (optional)')
    parser.add_argument('--test-results', help='Test results directory (optional)')
    parser.add_argument('--output', default='test_mapping_report.json', help='Output report file')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.source_dir):
        print(f"Error: Source directory '{args.source_dir}' does not exist")
        sys.exit(1)
    
    if not os.path.exists(args.test_dir):
        print(f"Error: Test directory '{args.test_dir}' does not exist")
        sys.exit(1)
    
    tracker = RequirementTestMappingTracker(args.source_dir, args.test_dir, args.build_dir, args.test_results)
    tracker.analyze_requirement_test_mapping()
    tracker.generate_mapping_report(args.output)
    
    # Print final status
    summary = tracker._generate_mapping_summary()
    compliance = tracker._generate_compliance_assessment()
    
    if compliance['certification_readiness']:
        print("\n[PASS] Requirement-to-test mapping analysis completed successfully")
        print("\nMAPPING STATUS: COMPLETE")
        print("   - All requirements have adequate test coverage")
        print("   - Verification evidence is comprehensive")
        print("   - Ready for certification submission")
        sys.exit(0)
    else:
        print(f"\n[FAIL] Requirement-to-test mapping analysis found issues")
        print("\nMAPPING STATUS: INCOMPLETE")
        print(f"   - Verification coverage: {summary['verification_percentage']:.1f}%")
        print(f"   - Compliance rate: {summary['compliance_percentage']:.1f}%")
        print(f"   - Requirements without tests: {summary['requirements_without_tests']}")
        print(f"   - Failed tests: {summary['failed_tests']}")
        
        recommendations = tracker._generate_mapping_recommendations()
        if recommendations:
            print("\nRequired Actions:")
            for i, rec in enumerate(recommendations[:5], 1):
                print(f"   {i}. {rec}")
        
        sys.exit(1)

if __name__ == '__main__':
    main()