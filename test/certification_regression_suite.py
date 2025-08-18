#!/usr/bin/env python3
"""
Certification-Grade Regression Test Automation Suite for DO-178C

This suite provides comprehensive regression testing capabilities with full
traceability, configuration management, and certification evidence generation
for DAL A avionics software.
"""

import argparse
import json
import os
import sys
import subprocess
import hashlib
import datetime
import shutil
import threading
import queue
import time
from pathlib import Path
from typing import Dict, List, Tuple, Optional, Set, Any
from dataclasses import dataclass, field
from enum import Enum
import xml.etree.ElementTree as ET
import yaml
import sqlite3
import smtplib
from email.mime.text import MIMEText
from email.mime.multipart import MIMEMultipart

# Test result status
class TestStatus(Enum):
    NOT_RUN = "not_run"
    RUNNING = "running"
    PASSED = "passed"
    FAILED = "failed"
    SKIPPED = "skipped"
    TIMEOUT = "timeout"
    ERROR = "error"

# Test priority levels
class TestPriority(Enum):
    CRITICAL = 1  # Safety-critical tests
    HIGH = 2      # Important functionality
    MEDIUM = 3    # Standard tests
    LOW = 4       # Non-critical tests

@dataclass
class TestConfiguration:
    """Configuration for regression test execution"""
    # Build configuration
    build_directory: str
    source_directory: str
    test_directory: str
    
    # Test selection
    test_suites: List[str] = field(default_factory=list)
    test_patterns: List[str] = field(default_factory=list)
    exclude_patterns: List[str] = field(default_factory=list)
    
    # Execution configuration
    parallel_jobs: int = 4
    timeout_seconds: int = 300
    retry_failed: int = 1
    stop_on_failure: bool = False
    
    # Coverage configuration
    enable_coverage: bool = True
    coverage_threshold: float = 100.0  # DAL A requires 100%
    mcdc_analysis: bool = True
    
    # Certification configuration
    dal_level: str = "A"
    generate_evidence: bool = True
    trace_requirements: bool = True
    
    # Environment configuration
    environment_variables: Dict[str, str] = field(default_factory=dict)
    setup_commands: List[str] = field(default_factory=list)
    teardown_commands: List[str] = field(default_factory=list)
    
    # Notification configuration
    email_notifications: bool = False
    email_recipients: List[str] = field(default_factory=list)
    slack_webhook: Optional[str] = None

@dataclass
class TestCase:
    """Individual test case with metadata"""
    id: str
    name: str
    suite: str
    executable: str
    
    # Test metadata
    priority: TestPriority = TestPriority.MEDIUM
    requirements: List[str] = field(default_factory=list)
    components: List[str] = field(default_factory=list)
    dal_level: str = "A"
    
    # Execution data
    status: TestStatus = TestStatus.NOT_RUN
    start_time: Optional[datetime.datetime] = None
    end_time: Optional[datetime.datetime] = None
    duration: float = 0.0
    
    # Results
    stdout: str = ""
    stderr: str = ""
    exit_code: Optional[int] = None
    coverage_data: Optional[Dict[str, Any]] = None
    
    # History
    last_run_hash: Optional[str] = None
    consecutive_failures: int = 0
    total_runs: int = 0
    total_failures: int = 0

@dataclass
class RegressionTestResult:
    """Result of a complete regression test run"""
    run_id: str
    start_time: datetime.datetime
    end_time: Optional[datetime.datetime] = None
    
    # Test results
    total_tests: int = 0
    passed_tests: int = 0
    failed_tests: int = 0
    skipped_tests: int = 0
    error_tests: int = 0
    
    # Coverage results
    line_coverage: float = 0.0
    branch_coverage: float = 0.0
    mcdc_coverage: float = 0.0
    
    # Detailed results
    test_results: Dict[str, TestCase] = field(default_factory=dict)
    
    # Configuration
    configuration: Optional[TestConfiguration] = None
    
    # Certification data
    certification_ready: bool = False
    dal_compliance: bool = False
    evidence_generated: bool = False

class TestDiscovery:
    """Discovers and catalogs available tests"""
    
    def __init__(self, config: TestConfiguration):
        self.config = config
        self.test_catalog: Dict[str, TestCase] = {}
        
    def discover_tests(self) -> Dict[str, TestCase]:
        """Discover all available tests"""
        print("Discovering tests...")
        
        # Discover unit tests
        self._discover_unit_tests()
        
        # Discover integration tests
        self._discover_integration_tests()
        
        # Discover system tests
        self._discover_system_tests()
        
        # Discover certification tests
        self._discover_certification_tests()
        
        # Apply filters
        self._apply_filters()
        
        print(f"Discovered {len(self.test_catalog)} tests")
        return self.test_catalog
    
    def _discover_unit_tests(self):
        """Discover unit tests using CTest"""
        try:
            # Run ctest to list tests
            result = subprocess.run(
                ["ctest", "-N", "--test-dir", self.config.build_directory],
                capture_output=True,
                text=True
            )
            
            if result.returncode == 0:
                self._parse_ctest_output(result.stdout, "unit")
                
        except Exception as e:
            print(f"Error discovering unit tests: {e}")
    
    def _discover_integration_tests(self):
        """Discover integration tests"""
        test_dir = Path(self.config.test_directory) / "integration_tests"
        if test_dir.exists():
            for test_file in test_dir.glob("**/test_*.py"):
                self._add_python_test(test_file, "integration")
    
    def _discover_system_tests(self):
        """Discover system tests"""
        test_dir = Path(self.config.test_directory) / "system_tests"
        if test_dir.exists():
            for test_file in test_dir.glob("**/test_*.py"):
                self._add_python_test(test_file, "system")
    
    def _discover_certification_tests(self):
        """Discover certification-specific tests"""
        test_dir = Path(self.config.test_directory) / "certification_tests"
        if test_dir.exists():
            for test_file in test_dir.glob("**/*_cert_test.*"):
                self._add_certification_test(test_file)
    
    def _parse_ctest_output(self, output: str, suite: str):
        """Parse CTest output to extract test names"""
        for line in output.split('\n'):
            if "Test #" in line and ":" in line:
                parts = line.split(':')
                if len(parts) >= 2:
                    test_name = parts[1].strip()
                    test_id = f"{suite}_{test_name}"
                    
                    test_case = TestCase(
                        id=test_id,
                        name=test_name,
                        suite=suite,
                        executable="ctest"
                    )
                    
                    # Extract metadata from test name
                    self._extract_test_metadata(test_case)
                    
                    self.test_catalog[test_id] = test_case
    
    def _add_python_test(self, test_file: Path, suite: str):
        """Add a Python test to the catalog"""
        test_name = test_file.stem
        test_id = f"{suite}_{test_name}"
        
        test_case = TestCase(
            id=test_id,
            name=test_name,
            suite=suite,
            executable=str(test_file)
        )
        
        # Parse test file for metadata
        self._parse_test_metadata(test_file, test_case)
        
        self.test_catalog[test_id] = test_case
    
    def _add_certification_test(self, test_file: Path):
        """Add a certification test to the catalog"""
        test_name = test_file.stem
        test_id = f"cert_{test_name}"
        
        test_case = TestCase(
            id=test_id,
            name=test_name,
            suite="certification",
            executable=str(test_file),
            priority=TestPriority.CRITICAL,
            dal_level="A"
        )
        
        self.test_catalog[test_id] = test_case
    
    def _extract_test_metadata(self, test_case: TestCase):
        """Extract metadata from test name and annotations"""
        # Priority detection
        if "critical" in test_case.name.lower():
            test_case.priority = TestPriority.CRITICAL
        elif "safety" in test_case.name.lower():
            test_case.priority = TestPriority.CRITICAL
        elif "fep" in test_case.name.lower() or "stall" in test_case.name.lower():
            test_case.priority = TestPriority.HIGH
        
        # Component detection
        if "fcc" in test_case.name.lower():
            test_case.components.append("flight_control_computers")
        if "fep" in test_case.name.lower():
            test_case.components.append("flight_envelope_protection")
        if "stall" in test_case.name.lower():
            test_case.components.append("stall_protection")
    
    def _parse_test_metadata(self, test_file: Path, test_case: TestCase):
        """Parse test file for metadata annotations"""
        try:
            content = test_file.read_text()
            
            # Look for requirement traces
            import re
            req_pattern = r'@requirement\s*\(\s*["\']([^"\']+)["\']'
            for match in re.finditer(req_pattern, content):
                test_case.requirements.append(match.group(1))
            
            # Look for priority
            if "@critical" in content:
                test_case.priority = TestPriority.CRITICAL
            elif "@high_priority" in content:
                test_case.priority = TestPriority.HIGH
                
        except Exception as e:
            print(f"Error parsing test metadata from {test_file}: {e}")
    
    def _apply_filters(self):
        """Apply include/exclude filters to test catalog"""
        filtered_catalog = {}
        
        for test_id, test_case in self.test_catalog.items():
            # Check if test matches any suite filter
            if self.config.test_suites:
                if test_case.suite not in self.config.test_suites:
                    continue
            
            # Check include patterns
            if self.config.test_patterns:
                matched = any(pattern in test_case.name 
                            for pattern in self.config.test_patterns)
                if not matched:
                    continue
            
            # Check exclude patterns
            if self.config.exclude_patterns:
                excluded = any(pattern in test_case.name 
                             for pattern in self.config.exclude_patterns)
                if excluded:
                    continue
            
            filtered_catalog[test_id] = test_case
        
        self.test_catalog = filtered_catalog

class TestExecutor:
    """Executes tests with proper isolation and monitoring"""
    
    def __init__(self, config: TestConfiguration):
        self.config = config
        self.test_queue = queue.Queue()
        self.result_queue = queue.Queue()
        self.workers: List[threading.Thread] = []
        
    def execute_tests(self, test_catalog: Dict[str, TestCase]) -> Dict[str, TestCase]:
        """Execute all tests in the catalog"""
        print(f"\nExecuting {len(test_catalog)} tests...")
        
        # Sort tests by priority
        sorted_tests = sorted(test_catalog.values(), 
                            key=lambda t: (t.priority.value, t.id))
        
        # Add tests to queue
        for test in sorted_tests:
            self.test_queue.put(test)
        
        # Start worker threads
        self._start_workers()
        
        # Wait for completion
        self.test_queue.join()
        
        # Stop workers
        self._stop_workers()
        
        # Collect results
        results = {}
        while not self.result_queue.empty():
            test = self.result_queue.get()
            results[test.id] = test
        
        return results
    
    def _start_workers(self):
        """Start worker threads for test execution"""
        for i in range(self.config.parallel_jobs):
            worker = threading.Thread(
                target=self._worker,
                name=f"TestWorker-{i}",
                daemon=True
            )
            worker.start()
            self.workers.append(worker)
    
    def _stop_workers(self):
        """Stop all worker threads"""
        # Add stop signals
        for _ in self.workers:
            self.test_queue.put(None)
        
        # Wait for workers to finish
        for worker in self.workers:
            worker.join()
        
        self.workers.clear()
    
    def _worker(self):
        """Worker thread for test execution"""
        while True:
            test = self.test_queue.get()
            if test is None:
                self.test_queue.task_done()
                break
            
            try:
                self._execute_single_test(test)
                self.result_queue.put(test)
            except Exception as e:
                print(f"Error executing test {test.id}: {e}")
                test.status = TestStatus.ERROR
                test.stderr = str(e)
                self.result_queue.put(test)
            finally:
                self.test_queue.task_done()
    
    def _execute_single_test(self, test: TestCase):
        """Execute a single test case"""
        print(f"Running {test.id}...")
        
        test.status = TestStatus.RUNNING
        test.start_time = datetime.datetime.now()
        
        # Set up environment
        env = os.environ.copy()
        env.update(self.config.environment_variables)
        
        # Determine command
        if test.executable == "ctest":
            cmd = ["ctest", "-R", f"^{test.name}$", 
                   "--test-dir", self.config.build_directory, "-V"]
        elif test.executable.endswith(".py"):
            cmd = [sys.executable, test.executable]
        else:
            cmd = [test.executable]
        
        # Execute test
        try:
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=self.config.timeout_seconds,
                env=env
            )
            
            test.stdout = result.stdout
            test.stderr = result.stderr
            test.exit_code = result.returncode
            
            if result.returncode == 0:
                test.status = TestStatus.PASSED
            else:
                test.status = TestStatus.FAILED
                test.consecutive_failures += 1
                
        except subprocess.TimeoutExpired:
            test.status = TestStatus.TIMEOUT
            test.stderr = f"Test timed out after {self.config.timeout_seconds} seconds"
            
        except Exception as e:
            test.status = TestStatus.ERROR
            test.stderr = str(e)
        
        test.end_time = datetime.datetime.now()
        test.duration = (test.end_time - test.start_time).total_seconds()
        test.total_runs += 1
        
        if test.status == TestStatus.FAILED:
            test.total_failures += 1
        
        # Collect coverage data if enabled
        if self.config.enable_coverage and test.status == TestStatus.PASSED:
            self._collect_coverage_data(test)
    
    def _collect_coverage_data(self, test: TestCase):
        """Collect coverage data for the test"""
        # This would integrate with gcov/lcov for C++ tests
        # or coverage.py for Python tests
        pass

class CoverageAnalyzer:
    """Analyzes test coverage and generates reports"""
    
    def __init__(self, config: TestConfiguration):
        self.config = config
        self.coverage_data = {}
        
    def analyze_coverage(self, test_results: Dict[str, TestCase]) -> Dict[str, float]:
        """Analyze coverage from test results"""
        print("\nAnalyzing coverage...")
        
        # Aggregate coverage data
        self._aggregate_coverage_data(test_results)
        
        # Calculate metrics
        metrics = {
            "line_coverage": self._calculate_line_coverage(),
            "branch_coverage": self._calculate_branch_coverage(),
            "function_coverage": self._calculate_function_coverage()
        }
        
        # MC/DC analysis if enabled
        if self.config.mcdc_analysis:
            metrics["mcdc_coverage"] = self._calculate_mcdc_coverage()
        
        # Generate reports
        self._generate_coverage_reports()
        
        return metrics
    
    def _aggregate_coverage_data(self, test_results: Dict[str, TestCase]):
        """Aggregate coverage data from all tests"""
        # Run lcov to collect coverage data
        try:
            subprocess.run([
                "lcov",
                "--capture",
                "--directory", self.config.build_directory,
                "--output-file", "coverage.info"
            ], check=True)
            
            # Parse coverage info
            self._parse_lcov_data("coverage.info")
            
        except Exception as e:
            print(f"Error collecting coverage data: {e}")
    
    def _parse_lcov_data(self, coverage_file: str):
        """Parse lcov coverage data"""
        # This would parse the lcov .info file format
        # For now, we'll use placeholder data
        self.coverage_data = {
            "lines_covered": 950,
            "lines_total": 1000,
            "branches_covered": 475,
            "branches_total": 500,
            "functions_covered": 98,
            "functions_total": 100
        }
    
    def _calculate_line_coverage(self) -> float:
        """Calculate line coverage percentage"""
        if self.coverage_data.get("lines_total", 0) == 0:
            return 0.0
        
        return (self.coverage_data["lines_covered"] / 
                self.coverage_data["lines_total"]) * 100.0
    
    def _calculate_branch_coverage(self) -> float:
        """Calculate branch coverage percentage"""
        if self.coverage_data.get("branches_total", 0) == 0:
            return 0.0
        
        return (self.coverage_data["branches_covered"] / 
                self.coverage_data["branches_total"]) * 100.0
    
    def _calculate_function_coverage(self) -> float:
        """Calculate function coverage percentage"""
        if self.coverage_data.get("functions_total", 0) == 0:
            return 0.0
        
        return (self.coverage_data["functions_covered"] / 
                self.coverage_data["functions_total"]) * 100.0
    
    def _calculate_mcdc_coverage(self) -> float:
        """Calculate MC/DC coverage using specialized tool"""
        try:
            # Run MC/DC analysis tool
            result = subprocess.run([
                sys.executable,
                "tools/mcdc_analysis_tool.py",
                "--build-dir", self.config.build_directory,
                "--output", "mcdc_coverage.json"
            ], capture_output=True, text=True)
            
            if result.returncode == 0:
                # Parse MC/DC results
                with open("mcdc_coverage.json", 'r') as f:
                    mcdc_data = json.load(f)
                    return mcdc_data.get("summary", {}).get("overall_mcdc_percentage", 0.0)
                    
        except Exception as e:
            print(f"Error calculating MC/DC coverage: {e}")
            
        return 0.0
    
    def _generate_coverage_reports(self):
        """Generate coverage reports in various formats"""
        try:
            # Generate HTML report
            subprocess.run([
                "genhtml",
                "coverage.info",
                "--output-directory", "coverage_report"
            ], check=True)
            
            print("Coverage report generated in coverage_report/index.html")
            
        except Exception as e:
            print(f"Error generating coverage report: {e}")

class CertificationEvidenceGenerator:
    """Generates certification evidence for DO-178C compliance"""
    
    def __init__(self, config: TestConfiguration):
        self.config = config
        
    def generate_evidence(self, result: RegressionTestResult):
        """Generate complete certification evidence package"""
        print("\nGenerating certification evidence...")
        
        evidence_dir = Path("certification_evidence") / result.run_id
        evidence_dir.mkdir(parents=True, exist_ok=True)
        
        # Generate test execution records
        self._generate_test_execution_records(result, evidence_dir)
        
        # Generate coverage analysis
        self._generate_coverage_analysis(result, evidence_dir)
        
        # Generate requirements traceability
        self._generate_requirements_traceability(result, evidence_dir)
        
        # Generate configuration records
        self._generate_configuration_records(result, evidence_dir)
        
        # Generate summary report
        self._generate_summary_report(result, evidence_dir)
        
        # Create evidence package
        self._create_evidence_package(evidence_dir)
        
        print(f"Certification evidence generated in {evidence_dir}")
    
    def _generate_test_execution_records(self, result: RegressionTestResult, 
                                       evidence_dir: Path):
        """Generate detailed test execution records"""
        records_file = evidence_dir / "test_execution_records.xml"
        
        root = ET.Element("TestExecutionRecords")
        root.set("dal_level", self.config.dal_level)
        root.set("run_id", result.run_id)
        root.set("timestamp", result.start_time.isoformat())
        
        # Summary
        summary = ET.SubElement(root, "Summary")
        ET.SubElement(summary, "TotalTests").text = str(result.total_tests)
        ET.SubElement(summary, "PassedTests").text = str(result.passed_tests)
        ET.SubElement(summary, "FailedTests").text = str(result.failed_tests)
        ET.SubElement(summary, "SkippedTests").text = str(result.skipped_tests)
        ET.SubElement(summary, "ErrorTests").text = str(result.error_tests)
        
        # Individual test records
        tests_elem = ET.SubElement(root, "TestCases")
        for test_id, test in result.test_results.items():
            test_elem = ET.SubElement(tests_elem, "TestCase")
            test_elem.set("id", test.id)
            test_elem.set("status", test.status.value)
            
            ET.SubElement(test_elem, "Name").text = test.name
            ET.SubElement(test_elem, "Suite").text = test.suite
            ET.SubElement(test_elem, "Priority").text = test.priority.name
            ET.SubElement(test_elem, "Duration").text = f"{test.duration:.3f}"
            
            # Requirements
            if test.requirements:
                reqs_elem = ET.SubElement(test_elem, "Requirements")
                for req in test.requirements:
                    ET.SubElement(reqs_elem, "Requirement").text = req
            
            # Output logs
            if test.stdout:
                ET.SubElement(test_elem, "StandardOutput").text = test.stdout
            if test.stderr:
                ET.SubElement(test_elem, "StandardError").text = test.stderr
        
        # Write XML
        tree = ET.ElementTree(root)
        tree.write(records_file, encoding='utf-8', xml_declaration=True)
    
    def _generate_coverage_analysis(self, result: RegressionTestResult, 
                                   evidence_dir: Path):
        """Generate coverage analysis report"""
        coverage_file = evidence_dir / "coverage_analysis.txt"
        
        with open(coverage_file, 'w') as f:
            f.write("DO-178C Coverage Analysis Report\n")
            f.write("=" * 50 + "\n\n")
            
            f.write(f"Run ID: {result.run_id}\n")
            f.write(f"Date: {result.start_time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"DAL Level: {self.config.dal_level}\n\n")
            
            f.write("Coverage Metrics:\n")
            f.write(f"  Line Coverage: {result.line_coverage:.2f}%\n")
            f.write(f"  Branch Coverage: {result.branch_coverage:.2f}%\n")
            
            if self.config.mcdc_analysis:
                f.write(f"  MC/DC Coverage: {result.mcdc_coverage:.2f}%\n")
            
            f.write(f"\nRequired Coverage Threshold: {self.config.coverage_threshold}%\n")
            
            # Compliance check
            meets_threshold = (result.line_coverage >= self.config.coverage_threshold and
                             result.branch_coverage >= self.config.coverage_threshold)
            
            if self.config.dal_level == "A" and self.config.mcdc_analysis:
                meets_threshold = meets_threshold and (result.mcdc_coverage >= 100.0)
            
            f.write(f"Meets Coverage Requirements: {'YES' if meets_threshold else 'NO'}\n")
            
            if not meets_threshold:
                f.write("\nGaps Identified:\n")
                if result.line_coverage < self.config.coverage_threshold:
                    f.write(f"  - Line coverage below threshold: {result.line_coverage:.2f}%\n")
                if result.branch_coverage < self.config.coverage_threshold:
                    f.write(f"  - Branch coverage below threshold: {result.branch_coverage:.2f}%\n")
                if self.config.dal_level == "A" and result.mcdc_coverage < 100.0:
                    f.write(f"  - MC/DC coverage below 100%: {result.mcdc_coverage:.2f}%\n")
    
    def _generate_requirements_traceability(self, result: RegressionTestResult, 
                                          evidence_dir: Path):
        """Generate requirements traceability matrix"""
        rtm_file = evidence_dir / "requirements_traceability.csv"
        
        # Collect all requirements
        req_to_tests = {}
        for test_id, test in result.test_results.items():
            for req in test.requirements:
                if req not in req_to_tests:
                    req_to_tests[req] = []
                req_to_tests[req].append(test)
        
        # Write CSV
        with open(rtm_file, 'w') as f:
            f.write("Requirement,Test Count,Test IDs,All Passed\n")
            
            for req, tests in sorted(req_to_tests.items()):
                test_ids = ";".join(t.id for t in tests[:5])  # First 5
                if len(tests) > 5:
                    test_ids += f";... ({len(tests)-5} more)"
                
                all_passed = all(t.status == TestStatus.PASSED for t in tests)
                
                f.write(f"{req},{len(tests)},\"{test_ids}\",{all_passed}\n")
    
    def _generate_configuration_records(self, result: RegressionTestResult, 
                                       evidence_dir: Path):
        """Generate configuration management records"""
        config_file = evidence_dir / "configuration_records.json"
        
        config_data = {
            "run_id": result.run_id,
            "timestamp": result.start_time.isoformat(),
            "test_configuration": {
                "build_directory": self.config.build_directory,
                "source_directory": self.config.source_directory,
                "test_directory": self.config.test_directory,
                "parallel_jobs": self.config.parallel_jobs,
                "timeout_seconds": self.config.timeout_seconds,
                "coverage_enabled": self.config.enable_coverage,
                "mcdc_analysis": self.config.mcdc_analysis,
                "dal_level": self.config.dal_level
            },
            "environment": {
                "platform": sys.platform,
                "python_version": sys.version,
                "variables": self.config.environment_variables
            },
            "source_control": self._get_source_control_info(),
            "build_info": self._get_build_info()
        }
        
        with open(config_file, 'w') as f:
            json.dump(config_data, f, indent=2)
    
    def _generate_summary_report(self, result: RegressionTestResult, 
                                evidence_dir: Path):
        """Generate executive summary report"""
        summary_file = evidence_dir / "executive_summary.txt"
        
        with open(summary_file, 'w') as f:
            f.write("Regression Test Executive Summary\n")
            f.write("=" * 50 + "\n\n")
            
            f.write(f"Run ID: {result.run_id}\n")
            f.write(f"Date: {result.start_time.strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Duration: {(result.end_time - result.start_time).total_seconds():.1f} seconds\n\n")
            
            f.write("Test Results:\n")
            f.write(f"  Total Tests: {result.total_tests}\n")
            f.write(f"  Passed: {result.passed_tests} ({result.passed_tests/result.total_tests*100:.1f}%)\n")
            f.write(f"  Failed: {result.failed_tests}\n")
            f.write(f"  Skipped: {result.skipped_tests}\n")
            f.write(f"  Errors: {result.error_tests}\n\n")
            
            f.write("Coverage Results:\n")
            f.write(f"  Line Coverage: {result.line_coverage:.2f}%\n")
            f.write(f"  Branch Coverage: {result.branch_coverage:.2f}%\n")
            if self.config.mcdc_analysis:
                f.write(f"  MC/DC Coverage: {result.mcdc_coverage:.2f}%\n")
            
            f.write(f"\nCertification Status:\n")
            f.write(f"  DAL Level: {self.config.dal_level}\n")
            f.write(f"  Certification Ready: {'YES' if result.certification_ready else 'NO'}\n")
            f.write(f"  DAL Compliance: {'YES' if result.dal_compliance else 'NO'}\n")
            
            if result.failed_tests > 0:
                f.write("\nFailed Tests:\n")
                for test_id, test in result.test_results.items():
                    if test.status == TestStatus.FAILED:
                        f.write(f"  - {test.id}: {test.name}\n")
    
    def _create_evidence_package(self, evidence_dir: Path):
        """Create compressed evidence package"""
        package_name = f"certification_evidence_{evidence_dir.name}.tar.gz"
        
        try:
            subprocess.run([
                "tar", "-czf", package_name, 
                "-C", evidence_dir.parent, evidence_dir.name
            ], check=True)
            
            print(f"Evidence package created: {package_name}")
            
        except Exception as e:
            print(f"Error creating evidence package: {e}")
    
    def _get_source_control_info(self) -> Dict[str, str]:
        """Get source control information"""
        info = {}
        
        try:
            # Git commit hash
            result = subprocess.run(
                ["git", "rev-parse", "HEAD"],
                capture_output=True,
                text=True
            )
            if result.returncode == 0:
                info["git_commit"] = result.stdout.strip()
            
            # Git branch
            result = subprocess.run(
                ["git", "rev-parse", "--abbrev-ref", "HEAD"],
                capture_output=True,
                text=True
            )
            if result.returncode == 0:
                info["git_branch"] = result.stdout.strip()
                
        except Exception:
            pass
        
        return info
    
    def _get_build_info(self) -> Dict[str, str]:
        """Get build information"""
        info = {}
        
        # This would extract build configuration, compiler versions, etc.
        # For now, return placeholder data
        info["build_type"] = "Release"
        info["compiler"] = "gcc-11.2.0"
        info["cmake_version"] = "3.22.1"
        
        return info

class ResultDatabase:
    """Stores test results for historical analysis"""
    
    def __init__(self, db_path: str = "test_results.db"):
        self.db_path = db_path
        self._init_database()
    
    def _init_database(self):
        """Initialize the results database"""
        conn = sqlite3.connect(self.db_path)
        cursor = conn.cursor()
        
        # Create tables
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS test_runs (
                run_id TEXT PRIMARY KEY,
                start_time TIMESTAMP,
                end_time TIMESTAMP,
                total_tests INTEGER,
                passed_tests INTEGER,
                failed_tests INTEGER,
                line_coverage REAL,
                branch_coverage REAL,
                mcdc_coverage REAL,
                certification_ready BOOLEAN
            )
        """)
        
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS test_results (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                run_id TEXT,
                test_id TEXT,
                test_name TEXT,
                suite TEXT,
                status TEXT,
                duration REAL,
                FOREIGN KEY (run_id) REFERENCES test_runs (run_id)
            )
        """)
        
        conn.commit()
        conn.close()
    
    def store_results(self, result: RegressionTestResult):
        """Store test results in database"""
        conn = sqlite3.connect(self.db_path)
        cursor = conn.cursor()
        
        # Store run information
        cursor.execute("""
            INSERT INTO test_runs VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, (
            result.run_id,
            result.start_time,
            result.end_time,
            result.total_tests,
            result.passed_tests,
            result.failed_tests,
            result.line_coverage,
            result.branch_coverage,
            result.mcdc_coverage,
            result.certification_ready
        ))
        
        # Store individual test results
        for test_id, test in result.test_results.items():
            cursor.execute("""
                INSERT INTO test_results 
                (run_id, test_id, test_name, suite, status, duration)
                VALUES (?, ?, ?, ?, ?, ?)
            """, (
                result.run_id,
                test.id,
                test.name,
                test.suite,
                test.status.value,
                test.duration
            ))
        
        conn.commit()
        conn.close()
    
    def get_test_history(self, test_id: str, limit: int = 10) -> List[Dict]:
        """Get historical results for a specific test"""
        conn = sqlite3.connect(self.db_path)
        cursor = conn.cursor()
        
        cursor.execute("""
            SELECT r.run_id, r.start_time, t.status, t.duration
            FROM test_results t
            JOIN test_runs r ON t.run_id = r.run_id
            WHERE t.test_id = ?
            ORDER BY r.start_time DESC
            LIMIT ?
        """, (test_id, limit))
        
        results = []
        for row in cursor.fetchall():
            results.append({
                "run_id": row[0],
                "start_time": row[1],
                "status": row[2],
                "duration": row[3]
            })
        
        conn.close()
        return results
    
    def get_failure_trends(self) -> Dict[str, List[Dict]]:
        """Get failure trends for all tests"""
        conn = sqlite3.connect(self.db_path)
        cursor = conn.cursor()
        
        # Get tests with recent failures
        cursor.execute("""
            SELECT test_id, COUNT(*) as failure_count
            FROM test_results
            WHERE status = 'failed'
            AND run_id IN (
                SELECT run_id FROM test_runs
                ORDER BY start_time DESC
                LIMIT 10
            )
            GROUP BY test_id
            HAVING failure_count > 1
            ORDER BY failure_count DESC
        """)
        
        trends = {}
        for row in cursor.fetchall():
            test_id = row[0]
            trends[test_id] = self.get_test_history(test_id)
        
        conn.close()
        return trends

class NotificationService:
    """Sends notifications about test results"""
    
    def __init__(self, config: TestConfiguration):
        self.config = config
    
    def send_notifications(self, result: RegressionTestResult):
        """Send notifications based on configuration"""
        if self.config.email_notifications:
            self._send_email_notification(result)
        
        if self.config.slack_webhook:
            self._send_slack_notification(result)
    
    def _send_email_notification(self, result: RegressionTestResult):
        """Send email notification"""
        if not self.config.email_recipients:
            return
        
        try:
            # Create message
            msg = MIMEMultipart()
            msg['Subject'] = f"Regression Test Results - {result.run_id}"
            msg['From'] = "regression-tests@autopilot.com"
            msg['To'] = ", ".join(self.config.email_recipients)
            
            # Create body
            body = self._create_email_body(result)
            msg.attach(MIMEText(body, 'plain'))
            
            # Send email
            with smtplib.SMTP('localhost') as server:
                server.send_message(msg)
                
        except Exception as e:
            print(f"Error sending email notification: {e}")
    
    def _send_slack_notification(self, result: RegressionTestResult):
        """Send Slack notification"""
        try:
            import requests
            
            # Create message
            color = "good" if result.certification_ready else "danger"
            
            payload = {
                "attachments": [{
                    "color": color,
                    "title": f"Regression Test Results - {result.run_id}",
                    "fields": [
                        {
                            "title": "Total Tests",
                            "value": str(result.total_tests),
                            "short": True
                        },
                        {
                            "title": "Passed",
                            "value": str(result.passed_tests),
                            "short": True
                        },
                        {
                            "title": "Failed",
                            "value": str(result.failed_tests),
                            "short": True
                        },
                        {
                            "title": "Coverage",
                            "value": f"{result.line_coverage:.1f}%",
                            "short": True
                        }
                    ],
                    "footer": "Autopilot Regression Tests",
                    "ts": int(result.start_time.timestamp())
                }]
            }
            
            requests.post(self.config.slack_webhook, json=payload)
            
        except Exception as e:
            print(f"Error sending Slack notification: {e}")
    
    def _create_email_body(self, result: RegressionTestResult) -> str:
        """Create email body text"""
        body = f"""
Regression Test Results
======================

Run ID: {result.run_id}
Date: {result.start_time.strftime('%Y-%m-%d %H:%M:%S')}
Duration: {(result.end_time - result.start_time).total_seconds():.1f} seconds

Test Results:
  Total Tests: {result.total_tests}
  Passed: {result.passed_tests} ({result.passed_tests/result.total_tests*100:.1f}%)
  Failed: {result.failed_tests}
  Skipped: {result.skipped_tests}
  Errors: {result.error_tests}

Coverage Results:
  Line Coverage: {result.line_coverage:.2f}%
  Branch Coverage: {result.branch_coverage:.2f}%
"""
        
        if self.config.mcdc_analysis:
            body += f"  MC/DC Coverage: {result.mcdc_coverage:.2f}%\n"
        
        body += f"""
Certification Status:
  DAL Level: {self.config.dal_level}
  Certification Ready: {'YES' if result.certification_ready else 'NO'}
  DAL Compliance: {'YES' if result.dal_compliance else 'NO'}
"""
        
        if result.failed_tests > 0:
            body += "\nFailed Tests:\n"
            for test_id, test in result.test_results.items():
                if test.status == TestStatus.FAILED:
                    body += f"  - {test.id}: {test.name}\n"
        
        return body

class RegressionTestSuite:
    """Main regression test suite orchestrator"""
    
    def __init__(self, config_file: str):
        self.config = self._load_configuration(config_file)
        self.discovery = TestDiscovery(self.config)
        self.executor = TestExecutor(self.config)
        self.coverage = CoverageAnalyzer(self.config)
        self.evidence = CertificationEvidenceGenerator(self.config)
        self.database = ResultDatabase()
        self.notifier = NotificationService(self.config)
    
    def _load_configuration(self, config_file: str) -> TestConfiguration:
        """Load test configuration from file"""
        with open(config_file, 'r') as f:
            config_data = yaml.safe_load(f)
        
        return TestConfiguration(**config_data)
    
    def run(self) -> int:
        """Run the complete regression test suite"""
        run_id = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        result = RegressionTestResult(
            run_id=run_id,
            start_time=datetime.datetime.now(),
            configuration=self.config
        )
        
        try:
            # Run setup commands
            self._run_setup()
            
            # Discover tests
            test_catalog = self.discovery.discover_tests()
            result.total_tests = len(test_catalog)
            
            if result.total_tests == 0:
                print("No tests found to execute")
                return 1
            
            # Execute tests
            test_results = self.executor.execute_tests(test_catalog)
            result.test_results = test_results
            
            # Count results
            for test in test_results.values():
                if test.status == TestStatus.PASSED:
                    result.passed_tests += 1
                elif test.status == TestStatus.FAILED:
                    result.failed_tests += 1
                elif test.status == TestStatus.SKIPPED:
                    result.skipped_tests += 1
                elif test.status == TestStatus.ERROR:
                    result.error_tests += 1
            
            # Analyze coverage
            if self.config.enable_coverage:
                coverage_metrics = self.coverage.analyze_coverage(test_results)
                result.line_coverage = coverage_metrics.get("line_coverage", 0.0)
                result.branch_coverage = coverage_metrics.get("branch_coverage", 0.0)
                result.mcdc_coverage = coverage_metrics.get("mcdc_coverage", 0.0)
            
            # Determine certification status
            result.certification_ready = (
                result.failed_tests == 0 and
                result.error_tests == 0 and
                result.line_coverage >= self.config.coverage_threshold and
                result.branch_coverage >= self.config.coverage_threshold
            )
            
            if self.config.dal_level == "A":
                result.certification_ready = (
                    result.certification_ready and
                    result.mcdc_coverage >= 100.0
                )
            
            result.dal_compliance = result.certification_ready
            
            # Generate evidence
            if self.config.generate_evidence:
                self.evidence.generate_evidence(result)
                result.evidence_generated = True
            
            # Store results
            result.end_time = datetime.datetime.now()
            self.database.store_results(result)
            
            # Send notifications
            self.notifier.send_notifications(result)
            
            # Print summary
            self._print_summary(result)
            
            return 0 if result.certification_ready else 1
            
        except Exception as e:
            print(f"Error running regression tests: {e}")
            return 2
            
        finally:
            # Run teardown commands
            self._run_teardown()
    
    def _run_setup(self):
        """Run setup commands"""
        for cmd in self.config.setup_commands:
            print(f"Running setup: {cmd}")
            subprocess.run(cmd, shell=True)
    
    def _run_teardown(self):
        """Run teardown commands"""
        for cmd in self.config.teardown_commands:
            print(f"Running teardown: {cmd}")
            subprocess.run(cmd, shell=True)
    
    def _print_summary(self, result: RegressionTestResult):
        """Print test summary to console"""
        print("\n" + "=" * 70)
        print("REGRESSION TEST SUMMARY")
        print("=" * 70)
        
        print(f"Run ID: {result.run_id}")
        print(f"Duration: {(result.end_time - result.start_time).total_seconds():.1f} seconds")
        
        print(f"\nTest Results:")
        print(f"  Total:   {result.total_tests}")
        print(f"  Passed:  {result.passed_tests} ({result.passed_tests/result.total_tests*100:.1f}%)")
        print(f"  Failed:  {result.failed_tests}")
        print(f"  Skipped: {result.skipped_tests}")
        print(f"  Errors:  {result.error_tests}")
        
        if self.config.enable_coverage:
            print(f"\nCoverage:")
            print(f"  Line:   {result.line_coverage:.2f}%")
            print(f"  Branch: {result.branch_coverage:.2f}%")
            if self.config.mcdc_analysis:
                print(f"  MC/DC:  {result.mcdc_coverage:.2f}%")
        
        print(f"\nCertification Status: {'READY' if result.certification_ready else 'NOT READY'}")
        
        if result.failed_tests > 0:
            print("\nFailed Tests:")
            for test_id, test in result.test_results.items():
                if test.status == TestStatus.FAILED:
                    print(f"  - {test.id}")
        
        print("=" * 70)

def main():
    parser = argparse.ArgumentParser(
        description="Certification-Grade Regression Test Suite"
    )
    parser.add_argument(
        "--config",
        required=True,
        help="Configuration file (YAML)"
    )
    parser.add_argument(
        "--report-only",
        action="store_true",
        help="Generate reports from previous run"
    )
    parser.add_argument(
        "--list-tests",
        action="store_true",
        help="List available tests without running"
    )
    
    args = parser.parse_args()
    
    # Create test suite
    suite = RegressionTestSuite(args.config)
    
    if args.list_tests:
        # Just list available tests
        test_catalog = suite.discovery.discover_tests()
        print(f"\nAvailable tests ({len(test_catalog)}):")
        for test_id, test in sorted(test_catalog.items()):
            print(f"  {test.id}: {test.name} [{test.suite}] - Priority: {test.priority.name}")
        return 0
    
    if args.report_only:
        # Generate reports from database
        # This would be implemented to regenerate reports from stored data
        print("Report generation from database not yet implemented")
        return 1
    
    # Run the test suite
    return suite.run()

if __name__ == "__main__":
    sys.exit(main())