#!/usr/bin/env python3
"""
Requirements Traceability Scanner
=================================

This tool scans source code for requirement trace markers and generates
comprehensive traceability reports for DO-178C certification compliance.

Features:
- Scans C/C++ source files for AP_REQUIREMENT_TRACE() macros
- Generates detailed traceability matrices
- Identifies gaps and orphaned implementations
- Integrates with certification infrastructure
- Supports automated CI/CD verification

Usage:
    python3 requirements_scanner.py [options] <source_directory>

Author: AP Certification Framework
"""

import os
import re
import sys
import json
import argparse
from typing import Dict, List, Set, Tuple, Optional
from pathlib import Path
from dataclasses import dataclass
from enum import Enum

class VerificationStatus(Enum):
    UNVERIFIED = "UNVERIFIED"
    VERIFIED = "VERIFIED"
    PARTIAL = "PARTIAL"
    NON_COMPLIANT = "NON_COMPLIANT"
    DEFERRED = "DEFERRED"
    NOT_APPLICABLE = "NOT_APPLICABLE"

@dataclass
class RequirementTrace:
    requirement_id: str
    source_file: str
    source_line: int
    function_name: str
    description: str
    status: VerificationStatus = VerificationStatus.UNVERIFIED
    test_evidence: str = ""

@dataclass
class RequirementDefinition:
    requirement_id: str
    section: str
    title: str
    description: str
    component: str
    dal: str
    category: str

class RequirementsScanner:
    """Automated requirements traceability scanner for DO-178C compliance."""
    
    def __init__(self):
        self.traces: List[RequirementTrace] = []
        self.expected_requirements: List[RequirementDefinition] = []
        self.source_extensions = {'.cpp', '.c', '.h', '.hpp', '.cc', '.cxx'}
        
        # Regex patterns for finding requirement traces
        self.trace_pattern = re.compile(
            r'AP_REQUIREMENT_TRACE\s*\(\s*"([^"]+)"\s*,\s*"([^"]+)"\s*\)',
            re.MULTILINE | re.DOTALL
        )
        
        # Pattern for function detection
        self.function_pattern = re.compile(
            r'(?:^|\n)\s*(?:static\s+|inline\s+|virtual\s+|explicit\s+)*'
            r'(?:\w+\s+)*(\w+)\s*\([^)]*\)\s*(?:const\s*)?(?:override\s*)?(?:final\s*)?'
            r'\s*{',
            re.MULTILINE
        )
        
        self._initialize_expected_requirements()
    
    def _initialize_expected_requirements(self):
        """Initialize the list of expected requirements from the specification."""
        self.expected_requirements = [
            # FCC Requirements (Section 1)
            RequirementDefinition("FCC-1.1", "1.1", "Real-time Control Algorithms", 
                                "FCCs shall execute real-time control algorithms (e.g., pitch/roll/yaw control laws) that continuously adjust aircraft control surfaces based on pilot selections, active autopilot modes, and sensor inputs.", 
                                "FCC", "A", "Functional"),
            RequirementDefinition("FCC-1.2", "1.1", "Sensor Input Processing", 
                                "Each FCC channel shall receive and process validated sensor inputs (airspeed, altitude, attitude, AoA, inertial data) and generate actuator commands at a nominal update rate defined to maintain stable control (e.g., 50 Hz).", 
                                "FCC", "A", "Functional"),
            RequirementDefinition("FCC-1.3", "1.1", "Autopilot Mode Support", 
                                "The FCCs shall support multiple autopilot modes (Altitude Hold, Heading Hold, Approach, Go‑Around) by accepting high-level commands from the Autopilot Flight Director / Mode Manager and converting them into low-level control surface deflections.", 
                                "FCC", "A", "Functional"),
            
            RequirementDefinition("FCC-2.1", "1.2", "Execution Time", 
                                "Each FCC iteration cycle shall complete within 20 ms (or a project-defined maximum) to ensure timely control loop responses.", 
                                "FCC", "A", "Performance"),
            RequirementDefinition("FCC-2.2", "1.2", "Loop Delay", 
                                "Total loop delay from sensor input to actuator command shall not exceed 40 ms in nominal conditions.", 
                                "FCC", "A", "Performance"),
            RequirementDefinition("FCC-2.3", "1.2", "Altitude Hold Accuracy", 
                                "Altitude hold accuracy: ±50 ft of target altitude in steady cruise conditions (no more than moderate turbulence).", 
                                "FCC", "A", "Performance"),
            RequirementDefinition("FCC-2.4", "1.2", "Heading Hold Accuracy", 
                                "Heading hold accuracy: ±2° in nominal flight envelope.", 
                                "FCC", "A", "Performance"),
            
            RequirementDefinition("FCC-3.1", "1.3", "Redundant Channel Architecture", 
                                "For DAL A or B allocations, each FCC shall operate in at least a dual-redundant configuration (primary and secondary channels) with cross-check logic comparing critical parameters.", 
                                "FCC", "A", "Safety"),
            RequirementDefinition("FCC-3.2", "1.3", "Fault Detection", 
                                "The FCCs shall detect input data discrepancies (e.g., sensor mismatch) within 100 ms of occurrence and automatically switch to a fallback mode or alert the pilot as appropriate.", 
                                "FCC", "A", "Safety"),
            RequirementDefinition("FCC-3.3", "1.3", "Continuous Operation", 
                                "If one channel fails or exhibits anomalous behavior, the healthy channel(s) shall continue providing valid control commands without significant transient disruptions.", 
                                "FCC", "A", "Safety"),
            RequirementDefinition("FCC-3.4", "1.3", "DO-178C Compliance", 
                                "Software that commands primary flight controls shall be developed to meet DO‑178C DAL A or B objectives, including MC/DC coverage for DAL A.", 
                                "FCC", "A", "Safety"),
            
            RequirementDefinition("FCC-4.1", "1.4", "Timing Verification", 
                                "Lab/HIL tests demonstrate all functional modes under normal and fault conditions meet the timing and performance constraints.", 
                                "FCC", "A", "Verification"),
            RequirementDefinition("FCC-4.2", "1.4", "Coverage Analysis", 
                                "Structural coverage analysis meets DO‑178C DAL A/B guidelines (decision or MC/DC coverage as required), with no missed or partial paths for flight-critical logic.", 
                                "FCC", "A", "Verification"),
            
            # AFD Requirements (Section 2)
            RequirementDefinition("AFD-1.1", "2.1", "High-Level Mode Logic", 
                                "The Flight Director/Mode Manager shall interpret pilot selections (heading, altitude, approach) and flight plan data from the FMS, then issue discrete mode commands.", 
                                "AFD", "B", "Functional"),
            RequirementDefinition("AFD-1.2", "2.1", "Mode Transitions", 
                                "Transition rules between modes (e.g., from Climb to Cruise, or Approach to Go‑Around) shall be explicitly defined in software logic, ensuring no abrupt or contradictory control commands.", 
                                "AFD", "B", "Functional"),
            RequirementDefinition("AFD-1.3", "2.1", "Pilot Override", 
                                "Pilot override shall be recognized immediately (< 100 ms), disengaging or suspending the active mode as required.", 
                                "AFD", "B", "Functional"),
            
            RequirementDefinition("AFD-2.1", "2.2", "Mode Transition Timing", 
                                "Engaging a new mode shall occur within 1 second after pilot selection, with a smooth control law handover and no uncommanded attitude changes > ±5°.", 
                                "AFD", "B", "Performance"),
            RequirementDefinition("AFD-2.2", "2.2", "Mode Command Integrity", 
                                "The Flight Director autopilot instructions must remain within safe flight envelope parameters (bank angle, pitch angle, speed constraints) as specified by the system-level design.", 
                                "AFD", "B", "Performance"),
            RequirementDefinition("AFD-2.3", "2.2", "Annunciation Timing", 
                                "Mode annunciations on cockpit displays and aural alerts (as applicable) must update consistently within 0.5 seconds of mode engagement/disengagement.", 
                                "AFD", "B", "Performance"),
            
            RequirementDefinition("AFD-3.1", "2.3", "DAL Allocation", 
                                "Mode management software that directly influences flight path and control authority shall meet DO‑178C DAL B (or A if system safety analysis dictates).", 
                                "AFD", "B", "Safety"),
            RequirementDefinition("AFD-3.2", "2.3", "Partitioning", 
                                "If the Flight Director / Mode Manager is in the same hardware as other avionics, it shall remain logically partitioned or otherwise isolated per DO‑178C to prevent unauthorized interference from lower-criticality functions.", 
                                "AFD", "B", "Safety"),
            
            RequirementDefinition("AFD-4.1", "2.4", "Requirements Validation", 
                                "Requirement-based testing (per DO‑178C Objectives A-3, A-4) ensures each mode function is exercised under nominal and off-nominal conditions.", 
                                "AFD", "B", "Verification"),
            RequirementDefinition("AFD-4.2", "2.4", "Annunciation Verification", 
                                "Verified display/annunciation updates within 0.5 seconds, confirmed via lab or flight test instrumentation logs.", 
                                "AFD", "B", "Verification"),
            
            # Sensor Requirements (Section 3)
            RequirementDefinition("SENSOR-1.1", "3.1", "Sensor Inputs", 
                                "The system shall accept real-time data from pitot-static systems (airspeed, altitude), INS/GPS (position, attitude, rates), and AoA sensors.", 
                                "SENSOR", "B", "Functional"),
            RequirementDefinition("SENSOR-1.2", "3.1", "Fusion & Validation Logic", 
                                "Invalid or spurious sensor data (e.g., frozen pitot tube) shall be flagged within 200 ms, triggering fallback data sources or pilot alerts.", 
                                "SENSOR", "B", "Functional"),
            
            RequirementDefinition("SENSOR-2.1", "3.2", "Update Rate", 
                                "Sensor data inputs must be processed at a minimum of 40 Hz for stable autopilot control loops.", 
                                "SENSOR", "B", "Performance"),
            RequirementDefinition("SENSOR-2.2", "3.2", "Accuracy Tolerances", 
                                "The system shall not exceed ±3 knots error in airspeed measurement when sensors are within design limits (partial or full redundancy).", 
                                "SENSOR", "B", "Performance"),
            RequirementDefinition("SENSOR-2.3", "3.2", "Timing Bounds", 
                                "End-to-end sensor pipeline latency (raw sensor reading → fused state variable) must be < 50 ms in normal operation.", 
                                "SENSOR", "B", "Performance"),
            
            RequirementDefinition("SENSOR-3.1", "3.3", "DO-178C Compliance", 
                                "Software that reads and validates safety-critical sensor data must meet at least DAL B if it directly affects flight control decisions.", 
                                "SENSOR", "B", "Safety"),
            RequirementDefinition("SENSOR-3.2", "3.3", "Built-In Tests", 
                                "The sensor interface software shall run built-in self-tests (e.g., reasonableness checks) at power-up and periodically to detect malfunctioning lines or boards.", 
                                "SENSOR", "B", "Safety"),
            
            RequirementDefinition("SENSOR-4.1", "3.4", "Sensor Fusion Testing", 
                                "In HIL testing, artificially inject sensor drift, spikes, or dropouts to confirm that the autopilot either rejects faulty data or switches to an alternate channel.", 
                                "SENSOR", "B", "Verification"),
            RequirementDefinition("SENSOR-4.2", "3.4", "Coverage Verification", 
                                "Decision coverage or MC/DC coverage in sensor-interface modules (DAL B/A) verifies all error-handling and fallback paths.", 
                                "SENSOR", "B", "Verification"),
            RequirementDefinition("SENSOR-4.3", "3.4", "Tolerance Verification", 
                                "Acceptance if the fused attitude and airspeed remain within ±X% of reference instrumentation across entire test flight envelopes.", 
                                "SENSOR", "B", "Verification"),
            
            # FEP Requirements (Section 4)
            RequirementDefinition("FEP-1.1", "4.1", "Envelope Limits", 
                                "FEP shall continuously monitor speed, angle-of-attack, bank, and pitch angles, intervening if the aircraft approaches or exceeds safe operating limits.", 
                                "FEP", "A", "Functional"),
            RequirementDefinition("FEP-1.2", "4.1", "Protective Actions", 
                                "FEP can override or limit autopilot control inputs (elevator/rudder/ailerons) whenever it detects an impending stall, overspeed, or overbank condition.", 
                                "FEP", "A", "Functional"),
            
            RequirementDefinition("FEP-2.1", "4.2", "Intervention Timing", 
                                "From detection of an envelope exceedance condition (e.g., AoA > critical threshold) to autopilot override command shall occur within 200 ms.", 
                                "FEP", "A", "Performance"),
            RequirementDefinition("FEP-2.2", "4.2", "Control Authority Limitation", 
                                "FEP shall limit pitch-up commands to maintain AoA below a certain threshold, with an accuracy of ±0.5° AoA.", 
                                "FEP", "A", "Performance"),
            RequirementDefinition("FEP-2.3", "4.2", "Overspeed Prevention", 
                                "If the aircraft's speed approaches 5 knots below VMO, FEP initiates a nose-up pitch command or other limiting action to prevent exceedance.", 
                                "FEP", "A", "Performance"),
            
            RequirementDefinition("FEP-3.1", "4.3", "DAL A Allocation", 
                                "Because loss of envelope protection in certain aircraft types could lead to a catastrophic event, the FEP software is typically assigned DAL A.", 
                                "FEP", "A", "Safety"),
            RequirementDefinition("FEP-3.2", "4.3", "Hazard Analysis Mapping", 
                                "System-level hazard analyses (ARP4754A) must confirm that FEP alerts and interventions mitigate catastrophic flight conditions (stall, overspeed).", 
                                "FEP", "A", "Safety"),
            
            RequirementDefinition("FEP-4.1", "4.4", "Test Scenarios", 
                                "Simulator/HIL and flight test runs approaching edges of the flight envelope: near-stall speeds, maximum operating speeds, and high bank angles.", 
                                "FEP", "A", "Verification"),
            RequirementDefinition("FEP-4.2", "4.4", "Timing Verification", 
                                "Verified that FEP response is within the specified 200 ms limit and that protective deflections do not cause unintended attitude excursions.", 
                                "FEP", "A", "Verification"),
            RequirementDefinition("FEP-4.3", "4.4", "Coverage Metrics", 
                                "No open critical anomalies (Category 1/2) in hazard detection or override logic at final release.", 
                                "FEP", "A", "Verification"),
            
            # Stall Protection Requirements (Section 5)
            RequirementDefinition("STALL-1.1", "5.1", "Stall Detection", 
                                "The Stall Protection function shall monitor AoA, airspeed trends, and pitch rates to identify approach-to-stall or stall events.", 
                                "STALL", "A", "Functional"),
            RequirementDefinition("STALL-1.2", "5.1", "Reversionary Behavior", 
                                "If Stall Protection triggers and the autopilot is active, the system must either coordinate with or temporarily override autopilot pitch commands to reduce AoA.", 
                                "STALL", "A", "Functional"),
            
            RequirementDefinition("STALL-2.1", "5.2", "Stall Warning Threshold", 
                                "The threshold for pre-stall warning (stick shaker) must activate at least 5 knots (or an angle-of-attack margin) above actual stall speed.", 
                                "STALL", "A", "Performance"),
            RequirementDefinition("STALL-2.2", "5.2", "Stick Pusher Timing", 
                                "If the pilot does not correct the approach-to-stall, a stick pusher command shall activate within 1 second of sustained critical AoA exceedance.", 
                                "STALL", "A", "Performance"),
            
            RequirementDefinition("STALL-3.1", "5.3", "DAL A Classification", 
                                "Because incorrect stall detection or pusher activation can be hazardous, the Stall Protection logic typically falls under DAL A.", 
                                "STALL", "A", "Safety"),
            RequirementDefinition("STALL-3.2", "5.3", "Integration with FEP", 
                                "The Stall Protection function must coordinate with or embed within the broader Envelope Protection system.", 
                                "STALL", "A", "Safety"),
            
            RequirementDefinition("STALL-4.1", "5.4", "System Testing", 
                                "Induce near-stall flight conditions in a simulator or safe flight test environment; verify timely warnings and stick pusher behavior.", 
                                "STALL", "A", "Verification"),
            RequirementDefinition("STALL-4.2", "5.4", "Objective Metrics", 
                                "The measured AoA at warning onset vs. actual stall AoA must match the design margin (e.g., 5° margin).", 
                                "STALL", "A", "Verification"),
        ]
    
    def scan_directory(self, source_dir: str) -> None:
        """Scan a directory tree for requirement traces."""
        source_path = Path(source_dir)
        if not source_path.exists():
            print(f"Error: Source directory '{source_dir}' does not exist")
            return
        
        print(f"Scanning directory: {source_dir}")
        
        for root, dirs, files in os.walk(source_path):
            # Skip build and hidden directories
            dirs[:] = [d for d in dirs if not d.startswith('.') and d not in ['build', 'cmake-build-debug', 'cmake-build-release']]
            
            for file in files:
                file_path = Path(root) / file
                if file_path.suffix in self.source_extensions:
                    self._scan_file(file_path)
        
        print(f"Found {len(self.traces)} requirement traces")
    
    def _scan_file(self, file_path: Path) -> None:
        """Scan a single source file for requirement traces."""
        try:
            with open(file_path, 'r', encoding='utf-8', errors='ignore') as f:
                content = f.read()
            
            # Find all requirement traces
            for match in self.trace_pattern.finditer(content):
                requirement_id = match.group(1)
                description = match.group(2)
                line_number = content[:match.start()].count('\n') + 1
                
                # Find the enclosing function
                function_name = self._find_function_name(content, match.start())
                
                trace = RequirementTrace(
                    requirement_id=requirement_id,
                    source_file=str(file_path),
                    source_line=line_number,
                    function_name=function_name,
                    description=description
                )
                
                self.traces.append(trace)
        
        except Exception as e:
            print(f"Warning: Could not scan file {file_path}: {e}")
    
    def _find_function_name(self, content: str, position: int) -> str:
        """Find the function name that contains the given position."""
        # Look backwards from the position to find the function
        content_before = content[:position]
        
        # Find all function definitions before this position
        functions = []
        for match in self.function_pattern.finditer(content_before):
            function_name = match.group(1)
            function_start = match.start()
            
            # Find the matching closing brace
            brace_count = 1
            search_start = match.end()
            function_end = len(content)
            
            for i in range(search_start, len(content)):
                if content[i] == '{':
                    brace_count += 1
                elif content[i] == '}':
                    brace_count -= 1
                    if brace_count == 0:
                        function_end = i
                        break
            
            if function_start <= position <= function_end:
                functions.append((function_name, function_start))
        
        # Return the most recently defined function (closest to the position)
        if functions:
            functions.sort(key=lambda x: x[1], reverse=True)
            return functions[0][0]
        
        return "unknown"
    
    def generate_traceability_matrix(self) -> str:
        """Generate a comprehensive traceability matrix report."""
        report = []
        report.append("Requirements Traceability Matrix Report")
        report.append("=" * 50)
        report.append("")
        
        # Header
        report.append(f"{'Requirement ID':<15} | {'Component':<10} | {'Source File':<30} | {'Line':<6} | {'Function':<25} | {'Description':<40}")
        report.append("-" * 130)
        
        # Sort traces by requirement ID
        sorted_traces = sorted(self.traces, key=lambda t: t.requirement_id)
        
        for trace in sorted_traces:
            filename = Path(trace.source_file).name
            report.append(f"{trace.requirement_id:<15} | {self._get_component(trace.requirement_id):<10} | {filename:<30} | {trace.source_line:<6} | {trace.function_name:<25} | {trace.description:<40}")
        
        # Summary section
        report.append("")
        report.append("Traceability Summary")
        report.append("=" * 20)
        
        expected_req_ids = {req.requirement_id for req in self.expected_requirements}
        traced_req_ids = {trace.requirement_id for trace in self.traces}
        
        untraced = expected_req_ids - traced_req_ids
        orphaned = traced_req_ids - expected_req_ids
        
        report.append(f"Total Expected Requirements: {len(expected_req_ids)}")
        report.append(f"Requirements with Traces: {len(traced_req_ids)}")
        report.append(f"Untraced Requirements: {len(untraced)}")
        report.append(f"Orphaned Traces: {len(orphaned)}")
        
        coverage = ((len(expected_req_ids) - len(untraced)) / len(expected_req_ids) * 100) if expected_req_ids else 0
        report.append(f"Traceability Coverage: {coverage:.1f}%")
        
        if untraced:
            report.append("")
            report.append("Untraced Requirements:")
            for req_id in sorted(untraced):
                req_def = next((r for r in self.expected_requirements if r.requirement_id == req_id), None)
                if req_def:
                    report.append(f"  - {req_id}: {req_def.title}")
        
        if orphaned:
            report.append("")
            report.append("Orphaned Traces:")
            for req_id in sorted(orphaned):
                report.append(f"  - {req_id}")
        
        return "\n".join(report)
    
    def generate_gap_analysis(self) -> str:
        """Generate a gap analysis report for certification compliance."""
        report = []
        report.append("Requirements Traceability Gap Analysis")
        report.append("=" * 40)
        report.append("")
        
        expected_req_ids = {req.requirement_id for req in self.expected_requirements}
        traced_req_ids = {trace.requirement_id for trace in self.traces}
        
        untraced = expected_req_ids - traced_req_ids
        orphaned = traced_req_ids - expected_req_ids
        
        if not untraced and not orphaned:
            report.append("✓ No traceability gaps found. All requirements are properly traced.")
            return "\n".join(report)
        
        if untraced:
            report.append("❌ CRITICAL: Untraced Requirements")
            report.append("=" * 35)
            report.append("The following requirements have no implementation traces:")
            report.append("")
            
            # Group by component
            untraced_by_component = {}
            for req_id in untraced:
                req_def = next((r for r in self.expected_requirements if r.requirement_id == req_id), None)
                if req_def:
                    component = req_def.component
                    if component not in untraced_by_component:
                        untraced_by_component[component] = []
                    untraced_by_component[component].append(req_def)
            
            for component, reqs in sorted(untraced_by_component.items()):
                report.append(f"{component} Component:")
                for req in sorted(reqs, key=lambda r: r.requirement_id):
                    report.append(f"  - {req.requirement_id}: {req.title}")
                    report.append(f"    Section {req.section}: {req.description[:100]}...")
                report.append("")
            
            report.append("Action Required: Add AP_REQUIREMENT_TRACE() macros to implementation code.")
            report.append("")
        
        if orphaned:
            report.append("⚠️  WARNING: Orphaned Implementations")
            report.append("=" * 35)
            report.append("The following implementations reference unknown requirements:")
            report.append("")
            
            for req_id in sorted(orphaned):
                traces = [t for t in self.traces if t.requirement_id == req_id]
                for trace in traces:
                    filename = Path(trace.source_file).name
                    report.append(f"  - {req_id} in {filename}:{trace.source_line} ({trace.function_name})")
            
            report.append("")
            report.append("Action Required: Verify requirement IDs or update expected requirements list.")
        
        return "\n".join(report)
    
    def generate_json_report(self) -> Dict:
        """Generate a JSON report for automated processing."""
        expected_req_ids = {req.requirement_id for req in self.expected_requirements}
        traced_req_ids = {trace.requirement_id for trace in self.traces}
        
        return {
            "scan_summary": {
                "total_files_scanned": len({trace.source_file for trace in self.traces}),
                "total_traces_found": len(self.traces),
                "expected_requirements": len(expected_req_ids),
                "traced_requirements": len(traced_req_ids),
                "untraced_requirements": len(expected_req_ids - traced_req_ids),
                "orphaned_traces": len(traced_req_ids - expected_req_ids),
                "coverage_percentage": ((len(expected_req_ids) - len(expected_req_ids - traced_req_ids)) / len(expected_req_ids) * 100) if expected_req_ids else 0
            },
            "traces": [
                {
                    "requirement_id": trace.requirement_id,
                    "source_file": trace.source_file,
                    "source_line": trace.source_line,
                    "function_name": trace.function_name,
                    "description": trace.description,
                    "component": self._get_component(trace.requirement_id)
                }
                for trace in self.traces
            ],
            "untraced_requirements": list(expected_req_ids - traced_req_ids),
            "orphaned_traces": list(traced_req_ids - expected_req_ids),
            "expected_requirements": [
                {
                    "requirement_id": req.requirement_id,
                    "section": req.section,
                    "title": req.title,
                    "description": req.description,
                    "component": req.component,
                    "dal": req.dal,
                    "category": req.category
                }
                for req in self.expected_requirements
            ]
        }
    
    def _get_component(self, requirement_id: str) -> str:
        """Extract component name from requirement ID."""
        if requirement_id.startswith("FCC-"):
            return "FCC"
        elif requirement_id.startswith("AFD-"):
            return "AFD"
        elif requirement_id.startswith("SENSOR-"):
            return "SENSOR"
        elif requirement_id.startswith("FEP-"):
            return "FEP"
        elif requirement_id.startswith("STALL-"):
            return "STALL"
        else:
            return "UNKNOWN"
    
    def generate_cmake_integration(self) -> str:
        """Generate CMake integration code for automated verification."""
        cmake_code = '''
# Requirements Traceability Verification
# =====================================
# This CMake script integrates requirements traceability verification
# into the build process for DO-178C certification compliance.

# Find Python3 for running the scanner
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Define the requirements scanner target
add_custom_target(verify_requirements
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/requirements_scanner.py
            --source-dir ${CMAKE_SOURCE_DIR}/src
            --source-dir ${CMAKE_SOURCE_DIR}/include
            --output ${CMAKE_BINARY_DIR}/requirements_traceability_report.txt
            --json-output ${CMAKE_BINARY_DIR}/requirements_traceability.json
            --fail-on-gaps
    COMMENT "Verifying requirements traceability for DO-178C certification"
    VERBATIM
)

# Add dependency to ensure verification runs during build
add_dependencies(${PROJECT_NAME} verify_requirements)

# Install traceability reports
install(FILES
    ${CMAKE_BINARY_DIR}/requirements_traceability_report.txt
    ${CMAKE_BINARY_DIR}/requirements_traceability.json
    DESTINATION share/certification
    OPTIONAL
)
'''
        return cmake_code

def main():
    parser = argparse.ArgumentParser(
        description="Scan source code for requirements traceability markers",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s src/                           # Scan src/ directory
  %(prog)s --json-output report.json src/ # Generate JSON report
  %(prog)s --fail-on-gaps src/            # Exit with error if gaps found
        """
    )
    
    parser.add_argument("source_dirs", nargs="+", 
                       help="Source directories to scan")
    parser.add_argument("--output", "-o", 
                       help="Output file for traceability matrix report")
    parser.add_argument("--json-output", 
                       help="Output file for JSON report")
    parser.add_argument("--gap-analysis", 
                       help="Output file for gap analysis report")
    parser.add_argument("--fail-on-gaps", action="store_true",
                       help="Exit with error code if traceability gaps are found")
    parser.add_argument("--cmake-integration", 
                       help="Generate CMake integration file")
    parser.add_argument("--verbose", "-v", action="store_true",
                       help="Enable verbose output")
    
    args = parser.parse_args()
    
    scanner = RequirementsScanner()
    
    # Scan all provided directories
    for source_dir in args.source_dirs:
        scanner.scan_directory(source_dir)
    
    if not scanner.traces and args.verbose:
        print("Warning: No requirement traces found. Make sure source files contain AP_REQUIREMENT_TRACE() macros.")
    
    # Generate reports
    matrix_report = scanner.generate_traceability_matrix()
    gap_report = scanner.generate_gap_analysis()
    
    # Output to console if no output file specified
    if not args.output:
        print(matrix_report)
        print("\n" + "="*50 + "\n")
        print(gap_report)
    
    # Write matrix report
    if args.output:
        with open(args.output, 'w') as f:
            f.write(matrix_report)
        print(f"Traceability matrix report written to: {args.output}")
    
    # Write JSON report
    if args.json_output:
        json_report = scanner.generate_json_report()
        with open(args.json_output, 'w') as f:
            json.dump(json_report, f, indent=2)
        print(f"JSON report written to: {args.json_output}")
    
    # Write gap analysis report
    if args.gap_analysis:
        with open(args.gap_analysis, 'w') as f:
            f.write(gap_report)
        print(f"Gap analysis report written to: {args.gap_analysis}")
    
    # Generate CMake integration
    if args.cmake_integration:
        cmake_code = scanner.generate_cmake_integration()
        with open(args.cmake_integration, 'w') as f:
            f.write(cmake_code)
        print(f"CMake integration written to: {args.cmake_integration}")
    
    # Check for gaps and exit with error if requested
    if args.fail_on_gaps:
        expected_req_ids = {req.requirement_id for req in scanner.expected_requirements}
        traced_req_ids = {trace.requirement_id for trace in scanner.traces}
        untraced = expected_req_ids - traced_req_ids
        orphaned = traced_req_ids - expected_req_ids
        
        if untraced or orphaned:
            print(f"\nError: Found {len(untraced)} untraced requirements and {len(orphaned)} orphaned traces")
            sys.exit(1)
    
    print(f"\nScan complete. Found {len(scanner.traces)} requirement traces.")

if __name__ == "__main__":
    main()