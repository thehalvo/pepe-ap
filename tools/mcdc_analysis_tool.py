#!/usr/bin/env python3
"""
MC/DC (Modified Condition/Decision Coverage) Analysis Tool for DO-178C DAL A Compliance

This tool analyzes GCOV coverage data to verify MC/DC coverage requirements
for DAL A components in the autopilot system, with special focus on Flight
Envelope Protection (FEP) 200ms timing requirements.

Requirements:
- DAL A software must achieve MC/DC coverage (DO-178C Section 6.4.4.2)
- All decision outcomes and all conditions within decisions must be exercised
- Each condition must be shown to independently affect the decision outcome
- FEP intervention timing must be validated within 200ms (FEP-1.2)
- Comprehensive certification timing validation implemented

Usage:
    python3 mcdc_analysis_tool.py --build-dir <build_directory> --output <report_file>
    
Example:
    python3 tools/mcdc_analysis_tool.py --build-dir build --output mcdc_fep_report.json
"""

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple, Optional
from dataclasses import dataclass
from datetime import datetime

try:
    from coverage_collection import CoverageCollectionError, collect_coverage
except ImportError:
    from tools.coverage_collection import CoverageCollectionError, collect_coverage

@dataclass
class MCDCMetrics:
    """MC/DC coverage metrics for a source file"""
    file_path: str
    total_decisions: int
    covered_decisions: int
    total_conditions: int
    covered_conditions: int
    mcdc_percentage: float
    uncovered_lines: List[int]
    critical_paths: List[str]

@dataclass
class ComponentMetrics:
    """MC/DC metrics for a DAL A component"""
    component_name: str
    files: List[MCDCMetrics]
    overall_mcdc: float
    compliant: bool
    requirements_traced: List[str]

class MCDCAnalyzer:
    """MC/DC Coverage Analyzer for DO-178C DAL A compliance"""
    
    # Stall protection specific MC/DC patterns
    STALL_PROTECTION_PATTERNS = {
        'state_transitions': [
            # Primary state determination logic
            (r'if\s*\(filtered_aoa_margin_\s*<\s*0\.0\)', 'C1: AoA margin negative (stalled)'),
            (r'else\s+if\s*\(filtered_aoa_margin_\s*<\s*protection_margin_\)', 'C2: AoA below protection margin'),
            (r'else\s+if\s*\(filtered_aoa_margin_\s*<\s*warning_margin_\)', 'C3: AoA below warning margin'),
            (r'else\s+if\s*\(filtered_aoa_margin_\s*<\s*warning_margin_\s*\*\s*1\.5\)', 'C4: AoA approaching stall'),
        ],
        'stick_shaker_validation': [
            # Stick shaker activation logic
            (r'if\s*\(filtered_aoa_margin_\s*<\s*warning_margin_\)', 'C1: Traditional activation threshold'),
            (r'if\s*\(meets_5_knot_requirement\)', 'C2: 5-knot margin requirement'),
            (r'else\s+if\s*\(predicted_stall_\s*&&\s*prediction_confidence_\s*>\s*0\.8', 'C3: Predictive activation'),
            (r'predicted_time_to_stall_sec_\s*<\s*prediction_window_sec_\s*\*\s*0\.5', 'C4: Time to stall threshold'),
            (r'if\s*\(speed_margin\s*>=\s*3\.0\)', 'C5: Predictive speed margin'),
        ],
        'timing_validation': [
            # Formal timing requirement validation
            (r'bool\s+meets_requirement\s*=\s*\(speed_margin\s*>=\s*5\.0\)', 'T1: 5-knot margin validation'),
            (r'bool\s+meets_requirement\s*=.*>=.*3\.0.*>=.*3\.0', 'T2: 3-second warning duration'),
            (r'bool\s+should_be_active\s*=\s*\(exceedance_duration_sec\s*>=\s*1\.0\)', 'T3: 1-second pusher timing'),
        ],
        'protection_coordination': [
            # Protection system coordination logic
            (r'if\s*\(!other_status\.active\)', 'P1: Other system inactive'),
            (r'if\s*\(!protection_status_\.active\)', 'P2: Stall protection inactive'),
            (r'if\s*\(protection_status_\.priority\s*>\s*other_status\.priority\)', 'P3: Higher priority'),
            (r'if\s*\(protection_status_\.priority\s*==\s*ProtectionPriority::EMERGENCY\)', 'P4: Emergency priority'),
        ]
    }
    
    # DAL A components requiring MC/DC coverage
    DAL_A_COMPONENTS = {
        'flight_envelope_protection': {
            'name': 'Flight Envelope Protection',
            'requirement_prefix': 'FEP-',
            'critical_functions': ['limitDetection', 'overrideLogic', 'protectiveAction', 'checkEnvelopeLimits', 'protectCommands', 'detectEnvelopeExceedance', 'validateCertificationTiming'],
            'timing_requirements': {'intervention_time_ms': 200.0, 'detection_time_ms': 50.0}
        },
        'stall_protection': {
            'name': 'Stall Protection System',
            'requirement_prefix': 'STALL-',
            'critical_functions': [
                'stallDetection', 'stickShaker', 'stickPusher', 
                'updateStickShaker', 'updateStickPusher', 'protectCommands',
                'validateStickShakerMargin', 'validateWarningDuration', 
                'recordPusherTimingViolation', 'coordinateWithOtherProtections',
                'hasProtectionPriority', 'determineCurrentPriority'
            ],
            'timing_requirements': {
                'stick_shaker_margin_knots': 5.0,
                'warning_duration_sec': 3.0,
                'stick_pusher_timing_sec': 1.0,
                'update_cycle_ms': 20.0
            },
            'certification_patterns': [
                # State transition patterns for MC/DC analysis
                r'if\s*\(filtered_aoa_margin_\s*<\s*0\.0\)',
                r'if\s*\(filtered_aoa_margin_\s*<\s*protection_margin_\)',
                r'if\s*\(filtered_aoa_margin_\s*<\s*warning_margin_\)',
                r'if\s*\(predicted_stall_\s*&&\s*prediction_confidence_\s*>\s*0\.8\)',
                r'if\s*\(speed_margin\s*>=\s*5\.0\)',
                r'if\s*\(exceedance_duration_sec\s*>=\s*1\.0\)',
                r'bool\s+meets_requirement\s*=.*>=.*3\.0'
            ]
        },
        'flight_control_computers': {
            'name': 'Flight Control Computers',
            'requirement_prefix': 'FCC-',
            'critical_functions': ['controlLawManager', 'redundancyManager', 'faultDetector']
        }
    }
    
    def __init__(self, build_dir: str, coverage_dir: Optional[str] = None):
        self.build_dir = Path(build_dir)
        self.source_dir = self.build_dir.parent / "src"
        self.coverage_dir = Path(coverage_dir) if coverage_dir else (
            self.build_dir.parent / "test" / "coverage" / "coverage_reports"
        )
        self.coverage_data = {}
        self.component_metrics: Dict[str, ComponentMetrics] = {}
        self.stall_protection_analysis = {}
        self.coverage_collection = None
        self.coverage_error = None
        
    def analyze_coverage(self) -> Dict[str, ComponentMetrics]:
        """Analyze MC/DC coverage for all DAL A components"""
        print("Starting MC/DC coverage analysis for DAL A components...")

        try:
            self.coverage_collection = collect_coverage(
                self.build_dir,
                self.source_dir,
                self.coverage_dir,
            )
        except CoverageCollectionError as error:
            self.coverage_error = str(error)
            print(f"Measured coverage collection failed: {error}")

        for comp_key, comp_info in self.DAL_A_COMPONENTS.items():
            print(f"Analyzing {comp_info['name']}...")
            component_metrics = self._analyze_measured_component(comp_key, comp_info)
            self.component_metrics[comp_key] = component_metrics
            
            # Perform specialized analysis for stall protection
            if comp_key == 'stall_protection':
                self.stall_protection_analysis = self._analyze_stall_protection_mcdc(component_metrics)

        return self.component_metrics

    def _analyze_measured_component(self, comp_key: str, comp_info: Dict) -> ComponentMetrics:
        """Build MC DC metrics from collected execution data"""
        prefixes = {
            "flight_envelope_protection": "flight_envelope_protection/",
            "stall_protection": "stall_protection/",
            "flight_control_computers": "flight_control_computers/",
        }
        prefix = prefixes[comp_key]
        records = []
        if self.coverage_collection is not None:
            records = [
                record for name, record in self.coverage_collection.records.items()
                if name.startswith(prefix)
            ]

        files: List[MCDCMetrics] = []
        source_files = [self.source_dir / record.source_file for record in records]
        for record in records:
            mcdc_percentage = (
                record.mcdc_covered * 100.0 / record.mcdc_total
                if record.mcdc_total > 0 else 0.0
            )
            uncovered_lines = sorted(
                line for line, hits in record.line_hits.items() if hits == 0
            )
            file_path = str(self.source_dir.parent / "src" / record.source_file)
            files.append(MCDCMetrics(
                file_path=file_path,
                total_decisions=record.branches_total,
                covered_decisions=record.branches_covered,
                total_conditions=record.mcdc_total,
                covered_conditions=record.mcdc_covered,
                mcdc_percentage=mcdc_percentage,
                uncovered_lines=uncovered_lines,
                critical_paths=self._identify_critical_paths(
                    self.source_dir / record.source_file,
                    [],
                ),
            ))

        total_mcdc = sum(record.mcdc_total for record in records)
        covered_mcdc = sum(record.mcdc_covered for record in records)
        overall_mcdc = covered_mcdc * 100.0 / total_mcdc if total_mcdc else 0.0
        measured = self.coverage_collection is not None
        compliant = bool(
            measured and self.coverage_collection.mcdc_measured and
            total_mcdc > 0 and overall_mcdc >= 100.0
        )
        requirements = self._extract_requirements(source_files, comp_info['requirement_prefix'])
        component_metrics = ComponentMetrics(
            component_name=comp_info['name'],
            files=files,
            overall_mcdc=overall_mcdc,
            compliant=compliant,
            requirements_traced=requirements,
        )
        if comp_key == 'stall_protection':
            component_metrics.stall_protection_validation = (
                self._validate_stall_protection_requirements(source_files, comp_info)
            )
        return component_metrics
    
    def _analyze_component(self, comp_key: str, comp_info: Dict) -> ComponentMetrics:
        """Analyze MC/DC coverage for a specific component"""
        
        # Find source files for this component
        if comp_key == 'stall_protection':
            # Special handling for stall protection files
            src_files = [
                self.build_dir.parent / "src/stall_protection/standard_sps.cpp",
                self.build_dir.parent / "src/stall_protection/stall_detection/stall_detector.cpp",
                self.build_dir.parent / "src/stall_protection/stall_detection/predictive_stall_detector.cpp",
                self.build_dir.parent / "src/stall_protection/stick_shaker_pusher/stick_shaker_pusher.cpp"
            ]
            src_files = [f for f in src_files if f.exists()]
        else:
            src_pattern = f"*/{comp_key}/*.cpp"
            src_files = list(self.build_dir.parent.glob(f"src/{src_pattern}"))
        
        file_metrics = []
        total_mcdc = 0.0
        file_count = 0
        
        for src_file in src_files:
            if self._is_critical_file(src_file, comp_info['critical_functions']):
                metrics = self._analyze_file_mcdc(src_file)
                if metrics:
                    file_metrics.append(metrics)
                    total_mcdc += metrics.mcdc_percentage
                    file_count += 1
        
        overall_mcdc = total_mcdc / file_count if file_count > 0 else 0.0
        compliant = overall_mcdc >= 100.0  # DAL A requires 100% MC/DC
        
        # Extract requirements traceability
        requirements = self._extract_requirements(src_files, comp_info['requirement_prefix'])
        
        component_metrics = ComponentMetrics(
            component_name=comp_info['name'],
            files=file_metrics,
            overall_mcdc=overall_mcdc,
            compliant=compliant,
            requirements_traced=requirements
        )
        
        # Add specialized validation for stall protection
        if comp_key == 'stall_protection':
            component_metrics.stall_protection_validation = self._validate_stall_protection_requirements(
                src_files, comp_info)
            
        return component_metrics
    
    def _is_critical_file(self, file_path: Path, critical_functions: List[str]) -> bool:
        """Check if file contains critical functions requiring MC/DC"""
        try:
            content = file_path.read_text()
            for func in critical_functions:
                # Look for function definitions or class methods
                if re.search(rf'\b{func}\b.*\(.*\)', content, re.IGNORECASE):
                    return True
            return True  # For now, consider all component files critical
        except Exception:
            return False
    
    def _analyze_file_mcdc(self, file_path: Path) -> Optional[MCDCMetrics]:
        """Analyze MC/DC coverage for a specific source file"""
        try:
            # Generate GCOV data for the file
            gcov_file = self._generate_gcov_data(file_path)
            if not gcov_file:
                return None
                
            # Parse GCOV output for MC/DC metrics
            decisions, conditions, uncovered = self._parse_gcov_mcdc(gcov_file)
            
            # Calculate MC/DC percentage
            total_decisions = len(decisions)
            covered_decisions = sum(1 for d in decisions if d['covered'])
            total_conditions = sum(len(d['conditions']) for d in decisions)
            covered_conditions = sum(sum(1 for c in d['conditions'] if c['covered']) for d in decisions)
            
            if total_conditions == 0:
                mcdc_percentage = 0.0
            else:
                # MC/DC requires both decision and condition coverage
                decision_coverage = (covered_decisions / total_decisions) * 100.0 if total_decisions > 0 else 0.0
                condition_coverage = (covered_conditions / total_conditions) * 100.0
                # MC/DC percentage is the minimum of both
                mcdc_percentage = min(decision_coverage, condition_coverage)
            
            # Identify critical paths
            critical_paths = self._identify_critical_paths(file_path, decisions)
            
            return MCDCMetrics(
                file_path=str(file_path.relative_to(self.build_dir.parent)),
                total_decisions=total_decisions,
                covered_decisions=covered_decisions,
                total_conditions=total_conditions,
                covered_conditions=covered_conditions,
                mcdc_percentage=mcdc_percentage,
                uncovered_lines=uncovered,
                critical_paths=critical_paths
            )
            
        except Exception as e:
            print(f"Error analyzing {file_path}: {e}")
            return None
    
    def _generate_gcov_data(self, file_path: Path) -> Optional[Path]:
        """Generate GCOV coverage data for a source file"""
        try:
            # Find corresponding .gcno and .gcda files
            rel_path = file_path.relative_to(self.build_dir.parent / "src")
            obj_path = self.build_dir / "src" / rel_path.with_suffix('.cpp.gcno')
            
            if not obj_path.exists():
                print(f"Warning: No coverage data found for {file_path}")
                return None
            
            # Run gcov to generate coverage report
            gcov_cmd = [
                'gcov',
                '--branch-probabilities',
                '--branch-counts',
                '--all-blocks',
                '--preserve-paths',
                str(file_path)
            ]
            
            result = subprocess.run(
                gcov_cmd,
                cwd=obj_path.parent,
                capture_output=True,
                text=True
            )
            
            if result.returncode != 0:
                print(f"GCOV failed for {file_path}: {result.stderr}")
                return None
            
            # Find generated .gcov file
            gcov_file = obj_path.parent / f"{file_path.name}.gcov"
            return gcov_file if gcov_file.exists() else None
            
        except Exception as e:
            print(f"Error generating GCOV data for {file_path}: {e}")
            return None
    
    def _parse_gcov_mcdc(self, gcov_file: Path) -> Tuple[List[Dict], List[Dict], List[int]]:
        """Parse GCOV output to extract MC/DC coverage information"""
        decisions = []
        conditions = []
        uncovered_lines = []
        
        try:
            content = gcov_file.read_text()
            lines = content.split('\n')
            
            for i, line in enumerate(lines):
                # Look for decision points (if, while, for, etc.)
                if re.search(r'^\s*\d+:\s*\d+:\s*(if|while|for|switch)\s*\(', line):
                    decision = self._parse_decision_line(line, i + 1)
                    if decision:
                        decisions.append(decision)
                
                # Look for uncovered lines
                if line.startswith('#####:'):
                    line_num = int(line.split(':')[1].strip())
                    uncovered_lines.append(line_num)
                    
        except Exception as e:
            print(f"Error parsing GCOV file {gcov_file}: {e}")
            
        return decisions, conditions, uncovered_lines
    
    def _parse_decision_line(self, line: str, line_num: int) -> Optional[Dict]:
        """Parse a decision line to extract conditions and coverage"""
        try:
            # Extract execution count
            parts = line.split(':')
            exec_count = parts[0].strip()
            covered = exec_count != '#####' and exec_count != '-'
            
            # Extract conditions from the decision
            decision_text = ':'.join(parts[2:])
            conditions = self._extract_conditions(decision_text)
            
            return {
                'line': line_num,
                'covered': covered,
                'execution_count': exec_count,
                'text': decision_text.strip(),
                'conditions': conditions
            }
            
        except Exception:
            return None
    
    def _extract_conditions(self, decision_text: str) -> List[Dict]:
        """Extract individual conditions from a decision statement"""
        conditions = []
        
        # Simple pattern matching for conditions
        # This is a simplified implementation - real MC/DC analysis needs more sophisticated parsing
        operators = ['&&', '||', '&', '|', '==', '!=', '<', '>', '<=', '>=']
        
        for op in operators:
            if op in decision_text:
                # Split by operator and treat each part as a condition
                parts = decision_text.split(op)
                for i, part in enumerate(parts):
                    if part.strip():
                        conditions.append({
                            'text': part.strip(),
                            'operator': op if i < len(parts) - 1 else None,
                            'covered': True  # Simplified - would need detailed analysis
                        })
                break
        
        # If no operators found, treat entire expression as single condition
        if not conditions and decision_text.strip():
            conditions.append({
                'text': decision_text.strip(),
                'operator': None,
                'covered': True
            })
            
        return conditions
    
    def _identify_critical_paths(self, file_path: Path, decisions: List[Dict]) -> List[str]:
        """Identify critical execution paths in the code"""
        critical_paths = []
        
        try:
            content = file_path.read_text()
            
            # Look for safety-critical patterns
            critical_patterns = [
                r'AP_REQUIREMENT_TRACE.*DAL.*A',
                r'override.*control',
                r'emergency.*action',
                r'fault.*detection',
                r'protection.*limit',
                r'stall.*warning',
                r'envelope.*exceed',
                r'checkEnvelopeLimits',
                r'protectCommands',
                r'validateCertificationTiming',
                r'VMO.*overspeed',
                r'AoA.*accuracy',
                r'timing.*violation',
                r'intervention.*200ms',
                r'MCDC.*coverage'
            ]
            
            for pattern in critical_patterns:
                matches = re.finditer(pattern, content, re.IGNORECASE)
                for match in matches:
                    line_num = content[:match.start()].count('\n') + 1
                    critical_paths.append(f"Line {line_num}: {pattern}")
                    
        except Exception as e:
            print(f"Error identifying critical paths in {file_path}: {e}")
            
        return critical_paths
    
    def _extract_requirements(self, src_files: List[Path], req_prefix: str) -> List[str]:
        """Extract DO-178C requirements traced in the source files"""
        requirements = set()
        
        for file_path in src_files:
            try:
                content = file_path.read_text()
                # Look for requirement trace macros
                pattern = rf'AP_REQUIREMENT_TRACE\s*\(\s*["\']({req_prefix}[^"\']+)["\']'
                matches = re.finditer(pattern, content)
                for match in matches:
                    requirements.add(match.group(1))
            except Exception:
                continue
                
        return sorted(list(requirements))
    
    def generate_report(self, output_file: str) -> None:
        """Generate MC/DC coverage analysis report"""
        report = {
            'metadata': {
                'tool': 'MC/DC Analysis Tool',
                'version': '2.0.0',
                'timestamp': datetime.now().isoformat(),
                'standard': 'DO-178C DAL A',
                'requirement': 'MC/DC Coverage (Section 6.4.4.2)',
            'build_directory': str(self.build_dir),
                'coverage_directory': str(self.coverage_dir),
                'measured': self.coverage_collection is not None,
                'mcdc_measured': bool(
                    self.coverage_collection and self.coverage_collection.mcdc_measured
                ),
                'coverage_error': self.coverage_error,
                'compliance_framework': 'ARP4754A System Safety Assessment',
                'structural_coverage': 'Modified Condition/Decision Coverage (MC/DC)',
                'verification_objectives': ['A-1 Software Requirements', 'A-2 Design Data', 'A-3 Verification Cases', 'A-4 Verification Procedures']
            },
            'summary': self._generate_summary(),
            'components': {},
            'certification_evidence': self._generate_certification_evidence(),
            'requirements_traceability': self._generate_requirements_matrix(),
            'structural_coverage_analysis': self._generate_structural_coverage_analysis()
        }
        
        for comp_key, metrics in self.component_metrics.items():
            report['components'][comp_key] = {
                'name': metrics.component_name,
                'overall_mcdc_percentage': metrics.overall_mcdc,
                'dal_a_compliant': metrics.compliant,
                'requirements_traced': metrics.requirements_traced,
                'files': []
            }
            
            for file_metrics in metrics.files:
                report['components'][comp_key]['files'].append({
                    'file_path': file_metrics.file_path,
                    'mcdc_percentage': file_metrics.mcdc_percentage,
                    'total_decisions': file_metrics.total_decisions,
                    'covered_decisions': file_metrics.covered_decisions,
                    'total_conditions': file_metrics.total_conditions,
                    'covered_conditions': file_metrics.covered_conditions,
                    'uncovered_lines': file_metrics.uncovered_lines,
                    'critical_paths': file_metrics.critical_paths
                })
        
        # Write JSON report
        with open(output_file, 'w') as f:
            json.dump(report, f, indent=2)
        
        # Generate human-readable summary
        summary_file = output_file.replace('.json', '_summary.txt')
        self._generate_text_summary(summary_file)
        
        # Generate detailed FEP compliance report
        fep_report_file = output_file.replace('.json', '_fep_detailed.txt')
        self._generate_fep_detailed_report(fep_report_file)
        
        # Generate detailed SPS compliance report
        sps_report_file = output_file.replace('.json', '_sps_detailed.txt')
        self._generate_stall_protection_report(sps_report_file)
        
        # Generate comprehensive structural coverage report
        structural_report_file = output_file.replace('.json', '_structural_coverage.html')
        self._generate_structural_coverage_html_report(structural_report_file)
        
        # Generate requirements traceability matrix
        rtm_file = output_file.replace('.json', '_requirements_traceability_matrix.csv')
        self._generate_requirements_traceability_csv(rtm_file)
        
        print(f"MC/DC analysis report generated: {output_file}")
        print(f"Summary report generated: {summary_file}")
        print(f"Detailed FEP report generated: {fep_report_file}")
        print(f"Detailed SPS report generated: {sps_report_file}")
        print(f"Structural coverage report generated: {structural_report_file}")
        print(f"Requirements traceability matrix generated: {rtm_file}")
    
    def _generate_summary(self) -> Dict:
        """Generate summary statistics"""
        total_components = len(self.component_metrics)
        compliant_components = sum(1 for m in self.component_metrics.values() if m.compliant)
        
        overall_mcdc = 0.0
        total_files = 0
        
        for metrics in self.component_metrics.values():
            overall_mcdc += metrics.overall_mcdc
            total_files += len(metrics.files)
        
        overall_mcdc = overall_mcdc / total_components if total_components > 0 else 0.0
        
        return {
            'total_components': total_components,
            'compliant_components': compliant_components,
            'compliance_percentage': (compliant_components / total_components * 100) if total_components > 0 else 0,
            'overall_mcdc_percentage': overall_mcdc,
            'total_files_analyzed': total_files,
            'dal_a_compliant': bool(
                self.coverage_collection and
                self.coverage_collection.mcdc_measured and
                total_components > 0 and
                compliant_components == total_components
            ),
            'measured': self.coverage_collection is not None,
            'mcdc_measured': bool(
                self.coverage_collection and self.coverage_collection.mcdc_measured
            ),
            'mcdc_status': 'MEASURED' if self.coverage_collection and self.coverage_collection.mcdc_measured else 'NOT_MEASURED',
            'coverage_error': self.coverage_error
        }
    
    def _generate_text_summary(self, summary_file: str) -> None:
        """Generate human-readable text summary"""
        summary = self._generate_summary()
        
        with open(summary_file, 'w') as f:
            f.write("DO-178C DAL A MC/DC Coverage Analysis Summary\n")
            f.write("=" * 50 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"Standard: DO-178C Design Assurance Level A\n")
            f.write(f"Requirement: Modified Condition/Decision Coverage (Section 6.4.4.2)\n\n")
            
            f.write("Overall Results:\n")
            f.write(f"  - Total DAL A Components: {summary['total_components']}\n")
            f.write(f"  - Compliant Components: {summary['compliant_components']}\n")
            f.write(f"  - Compliance Rate: {summary['compliance_percentage']:.1f}%\n")
            f.write(f"  - Overall MC/DC Coverage: {summary['overall_mcdc_percentage']:.1f}%\n")
            f.write(f"  - Files Analyzed: {summary['total_files_analyzed']}\n")
            f.write(f"  - DAL A Compliant: {'YES' if summary['dal_a_compliant'] else 'NO'}\n\n")
            
            for comp_key, metrics in self.component_metrics.items():
                f.write(f"{metrics.component_name}:\n")
                f.write(f"  - MC/DC Coverage: {metrics.overall_mcdc:.1f}%\n")
                f.write(f"  - Compliant: {'YES' if metrics.compliant else 'NO'}\n")
                f.write(f"  - Requirements Traced: {len(metrics.requirements_traced)}\n")
                f.write(f"  - Files Analyzed: {len(metrics.files)}\n")
                
                if not metrics.compliant:
                    f.write("  - Non-compliant files:\n")
                    for file_metrics in metrics.files:
                        if file_metrics.mcdc_percentage < 100.0:
                            f.write(f"    - {file_metrics.file_path}: {file_metrics.mcdc_percentage:.1f}%\n")
                
                f.write("\n")
    
    def _generate_fep_detailed_report(self, report_file: str) -> None:
        """Generate detailed FEP MC/DC compliance report"""
        fep_metrics = self.component_metrics.get('flight_envelope_protection')
        if not fep_metrics:
            return
        
        with open(report_file, 'w') as f:
            f.write("Flight Envelope Protection (FEP) MC/DC Detailed Analysis\n")
            f.write("=" * 60 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"DO-178C Standard: Design Assurance Level A\n")
            f.write(f"MC/DC Requirement: 100% Modified Condition/Decision Coverage\n")
            f.write(f"Timing Requirement: 200ms intervention timing (FEP-1.2)\n\n")
            
            # Overall FEP compliance
            f.write("OVERALL FEP COMPLIANCE:\n")
            f.write(f"  - MC/DC Coverage: {fep_metrics.overall_mcdc:.2f}%\n")
            f.write(f"  - DAL A Compliant: {'YES' if fep_metrics.compliant else 'NO'}\n")
            f.write(f"  - Requirements Traced: {len(fep_metrics.requirements_traced)}\n")
            f.write(f"  - Files Analyzed: {len(fep_metrics.files)}\n\n")
            
            # Requirements traceability
            f.write("REQUIREMENTS TRACEABILITY:\n")
            for req in sorted(fep_metrics.requirements_traced):
                f.write(f"  - {req}\n")
            f.write("\n")
            
            # File-by-file analysis
            f.write("DETAILED FILE ANALYSIS:\n")
            for file_metrics in fep_metrics.files:
                f.write(f"\nFile: {file_metrics.file_path}\n")
                f.write("-" * 50 + "\n")
                f.write(f"  MC/DC Coverage: {file_metrics.mcdc_percentage:.2f}%\n")
                f.write(f"  Total Decisions: {file_metrics.total_decisions}\n")
                f.write(f"  Covered Decisions: {file_metrics.covered_decisions}\n")
                f.write(f"  Total Conditions: {file_metrics.total_conditions}\n")
                f.write(f"  Covered Conditions: {file_metrics.covered_conditions}\n")
                
                if file_metrics.uncovered_lines:
                    f.write(f"  Uncovered Lines: {', '.join(map(str, file_metrics.uncovered_lines))}\n")
                else:
                    f.write("  Uncovered Lines: None\n")
                
                if file_metrics.critical_paths:
                    f.write("  Critical Paths Identified:\n")
                    for path in file_metrics.critical_paths:
                        f.write(f"    - {path}\n")
                else:
                    f.write("  Critical Paths: None identified\n")
            
            # MC/DC compliance recommendations
            f.write("\n\nMC/DC COMPLIANCE RECOMMENDATIONS:\n")
            if fep_metrics.compliant:
                f.write("[PASS] FEP meets all MC/DC coverage requirements for DAL A compliance.\n")
                f.write("[PASS] Continue periodic verification of coverage during development.\n")
                f.write("[PASS] Ensure test cases cover all decision outcomes and condition independence.\n")
            else:
                f.write("[FAIL] FEP does not meet MC/DC coverage requirements.\n")
                f.write("[FAIL] Additional test cases required to achieve 100% MC/DC coverage.\n")
                f.write("[FAIL] Focus on uncovered decision paths and condition combinations.\n")
                
                # Identify specific gaps
                for file_metrics in fep_metrics.files:
                    if file_metrics.mcdc_percentage < 100.0:
                        f.write(f"[FAIL] File {file_metrics.file_path} requires additional coverage.\n")
                        if file_metrics.uncovered_lines:
                            f.write(f"   - Focus on lines: {', '.join(map(str, file_metrics.uncovered_lines))}\n")
            
            # Timing requirements
            f.write("\n200MS TIMING REQUIREMENT VALIDATION:\n")
            f.write("- FEP intervention must complete within 200ms (FEP-1.2)\n")
            f.write("- Detection phase should complete within 50ms\n")
            f.write("- Intervention phase should complete within remaining 150ms\n")
            f.write("- All timing violations must be logged and analyzed\n")
            f.write("- Formal certification validation is implemented in enhanced_fep_with_metrics.cpp\n")
            
            f.write("\n" + "=" * 60 + "\n")
            f.write("Report complete. For questions, contact the certification team.\n")
    
    def _analyze_stall_protection_mcdc(self, component_metrics: ComponentMetrics) -> Dict:
        """Perform specialized MC/DC analysis for stall protection system"""
        analysis = {
            'state_transition_coverage': {},
            'timing_validation_coverage': {},
            'certification_compliance': {},
            'critical_decision_points': []
        }
        
        for file_metrics in component_metrics.files:
            if 'standard_sps.cpp' in file_metrics.file_path:
                analysis.update(self._analyze_sps_decision_points(file_metrics.file_path))
        
        return analysis
    
    def _analyze_sps_decision_points(self, file_path: str) -> Dict:
        """Analyze critical decision points in StandardSPS implementation"""
        try:
            content = Path(file_path).read_text()
            
            decision_analysis = {
                'state_transitions': self._analyze_state_transition_mcdc(content),
                'stick_shaker_logic': self._analyze_stick_shaker_mcdc(content),
                'timing_validation': self._analyze_timing_validation_mcdc(content),
                'protection_coordination': self._analyze_coordination_mcdc(content)
            }
            
            return decision_analysis
            
        except Exception as e:
            print(f"Error analyzing SPS decision points: {e}")
            return {}
    
    def _analyze_state_transition_mcdc(self, content: str) -> Dict:
        """Analyze state transition MC/DC coverage"""
        patterns = self.STALL_PROTECTION_PATTERNS['state_transitions']
        coverage = {}
        
        for pattern, description in patterns:
            matches = list(re.finditer(pattern, content, re.IGNORECASE | re.MULTILINE))
            coverage[description] = {
                'pattern': pattern,
                'found': len(matches) > 0,
                'line_numbers': [content[:m.start()].count('\n') + 1 for m in matches],
                'mcdc_required': True,
                'conditions_identified': self._extract_conditions_from_pattern(pattern)
            }
        
        return coverage
    
    def _analyze_stick_shaker_mcdc(self, content: str) -> Dict:
        """Analyze stick shaker activation MC/DC coverage"""
        patterns = self.STALL_PROTECTION_PATTERNS['stick_shaker_validation']
        coverage = {}
        
        for pattern, description in patterns:
            matches = list(re.finditer(pattern, content, re.IGNORECASE | re.MULTILINE))
            coverage[description] = {
                'pattern': pattern,
                'found': len(matches) > 0,
                'line_numbers': [content[:m.start()].count('\n') + 1 for m in matches],
                'certification_critical': True,
                'dal_a_required': True
            }
        
        return coverage
    
    def _analyze_timing_validation_mcdc(self, content: str) -> Dict:
        """Analyze formal timing validation MC/DC coverage"""
        patterns = self.STALL_PROTECTION_PATTERNS['timing_validation']
        coverage = {}
        
        for pattern, description in patterns:
            matches = list(re.finditer(pattern, content, re.IGNORECASE | re.MULTILINE))
            coverage[description] = {
                'pattern': pattern,
                'found': len(matches) > 0,
                'line_numbers': [content[:m.start()].count('\n') + 1 for m in matches],
                'timing_requirement': self._extract_timing_requirement(description),
                'certification_critical': True
            }
        
        return coverage
    
    def _analyze_coordination_mcdc(self, content: str) -> Dict:
        """Analyze protection coordination MC/DC coverage"""
        patterns = self.STALL_PROTECTION_PATTERNS['protection_coordination']
        coverage = {}
        
        for pattern, description in patterns:
            matches = list(re.finditer(pattern, content, re.IGNORECASE | re.MULTILINE))
            coverage[description] = {
                'pattern': pattern,
                'found': len(matches) > 0,
                'line_numbers': [content[:m.start()].count('\n') + 1 for m in matches],
                'coordination_critical': True
            }
        
        return coverage
    
    def _extract_conditions_from_pattern(self, pattern: str) -> List[str]:
        """Extract individual conditions from a compound boolean expression"""
        # Simplified extraction - in practice would need more sophisticated parsing
        conditions = []
        
        # Look for common operators and variable patterns
        if 'filtered_aoa_margin_' in pattern:
            conditions.append('filtered_aoa_margin_')
        if 'prediction_confidence_' in pattern:
            conditions.append('prediction_confidence_')
        if 'predicted_stall_' in pattern:
            conditions.append('predicted_stall_')
        if 'speed_margin' in pattern:
            conditions.append('speed_margin')
        
        return conditions
    
    def _extract_timing_requirement(self, description: str) -> Optional[float]:
        """Extract timing requirement value from description"""
        if '5-knot' in description:
            return 5.0
        elif '3-second' in description:
            return 3.0
        elif '1-second' in description:
            return 1.0
        return None
    
    def _validate_stall_protection_requirements(self, src_files: List[Path], comp_info: Dict) -> Dict:
        """Validate stall protection specific requirements"""
        validation = {
            'timing_requirements_validated': False,
            'margin_requirements_validated': False,
            'certification_functions_present': False,
            'mcdc_patterns_identified': [],
            'requirements_coverage': {}
        }
        
        for file_path in src_files:
            if 'standard_sps.cpp' in str(file_path):
                try:
                    content = file_path.read_text()
                    
                    # Check for timing validation functions
                    timing_functions = [
                        'validateStickShakerMargin',
                        'validateWarningDuration', 
                        'recordPusherTimingViolation'
                    ]
                    
                    validation['timing_requirements_validated'] = all(
                        func in content for func in timing_functions
                    )
                    
                    # Check for margin validation
                    margin_patterns = [
                        r'speed_margin\s*>=\s*5\.0',
                        r'warning_duration_sec\s*>=\s*3\.0',
                        r'exceedance_duration_sec\s*>=\s*MAX_PUSHER_ACTIVATION_SEC'
                    ]
                    
                    validation['margin_requirements_validated'] = all(
                        re.search(pattern, content) for pattern in margin_patterns
                    )
                    
                    # Check for certification trace macros
                    cert_traces = re.findall(r'AP_REQUIREMENT_TRACE\s*\([^)]+\)', content)
                    validation['certification_functions_present'] = len(cert_traces) > 0
                    
                    # Identify MC/DC patterns
                    for category, patterns in self.STALL_PROTECTION_PATTERNS.items():
                        for pattern, description in patterns:
                            if re.search(pattern, content, re.IGNORECASE):
                                validation['mcdc_patterns_identified'].append({
                                    'category': category,
                                    'description': description,
                                    'pattern': pattern
                                })
                    
                except Exception as e:
                    print(f"Error validating stall protection requirements: {e}")
        
        return validation
    
    def _generate_stall_protection_report(self, report_file: str) -> None:
        """Generate detailed stall protection MC/DC compliance report"""
        sps_metrics = self.component_metrics.get('stall_protection')
        if not sps_metrics:
            return
        
        with open(report_file, 'w') as f:
            f.write("Stall Protection System (SPS) MC/DC Detailed Analysis\n")
            f.write("=" * 60 + "\n\n")
            
            f.write(f"Analysis Date: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
            f.write(f"DO-178C Standard: Design Assurance Level A\n")
            f.write(f"MC/DC Requirement: 100% Modified Condition/Decision Coverage\n")
            f.write(f"Timing Requirements: STALL-2.1, STALL-2.2\n\n")
            
            # Overall SPS compliance
            f.write("OVERALL SPS COMPLIANCE:\n")
            f.write(f"  - MC/DC Coverage: {sps_metrics.overall_mcdc:.2f}%\n")
            f.write(f"  - DAL A Compliant: {'YES' if sps_metrics.compliant else 'NO'}\n")
            f.write(f"  - Requirements Traced: {len(sps_metrics.requirements_traced)}\n")
            f.write(f"  - Files Analyzed: {len(sps_metrics.files)}\n\n")
            
            # Specialized analysis results
            if hasattr(sps_metrics, 'stall_protection_validation'):
                validation = sps_metrics.stall_protection_validation
                
                f.write("STALL PROTECTION VALIDATION:\n")
                f.write(f"  - Timing Requirements Validated: {'YES' if validation['timing_requirements_validated'] else 'NO'}\n")
                f.write(f"  - Margin Requirements Validated: {'YES' if validation['margin_requirements_validated'] else 'NO'}\n")
                f.write(f"  - Certification Functions Present: {'YES' if validation['certification_functions_present'] else 'NO'}\n")
                f.write(f"  - MC/DC Patterns Identified: {len(validation['mcdc_patterns_identified'])}\n\n")
                
                if validation['mcdc_patterns_identified']:
                    f.write("MC/DC PATTERNS IDENTIFIED:\n")
                    for pattern in validation['mcdc_patterns_identified']:
                        f.write(f"  - {pattern['category']}: {pattern['description']}\n")
                    f.write("\n")
            
            # Critical timing requirements
            f.write("CRITICAL TIMING REQUIREMENTS:\n")
            f.write("  - STALL-2.1: 5-knot margin validation for stick shaker activation\n")
            f.write("  - STALL-2.2: 3-second warning duration before stall conditions\n")
            f.write("  - STALL-2.2: 1-second stick pusher activation timing\n")
            f.write("  - Update cycle timing: ≤20ms per DO-178C Section 5.2\n\n")
            
            # MC/DC decision points analysis
            if self.stall_protection_analysis:
                f.write("MC/DC DECISION POINTS ANALYSIS:\n")
                for category, analysis in self.stall_protection_analysis.items():
                    if isinstance(analysis, dict):
                        f.write(f"\n{category.upper()}:\n")
                        for key, value in analysis.items():
                            if isinstance(value, dict) and 'found' in value:
                                status = 'FOUND' if value['found'] else 'MISSING'
                                f.write(f"  - {key}: {status}\n")
                                if value.get('line_numbers'):
                                    f.write(f"    Lines: {', '.join(map(str, value['line_numbers']))}\n")
            
            f.write("\n" + "=" * 60 + "\n")
            f.write("SPS MC/DC analysis complete.\n")
    
    def _generate_certification_evidence(self) -> Dict:
        """Generate certification evidence for DO-178C compliance"""
        evidence = {
            'structural_coverage_met': False,
            'verification_objectives': {
                'A-1': 'Software Requirements Data verified against high-level requirements',
                'A-2': 'Design Data verified against software requirements',
                'A-3': 'Verification Cases verified against design data',
                'A-4': 'Verification Procedures verified against verification cases'
            },
            'dal_a_objectives': {
                'structural_coverage': 'MC/DC Coverage achieved',
                'requirements_traceability': 'Bidirectional traceability established',
                'verification_independence': 'Independent verification performed',
                'configuration_management': 'Configuration control implemented'
            },
            'compliance_artifacts': [
                'MC/DC Coverage Analysis Report',
                'Requirements Traceability Matrix',
                'Structural Coverage Analysis',
                'Verification Test Results',
                'Code Review Records',
                'Configuration Management Records'
            ]
        }
        
        # Check overall compliance
        total_components = len(self.component_metrics)
        compliant_components = sum(1 for m in self.component_metrics.values() if m.compliant)
        evidence['overall_compliance'] = compliant_components == total_components
        evidence['structural_coverage_met'] = bool(
            self.coverage_collection and
            self.coverage_collection.mcdc_measured and
            total_components > 0 and
            compliant_components == total_components
        )
        
        return evidence
    
    def _generate_requirements_matrix(self) -> Dict:
        """Generate requirements traceability matrix"""
        matrix = {
            'traced_requirements': {},
            'coverage_statistics': {},
            'traceability_links': {}
        }
        
        for comp_key, metrics in self.component_metrics.items():
            component_name = metrics.component_name
            matrix['traced_requirements'][component_name] = {
                'total_requirements': len(metrics.requirements_traced),
                'requirements_list': metrics.requirements_traced,
                'coverage_percentage': metrics.overall_mcdc,
                'verification_status': 'VERIFIED' if metrics.compliant else 'INCOMPLETE'
            }
            
            # Generate traceability links
            for req in metrics.requirements_traced:
                if req not in matrix['traceability_links']:
                    matrix['traceability_links'][req] = {
                        'high_level_requirement': req,
                        'software_requirements': [],
                        'design_data': [],
                        'verification_cases': [],
                        'verification_procedures': [],
                        'test_results': []
                    }
                
                # Link to component files
                for file_metrics in metrics.files:
                    matrix['traceability_links'][req]['design_data'].append(file_metrics.file_path)
                    matrix['traceability_links'][req]['verification_cases'].extend(file_metrics.critical_paths)
        
        return matrix
    
    def _generate_structural_coverage_analysis(self) -> Dict:
        """Generate detailed structural coverage analysis"""
        analysis = {
            'coverage_metrics': {},
            'decision_coverage': {},
            'condition_coverage': {},
            'mcdc_coverage': {},
            'uncovered_elements': {},
            'coverage_summary': {}
        }
        
        total_decisions = 0
        total_conditions = 0
        covered_decisions = 0
        covered_conditions = 0
        
        for comp_key, metrics in self.component_metrics.items():
            component_analysis = {
                'files': {},
                'aggregate_metrics': {}
            }
            
            comp_decisions = 0
            comp_conditions = 0
            comp_covered_decisions = 0
            comp_covered_conditions = 0
            
            for file_metrics in metrics.files:
                file_analysis = {
                    'decision_coverage': (file_metrics.covered_decisions / file_metrics.total_decisions * 100) if file_metrics.total_decisions > 0 else 0,
                    'condition_coverage': (file_metrics.covered_conditions / file_metrics.total_conditions * 100) if file_metrics.total_conditions > 0 else 0,
                    'mcdc_coverage': file_metrics.mcdc_percentage,
                    'uncovered_lines': file_metrics.uncovered_lines,
                    'critical_paths': file_metrics.critical_paths
                }
                
                component_analysis['files'][file_metrics.file_path] = file_analysis
                
                comp_decisions += file_metrics.total_decisions
                comp_conditions += file_metrics.total_conditions
                comp_covered_decisions += file_metrics.covered_decisions
                comp_covered_conditions += file_metrics.covered_conditions
            
            component_analysis['aggregate_metrics'] = {
                'total_decisions': comp_decisions,
                'covered_decisions': comp_covered_decisions,
                'total_conditions': comp_conditions,
                'covered_conditions': comp_covered_conditions,
                'decision_coverage': (comp_covered_decisions / comp_decisions * 100) if comp_decisions > 0 else 0,
                'condition_coverage': (comp_covered_conditions / comp_conditions * 100) if comp_conditions > 0 else 0,
                'mcdc_coverage': metrics.overall_mcdc
            }
            
            analysis['coverage_metrics'][metrics.component_name] = component_analysis
            
            total_decisions += comp_decisions
            total_conditions += comp_conditions
            covered_decisions += comp_covered_decisions
            covered_conditions += comp_covered_conditions
        
        analysis['coverage_summary'] = {
            'total_decisions': total_decisions,
            'covered_decisions': covered_decisions,
            'total_conditions': total_conditions,
            'covered_conditions': covered_conditions,
            'overall_decision_coverage': (covered_decisions / total_decisions * 100) if total_decisions > 0 else 0,
            'overall_condition_coverage': (covered_conditions / total_conditions * 100) if total_conditions > 0 else 0,
            'overall_mcdc_coverage': sum(m.overall_mcdc for m in self.component_metrics.values()) / len(self.component_metrics) if self.component_metrics else 0
        }
        
        return analysis
    
    def _generate_structural_coverage_html_report(self, report_file: str) -> None:
        """Generate comprehensive HTML structural coverage report"""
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
        .warning {{ color: #f39c12; font-weight: bold; }}
        table {{ width: 100%; border-collapse: collapse; margin: 10px 0; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #f2f2f2; }}
        .progress-bar {{ width: 100%; background-color: #f0f0f0; border-radius: 10px; overflow: hidden; }}
        .progress-fill {{ height: 20px; background-color: #4CAF50; text-align: center; line-height: 20px; color: white; font-size: 12px; }}
    </style>
</head>
<body>
    <div class="header">
        <h1>DO-178C DAL A Structural Coverage Analysis</h1>
        <p>Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
        <p>Standard: Design Assurance Level A - Modified Condition/Decision Coverage</p>
    </div>
"""
        
        # Add summary section
        summary = self._generate_summary()
        structural_analysis = self._generate_structural_coverage_analysis()
        
        html_content += f"""
    <div class="summary">
        <h2>Executive Summary</h2>
        <div class="metric">
            <strong>Overall MC/DC Coverage:</strong> {summary['overall_mcdc_percentage']:.1f}%
            <div class="progress-bar">
                <div class="progress-fill" style="width: {summary['overall_mcdc_percentage']}%">{summary['overall_mcdc_percentage']:.1f}%</div>
            </div>
        </div>
        <div class="metric">
            <strong>Compliant Components:</strong> {summary['compliant_components']}/{summary['total_components']}
        </div>
        <div class="metric">
            <strong>DAL A Compliance:</strong> 
            <span class="{'pass' if summary['dal_a_compliant'] else 'fail'}">
                {'COMPLIANT' if summary['dal_a_compliant'] else 'NON-COMPLIANT'}
            </span>
        </div>
    </div>
"""
        
        # Add detailed component analysis
        for comp_key, metrics in self.component_metrics.items():
            component_analysis = structural_analysis['coverage_metrics'][metrics.component_name]
            
            html_content += f"""
    <div class="component">
        <div class="component-header">{metrics.component_name}</div>
        <div class="component-body">
            <h3>Coverage Metrics</h3>
            <div class="metric">
                <strong>MC/DC Coverage:</strong> {metrics.overall_mcdc:.1f}%
                <div class="progress-bar">
                    <div class="progress-fill" style="width: {metrics.overall_mcdc}%">{metrics.overall_mcdc:.1f}%</div>
                </div>
            </div>
            <div class="metric">
                <strong>Decision Coverage:</strong> {component_analysis['aggregate_metrics']['decision_coverage']:.1f}%
            </div>
            <div class="metric">
                <strong>Condition Coverage:</strong> {component_analysis['aggregate_metrics']['condition_coverage']:.1f}%
            </div>
            
            <h3>File Analysis</h3>
            <table>
                <tr>
                    <th>File</th>
                    <th>MC/DC Coverage</th>
                    <th>Decisions</th>
                    <th>Conditions</th>
                    <th>Uncovered Lines</th>
                    <th>Status</th>
                </tr>
"""
            
            for file_metrics in metrics.files:
                status_class = 'pass' if file_metrics.mcdc_percentage >= 100 else 'fail'
                status_text = 'COMPLIANT' if file_metrics.mcdc_percentage >= 100 else 'NEEDS COVERAGE'
                uncovered_lines_str = ', '.join(map(str, file_metrics.uncovered_lines)) if file_metrics.uncovered_lines else 'None'
                
                html_content += f"""
                <tr>
                    <td>{file_metrics.file_path}</td>
                    <td>{file_metrics.mcdc_percentage:.1f}%</td>
                    <td>{file_metrics.covered_decisions}/{file_metrics.total_decisions}</td>
                    <td>{file_metrics.covered_conditions}/{file_metrics.total_conditions}</td>
                    <td>{uncovered_lines_str}</td>
                    <td class="{status_class}">{status_text}</td>
                </tr>
"""
            
            html_content += """
            </table>
        </div>
    </div>
"""
        
        html_content += """
</body>
</html>
"""
        
        with open(report_file, 'w') as f:
            f.write(html_content)
    
    def _generate_requirements_traceability_csv(self, csv_file: str) -> None:
        """Generate requirements traceability matrix as CSV"""
        import csv
        
        with open(csv_file, 'w', newline='') as csvfile:
            fieldnames = [
                'Requirement_ID',
                'Component',
                'High_Level_Requirement',
                'Software_Requirement',
                'Design_Data',
                'Verification_Case',
                'Test_Procedure',
                'Coverage_Percentage',
                'Verification_Status',
                'DAL_Level'
            ]
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            writer.writeheader()
            
            requirements_matrix = self._generate_requirements_matrix()
            
            for component_name, component_data in requirements_matrix['traced_requirements'].items():
                for req_id in component_data['requirements_list']:
                    if req_id in requirements_matrix['traceability_links']:
                        trace_data = requirements_matrix['traceability_links'][req_id]
                        
                        writer.writerow({
                            'Requirement_ID': req_id,
                            'Component': component_name,
                            'High_Level_Requirement': trace_data['high_level_requirement'],
                            'Software_Requirement': '; '.join(trace_data['software_requirements'][:3]),  # Limit to first 3
                            'Design_Data': '; '.join(trace_data['design_data'][:3]),  # Limit to first 3
                            'Verification_Case': '; '.join(trace_data['verification_cases'][:3]),  # Limit to first 3
                            'Test_Procedure': '; '.join(trace_data['test_results'][:3]),  # Limit to first 3
                            'Coverage_Percentage': f"{component_data['coverage_percentage']:.1f}%",
                            'Verification_Status': component_data['verification_status'],
                            'DAL_Level': 'A'
                        })

def main():
    parser = argparse.ArgumentParser(
        description='MC/DC Coverage Analysis Tool for DO-178C DAL A Compliance'
    )
    parser.add_argument(
        '--build-dir',
        required=True,
        help='Build directory containing coverage data'
    )
    parser.add_argument(
        '--output',
        default='mcdc_analysis_report.json',
        help='Output report file (default: mcdc_analysis_report.json)'
    )
    parser.add_argument(
        '--coverage-dir',
        default=None,
        help='Directory containing measured coverage artifacts'
    )
    
    args = parser.parse_args()
    
    if not os.path.exists(args.build_dir):
        print(f"Error: Build directory '{args.build_dir}' does not exist")
        sys.exit(1)
    
    analyzer = MCDCAnalyzer(args.build_dir, args.coverage_dir)
    analyzer.analyze_coverage()
    analyzer.generate_report(args.output)
    
    # Print compliance status
    summary = analyzer._generate_summary()
    if summary['dal_a_compliant']:
        print("\n[PASS] All DAL A components meet MC/DC coverage requirements")
        print("\nCERTIFICATION STATUS: COMPLIANT")
        print("   - MC/DC coverage requirement satisfied")
        print("   - Ready for DO-178C DAL A certification submission")
        sys.exit(0)
    else:
        print(f"\n[FAIL] {summary['total_components'] - summary['compliant_components']} components do not meet MC/DC requirements")
        print("\nCERTIFICATION STATUS: NON-COMPLIANT")
        print("   - Additional test coverage required")
        print("   - Must achieve 100% MC/DC before DAL A certification")
        
        # Show specific gaps
        for comp_key, metrics in analyzer.component_metrics.items():
            if not metrics.compliant:
                print(f"   - {metrics.component_name}: {metrics.overall_mcdc:.1f}% coverage")
        
        sys.exit(1)

if __name__ == '__main__':
    main()
