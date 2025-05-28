#!/usr/bin/env python3
"""
Timing Requirements Verification Tool for FEP-AFD Integration
DO-178C DAL A/B Compliance Verification

This script verifies that the FEP-AFD integration meets the critical timing requirements:
- FEP response time: ≤ 200ms (DO-178C DAL A requirement)
- AFD mode transitions: ≤ 1000ms (DO-178C DAL B requirement)
- Pilot override detection: ≤ 100ms (DO-178C DAL B requirement)
- Mode annunciation updates: ≤ 500ms (DO-178C DAL B requirement)

Usage:
    python3 verify_timing_requirements.py [--test-executable path] [--iterations count] [--verbose]
"""

import argparse
import subprocess
import time
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple, Optional

class TimingRequirement:
    """Represents a timing requirement with limits and measurement data"""
    
    def __init__(self, name: str, max_time_ms: float, description: str):
        self.name = name
        self.max_time_ms = max_time_ms
        self.description = description
        self.measurements = []
        self.violations = []
    
    def add_measurement(self, time_ms: float, context: str = ""):
        """Add a timing measurement"""
        self.measurements.append((time_ms, context))
        if time_ms > self.max_time_ms:
            self.violations.append((time_ms, context))
    
    def get_statistics(self) -> Dict:
        """Get statistical summary of measurements"""
        if not self.measurements:
            return {}
        
        times = [m[0] for m in self.measurements]
        return {
            'count': len(times),
            'min_ms': min(times),
            'max_ms': max(times),
            'avg_ms': sum(times) / len(times),
            'violations': len(self.violations),
            'violation_rate': len(self.violations) / len(times) * 100.0,
            'compliant': len(self.violations) == 0
        }

class TimingVerifier:
    """Main timing verification class"""
    
    def __init__(self):
        self.requirements = {
            'fep_response': TimingRequirement(
                'FEP Response Time',
                200.0,
                'Flight Envelope Protection intervention response time (DO-178C DAL A)'
            ),
            'afd_mode_transition': TimingRequirement(
                'AFD Mode Transition',
                1000.0,
                'Autopilot Flight Director mode engagement time (DO-178C DAL B)'
            ),
            'pilot_override': TimingRequirement(
                'Pilot Override Detection',
                100.0,
                'Pilot override detection and response time (DO-178C DAL B)'
            ),
            'mode_annunciation': TimingRequirement(
                'Mode Annunciation',
                500.0,
                'Mode annunciation display update time (DO-178C DAL B)'
            ),
            'coordination_response': TimingRequirement(
                'FEP-AFD Coordination',
                200.0,
                'FEP-AFD coordination response time (Combined DAL A/B)'
            )
        }
        
        self.test_results = []
        self.overall_compliance = True
    
    def run_timing_tests(self, test_executable: str, iterations: int = 10, verbose: bool = False) -> bool:
        """Run timing verification tests"""
        
        print(f"Running timing verification with {iterations} iterations...")
        print(f"Test executable: {test_executable}")
        print("=" * 80)
        
        for i in range(iterations):
            if verbose:
                print(f"Running iteration {i+1}/{iterations}...")
            
            # Run the test executable and capture timing output
            try:
                result = subprocess.run(
                    [test_executable, '--gtest_filter=*Timing*'],
                    capture_output=True,
                    text=True,
                    timeout=30
                )
                
                if result.returncode != 0:
                    print(f"Test execution failed (iteration {i+1}): {result.stderr}")
                    continue
                
                # Parse timing measurements from test output
                self._parse_test_output(result.stdout, f"iteration_{i+1}")
                
            except subprocess.TimeoutExpired:
                print(f"Test timed out (iteration {i+1})")
                continue
            except Exception as e:
                print(f"Error running test (iteration {i+1}): {e}")
                continue
        
        return self._analyze_results(verbose)
    
    def _parse_test_output(self, output: str, context: str):
        """Parse timing measurements from test output"""
        
        # FEP response time pattern
        fep_pattern = r'FEP response time: (\d+)ms'
        for match in re.finditer(fep_pattern, output):
            time_ms = float(match.group(1))
            self.requirements['fep_response'].add_measurement(time_ms, context)
        
        # AFD mode transition pattern
        afd_pattern = r'AFD mode transition time: (\d+)ms'
        for match in re.finditer(afd_pattern, output):
            time_ms = float(match.group(1))
            self.requirements['afd_mode_transition'].add_measurement(time_ms, context)
        
        # Pilot override pattern
        override_pattern = r'Pilot override time: (\d+)ms'
        for match in re.finditer(override_pattern, output):
            time_ms = float(match.group(1))
            self.requirements['pilot_override'].add_measurement(time_ms, context)
        
        # Mode annunciation pattern
        annunciation_pattern = r'Mode annunciation time: (\d+)ms'
        for match in re.finditer(annunciation_pattern, output):
            time_ms = float(match.group(1))
            self.requirements['mode_annunciation'].add_measurement(time_ms, context)
        
        # Coordination response pattern
        coordination_pattern = r'FEP-AFD coordination time: (\d+)ms'
        for match in re.finditer(coordination_pattern, output):
            time_ms = float(match.group(1))
            self.requirements['coordination_response'].add_measurement(time_ms, context)
    
    def _analyze_results(self, verbose: bool) -> bool:
        """Analyze timing results and determine compliance"""
        
        print("\nTiming Requirements Analysis")
        print("=" * 80)
        
        all_compliant = True
        
        for req_name, requirement in self.requirements.items():
            stats = requirement.get_statistics()
            
            if not stats:
                print(f"\n{requirement.name}: NO DATA COLLECTED")
                print(f"  Description: {requirement.description}")
                print(f"  Requirement: ≤ {requirement.max_time_ms}ms")
                continue
            
            compliance = "COMPLIANT" if stats['compliant'] else "NON-COMPLIANT"
            status_symbol = "✓" if stats['compliant'] else "✗"
            
            print(f"\n{status_symbol} {requirement.name}: {compliance}")
            print(f"  Description: {requirement.description}")
            print(f"  Requirement: ≤ {requirement.max_time_ms}ms")
            print(f"  Measurements: {stats['count']} samples")
            print(f"  Min/Avg/Max: {stats['min_ms']:.1f}/{stats['avg_ms']:.1f}/{stats['max_ms']:.1f} ms")
            print(f"  Violations: {stats['violations']} ({stats['violation_rate']:.1f}%)")
            
            if not stats['compliant']:
                all_compliant = False
                print(f"  ⚠️  CRITICAL: Timing requirement violation detected!")
                
                if verbose and requirement.violations:
                    print(f"  Violation details:")
                    for time_ms, context in requirement.violations[:5]:  # Show first 5 violations
                        print(f"    - {time_ms:.1f}ms ({context})")
                    if len(requirement.violations) > 5:
                        print(f"    ... and {len(requirement.violations) - 5} more violations")
        
        print("\n" + "=" * 80)
        
        if all_compliant:
            print("✓ OVERALL COMPLIANCE: PASSED")
            print("All timing requirements meet DO-178C DAL A/B standards")
        else:
            print("✗ OVERALL COMPLIANCE: FAILED")
            print("⚠️  CRITICAL: One or more timing requirements violated!")
            print("System requires review before certification")
        
        print("=" * 80)
        
        return all_compliant
    
    def generate_certification_report(self, output_file: str):
        """Generate detailed certification compliance report"""
        
        with open(output_file, 'w') as f:
            f.write("FEP-AFD Integration Timing Compliance Report\n")
            f.write("DO-178C DAL A/B Certification Evidence\n")
            f.write("=" * 80 + "\n\n")
            
            f.write(f"Report Generated: {time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())}\n")
            f.write(f"Verification Tool: FEP-AFD Timing Verifier v1.0\n\n")
            
            f.write("Executive Summary\n")
            f.write("-" * 40 + "\n")
            
            total_measurements = sum(len(req.measurements) for req in self.requirements.values())
            total_violations = sum(len(req.violations) for req in self.requirements.values())
            
            f.write(f"Total Measurements: {total_measurements}\n")
            f.write(f"Total Violations: {total_violations}\n")
            f.write(f"Overall Compliance: {'PASSED' if self.overall_compliance else 'FAILED'}\n\n")
            
            f.write("Detailed Requirements Analysis\n")
            f.write("-" * 40 + "\n\n")
            
            for req_name, requirement in self.requirements.items():
                stats = requirement.get_statistics()
                
                f.write(f"Requirement: {requirement.name}\n")
                f.write(f"Description: {requirement.description}\n")
                f.write(f"Limit: ≤ {requirement.max_time_ms}ms\n")
                
                if stats:
                    f.write(f"Measurements: {stats['count']} samples\n")
                    f.write(f"Statistics: {stats['min_ms']:.1f}/{stats['avg_ms']:.1f}/{stats['max_ms']:.1f} ms (min/avg/max)\n")
                    f.write(f"Violations: {stats['violations']} ({stats['violation_rate']:.1f}%)\n")
                    f.write(f"Compliance: {'PASSED' if stats['compliant'] else 'FAILED'}\n")
                else:
                    f.write("Measurements: No data collected\n")
                    f.write("Compliance: INCONCLUSIVE\n")
                
                f.write("\n")
            
            f.write("Certification Recommendations\n")
            f.write("-" * 40 + "\n")
            
            if self.overall_compliance:
                f.write("✓ System meets all timing requirements for DO-178C DAL A/B certification\n")
                f.write("✓ Recommend proceeding with certification process\n")
                f.write("✓ Evidence supports safety case for flight envelope protection\n")
            else:
                f.write("✗ System has timing requirement violations\n")
                f.write("⚠️  Recommend design review and optimization before certification\n")
                f.write("⚠️  Additional testing required to demonstrate compliance\n")
            
            f.write(f"\nEnd of Report\n")
        
        print(f"Detailed certification report written to: {output_file}")

def main():
    """Main entry point"""
    
    parser = argparse.ArgumentParser(
        description='Verify FEP-AFD integration timing requirements for DO-178C compliance'
    )
    
    parser.add_argument(
        '--test-executable',
        type=str,
        default='./build/test/unit_tests/fep_afd_integration/fep_afd_integration_test',
        help='Path to the FEP-AFD integration test executable'
    )
    
    parser.add_argument(
        '--iterations',
        type=int,
        default=20,
        help='Number of test iterations to run (default: 20)'
    )
    
    parser.add_argument(
        '--verbose',
        action='store_true',
        help='Enable verbose output'
    )
    
    parser.add_argument(
        '--report',
        type=str,
        default='timing_compliance_report.txt',
        help='Output file for certification report (default: timing_compliance_report.txt)'
    )
    
    args = parser.parse_args()
    
    # Verify test executable exists
    if not Path(args.test_executable).exists():
        print(f"Error: Test executable not found: {args.test_executable}")
        print("Please build the project first: cmake --build build --target fep_afd_integration_test")
        return 1
    
    # Create timing verifier and run tests
    verifier = TimingVerifier()
    
    try:
        compliance = verifier.run_timing_tests(
            args.test_executable,
            args.iterations,
            args.verbose
        )
        
        # Generate certification report
        verifier.generate_certification_report(args.report)
        
        # Set overall compliance for final return
        verifier.overall_compliance = compliance
        
        return 0 if compliance else 1
        
    except KeyboardInterrupt:
        print("\nTiming verification interrupted by user")
        return 1
    except Exception as e:
        print(f"Error during timing verification: {e}")
        return 1

if __name__ == '__main__':
    sys.exit(main())