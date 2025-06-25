#!/usr/bin/env python3
"""
Demo Issue/Anomaly Tracking System for DO-178C Compliance

This demonstration script shows the complete issue/anomaly tracking system
in action, including:
- Issue creation and lifecycle management
- Compliance validation
- Integration with certification framework
- Report generation
- Certification readiness assessment

Usage:
    python3 demo_issue_tracking_system.py --output-dir demo_reports
"""

import argparse
import json
import os
import sys
from pathlib import Path
from datetime import datetime, timedelta
from typing import Dict, List
import uuid
import random

# Import the certification issue reporter
sys.path.append(str(Path(__file__).parent))
from certification_issue_reporter import CertificationIssueReporter

def generate_demo_issues() -> List[Dict]:
    """Generate realistic demo issues for the autopilot system"""
    
    demo_issues = [
        {
            'issue_id': 'FCC-001',
            'title': 'FCC control cycle timing violation',
            'description': 'Flight Control Computer cycle time exceeded 20ms limit during high computational load scenario',
            'category': 'PERFORMANCE_ISSUE',
            'severity': 'MAJOR',
            'status': 'RESOLVED',
            'component': 'FCC',
            'requirement_id': 'FCC-1.2',
            'found_date': '2024-01-15T10:30:00Z',
            'resolution_date': '2024-01-20T14:45:00Z',
            'found_by': 'HIL_TESTING',
            'assigned_to': 'john.doe@company.com',
            'resolution_description': 'Optimized control algorithm to reduce computational complexity. Reduced cycle time to 18ms average.',
            'root_cause_analysis': 'Inefficient matrix operations in control law calculations. Replaced with optimized BLAS library calls.',
            'verification_evidence': 'HIL test results showing consistent 18ms cycle times under maximum load conditions',
            'dal_impact': 'A',
            'affects_certification_artifacts': True,
            'requires_regression_testing': True
        },
        {
            'issue_id': 'FEP-002',
            'title': 'Flight Envelope Protection intervention delay',
            'description': 'FEP intervention response time exceeded 200ms during stall approach scenario',
            'category': 'PERFORMANCE_ISSUE',
            'severity': 'HAZARDOUS',
            'status': 'CLOSED',
            'component': 'FEP',
            'requirement_id': 'FEP-4.2',
            'found_date': '2024-01-10T09:15:00Z',
            'resolution_date': '2024-01-25T16:20:00Z',
            'found_by': 'FLIGHT_TESTING',
            'assigned_to': 'jane.smith@company.com',
            'resolution_description': 'Redesigned FEP state machine to prioritize critical interventions. Reduced response time to 150ms.',
            'root_cause_analysis': 'State machine was processing non-critical tasks before handling stall detection. Restructured priority queue.',
            'verification_evidence': 'Flight test data showing 150ms response times across 100 test scenarios. MC/DC coverage analysis complete.',
            'dal_impact': 'A',
            'affects_certification_artifacts': True,
            'requires_regression_testing': True
        },
        {
            'issue_id': 'SENSOR-003',
            'title': 'Sensor data pipeline latency exceeds specification',
            'description': 'Sensor data processing pipeline occasionally exceeds 50ms latency requirement',
            'category': 'PERFORMANCE_ISSUE',
            'severity': 'MINOR',
            'status': 'VERIFIED',
            'component': 'SENSOR',
            'requirement_id': 'SENSOR-3.2',
            'found_date': '2024-02-01T11:20:00Z',
            'resolution_date': '2024-02-10T13:30:00Z',
            'found_by': 'UNIT_TESTING',
            'assigned_to': 'bob.johnson@company.com',
            'resolution_description': 'Implemented sensor data buffering and optimized filtering algorithms. Latency now consistently under 45ms.',
            'root_cause_analysis': 'Blocking I/O operations in sensor driver causing occasional delays. Replaced with asynchronous operations.',
            'verification_evidence': 'Unit test suite with 10,000 sensor processing cycles showing max latency of 44ms',
            'dal_impact': 'B',
            'affects_certification_artifacts': False,
            'requires_regression_testing': True
        },
        {
            'issue_id': 'STALL-004',
            'title': 'Stall protection pusher activation timing',
            'description': 'Stick pusher activation occasionally takes longer than 1 second specification',
            'category': 'SAFETY_CONCERN',
            'severity': 'MAJOR',
            'status': 'RESOLVED',
            'component': 'STALL_PROTECTION',
            'requirement_id': 'STALL-5.2',
            'found_date': '2024-01-28T14:00:00Z',
            'resolution_date': '2024-02-05T10:15:00Z',
            'found_by': 'INTEGRATION_TESTING',
            'assigned_to': 'alice.williams@company.com',
            'resolution_description': 'Refactored stall detection logic to reduce decision latency. Added hardware interrupt for critical cases.',
            'root_cause_analysis': 'Complex decision tree in stall detection algorithm causing variable execution times. Simplified logic path.',
            'verification_evidence': 'Integration test results showing pusher activation within 800ms for all test scenarios',
            'dal_impact': 'A',
            'affects_certification_artifacts': True,
            'requires_regression_testing': True
        },
        {
            'issue_id': 'REQ-005',
            'title': 'Ambiguous requirement specification for altitude hold accuracy',
            'description': 'Requirement FCC-2.1 does not specify altitude hold accuracy under turbulent conditions',
            'category': 'REQUIREMENT_DEFECT',
            'severity': 'MINOR',
            'status': 'CLOSED',
            'component': 'FCC',
            'requirement_id': 'FCC-2.1',
            'found_date': '2024-01-12T08:45:00Z',
            'resolution_date': '2024-01-18T12:00:00Z',
            'found_by': 'REQUIREMENTS_REVIEW',
            'assigned_to': 'charlie.brown@company.com',
            'resolution_description': 'Updated requirement to specify ±100ft accuracy in moderate turbulence, ±150ft in severe turbulence',
            'root_cause_analysis': 'Original requirement only specified nominal conditions. Added turbulence scenarios based on operational requirements.',
            'verification_evidence': 'Requirements review board approval and updated verification test procedures',
            'dal_impact': 'CLARIFICATION',
            'affects_certification_artifacts': True,
            'requires_regression_testing': False
        },
        {
            'issue_id': 'TEST-006',
            'title': 'Missing test coverage for dual-channel failure scenario',
            'description': 'Test suite does not cover simultaneous failure of both FCC channels',
            'category': 'TEST_DEFECT',
            'severity': 'MAJOR',
            'status': 'CLOSED',
            'component': 'FCC',
            'requirement_id': 'FCC-SAFETY-1',
            'found_date': '2024-01-20T13:30:00Z',
            'resolution_date': '2024-01-30T09:45:00Z',
            'found_by': 'COVERAGE_ANALYSIS',
            'assigned_to': 'david.wilson@company.com',
            'resolution_description': 'Added comprehensive test cases for dual-channel failure scenarios with fallback behavior verification',
            'root_cause_analysis': 'Test planning oversight - dual failure scenarios were identified in safety analysis but not implemented in test suite.',
            'verification_evidence': 'Test execution results showing proper fallback behavior and pilot alerting for dual-channel failures',
            'dal_impact': 'A',
            'affects_certification_artifacts': True,
            'requires_regression_testing': False
        },
        {
            'issue_id': 'DOC-007',
            'title': 'Incomplete API documentation for external interfaces',
            'description': 'API documentation missing for several FMS interface functions',
            'category': 'DOCUMENTATION_DEFECT',
            'severity': 'MINOR',
            'status': 'CLOSED',
            'component': 'FMS_INTERFACE',
            'requirement_id': 'DOC-3.1',
            'found_date': '2024-02-05T10:20:00Z',
            'resolution_date': '2024-02-08T15:30:00Z',
            'found_by': 'DOCUMENTATION_REVIEW',
            'assigned_to': 'eve.davis@company.com',
            'resolution_description': 'Completed API documentation for all FMS interface functions with examples and error handling',
            'root_cause_analysis': 'Documentation was not updated when new FMS interface functions were added during integration phase.',
            'verification_evidence': 'Documentation review and approval by integration team',
            'dal_impact': 'NONE',
            'affects_certification_artifacts': False,
            'requires_regression_testing': False
        },
        {
            'issue_id': 'PERF-008',
            'title': 'Memory usage exceeds allocation in stress test',
            'description': 'Memory usage exceeds 80% threshold during extended operation stress test',
            'category': 'PERFORMANCE_ISSUE',
            'severity': 'MINOR',
            'status': 'RESOLVED',
            'component': 'MEMORY_MANAGEMENT',
            'requirement_id': 'SYS-4.3',
            'found_date': '2024-02-12T16:45:00Z',
            'resolution_date': '2024-02-18T11:20:00Z',
            'found_by': 'STRESS_TESTING',
            'assigned_to': 'frank.miller@company.com',
            'resolution_description': 'Optimized memory allocation patterns and added periodic garbage collection. Memory usage now stable at 65%.',
            'root_cause_analysis': 'Memory fragmentation and delayed deallocation in sensor data buffers. Implemented memory pool management.',
            'verification_evidence': 'Extended stress test results showing stable memory usage below 70% over 48-hour operation',
            'dal_impact': 'B',
            'affects_certification_artifacts': False,
            'requires_regression_testing': True
        }
    ]
    
    return demo_issues

def run_demo_scenario():
    """Run complete demonstration scenario"""
    
    print("🚁 Autopilot System Issue/Anomaly Tracking Demo")
    print("=" * 60)
    print()
    
    # Initialize the issue reporter
    print("1. Initializing Issue/Anomaly Tracking System...")
    reporter = CertificationIssueReporter("Autopilot_System_Demo")
    
    # Generate and load demo issues
    print("2. Loading demonstration issues...")
    demo_issues = generate_demo_issues()
    reporter.issues = demo_issues
    print(f"   Loaded {len(demo_issues)} demonstration issues")
    
    # Calculate metrics
    print("\n3. Calculating issue metrics...")
    metrics = reporter.calculate_metrics()
    print(f"   - Total Issues: {metrics.total_issues}")
    print(f"   - Open Issues: {metrics.open_issues}")
    print(f"   - Closed Issues: {metrics.closed_issues}")
    print(f"   - Critical Issues: {metrics.catastrophic_issues + metrics.hazardous_issues}")
    print(f"   - Compliance Rate: {metrics.certification_compliance_rate:.1f}%")
    
    # Perform compliance checks
    print("\n4. Performing compliance validation...")
    compliance_checks = reporter.perform_compliance_checks()
    passed_checks = [c for c in compliance_checks if c.result == "PASS"]
    failed_checks = [c for c in compliance_checks if c.result == "FAIL"]
    warning_checks = [c for c in compliance_checks if c.result == "WARNING"]
    
    print(f"   ✅ Passed: {len(passed_checks)}")
    print(f"   ❌ Failed: {len(failed_checks)}")
    print(f"   ⚠️  Warnings: {len(warning_checks)}")
    
    # Show compliance status
    overall_compliant = len(failed_checks) == 0
    print(f"\n5. Certification Readiness: {'✅ COMPLIANT' if overall_compliant else '❌ NON-COMPLIANT'}")
    
    if failed_checks:
        print("   Failed Compliance Checks:")
        for check in failed_checks:
            print(f"   - {check.check_name}: {check.details}")
    
    # Show issue breakdown by category
    print(f"\n6. Issue Analysis by Category:")
    for category, count in sorted(metrics.issues_by_category.items()):
        print(f"   - {category}: {count}")
    
    # Show issue breakdown by component
    print(f"\n7. Issue Analysis by Component:")
    for component, count in sorted(metrics.issues_by_component.items()):
        print(f"   - {component}: {count}")
    
    # Generate sample reports
    output_dir = "demo_reports"
    print(f"\n8. Generating demonstration reports in '{output_dir}'...")
    
    if reporter.generate_certification_package(output_dir):
        print("   ✅ Certification package generated successfully")
        
        # List generated files
        report_files = []
        for file_path in Path(output_dir).rglob("*"):
            if file_path.is_file():
                report_files.append(str(file_path))
        
        print(f"   Generated {len(report_files)} report files:")
        for file_path in sorted(report_files):
            file_size = Path(file_path).stat().st_size
            print(f"   - {file_path} ({file_size:,} bytes)")
    else:
        print("   ❌ Failed to generate certification package")
    
    # Show certification recommendations
    print(f"\n9. Certification Recommendations:")
    if overall_compliant:
        print("   ✅ System is ready for certification submission")
        print("   ✅ All critical issues have been resolved")
        print("   ✅ Issue tracking demonstrates effective quality assurance")
    else:
        print("   ⚠️  Address failed compliance checks before certification")
        print("   ⚠️  Ensure all critical issues are properly resolved")
        print("   ⚠️  Complete verification evidence for all resolved issues")
    
    print(f"\n10. Demo Summary:")
    print(f"    This demonstration shows a complete DO-178C compliant")
    print(f"    issue/anomaly tracking system with:")
    print(f"    - Comprehensive issue lifecycle management")
    print(f"    - Automated compliance validation")
    print(f"    - Integration with certification framework")
    print(f"    - Multi-format reporting capabilities")
    print(f"    - Certification readiness assessment")
    
    return overall_compliant

def create_sample_issue_file(output_file: str):
    """Create a sample issues file for testing"""
    demo_issues = generate_demo_issues()
    
    sample_data = {
        "metadata": {
            "project_name": "Autopilot_System_Demo",
            "generation_timestamp": datetime.now().isoformat(),
            "total_issues": len(demo_issues),
            "version": "1.0"
        },
        "issues": demo_issues
    }
    
    with open(output_file, 'w') as f:
        json.dump(sample_data, f, indent=2)
    
    print(f"Sample issues file created: {output_file}")
    print(f"Use this file with: python3 certification_issue_reporter.py --input-file {output_file}")

def main():
    parser = argparse.ArgumentParser(
        description="Demo Issue/Anomaly Tracking System for DO-178C Compliance"
    )
    
    parser.add_argument(
        "--mode",
        choices=["demo", "sample"],
        default="demo",
        help="Run mode: demo (full demonstration) or sample (create sample file)"
    )
    
    parser.add_argument(
        "--output-dir",
        default="demo_reports",
        help="Output directory for demonstration reports"
    )
    
    parser.add_argument(
        "--sample-file",
        default="sample_issues.json",
        help="Sample issues file name (for sample mode)"
    )
    
    args = parser.parse_args()
    
    if args.mode == "sample":
        create_sample_issue_file(args.sample_file)
        return 0
    
    # Run full demonstration
    try:
        os.makedirs(args.output_dir, exist_ok=True)
        compliant = run_demo_scenario()
        
        print(f"\n🎯 Demo completed successfully!")
        print(f"📁 Reports generated in: {args.output_dir}")
        print(f"📊 Certification status: {'READY' if compliant else 'NEEDS_WORK'}")
        
        return 0 if compliant else 1
        
    except Exception as e:
        print(f"❌ Demo failed: {e}")
        import traceback
        traceback.print_exc()
        return 1

if __name__ == "__main__":
    sys.exit(main())