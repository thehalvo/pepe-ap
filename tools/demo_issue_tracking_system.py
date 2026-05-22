#!/usr/bin/env python3
"""
Demo Issue/Anomaly Tracking System for DO-178C Compliance

This demonstration script shows the complete issue/anomaly tracking system
in action, including:
    Issue creation and lifecycle management
    Compliance validation
    Integration with certification framework
    Live issue tracker integration (Jira, GitHub, Azure DevOps)
    Report generation
    Certification readiness assessment

Requirements Addressed:
    CR-DEL-04: Issue and Anomaly Log with no open catastrophic or hazardous defects at release
    VR-FEP-06: No open critical anomalies of Category 1 or Category 2 at final release

Usage:
    python3 demo_issue_tracking_system.py --output-dir demo_reports
    python3 demo_issue_tracking_system.py --mode live-demo --tracker-type jira
"""

import argparse
import json
import os
import sys
from pathlib import Path
from datetime import datetime, timedelta
from typing import Dict, List, Optional
import uuid
import random

sys.path.append(str(Path(__file__).parent))
from certification_issue_reporter import CertificationIssueReporter, LIVE_TRACKER_AVAILABLE

if LIVE_TRACKER_AVAILABLE:
    from live_issue_tracker_integration import (
        LiveIssueTrackerManager,
        JiraClient,
        GitHubIssuesClient,
        AzureDevOpsClient,
        TrackerIssue,
        IssueSeverity,
        IssueStatus
    )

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


def create_sample_tracker_config(output_file: str, tracker_type: str = "jira"):
    """Create a sample tracker configuration file for live integration"""
    if tracker_type == "jira":
        config = {
            "trackers": [
                {
                    "name": "jira_autopilot",
                    "type": "jira",
                    "base_url": "https://your-company.atlassian.net",
                    "api_token": "YOUR_JIRA_API_TOKEN",
                    "project_key": "AP",
                    "user_email": "your.email@company.com",
                    "custom_field_mappings": {
                        "dal_level": "customfield_10001",
                        "requirement_id": "customfield_10002",
                        "verification_evidence": "customfield_10003",
                        "root_cause_analysis": "customfield_10004",
                        "affects_certification": "customfield_10005"
                    }
                }
            ]
        }
    elif tracker_type == "github":
        config = {
            "trackers": [
                {
                    "name": "github_autopilot",
                    "type": "github",
                    "owner": "your-org",
                    "repo": "autopilot-system",
                    "api_token": "YOUR_GITHUB_TOKEN"
                }
            ]
        }
    elif tracker_type == "azure_devops":
        config = {
            "trackers": [
                {
                    "name": "azure_autopilot",
                    "type": "azure_devops",
                    "organization": "your-org",
                    "project": "Autopilot",
                    "api_token": "YOUR_AZURE_PAT"
                }
            ]
        }
    else:
        config = {
            "trackers": [
                {
                    "name": "jira_main",
                    "type": "jira",
                    "base_url": "https://company.atlassian.net",
                    "api_token": "JIRA_TOKEN",
                    "project_key": "AP",
                    "user_email": "user@company.com"
                },
                {
                    "name": "github_issues",
                    "type": "github",
                    "owner": "company",
                    "repo": "autopilot",
                    "api_token": "GITHUB_TOKEN"
                }
            ]
        }

    with open(output_file, 'w') as f:
        json.dump(config, f, indent=2)

    print(f"Sample tracker config created: {output_file}")
    print(f"Edit the file with your actual credentials and run:")
    print(f"  python3 certification_issue_reporter.py --tracker-config {output_file}")


def demo_live_tracker_integration(tracker_type: str, output_dir: str):
    """Demonstrate live issue tracker integration capabilities"""
    if not LIVE_TRACKER_AVAILABLE:
        print("Live tracker integration module not available.")
        print("Ensure live_issue_tracker_integration.py is in the tools directory.")
        return False

    print("Live Issue Tracker Integration Demo")
    print("=" * 60)
    print()

    print("1. Supported Issue Trackers:")
    print("   a) Jira (Atlassian Cloud and Server)")
    print("   b) GitHub Issues")
    print("   c) Azure DevOps (Azure Boards)")
    print()

    print("2. Key Integration Features:")
    print("   a) Real-time issue synchronization via REST APIs")
    print("   b) DO-178C severity mapping from native tracker priorities")
    print("   c) Automatic certification blocking issue detection")
    print("   d) Bidirectional status synchronization")
    print("   e) Audit trail generation for compliance evidence")
    print()

    print("3. DO-178C Severity Mapping:")
    print("   Jira/Azure Priority    ->    DO-178C Severity")
    print("   Blocker/Critical       ->    CATASTROPHIC")
    print("   Highest/High           ->    HAZARDOUS")
    print("   Major/Medium           ->    MAJOR")
    print("   Minor/Low              ->    MINOR")
    print("   Trivial/Lowest         ->    NO_EFFECT")
    print()

    print("4. Certification Blocking Detection:")
    print("   The system automatically identifies issues that block certification:")
    print("   a) Open CATASTROPHIC severity issues")
    print("   b) Open HAZARDOUS severity issues")
    print("   c) Issues with certification-blocker labels/tags")
    print("   d) Issues affecting certification artifacts")
    print()

    print("5. Sample API Usage:")
    print()
    print("   # Jira Integration")
    print("   from live_issue_tracker_integration import JiraClient")
    print("   client = JiraClient(")
    print("       base_url='https://company.atlassian.net',")
    print("       api_token='your_token',")
    print("       project_key='AP',")
    print("       user_email='user@company.com'")
    print("   )")
    print("   success, msg = client.test_connection()")
    print("   issues = client.fetch_issues()")
    print("   blocking = client.get_certification_blocking_issues()")
    print("   ready, details = client.check_certification_readiness()")
    print()

    print("   # GitHub Integration")
    print("   from live_issue_tracker_integration import GitHubIssuesClient")
    print("   client = GitHubIssuesClient(")
    print("       owner='your-org',")
    print("       repo='autopilot',")
    print("       api_token='ghp_xxxx'")
    print("   )")
    print()

    print("   # Azure DevOps Integration")
    print("   from live_issue_tracker_integration import AzureDevOpsClient")
    print("   client = AzureDevOpsClient(")
    print("       organization='your-org',")
    print("       project='Autopilot',")
    print("       api_token='your_pat'")
    print("   )")
    print()

    print("6. Multi-Tracker Manager:")
    print("   from live_issue_tracker_integration import LiveIssueTrackerManager")
    print("   manager = LiveIssueTrackerManager()")
    print("   manager.register_client('jira', jira_client)")
    print("   manager.register_client('github', github_client)")
    print("   all_issues = manager.fetch_all_issues()")
    print("   ready, details = manager.check_overall_certification_readiness()")
    print()

    config_file = os.path.join(output_dir, f"tracker_config_{tracker_type}.json")
    os.makedirs(output_dir, exist_ok=True)
    create_sample_tracker_config(config_file, tracker_type)

    print(f"7. Generated sample configuration: {config_file}")
    print()

    print("8. CLI Usage with Live Tracker:")
    print(f"   python3 certification_issue_reporter.py \\")
    print(f"       --tracker-config {config_file} \\")
    print(f"       --output-dir {output_dir} \\")
    print(f"       --real-time-check")
    print()

    print("9. Integration with Certification Pipeline:")
    print("   The live tracker integration can be used in CI/CD pipelines to:")
    print("   a) Block certification builds if open critical issues exist")
    print("   b) Generate real-time compliance reports")
    print("   c) Sync issue status with certification artifacts")
    print("   d) Provide audit evidence for DO-178C reviews")
    print()

    print("Demo completed successfully.")
    return True


def demo_certification_workflow(output_dir: str):
    """Demonstrate full certification workflow with issue tracking"""
    print("DO-178C Certification Workflow Demo")
    print("=" * 60)
    print()

    print("1. Initializing Issue/Anomaly Tracking System...")
    reporter = CertificationIssueReporter("Autopilot_System_Demo")

    print("2. Loading demonstration issues...")
    demo_issues = generate_demo_issues()
    reporter.issues = demo_issues
    print(f"   Loaded {len(demo_issues)} demonstration issues")

    print("\n3. Calculating issue metrics...")
    metrics = reporter.calculate_metrics()
    print(f"   Total Issues: {metrics.total_issues}")
    print(f"   Open Issues: {metrics.open_issues}")
    print(f"   Closed Issues: {metrics.closed_issues}")
    print(f"   Critical Issues: {metrics.catastrophic_issues + metrics.hazardous_issues}")
    print(f"   Compliance Rate: {metrics.certification_compliance_rate:.1f}%")

    print("\n4. Performing compliance validation...")
    compliance_checks = reporter.perform_compliance_checks()
    passed_checks = [c for c in compliance_checks if c.result == "PASS"]
    failed_checks = [c for c in compliance_checks if c.result == "FAIL"]
    warning_checks = [c for c in compliance_checks if c.result == "WARNING"]

    print(f"   Passed: {len(passed_checks)}")
    print(f"   Failed: {len(failed_checks)}")
    print(f"   Warnings: {len(warning_checks)}")

    overall_compliant = len(failed_checks) == 0
    print(f"\n5. Certification Readiness: {'COMPLIANT' if overall_compliant else 'NON-COMPLIANT'}")

    if failed_checks:
        print("   Failed Compliance Checks:")
        for check in failed_checks:
            print(f"   - {check.check_name}: {check.details}")

    print(f"\n6. Issue Analysis by Category:")
    for category, count in sorted(metrics.issues_by_category.items()):
        print(f"   {category}: {count}")

    print(f"\n7. Issue Analysis by Component:")
    for component, count in sorted(metrics.issues_by_component.items()):
        print(f"   {component}: {count}")

    os.makedirs(output_dir, exist_ok=True)

    print(f"\n8. Generating certification reports in '{output_dir}'...")
    if reporter.generate_certification_package(output_dir):
        print("   Certification package generated successfully")

        report_files = []
        for file_path in Path(output_dir).rglob("*"):
            if file_path.is_file():
                report_files.append(str(file_path))

        print(f"   Generated {len(report_files)} report files:")
        for file_path in sorted(report_files):
            file_size = Path(file_path).stat().st_size
            print(f"   {file_path} ({file_size:,} bytes)")

    print(f"\n9. Certification Recommendations:")
    if overall_compliant:
        print("   System is ready for certification submission")
        print("   All critical issues have been resolved")
        print("   Issue tracking demonstrates effective quality assurance")
    else:
        print("   Address failed compliance checks before certification")
        print("   Ensure all critical issues are properly resolved")
        print("   Complete verification evidence for all resolved issues")

    return overall_compliant

def main():
    parser = argparse.ArgumentParser(
        description="Demo Issue/Anomaly Tracking System for DO-178C Compliance"
    )

    parser.add_argument(
        "--mode",
        choices=["demo", "sample", "live-demo", "tracker-config", "workflow"],
        default="demo",
        help="Run mode: demo (full static demo), sample (create sample file), live-demo (show live tracker integration), tracker-config (generate tracker config), workflow (certification workflow demo)"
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

    parser.add_argument(
        "--tracker-type",
        choices=["jira", "github", "azure_devops", "multi"],
        default="jira",
        help="Tracker type for config generation or live demo"
    )

    args = parser.parse_args()

    if args.mode == "sample":
        create_sample_issue_file(args.sample_file)
        return 0

    if args.mode == "tracker-config":
        os.makedirs(args.output_dir, exist_ok=True)
        config_file = os.path.join(args.output_dir, f"tracker_config_{args.tracker_type}.json")
        create_sample_tracker_config(config_file, args.tracker_type)
        return 0

    if args.mode == "live-demo":
        os.makedirs(args.output_dir, exist_ok=True)
        success = demo_live_tracker_integration(args.tracker_type, args.output_dir)
        return 0 if success else 1

    if args.mode == "workflow":
        os.makedirs(args.output_dir, exist_ok=True)
        compliant = demo_certification_workflow(args.output_dir)
        print(f"\nWorkflow demo completed.")
        print(f"Reports generated in: {args.output_dir}")
        print(f"Certification status: {'READY' if compliant else 'NEEDS_WORK'}")
        return 0 if compliant else 1

    try:
        os.makedirs(args.output_dir, exist_ok=True)
        compliant = run_demo_scenario()

        print(f"\nDemo completed successfully!")
        print(f"Reports generated in: {args.output_dir}")
        print(f"Certification status: {'READY' if compliant else 'NEEDS_WORK'}")

        return 0 if compliant else 1

    except Exception as e:
        print(f"Demo failed: {e}")
        import traceback
        traceback.print_exc()
        return 1

if __name__ == "__main__":
    sys.exit(main())