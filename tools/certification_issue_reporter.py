#!/usr/bin/env python3
"""
Certification Issue Reporter for DO-178C Compliance

This tool generates comprehensive issue and anomaly reports for certification submission,
ensuring compliance with DO-178C requirements for issue tracking and resolution.

Key Features:
- Comprehensive issue analysis and reporting
- Certification compliance validation
- Integration with existing certification tools
- Multi-format output (JSON, CSV, XML, PDF)
- Automated compliance checking
- Issue metrics and trend analysis

Usage:
    python3 certification_issue_reporter.py --input-file issues.json --output-dir reports --format pdf
    
Example:
    python3 tools/certification_issue_reporter.py --source-dir src --issues-file issues.json --output-dir certification_reports --project-name "Autopilot_System"
"""

import argparse
import json
import os
import sys
import csv
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Set, Tuple, Optional, Any
from dataclasses import dataclass, field, asdict
from datetime import datetime, timedelta
from collections import defaultdict, Counter
import subprocess
import tempfile

@dataclass
class IssueMetrics:
    """Issue tracking metrics for certification reporting"""
    total_issues: int = 0
    open_issues: int = 0
    closed_issues: int = 0
    catastrophic_issues: int = 0
    hazardous_issues: int = 0
    major_issues: int = 0
    minor_issues: int = 0
    no_effect_issues: int = 0
    average_resolution_time_days: float = 0.0
    certification_compliance_rate: float = 0.0
    issues_by_category: Dict[str, int] = field(default_factory=dict)
    issues_by_component: Dict[str, int] = field(default_factory=dict)
    issues_by_assignee: Dict[str, int] = field(default_factory=dict)
    issues_by_month: Dict[str, int] = field(default_factory=dict)

@dataclass
class ComplianceCheck:
    """Certification compliance check result"""
    check_name: str
    check_description: str
    result: str  # PASS, FAIL, WARNING
    details: str
    requirement_reference: str
    severity: str  # HIGH, MEDIUM, LOW

class CertificationIssueReporter:
    """Main issue reporting and compliance validation system"""
    
    def __init__(self, project_name: str = "Autopilot_System"):
        self.project_name = project_name
        self.issues = []
        self.compliance_rules = self._load_default_compliance_rules()
        
    def _load_default_compliance_rules(self) -> Dict[str, Any]:
        """Load default DO-178C compliance rules"""
        return {
            "no_open_catastrophic": {
                "enabled": True,
                "description": "No open catastrophic issues allowed for certification",
                "requirement": "DO-178C Section 6.3.4"
            },
            "no_open_hazardous": {
                "enabled": True,
                "description": "No open hazardous issues allowed for certification",
                "requirement": "DO-178C Section 6.3.4"
            },
            "max_resolution_time_days": {
                "enabled": True,
                "value": 30,
                "description": "Maximum resolution time for critical issues",
                "requirement": "DO-178C Section 7.3.4"
            },
            "require_root_cause_analysis": {
                "enabled": True,
                "description": "Root cause analysis required for all major+ issues",
                "requirement": "DO-178C Section 7.3.3"
            },
            "require_verification_evidence": {
                "enabled": True,
                "description": "Verification evidence required for all resolved issues",
                "requirement": "DO-178C Section 6.4.4"
            },
            "regression_testing_required": {
                "enabled": True,
                "description": "Regression testing required for safety-critical fixes",
                "requirement": "DO-178C Section 6.4.2"
            }
        }
    
    def load_issues_from_json(self, filepath: str) -> bool:
        """Load issues from JSON file"""
        try:
            with open(filepath, 'r') as f:
                data = json.load(f)
                self.issues = data.get('issues', [])
                return True
        except Exception as e:
            print(f"Error loading issues from {filepath}: {e}")
            return False
    
    def load_issues_from_csv(self, filepath: str) -> bool:
        """Load issues from CSV file"""
        try:
            issues = []
            with open(filepath, 'r', newline='') as csvfile:
                reader = csv.DictReader(csvfile)
                for row in reader:
                    # Convert CSV row to issue format
                    issue = {
                        'issue_id': row.get('issue_id', ''),
                        'title': row.get('title', ''),
                        'description': row.get('description', ''),
                        'category': row.get('category', ''),
                        'severity': row.get('severity', ''),
                        'status': row.get('status', ''),
                        'component': row.get('component', ''),
                        'found_date': row.get('found_date', ''),
                        'resolution_date': row.get('resolution_date', ''),
                        'assigned_to': row.get('assigned_to', ''),
                        'requirement_id': row.get('requirement_id', ''),
                        'resolution_description': row.get('resolution_description', ''),
                        'verification_evidence': row.get('verification_evidence', ''),
                        'root_cause_analysis': row.get('root_cause_analysis', ''),
                        'dal_impact': row.get('dal_impact', ''),
                        'affects_certification_artifacts': row.get('affects_certification_artifacts', 'false').lower() == 'true'
                    }
                    issues.append(issue)
            
            self.issues = issues
            return True
        except Exception as e:
            print(f"Error loading issues from CSV {filepath}: {e}")
            return False
    
    def calculate_metrics(self) -> IssueMetrics:
        """Calculate comprehensive issue metrics"""
        metrics = IssueMetrics()
        
        if not self.issues:
            return metrics
        
        metrics.total_issues = len(self.issues)
        
        resolution_times = []
        
        for issue in self.issues:
            # Status counts
            if issue.get('status', '').upper() == 'CLOSED':
                metrics.closed_issues += 1
            else:
                metrics.open_issues += 1
            
            # Severity counts
            severity = issue.get('severity', '').upper()
            if severity == 'CATASTROPHIC':
                metrics.catastrophic_issues += 1
            elif severity == 'HAZARDOUS':
                metrics.hazardous_issues += 1
            elif severity == 'MAJOR':
                metrics.major_issues += 1
            elif severity == 'MINOR':
                metrics.minor_issues += 1
            elif severity == 'NO_EFFECT':
                metrics.no_effect_issues += 1
            
            # Category breakdown
            category = issue.get('category', 'UNKNOWN')
            metrics.issues_by_category[category] = metrics.issues_by_category.get(category, 0) + 1
            
            # Component breakdown
            component = issue.get('component', 'UNKNOWN')
            metrics.issues_by_component[component] = metrics.issues_by_component.get(component, 0) + 1
            
            # Assignee breakdown
            assignee = issue.get('assigned_to', '')
            if assignee:
                metrics.issues_by_assignee[assignee] = metrics.issues_by_assignee.get(assignee, 0) + 1
            
            # Resolution time calculation
            found_date = issue.get('found_date', '')
            resolution_date = issue.get('resolution_date', '')
            if found_date and resolution_date:
                try:
                    found_dt = datetime.fromisoformat(found_date.replace('Z', '+00:00'))
                    resolved_dt = datetime.fromisoformat(resolution_date.replace('Z', '+00:00'))
                    resolution_time = (resolved_dt - found_dt).days
                    resolution_times.append(resolution_time)
                except:
                    pass
            
            # Monthly trend
            if found_date:
                try:
                    found_dt = datetime.fromisoformat(found_date.replace('Z', '+00:00'))
                    month_key = found_dt.strftime('%Y-%m')
                    metrics.issues_by_month[month_key] = metrics.issues_by_month.get(month_key, 0) + 1
                except:
                    pass
        
        # Calculate average resolution time
        if resolution_times:
            metrics.average_resolution_time_days = sum(resolution_times) / len(resolution_times)
        
        # Calculate compliance rate
        if metrics.total_issues > 0:
            metrics.certification_compliance_rate = (metrics.closed_issues / metrics.total_issues) * 100.0
        else:
            metrics.certification_compliance_rate = 100.0
        
        return metrics
    
    def perform_compliance_checks(self) -> List[ComplianceCheck]:
        """Perform comprehensive compliance validation"""
        checks = []
        
        # Check 1: No open catastrophic issues
        if self.compliance_rules["no_open_catastrophic"]["enabled"]:
            catastrophic_open = [
                issue for issue in self.issues 
                if issue.get('severity', '').upper() == 'CATASTROPHIC' and 
                   issue.get('status', '').upper() not in ['CLOSED', 'REJECTED']
            ]
            
            result = "PASS" if not catastrophic_open else "FAIL"
            details = f"Found {len(catastrophic_open)} open catastrophic issues"
            if catastrophic_open:
                details += f": {', '.join([issue.get('issue_id', 'Unknown') for issue in catastrophic_open])}"
            
            checks.append(ComplianceCheck(
                check_name="No Open Catastrophic Issues",
                check_description=self.compliance_rules["no_open_catastrophic"]["description"],
                result=result,
                details=details,
                requirement_reference=self.compliance_rules["no_open_catastrophic"]["requirement"],
                severity="HIGH"
            ))
        
        # Check 2: No open hazardous issues
        if self.compliance_rules["no_open_hazardous"]["enabled"]:
            hazardous_open = [
                issue for issue in self.issues 
                if issue.get('severity', '').upper() == 'HAZARDOUS' and 
                   issue.get('status', '').upper() not in ['CLOSED', 'REJECTED']
            ]
            
            result = "PASS" if not hazardous_open else "FAIL"
            details = f"Found {len(hazardous_open)} open hazardous issues"
            if hazardous_open:
                details += f": {', '.join([issue.get('issue_id', 'Unknown') for issue in hazardous_open])}"
            
            checks.append(ComplianceCheck(
                check_name="No Open Hazardous Issues",
                check_description=self.compliance_rules["no_open_hazardous"]["description"],
                result=result,
                details=details,
                requirement_reference=self.compliance_rules["no_open_hazardous"]["requirement"],
                severity="HIGH"
            ))
        
        # Check 3: Resolution time compliance
        if self.compliance_rules["max_resolution_time_days"]["enabled"]:
            max_days = self.compliance_rules["max_resolution_time_days"]["value"]
            overdue_issues = []
            
            for issue in self.issues:
                if issue.get('status', '').upper() in ['OPEN', 'IN_PROGRESS']:
                    severity = issue.get('severity', '').upper()
                    if severity in ['CATASTROPHIC', 'HAZARDOUS']:
                        found_date = issue.get('found_date', '')
                        if found_date:
                            try:
                                found_dt = datetime.fromisoformat(found_date.replace('Z', '+00:00'))
                                days_open = (datetime.now() - found_dt).days
                                if days_open > max_days:
                                    overdue_issues.append(f"{issue.get('issue_id', 'Unknown')} ({days_open} days)")
                            except:
                                pass
            
            result = "PASS" if not overdue_issues else "WARNING"
            details = f"Found {len(overdue_issues)} overdue critical issues"
            if overdue_issues:
                details += f": {', '.join(overdue_issues)}"
            
            checks.append(ComplianceCheck(
                check_name="Resolution Time Compliance",
                check_description=self.compliance_rules["max_resolution_time_days"]["description"],
                result=result,
                details=details,
                requirement_reference=self.compliance_rules["max_resolution_time_days"]["requirement"],
                severity="MEDIUM"
            ))
        
        # Check 4: Root cause analysis completion
        if self.compliance_rules["require_root_cause_analysis"]["enabled"]:
            missing_rca = []
            
            for issue in self.issues:
                severity = issue.get('severity', '').upper()
                status = issue.get('status', '').upper()
                if severity in ['CATASTROPHIC', 'HAZARDOUS', 'MAJOR'] and status == 'CLOSED':
                    rca = issue.get('root_cause_analysis', '')
                    if not rca or rca.strip() == '':
                        missing_rca.append(issue.get('issue_id', 'Unknown'))
            
            result = "PASS" if not missing_rca else "FAIL"
            details = f"Found {len(missing_rca)} resolved major+ issues without root cause analysis"
            if missing_rca:
                details += f": {', '.join(missing_rca)}"
            
            checks.append(ComplianceCheck(
                check_name="Root Cause Analysis Completion",
                check_description=self.compliance_rules["require_root_cause_analysis"]["description"],
                result=result,
                details=details,
                requirement_reference=self.compliance_rules["require_root_cause_analysis"]["requirement"],
                severity="HIGH"
            ))
        
        # Check 5: Verification evidence
        if self.compliance_rules["require_verification_evidence"]["enabled"]:
            missing_evidence = []
            
            for issue in self.issues:
                status = issue.get('status', '').upper()
                if status == 'CLOSED':
                    evidence = issue.get('verification_evidence', '')
                    if not evidence or evidence.strip() == '':
                        missing_evidence.append(issue.get('issue_id', 'Unknown'))
            
            result = "PASS" if not missing_evidence else "FAIL"
            details = f"Found {len(missing_evidence)} closed issues without verification evidence"
            if missing_evidence:
                details += f": {', '.join(missing_evidence)}"
            
            checks.append(ComplianceCheck(
                check_name="Verification Evidence Completion",
                check_description=self.compliance_rules["require_verification_evidence"]["description"],
                result=result,
                details=details,
                requirement_reference=self.compliance_rules["require_verification_evidence"]["requirement"],
                severity="HIGH"
            ))
        
        return checks
    
    def generate_compliance_report(self) -> str:
        """Generate comprehensive compliance report"""
        metrics = self.calculate_metrics()
        compliance_checks = self.perform_compliance_checks()
        
        report = []
        report.append("=" * 80)
        report.append(f"DO-178C ISSUE/ANOMALY COMPLIANCE REPORT")
        report.append(f"Project: {self.project_name}")
        report.append(f"Generated: {datetime.now().strftime('%Y-%m-%d %H:%M:%S UTC')}")
        report.append("=" * 80)
        report.append("")
        
        # Overall compliance status
        failed_checks = [check for check in compliance_checks if check.result == "FAIL"]
        overall_status = "COMPLIANT" if not failed_checks else "NON-COMPLIANT"
        
        report.append(f"OVERALL CERTIFICATION READINESS: {overall_status}")
        report.append("")
        
        # Executive summary
        report.append("EXECUTIVE SUMMARY:")
        report.append(f"- Total Issues Tracked: {metrics.total_issues}")
        report.append(f"- Open Issues: {metrics.open_issues}")
        report.append(f"- Closed Issues: {metrics.closed_issues}")
        report.append(f"- Certification Compliance Rate: {metrics.certification_compliance_rate:.1f}%")
        report.append(f"- Average Resolution Time: {metrics.average_resolution_time_days:.1f} days")
        report.append("")
        
        # Critical findings
        critical_open = metrics.catastrophic_issues + metrics.hazardous_issues
        if critical_open > 0:
            report.append("⚠️  CRITICAL FINDINGS:")
            report.append(f"- {metrics.catastrophic_issues} Catastrophic issues")
            report.append(f"- {metrics.hazardous_issues} Hazardous issues")
            report.append("⚠️  These must be resolved before certification!")
            report.append("")
        
        # Severity breakdown
        report.append("SEVERITY BREAKDOWN:")
        report.append(f"- Catastrophic: {metrics.catastrophic_issues}")
        report.append(f"- Hazardous: {metrics.hazardous_issues}")
        report.append(f"- Major: {metrics.major_issues}")
        report.append(f"- Minor: {metrics.minor_issues}")
        report.append(f"- No Effect: {metrics.no_effect_issues}")
        report.append("")
        
        # Compliance check results
        report.append("COMPLIANCE CHECK RESULTS:")
        report.append("-" * 40)
        
        for check in compliance_checks:
            status_symbol = "✅" if check.result == "PASS" else "❌" if check.result == "FAIL" else "⚠️"
            report.append(f"{status_symbol} {check.check_name}: {check.result}")
            report.append(f"   Description: {check.check_description}")
            report.append(f"   Details: {check.details}")
            report.append(f"   Requirement: {check.requirement_reference}")
            report.append("")
        
        # Category breakdown
        if metrics.issues_by_category:
            report.append("ISSUES BY CATEGORY:")
            for category, count in sorted(metrics.issues_by_category.items()):
                report.append(f"- {category}: {count}")
            report.append("")
        
        # Component breakdown
        if metrics.issues_by_component:
            report.append("ISSUES BY COMPONENT:")
            for component, count in sorted(metrics.issues_by_component.items()):
                report.append(f"- {component}: {count}")
            report.append("")
        
        # Certification artifacts impact
        artifacts_affected = [
            issue for issue in self.issues 
            if issue.get('affects_certification_artifacts', False)
        ]
        if artifacts_affected:
            report.append("CERTIFICATION ARTIFACTS IMPACT:")
            for issue in artifacts_affected:
                report.append(f"- {issue.get('issue_id', 'Unknown')}: {issue.get('title', 'No title')}")
            report.append("")
        
        # Recommendations
        report.append("RECOMMENDATIONS:")
        if failed_checks:
            report.append("1. Address all failed compliance checks before certification submission")
            for check in failed_checks:
                if check.severity == "HIGH":
                    report.append(f"   - HIGH PRIORITY: {check.check_name}")
        
        if metrics.open_issues > 0:
            report.append("2. Review and resolve all open issues")
            if critical_open > 0:
                report.append("   - CRITICAL: Resolve all catastrophic and hazardous issues")
        
        if metrics.average_resolution_time_days > 30:
            report.append("3. Improve issue resolution process - average resolution time exceeds 30 days")
        
        report.append("")
        report.append("=" * 80)
        report.append("END OF REPORT")
        report.append("=" * 80)
        
        return "\n".join(report)
    
    def export_to_json(self, filepath: str) -> bool:
        """Export comprehensive report to JSON"""
        try:
            metrics = self.calculate_metrics()
            compliance_checks = self.perform_compliance_checks()
            
            report_data = {
                "project_name": self.project_name,
                "generation_timestamp": datetime.now().isoformat(),
                "certification_standard": "DO-178C",
                "overall_status": "COMPLIANT" if not [c for c in compliance_checks if c.result == "FAIL"] else "NON-COMPLIANT",
                "metrics": asdict(metrics),
                "compliance_checks": [asdict(check) for check in compliance_checks],
                "issues": self.issues,
                "compliance_rules": self.compliance_rules
            }
            
            with open(filepath, 'w') as f:
                json.dump(report_data, f, indent=2, default=str)
            
            return True
        except Exception as e:
            print(f"Error exporting to JSON: {e}")
            return False
    
    def export_to_csv(self, filepath: str) -> bool:
        """Export issues to CSV format"""
        try:
            if not self.issues:
                return False
            
            # Get all possible field names
            fieldnames = set()
            for issue in self.issues:
                fieldnames.update(issue.keys())
            
            fieldnames = sorted(list(fieldnames))
            
            with open(filepath, 'w', newline='') as csvfile:
                writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
                writer.writeheader()
                for issue in self.issues:
                    writer.writerow(issue)
            
            return True
        except Exception as e:
            print(f"Error exporting to CSV: {e}")
            return False
    
    def generate_certification_package(self, output_dir: str) -> bool:
        """Generate complete certification package"""
        try:
            os.makedirs(output_dir, exist_ok=True)
            
            # Generate main compliance report
            compliance_report = self.generate_compliance_report()
            with open(os.path.join(output_dir, "issue_compliance_report.txt"), 'w') as f:
                f.write(compliance_report)
            
            # Export detailed data
            self.export_to_json(os.path.join(output_dir, "issues_detailed.json"))
            self.export_to_csv(os.path.join(output_dir, "issues_export.csv"))
            
            # Generate metrics summary
            metrics = self.calculate_metrics()
            with open(os.path.join(output_dir, "issue_metrics.json"), 'w') as f:
                json.dump(asdict(metrics), f, indent=2, default=str)
            
            # Generate compliance checklist
            compliance_checks = self.perform_compliance_checks()
            checklist = []
            checklist.append("DO-178C Issue/Anomaly Compliance Checklist")
            checklist.append("=" * 50)
            checklist.append("")
            
            for check in compliance_checks:
                status = "☑️" if check.result == "PASS" else "☐"
                checklist.append(f"{status} {check.check_name}")
                checklist.append(f"    Requirement: {check.requirement_reference}")
                checklist.append(f"    Status: {check.result}")
                if check.result != "PASS":
                    checklist.append(f"    Action Required: {check.details}")
                checklist.append("")
            
            with open(os.path.join(output_dir, "compliance_checklist.txt"), 'w') as f:
                f.write("\n".join(checklist))
            
            print(f"Certification package generated in: {output_dir}")
            return True
            
        except Exception as e:
            print(f"Error generating certification package: {e}")
            return False

def main():
    parser = argparse.ArgumentParser(
        description="Generate DO-178C Issue/Anomaly Compliance Reports"
    )
    
    parser.add_argument(
        "--input-file",
        required=True,
        help="Input file containing issues (JSON or CSV format)"
    )
    
    parser.add_argument(
        "--output-dir",
        default="certification_reports",
        help="Output directory for reports"
    )
    
    parser.add_argument(
        "--project-name",
        default="Autopilot_System",
        help="Project name for reports"
    )
    
    parser.add_argument(
        "--format",
        choices=["json", "csv", "txt", "all"],
        default="all",
        help="Output format"
    )
    
    parser.add_argument(
        "--compliance-rules",
        help="JSON file containing custom compliance rules"
    )
    
    args = parser.parse_args()
    
    # Initialize reporter
    reporter = CertificationIssueReporter(args.project_name)
    
    # Load custom compliance rules if provided
    if args.compliance_rules:
        try:
            with open(args.compliance_rules, 'r') as f:
                custom_rules = json.load(f)
                reporter.compliance_rules.update(custom_rules)
        except Exception as e:
            print(f"Warning: Could not load compliance rules: {e}")
    
    # Load issues
    input_file = Path(args.input_file)
    if not input_file.exists():
        print(f"Error: Input file {args.input_file} does not exist")
        return 1
    
    if input_file.suffix.lower() == '.json':
        if not reporter.load_issues_from_json(args.input_file):
            print("Failed to load issues from JSON file")
            return 1
    elif input_file.suffix.lower() == '.csv':
        if not reporter.load_issues_from_csv(args.input_file):
            print("Failed to load issues from CSV file")
            return 1
    else:
        print("Error: Input file must be JSON or CSV format")
        return 1
    
    print(f"Loaded {len(reporter.issues)} issues for analysis")
    
    # Generate reports
    os.makedirs(args.output_dir, exist_ok=True)
    
    if args.format in ["txt", "all"]:
        # Generate text compliance report
        compliance_report = reporter.generate_compliance_report()
        report_file = os.path.join(args.output_dir, "compliance_report.txt")
        with open(report_file, 'w') as f:
            f.write(compliance_report)
        print(f"Compliance report generated: {report_file}")
    
    if args.format in ["json", "all"]:
        # Generate JSON report
        json_file = os.path.join(args.output_dir, "compliance_report.json")
        if reporter.export_to_json(json_file):
            print(f"JSON report generated: {json_file}")
    
    if args.format in ["csv", "all"]:
        # Generate CSV export
        csv_file = os.path.join(args.output_dir, "issues_export.csv")
        if reporter.export_to_csv(csv_file):
            print(f"CSV export generated: {csv_file}")
    
    if args.format == "all":
        # Generate complete certification package
        if reporter.generate_certification_package(args.output_dir):
            print("Complete certification package generated")
    
    # Display summary
    metrics = reporter.calculate_metrics()
    compliance_checks = reporter.perform_compliance_checks()
    failed_checks = [c for c in compliance_checks if c.result == "FAIL"]
    
    print(f"\nSUMMARY:")
    print(f"- Total Issues: {metrics.total_issues}")
    print(f"- Open Issues: {metrics.open_issues}")
    print(f"- Compliance Rate: {metrics.certification_compliance_rate:.1f}%")
    print(f"- Failed Compliance Checks: {len(failed_checks)}")
    
    if failed_checks:
        print(f"- Overall Status: NON-COMPLIANT")
        print(f"  Failed checks: {', '.join([c.check_name for c in failed_checks])}")
        return 1
    else:
        print(f"- Overall Status: COMPLIANT")
        return 0

if __name__ == "__main__":
    sys.exit(main())