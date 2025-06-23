#!/usr/bin/env python3
"""
Comprehensive Coverage Analysis Orchestrator for DO-178C DAL A Compliance

This script orchestrates the execution of all coverage analysis tools to provide
comprehensive requirements traceability coverage analysis for DAL A compliance.

Features:
- Automated execution of all coverage analysis tools
- Integrated reporting and compliance assessment
- Error handling and fallback strategies
- Progress tracking and status reporting
- Certification-ready output generation

Usage:
    python3 run_comprehensive_coverage_analysis.py --source-dir <source> --test-dir <test> --build-dir <build> --output-dir <output>
    
Example:
    python3 tools/run_comprehensive_coverage_analysis.py --source-dir src --test-dir test --build-dir build --output-dir coverage_reports
"""

import argparse
import json
import os
import sys
import subprocess
import time
from pathlib import Path
from typing import Dict, List, Optional
from datetime import datetime

class ComprehensiveCoverageAnalysisOrchestrator:
    """Orchestrates comprehensive coverage analysis for DO-178C DAL A compliance"""
    
    def __init__(self, source_dir: str, test_dir: str, build_dir: Optional[str] = None, 
                 output_dir: str = "coverage_reports", tools_dir: Optional[str] = None):
        self.source_dir = Path(source_dir)
        self.test_dir = Path(test_dir)
        self.build_dir = Path(build_dir) if build_dir else None
        self.output_dir = Path(output_dir)
        self.tools_dir = Path(tools_dir) if tools_dir else Path(__file__).parent
        
        # Ensure output directory exists
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        # Track analysis results
        self.analysis_results = {}
        self.execution_status = {}
        
    def run_comprehensive_analysis(self) -> bool:
        """Run comprehensive coverage analysis"""
        print("=" * 80)
        print("COMPREHENSIVE COVERAGE ANALYSIS FOR DO-178C DAL A COMPLIANCE")
        print("=" * 80)
        print(f"Start Time: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        print(f"Source Directory: {self.source_dir}")
        print(f"Test Directory: {self.test_dir}")
        print(f"Build Directory: {self.build_dir if self.build_dir else 'Not provided'}")
        print(f"Output Directory: {self.output_dir}")
        print()
        
        success = True
        
        # Step 1: Requirements Traceability Analysis
        print("STEP 1: Requirements Traceability Analysis")
        print("-" * 50)
        success &= self._run_requirements_traceability_analysis()
        print()
        
        # Step 2: Structural Coverage Analysis (if build directory available)
        if self.build_dir and self.build_dir.exists():
            print("STEP 2: Structural Coverage Analysis")
            print("-" * 50)
            success &= self._run_structural_coverage_analysis()
            print()
            
            # Step 3: MC/DC Analysis
            print("STEP 3: MC/DC Coverage Analysis")
            print("-" * 50)
            success &= self._run_mcdc_analysis()
            print()
        else:
            print("STEP 2 & 3: Skipping Structural Coverage and MC/DC Analysis (no build directory)")
            print("-" * 50)
            print("WARNING: Build directory not provided or does not exist")
            print("Structural coverage and MC/DC analysis require build artifacts")
            print()
        
        # Step 4: Requirement-to-Test Mapping Analysis
        print("STEP 4: Requirement-to-Test Mapping Analysis")
        print("-" * 50)
        success &= self._run_requirement_test_mapping_analysis()
        print()
        
        # Step 5: Comprehensive Requirements Coverage Analysis
        print("STEP 5: Comprehensive Requirements Coverage Analysis")
        print("-" * 50)
        success &= self._run_comprehensive_requirements_coverage_analysis()
        print()
        
        # Step 6: Final Certification Report Generation
        print("STEP 6: Comprehensive Certification Report Generation")
        print("-" * 50)
        success &= self._run_certification_report_generation()
        print()
        
        # Generate summary
        self._generate_analysis_summary(success)
        
        return success
    
    def _run_requirements_traceability_analysis(self) -> bool:
        """Run requirements traceability analysis"""
        try:
            output_file = self.output_dir / "requirements_traceability_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'requirements_traceability_tool.py'),
                '--source-dir', str(self.source_dir),
                '--output', str(output_file)
            ]
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ Requirements traceability analysis completed successfully")
                self.execution_status['requirements_traceability'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['requirements_traceability'] = json.load(f)
                
                return True
            else:
                print(f"✗ Requirements traceability analysis failed: {result.stderr}")
                self.execution_status['requirements_traceability'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running requirements traceability analysis: {e}")
            self.execution_status['requirements_traceability'] = 'ERROR'
            return False
    
    def _run_structural_coverage_analysis(self) -> bool:
        """Run structural coverage analysis"""
        try:
            output_file = self.output_dir / "structural_coverage_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'structural_coverage_analyzer.py'),
                '--build-dir', str(self.build_dir),
                '--source-dir', str(self.source_dir),
                '--output', str(output_file)
            ]
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ Structural coverage analysis completed successfully")
                self.execution_status['structural_coverage'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['structural_coverage'] = json.load(f)
                
                return True
            else:
                print(f"✗ Structural coverage analysis failed: {result.stderr}")
                self.execution_status['structural_coverage'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running structural coverage analysis: {e}")
            self.execution_status['structural_coverage'] = 'ERROR'
            return False
    
    def _run_mcdc_analysis(self) -> bool:
        """Run MC/DC analysis"""
        try:
            output_file = self.output_dir / "mcdc_analysis_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'mcdc_analysis_tool.py'),
                '--build-dir', str(self.build_dir),
                '--output', str(output_file)
            ]
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ MC/DC analysis completed successfully")
                self.execution_status['mcdc_analysis'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['mcdc_analysis'] = json.load(f)
                
                return True
            else:
                print(f"✗ MC/DC analysis failed: {result.stderr}")
                self.execution_status['mcdc_analysis'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running MC/DC analysis: {e}")
            self.execution_status['mcdc_analysis'] = 'ERROR'
            return False
    
    def _run_requirement_test_mapping_analysis(self) -> bool:
        """Run requirement-to-test mapping analysis"""
        try:
            output_file = self.output_dir / "requirement_test_mapping_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'requirement_test_mapping_tracker.py'),
                '--source-dir', str(self.source_dir),
                '--test-dir', str(self.test_dir),
                '--output', str(output_file)
            ]
            
            if self.build_dir and self.build_dir.exists():
                cmd.extend(['--build-dir', str(self.build_dir)])
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ Requirement-to-test mapping analysis completed successfully")
                self.execution_status['requirement_test_mapping'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['requirement_test_mapping'] = json.load(f)
                
                return True
            else:
                print(f"✗ Requirement-to-test mapping analysis failed: {result.stderr}")
                self.execution_status['requirement_test_mapping'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running requirement-to-test mapping analysis: {e}")
            self.execution_status['requirement_test_mapping'] = 'ERROR'
            return False
    
    def _run_comprehensive_requirements_coverage_analysis(self) -> bool:
        """Run comprehensive requirements coverage analysis"""
        try:
            output_file = self.output_dir / "comprehensive_coverage_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'comprehensive_requirements_coverage_analyzer.py'),
                '--source-dir', str(self.source_dir),
                '--test-dir', str(self.test_dir),
                '--output', str(output_file)
            ]
            
            if self.build_dir and self.build_dir.exists():
                cmd.extend(['--build-dir', str(self.build_dir)])
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ Comprehensive requirements coverage analysis completed successfully")
                self.execution_status['comprehensive_coverage'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['comprehensive_coverage'] = json.load(f)
                
                return True
            else:
                print(f"✗ Comprehensive requirements coverage analysis failed: {result.stderr}")
                self.execution_status['comprehensive_coverage'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running comprehensive requirements coverage analysis: {e}")
            self.execution_status['comprehensive_coverage'] = 'ERROR'
            return False
    
    def _run_certification_report_generation(self) -> bool:
        """Run certification report generation"""
        try:
            output_file = self.output_dir / "certification_report.json"
            
            cmd = [
                'python3',
                str(self.tools_dir / 'comprehensive_certification_report_generator.py'),
                '--source-dir', str(self.source_dir),
                '--test-dir', str(self.test_dir),
                '--output', str(output_file)
            ]
            
            if self.build_dir and self.build_dir.exists():
                cmd.extend(['--build-dir', str(self.build_dir)])
            
            cmd.extend(['--tools-dir', str(self.tools_dir)])
            
            print(f"Running: {' '.join(cmd)}")
            result = subprocess.run(cmd, capture_output=True, text=True, cwd=self.tools_dir.parent)
            
            if result.returncode == 0:
                print("✓ Certification report generation completed successfully")
                self.execution_status['certification_report'] = 'SUCCESS'
                
                # Load results if available
                if output_file.exists():
                    with open(output_file, 'r') as f:
                        self.analysis_results['certification_report'] = json.load(f)
                
                return True
            else:
                print(f"✗ Certification report generation failed: {result.stderr}")
                self.execution_status['certification_report'] = 'FAILED'
                print(f"STDOUT: {result.stdout}")
                return False
                
        except Exception as e:
            print(f"✗ Error running certification report generation: {e}")
            self.execution_status['certification_report'] = 'ERROR'
            return False
    
    def _generate_analysis_summary(self, overall_success: bool) -> None:
        """Generate comprehensive analysis summary"""
        print("=" * 80)
        print("COMPREHENSIVE COVERAGE ANALYSIS SUMMARY")
        print("=" * 80)
        
        print(f"Analysis completed at: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        print(f"Overall status: {'SUCCESS' if overall_success else 'FAILED'}")
        print()
        
        print("TOOL EXECUTION STATUS:")
        print("-" * 30)
        for tool, status in self.execution_status.items():
            status_symbol = "✓" if status == 'SUCCESS' else "✗"
            print(f"  {status_symbol} {tool}: {status}")
        print()
        
        print("ANALYSIS RESULTS SUMMARY:")
        print("-" * 30)
        
        # Requirements Traceability Summary
        if 'requirements_traceability' in self.analysis_results:
            rt_summary = self.analysis_results['requirements_traceability'].get('summary', {})
            print(f"Requirements Traceability:")
            print(f"  - Total Requirements: {rt_summary.get('total_requirements', 'N/A')}")
            print(f"  - Complete Traces: {rt_summary.get('complete_traces', 'N/A')}")
            print(f"  - Traceability Coverage: {rt_summary.get('traceability_percentage', 'N/A')}%")
            print(f"  - DAL A Compliant: {'YES' if rt_summary.get('dal_a_compliant', False) else 'NO'}")
            print()
        
        # MC/DC Analysis Summary
        if 'mcdc_analysis' in self.analysis_results:
            mcdc_summary = self.analysis_results['mcdc_analysis'].get('summary', {})
            print(f"MC/DC Coverage Analysis:")
            print(f"  - Total Components: {mcdc_summary.get('total_components', 'N/A')}")
            print(f"  - Compliant Components: {mcdc_summary.get('compliant_components', 'N/A')}")
            print(f"  - Overall MC/DC Coverage: {mcdc_summary.get('overall_mcdc_percentage', 'N/A')}%")
            print(f"  - DAL A Compliant: {'YES' if mcdc_summary.get('dal_a_compliant', False) else 'NO'}")
            print()
        
        # Test Mapping Summary
        if 'requirement_test_mapping' in self.analysis_results:
            tm_summary = self.analysis_results['requirement_test_mapping'].get('summary', {})
            print(f"Requirement-to-Test Mapping:")
            print(f"  - Total Requirements: {tm_summary.get('total_requirements', 'N/A')}")
            print(f"  - Verified Requirements: {tm_summary.get('verified_requirements', 'N/A')}")
            print(f"  - Verification Coverage: {tm_summary.get('verification_percentage', 'N/A')}%")
            print(f"  - Test Success Rate: {tm_summary.get('test_success_rate', 'N/A')}%")
            print()
        
        # Comprehensive Coverage Summary
        if 'comprehensive_coverage' in self.analysis_results:
            cc_summary = self.analysis_results['comprehensive_coverage'].get('executive_summary', {})
            print(f"Comprehensive Coverage Analysis:")
            print(f"  - Overall Coverage: {cc_summary.get('overall_coverage_percentage', 'N/A')}%")
            print(f"  - Component Compliance: {cc_summary.get('component_compliance_percentage', 'N/A')}%")
            print(f"  - Safety-Critical Compliance: {cc_summary.get('safety_critical_compliance_percentage', 'N/A')}%")
            print(f"  - Certification Ready: {'YES' if cc_summary.get('certification_ready', False) else 'NO'}")
            print()
        
        # Certification Report Summary
        if 'certification_report' in self.analysis_results:
            cert_summary = self.analysis_results['certification_report'].get('executive_summary', {})
            print(f"Certification Assessment:")
            print(f"  - Certification Status: {cert_summary.get('certification_status', 'N/A')}")
            print(f"  - Overall Compliance: {cert_summary.get('overall_compliance_score', 'N/A')}%")
            print(f"  - Completed Objectives: {cert_summary.get('completed_objectives', 'N/A')}/{cert_summary.get('total_objectives', 'N/A')}")
            print(f"  - Critical Gaps: {cert_summary.get('critical_gaps', 'N/A')}")
            print()
        
        print("GENERATED REPORTS:")
        print("-" * 20)
        for report_file in self.output_dir.glob('*.json'):
            print(f"  - {report_file.name}")
        for report_file in self.output_dir.glob('*.html'):
            print(f"  - {report_file.name}")
        for report_file in self.output_dir.glob('*.txt'):
            print(f"  - {report_file.name}")
        for report_file in self.output_dir.glob('*.csv'):
            print(f"  - {report_file.name}")
        print()
        
        # Final recommendations
        print("FINAL ASSESSMENT:")
        print("-" * 20)
        
        success_count = sum(1 for status in self.execution_status.values() if status == 'SUCCESS')
        total_count = len(self.execution_status)
        
        if success_count == total_count:
            print("✓ All analysis tools executed successfully")
            
            # Check certification readiness
            cert_ready = False
            if 'certification_report' in self.analysis_results:
                cert_ready = self.analysis_results['certification_report'].get('executive_summary', {}).get('certification_readiness', False)
            
            if cert_ready:
                print("✓ System appears ready for DO-178C DAL A certification")
                print("✓ All comprehensive coverage requirements have been analyzed")
                print("✓ Review generated reports for detailed compliance assessment")
            else:
                print("⚠ System requires additional work before certification")
                print("⚠ Review compliance gaps in certification report")
                print("⚠ Address identified issues before certification submission")
        else:
            print(f"✗ {total_count - success_count} analysis tools failed")
            print("✗ Comprehensive coverage analysis is incomplete")
            print("✗ Address tool execution issues and re-run analysis")
        
        print()
        print("=" * 80)

def main():
    parser = argparse.ArgumentParser(
        description='Comprehensive Coverage Analysis Orchestrator for DO-178C DAL A Compliance'
    )
    parser.add_argument('--source-dir', required=True, help='Source code directory')
    parser.add_argument('--test-dir', required=True, help='Test directory')
    parser.add_argument('--build-dir', help='Build directory with coverage data (optional)')
    parser.add_argument('--output-dir', default='coverage_reports', help='Output directory for reports')
    parser.add_argument('--tools-dir', help='Tools directory (optional, defaults to script directory)')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.source_dir):
        print(f"Error: Source directory '{args.source_dir}' does not exist")
        sys.exit(1)
    
    if not os.path.exists(args.test_dir):
        print(f"Error: Test directory '{args.test_dir}' does not exist")
        sys.exit(1)
    
    if args.build_dir and not os.path.exists(args.build_dir):
        print(f"Warning: Build directory '{args.build_dir}' does not exist")
        print("Structural coverage and MC/DC analysis will be skipped")
    
    orchestrator = ComprehensiveCoverageAnalysisOrchestrator(
        args.source_dir, args.test_dir, args.build_dir, args.output_dir, args.tools_dir
    )
    
    success = orchestrator.run_comprehensive_analysis()
    
    if success:
        print("\n[PASS] Comprehensive coverage analysis completed successfully")
        sys.exit(0)
    else:
        print("\n[FAIL] Comprehensive coverage analysis encountered errors")
        sys.exit(1)

if __name__ == '__main__':
    main()