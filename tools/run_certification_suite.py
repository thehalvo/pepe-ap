#!/usr/bin/env python3
"""
DO-178C Certification Suite Runner
Integrates all certification tools for comprehensive compliance checking
"""

import os
import sys
import json
import argparse
import subprocess
from datetime import datetime
from pathlib import Path

class CertificationSuite:
    def __init__(self):
        self.tools_dir = os.path.dirname(os.path.abspath(__file__))
        self.output_dir = "certification_output"
        self.timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.results = {
            'timestamp': self.timestamp,
            'date': datetime.now().isoformat(),
            'tools_executed': [],
            'summary': {},
            'errors': []
        }
        
    def run_all_tools(self):
        """Run complete certification suite"""
        print(f"\n{'='*60}")
        print(f"DO-178C Certification Suite")
        print(f"Started: {datetime.now()}")
        print(f"{'='*60}\n")
        
        # Create output directory
        output_path = os.path.join(self.output_dir, self.timestamp)
        os.makedirs(output_path, exist_ok=True)
        
        # 1. Generate Configuration Index
        print("\n1. Generating Configuration Index...")
        self.run_configuration_index(output_path)
        
        # 2. Generate Requirements Traceability Matrix
        print("\n2. Generating Requirements Traceability Matrix...")
        self.run_rtm_generator(output_path)
        
        # 3. Run Structural Coverage Analysis
        print("\n3. Running Structural Coverage Analysis...")
        self.run_coverage_analysis(output_path)
        
        # 4. Run MC/DC Analysis
        print("\n4. Running MC/DC Analysis...")
        self.run_mcdc_analysis(output_path)
        
        # 5. Generate Test Procedures
        print("\n5. Generating Formal Test Procedures...")
        self.run_test_procedures(output_path)
        
        # 6. Generate Issue/Anomaly Report
        print("\n6. Generating Issue/Anomaly Report...")
        self.run_issue_report(output_path)
        
        # 7. Generate Certification Dashboard
        print("\n7. Generating Certification Dashboard...")
        self.run_certification_dashboard(output_path)
        
        # Generate final summary
        self.generate_summary_report(output_path)
        
        print(f"\n{'='*60}")
        print(f"Certification Suite Completed")
        print(f"Results saved to: {output_path}")
        print(f"{'='*60}\n")
        
        return self.results
        
    def run_tool(self, tool_name, cmd, output_path):
        """Run a certification tool and capture results"""
        try:
            print(f"  Running: {' '.join(cmd)}")
            proc = subprocess.run(cmd, capture_output=True, text=True)
            
            if proc.returncode == 0:
                self.results['tools_executed'].append({
                    'tool': tool_name,
                    'status': 'success',
                    'output': proc.stdout
                })
                return True
            else:
                self.results['errors'].append({
                    'tool': tool_name,
                    'error': proc.stderr
                })
                return False
                
        except Exception as e:
            self.results['errors'].append({
                'tool': tool_name,
                'error': str(e)
            })
            return False
            
    def run_configuration_index(self, output_path):
        """Run configuration index generator"""
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'configuration_index_generator.py'),
            '--format', 'all',
            '--output', os.path.join(output_path, 'configuration_index')
        ]
        
        if self.run_tool('Configuration Index', cmd, output_path):
            self.results['summary']['configuration_index'] = 'Generated'
            
    def run_rtm_generator(self, output_path):
        """Run RTM generator"""
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'automated_rtm_generator.py'),
            '.',  # Scan current directory
            '--output', os.path.join(output_path, 'rtm'),
            '--format', 'all'
        ]
        
        if self.run_tool('RTM Generator', cmd, output_path):
            # Parse RTM results
            rtm_summary = os.path.join(output_path, 'rtm', f'RTM_Summary_{self.timestamp}.txt')
            if os.path.exists(rtm_summary):
                with open(rtm_summary, 'r') as f:
                    content = f.read()
                    # Extract key metrics
                    import re
                    match = re.search(r'Total Requirements Traced: (\d+)', content)
                    if match:
                        self.results['summary']['requirements_traced'] = int(match.group(1))
                        
    def run_coverage_analysis(self, output_path):
        """Run structural coverage analysis"""
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'structural_coverage_analyzer.py'),
            '--output', os.path.join(output_path, 'structural_coverage.html'),
            '--format', 'html',
            '--components', 'FEP,SPS,FCC,AFD'
        ]
        
        if self.run_tool('Structural Coverage', cmd, output_path):
            self.results['summary']['structural_coverage'] = 'Analyzed'
            
    def run_mcdc_analysis(self, output_path):
        """Run MC/DC analysis"""
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'mcdc_analysis_tool.py'),
            '--dal-a-only',
            '--output', os.path.join(output_path, 'mcdc_coverage.html')
        ]
        
        if self.run_tool('MC/DC Analysis', cmd, output_path):
            self.results['summary']['mcdc_analysis'] = 'Complete'
            
    def run_test_procedures(self, output_path):
        """Generate formal test procedures"""
        test_proc_dir = os.path.join(output_path, 'test_procedures')
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'formal_test_procedures.py'),
            '--examples',
            '--output', test_proc_dir
        ]
        
        if self.run_tool('Test Procedures', cmd, output_path):
            self.results['summary']['test_procedures'] = 'Generated'
            
    def run_issue_report(self, output_path):
        """Generate issue/anomaly report"""
        cmd = [
            sys.executable,
            os.path.join(self.tools_dir, 'certification_issue_reporter.py'),
            '--format', 'all',
            '--output', output_path
        ]
        
        if self.run_tool('Issue Reporter', cmd, output_path):
            self.results['summary']['issue_report'] = 'Generated'
            
    def run_certification_dashboard(self, output_path):
        """Generate certification dashboard"""
        # Create a simple Python script to generate the dashboard
        dashboard_script = f"""
import sys
sys.path.append('{os.path.dirname(self.tools_dir)}')
from src.certification_dashboard import CertificationDashboard

dashboard = CertificationDashboard()
config = {{
    'output_directory': '{output_path}',
    'generate_html': True,
    'generate_json': True
}}
dashboard.initialize(config)
dashboard.generateDashboard()

readiness = dashboard.getCertificationReadiness()
print(f"Certification Readiness: {{readiness:.1f}}%")
"""
        
        script_path = os.path.join(output_path, 'run_dashboard.py')
        with open(script_path, 'w') as f:
            f.write(dashboard_script)
            
        cmd = [sys.executable, script_path]
        
        if self.run_tool('Certification Dashboard', cmd, output_path):
            self.results['summary']['dashboard'] = 'Generated'
            
    def generate_summary_report(self, output_path):
        """Generate final summary report"""
        summary_path = os.path.join(output_path, 'certification_summary.md')
        
        with open(summary_path, 'w') as f:
            f.write("# DO-178C Certification Suite Summary\n\n")
            f.write(f"**Generated:** {self.results['date']}\n\n")
            
            f.write("## Tools Executed\n\n")
            f.write("| Tool | Status |\n")
            f.write("|------|--------|\n")
            
            for tool in self.results['tools_executed']:
                f.write(f"| {tool['tool']} | ✓ Success |\n")
                
            if self.results['errors']:
                f.write("\n## Errors Encountered\n\n")
                for error in self.results['errors']:
                    f.write(f"### {error['tool']}\n")
                    f.write(f"```\n{error['error']}\n```\n\n")
                    
            f.write("\n## Summary Metrics\n\n")
            for key, value in self.results['summary'].items():
                f.write(f"- **{key.replace('_', ' ').title()}:** {value}\n")
                
            f.write("\n## Output Files\n\n")
            f.write("The following certification artifacts were generated:\n\n")
            
            # List all generated files
            for root, dirs, files in os.walk(output_path):
                level = root.replace(output_path, '').count(os.sep)
                indent = ' ' * 2 * level
                folder = os.path.basename(root)
                if folder and folder != self.timestamp:
                    f.write(f"{indent}- **{folder}/**\n")
                    
                sub_indent = ' ' * 2 * (level + 1)
                for file in sorted(files):
                    if not file.startswith('.') and file != 'run_dashboard.py':
                        f.write(f"{sub_indent}- {file}\n")
                        
            f.write("\n## Next Steps\n\n")
            f.write("1. Review all generated reports for compliance issues\n")
            f.write("2. Address any gaps identified in the RTM\n")
            f.write("3. Ensure MC/DC coverage meets DAL A requirements (100%)\n")
            f.write("4. Close any open catastrophic or hazardous issues\n")
            f.write("5. Execute formal test procedures and record results\n")
            f.write("6. Create configuration baseline before submission\n")
            
        # Also save JSON summary
        json_path = os.path.join(output_path, 'certification_results.json')
        with open(json_path, 'w') as f:
            json.dump(self.results, f, indent=2)

def main():
    parser = argparse.ArgumentParser(description='DO-178C Certification Suite Runner')
    parser.add_argument('--output', default='certification_output', 
                       help='Output directory for all reports')
    parser.add_argument('--tools', nargs='+', 
                       help='Run specific tools only')
    parser.add_argument('--config', help='Configuration file (JSON)')
    
    args = parser.parse_args()
    
    suite = CertificationSuite()
    suite.output_dir = args.output
    
    # Load config if provided
    if args.config:
        with open(args.config, 'r') as f:
            config = json.load(f)
            # Apply configuration
            
    # Run suite
    results = suite.run_all_tools()
    
    # Exit with error if any tools failed
    sys.exit(0 if len(results['errors']) == 0 else 1)

if __name__ == '__main__':
    main()