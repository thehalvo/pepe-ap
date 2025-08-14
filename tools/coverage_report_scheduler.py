#!/usr/bin/env python3
"""
Automated Coverage Report Scheduler for DO-178C
Schedules and generates structural coverage reports including MC/DC
"""

import os
import sys
import json
import time
import schedule
import smtplib
import subprocess
import argparse
from datetime import datetime
from pathlib import Path
from email.mime.text import MIMEText
from email.mime.multipart import MIMEMultipart
from email.mime.base import MIMEBase
from email import encoders

class CoverageReportScheduler:
    def __init__(self):
        self.config = {
            'enabled': True,
            'interval_hours': 24,
            'coverage_tools': {
                'gcov': 'gcov',
                'llvm_cov': 'llvm-cov',
                'mcdc_analyzer': os.path.join(os.path.dirname(__file__), 'mcdc_analysis_tool.py'),
                'structural_analyzer': os.path.join(os.path.dirname(__file__), 'structural_coverage_analyzer.py')
            },
            'output_directory': 'coverage_reports',
            'archive_directory': 'coverage_archives',
            'email_config': {
                'enabled': False,
                'smtp_server': 'smtp.gmail.com',
                'smtp_port': 587,
                'sender': '',
                'password': '',
                'recipients': []
            },
            'thresholds': {
                'statement': 95.0,
                'branch': 90.0,
                'mcdc': 100.0,  # DAL A requirement
                'function': 95.0
            }
        }
        self.last_report = None
        
    def load_config(self, config_file):
        """Load configuration from JSON file"""
        try:
            with open(config_file, 'r') as f:
                self.config.update(json.load(f))
            print(f"Loaded configuration from {config_file}")
        except Exception as e:
            print(f"Using default configuration: {e}")
            
    def save_config(self, config_file):
        """Save current configuration to file"""
        with open(config_file, 'w') as f:
            json.dump(self.config, f, indent=2)
            
    def run_coverage_analysis(self):
        """Execute all coverage analysis tools"""
        print(f"\n{'='*60}")
        print(f"Starting coverage analysis at {datetime.now()}")
        print(f"{'='*60}\n")
        
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        report_dir = os.path.join(self.config['output_directory'], timestamp)
        os.makedirs(report_dir, exist_ok=True)
        
        results = {
            'timestamp': timestamp,
            'date': datetime.now().isoformat(),
            'success': True,
            'reports': {},
            'metrics': {
                'statement': 0.0,
                'branch': 0.0,
                'mcdc': 0.0,
                'function': 0.0
            },
            'errors': []
        }
        
        # Run structural coverage analyzer
        if self.run_structural_analyzer(report_dir, results):
            print("✓ Structural coverage analysis complete")
        else:
            print("✗ Structural coverage analysis failed")
            results['success'] = False
            
        # Run MC/DC analyzer for DAL A components
        if self.run_mcdc_analyzer(report_dir, results):
            print("✓ MC/DC analysis complete")
        else:
            print("✗ MC/DC analysis failed")
            results['success'] = False
            
        # Generate consolidated report
        self.generate_consolidated_report(report_dir, results)
        
        # Check thresholds
        self.check_coverage_thresholds(results)
        
        # Archive if successful
        if results['success']:
            self.archive_report(report_dir, timestamp)
            
        # Send notifications
        if self.config['email_config']['enabled']:
            self.send_email_notification(results, report_dir)
            
        self.last_report = results
        
        # Save results summary
        summary_path = os.path.join(report_dir, 'coverage_summary.json')
        with open(summary_path, 'w') as f:
            json.dump(results, f, indent=2)
            
        print(f"\n{'='*60}")
        print(f"Coverage analysis completed at {datetime.now()}")
        print(f"Reports saved to: {report_dir}")
        print(f"{'='*60}\n")
        
        return results
        
    def run_structural_analyzer(self, report_dir, results):
        """Run the structural coverage analyzer tool"""
        try:
            cmd = [
                sys.executable,
                self.config['coverage_tools']['structural_analyzer'],
                '--input', '.',
                '--output', os.path.join(report_dir, 'structural_coverage.html'),
                '--format', 'html',
                '--components', 'FEP,SPS,FCC,AFD'
            ]
            
            print(f"Running: {' '.join(cmd)}")
            proc = subprocess.run(cmd, capture_output=True, text=True)
            
            if proc.returncode == 0:
                # Parse output for metrics
                output_lines = proc.stdout.split('\n')
                for line in output_lines:
                    if 'Statement coverage:' in line:
                        results['metrics']['statement'] = float(line.split(':')[1].strip().rstrip('%'))
                    elif 'Branch coverage:' in line:
                        results['metrics']['branch'] = float(line.split(':')[1].strip().rstrip('%'))
                    elif 'Function coverage:' in line:
                        results['metrics']['function'] = float(line.split(':')[1].strip().rstrip('%'))
                        
                results['reports']['structural'] = 'structural_coverage.html'
                return True
            else:
                results['errors'].append(f"Structural analyzer error: {proc.stderr}")
                return False
                
        except Exception as e:
            results['errors'].append(f"Structural analyzer exception: {str(e)}")
            return False
            
    def run_mcdc_analyzer(self, report_dir, results):
        """Run the MC/DC analyzer for DAL A components"""
        try:
            cmd = [
                sys.executable,
                self.config['coverage_tools']['mcdc_analyzer'],
                '--dal-a-only',
                '--output', os.path.join(report_dir, 'mcdc_coverage.html')
            ]
            
            print(f"Running: {' '.join(cmd)}")
            proc = subprocess.run(cmd, capture_output=True, text=True)
            
            if proc.returncode == 0:
                # Parse MC/DC coverage
                output_lines = proc.stdout.split('\n')
                for line in output_lines:
                    if 'Overall MC/DC coverage:' in line:
                        results['metrics']['mcdc'] = float(line.split(':')[1].strip().rstrip('%'))
                        
                results['reports']['mcdc'] = 'mcdc_coverage.html'
                return True
            else:
                results['errors'].append(f"MC/DC analyzer error: {proc.stderr}")
                return False
                
        except Exception as e:
            results['errors'].append(f"MC/DC analyzer exception: {str(e)}")
            return False
            
    def generate_consolidated_report(self, report_dir, results):
        """Generate a consolidated coverage report"""
        report_path = os.path.join(report_dir, 'consolidated_coverage_report.html')
        
        with open(report_path, 'w') as f:
            f.write(f"""<!DOCTYPE html>
<html>
<head>
    <title>DO-178C Coverage Report - {results['timestamp']}</title>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 20px; }}
        .header {{ background-color: #2c3e50; color: white; padding: 20px; text-align: center; }}
        .metric {{ 
            display: inline-block; 
            margin: 10px; 
            padding: 20px; 
            border: 1px solid #ddd; 
            border-radius: 5px;
            min-width: 200px;
            text-align: center;
        }}
        .metric-title {{ font-weight: bold; margin-bottom: 10px; }}
        .metric-value {{ font-size: 36px; font-weight: bold; }}
        .pass {{ color: #28a745; }}
        .fail {{ color: #dc3545; }}
        .warning {{ color: #ffc107; }}
        .section {{ margin: 20px 0; padding: 20px; background-color: #f8f9fa; border-radius: 5px; }}
        table {{ border-collapse: collapse; width: 100%; margin-top: 10px; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #366092; color: white; }}
    </style>
</head>
<body>
    <div class="header">
        <h1>DO-178C Structural Coverage Report</h1>
        <p>Generated: {results['date']}</p>
    </div>
    
    <div class="section">
        <h2>Coverage Metrics Summary</h2>
        
        <div class="metric">
            <div class="metric-title">Statement Coverage</div>
            <div class="metric-value {self.get_metric_class(results['metrics']['statement'], self.config['thresholds']['statement'])}">
                {results['metrics']['statement']:.1f}%
            </div>
        </div>
        
        <div class="metric">
            <div class="metric-title">Branch Coverage</div>
            <div class="metric-value {self.get_metric_class(results['metrics']['branch'], self.config['thresholds']['branch'])}">
                {results['metrics']['branch']:.1f}%
            </div>
        </div>
        
        <div class="metric">
            <div class="metric-title">MC/DC Coverage</div>
            <div class="metric-value {self.get_metric_class(results['metrics']['mcdc'], self.config['thresholds']['mcdc'])}">
                {results['metrics']['mcdc']:.1f}%
            </div>
        </div>
        
        <div class="metric">
            <div class="metric-title">Function Coverage</div>
            <div class="metric-value {self.get_metric_class(results['metrics']['function'], self.config['thresholds']['function'])}">
                {results['metrics']['function']:.1f}%
            </div>
        </div>
    </div>
    
    <div class="section">
        <h2>DO-178C Compliance Status</h2>
        <table>
            <tr>
                <th>Requirement</th>
                <th>Threshold</th>
                <th>Actual</th>
                <th>Status</th>
            </tr>
            <tr>
                <td>DAL A MC/DC Coverage</td>
                <td>100%</td>
                <td>{results['metrics']['mcdc']:.1f}%</td>
                <td class="{self.get_metric_class(results['metrics']['mcdc'], 100.0)}">
                    {'PASS' if results['metrics']['mcdc'] >= 100.0 else 'FAIL'}
                </td>
            </tr>
            <tr>
                <td>Statement Coverage</td>
                <td>{self.config['thresholds']['statement']}%</td>
                <td>{results['metrics']['statement']:.1f}%</td>
                <td class="{self.get_metric_class(results['metrics']['statement'], self.config['thresholds']['statement'])}">
                    {'PASS' if results['metrics']['statement'] >= self.config['thresholds']['statement'] else 'FAIL'}
                </td>
            </tr>
            <tr>
                <td>Branch Coverage</td>
                <td>{self.config['thresholds']['branch']}%</td>
                <td>{results['metrics']['branch']:.1f}%</td>
                <td class="{self.get_metric_class(results['metrics']['branch'], self.config['thresholds']['branch'])}">
                    {'PASS' if results['metrics']['branch'] >= self.config['thresholds']['branch'] else 'FAIL'}
                </td>
            </tr>
        </table>
    </div>
    
    <div class="section">
        <h2>Generated Reports</h2>
        <ul>
""")
            
            for report_type, filename in results['reports'].items():
                f.write(f'            <li><a href="{filename}">{report_type.title()} Coverage Report</a></li>\n')
                
            f.write("""        </ul>
    </div>
    
    <div class="section">
        <h2>Analysis Details</h2>
        <p><strong>Analysis Duration:</strong> {duration} seconds</p>
        <p><strong>Tools Used:</strong></p>
        <ul>
            <li>Structural Coverage Analyzer (Statement, Branch, Function)</li>
            <li>MC/DC Analysis Tool (Modified Condition/Decision Coverage)</li>
            <li>GCOV/LLVM Coverage Data Collection</li>
        </ul>
    </div>
""".format(duration=0))  # In real implementation, calculate actual duration
            
            if results['errors']:
                f.write("""
    <div class="section" style="background-color: #f8d7da;">
        <h2>Errors Encountered</h2>
        <ul>
""")
                for error in results['errors']:
                    f.write(f'            <li>{error}</li>\n')
                f.write("""        </ul>
    </div>
""")
            
            f.write("""
</body>
</html>
""")
        
        results['reports']['consolidated'] = 'consolidated_coverage_report.html'
        
    def get_metric_class(self, value, threshold):
        """Get CSS class based on metric value vs threshold"""
        if value >= threshold:
            return 'pass'
        elif value >= threshold * 0.9:  # Within 10% of threshold
            return 'warning'
        else:
            return 'fail'
            
    def check_coverage_thresholds(self, results):
        """Check if coverage meets DO-178C thresholds"""
        failures = []
        
        for metric, value in results['metrics'].items():
            threshold = self.config['thresholds'].get(metric, 0)
            if value < threshold:
                failures.append(f"{metric.title()} coverage {value:.1f}% is below threshold {threshold}%")
                
        if failures:
            print("\n⚠️  Coverage Threshold Violations:")
            for failure in failures:
                print(f"   - {failure}")
                
        return len(failures) == 0
        
    def archive_report(self, report_dir, timestamp):
        """Archive the coverage report"""
        archive_dir = self.config['archive_directory']
        os.makedirs(archive_dir, exist_ok=True)
        
        # Create a zip archive
        archive_name = f"coverage_report_{timestamp}.zip"
        archive_path = os.path.join(archive_dir, archive_name)
        
        import zipfile
        with zipfile.ZipFile(archive_path, 'w', zipfile.ZIP_DEFLATED) as zipf:
            for root, dirs, files in os.walk(report_dir):
                for file in files:
                    file_path = os.path.join(root, file)
                    arcname = os.path.relpath(file_path, report_dir)
                    zipf.write(file_path, arcname)
                    
        print(f"Report archived to: {archive_path}")
        
    def send_email_notification(self, results, report_dir):
        """Send email notification with coverage results"""
        if not self.config['email_config']['enabled']:
            return
            
        try:
            msg = MIMEMultipart()
            msg['From'] = self.config['email_config']['sender']
            msg['To'] = ', '.join(self.config['email_config']['recipients'])
            msg['Subject'] = f"DO-178C Coverage Report - {results['timestamp']}"
            
            # Create email body
            body = f"""DO-178C Coverage Report Generated

Date: {results['date']}

Coverage Metrics:
- Statement Coverage: {results['metrics']['statement']:.1f}%
- Branch Coverage: {results['metrics']['branch']:.1f}%
- MC/DC Coverage: {results['metrics']['mcdc']:.1f}%
- Function Coverage: {results['metrics']['function']:.1f}%

Compliance Status: {'PASS' if results['success'] else 'FAIL'}

"""
            
            if results['errors']:
                body += "Errors:\n"
                for error in results['errors']:
                    body += f"- {error}\n"
                    
            msg.attach(MIMEText(body, 'plain'))
            
            # Attach consolidated report
            report_path = os.path.join(report_dir, 'consolidated_coverage_report.html')
            if os.path.exists(report_path):
                with open(report_path, 'rb') as f:
                    part = MIMEBase('application', 'octet-stream')
                    part.set_payload(f.read())
                    encoders.encode_base64(part)
                    part.add_header('Content-Disposition', f'attachment; filename="coverage_report_{results["timestamp"]}.html"')
                    msg.attach(part)
                    
            # Send email
            server = smtplib.SMTP(self.config['email_config']['smtp_server'], 
                                 self.config['email_config']['smtp_port'])
            server.starttls()
            server.login(self.config['email_config']['sender'], 
                        self.config['email_config']['password'])
            server.send_message(msg)
            server.quit()
            
            print("Email notification sent successfully")
            
        except Exception as e:
            print(f"Failed to send email: {e}")
            
    def start_scheduler(self):
        """Start the automated scheduler"""
        if not self.config['enabled']:
            print("Scheduler is disabled in configuration")
            return
            
        # Schedule the job
        schedule.every(self.config['interval_hours']).hours.do(self.run_coverage_analysis)
        
        print(f"Coverage report scheduler started")
        print(f"Reports will be generated every {self.config['interval_hours']} hours")
        print(f"Next run: {schedule.next_run()}")
        print("Press Ctrl+C to stop\n")
        
        # Run immediately
        self.run_coverage_analysis()
        
        # Keep running
        try:
            while True:
                schedule.run_pending()
                time.sleep(60)  # Check every minute
        except KeyboardInterrupt:
            print("\nScheduler stopped")
            
    def run_once(self):
        """Run coverage analysis once without scheduling"""
        return self.run_coverage_analysis()

def main():
    parser = argparse.ArgumentParser(description='DO-178C Coverage Report Scheduler')
    parser.add_argument('--config', help='Configuration JSON file')
    parser.add_argument('--once', action='store_true', help='Run once without scheduling')
    parser.add_argument('--output', default='coverage_reports', help='Output directory')
    parser.add_argument('--email', nargs='+', help='Email recipients')
    parser.add_argument('--interval', type=int, default=24, help='Schedule interval in hours')
    
    args = parser.parse_args()
    
    scheduler = CoverageReportScheduler()
    
    # Load config if provided
    if args.config:
        scheduler.load_config(args.config)
    else:
        # Create default config file
        scheduler.save_config('coverage_scheduler_config.json')
        print("Created default configuration file: coverage_scheduler_config.json")
        
    # Override with command line args
    if args.output:
        scheduler.config['output_directory'] = args.output
    if args.email:
        scheduler.config['email_config']['recipients'] = args.email
    if args.interval:
        scheduler.config['interval_hours'] = args.interval
        
    # Run
    if args.once:
        results = scheduler.run_once()
        sys.exit(0 if results['success'] else 1)
    else:
        scheduler.start_scheduler()

if __name__ == '__main__':
    main()