#!/usr/bin/env python3
"""
Automated Requirements Traceability Matrix Generator
Scans codebase for AP_REQUIREMENT_TRACE annotations and generates RTM
DO-178C compliant traceability analysis
"""

import os
import re
import json
import csv
import argparse
from datetime import datetime
from pathlib import Path
from collections import defaultdict
import openpyxl
from openpyxl.styles import Font, PatternFill, Alignment

class AutomatedRTMGenerator:
    def __init__(self):
        self.traces = []
        self.requirements_db = {}
        self.component_mapping = {
            'flight_envelope_protection': ('FEP', 'A'),
            'stall_protection': ('SPS', 'A'),
            'flight_control': ('FCC', 'A'),
            'autopilot': ('AFD', 'A'),
            'sensor': ('SENSOR', 'B'),
            'navigation': ('NAV', 'B'),
            'fms': ('FMS', 'B')
        }
        
    def scan_codebase(self, root_path):
        """Scan all source files for requirement traces"""
        self.traces = []
        
        for root, dirs, files in os.walk(root_path):
            # Skip build and third-party directories
            if any(skip in root for skip in ['/build/', '/third_party/', '/.git/']):
                continue
                
            for file in files:
                if file.endswith(('.cpp', '.h', '.hpp')):
                    file_path = os.path.join(root, file)
                    self.parse_source_file(file_path)
                    
        print(f"Found {len(self.traces)} requirement traces in {root_path}")
        
    def parse_source_file(self, file_path):
        """Extract requirement traces from a source file"""
        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                lines = f.readlines()
                
            for line_num, line in enumerate(lines, 1):
                # Look for AP_REQUIREMENT_TRACE pattern
                match = re.search(r'AP_REQUIREMENT_TRACE:\s*([A-Z0-9-]+)', line)
                if match:
                    req_id = match.group(1)
                    
                    # Determine component and DAL level
                    component, dal_level = self.get_component_info(file_path)
                    
                    # Extract context (function/class name)
                    context = self.extract_context(lines, line_num - 1)
                    
                    trace = {
                        'requirement_id': req_id,
                        'file_path': os.path.relpath(file_path),
                        'line_number': line_num,
                        'component': component,
                        'dal_level': dal_level,
                        'context': context,
                        'code_snippet': line.strip()
                    }
                    
                    self.traces.append(trace)
                    
        except Exception as e:
            print(f"Error parsing {file_path}: {e}")
            
    def get_component_info(self, file_path):
        """Determine component and DAL level from file path"""
        for pattern, (component, dal) in self.component_mapping.items():
            if pattern in file_path.lower():
                return component, dal
        return 'MISC', 'C'
        
    def extract_context(self, lines, trace_line):
        """Extract function or class name context"""
        # Search backwards for function or class definition
        for i in range(trace_line, max(0, trace_line - 20), -1):
            line = lines[i]
            
            # Look for class definition
            class_match = re.search(r'class\s+(\w+)', line)
            if class_match:
                return f"class {class_match.group(1)}"
                
            # Look for function definition
            func_match = re.search(r'(\w+)\s*\([^)]*\)\s*(const)?\s*{?$', line)
            if func_match and func_match.group(1) not in ['if', 'while', 'for', 'switch']:
                return f"function {func_match.group(1)}"
                
        return "global scope"
        
    def load_requirements_database(self, db_path):
        """Load requirements from database file"""
        try:
            with open(db_path, 'r') as f:
                self.requirements_db = json.load(f)
            print(f"Loaded {len(self.requirements_db)} requirements from database")
        except Exception as e:
            print(f"Error loading requirements database: {e}")
            
    def generate_rtm_excel(self, output_path):
        """Generate RTM in Excel format"""
        wb = openpyxl.Workbook()
        ws = wb.active
        ws.title = "Requirements Traceability Matrix"
        
        # Header style
        header_font = Font(bold=True, color="FFFFFF")
        header_fill = PatternFill(start_color="366092", end_color="366092", fill_type="solid")
        
        # Write headers
        headers = ["Requirement ID", "Description", "Component", "DAL Level", 
                   "File", "Line", "Context", "Verification Status"]
        for col, header in enumerate(headers, 1):
            cell = ws.cell(row=1, column=col, value=header)
            cell.font = header_font
            cell.fill = header_fill
            cell.alignment = Alignment(horizontal="center")
            
        # Group traces by requirement
        req_traces = defaultdict(list)
        for trace in self.traces:
            req_traces[trace['requirement_id']].append(trace)
            
        # Write data
        row = 2
        for req_id in sorted(req_traces.keys()):
            traces = req_traces[req_id]
            req_desc = self.requirements_db.get(req_id, {}).get('description', 'N/A')
            
            for trace in traces:
                ws.cell(row=row, column=1, value=req_id)
                ws.cell(row=row, column=2, value=req_desc)
                ws.cell(row=row, column=3, value=trace['component'])
                ws.cell(row=row, column=4, value=trace['dal_level'])
                ws.cell(row=row, column=5, value=trace['file_path'])
                ws.cell(row=row, column=6, value=trace['line_number'])
                ws.cell(row=row, column=7, value=trace['context'])
                ws.cell(row=row, column=8, value="Traced")
                
                # Color code by DAL level
                if trace['dal_level'] == 'A':
                    fill = PatternFill(start_color="FFE6E6", end_color="FFE6E6", fill_type="solid")
                elif trace['dal_level'] == 'B':
                    fill = PatternFill(start_color="FFF0E6", end_color="FFF0E6", fill_type="solid")
                else:
                    fill = PatternFill(start_color="E6F3FF", end_color="E6F3FF", fill_type="solid")
                    
                for col in range(1, 9):
                    ws.cell(row=row, column=col).fill = fill
                    
                row += 1
                
        # Add summary sheet
        summary_ws = wb.create_sheet("Summary")
        summary_ws.append(["Metric", "Value"])
        summary_ws.append(["Total Requirements", len(req_traces)])
        summary_ws.append(["Total Trace Points", len(self.traces)])
        summary_ws.append(["DAL A Components", sum(1 for t in self.traces if t['dal_level'] == 'A')])
        summary_ws.append(["DAL B Components", sum(1 for t in self.traces if t['dal_level'] == 'B')])
        summary_ws.append(["Coverage Percentage", f"{(len(req_traces) / len(self.requirements_db) * 100):.1f}%" if self.requirements_db else "N/A"])
        
        # Auto-fit columns
        for ws in wb.worksheets:
            for column in ws.columns:
                max_length = 0
                column_letter = column[0].column_letter
                for cell in column:
                    try:
                        if len(str(cell.value)) > max_length:
                            max_length = len(str(cell.value))
                    except:
                        pass
                adjusted_width = min(max_length + 2, 50)
                ws.column_dimensions[column_letter].width = adjusted_width
                
        wb.save(output_path)
        print(f"Excel RTM saved to {output_path}")
        
    def generate_rtm_html(self, output_path):
        """Generate RTM in HTML format"""
        html = """<!DOCTYPE html>
<html>
<head>
    <title>Requirements Traceability Matrix</title>
    <style>
        body { font-family: Arial, sans-serif; margin: 20px; }
        h1 { color: #2c3e50; }
        table { border-collapse: collapse; width: 100%; margin-top: 20px; }
        th { background-color: #366092; color: white; padding: 10px; text-align: left; }
        td { border: 1px solid #ddd; padding: 8px; }
        tr:nth-child(even) { background-color: #f2f2f2; }
        .dal-a { background-color: #ffe6e6; }
        .dal-b { background-color: #fff0e6; }
        .dal-c { background-color: #e6f3ff; }
        .summary { background-color: #f8f9fa; padding: 20px; margin: 20px 0; border-radius: 5px; }
        .untraced { color: #dc3545; font-weight: bold; }
    </style>
</head>
<body>
    <h1>DO-178C Requirements Traceability Matrix</h1>
    <div class="summary">
        <h2>Summary</h2>
        <p>Generated: """ + datetime.now().strftime("%Y-%m-%d %H:%M:%S") + """</p>
        <p>Total Requirements Traced: """ + str(len(set(t['requirement_id'] for t in self.traces))) + """</p>
        <p>Total Trace Points: """ + str(len(self.traces)) + """</p>
    </div>
    
    <h2>Requirement Traces</h2>
    <table>
        <tr>
            <th>Requirement ID</th>
            <th>Component</th>
            <th>DAL</th>
            <th>File</th>
            <th>Line</th>
            <th>Context</th>
        </tr>
"""
        
        # Sort traces by requirement ID
        sorted_traces = sorted(self.traces, key=lambda x: x['requirement_id'])
        
        for trace in sorted_traces:
            dal_class = f"dal-{trace['dal_level'].lower()}"
            html += f"""
        <tr class="{dal_class}">
            <td>{trace['requirement_id']}</td>
            <td>{trace['component']}</td>
            <td>{trace['dal_level']}</td>
            <td>{trace['file_path']}</td>
            <td>{trace['line_number']}</td>
            <td>{trace['context']}</td>
        </tr>
"""
        
        html += """
    </table>
    
    <h2>Untraced Requirements</h2>
"""
        
        if self.requirements_db:
            untraced = self.find_untraced_requirements()
            if untraced:
                html += "<ul>"
                for req in untraced:
                    html += f'<li class="untraced">{req}</li>'
                html += "</ul>"
            else:
                html += "<p>All requirements have traceability!</p>"
                
        html += """
</body>
</html>
"""
        
        with open(output_path, 'w') as f:
            f.write(html)
            
        print(f"HTML RTM saved to {output_path}")
        
    def generate_rtm_csv(self, output_path):
        """Generate RTM in CSV format"""
        with open(output_path, 'w', newline='') as f:
            writer = csv.writer(f)
            
            # Write header
            writer.writerow(['Requirement ID', 'Component', 'DAL Level', 
                           'File Path', 'Line Number', 'Context'])
            
            # Write traces
            for trace in sorted(self.traces, key=lambda x: x['requirement_id']):
                writer.writerow([
                    trace['requirement_id'],
                    trace['component'],
                    trace['dal_level'],
                    trace['file_path'],
                    trace['line_number'],
                    trace['context']
                ])
                
        print(f"CSV RTM saved to {output_path}")
        
    def find_untraced_requirements(self):
        """Find requirements without any traces"""
        if not self.requirements_db:
            return []
            
        traced_reqs = set(t['requirement_id'] for t in self.traces)
        all_reqs = set(self.requirements_db.keys())
        
        return sorted(all_reqs - traced_reqs)
        
    def find_orphaned_traces(self):
        """Find traces pointing to non-existent requirements"""
        if not self.requirements_db:
            return []
            
        traced_reqs = set(t['requirement_id'] for t in self.traces)
        all_reqs = set(self.requirements_db.keys())
        
        return sorted(traced_reqs - all_reqs)
        
    def generate_all_formats(self, output_dir):
        """Generate RTM in all supported formats"""
        os.makedirs(output_dir, exist_ok=True)
        
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        
        self.generate_rtm_csv(os.path.join(output_dir, f"RTM_{timestamp}.csv"))
        self.generate_rtm_html(os.path.join(output_dir, f"RTM_{timestamp}.html"))
        self.generate_rtm_excel(os.path.join(output_dir, f"RTM_{timestamp}.xlsx"))
        
        # Generate summary report
        summary_path = os.path.join(output_dir, f"RTM_Summary_{timestamp}.txt")
        with open(summary_path, 'w') as f:
            f.write("Requirements Traceability Matrix Summary\n")
            f.write("=" * 40 + "\n\n")
            f.write(f"Generated: {datetime.now()}\n")
            f.write(f"Total Requirements Traced: {len(set(t['requirement_id'] for t in self.traces))}\n")
            f.write(f"Total Trace Points: {len(self.traces)}\n\n")
            
            # Component breakdown
            f.write("Component Breakdown:\n")
            component_counts = defaultdict(int)
            for trace in self.traces:
                component_counts[trace['component']] += 1
                
            for component, count in sorted(component_counts.items()):
                f.write(f"  {component}: {count} traces\n")
                
            # DAL breakdown
            f.write("\nDAL Level Breakdown:\n")
            dal_counts = defaultdict(int)
            for trace in self.traces:
                dal_counts[trace['dal_level']] += 1
                
            for dal, count in sorted(dal_counts.items()):
                f.write(f"  DAL {dal}: {count} traces\n")
                
            # Untraced requirements
            if self.requirements_db:
                untraced = self.find_untraced_requirements()
                f.write(f"\nUntraced Requirements: {len(untraced)}\n")
                if untraced:
                    for req in untraced[:10]:  # Show first 10
                        f.write(f"  - {req}\n")
                    if len(untraced) > 10:
                        f.write(f"  ... and {len(untraced) - 10} more\n")
                        
        print(f"Summary saved to {summary_path}")

def main():
    parser = argparse.ArgumentParser(description='Automated RTM Generator for DO-178C')
    parser.add_argument('root_path', help='Root directory to scan for traces')
    parser.add_argument('-o', '--output', default='rtm_output', help='Output directory')
    parser.add_argument('-d', '--database', help='Requirements database JSON file')
    parser.add_argument('-f', '--format', choices=['csv', 'html', 'excel', 'all'], 
                       default='all', help='Output format')
    
    args = parser.parse_args()
    
    generator = AutomatedRTMGenerator()
    
    # Load requirements database if provided
    if args.database:
        generator.load_requirements_database(args.database)
        
    # Scan codebase
    generator.scan_codebase(args.root_path)
    
    # Generate output
    if args.format == 'all':
        generator.generate_all_formats(args.output)
    elif args.format == 'csv':
        generator.generate_rtm_csv(os.path.join(args.output, "RTM.csv"))
    elif args.format == 'html':
        generator.generate_rtm_html(os.path.join(args.output, "RTM.html"))
    elif args.format == 'excel':
        generator.generate_rtm_excel(os.path.join(args.output, "RTM.xlsx"))
        
    # Report results
    print(f"\nRTM Generation Complete:")
    print(f"  Requirements Traced: {len(set(t['requirement_id'] for t in generator.traces))}")
    print(f"  Total Trace Points: {len(generator.traces)}")
    
    if generator.requirements_db:
        untraced = generator.find_untraced_requirements()
        orphaned = generator.find_orphaned_traces()
        
        if untraced:
            print(f"  WARNING: {len(untraced)} requirements have no traces")
        if orphaned:
            print(f"  WARNING: {len(orphaned)} traces point to non-existent requirements")

if __name__ == '__main__':
    main()