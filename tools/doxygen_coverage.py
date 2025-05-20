#!/usr/bin/env python3
"""
Documentation Coverage Analysis Tool for Autopilot System.

This script analyzes the Doxygen XML output to generate reports on documentation
coverage, especially focusing on certification-related documentation.

Usage:
    python doxygen_coverage.py [--xml-dir DIR] [--output FILE]

Options:
    --xml-dir DIR      Doxygen XML output directory [default: ../build/docs/xml]
    --output FILE      Output report file [default: doc_coverage_report.html]
"""

import os
import sys
import xml.etree.ElementTree as ET
import argparse
from collections import defaultdict, Counter

class DocumentationAnalyzer:
    """Analyzes the Doxygen XML output for documentation coverage metrics."""
    
    def __init__(self, xml_dir):
        self.xml_dir = xml_dir
        self.classes = []
        self.functions = []
        self.requirements = []
        self.certification_items = []
        self.dal_assignments = defaultdict(list)
        self.performance_requirements = []
        self.safety_requirements = []
        self.test_cases = []
        
    def analyze(self):
        """Analyze all XML files in the directory."""
        print(f"Analyzing Doxygen XML in: {self.xml_dir}")
        
        index_path = os.path.join(self.xml_dir, 'index.xml')
        if not os.path.exists(index_path):
            sys.exit(f"Error: Doxygen index file not found at {index_path}")
            
        # Parse the index file
        index_tree = ET.parse(index_path)
        index_root = index_tree.getroot()
        
        # Process all compound elements (classes, files, etc.)
        for compound in index_root.findall(".//compound"):
            compound_kind = compound.get('kind')
            compound_refid = compound.get('refid')
            
            if compound_kind in ['class', 'struct', 'namespace', 'file']:
                compound_file = os.path.join(self.xml_dir, f"{compound_refid}.xml")
                if os.path.exists(compound_file):
                    self._process_compound_file(compound_file, compound_kind)
        
        # Process special documentation
        self._process_special_docs()
        
        print(f"Analysis complete. Found:")
        print(f"  {len(self.classes)} classes/structs")
        print(f"  {len(self.functions)} functions/methods")
        print(f"  {len(self.requirements)} requirements")
        print(f"  {len(self.certification_items)} certification items")
        print(f"  {len(self.performance_requirements)} performance requirements")
        print(f"  {len(self.safety_requirements)} safety requirements")
        print(f"  {len(self.test_cases)} test cases")
                
    def _process_compound_file(self, file_path, kind):
        """Process a single compound XML file."""
        try:
            tree = ET.parse(file_path)
            root = tree.getroot()
            
            compound_name = root.find('.//compoundname').text
            
            # Process class/struct
            if kind in ['class', 'struct']:
                documented = self._has_documentation(root)
                brief = root.find('.//briefdescription/para')
                brief_text = brief.text if brief is not None and brief.text else ""
                
                self.classes.append({
                    'name': compound_name,
                    'documented': documented,
                    'brief': brief_text,
                    'file': file_path,
                    'dal': self._get_dal(root)
                })
                
                # Process methods
                for member in root.findall(".//memberdef[@kind='function']"):
                    self._process_function(member, compound_name)
            
            # Process file for global functions and special documentation
            elif kind == 'file':
                for member in root.findall(".//memberdef[@kind='function']"):
                    self._process_function(member, "")
                    
                # Check for requirements and certification items
                self._extract_special_commands(root)
                
        except Exception as e:
            print(f"Error processing {file_path}: {str(e)}")
    
    def _process_function(self, member, class_name):
        """Process a function/method XML element."""
        name = member.find('name').text
        if class_name:
            full_name = f"{class_name}::{name}"
        else:
            full_name = name
            
        documented = self._has_documentation(member)
        brief = member.find('briefdescription/para')
        brief_text = brief.text if brief is not None and brief.text else ""
        
        params_documented = True
        for param in member.findall('.//param'):
            param_name = param.find('declname')
            if param_name is not None:
                param_name = param_name.text
                # Check if this parameter is documented
                param_doc = member.find(f'.//parameterlist/parameteritem/parameternamelist/parametername[text()="{param_name}"]')
                if param_doc is None:
                    params_documented = False
                    break
        
        return_documented = True
        if member.find('type').text != 'void':
            if member.find('.//simplesect[@kind="return"]') is None:
                return_documented = False
        
        self.functions.append({
            'name': full_name,
            'documented': documented,
            'brief': brief_text,
            'params_documented': params_documented,
            'return_documented': return_documented,
            'class_name': class_name
        })
    
    def _has_documentation(self, element):
        """Check if an element has substantial documentation."""
        brief = element.find('briefdescription/para')
        detailed = element.find('detaileddescription/para')
        
        has_brief = brief is not None and brief.text and len(brief.text.strip()) > 0
        has_detailed = detailed is not None and (
            (detailed.text and len(detailed.text.strip()) > 0) or 
            len(detailed.findall('.//*')) > 0
        )
        
        return has_brief or has_detailed
    
    def _extract_special_commands(self, root):
        """Extract special documentation commands from an element."""
        # Find all xreflists (where our custom commands are stored)
        for xreflist in root.findall(".//xrefsect"):
            xreftitle = xreflist.find('xreftitle')
            if xreftitle is None:
                continue
                
            title = xreftitle.text.lower()
            description = xreflist.find('.//xrefdescription/para')
            desc_text = description.text if description is not None and description.text else ""
            
            if title == 'requirement':
                self.requirements.append({
                    'id': desc_text.split()[0] if desc_text else "UNKNOWN",
                    'description': ' '.join(desc_text.split()[1:]) if desc_text else ""
                })
            elif title == 'certification':
                self.certification_items.append({
                    'id': desc_text.split()[0] if desc_text else "UNKNOWN",
                    'description': ' '.join(desc_text.split()[1:]) if desc_text else ""
                })
            elif title == 'dal':
                if desc_text:
                    dal_level = desc_text.split()[0]
                    compound_name = root.find('.//compoundname')
                    if compound_name is not None:
                        self.dal_assignments[dal_level].append(compound_name.text)
            elif title == 'performance':
                self.performance_requirements.append({
                    'id': desc_text.split()[0] if desc_text else "UNKNOWN",
                    'description': ' '.join(desc_text.split()[1:]) if desc_text else ""
                })
            elif title == 'safety':
                self.safety_requirements.append({
                    'id': desc_text.split()[0] if desc_text else "UNKNOWN",
                    'description': ' '.join(desc_text.split()[1:]) if desc_text else ""
                })
            elif title == 'test':
                self.test_cases.append({
                    'id': desc_text.split()[0] if desc_text else "UNKNOWN",
                    'description': ' '.join(desc_text.split()[1:]) if desc_text else ""
                })
    
    def _get_dal(self, element):
        """Get the Design Assurance Level (DAL) for an element."""
        for xreflist in element.findall(".//xrefsect"):
            xreftitle = xreflist.find('xreftitle')
            if xreftitle is not None and xreftitle.text.lower() == 'dal':
                description = xreflist.find('.//xrefdescription/para')
                if description is not None and description.text:
                    return description.text
        return "Unknown"
    
    def _process_special_docs(self):
        """Process special documentation files for documentation groups."""
        # Look for special doc files
        for filename in os.listdir(self.xml_dir):
            if filename.startswith('group__'):
                group_path = os.path.join(self.xml_dir, filename)
                tree = ET.parse(group_path)
                root = tree.getroot()
                
                # Extract information from the group
                self._extract_special_commands(root)

    def generate_report(self, output_file):
        """Generate HTML report with documentation coverage statistics."""
        # Calculate statistics
        class_doc_rate = sum(1 for c in self.classes if c['documented']) / len(self.classes) if self.classes else 0
        func_doc_rate = sum(1 for f in self.functions if f['documented']) / len(self.functions) if self.functions else 0
        param_doc_rate = sum(1 for f in self.functions if f['params_documented']) / len(self.functions) if self.functions else 0
        return_doc_rate = sum(1 for f in self.functions if f['return_documented']) / len(self.functions) if self.functions else 0
        
        # Create HTML report
        html = f"""<!DOCTYPE html>
<html>
<head>
    <title>Autopilot System Documentation Coverage Report</title>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 20px; }}
        h1, h2, h3 {{ color: #333366; }}
        table {{ border-collapse: collapse; width: 100%; margin-bottom: 20px; }}
        th, td {{ border: 1px solid #dddddd; text-align: left; padding: 8px; }}
        th {{ background-color: #f2f2f2; }}
        tr:nth-child(even) {{ background-color: #f9f9f9; }}
        .good {{ color: green; }}
        .fair {{ color: orange; }}
        .poor {{ color: red; }}
        .progress-bar {{ 
            background-color: #f0f0f0; 
            border-radius: 13px; 
            padding: 3px; 
            width: 300px;
        }}
        .progress {{ 
            background-color: #4CAF50; 
            width: 0%; 
            height: 20px; 
            border-radius: 10px; 
            text-align: center;
            color: white;
            line-height: 20px;
        }}
        .summary {{ background-color: #f0f8ff; padding: 10px; border-left: 5px solid #333366; }}
    </style>
</head>
<body>
    <h1>Autopilot System Documentation Coverage Report</h1>
    <div class="summary">
        <p>Generated on: {import datetime; datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</p>
        <p>This report provides metrics on documentation coverage for the Autopilot System, with focus on certification requirements.</p>
    </div>
    
    <h2>Documentation Coverage Summary</h2>
    <table>
        <tr>
            <th>Metric</th>
            <th>Percentage</th>
            <th>Raw</th>
            <th>Visual</th>
        </tr>
        <tr>
            <td>Class Documentation</td>
            <td>{class_doc_rate*100:.2f}%</td>
            <td>{sum(1 for c in self.classes if c['documented'])}/{len(self.classes)}</td>
            <td>
                <div class="progress-bar">
                    <div class="progress" style="width: {class_doc_rate*100}%;">{class_doc_rate*100:.0f}%</div>
                </div>
            </td>
        </tr>
        <tr>
            <td>Function Documentation</td>
            <td>{func_doc_rate*100:.2f}%</td>
            <td>{sum(1 for f in self.functions if f['documented'])}/{len(self.functions)}</td>
            <td>
                <div class="progress-bar">
                    <div class="progress" style="width: {func_doc_rate*100}%;">{func_doc_rate*100:.0f}%</div>
                </div>
            </td>
        </tr>
        <tr>
            <td>Parameter Documentation</td>
            <td>{param_doc_rate*100:.2f}%</td>
            <td>{sum(1 for f in self.functions if f['params_documented'])}/{len(self.functions)}</td>
            <td>
                <div class="progress-bar">
                    <div class="progress" style="width: {param_doc_rate*100}%;">{param_doc_rate*100:.0f}%</div>
                </div>
            </td>
        </tr>
        <tr>
            <td>Return Value Documentation</td>
            <td>{return_doc_rate*100:.2f}%</td>
            <td>{sum(1 for f in self.functions if f['return_documented'])}/{len(self.functions)}</td>
            <td>
                <div class="progress-bar">
                    <div class="progress" style="width: {return_doc_rate*100}%;">{return_doc_rate*100:.0f}%</div>
                </div>
            </td>
        </tr>
    </table>
    
    <h2>Design Assurance Level (DAL) Distribution</h2>
    <table>
        <tr>
            <th>DAL Level</th>
            <th>Count</th>
            <th>Components</th>
        </tr>
        {self._generate_dal_table_rows()}
    </table>
    
    <h2>Requirements Coverage</h2>
    <table>
        <tr>
            <th>Category</th>
            <th>Count</th>
        </tr>
        <tr>
            <td>Functional Requirements</td>
            <td>{len(self.requirements)}</td>
        </tr>
        <tr>
            <td>Performance Requirements</td>
            <td>{len(self.performance_requirements)}</td>
        </tr>
        <tr>
            <td>Safety Requirements</td>
            <td>{len(self.safety_requirements)}</td>
        </tr>
        <tr>
            <td>Certification Items</td>
            <td>{len(self.certification_items)}</td>
        </tr>
        <tr>
            <td>Test Cases</td>
            <td>{len(self.test_cases)}</td>
        </tr>
    </table>
    
    <h2>Undocumented Classes</h2>
    <table>
        <tr>
            <th>Class Name</th>
            <th>DAL</th>
        </tr>
        {self._generate_undocumented_class_rows()}
    </table>
    
    <h2>Undocumented Functions</h2>
    <table>
        <tr>
            <th>Function Name</th>
            <th>Class</th>
        </tr>
        {self._generate_undocumented_function_rows()}
    </table>
    
    <h2>Requirements List</h2>
    <table>
        <tr>
            <th>ID</th>
            <th>Description</th>
        </tr>
        {self._generate_requirements_rows()}
    </table>
    
    <h2>Certification Items List</h2>
    <table>
        <tr>
            <th>ID</th>
            <th>Description</th>
        </tr>
        {self._generate_certification_rows()}
    </table>
</body>
</html>
"""
        
        with open(output_file, 'w') as f:
            f.write(html)
        
        print(f"Report generated: {output_file}")
    
    def _generate_dal_table_rows(self):
        """Generate HTML table rows for DAL distribution."""
        rows = ""
        for dal, components in self.dal_assignments.items():
            rows += f"<tr><td>{dal}</td><td>{len(components)}</td><td>{', '.join(components)}</td></tr>\n"
        return rows
    
    def _generate_undocumented_class_rows(self):
        """Generate HTML table rows for undocumented classes."""
        rows = ""
        for c in self.classes:
            if not c['documented']:
                rows += f"<tr><td>{c['name']}</td><td>{c['dal']}</td></tr>\n"
        return rows
    
    def _generate_undocumented_function_rows(self):
        """Generate HTML table rows for undocumented functions."""
        rows = ""
        for f in self.functions:
            if not f['documented']:
                rows += f"<tr><td>{f['name']}</td><td>{f['class_name']}</td></tr>\n"
        return rows
    
    def _generate_requirements_rows(self):
        """Generate HTML table rows for requirements."""
        rows = ""
        for req in self.requirements:
            rows += f"<tr><td>{req['id']}</td><td>{req['description']}</td></tr>\n"
        return rows
    
    def _generate_certification_rows(self):
        """Generate HTML table rows for certification items."""
        rows = ""
        for cert in self.certification_items:
            rows += f"<tr><td>{cert['id']}</td><td>{cert['description']}</td></tr>\n"
        return rows

def main():
    """Main function."""
    parser = argparse.ArgumentParser(description='Documentation Coverage Analysis Tool')
    parser.add_argument('--xml-dir', default='../build/docs/xml', 
                        help='Doxygen XML output directory')
    parser.add_argument('--output', default='doc_coverage_report.html',
                        help='Output report file')
    
    args = parser.parse_args()
    
    analyzer = DocumentationAnalyzer(args.xml_dir)
    analyzer.analyze()
    analyzer.generate_report(args.output)

if __name__ == '__main__':
    main()