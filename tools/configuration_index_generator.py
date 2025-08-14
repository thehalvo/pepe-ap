#!/usr/bin/env python3
"""
DO-178C Configuration Index Generator
Manages configuration items and version control integration
"""

import os
import json
import hashlib
import subprocess
import argparse
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET
import git

class ConfigurationIndexGenerator:
    def __init__(self, repo_path='.'):
        self.repo_path = repo_path
        self.repo = None
        self.items = {}
        self.baselines = {}
        
        try:
            self.repo = git.Repo(repo_path)
        except:
            print(f"Warning: {repo_path} is not a git repository")
            
    def scan_configuration_items(self):
        """Scan repository for configuration items"""
        print("Scanning for configuration items...")
        
        # Source code files
        self._scan_source_files()
        
        # Documentation
        self._scan_documents()
        
        # Test data
        self._scan_test_data()
        
        # Build scripts and tools
        self._scan_build_tools()
        
        # Requirements and design documents
        self._scan_requirements()
        
        print(f"Found {len(self.items)} configuration items")
        
    def _scan_source_files(self):
        """Scan source code files"""
        source_extensions = ['.cpp', '.h', '.hpp', '.c', '.cc']
        
        for root, dirs, files in os.walk(self.repo_path):
            # Skip non-controlled directories
            if any(skip in root for skip in ['.git', 'build', 'third_party', '__pycache__']):
                continue
                
            for file in files:
                if any(file.endswith(ext) for ext in source_extensions):
                    self._add_configuration_item(os.path.join(root, file), 'source')
                    
    def _scan_documents(self):
        """Scan documentation files"""
        doc_extensions = ['.md', '.txt', '.pdf', '.docx']
        doc_patterns = ['README', 'DESIGN', 'REQUIREMENTS', 'TEST']
        
        for root, dirs, files in os.walk(self.repo_path):
            if '.git' in root:
                continue
                
            for file in files:
                if any(file.endswith(ext) for ext in doc_extensions):
                    if any(pattern in file.upper() for pattern in doc_patterns):
                        self._add_configuration_item(os.path.join(root, file), 'document')
                        
    def _scan_test_data(self):
        """Scan test data and procedures"""
        test_dirs = ['test', 'tests', 'test_data', 'test_procedures']
        
        for test_dir in test_dirs:
            test_path = os.path.join(self.repo_path, test_dir)
            if os.path.exists(test_path):
                for root, dirs, files in os.walk(test_path):
                    for file in files:
                        self._add_configuration_item(os.path.join(root, file), 'test_data')
                        
    def _scan_build_tools(self):
        """Scan build and configuration files"""
        build_files = ['CMakeLists.txt', 'Makefile', '.gitlab-ci.yml', '.github/workflows',
                      'setup.py', 'requirements.txt', 'package.json']
        
        for pattern in build_files:
            for path in Path(self.repo_path).rglob(pattern):
                if path.is_file():
                    self._add_configuration_item(str(path), 'tool')
                    
    def _scan_requirements(self):
        """Scan requirements and traceability files"""
        req_patterns = ['*requirement*', '*traceability*', '*RTM*']
        
        for pattern in req_patterns:
            for path in Path(self.repo_path).rglob(pattern):
                if path.is_file() and '.git' not in str(path):
                    self._add_configuration_item(str(path), 'requirement')
                    
    def _add_configuration_item(self, file_path, item_type):
        """Add a configuration item"""
        rel_path = os.path.relpath(file_path, self.repo_path)
        
        # Generate unique ID
        item_id = f"CI-{item_type.upper()}-{len(self.items):04d}"
        
        # Get file info
        stat = os.stat(file_path)
        
        # Calculate hash
        file_hash = self._calculate_file_hash(file_path)
        
        # Get version info from git
        version, last_commit = self._get_git_info(rel_path)
        
        item = {
            'id': item_id,
            'name': os.path.basename(file_path),
            'path': rel_path,
            'type': item_type,
            'version': version,
            'hash': file_hash,
            'size': stat.st_size,
            'modified': datetime.fromtimestamp(stat.st_mtime).isoformat(),
            'last_commit': last_commit,
            'status': 'controlled',
            'dal_level': self._determine_dal_level(rel_path),
            'dependencies': self._find_dependencies(file_path, item_type)
        }
        
        self.items[item_id] = item
        
    def _calculate_file_hash(self, file_path):
        """Calculate SHA256 hash of file"""
        sha256_hash = hashlib.sha256()
        try:
            with open(file_path, "rb") as f:
                for byte_block in iter(lambda: f.read(4096), b""):
                    sha256_hash.update(byte_block)
            return sha256_hash.hexdigest()
        except:
            return "ERROR"
            
    def _get_git_info(self, rel_path):
        """Get version and last commit info from git"""
        if not self.repo:
            return "unversioned", "N/A"
            
        try:
            # Get last commit for this file
            commits = list(self.repo.iter_commits(paths=rel_path, max_count=1))
            if commits:
                commit = commits[0]
                version = str(commit)[:8]
                last_commit = {
                    'hash': str(commit),
                    'author': str(commit.author),
                    'date': datetime.fromtimestamp(commit.committed_date).isoformat(),
                    'message': commit.message.strip()
                }
                return version, last_commit
        except:
            pass
            
        return "unversioned", "N/A"
        
    def _determine_dal_level(self, file_path):
        """Determine DAL level based on component"""
        dal_a_patterns = ['flight_envelope_protection', 'stall_protection', 
                         'flight_control', 'autopilot', 'fep', 'sps', 'fcc', 'afd']
        dal_b_patterns = ['sensor', 'navigation', 'fms']
        
        file_lower = file_path.lower()
        
        if any(pattern in file_lower for pattern in dal_a_patterns):
            return 'A'
        elif any(pattern in file_lower for pattern in dal_b_patterns):
            return 'B'
        else:
            return 'C'
            
    def _find_dependencies(self, file_path, item_type):
        """Find dependencies for a configuration item"""
        dependencies = []
        
        if item_type == 'source' and file_path.endswith(('.cpp', '.c', '.cc')):
            # Find header dependencies
            try:
                with open(file_path, 'r') as f:
                    content = f.read()
                    
                import re
                includes = re.findall(r'#include\s*[<"]([^>"]+)[>"]', content)
                dependencies.extend(includes)
            except:
                pass
                
        return dependencies
        
    def create_baseline(self, baseline_name, description=""):
        """Create a configuration baseline"""
        if not self.repo:
            print("Error: Not a git repository")
            return
            
        # Create git tag
        tag_name = f"baseline-{baseline_name}"
        
        try:
            # Create annotated tag
            self.repo.create_tag(tag_name, message=f"DO-178C Baseline: {description}")
            
            # Record baseline
            self.baselines[baseline_name] = {
                'name': baseline_name,
                'description': description,
                'date': datetime.now().isoformat(),
                'tag': tag_name,
                'commit': str(self.repo.head.commit),
                'items': len(self.items),
                'configuration_items': list(self.items.keys())
            }
            
            print(f"Created baseline: {baseline_name}")
            
        except Exception as e:
            print(f"Error creating baseline: {e}")
            
    def generate_configuration_index(self, output_path):
        """Generate configuration index document"""
        with open(output_path, 'w') as f:
            f.write("# DO-178C Configuration Index\n\n")
            f.write(f"Generated: {datetime.now().isoformat()}\n")
            f.write(f"Repository: {os.path.abspath(self.repo_path)}\n")
            
            if self.repo:
                f.write(f"Current Branch: {self.repo.active_branch}\n")
                f.write(f"Current Commit: {self.repo.head.commit}\n")
                
            f.write(f"\nTotal Configuration Items: {len(self.items)}\n\n")
            
            # Summary by type
            f.write("## Configuration Item Summary\n\n")
            f.write("| Type | Count | DAL A | DAL B | DAL C |\n")
            f.write("|------|-------|-------|-------|-------|\n")
            
            type_counts = {}
            dal_counts = {}
            
            for item in self.items.values():
                item_type = item['type']
                dal = item['dal_level']
                
                if item_type not in type_counts:
                    type_counts[item_type] = {'total': 0, 'A': 0, 'B': 0, 'C': 0}
                    
                type_counts[item_type]['total'] += 1
                type_counts[item_type][dal] += 1
                
            for item_type, counts in sorted(type_counts.items()):
                f.write(f"| {item_type.title()} | {counts['total']} | "
                       f"{counts['A']} | {counts['B']} | {counts['C']} |\n")
                
            # Detailed configuration items
            f.write("\n## Configuration Items\n\n")
            
            # Group by type
            for item_type in ['source', 'document', 'requirement', 'test_data', 'tool']:
                items_of_type = [item for item in self.items.values() if item['type'] == item_type]
                
                if items_of_type:
                    f.write(f"\n### {item_type.title()} Files\n\n")
                    f.write("| ID | Name | Path | Version | DAL | Hash |\n")
                    f.write("|---|---|---|---|---|---|\n")
                    
                    for item in sorted(items_of_type, key=lambda x: x['path']):
                        f.write(f"| {item['id']} | {item['name']} | {item['path']} | "
                               f"{item['version']} | {item['dal_level']} | "
                               f"{item['hash'][:8]}... |\n")
                               
            # Baselines
            if self.baselines:
                f.write("\n## Configuration Baselines\n\n")
                f.write("| Baseline | Date | Tag | Commit | Items |\n")
                f.write("|----------|------|-----|--------|-------|\n")
                
                for baseline in self.baselines.values():
                    f.write(f"| {baseline['name']} | {baseline['date']} | "
                           f"{baseline['tag']} | {baseline['commit'][:8]} | "
                           f"{baseline['items']} |\n")
                           
            # Dependencies
            f.write("\n## Dependencies\n\n")
            items_with_deps = [(id, item) for id, item in self.items.items() 
                              if item['dependencies']]
                              
            if items_with_deps:
                for item_id, item in sorted(items_with_deps, key=lambda x: x[1]['path']):
                    f.write(f"**{item['path']}**\n")
                    for dep in item['dependencies']:
                        f.write(f"  - {dep}\n")
                    f.write("\n")
                    
        print(f"Configuration index saved to: {output_path}")
        
    def generate_xml_index(self, output_path):
        """Generate configuration index in XML format"""
        root = ET.Element("ConfigurationIndex")
        root.set("generated", datetime.now().isoformat())
        root.set("standard", "DO-178C")
        
        # Repository info
        repo_elem = ET.SubElement(root, "Repository")
        repo_elem.set("path", os.path.abspath(self.repo_path))
        if self.repo:
            repo_elem.set("branch", str(self.repo.active_branch))
            repo_elem.set("commit", str(self.repo.head.commit))
            
        # Configuration items
        items_elem = ET.SubElement(root, "ConfigurationItems")
        items_elem.set("count", str(len(self.items)))
        
        for item in self.items.values():
            item_elem = ET.SubElement(items_elem, "Item")
            item_elem.set("id", item['id'])
            item_elem.set("type", item['type'])
            item_elem.set("dal", item['dal_level'])
            
            ET.SubElement(item_elem, "Name").text = item['name']
            ET.SubElement(item_elem, "Path").text = item['path']
            ET.SubElement(item_elem, "Version").text = item['version']
            ET.SubElement(item_elem, "Hash").text = item['hash']
            ET.SubElement(item_elem, "Modified").text = item['modified']
            ET.SubElement(item_elem, "Status").text = item['status']
            
            if item['dependencies']:
                deps_elem = ET.SubElement(item_elem, "Dependencies")
                for dep in item['dependencies']:
                    ET.SubElement(deps_elem, "Dependency").text = dep
                    
        # Baselines
        if self.baselines:
            baselines_elem = ET.SubElement(root, "Baselines")
            for baseline in self.baselines.values():
                baseline_elem = ET.SubElement(baselines_elem, "Baseline")
                baseline_elem.set("name", baseline['name'])
                baseline_elem.set("date", baseline['date'])
                baseline_elem.set("tag", baseline['tag'])
                baseline_elem.set("commit", baseline['commit'])
                
                if baseline.get('description'):
                    ET.SubElement(baseline_elem, "Description").text = baseline['description']
                    
        # Pretty print
        import xml.dom.minidom as minidom
        xml_str = minidom.parseString(ET.tostring(root)).toprettyxml(indent="  ")
        
        with open(output_path, 'w') as f:
            f.write(xml_str)
            
        print(f"XML configuration index saved to: {output_path}")
        
    def generate_json_index(self, output_path):
        """Generate configuration index in JSON format"""
        index = {
            'standard': 'DO-178C',
            'generated': datetime.now().isoformat(),
            'repository': {
                'path': os.path.abspath(self.repo_path),
                'branch': str(self.repo.active_branch) if self.repo else None,
                'commit': str(self.repo.head.commit) if self.repo else None
            },
            'summary': {
                'total_items': len(self.items),
                'by_type': {},
                'by_dal': {'A': 0, 'B': 0, 'C': 0}
            },
            'configuration_items': list(self.items.values()),
            'baselines': list(self.baselines.values())
        }
        
        # Calculate summaries
        for item in self.items.values():
            item_type = item['type']
            dal = item['dal_level']
            
            if item_type not in index['summary']['by_type']:
                index['summary']['by_type'][item_type] = 0
            index['summary']['by_type'][item_type] += 1
            index['summary']['by_dal'][dal] += 1
            
        with open(output_path, 'w') as f:
            json.dump(index, f, indent=2)
            
        print(f"JSON configuration index saved to: {output_path}")
        
    def verify_configuration(self):
        """Verify configuration integrity"""
        print("\nVerifying configuration integrity...")
        
        issues = []
        
        # Check for missing files
        for item_id, item in self.items.items():
            file_path = os.path.join(self.repo_path, item['path'])
            if not os.path.exists(file_path):
                issues.append(f"Missing file: {item['path']} (ID: {item_id})")
                continue
                
            # Verify hash
            current_hash = self._calculate_file_hash(file_path)
            if current_hash != item['hash']:
                issues.append(f"Hash mismatch: {item['path']} (ID: {item_id})")
                
        # Check for uncontrolled files
        for root, dirs, files in os.walk(self.repo_path):
            if '.git' in root:
                continue
                
            for file in files:
                rel_path = os.path.relpath(os.path.join(root, file), self.repo_path)
                
                # Check if file should be controlled
                if self._should_be_controlled(rel_path):
                    # Check if it's in our items
                    found = any(item['path'] == rel_path for item in self.items.values())
                    if not found:
                        issues.append(f"Uncontrolled file: {rel_path}")
                        
        if issues:
            print(f"\nConfiguration issues found: {len(issues)}")
            for issue in issues[:10]:  # Show first 10
                print(f"  - {issue}")
            if len(issues) > 10:
                print(f"  ... and {len(issues) - 10} more")
        else:
            print("Configuration verified successfully!")
            
        return len(issues) == 0
        
    def _should_be_controlled(self, file_path):
        """Determine if a file should be under configuration control"""
        # Skip certain patterns
        skip_patterns = ['__pycache__', '.pyc', '.o', '.so', '.exe', 
                        '.log', '.tmp', '.cache', 'build/', '.git/']
        
        return not any(pattern in file_path for pattern in skip_patterns)

def main():
    parser = argparse.ArgumentParser(description='DO-178C Configuration Index Generator')
    parser.add_argument('--repo', default='.', help='Repository path')
    parser.add_argument('--output', default='configuration_index.md', 
                       help='Output file path')
    parser.add_argument('--format', choices=['md', 'xml', 'json', 'all'], 
                       default='md', help='Output format')
    parser.add_argument('--baseline', help='Create baseline with given name')
    parser.add_argument('--verify', action='store_true', 
                       help='Verify configuration integrity')
    
    args = parser.parse_args()
    
    generator = ConfigurationIndexGenerator(args.repo)
    
    # Scan for configuration items
    generator.scan_configuration_items()
    
    # Create baseline if requested
    if args.baseline:
        generator.create_baseline(args.baseline, 
                                 f"DO-178C baseline created on {datetime.now()}")
        
    # Generate output
    if args.format == 'all':
        base_name = os.path.splitext(args.output)[0]
        generator.generate_configuration_index(f"{base_name}.md")
        generator.generate_xml_index(f"{base_name}.xml")
        generator.generate_json_index(f"{base_name}.json")
    elif args.format == 'xml':
        generator.generate_xml_index(args.output)
    elif args.format == 'json':
        generator.generate_json_index(args.output)
    else:
        generator.generate_configuration_index(args.output)
        
    # Verify if requested
    if args.verify:
        generator.verify_configuration()

if __name__ == '__main__':
    main()