#!/usr/bin/env python3
"""
Live Issue Tracker Integration for DO-178C Certification Compliance

This module provides direct API integration with live issue tracking systems
for real-time issue status verification during certification activities.

Supported Systems:
    Jira (Atlassian Cloud and Server)
    Azure DevOps (Azure Boards)
    GitHub Issues

Key Features:
    Real-time issue synchronization
    DO-178C severity mapping
    Certification blocking issue detection
    Automated compliance verification
    Audit trail generation

Requirements Addressed:
    CR-DEL-04: Issue and Anomaly Log with no open catastrophic or hazardous defects at release
    VR-FEP-06: No open critical anomalies of Category 1 or Category 2 at final release

Usage:
    from live_issue_tracker_integration import JiraClient, GitHubIssuesClient, AzureDevOpsClient

    client = JiraClient(base_url="https://company.atlassian.net", api_token="token", project_key="AP")
    issues = client.fetch_issues()
    blocking = client.get_certification_blocking_issues()
"""

import argparse
import json
import os
import sys
import base64
import urllib.request
import urllib.parse
import urllib.error
import ssl
from pathlib import Path
from typing import Dict, List, Optional, Any, Tuple
from dataclasses import dataclass, field, asdict
from datetime import datetime
from abc import ABC, abstractmethod
from enum import Enum


class IssueTrackerType(Enum):
    """Supported issue tracker types"""
    JIRA = "jira"
    GITHUB = "github"
    AZURE_DEVOPS = "azure_devops"


class IssueSeverity(Enum):
    """DO-178C aligned severity classification"""
    CATASTROPHIC = "CATASTROPHIC"
    HAZARDOUS = "HAZARDOUS"
    MAJOR = "MAJOR"
    MINOR = "MINOR"
    NO_EFFECT = "NO_EFFECT"


class IssueStatus(Enum):
    """Issue lifecycle status"""
    OPEN = "OPEN"
    IN_PROGRESS = "IN_PROGRESS"
    RESOLVED = "RESOLVED"
    VERIFIED = "VERIFIED"
    CLOSED = "CLOSED"
    DEFERRED = "DEFERRED"
    REJECTED = "REJECTED"


@dataclass
class TrackerIssue:
    """Normalized issue record from external tracker"""
    issue_id: str
    external_id: str
    title: str
    description: str
    severity: IssueSeverity
    status: IssueStatus
    category: str
    component: str
    requirement_id: str = ""
    found_date: str = ""
    resolution_date: str = ""
    assigned_to: str = ""
    resolution_description: str = ""
    verification_evidence: str = ""
    root_cause_analysis: str = ""
    dal_impact: str = ""
    affects_certification_artifacts: bool = False
    labels: List[str] = field(default_factory=list)
    custom_fields: Dict[str, Any] = field(default_factory=dict)
    tracker_type: str = ""
    tracker_url: str = ""

    def to_certification_format(self) -> Dict[str, Any]:
        """Convert to certification reporter format"""
        return {
            'issue_id': self.issue_id,
            'title': self.title,
            'description': self.description,
            'severity': self.severity.value,
            'status': self.status.value,
            'category': self.category,
            'component': self.component,
            'requirement_id': self.requirement_id,
            'found_date': self.found_date,
            'resolution_date': self.resolution_date,
            'assigned_to': self.assigned_to,
            'resolution_description': self.resolution_description,
            'verification_evidence': self.verification_evidence,
            'root_cause_analysis': self.root_cause_analysis,
            'dal_impact': self.dal_impact,
            'affects_certification_artifacts': self.affects_certification_artifacts
        }


@dataclass
class SyncStatus:
    """Synchronization status with external tracker"""
    is_connected: bool = False
    last_sync_time: str = ""
    issues_fetched: int = 0
    errors: List[str] = field(default_factory=list)
    open_catastrophic: int = 0
    open_hazardous: int = 0
    certification_ready: bool = False


class IssueTrackerClient(ABC):
    """Abstract base class for issue tracker clients"""

    def __init__(self, base_url: str, api_token: str, project_key: str):
        self.base_url = base_url.rstrip('/')
        self.api_token = api_token
        self.project_key = project_key
        self.sync_status = SyncStatus()
        self._issues_cache: List[TrackerIssue] = []
        self._ssl_context = ssl.create_default_context()

    @abstractmethod
    def test_connection(self) -> Tuple[bool, str]:
        """Test connection to the tracker"""
        pass

    @abstractmethod
    def fetch_issues(self, query_filter: str = "") -> List[TrackerIssue]:
        """Fetch issues from the tracker"""
        pass

    @abstractmethod
    def get_issue(self, issue_id: str) -> Optional[TrackerIssue]:
        """Get a single issue by ID"""
        pass

    @abstractmethod
    def map_external_severity(self, external_severity: str) -> IssueSeverity:
        """Map external severity to DO-178C severity"""
        pass

    @abstractmethod
    def map_external_status(self, external_status: str) -> IssueStatus:
        """Map external status to internal status"""
        pass

    def _make_request(self, url: str, method: str = "GET",
                      data: Optional[bytes] = None,
                      headers: Optional[Dict[str, str]] = None) -> Tuple[bool, str]:
        """Make HTTP request to the tracker API"""
        if headers is None:
            headers = {}

        try:
            req = urllib.request.Request(url, data=data, headers=headers, method=method)
            with urllib.request.urlopen(req, context=self._ssl_context, timeout=30) as response:
                return True, response.read().decode('utf-8')
        except urllib.error.HTTPError as e:
            error_body = e.read().decode('utf-8') if e.fp else str(e)
            return False, f"HTTP {e.code}: {error_body}"
        except urllib.error.URLError as e:
            return False, f"URL Error: {e.reason}"
        except Exception as e:
            return False, f"Request failed: {str(e)}"

    def get_certification_blocking_issues(self) -> List[TrackerIssue]:
        """Get issues that block certification (open catastrophic or hazardous)"""
        if not self._issues_cache:
            self.fetch_issues()

        blocking = []
        for issue in self._issues_cache:
            if issue.severity in [IssueSeverity.CATASTROPHIC, IssueSeverity.HAZARDOUS]:
                if issue.status not in [IssueStatus.CLOSED, IssueStatus.VERIFIED, IssueStatus.REJECTED]:
                    blocking.append(issue)
        return blocking

    def check_certification_readiness(self) -> Tuple[bool, str]:
        """Check if the project is ready for certification"""
        blocking_issues = self.get_certification_blocking_issues()

        self.sync_status.open_catastrophic = sum(
            1 for i in blocking_issues if i.severity == IssueSeverity.CATASTROPHIC
        )
        self.sync_status.open_hazardous = sum(
            1 for i in blocking_issues if i.severity == IssueSeverity.HAZARDOUS
        )

        if not blocking_issues:
            self.sync_status.certification_ready = True
            return True, "No certification blocking issues found. Project is ready for certification."

        self.sync_status.certification_ready = False
        details = [f"Found {len(blocking_issues)} certification blocking issues:"]
        details.append(f"  Catastrophic: {self.sync_status.open_catastrophic}")
        details.append(f"  Hazardous: {self.sync_status.open_hazardous}")
        details.append("")
        details.append("Issues blocking certification:")
        for issue in blocking_issues:
            details.append(f"  [{issue.external_id}] {issue.title} (Severity: {issue.severity.value}, Status: {issue.status.value})")

        return False, "\n".join(details)

    def get_sync_status(self) -> SyncStatus:
        """Get current synchronization status"""
        return self.sync_status

    def export_issues_to_json(self, filepath: str) -> bool:
        """Export fetched issues to JSON file for offline use"""
        try:
            data = {
                'metadata': {
                    'tracker_type': self.__class__.__name__,
                    'project_key': self.project_key,
                    'export_timestamp': datetime.now().isoformat(),
                    'total_issues': len(self._issues_cache)
                },
                'issues': [issue.to_certification_format() for issue in self._issues_cache]
            }
            with open(filepath, 'w') as f:
                json.dump(data, f, indent=2)
            return True
        except Exception as e:
            print(f"Error exporting issues: {e}")
            return False


class JiraClient(IssueTrackerClient):
    """Jira API client for live issue tracking integration"""

    SEVERITY_MAPPING = {
        'blocker': IssueSeverity.CATASTROPHIC,
        'critical': IssueSeverity.CATASTROPHIC,
        'highest': IssueSeverity.HAZARDOUS,
        'high': IssueSeverity.HAZARDOUS,
        'major': IssueSeverity.MAJOR,
        'medium': IssueSeverity.MAJOR,
        'minor': IssueSeverity.MINOR,
        'low': IssueSeverity.MINOR,
        'trivial': IssueSeverity.NO_EFFECT,
        'lowest': IssueSeverity.NO_EFFECT
    }

    STATUS_MAPPING = {
        'open': IssueStatus.OPEN,
        'to do': IssueStatus.OPEN,
        'in progress': IssueStatus.IN_PROGRESS,
        'in review': IssueStatus.IN_PROGRESS,
        'resolved': IssueStatus.RESOLVED,
        'done': IssueStatus.CLOSED,
        'closed': IssueStatus.CLOSED,
        'verified': IssueStatus.VERIFIED,
        'deferred': IssueStatus.DEFERRED,
        'won\'t fix': IssueStatus.REJECTED,
        'rejected': IssueStatus.REJECTED,
        'duplicate': IssueStatus.REJECTED
    }

    def __init__(self, base_url: str, api_token: str, project_key: str,
                 user_email: str = "", custom_field_mappings: Optional[Dict[str, str]] = None):
        super().__init__(base_url, api_token, project_key)
        self.user_email = user_email
        self.custom_field_mappings = custom_field_mappings or {}
        self.tracker_type = IssueTrackerType.JIRA

    def _get_auth_header(self) -> Dict[str, str]:
        """Get authentication header for Jira API"""
        if self.user_email:
            credentials = f"{self.user_email}:{self.api_token}"
            encoded = base64.b64encode(credentials.encode()).decode()
            return {
                'Authorization': f'Basic {encoded}',
                'Content-Type': 'application/json',
                'Accept': 'application/json'
            }
        else:
            return {
                'Authorization': f'Bearer {self.api_token}',
                'Content-Type': 'application/json',
                'Accept': 'application/json'
            }

    def test_connection(self) -> Tuple[bool, str]:
        """Test connection to Jira"""
        url = f"{self.base_url}/rest/api/2/myself"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            self.sync_status.is_connected = True
            try:
                user_data = json.loads(response)
                return True, f"Connected as {user_data.get('displayName', 'Unknown')}"
            except json.JSONDecodeError:
                return True, "Connected successfully"
        else:
            self.sync_status.is_connected = False
            self.sync_status.errors.append(response)
            return False, response

    def fetch_issues(self, query_filter: str = "") -> List[TrackerIssue]:
        """Fetch issues from Jira using JQL"""
        jql = f"project = {self.project_key}"
        if query_filter:
            jql += f" AND {query_filter}"

        encoded_jql = urllib.parse.quote(jql)
        url = f"{self.base_url}/rest/api/2/search?jql={encoded_jql}&maxResults=1000&expand=changelog"

        success, response = self._make_request(url, headers=self._get_auth_header())

        if not success:
            self.sync_status.errors.append(f"Failed to fetch issues: {response}")
            return []

        try:
            data = json.loads(response)
            issues = []

            for jira_issue in data.get('issues', []):
                issue = self._parse_jira_issue(jira_issue)
                if issue:
                    issues.append(issue)

            self._issues_cache = issues
            self.sync_status.last_sync_time = datetime.now().isoformat()
            self.sync_status.issues_fetched = len(issues)
            return issues

        except json.JSONDecodeError as e:
            self.sync_status.errors.append(f"Failed to parse response: {e}")
            return []

    def _parse_jira_issue(self, jira_issue: Dict) -> Optional[TrackerIssue]:
        """Parse Jira issue into TrackerIssue"""
        try:
            fields = jira_issue.get('fields', {})
            key = jira_issue.get('key', '')

            priority_name = fields.get('priority', {}).get('name', 'Medium') if fields.get('priority') else 'Medium'
            status_name = fields.get('status', {}).get('name', 'Open') if fields.get('status') else 'Open'

            component_names = [c.get('name', '') for c in fields.get('components', [])]
            component = component_names[0] if component_names else 'Unknown'

            labels = fields.get('labels', [])

            category = 'SOFTWARE_DEFECT'
            issue_type = fields.get('issuetype', {}).get('name', '') if fields.get('issuetype') else ''
            if 'requirement' in issue_type.lower():
                category = 'REQUIREMENT_DEFECT'
            elif 'test' in issue_type.lower():
                category = 'TEST_DEFECT'
            elif 'documentation' in issue_type.lower() or 'doc' in issue_type.lower():
                category = 'DOCUMENTATION_DEFECT'

            severity = self.map_external_severity(priority_name)

            if 'catastrophic' in labels or 'catastrophic' in str(labels).lower():
                severity = IssueSeverity.CATASTROPHIC
            elif 'hazardous' in labels or 'hazardous' in str(labels).lower():
                severity = IssueSeverity.HAZARDOUS

            custom_fields = {}
            for field_name, jira_field in self.custom_field_mappings.items():
                if jira_field in fields:
                    custom_fields[field_name] = fields[jira_field]

            dal_impact = custom_fields.get('dal_level', '')
            affects_cert = 'certification' in str(labels).lower() or custom_fields.get('affects_certification', False)

            assignee = fields.get('assignee', {})
            assignee_name = assignee.get('displayName', '') if assignee else ''

            resolution = fields.get('resolution', {})
            resolution_desc = resolution.get('description', '') if resolution else ''

            return TrackerIssue(
                issue_id=key,
                external_id=key,
                title=fields.get('summary', ''),
                description=fields.get('description', '') or '',
                severity=severity,
                status=self.map_external_status(status_name),
                category=category,
                component=component,
                requirement_id=custom_fields.get('requirement_id', ''),
                found_date=fields.get('created', ''),
                resolution_date=fields.get('resolutiondate', '') or '',
                assigned_to=assignee_name,
                resolution_description=resolution_desc,
                verification_evidence=custom_fields.get('verification_evidence', ''),
                root_cause_analysis=custom_fields.get('root_cause_analysis', ''),
                dal_impact=dal_impact,
                affects_certification_artifacts=affects_cert,
                labels=labels,
                custom_fields=custom_fields,
                tracker_type='JIRA',
                tracker_url=f"{self.base_url}/browse/{key}"
            )

        except Exception as e:
            print(f"Error parsing Jira issue: {e}")
            return None

    def get_issue(self, issue_id: str) -> Optional[TrackerIssue]:
        """Get a single issue by key"""
        url = f"{self.base_url}/rest/api/2/issue/{issue_id}"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            try:
                jira_issue = json.loads(response)
                return self._parse_jira_issue(jira_issue)
            except json.JSONDecodeError:
                return None
        return None

    def map_external_severity(self, external_severity: str) -> IssueSeverity:
        """Map Jira priority to DO-178C severity"""
        return self.SEVERITY_MAPPING.get(
            external_severity.lower(),
            IssueSeverity.MINOR
        )

    def map_external_status(self, external_status: str) -> IssueStatus:
        """Map Jira status to internal status"""
        return self.STATUS_MAPPING.get(
            external_status.lower(),
            IssueStatus.OPEN
        )

    def get_certification_blocking_jql(self) -> str:
        """Get JQL for certification blocking issues"""
        return (
            f"project = {self.project_key} AND "
            "(priority in (Blocker, Critical, Highest) OR labels in (catastrophic, hazardous, certification-blocker)) AND "
            "status not in (Closed, Resolved, Verified, Done)"
        )


class GitHubIssuesClient(IssueTrackerClient):
    """GitHub Issues API client for live issue tracking integration"""

    LABEL_SEVERITY_MAPPING = {
        'catastrophic': IssueSeverity.CATASTROPHIC,
        'critical': IssueSeverity.CATASTROPHIC,
        'hazardous': IssueSeverity.HAZARDOUS,
        'high': IssueSeverity.HAZARDOUS,
        'major': IssueSeverity.MAJOR,
        'medium': IssueSeverity.MAJOR,
        'minor': IssueSeverity.MINOR,
        'low': IssueSeverity.MINOR,
        'trivial': IssueSeverity.NO_EFFECT,
        'enhancement': IssueSeverity.NO_EFFECT
    }

    def __init__(self, owner: str, repo: str, api_token: str):
        super().__init__("https://api.github.com", api_token, f"{owner}/{repo}")
        self.owner = owner
        self.repo = repo
        self.tracker_type = IssueTrackerType.GITHUB

    def _get_auth_header(self) -> Dict[str, str]:
        """Get authentication header for GitHub API"""
        return {
            'Authorization': f'Bearer {self.api_token}',
            'Accept': 'application/vnd.github.v3+json',
            'X-GitHub-Api-Version': '2022-11-28'
        }

    def test_connection(self) -> Tuple[bool, str]:
        """Test connection to GitHub"""
        url = f"{self.base_url}/repos/{self.owner}/{self.repo}"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            self.sync_status.is_connected = True
            try:
                repo_data = json.loads(response)
                return True, f"Connected to {repo_data.get('full_name', 'Unknown')}"
            except json.JSONDecodeError:
                return True, "Connected successfully"
        else:
            self.sync_status.is_connected = False
            self.sync_status.errors.append(response)
            return False, response

    def fetch_issues(self, query_filter: str = "") -> List[TrackerIssue]:
        """Fetch issues from GitHub"""
        url = f"{self.base_url}/repos/{self.owner}/{self.repo}/issues?state=all&per_page=100"
        if query_filter:
            url += f"&labels={urllib.parse.quote(query_filter)}"

        all_issues = []
        page = 1

        while True:
            page_url = f"{url}&page={page}"
            success, response = self._make_request(page_url, headers=self._get_auth_header())

            if not success:
                self.sync_status.errors.append(f"Failed to fetch issues: {response}")
                break

            try:
                data = json.loads(response)
                if not data:
                    break

                for gh_issue in data:
                    if 'pull_request' in gh_issue:
                        continue

                    issue = self._parse_github_issue(gh_issue)
                    if issue:
                        all_issues.append(issue)

                page += 1
                if len(data) < 100:
                    break

            except json.JSONDecodeError as e:
                self.sync_status.errors.append(f"Failed to parse response: {e}")
                break

        self._issues_cache = all_issues
        self.sync_status.last_sync_time = datetime.now().isoformat()
        self.sync_status.issues_fetched = len(all_issues)
        return all_issues

    def _parse_github_issue(self, gh_issue: Dict) -> Optional[TrackerIssue]:
        """Parse GitHub issue into TrackerIssue"""
        try:
            issue_number = gh_issue.get('number', 0)
            labels = [label.get('name', '') for label in gh_issue.get('labels', [])]

            severity = IssueSeverity.MINOR
            for label in labels:
                label_lower = label.lower()
                if label_lower in self.LABEL_SEVERITY_MAPPING:
                    mapped = self.LABEL_SEVERITY_MAPPING[label_lower]
                    if mapped.value < severity.value or severity == IssueSeverity.MINOR:
                        severity = mapped
                    break

            category = 'SOFTWARE_DEFECT'
            for label in labels:
                label_lower = label.lower()
                if 'bug' in label_lower:
                    category = 'SOFTWARE_DEFECT'
                elif 'requirement' in label_lower:
                    category = 'REQUIREMENT_DEFECT'
                elif 'test' in label_lower:
                    category = 'TEST_DEFECT'
                elif 'documentation' in label_lower or 'docs' in label_lower:
                    category = 'DOCUMENTATION_DEFECT'
                elif 'performance' in label_lower:
                    category = 'PERFORMANCE_ISSUE'

            component = 'Unknown'
            for label in labels:
                if label.startswith('component:'):
                    component = label.replace('component:', '').strip()
                    break

            state = gh_issue.get('state', 'open')
            status = IssueStatus.OPEN if state == 'open' else IssueStatus.CLOSED

            assignee = gh_issue.get('assignee', {})
            assignee_name = assignee.get('login', '') if assignee else ''

            affects_cert = any(
                'certification' in label.lower() or 'cert-blocker' in label.lower()
                for label in labels
            )

            return TrackerIssue(
                issue_id=f"GH-{issue_number}",
                external_id=str(issue_number),
                title=gh_issue.get('title', ''),
                description=gh_issue.get('body', '') or '',
                severity=severity,
                status=status,
                category=category,
                component=component,
                requirement_id='',
                found_date=gh_issue.get('created_at', ''),
                resolution_date=gh_issue.get('closed_at', '') or '',
                assigned_to=assignee_name,
                resolution_description='',
                verification_evidence='',
                root_cause_analysis='',
                dal_impact='',
                affects_certification_artifacts=affects_cert,
                labels=labels,
                custom_fields={},
                tracker_type='GITHUB',
                tracker_url=gh_issue.get('html_url', '')
            )

        except Exception as e:
            print(f"Error parsing GitHub issue: {e}")
            return None

    def get_issue(self, issue_id: str) -> Optional[TrackerIssue]:
        """Get a single issue by number"""
        issue_number = issue_id.replace('GH-', '')
        url = f"{self.base_url}/repos/{self.owner}/{self.repo}/issues/{issue_number}"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            try:
                gh_issue = json.loads(response)
                return self._parse_github_issue(gh_issue)
            except json.JSONDecodeError:
                return None
        return None

    def map_external_severity(self, external_severity: str) -> IssueSeverity:
        """Map GitHub label to DO-178C severity"""
        return self.LABEL_SEVERITY_MAPPING.get(
            external_severity.lower(),
            IssueSeverity.MINOR
        )

    def map_external_status(self, external_status: str) -> IssueStatus:
        """Map GitHub state to internal status"""
        if external_status.lower() == 'open':
            return IssueStatus.OPEN
        return IssueStatus.CLOSED


class AzureDevOpsClient(IssueTrackerClient):
    """Azure DevOps API client for live issue tracking integration"""

    SEVERITY_MAPPING = {
        '1 - critical': IssueSeverity.CATASTROPHIC,
        '2 - high': IssueSeverity.HAZARDOUS,
        '3 - medium': IssueSeverity.MAJOR,
        '4 - low': IssueSeverity.MINOR,
        'critical': IssueSeverity.CATASTROPHIC,
        'high': IssueSeverity.HAZARDOUS,
        'medium': IssueSeverity.MAJOR,
        'low': IssueSeverity.MINOR
    }

    STATE_MAPPING = {
        'new': IssueStatus.OPEN,
        'active': IssueStatus.IN_PROGRESS,
        'resolved': IssueStatus.RESOLVED,
        'closed': IssueStatus.CLOSED,
        'removed': IssueStatus.REJECTED
    }

    def __init__(self, organization: str, project: str, api_token: str):
        base_url = f"https://dev.azure.com/{organization}"
        super().__init__(base_url, api_token, project)
        self.organization = organization
        self.tracker_type = IssueTrackerType.AZURE_DEVOPS

    def _get_auth_header(self) -> Dict[str, str]:
        """Get authentication header for Azure DevOps API"""
        credentials = f":{self.api_token}"
        encoded = base64.b64encode(credentials.encode()).decode()
        return {
            'Authorization': f'Basic {encoded}',
            'Content-Type': 'application/json',
            'Accept': 'application/json'
        }

    def test_connection(self) -> Tuple[bool, str]:
        """Test connection to Azure DevOps"""
        url = f"{self.base_url}/{self.project_key}/_apis/projects/{self.project_key}?api-version=7.0"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            self.sync_status.is_connected = True
            try:
                project_data = json.loads(response)
                return True, f"Connected to {project_data.get('name', 'Unknown')}"
            except json.JSONDecodeError:
                return True, "Connected successfully"
        else:
            self.sync_status.is_connected = False
            self.sync_status.errors.append(response)
            return False, response

    def fetch_issues(self, query_filter: str = "") -> List[TrackerIssue]:
        """Fetch work items from Azure DevOps using WIQL"""
        wiql = {
            'query': f"""
                SELECT [System.Id], [System.Title], [System.State], [System.WorkItemType]
                FROM WorkItems
                WHERE [System.TeamProject] = '{self.project_key}'
                AND [System.WorkItemType] IN ('Bug', 'Issue', 'Task')
            """
        }

        if query_filter:
            wiql['query'] += f" AND {query_filter}"

        url = f"{self.base_url}/{self.project_key}/_apis/wit/wiql?api-version=7.0"
        data = json.dumps(wiql).encode('utf-8')

        success, response = self._make_request(url, method="POST", data=data, headers=self._get_auth_header())

        if not success:
            self.sync_status.errors.append(f"Failed to execute query: {response}")
            return []

        try:
            query_result = json.loads(response)
            work_item_ids = [item['id'] for item in query_result.get('workItems', [])]

            if not work_item_ids:
                self._issues_cache = []
                self.sync_status.last_sync_time = datetime.now().isoformat()
                self.sync_status.issues_fetched = 0
                return []

            ids_param = ','.join(str(id) for id in work_item_ids[:200])
            fields = "System.Id,System.Title,System.Description,System.State,System.Severity,System.AssignedTo,System.CreatedDate,System.ClosedDate,System.WorkItemType,System.Tags"
            details_url = f"{self.base_url}/{self.project_key}/_apis/wit/workitems?ids={ids_param}&fields={fields}&api-version=7.0"

            success, response = self._make_request(details_url, headers=self._get_auth_header())

            if not success:
                self.sync_status.errors.append(f"Failed to fetch work item details: {response}")
                return []

            details_data = json.loads(response)
            issues = []

            for work_item in details_data.get('value', []):
                issue = self._parse_azure_work_item(work_item)
                if issue:
                    issues.append(issue)

            self._issues_cache = issues
            self.sync_status.last_sync_time = datetime.now().isoformat()
            self.sync_status.issues_fetched = len(issues)
            return issues

        except json.JSONDecodeError as e:
            self.sync_status.errors.append(f"Failed to parse response: {e}")
            return []

    def _parse_azure_work_item(self, work_item: Dict) -> Optional[TrackerIssue]:
        """Parse Azure DevOps work item into TrackerIssue"""
        try:
            fields = work_item.get('fields', {})
            item_id = work_item.get('id', 0)

            severity_str = fields.get('Microsoft.VSTS.Common.Severity', '') or fields.get('System.Severity', 'Medium')
            state = fields.get('System.State', 'New')

            tags_str = fields.get('System.Tags', '') or ''
            tags = [t.strip() for t in tags_str.split(';') if t.strip()]

            severity = self.map_external_severity(severity_str)

            for tag in tags:
                tag_lower = tag.lower()
                if 'catastrophic' in tag_lower:
                    severity = IssueSeverity.CATASTROPHIC
                    break
                elif 'hazardous' in tag_lower:
                    severity = IssueSeverity.HAZARDOUS
                    break

            work_item_type = fields.get('System.WorkItemType', 'Bug')
            category = 'SOFTWARE_DEFECT'
            if work_item_type == 'Task':
                category = 'PROCESS_DEFECT'
            elif work_item_type == 'Issue':
                category = 'EXTERNAL_INTERFACE'

            assigned_to = fields.get('System.AssignedTo', {})
            if isinstance(assigned_to, dict):
                assignee_name = assigned_to.get('displayName', '')
            else:
                assignee_name = str(assigned_to) if assigned_to else ''

            affects_cert = any(
                'certification' in tag.lower() or 'cert-blocker' in tag.lower()
                for tag in tags
            )

            return TrackerIssue(
                issue_id=f"ADO-{item_id}",
                external_id=str(item_id),
                title=fields.get('System.Title', ''),
                description=fields.get('System.Description', '') or '',
                severity=severity,
                status=self.map_external_status(state),
                category=category,
                component='Unknown',
                requirement_id='',
                found_date=fields.get('System.CreatedDate', ''),
                resolution_date=fields.get('Microsoft.VSTS.Common.ClosedDate', '') or '',
                assigned_to=assignee_name,
                resolution_description='',
                verification_evidence='',
                root_cause_analysis='',
                dal_impact='',
                affects_certification_artifacts=affects_cert,
                labels=tags,
                custom_fields={},
                tracker_type='AZURE_DEVOPS',
                tracker_url=f"{self.base_url}/{self.project_key}/_workitems/edit/{item_id}"
            )

        except Exception as e:
            print(f"Error parsing Azure DevOps work item: {e}")
            return None

    def get_issue(self, issue_id: str) -> Optional[TrackerIssue]:
        """Get a single work item by ID"""
        item_id = issue_id.replace('ADO-', '')
        url = f"{self.base_url}/{self.project_key}/_apis/wit/workitems/{item_id}?api-version=7.0"
        success, response = self._make_request(url, headers=self._get_auth_header())

        if success:
            try:
                work_item = json.loads(response)
                return self._parse_azure_work_item(work_item)
            except json.JSONDecodeError:
                return None
        return None

    def map_external_severity(self, external_severity: str) -> IssueSeverity:
        """Map Azure DevOps severity to DO-178C severity"""
        return self.SEVERITY_MAPPING.get(
            external_severity.lower(),
            IssueSeverity.MINOR
        )

    def map_external_status(self, external_status: str) -> IssueStatus:
        """Map Azure DevOps state to internal status"""
        return self.STATE_MAPPING.get(
            external_status.lower(),
            IssueStatus.OPEN
        )


class LiveIssueTrackerManager:
    """Manager for coordinating multiple issue tracker integrations"""

    def __init__(self):
        self.clients: Dict[str, IssueTrackerClient] = {}

    def register_client(self, name: str, client: IssueTrackerClient) -> bool:
        """Register an issue tracker client"""
        success, message = client.test_connection()
        if success:
            self.clients[name] = client
            print(f"Registered client '{name}': {message}")
            return True
        else:
            print(f"Failed to register client '{name}': {message}")
            return False

    def fetch_all_issues(self) -> List[TrackerIssue]:
        """Fetch issues from all registered clients"""
        all_issues = []
        for name, client in self.clients.items():
            print(f"Fetching issues from {name}...")
            issues = client.fetch_issues()
            print(f"  Fetched {len(issues)} issues")
            all_issues.extend(issues)
        return all_issues

    def get_all_certification_blocking_issues(self) -> List[TrackerIssue]:
        """Get certification blocking issues from all clients"""
        blocking = []
        for name, client in self.clients.items():
            client_blocking = client.get_certification_blocking_issues()
            blocking.extend(client_blocking)
        return blocking

    def check_overall_certification_readiness(self) -> Tuple[bool, str]:
        """Check certification readiness across all trackers"""
        all_blocking = self.get_all_certification_blocking_issues()

        if not all_blocking:
            return True, "No certification blocking issues found across all trackers."

        by_tracker: Dict[str, List[TrackerIssue]] = {}
        for issue in all_blocking:
            tracker = issue.tracker_type
            if tracker not in by_tracker:
                by_tracker[tracker] = []
            by_tracker[tracker].append(issue)

        details = [f"Found {len(all_blocking)} total certification blocking issues:"]
        for tracker, issues in by_tracker.items():
            details.append(f"\n{tracker}:")
            catastrophic = sum(1 for i in issues if i.severity == IssueSeverity.CATASTROPHIC)
            hazardous = sum(1 for i in issues if i.severity == IssueSeverity.HAZARDOUS)
            details.append(f"  Catastrophic: {catastrophic}, Hazardous: {hazardous}")
            for issue in issues[:5]:
                details.append(f"  [{issue.external_id}] {issue.title}")
            if len(issues) > 5:
                details.append(f"  ... and {len(issues) - 5} more")

        return False, "\n".join(details)

    def export_to_certification_format(self, output_path: str) -> bool:
        """Export all issues to certification format"""
        all_issues = self.fetch_all_issues()

        data = {
            'metadata': {
                'generation_timestamp': datetime.now().isoformat(),
                'trackers': list(self.clients.keys()),
                'total_issues': len(all_issues)
            },
            'issues': [issue.to_certification_format() for issue in all_issues]
        }

        try:
            with open(output_path, 'w') as f:
                json.dump(data, f, indent=2)
            return True
        except Exception as e:
            print(f"Error exporting: {e}")
            return False


def create_client_from_config(config: Dict[str, Any]) -> Optional[IssueTrackerClient]:
    """Create an issue tracker client from configuration"""
    tracker_type = config.get('type', '').lower()

    if tracker_type == 'jira':
        return JiraClient(
            base_url=config.get('base_url', ''),
            api_token=config.get('api_token', ''),
            project_key=config.get('project_key', ''),
            user_email=config.get('user_email', ''),
            custom_field_mappings=config.get('custom_field_mappings', {})
        )
    elif tracker_type == 'github':
        return GitHubIssuesClient(
            owner=config.get('owner', ''),
            repo=config.get('repo', ''),
            api_token=config.get('api_token', '')
        )
    elif tracker_type == 'azure_devops':
        return AzureDevOpsClient(
            organization=config.get('organization', ''),
            project=config.get('project', ''),
            api_token=config.get('api_token', '')
        )
    else:
        print(f"Unknown tracker type: {tracker_type}")
        return None


def main():
    parser = argparse.ArgumentParser(
        description="Live Issue Tracker Integration for DO-178C Certification"
    )

    parser.add_argument(
        "--config",
        required=True,
        help="Path to tracker configuration JSON file"
    )

    parser.add_argument(
        "--output-dir",
        default="issue_reports",
        help="Output directory for reports"
    )

    parser.add_argument(
        "--action",
        choices=["fetch", "check", "export"],
        default="check",
        help="Action to perform: fetch issues, check certification readiness, or export"
    )

    parser.add_argument(
        "--test-connection",
        action="store_true",
        help="Only test connection to configured trackers"
    )

    args = parser.parse_args()

    try:
        with open(args.config, 'r') as f:
            config = json.load(f)
    except Exception as e:
        print(f"Error loading config: {e}")
        return 1

    manager = LiveIssueTrackerManager()

    for tracker_config in config.get('trackers', []):
        name = tracker_config.get('name', tracker_config.get('type', 'unknown'))
        client = create_client_from_config(tracker_config)
        if client:
            manager.register_client(name, client)

    if not manager.clients:
        print("No trackers configured or connected")
        return 1

    if args.test_connection:
        print("\nConnection test complete.")
        return 0

    os.makedirs(args.output_dir, exist_ok=True)

    if args.action == "fetch":
        issues = manager.fetch_all_issues()
        print(f"\nFetched {len(issues)} total issues")

        output_file = os.path.join(args.output_dir, "fetched_issues.json")
        if manager.export_to_certification_format(output_file):
            print(f"Exported to: {output_file}")

    elif args.action == "check":
        ready, details = manager.check_overall_certification_readiness()
        print("\n" + "=" * 60)
        print("CERTIFICATION READINESS CHECK")
        print("=" * 60)
        print(f"\nStatus: {'READY' if ready else 'NOT READY'}")
        print(details)

        report_file = os.path.join(args.output_dir, "certification_readiness.txt")
        with open(report_file, 'w') as f:
            f.write(f"Certification Readiness Report\n")
            f.write(f"Generated: {datetime.now().isoformat()}\n")
            f.write(f"\nStatus: {'READY' if ready else 'NOT READY'}\n\n")
            f.write(details)
        print(f"\nReport saved to: {report_file}")

        return 0 if ready else 1

    elif args.action == "export":
        output_file = os.path.join(args.output_dir, "live_issues_export.json")
        if manager.export_to_certification_format(output_file):
            print(f"Exported to: {output_file}")
        else:
            return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
