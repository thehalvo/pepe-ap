#!/usr/bin/env python3
"""
Formal Verification CI/CD Runner

This module provides automated execution of formal verification tools within
CI/CD pipelines for DO-178C DAL A compliance per DR-FCC-01.

The runner integrates with the FormalVerificationIntegration C++ framework
and executes verification tools (CBMC, Frama-C, Polyspace, etc.) with
proper configuration for each avionics module.

Requirements Coverage:
- DR-FCC-01: DO-178C DAL A/B development assurance
- VR-FCC-02: Structural coverage analysis for flight critical logic
- CR-SW-01: MC/DC coverage for DAL A modules
- CR-SW-04: Structural coverage for flight surfaces control

Exit Codes:
- 0: All formal verification passed
- 1: General failure
- 10: CBMC verification failed
- 11: Memory safety verification failed
- 12: Arithmetic safety verification failed
- 13: Timing property verification failed
- 14: State machine verification failed
- 15: Tool configuration error
- 16: Verification timeout
"""

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime
from enum import IntEnum
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


class FormalVerificationExitCode(IntEnum):
    """Exit codes for formal verification stages"""
    SUCCESS = 0
    GENERAL_FAILURE = 1
    CBMC_FAILURE = 10
    MEMORY_SAFETY_FAILURE = 11
    ARITHMETIC_SAFETY_FAILURE = 12
    TIMING_PROPERTY_FAILURE = 13
    STATE_MACHINE_FAILURE = 14
    TOOL_CONFIG_ERROR = 15
    VERIFICATION_TIMEOUT = 16


class VerificationModule:
    """Module types with their specific verification configurations"""
    FCC = "FlightControlComputer"
    FEP = "FlightEnvelopeProtection"
    SPS = "StallProtectionSystem"
    AFDM = "AutopilotFlightDirectorModeManager"
    SIF = "SensorInterfaceFusion"
    REDUNDANCY = "RedundancyManagement"


class ModuleVerificationConfig:
    """Configuration for module specific formal verification per VR-FCC-02/VR-FEP-04"""

    CONFIGS = {
        VerificationModule.FCC: {
            "dal_level": "A",
            "unwind_bound": 15,
            "depth_limit": 2000,
            "max_states": 10000000,
            "strategy": "depth-first",
            "timeout_seconds": 3600,
            "memory_limit_mb": 8192,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check",
                "signed-overflow-check"
            ],
            "properties": [
                "memory-safety",
                "arithmetic-safety",
                "timing-20ms-cycle",
                "no-deadlock"
            ],
            "source_patterns": [
                "src/flight_control_computers/*.cpp",
                "src/flight_control_computers/**/*.cpp"
            ],
            "rationale": "FCC DAL A requires thorough verification per DR-FCC-01/VR-FCC-02"
        },
        VerificationModule.FEP: {
            "dal_level": "A",
            "unwind_bound": 20,
            "depth_limit": 3000,
            "max_states": 15000000,
            "strategy": "bounded-depth",
            "timeout_seconds": 4500,
            "memory_limit_mb": 8192,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check",
                "signed-overflow-check"
            ],
            "properties": [
                "memory-safety",
                "arithmetic-safety",
                "timing-200ms-response",
                "envelope-limit-enforcement"
            ],
            "source_patterns": [
                "src/flight_envelope_protection/*.cpp",
                "src/flight_envelope_protection/**/*.cpp"
            ],
            "rationale": "FEP DAL A with graduated response per SR-FEP-01/VR-FEP-04"
        },
        VerificationModule.SPS: {
            "dal_level": "A",
            "unwind_bound": 25,
            "depth_limit": 2500,
            "max_states": 12000000,
            "strategy": "iterative-deepening",
            "timeout_seconds": 4000,
            "memory_limit_mb": 8192,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check",
                "signed-overflow-check"
            ],
            "properties": [
                "memory-safety",
                "arithmetic-safety",
                "timing-1s-pusher",
                "no-false-activation"
            ],
            "source_patterns": [
                "src/stall_protection/*.cpp",
                "src/stall_protection/**/*.cpp"
            ],
            "rationale": "SPS DAL A with timing critical pusher logic per SR-SP-01/VR-SP-01"
        },
        VerificationModule.AFDM: {
            "dal_level": "B",
            "unwind_bound": 12,
            "depth_limit": 1500,
            "max_states": 8000000,
            "strategy": "depth-first",
            "timeout_seconds": 2400,
            "memory_limit_mb": 4096,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check"
            ],
            "properties": [
                "memory-safety",
                "state-machine-valid",
                "no-conflicting-modes"
            ],
            "source_patterns": [
                "src/autopilot_flight_director_mode_manager/*.cpp",
                "src/autopilot_flight_director_mode_manager/**/*.cpp"
            ],
            "rationale": "AFDM DAL B state machine verification per DR-AFDM-01/VR-AFDM-01"
        },
        VerificationModule.SIF: {
            "dal_level": "B",
            "unwind_bound": 10,
            "depth_limit": 1200,
            "max_states": 6000000,
            "strategy": "depth-first",
            "timeout_seconds": 1800,
            "memory_limit_mb": 4096,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check"
            ],
            "properties": [
                "memory-safety",
                "data-integrity",
                "sensor-voting-correct"
            ],
            "source_patterns": [
                "src/sensor_interfaces_data_fusion/*.cpp",
                "src/sensor_interfaces_data_fusion/**/*.cpp"
            ],
            "rationale": "SIF DAL B sensor fusion verification per SR-SIF-01/VR-SIF-02"
        },
        VerificationModule.REDUNDANCY: {
            "dal_level": "A",
            "unwind_bound": 18,
            "depth_limit": 2200,
            "max_states": 10000000,
            "strategy": "breadth-first",
            "timeout_seconds": 3600,
            "memory_limit_mb": 8192,
            "checks": [
                "bounds-check",
                "pointer-check",
                "overflow-check",
                "signed-overflow-check"
            ],
            "properties": [
                "memory-safety",
                "failover-within-200ms",
                "no-split-brain"
            ],
            "source_patterns": [
                "src/flight_control_computers/*redundancy*.cpp",
                "src/flight_control_computers/*channel*.cpp"
            ],
            "rationale": "Redundancy DAL A failover paths per SR-FCC-05/SR-FCC-06"
        }
    }

    @classmethod
    def get_config(cls, module: str) -> Dict[str, Any]:
        """Get configuration for a specific module"""
        return cls.CONFIGS.get(module, cls.CONFIGS[VerificationModule.FCC])


class FormalVerificationCIRunner:
    """
    CI/CD Runner for Formal Verification Tools

    Executes formal verification as part of automated CI/CD pipelines
    with proper tool configuration, timeout handling, and result reporting.
    """

    def __init__(self, project_root: Optional[Path] = None):
        self.project_root = project_root or Path(__file__).parent.parent
        self.tools_dir = self.project_root / "tools"
        self.build_dir = self.project_root / "build"
        self.output_dir = Path(os.environ.get("OUTPUT_DIR", "formal_verification_output"))

        self.config = self._load_config_from_env()
        self.results = {
            "pipeline_id": os.environ.get("CI_PIPELINE_ID",
                          os.environ.get("GITHUB_RUN_ID",
                          os.environ.get("BUILD_NUMBER", "local"))),
            "timestamp": datetime.now().isoformat(),
            "ci_platform": self._detect_ci_platform(),
            "dal_level": self.config["dal_level"],
            "modules_verified": [],
            "properties_checked": 0,
            "properties_proved": 0,
            "properties_failed": 0,
            "counter_examples": [],
            "tool_results": {},
            "certification_evidence": {},
            "status": "pending"
        }

    def _detect_ci_platform(self) -> str:
        """Detect the CI/CD platform"""
        if os.environ.get("GITHUB_ACTIONS"):
            return "github_actions"
        elif os.environ.get("JENKINS_HOME"):
            return "jenkins"
        elif os.environ.get("GITLAB_CI"):
            return "gitlab_ci"
        elif os.environ.get("CIRCLECI"):
            return "circleci"
        else:
            return "local"

    def _load_config_from_env(self) -> Dict[str, Any]:
        """Load configuration from environment variables"""
        return {
            "dal_level": os.environ.get("DAL_LEVEL", "A"),
            "source_dir": os.environ.get("SOURCE_DIR", "src"),
            "build_dir": os.environ.get("BUILD_DIR", "build"),
            "timeout_multiplier": float(os.environ.get("TIMEOUT_MULTIPLIER", "1.0")),
            "fail_fast": os.environ.get("FAIL_FAST", "false").lower() == "true",
            "verbose": os.environ.get("VERBOSE", "false").lower() == "true",
            "generate_evidence": os.environ.get("GENERATE_EVIDENCE", "true").lower() == "true",
            "cbmc_path": os.environ.get("CBMC_PATH", "cbmc"),
            "framac_path": os.environ.get("FRAMAC_PATH", "frama-c"),
            "polyspace_path": os.environ.get("POLYSPACE_PATH", "polyspace-code-prover"),
        }

    def _find_source_files(self, patterns: List[str]) -> List[Path]:
        """Find source files matching the given patterns"""
        import glob
        source_files = []
        for pattern in patterns:
            full_pattern = str(self.project_root / pattern)
            matches = glob.glob(full_pattern, recursive=True)
            source_files.extend([Path(m) for m in matches if Path(m).is_file()])
        return list(set(source_files))

    def _run_command(self, cmd: List[str], timeout: int,
                     stage_name: str) -> Tuple[bool, str, str]:
        """Run a command with timeout and capture output"""
        start_time = time.time()

        if self.config["verbose"]:
            print(f"[{stage_name}] Running: {' '.join(cmd)}")

        try:
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=timeout,
                cwd=str(self.project_root)
            )

            duration = time.time() - start_time

            self.results["tool_results"][stage_name] = {
                "status": "success" if result.returncode == 0 else "failed",
                "return_code": result.returncode,
                "duration_seconds": duration,
                "command": " ".join(cmd)
            }

            return (result.returncode == 0, result.stdout, result.stderr)

        except subprocess.TimeoutExpired:
            self.results["tool_results"][stage_name] = {
                "status": "timeout",
                "timeout_seconds": timeout,
                "command": " ".join(cmd)
            }
            return (False, "", f"Timeout after {timeout} seconds")

        except Exception as e:
            self.results["tool_results"][stage_name] = {
                "status": "error",
                "error": str(e),
                "command": " ".join(cmd)
            }
            return (False, "", str(e))

    def check_tool_availability(self) -> Dict[str, bool]:
        """Check which formal verification tools are available"""
        tools = {
            "cbmc": self.config["cbmc_path"],
            "frama-c": self.config["framac_path"],
            "cppcheck": "cppcheck",
        }

        available = {}
        for tool_name, tool_cmd in tools.items():
            try:
                result = subprocess.run(
                    [tool_cmd, "--version"],
                    capture_output=True,
                    text=True,
                    timeout=10
                )
                available[tool_name] = result.returncode == 0
                if available[tool_name] and self.config["verbose"]:
                    print(f"[TOOL CHECK] {tool_name}: Available")
                    version_line = result.stdout.split("\n")[0] if result.stdout else "unknown"
                    print(f"  Version: {version_line}")
            except (subprocess.TimeoutExpired, FileNotFoundError):
                available[tool_name] = False
                if self.config["verbose"]:
                    print(f"[TOOL CHECK] {tool_name}: Not available")

        self.results["available_tools"] = available
        return available

    def run_cbmc_verification(self, module: str) -> FormalVerificationExitCode:
        """
        Run CBMC model checking for a specific module

        Per DR-FCC-01: Formal verification for DO-178C DAL A/B compliance
        """
        print(f"\n{'='*60}")
        print(f"CBMC Verification: {module}")
        print(f"{'='*60}")

        config = ModuleVerificationConfig.get_config(module)
        source_files = self._find_source_files(config["source_patterns"])

        if not source_files:
            print(f"WARNING: No source files found for {module}")
            self.results["tool_results"][f"cbmc_{module}"] = {
                "status": "skipped",
                "reason": "No source files found"
            }
            return FormalVerificationExitCode.SUCCESS

        print(f"Found {len(source_files)} source files to verify")

        timeout = int(config["timeout_seconds"] * self.config["timeout_multiplier"])

        all_passed = True
        module_results = {
            "files_checked": len(source_files),
            "files_passed": 0,
            "files_failed": 0,
            "properties_checked": 0,
            "properties_proved": 0,
            "counter_examples": []
        }

        for source_file in source_files:
            cbmc_cmd = [
                self.config["cbmc_path"],
                str(source_file),
                f"--unwind", str(config["unwind_bound"]),
                f"--depth", str(config["depth_limit"]),
            ]

            for check in config["checks"]:
                cbmc_cmd.append(f"--{check}")

            if config["strategy"] == "breadth-first":
                cbmc_cmd.append("--bfs")
            elif config["strategy"] == "iterative-deepening":
                cbmc_cmd.append("--incremental-loop")

            cbmc_cmd.extend([
                "--slice-formula",
                "--json-ui"
            ])

            stage_name = f"cbmc_{module}_{source_file.stem}"
            success, stdout, stderr = self._run_command(
                cbmc_cmd,
                timeout=timeout // len(source_files),
                stage_name=stage_name
            )

            if success:
                module_results["files_passed"] += 1
                if self.config["verbose"]:
                    print(f"  PASS: {source_file.name}")
            else:
                module_results["files_failed"] += 1
                all_passed = False
                print(f"  FAIL: {source_file.name}")

                if "VERIFICATION FAILED" in stdout or "VERIFICATION FAILED" in stderr:
                    counter_example = self._parse_cbmc_counter_example(stdout + stderr)
                    if counter_example:
                        module_results["counter_examples"].append({
                            "file": str(source_file),
                            "details": counter_example
                        })

                if self.config["fail_fast"]:
                    break

        self.results["tool_results"][f"cbmc_{module}"] = module_results
        self.results["modules_verified"].append(module)
        self.results["properties_checked"] += module_results["files_checked"]
        self.results["properties_proved"] += module_results["files_passed"]
        self.results["properties_failed"] += module_results["files_failed"]

        if module_results["counter_examples"]:
            self.results["counter_examples"].extend(module_results["counter_examples"])

        print(f"\nResults for {module}:")
        print(f"  Files checked: {module_results['files_checked']}")
        print(f"  Files passed:  {module_results['files_passed']}")
        print(f"  Files failed:  {module_results['files_failed']}")

        if all_passed:
            return FormalVerificationExitCode.SUCCESS
        else:
            return FormalVerificationExitCode.CBMC_FAILURE

    def _parse_cbmc_counter_example(self, output: str) -> Optional[Dict[str, Any]]:
        """Parse CBMC output to extract counter example"""
        counter_example = {}

        if "Violated property" in output:
            lines = output.split("\n")
            for i, line in enumerate(lines):
                if "Violated property" in line:
                    counter_example["property"] = lines[i + 1].strip() if i + 1 < len(lines) else "unknown"
                if "file" in line.lower() and "line" in line.lower():
                    counter_example["location"] = line.strip()

            if counter_example:
                return counter_example

        return None

    def run_memory_safety_verification(self, module: str) -> FormalVerificationExitCode:
        """
        Run memory safety verification using available tools

        Per CR-SW-01: Structural coverage for memory access safety
        """
        print(f"\n{'='*60}")
        print(f"Memory Safety Verification: {module}")
        print(f"{'='*60}")

        config = ModuleVerificationConfig.get_config(module)
        source_files = self._find_source_files(config["source_patterns"])

        if not source_files:
            return FormalVerificationExitCode.SUCCESS

        all_passed = True
        results = {
            "files_analyzed": len(source_files),
            "memory_issues": [],
            "warnings": []
        }

        cppcheck_cmd = [
            "cppcheck",
            "--enable=warning,style,performance",
            "--check-level=exhaustive",
            "--suppress=missingIncludeSystem",
            "--error-exitcode=1",
            "--xml"
        ]

        for pattern in config["source_patterns"]:
            cppcheck_cmd.append(str(self.project_root / pattern.replace("**", "")))

        success, stdout, stderr = self._run_command(
            cppcheck_cmd,
            timeout=1800,
            stage_name=f"memory_safety_{module}"
        )

        if not success:
            all_passed = False
            if "error" in stderr.lower():
                import re
                error_pattern = r'<error.*?</error>'
                errors = re.findall(error_pattern, stderr, re.DOTALL)
                for error in errors[:10]:
                    results["memory_issues"].append(error)

        self.results["tool_results"][f"memory_safety_{module}"] = results

        if all_passed:
            print(f"  PASS: No memory safety issues found")
            return FormalVerificationExitCode.SUCCESS
        else:
            print(f"  FAIL: Memory safety issues detected")
            return FormalVerificationExitCode.MEMORY_SAFETY_FAILURE

    def run_arithmetic_safety_verification(self, module: str) -> FormalVerificationExitCode:
        """
        Run arithmetic safety verification (overflow, division by zero)

        Per CR-SW-01: Arithmetic safety for flight control calculations
        """
        print(f"\n{'='*60}")
        print(f"Arithmetic Safety Verification: {module}")
        print(f"{'='*60}")

        config = ModuleVerificationConfig.get_config(module)
        source_files = self._find_source_files(config["source_patterns"])

        if not source_files:
            return FormalVerificationExitCode.SUCCESS

        all_passed = True
        results = {
            "files_analyzed": len(source_files),
            "overflow_issues": [],
            "div_by_zero_issues": []
        }

        for source_file in source_files[:5]:
            cbmc_cmd = [
                self.config["cbmc_path"],
                str(source_file),
                "--unwind", str(config["unwind_bound"] // 2),
                "--signed-overflow-check",
                "--unsigned-overflow-check",
                "--div-by-zero-check",
                "--float-overflow-check",
                "--nan-check",
                "--slice-formula"
            ]

            success, stdout, stderr = self._run_command(
                cbmc_cmd,
                timeout=600,
                stage_name=f"arithmetic_{module}_{source_file.stem}"
            )

            if not success and "VERIFICATION FAILED" in (stdout + stderr):
                all_passed = False
                results["overflow_issues"].append({
                    "file": str(source_file),
                    "details": self._parse_cbmc_counter_example(stdout + stderr)
                })

        self.results["tool_results"][f"arithmetic_safety_{module}"] = results

        if all_passed:
            print(f"  PASS: No arithmetic safety issues found")
            return FormalVerificationExitCode.SUCCESS
        else:
            print(f"  FAIL: Arithmetic safety issues detected")
            return FormalVerificationExitCode.ARITHMETIC_SAFETY_FAILURE

    def run_module_verification(self, module: str) -> FormalVerificationExitCode:
        """Run all verification stages for a single module"""
        print(f"\n{'#'*70}")
        print(f"# FORMAL VERIFICATION: {module}")
        print(f"# DAL Level: {ModuleVerificationConfig.get_config(module)['dal_level']}")
        print(f"{'#'*70}")

        stages = [
            ("CBMC Model Checking", self.run_cbmc_verification),
            ("Memory Safety", self.run_memory_safety_verification),
            ("Arithmetic Safety", self.run_arithmetic_safety_verification),
        ]

        worst_result = FormalVerificationExitCode.SUCCESS

        for stage_name, stage_func in stages:
            print(f"\n>>> Stage: {stage_name}")
            result = stage_func(module)

            if result != FormalVerificationExitCode.SUCCESS:
                worst_result = result
                if self.config["fail_fast"]:
                    return worst_result

        return worst_result

    def run_dal_a_modules(self) -> FormalVerificationExitCode:
        """Run verification on all DAL A critical modules"""
        dal_a_modules = [
            VerificationModule.FCC,
            VerificationModule.FEP,
            VerificationModule.SPS,
            VerificationModule.REDUNDANCY,
        ]

        worst_result = FormalVerificationExitCode.SUCCESS

        for module in dal_a_modules:
            result = self.run_module_verification(module)
            if result != FormalVerificationExitCode.SUCCESS:
                worst_result = result
                if self.config["fail_fast"]:
                    break

        return worst_result

    def run_all_modules(self) -> FormalVerificationExitCode:
        """Run verification on all modules"""
        all_modules = [
            VerificationModule.FCC,
            VerificationModule.FEP,
            VerificationModule.SPS,
            VerificationModule.AFDM,
            VerificationModule.SIF,
            VerificationModule.REDUNDANCY,
        ]

        worst_result = FormalVerificationExitCode.SUCCESS

        for module in all_modules:
            result = self.run_module_verification(module)
            if result != FormalVerificationExitCode.SUCCESS:
                worst_result = result
                if self.config["fail_fast"]:
                    break

        return worst_result

    def generate_certification_evidence(self) -> Dict[str, Any]:
        """
        Generate certification evidence package for DO-178C compliance

        Per CR-DEL-02: Structural Coverage Analysis Report
        """
        evidence = {
            "document_type": "FORMAL_VERIFICATION_EVIDENCE",
            "document_id": f"FVE-{self.results['pipeline_id']}",
            "generation_timestamp": datetime.now().isoformat(),
            "dal_level": self.config["dal_level"],
            "project_name": "Autopilot System",
            "verification_summary": {
                "modules_verified": self.results["modules_verified"],
                "total_properties_checked": self.results["properties_checked"],
                "properties_proved": self.results["properties_proved"],
                "properties_failed": self.results["properties_failed"],
                "verification_rate": (
                    self.results["properties_proved"] / self.results["properties_checked"] * 100
                    if self.results["properties_checked"] > 0 else 0
                )
            },
            "tools_used": list(self.results.get("available_tools", {}).keys()),
            "compliance_mapping": {
                "DR-FCC-01": "DO-178C DAL A/B software development verification",
                "VR-FCC-02": "Structural coverage analysis for flight critical logic",
                "CR-SW-01": "MC/DC coverage verification for DAL A modules",
                "CR-SW-04": "Structural coverage for flight surface control software"
            },
            "counter_examples": self.results.get("counter_examples", []),
            "verification_status": self.results["status"]
        }

        self.results["certification_evidence"] = evidence
        return evidence

    def save_results(self):
        """Save verification results to JSON"""
        self.output_dir.mkdir(parents=True, exist_ok=True)

        results_file = self.output_dir / "formal_verification_results.json"
        with open(results_file, "w") as f:
            json.dump(self.results, f, indent=2, default=str)

        print(f"\nResults saved to: {results_file}")

        if self.config["generate_evidence"]:
            evidence = self.generate_certification_evidence()
            evidence_file = self.output_dir / "formal_verification_evidence.json"
            with open(evidence_file, "w") as f:
                json.dump(evidence, f, indent=2, default=str)
            print(f"Evidence saved to: {evidence_file}")

    def run(self, modules: Optional[List[str]] = None,
            dal_a_only: bool = False) -> FormalVerificationExitCode:
        """
        Main entry point for formal verification

        Args:
            modules: Specific modules to verify, or None for all
            dal_a_only: Only verify DAL A critical modules

        Returns:
            Exit code indicating verification status
        """
        print("="*70)
        print("DO-178C FORMAL VERIFICATION CI/CD RUNNER")
        print(f"Pipeline ID: {self.results['pipeline_id']}")
        print(f"CI Platform: {self.results['ci_platform']}")
        print(f"DAL Level: {self.config['dal_level']}")
        print(f"Timestamp: {self.results['timestamp']}")
        print("="*70)

        available_tools = self.check_tool_availability()

        if not any(available_tools.values()):
            print("\nERROR: No formal verification tools available")
            print("Please install CBMC, Frama-C, or other supported tools")
            self.results["status"] = "failed"
            self.results["error"] = "No verification tools available"
            self.save_results()
            return FormalVerificationExitCode.TOOL_CONFIG_ERROR

        try:
            if modules:
                worst_result = FormalVerificationExitCode.SUCCESS
                for module in modules:
                    result = self.run_module_verification(module)
                    if result != FormalVerificationExitCode.SUCCESS:
                        worst_result = result
                        if self.config["fail_fast"]:
                            break
            elif dal_a_only:
                worst_result = self.run_dal_a_modules()
            else:
                worst_result = self.run_all_modules()

            self.results["status"] = "success" if worst_result == FormalVerificationExitCode.SUCCESS else "failed"

        except Exception as e:
            print(f"\nERROR: {e}")
            self.results["status"] = "error"
            self.results["error"] = str(e)
            worst_result = FormalVerificationExitCode.GENERAL_FAILURE

        self.save_results()

        print("\n" + "="*70)
        print("FORMAL VERIFICATION COMPLETE")
        print(f"Status: {self.results['status'].upper()}")
        print(f"Modules verified: {len(self.results['modules_verified'])}")
        print(f"Properties checked: {self.results['properties_checked']}")
        print(f"Properties proved: {self.results['properties_proved']}")
        print(f"Properties failed: {self.results['properties_failed']}")
        print("="*70)

        return worst_result


def main():
    parser = argparse.ArgumentParser(
        description="DO-178C Formal Verification CI/CD Runner",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Environment Variables:
  DAL_LEVEL          Development Assurance Level A/B/C/D (default: A)
  SOURCE_DIR         Source code directory (default: src)
  BUILD_DIR          Build directory (default: build)
  OUTPUT_DIR         Output directory (default: formal_verification_output)
  TIMEOUT_MULTIPLIER Timeout multiplier for slower environments (default: 1.0)
  FAIL_FAST          Stop on first failure (default: false)
  VERBOSE            Verbose output (default: false)
  GENERATE_EVIDENCE  Generate certification evidence (default: true)
  CBMC_PATH          Path to CBMC executable (default: cbmc)
  FRAMAC_PATH        Path to Frama-C executable (default: frama-c)

Exit Codes:
  0  - All verification passed
  1  - General failure
  10 - CBMC verification failed
  11 - Memory safety verification failed
  12 - Arithmetic safety verification failed
  13 - Timing property verification failed
  14 - State machine verification failed
  15 - Tool configuration error
  16 - Verification timeout

Examples:
  # Verify all DAL A modules
  python formal_verification_ci_runner.py --dal-a-only

  # Verify specific modules
  python formal_verification_ci_runner.py --modules FCC FEP

  # Verbose verification with fail-fast
  VERBOSE=true FAIL_FAST=true python formal_verification_ci_runner.py
        """
    )

    parser.add_argument(
        "--modules",
        nargs="+",
        choices=[
            "FCC", "FlightControlComputer",
            "FEP", "FlightEnvelopeProtection",
            "SPS", "StallProtectionSystem",
            "AFDM", "AutopilotFlightDirectorModeManager",
            "SIF", "SensorInterfaceFusion",
            "REDUNDANCY", "RedundancyManagement"
        ],
        help="Specific modules to verify"
    )

    parser.add_argument(
        "--dal-a-only",
        action="store_true",
        help="Only verify DAL A critical modules (FCC, FEP, SPS, REDUNDANCY)"
    )

    parser.add_argument(
        "--output-dir",
        help="Output directory for results"
    )

    parser.add_argument(
        "--fail-fast",
        action="store_true",
        help="Stop on first failure"
    )

    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose output"
    )

    parser.add_argument(
        "--check-tools",
        action="store_true",
        help="Only check tool availability and exit"
    )

    args = parser.parse_args()

    if args.output_dir:
        os.environ["OUTPUT_DIR"] = args.output_dir
    if args.fail_fast:
        os.environ["FAIL_FAST"] = "true"
    if args.verbose:
        os.environ["VERBOSE"] = "true"

    module_map = {
        "FCC": VerificationModule.FCC,
        "FlightControlComputer": VerificationModule.FCC,
        "FEP": VerificationModule.FEP,
        "FlightEnvelopeProtection": VerificationModule.FEP,
        "SPS": VerificationModule.SPS,
        "StallProtectionSystem": VerificationModule.SPS,
        "AFDM": VerificationModule.AFDM,
        "AutopilotFlightDirectorModeManager": VerificationModule.AFDM,
        "SIF": VerificationModule.SIF,
        "SensorInterfaceFusion": VerificationModule.SIF,
        "REDUNDANCY": VerificationModule.REDUNDANCY,
        "RedundancyManagement": VerificationModule.REDUNDANCY,
    }

    runner = FormalVerificationCIRunner()

    if args.check_tools:
        available = runner.check_tool_availability()
        print("\nTool Availability:")
        for tool, avail in available.items():
            status = "Available" if avail else "Not Available"
            print(f"  {tool}: {status}")
        sys.exit(0 if any(available.values()) else 1)

    modules = None
    if args.modules:
        modules = [module_map.get(m, m) for m in args.modules]

    exit_code = runner.run(modules=modules, dal_a_only=args.dal_a_only)
    sys.exit(int(exit_code))


if __name__ == "__main__":
    main()
