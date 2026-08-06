#!/usr/bin/env python3

from __future__ import annotations

import argparse
import html
import json
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple


class CoverageCollectionError(RuntimeError):
    pass


@dataclass
class FileCoverage:
    source_file: str
    lines_total: int = 0
    lines_covered: int = 0
    branches_total: int = 0
    branches_covered: int = 0
    functions_total: int = 0
    functions_covered: int = 0
    mcdc_total: int = 0
    mcdc_covered: int = 0
    mcdc_report_total: Optional[int] = None
    mcdc_report_covered: Optional[int] = None
    line_hits: Dict[int, int] = field(default_factory=dict)
    branch_hits: Dict[Tuple[str, str, str], int] = field(default_factory=dict)
    function_hits: Dict[str, int] = field(default_factory=dict)
    function_lines: Dict[str, int] = field(default_factory=dict)
    mcdc_hits: Dict[Tuple[int, int, str, int], int] = field(default_factory=dict)

    def merge(self, other: "FileCoverage") -> None:
        for line_number, hits in other.line_hits.items():
            self.line_hits[line_number] = max(self.line_hits.get(line_number, 0), hits)
        for branch_id, hits in other.branch_hits.items():
            self.branch_hits[branch_id] = max(self.branch_hits.get(branch_id, 0), hits)
        for function_name, hits in other.function_hits.items():
            self.function_hits[function_name] = max(self.function_hits.get(function_name, 0), hits)
        for function_name, line_number in other.function_lines.items():
            self.function_lines[function_name] = line_number
        for mcdc_id, hits in other.mcdc_hits.items():
            self.mcdc_hits[mcdc_id] = max(self.mcdc_hits.get(mcdc_id, 0), hits)
        if other.mcdc_report_total is not None:
            if self.mcdc_report_total is None:
                self.mcdc_report_total = other.mcdc_report_total
                self.mcdc_report_covered = other.mcdc_report_covered or 0
            else:
                self.mcdc_report_total = max(
                    self.mcdc_report_total, other.mcdc_report_total
                )
                self.mcdc_report_covered = max(
                    self.mcdc_report_covered or 0, other.mcdc_report_covered or 0
                )
        self._recalculate()

    def _recalculate(self) -> None:
        self.lines_total = len(self.line_hits)
        self.lines_covered = sum(1 for hits in self.line_hits.values() if hits > 0)
        self.branches_total = len(self.branch_hits)
        self.branches_covered = sum(1 for hits in self.branch_hits.values() if hits > 0)
        self.functions_total = len(self.function_hits)
        self.functions_covered = sum(1 for hits in self.function_hits.values() if hits > 0)
        if self.mcdc_report_total is not None:
            self.mcdc_total = self.mcdc_report_total
            self.mcdc_covered = self.mcdc_report_covered or 0
        else:
            self.mcdc_total = len(self.mcdc_hits)
            self.mcdc_covered = sum(1 for hits in self.mcdc_hits.values() if hits > 0)


@dataclass
class CoverageCollection:
    backend: str
    tool: str
    measured: bool
    mcdc_measured: bool
    records: Dict[str, FileCoverage]
    raw_trace: str
    profile_files: List[str]
    data_files: List[str]
    warnings: List[str] = field(default_factory=list)

    @property
    def summary(self) -> Dict[str, object]:
        totals = {
            "lines_total": sum(record.lines_total for record in self.records.values()),
            "lines_covered": sum(record.lines_covered for record in self.records.values()),
            "branches_total": sum(record.branches_total for record in self.records.values()),
            "branches_covered": sum(record.branches_covered for record in self.records.values()),
            "functions_total": sum(record.functions_total for record in self.records.values()),
            "functions_covered": sum(record.functions_covered for record in self.records.values()),
            "mcdc_total": sum(record.mcdc_total for record in self.records.values()),
            "mcdc_covered": sum(record.mcdc_covered for record in self.records.values()),
        }

        def percentage(covered: int, total: int) -> Optional[float]:
            if total == 0:
                return None
            return round(covered * 100.0 / total, 4)

        return {
            **totals,
            "statement_coverage": percentage(totals["lines_covered"], totals["lines_total"]),
            "branch_coverage": percentage(totals["branches_covered"], totals["branches_total"]),
            "decision_coverage": percentage(totals["branches_covered"], totals["branches_total"]),
            "function_coverage": percentage(totals["functions_covered"], totals["functions_total"]),
            "mcdc_coverage": percentage(totals["mcdc_covered"], totals["mcdc_total"])
            if self.mcdc_measured else None,
            "mcdc_status": "MEASURED" if self.mcdc_measured else "NOT_MEASURED",
            "status": "MEASURED" if self.measured else "NOT_MEASURED",
            "measured": self.measured,
            "mcdc_measured": self.mcdc_measured,
        }


def _run(command: Sequence[str], cwd: Optional[Path] = None) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        list(command),
        cwd=str(cwd) if cwd else None,
        capture_output=True,
        text=True,
        check=False,
    )


def _compiler_from_cache(build_dir: Optional[Path]) -> Optional[Path]:
    if build_dir is None:
        return None
    cache_path = build_dir / "CMakeCache.txt"
    if not cache_path.exists():
        return None
    try:
        lines = cache_path.read_text(errors="replace").splitlines()
    except OSError:
        return None
    for line in lines:
        if line.startswith("CMAKE_CXX_COMPILER:") and "=" in line:
            value = line.split("=", 1)[1].strip()
            if value:
                return Path(value)
    return None


def _find_tool(name: str, build_dir: Optional[Path] = None) -> Optional[str]:
    environment_name = name.upper().replace("-", "_")
    configured_tool = os.environ.get(environment_name)
    if configured_tool and Path(configured_tool).is_file():
        return configured_tool

    compiler = _compiler_from_cache(build_dir)
    if compiler is not None:
        configured_directory_tool = compiler.parent / name
        if configured_directory_tool.is_file() and os.access(configured_directory_tool, os.X_OK):
            return str(configured_directory_tool)

    direct = shutil.which(name)
    if direct:
        return direct
    xcrun = shutil.which("xcrun")
    if xcrun:
        result = _run([xcrun, "--find", name])
        if result.returncode == 0 and result.stdout.strip():
            return result.stdout.strip()
    return None


def _is_below(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
        return True
    except ValueError:
        return False


def _source_path(raw_path: str, source_dir: Path) -> Optional[Path]:
    raw = Path(raw_path)
    candidates: List[Path] = []
    if raw.is_absolute():
        candidates.append(raw)
    else:
        candidates.extend([source_dir / raw, Path.cwd() / raw, Path("/") / raw])
    for candidate in candidates:
        resolved = candidate.resolve()
        if resolved.is_file() and _is_below(resolved, source_dir):
            return resolved
    if raw.name:
        matches = list(source_dir.rglob(raw.name))
        if len(matches) == 1:
            return matches[0].resolve()
    return None


def _relative_source(path: Path, source_dir: Path) -> str:
    try:
        return path.resolve().relative_to(source_dir.resolve()).as_posix()
    except ValueError:
        return path.as_posix()


def parse_lcov(text: str, source_dir: Path) -> Dict[str, FileCoverage]:
    records: Dict[str, FileCoverage] = {}
    current: Optional[FileCoverage] = None
    function_names: List[str] = []
    function_lines: Dict[str, int] = {}
    function_counts: Dict[str, int] = {}

    def finish() -> None:
        nonlocal current, function_names, function_lines, function_counts
        if current is None:
            return
        for name in function_names:
            current.function_hits[name] = function_counts.get(name, 0)
            current.function_lines[name] = function_lines.get(name, 0)
        current._recalculate()
        existing = records.get(current.source_file)
        if existing is None:
            records[current.source_file] = current
        else:
            existing.merge(current)
        current = None
        function_names = []
        function_lines = {}
        function_counts = {}

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line == "end_of_record":
            finish()
            continue
        if line.startswith("SF:"):
            finish()
            source = _source_path(line[3:], source_dir)
            if source is None:
                current = None
            else:
                current = FileCoverage(_relative_source(source, source_dir))
            continue
        if current is None:
            continue
        if line.startswith("FN:"):
            fields = line[3:].split(",", 1)
            if len(fields) == 2:
                try:
                    function_lines[fields[1]] = int(fields[0])
                except ValueError:
                    function_lines[fields[1]] = 0
                function_names.append(fields[1])
            continue
        if line.startswith("FNDA:"):
            fields = line[5:].split(",", 1)
            if len(fields) == 2:
                try:
                    function_counts[fields[1]] = int(float(fields[0]))
                except ValueError:
                    function_counts[fields[1]] = 0
            continue
        if line.startswith("DA:"):
            fields = line[3:].split(",")
            if len(fields) >= 2:
                try:
                    current.line_hits[int(fields[0])] = int(float(fields[1]))
                except ValueError:
                    pass
            continue
        if line.startswith("BRDA:"):
            fields = line[5:].split(",")
            if len(fields) >= 4:
                try:
                    hits = 0 if fields[3] in {"-", "never"} else int(float(fields[3]))
                except ValueError:
                    hits = 0
                current.branch_hits[(fields[0], fields[1], fields[2])] = hits
            continue
        if line.startswith("MCDC:"):
            fields = line[5:].split(",", 5)
            if len(fields) >= 5:
                try:
                    line_number = int(fields[0])
                    group_and_index = fields[1].lstrip("U")
                    group_size = int(group_and_index)
                    sense = fields[2]
                    hits = int(float(fields[3]))
                    index = int(fields[4])
                    current.mcdc_hits[(line_number, group_size, sense, index)] = hits
                except ValueError:
                    pass
            continue
        if line.startswith("MCF:"):
            try:
                current.mcdc_report_total = int(line[4:])
            except ValueError:
                pass
            continue
        if line.startswith("MCH:"):
            try:
                current.mcdc_report_covered = int(line[4:])
            except ValueError:
                pass
            continue

    finish()
    return records


def parse_llvm_mcdc_report(text: str, source_dir: Path) -> Dict[str, Tuple[int, int]]:
    measurements: Dict[str, Tuple[int, int]] = {}
    for raw_line in text.splitlines():
        fields = raw_line.split()
        if len(fields) < 16:
            continue
        numeric_fields = fields[-15:]
        try:
            mcdc_total = int(numeric_fields[12])
            mcdc_missed = int(numeric_fields[13])
        except ValueError:
            continue
        source = _source_path(" ".join(fields[:-15]), source_dir)
        if source is None:
            continue
        relative = _relative_source(source, source_dir)
        mcdc_covered = max(0, mcdc_total - mcdc_missed)
        previous = measurements.get(relative)
        if previous is None:
            measurements[relative] = (mcdc_total, mcdc_covered)
        else:
            measurements[relative] = (
                max(previous[0], mcdc_total),
                max(previous[1], mcdc_covered),
            )
    return measurements


def _render_lcov_records(records: Dict[str, FileCoverage], source_dir: Path) -> str:
    chunks: List[str] = []
    for name in sorted(records):
        record = records[name]
        source_path = source_dir / name
        chunks.append(f"TN:\nSF:{source_path}\n")
        for function_name, hits in sorted(record.function_hits.items()):
            line_number = record.function_lines.get(function_name, 0)
            chunks.append(f"FN:{line_number},{function_name}\n")
            chunks.append(f"FNDA:{hits},{function_name}\n")
        chunks.append(f"FNF:{record.functions_total}\nFNH:{record.functions_covered}\n")
        for line_number, hits in sorted(record.line_hits.items()):
            chunks.append(f"DA:{line_number},{hits}\n")
        chunks.append(f"LH:{record.lines_covered}\nLF:{record.lines_total}\n")
        for branch_id, hits in sorted(record.branch_hits.items()):
            block, branch, _ = branch_id
            taken = str(hits) if hits else "-"
            chunks.append(f"BRDA:{block},{branch},{branch},{taken}\n")
        chunks.append(f"BRH:{record.branches_covered}\nBRF:{record.branches_total}\n")
        for mcdc_id, hits in sorted(record.mcdc_hits.items()):
            line_number, group_size, sense, index = mcdc_id
            chunks.append(f"MCDC:{line_number},{group_size},{sense},{hits},{index},condition\n")
        if record.mcdc_total:
            chunks.append(f"MCF:{record.mcdc_total}\nMCH:{record.mcdc_covered}\n")
        chunks.append("end_of_record\n")
    return "".join(chunks)


def _merge_lcov_texts(texts: Iterable[str], source_dir: Path) -> Tuple[str, Dict[str, FileCoverage]]:
    records: Dict[str, FileCoverage] = {}
    for text in texts:
        for name, record in parse_lcov(text, source_dir).items():
            if name not in records:
                records[name] = record
            else:
                records[name].merge(record)
    return _render_lcov_records(records, source_dir), records


def _candidate_binaries(build_dir: Path) -> List[Path]:
    result: List[Path] = []
    excluded_parts = {".git", "_deps", "CMakeFiles", "Testing"}
    for path in build_dir.rglob("*"):
        if not path.is_file() or not os.access(path, os.X_OK):
            continue
        relative_parts = path.relative_to(build_dir).parts
        if any(part in excluded_parts for part in relative_parts):
            continue
        if path.suffix in {".dylib", ".so", ".a", ".o"}:
            continue
        if path.suffix in {".py", ".sh", ".sample"}:
            continue
        result.append(path)
    return sorted(result)


class CoverageCollector:
    def __init__(self, build_dir: Path, source_dir: Path, output_dir: Path):
        self.build_dir = build_dir.resolve()
        self.source_dir = source_dir.resolve()
        self.output_dir = output_dir.resolve()

    def collect(self) -> CoverageCollection:
        self.output_dir.mkdir(parents=True, exist_ok=True)
        profile_files = sorted(self.build_dir.rglob("*.profraw"))
        gcda_files = sorted(self.build_dir.rglob("*.gcda"))
        gcno_files = sorted(self.build_dir.rglob("*.gcno"))
        existing_trace = self.output_dir / "coverage.info"
        warnings: List[str] = []

        if profile_files:
            collection = self._collect_llvm(profile_files, warnings)
        elif gcda_files and gcno_files:
            collection = self._collect_gcov(gcda_files, gcno_files, warnings)
        elif existing_trace.exists():
            raw_trace = existing_trace.read_text()
            records = parse_lcov(raw_trace, self.source_dir)
            mcdc_measured = any(record.mcdc_total for record in records.values())
            collection = CoverageCollection(
                backend="lcov",
                tool="existing lcov trace",
                measured=bool(records),
                mcdc_measured=mcdc_measured,
                records=records,
                raw_trace=raw_trace,
                profile_files=[],
                data_files=[str(existing_trace)],
                warnings=warnings,
            )
        else:
            raise CoverageCollectionError(
                f"No measured coverage artifacts were found in {self.build_dir}"
            )

        if not collection.records:
            raise CoverageCollectionError(
                "Coverage artifacts were found but contain no source records"
            )

        self._write_artifacts(collection)
        return collection

    def _collect_gcov(
        self,
        gcda_files: List[Path],
        gcno_files: List[Path],
        warnings: List[str],
    ) -> CoverageCollection:
        lcov = _find_tool("lcov")
        if not lcov:
            raise CoverageCollectionError("lcov is required to read GCOV data")
        raw_path = self.output_dir / "coverage.info"
        command = [
            lcov,
            "--capture",
            "--directory",
            str(self.build_dir),
            "--output-file",
            str(raw_path),
            "--branch-coverage",
            "--mcdc-coverage",
            "--ignore-errors",
            "mismatch,source,inconsistent,unsupported,usage",
        ]
        result = _run(command, self.build_dir)
        if result.stderr.strip():
            warnings.append(result.stderr.strip())
        if result.returncode != 0 or not raw_path.exists():
            fallback = [
                lcov,
                "--capture",
                "--directory",
                str(self.build_dir),
                "--output-file",
                str(raw_path),
                "--branch-coverage",
                "--ignore-errors",
                "mismatch,source,inconsistent,unsupported,usage",
            ]
            fallback_result = _run(fallback, self.build_dir)
            if fallback_result.stderr.strip():
                warnings.append(fallback_result.stderr.strip())
            if fallback_result.returncode != 0 or not raw_path.exists():
                raise CoverageCollectionError(
                    "LCOV failed to collect measured coverage data"
                )
        raw_trace = raw_path.read_text()
        records = parse_lcov(raw_trace, self.source_dir)
        mcdc_measured = any(record.mcdc_total for record in records.values())
        return CoverageCollection(
            backend="gcov",
            tool=lcov,
            measured=bool(records),
            mcdc_measured=mcdc_measured,
            records=records,
            raw_trace=raw_trace,
            profile_files=[],
            data_files=[str(path) for path in gcda_files + gcno_files],
            warnings=warnings,
        )

    def _collect_llvm(
        self,
        profile_files: List[Path],
        warnings: List[str],
    ) -> CoverageCollection:
        llvm_profdata = _find_tool("llvm-profdata", self.build_dir)
        llvm_cov = _find_tool("llvm-cov", self.build_dir)
        if not llvm_profdata or not llvm_cov:
            raise CoverageCollectionError(
                "LLVM coverage tools are required to read profile data"
            )

        profdata = self.output_dir / "coverage.profdata"
        merge_command = [llvm_profdata, "merge", "-sparse"]
        merge_command.extend(str(path) for path in profile_files)
        merge_command.extend(["-o", str(profdata)])
        merge_result = _run(merge_command, self.build_dir)
        if merge_result.returncode != 0 or not profdata.exists():
            raise CoverageCollectionError(
                f"LLVM profile merge failed: {merge_result.stderr.strip()}"
            )

        binaries = _candidate_binaries(self.build_dir)
        if not binaries:
            raise CoverageCollectionError(
                "No executable was found for LLVM coverage collection"
            )
        export_command = [
            llvm_cov,
            "export",
            "--format=lcov",
            f"--instr-profile={profdata}",
            "--ignore-filename-regex=(^|/)(test|.*_deps|usr)/",
            str(binaries[0]),
        ]
        for binary in binaries[1:]:
            export_command.extend(["--object", str(binary)])
        export_result = _run(export_command, self.build_dir)
        if export_result.returncode != 0 or "SF:" not in export_result.stdout:
            if export_result.stderr.strip():
                warnings.append(f"LLVM coverage export: {export_result.stderr.strip()}")
            raise CoverageCollectionError(
                "LLVM profile data did not match the instrumented executables"
            )
        raw_trace, records = _merge_lcov_texts([export_result.stdout], self.source_dir)
        mcdc_report = self._collect_llvm_mcdc(
            llvm_cov, profdata, binaries, warnings
        )
        mcdc_measured = any(total > 0 for total, _ in mcdc_report.values())
        if mcdc_measured:
            for name, (mcdc_total, mcdc_covered) in mcdc_report.items():
                record = records.get(name)
                if record is None:
                    continue
                record.mcdc_report_total = mcdc_total
                record.mcdc_report_covered = mcdc_covered
                record._recalculate()
        raw_trace = _render_lcov_records(records, self.source_dir)
        raw_path = self.output_dir / "coverage.info"
        raw_path.write_text(raw_trace)
        return CoverageCollection(
            backend="llvm",
            tool=llvm_cov,
            measured=bool(records),
            mcdc_measured=mcdc_measured,
            records=records,
            raw_trace=raw_trace,
            profile_files=[str(path) for path in profile_files],
            data_files=[str(path) for path in profile_files] + [str(profdata)],
            warnings=warnings,
        )

    def _collect_llvm_mcdc(
        self,
        llvm_cov: str,
        profdata: Path,
        binaries: List[Path],
        warnings: List[str],
    ) -> Dict[str, Tuple[int, int]]:
        if not binaries:
            return {}
        command = [
            llvm_cov,
            "report",
            "--show-mcdc-summary",
            f"--instr-profile={profdata}",
            "--ignore-filename-regex=(^|/)(test|.*_deps|usr)/",
            str(binaries[0]),
        ]
        for binary in binaries[1:]:
            command.extend(["--object", str(binary)])
        result = _run(command, self.build_dir)
        if result.returncode != 0:
            if result.stderr.strip():
                warnings.append(f"LLVM MC/DC report: {result.stderr.strip()}")
            return {}
        measurements = parse_llvm_mcdc_report(result.stdout, self.source_dir)
        if not measurements and result.stderr.strip():
            warnings.append(f"LLVM MC/DC report: {result.stderr.strip()}")
        return measurements

    def _write_artifacts(self, collection: CoverageCollection) -> None:
        summary = collection.summary
        data = {
            "metadata": {
                "tool": collection.tool,
                "backend": collection.backend,
                "generated_at": datetime.now(timezone.utc).isoformat(),
                "build_directory": str(self.build_dir),
                "source_directory": str(self.source_dir),
                "measured": collection.measured,
                "mcdc_measured": collection.mcdc_measured,
                "data_files": collection.data_files,
                "profile_files": collection.profile_files,
                "warnings": collection.warnings,
            },
            "summary": summary,
            "files": [
                {
                    "source_file": name,
                    **self._file_summary(record),
                }
                for name, record in sorted(collection.records.items())
            ],
        }
        (self.output_dir / "coverage.json").write_text(json.dumps(data, indent=2) + "\n")
        self._write_xml(collection)
        self._write_html(collection)

        manifest = {
            "generated_at": data["metadata"]["generated_at"],
            "backend": collection.backend,
            "tool": collection.tool,
            "measured": collection.measured,
            "mcdc_measured": collection.mcdc_measured,
            "source_directory": str(self.source_dir),
            "build_directory": str(self.build_dir),
            "data_files": collection.data_files,
            "profile_files": collection.profile_files,
            "warnings": collection.warnings,
        }
        (self.output_dir / "coverage_manifest.json").write_text(
            json.dumps(manifest, indent=2) + "\n"
        )

    @staticmethod
    def _file_summary(record: FileCoverage) -> Dict[str, object]:
        def percentage(covered: int, total: int) -> Optional[float]:
            if total == 0:
                return None
            return round(covered * 100.0 / total, 4)

        return {
            "lines_total": record.lines_total,
            "lines_covered": record.lines_covered,
            "statement_coverage": percentage(record.lines_covered, record.lines_total),
            "branches_total": record.branches_total,
            "branches_covered": record.branches_covered,
            "branch_coverage": percentage(record.branches_covered, record.branches_total),
            "decision_coverage": percentage(record.branches_covered, record.branches_total),
            "functions_total": record.functions_total,
            "functions_covered": record.functions_covered,
            "function_coverage": percentage(record.functions_covered, record.functions_total),
            "mcdc_total": record.mcdc_total,
            "mcdc_covered": record.mcdc_covered,
            "mcdc_coverage": percentage(record.mcdc_covered, record.mcdc_total)
            if record.mcdc_total else None,
            "mcdc_status": (
                "MEASURED"
                if record.mcdc_report_total is not None or record.mcdc_total
                else "NOT_MEASURED"
            ),
            "uncovered_lines": sorted(
                line_number for line_number, hits in record.line_hits.items() if hits == 0
            ),
        }

    def _write_xml(self, collection: CoverageCollection) -> None:
        summary = collection.summary
        root = ET.Element(
            "coverage",
            {
                "version": "1",
                "timestamp": str(int(datetime.now(timezone.utc).timestamp())),
                "lines-valid": str(summary["lines_total"]),
                "lines-covered": str(summary["lines_covered"]),
                "line-rate": str((summary["statement_coverage"] or 0.0) / 100.0),
                "branches-valid": str(summary["branches_total"]),
                "branches-covered": str(summary["branches_covered"]),
                "branch-rate": str((summary["branch_coverage"] or 0.0) / 100.0),
                "mcdc-valid": str(summary["mcdc_total"]),
                "mcdc-covered": str(summary["mcdc_covered"]),
                "mcdc-rate": str((summary["mcdc_coverage"] or 0.0) / 100.0),
                "mcdc-status": str(summary["mcdc_status"]),
            },
        )
        sources = ET.SubElement(root, "sources")
        ET.SubElement(sources, "source").text = str(self.source_dir)
        packages = ET.SubElement(root, "packages")
        for name, record in sorted(collection.records.items()):
            package_name = name.split("/", 1)[0] if "/" in name else "source"
            package = next(
                (item for item in packages if item.get("name") == package_name), None
            )
            if package is None:
                package = ET.SubElement(packages, "package", {"name": package_name})
                ET.SubElement(package, "classes")
            classes = package.find("classes")
            class_element = ET.SubElement(
                classes,
                "class",
                {
                    "name": Path(name).stem,
                    "filename": name,
                    "line-rate": str(
                        ((record.lines_covered / record.lines_total) if record.lines_total else 0.0)
                    ),
                    "branch-rate": str(
                        ((record.branches_covered / record.branches_total) if record.branches_total else 0.0)
                    ),
                    "mcdc-valid": str(record.mcdc_total),
                    "mcdc-covered": str(record.mcdc_covered),
                    "mcdc-rate": str(
                        ((record.mcdc_covered / record.mcdc_total) if record.mcdc_total else 0.0)
                    ),
                },
            )
            lines = ET.SubElement(class_element, "lines")
            for line_number, hits in sorted(record.line_hits.items()):
                ET.SubElement(lines, "line", {"number": str(line_number), "hits": str(hits)})
        ET.ElementTree(root).write(self.output_dir / "coverage.xml", encoding="utf8", xml_declaration=True)

    def _write_html(self, collection: CoverageCollection) -> None:
        summary = collection.summary
        rows = []
        for name, record in sorted(collection.records.items()):
            file_summary = self._file_summary(record)
            rows.append(
                "<tr>"
                f"<td>{html.escape(name)}</td>"
                f"<td>{file_summary['statement_coverage'] if file_summary['statement_coverage'] is not None else 'N A'}</td>"
                f"<td>{file_summary['branch_coverage'] if file_summary['branch_coverage'] is not None else 'N A'}</td>"
                f"<td>{file_summary['mcdc_coverage'] if file_summary['mcdc_coverage'] is not None else 'N A'}</td>"
                "</tr>"
            )
        html_text = """<!doctype html>
<html><head><meta charset="utf8"><title>Measured Coverage Report</title>
<style>body{{font-family:Arial,sans-serif;margin:2rem}}table{{border-collapse:collapse;width:100%}}th,td{{border:1px solid #bbb;padding:.4rem;text-align:left}}</style>
</head><body>
<h1>Measured Coverage Report</h1>
<p>Backend: {backend}</p>
<p>Statement coverage: {statement}</p>
<p>Decision coverage: {decision}</p>
<p>MC/DC coverage: {mcdc}</p>
<p>MC/DC status: {mcdc_status}</p>
<table><thead><tr><th>Source</th><th>Statement</th><th>Decision</th><th>MC/DC</th></tr></thead><tbody>{rows}</tbody></table>
</body></html>
""".format(
            backend=html.escape(collection.backend),
            statement=summary["statement_coverage"] if summary["statement_coverage"] is not None else "N A",
            decision=summary["decision_coverage"] if summary["decision_coverage"] is not None else "N A",
            mcdc=summary["mcdc_coverage"] if summary["mcdc_coverage"] is not None else "N A",
            mcdc_status=html.escape(str(summary["mcdc_status"])),
            rows="".join(rows),
        )
        (self.output_dir / "coverage.html").write_text(html_text)


def collect_coverage(build_dir: Path, source_dir: Path, output_dir: Path) -> CoverageCollection:
    return CoverageCollector(build_dir, source_dir, output_dir).collect()


def main() -> int:
    parser = argparse.ArgumentParser(description="Collect measured structural coverage")
    parser.add_argument("--build-dir", required=True)
    parser.add_argument("--source-dir", required=True)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()
    try:
        collection = collect_coverage(
            Path(args.build_dir), Path(args.source_dir), Path(args.output_dir)
        )
    except CoverageCollectionError as error:
        print(f"Coverage collection failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(collection.summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
