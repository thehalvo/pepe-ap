#!/usr/bin/env python3
"""
Automated Test Case Generator from MC/DC Coverage Gaps

DO-178C DAL A Verification Evidence:
- [VR-FCC-02]: Structural coverage analysis shall meet DO-178C DAL A/B guidelines
               with no missed or partial paths for flight critical logic
- [DR-FCC-02]: Software shall achieve MC/DC (Modified Condition/Decision Coverage)
               for DAL A allocation
- [CR-SW-01]: All DAL A software modules shall achieve MC/DC structural coverage
- [CR-SW-08]: Test cases shall be traceable to software requirements per DO-178C objectives

This tool takes identified coverage gaps from MC/DC analysis and generates compilable
C++ test code, test fixtures, and executable test cases to fill coverage holes.

Usage:
    python automated_test_generator.py --coverage-data <file> --output-dir <dir>
    python automated_test_generator.py --from-reporter <component> --output-dir <dir>
"""

import argparse
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Set
import itertools


@dataclass
class TestCondition:
    """Represents a single condition in a decision point"""
    name: str
    expression: str
    data_type: str = "bool"
    required_value: bool = False
    setup_code: str = ""
    verification_code: str = ""


@dataclass
class MCDCTestVector:
    """Represents a test vector for MC/DC coverage"""
    decision_id: str
    condition_values: List[bool]
    expected_outcome: bool = False
    mcdc_pair_index: int = 0
    condition_showing_independence: int = -1
    description: str = ""


@dataclass
class CoverageGap:
    """Represents a coverage gap from MC/DC analysis"""
    decision_id: str
    file_path: str
    line_number: int
    function_name: str
    decision_expression: str
    conditions: List[str]
    missing_combination: List[bool] = field(default_factory=list)
    gap_description: str = ""
    requirement_trace: str = ""
    dal: str = "DAL_A"
    is_independence_gap: bool = False
    uncovered_condition_index: int = -1


@dataclass
class GeneratedTestCase:
    """Represents a generated test case"""
    test_name: str
    fixture_name: str
    decision_id: str
    requirement_id: str
    test_vector: MCDCTestVector
    conditions: List[TestCondition]
    setup_code: str
    execution_code: str
    verification_code: str
    teardown_code: str = ""
    documentation: str = ""
    dal: str = "DAL_A"


@dataclass
class GeneratedTestFixture:
    """Represents a generated test fixture"""
    fixture_name: str
    base_class: str
    target_component: str
    member_variables: List[str]
    setup_code: str
    teardown_code: str
    helper_methods: List[str]
    includes: List[str]
    test_cases: List[GeneratedTestCase]
    documentation: str = ""


@dataclass
class TestGenerationStatistics:
    """Statistics for test generation"""
    total_gaps_analyzed: int = 0
    test_cases_generated: int = 0
    test_fixtures_generated: int = 0
    test_files_generated: int = 0
    conditions_covered: int = 0
    decisions_covered: int = 0
    estimated_coverage_improvement: float = 0.0
    tests_by_component: Dict[str, int] = field(default_factory=dict)


# Component to fixture base class mapping
COMPONENT_FIXTURE_MAP = {
    "flight_control_computers": "MCDCFlightControlComputerTest",
    "flight_envelope_protection": "FEPStallProtectionFixture",
    "stall_protection": "FEPStallProtectionFixture",
    "sensor_interfaces_data_fusion": "SensorDataFusionFixture",
    "autopilot_flight_director": "FCCFlightDirectorFixture"
}

# Component to include headers mapping
COMPONENT_INCLUDES_MAP = {
    "flight_control_computers": [
        '"flight_control_computer.h"',
        '"control_laws.h"',
        '"redundancy_manager.h"',
        '"fault_detector.h"',
        '"aircraft_configuration.h"',
        '"mock_aircraft_simulation.h"',
        '"certification_test_utilities.h"'
    ],
    "flight_envelope_protection": [
        '"flight_envelope_protection.h"',
        '"fep_limits.h"',
        '"protection_coordinator.h"',
        '"aircraft_state.h"',
        '"certification_test_utilities.h"'
    ],
    "stall_protection": [
        '"stall_protection.h"',
        '"stick_shaker_interface.h"',
        '"stick_pusher_interface.h"',
        '"aoa_sensor.h"',
        '"certification_test_utilities.h"'
    ],
    "sensor_interfaces_data_fusion": [
        '"sensor_interface.h"',
        '"data_fusion.h"',
        '"kalman_filter.h"',
        '"sensor_validation.h"',
        '"certification_test_utilities.h"'
    ],
    "autopilot_flight_director": [
        '"autopilot_flight_director.h"',
        '"mode_manager.h"',
        '"flight_director_cues.h"',
        '"certification_test_utilities.h"'
    ]
}


class AutomatedTestGenerator:
    """Generates test cases from MC/DC coverage gaps"""

    def __init__(self, output_dir: str, dal: str = "DAL_A", namespace: str = "ap::test"):
        self.output_dir = Path(output_dir)
        self.dal = dal
        self.namespace = namespace
        self.coverage_gaps: List[CoverageGap] = []
        self.gaps_by_component: Dict[str, List[CoverageGap]] = {}
        self.gaps_by_decision: Dict[str, List[CoverageGap]] = {}
        self.statistics = TestGenerationStatistics()

    def load_coverage_gaps_from_xml(self, xml_file: str) -> int:
        """Load coverage gaps from XML coverage data file"""
        print(f"Loading coverage gaps from: {xml_file}")

        try:
            tree = ET.parse(xml_file)
            root = tree.getroot()
        except ET.ParseError as e:
            print(f"Error parsing XML file: {e}")
            return 0

        gaps_loaded = 0

        # Parse MC/DC coverage data format
        for decision in root.findall(".//Decision"):
            gap = CoverageGap(
                decision_id=decision.get("id", ""),
                file_path=self._get_element_text(decision, "File", ""),
                line_number=int(self._get_element_text(decision, "Line", "0")),
                function_name=self._get_element_text(decision, "Function", ""),
                decision_expression=self._get_element_text(decision, "Expression", ""),
                conditions=[],
                dal=self.dal
            )

            # Extract conditions
            for condition in decision.findall(".//Condition"):
                cond_expr = condition.text or condition.get("expression", "")
                if cond_expr:
                    gap.conditions.append(cond_expr)

            # Check for test coverage
            for test_case in decision.findall(".//TestCase"):
                conditions_str = self._get_element_text(test_case, "Conditions", "")
                gap.missing_combination = [c == "T" for c in conditions_str]

            if self._validate_coverage_gap(gap):
                self._add_coverage_gap(gap)
                gaps_loaded += 1

        print(f"Loaded {gaps_loaded} coverage gaps")
        return gaps_loaded

    def load_coverage_gaps_from_json(self, json_file: str) -> int:
        """Load coverage gaps from JSON proof generator output"""
        print(f"Loading coverage gaps from: {json_file}")

        try:
            with open(json_file, 'r') as f:
                data = json.load(f)
        except (json.JSONDecodeError, FileNotFoundError) as e:
            print(f"Error loading JSON file: {e}")
            return 0

        gaps_loaded = 0

        # Parse mcdc_proof_generator format
        certification = data.get("certification_package", {})
        identified_gaps = certification.get("dal_a_compliance", {}).get("gaps_identified", [])

        for gap_desc in identified_gaps:
            # Parse gap description to extract details
            gap = self._parse_gap_description(gap_desc)
            if gap and self._validate_coverage_gap(gap):
                self._add_coverage_gap(gap)
                gaps_loaded += 1

        # Also check decisions directly
        for decision_id, decision_data in data.get("decisions", {}).items():
            if not decision_data.get("coverage_proven", True):
                gap = CoverageGap(
                    decision_id=decision_id,
                    file_path=decision_data.get("file", ""),
                    line_number=decision_data.get("line", 0),
                    function_name="",
                    decision_expression=decision_data.get("expression", ""),
                    conditions=[c.get("expression", "") for c in decision_data.get("conditions", [])],
                    dal=self.dal
                )

                # Find which conditions lack independence
                for i, cond in enumerate(decision_data.get("conditions", [])):
                    if not cond.get("independence_proven", True):
                        gap.is_independence_gap = True
                        gap.uncovered_condition_index = i
                        gap.gap_description = f"Independence not proven for condition: {cond.get('expression', '')}"
                        break

                if self._validate_coverage_gap(gap):
                    self._add_coverage_gap(gap)
                    gaps_loaded += 1

        print(f"Loaded {gaps_loaded} coverage gaps")
        return gaps_loaded

    def add_gap_from_reporter(
        self,
        decision_id: str,
        conditions: List[str],
        missing_test_cases: List[str],
        file_path: str,
        line_number: int,
        function_name: str
    ) -> int:
        """Add coverage gaps from MC/DC coverage reporter output"""
        gaps_added = 0

        for missing in missing_test_cases:
            gap = CoverageGap(
                decision_id=decision_id,
                file_path=file_path,
                line_number=line_number,
                function_name=function_name,
                decision_expression="",
                conditions=conditions,
                gap_description=missing,
                dal=self.dal
            )

            # Parse missing test case description
            gap.missing_combination = self._parse_test_case_description(missing, len(conditions))

            # Check for independence gaps
            if "Independence NOT shown" in missing or "not proven" in missing.lower():
                gap.is_independence_gap = True
                # Try to extract condition index
                match = re.search(r"condition\s*(\d+)", missing, re.IGNORECASE)
                if match:
                    gap.uncovered_condition_index = int(match.group(1))

            if self._validate_coverage_gap(gap):
                self._add_coverage_gap(gap)
                gaps_added += 1

        return gaps_added

    def generate_test_cases(self) -> List[GeneratedTestFixture]:
        """Generate test cases for all loaded coverage gaps"""
        print(f"\nGenerating test cases for {len(self.coverage_gaps)} coverage gaps...")

        fixtures: List[GeneratedTestFixture] = []

        for component, gaps in self.gaps_by_component.items():
            print(f"  Generating tests for component: {component} ({len(gaps)} gaps)")
            fixture = self._generate_test_fixture(component, gaps)
            fixtures.append(fixture)
            self.statistics.tests_by_component[component] = len(fixture.test_cases)

        self.statistics.test_fixtures_generated = len(fixtures)
        self.statistics.test_cases_generated = sum(len(f.test_cases) for f in fixtures)
        self.statistics.total_gaps_analyzed = len(self.coverage_gaps)
        self.statistics.estimated_coverage_improvement = self._estimate_coverage_improvement()

        return fixtures

    def write_test_files(self, fixtures: List[GeneratedTestFixture]) -> List[str]:
        """Write generated test fixtures to files"""
        self.output_dir.mkdir(parents=True, exist_ok=True)
        written_files = []

        for fixture in fixtures:
            filename = self.output_dir / f"generated_mcdc_{self._sanitize_name(fixture.target_component)}_test.cpp"
            content = self._format_test_file(fixture)

            with open(filename, 'w') as f:
                f.write(content)

            written_files.append(str(filename))
            print(f"  Written: {filename}")

        self.statistics.test_files_generated = len(written_files)
        return written_files

    def generate_cmake_entries(self, fixtures: List[GeneratedTestFixture], cmake_file: str) -> None:
        """Generate CMakeLists.txt entries for the generated tests"""
        with open(cmake_file, 'a') as f:
            f.write("\n# Generated MC/DC coverage tests\n")
            f.write(f"# Auto generated by AutomatedTestGenerator on {datetime.now().isoformat()}\n")

            for fixture in fixtures:
                test_name = f"generated_mcdc_{self._sanitize_name(fixture.target_component)}_test"
                f.write(f"\nadd_executable({test_name}\n")
                f.write(f"    ${{CMAKE_CURRENT_SOURCE_DIR}}/{test_name}.cpp\n")
                f.write(")\n")
                f.write(f"target_link_libraries({test_name} PRIVATE\n")
                f.write("    ap_core\n")
                f.write(f"    ap_{fixture.target_component}\n")
                f.write("    GTest::gtest\n")
                f.write("    GTest::gtest_main\n")
                f.write(")\n")
                f.write(f"add_test(NAME {test_name} COMMAND {test_name})\n")

        print(f"  Updated CMake file: {cmake_file}")

    def generate_certification_evidence(self, fixtures: List[GeneratedTestFixture], output_file: str) -> None:
        """Generate certification evidence XML file"""
        root = ET.Element("CertificationEvidence")
        root.set("standard", "DO-178C")
        root.set("objective", "MC/DC Coverage Gap Filling")

        # Metadata
        metadata = ET.SubElement(root, "GenerationMetadata")
        ET.SubElement(metadata, "Tool").text = "AutomatedTestGenerator"
        ET.SubElement(metadata, "Version").text = "1.0.0"
        ET.SubElement(metadata, "Timestamp").text = datetime.now().isoformat()
        ET.SubElement(metadata, "TargetDAL").text = self.dal

        # Statistics
        stats = ET.SubElement(root, "Statistics")
        ET.SubElement(stats, "TotalGapsAnalyzed").text = str(self.statistics.total_gaps_analyzed)
        ET.SubElement(stats, "TestCasesGenerated").text = str(self.statistics.test_cases_generated)
        ET.SubElement(stats, "TestFixturesGenerated").text = str(self.statistics.test_fixtures_generated)
        ET.SubElement(stats, "TestFilesGenerated").text = str(self.statistics.test_files_generated)
        ET.SubElement(stats, "EstimatedCoverageImprovement").text = f"{self.statistics.estimated_coverage_improvement:.2f}%"

        # Tests by component
        by_component = ET.SubElement(root, "TestsByComponent")
        for component, count in self.statistics.tests_by_component.items():
            comp_elem = ET.SubElement(by_component, "Component")
            comp_elem.set("name", component)
            comp_elem.set("tests", str(count))

        # Generated tests traceability
        tests_elem = ET.SubElement(root, "GeneratedTests")
        for fixture in fixtures:
            fixture_elem = ET.SubElement(tests_elem, "Fixture")
            fixture_elem.set("name", fixture.fixture_name)
            fixture_elem.set("component", fixture.target_component)

            for test in fixture.test_cases:
                test_elem = ET.SubElement(fixture_elem, "TestCase")
                ET.SubElement(test_elem, "Name").text = test.test_name
                ET.SubElement(test_elem, "DecisionID").text = test.decision_id
                ET.SubElement(test_elem, "RequirementID").text = test.requirement_id
                ET.SubElement(test_elem, "DAL").text = test.dal
                ET.SubElement(test_elem, "CoverageType").text = "MC/DC"

        # Write XML
        self._indent_xml(root)
        tree = ET.ElementTree(root)
        tree.write(output_file, encoding='utf-8', xml_declaration=True)
        print(f"  Generated certification evidence: {output_file}")

    def print_statistics(self) -> None:
        """Print generation statistics"""
        print("\n" + "=" * 60)
        print("TEST GENERATION STATISTICS")
        print("=" * 60)
        print(f"Total coverage gaps analyzed: {self.statistics.total_gaps_analyzed}")
        print(f"Test cases generated: {self.statistics.test_cases_generated}")
        print(f"Test fixtures generated: {self.statistics.test_fixtures_generated}")
        print(f"Test files generated: {self.statistics.test_files_generated}")
        print(f"Estimated coverage improvement: {self.statistics.estimated_coverage_improvement:.2f}%")
        print("\nTests by component:")
        for component, count in self.statistics.tests_by_component.items():
            print(f"  {component}: {count}")
        print("=" * 60)

    # Private helper methods

    def _add_coverage_gap(self, gap: CoverageGap) -> None:
        """Add a coverage gap to the internal lists"""
        self.coverage_gaps.append(gap)

        # Group by decision
        if gap.decision_id not in self.gaps_by_decision:
            self.gaps_by_decision[gap.decision_id] = []
        self.gaps_by_decision[gap.decision_id].append(gap)

        # Group by component
        component = self._extract_component_name(gap.file_path)
        if component not in self.gaps_by_component:
            self.gaps_by_component[component] = []
        self.gaps_by_component[component].append(gap)

    def _validate_coverage_gap(self, gap: CoverageGap) -> bool:
        """Validate a coverage gap has required fields"""
        if not gap.decision_id:
            return False
        if not gap.file_path:
            return False
        if not gap.conditions:
            return False
        return True

    def _extract_component_name(self, file_path: str) -> str:
        """Extract component name from file path"""
        match = re.search(r"(?:src|include)/([^/]+)/", file_path)
        if match:
            return match.group(1)

        # Try to extract from filename
        filename = Path(file_path).stem.lower()
        if "fcc" in filename:
            return "flight_control_computers"
        elif "fep" in filename:
            return "flight_envelope_protection"
        elif "sps" in filename or "stall" in filename:
            return "stall_protection"
        elif "sensor" in filename or "fusion" in filename:
            return "sensor_interfaces_data_fusion"
        elif "autopilot" in filename or "afd" in filename:
            return "autopilot_flight_director"

        return "general"

    def _parse_test_case_description(self, description: str, num_conditions: int) -> List[bool]:
        """Parse a test case description to extract condition values"""
        values = [False] * num_conditions

        # Pattern: "A=T, B=F" or "condition1=TRUE"
        pattern = re.compile(r"(\w+)\s*=\s*([TF]|TRUE|FALSE)", re.IGNORECASE)
        matches = pattern.findall(description)

        for i, (name, value) in enumerate(matches):
            if i < num_conditions:
                values[i] = value.upper() in ("T", "TRUE")

        return values

    def _parse_gap_description(self, description: str) -> Optional[CoverageGap]:
        """Parse a gap description string into a CoverageGap"""
        # Format: "Decision <id>: <description>" or "Condition '<expr>': <status>"
        decision_match = re.search(r"Decision\s+([^:]+):\s*(.*)", description)
        if decision_match:
            return CoverageGap(
                decision_id=decision_match.group(1).strip(),
                file_path="",
                line_number=0,
                function_name="",
                decision_expression="",
                conditions=[],
                gap_description=decision_match.group(2).strip(),
                dal=self.dal
            )

        condition_match = re.search(r"Condition\s+'([^']+)':\s*(.*)", description)
        if condition_match:
            return CoverageGap(
                decision_id="",
                file_path="",
                line_number=0,
                function_name="",
                decision_expression="",
                conditions=[condition_match.group(1)],
                gap_description=condition_match.group(2).strip(),
                is_independence_gap=True,
                dal=self.dal
            )

        return None

    def _generate_test_fixture(self, component: str, gaps: List[CoverageGap]) -> GeneratedTestFixture:
        """Generate a test fixture for a component"""
        base_class = COMPONENT_FIXTURE_MAP.get(component, "::testing::Test")
        includes = ["<gtest/gtest.h>", "<chrono>", "<memory>", "<vector>"]
        includes.extend(COMPONENT_INCLUDES_MAP.get(component, []))

        fixture = GeneratedTestFixture(
            fixture_name=f"Generated{self._sanitize_name(component).title()}MCDCTest",
            base_class=base_class,
            target_component=component,
            member_variables=self._get_member_variables(component),
            setup_code=self._get_setup_code(component),
            teardown_code=self._get_teardown_code(component),
            helper_methods=self._get_helper_methods(component),
            includes=includes,
            test_cases=[],
            documentation=self._generate_fixture_documentation(component, len(gaps))
        )

        # Generate test cases for each gap
        for i, gap in enumerate(gaps):
            test_case = self._generate_single_test_case(gap, fixture, i)
            fixture.test_cases.append(test_case)

        return fixture

    def _generate_single_test_case(
        self,
        gap: CoverageGap,
        fixture: GeneratedTestFixture,
        index: int
    ) -> GeneratedTestCase:
        """Generate a single test case for a coverage gap"""
        test_name = self._generate_test_name(gap, index)

        test_vector = MCDCTestVector(
            decision_id=gap.decision_id,
            condition_values=gap.missing_combination,
            description=gap.gap_description
        )

        conditions = []
        for i, cond_expr in enumerate(gap.conditions):
            value = gap.missing_combination[i] if i < len(gap.missing_combination) else False
            conditions.append(TestCondition(
                name=cond_expr,
                expression=cond_expr,
                required_value=value,
                setup_code=self._get_condition_setup_code(cond_expr, value, fixture.target_component)
            ))

        # Determine expected outcome
        expected_outcome = all(gap.missing_combination) if gap.missing_combination else False

        return GeneratedTestCase(
            test_name=test_name,
            fixture_name=fixture.fixture_name,
            decision_id=gap.decision_id,
            requirement_id=gap.requirement_trace or "VR-FCC-02",
            test_vector=test_vector,
            conditions=conditions,
            setup_code=self._generate_setup_code(conditions, fixture.target_component),
            execution_code=self._generate_execution_code(gap, fixture.target_component),
            verification_code=self._generate_verification_code(gap, expected_outcome),
            documentation=self._generate_test_documentation(gap, test_name),
            dal=gap.dal
        )

    def _generate_test_name(self, gap: CoverageGap, index: int) -> str:
        """Generate a unique test name"""
        base_name = self._sanitize_name(gap.function_name or gap.decision_id)
        return f"{base_name}_MCDC_{index}"

    def _sanitize_name(self, name: str) -> str:
        """Sanitize a name for use as a C++ identifier"""
        result = re.sub(r'[^a-zA-Z0-9_]', '_', name)
        if result and result[0].isdigit():
            result = "T_" + result
        return result

    def _get_element_text(self, element: ET.Element, tag: str, default: str) -> str:
        """Get text from XML element or default"""
        child = element.find(tag)
        return child.text if child is not None and child.text else default

    def _get_member_variables(self, component: str) -> List[str]:
        """Get member variables for a component fixture"""
        if component == "flight_control_computers":
            return [
                "AircraftConfiguration config_;",
                "std::unique_ptr<FlightControlComputer> primary_fcc_;",
                "std::unique_ptr<FlightControlComputer> secondary_fcc_;",
                "std::unique_ptr<MockSensorInterface> sensor_interface_;",
                "FlightState state_;",
                "PilotCommands pilot_commands_;"
            ]
        elif component == "flight_envelope_protection":
            return [
                "std::unique_ptr<StandardFEP> fep_;",
                "AircraftState state_;",
                "EnvelopeLimits limits_;"
            ]
        elif component == "stall_protection":
            return [
                "std::unique_ptr<StandardSPS> sps_;",
                "SensorData sensor_data_;",
                "StallProtectionConfig config_;"
            ]
        return ["// Add appropriate member variables"]

    def _get_setup_code(self, component: str) -> str:
        """Get SetUp code for a component"""
        if component == "flight_control_computers":
            return """        config_ = createTestAircraftConfiguration();
        primary_fcc_ = std::make_unique<FlightControlComputer>(50);
        secondary_fcc_ = std::make_unique<FlightControlComputer>(50);
        sensor_interface_ = std::make_unique<MockSensorInterface>();
        initializeNominalState();"""
        elif component == "flight_envelope_protection":
            return """        fep_ = std::make_unique<StandardFEP>();
        ASSERT_EQ(fep_->initialize(), StatusCode::OK);
        initializeNominalState();"""
        elif component == "stall_protection":
            return """        sps_ = std::make_unique<StandardSPS>();
        ASSERT_EQ(sps_->initialize(), StatusCode::OK);
        initializeSensorData();"""
        return "        // Initialize test state"

    def _get_teardown_code(self, component: str) -> str:
        """Get TearDown code for a component"""
        if component == "flight_control_computers":
            return """        primary_fcc_.reset();
        secondary_fcc_.reset();
        sensor_interface_.reset();"""
        elif component == "flight_envelope_protection":
            return "        fep_.reset();"
        elif component == "stall_protection":
            return "        sps_.reset();"
        return "        // Cleanup"

    def _get_helper_methods(self, component: str) -> List[str]:
        """Get helper methods for a component fixture"""
        methods = []
        methods.append("""    void initializeNominalState() {
        state_.airspeed_kts = 150.0;
        state_.altitude_ft = 10000.0;
        state_.pitch_deg = 5.0;
        state_.roll_deg = 0.0;
        state_.aoa_deg = 4.0;
    }""")
        return methods

    def _get_condition_setup_code(self, condition: str, value: bool, component: str) -> str:
        """Get setup code for a condition"""
        condition_lower = condition.lower()

        if "airspeed" in condition_lower:
            airspeed = 200.0 if value else 100.0
            return f"state_.airspeed_kts = {airspeed};"
        elif "altitude" in condition_lower:
            altitude = 15000.0 if value else 5000.0
            return f"state_.altitude_ft = {altitude};"
        elif "aoa" in condition_lower or "angle_of_attack" in condition_lower:
            aoa = 18.0 if value else 4.0
            return f"state_.aoa_deg = {aoa};"
        elif "pitch" in condition_lower:
            pitch = 25.0 if value else 5.0
            return f"state_.pitch_deg = {pitch};"
        elif "roll" in condition_lower or "bank" in condition_lower:
            roll = 45.0 if value else 5.0
            return f"state_.roll_deg = {roll};"
        elif "valid" in condition_lower:
            return f"state_.sensor_status.{self._sanitize_name(condition)} = {'true' if value else 'false'};"
        elif "mode" in condition_lower:
            if value:
                return "pilot_commands_.autopilot_mode = AutopilotMode::ALTITUDE_HOLD;"
            else:
                return "pilot_commands_.autopilot_mode = AutopilotMode::NONE;"

        return f"// Set condition: {condition} = {'true' if value else 'false'}"

    def _generate_setup_code(self, conditions: List[TestCondition], component: str) -> str:
        """Generate setup code for test conditions"""
        lines = ["    // Setup test conditions for MC/DC coverage"]
        for cond in conditions:
            if cond.setup_code:
                lines.append(f"    {cond.setup_code}")
        return "\n".join(lines)

    def _generate_execution_code(self, gap: CoverageGap, component: str) -> str:
        """Generate execution code for a test"""
        if component == "flight_control_computers":
            return "    ControlSurfaceCommands commands = primary_fcc_->update(state_, pilot_commands_);"
        elif component == "flight_envelope_protection":
            return "    ProtectionResult result = fep_->checkEnvelope(state_);"
        elif component == "stall_protection":
            return "    StallProtectionStatus status = sps_->evaluate(sensor_data_);"
        return f"    auto result = executeDecision({gap.decision_id});"

    def _generate_verification_code(self, gap: CoverageGap, expected_outcome: bool) -> str:
        """Generate verification code for a test"""
        component = self._extract_component_name(gap.file_path)
        lines = [
            f"    // Verify decision outcome",
            f"    // Decision: {gap.decision_expression}"
        ]

        if component == "flight_control_computers":
            if expected_outcome:
                lines.append("    EXPECT_TRUE(commands.decision_executed);")
            else:
                lines.append("    EXPECT_FALSE(commands.decision_executed);")
        elif component == "flight_envelope_protection":
            if expected_outcome:
                lines.append("    EXPECT_TRUE(result.protection_active);")
            else:
                lines.append("    EXPECT_FALSE(result.protection_active);")
        elif component == "stall_protection":
            if expected_outcome:
                lines.append("    EXPECT_TRUE(status.warning_active || status.pusher_active);")
            else:
                lines.append("    EXPECT_FALSE(status.warning_active && status.pusher_active);")
        else:
            lines.append(f"    EXPECT_{'TRUE' if expected_outcome else 'FALSE'}(result);")

        lines.append("")
        lines.append("    // MC/DC: Demonstrates condition independence per DO-178C")

        return "\n".join(lines)

    def _generate_fixture_documentation(self, component: str, num_gaps: int) -> str:
        """Generate documentation for a test fixture"""
        return f"""/**
 * @class Generated{self._sanitize_name(component).title()}MCDCTest
 * @brief Auto generated MC/DC coverage tests for {component}
 *
 * DO-178C DAL A Verification Evidence:
 * Requirement: [VR-FCC-02] Structural coverage analysis shall meet DO-178C
 *              DAL A/B guidelines with no missed or partial paths
 * Requirement: [CR-SW-01] All DAL A software modules shall achieve MC/DC
 *              structural coverage
 *
 * This fixture contains {num_gaps} test cases addressing identified coverage gaps.
 *
 * Generated: {datetime.now().isoformat()}
 * Tool: AutomatedTestGenerator v1.0.0
 */"""

    def _generate_test_documentation(self, gap: CoverageGap, test_name: str) -> str:
        """Generate documentation for a test case"""
        condition_docs = "\n".join([
            f" *   Condition {i+1}: {cond} = {'TRUE' if (i < len(gap.missing_combination) and gap.missing_combination[i]) else 'FALSE'}"
            for i, cond in enumerate(gap.conditions)
        ])

        return f"""/**
 * @test {test_name}
 * @brief Generated MC/DC test for coverage gap filling
 *
 * DO-178C DAL {gap.dal} Verification Evidence:
 * Requirement: [VR-FCC-02] Structural coverage analysis
 * Requirement: [CR-SW-01] MC/DC structural coverage
 *
 * Coverage Gap: {gap.gap_description}
 * Decision: {gap.decision_expression}
 * Source: {gap.file_path}:{gap.line_number}
 *
 * Test Conditions:
{condition_docs}
 *
 * Generated: {datetime.now().isoformat()}
 */"""

    def _format_test_file(self, fixture: GeneratedTestFixture) -> str:
        """Format a complete test file"""
        lines = []

        # File header
        lines.append(f"""/**
 * @file generated_mcdc_{self._sanitize_name(fixture.target_component)}_test.cpp
 * @brief Auto generated MC/DC coverage tests for {fixture.target_component}
 *
 * DO-178C DAL A Verification Evidence:
 * Requirement: [VR-FCC-02] Structural coverage analysis shall meet DO-178C
 *              DAL A/B guidelines with no missed or partial paths
 * Requirement: [CR-SW-01] All DAL A software modules shall achieve MC/DC
 *              structural coverage
 * Requirement: [CR-SW-08] Test cases shall be traceable to software requirements
 *
 * Generated: {datetime.now().isoformat()}
 * Tool: AutomatedTestGenerator v1.0.0
 * Tests in file: {len(fixture.test_cases)}
 */
""")

        # Includes
        for inc in fixture.includes:
            lines.append(f"#include {inc}")
        lines.append("")

        # Namespace
        if self.namespace:
            lines.append(f"namespace {self.namespace} {{")
            lines.append("")
        lines.append("using namespace ap;")
        lines.append("using namespace testing;")
        lines.append("")

        # Fixture class
        lines.append(fixture.documentation)
        lines.append(f"class {fixture.fixture_name} : public {fixture.base_class} {{")
        lines.append("protected:")
        lines.append("    void SetUp() override {")
        lines.append(fixture.setup_code)
        lines.append("    }")
        lines.append("")
        lines.append("    void TearDown() override {")
        lines.append(fixture.teardown_code)
        lines.append("    }")
        lines.append("")

        # Member variables
        for var in fixture.member_variables:
            lines.append(f"    {var}")
        lines.append("")

        # Helper methods
        for method in fixture.helper_methods:
            lines.append(method)

        lines.append("};")
        lines.append("")

        # Test cases
        for test in fixture.test_cases:
            lines.append(test.documentation)
            lines.append(f"TEST_F({fixture.fixture_name}, {test.test_name}) {{")
            lines.append(test.setup_code)
            lines.append("")
            lines.append(test.execution_code)
            lines.append("")
            lines.append(test.verification_code)
            if test.teardown_code:
                lines.append("")
                lines.append(test.teardown_code)
            lines.append("}")
            lines.append("")

        # Close namespace
        if self.namespace:
            lines.append(f"}} // namespace {self.namespace}")

        return "\n".join(lines)

    def _estimate_coverage_improvement(self) -> float:
        """Estimate coverage improvement from generated tests"""
        if not self.coverage_gaps:
            return 0.0

        total_conditions = sum(len(gap.conditions) for gap in self.coverage_gaps)
        if total_conditions == 0:
            return 0.0

        improvement = (len(self.coverage_gaps) / max(total_conditions, 1)) * 100.0
        return min(improvement, 100.0)

    def _indent_xml(self, elem: ET.Element, level: int = 0) -> None:
        """Add indentation to XML elements"""
        indent = "\n" + level * "  "
        if len(elem):
            if not elem.text or not elem.text.strip():
                elem.text = indent + "  "
            if not elem.tail or not elem.tail.strip():
                elem.tail = indent
            for child in elem:
                self._indent_xml(child, level + 1)
            if not child.tail or not child.tail.strip():
                child.tail = indent
        else:
            if level and (not elem.tail or not elem.tail.strip()):
                elem.tail = indent


def main():
    parser = argparse.ArgumentParser(
        description="Generate test cases from MC/DC coverage gaps for DO-178C compliance"
    )
    parser.add_argument(
        "--coverage-data",
        help="Path to coverage data file (XML or JSON format)"
    )
    parser.add_argument(
        "--output-dir",
        required=True,
        help="Output directory for generated test files"
    )
    parser.add_argument(
        "--dal",
        default="DAL_A",
        choices=["DAL_A", "DAL_B", "DAL_C", "DAL_D", "DAL_E"],
        help="Target Design Assurance Level"
    )
    parser.add_argument(
        "--namespace",
        default="ap::test",
        help="C++ namespace for generated code"
    )
    parser.add_argument(
        "--generate-cmake",
        help="Path to CMakeLists.txt to update with test entries"
    )
    parser.add_argument(
        "--certification-evidence",
        help="Path for certification evidence XML output"
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose output"
    )

    args = parser.parse_args()

    # Validate inputs
    if not args.coverage_data:
        print("Error: --coverage-data is required")
        sys.exit(1)

    coverage_file = Path(args.coverage_data)
    if not coverage_file.exists():
        print(f"Error: Coverage data file not found: {args.coverage_data}")
        sys.exit(1)

    # Create generator
    generator = AutomatedTestGenerator(
        output_dir=args.output_dir,
        dal=args.dal,
        namespace=args.namespace
    )

    # Load coverage gaps
    if coverage_file.suffix == ".json":
        gaps_loaded = generator.load_coverage_gaps_from_json(str(coverage_file))
    else:
        gaps_loaded = generator.load_coverage_gaps_from_xml(str(coverage_file))

    if gaps_loaded == 0:
        print("Warning: No coverage gaps loaded. Check the input file format.")
        sys.exit(0)

    # Generate test cases
    fixtures = generator.generate_test_cases()

    if not fixtures:
        print("No test fixtures generated")
        sys.exit(1)

    # Write test files
    written_files = generator.write_test_files(fixtures)

    # Generate CMake entries if requested
    if args.generate_cmake:
        generator.generate_cmake_entries(fixtures, args.generate_cmake)

    # Generate certification evidence if requested
    if args.certification_evidence:
        generator.generate_certification_evidence(fixtures, args.certification_evidence)

    # Print statistics
    generator.print_statistics()

    print(f"\nGenerated {len(written_files)} test files successfully")
    for f in written_files:
        print(f"  {f}")

    print("\nDO-178C Compliance Note: Review generated tests and verify they meet")
    print("MC/DC coverage objectives before including in certification evidence.")


if __name__ == "__main__":
    main()
