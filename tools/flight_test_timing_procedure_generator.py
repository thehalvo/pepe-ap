#!/usr/bin/env python3
"""
Flight Test Timing Procedure Generator
CR-PT-03/CR-PT-04 Certification Evidence Generator

This tool generates flight test cards, execution procedures, and certification
reports for real-time timing verification during actual aircraft operation.

Requirements addressed:
- CR-PT-03: Flight test results shall demonstrate compliance with all real-time
            constraints under nominal conditions
- CR-PT-04: Flight test results shall demonstrate compliance with all real-time
            constraints under fault conditions

Usage:
    python3 flight_test_timing_procedure_generator.py --output test_cards
    python3 flight_test_timing_procedure_generator.py --generate-compliance-report
"""

import os
import json
import argparse
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional
import jinja2


class TimingRequirement:
    """Represents a timing requirement from the requirements specification"""

    def __init__(self, req_id: str, parameter: str, limit_ms: float,
                 description: str, dal_level: str, condition: str = "nominal"):
        self.req_id = req_id
        self.parameter = parameter
        self.limit_ms = limit_ms
        self.description = description
        self.dal_level = dal_level
        self.condition = condition


class FlightTestCard:
    """Represents a flight test card for timing verification"""

    def __init__(self, card_id: str, title: str, requirements: List[str]):
        self.card_id = card_id
        self.card_number = f"FT-TIM-{card_id[-3:]}"
        self.revision = "A"
        self.title = title
        self.requirements = requirements
        self.dal_level = "A"
        self.condition = "nominal"
        self.objective = ""

        self.altitude_range = (5000, 25000)
        self.airspeed_range = (180, 280)
        self.configuration = "CLEAN"
        self.weather = "VMC, light turbulence or less"
        self.visibility = 5.0
        self.time_of_day = "Daylight"

        self.equipment = []
        self.crew = []
        self.setup_steps = []
        self.execution_steps = []
        self.data_recording_steps = []
        self.completion_steps = []
        self.duration_minutes = 30
        self.repetitions = 3

        self.sample_rate_hz = 100
        self.required_parameters = []
        self.timing_parameters = []
        self.data_quality_percent = 99.0

        self.acceptance_criteria = []

        self.hazards = []
        self.mitigations = []
        self.abort_criteria = []
        self.recovery_procedure = ""
        self.chase_aircraft = False
        self.telemetry_required = True

        self.approved_by = ""
        self.approval_date = ""


class FlightTestTimingProcedureGenerator:
    """Generator for flight test timing procedure documentation"""

    def __init__(self):
        self.timing_requirements = self._load_timing_requirements()
        self.test_cards = {}
        self._create_standard_test_cards()

    def _load_timing_requirements(self) -> Dict[str, TimingRequirement]:
        """Load timing requirements from specification"""
        requirements = {
            "PR-FCC-01": TimingRequirement(
                "PR-FCC-01", "FCC_CYCLE_TIME", 20.0,
                "FCC iteration cycle time under all operating conditions",
                "A", "nominal"
            ),
            "PR-FCC-02": TimingRequirement(
                "PR-FCC-02", "LOOP_DELAY", 40.0,
                "Total loop delay from sensor input to actuator command",
                "A", "nominal"
            ),
            "PR-FCC-05": TimingRequirement(
                "PR-FCC-05", "CPU_UTILIZATION", 70.0,
                "Maximum CPU utilization at peak demand",
                "A", "worst_case"
            ),
            "PR-FEP-01": TimingRequirement(
                "PR-FEP-01", "FEP_RESPONSE_TIME", 200.0,
                "FEP envelope exceedance detection and override initiation",
                "A", "nominal"
            ),
            "PR-SP-01": TimingRequirement(
                "PR-SP-01", "STALL_WARNING_MARGIN", 5.0,
                "Stall warning activation margin (knots above stall)",
                "A", "nominal"
            ),
            "PR-SP-03": TimingRequirement(
                "PR-SP-03", "STICK_PUSHER_TIME", 1000.0,
                "Stick pusher activation after sustained critical AoA",
                "A", "nominal"
            ),
            "PR-AFDM-01": TimingRequirement(
                "PR-AFDM-01", "MODE_TRANSITION_TIME", 1000.0,
                "Autopilot mode engagement time after pilot selection",
                "B", "nominal"
            ),
            "PR-AFDM-03": TimingRequirement(
                "PR-AFDM-03", "ANNUNCIATION_LATENCY", 500.0,
                "Mode annunciation display update time",
                "B", "nominal"
            ),
            "PR-AFDM-05": TimingRequirement(
                "PR-AFDM-05", "OVERRIDE_DETECTION_TIME", 100.0,
                "Pilot override detection and response time",
                "B", "nominal"
            ),
            "SR-FCC-03": TimingRequirement(
                "SR-FCC-03", "SENSOR_MISMATCH_DETECTION", 100.0,
                "Sensor data discrepancy detection time",
                "A", "fault"
            ),
            "SR-FCC-06": TimingRequirement(
                "SR-FCC-06", "CHANNEL_FAILOVER_TIME", 200.0,
                "Channel failure detection and isolation time",
                "A", "fault"
            ),
            "SR-FCC-07": TimingRequirement(
                "SR-FCC-07", "FAILOVER_TRANSIENT", 2.0,
                "Maximum control surface deviation during failover (degrees)",
                "A", "fault"
            ),
            "SR-FCC-08": TimingRequirement(
                "SR-FCC-08", "WATCHDOG_DETECTION", 50.0,
                "Software lockup detection time",
                "A", "fault"
            ),
        }
        return requirements

    def _create_standard_test_cards(self):
        """Create standard timing test cards"""
        self._create_fcc_cycle_time_nominal()
        self._create_fcc_cycle_time_worst_case()
        self._create_loop_delay_test()
        self._create_fep_response_test()
        self._create_stall_protection_test()
        self._create_overspeed_protection_test()
        self._create_channel_failover_test()
        self._create_mode_transition_test()
        self._create_pilot_override_test()
        self._create_fault_detection_test()
        self._create_combined_stress_test()

    def _create_fcc_cycle_time_nominal(self):
        card = FlightTestCard(
            "TC-TIM-001",
            "FCC Cycle Time Verification: Nominal Conditions",
            ["PR-FCC-01", "VR-FCC-03", "CR-PT-03"]
        )
        card.objective = (
            "Verify FCC iteration cycle time remains within 20 ms limit under "
            "nominal operating conditions per PR-FCC-01 and CR-PT-03."
        )
        card.equipment = [
            "Flight Test Instrumentation System",
            "High resolution timing capture (1 ms or better)",
            "Telemetry downlink",
            "Data recording system"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer",
            "Telemetry Monitor"
        ]
        card.setup_steps = [
            "Verify all instrumentation systems operational and calibrated",
            "Verify telemetry link established with ground station",
            "Configure data recording for minimum 100 Hz sample rate",
            "Verify FCC software version matches test configuration",
            "Establish test area clearance with ATC"
        ]
        card.execution_steps = [
            "Stabilize aircraft at test altitude and airspeed",
            "Engage autopilot in ALT HOLD and HDG HOLD modes",
            "Start timing data recording",
            "Maintain steady level flight for 5 minutes minimum",
            "Execute gentle coordinated turns (15 deg bank) while recording",
            "Execute altitude changes (+/- 1000 ft) while recording",
            "Execute airspeed changes (+/- 20 kts) while recording",
            "Continue recording for 5 additional minutes in steady flight"
        ]
        card.data_recording_steps = [
            "Verify continuous recording of FCC cycle time parameter",
            "Verify recording of aircraft state parameters",
            "Verify telemetry data quality on ground station",
            "Log any data dropouts or anomalies"
        ]
        card.completion_steps = [
            "Stop data recording",
            "Verify data file integrity",
            "Download preliminary timing data for quick look analysis",
            "Document any test deviations"
        ]
        card.required_parameters = [
            "FCC_CYCLE_TIME", "FCC_CPU_UTILIZATION", "ALTITUDE", "AIRSPEED",
            "PITCH", "ROLL", "HEADING", "AOA", "AUTOPILOT_MODE"
        ]
        card.timing_parameters = [
            "FCC_CYCLE_TIME", "FCC_ITERATION_START", "FCC_ITERATION_END"
        ]
        card.acceptance_criteria = [{
            "id": "AC-001",
            "requirement": "PR-FCC-01",
            "parameter": "FCC_CYCLE_TIME",
            "type": "absolute_limit",
            "limit_ms": 20.0,
            "warning_ms": 18.0,
            "margin_percent": 10.0,
            "min_samples": 18000,
            "pass": "All FCC cycle times within 20 ms limit",
            "fail": "One or more FCC cycle times exceeded 20 ms limit",
            "critical": True
        }]
        card.hazards = [
            "Timing violation could affect flight control response",
            "Loss of data link could mask timing anomalies"
        ]
        card.mitigations = [
            "Test conducted in benign flight conditions",
            "Continuous telemetry monitoring for anomalies",
            "Prepared for immediate manual control takeover"
        ]
        card.abort_criteria = [
            "Any FCC cycle time exceeds 25 ms",
            "Loss of telemetry link",
            "Any abnormal aircraft behavior",
            "Weather deteriorates below VMC"
        ]
        card.recovery_procedure = "Disengage autopilot, assume manual control, return to base"

        self.test_cards[card.card_id] = card

    def _create_fcc_cycle_time_worst_case(self):
        card = FlightTestCard(
            "TC-TIM-002",
            "FCC Cycle Time Verification: Worst Case Load",
            ["PR-FCC-01", "PR-FCC-05", "VR-FCC-03", "CR-PT-04"]
        )
        card.condition = "worst_case"
        card.objective = (
            "Verify FCC iteration cycle time remains within 20 ms limit under "
            "worst case computational load conditions per PR-FCC-01, VR-FCC-03, and CR-PT-04."
        )
        card.sample_rate_hz = 200
        card.duration_minutes = 45
        card.equipment = [
            "Flight Test Instrumentation System",
            "High resolution timing capture (0.1 ms or better)",
            "CPU utilization monitor",
            "Telemetry downlink with high bandwidth",
            "Data recording system"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer",
            "Systems Engineer",
            "Telemetry Monitor"
        ]
        card.setup_steps = [
            "Configure FCC for maximum background processing load",
            "Enable all optional FCC computations",
            "Verify all sensor channels active at maximum rate",
            "Configure redundancy management for cross-check operations",
            "Verify timing instrumentation captures all subsystem contributions"
        ]
        card.execution_steps = [
            "Stabilize at test conditions with autopilot engaged",
            "Start timing data recording with CPU utilization monitoring",
            "Execute rapid mode transitions: ALT HOLD -> VS -> ALT HOLD",
            "Execute heading captures with bank angle approaching limits",
            "Command FEP stress conditions (approach envelope limits)",
            "Perform simultaneous multi-axis maneuvers",
            "Inject sensor noise to stress filtering algorithms",
            "Continue worst case operations for minimum 10 minutes"
        ]
        card.data_recording_steps = [
            "Record FCC cycle time with subsystem breakdown",
            "Record CPU utilization by function",
            "Record all sensor processing times",
            "Record inter-channel communication timing"
        ]
        card.completion_steps = [
            "Return to nominal conditions",
            "Verify data capture completeness",
            "Perform quick-look analysis of peak timing values",
            "Document peak CPU utilization observed"
        ]
        card.required_parameters = [
            "FCC_CYCLE_TIME", "FCC_CPU_UTILIZATION", "FCC_SENSOR_PROCESSING_TIME",
            "FCC_CONTROL_LAW_TIME", "FCC_OUTPUT_TIME", "ALTITUDE", "AIRSPEED",
            "PITCH", "ROLL", "HEADING", "AOA", "AUTOPILOT_MODE", "FEP_STATUS"
        ]
        card.timing_parameters = [
            "FCC_CYCLE_TIME", "FCC_SENSOR_PROCESSING_TIME",
            "FCC_CONTROL_LAW_TIME", "FCC_OUTPUT_TIME"
        ]
        card.acceptance_criteria = [
            {
                "id": "AC-002A",
                "requirement": "PR-FCC-01",
                "parameter": "FCC_CYCLE_TIME",
                "type": "absolute_limit",
                "limit_ms": 20.0,
                "warning_ms": 18.0,
                "margin_percent": 5.0,
                "min_samples": 36000,
                "pass": "All FCC cycle times within 20 ms limit under worst case load",
                "fail": "FCC cycle time exceeded 20 ms under worst case load",
                "critical": True
            },
            {
                "id": "AC-002B",
                "requirement": "PR-FCC-05",
                "parameter": "FCC_CPU_UTILIZATION",
                "type": "absolute_limit",
                "limit_ms": 70.0,
                "warning_ms": 65.0,
                "margin_percent": 10.0,
                "min_samples": 36000,
                "pass": "CPU utilization remained below 70% limit",
                "fail": "CPU utilization exceeded 70% limit",
                "critical": True
            }
        ]
        card.hazards = [
            "Worst case load could cause timing margins to be reduced",
            "Potential for unexpected system behavior under stress"
        ]
        card.mitigations = [
            "Continuous real-time monitoring of timing parameters",
            "Immediate abort capability with dedicated switch",
            "Test conducted at safe altitude with clear area"
        ]
        card.abort_criteria = [
            "FCC cycle time exceeds 22 ms",
            "CPU utilization exceeds 75%",
            "Any autopilot anomaly",
            "Loss of telemetry monitoring"
        ]
        card.recovery_procedure = "Disengage autopilot, return to nominal operations, return to base"

        self.test_cards[card.card_id] = card

    def _create_loop_delay_test(self):
        card = FlightTestCard(
            "TC-TIM-003",
            "FCC Loop Delay (Sensor to Actuator) Verification",
            ["PR-FCC-02", "IR-FCC-01", "IR-FCC-02", "CR-PT-03"]
        )
        card.objective = (
            "Verify total loop delay from sensor input to actuator command does not "
            "exceed 40 ms per PR-FCC-02 and CR-PT-03."
        )
        card.altitude_range = (8000, 15000)
        card.airspeed_range = (180, 250)
        card.duration_minutes = 25
        card.equipment = [
            "End-to-end timing measurement system",
            "Sensor input timestamp capture",
            "Actuator command timestamp capture",
            "Synchronized timing sources"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer"
        ]
        card.setup_steps = [
            "Calibrate end-to-end timing measurement system",
            "Verify synchronization between sensor and actuator timestamps",
            "Configure test instrumentation for latency capture"
        ]
        card.execution_steps = [
            "Stabilize in cruise flight with autopilot engaged",
            "Start latency measurement recording",
            "Execute control inputs that cause full processing chain activation",
            "Record latency for multiple sensor types (pitot, AOA, attitude)",
            "Exercise all control axes (pitch, roll, yaw)",
            "Record minimum 5 minutes of continuous data"
        ]
        card.data_recording_steps = [
            "Record sensor timestamp at acquisition",
            "Record actuator command timestamp at output",
            "Calculate end-to-end latency for each sample"
        ]
        card.completion_steps = [
            "Verify latency data completeness",
            "Perform statistical analysis of latency distribution"
        ]
        card.required_parameters = [
            "SENSOR_TIMESTAMP", "ACTUATOR_COMMAND_TIMESTAMP", "LOOP_DELAY",
            "ALTITUDE", "AIRSPEED"
        ]
        card.timing_parameters = ["LOOP_DELAY"]
        card.acceptance_criteria = [{
            "id": "AC-003",
            "requirement": "PR-FCC-02",
            "parameter": "LOOP_DELAY",
            "type": "absolute_limit",
            "limit_ms": 40.0,
            "warning_ms": 35.0,
            "margin_percent": 10.0,
            "min_samples": 15000,
            "pass": "All loop delays within 40 ms limit",
            "fail": "Loop delay exceeded 40 ms limit",
            "critical": True
        }]
        card.hazards = ["Excessive latency could affect control response"]
        card.mitigations = ["Test in benign conditions", "Continuous monitoring"]
        card.abort_criteria = ["Loop delay exceeds 50 ms", "Abnormal control feel"]
        card.recovery_procedure = "Disengage autopilot, manual control"

        self.test_cards[card.card_id] = card

    def _create_fep_response_test(self):
        card = FlightTestCard(
            "TC-TIM-004",
            "Flight Envelope Protection Response Time Verification",
            ["PR-FEP-01", "FR-FEP-05", "VR-FEP-04", "CR-PT-03"]
        )
        card.objective = (
            "Verify FEP detects envelope exceedance and initiates override commands "
            "within 200 ms per PR-FEP-01 and CR-PT-03."
        )
        card.altitude_range = (15000, 20000)
        card.airspeed_range = (150, 280)
        card.sample_rate_hz = 200
        card.duration_minutes = 45
        card.repetitions = 5
        card.equipment = [
            "FEP timing instrumentation",
            "Envelope limit detection timestamp capture",
            "Override command timestamp capture",
            "High-rate telemetry"
        ]
        card.crew = [
            "Test Pilot (experimental)",
            "Test Conductor",
            "Flight Test Engineer",
            "Safety Pilot"
        ]
        card.setup_steps = [
            "Brief crew on envelope approach procedures",
            "Verify FEP timing instrumentation operational",
            "Review abort procedures and safety limits"
        ]
        card.execution_steps = [
            "Establish test conditions at safe altitude",
            "Approach bank angle limit (30 degrees) at controlled rate",
            "Record FEP detection and intervention timing",
            "Recover to wings level",
            "Approach pitch limit at controlled rate",
            "Record FEP detection and intervention timing",
            "Approach speed limits (high and low speed)",
            "Record all FEP response times"
        ]
        card.data_recording_steps = [
            "Record envelope parameter at time of limit approach",
            "Record exact time FEP detects exceedance condition",
            "Record time override command is issued",
            "Calculate total response time"
        ]
        card.completion_steps = [
            "Return to normal flight envelope",
            "Verify all required test points completed",
            "Download timing data"
        ]
        card.required_parameters = [
            "FEP_LIMIT_DETECTION_TIME", "FEP_OVERRIDE_COMMAND_TIME", "FEP_RESPONSE_TIME",
            "BANK_ANGLE", "PITCH_ANGLE", "AOA", "AIRSPEED", "FEP_ACTIVE_LIMIT"
        ]
        card.timing_parameters = ["FEP_RESPONSE_TIME"]
        card.acceptance_criteria = [{
            "id": "AC-004",
            "requirement": "PR-FEP-01",
            "parameter": "FEP_RESPONSE_TIME",
            "type": "absolute_limit",
            "limit_ms": 200.0,
            "warning_ms": 180.0,
            "margin_percent": 10.0,
            "min_samples": 25,
            "pass": "All FEP responses within 200 ms",
            "fail": "FEP response exceeded 200 ms limit",
            "critical": True
        }]
        card.hazards = [
            "Envelope exceedance could cause loss of control",
            "Delayed FEP response could allow excessive excursion"
        ]
        card.mitigations = [
            "Approach limits at controlled rate with margin",
            "Safety pilot ready for immediate takeover",
            "Real-time telemetry monitoring",
            "Pre-briefed abort procedures"
        ]
        card.abort_criteria = [
            "FEP response exceeds 250 ms",
            "Envelope parameter exceeds limit by more than 10%",
            "Any unexpected aircraft behavior",
            "Pilot or FTE calls abort"
        ]
        card.recovery_procedure = "Immediate manual recovery to safe flight envelope"
        card.chase_aircraft = True

        self.test_cards[card.card_id] = card

    def _create_stall_protection_test(self):
        card = FlightTestCard(
            "TC-TIM-005",
            "Stall Protection System Timing Verification",
            ["PR-SP-01", "PR-SP-02", "PR-SP-03", "FR-SP-04", "CR-PT-03"]
        )
        card.objective = (
            "Verify stall protection system activates warnings and stick pusher "
            "within required time limits per PR-SP-01, PR-SP-03, and CR-PT-03."
        )
        card.altitude_range = (20000, 25000)
        card.airspeed_range = (100, 200)
        card.configuration = "Multiple configurations (CLEAN, FLAPS 10, FLAPS 20)"
        card.weather = "VMC, smooth air required"
        card.visibility = 10.0
        card.sample_rate_hz = 200
        card.duration_minutes = 60
        card.equipment = [
            "Stall protection timing instrumentation",
            "AOA sensor calibrated reference",
            "Stick shaker activation sensor",
            "Stick pusher force measurement",
            "High-rate data recorder"
        ]
        card.crew = [
            "Test Pilot (high AOA qualified)",
            "Test Conductor",
            "Flight Test Engineer",
            "Safety Pilot"
        ]
        card.setup_steps = [
            "Configure for stall approach test",
            "Verify stick shaker and pusher instrumentation",
            "Establish safe area with altitude margin"
        ]
        card.execution_steps = [
            "Establish level deceleration toward stall",
            "Record AOA as it approaches warning threshold",
            "Record time of stick shaker activation relative to AOA",
            "Continue deceleration toward critical AOA",
            "Record time of stick pusher activation if sustained exceedance",
            "Execute stall recovery",
            "Repeat for each configuration"
        ]
        card.data_recording_steps = [
            "Record AOA at 100+ Hz",
            "Record stick shaker activation discrete",
            "Record stick pusher command",
            "Calculate warning margin and response times"
        ]
        card.completion_steps = [
            "Return to normal flight envelope",
            "Verify all configurations tested",
            "Review timing data for compliance"
        ]
        card.required_parameters = [
            "AOA", "STALL_WARNING_ACTIVE", "STICK_SHAKER_ACTIVE", "STICK_PUSHER_COMMAND",
            "AIRSPEED", "ALTITUDE", "CONFIGURATION", "SPS_RESPONSE_TIME"
        ]
        card.timing_parameters = [
            "STALL_WARNING_TIME", "STICK_PUSHER_TIME", "SPS_RESPONSE_TIME"
        ]
        card.acceptance_criteria = [
            {
                "id": "AC-005A",
                "requirement": "PR-SP-01",
                "parameter": "STALL_WARNING_TIME",
                "type": "absolute_limit",
                "limit_ms": 100.0,
                "warning_ms": 80.0,
                "margin_percent": 20.0,
                "min_samples": 9,
                "pass": "Stall warning activates within 100 ms of threshold",
                "fail": "Stall warning delayed beyond 100 ms",
                "critical": True
            },
            {
                "id": "AC-005B",
                "requirement": "PR-SP-03",
                "parameter": "STICK_PUSHER_TIME",
                "type": "absolute_limit",
                "limit_ms": 1000.0,
                "warning_ms": 900.0,
                "margin_percent": 10.0,
                "min_samples": 9,
                "pass": "Stick pusher activates within 1 second of sustained exceedance",
                "fail": "Stick pusher delayed beyond 1 second",
                "critical": True
            }
        ]
        card.hazards = [
            "Stall could result in loss of control",
            "Delayed protection could allow departure from controlled flight"
        ]
        card.mitigations = [
            "High altitude with 10000+ ft recovery margin",
            "Smooth air conditions",
            "Gradual approach to stall",
            "Safety pilot with override capability"
        ]
        card.abort_criteria = [
            "Uncommanded wing drop",
            "Stick pusher fails to activate",
            "Any unusual aircraft behavior",
            "Below minimum recovery altitude"
        ]
        card.recovery_procedure = "Standard stall recovery: nose down, wings level, recover"
        card.chase_aircraft = True

        self.test_cards[card.card_id] = card

    def _create_overspeed_protection_test(self):
        card = FlightTestCard(
            "TC-TIM-006",
            "Overspeed Protection Timing Verification",
            ["PR-FEP-01", "PR-FEP-03", "FR-FEP-01", "CR-PT-03"]
        )
        card.objective = (
            "Verify overspeed protection responds within 200 ms when approaching VMO/MMO "
            "per PR-FEP-01, PR-FEP-03, and CR-PT-03."
        )
        card.altitude_range = (25000, 35000)
        card.airspeed_range = (220, 290)
        card.weather = "VMC, smooth air"
        card.visibility = 10.0
        card.duration_minutes = 30
        card.equipment = [
            "Overspeed protection timing instrumentation",
            "Calibrated airspeed reference",
            "FEP intervention timing capture"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer"
        ]
        card.setup_steps = [
            "Establish test altitude and configuration",
            "Verify overspeed protection instrumentation",
            "Brief acceleration and recovery procedures"
        ]
        card.execution_steps = [
            "Begin controlled acceleration toward VMO",
            "Record timing as airspeed approaches VMO minus 5 knots",
            "Record FEP intervention timing",
            "Recover to cruise speed",
            "Repeat at different altitudes for MMO approach"
        ]
        card.data_recording_steps = [
            "Record indicated and calibrated airspeed",
            "Record Mach number",
            "Record FEP detection and intervention times"
        ]
        card.completion_steps = [
            "Return to normal cruise",
            "Verify timing data quality"
        ]
        card.required_parameters = [
            "IAS", "CAS", "MACH", "FEP_OVERSPEED_DETECTION", "FEP_INTERVENTION_TIME"
        ]
        card.timing_parameters = ["FEP_INTERVENTION_TIME"]
        card.acceptance_criteria = [{
            "id": "AC-006",
            "requirement": "PR-FEP-01",
            "parameter": "FEP_INTERVENTION_TIME",
            "type": "absolute_limit",
            "limit_ms": 200.0,
            "warning_ms": 180.0,
            "margin_percent": 10.0,
            "min_samples": 9,
            "pass": "Overspeed protection responds within 200 ms",
            "fail": "Overspeed protection response exceeded 200 ms",
            "critical": True
        }]
        card.hazards = ["Overspeed could cause structural damage"]
        card.mitigations = ["Approach limits gradually", "Immediate recovery capability"]
        card.abort_criteria = ["Airspeed exceeds VMO", "Any structural indication"]
        card.recovery_procedure = "Power reduction, speed brakes, gentle pullup"

        self.test_cards[card.card_id] = card

    def _create_channel_failover_test(self):
        card = FlightTestCard(
            "TC-TIM-007",
            "FCC Channel Failover Timing Verification",
            ["SR-FCC-05", "SR-FCC-06", "SR-FCC-07", "VR-FCC-04", "CR-PT-04"]
        )
        card.condition = "fault"
        card.objective = (
            "Verify FCC channel failover completes within 200 ms with control surface "
            "transients not exceeding 2 degrees per SR-FCC-06, SR-FCC-07, and CR-PT-04."
        )
        card.altitude_range = (15000, 20000)
        card.airspeed_range = (200, 250)
        card.sample_rate_hz = 200
        card.duration_minutes = 40
        card.repetitions = 5
        card.equipment = [
            "FCC channel status monitoring",
            "Failover timing instrumentation",
            "Control surface position sensors",
            "Fault injection capability"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer",
            "Systems Engineer"
        ]
        card.setup_steps = [
            "Verify dual channel FCC operation",
            "Configure fault injection system",
            "Verify failover timing instrumentation"
        ]
        card.execution_steps = [
            "Establish stable cruise with autopilot engaged",
            "Start data recording",
            "Inject primary channel fault",
            "Record failover timing and control surface transients",
            "Verify secondary channel assumes control",
            "Recover and verify system health",
            "Repeat with different fault types"
        ]
        card.data_recording_steps = [
            "Record channel status discrete signals",
            "Record failover initiation and completion times",
            "Record all control surface positions during failover",
            "Record aircraft attitude during failover"
        ]
        card.completion_steps = [
            "Reset FCC to dual channel operation",
            "Verify system health",
            "Review failover timing data"
        ]
        card.required_parameters = [
            "FCC_CHANNEL_STATUS", "FAILOVER_TIME", "ELEVATOR_POSITION", "AILERON_POSITION",
            "RUDDER_POSITION", "PITCH", "ROLL", "YAW_RATE"
        ]
        card.timing_parameters = ["FAILOVER_TIME"]
        card.acceptance_criteria = [
            {
                "id": "AC-007A",
                "requirement": "SR-FCC-06",
                "parameter": "FAILOVER_TIME",
                "type": "absolute_limit",
                "limit_ms": 200.0,
                "warning_ms": 180.0,
                "margin_percent": 10.0,
                "min_samples": 15,
                "pass": "Failover completes within 200 ms",
                "fail": "Failover exceeded 200 ms limit",
                "critical": True
            },
            {
                "id": "AC-007B",
                "requirement": "SR-FCC-07",
                "parameter": "CONTROL_SURFACE_TRANSIENT",
                "type": "absolute_limit",
                "limit_ms": 2.0,
                "warning_ms": 1.5,
                "margin_percent": 25.0,
                "min_samples": 15,
                "pass": "Control surface transients within 2 degrees",
                "fail": "Control surface transient exceeded 2 degrees",
                "critical": True
            }
        ]
        card.hazards = [
            "Channel failure could affect control",
            "Transients during failover could cause attitude upset"
        ]
        card.mitigations = [
            "Test in benign flight conditions",
            "Prepared for manual takeover",
            "Limited transient acceptance criteria"
        ]
        card.abort_criteria = [
            "Control surface transient exceeds 3 degrees",
            "Failover does not complete",
            "Uncommanded attitude change"
        ]
        card.recovery_procedure = "Disengage autopilot, manual control, RTB"

        self.test_cards[card.card_id] = card

    def _create_mode_transition_test(self):
        card = FlightTestCard(
            "TC-TIM-008",
            "Autopilot Mode Transition Timing Verification",
            ["PR-AFDM-01", "PR-AFDM-02", "PR-AFDM-03", "SR-AFDM-04", "CR-PT-03"]
        )
        card.dal_level = "B"
        card.objective = (
            "Verify autopilot mode transitions complete within 1 second with annunciation "
            "updates within 0.5 seconds per PR-AFDM-01, PR-AFDM-03, and CR-PT-03."
        )
        card.altitude_range = (10000, 25000)
        card.time_of_day = "Any"
        card.sample_rate_hz = 50
        card.duration_minutes = 35
        card.repetitions = 2
        card.equipment = [
            "Mode transition timing instrumentation",
            "Annunciation capture system",
            "MCP input timestamp capture"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer"
        ]
        card.setup_steps = [
            "Configure mode transition timing capture",
            "Verify all autopilot modes available",
            "Brief mode transition sequence"
        ]
        card.execution_steps = [
            "Engage autopilot in basic modes",
            "Execute transitions between all mode pairs",
            "Record MCP input to mode active timing",
            "Record mode active to annunciation timing",
            "Record attitude transients during transitions"
        ]
        card.data_recording_steps = [
            "Record MCP input timestamp",
            "Record mode engaged timestamp",
            "Record annunciation update timestamp",
            "Record attitude during transitions"
        ]
        card.completion_steps = [
            "Complete all mode transition combinations",
            "Verify timing data completeness"
        ]
        card.required_parameters = [
            "MODE_SELECTION_TIME", "MODE_ENGAGED_TIME", "ANNUNCIATION_UPDATE_TIME",
            "AUTOPILOT_MODE", "PITCH", "ROLL"
        ]
        card.timing_parameters = [
            "MODE_TRANSITION_TIME", "ANNUNCIATION_LATENCY"
        ]
        card.acceptance_criteria = [
            {
                "id": "AC-008A",
                "requirement": "PR-AFDM-01",
                "parameter": "MODE_TRANSITION_TIME",
                "type": "absolute_limit",
                "limit_ms": 1000.0,
                "warning_ms": 900.0,
                "margin_percent": 10.0,
                "min_samples": 20,
                "pass": "Mode transitions complete within 1 second",
                "fail": "Mode transition exceeded 1 second limit",
                "critical": True
            },
            {
                "id": "AC-008B",
                "requirement": "PR-AFDM-03",
                "parameter": "ANNUNCIATION_LATENCY",
                "type": "absolute_limit",
                "limit_ms": 500.0,
                "warning_ms": 450.0,
                "margin_percent": 10.0,
                "min_samples": 20,
                "pass": "Annunciations update within 0.5 seconds",
                "fail": "Annunciation update exceeded 0.5 seconds",
                "critical": True
            }
        ]
        card.hazards = ["Mode transition anomaly could cause attitude upset"]
        card.mitigations = ["Gradual mode transitions", "Monitor attitude during transitions"]
        card.abort_criteria = ["Attitude change exceeds 5 degrees during transition"]
        card.recovery_procedure = "Disengage autopilot if abnormal"

        self.test_cards[card.card_id] = card

    def _create_pilot_override_test(self):
        card = FlightTestCard(
            "TC-TIM-009",
            "Pilot Override Detection Timing Verification",
            ["PR-AFDM-05", "FR-AFDM-06", "CR-PT-03"]
        )
        card.dal_level = "B"
        card.objective = (
            "Verify pilot override inputs are detected within 100 ms per PR-AFDM-05 "
            "and CR-PT-03."
        )
        card.altitude_range = (10000, 20000)
        card.airspeed_range = (180, 250)
        card.sample_rate_hz = 200
        card.duration_minutes = 25
        card.equipment = [
            "Control input force/position sensors",
            "Override detection timing capture",
            "Autopilot disconnect timing capture"
        ]
        card.crew = [
            "Test Pilot",
            "Flight Test Engineer"
        ]
        card.setup_steps = [
            "Configure override timing instrumentation",
            "Verify control input sensor calibration"
        ]
        card.execution_steps = [
            "Engage autopilot in various modes",
            "Apply deliberate control inputs to trigger override",
            "Record time from input force threshold to override detection",
            "Verify autopilot response to override",
            "Repeat for pitch, roll, and yaw axes"
        ]
        card.data_recording_steps = [
            "Record control input force and position",
            "Record override detection timestamp",
            "Record autopilot mode changes"
        ]
        card.completion_steps = [
            "Complete override tests for all axes",
            "Verify timing data quality"
        ]
        card.required_parameters = [
            "CONTROL_INPUT_FORCE", "OVERRIDE_DETECTED", "OVERRIDE_DETECTION_TIME",
            "AUTOPILOT_MODE"
        ]
        card.timing_parameters = ["OVERRIDE_DETECTION_TIME"]
        card.acceptance_criteria = [{
            "id": "AC-009",
            "requirement": "PR-AFDM-05",
            "parameter": "OVERRIDE_DETECTION_TIME",
            "type": "absolute_limit",
            "limit_ms": 100.0,
            "warning_ms": 90.0,
            "margin_percent": 10.0,
            "min_samples": 9,
            "pass": "Override detected within 100 ms",
            "fail": "Override detection exceeded 100 ms",
            "critical": True
        }]
        card.hazards = ["Delayed override detection could affect pilot authority"]
        card.mitigations = ["Clear control input threshold", "Monitor system response"]
        card.abort_criteria = ["Override not detected", "Unexpected autopilot behavior"]
        card.recovery_procedure = "Manual disconnect of autopilot"

        self.test_cards[card.card_id] = card

    def _create_fault_detection_test(self):
        card = FlightTestCard(
            "TC-TIM-010",
            "Fault Detection Timing Verification",
            ["SR-FCC-03", "SR-FCC-08", "VR-FCC-04", "CR-PT-04"]
        )
        card.condition = "fault"
        card.objective = (
            "Verify sensor and system faults are detected within 100 ms per SR-FCC-03, "
            "SR-FCC-08, and CR-PT-04."
        )
        card.altitude_range = (15000, 20000)
        card.airspeed_range = (200, 250)
        card.sample_rate_hz = 200
        card.duration_minutes = 35
        card.repetitions = 5
        card.equipment = [
            "Fault injection system",
            "Fault detection timing capture",
            "Alert/warning timing capture"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer",
            "Systems Engineer"
        ]
        card.setup_steps = [
            "Configure fault injection capabilities",
            "Verify fault detection instrumentation",
            "Brief fault injection sequence"
        ]
        card.execution_steps = [
            "Establish stable cruise",
            "Inject sensor data discrepancy (mismatch)",
            "Record fault detection timing",
            "Verify alert/warning activation",
            "Clear fault and verify recovery",
            "Repeat for different fault types"
        ]
        card.data_recording_steps = [
            "Record fault injection timestamp",
            "Record fault detection timestamp",
            "Record alert activation timestamp"
        ]
        card.completion_steps = [
            "Clear all injected faults",
            "Verify system health",
            "Review fault detection timing data"
        ]
        card.required_parameters = [
            "FAULT_INJECTION_TIME", "FAULT_DETECTION_TIME", "ALERT_ACTIVATION_TIME",
            "FAULT_TYPE", "SYSTEM_STATUS"
        ]
        card.timing_parameters = ["FAULT_DETECTION_TIME"]
        card.acceptance_criteria = [
            {
                "id": "AC-010A",
                "requirement": "SR-FCC-03",
                "parameter": "FAULT_DETECTION_TIME",
                "type": "absolute_limit",
                "limit_ms": 100.0,
                "warning_ms": 90.0,
                "margin_percent": 10.0,
                "min_samples": 15,
                "pass": "Faults detected within 100 ms",
                "fail": "Fault detection exceeded 100 ms",
                "critical": True
            },
            {
                "id": "AC-010B",
                "requirement": "SR-FCC-08",
                "parameter": "WATCHDOG_DETECTION_TIME",
                "type": "absolute_limit",
                "limit_ms": 50.0,
                "warning_ms": 45.0,
                "margin_percent": 10.0,
                "min_samples": 5,
                "pass": "Watchdog detects lockup within 50 ms",
                "fail": "Watchdog detection exceeded 50 ms",
                "critical": True
            }
        ]
        card.hazards = ["Undetected fault could affect flight control"]
        card.mitigations = [
            "Controlled fault injection",
            "Prepared for manual takeover",
            "Clear abort criteria"
        ]
        card.abort_criteria = [
            "Fault not detected",
            "Unexpected system behavior",
            "Loss of redundancy"
        ]
        card.recovery_procedure = "Clear faults, disengage autopilot if needed"

        self.test_cards[card.card_id] = card

    def _create_combined_stress_test(self):
        card = FlightTestCard(
            "TC-TIM-011",
            "Combined Stress Timing Verification",
            ["PR-FCC-01", "PR-FCC-02", "PR-FEP-01", "CR-PT-04"]
        )
        card.condition = "combined_stress"
        card.objective = (
            "Verify all timing requirements are met under combined stress conditions "
            "including high workload, turbulence, and degraded modes per CR-PT-04."
        )
        card.altitude_range = (10000, 25000)
        card.weather = "VMC, moderate turbulence acceptable"
        card.sample_rate_hz = 200
        card.duration_minutes = 60
        card.repetitions = 2
        card.equipment = [
            "Full flight test instrumentation suite",
            "All timing capture systems",
            "High bandwidth telemetry"
        ]
        card.crew = [
            "Test Pilot",
            "Test Conductor",
            "Flight Test Engineer",
            "Systems Engineer",
            "Safety Pilot"
        ]
        card.setup_steps = [
            "Configure for maximum system stress",
            "Enable all timing instrumentation",
            "Brief combined stress test sequence"
        ]
        card.execution_steps = [
            "Enter moderate turbulence conditions",
            "Execute rapid mode transitions",
            "Approach multiple envelope limits",
            "Inject sensor degradation",
            "Maintain operations for extended period",
            "Record all timing parameters throughout"
        ]
        card.data_recording_steps = [
            "Continuous recording of all timing parameters",
            "Recording of environmental conditions",
            "Recording of system status"
        ]
        card.completion_steps = [
            "Exit stress conditions",
            "Verify system recovery",
            "Review timing data for compliance"
        ]
        card.required_parameters = [
            "FCC_CYCLE_TIME", "LOOP_DELAY", "FEP_RESPONSE_TIME", "CPU_UTILIZATION",
            "ALTITUDE", "AIRSPEED", "TURBULENCE_INTENSITY"
        ]
        card.timing_parameters = [
            "FCC_CYCLE_TIME", "LOOP_DELAY", "FEP_RESPONSE_TIME"
        ]
        card.acceptance_criteria = [{
            "id": "AC-011",
            "requirement": "CR-PT-04",
            "parameter": "ALL_TIMING_PARAMETERS",
            "type": "zero_violations",
            "limit_ms": 0.0,
            "warning_ms": 0.0,
            "margin_percent": 5.0,
            "min_samples": 72000,
            "pass": "All timing parameters within limits under combined stress",
            "fail": "Timing violation detected under combined stress",
            "critical": True
        }]
        card.hazards = ["Combined stress could reveal latent timing issues"]
        card.mitigations = [
            "Gradual stress buildup",
            "Real-time monitoring",
            "Prepared abort procedures"
        ]
        card.abort_criteria = [
            "Any timing violation",
            "Abnormal system behavior",
            "Crew judgment"
        ]
        card.recovery_procedure = "Reduce stress, recover to normal operations"
        card.chase_aircraft = True

        self.test_cards[card.card_id] = card

    def generate_test_card_document(self, card: FlightTestCard, output_path: str):
        """Generate a single test card document"""
        template = """================================================================================
                    FLIGHT TEST TIMING PROCEDURE CARD
================================================================================

Test Card Number: {{ card.card_number }}
Test Card ID: {{ card.card_id }}
Revision: {{ card.revision }}
Title: {{ card.title }}
DAL Level: {{ card.dal_level }}
Test Condition: {{ card.condition }}

OBJECTIVE
--------------------------------------------------------------------------------
{{ card.objective }}

REQUIREMENTS VERIFIED
--------------------------------------------------------------------------------
{% for req in card.requirements %}
  - {{ req }}
{% endfor %}

TEST CONFIGURATION
--------------------------------------------------------------------------------
  Altitude Range: {{ card.altitude_range[0] }} to {{ card.altitude_range[1] }} ft
  Airspeed Range: {{ card.airspeed_range[0] }} to {{ card.airspeed_range[1] }} kts
  Aircraft Configuration: {{ card.configuration }}
  Weather Requirements: {{ card.weather }}
  Minimum Visibility: {{ card.visibility }} SM
  Time of Day: {{ card.time_of_day }}

  Equipment Required:
{% for eq in card.equipment %}
    - {{ eq }}
{% endfor %}

  Crew Required:
{% for crew in card.crew %}
    - {{ crew }}
{% endfor %}

TEST PROCEDURE
--------------------------------------------------------------------------------
Setup Steps:
{% for step in card.setup_steps %}
  {{ loop.index }}. {{ step }}
{% endfor %}

Execution Steps:
{% for step in card.execution_steps %}
  {{ loop.index }}. {{ step }}
{% endfor %}

Data Recording Steps:
{% for step in card.data_recording_steps %}
  {{ loop.index }}. {{ step }}
{% endfor %}

Completion Steps:
{% for step in card.completion_steps %}
  {{ loop.index }}. {{ step }}
{% endfor %}

Estimated Duration: {{ card.duration_minutes }} minutes
Required Repetitions: {{ card.repetitions }}

DATA REQUIREMENTS
--------------------------------------------------------------------------------
  Minimum Sample Rate: {{ card.sample_rate_hz }} Hz
  Minimum Data Quality: {{ card.data_quality_percent }}%
  Required Parameters:
{% for param in card.required_parameters %}
    - {{ param }}
{% endfor %}
  Timing Parameters:
{% for param in card.timing_parameters %}
    - {{ param }}
{% endfor %}

ACCEPTANCE CRITERIA
--------------------------------------------------------------------------------
{% for criterion in card.acceptance_criteria %}
  {{ criterion.id }}: {{ criterion.parameter }}
    Requirement: {{ criterion.requirement }}
    Type: {{ criterion.type }}
    Limit: {{ criterion.limit_ms }} ms
    Warning Threshold: {{ criterion.warning_ms }} ms
    Pass: {{ criterion.pass }}
    Fail: {{ criterion.fail }}
    Critical: {{ "YES" if criterion.critical else "NO" }}

{% endfor %}

SAFETY CONSIDERATIONS
--------------------------------------------------------------------------------
Hazards:
{% for hazard in card.hazards %}
  - {{ hazard }}
{% endfor %}

Mitigations:
{% for mitigation in card.mitigations %}
  - {{ mitigation }}
{% endfor %}

Abort Criteria:
{% for abort in card.abort_criteria %}
  - {{ abort }}
{% endfor %}

Recovery Procedure: {{ card.recovery_procedure }}
Chase Aircraft Required: {{ "YES" if card.chase_aircraft else "NO" }}
Telemetry Monitoring Required: {{ "YES" if card.telemetry_required else "NO" }}

APPROVALS
--------------------------------------------------------------------------------
Approved By: {{ card.approved_by or "_________________" }}
Approval Date: {{ card.approval_date or "_________________" }}

TEST EXECUTION RECORD
--------------------------------------------------------------------------------
Flight Number: _________________
Date: _________________
Test Pilot: _________________  Signature: _________________
Test Conductor: _________________  Signature: _________________
FTE: _________________  Signature: _________________

Actual Conditions:
  Altitude: _________ ft    Airspeed: _________ kts
  OAT: _________ C          Wind: _________ kts at _________ deg
  Turbulence: _________     Configuration: _________________

Test Result:  [ ] PASS  [ ] FAIL  [ ] INCOMPLETE

Deviations/Anomalies:
_______________________________________________________________________
_______________________________________________________________________
_______________________________________________________________________

================================================================================
                    END OF TEST CARD
================================================================================
"""
        jinja_template = jinja2.Template(template)
        rendered = jinja_template.render(card=card)

        with open(output_path, 'w') as f:
            f.write(rendered)

        print(f"Generated test card: {output_path}")

    def generate_all_test_cards(self, output_dir: str):
        """Generate all test card documents"""
        os.makedirs(output_dir, exist_ok=True)

        index_path = os.path.join(output_dir, "test_card_index.txt")
        with open(index_path, 'w') as f:
            f.write("Flight Test Timing Procedure Cards Index\n")
            f.write("CR-PT-03/CR-PT-04 Certification Evidence\n")
            f.write("=" * 80 + "\n\n")
            f.write(f"Generated: {datetime.now()}\n\n")
            f.write("Test Cards:\n\n")
            f.write(f"{'ID':<15} {'Title':<50} {'Condition':<15} {'DAL':<5}\n")
            f.write("-" * 85 + "\n")

            for card_id, card in sorted(self.test_cards.items()):
                f.write(f"{card.card_number:<15} {card.title[:48]:<50} {card.condition:<15} {card.dal_level:<5}\n")

                card_path = os.path.join(output_dir, f"{card.card_id}.txt")
                self.generate_test_card_document(card, card_path)

        print(f"Generated {len(self.test_cards)} test cards in: {output_dir}")

    def generate_compliance_report(self, output_file: str):
        """Generate CR-PT-03/CR-PT-04 compliance report"""
        html_content = """<!DOCTYPE html>
<html>
<head>
<title>Flight Test Timing Compliance Report</title>
<style>
body { font-family: Arial, sans-serif; margin: 40px; }
h1 { color: #333; }
h2 { color: #666; border-bottom: 1px solid #ccc; }
h3 { color: #888; }
table { border-collapse: collapse; width: 100%; margin: 20px 0; }
th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }
th { background-color: #4472C4; color: white; }
.nominal { background-color: #E2EFDA; }
.fault { background-color: #FCE4D6; }
.pass { background-color: #C6EFCE; }
.fail { background-color: #FFC7CE; }
</style>
</head>
<body>
<h1>Flight Test Timing Compliance Report</h1>
<p><strong>CR-PT-03/CR-PT-04 Certification Evidence</strong></p>
<p>Report Generated: """ + datetime.now().strftime("%Y-%m-%d %H:%M:%S") + """</p>

<h2>Executive Summary</h2>
<p>This report documents the flight test procedures for demonstrating compliance with
real-time timing requirements per CR-PT-03 (nominal conditions) and CR-PT-04 (fault conditions).</p>

<h2>Test Coverage Matrix</h2>
<table>
<tr>
<th>Requirement</th>
<th>Parameter</th>
<th>Limit</th>
<th>Test Card</th>
<th>Condition</th>
<th>DAL</th>
</tr>
"""
        for req_id, req in sorted(self.timing_requirements.items()):
            test_cards = [card for card in self.test_cards.values()
                         if req_id in card.requirements]
            if test_cards:
                for card in test_cards:
                    condition_class = "nominal" if card.condition == "nominal" else "fault"
                    html_content += f"""<tr class="{condition_class}">
<td>{req_id}</td>
<td>{req.parameter}</td>
<td>{req.limit_ms} ms</td>
<td>{card.card_number}</td>
<td>{card.condition}</td>
<td>{card.dal_level}</td>
</tr>
"""
            else:
                html_content += f"""<tr class="fail">
<td>{req_id}</td>
<td>{req.parameter}</td>
<td>{req.limit_ms} ms</td>
<td>No test card</td>
<td>N/A</td>
<td>{req.dal_level}</td>
</tr>
"""

        html_content += """</table>

<h2>Nominal Condition Tests (CR-PT-03)</h2>
<p>The following test cards verify timing compliance under nominal operating conditions:</p>
<table>
<tr>
<th>Test Card</th>
<th>Title</th>
<th>Requirements</th>
<th>Duration</th>
</tr>
"""
        for card in sorted(self.test_cards.values(), key=lambda c: c.card_id):
            if card.condition == "nominal":
                html_content += f"""<tr class="nominal">
<td>{card.card_number}</td>
<td>{card.title}</td>
<td>{', '.join(card.requirements)}</td>
<td>{card.duration_minutes} min</td>
</tr>
"""

        html_content += """</table>

<h2>Fault Condition Tests (CR-PT-04)</h2>
<p>The following test cards verify timing compliance under fault conditions:</p>
<table>
<tr>
<th>Test Card</th>
<th>Title</th>
<th>Requirements</th>
<th>Duration</th>
</tr>
"""
        for card in sorted(self.test_cards.values(), key=lambda c: c.card_id):
            if card.condition in ["fault", "worst_case", "combined_stress"]:
                html_content += f"""<tr class="fault">
<td>{card.card_number}</td>
<td>{card.title}</td>
<td>{', '.join(card.requirements)}</td>
<td>{card.duration_minutes} min</td>
</tr>
"""

        html_content += """</table>

<h2>Timing Requirements Summary</h2>
<table>
<tr>
<th>Requirement</th>
<th>Description</th>
<th>Limit</th>
<th>DAL</th>
</tr>
"""
        for req_id, req in sorted(self.timing_requirements.items()):
            html_content += f"""<tr>
<td>{req_id}</td>
<td>{req.description}</td>
<td>{req.limit_ms} ms</td>
<td>{req.dal_level}</td>
</tr>
"""

        html_content += """</table>

<h2>Certification Statement</h2>
<p>The flight test procedures defined in this report provide the operational test
framework for demonstrating compliance with CR-PT-03 and CR-PT-04 requirements.
Upon successful completion of all test cards with passing acceptance criteria,
certification credit may be claimed for real-time timing compliance.</p>

<p>This report bridges the gap between HIL timing validation and actual flight
test verification, providing the operational procedures necessary to generate
flight test certification evidence.</p>

</body>
</html>
"""

        with open(output_file, 'w') as f:
            f.write(html_content)

        print(f"Generated compliance report: {output_file}")

    def export_test_cards_json(self, output_file: str):
        """Export test cards to JSON format"""
        cards_data = []
        for card in self.test_cards.values():
            cards_data.append({
                "card_id": card.card_id,
                "card_number": card.card_number,
                "revision": card.revision,
                "title": card.title,
                "objective": card.objective,
                "requirements": card.requirements,
                "dal_level": card.dal_level,
                "condition": card.condition,
                "configuration": {
                    "altitude_range": card.altitude_range,
                    "airspeed_range": card.airspeed_range,
                    "aircraft_configuration": card.configuration,
                    "weather": card.weather,
                    "visibility": card.visibility,
                    "time_of_day": card.time_of_day
                },
                "equipment": card.equipment,
                "crew": card.crew,
                "procedure": {
                    "setup_steps": card.setup_steps,
                    "execution_steps": card.execution_steps,
                    "data_recording_steps": card.data_recording_steps,
                    "completion_steps": card.completion_steps,
                    "duration_minutes": card.duration_minutes,
                    "repetitions": card.repetitions
                },
                "data_requirements": {
                    "sample_rate_hz": card.sample_rate_hz,
                    "required_parameters": card.required_parameters,
                    "timing_parameters": card.timing_parameters,
                    "data_quality_percent": card.data_quality_percent
                },
                "acceptance_criteria": card.acceptance_criteria,
                "safety": {
                    "hazards": card.hazards,
                    "mitigations": card.mitigations,
                    "abort_criteria": card.abort_criteria,
                    "recovery_procedure": card.recovery_procedure,
                    "chase_aircraft": card.chase_aircraft,
                    "telemetry_required": card.telemetry_required
                }
            })

        with open(output_file, 'w') as f:
            json.dump(cards_data, f, indent=2)

        print(f"Exported test cards to: {output_file}")


def main():
    parser = argparse.ArgumentParser(
        description='Flight Test Timing Procedure Generator for CR-PT-03/CR-PT-04'
    )

    parser.add_argument(
        '--output', '-o',
        type=str,
        default='flight_test_timing_procedures',
        help='Output directory for test cards (default: flight_test_timing_procedures)'
    )

    parser.add_argument(
        '--generate-compliance-report',
        action='store_true',
        help='Generate CR-PT-03/CR-PT-04 compliance report'
    )

    parser.add_argument(
        '--export-json',
        action='store_true',
        help='Export test cards to JSON format'
    )

    parser.add_argument(
        '--card',
        type=str,
        help='Generate specific test card by ID (e.g., TC-TIM-001)'
    )

    args = parser.parse_args()

    generator = FlightTestTimingProcedureGenerator()

    os.makedirs(args.output, exist_ok=True)

    if args.card:
        if args.card in generator.test_cards:
            card = generator.test_cards[args.card]
            output_path = os.path.join(args.output, f"{args.card}.txt")
            generator.generate_test_card_document(card, output_path)
        else:
            print(f"Error: Test card {args.card} not found")
            print(f"Available cards: {', '.join(generator.test_cards.keys())}")
            return 1
    else:
        generator.generate_all_test_cards(args.output)

    if args.generate_compliance_report:
        report_path = os.path.join(args.output, "timing_compliance_report.html")
        generator.generate_compliance_report(report_path)

    if args.export_json:
        json_path = os.path.join(args.output, "test_cards.json")
        generator.export_test_cards_json(json_path)

    return 0


if __name__ == '__main__':
    exit(main())
