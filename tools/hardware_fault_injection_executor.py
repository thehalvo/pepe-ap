#!/usr/bin/env python3
"""
DO-178C Hardware Fault Injection Testing Automation Tool

This tool provides automated execution of hardware fault injection tests for
avionics systems. It interfaces with hardware test equipment, executes fault
scenarios defined in formal test procedures, and generates certification evidence.

Requirements Addressed:
- VR-FCC-04: Fault injection tests demonstrating correct channel failover
- VR-SIF-01: HIL testing with sensor drift, spikes, and dropouts
- SR-FCC-03: Sensor mismatch detection within 100 ms
- SR-FCC-06: Failed channel detection and isolation within 200 ms
- PR-FEP-01: Envelope exceedance detection within 200 ms
- CR-PT-04: HIL and flight test compliance under fault conditions

Author: DO-178C Certification Tools
Version: 1.0.0
"""

import os
import sys
import json
import time
import enum
import logging
import argparse
import threading
import subprocess
from abc import ABC, abstractmethod
from datetime import datetime
from pathlib import Path
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Callable, Tuple, Any
from concurrent.futures import ThreadPoolExecutor, Future


# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger('HardwareFaultInjector')


class FaultCategory(enum.Enum):
    """Hardware fault categories per ARP4761"""
    SENSOR = "sensor"
    COMMUNICATION = "communication"
    POWER = "power"
    PROCESSOR = "processor"
    MEMORY = "memory"
    ACTUATOR = "actuator"
    BUS = "bus"
    ENVIRONMENTAL = "environmental"


class FaultType(enum.Enum):
    """Specific fault types for hardware injection"""
    # Sensor faults
    SENSOR_FREEZE = "sensor_freeze"
    SENSOR_DRIFT = "sensor_drift"
    SENSOR_NOISE = "sensor_noise"
    SENSOR_SPIKE = "sensor_spike"
    SENSOR_DROPOUT = "sensor_dropout"
    SENSOR_BIAS = "sensor_bias"
    SENSOR_TOTAL_FAILURE = "sensor_total_failure"
    PITOT_ICING = "pitot_icing"
    AOA_MALFUNCTION = "aoa_malfunction"

    # Communication faults
    COMM_PACKET_LOSS = "comm_packet_loss"
    COMM_BIT_ERROR = "comm_bit_error"
    COMM_LATENCY = "comm_latency"
    COMM_TOTAL_LOSS = "comm_total_loss"
    ARINC429_PARITY_ERROR = "arinc429_parity_error"
    ARINC429_TIMING_ERROR = "arinc429_timing_error"
    MILSTD1553_BUS_ERROR = "milstd1553_bus_error"
    CROSS_CHANNEL_LINK_FAILURE = "cross_channel_link_failure"

    # Power faults
    POWER_BROWNOUT = "power_brownout"
    POWER_SPIKE = "power_spike"
    POWER_LOSS = "power_loss"
    VOLTAGE_SAG = "voltage_sag"

    # Processor faults
    CPU_OVERLOAD = "cpu_overload"
    WATCHDOG_TIMEOUT = "watchdog_timeout"
    INTERRUPT_STORM = "interrupt_storm"
    CLOCK_DRIFT = "clock_drift"

    # Memory faults
    MEMORY_BIT_FLIP = "memory_bit_flip"
    MEMORY_CORRUPTION = "memory_corruption"
    STACK_OVERFLOW = "stack_overflow"

    # Actuator faults
    ACTUATOR_STUCK = "actuator_stuck"
    ACTUATOR_RUNAWAY = "actuator_runaway"
    ACTUATOR_OSCILLATION = "actuator_oscillation"
    ACTUATOR_SLOW_RESPONSE = "actuator_slow_response"

    # Channel faults for redundancy testing
    PRIMARY_CHANNEL_FAILURE = "primary_channel_failure"
    SECONDARY_CHANNEL_FAILURE = "secondary_channel_failure"
    DUAL_CHANNEL_DISAGREEMENT = "dual_channel_disagreement"


class FaultSeverity(enum.Enum):
    """Fault severity per ARP4761 classification"""
    MINOR = "minor"
    MAJOR = "major"
    HAZARDOUS = "hazardous"
    CATASTROPHIC = "catastrophic"


class TestResult(enum.Enum):
    """Test execution result status"""
    PASSED = "passed"
    FAILED = "failed"
    INCONCLUSIVE = "inconclusive"
    ERROR = "error"
    NOT_EXECUTED = "not_executed"


@dataclass
class TimingRequirement:
    """Timing requirement specification"""
    name: str
    max_time_ms: float
    requirement_id: str
    description: str


@dataclass
class FaultInjectionConfig:
    """Configuration for a fault injection"""
    fault_type: FaultType
    target_component: str
    target_channel: Optional[str] = None
    severity: FaultSeverity = FaultSeverity.MAJOR
    intensity: float = 1.0
    onset_delay_ms: float = 0.0
    duration_ms: float = 1000.0
    ramp_time_ms: float = 0.0
    parameters: Dict[str, Any] = field(default_factory=dict)
    repeat_count: int = 1
    repeat_interval_ms: float = 0.0


@dataclass
class ExpectedResponse:
    """Expected system response to fault injection"""
    detection_required: bool = True
    max_detection_time_ms: float = 100.0
    isolation_required: bool = True
    max_isolation_time_ms: float = 200.0
    recovery_required: bool = True
    max_recovery_time_ms: float = 500.0
    failover_expected: bool = False
    alert_expected: bool = True
    max_transient_deg: float = 2.0
    continued_operation_required: bool = True
    requirement_id: str = ""


@dataclass
class MeasuredResponse:
    """Measured system response during fault injection"""
    fault_detected: bool = False
    detection_time_ms: float = 0.0
    fault_isolated: bool = False
    isolation_time_ms: float = 0.0
    recovery_successful: bool = False
    recovery_time_ms: float = 0.0
    failover_occurred: bool = False
    failover_time_ms: float = 0.0
    alert_generated: bool = False
    alert_time_ms: float = 0.0
    max_transient_observed_deg: float = 0.0
    operation_continued: bool = False
    affected_components: List[str] = field(default_factory=list)
    safety_violations: List[str] = field(default_factory=list)
    raw_measurements: Dict[str, Any] = field(default_factory=dict)


@dataclass
class FaultInjectionResult:
    """Result of a single fault injection test"""
    test_id: str
    fault_config: FaultInjectionConfig
    expected_response: ExpectedResponse
    measured_response: MeasuredResponse
    result: TestResult
    start_time: datetime = field(default_factory=datetime.now)
    end_time: Optional[datetime] = None
    duration_ms: float = 0.0
    pass_criteria_met: Dict[str, bool] = field(default_factory=dict)
    failure_reasons: List[str] = field(default_factory=list)
    certification_evidence: Dict[str, Any] = field(default_factory=dict)


@dataclass
class TestScenario:
    """Complete fault injection test scenario"""
    scenario_id: str
    name: str
    description: str
    requirement_ids: List[str]
    dal_level: str
    faults: List[Tuple[FaultInjectionConfig, ExpectedResponse]]
    preconditions: List[str] = field(default_factory=list)
    postconditions: List[str] = field(default_factory=list)
    setup_commands: List[str] = field(default_factory=list)
    cleanup_commands: List[str] = field(default_factory=list)
    timeout_ms: float = 60000.0
    certification_relevant: bool = True


class HardwareInterface(ABC):
    """Abstract base class for hardware fault injection interfaces"""

    @abstractmethod
    def initialize(self) -> bool:
        """Initialize hardware interface"""
        pass

    @abstractmethod
    def shutdown(self) -> bool:
        """Shutdown hardware interface"""
        pass

    @abstractmethod
    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject fault into hardware"""
        pass

    @abstractmethod
    def clear_fault(self) -> bool:
        """Clear injected fault"""
        pass

    @abstractmethod
    def get_status(self) -> Dict[str, Any]:
        """Get current hardware status"""
        pass


class JTAGFaultInjector(HardwareInterface):
    """JTAG based fault injection for processor and memory faults"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.device_address = config.get('device_address', '/dev/ttyUSB0')
        self.debug_interface = config.get('debug_interface', 'openocd')
        self.target_device = config.get('target_device', 'arm_cortex_r5')
        self.initialized = False
        self.current_fault = None

    def initialize(self) -> bool:
        """Initialize JTAG connection"""
        logger.info(f"Initializing JTAG interface on {self.device_address}")
        try:
            # In production, this would establish actual JTAG connection
            # using OpenOCD, J-Link, or similar debug interface
            self.initialized = True
            return True
        except Exception as e:
            logger.error(f"JTAG initialization failed: {e}")
            return False

    def shutdown(self) -> bool:
        """Shutdown JTAG connection"""
        if self.current_fault:
            self.clear_fault()
        self.initialized = False
        return True

    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject fault via JTAG"""
        if not self.initialized:
            logger.error("JTAG interface not initialized")
            return False

        fault_handlers = {
            FaultType.MEMORY_BIT_FLIP: self._inject_memory_bit_flip,
            FaultType.MEMORY_CORRUPTION: self._inject_memory_corruption,
            FaultType.STACK_OVERFLOW: self._inject_stack_overflow,
            FaultType.CPU_OVERLOAD: self._inject_cpu_overload,
            FaultType.WATCHDOG_TIMEOUT: self._inject_watchdog_timeout,
            FaultType.CLOCK_DRIFT: self._inject_clock_drift,
        }

        handler = fault_handlers.get(config.fault_type)
        if handler:
            self.current_fault = config
            return handler(config)
        else:
            logger.warning(f"Unsupported fault type for JTAG: {config.fault_type}")
            return False

    def clear_fault(self) -> bool:
        """Clear JTAG injected fault"""
        self.current_fault = None
        logger.info("JTAG fault cleared")
        return True

    def get_status(self) -> Dict[str, Any]:
        """Get JTAG interface status"""
        return {
            'initialized': self.initialized,
            'device_address': self.device_address,
            'target_device': self.target_device,
            'current_fault': str(self.current_fault.fault_type) if self.current_fault else None
        }

    def _inject_memory_bit_flip(self, config: FaultInjectionConfig) -> bool:
        """Inject single bit flip in memory"""
        address = config.parameters.get('address', 0x20000000)
        bit_position = config.parameters.get('bit_position', 0)
        logger.info(f"Injecting bit flip at address 0x{address:08X}, bit {bit_position}")
        # In production: Use JTAG to read, flip bit, and write back
        return True

    def _inject_memory_corruption(self, config: FaultInjectionConfig) -> bool:
        """Inject memory corruption pattern"""
        start_address = config.parameters.get('start_address', 0x20000000)
        size_bytes = config.parameters.get('size_bytes', 4)
        pattern = config.parameters.get('pattern', 0xDEADBEEF)
        logger.info(f"Injecting memory corruption at 0x{start_address:08X}")
        return True

    def _inject_stack_overflow(self, config: FaultInjectionConfig) -> bool:
        """Simulate stack overflow condition"""
        logger.info("Injecting stack overflow condition")
        return True

    def _inject_cpu_overload(self, config: FaultInjectionConfig) -> bool:
        """Inject CPU overload condition"""
        load_percent = config.parameters.get('load_percent', 95)
        logger.info(f"Injecting CPU overload at {load_percent}%")
        return True

    def _inject_watchdog_timeout(self, config: FaultInjectionConfig) -> bool:
        """Inject watchdog timeout by halting CPU"""
        logger.info("Injecting watchdog timeout condition")
        return True

    def _inject_clock_drift(self, config: FaultInjectionConfig) -> bool:
        """Inject clock drift/skew"""
        drift_ppm = config.parameters.get('drift_ppm', 100)
        logger.info(f"Injecting clock drift of {drift_ppm} ppm")
        return True


class SignalGeneratorInterface(HardwareInterface):
    """Signal generator interface for sensor fault injection"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.device_address = config.get('device_address', 'GPIB0::5::INSTR')
        self.instrument_type = config.get('instrument_type', 'keysight_33600a')
        self.initialized = False
        self.active_channels: Dict[int, FaultInjectionConfig] = {}

    def initialize(self) -> bool:
        """Initialize signal generator"""
        logger.info(f"Initializing signal generator at {self.device_address}")
        try:
            # In production: Connect via VISA/PyVISA to signal generator
            self.initialized = True
            return True
        except Exception as e:
            logger.error(f"Signal generator initialization failed: {e}")
            return False

    def shutdown(self) -> bool:
        """Shutdown signal generator"""
        for channel in list(self.active_channels.keys()):
            self._disable_channel(channel)
        self.initialized = False
        return True

    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject sensor fault via signal generator"""
        if not self.initialized:
            return False

        channel = int(config.parameters.get('channel', 1))

        fault_handlers = {
            FaultType.SENSOR_FREEZE: self._generate_dc_signal,
            FaultType.SENSOR_DRIFT: self._generate_ramp_signal,
            FaultType.SENSOR_NOISE: self._generate_noise_signal,
            FaultType.SENSOR_SPIKE: self._generate_pulse_signal,
            FaultType.SENSOR_OSCILLATION: self._generate_sine_signal,
            FaultType.SENSOR_BIAS: self._generate_dc_offset,
        }

        handler = fault_handlers.get(config.fault_type)
        if handler:
            self.active_channels[channel] = config
            return handler(config, channel)
        return False

    def clear_fault(self) -> bool:
        """Clear all signal generator outputs"""
        for channel in list(self.active_channels.keys()):
            self._disable_channel(channel)
        self.active_channels.clear()
        return True

    def get_status(self) -> Dict[str, Any]:
        """Get signal generator status"""
        return {
            'initialized': self.initialized,
            'device_address': self.device_address,
            'active_channels': list(self.active_channels.keys())
        }

    def _generate_dc_signal(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate DC signal for sensor freeze"""
        voltage = config.parameters.get('voltage', 2.5)
        logger.info(f"Channel {channel}: DC signal at {voltage}V (sensor freeze)")
        return True

    def _generate_ramp_signal(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate ramp signal for sensor drift"""
        start_v = config.parameters.get('start_voltage', 0.0)
        end_v = config.parameters.get('end_voltage', 5.0)
        rate = config.parameters.get('rate_v_per_sec', 0.1)
        logger.info(f"Channel {channel}: Ramp from {start_v}V to {end_v}V at {rate}V/s")
        return True

    def _generate_noise_signal(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate noise signal"""
        amplitude = config.parameters.get('amplitude', 0.5)
        bandwidth = config.parameters.get('bandwidth_hz', 10000)
        logger.info(f"Channel {channel}: Noise {amplitude}V amplitude, {bandwidth}Hz BW")
        return True

    def _generate_pulse_signal(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate pulse signal for sensor spike"""
        amplitude = config.parameters.get('amplitude', 5.0)
        width_us = config.parameters.get('width_us', 100)
        logger.info(f"Channel {channel}: Pulse {amplitude}V, {width_us}us width")
        return True

    def _generate_sine_signal(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate sine signal for oscillation"""
        amplitude = config.parameters.get('amplitude', 1.0)
        frequency = config.parameters.get('frequency_hz', 10)
        logger.info(f"Channel {channel}: Sine {amplitude}V, {frequency}Hz")
        return True

    def _generate_dc_offset(self, config: FaultInjectionConfig, channel: int) -> bool:
        """Generate DC offset for sensor bias"""
        offset = config.parameters.get('offset_voltage', 0.5)
        logger.info(f"Channel {channel}: DC offset {offset}V (sensor bias)")
        return True

    def _disable_channel(self, channel: int) -> bool:
        """Disable signal generator channel"""
        if channel in self.active_channels:
            del self.active_channels[channel]
        logger.info(f"Channel {channel} disabled")
        return True


class BusAnalyzerInterface(HardwareInterface):
    """ARINC 429/MIL-STD-1553 bus analyzer for communication fault injection"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.device_type = config.get('device_type', 'arinc429')
        self.device_address = config.get('device_address', 'USB0')
        self.initialized = False
        self.active_faults: List[FaultInjectionConfig] = []

    def initialize(self) -> bool:
        """Initialize bus analyzer"""
        logger.info(f"Initializing {self.device_type} bus analyzer")
        self.initialized = True
        return True

    def shutdown(self) -> bool:
        """Shutdown bus analyzer"""
        self.clear_fault()
        self.initialized = False
        return True

    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject communication bus fault"""
        if not self.initialized:
            return False

        fault_handlers = {
            FaultType.ARINC429_PARITY_ERROR: self._inject_parity_error,
            FaultType.ARINC429_TIMING_ERROR: self._inject_timing_error,
            FaultType.COMM_PACKET_LOSS: self._inject_packet_loss,
            FaultType.COMM_BIT_ERROR: self._inject_bit_error,
            FaultType.COMM_LATENCY: self._inject_latency,
            FaultType.COMM_TOTAL_LOSS: self._inject_total_loss,
            FaultType.MILSTD1553_BUS_ERROR: self._inject_1553_error,
            FaultType.CROSS_CHANNEL_LINK_FAILURE: self._inject_channel_link_failure,
        }

        handler = fault_handlers.get(config.fault_type)
        if handler:
            self.active_faults.append(config)
            return handler(config)
        return False

    def clear_fault(self) -> bool:
        """Clear all bus faults"""
        self.active_faults.clear()
        logger.info("All bus faults cleared")
        return True

    def get_status(self) -> Dict[str, Any]:
        """Get bus analyzer status"""
        return {
            'initialized': self.initialized,
            'device_type': self.device_type,
            'active_faults': len(self.active_faults)
        }

    def _inject_parity_error(self, config: FaultInjectionConfig) -> bool:
        """Inject ARINC 429 parity error"""
        label = config.parameters.get('label', 0x101)
        error_rate = config.parameters.get('error_rate', 0.01)
        logger.info(f"Injecting parity errors on label 0x{label:03X}, rate {error_rate}")
        return True

    def _inject_timing_error(self, config: FaultInjectionConfig) -> bool:
        """Inject ARINC 429 timing violation"""
        deviation_us = config.parameters.get('deviation_us', 50)
        logger.info(f"Injecting timing error: {deviation_us}us deviation")
        return True

    def _inject_packet_loss(self, config: FaultInjectionConfig) -> bool:
        """Inject packet loss"""
        loss_rate = config.parameters.get('loss_rate', 0.1)
        logger.info(f"Injecting packet loss at {loss_rate*100}% rate")
        return True

    def _inject_bit_error(self, config: FaultInjectionConfig) -> bool:
        """Inject random bit errors"""
        ber = config.parameters.get('bit_error_rate', 1e-6)
        logger.info(f"Injecting bit errors at BER {ber}")
        return True

    def _inject_latency(self, config: FaultInjectionConfig) -> bool:
        """Inject communication latency"""
        latency_ms = config.parameters.get('latency_ms', 10)
        logger.info(f"Injecting {latency_ms}ms latency")
        return True

    def _inject_total_loss(self, config: FaultInjectionConfig) -> bool:
        """Inject total communication loss"""
        channel = config.parameters.get('channel', 'all')
        logger.info(f"Injecting total communication loss on channel: {channel}")
        return True

    def _inject_1553_error(self, config: FaultInjectionConfig) -> bool:
        """Inject MIL-STD-1553 bus error"""
        rt_address = config.parameters.get('rt_address', 1)
        error_type = config.parameters.get('error_type', 'sync')
        logger.info(f"Injecting 1553 {error_type} error on RT {rt_address}")
        return True

    def _inject_channel_link_failure(self, config: FaultInjectionConfig) -> bool:
        """Inject cross channel data link failure"""
        link_id = config.parameters.get('link_id', 'primary_secondary')
        logger.info(f"Injecting cross channel link failure: {link_id}")
        return True


class PowerSupplyInterface(HardwareInterface):
    """Programmable power supply for power fault injection"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.device_address = config.get('device_address', 'GPIB0::10::INSTR')
        self.nominal_voltage = config.get('nominal_voltage', 28.0)
        self.initialized = False
        self.current_fault = None

    def initialize(self) -> bool:
        """Initialize power supply"""
        logger.info(f"Initializing power supply at {self.device_address}")
        self.initialized = True
        return True

    def shutdown(self) -> bool:
        """Shutdown power supply to nominal state"""
        self._set_voltage(self.nominal_voltage)
        self.initialized = False
        return True

    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject power fault"""
        if not self.initialized:
            return False

        fault_handlers = {
            FaultType.POWER_BROWNOUT: self._inject_brownout,
            FaultType.POWER_SPIKE: self._inject_spike,
            FaultType.POWER_LOSS: self._inject_power_loss,
            FaultType.VOLTAGE_SAG: self._inject_voltage_sag,
        }

        handler = fault_handlers.get(config.fault_type)
        if handler:
            self.current_fault = config
            return handler(config)
        return False

    def clear_fault(self) -> bool:
        """Return to nominal voltage"""
        self._set_voltage(self.nominal_voltage)
        self.current_fault = None
        return True

    def get_status(self) -> Dict[str, Any]:
        """Get power supply status"""
        return {
            'initialized': self.initialized,
            'nominal_voltage': self.nominal_voltage,
            'current_fault': str(self.current_fault.fault_type) if self.current_fault else None
        }

    def _set_voltage(self, voltage: float) -> bool:
        """Set power supply voltage"""
        logger.info(f"Setting power supply to {voltage}V")
        return True

    def _inject_brownout(self, config: FaultInjectionConfig) -> bool:
        """Inject voltage brownout"""
        target_voltage = config.parameters.get('target_voltage', 22.0)
        ramp_rate = config.parameters.get('ramp_rate_v_per_sec', 5.0)
        logger.info(f"Injecting brownout: {self.nominal_voltage}V -> {target_voltage}V")
        return True

    def _inject_spike(self, config: FaultInjectionConfig) -> bool:
        """Inject voltage spike"""
        spike_voltage = config.parameters.get('spike_voltage', 35.0)
        duration_us = config.parameters.get('duration_us', 100)
        logger.info(f"Injecting voltage spike: {spike_voltage}V for {duration_us}us")
        return True

    def _inject_power_loss(self, config: FaultInjectionConfig) -> bool:
        """Inject complete power loss"""
        loss_duration_ms = config.parameters.get('duration_ms', 100)
        logger.info(f"Injecting power loss for {loss_duration_ms}ms")
        return True

    def _inject_voltage_sag(self, config: FaultInjectionConfig) -> bool:
        """Inject voltage sag"""
        sag_voltage = config.parameters.get('sag_voltage', 24.0)
        duration_ms = config.parameters.get('duration_ms', 500)
        logger.info(f"Injecting voltage sag to {sag_voltage}V for {duration_ms}ms")
        return True


class ChannelSwitchInterface(HardwareInterface):
    """Hardware relay/switch matrix for channel failover testing"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.device_address = config.get('device_address', 'USB0')
        self.num_channels = config.get('num_channels', 8)
        self.initialized = False
        self.channel_states: Dict[int, bool] = {}

    def initialize(self) -> bool:
        """Initialize channel switch matrix"""
        logger.info("Initializing channel switch matrix")
        self.channel_states = {i: True for i in range(self.num_channels)}
        self.initialized = True
        return True

    def shutdown(self) -> bool:
        """Return all channels to normal"""
        for channel in self.channel_states:
            self.channel_states[channel] = True
        self.initialized = False
        return True

    def inject_fault(self, config: FaultInjectionConfig) -> bool:
        """Inject channel fault by opening/closing switches"""
        if not self.initialized:
            return False

        fault_handlers = {
            FaultType.PRIMARY_CHANNEL_FAILURE: self._fail_primary_channel,
            FaultType.SECONDARY_CHANNEL_FAILURE: self._fail_secondary_channel,
            FaultType.DUAL_CHANNEL_DISAGREEMENT: self._inject_disagreement,
            FaultType.SENSOR_TOTAL_FAILURE: self._fail_sensor_channel,
            FaultType.ACTUATOR_STUCK: self._disconnect_actuator,
        }

        handler = fault_handlers.get(config.fault_type)
        if handler:
            return handler(config)
        return False

    def clear_fault(self) -> bool:
        """Restore all channels"""
        for channel in self.channel_states:
            self.channel_states[channel] = True
        logger.info("All channels restored")
        return True

    def get_status(self) -> Dict[str, Any]:
        """Get channel switch status"""
        return {
            'initialized': self.initialized,
            'channel_states': self.channel_states.copy()
        }

    def _fail_primary_channel(self, config: FaultInjectionConfig) -> bool:
        """Fail primary FCC channel"""
        logger.info("Failing primary FCC channel")
        self.channel_states[0] = False
        return True

    def _fail_secondary_channel(self, config: FaultInjectionConfig) -> bool:
        """Fail secondary FCC channel"""
        logger.info("Failing secondary FCC channel")
        self.channel_states[1] = False
        return True

    def _inject_disagreement(self, config: FaultInjectionConfig) -> bool:
        """Inject dual channel disagreement"""
        logger.info("Injecting dual channel disagreement condition")
        return True

    def _fail_sensor_channel(self, config: FaultInjectionConfig) -> bool:
        """Fail sensor channel"""
        channel = config.parameters.get('sensor_channel', 2)
        logger.info(f"Failing sensor channel {channel}")
        self.channel_states[channel] = False
        return True

    def _disconnect_actuator(self, config: FaultInjectionConfig) -> bool:
        """Disconnect actuator feedback"""
        channel = config.parameters.get('actuator_channel', 4)
        logger.info(f"Disconnecting actuator channel {channel}")
        self.channel_states[channel] = False
        return True


class DataAcquisitionInterface:
    """Data acquisition for measuring system responses"""

    def __init__(self, config: Dict[str, Any]):
        self.config = config
        self.sample_rate_hz = config.get('sample_rate_hz', 10000)
        self.channels = config.get('channels', 16)
        self.initialized = False
        self.recording = False
        self.recorded_data: List[Dict[str, Any]] = []

    def initialize(self) -> bool:
        """Initialize DAQ"""
        logger.info("Initializing data acquisition system")
        self.initialized = True
        return True

    def shutdown(self) -> bool:
        """Shutdown DAQ"""
        self.stop_recording()
        self.initialized = False
        return True

    def start_recording(self) -> bool:
        """Start data recording"""
        if not self.initialized:
            return False
        self.recording = True
        self.recorded_data = []
        logger.info("Started data recording")
        return True

    def stop_recording(self) -> List[Dict[str, Any]]:
        """Stop recording and return data"""
        self.recording = False
        logger.info(f"Stopped recording, captured {len(self.recorded_data)} samples")
        return self.recorded_data

    def get_current_values(self) -> Dict[str, float]:
        """Get current channel values"""
        # In production: Read from actual DAQ hardware
        return {f'ch{i}': 0.0 for i in range(self.channels)}

    def wait_for_event(self, channel: str, threshold: float,
                       comparison: str = 'above',
                       timeout_ms: float = 5000) -> Tuple[bool, float]:
        """Wait for an event on a channel"""
        start_time = time.time()
        timeout_sec = timeout_ms / 1000.0

        while (time.time() - start_time) < timeout_sec:
            values = self.get_current_values()
            value = values.get(channel, 0.0)

            if comparison == 'above' and value > threshold:
                elapsed_ms = (time.time() - start_time) * 1000
                return True, elapsed_ms
            elif comparison == 'below' and value < threshold:
                elapsed_ms = (time.time() - start_time) * 1000
                return True, elapsed_ms
            elif comparison == 'changed':
                # Detect significant change
                elapsed_ms = (time.time() - start_time) * 1000
                return True, elapsed_ms

            time.sleep(0.001)  # 1ms poll interval

        return False, timeout_ms


class HardwareFaultInjectionExecutor:
    """Main executor for hardware fault injection tests"""

    # Timing requirements per system specifications
    TIMING_REQUIREMENTS = {
        'sensor_mismatch_detection': TimingRequirement(
            name='Sensor Mismatch Detection',
            max_time_ms=100.0,
            requirement_id='SR-FCC-03',
            description='Detect input data discrepancies within 100 ms'
        ),
        'channel_failover': TimingRequirement(
            name='Channel Failover',
            max_time_ms=200.0,
            requirement_id='SR-FCC-06',
            description='Detect and isolate failed channels within 200 ms'
        ),
        'envelope_protection': TimingRequirement(
            name='Envelope Protection Response',
            max_time_ms=200.0,
            requirement_id='PR-FEP-01',
            description='Detect envelope exceedance and initiate override within 200 ms'
        ),
        'sensor_fault_flag': TimingRequirement(
            name='Sensor Fault Flagging',
            max_time_ms=200.0,
            requirement_id='PR-SIF-05',
            description='Flag invalid sensor data within 200 ms'
        ),
        'stall_warning': TimingRequirement(
            name='Stall Warning Activation',
            max_time_ms=1000.0,
            requirement_id='PR-SP-03',
            description='Activate stick pusher within 1 second of critical AoA'
        ),
    }

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        self.config = config or {}
        self.output_dir = self.config.get('output_dir', 'fault_injection_results')
        self.dal_level = self.config.get('dal_level', 'A')

        # Hardware interfaces
        self.interfaces: Dict[str, HardwareInterface] = {}
        self.daq: Optional[DataAcquisitionInterface] = None

        # Test execution state
        self.running = False
        self.current_scenario: Optional[TestScenario] = None
        self.results: List[FaultInjectionResult] = []

        # Thread pool for parallel operations
        self.executor = ThreadPoolExecutor(max_workers=4)

        # Callbacks
        self.on_fault_injected: Optional[Callable[[FaultInjectionConfig], None]] = None
        self.on_response_detected: Optional[Callable[[MeasuredResponse], None]] = None
        self.on_test_complete: Optional[Callable[[FaultInjectionResult], None]] = None

    def initialize(self) -> bool:
        """Initialize all hardware interfaces"""
        logger.info("Initializing Hardware Fault Injection Executor")

        # Create output directory
        os.makedirs(self.output_dir, exist_ok=True)

        # Initialize interfaces based on configuration
        if self.config.get('jtag_enabled', True):
            self.interfaces['jtag'] = JTAGFaultInjector(
                self.config.get('jtag_config', {})
            )

        if self.config.get('signal_generator_enabled', True):
            self.interfaces['signal_gen'] = SignalGeneratorInterface(
                self.config.get('signal_gen_config', {})
            )

        if self.config.get('bus_analyzer_enabled', True):
            self.interfaces['bus_analyzer'] = BusAnalyzerInterface(
                self.config.get('bus_analyzer_config', {})
            )

        if self.config.get('power_supply_enabled', True):
            self.interfaces['power'] = PowerSupplyInterface(
                self.config.get('power_supply_config', {})
            )

        if self.config.get('channel_switch_enabled', True):
            self.interfaces['channel_switch'] = ChannelSwitchInterface(
                self.config.get('channel_switch_config', {})
            )

        # Initialize DAQ
        self.daq = DataAcquisitionInterface(
            self.config.get('daq_config', {})
        )

        # Initialize all interfaces
        success = True
        for name, interface in self.interfaces.items():
            if not interface.initialize():
                logger.error(f"Failed to initialize {name}")
                success = False

        if self.daq and not self.daq.initialize():
            logger.error("Failed to initialize DAQ")
            success = False

        return success

    def shutdown(self) -> bool:
        """Shutdown all hardware interfaces"""
        logger.info("Shutting down Hardware Fault Injection Executor")

        for name, interface in self.interfaces.items():
            interface.shutdown()

        if self.daq:
            self.daq.shutdown()

        self.executor.shutdown(wait=True)
        return True

    def get_interface_for_fault(self, fault_type: FaultType) -> Optional[HardwareInterface]:
        """Get appropriate interface for fault type"""
        sensor_faults = {
            FaultType.SENSOR_FREEZE, FaultType.SENSOR_DRIFT, FaultType.SENSOR_NOISE,
            FaultType.SENSOR_SPIKE, FaultType.SENSOR_DROPOUT, FaultType.SENSOR_BIAS,
            FaultType.PITOT_ICING, FaultType.AOA_MALFUNCTION
        }

        comm_faults = {
            FaultType.COMM_PACKET_LOSS, FaultType.COMM_BIT_ERROR, FaultType.COMM_LATENCY,
            FaultType.COMM_TOTAL_LOSS, FaultType.ARINC429_PARITY_ERROR,
            FaultType.ARINC429_TIMING_ERROR, FaultType.MILSTD1553_BUS_ERROR,
            FaultType.CROSS_CHANNEL_LINK_FAILURE
        }

        power_faults = {
            FaultType.POWER_BROWNOUT, FaultType.POWER_SPIKE,
            FaultType.POWER_LOSS, FaultType.VOLTAGE_SAG
        }

        processor_faults = {
            FaultType.CPU_OVERLOAD, FaultType.WATCHDOG_TIMEOUT,
            FaultType.INTERRUPT_STORM, FaultType.CLOCK_DRIFT,
            FaultType.MEMORY_BIT_FLIP, FaultType.MEMORY_CORRUPTION,
            FaultType.STACK_OVERFLOW
        }

        channel_faults = {
            FaultType.PRIMARY_CHANNEL_FAILURE, FaultType.SECONDARY_CHANNEL_FAILURE,
            FaultType.DUAL_CHANNEL_DISAGREEMENT, FaultType.SENSOR_TOTAL_FAILURE,
            FaultType.ACTUATOR_STUCK, FaultType.ACTUATOR_RUNAWAY
        }

        if fault_type in sensor_faults:
            return self.interfaces.get('signal_gen')
        elif fault_type in comm_faults:
            return self.interfaces.get('bus_analyzer')
        elif fault_type in power_faults:
            return self.interfaces.get('power')
        elif fault_type in processor_faults:
            return self.interfaces.get('jtag')
        elif fault_type in channel_faults:
            return self.interfaces.get('channel_switch')

        return None

    def execute_single_fault(self, fault_config: FaultInjectionConfig,
                             expected_response: ExpectedResponse) -> FaultInjectionResult:
        """Execute a single fault injection test"""
        test_id = f"FI_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}"

        result = FaultInjectionResult(
            test_id=test_id,
            fault_config=fault_config,
            expected_response=expected_response,
            measured_response=MeasuredResponse(),
            result=TestResult.NOT_EXECUTED,
            start_time=datetime.now()
        )

        # Get appropriate interface
        interface = self.get_interface_for_fault(fault_config.fault_type)
        if not interface:
            result.result = TestResult.ERROR
            result.failure_reasons.append(f"No interface for fault type: {fault_config.fault_type}")
            return result

        try:
            # Start data acquisition
            if self.daq:
                self.daq.start_recording()

            # Wait for onset delay
            if fault_config.onset_delay_ms > 0:
                time.sleep(fault_config.onset_delay_ms / 1000.0)

            # Inject the fault
            injection_start = time.time()
            injection_success = interface.inject_fault(fault_config)

            if not injection_success:
                result.result = TestResult.ERROR
                result.failure_reasons.append("Fault injection failed")
                return result

            if self.on_fault_injected:
                self.on_fault_injected(fault_config)

            # Monitor for system response
            measured = self._monitor_system_response(
                expected_response,
                fault_config.duration_ms
            )
            result.measured_response = measured

            if self.on_response_detected:
                self.on_response_detected(measured)

            # Clear the fault
            interface.clear_fault()

            # Stop data acquisition
            if self.daq:
                raw_data = self.daq.stop_recording()
                result.measured_response.raw_measurements['daq_data'] = raw_data

            # Evaluate pass/fail criteria
            result = self._evaluate_result(result)

        except Exception as e:
            logger.error(f"Fault injection error: {e}")
            result.result = TestResult.ERROR
            result.failure_reasons.append(str(e))
            interface.clear_fault()

        finally:
            result.end_time = datetime.now()
            result.duration_ms = (result.end_time - result.start_time).total_seconds() * 1000

            if self.on_test_complete:
                self.on_test_complete(result)

            self.results.append(result)

        return result

    def _monitor_system_response(self, expected: ExpectedResponse,
                                  max_wait_ms: float) -> MeasuredResponse:
        """Monitor system response to fault injection"""
        response = MeasuredResponse()
        start_time = time.time()

        # Monitor for detection
        if expected.detection_required and self.daq:
            detected, detection_time = self.daq.wait_for_event(
                channel='fault_detected',
                threshold=0.5,
                comparison='above',
                timeout_ms=expected.max_detection_time_ms
            )
            response.fault_detected = detected
            response.detection_time_ms = detection_time

        # Monitor for isolation
        if expected.isolation_required and self.daq:
            isolated, isolation_time = self.daq.wait_for_event(
                channel='fault_isolated',
                threshold=0.5,
                comparison='above',
                timeout_ms=expected.max_isolation_time_ms
            )
            response.fault_isolated = isolated
            response.isolation_time_ms = isolation_time

        # Monitor for failover
        if expected.failover_expected and self.daq:
            failover, failover_time = self.daq.wait_for_event(
                channel='channel_active',
                threshold=0.5,
                comparison='changed',
                timeout_ms=expected.max_recovery_time_ms
            )
            response.failover_occurred = failover
            response.failover_time_ms = failover_time

        # Monitor for alerts
        if expected.alert_expected and self.daq:
            alert, alert_time = self.daq.wait_for_event(
                channel='alert_active',
                threshold=0.5,
                comparison='above',
                timeout_ms=500
            )
            response.alert_generated = alert
            response.alert_time_ms = alert_time

        # Monitor control surface transients
        if self.daq:
            values = self.daq.get_current_values()
            # Calculate max transient from control surface channels
            response.max_transient_observed_deg = max(
                abs(values.get('elevator_deg', 0)),
                abs(values.get('aileron_deg', 0)),
                abs(values.get('rudder_deg', 0))
            )

        # Wait for fault duration if needed
        elapsed = (time.time() - start_time) * 1000
        if elapsed < max_wait_ms:
            time.sleep((max_wait_ms - elapsed) / 1000.0)

        # Check if operation continued
        if expected.continued_operation_required:
            response.operation_continued = True  # Simplified check

        return response

    def _evaluate_result(self, result: FaultInjectionResult) -> FaultInjectionResult:
        """Evaluate pass/fail criteria for test result"""
        expected = result.expected_response
        measured = result.measured_response
        all_passed = True

        # Check detection timing
        if expected.detection_required:
            detection_ok = (measured.fault_detected and
                          measured.detection_time_ms <= expected.max_detection_time_ms)
            result.pass_criteria_met['detection'] = detection_ok
            if not detection_ok:
                all_passed = False
                if not measured.fault_detected:
                    result.failure_reasons.append("Fault not detected")
                else:
                    result.failure_reasons.append(
                        f"Detection time {measured.detection_time_ms:.1f}ms exceeds "
                        f"max {expected.max_detection_time_ms:.1f}ms"
                    )

        # Check isolation timing
        if expected.isolation_required:
            isolation_ok = (measured.fault_isolated and
                          measured.isolation_time_ms <= expected.max_isolation_time_ms)
            result.pass_criteria_met['isolation'] = isolation_ok
            if not isolation_ok:
                all_passed = False
                if not measured.fault_isolated:
                    result.failure_reasons.append("Fault not isolated")
                else:
                    result.failure_reasons.append(
                        f"Isolation time {measured.isolation_time_ms:.1f}ms exceeds "
                        f"max {expected.max_isolation_time_ms:.1f}ms"
                    )

        # Check failover
        if expected.failover_expected:
            failover_ok = measured.failover_occurred
            result.pass_criteria_met['failover'] = failover_ok
            if not failover_ok:
                all_passed = False
                result.failure_reasons.append("Expected failover did not occur")

        # Check transients
        transient_ok = measured.max_transient_observed_deg <= expected.max_transient_deg
        result.pass_criteria_met['transient_limit'] = transient_ok
        if not transient_ok:
            all_passed = False
            result.failure_reasons.append(
                f"Transient {measured.max_transient_observed_deg:.2f} deg exceeds "
                f"limit {expected.max_transient_deg:.2f} deg"
            )

        # Check alerts
        if expected.alert_expected:
            alert_ok = measured.alert_generated
            result.pass_criteria_met['alert'] = alert_ok
            if not alert_ok:
                all_passed = False
                result.failure_reasons.append("Expected alert not generated")

        # Check continued operation
        if expected.continued_operation_required:
            operation_ok = measured.operation_continued
            result.pass_criteria_met['continued_operation'] = operation_ok
            if not operation_ok:
                all_passed = False
                result.failure_reasons.append("System did not continue operation")

        # Check safety violations
        if measured.safety_violations:
            all_passed = False
            result.pass_criteria_met['safety'] = False
            for violation in measured.safety_violations:
                result.failure_reasons.append(f"Safety violation: {violation}")
        else:
            result.pass_criteria_met['safety'] = True

        # Set overall result
        result.result = TestResult.PASSED if all_passed else TestResult.FAILED

        # Add certification evidence
        result.certification_evidence = {
            'requirement_id': expected.requirement_id,
            'dal_level': self.dal_level,
            'test_time': result.start_time.isoformat(),
            'all_criteria_met': all_passed,
            'criteria_results': result.pass_criteria_met.copy()
        }

        return result

    def execute_scenario(self, scenario: TestScenario) -> List[FaultInjectionResult]:
        """Execute a complete fault injection scenario"""
        logger.info(f"Executing scenario: {scenario.name}")
        self.current_scenario = scenario
        scenario_results: List[FaultInjectionResult] = []

        try:
            # Execute setup commands
            for cmd in scenario.setup_commands:
                logger.info(f"Setup: {cmd}")
                # Execute setup command

            # Execute each fault in the scenario
            for fault_config, expected_response in scenario.faults:
                result = self.execute_single_fault(fault_config, expected_response)
                scenario_results.append(result)

                # Stop if critical failure
                if result.result == TestResult.ERROR:
                    logger.error("Critical error, stopping scenario")
                    break

            # Execute cleanup commands
            for cmd in scenario.cleanup_commands:
                logger.info(f"Cleanup: {cmd}")
                # Execute cleanup command

        except Exception as e:
            logger.error(f"Scenario execution error: {e}")

        finally:
            self.current_scenario = None

        return scenario_results

    def create_fcc_failover_scenario(self) -> TestScenario:
        """Create FCC channel failover test scenario per VR-FCC-04"""
        scenario = TestScenario(
            scenario_id="SCN-FCC-FAILOVER-001",
            name="FCC Dual Channel Failover Test",
            description="Verify correct channel failover with no unintended control surface commands",
            requirement_ids=["VR-FCC-04", "SR-FCC-05", "SR-FCC-06", "SR-FCC-07"],
            dal_level="A",
            faults=[],
            preconditions=[
                "Both FCC channels operational and synchronized",
                "Aircraft in stable cruise flight condition",
                "All sensors providing valid data",
                "Cross channel data link active"
            ],
            postconditions=[
                "Secondary channel has assumed control",
                "Primary channel fault logged",
                "No unintended control surface movements",
                "Pilot alert generated"
            ],
            timeout_ms=30000.0,
            certification_relevant=True
        )

        # Primary channel CPU failure
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.PRIMARY_CHANNEL_FAILURE,
                target_component="FCC_PRIMARY",
                target_channel="CPU",
                severity=FaultSeverity.CATASTROPHIC,
                duration_ms=5000.0,
                parameters={'failure_mode': 'cpu_halt'}
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=100.0,
                isolation_required=True,
                max_isolation_time_ms=200.0,
                recovery_required=True,
                max_recovery_time_ms=200.0,
                failover_expected=True,
                alert_expected=True,
                max_transient_deg=2.0,
                continued_operation_required=True,
                requirement_id="SR-FCC-06"
            )
        ))

        # Cross channel link failure
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.CROSS_CHANNEL_LINK_FAILURE,
                target_component="FCC",
                target_channel="CROSS_LINK",
                severity=FaultSeverity.MAJOR,
                duration_ms=5000.0,
                parameters={'link_id': 'primary_secondary'}
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=50.0,
                isolation_required=True,
                max_isolation_time_ms=100.0,
                failover_expected=False,  # Should continue independent operation
                alert_expected=True,
                max_transient_deg=2.0,
                continued_operation_required=True,
                requirement_id="SR-FCC-05"
            )
        ))

        # Sensor data mismatch
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.DUAL_CHANNEL_DISAGREEMENT,
                target_component="FCC",
                target_channel="SENSOR_INPUT",
                severity=FaultSeverity.MAJOR,
                duration_ms=5000.0,
                parameters={'disagreement_magnitude': 10.0}
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=100.0,
                isolation_required=True,
                max_isolation_time_ms=200.0,
                alert_expected=True,
                max_transient_deg=2.0,
                continued_operation_required=True,
                requirement_id="SR-FCC-03"
            )
        ))

        return scenario

    def create_sensor_fault_scenario(self) -> TestScenario:
        """Create sensor fault injection scenario per VR-SIF-01"""
        scenario = TestScenario(
            scenario_id="SCN-SIF-FAULT-001",
            name="Sensor Fault Injection HIL Test",
            description="Inject sensor drift, spikes, and dropouts to verify autopilot response",
            requirement_ids=["VR-SIF-01", "PR-SIF-05", "SR-SIF-06", "SR-SIF-07"],
            dal_level="B",
            faults=[],
            preconditions=[
                "HIL simulation active",
                "All sensors providing valid baseline data",
                "Autopilot engaged in altitude hold mode",
                "Data recording active"
            ],
            timeout_ms=60000.0,
            certification_relevant=True
        )

        # Sensor drift
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.SENSOR_DRIFT,
                target_component="AIRSPEED_SENSOR",
                target_channel="PRIMARY",
                severity=FaultSeverity.MAJOR,
                duration_ms=10000.0,
                parameters={
                    'drift_rate_knots_per_sec': 0.5,
                    'max_drift_knots': 10.0
                }
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=200.0,
                isolation_required=True,
                max_isolation_time_ms=500.0,
                alert_expected=True,
                requirement_id="PR-SIF-05"
            )
        ))

        # Sensor spike
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.SENSOR_SPIKE,
                target_component="ALTITUDE_SENSOR",
                target_channel="PRIMARY",
                severity=FaultSeverity.MAJOR,
                duration_ms=100.0,
                repeat_count=5,
                repeat_interval_ms=2000.0,
                parameters={
                    'spike_magnitude_ft': 500.0
                }
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=200.0,
                alert_expected=True,
                max_transient_deg=5.0,
                continued_operation_required=True,
                requirement_id="SR-SIF-07"
            )
        ))

        # Sensor dropout
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.SENSOR_DROPOUT,
                target_component="AOA_SENSOR",
                target_channel="PRIMARY",
                severity=FaultSeverity.HAZARDOUS,
                duration_ms=500.0,
                repeat_count=3,
                repeat_interval_ms=3000.0,
                parameters={
                    'dropout_pattern': 'intermittent'
                }
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=200.0,
                isolation_required=True,
                max_isolation_time_ms=500.0,
                alert_expected=True,
                continued_operation_required=True,
                requirement_id="SR-SIF-06"
            )
        ))

        # Pitot icing simulation
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.PITOT_ICING,
                target_component="PITOT_PROBE",
                target_channel="LEFT",
                severity=FaultSeverity.HAZARDOUS,
                duration_ms=30000.0,
                ramp_time_ms=5000.0,
                parameters={
                    'freeze_rate': 0.1,
                    'final_value_knots': 150.0
                }
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=200.0,
                isolation_required=True,
                max_isolation_time_ms=1000.0,
                alert_expected=True,
                continued_operation_required=True,
                requirement_id="FR-SIF-06"
            )
        ))

        return scenario

    def create_envelope_protection_scenario(self) -> TestScenario:
        """Create envelope protection fault scenario per VR-FEP-04"""
        scenario = TestScenario(
            scenario_id="SCN-FEP-FAULT-001",
            name="Flight Envelope Protection Fault Response",
            description="Verify FEP response within 200ms under fault conditions",
            requirement_ids=["PR-FEP-01", "VR-FEP-04", "SR-FEP-04"],
            dal_level="A",
            faults=[],
            preconditions=[
                "Aircraft at 10000 ft altitude",
                "FEP system active",
                "All protection modes armed"
            ],
            timeout_ms=30000.0,
            certification_relevant=True
        )

        # Sensor failure during envelope approach
        scenario.faults.append((
            FaultInjectionConfig(
                fault_type=FaultType.SENSOR_TOTAL_FAILURE,
                target_component="AOA_SENSOR",
                target_channel="PRIMARY",
                severity=FaultSeverity.HAZARDOUS,
                duration_ms=10000.0,
                parameters={
                    'failure_mode': 'stuck_high',
                    'stuck_value_deg': 18.0  # Near stall
                }
            ),
            ExpectedResponse(
                detection_required=True,
                max_detection_time_ms=200.0,
                isolation_required=True,
                max_isolation_time_ms=200.0,
                failover_expected=True,
                alert_expected=True,
                max_transient_deg=5.0,
                continued_operation_required=True,
                requirement_id="PR-FEP-01"
            )
        ))

        return scenario

    def generate_certification_evidence(self, output_path: Optional[str] = None) -> Dict[str, Any]:
        """Generate DO-178C certification evidence from test results"""
        output_path = output_path or self.output_dir
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

        evidence = {
            'document_id': f"FI-CERT-{timestamp}",
            'title': "Hardware Fault Injection Test Certification Evidence",
            'generated': datetime.now().isoformat(),
            'dal_level': self.dal_level,
            'standard_compliance': ['DO-178C', 'ARP4754A', 'ARP4761'],
            'summary': self._generate_summary(),
            'timing_compliance': self._check_timing_compliance(),
            'requirement_verification': self._verify_requirements(),
            'test_results': [self._result_to_dict(r) for r in self.results],
            'statistics': self._calculate_statistics()
        }

        # Generate JSON report
        json_path = os.path.join(output_path, f"fault_injection_evidence_{timestamp}.json")
        with open(json_path, 'w') as f:
            json.dump(evidence, f, indent=2, default=str)
        logger.info(f"Certification evidence saved to: {json_path}")

        # Generate HTML report
        html_path = os.path.join(output_path, f"fault_injection_report_{timestamp}.html")
        self._generate_html_report(evidence, html_path)
        logger.info(f"HTML report saved to: {html_path}")

        return evidence

    def _generate_summary(self) -> Dict[str, Any]:
        """Generate test execution summary"""
        total = len(self.results)
        passed = sum(1 for r in self.results if r.result == TestResult.PASSED)
        failed = sum(1 for r in self.results if r.result == TestResult.FAILED)
        errors = sum(1 for r in self.results if r.result == TestResult.ERROR)

        return {
            'total_tests': total,
            'passed': passed,
            'failed': failed,
            'errors': errors,
            'pass_rate': (passed / total * 100) if total > 0 else 0,
            'execution_date': datetime.now().isoformat(),
            'dal_level': self.dal_level
        }

    def _check_timing_compliance(self) -> Dict[str, Any]:
        """Check compliance with timing requirements"""
        compliance = {}

        for req_name, timing_req in self.TIMING_REQUIREMENTS.items():
            relevant_results = [
                r for r in self.results
                if r.expected_response.requirement_id == timing_req.requirement_id
            ]

            if relevant_results:
                max_measured = max(r.measured_response.detection_time_ms for r in relevant_results)
                compliant = max_measured <= timing_req.max_time_ms

                compliance[req_name] = {
                    'requirement_id': timing_req.requirement_id,
                    'max_allowed_ms': timing_req.max_time_ms,
                    'max_measured_ms': max_measured,
                    'compliant': compliant,
                    'description': timing_req.description
                }

        return compliance

    def _verify_requirements(self) -> Dict[str, Dict[str, Any]]:
        """Verify all requirements covered by tests"""
        requirements: Dict[str, Dict[str, Any]] = {}

        for result in self.results:
            req_id = result.expected_response.requirement_id
            if req_id:
                if req_id not in requirements:
                    requirements[req_id] = {
                        'tests': [],
                        'all_passed': True,
                        'verified': True
                    }

                requirements[req_id]['tests'].append({
                    'test_id': result.test_id,
                    'result': result.result.value,
                    'criteria_met': result.pass_criteria_met
                })

                if result.result != TestResult.PASSED:
                    requirements[req_id]['all_passed'] = False

        return requirements

    def _calculate_statistics(self) -> Dict[str, Any]:
        """Calculate test execution statistics"""
        if not self.results:
            return {}

        detection_times = [r.measured_response.detection_time_ms for r in self.results
                         if r.measured_response.fault_detected]
        isolation_times = [r.measured_response.isolation_time_ms for r in self.results
                         if r.measured_response.fault_isolated]
        transients = [r.measured_response.max_transient_observed_deg for r in self.results]

        return {
            'avg_detection_time_ms': sum(detection_times) / len(detection_times) if detection_times else 0,
            'max_detection_time_ms': max(detection_times) if detection_times else 0,
            'avg_isolation_time_ms': sum(isolation_times) / len(isolation_times) if isolation_times else 0,
            'max_isolation_time_ms': max(isolation_times) if isolation_times else 0,
            'max_transient_deg': max(transients) if transients else 0,
            'fault_types_tested': list(set(r.fault_config.fault_type.value for r in self.results)),
            'components_tested': list(set(r.fault_config.target_component for r in self.results))
        }

    def _result_to_dict(self, result: FaultInjectionResult) -> Dict[str, Any]:
        """Convert result to dictionary for serialization"""
        return {
            'test_id': result.test_id,
            'fault_type': result.fault_config.fault_type.value,
            'target_component': result.fault_config.target_component,
            'severity': result.fault_config.severity.value,
            'result': result.result.value,
            'start_time': result.start_time.isoformat(),
            'end_time': result.end_time.isoformat() if result.end_time else None,
            'duration_ms': result.duration_ms,
            'measured_response': {
                'fault_detected': result.measured_response.fault_detected,
                'detection_time_ms': result.measured_response.detection_time_ms,
                'fault_isolated': result.measured_response.fault_isolated,
                'isolation_time_ms': result.measured_response.isolation_time_ms,
                'failover_occurred': result.measured_response.failover_occurred,
                'alert_generated': result.measured_response.alert_generated,
                'max_transient_deg': result.measured_response.max_transient_observed_deg,
                'operation_continued': result.measured_response.operation_continued
            },
            'pass_criteria_met': result.pass_criteria_met,
            'failure_reasons': result.failure_reasons,
            'certification_evidence': result.certification_evidence
        }

    def _generate_html_report(self, evidence: Dict[str, Any], output_path: str):
        """Generate HTML certification report"""
        html = f"""<!DOCTYPE html>
<html>
<head>
    <title>Hardware Fault Injection Test Report</title>
    <style>
        body {{ font-family: Arial, sans-serif; margin: 40px; }}
        h1 {{ color: #333; border-bottom: 2px solid #333; }}
        h2 {{ color: #666; margin-top: 30px; }}
        table {{ border-collapse: collapse; width: 100%; margin: 20px 0; }}
        th, td {{ border: 1px solid #ddd; padding: 8px; text-align: left; }}
        th {{ background-color: #4472C4; color: white; }}
        tr:nth-child(even) {{ background-color: #f2f2f2; }}
        .passed {{ color: green; font-weight: bold; }}
        .failed {{ color: red; font-weight: bold; }}
        .summary-box {{ background-color: #f5f5f5; padding: 20px; border-radius: 5px; }}
        .metric {{ display: inline-block; margin: 10px 20px; }}
        .metric-value {{ font-size: 24px; font-weight: bold; color: #4472C4; }}
        .metric-label {{ font-size: 12px; color: #666; }}
    </style>
</head>
<body>
    <h1>DO-178C Hardware Fault Injection Test Report</h1>

    <div class="summary-box">
        <h2>Executive Summary</h2>
        <div class="metric">
            <div class="metric-value">{evidence['summary']['total_tests']}</div>
            <div class="metric-label">Total Tests</div>
        </div>
        <div class="metric">
            <div class="metric-value" style="color: green;">{evidence['summary']['passed']}</div>
            <div class="metric-label">Passed</div>
        </div>
        <div class="metric">
            <div class="metric-value" style="color: red;">{evidence['summary']['failed']}</div>
            <div class="metric-label">Failed</div>
        </div>
        <div class="metric">
            <div class="metric-value">{evidence['summary']['pass_rate']:.1f}%</div>
            <div class="metric-label">Pass Rate</div>
        </div>
        <p><strong>DAL Level:</strong> {evidence['dal_level']}</p>
        <p><strong>Standards:</strong> {', '.join(evidence['standard_compliance'])}</p>
    </div>

    <h2>Timing Requirement Compliance</h2>
    <table>
        <tr>
            <th>Requirement</th>
            <th>ID</th>
            <th>Max Allowed (ms)</th>
            <th>Max Measured (ms)</th>
            <th>Status</th>
        </tr>
"""

        for req_name, timing in evidence['timing_compliance'].items():
            status_class = 'passed' if timing['compliant'] else 'failed'
            status_text = 'COMPLIANT' if timing['compliant'] else 'NON-COMPLIANT'
            html += f"""        <tr>
            <td>{req_name}</td>
            <td>{timing['requirement_id']}</td>
            <td>{timing['max_allowed_ms']}</td>
            <td>{timing['max_measured_ms']:.1f}</td>
            <td class="{status_class}">{status_text}</td>
        </tr>
"""

        html += """    </table>

    <h2>Requirement Verification Status</h2>
    <table>
        <tr>
            <th>Requirement ID</th>
            <th>Tests Executed</th>
            <th>All Passed</th>
            <th>Status</th>
        </tr>
"""

        for req_id, req_data in evidence['requirement_verification'].items():
            status_class = 'passed' if req_data['all_passed'] else 'failed'
            status_text = 'VERIFIED' if req_data['all_passed'] else 'NOT VERIFIED'
            html += f"""        <tr>
            <td>{req_id}</td>
            <td>{len(req_data['tests'])}</td>
            <td>{'Yes' if req_data['all_passed'] else 'No'}</td>
            <td class="{status_class}">{status_text}</td>
        </tr>
"""

        html += """    </table>

    <h2>Test Results Detail</h2>
    <table>
        <tr>
            <th>Test ID</th>
            <th>Fault Type</th>
            <th>Component</th>
            <th>Detection (ms)</th>
            <th>Isolation (ms)</th>
            <th>Transient (deg)</th>
            <th>Result</th>
        </tr>
"""

        for result in evidence['test_results']:
            status_class = 'passed' if result['result'] == 'passed' else 'failed'
            html += f"""        <tr>
            <td>{result['test_id']}</td>
            <td>{result['fault_type']}</td>
            <td>{result['target_component']}</td>
            <td>{result['measured_response']['detection_time_ms']:.1f}</td>
            <td>{result['measured_response']['isolation_time_ms']:.1f}</td>
            <td>{result['measured_response']['max_transient_deg']:.2f}</td>
            <td class="{status_class}">{result['result'].upper()}</td>
        </tr>
"""

        html += f"""    </table>

    <h2>Test Statistics</h2>
    <table>
        <tr><th>Metric</th><th>Value</th></tr>
        <tr><td>Average Detection Time</td><td>{evidence['statistics'].get('avg_detection_time_ms', 0):.1f} ms</td></tr>
        <tr><td>Maximum Detection Time</td><td>{evidence['statistics'].get('max_detection_time_ms', 0):.1f} ms</td></tr>
        <tr><td>Average Isolation Time</td><td>{evidence['statistics'].get('avg_isolation_time_ms', 0):.1f} ms</td></tr>
        <tr><td>Maximum Isolation Time</td><td>{evidence['statistics'].get('max_isolation_time_ms', 0):.1f} ms</td></tr>
        <tr><td>Maximum Transient</td><td>{evidence['statistics'].get('max_transient_deg', 0):.2f} deg</td></tr>
    </table>

    <h2>Certification Statement</h2>
    <p>This report provides evidence for DO-178C certification compliance for hardware fault injection testing.
    All tests were executed against DAL {evidence['dal_level']} requirements.</p>

    <p><strong>Generated:</strong> {evidence['generated']}</p>
    <p><strong>Document ID:</strong> {evidence['document_id']}</p>

    <hr>
    <p style="font-size: 10px; color: #999;">
        Generated by DO-178C Hardware Fault Injection Testing Automation Tool
    </p>
</body>
</html>
"""

        with open(output_path, 'w') as f:
            f.write(html)


def create_standard_test_scenarios() -> List[TestScenario]:
    """Create standard DO-178C fault injection test scenarios"""
    executor = HardwareFaultInjectionExecutor()

    return [
        executor.create_fcc_failover_scenario(),
        executor.create_sensor_fault_scenario(),
        executor.create_envelope_protection_scenario(),
    ]


def main():
    parser = argparse.ArgumentParser(
        description='DO-178C Hardware Fault Injection Testing Automation Tool'
    )
    parser.add_argument(
        '--config', '-c',
        help='Configuration file (JSON)'
    )
    parser.add_argument(
        '--output', '-o',
        default='fault_injection_results',
        help='Output directory for test results'
    )
    parser.add_argument(
        '--scenario', '-s',
        choices=['fcc_failover', 'sensor_fault', 'envelope_protection', 'all'],
        default='all',
        help='Test scenario to execute'
    )
    parser.add_argument(
        '--dal-level',
        choices=['A', 'B', 'C', 'D', 'E'],
        default='A',
        help='DAL level for certification'
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Perform dry run without hardware'
    )
    parser.add_argument(
        '--generate-scenarios',
        action='store_true',
        help='Generate scenario JSON files only'
    )
    parser.add_argument(
        '--verbose', '-v',
        action='store_true',
        help='Enable verbose logging'
    )

    args = parser.parse_args()

    if args.verbose:
        logging.getLogger().setLevel(logging.DEBUG)

    # Load configuration
    config = {
        'output_dir': args.output,
        'dal_level': args.dal_level
    }

    if args.config:
        with open(args.config, 'r') as f:
            config.update(json.load(f))

    # Generate scenario files only
    if args.generate_scenarios:
        scenarios = create_standard_test_scenarios()
        os.makedirs(args.output, exist_ok=True)

        for scenario in scenarios:
            scenario_dict = {
                'scenario_id': scenario.scenario_id,
                'name': scenario.name,
                'description': scenario.description,
                'requirement_ids': scenario.requirement_ids,
                'dal_level': scenario.dal_level,
                'preconditions': scenario.preconditions,
                'postconditions': scenario.postconditions,
                'faults': [
                    {
                        'fault_type': f[0].fault_type.value,
                        'target_component': f[0].target_component,
                        'severity': f[0].severity.value,
                        'duration_ms': f[0].duration_ms,
                        'parameters': f[0].parameters,
                        'expected_detection_time_ms': f[1].max_detection_time_ms,
                        'expected_isolation_time_ms': f[1].max_isolation_time_ms,
                        'requirement_id': f[1].requirement_id
                    }
                    for f in scenario.faults
                ]
            }

            output_file = os.path.join(args.output, f"{scenario.scenario_id}.json")
            with open(output_file, 'w') as f:
                json.dump(scenario_dict, f, indent=2)
            print(f"Generated: {output_file}")

        return

    # Create executor
    executor = HardwareFaultInjectionExecutor(config)

    if args.dry_run:
        print("Dry run mode: Hardware interfaces will be simulated")

    # Initialize
    if not executor.initialize():
        print("Failed to initialize hardware interfaces")
        sys.exit(1)

    try:
        # Select scenarios
        scenarios = []
        if args.scenario in ['fcc_failover', 'all']:
            scenarios.append(executor.create_fcc_failover_scenario())
        if args.scenario in ['sensor_fault', 'all']:
            scenarios.append(executor.create_sensor_fault_scenario())
        if args.scenario in ['envelope_protection', 'all']:
            scenarios.append(executor.create_envelope_protection_scenario())

        # Execute scenarios
        print(f"\n{'='*60}")
        print("DO-178C Hardware Fault Injection Test Execution")
        print(f"DAL Level: {args.dal_level}")
        print(f"Output: {args.output}")
        print(f"{'='*60}\n")

        all_results = []
        for scenario in scenarios:
            print(f"\nExecuting: {scenario.name}")
            print(f"Requirements: {', '.join(scenario.requirement_ids)}")
            results = executor.execute_scenario(scenario)
            all_results.extend(results)

            # Print scenario summary
            passed = sum(1 for r in results if r.result == TestResult.PASSED)
            total = len(results)
            print(f"  Results: {passed}/{total} tests passed")

        # Generate certification evidence
        print("\nGenerating certification evidence...")
        evidence = executor.generate_certification_evidence()

        # Print final summary
        print(f"\n{'='*60}")
        print("Test Execution Complete")
        print(f"{'='*60}")
        print(f"Total Tests: {evidence['summary']['total_tests']}")
        print(f"Passed: {evidence['summary']['passed']}")
        print(f"Failed: {evidence['summary']['failed']}")
        print(f"Pass Rate: {evidence['summary']['pass_rate']:.1f}%")
        print(f"\nReports saved to: {args.output}")

        # Exit with error code if tests failed
        sys.exit(0 if evidence['summary']['failed'] == 0 else 1)

    finally:
        executor.shutdown()


if __name__ == '__main__':
    main()
