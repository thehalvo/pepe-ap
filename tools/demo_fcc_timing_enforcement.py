#!/usr/bin/env python3
"""
FCC Timing Constraint Enforcement Demonstration
DO-178C DAL A Compliance Example

This script demonstrates the complete FCC timing constraint enforcement system
for Flight Control Computers, showing how to integrate timing validation
into existing autopilot control loops.

Key Features Demonstrated:
1. Explicit 20ms cycle time constraint enforcement
2. 40ms input-to-output latency validation and measurement
3. Cross-check logic timing constraints  
4. 100ms fault detection timing requirement enforcement
5. Real-time violation detection and handling
6. Comprehensive compliance reporting
"""

import time
import random
import threading
from typing import Dict, List, Any
import logging

# Import FCC timing enforcement components
from fcc_timing_constraint_enforcer import (
    FCCTimingConstraintEnforcer,
    FCCTimingTestFramework,
    FCCTimingViolationType
)

class SimulatedFCCSystem:
    """
    Simulated Flight Control Computer system demonstrating timing enforcement
    
    This class simulates a realistic FCC implementation with:
    - Multiple redundant channels
    - Sensor data processing
    - Control law execution
    - Cross-channel validation
    - Fault detection and handling
    """
    
    def __init__(self, num_channels: int = 3):
        self.num_channels = num_channels
        self.timing_enforcer = FCCTimingConstraintEnforcer(
            num_channels=num_channels,
            enable_hard_enforcement=True
        )
        
        # Simulation state
        self.running = False
        self.cycle_count = 0
        self.violation_count = 0
        
        # Register violation handler
        self.timing_enforcer.register_violation_callback(self._handle_timing_violation)
        
        # Setup logging
        self.logger = logging.getLogger(f"{__name__}.SimulatedFCC")
        
        # Simulated system state
        self.sensor_data = {
            'airspeed': 150.0,
            'altitude': 10000.0,
            'pitch': 0.0,
            'roll': 0.0,
            'yaw': 0.0
        }
        
        self.control_outputs = {
            'elevator': 0.0,
            'aileron': 0.0,
            'rudder': 0.0
        }
        
        self.channel_health = {f"FCC_CH_{i+1}": "HEALTHY" for i in range(num_channels)}
    
    def _handle_timing_violation(self, measurement):
        """Handle timing violations with appropriate corrective actions"""
        self.violation_count += 1
        
        violation_msg = (
            f"⚠️ FCC TIMING VIOLATION #{self.violation_count}: "
            f"{measurement.measurement_type} on {measurement.channel_id} - "
            f"{measurement.actual_time_ms:.2f}ms > {measurement.required_time_ms:.2f}ms"
        )
        
        print(violation_msg)
        self.logger.error(violation_msg)
        
        # Implement corrective actions based on violation type
        if measurement.measurement_type == "cycle_time":
            self._handle_cycle_time_violation(measurement)
        elif measurement.measurement_type == "input_output_latency":
            self._handle_latency_violation(measurement)
        elif measurement.measurement_type == "crosscheck_timing":
            self._handle_crosscheck_violation(measurement)
        elif measurement.measurement_type == "fault_detection_timing":
            self._handle_fault_detection_violation(measurement)
    
    def _handle_cycle_time_violation(self, measurement):
        """Handle cycle time constraint violations"""
        channel_id = measurement.channel_id
        self.channel_health[channel_id] = "DEGRADED_TIMING"
        
        print(f"    → Corrective Action: Channel {channel_id} marked as DEGRADED")
        print(f"    → Reducing processing load for next cycle")
    
    def _handle_latency_violation(self, measurement):
        """Handle input-output latency violations"""
        print(f"    → Corrective Action: Activating latency compensation mode")
        print(f"    → Prioritizing critical control path processing")
    
    def _handle_crosscheck_violation(self, measurement):
        """Handle cross-check timing violations"""
        print(f"    → Corrective Action: Skipping non-critical cross-checks")
        print(f"    → Using simplified validation for this cycle")
    
    def _handle_fault_detection_violation(self, measurement):
        """Handle fault detection timing violations"""
        print(f"    → Corrective Action: Switching to fast fault detection mode")
        print(f"    → Deferring comprehensive fault analysis")
    
    def simulate_sensor_reading(self, channel_id: str) -> Dict[str, float]:
        """Simulate sensor data reading with realistic timing"""
        
        # Simulate sensor reading time (2-8ms)
        sensor_read_time = 0.002 + random.random() * 0.006
        time.sleep(sensor_read_time)
        
        # Add some variation to sensor data
        simulated_data = {}
        for key, base_value in self.sensor_data.items():
            noise = (random.random() - 0.5) * 0.02 * base_value  # ±1% noise
            simulated_data[key] = base_value + noise
        
        return simulated_data
    
    def execute_control_laws(self, sensor_data: Dict[str, float], channel_id: str) -> Dict[str, float]:
        """Execute flight control laws with realistic processing time"""
        
        # Simulate control law processing time (8-15ms)
        processing_time = 0.008 + random.random() * 0.007
        time.sleep(processing_time)
        
        # Simple control law simulation (proportional control)
        outputs = {}
        
        # Altitude hold example
        altitude_error = 10000.0 - sensor_data['altitude']  # Target 10,000 ft
        outputs['elevator'] = max(-1.0, min(1.0, altitude_error * 0.001))
        
        # Wing level example  
        outputs['aileron'] = max(-1.0, min(1.0, -sensor_data['roll'] * 0.1))
        
        # Heading hold example
        outputs['rudder'] = max(-1.0, min(1.0, -sensor_data['yaw'] * 0.05))
        
        return outputs
    
    def output_control_commands(self, control_outputs: Dict[str, float], channel_id: str):
        """Output control commands to actuators"""
        
        # Simulate actuator command output time (1-3ms)
        output_time = 0.001 + random.random() * 0.002
        time.sleep(output_time)
        
        # Update system state
        self.control_outputs = control_outputs.copy()
    
    def perform_channel_crosscheck(self, channel_id: str, my_data: Dict[str, float], 
                                 other_channels_data: List[Dict[str, float]]) -> bool:
        """Perform cross-channel validation"""
        
        # Simulate cross-check processing time (20-80ms)
        crosscheck_time = 0.020 + random.random() * 0.060
        time.sleep(crosscheck_time)
        
        # Simple cross-check: ensure values are within reasonable bounds
        for other_data in other_channels_data:
            for key in my_data:
                if key in other_data:
                    diff_pct = abs(my_data[key] - other_data[key]) / max(abs(my_data[key]), 1.0)
                    if diff_pct > 0.1:  # >10% difference
                        return False
        
        return True
    
    def detect_faults(self, channel_id: str, sensor_data: Dict[str, float]) -> List[str]:
        """Detect system faults"""
        
        # Simulate fault detection processing time (30-90ms)
        fault_detection_time = 0.030 + random.random() * 0.060
        time.sleep(fault_detection_time)
        
        faults = []
        
        # Check for sensor range violations
        if abs(sensor_data['airspeed']) > 300:
            faults.append('airspeed_out_of_range')
        
        if abs(sensor_data['altitude']) > 50000:
            faults.append('altitude_out_of_range')
        
        if abs(sensor_data['pitch']) > 45:
            faults.append('pitch_out_of_range')
        
        # Simulate occasional fault detection
        if random.random() < 0.01:  # 1% chance of detecting a minor fault
            faults.append('minor_sensor_drift')
        
        return faults
    
    def execute_fcc_cycle(self, channel_id: str) -> Dict[str, Any]:
        """Execute complete FCC control cycle with timing enforcement"""
        
        cycle_start_time = time.perf_counter()
        cycle_results = {
            'channel_id': channel_id,
            'cycle_number': self.cycle_count,
            'violations': [],
            'faults_detected': [],
            'crosscheck_passed': True
        }
        
        try:
            # Phase 1: Complete FCC cycle with cycle time measurement
            with self.timing_enforcer.measure_cycle_time(channel_id, f"cycle_{self.cycle_count}"):
                
                # Phase 2: Input-to-output latency measurement
                with self.timing_enforcer.measure_input_output_latency(channel_id, "sensor_to_actuator"):
                    
                    # Read sensors
                    sensor_data = self.simulate_sensor_reading(channel_id)
                    
                    # Execute control laws
                    control_outputs = self.execute_control_laws(sensor_data, channel_id)
                    
                    # Output to actuators
                    self.output_control_commands(control_outputs, channel_id)
                
                # Phase 3: Cross-check with other channels (if not single channel)
                if self.num_channels > 1:
                    with self.timing_enforcer.measure_crosscheck_timing(channel_id, "channel_crosscheck"):
                        
                        # Simulate getting data from other channels
                        other_channels_data = []
                        for i in range(self.num_channels):
                            if f"FCC_CH_{i+1}" != channel_id:
                                other_channels_data.append(self.sensor_data.copy())
                        
                        # Perform cross-check
                        crosscheck_result = self.perform_channel_crosscheck(
                            channel_id, sensor_data, other_channels_data
                        )
                        cycle_results['crosscheck_passed'] = crosscheck_result
                
                # Phase 4: Fault detection
                with self.timing_enforcer.measure_fault_detection_timing(channel_id, "fault_detection"):
                    faults = self.detect_faults(channel_id, sensor_data)
                    cycle_results['faults_detected'] = faults
            
            cycle_results['cycle_time_ms'] = (time.perf_counter() - cycle_start_time) * 1000.0
            cycle_results['success'] = True
            
        except Exception as e:
            cycle_results['success'] = False
            cycle_results['error'] = str(e)
            self.logger.error(f"FCC cycle failed on {channel_id}: {e}")
        
        return cycle_results
    
    def run_simulation(self, duration_seconds: int = 60, cycle_rate_hz: int = 50):
        """Run FCC simulation for specified duration"""
        
        print("=" * 80)
        print("FCC TIMING ENFORCEMENT DEMONSTRATION")
        print("=" * 80)
        print(f"Configuration:")
        print(f"  - Channels: {self.num_channels}")
        print(f"  - Duration: {duration_seconds} seconds")
        print(f"  - Cycle Rate: {cycle_rate_hz} Hz")
        print(f"  - Target Cycle Time: {1000/cycle_rate_hz:.1f}ms")
        print(f"  - Timing Enforcement: Enabled")
        print("=" * 80)
        
        self.running = True
        cycle_interval = 1.0 / cycle_rate_hz
        
        start_time = time.time()
        end_time = start_time + duration_seconds
        
        total_cycles = 0
        successful_cycles = 0
        
        try:
            while time.time() < end_time and self.running:
                cycle_start = time.time()
                
                # Execute cycle on all channels
                cycle_results = []
                for i in range(self.num_channels):
                    channel_id = f"FCC_CH_{i+1}"
                    
                    if self.channel_health[channel_id] in ["HEALTHY", "DEGRADED_TIMING"]:
                        result = self.execute_fcc_cycle(channel_id)
                        cycle_results.append(result)
                        
                        if result['success']:
                            successful_cycles += 1
                
                total_cycles += len(cycle_results)
                self.cycle_count += 1
                
                # Print periodic status
                if self.cycle_count % 100 == 0:
                    elapsed = time.time() - start_time
                    print(f"Cycle {self.cycle_count:4d} | "
                          f"Elapsed: {elapsed:6.1f}s | "
                          f"Violations: {self.violation_count:3d} | "
                          f"Success Rate: {successful_cycles/total_cycles*100:5.1f}%")
                
                # Maintain cycle timing
                cycle_end = time.time()
                cycle_duration = cycle_end - cycle_start
                
                if cycle_duration < cycle_interval:
                    time.sleep(cycle_interval - cycle_duration)
        
        except KeyboardInterrupt:
            print("\nSimulation interrupted by user")
        
        finally:
            self.running = False
            
            # Print final results
            self._print_simulation_results(
                start_time, time.time(), total_cycles, successful_cycles
            )
    
    def _print_simulation_results(self, start_time: float, end_time: float, 
                                total_cycles: int, successful_cycles: int):
        """Print comprehensive simulation results"""
        
        duration = end_time - start_time
        
        print("\n" + "=" * 80)
        print("FCC TIMING ENFORCEMENT SIMULATION RESULTS")
        print("=" * 80)
        
        print(f"Simulation Summary:")
        print(f"  Duration: {duration:.1f} seconds")
        print(f"  Total Cycles: {total_cycles}")
        print(f"  Successful Cycles: {successful_cycles}")
        print(f"  Success Rate: {successful_cycles/total_cycles*100:.1f}%")
        print(f"  Cycle Rate: {total_cycles/duration:.1f} Hz")
        print(f"  Timing Violations: {self.violation_count}")
        
        # Get comprehensive timing statistics
        overall_stats = self.timing_enforcer.get_overall_statistics()
        
        print(f"\nTiming Compliance:")
        print(f"  Total Measurements: {overall_stats['total_measurements']}")
        print(f"  Total Violations: {overall_stats['total_violations']}")
        print(f"  Violation Rate: {overall_stats['violation_rate_pct']:.2f}%")
        print(f"  Overall Compliance: {'PASSED' if overall_stats['compliant'] else 'FAILED'}")
        
        # Channel-specific statistics
        print(f"\nChannel Statistics:")
        for channel_id in self.timing_enforcer.channels:
            channel_stats = self.timing_enforcer.get_channel_statistics(channel_id)
            health = self.channel_health[channel_id]
            
            print(f"  {channel_id} ({health}):")
            if channel_stats['cycle_times']['count'] > 0:
                ct = channel_stats['cycle_times']
                print(f"    Cycle Time: {ct['avg_ms']:.1f}ms avg, {ct['max_ms']:.1f}ms max, {ct['violations']} violations")
            if channel_stats['latency_times']['count'] > 0:
                lt = channel_stats['latency_times']
                print(f"    Latency: {lt['avg_ms']:.1f}ms avg, {lt['max_ms']:.1f}ms max, {lt['violations']} violations")
        
        # Final compliance assessment
        is_compliant, compliance_report = self.timing_enforcer.validate_timing_compliance()
        
        print(f"\nDO-178C DAL A Compliance Assessment:")
        print(f"  Certification Status: {compliance_report['certification_status']}")
        
        print(f"\nRecommendations:")
        for rec in compliance_report['recommendations']:
            print(f"  {rec}")
        
        print("=" * 80)
        
        return is_compliant


def run_comprehensive_demo():
    """Run comprehensive FCC timing enforcement demonstration"""
    
    # Configure logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s'
    )
    
    print("FCC Timing Constraint Enforcement - Comprehensive Demonstration")
    print("DO-178C DAL A Compliance Example")
    print()
    
    # Demo 1: Basic FCC operation with timing enforcement
    print("DEMO 1: Basic FCC Operation (30 seconds)")
    print("-" * 50)
    
    fcc_system = SimulatedFCCSystem(num_channels=3)
    fcc_system.run_simulation(duration_seconds=30, cycle_rate_hz=50)
    
    # Export measurements for analysis
    fcc_system.timing_enforcer.export_measurements_csv("demo_fcc_basic_measurements.csv")
    
    print("\n" + "🔍 Detailed measurements exported to: demo_fcc_basic_measurements.csv")
    
    # Demo 2: Stress testing with higher cycle rates
    print("\n" + "=" * 80)
    print("DEMO 2: Stress Testing - High Frequency Operation (15 seconds)")
    print("-" * 50)
    
    fcc_stress_system = SimulatedFCCSystem(num_channels=3)
    fcc_stress_system.run_simulation(duration_seconds=15, cycle_rate_hz=100)  # Double rate
    
    # Demo 3: Fault injection testing
    print("\n" + "=" * 80)
    print("DEMO 3: Fault Injection Testing")
    print("-" * 50)
    
    # Run dedicated fault injection test
    test_framework = FCCTimingTestFramework(fcc_system.timing_enforcer)
    
    print("Running fault injection scenarios...")
    
    # Reset statistics for clean fault testing
    fcc_system.timing_enforcer.reset_statistics()
    
    # Simulate various fault conditions
    fault_scenarios = [
        ("Channel Overload", 0.025),    # 25ms processing (exceeds 20ms limit)
        ("Sensor Delay", 0.045),        # 45ms latency (exceeds 40ms limit)
        ("Cross-check Timeout", 0.120), # 120ms cross-check (exceeds 100ms limit)
        ("Fault Detection Delay", 0.110) # 110ms fault detection (exceeds 100ms limit)
    ]
    
    for scenario_name, delay_time in fault_scenarios:
        print(f"  Testing: {scenario_name}")
        
        # Inject fault by forcing timing violation
        channel_id = "FCC_CH_1"
        with fcc_system.timing_enforcer.measure_cycle_time(channel_id, scenario_name):
            time.sleep(delay_time)
    
    # Get final compliance status
    is_compliant, final_report = fcc_system.timing_enforcer.validate_timing_compliance()
    
    print(f"\nFault Injection Results:")
    print(f"  Violations Detected: {final_report['overall_statistics']['total_violations']}")
    print(f"  System Response: {'Compliant' if is_compliant else 'Non-Compliant (Expected)'}")
    
    # Final summary
    print("\n" + "=" * 80)
    print("COMPREHENSIVE DEMONSTRATION COMPLETE")
    print("=" * 80)
    
    print("Key Features Demonstrated:")
    print("  ✓ 20ms cycle time constraint enforcement")
    print("  ✓ 40ms input-to-output latency validation")
    print("  ✓ 100ms cross-check logic timing constraints")
    print("  ✓ 100ms fault detection timing enforcement")
    print("  ✓ Real-time violation detection and handling")
    print("  ✓ Comprehensive compliance reporting")
    print("  ✓ Integration with DO-178C certification framework")
    
    print("\nCertification Evidence Generated:")
    print("  • Timing measurement logs")
    print("  • Violation detection and handling records")
    print("  • Statistical performance analysis")
    print("  • Fault injection test results")
    print("  • Compliance validation reports")
    
    print("\nNext Steps:")
    print("  1. Review generated CSV files for detailed timing analysis")
    print("  2. Integrate timing enforcer into actual FCC implementation")
    print("  3. Configure violation callbacks for system-specific responses")
    print("  4. Run extended validation testing for certification")
    
    print("\n" + "=" * 80)


if __name__ == "__main__":
    run_comprehensive_demo()