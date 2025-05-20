/**
 * @file documentation.h
 * @brief Main documentation file for the Autopilot System
 * 
 * This file contains documentation groups and namespaces for 
 * organizing the documentation related to certification.
 * 
 * @note This file should not be included in any source files.
 */

#ifndef DOCUMENTATION_H
#define DOCUMENTATION_H

/**
 * @namespace ap
 * @brief Autopilot system namespace
 * 
 * All components of the autopilot system are contained in this namespace.
 */

/**
 * @defgroup fcc Flight Control Computers
 * @brief Flight Control Computers (FCCs) - DAL A
 * 
 * @requirement FCC-001 FCCs shall execute real-time control algorithms that continuously adjust aircraft
 * control surfaces based on pilot selections, active autopilot modes, and sensor inputs.
 * 
 * @requirement FCC-002 Each FCC channel shall receive and process validated sensor inputs (airspeed, altitude,
 * attitude, AoA, inertial data) and generate actuator commands at a nominal update rate of 50 Hz.
 * 
 * @requirement FCC-003 The FCCs shall support multiple autopilot modes by accepting high-level commands from
 * the Autopilot Flight Director / Mode Manager and converting them into low-level control surface deflections.
 * 
 * @performance FCC-P001 Each FCC iteration cycle shall complete within 20 ms to ensure timely control loop responses.
 * 
 * @performance FCC-P002 Total loop delay from sensor input to actuator command shall not exceed 40 ms in nominal conditions.
 * 
 * @performance FCC-P003 Altitude hold accuracy: ±50 ft of target altitude in steady cruise conditions (no more than moderate turbulence).
 * 
 * @performance FCC-P004 Heading hold accuracy: ±2° in nominal flight envelope.
 * 
 * @performance FCC-P005 The FCC CPU utilization shall not exceed 70% of available processing power at peak demand.
 * 
 * @safety FCC-S001 For DAL A or B allocations, each FCC shall operate in at least a dual-redundant configuration.
 * 
 * @safety FCC-S002 The FCCs shall detect input data discrepancies within 100 ms of occurrence.
 * 
 * @certification FCC-C001 Software that commands primary flight controls shall be developed to meet DO-178C DAL A objectives.
 * 
 * @certification FCC-C002 System-level safety analyses per ARP4754A shall confirm the FCC design meets hazard mitigations.
 * 
 * @dal DAL A
 */

/**
 * @defgroup afdm Autopilot Flight Director & Mode Manager
 * @brief Autopilot Flight Director & Mode Manager - DAL B
 * 
 * @requirement AFDM-001 The Flight Director/Mode Manager shall interpret pilot selections and flight plan data,
 * then issue discrete mode commands.
 * 
 * @requirement AFDM-002 Transition rules between modes shall be explicitly defined in software logic, ensuring
 * no abrupt or contradictory control commands.
 * 
 * @requirement AFDM-003 Pilot override shall be recognized immediately (< 100 ms), disengaging or suspending
 * the active mode as required.
 * 
 * @performance AFDM-P001 Engaging a new mode shall occur within 1 second after pilot selection.
 * 
 * @performance AFDM-P002 Mode annunciations on cockpit displays and aural alerts must update consistently within
 * 0.5 seconds of mode engagement/disengagement.
 * 
 * @safety AFDM-S001 Mode management software shall meet DO-178C DAL B requirements.
 * 
 * @certification AFDM-C001 Requirement-based testing (per DO-178C Objectives A-3, A-4) ensures each mode
 * function is exercised under nominal and off-nominal conditions.
 * 
 * @dal DAL B
 */

/**
 * @defgroup sdf Sensor Interfaces & Data Fusion
 * @brief Sensor Interfaces & Data Fusion - DAL A/B
 * 
 * @requirement SDF-001 The system shall accept real-time data from pitot-static systems, INS/GPS, and AoA sensors.
 * 
 * @requirement SDF-002 The data fusion process must filter and reconcile sensor discrepancies.
 * 
 * @requirement SDF-003 Invalid or spurious sensor data shall be flagged within 200 ms, triggering fallback
 * data sources or pilot alerts.
 * 
 * @performance SDF-P001 Sensor data inputs must be processed at a minimum of 40 Hz for stable autopilot control loops.
 * 
 * @performance SDF-P002 The system shall not exceed ±3 knots error in airspeed measurement when sensors are
 * within design limits.
 * 
 * @performance SDF-P003 End-to-end sensor pipeline latency must be < 50 ms in normal operation.
 * 
 * @safety SDF-S001 Software that reads and validates safety-critical sensor data must meet at least DAL B.
 * 
 * @safety SDF-S002 The sensor interface software shall run built-in self-tests at power-up and periodically
 * to detect malfunctioning lines or boards.
 * 
 * @dal DAL A/B (depending on function)
 */

/**
 * @defgroup fep Flight Envelope Protection
 * @brief Flight Envelope Protection (FEP) - DAL A
 * 
 * @requirement FEP-001 FEP shall continuously monitor speed, angle-of-attack, bank, and pitch angles,
 * intervening if the aircraft approaches or exceeds safe operating limits.
 * 
 * @requirement FEP-002 FEP can override or limit autopilot control inputs whenever it detects an impending
 * stall, overspeed, or overbank condition.
 * 
 * @requirement FEP-003 Operators must be alerted via visual or aural warnings.
 * 
 * @performance FEP-P001 From detection of an envelope exceedance condition to autopilot override command shall
 * occur within 200 ms.
 * 
 * @performance FEP-P002 FEP shall limit pitch-up commands to maintain AoA below a certain threshold, with an
 * accuracy of ±0.5° AoA.
 * 
 * @performance FEP-P003 If the aircraft's speed approaches 5 knots below VMO, FEP initiates a nose-up pitch
 * command or other limiting action to prevent exceedance.
 * 
 * @safety FEP-S001 Because loss of envelope protection in certain aircraft types could lead to a catastrophic
 * event, the FEP software is typically assigned DAL A.
 * 
 * @certification FEP-C001 System-level hazard analyses must confirm that FEP alerts and interventions mitigate
 * catastrophic flight conditions.
 * 
 * @dal DAL A
 */

/**
 * @defgroup sps Stall Protection
 * @brief Stall Protection System (SPS) - DAL A
 * 
 * @requirement SPS-001 The Stall Protection function shall monitor AoA, airspeed trends, and pitch rates to
 * identify approach-to-stall or stall events.
 * 
 * @requirement SPS-002 Provide alerts (e.g., stick shaker) and initiate corrective actions.
 * 
 * @requirement SPS-003 If Stall Protection triggers and the autopilot is active, the system must either coordinate
 * with or temporarily override autopilot pitch commands to reduce AoA.
 * 
 * @performance SPS-P001 The threshold for pre-stall warning must activate at least 5 knots above actual stall speed.
 * 
 * @performance SPS-P002 The system shall maintain at least a 3-second warning prior to entering a fully stalled
 * condition, under nominal flight conditions.
 * 
 * @performance SPS-P003 If the pilot does not correct the approach-to-stall, a stick pusher command shall activate
 * within 1 second of sustained critical AoA exceedance.
 * 
 * @safety SPS-S001 Because incorrect stall detection or pusher activation can be hazardous, the Stall Protection
 * logic typically falls under DAL A.
 * 
 * @certification SPS-C001 The measured AoA at warning onset vs. actual stall AoA must match the design margin.
 * 
 * @certification SPS-C002 The stick pusher commands quickly enough to reduce AoA by at least 2°/second from
 * the approach-to-stall condition.
 * 
 * @dal DAL A
 */

/**
 * @defgroup cert Certification Framework
 * @brief General Certification Framework and Requirements
 * 
 * @requirement CERT-001 All high-criticality (DAL A/B) software modules shall achieve the required level of
 * structural coverage (DAL A → MC/DC coverage, DAL B → Decision coverage).
 * 
 * @requirement CERT-002 Verification artifacts must trace back to each software requirement.
 * 
 * @requirement CERT-003 Each autopilot system component is allocated to a development assurance level consistent
 * with the top-level system safety assessment (SSA).
 * 
 * @requirement CERT-004 Internal and external interface requirements reflect the system-level safety and
 * performance objectives.
 * 
 * @requirement CERT-005 Each function must not exceed cycle time constraints or introduce latencies that
 * jeopardize safe flight control response.
 * 
 * @certification CERT-C001 Requirements Traceability Matrix showing coverage of every functional, safety, and
 * performance requirement across all test phases.
 * 
 * @certification CERT-C002 Structural Coverage Analysis Report ensuring DO-178C objectives.
 * 
 * @certification CERT-C003 System Safety Assessment artifacts referencing ARP4754A compliance and fault-tolerance
 * strategies.
 * 
 * @certification CERT-C004 Issue/Anomaly Log with no open catastrophic or hazardous defects at release.
 */

#endif // DOCUMENTATION_H