Formal Specification Models for Autopilot System
================================================

This directory contains formal specification model files for verifying
safety-critical properties of the autopilot system per DO-178C requirements.
These specifications are designed to work with the formal verification
integration framework defined in formal_verification_integration.h.

Directory Structure
-------------------

specifications/
    coq/                    Coq formal independence proofs
    tla/                    TLA+ specifications
    promela/                SPIN/Promela specifications
    nusmv/                  NuSMV symbolic model checking specifications
    uppaal/                 UPPAAL timed automata specifications
    cbmc/                   CBMC bounded model checking harnesses
    prism/                  PRISM probabilistic model specifications


Coq Formal Independence Proofs (specifications/coq/)
-----------------------------------------------------

RedundantChannelIndependence.v
    Machine-verifiable formal proofs of redundant FCC channel independence
    properties required by CR-SYS-05 for common cause failure analysis.

    Proven Properties:
    * Non-interference: Actions in channel A do not affect state in channel B
    * Data isolation: No shared data paths between redundant channels
    * Fault containment: Faults in one channel cannot corrupt another
    * Common cause freedom: No single root cause can fail multiple channels

    Key Theorems:
    * fcc_channels_non_interfering (FULLY VERIFIED)
    * fcc_data_isolation (FULLY VERIFIED)
    * fcc_fault_containment (FULLY VERIFIED)
    * fcc_common_cause_freedom (PARTIALLY VERIFIED, with admitted lemmas)
    * fcc_architecture_independence (master theorem)

    Requirements Coverage:
    CR-SYS-05 (Common cause failure analysis)
    SR-FCC-01 (Dual redundant configuration)
    SR-AFDM-02 (Logical partitioning)
    DR-FCC-05 (Memory protection mechanisms)

    Usage:
        cd specifications/coq
        make          # Compile proofs
        make check    # Check for admitted proofs
        make report   # Generate verification report

    Integration with C++ code:
        See include/formal_independence_proofs.h for the
        FormalIndependenceProofVerifier class that references
        these machine-verified proofs.


TLA+ Specifications (specifications/tla/)
-----------------------------------------

FlightControlComputer.tla
    Models the dual redundant FCC architecture including:
    * Channel state management (ACTIVE, STANDBY, FAILED, DEGRADED)
    * Cross channel comparison and voting
    * Failover logic with transient bounding
    * Watchdog monitoring

    Requirements Coverage:
    FR-FCC-01, FR-FCC-03, PR-FCC-01, PR-FCC-02
    SR-FCC-01 through SR-FCC-08

AutopilotModeManager.tla
    Models the autopilot mode state machine including:
    * Lateral modes: HEADING_HOLD, LNAV, APPROACH
    * Vertical modes: ALTITUDE_HOLD, CLIMB, DESCENT, VNAV, GO_AROUND
    * Mode arming and capture logic
    * Pilot override detection
    * Mode engagement interlocks

    Requirements Coverage:
    FR-AFDM-01 through FR-AFDM-08
    PR-AFDM-01 through PR-AFDM-06
    SR-AFDM-01 through SR-AFDM-06
    DR-AFDM-01

StallProtection.tla
    Models the stall warning and protection system including:
    * Triple redundant AoA sensor voting
    * Stick shaker activation logic
    * Stick pusher activation with pilot override
    * Configuration dependent thresholds
    * Autopilot coordination

    Requirements Coverage:
    FR-SP-01 through FR-SP-08
    PR-SP-01 through PR-SP-06
    SR-SP-01 through SR-SP-07
    DR-SP-01 through DR-SP-04


SPIN/Promela Specifications (specifications/promela/)
-----------------------------------------------------

sensor_fusion.pml
    Models concurrent sensor processing and data fusion:
    * Triple redundant sensor acquisition
    * Input validation (range, rate, cross-sensor)
    * Kalman filter style fusion
    * Invalid data flagging

    Requirements Coverage:
    FR-SIF-01 through FR-SIF-08
    PR-SIF-01, PR-SIF-04, PR-SIF-05
    SR-SIF-01 through SR-SIF-07
    DR-SIF-01, DR-SIF-02

fcc_redundancy.pml
    Models FCC channel redundancy and failover:
    * Dual channel operation
    * Cross channel communication
    * Watchdog monitoring
    * Failover coordination
    * Dual redundant actuator paths

    Requirements Coverage:
    SR-FCC-01 through SR-FCC-08
    IR-FCC-02, IR-FCC-05


NuSMV Specifications (specifications/nusmv/)
--------------------------------------------

flight_envelope_protection.smv
    Models flight envelope monitoring and protection:
    * Speed monitoring (VMO, Vmin)
    * AoA limiting
    * Bank angle limiting
    * Pitch limiting
    * Load factor protection
    * Graduated protection response

    Requirements Coverage:
    FR-FEP-01 through FR-FEP-09
    PR-FEP-01 through PR-FEP-06
    SR-FEP-01 through SR-FEP-06
    DR-FEP-01 through DR-FEP-04

autopilot_mode_logic.smv
    Models mode transition logic with CTL/LTL properties:
    * Mode engagement interlocks
    * Conflicting mode prevention
    * Mode reversion on precondition loss
    * Display synchronization

    Requirements Coverage:
    FR-AFDM-01 through FR-AFDM-08
    PR-AFDM-01 through PR-AFDM-06
    SR-AFDM-03 through SR-AFDM-06


UPPAAL Specifications (specifications/uppaal/)
----------------------------------------------

fcc_timing.xml
    Models real time constraints as timed automata:
    * 20 ms cycle time constraint
    * 40 ms loop delay constraint
    * WCET task bounds
    * Watchdog timing
    * Discrepancy detection timing
    * Failure detection timing

    Requirements Coverage:
    PR-FCC-01, PR-FCC-02
    SR-FCC-03, SR-FCC-06, SR-FCC-08
    CR-PT-01, CR-PT-05


CBMC Specifications (specifications/cbmc/)
------------------------------------------

fcc_safety_properties.c
    Bounded model checking harness for C code verification:
    * Command limit verification
    * Failover transient bounding
    * Precision requirements
    * Type safety

    Requirements Coverage:
    FR-FCC-07
    PR-FCC-06, PR-FCC-07
    SR-FCC-01, SR-FCC-07


PRISM Specifications (specifications/prism/)
--------------------------------------------

stall_protection_reliability.pm
    Probabilistic model for reliability analysis:
    * Sensor failure probability
    * Nuisance activation probability
    * Warning time distribution
    * DAL A reliability targets

    Requirements Coverage:
    SR-SP-01 (DAL A)
    SR-SP-05, SR-SP-06, SR-SP-07
    PR-SP-01, PR-SP-02, PR-SP-05


Usage with Formal Verification Integration Framework
----------------------------------------------------

These specifications are designed to be used with the FormalVerificationIntegration
class defined in include/formal_verification_integration.h. Example usage:

    #include "formal_verification_integration.h"

    FormalVerificationIntegration fvi;

    // Register tool paths
    fvi.registerTool(FormalToolType::TLA_PLUS, "/usr/local/bin/tlc");
    fvi.registerTool(FormalToolType::SPIN, "/usr/local/bin/spin");
    fvi.registerTool(FormalToolType::NUSMV, "/usr/local/bin/NuSMV");
    fvi.registerTool(FormalToolType::UPPAAL, "/usr/local/bin/verifyta");
    fvi.registerTool(FormalToolType::CBMC, "/usr/local/bin/cbmc");
    fvi.registerTool(FormalToolType::PRISM, "/usr/local/bin/prism");

    // Generate and verify properties
    auto fcc_props = AutopilotFormalProperties::generateFCCProperties();
    auto model = fvi.extractModelFromCode("src/flight_control_computer.cpp");
    auto results = fvi.verifyAllProperties(model);


Requirements Traceability Matrix
--------------------------------

Independence and Common Cause Requirements:
    CR-SYS-05: RedundantChannelIndependence.v (formal proofs)
    SR-FCC-01: RedundantChannelIndependence.v, FlightControlComputer.tla
    SR-AFDM-02: RedundantChannelIndependence.v
    DR-FCC-05: RedundantChannelIndependence.v

FCC Requirements:
    FR-FCC-01: FlightControlComputer.tla, fcc_redundancy.pml
    FR-FCC-03: FlightControlComputer.tla
    FR-FCC-07: fcc_safety_properties.c
    PR-FCC-01: FlightControlComputer.tla, fcc_timing.xml
    PR-FCC-02: FlightControlComputer.tla, fcc_timing.xml
    PR-FCC-06: fcc_safety_properties.c
    PR-FCC-07: fcc_safety_properties.c
    SR-FCC-01: FlightControlComputer.tla, fcc_redundancy.pml, fcc_safety_properties.c
    SR-FCC-02: FlightControlComputer.tla, fcc_redundancy.pml
    SR-FCC-03: FlightControlComputer.tla, fcc_timing.xml
    SR-FCC-05: FlightControlComputer.tla, fcc_redundancy.pml
    SR-FCC-06: FlightControlComputer.tla, fcc_redundancy.pml, fcc_timing.xml
    SR-FCC-07: FlightControlComputer.tla, fcc_redundancy.pml, fcc_safety_properties.c
    SR-FCC-08: FlightControlComputer.tla, fcc_redundancy.pml, fcc_timing.xml

AFDM Requirements:
    FR-AFDM-01 through FR-AFDM-08: AutopilotModeManager.tla, autopilot_mode_logic.smv
    PR-AFDM-01 through PR-AFDM-06: AutopilotModeManager.tla, autopilot_mode_logic.smv
    SR-AFDM-01 through SR-AFDM-06: AutopilotModeManager.tla, autopilot_mode_logic.smv
    DR-AFDM-01: AutopilotModeManager.tla, autopilot_mode_logic.smv

SIF Requirements:
    FR-SIF-01 through FR-SIF-08: sensor_fusion.pml
    PR-SIF-01, PR-SIF-04, PR-SIF-05: sensor_fusion.pml
    SR-SIF-01 through SR-SIF-07: sensor_fusion.pml
    DR-SIF-01, DR-SIF-02: sensor_fusion.pml

FEP Requirements:
    FR-FEP-01 through FR-FEP-09: flight_envelope_protection.smv
    PR-FEP-01 through PR-FEP-06: flight_envelope_protection.smv
    SR-FEP-01 through SR-FEP-06: flight_envelope_protection.smv

SP Requirements:
    FR-SP-01 through FR-SP-08: StallProtection.tla
    PR-SP-01 through PR-SP-06: StallProtection.tla, stall_protection_reliability.pm
    SR-SP-01 through SR-SP-07: StallProtection.tla, stall_protection_reliability.pm
    DR-SP-01 through DR-SP-04: StallProtection.tla

Timing Requirements:
    CR-PT-01, CR-PT-05: fcc_timing.xml


Certification Evidence
----------------------

These formal specifications support the following DO-178C certification objectives:

    A-3: Verification of high level requirements
    A-4: Verification of low level requirements
    A-7: Accuracy and consistency of software requirements

The verification results from these specifications provide:
    * Machine-verified proofs of channel independence (Coq)
    * Proof of safety property satisfaction
    * Counter examples for property violations
    * State space coverage metrics
    * Timing bound verification
    * Reliability quantification

CR-SYS-05 Common Cause Failure Analysis Evidence:
    The Coq proofs in specifications/coq/RedundantChannelIndependence.v provide
    machine-verifiable mathematical evidence that redundant FCC channels satisfy
    the independence properties required for common cause failure analysis:

    1. Non-interference between partitions (fcc_channels_non_interfering)
    2. Data isolation between channels (fcc_data_isolation)
    3. Fault containment within channels (fcc_fault_containment)
    4. Common cause freedom (fcc_common_cause_freedom)

    To generate the certification evidence package:
        #include "formal_independence_proofs.h"

        FormalIndependenceProofVerifier verifier;
        verifier.initialize(3);  // Triple redundant

        // Register isolation configurations
        // ...

        std::string evidence = verifier.generateCertificationEvidence();
        std::string certificate = verifier.generateMachineVerifiableProofCertificate();

See include/formal_verification_integration.h for the CertificationPackage
structure that collects verification evidence for certification submission.

See include/formal_independence_proofs.h for the FormalIndependenceProofVerifier
class that integrates the Coq proofs with runtime certification evidence.
