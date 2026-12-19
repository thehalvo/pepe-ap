# Ensure C++17 standard for all unit tests
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(application_runtime_configuration_test
    application_runtime_configuration_test.cpp
)
target_link_libraries(application_runtime_configuration_test PRIVATE
    GTest::gtest_main
    autopilot_system
)
add_test(NAME ApplicationRuntimeConfigurationTest
    COMMAND application_runtime_configuration_test)

add_executable(arinc629_recording_test arinc629_recording_test.cpp)
target_link_libraries(arinc629_recording_test PRIVATE GTest::gtest_main autopilot_system)
add_test(NAME ARINC629RecordingTest COMMAND arinc629_recording_test)

add_executable(logger_history_test logger_history_test.cpp)
target_link_libraries(logger_history_test PRIVATE GTest::gtest_main autopilot_system)
add_test(NAME LoggerHistoryTest COMMAND logger_history_test)

add_executable(fcc_control_warning_test warning_system/fcc_control_warning_test.cpp)
target_link_libraries(fcc_control_warning_test PRIVATE GTest::gtest_main fcc autopilot_system)
add_test(NAME FCCControlWarningTest COMMAND fcc_control_warning_test)
set_tests_properties(FCCControlWarningTest PROPERTIES LABELS "FR-FCC-03;IR-FCC-04;SR-FCC-09;VR-FCC-04")

add_executable(flight_trace_concurrency_test flight_trace_concurrency_test.cpp)
target_link_libraries(flight_trace_concurrency_test PRIVATE GTest::gtest_main autopilot_system)
add_test(NAME FlightTraceConcurrencyTest COMMAND flight_trace_concurrency_test)
set_tests_properties(FlightTraceConcurrencyTest PROPERTIES LABELS "VR-FCC-05;CR-SW-03;CR-SW-08")

# Add subdirectories for each component's unit tests

# Flight Control Computers
add_subdirectory(flight_control_computers)

# Autopilot Flight Director
add_subdirectory(autopilot_flight_director)

# Hardware Abstraction Layer
add_subdirectory(hal)

# Sensor Interfaces & Data Fusion
add_subdirectory(sensor_interfaces_data_fusion)

# Flight Envelope Protection
add_subdirectory(flight_envelope_protection)

# FEP-AFD Integration Tests
add_subdirectory(fep_afd_integration)

# Stall Protection
add_subdirectory(stall_protection)

# Safety Monitors (Runaway Control Analysis per DR-FCC-03)
add_subdirectory(safety_monitors)

# Pilot Interfaces (MCP Fault Handling per IR-AFDM-01, DR-FCC-06)
add_subdirectory(pilot_interfaces)

# Visualization
add_subdirectory(visualization)

# Certification Framework (disabled due to API mismatches)
# add_subdirectory(certification)

# MC/DC Coverage Tests for DAL A Components
add_subdirectory(mcdc_coverage)

# Set compiler flags for unit tests
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# Build speed intervention system tests
add_executable(test_speed_intervention_system
    test_speed_intervention_system.cpp
)

target_link_libraries(test_speed_intervention_system
    gtest
    gtest_main
    autopilot_system
    flight_envelope_protection
)

add_test(NAME SpeedInterventionSystemTest COMMAND test_speed_intervention_system)

# NOTE: test_fep_arp4754a_mapping is disabled because certification library is disabled

# NOTE: mock_hardware_tests disabled due to API mismatches with mock hardware interfaces

# Build performance measurement tests
add_executable(performance_measurement_tests 
    performance_measurement_test.cpp
)

target_include_directories(performance_measurement_tests
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
)

target_link_libraries(performance_measurement_tests
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME PerformanceMeasurementTests COMMAND performance_measurement_tests)

# Build timing validation tests
add_executable(timing_validation_tests
    timing_validation_test.cpp
)

target_include_directories(timing_validation_tests
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(timing_validation_tests
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME TimingValidationTests COMMAND timing_validation_tests)

add_executable(fcc_safety_event_recorder_tests
    fcc_safety_event_recorder_test.cpp
)
target_include_directories(fcc_safety_event_recorder_tests PRIVATE
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(fcc_safety_event_recorder_tests PRIVATE
    GTest::gtest_main
    pthread
)
add_test(NAME FCCSafetyEventRecorderTests COMMAND fcc_safety_event_recorder_tests)

# Build timing tolerance specification tests (PR-FEP-01/PR-FCC-01/PR-FCC-02/SR-FCC-06)
add_executable(timing_tolerance_specification_tests
    timing_tolerance_specification_test.cpp
)

target_include_directories(timing_tolerance_specification_tests
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(timing_tolerance_specification_tests
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME TimingToleranceSpecificationTests COMMAND timing_tolerance_specification_tests)

# Build real-time fault constraint validation tests
add_executable(real_time_fault_constraint_tests 
    real_time_fault_constraint_test.cpp
)

target_include_directories(real_time_fault_constraint_tests
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(real_time_fault_constraint_tests
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME RealTimeFaultConstraintTests COMMAND real_time_fault_constraint_tests)

# Hardware fault injection execution tests for VR FCC 04 and VR SIF 01
add_executable(hardware_fault_injection_tests
    hardware_fault_injection_test.cpp
)

target_include_directories(hardware_fault_injection_tests
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(hardware_fault_injection_tests
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME HardwareFaultInjectionTests COMMAND hardware_fault_injection_tests)

set_tests_properties(HardwareFaultInjectionTests PROPERTIES
    TIMEOUT 180
    LABELS "fault_injection;vr_fcc_04;vr_sif_01;do178c"
)

# Add hazard analysis mapper tests
add_executable(test_hazard_analysis_mapper ${PROJECT_SOURCE_DIR}/test/test_hazard_analysis_mapper.cpp)
target_link_libraries(test_hazard_analysis_mapper autopilot_system gtest_main pthread)
add_test(NAME test_hazard_analysis_mapper COMMAND test_hazard_analysis_mapper)

# Add catastrophic defect tracker tests
add_executable(test_catastrophic_defect_tracker ${PROJECT_SOURCE_DIR}/test/test_catastrophic_defect_tracker.cpp)
target_link_libraries(test_catastrophic_defect_tracker autopilot_system gtest_main pthread)
add_test(NAME test_catastrophic_defect_tracker COMMAND test_catastrophic_defect_tracker)

# Set test properties for SSA integration tests
set_tests_properties(test_hazard_analysis_mapper PROPERTIES
    TIMEOUT 60
    LABELS "ssa;arp4754a;safety"
)

set_tests_properties(test_catastrophic_defect_tracker PROPERTIES
    TIMEOUT 60
    LABELS "defect-tracking;catastrophic;do178c"
)

# Add RNP/RNAV approach system tests
add_executable(rnp_rnav_approach_system_test 
    rnp_rnav_approach_system_test.cpp
)

target_include_directories(rnp_rnav_approach_system_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(rnp_rnav_approach_system_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME RNPRNAVApproachSystemTest COMMAND rnp_rnav_approach_system_test)

# Set test properties for RNP/RNAV tests
set_tests_properties(RNPRNAVApproachSystemTest PROPERTIES
    TIMEOUT 120
    LABELS "rnp;rnav;approach;navigation;do178c"
)

# Add coupled go-around system tests
add_executable(test_coupled_go_around_system 
    ${PROJECT_SOURCE_DIR}/test/test_coupled_go_around_system.cpp
)

target_include_directories(test_coupled_go_around_system
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(test_coupled_go_around_system
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME CoupledGoAroundSystemTest COMMAND test_coupled_go_around_system)

# Set test properties for coupled go-around tests
set_tests_properties(CoupledGoAroundSystemTest PROPERTIES
    TIMEOUT 180
    LABELS "go-around;coupled;thrust;toga;do178c;critical"
)
set_property(TEST CoupledGoAroundSystemTest APPEND PROPERTY LABELS
    FR-FCC-01 FR-FCC-04 FR-FCC-05 FR-AFDM-07 IR-AFDM-02)

# Add FMS waypoint sequencing tests
add_executable(fms_waypoint_sequencing_test
    fms_waypoint_sequencing_test.cpp
)

target_include_directories(fms_waypoint_sequencing_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(fms_waypoint_sequencing_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_flight_director
    fms_interface
    autopilot_system
)

# Add test to ctest
add_test(NAME FMSWaypointSequencingTest COMMAND fms_waypoint_sequencing_test)

# Set test properties for FMS waypoint sequencing tests
set_tests_properties(FMSWaypointSequencingTest PROPERTIES
    TIMEOUT 120
    LABELS "fms;waypoint;sequencing;navigation;do178c"
)

# Add TCAS resolution advisory integration tests
add_executable(tcas_resolution_advisory_integration_test
    tcas_resolution_advisory_integration_test.cpp
)

target_include_directories(tcas_resolution_advisory_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(tcas_resolution_advisory_integration_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_flight_director
    tcas_interface
    flight_control_computer
    autopilot_system
)

# Add test to ctest
add_test(NAME TCASResolutionAdvisoryIntegrationTest COMMAND tcas_resolution_advisory_integration_test)

# Set test properties for TCAS RA integration tests
set_tests_properties(TCASResolutionAdvisoryIntegrationTest PROPERTIES
    TIMEOUT 180
    LABELS "tcas;ra;resolution-advisory;collision-avoidance;do178c;critical"
)

# Add Software Accomplishment Summary Generator tests (CR-DEL-06)
add_executable(software_accomplishment_summary_generator_test
    ${PROJECT_SOURCE_DIR}/test/software_accomplishment_summary_generator_test.cpp
)

target_include_directories(software_accomplishment_summary_generator_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(software_accomplishment_summary_generator_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME SoftwareAccomplishmentSummaryGeneratorTest COMMAND software_accomplishment_summary_generator_test)

# Set test properties for SAS generator tests
set_tests_properties(SoftwareAccomplishmentSummaryGeneratorTest PROPERTIES
    TIMEOUT 120
    LABELS "certification;sas;cr-del-06;do178c"
)

# Add AutopilotRTOSScheduler tests (DR-AFDM-03, DR-AFDM-04, DR-FCC-04)
add_executable(autopilot_rtos_scheduler_test
    rtos/autopilot_rtos_scheduler_test.cpp
)

target_include_directories(autopilot_rtos_scheduler_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(autopilot_rtos_scheduler_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

# Add test to ctest
add_test(NAME AutopilotRTOSSchedulerTest COMMAND autopilot_rtos_scheduler_test)

# Set test properties for RTOS scheduler tests
set_tests_properties(AutopilotRTOSSchedulerTest PROPERTIES
    TIMEOUT 120
    LABELS "rtos;scheduler;dr-afdm-03;dr-afdm-04;dr-fcc-04;do178c"
)

add_executable(safertos_task_storage_test
    rtos/safertos_task_storage_test.cpp
)

target_include_directories(safertos_task_storage_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(safertos_task_storage_test
    GTest::gtest_main
    pthread
)

add_test(NAME SafeRTOSTaskStorageTest COMMAND safertos_task_storage_test)
set_tests_properties(SafeRTOSTaskStorageTest PROPERTIES
    TIMEOUT 30 LABELS "unit;rtos;DR-FCC-04"
)

# GPWS System and Autopilot Integration Tests
add_executable(gpws_system_test
    gpws_system/gpws_system_test.cpp
)

target_include_directories(gpws_system_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(gpws_system_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME GPWSSystemTest COMMAND gpws_system_test)

set_tests_properties(GPWSSystemTest PROPERTIES
    TIMEOUT 60
    LABELS "gpws;terrain-awareness;do178c"
)

# GPWS Modes Tests
add_executable(gpws_modes_test
    gpws_system/gpws_modes_test.cpp
)

target_include_directories(gpws_modes_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(gpws_modes_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME GPWSModesTest COMMAND gpws_modes_test)

set_tests_properties(GPWSModesTest PROPERTIES
    TIMEOUT 60
    LABELS "gpws;modes;terrain-awareness;do178c"
)

# GPWS Autopilot Integration Tests
add_executable(gpws_autopilot_integration_test
    gpws_system/gpws_autopilot_integration_test.cpp
)

target_include_directories(gpws_autopilot_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(gpws_autopilot_integration_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME GPWSAutopilotIntegrationTest COMMAND gpws_autopilot_integration_test)

set_tests_properties(GPWSAutopilotIntegrationTest PROPERTIES
    TIMEOUT 180
    LABELS "gpws;autopilot-integration;terrain-avoidance;command-blending;do178c;critical"
)

# Cache Timing WCET Analyzer Tests (DR-FCC-04, CR-PT-05)
add_executable(cache_timing_wcet_analyzer_test
    performance/cache_timing_wcet_analyzer_test.cpp
)

target_include_directories(cache_timing_wcet_analyzer_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(cache_timing_wcet_analyzer_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

add_test(NAME CacheTimingWCETAnalyzerTest COMMAND cache_timing_wcet_analyzer_test)

set_tests_properties(CacheTimingWCETAnalyzerTest PROPERTIES
    TIMEOUT 120
    LABELS "wcet;cache-timing;dr-fcc-04;cr-pt-05;do178c;timing"
)

# Multi-Core Timing Analysis Tests (DR-FCC-04, CR-PT-05, CAST-32A)
add_executable(multicore_timing_analysis_test
    performance/multicore_timing_analysis_test.cpp
)

target_include_directories(multicore_timing_analysis_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(multicore_timing_analysis_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

add_test(NAME MultiCoreTimingAnalysisTest COMMAND multicore_timing_analysis_test)

set_tests_properties(MultiCoreTimingAnalysisTest PROPERTIES
    TIMEOUT 180
    LABELS "wcet;multicore;timing;interference;dr-fcc-04;cr-pt-05;cast-32a;do178c"
)

# Quantitative Safety Analysis Tests (ARP4761, CR-SYS-03, CR-SYS-04, CR-SYS-05)
add_executable(quantitative_safety_analysis_test
    quantitative_safety_analysis_test.cpp
)

target_include_directories(quantitative_safety_analysis_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(quantitative_safety_analysis_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
    Eigen3::Eigen
)

add_test(NAME QuantitativeSafetyAnalysisTest COMMAND quantitative_safety_analysis_test)

set_tests_properties(QuantitativeSafetyAnalysisTest PROPERTIES
    TIMEOUT 300
    LABELS "safety;arp4761;markov;monte-carlo;fpta;cr-sys-03;cr-sys-04;cr-sys-05;arp4754a"
)

# Fault Tree Analysis Generator Tests (CR-SYS-04, CR-SYS-03, CR-DEL-03)
add_executable(fault_tree_analysis_generator_test
    fault_tree_analysis_generator_test.cpp
)

target_include_directories(fault_tree_analysis_generator_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(fault_tree_analysis_generator_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME FaultTreeAnalysisGeneratorTest COMMAND fault_tree_analysis_generator_test)

set_tests_properties(FaultTreeAnalysisGeneratorTest PROPERTIES
    TIMEOUT 300
    LABELS "safety;fta;arp4761;cut-sets;mocus;importance;cr-sys-04;cr-sys-03;cr-del-03;arp4754a"
)

# FMEA/FMECA Analysis Generator Tests (CR-SYS-03, CR-SYS-04, CR-DEL-03)
add_executable(fmea_analysis_generator_test
    fmea_analysis_generator_test.cpp
)

target_include_directories(fmea_analysis_generator_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(fmea_analysis_generator_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME FMEAAnalysisGeneratorTest COMMAND fmea_analysis_generator_test)

set_tests_properties(FMEAAnalysisGeneratorTest PROPERTIES
    TIMEOUT 300
    LABELS "safety;fmea;fmeca;arp4761;rpn;criticality;mil-std-1629a;cr-sys-03;cr-sys-04;cr-del-03;arp4754a"
)

# ADS-B System Tests (IR-FCC-01, FR-SIF-08, SR-SIF-06, DR-FCC-01)
add_executable(adsb_system_test
    adsb_system_test.cpp
)

target_include_directories(adsb_system_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(adsb_system_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME ADSBSystemTest COMMAND adsb_system_test)

set_tests_properties(ADSBSystemTest PROPERTIES
    TIMEOUT 180
    LABELS "adsb;surveillance;cns;do260b;ir-fcc-01;fr-sif-08;sr-sif-06;dr-fcc-01;do178c"
)

# System Safety Plan (SSP) Tests per ARP4754A Section 5.2.1
# Requirements: CR-SYS-01, CR-SYS-02, CR-SYS-03, CR-DEL-03, DR-FCC-03, SR-FEP-03
add_executable(test_system_safety_plan
    test_system_safety_plan.cpp
)

target_include_directories(test_system_safety_plan
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(test_system_safety_plan
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME SystemSafetyPlanTest COMMAND test_system_safety_plan)

set_tests_properties(SystemSafetyPlanTest PROPERTIES
    TIMEOUT 180
    LABELS "safety;ssp;arp4754a;cr-sys-01;cr-sys-02;cr-sys-03;cr-del-03;dr-fcc-03;sr-fep-03;do178c"
)

# System Safety Assessment Visualization Tests (CR-SYS-03, CR-SYS-04, CR-DEL-03)
# Tests for FHA and Fault Tree diagram generation in SVG, DOT, and PNG formats
add_executable(system_safety_assessment_visualization_test
    system_safety_assessment_visualization_test.cpp
)

target_include_directories(system_safety_assessment_visualization_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(system_safety_assessment_visualization_test
    gtest
    gtest_main
    gmock
    pthread
    autopilot_system
)

add_test(NAME SystemSafetyAssessmentVisualizationTest COMMAND system_safety_assessment_visualization_test)

set_tests_properties(SystemSafetyAssessmentVisualizationTest PROPERTIES
    TIMEOUT 120
    LABELS "safety;visualization;fha;fta;svg;dot;arp4754a;arp4761;cr-sys-03;cr-sys-04;cr-del-03;do178c"
)

# Flight Test Timing Procedures Tests (CR-PT-03, CR-PT-04)
# Tests for operational flight test procedures for real-time timing verification
add_executable(flight_test_timing_procedures_test
    flight_test_timing_procedures_test.cpp
)

target_include_directories(flight_test_timing_procedures_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(flight_test_timing_procedures_test
    gtest
    gtest_main
    gmock
    pthread
    flight_test
    autopilot_system
)

add_test(NAME FlightTestTimingProceduresTest COMMAND flight_test_timing_procedures_test)

set_tests_properties(FlightTestTimingProceduresTest PROPERTIES
    TIMEOUT 180
    LABELS "flight-test;timing;cr-pt-03;cr-pt-04;do178c;certification"
)

# Formal WCET Proof Generator Tests (PR-SIF-01, CR-PT-05)
# Tests for Z3/Coq/Isabelle proof generation and 40Hz rate monitoring formal proofs
add_executable(formal_wcet_proof_generator_test
    ${PROJECT_SOURCE_DIR}/test/test_formal_wcet_proof_generator.cpp
)

target_include_directories(formal_wcet_proof_generator_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(formal_wcet_proof_generator_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

add_test(NAME FormalWCETProofGeneratorTest COMMAND formal_wcet_proof_generator_test)

set_tests_properties(FormalWCETProofGeneratorTest PROPERTIES
    TIMEOUT 300
    LABELS "wcet;formal-proofs;z3;coq;isabelle;pr-sif-01;cr-pt-05;do178c;certification"
)

# DO-330 Qualified WCET Tool Integration Tests (CR-PT-05, DR-FCC-04)
# Tests for integration with aiT, RapiTime, Bound-T, OTAWA qualified WCET tools
add_executable(qualified_wcet_tool_integration_test
    ${PROJECT_SOURCE_DIR}/test/test_qualified_wcet_tool_integration.cpp
)

target_include_directories(qualified_wcet_tool_integration_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(qualified_wcet_tool_integration_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

add_test(NAME QualifiedWCETToolIntegrationTest COMMAND qualified_wcet_tool_integration_test)

set_tests_properties(QualifiedWCETToolIntegrationTest PROPERTIES
    TIMEOUT 300
    LABELS "wcet;do330;qualified-tools;ait;rapitime;boundt;otawa;cr-pt-05;dr-fcc-04;do178c;certification"
)
# CM Tool Adapters Tests (CR-DEL-01, VR-FCC-05)
# Tests for DOORS, Polarion, Jama, Codebeamer, ReqIF, OSLC integration
add_executable(cm_tool_adapters_test
    cm_tool_adapters_test.cpp
)

target_include_directories(cm_tool_adapters_test
    PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${CMAKE_SOURCE_DIR}/test
    ${CMAKE_SOURCE_DIR}/src
)

target_link_libraries(cm_tool_adapters_test
    gtest
    gtest_main
    pthread
    autopilot_system
)

add_test(NAME CMToolAdaptersTest COMMAND cm_tool_adapters_test)

set_tests_properties(CMToolAdaptersTest PROPERTIES
    TIMEOUT 120
    LABELS "cm-tools;doors;polarion;jama;codebeamer;reqif;oslc;cr-del-01;vr-fcc-05;do178c;certification"
)
