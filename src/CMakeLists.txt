# Find required external libraries before subdirectories that depend on them
find_package(OpenSSL REQUIRED)
find_package(LibXml2 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)

include_directories(${JSONCPP_INCLUDE_DIRS})

# Find Eigen for matrix operations (needed by stubs and other subdirectories)
find_package(Eigen3 REQUIRED NO_MODULE)

add_library(afdm_fcc_command_interface STATIC
    afdm_fcc_command_interface.cpp
)

target_include_directories(afdm_fcc_command_interface PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

set_target_properties(afdm_fcc_command_interface PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# Add subdirectories for each major component
add_subdirectory(configuration)
add_subdirectory(flight_control_computers)
add_subdirectory(autopilot_flight_director_mode_manager)
add_subdirectory(sensor_interfaces_data_fusion)
add_subdirectory(flight_envelope_protection)
target_sources(fcc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/fep_display_status_builder.cpp)
target_include_directories(fcc PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/flight_envelope_protection
)
add_subdirectory(stall_protection)
add_subdirectory(fms)
add_subdirectory(navigation_database)
add_subdirectory(visualization)
add_subdirectory(hal)
add_subdirectory(pilot_interfaces)
add_subdirectory(safety_monitors)
add_subdirectory(simulation)
add_subdirectory(drivers)
add_subdirectory(advanced_fault_handling)
# add_subdirectory(certification)  # Disabled due to API mismatches
add_subdirectory(flight_test)
add_subdirectory(tcas_system)
add_subdirectory(stubs)

# Create the main library
add_library(autopilot_system STATIC
    # Core system files
    application_sensor_registration.cpp
    application_runtime_configuration.cpp
    application_fcc.cpp
    error_management.cpp
    logger.cpp
    performance_metrics.cpp
    warning_system.cpp
    certification.cpp
    # Watchdog monitoring [SR-FCC-08]
    watchdog_monitor.cpp
    system_safety_assessment.cpp
    # System Safety Plan (SSP) per ARP4754A Section 5.2.1
    system_safety_plan.cpp
    # Performance measurement tools
    performance_measurement_tools.cpp
    autopilot_performance_metrics.cpp
    timing_analysis_tools.cpp
    # Performance bounds verification system
    performance_bounds_verification.cpp
    # Timing validation system
    timing_validation.cpp
    timing_validation_system.cpp
    # Real-time fault constraint validation
    real_time_fault_constraint_validation.cpp
    # Certification test framework
    certification_test_framework.cpp
    # HIL test framework
    hil_test_framework.cpp
    hil_test_scenarios.cpp
    hil_sensor_simulation.cpp
    hil_certification_reports.cpp
    hil_hardware_interfaces.cpp
    hil_test_executor.cpp
    hil_test_result_reporting.cpp
    # WCET analysis tools
    wcet_analysis_tools.cpp
    wcet_tool_integration.cpp
    # Formal WCET analysis with ILP and SMT solvers (CR-PT-05, DR-FCC-04)
    formal_wcet_analysis.cpp
    # Formal WCET proof generator with Z3/Coq/Isabelle integration (PR-SIF-01, CR-PT-05)
    formal_wcet_proof_generator.cpp
    # DO-330 Qualified WCET Tool Integration (CR-PT-05, DR-FCC-04)
    # Provides integration with aiT (AbsInt), RapiTime (Rapita), Bound-T, OTAWA
    qualified_wcet_tool_integration.cpp
    # DO-330 Tool Qualification Documentation Framework
    # Provides TQD packages, TOR documents, TQP documents, and qualification test suites
    # for Python certification tools per DO-178C Section 12.2
    do330_tool_qualification.cpp
    # External integration interfaces
    external_warning_interface.cpp
    flight_data_recorder_interface.cpp
    maintenance_computer_interface.cpp
    ground_support_equipment_interface.cpp
    # Cockpit display status interface (IR-FCC-04, IR-FEP-03)
    cockpit_display_status_interface.cpp
    # Windshear escape guidance system
    windshear_escape_guidance.cpp
    windshear_escape_integration.cpp
    # Data recording enhancement
    quick_access_recorder_interface.cpp
    maintenance_data_download_manager.cpp
    wireless_data_offload_manager.cpp
    # Performance and real-time analysis
    network_delay_analysis.cpp
    memory_fragmentation_analysis.cpp
    thermal_timing_analysis.cpp
    cache_wcet_analysis.cpp
    cache_timing_wcet_analyzer.cpp
    # Multi-core timing analysis framework (DR-FCC-04, CR-PT-05)
    multicore_timing_analysis.cpp
    # Issue and anomaly tracking
    issue_anomaly_tracker.cpp
    issue_anomaly_log_generator.cpp
    # Software Configuration Index (CR-DEL-05)
    software_configuration_index_generator.cpp
    # Software Accomplishment Summary (CR-DEL-06)
    software_accomplishment_summary_generator.cpp
    # Object File Package Generator (DO-178C OFP deliverable)
    object_file_package_generator.cpp
    # Source to Object Correspondence Analyzer (DO-178C CR-SW-07)
    source_object_correspondence_analyzer.cpp
    # Deactivated Code Analyzer (DO-178C Section 6.4.4.3)
    deactivated_code_analyzer.cpp
    # Change Impact Analysis Tool (DO-178C CR-PT-05)
    change_impact_analysis_tool.cpp
    # Source File Package Generator (DO-178C SFP deliverable)
    source_file_package_generator.cpp
    certification_integration.cpp
    # Hazard analysis and catastrophic defect tracking
    hazard_analysis_mapper.cpp
    catastrophic_defect_tracker.cpp
    # Actuator interfaces
    actuator_interface.cpp
    stall_protection/stick_shaker_hardware_interface.cpp
    # Complete certification artifacts system
    certification_artifacts_complete.cpp
    # Formal verification evidence generation
    formal_verification_evidence_generator.cpp
    # Autoland and emergency descent systems
    autoland_system.cpp
    emergency_descent_system.cpp
    # RNP/RNAV approach systems
    rnp_rnav_approach_system.cpp
    rnp_rnav_autopilot_integration.cpp
    # VNAV path following system
    vnav_path_following.cpp
    vnav_autopilot_integration.cpp
    # Speed intervention system
    speed_intervention_system.cpp
    speed_intervention_autopilot_integration.cpp
    # Coupled go-around system
    coupled_go_around_system.cpp
    coupled_go_around_autopilot_integration.cpp
    # GPWS System and Autopilot Integration
    gpws_system/gpws_system.cpp
    gpws_system/gpws_modes.cpp
    gpws_system/taws_integration.cpp
    gpws_system/taws_system.cpp
    gpws_system/gpws_autopilot_integration.cpp
    # Enhanced certification automation components
    external_defect_tracking_integration.cpp
    formal_rtm_report_generator.cpp
    unified_certification_automation_pipeline.cpp
    # Requirements traceability matrix (if not already included)
    requirements_traceability_matrix.cpp
    # CM Tool Adapters for DOORS, Polarion, Jama, ReqIF, OSLC (CR-DEL-01)
    cm_tool_adapters.cpp
    # Structural coverage analyzer (if not already included)
    structural_coverage_analyzer.cpp
    # SSA artifact generator complete (if not already included)
    ssa_artifact_generator_complete.cpp
    # SSA documentation generator
    ssa_documentation_generator.cpp
    # Interface Requirement Documentation (ARP4754A Section 5.4)
    interface_requirement_documentation.cpp
    # Interface Requirements Safety Linkage (CR-SYS-02: Interface requirements reflecting safety objectives)
    interface_requirements_safety_linkage.cpp
    # Quantitative probabilistic safety analysis (ARP4761)
    quantitative_safety_analysis.cpp
    # Formal Fault Tree Analysis Generator (CR-SYS-04, CR-SYS-03, CR-DEL-03)
    fault_tree_analysis_generator.cpp
    # Formal FMEA/FMECA Analysis Generator (CR-SYS-03, CR-SYS-04, CR-DEL-03)
    fmea_analysis_generator.cpp
    # Certification package generator
    certification_package_generator.cpp
    # Certification dashboard
    certification_dashboard.cpp
    # Real-time performance monitoring dashboard
    performance_dashboard.cpp
    dashboard_http_server.cpp
    # Timing requirements verification system
    timing_requirements_verification.cpp
    # Timing tolerance specification per PR-FEP-01/PR-FCC-01/PR-FCC-02/SR-FCC-06
    timing_tolerance_specification.cpp
    # DO-254 Hardware Compliance for Sensor Interface Boards (SR-SIF-02/SR-SIF-03)
    sensor_interface_board_do254_compliance.cpp
    dal_a_sensor_correction_validator.cpp
    # Centralized Calibration Module (SR-SIF-02, FR-FEP-01, FR-FEP-05, DR-SIF-01)
    calibration/temperature_compensation.cpp
    calibration/aircraft_temperature_calibration.cpp
    calibration/bias_correction.cpp
    calibration/drift_compensation.cpp
    # DO-254 Hardware Design Artifacts Generation (CR-HW-01/CR-HW-02/CR-HW-03)
    hardware_design_artifacts_generator.cpp
    # DO-254 Hardware Design Review Records Automation (CR-HW-01/CR-HW-02/CR-HW-03)
    hardware_design_review_records_generator.cpp
    # DO-254 Hardware Verification Test Execution and Evidence Aggregation (CR-HW-01/CR-HW-02/CR-HW-03/CR-DEL-01/CR-DEL-04)
    hardware_verification_test_executor.cpp
    hardware_evidence_aggregator.cpp
    # DO-254 Requirements Phase Evidence Collection (CR-HW-02)
    do254_requirements_phase_evidence_collector.cpp
    # DO-254 Detailed Design Phase Evidence Collection (CR-HW-01/CR-HW-03)
    do254_detailed_design_phase_evidence_collector.cpp
    # DO-254 Coverage Analysis Evidence Collection (CR-DEL-02/CR-HW-03)
    do254_coverage_analysis_evidence_collector.cpp
    # RTOS Scheduling Framework (DR-AFDM-03, DR-AFDM-04, DR-FCC-04)
    # autopilot_rtos_scheduler.cpp replaces autopilot_rtos_scheduling.cpp with DR-AFDM-03 compliance
    rtos/autopilot_rtos_scheduler.cpp
    rtos/rate_monotonic_scheduler.cpp
    rtos/rtos_integration_manager.cpp
    rtos/rtos_factory.cpp
    rtos/deadline_monitor.cpp
    rtos/priority_inheritance_protocol.cpp
    rtos/timing_verification_tools.cpp
    # RTOS specific time synchronization (DR-FCC-04, PR-FCC-01, PR-FCC-02, CR-PT-01, CR-PT-05)
    rtos/rtos_time_synchronization.cpp
    rtos/qnx_rtos_time_synchronization.cpp
    rtos/vxworks_rtos_time_synchronization.cpp
    # RTOS kernel bindings for SafeRTOS, VxWorks, QNX Neutrino (DR-FCC-04, DR-FCC-01, SR-FCC-05)
    rtos/safertos_kernel_binding.cpp
    rtos/vxworks_kernel_binding.cpp
    rtos/qnx_kernel_binding.cpp
    # TCAS system components are in separate tcas_interface library (see tcas_system/CMakeLists.txt)
    # Datalink components: CPDLC, ACARS, ADS-B (IR-FCC-01, FR-SIF-08, DR-FCC-01)
    datalink/cpdlc_system.cpp
    datalink/acars_system.cpp
    datalink/adsb_system.cpp
    datalink/datalink_autopilot_integration.cpp
    # ARINC 429/629 bus interfaces and integration (IR-FCC-01, IR-SIF-01, IR-SIF-02, IR-AFDM-04)
    arinc_429_interface.cpp
    arinc_629_interface.cpp
    avionics_bus_integration.cpp
    # ARINC 429 FCC Sensor Input Adapter (IR-FCC-01: ARINC 429 as Primary Sensor Bus at 50 Hz)
    arinc429_sensor_input_adapter.cpp
    # ARINC 429 INS/GPS Label Definitions (IR-SIF-02: INS/GPS via ARINC 429)
    arinc429_ins_gps_labels.cpp
    # ARINC 429 Air Data Label Definitions (IR-SIF-01: Pitot Static via ARINC 429)
    arinc429_air_data_labels.cpp
    # Additional source files for complete build
    afd_sps_coordinator.cpp
    sps_autopilot_interface.cpp
    aircraft_system_integration.cpp
    arp4754a_ssa_integration.cpp
    bit_scheduler.cpp
    certification_evidence_database.cpp
    common_mode_analysis.cpp
    component_operational_hours_tracker.cpp
    comprehensive_fault_injection_framework.cpp
    fault_injection/hardware_fault_injection_test_executor.cpp
    # configuration_management_system.cpp  # Temporarily disabled due to API mismatches
    control_law_wcet_instrumentation.cpp
    coordination_health_monitor.cpp
    cross_system_coordination_framework.cpp
    dal_allocation_documentation.cpp
    # efb_avionics_integration.cpp  # Temporarily disabled due to namespace issues
    # efb_chart_manager.cpp  # Temporarily disabled due to namespace issues
    # efb_data_serialization.cpp  # Temporarily disabled due to namespace issues
    # efb_interface.cpp  # Temporarily disabled due to namespace issues
    # efb_protocol.cpp  # Temporarily disabled due to namespace issues
    # efb_safety_monitor.cpp  # Temporarily disabled due to namespace issues
    fcc_fep_coordinator.cpp
    fha_artifact_generator.cpp
    fleet_reliability_database.cpp
    flight_test_compliance_documentation.cpp
    flight_test_data_correlation.cpp
    flight_test_file_parser.cpp
    flight_test_timing_procedures.cpp
    formal_timing_verification_reporter.cpp
    # formal_verification_integration.cpp  # Temporarily disabled due to scope/access issues
    hardware_compliance_tracker.cpp
    # hil_comprehensive_certification_framework.cpp  # Temporarily disabled due to scope issues
    # hil_test_coverage_reporter.cpp  # Temporarily disabled due to dependencies
    # iron_bird_testing_interface.cpp  # Temporarily disabled due to missing headers
    jitter_analysis.cpp
    kalman_filter_tuning_validator.cpp
    # loadable_software_parts_manager.cpp  # Temporarily disabled due to missing header
    # lsp_certification_artifacts.cpp  # Temporarily disabled due to dependencies
    # lsp_crypto_validator.cpp  # Temporarily disabled due to dependencies
    # lsp_safe_loader.cpp  # Temporarily disabled due to dependencies
    # lsp_status_monitor.cpp  # Temporarily disabled due to dependencies
    # lsp_system_integration.cpp  # Temporarily disabled due to dependencies
    # lsp_version_manager.cpp  # Temporarily disabled due to dependencies
    model_based_development_artifacts.cpp
    monte_carlo_timing_analysis.cpp
    # reliability_compliance_validator.cpp  # Temporarily disabled due to API mismatches
    sensor_data_coordinator.cpp
    system_integration_coordinator.cpp
    # wcet_visualization.cpp  # Temporarily disabled due to coding errors
    # weather_radar_fcc_integration.cpp  # Temporarily disabled due to Logger API mismatches
    # weather_radar_interface.cpp  # Temporarily disabled due to dependencies
)

# Find additional libraries for certification artifacts
# Note: OpenSSL, LibXml2, PkgConfig, and JSONCPP are found at the top of this file

# Find libharu for PDF generation (optional)
if(PkgConfig_FOUND)
    pkg_check_modules(LIBHARU libharu)
    pkg_check_modules(XLSXWRITER xlsxwriter)
endif()

# Find CURL for external defect tracking integration
find_package(CURL REQUIRED)

# Eigen3 is already found at the top of this file for all subdirectories

# Find libzip for package generation
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBZIP REQUIRED libzip)

# WebSocket support for performance dashboard (optional, disabled by default due to Boost.Asio compatibility)
option(ENABLE_WEBSOCKET "Enable WebSocket support for performance dashboard" OFF)

if(ENABLE_WEBSOCKET)
    # Find WebSocketPP for performance dashboard
    add_compile_definitions(
        BOOST_ASIO_NO_DEPRECATED
        _WEBSOCKETPP_CPP11_THREAD_
        _WEBSOCKETPP_CPP11_FUNCTIONAL_
        _WEBSOCKETPP_CPP11_SYSTEM_ERROR_
        _WEBSOCKETPP_CPP11_RANDOM_DEVICE_
        _WEBSOCKETPP_CPP11_MEMORY_
    )
    find_package(websocketpp QUIET)
    if(NOT websocketpp_FOUND)
        include(FetchContent)
        set(CMAKE_POLICY_VERSION_MINIMUM_BACKUP ${CMAKE_POLICY_VERSION_MINIMUM})
        set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "" FORCE)
        FetchContent_Declare(
            websocketpp
            GIT_REPOSITORY https://github.com/zaphoyd/websocketpp.git
            GIT_TAG develop
        )
        FetchContent_MakeAvailable(websocketpp)
        set(CMAKE_POLICY_VERSION_MINIMUM ${CMAKE_POLICY_VERSION_MINIMUM_BACKUP} CACHE STRING "" FORCE)
        set(websocketpp_INCLUDE_DIR ${websocketpp_SOURCE_DIR})
    endif()

    # Find Boost for WebSocketPP
    cmake_policy(SET CMP0167 NEW)
    find_package(Boost REQUIRED COMPONENTS thread)
    add_compile_definitions(WEBSOCKET_ENABLED)
else()
    message(STATUS "WebSocket support disabled (Boost.Asio compatibility issue with Boost 1.70+)")
    add_compile_definitions(WEBSOCKET_DISABLED)
endif()

# Find JsonCpp if not already found
if(NOT JSONCPP_FOUND)
    find_package(jsoncpp REQUIRED)
endif()

# Add library directories for pkg-config discovered libraries
target_link_directories(autopilot_system
    PUBLIC
    ${LIBZIP_LIBRARY_DIRS}
    ${JSONCPP_LIBRARY_DIRS}
)

# Link against all component libraries
target_link_libraries(autopilot_system
    PUBLIC
    aircraft_configuration
    fcc
    afdm
    sensor_fusion
    flight_envelope_protection
    stall_protection
    fms_interface
    navigation_database
    visualization
    hal
    # pilot_interfaces  # Temporarily disabled due to API mismatches
    safety_monitors
    simulation
    autopilot_drivers
    advanced_fault_handling
    # certification  # Temporarily disabled due to API mismatches
    flight_test
    stubs
    # External libraries for certification artifacts
    OpenSSL::SSL
    OpenSSL::Crypto
    ${LIBXML2_LIBRARIES}
    ${JSONCPP_LIBRARIES}
    $<$<BOOL:${LIBHARU_FOUND}>:${LIBHARU_LIBRARIES}>
    $<$<BOOL:${XLSXWRITER_FOUND}>:${XLSXWRITER_LIBRARIES}>
    CURL::libcurl
    ${LIBZIP_LIBRARIES}
    # WebSocket and dashboard dependencies (conditional)
    $<$<BOOL:${ENABLE_WEBSOCKET}>:Boost::thread>
    $<$<BOOL:${ENABLE_WEBSOCKET}>:Boost::headers>
    ${JSONCPP_LIBRARIES}
    # Eigen for quantitative safety analysis matrix operations
    Eigen3::Eigen
)

# Set include directories for users of this library
target_include_directories(autopilot_system
    PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    ${LIBXML2_INCLUDE_DIR}
    ${JSONCPP_INCLUDE_DIRS}
    $<$<BOOL:${LIBHARU_FOUND}>:${LIBHARU_INCLUDE_DIRS}>
    $<$<BOOL:${XLSXWRITER_FOUND}>:${XLSXWRITER_INCLUDE_DIRS}>
    ${CURL_INCLUDE_DIRS}
    ${LIBZIP_INCLUDE_DIRS}
    $<$<BOOL:${ENABLE_WEBSOCKET}>:${Boost_INCLUDE_DIRS}>
    $<$<BOOL:${ENABLE_WEBSOCKET}>:${websocketpp_INCLUDE_DIR}>
)

# Add ALIAS targets for backward compatibility with test files
add_library(warning_system ALIAS autopilot_system)
add_library(certification_test_utilities ALIAS autopilot_system)
add_library(aural_alert_system ALIAS autopilot_system)
add_library(weather_radar_interface ALIAS autopilot_system)
add_library(sps_lib ALIAS autopilot_system)
add_library(autopilot_lib ALIAS autopilot_flight_director)
add_library(autopilot_flight_director_lib ALIAS autopilot_flight_director)
add_library(flight_envelope_protection_lib ALIAS flight_envelope_protection)
add_library(sensor_interface ALIAS autopilot_system)
add_library(data_fusion ALIAS autopilot_system)
add_library(sensor_interfaces_lib ALIAS autopilot_system)
add_library(flight_control_computer_lib ALIAS fcc)
add_library(flight_control_computers_lib ALIAS fcc)
add_library(pilot_interfaces_lib ALIAS autopilot_system)
add_library(test_utilities_lib ALIAS autopilot_system)
add_library(certification_test_lib ALIAS autopilot_system)
add_library(certification_framework_lib ALIAS autopilot_system)
add_library(hil_test_framework_lib ALIAS autopilot_system)
add_library(comprehensive_fault_injection_lib ALIAS autopilot_system)
add_library(warning_system_lib ALIAS autopilot_system)
add_library(mock_hardware_lib ALIAS autopilot_system)

add_library(autopilot_process_roles STATIC
    director_process.cpp
    fcc_command_process.cpp
)
target_include_directories(autopilot_process_roles PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(autopilot_process_roles PUBLIC
    pilot_interfaces
    autopilot_system
)

# Create the main executable
add_executable(autopilot_app
    main.cpp
)

# Link against the autopilot system library
target_link_libraries(autopilot_app
    PRIVATE
    pilot_interfaces
    autopilot_system
    autopilot_process_roles
)
