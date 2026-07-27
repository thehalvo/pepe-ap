# Add certification unit tests

# Create the certification unit test executable
add_executable(certification_framework_test
    certification_framework_test.cpp
)

# Create the comprehensive certification test executable
add_executable(comprehensive_certification_test
    comprehensive_certification_test.cpp
)

# Create the complete certification artifacts test executable
add_executable(certification_artifacts_complete_test
    certification_artifacts_complete_test.cpp
)

# Create the formal verification evidence generator test executable
add_executable(formal_verification_evidence_generator_test
    formal_verification_evidence_generator_test.cpp
)

# Create the formal verification integration test executable
add_executable(formal_verification_integration_test
    formal_verification_integration_test.cpp
)

# Create the issue anomaly log generator test executable (CR-DEL-04)
add_executable(issue_anomaly_log_generator_test
    issue_anomaly_log_generator_test.cpp
)

# Create the software configuration index generator test executable (CR-DEL-05)
add_executable(software_configuration_index_generator_test
    software_configuration_index_generator_test.cpp
)

# Create the object file package generator test executable (DO-178C OFP)
add_executable(object_file_package_generator_test
    object_file_package_generator_test.cpp
)

# Create the source object correspondence analyzer test executable (DO-178C CR-SW-07)
add_executable(source_object_correspondence_analyzer_test
    source_object_correspondence_analyzer_test.cpp
)

# Create the deactivated code analyzer test executable (DO-178C Section 6.4.4.3)
add_executable(deactivated_code_analyzer_test
    deactivated_code_analyzer_test.cpp
)

# Create the change impact analysis tool test executable (DO-178C CR-PT-05)
add_executable(change_impact_analysis_tool_test
    change_impact_analysis_tool_test.cpp
)

# Create the source file package generator test executable (DO-178C SFP)
add_executable(source_file_package_generator_test
    source_file_package_generator_test.cpp
)

# Create the interface requirements safety linkage test executable (CR-SYS-02)
add_executable(interface_requirements_safety_linkage_test
    ${PROJECT_SOURCE_DIR}/test/test_interface_requirements_safety_linkage.cpp
)

# Create the DO-330 tool qualification test executable (DO-178C Section 12.2)
add_executable(do330_tool_qualification_test
    ${PROJECT_SOURCE_DIR}/test/test_do330_tool_qualification.cpp
)

# Link against the autopilot system library and GTest
target_link_libraries(certification_framework_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link comprehensive certification test
target_link_libraries(comprehensive_certification_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link complete certification artifacts test
target_link_libraries(certification_artifacts_complete_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link formal verification evidence generator test
target_link_libraries(formal_verification_evidence_generator_test
    PRIVATE
    autopilot_system
    gtest
    gmock
    pthread
)

# Link formal verification integration test
target_link_libraries(formal_verification_integration_test
    PRIVATE
    autopilot_system
    gtest
    gmock
    pthread
)

# Link issue anomaly log generator test (CR-DEL-04)
target_link_libraries(issue_anomaly_log_generator_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link software configuration index generator test (CR-DEL-05)
target_link_libraries(software_configuration_index_generator_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link object file package generator test (DO-178C OFP)
target_link_libraries(object_file_package_generator_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link source object correspondence analyzer test (DO-178C CR-SW-07)
target_link_libraries(source_object_correspondence_analyzer_test
    PRIVATE
    autopilot_system
    gtest
    gmock
    pthread
)

# Link deactivated code analyzer test (DO-178C Section 6.4.4.3)
target_link_libraries(deactivated_code_analyzer_test
    PRIVATE
    autopilot_system
    gtest
    gmock
    pthread
)

# Link change impact analysis tool test (DO-178C CR-PT-05)
target_link_libraries(change_impact_analysis_tool_test
    PRIVATE
    autopilot_system
    gtest
    gtest_main
    pthread
)

# Link source file package generator test (DO-178C SFP)
target_link_libraries(source_file_package_generator_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Link interface requirements safety linkage test (CR-SYS-02)
target_link_libraries(interface_requirements_safety_linkage_test
    PRIVATE
    autopilot_system
    gtest
    gtest_main
    pthread
)

# Link DO-330 tool qualification test (DO-178C Section 12.2)
target_link_libraries(do330_tool_qualification_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Add the tests to CTest
add_test(NAME CertificationFrameworkTest COMMAND certification_framework_test)
add_test(NAME ComprehensiveCertificationTest COMMAND comprehensive_certification_test)
add_test(NAME CertificationArtifactsCompleteTest COMMAND certification_artifacts_complete_test)
add_test(NAME FormalVerificationEvidenceGeneratorTest COMMAND formal_verification_evidence_generator_test)
add_test(NAME FormalVerificationIntegrationTest COMMAND formal_verification_integration_test)
add_test(NAME IssueAnomalyLogGeneratorTest COMMAND issue_anomaly_log_generator_test)
add_test(NAME SoftwareConfigurationIndexGeneratorTest COMMAND software_configuration_index_generator_test)
add_test(NAME ObjectFilePackageGeneratorTest COMMAND object_file_package_generator_test)
add_test(NAME SourceObjectCorrespondenceAnalyzerTest COMMAND source_object_correspondence_analyzer_test)
add_test(NAME DeactivatedCodeAnalyzerTest COMMAND deactivated_code_analyzer_test)
add_test(NAME ChangeImpactAnalysisToolTest COMMAND change_impact_analysis_tool_test)
add_test(NAME SourceFilePackageGeneratorTest COMMAND source_file_package_generator_test)
add_test(NAME InterfaceRequirementsSafetyLinkageTest COMMAND interface_requirements_safety_linkage_test)
add_test(NAME DO330ToolQualificationTest COMMAND do330_tool_qualification_test)

# Set test properties
set_tests_properties(CertificationFrameworkTest PROPERTIES
    LABELS "certification;unit"
)

set_tests_properties(ComprehensiveCertificationTest PROPERTIES
    LABELS "certification;comprehensive"
)

set_tests_properties(CertificationArtifactsCompleteTest PROPERTIES
    LABELS "certification;artifacts"
)

set_tests_properties(FormalVerificationEvidenceGeneratorTest PROPERTIES
    LABELS "certification;formal;evidence"
)

set_tests_properties(FormalVerificationIntegrationTest PROPERTIES
    LABELS "certification;formal;verification-tools"
)

set_tests_properties(IssueAnomalyLogGeneratorTest PROPERTIES
    LABELS "certification;issue-anomaly-log;CR-DEL-04"
)

set_tests_properties(SoftwareConfigurationIndexGeneratorTest PROPERTIES
    LABELS "certification;software-configuration-index;CR-DEL-05"
)

set_tests_properties(ObjectFilePackageGeneratorTest PROPERTIES
    LABELS "certification;object-file-package;OFP;DO-178C"
)

set_tests_properties(SourceFilePackageGeneratorTest PROPERTIES
    LABELS "certification;source-file-package;SFP;DO-178C"
)

set_tests_properties(DeactivatedCodeAnalyzerTest PROPERTIES
    LABELS "certification;deactivated-code;DO-178C-6.4.4.3"
)

set_tests_properties(ChangeImpactAnalysisToolTest PROPERTIES
    LABELS "certification;change-impact-analysis;CR-PT-05;DO-178C"
)

set_tests_properties(InterfaceRequirementsSafetyLinkageTest PROPERTIES
    LABELS "certification;interface-safety-linkage;CR-SYS-02;ARP4754A"
)

set_tests_properties(DO330ToolQualificationTest PROPERTIES
    LABELS "certification;tool-qualification;DO-330;TQD;TOR;TQL"
)

# Add custom target for certification tests
add_custom_target(certification_tests
    DEPENDS certification_framework_test comprehensive_certification_test certification_artifacts_complete_test formal_verification_evidence_generator_test formal_verification_integration_test issue_anomaly_log_generator_test software_configuration_index_generator_test object_file_package_generator_test source_file_package_generator_test deactivated_code_analyzer_test change_impact_analysis_tool_test interface_requirements_safety_linkage_test do330_tool_qualification_test
    COMMAND certification_framework_test
    COMMAND comprehensive_certification_test
    COMMAND certification_artifacts_complete_test
    COMMAND formal_verification_evidence_generator_test
    COMMAND formal_verification_integration_test
    COMMAND issue_anomaly_log_generator_test
    COMMAND software_configuration_index_generator_test
    COMMAND object_file_package_generator_test
    COMMAND source_file_package_generator_test
    COMMAND deactivated_code_analyzer_test
    COMMAND change_impact_analysis_tool_test
    COMMAND interface_requirements_safety_linkage_test
    COMMAND do330_tool_qualification_test
    COMMENT "Running all certification framework tests"
    VERBATIM
)

# Add certification test dependency to the certification package
add_dependencies(certification_package certification_tests)

# Create the FCC flight test certification test executable (VR-FCC-01 through VR-FCC-05)
add_executable(fcc_flight_test_certification_test
    fcc_flight_test_certification_test.cpp
)

# Link FCC flight test certification test
target_link_libraries(fcc_flight_test_certification_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Add FCC flight test certification test to CTest
add_test(NAME FCCFlightTestCertificationTest COMMAND fcc_flight_test_certification_test)

# Set test properties for FCC flight test certification
set_tests_properties(FCCFlightTestCertificationTest PROPERTIES
    LABELS "certification;flight-test;VR-FCC"
)

# Add to certification tests target
add_dependencies(certification_tests fcc_flight_test_certification_test)

# Create the IV&V tracking system test executable
add_executable(ivv_tracking_system_test
    ivv_tracking_system_test.cpp
)

# Link IV&V tracking system test
target_link_libraries(ivv_tracking_system_test
    PRIVATE
    autopilot_system
    gtest
    gtest_main
    pthread
)

# Add IV&V tracking system test to CTest
add_test(NAME IVVTrackingSystemTest COMMAND ivv_tracking_system_test)

# Set test properties for IV&V tracking system
set_tests_properties(IVVTrackingSystemTest PROPERTIES
    LABELS "certification;ivv;independence;DO-178C"
)

# Add to certification tests target
add_dependencies(certification_tests ivv_tracking_system_test)

# Create the automated test case generator test executable (VR-FCC-02, CR-SW-01, CR-SW-08)
add_executable(automated_test_case_generator_test
    automated_test_case_generator_test.cpp
)

# Link automated test case generator test
target_link_libraries(automated_test_case_generator_test
    PRIVATE
    autopilot_system
    gtest
    gtest_main
    pthread
)

# Add automated test case generator test to CTest
add_test(NAME AutomatedTestCaseGeneratorTest COMMAND automated_test_case_generator_test)

# Set test properties for automated test case generator
set_tests_properties(AutomatedTestCaseGeneratorTest PROPERTIES
    LABELS "certification;mcdc;test-generation;VR-FCC-02;CR-SW-01;CR-SW-08"
)

# Add to certification tests target
add_dependencies(certification_tests automated_test_case_generator_test)

# Create the graph traceability database test executable (CR-DEL-01, CR-SW-05 through CR-SW-08, VR-FCC-05)
add_executable(graph_traceability_database_test
    test_graph_traceability_database.cpp
)

# Link graph traceability database test
target_link_libraries(graph_traceability_database_test
    PRIVATE
    autopilot_system
    gtest
    gtest_main
    pthread
)

# Add graph traceability database test to CTest
add_test(NAME GraphTraceabilityDatabaseTest COMMAND graph_traceability_database_test)

# Set test properties for graph traceability database
set_tests_properties(GraphTraceabilityDatabaseTest PROPERTIES
    LABELS "certification;traceability;graph;CR-DEL-01;CR-SW-05;CR-SW-06;CR-SW-07;CR-SW-08;VR-FCC-05"
)

# Add to certification tests target
add_dependencies(certification_tests graph_traceability_database_test)