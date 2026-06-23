# Certification subsystem sources
set(CERTIFICATION_SOURCES
    automated_certification_report_builder.cpp
    automated_coverage_report_generator.cpp
    automated_requirements_coverage_reporter.cpp
    automated_test_case_generator.cpp
    certification_authority_liaison.cpp
    coverage_rtm_integration.cpp
    do178c_decision_coverage_tool.cpp
    environmental_qualification_testing.cpp
    graph_traceability_database.cpp
    ivv_tracking_system.cpp
    mcdc_coverage_tool_adapter.cpp
    release_readiness_validator.cpp
    fcc_flight_test_certification.cpp
)

# Create certification library
add_library(certification STATIC ${CERTIFICATION_SOURCES})

# Set include directories
target_include_directories(certification
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Link dependencies
target_link_libraries(certification
    PUBLIC
    ${JSONCPP_LIBRARIES}
    ${LIBXML2_LIBRARIES}
    flight_test
    PRIVATE
    OpenSSL::SSL
    OpenSSL::Crypto
)