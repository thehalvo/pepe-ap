# Add certification tools

# Add the ARP4754A compliance report generator executable
add_executable(generate_arp4754a_compliance_report
    generate_arp4754a_compliance_report.cpp
)

# Link against the autopilot system library
target_link_libraries(generate_arp4754a_compliance_report
    PRIVATE
    autopilot_system
)

# Ensure C++17 for filesystem support
target_compile_features(generate_arp4754a_compliance_report PRIVATE cxx_std_17)

# Add the certification report generator executable
add_executable(generate_certification_report
    generate_certification_report.cpp
)

# Link against the autopilot system library
target_link_libraries(generate_certification_report
    PRIVATE
    autopilot_system
)

# Ensure C++17 for filesystem support
target_compile_features(generate_certification_report PRIVATE cxx_std_17)

# Add the performance report generator executable
add_executable(generate_performance_report
    generate_performance_report.cpp
)

# Link against the autopilot system library
target_link_libraries(generate_performance_report
    PRIVATE
    autopilot_system
)

# Ensure C++17 for filesystem support
target_compile_features(generate_performance_report PRIVATE cxx_std_17)

# Add the performance bounds report generator executable
add_executable(generate_performance_bounds_report
    generate_performance_bounds_report.cpp
)

# Link against the autopilot system library
target_link_libraries(generate_performance_bounds_report
    PRIVATE
    autopilot_system
)

# Ensure C++17 for filesystem support
target_compile_features(generate_performance_bounds_report PRIVATE cxx_std_17)

# Add a custom target for generating ARP4754A compliance package
add_custom_target(arp4754a_compliance_package
    COMMAND ${CMAKE_COMMAND} -E echo "Generating ARP4754A compliance package..."
    COMMAND ${CMAKE_BINARY_DIR}/bin/generate_arp4754a_compliance_report
        --output-dir ${CMAKE_BINARY_DIR}/arp4754a_compliance
        --system-name "Autopilot System"
        --generate-all
        --dal-level A
    DEPENDS generate_arp4754a_compliance_report
    COMMENT "Building ARP4754A system compliance package"
    VERBATIM
)

# Add a custom target for generating certification documentation
add_custom_target(certification_package
    COMMAND ${CMAKE_COMMAND} -E echo "Generating certification package..."
    COMMAND ${CMAKE_BINARY_DIR}/bin/generate_certification_report
        --output-dir ${CMAKE_BINARY_DIR}/certification
        --test-results-dir ${CMAKE_BINARY_DIR}/test/results
        --coverage-dir ${COVERAGE_OUTPUT_DIR}
        --structural-report ${COVERAGE_OUTPUT_DIR}/structural_coverage_report.json
    DEPENDS generate_certification_report
    COMMENT "Building DO-178C certification package"
    VERBATIM
)

# Add dependencies to ensure tests and coverage data are generated
add_dependencies(certification_package autopilot_app)

# Add a custom target for generating performance bounds reports
add_custom_target(performance_bounds_reports
    COMMAND ${CMAKE_COMMAND} -E echo "Generating performance bounds compliance reports..."
    COMMAND ${CMAKE_BINARY_DIR}/bin/generate_performance_bounds_report
        --output-dir ${CMAKE_BINARY_DIR}/performance_bounds
        --project-name "Autopilot System Performance Bounds"
        --version "1.0.0"
    DEPENDS generate_performance_bounds_report
    COMMENT "Building performance bounds verification reports"
    VERBATIM
)

# Add a certification verification target
add_custom_target(verify_certification
    COMMAND ${CMAKE_COMMAND} -E echo "Verifying certification requirements..."
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/verify_timing_requirements.py
        --input-dir ${CMAKE_BINARY_DIR}/test/results
        --output-file ${CMAKE_BINARY_DIR}/certification/timing_verification.html
    DEPENDS certification_package
    COMMENT "Verifying DO-178C certification requirements"
    VERBATIM
)
