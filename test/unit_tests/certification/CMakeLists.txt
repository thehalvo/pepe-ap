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

# Add the tests to CTest
add_test(NAME CertificationFrameworkTest COMMAND certification_framework_test)
add_test(NAME ComprehensiveCertificationTest COMMAND comprehensive_certification_test)
add_test(NAME CertificationArtifactsCompleteTest COMMAND certification_artifacts_complete_test)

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

# Add custom target for certification tests
add_custom_target(certification_tests
    DEPENDS certification_framework_test comprehensive_certification_test certification_artifacts_complete_test
    COMMAND certification_framework_test
    COMMAND comprehensive_certification_test
    COMMAND certification_artifacts_complete_test
    COMMENT "Running all certification framework tests"
    VERBATIM
)

# Add certification test dependency to the certification package
add_dependencies(certification_package certification_tests)