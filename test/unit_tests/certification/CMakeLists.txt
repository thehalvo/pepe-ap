# Add certification unit tests

# Create the certification unit test executable
add_executable(certification_framework_test
    certification_framework_test.cpp
)

# Link against the autopilot system library and GTest
target_link_libraries(certification_framework_test
    PRIVATE
    autopilot_system
    gtest
    pthread
)

# Add the test to CTest
add_test(NAME CertificationFrameworkTest COMMAND certification_framework_test)

# Set test properties
set_tests_properties(CertificationFrameworkTest PROPERTIES
    LABELS "certification;unit"
)

# Add custom target for certification tests
add_custom_target(certification_tests
    DEPENDS certification_framework_test
    COMMAND certification_framework_test
    COMMENT "Running certification framework tests"
    VERBATIM
)

# Add certification test dependency to the certification package
add_dependencies(certification_package certification_tests)