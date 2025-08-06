# HAL tests CMakeLists.txt

# Test executable for communication protocols
add_executable(test_communication_protocols
    test_communication_protocols.cpp
)

target_link_libraries(test_communication_protocols
    PRIVATE
    autopilot_system
    hal
    GTest::gtest_main
    GTest::gmock
)

add_test(NAME CommunicationProtocolTests COMMAND test_communication_protocols)

set_tests_properties(
    CommunicationProtocolTests
    PROPERTIES
    TIMEOUT 30
    LABELS "unit;hal"
)