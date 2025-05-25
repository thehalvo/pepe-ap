# Autopilot Flight Director unit tests
add_executable(afd_test afd_test.cpp)
target_link_libraries(afd_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Autopilot Flight Director timing enforcement tests
add_executable(timing_enforcement_test timing_enforcement_test.cpp)
target_link_libraries(timing_enforcement_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Flight Phase State Machine tests
add_executable(flight_phase_state_machine_test flight_phase_state_machine_test.cpp)
target_link_libraries(flight_phase_state_machine_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Advanced Pilot Override tests
add_executable(advanced_pilot_override_test advanced_pilot_override_test.cpp)
target_link_libraries(advanced_pilot_override_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Mode Annunciation Timing tests
add_executable(mode_annunciation_timing_test mode_annunciation_timing_test.cpp)
target_link_libraries(mode_annunciation_timing_test PRIVATE 
    GTest::gtest 
    GTest::gtest_main
    afd_lib
)

# Register the tests
add_test(NAME afd_test COMMAND afd_test)
add_test(NAME timing_enforcement_test COMMAND timing_enforcement_test)
add_test(NAME flight_phase_state_machine_test COMMAND flight_phase_state_machine_test)
add_test(NAME advanced_pilot_override_test COMMAND advanced_pilot_override_test)
add_test(NAME mode_annunciation_timing_test COMMAND mode_annunciation_timing_test)