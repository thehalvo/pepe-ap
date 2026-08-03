# Unit tests for the visualization system
add_executable(visualization_test
    visualization_test.cpp
)

target_link_libraries(visualization_test
    PRIVATE
    visualization
    autopilot_system
    gtest
    gtest_main
)

# Add the test to CTest
add_test(NAME visualization_test COMMAND visualization_test)