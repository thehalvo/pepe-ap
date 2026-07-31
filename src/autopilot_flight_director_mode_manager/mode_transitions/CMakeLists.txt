# Add source files to parent library
target_sources(autopilot_flight_director
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/mode_transitions.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/mode_transition_handler.cpp
    # ${CMAKE_CURRENT_SOURCE_DIR}/complete_mode_transition_rules.cpp  # Temporarily disabled due to API mismatches
    # ${CMAKE_CURRENT_SOURCE_DIR}/mode_transition_matrix_validator.cpp  # Temporarily disabled due to dependencies
)
