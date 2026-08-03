# Add source files to parent library
target_sources(autopilot_flight_director
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/pilot_override.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/pilot_override_manager.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/force_based_override_detector.cpp
)
