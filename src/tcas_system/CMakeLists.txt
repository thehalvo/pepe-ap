# TCAS System Library
# Provides Traffic Collision Avoidance System interface components

find_package(Eigen3 REQUIRED NO_MODULE)

add_library(tcas_interface STATIC
    tcas_interface.cpp
    tcas_transponder_sensor.cpp
    tcas_threat_assessment.cpp
    tcas_display_interface.cpp
    tcas_performance_monitor.cpp
)

target_include_directories(tcas_interface
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(tcas_interface
    PUBLIC
    Eigen3::Eigen
)

set_target_properties(tcas_interface
    PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)
