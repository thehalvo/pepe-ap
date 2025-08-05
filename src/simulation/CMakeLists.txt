# Simulation implementations for system integration interfaces
add_library(simulation STATIC
    fadec_simulation.cpp
    hydraulic_simulation.cpp
    electrical_simulation.cpp
    cabin_pressure_simulation.cpp
)

# Include directories
target_include_directories(simulation
    PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

# Set C++ standard
target_compile_features(simulation PRIVATE cxx_std_17)