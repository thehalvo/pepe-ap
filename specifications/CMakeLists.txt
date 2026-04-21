# CMakeLists.txt for Formal Specification Models
#
# This file provides build system integration for formal verification
# specification files used with the autopilot system.
#
# The specifications support verification of DO-178C requirements using
# multiple formal methods tools.

cmake_minimum_required(VERSION 3.14)

# Define specification file lists for validation and packaging

set(TLA_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/tla/FlightControlComputer.tla
    ${CMAKE_CURRENT_SOURCE_DIR}/tla/AutopilotModeManager.tla
    ${CMAKE_CURRENT_SOURCE_DIR}/tla/StallProtection.tla
)

set(PROMELA_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/promela/sensor_fusion.pml
    ${CMAKE_CURRENT_SOURCE_DIR}/promela/fcc_redundancy.pml
)

set(NUSMV_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/nusmv/flight_envelope_protection.smv
    ${CMAKE_CURRENT_SOURCE_DIR}/nusmv/autopilot_mode_logic.smv
)

set(UPPAAL_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/uppaal/fcc_timing.xml
)

set(CBMC_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/cbmc/fcc_safety_properties.c
)

set(PRISM_SPECIFICATIONS
    ${CMAKE_CURRENT_SOURCE_DIR}/prism/stall_protection_reliability.pm
)

# All specifications for packaging
set(ALL_SPECIFICATIONS
    ${TLA_SPECIFICATIONS}
    ${PROMELA_SPECIFICATIONS}
    ${NUSMV_SPECIFICATIONS}
    ${UPPAAL_SPECIFICATIONS}
    ${CBMC_SPECIFICATIONS}
    ${PRISM_SPECIFICATIONS}
)

# Find verification tools (optional)
find_program(TLC_EXECUTABLE tlc HINTS /usr/local/bin ENV PATH)
find_program(SPIN_EXECUTABLE spin HINTS /usr/local/bin ENV PATH)
find_program(NUSMV_EXECUTABLE NuSMV HINTS /usr/local/bin ENV PATH)
find_program(VERIFYTA_EXECUTABLE verifyta HINTS /usr/local/bin ENV PATH)
find_program(CBMC_EXECUTABLE cbmc HINTS /usr/local/bin ENV PATH)
find_program(PRISM_EXECUTABLE prism HINTS /usr/local/bin ENV PATH)

# Report tool availability
message(STATUS "Formal Verification Tools:")
if(TLC_EXECUTABLE)
    message(STATUS "  TLC (TLA+): ${TLC_EXECUTABLE}")
else()
    message(STATUS "  TLC (TLA+): NOT FOUND")
endif()

if(SPIN_EXECUTABLE)
    message(STATUS "  SPIN: ${SPIN_EXECUTABLE}")
else()
    message(STATUS "  SPIN: NOT FOUND")
endif()

if(NUSMV_EXECUTABLE)
    message(STATUS "  NuSMV: ${NUSMV_EXECUTABLE}")
else()
    message(STATUS "  NuSMV: NOT FOUND")
endif()

if(VERIFYTA_EXECUTABLE)
    message(STATUS "  UPPAAL (verifyta): ${VERIFYTA_EXECUTABLE}")
else()
    message(STATUS "  UPPAAL (verifyta): NOT FOUND")
endif()

if(CBMC_EXECUTABLE)
    message(STATUS "  CBMC: ${CBMC_EXECUTABLE}")
else()
    message(STATUS "  CBMC: NOT FOUND")
endif()

if(PRISM_EXECUTABLE)
    message(STATUS "  PRISM: ${PRISM_EXECUTABLE}")
else()
    message(STATUS "  PRISM: NOT FOUND")
endif()

# Custom target to validate specification syntax
if(TLC_EXECUTABLE)
    add_custom_target(validate_tla_specs
        COMMENT "Validating TLA+ specification syntax"
        COMMAND ${CMAKE_COMMAND} -E echo "Validating TLA+ specifications..."
        DEPENDS ${TLA_SPECIFICATIONS}
    )

    foreach(TLA_SPEC ${TLA_SPECIFICATIONS})
        get_filename_component(SPEC_NAME ${TLA_SPEC} NAME_WE)
        add_custom_command(TARGET validate_tla_specs POST_BUILD
            COMMAND ${TLC_EXECUTABLE} -parse ${TLA_SPEC}
            COMMENT "Parsing ${SPEC_NAME}.tla"
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tla
        )
    endforeach()
endif()

if(SPIN_EXECUTABLE)
    add_custom_target(validate_promela_specs
        COMMENT "Validating Promela specification syntax"
        COMMAND ${CMAKE_COMMAND} -E echo "Validating Promela specifications..."
        DEPENDS ${PROMELA_SPECIFICATIONS}
    )

    foreach(PML_SPEC ${PROMELA_SPECIFICATIONS})
        get_filename_component(SPEC_NAME ${PML_SPEC} NAME_WE)
        add_custom_command(TARGET validate_promela_specs POST_BUILD
            COMMAND ${SPIN_EXECUTABLE} -a ${PML_SPEC}
            COMMENT "Parsing ${SPEC_NAME}.pml"
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/promela
        )
    endforeach()
endif()

if(NUSMV_EXECUTABLE)
    add_custom_target(validate_nusmv_specs
        COMMENT "Validating NuSMV specification syntax"
        COMMAND ${CMAKE_COMMAND} -E echo "Validating NuSMV specifications..."
        DEPENDS ${NUSMV_SPECIFICATIONS}
    )

    foreach(SMV_SPEC ${NUSMV_SPECIFICATIONS})
        get_filename_component(SPEC_NAME ${SMV_SPEC} NAME_WE)
        add_custom_command(TARGET validate_nusmv_specs POST_BUILD
            COMMAND ${NUSMV_EXECUTABLE} -n 0 ${SMV_SPEC}
            COMMENT "Parsing ${SPEC_NAME}.smv"
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/nusmv
        )
    endforeach()
endif()

if(CBMC_EXECUTABLE)
    add_custom_target(validate_cbmc_specs
        COMMENT "Validating CBMC harness compilation"
        COMMAND ${CMAKE_COMMAND} -E echo "Validating CBMC specifications..."
        DEPENDS ${CBMC_SPECIFICATIONS}
    )

    foreach(CBMC_SPEC ${CBMC_SPECIFICATIONS})
        get_filename_component(SPEC_NAME ${CBMC_SPEC} NAME_WE)
        add_custom_command(TARGET validate_cbmc_specs POST_BUILD
            COMMAND ${CBMC_EXECUTABLE} --show-parse-tree ${CBMC_SPEC}
            COMMENT "Parsing ${SPEC_NAME}.c"
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/cbmc
        )
    endforeach()
endif()

# Combined validation target
add_custom_target(validate_all_specs
    COMMENT "Validating all formal specifications"
)

if(TARGET validate_tla_specs)
    add_dependencies(validate_all_specs validate_tla_specs)
endif()
if(TARGET validate_promela_specs)
    add_dependencies(validate_all_specs validate_promela_specs)
endif()
if(TARGET validate_nusmv_specs)
    add_dependencies(validate_all_specs validate_nusmv_specs)
endif()
if(TARGET validate_cbmc_specs)
    add_dependencies(validate_all_specs validate_cbmc_specs)
endif()

# Install specifications for certification packaging
install(FILES ${TLA_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/tla
    COMPONENT certification
)

install(FILES ${PROMELA_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/promela
    COMPONENT certification
)

install(FILES ${NUSMV_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/nusmv
    COMPONENT certification
)

install(FILES ${UPPAAL_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/uppaal
    COMPONENT certification
)

install(FILES ${CBMC_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/cbmc
    COMPONENT certification
)

install(FILES ${PRISM_SPECIFICATIONS}
    DESTINATION share/autopilot/specifications/prism
    COMPONENT certification
)

install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/README.txt
    DESTINATION share/autopilot/specifications
    COMPONENT certification
)

# Export specification paths for use by formal_verification_integration
set(FORMAL_SPEC_TLA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/tla CACHE PATH "TLA+ specifications directory")
set(FORMAL_SPEC_PROMELA_DIR ${CMAKE_CURRENT_SOURCE_DIR}/promela CACHE PATH "Promela specifications directory")
set(FORMAL_SPEC_NUSMV_DIR ${CMAKE_CURRENT_SOURCE_DIR}/nusmv CACHE PATH "NuSMV specifications directory")
set(FORMAL_SPEC_UPPAAL_DIR ${CMAKE_CURRENT_SOURCE_DIR}/uppaal CACHE PATH "UPPAAL specifications directory")
set(FORMAL_SPEC_CBMC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/cbmc CACHE PATH "CBMC specifications directory")
set(FORMAL_SPEC_PRISM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/prism CACHE PATH "PRISM specifications directory")

# Create header with specification paths
configure_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/formal_spec_paths.h.in
    ${CMAKE_BINARY_DIR}/include/formal_spec_paths.h
    @ONLY
)
