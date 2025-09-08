# DO-178C MC/DC Coverage Configuration
# Integrates coverage tools for certification compliance

# Coverage tool selection
set(DO178C_COVERAGE_TOOL "GCOV" CACHE STRING "Coverage tool for DO-178C (GCOV, LLVM_COV, VECTORCAST, LDRA, CANTATA)")
set_property(CACHE DO178C_COVERAGE_TOOL PROPERTY STRINGS GCOV LLVM_COV VECTORCAST LDRA CANTATA)

# Coverage build type
option(DO178C_COVERAGE_ENABLED "Enable MC/DC coverage instrumentation" OFF)
option(DO178C_REALTIME_COVERAGE "Enable real-time coverage collection" OFF)

if(DO178C_COVERAGE_ENABLED)
    message(STATUS "DO-178C Coverage: Enabled with ${DO178C_COVERAGE_TOOL}")
    
    # Add coverage definitions
    add_definitions(-DDO178C_COVERAGE_ENABLED)
    
    if(DO178C_REALTIME_COVERAGE)
        add_definitions(-DDO178C_REALTIME_COVERAGE)
    endif()
    
    # Tool-specific configurations
    if(DO178C_COVERAGE_TOOL STREQUAL "GCOV")
        # GNU gcov configuration
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
            set(CMAKE_CXX_FLAGS_COVERAGE 
                "-fprofile-arcs -ftest-coverage -fno-inline -fno-inline-small-functions -fno-default-inline"
                CACHE STRING "Flags used by the C++ compiler during coverage builds."
                FORCE)
            set(CMAKE_C_FLAGS_COVERAGE 
                "-fprofile-arcs -ftest-coverage -fno-inline"
                CACHE STRING "Flags used by the C compiler during coverage builds."
                FORCE)
            set(CMAKE_EXE_LINKER_FLAGS_COVERAGE
                "-fprofile-arcs -ftest-coverage"
                CACHE STRING "Flags used for linking binaries during coverage builds."
                FORCE)
            
            # Add gcov-specific targets
            add_custom_target(coverage-reset
                COMMAND find ${CMAKE_BINARY_DIR} -name '*.gcda' -delete
                COMMENT "Resetting coverage data"
            )
            
            add_custom_target(coverage-report
                COMMAND gcov -b -c *.gcno
                COMMAND lcov --capture --directory . --output-file coverage.info
                COMMAND lcov --remove coverage.info '/usr/*' --output-file coverage.info
                COMMAND genhtml coverage.info --output-directory coverage_html
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating coverage report"
            )
        endif()
        
    elseif(DO178C_COVERAGE_TOOL STREQUAL "LLVM_COV")
        # LLVM coverage configuration
        if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            set(CMAKE_CXX_FLAGS_COVERAGE 
                "-fprofile-instr-generate -fcoverage-mapping -fno-inline"
                CACHE STRING "Flags used by the C++ compiler during coverage builds."
                FORCE)
            set(CMAKE_C_FLAGS_COVERAGE 
                "-fprofile-instr-generate -fcoverage-mapping -fno-inline"
                CACHE STRING "Flags used by the C compiler during coverage builds."
                FORCE)
            
            # Add LLVM-specific targets
            add_custom_target(coverage-report
                COMMAND llvm-profdata merge -sparse default.profraw -o default.profdata
                COMMAND llvm-cov show $<TARGET_FILE:autopilot> -instr-profile=default.profdata > coverage.txt
                COMMAND llvm-cov report $<TARGET_FILE:autopilot> -instr-profile=default.profdata
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating LLVM coverage report"
            )
        endif()
        
    elseif(DO178C_COVERAGE_TOOL STREQUAL "VECTORCAST")
        # VectorCAST configuration
        find_program(VECTORCAST_DIR vectorcast)
        if(VECTORCAST_DIR)
            message(STATUS "Found VectorCAST: ${VECTORCAST_DIR}")
            
            # VectorCAST environment setup
            set(VECTOR_LICENSE_FILE $ENV{VECTOR_LICENSE_FILE})
            set(VECTORCAST_DIR $ENV{VECTORCAST_DIR})
            
            # Add VectorCAST targets
            add_custom_target(vcast-environment
                COMMAND ${VECTORCAST_DIR}/manage create_environment autopilot_env
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Creating VectorCAST environment"
            )
            
            add_custom_target(vcast-coverage
                COMMAND ${VECTORCAST_DIR}/manage execute_coverage autopilot_env
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Executing VectorCAST coverage analysis"
            )
        else()
            message(WARNING "VectorCAST not found - coverage disabled")
        endif()
        
    elseif(DO178C_COVERAGE_TOOL STREQUAL "LDRA")
        # LDRA Testbed configuration
        find_program(LDRA_TESTBED ldra)
        if(LDRA_TESTBED)
            message(STATUS "Found LDRA Testbed: ${LDRA_TESTBED}")
            
            # LDRA specific flags
            set(CMAKE_CXX_FLAGS_COVERAGE 
                "-DLDRA_INSTRUMENTATION_ON"
                CACHE STRING "Flags for LDRA instrumentation"
                FORCE)
                
            # Add LDRA targets
            add_custom_target(ldra-analysis
                COMMAND ${LDRA_TESTBED}/testbed -instrum_mcdc ${CMAKE_SOURCE_DIR}/src
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Running LDRA MC/DC analysis"
            )
        else()
            message(WARNING "LDRA Testbed not found - coverage disabled")
        endif()
        
    elseif(DO178C_COVERAGE_TOOL STREQUAL "CANTATA")
        # Cantata++ configuration
        find_program(CANTATA_DIR cantpp)
        if(CANTATA_DIR)
            message(STATUS "Found Cantata++: ${CANTATA_DIR}")
            
            # Cantata specific setup
            set(IPL_CANTPP_INSTALL_DIR $ENV{IPL_CANTPP_INSTALL_DIR})
            
            # Add Cantata targets
            add_custom_target(cantata-tests
                COMMAND ${CANTATA_DIR}/cantpp -application autopilot -generate_tests
                WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
                COMMENT "Generating Cantata++ tests"
            )
        else()
            message(WARNING "Cantata++ not found - coverage disabled")
        endif()
    endif()
    
    # Common coverage targets
    add_custom_target(mcdc-report
        COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_mcdc_report.sh ${DO178C_COVERAGE_TOOL}
        WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
        COMMENT "Generating DO-178C MC/DC coverage report"
    )
    
    # Coverage build configuration
    set(CMAKE_BUILD_TYPE Coverage)
    
endif()

# Function to add MC/DC instrumentation to a target
function(add_mcdc_instrumentation TARGET)
    if(DO178C_COVERAGE_ENABLED)
        if(DO178C_COVERAGE_TOOL STREQUAL "GCOV")
            target_compile_options(${TARGET} PRIVATE --coverage)
            target_link_libraries(${TARGET} PRIVATE gcov)
        elseif(DO178C_COVERAGE_TOOL STREQUAL "LLVM_COV")
            target_compile_options(${TARGET} PRIVATE -fprofile-instr-generate -fcoverage-mapping)
            target_link_libraries(${TARGET} PRIVATE -fprofile-instr-generate)
        endif()
        
        # Add instrumentation header
        target_include_directories(${TARGET} PRIVATE ${CMAKE_BINARY_DIR}/include)
    endif()
endfunction()

# Function to generate instrumentation macros
function(generate_instrumentation_macros)
    if(DO178C_COVERAGE_ENABLED)
        add_custom_command(
            OUTPUT ${CMAKE_BINARY_DIR}/include/mcdc_instrumentation.h
            COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_BINARY_DIR}/include
            COMMAND autopilot_tools --generate-mcdc-macros ${CMAKE_BINARY_DIR}/include/mcdc_instrumentation.h
            COMMENT "Generating MC/DC instrumentation macros"
        )
        
        add_custom_target(mcdc_macros ALL
            DEPENDS ${CMAKE_BINARY_DIR}/include/mcdc_instrumentation.h
        )
    endif()
endfunction()

# DO-178C compliance check
function(check_do178c_compliance)
    if(DO178C_COVERAGE_ENABLED)
        add_test(NAME DO178C_Compliance_Check
            COMMAND ${CMAKE_COMMAND} 
                -DCOVERAGE_TOOL=${DO178C_COVERAGE_TOOL}
                -DMIN_COVERAGE=100
                -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckCompliance.cmake
        )
        
        set_tests_properties(DO178C_Compliance_Check PROPERTIES
            LABELS "DO-178C;Certification"
            FAIL_REGULAR_EXPRESSION "COVERAGE BELOW THRESHOLD"
        )
    endif()
endfunction()

# Export coverage settings
set(DO178C_COVERAGE_FLAGS ${CMAKE_CXX_FLAGS_COVERAGE})
set(DO178C_COVERAGE_TOOL ${DO178C_COVERAGE_TOOL} PARENT_SCOPE)