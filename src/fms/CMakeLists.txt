# FMS Interface CMakeLists.txt

add_library(fms_interface
    fms_interface.cpp
    fms_interface_operations.cpp
)

target_include_directories(fms_interface PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../../include
)

target_link_libraries(fms_interface
    PUBLIC
        aircraft_configuration
        ${CMAKE_THREAD_LIBS_INIT}
)

# Install headers
install(FILES
    ../../include/fms_interface.h
    DESTINATION include
)
