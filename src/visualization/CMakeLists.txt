add_library(visualization
    visualization_manager.cpp
    flight_data_visualization.cpp
    system_state_visualization.cpp
    envelope_limits_visualization.cpp
)

target_include_directories(visualization PUBLIC ${CMAKE_SOURCE_DIR}/include)

# Link with Eigen for math operations and visualization
find_package(Eigen3 REQUIRED)
target_link_libraries(visualization PUBLIC Eigen3::Eigen)

# Add optional matplotlib-cpp if available
find_package(Python3 COMPONENTS Development NumPy)
if(Python3_FOUND AND Python3_NumPy_FOUND)
    message(STATUS "Python3 and NumPy found, enabling matplotlib-cpp visualization support")
    target_compile_definitions(visualization PRIVATE HAVE_MATPLOTLIB=1)
    target_include_directories(visualization PRIVATE ${Python3_INCLUDE_DIRS} ${Python3_NumPy_INCLUDE_DIRS})
    target_link_libraries(visualization PRIVATE ${Python3_LIBRARIES})
else()
    message(STATUS "Python3 or NumPy not found, matplotlib visualization will be disabled")
    target_compile_definitions(visualization PRIVATE HAVE_MATPLOTLIB=0)
endif()