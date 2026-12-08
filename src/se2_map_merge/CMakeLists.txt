cmake_minimum_required(VERSION 3.16)
project(se2_map_merge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Core pure-C++17 library (zero ROS/OpenCV/Eigen dependencies for maximum portability and speed)
add_library(se2_map_merge_core STATIC
  src/phase_corr.cpp
  src/icp_2d.cpp
  src/cloud_filter.cpp
)
target_include_directories(se2_map_merge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(se2_map_merge_core PRIVATE -O3 -Wall -Wextra -Wpedantic)

# Standalone C++ unit test & speed benchmark binary (builds both with and without ROS)
include(CTest)
if(BUILD_TESTING)
  add_executable(test_se2_map_merge test/test_se2_map_merge.cpp)
  target_link_libraries(test_se2_map_merge PRIVATE se2_map_merge_core)
  target_compile_options(test_se2_map_merge PRIVATE -O3 -Wall -Wextra)
  add_test(NAME test_se2_map_merge COMMAND test_se2_map_merge)
endif()

find_package(catkin QUIET COMPONENTS roscpp nav_msgs sensor_msgs geometry_msgs std_msgs tf2 tf2_ros tf2_msgs)
if(catkin_FOUND)
  catkin_package(INCLUDE_DIRS include LIBRARIES se2_map_merge_core)
  foreach(node se2_map_merge_node cloud_merger_node)
    add_executable(${node} src/${node}.cpp)
    target_include_directories(${node} PRIVATE ${catkin_INCLUDE_DIRS})
    target_link_libraries(${node} PRIVATE se2_map_merge_core ${catkin_LIBRARIES})
    add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
  endforeach()
  install(TARGETS se2_map_merge_core se2_map_merge_node cloud_merger_node
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
endif()
