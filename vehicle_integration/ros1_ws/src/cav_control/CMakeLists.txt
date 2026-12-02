
cmake_minimum_required(VERSION 3.1)
project(cav_control)

# Default to C++17; override with -DCMAKE_CXX_STANDARD=11 when dependencies support it.
if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package( catkin REQUIRED COMPONENTS 
	cav_msgs
	roscpp 
	rospy 
	std_msgs)

catkin_package(CATKIN_DEPENDS  cav_msgs)


## Build
include_directories(include ${catkin_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_BINARY_DIR} )

include_directories(
	${PROJECT_SOURCE_DIR}/include
	src/rosNode
	src/path_track
	src/speed_track
    )


## src
file(GLOB SRC "src/*.cpp")
file(GLOB sub_SRC "src/*/*.cpp")

add_executable(${PROJECT_NAME} ${SRC} ${sub_SRC} ${MOCSrcs} ${UISrcs})
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})


## Install 
install(TARGETS ${PROJECT_NAME}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY launch
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

catkin_install_python(PROGRAMS scripts/ros1_vehicle.py scripts/drive_gate.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/motion.py scripts/link.py scripts/team_interlock.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/chassis_loopback.test DEPENDENCIES ${PROJECT_NAME})
endif()
