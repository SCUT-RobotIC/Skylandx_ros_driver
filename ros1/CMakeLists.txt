cmake_minimum_required(VERSION 3.10)
project(skylandx_ros_driver)

## C++17: 与 ROS 2 版本共用同一份 UDP 核心实现(不使用协程)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wno-unused-parameter")
    add_compile_options("-ffast-math")
    add_compile_options("-fno-math-errno")
endif()

find_package(catkin REQUIRED COMPONENTS
    roscpp
    sensor_msgs
)
find_package(Threads REQUIRED)

catkin_package()

include_directories(
    ${catkin_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

add_executable(skylandx_ros_driver_node
    src/skylandx_ros_driver_node.cpp
    src/skylandx_ros_driver.cpp
)
target_link_libraries(skylandx_ros_driver_node
    ${catkin_LIBRARIES}
    Threads::Threads
)
add_dependencies(skylandx_ros_driver_node ${catkin_EXPORTED_TARGETS})

install(TARGETS skylandx_ros_driver_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
