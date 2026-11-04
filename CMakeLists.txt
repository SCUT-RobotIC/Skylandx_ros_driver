cmake_minimum_required(VERSION 3.10)
project(skylandx_ros_driver)

## C++17: ROS 2 Foxy (Ubuntu 20.04, GCC 9) 与 ROS 1 Noetic 均可编译
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# enable color output
set(CMAKE_COLOR_DIAGNOSTICS ON)

## export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# set build type
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# enable compile warning
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -Wno-unused-parameter")
elseif(MSVC)
    add_compile_options("/W4")
    add_compile_options("/wd4100")
endif()

# fix issues in MSVC
if(MSVC)
    add_compile_options("/utf-8")
endif()

# optimize performance
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    add_compile_options("-march=native")
    add_compile_options("-ffast-math")
    add_compile_options("-fno-math-errno")
endif()

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

file(GLOB_RECURSE SOURCE src/*.cpp)
list(REMOVE_ITEM SOURCE ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp)
ament_auto_add_library(${PROJECT_NAME} SHARED ${SOURCE})

# 注册为组件(可被 component_container 加载)
rclcpp_components_register_nodes(${PROJECT_NAME} "skylandx_ros_driver::skylandx_driver_node")

# 独立可执行文件:自定义 main 以便捕获启动异常并返回非零退出码
add_executable(skylandx_ros_driver_node src/main.cpp)
target_link_libraries(skylandx_ros_driver_node ${PROJECT_NAME})
target_include_directories(skylandx_ros_driver_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
install(TARGETS skylandx_ros_driver_node
    DESTINATION lib/${PROJECT_NAME}
)

#############
## Testing ##
#############

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    list(APPEND AMENT_LINT_AUTO_EXCLUDE
        ament_cmake_copyright
        ament_cmake_uncrustify
    )
    ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
    USE_SCOPED_HEADER_INSTALL_DIR
    INSTALL_TO_SHARE
    config
    launch
)
