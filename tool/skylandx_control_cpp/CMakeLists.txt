cmake_minimum_required(VERSION 3.10)
project(skylandx_control_cpp LANGUAGES CXX)

# 独立 C++17 工具，仅链接 YAML 解析库，不要求 ROS 构建环境。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(yaml-cpp REQUIRED)

add_executable(skylandx_control_cpp main.cpp protocol.cpp parameters.cpp light_channels.cpp)
target_link_libraries(skylandx_control_cpp PRIVATE yaml-cpp)
target_compile_options(skylandx_control_cpp PRIVATE -Wall -Wextra -Wpedantic)
# 将默认配置定位到工具源码目录，直接从其他工作目录启动二进制时也能找到 YAML。
target_compile_definitions(skylandx_control_cpp PRIVATE
    SKYLANDX_DEFAULT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config.yaml")

include(CTest)
if(BUILD_TESTING)
    # 测试只使用 Python 标准库和主机回环 UDP，脚本参数为构建生成的可执行文件。
    find_package(Python3 COMPONENTS Interpreter REQUIRED)
    add_test(NAME control_protocol_and_udp
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_control.py
                $<TARGET_FILE:skylandx_control_cpp>)
    add_test(NAME light_channel_workflow
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tests/test_light_channels.py
                $<TARGET_FILE:skylandx_control_cpp>)
endif()
