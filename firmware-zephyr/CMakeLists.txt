# Zephyr 固件构建脚本（相当于传统单片机工程的 Makefile）
cmake_minimum_required(VERSION 3.20.0)

# 从环境变量 ZEPHYR_BASE 查找并引入 Zephyr RTOS 构建系统（类似引入车企 MCAL/BSW 框架）
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(omni_mcore_fw)

# 添加自动生成的协议头文件目录 include/（含 omni_proto.h）
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
# 指定要编译的固件 C 源码
target_sources(app PRIVATE src/main.c)
