# Zephyr 固件 SOA 模块化构建脚本
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(omni_mcore_fw)

target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# 平台无关核心域：单写者状态机 + 安全铁笼 + STS3215 协议编解码
target_sources(app PRIVATE
    src/main.c
    src/mcore_fsm.c
    src/body_safety_cage.c
    src/sts3215_proto.c
)

# 可插拔本体后端（通过 Kconfig 选择，零侵入核心状态机）
if(CONFIG_OMNI_BODY_TENTACLE_STS3215)
    target_sources(app PRIVATE
        src/adapters/body_adapter_sts3215.c
        src/board/zephyr_sts3215_bus.c
    )
else()
    target_sources(app PRIVATE
        src/adapters/body_adapter_tentacle_sim.c
    )
endif()
