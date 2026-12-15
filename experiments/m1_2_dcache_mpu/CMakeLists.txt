# M1.2 独立对照实验工程（完全隔离于 firmware-zephyr/ 主固件）
cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(omni_m1_2_dcache_mpu)

target_sources(app PRIVATE src/exp_dcache_dma_main.c)
