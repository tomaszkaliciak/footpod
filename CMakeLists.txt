cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(footpod)

target_include_directories(app PRIVATE lib/Fusion)

target_sources(app PRIVATE
    src/main.c
    src/ble.c
    src/footpod_algo.c
    lib/Fusion/Fusion/FusionAhrs.c
    lib/Fusion/Fusion/FusionBias.c
    lib/Fusion/Fusion/FusionCompass.c
    lib/Fusion/Fusion/FusionConvention.c
    lib/Fusion/Fusion/FusionRemap.c
)

zephyr_include_directories(
    src
)
