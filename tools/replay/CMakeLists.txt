cmake_minimum_required(VERSION 3.16)
project(footpod_replay C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

add_executable(replay_footpod
    replay_main.c
    "${REPO_ROOT}/src/footpod_algo.c"
    "${REPO_ROOT}/lib/Fusion/Fusion/FusionAhrs.c"
    "${REPO_ROOT}/lib/Fusion/Fusion/FusionBias.c"
    "${REPO_ROOT}/lib/Fusion/Fusion/FusionCompass.c"
    "${REPO_ROOT}/lib/Fusion/Fusion/FusionConvention.c"
    "${REPO_ROOT}/lib/Fusion/Fusion/FusionRemap.c"
)

target_include_directories(replay_footpod PRIVATE
    "${REPO_ROOT}/src"
    "${REPO_ROOT}/lib/Fusion"
)

if(UNIX AND NOT APPLE)
    target_link_libraries(replay_footpod PRIVATE m)
endif()

if(MSVC)
    target_compile_options(replay_footpod PRIVATE /W3)
else()
    target_compile_options(replay_footpod PRIVATE -Wall -Wextra -O2)
endif()