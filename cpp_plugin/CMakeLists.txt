# ****************************************************************************
# AFSIMRL M0 探针插件：wsf_rl_bridge
#
# 方案 B：与"自建 v142 运行时"完全配套
#   宿主 exe : <AFSIM>/swdev/src/build/Release/mission.exe
#   导入库   : <AFSIM>/swdev/src/build/lib/Release/*.lib
#   工具集   : Visual Studio 2019 (v142)
#
# 该工程用于独立快速编译/ABI 检查；M1.1 运行使用源码树内集成插件，
# 以便 mission 同时加载默认官方插件和观察者基础设施。
# ****************************************************************************
cmake_minimum_required(VERSION 3.20)
project(wsf_rl_bridge CXX)

set(AFSIM_ROOT "D:/AiProjs/TwoProjs/CustomProjs/AFSIMRL/afsim2.9en" CACHE PATH "AFSIM 2.9 根目录")
set(AFSIM_SRC "${AFSIM_ROOT}/swdev/src")
set(AFSIM_BUILD "${AFSIM_SRC}/build")

if(NOT EXISTS "${AFSIM_BUILD}/lib/Release/wsf.lib")
  message(FATAL_ERROR "未找到 ${AFSIM_BUILD}/lib/Release/wsf.lib，请先完成 AFSIM 源码 Release x64 构建")
endif()

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 插件源码直接保留在 AFSIM 可选扩展目录；.gitignore 只对该自研目录开例外。
set(RL_BRIDGE_SRC_DIR "${AFSIM_SRC}/wsf_plugins/wsf_rl_bridge/source"
    CACHE PATH "wsf_rl_bridge 源码目录（默认指向 AFSIM 源码树内）")

if(NOT EXISTS "${RL_BRIDGE_SRC_DIR}/RlBridgePlugin.cpp")
  message(FATAL_ERROR "找不到 ${RL_BRIDGE_SRC_DIR}/RlBridgePlugin.cpp")
endif()

add_library(wsf_rl_bridge SHARED
  "${RL_BRIDGE_SRC_DIR}/RlBridgePlugin.cpp"
  "${RL_BRIDGE_SRC_DIR}/RlTransport.cpp"
)

# 头文件搜索路径：与 AFSIM 官方插件工程 (build/build_wsf_alternate_locations) 保持一致
target_include_directories(wsf_rl_bridge PRIVATE
  "${AFSIM_BUILD}/wsf/source/include"
  "${AFSIM_SRC}/core/wsf/source"
  "${AFSIM_SRC}/core/wsf/source/comm"
  "${AFSIM_SRC}/core/wsf/source/event_pipe"
  "${AFSIM_SRC}/core/wsf/source/mover"
  "${AFSIM_SRC}/core/wsf/source/observer"
  "${AFSIM_SRC}/core/wsf/source/processor"
  "${AFSIM_SRC}/core/wsf/source/sensor"
  "${AFSIM_BUILD}/wsf/source"
  "${AFSIM_BUILD}"
  "${AFSIM_BUILD}/include"
  "${AFSIM_SRC}/tools/util/source"
  "${AFSIM_BUILD}/util/source"
  "${AFSIM_SRC}/tools/util_script/source"
  "${AFSIM_BUILD}/util_script"
  "${AFSIM_BUILD}/util_script/source"
  "${AFSIM_SRC}/tools/geodata/source"
  "${AFSIM_BUILD}/geodata/source"
  "${AFSIM_SRC}/tools/genio/source"
  "${AFSIM_BUILD}/genio"
  "${AFSIM_SRC}/tools/packetio/source"
  "${AFSIM_BUILD}/packetio"
  "${AFSIM_SRC}/tools/dis/source"
  "${AFSIM_BUILD}/dis"
  "${AFSIM_SRC}/tools/tracking_filters/source"
  "${AFSIM_BUILD}/tracking_filters"
  "${AFSIM_SRC}/tools/profiling/source"
  "${AFSIM_BUILD}/profiling/source"
  "${AFSIM_SRC}/tools/profiling/source/../common"
  "${AFSIM_SRC}/core/wsf_util/source"
  # M0.5：传感器 / 航迹 / 武器（wsf_mil）
  "${AFSIM_SRC}/core/wsf_mil/source"
  "${AFSIM_SRC}/core/wsf_mil/source/observer"
  "${AFSIM_SRC}/core/wsf_mil/source/weapon"
  "${AFSIM_SRC}/core/wsf_mil/source/sensor"
  "${AFSIM_BUILD}/build_wsf_mil/source"
)

target_compile_definitions(wsf_rl_bridge PRIVATE
  WIN32
  _WINDOWS
  NOMINMAX
  _CRT_SECURE_NO_WARNINGS
  _SCL_SECURE_NO_WARNINGS
  _CRT_NONSTDC_NO_WARNINGS
  _SILENCE_TR1_NAMESPACE_DEPRECATION_WARNING
  PROMOTE_HARDWARE_EXCEPTIONS
  SWDEV_ALL_USE_DLL
)

if(MSVC)
  # /utf-8：源码与 AFSIM 头文件均为 UTF-8，避免 C4819 代码页告警
  target_compile_options(wsf_rl_bridge PRIVATE /MP /utf-8 /Zc:referenceBinding /wd4251 /wd4286 /wd4275)
endif()

target_link_directories(wsf_rl_bridge PRIVATE "${AFSIM_BUILD}/lib/Release")
target_link_libraries(wsf_rl_bridge PRIVATE
  wsf
  wsf_mil
  wsf_util
  util
  util_script
  geodata
  genio
  packetio
  dis
  tracking_filters
  profiling
  ws2_32
)

set_target_properties(wsf_rl_bridge PROPERTIES
  PREFIX ""
  OUTPUT_NAME "wsf_rl_bridge"
  FOLDER "cpp_plugin"
)

# 把独立构建产物复制到 staging，供二进制检查和归档。
# 不要把 WSF_PLUGIN_PATH 仅指向该目录运行 M1.1；那会屏蔽默认官方插件路径。
add_custom_command(TARGET wsf_rl_bridge POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:wsf_rl_bridge>/plugin_stage"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:wsf_rl_bridge>"
          "$<TARGET_FILE_DIR:wsf_rl_bridge>/plugin_stage/wsf_rl_bridge.dll"
)
