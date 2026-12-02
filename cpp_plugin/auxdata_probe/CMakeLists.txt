cmake_minimum_required(VERSION 3.20)
project(wsf_m0a_auxdata_probe LANGUAGES CXX)

get_filename_component(DEFAULT_AFSIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../afsim2.9en" ABSOLUTE)
set(AFSIM_ROOT "${DEFAULT_AFSIM_ROOT}" CACHE PATH "AFSIM 2.9 installation with a built SDK")
set(AFSIM_SRC "${AFSIM_ROOT}/swdev/src")
set(AFSIM_BUILD "${AFSIM_SRC}/build" CACHE PATH "Existing AFSIM SDK build directory")

if(NOT EXISTS "${AFSIM_BUILD}/lib/Release/wsf.lib")
    message(FATAL_ERROR "Missing Release SDK import library at ${AFSIM_BUILD}/lib/Release/wsf.lib")
endif()

load_cache("${AFSIM_BUILD}" READ_WITH_PREFIX SDK_ PROMOTE_HARDWARE_EXCEPTIONS)

add_library(wsf_m0a_auxdata_probe SHARED AuxDataProbe.cpp)
target_compile_features(wsf_m0a_auxdata_probe PRIVATE cxx_std_14)
target_compile_definitions(wsf_m0a_auxdata_probe PRIVATE NOMINMAX SWDEV_ALL_USE_DLL)
target_compile_options(wsf_m0a_auxdata_probe PRIVATE /utf-8)
if(SDK_PROMOTE_HARDWARE_EXCEPTIONS)
    string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
    target_compile_options(wsf_m0a_auxdata_probe PRIVATE /EHa)
    target_compile_definitions(wsf_m0a_auxdata_probe PRIVATE PROMOTE_HARDWARE_EXCEPTIONS)
endif()
target_include_directories(wsf_m0a_auxdata_probe PRIVATE
    "${AFSIM_SRC}/core/wsf/source"
    "${AFSIM_SRC}/core/wsf/source/comm"
    "${AFSIM_SRC}/core/wsf/source/event_pipe"
    "${AFSIM_SRC}/core/wsf/source/mover"
    "${AFSIM_SRC}/core/wsf/source/observer"
    "${AFSIM_SRC}/core/wsf/source/processor"
    "${AFSIM_SRC}/core/wsf/source/sensor"
    "${AFSIM_SRC}/core/wsf_util/source"
    "${AFSIM_SRC}/tools/util/source"
    "${AFSIM_SRC}/tools/util_script/source"
    "${AFSIM_SRC}/tools/geodata/source"
    "${AFSIM_SRC}/tools/genio/source"
    "${AFSIM_SRC}/tools/packetio/source"
    "${AFSIM_SRC}/tools/dis/source"
    "${AFSIM_SRC}/tools/tracking_filters/source"
    "${AFSIM_SRC}/tools/profiling/source"
    "${AFSIM_SRC}/tools/profiling/common"
    "${AFSIM_BUILD}/wsf/source"
    "${AFSIM_BUILD}/wsf/source/include"
    "${AFSIM_BUILD}/include"
    "${AFSIM_BUILD}/util/source"
    "${AFSIM_BUILD}/util_script/source"
    "${AFSIM_BUILD}/geodata/source"
    "${AFSIM_BUILD}/genio"
    "${AFSIM_BUILD}/packetio"
    "${AFSIM_BUILD}/dis"
    "${AFSIM_BUILD}/tracking_filters"
    "${AFSIM_BUILD}/profiling/source"
)
target_link_libraries(wsf_m0a_auxdata_probe PRIVATE
    "${AFSIM_BUILD}/lib/Release/wsf.lib"
    "${AFSIM_BUILD}/lib/Release/util.lib"
    "${AFSIM_BUILD}/lib/Release/packetio.lib"
)
