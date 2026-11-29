# ****************************************************************************
# AFSIMRL - wsf_rl_bridge（强化学习控制通道插件）
#
# 本工程作为 AFSIM 源码树内扩展集成：
#   · 由 core/wsf/optional_projects.cmake 通过 wsf_module + wsf_cmake_extension.cmake 自动发现；
#   · 随 afsim.sln 一起构建，出现在解决方案的 wsf_plugins 文件夹下；
#   · POST_BUILD 自动复制到 <配置目录>/wsf_plugins，mission/warlock/wizard 默认搜索路径即可加载。
#
# 关闭方式：cmake -DBUILD_WITH_wsf_rl_bridge=OFF
# ****************************************************************************
project(wsf_rl_bridge)
include(swdev_project)

file(GLOB SRCS source/*.?pp)

add_library(${PROJECT_NAME} ${SRCS})

# WSF_LIBS = wsf + tools 库集合；本插件额外需要 wsf_mil（WsfWeapon / WsfWeaponTypes）
target_link_libraries(${PROJECT_NAME} ${WSF_LIBS} wsf_mil)

# 解决方案资源管理器中的位置
set_property(TARGET ${PROJECT_NAME} PROPERTY FOLDER "wsf_plugins")

target_include_directories(${PROJECT_NAME} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/source")

# 源码为 UTF-8（含中文注释），显式声明避免 C4819 代码页告警
if(MSVC)
   target_compile_options(${PROJECT_NAME} PRIVATE /utf-8)
endif()

# 安装到 <INSTALL>/wsf_plugins，并在构建后复制到 <TargetDir>/wsf_plugins
swdev_plugin_install(${PROJECT_NAME} wsf_plugins)
swdev_warning_level(${PROJECT_NAME})

install_sources(source wsf_plugins/${PROJECT_NAME})
