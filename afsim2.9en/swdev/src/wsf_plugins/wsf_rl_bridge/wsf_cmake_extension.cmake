# ****************************************************************************
# AFSIMRL - RL bridge 扩展配置
#
# 声明本目录为 AFSIM 可选扩展（由 core/wsf/optional_projects.cmake 自动发现）。
# WSF_EXT_BUILD TRUE 表示默认参与构建（可在 CMake 里用 -DBUILD_WITH_wsf_rl_bridge=OFF 关闭）。
# ****************************************************************************
set(WSF_EXT_NAME wsf_rl_bridge)
set(WSF_EXT_SOURCE_PATH .)
set(WSF_EXT_BUILD TRUE)
