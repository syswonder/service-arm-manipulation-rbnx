# 人可读配置说明；运行时由本包校验。所有路径属于部署。
config:
  # 提供标准 arm 能力的实例 ID。
  arm_provider_id: arm
  # 提供部署模型与工具几何的实例 ID。
  robot_description_provider_id: robot_description
  # 部署工位 YAML，必须由机器人部署提供；相对部署根目录解析。
  workcell_path: config/manipulation/workcell.yaml
