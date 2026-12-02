# robonix.service.arm_manipulation

通用机械臂运动服务，版本 0.2.0。通过配置绑定的标准 arm 和 robot_description 原语规划及执行运动，核对实测到位和停止结果。

## 独立发布与构建

**本目录就是完整包根目录，可以单独复制到新仓库提交。** 无父目录 lib、公共脚本、源码软链接或其他三个包的 Python 导入依赖。调用其他服务/原语只走 Atlas 契约。

```bash
cd <本包目录>
rbnx validate .
rbnx build -p .
```

需要 Robonix CLI/系统组件、`rbnx path robonix-api` 可用、uv 和 Python 3.11。依赖只装入本包 `rbnx-build/venv`；入口和构建脚本都在本包。独立构建不需要连接机器人、相机或 VLM。

源码仓库：https://github.com/syswonder/service-arm-manipulation-rbnx 。部署时通过 `url` 与 `branch: v0.2.0` 引用，开发时可改用 `path`；设置组件 config 后再由 `rbnx boot` 管理生命周期。配置示例见 [config.example.yaml](config.example.yaml)，逐字段说明见 [config.spec](config.spec)，调用语义见 [CAPABILITY.md](CAPABILITY.md)。

## 目录

```text
package_manifest.yaml       包元数据、入口、能力与依赖
capabilities/               本包声明的接口及 IDL
rbnx_arm_manipulation/              本包实现及私有工具模块
scripts/build.sh            独立构建
scripts/start.sh            独立入口
requirements.txt            Python 运行/构建依赖
config.spec                 配置字段说明
config.example.yaml         不含设备私有数据的示例
LICENSE                     MIT
```

## 运行边界

native_pose 依赖控制器原生 IK/运动能力，检查等级仅为 endpoint_only。model_trajectory 依赖完整工具/工位碰撞模型及 execute_trajectory，提供 sampled_collision。MuJoCo 在此只作为通用 FK/IK/碰撞计算库，是运行依赖；本包不包含仿真场景、模拟设备或测试视频。采样碰撞检查不是连续碰撞证明。

工位配置需要提供 frame_id、标定文件、示教准备位、命名地点、工作区、速度上限及到位容差。标定、URDF、TCP、准备位、手型和实际设备参数由机器人部署仓库保存。本包不包含实机 SDK、私有标定、模型权重、凭据或运行记录。距离为米、机械臂关节为弧度、灵巧手按标准 hand 契约使用归一化值 [0,1]、四元数为 xyzw；旧平面标定文件中的 mm 字段在读取时转换。

## 接口

- `robonix/service/arm_manipulation/inspect`（MCP）
- `robonix/service/arm_manipulation/plan_motion`（MCP）
- `robonix/service/arm_manipulation/move_to_pose`（MCP）
- `robonix/service/arm_manipulation/move_to_joints`（MCP）
- `robonix/service/arm_manipulation/move_to_named`（MCP）
- `robonix/service/arm_manipulation/status`（MCP）
- `robonix/service/arm_manipulation/stop`（MCP）
- `robonix/service/arm_manipulation/cancel`（MCP）

新增复合 JSON 契约仍是本地草案；登记社区前应与核心统一接口版本。相同 pick 命名空间的不同实现不应在同一部署中混用。

可选 `ensure_ready` 用于部署明确允许的按需使能：已使能就绪直接返回，未使能时才通过可选 arm/ensure_enabled 原语使能一次。无需接入任何厂商 SDK。详见 CAPABILITY.md；未实现此扩展的原语仍可在已经就绪时完成普通运动。
