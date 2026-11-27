<div align="center">

# U-Arm × Franka FR3

**七轴相对关节遥操作 · ROS 2 Humble · 双 RealSense 数据采集**

[![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![Robot](https://img.shields.io/badge/Robot-Franka_FR3-00A6A0)](https://franka.de/)
[![License](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

用低成本 U-Arm 主臂控制 FR3，并将双视角视频、关节状态与目标组织为面向 GR00T 的数据集。

[系统概览](#-系统概览) · [快速开始](#-快速开始假硬件) · [真机流程](#-真机流程实验功能) · [数据采集](#-双相机数据采集) · [已知限制](#-已知限制) · [English](#english)

</div>

![System architecture](docs/architecture.svg)

> **项目状态：研究原型。** 已在指定设备上进行过遥操作和一次数据采集，也通过了下述离线与假硬件检查；这些结果不等于机器人功能安全认证，也不保证其他设备的参数、通讯与校准适用。实际部署由现场操作人员检查机器人、工作空间、碰撞阈值和停止设备，并逐轴验证。

## ✨ 能做什么

- **相对姿态跟随**：建立参考后，将主臂位移映射为 FR3 当前关节角上的增量，无需两者起始姿态一致。
- **七轴与选择性放行**：按 `--active-joints` 选择输出关节；方向、舵机 ID 和比例从配置读取。
- **ROS 2 控制器**：启动时锁存当前实测姿态；具有超时、显式停止、输入时间戳检查、Ruckig 轨迹生成与力矩命令限幅。
- **仿真预览**：MuJoCo FR3 + Franka Hand 模型支持 U-Arm 串口或无硬件演示。
- **双相机采集**：D405 腕部 / 全局画面、关节状态和目标汇入 20 Hz 采样；保存为 H.264 视频、Parquet 和 GR00T 所用的 LeRobot v2 风格元数据。

## 🧭 系统概览

```mermaid
flowchart LR
    A[U-Arm 7-axis + gripper] -->|USB serial / PRAD| B[Relative joint bridge]
    B -->|JointState target| C[ROS 2 follower controller]
    C -->|effort command / FCI| D[Franka FR3]
    D -->|joint states| C
    D -->|joint + gripper states| R[Episode recorder]
    B -->|target| R
    W[D405 wrist] --> R
    E[D405 exterior] --> R
    R --> F[Parquet + 2 MP4 + metadata]
```

桥接器使用 `q_target = q_robot_ref + sign × scale × (raw − raw_ref)`，并应用连续死区和相对偏移限制。`raw_ref`、`q_robot_ref` 在启动 / 激活阶段重新建立；启动并不自动回 Home。两台不同 U-Arm 的方向和比例必须分别检查。

### 目录

```text
.
├── uarm_fr3_bridge.py                 # 串口读取、相对目标、可选夹爪桥接
├── uarm_diagnose.py                   # 舵机只读诊断与标定辅助
├── uarm_config.example.yaml           # 舵机 ID / 方向 / 比例示例
├── fr3_uarm_sim.py                    # MuJoCo FR3 + Hand 运动学预览
├── fr3_hand_mujoco.urdf, meshes/      # 本地可加载的 FR3 模型
├── record_fr3_d405.py                 # 双 D405 + ROS 录制器
├── camera_config.example.yaml         # 相机序列号配置模板
├── src/uarm_fr3_follow_controller/   # 独立 ROS 2 控制器包
├── patches/franka_gripper_fake.patch # 可选的原工作区假夹爪改动
├── test_*.py                          # 单元、录制和隔离环境检查
├── docs/architecture.svg
├── LICENSE
└── NOTICE
```

## 🔧 硬件与环境

| 组件 | 参考配置 / 说明 |
| --- | --- |
| 主臂 | U-Arm，串口舵机 ID 0–6 为七轴，ID 7 可作为夹爪输入；实际编号须确认 |
| 机械臂 | FR3、Franka Hand；实验机器 System Image 5.7.2，已启用 FCI |
| 系统 | Ubuntu 22.04、ROS 2 Humble，建议配置满足 FCI 要求的实时环境 |
| 驱动 | 测试环境 `libfranka 0.15.0`、`franka_hardware 2.0.2`；不要盲目升级 |
| 相机 | 两台 D405，640×480、30 fps BGR8；录制输出默认 20 fps |
| 其他 | `franka_description`、`franka_ros2`、`ros2_control`、Ruckig、FFmpeg/libx264 |

本项目使用的 `franka_ros2` 工作区基于 `dffd70ef838656b5ded3b8e460cc58d699d929f8`，`franka_description` 基于 `566ba44abc48be2fca16050c406562e22f85793b`。它们及 `libfranka` 不随本仓库安装。FR3 版本组合请以 [Franka 官方兼容矩阵](https://franka.de/fr3-compatibility-matrix)和设备实际许可为准。

Python 环境需要 `pyserial`、`PyYAML`、`numpy`；仿真另需 `mujoco`，采集另需 `pyrealsense2`、`opencv-python`、`pandas`、`pyarrow`。`rclpy` 和 ROS 消息类型应来自与 Humble 匹配的 Python 环境。可参考 [requirements.txt](requirements.txt)，实际安装版本需与本机 Python 和 ROS 匹配；系统 `ffmpeg` 还需带 `libx264`。

## 🚀 快速开始：假硬件

### 1. 克隆与准备配置

```bash
git clone https://github.com/QianLi-1118/uarm-fr3-teleoperation.git
cd uarm-fr3-teleoperation
cp uarm_config.example.yaml uarm_config.yaml
cp camera_config.example.yaml camera_config.yaml
```

按设备实际修改 `uarm_config.yaml` 中的串口、舵机 ID、方向和比例。模板中的 `0.135°/raw` 只是上游示例值，不是对所有关节的实测标定；**不要把模板当作真机标定结果**。相机序列号需分别填写到 `camera_config.yaml`。

```bash
ls -l /dev/serial/by-id/
/usr/bin/python3 uarm_diagnose.py --help
```

如果 CH340 被 BRLTTY 占用，先确认不依赖该辅助服务，再检查 `dmesg` 和 `/sys/bus/usb/devices/` 中的当前接口；接口编号会变化，勿直接照搬其他电脑的绑定命令。

### 2. 独立构建控制器

先准备一个**已经可用**且版本兼容的 Franka ROS 2 工作区。下面将该工作区的安装位置记为 `FRANKA_WS`；构建输出保存在本仓库 `.build/`，不覆盖现有工作区：

```bash
export FRANKA_WS="$HOME/franka_ros2_ws"   # 按实际路径修改
source /opt/ros/humble/setup.bash
source "$FRANKA_WS/install/setup.bash"
colcon --log-base .build/log build \
  --base-paths src --packages-select uarm_fr3_follow_controller \
  --build-base .build/build --install-base .build/install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

`ruckig`、Franka 相关包必须已经能被 CMake / ROS 查找到。如果 Conda 被自动激活，先退出 Conda，避免 ROS 构建选错 Python。

### 3. 启动只允许假硬件的控制器

在**终端 A**：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/franka_ros2_ws/install/setup.bash"  # 改为你的 FRANKA_WS
source .build/install/setup.bash
export ROS_DOMAIN_ID=174 ROS_LOCALHOST_ONLY=1
ros2 launch uarm_fr3_follow_controller fake_test.launch.py
```

在**终端 B**，进入仓库并使用相同环境：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/franka_ros2_ws/install/setup.bash"
source .build/install/setup.bash
export ROS_DOMAIN_ID=174 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 src/uarm_fr3_follow_controller/test/fake_effort_smoke.py
```

测试覆盖初始锁存、轨迹生成、停发超时及重复启停。`GenericSystem` 不模拟力矩驱动的机械臂动力学，假关节位置不会因力矩命令而跟随；因此该测试**不证明真机物理跟随或安全停车**。旧的 `fault_injection.py` 依赖假位置会随力矩变化，在当前假硬件上预期失败，保留作历史测试参考。

MuJoCo 图形预览（不连接真机）：

```bash
python3 fr3_uarm_sim.py --demo
# 接入 U-Arm 时：python3 fr3_uarm_sim.py --port /dev/ttyUSB0
```

## 🤖 真机流程（实验功能）

> **下面的桥接命令会激活控制器，随后移动 U-Arm 可能驱动真机。** 先完成设备许可、现场安全与工具负载检查，确认主臂和 FR3 稳定、工作区域清空、停止装置可及；先做单轴小范围试验。保持其他运动程序关闭，夹爪先单独验证。

1. 连接 FR3 网络并在设备界面完成 FCI 准备；连接并固定 U-Arm，确认串口和已标定的配置。
2. **终端 1**：启动真机控制器。默认仅放行第 1 轴，控制器以 inactive 状态加载。

   ```bash
   source /opt/ros/humble/setup.bash
   source "$HOME/franka_ros2_ws/install/setup.bash"
   source .build/install/setup.bash
   export ROS_DOMAIN_ID=175 ROS_LOCALHOST_ONLY=1
   ros2 launch uarm_fr3_follow_controller real_fr3_follow.launch.py \
     robot_ip:=192.168.3.1 arm_id:=fr3 allowed_joints:=1 max_relative_rad:=0.35
   ```

3. **终端 2**：确认主臂静止后启动桥接。桥接器会检查硬件类型、接口、控制器状态，并建立参考。下面命令具有真机运动能力：

   ```bash
   source /opt/ros/humble/setup.bash
   source "$HOME/franka_ros2_ws/install/setup.bash"
   source .build/install/setup.bash
   export ROS_DOMAIN_ID=175 ROS_LOCALHOST_ONLY=1
   /usr/bin/python3 uarm_fr3_bridge.py --mode real \
     --robot-ip 192.168.3.1 --active-joints 1 --max-relative 0.35
   ```

4. 核对启动日志中的零误差和激活状态，缓慢、小幅度移动允许的关节；停止时在桥接终端按 `q` 或 `Ctrl+C`，等待控制器停止确认。按现场流程停用控制器、退出 FCI。异常时使用现场已验证的停止方式。

**当前源码参数必须看清楚：** 控制器使用 effort 接口，Ruckig 设置为 **0.8 rad/s、2.5 rad/s²、15 rad/s³**，并非 0.15/0.3/1.0 的低速配置。`max_relative_rad=0.35` 的实现为制动预留 0.20 rad，目标增量被限制在约 ±0.15 rad 内；它不等价于速度限制或安全认证。控制参数、限位、主从比例、停止行为及实机测试应由设备负责人重新评估。

### 可选 Franka Hand

夹爪节点独立启动；不要假设其存在或已标定：

```bash
export ROS_DOMAIN_ID=175 ROS_LOCALHOST_ONLY=1
ros2 launch franka_gripper gripper.launch.py \
  robot_ip:=192.168.3.1 arm_id:=fr3 namespace:=/uarm_follow_real
```

桥接器的 `--enable-gripper` 还要求通过 `--gripper-open-raw` 和 `--gripper-close-raw` 提供经实测的舵机值，并发送离散抓取 / 张开 action；机械夹爪的速度、力和范围需要单独核验。默认不启用。

`patches/franka_gripper_fake.patch` 保存了原 `franka_ros2` 工作区内针对**假夹爪**的本地改动，以便研究和复现；它基于上文列出的 revision，不会自动应用。应用前应在独立工作区检查补丁与原有本地修改，真实夹爪不依赖此补丁。

## 🎥 双相机数据采集

配置 `camera_config.yaml` 中 `global.serial` 与 `wrist.serial`。先启动对应的 FR3 关节状态、桥接目标和 Franka Hand 状态话题；录制器只订阅，不读取 U-Arm 串口或直接控制机械臂。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=175 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 record_fr3_d405.py --task "Pick up the object" --fps 20
```

| 按键 | 行为 |
| --- | --- |
| `Space` | 开始 / 停止录制 |
| `s` | 停录后编码并保存有效片段 |
| `d` | 丢弃未保存片段 |
| `q` | 退出；有未保存内容时需要再次确认 |

录制时原始帧保存在内存，停录后才用 `ffmpeg` 编码；默认内存上限 2048 MiB，双路 20 Hz 理论上大约 58 秒会到达上限，实际更短，长片段需要评估可用内存与系统负载。录制期间仍有相机、ROS 和预览 CPU 开销。

```text
fr3_gr00t_lerobot_v2/
├── data/chunk-000/episode_000000.parquet
├── videos/chunk-000/
│   ├── observation.images.wrist_view/episode_000000.mp4
│   └── observation.images.exterior_view/episode_000000.mp4
└── meta/{info.json,modality.json,episodes.jsonl,tasks.jsonl}
```

`observation.state` = 7 轴实测角 + 实测夹爪宽度；`action` = 7 轴目标角 + **下一帧实测夹爪宽度的代理值**，不是夹爪命令。最后一个采样只为计算下一帧夹爪值，不写成训练行。时间戳为 `frame_index / fps`；源数据新鲜度和最大跨模态差使用本机 monotonic 到达时间。当前阈值为相机 100 ms、关节 / 目标 50 ms、夹爪 **150 ms**；异常片段拒绝保存。逐帧到达时间和帧龄未写入数据集，`max_skew_ms` 可在 `episodes.jsonl` 查看。

这符合本项目采用的 GR00T LeRobot v2 目录和字段约定，但尚未在完整 GR00T N1.7 训练加载流程中验收。训练前请参照 [NVIDIA 数据准备指南](https://github.com/NVIDIA/Isaac-GR00T/blob/main/getting_started/data_preparation.md)检查统计信息、embodiment 配置、数据质量和实际加载结果。

## 🧪 验证与故障排查

在正确安装 ROS 及 Python 依赖、已复制示例配置后：

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m unittest -v \
  test_uarm_diagnose test_uarm_fr3_bridge \
  test_uarm_fr3_offline_bridge test_record_fr3_d405
```

录制器测试会在临时目录生成合成视频，使用 `ffprobe` / pandas 核对视频帧数、Parquet、续采索引和异常拒绝；不会使用机器人。相机实机预览可运行：

```bash
export ROS_DOMAIN_ID=175 ROS_LOCALHOST_ONLY=1
/usr/bin/python3 record_fr3_d405.py --task "preview" --self-test --self-test-seconds 10
```

| 问题 | 检查方向 |
| --- | --- |
| 找不到 U-Arm 串口 | 检查 USB 连接、`/dev/serial/by-id`、用户 `dialout` 组及 BRLTTY 占用 |
| 控制器无法加载 | 检查 ROS 版本、Ruckig、已 source 的工作区及 CMake Python |
| 桥接器拒绝启动 | 检查插件类型、控制器 inactive、effort 接口、主臂静止和参考姿态 |
| 夹爪数据超时 | 测量 `/uarm_follow_real/franka_gripper/joint_states` 的实际频率和延迟，不要盲目放宽阈值 |
| 保存被拒绝 | 查看终端异常提示、所有数据源是否在线及采样是否错过时钟 |
| 相机掉线 | 检查供电、线缆、USB 带宽和两台相机的序列号 |

## 📌 已知限制

- 这是关节相对映射，不是完整的末端位姿映射、碰撞规划或力反馈系统。
- 舵机标度 / 方向示例不构成对另一台设备的标定。仿真、假硬件测试及首条采集数据均不能替代现场验证。
- 录制器保存时间戳为均匀时间轴，并非每帧真实采样时刻；逐帧跨模态同步误差无法在事后重建。
- 相机使用同一主机到达时间，不保证硬件同步；夹爪代理动作不等价于命令信号。
- 原有 Franka 工作区、设备配置、采集视频和模型权重不在仓库中。

## 🙏 致谢与许可

本项目参考 [MINT-SJTU LeRobot Anything U-Arm](https://github.com/MINT-SJTU/LeRobot-Anything-U-arm)、[franka_ros2](https://github.com/frankarobotics/franka_ros2) 和 [franka_description](https://github.com/frankarobotics/franka_description)。FR3 模型几何来源与版权见 [NOTICE](NOTICE)。本仓库按 [Apache License 2.0](LICENSE) 发布。

## English

An experimental ROS 2 Humble U-Arm → Franka FR3 relative joint teleoperation and dual-D405 recording project. It includes a serial bridge, an effort-based follower controller, a MuJoCo kinematic preview, and a GR00T-oriented LeRobot v2 recorder. Hardware-specific configuration, calibration, robot safety validation, and the full GR00T training loader remain the operator's responsibility. See the sections above for setup and limitations.
