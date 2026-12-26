# Teleoperation-openarm

用 PICO 4 Ultra 的两只手柄遥操作 OpenArm V1.0 双臂。电脑运行 ROS 2 Humble、MoveIt 2 和 RViz，头显浏览器负责采集手柄位姿、按键和扳机输入，并显示机器人模型。真机接口适配本仓库定义的 HM 系列 CAN-FD 电机。

**第一次使用，建议先跑 MoveIt 仿真。** 一台有图形桌面的 Ubuntu 电脑就能验证模型、运动规划和控制器。这个步骤不需要头显、CAN 适配器或机械臂。

| 想完成的任务 | 从哪里开始 | 对硬件的影响 |
| --- | --- | --- |
| 在 RViz 规划并执行一条轨迹 | [安装与首次仿真](#安装与首次仿真) | 使用模拟控制器，不访问 CAN |
| 用 PICO 手柄操控虚拟双臂 | [PICO 配置指南](phase5_pico/README.md) | `simulate` 不访问 CAN |
| 手动转动关节，对照 RViz | [连接真机并核对反馈](#连接真机并核对反馈) | 查询电机状态，不使能 |
| 用 MoveIt 控制真机或拖动示教 | [真机控制模式](#真机控制模式) | 按模式使能 14 个臂关节 |
| 用 PICO 控制真机和夹爪 | [从仿真切换到真机](phase5_pico/README.md#从仿真切换到真机) | 确认后使能并自动屈肘 |
| 单独排查右夹爪 | [右夹爪测试](right_gripper/README.md) | 默认交互，动作只使能右夹爪 |

> [!WARNING]
> 真机模式会输出力矩。运行前应支撑双臂，清空运动范围，准备独立于电脑和 CAN 通信的断电方式。断开跟随时仍可能保持力矩。拔掉通信线或强制结束进程不能保证电机失能。

## 安装与首次仿真

以下命令以 **Ubuntu 22.04 x86_64、ROS 2 Humble、系统 Python 3.10 和 Bash** 为基准。请先按 [ROS 2 Humble 的 Ubuntu 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 配置软件源并安装 Desktop 版。使用新终端，避免同时加载其他 OpenArm 工作空间或 Conda 环境。

### 1. 安装依赖并下载代码

```bash
sudo apt update
sudo apt install -y \
  git build-essential cmake rsync iproute2 can-utils openssl \
  libcli11-dev libfmt-dev librange-v3-dev \
  python3-colcon-common-extensions python3-venv python3-pip \
  python3-numpy python3-scipy python3-yaml python3-pyqt5 \
  ros-humble-moveit ros-humble-moveit-configs-utils \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-xacro ros-humble-pinocchio ros-humble-generate-parameter-library \
  ros-humble-rsl ros-humble-tl-expected ros-humble-tf2-kdl \
  ros-humble-tf2-geometry-msgs ros-humble-joint-state-publisher-gui

git clone https://github.com/SENSIA814/Teleoperation-openarm.git
cd Teleoperation-openarm
```

下文所有以 `./` 开头的命令均从仓库根目录运行。源码、V1.0 的显示和碰撞模型、控制器配置都包含在仓库中。

### 2. 编译公共工作空间

```bash
./phase4_hm/build.sh
```

脚本会加载 ROS 2，编译 6 个包，将结果放到 `phase4_hm/install/`。看到 `6 packages finished` 后再继续。仿真、真机控制和 PICO 共用这份构建结果。修改 C++ 驱动、URDF、控制器配置或 ROS 启动文件后，重新运行编译命令。

### 3. 在 RViz 验证一条轨迹

```bash
./phase3_moveit/start.sh
```

1. 等待 RViz 显示双臂和 **MotionPlanning** 面板。在 **Planning** 选项卡中选择 `left_arm` 或 `right_arm` 规划组。
2. 拖动末端的交互标记，让目标离当前位置几厘米。点击 **Plan**，观察轨迹预览，确认模型没有穿过自身。
3. 点击 **Execute**。如果虚拟机械臂移动到目标位置，说明模型、规划器和模拟控制器已经连通。
4. 回到终端按 `Ctrl+C` 退出。切换到其他模式前，先等当前启动进程退出。

只需要规划仿真时，到这里即可。需要手柄遥操时，继续阅读 [PICO 配置指南](phase5_pico/README.md)，先启动 `simulate`，再连接真机。

## 连接真机并核对反馈

### 核对硬件

每侧有 7 个臂关节和 1 个夹爪电机，左右臂使用两条独立的 SocketCAN 总线。两侧可以重复使用同一组电机 ID。

| 接口 | 机械臂 | 臂关节 ID | 夹爪 ID | 通信格式 |
| --- | --- | --- | --- | --- |
| `can0` | 右臂 | 1–7，依次对应 J1–J7 | 8 | CAN-FD，仲裁 1 Mbit/s，数据 5 Mbit/s |
| `can1` | 左臂 | 1–7，依次对应 J1–J7 | 8 | CAN-FD，仲裁 1 Mbit/s，数据 5 Mbit/s |

在电机失能时，根据接线和适配器通道核对左右臂。接口名可能随 USB 设备枚举顺序变化。项目还会核对电机类型、减速比、反馈量程和回复 ID，具体数值见 [HM 通信配置](phase2_rviz/hm_bus.py)。使用不同电机、固件、减速比、装配方向或其他版本的 OpenArm 时，应先核对协议与模型参数。

### 启动 CAN-FD 接口

先运行 `ip -br link` 检查接口。下列两条 `sudo` 命令用于尚未启动的接口。若接口已经工作，先运行预检，避免在控制程序运行期间更改总线配置。

```bash
sudo ip link set can0 up type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up type can bitrate 1000000 dbitrate 5000000 fd on
/usr/bin/python3 phase4_hm/check_can.py
```

预检只检查 Linux 网络接口。两路都应显示 `UP`、`ERROR-ACTIVE`、`FD` 和 1M/5M 速率。电机是否在线需要通过下一步确认。

### 只读验证

确认两个机械臂有支撑、16 个电机都已失能，总线上没有其他控制程序。运行以下命令。

```bash
./phase2_rviz/start.sh
```

等待 16 个电机返回待机反馈。在允许手动移动的条件下，每次只动一个关节，逐个核对左右臂、关节顺序、方向和零点。发现模型与实物不一致时，先退出并检查接线、编码器零位和模型配置。完成后用 `Ctrl+C` 退出。

## 真机控制模式

每次只选择一行执行。`phase4_hm` 的夹爪均为只读。需要使能的模式会要求键入对应模式名确认。

| 命令 | 用途 | 电机行为 |
| --- | --- | --- |
| `./phase4_hm/start.sh read_only` | 查看当前姿态和规划预览 | 不使能，不执行轨迹 |
| `./phase4_hm/start.sh hold --gravity-scale 0.2` | 在可靠支撑下用低比例检查重力补偿方向 | 使能双臂，保持当前关节位置 |
| `./phase4_hm/start.sh teach` | 手动拖动示教 | 使能双臂，重力补偿逐渐升至 1.0 |
| `./phase4_hm/start.sh execute` | 通过 MoveIt 执行轨迹 | 使能双臂，默认关闭重力补偿 |
| `./phase4_hm/start.sh zero_torque` | 调试零增益、零前馈命令 | 使能双臂，手臂可能自由下落 |

- **保持与拖动**。先在空载、有支撑的条件下检查补偿方向。默认模型按固定底座、空载夹爪计算。更换负载或安装角度后应重新验证。进入 `teach` 后等两侧显示 `READY`，停止拖动时扶稳手臂，看到 `HOLD` 后再逐渐卸力。该模式不自动录制和回放轨迹。
- **执行轨迹**。先在仿真中验证动作，再通过 `read_only` 核对真机起点。确认保持稳定后才使用 `execute`。首次执行宜从单臂小位移开始。MoveIt 只能检查已建模的障碍物，周围人员和临时物体不会自动进入规划场景。
- **零力矩调试**。`./phase2_rviz/start.sh --zero-torque` 会使能全部 16 个电机，包括夹爪。只看反馈请使用不带参数的入口。
- **停机**。先支撑双臂，再按 `Ctrl+C`。对使用 HM 驱动的使能模式，检查终端是否出现 `HM standby confirmed`。若没有确认，保持支撑并按设备规程安全断电。

## PICO 遥操速查

先按 [PICO 配置指南](phase5_pico/README.md) 安装 TeleopXR、准备 HTTPS 证书并验证仿真。第一次控制真实夹爪前需要在失能状态下标定一次。每次运行都会读取各设备自己的标定文件。

| 操作 | 效果 |
| --- | --- |
| 电脑面板点击“开启跟随” | 首次识别双手柄、屈肘完成且控制器就绪后可开启。本次运行中只有点击“断开跟随”才关闭开关 |
| 按住同侧中指握键 | 同侧机械臂跟随手柄的相对位移和旋转，松开保持 |
| 扣动食指扳机 | 同侧夹爪张开，接管后松开目标为 0%。真机右爪的首次接管位置由面板提示 |
| 右手 A 键 | 双臂回到屈肘姿态，夹爪保持，跟随开关不变 |
| 右手 B 键 | 在 0.5 倍与 1 倍之间切换位移和转角倍率 |

面板显示“已开启 · 等待”时，系统暂时停止发送新的跟随目标。定位和控制状态恢复或回位完成后，先松开两侧握键、食指扳机和右手 A 键，再按需接管，无需重新点击开启。断开跟随不会使电机失能。

## 项目结构

| 目录 | 适合从这里了解 |
| --- | --- |
| [phase2_rviz](phase2_rviz/) | HM 通信、关节反馈和 RViz 显示 |
| [phase3_moveit](phase3_moveit/) | MoveIt 仿真入口 |
| [phase4_hm](phase4_hm/) | 统一构建、CAN 预检和真机模式选择 |
| [phase5_pico](phase5_pico/) | 手柄接收、逆运动学、场景检查、面板、夹爪标定和测试 |
| [right_gripper](right_gripper/) | 右夹爪独立调试和离线测试 |
| [ROS 2 源码](Teleop/VR_to_Openarm/ros2_ws/src/) | OpenArm CAN 库、V1.0 模型、ros2_control 插件、MoveIt 配置和 pick_ik |

PICO 模式下，头显通过 HTTPS 和 WebSocket 把输入交给电脑。电脑求解关节目标，经 MoveIt 检查后发布给位置控制器。仿真使用模拟硬件，真机通过 HM 驱动和 CAN-FD 下发命令。重点代码见 [输入接收](phase5_pico/openarm_vr/receiver.py)、[跟随计算](phase5_pico/openarm_vr/follow.py)、[控制与状态检查](phase5_pico/openarm_vr/control.py) 和 [HM 硬件接口](Teleop/VR_to_Openarm/ros2_ws/src/openarm_ros2/openarm_hardware/src/openarm_hm_hardware.cpp)。

## 常见问题

| 现象 | 建议检查 |
| --- | --- |
| 找不到 `/opt/ros/humble/setup.bash` | 确认安装的是 ROS 2 Humble Desktop，并在 Bash 终端运行 |
| 找不到 `CLI11`、`fmt` 或 `pick_ik` | 补齐依赖后重新执行 `./phase4_hm/build.sh`。优先使用 Ubuntu 自带的 CMake |
| RViz 没有模型或控制器 | 检查编译结果，关闭其他 OpenArm 工作空间，在新终端从仓库根目录重新启动 |
| CAN 预检通过却收不到反馈 | 检查电机通信供电、通道、终端电阻、ID、协议和速率，确认没有其他进程占用 |
| 头显连接失败，或“开启跟随”不可用 | 查看 [PICO 排查说明](phase5_pico/README.md#常见问题) 和面板中的具体提示 |

运行日志保存在 `diagnostics/`，按模式分目录。构建结果、日志、HTTPS 私钥和每台设备的标定文件均不进入版本库。

## 离线自检

完成编译后可在仓库根目录运行以下命令。测试用模拟反馈检查 CAN 帧、RViz 启停和右夹爪控制，不会打开真实 CAN 接口。[PICO 离线测试](phase5_pico/README.md#运行参数与离线测试)另需安装 TeleopXR。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -B -m unittest discover -s phase2_rviz -p 'test_*.py'
/usr/bin/python3 -B right_gripper/test_offline.py
```

## 代码来源

本项目基于 [Teleop 的 VR_to_Openarm 工程](https://github.com/SENSIA814/Teleop/tree/2559241d9b1e9dc8026126aaf49019c924e4caa8/VR_to_Openarm) 整理，增加 HM 真机接口、重力补偿和 PICO 遥操作。所包含的第三方代码与资源保留各自的许可文件，包括 [OpenArm CAN](Teleop/VR_to_Openarm/ros2_ws/src/openarm_can/LICENSE.txt)、[OpenArm Description](Teleop/VR_to_Openarm/ros2_ws/src/openarm_description/LICENSE.txt)、[OpenArm ROS 2](Teleop/VR_to_Openarm/ros2_ws/src/openarm_ros2/LICENSE) 和 [pick_ik](Teleop/VR_to_Openarm/ros2_ws/src/pick_ik/LICENSE)。
