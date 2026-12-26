# PICO 4 Ultra 双臂遥操作

先完成[仓库首页的安装与首次仿真](../README.md#安装与首次仿真)。本页从电脑与头显的连接开始。所有命令均从仓库根目录运行，使用 Bash。第一次只运行 `simulate` 就能检查手柄方向、离合、扳机和回位。

## 1. 准备 TeleopXR

电脑使用两套 Python 环境。ROS 2 控制节点使用系统 Python，头显接收节点使用 `$HOME/venv-teleop-xr`。后者通过 `--system-site-packages` 读取 ROS 2 的系统依赖。启动脚本会选用对应解释器，无需激活虚拟环境。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages "$HOME/venv-teleop-xr"
XR_PY="$HOME/venv-teleop-xr/bin/python"
"$XR_PY" -m pip install 'numpy>=1.24,<2' 'opencv-python<4.12' 'teleop-xr==1.3.5'
"$XR_PY" -c 'import rclpy, uvicorn, teleop_xr; print("TeleopXR ready")'
/usr/bin/python3 -c 'import pinocchio, scipy, PyQt5; print("ROS Python ready")'
```

这里使用 [TeleopXR 1.3.5](https://pypi.org/project/teleop-xr/1.3.5/) 提供 WebXR 输入和模型显示。逆运动学在电脑的 ROS 2 进程中完成。无需安装 TeleopXR 的额外 IK 或 CUDA 组件。

## 2. 选择电脑地址并配置 HTTPS

让头显和电脑连接同一个可信局域网。运行 `ip -br -4 addr`，找到头显可以访问的**电脑网卡 IPv4 地址**。不要填写头显地址、回环地址、Docker 网桥或 VPN 地址。以下步骤保留在同一个终端中执行。

```bash
ip -br -4 addr
read -r -p '请输入电脑的局域网 IPv4 地址  ' HOST
export HOST
```

WebXR 需要安全连接。下面的命令在专用虚拟环境内创建自签名证书，证书包含刚输入的 IP 地址。若该环境已有证书和密钥，会先保存一份备份。只在首次配置、证书到期或电脑地址变化时执行。已有受信任证书的部署可直接使用与地址匹配的 `cert.pem` 和 `key.pem`。

```bash
(
  set -e
  umask 077
  XR_PY="$HOME/venv-teleop-xr/bin/python"
  XR_DIR=$("$XR_PY" -c 'import pathlib, teleop_xr; print(pathlib.Path(teleop_xr.__file__).resolve().parent)')
  /usr/bin/python3 -c 'import ipaddress, os; print(ipaddress.IPv4Address(os.environ["HOST"]))'
  case "$XR_DIR" in
    "$HOME"/venv-teleop-xr/*) ;;
    *) echo "请先把 TeleopXR 安装到专用虚拟环境"; exit 1 ;;
  esac
  tmp=$(mktemp -d "$XR_DIR/https-backup.XXXXXXXX")
  openssl req -x509 -newkey rsa:2048 -sha256 -days 365 -nodes \
    -keyout "$tmp/new.key" -out "$tmp/new.crt" -subj '/CN=openarm-teleop' \
    -addext "subjectAltName=IP:$HOST,IP:127.0.0.1,DNS:localhost"
  openssl verify -CAfile "$tmp/new.crt" -verify_ip "$HOST" "$tmp/new.crt"
  for name in cert.pem key.pem; do
    if [ -f "$XR_DIR/$name" ]; then cp "$XR_DIR/$name" "$tmp/$name"; fi
  done
  mv "$tmp/new.key" "$XR_DIR/key.pem"
  mv "$tmp/new.crt" "$XR_DIR/cert.pem"
  openssl x509 -in "$XR_DIR/cert.pem" -noout -fingerprint -sha256
)
```

妥善保管私钥和备份。头显浏览器需要信任该证书，按设备支持的方式核对证书指纹并建立信任。不要将私钥复制到头显。服务默认使用 TCP 4443 端口，没有独立用户认证，请限制在可信局域网内使用。

## 3. 用虚拟双臂检查手柄

```bash
./phase5_pico/start.sh simulate --host "$HOST"
```

1. 电脑出现控制面板和 RViz 后，在 PICO 浏览器中打开面板显示的 HTTPS 地址，进入 XR 并允许手柄跟踪。只保留一个控制页面。
2. 等待双臂完成模拟屈肘，确认面板能看到左右手柄和扳机数值。松开两侧中指握键、食指扳机和右手 A 键，在电脑上点击 **开启跟随**。
3. 按住一侧中指握键，缓慢平移和旋转手柄。松开握键后移动手柄，虚拟手臂应保持原目标。重新握住时从当前位置接手。
4. 扣动食指检查同侧夹爪。再按右手 A 键，检查双臂是否回到屈肘位。回位后松开两侧握键、扳机和 A 键，再握住一侧中指握键，确认能继续跟随。
5. 在终端按 `Ctrl+C` 退出。启动其他模式前，等当前程序全部退出。

新开终端后需要重新设置 `HOST`。不加 `--host` 时，脚本尝试选择第一块名称以 `wl` 开头且具有 IPv4 地址的网卡。使用有线网络或多网卡时建议显式指定地址。

## 从仿真切换到真机

> [!WARNING]
> 真机确认后会使能并自动移动到屈肘姿态，头显未连接时也会移动。回位目标为双侧 J4 约 +90°，其余臂关节约 0°。运行前支撑双臂，确认回位路径和夹持区域无人、无障碍物，并准备独立断电方式。

先按[真机接线与只读验证](../README.md#连接真机并核对反馈)核对两路 CAN-FD、关节方向、零点和保持能力。下列模式应分别启动，每次退出后再进入下一步。

| 步骤 | 命令 | 应看到的结果 |
| --- | --- | --- |
| 只读预览 | `./phase5_pico/start.sh preview --host "$HOST"` | 读取 16 个电机，显示真机姿态与预览目标，不能开启跟随 |
| 首次标定夹爪 | `./phase5_pico/start.sh calibrate` | 电机保持待机，按提示手动采集左闭、左开、右闭、右开四个工作位置 |
| 仅控制双臂 | `./phase5_pico/start.sh real --arms-only --host "$HOST"` | 输入 `real` 确认后使能 14 个臂关节，夹爪只读，可跳过标定 |
| 双臂和夹爪 | `./phase5_pico/start.sh real --host "$HOST"` | 输入 `real` 确认后使能 16 轴，先自动屈肘，夹爪保持起始位置 |

**标定**。在全部电机失能、驱动通信供电、机械臂有可靠支撑的条件下，从外侧轻移夹爪，选取留有余量的工作位置，避免顶到机械限位。每个点静止后按回车采样。标定文件 `phase5_pico/grippers.local.json` 仅供当前设备使用，角度单位为弧度。后续启动自动读取，不会自动重标。更换夹爪、修改零位或调整传动后应重新标定。

**首次跟随**。屈肘完成后按仿真流程接管。先在空载和小幅度下分别验证各侧。面板断开跟随会停止发送新目标，电机仍可能保持力矩。操作时不要用手帮助已使能的夹爪运动。

**退出**。先支撑双臂，再按 `Ctrl+C` 或明确确认关闭控制面板。关闭 RViz 也会结束整套程序。确认终端出现 `HM standby confirmed`。若未看到失能确认，保持支撑并按设备规程切断驱动电源。

## 手柄与面板

| 输入 | 行为 |
| --- | --- |
| 电脑面板 | 每次启动默认关闭跟随。点击“开启跟随”后，开关保持开启，直到点击“断开跟随”或退出程序 |
| 左右中指握键 | 按住才跟随，松开保持。两臂可独立操作 |
| 左右食指扳机 | 扣下张开，接管后松开目标为 0%，扣到底目标为 100%。夹爪独立于中指离合 |
| 右手 A 键 | 双臂回屈肘位，夹爪保持。回位前后的跟随开关状态一致 |
| 右手 B 键 | 切换 0.5 倍和 1 倍的平移与旋转倍率 |

首次识别双手柄、屈肘完成且机器人就绪后，即使头显暂时断流，也可以点击“开启跟随”。面板显示“已开启 · 等待”时，系统不发送新的跟随目标。恢复定位和控制状态或完成回位后，先松开两侧中指握键、食指扳机和右手 A 键，再按需接管。无需在电脑上重新开启。若回位途中被中断，请确认工作区安全，松开上述按键后再按 A 重试。

头显重新连接后也可接管。请只在可信网络中使用一个头显，换人、换设备或离开操作位前先在电脑上断开跟随。

每次开启跟随、回位或跟踪中断后，食指都要先扣过 5% 才能接管。真机右扳机还需达到面板提示的实测开度。例如右爪当前开到一半，首次缓扣到 30% 时仍会保持，达到约 50% 后才跟随。接管后可以松开扳机闭合到 0%。

面板分别显示扳机输入、已发布的开度指令和编码器换算的开度。指令显示“—”表示本次运行尚未发送该侧指令。反馈按标定工作区间限制在 0% 到 100%，不能据此推断实际夹持力或夹指间距。

## 常见问题

| 现象 | 处理方法 |
| --- | --- |
| 提示缺少 TeleopXR 或无法导入 ROS 模块 | 核对虚拟环境路径，在新终端执行第 1 节中的两条导入检查 |
| 证书与 IP 不匹配 | 确认 `HOST` 为电脑当前 IPv4，按第 2 节重新生成或配置匹配证书 |
| 头显打不开页面 | 确认面板显示的地址、TCP 端口、客户端隔离设置和证书信任。端口被占用时可追加 `--port 4444` |
| “开启跟随”不可用 | 确认处于仿真或真机模式，屈肘已完成，已同时识别过双手柄，机械臂反馈与控制服务正常 |
| “已开启 · 等待” | 查看面板提示。缺少任一手柄、数据中断达到 200 ms、位姿跳变、机械臂反馈过期或场景检查失败都会停止发送新目标。排除原因后松开按键，再重新握持 |
| 右爪初次扣动没有响应 | 先看面板的接管百分比、指令和反馈。若指令已变化但反馈长期不动，停止操作，确认失能后按[独立测试指南](../right_gripper/README.md)排查 |
| 需要查看记录 | 查找 `diagnostics/phase5/ros/` 下本次启动目录中的 `events.jsonl`、`control.json`、`grippers.jsonl` 和 `launch.log` |

## 运行参数与离线测试

`--scale` 设置初始运动倍率，范围为大于 0 且不超过 1。`--no-rviz` 可关闭 RViz。真机手柄跟随需要电脑面板，请保留面板。仿真、只读和真机使用的 ROS_DOMAIN_ID 分别为 90、91 和 92，ROS 通信限定在本机。

PICO 模式下，夹爪目标按扳机开度在标定行程内变化。即使夹爪受阻，目标也可以继续向 0% 或 100% 推进。扳机目标反向越过实测开度时，从实测开度开始反向运动。

| 控制参数 | 左爪 | 右爪 |
| --- | ---: | ---: |
| 单指目标速度上限 | 256 mm/s | 160 mm/s |
| 电机参考速度上限 | 6.4 rad/s | 4.0 rad/s |
| 常规位置比例项上限 | 0.60 N·m | 0.60 N·m |
| 短时张开辅助的位置比例项上限 | 无辅助 | 0.90 N·m |

右爪在闭合端保留半速起步区间，张开辅助仅在起步阶段生效，最长 0.5 秒。驱动根据位置误差调低比例增益。表中力矩仅指位置比例项，实际电机力矩还受速度阻尼等因素影响，指尖夹持力未经标定。[右爪独立测试](../right_gripper/README.md)仍使用原测试参数。

**防夹提示**。断开跟随、失联和场景检查失败时，系统停止发送新目标，驱动仍可能追踪最后一次目标。受阻后突然松脱时，夹爪可能继续运动。排查前请支撑双臂、失能并切断驱动电源。

下列测试在公共工作空间编译并完成 TeleopXR 安装后运行，不需要机械臂或头显。

```bash
cd phase5_pico
source /opt/ros/humble/setup.bash
source ../phase4_hm/install/local_setup.bash
export QT_QPA_PLATFORM=offscreen OPENBLAS_NUM_THREADS=1
for suite in test_calibrate test_control test_follow test_panel; do
    /usr/bin/python3 -B -m unittest discover -s tests -p "$suite.py"
done
"$HOME/venv-teleop-xr/bin/python" -B -m unittest discover -s tests -p test_receiver.py
test_dir=$(mktemp -d)
g++ -std=c++17 -Wall -Wextra -Werror -I../Teleop/VR_to_Openarm/ros2_ws/src/openarm_ros2/openarm_hardware/src \
    tests/test_hm_gripper.cpp -o "$test_dir/test_hm_gripper" && "$test_dir/test_hm_gripper"
cd ..
```
