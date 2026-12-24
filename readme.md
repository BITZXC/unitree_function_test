# Unitree G1 功能测试工具

## 目录

- [一、核心功能](#core-function)
- [二、工程结构](#project-structure)
- [三、本地部署及测试](#local-build-test)
- [四、机器人部署](#robot-deployment)
- [五、使用](#usage)
   - [机械臂状态机与按键](#arm-fsm)
   - [播放过渡与复位目标](#arm-transition)
- [六、常见问题及解决办法](#troubleshooting)

<a id="core-function"></a>
## 一、核心功能

`remote_control` 是主要程序，通过 Unitree SDK2 和 DDS 读取遥控器、机器人关节状态及当前 FSM，并提供以下操作：

- F1+B 启动或停止 WAV 播报，同时控制 RGB 灯带效果。
- F1+START 操作手臂轨迹状态机，支持表演、暂停、续播和复位。
- F1+F2 在待机或停止状态下启动复位。
- START+UP/DOWN 在任何状态下每次调整目标音量 10，范围为 0–100。主循环每 500 ms 读取机器人音量，只有与目标值不同时才调用 `SetVolume()`，播报过程中也由主循环同步。
- 终端监控页显示机器人当前音量和程序目标音量，便于查看同步状态。
- 定期写出 JSON 监控状态，供本地程序或可视化工具读取。

另外提供 `remote_control_test` 灯光测试程序和 `remote_control_audio` 单独播报程序。它们是独立程序，按键和功能与 `remote_control` 不同。

<a id="project-structure"></a>
## 二、工程结构

```text
unitree_function_test/
├── CMakeLists.txt
├── config/
│   ├── laptop.cmake          # 笔记本 SDK 路径
│   └── pc2.cmake             # PC2 SDK 路径
├── remote_control.conf       # 主程序运行配置
├── src/
│   ├── remote_control.cpp    # 主程序
│   ├── remote_control_test.cpp
│   ├── remote_control_audio.cpp
│   └── 其他历史实验源码
├── trajectories/             # 17 关节轨迹 CSV
├── voice/                    # WAV 播报文件
├── scripts/                  # 轨迹预览及分析脚本
├── build-laptop/             # 笔记本本机编译目录
├── build-pc2/                # PC2 本机编译目录
├── result/、results/         # 离线测试输出及历史结果
└── readme.md
```

笔记本默认 SDK 路径为 `/home/zxc/unitree_sdk2`，PC2 默认 SDK 路径为 `/home/unitree/WBC/uni_deploy/unitree_sdk2`。CMake 会根据 SDK 目录布局和当前 CPU 架构选择头文件及库。

<a id="local-build-test"></a>
## 三、本地部署及测试

在笔记本项目目录执行：

```bash
cd /home/zxc/unitree_function_test
cmake -S . -B build-laptop -C config/laptop.cmake
cmake --build build-laptop --parallel 2
```

离线运行全部 CTest：

```bash
ctest --test-dir build-laptop --output-on-failure
```

也可单独运行主程序自检：

```bash
./build-laptop/bin/remote_control --self-test
```

预览配置文件指定的轨迹，不连接机器人：

```bash
./build-laptop/bin/remote_control --preview-wave
```

`--preview-wave` 会在当前工作目录生成目标角度和角速度 CSV。轨迹 CSV 需要包含 `time_s` 和 17 个关节的 `_deg` 列，时间从 0 开始，以 20 ms 为采样周期，时间戳允许 1 ms 舍入误差。

如果需要生成带曲线图的离线测试结果，可在项目根目录运行：

```bash
set -e
STAMP=$(date +%Y%m%d_%H%M%S_%3N)
RESULT_DIR="result/trajectory_${STAMP}"
mkdir -p "$RESULT_DIR"
cp trajectories/trajectory_v5.csv "$RESULT_DIR/trajectory.csv"
./build-laptop/bin/remote_control --self-test > "$RESULT_DIR/self_test.log" 2>&1
ctest --test-dir build-laptop --output-on-failure > "$RESULT_DIR/ctest.log" 2>&1
(cd "$RESULT_DIR" && ../../build-laptop/bin/remote_control --preview-wave)
/usr/bin/python3 scripts/plot_wave_preview.py "$RESULT_DIR"
```

绘图脚本需要 Python 3、NumPy 和 Matplotlib。输出保存在对应的 `result/trajectory_<时间戳>/` 目录。

<a id="robot-deployment"></a>
## 四、机器人部署

### 4.1 网络连接方式

笔记本运行程序时，需要选择笔记本上实际连接 G1 DDS 网络的网卡。PC2 运行程序时，使用 PC2 上连接 G1 的网卡。查看本机接口和地址：

```bash
ip -br link
ip -4 addr
ip route
```

**有线连接 G1**

有线连接也需要分别确认并配置笔记本和 PC2 的网卡。下面的 `enp8s0`、`eth0` 和地址来自当前 G1-EDU 部署示例，换电脑或机器人时先用 `ip -br link`、`ip -4 -br addr` 核实实际值。

笔记本将网线接入 G1/PC2 机器人网络后，查出笔记本有线接口并临时启用、配置同网段静态地址：

```bash
ip -br link
ip -br addr
sudo ip link set enp8s0 up
sudo ip addr replace 192.168.123.99/24 dev enp8s0
```

`192.168.123.99/24` 是笔记本地址示例，必须与机器人网络同网段且没有地址冲突。直连机器人网段不需要设置互联网网关。此配置通常在重启后失效。PC2 侧应确认接 G1 的网卡和地址，例如：

```bash
ip -br link
ip -4 -br addr
ip route get 192.168.123.161
```

该部署示例中 PC2 的 G1 网卡为 `eth0`，地址为 `192.168.123.164/24`，G1 地址为 `192.168.123.161`。运行主程序的机器要把 `remote_control.conf` 中的 `network_interface` 设为该机器自己的 DDS 网卡名。程序跑在 PC2 上时通常是 `eth0`；程序跑在笔记本上时则应使用笔记本接口，例如 `enp8s0`。

从笔记本验证接口和路由：

```bash
ip -4 addr show dev enp8s0
ip route get 192.168.123.161
ip route get 192.168.123.164
ping -I enp8s0 -c 4 192.168.123.161
ping -I enp8s0 -c 4 192.168.123.164
```

两条 `ip route get` 结果应显示通过笔记本有线接口发出。若 PC2 收不到 G1 数据，在 PC2 检查 `ip route get 192.168.123.161` 和 `ping -I eth0 -c 4 192.168.123.161`，再用 `sudo tcpdump -ni eth0 'udp portrange 7400-7600'` 查看 DDS UDP 流量。

**无线连接**

让笔记本或 PC2 与 G1/PC2 接入可互通的 Wi-Fi 网络，然后用 `ip -4 addr` 找到无线接口。两端在同一 Wi-Fi 名称下也不一定能互通，需确认热点没有启用客户端隔离，且 DDS 组播流量可达。

**查询 Wi-Fi 中 PC2 的 IP**

先查看笔记本自己的无线地址和网段：

```bash
ip -4 addr show dev wlp0s20f3
```

把 `wlp0s20f3` 替换成实际无线接口。如果地址是 `10.23.179.108/24`，可扫描该网段：

```bash
nmap -sn 10.23.179.0/24
```

若未安装 Nmap，可查看 Wi-Fi 路由器或热点的 DHCP 客户端列表。主机发现扫描可能漏掉不响应探测的设备。查到 PC2 地址后，可测试 SSH：

```bash
ping -c 4 <PC2_IP>
ssh unitree@<PC2_IP>
```

### 4.2 远程登录 PC2

本项目所参考的网络教程把远程访问定义为 SSH 命令行登录。走有线网络时，笔记本有线接口按 4.1 配置后连接 PC2 示例地址：

```bash
ssh unitree@192.168.123.164
```

首次连接时核对主机指纹，再输入 PC2 现场登录密码。若地址与示例不同，以 PC2 的 `ip -4 -br addr` 查询结果为准。

走 Wi-Fi 时，PC2 和笔记本需接入同一可互通网络。在 PC2 上查 Wi-Fi 接口与地址：

```bash
nmcli device status
ip -4 addr
```

把查到的 PC2 Wi-Fi 地址用于 `ssh unitree@<PC2_WIFI_IP>`。如果要访问图形桌面，需要 PC2 另行安装并启用相应远程桌面服务；SSH 本身只提供命令行终端。若项目网页监控已部署，则在浏览器中访问 `http://<PC2_WIFI_IP>:4174`，该服务与 SSH 是两种不同用途。

### 4.3 上传源码

从笔记本项目目录把源码、配置、轨迹、音频和脚本同步到 PC2 的 `/home/unitree/unitree_function_test`。排除笔记本构建产物，避免把 x86 可执行文件复制到 ARM64 PC2：

```bash
cd /home/zxc/unitree_function_test
rsync -av --delete \
  --exclude='.git/' \
  --exclude='build/' \
  --exclude='build-laptop/' \
  --exclude='build-pc2/' \
  ./ unitree@172.16.142.78:/home/unitree/unitree_function_test/
```

首次同步和更新源码都可以使用此命令。它不会删除目标端额外文件。

### 4.4 在 PC2 编译

通过 SSH 或远程桌面终端登录 PC2 后执行：

```bash
cd /home/unitree/unitree_function_test
cmake -S . -B build-pc2 -C config/pc2.cmake
cmake --build build-pc2 --parallel 2
ctest --test-dir build-pc2 --output-on-failure
```

后续只改源码时，重新 `rsync` 后执行 `cmake --build build-pc2 --parallel 2` 即可。若 SDK 安装路径变化，修改 `config/pc2.cmake` 后重新配置。笔记本和 PC2 必须使用各自构建目录。

<a id="usage"></a>
## 五、使用

### 5.1 配置文件

主程序配置为项目根目录的 `remote_control.conf`：

```ini
network_interface=eth0
audio_volume=40
input_mode=gamepad
audio_path=voice/京能数产_年会机器人介绍.wav
trajectory_path=trajectories/trajectory_v5.csv
monitor_status_path=/tmp/g1_remote_control_status.json
audio_name=京能数产年会机器人介绍
motion_name=右手挥手V5
```

- `network_interface`：运行主程序的电脑上连接 DDS 网络的网卡名。
- `audio_volume`：启动目标音量，整数 0–100。主循环启动后读取机器人当前音量并同步到目标值。运行时按键调整不会写回配置文件。
- `input_mode`：`gamepad` 或 `keyboard`。键盘模式目前仅提供 `b` 播报和 `q` 退出，手臂状态机及音量快捷键使用手柄输入。
- `audio_path`、`trajectory_path`：资源文件路径。相对路径以配置文件目录为起点，并向上查找资源。
- `monitor_status_path`：状态 JSON 文件位置。相对路径以配置文件目录为基准，环境变量 `G1_REMOTE_CONTROL_STATUS_PATH` 可覆盖此项。
- `audio_name`、`motion_name`：监控数据中显示的名称，不决定播放或轨迹文件。

程序启动时先读取当前工作目录下的 `remote_control.conf`，不存在时再读取可执行文件旁边的副本。建议从项目根目录启动并修改根目录配置，或用 `--config` 明确指定：

```bash
./build-pc2/bin/remote_control --config /home/unitree/unitree_function_test/remote_control.conf
```

CMake 会在配置阶段把根目录配置复制到 `build-*/bin/remote_control.conf`。修改根目录配置后，从项目根目录启动可直接生效，不需要重新编译。

### 5.2 启动指令

笔记本或 PC2 都从项目根目录运行：

```bash
./build-laptop/bin/remote_control
```

PC2 对应使用：

```bash
cd /home/unitree/unitree_function_test
./build-pc2/bin/remote_control
```

确保所选 `network_interface` 是运行机器连接 G1 DDS 的接口。按 `Ctrl+C` 退出。

独立灯光测试：

```bash
./build-pc2/bin/remote_control_test <DDS网卡名>
```

独立音频测试：

```bash
./build-pc2/bin/remote_control_audio <DDS网卡名> [WAV路径]
```

这两个独立程序会实际调用机器人服务。分别支持 `--self-test` 做不连接机器人的离线检查。

### 5.3 手柄按键与状态机

主程序使用以下组合，均按按下沿触发，松开后再次按才会重新触发：

| 按键 | 功能 |
|---|---|
| F1+B | 任意机械臂状态下切换播报。播报时再次按下停止，并清空播报计时。播报和机械臂状态互不影响。 |
| START+UP | 任意状态下将目标音量加 10，最高 100。主循环在下一次音量同步时应用。 |
| START+DOWN | 任意状态下将目标音量减 10，最低 0。主循环在下一次音量同步时应用。 |
| F1+START | 根据当前机械臂状态开始表演、暂停、续播或停止复位。 |
| F1+F2 | 在待机或停止状态下平滑复位到固定默认姿态。 |

按键组合发生冲突时忽略冲突组合。例如同时按 START+UP+DOWN 不调音量；带有 F1 的手臂组合与音量组合不会同时触发。

<a id="arm-fsm"></a>
#### 机械臂状态机

启动后进入**待机**。按 **F1+START** 开始表演，按 **F1+F2** 单独复位。两组按键都在按下时触发一次，长按不会连续切换。播报和音量调节独立运行。

只有机器人 FSM 为 `4`（锁定站立）、`500`、`501`（常规运控）、`801` 或 `802`（走跑运控）时，程序才允许控制机械臂。**任意状态下，若 FSM 不在此列表、未获取或已过期，程序都会回到待机，清空轨迹进度并停止发布。** 恢复允许的模式后，需要重新按键。

```mermaid
stateDiagram-v2
    state "待机" as Standby
    state "表演" as Performance
    state "停止" as Stopped
    state "复位" as Resetting
    state "复位停止" as ResetStopped

    [*] --> Standby
    Standby --> Performance : F1+START 开始
    Performance --> Stopped : F1+START 暂停
    Stopped --> Performance : F1+START 续播
    Performance --> Resetting : 轨迹结束，回默认姿态
    Standby --> Resetting : F1+F2
    Stopped --> Resetting : F1+F2
    Resetting --> ResetStopped : F1+START 暂停
    ResetStopped --> Resetting : F1+START 继续
    Resetting --> Standby : 复位结束
```

| 当前状态 | F1+START | F1+F2 | 每个控制周期的目标 |
|---|---|---|---|
| 待机 `Standby` | 开始表演 | 开始复位 | 逐步将 `kNotUsedJoint.q` 降到 `0`，不发送关节目标 |
| 表演 `Performance` | 暂停并记录进度 | 忽略 | 先过渡到所选 CSV 首帧，再逐帧播放；播放结束后自动复位 |
| 停止 `Stopped` | 从保存的进度续播 | 放弃续播，开始复位 | 重复发送暂停时保存的反馈姿态，播放帧号冻结 |
| 复位 `Resetting` | 暂停复位 | 忽略 | 逐帧过渡到固定默认姿态 |
| 复位停止 `ResetStopped` | 从保存的姿态重新规划复位 | 忽略 | 重复发送暂停复位时保存的反馈姿态 |

**停止和复位停止仍在控制电机。** 在允许的 FSM 下，程序以 20 ms 为目标周期向 `rt/arm_sdk` 发布指令。机械臂控制权重 `kNotUsedJoint.q` 在 `0` 和 `1` 之间按 1 秒线性渐变，每 20 ms 更新一次，共 50 步。待机时权重逐步降到 `0`，不发送新的关节角目标；开始表演或复位时权重从 `0` 逐步升到 `1`，并停留在首个目标帧直到权重到达 `1`，之后才推进轨迹。停止和复位停止继续以权重 `1` 发送保存姿态。表演轨迹结束后自动从当前反馈姿态复位到固定默认姿态，复位完成后才进入待机。若尚未收到 `rt/lowstate` 或反馈超过 250 ms，程序暂停发送和推进帧号。FSM `801/802` 时，主循环调用 `SetSpeedMode(1)`，官方定义为走跑模式最高速度 `2.0 m/s`。

官方 G1 SDK 的 [手臂 7 轴示例](https://github.com/unitreerobotics/unitree_sdk2/blob/master/example/g1/high_level/g1_arm7_sdk_dds_example.cpp)将退出阶段设为 2 秒，但示例的 `weight_rate=0.2`、20 ms 周期和 100 帧循环只会把权重从 `1` 降到约 `0.6`，之后再单独发送 `0`。本程序按 1 秒时长，在 50 步内完整平滑到端点，不做最后的突变归零。

> 官方高层运动服务文档对 DDS 上肢接口列出的支持模式有限，未明确确认走跑运控下 `rt/arm_sdk` 的兼容性。启用该模式前需在受控条件下验证具体机器人、固件和 SDK 组合。

<a id="arm-transition"></a>
#### 播放过渡与复位目标

**开始表演**时，程序从当前反馈姿态平滑移动到所选 CSV 的第一帧。**单独复位**时，目标固定为 `/home/zxc/Downloads/yy/右手挥手30秒V6/trajectory.csv` 的首帧，读取后保存在 [remote_control.cpp](src/remote_control.cpp) 的 `kDefaultArmPose` 中。程序运行时不依赖该文件路径，更换播放文件不会改变复位目标，复位完成后也不会自动开始表演。

| 部位 | 关节顺序 | 默认角度（°） |
|---|---|---|
| 左臂 | 肩 Pitch、Roll、Yaw，肘，腕 Roll、Pitch、Yaw | `17, 12, 0, 56, 10, 0, 0` |
| 右臂 | 肩 Pitch、Roll、Yaw，肘，腕 Roll、Pitch、Yaw | `17, -12, 0, 56, -10, 0, 0` |
| 腰部 | Yaw、Roll、Pitch | `0, 0, -2` |

**17 个关节共用一段过渡时间。** 程序取所有关节中最大的绝对角差 `D`（弧度），按峰值目标速度上限 `0.5 rad/s` 和最短时长 2 秒计算周期数。转角小的关节走得慢，所有关节的目标角度在同一帧到达终点。

```text
N = ceil(max(2.0, 1.875 × D / 0.5) / 0.02)
t = 当前过渡帧号 / N
s = 10t³ - 15t⁴ + 6t⁵
关节目标角 = 起始角 + (终点角 - 起始角) × s
```

五次多项式让过渡段起点和终点的目标速度、加速度都为零，`1.875` 是这条进度曲线的最大斜率。

例如最大角差为 1 rad，计算得到 188 个周期，按 20 ms 计约 3.76 秒。第 0 帧发送起始姿态，第 94 帧每个关节走完各自目标位移的一半，第 188 帧发送 CSV 首帧，第 189 帧发送 CSV 第二帧。**程序按帧号切换到轨迹播放，没有逐关节等待实测角度到位的步骤。** 暂停或反馈中断会延长实际耗时。

### 5.4 监控状态

默认每 200 ms 更新 `/tmp/g1_remote_control_status.json`，包含进程心跳、播报/动作状态和进度，以及腰部关节控制参数。可视化程序若读取此文件，应使用相同的绝对路径。程序不会自动启动可视化服务。

<a id="troubleshooting"></a>
## 六、常见问题及解决办法

### `does not match an available interface`

`network_interface` 与当前系统网卡名不匹配。用 `ip -br link` 查看接口名，更新 `remote_control.conf`。确认该接口已连接到 G1 DDS 网络。

### 程序启动后一直 WAITING / STALE

检查接口地址和路由：

```bash
ip -4 addr show dev <网卡名>
ip route
```

确认 PC 与机器人网络可达，再检查 DDS 流量。G1 相关网络示例：

```bash
ping -I <网卡名> -c 4 <机器人IP>
sudo tcpdump -ni <网卡名> 'udp portrange 7400-7600'
```

Ping 通只表示 IP 可达，不代表 DDS topic 订阅成功。还需确认网卡选择、组播可达性、domain ID（程序使用 0）和机器人是否发布相关 topic。Wi-Fi 客户端隔离或 VPN 路由也可能造成问题。

### 远程桌面连不上，但 SSH 或 Ping 可用

检查 PC2 远程桌面服务是否启动、PC2 当前 IP 是否变化、防火墙规则和 Wi-Fi 客户端隔离。路由器 DHCP 客户端列表通常比固定记忆 IP 更可靠。SSH 可用不代表远程桌面服务已启用。

### 找不到 SDK 头文件或库

检查 `config/laptop.cmake` 或 `config/pc2.cmake` 中的 `UNITREE_SDK_ROOT`，确认 SDK 包含 `unitree/idl/hg/LowState_.hpp`、`libunitree_sdk2.a` 和 Cyclone DDS 动态库。更新 SDK 路径后重新运行 CMake 配置命令。

### 找不到 WAV 或轨迹文件

检查配置中 `audio_path` 和 `trajectory_path` 是否拼写正确、文件是否已同步到对应目录。相对路径会从配置文件所在目录开始向父目录查找。PC2 上传时确认 rsync 包含 `voice/` 和 `trajectories/`。

### 修改配置后感觉没有生效

程序优先读取当前工作目录中的 `remote_control.conf`，再回退到可执行文件旁的副本。检查实际启动目录，或用 `--config /绝对路径/remote_control.conf` 指定。确认不是改了 `build-pc2` 副本但实际启动时读了项目根目录配置。

### 轨迹加载报时间戳或关节列错误

CSV 必须有 `time_s` 和 17 个关节的角度列，角度单位为度。时间从 0 开始，采样周期为 20 ms，允许 1 ms 的时间戳舍入误差。用 `remote_control --preview-wave` 在本机离线检查轨迹。

### 走跑模式下手臂控制是否保证兼容

程序白名单接受 FSM `801/802`，这只表示客户端允许发送 `rt/arm_sdk`。官方接口文档没有明确确认走跑模式下的兼容和安全性，需结合机器人版本及实际测试结果评估。
