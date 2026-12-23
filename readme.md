# G1 遥控器信号监视器指令集

## 功能与安全边界

`remote_control` 通过 DDS 订阅 `rt/lowstate`，解码 G1 遥控器并显示实时仪表页面。仅保留 F1+B（语音播放并使灯带闪烁）与 F1+START（手臂动作）两个组合键。程序不发布运动模式切换指令。

运行配置位于 `remote_control.conf`，构建时复制到可执行文件同目录。编辑配置即可调整网卡、音量、输入方式和音频/轨迹路径，无需重新编译。相对资源路径从配置文件目录开始向父目录查找，适用于构建目录中的配置副本。键盘模式只响应键盘命令，`b` 启停播报、`s` 启动动作或请求保持当前位置、`q` 退出。

程序每 200 毫秒更新共享监控状态，默认写入 `/tmp/g1_remote_control_status.json`。JSON 包含进程心跳、音频和动作状态/进度/剩余时间，以及腰部 Yaw、Roll、Pitch 当前下发的 Kp/Kd；文件通过临时文件加重命名更新。PC2 可同时运行 `unitree_g1_visualizer_pc2`，由可视化服务读取该文件。两项目的部署目录可以不同。状态文件位置可由 `monitor_status_path` 或环境变量 `G1_REMOTE_CONTROL_STATUS_PATH` 指定；若修改，应让可视化服务的 `--remote-status` 使用相同的绝对路径。

默认动作配置为 `trajectories/trajectory_v5.csv`，通过 `remote_control.conf` 的 `trajectory_path` 可切换轨迹。V5 示例由动作编排器项目导出，播放约 30.62 秒。CSV 时间从零开始，目标采样周期为 20 ms；为兼容导出器的尾帧时间舍入，时间戳允许与 20 ms 栅格相差不超过 1 ms。播放按控制周期逐帧进行，不需要另传轨迹时长。

官方遥控器数据结构说明，`wireless_remote` 是 40 字节数据，按键位于前 4 字节，后续字段依次为 `lx`、`rx`、`ry`、`L2`、`ly`。摇杆数值范围为 -1.0 到 1.0。程序使用 SDK 的 `REMOTE_DATA_RX` 类型解码该结构。

## 文件结构

```text
unitree_function_test/
├── CMakeLists.txt
├── config/
│   ├── laptop.cmake
│   └── pc2.cmake
├── result/
│   └── trajectory_<timestamp>/
├── scripts/
│   └── plot_wave_preview.py
├── src/
│   ├── remote_control.cpp
│   ├── remote_control_test.cpp
│   └── remote_control_audio.cpp
├── trajectories/
│   ├── right_hand_wave_v3.csv
│   ├── right_hand_wave_v4.csv
│   └── trajectory_v5.csv
└── 指令集.md
```

笔记本配置指向 `/home/zxc/unitree_sdk2`。PC2 配置指向 `/home/unitree/WBC/uni_deploy/unitree_sdk2`。CMake 会自动识别 SDK 是仓库形式（头文件在 `source/include`）还是已安装形式（头文件直接在 `include`），并根据当前机器架构选择 SDK 库目录。

## 编译

先进入功能包目录：

```bash
cd /home/zxc/unitree_function_test
```

笔记本上配置并编译：

```bash
cmake -S . -B build-laptop -C config/laptop.cmake
cmake --build build-laptop --parallel 2
```

PC2 上配置并编译：

```bash
cd ~/unitree_function_test
cmake -S . -B build-pc2 -C config/pc2.cmake
cmake --build build-pc2 --parallel 2
```

`-C` 用来在 CMake 首次创建构建目录时加载指定配置文件。笔记本和 PC2 使用独立构建目录，避免把一台机器生成的架构相关目标文件拿到另一台机器上运行。若修改配置文件中的 SDK 路径后需要重新配置，可删除对应的 `build-laptop` 或 `build-pc2` 构建目录后重新运行 CMake。

如果 SDK 实际安装位置不同，编辑对应的 `config/*.cmake`，修改 `UNITREE_SDK_ROOT` 为该机器上 SDK2 根目录，再重新配置和编译。

## 通过 Wi-Fi 上传到 PC2 并编译

笔记本和 PC2 连接同一个 Wi-Fi 后，在笔记本上确认 PC2 当前 Wi-Fi 地址。以下命令中的 `<PC2_IP>` 和 `<PC2_USER>` 替换为实际值：

```bash
ping -c 4 <PC2_IP>
```

从笔记本将源码、配置、资源和说明同步到 PC2 的 `~/unitree_function_test`。排除笔记本编译目录，避免把 x86 构建产物复制到 ARM64 PC2：

```bash
rsync -av \
  --exclude='build/' \
  --exclude='build-laptop/' \
  --exclude='build-pc2/' \
  /home/zxc/unitree_function_test/ \
  <PC2_USER>@<PC2_IP>:/home/<PC2_USER>/unitree_function_test/
```

输入 PC2 的 SSH 密码后，登录 PC2 并在 PC2 本机编译。PC2 的 SDK 路径配置在 `config/pc2.cmake`：

```bash
ssh <PC2_USER>@<PC2_IP>
cd ~/unitree_function_test
cmake -S . -B build-pc2 -C config/pc2.cmake
cmake --build build-pc2 --parallel 2
```

源码更新后再次同步时，通常只需执行 `rsync` 和 `cmake --build build-pc2 --parallel 2`。如果 CMake 配置文件或 SDK 路径有变化，再重新运行 `cmake -S . -B build-pc2 -C config/pc2.cmake`。

编译完成后在 PC2 运行离线自检：

```bash
./build-pc2/bin/remote_control --self-test
```

预期看到 `Remote decoder, joint mapping and wave sequence self-tests passed`。该功能包的可执行程序须在目标设备 PC2 上编译，不能用笔记本的 `build-laptop` 目录替代。

## 离线解码自检

不连接机器人也可以测试按键位和摇杆字段的解码逻辑：

```bash
ctest --test-dir build-laptop --output-on-failure
```

在 PC2 上使用 `build-pc2`：

```bash
cd ~/unitree_function_test/build-pc2
ctest --output-on-failure
```

PC2 上也可以直接运行自检程序：

```bash
cd ~/unitree_function_test
./build-pc2/bin/remote_control --self-test
```

预期结果为 `100% tests passed`，或直接运行时显示 `Remote decoder, joint mapping and wave sequence self-tests passed`。测试验证 F1+B/F1+START 组合键，不加载运行配置或初始化 DDS。

## 轨迹录入与离线测试

`remote_control` 从配置项 `trajectory_path` 指定的 CSV 读取双臂与腰部 17 个关节。轨迹 CSV 需要包含 `time_s` 和关节角度列，角度单位为度，时间从 0 开始并落在 20 ms 栅格的 1 ms 容差内。轨迹帧数决定播放时长，状态栏会按帧数显示时长。预览和自检只在本机离线运行，不连接或驱动机器人。

把动作编辑器导出的新 CSV 复制到运行程序使用的 V5 文件。结果目录会单独保存本次输入快照，因此下一次更新不会覆盖已有测试记录：

```bash
cd /home/zxc/unitree_function_test
cp "/home/zxc/unitree_g1_dance_editor/动作工程/右手挥手30秒V5/trajectory_v5.csv" trajectories/trajectory_v5.csv
```

创建以时间戳命名的独立测试目录并复制本次输入快照。随后编译、自检、离线预览并生成角度图、角速度图和测试摘要。命令日志也保存在同一目录：

```bash
set -e
STAMP=$(date +%Y%m%d_%H%M%S_%3N)
RESULT_DIR="result/trajectory_${STAMP}"
mkdir -p "$RESULT_DIR"
cp trajectories/trajectory_v5.csv "$RESULT_DIR/trajectory.csv"
cmake --build build-laptop --target remote_control --parallel 2
./build-laptop/bin/remote_control --self-test > "$RESULT_DIR/self_test.log" 2>&1
ctest --test-dir build-laptop --output-on-failure > "$RESULT_DIR/ctest.log" 2>&1
(cd "$RESULT_DIR" && ../../build-laptop/bin/remote_control --preview-wave)
/usr/bin/python3 scripts/plot_wave_preview.py "$RESULT_DIR"
```

测试目录包含输入 `trajectory.csv`、程序导出的 `wave_target_angles_*.csv` 和 `wave_target_angular_velocity_*.csv`、对应 PNG 曲线图、`test_summary.txt`、`self_test.log` 和 `ctest.log`。绘图脚本会校验输入时间戳、导出角度和源轨迹的一致性，并检查导出的角速度与 20 ms 中心差分结果。若轨迹 CSV 不存在、关节列缺失、时间戳不从零开始或偏离 20 ms 栅格超过 1 ms，程序会报错退出。PC2 测试前先把更新后的 `trajectories/` 和 `scripts/` 随源码同步，再将构建目录换成 `build-pc2`，并使用该机可用的 Python 3、NumPy 和 Matplotlib 运行绘图脚本。

## 运行

启动前确认连接机器人使用的接口名称和网段。笔记本上可以查询接口和地址：

```bash
ip -br link
ip -4 addr
```

笔记本通过有线直连 G1 时，使用连接机器人的物理网卡，例如：

```bash
./build-laptop/bin/remote_control
```

笔记本通过与机器人同一 Wi-Fi 网络接收 DDS 时，使用实际连接 Wi-Fi 的接口，例如：

```bash
./build-laptop/bin/remote_control
```

在 PC2 上运行时，参数应填写 PC2 连接 G1 的 DDS 网口名称，例如：

```bash
./build-pc2/bin/remote_control
```

独立播放完整年会介绍音频，不读取遥控器，也不控制灯光：

```bash
./build-pc2/bin/remote_control_audio eth0
```

程序默认读取可执行文件相对路径下的 `voice/京能数产_年会机器人介绍.wav`，设置音量为 20%，把完整 PCM 数据作为一条音频流发送，等待完整时长后调用 `PlayStop` 并退出。也可以显式指定 WAV 文件：

```bash
./build-pc2/bin/remote_control_audio eth0 /home/unitree/unitree_function_test/voice/京能数产_年会机器人介绍.wav
```

该程序会实际让机器人播报，运行前确认机器人处于可安全播报的状态。离线检查 WAV 格式但不连接 DDS：

```bash
./build-pc2/bin/remote_control_audio --self-test
```

只测试灯光按键的精简程序使用独立可执行文件，不包含语音功能：

```bash
./build-pc2/bin/remote_control_test eth0
```

同时按下 F1+A 切换为黄色，再松开并按一次 F1+A 熄灭灯带。

运行程序时可在第二个终端或 SSH 会话中使用 `./ps`（或 `ps`、`pgrep -af remote_control`）查看进程。退出程序按 `Ctrl+C`。

上述接口名仅为本机示例。运行中按 `Ctrl+C` 退出。程序每 100 毫秒更新页面，显示 DDS 状态、tick、模式号、数据新鲜度、当前按下的按键、摇杆位置和灯光状态。网页还会显示 `remote_control` 进程、语音与动作名称及进度、剩余时间和腰部三个关节的 Kp/Kd。

### F1+B 播报与灯带闪烁

F1+B 按下沿启停配置文件指定的 WAV 播报。播报期间 RGB 灯带按红、绿、蓝循环，结束后恢复黄色。按住组合键不会重复触发，松开后再次按下可请求停止。

### 精简灯光测试程序

`remote_control_test` 是独立的灯光测试程序，仍单独响应 F1+A。它不属于 `remote_control` 的两个保留组合键。

离线测试按键识别，不连接机器人：

```bash
./build-pc2/bin/remote_control_test --self-test
```

在笔记本上运行时，将命令路径改为 `./build-laptop/bin/remote_control_test` 并传入连接 DDS 的接口名。运行真机程序会实际改变 G1 RGB 灯带。

### F1+B 语音播报

同时按下 F1 和 B 开始播放 `voice/京能数产_年会机器人介绍.wav`，播报期间灯带由独立灯光线程循环红、绿、蓝，播报结束后恢复为黄色。播报过程中再次按 F1+B 会请求停止。音频 WAV 必须随项目同步到 PC2 的 `voice/` 目录。语音播放线程负责 `SetVolume`、`PlayStream` 和 `PlayStop`，灯光线程单独调用 `LedControl`。

`remote_control` 仅由 F1+B 控制该播报，播报期间再次按下请求停止。

拆分线程可以消除程序内共享同一 RPC 客户端造成的调用阻塞。如果机器人端音频灯光服务本身对并发 API 做串行处理，灯光效果仍可能影响播放，此时需检查 `vui_service` 版本和机器人服务日志。

## 状态显示

- `LIVE` 表示近期收到 `rt/lowstate`。
- `WAITING / STALE` 表示尚未收到状态，或最近状态超过约 1.5 秒。
- `Remote data: all 40 bytes are zero` 表示低层状态中的遥控器原始字段当前全零，可能是遥控器未连接或该固件未提供遥控器数据。
- `[R1]`、`[A]` 等标签表示相应按键位当前为按下。
- `LX`、`LY`、`RX`、`RY` 显示摇杆轴值和方向指示。

## 常见问题

### SDK 头文件或库找不到

检查配置文件中的 `UNITREE_SDK_ROOT`，并确认 SDK 包含 G1 的 `unitree/idl/hg/LowState_.hpp`、`libunitree_sdk2.a` 及 Cyclone DDS 库。笔记本与 PC2 的 SDK 路径分别配置，不能假设两边目录相同。

### `does not match an available interface`

配置文件中的接口名与当前系统接口不匹配。使用 `ip -br link` 查询实际名称，再修改 `network_interface`。若 SDK 运行环境设置了 `CYCLONEDDS_URI`，检查其中选择的网卡是否和配置一致。

### 程序启动但显示 `WAITING / STALE`

先确认对应网卡已启用并有到 G1 所在网络的地址，然后检查机器人可达性和 DDS 流量：

```bash
ip -4 addr show dev enp8s0
ip route get 192.168.123.161
ping -I enp8s0 -c 4 192.168.123.161
sudo tcpdump -ni enp8s0 'udp portrange 7400-7600'
```

将示例中的 `enp8s0` 和机器人 IP 替换成实际值。能 ping 通只证明 IP 连通，不单独证明 DDS 订阅成功。确认 DDS 组播包、网卡选择、domain ID（程序使用 0）和机器人发布的 topic。

### 动态库加载失败

CMake 为目标设置了 SDK DDS 库的运行时搜索路径。若仍报告找不到共享库，检查 `thirdparty/lib/<架构>/` 下是否有 `libddsc.so`、`libddscxx.so`，并确认构建目录对应当前运行机器架构。

## 数据来源

- Unitree G1 开发文档“遥控器数据结构”：https://support.unitree.com/home/zh/G1_developer/remote_control_data
- Unitree G1 开发文档“音频灯光服务接口”：https://doc-cdn.unitree.com/11/731/zh/11_731_zh
- SDK 中的 `unitree/dds_wrapper/common/unitree_joystick.hpp` 定义 `REMOTE_DATA_RX`。

## 数据要求
- 声音数据要求
┌────────┬────────────┐
│ 项目   │ 要求       │
├────────┼────────────┤
│ 容器   │ WAV        │
├────────┼────────────┤
│ 编码   │ 未压缩 PCM │
├────────┼────────────┤ 
│ 采样率 │ 16 kHz     │
├────────┼────────────┤
│ 声道   │ 单声道     │
├────────┼────────────┤
│ 位深   │ 16 bit     │
└────────┴────────────┘  
- 轨迹数据要求
采样率20ms

## wifi热点ip 变更如何查询
在 Linux 上扫描同一局域网设备：

1. 查看无线网卡 IP 和网段：

   ip -4 addr show dev wlp0s20f3

   例如 10.23.179.108/24 表示所在网段是 10.23.179.0/24。
2. 用 Nmap 做主机发现：

   nmap -sn 10.23.179.0/24
3. 若远程桌面能上去，可视化上不去。可能是因为开了vpn
-sn 只探测哪些设备在线，不扫描端口。扫描结果可能漏掉不响应探测的设备，热点或路由器的 DHCP 客户端列表通常更完整。