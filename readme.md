# G1 遥控器信号监视器指令集

## 功能与安全边界

`remote_control` 通过 DDS 订阅 `rt/lowstate`，从消息的 `wireless_remote` 字段解码 G1 遥控器的按键、左右摇杆和 L2 扳机，并在终端显示实时仪表页面。按下 F1+Y 组合键会调用 G1 `AudioClient` 将 RGB 灯带切换为黄色，再次松开并按下该组合会恢复为启动参数指定的颜色。F1+B 和 F1+X 各自启停项目内的年会 WAV 播报。灯光 RPC 和播报 RPC 使用不同的线程和 `AudioClient` 实例，避免慢速灯光请求阻塞音频分块发送；两个播放组合共用一个串行音频线程，不能同时播放。程序不发布运动或模式切换指令。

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
│   └── right_hand_wave_v4.csv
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

预期看到 `Decoder self-test passed`。该功能包的可执行程序须在目标设备 PC2 上编译，不能用笔记本的 `build-laptop` 目录替代。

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

预期结果为 `100% tests passed`，或直接运行时显示 `Decoder self-test passed: R1+B, LX=0.500, F1+Y`。测试使用模拟字节验证遥控器字段、F1+Y 按键组合和按下沿逻辑，不检查网卡、DDS 发现或机器人状态。

## 轨迹录入与离线测试

`remote_control` 从 `trajectories/right_hand_wave_v4.csv` 读取 29 个全身关节列中的双臂与腰部 17 个关节。轨迹 CSV 需要包含 `time_s` 和关节角度列，角度单位为度，时间从 0 开始并按 20 ms 等间隔递增。轨迹帧数决定播放时长，状态栏会按帧数显示时长。预览和自检只在本机离线运行，不连接或驱动机器人。

把动作编辑器导出的新 CSV 复制到运行程序使用的 V4 文件。结果目录会单独保存本次输入快照，因此下一次更新不会覆盖已有测试记录：

```bash
cd /home/zxc/unitree_function_test
cp "/home/zxc/unitree_g1_dance_editor/动作工程/右手挥手20秒V4/右手挥手20秒V4/trajectory.csv" trajectories/right_hand_wave_v4.csv
```

创建以时间戳命名的独立测试目录并复制本次输入快照。随后编译、自检、离线预览并生成角度图、角速度图和测试摘要。命令日志也保存在同一目录：

```bash
set -e
STAMP=$(date +%Y%m%d_%H%M%S_%3N)
RESULT_DIR="result/trajectory_${STAMP}"
mkdir -p "$RESULT_DIR"
cp trajectories/right_hand_wave_v4.csv "$RESULT_DIR/trajectory.csv"
cmake --build build-laptop --target remote_control --parallel 2
./build-laptop/bin/remote_control --self-test > "$RESULT_DIR/self_test.log" 2>&1
ctest --test-dir build-laptop --output-on-failure > "$RESULT_DIR/ctest.log" 2>&1
(cd "$RESULT_DIR" && ../../build-laptop/bin/remote_control --preview-wave)
/usr/bin/python3 scripts/plot_wave_preview.py "$RESULT_DIR"
```

测试目录包含输入 `trajectory.csv`、程序导出的 `wave_target_angles_*.csv` 和 `wave_target_angular_velocity_*.csv`、对应 PNG 曲线图、`test_summary.txt`、`self_test.log` 和 `ctest.log`。绘图脚本会校验输入时间戳、导出角度和源轨迹的一致性，并检查导出的角速度与 20 ms 中心差分结果。若轨迹 CSV 不存在、关节列缺失、时间戳不从零开始或采样间隔不是 20 ms，程序会报错退出。PC2 测试前先把更新后的 `trajectories/` 和 `scripts/` 随源码同步，再将构建目录换成 `build-pc2`，并使用该机可用的 Python 3、NumPy 和 Matplotlib 运行绘图脚本。

## 运行

启动前确认连接机器人使用的接口名称和网段。笔记本上可以查询接口和地址：

```bash
ip -br link
ip -4 addr
```

笔记本通过有线直连 G1 时，使用连接机器人的物理网卡，例如：

```bash
./build-laptop/bin/remote_control enp8s0
```

笔记本通过与机器人同一 Wi-Fi 网络接收 DDS 时，使用实际连接 Wi-Fi 的接口，例如：

```bash
./build-laptop/bin/remote_control wlp0s20f3
```

在 PC2 上运行时，参数应填写 PC2 连接 G1 的 DDS 网口名称，例如：

```bash
./build-pc2/bin/remote_control eth0 0 0 0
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

同时按下 F1+A 切换为黄色，再松开并按一次 F1+A 熄灭灯带。该程序默认恢复色为熄灭，不带恢复色参数。

运行程序时可在第二个终端或 SSH 会话中使用 `./ps`（或 `ps`、`pgrep -af remote_control`）查看进程。退出程序按 `Ctrl+C`。

上述接口名仅为本机示例。运行中按 `Ctrl+C` 退出。程序每 100 毫秒更新页面，显示 DDS 状态、tick、模式号、数据新鲜度、当前按下的按键、摇杆位置和灯光状态。

### F1+Y 灯光切换

F1 和 Y 同时按下时触发一次灯光切换。保持组合键按住不会重复触发，松开后再次同时按下才会触发下一次。黄色使用 RGB `(255, 255, 0)`。程序按官方要求将两次 `LedControl` 调用间隔保持在 200 毫秒以上。此接口控制 G1 上身 RGB 灯带，官方文档要求 `vui_service` 至少为 2.0.3.8 且 `vui module` 至少为 2.0.0.3。

官方 `AudioClient` 提供设置 RGB 灯带颜色的 `LedControl`，没有读取当前灯色的接口。因此程序不能自动获知启动前的实际颜色。默认恢复色为熄灭 `(0, 0, 0)`。如果机器人当前灯带颜色是蓝色，启动时将蓝色作为恢复色传入：

```bash
./build-laptop/bin/remote_control wlp0s20f3 0 0 255
```

命令格式为 `<网卡名> <恢复色R> <恢复色G> <恢复色B>`，每个颜色分量范围是 0 到 255。PC2 使用相同参数格式：

```bash
./build-pc2/bin/remote_control eth0 0 0 255
```

恢复色参数应与按下组合键之前灯带正在显示的颜色相同。若其它程序同时控制灯带，当前程序无法感知它们修改的颜色。

### 精简灯光测试程序

`remote_control_test` 单独订阅 `rt/lowstate`，只响应 F1+A。每次按下组合键的边沿切换灯带黄灯/熄灭，按住时不会重复触发。它不包含 F1+Y、F1+B、F1+X 或音频播放代码。

离线测试按键识别，不连接机器人：

```bash
./build-pc2/bin/remote_control_test --self-test
```

在笔记本上运行时，将命令路径改为 `./build-laptop/bin/remote_control_test` 并传入连接 DDS 的接口名。运行真机程序会实际改变 G1 RGB 灯带。

### F1+B 语音播报

同时按下 F1 和 B 开始播放 `voice/京能数产_年会机器人介绍.wav`，播报期间灯带由独立灯光线程循环红、绿、蓝，播报结束后恢复为黄色。播报过程中再次按 F1+B 会请求停止。音频 WAV 必须随项目同步到 PC2 的 `voice/` 目录。语音播放线程负责 `SetVolume`、`PlayStream` 和 `PlayStop`，灯光线程单独调用 `LedControl`。

同时按下 F1 和 X 也会独立启停同一段年会介绍音频。F1+X 不触发 F1+B 的播报灯光循环，播报过程中再次按 F1+X 会请求停止。机器人只有一个音频播放服务，同一时间只处理一组播放请求；F1+B 播放期间按 F1+X 不会抢占或打断当前播放，反之亦然。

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

传入的接口名与当前系统接口不匹配。使用 `ip -br link` 查询实际名称，再把该名称作为程序参数。若 SDK 运行环境设置了 `CYCLONEDDS_URI`，检查其中选择的网卡是否和命令参数一致。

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
