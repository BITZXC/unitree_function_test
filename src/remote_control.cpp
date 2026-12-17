#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <limits.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <termios.h>
#include <poll.h>
#include <vector>

#include <unitree/dds_wrapper/common/unitree_joystick.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

#if defined(__unix__) || defined(__APPLE__)
#include <unistd.h>
#endif

namespace
{
using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using SportModeState = unitree_hg::msg::dds_::SportModeState_;
using RemoteData = unitree::common::REMOTE_DATA_RX;

constexpr std::size_t kWaistYawIndex = 12;
constexpr std::size_t kWaistRollIndex = 13;
constexpr std::size_t kWaistPitchIndex = 14;
// 顺序与 g1_arm7_sdk_dds_example.cpp 一致，双臂各 7 轴，加腰部 3 轴。
constexpr std::array<std::size_t, 17> kArmJointIndices = {
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28,
    kWaistYawIndex, kWaistRollIndex, kWaistPitchIndex};
constexpr std::size_t kArmWeightIndex = 29;
constexpr auto kArmControlPeriod = std::chrono::milliseconds(20);
constexpr double kArmControlDt = std::chrono::duration<double>(kArmControlPeriod).count();
constexpr double kRadiansPerDegree = 0.017453292519943295;
constexpr double kResetMaxSpeed = 0.5;
constexpr auto kModeStateMaxAge = std::chrono::milliseconds(250);
using ArmPositions = std::array<float, kArmJointIndices.size()>;
constexpr std::array<const char*, kArmJointIndices.size()> kArmJointNames = {
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"};
constexpr auto kWaistYawSlot = kArmJointNames.size() - 3;
constexpr auto kWaistRollSlot = kArmJointNames.size() - 2;
constexpr auto kWaistPitchSlot = kArmJointNames.size() - 1;
static_assert(kArmJointIndices[kWaistYawSlot] == kWaistYawIndex);
static_assert(kArmJointIndices[kWaistRollSlot] == kWaistRollIndex);
static_assert(kArmJointIndices[kWaistPitchSlot] == kWaistPitchIndex);

constexpr std::array<const char*, 16> kButtonNames = {
    "R1", "L1", "START", "SELECT", "R2", "L2", "F1", "F2",
    "A", "B", "X", "Y", "UP", "RIGHT", "DOWN", "LEFT"};

struct RemoteSnapshot
{
    uint32_t tick = 0;
    uint8_t mode = 0;
    uint32_t fsm_id = 0;
    bool fsm_state_live = false;
    uint16_t buttons = 0;
    float lx = 0.0f;
    float ly = 0.0f;
    float rx = 0.0f;
    float ry = 0.0f;
    float l2 = 0.0f;
    bool remote_bytes_nonzero = false;
    ArmPositions arm_positions{};
    ArmPositions arm_velocities{};
    std::chrono::steady_clock::time_point received_at{};
};

struct RobotModeSnapshot
{
    uint32_t fsm_id = 0;
    bool received = false;
    std::chrono::steady_clock::time_point updated_at{};
};

struct RgbColor
{
    uint8_t red = 0;
    uint8_t green = 0;
    uint8_t blue = 0;
};

std::atomic<bool> g_running{true};
std::atomic<bool> g_announcement_requested{false};
std::atomic<bool> g_announcement_stop_requested{false};

struct WorkerThreads
{
    std::thread announcement;
    std::thread led;
    std::thread arm;
    std::thread mode;

    // 析构时广播停止标志并等待所有工作线程退出，保证引用状态仍然有效。
    ~WorkerThreads()
    {
        g_running.store(false);
        for (std::thread* worker : {&announcement, &led, &arm, &mode})
        {
            if (worker->joinable()) worker->join();
        }
    }
};

constexpr uint16_t kF1Mask = 1u << 6;
constexpr uint16_t kStartMask = 1u << 2;
constexpr uint16_t kBMask = 1u << 9;
constexpr auto kMinimumLedCallInterval = std::chrono::milliseconds(250);
constexpr char kAnnouncementApp[] = "annual_meeting_intro";
constexpr size_t kAudioChunkSize = 96000;
constexpr auto kAudioChunkSendInterval = std::chrono::seconds(1);
constexpr auto kLedColorDuration = std::chrono::milliseconds(500);

enum class InputMode { Gamepad, Keyboard };

struct AppConfig
{
    std::string network_interface = "eth0";
    int audio_volume = 40;
    InputMode input_mode = InputMode::Gamepad;
    std::filesystem::path audio_path = "voice/京能数产_年会机器人介绍.wav";
    std::filesystem::path trajectory_path = "trajectories/right_hand_wave_v4.csv";
};

// 每次调用最多等待 100 ms 并返回一个按键；非终端输入返回空值。
char read_keyboard_key()
{
#if defined(__unix__) || defined(__APPLE__)
    if (!isatty(STDIN_FILENO)) return '\0';
    termios original{};
    if (tcgetattr(STDIN_FILENO, &original) != 0) return '\0';
    termios raw = original;
    raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    pollfd input{STDIN_FILENO, POLLIN, 0};
    const int ready = poll(&input, 1, 100);
    char key = '\0';
    if (ready > 0 && (input.revents & POLLIN) != 0) std::cin.get(key);
    tcsetattr(STDIN_FILENO, TCSANOW, &original);
    return key;
#else
    return '\0';
#endif
}

// 收到终止信号时设置运行标志，工作线程会据此退出。
void handle_signal(int)
{
    g_running.store(false);
}

// 加载 key=value 配置。相对资源路径以配置文件目录为基准，缺省文件位置为可执行文件旁。
// 输入 config_path 可指定配置文件，返回成功解析且通过基本校验的配置。
AppConfig load_config(const std::filesystem::path& config_path)
{
    AppConfig config;
    std::ifstream input(config_path);
    if (!input)
    {
        throw std::runtime_error("Cannot open config: " + config_path.string());
    }
    std::string line;
    std::size_t line_number = 0;
    while (std::getline(input, line))
    {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        const auto first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) continue;
        const auto equals = line.find('=', first);
        if (equals == std::string::npos)
            throw std::runtime_error("Expected key=value in config line " + std::to_string(line_number));
        const auto key_end = line.find_last_not_of(" \t", equals - 1);
        const auto value_start = line.find_first_not_of(" \t", equals + 1);
        const std::string key = line.substr(first, key_end - first + 1);
        const std::string value = value_start == std::string::npos ? "" :
            line.substr(value_start, line.find_last_not_of(" \t\r\n") - value_start + 1);
        if (key == "network_interface") config.network_interface = value;
        else if (key == "audio_volume")
        {
            std::size_t consumed = 0;
            try { config.audio_volume = std::stoi(value, &consumed); }
            catch (const std::exception&) { throw std::runtime_error("Invalid audio_volume in config"); }
            if (consumed != value.size() || config.audio_volume < 0 || config.audio_volume > 100)
                throw std::runtime_error("audio_volume must be an integer from 0 to 100");
        }
        else if (key == "input_mode")
        {
            if (value == "gamepad") config.input_mode = InputMode::Gamepad;
            else if (value == "keyboard") config.input_mode = InputMode::Keyboard;
            else throw std::runtime_error("input_mode must be gamepad or keyboard");
        }
        else if (key == "audio_path") config.audio_path = value;
        else if (key == "trajectory_path") config.trajectory_path = value;
        else throw std::runtime_error("Unknown config key: " + key);
    }
    if (config.network_interface.empty() || config.audio_path.empty() || config.trajectory_path.empty())
        throw std::runtime_error("network_interface, audio_path and trajectory_path must not be empty");
    const auto base = std::filesystem::absolute(config_path).parent_path();
    const auto resolve_resource = [&base](const std::filesystem::path& resource) {
        if (resource.is_absolute()) return resource;
        for (auto directory = base; !directory.empty(); directory = directory.parent_path())
        {
            const auto candidate = directory / resource;
            if (std::filesystem::exists(candidate)) return candidate;
            if (directory == directory.parent_path()) break;
        }
        return base / resource;
    };
    config.audio_path = resolve_resource(config.audio_path);
    config.trajectory_path = resolve_resource(config.trajectory_path);
    return config;
}

// 判断遥控器位图中 F1 与 B 是否同时按下。buttons 为解码后的按键位图。
// 输入按键位图，返回 F1 与 B 是否同时按下。
bool is_f1_b_pressed(uint16_t buttons)
{
    return (buttons & (kF1Mask | kBMask)) == (kF1Mask | kBMask);
}

// 判断遥控器位图中 F1 与 START 是否同时按下。buttons 为解码后的按键位图。
// 输入按键位图，返回 F1 与 START 是否同时按下。
bool is_f1_start_pressed(uint16_t buttons)
{
    return (buttons & (kF1Mask | kStartMask)) == (kF1Mask | kStartMask);
}

// 输入机器人 FSM 编号，返回手臂动作允许的模式判定。
bool is_supported_arm_fsm(uint32_t fsm_id)
{
    return fsm_id == 4 || fsm_id == 500 || fsm_id == 501;
}

// 输入机器型号模式编号，返回其腰部 roll/pitch 轴是否可由轨迹控制。
bool supports_waist_roll_pitch(uint8_t machine_mode)
{
    // Unitree G1 URDF/MJCF machine types with an unlocked three-axis waist.
    switch (machine_mode)
    {
        case 2:
        case 5:
        case 11:
        case 13:
        case 15:
        case 18:
            return true;
        default:
            return false;
    }
}

// 输入模式快照与当前时刻，返回快照是否已接收且未过期。
bool is_fsm_state_fresh(const RobotModeSnapshot& mode,
                        std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
{
    return mode.received && now >= mode.updated_at && now - mode.updated_at <= kModeStateMaxAge;
}

// 输入模式快照与当前时刻，返回该模式是否允许启动手臂控制。
bool is_arm_mode_allowed(const RobotModeSnapshot& mode,
                         std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
{
    return is_fsm_state_fresh(mode, now) && is_supported_arm_fsm(mode.fsm_id);
}

// 输入 DDS 与 RPC 模式快照，返回较新且有效的数据源快照。
RobotModeSnapshot select_robot_mode(const RobotModeSnapshot& dds_mode,
                                    const RobotModeSnapshot& rpc_mode,
                                    std::chrono::steady_clock::time_point now)
{
    if (is_fsm_state_fresh(dds_mode, now)) return dds_mode;
    if (rpc_mode.updated_at >= dds_mode.updated_at && is_fsm_state_fresh(rpc_mode, now))
    {
        return rpc_mode;
    }
    return dds_mode;
}

// 输入本次和上次按键状态，返回是否刚从松开变为按下。
bool is_rising_edge(bool pressed, bool was_pressed)
{
    return pressed && !was_pressed;
}

// 等待截止时刻或停止请求，返回等待期间程序是否仍应继续。
bool wait_until(std::chrono::steady_clock::time_point deadline,
                const std::atomic<bool>& stop_requested)
{
    while (g_running.load() && !stop_requested.load() && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return g_running.load() && !stop_requested.load();
}

// 输入 4 个小端字节，返回对应的无符号 32 位整数。
uint32_t read_u32_le(const std::array<uint8_t, 4>& bytes)
{
    return static_cast<uint32_t>(bytes[0]) |
           (static_cast<uint32_t>(bytes[1]) << 8) |
           (static_cast<uint32_t>(bytes[2]) << 16) |
           (static_cast<uint32_t>(bytes[3]) << 24);
}

// 输入 WAV 路径，输出 PCM 数据、采样率和声道数；格式无效或文件不可读时返回 false。
bool load_pcm_wave(const std::string& path, std::vector<uint8_t>& pcm,
                   int32_t& sample_rate, int8_t& channels)
{
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        return false;
    }
    std::array<char, 4> tag{};
    std::array<uint8_t, 4> size_bytes{};
    file.read(tag.data(), 4);
    if (!file || std::string(tag.data(), 4) != "RIFF") return false;
    file.read(reinterpret_cast<char*>(size_bytes.data()), 4);
    file.read(tag.data(), 4);
    if (!file || std::string(tag.data(), 4) != "WAVE") return false;

    bool format_found = false;
    bool data_found = false;
    uint16_t format = 0;
    uint16_t channel_count = 0;
    uint16_t bits_per_sample = 0;
    uint32_t rate = 0;
    while (file && !data_found)
    {
        file.read(tag.data(), 4);
        file.read(reinterpret_cast<char*>(size_bytes.data()), 4);
        if (!file) break;
        const uint32_t chunk_size = read_u32_le(size_bytes);
        const std::string chunk_tag(tag.data(), 4);
        if (chunk_tag == "fmt ")
        {
            std::vector<uint8_t> chunk(chunk_size);
            file.read(reinterpret_cast<char*>(chunk.data()), chunk_size);
            if (!file || chunk.size() < 16) return false;
            format = static_cast<uint16_t>(chunk[0] | (chunk[1] << 8));
            channel_count = static_cast<uint16_t>(chunk[2] | (chunk[3] << 8));
            rate = read_u32_le({chunk[4], chunk[5], chunk[6], chunk[7]});
            bits_per_sample = static_cast<uint16_t>(chunk[14] | (chunk[15] << 8));
            format_found = true;
        }
        else if (chunk_tag == "data")
        {
            if (!format_found || chunk_size == 0) return false;
            pcm.resize(chunk_size);
            file.read(reinterpret_cast<char*>(pcm.data()), chunk_size);
            data_found = static_cast<bool>(file);
        }
        else
        {
            file.seekg(chunk_size, std::ios::cur);
        }
        if ((chunk_size & 1u) != 0) file.seekg(1, std::ios::cur);
    }
    if (!data_found || format != 1 || bits_per_sample != 16 || channel_count == 0 || rate == 0)
    {
        return false;
    }
    sample_rate = static_cast<int32_t>(rate);
    channels = static_cast<int8_t>(channel_count);
    return true;
}

// 通过 AudioClient 播放 PCM WAV，按停止标志终止，并通过互斥量更新状态文本。
// 输入 client/path/app/trigger/volume 决定 RPC 与音源，stop_requested 控制停止请求。
void run_announcement(unitree::robot::g1::AudioClient& client, const std::string& announcement_path,
                      const char* app_name, const char* trigger_name,
                      const std::atomic<bool>& stop_requested,
                      std::string& status, std::mutex& status_mutex, int audio_volume)
{
    int32_t sample_rate = 0;
    int8_t channels = 0;
    std::vector<uint8_t> pcm;
    if (!load_pcm_wave(announcement_path, pcm, sample_rate, channels) || channels != 1)
    {
        const std::string error = "announcement WAV format error";
        { std::lock_guard<std::mutex> lock(status_mutex); status = error; }
        std::cerr << error << std::endl;
        return;
    }

    const int32_t volume_result = client.SetVolume(audio_volume);
    if (volume_result != 0)
    {
        const std::string error = "SetVolume failed, code=" + std::to_string(volume_result);
        { std::lock_guard<std::mutex> lock(status_mutex); status = error; }
        std::cerr << error << std::endl;
        return;
    }

    const std::string stream_id = std::to_string(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    const auto playback_duration = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(
            static_cast<double>(pcm.size()) / (sample_rate * channels * 2.0)));
    std::chrono::steady_clock::time_point playback_deadline{};
    size_t offset = 0;
    bool playback_started = false;
    bool failed = false;
    { std::lock_guard<std::mutex> lock(status_mutex);
      status = std::string(trigger_name) + " playing at " + std::to_string(audio_volume) + "%"; }

    while (offset < pcm.size() && g_running.load() && !stop_requested.load())
    {
        const size_t count = std::min(kAudioChunkSize, pcm.size() - offset);
        std::vector<uint8_t> chunk(pcm.begin() + offset, pcm.begin() + offset + count);
        const int32_t play_result = client.PlayStream(app_name, stream_id, chunk);
        if (play_result != 0)
        {
            const std::string error = "audio stream failed, code=" + std::to_string(play_result);
            { std::lock_guard<std::mutex> lock(status_mutex); status = error; }
            std::cerr << error << std::endl;
            failed = true;
            break;
        }
        if (!playback_started)
        {
            playback_deadline = std::chrono::steady_clock::now() + playback_duration;
            playback_started = true;
        }
        offset += count;
        if (offset < pcm.size() &&
            !wait_until(std::chrono::steady_clock::now() + kAudioChunkSendInterval,
                        stop_requested))
        {
            break;
        }
    }

    if (playback_started && !failed && g_running.load() && !stop_requested.load())
    {
        wait_until(playback_deadline, stop_requested);
    }

    if (playback_started)
    {
        client.PlayStop(app_name);
    }
    {
        std::lock_guard<std::mutex> lock(status_mutex);
        if (!failed)
        {
            status = std::string(trigger_name) +
                (stop_requested.load() ? " stopped" : " finished");
        }
    }
    if (failed)
    {
        std::lock_guard<std::mutex> lock(status_mutex);
        std::cerr << "Announcement ended after an RPC error; " << status << std::endl;
    }
}

enum class ArmControlPhase { Motion, Hold };

// 输入 CSV 行，返回按逗号拆分的字段列表并去掉 Windows 行尾符。
std::vector<std::string> csv_fields(std::string line)
{
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::istringstream row(line);
    std::vector<std::string> fields;
    for (std::string field; std::getline(row, field, ',');)
    {
        fields.push_back(std::move(field));
    }
    return fields;
}

// 输入轨迹 CSV 路径，返回按 20 ms 采样的 17 关节弧度轨迹；格式错误时抛出异常。
std::vector<ArmPositions> load_wave(const std::filesystem::path& path)
{
    std::ifstream input(path);
    std::string line;
    if (!std::getline(input, line)) throw std::runtime_error("Cannot read " + path.string());
    const auto headers = csv_fields(line);
    const auto column = [&](const std::string& name) {
        const auto it = std::find(headers.begin(), headers.end(), name);
        if (it == headers.end()) throw std::runtime_error("Missing CSV column: " + name);
        return static_cast<std::size_t>(it - headers.begin());
    };
    const auto time_column = column("time_s");
    std::array<std::size_t, kArmJointNames.size()> columns{};
    for (std::size_t joint = 0; joint < columns.size(); ++joint)
    {
        columns[joint] = column(std::string(kArmJointNames[joint]) + "_deg");
    }
    std::vector<ArmPositions> wave;
    while (std::getline(input, line))
    {
        const auto fields = csv_fields(line);
        const auto number = [&](std::size_t index) {
            const auto& field = fields.at(index);
            std::size_t consumed = 0;
            const double value = std::stod(field, &consumed);
            if (consumed != field.size() || !std::isfinite(value))
                throw std::runtime_error("Invalid number on CSV line " + std::to_string(wave.size() + 2));
            return value;
        };
        if (std::abs(number(time_column) - wave.size() * kArmControlDt) > 1e-6)
            throw std::runtime_error("Expected 20 ms CSV timestamps starting at zero");
        ArmPositions positions{};
        for (std::size_t joint = 0; joint < positions.size(); ++joint)
        {
            positions[joint] = static_cast<float>(number(columns[joint]) * kRadiansPerDegree);
            if (!std::isfinite(positions[joint])) throw std::runtime_error("Invalid joint position");
        }
        wave.push_back(positions);
    }
    if (input.bad() || wave.size() < 2) throw std::runtime_error("Incomplete trajectory CSV");
    return wave;
}

enum class MotionStage { Reset, Playback, Return };

struct MotionSample
{
    MotionStage stage;
    ArmPositions positions;
};

// 输入动作轨迹和起始姿态，返回包含平滑复位、播放及回到首帧的采样序列。
std::vector<MotionSample> make_wave_sequence(const std::vector<ArmPositions>& wave,
                                            const ArmPositions& start)
{
    std::vector<MotionSample> samples{{MotionStage::Reset, start}};
    const auto transition = [&](const ArmPositions& from, const ArmPositions& to, MotionStage stage) {
        double distance = 0.0;
        for (std::size_t joint = 0; joint < from.size(); ++joint)
        {
            if (!std::isfinite(from[joint])) throw std::runtime_error("Invalid starting joint position");
            distance = std::max(distance, std::abs(static_cast<double>(to[joint]) - from[joint]));
        }
        // The quintic blend has a peak slope of 1.875.
        const auto steps = static_cast<std::size_t>(std::ceil(
            std::max(2.0, 1.875 * distance / kResetMaxSpeed) / kArmControlDt));
        for (std::size_t step = 1; step < steps; ++step)
        {
            const double t = static_cast<double>(step) / steps;
            const double blend = t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
            ArmPositions positions{};
            for (std::size_t joint = 0; joint < from.size(); ++joint)
                positions[joint] = static_cast<float>(from[joint] + (to[joint] - from[joint]) * blend);
            samples.push_back({stage, positions});
        }
        samples.push_back({stage, to});
    };
    transition(start, wave.front(), MotionStage::Reset);
    samples.back().stage = MotionStage::Playback;
    for (auto row = std::next(wave.begin()); row != wave.end(); ++row)
        samples.push_back({MotionStage::Playback, *row});
    transition(wave.back(), wave.front(), MotionStage::Return);
    return samples;
}

// 返回本地时间加毫秒组成的文件名时间戳。
std::string run_timestamp()
{
    const auto now = std::chrono::system_clock::now();
    const auto seconds = std::chrono::system_clock::to_time_t(now);
    const auto local = *std::localtime(&seconds);
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count() % 1000;
    std::ostringstream label;
    label << std::put_time(&local, "%Y%m%d_%H%M%S") << '_' << std::setw(3) << std::setfill('0') << milliseconds;
    return label.str();
}

// 向输出流写入所有关节名及指定列后缀。
void write_joint_columns(std::ostream& file, const char* suffix)
{
    for (const char* joint : kArmJointNames) file << ',' << joint << suffix;
}

// 向输出流写入弧度数组对应的角度值。
void write_degree_values(std::ostream& file, const ArmPositions& values)
{
    for (float value : values) file << ',' << value / kRadiansPerDegree;
}

// 输入轨迹并在当前目录导出目标角度和角速度预览 CSV。
void export_wave_preview(const std::vector<ArmPositions>& wave)
{
    const auto samples = make_wave_sequence(wave, ArmPositions{});
    const auto stamp = run_timestamp();
    const auto angle_path = "wave_target_angles_" + stamp + ".csv";
    const auto velocity_path = "wave_target_angular_velocity_" + stamp + ".csv";
    std::ofstream angles(angle_path);
    std::ofstream velocities(velocity_path);
    angles.exceptions(std::ios::failbit | std::ios::badbit);
    velocities.exceptions(std::ios::failbit | std::ios::badbit);
    angles << "time_s";
    velocities << "time_s";
    write_joint_columns(angles, "_deg");
    write_joint_columns(velocities, "_deg_s");
    angles << '\n' << std::fixed << std::setprecision(6);
    velocities << '\n' << std::fixed << std::setprecision(6);
    for (std::size_t i = 0; i < samples.size(); ++i)
    {
        angles << i * kArmControlDt;
        velocities << i * kArmControlDt;
        ArmPositions speed{};
        if (i > 0 && i + 1 < samples.size())
        {
            for (std::size_t joint = 0; joint < speed.size(); ++joint)
                speed[joint] = (samples[i + 1].positions[joint] - samples[i - 1].positions[joint]) /
                               (2.0 * kArmControlDt);
        }
        write_degree_values(angles, samples[i].positions);
        write_degree_values(velocities, speed);
        angles << '\n';
        velocities << '\n';
    }
    angles.close();
    velocities.close();
    std::cout << angle_path << '\n' << velocity_path << '\n';
}

// 将 17 关节位置、增益和控制权重写入 LowCmd，不负责发布消息。
void set_arm_positions(LowCmd& command, const ArmPositions& positions,
                       ArmControlPhase phase)
{
    for (std::size_t index = 0; index < positions.size(); ++index)
    {
        const auto joint = kArmJointIndices[index];
        auto& motor = command.motor_cmd().at(joint);
        motor.q(positions[index]);
        motor.dq(0.f);
        float kp = 60.f;
        float kd = 1.5f;
        if (phase == ArmControlPhase::Motion)
        {
            switch (joint)
            {
                case kWaistYawIndex:
                    kp = 100.f;//200
                    kd = 2.0f;//3
                    break;
                case kWaistRollIndex:
                case kWaistPitchIndex:
                    kp = 100.f;//150
                    kd = 2.0f;//2
                    break;
            }
        }
        motor.kp(kp);
        motor.kd(kd);
        motor.tau(0.f);
    }
    command.motor_cmd().at(kArmWeightIndex).q(1.f);
}

// 设置关节命令并发布到 rt/arm_sdk，发布失败时抛出异常。
void write_arm_positions(unitree::robot::ChannelPublisher<LowCmd>& publisher,
                         LowCmd& command, const ArmPositions& positions,
                         ArmControlPhase phase)
{
    set_arm_positions(command, positions, phase);
    if (!publisher.Write(command))
    {
        throw std::runtime_error("rt/arm_sdk publish failed");
    }
}

// 按轨迹控制手臂并记录反馈；输入回调提供最新状态、模式许可和中止请求。
void run_arm_motion(unitree::robot::ChannelPublisher<LowCmd>& publisher,
                    LowCmd& command, const std::vector<ArmPositions>& wave,
                    const ArmPositions& start_positions,
                    const std::function<RemoteSnapshot()>& read_snapshot,
                    const std::function<bool()>& mode_allowed,
                    const std::atomic<bool>& stop_requested,
                    std::string& status, std::mutex& status_mutex)
{
    const auto samples = make_wave_sequence(wave, start_positions);
    std::ostringstream playback_status;
    playback_status << "playing V4 (" << std::fixed << std::setprecision(2)
                    << (wave.size() - 1) * kArmControlDt << " s)";
    const auto path = "wave_measured_" + run_timestamp() + ".csv";
    std::ofstream log(path);
    log.exceptions(std::ios::failbit | std::ios::badbit);
    log << "time_s,lowstate_tick";
    write_joint_columns(log, "_deg");
    write_joint_columns(log, "_deg_s");
    log << '\n' << std::fixed << std::setprecision(6);
    const auto started = std::chrono::steady_clock::now();
    MotionStage previous = MotionStage::Return;
    for (const auto& sample : samples)
    {
        if (!g_running.load() || stop_requested.load() || !mode_allowed()) break;
        const auto feedback = read_snapshot();
        const auto now = std::chrono::steady_clock::now();
        if (now - feedback.received_at > kModeStateMaxAge)
            throw std::runtime_error("rt/lowstate is stale");
        if (!supports_waist_roll_pitch(feedback.mode))
            throw std::runtime_error("V4 requires the 29-DoF arm and waist joints");
        if (sample.stage != previous)
        {
            std::lock_guard<std::mutex> lock(status_mutex);
            switch (sample.stage)
            {
                case MotionStage::Reset: status = "resetting to V4 first frame"; break;
                case MotionStage::Playback: status = playback_status.str(); break;
                case MotionStage::Return: status = "returning to V4 first frame"; break;
            }
            previous = sample.stage;
        }
        write_arm_positions(publisher, command, sample.positions, ArmControlPhase::Motion);
        log << std::chrono::duration<double>(feedback.received_at - started).count()
            << ',' << feedback.tick;
        write_degree_values(log, feedback.arm_positions);
        write_degree_values(log, feedback.arm_velocities);
        log << '\n';
        std::this_thread::sleep_until(now + kArmControlPeriod);
    }
    log.close();
    std::cout << "Measured feedback: " << path << std::endl;
}

// 平滑降低手臂控制权重，返回释放命令是否全部成功发布。
bool release_arm_control(unitree::robot::ChannelPublisher<LowCmd>& publisher,
                         LowCmd& command, const std::atomic<bool>& hold_requested,
                         const std::function<bool()>& mode_allowed)
{
    const float start_weight = command.motor_cmd().at(kArmWeightIndex).q();
    if (start_weight == 0.f) return true;

    bool published = true;
    constexpr int release_steps = 100;
    // Ctrl+C 后也完成权重释放，保留最后一帧关节指令。
    for (int step = 1; step < release_steps && mode_allowed(); ++step)
    {
        if (hold_requested.load() && g_running.load()) return published;
        const float phase = static_cast<float>(step) / release_steps;
        command.motor_cmd().at(kArmWeightIndex).q(start_weight * (1.f - phase));
        published = publisher.Write(command) && published;
        std::this_thread::sleep_for(kArmControlPeriod);
    }
    if (mode_allowed() && hold_requested.load() && g_running.load()) return published;
    command.motor_cmd().at(kArmWeightIndex).q(0.f);
    return publisher.Write(command) && published;
}

// 输入 LowState，返回解码后的遥控器、关节状态及接收时刻快照。
RemoteSnapshot decode_remote(const LowState& state)
{
    // SDK 的 REMOTE_DATA_RX 与官方 40 字节 wire format 对齐，可直接从
    // LowState.wireless_remote 拷贝后读取按键、摇杆和 L2 字段。
    RemoteData remote{};
    const auto& bytes = state.wireless_remote();
    static_assert(sizeof(remote.buff) == 40, "Expected 40-byte Unitree remote payload");
    std::memcpy(remote.buff, bytes.data(), sizeof(remote.buff));

    RemoteSnapshot snapshot;
    snapshot.tick = state.tick();
    snapshot.mode = state.mode_machine();
    snapshot.buttons = remote.RF_RX.btn.value;
    snapshot.lx = remote.RF_RX.lx;
    snapshot.ly = remote.RF_RX.ly;
    snapshot.rx = remote.RF_RX.rx;
    snapshot.ry = remote.RF_RX.ry;
    snapshot.l2 = remote.RF_RX.L2;
    for (std::size_t index = 0; index < snapshot.arm_positions.size(); ++index)
    {
        snapshot.arm_positions[index] = state.motor_state().at(kArmJointIndices[index]).q();
        snapshot.arm_velocities[index] = state.motor_state().at(kArmJointIndices[index]).dq();
    }
    snapshot.remote_bytes_nonzero = std::any_of(bytes.begin(), bytes.end(), [](uint8_t byte) {
        return byte != 0;
    });
    snapshot.received_at = std::chrono::steady_clock::now();
    return snapshot;
}

// 输入摇杆值，返回仪表条上的方向符号。
char axis_bar(float value)
{
    if (value > 0.05f) return '+';
    if (value < -0.05f) return '-';
    return '|';
}

// 输入轴标签和值，将单个摇杆条绘制到标准输出。
void draw_axis(const char* label, float value)
{
    const int marker = std::clamp(static_cast<int>((value + 1.0f) * 15.0f), 0, 30);
    std::cout << "  " << std::left << std::setw(3) << label << " [";
    for (int index = 0; index <= 30; ++index)
    {
        if (index == marker)
        {
            std::cout << axis_bar(value);
        }
        else if (index == 15)
        {
            std::cout << '|';
        }
        else
        {
            std::cout << ' ';
        }
    }
    std::cout << "] " << std::showpos << std::fixed << std::setprecision(3)
              << value << std::noshowpos << '\n';
}

// 输入遥控器快照、接收状态和动作状态，刷新终端监视页面。
void draw_page(const RemoteSnapshot& snapshot, bool received, const std::string& led_status,
               const std::string& arm_status)
{
    const auto age = received
        ? std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - snapshot.received_at).count()
        : -1;
    const bool lowstate_live = received && age < 1500;

#if defined(__unix__) || defined(__APPLE__)
    if (isatty(STDOUT_FILENO))
    {
        std::cout << "\033[2J\033[H";
    }
#endif

    std::cout << "G1 REMOTE CONTROL MONITOR\n"
              << "========================================\n"
              << "rt/lowstate: " << (lowstate_live ? "LIVE" : "WAITING / STALE");
    if (received)
    {
        std::cout << "    tick=" << snapshot.tick
                  << "    mode_machine=" << static_cast<unsigned int>(snapshot.mode)
                  << "    fsm_id=";
        if (snapshot.fsm_state_live)
        {
            std::cout << snapshot.fsm_id;
        }
        else
        {
            std::cout << "WAITING / STALE";
        }
        std::cout
                  << "    age=" << age << " ms";
    }
    std::cout << "\n";

    if (!received)
    {
        std::cout << "Waiting for DDS state on the selected interface...\n";
    }
    else if (!snapshot.remote_bytes_nonzero)
    {
        std::cout << "Remote data: all 40 bytes are zero (remote may be off or disconnected)\n";
    }
    else
    {
        std::cout << "Remote data: received\n";
    }

    std::cout << "\nBUTTONS\n-------\n  ";
    bool any_pressed = false;
    for (std::size_t index = 0; index < kButtonNames.size(); ++index)
    {
        if ((snapshot.buttons & (1u << index)) != 0)
        {
            if (any_pressed) std::cout << "  ";
            std::cout << '[' << kButtonNames[index] << ']';
            any_pressed = true;
        }
    }
    if (!any_pressed) std::cout << "(none)";

    std::cout << "\n\nRGB LIGHT STRIP\n---------------\n  " << led_status;
    std::cout << "\n\nARM AND WAIST MOTION (F1+START)\n------------------------------\n  " << arm_status;

    std::cout << "\n\nJOYSTICKS  (range -1.000 .. +1.000)\n-----------------------------------\n";
    draw_axis("LX", snapshot.lx);
    draw_axis("LY", snapshot.ly);
    draw_axis("RX", snapshot.rx);
    draw_axis("RY", snapshot.ry);
    std::cout << "  L2 trigger: " << std::fixed << std::setprecision(3) << snapshot.l2
              << "\n\nF1+B starts/stops audio with RGB flashing.\n"
              << "F1+START in FSM 4, 500, or 501: start, hold position, restart.\n"
              << "Ctrl+C releases arm control and exits.\n"
              << std::flush;
}

// 使用合成消息验证遥控器解码、模式保护、关节映射和轨迹序列，无 DDS 初始化。
int run_self_test()
{
    LowState state;
    auto& bytes = state.wireless_remote();
    bytes.fill(0);
    bytes[2] = 0x01; // R1 bit
    bytes[3] = 0x02; // B bit
    bytes[6] = 0x00;
    bytes[7] = 0x3f; // lx = 0.5 as little-endian float32
    for (std::size_t index = 0; index < state.motor_state().size(); ++index)
    {
        state.motor_state()[index].q(static_cast<float>(index) * 0.01f);
        state.motor_state()[index].dq(static_cast<float>(index) * -0.02f);
    }
    const RemoteSnapshot result = decode_remote(state);
    if (result.buttons != 0x0201 || std::abs(result.lx - 0.5f) > 0.0001f)
    {
        std::cerr << "Decoder self-test failed" << std::endl;
        return 1;
    }
    if (!is_f1_b_pressed(kF1Mask | kBMask) || is_f1_b_pressed(kF1Mask) ||
        !is_f1_start_pressed(kF1Mask | kStartMask) ||
        is_f1_start_pressed(kF1Mask) || is_f1_start_pressed(kStartMask) ||
        !is_rising_edge(true, false) || is_rising_edge(true, true) ||
        is_rising_edge(false, true))
    {
        std::cerr << "F1 combination button test failed" << std::endl;
        return 1;
    }
    const auto now = std::chrono::steady_clock::now();
    const RobotModeSnapshot fsm_4{4, true, now};
    const RobotModeSnapshot fsm_500{500, true, now};
    const RobotModeSnapshot fsm_501{501, true, now};
    const RobotModeSnapshot fsm_1{1, true, now};
    const RobotModeSnapshot no_fsm{};
    const RobotModeSnapshot stale_fsm{500, true, now - kModeStateMaxAge -
                                                     std::chrono::milliseconds(1)};
    if (!is_arm_mode_allowed(fsm_4, now) || !is_arm_mode_allowed(fsm_500, now) ||
        !is_arm_mode_allowed(fsm_501, now) || is_arm_mode_allowed(fsm_1, now) ||
        is_arm_mode_allowed(no_fsm, now) || is_arm_mode_allowed(stale_fsm, now))
    {
        std::cerr << "Arm FSM guard test failed" << std::endl;
        return 1;
    }
    if (!is_arm_mode_allowed(select_robot_mode(no_fsm, fsm_4, now), now) ||
        !is_arm_mode_allowed(select_robot_mode(stale_fsm, fsm_501, now), now) ||
        is_arm_mode_allowed(select_robot_mode(fsm_1, fsm_500, now), now) ||
        is_arm_mode_allowed(select_robot_mode(no_fsm, stale_fsm, now), now))
    {
        std::cerr << "Arm FSM source selection test failed" << std::endl;
        return 1;
    }
    for (const uint8_t mode : {2, 5, 11, 13, 15, 18})
    {
        if (!supports_waist_roll_pitch(mode))
        {
            std::cerr << "Waist roll/pitch unexpectedly disabled for mode_machine="
                      << static_cast<int>(mode) << std::endl;
            return 1;
        }
    }
    for (const uint8_t mode : {0, 1, 3, 4, 6, 9, 10, 12, 14, 16})
    {
        if (supports_waist_roll_pitch(mode))
        {
            std::cerr << "Waist roll/pitch unexpectedly enabled for mode_machine="
                      << static_cast<int>(mode) << std::endl;
            return 1;
        }
    }

    for (std::size_t index = 0; index < result.arm_positions.size(); ++index)
    {
        if (std::abs(result.arm_positions[index] - kArmJointIndices[index] * 0.01f) > 0.0001f ||
            std::abs(result.arm_velocities[index] - kArmJointIndices[index] * -0.02f) > 0.0001f)
        {
            std::cerr << "Arm joint mapping test failed" << std::endl;
            return 1;
        }
    }
    LowCmd command;
    for (const auto phase : {ArmControlPhase::Motion, ArmControlPhase::Hold,
                            ArmControlPhase::Motion})
    {
        set_arm_positions(command, result.arm_positions, phase);
        const auto& yaw = command.motor_cmd().at(kWaistYawIndex);
        const auto& roll = command.motor_cmd().at(kWaistRollIndex);
        const auto& pitch = command.motor_cmd().at(kWaistPitchIndex);
        const bool holding = phase == ArmControlPhase::Hold;
        if (yaw.kp() != (holding ? 60.f : 100.f) || yaw.kd() != (holding ? 1.5f : 2.f) ||
            roll.kp() != (holding ? 60.f : 100.f) || roll.kd() != (holding ? 1.5f : 2.f) ||
            pitch.kp() != roll.kp() || pitch.kd() != roll.kd() ||
            yaw.q() != result.arm_positions[kWaistYawSlot] ||
            roll.q() != result.arm_positions[kWaistRollSlot] ||
            pitch.q() != result.arm_positions[kWaistPitchSlot] ||
            command.motor_cmd().at(kArmWeightIndex).q() != 1.f)
        {
            std::cerr << "Arm motion and hold command test failed" << std::endl;
            return 1;
        }
    }
    ArmPositions first{};
    first[kWaistPitchSlot] = -2.0 * kRadiansPerDegree;
    ArmPositions last = first;
    last[7] = 0.5f;
    const auto samples = make_wave_sequence({first, last}, ArmPositions{});
    if (samples[100].stage != MotionStage::Playback || samples[100].positions != first ||
        samples[101].positions != last || samples.back().positions != first)
    {
        std::cerr << "Wave reset, playback or return test failed" << std::endl;
        return 1;
    }
    std::cout << "Remote decoder, joint mapping and wave sequence self-tests passed" << std::endl;
    return 0;
}
}

int main(int argc, char** argv)
{
    if (argc == 2 && std::string(argv[1]) == "--self-test")
    {
        return run_self_test();
    }
    const auto executable_dir = std::filesystem::canonical("/proc/self/exe").parent_path();
    std::filesystem::path config_path = std::filesystem::current_path() / "remote_control.conf";
    if (!std::filesystem::exists(config_path)) config_path = executable_dir / "remote_control.conf";
    if (argc == 3 && std::string(argv[1]) == "--config") config_path = argv[2];
    else if (argc != 1 && !(argc == 2 && std::string(argv[1]) == "--preview-wave"))
    {
        std::cerr << "Usage: remote_control [--config config_path] [--preview-wave] | --self-test\n";
        return 1;
    }
    if (argc == 2 && std::string(argv[1]) == "--preview-wave")
    {
        try
        {
            const auto path = load_config(config_path).trajectory_path;
            export_wave_preview(load_wave(path));
            return 0;
        }
        catch (const std::exception& error)
        {
            std::cerr << error.what() << std::endl;
            return 1;
        }
    }
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try
    {
        const AppConfig config = load_config(config_path);
        const auto wave = load_wave(config.trajectory_path);
        const std::string announcement_path = config.audio_path.string();
        // Initialize external-PC DDS with domain 0 and the requested interface.
        unitree::robot::ChannelFactory::Instance()->Init(0, config.network_interface);

        // Separate clients and worker threads keep slow LED RPCs off the audio path.
        unitree::robot::g1::AudioClient audio_client;
        audio_client.Init();
        audio_client.SetTimeout(10.0f);
        unitree::robot::g1::AudioClient led_client;
        led_client.Init();
        led_client.SetTimeout(10.0f);
        std::string led_status = "idle";
        std::mutex led_status_mutex;
        std::string announcement_status = "idle";
        std::mutex announcement_status_mutex;
        std::atomic<bool> announcement_active{false};
        unitree::robot::ChannelPublisher<LowCmd> arm_publisher("rt/arm_sdk");
        arm_publisher.InitChannel();
        std::string arm_status = "idle";
        std::mutex arm_status_mutex;
        // The arm status mutex also serializes starting and finishing a run.
        bool arm_requested = false;
        bool arm_active = false;
        std::atomic<bool> arm_hold_requested{false};
        bool arm_holding = false;
        ArmPositions arm_hold_positions{};
        RobotModeSnapshot dds_mode;
        RobotModeSnapshot rpc_mode;
        std::mutex robot_mode_mutex;
        const auto get_robot_mode = [&]() {
            std::lock_guard<std::mutex> lock(robot_mode_mutex);
            return select_robot_mode(dds_mode, rpc_mode, std::chrono::steady_clock::now());
        };
        unitree::robot::g1::LocoClient loco_client;
        loco_client.Init();
        loco_client.SetTimeout(0.1f);
        RemoteSnapshot latest;
        std::mutex snapshot_mutex;
        std::atomic<bool> received{false};
        bool arm_was_pressed = false;
        std::atomic<bool> keyboard_arm_requested{false};
        const bool gamepad_input = config.input_mode == InputMode::Gamepad;
        // 析构时先结束并回收线程，再销毁线程引用的状态和 DDS publisher。
        WorkerThreads workers;
        workers.announcement = std::thread([&]() {
            while (g_running.load())
            {
                if (g_announcement_requested.exchange(false))
                {
                    run_announcement(audio_client, announcement_path,
                                     kAnnouncementApp, "F1+B", g_announcement_stop_requested,
                                     announcement_status, announcement_status_mutex,
                                     config.audio_volume);
                    announcement_active.store(false);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });

        workers.led = std::thread([&]() {
            auto last_led_call = std::chrono::steady_clock::time_point::min();
            auto next_announcement_color = std::chrono::steady_clock::time_point::min();
            std::size_t announcement_color_index = 0;
            bool announcement_was_active = false;
            const std::array<RgbColor, 3> announcement_colors = {
                RgbColor{255, 0, 0}, RgbColor{0, 255, 0}, RgbColor{0, 0, 255}};
            while (g_running.load())
            {
                const auto now = std::chrono::steady_clock::now();
                const bool announcement_is_active = announcement_active.load();
                const bool led_interval_elapsed =
                    last_led_call == std::chrono::steady_clock::time_point::min() ||
                    now - last_led_call >= kMinimumLedCallInterval;
                const bool cycle_announcement_color = announcement_is_active &&
                    now >= next_announcement_color && led_interval_elapsed;
                const bool announcement_just_finished = announcement_was_active &&
                    !announcement_is_active && led_interval_elapsed;
                if (cycle_announcement_color || announcement_just_finished)
                {
                    RgbColor target_color;
                    if (cycle_announcement_color)
                    {
                        target_color = announcement_colors[
                            announcement_color_index++ % announcement_colors.size()];
                        next_announcement_color = now + kLedColorDuration;
                    }
                    else target_color = RgbColor{255, 255, 0};

                    const int32_t result = led_client.LedControl(
                        target_color.red, target_color.green, target_color.blue);
                    last_led_call = std::chrono::steady_clock::now();
                    std::lock_guard<std::mutex> status_lock(led_status_mutex);
                    if (result == 0)
                    {
                        if (cycle_announcement_color)
                        {
                            led_status = "announcement RGB (" +
                                std::to_string(target_color.red) + "," +
                                std::to_string(target_color.green) + "," +
                                std::to_string(target_color.blue) + ")";
                        }
                        else led_status = "yellow (255,255,0)";
                    }
                    else
                    {
                        led_status = "RPC failed, code=" + std::to_string(result);
                    }
                }
                announcement_was_active = announcement_is_active;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        });

        auto mode_subscriber =
            std::make_shared<unitree::robot::ChannelSubscriber<SportModeState>>("rt/sportmodestate");
        mode_subscriber->InitChannel([&dds_mode, &robot_mode_mutex](const void* data) {
            const auto& state = *static_cast<const SportModeState*>(data);
            std::lock_guard<std::mutex> lock(robot_mode_mutex);
            dds_mode = {state.fsm_id(), true, std::chrono::steady_clock::now()};
        });
        workers.mode = std::thread([&]() {
            while (g_running.load())
            {
                const auto query_started_at = std::chrono::steady_clock::now();
                bool dds_fresh;
                {
                    std::lock_guard<std::mutex> lock(robot_mode_mutex);
                    dds_fresh = is_fsm_state_fresh(dds_mode);
                }
                if (!dds_fresh)
                {
                    int fsm_id = -1;
                    bool success = false;
                    try
                    {
                        success = loco_client.GetFsmId(fsm_id) == 0 && fsm_id >= 0;
                    }
                    catch (const std::exception& error)
                    {
                        std::cerr << "GetFsmId failed: " << error.what() << std::endl;
                    }
                    std::lock_guard<std::mutex> lock(robot_mode_mutex);
                    rpc_mode = success
                        ? RobotModeSnapshot{static_cast<uint32_t>(fsm_id), true, query_started_at}
                        : RobotModeSnapshot{};
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
        });

        auto subscriber = std::make_shared<unitree::robot::ChannelSubscriber<LowState>>("rt/lowstate");

        subscriber->InitChannel([&latest, &snapshot_mutex, &received,
                                 &announcement_active, &arm_requested, &arm_active,
                                 &arm_hold_requested, &arm_holding, &arm_hold_positions,
                                 &arm_was_pressed, &get_robot_mode,
                                 &arm_status, &arm_status_mutex, gamepad_input](const void* data) {
            // DDS 在接收线程调用此回调。这里只解码并加锁更新快照，避免在
            // 回调线程里刷新终端，也避免主线程与回调同时读写 latest。
            const auto& state = *static_cast<const LowState*>(data);
            RemoteSnapshot decoded = decode_remote(state);
            const RobotModeSnapshot mode = get_robot_mode();
            decoded.fsm_id = mode.fsm_id;
            decoded.fsm_state_live = is_fsm_state_fresh(mode);
            {
                std::lock_guard<std::mutex> lock(snapshot_mutex);
                latest = decoded;
            }
            received.store(true);

            if (gamepad_input)
            {
                // 按下沿触发一次，保持按住不重复执行，松开后再次按可重触发。
                static bool announcement_was_pressed = false;
                const bool announcement_pressed = is_f1_b_pressed(decoded.buttons);
                if (is_rising_edge(announcement_pressed, announcement_was_pressed))
                {
                    if (announcement_active.load())
                    {
                        g_announcement_stop_requested.store(true);
                    }
                    else
                    {
                        g_announcement_stop_requested.store(false);
                        announcement_active.store(true);
                        g_announcement_requested.store(true);
                    }
                }
                announcement_was_pressed = announcement_pressed;

                const bool arm_pressed = is_f1_start_pressed(decoded.buttons);
                if (is_rising_edge(arm_pressed, arm_was_pressed))
                {
                    std::lock_guard<std::mutex> lock(arm_status_mutex);
                    if (arm_active && !arm_holding)
                    {
                        if (!arm_hold_requested.load())
                        {
                            arm_hold_positions = decoded.arm_positions;
                            arm_hold_requested.store(true);
                        }
                    }
                    else if (!is_arm_mode_allowed(mode))
                    {
                        arm_status = is_fsm_state_fresh(mode)
                            ? "blocked: FSM " + std::to_string(mode.fsm_id) + " is not 4/500/501"
                            : "blocked: FSM unavailable or stale";
                    }
                    else
                    {
                        if (!arm_holding) arm_hold_requested.store(false);
                        arm_active = true;
                        arm_requested = true;
                    }
                }
                arm_was_pressed = arm_pressed;
            }
        });

        workers.arm = std::thread([&]() {
            LowCmd command;
            const std::atomic<bool> allow_release{false};
            while (g_running.load())
            {
                bool start_requested;
                {
                    std::lock_guard<std::mutex> lock(arm_status_mutex);
                    start_requested = arm_requested;
                    arm_requested = false;
                    if (arm_holding)
                    {
                        arm_holding = false;
                        arm_hold_requested.store(false);
                    }
                }
                if (start_requested)
                {
                    bool mode_changed = false;
                    const auto mode_allowed = [&]() {
                        mode_changed = mode_changed ||
                            !is_arm_mode_allowed(get_robot_mode());
                        return !mode_changed;
                    };
                    const auto read_snapshot = [&]() {
                        std::lock_guard<std::mutex> lock(snapshot_mutex);
                        return latest;
                    };
                    const auto start_snapshot = read_snapshot();
                    std::string error;
                    try
                    {
                        if (!arm_hold_requested.load())
                        {
                            run_arm_motion(arm_publisher, command, wave, start_snapshot.arm_positions,
                                           read_snapshot, mode_allowed, arm_hold_requested,
                                           arm_status, arm_status_mutex);
                        }
                        if (!release_arm_control(arm_publisher, command, arm_hold_requested,
                                                 mode_allowed))
                        {
                            throw std::runtime_error("arm control release publish failed");
                        }

                        ArmPositions hold_positions;
                        bool hold = false;
                        {
                            std::lock_guard<std::mutex> lock(arm_status_mutex);
                            hold = g_running.load() && mode_allowed() && arm_hold_requested.load();
                            if (hold)
                            {
                                hold_positions = arm_hold_positions;
                                arm_holding = true;
                                arm_status = "holding position";
                            }
                        }
                        if (hold)
                        {
                            if (!std::all_of(hold_positions.begin(), hold_positions.end(),
                                             [](float position) { return std::isfinite(position); }))
                            {
                                throw std::runtime_error("invalid arm joint position for hold");
                            }
                            while (g_running.load() && mode_allowed())
                            {
                                bool restart;
                                {
                                    std::lock_guard<std::mutex> lock(arm_status_mutex);
                                    restart = arm_requested;
                                }
                                if (restart) break;
                                write_arm_positions(arm_publisher, command, hold_positions,
                                                    ArmControlPhase::Hold);
                                std::this_thread::sleep_for(kArmControlPeriod);
                            }
                            if (g_running.load() && mode_allowed()) continue;
                        }
                    }
                    catch (const std::exception& exception)
                    {
                        error = exception.what();
                    }
                    try
                    {
                        if (!release_arm_control(arm_publisher, command, allow_release, mode_allowed))
                        {
                            error += " arm control release publish failed";
                        }
                    }
                    catch (const std::exception& exception)
                    {
                        error += std::string(" arm control release failed: ") + exception.what();
                    }
                    {
                        std::lock_guard<std::mutex> lock(arm_status_mutex);
                        if (!error.empty()) arm_status = error;
                        else if (mode_changed) arm_status = "stopped: FSM changed or unavailable";
                        else arm_status = "finished, control released";
                        arm_active = false;
                        arm_holding = false;
                        arm_requested = false;
                    }
                    if (!error.empty()) std::cerr << "Arm motion: " << error << std::endl;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }

            // Shutdown can arrive between leaving the hold loop and starting a new run.
            try
            {
                const auto mode_allowed = [&]() {
                    return is_arm_mode_allowed(get_robot_mode());
                };
                if (!release_arm_control(arm_publisher, command, allow_release, mode_allowed))
                {
                    std::cerr << "Arm control release publish failed" << std::endl;
                }
            }
            catch (const std::exception& exception)
            {
                std::cerr << "Arm control release failed: " << exception.what() << std::endl;
            }
        });

        std::cout << "Listening to rt/lowstate on " << config.network_interface
                  << ". F1+B starts/stops audio with RGB flashing, F1+START starts the arm and waist sequence or holds the current pose. Press Ctrl+C to exit."
                  << std::endl;
        if (config.input_mode == InputMode::Keyboard)
            std::cout << "Keyboard controls: b=announcement, s=arm motion/hold, q=quit" << std::endl;
        while (g_running.load())
        {
            if (config.input_mode == InputMode::Keyboard)
            {
                const char key = read_keyboard_key();
                if (key == 'b' || key == 'B')
                {
                    if (announcement_active.load()) g_announcement_stop_requested.store(true);
                    else
                    {
                        g_announcement_stop_requested.store(false);
                        announcement_active.store(true);
                        g_announcement_requested.store(true);
                    }
                }
                else if (key == 's' || key == 'S') keyboard_arm_requested.store(true);
                else if (key == 'q' || key == 'Q') g_running.store(false);
            }
            if (keyboard_arm_requested.exchange(false))
            {
                std::lock_guard<std::mutex> lock(arm_status_mutex);
                if (arm_active && !arm_holding)
                {
                    std::lock_guard<std::mutex> snapshot_lock(snapshot_mutex);
                    arm_hold_positions = latest.arm_positions;
                    arm_hold_requested.store(true);
                }
                else if (is_arm_mode_allowed(get_robot_mode()))
                {
                    if (arm_holding) arm_requested = true;
                    else arm_hold_requested.store(false);
                    arm_active = true;
                    if (!arm_holding) arm_requested = true;
                }
            }
            // 仪表页由主线程定时绘制，回调收到新消息后会更新 latest 快照。
            RemoteSnapshot snapshot;
            {
                std::lock_guard<std::mutex> lock(snapshot_mutex);
                snapshot = latest;
            }
            std::string current_led_status;
            {
                std::lock_guard<std::mutex> lock(led_status_mutex);
                current_led_status = led_status;
            }
            std::string current_announcement_status;
            {
                std::lock_guard<std::mutex> lock(announcement_status_mutex);
                current_announcement_status = announcement_status;
            }
            std::string current_arm_status;
            {
                std::lock_guard<std::mutex> lock(arm_status_mutex);
                current_arm_status = arm_status;
            }
            draw_page(snapshot, received.load(), current_led_status + " | " + current_announcement_status,
                      current_arm_status);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        subscriber->CloseChannel();
        for (std::thread* worker : {&workers.announcement, &workers.led, &workers.arm, &workers.mode})
        {
            if (worker->joinable()) worker->join();
        }
        mode_subscriber->CloseChannel();
        std::cout << "\nStopped.\n";
    }
    catch (const std::exception& error)
    {
        std::cerr << "DDS initialization/subscription error: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
