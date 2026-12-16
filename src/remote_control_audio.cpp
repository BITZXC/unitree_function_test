#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits.h>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

#if defined(__unix__) || defined(__APPLE__)
#include <unistd.h>
#endif

namespace
{
using LowState = unitree_hg::msg::dds_::LowState_;

constexpr uint16_t kF1Mask = 1u << 6;
constexpr uint16_t kUpMask = 1u << 12;

struct WaveData
{
    std::vector<uint8_t> pcm;
    uint32_t sample_rate = 0;
    uint16_t channels = 0;
    uint16_t bits_per_sample = 0;
};

std::atomic<bool> g_running{true};
std::atomic<bool> g_combo_was_pressed{false};
std::atomic<bool> g_play_requested{false};

bool is_f1_up_pressed(uint16_t buttons)
{
    return (buttons & (kF1Mask | kUpMask)) == (kF1Mask | kUpMask);
}

bool rising_edge(bool pressed, bool was_pressed)
{
    return pressed && !was_pressed;
}

void handle_signal(int)
{
    g_running.store(false);
}

uint16_t read_u16(const std::vector<uint8_t>& data, std::size_t offset)
{
    return static_cast<uint16_t>(data[offset]) |
           (static_cast<uint16_t>(data[offset + 1]) << 8);
}

uint32_t read_u32(const std::vector<uint8_t>& data, std::size_t offset)
{
    return static_cast<uint32_t>(data[offset]) |
           (static_cast<uint32_t>(data[offset + 1]) << 8) |
           (static_cast<uint32_t>(data[offset + 2]) << 16) |
           (static_cast<uint32_t>(data[offset + 3]) << 24);
}

bool load_wave(const std::string& path, WaveData& wave)
{
    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        return false;
    }

    const std::vector<uint8_t> data{
        std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    if (data.size() < 12 || std::string(data.begin(), data.begin() + 4) != "RIFF" ||
        std::string(data.begin() + 8, data.begin() + 12) != "WAVE")
    {
        return false;
    }

    bool format_found = false;
    bool data_found = false;
    for (std::size_t offset = 12; offset + 8 <= data.size();)
    {
        const std::string tag(data.begin() + offset, data.begin() + offset + 4);
        const uint32_t chunk_size = read_u32(data, offset + 4);
        const std::size_t body = offset + 8;
        if (chunk_size > data.size() - body)
        {
            return false;
        }

        if (tag == "fmt " && chunk_size >= 16)
        {
            format_found = read_u16(data, body) == 1;
            wave.channels = read_u16(data, body + 2);
            wave.sample_rate = read_u32(data, body + 4);
            wave.bits_per_sample = read_u16(data, body + 14);
        }
        else if (tag == "data")
        {
            wave.pcm.assign(data.begin() + body, data.begin() + body + chunk_size);
            data_found = !wave.pcm.empty();
        }

        offset = body + chunk_size + (chunk_size & 1u);
    }

    return format_found && data_found && wave.sample_rate == 16000 &&
           wave.channels == 1 && wave.bits_per_sample == 16;
}

std::string default_wave_path(const char* executable_path)
{
    char resolved_path[PATH_MAX];
    if (realpath(executable_path, resolved_path) == nullptr)
    {
        return "voice/京能数产_年会机器人介绍.wav";
    }
    const std::string executable(resolved_path);
    const std::size_t slash = executable.find_last_of('/');
    const std::string directory = slash == std::string::npos
        ? "."
        : executable.substr(0, slash);
    return directory + "/../../voice/京能数产_年会机器人介绍.wav";
}

int run_self_test(const std::string& wave_path)
{
    if (!is_f1_up_pressed(kF1Mask | kUpMask) ||
        is_f1_up_pressed(kF1Mask) || is_f1_up_pressed(kUpMask) ||
        is_f1_up_pressed(0) || !rising_edge(true, false) ||
        rising_edge(true, true) || rising_edge(false, true) ||
        rising_edge(false, false))
    {
        std::cerr << "F1+UP self-test failed" << std::endl;
        return 1;
    }
    std::cout << "F1+UP self-test passed" << std::endl;
    WaveData wave;
    if (!load_wave(wave_path, wave))
    {
        std::cerr << "WAV self-test failed: " << wave_path << std::endl;
        return 1;
    }
    const double seconds = static_cast<double>(wave.pcm.size()) /
        (wave.sample_rate * wave.channels * (wave.bits_per_sample / 8));
    std::cout << "WAV self-test passed: " << wave.sample_rate << " Hz, "
              << wave.channels << " channel, " << wave.bits_per_sample
              << " bit, " << seconds << " seconds" << std::endl;
    return 0;
}
}

int main(int argc, char** argv)
{
    if (argc == 2 && std::string(argv[1]) == "--self-test")
    {
        return run_self_test(default_wave_path(argv[0]));
    }
    if (argc != 2 && argc != 3)
    {
        std::cerr << "Usage: remote_control_audio <network_interface> [wav_path]\n"
                  << "       remote_control_audio --self-test\n";
        return 1;
    }

    const std::string wave_path = argc == 3 ? argv[2] : default_wave_path(argv[0]);
    WaveData wave;
    if (!load_wave(wave_path, wave))
    {
        std::cerr << "WAV must be 16 kHz, mono, 16-bit PCM: " << wave_path << std::endl;
        return 1;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try
    {
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
        unitree::robot::g1::AudioClient audio_client;
        audio_client.Init();
        audio_client.SetTimeout(10.0f);

        auto subscriber = std::make_shared<unitree::robot::ChannelSubscriber<LowState>>(
            "rt/lowstate");
        subscriber->InitChannel([](const void* data) {
            const auto& state = *static_cast<const LowState*>(data);
            const auto& remote = state.wireless_remote();
            const uint16_t buttons = static_cast<uint16_t>(remote[2]) |
                                     (static_cast<uint16_t>(remote[3]) << 8);
            const bool pressed = is_f1_up_pressed(buttons);
            const bool was_pressed = g_combo_was_pressed.exchange(pressed);
            // 回调只记录按下沿，音频 RPC 由主线程执行。
            if (rising_edge(pressed, was_pressed))
            {
                g_play_requested.store(true);
            }
        });

        std::cout << "Listening to rt/lowstate on " << argv[1]
                  << ". Press F1+UP to play the WAV once. Ctrl+C exits."
                  << std::endl;
        while (g_running.load() && !g_play_requested.load())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (!g_running.load())
        {
            return 0;
        }

        const int32_t volume_result = audio_client.SetVolume(20);
        if (volume_result != 0)
        {
            std::cerr << "SetVolume failed, code=" << volume_result << std::endl;
            return 1;
        }

        constexpr char kAppName[] = "annual_meeting_audio_once";
        const std::string stream_id = std::to_string(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        const double seconds = static_cast<double>(wave.pcm.size()) /
            (wave.sample_rate * wave.channels * (wave.bits_per_sample / 8));

        std::cout << "Playing one complete WAV at volume 20%: " << wave_path
                  << " (" << seconds << " seconds)" << std::endl;
        const int32_t play_result = audio_client.PlayStream(kAppName, stream_id, wave.pcm);
        if (play_result != 0)
        {
            std::cerr << "PlayStream failed, code=" << play_result << std::endl;
            return 1;
        }

        const auto end_time = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(seconds));
        while (g_running.load() && std::chrono::steady_clock::now() < end_time)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        const int32_t stop_result = audio_client.PlayStop(kAppName);
        std::cout << "Playback finished. PlayStop result=" << stop_result << std::endl;
    }
    catch (const std::exception& error)
    {
        std::cerr << "DDS/audio error: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
