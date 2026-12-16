#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

namespace
{
using LowState = unitree_hg::msg::dds_::LowState_;

constexpr uint16_t kF1Mask = 1u << 6;
constexpr uint16_t kAMask = 1u << 8;
constexpr auto kColorInterval = std::chrono::milliseconds(500);

struct RgbColor
{
    uint8_t red;
    uint8_t green;
    uint8_t blue;
};

constexpr std::array<RgbColor, 3> kFlashColors = {{
    {255, 0, 0}, {255, 255, 0}, {0, 0, 255}}};

std::atomic<bool> g_running{true};
std::atomic<bool> g_f1a_was_pressed{false};
std::atomic<uint32_t> g_pending_toggles{0};

void handle_signal(int)
{
    g_running.store(false);
}

bool is_f1_a_pressed(uint16_t buttons)
{
    return (buttons & (kF1Mask | kAMask)) == (kF1Mask | kAMask);
}

bool rising_edge(bool pressed, bool was_pressed)
{
    return pressed && !was_pressed;
}

int run_self_test()
{
    if (!is_f1_a_pressed(kF1Mask | kAMask) ||
        is_f1_a_pressed(kF1Mask) ||
        is_f1_a_pressed(kAMask) ||
        !rising_edge(true, false) ||
        rising_edge(true, true) ||
        rising_edge(false, true))
    {
        std::cerr << "F1+A self-test failed" << std::endl;
        return 1;
    }
    std::cout << "F1+A self-test passed" << std::endl;
    return 0;
}
}

int main(int argc, char** argv)
{
    if (argc == 2 && std::string(argv[1]) == "--self-test")
    {
        return run_self_test();
    }
    if (argc != 2)
    {
        std::cerr << "Usage: remote_control_test <network_interface> | --self-test\n";
        return 1;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try
    {
        // 只订阅状态并控制 RGB 灯带，不创建运动控制发布者。
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
        unitree::robot::g1::AudioClient led_client;
        led_client.Init();
        led_client.SetTimeout(5.0f);

        auto subscriber = std::make_shared<unitree::robot::ChannelSubscriber<LowState>>(
            "rt/lowstate");
        subscriber->InitChannel([](const void* data) {
            const auto& state = *static_cast<const LowState*>(data);
            const auto& remote = state.wireless_remote();
            // 遥控器按键值从 wireless_remote 偏移 2 开始，低、高字节分别存放低 8 位和高 8 位。
            const uint16_t buttons = static_cast<uint16_t>(remote[2]) |
                                     (static_cast<uint16_t>(remote[3]) << 8);
            const bool combo_pressed = is_f1_a_pressed(buttons);
            const bool combo_was_pressed = g_f1a_was_pressed.exchange(combo_pressed);

            // 按下沿只记一次，松开 F1+A 后再次按下才会记下一次。
            if (rising_edge(combo_pressed, combo_was_pressed))
            {
                g_pending_toggles.fetch_add(1);
            }
        });

        std::cout << "Listening to rt/lowstate on " << argv[1]
                  << ". F1+A starts red/yellow/blue flashing every 0.5 s; "
                  << "press again to stop at blue. Ctrl+C exits."
                  << std::endl;

        bool flashing = false;
        bool color_update_pending = false;
        std::size_t color_index = 0;
        auto next_color_change = std::chrono::steady_clock::now();
        while (g_running.load())
        {
            const auto now = std::chrono::steady_clock::now();
            if (g_pending_toggles.load() > 0)
            {
                g_pending_toggles.fetch_sub(1);
                flashing = !flashing;
                color_index = 0;
                color_update_pending = true;
                next_color_change = now;
                std::cout << (flashing ? "LED flashing started" : "LED flashing stopped; setting blue")
                          << std::endl;
            }

            if ((flashing || color_update_pending) && now >= next_color_change)
            {
                const RgbColor color = flashing ? kFlashColors[color_index] : RgbColor{0, 0, 255};
                const int32_t result = led_client.LedControl(color.red, color.green, color.blue);
                next_color_change = std::chrono::steady_clock::now() + kColorInterval;

                if (result == 0)
                {
                    color_update_pending = false;
                    color_index = (color_index + 1) % kFlashColors.size();
                }
                else
                {
                    std::cerr << "LedControl failed, code=" << result << std::endl;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << "DDS or LED client error: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
