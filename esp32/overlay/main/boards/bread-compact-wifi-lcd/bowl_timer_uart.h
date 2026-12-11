#pragma once

#include "application.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/task.h"
#include "mcp_server.h"

#include <atomic>
#include <cstdio>
#include <mutex>
#include <string>

namespace bowl_voice {

inline constexpr uart_port_t uart_port = UART_NUM_1;
inline constexpr const char* bowl_patterns[] = {"LEFT", "RIGHT", "ALT"};
inline constexpr const char* bowl_pattern_labels[] = {"只敲左钵", "只敲右钵", "左右交替敲击"};

inline std::string Exchange(const std::string& command, unsigned timeout_ms = 500U) {
    static std::mutex mutex;
    std::lock_guard<std::mutex> lock(mutex);
    const std::string request = command + '\n';
    if (uart_flush_input(uart_port) != ESP_OK ||
        uart_write_bytes(uart_port, request.data(), request.size()) != static_cast<int>(request.size())) {
        return {};
    }

    std::string line;
    bool overflow = false;
    const TickType_t started = xTaskGetTickCount();
    while (xTaskGetTickCount() - started < pdMS_TO_TICKS(timeout_ms)) {
        char byte;
        if (uart_read_bytes(uart_port, &byte, 1, pdMS_TO_TICKS(20)) != 1) {
            continue;
        }
        if (byte == '\n') {
            if (!overflow && !line.empty()) {
                return line;
            }
            line.clear();
            overflow = false;
        } else if (byte != '\r') {
            if (line.size() < 63U) {
                line.push_back(byte);
            } else {
                overflow = true;
            }
        }
    }
    return {};
}

inline std::string ReplyError(const std::string& reply) {
    if (reply == "ERR END") {
        return "本轮已经结束，可以说开始新一轮";
    }
    if (reply == "ERR ACTIVE") {
        return "当前一轮尚未结束，暂停时可以说继续敲击";
    }
    if (reply == "ERR SET") {
        return "请先退出 STM32 的定时设置界面";
    }
    if (reply == "ERR RATE") {
        return "手动敲击间隔可以设为 0.4 到 2 秒";
    }
    if (reply == "ERR TIME" || reply == "ERR CMD") {
        return "STM32 没有接受这条指令";
    }
    return "没有收到 STM32 的有效回复";
}

inline std::string IntervalText(unsigned milliseconds) {
    std::string seconds = std::to_string(milliseconds / 1000U);
    if (milliseconds % 1000U != 0U) {
        seconds += '.';
        seconds += std::to_string(1000U + milliseconds % 1000U).substr(1);
        seconds.erase(seconds.find_last_not_of('0') + 1U);
    }
    return "每 " + seconds + " 秒敲一下";
}

inline ReturnValue ReadTime(const PropertyList&) {
    const auto reply = Exchange("GET LEFT");
    unsigned seconds;
    char state[8];
    int consumed = 0;
    if (std::sscanf(reply.c_str(), "OK LEFT %u %7s%n", &seconds, state, &consumed) != 2 ||
        consumed != static_cast<int>(reply.size()) || seconds > 900U) {
        return ReplyError(reply);
    }
    const std::string status(state);
    if (status == "END") {
        return std::string("本轮敲击已结束");
    }
    const std::string duration = std::to_string(seconds / 60U) + " 分 " +
                                 std::to_string(seconds % 60U) + " 秒";
    if (status == "PAUSE") {
        return "计时已暂停，还剩 " + duration;
    }
    if (status == "READY") {
        return "尚未开始倒计时，已设定 " + duration;
    }
    return status == "RUN" ? "还剩 " + duration : ReplyError(reply);
}

inline ReturnValue ReadHeartRate(const PropertyList&) {
    const auto reply = Exchange("GET HR");
    unsigned bpm;
    char state[8];
    int consumed = 0;
    if (std::sscanf(reply.c_str(), "OK HR %u %7s%n", &bpm, state, &consumed) != 2 ||
        consumed != static_cast<int>(reply.size()) || bpm > 255U) {
        return ReplyError(reply);
    }
    const std::string status(state);
    if (status == "NONE") {
        return std::string("当前没有有效的心率读数");
    }
    const std::string rate = std::to_string(bpm) + " 次每分钟";
    if (status == "HELD" && bpm != 0U) {
        return "上次有效心率是 " + rate;
    }
    return status == "LIVE" && bpm != 0U ? "当前心率是 " + rate : ReplyError(reply);
}

inline ReturnValue ReadInterval(const PropertyList&) {
    const auto reply = Exchange("GET RATE");
    unsigned milliseconds;
    char mode[8];
    char state[8];
    int consumed = 0;
    if (std::sscanf(reply.c_str(), "OK RATE %u %7s %7s%n", &milliseconds, mode, state, &consumed) != 3 ||
        consumed != static_cast<int>(reply.size()) || milliseconds > 2050U) {
        return ReplyError(reply);
    }
    const std::string status(state);
    if (status == "END") {
        return std::string("本轮敲击已结束");
    }
    if (status == "PAUSE") {
        return std::string("敲击当前已暂停");
    }
    if (milliseconds == 0U) {
        return std::string("目前还没有生效的敲击间隔");
    }
    const std::string mode_name(mode);
    if (mode_name == "AUTO") {
        return "心率自适应模式，" + IntervalText(milliseconds);
    }
    return mode_name == "MANUAL" ? "手动模式，" + IntervalText(milliseconds) : ReplyError(reply);
}

inline void AddMotionTool(McpServer& server, const char* name, const char* description,
                          const char* command, const char* message) {
    server.AddTool(name, description, PropertyList(), [command, message](const PropertyList&) -> ReturnValue {
        const auto reply = Exchange(command);
        return reply == std::string("OK ") + command ? std::string(message) : ReplyError(reply);
    });
}

inline void PollSessionCompletion(void*) {
    extern const char sound_start[] asm("_binary_bowl_session_finished_ogg_start");
    extern const char sound_end[] asm("_binary_bowl_session_finished_ogg_end");
    static std::atomic<bool> pending(false);
    static std::atomic<bool> playback_queued(false);
    bool has_baseline = false;
    unsigned completed_before = 0U;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        const auto reply = Exchange("GET DONE", 150U);
        unsigned completed;
        int consumed = 0;
        if (std::sscanf(reply.c_str(), "OK DONE %u%n", &completed, &consumed) == 1 &&
            consumed == static_cast<int>(reply.size())) {
            if (!has_baseline) {
                ESP_LOGI("BowlTimer", "STM32 completion monitoring ready");
            } else if (completed != 0U && completed != completed_before) {
                pending.store(true);
            }
            completed_before = completed;
            has_baseline = true;
        }

        if (pending.load() && !playback_queued.exchange(true)) {
            const auto play_if_idle = [] {
                auto& app = Application::GetInstance();
                if (app.GetDeviceState() == kDeviceStateIdle && app.GetAudioService().IsIdle() &&
                    pending.exchange(false)) {
                    ESP_LOGI("BowlTimer", "Playing completion announcement");
                    app.PlaySound(std::string_view(sound_start, sound_end - sound_start));
                }
                playback_queued.store(false);
            };
            Application::GetInstance().Schedule([play_if_idle] {
                auto& app = Application::GetInstance();
                if (app.GetDeviceState() == kDeviceStateListening && !app.IsVoiceDetected() &&
                    app.GetAudioService().IsIdle()) {
                    ESP_LOGI("BowlTimer", "Ending silent listening for completion announcement");
                    app.StopListening();
                    // StopListening schedules the transition, so play after that task.
                    app.Schedule(play_if_idle);
                } else {
                    play_if_idle();
                }
            });
        }
    }
}

}  // namespace bowl_voice

inline void RegisterBowlTools() {
    using namespace bowl_voice;
    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    if (uart_param_config(uart_port, &config) != ESP_OK ||
        uart_set_pin(uart_port, GPIO_NUM_1, GPIO_NUM_2, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
        uart_driver_install(uart_port, 256, 0, 0, nullptr, 0) != ESP_OK) {
        ESP_LOGE("BowlTimer", "Cannot initialize the bowl controller UART");
        return;
    }

    auto& server = McpServer::GetInstance();
    server.AddTool("self.bowl.set_timer",
        "Set the singing bowl timer in minutes and reset its remaining time (把钵的定时改成八分钟).",
        PropertyList({Property("minutes", kPropertyTypeInteger, 1, 15)}),
        [](const PropertyList& properties) -> ReturnValue {
            const int minutes = properties["minutes"].value<int>();
            const auto reply = Exchange("TIME " + std::to_string(minutes));
            char expected[16];
            std::snprintf(expected, sizeof(expected), "OK TIME %02d", minutes);
            return reply == expected ? "定时已改为 " + std::to_string(minutes) + " 分钟" : ReplyError(reply);
        });
    server.AddTool("self.bowl.get_remaining_time",
        "Read this singing bowl session's current remaining time and state (还剩多久).", PropertyList(), ReadTime);
    server.AddTool("self.bowl.get_heart_rate",
        "Read the user's measured heart rate from the singing bowl sensor (我现在的心率是多少).", PropertyList(), ReadHeartRate);
    server.AddTool("self.bowl.get_strike_interval",
        "Read the current time between bowl strikes and the mode (现在多久敲一下).", PropertyList(), ReadInterval);
    server.AddTool("self.bowl.set_strike_interval",
        "Set manual time between bowl strikes in milliseconds, from 400 to 2000. Example: 每两秒敲一下 means 2000 milliseconds.",
        PropertyList({Property("milliseconds", kPropertyTypeInteger, 400, 2000)}),
        [](const PropertyList& properties) -> ReturnValue {
            const int interval = properties["milliseconds"].value<int>();
            const std::string value = std::to_string(interval);
            const auto reply = Exchange("RATE " + value);
            return reply == "OK SET RATE " + value ? "已设为手动模式，" + IntervalText(interval) : ReplyError(reply);
        });
    server.AddTool("self.bowl.enable_adaptive_mode",
        "Switch the singing bowl back to heart-rate adaptive strikes (恢复心率自适应).", PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            const auto reply = Exchange("RATE AUTO");
            return reply == "OK AUTO" ? std::string("已恢复心率自适应模式") : ReplyError(reply);
        });
    server.AddTool("self.bowl.set_strike_pattern",
        "Select which bowl to strike: 1 = left only (只敲左边), 2 = right only (只敲右边), "
        "3 = alternate left and right (左右交替敲). Keeps the current time and strike interval.",
        PropertyList({Property("pattern", kPropertyTypeInteger, 1, 3)}),
        [](const PropertyList& properties) -> ReturnValue {
            const int index = properties["pattern"].value<int>() - 1;
            const std::string pattern = bowl_patterns[index];
            const auto reply = Exchange("BOWL " + pattern);
            return reply == "OK BOWL " + pattern ?
                std::string("已切换为") + bowl_pattern_labels[index] : ReplyError(reply);
        });
    server.AddTool("self.bowl.get_strike_pattern",
        "Read whether the device is set to strike only the left bowl, only the right bowl, "
        "or alternate (现在敲哪个钵，当前敲击方式).",
        PropertyList(), [](const PropertyList&) -> ReturnValue {
            const auto reply = Exchange("GET BOWL");
            for (size_t i = 0; i < sizeof(bowl_patterns) / sizeof(bowl_patterns[0]); ++i) {
                if (reply == std::string("OK BOWL ") + bowl_patterns[i]) {
                    return std::string("当前设置为") + bowl_pattern_labels[i];
                }
            }
            return ReplyError(reply);
        });

    AddMotionTool(server, "self.bowl.pause_striking",
        "Pause bowl strikes and freeze the timer (暂停敲击).",
        "PAUSE", "已暂停敲击和倒计时");
    AddMotionTool(server, "self.bowl.resume_striking",
        "Resume paused bowl strikes using the remaining time (继续敲击).",
        "RESUME", "已恢复敲击，按剩余时间继续计时");
    AddMotionTool(server, "self.bowl.stop_session",
        "End the current singing bowl session (停止敲击、结束本轮).",
        "STOP", "本轮敲击已结束");
    AddMotionTool(server, "self.bowl.start_session",
        "Start a new singing bowl session with the configured duration (开始新一轮). Adaptive mode waits for a heart-rate reading.",
        "START", "已准备开始新一轮");
    server.AddTool("self.bowl.set_strike_amplitude",
        "Set swing amplitude for the bowl: 1 is light (轻档), 2 is medium (中档), and 3 is strong (重档). This controls swing size, not timing.",
        PropertyList({Property("level", kPropertyTypeInteger, 1, 3)}),
        [](const PropertyList& properties) -> ReturnValue {
            const int level = properties["level"].value<int>();
            static const char* const commands[] = {"AMP LOW", "AMP MID", "AMP HIGH"};
            static const char* const labels[] = {"轻档", "中档", "重档"};
            const auto reply = Exchange(commands[level - 1]);
            return reply == std::string("OK ") + commands[level - 1] ?
                std::string("已将敲击摆幅设为") + labels[level - 1] : ReplyError(reply);
        });

    if (xTaskCreate(PollSessionCompletion, "bowl_done", 4096, nullptr, 2, nullptr) != pdPASS) {
        ESP_LOGE("BowlTimer", "Cannot start the bowl completion announcement task");
    }
}
