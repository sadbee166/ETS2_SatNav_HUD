#include "hud/hud_config.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <locale>
#include <numbers>
#include <sstream>
#include <system_error>

namespace hud {

namespace {

constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0f;

using satnav::AntiFatigueConfig;
enum class AntiFatigueGroup { shared, cutout, cadence, monotony, drift };
constexpr const char* fatigue_group_headings[] = {
    "Anti-fatigue — master and shared speed settings",
    "Anti-fatigue — near-hood cutout",
    "Anti-fatigue — rhythmic cruise cadence",
    "Anti-fatigue — monotony runway pulse",
    "Anti-fatigue — lane-drift alert",
};

struct AntiFatigueToggle {
    const char* key;
    bool AntiFatigueConfig::*value;
    const char* comment;
    AntiFatigueGroup group;
};
constexpr AntiFatigueToggle fatigue_toggles[] = {
    {"anti_fatigue", &AntiFatigueConfig::enabled, "Anti-fatigue master switch (1 = on, 0 = off).", AntiFatigueGroup::shared},
    {"near_cutout", &AntiFatigueConfig::near_cutout, "Hide near-hood cruise arrows at highway speed.", AntiFatigueGroup::cutout},
    {"cruise_cadence", &AntiFatigueConfig::cruise_cadence, "Group straight cruise arrows into a repeating pattern.", AntiFatigueGroup::cadence},
    {"monotony_pulse", &AntiFatigueConfig::monotony_pulse, "Runway pulse after sustained straight cruise.", AntiFatigueGroup::monotony},
    {"lane_drift_alert", &AntiFatigueConfig::lane_drift_alert, "Glow flows toward the trace during unsignaled lane drift.", AntiFatigueGroup::drift},
};

struct AntiFatigueNumber {
    const char* key;
    float AntiFatigueConfig::*value;
    float minimum;
    const char* comment;
    AntiFatigueGroup group;
};
constexpr AntiFatigueNumber fatigue_numbers[] = {
    {"near_cutout_m", &AntiFatigueConfig::near_cutout_m, 0.0f, "Near-hood cutout distance in meters.", AntiFatigueGroup::cutout},
    {"spacing_speed_mps", &AntiFatigueConfig::spacing_speed_mps, 0.001f, "Speed above which cutout and cadence apply (m/s).", AntiFatigueGroup::shared},
    {"cruise_speed_mps", &AntiFatigueConfig::cruise_speed_mps, 0.001f, "Minimum pulse and drift alert speed (m/s).", AntiFatigueGroup::shared},
    {"monotony_trigger_s", &AntiFatigueConfig::monotony_trigger_s, 0.001f, "Continuous straight cruise required, in seconds.", AntiFatigueGroup::monotony},
    {"pulse_speed_mps", &AntiFatigueConfig::pulse_speed_mps, 0.001f, "Forward runway pulse speed (m/s).", AntiFatigueGroup::monotony},
    {"pulse_period_s", &AntiFatigueConfig::pulse_period_s, 0.001f, "Seconds between runway pulse launches.", AntiFatigueGroup::monotony},
    {"drift_threshold_m", &AntiFatigueConfig::drift_threshold_m, 0.001f, "Lateral displacement that triggers a drift alert (m).", AntiFatigueGroup::drift},
    {"drift_clear_m", &AntiFatigueConfig::drift_clear_m, 0.001f, "Lateral displacement below which an alert clears (m).", AntiFatigueGroup::drift},
    {"drift_debounce_s", &AntiFatigueConfig::drift_debounce_s, 0.0f, "Seconds of continuous drift before alerting.", AntiFatigueGroup::drift},
    {"drift_glow_distance_m", &AntiFatigueConfig::drift_glow_distance_m, 0.001f, "Distance ahead covered by the drift glow (m).", AntiFatigueGroup::drift},
    {"drift_glow_period_s", &AntiFatigueConfig::drift_glow_period_s, 0.001f, "Seconds for each inward glow sweep.", AntiFatigueGroup::drift},
};

struct AntiFatigueCount {
    const char* key;
    int AntiFatigueConfig::*value;
    const char* comment;
    AntiFatigueGroup group;
};
constexpr AntiFatigueCount fatigue_counts[] = {
    {"cadence_draw", &AntiFatigueConfig::cadence_draw, "Number of consecutive arrows drawn per group [1 .. 100].", AntiFatigueGroup::cadence},
    {"cadence_skip", &AntiFatigueConfig::cadence_skip, "Number of consecutive arrows skipped per group [1 .. 100].", AntiFatigueGroup::cadence},
};
constexpr std::size_t fatigue_key_count = std::size(fatigue_toggles) + std::size(fatigue_numbers) + std::size(fatigue_counts);

std::string_view trim_view(std::string_view s) {
    const auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
    while (!s.empty() && is_space(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && is_space(static_cast<unsigned char>(s.back()))) s.remove_suffix(1);
    return s;
}

std::string to_lower(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) out.push_back(static_cast<char>(std::tolower(c)));
    return out;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

RgbColor scale_rgb(RgbColor c, float factor) {
    const auto ch = [&](std::uint8_t v) -> std::uint8_t {
        return static_cast<std::uint8_t>(std::clamp(static_cast<int>(std::lround(v * factor)), 0, 255));
    };
    return {ch(c.r), ch(c.g), ch(c.b)};
}

std::string_view strip_comments(std::string_view line) {
    line = trim_view(line);
    if (line.empty() || line.front() == ';' || line.front() == '#') return {};

    if (const std::size_t semi = line.find(';'); semi != std::string_view::npos) {
        line = line.substr(0, semi);
    }

    const std::size_t eq = line.find('=');
    const std::size_t first_hash = line.find('#');
    if (first_hash != std::string_view::npos) {
        if (eq == std::string_view::npos || first_hash < eq) {
            line = line.substr(0, first_hash);
        } else {
            std::size_t val_start = eq + 1;
            while (val_start < line.size() && std::isspace(static_cast<unsigned char>(line[val_start])) != 0) {
                ++val_start;
            }
            const std::size_t search_from = (val_start < line.size() && line[val_start] == '#')
                ? (val_start + 1)
                : val_start;
            if (const std::size_t inline_hash = line.find('#', search_from);
                inline_hash != std::string_view::npos) {
                line = line.substr(0, inline_hash);
            }
        }
    }
    return trim_view(line);
}

bool parse_bool_strict(std::string_view v, bool& out) {
    if (v == "1" || v == "true" || v == "yes" || v == "on") {
        out = true;
        return true;
    }
    if (v == "0" || v == "false" || v == "no" || v == "off") {
        out = false;
        return true;
    }
    return false;
}

bool parse_float_strict(std::string_view v, float& out) {
    if (v.empty()) return false;
    float parsed = 0.0f;
    const char* begin = v.data();
    const char* end = begin + v.size();
    const auto res = std::from_chars(begin, end, parsed);
    if (res.ec != std::errc{} || res.ptr != end) return false;
    out = parsed;
    return true;
}

} // namespace

std::string format_hex_color(RgbColor c) {
    char buf[8]{};
    std::snprintf(buf, sizeof(buf), "#%02X%02X%02X", c.r, c.g, c.b);
    return buf;
}

bool parse_hex_color(std::string_view text, RgbColor& out) {
    text = trim_view(text);
    if (!text.empty() && text.front() == '#') text.remove_prefix(1);
    if (text.size() != 6) return false;

    int nibbles[6]{};
    for (std::size_t i = 0; i < 6; ++i) {
        nibbles[i] = hex_nibble(text[i]);
        if (nibbles[i] < 0) return false;
    }
    out.r = static_cast<std::uint8_t>((nibbles[0] << 4) | nibbles[1]);
    out.g = static_cast<std::uint8_t>((nibbles[2] << 4) | nibbles[3]);
    out.b = static_cast<std::uint8_t>((nibbles[4] << 4) | nibbles[5]);
    return true;
}

WindscreenMount HudConfig::to_mount() const {
    WindscreenMount m{};
    m.head_relative_offset = {offset_x_m, offset_y_m, -distance_m};
    m.width_m = kBaseWidthM * scale;
    m.height_m = kBaseHeightM * scale;
    m.pitch_rake_rad = pitch_deg * kDegToRad;
    m.yaw_rad = yaw_deg * kDegToRad;
    m.opacity = opacity;
    return m;
}

void clamp_hud_config(HudConfig& cfg) {
    cfg.scale = std::clamp(cfg.scale, 0.25f, 3.0f);
    cfg.offset_x_m = std::clamp(cfg.offset_x_m, -1.0f, 1.0f);
    cfg.offset_y_m = std::clamp(cfg.offset_y_m, -0.8f, 0.8f);
    cfg.distance_m = std::clamp(cfg.distance_m, 0.30f, 3.0f);
    cfg.pitch_deg = std::clamp(cfg.pitch_deg, -45.0f, 45.0f);
    cfg.yaw_deg = std::clamp(cfg.yaw_deg, -45.0f, 45.0f);
    cfg.opacity = std::clamp(cfg.opacity, 0.0f, 1.0f);
}

std::string format_hud_config(const HudConfig& cfg) {
    HudConfig clamped = cfg;
    clamp_hud_config(clamped);

    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed;
    oss << "; ETS2 SatNav 挡风玻璃 HUD 设置。\n"
        << "; 驾驶过程中保存此文件，设置将自动重新加载。\n"
        << "; 游戏内调整快捷键：Ctrl+Alt+方向键（横向/纵向偏移），\n"
        << "; Ctrl+Alt+PageUp/PageDown（距离），Ctrl+Alt+加号/减号（缩放），Ctrl+Alt+0（重置）。\n"
        << "\n"
        << "[hud]\n"
        << "; 启用或禁用挡风玻璃 HUD（1 = 开，0 = 关）\n"
        << "enabled = " << (clamped.enabled ? 1 : 0) << "\n"
        << "; 姿态 HUD 元素的显示状态（1 = 显示，0 = 隐藏）\n"
        << "show_roll = " << (clamped.visibility.show_roll ? 1 : 0) << "\n"
        << "show_pitch = " << (clamped.visibility.show_pitch ? 1 : 0) << "\n"
        << "show_map = " << (clamped.visibility.show_map ? 1 : 0) << "\n"
        << "show_heading = " << (clamped.visibility.show_heading ? 1 : 0) << "\n"
        << "show_flight_path_marker = " << (clamped.visibility.show_flight_path_marker ? 1 : 0) << "\n"
        << "show_boresight = " << (clamped.visibility.show_boresight ? 1 : 0) << "\n"
        << "show_combiner_brackets = " << (clamped.visibility.show_combiner_brackets ? 1 : 0) << "\n"
        << "; 基准尺寸为 0.44 米 × 0.2475 米的等比缩放倍率 [0.25 .. 3.0]\n"
        << "scale = " << std::setprecision(2) << clamped.scale << "\n"
        << "; 相对于驾驶员视点的水平偏移，单位为米（负值向左，正值向右）[-1.0 .. 1.0]\n"
        << "offset_x_m = " << std::setprecision(3) << clamped.offset_x_m << "\n"
        << "; 相对于驾驶员视点的垂直偏移，单位为米（负值向下，正值向上）[-0.8 .. 0.8]\n"
        << "offset_y_m = " << std::setprecision(3) << clamped.offset_y_m << "\n"
        << "; 距离驾驶员视点的前向距离，单位为米 [0.30 .. 3.0]\n"
        << "distance_m = " << std::setprecision(3) << clamped.distance_m << "\n"
        << "; 垂直倾斜角度，单位为度 [-45 .. 45]\n"
        << "pitch_deg = " << std::setprecision(1) << clamped.pitch_deg << "\n"
        << "; 水平偏转角度，单位为度 [-45 .. 45]\n"
        << "yaw_deg = " << std::setprecision(1) << clamped.yaw_deg << "\n"
        << "; HUD 不透明度 [0.0 .. 1.0]\n"
        << "opacity = " << std::setprecision(2) << clamped.opacity << "\n"
        << "\n"
        << "[hud.colors]\n"
        << "; 十六进制 RGB 颜色（#RRGGBB）。若仅设置 primary，缺省的 primary_dim/shadow/glass_fill 将根据它自动配色。\n"
        << "primary = " << format_hex_color(clamped.palette.primary) << "\n"
        << "primary_dim = " << format_hex_color(clamped.palette.primary_dim) << "\n"
        << "accent = " << format_hex_color(clamped.palette.accent) << "\n"
        << "caution = " << format_hex_color(clamped.palette.caution) << "\n"
        << "alert = " << format_hex_color(clamped.palette.alert) << "\n"
        << "flash = " << format_hex_color(clamped.palette.flash) << "\n"
        << "shadow = " << format_hex_color(clamped.palette.shadow) << "\n"
        << "glass_fill = " << format_hex_color(clamped.palette.glass_fill) << "\n\n"
        << "[driving_line]\n"
        << "; 最小提前引导距离，单位为米，高速行驶时延长至 10 秒行程。\n"
        << "lead_distance_m = " << clamped.driving_line.lead_distance_m << "\n"
        << "; 斜向驶入目标车道时行驶的距离。\n"
        << "lane_change_distance_m = " << clamped.driving_line.lane_change_distance_m << "\n"
        << "; 箭头长度预设，单位为米（0.45、0.90、1.35、1.80）。\n"
        << "arrow_length_m = " << clamped.driving_line.arrow_length_m << "\n"
        << "; 箭头间距，单位为米（最小值 0.50）。\n"
        << "arrow_interval_m = " << std::setprecision(3) << clamped.driving_line.arrow_interval_m << "\n"
        << "; 外部音频低音驱动箭头发光（1 = 开，0 = 关），不包含游戏自身音频。\n"
        << "audio_reactive = " << (clamped.driving_line.audio_reactive ? 1 : 0) << "\n"
        << "; 低音触发灵敏度倍率（1.0 为默认值）。\n"
        << "audio_sensitivity = " << clamped.driving_line.audio_sensitivity << "\n"
        << "; 低通滤波截止频率（赫兹）[20 .. 400]，越低越专注于深低音。\n"
        << "audio_bass_cutoff_hz = " << clamped.driving_line.audio_bass_cutoff_hz << "\n"
        << "; 光波发光和抬升的强度倍率（0 = 关闭视觉效果，1.0 为默认值）。\n"
        << "audio_intensity = " << clamped.driving_line.audio_intensity << "\n"
        << "; 每次低音脉冲的衰减时间（秒）[0.05 .. 2.0]。\n"
        << "audio_pulse_duration_s = " << clamped.driving_line.audio_pulse_duration_s << "\n"
        << "; 相对于行驶中卡车的光波前进速度，单位为米/秒。\n"
        << "audio_wave_speed_mps = " << clamped.driving_line.audio_wave_speed_mps << "\n";
    const auto& fatigue = clamped.driving_line.anti_fatigue;
    for (std::size_t i = 0; i < std::size(fatigue_group_headings); ++i) {
        const auto group = static_cast<AntiFatigueGroup>(i);
        oss << "\n; " << fatigue_group_headings[i] << "\n";
        for (const auto& setting : fatigue_toggles)
            if (setting.group == group)
                oss << "; " << setting.comment << "\n" << setting.key << " = " << (fatigue.*setting.value ? 1 : 0) << "\n";
        for (const auto& setting : fatigue_numbers)
            if (setting.group == group)
                oss << "; " << setting.comment << "\n" << setting.key << " = " << fatigue.*setting.value << "\n";
        for (const auto& setting : fatigue_counts)
            if (setting.group == group)
                oss << "; " << setting.comment << "\n" << setting.key << " = " << fatigue.*setting.value << "\n";
    }
    return oss.str();
}

HudConfig parse_hud_config_impl(std::string_view text, std::string* report, bool* has_missing_keys) {
    HudConfig cfg;
    std::ostringstream problems;
    std::string section;

    constexpr std::uint64_t kAllKnownKeysMask = (1ull << (33 + fatigue_key_count)) - 1ull;
    constexpr std::uint64_t kNewAudioKeysMask = (1ull << 30) | (1ull << 31) | (1ull << 32);
    std::uint64_t seen_keys = 0;

    bool has_primary = false;
    bool has_primary_dim = false;
    bool has_shadow = false;
    bool has_glass_fill = false;
    bool has_drift_glow_distance = false;
    float legacy_drift_distance = 0.0f;

    std::size_t pos = 0;
    while (pos < text.size()) {
        const std::size_t nl = text.find('\n', pos);
        std::string_view line = (nl == std::string_view::npos)
            ? text.substr(pos)
            : text.substr(pos, nl - pos);
        pos = (nl == std::string_view::npos) ? text.size() : nl + 1;

        line = strip_comments(line);
        if (line.empty()) continue;

        if (line.front() == '[') {
            const std::size_t close = line.find(']');
            if (close == std::string_view::npos) {
                problems << " malformed section '" << line << "';";
                continue;
            }
            section = to_lower(trim_view(line.substr(1, close - 1)));
            continue;
        }

        const std::size_t eq = line.find('=');
        if (eq == std::string_view::npos) continue;

        const std::string key = to_lower(trim_view(line.substr(0, eq)));
        const std::string val = to_lower(trim_view(line.substr(eq + 1)));
        const std::string id = section.empty() ? key : (section + "." + key);

        if (section == "driving_line") {
            // Migrate deployed flash settings to the directional glow. The old
            // flash rate does not describe the speed of an inward sweep.
            if (key == "drift_flash_hz") continue;
            if (key == "drift_flash_distance_m") {
                float value;
                if (parse_float_strict(val, value) && std::isfinite(value) && value >= 0.001f)
                    legacy_drift_distance = value;
                else problems << " invalid anti-fatigue setting '" << id << "': '" << val << "';";
                continue;
            }
            auto& fatigue = cfg.driving_line.anti_fatigue;
            std::uint64_t bit = 1ull << 33;
            bool found = false;
            bool valid = false;
            for (const auto& setting : fatigue_toggles) {
                if (key == setting.key) {
                    found = true;
                    valid = parse_bool_strict(val, fatigue.*setting.value);
                    seen_keys |= bit;
                    break;
                }
                bit <<= 1;
            }
            if (!found) for (const auto& setting : fatigue_numbers) {
                if (key == setting.key) {
                    float value;
                    found = true;
                    valid = parse_float_strict(val, value) && std::isfinite(value) && value >= setting.minimum;
                    if (valid) {
                        fatigue.*setting.value = value;
                        if (key == "drift_glow_distance_m") has_drift_glow_distance = true;
                    }
                    seen_keys |= bit;
                    break;
                }
                bit <<= 1;
            }
            if (!found) for (const auto& setting : fatigue_counts) {
                if (key == setting.key) {
                    int value = 0;
                    const auto result = std::from_chars(val.data(), val.data() + val.size(), value);
                    found = true;
                    valid = result.ec == std::errc{} && result.ptr == val.data() + val.size() && value >= 1 && value <= 100;
                    if (valid) fatigue.*setting.value = value;
                    seen_keys |= bit;
                    break;
                }
                bit <<= 1;
            }
            if (found) {
                if (!valid) problems << " invalid anti-fatigue setting '" << id << "': '" << val << "';";
                continue;
            }
        }

        if (id == "driving_line.lead_distance_m" || id == "driving_line.lane_change_distance_m") {
            const bool lead = id == "driving_line.lead_distance_m";
            seen_keys |= 1u << (lead ? 16 : 17);
            float meters;
            if (parse_float_strict(val, meters) && std::isfinite(meters) && meters > 0)
                (lead ? cfg.driving_line.lead_distance_m : cfg.driving_line.lane_change_distance_m) = meters;
            else problems << " invalid distance for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.arrow_length_m") {
            seen_keys |= 1u << 18;
            float meters;
            if (parse_float_strict(val, meters) &&
                (meters == 0.45f || meters == 0.90f || meters == 1.35f || meters == 1.80f))
                cfg.driving_line.arrow_length_m = meters;
            else problems << " invalid arrow length for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.arrow_interval_m") {
            seen_keys |= 1u << 19;
            float meters;
            if (parse_float_strict(val, meters) && std::isfinite(meters) && meters >= 0.5f)
                cfg.driving_line.arrow_interval_m = meters;
            else problems << " invalid arrow interval for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_reactive") {
            seen_keys |= 1u << 27;
            if (!parse_bool_strict(val, cfg.driving_line.audio_reactive))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_sensitivity") {
            seen_keys |= 1u << 28;
            float sensitivity;
            if (parse_float_strict(val, sensitivity) && std::isfinite(sensitivity) && sensitivity >= 0.0f)
                cfg.driving_line.audio_sensitivity = sensitivity;
            else problems << " invalid sensitivity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_bass_cutoff_hz") {
            seen_keys |= 1ull << 30;
            float cutoff;
            if (parse_float_strict(val, cutoff) && cutoff >= 20.0f && cutoff <= 400.0f)
                cfg.driving_line.audio_bass_cutoff_hz = cutoff;
            else problems << " invalid cutoff for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_intensity") {
            seen_keys |= 1ull << 31;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_pulse_duration_s") {
            seen_keys |= 1ull << 32;
            float duration;
            if (parse_float_strict(val, duration) && duration >= 0.05f && duration <= 2.0f)
                cfg.driving_line.audio_pulse_duration_s = duration;
            else problems << " invalid pulse duration for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_wave_speed_mps") {
            seen_keys |= 1u << 29;
            float speed;
            if (parse_float_strict(val, speed) && std::isfinite(speed) && speed > 0.0f)
                cfg.driving_line.audio_wave_speed_mps = speed;
            else problems << " invalid wave speed for '" << id << "': '" << val << "';";
        } else if (id == "hud.enabled") {
            seen_keys |= (1u << 0);
            bool b = cfg.enabled;
            if (parse_bool_strict(val, b)) cfg.enabled = b;
            else problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_roll") {
            seen_keys |= 1u << 20;
            if (!parse_bool_strict(val, cfg.visibility.show_roll))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_pitch") {
            seen_keys |= 1u << 21;
            if (!parse_bool_strict(val, cfg.visibility.show_pitch))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_map") {
            seen_keys |= 1u << 26;
            if (!parse_bool_strict(val, cfg.visibility.show_map))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_heading") {
            seen_keys |= 1u << 22;
            if (!parse_bool_strict(val, cfg.visibility.show_heading))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_flight_path_marker") {
            seen_keys |= 1u << 23;
            if (!parse_bool_strict(val, cfg.visibility.show_flight_path_marker))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_boresight") {
            seen_keys |= 1u << 24;
            if (!parse_bool_strict(val, cfg.visibility.show_boresight))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.show_combiner_brackets") {
            seen_keys |= 1u << 25;
            if (!parse_bool_strict(val, cfg.visibility.show_combiner_brackets))
                problems << " invalid bool for '" << id << "': '" << val << "';";
        } else if (id == "hud.scale") {
            seen_keys |= (1u << 1);
            float f = cfg.scale;
            if (parse_float_strict(val, f)) cfg.scale = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.offset_x_m") {
            seen_keys |= (1u << 2);
            float f = cfg.offset_x_m;
            if (parse_float_strict(val, f)) cfg.offset_x_m = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.offset_y_m") {
            seen_keys |= (1u << 3);
            float f = cfg.offset_y_m;
            if (parse_float_strict(val, f)) cfg.offset_y_m = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.distance_m") {
            seen_keys |= (1u << 4);
            float f = cfg.distance_m;
            if (parse_float_strict(val, f)) cfg.distance_m = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.pitch_deg") {
            seen_keys |= (1u << 5);
            float f = cfg.pitch_deg;
            if (parse_float_strict(val, f)) cfg.pitch_deg = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.yaw_deg") {
            seen_keys |= (1u << 6);
            float f = cfg.yaw_deg;
            if (parse_float_strict(val, f)) cfg.yaw_deg = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.opacity") {
            seen_keys |= (1u << 7);
            float f = cfg.opacity;
            if (parse_float_strict(val, f)) cfg.opacity = f;
            else problems << " invalid number for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.primary") {
            seen_keys |= (1u << 8);
            RgbColor c{};
            if (parse_hex_color(val, c)) { cfg.palette.primary = c; has_primary = true; }
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.primary_dim") {
            seen_keys |= (1u << 9);
            RgbColor c{};
            if (parse_hex_color(val, c)) { cfg.palette.primary_dim = c; has_primary_dim = true; }
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.accent") {
            seen_keys |= (1u << 10);
            RgbColor c{};
            if (parse_hex_color(val, c)) cfg.palette.accent = c;
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.caution") {
            seen_keys |= (1u << 11);
            RgbColor c{};
            if (parse_hex_color(val, c)) cfg.palette.caution = c;
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.alert") {
            seen_keys |= (1u << 12);
            RgbColor c{};
            if (parse_hex_color(val, c)) cfg.palette.alert = c;
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.flash") {
            seen_keys |= (1u << 13);
            RgbColor c{};
            if (parse_hex_color(val, c)) cfg.palette.flash = c;
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.shadow") {
            seen_keys |= (1u << 14);
            RgbColor c{};
            if (parse_hex_color(val, c)) { cfg.palette.shadow = c; has_shadow = true; }
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else if (id == "hud.colors.glass_fill") {
            seen_keys |= (1u << 15);
            RgbColor c{};
            if (parse_hex_color(val, c)) { cfg.palette.glass_fill = c; has_glass_fill = true; }
            else problems << " invalid color for '" << id << "': '" << val << "';";
        } else {
            problems << " unknown setting '" << id << "';";
        }
    }

    if (has_primary && cfg.palette.primary != HudPalette{}.primary) {
        if (!has_primary_dim) cfg.palette.primary_dim = scale_rgb(cfg.palette.primary, 0.80f);
        if (!has_shadow) cfg.palette.shadow = scale_rgb(cfg.palette.primary, 0.06f);
        if (!has_glass_fill) cfg.palette.glass_fill = scale_rgb(cfg.palette.primary, 0.09f);
    }

    // Existing INIs with the previous default speed adopt the slower wave on
    // their first load. Configs that already expose the new settings keep it.
    if ((seen_keys & kNewAudioKeysMask) == 0 && cfg.driving_line.audio_wave_speed_mps == 140.0f)
        cfg.driving_line.audio_wave_speed_mps = satnav::DrivingLine{}.audio_wave_speed_mps;
    if (!has_drift_glow_distance && legacy_drift_distance > 0.0f)
        cfg.driving_line.anti_fatigue.drift_glow_distance_m = legacy_drift_distance;
    clamp_hud_config(cfg);
    if (has_missing_keys) *has_missing_keys = (seen_keys != kAllKnownKeysMask);
    if (report) {
        const std::string p = problems.str();
        if (!p.empty()) *report = "ignored:" + p;
        else report->clear();
    }
    return cfg;
}

HudConfig parse_hud_config(std::string_view text, std::string* report) {
    return parse_hud_config_impl(text, report, nullptr);
}

HudConfig load_hud_config(const std::filesystem::path& path, std::string* report) {
    std::ifstream in(path);
    if (!in) {
        HudConfig defaults;
        save_hud_config(path, defaults);
        if (report) *report = "wrote default HUD config to " + path.string();
        return defaults;
    }

    std::ostringstream buf;
    buf << in.rdbuf();
    in.close();
    std::string parse_report;
    bool has_missing_keys = false;
    HudConfig cfg = parse_hud_config_impl(buf.str(), &parse_report, &has_missing_keys);
    const bool completed = has_missing_keys && parse_report.empty() && save_hud_config(path, cfg);
    if (report) {
        *report = (completed ? "loaded and completed HUD config at " : "loaded HUD config from ") + path.string();
        if (!parse_report.empty()) *report += " (" + parse_report + ")";
    }
    return cfg;
}

bool save_hud_config(const std::filesystem::path& path, const HudConfig& cfg) {
    const auto parent = path.parent_path();
    if (!parent.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(parent, ec);
    }
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    const std::string text = format_hud_config(cfg);
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    out.flush();
    return out.good();
}

} // namespace hud
