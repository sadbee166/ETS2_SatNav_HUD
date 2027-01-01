#include "hud/hud_config.hpp"
#include "hud/windscreen_math.hpp"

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
#include <utility>

namespace hud {

namespace {

constexpr float kDegToRad = std::numbers::pi_v<float> / 180.0f;

using satnav::AntiFatigueConfig;
using satnav::CruiseTransformConfig;
using satnav::CruiseTransformMode;
enum class AntiFatigueGroup { shared, drift };
constexpr const char* fatigue_group_headings[] = {
    "Anti-fatigue — master and shared speed settings\n; 防疲劳 — 总开关与共享速度设置",
    "Anti-fatigue — lane-drift alert\n; 防疲劳 — 车道偏离警告",
};

struct AntiFatigueToggle {
    const char* key;
    bool AntiFatigueConfig::*value;
    const char* comment;
    AntiFatigueGroup group;
};
constexpr AntiFatigueToggle fatigue_toggles[] = {
    {"anti_fatigue", &AntiFatigueConfig::enabled, "Anti-fatigue master switch (1 = on, 0 = off).\n; 防疲劳总开关（1 = 开，0 = 关）。", AntiFatigueGroup::shared},
    {"lane_drift_alert", &AntiFatigueConfig::lane_drift_alert, "Glow flows toward the trace during unsignaled lane drift.\n; 未打转向灯发生车道偏离时，光效向引导线汇聚。", AntiFatigueGroup::drift},
};

struct AntiFatigueNumber {
    const char* key;
    float AntiFatigueConfig::*value;
    float minimum;
    const char* comment;
    AntiFatigueGroup group;
};
constexpr AntiFatigueNumber fatigue_numbers[] = {
    {"cruise_speed_mps", &AntiFatigueConfig::cruise_speed_mps, 0.001f, "Minimum drift alert speed (m/s).\n; 车道偏离警告的最低车速（米/秒）。", AntiFatigueGroup::shared},
    {"drift_threshold_m", &AntiFatigueConfig::drift_threshold_m, 0.001f, "Lateral displacement that triggers a drift alert (m).\n; 触发车道偏离警告的横向位移（米）。", AntiFatigueGroup::drift},
    {"drift_clear_m", &AntiFatigueConfig::drift_clear_m, 0.001f, "Lateral displacement below which an alert clears (m).\n; 解除车道偏离警告的横向位移阈值（米）。", AntiFatigueGroup::drift},
    {"drift_debounce_s", &AntiFatigueConfig::drift_debounce_s, 0.0f, "Seconds of continuous drift before alerting.\n; 触发警告前持续偏离的时间（秒）。", AntiFatigueGroup::drift},
    {"drift_glow_distance_m", &AntiFatigueConfig::drift_glow_distance_m, 0.001f, "Distance ahead covered by the drift glow (m).\n; 车道偏离警告光效向前覆盖的距离（米）。", AntiFatigueGroup::drift},
    {"drift_glow_period_s", &AntiFatigueConfig::drift_glow_period_s, 0.001f, "Seconds for each inward glow sweep.\n; 每次光效向内扫过的周期（秒）。", AntiFatigueGroup::drift},
};

constexpr std::size_t fatigue_key_count = std::size(fatigue_toggles) + std::size(fatigue_numbers);
constexpr std::size_t cruise_transform_key_count = 13;

const char* format_cruise_mode(CruiseTransformMode mode) {
    switch (mode) {
    case CruiseTransformMode::split_wing: return "split_wing";
    case CruiseTransformMode::unzip: return "unzip";
    case CruiseTransformMode::condense: return "condense";
    case CruiseTransformMode::comet: return "comet";
    case CruiseTransformMode::morse: return "morse";
    case CruiseTransformMode::constellation: return "constellation";
    case CruiseTransformMode::double_helix: return "double_helix";
    case CruiseTransformMode::runway: return "runway";
    case CruiseTransformMode::maglev: return "maglev";
    case CruiseTransformMode::origami: return "origami";
    case CruiseTransformMode::breathing: return "breathing";
    case CruiseTransformMode::heartbeat: return "heartbeat";
    case CruiseTransformMode::ripple: return "ripple";
    default: return "split_wing";
    }
}

bool parse_cruise_mode(std::string_view v, CruiseTransformMode& out) {
    if (v == "split_wing") { out = CruiseTransformMode::split_wing; return true; }
    if (v == "unzip") { out = CruiseTransformMode::unzip; return true; }
    if (v == "condense") { out = CruiseTransformMode::condense; return true; }
    if (v == "comet") { out = CruiseTransformMode::comet; return true; }
    if (v == "morse") { out = CruiseTransformMode::morse; return true; }
    if (v == "constellation") { out = CruiseTransformMode::constellation; return true; }
    if (v == "double_helix") { out = CruiseTransformMode::double_helix; return true; }
    if (v == "runway") { out = CruiseTransformMode::runway; return true; }
    if (v == "maglev") { out = CruiseTransformMode::maglev; return true; }
    if (v == "origami") { out = CruiseTransformMode::origami; return true; }
    if (v == "breathing") { out = CruiseTransformMode::breathing; return true; }
    if (v == "heartbeat") { out = CruiseTransformMode::heartbeat; return true; }
    if (v == "ripple") { out = CruiseTransformMode::ripple; return true; }
    return false;
}

struct CruiseFloatSetting {
    const char* key;
    float CruiseTransformConfig::*value;
    float min_val;
    float max_val;
    int precision;
    const char* comment;
};

constexpr CruiseFloatSetting cruise_ext_floats[] = {
    {"switch_sweep_fraction", &CruiseTransformConfig::switch_sweep_fraction, 0.0f, 0.85f, 2,
     "Fraction of switch duration spent staggering the morph wave from truck to horizon [0.00 .. 0.85].\n; 切换时长中用于从车头向地平线波浪推进的比例 [0.00 .. 0.85]。"},
    {"lift_ceiling_m", &CruiseTransformConfig::lift_ceiling_m, 0.05f, 2.00f, 2,
     "Shared maximum vertical lift across overlapping mode and audio effects (m) [0.05 .. 2.00].\n; 模式变形与音频脉冲叠加时的共享最大抬升高度（米）[0.05 .. 2.00]。"},
    {"stereo_depth_scale", &CruiseTransformConfig::stereo_depth_scale, 0.0f, 2.00f, 2,
     "Master 3D stereoscopic thickness, extrusion height, and pitch multiplier [0.00 .. 2.00] (1.00 = default).\n; 3D 立体厚度、挤出高度与俯仰倾角总倍率 [0.00 .. 2.00]（1.00 为默认值）。"},
    {"ground_reflection", &CruiseTransformConfig::ground_reflection, 0.0f, 1.00f, 2,
     "Road-surface holographic reflection strength beneath elevated 3D effects [0.00 .. 1.00] (0 = off).\n; 悬空 3D 光效下方在路面上投射的全息倒影强度 [0.00 .. 1.00]（0 = 关闭）。"},
    {"near_taper_m", &CruiseTransformConfig::near_taper_m, 0.0f, 40.0f, 1,
     "Distance ahead over which tall 3D effects smoothly ramp to full vertical height (m) [0.0 .. 40.0] (0 = off).\n; 车头前方高大 3D 效果平滑过渡到完整高度的距离（米）[0.0 .. 40.0]（0 = 关闭）。"},
    {"altitude_color_shift", &CruiseTransformConfig::altitude_color_shift, 0.0f, 1.00f, 2,
     "Depth color-cue shift from deeper low-altitude tint to brighter peak highlight [0.00 .. 1.00] (0 = off).\n; 高度色彩深度提示强度：低处更深沉、高处更明亮 [0.00 .. 1.00]（0 = 关闭）。"},
    {"comet_spacing_m", &CruiseTransformConfig::comet_spacing_m, 8.0f, 120.0f, 1,
     "Distance between comet arrowheads in comet mode (m) [8.0 .. 120.0].\n; comet 模式下彗星箭头之间的间距（米）[8.0 .. 120.0]。"},
    {"comet_tail_m", &CruiseTransformConfig::comet_tail_m, 2.0f, 30.0f, 1,
     "Tapering tail length behind each comet arrowhead (m) [2.0 .. 30.0].\n; comet 模式下每个彗星箭头的渐变尾迹长度（米）[2.0 .. 30.0]。"},
    {"comet_speed_mps", &CruiseTransformConfig::comet_speed_mps, 1.0f, 60.0f, 1,
     "Forward speed of comets relative to the truck (m/s) [1.0 .. 60.0].\n; comet 模式下彗星相对卡车的前进速度（米/秒）[1.0 .. 60.0]。"},
    {"morse_unit_m", &CruiseTransformConfig::morse_unit_m, 0.5f, 8.0f, 2,
     "Base unit length in morse mode: dot = 1x, dash = 3x, gap = 1x (m) [0.50 .. 8.00].\n; morse 模式基准单位长度：点为 1 倍、划为 3 倍、间隔为 1 倍（米）[0.50 .. 8.00]。"},
    {"constellation_spacing_m", &CruiseTransformConfig::constellation_spacing_m, 1.5f, 16.0f, 1,
     "Longitudinal spacing between constellation points (m) [1.5 .. 16.0].\n; constellation 模式下星点的纵向间距（米）[1.5 .. 16.0]。"},
    {"constellation_spread_m", &CruiseTransformConfig::constellation_spread_m, 0.05f, 1.50f, 2,
     "Maximum lateral jitter from centerline in constellation mode (m) [0.05 .. 1.50].\n; constellation 模式下星点相对中心线的最大横向偏移（米）[0.05 .. 1.50]。"},
    {"constellation_height_m", &CruiseTransformConfig::constellation_height_m, 0.05f, 1.50f, 2,
     "Maximum 3D vertical altitude of floating stars in constellation mode (m) [0.05 .. 1.50].\n; constellation 模式下悬浮星点的最大 3D 垂直高度（米）[0.05 .. 1.50]。"},
    {"helix_wavelength_m", &CruiseTransformConfig::helix_wavelength_m, 16.0f, 200.0f, 1,
     "Spatial wavelength of one full turn in double_helix mode (m) [16.0 .. 200.0].\n; double_helix 模式双螺旋单圈空间波长（米）[16.0 .. 200.0]。"},
    {"helix_radius_m", &CruiseTransformConfig::helix_radius_m, 0.15f, 2.00f, 2,
     "Lateral radius of each strand in double_helix mode (m) [0.15 .. 2.00].\n; double_helix 模式双螺旋每股的横向半径（米）[0.15 .. 2.00]。"},
    {"helix_height_m", &CruiseTransformConfig::helix_height_m, 0.02f, 1.00f, 2,
     "Vertical amplitude of each strand above its raised baseline in double_helix mode (m) [0.02 .. 1.00].\n; double_helix 模式双螺旋每股相对抬升基准的垂直振幅（米）[0.02 .. 1.00]。"},
    {"helix_period_s", &CruiseTransformConfig::helix_period_s, 2.0f, 60.0f, 1,
     "Seconds per full rotation in double_helix mode (s) [2.0 .. 60.0].\n; double_helix 模式双螺旋旋转一周的周期（秒）[2.0 .. 60.0]。"},
    {"runway_spacing_m", &CruiseTransformConfig::runway_spacing_m, 2.0f, 24.0f, 1,
     "Longitudinal spacing between paired pylons in runway mode (m) [2.0 .. 24.0].\n; runway 模式下成对立体跑道灯柱的纵向间距（米）[2.0 .. 24.0]。"},
    {"runway_height_m", &CruiseTransformConfig::runway_height_m, 0.10f, 1.50f, 2,
     "Standing vertical height of paired 3D holographic pylons in runway mode (m) [0.10 .. 1.50].\n; runway 模式下成对 3D 全息跑道灯柱的竖直高度（米）[0.10 .. 1.50]。"},
    {"maglev_crossbar_m", &CruiseTransformConfig::maglev_crossbar_m, 2.0f, 32.0f, 1,
     "Longitudinal spacing between crossbars in maglev mode (m) [2.0 .. 32.0].\n; maglev 模式下轨道横杆的纵向间距（米）[2.0 .. 32.0]。"},
    {"origami_max_deg", &CruiseTransformConfig::origami_max_deg, 10.0f, 88.0f, 1,
     "Maximum inward fold angle in origami mode (deg) [10.0 .. 88.0].\n; origami 模式折翼向内折叠的最大角度（度）[10.0 .. 88.0]。"},
    {"origami_period_s", &CruiseTransformConfig::origami_period_s, 1.5f, 30.0f, 1,
     "Full fold-unfold wave period in origami mode (s) [1.5 .. 30.0].\n; origami 模式折叠波完整周期（秒）[1.5 .. 30.0]。"},
    {"origami_wavelength_m", &CruiseTransformConfig::origami_wavelength_m, 8.0f, 120.0f, 1,
     "Spatial wavelength of the traveling fold cascade in origami mode (m) [8.0 .. 120.0].\n; origami 模式下行进折翼波浪的空间波长（米）[8.0 .. 120.0]。"},
    {"origami_lift_m", &CruiseTransformConfig::origami_lift_m, 0.0f, 1.00f, 2,
     "Peak vertical lift at the fold crest in origami mode (m) [0.00 .. 1.00].\n; origami 模式折翼波峰处的最大抬升高度（米）[0.00 .. 1.00]。"},
    {"breathing_amplitude", &CruiseTransformConfig::breathing_amplitude, 0.05f, 0.65f, 2,
     "Relative width variation amplitude in breathing mode [0.05 .. 0.65].\n; breathing 模式箭头宽度周期变化的相对幅度 [0.05 .. 0.65]。"},
    {"breathing_period_s", &CruiseTransformConfig::breathing_period_s, 1.5f, 30.0f, 1,
     "Full breath cycle period in breathing mode (s) [1.5 .. 30.0].\n; breathing 模式完整呼吸周期（秒）[1.5 .. 30.0]。"},
    {"breathing_wavelength_m", &CruiseTransformConfig::breathing_wavelength_m, 10.0f, 120.0f, 1,
     "Spatial wavelength of the rolling breath swell in breathing mode (m) [10.0 .. 120.0].\n; breathing 模式下行进呼吸光波的空间波长（米）[10.0 .. 120.0]。"},
    {"breathing_lift_m", &CruiseTransformConfig::breathing_lift_m, 0.0f, 1.00f, 2,
     "Peak vertical hover lift on inhale in breathing mode (m) [0.00 .. 1.00].\n; breathing 模式吸气波峰时的最大悬浮抬升高度（米）[0.00 .. 1.00]。"},
    {"heartbeat_spacing_m", &CruiseTransformConfig::heartbeat_spacing_m, 12.0f, 120.0f, 1,
     "Distance between traveling pulse peaks in heartbeat mode (m) [12.0 .. 120.0].\n; heartbeat 模式下行进心跳波峰的间距（米）[12.0 .. 120.0]。"},
    {"heartbeat_lateral_m", &CruiseTransformConfig::heartbeat_lateral_m, 0.0f, 1.80f, 2,
     "Peak lateral ECG deflection across the lane in heartbeat mode (m) [0.00 .. 1.80].\n; heartbeat 模式心电脉冲横向摆幅峰值（米）[0.00 .. 1.80]。"},
    {"heartbeat_height_m", &CruiseTransformConfig::heartbeat_height_m, 0.10f, 1.50f, 2,
     "Peak 3D vertical spike height of the ECG R-wave in heartbeat mode (m) [0.10 .. 1.50].\n; heartbeat 模式心电 R 波的 3D 竖直尖峰高度（米）[0.10 .. 1.50]。"},
    {"ripple_wavelength_m", &CruiseTransformConfig::ripple_wavelength_m, 6.0f, 80.0f, 1,
     "Crest wavelength in ripple mode (m) [6.0 .. 80.0].\n; ripple 模式下行进波峰的波长（米）[6.0 .. 80.0]。"},
    {"ripple_height_m", &CruiseTransformConfig::ripple_height_m, 0.02f, 1.00f, 2,
     "Crest vertical height in ripple mode (m) [0.02 .. 1.00].\n; ripple 模式下行进波峰的垂直高度（米）[0.02 .. 1.00]。"},
    {"ripple_spread_m", &CruiseTransformConfig::ripple_spread_m, 0.10f, 2.00f, 2,
     "Maximum lateral spread of expanding outer wake strands in ripple mode (m) [0.10 .. 2.00].\n; ripple 模式外侧扩散涟漪尾迹的最大横向展宽（米）[0.10 .. 2.00]。"},
};

const char* format_media_layout(MediaPanelLayout layout) {
    return layout == MediaPanelLayout::landscape ? "landscape" : "portrait";
}

bool parse_media_layout(std::string_view v, MediaPanelLayout& out) {
    if (v == "portrait") { out = MediaPanelLayout::portrait; return true; }
    if (v == "landscape") { out = MediaPanelLayout::landscape; return true; }
    return false;
}

const char* format_media_side(MediaPanelSide side) {
    return side == MediaPanelSide::left ? "left" : "right";
}

bool parse_media_side(std::string_view v, MediaPanelSide& out) {
    if (v == "right") { out = MediaPanelSide::right; return true; }
    if (v == "left") { out = MediaPanelSide::left; return true; }
    return false;
}

bool is_retired_driving_line_key(std::string_view key) {
    return key == "drift_flash_hz" || key == "audio_pulse_duration_s" ||
           key == "near_cutout" || key == "near_cutout_m" || key == "spacing_speed_mps" ||
           key == "cruise_cadence" || key == "cadence_draw" || key == "cadence_skip" ||
           key == "monotony_pulse" || key == "monotony_trigger_s" ||
           key == "pulse_speed_mps" || key == "pulse_period_s";
}

std::string_view trim_view(std::string_view s) {
    const auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
    while (!s.empty() && is_space(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && is_space(static_cast<unsigned char>(s.back()))) s.remove_suffix(1);
    return s;
}

std::string format_cruise_modes(CruiseTransformMode modes) {
    std::string result;
    for (const auto mode : satnav::cruise_transform_modes) {
        if (!satnav::has_cruise_mode(modes, mode)) continue;
        if (!result.empty()) result += ", ";
        result += format_cruise_mode(mode);
    }
    return result;
}

bool parse_cruise_modes(std::string_view value, CruiseTransformMode& out) {
    auto modes = static_cast<CruiseTransformMode>(0);
    for (;;) {
        const auto comma = value.find(',');
        CruiseTransformMode mode;
        if (!parse_cruise_mode(trim_view(value.substr(0, comma)), mode)) return false;
        modes = modes | mode;
        if (comma == std::string_view::npos) break;
        value.remove_prefix(comma + 1);
    }
    out = modes;
    return true;
}

std::string format_cruise_sequence(std::span<const CruiseTransformMode> sequence) {
    std::string result;
    for (const auto mode : sequence) {
        if (!result.empty()) result += ", ";
        result += format_cruise_mode(mode);
    }
    return result;
}

bool parse_cruise_sequence(std::string_view value, std::vector<CruiseTransformMode>& out) {
    std::vector<CruiseTransformMode> sequence;
    for (;;) {
        const auto comma = value.find(',');
        CruiseTransformMode mode;
        if (!parse_cruise_mode(trim_view(value.substr(0, comma)), mode)) return false;
        sequence.push_back(mode);
        if (comma == std::string_view::npos) break;
        value.remove_prefix(comma + 1);
    }
    out = std::move(sequence);
    return true;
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

WindscreenMount HudConfig::to_media_mount() const {
    return compute_media_wing_mount(to_mount(), media, scale);
}

void clamp_hud_config(HudConfig& cfg) {
    cfg.scale = std::clamp(cfg.scale, 0.25f, 3.0f);
    cfg.offset_x_m = std::clamp(cfg.offset_x_m, -1.0f, 1.0f);
    cfg.offset_y_m = std::clamp(cfg.offset_y_m, -0.8f, 0.8f);
    cfg.distance_m = std::clamp(cfg.distance_m, 0.30f, 3.0f);
    cfg.pitch_deg = std::clamp(cfg.pitch_deg, -45.0f, 45.0f);
    cfg.yaw_deg = std::clamp(cfg.yaw_deg, -45.0f, 45.0f);
    cfg.opacity = std::clamp(cfg.opacity, 0.0f, 1.0f);

    cfg.media.scale = std::clamp(cfg.media.scale, 0.40f, 2.50f);
    cfg.media.gap_m = std::clamp(cfg.media.gap_m, 0.0f, 0.30f);
    cfg.media.offset_y_m = std::clamp(cfg.media.offset_y_m, -0.50f, 0.50f);
    cfg.media.yaw_deg = std::clamp(cfg.media.yaw_deg, 0.0f, 60.0f);
    cfg.media.opacity = std::clamp(cfg.media.opacity, 0.0f, 1.0f);
    cfg.media.cover_art_brightness = std::clamp(cfg.media.cover_art_brightness, 0.10f, 1.50f);
    cfg.media.auto_hide_paused_s = std::clamp(cfg.media.auto_hide_paused_s, 0.0f, 300.0f);
    cfg.media.visualizer_bars = std::clamp(cfg.media.visualizer_bars, 8, 32);
    cfg.media.visualizer_sensitivity = std::clamp(cfg.media.visualizer_sensitivity, 0.20f, 4.00f);
    cfg.media.visualizer_decay = std::clamp(cfg.media.visualizer_decay, 0.10f, 0.98f);

    cfg.driving_line.audio_cruise_pattern_intensity =
        std::clamp(cfg.driving_line.audio_cruise_pattern_intensity, 0.0f, 4.0f);
    cfg.driving_line.audio_3d_intensity =
        std::clamp(cfg.driving_line.audio_3d_intensity, 0.0f, 4.0f);
    cfg.driving_line.normal_arrow_3d =
        std::clamp(cfg.driving_line.normal_arrow_3d, 0.0f, 2.0f);

    auto& ct = cfg.driving_line.anti_fatigue.cruise_transform;
    ct.hold_min_s = std::clamp(ct.hold_min_s, 0.1f, 600.0f);
    ct.hold_max_s = std::clamp(ct.hold_max_s, ct.hold_min_s, 600.0f);
    ct.switch_min_s = std::clamp(ct.switch_min_s, 0.05f, 30.0f);
    ct.switch_max_s = std::clamp(ct.switch_max_s, ct.switch_min_s, 30.0f);
    ct.cruise_speed_mps = std::clamp(ct.cruise_speed_mps, 1.0f, 100.0f);
    ct.enter_delay_s = std::clamp(ct.enter_delay_s, 0.0f, 30.0f);
    ct.steering_threshold = std::clamp(ct.steering_threshold, 0.01f, 1.0f);
    ct.interrupt_lookahead_m = std::clamp(ct.interrupt_lookahead_m, 0.0f, 400.0f);
    ct.wave_speed_mps = std::clamp(ct.wave_speed_mps, 5.0f, 500.0f);
    ct.transition_s = std::clamp(ct.transition_s, 0.05f, 5.0f);
    ct.split_offset_m = std::clamp(ct.split_offset_m, 0.0f, 5.0f);
    ct.wing_roll_deg = std::clamp(ct.wing_roll_deg, -60.0f, 60.0f);
    ct.condense_stride = std::clamp(ct.condense_stride, 2, 30);
    ct.condense_lift_m = std::clamp(ct.condense_lift_m, 0.0f, 1.0f);
    for (const auto& s : cruise_ext_floats) {
        ct.*s.value = std::clamp(ct.*s.value, s.min_val, s.max_val);
    }
}

std::string format_hud_config(const HudConfig& cfg) {
    HudConfig clamped = cfg;
    clamp_hud_config(clamped);

    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed;
    oss << "; ETS2 SatNav Windscreen HUD settings.\n"
        << "; ETS2 SatNav 挡风玻璃 HUD 设置。\n"
        << "; Changes saved to this file auto-reload while driving.\n"
        << "; 驾驶过程中保存此文件，设置将自动重新加载。\n"
        << "; In-game adjustment hotkeys: Ctrl+Alt+Arrows (X/Y offset),\n"
        << "; 游戏内调整快捷键：Ctrl+Alt+方向键（横向/纵向偏移），\n"
        << "; Ctrl+Alt+PageUp/PageDown (distance), Ctrl+Alt+Plus/Minus (scale), Ctrl+Alt+0 (reset).\n"
        << "; Ctrl+Alt+PageUp/PageDown（距离），Ctrl+Alt+加号/减号（缩放），Ctrl+Alt+0（重置）。\n"
        << "\n"
        << "[hud]\n"
        << "; Enable or disable the windscreen HUD (1 = on, 0 = off)\n"
        << "; 启用或禁用挡风玻璃 HUD（1 = 开，0 = 关）\n"
        << "enabled = " << (clamped.enabled ? 1 : 0) << "\n"
        << "; HUD element visibility (1 = shown, 0 = hidden).\n"
        << "; 姿态 HUD 元素的显示状态（1 = 显示，0 = 隐藏）\n"
        << "show_roll = " << (clamped.visibility.show_roll ? 1 : 0) << "\n"
        << "show_pitch = " << (clamped.visibility.show_pitch ? 1 : 0) << "\n"
        << "show_map = " << (clamped.visibility.show_map ? 1 : 0) << "\n"
        << "show_heading = " << (clamped.visibility.show_heading ? 1 : 0) << "\n"
        << "show_flight_path_marker = " << (clamped.visibility.show_flight_path_marker ? 1 : 0) << "\n"
        << "show_boresight = " << (clamped.visibility.show_boresight ? 1 : 0) << "\n"
        << "show_combiner_brackets = " << (clamped.visibility.show_combiner_brackets ? 1 : 0) << "\n"
        << "; Keep center horizon line level at 0 pitch and 0 roll (1 = fixed level, 0 = roll/pitch with pitch ladder)\n"
        << "; 保持中心地平线水平且居中，不随俯仰/横滚移动（1 = 固定水平，0 = 随俯仰梯一起俯仰和横滚）\n"
        << "level_horizon = " << (clamped.visibility.level_horizon ? 1 : 0) << "\n"
        << "; Uniform size multiplier applied to 0.44m x 0.2475m [0.25 .. 3.0]\n"
        << "; 基准尺寸为 0.44 米 × 0.2475 米的等比缩放倍率 [0.25 .. 3.0]\n"
        << "scale = " << std::setprecision(2) << clamped.scale << "\n"
        << "; Horizontal offset in meters relative to driver eye (- left, + right) [-1.0 .. 1.0]\n"
        << "; 相对于驾驶员视点的水平偏移，单位为米（负值向左，正值向右）[-1.0 .. 1.0]\n"
        << "offset_x_m = " << std::setprecision(3) << clamped.offset_x_m << "\n"
        << "; Vertical offset in meters relative to driver eye (- down, + up) [-0.8 .. 0.8]\n"
        << "; 相对于驾驶员视点的垂直偏移，单位为米（负值向下，正值向上）[-0.8 .. 0.8]\n"
        << "offset_y_m = " << std::setprecision(3) << clamped.offset_y_m << "\n"
        << "; Forward distance in meters ahead of driver eye [0.30 .. 3.0]\n"
        << "; 距离驾驶员视点的前向距离，单位为米 [0.30 .. 3.0]\n"
        << "distance_m = " << std::setprecision(3) << clamped.distance_m << "\n"
        << "; Vertical rake tilt in degrees [-45 .. 45]\n"
        << "; 垂直倾斜角度，单位为度 [-45 .. 45]\n"
        << "pitch_deg = " << std::setprecision(1) << clamped.pitch_deg << "\n"
        << "; Horizontal yaw angle in degrees [-45 .. 45]\n"
        << "; 水平偏转角度，单位为度 [-45 .. 45]\n"
        << "yaw_deg = " << std::setprecision(1) << clamped.yaw_deg << "\n"
        << "; HUD opacity [0.0 .. 1.0]\n"
        << "; HUD 不透明度 [0.0 .. 1.0]\n"
        << "opacity = " << std::setprecision(2) << clamped.opacity << "\n"
        << "\n"
        << "[hud.colors]\n"
        << "; Hex RGB colors (#RRGGBB). If only primary is set, omitted primary_dim/shadow/glass_fill auto-tint from it.\n"
        << "; 十六进制 RGB 颜色（#RRGGBB）。若仅设置 primary，缺省的 primary_dim/shadow/glass_fill 将根据它自动配色。\n"
        << "primary = " << format_hex_color(clamped.palette.primary) << "\n"
        << "primary_dim = " << format_hex_color(clamped.palette.primary_dim) << "\n"
        << "accent = " << format_hex_color(clamped.palette.accent) << "\n"
        << "caution = " << format_hex_color(clamped.palette.caution) << "\n"
        << "alert = " << format_hex_color(clamped.palette.alert) << "\n"
        << "flash = " << format_hex_color(clamped.palette.flash) << "\n"
        << "shadow = " << format_hex_color(clamped.palette.shadow) << "\n"
        << "glass_fill = " << format_hex_color(clamped.palette.glass_fill) << "\n\n"
        << "[hud.media]\n"
        << "; Enable or disable the Windows GSMTC media playback panel (1 = on, 0 = off).\n"
        << "; 启用或禁用 Windows 媒体播放信息面板（1 = 开，0 = 关）。\n"
        << "enabled = " << (clamped.media.enabled ? 1 : 0) << "\n"
        << "; Panel card layout: portrait (cover on top) | landscape (cover on left).\n"
        << "; 面板布局模式：portrait（竖版，封面在上）| landscape（横版，封面在左）。\n"
        << "layout = " << format_media_layout(clamped.media.layout) << "\n"
        << "; Side of the main HUD where the panel hinges: right | left.\n"
        << "; 面板依附在主 HUD 的哪一侧：right（右侧）| left（左侧）。\n"
        << "side = " << format_media_side(clamped.media.side) << "\n"
        << "; Relative size multiplier for the media wing [0.40 .. 2.50].\n"
        << "; 媒体面板相对缩放倍率 [0.40 .. 2.50]。\n"
        << "scale = " << std::setprecision(2) << clamped.media.scale << "\n"
        << "; Horizontal gap between the main HUD edge and the media panel in meters [0.000 .. 0.300].\n"
        << "; 媒体面板与主 HUD 边缘之间的水平间距，单位为米 [0.000 .. 0.300]。\n"
        << "gap_m = " << std::setprecision(3) << clamped.media.gap_m << "\n"
        << "; Vertical offset relative to the main HUD center in meters [-0.500 .. 0.500].\n"
        << "; 相对于主 HUD 中心的垂直偏移，单位为米 [-0.500 .. 0.500]。\n"
        << "offset_y_m = " << std::setprecision(3) << clamped.media.offset_y_m << "\n"
        << "; Inward angle rotated toward the driver's seat in degrees [0.0 .. 60.0].\n"
        << "; 朝向驾驶座向内偏转的角度，单位为度 [0.0 .. 60.0]。\n"
        << "yaw_deg = " << std::setprecision(1) << clamped.media.yaw_deg << "\n"
        << "; Media panel opacity [0.00 .. 1.00].\n"
        << "; 媒体面板不透明度 [0.00 .. 1.00]。\n"
        << "opacity = " << std::setprecision(2) << clamped.media.opacity << "\n"
        << "; Show album cover art thumbnail (1 = on, 0 = off).\n"
        << "; 是否显示专辑封面缩略图（1 = 开，0 = 关）。\n"
        << "show_cover_art = " << (clamped.media.show_cover_art ? 1 : 0) << "\n"
        << "; Cover art brightness multiplier [0.10 .. 1.50] (also dims automatically with night backlight).\n"
        << "; 专辑封面亮度倍率 [0.10 .. 1.50]（同时随夜间仪表背光自动调暗）。\n"
        << "cover_art_brightness = " << std::setprecision(2) << clamped.media.cover_art_brightness << "\n"
        << "; Auto-hide delay in seconds when paused or stopped (0 = stay visible) [0.0 .. 300.0].\n"
        << "; 暂停或停止后的自动隐藏延迟时间，单位为秒（0 = 保持显示）[0.0 .. 300.0]。\n"
        << "auto_hide_paused_s = " << std::setprecision(1) << clamped.media.auto_hide_paused_s << "\n"
        << "; Enable or disable the bar audio visualizer inside the media panel (1 = on, 0 = off).\n"
        << "; 启用或禁用媒体面板内的柱状音频频谱可视化（1 = 开，0 = 关）。\n"
        << "visualizer = " << (clamped.media.visualizer ? 1 : 0) << "\n"
        << "; Number of frequency bars in the media visualizer [8 .. 32].\n"
        << "; 媒体音频频谱的柱条数量 [8 .. 32]。\n"
        << "visualizer_bars = " << clamped.media.visualizer_bars << "\n"
        << "; Visualizer gain/sensitivity multiplier [0.20 .. 4.00].\n"
        << "; 音频频谱灵敏度倍率 [0.20 .. 4.00]。\n"
        << "visualizer_sensitivity = " << std::setprecision(2) << clamped.media.visualizer_sensitivity << "\n"
        << "; Bar falloff decay factor per update [0.10 .. 0.98] (higher = slower, smoother drop).\n"
        << "; 柱条回落衰减系数 [0.10 .. 0.98]（越高回落越平缓）。\n"
        << "visualizer_decay = " << std::setprecision(2) << clamped.media.visualizer_decay << "\n\n"
        << "[driving_line]\n"
        << "; Renderer: native (Prism3D models) or gpu (DX11 world pass).\n"
        << "; 渲染模式：native（Prism3D 模型）或 gpu（DX11 世界渲染阶段）。\n"
        << "render_mode = " << (clamped.driving_line.render_mode == satnav::DrivingLineRenderMode::gpu ? "gpu" : "native") << "\n"
        << std::setprecision(2)
        << "; Minimum approach distance in meters, extended to 10 seconds at speed.\n"
        << "; 最小提前引导距离，单位为米，高速行驶时延长至 10 秒行程。\n"
        << "lead_distance_m = " << clamped.driving_line.lead_distance_m << "\n"
        << "; Distance traveled while moving diagonally into the required lane.\n"
        << "; 斜向驶入目标车道时行驶的距离。\n"
        << "lane_change_distance_m = " << clamped.driving_line.lane_change_distance_m << "\n"
        << "; Arrow length presets in meters (0.45, 0.90, 1.35 and 1.80).\n"
        << "; 箭头长度预设，单位为米（0.45、0.90、1.35、1.80）。\n"
        << "arrow_length_m = " << clamped.driving_line.arrow_length_m << "\n"
        << "; Height above the route surface in meters.\n"
        << "; 路面引导线高度，单位为米。\n"
        << "road_offset_m = " << std::setprecision(3) << clamped.driving_line.road_offset_m << "\n"
        << "; Driving-line brightness in linear HDR scene units before exposure.\n"
        << "; 曝光前线性 HDR 场景中的引导线亮度。\n"
        << "world_luminance = " << clamped.driving_line.world_luminance << "\n"
        << "; Arrow spacing in meters (minimum 0.50).\n"
        << "; 箭头间距，单位为米（最小值 0.50）。\n"
        << "arrow_interval_m = " << std::setprecision(3) << clamped.driving_line.arrow_interval_m << "\n"
        << "; React to shared-mode external Windows bass beats, excluding ETS2's own sound (1 = on, 0 = off).\n"
        << "; 外部音频低音节拍驱动光斑脉冲（1 = 开，0 = 关），不包含游戏自身音频。\n"
        << "audio_reactive = " << (clamped.driving_line.audio_reactive ? 1 : 0) << "\n"
        << "; Bass beat trigger sensitivity multiplier (1.0 = default).\n"
        << "; 低音节拍触发灵敏度倍率（1.0 为默认值）。\n"
        << "audio_sensitivity = " << clamped.driving_line.audio_sensitivity << "\n"
        << "; Low-pass frequency in Hz [20 .. 400]; smaller values focus on deeper bass.\n"
        << "; 低通滤波截止频率（赫兹）[20 .. 400]，越低越专注于深低音。\n"
        << "audio_bass_cutoff_hz = " << clamped.driving_line.audio_bass_cutoff_hz << "\n"
        << "; Master audio visual multiplier (0 = off, 1.0 = default).\n"
        << "; 音频视觉效果总强度倍率（0 = 关闭，1.0 为默认值）。\n"
        << "audio_intensity = " << clamped.driving_line.audio_intensity << "\n"
        << "; Arrow glow multiplier (0 = off, 1.0 = default).\n"
        << "; 箭头发光强度倍率（0 = 关闭，1.0 为默认值）。\n"
        << "audio_glow_intensity = " << clamped.driving_line.audio_glow_intensity << "\n"
        << "; Arrow vertical lift multiplier (0 = off, 1.0 = default).\n"
        << "; 箭头抬升强度倍率（0 = 关闭，1.0 为默认值）。\n"
        << "audio_lift_intensity = " << clamped.driving_line.audio_lift_intensity << "\n"
        << "; Center thread shimmer multiplier (0 = off, 1.0 = default).\n"
        << "; 中心细线闪烁强度倍率（0 = 关闭，1.0 为默认值）。\n"
        << "audio_thread_intensity = " << clamped.driving_line.audio_thread_intensity << "\n"
        << "; Non-arrow cruise pattern audio deformation, halo and flash multiplier [0.0 .. 4.0] (1.0 = default).\n"
        << "; 非箭头巡航图案的音频形变、光晕与闪光响应倍率 [0.0 .. 4.0]（1.0 为默认值）。\n"
        << "audio_cruise_pattern_intensity = " << clamped.driving_line.audio_cruise_pattern_intensity << "\n"
        << "; Audio-reactive 3D extrusion thickness and pylon height surge multiplier [0.0 .. 4.0] (1.0 = default).\n"
        << "; 音频低音驱动 3D 立体厚度与灯柱高度膨胀的响应倍率 [0.0 .. 4.0]（1.0 为默认值）。\n"
        << "audio_3d_intensity = " << clamped.driving_line.audio_3d_intensity << "\n"
        << "; 3D bevel depth on normal non-cruise navigation arrows [0.00 .. 2.00] (0 = flat 2D, 0.35 = subtle 3D).\n"
        << "; 普通非巡航导航箭头的 3D 立体倒角厚度 [0.00 .. 2.00]（0 = 平面 2D，0.35 = 轻度 3D 立体）。\n"
        << "normal_arrow_3d = " << std::setprecision(2) << clamped.driving_line.normal_arrow_3d << "\n"
        << std::setprecision(3)
        << "; Forward pulse speed offset above truck speed (world speed = truck_speed + this), in m/s.\n"
        << "; 相对于行驶中卡车的光斑前进速度偏移（世界速度 = 车速 + 此值），单位为米/秒。\n"
        << "audio_wave_speed_mps = " << clamped.driving_line.audio_wave_speed_mps << "\n"
        << "; Spatial length of each traveling pulse spot, in meters [1.0 .. 60.0].\n"
        << "; 单个前进脉冲光斑的空间长度，单位为米 [1.0 .. 60.0]。\n"
        << "audio_pulse_length_m = " << clamped.driving_line.audio_pulse_length_m << "\n"
        << "; Distance falloff decay length in meters (0 = no distance fade).\n"
        << "; 光斑随前进距离衰减的特征距离，单位为米（0 = 不随距离衰减）。\n"
        << "audio_falloff_distance_m = " << clamped.driving_line.audio_falloff_distance_m << "\n"
        << "; Minimum interval between triggered beat pulses, in seconds [0.03 .. 1.0].\n"
        << "; 两次低音节拍脉冲之间的最小触发间隔，单位为秒 [0.03 .. 1.0]。\n"
        << "audio_cooldown_s = " << clamped.driving_line.audio_cooldown_s << "\n";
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
    }
    const auto& ct = fatigue.cruise_transform;
    oss << "\n[cruise_transform]\n"
        << "; Enable or disable cruise trace transformation (1 = on, 0 = off).\n"
        << "; 启用或禁用巡航引导线变形（1 = 开，0 = 关）。\n"
        << "enabled = " << (ct.enabled ? 1 : 0) << "\n"
        << "; One mode or a comma-separated list (condense, comet, morse, constellation, double_helix, unzip, runway, maglev, split_wing, origami, breathing, heartbeat, ripple); multiple modes cycle randomly.\n"
        << "; 单个变形模式或以逗号分隔的多个模式（condense 精简、comet 彗星、morse 摩斯、constellation 星阵、double_helix 双螺旋、unzip 展开、runway 跑道、maglev 磁浮、split_wing 分翼、origami 折翼、breathing 呼吸、heartbeat 心跳、ripple 涟漪）；多模式随机轮换。\n"
        << "mode = " << format_cruise_modes(ct.mode) << "\n"
        << "; Follow the manual sequence instead of shuffled modes (1 = on, 0 = off).\n"
        << "; 按手动顺序轮换而非随机模式（1 = 开，0 = 关）。\n"
        << "sequence_override = " << (ct.sequence_override ? 1 : 0) << "\n"
        << "; Ordered loop of comma-separated modes; repeats are allowed.\n"
        << "; 按逗号分隔的模式顺序循环，允许重复。\n"
        << "sequence = " << format_cruise_sequence(ct.sequence) << "\n"
        << "; Random hold duration range for each mode (s) [0.1 .. 600].\n"
        << "; 每种模式的随机保持时间范围（秒）[0.1 .. 600]。\n"
        << "hold_min_s = " << std::setprecision(2) << ct.hold_min_s << "\n"
        << "hold_max_s = " << ct.hold_max_s << "\n"
        << "; Random duration of each complete eased mode switch (s) [0.05 .. 30].\n"
        << "; 每次完整的平滑模式切换的随机时长范围（秒）[0.05 .. 30]。\n"
        << "switch_min_s = " << ct.switch_min_s << "\n"
        << "switch_max_s = " << ct.switch_max_s << "\n"
        << "; Minimum speed to enter/hold cruise transform (m/s).\n"
        << "; 进入或保持巡航变形的最低车速（米/秒）。\n"
        << "cruise_speed_mps = " << std::setprecision(2) << ct.cruise_speed_mps << "\n"
        << "; Sustained cruise seconds before transform wave launches.\n"
        << "; 启动变形波之前持续巡航的时间（秒）。\n"
        << "enter_delay_s = " << std::setprecision(2) << ct.enter_delay_s << "\n"
        << "; Gentle steering below this threshold keeps cruise [0.01 .. 1.0].\n"
        << "; 转向幅度低于此阈值时保持巡航变形 [0.01 .. 1.0]。\n"
        << "steering_threshold = " << std::setprecision(2) << ct.steering_threshold << "\n"
        << "; Upcoming route distance checked for exits, curves, or destination (m).\n"
        << "; 检查前方出口、弯道或目的地的路线距离（米）。\n"
        << "interrupt_lookahead_m = " << std::setprecision(1) << ct.interrupt_lookahead_m << "\n"
        << "; Forward zipper wavefront speed (m/s).\n"
        << "; 变形波前向前传播的速度（米/秒）。\n"
        << "wave_speed_mps = " << std::setprecision(1) << ct.wave_speed_mps << "\n"
        << "; Per-piece smooth easing and reassembly time (s).\n"
        << "; 每个箭头平滑变形及复原的时间（秒）。\n"
        << "transition_s = " << std::setprecision(2) << ct.transition_s << "\n"
        << "; Lateral lane-edge offset for split_wing and unzip (m).\n"
        << "; split_wing 和 unzip 模式下朝车道边缘的横向偏移（米）。\n"
        << "split_offset_m = " << std::setprecision(2) << ct.split_offset_m << "\n"
        << "; Inward upward tilt for split_wing in degrees (0 stays flat).\n"
        << "; split_wing 模式下向内上倾角度（度，0 为水平）。\n"
        << "wing_roll_deg = " << std::setprecision(1) << ct.wing_roll_deg << "\n"
        << "; Keep 1 in every N arrows as a pace gate in condense mode [2 .. 30].\n"
        << "; condense 模式每 N 个箭头保留 1 个作为节奏标记 [2 .. 30]。\n"
        << "condense_stride = " << ct.condense_stride << "\n"
        << "; Extra vertical lift on surviving pace gates in condense mode (m).\n"
        << "; condense 模式下保留箭头的额外抬升高度（米）。\n"
        << "condense_lift_m = " << std::setprecision(2) << ct.condense_lift_m << "\n"
        << "; Minimalist luminous hairline thread along the centerline during cruise transform (1 = on, 0 = off).\n"
        << "; 巡航变形期间沿中心线显示简洁的发光细线（1 = 开，0 = 关）。\n"
        << "center_thread = " << (ct.center_thread ? 1 : 0) << "\n";
    for (const auto& s : cruise_ext_floats) {
        oss << "; " << s.comment << "\n"
            << s.key << " = " << std::setprecision(s.precision) << ct.*s.value << "\n";
    }
    return oss.str();
}

HudConfig parse_hud_config_impl(std::string_view text, std::string* report, bool* has_missing_keys) {
    HudConfig cfg;
    std::ostringstream problems;
    std::string section;

    constexpr std::uint64_t kAllKnownKeysMask =
        (1ull << (41 + fatigue_key_count + cruise_transform_key_count)) - 1ull;
    constexpr std::uint64_t kNewAudioKeysMask =
        (1ull << 30) | (1ull << 31) | (1ull << 32) | (1ull << 33) | (1ull << 34) |
        (1ull << 35) | (1ull << 36) | (1ull << 37);
    constexpr std::uint32_t kAllMediaKeysMask = (1u << 15) - 1u;
    constexpr std::uint64_t kAllCtExtKeysMask = (1ull << std::size(cruise_ext_floats)) - 1ull;
    std::uint64_t seen_keys = 0;
    std::uint32_t seen_media_keys = 0;
    std::uint64_t seen_ct_ext_keys = 0;
    std::uint8_t seen_cycle_keys = 0;
    bool seen_cruise_pattern_audio = false;
    bool seen_audio_3d = false;
    bool seen_normal_arrow_3d = false;
    bool seen_level_horizon = false;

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
            // Migrate retired settings cleanly without parse warnings.
            if (is_retired_driving_line_key(key)) continue;
            if (key == "drift_flash_distance_m") {
                float value;
                if (parse_float_strict(val, value) && std::isfinite(value) && value >= 0.001f)
                    legacy_drift_distance = value;
                else problems << " invalid anti-fatigue setting '" << id << "': '" << val << "';";
                continue;
            }
            auto& fatigue = cfg.driving_line.anti_fatigue;
            std::uint64_t bit = 1ull << 38;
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
            if (found) {
                if (!valid) problems << " invalid anti-fatigue setting '" << id << "': '" << val << "';";
                continue;
            }
        }

        if (section == "hud.media") {
            auto& m = cfg.media;
            auto parse_media_float = [&](std::uint32_t bit, float& target) {
                seen_media_keys |= 1u << bit;
                float value = 0.0f;
                if (parse_float_strict(val, value) && std::isfinite(value)) target = value;
                else problems << " invalid media setting '" << id << "': '" << val << "';";
            };
            if (key == "enabled") {
                seen_media_keys |= 1u << 0;
                if (!parse_bool_strict(val, m.enabled))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else if (key == "layout") {
                seen_media_keys |= 1u << 1;
                if (!parse_media_layout(val, m.layout))
                    problems << " invalid layout for '" << id << "': '" << val << "';";
            } else if (key == "side") {
                seen_media_keys |= 1u << 2;
                if (!parse_media_side(val, m.side))
                    problems << " invalid side for '" << id << "': '" << val << "';";
            } else if (key == "scale") {
                parse_media_float(3, m.scale);
            } else if (key == "gap_m") {
                parse_media_float(4, m.gap_m);
            } else if (key == "offset_y_m") {
                parse_media_float(5, m.offset_y_m);
            } else if (key == "yaw_deg") {
                parse_media_float(6, m.yaw_deg);
            } else if (key == "opacity") {
                parse_media_float(7, m.opacity);
            } else if (key == "show_cover_art") {
                seen_media_keys |= 1u << 8;
                if (!parse_bool_strict(val, m.show_cover_art))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else if (key == "cover_art_brightness") {
                parse_media_float(9, m.cover_art_brightness);
            } else if (key == "auto_hide_paused_s") {
                parse_media_float(10, m.auto_hide_paused_s);
            } else if (key == "visualizer") {
                seen_media_keys |= 1u << 11;
                if (!parse_bool_strict(val, m.visualizer))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else if (key == "visualizer_bars") {
                seen_media_keys |= 1u << 12;
                int bars = 0;
                const auto res = std::from_chars(val.data(), val.data() + val.size(), bars);
                if (res.ec == std::errc{} && res.ptr == val.data() + val.size()) m.visualizer_bars = bars;
                else problems << " invalid integer for '" << id << "': '" << val << "';";
            } else if (key == "visualizer_sensitivity") {
                parse_media_float(13, m.visualizer_sensitivity);
            } else if (key == "visualizer_decay") {
                parse_media_float(14, m.visualizer_decay);
            } else {
                problems << " unknown setting '" << id << "';";
            }
            continue;
        }

        if (section == "cruise_transform") {
            cfg.driving_line.audio_cruise_pattern_intensity =
        std::clamp(cfg.driving_line.audio_cruise_pattern_intensity, 0.0f, 4.0f);
    cfg.driving_line.audio_3d_intensity =
        std::clamp(cfg.driving_line.audio_3d_intensity, 0.0f, 4.0f);
    cfg.driving_line.normal_arrow_3d =
        std::clamp(cfg.driving_line.normal_arrow_3d, 0.0f, 2.0f);

    auto& ct = cfg.driving_line.anti_fatigue.cruise_transform;
            constexpr std::size_t kCtBase = 38 + fatigue_key_count;
            auto parse_ct_value = [&](float& target) {
                float value = 0.0f;
                if (parse_float_strict(val, value) && std::isfinite(value)) target = value;
                else problems << " invalid cruise_transform setting '" << id << "': '" << val << "';";
            };
            auto parse_ct_float = [&](std::size_t offset, float& target) {
                seen_keys |= 1ull << (kCtBase + offset);
                parse_ct_value(target);
            };
            auto parse_cycle_float = [&](unsigned offset, float& target) {
                seen_cycle_keys |= 1u << offset;
                parse_ct_value(target);
            };
            if (key == "enabled") {
                seen_keys |= 1ull << (kCtBase + 0);
                if (!parse_bool_strict(val, ct.enabled))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else if (key == "mode") {
                seen_keys |= 1ull << (kCtBase + 1);
                if (!parse_cruise_modes(val, ct.mode))
                    problems << " invalid mode for '" << id << "': '" << val << "';";
            } else if (key == "sequence_override") {
                seen_cycle_keys |= 1u << 4;
                if (!parse_bool_strict(val, ct.sequence_override))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else if (key == "sequence") {
                seen_cycle_keys |= 1u << 5;
                if (!parse_cruise_sequence(val, ct.sequence))
                    problems << " invalid sequence for '" << id << "': '" << val << "';";
            } else if (key == "hold_min_s") {
                parse_cycle_float(0, ct.hold_min_s);
            } else if (key == "hold_max_s") {
                parse_cycle_float(1, ct.hold_max_s);
            } else if (key == "switch_min_s") {
                parse_cycle_float(2, ct.switch_min_s);
            } else if (key == "switch_max_s") {
                parse_cycle_float(3, ct.switch_max_s);
            } else if (key == "cruise_speed_mps") {
                parse_ct_float(2, ct.cruise_speed_mps);
            } else if (key == "enter_delay_s") {
                parse_ct_float(3, ct.enter_delay_s);
            } else if (key == "steering_threshold") {
                parse_ct_float(4, ct.steering_threshold);
            } else if (key == "interrupt_lookahead_m") {
                parse_ct_float(5, ct.interrupt_lookahead_m);
            } else if (key == "wave_speed_mps") {
                parse_ct_float(6, ct.wave_speed_mps);
            } else if (key == "transition_s") {
                parse_ct_float(7, ct.transition_s);
            } else if (key == "split_offset_m") {
                parse_ct_float(8, ct.split_offset_m);
            } else if (key == "wing_roll_deg") {
                parse_ct_float(9, ct.wing_roll_deg);
            } else if (key == "condense_stride") {
                seen_keys |= 1ull << (kCtBase + 10);
                int value = 0;
                const auto res = std::from_chars(val.data(), val.data() + val.size(), value);
                if (res.ec == std::errc{} && res.ptr == val.data() + val.size()) ct.condense_stride = value;
                else problems << " invalid integer for '" << id << "': '" << val << "';";
            } else if (key == "condense_lift_m") {
                parse_ct_float(11, ct.condense_lift_m);
            } else if (key == "center_thread") {
                seen_keys |= 1ull << (kCtBase + 12);
                if (!parse_bool_strict(val, ct.center_thread))
                    problems << " invalid bool for '" << id << "': '" << val << "';";
            } else {
                bool matched_ext = false;
                for (std::size_t idx = 0; idx < std::size(cruise_ext_floats); ++idx) {
                    if (key == cruise_ext_floats[idx].key) {
                        seen_ct_ext_keys |= 1ull << idx;
                        parse_ct_value(ct.*cruise_ext_floats[idx].value);
                        matched_ext = true;
                        break;
                    }
                }
                if (!matched_ext) problems << " unknown setting '" << id << "';";
            }
            continue;
        }

        if (id == "driving_line.render_mode") {
            seen_keys |= 1ull << (40 + fatigue_key_count + cruise_transform_key_count);
            if (val == "native") cfg.driving_line.render_mode = satnav::DrivingLineRenderMode::native;
            else if (val == "gpu") cfg.driving_line.render_mode = satnav::DrivingLineRenderMode::gpu;
            else problems << " invalid render mode for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.lead_distance_m" || id == "driving_line.lane_change_distance_m") {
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
        } else if (id == "driving_line.road_offset_m" || id == "driving_line.world_luminance") {
            const bool offset = id == "driving_line.road_offset_m";
            seen_keys |= 1ull << (38 + fatigue_key_count + cruise_transform_key_count + (offset ? 0 : 1));
            float value;
            if (parse_float_strict(val, value) && std::isfinite(value) && value >= 0.0f)
                (offset ? cfg.driving_line.road_offset_m : cfg.driving_line.world_luminance) = value;
            else problems << " invalid world driving line value for '" << id << "': '" << val << "';";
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
        } else if (id == "driving_line.audio_glow_intensity") {
            seen_keys |= 1ull << 35;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_glow_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_lift_intensity") {
            seen_keys |= 1ull << 36;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_lift_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_thread_intensity") {
            seen_keys |= 1ull << 37;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_thread_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_cruise_pattern_intensity") {
            seen_cruise_pattern_audio = true;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_cruise_pattern_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_3d_intensity") {
            seen_audio_3d = true;
            float intensity;
            if (parse_float_strict(val, intensity) && std::isfinite(intensity) && intensity >= 0.0f)
                cfg.driving_line.audio_3d_intensity = intensity;
            else problems << " invalid intensity for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.normal_arrow_3d") {
            seen_normal_arrow_3d = true;
            float depth;
            if (parse_float_strict(val, depth) && std::isfinite(depth) && depth >= 0.0f)
                cfg.driving_line.normal_arrow_3d = depth;
            else problems << " invalid 3d depth for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_pulse_length_m") {
            seen_keys |= 1ull << 32;
            float length;
            if (parse_float_strict(val, length) && std::isfinite(length) && length >= 1.0f && length <= 60.0f)
                cfg.driving_line.audio_pulse_length_m = length;
            else problems << " invalid pulse length for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_falloff_distance_m") {
            seen_keys |= 1ull << 33;
            float falloff;
            if (parse_float_strict(val, falloff) && std::isfinite(falloff) && falloff >= 0.0f)
                cfg.driving_line.audio_falloff_distance_m = falloff;
            else problems << " invalid falloff distance for '" << id << "': '" << val << "';";
        } else if (id == "driving_line.audio_cooldown_s") {
            seen_keys |= 1ull << 34;
            float cooldown;
            if (parse_float_strict(val, cooldown) && std::isfinite(cooldown) && cooldown >= 0.03f && cooldown <= 1.0f)
                cfg.driving_line.audio_cooldown_s = cooldown;
            else problems << " invalid cooldown for '" << id << "': '" << val << "';";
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
        } else if (id == "hud.level_horizon") {
            seen_level_horizon = true;
            if (!parse_bool_strict(val, cfg.visibility.level_horizon))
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
    if (has_missing_keys) {
        *has_missing_keys = (seen_keys != kAllKnownKeysMask) || (seen_media_keys != kAllMediaKeysMask) ||
                            (seen_ct_ext_keys != kAllCtExtKeysMask) || seen_cycle_keys != 0x3f ||
                            !seen_cruise_pattern_audio || !seen_audio_3d || !seen_normal_arrow_3d || !seen_level_horizon;
    }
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
