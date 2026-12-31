#include "hud/hud_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

namespace hud {

namespace {

constexpr float kMpsToKmh = 3.6f;
constexpr float kGravity = 9.80665f;
constexpr float kRadToDeg = 180.0f / std::numbers::pi_v<float>;

constexpr float kSpeedTapeHalfSpanKmh = 35.0f;
constexpr float kHeadingTapeHalfSpanDeg = 45.0f;
constexpr float kPitchCombinerHalfSpanDeg = 20.0f;

const char* cardinal_label(int deg_mod_360) {
    switch (deg_mod_360) {
    case 0:   return "N";
    case 45:  return "NE";
    case 90:  return "E";
    case 135: return "SE";
    case 180: return "S";
    case 225: return "SW";
    case 270: return "W";
    case 315: return "NW";
    default:  return nullptr;
    }
}

} // namespace

std::string format_gear(std::int32_t displayed_gear) {
    if (displayed_gear == 0) return "N";
    if (displayed_gear < 0) {
        return displayed_gear == -1 ? "R" : ("R" + std::to_string(-displayed_gear));
    }
    return std::to_string(displayed_gear);
}

std::string format_nav_distance(float meters) {
    if (meters < 0.0f) meters = 0.0f;
    char buf[32]{};
    if (meters < 1000.0f) {
        const int rounded = static_cast<int>(std::lround(meters / 10.0f) * 10);
        std::snprintf(buf, sizeof(buf), "%d m", rounded);
    } else if (meters < 10000.0f) {
        const float tenths = std::floor(meters / 100.0f + 0.5f) * 0.1f;
        std::snprintf(buf, sizeof(buf), "%.1f km", tenths);
    } else {
        std::snprintf(buf, sizeof(buf), "%.0f km", meters / 1000.0f);
    }
    return buf;
}

std::string format_nav_eta(float seconds) {
    if (seconds < 0.0f) seconds = 0.0f;
    const int total_min = std::max(1, static_cast<int>(std::lround(seconds / 60.0f)));
    const int hours = total_min / 60;
    const int mins = total_min % 60;
    char buf[32]{};
    if (hours > 0) {
        std::snprintf(buf, sizeof(buf), "%dh %02dm", hours, mins);
    } else {
        std::snprintf(buf, sizeof(buf), "%dm", mins);
    }
    return buf;
}

float wrap_heading_deg(float deg) {
    float r = std::fmod(deg, 360.0f);
    if (r < 0.0f) r += 360.0f;
    if (r >= 360.0f) r -= 360.0f;
    return r;
}

HudFrameState build_hud_state(const TelemetrySnapshot& t, double time_sec) {
    HudFrameState out{};
    out.minimap = t.minimap;
    out.gpu_minimap = t.gpu_minimap;
    out.active = t.electric_enabled;

    // --- 1. Left Speed Tape ---
    const float speed_kmh = std::fabs(t.speed_mps) * kMpsToKmh;
    out.speed.speed_kmh = speed_kmh;
    out.speed.reverse = t.speed_mps < -0.1f;

    if (t.speed_limit_mps > 0.5f) {
        out.speed.has_speed_limit = true;
        out.speed.speed_limit_kmh = t.speed_limit_mps * kMpsToKmh;
        out.speed.overspeed = speed_kmh > out.speed.speed_limit_kmh + 3.0f;
        out.speed.speed_limit_offset = std::clamp(
            (out.speed.speed_limit_kmh - speed_kmh) / kSpeedTapeHalfSpanKmh, -1.0f, 1.0f);
    }
    if (t.cruise_control_mps > 0.5f) {
        out.speed.cruise_active = true;
        out.speed.cruise_kmh = t.cruise_control_mps * kMpsToKmh;
        out.speed.cruise_offset = std::clamp(
            (out.speed.cruise_kmh - speed_kmh) / kSpeedTapeHalfSpanKmh, -1.0f, 1.0f);
    }

    const int min_tick = std::max(0, static_cast<int>(std::floor((speed_kmh - kSpeedTapeHalfSpanKmh) / 5.0f)) * 5);
    const int max_tick = static_cast<int>(std::ceil((speed_kmh + kSpeedTapeHalfSpanKmh) / 5.0f)) * 5;
    for (int v = min_tick; v <= max_tick; v += 5) {
        const float offset = (static_cast<float>(v) - speed_kmh) / kSpeedTapeHalfSpanKmh;
        if (offset < -1.02f || offset > 1.02f) continue;
        TapeTick tick{};
        tick.value = static_cast<float>(v);
        tick.normalized_offset = offset;
        tick.major = (v % 10 == 0);
        if (tick.major) tick.label = std::to_string(v);
        out.speed.ticks.push_back(std::move(tick));
    }

    // --- 2. Right Racing Powertrain Cluster ---
    const float rpm_limit = std::max(1000.0f, t.rpm_limit);
    const float rpm = std::clamp(t.engine_rpm, 0.0f, rpm_limit * 1.1f);
    const float rpm_ratio = std::clamp(rpm / rpm_limit, 0.0f, 1.0f);
    out.powertrain.rpm = rpm;
    out.powertrain.rpm_limit = rpm_limit;
    out.powertrain.rpm_ratio = rpm_ratio;
    out.powertrain.gear_label = format_gear(t.displayed_gear);
    out.powertrain.throttle = std::clamp(t.throttle, 0.0f, 1.0f);
    out.powertrain.brake = std::clamp(t.brake, 0.0f, 1.0f);
    out.powertrain.retarder_level = t.retarder_level;
    out.powertrain.retarder_ratio = t.retarder_steps > 0
        ? std::clamp(static_cast<float>(t.retarder_level) / static_cast<float>(t.retarder_steps), 0.0f, 1.0f)
        : 0.0f;

    // Progressive F1/GT shift lights: light from 58% to 94% RPM, flash >= 94%.
    constexpr float kShiftStart = 0.58f;
    constexpr float kShiftFlash = 0.94f;
    out.powertrain.redline = rpm_ratio >= kShiftFlash;
    out.powertrain.shift_flash_on = std::fmod(std::fabs(time_sec), 0.20) < 0.10;
    for (std::size_t i = 0; i < PowertrainState::kShiftLedCount; ++i) {
        if (out.powertrain.redline) {
            out.powertrain.shift_leds[i] = out.powertrain.shift_flash_on
                ? ShiftLedState::flash : ShiftLedState::off;
            continue;
        }
        const float led_threshold = kShiftStart +
            (kShiftFlash - kShiftStart) * (static_cast<float>(i) / static_cast<float>(PowertrainState::kShiftLedCount));
        if (rpm_ratio < led_threshold) {
            out.powertrain.shift_leds[i] = ShiftLedState::off;
        } else if (i < 4) {
            out.powertrain.shift_leds[i] = ShiftLedState::green;
        } else if (i < 8) {
            out.powertrain.shift_leds[i] = ShiftLedState::amber;
        } else {
            out.powertrain.shift_leds[i] = ShiftLedState::red;
        }
    }

    // --- 3. Top Heading Tape & Center Avionics Combiner ---
    const float hdg = wrap_heading_deg(t.heading_deg);
    out.attitude.heading_deg = hdg;
    char hdg_buf[8]{};
    const int hdg_int = static_cast<int>(std::lround(hdg)) % 360;
    std::snprintf(hdg_buf, sizeof(hdg_buf), "%03d", hdg_int);
    out.attitude.heading_text = hdg_buf;

    const int base_deg = static_cast<int>(std::floor((hdg - kHeadingTapeHalfSpanDeg) / 5.0f)) * 5;
    const int end_deg  = static_cast<int>(std::ceil((hdg + kHeadingTapeHalfSpanDeg) / 5.0f)) * 5;
    for (int d = base_deg; d <= end_deg; d += 5) {
        const float diff = static_cast<float>(d) - hdg;
        const float offset = diff / kHeadingTapeHalfSpanDeg;
        if (offset < -1.02f || offset > 1.02f) continue;

        int wrapped = d % 360;
        if (wrapped < 0) wrapped += 360;

        TapeTick tick{};
        tick.value = static_cast<float>(wrapped);
        tick.normalized_offset = offset;
        tick.major = (wrapped % 15 == 0);
        if (const char* card = cardinal_label(wrapped)) {
            tick.label = card;
            tick.major = true;
        } else if (wrapped % 30 == 0) {
            char b[8]{};
            std::snprintf(b, sizeof(b), "%02d", wrapped / 10);
            tick.label = b;
        }
        out.attitude.heading_ticks.push_back(std::move(tick));
    }

    const float pitch_deg = t.pitch_rad * kRadToDeg;
    out.attitude.pitch_deg = pitch_deg;
    out.attitude.roll_rad = t.roll_rad;
    for (int deg = -30; deg <= 30; deg += 5) {
        if (deg == 0) continue;
        const float rel = static_cast<float>(deg) - pitch_deg;
        const float norm = rel / kPitchCombinerHalfSpanDeg;
        if (norm < -1.15f || norm > 1.15f) continue;
        out.attitude.pitch_rungs.push_back({deg, norm});
    }

    // Flight-path velocity marker (derived from vehicle-frame velocity slip & climb angle).
    const float fwd_speed = -t.local_velocity_mps.z; // -Z is forward in ETS2
    if (fwd_speed > 2.0f) {
        const float slip_rad = std::atan2(t.local_velocity_mps.x, fwd_speed);
        const float climb_rad = std::atan2(t.local_velocity_mps.y, fwd_speed);
        out.attitude.flight_path_offset.x = std::clamp((slip_rad * kRadToDeg) / 15.0f, -0.85f, 0.85f);
        out.attitude.flight_path_offset.y = std::clamp((climb_rad * kRadToDeg) / kPitchCombinerHalfSpanDeg, -0.85f, 0.85f);
    }

    // --- 4. Bottom G-Force, Annunciators & SatNav ---
    // In vehicle frame (+X right, -Z forward), positive longitudinal accel is -Z.
    out.dynamics.lateral_g = std::clamp(t.local_acceleration_mps2.x / kGravity, -1.5f, 1.5f);
    out.dynamics.longitudinal_g = std::clamp(-t.local_acceleration_mps2.z / kGravity, -1.5f, 1.5f);

    if (t.navigation_distance_m > 1.0f) {
        out.dynamics.has_navigation = true;
        out.dynamics.nav_distance_text = format_nav_distance(t.navigation_distance_m);
        out.dynamics.nav_eta_text = format_nav_eta(t.navigation_time_s);
    }

    out.dynamics.parking_brake = t.parking_brake;
    out.dynamics.motor_brake = t.motor_brake;
    out.dynamics.blinker_left = t.blinker_left;
    out.dynamics.blinker_right = t.blinker_right;
    out.dynamics.high_beam = t.high_beam;
    out.dynamics.air_pressure_warning = t.air_pressure_warning;
    out.dynamics.fuel_warning = t.fuel_warning;
    out.dynamics.water_temp_warning = t.water_temp_warning;
    out.dynamics.brightness = std::clamp(0.75f + 0.25f * (1.0f - t.dashboard_backlight * 0.4f), 0.65f, 1.0f);

    return out;
}

std::string format_media_time(double seconds) {
    if (!std::isfinite(seconds) || seconds < 0.0) seconds = 0.0;
    const auto total = static_cast<long long>(std::floor(seconds + 0.001));
    const long long hrs = total / 3600;
    const long long mins = (total % 3600) / 60;
    const long long secs = total % 60;
    char buf[32]{};
    if (hrs > 0) {
        std::snprintf(buf, sizeof(buf), "%lld:%02lld:%02lld", hrs, mins, secs);
    } else {
        std::snprintf(buf, sizeof(buf), "%lld:%02lld", mins, secs);
    }
    return buf;
}

MediaPanelState build_media_panel_state(const MediaSnapshot& snapshot,
                                        const MediaPanelConfig& cfg,
                                        double now_steady_s,
                                        float hud_brightness,
                                        const AudioSpectrumSnapshot* spectrum) {
    MediaPanelState out{};
    out.layout = cfg.layout;
    out.status = snapshot.status;
    out.show_cover_art = cfg.show_cover_art;
    out.cover_art_brightness = std::clamp(cfg.cover_art_brightness * hud_brightness, 0.05f, 1.5f);
    out.time_sec = now_steady_s;

    if (!cfg.enabled || !snapshot.has_session || snapshot.status == MediaPlaybackStatus::closed) {
        out.visible = false;
        return out;
    }

    const bool paused_or_stopped =
        snapshot.status == MediaPlaybackStatus::paused ||
        snapshot.status == MediaPlaybackStatus::stopped;

    float alpha = 1.0f;
    if (paused_or_stopped && cfg.auto_hide_paused_s > 0.0f) {
        const double paused_elapsed = std::max(0.0, now_steady_s - snapshot.status_changed_steady_s);
        if (paused_elapsed >= static_cast<double>(cfg.auto_hide_paused_s)) {
            out.visible = false;
            return out;
        }
        constexpr double kFadeWindowS = 0.6;
        const double remaining = static_cast<double>(cfg.auto_hide_paused_s) - paused_elapsed;
        if (remaining < kFadeWindowS) {
            alpha = static_cast<float>(std::clamp(remaining / kFadeWindowS, 0.0, 1.0));
        }
    }

    out.visible = true;
    out.alpha_scale = alpha;
    out.title = snapshot.title.empty() ? "NO TRACK TITLE" : snapshot.title;
    out.artist = snapshot.artist;
    out.album = snapshot.album;
    out.source_app = snapshot.source_app;
    out.art_generation = snapshot.art_generation;
    out.artwork = snapshot.artwork;

    if (snapshot.duration_s > 0.5 && std::isfinite(snapshot.duration_s)) {
        double pos = snapshot.position_s;
        if (snapshot.status == MediaPlaybackStatus::playing) {
            const double dt = std::max(0.0, now_steady_s - snapshot.timeline_updated_steady_s);
            const double rate = std::clamp(snapshot.playback_rate, 0.25, 4.0);
            pos += dt * rate;
        }
        pos = std::clamp(pos, 0.0, snapshot.duration_s);
        out.has_duration = true;
        out.progress = static_cast<float>(pos / snapshot.duration_s);
        out.elapsed_text = format_media_time(pos);
        out.duration_text = format_media_time(snapshot.duration_s);
    }

    if (cfg.visualizer) {
        out.show_visualizer = true;
        out.visualizer_bar_count = std::clamp(cfg.visualizer_bars, 8, static_cast<int>(AudioSpectrumSnapshot::kMaxBands));
        if (spectrum && spectrum->band_count > 0) {
            out.visualizer_bar_count = std::clamp(spectrum->band_count, 8, static_cast<int>(AudioSpectrumSnapshot::kMaxBands));
            out.visualizer_bands = spectrum->bands;
            out.visualizer_peaks = spectrum->peaks;
        }
    }

    return out;
}

} // namespace hud
