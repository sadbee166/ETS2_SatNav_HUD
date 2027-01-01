#include "hud/hud_painter.hpp"
#include "hud/minimap.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>

namespace hud {

namespace {

struct PaintPalette {
    const HudPalette& p;
    float br;

    ImU32 rgba(RgbColor c, int a, float brightness = 1.0f) const {
        const auto scale = [&](std::uint8_t v) -> int {
            return std::clamp(static_cast<int>(std::lround(v * brightness)), 0, 255);
        };
        return IM_COL32(scale(c.r), scale(c.g), scale(c.b), std::clamp(a, 0, 255));
    }

    ImU32 primary(int a = 242) const { return rgba(p.primary, a, br); }
    ImU32 primary_dim(int a = 150) const { return rgba(p.primary_dim, a, br); }
    ImU32 accent(int a = 240) const { return rgba(p.accent, a, br); }
    ImU32 caution(int a = 248) const { return rgba(p.caution, a, br); }
    ImU32 alert(int a = 250) const { return rgba(p.alert, a, br); }
    ImU32 flash(int a = 255) const { return rgba(p.flash, a); }
    ImU32 shadow(int a = 155) const { return rgba(p.shadow, a); }
    ImU32 glass_fill(int a = 54) const { return rgba(p.glass_fill, a); }
};

void draw_text_shadow(ImDrawList* draw, const PaintPalette& pal, ImFont* font, float size, ImVec2 pos,
                      ImU32 color, const char* text) {
    draw->AddText(font, size, ImVec2(pos.x + 1.5f, pos.y + 1.5f), pal.shadow(175), text);
    draw->AddText(font, size, pos, color, text);
}

void draw_text_centered(ImDrawList* draw, const PaintPalette& pal, ImFont* font, float size, ImVec2 center,
                        ImU32 color, const char* text) {
    const ImVec2 sz = font ? font->CalcTextSizeA(size, FLT_MAX, 0.0f, text) : ImGui::CalcTextSize(text);
    draw_text_shadow(draw, pal, font, size, ImVec2(center.x - sz.x * 0.5f, center.y - sz.y * 0.5f), color, text);
}

void draw_text_right(ImDrawList* draw, const PaintPalette& pal, ImFont* font, float size, ImVec2 right_mid,
                     ImU32 color, const char* text) {
    const ImVec2 sz = font ? font->CalcTextSizeA(size, FLT_MAX, 0.0f, text) : ImGui::CalcTextSize(text);
    draw_text_shadow(draw, pal, font, size, ImVec2(right_mid.x - sz.x, right_mid.y - sz.y * 0.5f), color, text);
}

void draw_line_shadow(ImDrawList* draw, const PaintPalette& pal, ImVec2 a, ImVec2 b, ImU32 color, float thickness) {
    draw->AddLine(ImVec2(a.x + 1.0f, a.y + 1.0f), ImVec2(b.x + 1.0f, b.y + 1.0f), pal.shadow(130), thickness + 1.2f);
    draw->AddLine(a, b, color, thickness);
}

void draw_chamfer_box(ImDrawList* draw, ImVec2 mn, ImVec2 mx, float cut,
                      ImU32 fill, ImU32 border, float thickness = 2.0f) {
    const ImVec2 pts[8] = {
        {mn.x + cut, mn.y}, {mx.x - cut, mn.y},
        {mx.x, mn.y + cut}, {mx.x, mx.y - cut},
        {mx.x - cut, mx.y}, {mn.x + cut, mx.y},
        {mn.x, mx.y - cut}, {mn.x, mn.y + cut}
    };
    if ((fill >> 24) > 0) draw->AddConvexPolyFilled(pts, 8, fill);
    draw->AddPolyline(pts, 8, border, ImDrawFlags_Closed, thickness);
}

void draw_corner_brackets(ImDrawList* draw, const PaintPalette& pal, ImVec2 mn, ImVec2 mx, float len, ImU32 col, float t = 2.0f) {
    // Top-left
    draw_line_shadow(draw, pal, {mn.x, mn.y + len}, {mn.x, mn.y}, col, t);
    draw_line_shadow(draw, pal, {mn.x, mn.y}, {mn.x + len, mn.y}, col, t);
    // Top-right
    draw_line_shadow(draw, pal, {mx.x - len, mn.y}, {mx.x, mn.y}, col, t);
    draw_line_shadow(draw, pal, {mx.x, mn.y}, {mx.x, mn.y + len}, col, t);
    // Bottom-left
    draw_line_shadow(draw, pal, {mn.x, mx.y - len}, {mn.x, mx.y}, col, t);
    draw_line_shadow(draw, pal, {mn.x, mx.y}, {mn.x + len, mx.y}, col, t);
    // Bottom-right
    draw_line_shadow(draw, pal, {mx.x - len, mx.y}, {mx.x, mx.y}, col, t);
    draw_line_shadow(draw, pal, {mx.x, mx.y}, {mx.x, mx.y - len}, col, t);
}

void paint_heading_tape(ImDrawList* draw, const HudFrameState& s, const HudFonts& f, const PaintPalette& pal) {
    if (s.visibility.show_heading) {
        const float cx = 640.0f;
        const float left = 350.0f;
        const float right = 930.0f;
        const float half_w = (right - left) * 0.5f;
        const float base_y = 78.0f;

        const ImU32 pri = pal.primary();
        const ImU32 dim = pal.primary_dim(160);

        draw_line_shadow(draw, pal, {left, base_y}, {right, base_y}, dim, 1.8f);
        // Subtle end ticks
        draw_line_shadow(draw, pal, {left, base_y - 8.0f}, {left, base_y + 4.0f}, dim, 1.8f);
        draw_line_shadow(draw, pal, {right, base_y - 8.0f}, {right, base_y + 4.0f}, dim, 1.8f);

        draw->PushClipRect({left, 20.0f}, {right, base_y + 16.0f}, true);
        for (const auto& tick : s.attitude.heading_ticks) {
            const float x = cx + tick.normalized_offset * half_w;
            const float h = tick.major ? 14.0f : 7.0f;
            draw_line_shadow(draw, pal, {x, base_y}, {x, base_y - h}, tick.major ? pri : dim, tick.major ? 2.2f : 1.5f);
            if (!tick.label.empty()) {
                const bool is_cardinal = tick.label[0] >= 'A' && tick.label[0] <= 'Z';
                draw_text_centered(draw, pal, f.regular, is_cardinal ? 22.0f : 18.0f,
                                   {x, base_y - 26.0f}, is_cardinal ? pal.accent() : pri, tick.label.c_str());
            }
        }
        draw->PopClipRect();

        // Lubber triangle & boxed digital heading
        const ImVec2 tri[3] = {{cx, base_y + 2.0f}, {cx - 7.0f, base_y + 13.0f}, {cx + 7.0f, base_y + 13.0f}};
        draw->AddTriangleFilled(tri[0], tri[1], tri[2], pri);
        draw_chamfer_box(draw, {cx - 38.0f, base_y + 15.0f}, {cx + 38.0f, base_y + 47.0f},
                         6.0f, pal.glass_fill(120), pri, 2.0f);
        draw_text_centered(draw, pal, f.medium, 24.0f, {cx, base_y + 31.0f}, pri, s.attitude.heading_text.c_str());
    }

    // Turn signal chevrons flanking heading tape
    auto draw_blinker = [&](float bx, float dir, bool on) {
        const ImU32 c = on ? pal.primary(255) : pal.primary_dim(35);
        for (int i = 0; i < 2; ++i) {
            const float ox = bx + dir * static_cast<float>(i) * 16.0f;
            const ImVec2 p[3] = {
                {ox + dir * 12.0f, 54.0f},
                {ox, 66.0f},
                {ox + dir * 12.0f, 78.0f}
            };
            draw->AddPolyline(p, 3, c, 0, on ? 3.5f : 2.0f);
        }
    };
    draw_blinker(292.0f, 1.0f, s.dynamics.blinker_left);
    draw_blinker(988.0f, -1.0f, s.dynamics.blinker_right);
}

void paint_center_combiner(ImDrawList* draw, const HudFrameState& s, const HudFonts& f, const PaintPalette& pal) {
    const float cx = 640.0f;
    const float cy = 355.0f;
    const float half_h = 165.0f;
    const ImU32 pri = pal.primary();
    const ImU32 dim = pal.primary_dim(145);

    if (s.visibility.show_combiner_brackets) {
        // Subtle HUD combiner corner brackets
        draw_corner_brackets(draw, pal, {368.0f, 152.0f}, {912.0f, 540.0f}, 18.0f, pal.primary_dim(100), 1.8f);
    }

    if (s.visibility.show_roll) {
        // Top roll/bank arc
        const float arc_r = 154.0f;
        const float arc_cy = cy - 22.0f;
        const float deg_to_rad = std::numbers::pi_v<float> / 180.0f;
        for (int deg = -30; deg <= 30; deg += 10) {
            const float a = (-90.0f + static_cast<float>(deg)) * deg_to_rad;
            const float r_in = arc_r - (deg == 0 ? 11.0f : 7.0f);
            draw_line_shadow(draw, pal,
                             {cx + std::cos(a) * r_in, arc_cy + std::sin(a) * r_in},
                             {cx + std::cos(a) * arc_r, arc_cy + std::sin(a) * arc_r},
                             dim, 1.8f);
        }
        const float roll_clamped = std::clamp(s.attitude.roll_rad, -0.55f, 0.55f);
        const float ra = -std::numbers::pi_v<float> * 0.5f + roll_clamped;
        const ImVec2 rtip{cx + std::cos(ra) * (arc_r - 13.0f), arc_cy + std::sin(ra) * (arc_r - 13.0f)};
        const ImVec2 rl{cx + std::cos(ra - 0.045f) * (arc_r - 22.0f), arc_cy + std::sin(ra - 0.045f) * (arc_r - 22.0f)};
        const ImVec2 rr{cx + std::cos(ra + 0.045f) * (arc_r - 22.0f), arc_cy + std::sin(ra + 0.045f) * (arc_r - 22.0f)};
        draw->AddTriangleFilled(rtip, rl, rr, pri);
    }

    // Clipped pitch ladder & artificial horizon
    draw->PushClipRect({385.0f, 206.0f}, {895.0f, 520.0f}, true);

    if (s.visibility.show_pitch) {
        const float cr = std::cos(-s.attitude.roll_rad);
        const float sr = std::sin(-s.attitude.roll_rad);
        auto rot_pt = [&](float lx, float ly) -> ImVec2 {
            return {cx + lx * cr - ly * sr, cy + lx * sr + ly * cr};
        };

        // Horizon line (0 deg pitch)
        if (s.visibility.level_horizon) {
            draw_line_shadow(draw, pal, {cx - 210.0f, cy}, {cx - 46.0f, cy}, pri, 2.2f);
            draw_line_shadow(draw, pal, {cx + 46.0f, cy}, {cx + 210.0f, cy}, pri, 2.2f);
            draw_line_shadow(draw, pal, {cx - 210.0f, cy}, {cx - 210.0f, cy + 8.0f}, pri, 2.0f);
            draw_line_shadow(draw, pal, {cx + 210.0f, cy}, {cx + 210.0f, cy + 8.0f}, pri, 2.0f);
        } else {
            const float horiz_y = (s.attitude.pitch_deg / 20.0f) * half_h;
            draw_line_shadow(draw, pal, rot_pt(-210.0f, horiz_y), rot_pt(-46.0f, horiz_y), pri, 2.2f);
            draw_line_shadow(draw, pal, rot_pt(46.0f, horiz_y), rot_pt(210.0f, horiz_y), pri, 2.2f);
            draw_line_shadow(draw, pal, rot_pt(-210.0f, horiz_y), rot_pt(-210.0f, horiz_y + 8.0f), pri, 2.0f);
            draw_line_shadow(draw, pal, rot_pt(210.0f, horiz_y), rot_pt(210.0f, horiz_y + 8.0f), pri, 2.0f);
        }

        // Pitch ladder rungs
        for (const auto& rung : s.attitude.pitch_rungs) {
            const float ly = -rung.vertical_offset * half_h;
            const float inner = 48.0f;
            const float outer = (rung.degrees % 10 == 0) ? 118.0f : 86.0f;
            const float hook = rung.degrees > 0 ? 9.0f : -9.0f;

            if (rung.degrees > 0) {
                draw_line_shadow(draw, pal, rot_pt(-outer, ly), rot_pt(-inner, ly), dim, 1.8f);
                draw_line_shadow(draw, pal, rot_pt(inner, ly), rot_pt(outer, ly), dim, 1.8f);
            } else {
                // Dashed negative pitch bars (fighter HUD standard)
                const float mid = (inner + outer) * 0.5f;
                draw_line_shadow(draw, pal, rot_pt(-outer, ly), rot_pt(-mid - 5.0f, ly), dim, 1.8f);
                draw_line_shadow(draw, pal, rot_pt(-mid + 5.0f, ly), rot_pt(-inner, ly), dim, 1.8f);
                draw_line_shadow(draw, pal, rot_pt(inner, ly), rot_pt(mid - 5.0f, ly), dim, 1.8f);
                draw_line_shadow(draw, pal, rot_pt(mid + 5.0f, ly), rot_pt(outer, ly), dim, 1.8f);
            }
            draw_line_shadow(draw, pal, rot_pt(-outer, ly), rot_pt(-outer, ly + hook), dim, 1.8f);
            draw_line_shadow(draw, pal, rot_pt(outer, ly), rot_pt(outer, ly + hook), dim, 1.8f);

            if (rung.degrees % 10 == 0) {
                char lbl[8]{};
                std::snprintf(lbl, sizeof(lbl), "%d", std::abs(rung.degrees));
                draw_text_centered(draw, pal, f.regular, 16.0f, rot_pt(-outer - 18.0f, ly), dim, lbl);
                draw_text_centered(draw, pal, f.regular, 16.0f, rot_pt(outer + 18.0f, ly), dim, lbl);
            }
        }
    }

    if (s.visibility.show_flight_path_marker) {
        // Flight-path velocity vector (FPM: circle + wings + top fin)
        const float fpx = cx + s.attitude.flight_path_offset.x * 165.0f;
        const float fpy = cy - s.attitude.flight_path_offset.y * 130.0f;
        const ImU32 fpm_col = pal.accent(235);
        draw->AddCircle({fpx, fpy}, 10.5f, pal.shadow(135), 24, 3.6f);
        draw->AddCircle({fpx, fpy}, 10.5f, fpm_col, 24, 2.2f);
        draw_line_shadow(draw, pal, {fpx - 26.0f, fpy}, {fpx - 10.5f, fpy}, fpm_col, 2.2f);
        draw_line_shadow(draw, pal, {fpx + 10.5f, fpy}, {fpx + 26.0f, fpy}, fpm_col, 2.2f);
        draw_line_shadow(draw, pal, {fpx, fpy - 10.5f}, {fpx, fpy - 22.0f}, fpm_col, 2.2f);
    }

    draw->PopClipRect();

    if (s.visibility.show_boresight) {
        // Fixed center aircraft boresight waterline (- v -)
        draw_line_shadow(draw, pal, {cx - 28.0f, cy}, {cx - 12.0f, cy}, pri, 2.4f);
        draw_line_shadow(draw, pal, {cx - 12.0f, cy}, {cx, cy + 9.0f}, pri, 2.4f);
        draw_line_shadow(draw, pal, {cx, cy + 9.0f}, {cx + 12.0f, cy}, pri, 2.4f);
        draw_line_shadow(draw, pal, {cx + 12.0f, cy}, {cx + 28.0f, cy}, pri, 2.4f);
        draw->AddCircleFilled({cx, cy}, 2.3f, pri);
    }
}

void paint_speed_tape(ImDrawList* draw, const HudFrameState& s, const HudFonts& f, const PaintPalette& pal) {
    const float x_left = 112.0f;
    const float x_rail = 248.0f;
    const float y_top = 166.0f;
    const float y_bot = 536.0f;
    const float y_mid = (y_top + y_bot) * 0.5f;
    const float half_h = (y_bot - y_top) * 0.5f;

    const ImU32 pri = s.speed.overspeed ? pal.alert() : pal.primary();
    const ImU32 dim = pal.primary_dim(155);

    // Subtle tape backdrop & rail
    draw->AddRectFilled({x_left + 14.0f, y_top}, {x_rail, y_bot}, pal.glass_fill(38), 4.0f);
    draw_line_shadow(draw, pal, {x_rail, y_top}, {x_rail, y_bot}, dim, 2.2f);
    draw_line_shadow(draw, pal, {x_rail - 14.0f, y_top}, {x_rail, y_top}, dim, 2.0f);
    draw_line_shadow(draw, pal, {x_rail - 14.0f, y_bot}, {x_rail, y_bot}, dim, 2.0f);

    // Speed limit plaque above tape
    if (s.speed.has_speed_limit) {
        const ImU32 lim_col = s.speed.overspeed ? pal.alert() : pal.caution();
        draw_chamfer_box(draw, {x_left + 36.0f, y_top - 48.0f}, {x_rail, y_top - 12.0f},
                         7.0f, pal.glass_fill(120), lim_col, 2.0f);
        char lim_txt[24]{};
        std::snprintf(lim_txt, sizeof(lim_txt), "LIM %.0f", s.speed.speed_limit_kmh);
        draw_text_centered(draw, pal, f.regular, 20.0f, {(x_left + 36.0f + x_rail) * 0.5f, y_top - 30.0f},
                           lim_col, lim_txt);
    }

    // Clipped scrolling tape ticks & bugs
    draw->PushClipRect({x_left, y_top}, {x_rail + 24.0f, y_bot}, true);
    for (const auto& tick : s.speed.ticks) {
        const float y = y_mid - tick.normalized_offset * half_h;
        const float len = tick.major ? 18.0f : 10.0f;
        draw_line_shadow(draw, pal, {x_rail - len, y}, {x_rail, y}, tick.major ? pri : dim, tick.major ? 2.2f : 1.5f);
        if (!tick.label.empty()) {
            draw_text_right(draw, pal, f.regular, 20.0f, {x_rail - 24.0f, y}, dim, tick.label.c_str());
        }
    }

    // Speed-limit bug on rail
    if (s.speed.has_speed_limit) {
        const float ly = y_mid - s.speed.speed_limit_offset * half_h;
        const ImU32 lc = s.speed.overspeed ? pal.alert() : pal.caution();
        draw->AddRectFilled({x_rail + 2.0f, ly - 3.0f}, {x_rail + 15.0f, ly + 3.0f}, lc);
    }

    // Cruise control setpoint bug
    if (s.speed.cruise_active) {
        const float cy_bug = y_mid - s.speed.cruise_offset * half_h;
        const ImVec2 bug[3] = {{x_rail + 2.0f, cy_bug}, {x_rail + 15.0f, cy_bug - 7.0f}, {x_rail + 15.0f, cy_bug + 7.0f}};
        draw->AddTriangleFilled(bug[0], bug[1], bug[2], pal.accent());
    }
    draw->PopClipRect();

    // Digital speed readout box (chamfered pointer onto rail)
    const float box_h = 34.0f;
    const ImVec2 box_pts[7] = {
        {x_left - 18.0f, y_mid - box_h + 7.0f},
        {x_left - 10.0f, y_mid - box_h},
        {x_rail - 22.0f, y_mid - box_h},
        {x_rail - 6.0f,  y_mid},
        {x_rail - 22.0f, y_mid + box_h},
        {x_left - 10.0f, y_mid + box_h},
        {x_left - 18.0f, y_mid + box_h - 7.0f}
    };
    draw->AddConvexPolyFilled(box_pts, 7, pal.glass_fill(242));
    draw->AddPolyline(box_pts, 7, pri, ImDrawFlags_Closed, 2.4f);

    char spd_txt[16]{};
    std::snprintf(spd_txt, sizeof(spd_txt), "%03d", static_cast<int>(std::lround(s.speed.speed_kmh)));
    draw_text_centered(draw, pal, f.large, 44.0f, {(x_left - 10.0f + x_rail - 24.0f) * 0.5f, y_mid - 3.0f}, pri, spd_txt);
    draw_text_centered(draw, pal, f.regular, 14.0f, {(x_left - 10.0f + x_rail - 24.0f) * 0.5f, y_mid + 23.0f},
                       s.speed.reverse ? pal.caution() : dim, s.speed.reverse ? "REV KM/H" : "KM/H");

    // Cruise control numeric badge below tape
    if (s.speed.cruise_active) {
        draw_chamfer_box(draw, {x_left + 26.0f, y_bot + 12.0f}, {x_rail, y_bot + 46.0f},
                         6.0f, pal.glass_fill(120), pal.accent(), 1.8f);
        char cc_txt[24]{};
        std::snprintf(cc_txt, sizeof(cc_txt), "CC %.0f", s.speed.cruise_kmh);
        draw_text_centered(draw, pal, f.regular, 20.0f, {(x_left + 26.0f + x_rail) * 0.5f, y_bot + 29.0f},
                           pal.accent(), cc_txt);
    }
}

void paint_powertrain_cluster(ImDrawList* draw, const HudFrameState& s, const HudFonts& f, const PaintPalette& pal) {
    const float x_left = 976.0f;
    const float x_right = 1190.0f;
    const float y_top = 166.0f;
    const float y_bot = 536.0f;

    const ImU32 pri = pal.primary();
    const ImU32 dim = pal.primary_dim(150);

    // 1. Progressive 12-LED F1/GT shift light bar above cluster
    const float led_y0 = 118.0f;
    const float led_y1 = 136.0f;
    const float led_gap = 4.0f;
    const float led_w = ((x_right - x_left) - led_gap * (PowertrainState::kShiftLedCount - 1))
                        / static_cast<float>(PowertrainState::kShiftLedCount);
    for (std::size_t i = 0; i < PowertrainState::kShiftLedCount; ++i) {
        const float lx0 = x_left + static_cast<float>(i) * (led_w + led_gap);
        const float lx1 = lx0 + led_w;
        ImU32 fill = pal.glass_fill(80);
        ImU32 border = pal.primary_dim(75);
        switch (s.powertrain.shift_leds[i]) {
        case ShiftLedState::off:   break;
        case ShiftLedState::green: fill = pal.primary(245); border = fill; break;
        case ShiftLedState::amber: fill = pal.caution(250); border = fill; break;
        case ShiftLedState::red:   fill = pal.alert(255);   border = fill; break;
        case ShiftLedState::flash: fill = pal.flash(255);   border = pal.alert(255); break;
        }
        draw->AddRectFilled({lx0, led_y0}, {lx1, led_y1}, fill, 2.0f);
        draw->AddRect({lx0, led_y0}, {lx1, led_y1}, border, 2.0f, 0, 1.3f);
    }

    // 2. Vertical Segmented Racing RPM Bar (left column of right cluster)
    const float rpm_x0 = x_left;
    const float rpm_x1 = x_left + 44.0f;
    constexpr int kSegments = 20;
    const float seg_gap = 4.0f;
    const float total_h = y_bot - y_top;
    const float seg_h = (total_h - seg_gap * (kSegments - 1)) / static_cast<float>(kSegments);
    const int lit = static_cast<int>(std::lround(s.powertrain.rpm_ratio * kSegments));

    draw_line_shadow(draw, pal, {rpm_x0 - 8.0f, y_top}, {rpm_x0 - 8.0f, y_bot}, dim, 2.0f);
    for (int i = 0; i < kSegments; ++i) {
        const float sy1 = y_bot - static_cast<float>(i) * (seg_h + seg_gap);
        const float sy0 = sy1 - seg_h;
        const float frac = static_cast<float>(i + 1) / static_cast<float>(kSegments);
        const float width_taper = (i >= 14) ? 1.0f : (0.72f + 0.28f * frac);
        const float sx1 = rpm_x0 + (rpm_x1 - rpm_x0) * width_taper;

        ImU32 seg_col = pal.glass_fill(70);
        if (i < lit) {
            if (frac >= 0.85f) seg_col = pal.alert(248);
            else if (frac >= 0.68f) seg_col = pal.caution(245);
            else seg_col = pal.primary(235);
        }
        draw->AddRectFilled({rpm_x0, sy0}, {sx1, sy1}, seg_col, 1.5f);
        draw->AddRect({rpm_x0, sy0}, {sx1, sy1}, pal.primary_dim(i < lit ? 160 : 55), 1.5f, 0, 1.0f);
    }

    // 3. Oversized Gear Box & Digital RPM
    const float gx0 = x_left + 64.0f;
    const float gx1 = x_right;
    const float gy0 = y_top + 10.0f;
    const float gy1 = y_top + 150.0f;
    const ImU32 gear_col = s.powertrain.redline
        ? (s.powertrain.shift_flash_on ? pal.alert() : pal.caution())
        : pri;

    draw_chamfer_box(draw, {gx0, gy0}, {gx1, gy1}, 12.0f, pal.glass_fill(145), gear_col, 2.6f);
    draw_text_centered(draw, pal, f.regular, 15.0f, {(gx0 + gx1) * 0.5f, gy0 + 18.0f}, dim, "GEAR");
    draw_text_centered(draw, pal, f.gear, 76.0f, {(gx0 + gx1) * 0.5f, (gy0 + gy1) * 0.5f + 10.0f},
                       gear_col, s.powertrain.gear_label.c_str());

    // Digital RPM readout box below gear
    const float ry0 = gy1 + 14.0f;
    const float ry1 = ry0 + 46.0f;
    draw_chamfer_box(draw, {gx0, ry0}, {gx1, ry1}, 7.0f, pal.glass_fill(120), dim, 1.8f);
    char rpm_txt[24]{};
    std::snprintf(rpm_txt, sizeof(rpm_txt), "%4.0f RPM", s.powertrain.rpm);
    draw_text_centered(draw, pal, f.medium, 22.0f, {(gx0 + gx1) * 0.5f, (ry0 + ry1) * 0.5f},
                       s.powertrain.redline ? pal.alert() : pri, rpm_txt);

    // 4. Slim Pedal & Retarder Telemetry Bars (THR / BRK / RET)
    const float bar_top = ry1 + 26.0f;
    const float bar_bot = y_bot - 22.0f;
    const float bar_w = 24.0f;
    const float bar_xs[3] = {gx0 + 10.0f, gx0 + 58.0f, gx0 + 106.0f};
    const float vals[3] = {s.powertrain.throttle, s.powertrain.brake, s.powertrain.retarder_ratio};
    const ImU32 cols[3] = {pal.primary(240), pal.alert(245), pal.caution(240)};
    const char* labels[3] = {"THR", "BRK", "RET"};

    for (int i = 0; i < 3; ++i) {
        const float bx0 = bar_xs[i];
        const float bx1 = bx0 + bar_w;
        draw->AddRectFilled({bx0, bar_top}, {bx1, bar_bot}, pal.glass_fill(90), 2.0f);
        const float fill_h = (bar_bot - bar_top) * vals[i];
        if (fill_h > 1.0f) {
            draw->AddRectFilled({bx0 + 2.0f, bar_bot - fill_h}, {bx1 - 2.0f, bar_bot - 1.0f}, cols[i], 1.5f);
        }
        draw->AddRect({bx0, bar_top}, {bx1, bar_bot}, dim, 2.0f, 0, 1.4f);
        draw_text_centered(draw, pal, f.regular, 14.0f, {(bx0 + bx1) * 0.5f, bar_bot + 13.0f}, dim, labels[i]);
    }
}

void paint_minimap(ImDrawList* draw, const MapView* view, const PaintPalette& pal,
                   ImDrawCallback gpu_cb, void* gpu_user_data) {
    constexpr float scale = 74.0f / MapView::half_width;
    const ImVec2 center{867, 635};
    auto screen = [&](Vec2 p) { return ImVec2{center.x + scale * p.x, center.y + scale * p.y}; };
    draw_chamfer_box(draw, {788, 556}, {946, 670}, 8, pal.glass_fill(145), pal.primary_dim(170), 1.8f);
    draw->PushClipRect(screen({-MapView::half_width, -MapView::ahead}),
                       screen({MapView::half_width, MapView::behind}), true);
    for (float meters : {50.0f, 100.0f})
        draw->AddCircle(center, meters * scale, pal.primary_dim(85), 64, 1.2f);
    if (gpu_cb) {
        draw->AddCallback(gpu_cb, gpu_user_data);
        draw->AddCallback(ImDrawCallback_ResetRenderState, nullptr);
    } else if (view) {
        const auto roads = pal.primary_dim(165);
        for (auto line : view->roads)
            draw->AddLine(screen(line.a), screen(line.b), roads, 2.2f);
        for (auto line : view->route)
            draw->AddLine(screen(line.a), screen(line.b), pal.shadow(190), 7.0f);
        for (auto line : view->route)
            draw->AddLine(screen(line.a), screen(line.b), pal.accent(), 4.0f);
    }
    draw->AddTriangleFilled({867, 621}, {878, 645}, {856, 645}, pal.shadow(235));
    draw->AddTriangleFilled({867, 625}, {875, 643}, {859, 643}, pal.primary(255));
    draw->PopClipRect();
}

void paint_bottom_strip(ImDrawList* draw, const HudFrameState& s, const HudFonts& f, const PaintPalette& pal,
                        ImDrawCallback minimap_cb, void* minimap_user_data) {
    const ImU32 pri = pal.primary();
    const ImU32 dim = pal.primary_dim(145);

    // 1. Compact 2D G-Force Radar (left-center)
    const float gx = 376.0f;
    const float gy = 632.0f;
    const float gr = 44.0f;
    draw->AddCircleFilled({gx, gy}, gr, pal.glass_fill(95), 32);
    draw->AddCircle({gx, gy}, gr, dim, 32, 1.8f);
    draw->AddCircle({gx, gy}, gr * 0.5f, pal.primary_dim(75), 24, 1.2f);
    draw_line_shadow(draw, pal, {gx - gr, gy}, {gx + gr, gy}, pal.primary_dim(85), 1.2f);
    draw_line_shadow(draw, pal, {gx, gy - gr}, {gx, gy + gr}, pal.primary_dim(85), 1.2f);

    // Vector dot: +lat_g = right, +lon_g (accel) = down (inertia) / up (force); plot force direction (+accel up)
    const float px = gx + (s.dynamics.lateral_g / 1.5f) * (gr - 5.0f);
    const float py = gy - (s.dynamics.longitudinal_g / 1.5f) * (gr - 5.0f);
    const float g_mag = std::hypot(s.dynamics.lateral_g, s.dynamics.longitudinal_g);
    const ImU32 g_col = g_mag > 0.8f ? pal.caution() : pal.accent();
    draw_line_shadow(draw, pal, {gx, gy}, {px, py}, g_col, 2.2f);
    draw->AddCircleFilled({px, py}, 5.0f, g_col);

    char g_txt[16]{};
    std::snprintf(g_txt, sizeof(g_txt), "%.2fG", g_mag);
    draw_text_centered(draw, pal, f.regular, 16.0f, {gx, gy + gr + 15.0f}, dim, g_txt);

    // 2. Center Annunciator Pills
    struct Badge { const char* label; ImU32 color; bool active; };
    char ret_buf[16]{};
    std::snprintf(ret_buf, sizeof(ret_buf), "RET %u", s.powertrain.retarder_level);
    const Badge badges[] = {
        {"PARK",     pal.alert(),   s.dynamics.parking_brake},
        {"ENG BRK",  pal.caution(), s.dynamics.motor_brake},
        {ret_buf,    pal.caution(), s.powertrain.retarder_level > 0},
        {"HI BEAM",  pal.accent(),  s.dynamics.high_beam},
        {"LOW AIR",  pal.alert(),   s.dynamics.air_pressure_warning},
        {"LOW FUEL", pal.caution(), s.dynamics.fuel_warning},
        {"TEMP",     pal.alert(),   s.dynamics.water_temp_warning},
    };

    float bx = 456.0f;
    float by = 602.0f;
    for (const auto& b : badges) {
        if (!b.active) continue;
        const float bw = 96.0f;
        const float bh = 28.0f;
        if (bx + bw > 770.0f) {
            bx = 456.0f;
            by += 34.0f;
        }
        draw_chamfer_box(draw, {bx, by}, {bx + bw, by + bh}, 5.0f, pal.glass_fill(145), b.color, 1.8f);
        draw_text_centered(draw, pal, f.regular, 16.0f, {bx + bw * 0.5f, by + bh * 0.5f}, b.color, b.label);
        bx += bw + 8.0f;
    }

    // 3. Right-center SatNav Distance & ETA Block
    const bool use_gpu_map = minimap_cb && s.gpu_minimap.valid;
    const bool show_map = s.visibility.show_map && (use_gpu_map || s.minimap);
    if (show_map) {
        paint_minimap(draw, s.minimap.get(), pal,
                      use_gpu_map ? minimap_cb : nullptr,
                      use_gpu_map ? minimap_user_data : nullptr);
    }
    const float nx0 = show_map ? 960.0f : 788.0f;
    const float nx1 = nx0 + 158.0f;
    const float ny0 = 594.0f;
    const float ny1 = 670.0f;
    draw_chamfer_box(draw, {nx0, ny0}, {nx1, ny1}, 8.0f, pal.glass_fill(105),
                     s.dynamics.has_navigation ? pal.accent(210) : pal.primary_dim(80), 1.8f);
    if (s.dynamics.has_navigation) {
        draw_text_centered(draw, pal, f.regular, 14.0f, {(nx0 + nx1) * 0.5f, ny0 + 13.0f}, dim, "SATNAV");
        draw_text_centered(draw, pal, f.medium, 24.0f, {(nx0 + nx1) * 0.5f, ny0 + 36.0f},
                           pal.accent(), s.dynamics.nav_distance_text.c_str());
        char eta_line[32]{};
        std::snprintf(eta_line, sizeof(eta_line), "ETA %s", s.dynamics.nav_eta_text.c_str());
        draw_text_centered(draw, pal, f.regular, 17.0f, {(nx0 + nx1) * 0.5f, ny0 + 57.0f}, pri, eta_line);
    } else {
        draw_text_centered(draw, pal, f.regular, 16.0f, {(nx0 + nx1) * 0.5f, (ny0 + ny1) * 0.5f},
                           pal.primary_dim(110), "NO ROUTE");
    }
}

} // namespace

HudFonts load_hud_fonts(ImGuiIO& io) {
    HudFonts fonts{};
    const char* candidates[] = {
        "C:\\Windows\\Fonts\\bahnschrift.ttf",
        "C:\\Windows\\Fonts\\consolab.ttf",
        "C:\\Windows\\Fonts\\segoeuib.ttf"
    };
    const char* chosen = nullptr;
    for (const char* path : candidates) {
        if (std::filesystem::exists(path)) {
            chosen = path;
            break;
        }
    }

    if (chosen) {
        const char* cjk_candidates[] = {
            "C:\\Windows\\Fonts\\msyh.ttc",
            "C:\\Windows\\Fonts\\msyhbd.ttc",
            "C:\\Windows\\Fonts\\YuGothM.ttc",
            "C:\\Windows\\Fonts\\segoeui.ttf"
        };
        const char* cjk_fallback = nullptr;
        for (const char* path : cjk_candidates) {
            if (std::filesystem::exists(path)) {
                cjk_fallback = path;
                break;
            }
        }

        auto load_with_fallback = [&](float size, bool merge_cjk) -> ImFont* {
            ImFont* f = io.Fonts->AddFontFromFileTTF(chosen, size);
            if (f && merge_cjk && cjk_fallback) {
                ImFontConfig merge_cfg{};
                merge_cfg.MergeMode = true;
                io.Fonts->AddFontFromFileTTF(cjk_fallback, size, &merge_cfg);
            }
            return f;
        };

        fonts.regular = load_with_fallback(22.0f, true);
        fonts.medium  = load_with_fallback(28.0f, true);
        fonts.large   = load_with_fallback(48.0f, false);
        fonts.gear    = load_with_fallback(82.0f, false);
    }
    if (!fonts.regular) {
        ImFont* fallback = io.Fonts->AddFontDefault();
        fonts.regular = fallback;
        fonts.medium = fallback;
        fonts.large = fallback;
        fonts.gear = fallback;
    }
    return fonts;
}

namespace {

void draw_marquee_text(ImDrawList* draw, const PaintPalette& pal, ImFont* font, float size,
                       ImVec2 box_min, float box_w, ImU32 color, const char* text, double time_sec) {
    if (!text || !text[0] || box_w <= 2.0f) return;
    const ImVec2 sz = font ? font->CalcTextSizeA(size, FLT_MAX, 0.0f, text) : ImGui::CalcTextSize(text);
    const float overflow = sz.x - box_w;
    float scroll_x = 0.0f;
    if (overflow > 2.0f) {
        constexpr double kPauseStart = 1.6;
        constexpr double kPauseEnd = 1.4;
        constexpr double kSpeedPxPerSec = 36.0;
        const double travel = static_cast<double>(overflow) / kSpeedPxPerSec;
        const double cycle = kPauseStart + travel + kPauseEnd + travel;
        const double phase = std::fmod(std::max(0.0, time_sec), cycle);
        if (phase < kPauseStart) {
            scroll_x = 0.0f;
        } else if (phase < kPauseStart + travel) {
            scroll_x = static_cast<float>((phase - kPauseStart) * kSpeedPxPerSec);
        } else if (phase < kPauseStart + travel + kPauseEnd) {
            scroll_x = overflow;
        } else {
            scroll_x = overflow - static_cast<float>((phase - kPauseStart - travel - kPauseEnd) * kSpeedPxPerSec);
        }
    }
    draw->PushClipRect(box_min, ImVec2(box_min.x + box_w, box_min.y + size + 8.0f), true);
    draw_text_shadow(draw, pal, font, size, ImVec2(box_min.x - scroll_x, box_min.y), color, text);
    draw->PopClipRect();
}

void draw_play_pause_icon(ImDrawList* draw, ImVec2 pos, float h, bool playing, ImU32 color) {
    if (playing) {
        draw->AddTriangleFilled(
            ImVec2(pos.x, pos.y),
            ImVec2(pos.x + h * 0.85f, pos.y + h * 0.5f),
            ImVec2(pos.x, pos.y + h),
            color);
    } else {
        const float bar_w = std::max(2.5f, h * 0.28f);
        draw->AddRectFilled(ImVec2(pos.x, pos.y), ImVec2(pos.x + bar_w, pos.y + h), color, 1.0f);
        draw->AddRectFilled(ImVec2(pos.x + bar_w * 1.8f, pos.y),
                            ImVec2(pos.x + bar_w * 2.8f, pos.y + h), color, 1.0f);
    }
}

void draw_cover_art_box(ImDrawList* draw, const PaintPalette& pal, ImVec2 mn, ImVec2 mx,
                        ImTextureID cover_art_tex, float brightness, bool playing) {
    draw_chamfer_box(draw, mn, mx, 6.0f, pal.glass_fill(165),
                     playing ? pal.accent(200) : pal.primary_dim(120), 1.8f);
    const ImVec2 inner_min{mn.x + 4.0f, mn.y + 4.0f};
    const ImVec2 inner_max{mx.x - 4.0f, mx.y - 4.0f};
    if (cover_art_tex != 0) {
        const int v = std::clamp(static_cast<int>(std::lround(255.0f * brightness)), 24, 255);
        const ImU32 tint = IM_COL32(v, v, v, 245);
        draw->AddImageRounded(cover_art_tex, inner_min, inner_max, ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f), tint, 4.0f);
    } else {
        // Vector disc placeholder when the active player provides no artwork.
        const ImVec2 c{(inner_min.x + inner_max.x) * 0.5f, (inner_min.y + inner_max.y) * 0.5f};
        const float r = std::min(inner_max.x - inner_min.x, inner_max.y - inner_min.y) * 0.36f;
        draw->AddCircle(c, r, pal.primary_dim(140), 32, 2.0f);
        draw->AddCircle(c, r * 0.62f, pal.primary_dim(85), 24, 1.4f);
        draw->AddCircleFilled(c, r * 0.22f, pal.accent(180), 20);
        draw->AddCircleFilled(c, r * 0.08f, pal.glass_fill(230), 16);
    }
}

void draw_progress_section(ImDrawList* draw, const PaintPalette& pal, const HudFonts& f,
                           float x0, float x1, float bar_y, const MediaPanelState& media) {
    if (!media.has_duration) return;
    const float bar_h = 6.0f;
    const float p = std::clamp(media.progress, 0.0f, 1.0f);
    draw->AddRectFilled(ImVec2(x0, bar_y), ImVec2(x1, bar_y + bar_h), pal.primary_dim(55), 3.0f);
    if (p > 0.002f) {
        const float fill_x = x0 + (x1 - x0) * p;
        draw->AddRectFilled(ImVec2(x0, bar_y), ImVec2(fill_x, bar_y + bar_h), pal.accent(235), 3.0f);
        draw->AddCircleFilled(ImVec2(fill_x, bar_y + bar_h * 0.5f), 4.5f, pal.primary(250), 12);
    }
    const float time_y = bar_y + 11.0f;
    draw_text_shadow(draw, pal, f.regular, 15.0f, ImVec2(x0, time_y), pal.primary_dim(205),
                     media.elapsed_text.c_str());
    draw_text_right(draw, pal, f.regular, 15.0f, ImVec2(x1, time_y + 7.5f), pal.primary_dim(205),
                    media.duration_text.c_str());
}

void draw_visualizer_section(ImDrawList* draw, const PaintPalette& pal,
                             float x0, float x1, float y_top, float y_bot,
                             const MediaPanelState& media, bool playing) {
    if (!media.show_visualizer || media.visualizer_bar_count <= 0) return;
    const float max_h = y_bot - y_top;
    const float total_w = x1 - x0;
    if (max_h < 6.0f || total_w < 16.0f) return;

    const int n = std::clamp(media.visualizer_bar_count, 8, static_cast<int>(AudioSpectrumSnapshot::kMaxBands));
    const float gap = (n > 20) ? 2.0f : 3.0f;
    const float bar_w = std::max(2.0f, (total_w - gap * static_cast<float>(n - 1)) / static_cast<float>(n));

    draw->AddLine(ImVec2(x0, y_bot), ImVec2(x1, y_bot), pal.primary_dim(55), 1.0f);

    const ImU32 rest_col = pal.primary_dim(playing ? 45 : 28);
    const ImU32 col_bot = playing ? pal.primary(215) : pal.primary_dim(105);

    for (int i = 0; i < n; ++i) {
        const float bx0 = x0 + static_cast<float>(i) * (bar_w + gap);
        const float bx1 = std::min(x1, bx0 + bar_w);
        if (bx1 <= bx0) break;

        const float v = std::clamp(media.visualizer_bands[static_cast<std::size_t>(i)], 0.0f, 1.0f);
        const float p = std::clamp(media.visualizer_peaks[static_cast<std::size_t>(i)], 0.0f, 1.0f);

        draw->AddRectFilled(ImVec2(bx0, y_bot - 2.0f), ImVec2(bx1, y_bot), rest_col);

        if (v > 0.01f) {
            const float bh = std::max(2.0f, v * max_h);
            const float by0 = y_bot - bh;
            const ImU32 col_top = playing
                ? (v >= 0.78f ? pal.caution(248) : (v >= 0.42f ? pal.accent(240) : pal.primary(235)))
                : pal.primary_dim(115);
            draw->AddRectFilledMultiColor(ImVec2(bx0, by0), ImVec2(bx1, y_bot),
                                          col_top, col_top, col_bot, col_bot);
        }

        if (p > 0.03f) {
            constexpr float cap_h = 2.0f;
            const float cap_y = std::max(y_top, y_bot - p * max_h - cap_h);
            const ImU32 cap_col = playing
                ? (p >= 0.78f ? pal.caution(255) : pal.accent(245))
                : pal.primary_dim(135);
            draw->AddRectFilled(ImVec2(bx0, cap_y), ImVec2(bx1, cap_y + cap_h), cap_col, 1.0f);
        }
    }
}

} // namespace

void paint_media_panel(ImDrawList* draw, int canvas_w, int canvas_h,
                       const MediaPanelState& media, const HudFonts& fonts,
                       const HudPalette& palette, ImTextureID cover_art_tex) {
    if (!draw || !media.visible || canvas_w <= 0 || canvas_h <= 0) return;
    const float w = static_cast<float>(canvas_w);
    const float h = static_cast<float>(canvas_h);
    const PaintPalette pal{palette, 1.0f};
    const bool playing = (media.status == MediaPlaybackStatus::playing);

    // Outer chamfered glass frame + subtle avionics corner brackets.
    const ImVec2 card_min{4.0f, 4.0f};
    const ImVec2 card_max{w - 4.0f, h - 4.0f};
    draw_chamfer_box(draw, card_min, card_max, 12.0f, pal.glass_fill(135),
                     playing ? pal.accent(185) : pal.primary_dim(115), 2.0f);
    draw_corner_brackets(draw, pal, {card_min.x + 4.0f, card_min.y + 4.0f},
                         {card_max.x - 4.0f, card_max.y - 4.0f}, 14.0f,
                         playing ? pal.accent(215) : pal.primary_dim(130), 1.8f);

    const char* status_label = playing
        ? "NOW PLAYING"
        : (media.status == MediaPlaybackStatus::paused ? "PAUSED" : "MEDIA");

    if (media.layout == MediaPanelLayout::landscape) {
        const bool show_art = media.show_cover_art;
        float text_x0 = 22.0f;
        const float text_x1 = w - 22.0f;
        if (show_art) {
            const float art_sz = h - 40.0f;
            draw_cover_art_box(draw, pal, {20.0f, 20.0f}, {20.0f + art_sz, 20.0f + art_sz},
                               cover_art_tex, media.cover_art_brightness, playing);
            text_x0 = 20.0f + art_sz + 18.0f;
        }
        const float text_w = std::max(10.0f, text_x1 - text_x0);

        // Header row
        draw_play_pause_icon(draw, {text_x0, 21.0f}, 12.0f, playing,
                             playing ? pal.accent(245) : pal.caution(235));
        draw_text_shadow(draw, pal, fonts.regular, 14.0f, {text_x0 + 18.0f, 19.0f},
                         playing ? pal.accent(220) : pal.primary_dim(190), status_label);
        if (!media.source_app.empty()) {
            draw_text_right(draw, pal, fonts.regular, 13.0f, {text_x1, 26.0f},
                            pal.primary_dim(165), media.source_app.c_str());
        }
        draw->AddLine({text_x0, 40.0f}, {text_x1, 40.0f}, pal.primary_dim(65), 1.0f);

        // Title / Artist / Album
        draw_marquee_text(draw, pal, fonts.medium, 23.0f, {text_x0, 48.0f}, text_w,
                          pal.primary(250), media.title.c_str(), media.time_sec);
        if (!media.artist.empty()) {
            draw_marquee_text(draw, pal, fonts.regular, 18.0f, {text_x0, 78.0f}, text_w,
                              pal.accent(230), media.artist.c_str(), media.time_sec);
        }
        if (!media.album.empty()) {
            draw_marquee_text(draw, pal, fonts.regular, 15.0f, {text_x0, 102.0f}, text_w,
                              pal.primary_dim(175), media.album.c_str(), media.time_sec);
        }

        const float bar_y = h - 42.0f;
        const float viz_bot = media.has_duration ? (bar_y - 6.0f) : (h - 20.0f);
        draw_visualizer_section(draw, pal, text_x0, text_x1, 121.0f, viz_bot, media, playing);
        draw_progress_section(draw, pal, fonts, text_x0, text_x1, bar_y, media);
        return;
    }

    // Portrait layout (360 x 440)
    const float pad = 22.0f;
    const float x0 = pad;
    const float x1 = w - pad;
    const float content_w = x1 - x0;

    // Header row
    draw_play_pause_icon(draw, {x0, 21.0f}, 12.0f, playing,
                         playing ? pal.accent(245) : pal.caution(235));
    draw_text_shadow(draw, pal, fonts.regular, 14.0f, {x0 + 18.0f, 19.0f},
                     playing ? pal.accent(220) : pal.primary_dim(190), status_label);
    if (!media.source_app.empty()) {
        draw_text_right(draw, pal, fonts.regular, 13.0f, {x1, 26.0f},
                        pal.primary_dim(165), media.source_app.c_str());
    }
    draw->AddLine({x0, 41.0f}, {x1, 41.0f}, pal.primary_dim(65), 1.0f);

    float y = 54.0f;
    if (media.show_cover_art) {
        const float art_sz = 204.0f;
        const float art_x0 = (w - art_sz) * 0.5f;
        draw_cover_art_box(draw, pal, {art_x0, y}, {art_x0 + art_sz, y + art_sz},
                           cover_art_tex, media.cover_art_brightness, playing);
        y += art_sz + 18.0f;
    } else {
        y = 110.0f;
    }

    // Title / Artist / Album
    draw_marquee_text(draw, pal, fonts.medium, 24.0f, {x0, y}, content_w,
                      pal.primary(250), media.title.c_str(), media.time_sec);
    y += 32.0f;
    if (!media.artist.empty()) {
        draw_marquee_text(draw, pal, fonts.regular, 19.0f, {x0, y}, content_w,
                          pal.accent(230), media.artist.c_str(), media.time_sec);
        y += 25.0f;
    }
    if (!media.album.empty()) {
        draw_marquee_text(draw, pal, fonts.regular, 15.0f, {x0, y}, content_w,
                          pal.primary_dim(175), media.album.c_str(), media.time_sec);
    }

    const float bar_y = h - 46.0f;
    const float viz_top = media.has_duration ? 358.0f : 362.0f;
    const float viz_bot = media.has_duration ? (bar_y - 8.0f) : (h - 22.0f);
    draw_visualizer_section(draw, pal, x0, x1, viz_top, viz_bot, media, playing);
    draw_progress_section(draw, pal, fonts, x0, x1, bar_y, media);
}

void paint_hud_canvas(ImDrawList* draw, const HudFrameState& state, const HudFonts& fonts,
                      const HudPalette& palette,
                      ImDrawCallback minimap_cb, void* minimap_user_data) {
    if (!draw || !state.active) return;
    const PaintPalette pal{palette, state.dynamics.brightness};

    paint_heading_tape(draw, state, fonts, pal);
    paint_center_combiner(draw, state, fonts, pal);
    paint_speed_tape(draw, state, fonts, pal);
    paint_powertrain_cluster(draw, state, fonts, pal);
    paint_bottom_strip(draw, state, fonts, pal, minimap_cb, minimap_user_data);
}

} // namespace hud
