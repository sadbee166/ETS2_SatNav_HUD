#include "hud/dx11_windscreen_renderer.hpp"
#include "hud/minimap.hpp"
#include "hud/hud_config.hpp"
#include "hud/hud_model.hpp"
#include "hud/windscreen_math.hpp"

#include <d3d11.h>
#include <dxgi1_4.h>
#include <wrl/client.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Microsoft::WRL::ComPtr;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

float half_to_float(std::uint16_t h) {
    const std::uint32_t sign = (h & 0x8000u) << 16;
    const std::uint32_t exp = (h >> 10) & 0x1Fu;
    const std::uint32_t mant = h & 0x03FFu;
    std::uint32_t bits = 0;
    if (exp == 0) {
        if (mant != 0) {
            float v = std::ldexp(static_cast<float>(mant), -24);
            return sign ? -v : v;
        }
        bits = sign;
    } else if (exp == 31) {
        bits = sign | 0x7F800000u | (mant << 13);
    } else {
        bits = sign | ((exp + 112u) << 23) | (mant << 13);
    }
    float out = 0.0f;
    std::memcpy(&out, &bits, sizeof(out));
    return out;
}

hud::ProjectedQuad make_fullscreen_quad() {
    hud::ProjectedQuad q{};
    q.visible = true;
    q.clip_vertices = {{
        {-0.85f,  0.85f, 0.5f, 1.0f}, // TL
        { 0.85f,  0.85f, 0.5f, 1.0f}, // TR
        { 0.85f, -0.85f, 0.5f, 1.0f}, // BR
        {-0.85f, -0.85f, 0.5f, 1.0f}, // BL
    }};
    return q;
}

hud::HudFrameState make_active_state() {
    hud::TelemetrySnapshot t{};
    t.electric_enabled = true;
    t.engine_enabled = true;
    t.speed_mps = 24.0f;
    t.speed_limit_mps = 22.2222f;
    t.engine_rpm = 1850.0f;
    t.rpm_limit = 2400.0f;
    t.displayed_gear = 10;
    t.heading_deg = 45.0f;
    t.navigation_distance_m = 1420.0f;
    t.navigation_time_s = 120.0f;
    t.minimap = std::make_shared<hud::MapView>();
    return hud::build_hud_state(t, 0.5);
}

ComPtr<ID3D11Texture2D> create_rt_texture(ID3D11Device* device, UINT w, UINT h, DXGI_FORMAT fmt) {
    D3D11_TEXTURE2D_DESC td{};
    td.Width = w;
    td.Height = h;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = fmt;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    ComPtr<ID3D11Texture2D> tex;
    check(SUCCEEDED(device->CreateTexture2D(&td, nullptr, &tex)), "Create RT texture");
    return tex;
}

std::vector<std::uint8_t> readback_texture(ID3D11Device* device, ID3D11DeviceContext* ctx,
                                           ID3D11Texture2D* src, UINT* row_pitch) {
    D3D11_TEXTURE2D_DESC td{};
    src->GetDesc(&td);
    td.Usage = D3D11_USAGE_STAGING;
    td.BindFlags = 0;
    td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    ComPtr<ID3D11Texture2D> staging;
    check(SUCCEEDED(device->CreateTexture2D(&td, nullptr, &staging)), "Create staging texture");
    ctx->CopyResource(staging.Get(), src);
    D3D11_MAPPED_SUBRESOURCE mapped{};
    check(SUCCEEDED(ctx->Map(staging.Get(), 0, D3D11_MAP_READ, 0, &mapped)), "Map staging texture");
    *row_pitch = mapped.RowPitch;
    std::vector<std::uint8_t> data(mapped.RowPitch * td.Height);
    std::memcpy(data.data(), mapped.pData, data.size());
    ctx->Unmap(staging.Get(), 0);
    return data;
}

} // namespace

int main() try {
    constexpr UINT kWidth = 320;
    constexpr UINT kHeight = 180;

    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> context;
    check(SUCCEEDED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, nullptr, 0,
                                      D3D11_SDK_VERSION, &device, nullptr, &context)),
          "Create WARP D3D11 device");

    hud::Dx11WindscreenRenderer renderer;
    std::string error;
    check(renderer.init(device.Get(), context.Get(), &error), "Init Dx11WindscreenRenderer");

    const auto state = make_active_state();
    const auto quad = make_fullscreen_quad();

    // 1. Standalone SDR path (ui_coverage_rtv == nullptr)
    auto sdr_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R8G8B8A8_UNORM);
    ComPtr<ID3D11RenderTargetView> sdr_rtv;
    check(SUCCEEDED(device->CreateRenderTargetView(sdr_tex.Get(), nullptr, &sdr_rtv)), "Create SDR RTV");
    const float clear_zero[4]{0, 0, 0, 0};
    context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
    check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, state, quad, 0.96f),
          "Render standalone SDR HUD");
    UINT sdr_pitch = 0;
    const auto sdr_pixels = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &sdr_pitch);
    std::size_t sdr_lit = 0;
    std::uint64_t sdr_r_sum = 0, sdr_g_sum = 0, sdr_b_sum = 0;
    for (UINT y = 0; y < kHeight; ++y) {
        const auto* row = sdr_pixels.data() + y * sdr_pitch;
        for (UINT x = 0; x < kWidth; ++x) {
            const std::uint8_t r = row[x * 4 + 0];
            const std::uint8_t g = row[x * 4 + 1];
            const std::uint8_t b = row[x * 4 + 2];
            if (r > 8 || g > 8 || b > 8) {
                ++sdr_lit;
                sdr_r_sum += r;
                sdr_g_sum += g;
                sdr_b_sum += b;
            }
        }
    }
    check(sdr_lit > 500, "Standalone SDR HUD illuminates pixels");
    check(sdr_g_sum > sdr_r_sum && sdr_g_sum > sdr_b_sum, "Default palette renders green-dominant HUD");

    const char* visibility_keys[] = {"show_roll", "show_pitch", "show_heading",
        "show_flight_path_marker", "show_boresight", "show_combiner_brackets", "show_map"};
    for (const char* key : visibility_keys) {
        auto hidden = state;
        hidden.visibility = hud::parse_hud_config(std::string("[hud]\n") + key + " = 0\n").visibility;
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, hidden, quad, 0.96f),
              "Render HUD with one attitude element hidden");
        UINT hidden_pitch = 0;
        const auto hidden_pixels = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &hidden_pitch);
        check(hidden_pitch == sdr_pitch, "Matching SDR row pitch");
        if (hidden_pixels == sdr_pixels) throw std::runtime_error(std::string("Visibility switch has no effect: ") + key);
    }

    // 2. Dual-RTV HDR10 + RGBA16F UI coverage path in a single draw call
    auto hdr_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R10G10B10A2_UNORM);
    auto cov_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
    ComPtr<ID3D11RenderTargetView> hdr_rtv, cov_rtv;
    check(SUCCEEDED(device->CreateRenderTargetView(hdr_tex.Get(), nullptr, &hdr_rtv)), "Create HDR10 RTV");
    check(SUCCEEDED(device->CreateRenderTargetView(cov_tex.Get(), nullptr, &cov_rtv)), "Create coverage RTV");

    const float clear_cov[4]{0.0f, 0.0f, 0.0f, 0.25f}; // Existing game UI alpha = 0.25
    context->ClearRenderTargetView(hdr_rtv.Get(), clear_zero);
    context->ClearRenderTargetView(cov_rtv.Get(), clear_cov);

    check(renderer.render_to_rtv(hdr_rtv.Get(), kWidth, kHeight, state, quad, 0.96f,
                                 cov_rtv.Get(), DXGI_COLOR_SPACE_RGB_FULL_G2084_NONE_P2020),
          "Render dual-RTV HDR10 HUD with coverage RTV");

    UINT hdr_pitch = 0, cov_pitch = 0;
    const auto hdr_pixels = readback_texture(device.Get(), context.Get(), hdr_tex.Get(), &hdr_pitch);
    const auto cov_pixels = readback_texture(device.Get(), context.Get(), cov_tex.Get(), &cov_pitch);

    std::size_t hdr_lit = 0;
    std::size_t cov_increased = 0;
    std::size_t cov_untouched = 0;
    std::uint32_t max_hdr_channel = 0;
    for (UINT y = 0; y < kHeight; ++y) {
        const auto* hrow = reinterpret_cast<const std::uint32_t*>(hdr_pixels.data() + y * hdr_pitch);
        const auto* crow = reinterpret_cast<const std::uint16_t*>(cov_pixels.data() + y * cov_pitch);
        for (UINT x = 0; x < kWidth; ++x) {
            const std::uint32_t p = hrow[x];
            const std::uint32_t r = p & 0x3FFu;
            const std::uint32_t g = (p >> 10) & 0x3FFu;
            const std::uint32_t b = (p >> 20) & 0x3FFu;
            if (r > 16 || g > 16 || b > 16) ++hdr_lit;
            if (r > max_hdr_channel) max_hdr_channel = r;
            if (g > max_hdr_channel) max_hdr_channel = g;
            if (b > max_hdr_channel) max_hdr_channel = b;

            const float cr = half_to_float(crow[x * 4 + 0]);
            const float cg = half_to_float(crow[x * 4 + 1]);
            const float cb = half_to_float(crow[x * 4 + 2]);
            const float ca = half_to_float(crow[x * 4 + 3]);
            check(cr == 0.0f && cg == 0.0f && cb == 0.0f, "Coverage RTV preserves RGB (alpha-only write mask)");
            if (ca > 0.35f) ++cov_increased;
            else if (std::fabs(ca - 0.25f) < 0.01f) ++cov_untouched;
        }
    }
    check(hdr_lit > 500, "HDR10 HUD illuminates pixels");
    // 203 nits PQ white is ~0.58 * 1023 = ~594; ensure PQ encoding stays well below 10000-nit clipping.
    check(max_hdr_channel > 300 && max_hdr_channel < 750, "HDR10 HUD output is PQ-encoded around reference white");
    check(cov_increased > 500, "Coverage RTV accumulates HUD alpha over existing UI alpha");
    check(cov_untouched > 1000, "Outside HUD strokes coverage alpha remains unchanged");

    // 3. Custom color palette changes rendered pixel chromaticity on backbuffer
    hud::HudPalette custom_palette{};
    custom_palette.primary = {255, 16, 220};
    custom_palette.primary_dim = {200, 12, 180};
    custom_palette.accent = {255, 32, 255};
    custom_palette.caution = {255, 20, 200};
    custom_palette.alert = {255, 10, 180};
    custom_palette.shadow = {15, 1, 13};
    custom_palette.glass_fill = {23, 1, 20};

    auto pal_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R8G8B8A8_UNORM);
    ComPtr<ID3D11RenderTargetView> pal_rtv;
    check(SUCCEEDED(device->CreateRenderTargetView(pal_tex.Get(), nullptr, &pal_rtv)), "Create palette RTV");
    context->ClearRenderTargetView(pal_rtv.Get(), clear_zero);
    check(renderer.render_to_rtv(pal_rtv.Get(), kWidth, kHeight, state, quad, 0.96f,
                                 nullptr, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709, custom_palette),
          "Render custom palette SDR HUD");
    UINT pal_pitch = 0;
    const auto pal_pixels = readback_texture(device.Get(), context.Get(), pal_tex.Get(), &pal_pitch);
    std::size_t pal_lit = 0;
    std::uint64_t pal_r_sum = 0, pal_g_sum = 0, pal_b_sum = 0;
    for (UINT y = 0; y < kHeight; ++y) {
        const auto* row = pal_pixels.data() + y * pal_pitch;
        for (UINT x = 0; x < kWidth; ++x) {
            const std::uint8_t r = row[x * 4 + 0];
            const std::uint8_t g = row[x * 4 + 1];
            const std::uint8_t b = row[x * 4 + 2];
            if (r > 8 || g > 8 || b > 8) {
                ++pal_lit;
                pal_r_sum += r;
                pal_g_sum += g;
                pal_b_sum += b;
            }
        }
    }
    check(pal_lit > 500, "Custom palette HUD illuminates pixels");
    check(pal_r_sum > pal_g_sum * 3 && pal_b_sum > pal_g_sum * 3,
          "Custom magenta palette renders red/blue-dominant HUD instead of green");

    renderer.shutdown();
    std::cout << "All HUD DX11 tests passed (sdr_lit=" << sdr_lit
              << ", hdr_lit=" << hdr_lit
              << ", max_hdr_10bit=" << max_hdr_channel
              << ", cov_increased=" << cov_increased << ").\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << "\n";
    return 1;
}
