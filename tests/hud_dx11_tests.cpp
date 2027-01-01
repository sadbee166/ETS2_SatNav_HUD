#include "hud/dx11_windscreen_renderer.hpp"
#include "hud/dx11_cab_capture.hpp"
#include "hud/dx11_driving_line_renderer.hpp"
#include "hud/minimap.hpp"
#include "hud/hud_config.hpp"
#include "hud/hud_model.hpp"
#include "hud/windscreen_math.hpp"

#include <d3d11.h>
#include <d3d11_1.h>
#include <dxgi1_4.h>
#include <MinHook.h>
#include <wrl/client.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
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

int main(int argc, char** argv) try {
    constexpr UINT kWidth = 320;
    constexpr UINT kHeight = 180;

    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> context;
    const auto driver = argc == 2 ? D3D_DRIVER_TYPE_HARDWARE : D3D_DRIVER_TYPE_WARP;
    check(SUCCEEDED(D3D11CreateDevice(nullptr, driver, nullptr, 0, nullptr, 0,
                                      D3D11_SDK_VERSION, &device, nullptr, &context)),
          "Create D3D11 device");

    if (argc == 3 && std::string_view(argv[1]) == "--world-fixture") {
        // Replay the capture's actual PS bytecode through MinHook, with small
        // synthetic attachment sets. Keep native binaries outside the repository.
        auto shader = [&](const char* file) {
            std::ifstream stream(std::filesystem::path(argv[2]) / file, std::ios::binary);
            std::vector<char> bytes((std::istreambuf_iterator<char>(stream)), {});
            ComPtr<ID3D11PixelShader> ps;
            check(!bytes.empty() && SUCCEEDED(device->CreatePixelShader(bytes.data(), bytes.size(), nullptr, &ps)),
                  "Load captured world shader");
            return ps;
        };
        auto depth_ps = shader("main_depth.cso");
        auto compose_ps = shader("composition.cso");
        auto forward_ps = shader("forward.cso");
        // Regress shader objects created before the telemetry plugin hooks exist.
        check(MH_Initialize() == MH_OK, "Initialize world pass hooks");
        hud::Dx11CabCapture capture;
        check(capture.install(), "Install world pass hooks");
        capture.set_backbuffer_size(kWidth, kHeight);
        D3D11_TEXTURE2D_DESC desc{};
        desc.Width = kWidth; desc.Height = kHeight; desc.MipLevels = 1; desc.ArraySize = 1;
        desc.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT;
        desc.SampleDesc.Count = 1; desc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        ComPtr<ID3D11Texture2D> depth_tex, mirror_tex;
        ComPtr<ID3D11DepthStencilView> dsv, ao_dsv, mirror_dsv;
        check(SUCCEEDED(device->CreateTexture2D(&desc, nullptr, &depth_tex)), "Create world DSV texture");
        check(SUCCEEDED(device->CreateTexture2D(&desc, nullptr, &mirror_tex)), "Create mirror DSV texture");
        check(SUCCEEDED(device->CreateDepthStencilView(depth_tex.Get(), nullptr, &dsv)), "Create world DSV");
        D3D11_DEPTH_STENCIL_VIEW_DESC ao_dsv_desc{};
        ao_dsv_desc.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT;
        ao_dsv_desc.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
        ao_dsv_desc.Flags = D3D11_DSV_READ_ONLY_DEPTH;
        check(SUCCEEDED(device->CreateDepthStencilView(depth_tex.Get(), &ao_dsv_desc, &ao_dsv)), "Create distinct AO DSV over world depth");
        check(SUCCEEDED(device->CreateDepthStencilView(mirror_tex.Get(), nullptr, &mirror_dsv)), "Create mirror DSV");
        auto ao_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16_FLOAT);
        auto color_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
        auto gbuffer1 = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
        auto gbuffer2 = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
        auto gbuffer3 = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
        auto gbuffer4 = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_UINT);
        ComPtr<ID3D11RenderTargetView> gbuffer_views[4];
        ID3D11Texture2D* gbuffer_textures[]{gbuffer1.Get(), gbuffer2.Get(), gbuffer3.Get(), gbuffer4.Get()};
        ID3D11RenderTargetView* gbuffer_rtvs[4]{};
        for (int i = 0; i < 4; ++i) {
            check(SUCCEEDED(device->CreateRenderTargetView(gbuffer_textures[i], nullptr, &gbuffer_views[i])), "Create native G-buffer target");
            gbuffer_rtvs[i] = gbuffer_views[i].Get();
        }
        auto bind_gbuffer = [&] { context->OMSetRenderTargets(4, gbuffer_rtvs, dsv.Get()); };
        auto bind_lighting = [&] { context->OMSetRenderTargets(2, gbuffer_rtvs, dsv.Get()); };
        ComPtr<ID3D11RenderTargetView> ao, color;
        check(SUCCEEDED(device->CreateRenderTargetView(ao_tex.Get(), nullptr, &ao)), "Create AO target");
        check(SUCCEEDED(device->CreateRenderTargetView(color_tex.Get(), nullptr, &color)), "Create composition target");
        D3D11_BUFFER_DESC cb_desc{};
        cb_desc.ByteWidth = 256; cb_desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        ComPtr<ID3D11Buffer> cb;
        check(SUCCEEDED(device->CreateBuffer(&cb_desc, nullptr, &cb)), "Create native VS buffer");
        auto* cb_ptr = cb.Get();
        context->VSSetConstantBuffers(0, 1, &cb_ptr);
        static unsigned calls = 0;
        capture.set_world_pass_callback(+[](ID3D11DeviceContext* c) {
            ++calls;
            c->DrawInstanced(0, 0, 0, 0); // recursion through the installed hook
            return true;
        });
        auto draw = [&](ID3D11PixelShader* ps, ID3D11RenderTargetView* rtv, ID3D11DepthStencilView* depth,
                        float min_depth, float max_depth) {
            const D3D11_VIEWPORT vp{0, 0, float(kWidth), float(kHeight), min_depth, max_depth};
            context->RSSetViewports(1, &vp);
            context->OMSetRenderTargets(1, &rtv, depth);
            context->PSSetShader(ps, nullptr, 0);
            context->DrawIndexed(0, 0, 0);
        };
        draw(forward_ps.Get(), color.Get(), dsv.Get(), 0.01f, 0.9f);
        check(calls == 0, "No injection before native composition");
        bind_gbuffer();
        draw(depth_ps.Get(), ao.Get(), ao_dsv.Get(), 0, 1);
        bind_lighting();
        draw(compose_ps.Get(), color.Get(), mirror_dsv.Get(), 0, 1);
        draw(forward_ps.Get(), color.Get(), mirror_dsv.Get(), 0.01f, 0.9f);
        check(calls == 0, "Reject mismatched mirror depth");
        draw(compose_ps.Get(), color.Get(), dsv.Get(), 0, 1);
        draw(forward_ps.Get(), color.Get(), dsv.Get(), 0.9f, 1);
        check(calls == 0, "Reject cab viewport");
        draw(forward_ps.Get(), color.Get(), dsv.Get(), 0.01f, 0.9f);
        draw(forward_ps.Get(), color.Get(), dsv.Get(), 0.01f, 0.9f);
        check(calls == 1, "Inject exactly once without recursive capture");
        capture.end_frame(context.Get());
        // Main G-buffer and lighting are sufficient when SSAO is omitted.
        bind_gbuffer();
        bind_lighting();
        draw(compose_ps.Get(), color.Get(), dsv.Get(), 0, 1);
        draw(forward_ps.Get(), color.Get(), dsv.Get(), 0.01f, 0.9f);
        check(calls == 2, "Rearm injection on next frame");
        capture.shutdown();
        MH_Uninitialize();
        std::cout << "Capture-derived world pass hooks passed.\n";
        return 0;
    }

    if (argc == 2) {
        // Optional integration check with the locally captured ETS2 DXBC files.
        // No captured game shader binaries need to be bundled with the HUD.
        const auto fixture = [&](const char* filename) {
            std::ifstream stream(std::filesystem::path(argv[1]) / filename, std::ios::binary);
            std::vector<char> bytes((std::istreambuf_iterator<char>(stream)), {});
            check(!bytes.empty(), "Read native shader fixture");
            return bytes;
        };
        const auto vs_bytes = fixture("ets2_1_61_cab_vs.cso");
        const auto ps_bytes = fixture("ets2_1_61_cab_ps.cso");
        const auto taa_bytes = fixture("ets2_1_61_taa_ps.cso");
        ComPtr<ID3D11VertexShader> vs;
        ComPtr<ID3D11PixelShader> ps, taa;
        // The engine initializes this shader before telemetry plugins load.
        check(SUCCEEDED(device->CreateVertexShader(vs_bytes.data(), vs_bytes.size(), nullptr, &vs)), "Pre-existing cab VS");
        check(MH_Initialize() == MH_OK, "Initialize native capture hooks");
        hud::Dx11CabCapture capture;
        check(capture.install(), "Install native capture hooks");
        check(SUCCEEDED(device->CreatePixelShader(ps_bytes.data(), ps_bytes.size(), nullptr, &ps)), "Cab PS");
        check(SUCCEEDED(device->CreatePixelShader(taa_bytes.data(), taa_bytes.size(), nullptr, &taa)), "TAA PS");

        std::array<float, 128> initial{};
        auto buffer = [&](const float* data) {
            D3D11_BUFFER_DESC desc{};
            desc.ByteWidth = sizeof(initial);
            desc.Usage = D3D11_USAGE_DYNAMIC;
            desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
            desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            D3D11_SUBRESOURCE_DATA source{data, 0, 0};
            ComPtr<ID3D11Buffer> result;
            check(SUCCEEDED(device->CreateBuffer(&desc, &source, &result)), "Create native constants");
            return result;
        };
        auto view = buffer(initial.data());
        auto material = buffer(initial.data());
        auto jitter = buffer(initial.data());
        ComPtr<ID3D11DeviceContext1> context1;
        check(SUCCEEDED(context.As(&context1)), "Get native ranged constant context");
        const UINT first = 16, count = 16;
        const auto write = [&](ID3D11Buffer* cb, const std::array<float, 128>& contents) {
            D3D11_MAPPED_SUBRESOURCE mapped{};
            check(SUCCEEDED(context->Map(cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped)), "Map native constants");
            std::memcpy(mapped.pData, contents.data(), sizeof(contents));
            context->Unmap(cb, 0);
        };
        std::array<float, 128> matrices{}, properties{}, taa_constants{};
        const auto offset = first * 4;
        for (unsigned i = 0; i < 4; ++i) matrices[offset + i * 5] = 1.0f;
        matrices[offset + 16] = 0.65f;
        matrices[offset + 21] = 1.15f;
        matrices[offset + 18] = -0.002f;
        matrices[offset + 22] = -0.004f;
        matrices[offset + 30] = -1.0f;
        properties[offset + 12] = 1.0f;
        taa_constants[offset + 32] = 0.001f;
        taa_constants[offset + 33] = -0.002f;
        write(view.Get(), matrices);
        write(material.Get(), properties);
        write(jitter.Get(), taa_constants);
        for (unsigned frame = 0; frame < 2; ++frame) {
            context->VSSetShader(vs.Get(), nullptr, 0);
            context->PSSetShader(ps.Get(), nullptr, 0);
            auto* view_buffer = view.Get();
            auto* material_buffer = material.Get();
            context1->VSSetConstantBuffers1(0, 1, &view_buffer, &first, &count);
            context1->PSSetConstantBuffers1(0, 1, &material_buffer, &first, &count);
            context->DrawIndexed(0, 0, 0);
            if (frame == 0) {
                context->PSSetShader(taa.Get(), nullptr, 0);
                auto* taa_buffer = jitter.Get();
                context1->PSSetConstantBuffers1(0, 1, &taa_buffer, &first, &count);
                context->Draw(0, 0);
            }
            const auto cab = capture.readback_for_test(context.Get());
            check(cab && cab->model_to_view[0] == 1.0f, "Native cab draw captured ranged matrices");
            const auto x = frame == 0 ? 0.f : matrices[offset + 18];
            const auto y = frame == 0 ? 0.f : matrices[offset + 22];
            check(std::abs(cab->model_to_clip[2] - x) < 1e-6f &&
                std::abs(cab->model_to_clip[6] - y) < 1e-6f, "Native cab projection jitter correction");
            capture.end_frame(context.Get());
            check(!capture.readback_for_test(context.Get()), "Native cab matrix does not survive the frame");
        }
        capture.shutdown();
        MH_Uninitialize();
        std::cout << "Native cab capture integration passed.\n";
        return 0;
    }

    hud::Dx11WindscreenRenderer renderer;
    std::string error;
    if (!renderer.init(device.Get(), context.Get(), &error)) {
        throw std::runtime_error("Init Dx11WindscreenRenderer: " + error);
    }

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

    // Verify level_horizon keeps the center horizon line horizontal at cy while pitch/roll still move other elements.
    {
        hud::TelemetrySnapshot pitched{};
        pitched.electric_enabled = true;
        pitched.engine_enabled = true;
        pitched.speed_mps = 24.0f;
        pitched.displayed_gear = 10;
        pitched.heading_deg = 45.0f;
        pitched.pitch_rad = 10.0f * std::numbers::pi_v<float> / 180.0f;
        pitched.roll_rad = 0.25f;
        auto pitched_level = hud::build_hud_state(pitched, 0.5);
        pitched_level.visibility = hud::parse_hud_config(
            "[hud]\nshow_roll = 0\nshow_heading = 0\nshow_map = 0\n"
            "show_flight_path_marker = 0\nshow_boresight = 0\nshow_combiner_brackets = 0\n"
            "show_pitch = 1\nlevel_horizon = 1\n").visibility;

        // Isolate just the horizon line vs pitch rungs by toggling level_horizon under pitch + roll.
        auto pitched_tilted = pitched_level;
        pitched_tilted.visibility.level_horizon = false;

        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, pitched_level, quad, 0.96f),
              "Render HUD with level_horizon = 1 under pitch and roll");
        UINT pitch_a = 0;
        const auto pixels_level = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch_a);

        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, pitched_tilted, quad, 0.96f),
              "Render HUD with level_horizon = 0 under pitch and roll");
        UINT pitch_b = 0;
        const auto pixels_tilted = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch_b);
        check(pixels_level != pixels_tilted, "level_horizon changes horizon rendering under pitch and roll");

        // Compare against a flat-attitude level horizon: center row (cy=355 -> y~177 in 320x180 fullscreen quad)
        // must remain illuminated at x~140..145 on the left wing of the center horizon line.
        hud::TelemetrySnapshot flat = pitched;
        flat.pitch_rad = 0.0f;
        flat.roll_rad = 0.0f;
        auto flat_only_horizon = hud::build_hud_state(flat, 0.5);
        flat_only_horizon.visibility = pitched_level.visibility;
        flat_only_horizon.attitude.pitch_rungs.clear();
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, flat_only_horizon, quad, 0.96f),
              "Render flat horizon baseline");
        UINT pitch_c = 0;
        const auto pixels_horizon_only = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch_c);

        // Every lit pixel of the flat center horizon line must also be lit when pitched/rolled with level_horizon=1,
        // and pitched_level must have additional lit pixels from the rolling/pitching ladder rungs.
        std::size_t flat_lit = 0;
        std::size_t flat_matched = 0;
        std::size_t extra_rung_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row_flat = pixels_horizon_only.data() + y * pitch_c;
            const auto* row_lvl  = pixels_level.data() + y * pitch_a;
            for (UINT x = 0; x < kWidth; ++x) {
                const bool lit_flat = row_flat[x * 4 + 1] > 40;
                const bool lit_lvl  = row_lvl[x * 4 + 1] > 40;
                if (lit_flat) {
                    ++flat_lit;
                    if (lit_lvl) ++flat_matched;
                } else if (lit_lvl) {
                    ++extra_rung_lit;
                }
            }
        }
        check(flat_lit > 20 && flat_matched == flat_lit,
              "Center horizon line stays level at center under non-zero pitch and roll");
        check(extra_rung_lit > 20,
              "Pitch ladder rungs still roll and pitch around the level horizon line");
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

    // 4. GPU-projected cab quad path (vs_main_gpu_cab)
    {
        hud::GpuCabState gpu_state{};
        gpu_state.has_cab = 1u;
        gpu_state.has_taa = 1u;
        gpu_state.eye_aligned = 1u;
        gpu_state.eye_forward_aligned = 1u;
        gpu_state.eye_anchor[0] = 0.0f;
        gpu_state.eye_anchor[1] = 0.0f;
        gpu_state.eye_anchor[2] = 0.0f;
        // Identity model_to_view
        gpu_state.model_to_view[0] = 1.0f;
        gpu_state.model_to_view[5] = 1.0f;
        gpu_state.model_to_view[10] = 1.0f;
        gpu_state.model_to_view[15] = 1.0f;
        // Perspective projection (row-major) looking down -Z
        const hud::Mat4 proj = hud::make_perspective_rh_zo(1.1f, static_cast<float>(kWidth) / kHeight, 0.1f, 100.0f);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                gpu_state.model_to_clip[r * 4 + c] = proj.m[c * 4 + r];
            }
        }
        gpu_state.taa_jitter[0] = 0.001f;
        gpu_state.taa_jitter[1] = -0.001f;

        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth = sizeof(hud::GpuCabState);
        bd.Usage = D3D11_USAGE_DEFAULT;
        bd.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        bd.MiscFlags = D3D11_RESOURCE_MISC_BUFFER_STRUCTURED;
        bd.StructureByteStride = sizeof(hud::GpuCabState);
        D3D11_SUBRESOURCE_DATA init{&gpu_state, 0, 0};
        ComPtr<ID3D11Buffer> cab_buf;
        ComPtr<ID3D11ShaderResourceView> cab_srv;
        check(SUCCEEDED(device->CreateBuffer(&bd, &init, &cab_buf)), "Create GPU cab state buffer");
        D3D11_SHADER_RESOURCE_VIEW_DESC srvd{};
        srvd.Format = DXGI_FORMAT_UNKNOWN;
        srvd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER;
        srvd.Buffer.NumElements = 1;
        check(SUCCEEDED(device->CreateShaderResourceView(cab_buf.Get(), &srvd, &cab_srv)), "Create GPU cab state SRV");

        hud::GpuCabProjectionInput gpu_in{};
        gpu_in.cab_state_srv = cab_srv.Get();
        gpu_in.mount = hud::WindscreenMount{};
        gpu_in.mount.head_relative_offset = {0.0f, 0.0f, -0.75f};

        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv_gpu_cab(sdr_rtv.Get(), kWidth, kHeight, state, gpu_in, 0.96f),
              "Render HUD via GPU cab projection shader");
        UINT pitch = 0;
        const auto px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++lit;
        }
        check(lit > 300, "GPU cab projection illuminates HUD pixels");

        // When has_cab == 0, shader must collapse quad to degenerate (0 lit pixels).
        gpu_state.has_cab = 0u;
        context->UpdateSubresource(cab_buf.Get(), 0, nullptr, &gpu_state, 0, 0);
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv_gpu_cab(sdr_rtv.Get(), kWidth, kHeight, state, gpu_in, 0.96f),
              "Render GPU cab with has_cab == 0");
        const auto empty_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t empty_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = empty_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 0 || row[x * 4 + 1] > 0 || row[x * 4 + 2] > 0) ++empty_lit;
        }
        check(empty_lit == 0, "GPU cab shader draws nothing when has_cab == 0");
    }

    // 5. GPU Minimap static road VB + route VB rendering
    {
        satnav::MapGraph graph;
        graph.add({1, 2, {{-40.0f, 0.0f, 0.0f}, {40.0f, 0.0f, -80.0f}}, true});
        graph.add({2, 3, {{0.0f, 0.0f, 20.0f}, {0.0f, 0.0f, -90.0f}}, true});
        hud::Minimap minimap(graph);
        static int road_uploads = 0;
        const auto count_upload = [](const char*) { ++road_uploads; };
        renderer.set_minimap(&minimap, count_upload);
        renderer.set_minimap(&minimap, count_upload);
        check(road_uploads == 1, "Reapplying the same minimap must not upload the roads again");

        hud::Dx11WindscreenRenderer deferred_renderer;
        deferred_renderer.set_minimap(&minimap, count_upload);
        check(road_uploads == 1, "Minimap attached before renderer initialization must defer its upload");
        check(deferred_renderer.init(device.Get(), context.Get(), &error), "Initialize renderer with pending minimap");
        check(road_uploads == 2, "Pending minimap must upload once during renderer initialization");
        deferred_renderer.shutdown();

        auto map_state = state;
        map_state.minimap.reset();
        map_state.gpu_minimap.valid = true;
        map_state.gpu_minimap.truck_x = 0.0f;
        map_state.gpu_minimap.truck_z = 0.0f;
        map_state.gpu_minimap.fwd_x = 0.0f;
        map_state.gpu_minimap.fwd_z = -1.0f;
        map_state.gpu_minimap.route_xz = std::make_shared<std::vector<hud::Vec2>>(
            std::vector<hud::Vec2>{{0.0f, 0.0f}, {0.0f, -60.0f}, {20.0f, -85.0f}});

        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, map_state, quad, 0.96f),
              "Render HUD with GPU minimap");
        UINT pitch = 0;
        const auto with_map = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);

        map_state.visibility.show_map = false;
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(renderer.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, map_state, quad, 0.96f),
              "Render HUD with GPU minimap hidden");
        const auto without_map = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        check(with_map != without_map, "GPU minimap contributes visible pixels");
    }

    // 6. GPU Instanced 3D Driving-Line Renderer + Depth Occlusion
    {
        hud::Dx11DrivingLineRenderer dl;
        std::string dl_err;
        check(dl.init(device.Get(), context.Get(), &dl_err), "Init Dx11DrivingLineRenderer");

        std::vector<satnav::Segment> segs;
        for (int i = 0; i < 6; ++i) {
            satnav::Segment s{};
            s.start = {0.0f, 0.0f, -6.0f - i * 3.0f};
            s.end = {0.0f, 0.0f, -9.0f - i * 3.0f};
            s.center_distance_m = 7.5f + i * 3.0f;
            s.band = static_cast<satnav::SegmentBand>(i % 4);
            s.shape = (i == 4) ? satnav::SegmentShape::left_wing
                    : (i == 5) ? satnav::SegmentShape::center_thread
                               : satnav::SegmentShape::full;
            if (i == 5) s.center_thread_intensity = 0.9f;
            if (i == 1) { s.drift_glow_offset_m = 1.2f; s.drift_glow_intensity = 0.8f; }
            segs.push_back(s);
        }
        satnav::Segment standalone_glow{};
        standalone_glow.start = {0.0f, 0.0f, -18.0f};
        standalone_glow.end = {0.0f, 0.0f, -21.0f};
        standalone_glow.center_distance_m = 19.5f;
        standalone_glow.shape = satnav::SegmentShape::drift_glow;
        standalone_glow.drift_glow_offset_m = -1.1f;
        standalone_glow.drift_glow_intensity = 0.7f;
        segs.push_back(standalone_glow);

        satnav::TraceWave wave;
        wave.advance(0.016f, 1.0f, 45.0f, 200.0f);
        satnav::DrivingLine cfg{};
        cfg.audio_reactive = true;
        const auto dl_frame = hud::build_gpu_driving_line_frame(segs, wave, cfg);
        check(dl_frame.instances.size() == 8, "DrivingLineFrame packs arrows + drift glow");
        check(dl_frame.instances.back().kind == 1u &&
              std::abs(dl_frame.instances.back().drift_offset_m + 1.1f) < 1e-4f,
              "Standalone drift_glow segment packs only a kind=1 instance");

        hud::CameraSnapshot cam{};
        cam.valid = true;
        cam.position = {0.0f, 2.5f, 0.0f};
        cam.rotation = hud::quat_from_euler_yxz(0.0f, -0.15f, 0.0f);
        cam.projection = hud::make_perspective_rh_zo(1.1f, static_cast<float>(kWidth) / kHeight, 0.5f, 200.0f);

        // Native world projection from sharp TAA capture event 12517. The
        // model is translated and rotated; its transform must cancel out.
        float native[32]{
            -0.999780774f, 0.00019473332f, -0.0209235810f, -9.58584595f,
            -0.00163753424f, 0.996161699f, 0.0875166282f, 1.21333718f,
             0.0208603144f, 0.0875317231f, -0.995942950f, -44.4285774f,
             0,0,0,1,
            -0.629187822f, 0.000118547882f, -0.0131221861f, -6.03057909f,
            -0.00182738120f, 1.11452484f, 0.0976895839f, 1.34748971f,
             0.00000260735032f, 0.0000109406739f, -0.000124483850f, 0.194471821f,
            -0.0208603144f, -0.0875317231f, 0.995942950f, 44.4285774f,
        };
        D3D11_BUFFER_DESC cb_desc{};
        cb_desc.ByteWidth = sizeof(native);
        cb_desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
        ComPtr<ID3D11Buffer> native_cb;
        D3D11_SUBRESOURCE_DATA native_init{native, 0, 0};
        check(SUCCEEDED(device->CreateBuffer(&cb_desc, &native_init, &native_cb)), "Create native VS b0");
        ID3D11Buffer* native_ptr = native_cb.Get();
        context->VSSetConstantBuffers(0, 1, &native_ptr);
        context->VSSetConstantBuffers(1, 1, &native_ptr);
        context->PSSetConstantBuffers(1, 1, &native_ptr);
        auto world_tex = create_rt_texture(device.Get(), kWidth, kHeight, DXGI_FORMAT_R16G16B16A16_FLOAT);
        ComPtr<ID3D11RenderTargetView> world_rtv;
        check(SUCCEEDED(device->CreateRenderTargetView(world_tex.Get(), nullptr, &world_rtv)), "Create scene HDR RTV");
        D3D11_TEXTURE2D_DESC dtd{};
        dtd.Width = kWidth;
        dtd.Height = kHeight;
        dtd.MipLevels = 1;
        dtd.ArraySize = 1;
        dtd.Format = DXGI_FORMAT_R32G8X24_TYPELESS;
        dtd.SampleDesc.Count = 1;
        dtd.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        ComPtr<ID3D11Texture2D> depth_tex;
        ComPtr<ID3D11DepthStencilView> depth_dsv;
        check(SUCCEEDED(device->CreateTexture2D(&dtd, nullptr, &depth_tex)), "Create native depth texture");
        D3D11_DEPTH_STENCIL_VIEW_DESC dsv_desc{};
        dsv_desc.Format = DXGI_FORMAT_D32_FLOAT_S8X24_UINT;
        dsv_desc.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
        check(SUCCEEDED(device->CreateDepthStencilView(depth_tex.Get(), &dsv_desc, &depth_dsv)), "Create native DSV");
        auto* rtv = world_rtv.Get();
        context->OMSetRenderTargets(1, &rtv, depth_dsv.Get());
        const D3D11_VIEWPORT viewport{0, 0, float(kWidth), float(kHeight), 0.01f, 0.9f};
        context->RSSetViewports(1, &viewport);
        const FLOAT scene_clear[4]{0, 0, 0, 1};
        auto draw_and_count = [&](const hud::DrivingLineFrame& frame, float depth_value, float* x_mean = nullptr) {
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH | D3D11_CLEAR_STENCIL, depth_value, 0);
            context->ClearRenderTargetView(world_rtv.Get(), scene_clear);
            check(dl.render_world(frame, cam), "Draw on native world targets");
            UINT pitch = 0;
            const auto pixels = readback_texture(device.Get(), context.Get(), world_tex.Get(), &pitch);
            std::size_t lit = 0;
            float sum_x = 0;
            for (UINT y = 0; y < kHeight; ++y) {
                const auto* row = reinterpret_cast<const std::uint16_t*>(pixels.data() + y*pitch);
                for (UINT x = 0; x < kWidth; ++x) {
                    check(row[4*x+3] == 0x3c00, "Preserve scene alpha");
                    if (row[4*x] || row[4*x+1] || row[4*x+2]) { ++lit; sum_x += float(x); }
                }
            }
            if (x_mean && lit) *x_mean = sum_x / float(lit);
            return lit;
        };
        hud::DrivingLineFrame marker = dl_frame;
        marker.instances.resize(1);
        float marker_x = 0, shifted_x = 0;
        check(draw_and_count(marker, 0.01f, &marker_x) > 0, "Single marker visible on world far depth");
        // Camera-space road depth ~0.033; closer vehicle and cab must occlude.
        check(draw_and_count(marker, 0.08f) == 0, "Closer geometry occludes marker");
        check(draw_and_count(marker, 0.95f) == 0, "Cab depth occludes marker");
        // Change the native projection center without changing the camera snapshot.
        for (int i = 0; i < 4; ++i) native[16 + i] += 0.2f * native[8 + i];
        context->UpdateSubresource(native_cb.Get(), 0, nullptr, native, 0, 0);
        check(draw_and_count(marker, 0.01f, &shifted_x) > 0 && shifted_x < marker_x - 20.0f,
              "Native projection jitter/center shifts the marker");
        check(draw_and_count(dl_frame, 0.01f) > 0, "Full route renders in the native pass");

        // Verify all 3D cruise shapes (cylindrical tube, extruded bar, orb+tether, standing pylon, origami hinge) render cleanly.
        {
            std::vector<satnav::Segment> cruise_segs;
            satnav::Segment tube_seg{};
            tube_seg.start = {-0.75f, 0.35f, -8.0f};
            tube_seg.end = {-0.75f, 0.55f, -11.0f};
            tube_seg.start_lift_m = 0.35f;
            tube_seg.end_lift_m = 0.55f;
            tube_seg.center_distance_m = 9.5f;
            tube_seg.shape = satnav::SegmentShape::stroke;
            tube_seg.width_scale = 0.28f;
            tube_seg.thickness_m = 0.12f;
            tube_seg.use_segment_length = true;
            cruise_segs.push_back(tube_seg);

            satnav::Segment bar_seg{};
            bar_seg.start = {0.75f, 0.15f, -8.0f};
            bar_seg.end = {0.75f, 0.15f, -11.0f};
            bar_seg.start_lift_m = 0.15f;
            bar_seg.end_lift_m = 0.15f;
            bar_seg.center_distance_m = 9.5f;
            bar_seg.shape = satnav::SegmentShape::stroke;
            bar_seg.width_scale = 0.32f;
            bar_seg.thickness_m = 0.18f;
            bar_seg.use_segment_length = true;
            bar_seg.extruded_bar = true;
            cruise_segs.push_back(bar_seg);

            satnav::Segment pt_seg{};
            pt_seg.start = {0.35f, 0.0f, -10.0f};
            pt_seg.end = {0.35f, 0.0f, -11.0f};
            pt_seg.extra_lift_m = 0.65f;
            pt_seg.start_lift_m = 0.65f;
            pt_seg.end_lift_m = 0.65f;
            pt_seg.center_distance_m = 10.5f;
            pt_seg.shape = satnav::SegmentShape::point;
            pt_seg.width_scale = 0.40f;
            pt_seg.thickness_m = 0.22f;
            pt_seg.ground_tether = true;
            cruise_segs.push_back(pt_seg);

            satnav::Segment pylon_seg{};
            pylon_seg.start = {-1.35f, 0.0f, -11.0f};
            pylon_seg.end = {-1.35f, 0.0f, -12.0f};
            pylon_seg.center_distance_m = 11.5f;
            pylon_seg.shape = satnav::SegmentShape::pylon;
            pylon_seg.roll_rad = -0.28f;
            pylon_seg.pitch_rad = -0.20f;
            pylon_seg.width_scale = 0.26f;
            pylon_seg.thickness_m = 0.55f;
            cruise_segs.push_back(pylon_seg);

            satnav::Segment ori_l{};
            ori_l.start = {0.0f, 0.0f, -12.0f};
            ori_l.end = {0.0f, 0.0f, -13.0f};
            ori_l.extra_lift_m = 0.30f;
            ori_l.start_lift_m = 0.30f;
            ori_l.end_lift_m = 0.30f;
            ori_l.center_distance_m = 12.5f;
            ori_l.shape = satnav::SegmentShape::left_wing;
            ori_l.roll_rad = -1.0f;
            ori_l.thickness_m = 0.07f;
            ori_l.hinge_inner = true;
            cruise_segs.push_back(ori_l);

            const auto cruise_frame = hud::build_gpu_driving_line_frame(cruise_segs, wave, cfg);
            check(cruise_frame.instances.size() == 5, "Packs tube, extruded bar, orb+tether, pylon, and origami instances");
            check(draw_and_count(cruise_frame, 0.01f) > 0, "All 3D cruise shapes render visible pixels in DX11 pass");
            // Verify pylon alone renders pixels (confirming VS culling doesn't discard all visible faces).
            hud::DrivingLineFrame pylon_only = cruise_frame;
            pylon_only.instances = {cruise_frame.instances[3]};
            check(draw_and_count(pylon_only, 0.01f) > 0, "3D standing pylon renders visible pixels");
            // Verify extruded bar alone renders pixels.
            hud::DrivingLineFrame bar_only = cruise_frame;
            bar_only.instances = {cruise_frame.instances[1]};
            const std::size_t full_bar_lit = draw_and_count(bar_only, 0.01f);
            check(full_bar_lit > 0, "3D extruded prism bar renders visible pixels");

            // Verify shader respects small animated geometry scales without snapping to hard minimum floors.
            hud::DrivingLineFrame full_orb = cruise_frame;
            full_orb.instances = {cruise_frame.instances[2]};
            const std::size_t full_orb_lit = draw_and_count(full_orb, 0.01f);
            hud::DrivingLineFrame tiny_orb = full_orb;
            tiny_orb.instances[0].width_scale *= 0.05f;
            tiny_orb.instances[0].extra_lift_m *= 0.05f;
            tiny_orb.instances[0].start_lift_m *= 0.05f;
            tiny_orb.instances[0].end_lift_m *= 0.05f;
            const std::size_t tiny_orb_lit = draw_and_count(tiny_orb, 0.01f);
            check(full_orb_lit > 4 && tiny_orb_lit < full_orb_lit / 3,
                  "Constellation orb shrinks smoothly in shader without popping to a large floor");

            const std::size_t full_pylon_lit = draw_and_count(pylon_only, 0.01f);
            hud::DrivingLineFrame tiny_pylon = pylon_only;
            tiny_pylon.instances[0].thickness_m *= 0.05f;
            tiny_pylon.instances[0].width_scale *= 0.05f;
            tiny_pylon.instances[0].length_scale *= 0.05f;
            const std::size_t tiny_pylon_lit = draw_and_count(tiny_pylon, 0.01f);
            check(full_pylon_lit > 4 && tiny_pylon_lit < full_pylon_lit / 3,
                  "Standing pylon shrinks smoothly in shader without 15cm minimum height floor");

            hud::DrivingLineFrame zero_pylon = pylon_only;
            zero_pylon.instances[0].thickness_m = 0.0f;
            check(draw_and_count(zero_pylon, 0.01f) == 0,
                  "Zero-height pylon culls cleanly to zero pixels");
        }
        ComPtr<ID3D11RenderTargetView> restored_rtv;
        ComPtr<ID3D11DepthStencilView> restored_dsv;
        context->OMGetRenderTargets(1, &restored_rtv, &restored_dsv);
        check(restored_rtv.Get() == rtv && restored_dsv.Get() == depth_dsv.Get(), "Restore native targets");
        ComPtr<ID3D11Buffer> restored_b0, restored_b1, restored_ps_b1;
        context->VSGetConstantBuffers(0, 1, &restored_b0);
        context->VSGetConstantBuffers(1, 1, &restored_b1);
        context->PSGetConstantBuffers(1, 1, &restored_ps_b1);
        check(restored_b0.Get() == native_ptr && restored_b1.Get() == native_ptr && restored_ps_b1.Get() == native_ptr,
              "Preserve native constant slots");
        D3D11_VIEWPORT restored_vp{}; UINT vp_count = 1;
        context->RSGetViewports(&vp_count, &restored_vp);
        check(vp_count == 1 && restored_vp.MinDepth == viewport.MinDepth && restored_vp.MaxDepth == viewport.MaxDepth,
              "Preserve native world viewport depth range");
        // Verify depth remains exactly the supplied clear value after drawing.
        context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 0.01f, 0);
        UINT depth_pitch = 0;
        const auto before_depth = readback_texture(device.Get(), context.Get(), depth_tex.Get(), &depth_pitch);
        check(dl.render_world(marker, cam), "Draw marker without writing depth");
        const auto after_depth = readback_texture(device.Get(), context.Get(), depth_tex.Get(), &depth_pitch);
        for (UINT y = 0; y < kHeight; ++y) {
            for (UINT x = 0; x < kWidth; ++x) {
                const auto i = y * depth_pitch + x * 8;
                check(std::memcmp(before_depth.data() + i, after_depth.data() + i, 4) == 0,
                      "Driving line leaves native depth unchanged");
            }
        }
        dl.shutdown();
    }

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
