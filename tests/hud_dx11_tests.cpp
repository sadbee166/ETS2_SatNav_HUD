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
        renderer.set_minimap(&minimap);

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

        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dl_frame, cam),
              "Render GPU instanced driving lines");
        UINT pitch = 0;
        const auto dl_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t dl_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = dl_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++dl_lit;
        }
        check(dl_lit > 100, "GPU instanced driving lines illuminate pixels");

        // Depth occlusion test: clear depth to 0.0 (everything closer than driving lines) -> 0 lit pixels.
        D3D11_TEXTURE2D_DESC dtd{};
        dtd.Width = kWidth;
        dtd.Height = kHeight;
        dtd.MipLevels = 1;
        dtd.ArraySize = 1;
        dtd.Format = DXGI_FORMAT_R24G8_TYPELESS;
        dtd.SampleDesc.Count = 1;
        dtd.Usage = D3D11_USAGE_DEFAULT;
        dtd.BindFlags = D3D11_BIND_DEPTH_STENCIL | D3D11_BIND_SHADER_RESOURCE;
        ComPtr<ID3D11Texture2D> depth_tex;
        ComPtr<ID3D11DepthStencilView> depth_dsv;
        check(SUCCEEDED(device->CreateTexture2D(&dtd, nullptr, &depth_tex)), "Create depth texture");
        D3D11_DEPTH_STENCIL_VIEW_DESC dsvd{};
        dsvd.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
        dsvd.ViewDimension = D3D11_DSV_DIMENSION_TEXTURE2D;
        check(SUCCEEDED(device->CreateDepthStencilView(depth_tex.Get(), &dsvd, &depth_dsv)), "Create depth DSV");
        context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 0.0f, 0);

        hud::SceneDepthSnapshot depth_snap{};
        depth_snap.depth_texture = depth_tex.Get();
        depth_snap.depth_func = D3D11_COMPARISON_LESS_EQUAL;
        depth_snap.clear_depth = 1.0f;
        depth_snap.has_clear_depth = true;
        depth_snap.valid = true;
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dl_frame, cam, depth_snap),
              "Render GPU driving lines with occluding depth buffer");
        const auto occ_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t occ_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = occ_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++occ_lit;
        }
        check(occ_lit == 0, "Depth buffer occludes driving lines behind closer geometry");

        // Reversed-Z depth test with standard-Z camera.projection (auto-flips Z_ndc = 1 - Z_ndc).
        context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 0.0f, 0); // far plane in reversed-Z
        hud::SceneDepthSnapshot rev_snap{};
        rev_snap.depth_texture = depth_tex.Get();
        rev_snap.depth_func = D3D11_COMPARISON_GREATER_EQUAL;
        rev_snap.clear_depth = 0.0f;
        rev_snap.has_clear_depth = true;
        rev_snap.valid = true;
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dl_frame, cam, rev_snap),
              "Render GPU driving lines against reversed-Z far depth");
        const auto rev_far_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t rev_far_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = rev_far_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++rev_far_lit;
        }
        check(rev_far_lit > 100, "Reversed-Z far depth lets driving lines render");

        context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 1.0f, 0); // near plane in reversed-Z
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dl_frame, cam, rev_snap),
              "Render GPU driving lines against reversed-Z near depth");
        const auto rev_near_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t rev_near_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = rev_near_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++rev_near_lit;
        }
        check(rev_near_lit == 0, "Reversed-Z near depth occludes driving lines");

        // Separate cab-interior overlay depth pass: world depth is far (0.0), cab overlay has geometry (0.5 != 0.0).
        ComPtr<ID3D11Texture2D> ov_tex;
        ComPtr<ID3D11DepthStencilView> ov_dsv;
        check(SUCCEEDED(device->CreateTexture2D(&dtd, nullptr, &ov_tex)), "Create overlay depth texture");
        check(SUCCEEDED(device->CreateDepthStencilView(ov_tex.Get(), &dsvd, &ov_dsv)), "Create overlay depth DSV");
        context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 0.0f, 0);
        context->ClearDepthStencilView(ov_dsv.Get(), D3D11_CLEAR_DEPTH, 0.5f, 0);
        rev_snap.overlay_depth_texture = ov_tex.Get();
        context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
        check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dl_frame, cam, rev_snap),
              "Render GPU driving lines with occluding cab overlay depth");
        const auto ov_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
        std::size_t ov_lit = 0;
        for (UINT y = 0; y < kHeight; ++y) {
            const auto* row = ov_px.data() + y * pitch;
            for (UINT x = 0; x < kWidth; ++x)
                if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++ov_lit;
        }
        check(ov_lit == 0, "Cab overlay depth pass occludes driving lines");
        // Distant arrow (d = 10m) against infinite-far reversed-Z depth at d_road = 11.5m
        // with finite-far camera.projection (near=0.5, far=40):
        // finite-far (1 - z_std) gives z = 0.5/10 - 0.5/40 = 0.0375 < 0.5/11.5 = 0.0435 (occluded),
        // while infinite-far conversion gives z = 0.5/10 = 0.0500 > 0.0435 (visible).
        {
            std::vector<satnav::Segment> far_segs;
            satnav::Segment fs{};
            fs.start = {0.0f, 0.0f, -9.0f};
            fs.end = {0.0f, 0.0f, -11.0f};
            fs.center_distance_m = 10.0f;
            far_segs.push_back(fs);
            const auto far_frame = hud::build_gpu_driving_line_frame(far_segs, wave, cfg);
            hud::CameraSnapshot far_cam = cam;
            far_cam.projection = hud::make_perspective_rh_zo(1.1f, static_cast<float>(kWidth) / kHeight, 0.5f, 40.0f);
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, 0.5f / 11.5f, 0);
            rev_snap.overlay_depth_texture = nullptr;
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, far_frame, far_cam, rev_snap),
                  "Render distant driving line against infinite-far reversed-Z depth");
            const auto far_px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
            std::size_t far_lit = 0;
            for (UINT y = 0; y < kHeight; ++y) {
                const auto* row = far_px.data() + y * pitch;
                for (UINT x = 0; x < kWidth; ++x)
                    if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++far_lit;
            }
            check(far_lit > 0, "Distant driving line remains visible with infinite-far reversed-Z depth");
        }
        // Regression test: distant arrows (d = 50..70m, z_ndc <= 0.01) against ETS2's
        // [0.01, 0.9] world depth range. With a [0, 1] viewport, z_arrow <= 0.01 fails
        // against road depth 0.01 + 0.89*(0.5/75) = 0.0159 and vanishes; with [0.01, 0.9]
        // it passes on both DSV and SRV depth paths while closer road/vehicle and cab
        // interior ([0.9, 1.0]) depth still occlude it.
        {
            std::vector<satnav::Segment> dist_segs;
            for (int z = -56; z >= -68; z -= 2) {
                satnav::Segment ds{};
                ds.start = {0.0f, 0.0f, static_cast<float>(z)};
                ds.end = {0.0f, 0.0f, static_cast<float>(z - 2)};
                ds.center_distance_m = static_cast<float>(-z + 1);
                dist_segs.push_back(ds);
            }
            satnav::DrivingLine dist_cfg = cfg;
            dist_cfg.arrow_length_m = 3.0f;
            const auto dist_frame = hud::build_gpu_driving_line_frame(dist_segs, wave, dist_cfg);
            hud::CameraSnapshot dist_cam = cam;
            dist_cam.position = {0.0f, 6.0f, 0.0f};
            dist_cam.projection = hud::make_perspective_rh_zo(0.55f, static_cast<float>(kWidth) / kHeight, 0.5f, 200.0f);

            const float ets2_road_depth = 0.01f + 0.89f * (0.5f / 75.0f);
            const float ets2_vehicle_depth = 0.01f + 0.89f * (0.5f / 40.0f);
            const float ets2_cab_depth = 0.95f;

            auto count_lit = [&]() {
                const auto px = readback_texture(device.Get(), context.Get(), sdr_tex.Get(), &pitch);
                std::size_t lit = 0;
                for (UINT y = 0; y < kHeight; ++y) {
                    const auto* row = px.data() + y * pitch;
                    for (UINT x = 0; x < kWidth; ++x)
                        if (row[x * 4 + 0] > 8 || row[x * 4 + 1] > 8 || row[x * 4 + 2] > 8) ++lit;
                }
                return lit;
            };

            // 1. DSV path: visible above distant road in captured [0.01, 0.9] viewport depth range
            hud::SceneDepthSnapshot vp_snap = rev_snap;
            vp_snap.depth_texture = depth_tex.Get();
            vp_snap.overlay_depth_texture = nullptr;
            vp_snap.min_depth = 0.01f;
            vp_snap.max_depth = 0.9f;
            vp_snap.has_viewport_depth = true;
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, ets2_road_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, vp_snap),
                  "Render distant arrows against captured [0.01, 0.9] DSV depth");
            check(count_lit() > 0, "Distant arrows remain visible in captured [0.01, 0.9] DSV depth range");

            // 2. DSV path: occluded by closer vehicle in captured [0.01, 0.9]
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, ets2_vehicle_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, vp_snap),
                  "Render distant arrows against closer vehicle DSV depth");
            check(count_lit() == 0, "Closer vehicle depth occludes distant arrows");

            // 3. DSV path: occluded by cab interior depth in [0.9, 1.0]
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, ets2_cab_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, vp_snap),
                  "Render distant arrows against cab [0.9, 1.0] DSV depth");
            check(count_lit() == 0, "Cab [0.9, 1.0] depth range occludes driving lines");

            // 4. DSV path: standard [0.0, 1.0] viewport occludes distant arrows behind a closer street car
            // (regression: hardcoded MinDepth=0.01 inflated arrow Z above street cars at d=45m)
            hud::SceneDepthSnapshot full_vp_snap = rev_snap;
            full_vp_snap.depth_texture = depth_tex.Get();
            full_vp_snap.overlay_depth_texture = nullptr;
            full_vp_snap.min_depth = 0.0f;
            full_vp_snap.max_depth = 1.0f;
            full_vp_snap.has_viewport_depth = true;
            const float full_vp_car_depth = 0.5f / 45.0f; // 0.0111 > 0.5/56 = 0.0089
            context->ClearDepthStencilView(depth_dsv.Get(), D3D11_CLEAR_DEPTH, full_vp_car_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, full_vp_snap),
                  "Render distant arrows against [0.0, 1.0] street-car DSV depth");
            check(count_lit() == 0, "Closer street car occludes distant arrows when world viewport is [0.0, 1.0]");

            // 5. SRV path (mismatched depth resolution, e.g. upscaled render target)
            D3D11_TEXTURE2D_DESC srv_dtd = dtd;
            srv_dtd.Width = kWidth / 2;
            srv_dtd.Height = kHeight / 2;
            ComPtr<ID3D11Texture2D> srv_depth_tex;
            ComPtr<ID3D11DepthStencilView> srv_depth_dsv;
            check(SUCCEEDED(device->CreateTexture2D(&srv_dtd, nullptr, &srv_depth_tex)), "Create half-res depth texture");
            check(SUCCEEDED(device->CreateDepthStencilView(srv_depth_tex.Get(), &dsvd, &srv_depth_dsv)), "Create half-res depth DSV");

            hud::SceneDepthSnapshot srv_snap = vp_snap;
            srv_snap.depth_texture = srv_depth_tex.Get();
            context->ClearDepthStencilView(srv_depth_dsv.Get(), D3D11_CLEAR_DEPTH, ets2_road_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, srv_snap),
                  "Render distant arrows against captured [0.01, 0.9] SRV depth");
            check(count_lit() > 0, "Distant arrows remain visible in captured [0.01, 0.9] SRV depth range");

            context->ClearDepthStencilView(srv_depth_dsv.Get(), D3D11_CLEAR_DEPTH, ets2_vehicle_depth, 0);
            context->ClearRenderTargetView(sdr_rtv.Get(), clear_zero);
            check(dl.render_to_rtv(sdr_rtv.Get(), kWidth, kHeight, dist_frame, dist_cam, srv_snap),
                  "Render distant arrows against closer vehicle SRV depth");
            check(count_lit() == 0, "Closer vehicle SRV depth occludes distant arrows");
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
