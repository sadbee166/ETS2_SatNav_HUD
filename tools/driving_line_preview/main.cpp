#include <windows.h>
#include <d3d11.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include "imgui.h"
#include "imgui_impl_dx11.h"
#include "hud/dx11_driving_line_renderer.hpp"
#include "hud/hud_config.hpp"
#include "hud/windscreen_math.hpp"
#include "route/anti_fatigue.hpp"

namespace {
using Microsoft::WRL::ComPtr;
using satnav::CruiseTransformMode;
constexpr auto& modes = satnav::cruise_transform_modes;
constexpr std::array mode_names{
    "condense", "comet", "morse", "constellation", "double_helix", "unzip",
    "runway", "maglev", "split_wing", "origami", "breathing", "heartbeat", "ripple"
};
static_assert(mode_names.size() == modes.size());
constexpr float speed_mps = 25.0f;
constexpr float horizon_m = speed_mps * 12.0f;
constexpr float preview_exposure = 50.0f;
constexpr int sample_rate = 48000;

const char* mode_name(CruiseTransformMode mode) {
    const auto it = std::find(modes.begin(), modes.end(), mode);
    return it == modes.end() ? "unknown" : mode_names[it - modes.begin()];
}

struct Preview {
    satnav::DrivingLine config;
    satnav::AntiFatigueController controller;
    satnav::TraceWave wave;
    satnav::BassDetector bass{sample_rate};
    double travel_m = 0.0;
    std::uint64_t audio_samples = 0;
    double sample_remainder = 0.0;
    int selected = -1;
    bool cruise = true;
    bool audio = true;
    bool paused = false;
    bool quit = false;
    UINT width = 1280, height = 720;
    bool resized = false;
    bool minimized = false;

    void reset() {
        controller.reset();
        wave.reset();
        bass = satnav::BassDetector(sample_rate);
        travel_m = 0.0;
        audio_samples = 0;
        sample_remainder = 0.0;
    }

    // Synthesized 55 Hz kick envelope at 120 BPM, fed through the production detector.
    // 合成每分钟 120 拍、55 Hz 的低音鼓包络，使用游戏实际的低音检测器。
    float beat(float dt, const satnav::DrivingLine& line) {
        bass.configure(line.audio_bass_cutoff_hz, line.audio_sensitivity, line.audio_cooldown_s);
        sample_remainder += dt * sample_rate;
        const auto count = static_cast<std::size_t>(sample_remainder);
        sample_remainder -= count;
        std::vector<float> frames(count * 2);
        for (std::size_t i = 0; i < count; ++i, ++audio_samples) {
            const double age = double(audio_samples % (sample_rate / 2)) / sample_rate;
            const double envelope = 0.55 * std::exp(-age * 28.0);
            const float sound = static_cast<float>(envelope * std::sin(2 * std::numbers::pi * 55.0 * age));
            frames[2 * i] = frames[2 * i + 1] = sound;
        }
        return bass.process(line.audio_reactive ? frames.data() : nullptr, count);
    }

    hud::DrivingLineFrame advance(float dt) {
        auto line = config;
        auto& ct = line.anti_fatigue.cruise_transform;
        if (selected >= 0) {
            ct.mode = modes[selected];
            ct.sequence_override = false;
        }
        line.audio_reactive = line.audio_reactive && audio;
        travel_m += speed_mps * dt;
        if (dt > 0.0f) {
            const float kick = beat(dt, line);
            if (line.audio_reactive) wave.advance(dt, kick, line.audio_wave_speed_mps, horizon_m + 60.0f);
            else wave.reset();
        }

        const double interval = line.arrow_interval_m;
        const auto first = static_cast<std::int64_t>(std::ceil(travel_m / interval));
        const float phase = static_cast<float>(first * interval - travel_m);
        const std::array<satnav::Point, 2> path{{{0, 0, 0}, {0, 0, -horizon_m}}};
        auto segments = satnav::ribbon_segments(path, phase, {}, line);
        satnav::AntiFatigueInput input{};
        input.dt_seconds = dt;
        input.speed_mps = speed_mps;
        input.next_interrupt_m = cruise ? std::numeric_limits<float>::infinity() : 0.0f;
        satnav::AudioPulseContext pulse{};
        pulse.wave = &wave;
        pulse.pulse_length_m = line.audio_pulse_length_m;
        pulse.falloff_distance_m = line.audio_falloff_distance_m;
        pulse.intensity = line.audio_intensity;
        pulse.glow_intensity = line.audio_glow_intensity;
        pulse.lift_intensity = line.audio_lift_intensity;
        pulse.pattern_intensity = line.audio_cruise_pattern_intensity;
        controller.process(segments, input, line.anti_fatigue, first, line.arrow_interval_m,
                           line.audio_reactive && line.audio_intensity > 0 ? &pulse : nullptr);
        return hud::build_gpu_driving_line_frame(segments, wave, line);
    }
};

Preview app;

LRESULT CALLBACK window_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_SIZE:
        app.minimized = wp == SIZE_MINIMIZED;
        if (!app.minimized) {
            app.width = LOWORD(lp);
            app.height = HIWORD(lp);
            app.resized = true;
        }
        return 0;
    case WM_KEYDOWN:
        if (lp & (1u << 30)) return 0;
        switch (wp) {
        case VK_ESCAPE: DestroyWindow(hwnd); break;
        case VK_SPACE: app.paused = !app.paused; break;
        case 'C': app.cruise = !app.cruise; break;
        case 'A': app.audio = !app.audio; if (!app.audio) app.wave.reset(); break;
        case 'R': app.reset(); break;
        case '0': app.selected = -1; app.controller.reset(); break;
        case VK_RIGHT:
            app.selected = (app.selected + 1) % static_cast<int>(modes.size());
            app.controller.reset();
            break;
        case VK_LEFT:
            app.selected = app.selected <= 0 ? static_cast<int>(modes.size()) - 1 : app.selected - 1;
            app.controller.reset();
            break;
        }
        return 0;
    case WM_DESTROY: app.quit = true; PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

// The road and driving-line camera share a perspective; the preview applies
// a fixed display exposure to the game's linear HDR luminance.
// 路面与引导线共享透视相机；预览对游戏线性 HDR 亮度应用固定显示曝光。
hud::CameraSnapshot camera_for(float aspect) {
    hud::CameraSnapshot camera{};
    camera.valid = true;
    camera.position = {0, 2.8f, 4.0f};
    camera.rotation = hud::quat_from_euler_yxz(0, -0.10f, 0);
    camera.projection = hud::make_perspective_rh_zo(0.95f, aspect, 0.2f, 450.0f);
    return camera;
}

void draw_road(const hud::CameraSnapshot& camera, float width, float height) {
    auto* draw = ImGui::GetBackgroundDrawList();
    const auto matrix = hud::mat4_mul(camera.projection, hud::make_view_matrix(camera.position, camera.rotation));
    auto point = [&](float x, float z) {
        const auto clip = hud::mat4_mul_vec(matrix, {x, 0, z, 1});
        return ImVec2{(clip.x / clip.w * 0.5f + 0.5f) * width,
                      (0.5f - clip.y / clip.w * 0.5f) * height};
    };
    auto strip = [&](float left, float right, float near_z, float far_z, ImU32 color) {
        draw->AddQuadFilled(point(left, near_z), point(right, near_z),
                            point(right, far_z), point(left, far_z), color);
    };
    const float far_z = -400.0f;
    const float ground_y = point(0, far_z).y;
    draw->AddRectFilled({0, 0}, {width, ground_y}, IM_COL32(12, 21, 35, 255));
    draw->AddRectFilled({0, ground_y}, {width, height}, IM_COL32(19, 28, 25, 255));
    strip(-5.5f, 5.5f, 2.5f, far_z, IM_COL32(39, 43, 48, 255));
    strip(-5.5f, -5.4f, 2.5f, far_z, IM_COL32(140, 145, 145, 255));
    strip(5.4f, 5.5f, 2.5f, far_z, IM_COL32(140, 145, 145, 255));
    for (float d = static_cast<float>(std::fmod(-app.travel_m, 12.0)); d < 390; d += 12) {
        const float near_z = std::min(2.5f, -d);
        const float end_z = -d - 4.0f;
        if (end_z >= near_z) continue;
        strip(-1.85f, -1.75f, near_z, end_z, IM_COL32(155, 156, 150, 255));
        strip(1.75f, 1.85f, near_z, end_z, IM_COL32(155, 156, 150, 255));
    }
}

void draw_status(const hud::DrivingLineFrame& frame) {
    auto* draw = ImGui::GetForegroundDrawList();
    const auto& ctl = app.controller;
    std::string status = app.selected < 0 ? "AUTO / " : "LOCKED / ";
    status += ctl.is_switching() ? std::string(mode_name(ctl.switch_from_mode())) + " -> " +
        mode_name(ctl.switch_to_mode()) + "  " + std::to_string(int(ctl.switch_fraction() * 100)) + "%"
        : mode_name(app.selected < 0 ? ctl.active_mode() : modes[app.selected]);
    status += ctl.cruise_active() ? "   |   CRUISING" : "   |   NORMAL / ENTRY";
    if (app.paused) status += "   |   PAUSED";
    draw->AddRectFilled({12, 12}, {660, 90}, IM_COL32(8, 12, 19, 235), 5);
    draw->AddText({24, 22}, IM_COL32(105, 220, 255, 255), status.c_str());
    const auto audio = std::string("Simulated bass: ") + (frame.audio_reactive ? "ON" : "OFF") +
        "   |   Active waves: " + std::to_string(frame.wave_spot_count) + "   |   90 km/h";
    draw->AddText({24, 42}, IM_COL32_WHITE, audio.c_str());
    draw->AddText({24, 64}, IM_COL32(175, 185, 200, 255),
        "Left/Right: mode   0: auto   C: cruise   A: bass   Space: pause   R: reset");
}

// Compare a readback before and after the actual world shader in smoke mode.
std::uint64_t framebuffer_hash(ID3D11Device* device, ID3D11DeviceContext* ctx, IDXGISwapChain* chain) {
    ComPtr<ID3D11Texture2D> back, copy;
    if (FAILED(chain->GetBuffer(0, IID_PPV_ARGS(&back)))) return 0;
    D3D11_TEXTURE2D_DESC desc{};
    back->GetDesc(&desc);
    desc.Usage = D3D11_USAGE_STAGING;
    desc.BindFlags = desc.MiscFlags = 0;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    if (FAILED(device->CreateTexture2D(&desc, nullptr, &copy))) return 0;
    ctx->CopyResource(copy.Get(), back.Get());
    D3D11_MAPPED_SUBRESOURCE map{};
    if (FAILED(ctx->Map(copy.Get(), 0, D3D11_MAP_READ, 0, &map))) return 0;
    std::uint64_t hash = 14695981039346656037ull;
    for (UINT y = 0; y < desc.Height; ++y) {
        const auto* row = static_cast<const unsigned char*>(map.pData) + y * map.RowPitch;
        for (UINT x = 0; x < desc.Width * 4; ++x) hash = (hash ^ row[x]) * 1099511628211ull;
    }
    ctx->Unmap(copy.Get(), 0);
    return hash;
}
} // namespace

int main(int argc, char** argv) {
    std::filesystem::path config_path = SATNAV_PREVIEW_CONFIG;
    bool smoke = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (arg == "--smoke") smoke = true;
        else { std::cerr << "Usage: driving_line_preview [--config path] [--smoke]\n"; return 1; }
    }
    if (!std::filesystem::is_regular_file(config_path)) {
        std::cerr << "Missing config: " << config_path << '\n';
        return 1;
    }
    auto reload = [&] {
        std::string report;
        app.config = hud::load_hud_config(config_path, &report).driving_line;
        std::cout << config_path << ": " << report << '\n';
    };
    reload();
    auto mtime = std::filesystem::last_write_time(config_path);
    auto last_check = GetTickCount64();

    WNDCLASSW wc{};
    wc.lpfnWndProc = window_proc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = L"ETS2DrivingLinePreview";
    RegisterClassW(&wc);
    RECT rect{0, 0, 1280, 720};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowW(wc.lpszClassName, L"ETS2 Driving Line | Cruise Transform Preview",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left,
        rect.bottom - rect.top, nullptr, nullptr, wc.hInstance, nullptr);
    if (!hwnd) return 1;

    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Width = app.width;
    sd.BufferDesc.Height = app.height;
    sd.BufferDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    ComPtr<ID3D11Device> device;
    ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<IDXGISwapChain> chain;
    constexpr D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
    if (FAILED(D3D11CreateDeviceAndSwapChain(nullptr, smoke ? D3D_DRIVER_TYPE_WARP : D3D_DRIVER_TYPE_HARDWARE,
        nullptr, 0, &level, 1, D3D11_SDK_VERSION, &sd, &chain, &device, nullptr, &ctx))) return 1;

    ComPtr<ID3D11RenderTargetView> target;
    ComPtr<ID3D11DepthStencilView> depth;
    auto rebuild = [&] {
        ComPtr<ID3D11Texture2D> back, depth_texture;
        D3D11_TEXTURE2D_DESC desc{};
        desc.Width = app.width;
        desc.Height = app.height;
        desc.MipLevels = desc.ArraySize = desc.SampleDesc.Count = 1;
        desc.Format = DXGI_FORMAT_D32_FLOAT;
        desc.BindFlags = D3D11_BIND_DEPTH_STENCIL;
        return SUCCEEDED(chain->GetBuffer(0, IID_PPV_ARGS(&back))) &&
               SUCCEEDED(device->CreateRenderTargetView(back.Get(), nullptr, &target)) &&
               SUCCEEDED(device->CreateTexture2D(&desc, nullptr, &depth_texture)) &&
               SUCCEEDED(device->CreateDepthStencilView(depth_texture.Get(), nullptr, &depth));
    };
    if (!rebuild()) return 1;
    app.resized = false;
    D3D11_BUFFER_DESC cb_desc{};
    cb_desc.ByteWidth = 32 * sizeof(float);
    cb_desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    ComPtr<ID3D11Buffer> native_projection;
    if (FAILED(device->CreateBuffer(&cb_desc, nullptr, &native_projection))) return 1;
    hud::Dx11DrivingLineRenderer renderer;
    std::string error;
    if (!renderer.init(device.Get(), ctx.Get(), &error)) { std::cerr << error << '\n'; return 1; }
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().IniFilename = nullptr;
    if (!ImGui_ImplDX11_Init(device.Get(), ctx.Get())) return 1;
    if (!smoke) ShowWindow(hwnd, SW_SHOWDEFAULT);

    auto last_frame = std::chrono::steady_clock::now();
    int result = 0;
    int smoke_mode = 0;
    while (!app.quit) {
        MSG msg{};
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        if (app.quit) break;
        const auto now = std::chrono::steady_clock::now();
        const float dt = std::clamp(std::chrono::duration<float>(now - last_frame).count(), 0.0f, 0.1f);
        last_frame = now;
        if (app.minimized) { Sleep(20); continue; }
        if (GetTickCount64() - last_check >= 500) {
            last_check = GetTickCount64();
            std::error_code ec;
            const auto changed = std::filesystem::last_write_time(config_path, ec);
            if (!ec && changed != mtime) { reload(); mtime = changed; }
        }
        if (app.resized) {
            app.resized = false;
            ctx->OMSetRenderTargets(0, nullptr, nullptr);
            target.Reset();
            depth.Reset();
            if (FAILED(chain->ResizeBuffers(0, app.width, app.height, DXGI_FORMAT_UNKNOWN, 0)) ||
                !rebuild()) { result = 1; break; }
        }

        hud::DrivingLineFrame frame;
        if (smoke) {
            app.selected = smoke_mode;
            app.reset();
            const auto& ct = app.config.anti_fatigue.cruise_transform;
            const float duration = ct.enter_delay_s + horizon_m / ct.wave_speed_mps + ct.transition_s + 1.0f;
            for (float t = 0; t < duration; t += 1.0f / 30.0f) frame = app.advance(1.0f / 30.0f);
            if (!app.controller.cruise_active() || app.controller.active_mode() != modes[smoke_mode] ||
                (app.config.audio_reactive && frame.wave_spot_count == 0)) { result = 1; break; }
        } else {
            frame = app.advance(app.paused ? 0.0f : dt);
        }

        const auto camera = camera_for(float(app.width) / app.height);
        // Native shader expects row-major model-to-view and model-to-clip;
        // identity model-to-view and reversed-Z projection are sufficient here.
        // 原生着色器使用行主序的模型视图及裁剪矩阵，这里使用单位矩阵与反转 Z 投影。
        const float native[32]{
            1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1,
            camera.projection.m[0],0,0,0, 0,camera.projection.m[5],0,0,
            0,0,0,0.2f, 0,0,-1,0
        };
        ctx->UpdateSubresource(native_projection.Get(), 0, nullptr, native, 0, 0);
        auto* rtv = target.Get();
        ctx->OMSetRenderTargets(1, &rtv, depth.Get());
        const float clear[4]{0.03f, 0.04f, 0.06f, 1};
        ctx->ClearRenderTargetView(rtv, clear);
        ctx->ClearDepthStencilView(depth.Get(), D3D11_CLEAR_DEPTH, 0.0f, 0);
        auto& io = ImGui::GetIO();
        io.DisplaySize = {float(app.width), float(app.height)};
        io.DeltaTime = std::max(dt, 0.001f);
        ImGui_ImplDX11_NewFrame();
        ImGui::NewFrame();
        draw_road(camera, io.DisplaySize.x, io.DisplaySize.y);
        draw_status(frame);
        ImGui::Render();
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());

        auto* native_cb = native_projection.Get();
        ctx->VSSetConstantBuffers(0, 1, &native_cb);
        const D3D11_VIEWPORT vp{0, 0, float(app.width), float(app.height), 0, 1};
        ctx->RSSetViewports(1, &vp);
        const auto before = smoke ? framebuffer_hash(device.Get(), ctx.Get(), chain.Get()) : 0;
        frame.world_luminance *= preview_exposure;
        if (!frame.instances.empty() && !renderer.render_world(frame, camera)) { result = 1; break; }
        if (smoke) {
            const auto after = framebuffer_hash(device.Get(), ctx.Get(), chain.Get());
            if (!before || !after || before == after) {
                std::cerr << "No rendered pixels in " << mode_names[smoke_mode] << '\n';
                result = 1;
                break;
            }
            std::cout << mode_names[smoke_mode] << ": " << frame.instances.size()
                      << " instances, " << frame.wave_spot_count << " bass waves\n";
            if (++smoke_mode == static_cast<int>(modes.size())) break;
        } else if (FAILED(chain->Present(1, 0))) { result = 1; break; }
    }
    ImGui_ImplDX11_Shutdown();
    ImGui::DestroyContext();
    renderer.shutdown();
    if (IsWindow(hwnd)) DestroyWindow(hwnd);
    return result;
}
