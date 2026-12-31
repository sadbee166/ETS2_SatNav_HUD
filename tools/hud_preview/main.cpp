#include <windows.h>
#include <d3d11.h>
#include <dxgi.h>
#include <wrl/client.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <string>
#include <vector>

#include "hud/dx11_windscreen_renderer.hpp"
#include "hud/minimap.hpp"
#include "hud/hud_config.hpp"
#include "hud/hud_model.hpp"
#include "hud/media_session.hpp"
#include "hud/windscreen_math.hpp"

namespace {

constexpr UINT kDefaultWidth = 1280;
constexpr UINT kDefaultHeight = 720;

struct PreviewApp {
    UINT width = kDefaultWidth;
    UINT height = kDefaultHeight;
    bool resized = false;
    bool dragging = false;
    POINT last_mouse{};
    float head_yaw_rad = 0.0f;
    float head_pitch_rad = 0.0f;
    int scenario = 0; // 0=auto-cycle, 1..4=locked scenario
    bool quit = false;
    hud::HudConfig hud_config{};
    std::filesystem::path config_path;
    bool use_config = false;
    std::filesystem::file_time_type config_mtime{};
    bool has_config_mtime = false;
    ULONGLONG last_config_check = 0;
};

PreviewApp g_app;

void refresh_preview_config_mtime() {
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(g_app.config_path, ec);
    if (!ec) {
        g_app.config_mtime = mtime;
        g_app.has_config_mtime = true;
    } else {
        g_app.has_config_mtime = false;
    }
}

void save_preview_config_if_enabled() {
    if (!g_app.use_config) return;
    if (hud::save_hud_config(g_app.config_path, g_app.hud_config)) {
        refresh_preview_config_mtime();
    }
}

LRESULT CALLBACK wnd_proc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_SIZE:
        if (wp != SIZE_MINIMIZED) {
            g_app.width = LOWORD(lp);
            g_app.height = HIWORD(lp);
            g_app.resized = true;
        }
        return 0;
    case WM_LBUTTONDOWN:
        g_app.dragging = true;
        g_app.last_mouse = {static_cast<LONG>(static_cast<short>(LOWORD(lp))),
                            static_cast<LONG>(static_cast<short>(HIWORD(lp)))};
        SetCapture(hwnd);
        return 0;
    case WM_LBUTTONUP:
        g_app.dragging = false;
        ReleaseCapture();
        return 0;
    case WM_MOUSEMOVE:
        if (g_app.dragging) {
            const POINT cur{static_cast<LONG>(static_cast<short>(LOWORD(lp))),
                            static_cast<LONG>(static_cast<short>(HIWORD(lp)))};
            g_app.head_yaw_rad = std::clamp(g_app.head_yaw_rad - (cur.x - g_app.last_mouse.x) * 0.004f, -0.75f, 0.75f);
            g_app.head_pitch_rad = std::clamp(g_app.head_pitch_rad - (cur.y - g_app.last_mouse.y) * 0.004f, -0.45f, 0.45f);
            g_app.last_mouse = cur;
        }
        return 0;
    case WM_KEYDOWN: {
        const bool ctrl = GetKeyState(VK_CONTROL) < 0;
        const bool alt = GetKeyState(VK_MENU) < 0;
        if (ctrl && alt) {
            bool changed = false;
            if (wp == VK_LEFT) { g_app.hud_config.offset_x_m -= 0.01f; changed = true; }
            else if (wp == VK_RIGHT) { g_app.hud_config.offset_x_m += 0.01f; changed = true; }
            else if (wp == VK_UP) { g_app.hud_config.offset_y_m += 0.01f; changed = true; }
            else if (wp == VK_DOWN) { g_app.hud_config.offset_y_m -= 0.01f; changed = true; }
            else if (wp == VK_PRIOR) { g_app.hud_config.distance_m += 0.02f; changed = true; }
            else if (wp == VK_NEXT) { g_app.hud_config.distance_m -= 0.02f; changed = true; }
            else if (wp == VK_OEM_PLUS || wp == VK_ADD) { g_app.hud_config.scale += 0.05f; changed = true; }
            else if (wp == VK_OEM_MINUS || wp == VK_SUBTRACT) { g_app.hud_config.scale -= 0.05f; changed = true; }
            else if (wp == '0' || wp == VK_NUMPAD0) {
                const bool keep_enabled = g_app.hud_config.enabled;
                const auto keep_palette = g_app.hud_config.palette;
                const auto keep_visibility = g_app.hud_config.visibility;
                g_app.hud_config = hud::HudConfig{};
                g_app.hud_config.enabled = keep_enabled;
                g_app.hud_config.palette = keep_palette;
                g_app.hud_config.visibility = keep_visibility;
                changed = true;
            }
            if (changed) {
                hud::clamp_hud_config(g_app.hud_config);
                save_preview_config_if_enabled();
                return 0;
            }
        }
        if (wp == VK_ESCAPE) { g_app.quit = true; PostQuitMessage(0); }
        else if (wp == '0') g_app.scenario = 0;
        else if (wp == '1') g_app.scenario = 1;
        else if (wp == '2') g_app.scenario = 2;
        else if (wp == '3') g_app.scenario = 3;
        else if (wp == '4') g_app.scenario = 4;
        else if (wp == 'R') { g_app.head_yaw_rad = 0.0f; g_app.head_pitch_rad = 0.0f; }
        return 0;
    }
    case WM_DESTROY:
        g_app.quit = true;
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(hwnd, msg, wp, lp);
    }
}

hud::TelemetrySnapshot make_simulated_telemetry(double t_sec, int forced_scenario) {
    hud::TelemetrySnapshot s{};
    s.electric_enabled = true;
    s.engine_enabled = true;
    s.rpm_limit = 2400.0f;
    s.retarder_steps = 5;
    s.navigation_distance_m = 142300.0f;
    s.navigation_time_s = 6480.0f;
    s.speed_limit_mps = 80.0f / 3.6f;

    const int mode = forced_scenario > 0
        ? forced_scenario
        : (1 + (static_cast<int>(t_sec / 5.0) % 4));
    const float phase = static_cast<float>(std::fmod(t_sec, 5.0) / 5.0);

    if (mode == 1) {
        // Hard acceleration through gears into shift lights
        s.speed_mps = (52.0f + 46.0f * phase) / 3.6f;
        s.displayed_gear = 8 + static_cast<int>(phase * 3.0f);
        s.engine_rpm = 1350.0f + 1020.0f * std::fmod(phase * 2.2f + 0.35f, 1.0f);
        s.throttle = 0.94f;
        s.heading_deg = 12.0f + 15.0f * std::sin(static_cast<float>(t_sec) * 0.4f);
        s.pitch_rad = 0.045f;
        s.roll_rad = -0.025f;
        s.local_velocity_mps = {0.4f, 0.2f, -s.speed_mps};
        s.local_acceleration_mps2 = {1.1f, 0.0f, -4.8f};
    } else if (mode == 2) {
        // Highway cruise slightly above speed limit with cruise bug & blinker
        s.speed_mps = (86.0f + 4.0f * std::sin(static_cast<float>(t_sec))) / 3.6f;
        s.cruise_control_mps = 85.0f / 3.6f;
        s.displayed_gear = 12;
        s.engine_rpm = 1480.0f;
        s.throttle = 0.42f;
        s.heading_deg = 356.0f + 8.0f * std::sin(static_cast<float>(t_sec) * 0.5f);
        s.pitch_rad = 0.02f * std::sin(static_cast<float>(t_sec));
        s.roll_rad = 0.03f * std::cos(static_cast<float>(t_sec));
        s.local_velocity_mps = {0.2f, 0.0f, -s.speed_mps};
        s.local_acceleration_mps2 = {0.9f, 0.0f, -0.3f};
        s.blinker_left = std::fmod(t_sec, 0.8) < 0.4;
        s.high_beam = true;
    } else if (mode == 3) {
        // Mountain descent: banking, pitch, G-load, retarder + engine brake
        s.speed_mps = 68.0f / 3.6f;
        s.displayed_gear = 9;
        s.engine_rpm = 2060.0f;
        s.brake = 0.52f;
        s.retarder_level = 3;
        s.motor_brake = true;
        s.heading_deg = 245.0f + 22.0f * std::sin(static_cast<float>(t_sec) * 0.6f);
        s.pitch_rad = -0.095f;
        s.roll_rad = 0.14f * std::sin(static_cast<float>(t_sec) * 0.8f);
        s.local_velocity_mps = {1.8f, -1.6f, -s.speed_mps};
        s.local_acceleration_mps2 = {5.8f, 0.0f, 5.2f};
        s.navigation_distance_m = 840.0f;
        s.navigation_time_s = 720.0f;
    } else {
        // Redline & warning annunciators check
        s.speed_mps = 92.0f / 3.6f;
        s.displayed_gear = 11;
        s.engine_rpm = 2320.0f;
        s.throttle = 1.0f;
        s.heading_deg = 88.0f;
        s.pitch_rad = 0.06f;
        s.roll_rad = -0.07f;
        s.local_velocity_mps = {-1.1f, 0.5f, -s.speed_mps};
        s.local_acceleration_mps2 = {-4.4f, 0.0f, -6.2f};
        s.air_pressure_warning = true;
        s.fuel_warning = true;
        s.blinker_right = true;
    }
    return s;
}

hud::CameraSnapshot make_simulated_camera(const hud::TelemetrySnapshot& t, UINT w, UINT h) {
    hud::CameraSnapshot cam{};
    cam.valid = true;
    cam.fov_deg = 52.0f;
    const float aspect = static_cast<float>(w) / static_cast<float>(std::max<UINT>(1, h));
    cam.position = {
        t.cabin_position.x + t.head_position.x,
        t.cabin_position.y + t.head_position.y,
        t.cabin_position.z + t.head_position.z
    };
    cam.rotation = hud::quat_from_euler_yxz(g_app.head_yaw_rad, g_app.head_pitch_rad, 0.0f);
    cam.projection = hud::make_perspective_rh_zo(cam.fov_deg * std::numbers::pi_v<float> / 180.0f,
                                                 aspect, 0.05f, 500.0f);
    cam.truck_position = {0.0f, 0.0f, 0.0f};
    cam.truck_rotation = {1.0f, 0.0f, 0.0f, 0.0f};
    return cam;
}

bool save_backbuffer_bmp(ID3D11Device* device, ID3D11DeviceContext* context,
                         ID3D11Texture2D* backbuffer, const std::string& path) {
    D3D11_TEXTURE2D_DESC desc{};
    backbuffer->GetDesc(&desc);

    D3D11_TEXTURE2D_DESC staging_desc = desc;
    staging_desc.Usage = D3D11_USAGE_STAGING;
    staging_desc.BindFlags = 0;
    staging_desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    staging_desc.MiscFlags = 0;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> staging;
    if (FAILED(device->CreateTexture2D(&staging_desc, nullptr, &staging))) return false;
    context->CopyResource(staging.Get(), backbuffer);

    D3D11_MAPPED_SUBRESOURCE map{};
    if (FAILED(context->Map(staging.Get(), 0, D3D11_MAP_READ, 0, &map))) return false;

    const std::uint32_t w = desc.Width;
    const std::uint32_t h = desc.Height;
    const std::uint32_t row_bytes = w * 3;
    const std::uint32_t pad = (4 - (row_bytes % 4)) % 4;
    const std::uint32_t img_size = (row_bytes + pad) * h;

    std::ofstream out(path, std::ios::binary);
    if (!out) {
        context->Unmap(staging.Get(), 0);
        return false;
    }

    const std::uint8_t file_hdr[14] = {
        'B', 'M',
        static_cast<std::uint8_t>((54 + img_size) & 0xFF),
        static_cast<std::uint8_t>(((54 + img_size) >> 8) & 0xFF),
        static_cast<std::uint8_t>(((54 + img_size) >> 16) & 0xFF),
        static_cast<std::uint8_t>(((54 + img_size) >> 24) & 0xFF),
        0, 0, 0, 0, 54, 0, 0, 0
    };
    std::uint8_t info_hdr[40]{};
    info_hdr[0] = 40;
    std::memcpy(info_hdr + 4, &w, 4);
    std::memcpy(info_hdr + 8, &h, 4);
    info_hdr[12] = 1;
    info_hdr[14] = 24;
    std::memcpy(info_hdr + 20, &img_size, 4);

    out.write(reinterpret_cast<const char*>(file_hdr), 14);
    out.write(reinterpret_cast<const char*>(info_hdr), 40);

    std::vector<std::uint8_t> row(row_bytes + pad, 0);
    const auto* src = static_cast<const std::uint8_t*>(map.pData);
    const bool is_bgra = (desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM || desc.Format == DXGI_FORMAT_B8G8R8A8_UNORM_SRGB);

    for (std::uint32_t y = 0; y < h; ++y) {
        const std::uint8_t* line = src + (h - 1 - y) * map.RowPitch;
        for (std::uint32_t x = 0; x < w; ++x) {
            if (is_bgra) {
                row[x * 3 + 0] = line[x * 4 + 0];
                row[x * 3 + 1] = line[x * 4 + 1];
                row[x * 3 + 2] = line[x * 4 + 2];
            } else {
                row[x * 3 + 0] = line[x * 4 + 2];
                row[x * 3 + 1] = line[x * 4 + 1];
                row[x * 3 + 2] = line[x * 4 + 0];
            }
        }
        out.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size()));
    }
    context->Unmap(staging.Get(), 0);
    return out.good();
}

} // namespace

int main(int argc, char** argv) {
    std::string screenshot_path;
    int cli_scenario = 0;
    float cli_yaw_deg = 0.0f;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--screenshot" && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else if (std::string(argv[i]) == "--scenario" && i + 1 < argc) {
            cli_scenario = std::atoi(argv[++i]);
        } else if (std::string(argv[i]) == "--yaw" && i + 1 < argc) {
            cli_yaw_deg = static_cast<float>(std::atof(argv[++i]));
        } else if (std::string(argv[i]) == "--config" && i + 1 < argc) {
            g_app.config_path = argv[++i];
            g_app.use_config = true;
        }
    }
    if (g_app.use_config) {
        std::string report;
        g_app.hud_config = hud::load_hud_config(g_app.config_path, &report);
        std::cout << report << "\n";
        refresh_preview_config_mtime();
    } else {
        g_app.hud_config.scale = 2.0f;
        g_app.hud_config.offset_x_m = 0.0f;
        g_app.hud_config.offset_y_m = -0.01f;
        g_app.hud_config.distance_m = 0.82f;
        g_app.hud_config.pitch_deg = -5.73f;
        g_app.hud_config.yaw_deg = 0.0f;
        g_app.hud_config.opacity = 0.96f;
    }
    g_app.scenario = cli_scenario;
    g_app.head_yaw_rad = cli_yaw_deg * std::numbers::pi_v<float> / 180.0f;

    WNDCLASSEXW wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_CLASSDC;
    wc.lpfnWndProc = wnd_proc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = L"ETS2HudPreviewClass";
    RegisterClassExW(&wc);

    RECT rc{0, 0, static_cast<LONG>(kDefaultWidth), static_cast<LONG>(kDefaultHeight)};
    AdjustWindowRect(&rc, WS_OVERLAPPEDWINDOW, FALSE);
    HWND hwnd = CreateWindowW(wc.lpszClassName,
                              L"ETS2 Aircraft-Racing Windscreen HUD Preview (Drag: Head-Look | 1-4: Scenarios | 0: Auto | R: Reset)",
                              WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                              rc.right - rc.left, rc.bottom - rc.top,
                              nullptr, nullptr, wc.hInstance, nullptr);
    if (!hwnd) return 1;
    if (screenshot_path.empty()) ShowWindow(hwnd, SW_SHOWDEFAULT);

    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Width = kDefaultWidth;
    sd.BufferDesc.Height = kDefaultHeight;
    sd.BufferDesc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_DISCARD;

    Microsoft::WRL::ComPtr<ID3D11Device> device;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context;
    Microsoft::WRL::ComPtr<IDXGISwapChain> swap_chain;
    D3D_FEATURE_LEVEL fl = D3D_FEATURE_LEVEL_11_0;
    if (FAILED(D3D11CreateDeviceAndSwapChain(
            nullptr, D3D_DRIVER_TYPE_HARDWARE, nullptr, 0,
            &fl, 1, D3D11_SDK_VERSION, &sd, &swap_chain, &device, nullptr, &context))) {
        std::cerr << "Failed to create DX11 device/swapchain.\n";
        return 1;
    }

    Microsoft::WRL::ComPtr<ID3D11RenderTargetView> rtv;
    auto rebuild_rtv = [&]() {
        rtv.Reset();
        Microsoft::WRL::ComPtr<ID3D11Texture2D> bb;
        if (SUCCEEDED(swap_chain->GetBuffer(0, __uuidof(ID3D11Texture2D),
                                            reinterpret_cast<void**>(bb.GetAddressOf())))) {
            device->CreateRenderTargetView(bb.Get(), nullptr, &rtv);
        }
    };
    rebuild_rtv();

    hud::Dx11WindscreenRenderer renderer;
    std::string err;
    if (!renderer.init(device.Get(), context.Get(), &err)) {
        std::cerr << "Renderer init failed: " << err << "\n";
        return 1;
    }

    const auto start = std::chrono::steady_clock::now();
    int frame_count = 0;
    hud::WindscreenProjector projector;
    hud::MediaSessionMonitor media_monitor;
    media_monitor.start();

    // Sample track used in preview when no Windows media session is active.
    hud::MediaSnapshot sample_media{};
    sample_media.has_session = true;
    sample_media.status = hud::MediaPlaybackStatus::playing;
    sample_media.title = "Nightcall — 午夜公路";
    sample_media.artist = "Kavinsky";
    sample_media.album = "OutRun (2013)";
    sample_media.source_app = "Spotify";
    sample_media.duration_s = 258.0;
    sample_media.position_s = 84.0;
    sample_media.timeline_updated_steady_s = hud::MediaSessionMonitor::steady_now_s();
    sample_media.playback_rate = 1.0;
    sample_media.art_generation = 1;
    {
        auto art = std::make_shared<hud::MediaArtwork>();
        art->width = 128;
        art->height = 128;
        art->rgba.resize(128u * 128u * 4u);
        for (std::uint32_t y = 0; y < 128; ++y) {
            for (std::uint32_t x = 0; x < 128; ++x) {
                const float u = static_cast<float>(x) / 127.0f;
                const float v = static_cast<float>(y) / 127.0f;
                const float dx = u - 0.5f;
                const float dy = v - 0.42f;
                const float dist = std::sqrt(dx * dx + dy * dy);
                const bool sun = dist < 0.28f;
                const std::size_t idx = (static_cast<std::size_t>(y) * 128u + x) * 4u;
                art->rgba[idx + 0] = static_cast<std::uint8_t>(sun ? 255 : (24 + 90 * (1.0f - v)));
                art->rgba[idx + 1] = static_cast<std::uint8_t>(sun ? (190 - 110 * v) : (20 + 60 * u));
                art->rgba[idx + 2] = static_cast<std::uint8_t>(sun ? 85 : (70 + 130 * (1.0f - v)));
                art->rgba[idx + 3] = 255;
            }
        }
        sample_media.artwork = std::move(art);
    }

    while (!g_app.quit) {
        MSG msg{};
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }

        if (g_app.use_config) {
            const ULONGLONG now = GetTickCount64();
            if (now - g_app.last_config_check >= 500) {
                g_app.last_config_check = now;
                std::error_code ec;
                const auto mtime = std::filesystem::last_write_time(g_app.config_path, ec);
                if (!ec && (!g_app.has_config_mtime || mtime != g_app.config_mtime)) {
                    std::string report;
                    g_app.hud_config = hud::load_hud_config(g_app.config_path, &report);
                    refresh_preview_config_mtime();
                    std::cout << "reloaded: " << report << "\n";
                }
            }
        }

        if (g_app.resized && g_app.width > 0 && g_app.height > 0) {
            g_app.resized = false;
            renderer.on_before_resize();
            rtv.Reset();
            swap_chain->ResizeBuffers(0, g_app.width, g_app.height, DXGI_FORMAT_UNKNOWN, 0);
            rebuild_rtv();
        }

        const double t_sec = screenshot_path.empty()
            ? std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()
            : 2.25;

        const auto mount = g_app.hud_config.to_mount();
        const auto telemetry = make_simulated_telemetry(t_sec, g_app.scenario > 0 ? g_app.scenario : (screenshot_path.empty() ? 0 : 3));
        const auto camera = make_simulated_camera(telemetry, g_app.width, g_app.height);
        auto frame = hud::build_hud_state(telemetry, t_sec);
        frame.visibility = g_app.hud_config.visibility;
        static const auto junction = [] {
            auto view = std::make_shared<hud::MapView>();
            view->roads = {{{0, 40}, {0, -100}}, {{-9, 40}, {-9, -100}},
                           {{-100, -60}, {100, -60}}, {{-70, -60}, {-70, 40}},
                           {{63, -100}, {63, 40}}, {{-9, 18}, {-70, 18}}};
            view->route = {{{0, 0}, {0, -45}}, {{0, -45}, {4, -55}},
                           {{4, -55}, {14, -60}}, {{14, -60}, {100, -60}}};
            return view;
        }();
        frame.minimap = junction;
        const auto quad = projector.project(telemetry, camera, mount);
        const double now_media_s = hud::MediaSessionMonitor::steady_now_s();
        hud::MediaSnapshot live_media = media_monitor.snapshot();
        const hud::MediaSnapshot& active_media = live_media.has_session ? live_media : sample_media;
        const auto media_state = hud::build_media_panel_state(
            active_media, g_app.hud_config.media, now_media_s, frame.dynamics.brightness);
        hud::ProjectedQuad media_quad{};
        hud::MediaWingRenderInput media_wing{};
        const hud::MediaWingRenderInput* media_wing_ptr = nullptr;
        if (media_state.visible) {
            const auto media_mount = g_app.hud_config.to_media_mount();
            media_quad = projector.project(telemetry, camera, media_mount);
            if (media_quad.visible) {
                media_wing.state = &media_state;
                media_wing.cpu_quad = &media_quad;
                media_wing.opacity = g_app.hud_config.media.opacity;
                media_wing_ptr = &media_wing;
            }
        }

        // Dark twilight cabin-windscreen backdrop
        const float bg[4] = {0.045f, 0.062f, 0.090f, 1.0f};
        ID3D11RenderTargetView* target = rtv.Get();
        context->OMSetRenderTargets(1, &target, nullptr);
        context->ClearRenderTargetView(target, bg);

        if (g_app.hud_config.enabled && frame.active && quad.visible &&
            !renderer.render_to_swapchain(swap_chain.Get(), frame, quad, mount.opacity, &err,
                                          nullptr, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709,
                                          g_app.hud_config.palette, media_wing_ptr)) {
            std::cerr << "Renderer draw failed: " << err << "\n";
            media_monitor.stop();
            return 1;
        }

        if (!screenshot_path.empty() && frame_count >= 1) {
            Microsoft::WRL::ComPtr<ID3D11Texture2D> bb;
            swap_chain->GetBuffer(0, __uuidof(ID3D11Texture2D), reinterpret_cast<void**>(bb.GetAddressOf()));
            const bool saved = bb && save_backbuffer_bmp(device.Get(), context.Get(), bb.Get(), screenshot_path);
            media_monitor.stop();
            renderer.shutdown();
            DestroyWindow(hwnd);
            return saved ? 0 : 1;
        }

        swap_chain->Present(1, 0);
        ++frame_count;
    }

    media_monitor.stop();
    renderer.shutdown();
    DestroyWindow(hwnd);
    UnregisterClassW(wc.lpszClassName, wc.hInstance);
    return 0;
}
