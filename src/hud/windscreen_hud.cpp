#include "hud/windscreen_hud.hpp"

#include <windows.h>
#include <d3d11.h>
#include <dxgi1_4.h>
#include <MinHook.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <memory>
#include <vector>

#include "hud/dx11_windscreen_renderer.hpp"
#include "hud/dx11_cab_capture.hpp"
#include "hud/dx11_driving_line_renderer.hpp"
#include "hud/hud_model.hpp"
#include "hud/media_session.hpp"
#include "hud/windscreen_math.hpp"

namespace hud {

namespace {

using EndFrameFn = std::uint64_t(__fastcall*)(void*, std::uint64_t, std::uint64_t, std::uint64_t);
using ReleaseBackbufferFn = void(__fastcall*)(void*, std::uint64_t);
using SwapchainPresentFn = std::uint64_t(__fastcall*)(void*, std::uint64_t, std::uint64_t, std::uint64_t);
using SwapchainGetSlotFn = void*(__fastcall*)(void*, int);
using DlssHudOverlayFn = void(__cdecl*)(IDXGISwapChain*, ID3D11RenderTargetView*, DXGI_COLOR_SPACE_TYPE,
                                        const float*, const float*, void*);
using DlssSetHudOverlayFn = void(__cdecl*)(DlssHudOverlayFn, void*);

EndFrameFn g_orig_end_frame = nullptr;
ReleaseBackbufferFn g_orig_release_bb = nullptr;
SwapchainPresentFn g_orig_sc_present = nullptr;

void* g_end_frame_target = nullptr;
void* g_release_bb_target = nullptr;
void* g_sc_present_target = nullptr;
HMODULE g_dlss_module = nullptr;
DlssSetHudOverlayFn g_dlss_set_overlay = nullptr;
std::uint32_t g_sc_host_offset = 0x958;

std::mutex g_state_mutex;
std::mutex g_render_mutex;
std::mutex g_hook_mutex;
std::atomic<bool> g_enabled{false};
std::atomic<bool> g_shutting_down{false};
std::atomic<bool> g_sc_present_hooked{false};
std::atomic<int> g_in_flight{0};
std::atomic<std::uint64_t> g_present_calls{0};
std::atomic<std::uint64_t> g_draw_calls{0};
std::atomic<std::uint64_t> g_dlss_draw_calls{0};
std::atomic<std::uint64_t> g_cab_draw_calls{0};
std::atomic<std::uint64_t> g_dlss_cov_calls{0};
WindscreenHud::LogFn g_logger = nullptr;
ULONGLONG g_last_diag_ms = 0;

void hud_log(const std::string& msg) {
    if (g_logger) g_logger(msg.c_str());
}

TelemetrySnapshot g_telemetry{};
CameraSnapshot g_camera{};
WindscreenMount g_mount{};
HudPalette g_palette{};
HudVisibility g_visibility{};
std::shared_ptr<const DrivingLineFrame> g_driving_line;
MediaPanelConfig g_media_config{};
AudioSpectrumSnapshot g_audio_spectrum{};
float g_hud_scale = 1.0f;
CameraPropsReader g_present_camera_reader;
WindscreenProjector g_projector;
Dx11CabCapture g_native_cab;
Dx11WindscreenRenderer g_renderer;
Dx11DrivingLineRenderer g_world_renderer;
MediaSessionMonitor g_media_monitor;
std::string g_render_error;

ProjectedQuad g_last_quad{};
bool g_has_last_quad = false;
float g_max_djit_x = 0.0f;
float g_max_djit_y = 0.0f;

struct PendingHudDraw {
    IDXGISwapChain* swap_chain = nullptr;
    TelemetrySnapshot telemetry{};
    CameraSnapshot camera{};
    WindscreenMount mount{};
    WindscreenMount media_mount{};
    HudPalette palette{};
    HudFrameState frame{};
    MediaPanelState media_frame{};
    float media_opacity = 0.90f;
    bool draw_hud = false;
    bool has_gpu_cab = false;
    ID3D11ShaderResourceView* gpu_cab_srv = nullptr;
};

// The manual effect runtime is invoked synchronously inside the game's Present.
thread_local const PendingHudDraw* g_pending_draw = nullptr;

const auto g_start_time = std::chrono::steady_clock::now();

double elapsed_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - g_start_time).count();
}

// Wildcard byte pattern scan (-1 = wildcard) over the main executable's .text section.
void* scan_text_unique(const std::vector<int>& pattern) {
    auto* base = reinterpret_cast<const std::uint8_t*>(GetModuleHandleW(nullptr));
    if (!base) return nullptr;
    const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(base);
    if (dos->e_magic != IMAGE_DOS_SIGNATURE) return nullptr;
    const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS*>(base + dos->e_lfanew);
    if (nt->Signature != IMAGE_NT_SIGNATURE) return nullptr;

    const auto* sec = IMAGE_FIRST_SECTION(nt);
    const std::uint8_t* text = nullptr;
    std::size_t text_size = 0;
    for (WORD i = 0; i < nt->FileHeader.NumberOfSections; ++i) {
        if (std::memcmp(sec[i].Name, ".text", 5) == 0) {
            text = base + sec[i].VirtualAddress;
            text_size = sec[i].Misc.VirtualSize;
            break;
        }
    }
    if (!text || text_size < pattern.size()) return nullptr;

    void* match = nullptr;
    const std::size_t limit = text_size - pattern.size();
    for (std::size_t i = 0; i <= limit; ++i) {
        bool ok = true;
        for (std::size_t j = 0; j < pattern.size(); ++j) {
            if (pattern[j] >= 0 && text[i + j] != static_cast<std::uint8_t>(pattern[j])) {
                ok = false;
                break;
            }
        }
        if (ok) {
            if (match) return nullptr; // ambiguous
            match = const_cast<std::uint8_t*>(text + i);
        }
    }
    return match;
}

IDXGISwapChain* extract_swapchain(void* sc_host) {
    if (!sc_host) return nullptr;
    auto** vtable = *reinterpret_cast<void***>(sc_host);
    if (!vtable) return nullptr;
    auto get_slot = reinterpret_cast<SwapchainGetSlotFn>(vtable[0xA0 / sizeof(void*)]);
    if (!get_slot) return nullptr;
    void* slot = get_slot(sc_host, 0);
    if (!slot) return nullptr;
    return *reinterpret_cast<IDXGISwapChain**>(static_cast<std::uint8_t*>(slot) + 0x28);
}

void record_quad_delta(const ProjectedQuad& quad) {
    if (g_has_last_quad && quad.visible) {
        for (std::size_t i = 0; i < 4; ++i) {
            const auto& prev = g_last_quad.clip_vertices[i];
            const auto& curr = quad.clip_vertices[i];
            if (prev.w > 1e-4f && curr.w > 1e-4f) {
                const float dx = std::fabs(curr.x / curr.w - prev.x / prev.w);
                const float dy = std::fabs(curr.y / curr.w - prev.y / prev.w);
                g_max_djit_x = std::max(g_max_djit_x, dx);
                g_max_djit_y = std::max(g_max_djit_y, dy);
            }
        }
    }
    g_last_quad = quad;
    g_has_last_quad = quad.visible;
}

void draw_hud_locked(IDXGISwapChain* swap_chain, const PendingHudDraw& draw,
                     const ProjectedQuad& quad, const ProjectedQuad* media_quad,
                     ID3D11RenderTargetView* ui_coverage_rtv,
                     DXGI_COLOR_SPACE_TYPE color_space) {
    if (g_shutting_down.load(std::memory_order_acquire) || !quad.visible) return;
    record_quad_delta(quad);

    MediaWingRenderInput media_wing{};
    const MediaWingRenderInput* media_wing_ptr = nullptr;
    if (draw.media_frame.visible && media_quad && media_quad->visible) {
        media_wing.state = &draw.media_frame;
        media_wing.cpu_quad = media_quad;
        media_wing.opacity = draw.media_opacity;
        media_wing_ptr = &media_wing;
    }

    std::string error;
    if (g_renderer.render_to_swapchain(swap_chain, draw.frame, quad, draw.mount.opacity, &error,
                                       ui_coverage_rtv, color_space, draw.palette, media_wing_ptr)) {
        g_draw_calls.fetch_add(1, std::memory_order_relaxed);
        g_render_error.clear();
    } else if (g_render_error != error) {
        g_render_error = error;
        hud_log("HUD draw failed: " + error);
    }
}

void draw_hud_gpu_cab_locked(IDXGISwapChain* swap_chain, const PendingHudDraw& draw,
                             ID3D11RenderTargetView* ui_coverage_rtv,
                             DXGI_COLOR_SPACE_TYPE color_space) {
    if (g_shutting_down.load(std::memory_order_acquire) || !draw.gpu_cab_srv) return;

    GpuCabProjectionInput gpu_input{};
    gpu_input.cab_state_srv = draw.gpu_cab_srv;
    gpu_input.mount = draw.mount;
    gpu_input.has_proj_center = draw.camera.valid;
    if (draw.camera.valid) {
        gpu_input.proj_center_x = draw.camera.projection.m[8];
        gpu_input.proj_center_y = draw.camera.projection.m[9];
    }

    MediaWingRenderInput media_wing{};
    const MediaWingRenderInput* media_wing_ptr = nullptr;
    if (draw.media_frame.visible) {
        media_wing.state = &draw.media_frame;
        media_wing.gpu_mount = draw.media_mount;
        media_wing.opacity = draw.media_opacity;
        media_wing_ptr = &media_wing;
    }

    std::string error;
    if (g_renderer.render_to_swapchain_gpu_cab(swap_chain, draw.frame, gpu_input, draw.mount.opacity, &error,
                                               ui_coverage_rtv, color_space, draw.palette, media_wing_ptr)) {
        g_draw_calls.fetch_add(1, std::memory_order_relaxed);
        g_render_error.clear();
    } else if (g_render_error != error) {
        g_render_error = error;
        hud_log("HUD GPU cab draw failed: " + error);
    }
}

bool draw_world_line(ID3D11DeviceContext* context) {
    if (g_shutting_down.load(std::memory_order_acquire)) return false;
    std::shared_ptr<const DrivingLineFrame> frame;
    {
        std::lock_guard lock(g_state_mutex);
        frame = g_driving_line;
    }
    if (!frame || frame->instances.empty()) return false;
    std::lock_guard lock(g_render_mutex);
    if (g_shutting_down.load(std::memory_order_acquire)) return false;
    CameraSnapshot camera{};
    if (!g_present_camera_reader.read(camera) || !camera.valid) return false;
    if (!g_world_renderer.is_initialized()) {
        Microsoft::WRL::ComPtr<ID3D11Device> device;
        context->GetDevice(&device);
        std::string error;
        if (!g_world_renderer.init(device.Get(), context, &error)) {
            hud_log("World driving line initialization failed: " + error);
            return false;
        }
    }
    return g_world_renderer.render_world(*frame, camera);
}

void __cdecl dlss_hud_overlay_callback(IDXGISwapChain* swap_chain,
                                       ID3D11RenderTargetView* ui_coverage_rtv,
                                       DXGI_COLOR_SPACE_TYPE color_space,
                                       const float* cab_view_4x4,
                                       const float* cab_clip_4x4,
                                       void*) {
    g_in_flight.fetch_add(1, std::memory_order_acq_rel);
    if (g_pending_draw && swap_chain) {
        const auto* draw = g_pending_draw;
        g_pending_draw = nullptr;
        g_dlss_draw_calls.fetch_add(1, std::memory_order_relaxed);
        if (ui_coverage_rtv) g_dlss_cov_calls.fetch_add(1, std::memory_order_relaxed);

        std::lock_guard lock(g_render_mutex);
        if (draw->draw_hud) {
            if (cab_view_4x4 && cab_clip_4x4) {
                const ProjectedQuad quad = g_projector.project_cab(draw->telemetry, cab_view_4x4, cab_clip_4x4, draw->mount);
                g_cab_draw_calls.fetch_add(1, std::memory_order_relaxed);
                if (quad.visible) {
                    ProjectedQuad media_quad{};
                    if (draw->media_frame.visible) {
                        media_quad = g_projector.project_cab(draw->telemetry, cab_view_4x4, cab_clip_4x4, draw->media_mount);
                    }
                    draw_hud_locked(swap_chain, *draw, quad,
                                    draw->media_frame.visible ? &media_quad : nullptr,
                                    ui_coverage_rtv, color_space);
                }
            } else if (draw->has_gpu_cab && draw->gpu_cab_srv) {
                g_cab_draw_calls.fetch_add(1, std::memory_order_relaxed);
                draw_hud_gpu_cab_locked(swap_chain, *draw, ui_coverage_rtv, color_space);
            } else if (draw->camera.valid) {
                const ProjectedQuad quad = g_projector.project(draw->telemetry, draw->camera, draw->mount);
                if (quad.visible) {
                    ProjectedQuad media_quad{};
                    if (draw->media_frame.visible) {
                        media_quad = g_projector.project(draw->telemetry, draw->camera, draw->media_mount);
                    }
                    draw_hud_locked(swap_chain, *draw, quad,
                                    draw->media_frame.visible ? &media_quad : nullptr,
                                    ui_coverage_rtv, color_space);
                }
            }
        }
    }
    g_in_flight.fetch_sub(1, std::memory_order_acq_rel);
}

void register_dlss_overlay_callback() {
    if (!GetModuleHandleExW(0, L"ets2_dlss.dll", &g_dlss_module)) return;
    auto* set_overlay = reinterpret_cast<DlssSetHudOverlayFn>(
        GetProcAddress(g_dlss_module, "ets2_dlss_core_set_hud_overlay"));
    if (set_overlay) {
        g_dlss_set_overlay = set_overlay;
        g_dlss_set_overlay(&dlss_hud_overlay_callback, nullptr);
        hud_log("HUD registered DLSS post-ReShade overlay callback");
        return;
    }
    FreeLibrary(g_dlss_module);
    g_dlss_module = nullptr;
    hud_log("HUD found ets2_dlss.dll without overlay callback export; using standalone Present draw");
}

std::uint64_t __fastcall hooked_sc_present(void* sc_host, std::uint64_t a2, std::uint64_t a3, std::uint64_t a4) {
    g_in_flight.fetch_add(1, std::memory_order_acq_rel);
    g_present_calls.fetch_add(1, std::memory_order_relaxed);
    PendingHudDraw pending;
    const bool has_gpu_cab = g_native_cab.has_cab_this_frame();
    ID3D11ShaderResourceView* gpu_cab_srv = has_gpu_cab ? g_native_cab.state_srv() : nullptr;
    const auto* previous_pending = g_pending_draw;
    g_pending_draw = nullptr;
    IDXGISwapChain* active_swap_chain = extract_swapchain(sc_host);
    if (active_swap_chain) {
        DXGI_SWAP_CHAIN_DESC desc{};
        if (SUCCEEDED(active_swap_chain->GetDesc(&desc)))
            g_native_cab.set_backbuffer_size(desc.BufferDesc.Width, desc.BufferDesc.Height);
    }
    if (!g_shutting_down.load(std::memory_order_acquire)) {
        const bool hud_enabled = g_enabled.load(std::memory_order_acquire);
        TelemetrySnapshot telemetry;
        CameraSnapshot camera;
        WindscreenMount mount;
        HudPalette palette;
        HudVisibility visibility;
        MediaPanelConfig media_cfg;
        AudioSpectrumSnapshot audio_spectrum;
        float hud_scale = 1.0f;
        {
            std::lock_guard lock(g_state_mutex);
            telemetry = g_telemetry;
            camera = g_camera;
            mount = g_mount;
            palette = g_palette;
            visibility = g_visibility;
            media_cfg = g_media_config;
            audio_spectrum = g_audio_spectrum;
            hud_scale = g_hud_scale;
        }
        const bool want_hud = hud_enabled && telemetry.electric_enabled;
        if (want_hud) {
            g_native_cab.set_config_revision(telemetry.truck_config_revision);
            CameraSnapshot fresh_cam{};
            if (g_present_camera_reader.read(fresh_cam)) {
                camera = fresh_cam;
            }
            IDXGISwapChain* swap_chain = active_swap_chain;
            if (swap_chain) {
                pending.swap_chain = swap_chain;
                pending.telemetry = telemetry;
                pending.camera = camera;
                pending.mount = mount;
                pending.palette = palette;
                if (want_hud) {
                    pending.frame = build_hud_state(telemetry, elapsed_seconds());
                    pending.frame.visibility = visibility;
                    if (media_cfg.enabled) {
                        const MediaSnapshot media_snap = g_media_monitor.snapshot();
                        pending.media_frame = build_media_panel_state(
                            media_snap, media_cfg, MediaSessionMonitor::steady_now_s(),
                            pending.frame.dynamics.brightness, &audio_spectrum);
                        if (pending.media_frame.visible) {
                            pending.media_mount = compute_media_wing_mount(mount, media_cfg, hud_scale);
                            pending.media_opacity = media_cfg.opacity;
                        }
                    }
                }
                pending.draw_hud = want_hud;
                pending.has_gpu_cab = has_gpu_cab;
                pending.gpu_cab_srv = gpu_cab_srv;
                if (g_dlss_set_overlay) {
                    g_pending_draw = &pending;
                } else {
                    std::lock_guard lock(g_render_mutex);
                    if (want_hud && ((has_gpu_cab && gpu_cab_srv) || camera.valid)) {
                        if (has_gpu_cab && gpu_cab_srv) {
                            g_cab_draw_calls.fetch_add(1, std::memory_order_relaxed);
                            draw_hud_gpu_cab_locked(swap_chain, pending, nullptr,
                                                    DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
                        } else {
                            const ProjectedQuad quad = g_projector.project(telemetry, camera, mount);
                            if (quad.visible) {
                                ProjectedQuad media_quad{};
                                if (pending.media_frame.visible) {
                                    media_quad = g_projector.project(telemetry, camera, pending.media_mount);
                                }
                                draw_hud_locked(swap_chain, pending, quad,
                                                pending.media_frame.visible ? &media_quad : nullptr,
                                                nullptr, DXGI_COLOR_SPACE_RGB_FULL_G22_NONE_P709);
                            }
                        }
                    }
                }
            }
        }
        const ULONGLONG now = GetTickCount64();
        if (now - g_last_diag_ms >= 3000) {
            g_last_diag_ms = now;
            hud_log(g_native_cab.diagnostics());
            IDXGISwapChain* sc = extract_swapchain(sc_host);
            ProjectedQuad diag_quad{};
            float djit_x = 0.0f;
            float djit_y = 0.0f;
            {
                std::lock_guard lock(g_render_mutex);
                diag_quad = g_last_quad;
                djit_x = g_max_djit_x;
                djit_y = g_max_djit_y;
                g_max_djit_x = 0.0f;
                g_max_djit_y = 0.0f;
            }
            char buf[960]{};
            const auto& c0 = diag_quad.clip_vertices[0];
            const auto& c2 = diag_quad.clip_vertices[2];
            std::snprintf(
                buf, sizeof(buf),
                "HUD diag: present=%llu draws=%llu dlss=%llu cab=%llu cov=%llu djit=(%.4f,%.4f) sc=%p cam=%d fov=%.1f elec=%d vis=%d "
                "cpos=(%.1f,%.1f,%.1f) cq=(%.2f,%.2f,%.2f,%.2f) tpos=(%.1f,%.1f,%.1f) tq=(%.2f,%.2f,%.2f,%.2f) "
                "scs=(%.2f,%.2f,%.2f) sector=(%d,%d) cabin=(%.2f,%.2f,%.2f) head=(%.2f,%.2f,%.2f) "
                "tl=(%.2f,%.2f,w=%.2f) br=(%.2f,%.2f,w=%.2f) projection_center=(%.5f,%.5f) native_cab=%d "
                "proj_z=(%.4f,%.4f)",
                static_cast<unsigned long long>(g_present_calls.load(std::memory_order_relaxed)),
                static_cast<unsigned long long>(g_draw_calls.load(std::memory_order_relaxed)),
                static_cast<unsigned long long>(g_dlss_draw_calls.load(std::memory_order_relaxed)),
                static_cast<unsigned long long>(g_cab_draw_calls.load(std::memory_order_relaxed)),
                static_cast<unsigned long long>(g_dlss_cov_calls.load(std::memory_order_relaxed)),
                djit_x, djit_y,
                static_cast<void*>(sc), camera.valid ? 1 : 0, camera.fov_deg,
                telemetry.electric_enabled ? 1 : 0, diag_quad.visible ? 1 : 0,
                camera.position.x, camera.position.y, camera.position.z,
                camera.rotation.w, camera.rotation.x, camera.rotation.y, camera.rotation.z,
                camera.truck_position.x, camera.truck_position.y, camera.truck_position.z,
                camera.truck_rotation.w, camera.truck_rotation.x, camera.truck_rotation.y, camera.truck_rotation.z,
                telemetry.truck_world_position.x, telemetry.truck_world_position.y, telemetry.truck_world_position.z,
                camera.sector_x, camera.sector_z,
                telemetry.cabin_position.x, telemetry.cabin_position.y, telemetry.cabin_position.z,
                telemetry.head_position.x, telemetry.head_position.y, telemetry.head_position.z,
                c0.w > 1e-4f ? c0.x / c0.w : c0.x, c0.w > 1e-4f ? c0.y / c0.w : c0.y, c0.w,
                c2.w > 1e-4f ? c2.x / c2.w : c2.x, c2.w > 1e-4f ? c2.y / c2.w : c2.y, c2.w,
                camera.projection.m[8], camera.projection.m[9], has_gpu_cab ? 1 : 0,
                camera.projection.m[10], camera.projection.m[14]);
            hud_log(buf);
        }
    }
    const std::uint64_t ret = g_orig_sc_present(sc_host, a2, a3, a4);
    {
        std::lock_guard lock(g_render_mutex);
        ID3D11DeviceContext* ctx = g_renderer.context();
        if (!ctx && active_swap_chain) {
            Microsoft::WRL::ComPtr<ID3D11Device> dev;
            Microsoft::WRL::ComPtr<ID3D11DeviceContext> imm;
            if (SUCCEEDED(active_swap_chain->GetDevice(__uuidof(ID3D11Device), reinterpret_cast<void**>(dev.GetAddressOf())))) {
                dev->GetImmediateContext(&imm);
                g_native_cab.end_frame(imm.Get());
            } else {
                g_native_cab.end_frame(nullptr);
            }
        } else {
            g_native_cab.end_frame(ctx);
        }
    }
    g_pending_draw = previous_pending;
    g_in_flight.fetch_sub(1, std::memory_order_acq_rel);
    return ret;
}

std::uint64_t __fastcall hooked_end_frame(void* renderer, std::uint64_t a2, std::uint64_t a3, std::uint64_t a4) {
    g_in_flight.fetch_add(1, std::memory_order_acq_rel);
    if (!g_sc_present_hooked.load(std::memory_order_acquire) &&
        !g_shutting_down.load(std::memory_order_acquire) && renderer) {
        std::lock_guard hlock(g_hook_mutex);
        if (!g_sc_present_hooked.load(std::memory_order_relaxed) &&
            !g_shutting_down.load(std::memory_order_acquire)) {
            void* sc_host = *reinterpret_cast<void**>(static_cast<std::uint8_t*>(renderer) + g_sc_host_offset);
            if (sc_host) {
                auto** vtable = *reinterpret_cast<void***>(sc_host);
                void* sc_present = vtable ? vtable[0x88 / sizeof(void*)] : nullptr;
                if (sc_present &&
                    MH_CreateHook(sc_present, &hooked_sc_present, reinterpret_cast<void**>(&g_orig_sc_present)) == MH_OK &&
                    MH_EnableHook(sc_present) == MH_OK) {
                    g_sc_present_target = sc_present;
                    g_sc_present_hooked.store(true, std::memory_order_release);
                    hud_log("HUD hooked Prism3D swapchain present");
                }
            }
        }
    }
    const std::uint64_t ret = g_orig_end_frame(renderer, a2, a3, a4);
    g_in_flight.fetch_sub(1, std::memory_order_acq_rel);
    return ret;
}

void __fastcall hooked_release_bb(void* renderer, std::uint64_t a2) {
    g_in_flight.fetch_add(1, std::memory_order_acq_rel);
    {
        std::lock_guard rlock(g_render_mutex);
        g_renderer.on_before_resize();
    }
    g_orig_release_bb(renderer, a2);
    g_in_flight.fetch_sub(1, std::memory_order_acq_rel);
}

} // namespace

CameraPropsReader::~CameraPropsReader() {
    close();
}

bool CameraPropsReader::read(CameraSnapshot& out) {
    if (!view_) {
        mapping_ = OpenFileMappingW(FILE_MAP_READ, FALSE, L"Local\\ETS2LACameraProps");
        if (!mapping_) {
            out = {};
            return false;
        }
        view_ = MapViewOfFile(mapping_, FILE_MAP_READ, 0, 0, sizeof(RawCameraProps));
        if (!view_) {
            close();
            out = {};
            return false;
        }
    }
    RawCameraProps raw{};
    std::memcpy(&raw, view_, sizeof(RawCameraProps));
    out = decode_camera_props(raw);
    return out.valid;
}

void CameraPropsReader::close() {
    if (view_) UnmapViewOfFile(view_);
    if (mapping_) CloseHandle(mapping_);
    view_ = nullptr;
    mapping_ = nullptr;
}

WindscreenHud::~WindscreenHud() {
    shutdown();
}

bool WindscreenHud::install(std::string* error) {
    if (installed_) return true;

    // Locate Prism3D's DX11 end-of-frame and backbuffer-release functions directly
    // in eurotrucks2.exe without creating a dummy DX11 window/swapchain (which
    // conflicts with ets2_dlss / NVIDIA Streamline / ReShade hooks).
    const std::vector<int> end_frame_pat = {
        0x48, 0x89, 0x5c, 0x24, 0x08, 0x57, 0x48, 0x83, 0xec, 0x20, 0x48, 0x8b, 0xd9,
        0xe8, -1, -1, -1, -1,
        0x0f, 0xb6, 0x83, -1, -1, -1, -1,
        0x33, 0xff, 0x84, 0xc0, 0x74, 0x18,
        0x48, 0x8b, 0x8b, -1, -1, -1, -1,
        0x48, 0x8b, 0x01, 0xff, 0x90, 0x88, 0x00, 0x00, 0x00
    };
    const std::vector<int> release_bb_pat = {
        0x48, 0x89, 0x74, 0x24, 0x10, 0x57, 0x48, 0x83, 0xec, 0x40,
        0x0f, 0xb7, 0x81, -1, -1, -1, -1,
        0x48, 0x8b, 0xf9, 0xb9, 0xff, 0xff, 0x00, 0x00,
        0xbe, 0xff, 0xff, 0xff, 0xff, 0x8b, 0xd6
    };

    g_end_frame_target = scan_text_unique(end_frame_pat);
    g_release_bb_target = scan_text_unique(release_bb_pat);
    if (!g_end_frame_target || !g_release_bb_target) {
        if (error) *error = "Could not locate Prism3D DX11 presentation hooks in this game build";
        return false;
    }

    // Read the swapchain-host struct offset directly from `mov rcx, [rbx + disp32]` at +34.
    std::memcpy(&g_sc_host_offset, static_cast<const std::uint8_t*>(g_end_frame_target) + 34, sizeof(g_sc_host_offset));

    const MH_STATUS mh_init = MH_Initialize();
    if (mh_init == MH_OK) {
        owns_minhook_ = true;
    } else if (mh_init != MH_ERROR_ALREADY_INITIALIZED) {
        if (error) *error = "MH_Initialize failed for windscreen HUD";
        return false;
    }

    g_shutting_down.store(false, std::memory_order_release);
    g_sc_present_hooked.store(false, std::memory_order_release);
    g_dlss_draw_calls.store(0, std::memory_order_relaxed);
    g_cab_draw_calls.store(0, std::memory_order_relaxed);
    g_dlss_cov_calls.store(0, std::memory_order_relaxed);
    g_has_last_quad = false;
    g_max_djit_x = 0.0f;
    g_max_djit_y = 0.0f;
    register_dlss_overlay_callback();
    world_capture_ready_ = g_native_cab.install();
    if (world_capture_ready_) {
        hud_log("HUD installed native D3D11 cab capture");
    } else {
        hud_log("HUD native D3D11 cab capture unavailable");
    }

    if (MH_CreateHook(g_end_frame_target, &hooked_end_frame, reinterpret_cast<void**>(&g_orig_end_frame)) != MH_OK ||
        MH_CreateHook(g_release_bb_target, &hooked_release_bb, reinterpret_cast<void**>(&g_orig_release_bb)) != MH_OK ||
        MH_EnableHook(g_end_frame_target) != MH_OK ||
        MH_EnableHook(g_release_bb_target) != MH_OK) {
        if (error) *error = "Failed to install Prism3D DX11 presentation hooks";
        shutdown();
        return false;
    }

    installed_ = true;
    {
        std::lock_guard lock(g_state_mutex);
        if (g_media_config.enabled) g_media_monitor.start();
    }
    return true;
}

void WindscreenHud::shutdown() {
    g_enabled.store(false, std::memory_order_release);
    g_shutting_down.store(true, std::memory_order_release);
    g_media_monitor.stop();
    camera_reader_.close();
    g_native_cab.shutdown();
    world_capture_ready_ = false;

    {
        std::lock_guard hlock(g_hook_mutex);
        if (g_sc_present_target) {
            MH_DisableHook(g_sc_present_target);
            MH_RemoveHook(g_sc_present_target);
            g_sc_present_target = nullptr;
        }
        g_sc_present_hooked.store(false, std::memory_order_release);
    }
    if (g_end_frame_target) {
        MH_DisableHook(g_end_frame_target);
        MH_RemoveHook(g_end_frame_target);
        g_end_frame_target = nullptr;
    }
    if (g_release_bb_target) {
        MH_DisableHook(g_release_bb_target);
        MH_RemoveHook(g_release_bb_target);
        g_release_bb_target = nullptr;
    }
    if (g_dlss_set_overlay) {
        g_dlss_set_overlay(nullptr, nullptr);
        g_dlss_set_overlay = nullptr;
    }

    for (int i = 0; i < 200 && g_in_flight.load(std::memory_order_acquire) > 0; ++i) {
        Sleep(1);
    }
    {
        std::lock_guard rlock(g_render_mutex);
        g_present_camera_reader.close();
        g_world_renderer.shutdown();
        g_renderer.shutdown();
        g_renderer.set_minimap(nullptr);
    }
    if (g_dlss_module) {
        FreeLibrary(g_dlss_module);
        g_dlss_module = nullptr;
    }

    if (owns_minhook_) {
        MH_Uninitialize();
        owns_minhook_ = false;
    }
    installed_ = false;
}

void WindscreenHud::set_enabled(bool enabled) {
    g_enabled.store(enabled, std::memory_order_release);
}

bool WindscreenHud::is_enabled() const {
    return g_enabled.load(std::memory_order_acquire);
}

void WindscreenHud::set_logger(LogFn fn) {
    g_logger = fn;
}

void WindscreenHud::set_mount(const WindscreenMount& mount) {
    std::lock_guard lock(g_state_mutex);
    g_mount = mount;
}

WindscreenMount WindscreenHud::mount() const {
    std::lock_guard lock(g_state_mutex);
    return g_mount;
}

void WindscreenHud::set_palette(const HudPalette& palette) {
    std::lock_guard lock(g_state_mutex);
    g_palette = palette;
}

HudPalette WindscreenHud::palette() const {
    std::lock_guard lock(g_state_mutex);
    return g_palette;
}

void WindscreenHud::set_visibility(const HudVisibility& visibility) {
    std::lock_guard lock(g_state_mutex);
    g_visibility = visibility;
}

void WindscreenHud::set_media_config(const MediaPanelConfig& media_cfg, float hud_scale) {
    bool should_start = false;
    bool should_stop = false;
    {
        std::lock_guard lock(g_state_mutex);
        g_media_config = media_cfg;
        g_hud_scale = hud_scale;
        if (installed_ && !g_shutting_down.load(std::memory_order_acquire)) {
            should_start = media_cfg.enabled;
            should_stop = !media_cfg.enabled;
        }
    }
    if (should_start) g_media_monitor.start();
    else if (should_stop) g_media_monitor.stop();
}

void WindscreenHud::set_audio_spectrum(const AudioSpectrumSnapshot& spectrum) {
    std::lock_guard lock(g_state_mutex);
    g_audio_spectrum = spectrum;
}

void WindscreenHud::set_minimap(const Minimap* minimap) {
    std::lock_guard lock(g_render_mutex);
    g_renderer.set_minimap(minimap, g_logger);
}

bool WindscreenHud::set_driving_line_enabled(bool enabled) {
    const bool active = enabled && installed_ && world_capture_ready_;
    g_native_cab.set_world_pass_callback(active ? &draw_world_line : nullptr);
    if (!active) clear_driving_line();
    return active;
}

void WindscreenHud::set_driving_line(DrivingLineFrame frame) {
    std::lock_guard lock(g_state_mutex);
    g_driving_line = std::make_shared<const DrivingLineFrame>(std::move(frame));
}

void WindscreenHud::clear_driving_line() {
    std::lock_guard lock(g_state_mutex);
    g_driving_line.reset();
}

void WindscreenHud::update(const TelemetrySnapshot& telemetry, const CameraSnapshot& camera) {
    std::lock_guard lock(g_state_mutex);
    g_telemetry = telemetry;
    g_camera = camera;
}

void WindscreenHud::update(const TelemetrySnapshot& telemetry) {
    CameraSnapshot cam{};
    camera_reader_.read(cam);
    update(telemetry, cam);
}

} // namespace hud
