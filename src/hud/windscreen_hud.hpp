#pragma once

#include <string>

#include "hud/hud_types.hpp"

namespace hud {

class Minimap;
struct DrivingLineFrame;

// Reads synchronized camera & truck pose from ETS2LA's game-side SDK mapping
// (Local\ETS2LACameraProps).
class CameraPropsReader {
public:
    CameraPropsReader() = default;
    ~CameraPropsReader();

    CameraPropsReader(const CameraPropsReader&) = delete;
    CameraPropsReader& operator=(const CameraPropsReader&) = delete;

    bool read(CameraSnapshot& out);
    void close();

private:
    void* mapping_ = nullptr;
    const void* view_ = nullptr;
};

// Standby opt-in runtime facade for the in-process ETS2 DX11 windscreen HUD.
// The main SatNav plugin can opt in later by calling:
//   1. hud.install(&error)       during scs_telemetry_init
//   2. hud.update(telemetry)     on SCS_TELEMETRY_EVENT_frame_end (or with explicit CameraSnapshot)
//   3. hud.set_enabled(driving)  on started / paused
//   4. hud.shutdown()            during scs_telemetry_shutdown
class WindscreenHud {
public:
    WindscreenHud() = default;
    ~WindscreenHud();

    WindscreenHud(const WindscreenHud&) = delete;
    WindscreenHud& operator=(const WindscreenHud&) = delete;

    // Hooks IDXGISwapChain::Present and ResizeBuffers via MinHook.
    // Safe whether or not MinHook is already initialized by the caller.
    bool install(std::string* error = nullptr);
    void shutdown();

    void set_enabled(bool enabled);
    bool is_enabled() const;

    void set_mount(const WindscreenMount& mount);
    WindscreenMount mount() const;

    void set_palette(const HudPalette& palette);
    HudPalette palette() const;
    void set_visibility(const HudVisibility& visibility);
    void set_media_config(const MediaPanelConfig& media_cfg, float hud_scale);
    void set_audio_spectrum(const AudioSpectrumSnapshot& spectrum);
    void set_minimap(const Minimap* minimap);
    bool set_driving_line_enabled(bool enabled);
    void set_driving_line(DrivingLineFrame frame);
    void clear_driving_line();

    using LogFn = void(*)(const char*);
    void set_logger(LogFn fn);

    // Publishes latest telemetry + camera snapshot (thread-safe for game -> render thread).
    void update(const TelemetrySnapshot& telemetry, const CameraSnapshot& camera);

    // Publishes latest telemetry and refreshes camera automatically from Local\ETS2LACameraProps.
    void update(const TelemetrySnapshot& telemetry);

private:
    bool installed_ = false;
    bool world_capture_ready_ = false;
    bool owns_minhook_ = false;
    CameraPropsReader camera_reader_;
};

} // namespace hud
