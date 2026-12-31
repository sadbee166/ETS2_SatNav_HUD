// Adapted from Backing & Lane Prediction, pinned in third_party/BackingLanePrediction.
/*
MIT License

Copyright (c) 2026 Robert Bojor (robert.bojor@gmail.com)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/
#include "satnav_world_lines.hpp"

#include <windows.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <mutex>

#include <MinHook.h>

#include "plugin/log.hpp"

namespace rto::world
{
namespace
{
// The longest trace is 400 m at a minimum placement interval of 0.50 m.
// Instances are created on first use, so unused slots cost a pointer.
constexpr std::size_t pool_size = 800;
// Each length preset contains the twelve arrow variants across three shapes
// (full, left_wing, right_wing), amber drift-glow levels, and center-thread levels.
constexpr std::size_t arrow_variants = 12;
constexpr std::size_t shape_variants = 3;
constexpr std::size_t models_per_length = arrow_variants * shape_variants + drift_glow_levels + center_thread_levels;
constexpr std::size_t total_models = 4 * models_per_length;

std::array<std::string, total_models> build_model_paths()
{
    constexpr std::array<const char *, 4> bands{"red", "yellow", "green", "blue"};
    constexpr std::array<const char *, 3> glows{"", "_g1", "_g2"};
    constexpr std::array<const char *, 3> shapes{"", "_l", "_r"};
    std::array<std::string, total_models> paths{};
    std::size_t idx = 0;
    for (int len = 1; len <= 4; ++len)
    {
        for (const char *shape : shapes)
            for (const char *band : bands)
                for (const char *glow : glows)
                    paths[idx++] = std::string("/model/rto_guides/line_") + band + glow + shape + "_" +
                                   std::to_string(len) + ".pmd";
        for (int level = 1; level <= drift_glow_levels; ++level)
            paths[idx++] = std::string("/model/rto_guides/line_drift_") + std::to_string(level) + "_" +
                           std::to_string(len) + ".pmd";
        for (int level = 1; level <= center_thread_levels; ++level)
            paths[idx++] = std::string("/model/rto_guides/line_thread_") + std::to_string(level) + "_" +
                           std::to_string(len) + ".pmd";
    }
    return paths;
}

const std::array<std::string, total_models> model_paths = build_model_paths();

engine::Functions fn;
engine::VehicleRenderDispatch original_dispatch = nullptr;
bool hook_installed = false;
std::atomic<int> in_flight{0};

std::mutex pieces_mutex;
std::vector<TracePiece> latest;
std::size_t latest_length_index = 1;

// Guarded by models_mutex (render thread draws, game thread releases).
std::mutex models_mutex;
std::array<std::array<std::uint64_t *, pool_size>, model_paths.size()> pools{};
std::size_t active_length_index = 1;
std::array<std::size_t, models_per_length> visible{};
std::size_t allocated = 0;
struct RenderStats {
    std::size_t passes{}, drawn{}, parked{};
    double total_us{}, peak_us{};
} stats;
std::atomic<bool> suspended{false}; // between release_models() and resume()
std::atomic<bool> faulted{false};
// A model that failed to load (e.g. a mod older than the plugin, without the
// forward-line model) is skipped for the session; the other models keep drawing.
std::array<bool, model_paths.size()> missing{};
bool logged_first_render = false;

// Which engine call the render thread is in, so a fault can be reported
// against it. Written only by the render thread.
const char *stage = "idle";
const char *stage_model = "";

// Filled by the SEH filter when a fault is caught.
struct FaultInfo
{
    DWORD code = 0;
    std::uintptr_t address = 0;
    std::uintptr_t access = 0; // address read or written, for access violations
    ULONG_PTR access_kind = 0; // 0 read, 1 write, 8 execute
    const char *stage = "";
    const char *model = "";
};
FaultInfo fault;

int record_fault(EXCEPTION_POINTERS *info)
{
    const EXCEPTION_RECORD *r = info->ExceptionRecord;
    fault.code = r->ExceptionCode;
    fault.address = reinterpret_cast<std::uintptr_t>(r->ExceptionAddress);
    if (r->ExceptionCode == EXCEPTION_ACCESS_VIOLATION && r->NumberParameters >= 2)
    {
        fault.access_kind = r->ExceptionInformation[0];
        fault.access = r->ExceptionInformation[1];
    }
    fault.stage = stage;
    fault.model = stage_model;
    return EXCEPTION_EXECUTE_HANDLER;
}

// "amtrucks.exe+0x123abc" for an address inside a loaded module.
std::string module_offset(std::uintptr_t address)
{
    HMODULE module = nullptr;
    char text[MAX_PATH + 32];
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCSTR>(address), &module) &&
        module)
    {
        char path[MAX_PATH] = {};
        GetModuleFileNameA(module, path, MAX_PATH);
        const char *name = std::strrchr(path, '\\');
        name = name ? name + 1 : path;
        std::snprintf(text, sizeof(text), "%s+0x%llx", name,
                      static_cast<unsigned long long>(address - reinterpret_cast<std::uintptr_t>(module)));
    }
    else
        std::snprintf(text, sizeof(text), "0x%llx (no module)", static_cast<unsigned long long>(address));
    return text;
}

std::string describe_fault()
{
    char text[160];
    if (fault.code == EXCEPTION_ACCESS_VIOLATION)
        std::snprintf(text, sizeof(text), "access violation (%s 0x%llx)",
                      fault.access_kind == 1 ? "writing" : fault.access_kind == 8 ? "executing" : "reading",
                      static_cast<unsigned long long>(fault.access));
    else if (fault.code == 0xE06D7363)
        std::snprintf(text, sizeof(text), "C++ exception");
    else
        std::snprintf(text, sizeof(text), "exception 0x%08lX", static_cast<unsigned long>(fault.code));
    std::string out = std::string(text) + " at " + module_offset(fault.address) + " during " + fault.stage;
    if (fault.model[0]) out += std::string(" (") + fault.model + ")";
    return out;
}

const engine::PrismTransform hidden_transform{0.0f, -10000.0f, 0.0f, 0, 0, 1.0f, 0.0f, 0.0f, 0.0f};

std::uint64_t node_of(std::uint64_t *model)
{
    return reinterpret_cast<std::uint64_t>(model) + engine::placement_node_offset;
}

// Engine sequence verified by the original mod: load, take ownership,
// initialise scene parameters, place, finalise render state.
std::uint64_t *create_model(const char *path, const engine::PrismTransform &initial)
{
    std::uint64_t output = 0, owned = 0;
    const std::uint64_t variant = 0, look = 0;
    stage_model = path;
    stage = "model_load";
    fn.model_load(&output, &path, &variant, &look, 0);
    if (!output) return nullptr;
    stage = "model_transfer";
    fn.model_transfer(&owned, &output);
    if (!owned) return nullptr;
    auto *model = reinterpret_cast<std::uint64_t *>(owned);
    stage = "model_parameter_init";
    fn.model_parameter_init(model);
    stage = "set_transform (new model)";
    fn.set_transform(node_of(model), &initial);
    auto **vtable = *reinterpret_cast<void ***>(model);
    if (!vtable || !vtable[engine::vtable_finalize_slot]) return nullptr;
    stage = "model finalize";
    reinterpret_cast<void(__fastcall *)(std::uint64_t *)>(vtable[engine::vtable_finalize_slot])(model);
    return model;
}

void render_model(std::uint64_t *model, const engine::PrismTransform &t, std::uint64_t context)
{
    stage = "set_transform";
    fn.set_transform(node_of(model), &t);
    auto **vtable = *reinterpret_cast<void ***>(model);
    stage = "model render";
    reinterpret_cast<void(__fastcall *)(std::uint64_t *, std::uint64_t *)>(
        vtable[engine::vtable_render_slot])(model, reinterpret_cast<std::uint64_t *>(context));
}

void destroy_model(std::uint64_t *model)
{
    std::uint64_t stored = reinterpret_cast<std::uint64_t>(model), empty = 0;
    fn.model_transfer(&stored, &empty);
}

void render_pieces(std::uint64_t context)
{
    const auto start = std::chrono::steady_clock::now();
    std::vector<TracePiece> pieces;
    std::size_t length_index;
    {
        std::lock_guard lock(pieces_mutex);
        pieces = latest;
        length_index = latest_length_index;
    }
    std::lock_guard lock(models_mutex);
    if (length_index != active_length_index)
    {
        stage = "release previous arrow length";
        for (std::size_t slot = active_length_index * models_per_length;
             slot < (active_length_index + 1) * models_per_length; ++slot)
            for (auto *&model : pools[slot])
            {
                if (!model) break;
                destroy_model(model);
                model = nullptr;
            }
        active_length_index = length_index;
        visible.fill(0);
        allocated = 0;
    }
    std::array<std::size_t, models_per_length> used{};
    for (const auto &piece : pieces)
    {
        const auto variant = piece.drift_glow_level > 0
            ? arrow_variants * shape_variants + piece.drift_glow_level - 1
            : piece.center_thread_level > 0
                ? arrow_variants * shape_variants + drift_glow_levels + piece.center_thread_level - 1
                : static_cast<std::size_t>(piece.shape) * arrow_variants +
                      static_cast<std::size_t>(piece.band) * 3 + piece.glow_tier;
        const auto band = length_index * models_per_length + variant;
        auto &pool = pools[band];
        std::size_t &index = used[variant];
        if (index >= pool.size() || missing[band]) continue;
        if (!pool[index])
        {
            pool[index] = create_model(model_paths[band].c_str(), piece.transform);
            if (!pool[index])
            {
                log::error("Could not create " + model_paths[band] +
                           " - is the \"ETS2 SatNav Driving Trace\" mod enabled in the Mod Manager,"
                           " and as new as the plugin? Skipping this model until the game restarts.");
                missing[band] = true;
                continue;
            }
            ++allocated;
        }
        stage_model = model_paths[band].c_str();
        render_model(pool[index], piece.transform, context);
        ++index;
    }
    // Each variant draws a dense prefix. Only the newly unused tail needs parking.
    stage = "set_transform (park unused)";
    for (std::size_t variant = 0; variant < models_per_length; ++variant)
    {
        const auto band = length_index * models_per_length + variant;
        stats.drawn += used[variant];
        if (visible[variant] > used[variant]) stats.parked += visible[variant] - used[variant];
        for (std::size_t i = used[variant]; i < visible[variant]; ++i)
            fn.set_transform(node_of(pools[band][i]), &hidden_transform);
    }
    visible = used;
    const double us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - start).count();
    ++stats.passes;
    stats.total_us += us;
    stats.peak_us = std::max(stats.peak_us, us);

    if (!pieces.empty() && !logged_first_render)
    {
        logged_first_render = true;
        log::info("In-world guide lines rendering: " + std::to_string(pieces.size()) + " pieces.");
    }
    stage = "idle";
    stage_model = "";
}

// No C++ objects here, so SEH can be used: the filter records the exception
// before the stack unwinds (/EHa still runs the destructors in render_pieces).
bool render_pieces_guarded(std::uint64_t context)
{
    __try
    {
        render_pieces(context);
        return true;
    }
    __except (record_fault(GetExceptionInformation()))
    {
        return false;
    }
}

void __fastcall hooked_dispatch(std::uint64_t wrapper, std::uint64_t context)
{
    in_flight.fetch_add(1, std::memory_order_acq_rel);
    original_dispatch(wrapper, context);
    if (context && !suspended.load(std::memory_order_acquire) &&
        !faulted.load(std::memory_order_acquire))
    {
        if (!render_pieces_guarded(context))
        {
            faulted = true;
            log::error("In-world rendering raised an exception; guide lines disabled for this session. " +
                           describe_fault(),
                       true);
        }
    }
    in_flight.fetch_sub(1, std::memory_order_acq_rel);
}
}

engine::PrismTransform piece_transform(double x0, double y0, double z0, double x1, double y1,
                                       double z1, double roll_rad)
{
    const auto split = [](double value, float &local, std::int16_t &sector) {
        const double cell = engine::sector_size;
        long long index = 0;
        if (value > cell)
            index = static_cast<long long>(std::ceil((value - cell) / cell));
        else if (value < -cell)
            index = static_cast<long long>(std::floor((value + cell) / cell));
        local = static_cast<float>(value - static_cast<double>(index) * cell);
        sector = static_cast<std::int16_t>(std::clamp<long long>(index, INT16_MIN, INT16_MAX));
    };
    engine::PrismTransform t{};
    split((x0 + x1) * 0.5, t.x, t.sector_x);
    split((z0 + z1) * 0.5, t.z, t.sector_z);
    t.y = static_cast<float>((y0 + y1) * 0.5);

    // Line models extend along local +Z. Yaw turns +Z towards (dx, dz); the
    // pitch about local X raises the +Z end for a positive elevation.
    const double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    const double yaw = std::atan2(dx, dz);
    const double elevation = std::atan2(dy, std::hypot(dx, dz));
    const double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
    const double cp = std::cos(elevation * 0.5), sp = std::sin(elevation * 0.5);
    const double w0 = cy * cp;
    const double x0_q = -cy * sp;
    const double y0_q = sy * cp;
    const double z0_q = sy * sp;
    if (std::abs(roll_rad) < 1e-6)
    {
        t.qw = static_cast<float>(w0);
        t.qx = static_cast<float>(x0_q);
        t.qy = static_cast<float>(y0_q);
        t.qz = static_cast<float>(z0_q);
    }
    else
    {
        // Local roll: positive roll_rad tilts the right (-X) edge upward.
        const double cr = std::cos(roll_rad * 0.5), sr = std::sin(roll_rad * 0.5);
        t.qw = static_cast<float>(w0 * cr + z0_q * sr);
        t.qx = static_cast<float>(x0_q * cr - y0_q * sr);
        t.qy = static_cast<float>(y0_q * cr + x0_q * sr);
        t.qz = static_cast<float>(z0_q * cr - w0 * sr);
    }
    return t;
}

engine::PrismTransform piece_transform(double x0, double y0, double z0, double x1, double y1,
                                       double z1)
{
    return piece_transform(x0, y0, z0, x1, y1, z1, 0.0);
}

bool install(const engine::Functions &functions, std::string *error)
{
    fn = functions;
    if (MH_CreateHook(reinterpret_cast<void *>(fn.vehicle_render_dispatch),
                      reinterpret_cast<void *>(&hooked_dispatch),
                      reinterpret_cast<void **>(&original_dispatch)) != MH_OK ||
        MH_EnableHook(reinterpret_cast<void *>(fn.vehicle_render_dispatch)) != MH_OK)
    {
        MH_RemoveHook(reinterpret_cast<void *>(fn.vehicle_render_dispatch));
        if (error) *error = "could not hook the vehicle render pass";
        return false;
    }
    hook_installed = true;
    return true;
}

std::string take_render_stats()
{
    std::unique_lock lock(models_mutex, std::try_to_lock);
    if (!lock || !stats.passes) return {};
    const auto sample = stats;
    const auto pool = allocated;
    stats = {};
    lock.unlock();
    char text[192];
    std::snprintf(text, sizeof(text),
        " renderer passes=%zu pool=%zu avg_drawn=%.1f avg_parked=%.1f avg_us=%.1f peak_us=%.1f",
        sample.passes, pool, double(sample.drawn) / sample.passes, double(sample.parked) / sample.passes,
        sample.total_us / sample.passes, sample.peak_us);
    return text;
}

bool uninstall()
{
    if (!hook_installed) return true;
    MH_DisableHook(reinterpret_cast<void *>(fn.vehicle_render_dispatch));
    for (int i = 0; i < 200 && in_flight.load(std::memory_order_acquire) > 0; ++i) Sleep(5);
    hook_installed = false;
    return in_flight.load(std::memory_order_acquire) == 0;
}

void publish(std::vector<TracePiece> pieces, std::size_t length_index)
{
    std::lock_guard lock(pieces_mutex);
    latest = std::move(pieces);
    latest_length_index = length_index;
}

void publish(std::vector<Piece> pieces)
{
    std::vector<TracePiece> trace;
    trace.reserve(pieces.size());
    for (const auto &piece : pieces) trace.push_back({piece.transform, piece.band, 0});
    publish(std::move(trace), 1);
}

void release_models()
{
    suspended = true;
    {
        std::lock_guard lock(pieces_mutex);
        latest.clear();
    }
    if (!fn.model_transfer) return;
    std::lock_guard lock(models_mutex);
    std::size_t released = 0;
    try
    {
        for (auto &pool : pools)
            for (auto *&model : pool)
            {
                if (!model) continue;
                destroy_model(model);
                model = nullptr;
                ++released;
            }
    }
    catch (...)
    {
        faulted = true;
        log::error("Releasing guide-line models faulted; guide lines disabled for this session.");
    }
    if (released) log::info("Released " + std::to_string(released) + " guide-line models.");
    logged_first_render = false;
    visible.fill(0);
    allocated = 0;
    stats = {};
}

void resume()
{
    suspended = false;
}
}
