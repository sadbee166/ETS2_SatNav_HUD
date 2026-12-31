#include <MinHook.h>
#include <cstdio>
#include <utility>
#include "plugin/satnav_world_lines.hpp"

using namespace rto;
namespace {
engine::VehicleRenderDispatch dispatch;
void* methods[engine::vtable_finalize_slot + 1]{};
struct Model { void** vtable = methods; };
int hidden, draws, loaded;

void finalize(uint64_t*) {}
void render(uint64_t*, uint64_t*) { ++draws; }
void original(uint64_t, uint64_t) {}
uint64_t* load(uint64_t* out, const char**, const uint64_t*, const uint64_t*, char) {
    ++loaded;
    *out = reinterpret_cast<uint64_t>(new Model);
    return out;
}
uint64_t* transfer(uint64_t* to, uint64_t* from) {
    delete reinterpret_cast<Model*>(*to);
    *to = std::exchange(*from, 0);
    return to;
}
void place(uint64_t, const engine::PrismTransform* t) {
    if (t->y < -1000) ++hidden;
}
void draw(size_t count, size_t length = 1) {
    world::publish(std::vector<world::TracePiece>(count), length);
    dispatch(1, 1);
}
}

// Capture the renderer's callback without patching any executable code.
MH_STATUS WINAPI MH_CreateHook(LPVOID target, LPVOID hook, LPVOID* previous) {
    dispatch = reinterpret_cast<engine::VehicleRenderDispatch>(hook);
    *previous = target;
    return MH_OK;
}
MH_STATUS WINAPI MH_EnableHook(LPVOID) { return MH_OK; }
MH_STATUS WINAPI MH_DisableHook(LPVOID) { return MH_OK; }
MH_STATUS WINAPI MH_RemoveHook(LPVOID) { return MH_OK; }

int main() {
    methods[engine::vtable_finalize_slot] = reinterpret_cast<void*>(finalize);
    methods[engine::vtable_render_slot] = reinterpret_cast<void*>(render);
    if (!world::install({load, transfer, finalize, place, original}, nullptr)) return 1;
    draw(3);
    draw(1);
    draw(1);
    draw(3);
    draw(0);
    draw(0);
    std::printf("draws=%d loaded=%d hidden=%d (expected 8, 3, 5)\n", draws, loaded, hidden);
    if (draws != 8 || loaded != 3 || hidden != 5) return 1;
    draw(3);
    draw(1, 2);
    world::release_models();
    world::resume();
    draw(0, 2);
    if (hidden != 5 || draws != 12 || loaded != 4) return 1;

    // Rotate glow levels to build a large pool, then hold the final level steady.
    for (int level = 1; level <= 10; ++level) {
        world::TracePiece piece{};
        piece.drift_glow_level = level;
        world::publish(std::vector<world::TracePiece>(350, piece), 2);
        dispatch(1, 1);
    }
    if (hidden != 5 + 9 * 350 || loaded != 3504) return 1;
    const int before = hidden;
    for (int pass = 0; pass < 100; ++pass) dispatch(1, 1);
    std::printf("steady passes=100 extra hides=%d\n", hidden - before);
    world::release_models();
    return world::uninstall() && hidden == before && draws == 12 + 110 * 350 ? 0 : 1;
}
