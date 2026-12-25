// 給瀏覽器 AudioWorklet 使用的最小 C 介面
#include "../src/engine_sound.h"
#include <cstddef>
#include <memory>

using namespace es;

// 以 -fno-exceptions 編譯；libc++ 的 operator new 仍引用丟例外的函式，這裡改成直接中止
extern "C" {
void* __cxa_allocate_exception(size_t) { __builtin_trap(); }
void __cxa_throw(void*, void*, void (*)(void*)) { __builtin_trap(); }
}

namespace {
std::unique_ptr<EngineSound> g;
float L[1024], R[1024], state[64];
}

#define EXPORT(name) extern "C" __attribute__((export_name(#name)))

EXPORT(es_create) void es_create(int engine, float rate, int seed) {
    g = std::make_unique<EngineSound>(enginePresets()[engine], rate, 1, (uint32_t)seed);
}
EXPORT(es_left) float* es_left() { return L; }
EXPORT(es_right) float* es_right() { return R; }
EXPORT(es_state) float* es_state() { return state; }
EXPORT(es_mix) void es_mix(float exhaust, float intake, float mech, float room) { g->mix = {exhaust, intake, mech, room}; }

EXPORT(es_render) void es_render(float pedal, int gear, float brake, int ignition, int frames) {
    Controls c;
    c.pedal = pedal; c.gear = gear; c.autoShift = true; c.brake = brake; c.ignition = ignition != 0;
    g->render(c, L, R, frames);
    Engine& e = g->engine();
    state[0] = e.rpm();
    state[1] = e.speed() * 3.6f;
    state[2] = (float)e.gear();
    state[3] = e.throttle();
    state[4] = e.plenumKpa();
    state[5] = e.torqueAvg();
    state[6] = (float)e.backfires();
    state[7] = e.crankDeg();
}

// 規格直接從 C++ 端讀，頁面不必重複一份：怠速、紅線、排氣量、缸數，接著每缸 {點火角, 集氣管}
EXPORT(es_spec) float* es_spec(int engine) {
    const EngineSpec& e = enginePresets()[engine];
    state[0] = e.idleRpm; state[1] = e.redline; state[2] = e.displacement() * 1e3f; state[3] = (float)e.cyl.size();
    for (size_t i = 0; i < e.cyl.size(); ++i) { state[4 + 2 * i] = e.cyl[i].fireDeg; state[5 + 2 * i] = (float)e.cyl[i].collector; }
    return state;
}
