// 整機測試：每款引擎在不同取樣率下跑完「怠速 - 全油門 - 收油」，檢查數值穩定與物理合理性
#include "../src/engine_sound.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
using namespace es;

// -ffast-math 會讓編譯器把 isfinite 當成恆真，因此直接檢查位元
static bool finite(float x) { uint32_t b; std::memcpy(&b, &x, 4); return (b & 0x7f800000u) != 0x7f800000u; }

int main(int argc, char** argv) {
    const float only = argc > 1 ? (float)std::atof(argv[1]) : 0.0f; // 可指定單一取樣率，方便平行執行
    int fails = 0;
    for (float rate : {24000.0f, 32000.0f, 44100.0f, 48000.0f}) {
        if (only > 0.0f && rate != only) continue;
        for (const EngineSpec& sp : enginePresets()) {
            EngineSound s(sp, rate, 1, 7);
            std::vector<float> l(64), r(64);
            bool ok = true;
            float peak = 0, idleSum = 0, top = 0, wotTq = 0;
            int idleN = 0, misIdle0 = 0, mis = 0;
            auto run = [&](float sec, float pedal, auto&& each) {
                Controls c; c.pedal = pedal;
                for (int i = 0; i < (int)(sec * rate / 64); ++i) {
                    s.render(c, l.data(), r.data(), 64);
                    for (int k = 0; k < 64; ++k) { ok &= finite(l[k]) && finite(r[k]); peak = std::max(peak, std::max(std::fabs(l[k]), std::fabs(r[k]))); }
                    each();
                }
            };
            run(2.0f, 0, [] {});
            misIdle0 = s.engine().misfires();
            run(1.5f, 0, [&] { idleSum += s.engine().rpm(); ++idleN; });
            mis = s.engine().misfires() - misIdle0;
            run(1.2f, 1, [&] { top = std::max(top, s.engine().rpm()); });
            s.engine().holdRpm(0.7f * sp.redline);
            run(0.6f, 1, [] {});
            wotTq = s.engine().torqueAvg() / (sp.displacement() * 1e3f);
            s.engine().holdRpm(0);
            run(0.8f, 0, [] {});
            const float idle = idleSum / idleN;
            const bool pass = ok && peak <= 1.0f && idle > 0.8f * sp.idleRpm && idle < 1.35f * sp.idleRpm
                && top > 0.95f * sp.redline && top < 1.06f * sp.redline && wotTq > 55 && wotTq < 135 && mis <= 6;
            std::printf("[%s] %5.0f Hz %-8s idle %5.0f (目標 %5.0f)  極速 %5.0f / 紅線 %5.0f  %3.0f Nm/L  失火 %d  peak %.2f%s\n",
                        pass ? "PASS" : "FAIL", rate, sp.id.c_str(), idle, sp.idleRpm, top, sp.redline, wotTq, mis, peak, ok ? "" : "  NaN/Inf!");
            fails += !pass;
        }
    }
    return fails;
}
