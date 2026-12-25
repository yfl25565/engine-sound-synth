// 離線渲染：engine_render --engine v8 --scene drive --out v8.wav
#include "../src/engine_sound.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

using namespace es;

static void writeWav(const std::string& path, const std::vector<float>& L, const std::vector<float>& R, int rate) {
    std::ofstream f(path, std::ios::binary);
    auto u32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    auto u16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    const uint32_t n = (uint32_t)L.size() * 6;
    f.write("RIFF", 4); u32(36 + n); f.write("WAVEfmt ", 8); u32(16); u16(1); u16(2); u32(rate); u32(rate * 6); u16(6); u16(24);
    f.write("data", 4); u32(n);
    std::vector<char> buf; buf.reserve(n);
    for (size_t i = 0; i < L.size(); ++i)
        for (float x : {L[i], R[i]}) {
            const int v = (int)std::lrint(std::clamp(x, -1.0f, 1.0f) * 8388607.0f);
            buf.push_back((char)v); buf.push_back((char)(v >> 8)); buf.push_back((char)(v >> 16));
        }
    f.write(buf.data(), buf.size());
}

// 油門腳本：{時間, 踏板}，線性內插
static float curve(const std::vector<std::pair<float, float>>& k, float t) {
    if (t <= k.front().first) return k.front().second;
    for (size_t i = 1; i < k.size(); ++i)
        if (t < k[i].first) {
            const float u = (t - k[i - 1].first) / (k[i].first - k[i - 1].first);
            return k[i - 1].second + u * (k[i].second - k[i - 1].second);
        }
    return k.back().second;
}

int main(int argc, char** argv) {
    std::string engine = "v8", scene = "rev", out = "engine.wav", log;
    float seconds = 0, rate = 48000, hold = 0, pedalOpt = 1.0f, comp = 1.0f;
    int os = 2, seed = 1;
    Mix mix;
    bool list = argc < 2;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() -> const char* { if (i + 1 >= argc) { std::fprintf(stderr, "%s 缺少參數\n", a.c_str()); std::exit(2); } return argv[++i]; };
        if (a == "--engine") engine = val();
        else if (a == "--scene") scene = val();
        else if (a == "--out") out = val();
        else if (a == "--seconds") seconds = (float)std::atof(val());
        else if (a == "--rate") rate = (float)std::atof(val());
        else if (a == "--oversample") os = std::atoi(val());
        else if (a == "--rpm") hold = (float)std::atof(val());
        else if (a == "--pedal") pedalOpt = (float)std::atof(val());
        else if (a == "--seed") seed = std::atoi(val());
        else if (a == "--compressor") comp = (float)std::atof(val());
        else if (a == "--exhaust") mix.exhaust = (float)std::atof(val());
        else if (a == "--intake") mix.intake = (float)std::atof(val());
        else if (a == "--mech") mix.mechanical = (float)std::atof(val());
        else if (a == "--room") mix.room = (float)std::atof(val());
        else if (a == "--log") log = val();
        else if (a == "--list" || a == "--help" || a == "-h") list = true;
        else { std::fprintf(stderr, "不認得的參數：%s\n", a.c_str()); return 2; }
    }
    if (list) {
        std::printf("用法: engine_render --engine <id> --scene <idle|rev|drive|hold> --out file.wav\n"
                    "      [--seconds s] [--rate 48000] [--oversample 2] [--seed n]\n"
                    "      [--rpm n --pedal 0..1]              (hold 場景：測功機定轉速)\n"
                    "      [--exhaust g] [--intake g] [--mech g] [--room g] [--compressor 0..1] [--log file.csv]\n\n引擎:\n");
        for (const auto& e : enginePresets()) std::printf("  %-8s %s\n", e.id.c_str(), e.name.c_str());
        return 0;
    }
    const EngineSpec* sp = findPreset(engine);
    if (!sp) { std::fprintf(stderr, "沒有這款引擎：%s (用 --list 查看)\n", engine.c_str()); return 2; }

    EngineSound snd(*sp, rate, os, (uint32_t)seed);
    snd.mix = mix; snd.compressor = comp;
    std::vector<std::pair<float, float>> ped;
    float dur;
    if (scene == "idle") { ped = {{0, 0}}; dur = 8; }
    else if (scene == "rev") {
        ped = {{0, 0}, {3.0f, 0}, {3.1f, 0.45f}, {3.45f, 0.45f}, {3.55f, 0}, {5.2f, 0}, {5.28f, 0.7f}, {5.65f, 0.7f}, {5.72f, 0},
               {7.6f, 0}, {7.7f, 1}, {9.6f, 1}, {9.7f, 0}, {14, 0}};
        dur = 14;
    } else if (scene == "drive") {
        ped = {{0, 0}, {1.5f, 0}, {1.9f, 0.6f}, {2.6f, 1}, {15.0f, 1}, {15.15f, 0}, {22, 0}};
        dur = 22;
    } else if (scene == "hold") { ped = {{0, pedalOpt}}; dur = 4; snd.engine().holdRpm(hold > 0 ? hold : 3000); }
    else { std::fprintf(stderr, "沒有這個場景：%s\n", scene.c_str()); return 2; }
    if (seconds > 0) dur = seconds;

    std::ofstream lf;
    if (!log.empty()) { lf.open(log); lf << "t,rpm,pedal,gear,kmh,map_kpa,torque,residual,misfires,backfires\n"; }
    const int total = (int)(dur * rate), blk = 64, warm = (int)(2.0f * rate);
    std::vector<float> L(total), R(total), tmp(blk * 2);
    Controls c;
    for (int i = 0; i < warm; i += blk) { c.pedal = scene == "hold" ? pedalOpt : 0; snd.render(c, tmp.data(), tmp.data() + blk, blk); }
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < total; i += blk) {
        const float t = i / rate;
        c.pedal = curve(ped, t);
        if (scene == "drive") { c.autoShift = true; c.gear = t > 1.6f ? 1 : 0; c.brake = t > 17.0f ? 0.35f : 0.0f; }
        snd.render(c, &L[i], &R[i], std::min(blk, total - i));
        if (lf && (i / blk) % 8 == 0) {
            Engine& e = snd.engine();
            lf << t << ',' << e.rpm() << ',' << c.pedal << ',' << e.gear() << ',' << e.speed() * 3.6f << ',' << e.plenumKpa() << ','
               << e.torqueAvg() << ',' << e.residual() << ',' << e.misfires() << ',' << e.backfires() << '\n';
        }
    }
    const double cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    float pk = 0; for (int i = 0; i < total; ++i) pk = std::max({pk, std::fabs(L[i]), std::fabs(R[i])});
    if (comp <= 0.0f && pk > 0) for (int i = 0; i < total; ++i) { L[i] *= 0.9f / pk; R[i] *= 0.9f / pk; }
    writeWav(out, L, R, (int)rate);
    std::printf("%s: %s, %.1fs, peak %.2f, %d cells, CPU %.2fs (%.1fx realtime)\n", out.c_str(), sp->name.c_str(), dur, pk,
                snd.engine().net().cellCount(), cpu, dur / cpu);
}
