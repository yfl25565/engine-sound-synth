// 引擎規格與排氣系統佈局
#include "engine.h"
#include <cmath>

namespace es {

static std::vector<CylinderSpec> firing(std::initializer_list<CylinderSpec> l) { return l; }

const std::vector<EngineSpec>& enginePresets() {
    static const std::vector<EngineSpec> P = [] {
        std::vector<EngineSpec> v;
        {   // 5.7L 十字曲軸 V8，點火 1-8-7-2-6-5-4-3。左排 1357 間隔 180/270/180/90 -> 低吼的「咕嚕」聲
            EngineSpec e;
            e.id = "v8"; e.name = "5.7L Cross-plane V8";
            e.bore = 0.0990f; e.stroke = 0.0921f; e.rod = 0.155f; e.compression = 10.4f;
            // 汽缸序：1..8；頭段刻意不等長 (鑄鐵/短尾頭段)
            e.cyl = firing({{0, 0, 0.62f}, {270, 1, 0.70f}, {630, 0, 0.55f}, {540, 1, 0.58f},
                            {450, 0, 0.60f}, {360, 1, 0.52f}, {180, 0, 0.72f}, {90, 1, 0.64f}});
            e.collectors = 2;
            e.ivo = 18; e.ivc = 62; e.evo = 62; e.evc = 16; e.vvt = 0;
            e.inFlowArea = 13.0e-4f; e.exFlowArea = 9.5e-4f;
            e.primaryD = 0.044f; e.runnerLen = 0.26f; e.runnerD = 0.046f;
            e.plenumVol = 6.0e-3f; e.throttleD = 0.078f; e.snorkelLen = 0.45f;
            e.idleRpm = 720; e.redline = 6300; e.inertia = 0.24f;
            e.exhaust = ExhaustStyle::CrossplaneDual; e.popiness = 0.55f; e.burnDeg = 58;
            e.vehicleMass = 1650; e.finalDrive = 3.55f; e.wheelR = 0.335f; e.gears = {2.97f, 2.07f, 1.43f, 1.0f, 0.84f};
            e.intakeGain = 0.55f; e.mechGain = 0.8f; e.masterGain = 1.33f;
            v.push_back(e);
        }
        {   // 4.5L 平面曲軸 V8：每排等間隔 180 度，像兩顆四缸疊起來，高轉尖嘯
            EngineSpec e;
            e.id = "v8flat"; e.name = "4.5L Flat-plane V8";
            e.bore = 0.0940f; e.stroke = 0.0810f; e.rod = 0.142f; e.compression = 12.5f;
            e.cyl = firing({{0, 0, 0.60f}, {90, 1, 0.61f}, {180, 0, 0.61f}, {270, 1, 0.60f},
                            {360, 0, 0.60f}, {450, 1, 0.60f}, {540, 0, 0.61f}, {630, 1, 0.61f}});
            e.collectors = 2;
            e.ivo = 26; e.ivc = 64; e.evo = 60; e.evc = 24; e.vvt = 34;
            e.inFlowArea = 15.0e-4f; e.exFlowArea = 10.5e-4f;
            e.primaryD = 0.043f; e.runnerLen = 0.22f; e.runnerD = 0.047f;
            e.plenumVol = 7.0e-3f; e.throttleD = 0.092f; e.snorkelLen = 0.35f;
            e.idleRpm = 1000; e.redline = 9000; e.inertia = 0.105f;
            e.exhaust = ExhaustStyle::FlatplaneSport; e.popiness = 0.8f; e.burnDeg = 52;
            e.vehicleMass = 1480; e.finalDrive = 4.6f; e.wheelR = 0.345f; e.gears = {3.08f, 2.19f, 1.63f, 1.29f, 1.03f, 0.84f};
            e.intakeGain = 0.8f; e.mechGain = 0.7f; e.masterGain = 1.00f;
            v.push_back(e);
        }
        {   // 2.0L 高轉直四，點火 1-3-4-2
            EngineSpec e;
            e.id = "i4"; e.name = "2.0L Inline-4";
            e.bore = 0.0870f; e.stroke = 0.0840f; e.rod = 0.153f; e.compression = 11.5f;
            e.cyl = firing({{0, 0, 0.66f}, {540, 0, 0.61f}, {180, 0, 0.60f}, {360, 0, 0.67f}});
            e.collectors = 1;
            e.ivo = 20; e.ivc = 60; e.evo = 55; e.evc = 18; e.vvt = 26;
            e.inFlowArea = 11.5e-4f; e.exFlowArea = 8.2e-4f;
            e.primaryD = 0.042f; e.runnerLen = 0.30f; e.runnerD = 0.044f;
            e.plenumVol = 3.2e-3f; e.throttleD = 0.064f; e.snorkelLen = 0.40f;
            e.idleRpm = 850; e.redline = 8200; e.inertia = 0.105f;
            e.exhaust = ExhaustStyle::InlineFour; e.popiness = 0.6f; e.burnDeg = 54;
            e.vehicleMass = 1230; e.finalDrive = 4.77f; e.wheelR = 0.31f; e.gears = {3.27f, 2.13f, 1.52f, 1.15f, 0.92f, 0.74f};
            e.intakeGain = 0.8f; e.mechGain = 0.8f; e.masterGain = 1.55f;
            v.push_back(e);
        }
        {   // 3.2L 直六，點火 1-5-3-6-2-4，前後三缸各一集氣管
            EngineSpec e;
            e.id = "i6"; e.name = "3.2L Inline-6";
            e.bore = 0.0870f; e.stroke = 0.0910f; e.rod = 0.139f; e.compression = 11.5f;
            e.cyl = firing({{0, 0, 0.52f}, {480, 0, 0.47f}, {240, 0, 0.44f}, {600, 1, 0.45f}, {120, 1, 0.48f}, {360, 1, 0.53f}});
            e.collectors = 2;
            e.ivo = 24; e.ivc = 60; e.evo = 58; e.evc = 20; e.vvt = 32;
            e.inFlowArea = 12.0e-4f; e.exFlowArea = 8.6e-4f;
            e.primaryD = 0.042f; e.runnerLen = 0.28f; e.runnerD = 0.046f;
            e.plenumVol = 6.0e-3f; e.throttleD = 0.082f; e.snorkelLen = 0.45f;
            e.idleRpm = 870; e.redline = 8000; e.inertia = 0.14f;
            e.exhaust = ExhaustStyle::InlineSixTwin; e.popiness = 0.6f; e.burnDeg = 54;
            e.vehicleMass = 1520; e.finalDrive = 3.62f; e.wheelR = 0.325f; e.gears = {4.23f, 2.53f, 1.67f, 1.23f, 1.0f, 0.83f};
            e.intakeGain = 0.9f; e.mechGain = 0.8f; e.masterGain = 1.32f;
            v.push_back(e);
        }
        {   // 1.7L 45 度共曲柄銷 V 型雙缸：間隔 315 / 405 度 ->「potato-potato」
            EngineSpec e;
            e.id = "vtwin"; e.name = "1.7L 45-degree V-Twin";
            e.bore = 0.0984f; e.stroke = 0.1111f; e.rod = 0.189f; e.compression = 9.6f;
            e.cyl = firing({{0, 0, 0.75f}, {405, 1, 0.50f}});
            e.collectors = 2;
            e.ivo = 14; e.ivc = 48; e.evo = 54; e.evc = 14; e.vvt = 0;
            e.inFlowArea = 10.5e-4f; e.exFlowArea = 8.0e-4f;
            e.primaryD = 0.044f; e.runnerLen = 0.12f; e.runnerD = 0.044f;
            e.plenumVol = 0.7e-3f; e.throttleD = 0.052f; e.snorkelLen = 0.15f;
            e.idleRpm = 880; e.redline = 5600; e.inertia = 0.26f;
            e.exhaust = ExhaustStyle::TwinPipes; e.popiness = 0.55f; e.burnDeg = 60;
            e.vehicleMass = 400; e.finalDrive = 2.9f; e.wheelR = 0.32f; e.gears = {3.34f, 2.30f, 1.72f, 1.39f, 1.18f, 1.0f};
            e.intakeGain = 0.6f; e.mechGain = 1.3f; e.masterGain = 1.23f;
            v.push_back(e);
        }
        {   // 6.5L 60 度 V12：四組三缸集氣管
            EngineSpec e;
            e.id = "v12"; e.name = "6.5L V12";
            e.bore = 0.0950f; e.stroke = 0.0764f; e.rod = 0.138f; e.compression = 11.8f;
            const float a[6] = {0, 480, 240, 600, 120, 360};
            for (int b = 0; b < 2; ++b)
                for (int i = 0; i < 6; ++i)
                    e.cyl.push_back({std::fmod(a[i] + 60.0f * b, 720.0f), b * 2 + (i >= 3 ? 1 : 0), 0.50f + 0.012f * ((i * 5 + b) % 4)});
            e.collectors = 4;
            e.ivo = 24; e.ivc = 62; e.evo = 58; e.evc = 22; e.vvt = 32;
            e.inFlowArea = 13.5e-4f; e.exFlowArea = 9.6e-4f;
            e.primaryD = 0.041f; e.runnerLen = 0.24f; e.runnerD = 0.045f;
            e.plenumVol = 9.0e-3f; e.throttleD = 0.108f; e.snorkelLen = 0.35f;
            e.idleRpm = 950; e.redline = 8500; e.inertia = 0.16f;
            e.exhaust = ExhaustStyle::V12Quad; e.popiness = 0.8f; e.burnDeg = 54;
            e.vehicleMass = 1700; e.finalDrive = 3.9f; e.wheelR = 0.35f; e.gears = {3.15f, 2.19f, 1.63f, 1.29f, 1.03f, 0.85f};
            e.intakeGain = 0.8f; e.mechGain = 0.7f; e.masterGain = 1.17f;
            v.push_back(e);
        }
        {   // 3.0L 賽車 V10，18000 rpm，5-1 直通排氣
            EngineSpec e;
            e.id = "v10race"; e.name = "3.0L Race V10";
            e.bore = 0.0970f; e.stroke = 0.0406f; e.rod = 0.111f; e.compression = 13.5f;
            const float a[5] = {0, 144, 288, 432, 576};
            for (int b = 0; b < 2; ++b)
                for (int i = 0; i < 5; ++i)
                    e.cyl.push_back({std::fmod(a[i] + 72.0f * b, 720.0f), b, 0.40f + 0.006f * ((i * 3 + b) % 3)});
            e.collectors = 2;
            e.ivo = 38; e.ivc = 70; e.evo = 66; e.evc = 36; e.vvt = 20;
            e.inFlowArea = 15.5e-4f; e.exFlowArea = 11.0e-4f;
            e.primaryD = 0.046f; e.runnerLen = 0.12f; e.runnerD = 0.050f;
            e.plenumVol = 10.0e-3f; e.throttleD = 0.120f; e.snorkelLen = 0.25f;
            e.idleRpm = 4500; e.redline = 18200; e.inertia = 0.028f;
            e.exhaust = ExhaustStyle::OpenRace; e.popiness = 0.9f; e.burnDeg = 46;
            e.vehicleMass = 640; e.finalDrive = 5.6f; e.wheelR = 0.33f; e.gears = {2.9f, 2.25f, 1.84f, 1.55f, 1.34f, 1.18f, 1.05f};
            e.intakeGain = 1.0f; e.mechGain = 0.2f; e.masterGain = 0.66f;
            v.push_back(e);
        }
        return v;
    }();
    return P;
}

const EngineSpec* findPreset(const std::string& id) {
    for (const auto& e : enginePresets()) if (e.id == id) return &e;
    return nullptr;
}

// ---- 排氣系統 ----
namespace {
struct Builder {
    GasNetwork& n;
    std::vector<int>& outs;
    int J(float vol, float T) { return n.addJunction(vol, T, 1.33f, T - 120.0f, 0.4f + vol * 200.0f); }
    int pipe(int a, int b, float L, float d0, float d1, float T, float absorb = 0, float side = 0) {
        PipeDesc p;
        p.length = L; p.d0 = d0; p.d1 = d1; p.T0 = T; p.Twall = T - 130.0f;
        p.vmax = T > 750.0f ? 1150.0f : (T > 600.0f ? 1000.0f : 900.0f);
        p.absorb = absorb; p.sideRatio = side; p.friction = absorb > 0 ? 0.06f : 0.034f;
        const int k = n.addPipe(p);
        n.connectJunction(k, GasNetwork::Start, a);
        if (b >= 0) n.connectJunction(k, GasNetwork::Finish, b);
        else outs.push_back(n.connectOpen(k, GasNetwork::Finish));
        return k;
    }
};
} // namespace

void Engine::buildExhaust() {
    Builder b{*net_, exOut_};
    auto& C = collectorJ_;
    constexpr float tiny = 0.12e-3f; // 接頭只留最小容積；零維大容積會變成低通濾波器，把高頻全吃掉
    for (int i = 0; i < spec_.collectors; ++i) C.push_back(b.J(0.22e-3f, 850.0f));
    // 膨脹室用一維大管徑管表示，腔內駐波讓中高頻分段通過，才有真實消音器的音色
    auto muffler = [&](int in, float L, float D, float T, float absorb) {
        const int out = b.J(tiny, T);
        b.pipe(in, out, L, D, D, T, absorb, 1.5f);
        return out;
    };
    switch (spec_.exhaust) {
    case ExhaustStyle::CrossplaneDual: { // 雙出 + H 管 + 膨脹式消音器
        int h[2];
        for (int i = 0; i < 2; ++i) { h[i] = b.J(tiny, 760.0f); b.pipe(C[i], h[i], 0.90f + 0.22f * i, 0.063f, 0.063f, 800.0f); }
        b.pipe(h[0], h[1], 0.40f, 0.034f, 0.034f, 700.0f);
        for (int i = 0; i < 2; ++i) {
            const int m = b.J(tiny, 660.0f);
            b.pipe(h[i], m, 0.85f - 0.05f * i, 0.063f, 0.060f, 720.0f);
            b.pipe(muffler(m, 0.36f, 0.135f, 640.0f, 0.7f), -1, 0.95f + 0.06f * i, 0.058f, 0.060f, 580.0f);
        }
        break;
    }
    case ExhaustStyle::FlatplaneSport: { // 短、直、輕度消音
        for (int i = 0; i < 2; ++i) {
            const int m = b.J(tiny, 740.0f);
            b.pipe(C[i], m, 0.70f + 0.03f * i, 0.060f, 0.064f, 820.0f);
            b.pipe(muffler(m, 0.30f, 0.125f, 700.0f, 1.8f), -1, 0.32f, 0.062f, 0.070f, 640.0f);
        }
        break;
    }
    case ExhaustStyle::InlineFour: { // 4-1、直通共鳴器、尾段膨脹室
        const int r = b.J(tiny, 720.0f), r2 = b.J(tiny, 680.0f), m = b.J(tiny, 600.0f);
        b.pipe(C[0], r, 0.95f, 0.058f, 0.058f, 800.0f);
        b.pipe(r, r2, 0.32f, 0.056f, 0.056f, 700.0f, 2.2f, 2.5f);
        b.pipe(r2, m, 1.25f, 0.057f, 0.057f, 660.0f);
        b.pipe(muffler(m, 0.35f, 0.145f, 600.0f, 1.6f), -1, 0.34f, 0.055f, 0.062f, 560.0f);
        break;
    }
    case ExhaustStyle::InlineSixTwin: { // 雙管並行，在後消音器匯合後雙出
        const int m = b.J(tiny, 640.0f);
        for (int i = 0; i < 2; ++i) {
            const int r = b.J(tiny, 720.0f);
            b.pipe(C[i], r, 0.85f + 0.05f * i, 0.052f, 0.052f, 800.0f);
            b.pipe(r, m, 1.35f, 0.052f, 0.052f, 680.0f, 0.25f, 2.0f);
        }
        const int o = muffler(m, 0.38f, 0.165f, 610.0f, 1.2f);
        for (int i = 0; i < 2; ++i) b.pipe(o, -1, 0.30f + 0.05f * i, 0.050f, 0.056f, 580.0f);
        break;
    }
    case ExhaustStyle::TwinPipes: { // 每缸獨立短管 + 小消音器
        for (int i = 0; i < 2; ++i) {
            const int m = b.J(tiny, 660.0f);
            b.pipe(C[i], m, 0.32f + 0.12f * i, 0.046f, 0.046f, 740.0f);
            b.pipe(muffler(m, 0.40f, 0.085f, 640.0f, 0.5f), -1, 0.12f, 0.046f, 0.050f, 620.0f);
        }
        break;
    }
    case ExhaustStyle::V12Quad: { // 每排 3-1 x2 再匯合
        for (int i = 0; i < 2; ++i) {
            const int y = b.J(tiny, 800.0f), m = b.J(tiny, 720.0f);
            b.pipe(C[i * 2], y, 0.42f, 0.050f, 0.052f, 850.0f);
            b.pipe(C[i * 2 + 1], y, 0.45f, 0.050f, 0.052f, 850.0f);
            b.pipe(y, m, 0.70f, 0.066f, 0.066f, 780.0f);
            b.pipe(muffler(m, 0.30f, 0.130f, 700.0f, 1.8f), -1, 0.35f, 0.064f, 0.074f, 660.0f);
        }
        break;
    }
    case ExhaustStyle::OpenRace: { // 5-1 接喇叭尾管，無消音器
        for (int i = 0; i < 2; ++i) b.pipe(C[i], -1, 0.42f, 0.066f, 0.082f, 900.0f);
        break;
    }
    }
}

} // namespace es
