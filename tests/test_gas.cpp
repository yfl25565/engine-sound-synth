// 以解析解驗證氣體求解器：管共振頻率、質量守恆、節流口流量
#include "../src/gas_network.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace es;

static int fails = 0;
static void check(const char* name, double got, double want, double tolPct) {
    const double err = 100.0 * std::fabs(got - want) / std::fabs(want);
    const bool ok = err <= tolPct;
    if (!ok) ++fails;
    std::printf("[%s] %-34s got %.5g  want %.5g  (%.2f%%)\n", ok ? "PASS" : "FAIL", name, got, want, err);
}

// 一端封閉一端開口的管：基頻 = c / 4(L + 0.6133a)，奇次諧波
// mdot0：平均流。熱管靜止時開口會吸進冷空氣而降低音速 (真實現象，但解析式沒有這項)，
// 運轉中的引擎有淨流出，因此熱管用小平均流驗證。
static void testQuarterWave(float T, float mdot0) {
    const float fs = 96000.0f, L = 0.8f, D = 0.045f;
    std::printf("-- 1/4 波長管, 氣溫 %.0f K\n", T);
    GasNetwork net(1.0f / fs);
    PipeDesc d; d.length = L; d.d0 = d.d1 = D; d.T0 = d.Twall = T; d.friction = 0.0f; d.vmax = 700.0f;
    const int p = net.addPipe(d);
    net.connectOpen(p, GasNetwork::Finish);
    net.finalize();
    const int N = 72000;
    std::vector<double> y(N);
    for (int i = 0; i < N; ++i) {
        net.reconstruct();
        const EndState e = net.endState(p, GasNetwork::Start);
        const float pulse = i >= 24000 && i < 24040 ? 0.002f * std::sin(kPi * (i - 24000) / 40.0f) : 0.0f;
        const float m = mdot0 * std::min(1.0f, i / 12000.0f) + pulse;
        net.setValveFlux(p, GasNetwork::Start, e, m, T);
        net.advance();
        y[i] = net.outlet(0).pOut;
    }
    double dc = 0; for (int i = 60000; i < N; ++i) dc += y[i] / (N - 60000);
    for (auto& v : y) v -= dc;
    auto peakNear = [&](double f0) {
        double best = 0, bf = 0;
        for (double f = f0 * 0.9; f < f0 * 1.1; f += 0.25) {
            double re = 0, im = 0; // 去平均後做單頻投影
            for (int i = 24200; i < N; ++i) { re += y[i] * std::cos(2 * M_PI * f * i / fs); im += y[i] * std::sin(2 * M_PI * f * i / fs); }
            if (re * re + im * im > best) { best = re * re + im * im; bf = f; }
        }
        return bf;
    };
    const double c = std::sqrt(1.33 * 287.0 * T);
    // 端修正由外部冷空氣決定：聲學質量 rho0*0.6133a/A，換算成管內等效長度要乘密度比
    const double Le = L + 0.6133 * D / 2 * (T / kTatm);
    check("quarter-wave f1 (Hz)", peakNear(c / (4 * Le)), c / (4 * Le), 0.5);
    check("quarter-wave f3 (Hz)", peakNear(3 * c / (4 * Le)), 3 * c / (4 * Le), 0.5);
}

// 封閉系統 (容積-管-容積) 質量守恆
static void testMass() {
    GasNetwork net(1.0f / 96000.0f);
    PipeDesc d; d.length = 0.6f; d.friction = 0.03f;
    const int a = net.addJunction(1e-3f, 900.0f, 1.33f, 900.0f, 0.0f);
    const int b = net.addJunction(1e-3f, 700.0f, 1.33f, 700.0f, 0.0f);
    const int p = net.addPipe(d);
    net.connectJunction(p, GasNetwork::Start, a);
    net.connectJunction(p, GasNetwork::Finish, b);
    net.finalize();
    net.addHeat(a, 300.0f);
    const double m0 = net.totalMass();
    double pa = 0, pb = 0; // 平方律阻尼下殘餘振盪衰減很慢 (~1/t)，因此比較時間平均
    for (int i = 0; i < 96000; ++i) {
        net.reconstruct(); net.advance();
        if (i >= 48000) { pa += net.junction(a).p; pb += net.junction(b).p; }
    }
    check("closed-system mass", net.totalMass(), m0, 0.1);
    check("mean pressure equalised", pa / 48000, pb / 48000, 0.2);
}

// 壅塞流量 = Cd A p0 / sqrt(RT) * sqrt(g)(2/(g+1))^((g+1)/2(g-1))
static void testOrifice() {
    EndState e; e.area = 0.01f; e.p = kPatm; e.T = 600; e.rho = e.p / (kGasR * e.T); e.w = 0; e.c = std::sqrt(1.33f * kGasR * e.T);
    const float A = 1e-4f, p0 = 4e5f, T0 = 1200;
    const double g = 1.33, phi = std::sqrt(g) * std::pow(2 / (g + 1), (g + 1) / (2 * (g - 1)));
    check("choked mass flow (kg/s)", solveOrifice(A, p0, T0, e), A * p0 / std::sqrt(287.0 * T0) * phi, 1.5);
    const double pr = 0.8, p1 = e.p / pr; // 亞音速，等熵公式
    const double sub = A * p1 / std::sqrt(287.0 * T0) * std::sqrt(2 * g / (g - 1) * (std::pow(pr, 2 / g) - std::pow(pr, (g + 1) / g)));
    check("subsonic mass flow (kg/s)", solveOrifice(A, (float)p1, T0, e), sub, 3.0);
}

int main() {
    testQuarterWave(kTatm, 0.0f); testQuarterWave(700.0f, 0.004f); testMass(); testOrifice();
    std::printf("%s\n", fails ? "FAILED" : "ALL PASS");
    return fails;
}
