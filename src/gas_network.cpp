#include "gas_network.h"
#include <algorithm>
#include <cmath>

#if defined(__clang__)
#define ES_VEC _Pragma("clang loop vectorize(enable) interleave(enable)")
#elif defined(__GNUC__)
#define ES_VEC _Pragma("GCC ivdep")
#else
#define ES_VEC
#endif
#if defined(_MSC_VER)
#define ES_RESTRICT __restrict
#else
#define ES_RESTRICT __restrict__
#endif

namespace es {

static inline float sq(float x) { return x * x; }

// 節流口質量流用 ISO 6358 橢圓近似：
//   m = K * sqrt(1 - ((pr - b)/(1 - b))^2)，pr < b 時壅塞 m = K
// 管端壓力沿特徵線與流量成線性，代入後是一元二次方程，可以直接解，
// 不需要疊代，氣門全開或兩側壓力相等時也不會震盪。
float solveOrifice(float area, float pVol, float TVol, const EndState& e) {
    if (area <= 1e-8f) return 0.0f;
    constexpr float b = 0.54f, phi = 0.678f;
    const float z = e.rho * e.c;
    const float pStill = std::max(e.p - z * e.w, 0.1f * kPatm); // 流量為零時的管端壓力
    const bool intoPipe = pVol > pStill;
    const float P0 = intoPipe ? pVol : pStill;
    const float D0 = intoPipe ? pStill : pVol;
    const float T0 = intoPipe ? TVol : e.T;
    const float K = area * P0 * phi / std::sqrt(kGasR * T0);
    const float rhoF = intoPipe ? pStill / (kGasR * TVol) : e.rho;
    const float a1 = z / (std::max(rhoF, 0.05f) * e.area);
    const float beta = (D0 / P0 - b) / (1.0f - b);
    const float k = a1 / P0 / (1.0f - b) * K;
    float m;
    if (beta + k < 0.0f) m = K; // 壅塞
    else m = K * (std::sqrt(std::max(1.0f + k * k - beta * beta, 0.0f)) - k * beta) / (1.0f + k * k);
    // 管內流速不超過音速
    const float mMax = 0.95f * e.c * e.area * (intoPipe ? std::max(rhoF, 0.05f) * std::max(1.0f, P0 / e.p * 0.6f) : e.rho);
    m = std::min(m, mMax);
    return intoPipe ? m : -m;
}

int GasNetwork::addJunction(float volume, float T0, float gamma, float Twall, float hA) {
    Junction j{};
    j.volume = volume; j.gamma = gamma; j.Twall = Twall; j.hA = hA;
    j.T = T0; j.p = kPatm; j.rho = kPatm / (kGasR * T0);
    j.mass = j.rho * volume;
    j.energy = kPatm * volume / (gamma - 1.0f);
    junctions_.push_back(j);
    return (int)junctions_.size() - 1;
}

int GasNetwork::addPipe(const PipeDesc& d) {
    Pipe pp;
    pp.desc = d;
    const float dxMin = std::max(d.vmax * dt_ / 0.85f, 0.010f);
    pp.n = std::max(4, (int)std::floor(d.length / dxMin));
    pp.dx = d.length / pp.n;
    if (pp.dx < dxMin) pp.dx = dxMin; // 極短管：寧可略長也要維持穩定
    pp.start = 0;
    pipes_.push_back(pp);
    return (int)pipes_.size() - 1;
}

void GasNetwork::connectJunction(int pipe, End end, int junction) {
    pipes_[pipe].bc[end] = {EndBC::Junc, junction, -1.0f};
}

int GasNetwork::connectOpen(int pipe, End end) {
    Outlet o;
    const PipeDesc& d = pipes_[pipe].desc;
    o.pipe = pipe; o.end = end;
    o.radius = 0.5f * (end == Start ? d.d0 : d.d1);
    o.area = kPi * sq(o.radius);
    // 無凸緣開口管：Z = rho c [ (ka)^2/4 + j 0.6133 ka ]，用 R//L 逼近
    o.R = 1.504f * kRhoAir * kCAir / o.area;
    o.L = 0.6133f * kRhoAir * o.radius / o.area;
    outlets_.push_back(o);
    pipes_[pipe].bc[end] = {EndBC::Open, (int)outlets_.size() - 1, -1.0f};
    return (int)outlets_.size() - 1;
}

void GasNetwork::setRestriction(int pipe, End end, float area) { pipes_[pipe].bc[end].restriction = area; }

void GasNetwork::finalize() {
    int total = 1;
    for (auto& pp : pipes_) { pp.start = total + 2; total += pp.n + 4; } // 每端兩格 ghost
    total += 3;
    total = (total + 15) & ~15;
    for (V* v : {&rho_, &mom_, &ene_, &u_, &p_, &area_, &areaF_, &dAreaF_, &lam_, &gm1_, &gam_, &igm1_,
                 &lamA_, &cmax_, &eMaxK_, &eMin_, &c_, &smooth_, &fricK_, &heatK_, &Tw_,
                 &absK_, &sideK_, &pSide_, &rl_, &ul_, &pl_, &rr_, &ur_, &pr_, &fm_, &fp_, &fe_})
        v->assign(total, 0.0f);
    // 管子之間的 ghost 格填入靜止大氣，讓主迴圈可以無分支地掃過整段陣列
    for (int i = 0; i < total; ++i) {
        rho_[i] = kRhoAir; p_[i] = kPatm; ene_[i] = kPatm / 0.33f;
        area_[i] = areaF_[i] = 1e-3f; lam_[i] = 0.0f; gm1_[i] = 0.33f; gam_[i] = 1.33f; Tw_[i] = kTatm; pSide_[i] = kPatm;
    }
    for (auto& pp : pipes_) {
        const PipeDesc& d = pp.desc;
        for (int k = -2; k <= pp.n + 1; ++k) {
            const int i = pp.start + k;
            const float x = std::clamp((k + 0.5f) / pp.n, 0.0f, 1.0f);
            const float dia = d.d0 + (d.d1 - d.d0) * x;
            const float xf = std::clamp((float)k / pp.n, 0.0f, 1.0f);
            area_[i] = 0.25f * kPi * sq(dia);
            areaF_[i] = 0.25f * kPi * sq(d.d0 + (d.d1 - d.d0) * xf);
            gam_[i] = d.gamma; gm1_[i] = d.gamma - 1.0f;
            rho_[i] = kPatm / (kGasR * d.T0);
            ene_[i] = kPatm / gm1_[i];
            Tw_[i] = d.Twall;
            if (k < 0 || k >= pp.n) continue;
            lam_[i] = dt_ / pp.dx;
            smooth_[i] = (k > 0 && k < pp.n - 1) ? 1.0f : 0.0f; // 端點格固定用限制器版本
            fricK_[i] = 0.5f * d.friction / dia * dt_;
            // Reynolds 類比：熱傳與摩擦成正比 (脈動流實測約為穩態的 1.5~2 倍)
            heatK_[i] = 1.8f * d.friction / 8.0f * 4.0f / dia * dt_ * d.gamma / gm1_[i] * kGasR;
            if (d.absorb > 0.0f) {
                const float c = std::sqrt(d.gamma * kGasR * 0.5f * (d.T0 + d.Twall));
                absK_[i] = 2.0f * d.absorb * c * dt_;
                sideK_[i] = absK_[i] / std::max(d.sideRatio, 0.5f);
                absCells_.push_back(i);
            }
        }
        areaF_[pp.start + pp.n] = 0.25f * kPi * sq(d.d1);
    }
    for (int i = 0; i < total; ++i) {
        igm1_[i] = 1.0f / gm1_[i];
        lamA_[i] = lam_[i] / area_[i];
        cmax_[i] = lam_[i] > 0.0f ? 0.97f / lam_[i] : 1e4f;
        eMaxK_[i] = 1.0f / (gam_[i] * gm1_[i]);
        eMin_[i] = 4e3f / gm1_[i];
        c_[i] = kCAir;
        if (i + 1 < total) dAreaF_[i] = lam_[i] > 0.0f ? areaF_[i + 1] - areaF_[i] : 0.0f;
    }
    // 接頭容積至少要有一格大小，否則顯式積分會不穩
    std::vector<float> vmin(junctions_.size(), 0.0f);
    for (auto& pp : pipes_)
        for (int e = 0; e < 2; ++e)
            if (pp.bc[e].kind == EndBC::Junc)
                vmin[pp.bc[e].index] += 1.3f * pp.dx * 0.25f * kPi * sq(e == 0 ? pp.desc.d0 : pp.desc.d1);
    for (size_t j = 0; j < junctions_.size(); ++j) {
        Junction& J = junctions_[j];
        if (J.volume < vmin[j]) {
            const float s = vmin[j] / J.volume;
            J.volume *= s; J.mass *= s; J.energy *= s;
        }
    }
    jm_.assign(junctions_.size(), 0.0f);
    je_.assign(junctions_.size(), 0.0f);
    pend_.reserve(2 * pipes_.size()); // 之後每步都不再配置記憶體，可安全用在音訊執行緒
}

double GasNetwork::totalMass() const {
    double m = 0.0;
    for (const auto& pp : pipes_)
        for (int i = pp.start; i < pp.start + pp.n; ++i) m += (double)rho_[i] * area_[i] * pp.dx;
    for (const auto& J : junctions_) m += J.mass;
    return m;
}

static inline float mcLimiter(float a, float b) {
    // monotonized-central 斜率限制器，無分支寫法
    const float s = 0.5f * (a + b);
    const float m = 2.0f * std::min(std::fabs(a), std::fabs(b));
    const float mag = std::min(std::fabs(s), m);
    return (a * b > 0.0f) ? (s > 0.0f ? mag : -mag) : 0.0f;
}

void GasNetwork::reconstruct() {
    const int n = (int)rho_.size();
    float* ES_RESTRICT rho = rho_.data(); float* ES_RESTRICT mom = mom_.data(); float* ES_RESTRICT ene = ene_.data();
    float* ES_RESTRICT u = u_.data(); float* ES_RESTRICT p = p_.data();
    const float* ES_RESTRICT gm1 = gm1_.data(); const float* ES_RESTRICT gam = gam_.data();
    const float* ES_RESTRICT lam = lam_.data(); float* ES_RESTRICT ca = c_.data();
    ES_VEC
    for (int i = 0; i < n; ++i) {
        const float ir = 1.0f / rho[i], ui = mom[i] * ir;
        const float pi = gm1[i] * (ene[i] - 0.5f * mom[i] * ui);
        u[i] = ui; p[i] = pi;
        ca[i] = std::sqrt(gam[i] * pi * ir);
    }
    // ghost 格線性外插，讓端點格也保持二階
    for (auto& pp : pipes_) {
        const int a = pp.start, b = pp.start + pp.n - 1;
        auto ext = [&](int g, int g2, int i0, int i1) {
            rho[g] = rho[g2] = std::max(2.0f * rho[i0] - rho[i1], 0.5f * rho[i0]);
            u[g] = u[g2] = 2.0f * u[i0] - u[i1];
            p[g] = p[g2] = std::max(2.0f * p[i0] - p[i1], 0.5f * p[i0]);
            ca[g] = ca[g2] = ca[i0];
        };
        ext(a - 1, a - 2, a, a + 1);
        ext(b + 1, b + 2, b, b - 1);
    }
    float* ES_RESTRICT rl = rl_.data(); float* ES_RESTRICT ul = ul_.data(); float* ES_RESTRICT pl = pl_.data();
    float* ES_RESTRICT rr = rr_.data(); float* ES_RESTRICT ur = ur_.data(); float* ES_RESTRICT pr = pr_.data();
    const float* ES_RESTRICT sm = smooth_.data();
    // 平滑區：5 階空間重建 + 沿時間步的 Taylor 平均 (到 4 階)，讓高頻聲波走過數公尺的管子仍不失真。
    // 激波 / 溫度接觸面附近：退回有 MC 限制器的 MUSCL-Hancock，避免過衝。
    // 只用二階時，4 kHz 在管內每公尺會多損失約 7 dB，聽起來像隔著棉被。
    ES_VEC
    for (int i = 2; i < n - 2; ++i) {
        const float h = 0.5f * lam[i];
        const float r0 = rho[i], u0 = u[i], p0 = p[i], ir = 1.0f / r0;
        // --- 限制器版本 ---
        const float dr = mcLimiter(r0 - rho[i - 1], rho[i + 1] - r0);
        const float du = mcLimiter(u0 - u[i - 1], u[i + 1] - u0);
        const float dp = mcLimiter(p0 - p[i - 1], p[i + 1] - p0);
        const float r2 = r0 - h * (u0 * dr + r0 * du);
        const float u2 = u0 - h * (u0 * du + dp * ir);
        const float p2 = p0 - h * (u0 * dp + gam[i] * p0 * du);
        // --- 高階版本 ---
        // 左右面值 = 偶部 +- 奇部，兩面共用同一組差分，省下約一半運算：
        //   面值 E +- O，面上 1 階導數 S +- Q，2 階導數 2(Q +- C)
        const float rP = rho[i + 1] + rho[i - 1], rM = rho[i + 1] - rho[i - 1], rA = rho[i + 2] + rho[i - 2], rB = rho[i + 2] - rho[i - 2];
        const float uP = u[i + 1] + u[i - 1], uM = u[i + 1] - u[i - 1], uA = u[i + 2] + u[i - 2], uB = u[i + 2] - u[i - 2];
        const float pP = p[i + 1] + p[i - 1], pM = p[i + 1] - p[i - 1], pA = p[i + 2] + p[i - 2], pB = p[i + 2] - p[i - 2];
        constexpr float e0 = 47.0f / 60.0f, e1 = 7.0f / 60.0f, e2 = -0.5f / 60.0f, o1 = 20.0f / 60.0f, o2 = -2.5f / 60.0f;
        constexpr float s1 = 8.0f / 12.0f, s2 = -1.0f / 12.0f;
        const float gp = gam[i] * p0, cc = gp * ir, uu = u0 * u0, q = uu + cc; // q = A^2 的對角元素
        const float l2 = lam[i] * lam[i], t3 = l2 * cc * (1.0f / 6.0f), t2 = l2 * (1.0f / 3.0f);
        const float w1 = s1 - 0.5f * t3, w2 = s2 + 0.25f * t3;                 // S 加上時間 4 階修正 t3*C
        const float rS = w1 * rM + w2 * rB, uS = w1 * uM + w2 * uB, pS = w1 * pM + w2 * pB;
        const float rQ = 0.5f * rP - r0, uQ = 0.5f * uP - u0, pQ = 0.5f * pP - p0;
        const float rC = 0.25f * rB - 0.5f * rM, uC = 0.25f * uB - 0.5f * uM, pC = 0.25f * pB - 0.5f * pM;
        const float a2 = 2.0f * u0 * r0, a3 = 2.0f * u0 * ir, a4 = 2.0f * u0 * gp;
        // 偶部 = E - h A S + t2 A^2 Q；奇部 = O - h A Q + t2 A^2 C
        const float rE = e0 * r0 + e1 * rP + e2 * rA - h * (u0 * rS + r0 * uS) + t2 * (uu * rQ + a2 * uQ + pQ);
        const float uE = e0 * u0 + e1 * uP + e2 * uA - h * (u0 * uS + ir * pS) + t2 * (q * uQ + a3 * pQ);
        const float pE = e0 * p0 + e1 * pP + e2 * pA - h * (u0 * pS + gp * uS) + t2 * (q * pQ + a4 * uQ);
        const float rO = o1 * rM + o2 * rB - h * (u0 * rQ + r0 * uQ) + t2 * (uu * rC + a2 * uC + pC);
        const float uO = o1 * uM + o2 * uB - h * (u0 * uQ + ir * pQ) + t2 * (q * uC + a3 * pC);
        const float pO = o1 * pM + o2 * pB - h * (u0 * pQ + gp * uQ) + t2 * (q * pC + a4 * uC);
        // --- 激波 / 接觸面感測器 ---
        // |Q|/p > ~0.8% 開始過渡，> ~2% 完全改用限制器 (密度放寬 3 倍)
        const float sense = std::max(std::fabs(pQ) * gam[i] / cc, 0.33f * std::fabs(rQ)) * ir; // gam/cc*ir = 1/p
        const float f = sm[i] * std::max(0.0f, std::min(1.0f, 1.67f - 83.0f * sense));
        const float rc = r2 + f * (rE - r2), rd = 0.5f * dr + f * (rO - 0.5f * dr);
        const float uc = u2 + f * (uE - u2), ud = 0.5f * du + f * (uO - 0.5f * du);
        const float pc = p2 + f * (pE - p2), pd = 0.5f * dp + f * (pO - 0.5f * dp);
        rl[i] = std::max(rc - rd, 0.02f); rr[i] = std::max(rc + rd, 0.02f);
        ul[i] = uc - ud;                  ur[i] = uc + ud;
        pl[i] = std::max(pc - pd, 2e3f);  pr[i] = std::max(pc + pd, 2e3f);
    }
}

EndState GasNetwork::endState(int pipe, End end) const {
    const Pipe& pp = pipes_[pipe];
    const int i = end == Start ? pp.start : pp.start + pp.n - 1;
    EndState e;
    e.rho = end == Start ? rl_[i] : rr_[i];
    e.w = end == Start ? ul_[i] : -ur_[i];
    e.p = end == Start ? pl_[i] : pr_[i];
    e.c = std::sqrt(pp.desc.gamma * e.p / e.rho);
    e.T = e.p / (kGasR * e.rho);
    e.area = areaF_[end == Start ? pp.start : pp.start + pp.n];
    return e;
}

void GasNetwork::setEndFlux(int pipe, End end, float mIn, float momentumA, float hIn) {
    const Pipe& pp = pipes_[pipe];
    const int f = end == Start ? pp.start : pp.start + pp.n;
    const float s = end == Start ? 1.0f : -1.0f;
    fm_[f] = s * mIn; fp_[f] = momentumA; fe_[f] = s * hIn;
}

void GasNetwork::setValveFlux(int pipe, End end, const EndState& e, float m, float TUp) {
    const float g = pipes_[pipe].desc.gamma, cp = g / (g - 1.0f) * kGasR;
    const float T = m > 0.0f ? TUp : e.T;
    const float rhoF = std::max(m > 0.0f ? e.p / (kGasR * TUp) : e.rho, 0.05f);
    const float w = std::clamp(m / (rhoF * e.area), -e.c, e.c);
    const float pf = std::max(e.p + e.rho * e.c * (w - e.w), 5e3f);
    const float h = m > 0.0f ? cp * T : cp * e.T + 0.5f * w * w;
    pend_.push_back({pipe, end, m, pf * e.area + m * w, m * h});
    pipes_[pipe].fluxSet[end] = true;
}

void GasNetwork::solveJunctionEnd(Pipe& pp, int pipe, End end) {
    const EndBC& bc = pp.bc[end];
    Junction& J = junctions_[bc.index];
    const EndState e = endState(pipe, end);
    const float g = pp.desc.gamma, cp = g / (g - 1.0f) * kGasR;
    const float z = e.rho * e.c;
    float w, pf, m, h;
    if (bc.restriction >= 0.0f && bc.restriction < 0.95f * e.area) {
        m = solveOrifice(bc.restriction, J.p, J.T, e);
        const float rhoF = std::max(m > 0.0f ? e.p / (kGasR * J.T) : e.rho, 0.05f);
        w = m / (rhoF * e.area);
        pf = e.p + z * (w - e.w);
    } else {
        const float w0 = e.w + (J.p - e.p) / z;
        if (w0 > 0.0f) { // 由容積流入管：入口加速壓降 1/2 rho w^2
            w = (-z + std::sqrt(z * z + 2.0f * J.rho * z * w0)) / J.rho;
        } else {
            w = w0;
        }
        w = std::clamp(w, -0.98f * e.c, 0.98f * e.c);
        pf = e.p + z * (w - e.w);
        const float rhoF = w > 0.0f ? J.rho * (1.0f + (pf / J.p - 1.0f) / g) : e.rho * (1.0f + (pf / e.p - 1.0f) / g);
        m = std::max(rhoF, 0.05f) * w * e.area;
    }
    pf = std::max(pf, 5e3f);
    h = m > 0.0f ? cp * J.T : cp * e.T + 0.5f * w * w;
    setEndFlux(pipe, end, m, pf * e.area + m * w, m * h);
    jm_[bc.index] -= m;
    // 接頭與管的 gamma 可能不同，用溫度換算焓以保持溫度連續
    const float cpJ = J.gamma / (J.gamma - 1.0f) * kGasR;
    je_[bc.index] -= m * h * (cpJ / cp);
}

void GasNetwork::solveOpenEnd(int oi) {
    Outlet& o = outlets_[oi];
    const EndState e = endState(o.pipe, o.end);
    const float g = pipes_[o.pipe].desc.gamma, cp = g / (g - 1.0f) * kGasR;
    const float z = e.rho * e.c, A = e.area;
    float pf = (kPatm + o.R * (A * (e.p / z - e.w) - o.flowL)) / (1.0f + o.R * A / z);
    float w = e.w + (pf - e.p) / z;
    if (w > 0.0f) { // 吸入：入口損失
        w = (-z + std::sqrt(z * z + 2.0f * kRhoAir * z * w)) / kRhoAir;
    }
    w = std::clamp(w, -0.98f * e.c, 0.98f * e.c);
    const float pWall = std::max(e.p + z * (w - e.w), 5e3f);
    const float rhoF = w > 0.0f ? kRhoAir : std::max(e.rho * (1.0f + (pWall / e.p - 1.0f) / g), 0.05f);
    const float m = rhoF * w * A;
    const float h = w > 0.0f ? cp * kTatm : cp * e.T + 0.5f * w * w;
    setEndFlux(o.pipe, o.end, m, pWall * A + m * w, m * h);
    o.pOut = o.R * (-A * w - o.flowL);
    o.flowL += dt_ * o.pOut / o.L;
    o.velocity = -w;
}

void GasNetwork::advance() {
    const int n = (int)rho_.size();
    const float* ES_RESTRICT rl = rl_.data(); const float* ES_RESTRICT ul = ul_.data(); const float* ES_RESTRICT pl = pl_.data();
    const float* ES_RESTRICT rr = rr_.data(); const float* ES_RESTRICT ur = ur_.data(); const float* ES_RESTRICT pr = pr_.data();
    const float* ES_RESTRICT gm1 = gm1_.data(); const float* ES_RESTRICT igm1 = igm1_.data();
    const float* ES_RESTRICT af = areaF_.data(); const float* ES_RESTRICT ca = c_.data();
    float* ES_RESTRICT fm = fm_.data(); float* ES_RESTRICT fp = fp_.data(); float* ES_RESTRICT fe = fe_.data();
    // 內部面 HLLC 通量；面 i 位於格 i-1 與 i 之間
    ES_VEC
    for (int i = 3; i < n - 2; ++i) {
        const float rL = rr[i - 1], uL = ur[i - 1], pL = pr[i - 1];
        const float rR = rl[i], uR = ul[i], pR = pl[i];
        // 波速用格心音速估計即可 (只影響極少量耗散)，省下每面兩次開根號
        const float ig = igm1[i];
        const float sL = std::min(std::min(uL - ca[i - 1], uR - ca[i]), -1.0f);
        const float sR = std::max(std::max(uL + ca[i - 1], uR + ca[i]), 1.0f);
        const float qL = rL * (sL - uL), qR = rR * (sR - uR);           // qL < 0 < qR
        const float sM = (pR - pL + qL * uL - qR * uR) / (qL - qR);     // 接觸面速度
        const bool left = sM >= 0.0f;
        const float r = left ? rL : rR, u = left ? uL : uR, p = left ? pL : pR;
        const float s = left ? sL : sR, q = left ? qL : qR;
        const float m = r * u, e = p * ig + 0.5f * m * u;
        const float inv = 1.0f / (s - sM);
        const float ps = p + q * (sM - u);                              // 星區壓力
        const float rs = q * inv;                                       // 星區密度
        const float es = (e * (s - u) - p * u + ps * sM) * inv;
        const float a = af[i];
        fm[i] = a * (m + s * (rs - r));
        fp[i] = a * (m * u + p + s * (rs * sM - m));
        fe[i] = a * ((e + p) * u + s * (es - e));
    }
    // 管端通量
    for (size_t j = 0; j < junctions_.size(); ++j) jm_[j] = je_[j] = 0.0f;
    for (int k = 0; k < (int)pipes_.size(); ++k)
        for (int e = 0; e < 2; ++e)
            if (pipes_[k].bc[e].kind == EndBC::Junc) solveJunctionEnd(pipes_[k], k, (End)e);
            else if (pipes_[k].bc[e].kind == EndBC::Valve && !pipes_[k].fluxSet[e]) setValveFlux(k, (End)e, endState(k, (End)e), 0.0f, kTatm); // 未指定 = 封閉端
    for (int o = 0; o < (int)outlets_.size(); ++o) solveOpenEnd(o);
    for (const auto& q : pend_) { setEndFlux(q.pipe, q.end, q.m, q.mom, q.h); pipes_[q.pipe].fluxSet[q.end] = false; }
    pend_.clear();

    float* ES_RESTRICT rho = rho_.data(); float* ES_RESTRICT mom = mom_.data(); float* ES_RESTRICT ene = ene_.data();
    const float* ES_RESTRICT p = p_.data(); const float* ES_RESTRICT la = lamA_.data(); const float* ES_RESTRICT daf = dAreaF_.data();
    const float* ES_RESTRICT fk = fricK_.data(); const float* ES_RESTRICT hk = heatK_.data(); const float* ES_RESTRICT tw = Tw_.data();
    const float* ES_RESTRICT cm = cmax_.data(); const float* ES_RESTRICT ek = eMaxK_.data(); const float* ES_RESTRICT emn = eMin_.data();
    ES_VEC
    for (int i = 2; i < n - 2; ++i) {
        const float k = la[i];
        const float r = std::max(rho[i] - k * (fm[i + 1] - fm[i]), 0.02f), ir = 1.0f / r;
        float m = mom[i] - k * (fp[i + 1] - fp[i] - p[i] * daf[i]);
        float e = ene[i] - k * (fe[i + 1] - fe[i]);
        const float v = std::fabs(m) * ir;
        m *= 1.0f - fk[i] * v;                      // 壁面摩擦 (fk*v << 1)
        const float ke = 0.5f * m * m * ir;
        // 摩擦耗散的動能留在總能量裡變成熱；另加管壁熱傳
        const float T = gm1[i] * (e - ke) * ir * (1.0f / kGasR);
        e += hk[i] * (v + 8.0f) * r * (tw[i] - T);
        // 安全界限：|u|+c 不可超過 CFL
        const float cx = std::max(cm[i] - v, 100.0f);
        rho[i] = r; mom[i] = m;
        ene[i] = ke + std::max(std::min(e - ke, r * cx * cx * ek[i]), emn[i]);
    }
    // 消音棉：管壁多孔與側腔交換質量，隱式更新，無條件穩定
    for (int i : absCells_) {
        const float ke = 0.5f * mom_[i] * mom_[i] / rho_[i];
        const float pi = gm1_[i] * (ene_[i] - ke);
        const float d = (pi - pSide_[i]) / (1.0f + absK_[i] + sideK_[i]);
        const float dpi = absK_[i] * d;
        pSide_[i] += sideK_[i] * d;
        const float s = 1.0f - dpi / (gam_[i] * pi);
        const float uu = mom_[i] / rho_[i];
        rho_[i] *= s; mom_[i] = rho_[i] * uu;
        ene_[i] = (pi - dpi) / gm1_[i] + 0.5f * rho_[i] * uu * uu;
    }
    // 接頭容積
    for (size_t j = 0; j < junctions_.size(); ++j) {
        Junction& J = junctions_[j];
        J.mass = std::max(J.mass + dt_ * jm_[j], 0.02f * J.volume);
        J.energy += dt_ * (je_[j] + J.hA * (J.Twall - J.T));
        J.energy = std::max(J.energy, 5e3f * J.volume / (J.gamma - 1.0f));
        J.rho = J.mass / J.volume;
        J.p = (J.gamma - 1.0f) * J.energy / J.volume;
        J.T = J.p / (kGasR * J.rho);
        if (J.T > 2600.0f) { J.T = 2600.0f; J.p = J.rho * kGasR * J.T; J.energy = J.p * J.volume / (J.gamma - 1.0f); }
    }
}

} // namespace es
