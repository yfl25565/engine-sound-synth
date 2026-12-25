#include "engine_sound.h"
#include <algorithm>
#include <cmath>

namespace es {

struct Vec3 { float x, y, z; };

EngineSound::EngineSound(const EngineSpec& spec, float outRate, int oversample, uint32_t seed)
    : eng_(spec, outRate * oversample, seed), os_(oversample), simDt_(1.0f / (outRate * oversample)), outRate_(outRate), rng_(seed ^ 0x51ED27u) {
    const float fs = outRate * oversample;
    const int nEx = (int)eng_.exhaustOutlets().size();
    const int nSrc = nEx + 2; // 尾管們、進氣口、缸體
    int len = 1;
    while (len < (int)(0.05f * fs)) len <<= 1;
    mask_ = len - 1;
    lines_.assign(nSrc, std::vector<float>(len, 0.0f));
    jets_.resize(nEx + 1);

    // 場景 (公尺)：車尾在 y = 0，車頭朝 -y；麥克風在車後約 2 m
    std::vector<Vec3> pos;
    const bool bike = spec.exhaust == ExhaustStyle::TwinPipes;
    for (int i = 0; i < nEx; ++i) {
        const float side = nEx == 1 ? 0.45f : (i == 0 ? -1.0f : 1.0f) * (bike ? 0.12f : 0.55f);
        pos.push_back({side, bike ? 0.18f * i : 0.0f, 0.32f});
    }
    const float front = bike ? -0.6f : -2.6f;
    pos.push_back({0.25f, front, 0.7f});
    pos.push_back({0.0f, front, 0.6f});
    // 站在左側尾管後方：十字曲軸 V8 兩排的不等間隔脈衝不會互相抵銷，才聽得到咕嚕聲
    const Vec3 mic[2] = {{-0.85f, 1.45f, 0.55f}, {-0.40f, 1.45f, 0.62f}};
    for (int m = 0; m < 2; ++m) {
        const float ax = m == 0 ? -0.77f : 0.77f, ay = -0.64f; // 心形指向，左右各約 50 度
        for (int s = 0; s < nSrc; ++s) {
            for (int g = 0; g < 2; ++g) {
                const float dx = pos[s].x - mic[m].x, dy = pos[s].y - mic[m].y;
                const float dz = (g ? -pos[s].z : pos[s].z) - mic[m].z;
                const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
                const float dir = 0.6f + 0.4f * (dx * ax + dy * ay) / d;
                path_[m].push_back({s, (int)(d / kCAir * fs + 0.5f), dir * (g ? 0.55f : 1.0f) / d, g == 1});
            }
        }
    }

    // 缸體 / 油底殼 / 氣門室蓋的結構模態
    Rng mr(77);
    for (int i = 0; i < 16; ++i) {
        const float f = 320.0f * std::pow(18.0f, (i + 0.4f * mr.bip()) / 15.0f);
        const float q = 9.0f + 16.0f * mr.uni();
        const float w = 2.0f * kPi * f / fs, r = std::exp(-w / (2.0f * q));
        Mode m;
        m.a1 = 2.0f * r * std::cos(w); m.a2 = -r * r;
        m.b0 = (1.0f - r * r) * std::sin(w);
        m.gain = (mr.uni() < 0.5f ? -1.0f : 1.0f) * (0.5f + mr.uni()) * std::pow(f / 1200.0f, -0.85f);
        modes_.push_back(m);
    }

    // 降取樣低通：通帶到 0.42 fsOut
    if (os_ > 1) {
        const int N = 32 * os_ + 1;
        const float fc = 0.46f / os_;
        float sum = 0;
        for (int i = 0; i < N; ++i) {
            const float t = i - 0.5f * (N - 1), x = 2.0f * i / (N - 1) - 1.0f;
            const float sinc = std::fabs(t) < 1e-6f ? 2.0f * fc : std::sin(2.0f * kPi * fc * t) / (kPi * t);
            const float win = 0.42f + 0.5f * std::cos(kPi * x) + 0.08f * std::cos(2.0f * kPi * x);
            fir_.push_back(sinc * win); sum += fir_.back();
        }
        for (auto& v : fir_) v /= sum;
        histL_.assign(2 * N, 0.0f); histR_.assign(2 * N, 0.0f);
    }

    {
        const float w = 2.0f * kPi * 62.0f / outRate, al = std::sin(w) / (2.0f * 0.75f), cw = std::cos(w), a0 = 1.0f + al;
        micK_[0] = 0.5f * (1.0f + cw) / a0; micK_[1] = 2.0f * cw / a0; micK_[2] = -(1.0f - al) / a0;
    }

    // 戶外空間：六個早期反射 (牆面、樹) + 稀薄的擴散尾音
    const float ms[8] = {31.7f, 37.9f, 43.3f, 53.9f, 61.1f, 71.3f, 79.7f, 97.1f};
    for (int i = 0; i < 8; ++i) {
        rev_.buf[i].assign((size_t)(ms[i] * 1e-3f * outRate), 0.0f);
        rev_.g[i] = std::pow(10.0f, -3.0f * ms[i] * 1e-3f / 0.85f);
    }
    rev_.pre.assign((size_t)(0.12f * outRate) + 1, 0.0f);
    const float tl[6] = {17.3f, 24.9f, 38.1f, 52.7f, 71.9f, 96.3f}, tr[6] = {19.8f, 28.4f, 34.6f, 57.2f, 66.5f, 103.1f};
    for (int i = 0; i < 6; ++i) {
        rev_.tapL[i] = (int)(tl[i] * 1e-3f * outRate); rev_.tapR[i] = (int)(tr[i] * 1e-3f * outRate);
        rev_.tapG[i] = (i & 1 ? -1.0f : 1.0f) * 0.20f * std::pow(0.78f, (float)i);
    }
}

void EngineSound::simStep(const Controls& c, float& outL, float& outR) {
    eng_.step(c);
    GasNetwork& net = eng_.net();
    const EngineSpec& sp = eng_.spec();
    const auto& ex = eng_.exhaustOutlets();
    const int nEx = (int)ex.size();
    wp_ = (wp_ + 1) & mask_;

    // 開口端：遠場聲壓 = rho0/(4 pi r) dQ/dt，搭配輻射電感 L 恰好等於 pOut * a / (2.45 r)
    auto outletSignal = [&](int outlet, Jet& j) {
        const auto& o = net.outlet(outlet);
        const float U = o.velocity, aU = std::fabs(U);
        // 噴流與彎頭紊流噪聲：Strouhal 數 ~0.2 決定峰值頻率，往上約 -6 dB/oct；
        // 強度跟著瞬時流速走，所以氣音是一陣一陣跟著排氣脈衝的
        const float fc = std::clamp(0.22f * aU / (2.0f * o.radius), 300.0f, 9000.0f);
        const float k = std::min(0.9f, 2.0f * kPi * fc * simDt_);
        const float n = rng_.bip();
        j.lp += k * (n - j.lp); j.hp += 0.3f * k * (j.lp - j.hp);
        const float shape = (j.lp - j.hp) / std::sqrt(k);
        const float jet = shape * 0.5f * kRhoAir * aU * std::min(aU, 60.0f) * 0.28f;
        return (o.pOut + jet) * o.radius / 2.45f;
    };
    for (int i = 0; i < nEx; ++i) lines_[i][wp_] = outletSignal(ex[i], jets_[i]) * mix.exhaust;
    lines_[nEx][wp_] = outletSignal(eng_.intakeOutlet(), jets_[nEx]) * mix.intake * sp.intakeGain * 2.0f;

    // 缸體：燃燒壓力上升率與機械撞擊激發結構模態
    const float comb = eng_.combustionNoise() * (simDt_ > 1.5e-5f ? 0.5f : 1.0f);
    combHp_ += 0.35f * (comb - combHp_);
    // 金屬接觸時間約 0.1 ms，撞擊頻譜在數 kHz 以上自然滾降
    const float kc = std::min(0.9f, 2.0f * kPi * 4200.0f * simDt_);
    hit1_ += kc * (eng_.mechImpulse() * (0.5e-5f / simDt_ + 0.5f) - hit1_); hit2_ += kc * (hit1_ - hit2_);
    const float exc = (combHp_ - combPrev_) * 4.0e-3f + hit2_ * 260.0f;
    combPrev_ = combHp_;
    float body = 0.0f;
    for (Mode& m : modes_) {
        const float y = m.b0 * exc + m.a1 * m.y1 + m.a2 * m.y2;
        m.y2 = m.y1; m.y1 = y;
        body += y * m.gain;
    }
    lines_[nEx + 1][wp_] = body * mix.mechanical * sp.mechGain;

    // 粗糙路面只對低頻接近鏡面反射，反射路徑加低通，避免不真實的深梳狀凹陷
    float o[2] = {0, 0};
    for (int m = 0; m < 2; ++m) {
        float g = 0.0f;
        for (const Path& p : path_[m]) (p.ground ? g : o[m]) += p.gain * lines_[p.src][(wp_ - p.delay) & mask_];
        ground_[m] += std::min(1.0f, 2.0f * kPi * 900.0f * simDt_) * (g - ground_[m]);
        o[m] += ground_[m];
    }
    outL = o[0]; outR = o[1];
}

void EngineSound::render(const Controls& c, float* left, float* right, int frames) {
    const int N = (int)fir_.size();
    for (int i = 0; i < frames; ++i) {
        float l = 0, r = 0;
        if (os_ == 1) {
            simStep(c, l, r);
        } else {
            for (int k = 0; k < os_; ++k) {
                float a, b;
                simStep(c, a, b);
                histL_[hp_] = histL_[hp_ + N] = a; histR_[hp_] = histR_[hp_ + N] = b;
                hp_ = (hp_ + 1) % N;
            }
            const float* hl = &histL_[hp_]; const float* hr = &histR_[hp_];
            for (int t = 0; t < N; ++t) { l += fir_[t] * hl[t]; r += fir_[t] * hr[t]; }
        }
        // 錄音麥克風的低頻響應 (二階高通)，同時去直流
        l = mic_[0].run(l, micK_); r = mic_[1].run(r, micK_);

        // 空間
        auto& R = rev_;
        const int pn = (int)R.pre.size();
        R.pre[R.prePos] = 0.5f * (l + r);
        float el = 0, er = 0;
        for (int t = 0; t < 6; ++t) {
            el += R.tapG[t] * R.pre[(R.prePos - R.tapL[t] + pn) % pn];
            er += R.tapG[t] * R.pre[(R.prePos - R.tapR[t] + pn) % pn];
        }
        const float in = R.pre[(R.prePos - (int)(0.022f * outRate_) + pn) % pn];
        R.prePos = (R.prePos + 1) % pn;
        float d[8], s = 0;
        for (int k = 0; k < 8; ++k) {
            const float v = R.buf[k][R.pos[k]];
            R.lp[k] += 0.42f * (v - R.lp[k]); // 高頻衰減較快
            d[k] = R.lp[k] * R.g[k]; s += d[k];
        }
        s *= 0.25f;
        for (int k = 0; k < 8; ++k) {
            R.buf[k][R.pos[k]] = in * (k & 1 ? -0.35f : 0.35f) + d[k] - s;
            if (++R.pos[k] >= (int)R.buf[k].size()) R.pos[k] = 0;
        }
        l += mix.room * (el + 0.20f * (d[0] - d[2] + d[4] - d[6]));
        r += mix.room * (er + 0.20f * (d[1] - d[3] + d[5] - d[7]));

        // Pa -> 滿刻度，外加錄音常見的壓縮與軟限幅
        const float g = 1.0f / 60.0f;
        l *= g; r *= g;
        const float pk = std::max(std::fabs(l), std::fabs(r));
        env_ += (pk - env_) * (pk > env_ ? 1.0f / (0.004f * outRate_) : 1.0f / (0.35f * outRate_));
        const float want = 0.35f / (env_ + 0.02f);
        const float cg = std::pow(std::max(want, 1e-3f), 0.74f * compressor) * eng_.spec().masterGain;
        l *= cg; r *= cg;
        auto clip = [](float x) { const float a = std::fabs(x); return a < 0.6f ? x : std::copysign(0.6f + 0.38f * std::tanh((a - 0.6f) / 0.38f), x); };
        left[i] = clip(l); right[i] = clip(r);
    }
}

} // namespace es
