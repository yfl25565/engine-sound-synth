#include "engine.h"
#include <algorithm>
#include <cmath>

namespace es {

static inline float sq(float x) { return x * x; }
static inline float clamp01(float x) { return std::clamp(x, 0.0f, 1.0f); }

// 凸輪升程曲線：兩端速度為零、中段平坦
static float camLift(float x) {
    if (x <= 0.0f || x >= 1.0f) return 0.0f;
    const float y = 1.0f - std::pow(std::fabs(2.0f * x - 1.0f), 2.4f);
    return std::pow(y, 1.7f);
}

Engine::Engine(const EngineSpec& spec, float fs, uint32_t seed) : spec_(spec), dt_(1.0f / fs), rng_(seed) { build(); }

void Engine::build() {
    const EngineSpec& s = spec_;
    net_ = std::make_unique<GasNetwork>(dt_);
    pistonArea_ = 0.25f * kPi * sq(s.bore);
    clearance_ = pistonArea_ * s.stroke / (s.compression - 1.0f);

    // 以 0.5 度為間隔建表 (0 = 點火上死點)
    const int N = 1440;
    tabV_.resize(N + 2); tabDV_.resize(N + 2); tabIn_.resize(N + 2); tabEx_.resize(N + 2);
    const float r = 0.5f * s.stroke, L = s.rod;
    for (int i = 0; i <= N + 1; ++i) {
        const double th = i * 0.5 * M_PI / 180.0;
        const double sn = std::sin(th), cs = std::cos(th), q = std::sqrt((double)L * L - r * r * sn * sn);
        tabV_[i] = (float)(clearance_ + pistonArea_ * (r * (1 - cs) + L - q));
        tabDV_[i] = (float)(pistonArea_ * (r * sn + r * r * sn * cs / q)); // dV/dtheta (rad)
        const float d = i * 0.5f;
        const float evo = 180.0f - s.evo, evc = 360.0f + s.evc, ivo = 360.0f - s.ivo, ivc = 540.0f + s.ivc;
        tabEx_[i] = s.exFlowArea * camLift((d - evo) / (evc - evo));
        tabIn_[i] = s.inFlowArea * camLift((d - ivo) / (ivc - ivo));
    }

    buildExhaust(); // 建立集氣管接頭與其後的管路

    // 進氣側：大氣 - 進氣管 - 空濾箱 - 節氣門管 - 總管 - 歧管
    const float gA = 1.40f;
    plenum_ = net_->addJunction(s.plenumVol, 310.0f, gA, 320.0f, 0.3f);
    const int airbox = net_->addJunction(std::max(3.0e-3f, 1.2f * s.displacement()), 300.0f, gA, 300.0f, 0.2f);
    PipeDesc sn;
    sn.length = s.snorkelLen; sn.d0 = s.throttleD * 1.15f; sn.d1 = s.throttleD * 1.05f; sn.gamma = gA;
    sn.T0 = sn.Twall = 300.0f; sn.vmax = 620.0f; sn.friction = 0.03f;
    const int snorkel = net_->addPipe(sn);
    inOut_ = net_->connectOpen(snorkel, GasNetwork::Start);
    net_->connectJunction(snorkel, GasNetwork::Finish, airbox);
    PipeDesc tb = sn;
    tb.length = 0.22f; tb.d0 = tb.d1 = s.throttleD; tb.vmax = 700.0f;
    throttlePipe_ = net_->addPipe(tb);
    net_->connectJunction(throttlePipe_, GasNetwork::Start, airbox);
    net_->connectJunction(throttlePipe_, GasNetwork::Finish, plenum_);
    net_->setRestriction(throttlePipe_, GasNetwork::Finish, 1e-5f);

    cyl_.resize(s.cyl.size());
    for (size_t i = 0; i < cyl_.size(); ++i) {
        Cylinder& c = cyl_[i];
        const CylinderSpec& cs = s.cyl[i];
        PipeDesc pr;
        pr.length = cs.primaryLen; pr.d0 = s.primaryD; pr.d1 = s.primaryD;
        pr.T0 = 850.0f; pr.Twall = 720.0f; pr.vmax = 1250.0f; pr.friction = 0.032f;
        c.primary = net_->addPipe(pr);
        net_->connectJunction(c.primary, GasNetwork::Finish, collectorJ_[cs.collector]);
        PipeDesc rn;
        rn.length = s.runnerLen * (1.0f + 0.03f * rng_.bip()); rn.d0 = s.runnerD * 1.08f; rn.d1 = s.runnerD;
        rn.gamma = gA; rn.T0 = 315.0f; rn.Twall = 330.0f; rn.vmax = 700.0f; rn.friction = 0.03f;
        c.runner = net_->addPipe(rn);
        net_->connectJunction(c.runner, GasNetwork::Start, plenum_);
        c.trimDur = 1.0f + 0.035f * rng_.gauss();
        c.trimQ = 1.0f + 0.018f * rng_.gauss();
        c.trimFlow = 1.0f + 0.015f * rng_.gauss();
        const float th = std::fmod(720.0f * 4 - cs.fireDeg, 720.0f);
        c.V = table(tabV_, th);
        c.p = kPatm; c.T = 400.0f; c.m = c.p * c.V / (kGasR * c.T); c.burned = 0.1f * c.m;
        c.thetaPrev = th;
    }
    net_->finalize();
    after_.resize(collectorJ_.size());
    omega_ = s.idleRpm * 1.15f * 2.0f * kPi / 60.0f; // 視為剛由起動馬達帶起
    rpmSlow_ = s.idleRpm * 1.15f;
}

// 點火瞬間決定這個循環怎麼燒：殘氣越多燒得越慢、變動越大，甚至失火。
// 怠速時節氣門幾乎關閉、殘氣比例高，大凸輪重疊角的引擎就會自己「抖」起來。
void Engine::ignite(Cylinder& c, float adv) {
    const float xr = clamp01(c.burned / c.m);
    residualAvg_ += 0.05f * (xr - residualAvg_);
    const float fresh = std::max(c.m - c.burned, 0.0f);
    c.fuelMass = fresh / 14.3f;
    const bool cut = limiter_ || fuelCut_;
    if (fuelCut_) c.fuelMass = 0.0f;
    const float over = std::max(0.0f, xr - 0.22f);
    const float pMis = std::clamp((xr - 0.40f) * 1.8f, 0.0f, 0.6f);
    if (cut || c.fuelMass < 1e-7f || rng_.uni() < pMis) {
        c.firing = false;
        c.unburntFuel = c.fuelMass;
        if (!cut) ++misfires_;
        return;
    }
    const float cv = 0.055f + 0.55f * over;
    c.burnDur = spec_.burnDeg * c.trimDur * (1.0f + 1.6f * over) * std::max(0.6f, 1.0f + cv * rng_.gauss());
    c.burnDur *= std::pow(std::max(rpm(), 500.0f) / 3000.0f, 0.12f);
    c.burnStart = -adv + 1.5f * rng_.gauss();
    const float eta = 0.93f * c.trimQ * (1.0f + (0.015f + 0.25f * over) * rng_.gauss()) * (1.0f - 0.5f * over);
    c.heat = c.fuelMass * 43.5e6f * std::clamp(eta, 0.3f, 1.0f);
    c.xPrev = 0.0f;
    c.firing = true;
    c.unburntFuel = 0.0f;
}

void Engine::drivetrain(const Controls& c, float& load) {
    const EngineSpec& s = spec_;
    const int top = (int)s.gears.size();
    if (c.gear <= 0) {
        targetGear_ = 0;
    } else if (!c.autoShift) {
        targetGear_ = std::min(c.gear, top);
    } else {
        if (targetGear_ == 0) targetGear_ = 1;
        sinceShift_ += dt_;
        if (shiftTimer_ <= 0.0f && gear_ > 0 && gear_ == targetGear_ && sinceShift_ > 0.45f) {
            // 以變速箱輸入軸轉速 (車速) 判斷，離合器打滑時才不會誤換檔
            const float k = speed_ / s.wheelR * s.finalDrive * 60.0f / (2.0f * kPi);
            const float r = k * s.gears[gear_ - 1], span = s.redline - s.idleRpm;
            const float up = c.pedal > 0.6f ? 0.955f * s.redline : s.idleRpm + (0.30f + 0.45f * c.pedal) * span;
            const float down = s.idleRpm + (0.14f + 0.30f * c.pedal + 0.14f * c.brake) * span;
            if (r > up && gear_ < top) { ++targetGear_; sinceShift_ = 0.0f; }
            else if (gear_ > 1 && r < down && k * s.gears[gear_ - 2] < 0.80f * s.redline) { --targetGear_; sinceShift_ = 0.0f; }
        }
    }
    if (targetGear_ != gear_ && shiftTimer_ <= 0.0f) shiftTimer_ = targetGear_ > gear_ && gear_ > 0 ? 0.20f : 0.28f;
    if (shiftTimer_ > 0.0f) {
        shiftTimer_ -= dt_;
        clutch_ = std::max(0.0f, clutch_ - dt_ / 0.03f);
        if (shiftTimer_ <= 0.0f) gear_ = targetGear_;
    } else if (gear_ > 0) {
        clutch_ = std::min(1.0f, clutch_ + dt_ / (gear_ == 1 ? 0.35f : 0.12f));
    } else {
        clutch_ = 0.0f;
    }
    // 整車縱向動力學
    float drive = 0.0f;
    if (gear_ > 0) {
        const float ratio = s.gears[gear_ - 1] * s.finalDrive;
        const float wIn = speed_ / s.wheelR * ratio;
        const float cap = s.displacement() * 1e3f * 190.0f * clutch_ * clutch_;
        // 起步半離合：容量隨轉速建立，轉速太低就放開，避免熄火
        const float bite = clamp01((rpm() - 1.15f * s.idleRpm) / (0.38f * (s.redline - s.idleRpm)));
        const float slipCap = omega_ > wIn + 8.0f ? cap * (gear_ == 1 ? bite : clamp01(4.0f * bite)) : cap;
        const float t = std::clamp((omega_ - wIn) * std::max(80.0f * s.inertia, 18.0f), -cap, slipCap);
        load += t;
        drive = t * ratio * 0.92f / s.wheelR;
    }
    const float drag = 0.42f * speed_ * speed_ + (speed_ > 0.05f ? 0.012f * s.vehicleMass * 9.81f + c.brake * 0.75f * s.vehicleMass * 9.81f : 0.0f);
    speed_ = std::max(0.0f, speed_ + dt_ * (drive - drag) / s.vehicleMass);
}

void Engine::step(const Controls& c) {
    const EngineSpec& s = spec_;
    const float rpmNow = rpm();
    const float slowRate = (rpmNow - rpmSlow_) * 14.0f;
    rpmSlow_ += slowRate * dt_;
    const float idleRate = slowRate / s.idleRpm; // 轉速變化率 (1/s，以怠速正規化)
    ++tick_;

    // ---- ECU ----
    const bool shifting = shiftTimer_ > 0.0f && gear_ > 0;
    const float pedal = shifting ? 0.0f : clamp01(c.pedal);
    throttle_ += (pedal - throttle_) * dt_ * 28.0f;
    // 怠速：空氣量由「目標轉速所需的壅塞流量」前饋 + 慢速積分；快速穩速交給點火角
    const float idleErr = (s.idleRpm - rpmSlow_) / s.idleRpm;
    if (pedal < 0.03f && throttle_ < 0.02f && rpmSlow_ < 2.2f * s.idleRpm && !fuelCut_)
        idleInt_ = std::clamp(idleInt_ + dt_ * 0.45f * std::max(idleErr, -0.8f), -0.6f, 1.5f);
    if (pedal < 0.03f && rpmSlow_ > 2.2f * s.idleRpm) idleInt_ += (0.05f - idleInt_) * dt_ * 3.0f; // 收油緩衝，防止轉速掉過頭
    const float idleArea = s.displacement() * 0.5f * (s.idleRpm / 60.0f) * 0.42f / 238.0f;
    iac_ = idleArea * std::clamp(1.0f + idleInt_ + 0.30f * idleErr - 0.10f * idleRate, 0.35f, 3.0f);
    const float thArea = 0.25f * kPi * sq(s.throttleD) * 0.82f;
    // 蝶閥開度與面積為非線性
    const float open = 1.0f - std::cos(throttle_ * 0.5f * kPi);
    net_->setRestriction(throttlePipe_, GasNetwork::Finish, iac_ + thArea * (0.12f * throttle_ + 0.88f * open));

    if (rpmNow > s.redline) limiter_ = true;
    else if (rpmNow < s.redline * 0.965f) limiter_ = false; // 遲滯決定「叭叭叭」的節奏
    const float cutIn = std::max(1.9f * s.idleRpm, 0.22f * s.redline);
    if (pedal < 0.02f && throttle_ < 0.05f && rpmSlow_ > cutIn * 1.1f) fuelCut_ = true;
    if (pedal > 0.03f || rpmSlow_ < cutIn) fuelCut_ = false;
    if (!c.ignition) fuelCut_ = true;

    const float loadFrac = clamp01((net_->junction(plenum_).p / kPatm - 0.25f) / 0.75f);
    float adv = 14.0f + 20.0f * clamp01((rpmNow - s.idleRpm) / (0.45f * s.redline)) + 7.0f * (1.0f - loadFrac);
    if (pedal < 0.03f && rpmSlow_ < 1.6f * s.idleRpm)
        adv = std::clamp(1.0f + 70.0f * idleErr - 10.0f * idleRate, -16.0f, 28.0f); // 怠速刻意延後點火 (排氣脈衝較有力)，並用點火角快速穩速

    // ---- 曲軸推進 ----
    const float dThetaRad = omega_ * dt_;
    const float dDeg = dThetaRad * 180.0f / kPi;
    crank_ += dDeg;
    if (crank_ >= 720.0) crank_ -= 720.0;

    net_->reconstruct();

    const float retard = s.vvt * clamp01(1.0f - (rpmNow - 1.3f * s.idleRpm) / (0.30f * s.redline));
    float torque = 0.0f, comb = 0.0f;
    mechImpulse_ = mechCarry_; mechCarry_ = 0.0f;
    const float pistonV = 2.0f * s.stroke * rpmNow / 60.0f;
    const float seat = 0.25f + sq(rpmNow / 4500.0f) / (1.0f + sq(rpmNow / 9000.0f)); // 氣門落座力道
    for (size_t i = 0; i < cyl_.size(); ++i) {
        Cylinder& y = cyl_[i];
        float th = (float)crank_ - s.cyl[i].fireDeg;
        if (th < 0.0f) th += 720.0f;
        const float V = table(tabV_, th), dVdth = table(tabDV_, th);
        const float gam = std::clamp(1.40f - 5.2e-5f * y.T, 1.26f, 1.39f);

        // 事件：點火、氣門落座、活塞換向
        // 提前角在壓縮初期鎖定；若每步重算，提前角變大時可能剛好跳過點火點而漏火
        if (th > 560.0f && th < 640.0f && !y.armed) { y.adv = adv; y.armed = true; }
        if (y.armed && (th >= 720.0f - y.adv || th < 360.0f)) { ignite(y, y.adv); y.armed = false; }
        // 撞擊發生在兩個取樣點之間：依比例拆給前後兩點，避免時間量化造成混疊
        auto hit = [&](float a, float amp) {
            const float f = std::clamp((th - a) / std::max(dDeg, 1e-4f), 0.0f, 1.0f);
            mechImpulse_ += amp * f; mechCarry_ += amp * (1.0f - f);
        };
        auto crossed = [&](float a) { return (y.thetaPrev < a && th >= a) || (th < y.thetaPrev && (a > y.thetaPrev || a <= th)); };
        if (crossed(360.0f + s.evc - 6.0f)) hit(360.0f + s.evc - 6.0f, (0.6f + 0.4f * rng_.uni()) * seat);
        if (crossed(540.0f + s.ivc + retard - 6.0f)) hit(540.0f + s.ivc + retard - 6.0f, -(0.6f + 0.4f * rng_.uni()) * seat);
        if (crossed(8.0f)) hit(8.0f, y.p * 1.0e-7f * (0.7f + 0.6f * rng_.uni()));

        // 燃燒 (Wiebe)
        float dQ = 0.0f;
        if (y.firing) {
            const float rel = (th > 360.0f ? th - 720.0f : th) - y.burnStart;
            if (rel > 0.0f) {
                const float z = rel / y.burnDur;
                const float x = z < 1.6f ? 1.0f - std::exp(-5.0f * z * z * z) : 1.0f;
                dQ = y.heat * std::max(0.0f, x - y.xPrev);
                y.burned = std::max(y.burned, y.m * std::min(1.0f, x + 0.02f));
                y.xPrev = std::max(x, y.xPrev);
                if (z >= 1.6f) { y.firing = false; y.burned = y.m; }
            }
        }

        // 氣門流動；氣門縫噴流的紊流讓每個脈衝都帶有氣音
        const float aEx = table(tabEx_, th), aIn = table(tabIn_, std::max(th - retard, 0.0f));
        float mEx = 0.0f, mIn = 0.0f, hSum = 0.0f;
        const EndState ee = net_->endState(y.primary, GasNetwork::Start);
        if (aEx > 1e-7f) {
            y.nz += (rng_.bip() - y.nz) * std::min(1.0f, 38000.0f * dt_);
            // 壅塞 (音速) 噴流的紊流比亞音速強得多：排氣門剛開的那一下「噗」聲主要來自這裡
            const float choke = clamp01((y.p / ee.p - 1.05f) * 1.2f);
            mEx = solveOrifice(aEx * y.trimFlow * (1.0f + (0.12f + 0.40f * choke) * y.nz), y.p, y.T, ee); // 正 = 流入排氣管
        }
        net_->setValveFlux(y.primary, GasNetwork::Start, ee, mEx, y.T);
        const EndState ei = net_->endState(y.runner, GasNetwork::Finish);
        if (aIn > 1e-7f) mIn = solveOrifice(aIn, y.p, y.T, ei);                         // 正 = 回流到進氣道
        net_->setValveFlux(y.runner, GasNetwork::Finish, ei, mIn, std::min(y.T, 1100.0f));

        const float cp = gam / (gam - 1.0f) * kGasR;
        const float xb = clamp01(y.burned / y.m);
        float dm = 0.0f;
        if (mEx != 0.0f) {
            const float d = mEx * dt_;
            dm -= d; hSum -= d * cp * (mEx > 0.0f ? y.T : ee.T);
            y.burned -= d * (mEx > 0.0f ? xb : 1.0f);
        }
        if (mIn != 0.0f) {
            const float d = mIn * dt_;
            dm -= d; hSum -= d * cp * (mIn > 0.0f ? y.T : ei.T);
            if (mIn > 0.0f) { y.burned -= d * xb; y.runnerBurned += d * xb; }
            else { const float back = std::min(y.runnerBurned, -d); y.runnerBurned -= back; y.burned += back; }
        }

        // 缸壁熱損 (Hohenberg 型)，每 8 步更新係數
        if (((tick_ + (int)i) & 7) == 0) {
            const float pb = y.p * 1e-5f;
            const float h = 130.0f * std::pow(V, -0.06f) * std::pow(pb, 0.8f) * std::pow(y.T, -0.4f) * std::pow(pistonV + 1.4f, 0.8f);
            const float area = 2.0f * pistonArea_ + 4.0f * (V / pistonArea_) * pistonArea_ / s.bore;
            y.qw = h * area * (y.T - y.Tw);
        }

        // 能量方程：dp = [(g-1)(dQ - Qw + sum h dm) - g p dV] / V
        const float dV = V - y.V;
        const float pOld = y.p;
        const float Vm = 0.5f * (V + y.V);
        y.p += ((gam - 1.0f) * (dQ - y.qw * dt_ + hSum) - gam * y.p * dV) / Vm;
        y.p = std::max(y.p, 5e3f);
        y.V = V;
        y.m = std::max(y.m + dm, 1e-7f);
        y.burned = std::clamp(y.burned, 0.0f, y.m);
        y.T = std::clamp(y.p * V / (kGasR * y.m), 220.0f, 3200.0f);
        comb += y.p - pOld;

        torque += (y.p - kPatm) * dVdth;

        // 未燃燃油隨排氣進入集氣管
        if (aEx > 0.0f && y.unburntFuel > 0.0f) {
            const float mv = y.unburntFuel * std::min(1.0f, 60.0f * dt_);
            y.unburntFuel -= mv; after_[s.cyl[i].collector].fuel += mv;
        }
        // 收油回火：每次排氣門開啟是一次機會，成串出現
        if (crossed(180.0f - s.evo + 25.0f)) {
            Afterfire& a = after_[s.cyl[i].collector];
            float chance = 0.0f, energy = 0.0f;
            if (fuelCut_ && c.ignition && popHeat_ > 0.02f) {
                popBurst_ = std::max(0.0f, popBurst_ - 0.09f);
                if (rng_.uni() < 0.07f) popBurst_ = 0.5f + 0.5f * rng_.uni();
                chance = s.popiness * popHeat_ * (0.05f + 0.55f * popBurst_);
                energy = 60.0f + 420.0f * sq(rng_.uni()) * s.popiness;
            }
            if (a.fuel > 4e-6f) { // 斷火時累積的燃油
                chance = std::max(chance, 0.10f + 0.10f * s.popiness);
                energy = std::max(energy, std::min(a.fuel * 43.5e6f * 0.35f, 520.0f * (0.35f + 0.65f * rng_.uni())));
            }
            if (chance > 0.0f && a.energy <= 0.0f && rng_.uni() < chance) {
                a.energy = energy; a.rate = energy / (0.0007f + 0.0016f * rng_.uni());
                a.fuel = 0.0f; ++backfires_;
            }
        }
        y.thetaPrev = th;
    }
    for (size_t k = 0; k < after_.size(); ++k) {
        Afterfire& a = after_[k];
        a.fuel *= 1.0f - 1.5f * dt_;
        if (a.energy > 0.0f) {
            const float q = std::min(a.energy, a.rate * dt_);
            net_->addHeat(collectorJ_[k], q); a.energy -= q;
        }
    }
    // 排氣系統熱量：重負載累積，收油後數秒內消退
    popHeat_ += dt_ * ((throttle_ > 0.5f && rpmNow > 0.35f * s.redline ? 1.0f : 0.0f) - popHeat_) * (throttle_ > 0.5f ? 1.6f : 0.55f);
    combNoise_ = comb;

    net_->advance();

    // ---- 曲軸動力學 ----
    const float vd = s.displacement();
    const float kr = rpmNow * 1e-3f;
    const float fmep = (1.05f + 0.09f * kr + 0.011f * kr * kr * sq(s.stroke / 0.086f)) * 1e5f;
    const float friction = fmep * vd / (4.0f * kPi) + 3.0f * vd * 1e3f / 5.0f;
    float load = 0.0f;
    drivetrain(c, load);
    torqueAvg_ += (torque - friction - torqueAvg_) * dt_ * 10.0f;
    omega_ += dt_ * (torque - friction - load) / s.inertia;
    if (holdRpm_ > 0.0f) omega_ = holdRpm_ * 2.0f * kPi / 60.0f;
    omega_ = std::max(omega_, c.ignition ? 0.55f * s.idleRpm * 2.0f * kPi / 60.0f : 0.0f); // 怠速過低時由起動馬達扶住
}

} // namespace es
