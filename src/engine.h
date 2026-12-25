// 引擎模型：汽缸熱力學 + 氣門 + 燃燒 + 曲軸 + ECU，掛在 GasNetwork 管網上
#pragma once
#include "gas_network.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace es {

struct Rng {
    uint32_t s = 0x9E3779B9u;
    explicit Rng(uint32_t seed = 1) { s ^= seed * 2654435761u; if (!s) s = 1; }
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    float uni() { return (next() >> 8) * (1.0f / 16777216.0f); }         // [0,1)
    float bip() { return uni() * 2.0f - 1.0f; }
    float gauss() { return (uni() + uni() + uni() + uni() - 2.0f) * 1.732f; }
};

struct CylinderSpec {
    float fireDeg;     // 點火上死點在 720 度循環中的位置
    int collector;     // 接到哪個集氣管
    float primaryLen;  // 頭段長度 m
};

enum class ExhaustStyle { CrossplaneDual, FlatplaneSport, InlineFour, InlineSixTwin, TwinPipes, V12Quad, OpenRace };

struct EngineSpec {
    std::string id, name;
    float bore, stroke, rod, compression;
    std::vector<CylinderSpec> cyl;
    int collectors;
    float ivo, ivc, evo, evc;           // 氣門正時：IVO BTDC / IVC ABDC / EVO BBDC / EVC ATDC
    float vvt;                          // 怠速時進氣凸輪延遲角 (減少重疊)，隨轉速歸零
    float inFlowArea, exFlowArea;       // 氣門最大有效流通面積 m^2 (已含流量係數)
    float primaryD, runnerLen, runnerD;
    float plenumVol, throttleD, snorkelLen;
    float idleRpm, redline;
    float inertia;                      // 曲軸 + 飛輪 kg m^2
    ExhaustStyle exhaust;
    float popiness;                     // 收油回火傾向 0..1
    float burnDeg;                      // 基準燃燒期 (度)
    // 整車 (行駛模式用)
    float vehicleMass, finalDrive, wheelR;
    std::vector<float> gears;
    // 錄音混音
    float intakeGain, mechGain, masterGain;

    float displacement() const { return 0.25f * kPi * bore * bore * stroke * cyl.size(); }
};

const std::vector<EngineSpec>& enginePresets();
const EngineSpec* findPreset(const std::string& id);

struct Controls {
    float pedal = 0.0f;     // 油門 0..1
    int gear = 0;           // 0 = 空檔
    float brake = 0.0f;     // 0..1
    bool autoShift = false; // 自動換檔 (gear 只在 0 / 非 0 間有意義)
    bool ignition = true;
};

class Engine {
public:
    Engine(const EngineSpec& spec, float fs, uint32_t seed);

    void step(const Controls& c);

    // 供聲學場景讀取
    const EngineSpec& spec() const { return spec_; }
    GasNetwork& net() { return *net_; }
    const std::vector<int>& exhaustOutlets() const { return exOut_; }
    int intakeOutlet() const { return inOut_; }
    float mechImpulse() const { return mechImpulse_; }   // 氣門落座、活塞拍擊
    float combustionNoise() const { return combNoise_; } // sum dp/dt，激發缸體
    float rpm() const { return omega_ * 60.0f / (2.0f * kPi); }
    float crankDeg() const { return (float)crank_; }
    float throttle() const { return throttle_; }
    float speed() const { return speed_; }               // m/s
    int gear() const { return gear_; }
    float torqueAvg() const { return torqueAvg_; }
    float plenumKpa() const { return net_->junction(plenum_).p * 1e-3f; }
    float cylinderPressure(int i) const { return cyl_[i].p; }
    int misfires() const { return misfires_; }
    int backfires() const { return backfires_; }
    float residual() const { return residualAvg_; }
    void setRpm(float rpm) { omega_ = rpm * 2.0f * kPi / 60.0f; }
    void holdRpm(float rpm) { holdRpm_ = rpm; }          // 測功機模式：鎖定轉速 (0 = 解除)

private:
    struct Cylinder {
        float m, T, p, V;       // 缸內質量 / 溫度 / 壓力 / 容積
        float burned;           // 已燃氣體質量
        float runnerBurned = 0; // 回流到進氣道的廢氣
        int primary, runner;    // 管編號
        bool firing = false;
        float burnStart = 0, burnDur = 50, heat = 0, xPrev = 0, fuelMass = 0;
        float unburntFuel = 0;
        float trimDur, trimQ, trimFlow; // 各缸製造差異
        float nz = 0;                   // 氣門紊流噪聲狀態
        float Tw = 450, qw = 0;
        float thetaPrev = 0;
        float adv = 10;                 // 本循環鎖定的點火提前角
        bool armed = false;
    };
    struct Afterfire { float energy = 0, rate = 0, fuel = 0; };

    void build();
    void buildExhaust();
    void ignite(Cylinder& c, float adv);
    void drivetrain(const Controls& c, float& load);
    float table(const std::vector<float>& t, float deg) const {
        const float x = deg * 2.0f; const int i = (int)x; const float f = x - i;
        return t[i] + (t[i + 1] - t[i]) * f;
    }

    EngineSpec spec_;
    float dt_;
    Rng rng_;
    std::unique_ptr<GasNetwork> net_;
    std::vector<Cylinder> cyl_;
    std::vector<int> collectorJ_;
    std::vector<Afterfire> after_;
    std::vector<int> exOut_;
    int inOut_ = 0, plenum_ = 0, throttlePipe_ = 0;
    std::vector<float> tabV_, tabDV_, tabIn_, tabEx_; // 每 0.5 度一點
    float pistonArea_, clearance_;

    double crank_ = 0;
    float omega_ = 0, throttle_ = 0, iac_ = 0, idleInt_ = -0.2f;
    float torqueAvg_ = 0, rpmSlow_ = 0, holdRpm_ = 0;
    bool limiter_ = false, fuelCut_ = false;
    float popHeat_ = 0, popBurst_ = 0;
    float mechImpulse_ = 0, mechCarry_ = 0, combNoise_ = 0;
    int misfires_ = 0, backfires_ = 0, tick_ = 0;
    float residualAvg_ = 0.1f;
    // 傳動
    float speed_ = 0, clutch_ = 0, shiftTimer_ = 0, sinceShift_ = 0;
    int gear_ = 0, targetGear_ = 0;
};

} // namespace es
