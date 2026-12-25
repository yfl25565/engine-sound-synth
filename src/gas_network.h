// 一維可壓縮氣流管網求解器
//
// 每根管子解「準一維 Euler 方程」(質量 / 動量 / 能量守恆，截面積可變)，
// 數值方法是高階重建 (激波附近退回有限制器的 MUSCL-Hancock) + HLLC 通量。排氣脈衝在高溫管內會自己變陡、
// 在開口端與截面變化處反射、在集氣管互相干涉 —— 這些就是引擎音色的來源。
//
// 所有管子的格點放在同一段連續陣列，主迴圈沒有分支，編譯器可以自動向量化。
#pragma once
#include <vector>

namespace es {

constexpr float kGasR = 287.0f;      // J/(kg K)
constexpr float kPatm = 101325.0f;   // Pa
constexpr float kTatm = 295.0f;      // K
constexpr float kRhoAir = kPatm / (kGasR * kTatm);
constexpr float kCAir = 344.0f;      // m/s
constexpr float kPi = 3.14159265358979f;

struct PipeDesc {
    float length = 0.5f;     // m
    float d0 = 0.045f;       // 起點內徑 m
    float d1 = 0.045f;       // 終點內徑 m
    float gamma = 1.33f;
    float T0 = 700.0f;       // 初始氣溫 K
    float Twall = 550.0f;    // 管壁溫度 K
    float vmax = 1000.0f;    // 預期最大 |u|+c，用來決定格距 (CFL)
    float friction = 0.035f; // Darcy 摩擦係數
    float absorb = 0.0f;     // 消音棉吸收強度 Np/m (0 = 光管)
    float sideRatio = 0.0f;  // 消音棉腔截面 / 管截面
};

// 零維容積：集氣管接頭、進氣歧管總管、空氣濾清器箱、消音器膨脹室
struct Junction {
    float volume, mass, energy, gamma, Twall, hA;
    float p, T, rho;
};

// 管端狀態，w 為「流入管內」為正的速度
struct EndState { float rho, w, p, c, T, area; };

// 可壓縮節流口 (氣門、節氣門) 與管端特徵線聯立的封閉解。
// 回傳流入管內的質量流率 (kg/s，負值代表流出管子)。
float solveOrifice(float area, float pVol, float TVol, const EndState& e);

class GasNetwork {
public:
    enum End { Start = 0, Finish = 1 };

    explicit GasNetwork(float dt) : dt_(dt) {}

    int addJunction(float volume, float T0, float gamma, float Twall, float hA);
    int addPipe(const PipeDesc& d);
    void connectJunction(int pipe, End end, int junction);
    int connectOpen(int pipe, End end);          // 開口到大氣，回傳 outlet 編號
    void setRestriction(int pipe, End end, float area); // 接頭端加節流口 (節氣門)
    void finalize();

    // 一個時間步：reconstruct() -> 外部處理氣門端 (setValveFlux) -> advance()
    // 沒有呼叫 setValveFlux 的自由管端視為封閉壁面
    void reconstruct();
    EndState endState(int pipe, End end) const;
    void setValveFlux(int pipe, End end, const EndState& e, float mdotIn, float TUp);
    void advance();

    void addHeat(int junction, float joule) { junctions_[junction].energy += joule; }
    const Junction& junction(int i) const { return junctions_[i]; }

    struct Outlet {
        int pipe; End end;
        float radius, area, R, L; // 開口輻射阻抗 (電阻 // 電感)
        float flowL = 0.0f;       // 電感支路體積流量
        float pOut = 0.0f;        // 開口端聲壓 (表壓) —— 輻射聲正比於此
        float velocity = 0.0f;    // 流出速度
    };
    const Outlet& outlet(int i) const { return outlets_[i]; }
    int outletCount() const { return (int)outlets_.size(); }
    int cellCount() const { return (int)rho_.size(); }
    double totalMass() const;
    float gammaOf(int pipe) const { return pipes_[pipe].desc.gamma; }

private:
    struct EndBC { enum Kind { Valve, Junc, Open } kind = Valve; int index = -1; float restriction = -1.0f; };
    struct Pipe { PipeDesc desc; int start, n; float dx; EndBC bc[2]; bool fluxSet[2] = {false, false}; };

    void solveJunctionEnd(Pipe& pp, int pipe, End end);
    void solveOpenEnd(int outlet);
    void setEndFlux(int pipe, End end, float mIn, float momentumA, float hIn);

    float dt_;
    std::vector<Pipe> pipes_;
    std::vector<Junction> junctions_;
    std::vector<float> jm_, je_;       // 接頭本步的淨流入
    std::vector<Outlet> outlets_;
    using V = std::vector<float>;
    V rho_, mom_, ene_, u_, p_;        // 守恆量與原始量
    V areaF_, dAreaF_, lam_, gm1_, gam_, igm1_; // 幾何、dt/dx、gamma
    V lamA_, cmax_, eMaxK_, eMin_;     // 預先算好的係數，避免內迴圈做除法
    V c_, area_, smooth_;
    V fricK_, heatK_, Tw_;             // 摩擦、熱傳係數
    V absK_, sideK_, pSide_;           // 消音棉
    V rl_, ul_, pl_, rr_, ur_, pr_;    // 重建後的左右面值
    V fm_, fp_, fe_;                   // 面通量 (已乘面積)
    std::vector<int> absCells_;
    struct Pending { int pipe; End end; float m, mom, h; };
    std::vector<Pending> pend_;        // 氣門端通量，等內部通量算完才寫入
};

} // namespace es
