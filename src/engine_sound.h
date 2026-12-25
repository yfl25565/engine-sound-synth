// 把引擎模擬變成聲音：聲源輻射 -> 麥克風 -> 降取樣 -> 空間 -> 動態處理
#pragma once
#include "engine.h"

namespace es {

struct Mix {
    float exhaust = 1.0f, intake = 1.0f, mechanical = 1.0f, room = 1.0f;
};

class EngineSound {
public:
    // oversample：模擬取樣率 = outRate * oversample。2 為高品質，1 適合低階行動裝置
    EngineSound(const EngineSpec& spec, float outRate, int oversample = 2, uint32_t seed = 1);

    void render(const Controls& c, float* left, float* right, int frames);
    Engine& engine() { return eng_; }
    Mix mix;
    float compressor = 1.0f; // 0 = 保留完整動態，1 = 類似錄音成品的壓縮

private:
    struct Path { int src; int delay; float gain; bool ground; };    // 直達 / 地面反射
    struct Mode { float b0, a1, a2, y1 = 0, y2 = 0, gain; };
    struct Jet { float lp = 0, hp = 0; };
    void simStep(const Controls& c, float& l, float& r);

    Engine eng_;
    int os_;
    float simDt_, outRate_;
    Rng rng_;
    // 每個聲源一條延遲線
    std::vector<std::vector<float>> lines_;
    int mask_ = 0, wp_ = 0;
    std::vector<Path> path_[2];
    std::vector<Jet> jets_;
    std::vector<Mode> modes_;
    float ground_[2] = {0, 0};
    float hit1_ = 0, hit2_ = 0, combHp_ = 0, combPrev_ = 0;
    // 降取樣 FIR
    std::vector<float> fir_, histL_, histR_;
    int hp_ = 0;
    // 殘響
    struct Reverb {
        std::vector<float> buf[8]; int pos[8] = {}; float lp[8] = {}; float g[8] = {};
        std::vector<float> pre; int prePos = 0; int tapL[6], tapR[6]; float tapG[6];
    } rev_;
    struct Biquad {
        float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
        float run(float x, const float* k) {
            const float y = k[0] * (x - 2.0f * x1 + x2) + k[1] * y1 + k[2] * y2;
            x2 = x1; x1 = x; y2 = y1; y1 = y;
            return y;
        }
    } mic_[2];
    float micK_[3] = {};
    float env_ = 0;
};

} // namespace es
