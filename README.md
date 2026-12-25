# 引擎聲浪模擬器

用 C++17 從物理原理即時合成引擎聲，沒有任何錄音取樣，也不依賴第三方函式庫。

程式模擬的是引擎本身：汽缸裡的燃燒把壓力推進排氣管，壓力波在管內行進、反射、互相干涉，最後從尾管輻射出來。聲音就是尾管口的壓力變化。所以十字曲軸 V8 的咕嚕、V 型雙缸的一長一短、收油時的劈啪，都是算出來的結果，不是另外疊上去的音效。

## 建置與試聽

```sh
cmake -S . -B build && cmake --build build -j
./build/engine_render --engine v8 --scene drive --out v8.wav
```

| 引擎 | 說明 |
|---|---|
| `v8` | 5.7L 十字曲軸 V8 |
| `v8flat` | 4.5L 平面曲軸 V8 |
| `i4` | 2.0L 直列四缸 |
| `i6` | 3.2L 直列六缸 |
| `vtwin` | 1.7L 45° V 型雙缸 |
| `v12` | 6.5L V12 |
| `v10race` | 3.0L 賽車 V10，18000 rpm |

場景：`idle` 怠速、`rev` 空檔催油、`drive` 全油門加速換檔再收油、`hold` 固定轉速（搭配 `--rpm 4000 --pedal 1`）。
混音可用 `--exhaust --intake --mech --room` 調整；`--compressor 0` 保留完整動態。執行 `--list` 看全部參數。

## 瀏覽器版

`web/index.html` 用同一份 C++ 編成的 WebAssembly 即時發聲，可以踩油門、換引擎。`engine-wasm.js` 已附上，改過 C++ 後執行 `web/build.sh` 重新產生。

## 放進自己的程式

```cpp
#include "engine_sound.h"

es::EngineSound engine(*es::findPreset("v8"), 48000.0f, /*oversample=*/1);
es::Controls c;
c.pedal = 0.8f;                       // 每個音訊區塊更新一次即可
engine.render(c, left, right, frames); // 在音訊 callback 裡呼叫
```

`render()` 不配置記憶體、不加鎖。即時使用建議 `oversample = 1`；`2` 高頻較細緻，運算約 3 到 4 倍，適合離線渲染。

## 模擬內容

| 檔案 | 內容 |
|---|---|
| `gas_network.*` | 一維 Euler 方程管網求解器：平滑區 5 階空間重建，激波附近退回有限制器的 MUSCL-Hancock，HLLC 通量。含接頭、節流口、開口輻射阻抗、消音棉 |
| `engine.*` | 汽缸熱力學、氣門、Wiebe 燃燒與循環變動、殘氣與失火、VVT、曲軸慣量、怠速控制、斷油、回火、離合器與自動換檔 |
| `presets.cpp` | 七款引擎的尺寸、點火順序、排氣佈局；改這裡就能做出新引擎 |
| `engine_sound.*` | 尾管與進氣口輻射、噴流噪聲、缸體共振、地面反射、立體聲麥克風、空間與壓縮 |

## 測試

```sh
ctest --test-dir build -j4
```

`test_gas` 以解析解驗證管共振頻率、質量守恆與節流口流量。`test_engine` 讓每款引擎在四種取樣率下跑完怠速、全油門、收油，檢查數值穩定與物理合理性。

## 已知限制

- 混音與噪聲強度是對照真實引擎錄音的頻譜分布調整的，不是針對某一台實車校正。
- 沒有渦輪或機械增壓。
- 取樣率越低，管內高頻衰減越多，聲音會比較悶。
