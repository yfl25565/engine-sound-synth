#!/bin/sh
# 需要 clang、wasm-ld 與 wasm32-wasi 標準函式庫
#   Ubuntu: apt install clang lld wasi-libc libc++-18-dev-wasm32 libc++abi-18-dev-wasm32 libclang-rt-18-dev-wasm32
set -e
cd "$(dirname "$0")"
OUT=${OUT:-engine.wasm}
clang++ --target=wasm32-wasi -std=c++17 -O3 -ffast-math -msimd128 -fno-exceptions -fno-rtti \
  -mexec-model=reactor -Wl,--strip-all -Wl,--export=_initialize \
  engine_wasm.cpp ../src/gas_network.cpp ../src/engine.cpp ../src/presets.cpp ../src/engine_sound.cpp -o "$OUT"
{ printf '// 由 build.sh 自動產生：engine.wasm 的 base64\nwindow.ENGINE_WASM="'; base64 -w0 "$OUT"; printf '";\n'; } > engine-wasm.js
rm -f "$OUT"
ls -l engine-wasm.js
