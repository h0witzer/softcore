#!/bin/sh
# Builds the solver for the browser and puts it in one page: target/softcore-demo.html
cd "$(dirname "$0")/.." || exit 1
RUSTFLAGS="-C target-feature=+simd128" cargo $TOOLCHAIN build --offline --release -p softcore-demo --lib --target wasm32-unknown-unknown || exit 1
python - <<'PY'
import base64
w=base64.b64encode(open('target/wasm32-unknown-unknown/release/softcore_demo.wasm','rb').read()).decode()
open('target/softcore-demo.html','w',encoding='utf-8').write(open('demo/page.html',encoding='utf-8').read().replace('@@BOARD@@',open('demo/board.js',encoding='utf-8').read()).replace('@@WASM@@',w))
print('page', len(w)//1024, 'KB of solver')
PY
