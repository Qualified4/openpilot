#!/usr/bin/env bash
# Builds mici_face.wasm and puts it with its ES module into <out dir>. Needs only cargo and
# `rustup target add wasm32-unknown-unknown`. A copy outside the repository needs MICI_FACE_WASM_SRC,
# the path of rust/crates/mici-face-wasm.
set -euo pipefail
out=$(realpath -m "${1:?usage: build.sh <out dir>}")
cd "${MICI_FACE_WASM_SRC:-$(dirname "$0")}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$PWD/target}"
cargo build --locked --release --lib --target wasm32-unknown-unknown
mkdir -p "$out"
cp "$CARGO_TARGET_DIR/wasm32-unknown-unknown/release/openpilot_mici_face_wasm.wasm" "$out/mici_face.wasm"
cp web/mici-face.js web/demo.html build.sh ../mici-face/ROADVIEWER_INTEGRATION.md "$out/"
ls -l "$out"
