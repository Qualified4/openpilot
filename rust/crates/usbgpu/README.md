# Native USB GPU runtime (in progress)

For the standalone x86-64 ONNX worker, see [Windows and Linux loopback tests](WINDOWS_TEST.md).
The desktop workspace is separate from the device build and has its own lockfile.

This crate ports project USB GPU policy and tinygrad's USB/AMD host runtime to
Rust. It is an intermediate foundation, not a complete runtime or device-test
candidate. See `docs/naver/rust-usbgpu-154.md` for responsibilities and evidence.
The native GPU probe now has a bounded source/emulator comparison; physical
GPU execution remains unvalidated. Issue 269 stages the genuine source-pinned
generic model and native companions, with ARM/QEMU admission and offline model
setup evidence in `docs/naver/rust-usbgpu-package-assets-269.md`.

Source families are explicit: the repository's tinygrad runtime and the pinned
Cinque v3 artifact's newer HCQ2 runtime have different graph representations.
The preserved implementation includes bridge, allocation, discovery, firmware,
AMD queues, HCQ2 loading/dispatch and worker/client code. Full pinned-model
numerical acceptance is unresolved: the current emulator run produced NaNs and
its source replay timed out. The native executable runs without Python, but
`client.rs` selects the original Python worker for eligible installed catalog
models unless native execution is forced. Python files under `rust/tools/`
are developer-only source oracles and metadata generators.

The tinygrad-derived code and generated register/C-layout data retain the MIT
notice in `LICENSE.tinygrad`. `assets/amd-metadata.json` records each original
source path and SHA-256. Regenerate/verify it with
`rust/tools/generate_usbgpu_amd_metadata.py`; this reads declarative syntax only.
The original generator records ROCm kernel-driver and linux-firmware revisions
in `tinygrad_repo/tinygrad/runtime/autogen/am/__init__.py`.

Firmware remains an external native dependency. Every loaded blob must match
the original pinned SHA-256 table. The issue 269 package includes the eight
matching AMD firmware files with their original linux-firmware notice; small
validation graphs remain outside the production package. The libusb ABI header
has separate LGPL terms and provenance in `native/README.md`.

The inherited stock-UAS stale result-window bug is intentionally corrected;
see `docs/naver/rust-usbgpu-uas-160.md`. All other stated comparisons are bounded
to their recorded scenarios and do not establish device timing or performance.
