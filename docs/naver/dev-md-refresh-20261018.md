# dev-md upstream refresh and omitted signal features — #374

User request: review and port new upstream changes, complete omitted runtime features including QCOM traffic-signal inference, and avoid repeating CPU runaway. Previous CPU candidate is not yet user-tested.

Issue: https://github.com/bin9208/openpilot-rust/issues/374

Base Rust source: `80afd3c7e53b5e624fa4a488bd219581ec4a590c`.
Upstream: `8cf5570f6962bd9cb17ec384bbfa12a3a167a5a8` → `163c000e05641adea88e9221094d45c90c3e186d` (22 commits, 88 net changed paths).

## Design and execution

Port the final changed runtime behavior into existing Rust owners, retaining the SPI absolute sleep and bounded procfs reader. No wholesale upstream merge or Python runtime restoration. Parent implements and reviews directly; dev-md is the only integration destination. Preserve unrelated Athena working files and the separate #296 conversion.

1. Signal/planner: preserve red memory while honoring the existing finite positive lead boundary; mute signal notices when leadOne exists. Port cadence accounting and borrowed two-plane NV12 conversion. Add default-OFF lead-brake observation only after signal publication, at most 10 Hz, with the original 45/5 ms admission/work limits, bounded context and no control permission. Verify functional branches and CPU-work limits.
2. GPS: port the exact receive-only DBC profile, message freshness/consistency/freeze/heading policy, schema extension and four-source priority without renewing timestamps on handover. Verify schema/DBC wire identity and boundary sequences on host/ARM.
3. procLog: confirm existing identity cache pruning and native independent process startup cover the changed source requirements; exercise short-lived/PID-reuse and bounded-work regressions.
4. QCOM: complete genuine fixed-model graph production/admission/packaging through the existing native provider; do not relabel ONNX/PKL, inert fixtures or CPU inference as GPU execution. Retain automatic eligibility, single worker/process replacement, no CPU fallback and bounded waits. Necessary build-time model export compatibility is in scope; broad development-tool conversion is not.
5. Review all changed paths and historical gaps, update source ledger and focused evidence, inspect exact-SHA PR and post-push gates, build/seal/publish/public-install verify an exact-source AGNOS prerelease. User owns physical GPU/per-core CPU/thermal/startup/driving acceptance.

Alternative considered: whole upstream merge would overwrite Rust ownership and optimizations; wholesale historical API revalidation would duplicate #296 and does not measure these changed behaviors. Use focused native behavior and affected ARM checks, plus existing required CI.

## Acceptance status

Implementation and verification are in progress. Exact commands, source identities, results and release receipts will be recorded below before delivery. This document does not claim device execution or measured whole-device CPU savings.

## Implemented behavior and focused evidence

- Signal work retains one OpenCV thread and the original 20 Hz/50%-of-one-process-CPU target: `max(0, .05-wall, 2*cpu-wall)`. Checked borrowed Y/UV planes remove the packed NV12 allocation and an RGB clone; VisionIPC acquisition still copies its shared buffer, and its post-conversion frame-ID check remains. No zero-copy or device CPU result is claimed.
- Lead handover uses finite positive distance and the strict existing `distance-stop < 2m` boundary. The effective start veto clears while following, internal red memory remains, and the veto returns on lead loss. Signal notices are muted while any lead exists without consuming the alert cooldown. Native owner tests cover these paths; the retired moving-red assist remains inactive.
- Optional `LeadBrakeLights` is persistent/default OFF, display/log only. It runs after signal publication at most10Hz, only with <45ms signal work, limits projected crop to24,000px, uses bounded nonblocking context and a5ms work limit with500ms backoff. OFF50,000 calls create no subscription/output; busy work never decodes pixels. Display reads at most4097bytes/20Hz with cached Params and strict freshness/camera/frame/box checks. Actual upstream/native pixel and temporal comparison passes1,000 transitions, including37 confirmed candidates, without tolerance changes. These are synthetic camera inputs, not vehicle acceptance.
- Hyundai CAN GPS requires the actual unsigned little-endian DBC0x374 layout, not a car-name allowlist. Native state retains three consistent samples, travel/freeze/stale/bus/reverse and heading expiry rules.1,600 actual upstream/native transitions agree within1e-9; DBC mismatch and native owner handover tests pass. CarrotServ publishes independent source/fix times and never extrapolates an unknown course.24 source changed-method/native cereal publication cases pass with the existing fork navigation owner retained.
- Wire compatibility: `carState.vehicleGps` uses upstream tag104. Native `CarrotMan` already owns tags33..42 for navigation diagnostics; replacing them with upstream's new GPS fields would reinterpret existing logs. GPS fields therefore append at43..46 with identical names/types/semantics. This is a deliberate native ordinal difference, not raw ordinal parity with upstream33..36.
- Upstream procLog metadata/pruning and inherited-Python-heap changes are native equivalents: Collector keys PID/start ticks, verifies identity twice and prunes to the current seen set; existing PID reuse/exit/PSS tests pass. Rust manager children exec independently. Previous absolute SPI sleeps and1KiB procfs reserve remain unchanged.
- Genuine QCOM signal graphs are generated by the authenticated original tinygrad tree `2c7501785916e365318c31976d4aef5b6e44a332`, FP32 original ONNX initializers and genuine A630 compiler under ARM/QEMU. Detector49/classifier35 actual model kernels pass native sealed admission with fixed binding sizes and compiler/model/source identities; no GPU opens in admission. Model outputs are materialized contiguously. Driving/DM export defaults remain unchanged. Graphs belong under `rust/bin/signal-qcom/{detector,classifier}` so the existing sealer/installer owns every file. Runtime retains automatic eligibility, isolated worker ownership, blocking KGSL waits, no CPU fallback, and bounded restart policy. Physical GPU numerical/performance validation remains user-owned.

## Build and packaging requirements

Use the existing exact-source AGNOS runtime build and native sealer/publisher.

Host checks so far: card21, carrot-man5, planner18, signal-observer12 unit tests; source comparisons above; strict all-target owner Clippy passes. Focused ARM builds/execution, final CI, sealing and public installer verification are in progress. CPU/thermal/per-core/GPU/driving acceptance on the user's hardware remains pending.

Focused AGNOS ARM builds and QEMU execution pass for card21, carrot-man5, planner18, signal-observer12 and startup-ui10 tests.

Final CI reference repairs: regenerated selfdrived alert source hashes while asserting the TICI/MICI/DM2 alert vectors are unchanged; refreshed only the two Hyundai GPS DBC input identities and the affected generated hash, retaining the historical radar baseline and recording source overrides. Native DBC generation passes all7 library tests. CarState schema comparison canonicalizes absent/empty GPS struct pointers without dropping GPS fields;35,520 complete native/source ticks pass. Owned CarrotMan comparison first verifies GPS source, receipt ordering and source-specific freshness before normalizing independently sampled absolute clocks; source/coordinates/course validity remain exact, and deterministic GPS comparisons retain exact receipt times. The three rejecting clock regression tests and all12 actual owned Params/IPC/socket/upload scenarios pass using a freshly built current Params binding. Initial local reuse of an older Params binding exposed stale setting-key metadata; that old binding is not packaged or used for final evidence. No runtime thresholds or alerts were weakened.

The subsequent radard CI reaches its immutable IPC fixture check and exposes one further current-wire fingerprint: adding the unused `vehicleGps` pointer slot changes Cap'n Proto packet bytes. Both literal current-schema hashes are refreshed only after reproducing their failures locally. All6 preconditioning tests then pass, including all160 legacy packets compared field-for-field/default-for-default and the unchanged immutable legacy fixture hash. Packet construction, scheduling/anomalies, radar selection and production runtime code remain unchanged by this verification repair. Repository search found no additional fixed current-packet digest assertion of this kind. Earlier candidate packaging/install evidence is intermediate; final-source delivery gates and runtime identities are regenerated for the final commit.
