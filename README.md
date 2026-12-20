# carrotpilot · CCNC HDA1 Rust

현대 쏘나타 등 **CCNC를 탑재한 CAN-FD HDA1 차량**을 위한 openpilot 브랜치입니다. [carrotpilot](https://github.com/ajouatom/openpilot)을 바탕으로 기기의 주행 프로세스와 화면을 Rust로 옮겼습니다. CCNC 계기판에 주변 차량과 차선을 표시하고, 앞차를 따라 감속할 때부터 정지 후 재출발할 때까지 가속도를 조절합니다.

> **운전자 주의** — openpilot은 운전자를 보조하며 자율주행을 지원하지 않습니다. 운전자는 항상 전방을 주시하고 즉시 차량을 제어할 준비를 해야 합니다. 이 브랜치는 comma.ai의 공식 지원이나 인증을 받지 않았습니다. 설치 전에 [안전 지침](docs/SAFETY.md)을 읽어 주세요.

[지원 차량과 설정](#지원-차량과-설정) · [주행 보조와 화면 표시](#주행-보조와-화면-표시) · [모델 선택과 기기 관리](#모델-선택과-기기-관리) · [실주행 성능 비교](#실주행-성능-비교) · [Rust 런타임 구성](#rust-런타임-구성) · [원본 프로젝트와 라이선스](#원본-프로젝트와-라이선스)

## 지원 차량과 설정

1. **차량 구성을 확인하세요.** [CCNC 계기판 확장 표시](docs/user/ko/settings.md#ccnc-display)는 카메라 SCC와 openpilot 종방향 제어를 함께 쓰는 지원 차량에서 동작합니다. 실제 표시 항목은 차량 지문과 계기판 메시지에 따라 달라집니다. 장치와 차량별 하네스, 설치 조건은 [원본 carrotpilot README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md)에서 확인하세요.
2. **브랜치와 패키지를 맞추세요.** 이 문서는 `Qualified4/openpilot`의 **`ccnc-hda1-rust`** 브랜치를 기준으로 합니다. 기기에는 체크아웃한 커밋에 맞는 [ARM64 런타임 패키지](docs/ccnc-hda1-rust-prebuilt.md)가 필요합니다.
3. **Carrot Web에서 기능을 선택하세요.** 기기와 같은 네트워크에서 기기의 7000번 포트로 접속합니다. CCNC 옵션은 **설정 → 차량·하드웨어 → CANFD·HDA**에 있습니다.
4. **설정별 적용 시점을 확인하세요.** 새 런타임은 재부팅할 때 적용됩니다. 각 옵션의 기본값과 적용 시점은 [한국어 설정 안내](docs/user/ko/settings.md)와 [English settings guide](docs/user/en/settings.md)에 정리되어 있습니다.

차선 분류, 주변 객체 표시와 USB eGPU 추론에는 실험 기능이 포함됩니다. 차량과 주행 조건에 따라 인식 오류가 발생하거나 표시가 늦어질 수 있습니다.

## 주행 보조와 화면 표시

### CCNC 계기판의 주변 차량과 차선 표시

| 기능 | 동작 | 링크 |
|---|---|---|
| **주변 객체 추적** | 지도 엔진이 레이더와 카메라의 관측 위치를 모델 차선 기준의 도로 좌표로 변환하고, 두 관측을 결합해 계기판에 `0x162` 메시지로 표시합니다. 모델이 도로 경계를 신뢰성 있게 인식하면 경계 밖의 객체는 차로 내 객체로 처리하지 않습니다. | [지도 엔진](rust/crates/ccnc-map/src/engine/mod.rs) · [도로 좌표](rust/crates/ccnc-map/src/engine/road_frame.rs) |
| **옆 차 추적** | 옆 차가 앞쪽(RF)에서 뒤쪽(RR)으로 이동하면 상대 속도로 중간 위치를 계산해 표시를 이어 갑니다. 후측방 경고(BSD)가 표시되는 동안에는 추정 위치를 유지합니다. | [후방 표시](rust/crates/ccnc-map/src/engine/rear_display.rs) |
| **객체 아이콘** | 화물차와 버스에는 대형차 아이콘을 씁니다. 카메라로 확인한 오토바이와 보행자는 각각의 아이콘으로 표시합니다. | [아이콘](rust/crates/card/src/brands/hyundai/ccnc_map.rs) |
| **차선 모양** | 모델이 인식한 차선의 위치와 곡률을 표시합니다. 차로 변경 중 차선 번호가 먼저 바뀌어도 차량이 실제로 차선을 넘을 때까지 기존 표시를 유지합니다. | [차선 표시](rust/crates/card/src/brands/hyundai/ccnc_lanes.rs) |
| **차선 분류** | 소형 모델이 점선과 실선, 흰색과 노란색을 구분합니다. 고속에서는 흰 점선과 실선 사이의 변화가 12 m 이상 이어져야 표시를 바꿉니다. | [분류 모델](rust/crates/ccnc-lane-type/assets/lane_strip_v4.json) |
| **분기·합류** | 현대 순정 내비게이션의 ADASIS 정보를 이용해 분기점과 합류점을 600 m 이내에서 예고합니다. 확정된 ATC 차로가 시작되면 알림음을 냅니다. | [내비 연동](rust/crates/card/src/brands/hyundai/navigation/navi_turn.rs) |

### 차로 변경과 방향지시등

| 기능 | 동작 | 링크 |
|---|---|---|
| **노란 실선** | 차선 인식과 `LaneChangeYellowSolid`를 모두 켜면 노란 실선이 확인된 방향으로 자동 차로 변경을 시작하지 않고 대기합니다. | [차선 판정](rust/crates/drivingd/src/lane_marking.rs) |
| **CAN-FD 방향지시등** | 운전자가 차선을 넘거나 모델이 차로 변경을 시작할 때 방향지시등을 켜도록 설정할 수 있습니다. 원터치 방향지시등 유지도 지원합니다. | [설정 안내](docs/user/ko/settings.md#ccnc-display) |
| **후측방 영상(BVM)** | 호환되는 순정 서라운드 뷰 메시지가 있는 차량은 `CanfdBvmView`로 표시 모드를 선택할 수 있습니다. | [영상 제어](rust/crates/card/src/brands/hyundai/lane_kick.rs) |

### 앞차 추종과 구간단속 속도 제어

| 기능 | 동작 | 링크 |
|---|---|---|
| **리무진 드라이브** | 앞차를 따라 감속할 때부터 정지와 재출발까지 가속도와 저크(가속도의 변화율)를 연속적으로 조정합니다. | [unified_long.rs](rust/crates/controlsd/src/unified_long.rs) |
| **감속 시점 조정** | 빠르게 달리는 앞차에 접근할 때 안전거리 여유를 미리 늘립니다. 여유가 클 때만 앞차의 저크에 부여하는 비용을 높여 감속이 후반에 몰리지 않도록 합니다. | [plannerd](rust/crates/plannerd) |
| **구간단속** | 순정 내비게이션의 구간단속 정보와 주행 거리로 평균속도를 관리합니다. 목표 속도의 보정 폭은 조정된 속도 주변으로 제한합니다. | [section_average.rs](rust/crates/card/src/brands/hyundai/navigation/section_average.rs) |

### mici 로봇 얼굴의 속도와 상태 표시

| 기능 | 동작 | 링크 |
|---|---|---|
| **속도 표시** | 설정 속도나 목표 속도가 바뀌면 큰 숫자로 표시합니다. 감속 중에는 제한 속도와 설정 속도를 나란히 표시합니다. | [숫자 표시](rust/crates/mici-face/src/rig.rs) |
| **표정·동작** | 감속 정도에 따라 표정이 달라집니다. 정차 중 주행 보조 활성화가 거부되면 고개를 젓고, 정차하거나 안정적으로 앞차를 따라갈 때는 운전자와 눈을 맞춥니다. 방지턱을 지날 때 반응하고 주차 후에는 잠듭니다. | [표정 제어](rust/crates/mici-face/src/player.rs) |
| **진행률** | eGPU 기동 진행률을 얼굴과 Carrot Web에서 확인할 수 있습니다. 정차 중에는 Carrot Web에서 얼굴 데모를 볼 수 있습니다. | [Carrot Web](docs/user/ko/carrot-web.md) |

## 모델 선택과 기기 관리

### 내장 모델과 USB eGPU 간 전환

| 기능 | 동작 | 링크 |
|---|---|---|
| **모델 선택** | Carrot Web에서 내장 모델 또는 USB eGPU 모델을 선택합니다. | [Carrot Web](docs/user/ko/carrot-web.md) |
| **워커 전환** | eGPU를 선택하면 `drivingd`가 내장 모델을 로드하면서 코어 4–6에서 eGPU 워커를 준비합니다. 인계 조건을 충족하면 워커를 코어 7로 옮깁니다. | [워커 준비](rust/crates/drivingd/src/recovery_task.rs) |
| **준비 실패** | eGPU 준비에 실패하면 내장 모델을 유지하고 제한된 횟수만큼 재시도합니다. | [복구 정책](rust/crates/drivingd/src/recovery_policy.rs) |

### Carrot Web 접속과 주행 기록 전송

| 기능 | 동작 | 링크 |
|---|---|---|
| **Carrot Web** | 같은 네트워크에서 기기의 7000번 포트로 접속합니다. 휴대폰과 태블릿에서도 설정을 바꾸고 업데이트 진행 상태와 실패 원인을 확인할 수 있습니다. | [접속 안내](docs/user/ko/carrot-web.md) |
| **Tailscale** | 원격 접속을 쓰려면 주차 중 설치 스크립트를 한 번 실행한 뒤 기기 설정에서 사용자 공간 Tailscale 연결을 켜거나 끕니다. | [설치](tools/tailscale/install_device_tailscale.sh) · [연결 관리](rust/crates/carrot-server/src/tailscale.rs) |
| **주행 기록 전송** | 주행 기록은 기기에 저장합니다. 여러 주행에서 원하는 구간을 골라 Road Viewer로 한 번에 보내고, 중단되면 이어 올립니다. 이 브랜치는 comma 서버에 기기를 등록하거나 원격으로 연결하지 않으며 주행 기록도 자동 업로드하지 않습니다. | [전송 코드](rust/crates/carrot-server/src/dashcam/road_viewer/transfer.rs) · [Road Viewer](https://github.com/Qualified4/roadviewer-ha) |

### 런타임 업데이트와 시험 부팅

| 기능 | 동작 | 링크 |
|---|---|---|
| **다운로드** | 주행 중에는 업데이트 프로세스를 시작하지 않습니다. 설치기는 커밋에 맞는 ARM64 패키지를 검증하며, 델타 업데이트를 지원하면 바뀐 파일만 내려받습니다. | [설치기](rust/crates/runtime-installer) |
| **시험 부팅** | 다운로드가 끝나고 재부팅하면 런처가 새 버전을 시험 부팅(`.update-trial`)합니다. 매니저가 정상적으로 준비되면 새 버전을 확정합니다. | [런처](rust/crates/runtime-launcher/src/bootstrap.rs) |
| **자동 복구** | 시험 부팅에 실패하면 이전 버전으로 자동 복구합니다. | [롤백](scripts/runtime_rollback.sh) |

## 실주행 성능 비교

기기 부하는 2026-12-20 BC(Behavior Conditioning, `ccnc-visiond` Adreno OpenCL GPU 적용) 실주행과 2026-12-19 BC(CPU 폴백)·Springbok 실주행에서 측정했습니다. Python 워커와 Rust 워커의 성능은 BC로, Rust 워커의 기동 순서를 바꾼 전후 차이는 Springbok으로 비교했습니다.

### BC 주행 중 코어별 CPU 사용률 (OpenCL 적용 전후)

mici(AGNOS 20.8)에서 `ccnc-visiond`에 내장 Adreno 630v2 OpenCL GPU를 적용한 2026-12-20 BC 두 주행(`000004ed--164e67119f` 85구간·85.0분, `000004ee--63dbf25b9e` 32구간·31.3분, 커밋 `f19695fef`, 합산 117구간·116.3분)과 OpenCL 복원 전인 2026-12-19 BC 주행(`000004ec--857a01170b` 22구간·21.2분, 커밋 `0fa402564`)을 비교했습니다. 8코어 평균 사용률은 **44.0% → 35.1%**로 8.9%p 줄었습니다(`000004ed` 34.9%, `000004ee` 35.4%).

![코어 0–7의 실주행 CPU 사용률과 코어 6·7 격리 구간](docs/assets/perf_core_load.svg)

커널은 `isolcpus=6,7`로 코어 6과 7을 격리합니다. 표의 FIFO 숫자는 실시간 우선순위입니다. CPU 사용률은 2초마다 `procLog.cpuTimes`에서 실제 경과 시간 중 유휴 시간과 입출력 대기 시간이 차지하는 비율을 빼서 구했습니다(12-20 표본 3,489구간, 12-19 표본 634구간).

| 코어 | 주요 작업과 우선순위 | BC CPU 폴백 (12-19) | BC OpenCL (12-20) | 변화 |
|---|---|---:|---:|---:|
| 0 | 공용 서비스·차량 검출 | 65.5% | 50.8% | −14.7%p |
| 1 | 공용 서비스·차량 검출 | 75.5% | 49.8% | −25.7%p |
| 2 | 공용 서비스·차량 검출, `sensord` FIFO 1, 인코더·I²C 인터럽트 | 60.6% | 38.2% | −22.4%p |
| 3 | 공용 서비스, `pandad` FIFO 54–56, `encoderd` FIFO 52, SPI FIFO 1 | 51.5% | 41.7% | −9.8%p |
| 4 | `plannerd`·`radarcan`·`radard` FIFO 51, `ccnc-mapd` FIFO 50, `ccnc-lane-type` nice 10 | 27.5% | 29.1% | +1.6%p |
| 5 | `card` FIFO 53, 화면 인터럽트 | 17.1% | 17.1% | 0.0%p |
| 6 | `selfdrived`·`controlsd` FIFO 53, `camerad` nice 0, UI nice 19, 카메라 인터럽트 | 29.7% | 29.3% | −0.4%p |
| 7 | `driving-modeld`·인계 후 eGPU 워커 FIFO 54, `dmonitoringmodeld` FIFO 5, GPU 인터럽트 | 24.4% | 24.5% | +0.1%p |
| **전체** | **8코어 평균** | **44.0%** | **35.1%** | **−8.9%p** |

12-20 주행에서 `openpilot-ccnc-visiond`의 평균 CPU 사용량(1코어 = 100%)은 **90.4% → 22.1%**로 줄었고, `customReserved4`의 광각 측면 처리 시간 평균은 557 ms → 122 ms로 단축됐으며 3 m/s 초과 주행 중에도 측면 프레임 10,650건을 처리했습니다(CPU 폴백 시 3 m/s 초과 휴식). USB eGPU는 주행 모델(`openpilot-usbgpu-worker`, 코어 7, 21.6%)이 별도로 사용합니다. 종방향 제어 활성 구간(`carControl.longActive`, 77.1%)의 8코어 평균은 34.9%, 비활성 구간은 35.5%이며, 시동 직후 0번 구간을 제외해도 35.0%로 차이는 0.1%p 미만입니다. 코어 0–3에서는 `locationd`·`torqued`·`paramsd`·`lagd`·`dmonitoringd`·`calibrationd`(FIFO 5)와 로그·웹 서비스가 함께 실행됩니다. `deviceState.gpuUsagePercent`는 로그에 0%로 기록됐고, `ccnc-visiond`의 `SCHED_IDLE` 실제 적용 여부도 로그에서 확인할 수 없었습니다.

### BC와 Springbok의 추론 시간, 프레임 누락, 온도와 메모리

아래 표는 **내장 모델이 기동하는 시간까지 포함한 전체 기록**입니다. p95는 측정값의 95백분위수이며, DM은 운전자 모니터링을 뜻합니다.

| 전체 주행 기록(내장 모델 기동 포함) | BC CPU 폴백 (12-19, `000004ec`) | BC OpenCL (12-20, `000004ed`+`000004ee`) | Springbok (12-19, `000004e9`) |
|---|---:|---:|---:|
| 주행 추론 평균 / p95 / 최대 (ms) | 25.8 / 26.7 / 42.7 | 26.0 / 27.1–27.3 / 96.2 | 25.7 / 26.4 / 38.4 |
| DM 추론 평균 / p95 / 최대 (ms) | 18.5 / 19.6 / 54.5 | 22.4 / 48.8–51.1 / 127.1 | 18.5 / 19.5 / 56.1 |
| 주행 / DM 프레임 번호 누락 | 0 / 0 | 2 / 27 | 0 / 10 |
| CPU 코어별 평균 / 최고 온도 (°C) | 47.8–50.4 / 54.5 | 44.2–45.7 / 51.9 | 40.5–42.8 / 48.3 |
| RAM 3,617 MiB 중 최저 여유 | 1,783 MiB | 1,699 MiB | 1,802 MiB |

12-20 주행에서는 `ccnc-visiond`와 `dmonitoringmodeld`가 내장 Adreno GPU를 함께 쓰면서 DM 추론 p95가 48.8–51.1 ms로 늘었고(누락 16건+11건), `ccnc-visiond` 최대 RSS 증가(116.9 → 280.1 MiB)로 최저 여유 RAM이 1,699 MiB로 소폭 줄었습니다. 주행마다 흡기 온도와 정차 비중(12-19 BC 25.3%, 12-20 BC 14.0%)이 달라 부하와 온도 차이를 단일 변경의 효과만으로 해석하기 어렵습니다.

### BC 모델의 USB eGPU 성능 비교 — Python 워커와 Rust 워커

같은 BC 모델(SHA-256 앞 8자리 `b6d68f7b`)을 사용했습니다. 기동 시간은 각 워커가 처음부터 실행된 주행에서, 추론과 자원 사용량은 같은 운영체제에서 eGPU로 전환한 뒤에 측정했습니다.

![BC 모델의 Python 워커와 Rust 워커별 추론 시간, 첫 출력 시간, CPU 사용률과 최대 메모리](docs/assets/perf_egpu_bc_compare.svg)

| 정상 기동 | 구형 Python 워커 | Rust 워커 |
|---|---:|---:|
| 운영체제 | AGNOS 19.8 | AGNOS 20.8 |
| 측정 기준 | 18회 중앙값 | 1회 실측 |
| 워커 시작 → 첫 eGPU 출력 | 39.25초 | 12.43초 |
| 부팅 → 첫 eGPU 출력 | 88.29초 | 26.60초 |

워커 시작은 `procLog`의 `startTime`, 첫 출력은 `modelBackendTransition`에서 출력이 `usbgpu`로 바뀐 `mono_time`을 기준으로 했습니다. Python 워커는 시작 후 35.79–50.39초, 부팅 후 81.59–99.68초에 첫 출력을 냈습니다. 운영체제와 빌드, 기동 순서가 달라 시간 차이를 워커 구현만의 효과로 볼 수 없습니다.

**전환 후 성능**은 AGNOS 20.8에서 측정했습니다. 두 워커 모두 약 20 Hz로 결과를 출력했고, 평균 추론 시간은 구형 Python 워커가 **44.60 ms**, Rust 워커가 **25.81 ms**였습니다.

| 측정 항목 | 구형 Python 워커 | Rust 워커 |
|---|---:|---:|
| 커밋·구간 | `b5fa8eb3e` · 20구간 | `0fa402564` · 22구간 |
| 주행 모델 출력 수 | 21,938 | 25,141 |
| 추론 평균 / p95 / 최대 (ms) | 44.60 / 45.59 / 47.16 | 25.81 / 26.61 / 28.23 |
| 루프 평균 / 최대 (ms) | 49.98 / 66.07 | 49.98 / 58.99 |
| 프레임 드롭 | 0 | 0 |
| 워커 평균 CPU(1코어 = 100%) / 최대 RSS | 57.5% / 164.8 MiB | 21.5% / 35.4 MiB |

| 측정 항목 | 첫 eGPU 출력부터 마지막 기록까지의 집계 방법 |
|---|---|
| 추론 시간 | 원본 rlog의 `modelBackendTransition` 전환 프레임(Python 2065, Rust 250)부터 `modelV2.modelExecutionTime`을 읽었습니다. |
| 루프와 프레임 | `runtimeTiming.metrics.loop_ms`의 표본 수 가중 평균과 최댓값을 구했습니다. 표본 수는 Python 21,938건, Rust 25,126건입니다. `dropped_frames`는 출력 프레임 번호와 대조했습니다. |
| CPU와 메모리 | 전환 후 `procLog`에 기록된 워커 본체만 집계했습니다. 워커 준비 중의 메모리와 자식 프로세스는 제외했습니다. |

### USB eGPU 기동 시간 단축 — Rust 워커 병렬 준비 전후 비교

| 변경 항목 | 동작 | 링크 |
|---|---|---|
| **워커 병렬 준비** | 기존에는 내장 모델을 로드하고 차량 정보(`CarParams`)를 받은 뒤에 eGPU 워커를 준비했습니다. 이제는 카메라 해상도가 정해지면 내장 모델 로드와 eGPU 워커 준비를 함께 시작합니다. | [daemon.rs](rust/crates/drivingd/src/daemon.rs) |
| **검증 결과 재사용** | 워커가 모델을 로드할 때 이미 검증한 PKL 파일을 재사용해 해시를 중복 계산하지 않습니다. | [load.rs](rust/crates/usbgpu/src/hcq_model/load.rs) |

![USB eGPU 기동 구조 비교. 내장 모델 로드 후 코어 0–3에서 준비하던 워커를 코어 4–6에서 내장 모델과 동시에 준비](docs/assets/egpu_boot_compare.svg)

이 변경(`366fd80b7`)은 USB eGPU 공통 기동 경로에 적용됩니다. Springbok 모델로 개선 전후를 한 번씩 측정했습니다.

| Springbok 측정 항목 | 개선 전 | 개선 후 | 변화 |
|---|---:|---:|---:|
| 커밋 | `27ff32a54` | `e343bf610` | |
| 부팅 → 첫 eGPU 출력 | 46.57초 | **34.60초** | **−26%** |
| 워커 시작 → 준비 완료 | 18.56초 | **10.55초** | **−43%** |

워커 준비 시간은 **8.01초** 줄었습니다. 부팅부터 첫 출력까지의 차이 **11.97초**에는 이번 변경 범위 밖인 `driving-modeld` 시작 전 단축분 2.85초도 포함됩니다. 같은 개선이 적용된 BC 주행에서는 부팅 후 26.60초에 첫 eGPU 출력이 나왔습니다.

## Rust 런타임 구성

### 기기에서 실행하는 프로세스와 라이브러리

기기의 주행 데몬, UI와 USB eGPU 워커는 Rust로 실행합니다.

| 영역 | 주요 크레이트와 역할 | 링크 |
|---|---|---|
| **실행 관리** | 매니저가 실행할 바이너리와 실행 조건을 정의합니다. | [프로세스 카탈로그](rust/crates/manager-catalog/src/catalog.rs) · [전체 크레이트](rust/crates) |
| **차량·CAN** | `card` (현대 CCNC 계기판·내비·방향지시등 포함), `pandad`, `panda-spi`, `can` | [차량 연동](rust/crates/card) |
| **인지·모델** | `camerad`, `modeld`, `drivingd` (주행 모델·eGPU 워커 관리), `dmonitoringd`, `dmonitoringmodeld`, `ccnc-visiond`, `ccnc-lane-type` | [모델 관리](rust/crates/drivingd) |
| **지도 엔진** | `ccnc-map` (계산 라이브러리), `ccnc-mapd` (프로세스) | [계산](rust/crates/ccnc-map) · [프로세스](rust/crates/ccnc-mapd) |
| **계획·제어** | `plannerd`, `radard`, `controlsd`, `selfdrived`, `locationd`, `paramsd`, `torqued` | [계획](rust/crates/plannerd) · [레이더](rust/crates/radard) · [제어](rust/crates/controlsd) · [상태 관리](rust/crates/selfdrived) |
| **화면·소리** | `ui-application`, `mici-face`, `mici-face-wasm`, `soundd` | [화면](rust/crates/ui-application) · [얼굴](rust/crates/mici-face) · [WASM](rust/crates/mici-face-wasm) · [소리](rust/crates/soundd) |
| **Carrot 연동** | `carrot-server` (Carrot Web 백엔드), `carrot-man` (내비·ADASIS 해석) | [웹 서버](rust/crates/carrot-server) · [내비](rust/crates/carrot-man) |
| **USB eGPU 추론** | `usbgpu` (USB eGPU 추론과 워커 실행) | [추론](rust/crates/usbgpu) · [워커](rust/crates/usbgpu/src/bin/worker.rs) |
| **기록·업데이트** | `loggerd`, `deleter`, `updated`, `runtime-installer`, `runtime-launcher` | [설치기](rust/crates/runtime-installer) · [런처](rust/crates/runtime-launcher) |
| **얼굴 렌더링** | 기기 UI와 Road Viewer가 장면 판단, 움직임과 도형을 구현한 순수 Rust 크레이트 `openpilot-mici-face`를 공유합니다. Road Viewer는 WASM과 Canvas2D로 같은 얼굴을 그립니다. | [연동 문서](rust/crates/mici-face/ROADVIEWER_INTEGRATION.md) |

### 이식 범위와 빌드 안내

| 항목 | 내용 | 링크 |
|---|---|---|
| **이식 범위** | 구형 Python 데몬과 UI, Python eGPU 대체 경로를 제거했습니다. Jetson·Jetlink 연동과 Bluetooth 리모컨은 더 이상 지원하지 않습니다. | [이식 문서](docs/user/ko/rust-port.md) |
| **빌드·검사** | 개발 환경에서 Rust 코드를 빌드하고 검증합니다. 모델 준비용 Python 도구, 네이티브 라이브러리와 Panda 펌웨어는 별도로 사용합니다. | [명령어](rust/README.md) |

## 원본 프로젝트와 라이선스

이 브랜치는 두 프로젝트와 기여자들의 작업을 바탕으로 하며, 원본의 변경 사항을 선별해 반영합니다.

| 항목 | 내용 | 링크 |
|---|---|---|
| **openpilot** | 메시지 형식(cereal), 주행 모델 입출력과 안전 모델의 기반입니다. | [commaai/openpilot](https://github.com/commaai/openpilot) |
| **carrotpilot** | 현대·기아 차량 지원, Carrot Web과 내비게이션 연동을 가져왔습니다. | [ajouatom/openpilot](https://github.com/ajouatom/openpilot) |
| **사용 안내** | 공통 기능과 설치 조건을 확인할 수 있습니다. | [원본 README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md) · [사용 설명서](https://g4iwnl.gitbook.io/carrotpilot) · [Wiki](https://github.com/ajouatom/openpilot/wiki) |
| **라이선스** | 소프트웨어 사용과 배포에는 저장소와 각 구성 요소의 라이선스가 적용됩니다. | [LICENSE](LICENSE) |

차량 제어와 표시 동작은 comma.ai 공식 배포판과 다르며 사용에 따른 책임은 사용자에게 있습니다.
