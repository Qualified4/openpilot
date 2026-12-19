[원본 carrotpilot README → ajouatom/openpilot · carrot-wip](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md)

# carrotpilot · CCNC HDA1 Rust

현대 CCNC HDA1 차량(쏘나타 등 CAN-FD HDA1 구성)을 위한 openpilot 저장소입니다. [ajouatom/openpilot](https://github.com/ajouatom/openpilot)의 carrotpilot을 기반으로 하며, **Rust 기기 런타임**에 CCNC 계기판 표시, 주변 차량 지도 엔진, 통합 종방향 제어, mici 로봇 얼굴 UI, 로그 전송과 원자적 업데이트를 더했습니다. 작업 브랜치는 **`ccnc-hda1-rust`**입니다.

공통 기능·지원 장치·차량별 하네스와 설치 조건은 [원본 README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md), [CarrotPilot 사용 설명서](https://g4iwnl.gitbook.io/carrotpilot), [원본 Wiki](https://github.com/ajouatom/openpilot/wiki)를 참고하세요. 아래는 이 브랜치의 추가·변경 사항입니다.

## 원본과의 관계

| 구분 | 내용 |
|---|---|
| [commaai/openpilot](https://github.com/commaai/openpilot) | 기반 운전자 보조 시스템. 메시지 형식(cereal), 주행 모델 입출력, 안전 모델의 출처입니다. |
| [ajouatom/openpilot](https://github.com/ajouatom/openpilot) (carrotpilot) | 현대·기아 기능, Carrot Web, carrot 내비 연동 등의 출처입니다. 상류 변경은 선별해 이식합니다. |
| 이 저장소 (`ccnc-hda1-rust`) | Rust 런타임, CCNC HDA1 계기판·지도 엔진, 종방향 제어, mici 얼굴 UI, 업데이트 구조를 바꿨습니다. comma 서버 연결(등록·원격 연결·로그 자동 업로드)은 하지 않습니다. |

## Rust 런타임 구성

기기의 주행 데몬과 UI, USB eGPU 워커는 모두 Rust로 실행합니다. 구형 Python 데몬·UI와 Python eGPU 대체 경로, Jetson·Jetlink 연동, Bluetooth 리모컨 지원은 제거했습니다. 내장 모델과 USB eGPU를 지원하며, 모델 준비용 Python 도구와 네이티브 라이브러리, Panda 펌웨어는 별도로 사용합니다.

프로세스 관리자가 아래 크레이트의 네이티브 바이너리를 실행합니다. 실행 목록과 조건은 [프로세스 카탈로그](rust/crates/manager-catalog/src/catalog.rs)가 기준입니다. 전체 크레이트는 [`rust/crates/`](rust/crates)에 있습니다.

| 영역 | 크레이트 |
|---|---|
| 차량 인터페이스·CAN | [`card`](rust/crates/card) (현대 CCNC 계기판·내비·깜빡이 포함), `pandad`, `panda-spi`, `can` |
| 인지·주행 모델 | `camerad`, `modeld`, [`drivingd`](rust/crates/drivingd) (주행 모델·eGPU 워커 관리), `dmonitoringd`, `dmonitoringmodeld`, `ccnc-visiond`, `ccnc-lane-type` |
| 지도 엔진 | [`ccnc-map`](rust/crates/ccnc-map) (계산 라이브러리), [`ccnc-mapd`](rust/crates/ccnc-mapd) (프로세스) |
| 계획·제어 | [`plannerd`](rust/crates/plannerd), [`radard`](rust/crates/radard), [`controlsd`](rust/crates/controlsd), [`selfdrived`](rust/crates/selfdrived), `locationd`, `paramsd`, `torqued` |
| 화면·소리 | [`ui-application`](rust/crates/ui-application), [`mici-face`](rust/crates/mici-face), [`mici-face-wasm`](rust/crates/mici-face-wasm), [`soundd`](rust/crates/soundd) |
| Carrot 연동 | [`carrot-server`](rust/crates/carrot-server) (Carrot Web 백엔드), [`carrot-man`](rust/crates/carrot-man) (내비·ADASIS 해석) |
| eGPU·외부 추론 | [`usbgpu`](rust/crates/usbgpu) ([USB eGPU 워커](rust/crates/usbgpu/src/bin/worker.rs)) |
| 기록·업데이트 | `loggerd`, `deleter`, `updated`, [`runtime-installer`](rust/crates/runtime-installer), [`runtime-launcher`](rust/crates/runtime-launcher) |

빌드·검사 명령은 [rust/README.md](rust/README.md), 이식 현황은 [Rust 런타임 안내](docs/user/ko/rust-port.md)를 참고하세요.

## 추가·변경 기능

### mici 로봇 얼굴 UI

| 기능 | 내용 | 안내 |
|---|---|---|
| 공용 얼굴 크레이트 | 장면 판단·움직임·도형을 순수 Rust 크레이트 `openpilot-mici-face`에 두고, 기기 UI와 Road Viewer(WASM·Canvas2D)가 같은 코드를 씁니다. | [Road Viewer 연동](rust/crates/mici-face/ROADVIEWER_INTEGRATION.md) |
| 큰 숫자 | 설정 속도·목표 속도의 모든 변경을 같은 큰 숫자로 보여 주고, 감속 중에는 제한 속도와 설정 속도를 나란히 표시합니다. | [rig.rs](rust/crates/mici-face/src/rig.rs) |
| 표정 | 감속 정도별 표정, 정차 중 인게이지 거부 시 고개 도리도리, 정차·평온 추종 중 운전자 시선 맞춤, 실제 방지턱 통과 반응, 주차 후 수면 등이 있습니다. | [player.rs](rust/crates/mici-face/src/player.rs) |
| 상태 표시 | eGPU 시작 진행률을 얼굴과 Carrot Web에 표시합니다. 정차 중 Carrot Web에서 얼굴 데모를 볼 수 있습니다. | [Carrot Web 안내](docs/user/ko/carrot-web.md) |

### CCNC 계기판 표시와 지도 엔진

| 기능 | 내용 | 안내 |
|---|---|---|
| 지도 엔진 | 레이더와 카메라 관측을 모델 차선 기준 도로 좌표에 맞춰 융합해 주변 객체를 추적하고 계기판(0x162)에 표시합니다. 신뢰할 수 있는 모델 도로 경계 바깥 관측은 차로 객체로 쓰지 않습니다. | [엔진](rust/crates/ccnc-map/src/engine/mod.rs) · [도로 좌표](rust/crates/ccnc-map/src/engine/road_frame.rs) |
| 옆 차 앞뒤 인계 | 옆 차가 앞(RF)에서 뒤(RR)로 지나갈 때 표시를 끊지 않고 이어 주며, 상대 속도를 따라 위치를 보간합니다. BSD 경고 동안에는 추정 위치를 유지합니다. | [후방 표시](rust/crates/ccnc-map/src/engine/rear_display.rs) |
| 모델 기반 차선 | 모델 차선 위치·곡률을 반영하고, 차로 변경 중 차선 번호가 먼저 바뀌어도 실제 통과가 확인될 때까지 표시를 이어 갑니다. | [차선 표시](rust/crates/card/src/brands/hyundai/ccnc_lanes.rs) |
| 차선 종류·색상 | 소형 모델로 점선·실선과 흰색·노란색을 판별합니다. 고속에서 흰 점선↔실선 전환은 12 m 이상 확인된 경우에만 바꿉니다. | [모델 정보](rust/crates/ccnc-lane-type/assets/lane_strip_v4.json) |
| 순정 내비 분기·합류 | 현대 순정 내비(ADASIS)의 분기·합류를 600 m 이내에서 예고하고, 확정된 ATC 차로 시작에 알림음을 냅니다. | [navi_turn.rs](rust/crates/card/src/brands/hyundai/navigation/navi_turn.rs) |
| 주변 객체 아이콘 | 화물차·버스는 대형차 아이콘, 카메라로 확인한 오토바이·보행자는 해당 아이콘으로 표시합니다. | [아이콘](rust/crates/card/src/brands/hyundai/ccnc_map.rs) |

### 종방향 제어

| 기능 | 내용 | 안내 |
|---|---|---|
| 리무진 드라이브 | 통합 종방향 제어로, 선행차를 따라 감속하는 구간부터 최종 정지와 재출발까지 가속도와 저크를 이어서 조정합니다. | [unified_long.rs](rust/crates/controlsd/src/unified_long.rs) |
| 후반 감속 피크 완화 | 빠르게 달리는 앞차에 접근할 때 안전 거리 여유를 미리 늘리고, 여유가 클 때만 앞차 저크 비용을 키워 감속이 끝에 몰리지 않게 합니다. | [plannerd](rust/crates/plannerd) |
| 구간단속 평균속도 보정 | 순정 내비 구간단속 정보와 주행 거리로 구간 평균속도를 관리해 목표 속도를 보정합니다. 보정 폭은 조정된 속도 주변으로 제한합니다. | [section_average.rs](rust/crates/card/src/brands/hyundai/navigation/section_average.rs) |

### 주행 모델과 eGPU

| 기능 | 내용 | 안내 |
|---|---|---|
| USB 연결 eGPU | 내장 모델 외에 USB 연결 eGPU 모델을 사용할 수 있습니다. `drivingd`가 eGPU 워커를 준비해 넘겨받고, 실패하면 내장 경로를 유지한 채 제한된 횟수로 재시도합니다. 모델은 Carrot Web에서 선택합니다. | [복구 정책](rust/crates/drivingd/src/recovery_policy.rs) |
| 빠른 기동 | 내장 모델 기동과 eGPU 준비를 겹쳐 진행합니다. 준비 중에는 코어 4~6을 쓰고, 인계할 때 코어 7로 옮깁니다. | [워커 준비](rust/crates/drivingd/src/recovery_task.rs) |

### 차로 변경·깜빡이

| 기능 | 내용 | 안내 |
|---|---|---|
| 노란 실선 차로 변경 대기 | 차선 인식과 `LaneChangeYellowSolid`가 켜져 있으면 유효한 노란 실선 방향의 자동 차로 변경을 대기시킵니다. | [판정](rust/crates/drivingd/src/lane_marking.rs) |
| CAN-FD 차로 변경 깜빡이 | 수동 차선 통과와 모델 차로 변경 시작에 맞춰 깜빡이를 켜는 옵션입니다. 원터치 깜빡이 유지도 지원합니다. | [CCNC 설정](docs/user/ko/settings.md#ccnc-display) |
| BVM 표시 | 호환되는 순정 서라운드 뷰 메시지가 있는 차량에서 `CanfdBvmView`로 후측방 영상 모드를 고릅니다. | [lane_kick.rs](rust/crates/card/src/brands/hyundai/lane_kick.rs) |

### Carrot Web·로그·업데이트

| 기능 | 내용 | 안내 |
|---|---|---|
| Carrot Web | 기기와 같은 네트워크에서 포트 7000으로 접속합니다. 모바일·태블릿 화면을 지원하며 설정, 업데이트 상태와 실패 원인, eGPU 진행률을 보여 줍니다. | [Carrot Web 안내](docs/user/ko/carrot-web.md) |
| Tailscale(선택) | 기기 설정에서 사용자 공간 Tailscale 연결을 켜고 끌 수 있습니다. 실행 파일은 주차 상태에서 [설치 스크립트](tools/tailscale/install_device_tailscale.sh)로 한 번 설치합니다. | [관리 구현](rust/crates/carrot-server/src/tailscale.rs) |
| Road Viewer 전송 | 여러 주행에서 고른 구간을 한 번에 보내고, 중단되면 이어 올립니다. 로그는 기기에 기록하며 comma 서버로 자동 업로드하지 않습니다. | [전송 구현](rust/crates/carrot-server/src/dashcam/road_viewer/transfer.rs) · [Road Viewer](https://github.com/Qualified4/roadviewer-ha) |
| 런타임 업데이트 | 커밋에 맞는 ARM64 패키지를 검증하고, 지원되면 바뀐 파일만 델타로 받습니다. 주행 중에는 업데이트 프로세스를 시작하지 않습니다. 새 버전은 시험 부팅(`.update-trial`) 상태로 시작하고, 매니저가 정상 준비되면 확정합니다. 시험 부팅이 시작에 실패하면 이전 버전으로 자동 복구합니다. | [런타임 설치기](rust/crates/runtime-installer) · [런처](rust/crates/runtime-launcher/src/bootstrap.rs) · [롤백](scripts/runtime_rollback.sh) |

## 기기 성능 실측

### 코어 배치와 실주행 부하

![Core 0~7 실주행 CPU 사용률: BC와 Springbok 비교, 코어 6·7 격리](docs/assets/perf_core_load.svg)

mici(AGNOS 20.8) 실주행 두 번을 비교했습니다. BC는 약 21분(22구간, 커밋 `0fa402564`), Springbok은 약 24분(25구간, 커밋 `e343bf610`)입니다.

커널은 `isolcpus=6,7`로 코어 6·7을 격리합니다. FIFO 숫자는 실시간 우선순위입니다. CPU 사용률은 `procLog.cpuTimes`에서 2초마다 실제 경과 시간 중 유휴·입출력 대기 비율을 빼서 구했습니다.

| 코어 | 주요 작업과 우선순위 | BC | Springbok |
|---|---|---:|---:|
| 0 | 공용 서비스·차량 검출 | 65.5% | 63.3% |
| 1 | 공용 서비스·차량 검출 | 75.5% | 71.3% |
| 2 | 공용 서비스·차량 검출, `sensord` FIFO 1, 인코더·I²C 인터럽트 | 60.6% | 56.2% |
| 3 | 공용 서비스, `pandad` FIFO 54~56, `encoderd` FIFO 52, SPI FIFO 1 | 51.5% | 49.3% |
| 4 | `plannerd`·`radarcan`·`radard` FIFO 51, `ccnc-mapd` FIFO 50, `ccnc-lane-type` nice 10 | 27.5% | 27.0% |
| 5 | `card` FIFO 53, 화면 인터럽트 | 17.1% | 17.0% |
| 6 | `selfdrived`·`controlsd` FIFO 53, `camerad` nice 0, UI nice 19, 카메라 인터럽트 | 29.7% | 29.5% |
| 7 | `driving-modeld`·인계 후 eGPU 워커 FIFO 54, `dmonitoringmodeld` FIFO 5, GPU 인터럽트 | 24.4% | 24.3% |
| **전체** | **8코어 평균** | **44.0%** | **42.3%** |

코어 0~3에서는 `locationd`·`torqued`·`paramsd`·`lagd`·`dmonitoringd`·`calibrationd`(FIFO 5)와 로그·웹 서비스가 함께 실행됩니다. `ccnc-visiond`는 코어 0~2에서 실행하며, 코드의 `SCHED_IDLE` 설정은 로그에서 확인할 수 없었습니다.

| 전체 주행 기록(내장 모델 기동 포함) | BC | Springbok |
|---|---:|---:|
| 주행 추론 평균 / p95 / 최대 (ms) | 25.8 / 26.7 / 42.7 | 25.7 / 26.4 / 38.4 |
| 운전자 모니터링(DM) 추론 평균 / p95 / 최대 (ms) | 18.5 / 19.6 / 54.5 | 18.5 / 19.5 / 56.1 |
| 주행 / DM 프레임 번호 누락 | 0 / 0 | 0 / 10 |
| CPU 코어별 평균 / 최고 온도 (°C) | 47.8~50.4 / 54.5 | 40.5~42.8 / 48.3 |
| RAM 3,617 MiB 중 최저 여유 | 1,783 MiB | 1,802 MiB |

Springbok의 DM 프레임 번호는 한 번에 10개 건너뛰었습니다. 흡기 온도와 정차 비중이 달라 CPU 부하와 온도 차이를 모델만의 영향으로 해석하기 어렵습니다.

### USB eGPU에서 같은 BC 모델을 실행한 결과

![BC 모델 USB eGPU: 구형 Python 워커와 Rust 워커의 추론 시간, 첫 출력, CPU, 메모리 비교](docs/assets/perf_egpu_bc_compare.svg)

Behavior Conditioning(BC, 모델 SHA-256 앞 8자리 `b6d68f7b`)을 사용한 AGNOS 20.8 실주행입니다. 첫 eGPU 출력부터 마지막 기록까지 비교했습니다.

| 측정 항목 | 구형 Python 워커 | Rust 워커 |
|---|---:|---:|
| 커밋·구간 | `b5fa8eb3e` · 20구간 | `0fa402564` · 22구간 |
| 주행 모델 출력 수 | 21,938 | 25,141 |
| 추론 평균 / p95 / 최대 (ms) | 44.60 / 45.59 / 47.16 | 25.81 / 26.61 / 28.23 |
| 루프 평균 / 최대 (ms) | 49.98 / 66.07 | 49.98 / 58.99 |
| 프레임 드롭 | 0 | 0 |
| 워커 평균 CPU(1코어 = 100%) / 최대 RSS | 57.5% / 164.8 MiB | 21.5% / 35.4 MiB |
| 워커 시작 → 첫 eGPU 출력 | 45.19초 | 12.43초 |
| 부팅 → 첫 eGPU 출력 | 154.49초 | 26.60초 |

두 워커 모두 약 20 Hz로 출력했습니다. 구형 빌드에서는 먼저 시작한 Rust 워커가 종료된 뒤 Python 워커로 전환했습니다. 부팅 시간에는 이 실패와 재시도가 포함되며, 두 주행은 빌드와 기동 방식도 다릅니다.

원본 rlog의 `modelBackendTransition` 전환 프레임(각각 2065, 250)부터 `modelV2.modelExecutionTime`을 집계했습니다. 루프는 `runtimeTiming.metrics.loop_ms`의 표본 수 가중 평균과 최대값(각각 21,938건, 25,126건)이며, `dropped_frames`와 출력 프레임 번호를 대조했습니다. CPU와 RSS는 전환 후 `procLog`에 기록된 워커 본체만 집계해 준비 중 메모리와 자식 프로세스는 제외했습니다.

### USB eGPU 기동 시간 단축

Rust 워커의 기동 개선(`366fd80b7`)은 특정 모델이 아닌 USB eGPU 공통 기동 경로에 적용됩니다. 전후 차이는 Springbok 모델로 한 번씩 측정했습니다.

| Springbok 측정 항목 | 개선 전 | 개선 후 | 변화 |
|---|---:|---:|---:|
| 커밋 | `27ff32a54` | `e343bf610` | |
| 부팅 → 첫 eGPU 출력 | 46.57초 | **34.60초** | **−26%** |
| 워커 시작 → 준비 완료 | 18.56초 | **10.55초** | **−43%** |

부팅부터 첫 출력까지 줄어든 11.97초에는 변경 범위 밖인 `driving-modeld` 시작 전 단축분 2.85초도 포함됩니다. 같은 개선이 들어간 BC 주행에서도 부팅 후 26.60초 만에 첫 eGPU 출력이 나왔습니다.

## 지원 조건과 적용 방법

1. **차량과 구성을 확인합니다.** CCNC 확장 표시는 카메라 SCC와 openpilot 종방향 제어를 쓰는 지원 CAN-FD HDA1 차량이 대상입니다. 계기판 메시지와 차량 지문에 따라 적용 범위가 달라집니다. [CCNC 설정](docs/user/ko/settings.md#ccnc-display)
2. **브랜치와 런타임 패키지를 확인합니다.** 추가 기능은 `Qualified4/openpilot`의 **`ccnc-hda1-rust`** 기준입니다. 기기는 체크아웃 커밋에 맞는 ARM64 런타임 패키지를 사용합니다. [사전 빌드 안내](docs/ccnc-hda1-rust-prebuilt.md)
3. **Carrot Web에서 설정합니다.** CCNC 옵션은 **설정 → 차량·하드웨어 → CANFD·HDA**에 있습니다. [전체 설정 안내](docs/user/ko/settings.md)
4. **반영 시점을 확인합니다.** 새 런타임은 재부팅 시 적용됩니다. 옵션별 기본값과 반영 시점은 설정 안내를 따릅니다.

차선 분류, 주변 객체 표시, eGPU 경로에는 실험 기능이 포함됩니다. 차량과 주행 조건에 따라 인식 오류나 표시 지연이 생길 수 있습니다.

## 문서·출처

- [한국어 설정 안내](docs/user/ko/settings.md) · [English settings guide](docs/user/en/settings.md)
- [Carrot Web](docs/user/ko/carrot-web.md) · [Rust 런타임](docs/user/ko/rust-port.md) · [CCNC HDA1 Rust 사전 빌드](docs/ccnc-hda1-rust-prebuilt.md)
- [원본 carrotpilot README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md) · [사용 설명서](https://g4iwnl.gitbook.io/carrotpilot) · [Wiki](https://github.com/ajouatom/openpilot/wiki)

## 안전·라이선스

이 저장소는 [carrotpilot](https://github.com/ajouatom/openpilot), [openpilot](https://github.com/commaai/openpilot)과 각 프로젝트 기여자의 작업을 기반으로 합니다. 차량 제어와 표시 동작은 comma.ai 공식 배포판과 다르며, 공식 지원이나 인증을 받지 않았습니다. openpilot은 운전자 보조 시스템이고 자율주행이 아닙니다. 운전자는 항상 전방을 주시하고 즉시 차량을 제어할 준비를 해야 하며, 사용에 따른 책임은 사용자에게 있습니다. 사용·설치 전 원본의 지원 조건과 주의사항, [SAFETY.md](docs/SAFETY.md)를 확인하세요.

라이선스는 [LICENSE](LICENSE)와 각 구성 요소의 라이선스 표시를 따릅니다.
