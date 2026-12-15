[원본 carrotpilot README → ajouatom/openpilot · carrot-wip](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md)

# carrotpilot · CCNC HDA1 Rust

현대 CCNC HDA1 차량(쏘나타 등 CAN-FD HDA1 구성)을 위한 openpilot 저장소입니다. [ajouatom/openpilot](https://github.com/ajouatom/openpilot)의 carrotpilot을 기반으로 하며, 기기에서 도는 프로세스 대부분을 **Rust 네이티브 바이너리**로 옮긴 런타임에 CCNC 계기판 표시, 주변 차량 지도 엔진, 통합 종방향 제어, mici 로봇 얼굴 UI, 로그 전송과 원자적 업데이트를 더했습니다. 작업 브랜치는 **`ccnc-hda1-rust`**입니다.

공통 기능·지원 장치·차량별 하네스와 설치 조건은 [원본 README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md), [CarrotPilot 사용 설명서](https://g4iwnl.gitbook.io/carrotpilot), [원본 Wiki](https://github.com/ajouatom/openpilot/wiki)를 참고하세요. 아래는 이 브랜치의 추가·변경 사항입니다.

## 원본과의 관계

| 구분 | 내용 |
|---|---|
| [commaai/openpilot](https://github.com/commaai/openpilot) | 기반 운전자 보조 시스템. 메시지 형식(cereal), 주행 모델 입출력, 안전 모델의 출처입니다. |
| [ajouatom/openpilot](https://github.com/ajouatom/openpilot) (carrotpilot) | 현대·기아 기능, Carrot Web, carrot 내비 연동 등의 출처입니다. 상류 변경은 선별해 이식합니다. |
| 이 저장소 (`ccnc-hda1-rust`) | Rust 런타임, CCNC HDA1 계기판·지도 엔진, 종방향 제어, mici 얼굴 UI, 업데이트 구조를 바꿨습니다. comma 서버 연결(등록·원격 연결·로그 자동 업로드)은 하지 않습니다. |

## Rust 런타임 구성

프로세스 관리자가 아래 크레이트의 네이티브 바이너리를 실행합니다. 실행 목록과 조건은 [프로세스 카탈로그](rust/crates/manager-catalog/src/catalog.rs)가 기준입니다. 전체 크레이트는 [`rust/crates/`](rust/crates)에 있습니다.

| 영역 | 크레이트 |
|---|---|
| 차량 인터페이스·CAN | [`card`](rust/crates/card) (현대 CCNC 계기판·내비·깜빡이 포함), `pandad`, `panda-spi`, `can` |
| 인지·주행 모델 | `camerad`, `modeld`, [`drivingd`](rust/crates/drivingd) (주행 모델·eGPU 워커 관리), `dmonitoringd`, `dmonitoringmodeld`, `ccnc-visiond`, `ccnc-lane-type` |
| 지도 엔진 | [`ccnc-map`](rust/crates/ccnc-map) (계산 라이브러리), [`ccnc-mapd`](rust/crates/ccnc-mapd) (프로세스) |
| 계획·제어 | [`plannerd`](rust/crates/plannerd), [`radard`](rust/crates/radard), [`controlsd`](rust/crates/controlsd), [`selfdrived`](rust/crates/selfdrived), `locationd`, `paramsd`, `torqued` |
| 화면·소리 | [`ui-application`](rust/crates/ui-application), [`mici-face`](rust/crates/mici-face), [`mici-face-wasm`](rust/crates/mici-face-wasm), [`soundd`](rust/crates/soundd) |
| Carrot 연동 | [`carrot-server`](rust/crates/carrot-server) (Carrot Web 백엔드), [`carrot-man`](rust/crates/carrot-man) (내비·ADASIS 해석) |
| eGPU·외부 추론 | [`usbgpu`](rust/crates/usbgpu) (USB GPU 런타임 이식, 진행 중), [`jetlink`](rust/crates/jetlink) (Android 태블릿 추론 실험) |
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
| 2차 앞차 | 경로 위 두 번째 앞차를 비어 있는 0x162 대체 슬롯(`FF_DETECT_ALT`)에 표시합니다. | [계기판 필드](rust/crates/card/src/brands/hyundai/cluster_fields.rs) |
| 모델 기반 차선 | 모델 차선 위치·곡률을 반영하고, 차로 변경 중 차선 번호가 먼저 바뀌어도 실제 통과가 확인될 때까지 표시를 이어 갑니다. | [차선 표시](rust/crates/card/src/brands/hyundai/ccnc_lanes.rs) |
| 차선 종류·색상 | 소형 모델로 점선·실선과 흰색·노란색을 판별합니다. 고속에서 흰 점선↔실선 전환은 12 m 이상 확인된 경우에만 바꿉니다. | [모델 정보](rust/crates/ccnc-lane-type/assets/lane_strip_v4.json) |
| 순정 내비 분기·합류 | 현대 순정 내비(ADASIS)의 분기·합류를 600 m 이내에서 예고하고, 확정된 ATC 차로 시작에 알림음을 냅니다. | [navi_turn.rs](rust/crates/card/src/brands/hyundai/navigation/navi_turn.rs) |
| 주변 객체 아이콘 | 화물차·버스는 대형차 아이콘, 카메라로 확인한 오토바이·보행자는 해당 아이콘으로 표시합니다. | [아이콘](rust/crates/card/src/brands/hyundai/ccnc_map.rs) |

### 종방향 제어

| 기능 | 내용 | 안내 |
|---|---|---|
| 리무진 드라이브 | 통합 종방향 제어로, 선행차를 따라 감속하는 구간부터 최종 정지와 재출발까지 가속도와 저크를 이어서 조정합니다. | [unified_long.rs](rust/crates/controlsd/src/unified_long.rs) |
| 후반 감속 피크 완화 | 빠르게 접근하는 앞차에 대해 안전 거리 여유를 미리 늘리고, 여유가 클 때만 앞차 저크 비용을 키워 감속이 끝에 몰리지 않게 합니다. | [plannerd](rust/crates/plannerd) |
| 구간단속 평균속도 보정 | 순정 내비 구간단속 정보와 주행 거리로 구간 평균속도를 관리해 목표 속도를 보정합니다. 보정 폭은 조정된 속도 주변으로 제한합니다. | [section_average.rs](rust/crates/card/src/brands/hyundai/navigation/section_average.rs) |

### 주행 모델과 eGPU

| 기능 | 내용 | 안내 |
|---|---|---|
| USB 연결 eGPU | 내장 모델 외에 USB 연결 eGPU 모델을 사용할 수 있습니다. `drivingd`가 eGPU 워커를 준비해 넘겨받고, 실패하면 내장 경로를 유지한 채 제한된 횟수로 재시도합니다. 모델은 Carrot Web에서 선택합니다. | [복구 정책](rust/crates/drivingd/src/recovery_policy.rs) |
| `usbgpu` | USB GPU 런타임을 Rust로 옮기는 중인 크레이트입니다. 현황과 검증 범위는 안내의 README를 참고하세요. | [usbgpu README](rust/crates/usbgpu/README.md) |
| `jetlink` | Android 태블릿에서 모델을 실행하는 실험 경로이며 차량 사용 승인 단계가 아닙니다. | [Jetlink 안내](docs/user/ko/jetlink.md) |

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

## 지원 조건과 적용 방법

1. **차량과 구성을 확인합니다.** CCNC 확장 표시는 카메라 SCC와 openpilot 종방향 제어를 쓰는 지원 CAN-FD HDA1 차량이 대상입니다. 계기판 메시지와 차량 지문에 따라 적용 범위가 달라집니다. [CCNC 설정](docs/user/ko/settings.md#ccnc-display)
2. **브랜치와 런타임 패키지를 확인합니다.** 추가 기능은 `Qualified4/openpilot`의 **`ccnc-hda1-rust`** 기준입니다. 기기는 체크아웃 커밋에 맞는 ARM64 런타임 패키지를 사용합니다. [사전 빌드 안내](docs/ccnc-hda1-rust-prebuilt.md)
3. **Carrot Web에서 설정합니다.** CCNC 옵션은 **설정 → 차량·하드웨어 → CANFD·HDA**에 있습니다. [전체 설정 안내](docs/user/ko/settings.md)
4. **반영 시점을 확인합니다.** 새 런타임은 재부팅 시 적용됩니다. 옵션별 기본값과 반영 시점은 설정 안내를 따릅니다.

차선 분류, 주변 객체 표시, eGPU·Jetlink 경로에는 실험 기능이 포함됩니다. 차량과 주행 조건에 따라 인식 오류나 표시 지연이 생길 수 있습니다.

## 문서·출처

- [한국어 설정 안내](docs/user/ko/settings.md) · [English settings guide](docs/user/en/settings.md)
- [Carrot Web](docs/user/ko/carrot-web.md) · [Rust 런타임](docs/user/ko/rust-port.md) · [CCNC HDA1 Rust 사전 빌드](docs/ccnc-hda1-rust-prebuilt.md)
- [원본 carrotpilot README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md) · [사용 설명서](https://g4iwnl.gitbook.io/carrotpilot) · [Wiki](https://github.com/ajouatom/openpilot/wiki)

## 안전·라이선스

이 저장소는 [carrotpilot](https://github.com/ajouatom/openpilot), [openpilot](https://github.com/commaai/openpilot)과 각 프로젝트 기여자의 작업을 기반으로 합니다. 차량 제어와 표시 동작은 comma.ai 공식 배포판과 다르며, 공식 지원이나 인증을 받지 않았습니다. openpilot은 운전자 보조 시스템이고 자율주행이 아닙니다. 운전자는 항상 전방을 주시하고 즉시 차량을 제어할 준비를 해야 하며, 사용에 따른 책임은 사용자에게 있습니다. 사용·설치 전 원본의 지원 조건과 주의사항, [SAFETY.md](docs/SAFETY.md)를 확인하세요.

라이선스는 [LICENSE](LICENSE)와 각 구성 요소의 라이선스 표시를 따릅니다.
