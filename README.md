[원본 carrotpilot README → ajouatom/openpilot · carrot-wip](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md)

# carrotpilot · CCNC HDA1 Rust

[ajouatom/openpilot](https://github.com/ajouatom/openpilot)의 carrotpilot Rust 런타임을 기반으로, CCNC HDA1 계기판 표시와 차선 인식, 차로 변경 깜빡이, 로그 업로드 등을 반영한 저장소입니다. 작업 브랜치는 **`ccnc-hda1-rust`**입니다.

공통 기능·지원 장치·차량별 하네스와 설치 조건은 [원본 README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md), [CarrotPilot 사용 설명서](https://g4iwnl.gitbook.io/carrotpilot), [원본 Wiki](https://github.com/ajouatom/openpilot/wiki)를 참고하세요. 아래는 이 브랜치의 주요 추가·변경 사항입니다.

## 추가·변경 기능

### CCNC 계기판 표시

| 기능 | 추가·변경 내용 | 안내 |
|---|---|---|
| 모델 기반 차선 표시 | 모델이 인식한 좌우 차선 위치와 곡률을 계기판에 반영합니다. 차로 변경 중 모델이 차선 번호를 먼저 바꿔도 표시를 이어가고, 실제 차선 통과가 확인되면 새 차로 기준으로 표시를 감아 넘깁니다. | [CCNC 설정](docs/user/ko/settings.md#ccnc-display) · [차선 표시 구현](rust/crates/card/src/brands/hyundai/ccnc_lanes.rs) |
| 차선 강조·배경색 | 확장 표시에 주행 모드에 따른 차선 강조를 적용하고, 정지·출발 상태에 따라 배경색을 표시합니다. 표시 항목은 계기판 구성에 따라 다를 수 있습니다. | [CCNC 설정](docs/user/ko/settings.md#ccnc-display) |
| 지도 엔진 | 레이더와 카메라 관측을 모델 차선에 맞춰 융합해 주변 객체의 위치를 추적하고 계기판에 표시합니다. 옆 차량이 앞에서 뒤로 지나갈 때 관측과 상대 움직임을 바탕으로 후방 표시를 이어줍니다. | [지도 엔진 구현](rust/crates/ccnc-map/src/engine/mod.rs) · [CCNC 설정](docs/user/ko/settings.md#ccnc-display) |
| 주변 객체 아이콘 | 화물차와 버스는 같은 대형차 아이콘을 사용합니다. 카메라에서 확인한 오토바이와 보행자는 표시 조건을 만족하면 해당 아이콘으로 표시합니다. | [계기판 아이콘 구현](rust/crates/card/src/brands/hyundai/ccnc_map.rs) |
| 차선 종류·색상 인식 | 카메라 영상의 차선 영역을 별도 소형 모델로 분석해 점선·실선과 흰색·노란색을 표시합니다. 포함된 모델은 **UB R5 small s0**입니다. | [CCNC 설정](docs/user/ko/settings.md#ccnc-display) · [모델 정보](rust/crates/ccnc-lane-type/assets/lane_strip_v4.json) |

### 차로 변경·깜빡이

| 기능 | 추가·변경 내용 | 안내 |
|---|---|---|
| 노란 실선 차로 변경 대기 | 차선 인식과 `LaneChangeYellowSolid`가 켜져 있으면 유효한 노란 실선이 확인된 방향의 자동 차로 변경을 대기시킵니다. 차선 종류와 색상 모두 유효한 동안 적용됩니다. | [설정 안내](docs/user/ko/settings.md) · [판정 구현](rust/crates/drivingd/src/lane_marking.rs) |
| CAN-FD 차로 변경 깜빡이 | 수동 차선 통과 감지와 모델 차로 변경 시작에 맞춰 깜빡이를 켜는 옵션을 제공합니다. 지원 경로에서는 송신 방식을 선택하거나 Carrot Web에서 깜빡이 명령을 시험할 수 있습니다. | [CAN-FD 설정](docs/user/ko/settings.md#ccnc-display) |
| 원터치 깜빡이 유지 | 운전자의 원터치 요청을 차로 변경 대기·진행 중 이어줍니다. 변경 진행도·취소·제한 시간 등에 따라 유지 요청을 끝냅니다. | [CAN-FD 설정](docs/user/ko/settings.md#ccnc-display) |
| BVM 표시 | 호환되는 순정 서라운드 뷰 메시지가 들어오는 차량에서 `CanfdBvmView`로 후측방 영상 표시 모드를 선택할 수 있습니다. | [BVM 구현](rust/crates/card/src/brands/hyundai/lane_kick.rs) |

CAN-FD 깜빡이와 BVM은 차량 구성과 설정에 따라 적용 범위가 달라집니다. 깜빡이 옵션은 위 설정 안내를 참고하고, BVM 모드는 Carrot Web의 깜빡이·BVM 테스트 도구에서 확인하세요.

### 로그·Road Viewer

- **Road Viewer 연결·전송**은 Carrot Web에서 설정합니다. 여러 주행에서 선택한 구간을 한 번에 전송할 수 있으며, 구간별 완료 처리와 중단 후 이어 올리기를 지원합니다. [전송 구현](rust/crates/carrot-server/src/dashcam/road_viewer/transfer.rs)
- **기기 로그는 로컬에 기록**합니다. Rust 런타임은 comma 서버에 등록하거나 원격 연결 서비스를 시작하지 않으며, 주행 로그를 comma 서버로 자동 업로드하지 않습니다. Road Viewer로 보낸 영상의 변환·보관·재생은 별도 홈 서버에서 처리합니다. [Road Viewer](https://github.com/Qualified4/roadviewer-ha)

### 주행 응답·실행 안정성

- **리무진 드라이브**는 통합 종방향 제어로, 선행차를 따라 감속하는 구간부터 최종 정지와 재출발까지 가속도와 저크를 이어서 조정합니다. [종방향 제어 구현](rust/crates/controlsd/src/unified_long.rs)
- **Rust 런타임**은 프로세스 관리자와 차량 인터페이스(`card`), 제어(`controlsd`), 주행 계획(`plannerd`), 레이더(`radard`), 카메라(`camerad`), 주행 모델(`modeld`), 화면(`ui`), Carrot Web, 로깅 및 업데이트 프로세스를 네이티브 바이너리로 실행합니다. 패키지형 eGPU 모델에는 Python 추론 워커 경로를 유지합니다. [프로세스 목록](rust/crates/manager-catalog/src/catalog.rs) · [eGPU 워커 선택](rust/crates/usbgpu/src/client.rs)
- **런타임 업데이트**는 커밋에 맞는 패키지를 검증하고 지원되는 경우 변경 파일만 델타로 받습니다. 주행 중에는 업데이트 프로세스를 시작하지 않습니다. 준비된 업데이트 설치에 실패하면 현재 버전으로 부팅을 계속하며, 새 버전이 시험 부팅 중 시작에 실패하면 이전 버전으로 자동 복구합니다. [런타임 설치기](rust/crates/runtime-installer) · [롤백 구현](scripts/runtime_rollback.sh)

## 지원 조건과 적용 방법

1. **차량과 구성을 확인합니다.** CCNC 확장 표시는 카메라 SCC와 openpilot 종방향 제어를 사용하는 지원 CAN-FD HDA1 차량을 대상으로 합니다. 계기판 메시지와 차량 지문에 따라 적용 범위가 달라집니다. [CCNC 설정](docs/user/ko/settings.md#ccnc-display)
2. **사용 브랜치와 런타임 패키지를 확인합니다.** 이 저장소의 추가 기능은 `Qualified4/openpilot`의 **`ccnc-hda1-rust`** 기준입니다. 기기는 체크아웃 커밋에 맞는 ARM64 런타임 패키지를 사용합니다. 원본의 `carrot-wip` 설치 주소는 원본 배포용입니다.
3. **Carrot Web에서 설정합니다.** 기기와 같은 네트워크에서 Carrot Web(포트 7000)에 접속합니다. CCNC 옵션은 **설정 → 차량·하드웨어 → CANFD·HDA**에서 확인하세요. [전체 설정 안내](docs/user/ko/settings.md)
4. **변경의 반영 조건을 확인합니다.** 새 런타임은 재부팅 시 적용됩니다. 옵션별 기본값과 반영 시점은 설정 안내를 따릅니다.

차선 분류와 주변 객체 표시에는 실험 기능이 포함됩니다. 차량과 주행 조건에 따라 인식 오류나 표시 지연이 생길 수 있습니다. 차선 인식은 노란 실선 차로 변경 대기 조건에도 쓰이므로 계기판 표시와 차로 변경 설정을 함께 확인하세요.

## 문서·출처

- [한국어 설정 안내](docs/user/ko/settings.md) · [English settings guide](docs/user/en/settings.md)
- [CCNC HDA1 Rust 사전 빌드 안내](docs/ccnc-hda1-rust-prebuilt.md)
- [원본 carrotpilot README](https://github.com/ajouatom/openpilot/blob/carrot-wip/README.md) · [사용 설명서](https://g4iwnl.gitbook.io/carrotpilot) · [Wiki](https://github.com/ajouatom/openpilot/wiki)

이 저장소는 [carrotpilot](https://github.com/ajouatom/openpilot)과 [openpilot](https://github.com/commaai/openpilot), 각 프로젝트 기여자의 작업을 기반으로 합니다. 차량 제어와 표시 동작은 comma.ai 공식 배포판과 다를 수 있습니다. 운전자는 항상 전방을 주시하고 즉시 차량을 제어할 준비를 해야 합니다. 사용·설치 전 원본의 지원 조건과 주의사항도 확인하세요.

라이선스는 [LICENSE](LICENSE) 및 각 구성 요소의 라이선스 표시를 따릅니다.
