# Road Viewer에 mici 얼굴 붙이기

콤마 기기 UI와 Road Viewer가 이 크레이트(`openpilot-mici-face`)의 **같은 코드**를 쓴다. 장면 판단, 움직임,
도형은 모두 여기 있고, 기기 쪽(`ui-application/src/mici/onroad/face/`)에는 메시지 읽기·터치·데모·raylib
연결만 남아 있다. 크레이트는 시계, 파일, 환경 변수를 읽지 않는다.

흐름: 서버가 rlog를 한 메시지씩 읽어 20 Hz `Signals`를 만든다(`data.json.gz`) → 브라우저의 WASM이 장면을
계산한다 → Canvas2D에 투명하게 그린다.

## 1. 브라우저에서 쓰기 (번들러 없음)

```sh
rust/crates/mici-face-wasm/build.sh <출력 폴더>   # rustup target add wasm32-unknown-unknown 필요
```

`mici_face.wasm`, `mici-face.js`(ES module), `demo.html`(점검 화면)이 나온다. 앞의 두 파일을 `web/`의 같은
폴더에 둔다.

```js
import { loadMiciFace, MiciFace } from './mici-face.js';
const module = await loadMiciFace();            // 한 번만
const face = new MiciFace(module, canvas);      // 캔버스마다 하나

// 새 샘플마다(20 Hz). now = logMonoTime / 1e9
face.step(now, signals);
// 그릴 때: 영상 위에 겹친 투명 캔버스의 왼쪽 위. 얼굴 비율은 536:240
ctx.clearRect(0, 0, canvas.width, canvas.height);
face.render({ x: 16, y: 16, width: 536, height: 240 });        // 둘째 인자 transparentBg 기본 true
```

- `rect`는 CSS 픽셀이 아니라 캔버스 픽셀이다. 고해상도 화면은 캔버스 크기와 `rect`에
  `devicePixelRatio`를 곱한다.
- 영상과 같은 캔버스에 그린다면 영상을 먼저 그리고 `clearRect` 없이 `render`한다.
- 움직임은 `step`에서만 진행된다. 화면을 60 Hz로 부드럽게 하려면 마지막 샘플로 `step`을 프레임마다 부른다.
- 일시정지 중에는 `step`을 부르지 않는다. 배속 재생은 샘플을 건너뛰지 말고 모두 `step`한다.
- 탐색(seek) 뒤에는 `face.restart()`를 부르고, 목표 시각 앞 5~10초의 샘플을 그리지 않고 `step`한 뒤 그린다.
  그러지 않으면 기어·감속처럼 지속 시간을 보는 장면이 잠시 다르다. 시각이 뒤로 가거나 1초 넘게 뛰면
  장면 판단은 스스로 다시 시작한다.
- 다 쓴 얼굴은 `face.free()`로 비운다.
- CSP를 쓰면 `script-src`에 `'wasm-unsafe-eval'`이 필요하다.

## 2. Rust API

```rust
use openpilot_mici_face::{canvas::{Draw, Rect}, FacePlayer, Signals};
let mut face = FacePlayer::new();
let out = face.step_at(now_secs, &signals);      // 또는 face.step(dt, &signals)
let calls = face.render(&mut canvas, rect, true)?; // true = 투명 배경
```

| 항목 | 내용 |
|---|---|
| `Signals` | 한 프레임의 입력. 빠진 값은 `Signals::NEUTRAL` |
| `FacePlayer` | `step`, `step_at`, `render`, `restart`. 텍스처를 캔버스에 올려 두므로 캔버스마다 하나 |
| `canvas::Draw` | 렌더러가 구현할 트레이트(아래 4절) |
| `paint::Pen` | 얼굴 좌표(536×240)를 `rect`로 옮기는 내부 펜. 보통 직접 만들 일이 없다 |
| feature `serde` | `Signals` JSON. 서버가 `Signals`를 채워 `serde_json`으로 쓰면 필드 이름이 어긋날 수 없다 |
| feature `raster` | 알파가 있는 소프트웨어 렌더러(`raster::Raster`)와 PNG. 화면 없는 시험용 |

**투명 배경:** `transparent_bg = true`면 검은 바탕 사각형만 빠진다. 눈·아이콘·숫자·경고는 같은 모양, 같은
색이고, 검은 화면 위에 겹치면 기기 화면과 같다. 기기는 항상 `false`다. 표지판이 사라질 때는 투명해지지 않고
검게 어두워지므로(기기 화면 기준 연출) 밝은 영상 위에서는 그 짧은 순간이 보일 수 있다.

## 3. rlog → `Signals`

### 3.1 읽을 스트림과 최소 필드

주기가 줄어든 qlog가 아니라 **rlog**를 쓴다. 메시지를 하나씩 읽으며 아래 필드의 마지막 값만 들고 있다가
50 ms마다 `Signals` 하나를 내면, 로그 길이와 상관없이 메모리는 샘플 크기만큼만 쓴다.

**지금 `src/logs.rs`가 이미 고르는 스트림** (2026-12-14 `3f713df`의 `resources/log-fields.json` 기준. 굵은 필드가
그 목록에 없어 추가해야 한다):

| 스트림 | 필요한 필드 |
|---|---|
| `carState` | `vEgo` `aEgo` `gearShifter` `standstill` `steeringAngleDeg` `brakeHoldActive` `leftBlinker` `rightBlinker` `leftBlindspot` `rightBlindspot` **`canValid` `vCruise` `vCruiseCluster` `yawRate` `speedLimit` `speedLimitDistance` `speedBumpDistance` `schoolZoneActive` `vehicleNaviSpeed` `vehicleNaviSectionActive` `vehicleNaviCameraPoints`(개수만) `naviTunnel` `parkingProximity`** |
| `carControl` | `latActive` `longActive` |
| `selfdriveState` | **`enabled` `engageable` `alertStatus` `alertSound` `personality`** |
| `radarState` | `leadOne.{status,dRel,vRel,radarTrackId}`, `leadsLeft`·`leadsRight`의 `{status,dRel,yRel,vRel,radar,radarTrackId}`와 **`vLat`** |
| `liveTracks` | `points.{dRel,yRel,vRel,trackId,measured}`와 **`yvRel`**, **`errors.{canError,radarFault,wrongConfig,radarUnavailableTemporary}` `hasDisplayData` `displayPoints`(points와 같은 필드)** |
| `longitudinalPlan` | `myDrivingMode` **`fcw` `signalObservationColor` `signalDetectionSuspended`** |
| `modelV2` | **`meta.laneChangeState`** |
| `liveCalibration` | `calStatus` **`calPerc`** |
| `carrotMan` | `desiredSource` `desiredSpeed` `atcType` `vehicleNaviSpeed` `vehicleNaviActive` `nRoadLimitSpeed` `xTurnInfo` `xDistToTurn` `vTurnSpeed` `activeCarrot` `xSpdType` `xSpdLimit` `xSpdDist` `naviOwner` `naviOwnerAgeMs` (지금은 전체를 읽음) |
| `deviceState` | `started` `networkType` `networkStrength` (지금은 전체를 읽음) |
| `wideRoadCameraState` | `exposureValPercent` (지금은 전체를 읽음) |
| `initData` | `params`의 `UsbGpuPresent` `UsbGpuLoading` `UsbGpuActive` `UsbGpuStartupFailed` (지금은 전체를 읽음) |

**새로 읽어야 하는 스트림:**

| 스트림 | 주기 | 필요한 필드 | 없으면 |
|---|---|---|---|
| `onroadEvents` | 1 Hz + 변할 때 | 항목마다 `name` `noEntry` | 충돌·장치·거부·끼어들기 등 대부분의 경고 장면이 안 나온다 |
| `driverMonitoringState` | 20 Hz | `alertLevel` `activePolicy` `isRHD` `lockout` `lockoutRecoveryPercent` `visionPolicyState.{awarenessPercent,faceDetected,distractedTypes.{pose,eye,phone},pose.{yaw,pitch}}` `wheeltouchPolicyState.awarenessPercent` | 운전자 주의 장면이 안 나온다 |
| `livePose` | 20 Hz | `accelerationDevice.{z,valid}` `angularVelocityDevice.{y,valid}` | 방지턱 튀는 동작이 안 나온다 |
| `driverStateV2` | 20 Hz | `leftDriverData`·`rightDriverData`의 `faceProb` `faceOrientation[0..2]` `faceOrientationStd[0..2]` | 눈 맞춤 반응이 안 나온다 |

**필요 없는 스트림:** `peripheralState`, `carOutput`, `controlsState`, `liveParameters`, `carParams`,
`carrotNavi`. `pandaStates`(`ignitionLine`, `ignitionCan`)는 기기가 시동 판단에 함께 쓰지만, 주행 로그에서는
`deviceState.started`만으로 대신해도 된다.

### 3.2 신선도

- 샘플 시각 = 그 50 ms의 `logMonoTime / 1e9`. `step`의 `now`, `started_time`, `bump_guided_ns`,
  `live_pose.mono_ns`는 **모두 같은 단조 시계**여야 한다.
- *신선* = 메시지를 받았고, `event.valid`이고, 끊기지 않았음(마지막 수신 뒤 `10 / 주기`초 이내).
- *차 기준 신선(N)* = 신선하고 `carState`와 `logMonoTime` 차이가 N초 이하.

### 3.3 필드 매핑

적지 않은 조건에서는 필드를 빼면 된다. 빠진 필드는 중립값이 된다. enum은 이름 문자열이다.

| `Signals` | 원본과 규칙 |
|---|---|
| `car_seen` | `carState`를 한 번이라도 받음 |
| `car_fresh` | `carState` 신선 && `canValid` |
| `started`, `started_time` | `deviceState.started`, 그것이 참이 된 시각(초) |
| `enabled`, `engageable` | `selfdriveState` 같은 이름 |
| `critical`, `refuse_sound` | `alertStatus == critical`, `alertSound == refuse` |
| `personality` | `selfdriveState.personality`: aggressive 0, standard 1, relaxed 2 |
| `lat_active`, `long_active` | `carControl.latActive`, `longActive` |
| `drive_mode` | `longitudinalPlan.myDrivingMode`: 1 `Eco`, 2 `Safe`, 4 `High`, 그 밖 `Normal` (`DriveMode::from_plan`) |
| `gear` | park `Park`; drive·sport·low·eco `Drive`; neutral `Neutral`; reverse `Reverse`; 그 밖 `Other` |
| `standstill`, `v_ego`, `a_ego`, `brake_hold` | `standstill`, `vEgo`, `aEgo`, `brakeHoldActive` |
| `left_/right_blinker`, `left_/right_blindspot` | `carState` 같은 이름 |
| `steering_deg`, `v_cruise`, `set_kph` | `steeringAngleDeg`, `vCruiseCluster`, `vCruise` |
| `yaw_rate` | `car_fresh`일 때 `yawRate`, 아니면 `null` |
| `navi_tunnel`, `bump_distance`, `parking_proximity` | `naviTunnel`, `speedBumpDistance`, `parkingProximity` |
| `parking_zones` | `parkingZones`(구역별 초음파, 3비트 × 10). 필드가 없는 로그는 0이며, 이때 눈은 `parking_proximity`로 방향 없이 반응한다 |
| `camera_limit` | `car_fresh` && `speedLimitDistance > 0` && `speedLimit`이 10~200의 정수일 때 그 값, 아니면 0 |
| `section_hold` | `car_fresh` && `vehicleNaviSectionActive` && `speedLimitDistance <= 1` |
| `navi_posted` | `carState.vehicleNaviSpeed`의 정수부 |
| `navi_bare` | `schoolZoneActive` \|\| (`vehicleNaviSectionActive` && `vehicleNaviCameraPoints`가 비지 않음) |
| `lead`, `lead_d`, `lead_v`, `lead_track` | `radarState` 신선이고 `dRel`·`vRel`이 유한할 때 `leadOne.status`, `dRel`, `vRel`, `radarTrackId` |
| `radar_frame` | 같은 조건에서 `radarState`를 받을 때마다 커지는 정수(받은 순번). 아니면 `null` |
| `pass_obs` | 길이 8 배열. 아래 3.4 |
| `fcw` | `longitudinalPlan.fcw` |
| `traffic` | 신호 정차 상태 `Off`·`Red`·`Green{since}`로 계산한다. `car_fresh` && 계획 신선 && `!signalDetectionSuspended`가 아니면 `Off`. 위에서부터 처음 맞는 것: ① `xState`가 3·5이고 `trafficState == 1`이고 `softHoldActive <= 0` → `Red`. ② `Red`에서 `trafficState == 2`이고 `xState`가 2·3·5 → `Green`(시각 기록). ③ `Red`에서 `xState`가 3·5 → `Red` 유지. ④ `Green`에서 `trafficState != 1`이고, 바뀐 지 2.5초 미만이거나 `trafficState == 2`인 채 `xState`가 3·5(또는 `standstill` 중 2) → `Green` 유지. ⑤ 나머지 → `Off`. 값은 `Red` 1, `Green` 2, `Off` 0. `standstill`과 무관하게 감속 시작부터 채우며, 앞차 추종(`xState == 0`)의 적색은 켜지 않는다. 정차 중에는 `TrafficLight` 장면이, 움직이는 동안과 `Go`·`Speedup`에서는 원래 장면 위에 아이콘만 얹는다. 이때 `long_active`가 필요하고, 녹색은 `enabled`면 된다. 경고, 카메라·방지턱·커브, 실제로 감속 중인 회전 아이콘이 먼저다 |
| `lane_change` | `modelV2.meta.laneChangeState`가 laneChangeStarting 또는 laneChangeFinishing |
| `calibration`, `cal_perc` | `calStatus`: `Uncalibrated`, `Recalibrating`, `Invalid`, 그 밖 `Calibrated`; `calPerc` |
| `dm_level` | `alertLevel`: none 0, one 1, two 2, three 3 |
| `dm_vision` | `activePolicy != wheeltouch` |
| `face_detected`, `pose_yaw`, `pose_pitch` | `visionPolicyState.faceDetected`, `pose.yaw`, `pose.pitch` |
| `dm_pose`, `dm_phone` | `distractedTypes.pose \|\| eye`, `distractedTypes.phone` |
| `awareness` | `dm_vision`이면 `visionPolicyState.awarenessPercent`, 아니면 `wheeltouchPolicyState.awarenessPercent` |
| `lockout`, `lockout_recovery` | `lockout`, `lockoutRecoveryPercent` |
| `dm_gaze_fresh` | `driverStateV2`가 차 기준 신선(0.5초) |
| `dm_driver_gaze`, `dm_passenger_gaze` | `{face_prob, pitch, yaw, pitch_std, yaw_std}` = `faceProb`, `faceOrientation[0]`, `[1]`, `faceOrientationStd[0]`, `[1]`. 운전자는 왼쪽, `isRHD`면 오른쪽 |
| `live_pose` | `livePose`가 차 기준 신선(0.5초)이고 두 측정의 `valid`가 참일 때 `{mono_ns: logMonoTime, acc_z: accelerationDevice.z, gyro_y: angularVelocityDevice.y}` |
| `source` | `desiredSource`가 hda이고 `car_fresh && schoolZoneActive && !section_hold`이면 `School`. 나머지 hda·hda_section은 `Hda`, atc는 `Atc`, vturn은 `Vturn`, hda_bump는 `Bump`, school은 `School`, 그 밖은 `None` |
| `desired_speed`, `navi_target`, `road_limit` | `carrotMan.desiredSpeed`, `vehicleNaviSpeed`, `nRoadLimitSpeed` |
| `turn_dir` | `xTurnInfo` 1이면 -1, 2면 1. 그 밖에는 `atcType`이 left로 끝나면 -1, right로 끝나면 1, 아니면 0 |
| `turn_dist`, `vturn_speed` | `xDistToTurn`, `vTurnSpeed` |
| `atc_active` | `atcType`이 `atc left`, `atc right`, `turn left`, `turn right` 중 하나 |
| `bump_guided_ns` | `carrotMan`이 차 기준 신선(5초)이고 `source == Bump`일 때 그 메시지의 `logMonoTime`, 아니면 `null` |
| `valid_road_limit_kph` | `signals::resolve_valid_road_limit(...)`을 그대로 호출(첫 인자는 `carrotMan` 차 기준 신선 5초) |
| `wifi` | `networkType` wifi면 `networkStrength`가 poor일 때 `Weak`, 아니면 `Linked`; none이면 `Searching`; 그 밖 `Hidden` |
| `egpu_present/loading/active/failed` | `initData.params`의 `UsbGpuPresent/Loading/Active/StartupFailed`. 로그 시작 때 값이라 도중의 변화는 보이지 않는다 |
| `light_sensor` | `wideRoadCameraState` 신선이면 `max(0, 100 - exposureValPercent)`, 아니면 -1 |
| `local_hour` | 그 순간의 현지 시(0~23). 시동 인사에 쓴다 |
| `events`, `device_reason`, `no_entry_reason` | 아래 3.5 |

### 3.4 `pass_obs` (추월해 가는 옆 차)

`radarState`가 차 기준 신선(0.5초)이면 `leadsLeft`(side -1), `leadsRight`(side 1)에서 `status`이고
(`radar` 또는 `radarTrackId >= 0`)인 것을, `liveTracks`가 차 기준 신선(0.5초)이고 `errors`가 모두 거짓이면
(`hasDisplayData`이고 `displayPoints`가 비지 않으면 그것, 아니면 `points`)에서 `measured`인 것을
(side는 `yRel > 0`이면 -1, 아니면 1) 고른다. 둘 다 조건은 같다.

`0.5 <= dRel <= 28`, `1.6 <= |yRel| <= 4.8`, `vRel >= 2.5`, `|vLat| <= 1.8` (`liveTracks`의 `vLat`은 `yvRel`)

Rust에서는 `signals.push_pass(PassObs { valid: true, track_id, side, d_rel, y_rel, v_rel, v_lat,
from_radar_state })`를 `radarState`, `liveTracks` 순으로 부르면 중복 제거와 8개 제한이 된다. `radarTrackId`가
음수면 `track_id`는 `0x8000000000000001`(왼쪽) 또는 `...02`(오른쪽)이다. 이 값과 큰 `trackId`는 JS의 정수
범위(2^53)를 넘으므로, 브라우저에서 JSON을 다시 쓸 때 끝자리가 바뀔 수 있다. 서버에서 작은 번호로
바꿔 보내면 안전하다(번호는 같은 차인지 구분하는 데만 쓴다).

### 3.5 `events`

숫자 하나에 비트를 더한다. `onroadEvents`의 마지막 목록을 다음 목록이 올 때까지 쓴다.

| 비트 | `name` |
|---|---|
| 0 | fcw, stockFcw |
| 1 | aeb, stockAeb |
| 2 | impactDetected |
| 3 | steerSaturated |
| 4 | calibrationInvalid |
| 5 | 장치: overheat(`device_reason` 0), outOfSpace(1), lowMemory(2), modeldLagging(3), cameraMalfunction(4) |
| 6 | commIssue, commIssueAvgFreq, canError, controlsMismatch, processNotRunning |
| 7 / 8 | gasPressedOverride / steerOverride |
| 9 / 10 | radarCutin / laneChangeBlocked |
| 11 | brakeHold (`noEntry`면 비트 20도) |
| 12 / 13 | resumeRequired / radarStationaryLead |
| 14 / 15 | personalityChanged / userBookmark |
| 16 | driverUnresponsive1, 2, 3 |
| 17 / 18 | ldw / updateRebootRequired |
| 19 | 위에 없는 이름 중 `noEntry`인 것. `no_entry_reason`: doorOpen 0, seatbeltNotLatched 1, wrongGear 2, parkBrake 3, espDisabled 4, cruiseDisabled 5, belowEngageSpeed 6, 그 밖 7 |

## 4. `Draw` → Canvas2D

`mici-face-wasm/web/mici-face.js`가 이미 구현한다. 색은 `0xAABBGGRR`, 곧은 알파다.

| `canvas::Draw` | Canvas2D |
|---|---|
| `measure`, `text` | `measureText`, `fillText`. 얼굴 글꼴은 크레이트 안의 글자 그림이라 여기는 그 밖의 글자(제한 속도 숫자, "어린이")만 온다. 페이지에 Pretendard를 불러 두면 기기와 같아진다 |
| `rounded` | `roundRect` + `fill`, 반지름 = `roundness × 짧은 변 / 2` |
| `rounded_outline` | 선이 사각형 **바깥**에 놓인다. 두께의 절반만큼 키운 `roundRect` + `stroke` |
| `circle`, `line` | `arc` + `fill`, 끝이 평평한 `stroke` |
| `ring` | 중간 반지름의 `arc` + `stroke`, 각도는 도 단위, 시계 방향 |
| `triangle_strip` | 짝수 점을 따라갔다가 홀수 점으로 돌아오는 다각형 하나. 삼각형마다 칠하면 이음매가 보인다 |
| `colored_triangles` | Canvas2D에 없는 기능이라 WASM이 픽셀로 칠해 `putImageData` → `drawImage` |
| `upload_pixels`, `image` | 별도 캔버스에 올리고, 흰 마스크를 `source-in`으로 물들여 `drawImage`. `rotation`은 도 단위 |
| `turn`, `unturn` | `save` + `translate`·`rotate`, `restore` |
