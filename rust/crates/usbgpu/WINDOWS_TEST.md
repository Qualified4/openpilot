# Windows RTX 4090에서 Rust 워커 시험하기

이 커밋이 들어 있는 체크아웃의 루트에서 PowerShell로 실행한다. Windows x64, NVIDIA 드라이버, uv, rustup(MSVC x64), Visual Studio C++ Build Tools와 Windows SDK가 필요하다. 첫 실행은 Rust 1.94, Cargo 의존성, CUDA 12·cuDNN 9 패키지 다운로드로 수 GB의 공간과 시간이 들 수 있다.

```powershell
uv run --no-project --python 3.12 --with 'onnxruntime-gpu[cuda,cudnn]==1.23.2' --with numpy --with psutil python rust/crates/usbgpu/desktop/check.py 'openpilot/selfdrive/modeld/models/driving_supercombo.onnx' --provider cuda --frames 300
```

마지막 모델 인자를 로컬 경로나 Windows 네이티브 UNC 경로로 교체할 수 있다. 모델은 읽기만 한다. 저장소 전체가 없어도 `desktop/` 폴더를 통째로 복사해 그 안에서 `python check.py`로 스크립트 경로를 줄이고 모델 절대 경로를 지정할 수 있다. 이때 Rust 1.94 이상을 사용한다. CUDA 공급자 등록이나 초기화가 실패하면 실행이 실패한다. 일부 연산은 ONNX Runtime이 CPU에 배정할 수 있다.

## 결과 읽기

- 워커가 공유 파일과 표준 입출력을 사용한다. JSON 진행률은 시작 0, 모델 로드 20, 레이아웃 준비 92, 첫 추론 완료 100이다. 단계값이며 바이트 단위 진행률과는 다르다.
- 하네스는 자신이 시작한 첫 자식만 일시 정지하고 250ms 응답 제한 후 강제 종료·회수한다. 두 번째 자식에서 추론을 확인한 뒤 잘못된 명령을 보내 오류 종료를 확인한다. 세 번째 자식에서 6회 예열, 버퍼 초기화, 1회 기준 측정, 지정 횟수 반복, 정상 종료를 시험한다. 시작마다 진행률은 0부터 다시 표시된다.
- 마지막 JSON에서 `passed`와 종료 코드 0을 함께 확인한다. 텐서별 `max_abs_diff`와 `mean_abs_diff`는 예열·재시작 확인을 포함한 모든 비교에서 산출한다. 기본 허용 최대 절대 오차는 0.001, 워커 프로세스의 RSS 증가 허용치는 64 MiB다. 시험용 기준은 `--atol`, `--rss-mib`로 조정한다. 형상·자료형 불일치, 비유한 값, 시간 초과는 실패로 처리한다.
- `load_ms`는 마지막 자식 시작부터 준비까지, `run_ms`는 Rust 세션 호출, `roundtrip_ms`는 공유 파일 쓰기부터 결과 읽기까지의 시간이다. 백분위는 예열과 기준 측정을 제외한다. 기본 반복 응답 제한은 10초이며 `--timeout`으로 조정한다.
- `rss_mib`는 호스트 메모리의 시작·끝·최대 및 증감이다. `gpu_device_index_name_used_mib`는 nvidia-smi가 보고하는 각 GPU의 전체 사용량 두 지점이다. 다른 프로세스도 포함하므로 판정에서 제외한다. 조회할 수 없으면 null이다. 긴 반복 시험은 `--frames 3000`을 사용한다.

## 시험 범위

`desktop/`은 독립 Cargo 워크스페이스다. Python ONNX Runtime과 Rust ort가 같은 라이브러리·모델·공급자를 사용한다. 고정 시드로 만든 세 가지 입력을 반복하며, 명시적 `next_state_*` 출력은 다음 참조 입력의 `state_*`에 전달한다. 양쪽에 같은 입력을 주므로 장기간 독립적으로 누적된 상태 차이는 측정하지 않는다. 정적 uint8·float16·float32 텐서만 지원하며 입력·출력 각각 합계 128 MiB까지 허용한다.

기기에서는 `drivingd`의 `UsbModel`이 `client.rs`를 통해 워커를 시작한다. 검증된 네이티브 HCQ 자산이 있고 `precompiled_worker.py`도 쓸 수 있는 모델은 Rust 워커를 먼저 시작하고, 실패하면 같은 실행에서 `precompiled_worker.py`로 넘어가며, 그것도 실패하면 drivingd가 내장 모델(CD210)로 주행한다. 프로세스당 Rust 워커 실패가 `NATIVE_ATTEMPTS`(1)회에 이르면 이후 재시도는 바로 Python 워커를 쓴다. 네이티브 자산이 없는 모델(FT1.1·FT2 등 `python_only`)은 바로 Python 워커를 쓴다. `USBGPU_NATIVE_WORKER=1`은 Rust 워커만, `=0`은 Python 워커만 쓴다. 기존 Rust 제어 루프의 준비·실행·초기화·종료 및 비정상 결과 차단은 Linux에서 `tests/worker_loopback.rs`로 검사한다.

데스크톱 워커는 변환된 모델 입력 텐서를 직접 받으며 자체 JSON 응답을 쓴다. 기기용 실행 파일로 교체하거나 배포하지 않는다. 이 시험만으로 실제 Python tinygrad 워커와의 수치 일치, NV12 워프, HCQ 실행, 체스트넛 USB 지연이나 실차 동작을 판단할 수 없다.

## Linux CPU 재현

```sh
uv run --no-project --python 3.12 --with 'onnxruntime==1.23.2' --with numpy --with psutil python rust/crates/usbgpu/desktop/check.py openpilot/selfdrive/modeld/models/driving_supercombo.onnx --provider cpu --frames 300
```

다중 출력과 상태 전달은 모델 인자를 `tools/jetlink_model/fixtures/tiny_stateful.onnx`로 바꿔 확인한다. 기기용 크레이트의 전체 테스트에는 `device-inputs/usbgpu-models/`의 기존 설명 파일도 필요하다.
