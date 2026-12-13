# 변경 및 이전

## 조이스틱과 센서 계기판

`7ab5332` 이후 `make viser`의 기본 주소에 통합 조종 화면을 제공한다. 최초 업데이트 후 `make viser-setup`을 실행하고 기존 브라우저 탭을 새로 고친다. Viser는 `/scene`에서 선택적으로 연결한다. 기존 SSH 포워딩을 유지할 수 있다. `viser_app.panel`은 HTML 대신 계측값을 반환한다. 수동 조종을 사용하는 `Pilot`에는 새 입력 메서드 `steer`가 추가됐다. [조종 화면](communication.md#viser)에 조작 방법과 연결 해제 동작을 정리했다.

## Viser와 실시간 추진기 매핑

기준 커밋은 `549575a`다. 기본 BlueROV2 SITL은 VECTORED에서 이미 처리된 전방 두 채널의 부호를 다시 반전하지 않는다. 이전 버전에서 수평 추력이 상쇄되거나 횡이동과 요가 뒤바뀐 결과는 다시 측정한다.
오프라인 재생의 표준 배선과 명시적 `dfki` 배선은 유지한다. 자체 믹서가 있는 기체에 이 보정을 일반화하지 않는다.

MAVSDK를 소유한 프로세스는 검증한 FCU 하트비트를 로컬 소켓으로 물리 프로세스에 전달한다. 마지막 유효 하트비트가 2.5초를 넘기면 물리 쪽에서 추진기 입력을 차단한다.
기존 수동 명령의 네 축은 그대로 지원하고 선택적인 `roll`만 추가했다. Viser와 기동 시험은 전용 로컬 SITL을 시작한다. 기존 읽기 전용 뷰어는 계속 `make web`으로 실행한다.

## 네이티브 통신과 소비 전력 전환

이전 기준은 `62f1d24`다. 기존 네 가지 센서의 키와 필드, `make ros2`, `make research` 호출 방법은 유지한다.
`uuv/bluerov2/*`를 구독하는 코드는 추가된 `clock`, `battery`, `vehicle`을 구별해야 한다.
기존 `ROS2_UUV_MAVROS_BATTERY_*` 고정값 대신 모델 기반 상태를 사용한다. ROS 방전 전류 부호와 잔량 결측값 처리를 확인한다.
시뮬레이터 자체에 ROS 2가 필요 없는 경우 `make research`를 사용한다. 같은 세션의 데이터를 ROS 2 토픽으로 받으려면 `make ros2-adapter`를 별도 터미널에 띄운다.
새 키와 단위, `make transport-check`가 확인하는 범위는 [통신과 검증](communication.md)에 있다. 기존 내장 ROS 2 호환 경로의 종료 일정은 정해지지 않았다.

## MAVROS 호환 경로 분리

기준 커밋 `7b15885`의 `make ros2`는 MAVROS 형식의 토픽과 서비스를 기본 제공했다. 이제 기본값은 센서 브리지다. 기존 `/mavros/*` 토픽이나 서비스가 필요한 제어기는 `ros-jazzy-mavros-msgs` 설치 후 `--ros2-mavros-compat`을 추가한다. 외부 MAVROS 노드와 연결하는 경우는 기존 `--ros2-real-pkg-compat`을 유지한다. 두 옵션은 함께 사용할 수 없다.

새 코드에서는 `uuv_mujoco.sitl.simulation`으로 시뮬레이터를 시작하거나, 이미 실행 중인 별도 ArduSub의 MAVLink 포트에는 `uuv_mujoco.mavsdk_client.connect_ardusub`으로 연결한다. 두 클라이언트가 같은 포트를 점유하지 않게 한다. 수동 입력과 상태 조회가 제공되며 기존 서비스 전체와 일대일 대응하지 않는다. 이전 벤치마크와 비교할 때는 활성 토픽 구성도 기록한다.

## 호환성 규칙

| 상태 | 적용 기준 |
| --- | --- |
| Experimental | 동작과 오류 조건을 검증 중이다. |
| Stable | 문서화한 호출 방법과 단위를 유지한다. |
| Deprecated | 대체 경로와 종료 예정 버전을 공지하고 기존 호출을 검증한다. |
| Legacy | 과거 실험 재현을 위해 기준 커밋과 설정을 유지한다. |
| Removed | 마지막 지원 버전과 대체 방법을 남긴다. |

## 공개 인터페이스가 바뀔 때

1. Python 모듈은 `docx/api/python.md`에 `::: 모듈.경로`를 추가한다. C++ 헤더는 `mkdocs.yml`의 MkDoxy 입력 폴더와 파일 패턴에 등록한다. 새 폴더를 쓴다면 Makefile의 미리보기 감시 경로도 갱신한다.
2. 공개 함수와 클래스의 코드 주석을 보완한다. `make docs-api`로 기준 목록을 재생성하고 `git diff -- docx/api/signatures.json`에서 변경을 확인한다.
3. 기존 항목을 바꾸거나 삭제했다면 이 파일의 변경 이력에 영향받는 호출, 대체 방법, 단위 변환, 지원 종료 시점, 검증 명령을 적는다. 사용 방법이 유지되는 변경도 근거를 기록한다.
4. 경로를 이동했다면 `mkdocs.yml`의 `redirect_maps`에 기존 페이지와 새 페이지를 연결한다. 예전 버전의 고유 주소는 유지한다.
5. `make docs-check BASE=origin/main`으로 검사한다. 코드, 주석, 기준 목록과 이전 안내를 같은 변경에 포함한다.

검사는 등록된 Python 클래스, 공개 필드, 함수와 메서드, C++ 공개 함수 선언을 대상으로 한다.
물리식, 좌표계, 전압 보간 방식처럼 시그니처가 유지되는 변화는 별도 수치 시험과 리뷰가 필요하다.

## 변경 이력

### 시뮬레이터 전용 브랜치

- C++ 코드는 `#include "depth_conversion.hpp"`와 `uuv_sim::pose_z_to_positive_down_depth`를 사용한다. 기존 `auv_buoy_vision_control` 네임스페이스를 쓰는 대회 코드와 헤더는 [전체 버전](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/legacy)에 남겨 두었다. 인자 순서와 단위, 부호 처리 방식은 같다.
- 기존 `bridge.sitl_contract` 호환 모듈은 `sim.contracts`의 해당 하위 모듈에서 직접 가져온다. 사용하지 않는 GUI 준비 상태 표시, 대회 접촉 재질, 구형 SLAM 평가·입력 검증 도구, 실험 전용 센서 설정과 장착하지 않은 소나 외형은 전체 버전에서 확인한다. Ping360 센서 모델과 메시지는 유지한다.
- `make docs-check BASE=origin/legacy`로 API 변경을 확인하고 `make test`로 추진기·센서 회귀 시험을 실행한다.

### BlueROV2 독립 실행 구조

[분리 전 전체 프로젝트](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/89000c154978aa106a6b4eccedf40ad01f8aa735)에 대회 제어, 인식·학습, 구형 GUI와 이전 실험이 보존돼 있다. 기존 실험을 재현할 때는 해당 커밋을 사용한다.

| 기존 경로 또는 동작 | 현재 사용법 |
| --- | --- |
| `uuv_mujoco/current/run_uuv_mujoco.py` | `make run` 또는 `uuv_mujoco/run_uuv_mujoco.py` |
| 대회 미션이 포함된 수조 | 기본 BlueROV2 수조와 DFKI 재생 전용 장면 |
| `rospkg/src/` | `ros2/src/`에서 메시지 3종만 빌드 |
| 8개 추진기와 대회 기체의 센서 위치 기본값 | BlueROV2 6개 추진기와 MJCF 센서 위치 사용 |
| ROS 2 초기화 실패 후 단독 실행 | `--ros2`를 명시한 경우 실패 상태로 종료 |
| 기존 물리·브리지 문서 | `make docs-check`로 공개 API와 링크 검사 |

`make test`와 `make headless ARGS="--steps 2000"`으로 기본 실행을 확인한다.

### 문서 자동화 도입

기준 커밋 `24708fee09`의 호출 방법과 실험 경로를 유지한다. 기존 사용자가 바꿀 설정은 없다.
새 진입점은 `docx/index.md`다. 문서 사이트에서 `reference/`는 Python API로 연결된다.

## Newton과 Zenoh 실험 경로

기존 실행 명령은 그대로 사용할 수 있다. `make research`로 CPU 적분기와 네 센서의 네이티브 전송을 선택한다. 연구 수조의 기체 시작 위치와 두 음향 센서 장착점이 달라졌다. 기존 좌표에 의존한 실험과 수압계 밀도 설정은 [실험 조건](architecture.md)을 확인한다.
