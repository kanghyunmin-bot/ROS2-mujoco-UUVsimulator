# UUV-SIM · BlueROV2 Standard

MuJoCo에서 6개 T200 추진기를 갖춘 BlueROV2 Standard를 실행한다. 기본 장면은 장애물이 없는 10 × 5 × 5 m 수조다. ROS 2와 ArduSub SITL은 필요할 때 연결한다.

## Viser에서 직접 조종하기

Ubuntu에서 빌드한 ArduSub SITL의 저장소 위치를 `ARDUPILOT_ROOT`에 지정한다. 설치는 첫 두 줄만 한 번 실행한다.

```bash
make setup
make viser-setup
export ARDUPILOT_ROOT=/path/to/ardupilot
make viser
```

[조종 화면 열기](http://127.0.0.1:8765/)에서 `시동 꺼짐`과 `Zenoh 4/4`를 확인한다.
**조종 시작**을 누르면 전용 ArduSub SITL을 조종할 수 있다. 왼쪽 스틱은 상승·하강과 요 회전, 오른쪽 스틱은 전후·좌우 이동을 담당한다.
스틱을 놓으면 중립으로 복귀한다. **정지 · 시동 해제** 또는 Esc로 종료한다. 시동을 해제해도 관성이나 부력에 의해 기체가 움직일 수 있다.

상단 **계기판**을 선택하면 3D 전송을 끄고 자세각, 수평 속도, Ping360 스캔 방위를 표시한다. 그래프에서 축과 시간 범위를 바꾸거나 같은 시점의 값을 비교할 수 있다.
**기동 시험**에서 롤을 포함한 5개 축을 양방향으로 시험한다. [조종 방법과 검증 기록](docx/communication.md#viser)에서 입력 한도와 데이터 출처를 확인한다.

![계기판에서 오른쪽 요 회전 중인 모습](docx/validation/station-manual.jpg)

[Viser 3D 수조와 계기판을 함께 보기](docx/validation/station-3d.jpg)

## Mac에서 SSH로 연결하기

Ubuntu의 Viser는 로컬 주소에서만 실행된다. Mac에서 최초 SSH 연결로 서버 키를 확인한 뒤 [UUV-SIM-Web.command](tools/UUV-SIM-Web.command)를 실행하고 SSH 대상을 입력한다. 직접 연결하려면 아래 사용자명과 호스트를 바꿔 실행한다.

```bash
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8765:127.0.0.1:8765 user@ubuntu-host
```

터미널을 열어 둔 채 Mac의 [Viser](http://127.0.0.1:8765/)에서 조작한다. 터널을 닫으려면 Ctrl+C를 누른다.
기존 터널이 있으면 같은 주소를 바로 연다. 조종 권한이 있으므로 포트를 외부에 공개하지 않는다.

기존 [읽기 전용 화면](docx/validation/zenoh-view.png)은 별도 실행 방식이다. Ubuntu에서 `make research`와 같은 X11 세션에서 `make web-setup`, `make web`을 사용한다. 두 뷰어의 기본 포트가 같으므로 동시에 실행하려면 Viser의 `ARGS="--port 8766"`과 SSH 포워딩을 함께 변경한다.

## Newton · Zenoh 실험

ArduPilot의 위치를 `ARDUPILOT_ROOT`로 지정한 다음 `make setup`, `make research-setup`, `make research` 순으로 실행한다.
별도 터미널에서 `.venv/bin/python tools/check_zenoh.py --seconds 10 --vehicle`로 시계, 센서, 배터리 추정과 기체 상태를 확인한다.
같은 실행을 ROS 2에서 구독하려면 `make ros2-adapter`를 추가로 실행한다. [통신 구조와 재현 절차](docx/communication.md)에 설정 변경과 명령 만료 시험을 정리했다.
기본 계수와 비교한 [실시간 성능 및 실측 잔차](docx/architecture.md#newton과-센서-실험)를 먼저 확인한다.
실험용 CFD 프로필은 12개 평가 구간에서 상대 수심 RMSE가 더 컸다.

## 브랜치와 문서

시뮬레이터 개발은 `feature/simulator-only`에서 진행한다. Git의 `main` 브랜치는 기존 배포 기준으로 유지한다. `legacy`에는 대회 코드와 기존 실행 환경이 포함돼 있다.
[대회 코드가 포함된 전체 버전](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/89000c154978aa106a6b4eccedf40ad01f8aa735)은 과거 실험을 재현할 때 사용한다.

[개발자 문서](docx/index.md)는 등록된 Python docstring과 C++ Doxygen 주석에서 생성된다.
`make docs-setup`으로 환경을 준비한 뒤 `make docs-check BASE=origin/main`을 실행한다.
푸시하면 GitHub Actions의 [Developer docs](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/actions?query=workflow%3A%22Developer+docs%22+branch%3Afeature%2Fsimulator-only) 실행 결과에 HTML 문서가 첨부된다.

## 빠른 실행

Ubuntu 24.04와 Python 3.12에서 저장소 루트를 기준으로 실행한다. 최초 설치에는 Make와 Python venv가 필요하다.

```bash
make setup
make headless ARGS="--steps 2000"
make test
```

그래픽 세션에서는 `make run`으로 MuJoCo 뷰어를 연다. `make headless`는 Ctrl+C까지 실행한다. 기본 수조는 0.5 ms, DFKI 재생 장면은 1 ms 간격을 쓴다. 시간 간격은 물리 적분 간격이며 실제 처리 속도를 보장하지 않는다.

## 코드 위치

| 경로 | 내용 |
| --- | --- |
| `uuv_mujoco/run_uuv_mujoco.py` | 실행 진입점과 CLI |
| `uuv_mujoco/scenes/` · `assets/` · `config/` | 수조와 기체, 메시, 센서 모델, 수력 계수, 전압별 T200 곡선 |
| `uuv_mujoco/physics/` · `sim/` | 추진기 배치, 유체력, 물리 스텝, MuJoCo 뷰어 |
| `uuv_mujoco/bridge/` · `ros2/` | 센서 출력, SITL 통신, 선택형 ROS 2 메시지와 MAVROS 설정 |
| `uuv_mujoco/real2sim/` | DFKI 기록 전처리, 모델 추정, 독립 시험 재생 |
| `tests/` · `docx/` · `tools/` | 회귀 테스트, [개발 문서](docx/index.md), API 검사 |

## MAVSDK로 ArduSub SITL 실행

ArduPilot 빌드 디렉터리에 `build/sitl/bin/ardusub`와 `Tools/autotest/default_params/sub.parm`이 필요하다.
`make setup` 이후 프로젝트 루트에서 실행한다. ROS 2 환경을 불러올 필요가 없다.

```bash
export ARDUPILOT_ROOT=/path/to/ardupilot
make sitl-setup
make sitl ARGS="--check"
make sitl
```

`--check`는 별도 창 없이 기체의 응답을 확인하고 종료한다. `make sitl`은 뷰어와 로컬 펌웨어를 함께 실행한다.
Python에서 직접 제어할 경우 위 실행을 종료한 뒤 다음처럼 세션을 연다. SDK 버전은 네이티브 바인딩 4.5.0을 사용한다.

```python
import os
from uuv_mujoco.sitl import simulation

with simulation(os.environ["ARDUPILOT_ROOT"], sim_args=["--headless"]) as (sub, process):
    print(sub.read("ATTITUDE"))
    print(sub.check_link())
```

`sub.manual(x, y, z, r)`은 정규화된 수동 입력 한 건을 보낸다. 중립값은 `(0, 0, 0.5, 0)`이다.
[API](docx/api/python.md)와 [기존 MAVROS 제어기 이전 방법](docx/migration.md)을 참조한다.

## 선택형 ROS 2 센서 브리지

ROS 2 Jazzy 환경에는 colcon, rclpy, 표준 센서·항법 메시지 및 `ros-jazzy-rmw-zenoh-cpp`가 필요하다. MAVSDK 세션에도 `make sitl ARGS="--ros2"`로 이 브리지를 추가할 수 있다. 별도 셸에서 아래 명령으로 센서 브리지를 실행한다. ROS 2 노드 간 통신을 시험할 때는 동일한 `ROS_DOMAIN_ID`를 사용한다.

```bash
make ros2-build
make ros2 ARGS="--headless --steps 4000"
```

기본 통신은 Zenoh다. 실행 로그의 `[ros2] loaded rmw_zenoh_cpp`를 확인한다.
다른 터미널에서 구독자나 MAVROS를 실행하기 전에 저장소 루트에서 `source ros2/env.bash`를 실행하고 같은 도메인을 지정한다.
Fast DDS와 비교하려면 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp make ros2`를 사용한다.
같은 호스트의 Zenoh 노드에는 여유 공간이 충분할 때 공유 메모리를 자동 요청한다.
새 셸에서 `bash tools/compare_transport.bash`를 실행하면 세 설정을 비교해 CSV를 만든다.
[전송 지연과 수신율 측정](docx/architecture.md#ros-2-전송-검증)에서 실험 방법과 제한을 확인할 수 있다.

외부 ArduSub SITL은 VECTORED 프레임과 JSON 인터페이스로 실행한다. `make headless ARGS="--sitl"`은 시뮬레이터의 통신을 켠다. 기본 서보 수신 포트는 UDP 9002이며 펌웨어와 QGroundControl은 별도로 실행한다. ROS 2와 함께 쓰려면 `make ros2 ARGS="--headless --sitl"`을 사용한다.

## 검증 범위

- 기본 기체에는 IMU와 Bar30의 위치가 정의돼 있다. 센서 모델 코드가 포함돼 있어도 DVL·Ping360의 실장 위치와 실측 정확도는 별도 검증이 필요하다.
- `.venv/bin/python uuv_mujoco/real2sim/real2sim_auto.py --help`로 데이터 재생 방법을 확인한다. 원본 실험 데이터는 별도 입력이다. [DFKI 원본 기록](https://zenodo.org/records/17360027)을 학습용과 평가용으로 구분한다.
- 대회 미션, YOLO, HAN, VLA·RL 학습과 기존 GUI의 위치는 [이전 안내](docx/migration.md)에서 확인한다.
