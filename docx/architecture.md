# 구조와 설계 결정

## BlueROV2에서 확인할 경계

| 경계 | 현재 동작 | 비교할 때 기록할 값 |
| --- | --- | --- |
| T200 실시간 모델 | 측정된 전압 사이에서 곡선을 보간한다. | 배터리 전압 V, PWM µs, 추력 N |
| 오프라인 추력 조회 | 가장 가까운 전압 곡선을 선택한다. | 요청 전압과 선택 전압 |
| 추진기 과도 응답 | 명령 방향이 바뀌면 0을 거쳐 반대 방향으로 가속한다. | 정규화 구동값, 시간 간격과 시정수 s |
| IMU · Bar30 · A50 | 센서 계산과 메시지 전송 경로를 구분한다. | 시각, 좌표계, 단위, 시드, 측정 유효성 |
| C++ 수심 변환 | z에 배율과 오프셋을 적용한 뒤 유한한 음수 수심을 0으로 제한한다. | z축 방향, 배율, 오프셋 m |

예를 들어 위쪽이 양인 좌표에서 z가 −2 m, 배율이 −1, 오프셋이 0 m이면 수심은 2 m다.
Bar30의 절대압력은 Pa 단위이므로 이 위치 변환 함수에 직접 입력할 수 없다.

## 모듈 의존성

빌드한 사이트에서는 [등록 모듈](api/python.md)의 최상위 import를 읽어 생성한 그림을 볼 수 있다.
짙은 남색은 등록 모듈, 연한 녹색은 직접 참조하는 내부 모듈이다. 외부 패키지와 동적 로딩은 제외한다.

<!-- imports -->

## 설계 결정

| 결정 | 이유 | 다시 검토할 조건 |
| --- | --- | --- |
| 정적 분석으로 문서 생성 | 문서 빌드 중 장치나 ROS 노드를 초기화할 위험을 줄인다. | 런타임 바인딩을 추가할 때 |
| 기존 실험 경로 유지 | 이전 분석 도구가 고정 경로를 읽는다. | 재현 시험과 대체 경로 검증을 마쳤을 때 |
| 공개 API 목록을 Git에서 비교 | 소스 위치가 바뀌어도 호출부 수정을 추적할 수 있다. | 지원하는 언어나 외부 패키지가 늘어날 때 |
| ROS 2 Jazzy | 기본 전송은 Zenoh다. 외부 노드는 같은 RMW와 도메인에 연결한다. | 센서 주기, 메시지 크기, QoS 또는 네트워크 구성이 달라질 때 |

## ROS 2 전송 검증

`make ros2`는 실제로 로드한 RMW를 출력한다. 기본값은 `rmw_zenoh_cpp`다.
첫 실행은 로컬 라우터를 127.0.0.1의 TCP 7447에 연다. 기존 라우터를 재사용할 때는 해당 라우터가 실행 중인 동안에만 연결된다.
직접 관리하는 라우터가 있으면 `UUV_ZENOH_ROUTER=external`을 지정한다. SITL의 JSON과 MAVLink는 별도 통신 경로를 유지한다.

동일한 PC의 두 프로세스에서 BlueROV2와 구독자를 실행한다. 다른 시뮬레이터가 없는 도메인을 사용한다. 아래는 Linux EGL 환경에서 수행하는 예다.

```bash
source ros2/env.bash
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=170
for run in 1 2 3 4; do
    order="rmw_fastrtps_cpp rmw_zenoh_cpp"
    if (( run % 2 == 0 )); then order="rmw_zenoh_cpp rmw_fastrtps_cpp"; fi
    for rmw in $order; do
        export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID + 1))
        RMW_IMPLEMENTATION="$rmw" .venv/bin/python tools/benchmark_transport.py \
            "logs/rmw/camera-$run-$rmw" --steps 15000 --images || exit 1
    done
done
```

- `--images`는 640 × 360 왼쪽 RGB 영상 15 Hz를 추가한다. IMU만 비교할 때는 이 옵션을 빼고 출력 이름도 바꾼다.
- 구독자는 IMU에 reliable 깊이 10, 영상에 ROS 2 sensor data QoS를 요청한다. 센서 처리 100 Hz와 IMU 모델 기본 50 Hz를 구분한다.
- 발행 호출 직전부터 다른 프로세스의 콜백 진입까지 같은 호스트의 단조 시계로 측정한다. 토픽과 원본 타임스탬프로 짝을 맞춘다. 렌더링, 센서 생성, 제어 명령 왕복은 포함하지 않는다.
- 첫 1초를 제외하고 수신하지 못한 행은 CSV에서 빈칸으로 남긴다. JSON의 지연 백분위는 수신된 표본만 사용하므로 반드시 수신율과 함께 해석한다.
- 실시간 계수(RTF)는 전체 루프의 시뮬레이션 시간을 경과 시간으로 나눈 값이다. 실시간으로 속도를 맞추며 뷰어와 SITL은 실행하지 않는다. 최대 처리량이나 원격 네트워크 성능을 나타내지 않는다.

MAVSDK, Viser, Newton과 OpenFOAM은 검토 대상이다.
