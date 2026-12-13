# BlueROV2 통신과 검증

기본 실험은 ROS 2가 설치되지 않은 Ubuntu에서 실행할 수 있다. ROS 2 알고리즘을 함께 쓸 때는 별도 프로세스가 측정값을 ROS 메시지로 변환한다. 이 프로세스를 종료해도 센서와 ArduSub는 계속 동작한다.

## 실행 순서

BlueROV2 Standard 수조와 로컬 ArduSub SITL을 기준으로 한다. 저장소 루트에서 실행한다.

```bash
export ARDUPILOT_ROOT=/path/to/ardupilot
make setup
make research-setup
make research ARGS="--headless"
```

두 번째 터미널에서 읽기 전용 검사를 실행한다.

```bash
.venv/bin/python tools/check_zenoh.py --seconds 10 --vehicle
```

이 검사는 수조 바닥과 벽 반사가 존재하는 연속 실행 구간을 가정한다. 시간 역행, 순번 누락, 비유한 값, 바닥 감지 실패, 잘못된 센서 필드, 배터리 전력 불일치가 있으면 실패한다. 해당 구간에서 모든 센서가 도착해도 실물과의 오차를 알 수는 없다.

## 구현 순서와 판정 기준

| 단계 | 동작 | 확인 방법 |
| --- | --- | --- |
| 1. 핵심 코드 분리 | `SensorRuntime`이 센서와 SITL을 관리한다. 기존 `Ros2Bridge`는 선택형 어댑터다. | `tests/test_sensor_runtime.py`에서 ROS 모듈 로딩을 차단한 채 실행 |
| 2. 공통 시간과 배터리 | 물리 시각과 T200 전류 추정치를 공유한다. | `tests/test_clock_config.py`, `tests/test_battery_estimate.py`에서 역행, 적산, 결측 확인 |
| 3. 양방향 통신 | Ping360 설정과 응답, ArduSub 상태, 선택형 수동 입력을 지원한다. | `make transport-check`로 별도 SITL에서 설정 변경, 재전송 거부와 중립 복귀 확인 |
| 4. ROS 2 호환 | 같은 실행의 Zenoh 데이터를 ROS 2 노드로 전달한다. | 별도 구독자로 아래 토픽을 확인하고 어댑터 종료 후 네이티브 전송 재확인 |
| 5. 실물 검증 계획 | 기체별 배터리 전압·전류 측정과 장치 시각의 기준을 맞춘다. | 독립된 실측 구간에서 소비 Wh 오차, 시각 편차와 드리프트를 보고한다. 현재 미검증 |

## 데이터의 출처와 시간

물리 루프는 함수로 센서를 갱신한다. 공개 센서 패킷에는 모델이 전달한 측정값만 실린다. 제어기는 MAVSDK와 MAVLink로 ArduSub에 연결하며, ArduSub와 물리엔진은 JSON/UDP로 데이터를 교환한다. 두 경로는 Zenoh 구독자 수와 관계없이 유지된다.

기본 연결은 `tcp/127.0.0.1:7448`이다. 키 앞에는 `uuv/bluerov2/`를 붙인다. 아래 주기는 기본 수조의 목표값이다. 각 발행자는 스트림마다 독립적인 `seq`를 붙인다.

| 키 | 기준 및 주기 | 의미 |
| --- | --- | --- |
| `clock` | 시뮬레이션 100 Hz | 물리엔진의 정수 나노초 `sim_ns`, 시간 역행 횟수 `epoch` |
| `imu` | 시뮬레이션 50 Hz | FLU 각속도 rad/s 및 선형 가속도 m/s² |
| `bar30` | 시뮬레이션 10 Hz | 절대압력 Pa |
| `dvl` | 시뮬레이션 10 Hz | A50의 FRD 속도 m/s, 고도 m, `valid`. 바닥 미감지 시 속도와 고도는 null |
| `ping360` | 장치 주기, 기본 약 100 Hz | 0~399 grad 각도와 거리별 반사 강도 배열 |
| `battery` | 시뮬레이션 1 Hz | 전압 V, 방전 전류 A, 전력 W, 누적 Ah·Wh, 잔량 비율, 유효성, 전압 출처 |
| `vehicle` | 호스트 약 5 Hz | 관리형 SITL의 MAVSDK HEARTBEAT. 연결, 시스템 ID, 시동 여부, 모드, 수동 입력 상태 |

`capture_s`는 센서 측정 시각이며 IMU·Bar30·DVL에는 모델이 패킷을 전달한 `arrival_s`도 있다. 둘 다 시뮬레이션 초 단위다. Ping360에는 별도 도착 시각이 없다. 물리가 멈추면 시뮬레이션 시각이 정지하며, 초기화로 시간이 역행하면 새 `epoch`가 시작된다. 구독자는 이전 구간의 보간 버퍼를 비운다. 프로세스를 다시 시작하면 순번과 epoch가 처음부터 시작한다.

`vehicle.monotonic_s`와 수동 입력 만료 판정은 같은 Ubuntu 호스트의 단조 시계를 쓴다. 물리 일시정지 중에도 명령 유효시간은 흐른다. 이 구현은 시뮬레이션 시계 공유까지 다룬다. 실제 FCU·DVL·다른 PC 사이의 하드웨어 시계 오프셋과 드리프트는 별도로 측정해야 한다.

## 쓰기 경로

### Ping360

`config/ping360`에 JSON으로 `{"seq":1,"requested_range_m":3.0,"gain_setting":1,"num_steps":2}`를 발행한다. 한 개 이상의 설정을 보낸다. 센서를 다시 구성하면 스캔이 다시 시작된다. 기본 허용 범위는 거리 0.75~50 m, 이득 0~2, 각도 스텝 1~10이다. 실제 상한과 하한은 활성 설정을 따른다.

시뮬레이터는 다음 센서 갱신 시점에 설정을 반영하고 `ack/ping360`에 `request_seq`, `ok`, 시각과 적용값 또는 거부 사유를 보낸다. 수신 버퍼는 최대 8개다. 한 번에 하나씩 요청하고 응답을 확인한다. 이전에 적용한 순번 이하의 요청은 거부한다. 지원하지 않는 키는 장치에 반영되지 않는다.

### 로컬 SITL 수동 입력

기본 실행에는 명령 구독자가 없다. `make research ARGS="--headless --zenoh-manual"`로 명시적으로 켠 경우에만 같은 호스트의 `cmd/manual` 패킷을 MAVSDK로 전달한다. 명령에는 증가하는 정수 `seq`, 발행 직전의 `time.monotonic()` 값인 `monotonic_s`, 정규화된 `x, y, z, r`이 필요하다. z는 0~1, 나머지는 −1~1이다. 중립은 (0, 0, 0.5, 0)이다.

입력은 **발행 후 250 ms**에 만료된다. 약 50 ms마다 검사하며 마지막 입력이 만료되면 중립 전송을 시도한다. FCU 연결 자체가 끊어지면 전송을 보장할 수 없다. `last_manual_seq`는 입력 검사를 통과한 순번이다. 펌웨어가 기동을 수행했다는 확인으로 사용하지 않는다. 해당 키로 시동과 모드 변경은 지원하지 않는다. 신뢰하는 로컬 실험 환경에서만 켠다.

## 배터리 추정 범위

T200의 회전 응답에 해당하는 PWM과 선택 전압의 전류 곡선을 이용한다. 각 추진기의 전류를 더하고 선택적으로 보조 장치 전력을 더한다. 전류와 전력을 시뮬레이션 시간에 대해 사다리꼴 적분한다. 기본 CFD 프로필의 14.8 V는 설정값이다. 전압 강하, 온도, 노화 및 부하에 따른 실효 용량 변화는 모델링하지 않는다.

| 환경변수 | 의미 | 미설정 시 |
| --- | --- | --- |
| `UUV_BATTERY_CAPACITY_AH` | 팩의 유효 용량 Ah | 잔량 미확인 |
| `UUV_BATTERY_INITIAL_SOC` | 초기 잔량 0~1 | 잔량 미확인 |
| `UUV_BATTERY_AUX_W` | 컴퓨터·센서 등의 소비전력 W | 0 W 가정 |

가용한 전류 곡선이 없으면 `valid=false`다. 용량 또는 초기 잔량이 없으면 `soc_fraction=null`이다. 누락 구간이 생기면 누적값과 잔량을 해석하지 않는다. 네이티브 방전 전류는 양수이고 ROS `BatteryState` 방전 전류는 음수다. ROS의 미확인 잔량은 NaN이다.

## ROS 2 사용자가 같은 실행에 연결하기

ROS 2 Jazzy 및 `rmw_zenoh_cpp`가 있는 Ubuntu에서 다음을 별도 터미널로 실행한다. `ROS_DOMAIN_ID`는 소비 노드와 맞춘다. 기존 `make ros2`는 별도의 시뮬레이션을 시작하므로 동일한 기체를 볼 때는 아래 어댑터만 실행한다.

```bash
ROS_DOMAIN_ID=187 make ros2-adapter
```

다른 노드가 이미 같은 도메인의 시계를 발행하면 어댑터가 종료된다. 그 도메인의 시각 기준과 일치하는지 확인한 뒤 `ARGS="--no-clock"`을 쓰거나 다른 도메인으로 분리한다. ROS 시뮬레이션 시각을 사용할 노드는 `use_sim_time=true`로 설정한다. Zenoh 포트를 바꿨다면 `ARGS="--zenoh-port 7548"`처럼 일치시킨다.

| 토픽 | 메시지 | 해석 |
| --- | --- | --- |
| `/clock` | Clock | 최신 값 1개, best effort |
| `/imu/data` | Imu | 측정 시각, orientation 미제공 |
| `/bar30/pressure_pa` | Float32 | 절대압력, 기존 호환 형식으로 헤더 없음 |
| `/dvl/velocity` | TwistStamped | 감지된 속도를 FLU 방향으로 변환한다. 각속도 관측은 제공하지 않는다. |
| `/dvl/altitude` | Range | 유효한 바닥 고도만 전달 |
| `/battery` | BatteryState | 모델 추정값. 미지원 데이터는 NaN |
| `/uuv/vehicle` | String | ArduSub 연결 상태 JSON |
| `/uuv/ping360/echo` | String | 반사 강도 JSON. 기존 SonarEcho 형식과 분리 |

기본 A50은 기체와 정렬한다. 설치각을 변경하면 `ROS2_UUV_DVL_FRAME_ROLL_DEG`, `ROS2_UUV_DVL_FRAME_PITCH_DEG`, `ROS2_UUV_DVL_FRAME_YAW_DEG`를 두 프로세스에 동일하게 설정한다. 바닥 미감지 시 DVL 토픽은 갱신되지 않으므로 소비자가 최신성을 검사해야 한다. 어댑터는 읽기 전용이다. 기존 MAVROS 서비스와 토픽이 필요한 경우 [호환 실행 경로](migration.md)를 참고한다.

## 재현과 제한

`make test`는 외부 시뮬레이터 없이 실행 가능한 단위 테스트를 포함한다. `make transport-check`는 로컬 ArduPilot 빌드가 필요하다. 별도 인스턴스 73과 TCP 7548, UDP 14640·9102·9103을 사용하고 시동이 걸리지 않은 상태에서 중립 입력 한 건과 재전송을 검사한다. 실제 기체에 연결하지 않는다. `make docs-check`로 등록된 공개 API의 서명과 문서 링크를 검사한다.

ROS 2가 설치된 호스트에서는 아래 명령으로 같은 검사를 반복할 수 있다. 전용 ROS 도메인 187에서 토픽 8개를 수신한 뒤 어댑터를 종료한다. 이어서 독립적인 Zenoh 구독자가 7개 스트림을 다시 검사한다.

~~~bash
make transport-check ARGS="--with-ros2 --seconds 10"
~~~

2026년 12월 13일 Ubuntu에서 Newton CPU, BlueROV2 Standard, 실험용 CFD 프로필로 검증했다. 설정 시험 후 10초간 IMU 500개, Bar30 100개, DVL 100개, Ping360 997개, 시계 1,000개, 배터리 10개, 기체 상태 50개를 받았다. 수신 구간에서 순번이 건너뛴 스트림은 없었다. Ping360은 400방향, DVL은 100회 모두 바닥을 감지했다. 별도 Jazzy 통합 시험에서는 8개 ROS 토픽이 모두 수신됐고 어댑터를 종료한 뒤 7개 네이티브 스트림이 모두 유지됐다. 이 결과는 로컬 수신 검증이다. 네트워크 지연의 상한, 실제 배터리 정확도, 다른 전송 방식에 대한 우위를 보여주지는 않는다.
