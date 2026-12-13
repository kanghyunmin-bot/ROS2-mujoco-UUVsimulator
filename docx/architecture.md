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

`make ros2`는 로드한 RMW를 출력한다. 기본값은 `rmw_zenoh_cpp`다.
첫 실행은 TCP 127.0.0.1의 7447번 포트에 라우터를 연다. 기존 라우터를 재사용할 때는 먼저 띄운 프로세스가 라우터를 관리한다.
직접 관리할 때는 `UUV_ZENOH_ROUTER=external`을 지정한다. SITL의 JSON과 MAVLink는 별도 경로를 유지한다.

### 로컬 공유 메모리

시뮬레이터와 별도 구독자 모두 저장소 루트에서 `source ros2/env.bash`로 실행 환경을 준비한다.
`make ros2`는 이 파일을 자동으로 읽는다. 기본 로컬 설정에서 쓰기 가능한 `/dev/shm`에 256 MiB 이상 남아 있으면 Zenoh 공유 메모리를 요청한다.
사용자가 지정한 Zenoh 세션·라우터 설정을 우선한다. 작은 메시지나 공유 메모리 연결이 성립하지 않은 경우에는 일반 전송을 사용할 수 있다.
`ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=false`로 끄려면 라우터, 발행자, 구독자를 같은 설정으로 재시작한다.

### 비교 방법

실행 중인 시뮬레이터와 로컬 라우터를 종료하고 별도 설정이 없는 새 셸에서 아래 명령을 실행한다.
Linux, EGL, ROS 2 Jazzy, 두 RMW 패키지와 사용하지 않는 ROS 도메인 141~167이 필요하다. 시작 도메인은 `ROS_DOMAIN_ID`로 바꿀 수 있다.

```bash
bash tools/compare_transport.bash
```

- 같은 PC에 시뮬레이터와 구독자를 별도 프로세스로 띄운다. Fast DDS 기본 설정, Zenoh 공유 메모리 끔, Zenoh 공유 메모리 켬의 실행 순서를 바꾼다.
- 실시간 실험은 각 6회 15,000스텝, 대기 없는 실험은 각 3회 20,000스텝이다. 뷰어와 SITL을 제외한다. 0.5 ms 물리 간격과 시뮬레이션 시간 기준 센서 주기를 유지한다.
- 640 × 360 왼쪽 RGB 영상 15 Hz에는 ROS 2 sensor data QoS를, IMU에는 reliable 깊이 10을 요청한다. 센서 처리 100 Hz와 IMU 모델 기본 50 Hz를 구분한다.
- CSV의 `publish_ms`는 발행 호출에 걸린 시간이다. `latency_ms`는 같은 호출 직전부터 구독자 콜백 진입까지 단조 시계로 잰 값이다. 두 구간은 겹치므로 더하지 않는다. 렌더링과 센서 생성 시간은 두 지표에서 모두 제외한다.
- 첫 1초는 실제 경과 시간 기준으로 제외한다. 토픽과 원본 타임스탬프로 수신 여부를 대조하고 미수신 행은 지연 값을 비워 둔다. `summary.csv`는 조건별 전체 수신 표본의 지연 백분위와 수신 건수를 함께 담는다.
- RTF는 전체 루프의 시뮬레이션 시간을 경과 시간으로 나눈 값이다. `sim_cpu_s`는 시뮬레이터 프로세스의 CPU 시간이며 구독자와 라우터는 제외한다. 로컬 측정값을 원격 네트워크 성능으로 해석하지 않는다.

물리 루프만 확인할 때는 `make headless ARGS="--steps 20000 --unpaced"`를 사용한다. 외부 시간에 맞춰야 하는 SITL에는 이 옵션을 쓸 수 없다.

## ArduSub와 상위 제어

`make sitl`은 로컬 ArduSub와 MuJoCo를 실행한다. MuJoCo가 생성한 센서 상태와 펌웨어의 서보 출력은 JSON UDP로 교환한다. Python 제어기는 MAVSDK로 ArduSub에 직접 연결한다. 기본 연결은 루프백 UDP 14540이다. 펌웨어와 시뮬레이터는 별도 프로세스로 실행된다. 실행별 펌웨어 로그와 파라미터는 `logs/sitl/`에 분리한다.

- `make sitl ARGS="--check"`는 기체 식별, 자세, 서보 출력과 버전 조회 응답을 검사하고 종료한다. 시동이나 모드 전환 명령은 보내지 않는다.
- `make sitl ARGS="--ros2"`는 센서용 ROS 2 브리지를 추가한다. MAVSDK의 제어 링크와 독립적이다. `--qgc`는 별도로 UDP 14550에 QGroundControl용 출력을 연다.
- `make ros2 ARGS="--ros2-mavros-compat"`는 이전 토픽과 서비스를 사용하는 제어기를 위한 실행 경로다. 기존 외부 MAVROS 실행법은 [이전 안내](migration.md)에 정리했다.

기본 연구 실행에서 센서와 시뮬레이션 시계는 ROS 2와 독립적으로 동작한다. [통신과 검증](communication.md)에서 기체 상태, 배터리 추정 및 ROS 2 어댑터 연결을 확인한다.

## Newton과 센서 실험

`make setup`과 `make research-setup`을 실행하고 ArduPilot 소스 위치를 `ARDUPILOT_ROOT`로 지정한다.
`make research`는 BlueROV2 Standard와 실험용 `bluerov2_cfd` 계수를 선택한다.
`make research ARGS="--check"`는 SITL 연결, 자세와 서보 수신, 명령 수락을 확인하고 종료한다.
기본 프로필은 유지했다. 실험용 계수로 재생하면 전체 상대 수심 오차가 커졌다.

| 기능 | 구현과 범위 |
| --- | --- |
| 강체 적분 | Newton 1.9.0의 CPU SolverSemiImplicit가 단일 선체의 위치·자세·속도를 갱신한다. |
| 기존 로직 | T200 응답 및 6자유도 유체 힘을 유지한다. MuJoCo가 접촉 제약력, 추진기 힘, 센서 기구학과 렌더링을 처리한다. 이 경로에서 MuJoCo 시간 적분은 수행하지 않는다. |
| 센서 전송 | 로컬 Zenoh TCP 7448번 포트에서 `uuv/bluerov2/{imu,bar30,dvl,ping360}`을 발행한다. 같은 프로세스에서 기존 ROS 2 브리지와 동시 선택하지 않는다. 별도 어댑터는 동시에 실행할 수 있다. |
| 제어 | MAVSDK와 ArduSub 사이 MAVLink, ArduSub와 시뮬레이터 사이 JSON UDP를 유지한다. 비행제어기 내부의 동역학 입력과 공개 센서 패킷은 구분한다. |

네이티브 경로는 100 Hz로 센서 전달을 확인해 50 Hz IMU와 10 Hz 압력계·DVL의 수집 시각을 맞춘다. SITL 입력은 별도 400 Hz다.
센서 수신은 별도 터미널에서 `.venv/bin/python tools/check_zenoh.py --seconds 20`으로 점검한다.
IMU는 각속도와 가속도, Bar30은 절대압력, A50은 속도·고도와 유효 플래그, Ping360은 각도와 반사 강도 배열을 보낸다.
센서 생성 과정에서만 물리 상태를 사용한다. 공개 패킷에 기체 위치, 정답 속도, 자세 정답을 넣지 않는다.
A50 잠금이 풀리면 속도와 고도는 null이다. 장착점 입력이 손상되면 오류를 보고한다.

시계와 배터리를 추가하기 전의 센서 전용 실행에서 20초간 IMU 1,000개, Bar30 200개, A50 200개와 Ping360 프로필 1,994개를 받았다. A50은 모두 유효했고 400개 소나 방향을 확인했다.

장착 위치는 가정값이다. 외형 메시의 높이 범위는 기체 좌표 −116.3~138.9 mm다.
Ping360의 음향 중심은 상단 중앙 +210 mm, A50은 하단 중앙 −150 mm다.
음향 중심이 수면 위로 나오면 소나 스캔을 중지하며 A50은 반환 신호를 잃는다. 다시 잠기면 지나간 시각의 소나 패킷을 만들지 않는다.
상단은 수평 스캔, 하단은 FRD 네 빔을 사용한다. 장착물의 질량과 형상은 유체 해석에 포함하지 않았다.
수조 시작 위치는 벽이 DVL 빔에 들어오지 않도록 (−3.25, 0, −2) m로 옮겼다.
Newton 선체 질량과 관성에는 회전 시각화용 부품 6개를 합산한다. 부력과 중력은 같은 10.012 kg 기체 질량을 기준으로 한다.
CI에서 선체 가림, 네 빔의 바닥 교차, 바닥 부재, 유효하지 않은 속도, 회전 중 외력과 접촉을 검사한다.

### 웹 뷰어와 센서 확인

`make web`은 같은 X11 세션에서 이 프로젝트의 Zenoh 지원 MuJoCo 수조 창만 찾아 JPEG로 전달한다.
이 영상과 별개로 Ubuntu의 웹 서버가 로컬 Zenoh 피어(`127.0.0.1:7448`)의 `uuv/bluerov2/*`를 구독한다.
브라우저는 SSH 터널로 HTTP 포트 8765에 접속한다. 웹 화면에서 기체 명령을 전송할 수 없다.

![Ubuntu에서 측정한 웹 화면 예시](validation/zenoh-view.png)

센서 수신율은 서버에 지난 2초간 도착한 패킷 수를 2로 나눈 값이다. 1초 이상 데이터가 없으면 미수신으로 표시한다.
누락 수는 서버에서 센서별 연속 번호가 건너뛴 합계이며 번호나 시간이 되돌아가면 해당 센서의 집계를 초기화한다.
Ping360은 최근 9초의 반사 강도를 방향별로 표시한다. 화면 FPS는 브라우저의 영상 갱신률이며 물리 계산 주기와 별개다.

### 실시간 성능

개발용 Ubuntu PC에서 같은 CFD 프로필, 기본 0.5 ms 스텝과 Zenoh 센서 발행을 사용했다.
각 엔진을 번갈아 3회 실행했다. 헤드리스 시험은 SITL·뷰어·수신기와 초기 컴파일을 제외하며, 다른 시뮬레이터 뷰어가 별도로 실행 중이었다.

| 엔진 | 20,000스텝 RTF 3회 | 중앙값 |
| --- | --- | --- |
| Newton CPU | 1.9639, 1.9849, 2.0119 | 1.9849 |
| MuJoCo | 3.1540, 3.2271, 3.2525 | 3.2271 |

`make headless ARGS="--engine newton --profile bluerov2_cfd --zenoh --steps 20000 --unpaced"`
에서 엔진만 바꾼다. 실제 GUI에서는 별도로 SITL과 MAVSDK를 연결해 30 FPS와 RTF 1.00을 관찰했다.
단일 기체에서 Newton의 더 높은 처리량이나 하드 실시간 마감 보장을 주장할 근거는 없다. GPU/MJWarp는 이 시험에 포함되지 않았다.

### OpenFOAM 저항 추정

저장소의 프로펠러 없는 15개 외형 메시를 복셀화하고 셀보다 작은 틈을 정리했다.
OpenFOAM v1912 simpleFoam, 정상 RANS, 표준 k-epsilon, 벽함수, 물 밀도 1,000 kg/m³, 동점도 0.000001 m²/s 조건이다.
각 양의 축 방향으로 물을 흘렸다. 추정한 항력은 상대속도 v에 대해 `−a v − b |v| v`로 적용한다.
반대 방향 대칭은 가정이다. 회전 감쇠는 기존 값, 부가질량은 기존 0으로 남아 있다. 계류선과 회전 추진기 유동은 제외했다.

| 축 | a (N s/m) | b (N s²/m²) | 0.5 m/s CFD 힘 (N) | 모델−CFD (N) | 격자 차이¹ |
| --- | ---: | ---: | ---: | ---: | ---: |
| 전후 | 0.02419 | 39.59069 | 9.9111 | −0.00137 | 19.27% |
| 좌우 | 0.00375 | 69.37317 | 17.3453 | −0.00011 | 2.41% |
| 상하 | 0.01943 | 74.69691 | 18.6848 | −0.00090 | 2.75% |

¹ 20 mm와 14 mm의 힘 차이를 14 mm 결과로 나눴다. 격자에 따라 닫히는 틈도 달라진다.
전후 방향 격자 의존성이 특히 크다. 정상 해석의 내부 보간 오차만으로 실물 정확도를 판단할 수 없다.
14 mm 212,142셀에서 0.25와 0.75 m/s 두 점을 비음수 최소제곱으로 맞추고 0.5 m/s는 확인용으로 남겼다.
20 mm 141,367셀은 0.5 m/s로 비교했다. 각 550회 중 마지막 50회의 힘을 평균했다.
[해석별 힘과 수치 잔차](validation/openfoam.json)에 평균력 변화, 표준편차, 연속방정식 및 각 수송식 잔차를 기록했다.

```bash
# OpenFOAM v1912 환경을 활성화한 뒤 새 출력 폴더를 사용한다.
.venv/bin/python tools/foam_hull.py logs/fine --pitch 0.014
.venv/bin/python tools/foam_hull.py logs/coarse --pitch 0.020 --speeds 0.5
for case in logs/{fine,coarse}/[012]_*; do
  checkMesh -case "$case" > "$case/check.log" && simpleFoam -case "$case" > "$case/run.log" || exit 1
done
.venv/bin/python tools/fit_foam.py logs/fine logs/coarse logs/fit.json --profiles-out logs/profiles.json
make headless ARGS="--engine newton --profile-file logs/profiles.json --profile bluerov2_cfd --steps 2000"
```

### 실측 센서 잔차

[DFKI v3](https://zenodo.org/records/17360027)의 기체 내장 센서와 서보 출력을 ROS 2 bag으로 변환했다.
원본 rosbag과 구분한다. 각 실험의 RC 출력 6채널, 전압, 절대압력 및 기체 자세·각속도만 읽는다.
초기 자세·각속도·압력은 시작 시점 이하의 마지막 측정값을 사용한다. 초기 선속도는 0으로 가정했다.
실측 PWM은 다음 명령까지 유지한다. 시작 후 기체 상태를 실측으로 재설정하지 않는다.
DFKI 수면압 103,520 Pa와 수조 밀도 1,000 kg/m³를 두 경로에 동일하게 사용했다. 전용 재생 장면은 1 ms 스텝이다.

기존 보정에 쓰인 random, circle, 5m, 10m, 15m는 제외했다. 센서 출력으로 CFD 계수를 조정하지 않았다.
나머지 네 기록에서도 과거 분석 이력이 있어 새 외부 검증셋으로 간주하지 않는다.
각 기록 공통 시간축의 시작, 1/3, 2/3에서 각각 10초씩 재생한다. 실측을 센서 캡처 시각에 선형 보간한다.
잔차는 시뮬레이션에서 실측을 뺀 값이다. 상대 수심은 각 구간 첫 압력 잔차를 빼고 9,806.65 Pa/m로 나눴다.

| 기록 | 기존 상대 수심 RMSE (m) | CFD 상대 수심 RMSE (m) |
| --- | ---: | ---: |
| 7m | 0.716 | 0.742 |
| 12m | 0.663 | 0.585 |
| 14m | 0.462 | 0.764 |
| serpentine | 0.287 | 0.783 |
| 전체 120초 | 0.559 | 0.723 |

각 구간 시작부터 누적한 상대 수심 RMSE는 다음과 같다. 단위는 m다.

| 계수 | 1초 | 3초 | 5초 | 10초 |
| --- | ---: | ---: | ---: | ---: |
| 기존 | 0.0438 | 0.1142 | 0.2164 | 0.5586 |
| CFD | 0.0642 | 0.1703 | 0.2985 | 0.7229 |

![12개 평가 구간의 상대 수심 잔차](validation/depth.png)

[쌍별 센서 결과](validation/onboard.json)에 수압 1,200개, 각속도 6,000개와 접촉 횟수를 집계했다.
CFD 프로필에서 serpentine 두 번째 구간에 접촉이 40스텝 있었다. 이 구간도 점수에 포함했다.
실측 DVL·소나의 정확도는 이 데이터에서 평가하지 않았다.
향후 외부 검증은 독립된 기체 기록을 사전에 지정하고, 현재 확인한 결과를 보고 재조정한 모델은 새 기록에서 평가한다.

```bash
.venv/bin/python uuv_mujoco/real2sim/onboard_bag.py "$DFKI_RAW" logs/bags
for name in 7m 12m 14m serpentine; do
  for profile in bluerov2_standard bluerov2_cfd; do
    .venv/bin/python uuv_mujoco/real2sim/evaluate_bag.py "logs/bags/$name" "logs/$profile/$name" --profile "$profile" || exit 1
  done
done
.venv/bin/python tools/compare_onboard.py logs/bluerov2_standard logs/bluerov2_cfd logs/scores.json
# Matplotlib가 있는 파이썬을 사용한다.
python3 tools/plot_onboard.py logs/bluerov2_standard logs/bluerov2_cfd logs/depth.png
```
