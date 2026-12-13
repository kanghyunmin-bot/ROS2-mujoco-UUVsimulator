# Python API

## ArduSub SITL과 MAVSDK

프로젝트 루트에서 `from uuv_mujoco.sitl import simulation`으로 시작한다.
패키지는 `make sitl-setup`으로 설치한다.

::: sitl

::: mavsdk_client

## Viser 및 기동 시험

::: pilot

::: viser_app

::: viser_scene

::: bridge.plant_link

## Newton 및 Zenoh

::: physics.newton_step

::: bridge.zenoh_sensors

::: zenoh_vehicle

## 센서 실행과 공통 시간

::: bridge.sensor_runtime

::: bridge.simulation_clock

::: bridge.ping360_inbox

## 소비 전력

::: bridge.battery

## T200 추진기

실시간 경로와 오프라인 곡선 선택은 전압 처리 방식이 다르다. 로그를 비교할 때 경로와 실제로 적용한 전압을 함께 기록한다.

### 실시간 전압 보간

::: sim.physics.thruster_performance_loader

### 정규화 명령의 과도 응답

::: sim.physics.thruster_dynamics

### 오프라인 단일 전압 곡선

::: physics.thruster_performance

## 관성 센서

::: bridge.imu_sensor_model

## Bar30 압력 센서

::: bridge.bar30_sensor_model

## A50 도플러 속도계

::: bridge.dvl_a50_sensor_model
