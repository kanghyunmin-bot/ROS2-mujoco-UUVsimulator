# 이전 버전과 재현

## 문서 자동화 도입 전 기준

[24708fee09의 저장소](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/tree/24708fee09e3d81d7f99d5eb29ba68616d51879e)를 기준으로 기존 경로를 보존한다.
과거 수치와 그래프를 인용할 때는 그 결과를 만든 실제 커밋과 실험 설정을 별도로 확인한다.

| 자료 | 원본과 용도 |
| --- | --- |
| BlueROV2 Standard | [기체와 T200 배치, 모터 방향](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/docs/contracts/BLUEROV2_MODEL.md) |
| Real2Sim | [DFKI 입력과 재생 절차](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/docs/contracts/REAL2SIM_QUICKSTART.md) |
| 실험 자료 | [기존 분석 스크립트와 보고서 위치](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/blob/24708fee09e3d81d7f99d5eb29ba68616d51879e/document/README.md) |

## 논문 실험을 남길 때

같은 결과를 다시 계산할 수 있도록 커밋 SHA, 데이터 버전과 구간, 기체 설정, 전압·PWM 입력, 시드, 시간 간격, 실행 명령, 지표 계산법을 함께 기록한다.
보정에 쓴 주행과 평가에 쓴 주행을 분리한다. 원자료와 실행 환경은 문서 스냅샷에 자동으로 포함되지 않는다.

## 문서 버전 보존

GitHub Actions의 결과물에는 보존 기한이 있다. 장기 보관용 문서는 깨끗한 작업 폴더에서 다음 명령으로 별도 로컬 브랜치에 저장한다.

```bash
make docs-snapshot VERSION=v1.0.0
.venv-docs/bin/mike list --branch docs-versions
.venv-docs/bin/mike serve --branch docs-versions
```

위 버전은 사용 예시다. 실제 릴리스 태그를 사용한다. 동일 버전을 덮어쓰거나 원격에 자동 배포하지 않는다.
