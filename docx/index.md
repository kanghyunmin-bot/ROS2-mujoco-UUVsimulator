# UUV-SIM 개발자 문서

BlueROV2 Standard를 기준으로 추진기 명령, 센서 측정과 수심 변환을 추적한다.
시뮬레이터를 시작하지 않고 등록한 Python 모듈과 C++ 헤더의 API를 확인할 수 있다.

| 찾는 내용 | 출발점 |
| --- | --- |
| ROS 2 없이 실행, 옵션 연결, 시간·배터리·명령 검증 | [통신과 검증](communication.md) |
| 전압과 PWM에 따른 추력, 역전 시 감속 | [T200 및 센서 API](api/python.md) |
| 좌표축의 방향과 수심 단위 | [구조와 좌표계](architecture.md) |
| 함수 이동, 설정 변경, 지원 종료 | [변경 및 이전](migration.md) |
| 예전 실험과 그래프 재현 | [이전 버전과 재현](legacy.md) |

## 로컬에서 열기

Ubuntu 24.04, Python 3.12 기준으로 저장소 루트에서 실행한다. ROS 2, MuJoCo, GPU는 문서 빌드에 필요하지 않다.

```bash
sudo apt-get install python3.12-venv doxygen graphviz
make docs-setup
make docs-check
make docs-serve
```

브라우저에서 [로컬 문서](http://127.0.0.1:8000/)를 연다. 미리보기는 Ctrl+C로 종료한다.
`make docs`는 정적 사이트를 `.docs-build/site/`에 생성한다. 빌드 결과와 가상환경은 커밋하지 않는다.

## GitHub에서 보기

[Developer docs 실행 목록](https://github.com/kanghyunmin-bot/ROS2-mujoco-UUVsimulator/actions?query=workflow%3A%22Developer+docs%22)에서 커밋에 해당하는 `uuv-docs-<SHA>`를 내려받는다.
압축을 푼 폴더에서 `python3 -m http.server 8000 --bind 127.0.0.1`을 실행하면 검색과 내부 링크를 이용할 수 있다.
`revision.txt`로 코드 버전을 확인한다.

## 문서 작성 원칙

- 함수 계약은 Python docstring과 C++ Doxygen 주석에서 관리한다. 파라미터의 단위, 축 방향, 반환값, 오류 조건을 명시한다.
- 하드웨어 측정값, CFD 추정치, 보정값을 구분하고 출처와 적용 범위를 기록한다.
- 설계 이유는 [구조 문서](architecture.md)에, 사용자에게 필요한 대응은 [이전 안내](migration.md)에 한 번씩 기록한다.
- 자동 생성한 HTML이나 API 목록을 수동으로 수정하지 않는다.
