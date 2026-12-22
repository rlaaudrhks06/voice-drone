# voice-drone

> 한국어로 말하면 로컬 LLM이 드론의 비행 계획을 세우는 프로그램

[English](README.md)

![시뮬레이터 비행을 보여 주는 3D 화면](docs/viewer.png)

"10미터로 이륙해서 앞으로 15미터 갔다가 돌아와"라고 말하면 비행 계획으로 바꾸고, 안전 한도를 검사한 뒤, 확인을 받아 비행한다. 음성 인식과 LLM은 모두 Mac 안에서 실행된다.

**지금까지는 ArduPilot 시뮬레이터(SITL)에서만 비행했다.** 음성 명령을 실제 기체에서 시험한 적은 없으므로, 그대로 실제 비행에 쓰지 않는다.

## 동작 방식

```
음성 -> Whisper -> Qwen2.5-3B -> 계획(JSON) -> 안전 검사 -> 확인 -> MAVLink -> 드론
```

- **LLM은 번역만 한다.** 이륙, 이동, 선회 등 정해진 도구 11개 중에서 고른다.
- **모든 계획은 별도의 안전 검사를 거친다.** 움직이기 전에 고도, 거리, 속도, 배터리를 가상으로 계산하고, 하나라도 넘으면 계획 전체를 거부한다.
- **비상 단어는 LLM을 거치지 않는다.** 정지, 착륙, 복귀는 바로 실행한다. 비행 중 한 단계가 실패하면 그 자리에 멈춘다.

| 한도 | 값 |
|---|---|
| 고도 | 2~50 m |
| 출발점에서의 거리 | 150 m |
| 속도 | 10 m/s |
| 배터리 | 30% 미만이면 착륙과 복귀만 허용 |

## 실행

Apple Silicon Mac과 Python 3.12가 필요하다. 모델은 처음 실행할 때 내려받는다.

1. 패키지를 설치한다.

```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

2. [ArduPilot](https://ardupilot.org/dev/docs/building-setup-mac.html) Copter 4.5.7을 SITL용으로 빌드하고, 그 경로로 시뮬레이터를 켠다.

```bash
ARDUPILOT=/path/to/ardupilot sitl/start.sh
```

3. 다른 터미널에서 명령을 내린다.

```bash
.venv/bin/python voice/voice.py    # 음성
.venv/bin/python voice/chat.py     # 텍스트
```

시뮬레이터는 `sitl/stop.sh`로 끈다.

비행을 3D로 보려면 다른 터미널에서 아래 명령을 실행하고 `http://localhost:8002`를 연다.

```bash
.venv/bin/python viewer/viewer.py
```

## 구조

| 경로 | 역할 |
|---|---|
| `voice/voice.py`, `voice/chat.py` | 음성, 텍스트 입력 |
| `voice/planner.py` | 한국어 명령을 계획으로 변환 |
| `voice/safety.py` | 안전 검사 |
| `voice/drone.py` | MAVLink로 드론을 조종하는 도구 |
| `voice/run_plan.py` | JSON 계획 직접 실행 |
| `sitl/` | 시뮬레이터 설정, 4S·6S 배터리 비교 |
| `viewer/` | 3D 비행 화면 |

## 테스트

안전 검사와 계획 보정은 드론 없이 시험할 수 있다.

```bash
.venv/bin/python voice/test_planner.py
.venv/bin/python voice/test_safety.py
```

## 알려진 한계

- LLM이 명령을 잘못 해석할 수 있다. 빠뜨린 이륙, 틀린 숫자, 시키지 않은 착륙은 코드로 바로잡고, 확인 문장은 최종 계획에서 만든다. 확인 문장을 보고 승인한다.
- `sitl/models`의 기체 모델은 측정값이 아니라 추정값이다.
