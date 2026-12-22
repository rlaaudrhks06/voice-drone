# voice-drone

> Speak Korean, and a local LLM plans the drone's flight

[한국어](README.ko.md)

![Simulator flight in the 3D view](docs/viewer.png)

Say "10미터로 이륙해서 앞으로 15미터 갔다가 돌아와" (take off to 10 m, go forward 15 m and come back). The program turns it into a flight plan, checks the plan against safety limits, asks for confirmation and flies. Speech recognition and the LLM both run on the Mac.

**So far it has flown only in the ArduPilot simulator (SITL).** Voice control has not been tested on a real aircraft. Do not use it for real flight as is.

## How it works

```
voice -> Whisper -> Qwen2.5-3B -> plan (JSON) -> safety check -> confirmation -> MAVLink -> drone
```

- **The LLM only translates.** It picks from 11 fixed tools such as takeoff, move and orbit.
- **Every plan passes a separate safety check.** Altitude, distance, speed and battery are simulated before anything moves. One violation rejects the whole plan.
- **Emergency words skip the LLM.** 정지 (stop), 착륙 (land) and 복귀 (return) run immediately. If a step fails, the drone holds its position.

| Limit | Value |
|---|---|
| Altitude | 2 to 50 m |
| Distance from home | 150 m |
| Speed | 10 m/s |
| Battery | Below 30%, only landing and returning are allowed |

## Run

An Apple Silicon Mac and Python 3.12 are required. The models download on first use.

1. Install the packages.

```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

2. Build [ArduPilot](https://ardupilot.org/dev/docs/building-setup-mac.html) Copter 4.5.7 for SITL, then start the simulator with its path.

```bash
ARDUPILOT=/path/to/ardupilot sitl/start.sh
```

3. Give a command in another terminal.

```bash
.venv/bin/python voice/voice.py    # voice
.venv/bin/python voice/chat.py     # text
```

`sitl/stop.sh` stops the simulator.

To watch the flight in 3D, run this in another terminal and open `http://localhost:8002`.

```bash
.venv/bin/python viewer/viewer.py
```

## Structure

| Path | Role |
|---|---|
| `voice/voice.py`, `voice/chat.py` | Voice and text input |
| `voice/planner.py` | Korean command to plan |
| `voice/safety.py` | Safety check |
| `voice/drone.py` | Drone tools over MAVLink |
| `voice/run_plan.py` | Runs a JSON plan directly |
| `sitl/` | Simulator settings, 4S and 6S battery comparison |
| `viewer/` | 3D flight view |

## Test

The safety check and the plan corrections can be tested without a drone.

```bash
.venv/bin/python voice/test_planner.py
.venv/bin/python voice/test_safety.py
```

## Known limits

- The base LLM can still misread a command. Missing takeoffs, wrong numbers and landings nobody asked for are corrected in code, and the confirmation is built from the final plan. Check it before you approve.
- The airframe models in `sitl/models` are estimates, not measurements.
