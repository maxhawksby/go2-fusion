# Speech to text (host tool)

`vad_listen.py` listens to your microphone, turns speech into text with Whisper, and sends it to the LLM agent's speech bridge at `http://localhost:8000/command`. It runs on your own computer, outside Docker (Windows Python is easiest for the microphone).

## Setup (once)

```shell
cd host_tools/speech_to_text
python -m venv .venv
# Windows: .venv\Scripts\activate    Linux/macOS: source .venv/bin/activate
pip install -r requirements.txt
```

The first run downloads the Whisper `base` model (about 150 MB).

## Run

1. Inside the container: `ros2 run go2_llm_agent speech_bridge` (port 8000; on Docker Desktop for Windows also publish port 8000 in `docker-compose.windows.yml`).
2. On the host: `python vad_listen.py`, then speak a command. Ctrl+C stops it.

Full explanation: [Voice wiki page](../../docs/wiki/voice.md)

## Keyword voice commands without the LLM (Vosk)

`go2_vad_listen_vosk.py` needs the wake phrase "oak" ("hey oak sit", "oak stand up", "oak stop") and matches a fixed list of commands (`COMMANDS` in the script). Recognition runs offline with the bundled `vosk-model-small-en-us-0.15`.

```shell
pip install numpy scipy sounddevice webrtcvad vosk unitree_webrtc_connect
python go2_vad_listen_vosk.py mic        # laptop microphone, commands sent straight to Oak over WebRTC (no ROS)
python go2_vad_listen_vosk.py debug mic  # laptop microphone, prints what it would send, no robot connection
python go2_vad_listen_vosk.py            # Oak's own microphone, commands published on ROS /webrtc_req
```

Moves (`mic` mode only): "oak forward" walks about 0.8 m, "oak back" about 0.45 m, "oak turn left" / "oak turn right" turn about 90 degrees, then Oak stops by itself. Add a number of seconds (one to ten, said as a word) to choose how long: "oak forward three", "oak turn left two seconds", "oak back for four seconds". While it moves, "stop" works without the wake phrase, and any new command cancels the move. Speeds and lengths are in `MOVES` at the top of the script.

In `mic` mode the script opens its own WebRTC connection to Oak (`UNITREE_ROBOT_IP`, default `192.168.50.150`). Oak takes one WebRTC connection at a time, so stop the `go2_robot_sdk` driver first. `MIC_DEVICE` picks a microphone by index or name.
