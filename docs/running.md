# Running SAM — clone and run

Everything needed to run the full system is in [`code/`](../code): the ROS 2 packages, the CoppeliaSim house
scene, the phone app and the Kervin behavior-tree panel. Two scripts do the rest.

```bash
git clone https://github.com/cursos-unicamp/IA368II-autonomous-cleaning-robot.git
cd IA368II-autonomous-cleaning-robot
./scripts/setup.sh      # once (and again after a git pull): dependencies, CoppeliaSim, workspace, environments
./scripts/start.sh      # every time: the whole stack; Ctrl+C stops all of it
```

## Requirements

| | |
|---|---|
| OS | Ubuntu 24.04 with a desktop session (CoppeliaSim needs its window: headless the SAM scene does not move) |
| ROS 2 | Jazzy (`ros-jazzy-desktop`), already installed — `setup.sh` installs the rest (Nav2, slam_toolbox, MoveIt, py_trees…) |
| GPU | NVIDIA with CUDA for YOLO (visitors) and Whisper (voice). Without one: `setup.sh --no-gpu` and `start.sh --no-voice` (navigation, cleaning and manipulation still work) |
| Disk | ~10 GB (CoppeliaSim, ROS packages, Python environments, Whisper weights) |

## What `setup.sh` does

1. apt + `rosdep` dependencies and [`uv`](https://docs.astral.sh/uv/) (asks for `sudo`).
2. **CoppeliaSim Edu 4.10** into `~/CoppeliaSim` (or `$COPPELIASIM_ROOT`) if it is not there; disables the
   "Undo / redo" modal that freezes the remote API on big scenes.
3. **ROS 2 workspace** `~/sam_ws` (or `$SAM_WS`): `src/sam` → this repo's `code/`, plus the
   [Pepper base repo](https://github.com/KevinInoCol/Pepper-in-ROS2-Jazzy-and-Ubuntu-24) (robot meshes, Nav2
   helpers) pinned to a known commit; `colcon build --symlink-install`.
4. **Python environments** in `~/sam_ws/venvs`: `manip` (CoppeliaSim ZMQ client, scikit-learn, py_trees),
   `yolo` (ultralytics) and `voice` (faster-whisper); `yolo11m.pt` in `~/sam_ws/weights`.
5. `.env` from [`.env.example`](../.env.example) for the Gemini chat (optional).

## What `start.sh` starts

| # | Process | Notes |
|---|---|---|
| 1 | CoppeliaSim with `code/sam_coppelia/scenes/scene_house_sam.ttt` (ZMQ port 23010) | the simulation is started automatically; `nag_watch.sh` closes the Edu "Registration" popup that freezes it every ~15 min |
| 2 | `ros2 launch sam_coppelia house.launch.py` | Nav2 + AMCL on the house map, places, visitor approach (+ voice), cleaning + charging dock, Ervin's manipulation bridge, MoveIt, detector, `sam_fetch`; RViz |
| 3 | `code/sam_coppelia/tools/sam_bridge.py` (HTTP :8080) | the phone app's server |
| 4 | Kervin backend in observer mode (:8765) | serves the panel at http://localhost:8765; it only listens to ROS, never commands the robot |

Options: `--no-voice`, `--no-rviz`, `--remote`. The logs of every process go to `logs/<date>/`.

## Phone app

Install the APK from the [latest release](https://github.com/cursos-unicamp/IA368II-autonomous-cleaning-robot/releases)
(Android, arm64), or build it: `cd code/pepper_app && flutter build apk --release`.

- **Same WiFi:** app Settings → host = the PC's IP (`start.sh` prints it), port `8080`.
- **From anywhere** (`./scripts/start.sh --remote`): needs [ngrok](https://ngrok.com/download) with your token
  (`ngrok config add-authtoken <token>`). `start.sh` opens two tunnels and prints the app's remote URL, user and
  password (set your own with `SAM_APP_USER` / `SAM_APP_PASS`), and the Kervin panel link. The app falls back to
  the remote URL when the LAN host does not answer.
- To bake the remote URL into the APK (nothing to type on the phone):
  `flutter build apk --release --dart-define=REMOTE_URL=https://… --dart-define=REMOTE_USER=… --dart-define=REMOTE_PASS=…`
  — the tunnel URL changes every time ngrok restarts, so rebuild then.

Try it (the app is in Portuguese, the commands are understood in Spanish or Portuguese): **Câmera & Controle**
(camera and joystick), **Visitante** (call SAM: it finds you and comes), **Limpeza** (zones, battery, dock), and in
**Chat** "me traz a banana da cozinha" / "tira la botella a la basura" / "limpa a sala".

## Gemini chat (optional)

The chat uses Gemini on Vertex AI: put your Google Cloud project in `.env` (`GCP_PROJECT_ID`) and log in once
with `gcloud auth application-default login`. Without it everything else works; SAM answers with fixed replies
and the commands (go to / clean / bring / throw away) are still understood by the rule-based intents
(`code/sam_coppelia/sam_coppelia/intents.py`).

## Troubleshooting

| Symptom | Fix |
|---|---|
| "Port … is already in use" | the stack (or an old CoppeliaSim) is still running: close it, or `pkill -f coppeliaSim` |
| The robot does not move / the simulation is frozen | a CoppeliaSim popup is open (Registration, Undo/redo): close it; `nag_watch` does it for the Registration one |
| RViz shows the robot lost at start | give AMCL a few seconds of motion, or set the initial pose with "2D Pose Estimate" |
| No voice transcription | first phrase downloads Whisper (~1.6 GB) to `~/sam_ws/weights/whisper`; check `logs/<date>/house.log` |
| The app says "offline" outside the LAN | start with `--remote` and use the printed URL / user / password exactly (case-sensitive) |

## Where the code lives

| Folder | Content |
|---|---|
| `code/sam_coppelia` | SAM in the house: scene, `sam_ros2.lua`, maps, Nav2 config, places, visitors, cleaning, fetch, app bridge |
| `code/sam_manipulacion` | Ervin's manipulation: URDF/SRDF, MoveIt, CoppeliaSim bridge, RGB-D detector, GMM grasps, behavior trees |
| `code/pepper_cleaning`, `code/pepper_visitors`, `code/pepper_multilaser_slam`, `code/pepper_museum` | the Pepper project packages SAM reuses (cleaning, visitors + voice, SLAM tools) |
| `code/pepper_app` | Flutter phone app + its Python bridge (`bridge/`) and Gemini agent |
| `code/Kervin-Backend`, `code/Kervin-Frontend` | Kervin behavior-tree panel (FastAPI + React, `dist/` prebuilt) |

This is a snapshot of the working repository (branch `coppelia` of Kevin's project repo); the bench scenes of
`sam_manipulacion` (`scenes/banco_*.ttt`, `sam_manip.ttt`, ~130 MB) are not included since the house does not
use them.
