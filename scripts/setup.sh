#!/usr/bin/env bash
# One-time setup of the whole SAM stack on Ubuntu 24.04 + ROS 2 Jazzy.
#
#   ./scripts/setup.sh            # everything (asks for sudo once for apt/rosdep)
#   ./scripts/setup.sh --no-gpu   # skip the YOLO and Whisper environments (no NVIDIA GPU: no visitors/voice)
#
# What it does (idempotent: run it again after a `git pull`):
#   1. apt + rosdep dependencies, and `uv` (Python environments)
#   2. CoppeliaSim Edu 4.10 in ~/CoppeliaSim (or $COPPELIASIM_ROOT), if it is not there yet
#   3. ROS 2 workspace in ~/sam_ws (or $SAM_WS): this repo's code/ + the Pepper base repo (robot meshes,
#      Nav2 helpers), built with colcon --symlink-install
#   4. Python environments in $SAM_WS/venvs: manip (CoppeliaSim ZMQ client, scikit-learn, py_trees),
#      yolo (ultralytics, GPU) and voice (faster-whisper, GPU); YOLO weights in $SAM_WS/weights
#   5. .env from .env.example (Gemini chat; optional)
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
CODE=$ROOT/code
WS=${SAM_WS:-$HOME/sam_ws}
COPPELIA=${COPPELIASIM_ROOT:-$HOME/CoppeliaSim}
BASE_REPO=https://github.com/KevinInoCol/Pepper-in-ROS2-Jazzy-and-Ubuntu-24
BASE_COMMIT=76c82e4
COPPELIA_URL=https://downloads.coppeliarobotics.com/V4_10_0_rev0/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04.tar.xz
GPU=1
[ "${1:-}" = "--no-gpu" ] && GPU=0

step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

[ -f /opt/ros/jazzy/setup.bash ] || {
  echo "ROS 2 Jazzy is not installed (/opt/ros/jazzy). Install ros-jazzy-desktop first:"
  echo "  https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"
  exit 1
}
# ROS setup scripts reference unset variables
set +u; source /opt/ros/jazzy/setup.bash; set -u

step "1/5 System packages"
sudo apt-get update -qq
sudo apt-get install -y -qq git curl xz-utils xdotool x11-utils python3-pip python3-rosdep python3-colcon-common-extensions \
  python3-requests python3-numpy python3-scipy python3-sklearn python3-yaml python3-pil python3-opencv python3-zmq \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit ros-jazzy-py-trees \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-cv-bridge
command -v uv >/dev/null || { curl -LsSf https://astral.sh/uv/install.sh | sh; }
export PATH=$HOME/.local/bin:$PATH

step "2/5 CoppeliaSim 4.10 ($COPPELIA)"
if [ -x "$COPPELIA/coppeliaSim.sh" ]; then
  echo "already installed"
else
  mkdir -p "$COPPELIA"
  curl -L --fail "$COPPELIA_URL" | tar -xJ -C "$COPPELIA" --strip-components=1
fi
# the "Undo / redo" modal of big scenes freezes the remote API: disable it
mkdir -p ~/.CoppeliaSim
grep -q '^undoRedoEnabled' ~/.CoppeliaSim/usrset.txt 2>/dev/null \
  && sed -i 's/^undoRedoEnabled.*/undoRedoEnabled = false/' ~/.CoppeliaSim/usrset.txt \
  || echo 'undoRedoEnabled = false' >> ~/.CoppeliaSim/usrset.txt

step "3/5 ROS 2 workspace ($WS)"
mkdir -p "$WS/src"
ln -sfn "$CODE" "$WS/src/sam"
if [ ! -d "$WS/src/pepper_base/.git" ]; then
  git clone -q "$BASE_REPO" "$WS/src/pepper_base"
fi
git -C "$WS/src/pepper_base" fetch -q origin && git -C "$WS/src/pepper_base" checkout -q "$BASE_COMMIT"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update -q
rosdep install -y -r -q --from-paths "$WS/src" --ignore-src --rosdistro jazzy || true
cd "$WS"
set +u
colcon build --symlink-install --packages-up-to sam_coppelia sam_manipulacion pepper_description \
  --event-handlers console_cohesion- --cmake-args -DCMAKE_BUILD_TYPE=Release
set -u

step "4/5 Python environments ($WS/venvs)"
mkdir -p "$WS/venvs" "$WS/weights"
mkvenv() {  # name, packages...
  local dir=$WS/venvs/$1; shift
  [ -x "$dir/bin/python" ] || uv venv -q --python /usr/bin/python3 --system-site-packages "$dir"
  uv pip install -q --python "$dir/bin/python" "$@"
}
mkvenv manip coppeliasim-zmqremoteapi-client==2.0.4 py-trees==2.2.3 pydot scikit-learn cbor
if [ $GPU = 1 ]; then
  mkvenv yolo ultralytics==8.4.6 "numpy<2" lap
  mkvenv voice faster-whisper==1.2.1 nvidia-cublas-cu12 "nvidia-cudnn-cu12==9.*"
  [ -f "$WS/weights/yolo11m.pt" ] || curl -L --fail -o "$WS/weights/yolo11m.pt" \
    https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11m.pt
  # Whisper large-v3-turbo (~1.6 GB) is downloaded into $WS/weights/whisper on the first voice phrase
fi

step "5/5 .env (Gemini chat, optional)"
[ -f "$ROOT/.env" ] || { cp "$ROOT/.env.example" "$ROOT/.env"; echo "created .env: fill GCP_PROJECT_ID to enable the chat"; }

printf '\n\033[1;32mSetup done.\033[0m Start everything with:  ./scripts/start.sh\n'
