#!/usr/bin/env bash
# Starts the whole SAM stack with one command (after ./scripts/setup.sh). Ctrl+C stops everything.
#
#   ./scripts/start.sh              # CoppeliaSim + ROS 2 (Nav2, cleaning, visitors, manipulation) + app bridge + Kervin
#   ./scripts/start.sh --no-voice   # without Whisper (no GPU, or no voice needed)
#   ./scripts/start.sh --no-rviz
#   ./scripts/start.sh --remote     # + ngrok tunnels for the phone app and the Kervin panel (outside the LAN)
#
# Logs of every process: logs/<date>/ in the repo.
set -uo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
CODE=$ROOT/code
WS=${SAM_WS:-$HOME/sam_ws}
COPPELIA=${COPPELIASIM_ROOT:-$HOME/CoppeliaSim}
PORT=23010
VOICE=true; RVIZ=true; REMOTE=0
for a in "$@"; do
  case $a in
    --no-voice) VOICE=false ;;
    --no-rviz) RVIZ=false ;;
    --remote) REMOTE=1 ;;
    *) echo "unknown option $a"; exit 1 ;;
  esac
done
[ -x "$WS/venvs/voice/bin/python" ] || VOICE=false
LOG=$ROOT/logs/$(date +%F_%H%M%S); mkdir -p "$LOG"

[ -f "$WS/install/setup.bash" ] || { echo "Run ./scripts/setup.sh first"; exit 1; }
[ -x "$COPPELIA/coppeliaSim.sh" ] || { echo "CoppeliaSim not found in $COPPELIA (set COPPELIASIM_ROOT)"; exit 1; }
for p in $PORT 8080 8765; do
  (exec 3<>/dev/tcp/127.0.0.1/$p) 2>/dev/null && { echo "Port $p is already in use: is the stack already running?"; exit 1; }
done

set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; set -u
export PATH=$HOME/.local/bin:$PATH
export SAM_WS=$WS SAM_ENV_FILE=$ROOT/.env \
       SAM_MANIP_VENV=$WS/venvs/manip PEPPER_YOLO_VENV=$WS/venvs/yolo PEPPER_VOICE_VENV=$WS/venvs/voice \
       PEPPER_YOLO_MODEL=$WS/weights/yolo11m.pt PEPPER_WHISPER_DIR=$WS/weights/whisper

PIDS=()
run() {  # name, command...: in its own process group, output to logs/
  local name=$1; shift
  setsid "$@" > "$LOG/$name.log" 2>&1 &
  PIDS+=($!)
  echo "  started $name (log: logs/$(basename "$LOG")/$name.log)"
}
stop() {
  echo; echo "Stopping..."
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT -- -"${PIDS[i]}" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  exit 0
}
trap stop INT TERM

cd "$CODE"
echo "1/5 CoppeliaSim (house scene, ZMQ port $PORT)"
run nag_watch sam_coppelia/tools/nag_watch.sh
run coppeliasim "$COPPELIA/coppeliaSim.sh" -GzmqRemoteApi.rpcPort=$PORT sam_coppelia/scenes/scene_house_sam.ttt
for i in $(seq 120); do (exec 3<>/dev/tcp/127.0.0.1/$PORT) 2>/dev/null && break; sleep 1; done
"$WS/venvs/manip/bin/python" - "$PORT" <<'EOF' || { echo "Could not start the simulation"; stop; }
import sys, time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
sim = RemoteAPIClient(port=int(sys.argv[1])).require('sim')
sim.startSimulation()
time.sleep(2)
print('  simulation running' if sim.getSimulationState() != sim.simulation_stopped else '  simulation NOT running')
EOF

echo "2/5 ROS 2: Nav2 + places + cleaning + visitors + manipulation (house.launch.py)"
run house ros2 launch sam_coppelia house.launch.py port:=$PORT voice:=$VOICE rviz:=$RVIZ
sleep 8
echo "3/5 Phone app bridge (HTTP :8080)"
run app_bridge python3 sam_coppelia/tools/sam_bridge.py 8080
echo "4/5 Kervin behavior-tree panel (observer, :8765)"
run kervin env KERVIN_MODE=observador Kervin-Backend/run.sh

echo "5/5 Addresses"
IP=$(hostname -I | awk '{print $1}')
echo "  Phone app (same WiFi): Settings -> host $IP, port 8080"
echo "  Kervin panel:          http://localhost:8765   (other devices: http://$IP:8765)"
if [ $REMOTE = 1 ]; then
  if ! command -v ngrok >/dev/null; then
    echo "  --remote: ngrok is not installed (https://ngrok.com/download, then: ngrok config add-authtoken <token>)"
  else
    APP_USER=${SAM_APP_USER:-sam}
    APP_PASS=${SAM_APP_PASS:-$(tr -dc a-z0-9 </dev/urandom | head -c 10)}
    cat > "$LOG/ngrok.yml" <<EOF
version: "3"
tunnels:
  app:   {proto: http, addr: 8080, basic_auth: ["$APP_USER:$APP_PASS"]}
  panel: {proto: http, addr: 8765}
EOF
    NGCONF=$(ngrok config check 2>&1 | grep -o '/[^ ]*\.yml' | head -1)
    run ngrok ngrok start --all --config "${NGCONF:-$HOME/.config/ngrok/ngrok.yml}" --config "$LOG/ngrok.yml" --log stdout
    for i in $(seq 20); do
      T=$(curl -s localhost:4040/api/tunnels 2>/dev/null) && echo "$T" | grep -q public_url && break; sleep 1
    done
    APP_URL=$(echo "$T" | python3 -c "import json,sys;print(next(t['public_url'] for t in json.load(sys.stdin)['tunnels'] if t['name']=='app'))" 2>/dev/null)
    PANEL_URL=$(echo "$T" | python3 -c "import json,sys;print(next(t['public_url'] for t in json.load(sys.stdin)['tunnels'] if t['name']=='panel'))" 2>/dev/null)
    echo "  Phone app (anywhere): Settings -> remote URL $APP_URL   user $APP_USER   password $APP_PASS"
    echo "  Kervin panel (anywhere): https://sam-ia368.vercel.app/panel/?api=$PANEL_URL"
  fi
fi
echo
echo "Everything is up. Ctrl+C stops all of it."
wait
