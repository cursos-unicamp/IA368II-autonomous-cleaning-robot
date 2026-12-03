#!/usr/bin/env bash
# Arranca Kervin-Backend en :8765 (sirve también el panel compilado de ../Kervin-Frontend/dist).
#   ./run.sh                         simulador + plantillas (sin red, para demos)
#   KERVIN_PLANNER=llm ./run.sh      el planificador es Gemini (Vertex, credenciales de gcloud)
#   KERVIN_MODE=observador ./run.sh  observa al robot por ROS 2 (sourcear ROS antes; no publica nada)
set -e
cd "$(dirname "$0")"
if [ "${KERVIN_MODE:-simulador}" = "observador" ]; then
  source /opt/ros/jazzy/setup.bash; WS=${SAM_WS:-$HOME/pepper_ws}; [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
fi
[ -x .venv/bin/python ] || { uv venv --python /usr/bin/python3 --system-site-packages .venv && uv pip install --python .venv/bin/python -r requirements.txt; }
exec .venv/bin/python -m uvicorn kervin_bt.server:app --host 0.0.0.0 --port "${PORT:-8765}"
