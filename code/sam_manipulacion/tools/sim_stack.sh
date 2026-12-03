#!/bin/bash
# Pila de simulación aislada para correr pruebas EN PARALELO: CoppeliaSim sin interfaz + sam_bridge +
# robot_state_publisher + move_group + detector, todos con su propio ROS_DOMAIN_ID y su puerto ZMQ.
#
#   tools/sim_stack.sh up   <n> <escena.ttt> [args del detector]   # n = 1, 2, …: puerto 23000+10n, dominio 40+n
#   tools/sim_stack.sh down <n>
#   tools/sim_stack.sh env  <n>       # imprime las variables para correr un cliente en esa pila
#
#   eval "$(tools/sim_stack.sh env 1)"; python3 tools/pick_check.py --port $SAM_PORT --lugar mesa_sala ...
#
# Registros en /tmp/sam_stack_<n>/. Con 32 núcleos y una simulación que ocupa ~1 núcleo, varias pilas corren a la vez
# sin frenarse entre sí. La pila de la escena con interfaz (puerto 23000, dominio por defecto) no se toca.
set -u
CMD=$1; N=$2
PORT=$((23000 + 10 * N)); DOM=$((40 + N)); LOG=/tmp/sam_stack_$N
COPPELIA=${COPPELIASIM_ROOT:-/opt/CoppeliaSim}

if [ "$CMD" = env ]; then
    echo "export ROS_DOMAIN_ID=$DOM SAM_PORT=$PORT"
    exit 0
fi

if [ "$CMD" = down ]; then
    for f in "$LOG"/*.pid; do
        [ -f "$f" ] || continue
        pid=$(cat "$f")
        pkill -INT -P "$pid" 2>/dev/null; kill -INT "$pid" 2>/dev/null
    done
    sleep 4
    for f in "$LOG"/*.pid; do
        [ -f "$f" ] || continue
        pid=$(cat "$f"); pkill -9 -P "$pid" 2>/dev/null; kill -9 "$pid" 2>/dev/null; rm -f "$f"
    done
    pkill -9 -f "coppeliaSim -h -GzmqRemoteApi.rpcPort=$PORT " 2>/dev/null
    echo "pila $N detenida"
    exit 0
fi

SCENE=$(readlink -f "$3"); shift 3
mkdir -p "$LOG"
set +u                                   # los setup.bash de ROS usan variables sin definir
source /opt/ros/jazzy/setup.bash
source "${ROS_WS:-$HOME/pepper_ws}/install/setup.bash"
export ROS_DOMAIN_ID=$DOM

# 1. CoppeliaSim sin interfaz (stdin abierto: con -h y stdin cerrado termina enseguida)
(cd "$COPPELIA" && sleep infinity | ./coppeliaSim.sh -h -GzmqRemoteApi.rpcPort=$PORT \
    -GzmqRemoteApi.cntPort=$((PORT + 1)) -GwsRemoteApi.port=$((PORT + 5)) -f "$SCENE" > "$LOG/coppelia.log" 2>&1 &
 echo $! > "$LOG/coppelia.pid")
ok=0
for i in $(seq 90); do
    timeout 5 python3 -c "
from coppeliasim_zmqremoteapi_client import RemoteAPIClient as C; C(port=$PORT).require('sim').getSimulationState()" \
        2>/dev/null && { ok=1; break; }
    sleep 2
done
[ $ok = 1 ] || { echo "CoppeliaSim no responde en $PORT"; exit 1; }

# 2. puente (sólo la cámara de la cabeza, a 5 Hz) y robot_state_publisher
nohup ros2 launch sam_manipulacion bridge.launch.py casa:=true port:=$PORT camaras:=depth_cerca:5 \
    > "$LOG/bridge.log" 2>&1 & echo $! > "$LOG/bridge.pid"
for i in $(seq 60); do grep -q "lectura/escritura en lote" "$LOG/bridge.log" && break; sleep 1; done
# 3. move_group
nohup ros2 launch sam_manipulacion move_group.launch.py > "$LOG/move_group.log" 2>&1 & echo $! > "$LOG/move_group.pid"
for i in $(seq 60); do grep -q "start planning" "$LOG/move_group.log" && break; sleep 1; done
# 4. detector
nohup ros2 run sam_manipulacion detector --ros-args -p use_sim_time:=true "$@" > "$LOG/detector.log" 2>&1 &
echo $! > "$LOG/detector.pid"
sleep 4
echo "pila $N lista: puerto $PORT, ROS_DOMAIN_ID $DOM, $(grep -o 'lectura/escritura en lote: [a-z]*' "$LOG/bridge.log")"
