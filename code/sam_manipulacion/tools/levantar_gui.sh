#!/bin/bash
# Levanta la pila CON interfaz para la teleoperación: CoppeliaSim (escena banco, nunca la de Kevin) + puente +
# move_group + detector, en el dominio ROS por defecto. Registros en /tmp/sam_gui/.
#   sam_manipulacion/tools/levantar_gui.sh [escena.ttt]
set +u   # (los pgrep van anclados con ^: sin ancla coinciden con la shell que lanzó este script)
R=$(cd "$(dirname "$0")/../.." && pwd)
SCENE=$(readlink -f "${1:-$R/sam_manipulacion/scenes/banco_mesa_cocina.ttt}")
LOG=/tmp/sam_gui; mkdir -p $LOG
source /opt/ros/jazzy/setup.bash
# rutas de esta máquina, configurables (otra computadora: exportar antes de llamar al script)
COPPELIA=${COPPELIASIM_ROOT:-/opt/CoppeliaSim}
ROS_WS=${ROS_WS:-$HOME/pepper_ws}
source "$ROS_WS/install/setup.bash"
unset ROS_DOMAIN_ID
ok() { timeout 4 python3 -c "
from coppeliasim_zmqremoteapi_client import RemoteAPIClient as C; C(port=23000).require('sim').getSimulationState()" 2>/dev/null; }
if ! ok; then
    (cd "$COPPELIA" && nohup ./coppeliaSim.sh -f "$SCENE" > $LOG/coppelia.log 2>&1 &)
    for i in $(seq 60); do ok && break; sleep 2; done
fi
ok || { echo "CoppeliaSim no responde en 23000"; exit 1; }
cd "$R"
pgrep -f "^/usr/bin/python3 .*lib/sam_manipulacion/sam_bridge" >/dev/null || {
    nohup ros2 launch sam_manipulacion bridge.launch.py casa:=true camaras:=depth_cerca:5 > $LOG/bridge.log 2>&1 &
    for i in $(seq 60); do grep -q "lectura/escritura en lote" $LOG/bridge.log && break; sleep 1; done; }
# a veces la simulación queda PAUSADA en t = 0,15 s al arrancar el puente (sin causa encontrada): se reanuda
sleep 2
timeout 10 python3 -c "
from coppeliasim_zmqremoteapi_client import RemoteAPIClient as C
s = C(port=23000).require('sim')
if s.getSimulationState() == s.simulation_paused:
    s.startSimulation(); print('simulación pausada: reanudada')"
pgrep -f "^/opt/ros/jazzy/lib/moveit_ros_move_group/move_group" >/dev/null || {
    nohup ros2 launch sam_manipulacion move_group.launch.py > $LOG/move_group.log 2>&1 &
    for i in $(seq 60); do grep -q "start planning" $LOG/move_group.log && break; sleep 1; done; }
pgrep -f "^/usr/bin/python3 .*lib/sam_manipulacion/detector" >/dev/null || {
    # head_pitch 0,4: el barrido mira hacia abajo (objetos junto al robot, para el árbol); la segunda fila queda en 0
    nohup ros2 run sam_manipulacion detector --ros-args -p use_sim_time:=true -p head_pitch:=0.4 > $LOG/detector.log 2>&1 &
    sleep 5; }
echo "listo: $(grep -ho 'lectura/escritura en lote: [a-z]*' $LOG/bridge.log | tail -1), move_group $(grep -c 'start planning' $LOG/move_group.log), escena $SCENE"
