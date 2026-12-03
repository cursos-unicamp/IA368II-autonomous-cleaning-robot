#!/bin/bash
# Grabar demostraciones de agarre con la mano derecha (teclado). CoppeliaSim, el puente, move_group y el detector
# tienen que estar corriendo. Uso:   sam_manipulacion/tools/grabar_demos.sh          (graba)
#                                    sam_manipulacion/tools/grabar_demos.sh --practica  (no graba)
set +u
source /opt/ros/jazzy/setup.bash
source "${ROS_WS:-$HOME/pepper_ws}/install/setup.bash"
cd "$(dirname "$0")/../.."
exec python3 -u sam_manipulacion/tools/teleop_demo.py --objeto banana "$@"
