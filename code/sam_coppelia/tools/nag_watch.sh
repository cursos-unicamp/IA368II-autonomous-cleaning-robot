#!/bin/bash
# Cierra solo el aviso "Registration" de CoppeliaSim Edu, que sale cada ~15 min y CONGELA la simulación y
# el remote API hasta pulsar Cancel. Dejarlo corriendo mientras CoppeliaSim esté abierto:
#     sam_coppelia/tools/nag_watch.sh &
# Cancel está en (X+432, Y+384) con las coordenadas absolutas de xwininfo. El xdotool de Ubuntu 24.04 no
# combina --class y --name: se busca por nombre y se filtra por WM_CLASS (el marco de mutter, de clase
# mutter-x11-frames, se llama igual).
# También contesta Yes al aviso modal "Undo / redo" (escena grande), que también lo congela todo; mejor aún
# desactivarlo para siempre: undoRedoEnabled = false en ~/.CoppeliaSim/usrset.txt.
while true; do
  for w in $(xdotool search --name '^Registration$' 2>/dev/null); do
    xprop -id "$w" WM_CLASS 2>/dev/null | grep -q CoppeliaSim || continue
    info=$(xwininfo -id "$w" 2>/dev/null) || continue
    x=$(echo "$info" | awk '/Absolute upper-left X/{print $4}')
    y=$(echo "$info" | awk '/Absolute upper-left Y/{print $4}')
    [ -n "$x" ] && xdotool mousemove $((x + 432)) $((y + 384)) click 1 && echo "$(date +%T) aviso Registration cerrado"
  done
  for w in $(xdotool search --name '^Undo / redo$' 2>/dev/null); do
    xprop -id "$w" WM_CLASS 2>/dev/null | grep -q CoppeliaSim || continue
    info=$(xwininfo -id "$w" 2>/dev/null) || continue
    x=$(echo "$info" | awk '/Absolute upper-left X/{print $4}')
    y=$(echo "$info" | awk '/Absolute upper-left Y/{print $4}')
    # Yes en (X+454, Y+132) (ventana de 500x156)
    [ -n "$x" ] && xdotool mousemove $((x + 454)) $((y + 132)) click 1 && echo "$(date +%T) aviso Undo / redo: Yes"
  done
  sleep 3
done
