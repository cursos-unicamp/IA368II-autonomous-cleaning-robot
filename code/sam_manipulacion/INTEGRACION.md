# Integración de la manipulación de SAM (rama `coppelia-moveit`)

Guía para levantar la manipulación en otra computadora y unirla con la navegación. Todo lo de manipulación vive en la
rama **`coppelia-moveit`**: contiene la rama `coppelia` completa y la manipulación encima. Esta guía no toca otras
ramas.

## 1. Qué trae la rama

| Pieza | Dónde | Qué hace |
|---|---|---|
| Modelo SAM del profesor | `SAM.ttm` (raíz, 25 MB) | entrada de `export_scene.py` y `build_scene_manip.py` |
| Mallas exportadas | `sam_manipulacion/meshes/` (24 MB) | las usa el URDF (`package://sam_manipulacion/meshes/…`): MoveIt, IK y RViz |
| URDF de SAM con las Amazing Hands | `sam_manipulacion/urdf/sam.urdf` | |
| Escenas de prueba (bancos) | `sam_manipulacion/scenes/banco_{mesa_cocina,mesa_sala,sofa,cama}.ttt` | SAM, el mueble, los objetos y los basureros |
| Puente ROS 2 ↔ CoppeliaSim | `sam_manipulacion/sam_manipulacion/bridge.py`, `launch/bridge.launch.py` | juntas, controladores `/pepper/*_controller`, cámaras, TF |
| MoveIt 2 | `launch/move_group.launch.py` | grupos `right_arm`, `left_arm` |
| Detector de objetos | `sam_manipulacion/sam_manipulacion/detector.py`, `percepcion.py` | `/sam/objetos` (JSON) y mirada de la cabeza |
| Acciones (inglés) | `tools/sam_skills.py` (clase `Sam`) | `goto`, `perceive`, `home`, `pickup`, `drop_in_bin`, `release`, `arm_rest` |
| Árbol de comportamiento | `tools/bt_clean.py` (py_trees) | limpiar la mesa: percibir → agarrar (×3) → basurero |
| Agarres aprendidos (GMM) | `config/grasp_demo_gmm_*.json` | modelos de las demostraciones |
| Poses y rutas | `config/pose_base_*.json`, `config/ruta_inicial_mesa_cocina.json` | posturas enseñadas por Ervin |
| Documentos | `README.md`, `docs/arbol_y_orquestador.md`, `docs/modificaciones_escenario.md` | |

Las casas `scenes/house_*.ttt` **no se suben**: son de antes de las modificaciones del escenario y se regeneran (§5).

Probada el 2026-11-27 desde un clon limpio de la rama con un workspace nuevo: la pila levanta y el árbol termina el
episodio en `SUCCESS` (banana y botella agarradas al primer intento, percepción a 1–4 mm).

## 2. Requisitos

- Ubuntu 24.04, ROS 2 Jazzy, **CoppeliaSim 4.10** con los plugins `simROS2` (para Jazzy) y `simUI`.
- Paquetes del sistema:

```bash
sudo apt install ros-jazzy-moveit ros-jazzy-py-trees ros-jazzy-py-trees-ros \
                 python3-scipy python3-sklearn python3-pil python3-pydot graphviz python3-yaml
pip install --user coppeliasim-zmqremoteapi-client      # versión probada: 2.0.4
```

Versiones con las que funciona: MoveIt 2.12.4, py_trees 2.6.0, scikit-learn 1.9.0, SciPy 1.11.4.

## 3. Workspace

El paquete `pepper_description` viene del repositorio de Kevin (`Pepper-in-ROS2-Jazzy-and-Ubuntu-24`).

```bash
git clone -b coppelia-moveit https://github.com/KevinInoCol/Phd-IA368-Project.git
mkdir -p ~/pepper_ws/src && cd ~/pepper_ws/src
ln -s <ruta>/Pepper-in-ROS2-Jazzy-and-Ubuntu-24 pepper_base       # trae pepper_description
ln -s <ruta>/Phd-IA368-Project/sam_manipulacion sam_manipulacion
cd ~/pepper_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select pepper_description sam_manipulacion
```

`sam_manipulacion` **no** usa `--symlink-install`: cada cambio en `sam_manipulacion/sam_manipulacion/*.py` (puente,
detector, percepción) necesita `colcon build --packages-select sam_manipulacion`. Los scripts de `tools/` se corren
directamente desde el repositorio.

Variables (sólo si las rutas son otras):

```bash
export COPPELIASIM_ROOT=/opt/CoppeliaSim     # por defecto
export ROS_WS=$HOME/pepper_ws                # por defecto
```

## 4. Prueba de humo: la cocina con el árbol

```bash
cd <ruta>/Phd-IA368-Project
sam_manipulacion/tools/levantar_gui.sh sam_manipulacion/scenes/banco_mesa_cocina.ttt
#   → CoppeliaSim con la escena, puente, move_group y detector (registros en /tmp/sam_gui/)
#   → al final imprime: «listo: lectura/escritura en lote: sí, move_group 1, escena …»
#   (no lo pases por `| tail`: los procesos que lanza heredan la salida y el pipe no se cierra)
source /opt/ros/jazzy/setup.bash && source ~/pepper_ws/install/setup.bash
python3 -u sam_manipulacion/tools/bt_clean.py --place mesa_cocina --episodes 1
```

Qué se debe ver (unos 5 min):

```
[goto] place=mesa_cocina, ok=True
[perceive] detector=True, objects=[banana R err 1-4 mm, botella_delgada L err 4 mm]
[pickup] obj=banana, side=R, held=True, rise_mm=60-85 …
[drop_in_bin] obj=banana, side=R, inside=True     (a veces False: ver §7)
[pickup] obj=botella_delgada, side=L, held=True …
[drop_in_bin] obj=botella_delgada, side=L, inside=True
===== episodio 1: Status.SUCCESS; banana: in_bin …, botella_delgada: in_bin …
```

La evidencia queda en `results/sam/bt/mesa_cocina/`: el árbol en imagen, `bt.log` con el estado de cada nodo en
cada tick, `acciones.jsonl` y las fotos. Con `--truth` se percibe con la pose real en vez del detector.

Si algo falla:

| Síntoma | Causa probable |
|---|---|
| `CoppeliaSim no responde en 23000` | CoppeliaSim sin el add-on ZMQ remote API, u otro proceso en el puerto |
| `move_group 0` | falta MoveIt o no se encuentran las mallas (`colcon build` y `source` del workspace) |
| el detector no publica `/sam/objetos` | el puente no publica la cámara `depth_cerca` (ver `/tmp/sam_gui/bridge.log`) |
| `ModuleNotFoundError: py_trees` | falta `ros-jazzy-py-trees` |
| la simulación queda pausada en t = 0,15 s | ya lo resuelve `levantar_gui.sh`; si no, «play» en CoppeliaSim |

## 5. Escenas de la casa

Las escenas con la casa se generan a partir de la escena de Kevin (`sam_coppelia/scenes/scene_house_sam.ttt`, que no
se modifica), aplicando las modificaciones de `docs/modificaciones_escenario.md` (cojín del sofá, cama elevada, SAM
frente al mueble, basureros):

```bash
# CoppeliaSim 4.10 abierto CON interfaz (ZMQ en 23000; --port para otro); genera scenes/house_<lugar>.ttt
python3 sam_manipulacion/tools/build_house_manip.py --lugar mesa_cocina
python3 sam_manipulacion/tools/build_house_manip.py --liviana --lugar sofa     # banco: sólo SAM, el mueble y los objetos
```

Cada escena deja a SAM frente a **un** lugar. **Todavía no existe una casa con los tres lugares a la vez**: es el
primer paso de la integración (§6).

## 6. Puntos de contacto con la navegación

1. **Escena única.** Aplicar las modificaciones a la casa de navegación:
   - cojín de 8 cm en el sofá;
   - cama elevada 11 cm sobre cuatro cubos;
   - silla `/house/diningchair[1]` quitada;
   - un par de basureros por lugar (o decidir otro esquema).

   Valores exactos y fotos en `docs/modificaciones_escenario.md`; el código, en `build_house_manip.py` (`PLACES`,
   `BIN`, `BINS`).
2. **Física.** La manipulación usa Bullet con **400 iteraciones** del solver (con 100 el brazo cede 6–14 mm bajo la
   mano). Verificar que la navegación no cambia con 400.
3. **Base fija al manipular.** En las escenas de manipulación la base de SAM es **estática**
   (`shapeintparam_static = 1`, en `build_house_manip.py`) para que el brazo no la mueva. La navegación necesita la base
   dinámica: hay que cambiarla a estática al llegar al mueble y a dinámica antes de volver a conducir.
4. **`goto(place)`** (`sam_skills.Sam.goto`) hoy sólo comprueba el lugar. Para integrar, debe:
   - enviar un `NavigateToPose` a la pose frente al mueble (`build_house_manip.place_frame(PLACES[lugar], z)` da
     `base_footprint` en el mundo: a `E` del borde, mirando al mueble);
   - devolver `True` al llegar con un error menor que ~2 cm y ~3° (el agarre aprendido depende de esa pose).
5. **Basurero: la base se mueve de forma cinemática.** `drop_in_bin` retrocede 25 cm, gira 104° y avanza 10 cm moviendo
   la base con `setObjectMatrix` (no con las ruedas). Con la odometría y la localización de la navegación corriendo, el
   robot «salta». Opciones:
   - hacer esos tres movimientos con comandos de velocidad reales (`cmd_vel`);
   - o pausar la localización durante el descarte y restaurarla después.
6. **TF.** Con `bridge.launch.py casa:=true`, la TF `odom → base_footprint` la publica `sam_ros2.lua` de Kevin (el
   puente no la publica). Mantener una sola fuente.
7. **Cabeza.** El detector mueve la cabeza (mirada, `/pepper/Head_controller`). Si la navegación usa la cámara de la
   cabeza, acordar quién la controla en cada momento.
8. **Orquestación.** La propuesta de capas (lista cocina → sofá → cama sobre el árbol `clean_table`) está en
   `docs/arbol_y_orquestador.md`.

## 7. Estado y límites conocidos

- Cocina: el árbol limpia la mesa con el detector (todos los episodios `SUCCESS`; 5/6 objetos al basurero en 3
  episodios).
- Sofá: agarre de la banana con la mano derecha (8/10); botella sin demostraciones.
- Cama: banana sin demostraciones; botella retirada (comentada en `build_house_manip.py`; `banco_cama.ttt` es de
  antes y todavía la trae: se quita regenerando el banco).
- La banana a veces cae fuera del basurero (se apoya en la pared al soltarla); el árbol lo registra como
  `dropped_outside` y sigue.
- `held?` y «cayó en el basurero» se miden con la pose real de la simulación (no hay sensor de fuerza en la mano).
