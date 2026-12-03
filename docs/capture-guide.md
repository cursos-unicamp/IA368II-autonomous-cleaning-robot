# Capture guide — pending figures

Checklist for completing the figures of the [image roteiro](image-roteiro.md). Each pending figure already has a placeholder in `images/`; **overwrite it with the same file name** so the roteiro picks it up without edits.

Where a figure lists reference images, start from them: two are drafts generated from the recorded data (16 and 31) and can be used directly once reviewed; the Pepper-phase images are style references only.

## General rules

- PNG, 16:9 when possible, at least 1280 × 720. Crop out desktop bars, terminals with personal paths and anything not relevant.
- Screenshots must come from a real run of the current `coppelia` branch. Do not edit what the screen shows; arrows and labels on top are fine.
- If a screenshot shows the in-browser demo or a test scene instead of the full system, say so in the slide.
- Diagrams: one idea per figure, few words, same colour for the same component across all diagrams (suggested: simulator grey, ROS 2 / Nav2 blue, perception green, manipulation orange, decision purple).
- Do not include credentials, `.env` contents, API keys, IPs or private data.

## Bringing the system up (reference)

Commands as documented in the working repository (`CLAUDE.md`, “Cómo retomar”):

```bash
~/CoppeliaSim/coppeliaSim.sh -GzmqRemoteApi.rpcPort=23010 sam_coppelia/scenes/scene_house_sam.ttt   # press Play
ros2 launch sam_coppelia house.launch.py port:=23010 voice:=false
python3 sam_coppelia/tools/sam_bridge.py 8080 &        # app bridge
# Navigation only: ros2 launch sam_coppelia nav.launch.py
# Groot2: Monitor → localhost:1670 → Connect → double-click “Pedido”
# Kervin panel: cd Kervin-Backend && ./run.sh  (http://localhost:8765)  ·  demo: https://sam-ia368.vercel.app/panel/?autoplay
```

## Checklist

| # | File | Type | Done |
|---|---|---|---|
| 01 | `images/00-introduction/01-sam-in-the-house.png` | 📸 Captured (2026-12-03) | ☑ |
| 02 | `images/00-introduction/02-who-does-what.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 04 | `images/01-from-pepper-to-sam/04-naming-v8-to-v9.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 06 | `images/01-from-pepper-to-sam/06-pepper-vs-sam.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 07 | `images/01-from-pepper-to-sam/07-sam-urdf-pipeline.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 08 | `images/01-from-pepper-to-sam/08-same-interface-as-pepper.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 09 | `images/02-simulation/09-velocity-command.png` | 🛠 Diagram pending | ☐ |
| 10 | `images/02-simulation/10-odometry-vs-ground-truth.png` | 🛠 Diagram pending | ☐ |
| 11 | `images/02-simulation/11-tf-frames.png` | 📸 Captured (2026-12-03) | ☑ |
| 12 | `images/03-navigation/12-slam-map-vs-house.png` | 📸 Capture pending | ☐ |
| 13 | `images/03-navigation/13-amcl-particles.png` | 📸 Captured (2026-12-03) | ☑ |
| 14 | `images/03-navigation/14-costmaps.png` | 📸 Captured (2026-12-03) | ☑ |
| 15 | `images/03-navigation/15-navfn-and-mppi.png` | 📸 Captured (2026-12-03) | ☑ |
| 16 | `images/03-navigation/16-go-to-the-kitchen.png` | 📸 Captured (2026-12-03) | ☑ |
| 21 | `images/04-perception/21-height-histogram.png` | 🛠 Diagram pending | ☐ |
| 23 | `images/05-manipulation/23-kinematics-and-tcp.png` | 📸 Captured and labelled (2026-12-03) | ☑ |
| 24 | `images/05-manipulation/24-demonstrations-to-gmm.gif` | 🟡 GIF of the GMM grasp (2026-12-03); teleoperation capture pending | ☐ |
| 31 | `images/06-behavior-app-monitor/31-success-is-not-everything.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 32 | `images/06-behavior-app-monitor/32-app-camera-and-control.png` | 📸 Captured (2026-12-03) | ☑ |
| 33 | `images/06-behavior-app-monitor/33-app-chat-gemini.png` | 📸 Captured (2026-12-03) | ☑ |
| 34 | `images/06-behavior-app-monitor/34-app-visitor.png` | 📸 Captured (2026-12-03) | ☑ |
| 36 | `images/06-behavior-app-monitor/36-groot2-final-success.png` | 📸 Captured (2026-12-03) | ☑ |
| 37 | `images/06-behavior-app-monitor/37-kervin-library-and-request.png` | 📸 Captured, in-browser demo (2026-12-03) | ☑ |
| 38 | `images/06-behavior-app-monitor/38-kervin-summary.png` | 📸 Captured, in-browser demo (2026-12-03) | ☑ |
| 39 | `images/07-integration-and-closing/39-bring-me-the-banana-chain.png` | 🛠 Diagram (2026-12-03) | ☑ |
| 43 | `images/07-integration-and-closing/43-still-open.png` | 🛠 Diagram pending | ☐ |
| 44 | `images/07-integration-and-closing/44-three-levels-of-evidence.png` | 🛠 Diagram (2026-12-03) | ☑ |

<a id="01"></a>

### 01 · SAM in the CoppeliaSim house — 📸 Capture pending

- **File:** `images/00-introduction/01-sam-in-the-house.png`
- **What it must show:** CoppeliaSim with GUI, perspective view of the whole house with SAM visible near the centre. Optional second shot closer to SAM.
- **Message it supports:** SAM is the lab robot: Pepper's upper body with two Amazing Hands on a two-wheel base, inside the professor's house scene.
- **Numbers to include:** Wheel radius 0.0975 m, wheel separation 0.331 m · laser 240°, 0.05–5 m
- **Where to get it:** sam_coppelia/scenes/scene_house_sam.ttt
- **Reference images (start from these):**
    - [`01-ref-house-detail-bedroom.png`](../images/00-introduction/references/01-ref-house-detail-bedroom.png) — Detail of the house scene (bedroom, person lying on the bed). Shows the scene's look; the cover still needs SAM in a wide shot.

<a id="02"></a>

### 02 · Who does what — ✅ Done

- **File:** `images/00-introduction/02-who-does-what.png`
- **What it must show:** Start from a screenshot of https://sam-ia368.vercel.app and simplify it to about 6 boxes.
- **Message it supports:** CoppeliaSim simulates; ROS 2 carries the messages; Nav2 navigates; perception interprets the sensors; MoveIt and our own actions move the arms; behavior trees order the steps; Gemini interprets what the person asks.
- **Where to get it:** docs/arquitectura_sam.html (published at https://sam-ia368.vercel.app)

<a id="04"></a>

### 04 · Porting principle: keep the names — ✅ Done

- **File:** `images/01-from-pepper-to-sam/04-naming-v8-to-v9.png`
- **What it must show:** 6–8 row table: V8 name | ROS 1 type | ROS 2 equivalent.
- **Message it supports:** We kept the V8 naming: /pepper namespace, same topics, controllers and frames. Anyone who knows V8 recognises the V9 `ros2 topic list`.
- **Where to get it:** Pepper-in-ROS2-Jazzy-and-Ubuntu-24 · README.md, section “Nomenclatura: V8 (ROS 1) → V9 (ROS 2)”
- **Reference images (start from these):**
    - [`04-ref-pepper-controllers-rqt.png`](../images/01-from-pepper-to-sam/references/04-ref-pepper-controllers-rqt.png) — Pepper V9 controllers in rqt: the V8 names (/pepper/*_controller) kept in ROS 2.

<a id="06"></a>

### 06 · What SAM is, compared with Pepper — ✅ Done

- **File:** `images/01-from-pepper-to-sam/06-pepper-vs-sam.png`
- **What it must show:** Two images with arrows labelled “kept” / “changed”. For SAM, a front view in CoppeliaSim on a neutral background.
- **Message it supports:** SAM keeps Pepper's torso, head and arms, but changes the hands (Amazing Hand) and the base (differential instead of holonomic).
- **Where to get it:** Pepper: docs/img/fase1_rviz2.png · SAM: CoppeliaSim screenshot
- **Reference images (start from these):**
    - [`06-ref-sam-full-body.png`](../images/01-from-pepper-to-sam/references/06-ref-sam-full-body.png) — SAM full body (torso, Amazing Hands, differential base) in the bed test bench. Usable as the SAM half of the comparison.

<a id="07"></a>

### 07 · How we interpreted the model: the scene is the source of truth — ✅ Done

- **File:** `images/01-from-pepper-to-sam/07-sam-urdf-pipeline.png`
- **What it must show:** Four-box flow with the script names and a note: “Pepper URDF unchanged”.
- **Message it supports:** SAM's URDF is generated from Pepper's URDF, left untouched, with the joints measured in the CoppeliaSim scene, SAM's base and the Amazing Hands.
- **Where to get it:** sam_manipulacion/README.md (“Bitácora técnica → Qué hay”); tools/export_scene.py, make_urdf.py, check_fk.py, make_srdf.py

<a id="08"></a>

### 08 · Same interface, different robot — ✅ Done

- **File:** `images/01-from-pepper-to-sam/08-same-interface-as-pepper.png`
- **What it must show:** Two columns: “Pepper name” → “what exists on SAM”. Highlight in green what was reused without changes.
- **Message it supports:** SAM answers to Pepper's names: the bridge serves /pepper/RightArm_controller/follow_joint_trajectory and publishes /pepper/joint_states. That is why visitors, cleaning and the app could be reused.
- **Where to get it:** sam_manipulacion/README.md (“Puente”); sam_coppelia/tools/sam_bridge.py

<a id="09"></a>

### 09 · A velocity command reaches the wheels — 🛠 Diagram pending

- **File:** `images/02-simulation/09-velocity-command.png`
- **What it must show:** Vertical flow: program → /sam/cmd_vel → sam_ros2.lua → motors → physics; and back: odom, groundtruth, scan, /clock.
- **Message it supports:** We ask for a velocity, not a distance: /sam/cmd_vel → sam_ros2.lua → each wheel's speed. If 0.5 simulated seconds pass without a new command, the robot stops.
- **Numbers to include:** Example: 0.2 m/s → 2.05 rad/s on each wheel
- **Where to get it:** sam_coppelia/coppelia/sam_ros2.lua; sam_coppelia/sam_coppelia/clock_relay.py

<a id="10"></a>

### 10 · Odometry is not the true position — 🛠 Diagram pending

- **File:** `images/02-simulation/10-odometry-vs-ground-truth.png`
- **What it must show:** Two overlaid arrows or bars (true vs odometry) for the turn.
- **Message it supports:** Odometry integrates wheel rotation and accumulates error: in a test turn the robot rotated 156.5° but odometry reported 163.2°.
- **Numbers to include:** Straight 0.3 m/s × 5 s: true 1.543 m, odometry 1.545 m · Turn 0.6 rad/s × 5 s: true 156.5°, odometry 163.2°
- **Where to get it:** sam_coppelia/README.md, “Probado (2026-11-24)”

<a id="11"></a>

### 11 · Relative to what: frames and TF — ✅ Done

- **File:** `images/02-simulation/11-tf-frames.png`
- **What it must show:** RViz2 with TF enabled and frame names visible, large axes. Optional: `ros2 run tf2_tools view_frames` and crop the tree.
- **Message it supports:** Every measurement says which frame it was taken in. TF chains map → odom → base_footprint → laser.
- **Where to get it:** RViz2 with the TF display
- **Reference images (start from these):**
    - [`11-ref-pepper-rviz-sensors.png`](../images/02-simulation/references/11-ref-pepper-rviz-sensors.png) — Style reference: Pepper sensors and frames in RViz2. The SAM capture should look similar.

<a id="12"></a>

### 12 · Mapping the house with SLAM — 📸 Capture pending

- **File:** `images/03-navigation/12-slam-map-vs-house.png`
- **What it must show:** The SLAM Toolbox map of the house next to (or over) the real walls of the scene, with the trajectory of the mapping run. The previous overlay was withdrawn; a clearer image is being chosen.
- **Message it supports:** SLAM Toolbox built the map while estimating the trajectory: 0.053 m position error, versus 1.673 m with odometry alone.
- **Numbers to include:** ATE RMSE 0.053 m with SLAM vs 1.673 m odometry · re-check on 2026-11-25: 0.050 m
- **Where to get it:** results/coppelia/slam/vacia_r1/; sam_coppelia/maps/house.pgm

<a id="13"></a>

### 13 · Localising in the map: AMCL — ✅ Done

- **File:** `images/03-navigation/13-amcl-particles.png`
- **What it must show:** RViz2 with ParticleCloud visible. Ideally two shots: particles spread at start and concentrated after moving.
- **Message it supports:** AMCL keeps many position hypotheses (particles) and keeps the ones that best explain what the laser sees.
- **Numbers to include:** AMCL 0.077 m RMS over a 22.8 min cleaning run
- **Where to get it:** RViz2 (`ros2 launch sam_coppelia nav.launch.py`)

<a id="14"></a>

### 14 · Where to pass: costmaps — ✅ Done

- **File:** `images/03-navigation/14-costmaps.png`
- **What it must show:** RViz2 with both costmaps and the robot footprint; better if a person shows up in the local costmap.
- **Message it supports:** The global costmap helps plan the path; the local one, a 3 × 3 m window that moves with the robot, helps choose the next motion.
- **Numbers to include:** Inflation 0.55 m (global) / 0.4 m (local) · local window 3 × 3 m
- **Where to get it:** RViz2: /global_costmap/costmap and /local_costmap/costmap

<a id="15"></a>

### 15 · Planning and control: NavFn + MPPI — ✅ Done

- **File:** `images/03-navigation/15-navfn-and-mppi.png`
- **What it must show:** Screenshot during a “go to the kitchen”: green path plus the fan of MPPI trajectories in front of the robot.
- **Message it supports:** NavFn draws the path (Dijkstra, not A*). MPPI tries 2,000 candidate trajectories at 20 Hz and picks the velocity to apply now.
- **Numbers to include:** batch_size 2000 · time_steps 56 · model_dt 0.05 · 20 Hz
- **Where to get it:** RViz2 with /plan and the MPPI trajectories (`visualize: true` in nav2_sam.yaml)
- **Reference images (start from these):**
    - [`15-ref-pepper-nav2-rviz.png`](../images/03-navigation/references/15-ref-pepper-nav2-rviz.png) — Style reference for figures 13–15: Pepper with Nav2 in RViz2 (AMCL particles, costmap inflation, path, Nav2 panel). Same panels to capture for SAM.

<a id="16"></a>

### 16 · “Go to the kitchen” — ✅ Done

- **File:** `images/03-navigation/16-go-to-the-kitchen.png`
- **What it must show:** RViz2 with the map and the 10 places marked (or the map with labels drawn on top) plus the results table.
- **Message it supports:** place_navigator turns the name into a pose from places.yaml and sends it to Nav2. SAM reached 9 of 10 places with a mean error of 0.20 m.
- **Numbers to include:** 9/10 and 10/10 in two runs · mean error 0.201 m, 4.2° · the dining room is the one that fails
- **Where to get it:** results/coppelia/nav/lugares_r2/summary.md; sam_coppelia/config/places.yaml
- **Reference images (start from these):**
    - [`16-ref-house-map-places-draft.png`](../images/03-navigation/references/16-ref-house-map-places-draft.png) — Draft generated from sam_coppelia/maps/house.pgm and config/places.yaml: the saved map with the 10 named places and SAM's heading at each. Can be used as is or polished.
    - [`16-ref-museum-places-style.jpg`](../images/03-navigation/references/16-ref-museum-places-style.jpg) — Style reference only (Pepper museum version, not for publication): how the places map looked in the earlier phase.

<a id="21"></a>

### 21 · Finding the table with a height histogram — 🛠 Diagram pending

- **File:** `images/04-perception/21-height-histogram.png`
- **What it must show:** Histogram of the heights (z) of the depth-camera points, with the peak marked as the support surface. The previous image was withdrawn; a clearer one is being chosen.
- **Message it supports:** The height with the most points is the support surface. The code comment mentions RANSAC, but what runs is this histogram.
- **Where to get it:** results/sam/percepcion/cocina_ambos/

<a id="23"></a>

### 23 · From “the object is here” to arm angles — 🛠 Diagram pending

- **File:** `images/05-manipulation/23-kinematics-and-tcp.png`
- **What it must show:** Screenshot of SAM's arm with the 5 joints labelled and the TCP marked between the fingers.
- **Message it supports:** Inverse kinematics finds the angles that bring the hand's working point (TCP, between the fingers) to the object. A 5-joint arm cannot reach every orientation.
- **Where to get it:** sam_manipulacion/sam_manipulacion/agarre.py
- **Reference images (start from these):**
    - [`23-ref-arm-side-view.png`](../images/05-manipulation/references/23-ref-arm-side-view.png) — Side view of SAM's arm and hand reaching the banana: base image to label the joints and the TCP.
    - [`23-ref-hand-holding-side.png`](../images/05-manipulation/references/23-ref-hand-holding-side.png) — Side view of the hand holding the banana: the TCP lies between the fingertips.

<a id="24"></a>

### 24 · Teaching how to grasp: demonstrations → GMM — 📸 Capture pending

- **File:** `images/05-manipulation/24-demonstrations-to-gmm.png`
- **What it must show:** Screenshot of a teleoperation session (hand plus terminal with the keys) next to a sketch: demonstrations → GMM → sample → IK.
- **Message it supports:** A person drives the hand from the keyboard and records grasps that hold the object; a Gaussian mixture learns where and how to take it.
- **Numbers to include:** Bottle: 11 demonstrations · sofa banana: 10 demonstrations
- **Where to get it:** sam_manipulacion/tools/teleop_demo.py, demo_gmm.py; docs/agarre_aprendido_por_demostracion.md

<a id="31"></a>

### 31 · SUCCESS does not mean everything ended up in the bin — ✅ Done

- **File:** `images/06-behavior-app-monitor/31-success-is-not-everything.png`
- **What it must show:** Log excerpt with “Status.SUCCESS” and the per-object results table, highlighting the failed entry.
- **Message it supports:** The tree can end in SUCCESS with an object marked failed: accepting failures is part of the design. Results must be read per object.
- **Where to get it:** results/sam/bt/mesa_cocina_v*/bt.log and acciones.jsonl
- **Reference images (start from these):**
    - [`31-ref-log-excerpt-draft.png`](../images/06-behavior-app-monitor/references/31-ref-log-excerpt-draft.png) — Draft generated from results/sam/bt/mesa_cocina_v6_detector_1ep/salida.log, episode 1: the banana grasp fails twice and the banana is still seen on the table, yet the tree ends in Status.SUCCESS. Can be used as is or polished.

<a id="32"></a>

### 32 · The app: camera and control — ✅ Done

- **File:** `images/06-behavior-app-monitor/32-app-camera-and-control.png`
- **What it must show:** App on the “Cámara & Control” tab with the YOLO view on a person in the house. On the emulator: `flutter run -d emulator-5554`.
- **Message it supports:** From the phone you see SAM's camera (plain or with YOLO), drive the base with a D-pad and turn the head.
- **Where to get it:** pepper_app/lib/main.dart; sam_coppelia/tools/sam_bridge.py
- **Reference images (start from these):**
    - [`32-ref-app-camera-pepper.jpg`](../images/06-behavior-app-monitor/references/32-ref-app-camera-pepper.jpg) — Layout reference only (Pepper version of the app, not for publication): the Camera & Control tab.
    - [`32-ref-app-yolo-pepper.jpg`](../images/06-behavior-app-monitor/references/32-ref-app-yolo-pepper.jpg) — Layout reference only (Pepper version): the YOLO view.

<a id="33"></a>

### 33 · The app: talking to SAM — ✅ Done

- **File:** `images/06-behavior-app-monitor/33-app-chat-gemini.png`
- **What it must show:** 3–4 message conversation on the “Chat” tab: a place command and the arrival reply.
- **Message it supports:** In the chat, Gemini receives the sentence and the camera image and picks a tool: “go to the kitchen” → go_to_place → Nav2. On arrival SAM replies “Llegué a…”.
- **Where to get it:** pepper_app/bridge/gemini_agent.py
- **Reference images (start from these):**
    - [`33-ref-app-chat-pepper.jpg`](../images/06-behavior-app-monitor/references/33-ref-app-chat-pepper.jpg) — Layout reference only (Pepper version, museum places): the Chat tab. The SAM capture should show house places.

<a id="34"></a>

### 34 · The app: “Hablo como…” and asking for an object — ✅ Done

- **File:** `images/06-behavior-app-monitor/34-app-visitor.png`
- **What it must show:** Visitor tab with the “Hablo como…” selector open and, in a second shot, the conversation with the request.
- **Message it supports:** On the Visitor tab you choose who is calling; SAM finds them, approaches, chats and handles the request: “¿me traes la banana de la cocina?”.
- **Numbers to include:** End to end through the app: 3/3
- **Where to get it:** pepper_app (Visitor tab); sam_coppelia/config/house.yaml (people_static)

<a id="36"></a>

### 36 · Live tree monitor (Groot2): SUCCESS — ✅ Done

- **File:** `images/06-behavior-app-monitor/36-groot2-final-success.png`
- **What it must show:** Groot2 screenshot at the end of a request (all nodes green except YaLoTengo).
- **Message it supports:** At the end the tree is green; “¿Ya tengo la banana?” in FAILURE is correct (it did not have it yet) and “Rendirse” was not used.
- **Where to get it:** Groot2 1.10 → Monitor → localhost:1670 → Connect → double-click “Pedido”
- **Reference images (start from these):**
    - [`36-ref-groot2-test-tree.png`](../images/06-behavior-app-monitor/references/36-ref-groot2-test-tree.png) — Toy tree used to test the Groot2 protocol. Reference for the Groot2 look; not the real fetch tree.

<a id="37"></a>

### 37 · Kervin panel: tree library and current request — ✅ Done

- **File:** `images/06-behavior-app-monitor/37-kervin-library-and-request.png`
- **What it must show:** Panel with `?autoplay` halfway through: library with approved branches and the current request running. State on the slide if it is the in-browser demo.
- **Message it supports:** The panel shows the persistent library (grows with each new task and never repeats branches) and the current request's tree with live states.
- **Numbers to include:** Simulator: 6 requests → 3 new branches, 3 reused, 3 planner calls
- **Where to get it:** Kervin-Frontend (http://localhost:5173 or https://sam-ia368.vercel.app/panel/)

<a id="38"></a>

### 38 · Kervin panel: orchestrator vs planner — ✅ Done

- **File:** `images/06-behavior-app-monitor/38-kervin-summary.png`
- **What it must show:** The orchestrator (Gemini) decides which task to request; the planner builds the tree only if the task is new; the monitor decides whether it is kept.
- **Message it supports:** The orchestrator (Gemini) decides which task to request; the planner builds the tree only if the task is new; the monitor decides whether it is kept.
- **Where to get it:** Kervin-Frontend, Summary tab (`#resumen`)

<a id="39"></a>

### 39 · The full chain: “bring me the banana” — ✅ Done

- **File:** `images/07-integration-and-closing/39-bring-me-the-banana-chain.png`
- **What it must show:** Horizontal flow of modules and, under each arrow, the condition checked before handing over to the next one.
- **Message it supports:** App → Gemini or rules → sam_fetch → Nav2 to the area → fine approach → static base → detector → pickup → transport → delivery or bin.
- **Numbers to include:** Fine approach 0.1–0.4 cm · perception 1–2 mm
- **Where to get it:** sam_coppelia/house_fetch.py, fine_approach.py, fetch_tree.py; results/coppelia/fetch/summary.md

<a id="43"></a>

### 43 · What is still open — 🛠 Diagram pending

- **File:** `images/07-integration-and-closing/43-still-open.png`
- **What it must show:** List of 5–6 items with a status icon.
- **Message it supports:** It works in trials; it still needs more repetitions and the open items closed.
- **Where to get it:** results/coppelia/fetch/*/summary.md; Kervin-Backend/README.md
- **Reference images (start from these):**
    - [`43-ref-bed-raised-on-cubes.png`](../images/07-integration-and-closing/references/43-ref-bed-raised-on-cubes.png) — Lesson learned: the bed was raised 11 cm on cubes, yet the bottle on the bed was withdrawn (the fingers tip it over).

<a id="44"></a>

### 44 · Three levels of evidence — ✅ Done

- **File:** `images/07-integration-and-closing/44-three-levels-of-evidence.png`
- **What it must show:** Three steps or arrows, with one project example under each.
- **Message it supports:** Implemented → worked in a trial → works robustly and can move to the real robot. Each step needs further evidence.
- **Where to get it:** IA368II project study, “Conclusión del estudio”

