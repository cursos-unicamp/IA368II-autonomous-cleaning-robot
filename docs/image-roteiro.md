# Image roteiro — explaining SAM, figure by figure

The presentation follows **one task from start to finish**: SAM receives a request, localises itself, navigates, sees the object, grasps it, drops or delivers it, and the result is checked. Before that, Act 1 explains how the Pepper simulation was interpreted and turned into SAM.

Each figure below has:

- **Key message** — the one sentence the presenter says while the image is on screen.
- **Explanation** — the background the presenter should be able to answer questions with.
- **Data** — the numbers to show or quote, taken from the recorded results.
- **Source** — where the image or the data comes from in the working repositories.
- **Status** — ✅ ready · 📸 screenshot pending · 🛠 diagram pending. Pending figures have a placeholder image with the final file name; replace it without renaming. Instructions for each one are in the [capture guide](capture-guide.md).

Some figures also list **reference images** (in `images/<act>/references/`): drafts generated from the recorded data, alternative photos, and style references from the earlier Pepper phase. References marked “not for publication” are only there to show the expected layout.

**Progress:** 38 ready · 24 partly ready (teleoperation capture pending) · 09, 10, 12, 21 and 43 pending · 44 figures in total.

> **Results are from simulation (CoppeliaSim)** and from a small number of runs unless stated otherwise. Several checks (object lifted, object in the bin, AMCL re-localisation) use the simulator's ground truth.

## Contents

- [Act 0 · Introduction](#act-0--introduction)
- [Act 1 · From Pepper to SAM](#act-1--from-pepper-to-sam)
- [Act 2 · Simulation and basic motion](#act-2--simulation-and-basic-motion)
- [Act 3 · Navigation](#act-3--navigation)
- [Act 4 · Object perception](#act-4--object-perception)
- [Act 5 · Manipulation and learned grasping](#act-5--manipulation-and-learned-grasping)
- [Act 6 · Behavior trees, app and tree monitor](#act-6--behavior-trees-app-and-tree-monitor)
- [Act 7 · Integration and closing](#act-7--integration-and-closing)

## Act 0 · Introduction

### 01 · SAM in the CoppeliaSim house

![SAM in the CoppeliaSim house](../images/00-introduction/01-sam-in-the-house.png)

**Key message.** SAM is the lab robot: Pepper's upper body with two Amazing Hands on a two-wheel base, inside the professor's house scene.

**Explanation.** Introduce the robot and the scenario. SAM has a head (HeadYaw/HeadPitch), hip and knee, two 5-joint arms, two 12-joint Amazing Hands, a differential-drive base and a fastHokuyo laser (240°, 5 m). The house has a kitchen, living room, dining room, bedroom, bathroom and people.

**Data.** Wheel radius 0.0975 m, wheel separation 0.331 m · laser 240°, 0.05–5 m

**Source.** sam_coppelia/scenes/scene_house_sam.ttt, rendered from the running simulation (`coppelia` branch, commit 56f81f7, 2026-12-03) with a temporary 1920 × 1080 vision sensor. SAM is standing next to the dining table, where Nav2 took it with a "go to the dining room" order (/pepper/go_to). The roof was hidden only for the render; nothing was saved to the scene.

**Second shot.** [`01-sam-in-the-house-close.png`](../images/00-introduction/01-sam-in-the-house-close.png) — SAM standing next to the bed, with the person lying on it; Nav2 took it to the bedroom with a "go to the bedroom" order (same run).

**Status.** ✅ Ready

**Reference images.**

  - [`01-ref-house-detail-bedroom.png`](../images/00-introduction/references/01-ref-house-detail-bedroom.png) — Detail of the house scene (bedroom, person lying on the bed). Shows the scene's look; the cover still needs SAM in a wide shot.

---

### 02 · Who does what

![Who does what](../images/00-introduction/02-who-does-what.png)

**Key message.** CoppeliaSim simulates; ROS 2 carries the messages; Nav2 navigates; perception interprets the sensors; MoveIt and our own actions move the arms; behavior trees order the steps; Gemini interprets what the person asks.

**Explanation.** Component map before going into detail. Separate the simulator (physics, motors, sensors), the middleware (ROS 2 topics, services, actions), the algorithms (Nav2, perception, manipulation) and the decision layer (tree + orchestrator). Packages: sam_coppelia (base, navigation, visitors, cleaning, fetching), sam_manipulacion (bridge, detector, grasping, clean_table), pepper_app (app + HTTP bridge + Gemini agent), Kervin (tree panel).

**Source.** docs/arquitectura_sam.html (published at https://sam-ia368.vercel.app)

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

---

## Act 1 · From Pepper to SAM

### 03 · Starting point: Pepper ported to ROS 2

![Starting point: Pepper ported to ROS 2](../images/01-from-pepper-to-sam/03-pepper-in-ros2.png)

**Key message.** We first moved the Pepper simulation of Tutorial V8 (ROS 1 + Gazebo Classic) to ROS 2 Jazzy + Gazebo Harmonic: the “Tutorial V9”.

**Explanation.** The Pepper-in-ROS2-Jazzy-and-Ubuntu-24 repository rebuilds, phase by phase, what V8 had: the model in RViz2, joints, base and odometry, sensors, worlds, SLAM (slam_toolbox instead of gmapping), Nav2 (instead of amcl + move_base), YOLO (yolo_ros instead of darknet_ros) and MoveIt 2.

**Data.** Phases 0–9 completed on 2026-09-24 (museum worlds were left pending in that repository)

**Source.** Pepper-in-ROS2-Jazzy-and-Ubuntu-24 · docs/img/fase1_rviz2.png

**Status.** ✅ Ready

---

### 04 · Porting principle: keep the names

![Porting principle: keep the names](../images/01-from-pepper-to-sam/04-naming-v8-to-v9.png)

**Key message.** We kept the V8 naming: /pepper namespace, same topics, controllers and frames. Anyone who knows V8 recognises the V9 `ros2 topic list`.

**Explanation.** V8 → V9 table: joint_state_controller → JointStateBroadcaster (same name), *_controller → JointTrajectoryController, gazebo_ros_control → gz_ros2_control, gmapping → slam_toolbox, amcl + move_base → Nav2, darknet_ros → yolo_ros. This decision is what later lets us reuse code on SAM.

**Source.** Pepper-in-ROS2-Jazzy-and-Ubuntu-24 · README.md, section “Nomenclatura: V8 (ROS 1) → V9 (ROS 2)”

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

**Reference images.**

  - [`04-ref-pepper-controllers-rqt.png`](../images/01-from-pepper-to-sam/references/04-ref-pepper-controllers-rqt.png) — Pepper V9 controllers in rqt: the V8 names (/pepper/*_controller) kept in ROS 2.

---

### 05 · The manipulation baseline: Pepper with MoveIt 2

![The manipulation baseline: Pepper with MoveIt 2](../images/01-from-pepper-to-sam/05-pepper-moveit.png)

**Key message.** With Pepper we already had planning groups, an SRDF and MoveIt working: that is the starting point for SAM's arms.

**Explanation.** pepper_moveit_config defines the groups (left_arm, right_arm, …), joint limits and the SRDF with the pairs that never collide. SAM's SRDF starts from it.

**Source.** Pepper-in-ROS2-Jazzy-and-Ubuntu-24 · docs/img/fase9_moveit.png

**Status.** ✅ Ready

---

### 06 · What SAM is, compared with Pepper

![What SAM is, compared with Pepper](../images/01-from-pepper-to-sam/06-pepper-vs-sam.png)

**Key message.** SAM keeps Pepper's torso, head and arms, but changes the hands (Amazing Hand) and the base (differential instead of holonomic).

**Explanation.** Side-by-side comparison: what stays (head–torso–arm chain, joint names) and what changes (12-joint hands, two-wheel base, fastHokuyo laser in the base, RGB-D cameras added on the head and wrists for manipulation).

**Source.** Pepper: docs/img/fase1_rviz2.png · SAM: CoppeliaSim screenshot

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

**Reference images.**

  - [`06-ref-sam-full-body.png`](../images/01-from-pepper-to-sam/references/06-ref-sam-full-body.png) — SAM full body (torso, Amazing Hands, differential base) in the bed test bench. Usable as the SAM half of the comparison.

---

### 07 · How we interpreted the model: the scene is the source of truth

![How we interpreted the model: the scene is the source of truth](../images/01-from-pepper-to-sam/07-sam-urdf-pipeline.png)

**Key message.** SAM's URDF is generated from Pepper's URDF, left untouched, with the joints measured in the CoppeliaSim scene, SAM's base and the Amazing Hands.

**Explanation.** Pipeline: export_scene.py (reads joints and meshes from the scene) → make_urdf.py (Pepper URDF + scene joints − Pepper hand and wheels + SAM base + Amazing Hands) → check_fk.py (compares the URDF forward kinematics with the scene in random postures) → make_srdf.py (SAM SRDF from Pepper's + always-colliding pairs).

**Source.** sam_manipulacion/README.md (“Bitácora técnica → Qué hay”); tools/export_scene.py, make_urdf.py, check_fk.py, make_srdf.py

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

---

### 08 · Same interface, different robot

![Same interface, different robot](../images/01-from-pepper-to-sam/08-same-interface-as-pepper.png)

**Key message.** SAM answers to Pepper's names: the bridge serves /pepper/RightArm_controller/follow_joint_trajectory and publishes /pepper/joint_states. That is why visitors, cleaning and the app could be reused.

**Explanation.** Two bridges do the translation. sam_bridge (manipulation): CoppeliaSim in stepped mode ↔ FollowJointTrajectory actions with the Gazebo names. The app's sam_bridge.py wraps pepper_bridge.py and remaps /pepper/cmd_vel → /sam/cmd_vel, the camera to /sam/camera/image_raw and the head to /pepper/head/yaw|pitch (Float32). /pepper/go_to, /pepper/visitor_* and /pepper/say work unchanged.

**Source.** sam_manipulacion/README.md (“Puente”); sam_coppelia/tools/sam_bridge.py

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

---

## Act 2 · Simulation and basic motion

### 09 · A velocity command reaches the wheels

![A velocity command reaches the wheels](../images/02-simulation/09-velocity-command.png)

**Key message.** We ask for a velocity, not a distance: /sam/cmd_vel → sam_ros2.lua → each wheel's speed. If 0.5 simulated seconds pass without a new command, the robot stops.

**Explanation.** geometry_msgs/Twist with linear.x (forward, m/s) and angular.z (turn, rad/s). The CoppeliaSim script keeps the last command and on every step computes ωL = (v − w·L/2)/r and ωR = (v + w·L/2)/r. It publishes back /sam/odom (wheels), /sam/odom_groundtruth (true pose, evaluation only) and /sam/scan (laser). clock_relay republishes /clock from the /sam/odom timestamp.

**Data.** Example: 0.2 m/s → 2.05 rad/s on each wheel

**Source.** sam_coppelia/coppelia/sam_ros2.lua; sam_coppelia/sam_coppelia/clock_relay.py

**Status.** 🛠 Diagram pending — see the [capture guide](capture-guide.md#09).

---

### 10 · Odometry is not the true position

![Odometry is not the true position](../images/02-simulation/10-odometry-vs-ground-truth.png)

**Key message.** Odometry integrates wheel rotation and accumulates error: in a test turn the robot rotated 156.5° but odometry reported 163.2°.

**Explanation.** The wheels slip, as on a real robot. Odometry alone is not enough; it must be corrected with the laser and a map (SLAM, AMCL).

**Data.** Straight 0.3 m/s × 5 s: true 1.543 m, odometry 1.545 m · Turn 0.6 rad/s × 5 s: true 156.5°, odometry 163.2°

**Source.** sam_coppelia/README.md, “Probado (2026-11-24)”

**Status.** 🛠 Diagram pending — see the [capture guide](capture-guide.md#10).

---

### 11 · Relative to what: frames and TF

![Relative to what: frames and TF](../images/02-simulation/11-tf-frames.png)

**Key message.** Every measurement says which frame it was taken in. TF chains map → odom → base_footprint → laser.

**Explanation.** map → odom is published by AMCL (or SLAM Toolbox while mapping); odom → base_footprint and base_footprint → laser by sam_ros2.lua. base_footprint is the midpoint of the wheel axle on the floor: +x forward, +y left, +z up.

**Source.** RViz2 with the TF display

**Status.** ✅ Ready — live capture: CoppeliaSim + `nav.launch.py` + RViz2, branch `coppelia` (2026-12-03).

**Reference images.**

  - [`11-ref-pepper-rviz-sensors.png`](../images/02-simulation/references/11-ref-pepper-rviz-sensors.png) — Style reference: Pepper sensors and frames in RViz2. The SAM capture should look similar.

---

## Act 3 · Navigation

### 12 · Mapping the house with SLAM

![Mapping the house with SLAM](../images/03-navigation/12-slam-map-vs-house.png)

**Key message.** SLAM Toolbox built the map while estimating the trajectory: 0.053 m position error, versus 1.673 m with odometry alone.

**Explanation.** Red = real walls of the scene; black = estimated map; blue = trajectory. SLAM combines wheel motion with the laser (scan matching, pose graph, loop closure). The saved map (.pgm + .yaml) was aligned with CoppeliaSim coordinates (map_to_world.py).

**Data.** ATE RMSE 0.053 m with SLAM vs 1.673 m odometry · re-check on 2026-11-25: 0.050 m

**Source.** results/coppelia/slam/vacia_r1/overlay.png

**Status.** 📸 Capture pending — see the [capture guide](capture-guide.md#12).

---

### 13 · Localising in the map: AMCL

![Localising in the map: AMCL](../images/03-navigation/13-amcl-particles.png)

**Key message.** AMCL keeps many position hypotheses (particles) and keeps the ones that best explain what the laser sees.

**Explanation.** Predict with odometry, compare with the laser, weight and resample. It corrects map → odom; it does not rewrite odometry. It starts from a known initial pose (nav2_sam.yaml). During the house cleaning run its error was 0.077 m RMS.

**Data.** AMCL 0.077 m RMS over a 22.8 min cleaning run

**Source.** RViz2 (`ros2 launch sam_coppelia nav.launch.py`)

**Status.** ✅ Ready — live capture: CoppeliaSim + `nav.launch.py` + RViz2, branch `coppelia` (2026-12-03).

---

### 14 · Where to pass: costmaps

![Where to pass: costmaps](../images/03-navigation/14-costmaps.png)

**Key message.** The global costmap helps plan the path; the local one, a 3 × 3 m window that moves with the robot, helps choose the next motion.

**Explanation.** Layers: static (saved map), obstacles/voxels (current laser, marking and clearing) and inflation (0.55 m global, 0.4 m local). SAM's footprint is a polygon, not a point. A person appears as an obstacle without changing the saved map.

**Data.** Inflation 0.55 m (global) / 0.4 m (local) · local window 3 × 3 m

**Source.** RViz2: /global_costmap/costmap and /local_costmap/costmap

**Status.** ✅ Ready — live capture: CoppeliaSim + `nav.launch.py` + RViz2, branch `coppelia` (2026-12-03).

---

### 15 · Planning and control: NavFn + MPPI

![Planning and control: NavFn + MPPI](../images/03-navigation/15-navfn-and-mppi.png)

**Key message.** NavFn draws the path (Dijkstra, not A*). MPPI tries 2,000 candidate trajectories at 20 Hz and picks the velocity to apply now.

**Explanation.** The global path runs from start to goal over the global costmap. MPPI rolls out 2.8 s ahead (56 steps × 0.05 s), scores obstacles, path tracking and goal, and recomputes every cycle. Then: velocity smoother → collision monitor → /sam/cmd_vel.

**Data.** batch_size 2000 · time_steps 56 · model_dt 0.05 · 20 Hz

**Source.** RViz2 with /plan and the MPPI trajectories (`visualize: true` in nav2_sam.yaml)

**Status.** ✅ Ready — live capture: CoppeliaSim + `nav.launch.py` + RViz2, branch `coppelia` (2026-12-03).

**Reference images.**

  - [`15-ref-pepper-nav2-rviz.png`](../images/03-navigation/references/15-ref-pepper-nav2-rviz.png) — Style reference for figures 13–15: Pepper with Nav2 in RViz2 (AMCL particles, costmap inflation, path, Nav2 panel). Same panels to capture for SAM.

---

### 16 · “Go to the kitchen”

![“Go to the kitchen”](../images/03-navigation/16-go-to-the-kitchen.png)

**Key message.** place_navigator turns the name into a pose from places.yaml and sends it to Nav2. SAM reached 9 of 10 places with a mean error of 0.20 m.

**Explanation.** NavigateToPose action: accepted is not arrived. Arrived = within 0.25 m and 0.25 rad of the goal according to the estimated pose. The evaluator compares with ground truth, which is why an arrival can be accepted with more real error than the tolerance.

**Data.** 9/10 and 10/10 in two runs · mean error 0.201 m, 4.2° · the dining room is the one that fails

**Source.** results/coppelia/nav/lugares_r2/summary.md; sam_coppelia/config/places.yaml

**Status.** ✅ Ready — live capture: CoppeliaSim + `nav.launch.py` + RViz2, branch `coppelia` (2026-12-03).

**Reference images.**

  - [`16-ref-house-map-places-draft.png`](../images/03-navigation/references/16-ref-house-map-places-draft.png) — Draft generated from sam_coppelia/maps/house.pgm and config/places.yaml: the saved map with the 10 named places and SAM's heading at each. Can be used as is or polished.
  - [`16-ref-museum-places-style.jpg`](../images/03-navigation/references/16-ref-museum-places-style.jpg) — Style reference only (Pepper museum version, not for publication): how the places map looked in the earlier phase.

---

### 17 · A visitor calls: search, choose and approach

![A visitor calls: search, choose and approach](../images/03-navigation/17-visitor-calls.png)

**Key message.** YOLO recognises the person in the image and the laser locates them in the map; SAM watches for a few seconds, picks the person standing still and approaches to about 1 m.

**Explanation.** It looks in several directions (4 s per heading), builds tracks, requires 90 % of the observations to lie within 0.12 m of the median and discards positions stuck to map obstacles. In the app, “Hablo como…” selects which character is calling.

**Data.** 5/6 to a still person · position error 0.10 m · final distance ~1.1 m

**Source.** results/coppelia/fetch/e2e_2026-11-30/persona_sala_sentada.png

**Status.** ✅ Ready

**Reference images.**

  - [`17-ref-person-lying-bedroom.png`](../images/03-navigation/references/17-ref-person-lying-bedroom.png) — Alternative: the bedroom character for “Hablo como…” (person lying on the bed).

---

### 18 · Cleaning the house and recharging

![Cleaning the house and recharging](../images/03-navigation/18-cleaning-and-docking.png)

**Key message.** SAM sweeps the house zones in a zigzag, returns to the charging dock by itself when the battery is low, and resumes the pending lane.

**Explanation.** cleaner generates lanes and sends them to Nav2; dirt_floor measures coverage with simulated tiles; battery_sim models the battery; autodock runs the final approach with its own state machine. If a visitor calls, it pauses and then resumes.

**Data.** 71 % cleaned (living room 66 %, dining 53 %, hallway 89 %, bedroom 86 %) · 22.8 min · with visitors: 5/5 pauses, 4/4 resumes

**Source.** results/coppelia/limpieza/r1/cleaning.png

**Status.** ✅ Ready

**Reference images.**

  - [`18-ref-cleaning-with-visitors.png`](../images/03-navigation/references/18-ref-cleaning-with-visitors.png) — Alternative: cleaning run with visitor calls (5/5 pauses, 4/4 resumes).

---

## Act 4 · Object perception

### 19 · What SAM sees on the table

![What SAM sees on the table](../images/04-perception/19-rgb-and-depth.png)

**Key message.** Grasping uses the head depth camera (depth_cerca). The wrist cameras exist, but the detector does not use them.

**Explanation.** RGB gives colour; depth gives distance per pixel. Depth is turned into a 3D point cloud expressed in base_footprint.

**Data.** depth_cerca 640 × 480, 58°

**Source.** results/sam/percepcion/cocina_ambos/1_rgb_profundidad.png

**Status.** ✅ Ready

---

### 20 · From point cloud to objects

![From point cloud to objects](../images/04-perception/20-point-cloud-steps.png)

**Key message.** Raw cloud → without the robot's own points → table surface → objects grouped in 1 cm voxels.

**Explanation.** Self-filtering removes arms, fingers and torso using geometric capsules placed with TF. The table is not recognised by name: the code looks for a horizontal surface. Objects are connected groups of points above it.

**Source.** results/sam/percepcion/cocina_botella/3_nube_pasos.png

**Status.** ✅ Ready

---

### 21 · Finding the table with a height histogram

![Finding the table with a height histogram](../images/04-perception/21-height-histogram.png)

**Key message.** The height with the most points is the support surface. The code comment mentions RANSAC, but what runs is this histogram.

**Explanation.** It works for any support surface (table, sofa, bed), not only tables. The furniture semantics come from the task configuration.

**Source.** results/sam/percepcion/cocina_ambos/2_histograma_z.png

**Status.** 🛠 Diagram pending — see the [capture guide](capture-guide.md#21).

---

### 22 · Class, oriented box and grasp point

![Class, oriented box and grasp point](../images/04-perception/22-grasp-target.png)

**Key message.** PCA gives each object's main direction; geometric rules decide the class; the grasp point landed 4–6 mm from the true position.

**Explanation.** standing_bottle if the height exceeds 0.105 m; the banana is told apart from a lying bottle by its cross-section. The grasp point is not always the centre: for the bottle a circle is fitted to the top. Before grasping, SAM centres the object with its head and averages 3 stable measurements.

**Data.** Grasp error 4–6 mm · inside clean_table: 1–4 mm

**Source.** results/sam/percepcion/cocina_ambos/4_objetivo.png

**Status.** ✅ Ready

---

## Act 5 · Manipulation and learned grasping

### 23 · From “the object is here” to arm angles

![From “the object is here” to arm angles](../images/05-manipulation/23-kinematics-and-tcp.png)

**Key message.** Inverse kinematics finds the angles that bring the hand's working point (TCP, between the fingers) to the object. A 5-joint arm cannot reach every orientation.

**Explanation.** Joints: ShoulderPitch, ShoulderRoll, ElbowYaw, ElbowRoll, WristYaw. KDL in MoveIt solves position only (position_only_ik), so there is a custom IK (ArmIK.solve, least squares with scipy) that also handles orientation. IK gives the final posture; getting there without collisions is a separate problem.

**Source.** sam_manipulacion/sam_manipulacion/agarre.py · Render of the running simulation (`coppelia` 56f81f7, 2026-12-03): the right arm was sent to the joint angles of a recorded grasp demonstration (banana, kitchen table; results/sam/pick/demos/demos.jsonl) through /pepper/RightArm_controller, then rendered with a temporary vision sensor. Joint and TCP markers are projected from the scene positions; the TCP is drawn between the middle and thumb fingertips.

**Status.** ✅ Ready

**Reference images.**

  - [`23-ref-arm-side-view.png`](../images/05-manipulation/references/23-ref-arm-side-view.png) — Side view of SAM's arm and hand reaching the banana: base image to label the joints and the TCP.
  - [`23-ref-hand-holding-side.png`](../images/05-manipulation/references/23-ref-hand-holding-side.png) — Side view of the hand holding the banana: the TCP lies between the fingertips.

---

### 24 · Teaching how to grasp: demonstrations → GMM

![Teaching how to grasp: demonstrations → GMM](../images/05-manipulation/24-demonstrations-to-gmm.gif)

**Key message.** A person drives the hand from the keyboard and records grasps that hold the object; a Gaussian mixture learns where and how to take it.

**Explanation.** Learned: hand pose relative to the object (px, py, pz, rx, ry, rz), closure, torso lean and knee. GaussianMixture (EM) with the number of components chosen by BIC. At run time: sample → IK → if unreachable, another sample (up to 30). Without demonstrations, physical grasping held no cylinder (0/11 with the banana).

**Data.** Bottle: 11 demonstrations · sofa banana: 10 demonstrations

**Source.** sam_manipulacion/tools/teleop_demo.py, demo_gmm.py; docs/agarre_aprendido_por_demostracion.md · GIF recorded on 2026-12-03 in the bench scene (`banco_mesa_cocina.ttt`, `coppelia` 56f81f7): `teleop_demo.py --objeto botella_delgada --auto config/grasp_demo_gmm_botella.json --ensayos 2`, frames from a fixed vision sensor every 0.4 s. Trial 1 of 2 shown; both held (+53 mm and +61 mm). It shows the GMM side (sample → IK → grasp → lift); a capture of a person teleoperating is still missing.

**Status.** 🟡 GIF ready (GMM execution); teleoperation capture pending

---

### 25 · Automatic grasp 1/3: arrival

![Automatic grasp 1/3: arrival](../images/05-manipulation/25-grasp-arrival.png)

**Key message.** The hand reaches the pose proposed by the GMM, fingers in pre-shape.

**Explanation.** Approach through intermediate waypoints and joint-space interpolation down to the grasp.

**Source.** results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_1_llegada_frente.png

**Status.** ✅ Ready

---

### 26 · Automatic grasp 2/3: closing

![Automatic grasp 2/3: closing](../images/05-manipulation/26-grasp-closing.png)

**Key message.** The fingers close as in the demonstration. The bridge reports the trajectory as finished even when the object stops the fingers.

**Explanation.** So “closing finished” does not mean “object grasped”: it has to be lifted and checked.

**Source.** results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_2_cerrada_frente.png

**Status.** ✅ Ready

---

### 27 · Automatic grasp 3/3: lifted

![Automatic grasp 3/3: lifted](../images/05-manipulation/27-grasp-lifted.png)

**Key message.** The robot lifts 6 cm and counts the object as held if it rose at least 70 %. Bottle with the right hand: 9 of 10.

**Explanation.** The check uses the object's true pose in the simulator (not a force sensor): a simulator dependency that a real robot would need to replace.

**Data.** Bottle 9/10 · banana (sofa) 8/10 · banana (kitchen table) 5/10 at random poses

**Source.** results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella/ensayo01_3_levantada_frente.png

**Status.** ✅ Ready

---

### 28 · The left hand, with no new demonstrations

![The left hand, with no new demonstrations](../images/05-manipulation/28-left-hand-mirror.png)

**Key message.** The left hand uses the right-hand model mirrored (p_y, r_x and r_z change sign): bottle 5 of 5.

**Explanation.** It shows the model learns a hand–object relation that can be transferred, within the arm's limits.

**Data.** Left-hand bottle 5/5 · left-hand banana 5/6

**Source.** results/sam/pick/demos/fotos/auto_grasp_demo_gmm_botella_izq/ensayo02_3_levantada_frente.png

**Status.** ✅ Ready

---

### 29 · Dropping the object in the bin

![Dropping the object in the bin](../images/05-manipulation/29-into-the-bin.png)

**Key message.** With the object held, SAM tucks the hand against its body, goes to the bin, opens the hand over the opening, and the drop is checked.

**Explanation.** The check tests whether a reference point of the object lies inside the bin's inner bounds and below its rim. Fix that solved it: release with the hand open over the opening (before, the object got stuck on the thumb): 3/3 inside.

**Data.** Banana → bin: 3/3 (previously 4/7)

**Source.** results/coppelia/fetch/p2_botella_basurero/fotos/02_basurero_top.png

**Status.** ✅ Ready

**Reference images.**

  - [`29-ref-before-stuck-on-thumb.png`](../images/05-manipulation/references/29-ref-before-stuck-on-thumb.png) — Before the fix: the banana got stuck on the thumb when released.
  - [`29-ref-after-fix.png`](../images/05-manipulation/references/29-ref-after-fix.png) — After the fix: released with the hand open over the opening. Before/after pair for the slide.
  - [`29-ref-bench-left-hand-bin.png`](../images/05-manipulation/references/29-ref-bench-left-hand-bin.png) — Test bench version: left hand dropping the bottle (mirrored posture).

---

## Act 6 · Behavior trees, app and tree monitor

### 30 · The clean_table behavior tree

![The clean_table behavior tree](../images/06-behavior-app-monitor/30-clean-table-tree.png)

**Key message.** A py_trees tree orders the task: perceive, then for each object try to grasp it up to 3 times, drop it and record the result.

**Explanation.** Sequence (in order), selector/fallback (alternatives), Retry ×3 decorator. Each tick checks the status: RUNNING, SUCCESS or FAILURE. The /clean blackboard stores objects, target and results; it stores data, it does not decide.

**Data.** With true pose: 3 episodes, 6/6 in the bin at the first attempt · with the detector: 5/6

**Source.** results/sam/bt/mesa_cocina_v8_detector_parcial/arbol_clean_table.png

**Status.** ✅ Ready

---

### 31 · SUCCESS does not mean everything ended up in the bin

![SUCCESS does not mean everything ended up in the bin](../images/06-behavior-app-monitor/31-success-is-not-everything.png)

**Key message.** The tree can end in SUCCESS with an object marked failed: accepting failures is part of the design. Results must be read per object.

**Explanation.** table_clear? checks that the queue is empty, not that the table is empty; FailureIsSuccess turns the failure of its branch into success. Recorded example: banana: failed · botella_delgada: in_bin · tree status: SUCCESS.

**Source.** results/sam/bt/mesa_cocina_v*/bt.log and acciones.jsonl

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

**Reference images.**

  - [`31-ref-log-excerpt-draft.png`](../images/06-behavior-app-monitor/references/31-ref-log-excerpt-draft.png) — Draft generated from results/sam/bt/mesa_cocina_v6_detector_1ep/salida.log, episode 1: the banana grasp fails twice and the banana is still seen on the table, yet the tree ends in Status.SUCCESS. Can be used as is or polished.

---

### 32 · The app: camera and control

![The app: camera and control](../images/06-behavior-app-monitor/32-app-camera-and-control.png)

**Key message.** From the phone you see SAM's camera (plain or with YOLO), drive the base with a D-pad and turn the head.

**Explanation.** The Flutter app talks HTTP to the bridge (port 8080), which translates into SAM's topics. No rosbridge is used.

**Source.** pepper_app/lib/main.dart; sam_coppelia/tools/sam_bridge.py

**Status.** ✅ Ready — live capture: app on the Android emulator + `sam_bridge.py` + `house.launch.py` (2026-12-03). Plain camera view: SAM does not publish `/yolo/dbg_image`, so there is no YOLO view to show.

**Reference images.**

  - [`32-ref-app-camera-pepper.jpg`](../images/06-behavior-app-monitor/references/32-ref-app-camera-pepper.jpg) — Layout reference only (Pepper version of the app, not for publication): the Camera & Control tab.
  - [`32-ref-app-yolo-pepper.jpg`](../images/06-behavior-app-monitor/references/32-ref-app-yolo-pepper.jpg) — Layout reference only (Pepper version): the YOLO view.

---

### 33 · The app: talking to SAM

![The app: talking to SAM](../images/06-behavior-app-monitor/33-app-chat-gemini.png)

**Key message.** In the chat, Gemini receives the sentence and the camera image and picks a tool: “go to the kitchen” → go_to_place → Nav2. On arrival SAM replies “Llegué a…”.

**Explanation.** Function calling: the model chooses among the tools the program offers (go_to_place, move_robot, move_head, clean_area, bring_object, get_status); Python code validates and runs them. “going” means started, not arrived.

**Source.** pepper_app/bridge/gemini_agent.py

**Status.** ✅ Ready — live capture (2026-12-03): “SAM, vá para a cozinha, por favor.” → Gemini → go_to_place → “Cheguei à cozinha.” (SAM now replies in Brazilian Portuguese).

**Reference images.**

  - [`33-ref-app-chat-pepper.jpg`](../images/06-behavior-app-monitor/references/33-ref-app-chat-pepper.jpg) — Layout reference only (Pepper version, museum places): the Chat tab. The SAM capture should show house places.

---

### 34 · The app: “Hablo como…” and asking for an object

![The app: “Hablo como…” and asking for an object](../images/06-behavior-app-monitor/34-app-visitor.png)

**Key message.** On the Visitor tab you choose who is calling; SAM finds them, approaches, chats and handles the request: “¿me traes la banana de la cocina?”.

**Explanation.** The sentence goes to /pepper/visitor_call; visitor_approach approaches the person detected next to that character. Then intents.py rules or Gemini turn the request into a job for sam_fetch.

**Data.** End to end through the app: 3/3

**Source.** pepper_app (Visitor tab); sam_coppelia/config/house.yaml (people_static)

**Status.** ✅ Ready — live capture (2026-12-03), four steps: selector open (now labelled “Falo como…”), request, offer, delivery. Requests sent as text to `/api/visitor_text` (same path as the microphone, without audio).

---

### 35 · Live tree monitor (Groot2): RUNNING

![Live tree monitor (Groot2): RUNNING](../images/06-behavior-app-monitor/35-groot2-live-running.png)

**Key message.** Each fetch request is built as a tree and shown live in Groot2: yellow is what is running now (here, approaching the sofa).

**Explanation.** fetch_tree.py builds a py_trees tree of ≤ 18 nodes: Pick up (already have it? | leave base → approach → search → up to 3 attempts [prepare arm → grasp] | give up → leave with object) → Drop or Deliver. groot2_pub.py speaks the BehaviorTree.CPP 4 monitoring protocol so Groot2 can show a py_trees tree.

**Data.** Sofa banana → living-room bin: 18 nodes, SUCCESS

**Source.** results/coppelia/fetch/groot2_2026-12-01/groot2_en_vivo_acercandose.png

**Status.** ✅ Ready

---

### 36 · Live tree monitor (Groot2): SUCCESS

![Live tree monitor (Groot2): SUCCESS](../images/06-behavior-app-monitor/36-groot2-final-success.png)

**Key message.** At the end the tree is green; “¿Ya tengo la banana?” in FAILURE is correct (it did not have it yet) and “Rendirse” was not used.

**Explanation.** Shows how to read the tree: a FAILURE inside a fallback is not a task error.

**Source.** Groot2 1.10 → Monitor → localhost:1670 → Connect → double-click “Pedido”

**Status.** ✅ Ready — live capture (2026-12-03) at the end of a real request from the app. Node names are now in Portuguese: “JaTenho · Já tenho a banana?” (FAILURE, correct) and “Desistir” (never ran).

**Reference images.**

  - [`36-ref-groot2-test-tree.png`](../images/06-behavior-app-monitor/references/36-ref-groot2-test-tree.png) — Toy tree used to test the Groot2 protocol. Reference for the Groot2 look; not the real fetch tree.

---

### 37 · Kervin panel: tree library and current request

![Kervin panel: tree library and current request](../images/06-behavior-app-monitor/37-kervin-library-and-request.png)

**Key message.** The panel shows the persistent library (grows with each new task and never repeats branches) and the current request's tree with live states.

**Explanation.** Kervin-Backend receives the tool and argument chosen by the orchestrator, reuses or plans the branch, validates it, runs it, and a second agent (monitor) decides whether it enters the library: approved only on SUCCESS. The orchestrator is unchanged.

**Data.** Simulator: 6 requests → 3 new branches, 3 reused, 3 planner calls

**Source.** Kervin-Frontend (http://localhost:5173 or https://sam-ia368.vercel.app/panel/)

**Status.** ✅ Ready — capture of the **in-browser demo** of the Kervin panel (no backend, no robot): say so on the slide (2026-12-03).

---

### 38 · Kervin panel: orchestrator vs planner

![Kervin panel: orchestrator vs planner](../images/06-behavior-app-monitor/38-kervin-summary.png)

**Key message.** The orchestrator (Gemini) decides which task to request; the planner builds the tree only if the task is new; the monitor decides whether it is kept.

**Explanation.** Summary tab of the panel: who does what and versions A (observer) and B (simulator). Note: observer mode has not yet been tested with the robot.

**Source.** Kervin-Frontend, Summary tab (`#resumen`)

**Status.** ✅ Ready — capture of the **in-browser demo** of the Kervin panel (no backend, no robot): say so on the slide (2026-12-03).

---

## Act 7 · Integration and closing

### 39 · The full chain: “bring me the banana”

![The full chain: “bring me the banana”](../images/07-integration-and-closing/39-bring-me-the-banana-chain.png)

**Key message.** App → Gemini or rules → sam_fetch → Nav2 to the area → fine approach → static base → detector → pickup → transport → delivery or bin.

**Explanation.** What integration had to solve: reaching the area is not reaching the grasp pose (Nav2 with 0.25 m tolerance + final straight segment: 0.1–0.4 cm); switching the base to static to manipulate; one owner for each TF and for /clock; the head via /pepper/head; re-localising AMCL if it ended more than 0.15 m off after manipulating.

**Data.** Fine approach 0.1–0.4 cm · perception 1–2 mm

**Source.** sam_coppelia/house_fetch.py, fine_approach.py, fetch_tree.py; results/coppelia/fetch/summary.md

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

---

### 40 · In the house: grasping after navigating

![In the house: grasping after navigating](../images/07-integration-and-closing/40-grasp-in-the-house.png)

**Key message.** After navigating and approaching, SAM grasps the banana from the table at the first attempt.

**Explanation.** Same learned grasp as on the test bench, now after a real navigation through the house.

**Source.** results/coppelia/fetch/p3_punta_a_punta/fotos/01_banana_2_lifted_front.png

**Status.** ✅ Ready

**Reference images.**

  - [`40-ref-bottle-lifted-in-house.png`](../images/07-integration-and-closing/references/40-ref-bottle-lifted-in-house.png) — Alternative: the bottle lifted in the house, on the way to the kitchen bin.

---

### 41 · Delivery to the person

![Delivery to the person](../images/07-integration-and-closing/41-delivery-to-the-person.png)

**Key message.** SAM comes back with the banana and hands it to the person who asked, at about 1 m. End to end through the app: 3 of 3.

**Explanation.** Script: call → chat with Gemini → “¿me traes la banana de la cocina?” → delivery → “gracias”. For transport a fallback (carry.attach) attaches the object to the hand only while driving.

**Data.** 3/3 end to end · delivered at 0.98 m

**Source.** results/coppelia/fetch/p3_punta_a_punta/fotos/02_entrega_front.png

**Status.** ✅ Ready

---

### 42 · From the sofa to the living-room bin

![From the sofa to the living-room bin](../images/07-integration-and-closing/42-sofa-to-the-bin.png)

**Key message.** The sofa banana ended inside the living-room bin in 3 of 3 runs, grasped at the first attempt.

**Explanation.** The sofa is at the edge of the arm's reach. Issues found: a walking person blocked the bin (their route was changed) and once the torso physics blew up on the way to the sofa.

**Data.** 3/3 inside (249–757 s)

**Source.** results/coppelia/fetch/sala_persona_2026-11-30/r23_dentro_basurero_sala.png

**Status.** ✅ Ready

**Reference images.**

  - [`42-ref-grasp-on-sofa.png`](../images/07-integration-and-closing/references/42-ref-grasp-on-sofa.png) — The grasp on the sofa in the same run (hand wraps the banana as in the bench). Pairs with the bin photo.

---

### 43 · What is still open

![What is still open](../images/07-integration-and-closing/43-still-open.png)

**Key message.** It works in trials; it still needs more repetitions and the open items closed.

**Explanation.** Finding the kitchen person while cleaning: 3/6 (the counter hides them from the laser; vantage_points added, not yet tested). Sofa at the kinematic limit. Physical grasp while driving 2/3 (carry.attach fallback). Physics explosion 1 in 4. Kervin observer mode not tested with the robot. Several checks rely on simulator ground truth (lift, bin, AMCL re-localisation).

**Source.** results/coppelia/fetch/*/summary.md; Kervin-Backend/README.md

**Status.** 🛠 Diagram pending — see the [capture guide](capture-guide.md#43).

**Reference images.**

  - [`43-ref-bed-raised-on-cubes.png`](../images/07-integration-and-closing/references/43-ref-bed-raised-on-cubes.png) — Lesson learned: the bed was raised 11 cm on cubes, yet the bottle on the bed was withdrawn (the fingers tip it over).

---

### 44 · Three levels of evidence

![Three levels of evidence](../images/07-integration-and-closing/44-three-levels-of-evidence.png)

**Key message.** Implemented → worked in a trial → works robustly and can move to the real robot. Each step needs further evidence.

**Explanation.** Closing of the study: separate what is configured, what runs and what works. A real robot needs encoders, calibrated sensors and another way to confirm grasps and drops; a real-time simulation is not yet a digital twin.

**Source.** IA368II project study, “Conclusión del estudio”

**Status.** ✅ Ready — diagram built from the sources listed above (2026-12-03).

---

## Sources

- Working repository, `coppelia` branch (CoppeliaSim + SAM): `sam_coppelia/`, `sam_manipulacion/`, `pepper_app/`, `Kervin-Backend/`, `Kervin-Frontend/` and the recorded results under `results/`.
- [Pepper-in-ROS2-Jazzy-and-Ubuntu-24](https://github.com/KevinInoCol/Pepper-in-ROS2-Jazzy-and-Ubuntu-24): the Pepper port from ROS 1 (Tutorial V8) to ROS 2 Jazzy (Tutorial V9).
- Project study notes (IA368II, November 2026): explanations of each subsystem and of what the results do and do not show.
