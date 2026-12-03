#!/usr/bin/env python3
"""Verifica las cámaras del puente: localiza la caja de 5 cm con la nube de una cámara y la compara con su
posición real en la escena (como sensor_check.py en Gazebo: sin usar la pose conocida para estimar).

    ros2 launch sam_manipulacion bridge.launch.py &
    python3 sam_manipulacion/tools/camera_check.py --camera depth_cerca --reps 5 --out results/sam/camaras

Estimación: nube → base_footprint (TF) → puntos sobre la mesa y dentro de su huella → cara superior (puntos a
≤ 5 mm del más alto) → centro. Antes: brazos a arms_down de SAM (no tapan) y cabeza inclinada --head-pitch.
Entre repeticiones la caja se mueve a otra posición al azar sobre la mesa (segundo cliente ZMQ).
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import kin  # noqa: E402
import build_scene_manip as SC  # noqa: E402


def quat_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Check(Node):
    def __init__(self, topic):
        super().__init__("sam_camera_check")
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self, spin_thread=False)
        self.cloud = None
        self.lock = threading.Lock()
        self.create_subscription(PointCloud2, f"{topic}/depth/points", self._pc, 2)
        self.ac = {c: ActionClient(self, FollowJointTrajectory, f"/pepper/{c}_controller/follow_joint_trajectory")
                   for c in ("LeftArm", "RightArm", "Head", "Pelvis")}

    def _pc(self, m):
        with self.lock:
            self.cloud = m

    def move(self, ctrl, q, t=2.0):
        ac = self.ac[ctrl]
        ac.wait_for_server(timeout_sec=10)
        tr = JointTrajectory(joint_names=list(q), points=[JointTrajectoryPoint(
            positions=[float(v) for v in q.values()], time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9)))])
        f = ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
        while not f.done():
            time.sleep(0.01)
        r = f.result().get_result_async()
        while not r.done():
            time.sleep(0.01)

    def fresh_cloud(self, after):
        while True:
            with self.lock:
                m = self.cloud
            if m is not None and m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 > after:
                return m
            time.sleep(0.02)


SURFACES = ("superficie", "mesa", "barra_colision")   # casa (lugar de recogida) / escena mínima / barra


def surface(sim, T_w_bf):
    """Superficie de apoyo de la escena en base_footprint: centro, tamaño, yaw y altura de la cara de arriba."""
    for name in SURFACES:
        try:
            h = sim.getObject(f"/{name}")
        except Exception:  # noqa: BLE001
            continue
        bb = [sim.getObjectFloatParam(h, q) for q in (sim.objfloatparam_objbbox_max_x, sim.objfloatparam_objbbox_max_y,
                                                     sim.objfloatparam_objbbox_max_z)]
        T = kin.inv(T_w_bf) @ np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        return {"name": name, "center": T[:3, 3], "size": 2 * np.array(bb), "yaw": math.atan2(T[1, 0], T[0, 0]),
                "top": float(T[2, 3] + bb[2])}
    raise SystemExit("la escena no tiene /mesa ni /barra_colision")


def add_table(node, surf=None):
    """La superficie de apoyo en la escena de planificación, 1 cm más gruesa por arriba y por abajo (como
    TABLE_MARGIN en Gazebo). Sin `surf`, la mesa de build_scene_manip."""
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from shape_msgs.msg import SolidPrimitive
    if surf is None:
        surf = {"name": "mesa", "center": np.array(SC.TABLE["pos"]), "size": np.array(SC.TABLE["size"]), "yaw": 0.0}
    co = CollisionObject(id=surf["name"], operation=CollisionObject.ADD)
    co.header.frame_id = "base_footprint"
    sx, sy, sz = surf["size"]
    c = surf["center"]
    cz = float(c[2])
    if surf.get("grosor"):   # mesa con patas en las esquinas: sólo el tablero (la base de SAM entra debajo)
        sz, cz = surf["grosor"], surf["top"] - surf["grosor"] / 2
    co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(sx), float(sy), float(sz) + 0.02])]
    co.primitive_poses = [Pose(position=Point(x=float(c[0]), y=float(c[1]), z=cz),
                               orientation=Quaternion(z=math.sin(surf["yaw"] / 2), w=math.cos(surf["yaw"] / 2)))]
    ps = PlanningScene(is_diff=True)
    ps.world.collision_objects = [co]
    cli = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    cli.wait_for_service(timeout_sec=10)
    f = cli.call_async(ApplyPlanningScene.Request(scene=ps))
    while not f.done():
        time.sleep(0.01)


def pregrasp(node, side, box_top, back=0.10, up=0.12):
    """Muñeca a `back` detrás y `up` encima de la caja, palma hacia abajo (z de la muñeca hacia arriba, ±0,35 rad;
    giro libre), como el preagarre de sensor_check en Gazebo."""
    from geometry_msgs.msg import Point, Pose, Quaternion
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, MotionPlanRequest, OrientationConstraint, PositionConstraint, RobotState
    from shape_msgs.msg import SolidPrimitive
    if not hasattr(node, "mg"):
        node.mg = ActionClient(node, MoveGroup, "move_action")
        node.mg.wait_for_server(timeout_sec=20)
        add_table(node, getattr(node, "surf", None))
    link = "l_wrist" if side == "L" else "r_wrist"
    tgt = box_top + np.array([-back, 0.0, up])
    pc = PositionConstraint(link_name=link, weight=1.0)
    pc.header.frame_id = "base_footprint"
    pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.02])]
    pc.constraint_region.primitive_poses = [Pose(position=Point(x=float(tgt[0]), y=float(tgt[1]), z=float(tgt[2])),
                                                 orientation=Quaternion(w=1.0))]
    oc = OrientationConstraint(link_name=link, orientation=Quaternion(w=1.0), weight=1.0,
                               absolute_x_axis_tolerance=0.35, absolute_y_axis_tolerance=0.35,
                               absolute_z_axis_tolerance=math.pi)
    oc.header.frame_id = "base_footprint"
    req = MotionPlanRequest(group_name="left_arm" if side == "L" else "right_arm", num_planning_attempts=3,
                            allowed_planning_time=5.0, max_velocity_scaling_factor=0.3,
                            max_acceleration_scaling_factor=0.3, start_state=RobotState(is_diff=True),
                            goal_constraints=[Constraints(position_constraints=[pc], orientation_constraints=[oc])])
    g = MoveGroup.Goal(request=req)
    f = node.mg.send_goal_async(g)
    while not f.done():
        time.sleep(0.01)
    r = f.result().get_result_async()
    while not r.done():
        time.sleep(0.01)
    return r.result().result.error_code.val


def to_rest(node, group, q, vel=0.3):
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState
    req = MotionPlanRequest(group_name=group, num_planning_attempts=3, allowed_planning_time=5.0,
                            max_velocity_scaling_factor=vel, max_acceleration_scaling_factor=vel,
                            start_state=RobotState(is_diff=True),
                            goal_constraints=[Constraints(joint_constraints=[
                                JointConstraint(joint_name=n, position=float(v), tolerance_above=0.01,
                                                tolerance_below=0.01, weight=1.0) for n, v in q.items()])])
    f = node.mg.send_goal_async(MoveGroup.Goal(request=req))
    while not f.done():
        time.sleep(0.01)
    r = f.result().get_result_async()
    while not r.done():
        time.sleep(0.01)
    return r.result().result.error_code.val


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", default="depth_cerca")
    ap.add_argument("--reps", type=int, default=5)
    ap.add_argument("--head-pitch", type=float, default=0.35)
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--seed", type=int, default=5)
    ap.add_argument("--pg-back", type=float, default=0.10, help="preagarre: muñeca detrás de la caja (m)")
    ap.add_argument("--pg-up", type=float, default=0.12, help="preagarre: muñeca sobre la cara de arriba (m)")
    ap.add_argument("--lean", type=float, default=0.0, help="HipPitch antes de empezar (−0,3: torso adelante)")
    ap.add_argument("--box-zone", type=float, nargs=4, default=None, metavar=("X0", "X1", "Y0", "Y1"),
                    help="zona (base_footprint) donde se reubica la caja entre repeticiones")
    ap.add_argument("--pregrasp", choices=["L", "R"], default=None,
                    help="antes de cada captura, MoveIt lleva esa muñeca sobre la caja con la palma hacia abajo")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cams = yaml.safe_load(open(os.path.join(PKG, "config", "cameras.yaml")))["cameras"]
    cam = cams[a.camera]
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    box = sim.getObject("/caja")
    T_sam_bf = np.array(ex["T_sam_base_footprint"])

    def T_w_bf():
        return np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]]) @ T_sam_bf

    rclpy.init()
    node = Check(cam["topic"])
    exe = SingleThreadedExecutor()
    exe.add_node(node)
    th = threading.Thread(target=exe.spin, daemon=True)
    th.start()
    node.move("LeftArm", rest["left_arm"])
    node.move("RightArm", rest["right_arm"])
    node.move("Head", {"HeadYaw": 0.0, "HeadPitch": a.head_pitch})
    rng = np.random.default_rng(a.seed)
    surf = surface(sim, T_w_bf())
    node.surf = surf
    top = surf["top"]
    tx, ty = surf["center"][:2]
    sx, sy = surf["size"][:2]
    cy, sy_ = math.cos(surf["yaw"]), math.sin(surf["yaw"])
    print(f"superficie {surf['name']}: cara superior a {top:.3f} m, centro ({tx:.2f}, {ty:.2f}) en base_footprint")
    if a.lean:
        node.move("Pelvis", {"HipRoll": 0.0, "HipPitch": a.lean, "KneePitch": 0.0})
    rows = []
    for k in range(a.reps):
        # caja a una posición al azar sobre la mesa (zona que alcanzan los brazos), quieta
        if k > 0 and a.pregrasp:   # vuelta al reposo POR MoveIt (en línea recta por juntas la mano barre la mesa)
            g = "left_arm" if a.pregrasp == "L" else "right_arm"
            print(f"   vuelta a arms_down: código {to_rest(node, g, rest[g])}")
        if k > 0:
            if a.box_zone:
                x0, x1, y0, y1 = a.box_zone
                p = (rng.uniform(x0, x1), rng.uniform(y0, y1), top + SC.BOX["size"] / 2 + 0.001)
            elif a.pregrasp:   # del lado de esa mano, donde llega con la palma abajo
                sgn = 1 if a.pregrasp == "L" else -1
                p = (rng.uniform(0.25, 0.35), sgn * rng.uniform(0.08, 0.22), top + SC.BOX["size"] / 2 + 0.001)
            else:
                p = (rng.uniform(0.22, 0.38), rng.uniform(-0.20, 0.20), top + SC.BOX["size"] / 2 + 0.001)
            sim.setObjectPosition(box, sim.handle_world, (T_w_bf() @ np.array([*p, 1.0]))[:3].tolist())
            sim.resetDynamicObject(box)
        time.sleep(1.5)
        if a.pregrasp:
            bt = (kin.inv(T_w_bf()) @ np.array(sim.getObjectPosition(box, sim.handle_world) + [1.0]))[:3]
            code = pregrasp(node, a.pregrasp, bt + np.array([0, 0, SC.BOX["size"] / 2]), a.pg_back, a.pg_up)
            print(f"   preagarre {a.pregrasp}: código {code}")
            if code != 1:
                rows.append({"k": k, "visto": False, "puntos": 0, "preagarre": code})
                continue
            time.sleep(1.0)
        truth = (kin.inv(T_w_bf()) @ np.array(sim.getObjectPosition(box, sim.handle_world) + [1.0]))[:3]
        t_sim = sim.getSimulationTime()
        m = node.fresh_cloud(t_sim)
        tf = node.tfb.lookup_transform("base_footprint", m.header.frame_id, Time.from_msg(m.header.stamp),
                                       timeout=rclpy.duration.Duration(seconds=2))
        R = quat_mat(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])
        pts = np.frombuffer(bytes(m.data), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
        P = np.stack([pts["x"], pts["y"], pts["z"]], 1)
        P = P[np.isfinite(P).all(1)]
        B = P @ R.T + t
        lx = (B[:, 0] - tx) * cy + (B[:, 1] - ty) * sy_      # en el marco de la superficie
        ly = -(B[:, 0] - tx) * sy_ + (B[:, 1] - ty) * cy
        foot = (np.abs(lx) < sx / 2 - 0.01) & (np.abs(ly) < sy / 2 - 0.01)
        above = B[foot & (B[:, 2] > top + 0.006) & (B[:, 2] < top + 0.30)]
        table_pts = B[foot & (np.abs(B[:, 2] - top) < 0.01)]
        if len(above) < 20:
            rows.append({"k": k, "visto": False, "puntos": int(len(above)), "real": truth.tolist()})
            print(f"{k}: no ve la caja ({len(above)} puntos sobre la mesa)")
            continue
        # agrupación conexa mayor (vóxeles de 1 cm, 26-vecindad), como sensor_check.py en Gazebo
        from scipy import ndimage
        idx = np.floor((above - above.min(0)) / 0.01).astype(int)
        grid = np.zeros(idx.max(0) + 1, bool)
        grid[tuple(idx.T)] = True
        lab, n = ndimage.label(grid, structure=np.ones((3, 3, 3)))
        pl = lab[tuple(idx.T)]
        big = np.bincount(pl)[1:].argmax() + 1
        above = above[pl == big]
        zmax = np.percentile(above[:, 2], 99)
        # cara de arriba: 3 mm (con 5 mm, en vistas rasantes entraban puntos del borde de la cara frontal y el centro
        # se corría ~8 mm hacia la cámara); centro = mitad de su extensión (el promedio depende de la densidad)
        face = above[above[:, 2] > zmax - 0.003]
        lo, hi = np.percentile(face[:, :2], [3, 97], axis=0)
        est = np.array([*((lo + hi) / 2), zmax])
        top_truth = truth + np.array([0, 0, SC.BOX["size"] / 2])
        exy = float(np.linalg.norm(est[:2] - top_truth[:2]))
        ez = float(est[2] - top_truth[2])
        ztab = float(np.median(table_pts[:, 2])) - top if len(table_pts) else float("nan")
        rows.append({"k": k, "visto": True, "puntos": int(len(above)), "real": top_truth.tolist(), "est": est.tolist(),
                     "err_xy_mm": 1000 * exy, "err_z_mm": 1000 * ez, "mesa_z_mm": 1000 * ztab})
        print(f"{k}: caja real ({top_truth[0]:.3f}, {top_truth[1]:+.3f})  estimada ({est[0]:.3f}, {est[1]:+.3f})  "
              f"error XY {1000 * exy:5.1f} mm  Z {1000 * ez:+5.1f} mm  mesa {1000 * ztab:+.1f} mm  ({len(above)} pts)")
    seen = [r for r in rows if r["visto"]]
    summ = {"camara": a.camera, "vistas": len(seen), "reps": len(rows),
            "err_xy_mm_mediana": float(np.median([r["err_xy_mm"] for r in seen])) if seen else None,
            "err_xy_mm_max": max(r["err_xy_mm"] for r in seen) if seen else None,
            "err_z_mm_max": max(abs(r["err_z_mm"]) for r in seen) if seen else None}
    print(summ)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump({"resumen": summ, "reps": rows}, open(os.path.join(a.out, f"{a.camera}.json"), "w"), indent=1)
    exe.shutdown()
    th.join(timeout=2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
