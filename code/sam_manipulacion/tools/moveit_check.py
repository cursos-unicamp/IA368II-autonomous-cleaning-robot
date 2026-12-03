#!/usr/bin/env python3
"""MoveIt → puente → CoppeliaSim: planifica y ejecuta metas de posición de la muñeca de cada brazo y mide en la
escena dónde quedó de verdad.

    ros2 launch sam_manipulacion bridge.launch.py &  ros2 launch sam_manipulacion move_group.launch.py &
    python3 sam_manipulacion/tools/moveit_check.py --n 10 --out results/sam/moveit

Metas: posturas al azar del brazo, sin colisión según move_group (/check_state_validity); la meta es la posición
de l_wrist / r_wrist en esa postura (FK de move_group), esfera de 1 cm, como en Gazebo (IK sólo de posición).
Medida: posición real de la junta WristYaw en CoppeliaSim (segundo cliente ZMQ, sólo lectura), llevada a
base_footprint con T_sam_base_footprint.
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
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, MotionPlanRequest, PositionConstraint, RobotState
from moveit_msgs.srv import GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import kin  # noqa: E402

ARM = ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")
RANGE_L = {"ShoulderPitch": (-0.4, 1.3), "ShoulderRoll": (0.1, 0.9), "ElbowYaw": (-1.6, 1.6),
           "ElbowRoll": (-1.4, -0.2), "WristYaw": (-1.6, 1.6)}
MIRROR = ("ShoulderRoll", "ElbowRoll", "ElbowYaw", "WristYaw")
TOL = 0.01


class Check(Node):
    def __init__(self):
        super().__init__("sam_moveit_check")
        self.js = {}
        self.lock = threading.Lock()
        self.create_subscription(JointState, "/pepper/joint_states", self._js, 50)
        self.move = ActionClient(self, MoveGroup, "move_action")
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")

    def _js(self, m):
        with self.lock:
            self.js = dict(zip(m.name, m.position))

    @staticmethod
    def wait(fut, timeout=60):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError
            time.sleep(0.01)
        return fut.result()

    def state(self, q):
        with self.lock:
            base = dict(self.js)
        base.update(q)
        return RobotState(joint_state=JointState(name=list(base), position=list(base.values())), is_diff=False)

    def is_valid(self, q, group):
        req = GetStateValidity.Request(robot_state=self.state(q), group_name=group)
        return self.wait(self.valid.call_async(req)).valid

    def fk_pos(self, q, link):
        req = GetPositionFK.Request(fk_link_names=[link], robot_state=self.state(q))
        req.header.frame_id = "base_footprint"
        p = self.wait(self.fk.call_async(req)).pose_stamped[0].pose.position
        return np.array([p.x, p.y, p.z])

    def go(self, group, link, target):
        pc = PositionConstraint(link_name=link, weight=1.0)
        pc.header.frame_id = "base_footprint"
        pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[TOL])]
        pc.constraint_region.primitive_poses = [Pose(position=Point(x=float(target[0]), y=float(target[1]),
                                                                    z=float(target[2])), orientation=Quaternion(w=1.0))]
        req = MotionPlanRequest(group_name=group, num_planning_attempts=1, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.3, max_acceleration_scaling_factor=0.3,
                                start_state=RobotState(is_diff=True), goal_constraints=[Constraints(position_constraints=[pc])])
        g = MoveGroup.Goal(request=req)
        g.planning_options.plan_only = False
        h = self.wait(self.move.send_goal_async(g))
        r = self.wait(h.get_result_async(), timeout=180).result
        traj = r.planned_trajectory.joint_trajectory
        final = dict(zip(traj.joint_names, traj.points[-1].positions)) if traj.points else {}
        return r.error_code.val, final


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=10)
    ap.add_argument("--seed", type=int, default=11)
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--export", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    ex = json.load(open(a.export))
    T_sam_bf = np.array(ex["T_sam_base_footprint"])
    sim = RemoteAPIClient(port=a.port).require("sim")
    sam = sim.getObject(ex["robot"])
    wrist_h = {s: [h for h in sim.getObjectsInTree(sam, sim.sceneobject_joint)
                   if sim.getObjectAlias(h, 0) == f"{s}WristYaw"][0] for s in "LR"}

    def real_wrist(s):
        Ts = np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        p = np.array(sim.getObjectPosition(wrist_h[s], sim.handle_world) + [1.0])
        return (kin.inv(Ts @ T_sam_bf) @ p)[:3]

    rclpy.init()
    node = Check()
    exe = SingleThreadedExecutor()
    exe.add_node(node)
    th = threading.Thread(target=exe.spin, daemon=True)
    th.start()
    node.move.wait_for_server(timeout_sec=30)
    node.valid.wait_for_service(timeout_sec=30)
    node.fk.wait_for_service(timeout_sec=30)
    time.sleep(1)
    # brazos a la postura de reposo de SAM (la de Pepper choca la mano con la pelvis), sin MoveIt
    import yaml
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
    for ctrl, g in (("LeftArm", "left_arm"), ("RightArm", "right_arm")):
        ac = ActionClient(node, FollowJointTrajectory, f"/pepper/{ctrl}_controller/follow_joint_trajectory")
        ac.wait_for_server(timeout_sec=10)
        tr = JointTrajectory(joint_names=list(rest[g]), points=[JointTrajectoryPoint(
            positions=[float(v) for v in rest[g].values()], time_from_start=Duration(sec=2))])
        h = node.wait(ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr)))
        node.wait(h.get_result_async())
    time.sleep(0.5)
    # la mesa de la escena (si existe) también en la escena de planificación
    try:
        sim.getObject("/mesa")
        import camera_check as CC
        CC.add_table(node)
        print("mesa en la escena de planificación")
    except Exception as e:  # noqa: BLE001
        print("sin mesa:", e)
    rng = np.random.default_rng(a.seed)
    rows = []
    for s, group, link in (("L", "left_arm", "l_wrist"), ("R", "right_arm", "r_wrist")):
        k = tries = 0
        while k < a.n and tries < 50 * a.n:
            tries += 1
            q = {}
            for j in ARM:
                v = rng.uniform(*RANGE_L[j])
                q[f"{s}{j}"] = -v if s == "R" and j in MIRROR else v
            if not node.is_valid(q, group):
                continue
            target = node.fk_pos(q, link)
            t0 = time.monotonic()
            code, final = node.go(group, link, target)
            wall = time.monotonic() - t0
            time.sleep(0.5)
            real = real_wrist(s)
            with node.lock:
                js = dict(node.js)
            jerr = max((abs(js[n] - v) for n, v in final.items()), default=float("nan"))
            e = float(np.linalg.norm(real - target))
            planned = node.fk_pos(final, link) if final else None
            ee = float(np.linalg.norm(real - planned)) if planned is not None else float("nan")
            rows.append({"brazo": s, "k": k, "code": code, "target": target.tolist(), "real": real.tolist(),
                         "planned": planned.tolist() if planned is not None else None,
                         "err_mm": 1000 * e, "err_ejecucion_mm": 1000 * ee,
                         "err_junta_max_deg": math.degrees(jerr), "wall_s": wall})
            print(f"{group:9s} {k:2d} código {code:3d}  real↔meta {1000 * e:6.1f} mm  real↔planificado "
                  f"{1000 * ee:5.1f} mm  junta máx {math.degrees(jerr):5.2f}°  {wall:5.1f} s")
            k += 1
    summary = {}
    for s in "LR":
        rs = [r for r in rows if r["brazo"] == s]
        ok = [r for r in rs if r["code"] == 1]
        e = [r["err_mm"] for r in ok]
        x = [r["err_ejecucion_mm"] for r in ok]
        summary[s] = {"metas": len(rs), "exitosas": len(ok),
                      "meta_mm_mediana": float(np.median(e)) if e else None, "meta_mm_max": max(e) if e else None,
                      "ejecucion_mm_mediana": float(np.median(x)) if x else None, "ejecucion_mm_max": max(x) if x else None}
        if ok:
            print(f"brazo {s}: {len(ok)}/{len(rs)} exitosas; real↔meta mediana {np.median(e):.1f} mm (máx {max(e):.1f}); "
                  f"real↔planificado mediana {np.median(x):.1f} mm (máx {max(x):.1f})")
        else:
            print(f"brazo {s}: 0/{len(rs)} exitosas")
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump({"resumen": summary, "metas": rows}, open(os.path.join(a.out, "report.json"), "w"), indent=1)
    exe.shutdown()
    th.join(timeout=2)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
