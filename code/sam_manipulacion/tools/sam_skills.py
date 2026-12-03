#!/usr/bin/env python3
"""Acciones de SAM para el árbol de comportamiento (bt_clean.py): goto, perceive, pickup, drop_in_bin, home.

Son las mismas acciones del modo automático de teleop_demo.py (--auto, --basurero), sacadas de su main() para que
reciban el objeto y la mano en cada llamada: un solo proceso maneja las dos manos y varios objetos. teleop_demo.py
no cambia (las demostraciones y sus pruebas siguen igual).

Necesita la pila de levantar_gui.sh (CoppeliaSim con una escena de banco, puente, move_group). Por ahora la
percepción usa la pose REAL de los objetos (ground truth); el detector se conecta después.
"""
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
from control_msgs.action import FollowJointTrajectory
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sam_manipulacion import agarre as A  # noqa: E402
from sam_manipulacion import kin  # noqa: E402
import build_house_manip as BH  # noqa: E402
import camera_check as CC  # noqa: E402
import demo_gmm as DG  # noqa: E402
import pick_check as PC  # noqa: E402
from teleop_demo import BASE, BASE_ALTO, LIFT, mirror, unmirror  # noqa: E402

# objetos que SAM sabe recoger y su modelo (GMM de demostraciones) por lugar; el lado del modelo se espeja si hace falta
MODELS = {
    ("banana", "mesa_cocina"): "grasp_demo_gmm_d525.json",       # 5/10 derecha, 5/6 izquierda (espejo)
    ("botella_delgada", "mesa_cocina"): "grasp_demo_gmm_botella.json",   # 9/10 derecha, 5/5 izquierda (espejo)
    ("banana", "sofa"): "grasp_demo_gmm_sofa.json",              # 8/10 derecha
}
BINS = {"R": "basurero_der", "L": "basurero_izq"}
# clase del detector (capa geométrica, percepcion.classify) → objeto que SAM sabe recoger
KINDS = {"platano": "banana", "botella_de_pie": "botella_delgada"}


def angle(Ra, Rb):
    return math.degrees(math.acos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


class Sam:
    def __init__(self, place="mesa_cocina", port=23000, out_dir=None, photos=True, seed=0):
        self.place, self.PL = place, BH.PLACES[place]
        self.low = self.PL.get("modo") == "abajo"
        self.out_dir = out_dir or os.path.join(os.path.dirname(PKG), "results", "sam", "bt", place)
        os.makedirs(self.out_dir, exist_ok=True)
        self.photos = photos
        self.rng = np.random.default_rng(seed)
        ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
        self.rest = yaml.safe_load(open(os.path.join(PKG, "config", "arm_postures.yaml")))["arms_down"]
        urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
        self.G = A.Grasp(PKG, urdf)
        self.IK = {s: A.ArmIK(urdf, s) for s in "RL"}
        self.names = {s: A.arm_joints(s) for s in "RL"}
        self.sim = RemoteAPIClient(port=port).require("sim")
        self.sam = self.sim.getObject(ex["robot"])
        self.T_sbf = np.array(ex["T_sam_base_footprint"])
        self.motors = {n: self.sim.getObject(f"/Sam/{n}", {"noError": True}) for n in ("rightMotor", "leftMotor")}
        rclpy.init()
        self.node = PC.Pick()
        self.exe = MultiThreadedExecutor(num_threads=3)
        self.exe.add_node(self.node)
        threading.Thread(target=self.exe.spin, daemon=True).start()
        from rclpy.action import ActionClient
        from moveit_msgs.action import MoveGroup
        self.node.mg = ActionClient(self.node, MoveGroup, "move_action")
        self.node.mg.wait_for_server(timeout_sec=30)
        from std_msgs.msg import String
        self.det = None                       # último mensaje del detector (/sam/objetos)
        self.node.create_subscription(String, "/sam/objetos", self._det_cb, 5)
        self.head = ActionClient(self.node, FollowJointTrajectory, "/pepper/Head_controller/follow_joint_trajectory")
        self.use_detector = True
        surf = CC.surface(self.sim, self.T_w_bf())
        surf["grosor"] = self.PL.get("grosor")
        CC.add_table(self.node, surf)
        time.sleep(1.0)
        # estado: torso compartido; por mano, preforma, postura, cierre y el objeto que maneja (para el TCP)
        self.lean, self.knee = (self.PL["posturas"][1] if self.low else (-0.15, 0.0))
        f_pb = os.path.join(PKG, "config", f"pose_base_{place}.json")
        self.pose_base = json.load(open(f_pb)) if os.path.exists(f_pb) else None
        if self.pose_base:
            self.lean, self.knee = self.pose_base["HipPitch"], self.pose_base["KneePitch"]
        f_rt = os.path.join(PKG, "config", f"ruta_inicial_{place}.json")     # ruta enseñada (teleop_demo, + y _)
        self.route = json.load(open(f_rt))["puntos"] if os.path.exists(f_rt) else []
        self.hand = {s: {"pre": "preforma_pinza", "post": "pinza", "cierre": 0.0, "obj": "banana"} for s in "RL"}
        self.active = None                     # mano que trabaja: la otra cuelga (hang)
        self.z_rest = {}                       # altura de reposo de cada objeto (para medir si subió)
        self.trial = 0
        self.log = open(os.path.join(self.out_dir, "acciones.jsonl"), "a")

    # ---------------------------------------------------------------- geometría
    def T_w_bf(self):
        M = np.array(self.sim.getObjectMatrix(self.sam, self.sim.handle_world)).reshape(3, 4)
        return np.vstack([M, [0, 0, 0, 1]]) @ self.T_sbf

    def T_obj(self, name):
        """pose del objeto en base_footprint (con `agarre_local` como origen)"""
        h = self.sim.getObject(f"/{name}")
        Tb = kin.inv(self.T_w_bf()) @ np.vstack([np.array(self.sim.getObjectMatrix(h, self.sim.handle_world))
                                                 .reshape(3, 4), [0, 0, 0, 1]])
        Tb[:3, 3] = Tb[:3, 3] + Tb[:3, :3] @ np.array(BH.OBJECTS[name].get("agarre_local", [0, 0, 0]))
        return Tb

    def width(self, name):
        o = BH.OBJECTS[name]
        return o.get("ancho_agarre", min(o["size"]))

    def hand_q(self, s):
        h = self.hand[s]
        a_, b_ = self.G.joints(h["pre"], s), self.G.joints(h["post"], s)
        return {k: a_[k] + h["cierre"] * (b_[k] - a_[k]) for k in b_}

    def tcp(self, s):
        h = self.hand[s]
        return self.G.contact(h["post"], s, self.width(h["obj"]), pre=h["pre"])[0]

    @staticmethod
    def ctrl(s):
        return ("RightArm", "RightHand") if s == "R" else ("LeftArm", "LeftHand")

    # ---------------------------------------------------------------- movimiento básico
    def fire(self, ctrl, jn, pts, dt):
        tr = JointTrajectory(joint_names=list(jn))
        for k_, q_ in enumerate(pts, 1):
            t_ = k_ * dt
            tr.points.append(JointTrajectoryPoint(positions=[float(v) for v in q_],
                                                  time_from_start=Duration(sec=int(t_), nanosec=int(t_ % 1 * 1e9))))
        self.node.ac[ctrl].send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))

    def send_hand(self, s, t=0.5, wait=False):
        q_ = self.hand_q(s)
        if wait:
            self.node.move(self.ctrl(s)[1], q_, t)
        else:
            self.fire(self.ctrl(s)[1], list(q_), [list(q_.values())], t)

    def pelvis(self):
        self.node.move("Pelvis", {"HipRoll": 0.0, "HipPitch": self.lean, "KneePitch": self.knee}, 1.0)
        if self.active:                    # el brazo libre vuelve a colgar vertical con la nueva inclinación
            self.hang("L" if self.active == "R" else "R")

    def rest_q(self, s):
        g = "right_arm" if s == "R" else "left_arm"
        return {n: v - (self.lean if n.endswith("ShoulderPitch") else 0.0) for n, v in self.rest[g].items()}

    def hang(self, s):
        """brazo `s` colgando (reposo vertical; pedido de Ervin: el brazo que no trabaja siempre cuelga). Cerca del
        reposo, trayectoria directa sin esperar; lejos (p. ej. en la pose base), con MoveIt (evita la mesa)."""
        q = self.rest_q(s)
        cur = self.node.joints()
        if max(abs(cur[n] - v) for n, v in q.items()) > 0.3:
            self.arm_rest(s)
        else:
            self.fire(self.ctrl(s)[0], list(q), [list(q.values())], 0.8)

    def arm_state(self, s):
        q = self.node.joints()
        return q, [q[n] for n in self.names[s]]

    def pose_now(self, s):
        q, x0 = self.arm_state(s)
        T = self.IK[s].fk(x0, q)
        return T[:3, :3] @ self.tcp(s) + T[:3, 3], T[:3, :3]

    def solve(self, s, p, R):
        q, x0 = self.arm_state(s)
        q = {**q, "HipPitch": self.lean, "KneePitch": self.knee}
        kw = dict(up_axis=1, up_vec=R[:, 1], R_des=R, up_tol=math.pi, pos_tol=0.012, axis_perp=None)
        x, info = self.IK[s].solve(q, self.tcp(s), p, seeds=0, seed_x=x0, **kw)
        for w in (0.3, 0.03):
            if x is not None:
                break
            x, info = self.IK[s].solve(q, self.tcp(s), p, seeds=0, seed_x=x0, **{**kw, "w_R": w})
        return x

    def go(self, s, p, R, t=0.3):
        x = self.solve(s, p, R)
        if x is None:
            return False
        self.fire(self.ctrl(s)[0], self.names[s], [list(x.values())], t)
        return True

    def raise_hand(self, s):
        """subir la mano en vertical (10, 6 o 3 cm, lo que alcance): no barrer la zona de los objetos"""
        p_, R_ = self.pose_now(s)
        for dz in (0.10, 0.06, 0.03):
            if self.go(s, p_ + [0, 0, dz], R_, 0.8):
                time.sleep(1.0)
                return

    # ---------------------------------------------------------------- escena (preparación de la prueba)
    def place_object(self, name, s):
        """al azar en la zona de la mano `s` (derecha y < 0, izquierda y > 0), como teleop_demo.place_object"""
        sim, o = self.sim, BH.OBJECTS[name]
        sgn = -1 if s == "R" else 1
        Tw = self.T_w_bf()
        yaw_w = math.atan2(Tw[1, 0], Tw[0, 0])
        zx, zy = (self.PL["zona"]["x"], self.PL["zona"]["y"]) if "zona" in self.PL else ((0.08, 0.12), (0.08, 0.25))
        if self.low and o["size"][2] > 0.08:
            zx = (0.10, 0.14)
        x, y = self.PL["E"] + self.rng.uniform(*zx), sgn * self.rng.uniform(*zy)
        r_ = -sgn * self.rng.uniform(-0.2, 0.6) if name == "banana" else self.rng.uniform(-0.5, 0.5)
        p = Tw @ np.array([x, y, 0, 1.0])
        h = sim.getObject(f"/{name}")
        if sim.getProperty(h, "dynamicFlag") == 0:        # perdió la dinámica (se cayó): copia nueva
            new = sim.copyPasteObjects([h], 0)[0]
            sim.removeObjects([h])
            sim.setObjectAlias(new, name)
            h = new
        sim.setObjectParent(h, -1, True)
        sim.setObjectInt32Param(h, sim.shapeintparam_static, 0)
        sim.setObjectInt32Param(h, sim.shapeintparam_respondable, 1)
        sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], self.PL["top"] + o["size"][2] / 2 + 0.002])
        sim.setObjectOrientation(h, sim.handle_world, [0, 0, yaw_w + r_])
        sim.resetDynamicObject(h)

    def clear_others(self, keep):
        """los objetos que no son de la prueba: al fondo de la mesa (o al piso, detrás de SAM, en lugares bajos)"""
        sim = self.sim
        Tw = self.T_w_bf()
        yaw_w = math.atan2(Tw[1, 0], Tw[0, 0])
        k = 0
        for name, oc in BH.OBJECTS.items():
            h = sim.getObject(f"/{name}", {"noError": True})
            if name in keep or h == -1:
                continue
            if self.PL.get("aparte") == "piso":
                p, z0 = Tw @ np.array([-0.55 - 0.15 * (k % 2), -0.1 + 0.2 * (k // 2), 0, 1.0]), 0.0
            else:
                p, z0 = Tw @ np.array([0.78 + 0.12 * (k % 2), -0.55 + 0.16 * (k // 2), 0, 1.0]), self.PL["top"]
            sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], z0 + oc["size"][2] / 2 + 0.003])
            sim.setObjectOrientation(h, sim.handle_world, [0, 0, yaw_w])
            sim.resetDynamicObject(h)
            k += 1

    def setup(self, layout):
        """layout: {objeto: mano}; deja los demás aparte, brazos en reposo, torso, y coloca cada objeto en la zona de
        su mano"""
        self.clear_others(set(layout))
        for s in "RL":
            self.arm_rest(s)
        self.pelvis()
        for name, s in layout.items():
            self.place_object(name, s)
        time.sleep(1.0)
        for name in layout:
            self.z_rest[name] = float(self.T_obj(name)[2, 3])

    def arm_rest(self, s):
        """brazo colgando. Desde la pose base (mano sobre la mesa) MoveIt no encontraba plan (las yemas quedan a
        1,5 cm del tablero) y el brazo se quedaba extendido: se baja por la ruta enseñada AL REVÉS (pose base →
        puntos de paso → reposo), en juntas; sin ruta, MoveIt."""
        cur = self.node.joints()
        far = max(abs(cur[n] - v) for n, v in self.rest_q(s).items()) > 0.3
        if self.route and far:                   # lejos del reposo (en la pose base o cerca): por la ruta inversa
            pts = [mirror(dict(w), s) for w in reversed(self.route)] + [self.rest_q(s)]
            names = self.names[s]
            self.node.traj(self.ctrl(s)[0], names, [[w[n] for n in names] for w in pts], 1.5)
            return
        code = CC.to_rest(self.node, "right_arm" if s == "R" else "left_arm", self.rest_q(s))
        if code != 1:
            self._log("arm_rest", side=s, moveit_error=code)

    # ---------------------------------------------------------------- acciones del árbol
    def goto(self, place):
        """ir al lugar. En los bancos SAM ya está frente al mueble: sólo se comprueba (la navegación con Nav2 en la
        casa entra después)"""
        ok = place == self.place
        self._log("goto", place=place, ok=ok)
        return ok

    def _det_cb(self, m):
        d = json.loads(m.data)
        d["t_rx"] = time.time()
        self.det = d

    def look_at_workspace(self):
        """la cabeza mira la zona de los objetos (frente al robot, sobre la superficie); después el detector la
        centra en el objeto más cercano (su «mirada»)"""
        from trajectory_msgs.msg import JointTrajectory as JT, JointTrajectoryPoint as JTP
        self.node.tgt.publish(__import__("std_msgs.msg", fromlist=["String"]).String(data=""))
        q = {**self.node.joints(), "HipPitch": self.lean, "KneePitch": self.knee}
        # cámara de cerca inclinada 0,5 rad: pitch de la cabeza = ángulo hacia el punto − 0,5, con la cabeza a ~1,15 m
        head_z = 1.15 + 0.4 * self.lean
        tgt = np.array([self.PL["E"] + 0.10, 0.0, self.PL["top"]])
        pitch = float(np.clip(math.atan2(head_z - tgt[2], tgt[0]) - 0.5, -0.6, 0.6))
        tr = JT(joint_names=["HeadYaw", "HeadPitch"], points=[JTP(positions=[0.0, pitch],
                                                                  time_from_start=Duration(sec=1))])
        self.head.wait_for_server(timeout_sec=5)
        self.head.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
        time.sleep(2.0)

    def _T_from_det(self, o, name):
        """pose del objeto (base_footprint, como T_obj: origen en `agarre_local`) a partir de una detección"""
        top = self.det["superficie"]["top"] if self.det.get("superficie") else self.PL["top"]
        z = top + BH.OBJECTS[name]["size"][2] / 2
        T = np.eye(4)
        T[:3, 3] = [o["grasp"][0], o["grasp"][1], z]
        if name == "banana":
            # eje largo detectado = y local de la banana; +x local apunta hacia las puntas (el arco se comba hacia +x):
            # el centro de la caja envolvente queda de ese lado del punto de agarre (centro del arco)
            ax = np.array([math.cos(o["yaw"]), math.sin(o["yaw"])])
            px = np.array([ax[1], -ax[0]])
            if (np.array(o["center"][:2]) - np.array(o["grasp"][:2])) @ px < 0:
                px = -px
            yaw = math.atan2(px[1], px[0])
            T[:3, :3] = kin.axis_angle([0, 0, 1], yaw)[:3, :3]
        return T

    def _ask(self, kind):
        from std_msgs.msg import String
        self.node.tgt.publish(String(data=kind))

    def perceive(self, wait=15.0, frames=3):
        """objetos recogibles sobre la superficie, con la mano que les toca (y < 0 derecha) y su pose. Con el
        detector: por cada clase conocida le pide al detector que la centre con la mirada (/sam/objetivo) y, cuando
        está «estable», promedia `frames` mediciones del objetivo. Sin detector: la pose real."""
        if not self.use_detector:
            return self.perceive_truth()
        self.look_at_workspace()
        found = []
        for kind, name in KINDS.items():
            self._ask(kind)
            t0, meas, last = time.time(), [], None
            while time.time() < t0 + wait and len(meas) < frames:
                d = self.det
                if (d and d is not last and time.time() - d["t_rx"] < 1.0 and d.get("objetivo_pedido") == kind
                        and d.get("estable") and d.get("objetivo") is not None):
                    last = d
                    o = d["objetos"][d["objetivo"]]
                    if self.PL["E"] < o["grasp"][0] < self.PL["E"] + 0.35 and abs(o["grasp"][1]) < 0.40:
                        meas.append(o)
                time.sleep(0.1)
            if not meas:
                continue
            o = dict(meas[-1])
            o["grasp"] = np.mean([m["grasp"] for m in meas], axis=0).tolist()
            o["center"] = np.mean([m["center"] for m in meas], axis=0).tolist()
            T = self._T_from_det(o, name)
            Tt = self.T_obj(name)                      # sólo para medir el error (no se usa para actuar)
            dyaw = math.degrees(math.atan2(T[1, 0], T[0, 0]) - math.atan2(Tt[1, 0], Tt[0, 0]))
            dyaw = (dyaw + 180) % 360 - 180
            found.append({"name": name, "side": "R" if T[1, 3] < 0 else "L", "kind": kind, "frames": len(meas),
                          "xy": [round(float(T[0, 3]), 3), round(float(T[1, 3]), 3)], "T": T.tolist(),
                          "err_mm": round(1000 * float(np.linalg.norm(T[:2, 3] - Tt[:2, 3]))),
                          "err_yaw_deg": None if BH.OBJECTS[name].get("simetrico") else round(dyaw)})
        self._ask("")
        self._log("perceive", detector=True, objects=[{k: v for k, v in f.items() if k != "T"} for f in found])
        return found

    def perceive_truth(self):
        """pose REAL de los objetos (ground truth): para comparar con el detector"""
        found = []
        for (name, place) in MODELS:
            if place != self.place or self.sim.getObject(f"/{name}", {"noError": True}) == -1:
                continue
            T = self.T_obj(name)
            on_surface = abs(T[2, 3] - (self.PL["top"] + BH.OBJECTS[name]["size"][2] / 2)) < 0.05
            in_reach = self.PL["E"] < T[0, 3] < self.PL["E"] + 0.30 and abs(T[1, 3]) < 0.35
            if on_surface and in_reach:
                found.append({"name": name, "side": "R" if T[1, 3] < 0 else "L", "T": T.tolist(),
                              "xy": [round(float(T[0, 3]), 3), round(float(T[1, 3]), 3)]})
        self._log("perceive", detector=False, objects=[{k: v for k, v in f.items() if k != "T"} for f in found])
        return found

    def home(self, s, name=None):
        """pose base de la mano `s` (mano abierta, brazo extendido sobre su zona), como teleop_demo.base_pose"""
        if name:
            self.hand[s]["obj"] = name
        self.active = s
        self.hang("L" if s == "R" else "R")
        tall = BH.OBJECTS[self.hand[s]["obj"]]["size"][2] > 0.08
        base_q = BASE_ALTO if (tall and not self.low) else BASE
        if self.pose_base:
            base_q = unmirror(self.pose_base["brazo"], self.pose_base["lado"])
        self.hand[s]["cierre"] = 0.0
        self.send_hand(s, 0.8, wait=True)
        jn = self.node.joints()
        if abs(jn.get("HipPitch", 0) - self.lean) > 0.02 or abs(jn.get("KneePitch", 0) - self.knee) > 0.02:
            self.pelvis()
            time.sleep(1.0)
        pts = []
        if self.pose_now(s)[0][2] < self.PL["top"] + 0.03 and self.route:   # ruta enseñada por Ervin
            pts += [dict(w) for w in self.route]
        elif self.pose_now(s)[0][2] < self.PL["top"] + 0.03:    # mano a la altura de la mesa o más abajo: por el costado
            down = {**BASE, "RShoulderPitch": 1.45 - self.lean, "RShoulderRoll": -0.1, "RElbowRoll": 0.1}
            side = {**down, "RShoulderRoll": -1.3}
            pts += [down, side, {**side, "RShoulderPitch": 0.0}]
        elif self.low:
            self.raise_hand(s)
        else:
            pts += [{**base_q, "RShoulderPitch": base_q["RShoulderPitch"] - 0.25}]
        pts += [base_q]
        pts = [mirror(w, s) for w in pts]
        names = self.names[s]
        self.node.traj(self.ctrl(s)[0], names, [[w[n] for n in names] for w in pts], 1.5)
        t0 = self.sim.getSimulationTime()
        bq = mirror(base_q, s)
        while True:
            err = max(abs(bq[n] - v) for n, v in zip(names, self.arm_state(s)[1]))
            if err < 0.03 or self.sim.getSimulationTime() > t0 + 6.0:
                break
            time.sleep(0.1)
        self._log("home", side=s, err_rad=round(err, 3))
        return err < 0.05

    def _plan(self, s, pg, Rg):
        """juntas: punto alto (14/10/6/4 cm), 6 cm y el agarre, con la orientación pedida (≤ 20°); como
        teleop_demo.run_auto.plan"""
        IK, names = self.IK[s], self.names[s]
        q = {**self.node.joints(), "HipPitch": self.lean, "KneePitch": self.knee}
        kw = dict(up_axis=1, up_vec=Rg[:, 1], R_des=Rg, up_tol=math.pi, pos_tol=0.008, axis_perp=None)
        seed, out = self.arm_state(s)[1], []
        alto = None
        for up in (PC.PRE_UP + 0.08, 0.10, PC.PRE_UP, 0.04):
            x, _ = IK.solve(q, self.tcp(s), pg + [0, 0, up], seeds=4, seed_x=seed, **kw)
            if x is not None:
                alto = up
                break
        if alto is None:
            return None
        for pp in [pg + [0, 0, u] for u in sorted({alto, min(alto, PC.PRE_UP)}, reverse=True)] + [pg]:
            x = None
            for sd, w in ((0, 1.0), (4, 1.0), (0, 0.3)):
                x, _ = IK.solve(q, self.tcp(s), pp, seeds=sd, seed_x=seed, **{**kw, "w_R": w})
                if x is not None:
                    break
            if x is None:
                return None
            if angle(IK.fk(list(x.values()), q)[:3, :3], Rg) > 20:
                return None
            out.append([x[n] for n in names])
            seed = out[-1]
        if len(out) == 2:
            out = [out[0]] + out
        return out

    def pickup(self, name, s, T=None):
        """agarre aprendido de demostraciones: muestrea el GMM del objeto en este lugar (espejado para la otra mano)
        hasta uno alcanzable, se acerca en juntas, cierra (bajando 3 cm si el objeto es bajo), levanta 6 cm y mide si
        lo sostiene. True si sostiene."""
        from scipy.spatial.transform import Rotation
        model = json.load(open(os.path.join(PKG, "config", MODELS[(name, self.place)])))
        o = BH.OBJECTS[name]
        bajar = 0.0 if o["size"][2] > 0.08 else 0.03
        self.trial += 1
        h = self.hand[s]
        h.update(obj=name, pre="preforma_pinza", cierre=0.0)
        # pose del objeto: la percibida (T, del detector) si viene; si no, la real
        To = np.array(T) if T is not None else self.T_obj(name)
        self.z_rest.setdefault(name, float(self.T_obj(name)[2, 3]))   # (sólo para medir si subió)
        Tf = np.eye(4)
        Tf[:3, :3], Tf[:3, 3] = DG.flat(To, o.get("simetrico", False)), To[:3, 3]
        js = th = None
        for ks in range(30):
            th = DG.sample(model, self.rng, 1.0, lado=s)
            h["post"], self.lean, self.knee = th["postura"], th["lean"], th.get("knee", self.knee)
            Trel = np.eye(4)
            Trel[:3, :3] = Rotation.from_rotvec([th["rx"], th["ry"], th["rz"]]).as_matrix()
            Trel[:3, 3] = [th["px"], th["py"], th["pz"]]
            Tg = Tf @ Trel
            pg, Rg = Tg[:3, 3], Tg[:3, :3]
            js = self._plan(s, pg, Rg)
            if js is not None:
                break
        if js is None:
            self._log("pickup", obj=name, side=s, held=False, why="no reachable sample", samples=30)
            return False
        self.pelvis()
        time.sleep(0.8)
        arm, names = self.ctrl(s)[0], self.names[s]
        xhi, xpre, xg = map(np.array, js)
        self.node.traj(arm, names, [list(xhi)], 1.5)
        self.node.traj(arm, names, [list(xpre)], 1.0)
        time.sleep(0.5)
        self.node.traj(arm, names, [list(xpre + (xg - xpre) * t_) for t_ in np.linspace(1 / 12, 1, 12)], 0.3)
        time.sleep(0.8)
        self.snap(f"{self.trial:02d}_{name}_1_arrive", To[:3, 3])
        pa, Ra = self.pose_now(s)
        err_mm, err_deg = 1000 * float(np.linalg.norm(pa - pg)), angle(Ra, Rg)
        time.sleep(0.6)
        for k2, c_ in enumerate(np.linspace(0.1, th["cierre"], 10)):      # cierre gradual (bajando si toca)
            h["cierre"] = float(c_)
            self.send_hand(s, 0.3)
            if bajar > 0:
                self.go(s, pg + [0, 0, -bajar * min(1.0, (k2 + 1) / 6)], Rg, 0.3)
            time.sleep(0.35)
        time.sleep(0.8)
        p, R = self.pose_now(s)
        for k in (1, 2, 3):                                                 # levantar 6 cm
            self.go(s, p + [0, 0, LIFT * k / 3], R, 0.5)
            time.sleep(0.6)
        t0 = self.sim.getSimulationTime()
        while self.sim.getSimulationTime() < t0 + 2.0:
            time.sleep(0.05)
        rise = float(self.T_obj(name)[2, 3] - self.z_rest[name])
        held = rise >= 0.7 * LIFT
        self.snap(f"{self.trial:02d}_{name}_2_lifted", self.T_obj(name)[:3, 3])
        self._log("pickup", obj=name, side=s, held=held, rise_mm=round(1000 * rise), samples=ks + 1,
                  arrive_err_mm=round(err_mm), arrive_err_deg=round(err_deg), lean=round(self.lean, 2),
                  knee=round(self.knee, 2), theta=th)
        return held

    def release(self, s):
        """abrir la mano y subirla 6 cm (después de un agarre fallido, antes de volver a la pose base)"""
        self.hand[s]["cierre"] = 0.0
        self.send_hand(s, 0.6, wait=True)
        p, R = self.pose_now(s)
        self.go(s, p + [0, 0, 0.06], R, 0.6)
        time.sleep(0.8)

    def is_held(self, name):
        return name in self.z_rest and self.T_obj(name)[2, 3] - self.z_rest[name] >= 0.7 * LIFT

    # -------- basurero: la base gira y avanza (como teleop_demo.drop_in_bin)
    def _turn_base(self, dpsi, t_total=4.0):
        sim = self.sim
        M0 = np.vstack([np.array(sim.getObjectMatrix(self.sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        piv = (self.T_w_bf() @ np.array([*BH.GIRO["pivote"], 0, 1.0]))[:3]
        w0 = {n: sim.getJointPosition(h) for n, h in self.motors.items() if h != -1}
        n_ = max(2, int(abs(dpsi) / math.radians(1.5)))
        for k in range(1, n_ + 1):
            ang = dpsi * k / n_
            Rz = np.eye(4)
            Rz[:2, :2] = [[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]]
            Tp, Tm = np.eye(4), np.eye(4)
            Tp[:3, 3], Tm[:3, 3] = piv, -piv
            sim.setObjectMatrix(self.sam, sim.handle_world, (Tp @ Rz @ Tm @ M0)[:3, :].reshape(-1).tolist())
            roll = ang * 0.1655 / 0.0975
            for n, h in self.motors.items():
                if h != -1:
                    sim.setJointPosition(h, w0[n] + (roll if n == "rightMotor" else -roll))
            time.sleep(t_total / n_)
        return M0

    def _drive_base(self, dist, t_total=3.0):
        sim = self.sim
        M0 = np.vstack([np.array(sim.getObjectMatrix(self.sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        ex_ = self.T_w_bf()[:3, 0]
        w0 = {n: sim.getJointPosition(h) for n, h in self.motors.items() if h != -1}
        n_ = max(2, int(abs(dist) / 0.008))
        for k in range(1, n_ + 1):
            M = M0.copy()
            M[:3, 3] += ex_ * dist * k / n_
            sim.setObjectMatrix(self.sam, sim.handle_world, M[:3, :].reshape(-1).tolist())
            for n, h in self.motors.items():
                if h != -1:
                    sim.setJointPosition(h, w0[n] + dist * k / n_ / 0.0975)
            time.sleep(t_total / n_)

    def _ik_sym(self, s, q, p, seed):
        """IK del basurero (transporte y suelta) SIEMPRE con el brazo derecho: para la izquierda se resuelve el punto
        reflejado (y → −y) y se espejan las juntas. Resolviendo la izquierda por su cuenta, con la orientación libre,
        la mano soltaba con la palma de lado y los dedos hacia el cuerpo (2026-11-26, observación de Ervin)."""
        pr = np.array([p[0], p[1] if s == "R" else -p[1], p[2]])
        seed_r = seed if s == "R" else [unmirror(dict(zip(self.names["L"], seed)), "L")[n] for n in self.names["R"]]
        h = self.hand[s]
        tcp_r = self.G.contact(h["post"], "R", self.width(h["obj"]), pre=h["pre"])[0]
        x, info = self.IK["R"].solve(q, tcp_r, pr, up_axis=1, up=self.G.up_sign("R"), up_tol=math.pi, seeds=4,
                                     seed_x=seed_r, pos_tol=0.012)
        if x is None:
            return None, info
        xr = [x[n] for n in self.names["R"]]
        if s == "R":
            return xr, info
        xl = mirror(dict(zip(self.names["R"], xr)), "L")
        return [xl[n] for n in self.names["L"]], info

    def _carry_pose(self, s, q):
        sg = -1 if s == "R" else 1
        seed = self.arm_state(s)[1]
        for p in ((0.20, 0.20, 0.82), (0.18, 0.22, 0.80), (0.22, 0.24, 0.80), (0.16, 0.26, 0.80), (0.20, 0.28, 0.78)):
            x, _ = self._ik_sym(s, q, np.array([p[0], sg * p[1], p[2]]), seed)
            if x is not None:
                return x
        return None

    def drop_in_bin(self, name, s):
        """con el objeto sostenido: subir, mano junto al cuerpo, RETROCEDER (lejos del borde de la mesa), girar la base
        hacia el basurero de ese lado, avanzar, soltar sobre su centro y comprobar que cayó adentro; volver por el mismo
        camino a la pose exacta de antes. True si cayó adentro."""
        sim, sg, arm, names = self.sim, (-1 if s == "R" else 1), self.ctrl(s)[0], self.names[s]
        self.raise_hand(s)
        lean0, knee0 = self.lean, self.knee
        self.lean, self.knee = 0.0, 0.0
        self.pelvis()
        time.sleep(1.0)
        q = {**self.node.joints(), "HipPitch": 0.0, "KneePitch": 0.0}
        xc = self._carry_pose(s, q)
        if xc is None:
            self._log("drop_in_bin", obj=name, side=s, inside=False, why="no carry pose")
            self.lean, self.knee = lean0, knee0
            return False
        self.node.traj(arm, names, [xc], 1.5)
        time.sleep(0.5)
        M0 = np.vstack([np.array(sim.getObjectMatrix(self.sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
        ang, av = BH.giro_con_retroceso(s)
        self._drive_base(-BH.RETROCESO)
        time.sleep(0.3)
        self._turn_base(ang)
        time.sleep(0.3)
        self._drive_base(av)
        time.sleep(0.5)
        self.lean = BH.GIRO["torso"]
        self.pelvis()
        time.sleep(1.0)
        hb = sim.getObject(f"/{BINS[s]}")
        cb = (kin.inv(self.T_w_bf()) @ np.r_[sim.getObjectPosition(hb, sim.handle_world), 1])[:3]
        q = {**self.node.joints(), "HipPitch": self.lean}
        # 3 cm más allá del centro (lejos del robot) y 4 cm más abajo: la banana (18 cm, sostenida por el medio) se
        # apoyaba en la pared cercana al soltarla y caía afuera (3 de 8 en las primeras corridas del árbol)
        # (objetos altos, como la botella de 18 cm, a la altura de siempre: 4 cm más abajo su base tocaba el borde y
        # se volcaba afuera); 5 cm hacia el fondo: la mano quedaba sobre la esquina cercana
        dz = -0.04 if BH.OBJECTS[name]["size"][2] < 0.08 else 0.0
        x, _ = self._ik_sym(s, q, np.array([cb[0] + 0.05, cb[1], BH.GIRO["suelta"][2] + dz]), xc)
        if x is None:
            x, _ = self._ik_sym(s, q, np.array([cb[0], cb[1], BH.GIRO["suelta"][2]]), xc)
        inside = False
        if x is not None:
            self.node.traj(arm, names, [x], 1.5)
            time.sleep(0.6)
            self.hand[s]["cierre"] = 0.0
            self.send_hand(s, 0.6, wait=True)
            time.sleep(1.5)
            Tb = kin.inv(self.T_w_bf()) @ np.vstack([np.array(sim.getObjectMatrix(hb, sim.handle_world)).reshape(3, 4),
                                                     [0, 0, 0, 1]])
            ob = kin.inv(Tb) @ np.r_[self.T_obj(name)[:3, 3], 1]
            half = BH.BIN["lado"] / 2 - BH.BIN["pared"]
            inside = bool(abs(ob[0]) < half and abs(ob[1]) < half and ob[2] < BH.BIN["alto"] / 2)
            self.snap(f"{self.trial:02d}_{name}_3_bin", Tb[:3, 3] + [0, 0, 0.05], top=True)
        self.node.traj(arm, names, [xc], 1.5)
        time.sleep(0.5)
        self.lean = 0.0
        self.pelvis()
        time.sleep(1.0)
        self._drive_base(-av)
        time.sleep(0.3)
        self._turn_base(-ang)
        time.sleep(0.3)
        self._drive_base(BH.RETROCESO)
        sim.setObjectMatrix(self.sam, sim.handle_world, M0[:3, :].reshape(-1).tolist())
        self.lean, self.knee = lean0, knee0
        self._log("drop_in_bin", obj=name, side=s, inside=inside)
        return inside

    # ---------------------------------------------------------------- evidencia
    def snap(self, tag, g, top=False):
        """foto del punto g (base_footprint) desde el frente y el costado (o desde arriba, para el basurero)"""
        if not self.photos:
            return
        from PIL import Image
        sim, Tw = self.sim, self.T_w_bf()
        g = np.asarray(g, float)
        side = 1 if g[1] > 0 else -1
        views = {"front": [g[0] + 0.40, g[1], g[2] + 0.14], "side": [g[0] + 0.05, g[1] + 0.30 * side, g[2] + 0.06]}
        if top:
            views = {"top": [g[0] + 0.12, g[1] + 0.05 * side, g[2] + 0.80]}
        out = os.path.join(self.out_dir, "fotos")
        os.makedirs(out, exist_ok=True)
        h = sim.createVisionSensor(1 | 2, [800, 600, 0, 0], [0.01, 3.0, math.radians(55), 0.1, 0, 0, 0, 0, 0, 0, 0])
        try:
            for vn, eye in views.items():
                e, t = (Tw @ np.r_[eye, 1])[:3], (Tw @ np.r_[g, 1])[:3]
                z = (t - e) / np.linalg.norm(t - e)
                x = np.cross([0, 0, 1.0], z)
                x /= np.linalg.norm(x)
                sim.setObjectMatrix(h, sim.handle_world, np.c_[-x, -np.cross(z, x), z, e].reshape(-1).tolist())
                sim.handleVisionSensor(h)
                img, res = sim.getVisionSensorImg(h)
                Image.frombytes("RGB", (res[0], res[1]), bytes(img)).save(os.path.join(out, f"{tag}_{vn}.png"))
        finally:
            sim.removeObjects([h])

    def _log(self, action, **kw):
        d = {"t": round(time.time(), 2), "sim_t": round(self.sim.getSimulationTime(), 2), "action": action, **kw}
        self.log.write(json.dumps(d) + "\n")
        self.log.flush()
        print(f"  [{action}] " + ", ".join(f"{k}={v}" for k, v in kw.items() if k != "theta"), flush=True)

    def shutdown(self):
        self.exe.shutdown()
        rclpy.try_shutdown()
