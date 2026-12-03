#!/usr/bin/env python3
"""Figuras de la PERCEPCIÓN (capa 1, geométrica): lo que ve la cámara de la cabeza y cómo se elige el objetivo.

Con CoppeliaSim (puerto 23000), el puente, move_group y el detector corriendo (tools/levantar_gui.sh):
  1. prepara la escena: brazo derecho a un costado (no tapa la mesa), banana en la zona de la mano derecha, botella en
     la de la izquierda, el resto de los objetos al fondo de la mesa;
  2. espera a que el detector centre la mirada en el objetivo («estable» en /sam/objetos);
  3. toma en el mismo instante la imagen RGB, la de profundidad y la nube de puntos de la cámara de la cabeza
     (depth_cerca) y repite, paso a paso, lo que hace el detector (percepcion.py), guardando una figura por paso.

    python3 sam_manipulacion/tools/percepcion_figuras.py --out results/sam/percepcion/cocina

Salida: 1_rgb_profundidad.png, 2_histograma_z.png, 3_nube_pasos.png (vista de arriba y de costado: nube cruda,
puntos del robot quitados, superficie, objetos agrupados), 4_objetivo.png (cajas orientadas, eje principal, punto de
agarre y objetivo elegido) y deteccion.json (objetos detectados frente a la pose real de la simulación).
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
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, "tools"))
from sam_manipulacion import kin  # noqa: E402
from sam_manipulacion import percepcion as PC  # noqa: E402
from sam_manipulacion.detector import ROBOT_PARTS, quat_mat, seg_dist, COLORS  # noqa: E402
import build_house_manip as BH  # noqa: E402

CAM = "/pepper/camera/depth_cerca"
# (x, y, rumbo) en base_footprint de los objetos de cada escena; los demás van al fondo de la mesa
ESCENAS = {"banana": {"banana": (0.35, -0.15, 0.2)}, "botella_izq": {"botella_delgada": (0.36, 0.13, 0.0)},
           "botella": {"botella_delgada": (0.36, -0.13, 0.0)},
           "ambos": {"banana": (0.33, -0.17, 0.2), "botella_delgada": (0.40, -0.02, 0.0)}}
# lugares bajos (sofá: apoyabrazos a |y| ≈ 0,25 m): la banana más al centro
ESCENAS_BAJOS = {"banana": {"banana": (0.33, -0.10, 0.2)}, "botella": {"botella_delgada": (0.38, -0.08, 0.0)},
                 "botella_izq": {"botella_delgada": (0.39, 0.12, 0.0)},
                 "ambos": {"banana": (0.33, -0.11, 0.2), "botella_delgada": (0.40, 0.06, 0.0)}}


class Cap(Node):
    def __init__(self):
        super().__init__("sam_percepcion_figuras")
        self.tfb = Buffer()
        TransformListener(self.tfb, self)
        self.last = {}
        self.det = None
        for topic, typ, key in ((f"{CAM}/depth/points", PointCloud2, "cloud"), (f"{CAM}/depth/image_raw", Image, "depth"),
                                (f"{CAM}/image_raw", Image, "rgb")):
            self.create_subscription(typ, topic, lambda m, k=key: self.last.__setitem__(k, m), 2)
        self.create_subscription(String, "/sam/objetos", lambda m: setattr(self, "det", json.loads(m.data)), 2)
        self.create_subscription(JointState, "/pepper/joint_states", lambda m: None, 2)
        self.ac = ActionClient(self, FollowJointTrajectory, "/pepper/RightArm_controller/follow_joint_trajectory")

    def tf(self, target, source, stamp):
        t = self.tfb.lookup_transform(target, source, stamp, timeout=rclpy.duration.Duration(seconds=1.0))
        tr = t.transform.translation
        return quat_mat(t.transform.rotation), np.array([tr.x, tr.y, tr.z])

    def traj_pelvis(self, q, dt=1.5):
        ac = ActionClient(self, FollowJointTrajectory, "/pepper/Pelvis_controller/follow_joint_trajectory")
        ac.wait_for_server(timeout_sec=10)
        tr = JointTrajectory(joint_names=list(q))
        tr.points.append(JointTrajectoryPoint(positions=[float(v) for v in q.values()],
                                              time_from_start=Duration(sec=int(dt), nanosec=int(dt % 1 * 1e9))))
        f = ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
        while not f.done():
            time.sleep(0.01)
        r = f.result().get_result_async()
        while not r.done():
            time.sleep(0.01)

    def arm(self, q, dt=2.0):
        self.ac.wait_for_server(timeout_sec=10)
        tr = JointTrajectory(joint_names=list(q))
        tr.points.append(JointTrajectoryPoint(positions=[float(v) for v in q.values()],
                                              time_from_start=Duration(sec=int(dt), nanosec=int(dt % 1 * 1e9))))
        f = self.ac.send_goal_async(FollowJointTrajectory.Goal(trajectory=tr))
        while not f.done():
            time.sleep(0.01)
        r = f.result().get_result_async()
        while not r.done():
            time.sleep(0.01)


def image_np(m):
    if m.encoding in ("32FC1",):
        return np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
    if m.encoding in ("16UC1", "mono16"):
        return np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000.0
    ch = 4 if m.encoding in ("rgba8", "bgra8") else 3
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, ch)[..., :3]
    return a[..., ::-1] if m.encoding.startswith("bgr") else a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=None, help="por defecto results/sam/percepcion/cocina_<escena>")
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--sin-preparar", action="store_true", help="no mover nada: fotografiar la escena tal como está")
    ap.add_argument("--stride", type=int, default=2, help="1 de cada `stride` píxeles (como el detector)")
    ap.add_argument("--escena", choices=list(ESCENAS), default="ambos")
    ap.add_argument("--lugar", default="mesa_cocina", choices=list(BH.PLACES), help="escena de banco cargada")
    a = ap.parse_args()
    pre = "cocina" if a.lugar == "mesa_cocina" else a.lugar
    a.out = a.out or os.path.join(os.path.dirname(PKG), "results", "sam", "percepcion", f"{pre}_{a.escena}")
    PL = BH.PLACES[a.lugar]
    os.makedirs(a.out, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    sim = RemoteAPIClient(port=a.port).require("sim")
    ex = json.load(open(os.path.join(PKG, "config", "sam_export.json")))
    sam = sim.getObject(ex["robot"])
    T_sbf = np.array(ex["T_sam_base_footprint"])

    def T_w_bf():
        return np.vstack([np.array(sim.getObjectMatrix(sam, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]]) @ T_sbf

    rclpy.init()
    node = Cap()
    exe = MultiThreadedExecutor(num_threads=3)
    exe.add_node(node)
    threading.Thread(target=exe.spin, daemon=True).start()
    time.sleep(1.0)

    # 1. escena
    top = PL["top"]
    if not a.sin_preparar:
        # torso derecho (inclinado, la cámara ve la base del robot y la toma por objetos) y brazo derecho al costado
        node.traj_pelvis({"HipRoll": 0.0, "HipPitch": 0.0, "KneePitch": 0.0})
        node.arm({"RShoulderPitch": 0.05, "RShoulderRoll": -1.3, "RElbowYaw": 0.0, "RElbowRoll": 0.3, "RWristYaw": 0.0})
        Tw = T_w_bf()
        yaw_w = math.atan2(Tw[1, 0], Tw[0, 0])
        # ESCENAS está escrito para la mesa de la cocina (borde a 0,25 m): se corre al borde del lugar
        esc = (ESCENAS_BAJOS if PL.get("modo") == "abajo" else ESCENAS)[a.escena]
        place = {n: (x - 0.25 + PL["E"], y, r) for n, (x, y, r) in esc.items()}
        k = 0
        for name, o in BH.OBJECTS.items():
            h = sim.getObject(f"/{name}", {"noError": True})
            if h == -1:
                continue
            if sim.getProperty(h, "dynamicFlag") == 0:      # objeto que perdió la dinámica: copia
                new = sim.copyPasteObjects([h], 0)[0]
                sim.removeObjects([h])
                sim.setObjectAlias(new, name)
                h = new
            x, y, r = place.get(name, (0.78 + 0.12 * (k % 2), -0.55 + 0.16 * (k // 2), 0.0) if PL.get("aparte") != "piso"
                                else (-0.55 - 0.15 * (k % 2), -0.1 + 0.2 * (k // 2), 0.0))
            z0 = top if name in place or PL.get("aparte") != "piso" else 0.0
            k += name not in place
            p = Tw @ np.array([x, y, 0, 1.0])
            sim.setObjectPosition(h, sim.handle_world, [p[0], p[1], z0 + o["size"][2] / 2 + 0.003])
            sim.setObjectOrientation(h, sim.handle_world, [0, 0, yaw_w + r])
            sim.resetDynamicObject(h)
    # 2. mirada estable
    t0 = time.time()
    while time.time() < t0 + 25 and not (node.det and node.det.get("estable")):
        time.sleep(0.2)
    time.sleep(1.0)
    det = node.det
    m, md, mr = node.last.get("cloud"), node.last.get("depth"), node.last.get("rgb")
    if m is None:
        raise SystemExit("sin nube de puntos: ¿corre el puente con la cámara depth_cerca?")
    stamp = Time.from_msg(m.header.stamp)

    # 3. pasos del detector
    R, t = node.tf("base_footprint", m.header.frame_id, stamp)
    arr = np.frombuffer(bytes(m.data), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
    arr = arr.reshape(m.height, m.width)[::a.stride, ::a.stride].reshape(-1)
    P0 = np.stack([arr["x"], arr["y"], arr["z"]], 1)
    P0 = P0[np.isfinite(P0).all(1)]
    B = P0 @ R.T + t                                         # cámara → base_footprint
    keep = np.ones(len(B), bool)
    for fa, fb, rad in ROBOT_PARTS:
        _, pa = node.tf("base_footprint", fa, stamp)
        _, pb = node.tf("base_footprint", fb, stamp)
        keep &= seg_dist(B, pa, pb) > rad
    Bk = B[keep]
    Bk = Bk[np.hypot(Bk[:, 0], Bk[:, 1]) <= 1.2]
    surf = PC.find_surface(Bk)
    on_surf = in_fp = None
    objs, groups = [], []
    if surf is not None:
        on_surf = PC.in_surface(Bk[:, :2], surf) & (np.abs(Bk[:, 2] - surf["top"]) < 0.006)
        in_fp = PC.in_surface(Bk[:, :2], surf, -0.005) & (Bk[:, 2] > surf["top"] + 0.006) & (Bk[:, 2] < surf["top"] + 0.30)
        A = Bk[in_fp]
        for idx in PC.clusters(A) if len(A) >= PC.MIN_POINTS else []:
            if len(idx) >= PC.MIN_POINTS:
                o = PC.describe(A[idx], surf["top"])
                if o["size"][0] <= 0.40:
                    objs.append(o)
                    groups.append(A[idx])
    order = np.argsort([-o["points"] for o in objs])
    objs, groups = [objs[i] for i in order], [groups[i] for i in order]
    reach = [o for o in objs if math.hypot(*o["grasp"][:2]) <= 0.6]
    tgt = min(reach, key=lambda o: math.hypot(*o["grasp"][:2])) if reach else None

    # verdad de la simulación
    Tw = T_w_bf()
    truth = {}
    for name in ("banana", "botella_delgada"):
        h = sim.getObject(f"/{name}", {"noError": True})
        if h != -1:
            To = kin.inv(Tw) @ np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])
            To[:3, 3] += To[:3, :3] @ np.array(BH.OBJECTS[name].get("agarre_local", [0, 0, 0]))
            truth[name] = To[:3, 3].tolist()
    for o in objs:
        near = min(truth.items(), key=lambda kv: math.dist(kv[1][:2], o["grasp"][:2])) if truth else None
        if near:
            o["real_cercano"] = near[0]
            o["error_xy_mm"] = round(1000 * math.dist(near[1][:2], o["grasp"][:2]), 1)

    # ---- figura 1: RGB y profundidad
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    if mr is not None:
        ax[0].imshow(image_np(mr))
    ax[0].set_title("RGB de la cámara de la cabeza (depth_cerca, 640×480, 58°)")
    if md is not None:
        D = image_np(md).astype(float)
        D[(D <= 0) | ~np.isfinite(D)] = np.nan
        im = ax[1].imshow(D, cmap="turbo", vmin=np.nanpercentile(D, 1), vmax=np.nanpercentile(D, 99))
        plt.colorbar(im, ax=ax[1], label="profundidad (m)")
    ax[1].set_title("Imagen de profundidad")
    for x_ in ax:
        x_.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "1_rgb_profundidad.png"), dpi=110)
    plt.close(fig)

    # ---- figura 2: histograma de alturas (búsqueda de la superficie)
    fig, ax = plt.subplots(figsize=(8, 4))
    Q = Bk[(Bk[:, 2] > 0.30) & (Bk[:, 2] < 1.30), 2]
    ax.hist(Q, bins=np.arange(0.30, 1.30, 0.004), color="0.5")
    if surf:
        ax.axvline(surf["top"], color="tab:red", label=f"tablero: z = {surf['top']:.3f} m ({surf['n']} puntos)")
        ax.axvspan(surf["top"] + 0.006, surf["top"] + 0.30, color="tab:green", alpha=0.1, label="franja de objetos (+6 mm … +30 cm)")
    ax.set_xlabel("z en base_footprint (m)")
    ax.set_ylabel("puntos por franja de 4 mm")
    ax.set_yscale("log")
    ax.set_title("Paso 1: la superficie es la altura con más puntos (histograma de z, 0,30–1,30 m)")
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "2_histograma_z.png"), dpi=110)
    plt.close(fig)

    # ---- figura 3: la nube paso a paso (arriba: vista superior x-y; abajo: costado x-z)
    fig, axs = plt.subplots(2, 4, figsize=(20, 9))
    stages = [("a) nube cruda (en base_footprint)", [(B, "0.4", 1)]),
              ("b) sin los puntos del propio robot", [(B[~keep], "tab:pink", 1), (Bk, "0.4", 1)]),
              ("c) superficie (tablero) y franja de objetos",
               [(Bk, "0.85", 1)] + ([(Bk[on_surf], "tan", 1), (Bk[in_fp], "tab:green", 2)] if surf else [])),
              ("d) objetos: agrupaciones conexas (vóxeles de 1 cm)",
               [(Bk, "0.9", 1)] + [(g, COLORS.get(o["kind"], (0.5, 0.5, 0.5)), 3) for o, g in zip(objs, groups)])]
    for j, (title, layers) in enumerate(stages):
        for row, (i0, i1, lab) in enumerate(((1, 0, "y (m)"), (0, 2, "z (m)"))):
            axx = axs[row, j]
            for P, c, s in layers:
                if len(P):
                    axx.scatter(P[:, i0] if row == 0 else P[:, 0], P[:, i1] if row == 0 else P[:, 2], s=s, c=[c] if not isinstance(c, str) else c, linewidths=0)
            if row == 0:
                axx.set_xlim(0.8, -0.8)
                axx.set_ylim(-0.1, 1.2)
                axx.set_xlabel("y (m)  ← izquierda | derecha →")
                axx.set_ylabel("x (m), adelante")
                axx.set_title(title, fontsize=10)
            else:
                axx.set_xlim(-0.1, 1.2)
                axx.set_ylim(0.0, 1.4)
                axx.set_xlabel("x (m)")
                axx.set_ylabel("z (m)")
            axx.set_aspect("equal")
    fig.suptitle("Pasos del detector sobre la nube de la cámara de la cabeza (arriba: vista superior; abajo: de costado)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "3_nube_pasos.png"), dpi=100)
    plt.close(fig)

    # ---- figura 4: descripción de cada objeto y objetivo
    fig, ax = plt.subplots(figsize=(8, 8))
    if surf:
        ax.scatter(Bk[on_surf][:, 1], Bk[on_surf][:, 0], s=1, c="tan", linewidths=0)
    for o, g in zip(objs, groups):
        col = COLORS.get(o["kind"], (0.5, 0.5, 0.5))
        ax.scatter(g[:, 1], g[:, 0], s=3, c=[col], linewidths=0)
        L, W, _ = o["size"]
        c, yaw = np.array(o["center"][:2]), o["yaw"]
        u, v = np.array([math.cos(yaw), math.sin(yaw)]), np.array([-math.sin(yaw), math.cos(yaw)])
        corners = np.array([c + su * L / 2 * u + sv * W / 2 * v for su, sv in ((1, 1), (1, -1), (-1, -1), (-1, 1), (1, 1))])
        ax.plot(corners[:, 1], corners[:, 0], "-", color="k", lw=1)
        ax.annotate("", xy=(c + u * L / 2)[::-1], xytext=c[::-1], arrowprops=dict(arrowstyle="->", color="k"))
        ax.plot(o["grasp"][1], o["grasp"][0], "x", color="r", ms=10, mew=2)
        txt = f"{o['kind']}\n{L*100:.1f}×{W*100:.1f}×{o['size'][2]*100:.1f} cm"
        if "error_xy_mm" in o:
            txt += f"\nerror de agarre {o['error_xy_mm']:.0f} mm"
        ax.text(c[1] - 0.04, c[0] + 0.03, txt, fontsize=8)
    for name, p in truth.items():
        ax.plot(p[1], p[0], "+", color="b", ms=12, mew=1.5)
    if tgt is not None:
        ax.plot(tgt["grasp"][1], tgt["grasp"][0], "*", color="gold", ms=22, mec="k")
    ax.add_patch(plt.Circle((0, 0), 0.6, fill=False, ls="--", color="0.5"))
    ax.set_xlim(0.45, -0.45)
    ax.set_ylim(0.1, 0.75)
    ax.set_aspect("equal")
    ax.set_xlabel("y (m)")
    ax.set_ylabel("x (m)")
    ax.set_title("Paso 3–4: caja orientada (PCA), eje principal, punto de agarre (×, rojo),\n"
                 "pose real (+, azul), objetivo elegido (★: el más cercano dentro de 0,6 m)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "4_objetivo.png"), dpi=110)
    plt.close(fig)

    json.dump({"superficie": None if surf is None else {"top": surf["top"], "center": surf["center"].tolist(),
                                                        "size": surf["size"].tolist(), "yaw": surf["yaw"], "n": surf["n"]},
               "puntos": {"crudos": int(len(B)), "robot_quitados": int((~keep).sum()), "dentro_de_1_2_m": int(len(Bk))},
               "objetos": objs, "objetivo": None if tgt is None else objs.index(tgt), "real": truth,
               "detector_en_vivo": det}, open(os.path.join(a.out, "deteccion.json"), "w"), indent=1)
    print(f"{len(objs)} objetos; objetivo {None if tgt is None else tgt['kind']} → {a.out}")
    for o in objs:
        print(f"  {o['kind']:16s} {o['points']:5d} pts  agarre {np.round(o['grasp'], 3).tolist()}  error {o.get('error_xy_mm')} mm")
    exe.shutdown()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
