"""Cinemática mínima sobre un URDF (sin dependencias de ROS): transformaciones homogéneas y FK.

Se usa para comparar el URDF de SAM con la escena de CoppeliaSim y para generar el URDF.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np


def rot_rpy(r, p, y):
    """URDF: rpy en ejes fijos X, Y, Z → R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rpy_of(R):
    """Inversa de rot_rpy (rama con |pitch| ≤ π/2)."""
    sp = -R[2, 0]
    p = math.asin(max(-1.0, min(1.0, sp)))
    if abs(abs(sp) - 1) < 1e-9:  # gimbal lock
        r = 0.0
        y = math.atan2(-R[0, 1], R[1, 1])
    else:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    return r, p, y


def tf(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


def axis_angle(axis, q):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return tf(R.T, -R.T @ t)


def fmt(v, nd=6):
    return " ".join(f"{x:.{nd}f}".rstrip("0").rstrip(".") if abs(x) > 10 ** -nd else "0" for x in v)


class Urdf:
    """Árbol de juntas de un URDF. fk(q) → {link: T en el marco de la raíz}."""

    def __init__(self, path_or_root):
        root = ET.parse(path_or_root).getroot() if isinstance(path_or_root, str) else path_or_root
        self.joints = {}
        self.child_of = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(x) for x in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(x) for x in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            a = j.find("axis")
            axis = [float(x) for x in a.get("xyz").split()] if a is not None else [1, 0, 0]
            lim = j.find("limit")
            mimic = j.find("mimic")
            d = {"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                 "child": j.find("child").get("link"), "T": tf(rot_rpy(*rpy), xyz), "axis": axis,
                 "lower": float(lim.get("lower", 0)) if lim is not None else None,
                 "upper": float(lim.get("upper", 0)) if lim is not None else None,
                 "mimic": (mimic.get("joint"), float(mimic.get("multiplier", 1)), float(mimic.get("offset", 0)))
                 if mimic is not None else None}
            self.joints[d["name"]] = d
            self.child_of[d["child"]] = d
        links = {l.get("name") for l in root.findall("link")}
        roots = [l for l in links if l not in self.child_of]
        self.root = roots[0] if len(roots) == 1 else None

    def chain(self, link):
        out = []
        while link in self.child_of:
            j = self.child_of[link]
            out.append(j)
            link = j["parent"]
        return out[::-1]

    def fk_link(self, link, q):
        T = np.eye(4)
        for j in self.chain(link):
            T = T @ j["T"]
            if j["type"] in ("revolute", "continuous"):
                v = q.get(j["name"], 0.0)
                if j["mimic"]:
                    m, k, off = j["mimic"]
                    v = k * q.get(m, 0.0) + off
                T = T @ tf(axis_angle(j["axis"], v))
        return T

    def joint_frame(self, name, q):
        """Marco de la junta (antes de su rotación) en la raíz, y su eje en la raíz."""
        j = self.joints[name]
        T = self.fk_link(j["parent"], q) @ j["T"]
        return T, T[:3, :3] @ np.asarray(j["axis"], float)


def kabsch(P, Q):
    """R, t que minimizan |R P + t − Q| (P, Q: N×3)."""
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cq - R @ cp
