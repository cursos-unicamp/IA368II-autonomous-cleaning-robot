"""Geometría del agarre de la Amazing Hand y cinemática inversa del brazo de SAM (5 juntas) con orientación.

Agarre DE COSTADO (palma vertical). En la Amazing Hand el pulgar sale por debajo de la palma (−z de la muñeca,
11 cm bajo los dedos con la mano abierta) y cierra hacia los dedos en el plano x–z de la muñeca. Con la palma
hacia abajo, como en Gazebo, el pulgar abierto quedaría dentro de la barra. Con la palma vertical, en cambio:
  - el eje y de la muñeca va hacia arriba (izquierda; en la derecha, hacia abajo, por el espejo). Así el índice,
    que está al nivel del punto de agarre, es el dedo más bajo, y el medio y el anular quedan encima;
  - los dedos (x) van horizontales, y la mano avanza a lo largo de x hasta que el objeto queda entre el índice y
    el pulgar; después cierra.

MoveIt usa en SAM una IK de solo posición (con 5 juntas no hay pose 6D arbitraria): una meta con orientación
casi nunca la encuentra (el preagarre con la palma abajo salía 3/6). Por eso se resuelve aquí con mínimos
cuadrados sobre la FK del URDF. Los residuos son la posición del punto de agarre (TCP de la postura) y la
orientación: «y arriba», el rumbo preferido (débil) y, en los alargados, el eje de cierre perpendicular al
objeto. MoveIt sólo planifica después hasta esas juntas (con choques contra la barra).
"""
import math
import os

import numpy as np
import yaml
from scipy.optimize import least_squares

from sam_manipulacion import kin

ARM = ("ShoulderPitch", "ShoulderRoll", "ElbowYaw", "ElbowRoll", "WristYaw")
POSTURE_FOR = {"caja": "pinza", "bola_papel": "pinza", "platano": "pinza", "botella_de_pie": "fuerza",
               "botella_acostada": "fuerza"}
PREFORM = {"pinza": "preforma_pinza", "fuerza": "preforma_fuerza"}


def arm_joints(side):
    return [side + n for n in ARM]


# Yema en el marco de la falange distal (igual en los cuatro dedos, ±1 mm): el vértice de la malla más lejano de la
# junta distal, medido en la escena con tools/hand_postures.py y llevado al URDF. Con la FK del URDF reproduce las
# yemas de la escena a ≤ 1 mm en abierta, preforma y fuerza.
TIP_IN_DISTAL = np.array([-0.008, 0.044, 0.0])
FINGERS = ("Index", "Middle", "Ring", "Thumb")


class Grasp:
    """Posturas, TCP y eje de cierre por mano, de config/hand_postures.yaml (tools/hand_postures.py)."""

    def __init__(self, pkg, urdf=None):
        y = yaml.safe_load(open(os.path.join(pkg, "config", "hand_postures.yaml")))
        self.med = y.pop("_medidas")
        self.post = y
        self.u = urdf if urdf is None or isinstance(urdf, kin.Urdf) else kin.Urdf(urdf)

    def tips(self, q, side):
        """Yemas (marco de la muñeca del URDF) con las juntas de la mano q ({"LIndexProx": …})."""
        w = kin.inv(self.u.fk_link("l_wrist" if side == "L" else "r_wrist", q))
        return {f: (w @ self.u.fk_link(f"{side.lower()}_ah_{f.lower()}_distal", q) @ np.r_[TIP_IN_DISTAL, 1])[:3]
                for f in FINGERS}

    def contact(self, post, side, width, n=60, pre=None):
        """Dónde toca la mano a un objeto de ancho `width` al cerrar de la preforma a la postura (juntas
        interpoladas): la primera fracción s en que las yemas que aprietan (pinza: índice–pulgar; fuerza: centro
        de índice, medio y anular – pulgar) quedan a `width`. Devuelve (TCP en la muñeca, s, juntas en s). Apuntar
        el objeto a ese TCP lo deja centrado entre los dedos cuando lo tocan: apuntando al TCP de la postura
        cerrada, el índice (que recorre 7 cm) empujaba la caja 2–3 cm hacia la palma."""
        a, b = self.joints(pre or PREFORM[post], side), self.joints(post, side)

        def at(s):
            q = {k: a[k] + s * (b[k] - a[k]) for k in b}
            t = self.tips(q, side)
            p1 = t["Index"] if post == "pinza" else np.mean([t["Index"], t["Middle"], t["Ring"]], 0)
            return q, p1, t["Thumb"]
        for k in range(n + 1):
            s = k / n
            q, p1, p2 = at(s)
            if np.linalg.norm(p1 - p2) <= width:
                return (p1 + p2) / 2, s, q
        q, p1, p2 = at(1.0)
        return (p1 + p2) / 2, 1.0, q

    def joints(self, name, side):
        if name == "preforma_abajo":
            # dedos abajo: a medio camino entre abierta y la preforma de la pinza. El índice queda a 6 cm del eje del
            # objeto al bajar (en la preforma, a 4 cm: rozaba la taza de 8 cm) y el pulgar, 7 cm por encima del TCP
            a, b = self.joints("abierta", side), self.joints("preforma_pinza", side)
            return {k: 0.5 * (a[k] + b[k]) for k in b}
        return {side + k: float(v) for k, v in self.post[name][side].items()} if self.post[name][side] else \
            {side + k: 0.0 for k in self.post["pinza"][side]}

    def tcp(self, name, side):
        return np.array(self.med[name][side]["tcp_mm"]) / 1000.0

    def up_sign(self, side):
        """Eje de la muñeca que apunta hacia arriba en el agarre de costado: +y en la izquierda, −y en la derecha."""
        return 1.0 if side == "L" else -1.0


# Eje de cierre de la pinza en el marco de la muñeca (izquierda): de la yema del índice a la del pulgar en la
# preforma (tools/hand_postures.py: índice (179, −25, −35) mm, pulgar (62, −29, −112) mm). Derecha: y en espejo.
SQUEEZE_L = np.array([-0.117, -0.004, -0.077])


def squeeze_axis(side):
    s = SQUEEZE_L.copy()
    if side == "R":
        s[1] = -s[1]
    return s / np.linalg.norm(s)


class ArmIK:
    def __init__(self, urdf, side):
        self.u = urdf if isinstance(urdf, kin.Urdf) else kin.Urdf(urdf)
        self.side = side
        self.names = arm_joints(side)
        self.link = "l_wrist" if side == "L" else "r_wrist"
        m = 0.005
        self.lo = np.array([self.u.joints[n]["lower"] + m for n in self.names])
        self.hi = np.array([self.u.joints[n]["upper"] - m for n in self.names])

    def fk(self, x, q0):
        q = dict(q0)
        q.update(zip(self.names, x))
        return self.u.fk_link(self.link, q)

    def solve(self, q0, tcp, target, up=1.0, heading=None, w_heading=0.15, axis_perp=None, seeds=8, rng=None,
              seed_x=None, up_tol=0.25, pos_tol=0.004, all_ok=False, up_axis=1, heading_axis=None, heading_tol=None,
              up_vec=None, R_des=None, w_R=1.0):
        """Juntas del brazo con el TCP (marco de la muñeca) en `target` (base_footprint), el eje y de la muñeca
        hacia `up`·z, y opcionalmente: rumbo de los dedos (x) cerca de `heading` y eje de cierre ⟂ `axis_perp`
        (vector horizontal). Devuelve (dict, info) o (None, info) si no cumple las tolerancias. Con all_ok, la
        lista de todas las soluciones distintas que cumplen [(dict, info)], de menor a mayor costo (para elegir la
        primera sin choques: la de menor costo puede doblar el codo contra el bíceps)."""
        rng = rng or np.random.default_rng(0)
        # dirección pedida para el eje `up_axis` de la muñeca: up·z, o up_vec (mano inclinada)
        zw = np.array([0, 0, 1.0]) if up_vec is None else np.asarray(up_vec, float) / np.linalg.norm(up_vec)
        if up_vec is not None:
            up = 1.0
        sq = squeeze_axis(self.side)
        target = np.asarray(target, float)

        def res(x):
            T = self.fk(x, q0)
            R = T[:3, :3]
            r = [(T[:3, :3] @ tcp + T[:3, 3] - target) / 0.002]          # 2 mm ≈ 1
            r.append((R[:, up_axis] - up * zw) / 0.05)                   # 0,05 rad ≈ 1
            if heading is not None and heading_axis is not None:
                # rumbo CON signo del eje `heading_axis` (dedos abajo: z de la muñeca, el lado del pulgar)
                f = R[:2, heading_axis] / max(1e-6, float(np.linalg.norm(R[:2, heading_axis])))
                r.append(np.array([f[0] - math.cos(heading), f[1] - math.sin(heading)]) * w_heading / 0.05)
            elif heading is not None:
                f = R[:, 0]
                # seno del desvío de rumbo (suave, sin salto en ±π)
                r.append(np.array([f[0] * math.sin(heading) - f[1] * math.cos(heading)]) * w_heading / 0.05)
            if axis_perp is not None:
                r.append(np.array([(R @ sq) @ axis_perp]) / 0.05)
            if R_des is not None:
                # orientación completa pedida (teleoperación): con 5 juntas se aproxima; 0,1 ≈ 6° ≈ 1
                r.append((R - R_des).ravel() * w_R / 0.1)
            return np.concatenate(r)

        starts = [] if seed_x is None else [np.clip(seed_x, self.lo, self.hi)]
        starts += [rng.uniform(self.lo, self.hi) for _ in range(seeds)]
        best, oks = None, []
        for x0 in starts:
            s = least_squares(res, x0, bounds=(self.lo, self.hi), xtol=1e-10, ftol=1e-10, max_nfev=300)
            T = self.fk(s.x, q0)
            perr = float(np.linalg.norm(T[:3, :3] @ tcp + T[:3, 3] - target))
            uerr = float(math.acos(np.clip(T[:3, up_axis] @ (up * zw), -1, 1)))
            perp = None if axis_perp is None else float(math.degrees(math.asin(min(1.0, abs((T[:3, :3] @ sq) @ axis_perp)))))
            info = {"pos_err_m": perr, "up_err_rad": uerr, "perp_err_deg": perp,
                    "heading_deg": math.degrees(math.atan2(T[1, 0], T[0, 0])), "cost": float(s.cost)}
            ok = perr <= pos_tol and uerr <= up_tol and (perp is None or perp <= 20)
            if heading_axis is not None and heading is not None:
                hd = math.atan2(T[1, heading_axis], T[0, heading_axis])
                info["heading_deg"] = math.degrees(hd)
                if heading_tol is not None:
                    ok = ok and abs(math.remainder(hd - heading, 2 * math.pi)) <= heading_tol
            key = (not ok, s.cost if seed_x is None else s.cost + 0.1 * float(np.sum((s.x - starts[0]) ** 2)))
            if best is None or key < best[0]:
                best = (key, s.x, info, ok)
            if ok and all(np.abs(s.x - o[1]).max() > 0.05 for o in oks):
                oks.append((s.cost, s.x, info))
            if ok and seed_x is not None and x0 is starts[0]:
                break
        if all_ok:
            return [(dict(zip(self.names, map(float, x))), i) for _, x, i in sorted(oks, key=lambda o: o[0])]
        _, x, info, ok = best
        return (dict(zip(self.names, map(float, x))) if ok else None), info


# Orientación de la mano por modo de agarre: (eje de la muñeca, signo) que se alinea con +z del mundo.
#   costado: palma vertical, y de la muñeca arriba (izquierda) o abajo (derecha);
#   abajo:   dedos (x de la muñeca) hacia abajo, para superficies bajas (0,38–0,40 m: mesa de la sala, sofás, cama),
#            donde la mano de costado no llega (README).
def orientation(G, side, modo="costado"):
    return {"up_axis": 1, "up": G.up_sign(side)} if modo == "costado" else {"up_axis": 0, "up": -1.0}


def min_tcp_height(G, post, side, tcp, clearance=0.015, modo="costado", pre=None):
    """Altura mínima del TCP sobre la superficie para que ninguna yema la toque desde la preforma hasta la postura.
    De costado, «arriba» es ±y de la muñeca (en la fuerza el índice queda 12 mm bajo el TCP); con los dedos abajo,
    −x: el índice de la preforma queda ~7 cm bajo el TCP, así que sólo se agarran objetos de ≥ 9 cm."""
    o = orientation(G, side, modo)
    u = np.zeros(3)
    u[o["up_axis"]] = o["up"]
    a, b = G.joints(pre or PREFORM[post], side), G.joints(post, side)
    low = min(u @ t for s in np.linspace(0, 1, 6)
              for t in G.tips({k: a[k] + s * (b[k] - a[k]) for k in b}, side).values())
    return clearance + max(0.0, u @ tcp - low)


def finger_points(G, q, side):
    """Puntos de los dedos (marco de la muñeca): origen de la falange proximal y de la distal, su punto medio, el
    medio de la distal y la yema, en los cuatro dedos. Para revisar holguras, sin las mallas."""
    w = kin.inv(G.u.fk_link("l_wrist" if side == "L" else "r_wrist", q))
    pts = []
    for f in FINGERS:
        pre = f"{side.lower()}_ah_{f.lower()}"
        a = (w @ G.u.fk_link(pre + "_proximal", q))[:3, 3]
        Td = w @ G.u.fk_link(pre + "_distal", q)
        b, tip = Td[:3, 3], (Td @ np.r_[TIP_IN_DISTAL, 1])[:3]
        pts += [a, (a + b) / 2, b, (b + tip) / 2, tip]
    return np.array(pts)


DOWN_PREFORMS = ("preforma_pinza", "preforma_abajo", "abierta")


def down_options(G, side, width, height, z_want, post="pinza", clearance=0.015):
    """Opciones de agarre con los dedos abajo, de la preforma más cerrada a la más abierta: [{pre, tcp, s, q_touch,
    z}] (z: altura del TCP sobre la superficie, la deseada o la mínima de la preforma). Se descartan las que dejan el
    TCP sobre el objeto. La holgura de los dedos se revisa después con la pose real de la IK (down_clear)."""
    out = []
    for pre in DOWN_PREFORMS:
        tcp, s, q_touch = G.contact(post, side, width, pre=pre)
        z = max(z_want, min_tcp_height(G, post, side, tcp, clearance, modo="abajo", pre=pre))
        # también más arriba (1–3 cm, sin pasar de 3 cm bajo la cima): con la mano abierta la base del pulgar queda
        # a 25 mm del eje y 83 mm sobre el TCP, a la altura de la tapa de la botella; subiendo el agarre la libra
        for dz in (0.0, 0.01, 0.02, 0.03):
            if z + dz <= height - (0.005 if dz == 0 else 0.03):
                out.append({"pre": pre, "tcp": tcp, "s": s, "q_touch": q_touch, "z": z + dz})
    return out


def down_clear(G, ik, q0, x, side, q_pre, obj_xy, radius, z_bot, z_top, pre_up=0.06, finger_r=0.012, steps=4):
    """Holgura mínima (m; < 0 = choque) entre los dedos en la preforma y el cilindro del objeto (eje vertical en
    obj_xy, radio `radius`, de z_bot a z_top, base_footprint) al bajar los últimos `pre_up` hasta el agarre x (juntas
    del brazo): con la pose REAL de la mano, que la IK deja hasta ~15° fuera de la vertical."""
    T = ik.fk(list(x.values()), q0)
    P = finger_points(G, q_pre, side) @ T[:3, :3].T + T[:3, 3]
    best = 1.0
    for k in range(steps + 1):
        Q = P + [0, 0, pre_up * k / steps]
        inz = (Q[:, 2] > z_bot) & (Q[:, 2] < z_top)
        if inz.any():
            best = min(best, float(np.min(np.hypot(Q[inz, 0] - obj_xy[0], Q[inz, 1] - obj_xy[1]))) - radius - finger_r)
    return best


def down_grasp(G, side, width, height, z_want, post="pinza", pre_up=0.06, finger_r=0.012, clearance=0.015,
               h_margin=0.015, tilt=0.25):
    """Agarre con los dedos abajo de un objeto de pie (cilindro de diámetro `width` y alto `height`): la primera
    preforma de DOWN_PREFORMS (de la más cerrada a la más abierta) en la que, al bajar `pre_up` hasta el agarre,
    ningún punto de los dedos entra en el cilindro (con `finger_r` de grosor). Con los dedos abajo el pulgar queda
    POR ENCIMA del TCP, del lado opuesto al índice: en una botella alta queda a la altura de su parte de arriba (en la
    preforma de la pinza, a 35 mm del eje: volteaba la botella de 5 cm); en la taza (9 cm) queda por encima.
    z_want: altura deseada del TCP sobre la superficie (se sube a la mínima de la preforma). Devuelve
    {pre, tcp, s, q_touch, z, holgura_mm} o None si ninguna preforma pasa."""
    # márgenes: el detector mide el alto 1 cm corto (la base queda tapada por el borde) y la IK deja la mano hasta
    # ~15° fuera de la vertical (up_tol 0,3): un punto a h del TCP se corre ~h·tilt hacia el costado. Sin ellos, en la
    # cintura el pulgar rozaba la cabeza del objeto y lo empujaba 13–15 mm al bajar.
    r = width / 2 + finger_r
    height = height + h_margin
    for pre in DOWN_PREFORMS:
        tcp, s, q_touch = G.contact(post, side, width, pre=pre)
        z = max(z_want, min_tcp_height(G, post, side, tcp, clearance, modo="abajo", pre=pre))
        if z > height - 0.005:
            continue                       # el TCP quedaría sobre el objeto
        P = finger_points(G, G.joints(pre, side), side) - tcp
        hz = -P[:, 0]                                        # altura respecto del TCP (dedos = −z del mundo)
        hor = np.hypot(P[:, 1], P[:, 2])
        # al bajar, cada punto barre [hz, hz + pre_up] (sobre el TCP); el objeto ocupa [−z, height − z]
        hits = (hor < r + tilt * np.abs(hz)) & (hz + pre_up > -z) & (hz < height - z)
        free = float(np.min(hor[(hz + pre_up > -z) & (hz < height - z)] - width / 2)) if np.any(
            (hz + pre_up > -z) & (hz < height - z)) else 1.0
        if not hits.any():
            return {"pre": pre, "tcp": tcp, "s": s, "q_touch": q_touch, "z": z, "holgura_mm": 1000 * free}
    return None


def object_grasp_point(det, top_surface):
    """Punto de agarre de costado (base_footprint) y postura, a partir de una detección de percepcion.describe:
    xy del punto de agarre de la clase; z a media altura del objeto (botella de pie: 8 cm bajo la tapa), nunca a
    menos de 2,5 cm de la superficie (el índice es el dedo más bajo y está a la altura del TCP)."""
    kind = det["kind"]
    gx, gy, top = det["grasp"]
    h = top - top_surface
    z = top - 0.08 if kind == "botella_de_pie" else top - h / 2
    z = max(z, top_surface + 0.025)
    return np.array([gx, gy, z]), POSTURE_FOR.get(kind, "pinza")
