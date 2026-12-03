#!/usr/bin/env python3
"""Posturas de la Amazing Hand sin interpenetración de dedos → config/hand_postures.yaml.

Con la simulación detenida pone las 12 juntas de una mano en cada postura candidata y comprueba con
sim.checkCollision (mallas exactas de las formas respondables de la escena) si algún dedo entra en otro o en la
palma. Cuentan los choques entre dedos distintos y yema–palma (no los de piezas unidas por una junta: ver
Hand._counts); los que ya se tocan con la mano abierta tampoco. Mide las yemas (vértice de la
falange distal más lejano de su junta) y devuelve las juntas a su posición; no guarda la escena.

Hace falta porque la escena de manipulación apaga los choques internos de la mano o los dedos se trababan, y MoveIt
no los comprueba (SRDF): las posturas tienen que ser válidas por construcción.

    python3 sam_manipulacion/tools/hand_postures.py            # escena con SAM abierta, simulación detenida

Posturas (las mismas juntas para las dos manos; se verifican en ambas):
  abierta   todo en 0.
  pinza     índice + pulgar hasta que las yemas quedan a PINCH_GAP (mm); medio y anular plegados.
  fuerza    los cuatro dedos flexionados lo más posible sin chocar, el pulgar enfrentado: es el cierre «vacío».
            Al agarrar, el objeto frena los dedos antes.
  preforma_* la misma postura con los dedos más abiertos, para acercarse sin tocar el objeto.
Punto de agarre (TCP) por postura, en el marco de la muñeca: pinza = punto medio entre las yemas de índice y
pulgar; fuerza = centro de las yemas de los cuatro dedos.
"""
import argparse
import itertools
import json
import math
import os
import sys

import numpy as np
import yaml
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
from sam_manipulacion import kin  # noqa: E402

FINGERS = ("Index", "Middle", "Ring", "Thumb")
PINCH_GAP = 0.006


def M(sim, h):
    return np.vstack([np.array(sim.getObjectMatrix(h, sim.handle_world)).reshape(3, 4), [0, 0, 0, 1]])


class Hand:
    def __init__(self, sim, ex, side, urdf):
        self.sim, self.side = sim, side
        h = ex["manos"]["Left" if side == "L" else "Right"]
        self.J = {j["name"][1:]: sim.getObject(j["coppelia"]) for j in h["joints"]}   # IndexProx → handle
        self.shapes = {}
        for lname, L in h["links"].items():
            for e in L["collision"]:
                if "proximal_up" in e["mesh"]:
                    continue
                self.shapes[lname] = sim.getObject(e["coppelia"])
        self.distal = {f: self.shapes[f"{side.lower()}_ah_{f.lower()}_distal"] for f in FINGERS}
        self.mesh = {f: np.array(sim.getShapeMesh(self.distal[f])[0]).reshape(-1, 3) for f in FINGERS}
        # marco l_wrist / r_wrist del URDF en el mundo (los marcos de las juntas de CoppeliaSim tienen otra orientación)
        sam = sim.getObject(ex["robot"])
        Jall = {sim.getObjectAlias(x, 0): x for x in sim.getObjectsInTree(sam, sim.sceneobject_joint)}
        q = {n: sim.getJointPosition(Jall[n]) * ex["signos"].get(n, 1) for n in ex["signos"]}
        self.T_wrist = M(sim, sam) @ np.array(ex["T_sam_base_footprint"]) @ urdf.fk_link(
            "l_wrist" if side == "L" else "r_wrist", q)
        self.saved = {k: sim.getJointPosition(v) for k, v in self.J.items()}
        self.set({})
        self.baseline = self._pairs()

    def set(self, q):
        for k, hj in self.J.items():
            self.sim.setJointPosition(hj, float(q.get(k, 0.0)))

    @staticmethod
    def _counts(a, b):
        """Sólo cuentan los choques entre dedos distintos y yema–palma. Dos falanges del mismo dedo, o la palma y la
        base de un dedo (el nudillo), están unidas por una junta: sus mallas se superponen al doblarla y CoppeliaSim
        tampoco las hace chocar en dinámica."""
        fa = a.split("_")[2] if a.count("_") >= 3 else "palm"
        fb = b.split("_")[2] if b.count("_") >= 3 else "palm"
        if fa == fb:
            return False
        if "palm" in (fa, fb):
            other = b if fa == "palm" else a
            return other.endswith("_distal")
        return True

    def _pairs(self):
        out = set()
        names = sorted(self.shapes)
        for a, b in itertools.combinations(names, 2):
            if not self._counts(a, b):
                continue
            r, _ = self.sim.checkCollision(self.shapes[a], self.shapes[b])
            if r:
                out.add((a, b))
        return out

    def collisions(self, q):
        self.set(q)
        return self._pairs() - self.baseline

    def tips(self, q):
        """Yemas en el marco de la muñeca (el marco de la junta WristYaw de la escena)."""
        self.set(q)
        Tw = kin.inv(self.T_wrist)
        out = {}
        for f in FINGERS:
            T = Tw @ M(self.sim, self.distal[f])
            V = self.mesh[f] @ T[:3, :3].T + T[:3, 3]
            j = (Tw @ M(self.sim, self.J[f"{f}Dist"]))[:3, 3]
            out[f] = V[np.argmax(np.linalg.norm(V - j, axis=1))]
        return out

    def restore(self):
        for k, v in self.saved.items():
            self.sim.setJointPosition(self.J[k], v)


def flex(f, p, k=0.9, abd=0.0):
    return {f"{f}Prox": p, f"{f}Dist": k * p, f"{f}Abd": abd}


def search(hand):
    res = {"abierta": {}}
    assert not hand.collisions({}), "la mano abierta ya choca"
    # fuerza: los cuatro dedos con la misma flexión, el pulgar flexionado en proporción; la máxima sin choques
    best = None
    for p in np.arange(0.2, 1.55, 0.05):
        for kt in (0.6, 0.8, 1.0):
            q = {}
            for f in ("Index", "Middle", "Ring"):
                q.update(flex(f, p))
            q.update(flex("Thumb", min(1.5, kt * p)))
            if not hand.collisions(q):
                best = (p, kt, q)
    if best is None:
        raise SystemExit("no hay fuerza sin choques")
    res["fuerza"] = best[2]
    # pinza: índice y pulgar acercando las yemas; medio y anular plegados sin chocar
    fold = None
    for p in np.arange(1.5, 0.0, -0.05):
        q = {}
        for f in ("Middle", "Ring"):
            q.update(flex(f, p))
        if not hand.collisions(q):
            fold = q
            break
    cand = []
    for pi in np.arange(0.2, 1.5, 0.05):
        for pt in np.arange(0.2, 1.5, 0.05):
            for at in (-0.3, -0.15, 0.0, 0.15, 0.3):
                q = dict(fold)
                q.update(flex("Index", pi))
                q.update(flex("Thumb", pt, abd=at))
                t = hand.tips(q)
                d = float(np.linalg.norm(t["Index"] - t["Thumb"]))
                if d < 0.03:
                    cand.append((abs(d - PINCH_GAP), d, q))
    cand.sort(key=lambda c: c[0])
    for _, d, q in cand:
        if not hand.collisions(q):
            res["pinza"] = q
            res["_pinza_gap_mm"] = 1000 * d
            break
    else:
        raise SystemExit("no hay pinza sin choques")
    return res


def mirror(q):
    """Mano derecha: la abducción gira al revés (con las mismas juntas la pinza derecha quedaba con las yemas a
    24,7 mm; con la abducción invertida, a 6,0 mm como la izquierda)."""
    return {k: (-v if k.endswith("Abd") else v) for k, v in q.items()}


def scaled(q, s):
    return {k: (v * s if not k.endswith("Abd") else v) for k, v in q.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=23000)
    ap.add_argument("--export", default=os.path.join(PKG, "config", "sam_export.json"))
    ap.add_argument("--out", default=os.path.join(PKG, "config", "hand_postures.yaml"))
    ap.add_argument("--preforma", type=float, default=0.35, help="fracción de la flexión en las preformas")
    a = ap.parse_args()
    ex = json.load(open(a.export))
    sim = RemoteAPIClient(port=a.port).require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        sys.exit("la simulación debe estar detenida")
    urdf = kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf"))
    L, R = Hand(sim, ex, "L", urdf), Hand(sim, ex, "R", urdf)
    try:
        res = search(L)
        gap = res.pop("_pinza_gap_mm")
        res["preforma_pinza"] = scaled(res["pinza"], a.preforma)
        res["preforma_fuerza"] = scaled(res["fuerza"], a.preforma)
        out, report = {}, {}
        for name, q in res.items():
            q = {k: round(float(v), 4) for k, v in q.items()}
            row = {}
            out[name] = {"L": q, "R": {k: round(v, 4) + 0.0 for k, v in mirror(q).items()}}
            for hand in (L, R):
                qh = out[name][hand.side]
                c = hand.collisions(qh)
                t = hand.tips(qh)
                if name.endswith("pinza"):
                    tcp = (t["Index"] + t["Thumb"]) / 2
                    ap_ = float(np.linalg.norm(t["Index"] - t["Thumb"]))
                else:
                    tcp = np.mean([t[f] for f in FINGERS], axis=0)
                    ap_ = float(np.linalg.norm(np.mean([t[f] for f in ("Index", "Middle", "Ring")], 0) - t["Thumb"]))
                row[hand.side] = {"choques": sorted(map(list, c)), "tcp_mm": np.round(1000 * tcp, 1).tolist(),
                                  "apertura_mm": round(1000 * ap_, 1)}
            report[name] = row
            print(f"{name:16s} " + "  ".join(
                f"{s}: choques {len(r['choques'])}, TCP {r['tcp_mm']} mm, apertura {r['apertura_mm']} mm"
                for s, r in row.items()))
        print(f"pinza: yemas a {gap:.1f} mm (mano izquierda, búsqueda)")
    finally:
        L.restore()
        R.restore()
    with open(a.out, "w") as f:
        f.write("# GENERADO por sam_manipulacion/tools/hand_postures.py: posturas de la Amazing Hand sin choques entre\n"
                "# dedos (sim.checkCollision sobre las mallas de la escena), válidas para las dos manos.\n"
                "# Por mano (L/R; la derecha con la abducción en espejo), juntas sin la letra: IndexProx → LIndexProx.\n"
                "# _medidas.tcp_mm: punto de agarre en el marco de la muñeca (l_wrist / r_wrist), mm.\n")

        yaml.safe_dump({k: v for k, v in out.items()}, f, sort_keys=False)
        yaml.safe_dump({"_medidas": report}, f, sort_keys=False, allow_unicode=True)
    print("escrito", a.out)


if __name__ == "__main__":
    main()
