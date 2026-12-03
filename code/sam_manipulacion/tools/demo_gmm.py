#!/usr/bin/env python3
"""GMM de agarres aprendido de las DEMOSTRACIONES HUMANAS de teleop_demo.py (mano derecha, banana).

Cada demostración sostenida da un agarre θ en el marco del objeto:
  px, py, pz   TCP de la mano respecto del punto de agarre del objeto (m)
  rx, ry, rz   rotación de la mano respecto del objeto (vector de rotación, rad)
  cierre       apriete de los dedos (0 = preforma, 1 = cerrada)
  lean         inclinación del torso (HipPitch)
y la postura de cierre (pinza / fuerza) separa los modelos. Se ajusta un GaussianMixture por postura (K por BIC) y se
muestrean agarres nuevos con `sample`.

Todo en el MARCO PLANO del objeto (su origen, z vertical y sólo su rumbo): T_mano = T_plano · T_rel. Con el marco
completo del objeto, la orientación pedida no era alcanzable (40–70° de error) cuando la banana aparecía con otro rumbo. La posición previa al levantamiento no se guardaba en
demos.jsonl (sólo la de después de levantar): se toma del log teleop.log (la línea de estado anterior a los 3 pasos
de subida). La rotación relativa es la grabada (la banana gira con la mano al subir).

    python3 tools/demo_gmm.py fit --out config/grasp_demo_gmm.json
    python3 tools/demo_gmm.py resumen config/grasp_demo_gmm.json
"""
import argparse
import json
import os
import re
import sys

import math

import numpy as np
from scipy.spatial.transform import Rotation

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
DEMOS = os.path.join(os.path.dirname(PKG), "results", "sam", "pick", "demos")
CONT = ("px", "py", "pz", "rx", "ry", "rz", "cierre", "lean", "knee")   # knee: rodillas (lugares bajos)
MIN_ALTURA = 0.04      # sostenido: el objeto quedó ≥ 4 cm sobre su reposo en la mesa


def rotz(a):
    c, s_ = math.cos(a), math.sin(a)
    return np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.0]])


def flat(To, simetrico=False):
    """marco «plano» del objeto: su origen y sólo su rumbo (eje x proyectado), z vertical. El brazo tiene 5 juntas y
    no alcanza cualquier orientación: la inclinación de la mano se guarda respecto de la vertical del robot (la que
    se logró en la demostración) y sólo el rumbo sigue al objeto. Objeto simétrico de revolución (botella): sin rumbo
    (el marco del robot)."""
    return np.eye(3) if simetrico else rotz(math.atan2(To[1, 0], To[0, 0]))


def pre_lift_from_log(path):
    """{n.º de demostración (1 = primera línea): TCP en el objeto antes de levantar (m)} desde teleop.log"""
    txt = open(path, errors="replace").read()
    out, st = {}, []
    for line in re.split(r"[\r\n]+", txt):
        m = re.search(r"TCP en el objeto \(mm\) \[(-?\d+), (-?\d+), (-?\d+)\]", line)
        if m:
            st.append([int(m.group(i)) / 1000 for i in (1, 2, 3)])
            continue
        g = re.search(r"demostración grabada \(\w+, subió -?\d+ mm\); (\d+) en", line)
        if g:
            if st:
                out[int(g.group(1))] = st[-4] if len(st) >= 4 else st[0]
            st = []
    return out


def close_start_from_log(path):
    """{n.º de demostración: TCP en el objeto (m) en la línea de estado justo ANTES de empezar a cerrar (cierre 0 → >0)}:
    la pose de aproximación con la mano abierta. Entre el inicio del cierre y el levantamiento la banana se desplaza
    2–7 cm respecto de la mano (los dedos la arrastran hacia la palma), así que la pose de antes de levantar no sirve
    como objetivo para una mano que llega abierta."""
    txt = open(path, errors="replace").read()
    out, prev, first = {}, None, None
    for line in re.split(r"[\r\n]+", txt):
        m = re.search(r"TCP en el objeto \(mm\) \[(-?\d+), (-?\d+), (-?\d+)\].*cierre ([\d.]+)", line)
        if m:
            c, p = float(m.group(4)), [int(m.group(i)) / 1000 for i in (1, 2, 3)]
            if prev is not None and prev[1] == 0.0 and c > 0 and first is None:
                first = prev[0]
            if c == 0.0:
                first = None
            prev = (p, c)
            continue
        g = re.search(r"demostración grabada \(\w+, subió -?\d+ mm\); (\d+) en .*demos\.jsonl", line)
        if g:
            if first is not None:
                out[int(g.group(1))] = first
            first = None
    return out


def load(demos=os.path.join(DEMOS, "demos.jsonl"), log=os.path.join(DEMOS, "teleop.log"), diametro=None,
         pose="cierre", lado="R", objeto="banana", variante=None, lugar="mesa_cocina"):
    """[(θ dict, postura, sostenido, n.º)] únicos y válidos (cierre > 0); con `diametro`, sólo las de ese objeto (las
    grabadas antes de guardar el diámetro son de la banana de 4,375 cm)"""
    pre = pre_lift_from_log(log) if os.path.exists(log) else {}
    close = close_start_from_log(log) if os.path.exists(log) and pose == "cierre" else {}
    from sam_manipulacion import agarre as A, kin
    IK = A.ArmIK(kin.Urdf(os.path.join(PKG, "urdf", "sam.urdf")), lado)
    sys.path.insert(0, os.path.join(PKG, "tools"))
    import build_house_manip as BH
    simetrico = BH.OBJECTS.get(objeto, {}).get("simetrico", False)
    rows, seen = [], set()
    for i, line in enumerate(open(demos), 1):
        d = json.loads(line)
        if d["cierre"] <= 0.05:              # grabada con la mano abierta: no es un agarre
            continue
        if (d.get("lado", "R") != lado or d.get("objeto", "banana") != objeto or d.get("variante") != variante
                or d.get("lugar", "mesa_cocina") != lugar):
            continue
        if diametro is not None and abs(d.get("diametro", 0.04375) - diametro) > 0.002:
            continue
        # la misma demostración grabada varias veces (versión anterior): mismo objeto, misma pose
        # misma colocación del objeto y mismo resultado = la misma demostración grabada dos veces (un reintento tras
        # un fallo sí cuenta); sin colocación guardada, la pose del objeto (2 cm)
        c_ = d.get("colocada")
        # + la mano en el objeto (1 cm): un segundo agarre del mismo objeto tras «b» es otra demostración (2026-11-26)
        key = ((round(c_["x"], 3), round(c_["y"], 3), round(c_["rumbo"], 2), bool(d["sostenido"]),
                tuple(np.round(np.array(d["tcp_obj"]) * 100).astype(int))) if c_ else
               tuple(np.round(np.array(d["obj_bf"][:3]) * 50).astype(int)) + (round(d["obj_bf"][3], 1),))
        if key in seen:
            continue
        seen.add(key)
        altura = d["obj_bf"][2] - d.get("z_mesa", 0.718)
        ok = altura >= MIN_ALTURA
        # relación mano–objeto EN EL MARCO DEL OBJETO tal cual (la banana gira con la mano al subir, así que la
        # rotación relativa se conserva); la posición, la de antes de subir (log). En la ejecución:
        # T_mano = T_objeto · T_rel, sin suponer nada sobre el reposo del objeto.
        if "tcp_obj_pre" in d:               # pose REAL antes de levantar (desde 0e8fa3b+): la mejor
            p, Rr = np.array(d["tcp_obj_pre"]), np.array(d["R_obj_pre"])
        else:                                # antes: objetivo de la IK desde el log (no la pose real)
            p, Rr = np.array(pre.get(i, d["tcp_obj"])), np.array(d["R_obj"])
        # rotación de la mano en base_footprint (no cambia al subir) → objeto antes de subir → marco plano
        Rh = IK.fk([d["brazo"][n] for n in A.arm_joints(lado)], {"HipPitch": d["lean"]})[:3, :3]
        Ro = Rh @ Rr.T
        Rf = flat(Ro, simetrico)
        pf = Rf.T @ Ro @ p                   # TCP respecto del objeto, en el marco plano
        if i in close:                       # pose con la mano abierta al empezar a cerrar (objeto en reposo: el
            pc = np.array(close[i])          # marco plano, o dado vuelta alrededor de su eje x)
            pf = pc * [1, -1, -1] if Ro[2, 2] < 0 else pc
        rv = Rotation.from_matrix(Rf.T @ Rh).as_rotvec()
        th = dict(zip(CONT, [*pf, *rv, d["cierre"], d["lean"], d.get("knee", 0.0)]))
        rows.append((th, d["postura"], ok, i))
    return rows


def outliers(rows, max_ang=1.2):
    """índices de demostraciones cuya rotación relativa está a más de max_ang rad de la mediana (p. ej. la banana se
    dio vuelta y su marco quedó con z abajo: la relación en ese marco no se parece a las demás)"""
    R = [Rotation.from_rotvec([th["rx"], th["ry"], th["rz"]]) for th, *_ in rows]
    med = Rotation.from_rotvec(np.median([r.as_rotvec() for r in R], axis=0))
    return {rows[k][3] for k, r in enumerate(R) if (med.inv() * r).magnitude() > max_ang}


def fit(rows, kmax=3, seed=0):
    from sklearn.mixture import GaussianMixture
    model = {"cont": CONT, "posturas": {}}
    out = outliers(rows)
    model["descartadas"] = sorted(out)
    rows = [r for r in rows if r[3] not in out]
    for post in ("pinza", "fuerza"):
        X = np.array([[th[k] for k in CONT] for th, p, ok, _ in rows if p == post and ok])
        n = sum(1 for _, p, _, _ in rows if p == post)
        e = {"intentos": n, "exitos": len(X)}
        if len(X) >= 2:
            best = None
            for k in range(1, min(kmax, max(1, len(X) // 4)) + 1):
                g = GaussianMixture(k, covariance_type="full", reg_covar=1e-4, random_state=seed).fit(X)
                if best is None or g.bic(X) < best[0]:
                    best = (g.bic(X), g)
            g = best[1]
            e.update({"k": int(g.n_components), "pesos": g.weights_.tolist(), "medias": g.means_.tolist(),
                      "covs": g.covariances_.tolist()})
        model["posturas"][post] = e
    return model


def mirror_theta(th):
    """agarre de una mano → el de la otra: espejo respecto del plano x-z del robot (la banana es simétrica y la mano
    izquierda es la imagen especular de la derecha: R_izq ≈ M R_der M, M = diag(1, −1, 1)): py, rx y rz cambian de signo"""
    out = dict(th)
    for k in ("py", "rx", "rz"):
        out[k] = -th[k]
    return out


def sample(model, rng, scale=1.0, lado=None):
    """θ nuevo: postura según su tasa de éxito (Beta), componente según su peso, gaussiana (cov × scale²). Con `lado`
    distinto del del modelo, el agarre se espeja (mirror_theta)."""
    usable = {k: e for k, e in model["posturas"].items() if "pesos" in e}
    keys = list(usable)
    w = np.array([(usable[k]["exitos"] + 1) / (usable[k]["intentos"] + 2) * usable[k]["exitos"] for k in keys])
    post = keys[rng.choice(len(keys), p=w / w.sum())]
    e = usable[post]
    j = rng.choice(len(e["pesos"]), p=e["pesos"])
    x = rng.multivariate_normal(e["medias"][j], np.array(e["covs"][j]) * scale ** 2)
    th = {"knee": 0.0, **dict(zip(model.get("cont", CONT), map(float, x)))}
    th["knee"] = float(np.clip(th["knee"], -0.5, 0.5))
    th["cierre"] = float(np.clip(th["cierre"], 0.3, 1.0))
    th["lean"] = float(np.clip(th["lean"], -0.8, 0.1))
    th["postura"], th["origen"] = post, f"{post}#{j}"
    if lado is not None and lado != model.get("lado", "R"):
        th = mirror_theta(th)
        th["origen"] += " (espejado)"
    return th


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit")
    f.add_argument("--out", default=os.path.join(PKG, "config", "grasp_demo_gmm.json"))
    f.add_argument("--diametro", type=float, default=None, help="sólo demostraciones de ese diámetro (m)")
    f.add_argument("--lado", choices=["R", "L"], default="R")
    f.add_argument("--objeto", default="banana")
    f.add_argument("--lugar", default="mesa_cocina", help="sólo demostraciones de ese lugar (sofa, mesa_sala, …)")
    f.add_argument("--variante", default=None, help="p. ej. «anillos» (botella con anillos)")
    f.add_argument("--pose", choices=["cierre", "pre"], default="cierre",
                   help="cierre: TCP al empezar a cerrar (mano abierta); pre: antes de levantar")
    r = sub.add_parser("resumen")
    r.add_argument("model")
    a = ap.parse_args()
    if a.cmd == "fit":
        rows = load(diametro=a.diametro, pose=a.pose, lado=a.lado, objeto=a.objeto, variante=a.variante, lugar=a.lugar)
        for th, p, ok, i in rows:
            print(f"  demo {i:2d} {'SOSTENIDA' if ok else 'fallida  '} {p:6s} TCP (mm) "
                  f"{np.round(1000 * np.array([th['px'], th['py'], th['pz']])).astype(int).tolist()}  rot "
                  f"{np.round([th['rx'], th['ry'], th['rz']], 2).tolist()}  cierre {th['cierre']:.1f} torso {th['lean']:+.2f}")
        m = fit(rows)
        print("descartadas por rotación atípica:", m["descartadas"])
        m["n_demos"], m["n_sostenidas"] = len(rows), sum(ok for _, _, ok, _ in rows)
        m["lado"], m["objeto"], m["variante"], m["lugar"] = a.lado, a.objeto, a.variante, a.lugar
        json.dump(m, open(a.out, "w"), indent=1)
        print(f"{len(rows)} demostraciones únicas, {m['n_sostenidas']} sostenidas → {a.out}")
        a.model = a.out
    m = json.load(open(a.model))
    for k, e in m["posturas"].items():
        print(f"  {k:7s} {e['exitos']:2d}/{e['intentos']:2d}" + (f"  GMM de {e['k']} componentes" if "k" in e else ""))


if __name__ == "__main__":
    main()
