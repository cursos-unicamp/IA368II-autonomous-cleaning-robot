#!/usr/bin/env python3
"""Agarre físico con un GMM (Gaussian Mixture Model) aprendido de intentos en la simulación.

Idea: no hay demostraciones humanas, así que se generan en la simulación. pick_check.py --explorar prueba agarres
FÍSICOS (sin pegar) con parámetros θ al azar y guarda si el objeto quedó sostenido. Este módulo ajusta, con los
intentos exitosos, un GMM sobre [c, θ] (c = rasgos del objeto: ancho y alto medidos por el detector) y propone
agarres muestreando θ ~ p(θ | c) por regresión con mezcla de gaussianas (GMR, condicionando cada componente a c).
Las variables discretas (preforma y postura de cierre) separan los modelos: un GMM por combinación, elegida con la
tasa de éxito observada (media de una Beta(1+éxitos, 1+fracasos)) por la verosimilitud de c en ese modelo.

    python3 tools/grasp_gmm.py fit 'results/sam/pick/gmm/ronda*/**/report.json' --out config/grasp_gmm.json
    python3 tools/grasp_gmm.py resumen config/grasp_gmm.json

θ (modo dedos abajo), en el marco de la mano IZQUIERDA (la derecha en espejo: rumbo y dv cambian de signo):
  dz   altura del TCP sobre la por defecto (m)          du, dv  TCP respecto del eje del objeto, en el rumbo
  yaw  rumbo del eje z de la muñeca (lado del pulgar)    a       apriete: 0 = postura de contacto, 1 = cerrada
  tilt inclinación de los dedos: hacia el pulgar (> 0) o hacia el lado opuesto (< 0), en el plano de la pinza
  pre  preforma (agarre.DOWN_PREFORMS)                   post    postura de cierre (pinza o fuerza)
"""
import argparse
import glob
import json
import math

import numpy as np

CONT = ("dz", "du", "dv", "yaw", "a", "tilt")
RANGES = {"dz": (-0.01, 0.04), "du": (-0.015, 0.015), "dv": (-0.015, 0.015),
          "yaw": (math.radians(-75), math.radians(105)), "a": (0.3, 1.0),   # yaw: lo que alcanza el brazo izquierdo
          "tilt": (-0.3, 0.8)}   # inclinación de los dedos respecto de la vertical, en el plano de la pinza (rad)
PRES = ("preforma_pinza", "preforma_abajo", "abierta")
POSTS = ("pinza", "fuerza")
FEATS = ("ancho", "alto")


def sample_uniform(rng):
    th = {k: float(rng.uniform(*RANGES[k])) for k in CONT}
    th["pre"] = PRES[rng.integers(len(PRES))]
    th["post"] = POSTS[rng.integers(len(POSTS))]
    return th


def to_side(th, side):
    """θ del marco izquierdo al lado pedido (la derecha es el espejo: rumbo y desplazamiento lateral)."""
    out = dict(th)
    if side == "R":
        out["yaw"], out["dv"] = -th["yaw"], -th["dv"]
    return out


def clip(th):
    for k in CONT:
        th[k] = float(np.clip(th[k], *RANGES[k]))
    return th


def load_trials(pattern, exclude=()):
    """Intentos ejecutados con θ (de los report.json de pick_check): [(c, θ, éxito)]. pattern: uno o varios glob
    separados por coma; exclude: subcadenas de ruta a descartar."""
    out = []
    files = sorted({f for pat in pattern.split(",") for f in glob.glob(pat, recursive=True)})
    for f in files:
        if any(x in f for x in exclude):
            continue
        for r in json.load(open(f))["reps"]:
            if "theta" in r and "sostenido" in r:
                out.append((r["c"], r["theta"], bool(r["sostenido"])))
    return out


def fit(trials, kmax=4, seed=0):
    from sklearn.mixture import GaussianMixture
    model = {"feats": FEATS, "cont": CONT, "ranges": RANGES, "combos": {}}
    trials = [(c, {**th, "tilt": th.get("tilt", 0.0)}, ok) for c, th, ok in trials]   # rondas sin inclinación
    for pre in PRES:
        for post in POSTS:
            T = [(c, th) for c, th, ok in trials if th["pre"] == pre and th["post"] == post and ok]
            n = sum(1 for _, th, _ in trials if th["pre"] == pre and th["post"] == post)
            entry = {"intentos": n, "exitos": len(T)}
            if len(T) >= 4:
                X = np.array([list(c) + [th[k] for k in CONT] for c, th in T])
                best = None
                for k in range(1, min(kmax, len(T) // 3) + 1):
                    g = GaussianMixture(k, covariance_type="full", reg_covar=1e-5, random_state=seed).fit(X)
                    bic = g.bic(X)
                    if best is None or bic < best[0]:
                        best = (bic, g)
                g = best[1]
                entry.update({"k": int(g.n_components), "pesos": g.weights_.tolist(), "medias": g.means_.tolist(),
                              "covs": g.covariances_.tolist()})
            model["combos"][f"{pre}|{post}"] = entry
    return model


def _gauss(x, mu, S):
    d = x - mu
    return math.exp(-0.5 * d @ np.linalg.solve(S, d)) / math.sqrt((2 * math.pi) ** len(x) * np.linalg.det(S))


def conditional(entry, c):
    """GMR: mezcla p(θ | c) de un GMM sobre [c, θ] → [(peso, media, cov)] y la verosimilitud p(c)."""
    nc = len(FEATS)
    comps, lik = [], 0.0
    for w, mu, S in zip(entry["pesos"], entry["medias"], entry["covs"]):
        mu, S = np.array(mu), np.array(S)
        mc, mt = mu[:nc], mu[nc:]
        Scc, Sct, Stt = S[:nc, :nc], S[:nc, nc:], S[nc:, nc:]
        K = np.linalg.solve(Scc, Sct).T                     # Σθc Σcc⁻¹
        pc = w * _gauss(np.array(c), mc, Scc)
        comps.append([pc, mt + K @ (np.array(c) - mc), Stt - K @ Sct])
        lik += pc
    for cp in comps:
        cp[0] = cp[0] / lik if lik > 0 else 1.0 / len(comps)
    return comps, lik


def sample(model, c, rng, eps=0.15):
    """θ propuesto para un objeto de rasgos c. Con probabilidad eps (o sin modelos), al azar (exploración)."""
    usable = {k: e for k, e in model["combos"].items() if "pesos" in e}
    if not usable or rng.random() < eps:
        th = sample_uniform(rng)
        th["origen"] = "azar"
        return th
    keys, scores, conds = [], [], []
    for k, e in usable.items():
        comps, lik = conditional(e, c)
        rate = (e["exitos"] + 1) / (e["intentos"] + 2)
        keys.append(k)
        scores.append(rate * max(lik, 1e-12))
        conds.append(comps)
    p = np.array(scores) / sum(scores)
    i = rng.choice(len(keys), p=p)
    comps = conds[i]
    j = rng.choice(len(comps), p=[cp[0] for cp in comps])
    x = rng.multivariate_normal(comps[j][1], comps[j][2] + 1e-9 * np.eye(len(CONT)))
    pre, post = keys[i].split("|")
    th = clip({**dict(zip(CONT, map(float, x))), "pre": pre, "post": post})
    th["origen"] = f"gmm:{keys[i]}#{j}"
    return th


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    f = sub.add_parser("fit")
    f.add_argument("pattern")
    f.add_argument("--out", required=True)
    f.add_argument("--excluir", nargs="*", default=[], help="subcadenas de ruta a descartar")
    r = sub.add_parser("resumen")
    r.add_argument("model")
    a = ap.parse_args()
    if a.cmd == "fit":
        trials = load_trials(a.pattern, a.excluir)
        m = fit(trials)
        m["n_intentos"] = len(trials)
        m["n_exitos"] = sum(ok for *_, ok in trials)
        json.dump(m, open(a.out, "w"), indent=1)
        print(f"{len(trials)} intentos, {m['n_exitos']} sostenidos → {a.out}")
        a.model = a.out
    m = json.load(open(a.model))
    for k, e in m["combos"].items():
        print(f"  {k:28s} {e['exitos']:3d}/{e['intentos']:3d}" + (f"  GMM de {e['k']} componentes" if "k" in e else ""))


if __name__ == "__main__":
    main()
