"""Detección geométrica de objetos sobre una superficie horizontal a partir de una nube (en base_footprint).

No usa la pose conocida de la mesa ni la forma de los objetos (sin IA, sin GPU):
  1. superficie: el plano horizontal con más puntos (RANSAC sobre z, normal ≈ +z) entre z_min y z_max; su huella
     es el rectángulo orientado (PCA) que contiene sus puntos;
  2. objetos: puntos por encima de la superficie y dentro de su huella → agrupaciones conexas (vóxeles de 1 cm,
     26-vecindad);
  3. por agrupación (de tools/objetos/percepcion.py en Gazebo): eje principal en el plano (PCA), largo/ancho/alto,
     caja orientada, clase por tamaño y punto de agarre según la clase:
       bola / botella de pie / caja → centro de los puntos de arriba (la parte de arriba se ve entera);
       plátano → el punto del cuerpo más cercano al centroide (el centroide de un arco cae fuera del cuerpo);
       botella acostada → centro del cuerpo.
"""
import math

import numpy as np
from scipy import ndimage

MIN_POINTS = 30


def find_surface(P, z_min=0.30, z_max=1.30, tol=0.006, bin_=0.004):
    """Plano horizontal dominante: la altura con más puntos (histograma fino), refinada con la mediana de sus
    puntos. Devuelve {top, center(xy), size(xy), yaw, n} o None. z_min 0,30: los lugares bajos (mesa de la sala,
    sofá, cama) están a 0,38–0,40 m; la base de SAM (0,23 m) y el piso quedan fuera."""
    Q = P[(P[:, 2] > z_min) & (P[:, 2] < z_max)]
    if len(Q) < 200:
        return None
    h, edges = np.histogram(Q[:, 2], bins=np.arange(z_min, z_max + bin_, bin_))
    k = int(np.argmax(h))
    z0 = (edges[k] + edges[k + 1]) / 2
    sel = np.abs(Q[:, 2] - z0) < tol
    top = float(np.median(Q[sel, 2]))
    S = Q[np.abs(Q[:, 2] - top) < tol]
    if len(S) < 200:
        return None
    xy = S[:, :2]
    c = xy.mean(0)
    w, v = np.linalg.eigh(np.cov((xy - c).T))
    ax = v[:, np.argmax(w)]
    yaw = math.atan2(ax[1], ax[0])
    R = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
    L = (xy - c) @ R.T
    lo, hi = np.percentile(L, [0.5, 99.5], axis=0)
    center = c + ((lo + hi) / 2) @ R
    surf = {"top": top, "center": center, "size": hi - lo, "yaw": yaw, "n": int(len(S)), "rugosidad": 0.0}
    # superficie blanda o irregular (colchón: 0,33–0,39 m): el pico del histograma queda bajo el nivel donde se
    # apoyan los objetos y el resto del colchón salía como un «objeto» acostado de 62 × 21 cm. Si en la franja de
    # ±3 cm el percentil 90 está > 3 mm sobre la mediana, el tablero pasa a ser el percentil 99 de la franja.
    band = Q[in_surface(Q[:, :2], surf) & (np.abs(Q[:, 2] - top) < 0.03), 2]
    if len(band) > 200:
        p50, p90, p99 = np.percentile(band, [50, 90, 99])
        if p90 - p50 > 0.003:
            surf["rugosidad"] = float(p99 - top)
            surf["top"] = float(p99)
    return surf


def in_surface(xy, surf, margin=-0.005):
    c, (sx, sy), yaw = surf["center"], surf["size"], surf["yaw"]
    d = xy - c
    lx = d[:, 0] * math.cos(yaw) + d[:, 1] * math.sin(yaw)
    ly = -d[:, 0] * math.sin(yaw) + d[:, 1] * math.cos(yaw)
    return (np.abs(lx) <= sx / 2 + margin) & (np.abs(ly) <= sy / 2 + margin)


def clusters(P, voxel=0.01):
    idx = np.floor((P - P.min(0)) / voxel).astype(int)
    grid = np.zeros(idx.max(0) + 1, bool)
    grid[tuple(idx.T)] = True
    lab, n = ndimage.label(grid, structure=np.ones((3, 3, 3)))
    pl = lab[tuple(idx.T)]
    return [np.flatnonzero(pl == k) for k in range(1, n + 1)]


def classify(length, width, height, flat=0.0):
    """Por tamaño (Gazebo). Alargado = largo ≥ 2 × ancho. Compactos: «caja» si la cara de arriba es plana (fracción
    de puntos a ≤ 4 mm de la cima ≥ 0,2: desde arriba se ve entera), «bola_papel» si sólo se ve un casquete.
    De pie: > 10,5 cm (antes 12: la lata de 12,2 cm medía 11,9–12,1 con el percentil 99 y salía «caja» 3 de 4
    veces; la taza, de 9 cm, sigue siendo «caja»)."""
    if height > 0.105:
        return "botella_de_pie"
    if length >= 2.0 * max(width, 1e-3) or length >= 0.12:
        # botella acostada: sección redonda (ancho ≈ alto, Ø ≥ 5,6 cm). La banana gruesa (Ø 5,25 cm desde el
        # 2026-11-25) superaba los 5 cm de alto y salía «botella_acostada»; su arco la hace más ancha que alta
        # (vista: 6,3 × 5,25 cm, 1,2×), y es más baja que la botella con anillos (5,8 cm)
        return "botella_acostada" if height > 0.056 and width < 1.15 * height else "platano"
    if flat >= 0.2:
        return "caja"
    return "bola_papel"


def describe(obj, top_z):
    xy = obj[:, :2]
    c = xy.mean(0)
    w, v = np.linalg.eigh(np.cov((xy - c).T))
    axis = v[:, np.argmax(w)]
    perp = np.array([-axis[1], axis[0]])
    u, s = (xy - c) @ axis, (xy - c) @ perp
    ulo, uhi = np.percentile(u, [1, 99])
    slo, shi = np.percentile(s, [1, 99])
    length, width = float(uhi - ulo), float(shi - slo)
    zmax = float(np.percentile(obj[:, 2], 99))
    height = zmax - top_z
    center_xy = c + axis * (ulo + uhi) / 2 + perp * (slo + shi) / 2
    flat = float(np.mean(obj[:, 2] > zmax - 0.004))
    kind = classify(length, width, height, flat)
    yaw = math.atan2(axis[1], axis[0])
    if yaw > math.pi / 2:
        yaw -= math.pi
    elif yaw <= -math.pi / 2:
        yaw += math.pi
    if kind == "platano":
        # a lo largo del eje: el centro de la extensión, no el centroide de los puntos (desde la cabeza se ven más
        # puntos del extremo cercano y el centroide se corría 17–20 mm hacia él)
        d = np.linalg.norm(xy - (c + axis * (ulo + uhi) / 2), axis=1)
        gxy = xy[d <= np.percentile(d, 5) + 0.01].mean(0)
        # perpendicular al eje: centro de la extensión de la cara de arriba a ≤ 3 cm del punto, a lo largo del eje
        # (desde la cabeza se ve también la cara frontal y el punto se corría ~15 mm hacia la cámara)
        topm = obj[:, 2] > zmax - 0.006
        rel = xy - gxy
        sel = topm & (np.abs(rel @ axis) <= 0.03)
        if sel.sum() >= 10:
            lo, hi = np.percentile(rel[sel] @ perp, [5, 95])
            gxy = gxy + perp * (lo + hi) / 2
    elif kind == "botella_de_pie":
        # desde la cabeza, sobre la barra, la tapa queda casi a la altura de la cámara: no se ve la tapa sino la pared
        # que mira a la cámara (el «centro de lo de arriba» caía un radio, 33 mm, hacia la cámara). Se ajusta un
        # círculo (Kåsa) a los puntos de los últimos 5 cm: su centro es el eje aunque se vea sólo un arco.
        band = xy[obj[:, 2] > zmax - 0.05]
        gxy = circle_center(band)
        if gxy is None:
            gxy = band.mean(0)
    elif kind in ("bola_papel", "caja"):
        # la parte de arriba se ve entera desde la cabeza: centro de su extensión (3 mm bajo la cima; con más, en
        # vistas rasantes entra el borde de la cara frontal y el centro se corre hacia la cámara)
        topp = xy[obj[:, 2] > zmax - (0.02 if kind == "botella_de_pie" else 0.003)]
        lo, hi = np.percentile(topp, [3, 97], axis=0)
        gxy = (lo + hi) / 2
    else:
        gxy = center_xy
    return {"kind": kind, "points": int(len(obj)),
            "center": [float(center_xy[0]), float(center_xy[1]), float(top_z + height / 2)],
            "size": [round(length, 4), round(width, 4), round(height, 4)], "yaw": float(yaw),
            "elongated": kind in ("platano", "botella_acostada"), "plano_arriba": round(flat, 3),
            "grasp": [float(gxy[0]), float(gxy[1]), zmax]}


def circle_center(xy, rmin=0.012, rmax=0.07):
    """Centro del círculo que mejor ajusta los puntos xy (mínimos cuadrados algebraicos); None si no es plausible."""
    if len(xy) < 15:
        return None
    A = np.c_[2 * xy, np.ones(len(xy))]
    b = (xy ** 2).sum(1)
    (cx, cy, c0), *_ = np.linalg.lstsq(A, b, rcond=None)
    r2 = c0 + cx * cx + cy * cy
    if r2 <= 0 or not (rmin <= math.sqrt(r2) <= rmax):
        return None
    return np.array([cx, cy])


def detect(P, surf=None, max_h=0.30, max_range=1.2):
    """Superficie y objetos (de mayor a menor) en la nube P (N×3, base_footprint), a ≤ max_range (m, en el plano)
    del robot: más lejos la cabeza ve otros muebles (la mesada de la pared de la cocina, a 2,2 m)."""
    P = P[np.hypot(P[:, 0], P[:, 1]) <= max_range]
    surf = surf or find_surface(P)
    if surf is None:
        return None, []
    top = surf["top"]
    # en una superficie irregular el borde es redondeado (colchón): la parte plana empieza unos cm hacia adentro y los
    # objetos junto al borde quedaban fuera de la huella (sin detectar, o recortados: 9–18 mm de error). Ahí la huella
    # se agranda 6 cm; en las mesas y el sofá no (entrarían los apoyabrazos)
    margin = 0.06 if surf.get("rugosidad", 0) > 0 else -0.005
    A = P[in_surface(P[:, :2], surf, margin) & (P[:, 2] > top + 0.006) & (P[:, 2] < top + max_h)]
    if len(A) < MIN_POINTS:
        return surf, []
    out = [describe(A[i], top) for i in clusters(A) if len(i) >= MIN_POINTS]
    # grupos más grandes que cualquier objeto de la prueba (40 cm) o, en una superficie irregular, de menos de 2 cm de
    # alto: son parte del mueble (pliegues del colchón, cojines)
    out = [o for o in out if o["size"][0] <= 0.40 and not (surf.get("rugosidad", 0) > 0 and o["size"][2] < 0.02)]
    return surf, sorted(out, key=lambda o: -o["points"])
