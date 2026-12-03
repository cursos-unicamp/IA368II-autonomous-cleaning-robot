"""Aproximación fina de la base diferencial de SAM a una pose (x, y, yaw), en lazo cerrado.

Nav2 deja a SAM a 5–25 cm del objetivo (tolerancia del goal checker y huella que no entra bajo la mesa); el agarre
aprendido de Ervin necesita la base a ~2 cm y ~3° de la pose frente al mueble. Este controlador termina el camino
con /sam/cmd_vel y la pose real (/sam/odom_groundtruth, que en la casa es el mismo marco que map):

  1. Llega por la recta del objetivo, desde atrás: con e = error en el marco del objetivo (ex a lo largo, ey de
     costado, eth de rumbo), v = k_x·(−ex) (saturado) y el rumbo deseado corrige el costado
     (dy/dt = v·sin eth → eth_des = −atan(k_y·ey) yendo hacia adelante, +atan(k_y·ey) en reversa).
  2. Con |ex| ≤ tol: si |ey| > tol retrocede `backoff` m y vuelve a entrar (hasta `retries` veces); si no, gira en
     el lugar hasta |eth| ≤ tol_yaw.

El punto que se controla es base_footprint de sam_ros2.lua (punto medio del eje de las ruedas): ahí el giro en el
lugar no mueve el punto. Quien llama convierte la pose objetivo a ese punto.

`approach(...)` no sabe nada de ROS: recibe funciones para leer la pose, mandar la velocidad, el reloj y esperar;
así se prueba con un modelo de uniciclo (test/test_fine_approach.py).
"""
import math


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def errors(pose, goal):
    """(ex, ey, eth) de `pose` en el marco de `goal`; ex < 0 = detrás del objetivo."""
    x, y, th = pose
    gx, gy, gth = goal
    c, s = math.cos(gth), math.sin(gth)
    dx, dy = x - gx, y - gy
    return c * dx + s * dy, -s * dx + c * dy, wrap(th - gth)


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class Params:
    def __init__(self, tol_xy=0.02, tol_yaw=math.radians(3.0), v_max=0.10, v_min=0.025, w_max=0.6, k_x=0.8,
                 k_y=6.0, k_th=1.8, backoff=0.25, retries=3, timeout=90.0, rate=10.0, rot_center=(0.0, 0.0)):
        self.tol_xy, self.tol_yaw = tol_xy, tol_yaw
        self.v_max, self.v_min, self.w_max = v_max, v_min, w_max
        self.k_x, self.k_y, self.k_th = k_x, k_y, k_th
        self.backoff, self.retries = backoff, retries
        self.timeout, self.rate = timeout, rate
        # centro de giro real en el marco del robot respecto del eje medido (deslizamiento de las ruedas al girar
        # en el sitio): un giro Δ mueve el eje R(θ)(I − R(Δ))·rot_center; point_turn lo compensa de antemano
        self.rot_center = tuple(rot_center)


def line_cmd(e, p, target_ex=0.0):
    """Velocidad para llegar a ex = target_ex por la recta del objetivo (adelante o en reversa)."""
    ex, ey, eth = e
    d = target_ex - ex                       # > 0: hay que avanzar
    v = clip(p.k_x * abs(d), p.v_min, p.v_max) * (1 if d > 0 else -1)
    eth_des = -math.atan(p.k_y * ey) if v > 0 else math.atan(p.k_y * ey)
    eth_des = clip(eth_des, -0.8, 0.8)
    w = clip(p.k_th * wrap(eth_des - eth), -p.w_max, p.w_max)
    # con mucho error de rumbo, primero girar (si no, se aleja de la recta)
    if abs(wrap(eth_des - eth)) > 0.6:
        v = 0.0
    return v, w


def approach(get_pose, send_cmd, now, sleep, goal, p=None, log=None):
    """Lleva la base a `goal` (x, y, yaw en el marco de get_pose). Devuelve un dict con ok, error final y tiempos."""
    p = p or Params()
    t0 = now()
    dt = 1.0 / p.rate
    retries = 0
    mode = "line"                  # line → (backoff → line)* → turn
    target_ex = 0.0
    e = errors(get_pose(), goal)
    while True:
        if now() - t0 > p.timeout:
            send_cmd(0.0, 0.0)
            return {"ok": False, "why": "timeout", "ex": e[0], "ey": e[1], "eth_deg": math.degrees(e[2]),
                    "retries": retries, "t": now() - t0}
        e = errors(get_pose(), goal)
        ex, ey, eth = e
        if mode == "line":
            if abs(ex - target_ex) <= p.tol_xy * 0.5:
                if abs(ey) > p.tol_xy and retries < p.retries:
                    retries += 1
                    mode, target_ex = "backoff", -p.backoff
                    if log:
                        log(f"aproximación fina: costado {100 * ey:+.1f} cm; retrocedo y entro otra vez ({retries})")
                    continue
                mode = "turn"
                continue
            v, w = line_cmd(e, p, target_ex)
        elif mode == "backoff":
            if ex <= target_ex + p.tol_xy:
                mode, target_ex = "line", 0.0
                continue
            v, w = line_cmd(e, p, target_ex)
        else:   # turn
            if abs(eth) <= p.tol_yaw:
                send_cmd(0.0, 0.0)
                ok = abs(ex) <= p.tol_xy and abs(ey) <= p.tol_xy
                return {"ok": ok, "why": "" if ok else "fuera de tolerancia", "ex": ex, "ey": ey,
                        "eth_deg": math.degrees(eth), "retries": retries, "t": now() - t0}
            if abs(ex) > 2 * p.tol_xy:        # el giro lo sacó de la recta: volver a entrar
                mode = "line"
                continue
            v, w = 0.0, clip(-p.k_th * eth, -p.w_max, p.w_max)
            if abs(w) < 0.08:
                w = math.copysign(0.08, w)
        send_cmd(v, w)
        sleep(dt)


def pose_behind(goal, d):
    """Pose `d` m detrás de `goal`, con el mismo rumbo (para que Nav2 deje a SAM en la recta de entrada)."""
    gx, gy, gth = goal
    return gx - d * math.cos(gth), gy - d * math.sin(gth), gth


# --------------------------------------------------------------------------------------------------------------
# Estrategia de la casa (2026-11-28, medida por el subagente B): Nav2 sólo hasta un `staging` en espacio abierto
# (config/house.yaml manipulation.approach / bins.nav); desde ahí, recto hasta el punto, giro en el lugar al rumbo
# final y, si el giro (deslizamiento de las ruedas) dejó el punto fuera de tolerancia, correcciones cortas hacia
# adelante o marcha atrás (lo que pida menos giro) y otro giro. La salida es recta marcha atrás hasta el staging.

def rotate_to(get_pose, send_cmd, now, sleep, yaw, tol=math.radians(1.0), w_max=0.4, timeout=60.0, dt=0.1):
    t0 = now()
    while now() - t0 < timeout:
        e = wrap(yaw - get_pose()[2])
        if abs(e) < tol:
            break
        send_cmd(0.0, clip(1.2 * e, -w_max, w_max) if abs(e) > 0.05 else math.copysign(0.06, e))
        sleep(dt)
    send_cmd(0.0, 0.0)
    return abs(wrap(yaw - get_pose()[2]))


def drive_to(get_pose, send_cmd, now, sleep, x, y, reverse=None, tol=0.006, v_max=0.12, v_min=0.05, timeout=120.0,
             dt=0.1):
    """recto hasta (x, y) corrigiendo el rumbo hacia el punto; reverse None = lo que pida menos giro"""
    px, py, th = get_pose()
    if reverse is None:
        reverse = abs(wrap(math.atan2(y - py, x - px) - th)) > math.pi / 2
    sign = -1.0 if reverse else 1.0
    t0 = now()
    while now() - t0 < timeout:
        px, py, th = get_pose()
        d = math.hypot(x - px, y - py)
        if d < tol:
            break
        head = math.atan2(y - py, x - px) + (math.pi if reverse else 0.0)
        e = wrap(head - th)
        along = sign * ((x - px) * math.cos(th) + (y - py) * math.sin(th))
        if along < 0 and d < 0.05:         # se pasó: no dar la vuelta
            break
        v = sign * min(v_max, max(v_min, 0.6 * d + 0.015))     # v_min: por debajo la base no arranca
        w = clip(1.5 * e, -0.4, 0.4) if d > 0.03 else 0.0
        send_cmd(v if abs(e) < 0.5 else 0.0, w)
        sleep(dt)
    send_cmd(0.0, 0.0)
    px, py, _ = get_pose()
    return math.hypot(x - px, y - py)


def turn_shift(theta, dyaw, rc):
    """desplazamiento (mundo) del eje al girar dyaw en el sitio desde el rumbo theta, si el centro de giro está
    en rc (marco del robot, respecto del eje)"""
    cx, cy = rc
    c, s = math.cos(dyaw), math.sin(dyaw)
    lx, ly = cx - (c * cx - s * cy), cy - (s * cx + c * cy)      # (I − R(dyaw))·rc
    ct, st = math.cos(theta), math.sin(theta)
    return ct * lx - st * ly, st * lx + ct * ly


def turn_compensated(gx, gy, theta, gyaw, rc):
    if rc == (0.0, 0.0):
        return gx, gy
    dx, dy = turn_shift(theta, wrap(gyaw - theta), rc)
    return gx - dx, gy - dy


def point_turn(get_pose, send_cmd, now, sleep, goal, p=None, log=None):
    """del staging a `goal` (x, y, yaw del eje de las ruedas): recto, giro final y correcciones"""
    p = p or Params()
    t0 = now()
    gx0, gy0, gyaw = goal
    k = 0
    for k in range(p.retries + 1):
        px, py, th = get_pose()
        # punto al que ir para que, tras el giro final, el eje quede en la meta (giro sobre rot_center)
        th_end = math.atan2(gy0 - py, gx0 - px) if math.hypot(gx0 - px, gy0 - py) > 0.08 else th
        gx, gy = turn_compensated(gx0, gy0, th_end, gyaw, p.rot_center)
        d = math.hypot(gx - px, gy - py)
        if d > 0.004:
            if d > 0.08:                   # tramo largo: de frente (mirando al punto)
                rotate_to(get_pose, send_cmd, now, sleep, math.atan2(gy - py, gx - px), tol=math.radians(2.0))
                drive_to(get_pose, send_cmd, now, sleep, gx, gy, reverse=False, v_max=p.v_max)
            else:                          # corrección corta: de frente o marcha atrás, lo que gire menos
                head = math.atan2(gy - py, gx - px)
                rev = abs(wrap(head - th)) > math.pi / 2
                rotate_to(get_pose, send_cmd, now, sleep, head + (math.pi if rev else 0.0), tol=math.radians(2.0))
                drive_to(get_pose, send_cmd, now, sleep, gx, gy, reverse=rev, v_max=0.06)
        rotate_to(get_pose, send_cmd, now, sleep, gyaw, tol=min(p.tol_yaw * 0.5, math.radians(1.0)))
        ex, ey, eth = errors(get_pose(), goal)
        if log:
            log(f"aproximación fina, pasada {k + 1}: {100 * ex:+.1f} / {100 * ey:+.1f} cm, {math.degrees(eth):+.1f}°")
        if math.hypot(ex, ey) <= p.tol_xy and abs(eth) <= p.tol_yaw:
            return {"ok": True, "why": "", "ex": ex, "ey": ey, "eth_deg": math.degrees(eth), "retries": k,
                    "t": now() - t0}
        if now() - t0 > p.timeout:
            break
    ex, ey, eth = errors(get_pose(), goal)
    return {"ok": False, "why": "fuera de tolerancia", "ex": ex, "ey": ey, "eth_deg": math.degrees(eth),
            "retries": k, "t": now() - t0}


def back_out(get_pose, send_cmd, now, sleep, staging_xy, v_max=0.10):
    """salida: de espaldas al staging y recto marcha atrás hasta él (el mismo camino de entrada)"""
    px, py, _ = get_pose()
    sx, sy = staging_xy
    rotate_to(get_pose, send_cmd, now, sleep, math.atan2(sy - py, sx - px) + math.pi, tol=math.radians(2.0))
    return drive_to(get_pose, send_cmd, now, sleep, sx, sy, reverse=True, tol=0.02, v_max=v_max)
