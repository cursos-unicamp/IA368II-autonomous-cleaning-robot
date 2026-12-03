#!/usr/bin/env python3
"""Árbol de comportamiento (py_trees) para «limpiar la mesa»: SAM recoge los objetos de un lugar y los tira a los
basureros. Las hojas llaman a las acciones de sam_skills.Sam (goto, perceive, home, pickup, drop_in_bin).

    clean_table (secuencia)
    ├── goto(place)
    ├── perceive                              objetos sobre la superficie → cola en el blackboard
    └── until_clear (repetir hasta que la cola esté vacía)
        └── next_object (secuencia)
            ├── not table_clear?
            ├── select_target                 siguiente objeto de la cola, con su mano
            ├── pickup_or_skip (selector)
            │   ├── retry ×3
            │   │   └── attempt (secuencia): rest_arm → visible? → home → pickup
            │   └── skip: home → mark_failed  (aceptamos no poder agarrarlo)
            ├── dispose (selector, sólo si sostiene)
            │   ├── held? → drop_in_bin → home
            │   └── not_held                  (el objeto no se sostuvo: ya quedó registrado)
            └── rest_arm                      el brazo colgando: el otro trabaja y la base gira sin barrer la mesa

    python3 sam_manipulacion/tools/bt_clean.py --place mesa_cocina --episodes 3

Evidencia en results/sam/bt/<place>/: árbol (dot/png/svg), registro de cada tick (bt.log), acciones
(acciones.jsonl), resumen por episodio (episodios.jsonl) y fotos (llegada, levantada, basurero).
"""
import argparse
import json
import os
import sys
import threading
import time

import py_trees
from py_trees.common import Status

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sam_skills  # noqa: E402

BB = "/clean"


class Action(py_trees.behaviour.Behaviour):
    """hoja que ejecuta una acción larga (segundos) en un hilo: RUNNING mientras corre, después SUCCESS o FAILURE
    según lo que devuelva `run()`"""

    def __init__(self, name):
        super().__init__(name)
        self.bb = self.attach_blackboard_client(name=name, namespace=BB)
        for k in ("objects", "target", "results"):
            self.bb.register_key(k, access=py_trees.common.Access.WRITE)
        self._th, self._ok = None, None

    def initialise(self):
        self._ok = None
        self._th = threading.Thread(target=self._go, daemon=True)
        self._th.start()

    def _go(self):
        try:
            self._ok = bool(self.run())
        except Exception as e:                  # una excepción en la acción = FAILURE (y queda en el registro)
            self.feedback_message = f"error: {e}"
            self._ok = False

    def update(self):
        if self._ok is None:
            return Status.RUNNING
        return Status.SUCCESS if self._ok else Status.FAILURE

    def run(self):
        raise NotImplementedError


class Condition(py_trees.behaviour.Behaviour):
    def __init__(self, name, fn):
        super().__init__(name)
        self.bb = self.attach_blackboard_client(name=name, namespace=BB)
        for k in ("objects", "target", "results"):
            self.bb.register_key(k, access=py_trees.common.Access.WRITE)
        self.fn = fn

    def update(self):
        return Status.SUCCESS if self.fn(self.bb) else Status.FAILURE


def build(sam, place):
    def goto():
        a = Action(f"goto({place})")
        a.run = lambda: sam.goto(place)
        return a

    def perceive():
        a = Action("perceive")

        def run():
            a.bb.objects = sam.perceive()
            return True
        a.run = run
        return a

    def select_target():
        a = Action("select_target")

        def run():
            a.bb.target = a.bb.objects.pop(0)
            a.feedback_message = f"{a.bb.target['name']} ({a.bb.target['side']})"
            return True
        a.run = run
        return a

    def home(tag):
        a = Action(f"home ({tag})")

        def run():
            t = a.bb.target
            if sam.hand[t["side"]]["cierre"] > 0:
                sam.release(t["side"])
            return sam.home(t["side"], t["name"])
        a.run = run
        return a

    def pickup():
        a = Action("pickup")

        def run():
            t = a.bb.target
            t["attempts"] = t.get("attempts", 0) + 1
            t["held"] = sam.pickup(t["name"], t["side"], t.get("T"))   # pose percibida (detector)
            return t["held"]
        a.run = run
        return a

    def drop_in_bin():
        a = Action("drop_in_bin")

        def run():
            t = a.bb.target
            t["in_bin"] = sam.drop_in_bin(t["name"], t["side"])
            return t["in_bin"]
        a.run = run
        return a

    def rest_arm(tag=None):
        a = Action(f"rest_arm ({tag})" if tag else "rest_arm")

        def run():
            t = a.bb.target
            if sam.hand[t["side"]]["cierre"] > 0:
                sam.release(t["side"])
            sam.home(t["side"], t["name"])          # primero arriba, fuera de la mesa; después colgando
            sam.arm_rest(t["side"])
            return True
        a.run = run
        return a

    def mark(tag):
        def fn(bb):
            bb.results = bb.results + [{**bb.target, "outcome": tag}]
            return True
        return Condition(f"mark_{tag}", fn)

    def visible_fn(bb):
        """antes de cada intento se vuelve a percibir: el objeto pudo moverse en el intento anterior"""
        for o in sam.perceive():
            if o["name"] == bb.target["name"]:
                bb.target.update(T=o["T"], side=o["side"], err_mm=o.get("err_mm"))
                return True
        return False
    visible = Action("visible?")
    visible.run = lambda: visible_fn(visible.bb)
    table_clear = Condition("table_clear?", lambda bb: not bb.objects)
    held = Condition("held?", lambda bb: sam.is_held(bb.target["name"]))

    # antes de percibir, el brazo cuelga: tras un intento fallido la mano quedaba sobre el objeto, lo tapaba y el
    # detector medía 47 mm y el rumbo al revés
    attempt = py_trees.composites.Sequence("attempt", memory=True, children=[rest_arm("clear view"), visible,
                                                                             home("before"), pickup()])
    retry = py_trees.decorators.Retry("retry x3", attempt, num_failures=3)
    skip = py_trees.composites.Sequence("skip", memory=True, children=[home("give up"), mark("failed")])
    pickup_or_skip = py_trees.composites.Selector("pickup_or_skip", memory=True, children=[retry, skip])
    # el objeto sostenido va al basurero; caiga adentro o no, el resultado se registra y se sigue
    to_bin = py_trees.composites.Selector("drop_or_note", memory=True, children=[
        py_trees.composites.Sequence("drop_ok", memory=True, children=[drop_in_bin(), mark("in_bin")]),
        mark("dropped_outside")])
    dispose = py_trees.composites.Selector("dispose", memory=True, children=[
        py_trees.composites.Sequence("held_to_bin", memory=True, children=[held, to_bin, home("after")]),
        py_trees.behaviours.Success("not_held")])
    next_object = py_trees.composites.Sequence("next_object", memory=True, children=[
        py_trees.decorators.Inverter("objects_left?", table_clear), select_target(), pickup_or_skip, dispose,
        rest_arm()])
    # Repeat hasta que next_object falle (cola vacía) → FailureIsSuccess: la mesa quedó limpia
    until_clear = py_trees.decorators.FailureIsSuccess(
        "until_clear", py_trees.decorators.Repeat("repeat", next_object, num_success=-1))
    return py_trees.composites.Sequence("clean_table", memory=True, children=[goto(), perceive(), until_clear])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--place", default="mesa_cocina")
    ap.add_argument("--episodes", type=int, default=1)
    ap.add_argument("--layout", default="banana:R,botella_delgada:L",
                    help="objetos de la prueba y la zona (mano) donde se colocan")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-photos", action="store_true")
    ap.add_argument("--truth", action="store_true", help="percepción con la pose real (sin detector)")
    a = ap.parse_args()
    layout = dict(kv.split(":") for kv in a.layout.split(","))
    sam = sam_skills.Sam(a.place, out_dir=None, photos=not a.no_photos, seed=a.seed)
    sam.use_detector = not a.truth
    out = sam.out_dir
    log = open(os.path.join(out, "bt.log"), "a")
    root = build(sam, a.place)
    tree = py_trees.trees.BehaviourTree(root)
    try:
        py_trees.display.render_dot_tree(root, name="arbol_clean_table", target_directory=out)
    except Exception as e:                      # pydot/graphviz ausentes: sólo el árbol en texto
        print(f"(sin imagen del árbol: {e})")
    open(os.path.join(out, "arbol_clean_table.txt"), "w").write(py_trees.display.unicode_tree(root) + "\n")
    bb = py_trees.blackboard.Client(name="main", namespace=BB)
    for k in ("objects", "target", "results"):
        bb.register_key(k, access=py_trees.common.Access.WRITE)
    for ep in range(a.episodes):
        print(f"\n===== episodio {ep + 1}/{a.episodes}: {layout}", flush=True)
        sam.setup(layout)
        bb.objects, bb.target, bb.results = [], None, []
        tree.setup()
        root.stop(Status.INVALID)
        t0, last = time.time(), None
        while root.status not in (Status.SUCCESS, Status.FAILURE) or last is None:
            tree.tick()
            snap = py_trees.display.unicode_tree(root, show_status=True)
            if snap != last:                     # sólo cuando cambia algún estado
                log.write(f"\n--- episodio {ep + 1}, t {time.time() - t0:.1f} s\n{snap}\n")
                log.flush()
                last = snap
            time.sleep(0.2)
        res = {"episode": ep + 1, "layout": layout, "detector": not a.truth, "status": str(root.status),
               "results": [{k: v for k, v in r.items() if k != "T"} for r in bb.results],
               "seconds": round(time.time() - t0, 1)}
        with open(os.path.join(out, "episodios.jsonl"), "a") as f:
            f.write(json.dumps(res) + "\n")
        print(f"===== episodio {ep + 1}: {root.status}; " +
              ", ".join(f"{r['name']}: {r['outcome']} ({r.get('attempts', 0)} intentos)" for r in bb.results),
              flush=True)
        for s in "RL":
            sam.arm_rest(s)
    sam.shutdown()


if __name__ == "__main__":
    main()
