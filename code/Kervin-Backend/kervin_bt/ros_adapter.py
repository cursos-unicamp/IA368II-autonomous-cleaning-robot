"""Modo observador (versión A): escucha en ROS 2 las órdenes que el orquestador manda al robot y sus estados.

No publica nada: no manda órdenes ni cambia lo que hace SAM. Órdenes (= tool calls del orquestador):
    /pepper/fetch      JSON {"clear": lugar} → clear_surface · {"object": x} o texto → bring_object
    /pepper/go_to      lugar o JSON {"place"}  → go_to_place
    /pepper/clean_cmd  "start [zona]"          → clean_area
    /pepper/dock_cmd   "dock"                  → charge
Estados: /pepper/fetch_status (phase), /pepper/place_status (phase), /pepper/clean_status (state),
/pepper/dock_status (state). Cada fase enciende la hoja del árbol con esa primitiva (puntero que sólo avanza).

Además:
  /behavior_tree_log  (nav2_msgs/BehaviorTreeLog) → árbol de Nav2 (bt_navigator) en vivo, venga de quien venga.
  /sam/cmd_vel        → "Teleoperar" (cruceta de la app) cuando llega velocidad y nadie más mueve la base:
                        ni Nav2 (/cmd_vel_nav), ni una tarea observada, ni la base de carga, ni visitor_approach.
                        (rclpy no dice quién publicó un mensaje: es una regla, no una certeza.)
"""
import time
import asyncio
import json
import threading

TAKE = ("gracias", "dáme", "dame", "toma", "la tomo", "soltar", "suelta", "listo",
        "obrigad", "solta", "solte", "pego", "peguei", "valeu")
FETCH_PHASE = {"going": {"IrPara"}, "looking": {"OlharSuperficie", "Buscar"}, "approaching": {"Aproximar"},
               "reaching": {"Pegar"}, "grasping": {"Pegar"}, "delivering": {"IrPara"}, "offering": {"Entregar"}}
FETCH_FAIL = {"dropped", "not_found", "unreachable", "nav_failed", "error", "busy"}
DOCK_PHASE = {"TO_PREDOCK": {"IrPara"}, "SEEK": {"BuscarFeixeIR"}, "APPROACH": {"Acoplar"}, "LOST": {"Acoplar"}}


def start(system, loop: asyncio.AbstractEventLoop):
    """Arranca un nodo rclpy en un hilo. Devuelve el hilo (o lanza ImportError si no hay ROS 2)."""
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from action_msgs.msg import GoalStatusArray
    from nav2_msgs.msg import BehaviorTreeLog
    from std_msgs.msg import String

    def run(coro):
        asyncio.run_coroutine_threadsafe(coro, loop)

    class Observer(Node):
        def __init__(self):
            super().__init__("kervin_bt_observer")
            sub = lambda topic, cb: self.create_subscription(String, topic, cb, 10)
            sub("/pepper/fetch", self.on_fetch)
            sub("/pepper/go_to", self.on_go_to)
            sub("/pepper/clean_cmd", self.on_clean)
            sub("/pepper/dock_cmd", self.on_dock)
            sub("/pepper/fetch_status", self.st_fetch)
            sub("/pepper/place_status", self.st_place)
            sub("/pepper/clean_status", self.st_clean)
            sub("/pepper/dock_status", self.st_dock)
            self.create_subscription(BehaviorTreeLog, "/behavior_tree_log", self.on_bt_log, 50)
            self.create_subscription(Twist, "/sam/cmd_vel", self.on_cmd, 20)
            self.create_subscription(Twist, "/cmd_vel_nav", self.on_cmd_nav, 20)
            sub("/pepper/visitor_status", self.on_visitor)
            self.cleaning = self.docking = False
            self.t_nav = self.t_teleop = 0.0
            self.dock_state, self.visitor_phase, self.teleop = "IDLE", "", False
            self.create_timer(0.5, self.teleop_watch)
            self.goal_done = set()
            for w in ("navigate_to_pose", "navigate_through_poses"):
                self.create_subscription(GoalStatusArray, f"/{w}/_action/status",
                                         lambda m, w=w: self.on_nav_status(w, m), 10)
            self.get_logger().info("Observando órdenes y estados del robot (no publica nada)")

        @staticmethod
        def _j(s):
            try:
                d = json.loads(s)
                return d if isinstance(d, dict) else None
            except ValueError:
                return None

        # ------------------------------------------------ órdenes
        def on_fetch(self, m):
            d = self._j(m.data)
            if d and d.get("clear"):
                run(system.robot_start("clear_surface", str(d["clear"]), f"limpe {d['clear']}"))
            elif d and d.get("object"):
                run(system.robot_start("bring_object", str(d["object"]), f"me traga {d['object']}"))
            elif not d and m.data.strip() and not any(w in m.data.lower() for w in TAKE):
                run(system.robot_start("bring_object", m.data.strip(), f"me traga {m.data.strip()}"))

        def on_go_to(self, m):
            d = self._j(m.data)
            if d and d.get("cancel"):
                return
            place = (d or {}).get("place") or m.data.strip()
            if place:
                run(system.robot_start("go_to_place", place, f"vá para {place}"))

        def on_clean(self, m):
            s = m.data.strip()
            if s.startswith("start"):
                zone = s[5:].strip() or "casa"
                self.cleaning = False
                run(system.robot_start("clean_area", zone, f"limpe {zone}"))

        def on_dock(self, m):
            if m.data.strip() == "dock":
                self.docking = False
                run(system.robot_start("charge", "base", "vá carregar"))

        # ------------------------------------------------ estados
        def st_fetch(self, m):
            if system.robot_intent not in ("clear_surface", "bring_object"):
                return
            d = self._j(m.data) or {}
            ph = d.get("phase")
            if ph == "going" and isinstance(d.get("clear"), list):
                run(system.robot_objects([str(o) for o in d["clear"]]))
            if ph in FETCH_PHASE:
                run(system.robot_phase(FETCH_PHASE[ph]))
            elif ph == "released" and ("cleared" in d or "restocked" in d):
                run(system.robot_end(True, d.get("text", "")))
            elif ph == "released":
                run(system.robot_phase({"Soltar"}))
            elif ph == "delivered":
                run(system.robot_end(True, d.get("text", "")))
            elif ph in FETCH_FAIL:
                run(system.robot_end(False, f"sam_fetch: {ph} {d.get('text', '')}"))

        def st_place(self, m):
            if system.robot_intent != "go_to_place":
                return
            ph = (self._j(m.data) or {}).get("phase")
            if ph == "going":
                run(system.robot_phase({"IrPara"}))
            elif ph == "arrived":
                run(system.robot_end(True, "place_navigator: chegou"))
            elif ph in ("failed", "canceled"):
                run(system.robot_end(False, f"place_navigator: {ph}"))

        def st_clean(self, m):
            if system.robot_intent != "clean_area":
                return
            st = (self._j(m.data) or {}).get("state")
            if st == "CLEANING":
                self.cleaning = True
                run(system.robot_phase({"PercorrerFaixas"}))
            elif st == "DONE":
                run(system.robot_end(True, "cleaner: terminou"))
            elif st == "IDLE" and self.cleaning:
                run(system.robot_end(False, "cleaner: parada"))

        # ------------------------------------------------ Nav2 y cruceta
        def on_bt_log(self, m):
            ch = [(e.node_name, int(getattr(e, "uid", 0)), e.previous_status, e.current_status) for e in m.event_log]
            if ch:
                run(system.nav_log(ch))

        def on_nav_status(self, which, m):
            # 4 SUCCEEDED, 5 CANCELED, 6 ABORTED: una vez por meta
            res = {4: "success", 5: "canceled", 6: "failure"}
            for g in m.status_list:
                gid = bytes(g.goal_info.goal_id.uuid)
                if g.status in res and gid not in self.goal_done:
                    self.goal_done.add(gid)
                    if len(self.goal_done) > 500:
                        self.goal_done.clear()
                    run(system.nav_finish(which, res[g.status]))

        def on_cmd_nav(self, _m):
            self.t_nav = time.monotonic()

        def on_visitor(self, m):
            self.visitor_phase = (self._j(m.data) or {}).get("phase", m.data)

        def on_cmd(self, m):
            now = time.monotonic()
            moving = abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3
            busy = (now - self.t_nav < 1.0 or self.dock_state not in ("IDLE", "CHARGING", "")
                    or self.visitor_phase in ("searching", "approaching", "facing")
                    or (system.robot_intent not in (None, "teleop")))
            if moving and not busy:
                self.t_teleop = now
                if not self.teleop:
                    self.teleop = True
                    run(system.robot_start("teleop", "direcional", "movimento manual com o direcional"))

        def teleop_watch(self):
            if self.teleop and time.monotonic() - self.t_teleop > 3.0:
                self.teleop = False
                if system.robot_intent == "teleop":
                    run(system.robot_end(True, "Fim do movimento manual (3 s sem ordens)"))

        def st_dock(self, m):
            self.dock_state = (self._j(m.data) or {}).get("state", "IDLE")
            if system.robot_intent != "charge":
                return
            st = (self._j(m.data) or {}).get("state", "")
            if st in DOCK_PHASE:
                self.docking = True
                run(system.robot_phase(DOCK_PHASE[st]))
            elif st == "CHARGING":
                run(system.robot_end(True, "autodock: carregando"))
            elif "FAIL" in st or (st == "IDLE" and self.docking):
                run(system.robot_end(False, f"autodock: {st}"))

    def spin():
        rclpy.init()
        node = Observer()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()

    t = threading.Thread(target=spin, daemon=True, name="ros-observer")
    t.start()
    return t
