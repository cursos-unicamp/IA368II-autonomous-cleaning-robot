"""Sistema de árboles: recibe la decisión del orquestador (intención + argumento), arma o reutiliza la rama,
la ejecuta (simulador) o la observa (robot por ROS 2), y deja que el monitor decida si la rama entra a la biblioteca.

No toca al orquestador: sólo recibe sus tool calls. Cada paso emite un evento para el panel (WebSocket).
"""
import asyncio
import time

from .catalog import INTENTS, SURFACE_OBJECTS, normalize_arg
from .trees import expand, leaves

MODE_TXT = {"reuse": "reutilizado", "variant": "argumento novo", "new": "ramo novo"}


class BTSystem:
    def __init__(self, library, planner, monitor, mode="simulador", speed=1.0, fail_script=None):
        self.lib, self.planner, self.monitor = library, planner, monitor
        self.mode = mode                              # "simulador" (ejecuta aquí) | "observador" (mira al robot)
        self.speed = speed
        self.fail_script = fail_script or {"Pegar(botella_cama_1)": 1}
        self.clients = set()
        self.current = None                           # estado efímero de la petición actual (para quien se conecte tarde)
        self.lock = asyncio.Lock()
        self._robot = None                            # ejecución observada en curso
        self.nav = None                               # árbol de Nav2 en vivo: {which, tree, status}
        self.manip = None                             # árbol de sam_fetch (manipulación) en vivo: {tree, status}
        self._nav_trees = {}

    # ---------------------------------------------------------------- eventos
    async def emit(self, ev: dict):
        c = self.current
        if c is not None:
            t = ev["t"]
            if t == "mission":
                c["tree"], c["status"] = ev["tree"], {}
            elif t == "status":
                c["status"][ev["id"]] = ev["s"]
            elif t == "log":
                c["log"].append(ev)
            elif t == "done":
                c["result"] = ev
            elif t == "branch":
                c["branch"] = ev
        dead = []
        for send in list(self.clients):
            try:
                await send(ev)
            except Exception:
                dead.append(send)
        for d in dead:
            self.clients.discard(d)

    def log(self, m, c=None):
        return self.emit({"t": "log", "m": m, "c": c, "ts": time.time()})

    def snapshot(self) -> dict:
        return {"t": "snapshot", "library": self.lib.public(), "current": self.current, "mode": self.mode,
                "planner": self.planner.name, "nav": self.nav, "manip": self.manip}

    async def push_library(self):
        await self.emit({"t": "library", "library": self.lib.public()})

    async def sleep(self, s):
        await asyncio.sleep(s / max(self.speed, 0.1))

    # ---------------------------------------------------------------- una petición
    async def handle(self, intent: str, arg: str, text: str = "", source: str = "api"):
        async with self.lock:
            return await self._handle(intent, normalize_arg(arg), text or f"{intent}({arg})", source)

    async def _prepare(self, intent, arg, text, source):
        """Pasos comunes: firma → biblioteca → (planificador + validador) → árbol de la petición."""
        mode = self.lib.lookup(intent, arg)
        self.current = {"request": None, "tree": None, "status": {}, "log": [], "result": None, "branch": None}
        req = {"t": "request", "text": text, "intent": intent, "arg": arg, "mode": mode, "source": source,
               "ts": time.time()}
        self.current["request"] = req
        await self.emit(req)
        await self.log(f"Pedido “{text}” → assinatura {intent}({arg}) · {MODE_TXT[mode]}")
        calls = 0
        if mode == "new":
            loop = asyncio.get_running_loop()
            msgs = []
            root, calls, src = await loop.run_in_executor(None, self.planner.plan, intent, lambda m, c=None: msgs.append((m, c)))
            for m, c in msgs:
                await self.log(m, c)
            if root is None:
                self.lib.count_request(mode, calls)
                await self.emit({"t": "done", "ok": False, "why": "sem ramo"})
                return None
            await self.log("Validador: cada nó é uma primitiva do SAM e cumpre suas pré-condições ✔", "ok")
            self.lib.add(intent, root, src)
            await self.emit({"t": "branch", "intent": intent, "state": "prueba"})
        elif mode == "variant":
            await self.log(f"O ramo {self.lib.branch(intent)['label']} já existe: é reutilizado com “{arg}” "
                           "(0 chamadas ao planejador)", "ok")
        else:
            await self.log("Assinatura já vista: o ramo é reutilizado tal como está (0 chamadas ao planejador)", "ok")
        self.lib.count_request(mode, calls)
        self.lib.record_use(intent, arg)
        await self.push_library()
        b = self.lib.branch(intent)
        tree = expand(b["root"], intent, b["label"], b["param"], arg, SURFACE_OBJECTS.get(arg, []),
                      self.planner.name if mode == "new" else "biblioteca")
        await self.emit({"t": "mission", "tree": tree})
        return tree

    async def _finish(self, intent, ok, trace):
        self.lib.record_result(intent, ok)
        b = self.lib.branch(intent)
        msgs = []
        loop = asyncio.get_running_loop()
        new_state = await loop.run_in_executor(None, self.monitor.review, b, ok, trace,
                                               lambda m, c=None: msgs.append((m, c)))
        for m, c in msgs:
            await self.log(m, c)
        if new_state:
            self.lib.set_state(intent, new_state)
            await self.emit({"t": "branch", "intent": intent, "state": new_state})
        await self.push_library()
        await self.emit({"t": "done", "ok": ok, "ts": time.time()})

    async def _handle(self, intent, arg, text, source):
        tree = await self._prepare(intent, arg, text, source)
        if tree is None:
            return
        trace = []
        ok = await self._tick(tree, dict(self.fail_script), trace)
        await self._finish(intent, ok, trace)

    # ---------------------------------------------------------------- simulador (semántica de BT)
    async def _status(self, n, s):
        await self.emit({"t": "status", "id": n["id"], "s": s})

    async def _tick(self, n, fails, trace):
        await self._status(n, "running")
        ty, ok = n["ty"], True
        if ty in ("seq", "sub", "each"):
            for k in n["kids"]:
                if not await self._tick(k, fails, trace):
                    ok = False
                    break
        elif ty == "fb":
            ok = False
            for k in n["kids"]:
                if await self._tick(k, fails, trace):
                    ok = True
                    break
        elif ty == "retry":
            ok, tries = False, 0
            for tries in range(1, n.get("intentos", 3) + 1):
                if await self._tick(n["kids"][0], fails, trace):
                    ok = True
                    break
                await self.log(f"{n['kids'][0]['label']}: falhou a tentativa {tries}/{n.get('intentos', 3)}, tenta de novo", "bad")
                await self.sleep(0.4)
            if tries > 1:
                trace.append({"label": n["kids"][0]["label"], "retries": tries - 1})
        else:
            await self.sleep(0.5 if ty == "cond" else 1.0)
            if fails.get(n["label"], 0) > 0:
                fails[n["label"]] -= 1
                ok = False
        await self._status(n, "success" if ok else "failure")
        trace.append({"label": n["label"], "s": "success" if ok else "failure"})
        return ok

    # ---------------------------------------------------------------- observador (el robot ejecuta; aquí sólo se mira)
    async def robot_start(self, intent, arg, text):
        """El orquestador mandó una orden al robot (visto en ROS). Interrumpe la observación anterior."""
        if self._robot:
            await self.robot_end(False, "interrompida por uma ordem nova")
        tree = await self._prepare(intent, normalize_arg(arg), text, "robot")
        if tree is None:
            return
        self._robot = _Cursor(self, intent, tree)
        await self._robot.begin()
        if intent == "teleop":
            await self._robot.advance({"MoverBase"})

    async def robot_objects(self, objects):
        """sam_fetch dijo qué hay encima: se vuelve a desplegar el árbol con esos objetos."""
        r = self._robot
        if not r or not objects:
            return
        b = self.lib.branch(r.intent)
        arg = self.current["request"]["arg"]
        tree = expand(b["root"], r.intent, b["label"], b["param"], arg, list(objects), "biblioteca")
        await self.emit({"t": "mission", "tree": tree})
        r.reset(tree)
        await r.begin()

    async def robot_phase(self, prims: set):
        if self._robot:
            await self._robot.advance(prims)

    async def robot_end(self, ok: bool, why: str = ""):
        r, self._robot = self._robot, None
        if not r:
            return
        if why:
            await self.log(why, "ok" if ok else "bad")
        await r.end(ok)
        await self._finish(r.intent, ok, r.trace)

    @property
    def robot_intent(self):
        return self._robot.intent if self._robot else None


    # ---------------------------------------------------------------- sam_fetch (manipulación) en vivo, vía Groot2
    async def manip_tree(self, tree):
        self.manip = {"tree": tree, "status": {}, "ts": time.time()}
        await self.emit({"t": "manip", "manip": self.manip})

    async def manip_status(self, diff):
        if self.manip:
            self.manip["status"].update(diff)
            await self.emit({"t": "manipstatus", "status": diff})

    # ---------------------------------------------------------------- Nav2 (bt_navigator) en vivo
    def _nav_tree(self, which):
        if which not in self._nav_trees:
            from .navtree import DEFAULT_XML, load
            self._nav_trees[which] = load(DEFAULT_XML[which], which)
        return self._nav_trees[which]

    async def nav_log(self, changes, which_hint=None):
        """changes = [(node_name, uid, previous, current)] de un /behavior_tree_log."""
        names = {c[0] for c in changes}
        cand = {w: self._nav_tree(w) for w in ("navigate_to_pose", "navigate_through_poses")}
        cand = {w: t for w, t in cand.items() if t[0] is not None}
        if not cand:
            return
        only = {w: names & set(t[1]["by_name"]) - set().union(*(set(o[1]["by_name"]) for k, o in cand.items() if k != w))
                for w, t in cand.items()}
        which = next((w for w, x in only.items() if x), None) or (self.nav or {}).get("which") or next(iter(cand))
        tree, index, root = cand[which]
        restart = (self.nav is None or self.nav["which"] != which
                   or any(n == root and cur == "RUNNING" and prev != "RUNNING" for n, _, prev, cur in changes))
        if restart:
            self.nav = {"which": which, "tree": tree, "status": {}, "ts": time.time()}
            await self.emit({"t": "nav", "nav": self.nav})
        order = index["order"]
        for n, uid, prev, cur in changes:
            s = cur.lower()
            ids = index["by_name"].get(n, [])
            if len(ids) > 1:                         # nombre repetido: se desempata con el uid (preorden)
                for off in (1, 0, 2):
                    if 0 <= uid - off < len(order) and order[uid - off][0] == n:
                        ids = [order[uid - off][1]]
                        break
            if n == root:
                ids = ids + [tree["id"]]
            for i in ids:
                self.nav["status"][i] = s
                await self.emit({"t": "navstatus", "id": i, "s": s})


    async def nav_finish(self, which, result):
        """Resultado oficial de la acción de Nav2 (el log del árbol manda las últimas transiciones recién en la
        navegación siguiente): cierra el árbol. result = success | failure | canceled."""
        if not self.nav or self.nav["which"] != which:
            return
        fill = {"success": "success", "failure": "failure", "canceled": "idle"}[result]
        tree, index, root = self._nav_tree(which)
        root_ids = set(index["by_name"].get(root, [])) | {tree["id"]}
        for i, st in list(self.nav["status"].items()):
            if st == "running":
                self.nav["status"][i] = fill
                await self.emit({"t": "navstatus", "id": i, "s": fill})
        for i in root_ids:
            v = "failure" if result == "failure" else ("success" if result == "success" else "idle")
            self.nav["status"][i] = v
            await self.emit({"t": "navstatus", "id": i, "s": v})
        self.nav["result"] = result
        await self.emit({"t": "navresult", "result": result})


class _Cursor:
    """Avanza un puntero por las hojas a medida que llegan las fases del robot y recalcula los nodos de control."""

    def __init__(self, sys, intent, tree):
        self.sys, self.intent, self.trace = sys, intent, []
        self.reset(tree)

    def reset(self, tree):
        self.tree, self.i, self.st = tree, 0, {}
        self.parent, self.optional = {}, set()

        def walk(n):
            for j, k in enumerate(n["kids"]):
                self.parent[k["id"]] = n
                if n["ty"] == "fb" and j > 0:
                    self.optional.add(k["id"])
                if n["id"] in self.optional:
                    self.optional.add(k["id"])
                walk(k)
        walk(tree)
        self.leaves = leaves(tree)

    async def _set(self, n, s):
        if self.st.get(n["id"]) != s:
            self.st[n["id"]] = s
            await self.sys.emit({"t": "status", "id": n["id"], "s": s})

    async def _rollup(self):
        async def agg(n):
            if not n["kids"]:
                return self.st.get(n["id"], "idle")
            ss = [await agg(k) for k in n["kids"]]
            req = [s for k, s in zip(n["kids"], ss) if k["id"] not in self.optional]
            if "failure" in req and n["ty"] != "fb":
                s = "failure"
            elif req and all(x == "success" for x in req) or (n["ty"] == "fb" and "success" in ss):
                s = "success"
            elif any(x != "idle" for x in ss):
                s = "running"
            else:
                s = "idle"
            await self._set(n, s)
            return s
        await agg(self.tree)

    async def begin(self):
        await self._set(self.leaves[0], "success")          # "Entender" ya ocurrió (lo hizo el orquestador)
        self.i = 1
        await self._rollup()

    async def advance(self, prims):
        for j in range(self.i, len(self.leaves) - 1):        # la última hoja es "Responder"
            if self.leaves[j].get("prim") in prims:
                for k in range(self.i, j):
                    if self.leaves[k]["id"] not in self.optional:
                        await self._set(self.leaves[k], "success")
                await self._set(self.leaves[j], "running")
                self.i = j
                await self._rollup()
                return

    async def end(self, ok):
        if ok:
            for k in self.leaves[self.i:]:
                if k["id"] not in self.optional:
                    await self._set(k, "success")
        else:
            await self._set(self.leaves[self.i], "failure")
        for lf in self.leaves:
            self.trace.append({"label": lf["label"], "s": self.st.get(lf["id"], "idle")})
        await self._rollup()


def intent_param(intent):
    return INTENTS.get(intent, {}).get("param", "arg")
