"""Biblioteca persistente de ramas (JSON en disco). Una rama por intención; los argumentos sólo se cuentan.

Firma = intención + argumento normalizado. Estados de una rama: "prueba" (recién propuesta, todavía no funcionó),
"aprobada" (el monitor la vio terminar bien) y "rechazada" (falló sin haber funcionado nunca: se borra).
"""
import json
import os
import tempfile
import time

from .catalog import INTENTS
from .trees import display


class Library:
    def __init__(self, path: str):
        self.path = path
        self.data = {"order": [], "branches": {}, "stats": {"requests": 0, "reused": 0, "planner_calls": 0}}
        if os.path.exists(path):
            try:
                with open(path, encoding="utf-8") as f:
                    d = json.load(f)
                if isinstance(d.get("branches"), dict):
                    self.data = d
            except (OSError, ValueError):
                pass

    # ---------------------------------------------------------------- consulta
    def lookup(self, intent: str, arg: str) -> str:
        """reuse = firma ya vista · variant = rama existe, argumento nuevo · new = no hay rama."""
        b = self.data["branches"].get(intent)
        if not b:
            return "new"
        return "reuse" if arg in b["args"] else "variant"

    def branch(self, intent: str):
        return self.data["branches"].get(intent)

    # ---------------------------------------------------------------- cambios
    def add(self, intent: str, root: dict, source: str):
        meta = INTENTS.get(intent, {"label": intent, "param": "arg", "doc": ""})
        self.data["branches"][intent] = {
            "intent": intent, "label": meta["label"], "param": meta["param"], "doc": meta["doc"], "root": root,
            "source": source, "state": "prueba", "args": {}, "uses": 0, "ok": 0, "fail": 0, "created": time.time()}
        if intent not in self.data["order"]:
            self.data["order"].append(intent)
        self.save()

    def count_request(self, mode: str, planner_calls: int):
        st = self.data["stats"]
        st["requests"] += 1
        st["planner_calls"] += planner_calls
        if mode != "new":
            st["reused"] += 1
        self.save()

    def record_use(self, intent: str, arg: str):
        b = self.data["branches"][intent]
        b["uses"] += 1
        b["args"][arg] = b["args"].get(arg, 0) + 1
        self.save()

    def record_result(self, intent: str, ok: bool):
        b = self.data["branches"].get(intent)
        if b:
            b["ok" if ok else "fail"] += 1
            self.save()

    def set_state(self, intent: str, state: str):
        if state == "rechazada":
            self.data["branches"].pop(intent, None)
            self.data["order"] = [i for i in self.data["order"] if i != intent]
        elif intent in self.data["branches"]:
            self.data["branches"][intent]["state"] = state
        self.save()

    def clear(self):
        self.data = {"order": [], "branches": {}, "stats": {"requests": 0, "reused": 0, "planner_calls": 0}}
        self.save()

    def save(self):
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=os.path.dirname(os.path.abspath(self.path)), suffix=".tmp")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(self.data, f, ensure_ascii=False, indent=1)
        os.replace(tmp, self.path)

    # ---------------------------------------------------------------- para el panel
    def public(self) -> dict:
        br = {}
        for i in self.data["order"]:
            b = self.data["branches"][i]
            br[i] = {k: b[k] for k in ("intent", "label", "param", "doc", "source", "state", "args", "uses", "ok", "fail")}
            br[i]["steps"] = display(b["root"], b["param"])
        return {"order": list(self.data["order"]), "branches": br, "stats": dict(self.data["stats"])}

    def to_btcpp_xml(self) -> str:
        """La biblioteca como XML de BehaviorTree.CPP 4 (se abre en el editor gratis de Groot2)."""
        from xml.sax.saxutils import quoteattr

        def node(n, pad):
            t = n["tipo"]
            if t in ("secuencia", "por_cada_objeto", "fallback"):
                tag = "Fallback" if t == "fallback" else "Sequence"
                name = ' name="ParaCadaObjeto"' if t == "por_cada_objeto" else ""
                return f"{pad}<{tag}{name}>\n" + "".join(node(k, pad + "  ") for k in n["hijos"]) + f"{pad}</{tag}>\n"
            if t == "reintentar":
                return (f'{pad}<RetryUntilSuccessful num_attempts="{n.get("intentos", 3)}">\n'
                        + "".join(node(k, pad + "  ") for k in n["hijos"]) + f"{pad}</RetryUntilSuccessful>\n")
            tag = "Condition" if t == "condicion" else "Action"
            args = "".join(f" arg{j}={quoteattr(a)}" for j, a in enumerate(n.get("args", [])))
            return f'{pad}<{tag} ID="{n["primitiva"]}"{args}/>\n'

        x = ['<?xml version="1.0" encoding="UTF-8"?>\n<root BTCPP_format="4" main_tree_to_execute="SAM">\n',
             '  <BehaviorTree ID="SAM">\n    <Fallback name="PorIntencao">\n']
        x += [f'      <SubTree ID="{self.data["branches"][i]["label"]}"/>\n' for i in self.data["order"]]
        x.append("    </Fallback>\n  </BehaviorTree>\n")
        for i in self.data["order"]:
            b = self.data["branches"][i]
            x.append(f'  <BehaviorTree ID="{b["label"]}">\n' + node(b["root"], "    ") + "  </BehaviorTree>\n")
        x.append("</root>\n")
        return "".join(x)
