"""Árboles: validar una rama, dibujarla para la biblioteca y expandirla en el árbol de una petición."""
import itertools

from .catalog import PRIMITIVES

CONTROL = {"secuencia": "seq", "fallback": "fb", "reintentar": "retry", "por_cada_objeto": "each"}
LEAF = {"accion": "act", "condicion": "cond"}
MAX_NODES, MAX_DEPTH = 40, 6


# ---------------------------------------------------------------- validador determinista (no es un LLM)
def validate(root: dict, param: str) -> list[str]:
    """Errores de la rama (lista vacía = válida). Revisa forma, primitivas, argumentos y pre/postcondiciones."""
    errs, count = [], [0]
    allowed = {"{" + param + "}"}

    def walk(n, facts, depth, in_each, path):
        count[0] += 1
        where = f"nó {path or 'raiz'}"
        if not isinstance(n, dict):
            errs.append(f"{where}: não é um objeto JSON"); return facts
        if depth > MAX_DEPTH:
            errs.append(f"{where}: árvore profunda demais (> {MAX_DEPTH})"); return facts
        t = n.get("tipo")
        if t in CONTROL:
            kids = n.get("hijos")
            if not isinstance(kids, list) or not kids:
                errs.append(f"{where} ({t}): precisa de 'hijos'"); return facts
            if t == "reintentar":
                if len(kids) != 1:
                    errs.append(f"{where}: 'reintentar' leva exatamente 1 filho")
                if not isinstance(n.get("intentos", 3), int) or not 1 <= n.get("intentos", 3) <= 5:
                    errs.append(f"{where}: 'intentos' entre 1 e 5")
            if t == "por_cada_objeto" and in_each:
                errs.append(f"{where}: 'por_cada_objeto' aninhado")
            if t == "fallback":
                out = set(facts)
                for i, k in enumerate(kids):
                    out |= walk(k, facts, depth + 1, in_each, f"{path}.{i}".strip("."))
                return out
            cur = set(facts)
            for i, k in enumerate(kids):
                cur = walk(k, cur, depth + 1, in_each or t == "por_cada_objeto", f"{path}.{i}".strip("."))
            return cur
        if t in LEAF:
            p = n.get("primitiva")
            spec = PRIMITIVES.get(p)
            if not spec:
                errs.append(f"{where}: '{p}' não é uma primitiva do SAM"); return facts
            if spec["tipo"] != t:
                errs.append(f"{where}: '{p}' é {spec['tipo']}, não {t}")
            args = n.get("args", [])
            if not isinstance(args, list) or len(args) != len(spec["params"]):
                errs.append(f"{where}: {p} leva {len(spec['params'])} argumento(s) {spec['params']}")
                args = []
            for a in args:
                if not isinstance(a, str) or not a:
                    errs.append(f"{where}: argumento vazio ou não é texto")
                elif a.startswith("{"):
                    if a == "{obj}" and not in_each:
                        errs.append(f"{where}: '{{obj}}' só vale dentro de 'por_cada_objeto'")
                    elif a != "{obj}" and a not in allowed:
                        errs.append(f"{where}: '{a}' não é um parâmetro desta tarefa (use {sorted(allowed)})")
            missing = [f for f in spec["pre"] if f not in facts]
            if missing:
                errs.append(f"{where}: {p} precisa de {missing} e nenhum passo anterior o deixa")
            return facts | set(spec["post"])
        errs.append(f"{where}: tipo '{t}' desconhecido")
        return facts

    if not isinstance(root, dict) or root.get("tipo") not in ("secuencia", "fallback"):
        return ["a raiz deve ser uma 'secuencia' ou um 'fallback'"]
    walk(root, set(), 0, False, "")
    if count[0] > MAX_NODES:
        errs.append(f"nós demais ({count[0]} > {MAX_NODES})")
    return errs


# ---------------------------------------------------------------- etiquetas
def _label(n, subst):
    t = n["tipo"]
    if t == "secuencia":
        return "Sequência"
    if t == "fallback":
        return "Fallback"
    if t == "reintentar":
        return f"Repetir ×{n.get('intentos', 3)}"
    if t == "por_cada_objeto":
        return "ParaCadaObjeto"
    args = ", ".join(subst(a) for a in n.get("args", []))
    name = n["primitiva"]
    return f"{name}({args})?" if t == "condicion" and args else (f"{name}?" if t == "condicion" else f"{name}({args})")


def _ty(n):
    return CONTROL.get(n["tipo"]) or LEAF.get(n["tipo"], "act")


def display(root: dict, param: str) -> list[dict]:
    """Para el panel izquierdo: hijos de la raíz con etiquetas genéricas (‹lugar›, ‹obj›) y su ruta como clave."""
    def subst(a):
        return "‹" + a[1:-1] + "›" if a.startswith("{") else a

    def conv(n, path):
        return {"k": path, "label": _label(n, subst), "ty": _ty(n),
                "kids": [conv(k, f"{path}.{i}") for i, k in enumerate(n.get("hijos", []))]}
    return [conv(k, str(i)) for i, k in enumerate(root.get("hijos", []))]


_ids = itertools.count()


def expand(root: dict, intent: str, label: str, param: str, arg: str, objects: list[str], planner: str) -> dict:
    """Árbol de la petición (panel derecho). `ref` = intent/ruta enlaza cada nodo con su fila en la biblioteca."""
    def mk(lbl, ty, ref, kids=(), extra=None):
        d = {"id": f"n{next(_ids)}", "label": lbl, "ty": ty, "ref": ref, "kids": list(kids)}
        if extra:
            d.update(extra)
        return d

    def conv(n, path, obj=None):
        def subst(a):
            if a == "{obj}":
                return obj or "objeto"
            return arg if a == "{" + param + "}" else a
        ref = f"{intent}/{path}"
        if n["tipo"] == "por_cada_objeto":       # se despliega: una secuencia por objeto encontrado
            return [mk(f"Objeto: {o}", "seq", ref, [x for i, k in enumerate(n["hijos"]) for x in conv(k, f"{path}.{i}", o)])
                    for o in (objects or ["objeto"])]
        extra = {"prim": n.get("primitiva"), "intentos": n.get("intentos", 3)} if n["tipo"] != "secuencia" else None
        kids = [x for i, k in enumerate(n.get("hijos", [])) for x in conv(k, f"{path}.{i}", obj)]
        return [mk(_label(n, subst), _ty(n), ref, kids, extra)]

    body = [x for i, k in enumerate(root.get("hijos", [])) for x in conv(k, str(i))]
    return mk("Pedido", "seq", None, [
        mk(f"Entender: {planner}", "cond", None),
        mk(f"{label}({arg})", "sub", intent, body),
        mk("Responder (voz)", "act", None),
    ])


def leaves(tree: dict) -> list[dict]:
    out = []

    def walk(n):
        if not n["kids"]:
            out.append(n)
        for k in n["kids"]:
            walk(k)
    walk(tree)
    return out
