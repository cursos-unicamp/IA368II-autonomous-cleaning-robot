"""Árbol de comportamiento (py_trees) de un pedido de sam_fetch, visible en vivo en Groot2 (groot2_pub.py).

Cada hoja corre un paso de house_fetch (el mismo código de antes, que bloquea: navegar, agarrar…) en un hilo y queda
RUNNING mientras dura; devuelve SUCCESS/FAILURE según el paso. El árbol se arma por pedido, sólo con la rama del
destino (Groot2 gratis monitorea hasta 20 nodos):

    Pedido (Sequence)
    ├── Recoger (Fallback)
    │   ├── ¿Ya lo tengo? (Condition)
    │   └── Recoger objeto (Sequence)
    │       ├── Salir de la base → Acercarse → Buscar
    │       ├── Agarrar o rendirse (Fallback)
    │       │   ├── Hasta N intentos (RetryUntilSuccessful)
    │       │   │   └── Intento (Sequence): Preparar brazo → Agarrar
    │       │   └── Rendirse
    │       └── Salir con el objeto
    └── Botar (Sequence): Ir al basurero → Soltar en el basurero → Retroceder y reponer
        o Entregar (Sequence): Ir hacia ti → Ofrecer y soltar          (sin destino: sólo Recoger)

Como el árbol clean_table de Ervin (sam_manipulacion/tools/bt_clean.py): reintento ×3 con "brazo colgando → volver a
percibir → pose base → pickup" y rama de rendirse.
"""
import threading
import time
import traceback

import py_trees
from py_trees.common import Status
from py_trees.composites import Selector, Sequence
from py_trees.decorators import Retry


class Step(py_trees.behaviour.Behaviour):
    """hoja de acción: fn(ctx) -> bool en un hilo (RUNNING mientras corre)"""
    groot_kind = "Action"

    def __init__(self, gid, name, fn, ctx):
        super().__init__(name)
        self.groot_id, self.fn, self.ctx = gid, fn, ctx
        self.th, self.res = None, None

    def initialise(self):
        self.res = None
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        try:
            self.res = bool(self.fn(self.ctx))
        except Exception as e:  # noqa: BLE001  (lo vuelve a lanzar run_tree, para el manejo de errores de siempre)
            self.ctx.setdefault("error", (e, traceback.format_exc()))
            self.res = False

    def update(self):
        if self.th is not None and self.th.is_alive():
            return Status.RUNNING
        return Status.SUCCESS if self.res else Status.FAILURE


class Check(py_trees.behaviour.Behaviour):
    """hoja de condición: fn() -> bool, al instante"""
    groot_kind = "Condition"

    def __init__(self, gid, name, fn):
        super().__init__(name)
        self.groot_id, self.fn = gid, fn

    def update(self):
        return Status.SUCCESS if self.fn() else Status.FAILURE


# Etiquetas del árbol en portugués (las ve el panel Kervin y Groot2; SAM sigue hablando en español con fetch.yaml)
PT_OBJ = {"banana": "a banana", "botella_delgada": "a garrafa", "botella": "a garrafa", "manzana": "a maçã"}
PT_PLACE = {"mesa_cocina": "da mesa da sala de jantar", "sofa": "do sofá da sala", "cama": "da cama"}
PT_ROOM = {"cocina": "da cozinha", "sala": "da sala", "dormitorio": "do quarto"}


def build(node, c, deliver):
    """árbol del pedido c = {obj, place, log, announce, n, ...} (node: FetchNode)"""
    def A(gid, name, fn):
        return Step(gid, name, fn, c)

    oname = PT_OBJ.get(c["obj"]) or "o objeto"
    a_place = PT_PLACE.get(c["place"], c["place"]).replace("da ", "à ", 1).replace("do ", "ao ", 1)
    intento = Sequence("Tentativa", memory=True, children=[
        A("PrepararBraco", "Preparar braço", node.f_preparar),
        A("Pegar", f"Pegar {oname}", node.f_agarrar)])
    recoger = Selector("Recolher", memory=True, children=[
        Check("JaTenho", f"Já tenho {oname}?",
              lambda: bool(node.held and node.held["name"] == c["obj"])),
        Sequence("Recolher objeto", memory=True, children=[
            A("SairDaBase", "Sair da base", node.f_salir),
            A("Aproximar", f"Aproximar-se {a_place}", node.f_acercarse),
            A("Buscar", f"Buscar {oname}", node.f_buscar),
            Selector("Pegar ou desistir", memory=True, children=[
                Retry(f"Até {c['n']} tentativas", intento, num_failures=c["n"]),
                A("Desistir", "Desistir", node.f_rendirse)]),
            A("SairComObjeto", "Sair com o objeto", node.f_salir_con)])])
    kids = [recoger]
    if deliver and "bin" in deliver:
        room = PT_ROOM.get(deliver["bin"], deliver["bin"])
        kids.append(Sequence("Descartar", memory=True, children=[
            A("IrParaLixeira", f"Ir para a lixeira {room}", lambda cc: node.b_ir(cc, deliver["bin"])),
            A("SoltarNaLixeira", "Soltar na lixeira", node.b_soltar),
            A("RecuarERepor", "Recuar e repor", node.b_reponer)]))
    elif deliver:
        kids.append(Sequence("Entregar", memory=True, children=[
            A("IrAteVoce", "Ir até você", lambda cc: node.d_ir(cc, deliver)),
            A("OferecerESoltar", "Oferecer e soltar", node.d_ofrecer)]))
    name = f"Trazer {oname}" + (" para o lixo" if deliver and "bin" in deliver else "")
    return Sequence(name, memory=True, children=kids)


def run_tree(root, c, groot=None, period=0.1):
    """tick hasta SUCCESS/FAILURE; publica cada tick a Groot2; vuelve a lanzar la excepción de un paso"""
    tree = py_trees.trees.BehaviourTree(root)
    if groot is not None:
        groot.set_tree(root, "Pedido")
    while True:
        tree.tick()
        if groot is not None:
            groot.update()
        if root.status in (Status.SUCCESS, Status.FAILURE):
            break
        time.sleep(period)
    c["log"]["bt"] = {"result": root.status.value,
                      "tree": py_trees.display.unicode_tree(root, show_status=True)}
    if "error" in c:
        e, tb = c["error"]
        c["log"]["traceback"] = tb
        raise e
    return root.status == Status.SUCCESS
