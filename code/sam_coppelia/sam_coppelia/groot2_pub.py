"""Publicador Groot2 para árboles py_trees: Groot2 (el IDE de BehaviorTree.CPP) se conecta y ve el árbol en vivo.

Implementa el lado servidor del protocolo de monitoreo de BT.CPP 4 (`behaviortree_cpp/loggers/groot2_protocol.h`,
protocolo 2): un socket ZMQ REP en `port` (Groot2 pide el árbol y los estados) y un PUB en `port + 1` (avisos de
breakpoints; aquí no se usa, pero Groot2 se suscribe). Peticiones atendidas:

- FULLTREE ('T'): el XML del árbol (formato BTCPP 4) con `_uid` en cada nodo y el modelo de los nodos propios.
- STATUS ('S'): por nodo, uid (uint16) + estado (uint8): 0 IDLE, 1 RUNNING, 2 SUCCESS, 3 FAILURE; 10 + el último
  estado cuando el nodo volvió a IDLE (Groot2 lo pinta desvaído), como Groot2Publisher de BT.CPP.
- HOOKS_DUMP ('D'): "[]"; TOGGLE_RECORDING ('r'): marca de tiempo; GET_TRANSITIONS ('t'): vacío. El resto (pizarra,
  breakpoints) son funciones PRO: responde error.

Cada árbol nuevo (`set_tree`) lleva otro tree_id: Groot2 lo nota en la respuesta de STATUS y vuelve a pedir el XML.
Groot2 gratis monitorea árboles de hasta 20 nodos.

Uso: pub = Groot2Publisher(1670); pub.set_tree(root); tras cada tick: pub.update(). En Groot2: Monitor → Connect,
localhost, puerto 1670.
"""
import struct
import threading
import time
import uuid
from xml.sax.saxutils import quoteattr

import py_trees
import zmq

PROTOCOL = 2
_ST = {py_trees.common.Status.RUNNING: 1, py_trees.common.Status.SUCCESS: 2, py_trees.common.Status.FAILURE: 3}


def _tag(node):
    """etiqueta XML de BT.CPP y atributos extra de un nodo py_trees"""
    gid = getattr(node, "groot_id", None)
    if gid:
        return gid, {}
    if isinstance(node, py_trees.composites.Sequence):
        return "Sequence", {}
    if isinstance(node, py_trees.composites.Selector):
        return "Fallback", {}
    if isinstance(node, py_trees.composites.Parallel):
        return "Parallel", {}
    if isinstance(node, py_trees.decorators.Retry):
        return "RetryUntilSuccessful", {"num_attempts": str(node.num_failures)}
    if isinstance(node, py_trees.decorators.Inverter):
        return "Inverter", {}
    return type(node).__name__, {}


class Groot2Publisher:
    def __init__(self, port=1670, logger=None):
        self.port = int(port)
        self.log = logger
        self.lock = threading.Lock()
        self.nodes = []          # (uid, nodo) en preorden
        self.last = {}           # uid -> último estado distinto de IDLE
        self.xml = ""
        self.tree_id = bytes(16)
        self.status_buf = b""
        self.t_rec = None
        ctx = zmq.Context.instance()
        self.rep = ctx.socket(zmq.REP)
        self.rep.setsockopt(zmq.LINGER, 0)
        self.rep.bind(f"tcp://*:{self.port}")
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.bind(f"tcp://*:{self.port + 1}")
        threading.Thread(target=self._serve, daemon=True).start()

    # ------------------------------------------------------------------ árbol
    def set_tree(self, root, tree_name="Pedido"):
        nodes, models = [], {}

        def walk(n, depth):
            uid = len(nodes) + 1
            nodes.append((uid, n))
            tag, extra = _tag(n)
            kind = getattr(n, "groot_kind", None)
            if kind:
                models[tag] = kind
            attrs = {"name": n.name, **extra, "_uid": str(uid), "_fullpath": n.name}
            a = " ".join(f"{k}={quoteattr(v)}" for k, v in attrs.items())
            ch = list(n.children) if not isinstance(n, py_trees.decorators.Decorator) else [n.decorated]
            pad = "  " * depth
            if not ch:
                return f"{pad}<{tag} {a}/>\n"
            return f"{pad}<{tag} {a}>\n" + "".join(walk(c, depth + 1) for c in ch) + f"{pad}</{tag}>\n"

        body = walk(root, 2)
        model = "".join(f'    <{kind} ID="{tag}"/>\n' for tag, kind in models.items())
        xml = (f'<?xml version="1.0" encoding="UTF-8"?>\n<root BTCPP_format="4" main_tree_to_execute={quoteattr(tree_name)}>\n'
               f'  <BehaviorTree ID={quoteattr(tree_name)} _fullpath="">\n{body}  </BehaviorTree>\n'
               f'  <TreeNodesModel>\n{model}  </TreeNodesModel>\n</root>\n')
        with self.lock:
            self.nodes, self.last, self.xml, self.tree_id = nodes, {}, xml, uuid.uuid4().bytes
            self._pack()

    def update(self):
        with self.lock:
            self._pack()

    def _pack(self):
        buf = bytearray()
        for uid, n in self.nodes:
            st = _ST.get(n.status, 0)
            if st:
                self.last[uid] = st
            elif uid in self.last:
                st = 10 + self.last[uid]
            buf += struct.pack("<HB", uid, st)
        self.status_buf = bytes(buf)

    # ---------------------------------------------------------------- servidor
    def _serve(self):
        while True:
            try:
                parts = self.rep.recv_multipart()
            except zmq.ZMQError:
                return
            try:
                self.rep.send_multipart(self._reply(parts))
            except Exception as e:  # noqa: BLE001
                if self.log:
                    self.log.warn(f"groot2: {e!r}")
                try:
                    self.rep.send_multipart([b"error", str(e).encode()])
                except zmq.ZMQError:
                    pass

    def _reply(self, parts):
        if len(parts[0]) < 6:
            return [b"error", b"bad header"]
        proto, rtype, rid = struct.unpack("<BBI", parts[0][:6])
        if proto != PROTOCOL:
            return [b"error", b"protocol mismatch"]
        with self.lock:
            head = struct.pack("<BBI", proto, rtype, rid) + self.tree_id
            t = chr(rtype)
            if t == "T":
                return [head, self.xml.encode()]
            if t == "S":
                return [head, self.status_buf]
            if t == "D":
                return [head, b"[]"]
            if t == "r":
                cmd = parts[1].decode() if len(parts) > 1 else ""
                if cmd == "start":
                    self.t_rec = time.time()
                return [head, str(int((self.t_rec or time.time()) * 1e6)).encode()]
            if t == "t":
                return [head, b""]
            if t in "AX":
                return [head]
        return [b"error", f"no soportado: {t}".encode()]
