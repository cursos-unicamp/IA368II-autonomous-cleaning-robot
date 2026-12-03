"""Árbol de manipulación de sam_fetch en vivo: cliente del protocolo de monitoreo de Groot2 (BT.CPP 4, protocolo 2).

sam_fetch (house_fetch.py) arma un árbol py_trees por pedido y lo sirve con groot2_pub.py (ZMQ REP en `groot_port`,
1670). Aquí se hace lo mismo que Groot2: se pide STATUS ('S') cada 0.3 s; si cambia el tree_id se pide FULLTREE ('T')
y se parsea el XML (cada nodo trae `_uid`). Sólo lee: no toca breakpoints ni nada que cambie la ejecución.
"""
import asyncio
import random
import struct
import threading
import time
import xml.etree.ElementTree as ET

PROTOCOL = 2
ST = {0: "idle", 1: "running", 2: "success", 3: "failure", 11: "running", 12: "success", 13: "failure"}
SEQ = {"Sequence", "ReactiveSequence", "SequenceWithMemory", "Parallel"}
FB = {"Fallback", "ReactiveFallback"}


def parse(xml: str):
    root = ET.fromstring(xml)
    kinds = {}
    for m in root.iter("TreeNodesModel"):
        for k in m:
            kinds[k.get("ID")] = k.tag
    bt = next(root.iter("BehaviorTree"), None)
    if bt is None or not len(bt):
        return None

    def ty(tag):
        if tag in SEQ:
            return "seq"
        if tag in FB:
            return "fb"
        if tag.startswith("Retry"):
            return "retry"
        if tag in ("Inverter", "ForceSuccess", "ForceFailure", "Timeout", "Repeat"):
            return "dec"
        return "cond" if kinds.get(tag) == "Condition" else "act"

    def conv(el):
        return {"id": f"mp{el.get('_uid')}", "label": el.get("name") or el.tag, "ty": ty(el.tag), "ref": None,
                "kids": [conv(k) for k in el]}
    return {"id": "mp_root", "label": bt.get("ID") or "Pedido", "ty": "sub", "ref": None, "kids": [conv(bt[0])]}


def start(system, loop: asyncio.AbstractEventLoop, port=1670, period=0.3):
    import zmq

    def run(coro):
        asyncio.run_coroutine_threadsafe(coro, loop)

    def loop_fn():
        ctx = zmq.Context.instance()
        sock, tree_id, last = None, None, {}

        def new_sock():
            s = ctx.socket(zmq.REQ)
            s.setsockopt(zmq.LINGER, 0)
            s.connect(f"tcp://127.0.0.1:{port}")
            return s

        def ask(t: str):
            nonlocal sock
            sock.send_multipart([struct.pack("<BBI", PROTOCOL, ord(t), random.getrandbits(32))])
            if not sock.poll(1500):
                sock.close()                       # "lazy pirate": un REQ sin respuesta queda trabado
                sock = new_sock()
                return None
            parts = sock.recv_multipart()
            if parts[0] == b"error" or len(parts[0]) < 22:
                return None
            return parts[0][6:22], (parts[1] if len(parts) > 1 else b"")

        sock = new_sock()
        while True:
            try:
                r = ask("S")
                if r:
                    tid, buf = r
                    if tid != tree_id:
                        full = ask("T")
                        if full and full[0] == tid:
                            tree = parse(full[1].decode("utf-8", "replace"))
                            if tree:
                                tree_id, last = tid, {}
                                run(system.manip_tree(tree))
                    if tid == tree_id:
                        st = {f"mp{u}": ST.get(s, "idle") for u, s in struct.iter_unpack("<HB", buf[: len(buf) // 3 * 3])}
                        diff = {k: v for k, v in st.items() if last.get(k) != v}
                        if diff:
                            last.update(diff)
                            root = st.get("mp1")
                            if root:
                                diff["mp_root"] = root
                            run(system.manip_status(diff))
            except Exception:                      # sam_fetch caído o reiniciándose: se reintenta
                time.sleep(1.0)
            time.sleep(period)

    t = threading.Thread(target=loop_fn, daemon=True, name="groot2-client")
    t.start()
    return t
