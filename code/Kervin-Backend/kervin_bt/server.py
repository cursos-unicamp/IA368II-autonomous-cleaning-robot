"""API del sistema de árboles (FastAPI). Ver README.md.

    REST  GET  /api/estado          biblioteca + petición actual (lo mismo que el primer mensaje del WebSocket)
          GET  /api/biblioteca      biblioteca (formato del panel)   ·  GET /api/biblioteca.xml (BT.CPP 4 / Groot2)
          GET  /api/primitivas      catálogo de primitivas e intenciones
          POST /api/peticion        {"texto": "..."} o {"intent": "clear_surface", "arg": "sofa"}  (sólo simulador)
          DELETE /api/biblioteca    vacía la biblioteca
    WS    /ws                       eventos: snapshot, request, branch, library, mission, status, log, done
"""
import asyncio
import os

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .catalog import INTENTS, PRIMITIVES, TEMPLATES
from .library import Library
from .llm import Gemini
from .monitor import Monitor
from .nlu import parse
from .planner import Planner
from .system import BTSystem

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = {
    "mode": os.environ.get("KERVIN_MODE", "simulador"),            # simulador | observador
    "planner": os.environ.get("KERVIN_PLANNER", "plantillas"),     # plantillas | llm
    "monitor_llm": os.environ.get("KERVIN_MONITOR_LLM", "0") == "1",
    "library": os.environ.get("KERVIN_LIBRARY", os.path.join(HERE, "..", "data", "biblioteca.json")),
    "speed": float(os.environ.get("KERVIN_SPEED", "1.5")),
    "frontend": os.environ.get("KERVIN_FRONTEND", os.path.join(HERE, "..", "..", "Kervin-Frontend", "dist")),
}

llm = Gemini()
system = BTSystem(Library(CFG["library"]), Planner(CFG["planner"], llm), Monitor(llm=llm, use_llm=CFG["monitor_llm"]),
                  mode=CFG["mode"], speed=CFG["speed"])
app = FastAPI(title="Kervin-Backend · árvores de comportamento do SAM")
app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
_queue: asyncio.Queue | None = None


@app.on_event("startup")
async def _start():
    global _queue
    _queue = asyncio.Queue()
    asyncio.create_task(_worker())
    if CFG["mode"] == "observador":
        from . import grootclient, ros_adapter
        ros_adapter.start(system, asyncio.get_running_loop())
        grootclient.start(system, asyncio.get_running_loop(), port=int(os.environ.get("KERVIN_GROOT_PORT", "1670")))


async def _worker():
    while True:
        intent, arg, text = await _queue.get()
        try:
            await system.handle(intent, arg, text, "panel")
        except Exception as e:                                  # que una petición rota no tumbe el servidor
            await system.log(f"Erro interno: {type(e).__name__}: {e}", "bad")
            await system.emit({"t": "done", "ok": False})


class Peticion(BaseModel):
    texto: str | None = None
    intent: str | None = None
    arg: str | None = None


@app.get("/api/estado")
def estado():
    return system.snapshot()


@app.get("/api/biblioteca")
def biblioteca():
    return system.lib.public()


@app.get("/api/biblioteca.xml")
def biblioteca_xml():
    return Response(system.lib.to_btcpp_xml(), media_type="application/xml",
                    headers={"Content-Disposition": 'attachment; filename="biblioteca_sam.xml"'})


def _remote(req: Request) -> bool:
    """Llega por un túnel (ngrok/cloudflared): sólo lectura. Borrar o pedir sólo desde esta máquina."""
    return any(h in req.headers for h in ("x-forwarded-for", "cf-connecting-ip", "ngrok-trace-id"))


@app.delete("/api/biblioteca")
async def borrar(req: Request):
    if _remote(req):
        raise HTTPException(403, "Só é possível apagar a biblioteca a partir da máquina do robô")
    system.lib.clear()
    await system.push_library()
    return {"ok": True}


@app.get("/api/primitivas")
def primitivas():
    return {"primitivas": PRIMITIVES, "intenciones": INTENTS, "plantillas": TEMPLATES}


@app.post("/api/peticion")
async def peticion(p: Peticion, req: Request):
    if _remote(req):
        raise HTTPException(403, "Pelo túnel o painel é somente leitura")
    if system.mode == "observador":
        raise HTTPException(409, "Modo observador: os pedidos chegam do robô, não do painel")
    if p.intent:
        if p.intent not in INTENTS:
            raise HTTPException(400, f"Intenção desconhecida: {p.intent}")
        intent, arg = p.intent, p.arg or "-"
    else:
        r = parse(p.texto or "")
        if not r:
            raise HTTPException(422, "Não entendi o pedido (tente com mesa, sofá, cama, casa, carregar, um lugar ou trazer algo)")
        intent, arg = r
    await _queue.put((intent, arg, p.texto or f"{intent}({arg})"))
    return {"intent": intent, "arg": arg, "en_cola": _queue.qsize()}


@app.websocket("/ws")
async def ws(sock: WebSocket):
    await sock.accept()
    send = sock.send_json
    await send(system.snapshot())
    system.clients.add(send)
    try:
        while True:
            await sock.receive_text()                           # el panel no manda nada por aquí; sólo mantiene viva
    except WebSocketDisconnect:
        pass
    finally:
        system.clients.discard(send)


# El panel compilado (npm run build) se sirve en / si existe
if os.path.isdir(CFG["frontend"]):
    app.mount("/assets", StaticFiles(directory=os.path.join(CFG["frontend"], "assets")), name="assets")

    @app.get("/")
    def index():
        return FileResponse(os.path.join(CFG["frontend"], "index.html"))
