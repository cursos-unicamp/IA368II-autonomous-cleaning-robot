#!/usr/bin/env python3
"""Bridge de la app de teléfono (tarea 5) para SAM en la casa de CoppeliaSim.

    python3 sam_coppelia/tools/sam_bridge.py [puerto]          # 8080 por defecto

Es el MISMO bridge de la app (pepper_app/bridge/pepper_bridge.py + gemini_agent.py, sin copiarlos ni
tocarlos): este envoltorio lo importa, le cambia lo que SAM tiene distinto y lo arranca. La app se conecta
igual (HTTP :8080) y todas sus pestañas funcionan con los launches de sam_coppelia:
  - visitors.launch.py: cámara y mando, chat con Gemini, lugares ("ve a la cocina"), pestaña Visitante;
  - cleaning.launch.py visitors:=true: además la pestaña Limpieza (zonas, batería, base de carga).

Qué cambia respecto a Pepper:
  - Tópicos (remapeos de ROS, como en un launch): /pepper/cmd_vel -> /sam/cmd_vel,
    /pepper/odom_groundtruth -> /sam/odom_groundtruth, /pepper/camera/front/image_raw ->
    /sam/camera/image_raw. SAM no tiene cámara inferior (la app muestra "esperando").
  - Cabeza: SAM no tiene Head_controller (JointTrajectory); el script de su cámara escucha
    std_msgs/Float32 en /pepper/head/yaw y /pepper/head/pitch (rad), como en visitor_approach.
  - Base diferencial: la velocidad lateral (linear.y) del mando se ignora.
  - Textos: "Pepper"/"museo" -> "SAM"/"casa" en lo que dice el robot, en el chat y en las instrucciones y
    herramientas de Gemini; la descripción del museo se cambia por la de la casa.

Órdenes en la charla (2026-11-28; con house.launch.py, que añade sam_fetch y la manipulación de Ervin):
  - Cuando SAM ya llegó hasta quien lo llamó (fase `talking`), cada frase pasa primero por las reglas de
    sam_coppelia/intents.py y después, si no es una orden, por Gemini (que también tiene las herramientas):
      "limpia aquí en la sala", "ve y limpia la cocina" -> termina la charla y limpia esa zona (cleaner);
      "¿me traes la banana de la cocina?"              -> bring_object con lugar (sam_fetch la trae a la persona);
      "tira la botella a la basura"                    -> sam_fetch la recoge y la suelta en el basurero del cuarto;
      "deja de limpiar"                                -> stop.
  - Gemini: bring_object(object, place) con los objetos y lugares de SAM; en la charla del visitante además
    clean_area (antes sólo estaba en el chat del operador).
  - No acepta una llamada nueva mientras SAM trae algo pedido desde el chat (los dos usarían Nav2).
  - POST /api/visitor_text {"text": "..."}: la misma frase que /api/visitor_voice, sin audio (pruebas).
"""
import json
from urllib.parse import parse_qs
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "pepper_app", "bridge"))

import rclpy                                                    # noqa: E402
import yaml                                                     # noqa: E402
from std_msgs.msg import Float32, String                        # noqa: E402

sys.path.insert(0, os.path.join(REPO, "sam_coppelia"))
from sam_coppelia import intents                                # noqa: E402
from sam_coppelia.pt import a as pt_a, pt                       # noqa: E402

import gemini_agent                                             # noqa: E402
import pepper_bridge as base                                    # noqa: E402

REMAPS = {
    "/pepper/cmd_vel": "/sam/cmd_vel",
    "/pepper/odom_groundtruth": "/sam/odom_groundtruth",
    "/pepper/camera/front/image_raw": "/sam/camera/image_raw",
}

HOUSE_DESCRIPTION = (
    "Você se move por uma casa térrea de uns 13 x 9 m: um corredor comprido de leste a oeste com a "
    "porta de entrada a leste; a oeste do corredor, a sala de jantar (mesa com quatro cadeiras) e a cozinha "
    "(bancada com pia, cafeteira e micro-ondas, e um balcão com banquetas); ao sul, a sala de estar "
    "(sofás, mesa oval e televisão); ao norte do corredor, um hall de entrada; e a leste, o quarto "
    "com a cama. Na casa há pessoas: umas estão paradas e outras caminham (pelo corredor, entre "
    "a cozinha e a sala de jantar e pela sala). Não invente objetos que você não vê na sua imagem. "
)

# Pepper/museu -> SAM/casa (2026-12-02: os textos da base agora estão em português; SAM fala pt-BR).
# Do mais longo ao mais curto: primeiro as frases inteiras, depois as palavras soltas
TEXT = [
    ("Você é o Pepper, um robô humanoide de serviço e guia do museu",
     "Você é o SAM, um robô de serviço com rodas que ajuda numa casa"),
    ("Você é o Pepper, um robô humanoide guia do museu",
     "Você é o SAM, um robô de serviço com rodas que ajuda numa casa"),
    ("base de carga no canto sudoeste", "base de carga no fundo do quarto"),
    ("Sou o Pepper, seu guia do museu", "Sou o SAM, o robô da casa"),
    ("seu robô humanoide e guia do museu", "o robô de serviço da casa"),
    ("robô humanoide", "robô"),
    ("como guia do museu", "como robô da casa"),
    ("guia do museu", "robô da casa"),
    ("Escaneando o ambiente do museu", "Olhando ao redor"),
    ("aproveite o resto do museu", "tenha um bom dia"), ("Aproveite o resto do museu", "Tenha um bom dia"),
    ("aproveite o museu", "tenha um bom dia"),
    ("um visitante do museu", "uma pessoa da casa"),
    ("do museu", "da casa"), ("ao museu", "à casa"), ("no museu", "na casa"), ("o museu", "a casa"),
    ("O museu", "A casa"), ("um museu", "uma casa"), ("museu", "casa"),
    ("do Pepper", "do SAM"), ("o Pepper", "o SAM"), ("Pepper", "SAM"),
]


def adapt(text):
    if not isinstance(text, str):
        return text
    text = pt(text)                 # frases em espanhol dos nós da main (sam_coppelia/pt.py)
    for a, b in TEXT:
        text = text.replace(a, b)
    return text


def adapt_obj(obj):
    """Lo mismo en las descripciones de las herramientas de Gemini (sin tocar nombres ni claves)."""
    return json.loads(adapt(json.dumps(obj, ensure_ascii=False)))


# --- Gemini: descripción de la casa y textos adaptados -------------------------------------------
gemini_agent.MUSEUM_DESCRIPTION = HOUSE_DESCRIPTION
gemini_agent.VISITOR_INSTRUCTION = adapt(gemini_agent.VISITOR_INSTRUCTION)
gemini_agent.FETCH_INSTRUCTION = adapt(gemini_agent.FETCH_INSTRUCTION)

_converse = gemini_agent.GeminiAgent._converse


def _sam_converse(self, system_instruction, user_text, conversation_history, tools):
    return _converse(self, adapt(system_instruction), user_text, conversation_history, adapt_obj(tools))


gemini_agent.GeminiAgent._converse = _sam_converse

# --- Gemini: objetos de SAM, lugar en bring_object y limpieza en la charla del visitante ----------------
FETCH_PLACES = {"mesa_cocina": "a mesa da sala de jantar, ao lado da cozinha", "sofa": "o sofá da sala"}
gemini_agent.FETCH_INSTRUCTION = (
    "Você pode buscar objetos com a mão e trazê-los com bring_object: a banana e a garrafa estão na mesa "
    "da sala de jantar (ao lado da cozinha; place = mesa_cocina) e há outra banana no sofá da sala (place = sofa). "
    "Se pedirem para trazer algum (p. ex. «me traz a banana da cozinha?», «me dá a garrafa»), chame "
    "bring_object com object = banana ou botella (botella = a garrafa) e o place se disserem, e responda numa frase "
    "que vai buscar e volta logo. Se pedirem outra coisa, diga que por enquanto só consegue trazer a banana ou a "
    "garrafa. ")
VISITOR_CLEANING = (
    "Você também limpa o piso da casa. Zonas: {zones}. Se a pessoa pedir para limpar (p. ex. «limpe aqui», "
    "«vá limpar a cozinha»; a cozinha é a zona comedor; «aqui» = zona aqui), chame clean_area e diga numa "
    "frase que vai limpar essa zona: a conversa termina e você começa a limpar. ")


CLEAR_INSTRUCTION = (
    "«Limpe a mesa» ou «limpe o sofá» NÃO é varrer o piso: é desocupar esse móvel, jogando no lixo tudo o que "
    "está em cima (a mesa da sala de jantar: place = mesa_cocina; o sofá da sala: place = sofa). Para isso chame "
    "clear_surface e responda numa frase que vai limpá-lo. «Limpe a sala/a cozinha/o corredor» é sim o piso "
    "(clean_area). ")
gemini_agent.FETCH_INSTRUCTION = gemini_agent.FETCH_INSTRUCTION + CLEAR_INSTRUCTION


def _fetch_tools(self):
    if not self._fetch_ok():
        return []
    return [{
        "name": "clear_surface",
        "description": "Desocupa um móvel: vai, pega um por um os objetos que estão em cima e joga na lixeira "
                       "daquele cômodo («limpe a mesa», «limpe o sofá»).",
        "parameters": {"type": "OBJECT", "properties": {
            "place": {"type": "STRING", "enum": list(FETCH_PLACES),
                      "description": "Qual móvel: " + "; ".join(f"{k} = {v}" for k, v in FETCH_PLACES.items())}},
            "required": ["place"]},
    }, {
        "name": "bring_object",
        "description": "Vai ao móvel, pega o objeto com a mão e traz para quem pediu.",
        "parameters": {"type": "OBJECT", "properties": {
            "object": {"type": "STRING", "enum": ["banana", "botella"], "description": "O que trazer (botella = a garrafa)."},
            "place": {"type": "STRING", "enum": list(FETCH_PLACES),
                      "description": "Onde está: " + "; ".join(f"{k} = {v}" for k, v in FETCH_PLACES.items())}},
            "required": ["object"]},
    }]


def _visitor_tools_spec(self):
    tools = _base_visitor_tools(self)
    node = self.bridge_node
    zones = node.clean_zones() if node is not None and hasattr(node, "clean_zones") else []
    if zones:
        tools[0]["functionDeclarations"].append({
            "name": "clean_area",
            "description": "Encerra a conversa e limpa uma zona da casa (aqui = onde vocês estão agora).",
            "parameters": {"type": "OBJECT", "properties": {
                "zone": {"type": "STRING", "enum": [z["key"] for z in zones] + ["aqui", "todo"]}},
                "required": ["zone"]}})
    return tools


_base_visitor_tools = gemini_agent.GeminiAgent._visitor_tools_spec
_base_execute = gemini_agent.GeminiAgent._execute_tool
_base_visitor_response = gemini_agent.GeminiAgent.visitor_response


def _execute_tool(self, name, args):
    node = self.bridge_node
    if name == "clear_surface" and node is not None:
        place = str(args.get("place", "mesa_cocina"))
        if self._visitor_mode:                 # en la charla: se lanza al terminarla (visitor_chat)
            node.pending_clear = place
            return {"status": "clearing", "place": place}
        err = node.clear_surface(place)
        return {"status": "error", "error": err} if err else {"status": "clearing", "place": place}
    if name == "bring_object" and node is not None:
        obj = str(args.get("object", "banana")) or "banana"
        err = node.bring_object(obj, to_visitor=self._visitor_mode, place=args.get("place"))
        return {"status": "error", "error": err} if err else {"status": "going", "object": obj}
    if name == "clean_area" and node is not None and self._visitor_mode:
        zone = node.resolve_zone(args.get("zone", "aqui"))
        node.pending_clean = zone          # se lanza al terminar la charla (visitor_chat)
        return {"status": "cleaning", "zone": node.zone_name(zone)}
    return _base_execute(self, name, args)


def _visitor_response(self, user_text, conversation_history=None):
    node = self.bridge_node
    saved = gemini_agent.VISITOR_INSTRUCTION
    zones = node.clean_zones() if node is not None and hasattr(node, "clean_zones") else []
    if zones:
        gemini_agent.VISITOR_INSTRUCTION = saved + VISITOR_CLEANING.format(
            zones="; ".join(f"{z['key']} = {z['name']}" for z in zones))
    try:
        reply, ended, err = _base_visitor_response(self, user_text, conversation_history)
    finally:
        gemini_agent.VISITOR_INSTRUCTION = saved
    if node is not None and getattr(node, "pending_clean", None) is not None:
        ended = True
    return reply, ended, err


gemini_agent.GeminiAgent._fetch_tools = _fetch_tools
gemini_agent.GeminiAgent._visitor_tools_spec = _visitor_tools_spec
gemini_agent.GeminiAgent._execute_tool = _execute_tool
gemini_agent.GeminiAgent.visitor_response = _visitor_response
base.FETCH_END = base.FETCH_END + ("dropped",)
OBJ_KEY = {"botella": "botella_delgada"}          # nome do Gemini -> chave de intents.OBJECT_SAID     # sam_fetch: se le cayó al llevarlo


# --- Personajes del selector de la app («Hablo como…», 2026-11-30) -----------------------------------
def load_people():
    """Personas quietas de config/house.yaml con `label` y `call_from`: {name: {name, label, pos, call_from}}."""
    try:
        cfg = yaml.safe_load(open(os.path.join(REPO, "sam_coppelia", "config", "house.yaml"), encoding="utf-8"))
    except OSError:
        return {}
    return {p["name"]: {"name": p["name"], "label": p["label"], "pos": list(p.get("look_at") or [p["x"], p["y"]]),
                        "call_from": list(p["call_from"]), "no_detect": bool(p.get("no_detect", False))}
            for p in cfg.get("people_static", []) if p.get("label") and p.get("call_from")}


class _PersonaCallPub:
    """Envuelve el publicador de /pepper/visitor_call: con un personaje elegido, la llamada sale como JSON
    {"text", "persona"} (la entiende sam_coppelia/visitor_approach.py)."""
    def __init__(self, pub, node):
        self.pub, self.node = pub, node

    def get_subscription_count(self):
        return self.pub.get_subscription_count()

    def publish(self, msg):
        p = self.node.call_persona
        if p:
            msg = String(data=json.dumps({"text": msg.data, "persona": p}, ensure_ascii=False))
            self.node.get_logger().info(f"Chamada como «{p['label']}»")
        self.pub.publish(msg)


# --- Bridge: textos, cabeza y base ----------------------------------------------------------------
class SamBridgeState(base.AppBridgeState):
    def __init__(self):
        super().__init__()
        for m in self.chat_history:
            m["text"] = adapt(m["text"])

    def add_chat(self, sender, text):
        return super().add_chat(sender, adapt(text))

    def add_visitor_log(self, kind, text, phase=None):
        return super().add_visitor_log(kind, adapt(text), phase)

    def generate_placeholder(self, text="SAM Camera Waiting..."):
        return super().generate_placeholder(adapt(text))


class SamBridgeNode(base.PepperBridgeNode):
    def __init__(self, state):
        super().__init__(state)
        self.head_yaw_pub = self.create_publisher(Float32, "/pepper/head/yaw", 10)
        self.head_pitch_pub = self.create_publisher(Float32, "/pepper/head/pitch", 10)
        self.people = load_people()
        self.call_persona = None
        self.visitor_call_pub = _PersonaCallPub(self.visitor_call_pub, self)
        self.get_logger().info("Bridge para SAM: " + ", ".join(f"{a} -> {b}" for a, b in REMAPS.items())
                               + "; cabeza en /pepper/head/yaw|pitch (Float32)")

    def publish_head(self, yaw, pitch):
        self.head_yaw_pub.publish(Float32(data=float(yaw)))
        self.head_pitch_pub.publish(Float32(data=float(pitch)))

    def publish_cmd_vel(self, linear_x, linear_y, angular_z):
        super().publish_cmd_vel(linear_x, 0.0, angular_z)     # base diferencial

    def publish_say(self, text):
        super().publish_say(adapt(text))

    # estados com "text" dos nós da main (place_navigator, autodock, cleaner, visitor_approach): em português
    def _pt_status(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return msg
        if isinstance(st, dict) and isinstance(st.get("text"), str):
            st["text"] = adapt(st["text"])
            msg = String(data=json.dumps(st, ensure_ascii=False))
        return msg

    def place_status_cb(self, msg):
        super().place_status_cb(self._pt_status(msg))

    def dock_status_cb(self, msg):
        super().dock_status_cb(self._pt_status(msg))

    def clean_status_cb(self, msg):
        super().clean_status_cb(self._pt_status(msg))

    def visitor_status_cb(self, msg):
        super().visitor_status_cb(self._pt_status(msg))

    def say_cb(self, msg):
        super().say_cb(String(data=adapt(msg.data)))

    # ---------- órdenes en la charla (2026-11-28) ----------
    pending_clean = None
    pending_clear = None

    def _zone_rects(self):
        if not hasattr(self, "_rects"):
            path = os.path.join(REPO, "sam_coppelia", "config", "dirt.yaml")
            try:
                z = yaml.safe_load(open(path)).get("zones", {})
                self._rects = {k: v["rect"] for k, v in z.items()}
            except Exception:  # noqa: BLE001
                self._rects = {}
        return self._rects

    def resolve_zone(self, zone):
        """clave de limpieza, None = toda la casa; "aqui" = la zona donde está SAM (a ~1 m de la persona)"""
        if zone in (None, "", "todo"):
            return None
        if zone == "aqui":
            with self.state.lock:
                x, y = self.state.robot_x, self.state.robot_y
            return intents.zone_at(x, y, self._zone_rects())
        keys = [z["key"] for z in self.clean_zones()]
        if zone in keys:
            return zone
        it = intents.parse("limpia " + str(zone), keys)
        return it.get("zone") if it and it.get("zone") not in ("aqui", "todo") else None

    def zone_name(self, zone):
        if zone is None:
            return "a casa toda"
        return next((z["name"] for z in self.clean_zones() if z["key"] == zone), zone)

    def bring_object(self, obj, to_visitor, place=None, deliver=None):
        """Como el del bridge, con el lugar (sam_fetch) y otros destinos ({"bin": cuarto})."""
        if not self.fetch_available():
            return 'sam_fetch não está rodando (house.launch.py)'
        with self.state.lock:
            if self.state.fetch_for is not None:
                return 'já estou trazendo algo'
            if to_visitor:
                if self.state.visitor_phase != 'talking' or (deliver is None and not self.state.visitor_target):
                    return 'não sei onde você está'
                if deliver is None:
                    deliver = {'person': list(self.state.visitor_target)}
                self.state.visitor_phase = 'fetching'
                self.state.visitor_status = {'phase': 'fetching', 'text': f'Vou buscar {intents.OBJECT_SAID.get(OBJ_KEY.get(obj, obj), obj)}.'}
                self.state.visitor_since = base.time.time()
            else:
                if self.state.visitor_phase in base.VISITOR_ACTIVE:
                    return 'o SAM está atendendo alguém'
                deliver = deliver or 'here'
            self.state.fetch_for = 'visitor' if to_visitor else 'chat'
        req = {'object': obj, 'deliver': deliver}
        if place:
            req['place'] = place
        self.fetch_pub.publish(String(data=json.dumps(req, ensure_ascii=False)))
        self.get_logger().info(f'Traer {obj} ({place or "lugar por defecto"}) a {deliver}')
        if to_visitor:
            self.visitor_done_pub.publish(String(data=f'O SAM vai buscar {obj}.'))
        return None

    def clear_surface(self, place, room=None):
        """«limpia la mesa/el sofá» → sam_fetch bota todo lo que hay encima en el basurero del cuarto"""
        if not self.fetch_available():
            return 'sam_fetch não está rodando (house.launch.py)'
        with self.state.lock:
            if self.state.fetch_for is not None:
                return 'já estou fazendo outro pedido'
            if self.state.visitor_phase in base.VISITOR_ACTIVE and self.state.visitor_phase != 'talking':
                return 'o SAM está atendendo alguém'
            self.state.fetch_for = 'chat'
        room = room or intents.SURFACE_BIN.get(place, 'cocina')
        self.fetch_pub.publish(String(data=json.dumps({'clear': place, 'deliver': {'bin': room}})))
        self.get_logger().info(f'Despejar {place} → basurero de {room}')
        return None

    def restock_objects(self):
        if not self.fetch_available():
            return 'sam_fetch não está rodando (house.launch.py)'
        with self.state.lock:
            if self.state.fetch_for is not None:
                return 'estou fazendo outro pedido'
            self.state.fetch_for = 'chat'
        self.fetch_pub.publish(String(data=json.dumps({'restock': True})))
        return None

    def _direct_order(self, it, who):
        """orden que no necesita que SAM vaya hasta la persona: despejar un mueble o reponer. Devuelve la respuesta."""
        if it["kind"] == "clear":
            err = self.clear_surface(it["place"], it.get("bin"))
            return (f"Desculpe, agora não posso: {err}." if err else
                    f"Claro! Vou limpar {it['said']}: o que estiver em cima vai para o lixo.")
        err = self.restock_objects()
        return f"Desculpe, agora não posso: {err}." if err else "Vou recolocar os objetos no lugar."

    def visitor_call(self, text):
        # «limpia la mesa» / «limpia el sofá» dicho por cualquier personaje: SAM va directo al mueble, sin ir
        # antes hasta la persona (2026-12-01)
        it = intents.parse(text)
        if it is not None and it["kind"] in ("clear", "restock"):
            persona = getattr(self, "call_persona", None)
            who = persona["label"] if persona else "visitante"
            self.state.add_visitor_log('visitor', f"[{who}] {text}" if persona else text)
            reply = self._direct_order(it, who)
            self.state.add_visitor_log('pepper', reply)
            self.publish_say(reply)
            self.get_logger().info(f'Orden directa de {who}: "{text}" → {it["kind"]}')
            return None
        with self.state.lock:
            fetching = self.state.fetch_for is not None
            recent_end = (self.state.visitor_phase == 'ended'
                          and base.time.time() - self.state.visitor_since < 30.0)
        if fetching:
            return 'o SAM está trazendo algo; chame-o daqui a pouco'
        t = intents.norm(text).strip()
        if recent_end and t in ('gracias', 'muchas gracias', 'ok', 'vale', 'chao', 'adios', 'gracias sam',
                                'ok gracias', 'listo', 'de nada', 'obrigado', 'obrigada', 'muito obrigado',
                                'muito obrigada', 'obrigado sam', 'obrigada sam', 'valeu', 'tchau', 'ok obrigado',
                                'ok obrigada', 'beleza', 'pronto'):
            self.state.add_visitor_log('visitor', text)
            return None            # "gracias" justo al terminar no es una llamada nueva
        return super().visitor_call(text)

    def visitor_chat(self, text):
        """Orden clara (intents.py) → se ejecuta; si no, charla con Gemini (que también tiene las herramientas)."""
        keys = [z["key"] for z in self.clean_zones()]
        it = intents.parse(text, keys or None)
        if it is not None and it["kind"] == "clean" and not keys:
            it = None                                   # la limpieza no corre: que conteste Gemini
        if it is None:
            reply, ended = super().visitor_chat(text)
            if getattr(self, "pending_clear", None) is not None:      # Gemini llamó clear_surface
                place, self.pending_clear = self.pending_clear, None
                self.visitor_end('Vou limpar o móvel.')
                err = self.clear_surface(place)
                if err:
                    self.publish_say(f'Desculpe, não posso: {err}.')
                return reply, True
            if ended and self.pending_clean is not None:
                self._start_pending_clean()
            elif self.pending_clean is not None:        # Gemini llamó clean_area sin cerrar la charla
                self.visitor_end('Vou limpar.')
                self._start_pending_clean()
                ended = True
            return reply, ended
        self.state.add_visitor_log('visitor', text)
        with self.state.lock:
            self.state.visitor_chat.append({'sender': 'user', 'text': text})
        ended = False
        if it["kind"] in ("clear", "restock"):
            reply = self._direct_order(it, "visitante") if it["kind"] == "restock" else None
            if it["kind"] == "clear":
                self.visitor_end('A pessoa pediu para limpar um móvel.')
                reply = self._direct_order(it, "visitante")
                ended = True
            with self.state.lock:
                self.state.visitor_chat.append({'sender': 'pepper', 'text': reply})
            self.state.add_visitor_log('pepper', reply)
            self.publish_say(reply)
            return reply, ended
        if it["kind"] == "clean":
            zone = None if it["zone"] == "todo" else self.resolve_zone(it["zone"])
            said = it.get("said") if it["zone"] not in ("aqui",) else (
                "aqui, " + self.zone_name(zone)) if zone else "aqui"
            if it.get("error"):
                reply = f"Desculpe, {it['error']}."
            else:
                self.pending_clean = zone if zone is not None else "__todo__"
                reply = f"Claro! Vou limpar {said}."
                ended = True
        elif it["kind"] in ("fetch", "bin"):
            obj = "botella" if it["object"] == "botella_delgada" else it["object"]
            deliver = None
            if it["kind"] == "bin":
                place = it.get("place") or "mesa_cocina"
                deliver = {"bin": {"mesa_cocina": "cocina", "sofa": "sala"}.get(place, "cocina")}
            err = self.bring_object(obj, to_visitor=True, place=it.get("place"), deliver=deliver)
            if err:
                reply = f"Desculpe, agora não posso: {err}."
            elif it["kind"] == "bin":
                reply = f"Claro! Pego {it['said']} e jogo no lixo."
            else:
                where = f" {pt_a(it['place_said'])}" if it.get("place_said") else ""
                reply = f"Claro! Vou{where} buscar {it['said']} e volto logo."
        else:   # stop
            self.stop_cleaning()
            reply = "Pronto, paro de limpar."
        with self.state.lock:
            self.state.visitor_chat.append({'sender': 'pepper', 'text': reply})
        self.state.add_visitor_log('pepper', reply)
        self.publish_say(reply)
        if ended:
            self.visitor_end('A pessoa pediu para limpar.')
            self._start_pending_clean()
        return reply, ended

    def _start_pending_clean(self):
        zone, self.pending_clean = self.pending_clean, None
        if zone is None:
            return
        err = self.start_cleaning(None if zone == "__todo__" else zone)
        if err:
            self.get_logger().warn(f'limpieza pedida en la charla: {err}')
            self.publish_say(f'Desculpe, não posso limpar: {err}.')


# --- POST /api/visitor_text (pruebas sin audio) -------------------------------------------------------
# Con personaje: POST /api/visitor_voice?persona=<name> (la app) o {"text", "persona"} en /api/visitor_text.
_base_do_post = base.BridgeHTTPHandler.do_POST
_base_do_get = base.BridgeHTTPHandler.do_GET


def _do_get(self):
    if base.urlparse(self.path).path != '/api/people':
        return _base_do_get(self)
    node = self.bridge_node
    people = list(node.people.values()) if node is not None else []
    self._send_json(200, {'status': 'ok', 'people': [{'key': p['name'], 'label': p['label']} for p in people]})


def _do_post(self):
    parsed = base.urlparse(self.path)
    node = self.bridge_node
    if parsed.path == '/api/visitor_voice':
        key = parse_qs(parsed.query).get('persona', [''])[0]
        if node is not None:
            node.call_persona = node.people.get(key)
        try:
            return _base_do_post(self)
        finally:
            if node is not None:
                node.call_persona = None
    if parsed.path != '/api/visitor_text':
        return _base_do_post(self)
    n = int(self.headers.get('Content-Length', 0))
    try:
        body = json.loads(self.rfile.read(n).decode('utf-8') if n else '{}')
        text = str(body.get('text', '')).strip()
        key = str(body.get('persona', '') or '')
    except Exception:  # noqa: BLE001
        text, key = '', ''
    if node is not None:
        node.call_persona = node.people.get(key)
    try:
        _visitor_text(self, node, text)
    finally:
        if node is not None:
            node.call_persona = None


def _visitor_text(self, node, text):
    if not text or node is None:
        self._send_json(400, {'status': 'error', 'error': 'falta text'})
        return
    with self.state.lock:
        phase = self.state.visitor_phase
    if phase == 'offering':
        node.visitor_take(text)
        self._send_json(200, {'status': 'ok', 'taken': True})
    elif phase == 'fetching':
        self.state.add_visitor_log('visitor', text)
        self._send_json(200, {'status': 'ok', 'reply': 'Um momento, vou buscar o que você me pediu.'})
    elif phase == 'talking':
        reply, ended = node.visitor_chat(text)
        self._send_json(200, {'status': 'ok', 'reply': reply, 'ended': ended})
    else:
        err = node.visitor_call(text)
        self._send_json(503 if err else 200, {'status': 'error' if err else 'ok', 'sent': not err, 'error': err})


base.BridgeHTTPHandler.do_POST = _do_post
base.BridgeHTTPHandler.do_GET = _do_get


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    port = int(args[0]) if args else 8080
    ros_args = ["--ros-args"] + [x for a, b in REMAPS.items() for x in ("-r", f"{a}:={b}")]
    rclpy.init(args=[sys.argv[0]] + ros_args)
    state = SamBridgeState()
    node = SamBridgeNode(state)
    base.threading.Thread(target=base.run_server, args=(port, state, node), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
