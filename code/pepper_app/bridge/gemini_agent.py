#!/usr/bin/env python3
"""
Gemini Flash Agent with Function Calling for Pepper ROS 2 Bridge.
Uses Google Cloud Vertex AI only (OAuth2 via gcloud Application Default Credentials).
"""

import base64
import os
import json
import time
import shutil
import subprocess
import urllib.request
import urllib.error
import numpy as np

# El entorno de pepper_museum (modelo "ISCAS Museum", museo de tecnología del software): salas y
# temas sacados de los carteles de sus texturas y del mapa museum_hokuyo (~19 x 22 m).
MUSEUM_DESCRIPTION = (
    "Você se move por um museu de tecnologia de software (o Museu ISCAS, do Instituto de Software "
    "da Academia Chinesa de Ciências), um andar de uns 19 x 22 m com paredes cinzas e piso claro. "
    "Nas paredes há painéis e cartazes informativos (muitos em chinês) sobre: introdução ao "
    "museu, o desenvolvimento dos computadores, história do software no mundo, sistemas operacionais, "
    "processamento de texto em chinês, métodos e ambientes de desenvolvimento de software, ciência da "
    "computação e teoria do software, e o desenvolvimento da indústria de software. "
    "O percurso é um grande corredor que rodeia um bloco central de exposição; a oeste há salas "
    "laterais e uma estrutura circular, e ao norte uma sala ampla. "
    "Há visitantes no museu: uns estão parados olhando as exposições e outros caminham. "
    "Você pode contar os temas do museu em geral, mas não sabe que tema está em cada zona: não "
    "diga qual há perto de você a menos que o leia na sua imagem, e não invente detalhes de um cartaz "
    "concreto que você não consiga ler. "
)

# Conversa com um visitante (aba Visitante da app), depois de se aproximar dele com visitor_approach
VISITOR_INSTRUCTION = (
    "Agora você está diante de um visitante do museu: ele te chamou, você o procurou com a câmera e se "
    "aproximou dele, e já o cumprimentou («Olá, em que posso ajudar?»): não cumprimente de novo. Converse "
    "com ele como guia do museu: responda às perguntas dele, conte sobre os temas do "
    "museu e pergunte o que o interessa. Ele está na sua frente na imagem da sua câmera: você pode "
    "comentar o que vê dele se vier ao caso. Fique de frente para ele (não diga que não se move). "
    "Quando o visitante der a conversa por encerrada (diz que não tem mais perguntas, se despede, "
    "ou agradece a ajuda sem pedir mais nada), chame end_conversation e despeça-se com uma frase "
    "breve e gentil. Se ele agradecer mas continuar perguntando, responda e não a encerre. "
)
# Trazer objetos da mesa das frutas (pepper_fetch), se fetch_object estiver rodando
FETCH_INSTRUCTION = (
    "No museu há uma mesinha com fruta (uma maçã). Você pode ir buscá-la com a mão direita "
    "e trazê-la com bring_object (object = o nome que a pessoa usar, p. ex. «maçã»). Se "
    "pedirem uma maçã, fruta ou algo para comer da mesa (p. ex. «me traz uma maçã?», «você me "
    "dá uma maçã?»), chame bring_object e responda numa frase que vai buscá-la e "
    "volta logo. Se pedirem outra coisa que não está na mesa, diga que por enquanto só consegue "
    "trazer a maçã. "
)
# Despedidas para quando o Gemini não responde (parser local); português e espanhol
FAREWELL_WORDS = ("obrigado", "obrigada", "tchau", "até logo", "ate logo", "é só isso", "e so isso", "nada mais",
                  "mais nada", "não tenho mais", "nao tenho mais", "valeu",
                  "gracias", "adios", "adiós", "chao", "chau", "hasta luego", "eso es todo",
                  "nada mas", "nada más", "ninguna", "no tengo mas", "no tengo más")
# Língua das respostas (o SAM fala com o professor da UNICAMP: português do Brasil)
LANGUAGE_RULE = ("Responda SEMPRE em português do Brasil, mesmo que a pessoa escreva em outra língua, "
                 "a menos que ela peça explicitamente outra língua. ")

MAX_TOOL_ROUNDS = 3  # llamadas a Gemini por mensaje como máximo
SETTLE_TIME = 1.0  # s tras un movimiento antes de tomar la imagen nueva (la cámara va a ~2.5 fps)


class GeminiAgent:
    def __init__(self, bridge_node=None):
        self.bridge_node = bridge_node
        self.last_error = None

        # Load environment values
        self.env_vars = self._load_all_env_vars()
        self.model = self.env_vars.get("GEMINI_MODEL", "gemini-3.5-flash")
        self.thinking_level = self.env_vars.get("GEMINI_THINKING_LEVEL", "LOW")
        self.gcp_project_id = self.env_vars.get("GCP_PROJECT_ID")
        # gemini-3.x models are served from the 'global' location
        self.gcp_location = self.env_vars.get("GCP_LOCATION", "global")
        self.use_vertex = True

        # Token cache for Vertex AI
        self._cached_token = None
        self._token_expiry = 0.0

    def is_configured(self):
        return bool(self.gcp_project_id)

    def _vertex_url(self):
        host = ("aiplatform.googleapis.com" if self.gcp_location == "global"
                else f"{self.gcp_location}-aiplatform.googleapis.com")
        return (f"https://{host}/v1/projects/{self.gcp_project_id}/locations/"
                f"{self.gcp_location}/publishers/google/models/{self.model}:generateContent")


    def _load_all_env_vars(self):
        vars_dict = dict(os.environ)
        # .env en $SAM_ENV_FILE, en la raíz del repo o en pepper_app/ (subiendo desde este archivo), y la copia del
        # checkout principal de Kevin
        here = os.path.dirname(os.path.realpath(__file__))
        paths = [os.environ.get("SAM_ENV_FILE", "")]
        d = here
        for _ in range(4):
            d = os.path.dirname(d)
            paths += [os.path.join(d, ".env"), os.path.join(d, "pepper_app", ".env")]
        paths += [
            "/home/kevao/Robotica/2026-IA368II-Proyecto-Robotica/.env",
            "/home/kevao/Robotica/2026-IA368II-Proyecto-Robotica/pepper_app/.env"
        ]
        for p in paths:
            if os.path.exists(p):
                try:
                    with open(p, "r", encoding="utf-8") as f:
                        for line in f:
                            line = line.strip()
                            if line and not line.startswith("#") and "=" in line:
                                parts = line.split("=", 1)
                                k = parts[0].strip()
                                v = parts[1].strip("\"' ")
                                if v:
                                    vars_dict[k] = v
                except Exception:
                    pass
        return vars_dict

    def _get_vertex_token(self):
        now = time.time()
        if self._cached_token and now < self._token_expiry:
            return self._cached_token

        # Find gcloud binary
        gcloud_bin = shutil.which("gcloud") or os.path.expanduser("~/google-cloud-sdk/bin/gcloud")
        if not os.path.exists(gcloud_bin):
            return None

        # Try print-access-token (or application-default)
        for cmd in [
            [gcloud_bin, "auth", "application-default", "print-access-token"],
            [gcloud_bin, "auth", "print-access-token"]
        ]:
            try:
                proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=5)
                token = proc.stdout.strip()
                if proc.returncode == 0 and len(token) > 20:
                    self._cached_token = token
                    self._token_expiry = now + 1800 # 30 min cache
                    return token
            except Exception:
                continue

        return None

    def _visitor_tools_spec(self):
        return [{"functionDeclarations": [{
            "name": "end_conversation",
            "description": "Encerra a conversa com o visitante quando ele a dá por terminada "
                           "(não tem mais perguntas, se despede ou agradece a ajuda).",
            "parameters": {"type": "OBJECT", "properties": {}},
        }] + self._fetch_tools()}]

    def _fetch_ok(self):
        node = self.bridge_node
        return node is not None and hasattr(node, "fetch_available") and node.fetch_available()

    def _fetch_tools(self):
        if not self._fetch_ok():
            return []
        return [{
            "name": "bring_object",
            "description": "Vai à mesa da fruta, pega o objeto com a mão e traz para quem pediu.",
            "parameters": {"type": "OBJECT", "properties": {
                "object": {"type": "STRING", "description": "O que trazer, p. ex. 'maçã'."}},
                "required": ["object"]},
        }]

    def _places(self):
        """Lugares con nombre que publica place_navigator (vacío si no corre)."""
        state = getattr(self.bridge_node, "state", None)
        if state is None:
            return []
        with state.lock:
            return list(state.places)

    def _places_instruction(self):
        places = self._places()
        if not places:
            return ""
        lines = "; ".join(f"{p['key']} = {p['name']} ({p['about']})" for p in places)
        return ("Você conhece estes lugares do museu e pode ir até eles com go_to_place: " + lines + ". "
                "Se pedirem para ir, voltar ou correr até um deles (ou levar alguém), chame go_to_place "
                "com a chave dele e run=true se pedirem para correr ou ir rápido; responda numa frase que vai "
                "para lá (você avisará ao chegar). Se citarem um lugar que não está na lista, diga isso. ")

    def _cleaning_instruction(self):
        """Zonas para limpiar y estado actual de batería/limpieza (vacío si pepper_cleaning no corre)."""
        node = self.bridge_node
        if node is None or not hasattr(node, "clean_zones"):
            return ""
        zones = node.clean_zones()
        if not zones:
            return ""
        with node.state.lock:
            summary = node.state_cleaning_summary()
        names = "; ".join(f"{z['key']} = {z['name']}" for z in zones)
        return ("Você também limpa o piso do museu (passa por cima da sujeira com a sua base) e tem uma "
                "base de carga no canto sudoeste. Zonas que você pode limpar: " + names + ". "
                "Se pedirem para limpar, chame clean_area (zone=todo para o museu todo); para parar de limpar, "
                "stop_cleaning; para ir se carregar ou sair da base, charge. Se a sua bateria cair abaixo de 20 % "
                "você vai se carregar sozinho e depois continua limpando de onde parou. Estado atual: " + summary + " ")

    def _cleaning_tools(self):
        node = self.bridge_node
        zones = node.clean_zones() if node is not None and hasattr(node, "clean_zones") else []
        if not zones:
            return []
        return [
            {"name": "clean_area",
             "description": "Limpa uma zona do museu (ou o museu todo) percorrendo-a em zigue-zague com o Nav2.",
             "parameters": {"type": "OBJECT", "properties": {
                 "zone": {"type": "STRING", "enum": [z["key"] for z in zones] + ["todo"],
                          "description": "Chave da zona, ou 'todo' para o museu todo."}},
                 "required": ["zone"]}},
            {"name": "stop_cleaning", "description": "Para de limpar.",
             "parameters": {"type": "OBJECT", "properties": {}}},
            {"name": "charge",
             "description": "Vai à base de carga e se acopla (dock), ou sai dela (undock).",
             "parameters": {"type": "OBJECT", "properties": {
                 "action": {"type": "STRING", "enum": ["dock", "undock"]}}, "required": ["action"]}},
            {"name": "get_status",
             "description": "Bateria, se está carregando, o que está limpando e o % limpo de cada zona.",
             "parameters": {"type": "OBJECT", "properties": {}}},
        ]

    def _get_tools_spec(self):
        places = self._places()
        go_to = [{
            "name": "go_to_place",
            "description": "Navega de forma autônoma (Nav2, evitando obstáculos) até um lugar com nome do museu.",
            "parameters": {
                "type": "OBJECT",
                "properties": {
                    "place": {"type": "STRING", "enum": [p["key"] for p in places],
                              "description": "Chave do lugar."},
                    "run": {"type": "BOOLEAN",
                            "description": "true para ir correndo (na velocidade máxima)."},
                },
                "required": ["place"],
            },
        }] if places else []
        return [
            {
                "functionDeclarations": go_to + self._cleaning_tools() + self._fetch_tools() + [
                    {
                        "name": "move_robot",
                        "description": "Move a base móvel do robô Pepper em uma direção determinada.",
                        "parameters": {
                            "type": "OBJECT",
                            "properties": {
                                "direction": {
                                    "type": "STRING",
                                    "enum": ["forward", "backward", "left", "right"],
                                    "description": "Direção do movimento: 'forward' para avançar, 'backward' para recuar, 'left' para girar à esquerda, 'right' para girar à direita."
                                },
                                "duration_seconds": {
                                    "type": "NUMBER",
                                    "description": "Duração do movimento em segundos (ex: 1.5)."
                                }
                            },
                            "required": ["direction"]
                        }
                    },
                    {
                        "name": "move_head",
                        "description": "Move os servos do pescoço/cabeça do Pepper (inclinação e giro).",
                        "parameters": {
                            "type": "OBJECT",
                            "properties": {
                                "yaw_deg": {
                                    "type": "NUMBER",
                                    "description": "Giro horizontal da cabeça em graus (-80 a +80). 0 é para a frente."
                                },
                                "pitch_deg": {
                                    "type": "NUMBER",
                                    "description": "Inclinação vertical em graus (-25 para cima, +25 para baixo). 0 é nivelado."
                                }
                            }
                        }
                    },
                    {
                        "name": "stop_robot",
                        "description": "Para imediatamente qualquer movimento do robô (parada de emergência).",
                        "parameters": {
                            "type": "OBJECT",
                            "properties": {}
                        }
                    },
                    {
                        "name": "get_robot_pose",
                        "description": "Obtém a posição atual (X, Y em metros e orientação Yaw) do Pepper no mapa do museu.",
                        "parameters": {
                            "type": "OBJECT",
                            "properties": {}
                        }
                    }
                ]
            }
        ]

    def _execute_tool(self, name, args):
        if not self.bridge_node:
            return {"status": "no_bridge_node"}

        if name == "move_robot":
            direction = args.get("direction", "forward")
            duration = float(args.get("duration_seconds", 1.5))
            duration = max(0.5, min(duration, 4.0))

            if direction == "forward":
                self.bridge_node._execute_timed_move(0.25, 0.0, duration)
            elif direction == "backward":
                self.bridge_node._execute_timed_move(-0.2, 0.0, duration)
            elif direction == "left":
                self.bridge_node._execute_timed_move(0.0, 0.5, duration)
            elif direction == "right":
                self.bridge_node._execute_timed_move(0.0, -0.5, duration)
            return {"status": "executed", "direction": direction, "duration": duration}

        elif name == "move_head":
            yaw_deg = float(args.get("yaw_deg", 0.0))
            pitch_deg = float(args.get("pitch_deg", 0.0))
            yaw_rad = np.clip(np.radians(yaw_deg), -1.5, 1.5)
            pitch_rad = np.clip(np.radians(pitch_deg), -0.5, 0.5)
            self.bridge_node.publish_head(yaw_rad, pitch_rad)
            return {"status": "executed", "yaw_deg": yaw_deg, "pitch_deg": pitch_deg}

        elif name == "clean_area":
            zone = args.get("zone", "todo")
            err = self.bridge_node.start_cleaning(None if zone == "todo" else zone)
            if err:
                return {"status": "error", "error": err}
            zname = next((z["name"] for z in self.bridge_node.clean_zones() if z["key"] == zone), "o museu")
            return {"status": "cleaning", "zone": zname}

        elif name == "stop_cleaning":
            self.bridge_node.stop_cleaning()
            return {"status": "stopped"}

        elif name == "charge":
            action = args.get("action", "dock")
            err = self.bridge_node.dock(action)
            return {"status": "error", "error": err} if err else {"status": "ok", "action": action}

        elif name == "get_status":
            return self.bridge_node.cleaning_status()

        elif name == "stop_robot":
            self.bridge_node.stop_all()
            return {"status": "stopped"}

        elif name == "go_to_place":
            key = args.get("place", "")
            place = next((p for p in self._places() if p["key"] == key), None)
            if place is None:
                return {"status": "error", "error": f"lugar desconhecido: {key}"}
            run = bool(args.get("run", False))
            err = self.bridge_node.go_to_place(key, run)
            if err:
                return {"status": "error", "error": err}
            return {"status": "going", "place": place["name"], "run": run}

        elif name == "end_conversation":
            return {"status": "ended"}

        elif name == "bring_object":
            obj = str(args.get("object", "manzana")) or "manzana"
            err = self.bridge_node.bring_object(obj, to_visitor=self._visitor_mode)
            return {"status": "error", "error": err} if err else {"status": "going", "object": obj}

        elif name == "get_robot_pose":
            with self.bridge_node.state.lock:
                x = self.bridge_node.state.robot_x
                y = self.bridge_node.state.robot_y
                yaw_deg = float(self.bridge_node.state.robot_yaw * 180.0 / np.pi)
            return {"x": round(x, 2), "y": round(y, 2), "yaw_degrees": round(yaw_deg, 1)}

        return {"status": "unknown_function"}

    _visitor_mode = False     # True mientras responde a un visitante (bring_object se lo lleva a él)

    def _front_frame(self):
        """Último JPEG de la cámara frontal (sin las cajas de YOLO), o None."""
        state = getattr(self.bridge_node, "state", None)
        if state is None:
            return None
        with state.lock:
            return state.front_frame_jpeg

    def generate_response(self, user_text, conversation_history=None):
        """Chat del operador (pestaña Chat). Devuelve (texto, error)."""
        system_instruction = (
            "Você é o Pepper, um robô humanoide de serviço e guia do museu numa simulação de ROS 2 Jazzy. "
            "Você é gentil, simpático, prestativo e curioso. "
            + MUSEUM_DESCRIPTION +
            "Você tem ferramentas para mover o corpo (move_robot), a cabeça (move_head), frear (stop_robot) "
            "e consultar sua posição (get_robot_pose). "
            + self._places_instruction() + self._cleaning_instruction()
            + (FETCH_INSTRUCTION + "Neste chat, «me traga» significa voltar para onde você está agora. "
               if self._fetch_ok() else "") +
            "Com cada mensagem do usuário você recebe a imagem atual da sua câmera frontal: use-a quando "
            "perguntarem o que você vê ou precisar olhar algo, e descreva só o que de fato aparece nela. "
            "Quando o usuário pedir uma ação física, chame a ferramenta correspondente. "
            + LANGUAGE_RULE +
            "Suas respostas devem ser breves, faladas e claras (no máximo 1 ou 2 frases em português do Brasil), "
            "já que serão reproduzidas pelo seu sintetizador de voz."
        )
        speech_text, executed_actions, err = self._converse(
            system_instruction, user_text, conversation_history, self._get_tools_spec())
        if err:
            return None, err
        if executed_actions and not speech_text:
            action_name = executed_actions[0][0]
            if action_name == "move_robot":
                speech_text = "Em movimento! Executando sua instrução."
            elif action_name == "move_head":
                speech_text = "Movendo a cabeça."
            elif action_name == "stop_robot":
                speech_text = "Parado!"
            elif action_name == "go_to_place":
                res = executed_actions[0][1]
                name = res.get("place", "")
                to = next((c + name[len(a):] for a, c in (("os ", "aos "), ("as ", "às "), ("o ", "ao "), ("a ", "à "))
                           if name.startswith(a)), "a " + name)
                speech_text = (f"{'Vou correndo' if res.get('run') else 'Vou'} {to}!"
                               if res.get("status") == "going" else f"Não posso ir: {res.get('error')}.")
            elif action_name == "clean_area":
                res = executed_actions[0][1]
                speech_text = (f"Vou limpar {res.get('zone')}." if res.get("status") == "cleaning"
                               else f"Não posso limpar: {res.get('error')}.")
            elif action_name == "stop_cleaning":
                speech_text = "Paro de limpar."
            elif action_name == "charge":
                res = executed_actions[0][1]
                speech_text = ("Vou para a base de carga." if res.get("action") == "dock" else "Saio da base.") \
                    if res.get("status") == "ok" else f"Não posso: {res.get('error')}."
            elif action_name == "get_status":
                with self.bridge_node.state.lock:
                    speech_text = self.bridge_node.state_cleaning_summary()
            elif action_name == "bring_object":
                res = executed_actions[0][1]
                speech_text = (f"Vou à mesa buscar {res.get('object')} e já te trago."
                               if res.get("status") == "going" else f"Não posso: {res.get('error')}.")
            elif action_name == "get_robot_pose":
                pose = executed_actions[0][1]
                speech_text = f"Estou na posição X: {pose.get('x')} m, Y: {pose.get('y')} m."
        return speech_text or "Entendido!", None

    def visitor_response(self, user_text, conversation_history=None):
        """Charla con el visitante (pestaña Visitante). Devuelve (texto, terminó, error); sin
        Gemini, un parser local reconoce las despedidas."""
        system_instruction = (
            "Você é o Pepper, um robô humanoide guia do museu numa simulação de ROS 2 Jazzy. "
            "Você é gentil, simpático e paciente. " + MUSEUM_DESCRIPTION + VISITOR_INSTRUCTION
            + (FETCH_INSTRUCTION + "Com bring_object você vai à mesa e volta até o visitante para "
               "entregar: diga só que vai buscar e que volta logo. " if self._fetch_ok() else "")
            + LANGUAGE_RULE +
            "Suas respostas devem ser breves, faladas e claras (no máximo 2 ou 3 frases em português do Brasil), "
            "já que serão reproduzidas pelo seu sintetizador de voz."
        )
        self._visitor_mode = True
        try:
            speech_text, executed_actions, err = self._converse(
                system_instruction, user_text, conversation_history, self._visitor_tools_spec())
        finally:
            self._visitor_mode = False
        if err:
            t = user_text.lower()
            if self._fetch_ok() and any(w in t for w in ("manzana", "fruta", "maçã", "maca")) and \
                    any(w in t for w in ("trae", "traer", "invita", "dame", "quiero", "traga", "traz", "me dá", "quero")):
                e = self.bridge_node.bring_object("manzana", to_visitor=True)
                return ("Claro! Vou à mesa buscar e volto logo." if e is None
                        else f"Desculpe, agora não posso: {e}."), False, err
            if any(w in t for w in FAREWELL_WORDS):
                return "Com prazer! Aproveite o resto do museu.", True, err
            return "Desculpe, agora não consigo pensar bem na resposta. Pode repetir?", False, err
        ended = any(name == "end_conversation" for name, _ in executed_actions)
        fetch = next((res for name, res in executed_actions if name == "bring_object"), None)
        if fetch is not None and not speech_text:
            speech_text = ("Claro! Vou à mesa buscar e volto logo." if fetch.get("status") == "going"
                           else f"Desculpe, agora não posso: {fetch.get('error')}.")
        return speech_text or ("Até logo, aproveite o museu!" if ended else "Perdão?"), ended, None

    def _converse(self, system_instruction, user_text, conversation_history, tools):
        """Bucle de function calling con la imagen de la cámara. Devuelve (texto, acciones, error)."""
        headers = {"Content-Type": "application/json"}

        if not self.gcp_project_id:
            return "", [], "GCP_PROJECT_ID not set in .env"
        token = self._get_vertex_token()
        if not token:
            return "", [], "VERTEX_TOKEN_NOT_FOUND (Run: gcloud auth application-default login)"
        url = self._vertex_url()
        headers["Authorization"] = f"Bearer {token}"
        headers["x-goog-user-project"] = self.gcp_project_id

        contents = []
        if conversation_history:
            for item in conversation_history[-10:]:
                role = "user" if item.get("sender") == "user" else "model"
                contents.append({
                    "role": role,
                    "parts": [{"text": item.get("text", "")}]
                })

        user_parts = [{"text": user_text}]
        frame = self._front_frame()
        if frame:
            user_parts.insert(0, {"inlineData": {"mimeType": "image/jpeg",
                                                 "data": base64.b64encode(frame).decode("ascii")}})
        contents.append({
            "role": "user",
            "parts": user_parts
        })

        payload = {
            "contents": contents,
            "systemInstruction": {"parts": [{"text": system_instruction}]},
            "tools": tools,
            "generationConfig": {
                "thinkingConfig": {
                    "thinkingLevel": self.thinking_level
                }
            }
        }

        try:
            speech_text = ""
            executed_actions = []

            # Bucle de function calling: el resultado de cada herramienta vuelve al modelo para que
            # pueda responder con él (p. ej. decir la posición o qué hay en esa zona)
            for _ in range(MAX_TOOL_ROUNDS):
                req = urllib.request.Request(
                    url,
                    data=json.dumps(payload).encode("utf-8"),
                    headers=headers
                )
                # un reintento si Vertex no responde (visto: timeouts sueltos de 20 s con el bridge en marcha)
                for attempt in range(2):
                    try:
                        with urllib.request.urlopen(req, timeout=20) as resp:
                            data = json.loads(resp.read().decode("utf-8"))
                        break
                    except (TimeoutError, urllib.error.URLError) as e:
                        if isinstance(e, urllib.error.HTTPError) or attempt == 1:
                            raise

                candidates = data.get("candidates", [])
                if not candidates:
                    return "", executed_actions, "NO_CANDIDATE"

                content = candidates[0].get("content", {})
                parts = content.get("parts", [])

                speech_text = ""
                responses = []
                for part in parts:
                    if "functionCall" in part:
                        fc = part["functionCall"]
                        fn_name = fc.get("name")
                        res = self._execute_tool(fn_name, fc.get("args", {}))
                        executed_actions.append((fn_name, res))
                        responses.append({"functionResponse": {"name": fn_name, "response": res}})
                    if "text" in part and not part.get("thought"):  # el razonamiento no se dice
                        speech_text += part["text"].strip() + " "

                if not responses:
                    break
                # Si se movió, esperar a que termine y mandar la imagen nueva de la cámara
                moved = [res for name, res in executed_actions[-len(responses):]
                         if name in ("move_robot", "move_head")]
                if moved:
                    time.sleep(max(res.get("duration", 0.0) for res in moved) + SETTLE_TIME)
                    frame = self._front_frame()
                    if frame:
                        # Respuesta multimodal de Gemini 3: la imagen dentro del functionResponse
                        # (como parte suelta el modelo se confunde y suelta texto basura)
                        responses[-1]["functionResponse"]["parts"] = [{"inlineData": {
                            "mimeType": "image/jpeg",
                            "data": base64.b64encode(frame).decode("ascii")}}]
                # Las partes del modelo van tal cual: Gemini 3 exige devolver sus thoughtSignature
                contents.append({"role": "model", "parts": parts})
                contents.append({"role": "user", "parts": responses})

            return speech_text.strip(), executed_actions, None

        except urllib.error.HTTPError as e:
            err_msg = e.read().decode("utf-8")
            self.last_error = f"HTTP {e.code}: {err_msg[:200]}"
            return "", [], self.last_error
        except Exception as e:
            self.last_error = str(e)
            return "", [], self.last_error
