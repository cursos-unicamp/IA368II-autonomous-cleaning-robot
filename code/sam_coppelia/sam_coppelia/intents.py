"""Órdenes en la charla con SAM (reglas, sin IA): limpiar una zona, traer un objeto, tirarlo a la basura, parar.
Entiende portugués (2026-12-02: el profesor de la UNICAMP prueba a SAM en portugués) y también español; los
textos `said` que SAM repite en su respuesta están en portugués.

    parse("limpe a cozinha")                    -> {"kind": "clean", "zone": "comedor", "said": "a cozinha"}
    parse("me traz a banana da cozinha?")       -> {"kind": "fetch", "object": "banana", "place": "mesa_cocina"}

    parse("ve y limpia la cocina")              -> {"kind": "clean", "zone": "comedor", "said": "la cocina"}
    parse("limpia aquí en la sala")             -> {"kind": "clean", "zone": "sala", ...}
    parse("limpia aquí")                        -> {"kind": "clean", "zone": "aqui", ...}   (la resuelve quien llama)
    parse("¿me traes la banana de la cocina?")  -> {"kind": "fetch", "object": "banana", "place": "mesa_cocina"}
    parse("tira la botella a la basura")        -> {"kind": "bin", "object": "botella_delgada", "place": None}
    parse("deja de limpiar")                    -> {"kind": "stop"}
    parse("¿cómo estás?")                       -> None   (charla: la responde Gemini)

Se usa ANTES de Gemini (tools/sam_bridge.py): una orden clara se ejecuta igual aunque Gemini no responda o
elija otra herramienta; lo demás es charla. Las zonas son las de config/dirt.yaml (sala, comedor, pasillo,
dormitorio); "la cocina" no es una zona aparte: la cocina y el comedor son un mismo ambiente y la zona de
limpieza que la cubre es `comedor`. Los objetos y lugares de recogida son los del agarre aprendido de Ervin
(sam_manipulacion/tools/sam_skills.py: MODELS).
"""
import re
import unicodedata


def norm(text):
    t = unicodedata.normalize("NFD", str(text).lower())
    t = "".join(c for c in t if unicodedata.category(c) != "Mn")
    return " " + re.sub(r"[^a-z0-9ñ]+", " ", t).strip() + " "


def _has(t, words):
    return any(f" {w} " in t for w in words)


# --- limpieza ---------------------------------------------------------------------------------------
CLEAN_VERBS = ("limpia", "limpiar", "limpies", "limpiame", "limpialo", "limpiala", "limpien", "limpiaras",
               "barre", "barrer", "barras", "aspira", "aspirar", "aspires", "asea", "asear", "trapea", "trapear",
               "pasa la escoba", "pasa la aspiradora", "haz la limpieza", "hagas la limpieza",
               # português
               "limpe", "limpa", "limpar", "limpem", "varre", "varra", "varrer", "aspire", "aspirar",
               "passa a vassoura", "passe a vassoura", "passa o aspirador", "passe o aspirador", "faca a limpeza",
               "faz a limpeza", "faxina", "faxinar")
NEGATIONS = (" no limpies", " no limpiar", " no barras", " no aspires", " no hace falta limpiar",
             " nao limpe", " nao limpa", " nao precisa limpar", " nao varra")
STOP_PHRASES = ("deja de limpiar", "para de limpiar", "deten la limpieza", "detente", "para la limpieza",
                "ya no limpies", "cancela la limpieza", "termina de limpiar",
                "pare de limpar", "para de limpar", "pare a limpeza", "para a limpeza", "chega de limpar",
                "cancela a limpeza", "cancele a limpeza", "nao limpa mais", "pare")
# zona de limpieza (clave de dirt.yaml) -> palabras con que la nombra la gente
ZONE_WORDS = {
    "sala": ("sala", "sala de estar", "living", "salon", "estar", "sofa", "sofas", "sillon", "sillones", "tele",
             "television", "televisao", "tv", "poltrona", "poltronas"),
    "comedor": ("comedor", "cocina", "mesa del comedor", "mesa de la cocina", "barra", "meson", "fregadero",
                "cozinha", "sala de jantar", "mesa de jantar", "mesa da cozinha", "balcao", "pia"),
    "pasillo": ("pasillo", "corredor", "hall", "pasadizo", "entrada"),
    "dormitorio": ("dormitorio", "cuarto", "habitacion", "pieza", "recamara", "alcoba", "cama", "quarto"),
}
ZONE_SAID = {"sala": "a sala", "comedor": "a sala de jantar", "pasillo": "o corredor", "dormitorio": "o quarto"}
HERE_WORDS = ("aqui", "aca", "este lugar", "esta zona", "esta parte", "donde estoy", "donde estamos", "por aqui",
              "por aca", "este cuarto", "esta habitacion",
              "aqui mesmo", "este lugar", "esta area", "onde estou", "onde estamos", "por aqui", "este quarto", "ca")
ALL_WORDS = ("toda la casa", "todo", "todas", "la casa", "todos los cuartos", "todas las zonas",
             "a casa toda", "a casa inteira", "casa inteira", "toda a casa", "tudo", "a casa", "todos os comodos")

# --- traer / tirar --------------------------------------------------------------------------------
FETCH_VERBS = ("trae", "traes", "traer", "traeme", "traerme", "traigas", "traigame", "traemela", "traemelo",
               "dame", "damela", "damelo", "alcanza", "alcanzame", "alcanzas", "pasame", "pasas", "busca",
               "buscame", "recoge", "recogeme", "coge", "cogeme", "agarra", "agarrame", "quiero", "quisiera",
               "necesito", "podrias traer", "puedes traer", "llevame", "acercame", "invitas", "regalas",
               # português
               "traga", "traz", "trazer", "traze", "tragame", "me traga", "me traz", "me da", "me de", "pega",
               "pegue", "pegar", "busque", "buscar", "quero", "queria", "preciso", "pode trazer", "consegue trazer",
               "leva", "leve", "alcanca", "alcance")
BIN_VERBS = ("tira", "tirar", "tirala", "tiralo", "bota", "botar", "botala", "botalo", "desecha", "desechar",
             "echa", "echala", "echalo", "deshazte",
             "jogue", "joga", "jogar", "descarte", "descarta", "descartar", "coloque no lixo", "ponha no lixo")
BIN_WORDS = ("basura", "basurero", "tacho", "papelera", "cubo", "contenedor", "caneca", "zafacon",
             "lixo", "lixeira", "cesto de lixo", "lata de lixo")
# objeto (nombre en la escena) -> palabras
OBJECT_WORDS = {
    "banana": ("banana", "bananas", "platano", "platanos", "guineo", "cambur", "fruta"),
    "botella_delgada": ("botella", "botellita", "botellas", "agua", "botella de agua",
                        "garrafa", "garrafinha", "garrafas", "garrafa de agua"),
}
OBJECT_SAID = {"banana": "a banana", "botella_delgada": "a garrafa"}
# lugar de recogida (build_house_manip.PLACES) -> palabras
PLACE_WORDS = {
    "mesa_cocina": ("cocina", "comedor", "mesa", "mesa del comedor", "mesa de la cocina",
                    "cozinha", "sala de jantar", "mesa de jantar", "mesa da cozinha"),
    "sofa": ("sofa", "sala", "sillon", "living", "sala de estar", "poltrona"),
}
PLACE_SAID = {"mesa_cocina": "a mesa da sala de jantar", "sofa": "o sofá da sala"}
# "limpia la mesa" / "limpia el sofá" = despejar el mueble: todo lo que hay encima, al basurero de ese cuarto
# (2026-12-01, pedido para la presentación). "limpia la sala/cocina/comedor" sigue siendo limpiar el piso.
SURFACE_WORDS = {
    "mesa_cocina": ("la mesa", "esta mesa", "mesa del comedor", "mesa de la cocina", "mesa de comer", "mesa",
                    "a mesa", "mesa de jantar", "mesa da cozinha"),
    "sofa": ("sofa", "sofas", "sillon", "el sillon", "poltrona"),
}
SURFACE_BIN = {"mesa_cocina": "cocina", "sofa": "sala"}
RESTOCK_WORDS = ("repon", "reponer", "reponlos", "reponlas", "vuelve a poner", "pon de nuevo", "pon otra vez",
                 "reinicia los objetos", "devuelve los objetos",
                 "recoloque", "recoloca", "recolocar", "reponha", "repor", "coloque de novo", "ponha de novo",
                 "devolva os objetos")


def _zone(t):
    """La zona nombrada más larga gana ("mesa de la cocina" antes que "mesa")."""
    best, blen = None, 0
    for key, words in ZONE_WORDS.items():
        for w in words:
            if f" {w} " in t and len(w) > blen:
                best, blen = key, len(w)
    return best


def _first(t, table):
    """Clave de `table` cuya palabra aparece primero en el texto (y la más larga en empate)."""
    best, pos = None, None
    for key, words in table.items():
        for w in words:
            i = t.find(f" {w} ")
            if i >= 0 and (pos is None or i < pos or (i == pos and len(w) > len(best[1]))):
                best, pos = (key, w), i
    return best[0] if best else None


def place_of(text, places=None):
    """Lugar de recogida nombrado en el texto (o None). `places` limita a los que existen."""
    t = norm(text)
    # "de la cocina", "del sofá", "en la sala": se mira lo que viene detrás del objeto, pero cualquier mención vale
    key = _first(t, {k: v for k, v in PLACE_WORDS.items() if places is None or k in places})
    return key


def object_of(text):
    return _first(norm(text), OBJECT_WORDS)


def parse(text, zones=None):
    """Orden en el texto, o None si es charla. `zones`: claves de limpieza disponibles (None = las de siempre)."""
    t = norm(text)
    if not t.strip():
        return None
    if _has(t, STOP_PHRASES):
        return {"kind": "stop"}
    if _has(t, RESTOCK_WORDS):
        return {"kind": "restock"}
    if _has(t, CLEAN_VERBS) and not any(n in t for n in NEGATIONS) and not object_of(t):
        surface = _first(t, SURFACE_WORDS)
        if surface is not None:
            return {"kind": "clear", "place": surface, "bin": SURFACE_BIN[surface], "said": PLACE_SAID[surface]}
    obj = object_of(t)
    if obj and _has(t, BIN_VERBS) and _has(t, BIN_WORDS):
        return {"kind": "bin", "object": obj, "place": place_of(t), "said": OBJECT_SAID[obj]}
    if obj and _has(t, FETCH_VERBS):
        place = place_of(t)
        return {"kind": "fetch", "object": obj, "place": place, "said": OBJECT_SAID[obj],
                "place_said": PLACE_SAID.get(place)}
    if _has(t, CLEAN_VERBS) and not any(n in t for n in NEGATIONS):
        zone = _zone(t)
        if zone is not None and (zones is None or zone in zones):
            said = ("a cozinha e a sala de jantar" if (" cocina " in t or " cozinha " in t) and zone == "comedor"
                    else ZONE_SAID.get(zone, zone))
            return {"kind": "clean", "zone": zone, "said": said}
        if zone is not None:
            return {"kind": "clean", "zone": None, "said": zone, "error": f"não sei limpar {zone}"}
        if _has(t, HERE_WORDS):
            return {"kind": "clean", "zone": "aqui", "said": "aqui"}
        if _has(t, ALL_WORDS) or t.strip() in ("limpia", "limpiar", "a limpiar", "limpe", "limpar", "limpa"):
            return {"kind": "clean", "zone": "todo", "said": "a casa toda"}
        return {"kind": "clean", "zone": "aqui", "said": "aqui"}
    return None


def zone_at(x, y, zone_rects):
    """Zona de limpieza que contiene (x, y) o, si ninguna, la más cercana. zone_rects: {clave: [x0, x1, y0, y1]}."""
    best, bd = None, None
    for key, (x0, x1, y0, y1) in zone_rects.items():
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        d = (dx * dx + dy * dy) ** 0.5
        if bd is None or d < bd:
            best, bd = key, d
    return best
