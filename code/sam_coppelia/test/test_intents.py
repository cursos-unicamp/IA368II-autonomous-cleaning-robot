from sam_coppelia.intents import parse, zone_at

ZONES = ["sala", "comedor", "pasillo", "dormitorio"]


def k(text):
    r = parse(text, ZONES)
    return None if r is None else {kk: r.get(kk) for kk in ("kind", "zone", "object", "place") if r.get(kk) is not None}


def test_clean():
    assert k("ve y limpia la cocina") == {"kind": "clean", "zone": "comedor"}
    assert k("Limpia aquí en la sala, por favor") == {"kind": "clean", "zone": "sala"}
    assert k("limpia aquí") == {"kind": "clean", "zone": "aqui"}
    assert k("¿puedes limpiar el dormitorio?") == {"kind": "clean", "zone": "dormitorio"}
    assert k("limpia toda la casa") == {"kind": "clean", "zone": "todo"}
    assert k("pasa la aspiradora por el pasillo") == {"kind": "clean", "zone": "pasillo"}
    assert k("no limpies la sala") is None
    assert k("deja de limpiar") == {"kind": "stop"}


def test_fetch():
    assert k("¿me traes la banana de la cocina?") == {"kind": "fetch", "object": "banana", "place": "mesa_cocina"}
    assert k("tráeme el plátano del sofá") == {"kind": "fetch", "object": "banana", "place": "sofa"}
    assert k("dame la botella") == {"kind": "fetch", "object": "botella_delgada"}
    assert k("quiero una botella de agua de la mesa") == {"kind": "fetch", "object": "botella_delgada",
                                                          "place": "mesa_cocina"}
    assert k("tira la botella a la basura") == {"kind": "bin", "object": "botella_delgada"}


def test_chat():
    assert k("hola, ¿cómo estás?") is None
    assert k("¿qué hay en la cocina?") is None
    assert k("") is None


def test_zone_at():
    rects = {"sala": [0.2, 4.3, -3.3, -0.25], "comedor": [0.2, 4.3, 0.15, 2.8]}
    assert zone_at(1.0, -1.0, rects) == "sala"
    assert zone_at(1.0, 3.3, rects) == "comedor"      # barra de la cocina: fuera de los rectángulos


def test_portugues():
    assert k("limpe a cozinha") == {"kind": "clean", "zone": "comedor"}
    assert k("SAM, limpe aqui na sala, por favor") == {"kind": "clean", "zone": "sala"}
    assert k("pode limpar o quarto?") == {"kind": "clean", "zone": "dormitorio"}
    assert k("limpe a casa toda") == {"kind": "clean", "zone": "todo"}
    assert k("pare de limpar") == {"kind": "stop"}
    assert k("não limpe a sala") is None
    assert k("me traz a banana da cozinha?") == {"kind": "fetch", "object": "banana", "place": "mesa_cocina"}
    assert k("me traga a garrafa") == {"kind": "fetch", "object": "botella_delgada"}
    assert k("jogue a garrafa no lixo") == {"kind": "bin", "object": "botella_delgada"}
    assert k("limpe a mesa") == {"kind": "clear", "place": "mesa_cocina"}
    assert k("limpe o sofá") == {"kind": "clear", "place": "sofa"}
    assert k("olá, tudo bem?") is None
    assert k("o que tem na cozinha?") is None
