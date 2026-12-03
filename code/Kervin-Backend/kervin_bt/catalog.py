"""Qué sabe hacer SAM (primitivas) y qué le pide el orquestador (intenciones = sus tools).

Un árbol (rama de la biblioteca) se escribe con nodos en este formato, el mismo que se le pide al LLM:

    {"tipo": "secuencia" | "fallback" | "reintentar" | "por_cada_objeto", "hijos": [...], "intentos": 3}
    {"tipo": "accion" | "condicion", "primitiva": "Pegar", "args": ["{obj}"]}

En `args`, "{<param>}" es el argumento de la petición (p. ej. "{lugar}") y "{obj}" el objeto de la vuelta actual
dentro de `por_cada_objeto`. Cualquier otro texto es literal ("lixeira", "pessoa", "predock").
"""

# Nombres visibles en português (o painel e o XML do Groot2 os mostram). O esquema JSON (tipo/hijos/…) é código.
# nombre: tipo, parámetros, precondiciones, postcondiciones (hechos simbólicos), descripción
PRIMITIVES = {
    "IrPara":            dict(tipo="accion", params=["destino"], pre=[], post=["no_destino"],
                              desc="Nav2 até um lugar com nome, um móvel, uma lixeira, a base ou uma pessoa"),
    "BuscarPose":        dict(tipo="accion", params=["lugar"], pre=[], post=["pose_conhecida"],
                              desc="Busca a pose com nome do lugar (places.yaml)"),
    "OlharSuperficie":   dict(tipo="accion", params=["lugar"], pre=["no_destino"], post=["objetos_localizados"],
                              desc="Cabeça + detector RGB-D: quais objetos há em cima do móvel"),
    "Buscar":            dict(tipo="accion", params=["objeto"], pre=[], post=["objetos_localizados"],
                              desc="Descobre onde está um objeto na casa"),
    "Aproximar":         dict(tipo="accion", params=["objeto"], pre=["objetos_localizados"], post=["ao_alcance"],
                              desc="Aproximação fina até a pose de pegada (fine_approach)"),
    "Pegar":             dict(tipo="accion", params=["objeto"], pre=["objetos_localizados"], post=["segurando"],
                              desc="MoveIt planeja o braço e sam_skills (Ervin) pega"),
    "Soltar":            dict(tipo="accion", params=["objeto"], pre=["segurando"], post=["solto"],
                              desc="Abre a mão sobre a boca da lixeira"),
    "Entregar":          dict(tipo="accion", params=["objeto"], pre=["segurando"], post=["entregue"],
                              desc="Oferece o objeto e espera a pessoa pegá-lo"),
    "DividirEmFaixas":   dict(tipo="accion", params=["zona"], pre=[], post=["faixas"],
                              desc="Divide a zona em faixas de varredura (zigue-zague)"),
    "PercorrerFaixas":   dict(tipo="accion", params=[], pre=["faixas"], post=["zona_limpa"],
                              desc="Percorre as faixas com o Nav2 (navigate_through_poses)"),
    "IrCarregar":        dict(tipo="accion", params=[], pre=[], post=["carregando"],
                              desc="Interrompe e vai para a base de carga (autodock)"),
    "BuscarFeixeIR":     dict(tipo="accion", params=[], pre=["no_destino"], post=["feixe_detectado"],
                              desc="Gira até captar o feixe infravermelho da base"),
    "Acoplar":           dict(tipo="accion", params=[], pre=["feixe_detectado"], post=["acoplado"],
                              desc="Entra guiado pelo feixe até tocar os contatos"),
    "MoverBase":         dict(tipo="accion", params=["modo"], pre=[], post=[],
                              desc="Velocidade direta nas rodas (/sam/cmd_vel), sem Nav2"),
    "Falar":             dict(tipo="accion", params=["texto"], pre=[], post=[], desc="Diz algo por /pepper/say"),
    "SuperficieVazia":   dict(tipo="condicion", params=["lugar"], pre=[], post=[], desc="Não sobrou nada em cima?"),
    "Chegou":            dict(tipo="condicion", params=[], pre=[], post=[], desc="Está na pose meta?"),
    "BateriaSuficiente": dict(tipo="condicion", params=[], pre=[], post=[], desc="Bateria > 20 %?"),
    "Carregando":        dict(tipo="condicion", params=[], pre=[], post=[], desc="Os contatos dão carga?"),
    "ObjetoNaMao":       dict(tipo="condicion", params=[], pre=[], post=[], desc="Já está segurando?"),
}

# Intenciones = tools del orquestador (Gemini) que ejecutan algo en el robot. El sistema de árboles sólo ve esto.
INTENTS = {
    "clear_surface": dict(label="LimparSuperficie", param="lugar", doc="Joga no lixo tudo o que há em cima"),
    "go_to_place":   dict(label="IrParaLugar", param="lugar", doc="Só se desloca até um lugar com nome"),
    "clean_area":    dict(label="LimparZona", param="zona", doc="Varredura em zigue-zague de uma zona ou da casa"),
    "charge":        dict(label="Carregar", param="base", doc="Vai para a base de carga e se acopla"),
    "bring_object":  dict(label="TrazerObjeto", param="objeto", doc="Busca um objeto e o entrega a quem pediu"),
    "teleop":        dict(label="Teleoperar", param="modo", doc="Movimento manual pelo app (direcional): não se planeja"),
}
FIXED = {"teleop"}          # ramas fijas: nunca se le pide al LLM

# Nombres equivalentes del mismo argumento (español y portugués → la clave que usa el robot)
ALIASES = {
    "mesa": "mesa_cocina", "mesa del comedor": "mesa_cocina", "mesa blanca": "mesa_cocina", "comedor": "mesa_cocina",
    "mesa de jantar": "mesa_cocina", "sala de jantar": "mesa_cocina",
    "sofá": "sofa", "habitación": "dormitorio", "habitacion": "dormitorio", "cuarto": "dormitorio",
    "quarto": "dormitorio", "cozinha": "cocina", "banheiro": "bano",
    "baño": "bano", "toda la casa": "casa", "a casa toda": "casa", "dock": "base",
    "garrafa": "botella", "maçã": "manzana", "maca": "manzana", "copo": "vaso",
}


def A(p, *a):
    return {"tipo": "accion", "primitiva": p, "args": list(a)}


def C(p, *a):
    return {"tipo": "condicion", "primitiva": p, "args": list(a)}


def S(*h):
    return {"tipo": "secuencia", "hijos": list(h)}


def F(*h):
    return {"tipo": "fallback", "hijos": list(h)}


def R(h, n=3):
    return {"tipo": "reintentar", "intentos": n, "hijos": [h]}


def EACH(*h):
    return {"tipo": "por_cada_objeto", "hijos": list(h)}


# Planificador sin LLM (modo "plantillas"): lo mismo que hoy hacen sam_fetch, place_navigator, cleaner y autodock.
TEMPLATES = {
    "clear_surface": S(A("IrPara", "{lugar}"), A("OlharSuperficie", "{lugar}"),
                       EACH(A("Aproximar", "{obj}"), R(A("Pegar", "{obj}")), A("IrPara", "lixeira"), A("Soltar", "{obj}")),
                       C("SuperficieVazia", "{lugar}")),
    "go_to_place":   S(A("BuscarPose", "{lugar}"), A("IrPara", "{lugar}"), C("Chegou")),
    "clean_area":    S(A("DividirEmFaixas", "{zona}"), F(C("BateriaSuficiente"), A("IrCarregar")), A("PercorrerFaixas")),
    "charge":        S(A("IrPara", "predock"), A("BuscarFeixeIR"), A("Acoplar"), C("Carregando")),
    "bring_object":  S(A("Buscar", "{objeto}"), A("IrPara", "{objeto}"), R(A("Pegar", "{objeto}")), A("IrPara", "pessoa"),
                       A("Entregar", "{objeto}")),
    "teleop":        S(A("MoverBase", "{modo}")),
}

# Lo que hay encima de cada superficie (simulador y demo). En vivo lo dice el detector de sam_fetch.
SURFACE_OBJECTS = {"mesa_cocina": ["banana", "botella"], "sofa": ["banana"], "cama": ["botella_cama_1", "botella_cama_2"]}


def normalize_arg(arg: str) -> str:
    a = str(arg or "").strip().lower()
    return ALIASES.get(a, a.replace(" ", "_")) or "-"
