"""Sólo para el simulador: convierte una frase en (intención, argumento) como lo haría el orquestador.

En el robot esto NO se usa: el orquestador (Gemini + reglas de intents.py) ya decide la tool y el sistema de
árboles recibe esa decisión. Aquí sirve para escribir peticiones en el panel sin levantar el orquestador.
"""
import re


PLACES = {"quarto": "dormitorio", "cozinha": "cocina", "banheiro": "bano", "sala de jantar": "comedor"}


def parse(text: str):
    """Frases en español o en portugués."""
    s = text.lower()
    m = re.search(r"sala de jantar|dormitorio|habitaci[oó]n|cuarto|quarto|cozinha|cocina|banheiro|sala|comedor|ba[ñn]o|"
                  r"entrada|recibidor", s)
    place = PLACES.get(m.group(0), m.group(0)) if m else None
    if re.search(r"carg|carreg|enchuf|tomada|\bbase\b", s):
        return "charge", "base"
    if re.search(r"tr[aá]e|traga|traz|dame|me d[aê]|alc[aá]nza|ll[eé]vame|leve", s):
        o = re.search(r"botella|garrafa|banana|manzana|ma[çc][ãa]|lata|vaso|copo", s)
        return "bring_object", o.group(0) if o else "objeto"
    if re.search(r"sof[aá]", s):
        return "clear_surface", "sofa"
    if "cama" in s:
        return "clear_surface", "cama"
    if "mesa" in s:
        return "clear_surface", "mesa_cocina"
    if re.search(r"casa|barre|aspira|piso|varr|ch[aã]o", s):
        return "clean_area", "casa"
    if re.search(r"limp", s) and place:
        return "clean_area", place
    if place:
        return "go_to_place", place
    return None
