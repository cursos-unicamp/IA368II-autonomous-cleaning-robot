"""Planificador de ramas: sólo se llama cuando la intención NO está en la biblioteca.

Modos: "llm" (Gemini propone la rama con las primitivas de SAM; si el validador la rechaza se le devuelven los
errores, hasta `max_rounds` veces) o "plantillas" (sin LLM: las ramas de catalog.TEMPLATES, para demos sin red).
Con "llm", si Gemini no responde se usa la plantilla y se avisa.
"""
import json

from .catalog import FIXED, INTENTS, PRIMITIVES, TEMPLATES
from .trees import validate

SYSTEM = """Você é o planejador de árvores de comportamento do robô de serviço SAM (base diferencial, dois braços
com mãos, cabeça com câmera RGB-D) em uma casa. Recebe UMA tarefa (intenção + parâmetro) e devolve a subárvore
que a cumpre, usando SÓ as primitivas do catálogo. Não invente primitivas nem parâmetros.

Formato de nó (JSON):
  controle: {"tipo": "secuencia"|"fallback"|"reintentar"|"por_cada_objeto", "hijos": [...]}  ("reintentar": 1 filho e "intentos": 1..5)
  folha:    {"tipo": "accion"|"condicion", "primitiva": "<nome>", "args": ["..."]}
Em args use "{<parâmetro>}" para o argumento da tarefa, "{obj}" para o objeto da volta dentro de
"por_cada_objeto", ou um literal (p. ex. "lixeira", "pessoa", "predock").
Respeite as pré-condições: cada primitiva precisa que um passo anterior tenha deixado seus fatos `pre`.
Árvore curta (máx. 40 nós, 6 níveis). Use "reintentar" em passos que podem falhar (pegar) e "fallback" para
alternativas. Responda SÓ {"root": <nó secuencia ou fallback>, "razon": "<uma frase>"}."""


def _catalog_text():
    return "\n".join(f"- {n} ({s['tipo']}) args={s['params']} pre={s['pre']} post={s['post']}: {s['desc']}"
                     for n, s in PRIMITIVES.items())


class Planner:
    def __init__(self, mode: str, llm=None, max_rounds: int = 3):
        self.mode = mode if mode in ("llm", "plantillas") else "plantillas"
        self.llm = llm
        self.max_rounds = max_rounds

    @property
    def name(self):
        return "Gemini" if self.mode == "llm" and self.llm and self.llm.configured else "modelo"

    def plan(self, intent: str, log) -> tuple[dict | None, int, str]:
        """→ (raíz o None, nº de llamadas al planificador, fuente). `log(msg, color)` informa al panel."""
        meta = INTENTS.get(intent)
        if not meta:
            log(f"A intenção '{intent}' não é uma tool conhecida do orquestrador", "bad")
            return None, 0, "-"
        if intent in FIXED:
            log(f"Ramo fixo de '{intent}' (não se planeja)", "llm")
            return TEMPLATES[intent], 0, "fija"
        if self.name == "Gemini":
            examples = {k: v for k, v in TEMPLATES.items() if k != intent}     # no le damos la respuesta
            user = (f"Tarefa: {intent} — {meta['doc']}. Parâmetro: {meta['param']} (use-o como "
                    f"\"{{{meta['param']}}}\").\n\nCatálogo de primitivas:\n{_catalog_text()}\n\n"
                    f"Exemplos de ramos de OUTRAS tarefas:\n{json.dumps(examples, ensure_ascii=False)}")
            calls = 0
            for rnd in range(1, self.max_rounds + 1):
                calls += 1
                try:
                    out = self.llm.json(SYSTEM, user)
                except Exception as e:                                         # sin red, cuota, etc.
                    log(f"O Gemini não respondeu ({type(e).__name__}): uso o modelo", "bad")
                    break
                root = out.get("root") if isinstance(out, dict) else None
                errs = validate(root, meta["param"])
                if not errs:
                    log(f"O Gemini propôs o ramo (rodada {rnd}): {out.get('razon', '')}", "llm")
                    return root, calls, "llm"
                log(f"O validador rejeitou a proposta {rnd}: {errs[0]}" + (f" (+{len(errs) - 1})" if len(errs) > 1 else ""),
                    "bad")
                user += f"\n\nSua proposta anterior tinha estes erros, corrija-os:\n- " + "\n- ".join(errs[:8])
            else:
                log(f"O Gemini não deu um ramo válido em {self.max_rounds} rodadas: uso o modelo", "bad")
            root = TEMPLATES.get(intent)
            return (root, calls, "plantilla") if root else (None, calls, "-")
        root = TEMPLATES.get(intent)
        if root:
            log(f"Planejador (modelo, sem LLM) monta o ramo de '{intent}'", "llm")
        return root, 1, "plantilla"
