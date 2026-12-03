"""Agente monitor (2.º agente): revisa cada petición DESPUÉS de ejecutarla, fuera del camino crítico.

Veredicto objetivo primero: una rama en "prueba" se aprueba sólo si la ejecución terminó en SUCCESS
(`approve_after` veces). Con `use_llm`, Gemini lee la traza y da su opinión y una explicación, pero no puede aprobar
lo que falló (no se califica a sí mismo: decide el resultado de la ejecución).
Una rama que falla `reject_after` veces sin haber funcionado nunca se rechaza (se borra de la biblioteca).
"""
import json

SYSTEM = """Você é o monitor de um robô de serviço. Recebe o rastro de execução de uma árvore de comportamento
(nó, estado final, novas tentativas). Responda SÓ JSON {"aprobar": true|false, "explicacion": "<uma ou duas frases em
português do Brasil: o que aconteceu e, se houve falhas, a causa provável>"}."""


class Monitor:
    def __init__(self, approve_after=1, reject_after=2, llm=None, use_llm=False):
        self.approve_after, self.reject_after = approve_after, reject_after
        self.llm, self.use_llm = llm, use_llm

    def review(self, branch: dict, ok: bool, trace: list[dict], log) -> str | None:
        """→ nuevo estado de la rama ("aprobada" | "rechazada") o None si sigue igual."""
        if not branch:
            return None
        retries = [t for t in trace if t.get("retries")]
        if retries:
            log("Monitor: houve novas tentativas em " + ", ".join(f"{t['label']} ({t['retries']})" for t in retries), "bad")
        opinion = None
        if self.use_llm and self.llm and self.llm.configured:
            try:
                opinion = self.llm.json(SYSTEM, json.dumps({"rama": branch["label"], "exito": ok, "traza": trace},
                                                           ensure_ascii=False), timeout=30)
                log("Monitor (Gemini): " + str(opinion.get("explicacion", "")), "llm")
            except Exception as e:
                log(f"Monitor: o Gemini não respondeu ({type(e).__name__}); só veredito objetivo", "bad")
        if branch["state"] != "prueba":
            log(f"Monitor: ramo {branch['label']} já aprovado; resultado {'SUCCESS' if ok else 'FAILURE'} registrado",
                "ok" if ok else "bad")
            return None
        if ok and branch["ok"] >= self.approve_after and (opinion is None or opinion.get("aprobar", True)):
            log(f"Monitor: {branch['label']} terminou em SUCCESS → aprovado e salvo na biblioteca", "ok")
            return "aprobada"
        if not ok and branch["ok"] == 0 and branch["fail"] >= self.reject_after:
            log(f"Monitor: {branch['label']} falhou {branch['fail']} vezes sem nunca funcionar → rejeitado", "bad")
            return "rechazada"
        log(f"Monitor: {branch['label']} continua em teste ({branch['ok']} sucessos, {branch['fail']} falhas)", "bad")
        return None
