"""Cliente mínimo de Gemini por Vertex AI (igual que el agente de la app: ADC de gcloud, locations/global).

Config: variables de entorno o el .env de la raíz del proyecto (GCP_PROJECT_ID, GEMINI_MODEL, GCP_LOCATION).
Nunca se imprime ni se guarda el contenido del .env.
"""
import json
import os
import shutil
import subprocess
import time

import requests

_ENV_FILES = [os.path.join(os.path.dirname(__file__), "..", "..", ".env"),
              os.path.expanduser("~/Robotica/2026-IA368II-Proyecto-Robotica/.env")]


def _env() -> dict:
    v = {}
    for p in _ENV_FILES:
        if os.path.exists(p):
            with open(p, encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if line and not line.startswith("#") and "=" in line:
                        k, val = line.split("=", 1)
                        if val.strip("\"' "):
                            v.setdefault(k.strip(), val.strip("\"' "))
    v.update({k: os.environ[k] for k in ("GCP_PROJECT_ID", "GEMINI_MODEL", "GCP_LOCATION") if k in os.environ})
    return v


class Gemini:
    def __init__(self):
        e = _env()
        self.project = e.get("GCP_PROJECT_ID")
        self.model = e.get("GEMINI_MODEL", "gemini-3.5-flash")
        self.location = e.get("GCP_LOCATION", "global")
        self._tok, self._exp = None, 0.0

    @property
    def configured(self) -> bool:
        return bool(self.project)

    def _token(self):
        if self._tok and time.time() < self._exp:
            return self._tok
        g = shutil.which("gcloud") or os.path.expanduser("~/google-cloud-sdk/bin/gcloud")
        p = subprocess.run([g, "auth", "application-default", "print-access-token"], capture_output=True, text=True,
                           timeout=10)
        if p.returncode != 0 or len(p.stdout.strip()) < 20:
            raise RuntimeError("sem credenciais do gcloud (application-default login)")
        self._tok, self._exp = p.stdout.strip(), time.time() + 1800
        return self._tok

    def json(self, system: str, user: str, timeout=60) -> dict:
        """Una llamada que debe devolver JSON. Lanza excepción si falla (el llamador decide el respaldo)."""
        host = "aiplatform.googleapis.com" if self.location == "global" else f"{self.location}-aiplatform.googleapis.com"
        url = (f"https://{host}/v1/projects/{self.project}/locations/{self.location}/publishers/google/models/"
               f"{self.model}:generateContent")
        body = {"systemInstruction": {"parts": [{"text": system}]},
                "contents": [{"role": "user", "parts": [{"text": user}]}],
                "generationConfig": {"responseMimeType": "application/json", "thinkingConfig": {"thinkingLevel": "LOW"}}}
        r = requests.post(url, json=body, timeout=timeout, headers={
            "Authorization": f"Bearer {self._token()}", "x-goog-user-project": self.project})
        r.raise_for_status()
        parts = r.json()["candidates"][0]["content"]["parts"]
        text = "".join(p.get("text", "") for p in parts if not p.get("thought"))
        return json.loads(text)
