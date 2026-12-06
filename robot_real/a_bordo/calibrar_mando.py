#!/usr/bin/env python3
"""Calibracion guiada del mando: detecta que eje y que signo corresponde a cada orden.

Se corre en una terminal con la que se vea en vivo (por ejemplo  ssh -t pituca ...):
    python calibrar_mando.py
Guarda el resultado en config_pi.json, seccion "mando". No toca los servos.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
from mando import Mando  # noqa: E402

CONFIG = AQUI / "config_pi.json"
EJES = ("ABS_X", "ABS_Y", "ABS_RX", "ABS_RY")
PASOS = [
    ("adelante", "Empuja el stick IZQUIERDO hacia ARRIBA (adelante) y mantenlo"),
    ("izquierda", "Empuja el stick IZQUIERDO hacia la IZQUIERDA y mantenlo"),
    ("giro", "Empuja el stick DERECHO hacia la IZQUIERDA y mantenlo"),
]
BOTONES = ["X", "O", "triangulo", "R1", "arriba", "abajo", "PS"]


def esperar_eje(m: Mando) -> tuple[str, int]:
    """Espera a que un eje pase de 0.7 y siga ahi 0.3 s. Devuelve (eje, signo)."""
    candidato, desde = None, 0.0
    while True:
        vals = {n: m.eje(getattr(m.ec, n)) for n in EJES}
        n, v = max(vals.items(), key=lambda kv: abs(kv[1]))
        if abs(v) > 0.7:
            c = (n, 1 if v > 0 else -1)
            if c != candidato:
                candidato, desde = c, time.monotonic()
            elif time.monotonic() - desde > 0.3:
                return candidato
        else:
            candidato = None
        time.sleep(0.01)


def esperar_suelta(m: Mando) -> None:
    while any(abs(m.eje(getattr(m.ec, n))) > 0.2 for n in EJES):
        time.sleep(0.01)


def main() -> int:
    m = Mando()
    print(f"Mando: {m.nombre}\nNo toques nada hasta que se te pida.\n")
    time.sleep(1.0)
    resultado = {}
    for clave, texto in PASOS:
        print(f"-> {texto}...", end=" ", flush=True)
        eje, signo = esperar_eje(m)
        resultado[clave] = {"eje": eje, "signo": signo}
        print(f"OK ({eje}, {'+' if signo > 0 else '-'}). Suelta.")
        esperar_suelta(m)
        time.sleep(0.3)
    usados = [r["eje"] for r in resultado.values()]
    if len(set(usados)) != 3:
        print(f"\nERROR: dos ordenes usan el mismo eje {usados}. Repite la calibracion.")
        return 1

    print("\nAhora los botones, uno a uno:")
    m.pulsados()
    for b in BOTONES:
        nombre = {"arriba": "cruceta ARRIBA", "abajo": "cruceta ABAJO"}.get(b, b)
        print(f"-> Pulsa {nombre}...", end=" ", flush=True)
        fin = time.monotonic() + 20
        while time.monotonic() < fin:
            p = m.pulsados()
            if b in p:
                print("OK")
                break
            if p:
                print(f"(eso fue {', '.join(map(str, p))}, no {nombre})", end=" ", flush=True)
            time.sleep(0.01)
        else:
            print("no llego en 20 s")

    cfg = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg["mando"] = resultado
    CONFIG.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\nGuardado en {CONFIG.name}: {json.dumps(resultado)}")
    m.cerrar()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
