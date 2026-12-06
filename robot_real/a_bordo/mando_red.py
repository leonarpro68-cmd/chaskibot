"""Mando por wifi: el PC lee el DualSense y manda palancas y botones a la Pi por UDP.

Sirve cuando el mando no se puede conectar a la Pi (sin cable de datos ni Bluetooth).

  En la Pi:  python chaskibot.py --mando-red            (escucha en el puerto 5005)
  En el PC:  python mando_red.py pituca.local           (lee el mando y envia a 50 Hz)

Paquete (JSON): {"s": n, "p": [adelante, izquierda, giro], "c": {"X": veces, ...}}
Los botones viajan como contadores de pulsaciones: si se pierde un paquete, la pulsacion
llega igual en el siguiente.

Seguridad si se corta el wifi:
  - 0.3 s sin paquetes: palancas a 0 y un "triangulo" (deja de caminar y vuelve a la pose).
  - 2 s sin paquetes: conectado = False (chaskibot.py apaga si sigue caminando).
Solo acepta paquetes del primer PC que envie (su IP queda fija hasta reiniciar).
"""
from __future__ import annotations

import json
import socket
import threading
import time

PUERTO = 5005
HZ = 50
T_PARAR = 0.3
T_DESCONECTADO = 2.0


class MandoRed:
    """Misma interfaz que mando.Mando, pero alimentado por UDP."""

    def __init__(self, puerto: int = PUERTO):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", puerto))
        self.sock.settimeout(0.2)
        self.nombre = f"mando por wifi (UDP {puerto}, esperando al PC)"
        self.origen = None
        self._lock = threading.Lock()
        self._palancas = (0.0, 0.0, 0.0)
        self._cont: dict[str, int] = {}
        self._visto: dict[str, int] | None = None
        self._t = 0.0
        self._parado = True
        self._cerrar = False
        threading.Thread(target=self._bucle, daemon=True).start()

    def _bucle(self):
        while not self._cerrar:
            try:
                datos, dir_ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.origen is None:
                self.origen = dir_[0]
                print(f"\nMando por wifi: recibiendo de {self.origen}")
            if dir_[0] != self.origen:
                continue
            try:
                m = json.loads(datos)
                pal = tuple(max(-1.0, min(1.0, float(x))) for x in m["p"])
                cont = {str(k): int(v) for k, v in m["c"].items()}
            except (ValueError, KeyError, TypeError):
                continue
            with self._lock:
                self._palancas, self._cont, self._t = pal, cont, time.monotonic()
                if self._visto is None:
                    self._visto = dict(cont)  # pulsaciones previas al arranque: no cuentan

    @property
    def conectado(self) -> bool:
        return self._t > 0 and time.monotonic() - self._t < T_DESCONECTADO

    def pulsados(self) -> set:
        with self._lock:
            ahora = time.monotonic()
            silencio = self._t == 0 or ahora - self._t > T_PARAR
            p = set()
            if self._visto is not None:
                p = {k for k, v in self._cont.items() if v > self._visto.get(k, 0)}
                self._visto = dict(self._cont)
            if silencio and not self._parado and self._t > 0:
                print(f"\nMando por wifi: {ahora - self._t:.1f} s sin datos -> deja de caminar")
                p.add("triangulo")
            self._parado = silencio
        return p

    def palancas(self) -> tuple[float, float, float]:
        with self._lock:
            if self._t == 0 or time.monotonic() - self._t > T_PARAR:
                return (0.0, 0.0, 0.0)
            return self._palancas

    def cerrar(self):
        self._cerrar = True
        try:
            self.sock.close()
        except OSError:
            pass


def enviar(destino: str, puerto: int = PUERTO):
    """En el PC: lee el DualSense (mando.Mando) y envia a la Pi."""
    import pathlib

    from mando import Mando

    cfg = json.loads((pathlib.Path(__file__).with_name("config_pi.json")).read_text())
    mando = Mando(False, cfg.get("mando"))
    ip = socket.gethostbyname(destino)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print(f"Mando: {mando.nombre} -> {destino} ({ip}:{puerto}) a {HZ} Hz. Ctrl+C para salir.")
    cont: dict[str, int] = {}
    seq, t_linea = 0, 0.0
    siguiente = time.monotonic()
    while mando.conectado:
        for b in mando.pulsados():
            cont[str(b)] = cont.get(str(b), 0) + 1
            print(f"boton {b}")
        pal = mando.palancas()
        sock.sendto(json.dumps({"s": seq, "p": [round(x, 3) for x in pal], "c": cont}).encode(), (ip, puerto))
        seq += 1
        if time.monotonic() - t_linea > 1.0:
            print(f"\rpalancas adelante {pal[0]:+.2f} izq {pal[1]:+.2f} giro {pal[2]:+.2f}   ", end="", flush=True)
            t_linea = time.monotonic()
        siguiente += 1.0 / HZ
        time.sleep(max(0.0, siguiente - time.monotonic()))
    print("\nEl mando se desconecto del PC.")


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="Envia el mando del PC a la Pi por wifi")
    ap.add_argument("destino", nargs="?", default="pituca.local")
    ap.add_argument("--puerto", type=int, default=PUERTO)
    a = ap.parse_args()
    try:
        enviar(a.destino, a.puerto)
    except KeyboardInterrupt:
        pass
