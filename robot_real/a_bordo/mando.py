"""Mando DualSense (PS5) por evdev en Linux (Raspberry Pi OS), leido en un hilo.

Basado en ~/unitree_rl_mjlab/mando_ps5.py, que se probo en el PC Ubuntu. Comprobar los
ejes en la Pi con:  python chaskibot.py --probar-mando
"""
from __future__ import annotations

import threading

ZONA_MUERTA = 0.12


class Mando:
    def __init__(self, invertir_avance: bool = False, calibracion: dict | None = None):
        import evdev
        from evdev import ecodes

        self.ec = ecodes
        self.invertir_avance = invertir_avance
        self.calibracion = calibracion  # config_pi.json "mando", de calibrar_mando.py
        self.dev = None
        for ruta in evdev.list_devices():
            try:
                d = evdev.InputDevice(ruta)
            except OSError:
                continue
            caps = d.capabilities()
            ejes = {c for c, _ in caps.get(ecodes.EV_ABS, [])}
            if {ecodes.ABS_X, ecodes.ABS_Y, ecodes.ABS_RX}.issubset(ejes) and ecodes.BTN_SOUTH in caps.get(ecodes.EV_KEY, []):
                self.dev = d
                break
            d.close()
        if self.dev is None:
            raise RuntimeError("No encuentro el mando. Conectalo por USB-C o emparejalo por Bluetooth.")
        self.nombre = self.dev.name
        self._rango = {c: (float(i.min), float(i.max)) for c, i in self.dev.capabilities().get(ecodes.EV_ABS, [])}
        self._ejes: dict[int, float] = {}
        self._botones: set[int] = set()
        self._pulsados: set[int] = set()  # flancos de subida pendientes de leer
        self._lock = threading.Lock()
        self.conectado = True
        threading.Thread(target=self._bucle, daemon=True).start()

    def _bucle(self):
        ec = self.ec
        try:
            for ev in self.dev.read_loop():
                with self._lock:
                    if ev.type == ec.EV_ABS:
                        self._ejes[ev.code] = float(ev.value)
                        if ev.code == ec.ABS_HAT0Y and ev.value:
                            self._pulsados.add("arriba" if ev.value < 0 else "abajo")
                    elif ev.type == ec.EV_KEY:
                        if ev.value:
                            self._botones.add(ev.code)
                            self._pulsados.add(ev.code)
                        else:
                            self._botones.discard(ev.code)
        except OSError:
            pass
        self.conectado = False

    def eje(self, code) -> float:
        lo, hi = self._rango.get(code, (0.0, 255.0))
        with self._lock:
            crudo = self._ejes.get(code)
        if crudo is None:
            return 0.0
        v = max(-1.0, min(1.0, (crudo - (lo + hi) / 2) / ((hi - lo) / 2)))
        if abs(v) < ZONA_MUERTA:
            return 0.0
        return (1 if v > 0 else -1) * (abs(v) - ZONA_MUERTA) / (1 - ZONA_MUERTA)

    def pulsados(self) -> set:
        """Botones pulsados desde la ultima llamada, como nombres."""
        ec = self.ec
        nombres = {ec.BTN_SOUTH: "X", ec.BTN_EAST: "O", ec.BTN_NORTH: "triangulo", ec.BTN_WEST: "cuadrado",
                   ec.BTN_MODE: "PS", ec.BTN_START: "options", ec.BTN_TR: "R1", ec.BTN_TL: "L1"}
        with self._lock:
            p, self._pulsados = self._pulsados, set()
        return {nombres.get(c, c) for c in p}

    def palancas(self) -> tuple[float, float, float]:
        """(adelante, izquierda, giro a la izquierda), cada uno en -1..1, marco del ROBOT.

        Con calibracion (calibrar_mando.py) usa el eje y el signo medidos. Sin ella, el
        criterio del PC (2026-09-29: ABS_Y CRECIA hacia arriba) y --invertir-avance.
        """
        ec = self.ec
        if self.calibracion:
            c = self.calibracion
            return tuple(c[k]["signo"] * self.eje(getattr(ec, c[k]["eje"])) for k in ("adelante", "izquierda", "giro"))
        av = self.eje(ec.ABS_Y) * (-1 if self.invertir_avance else 1)
        return av, -self.eje(ec.ABS_X), -self.eje(ec.ABS_RX)

    def cerrar(self):
        try:
            self.dev.close()
        except Exception:
            pass
