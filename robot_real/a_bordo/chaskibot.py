#!/usr/bin/env python3
"""ChaskiBot a bordo (Raspberry Pi 5): IMU + 12 servos + policy.onnx a 50 Hz.

Uso:
  python chaskibot.py --probar-bus        # lee los 12 servos (no mueve nada)
  python chaskibot.py --probar-imu        # muestra giroscopio y gravedad en el marco del modelo
  python chaskibot.py --probar-mando      # muestra sticks y botones
  python chaskibot.py --simular           # todo menos mover: lee, infiere y no escribe
  python chaskibot.py                     # robot real con el mando
  python chaskibot.py --sin-mando --comando 0.15 0 0 --duracion 10   # prueba colgado sin mando

Mando (estados APAGADO -> POSE -> CAMINAR):
  X           activar torque y llevar suave a la pose inicial (agachado)
  R1          empezar a caminar (politica) desde la pose inicial
  Triangulo   dejar de caminar y volver a la pose inicial
  O           PARADA: torque apagado en los 12 (en cualquier estado)
  Cruceta     arriba/abajo: rapidez maxima 25-100 % (empieza en 50 %)
  PS          salir
  Stick izq.  adelante/atras y lateral      Stick der. X: giro

Seguridad: torque apagado al arrancar, al salir, con Ctrl+C, si el torso se inclina mas de
`inclinacion_max_grados`, si un servo da error o deja de responder, o si la IMU se congela.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))

from politica import DT_POLITICA, Articulaciones, Politica  # noqa: E402

MAPA = AQUI.parent / "mapa_articulaciones.json"
POLITICA = AQUI.parents[1] / "politica" / "policy.onnx"
CONFIG = AQUI / "config_pi.json"
REGISTROS = AQUI / "registros"

T_POSE_INICIAL = 3.0  # s para ir de donde este a la pose inicial
T_VOLVER = 1.0  # s para volver a la pose inicial desde la marcha
FALLOS_BUS_MAX = 3  # ciclos seguidos sin los 12 servos -> parada
ERRORES_GRAVES = 0x04 | 0x08 | 0x20  # temperatura, corriente, sobrecarga


def suave(a: float) -> float:
    a = min(max(a, 0.0), 1.0)
    return a * a * (3 - 2 * a)


class Controlador:
    """Maquina de estados y paso de control. No sabe si el bus/IMU son reales o simulados."""

    def __init__(self, bus, imu, pol: Politica, art: Articulaciones, cfg: dict, escribir: bool = True):
        self.bus, self.imu, self.pol, self.art, self.cfg = bus, imu, pol, art, cfg
        self.escribir = escribir
        self.ids = art.ids
        self.estado = "APAGADO"
        self.motivo = ""
        self.factor = 0.5
        self.fallos_bus = 0
        self.volt_bajo = 0
        self.q = pol.home.copy()
        self.qd = np.zeros(12)
        self.cmd = np.zeros(3)
        self.ultima = np.zeros(12)
        self.paso = 0
        self.t_estado = 0.0
        self.q_desde = pol.home.copy()
        self.t_interp = T_POSE_INICIAL
        self.registro: list[np.ndarray] = []
        self.volt = self.temp = 0.0
        self.max_carga = 0.0
        self.cos_max = math.cos(math.radians(cfg["inclinacion_max_grados"]))
        # Abierto de piernas (2026-12-06): si una cadera roll MEDIDA pasa de 30 grados durante
        # 100 ms, deja de caminar y vuelve a la pose. Elegido con los 15 registros reales:
        # solo salta en el abierto de piernas del 06-12 (68.5 s), no en recuperaciones que
        # salieron bien (la politica pide picos de 20-45 grados un instante y se recupera).
        self.i_cadera_roll = [i for i, n in enumerate(pol.nombres) if "hip_roll" in n]
        self.cadera_roll_max = math.radians(cfg.get("cadera_roll_max_grados", 30.0))
        self.cadera_roll_ciclos = int(cfg.get("cadera_roll_ciclos", 5))
        self.cadera_abierta = 0

    # ------------------------------------------------------------------ acciones
    def apagar(self, motivo: str) -> None:
        if self.escribir:
            self.bus.torque(self.ids, False)
        if self.estado != "APAGADO":
            print(f"\n*** PARADA: {motivo}")
        self.estado, self.motivo = "APAGADO", motivo

    def _ir_a_pose(self, t_interp: float) -> None:
        self.q_desde, self.t_interp, self.t_estado = self.q.copy(), t_interp, 0.0
        self.estado = "POSE"

    def _comando(self, palancas) -> np.ndarray:
        av, iz, gi = palancas
        v = self.cfg["velocidad_max"]
        adelante = av * (v["adelante"] if av >= 0 else v["atras"]) * self.factor
        izquierda = iz * v["lateral"] * self.factor
        giro = gi * v["giro"] * self.factor
        # Frente del modelo = -x y su izquierda = -y (ESTADO.md, camino 1)
        return np.array([-adelante, -izquierda, giro])

    # ------------------------------------------------------------------ ciclo
    def ciclo(self, eventos: set, palancas) -> None:
        # 1. Leer servos
        est = self.bus.leer_estados(self.ids)
        if len(est) < 12:
            self.fallos_bus += 1
            if self.fallos_bus >= FALLOS_BUS_MAX and self.estado != "APAGADO":
                faltan = [i for i in self.ids if i not in est]
                self.apagar(f"servos sin respuesta {faltan}")
            return
        self.fallos_bus = 0
        pasos = np.array([est[i].pos for i in self.ids])
        self.q = self.art.a_rad(pasos)
        self.qd = self.art.vel_a_rad([est[i].vel for i in self.ids])
        self.volt = min(e.voltaje for e in est.values())
        self.temp = max(e.temp for e in est.values())
        self.max_carga = max(abs(e.carga) for e in est.values()) / 10
        graves = {i: e.error for i, e in est.items() if e.error & ERRORES_GRAVES}
        if graves and self.estado != "APAGADO":
            from bus_sts import describir_error
            self.apagar("error de servo " + ", ".join(f"ID {i}: {describir_error(e)}" for i, e in graves.items()))
            return
        self.volt_bajo = self.volt_bajo + 1 if self.volt < self.cfg["voltaje_min"] else 0
        if self.volt_bajo > 25 and self.estado != "APAGADO":
            self.apagar(f"bateria baja ({self.volt:.1f} V)")
            return

        gyro, grav, _, edad = self.imu.estado()

        # 2. Mando
        if "O" in eventos:
            self.apagar("boton O")
            return
        if "arriba" in eventos:
            self.factor = min(1.0, self.factor + 0.25)
        if "abajo" in eventos:
            self.factor = max(0.25, self.factor - 0.25)

        # 3. Estados
        if self.estado == "APAGADO":
            if "X" in eventos:
                fuera = self.art.fuera_de_topes(self.q)
                if fuera:
                    print(f"\nNo activo: articulaciones fuera de topes {fuera}")
                    return
                if self.escribir:
                    self.bus.objetivos(dict(zip(self.ids, pasos.tolist())))
                    self.bus.aceleracion(self.ids, 0)
                    self.bus.torque(self.ids, True)
                self._ir_a_pose(T_POSE_INICIAL)
            return

        if self.estado == "POSE":
            self.t_estado += DT_POLITICA
            a = suave(self.t_estado / self.t_interp)
            objetivo = self.q_desde + a * (self.pol.home - self.q_desde)
            if "R1" in eventos:
                if a < 1.0:
                    print("\nEspera a que termine de llegar a la pose inicial")
                elif not self.cfg.get("imu_calibrada"):
                    print("\nNo camino: config_pi.json tiene imu_calibrada=false (ver --probar-imu)")
                elif grav[2] > -math.cos(math.radians(15)):
                    print(f"\nNo camino: torso inclinado {math.degrees(math.acos(-grav[2])):.0f} grados")
                else:
                    self.estado, self.paso, self.ultima = "CAMINAR", 0, np.zeros(12)
            self._mandar(objetivo)
            return

        # CAMINAR
        if "triangulo" in eventos:
            self._ir_a_pose(T_VOLVER)
            return
        if grav[2] > -self.cos_max:
            self.apagar(f"caida: torso inclinado {math.degrees(math.acos(max(-1, -grav[2]))):.0f} grados")
            return
        if edad > 0.1:
            self.apagar(f"IMU congelada ({edad * 1000:.0f} ms sin datos)")
            return
        roll = float(np.abs(self.q[self.i_cadera_roll]).max())
        self.cadera_abierta = self.cadera_abierta + 1 if roll > self.cadera_roll_max else 0
        if self.cadera_abierta >= self.cadera_roll_ciclos:
            print(f"\n*** PARADA: piernas abiertas (cadera roll {math.degrees(roll):.0f} grados); vuelve a la pose")
            self.motivo, self.cadera_abierta = "piernas abiertas", 0
            self._ir_a_pose(T_VOLVER)
            return
        self.cmd = self._comando(palancas)
        obs = self.pol.observacion(gyro, grav, self.cmd, self.paso, self.q, self.qd, self.ultima)
        accion = self.pol(obs)
        objetivo = self.pol.objetivo(accion)
        p_obj = self._mandar(objetivo)
        self.registro.append(np.concatenate([
            [time.time()], self.cmd, obs[0], accion, p_obj, pasos, self.qd, [self.volt]]))
        self.ultima = accion
        self.paso += 1

    def _mandar(self, objetivo_rad: np.ndarray) -> np.ndarray:
        p = self.art.a_pasos(objetivo_rad)
        if self.escribir:
            self.bus.objetivos(dict(zip(self.ids, p.tolist())), self.cfg.get("velocidad_servo", 0))
        return p

    def linea(self, dt_max: float, atrasos: int) -> str:
        _, g, _, _ = self.imu.estado()
        incl = math.degrees(math.acos(max(-1.0, min(1.0, -g[2]))))
        c = self.cmd
        return (f"{self.estado:<8} rapidez {self.factor * 100:3.0f}%  cmd adel {-c[0]:+.2f} izq {-c[1]:+.2f} "
                f"giro {c[2]:+.2f} | incl {incl:4.1f} | {self.volt:4.1f} V {self.temp:2.0f} C "
                f"carga {self.max_carga:3.0f}% | ciclo max {dt_max * 1000:4.1f} ms atrasos {atrasos}")

    def guardar_registro(self) -> Path | None:
        if not self.registro:
            return None
        REGISTROS.mkdir(exist_ok=True)
        ruta = REGISTROS / time.strftime("marcha_%Y%m%d_%H%M%S.npz")
        np.savez_compressed(ruta, datos=np.array(self.registro), columnas=np.array(
            "t,cmd3,obs47,accion12,pasos_objetivo12,pasos_medidos12,qd12,voltaje_min"))
        return ruta


# ---------------------------------------------------------------------- utilidades
class SinMando:
    """Secuencia automatica para pruebas colgado: pose, espera, camina, vuelve, apaga."""

    def __init__(self, comando, duracion):
        self.comando, self.duracion, self.t = comando, duracion, 0.0

    def pulsados(self):
        self.t += DT_POLITICA
        hitos = {0.02: "X", T_POSE_INICIAL + 2.0: "R1",
                 T_POSE_INICIAL + 2.0 + self.duracion: "triangulo",
                 T_POSE_INICIAL + 4.0 + self.duracion: "PS"}
        return {v for k, v in hitos.items() if abs(self.t - k) < DT_POLITICA / 2}

    def palancas(self):
        return tuple(self.comando)

    conectado = True

    def cerrar(self):
        pass


class SoloPose(SinMando):
    """Prueba sin caminar: pose inicial, mantenerla `duracion` s y salir (torque apagado)."""

    def pulsados(self):
        self.t += DT_POLITICA
        hitos = {0.02: "X", T_POSE_INICIAL + self.duracion: "PS"}
        return {v for k, v in hitos.items() if abs(self.t - k) < DT_POLITICA / 2}


def informe_pose(ctrl):
    """Error de cada articulacion respecto a la pose inicial, con la pose recien mantenida."""
    _, g, _, _ = ctrl.imu.estado()
    print(f"\n{'articulacion':<24} {'objetivo':>8} {'medido':>8} {'error':>7}")
    for n, h, q in zip(ctrl.art.nombres, ctrl.pol.home, ctrl.q):
        print(f"{n:<24} {h:+8.3f} {q:+8.3f} {math.degrees(q - h):+6.1f} grados")
    print(f"gravedad en el torso ({g[0]:+.3f}, {g[1]:+.3f}, {g[2]:+.3f}) -> inclinacion "
          f"{math.degrees(math.acos(max(-1.0, min(1.0, -g[2])))):.1f} grados; carga maxima {ctrl.max_carga:.0f} %")


def prioridad_tiempo_real():
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
        return "SCHED_FIFO"
    except (PermissionError, AttributeError, OSError):
        return "normal (sin permiso para SCHED_FIFO)"


def probar_bus(bus, art, pol):
    from bus_sts import ADDR_LIMITE_PAR, ADDR_P_COEF, describir_error
    print(f"SYNC_READ: {'OK' if bus.probar_sync_read(art.ids) else 'NO, se usaran lecturas individuales'}")
    est = bus.leer_estados(art.ids)
    print(f"{'ID':>3} {'articulacion':<24} {'pasos':>5} {'rad':>7} {'home':>6} {'V':>5} {'C':>3} {'P':>3} {'par':>5}  error")
    for i, n, h in zip(art.ids, art.nombres, pol.home):
        if i not in est:
            print(f"{i:>3} {n:<24} SIN RESPUESTA")
            continue
        e = est[i]
        p = bus.leer(i, ADDR_P_COEF, 1)[0][0]
        lim = int.from_bytes(bus.leer(i, ADDR_LIMITE_PAR, 2)[0], "little")
        rad = float(art.signo[art.ids.index(i)] * (e.pos - 2048) * 2 * math.pi / 4096)
        aviso = "" if p == 32 else "  <- P distinto de 32 (el modelo supone 32)"
        print(f"{i:>3} {n:<24} {e.pos:>5} {rad:+7.3f} {h:+6.2f} {e.voltaje:5.1f} {e.temp:>3} {p:>3} {lim:>5}  "
              f"{describir_error(e.error) if e.error else '-'}{aviso}")
    t0 = time.perf_counter()
    for _ in range(100):
        bus.leer_estados(art.ids)
    print(f"Lectura de los 12: {(time.perf_counter() - t0) * 10:.2f} ms de media (presupuesto: 20 ms por ciclo)")


def probar_imu(imu):
    print("Marco del MODELO: x = ATRAS del robot, y = DERECHA del robot, z = arriba.")
    print("Comprueba, con el robot en la mano:")
    print("  erguido y quieto         -> grav ~ ( 0.0,  0.0, -1.0)")
    print("  inclinado hacia ADELANTE -> grav x NEGATIVO     giro de cabeceo: gyro y NEGATIVO")
    print("  inclinado a su IZQUIERDA -> grav y NEGATIVO     giro de alabeo:  gyro x POSITIVO")
    print("  girando a su izquierda   -> gyro z POSITIVO")
    print("Si algo sale al reves, corrige ejes_imu en config_pi.json; cuando este bien, imu_calibrada=true.\n")
    try:
        while True:
            w, g, a, _ = imu.estado()
            print(f"\rgyro ({w[0]:+5.2f},{w[1]:+5.2f},{w[2]:+5.2f}) rad/s   grav ({g[0]:+5.2f},{g[1]:+5.2f},{g[2]:+5.2f})"
                  f"   |acc| {np.linalg.norm(a):5.2f} m/s2   errores I2C {imu.errores}", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()


def probar_mando(mando):
    print(f"Mando: {mando.nombre}. Stick izq. ARRIBA debe dar adelante +; izq. a la IZQUIERDA, izquierda +;")
    print("stick der. a la IZQUIERDA, giro +. Ctrl+C para salir.")
    try:
        while True:
            av, iz, gi = mando.palancas()
            p = mando.pulsados()
            print(f"\radelante {av:+.2f}  izquierda {iz:+.2f}  giro {gi:+.2f}  {' '.join(map(str, p)):<20}", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


class SinEscritura:
    """Envuelve el bus para --simular: deja leer y anula cualquier escritura."""

    def __init__(self, bus):
        self._bus = bus

    def __getattr__(self, n):
        if n in ("objetivos", "torque", "aceleracion", "sync_write", "escribir"):
            return lambda *a, **k: None
        return getattr(self._bus, n)


def _como_ctrl_c(signum, _frame):
    raise KeyboardInterrupt(f"senal {signal.Signals(signum).name}")


def main() -> int:
    # SIGTERM (timeout, systemd) y SIGHUP (se corta el SSH) apagan el torque igual que Ctrl+C
    signal.signal(signal.SIGTERM, _como_ctrl_c)
    signal.signal(signal.SIGHUP, _como_ctrl_c)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--politica", default=str(POLITICA))
    ap.add_argument("--mapa", default=str(MAPA))
    ap.add_argument("--config", default=str(CONFIG))
    ap.add_argument("--puerto", help="por defecto el de config_pi.json")
    ap.add_argument("--probar-bus", action="store_true")
    ap.add_argument("--probar-imu", action="store_true")
    ap.add_argument("--probar-mando", action="store_true")
    ap.add_argument("--simular", action="store_true", help="no escribe en los servos")
    ap.add_argument("--sin-mando", action="store_true")
    ap.add_argument("--comando", nargs=3, type=float, default=(0.0, 0.0, 0.0), metavar=("ADEL", "IZQ", "GIRO"),
                    help="con --sin-mando: fraccion -1..1 de la velocidad maxima (ya escalada por la rapidez del 50%%)")
    ap.add_argument("--duracion", type=float, default=10.0)
    ap.add_argument("--solo-pose", action="store_true", help="pose inicial, mantenerla --duracion s y apagar (no camina)")
    ap.add_argument("--invertir-avance", action="store_true")
    ap.add_argument("--mando-red", nargs="?", const=5005, type=int, metavar="PUERTO",
                    help="mando por wifi desde el PC (en el PC: python mando_red.py pituca.local)")
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding="utf-8"))

    if a.probar_mando:
        from mando import Mando
        probar_mando(Mando(a.invertir_avance, cfg.get("mando")))
        return 0

    pol = Politica(a.politica)
    art = Articulaciones(a.mapa, pol.nombres)
    print(f"Politica: {a.politica}")

    from imu_bmi088 import IMU
    imu = IMU(cfg["ejes_imu"], cfg.get("i2c_bus", 1), g_nivelado=cfg.get("imu_gravedad_nivelada"))
    if a.probar_imu:
        imu.arrancar()
        probar_imu(imu)
        return 0

    from bus_sts import BusSTS
    bus = BusSTS(a.puerto or cfg["puerto"])
    if a.probar_bus:
        probar_bus(bus, art, pol)
        return 0

    est = bus.leer_estados(art.ids)
    faltan = [i for i in art.ids if i not in est]
    if faltan:
        print(f"FALLO: no responden los servos {faltan}. Fuente de 12 V encendida? Cable del bus?")
        return 1
    bus.torque(art.ids, False)
    if not bus.probar_sync_read(art.ids):
        print("Aviso: SYNC_READ no funciona; se usan lecturas individuales (mas lento)")

    print("Calibrando giroscopio: robot QUIETO 2 s...")
    imu.calibrar_sesgo(2.0)
    imu.arrancar()

    if a.solo_pose:
        mando = SoloPose((0, 0, 0), a.duracion)
    elif a.sin_mando:
        mando = SinMando(a.comando, a.duracion)
    elif a.mando_red:
        from mando_red import MandoRed
        mando = MandoRed(a.mando_red)
        print(f"Mando: {mando.nombre}")
    else:
        from mando import Mando
        mando = Mando(a.invertir_avance, cfg.get("mando"))
        print(f"Mando: {mando.nombre}")
        if not cfg.get("mando"):
            print("AVISO: mando sin calibrar (python calibrar_mando.py); se usan ejes por defecto")

    ctrl = Controlador(SinEscritura(bus) if a.simular else bus, imu, pol, art, cfg, escribir=not a.simular)
    print(f"Prioridad: {prioridad_tiempo_real()}")
    print("Listo. X = pose inicial, R1 = caminar, Triangulo = parar de caminar, O = PARADA, PS = salir.")
    siguiente = time.perf_counter()
    dt_max, atrasos, t_linea = 0.0, 0, 0.0
    try:
        while True:
            siguiente += DT_POLITICA
            t0 = time.perf_counter()
            eventos = mando.pulsados()
            if "PS" in eventos:
                if a.solo_pose and ctrl.estado == "POSE":
                    informe_pose(ctrl)
                break
            if not mando.conectado:
                if ctrl.estado == "CAMINAR":
                    ctrl.apagar("mando desconectado")
                palancas = (0.0, 0.0, 0.0)
            else:
                palancas = mando.palancas()
            ctrl.ciclo(eventos, palancas)
            dt_max = max(dt_max, time.perf_counter() - t0)
            if t0 - t_linea > 0.5:
                print("\r" + ctrl.linea(dt_max, atrasos), end="", flush=True)
                t_linea, dt_max = t0, 0.0
            espera = siguiente - time.perf_counter()
            if espera > 0:
                time.sleep(espera)
            else:
                atrasos += 1
                if espera < -0.1:
                    siguiente = time.perf_counter()
    except KeyboardInterrupt as e:
        print(f"\nInterrumpido ({e or 'Ctrl+C'})")
    finally:
        try:
            bus.torque(art.ids, False)
        finally:
            imu.cerrar()
            mando.cerrar()
            bus.cerrar()
        ruta = ctrl.guardar_registro()
        print(f"\nTorque apagado.{f' Registro: {ruta}' if ruta else ''}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
