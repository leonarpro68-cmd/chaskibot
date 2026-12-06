"""IMU YBX-BMI088 por I2C y filtro de gravedad para las observaciones de la politica.

La politica necesita dos cosas del torso, en el marco del modelo (x = atras del robot,
porque el frente es -x; y = derecha del robot; z = arriba):
  - base_ang_vel: el giroscopio, en rad/s.
  - projected_gravity: el vector unitario "hacia abajo" visto desde el torso. En pie y
    quieto vale (0, 0, -1).

La gravedad se estima con un filtro complementario: se integra el giroscopio y se corrige
despacio hacia lo que marca el acelerometro (que en reposo mide +g hacia arriba).
"""
from __future__ import annotations

import threading
import time

import numpy as np

G = 9.80665


def matriz_ejes(ejes: dict[str, str]) -> np.ndarray:
    """{"x": "-y", "y": "+x", "z": "+z"} -> M tal que v_modelo = M @ v_sensor.

    Cada entrada dice que eje del SENSOR (con signo) apunta como el eje del MODELO.
    """
    M = np.zeros((3, 3))
    for fila, eje_modelo in enumerate("xyz"):
        txt = ejes[eje_modelo].strip()
        signo = -1.0 if txt.startswith("-") else 1.0
        M[fila, "xyz".index(txt[-1])] = signo
    if abs(abs(np.linalg.det(M)) - 1) > 1e-9:
        raise ValueError(f"ejes_imu no es una permutacion valida: {ejes}")
    if np.linalg.det(M) < 0:
        raise ValueError(f"ejes_imu da un sistema zurdo (algun signo esta mal): {ejes}")
    return M


def matriz_montaje(g_nivelado) -> np.ndarray:
    """Giro minimo R tal que R @ g_nivelado = (0, 0, -1).

    g_nivelado es la gravedad (marco del modelo, ya con ejes_imu) medida con el torso
    nivelado. Corrige que el chip no este pegado perfectamente paralelo al torso.
    """
    a = np.asarray(g_nivelado, float)
    a = a / np.linalg.norm(a)
    b = np.array([0.0, 0.0, -1.0])
    v, c = np.cross(a, b), float(a @ b)
    if c < 0.9:  # mas de ~25 grados: no es un error de montaje, es un dato mal medido
        raise ValueError(f"imu_gravedad_nivelada demasiado inclinada: {g_nivelado}")
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1.0 + c)


class FiltroGravedad:
    """Estima la gravedad proyectada en el marco del torso."""

    def __init__(self, ganancia: float = 2.0, tolerancia_g: float = 0.35):
        self.k = ganancia  # 1/s: cuanto pesa el acelerometro
        self.tol = tolerancia_g
        self.g = np.array([0.0, 0.0, -1.0])
        self.iniciado = False

    def actualizar(self, gyro: np.ndarray, acc: np.ndarray, dt: float) -> None:
        norma = float(np.linalg.norm(acc))
        g_acc = -acc / norma if norma > 1e-6 else self.g
        if not self.iniciado:
            self.g, self.iniciado = g_acc, True
            return
        # Un vector fijo en el mundo, visto desde un cuerpo que gira con w: dg/dt = g x w
        g = self.g + dt * np.cross(self.g, gyro)
        if abs(norma / G - 1.0) < self.tol:  # durante golpes/aceleraciones fuertes, solo giroscopio
            g = g + min(self.k * dt, 1.0) * (g_acc - g)
        self.g = g / np.linalg.norm(g)


class BMI088:
    """Driver minimo del BMI088 (acelerometro y giroscopio son dos chips con su direccion)."""

    def __init__(self, bus_i2c: int = 1):
        from smbus2 import SMBus

        self.bus = SMBus(bus_i2c)
        self.acc = self._buscar((0x18, 0x19), 0x00, 0x1E, "acelerometro")
        self.gyr = self._buscar((0x68, 0x69), 0x00, 0x0F, "giroscopio")
        self._configurar()

    def _buscar(self, direcciones, reg, chip_id, nombre):
        for d in direcciones:
            for _ in range(2):  # el acelerometro a veces necesita una lectura para despertar
                try:
                    if self.bus.read_byte_data(d, reg) == chip_id:
                        return d
                except OSError:
                    pass
        raise RuntimeError(f"BMI088: no encuentro el {nombre} en {[hex(d) for d in direcciones]} "
                           "(revisa cableado SDA/SCL, 3.3 V, y que I2C este activado)")

    def _w(self, dev, reg, val, espera=0.0, reset=False):
        try:
            self.bus.write_byte_data(dev, reg, val)
        except OSError:
            if not reset:  # el chip se reinicia antes de confirmar el reset: es normal
                raise
        if espera:
            time.sleep(espera)

    def _configurar(self):
        # Acelerometro: reset, encender, activo, 400 Hz filtro normal, +-6 g
        self._w(self.acc, 0x7E, 0xB6, 0.002, reset=True)
        self.bus.read_byte_data(self.acc, 0x00)
        self._w(self.acc, 0x7D, 0x04, 0.05)
        self._w(self.acc, 0x7C, 0x00, 0.005)
        self._w(self.acc, 0x40, 0xAA)
        self._w(self.acc, 0x41, 0x01)
        self.esc_acc = 6.0 * G / 32768.0
        # Giroscopio: reset, +-1000 grados/s, 400 Hz con 47 Hz de ancho de banda, normal
        self._w(self.gyr, 0x14, 0xB6, 0.035, reset=True)
        self._w(self.gyr, 0x0F, 0x01)
        self._w(self.gyr, 0x10, 0x03)
        self._w(self.gyr, 0x11, 0x00, 0.005)
        self.esc_gyr = np.deg2rad(1000.0 / 32768.0)

    @staticmethod
    def _xyz(b):
        return np.array([int.from_bytes(bytes(b[i:i + 2]), "little", signed=True) for i in (0, 2, 4)], float)

    def leer(self) -> tuple[np.ndarray, np.ndarray]:
        """(giroscopio rad/s, acelerometro m/s2) en el marco del SENSOR."""
        g = self._xyz(self.bus.read_i2c_block_data(self.gyr, 0x02, 6)) * self.esc_gyr
        a = self._xyz(self.bus.read_i2c_block_data(self.acc, 0x12, 6)) * self.esc_acc
        return g, a


class IMU:
    """Lee el BMI088 en un hilo a ~400 Hz, pasa al marco del modelo y filtra la gravedad."""

    def __init__(self, ejes: dict[str, str], bus_i2c: int = 1, hz: float = 400.0, g_nivelado=None):
        self.M = matriz_ejes(ejes)
        if g_nivelado is not None:
            self.M = matriz_montaje(g_nivelado) @ self.M
        self.sensor = BMI088(bus_i2c)
        self.filtro = FiltroGravedad()
        self.sesgo = np.zeros(3)
        self.periodo = 1.0 / hz
        self._lock = threading.Lock()
        self._gyro = np.zeros(3)
        self._acc = np.array([0.0, 0.0, G])
        self._t = 0.0
        self.errores = 0
        self._parar = threading.Event()
        self._hilo = threading.Thread(target=self._bucle, daemon=True)

    def calibrar_sesgo(self, segundos: float = 2.0) -> np.ndarray:
        """Promedia el giroscopio con el robot QUIETO. Llamar antes de arrancar()."""
        muestras = []
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            g, _ = self.sensor.leer()
            muestras.append(self.M @ g)
            time.sleep(self.periodo)
        m = np.array(muestras)
        if m.std(axis=0).max() > 0.05:
            raise RuntimeError("El robot se movio mientras se calibraba el giroscopio; repetir quieto")
        self.sesgo = m.mean(axis=0)
        return self.sesgo

    def arrancar(self) -> None:
        self._hilo.start()
        fin = time.monotonic() + 1.0
        while not self.filtro.iniciado and time.monotonic() < fin:
            time.sleep(0.01)

    def cerrar(self) -> None:
        self._parar.set()

    def _bucle(self) -> None:
        t_ant = time.perf_counter()
        siguiente = t_ant
        while not self._parar.is_set():
            siguiente += self.periodo
            try:
                g, a = self.sensor.leer()
            except OSError:
                self.errores += 1
                time.sleep(self.periodo)
                continue
            t = time.perf_counter()
            gm, am = self.M @ g - self.sesgo, self.M @ a
            with self._lock:
                self.filtro.actualizar(gm, am, min(t - t_ant, 0.05))
                self._gyro, self._acc, self._t = gm, am, t
            t_ant = t
            espera = siguiente - time.perf_counter()
            if espera > 0:
                time.sleep(espera)
            else:
                siguiente = time.perf_counter()

    def estado(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        """(giroscopio rad/s, gravedad proyectada, acelerometro m/s2, edad de la muestra s)."""
        with self._lock:
            return self._gyro.copy(), self.filtro.g.copy(), self._acc.copy(), time.perf_counter() - self._t
