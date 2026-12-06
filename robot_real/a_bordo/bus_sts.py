"""Bus de servos Feetech STS3215 (protocolo SCS) para el programa a bordo.

Lee los 12 servos con un solo SYNC_READ y escribe los 12 objetivos con un SYNC_WRITE,
para que el ciclo de 20 ms quede holgado. Si el SYNC_READ no funciona en algun servo,
cae a lecturas individuales.

Registros (mapa habitual de Feetech STS, firmware 3.10 de estos servos):
  21 P_Coefficient   40 activar torque   41 aceleracion   42-47 objetivo (pos, tiempo, vel)
  56-57 posicion     58-59 velocidad     60-61 carga      62 voltaje   63 temperatura
"""
from __future__ import annotations

import time

import serial

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83
ID_DIFUSION = 0xFE

ADDR_P_COEF = 21
ADDR_TORQUE = 40
ADDR_ACELERACION = 41
ADDR_OBJETIVO = 42
ADDR_LIMITE_PAR = 48
ADDR_ESTADO = 56  # pos(2) vel(2) carga(2) voltaje(1) temperatura(1)
LARGO_ESTADO = 8

ERRORES = {
    0x01: "voltaje",
    0x02: "sensor de angulo",
    0x04: "temperatura",
    0x08: "corriente",
    0x20: "sobrecarga",
}


def checksum(cuerpo: bytes) -> int:
    return ~sum(cuerpo) & 0xFF


def paquete(servo_id: int, instruccion: int, params: bytes = b"") -> bytes:
    cuerpo = bytes((servo_id, len(params) + 2, instruccion)) + bytes(params)
    return b"\xff\xff" + cuerpo + bytes((checksum(cuerpo),))


def u16(v: int) -> bytes:
    return int(v).to_bytes(2, "little")


def con_signo(raw: int, bit: int) -> int:
    """Los STS guardan el signo en un bit aparte (signo-magnitud), no en complemento a 2."""
    mag = raw & ((1 << bit) - 1)
    return -mag if raw & (1 << bit) else mag


def describir_error(err: int) -> str:
    return ", ".join(t for b, t in ERRORES.items() if err & b) or f"0x{err:02X}"


class ErrorBus(RuntimeError):
    pass


class EstadoServo:
    __slots__ = ("pos", "vel", "carga", "voltaje", "temp", "error")

    def __init__(self, datos: bytes, error: int):
        self.pos = con_signo(int.from_bytes(datos[0:2], "little"), 15)
        self.vel = con_signo(int.from_bytes(datos[2:4], "little"), 15)  # pasos/s
        self.carga = con_signo(int.from_bytes(datos[4:6], "little"), 10)  # 0.1 %
        self.voltaje = datos[6] / 10.0
        self.temp = datos[7]
        self.error = error


class BusSTS:
    def __init__(self, puerto: str, baudios: int = 1_000_000, timeout: float = 0.008):
        self.ser = serial.Serial()
        self.ser.port = puerto
        self.ser.baudrate = baudios
        self.ser.timeout = 0
        self.ser.write_timeout = 0.1
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.timeout = timeout
        self.usar_sync_read = True

    def cerrar(self) -> None:
        self.ser.close()

    # ------------------------------------------------------------------ bajo nivel
    def _enviar(self, pkt: bytes) -> None:
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()

    def _recibir(self, enviado: bytes, largos: dict[int, int], timeout: float) -> dict[int, tuple[int, bytes]]:
        """Lee respuestas de los IDs de `largos` (id -> bytes de datos esperados).

        Salta el eco de la trama enviada si la placa lo devuelve, y valida cada trama
        por ID, largo y checksum (un 0xFF 0xFF dentro de los datos no la confunde).
        """
        fin = time.monotonic() + timeout
        buf = bytearray()
        eco_quitado = False
        res: dict[int, tuple[int, bytes]] = {}
        while len(res) < len(largos) and time.monotonic() < fin:
            n = self.ser.in_waiting
            if n:
                buf += self.ser.read(n)
            else:
                time.sleep(0.0001)
                continue
            if not eco_quitado and len(buf) >= len(enviado):
                if buf.startswith(enviado):
                    del buf[: len(enviado)]
                eco_quitado = True
            i = 0
            while True:
                i = buf.find(b"\xff\xff", i)
                if i < 0 or len(buf) < i + 4:
                    break
                sid, largo = buf[i + 2], buf[i + 3]
                esperado = largos.get(sid)
                if esperado is None or largo != esperado + 2 or sid in res:
                    i += 1
                    continue
                fin_trama = i + 4 + largo
                if len(buf) < fin_trama:
                    break
                if checksum(buf[i + 2 : fin_trama - 1]) != buf[fin_trama - 1]:
                    i += 1
                    continue
                res[sid] = (buf[i + 4], bytes(buf[i + 5 : fin_trama - 1]))
                del buf[i:fin_trama]
        return res

    def leer(self, servo_id: int, addr: int, n: int, intentos: int = 3) -> tuple[bytes, int]:
        for _ in range(intentos):
            pkt = paquete(servo_id, INST_READ, bytes((addr, n)))
            self._enviar(pkt)
            r = self._recibir(pkt, {servo_id: n}, 0.02)
            if servo_id in r:
                err, datos = r[servo_id]
                return datos, err
        raise ErrorBus(f"servo {servo_id}: sin respuesta leyendo dir. {addr}")

    def escribir(self, servo_id: int, addr: int, datos: bytes) -> None:
        pkt = paquete(servo_id, INST_WRITE, bytes((addr,)) + bytes(datos))
        self._enviar(pkt)
        self._recibir(pkt, {servo_id: 0}, 0.02)

    def sync_write(self, addr: int, por_servo: dict[int, bytes]) -> None:
        n = len(next(iter(por_servo.values())))
        params = bytes((addr, n))
        for sid, datos in por_servo.items():
            params += bytes((sid,)) + bytes(datos)
        self.ser.write(paquete(ID_DIFUSION, INST_SYNC_WRITE, params))
        self.ser.flush()

    def ping(self, servo_id: int) -> bool:
        pkt = paquete(servo_id, INST_PING)
        self._enviar(pkt)
        return servo_id in self._recibir(pkt, {servo_id: 0}, 0.02)

    # ------------------------------------------------------------------ alto nivel
    def leer_estados(self, ids: list[int]) -> dict[int, EstadoServo]:
        """Posicion, velocidad, carga, voltaje y temperatura de varios servos.

        Devuelve solo los que respondieron; quien llama decide que hacer con los que faltan.
        """
        res: dict[int, tuple[int, bytes]] = {}
        if self.usar_sync_read:
            pkt = paquete(ID_DIFUSION, INST_SYNC_READ, bytes((ADDR_ESTADO, LARGO_ESTADO)) + bytes(ids))
            self._enviar(pkt)
            res = self._recibir(pkt, {i: LARGO_ESTADO for i in ids}, self.timeout)
        for i in ids:
            if i not in res:
                try:
                    datos, err = self.leer(i, ADDR_ESTADO, LARGO_ESTADO, intentos=1)
                    res[i] = (err, datos)
                except ErrorBus:
                    pass
        return {i: EstadoServo(d, e) for i, (e, d) in res.items()}

    def probar_sync_read(self, ids: list[int]) -> bool:
        """Deja `usar_sync_read` en False si el SYNC_READ no devuelve todos los IDs."""
        pkt = paquete(ID_DIFUSION, INST_SYNC_READ, bytes((ADDR_ESTADO, LARGO_ESTADO)) + bytes(ids))
        ok = 0
        for _ in range(5):
            self._enviar(pkt)
            ok += len(self._recibir(pkt, {i: LARGO_ESTADO for i in ids}, 0.02)) == len(ids)
        self.usar_sync_read = ok >= 4
        return self.usar_sync_read

    def objetivos(self, pasos: dict[int, int], velocidad: int = 0) -> None:
        """Objetivo de posicion (dir. 42): posicion, tiempo 0, velocidad (0 = maxima)."""
        self.sync_write(ADDR_OBJETIVO, {i: u16(p) + u16(0) + u16(velocidad) for i, p in pasos.items()})

    def torque(self, ids: list[int], activar: bool) -> None:
        for _ in range(2):  # sin respuesta: se repite por si se pierde
            self.sync_write(ADDR_TORQUE, {i: bytes((1 if activar else 0,)) for i in ids})
            time.sleep(0.002)

    def aceleracion(self, ids: list[int], valor: int) -> None:
        self.sync_write(ADDR_ACELERACION, {i: bytes((valor,)) for i in ids})
