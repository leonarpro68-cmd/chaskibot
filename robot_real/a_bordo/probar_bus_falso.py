"""Prueba bus_sts.py sin hardware: un puerto serie falso que imita 12 servos STS.

Cubre SYNC_READ, SYNC_WRITE, READ, WRITE, el eco de la placa, el signo de la velocidad
y datos con 0xFF 0xFF dentro. Uso:  python probar_bus_falso.py
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bus_sts  # noqa: E402
from bus_sts import BusSTS, checksum  # noqa: E402


class ServoFalso:
    def __init__(self, sid):
        self.mem = bytearray(70)
        self.mem[21] = 32
        self.mem[48:50] = (1000).to_bytes(2, "little")
        self.set(56, 2048 + sid)
        self.set(58, 0x8000 | 300 if sid % 2 else 300)  # velocidad negativa en impares
        self.mem[62], self.mem[63] = 121, 30 + sid

    def set(self, a, v):
        self.mem[a:a + 2] = int(v).to_bytes(2, "little")


class PuertoFalso:
    def __init__(self, eco=True, ids=range(1, 13), mudos=()):
        self.eco, self.mudos = eco, set(mudos)
        self.servos = {i: ServoFalso(i) for i in ids}
        self.salida = bytearray()
        # Un servo con datos 0xFF 0xFF: posicion 0xFFFF no es real, pero carga = 0xFFFF si
        self.servos[5].mem[60:62] = b"\xff\xff"

    in_waiting = property(lambda self: len(self.salida))

    def read(self, n):
        d, self.salida = bytes(self.salida[:n]), self.salida[n:]
        return d

    def reset_input_buffer(self):
        self.salida.clear()

    def flush(self):
        pass

    def close(self):
        pass

    def _resp(self, sid, datos=b""):
        if sid in self.mudos:
            return
        cuerpo = bytes((sid, len(datos) + 2, 0)) + datos
        self.salida += b"\xff\xff" + cuerpo + bytes((checksum(cuerpo),))

    def write(self, pkt):
        assert pkt[:2] == b"\xff\xff" and checksum(pkt[2:-1]) == pkt[-1], "checksum enviado mal"
        if self.eco:
            self.salida += pkt
        sid, inst, p = pkt[2], pkt[4], pkt[5:-1]
        if inst == 0x01 and sid in self.servos:
            self._resp(sid)
        elif inst == 0x02 and sid in self.servos:
            self._resp(sid, bytes(self.servos[sid].mem[p[0]:p[0] + p[1]]))
        elif inst == 0x03 and sid in self.servos:
            self.servos[sid].mem[p[0]:p[0] + len(p) - 1] = p[1:]
            self._resp(sid)
        elif inst == 0x82:
            for s in p[2:]:
                if s in self.servos:
                    self._resp(s, bytes(self.servos[s].mem[p[0]:p[0] + p[1]]))
        elif inst == 0x83:
            a, n, resto = p[0], p[1], p[2:]
            for k in range(0, len(resto), n + 1):
                s = resto[k]
                self.servos[s].mem[a:a + n] = resto[k + 1:k + 1 + n]


def bus_con(puerto):
    b = BusSTS.__new__(BusSTS)
    b.ser, b.timeout, b.usar_sync_read = puerto, 0.005, True
    return b


def main():
    ids = list(range(1, 13))
    for eco in (True, False):
        p = PuertoFalso(eco=eco)
        b = bus_con(p)
        assert b.probar_sync_read(ids)
        e = b.leer_estados(ids)
        assert sorted(e) == ids, e.keys()
        for i in ids:
            assert e[i].pos == 2048 + i
            assert e[i].vel == (-300 if i % 2 else 300), (i, e[i].vel)
            assert e[i].voltaje == 12.1 and e[i].temp == 30 + i
        assert e[5].carga == -1023  # 0xFFFF con signo en el bit 10
        b.objetivos({i: 1000 + i for i in ids}, velocidad=0)
        assert all(int.from_bytes(p.servos[i].mem[42:44], "little") == 1000 + i for i in ids)
        b.torque(ids, True)
        assert all(p.servos[i].mem[40] == 1 for i in ids)
        assert b.leer(3, 21, 1)[0][0] == 32
        b.escribir(4, 41, b"\x00")
        assert b.ping(7) and not b.ping(20)
        print(f"eco={eco}: OK")
    # Un servo mudo: el SYNC_READ devuelve 11 y el respaldo individual tampoco lo encuentra
    p = PuertoFalso(mudos={9})
    e = bus_con(p).leer_estados(ids)
    assert 9 not in e and len(e) == 11
    print("servo mudo: OK (11 de 12, el controlador para tras 3 ciclos)")
    print("bus_sts: todas las pruebas OK")


if __name__ == "__main__":
    bus_sts.time.sleep = lambda s: None
    main()
