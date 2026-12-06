"""Politica ONNX y conversiones entre pasos de servo y radianes del modelo.

Observacion (47), igual que en mjlab (src/tasks/velocity/velocity_env_cfg.py, actor):
  base_ang_vel(3) projected_gravity(3) command(3) phase(2) joint_pos_rel(12)
  joint_vel(12) last_action(12)
Accion (12): objetivo = pose_home + action_scale * accion  [rad]
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

PERIODO_MARCHA = 0.5  # s, GAIT_PERIOD de env_cfgs.py (no viene en el ONNX)
DT_POLITICA = 0.02  # 50 Hz
PASO_RAD = 2 * math.pi / 4096
CENTRO = 2048
OBS_ESPERADAS = "base_ang_vel,projected_gravity,command,phase,joint_pos,joint_vel,actions"


class Politica:
    def __init__(self, ruta: str | Path):
        import onnxruntime as ort

        opciones = ort.SessionOptions()
        opciones.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(str(ruta), opciones, providers=["CPUExecutionProvider"])
        meta = self.sess.get_modelmeta().custom_metadata_map
        if meta.get("observation_names") != OBS_ESPERADAS:
            raise ValueError(f"{ruta}: observaciones inesperadas {meta.get('observation_names')}")
        self.nombres = meta["joint_names"].split(",")
        self.home = np.array([float(v) for v in meta["default_joint_pos"].split(",")])
        self.escala = float(meta["action_scale"])
        self.entrada = self.sess.get_inputs()[0].name
        if self.sess.get_inputs()[0].shape[-1] != 47 or len(self.nombres) != 12:
            raise ValueError(f"{ruta}: se esperaban 47 observaciones y 12 articulaciones")

    @staticmethod
    def fase(paso: int, cmd: np.ndarray) -> np.ndarray:
        if np.linalg.norm(cmd) < 0.1:  # de pie: la fase se apaga (mdp.phase)
            return np.zeros(2)
        f = (paso * DT_POLITICA) % PERIODO_MARCHA / PERIODO_MARCHA
        return np.array([math.sin(2 * math.pi * f), math.cos(2 * math.pi * f)])

    def observacion(self, gyro, gravedad, cmd, paso, q, qd, ultima_accion) -> np.ndarray:
        return np.concatenate([
            gyro, gravedad, cmd, self.fase(paso, cmd), q - self.home, qd, ultima_accion,
        ]).astype(np.float32)[None]

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        return self.sess.run(None, {self.entrada: obs})[0][0].astype(float)

    def objetivo(self, accion: np.ndarray) -> np.ndarray:
        return self.home + self.escala * accion


class Articulaciones:
    """Servo <-> articulacion del modelo, en el orden de la politica.

    rad_modelo = signo * (pasos - 2048) * 2*pi/4096   (mapa_articulaciones.json)
    """

    def __init__(self, mapa: str | Path, nombres: list[str]):
        servos = json.loads(Path(mapa).read_text(encoding="utf-8"))["servos"]
        por_nombre = {s["articulacion"]: (int(i), s) for i, s in servos.items()}
        faltan = [n for n in nombres if n not in por_nombre]
        if faltan:
            raise ValueError(f"{mapa}: faltan articulaciones {faltan}")
        self.nombres = nombres
        self.ids = [por_nombre[n][0] for n in nombres]
        self.signo = np.array([por_nombre[n][1]["signo"] for n in nombres], float)
        topes = np.array([sorted(por_nombre[n][1]["tope_pasos"]) for n in nombres], float)
        self.tope_min, self.tope_max = topes[:, 0], topes[:, 1]
        if len(set(self.ids)) != 12:
            raise ValueError(f"{mapa}: IDs repetidos {self.ids}")

    def a_rad(self, pasos: np.ndarray) -> np.ndarray:
        return self.signo * (np.asarray(pasos, float) - CENTRO) * PASO_RAD

    def vel_a_rad(self, pasos_s: np.ndarray) -> np.ndarray:
        return self.signo * np.asarray(pasos_s, float) * PASO_RAD

    def a_pasos(self, rad: np.ndarray) -> np.ndarray:
        """Objetivo en pasos, recortado a los topes de la EEPROM."""
        p = CENTRO + self.signo * np.asarray(rad, float) / PASO_RAD
        return np.clip(np.rint(p), self.tope_min, self.tope_max).astype(int)

    def fuera_de_topes(self, rad: np.ndarray) -> list[str]:
        p = CENTRO + self.signo * np.asarray(rad, float) / PASO_RAD
        return [n for n, v, lo, hi in zip(self.nombres, p, self.tope_min, self.tope_max) if not lo <= v <= hi]
