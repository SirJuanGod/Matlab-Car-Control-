"""Protocolo serie con la estacion base ESP32 (code/C/README.md, seccion 2.1).

Sin dependencias de Qt, para poder probarlo aparte.

Telemetria (base -> PC, 100 Hz):
    $TEL,<theta>,<d_est>,<v_est>,<ax>,<u_fan>,<u_car>,<e_d>,<status>
Comando (PC -> base):
    $CMD,<theta_ref>,<en_motors>,<en_fan>,<ctrl_tipo>
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

# Controladores del lazo 1 (mismo numero que ctrl_tipo en init_parametros.m y en el firmware)
CONTROLADORES = {1: "PID", 2: "Adelanto-atraso", 3: "Realim. estados"}

CAMPOS_TEL = ("theta_deg", "d_cm", "v_ms", "ax_ms2", "u_fan", "u_car", "e_d_cm", "status")


@dataclass(frozen=True)
class Telemetria:
    theta_deg: float
    d_cm: float
    v_ms: float
    ax_ms2: float
    u_fan: float
    u_car: float
    e_d_cm: float
    status: int

    @property
    def d_ref_cm(self) -> float:
        """Consigna del lazo 2: e_d = d_est - d_ref."""
        return self.d_cm - self.e_d_cm

    @property
    def ventilador(self) -> bool:
        return bool(self.status & 1)

    @property
    def motores(self) -> bool:
        return bool(self.status & 2)

    @property
    def controlador(self) -> int:
        """Bits 2-3 del status: 1-3, o 0 con un firmware que no lo informa."""
        return (self.status >> 2) & 3

    @property
    def carro_enlazado(self) -> bool:
        """La base envia ceros en los campos del carro si no recibe nada por ESP-NOW."""
        return not (self.d_cm == 0 and self.v_ms == 0 and self.ax_ms2 == 0
                    and self.u_fan == 0 and self.u_car == 0 and self.e_d_cm == 0)


def parsear_tel(linea: str) -> Telemetria | None:
    """Devuelve la trama $TEL, o None si la linea es texto de arranque o esta incompleta."""
    linea = linea.strip()
    if not linea.startswith("$TEL,"):
        return None
    partes = linea[5:].split(",")
    if len(partes) != len(CAMPOS_TEL):
        return None
    try:
        v = [float(x) for x in partes]
    except ValueError:
        return None
    if any(x != x for x in v):  # NaN
        return None
    return Telemetria(*v[:7], status=int(v[7]))


def linea_cmd(theta_ref: float, motores: bool, ventilador: bool, ctrl_tipo: int) -> str:
    """Trama $CMD que parsea uart_matlab.c (sin el salto de linea)."""
    if not 0.0 <= theta_ref <= 90.0:
        raise ValueError("theta_ref fuera de [0, 90] deg")
    if ctrl_tipo not in CONTROLADORES:
        raise ValueError("ctrl_tipo debe ser 1, 2 o 3")
    return f"$CMD,{theta_ref:.2f},{int(motores)},{int(ventilador)},{ctrl_tipo}"


@dataclass
class Parametros:
    """Valores de init_parametros.m que usa la interfaz (con los de fabrica si no se encuentra)."""
    theta_ref_deg: float = 35.0
    ctrl_tipo: int = 1
    pwm_min: float = 10.0
    pwm_max: float = 90.0
    d_min: float = 0.05
    d_max: float = 0.25


def cargar_parametros(ruta: Path | None = None) -> Parametros:
    """Lee 'nombre = valor;' de init_parametros.m: una sola fuente de verdad con MATLAB."""
    p = Parametros()
    if ruta is None:
        ruta = Path(__file__).resolve().parent.parent / "MATLAB" / "init_parametros.m"
    try:
        texto = ruta.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return p
    for nombre in ("theta_ref_deg", "ctrl_tipo", "pwm_min", "pwm_max", "d_min", "d_max"):
        m = re.search(rf"^\s*{nombre}\s*=\s*([-+0-9.eE]+)\s*;", texto, re.MULTILINE)
        if m:
            tipo = type(getattr(p, nombre))
            try:
                setattr(p, nombre, tipo(float(m.group(1))))
            except ValueError:
                pass
    if p.ctrl_tipo not in CONTROLADORES:
        p.ctrl_tipo = 1
    return p
