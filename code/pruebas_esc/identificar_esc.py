"""Identificacion del ventilador brushless (ESC) con la compuerta, para el modelo del lazo 1.

Usa el firmware de banco esp32_banco_esc (placa base con el potenciometro + senal del ESC).
El carro queda QUIETO a la distancia --d durante toda la prueba.

Experimentos:
  estatico   Escalera de potencia subiendo y bajando. En cada escalon se espera el equilibrio:
             m g l sin(theta) = tau_aero(u) (d0/d)^2  ->  curva de torque, zona muerta y friccion.
  escalones  Escalones de +-du alrededor de un punto de operacion. Se ajusta el modelo lineal
             theta/u = K wn^2 / ((s^2 + 2 zeta wn s + wn^2)(tau s + 1)) e^(-L s)
             ->  fan_tau, wn y zeta de la compuerta y la ganancia local.
  completo   estatico, elige el punto de operacion (--theta-op) y luego escalones.
  analizar   Repite el analisis de un CSV guardado (sin hardware).

Ejemplos:
  python identificar_esc.py completo --puerto /dev/ttyUSB0 --d 10 --u-max 40
  python identificar_esc.py analizar datos_esc/id_20261202_160000.csv
  python identificar_esc.py completo --simular          (planta simulada: probar sin hardware)

Al final imprime los valores para code/MATLAB/init_parametros.m y guarda CSV, JSON y graficas
en datos_esc/. Ctrl+C para el motor en cualquier momento (el firmware ademas lo para solo si deja
de recibir ordenes durante 0.5 s).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
INIT_M = AQUI.parent / "MATLAB" / "init_parametros.m"
G = 9.81
DT = 0.01                     # periodo de la telemetria del banco [s]
RETARDO_DISENO = 0.015        # [s] retardo que ya considera el diseno (100 Hz + un ciclo de ESP-NOW)
COLUMNAS = ("t", "estado", "pct", "us", "theta", "seg", "tipo")


# ============================================================================ parametros
@dataclass
class Fisicos:
    """Lo que no se identifica aqui (sale de init_parametros.m)."""
    m_g: float = 0.015
    l_c: float = 0.10
    J_g: float = 0.0002
    b_c: float = 0.0010
    d0: float = 0.10
    k_m: float = 0.00030
    fan_tau: float = 0.15


def cargar_fisicos(ruta: Path = INIT_M) -> Fisicos:
    f = Fisicos()
    try:
        texto = ruta.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return f
    for nombre in asdict(f):
        m = re.search(rf"^\s*{nombre}\s*=\s*([-+0-9.eE]+)\s*;", texto, re.MULTILINE)
        if m:
            setattr(f, nombre, float(m.group(1)))
    return f


# ============================================================================ experimentos
# Un programa es una lista de segmentos (tipo, potencia [%], duracion [s]).
# tipo: 'R' reposo/transicion (no se analiza), 'E' escalon estatico, 'D' escalones dinamicos.
Programa = list[tuple[str, float, float]]


def programa_estatico(u_ini: float, u_max: float, paso: float, t_escalon: float,
                      histeresis: bool = True) -> Programa:
    subida = list(np.arange(u_ini, u_max + 1e-9, paso))
    prog: Programa = [("R", 0.0, 3.0)]
    prog += [("E", float(u), t_escalon) for u in subida]
    if histeresis:
        prog += [("E", float(u), t_escalon) for u in subida[-2::-1]]
    prog.append(("R", 0.0, 2.0))
    return prog


def programa_escalones(u0: float, du: float, n: int, t: float) -> Programa:
    prog: Programa = [("R", u0, 6.0)]           # llegar al punto de operacion
    for _ in range(n):
        prog += [("D", u0 + du, t), ("D", u0, t), ("D", u0 - du, t), ("D", u0, t)]
    prog.append(("R", 0.0, 2.0))
    return prog


# ============================================================================ bancos
class Datos:
    def __init__(self):
        self.filas: list[tuple] = []

    def array(self) -> dict[str, np.ndarray]:
        a = np.array(self.filas, dtype=float).reshape(-1, len(COLUMNAS)) if self.filas else \
            np.zeros((0, len(COLUMNAS)))
        out = {c: a[:, i] for i, c in enumerate(COLUMNAS)}
        out["tipo_txt"] = np.array([chr(int(x)) for x in out["tipo"]]) if len(a) else np.array([])
        return out


class BancoSerie:
    """Banco real por el puerto USB de la placa (firmware esp32_banco_esc)."""

    def __init__(self, puerto: str, baudios: int = 115200):
        import serial  # pyserial: solo hace falta con hardware
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = puerto, baudios, 0.05
        self.ser.dtr = False                    # evita (en la mayoria de placas) el reinicio al abrir
        self.ser.rts = False
        self.ser.open()
        self.pedido = 0.0
        self.ultimo: tuple | None = None        # (t, estado, pct, us, theta)
        self.registro: Datos | None = None
        self.seg, self.tipo = -1, "R"
        self._vivo = True
        self._lock = threading.Lock()
        threading.Thread(target=self._leer, daemon=True).start()
        threading.Thread(target=self._mantener, daemon=True).start()

    def _leer(self):
        buf = b""
        while self._vivo:
            try:
                buf += self.ser.read(256)
            except Exception:
                break
            while b"\n" in buf:
                linea, buf = buf.split(b"\n", 1)
                tr = parsear_id(linea.decode("ascii", errors="ignore"))
                if tr is None:
                    continue
                with self._lock:
                    self.ultimo = tr
                    if self.registro is not None:
                        self.registro.filas.append(tr + (self.seg, ord(self.tipo)))

    def _mantener(self):
        while self._vivo:                       # el firmware para el motor sin ordenes en 0.5 s
            self._enviar(f"$ESC,{self.pedido:.2f}")
            time.sleep(0.1)

    def _enviar(self, txt: str):
        try:
            self.ser.write((txt + "\n").encode("ascii"))
        except Exception:
            pass

    def esperar_armado(self, t_max: float = 15.0):
        t0 = time.time()
        while time.time() - t0 < t_max:
            if self.ultimo is not None:
                if self.ultimo[1] == 2:
                    raise RuntimeError("El banco esta en MODO_CALIBRACION: ponlo en 0 y vuelve a cargar.")
                if self.ultimo[1] in (1, 3):
                    return
            time.sleep(0.05)
        raise RuntimeError("No llega telemetria $ID del banco: revisa el puerto y el firmware.")

    def ejecutar(self, prog: Programa, theta_lim: float = 85.0, verbose: bool = True) -> Datos:
        self.esperar_armado()
        datos = Datos()
        with self._lock:
            self.registro = datos
        u_tope, u_ant = float("inf"), float("-inf")
        try:
            for i, (tipo, u, dur) in enumerate(prog):
                if tipo == "E" and u >= u_tope:
                    continue                    # subida cortada: se pasa a la bajada
                sube, u_ant = tipo == "E" and u > u_ant, u
                self.seg, self.tipo, self.pedido = i, tipo, u
                if verbose:
                    print(f"  [{i + 1}/{len(prog)}] {tipo} {u:5.1f} % durante {dur:.1f} s", flush=True)
                t_fin = time.time() + dur
                while time.time() < t_fin:
                    time.sleep(0.02)
                    if sube and self.ultimo and self.ultimo[4] > theta_lim:
                        print(f"  theta > {theta_lim:.0f} deg: se corta la subida y se baja.")
                        u_tope = u
                        break
        finally:
            self.pedido = 0.0
            self._enviar("$STOP")
            with self._lock:
                self.registro = None
        return datos

    def cerrar(self):
        self.pedido = 0.0
        self._enviar("$STOP")
        time.sleep(0.15)
        self._vivo = False
        self.ser.close()


@dataclass
class PlantaSimulada:
    """Compuerta no lineal + ventilador brushless, para probar el identificador sin hardware."""
    fis: Fisicos = field(default_factory=Fisicos)
    d: float = 0.10
    u_muerta: float = 6.0       # [%] zona muerta del ESC
    a2: float = 1.8e-5          # [N m/%^2] torque a d0 = a2 (u-u0)^2 + a1 (u-u0)
    a1: float = 1.0e-4          # [N m/%]
    tau: float = 0.08           # [s] motor
    retardo: float = 0.02       # [s] ESC a 50 Hz + filtro del angulo
    tau_f: float = 1.0e-4       # [N m] friccion de Coulomb del pivote
    ruido: float = 0.05         # [deg]
    semilla: int = 1

    def torque(self, v):
        x = np.maximum(np.asarray(v, float) - self.u_muerta, 0.0)
        return (self.a2 * x ** 2 + self.a1 * x) * (self.fis.d0 / self.d) ** 2

    def ejecutar(self, prog: Programa, theta_lim: float = 85.0, verbose: bool = False) -> Datos:
        f, rng = self.fis, np.random.default_rng(self.semilla)
        datos, sub = Datos(), 10
        h = DT / sub
        th = om = v = 0.0
        cola = [0.0] * max(1, int(round(self.retardo / DT)))
        t = 0.0
        u_tope, u_ant = float("inf"), float("-inf")
        for i, (tipo, u, dur) in enumerate(prog):
            if tipo == "E" and u >= u_tope:
                continue
            sube, u_ant = tipo == "E" and u > u_ant, u
            for _ in range(int(round(dur / DT))):
                cola.append(u)
                u_ap = cola.pop(0)
                for _ in range(sub):
                    v += h * (u_ap - v) / self.tau
                    acc = (float(self.torque(v)) - f.m_g * G * f.l_c * math.sin(th) - f.b_c * om
                           - self.tau_f * math.tanh(50 * om)) / f.J_g
                    om += h * acc
                    th += h * om
                    if th <= 0 and om < 0:
                        th, om = 0.0, 0.0
                    if th >= math.pi / 2 and om > 0:
                        th, om = math.pi / 2, 0.0
                med = math.degrees(th) + rng.normal(0, self.ruido)
                datos.filas.append((t, 1, u, 1000 + 10 * u, med, i, ord(tipo)))
                t += DT
                if sube and math.degrees(th) > theta_lim:
                    u_tope = u
                    break
        return datos


def parsear_id(linea: str):
    """$ID,<t_ms>,<estado>,<pct>,<us>,<theta> -> (t_s, estado, pct, us, theta) o None."""
    linea = linea.strip()
    if not linea.startswith("$ID,"):
        return None
    p = linea[4:].split(",")
    if len(p) != 5:
        return None
    try:
        v = [float(x) for x in p]
    except ValueError:
        return None
    if any(math.isnan(x) for x in v):
        return None
    return (v[0] / 1000.0, int(v[1]), v[2], v[3], v[4])


# ============================================================================ analisis
@dataclass
class ResultadoEstatico:
    u: list            # potencia de cada escalon [%]
    theta: list        # angulo de equilibrio [deg]
    subiendo: list     # True en la subida, False en la bajada
    torque_d0: list    # torque aerodinamico llevado a d0 [N m]
    u_muerta: float    # [%] potencia a la que la compuerta empieza a moverse
    a2: float          # torque_d0 = a2 (u - u_muerta)^2 + a1 (u - u_muerta)
    a1: float
    tau_f: float       # [N m] friccion estimada con la histeresis subida/bajada (nan sin bajada)
    rms: float         # [N m] error del ajuste

    def torque(self, u):
        x = np.maximum(np.asarray(u, float) - self.u_muerta, 0.0)
        return self.a2 * x ** 2 + self.a1 * x

    def du_para(self, dtheta_deg: float, theta_deg: float, fis: Fisicos, d: float) -> float:
        """Escalon de potencia que mueve la compuerta ~dtheta_deg alrededor de theta_deg."""
        u = self.u_para_theta(theta_deg, fis, d)
        pend = (2 * self.a2 * (u - self.u_muerta) + self.a1) * (fis.d0 / d) ** 2      # N m / %
        k = math.degrees(pend / (fis.m_g * G * fis.l_c * math.cos(math.radians(theta_deg))))
        return dtheta_deg / k if k > 0 else 1.0

    def u_para_theta(self, theta_deg: float, fis: Fisicos, d: float) -> float:
        """Potencia de equilibrio para un angulo (inversa de la curva ajustada)."""
        T = fis.m_g * G * fis.l_c * math.sin(math.radians(theta_deg)) / (fis.d0 / d) ** 2
        if self.a2 > 1e-12:
            x = (-self.a1 + math.sqrt(self.a1 ** 2 + 4 * self.a2 * T)) / (2 * self.a2)
        else:
            x = T / self.a1
        return self.u_muerta + x


def analizar_estatico(dat: dict, fis: Fisicos, d: float, t_prom: float = 1.5) -> ResultadoEstatico:
    us, ths, sub = [], [], []
    segs = [s for s in np.unique(dat["seg"]) if (dat["tipo_txt"][dat["seg"] == s] == "E").all()]
    u_prev = -1.0
    dur_max = max((np.ptp(dat["t"][dat["seg"] == s]) for s in segs), default=0.0)
    for s in segs:
        m = dat["seg"] == s
        t = dat["t"][m]
        ult = t >= t[-1] - t_prom
        if ult.sum() < 10 or np.ptp(t) < 0.9 * dur_max:
            continue                            # escalon cortado (theta_lim): no llego al equilibrio
        u = float(np.median(dat["pct"][m][ult]))
        us.append(u)
        ths.append(float(np.mean(dat["theta"][m][ult])))
        sub.append(u > u_prev)                  # el escalon repetido en el tope ya es bajada
        u_prev = u
    if len(us) < 4:
        raise ValueError("Hacen falta al menos 4 escalones estaticos con datos.")
    u = np.array(us)
    th = np.array(ths)
    sube = np.array(sub)
    # Solo la parte util: lejos de los topes mecanicos (0 y 90 deg)
    util = (th > 2.0) & (th < 85.0)
    Td0 = fis.m_g * G * fis.l_c * np.sin(np.radians(th)) / (fis.d0 / d) ** 2

    # Friccion: a la misma potencia, al subir el angulo queda mas bajo que al bajar
    tau_f = float("nan")
    if (~sube).any():
        dif = []
        for ui in np.unique(u[util]):
            a, b = Td0[util & sube & (u == ui)], Td0[util & ~sube & (u == ui)]
            if len(a) and len(b):
                dif.append((b.mean() - a.mean()) / 2 * (fis.d0 / d) ** 2)
        if dif:
            tau_f = float(max(np.mean(dif), 0.0))

    # Ajuste torque = a2 x^2 + a1 x, x = u - u0, buscando u0 en una rejilla
    uu, TT = u[util], Td0[util]
    if len(uu) < 3:
        raise ValueError("Menos de 3 escalones entre 2 y 85 deg: ajusta --u-ini/--u-max/--paso.")
    mejor = None
    for u0 in np.arange(0.0, uu.min() + 1e-9, 0.1):
        x = uu - u0
        A = np.column_stack([x ** 2, x])
        coef = _mc_no_negativos(A, TT)
        err = float(np.sqrt(np.mean((A @ coef - TT) ** 2)))
        if mejor is None or err < mejor[0]:
            mejor = (err, u0, coef)
    err, u0, (a2, a1) = mejor
    return ResultadoEstatico(u.tolist(), th.tolist(), sube.tolist(), Td0.tolist(), float(u0),
                             float(a2), float(a1), tau_f, err)


def _mc_no_negativos(A: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Minimos cuadrados con coeficientes >= 0 (dos columnas: se prueban las combinaciones)."""
    coef, *_ = np.linalg.lstsq(A, b, rcond=None)
    if (coef >= 0).all():
        return coef
    mejor, mejor_err = np.zeros(A.shape[1]), float(b @ b)
    for j in range(A.shape[1]):
        c = np.zeros(A.shape[1])
        c[j] = max(float(A[:, j] @ b) / max(float(A[:, j] @ A[:, j]), 1e-30), 0.0)
        e = float(np.sum((A @ c - b) ** 2))
        if e < mejor_err:
            mejor, mejor_err = c, e
    return mejor


@dataclass
class ResultadoDinamico:
    u0: float
    theta_op: float
    tau: float         # [s] constante de tiempo del motor
    wn: float          # [rad/s] compuerta
    zeta: float
    K: float           # [deg/%] ganancia estatica local
    retardo: float     # [s]
    vaf: float         # [%] varianza explicada


def _simular_lote(du: np.ndarray, tau, wn, ze, n_ret: int, sub: int = 2) -> np.ndarray:
    """Respuesta (ganancia 1) de K wn^2/((s^2+2 ze wn s+wn^2)(tau s+1)) para un lote de candidatos."""
    h = DT / sub
    v = np.zeros_like(tau)
    x = np.zeros_like(tau)
    w = np.zeros_like(tau)
    y = np.empty((len(du),) + tau.shape)
    ent = np.concatenate([np.zeros(n_ret), du])[:len(du)]
    for k, uk in enumerate(ent):
        for _ in range(sub):                       # Euler semi-implicito con subpasos
            v += h * (uk - v) / tau
            w += h * (wn ** 2 * (v - x) - 2 * ze * wn * w)
            x += h * w
        y[k] = x
    return y


def analizar_dinamico(dat: dict) -> ResultadoDinamico:
    m = dat["tipo_txt"] == "D"
    if m.sum() < 200:
        raise ValueError("No hay datos de escalones dinamicos.")
    i0 = np.argmax(m)
    # Referencia: el final del reposo previo (ya en el punto de operacion)
    pre = slice(max(0, i0 - 100), i0)
    u_op = float(np.median(dat["pct"][pre]))
    th_op = float(np.mean(dat["theta"][pre]))
    du = dat["pct"][i0:][m[i0:]] - u_op
    y = dat["theta"][i0:][m[i0:]] - th_op
    yy = float(y @ y)

    def mejor_de(tau, wn, ze, rets):
        res = None
        for r in rets:
            s = _simular_lote(du, tau, wn, ze, r)
            sy = np.tensordot(y, s, axes=(0, 0))
            ss = np.einsum("k...,k...->...", s, s)
            K = sy / np.maximum(ss, 1e-12)
            J = yy - sy * K
            i = np.unravel_index(np.argmin(J), J.shape)
            if res is None or J[i] < res[0]:
                res = (float(J[i]), float(tau[i]), float(wn[i]), float(ze[i]), float(K[i]), r)
        return res

    # Rejilla gruesa y luego fina alrededor del mejor
    T, W, Z = np.meshgrid(np.geomspace(0.01, 0.6, 16), np.geomspace(2, 25, 20),
                          np.geomspace(0.03, 1.5, 16), indexing="ij")
    J, tau, wn, ze, K, r = mejor_de(T, W, Z, range(0, 6))
    for _ in range(2):
        T, W, Z = np.meshgrid(tau * np.geomspace(0.7, 1.4, 9), wn * np.geomspace(0.85, 1.18, 9),
                              ze * np.geomspace(0.7, 1.4, 9), indexing="ij")
        J, tau, wn, ze, K, r = mejor_de(T, W, Z, sorted({max(0, r - 1), r, r + 1}))
    vaf = 100.0 * (1.0 - J / yy) if yy > 0 else 0.0
    return ResultadoDinamico(u_op, th_op, tau, wn, ze, K, r * DT, vaf)


def propuesta(est: ResultadoEstatico | None, din: ResultadoDinamico | None, fis: Fisicos, d: float,
              u_max: float) -> dict:
    """Valores para init_parametros.m en la forma del modelo: tau = k_m v_fan (d0/d)^2."""
    p: dict = {}
    if est is not None:
        p["pwm_min"] = math.ceil(est.u_muerta + 1.0)   # por debajo el motor se para (rearranque lento)
        p["pwm_max"] = float(u_max)
        if est.tau_f > 0:
            p["tau_f"] = est.tau_f
    if din is not None:
        # El diseno ya cuenta con RETARDO_DISENO; el retardo que sobre se carga al motor (conservador)
        p["fan_tau"] = din.tau + max(0.0, din.retardo - RETARDO_DISENO)
        cos_op = math.cos(math.radians(din.theta_op))
        mgl = fis.m_g * G * fis.l_c
        # K [deg/%] = k_v / (m g l cos(theta)) en rad  ->  k_m = K mgl cos / (d0/d)^2
        p["k_m"] = math.radians(din.K) * mgl * cos_op / (fis.d0 / d) ** 2
        p["J_g"] = mgl * cos_op / din.wn ** 2
        p["b_c"] = 2 * din.zeta * din.wn * p["J_g"]
    elif est is not None:
        u_op = est.u_para_theta(35.0, fis, d)
        p["k_m"] = 2 * est.a2 * (u_op - est.u_muerta) + est.a1  # pendiente local a 35 deg
    return p


# ============================================================================ salida
def guardar_csv(dat: Datos, ruta: Path, meta: dict):
    ruta.parent.mkdir(parents=True, exist_ok=True)
    with ruta.open("w", newline="", encoding="utf-8") as f:
        f.write("# " + json.dumps(meta) + "\n")
        w = csv.writer(f)
        w.writerow(COLUMNAS)
        for fila in dat.filas:
            w.writerow(fila[:-1] + (chr(int(fila[-1])),))


def leer_csv(ruta: Path) -> tuple[dict, dict]:
    with ruta.open(encoding="utf-8") as f:
        primera = f.readline()
        meta = json.loads(primera[1:]) if primera.startswith("#") else {}
        if not primera.startswith("#"):
            f.seek(0)
        filas = list(csv.DictReader(f))
    d = Datos()
    d.filas = [(float(r["t"]), float(r["estado"]), float(r["pct"]), float(r["us"]), float(r["theta"]),
                float(r["seg"]), ord(r["tipo"])) for r in filas]
    return d.array(), meta


def informe(est, din, prop, fis: Fisicos, d: float) -> str:
    L = [f"\n===== IDENTIFICACION DEL VENTILADOR BRUSHLESS (d = {d * 100:.1f} cm) ====="]
    if est is not None:
        L += ["-- Estatico (equilibrios) --",
              "   u [%]  theta [deg]  " + "  ".join(f"{u:5.1f}/{t:5.1f}{'' if s else 'v'}"
                                                   for u, t, s in zip(est.u, est.theta, est.subiendo)),
              f"   Zona muerta: la compuerta se mueve desde u = {est.u_muerta:.1f} %",
              f"   Torque a d0: {est.a2:.3e} (u-{est.u_muerta:.1f})^2 + {est.a1:.3e} (u-{est.u_muerta:.1f})"
              f"  [N m]   (error rms {est.rms:.1e})",
              f"   Potencia para 35 deg a esta d: {est.u_para_theta(35, fis, d):.1f} %"]
        if not math.isnan(est.tau_f):
            L.append(f"   Friccion del pivote (histeresis subida/bajada): tau_f = {est.tau_f:.1e} N m")
    if din is not None:
        L += ["-- Escalones (modelo lineal en el punto de operacion) --",
              f"   Punto: u = {din.u0:.1f} %, theta = {din.theta_op:.1f} deg",
              f"   tau motor = {din.tau * 1000:.0f} ms | wn = {din.wn:.2f} rad/s | zeta = {din.zeta:.3f}"
              f" | K = {din.K:.3f} deg/% | retardo = {din.retardo * 1000:.0f} ms",
              f"   fan_tau propuesto = tau + (retardo - {RETARDO_DISENO * 1000:.0f} ms que ya considera el diseno)"
              f" = {(din.tau + max(0.0, din.retardo - RETARDO_DISENO)) * 1000:.0f} ms",
              f"   Ajuste: {din.vaf:.1f} % de la varianza explicada"
              + ("" if din.vaf > 85 else "  (BAJO: repite con --du mayor o mas escalones)")]
    L += ["-- Para code/MATLAB/init_parametros.m (actual entre parentesis) --"]
    actuales = asdict(fis) | {"pwm_min": 10.0, "pwm_max": 90.0, "tau_f": 0.0001}
    fmt = {"fan_tau": "{:.3f}", "k_m": "{:.3e}", "J_g": "{:.3e}", "b_c": "{:.3e}", "tau_f": "{:.1e}",
           "pwm_min": "{:.1f}", "pwm_max": "{:.1f}"}
    for k, v in prop.items():
        L.append(f"   {k:8s} = {fmt[k].format(v)};   % ({actuales.get(k, float('nan')):.4g})")
    L += ["   k_m es la pendiente LOCAL (el brushless no es lineal): vale cerca del punto de operacion.",
          "   J_g y b_c salen de wn y zeta: usalos si difieren mucho de los actuales.",
          "   Despues: diseno_controladores, pid_cascada y exportar_pid_c para regenerar pid_params.h."]
    return "\n".join(L)


def graficar(dat: dict, est, din, ruta: Path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    n = 1 + (est is not None) + (din is not None)
    fig, ax = plt.subplots(n, 1, figsize=(10, 3.2 * n))
    ax = np.atleast_1d(ax)
    a = ax[0]
    a.plot(dat["t"], dat["theta"], label="theta [deg]")
    a.plot(dat["t"], dat["pct"], label="potencia [%]")
    a.set_xlabel("t [s]")
    a.legend()
    a.grid(alpha=.3)
    a.set_title("Datos del banco")
    k = 1
    if est is not None:
        a = ax[k]
        k += 1
        u = np.array(est.u)
        s = np.array(est.subiendo)
        a.plot(u[s], np.array(est.torque_d0)[s] * 1e3, "o", label="subida")
        a.plot(u[~s], np.array(est.torque_d0)[~s] * 1e3, "s", mfc="none", label="bajada")
        ug = np.linspace(0, u.max(), 200)
        a.plot(ug, est.torque(ug) * 1e3, "-", label="ajuste")
        a.set_xlabel("u [%]")
        a.set_ylabel("torque a d0 [mN m]")
        a.legend()
        a.grid(alpha=.3)
        a.set_title("Curva estatica")
    if din is not None:
        a = ax[k]
        m = dat["tipo_txt"] == "D"
        i0 = np.argmax(m)
        du = dat["pct"][i0:][m[i0:]] - din.u0
        s = _simular_lote(du, np.array(din.tau), np.array(din.wn), np.array(din.zeta),
                          int(round(din.retardo / DT)))
        t = dat["t"][i0:][m[i0:]]
        a.plot(t, dat["theta"][i0:][m[i0:]], label="medido")
        a.plot(t, din.theta_op + din.K * s, "--", label="modelo")
        a.set_xlabel("t [s]")
        a.set_ylabel("theta [deg]")
        a.legend()
        a.grid(alpha=.3)
        a.set_title(f"Escalones: tau={din.tau * 1e3:.0f} ms, wn={din.wn:.1f}, zeta={din.zeta:.2f}")
    fig.tight_layout()
    fig.savefig(ruta, dpi=110)
    plt.close(fig)
    return ruta


# ============================================================================ principal
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("modo", choices=("estatico", "escalones", "completo", "analizar"))
    ap.add_argument("csv", nargs="?", help="archivo para 'analizar'")
    ap.add_argument("--puerto", help="COM5, /dev/ttyUSB0...")
    ap.add_argument("--simular", action="store_true", help="planta simulada en lugar del banco")
    ap.add_argument("--d", type=float, default=10.0, help="distancia carro-compuerta [cm]")
    ap.add_argument("--u-ini", type=float, default=0.0)
    ap.add_argument("--u-max", type=float, default=40.0, help="potencia maxima del barrido [%%]")
    ap.add_argument("--paso", type=float, default=2.0)
    ap.add_argument("--t-escalon", type=float, default=4.0)
    ap.add_argument("--sin-histeresis", action="store_true", help="no repetir la escalera bajando")
    ap.add_argument("--theta-op", type=float, default=35.0, help="angulo del punto de operacion [deg]")
    ap.add_argument("--u0", type=float, help="potencia del punto de operacion (escalones)")
    ap.add_argument("--du", type=float, help="escalon de potencia [%%] (por defecto: el que mueve ~5 deg)")
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--t", type=float, default=3.0, help="duracion de cada escalon dinamico [s]")
    ap.add_argument("--salida", type=Path, default=AQUI / "datos_esc")
    a = ap.parse_args(argv)

    fis = cargar_fisicos()
    sello = datetime.now().strftime("%Y%m%d_%H%M%S")
    a.salida.mkdir(parents=True, exist_ok=True)

    if a.modo == "analizar":
        if not a.csv:
            ap.error("analizar necesita el archivo CSV")
        dat, meta = leer_csv(Path(a.csv))
        d = meta.get("d_cm", a.d) / 100
        u_max = meta.get("u_max", a.u_max)
    else:
        d, u_max = a.d / 100, a.u_max
        if a.simular:
            banco = PlantaSimulada(fis=fis, d=d)
        elif a.puerto:
            banco = BancoSerie(a.puerto)
        else:
            ap.error("indica --puerto (o --simular)")
        datos = Datos()
        try:
            if a.modo in ("estatico", "completo"):
                print("Barrido estatico...")
                datos.filas += banco.ejecutar(programa_estatico(a.u_ini, a.u_max, a.paso, a.t_escalon,
                                                                not a.sin_histeresis)).filas
            u0, du = a.u0, a.du
            if a.modo == "completo":
                e0 = analizar_estatico(datos.array(), fis, d)
                if u0 is None:
                    u0 = e0.u_para_theta(a.theta_op, fis, d)
                if du is None:
                    du = round(max(0.5, e0.du_para(5.0, a.theta_op, fis, d)), 1)
                print(f"Punto de operacion: {u0:.1f} % para {a.theta_op:.0f} deg; escalones de +-{du} %")
            if du is None:
                du = 1.5
            if a.modo in ("escalones", "completo"):
                if u0 is None:
                    ap.error("escalones necesita --u0")
                if u0 + du > a.u_max:
                    ap.error(f"u0 + du = {u0 + du:.1f} % supera --u-max")
                print("Escalones...")
                off = len(np.unique([f[5] for f in datos.filas]))
                nuevos = banco.ejecutar(programa_escalones(u0, du, a.n, a.t)).filas
                t_off = datos.filas[-1][0] + DT if datos.filas else 0.0
                t_base = nuevos[0][0] if nuevos else 0.0
                datos.filas += [(f[0] - t_base + t_off,) + f[1:5] + (f[5] + off, f[6]) for f in nuevos]
        except KeyboardInterrupt:
            print("\nInterrumpido: motor parado.")
        finally:
            if isinstance(banco, BancoSerie):
                banco.cerrar()
        ruta_csv = a.salida / f"id_{sello}.csv"
        guardar_csv(datos, ruta_csv, {"d_cm": d * 100, "u_max": u_max, "simulado": a.simular})
        print(f"Datos crudos: {ruta_csv}")
        dat = datos.array()

    est = din = None
    if (dat["tipo_txt"] == "E").any():
        try:
            est = analizar_estatico(dat, fis, d)
        except ValueError as e:
            print("Estatico:", e)
    if (dat["tipo_txt"] == "D").any():
        try:
            din = analizar_dinamico(dat)
        except ValueError as e:
            print("Escalones:", e)
    if est is None and din is None:
        print("No hay nada que analizar.")
        return None
    prop = propuesta(est, din, fis, d, u_max)
    print(informe(est, din, prop, fis, d))
    res = {"d_cm": d * 100, "estatico": asdict(est) if est else None,
           "dinamico": asdict(din) if din else None, "init_parametros": prop}
    (a.salida / f"id_{sello}.json").write_text(json.dumps(res, indent=2))
    png = graficar(dat, est, din, a.salida / f"id_{sello}.png")
    print(f"Resultados: {a.salida / f'id_{sello}.json'}" + (f" y {png.name}" if png else ""))
    return res


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        sys.exit(f"Error: {e}")
