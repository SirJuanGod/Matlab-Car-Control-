"""Interfaz en tiempo real con el hardware (estacion base ESP32 por UART), en Python con PySide6.

Equivale a code/MATLAB/gui_esp32.m. El control (cascada) corre en el ESP32 del carro: esta interfaz
solo lee la telemetria $TEL y envia la consigna $CMD (angulo, motores, ventilador y controlador del
lazo 1: PID, adelanto-atraso o realimentacion de estados; protocolo en code/C/README.md, 2.1).

* No envia nada hasta que el usuario cambia algo: al conectarse, las casillas y el controlador
  muestran lo que el carro esta haciendo de verdad.
* Reenvia la consigna cada segundo (abrir el puerto puede reiniciar la base).
* Cerrarla no detiene el sistema (para eso esta PARADA). Al desconectar o cerrar guarda los datos
  crudos en datos_esp32/ (CSV).

Uso:  python gui_esp32.py          (cierra antes 'idf.py monitor': el puerto no se comparte)
"""

from __future__ import annotations

import csv
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QIODevice, Qt, QTimer
from PySide6.QtGui import QFont
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout,
                               QGridLayout, QGroupBox, QHBoxLayout, QLabel, QMainWindow,
                               QMessageBox, QPushButton, QVBoxLayout, QWidget)

from protocolo import CAMPOS_TEL, CONTROLADORES, cargar_parametros, linea_cmd, parsear_tel

T_VENTANA = 30.0    # [s] historial visible en las graficas
T_SIN_DATOS = 0.5   # [s] sin tramas -> base desconectada
T_ASIENTO = 2.0     # [s] espera tras cambiar la consigna antes de medir el error estacionario
T_PROMEDIO = 1.0    # [s] ventana del promedio del error estacionario
TAU_SUAVE = 0.3     # [s] suavizado de las graficas (solo visual; el CSV guarda lo crudo)
N_DIEZMO = 4        # se dibuja 1 de cada N_DIEZMO tramas (100 Hz / 4 = 25 Hz)
BAUDIOS = 115200

AZUL, ROJO, NARANJA, VERDE = "#0072BD", "#CC1A1A", "#D9531F", "#008000"
CARPETA_DATOS = Path(__file__).resolve().parent / "datos_esp32"


def puertos_disponibles() -> list[str]:
    """Nombres que acepta QSerialPort: COM5 en Windows, /dev/ttyUSB0 en Linux.
    Primero los adaptadores USB (la placa ESP32); en Linux se omiten los ttyS* sin hardware."""
    usb, otros = [], []
    for info in QSerialPortInfo.availablePorts():
        nombre = info.portName() if sys.platform.startswith("win") else info.systemLocation()
        if info.hasVendorIdentifier():
            usb.append(nombre)
        elif sys.platform.startswith("win") or not info.portName().startswith("ttyS"):
            otros.append(nombre)
    return usb + otros


class VentanaESP32(QMainWindow):
    def __init__(self, carpeta_datos: Path = CARPETA_DATOS):
        super().__init__()
        self.p = cargar_parametros()
        self.carpeta_datos = Path(carpeta_datos)
        self.setWindowTitle("ESP32: compuerta + ventilador + carro (hardware)")
        self.resize(1250, 720)

        self.puerto = QSerialPort(self)
        self.puerto.readyRead.connect(self._leer_puerto)
        self.puerto.errorOccurred.connect(self._error_puerto)

        self.datos: list[tuple] = []          # [t, theta, d, v, ax, u_fan, u_car, e_d, status] crudos
        self.recientes: deque = deque()       # (t, theta, e_d) de los ultimos T_PROMEDIO s
        self.pwm_min_vista = float("inf")
        self.pwm_max_vista = float("-inf")
        self.t0 = time.monotonic()
        self.t_ultima = float("-inf")
        self.t_consigna = 0.0
        self.t_prev: float | None = None
        self.vs: np.ndarray | None = None     # [theta d u_fan u_car d_ref] suavizados
        self.usuario_actuo = False            # hasta que el usuario cambie algo se refleja el carro
        n_max = int(np.ceil(T_VENTANA * 100 / N_DIEZMO))
        self.hist = {k: deque(maxlen=n_max) for k in ("t", "th", "th_ref", "pwm", "d", "d_ref", "car")}

        self._construir()

        # Reenvio periodico de la consigna y vigilancia del enlace
        self.reloj = QTimer(self)
        self.reloj.setInterval(1000)
        self.reloj.timeout.connect(self._vigilar)

    # ------------------------------------------------------------------ interfaz
    def _construir(self):
        central = QWidget()
        self.setCentralWidget(central)
        raiz = QHBoxLayout(central)

        panel = QGroupBox("Conexion y consignas")
        panel.setFixedWidth(320)
        col = QVBoxLayout(panel)

        form = QFormLayout()
        self.cb_puerto = QComboBox()
        self.cb_puerto.setEditable(True)      # se puede escribir un puerto que no aparezca
        self.cb_puerto.addItems(puertos_disponibles())
        form.addRow("Puerto", self.cb_puerto)
        col.addLayout(form)

        self.bt_actualizar = QPushButton("Actualizar puertos")
        self.bt_actualizar.clicked.connect(self._actualizar_puertos)
        col.addWidget(self.bt_actualizar)
        self.bt_conectar = QPushButton("Conectar")
        self.bt_conectar.setFont(_negrita())
        self.bt_conectar.clicked.connect(self._on_conectar)
        col.addWidget(self.bt_conectar)

        form2 = QFormLayout()
        self.sp_theta = QDoubleSpinBox()
        self.sp_theta.setRange(0.0, 90.0)
        self.sp_theta.setDecimals(1)
        self.sp_theta.setSuffix(" deg")
        self.sp_theta.setValue(self.p.theta_ref_deg)
        self.sp_theta.setKeyboardTracking(False)   # envia al pulsar Enter, no en cada tecla
        self.sp_theta.valueChanged.connect(self._on_consigna)
        form2.addRow("Angulo ref.", self.sp_theta)
        self.cb_ctrl = QComboBox()
        for tipo, nombre in CONTROLADORES.items():
            self.cb_ctrl.addItem(nombre, tipo)
        self.cb_ctrl.setCurrentIndex(self.p.ctrl_tipo - 1)
        self.cb_ctrl.activated.connect(self._on_consigna)  # solo cambios del usuario
        form2.addRow("Controlador", self.cb_ctrl)
        col.addLayout(form2)

        # clicked (y no toggled): reflejar el estado del carro no cuenta como orden del usuario
        self.chk_mot = QCheckBox("Motores del carro")
        self.chk_mot.clicked.connect(self._on_consigna)
        col.addWidget(self.chk_mot)
        self.chk_fan = QCheckBox("Ventilador")
        self.chk_fan.clicked.connect(self._on_consigna)
        col.addWidget(self.chk_fan)
        self.bt_parada = QPushButton("PARADA")
        self.bt_parada.setFont(_negrita())
        self.bt_parada.setStyleSheet(f"background-color: {ROJO}; color: white; padding: 6px;")
        self.bt_parada.clicked.connect(self._on_parada)
        col.addWidget(self.bt_parada)

        self.lbl_con = self._etiqueta("Desconectado.")
        self.lbl_pwm = self._etiqueta("PWM enviado: -- %", color=AZUL, negrita=True, tam=13)
        self.lbl_pwm_x = self._etiqueta("min -- % | max -- %", color=AZUL)
        self.lbl_th = self._etiqueta("theta = -- deg")
        self.lbl_d = self._etiqueta("d (IMU) = -- cm | v = -- m/s")
        self.lbl_car = self._etiqueta("Carro: --")
        self.lbl_ee = self._etiqueta("Error estacionario: --", negrita=True)
        for lbl in (self.lbl_con, self.lbl_pwm, self.lbl_pwm_x, self.lbl_th, self.lbl_d,
                    self.lbl_car, self.lbl_ee):
            col.addWidget(lbl)
        self.bt_guardar = QPushButton("Guardar datos (CSV)")
        self.bt_guardar.clicked.connect(lambda: self.guardar(avisar=True))
        col.addWidget(self.bt_guardar)
        col.addStretch(1)
        raiz.addWidget(panel)

        # Graficas
        pg.setConfigOptions(antialias=True, background="w", foreground="k")
        rejilla = QGridLayout()
        self.g_th = self._grafica("Angulo de la compuerta θ", "θ [deg]", (0, 90))
        self.g_pwm = self._grafica("Senal PWM enviada al ventilador [%]", "PWM [%]", (0, 100))
        self.g_d = self._grafica("Distancia carro-compuerta d (IMU) y d_ref del lazo 2", "d [cm]",
                                 (self.p.d_min * 100, self.p.d_max * 100))
        self.g_car = self._grafica("Esfuerzo de los motores del carro [%]", "u_car [%]", (-100, 100))
        for i, g in enumerate((self.g_th, self.g_pwm, self.g_d, self.g_car)):
            rejilla.addWidget(g, i // 2, i % 2)
        raiz.addLayout(rejilla, 1)

        self.c_th = self.g_th.plot(pen=pg.mkPen(AZUL, width=2), name="θ")
        self.c_th_ref = self.g_th.plot(pen=pg.mkPen(ROJO, style=Qt.DashLine), name="θ_ref")
        self.c_pwm = self.g_pwm.plot(pen=pg.mkPen(AZUL, width=2))
        for lim in (self.p.pwm_min, self.p.pwm_max):
            self.g_pwm.addItem(pg.InfiniteLine(lim, angle=0, pen=pg.mkPen(ROJO, style=Qt.DashLine)))
        self.c_d = self.g_d.plot(pen=pg.mkPen("k", width=2), name="d (IMU)")
        self.c_d_ref = self.g_d.plot(pen=pg.mkPen(ROJO, style=Qt.DashLine), name="d_ref")
        self.c_car = self.g_car.plot(pen=pg.mkPen(NARANJA, width=2))

    def _grafica(self, titulo, ylab, ylim):
        g = pg.PlotWidget(title=titulo)
        g.showGrid(x=True, y=True, alpha=0.3)
        g.setLabel("left", ylab)
        g.setLabel("bottom", "t [s]")
        g.setYRange(*ylim, padding=0)
        g.setMouseEnabled(x=False, y=True)
        g.addLegend(offset=(5, 5))
        return g

    @staticmethod
    def _etiqueta(texto, color=None, negrita=False, tam=None):
        lbl = QLabel(texto)
        lbl.setWordWrap(True)
        estilo = []
        if color:
            estilo.append(f"color: {color};")
        if negrita:
            estilo.append("font-weight: bold;")
        if tam:
            estilo.append(f"font-size: {tam}pt;")
        lbl.setStyleSheet(" ".join(estilo))
        return lbl

    def _color(self, lbl: QLabel, color: str | None):
        base = [s for s in lbl.styleSheet().split(";") if s.strip() and not s.strip().startswith("color")]
        if color:
            base.append(f"color: {color}")
        lbl.setStyleSheet("; ".join(s.strip() for s in base) + (";" if base else ""))

    # ------------------------------------------------------------------ conexion
    def _actualizar_puertos(self):
        actual = self.cb_puerto.currentText()
        self.cb_puerto.clear()
        self.cb_puerto.addItems(puertos_disponibles())
        if actual:
            self.cb_puerto.setCurrentText(actual)

    def _on_conectar(self):
        if self.puerto.isOpen():
            self.desconectar()
            return
        nombre = self.cb_puerto.currentText().strip()
        if not nombre:
            QMessageBox.warning(self, "Sin puerto", "No hay ningun puerto seleccionado.")
            return
        self.conectar(nombre)

    def conectar(self, nombre: str) -> bool:
        self.puerto.setPortName(nombre)
        self.puerto.setBaudRate(BAUDIOS)
        if not self.puerto.open(QIODevice.ReadWrite):
            QMessageBox.critical(self, "No se pudo abrir el puerto",
                                 f"{nombre}: {self.puerto.errorString()}\n"
                                 "Revisa que no este abierto en 'idf.py monitor' u otro programa.")
            return False
        self.puerto.clear()
        self.cb_puerto.setCurrentText(nombre)
        self.bt_conectar.setText("Desconectar")
        self.cb_puerto.setEnabled(False)
        self.bt_actualizar.setEnabled(False)
        self.lbl_con.setText(f"Conectado a {nombre}. Esperando telemetria...")
        self._color(self.lbl_con, None)
        self.usuario_actuo = False            # conectar no cambia nada en el sistema
        self.reloj.start()
        return True

    def desconectar(self):
        self.reloj.stop()
        if self.puerto.isOpen():
            self.puerto.close()               # el sistema sigue con la ultima consigna
        self.bt_conectar.setText("Conectar")
        self.cb_puerto.setEnabled(True)
        self.bt_actualizar.setEnabled(True)
        ruta = self.guardar()
        self.lbl_con.setText("Desconectado." + (f" Datos en {ruta.name}." if ruta else ""))

    def _error_puerto(self, err):
        if err == QSerialPort.ResourceError and self.puerto.isOpen():   # cable desenchufado
            self.desconectar()
            self.lbl_con.setText("Se perdio el puerto: revisa el cable.")
            self._color(self.lbl_con, ROJO)

    def _leer_puerto(self):
        while self.puerto.canReadLine():
            linea = bytes(self.puerto.readLine()).decode("ascii", errors="ignore")
            self.procesar(linea)

    # ------------------------------------------------------------------ consignas
    def _on_parada(self):
        self.chk_mot.setChecked(False)
        self.chk_fan.setChecked(False)
        self._on_consigna()

    def _on_consigna(self, *_):
        self.t_consigna = self._ahora()       # el error estacionario se vuelve a medir desde aqui
        self.usuario_actuo = True
        self.enviar_cmd()

    def linea_cmd(self) -> str:
        return linea_cmd(self.sp_theta.value(), self.chk_mot.isChecked(), self.chk_fan.isChecked(),
                         int(self.cb_ctrl.currentData()))

    def enviar_cmd(self):
        if not self.puerto.isOpen():
            return
        if self.puerto.write((self.linea_cmd() + "\n").encode("ascii")) < 0:
            self.lbl_con.setText("No se pudo enviar: puerto desconectado.")
            self._color(self.lbl_con, ROJO)

    def _vigilar(self):
        if self.usuario_actuo:
            self.enviar_cmd()                 # si la base se reinicia, recupera la consigna
        if self._ahora() - self.t_ultima > T_SIN_DATOS:
            self.lbl_con.setText("Base sin datos: revise cable, puerto o reinicio del ESP32.")
            self._color(self.lbl_con, ROJO)

    # ------------------------------------------------------------------ telemetria
    def _ahora(self) -> float:
        return time.monotonic() - self.t0

    def procesar(self, linea: str, t: float | None = None):
        """Procesa una linea del puerto. t permite inyectar el tiempo en las pruebas."""
        tel = parsear_tel(linea)
        if tel is None:
            return                            # texto de arranque o linea incompleta
        if t is None:
            t = self._ahora()
        self.t_ultima = t
        self.datos.append((t, tel.theta_deg, tel.d_cm, tel.v_ms, tel.ax_ms2, tel.u_fan, tel.u_car,
                           tel.e_d_cm, tel.status))
        n = len(self.datos)

        # Suavizado exponencial de 1er orden con el dt real entre tramas (solo visual)
        crudo = np.array([tel.theta_deg, tel.d_cm, tel.u_fan, tel.u_car, tel.d_ref_cm])
        if self.vs is None or self.t_prev is None:
            self.vs = crudo
        else:
            dt = max(t - self.t_prev, 0.0)
            a = min(1.0, dt / (TAU_SUAVE + dt)) if dt > 0 else 0.0
            self.vs = self.vs + a * (crudo - self.vs)
        self.t_prev = t
        vs = self.vs
        theta_ref = self.sp_theta.value()

        if n % N_DIEZMO == 0:
            h = self.hist
            for k, v in (("t", t), ("th", vs[0]), ("th_ref", theta_ref), ("pwm", vs[2]),
                         ("d", vs[1]), ("d_ref", vs[4]), ("car", vs[3])):
                h[k].append(v)
            self._dibujar()

        self.pwm_min_vista = min(self.pwm_min_vista, tel.u_fan)
        self.pwm_max_vista = max(self.pwm_max_vista, tel.u_fan)
        sat = "  (SATURADO)" if tel.u_fan <= self.p.pwm_min or tel.u_fan >= self.p.pwm_max else ""
        self.lbl_pwm.setText(f"PWM enviado: {vs[2]:.1f} %{sat}")
        self.lbl_pwm_x.setText(f"min {self.pwm_min_vista:.1f} % | max {self.pwm_max_vista:.1f} %")
        self.lbl_th.setText(f"theta = {vs[0]:.2f} deg (ref {theta_ref:.1f}, error {theta_ref - vs[0]:.2f})")
        self.lbl_d.setText(f"d (IMU) = {vs[1]:.2f} cm | v = {tel.v_ms:.3f} m/s | u_car = {vs[3]:.1f} %")

        if not tel.carro_enlazado:
            self.lbl_car.setText("Carro: sin enlace ESP-NOW.")
            self._color(self.lbl_car, ROJO)
        else:
            onoff = ("apagado", "encendido")
            tipo = tel.controlador
            txt_ctrl = f" Control: {CONTROLADORES[tipo]}." if tipo in CONTROLADORES else ""
            self.lbl_car.setText(f"Carro: enlazado. Ventilador {onoff[tel.ventilador]}, "
                                 f"motores {onoff[tel.motores]}.{txt_ctrl}")
            self._color(self.lbl_car, VERDE)
            if not self.usuario_actuo:        # mostrar lo que el carro esta haciendo de verdad
                self.chk_fan.setChecked(tel.ventilador)
                self.chk_mot.setChecked(tel.motores)
                if tipo in CONTROLADORES:
                    self.cb_ctrl.setCurrentIndex(tipo - 1)

        # Error estacionario: promedio de la ultima ventana, con la consigna quieta T_ASIENTO
        self.recientes.append((t, tel.theta_deg, tel.e_d_cm))
        while self.recientes and self.recientes[0][0] < t - T_PROMEDIO:
            self.recientes.popleft()
        if t - self.t_consigna >= T_ASIENTO:
            th_m = np.mean([r[1] for r in self.recientes])
            ed_m = np.mean([r[2] for r in self.recientes])
            self.lbl_ee.setText(f"Error estacionario (prom. {T_PROMEDIO:.0f} s): "
                                f"theta {theta_ref - th_m:.3f} deg | d {ed_m:.2f} cm")
        else:
            self.lbl_ee.setText(f"Error estacionario: esperando {T_ASIENTO - (t - self.t_consigna):.1f} s "
                                "a que se asiente.")
        self.lbl_con.setText(f"Recibiendo: {n} tramas.")
        self._color(self.lbl_con, None)

    def _dibujar(self):
        h = self.hist
        t = np.fromiter(h["t"], float)
        self.c_th.setData(t, np.fromiter(h["th"], float))
        self.c_th_ref.setData(t, np.fromiter(h["th_ref"], float))
        self.c_pwm.setData(t, np.fromiter(h["pwm"], float))
        self.c_d.setData(t, np.fromiter(h["d"], float))
        self.c_d_ref.setData(t, np.fromiter(h["d_ref"], float))
        self.c_car.setData(t, np.fromiter(h["car"], float))
        if len(t):
            for g in (self.g_th, self.g_pwm, self.g_d, self.g_car):
                g.setXRange(max(0.0, t[-1] - T_VENTANA), max(T_VENTANA, t[-1]), padding=0)

    # ------------------------------------------------------------------ datos
    def guardar(self, avisar: bool = False) -> Path | None:
        """Guarda los datos crudos en un CSV nuevo. Devuelve la ruta, o None si no hay datos."""
        if not self.datos:
            if avisar:
                QMessageBox.information(self, "Sin datos", "Todavia no se ha recibido telemetria.")
            return None
        self.carpeta_datos.mkdir(parents=True, exist_ok=True)
        ruta = self.carpeta_datos / f"datos_esp32_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with ruta.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(("t",) + CAMPOS_TEL)
            w.writerows(self.datos)
        if avisar:
            QMessageBox.information(self, "Datos guardados", f"{len(self.datos)} tramas en:\n{ruta}")
        return ruta

    def closeEvent(self, ev):
        # No apaga nada: el sistema es independiente (para eso esta PARADA)
        if self.puerto.isOpen():
            self.desconectar()
        super().closeEvent(ev)


def _negrita() -> QFont:
    f = QFont()
    f.setBold(True)
    return f


def main():
    app = QApplication(sys.argv)
    ventana = VentanaESP32()
    ventana.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
