"""Pruebas de la interfaz Python (equivalen a code/MATLAB/test_gui_esp32.m).

    pytest code/Python          (sin pantalla: QT_QPA_PLATFORM=offscreen se pone solo)
"""

import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent))

import pytest
from PySide6.QtWidgets import QApplication

from protocolo import cargar_parametros, linea_cmd, parsear_tel


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def ventana(app, tmp_path, monkeypatch):
    import gui_esp32
    monkeypatch.setattr(gui_esp32.QMessageBox, "information", lambda *a, **k: None)
    v = gui_esp32.VentanaESP32(carpeta_datos=tmp_path)
    enviados = []
    v.puerto.isOpen = lambda: True                       # puerto simulado
    v.puerto.write = lambda b: enviados.append(bytes(b).decode()) or len(b)
    v.enviados = enviados
    yield v
    v.puerto.isOpen = lambda: False
    v.close()


def tel(theta=35.0, d=10.0, u_fan=50.0, e_d=0.0, status=7):
    return f"$TEL,{theta:.2f},{d:.2f},0.000,0.000,{u_fan:.2f},0.00,{e_d:.2f},{status}\n"


# ---------------------------------------------------------------- protocolo
def test_parsea_telemetria():
    t = parsear_tel("$TEL,35.10,9.50,0.012,-0.100,48.20,-3.00,-0.50,9\r\n")
    assert t.theta_deg == pytest.approx(35.1) and t.d_cm == pytest.approx(9.5)
    assert t.d_ref_cm == pytest.approx(10.0)
    assert t.ventilador and not t.motores and t.controlador == 2 and t.carro_enlazado


def test_descarta_lineas_invalidas():
    for linea in ("", "I (123) MAIN: arranque", "$TEL,1,2,3", "$TEL,a,0,0,0,0,0,0,0",
                  "$TEL,nan,0,0,0,0,0,0,0", "$CMD,35,0,1,1"):
        assert parsear_tel(linea) is None


def test_carro_sin_enlace():
    assert not parsear_tel("$TEL,30.00,0.00,0.000,0.000,0.00,0.00,0.00,0").carro_enlazado


def test_linea_cmd():
    assert linea_cmd(35, False, True, 1) == "$CMD,35.00,0,1,1"
    assert linea_cmd(60.25, True, True, 3) == "$CMD,60.25,1,1,3"
    with pytest.raises(ValueError):
        linea_cmd(95, False, False, 1)
    with pytest.raises(ValueError):
        linea_cmd(35, False, False, 0)


def test_lee_init_parametros():
    p = cargar_parametros()
    assert p.theta_ref_deg == 35 and p.ctrl_tipo in (1, 2, 3)
    assert p.pwm_min < p.pwm_max and 0 < p.d_min < p.d_max


def test_parametros_por_defecto_sin_archivo(tmp_path):
    assert cargar_parametros(tmp_path / "no_existe.m").theta_ref_deg == 35.0


# ---------------------------------------------------------------- ventana
def test_no_envia_nada_al_recibir(ventana):
    for i in range(20):
        ventana.procesar(tel(), t=i * 0.01)
    assert ventana.enviados == []


def test_refleja_estado_del_carro(ventana):
    ventana.procesar(tel(status=1 | (3 << 2)), t=0.0)  # solo ventilador, realim. de estados
    assert ventana.chk_fan.isChecked() and not ventana.chk_mot.isChecked()
    assert ventana.cb_ctrl.currentData() == 3
    assert "Realim. estados" in ventana.lbl_car.text()


def test_envia_consigna_y_controlador(ventana):
    ventana.sp_theta.setValue(50.0)
    assert ventana.enviados[-1] == "$CMD,50.00,0,0,1\n"
    ventana.cb_ctrl.setCurrentIndex(1)
    ventana.cb_ctrl.activated.emit(1)
    assert ventana.enviados[-1] == "$CMD,50.00,0,0,2\n"
    ventana.chk_fan.click()
    assert ventana.enviados[-1] == "$CMD,50.00,0,1,2\n"
    # Tras una orden del usuario, la telemetria ya no cambia las casillas
    ventana.procesar(tel(status=0), t=0.0)
    assert ventana.chk_fan.isChecked()


def test_parada(ventana):
    ventana.chk_mot.click()
    ventana.chk_fan.click()
    ventana.bt_parada.click()
    assert ventana.enviados[-1].endswith(",0,0,1\n")
    assert not ventana.chk_mot.isChecked() and not ventana.chk_fan.isChecked()


def test_reenvio_periodico(ventana):
    ventana._vigilar()
    assert ventana.enviados == []          # sin orden del usuario no se reenvia
    ventana.chk_fan.click()
    ventana._vigilar()
    assert len(ventana.enviados) == 2 and ventana.enviados[0] == ventana.enviados[1]


def test_aviso_sin_datos(ventana):
    ventana.t_ultima = ventana._ahora() - 1.0
    ventana._vigilar()
    assert "sin datos" in ventana.lbl_con.text()


def test_pwm_min_max_y_saturacion(ventana):
    for i, u in enumerate((40.0, 90.0, 20.0)):
        ventana.procesar(tel(u_fan=u), t=i * 0.01)
    assert "min 20.0 % | max 90.0 %" in ventana.lbl_pwm_x.text()
    assert "SATURADO" not in ventana.lbl_pwm.text()     # el ultimo (20 %) no satura
    ventana.procesar(tel(u_fan=90.0), t=0.03)
    assert "SATURADO" in ventana.lbl_pwm.text()


def test_error_estacionario(ventana):
    ventana.t_consigna = 0.0
    ventana.procesar(tel(theta=34.0), t=1.0)
    assert "esperando" in ventana.lbl_ee.text()
    for i in range(101):
        ventana.procesar(tel(theta=34.5, e_d=0.2), t=2.0 + i * 0.01)
    assert "theta 0.500 deg" in ventana.lbl_ee.text() and "d 0.20 cm" in ventana.lbl_ee.text()


def test_graficas_y_csv(ventana, tmp_path):
    for i in range(40):
        ventana.procesar(tel(theta=30 + i * 0.1), t=i * 0.01)
    x, y = ventana.c_th.getData()
    assert len(x) == 40 // 4 and y[-1] > 30
    ruta = ventana.guardar()
    filas = ruta.read_text().splitlines()
    assert filas[0].startswith("t,theta_deg") and len(filas) == 41
