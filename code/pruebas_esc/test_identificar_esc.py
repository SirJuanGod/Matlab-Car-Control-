"""Pruebas del identificador sin hardware:  pytest code/pruebas_esc

La planta simulada tiene parametros conocidos: el identificador debe recuperarlos.
"""
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import identificar_esc as I


def test_parsear_id():
    assert I.parsear_id("$ID,12345,1,25.50,1255.0,35.20\r\n") == (12.345, 1, 25.5, 1255.0, 35.2)
    for linea in ("", "Banco ESC listo", "$ID,1,2,3", "$ID,1,1,nan,1000,0", "$TEL,1,1,1,1,1"):
        assert I.parsear_id(linea) is None


def test_programas():
    p = I.programa_estatico(0, 10, 2, 4)
    us = [u for t, u, _ in p if t == "E"]
    assert us == [0, 2, 4, 6, 8, 10, 8, 6, 4, 2, 0] and p[-1][1] == 0
    q = I.programa_escalones(25, 3, 2, 3)
    assert {u for t, u, _ in q if t == "D"} == {22, 25, 28} and q[-1][1] == 0


def test_lee_init_parametros():
    f = I.cargar_fisicos()
    assert f.m_g > 0 and f.l_c > 0 and f.d0 == pytest.approx(0.10)


@pytest.fixture(scope="module")
def planta():
    return I.PlantaSimulada(tau_f=0.0)


def test_recupera_curva_estatica(planta):
    dat = planta.ejecutar(I.programa_estatico(0, 40, 2, 4)).array()
    est = I.analizar_estatico(dat, planta.fis, planta.d)
    assert est.u_muerta == pytest.approx(planta.u_muerta, abs=0.5)
    assert est.a2 == pytest.approx(planta.a2, rel=0.05)
    assert est.a1 == pytest.approx(planta.a1, rel=0.15)
    # la subida se corta antes del tope (90 deg) y la escalera baja completa
    assert max(est.theta) < 85 and (~np.array(est.subiendo)).sum() >= 10
    u35 = est.u_para_theta(35, planta.fis, planta.d)
    assert planta.torque(u35) == pytest.approx(planta.fis.m_g * I.G * planta.fis.l_c * np.sin(np.radians(35)), rel=0.02)


def test_recupera_dinamica(planta):
    dat = planta.ejecutar(I.programa_escalones(25.1, 2, 2, 3)).array()
    din = I.analizar_dinamico(dat)
    assert din.tau == pytest.approx(planta.tau, rel=0.25)
    assert din.tau + din.retardo == pytest.approx(planta.tau + planta.retardo, rel=0.1)
    wn = np.sqrt(planta.fis.m_g * I.G * planta.fis.l_c * np.cos(np.radians(din.theta_op)) / planta.fis.J_g)
    assert din.wn == pytest.approx(wn, rel=0.05)
    assert din.zeta == pytest.approx(planta.fis.b_c / (2 * planta.fis.J_g * wn), rel=0.15)
    assert din.vaf > 95
    p = I.propuesta(None, din, planta.fis, planta.d, 40)
    k_local = 2 * planta.a2 * (din.u0 - planta.u_muerta) + planta.a1
    assert p["k_m"] == pytest.approx(k_local, rel=0.1)
    assert p["J_g"] == pytest.approx(planta.fis.J_g, rel=0.1)


def test_csv_y_modo_analizar(planta, tmp_path):
    datos = planta.ejecutar(I.programa_estatico(0, 30, 3, 3, histeresis=False))
    ruta = tmp_path / "id.csv"
    I.guardar_csv(datos, ruta, {"d_cm": 10.0, "u_max": 30})
    res = I.main(["analizar", str(ruta), "--salida", str(tmp_path)])
    assert res["estatico"]["u_muerta"] == pytest.approx(planta.u_muerta, abs=1.0)
    assert res["init_parametros"]["pwm_max"] == 30
    assert list(tmp_path.glob("id_*.json"))


@pytest.mark.skipif(sys.platform.startswith("win"), reason="usa un pseudo-terminal de Linux")
def test_banco_serie_con_firmware_simulado():
    """BancoSerie contra un 'firmware' en un pseudo-terminal: telemetria, reenvio y parada."""
    pytest.importorskip("serial")
    import tty
    m, s = os.openpty()
    tty.setraw(m)
    tty.setraw(s)
    recibidas, fin = [], threading.Event()

    def firmware():
        buf, t0, pct = b"", time.time(), 0.0
        os.set_blocking(m, False)
        while not fin.is_set():
            try:
                buf += os.read(m, 256)
            except (BlockingIOError, OSError):
                pass
            while b"\n" in buf:
                l, buf = buf.split(b"\n", 1)
                recibidas.append(l.decode())
                if l.startswith(b"$ESC,"):
                    pct = float(l[5:])
                elif l == b"$STOP":
                    pct = 0.0
            ms = int((time.time() - t0) * 1000)
            os.write(m, f"basura\n$ID,{ms},1,{pct:.2f},{1000 + 10 * pct:.1f},{pct * 1.5:.2f}\n".encode())
            time.sleep(0.01)

    th = threading.Thread(target=firmware, daemon=True)
    th.start()
    banco = I.BancoSerie(os.ttyname(s))
    try:
        datos = banco.ejecutar([("E", 10.0, 0.6), ("E", 20.0, 0.6)], verbose=False).array()
    finally:
        banco.cerrar()
        fin.set()
    assert len(datos["t"]) > 50
    assert set(datos["seg"]) == {0, 1}
    assert datos["theta"][datos["seg"] == 1][-1] == pytest.approx(30.0)
    assert "$ESC,10.00" in recibidas and "$ESC,20.00" in recibidas
    assert recibidas[-1] in ("$STOP", "$ESC,0.00")
