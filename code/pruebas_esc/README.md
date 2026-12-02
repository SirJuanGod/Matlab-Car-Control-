# Pruebas del ventilador brushless (ESC)

Carpeta aislada para probar el motor brushless con su ESC e identificar el modelo del lazo 1 **antes** de tocar el firmware del carro. Aquí nada cambia el sistema actual.

| Archivo | Qué es |
|---|---|
| `esp32_banco_esc/` | Firmware de banco (ESP-IDF) para la **placa base**, que ya tiene el potenciómetro en GPIO34 |
| `esp32_banco_esc/main/esc.c`, `esc.h` | Driver del ESC: señal de servo, armado, calibración, parada segura y límite de potencia. Se copia tal cual al carro (ver más abajo) |
| `identificar_esc.py` | Identificador: barrido estático, escalones y valores para `init_parametros.m` |
| `test_identificar_esc.py` | Pruebas sin hardware (planta simulada con parámetros conocidos) |

## 1. Cómo se controla un ESC

El ESC no usa ciclo de trabajo: lee el **ancho de un pulso** que se repite a 50 Hz (cada 20 ms).

| Pulso | Motor |
|---|---|
| 1000 µs | parado |
| ~1050–1100 µs | empieza a girar (zona muerta) |
| 2000 µs | potencia máxima |

`esc.c` lo genera con el LEDC del ESP32: timer de 16 bits a 50 Hz (0,3 µs por paso). La potencia se pide en % (0–100) y se mapea linealmente a 1000–2000 µs.

## 2. Conexiones (banco)

| ESC | Va a |
|---|---|
| Cables gruesos rojo y negro | Alimentación del motor: LiPo 2–4S (7,4–16,8 V) o fuente de laboratorio en ese rango |
| 3 cables al motor | Las 3 fases del brushless; si gira al revés, intercambia **dos** |
| Señal (blanco o amarillo) | **GPIO18** de la placa base |
| Negro o marrón del conector de servo | **GND** de la placa base (tierra común obligatoria) |
| Rojo del conector de servo (BEC 5 V) | **Suelto** mientras la placa esté en USB (dos fuentes de 5 V se pelean) |

El potenciómetro de la compuerta sigue en GPIO34, como en la base. El carro se deja **quieto** a una distancia conocida (por ejemplo 10 cm) durante toda la prueba.

> ⚠️ El ESC es para 2–4S: **no lo conectes a más de 16,8 V**.

## 3. Compilar y cargar

```powershell
cd code\pruebas_esc\esp32_banco_esc
idf.py set-target esp32
idf.py build
idf.py -p COM_PUERTO_BASE flash monitor
```

Al terminar las pruebas, vuelve a cargar `esp32_base_potenciometro` en la placa base.

## 4. Calibrar el rango del ESC (una vez, **sin hélice**)

1. En `main/main.c` pon `#define MODO_CALIBRACION 1`, compila y carga con `flash monitor`, con la alimentación del ESC **desconectada**.
2. El monitor indica que se manda el pulso máximo: conecta ahora la alimentación del ESC.
3. Cuando el ESC pite (máximo aprendido), escribe `$CALMIN` + Enter, o espera 15 s.
4. El ESC confirma el mínimo con pitidos. Desconecta la alimentación, vuelve a `MODO_CALIBRACION 0` y carga de nuevo.

La secuencia de pitidos cambia según el ESC: revisa su manual.

## 5. Probar el motor a mano

Con `idf.py monitor` abierto (o cualquier terminal serie a 115200 baudios):

```
$ESC,10      motor al 10 %
$STOP        motor parado
```

El banco envía `$ID,<t_ms>,<estado>,<pct>,<us>,<theta_deg>` a 100 Hz. `estado` vale 0 mientras arma, 1 cuando está listo, 2 si está calibrando y 3 si se paró por falta de órdenes. El motor **se para solo** si no recibe una orden en 0,5 s; por eso, a mano hay que reenviarla.

La potencia está limitada a `ESC_LIMITE_PCT` (40 %) en `esc.h`. Súbelo solo cuando sepas cuánto empuja el motor.

## 6. Identificar el modelo

Cierra el monitor (el puerto no se comparte) y, con la hélice puesta:

```bash
cd code/pruebas_esc
pip install -r requirements.txt
python identificar_esc.py completo --puerto COM5 --d 10 --u-max 40
```

(`/dev/ttyUSB0` en Linux.) Tarda unos 3 minutos:

1. **Barrido estático**: escalera de 0 a `--u-max` en pasos de 2 %, de 4 s cada uno, primero subiendo y luego bajando. Si la compuerta pasa de 85°, deja de subir y empieza a bajar. En cada escalón $m_g g \ell_c \sin\theta = \tau_{aero}(u)\,(d_0/d)^2$, así que se obtiene la **curva de torque**, la **zona muerta** y la fricción del pivote (diferencia entre subida y bajada).
2. **Escalones** alrededor del punto de 35° (`--theta-op`). El tamaño se elige solo para mover unos ±5°. Se ajusta el modelo lineal

$$\frac{\theta}{u} = \frac{K\,\omega_n^2}{(s^2 + 2\zeta\omega_n s + \omega_n^2)(\tau s + 1)}\,e^{-Ls}$$

y se obtienen $\tau$ del motor, $\omega_n$, $\zeta$, la ganancia local y el retardo.

Al final imprime los valores para `code/MATLAB/init_parametros.m` (`pwm_min`, `pwm_max`, `fan_tau`, `k_m`, `J_g`, `b_c` y, si se midió, `tau_f`) y guarda en `datos_esc/` el CSV crudo, un JSON con los resultados y las gráficas. `Ctrl+C` para el motor en cualquier momento.

Otros modos: `estatico`, `escalones --u0 25 --du 1.5` y `analizar datos_esc/id_....csv`, que repite el análisis sin hardware.

**Cómo leer los resultados:**

* `k_m` es la **pendiente local** a 35°: el empuje del brushless crece aproximadamente con el cuadrado de la potencia, así que el modelo lineal del proyecto solo vale cerca del punto de operación.
* `pwm_min` queda 1 % por encima de la zona muerta: por debajo el motor se para y tarda en volver a arrancar.
* El reparto entre $\tau$ y el retardo es incierto (los dos atrasan la respuesta parecido), sobre todo con fricción en el pivote. Por eso `fan_tau` propuesto suma al $\tau$ el retardo que pase de los 15 ms que ya considera el diseño.
* Si el ajuste explica menos del 85 % de la varianza, repite con más escalones (`--n 5`).

Después: copia los valores a `init_parametros.m` y corre `diseno_controladores`, `pid_cascada` y `exportar_pid_c` para regenerar `pid_params.h`.

**Probar el identificador sin hardware:** `python identificar_esc.py completo --simular` usa una planta simulada, y `pytest` comprueba que recupera sus parámetros.

## 7. Pasarlo al firmware del carro (cuando el banco funcione)

1. Copia `esc.c` y `esc.h` a `code/C/esp32_carro_control/main/` y agrega `"esc.c"` a su `CMakeLists.txt`.
2. En `motor_fan_pwm.c`, quita la configuración del canal del ventilador (`FAN_CHANNEL`, `FAN_DIR_PIN`) y deja `fan_set_pwm_percent()` así:

   ```c
   void fan_set_pwm_percent(float percent, bool enabled) {
       if (!enabled) { esc_stop(); return; }   // 1000 us, nunca sin pulsos
       esc_set_percent(percent);
   }
   ```

3. En `app_main` del carro, llama a `esc_init()` **antes que nada**, para que el ESC vea el mínimo desde el arranque.
4. `actuators_emergency_stop()` debe llamar a `esc_stop()`.
5. Ajusta `FAN_PWM_MIN_PERCENT` y `FAN_PWM_MAX_PERCENT` a `pwm_min` y `pwm_max` identificados.
6. Con las ganancias nuevas exportadas, prueba primero con `ESC_LIMITE_PCT` bajo.
