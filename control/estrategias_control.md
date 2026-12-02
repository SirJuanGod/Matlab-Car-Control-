# Estrategias de Control: Compuerta y Plataforma Móvil con Control en Cascada

## Enlaces del Grafo

* **Subsistema Padre:** [[arquitectura_sistema]]
* **Actuador Manipulado Compuerta (L298N 24V):** [[especificaciones_ventilador]]
* **Planta Pasiva y Sensor (ESP32 ADC Directo 0-3.3V):** [[especificaciones_compuerta]]
* **Plataforma Móvil (IMU Odometría, Inicio 10cm):** [[especificaciones_carro]]

---

## 1. Modelo Matemático del Lazo Angular de la Compuerta (canal PWM → θ)

El lazo de inclinación angular de la compuerta se ejecuta en el **ESP32**, muestreando la señal del potenciómetro conectada directamente a su **ADC de 12 bits** en el rango de **$0.0\text{ V} - 1.65\text{ V}$** (dentro del fondo de escala de $0.0\text{ V} - 3.3\text{ V}$ del ADC) y modulando el ventilador San Ace 40 mediante el **driver L298N a 24 VDC**.

### 1.1 Función de Conversión Directa del Potenciómetro

El potenciómetro se alimenta al riel regulado de $3.3\text{ V}$ del ESP32. Dado que cubre $180^\circ$ en su carrera eléctrica total ($0-3.3\text{ V}$), el rango de operación de la compuerta ($0^\circ$ a $90^\circ$) corresponde exactamente a $0.0\text{ V} - 1.65\text{ V}$:
$$V_{pot}(\theta) = \left(\frac{3.3\text{ V}}{180^\circ}\right) \theta = \left(\frac{1.65\text{ V}}{90^\circ}\right) \theta \approx 0.01833 \cdot \theta \quad [\text{V}]$$

Con el ADC de 12 bits ($0 - 4095$ cuentas referenciadas a $3.3\text{ V}$):
$$\theta[^\circ] = \left(\frac{\text{Lectura\_ADC}}{4095}\right) \times 180.0^\circ = \left(\frac{\text{Lectura\_ADC}}{2047.5}\right) \times 90.0^\circ$$
$$\Delta \theta = \frac{180.0^\circ}{4095} \approx 0.04396^\circ/\text{LSB} \quad (\approx 0.044^\circ)$$

### 1.2 Ecuación Dinámica No Lineal

$$\begin{aligned}
\tau_{fan} \dot{v}_a(t) + v_a(t) &= K_v \cdot u_{PWM}(t) \\
J_g \ddot{\theta}(t) + b_c \dot{\theta}(t) + m_g g \ell_c \sin(\theta(t)) + \tau_{fric}\text{sign}(\dot{\theta}) &= \tau_{aero}(v_a, d, \theta)
\end{aligned}$$

Donde:
* $u_{PWM} \in [10\%, 90\%]$ (señal PWM enviada al L298N y visualizada en la GUI).
* $\tau_{aero} \approx k_m(d) \cdot u_{PWM}(t)$, con $k_m(d) \approx k_0 \left(\frac{d_0}{d}\right)^2$.
* $d(t) = 10\text{ cm} - \Delta x(t)$ es la distancia instantánea estimada mediante la **IMU del carro**.
* $\theta = 0$ es la compuerta **colgando en reposo** del soporte en L invertida (el aire la empuja alejándola del carro); ver [[especificaciones_compuerta]].

### 1.3 Punto de Operación y Equilibrio ($\theta_{eq}$)
$$u_{eq} = \frac{m_g g \ell_c \sin(\theta_{eq})}{k_m(d)}$$

### 1.4 Modelo Linealizado (Pequeña Señal)
$$G_p(s) = \frac{\delta \theta(s)}{\delta u(s)} = \frac{\frac{k_m(d)}{J_g}}{s^2 + \frac{b_c}{J_g}s + \frac{m_g g \ell_c \cos(\theta_{eq})}{J_g}}$$

Incluyendo la dinámica del actuador y el sensor ($K_{pot} = \frac{3.3}{180} = \frac{1.65}{90}\text{ V/deg} \approx 0.01833\text{ V/deg}$):
$$G_{total}(s) = \frac{V_{pot}(s)}{\delta u(s)} = \left(\frac{1}{\tau_{fan}s + 1}\right) G_p(s) \cdot K_{pot}$$

---

## 2. Estrategia: tres lazos en cascada

El control usa métodos de un curso básico de control: PID, compensación de adelanto-atraso y realimentación de estados por ubicación de polos (no se usan LQR, $H_\infty$ ni otros métodos óptimos o robustos). El lazo 1 se puede manejar con cualquiera de los tres (sección 2.1). El problema tiene **una variable medida** ($\theta$) y **dos actuadores** (PWM del ventilador y posición del carro). Por eso se resuelve con tres lazos en serie. El lazo que coordina los dos actuadores (lazo 2) es el más lento, para no pelear con los otros dos:

```mermaid
flowchart LR
    R["θ_ref"] --> PF["Prefiltro<br/>1/(0.15 s + 1)"]
    PF --> L1["Lazo 1: ángulo<br/>PID · adelanto-atraso · estados"]
    L1 -- "u_PWM 10–90 %" --> FAN["Ventilador +<br/>compuerta"]
    L1 -- "u_raw (demanda)" --> L2["Lazo 2<br/>PI de punto medio"]
    L2 -- "d_ref" --> L3["Lazo 3<br/>PID de posición"]
    L3 -- "u_car" --> CAR["Carro"]
    CAR -- "d" --> FAN
    FAN -- "θ (potenciómetro)" --> L1
    CAR -- "d̂ (IMU + Kalman)" --> L3
```

| Lazo | Entrada → salida | Tipo | Escala de tiempo |
|---|---|---|---|
| 1 | $\theta_{ref} - \theta_{meas} \to u_{PWM}$ | PID, adelanto-atraso o realimentación de estados (`ctrl_tipo`) | ~1 s (asentamiento a $\pm1^\circ$ en 0.9–1.8 s) |
| 2 | demanda de PWM $\to d_{ref}$ | PI con zona muerta (*mid-ranging*) | varios segundos |
| 3 | $\hat d - d_{ref} \to u_{car}$ | PID, D sobre la velocidad estimada, banda muerta | ~1 s ($\tau_{63\%} \approx 0.94$ s) |

### 2.1 Lazo 1: control de ángulo

Tres controladores a elegir con `ctrl_tipo` (`init_parametros.m`, `gui_simulacion`, `gui_esp32`). El diseño completo y la comparación están en el `README.md` (§5.1) y en `diseno_controladores.m`.

| `ctrl_tipo` | Controlador | Diseño | Valores |
|---|---|---|---|
| 1 | PID con D filtrada sobre la medida | Sintonía sobre la simulación no lineal | $K_p = 15$, $K_i = 100$, $K_d = 2.5$, $N = 30$ |
| 2 | Adelanto-atraso + prealimentación $u_{eq}$ | Bode: $\omega_c = 10$ rad/s, $PM = 60^\circ$, atraso con $\beta = 100$ | $444.3\,\dfrac{s+1.719}{s+58.17}\,\dfrac{s+1}{s+0.01}$ |
| 3 | Realimentación de $[\theta,\ \omega,\ v_{fan}]$ + integrador | Ubicación de polos (Ackermann): $\omega_n = 9$, $\zeta = 0.6$, $-3$, $-8$ | $k = [13.77,\ 7.95,\ 1.52]$, $K_i = 194.4$ |

* **Adelanto-atraso:** el más rápido (asentamiento de 0.9 s a 35°), pero sin integrador: deja error si el ventilador real se aparta del modelo.
* **Realimentación de estados:** la más robusta ($PM = 76^\circ$ a 60° y 7 cm, frente a $28^\circ$ del PID), algo más lenta (1.8 s).
* El firmware cambia de controlador en marcha sin salto en el PWM.

#### 2.1.1 PID

$$u_{raw} = K_p\,e + K_i\!\int e\,dt - K_d\,\frac{N s}{s+N}\,\theta_{meas}, \qquad e = \theta_{ref} - \theta_{meas}, \qquad u_{PWM} = \text{sat}_{[10,\,90]}(u_{raw})$$

* $K_p = 15\ \%/\text{rad}$, $K_i = 100\ \%/(\text{rad·s})$, $K_d = 2.5\ \%\text{·s/rad}$, $N = 30\text{ rad/s}$.
* **Derivada sobre la medida**, no sobre el error: un escalón de consigna no produce un pico de PWM. El filtro $N$ limita el ruido de cuantización del ADC.
* **Anti-windup por back-calculation:** el integrador recibe además $\frac{K_t}{K_i}(u_{PWM} - u_{raw})$ con $K_t = 10\text{ s}^{-1}$, así que deja de cargarse mientras el PWM está saturado.
* **Sin prealimentación de gravedad:** se probó sumar $u_{eq}(\theta_{ref})$ y el sobrepico subía de $0.2^\circ$ a $16$–$19^\circ$. La integral se encarga del PWM de sostenimiento.
* **Sintonía:** búsqueda sobre la simulación no lineal de los escalones de 20°, 35° y 60° y del pulso de perturbación, con dos restricciones: $PM \ge 45^\circ$ y $M_s \le 1.7$ en el punto nominal, y estabilidad de 6 a 25 cm. Resultado en (35°, 10 cm): $PM = 81^\circ$ y $M_s = 1.43$. En el peor punto del rango de trabajo (60°, 7 cm, ganancia aerodinámica ×2): $PM \approx 28^\circ$ y $GM \approx 10$ dB.
* La sintonía anterior ($K_p = 10.7$, $K_i = 128.8$, $K_d = 1.65$) daba un sobrepico de $8.8^\circ$ a 60° y perdía margen de ganancia con el carro cerca. Por eso se cambió.

### 2.2 Lazo 2: PI de punto medio (mid-ranging)

Coordina los dos actuadores sin ningún método multivariable. El ventilador es el actuador rápido y el carro el lento. El lazo 2 mueve el carro para que la demanda del ventilador vuelva a una banda cómoda:

$$e_m = \text{zm}_{[15,\,65]}\big(\bar u\big), \qquad \bar u = \frac{1}{0.5 s + 1}\,\text{sat}_{[-10,\,130]}(u_{raw}), \qquad \Delta d = K_{p,m}\,e_m + K_{i,m}\!\int e_m\,dt, \qquad d_{ref} = d_{ini} - \Delta d$$

* $\text{zm}_{[a,b]}$ es una zona muerta: vale 0 dentro de $[a,b]$, así que **el carro no se mueve si el ventilador trabaja entre 15 % y 65 %**.
* Si la demanda pasa del 65 % (ventilador cerca de saturar), $e_m > 0$ y el carro **se acerca**. Si baja del 15 % (la consigna está por debajo de lo que da el PWM mínimo), el carro **se aleja**.
* Se usa la demanda $u_{raw}$, antes de saturar: así el lazo sabe cuánto le falta al ventilador aunque esté en el 90 %.
* $K_{p,m} = 0.04\text{ cm/\%}$ y $K_{i,m} = 0.05\text{ cm/(\%·s)}$. La integral está limitada para que $d_{ref} \in [7, 25]\text{ cm}$: el lazo 2 no acerca el carro a menos de 7 cm, porque más cerca la ganancia aerodinámica le quita demasiado margen al lazo 1.
* Con los motores deshabilitados, el lazo 2 queda retenido (no acumula una consigna que el carro no puede cumplir).
* Linealizando: en régimen $u = u_{eq} \propto (d/d_0)^2$, así que acercar 1 cm baja la demanda en $2u_{eq}/d \approx 5.6\ \%/\text{cm}$ a 35°. El lazo 2 ve esa ganancia en serie con el lazo 3 y el filtro, y cruza muy por debajo del lazo 1 (separación de escalas).

### 2.3 Rendimiento (simulación no lineal, `pid_cascada.m`)

Compuerta y carro no lineales, ADC de 12 bits, referencia prefiltrada:

| Escenario | Resultado |
|---|---|
| Escalón 0 → 20° / 35° / 60° | sobrepico 0.16° / 0.24° / 2.1°; asentamiento a $\pm 1^\circ$ en 1.2 / 1.3 / 2.0 s |
| Pulso de 1 mN·m (1 s) a 35° | desviación máxima 4.4°, vuelve a la consigna |
| Consigna de 8° (menor que el mínimo con PWM 10 % a 10 cm, ≈11.8°) | el carro se aleja a 13.9 cm y la compuerta llega a 7.9° |
| El ventilador pierde el 70 % de fuerza | el carro se acerca a 7.3 cm; el ángulo vuelve a 35.0° |
| El ventilador pierde el 75 % de fuerza | el carro llega al límite de 7 cm, desviación máxima 10°, vuelve a 35.0° |
| Carro arrancando a 20 cm (el ventilador solo no alcanza) | el carro se acerca a ~14 cm |

**Reservas.**
* Estas cifras salen de la simulación con la distancia real. El `.slx` añade la IMU y el Kalman.
* En el ESP32 (100 Hz, con un ciclo de retardo por ESP-NOW), la prueba `test_control.c` da un sobrepico de 0.33° a 35°/10 cm y de 8.5° en el peor caso de 60°/7 cm. El lazo sigue estable y converge.
* Falta validar con el ventilador y el carro reales.

---

## 3. Control del Carro y Odometría por IMU (Arranque a 10 cm)

El carro cuenta con un lazo interno que regula su posición (lazo 3 de la cascada); su referencia $d_{ref}$ la fija el PI de punto medio (lazo 2, sección 2.2):

### 3.1 Estimación de Distancia por IMU
Partiendo de $d_0 = 10\text{ cm}$:
1. La IMU mide la aceleración longitudinal $a_x(t)$.
2. Un observador de Kalman estima la velocidad longitudinal $\hat{v}(t)$ compensando el sesgo del sensor $b_{imu}$.
3. La distancia instantánea hacia la compuerta es:
   $$\hat{d}(t) = 10\text{ cm} - \int_0^t \hat{v}(\tau) d\tau = 10\text{ cm} - \Delta \hat{x}(t)$$

### 3.2 Lazo 3: PID de Distancia del Carro
Convención: $\Delta x>0$ es avanzar (reduce $d$) y $e_a = \hat{d} - d_{ref}$, de modo que $e_a>0$ pide avanzar. Con banda muerta de $\pm 5\text{ mm}$ sobre $e_a$ y derivada sobre la velocidad estimada $\hat v$ (la entrega el Kalman, sin derivar ruido):
$$u_{car}(t) = \text{sat}_{[-100, 100]}\left( K_{p,d}\, e_a(t) + K_{i,d} \int_0^t e_a(\tau) d\tau - K_{d,d}\, \hat{v}(t) \right), \qquad F_{trac} = \frac{u_{car}}{100}\, F_{max}$$
* Si $\hat{d} > d_{ref}$: el carro avanza hacia la compuerta ($\Delta x > 0$).
* Si $\hat{d} < d_{ref}$: el carro retrocede alejándose ($\Delta x < 0$).
* Valores en `init_parametros.m`: $K_{p,d}=130\ \%/\text{m}$ (≈3.9 N/m, $\tau$ del lazo ≈0.7 s), $K_{i,d}=10$, $K_{d,d}=5$; integral limitada a ±30 %.

---

## 4. Monitoreo en la Interfaz Gráfica (GUI)
La GUI en MATLAB (`gui_simulacion.m`):
1. **Gráfica de la señal PWM:** Muestra la evolución temporal del PWM ($10-90\%$) enviado al actuador en el subplot superior derecho.
2. **Indicador de Estado PWM:** Muestra en texto el valor final y los picos mínimos/máximos de PWM aplicados.
3. **Validación IMU:** Grafica la distancia real frente a la estimada por la IMU a partir de la condición inicial de $10\text{ cm}$.

