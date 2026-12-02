# Documentación técnica: modelado, funciones de transferencia y control en cascada (PID, adelanto-atraso y realimentación de estados)

> Proyecto **Car_Control**: control del ángulo de una compuerta colgante mediante un ventilador montado sobre un carro móvil.
> Todo lo que aquí se documenta está implementado en `init_parametros.m`, `pid_cascada.m`, `diseno_controladores.m`, `diseno_polos_ceros.m`, `modelo_miso_compuerta.slx` y el firmware de `code/C`. Los valores numéricos salen de esas simulaciones, no de estimaciones.
> Tres lazos en cascada coordinan el ventilador y el carro. El lazo de ángulo (lazo 1) se puede manejar con **tres controladores de un curso básico de control**, elegibles con `ctrl_tipo` (y en marcha desde las interfaces): **PID**, **compensador de adelanto-atraso** y **realimentación de estados por ubicación de polos**. Los lazos 2 (PI de punto medio) y 3 (PID del carro) son los mismos con cualquiera.

## Contenido

1. [Descripción del sistema y convenciones](#1-descripción-del-sistema-y-convenciones)
2. [Ecuaciones primitivas](#2-ecuaciones-primitivas)
3. [Linealización y funciones de transferencia](#3-linealización-y-funciones-de-transferencia)
4. [Por qué control en cascada](#4-por-qué-control-en-cascada)
5. [Estrategia de control: cascada con tres controladores para el lazo 1](#5-estrategia-de-control-cascada-con-tres-controladores-para-el-lazo-1)
6. [Diagramas de bloques (Mermaid)](#6-diagramas-de-bloques-mermaid)
7. [Verificación y reproducibilidad](#7-verificación-y-reproducibilidad)
8. [Puesta en marcha de los ESP32](#8-puesta-en-marcha-de-los-esp32)
9. [Limitaciones y trabajo futuro](#9-limitaciones-y-trabajo-futuro)

---

## 1. Descripción del sistema y convenciones

### 1.1 Montaje físico

* La compuerta cuelga de un **soporte en L invertida** (poste vertical con un brazo horizontal). El pivote, con el potenciómetro, está en la punta del brazo: la compuerta queda **suspendida**, sin tocar el suelo.
* El **ventilador va sobre el chasis del carro** y sopla horizontalmente hacia la compuerta. El carro avanza o retrocede por el suelo y así cambia la distancia $d$ entre la salida del ventilador y la posición de reposo de la compuerta.
* Es un sistema **SIMO** (una medición, dos acciones de control): se mide solo el ángulo $\theta$ (potenciómetro), y se actúa con el ciclo de trabajo del ventilador ($u_{PWM}$) y con la posición deseada del carro ($d_{ref}$). El carro lleva una IMU que permite estimar $d$.

### 1.2 Convenciones

| Símbolo | Significado | Convención |
|---|---|---|
| $\theta$ | Ángulo de la compuerta | $0^\circ$ = colgando en reposo; el aire la empuja alejándola del carro; $180^\circ$ = vertical hacia arriba |
| $d$ | Distancia carro–compuerta | Medida desde la posición de reposo de la compuerta hasta la salida del ventilador; $d \in [5, 25]\text{ cm}$ |
| $x$ | Avance del carro | Positivo = hacia la compuerta; $d = d_{ini} - x$ |
| $u_{PWM}$ | Orden de ciclo de trabajo | Saturada en $`[10\%, 90\%]`$ |
| $v_{fan}$ | Estado del ventilador | Sigue a $u_{PWM}$ con constante $\tau_{fan}$; $`\in [0, 90]\%`$ |

### 1.3 Parámetros del modelo

| Parámetro | Valor | Origen |
|---|---|---|
| Masa de la compuerta $m_g$ | $0.015\text{ kg}$ | Medida (cartón 15 × 20 cm) |
| Largo $L$ / brazo del centro de masa $\ell_c$ | $0.20\text{ m}$ / $0.10\text{ m}$ | Geometría |
| Inercia $J = \tfrac13 m_g L^2$ | $2\times10^{-4}\text{ kg·m}^2$ | Calculada (varilla uniforme respecto de un extremo) |
| Amortiguamiento viscoso $b_c$ | $10^{-3}\text{ N·m·s/rad}$ | Supuesto |
| Fricción de Coulomb $\tau_f$ | $10^{-4}\text{ N·m}$ | Supuesto |
| Constante aerodinámica $k_m$ | $`3\times10^{-4}\text{ N·m/\%}`$ a $d_0 = 10\text{ cm}$ | **Supuesto: calibrar con el ventilador real** |
| Constante de tiempo del ventilador $\tau_{fan}$ | $0.15\text{ s}$ | Supuesto |
| Masa del carro $m$ / fricción $b$ / empuje máx. $F_{max}$ | $0.421\text{ kg}$ / $3.5\text{ N·s/m}$ / $3.0\text{ N}$ | Hoja de datos de los motorreductores |
| IMU: sesgo / densidad de ruido / periodo | $0.02\text{ m/s}^2$ / $10^{-5}\text{ (m/s}^2)^2\text{·s}$ / $10\text{ ms}$ | Supuesto (MPU6050) |
| Potenciómetro | $3.3\text{ V}$ ↔ $180^\circ$ ($K_{pot} = 0.01833\text{ V/}^\circ$) | Directo al ADC de 12 bits ($0.044^\circ$/LSB) |

---

## 2. Ecuaciones primitivas

### 2.1 Compuerta (péndulo colgante): derivación por Lagrange

Coordenada generalizada: $\theta$ (desvío desde el reposo colgante). Con el pivote a una altura $H$, el centro de masa está en

```math
\begin{aligned}
x_{cm} &= -\ell_c \sin\theta \\[4pt]
y_{cm} &= H - \ell_c\cos\theta
\end{aligned}
```

Energía cinética y potencial:

```math
\begin{aligned}
T &= \tfrac12 J\dot\theta^2 \\[4pt]
U &= m_g g\, y_{cm} = -m_g g \ell_c \cos\theta + \text{cte}
\end{aligned}
```

La ecuación de Lagrange $\dfrac{d}{dt}\dfrac{\partial T}{\partial\dot\theta} - \dfrac{\partial T}{\partial\theta} + \dfrac{\partial U}{\partial\theta} = Q_{nc}$ con las fuerzas no conservativas (aire, fricción viscosa, fricción seca y perturbación externa) da:

```math
\boxed{\,J\ddot\theta + m_g g \ell_c \sin\theta = \tau_{aero} - b_c\dot\theta - \tau_f\,\mathrm{sgn}(\dot\theta) + \tau_{ext}\,}
```

* El término $m_g g \ell_c \sin\theta$ es **restaurador**: la gravedad devuelve la compuerta a $\theta = 0$. Por eso la planta es **estable** (en una versión anterior se había modelado con $\cos\theta$ y daba una planta inestable; la convención colgante lo corrigió).
* En simulación $\mathrm{sgn}(\dot\theta)$ se suaviza como $`\tanh(50\,\dot\theta)`$, y hay topes inelásticos en $0^\circ$ y $90^\circ$ (`theta_max` $= \pi/2$): $`\ddot\theta_{ef} = \max(\ddot\theta,\,-\dot\theta/\tau_{stop})`$ en el tope inferior.

### 2.2 Torque aerodinámico

El ventilador genera un chorro de velocidad axial $v_0$ en su salida. A una distancia $d$ el chorro libre turbulento se ensancha y su velocidad en el eje decae aproximadamente como $`v_j(d) \approx v_0\, d_0/d`$. La compuerta, más pequeña que la sección del chorro, recibe una fuerza de impulso

```math
\begin{aligned}
F &= \tfrac12\rho\, C_d\, A_g\, v_j(d)^2 = F_0\left(\frac{d_0}{d}\right)^2 \\[6pt]
\tau_{aero} &= F\,\ell_a
\end{aligned}
```

con $\ell_a$ el brazo de aplicación de la fuerza. **Simplificación adoptada:** se agrupan $\tfrac12\rho C_d A_g \ell_a$ y la relación velocidad–PWM del ventilador en una sola constante $k_m$, lineal en el estado del ventilador:

```math
\boxed{\,\tau_{aero} = k_m\, v_{fan}\left(\frac{d_0}{d}\right)^2\,}
```

Esta forma es una aproximación (la física real es cuadrática en la velocidad del chorro). La dependencia $1/d^2$ es la que hace que mover el carro sirva como segundo actuador: acercarlo multiplica el torque disponible por $(d_0/d)^2$. $k_m$ debe calibrarse experimentalmente.

### 2.3 Ventilador y saturación

```math
\tau_{fan}\,\dot v_{fan} + v_{fan} = \mathrm{sat}_{[10,\,90]}(u_{PWM})
```

### 2.4 Carro

Segunda ley de Newton con fricción lineal, con $x$ positivo hacia la compuerta:

```math
\begin{aligned}
m\,\ddot x &= F - b\,\dot x \\[4pt]
F &= \frac{u_{car}}{100}\,F_{max} \\[4pt]
d &= d_{ini} - x
\end{aligned}
```

El lazo de posición del carro es un PID con **banda muerta de $\pm 5\text{ mm}$** sobre el error $e_a = \hat d - d_{ref}$ (positivo = hay que avanzar), con la derivada tomada sobre la velocidad estimada:

```math
u_{car} = \mathrm{sat}_{[-100,\,100]}\!\left(K_{p}\,e_a + K_{i}\!\int e_a\,dt - K_{d}\,\hat v\right)
```

Ganancias (de `init_parametros.m`):

| Ganancia | Valor |
|---|---|
| $K_p$ | $`130\ \%/\text{m}`$ |
| $K_i$ | $`10\ \%/(\text{m·s})`$ |
| $K_d$ | $`5\ \%\cdot\text{s/m}`$ |

### 2.5 Sensores y estimadores

**Ángulo.** El potenciómetro entrega $`V = K_{pot}\,\theta^\circ`$ (saturado en $[0, 3.3]\text{ V}$) y el ADC de 12 bits lo cuantiza con paso $q = 3.3/4095$; el ángulo medido es $`\theta_{meas} = \mathrm{round}(V/q)\,q/K_{pot}`$ (resolución $0.044^\circ$).

**Velocidad angular.** No se mide; se estima con una derivada filtrada de la medida del ADC:

```math
\hat\omega(s) = \frac{s}{\tau_w s + 1}\,\theta_{meas}(s)
```

con $\tau_w = 0.04\text{ s}$.

**Distancia (IMU + Kalman).** La IMU mide $a_{meas} = \ddot x + b_a + n_a$ (aceleración + sesgo + ruido). Con el estado $\xi = [v,\ b_a]^T$ y la fuerza de tracción $F$ como entrada conocida:

```math
\begin{aligned}
\dot\xi &= A_o\,\xi + B_o\,F \\[4pt]
a_{meas} &= C_o\,\xi + D_o\,F
\end{aligned}
```

con las matrices del modelo del carro:

```math
\begin{aligned}
A_o &= \begin{bmatrix}-b/m & 0\\ 0 & 0\end{bmatrix} &
B_o &= \begin{bmatrix}1/m\\ 0\end{bmatrix} \\[10pt]
C_o &= \begin{bmatrix}-b/m & 1\end{bmatrix} &
D_o &= \frac{1}{m}
\end{aligned}
```

El observador corrige el modelo con el error entre la aceleración medida y la estimada, y la distancia se obtiene integrando la velocidad estimada:

```math
\begin{aligned}
\dot{\hat\xi} &= A_o\hat\xi + B_oF + L\,\big(a_{meas} - C_o\hat\xi - D_oF\big) \\[6pt]
\hat d &= d_{ini} - \int \hat v\,dt
\end{aligned}
```

Datos del observador:

* Ganancia: $L = [-18.07,\ 31.62]^T$, calculada con `lqe`.
* Covarianzas: $Q_n = \mathrm{diag}(0.5,\ 1)$ y $R = 10^{-3}$.
* Polos del observador: $-188.7$ y $-1.39$ rad/s.
* **Limitación:** sin una medición de posición, el error de $\hat d$ no se anula, solo queda acotado (un offset constante del orden de 1–2 mm).

### 2.6 Sistema no lineal completo

```math
\begin{aligned}
J\ddot\theta &= k_m\, v_{fan}\left(\frac{d_0}{d}\right)^2 - m_g g\ell_c\sin\theta - b_c\dot\theta - \tau_f\tanh(50\dot\theta) + \tau_{ext} \\[8pt]
\tau_{fan}\dot v_{fan} &= \mathrm{sat}_{[10,\,90]}(u_{PWM}) - v_{fan} \\[8pt]
m\ddot x &= \frac{u_{car}}{100}F_{max} - b\dot x \\[8pt]
d &= d_{ini} - x \\[8pt]
\theta_{meas} &= Q_{ADC}\big(K_{pot}\theta\big)/K_{pot}
\end{aligned}
```

---

## 3. Linealización y funciones de transferencia

### 3.1 Punto de equilibrio

En equilibrio ($\dot\theta = \ddot\theta = 0$) el torque del aire iguala al de la gravedad, lo que fija el PWM necesario para sostener un ángulo $\theta_{eq}$ a una distancia $d_{eq}$:

```math
v_{eq} = \frac{m_g g \ell_c \sin\theta_{eq}}{k_m\,(d_0/d_{eq})^2}
```

Para $\theta_{eq} = 35^\circ$ y $d_{eq} = 10\text{ cm}$ (entonces $d_0/d_{eq} = 1$):

```math
v_{eq} = \frac{0.015 \cdot 9.81 \cdot 0.10 \cdot \sin 35^\circ}{3\times10^{-4}}
       = \frac{8.44\times10^{-3}}{3\times10^{-4}}
       = 28.1\ \%
```

Con el PWM mínimo de $`10\,\%`$ el ventilador ya empuja de más por debajo de este ángulo (a $10\text{ cm}$):

```math
\sin\theta_{min} = \frac{10\,k_m}{m_g g\ell_c} = \frac{10 \cdot 3\times10^{-4}}{0.0147} = 0.204
\quad\Rightarrow\quad
\theta_{min} \approx 11.8^\circ
```

* Para ángulos menores que $\theta_{min}$ hay que **alejar** el carro.
* Si $v_{eq}$ superara el $`90\,\%`$ (carro demasiado lejos) hay que **acercarlo**.
* Las dos cosas las hace el PI de punto medio, lazo 2 de la cascada (§5.2).

### 3.2 Linealización

Con $\theta = \theta_{eq} + \delta\theta$, $d = d_{eq} + \delta d$ y $v_{fan} = v_{eq} + \delta v$:

```math
\begin{aligned}
\sin(\theta_{eq}+\delta\theta) &\approx \sin\theta_{eq} + \cos\theta_{eq}\,\delta\theta \\[8pt]
\left(\frac{d_0}{d}\right)^2 &\approx \left(\frac{d_0}{d_{eq}}\right)^2 - \frac{2d_0^2}{d_{eq}^3}\,\delta d
\end{aligned}
```

Sustituyendo en la ecuación de la compuerta y quitando el equilibrio:

```math
\boxed{\,J\,\delta\ddot\theta = -m_g g\ell_c\cos\theta_{eq}\,\delta\theta - b_c\,\delta\dot\theta + k_v\,\delta v + g_d\,\delta d\,}
```

con

```math
\begin{aligned}
k_v &= k_m\left(\frac{d_0}{d_{eq}}\right)^2 = 3\times10^{-4}\ \text{N·m}/\% \\[8pt]
g_d &= -\frac{2\,k_m\,v_{eq}\,d_0^2}{d_{eq}^3} = -\frac{2 \cdot 3\times10^{-4} \cdot 28.1 \cdot 0.10^2}{0.10^3} = -0.169\ \text{N·m/m}
\end{aligned}
```

El signo de $g_d$ es negativo: aumentar $d$ (alejar el carro) reduce el torque. El término gravitacional $-m_g g\ell_c\cos\theta_{eq}/J$ es una **rigidez restauradora** (autovalores con parte real negativa).

### 3.3 Modelo en espacio de estados (5 estados, 2 entradas)

```math
x = \begin{bmatrix}\delta\theta\\ \delta\omega\\ \delta v\\ \delta d\\ x_i\end{bmatrix}
\qquad\qquad
u = \begin{bmatrix}\delta u_{PWM}\\ \delta d_{ref}\end{bmatrix}
```

donde $x_i$ es la integral del error de ángulo: $\dot x_i = \delta\theta$. En la cascada ese estado es el integrador del lazo 1 (§5.1). Este modelo de 5 estados sirve para analizar la planta; la realimentación de estados del lazo 1 (§5.1.3) usa solo el subsistema compuerta + ventilador con su integrador (4 estados).

El lazo interno del carro se modela como un primer orden $\delta\dot d = (\delta d_{ref} - \delta d)/\tau_{car}$ con $\tau_{car} = 0.8\text{ s}$ (el lazo real responde con $`\tau_{63\%} \approx 0.94\text{ s}`$ y sobrepico de 0.2 %). Con $\delta d$ en **cm**:

```math
\dot x = A\,x + B\,u
```

```math
A = \begin{bmatrix}
0 & 1 & 0 & 0 & 0 \\[6pt]
-\dfrac{m_g g\ell_c\cos\theta_{eq}}{J} & -\dfrac{b_c}{J} & \dfrac{k_v}{J} & \dfrac{g_d}{100\,J} & 0 \\[12pt]
0 & 0 & -\dfrac{1}{\tau_{fan}} & 0 & 0 \\[12pt]
0 & 0 & 0 & -\dfrac{1}{\tau_{car}} & 0 \\[6pt]
1 & 0 & 0 & 0 & 0
\end{bmatrix}
```

```math
B = \begin{bmatrix}
0 & 0 \\[6pt]
0 & 0 \\[6pt]
\dfrac{1}{\tau_{fan}} & 0 \\[12pt]
0 & \dfrac{1}{\tau_{car}} \\[6pt]
0 & 0
\end{bmatrix}
```

Cálculo de cada término en $\theta_{eq} = 35^\circ$, $d_{eq} = 10\text{ cm}$:

```math
\begin{aligned}
A_{21} &= -\frac{m_g g\ell_c\cos\theta_{eq}}{J} = -\frac{0.015 \cdot 9.81 \cdot 0.10 \cdot \cos 35^\circ}{2\times10^{-4}} = -60.27 \\[10pt]
A_{22} &= -\frac{b_c}{J} = -\frac{10^{-3}}{2\times10^{-4}} = -5 \\[10pt]
A_{23} &= \frac{k_v}{J} = \frac{3\times10^{-4}}{2\times10^{-4}} = 1.5 \\[10pt]
A_{24} &= \frac{g_d}{100\,J} = \frac{-0.169}{100 \cdot 2\times10^{-4}} = -8.44 \\[10pt]
A_{33} &= -\frac{1}{\tau_{fan}} = -\frac{1}{0.15} = -6.667 \\[10pt]
A_{44} &= -\frac{1}{\tau_{car}} = -\frac{1}{0.8} = -1.25
\end{aligned}
```

Valores numéricos:

```math
A = \begin{bmatrix}
0 & 1 & 0 & 0 & 0 \\
-60.27 & -5 & 1.5 & -8.44 & 0 \\
0 & 0 & -6.667 & 0 & 0 \\
0 & 0 & 0 & -1.25 & 0 \\
1 & 0 & 0 & 0 & 0
\end{bmatrix}
\qquad\qquad
B = \begin{bmatrix}
0 & 0 \\
0 & 0 \\
6.667 & 0 \\
0 & 1.25 \\
0 & 0
\end{bmatrix}
```

### 3.4 Funciones de transferencia de cada subsistema

| Subsistema | Entrada → salida | Función de transferencia | Valores |
|---|---|---|---|
| Compuerta | $\tau_{aero}\to\theta$ | $\dfrac{1}{J s^2 + b_c s + m_g g\ell_c\cos\theta_{eq}}$ | $\dfrac{5000}{s^2 + 5s + 60.27}$ |
| Compuerta | $v_{fan}\to\theta$ | $\dfrac{k_v/J}{s^2 + \frac{b_c}{J}s + \frac{m_g g\ell_c\cos\theta_{eq}}{J}}$ | $\dfrac{1.5}{s^2+5s+60.27}$; $\omega_n = 7.76\text{ rad/s}$, $\zeta = 0.32$ |
| Compuerta | $d\to\theta$ (por cm) | $\dfrac{g_d/100J}{s^2+\frac{b_c}{J}s+\frac{m_g g\ell_c\cos\theta_{eq}}{J}}$ | $\dfrac{-8.44}{s^2+5s+60.27}$ |
| Ventilador | $u_{PWM}\to v_{fan}$ | $\dfrac{1}{\tau_{fan}s+1}$ | $\dfrac{6.667}{s+6.667}$ |
| Carro (mecánica) | $F\to\dot x$ | $\dfrac{1}{m s + b}$ | $\dfrac{1}{0.421 s + 3.5}$, $\tau = m/b = 0.12\text{ s}$ |
| Carro (posición) | $F\to x$ | $`\dfrac{1}{s\,(m s + b)}`$ | $`\dfrac{1}{s\,(0.421 s + 3.5)}`$ |
| Carro con PID | $d_{ref}\to d$ | ver abajo | $\approx \dfrac{1}{0.8s+1}$ |
| Sensor de ángulo | $\theta\to\theta_{meas}$ | $K_{pot}$ + cuantización | $0.01833\text{ V/}^\circ$; $0.044^\circ$/LSB |
| Estimador de $\omega$ | $\theta_{meas}\to\hat\omega$ | $\dfrac{s}{\tau_w s + 1}$ | $\dfrac{s}{0.04 s + 1}$ |
| Prefiltro de referencia | $\theta_{cmd}\to\theta_{ref}$ | $\dfrac{1}{\tau_{ref}s+1}$ | $\dfrac{1}{0.15 s + 1}$ (con límite de rampa de $200^\circ$/s) |

**Carro con su PID** ($d_{ref}\to d$). La derivada actúa sobre $\hat v$ y no sobre el error, así que $k_d$ no aparece en el numerador:

```math
\frac{d(s)}{d_{ref}(s)} = \frac{k_p s + k_i}{m s^3 + (b+k_d)\,s^2 + k_p s + k_i}
```

con las ganancias pasadas a newtons:

```math
\begin{aligned}
k_p &= \frac{K_p F_{max}}{100} = \frac{130 \cdot 3}{100} = 3.9\ \text{N/m} \\[8pt]
k_i &= \frac{K_i F_{max}}{100} = \frac{10 \cdot 3}{100} = 0.3\ \text{N/(m·s)} \\[8pt]
k_d &= \frac{K_d F_{max}}{100} = \frac{5 \cdot 3}{100} = 0.15\ \text{N·s/m}
\end{aligned}
```

* Polos: $-7.44$, $-1.15$ y $-0.083$.
* El polo lento casi lo cancela el cero en $-k_i/k_p = -0.077$, así que el lazo se comporta como $1/(0.8s+1)$.

### 3.5 Planta SIMO completa en $35^\circ$ y $10\text{ cm}$

Combinando la compuerta, el ventilador y el lazo del carro, las funciones de transferencia desde cada entrada hasta el ángulo son:

```math
\begin{aligned}
G_{\theta u}(s) &= \frac{\delta\theta}{\delta u_{PWM}} = \frac{10}{(s+6.667)\,(s^2+5s+60.27)} \\[12pt]
G_{\theta d}(s) &= \frac{\delta\theta}{\delta d_{ref}} = \frac{-10.55}{(s+1.25)\,(s^2+5s+60.27)}
\end{aligned}
```

Los numeradores salen de multiplicar las ganancias de cada camino:

```math
\begin{aligned}
10 &= \frac{k_v}{J} \cdot \frac{1}{\tau_{fan}} = 1.5 \cdot 6.667 \\[8pt]
-10.55 &= \frac{g_d}{100\,J} \cdot \frac{1}{\tau_{car}} = -8.44 \cdot 1.25
\end{aligned}
```

Ganancias estáticas ($s = 0$):

```math
\begin{aligned}
G_{\theta u}(0) &= \frac{10}{6.667 \cdot 60.27} = 0.0249\ \text{rad}/\% = 1.43^\circ/\% \\[10pt]
G_{\theta d}(0) &= \frac{-10.55}{1.25 \cdot 60.27} = -0.140\ \text{rad/cm} = -8.0^\circ/\text{cm}
\end{aligned}
```

* Acercar el carro 1 cm sube la compuerta unos $8^\circ$ a PWM constante.
* Ninguna de las dos funciones tiene ceros finitos.

**Polos en lazo abierto** del modelo de 5 estados: $0$ (integrador), $-2.5\pm7.35j$ (compuerta, poco amortiguada), $-6.67$ (ventilador) y $-1.25$ (carro).

---

## 4. Por qué control en cascada

### 4.1 Requisitos que debía cumplir el controlador

1. **Usar métodos de un curso básico de control.** El lazo de ángulo se puede manejar con PID, con un compensador de adelanto-atraso diseñado por Bode o con realimentación de estados por ubicación de polos (§5.1). No se usan LQR, $H_\infty$ ni otros métodos óptimos o robustos. Una versión anterior del proyecto usaba un LQR+I SIMO con *gain scheduling*; se reemplazó por completo.
2. **Dos actuadores coordinados** (PWM y posición del carro) a partir de una sola medición.
3. **Respuesta rápida y bien amortiguada**, pese a que la compuerta es oscilatoria ($\zeta \approx 0.32$) y el ventilador añade un retardo de $0.15\text{ s}$.
4. **Respetar la saturación** del PWM ($`10\text{–}90\,\%`$) y los límites del carro ($5$–$25\text{ cm}$).
5. **Mover el carro solo cuando haga falta.** El torque disponible cambia como $(d_0/d)^2$, así que cada movimiento del carro perturba el ángulo.

### 4.2 Idea: separar los actuadores por velocidad

Los tres controladores del lazo 1 son SISO: una medida y una acción. Para dos actuadores se usan **tres lazos en serie**:

| Lazo | Mide | Actúa sobre | Papel |
|---|---|---|---|
| 1. Control de ángulo (PID, adelanto-atraso o estados) | $\theta$ (potenciómetro) | PWM del ventilador | Actuador rápido: regula el ángulo |
| 2. PI de punto medio | demanda de PWM del lazo 1 | $d_{ref}$ | Actuador lento: mantiene el ventilador lejos de la saturación |
| 3. PID de posición | $\hat d$ (IMU + Kalman) | motores del carro | Lleva el carro a $d_{ref}$ |

El lazo 2 es la técnica clásica de *mid-ranging* (o *valve position control*) de la industria de procesos, hecha solo con PI. Cuando el actuador rápido se acerca a su límite, un lazo lento mueve el actuador lento para devolverlo al centro de su rango. Es lo mismo que hacía el supervisor del LQR, pero con un PI en lugar de reglas.

¿Por qué no una cascada $\theta \to \omega \to$ PWM? Una cascada ayuda cuando el lazo interno tiene un sensor propio y más rápido. Aquí $\omega$ no se mide: saldría de derivar el mismo potenciómetro, que es justo lo que ya hace la acción D del PID. Tampoco se añade un PI de velocidad dentro del lazo 3. El PID de posición con la derivada sobre $\hat v$ ya es, de hecho, una cascada posición → velocidad: $u = K_d\big(\tfrac{K_p}{K_d}e - \hat v\big) + K_i\!\int e$. Además, la velocidad del Kalman sale casi toda del modelo y los motores tienen una zona muerta hasta el 80 % de PWM.

### 4.3 Cómo se sintonizó

* **Lazo 3 (carro):** se conservó el PID que ya funcionaba en el hardware ($K_p = 130$, $K_i = 10$, $K_d = 5$; ver §2.4 y §3.4). En lazo cerrado se comporta como $\approx 1/(0.8s + 1)$.
* **Lazo 1 (ángulo), PID:** búsqueda sobre la simulación no lineal completa (compuerta con $\sin\theta$, ventilador, ADC, saturación). Se minimizaron sobrepico, asentamiento y error de los escalones a 20°, 35° y 60° y la desviación ante un pulso de torque, con dos restricciones: $PM \ge 45^\circ$ y $M_s \le 1.7$ en (35°, 10 cm), y estabilidad de 6 a 25 cm. Detalles en §5.1.1.
* **Lazo 1, adelanto-atraso y realimentación de estados:** diseño clásico sobre la planta lineal en (35°, 10 cm), comprobado después en la simulación no lineal y en la prueba del firmware (100 Hz con retardo). Detalles en §5.1.2 y §5.1.3.
* **Lazo 2 (punto medio):** se eligió la banda de PWM (15–65 %) y luego las ganancias. Debía responder en segundos y quedar muy por debajo del cruce del lazo 1, porque si el carro se mueve rápido perturba el ángulo ($-8^\circ$/cm a PWM constante). Se probaron consignas bajo el ángulo mínimo y pérdidas de fuerza del ventilador de 60 a 75 %.

### 4.4 Resultados (simulación no lineal, `pid_cascada.m`)

Resultados con el **PID** en el lazo 1. La comparación con los otros dos controladores está en §5.1.4.

| Escenario | Resultado |
|---|---|
| Escalón $0^\circ\to20^\circ$, carro a 10 cm | sobrepico $0.16^\circ$, asentamiento a $\pm1^\circ$ en 1.2 s |
| Escalón $0^\circ\to35^\circ$, carro a 10 cm | sobrepico $0.24^\circ$, asentamiento en 1.3 s, error final $0.01^\circ$, PWM máximo 28.5 % |
| Escalón $0^\circ\to60^\circ$, carro a 10 cm | sobrepico $2.1^\circ$, asentamiento en 2.0 s |
| Pulso de torque de 1 mN·m durante 1 s, a $35^\circ$ | desviación máxima $4.4^\circ$, vuelve a la consigna |
| Consigna de $8^\circ$ (el 10 % mínimo ya empuja de más) | el carro se aleja a 13.9 cm; la compuerta llega a $7.9^\circ$ |
| El ventilador pierde el 60 % de fuerza | la demanda llega al 70 %; el carro se acerca a 9.4 cm |
| El ventilador pierde el 70 % de fuerza | el carro se acerca a 7.3 cm; ángulo final $35.0^\circ$ |
| El ventilador pierde el 75 % de fuerza | el carro llega al límite de 7 cm; desviación máxima $10^\circ$; ángulo final $35.0^\circ$ |
| Carro arrancando a 20 cm (el ventilador solo no alcanza) | el carro se acerca a ~14 cm |

**Comparación con la sintonía de PID anterior** ($K_p = 10.7$, $K_i = 128.8$, $K_d = 1.65$, optimizada por ITAE solo en el punto lineal de 35°):

| | Sobrepico 35° | Sobrepico 60° | Márgenes a 60° y 7 cm |
|---|---|---|---|
| PID anterior | $0.54^\circ$ | $8.8^\circ$ | **inestable** en ese punto (polo en $\mathrm{Re} = +0.07$) |
| PID actual | $0.24^\circ$ | $2.1^\circ$ | $PM \approx 28^\circ$, $GM \approx 10$ dB |

La sintonía anterior era más rápida a 35° (0.87 s frente a 1.3 s), pero solo se había revisado en ese punto. La nueva pierde algo de velocidad a cambio de funcionar en todo el rango de ángulos y distancias que el lazo 2 puede recorrer.

**En el ESP32.** El firmware corre a 100 Hz y recibe el ángulo con un ciclo de retardo (base → ESP-NOW → carro). Con eso, `test_control.c` da un sobrepico de $0.33^\circ$ a 35°/10 cm y de $8.5^\circ$ en el peor caso de 60°/7 cm. Ese punto no se alcanza con el ventilador sano: a 60° la demanda es del 42 %, dentro de la banda, y el carro no se mueve.

---

## 5. Estrategia de control: cascada con tres controladores para el lazo 1

### 5.1 Lazo 1: control de ángulo

El lazo 1 recibe $\theta_{ref}$ (ya prefiltrada, §5.4) y $\theta_{meas}$ y entrega el PWM del ventilador $u_{PWM} = \mathrm{sat}_{[10,90]}(u_{raw})$. Se puede elegir entre tres leyes de control con `ctrl_tipo` en `init_parametros.m`, en `gui_simulacion` y en `gui_esp32`. Los tres entregan también la demanda sin saturar $u_{raw}$, que usa el lazo 2, así que la coordinación con el carro es idéntica:

| `ctrl_tipo` | Controlador | Método de diseño | Acción integral |
|---|---|---|---|
| 1 | PID con derivada filtrada sobre la medida | Sintonía sobre la simulación no lineal | Sí |
| 2 | Adelanto-atraso + prealimentación de gravedad | Bode: margen de fase en una frecuencia de cruce | No (tipo 0): el atraso reduce el error |
| 3 | Realimentación de estados + integrador | Ubicación de polos (Ackermann) | Sí |

En el ESP32 se puede cambiar de controlador en marcha. El estado integral del nuevo controlador se ajusta para que arranque con el último PWM aplicado, así que el cambio no produce salto (*bumpless*).

#### 5.1.1 Tipo 1: PID

```math
\begin{aligned}
e &= \theta_{ref} - \theta_{meas} \\[6pt]
u_{raw} &= K_p\,e + K_i\,x_i - K_d\,\frac{N s}{s + N}\,\theta_{meas} \\[6pt]
u_{PWM} &= \mathrm{sat}_{[10,\,90]}\big(u_{raw}\big) \\[6pt]
\dot x_i &= e + \frac{K_t}{K_i}\,\big(u_{PWM} - u_{raw}\big)
\end{aligned}
```

| Parámetro | Valor | Nota |
|---|---|---|
| $K_p$ | $15\ \%/\text{rad}$ | $0.26\ \%$ por grado de error |
| $K_i$ | $100\ \%/(\text{rad·s})$ | elimina el error en régimen y aporta el PWM de sostenimiento |
| $K_d$ | $2.5\ \%\text{·s/rad}$ | amortigua la oscilación de la compuerta ($\zeta = 0.32$ en lazo abierto) |
| $N$ | $30\text{ rad/s}$ | filtro de la derivada: limita el ruido de cuantización del ADC |
| $K_t$ | $10\text{ s}^{-1}$ | ganancia del anti-windup por *back-calculation* |

* **Ceros del PID:** $-3\pm 5.6j$ rad/s. Quedan cerca de los polos de la compuerta ($-2.5\pm7.35j$) y amortiguan su oscilación.
* **Derivada sobre la medida:** un escalón de consigna no produce un pico de PWM. Equivale a un PID 2-DOF con peso $c = 0$ en la derivada.
* **Anti-windup por *back-calculation*:** mientras el PWM está saturado, el integrador recibe la diferencia $u_{PWM} - u_{raw}$ y deja de cargarse. Es lo que permite que la compuerta suba desde $0^\circ$ sin sobrepico.
* **Sin *feedforward* de gravedad:** se probó sumar $u_{eq}(\theta_{ref}) = m_g g \ell_c \sin\theta_{ref}/k_m$ y el sobrepico subía a $16$–$19^\circ$, porque el *feedforward* y la integral se suman durante la subida. La integral aporta sola el PWM de sostenimiento.
* **Márgenes del lazo lineal** (ventilador + compuerta, de `diseno_polos_ceros.m`):

  | | 7 cm | 10 cm | 15–25 cm |
  |---|---|---|---|
  | 35° | $PM \approx 49^\circ$, $GM \approx 10$ dB | $PM = 81^\circ$, $GM = 16.4$ dB, $M_s = 1.43$ | $PM \ge 85^\circ$ |
  | 60° | $PM \approx 28^\circ$, $GM \approx 10$ dB | $PM = 62^\circ$, $GM = 16$ dB | $PM \ge 76^\circ$ |

  La ganancia aerodinámica crece como $(d_0/d)^2$: con el carro cerca, el mismo PID se vuelve más agresivo. Por eso el lazo 2 no acerca el carro a menos de 7 cm.

#### 5.1.2 Tipo 2: compensador de adelanto-atraso

```math
\begin{aligned}
u_{raw} &= u_{eq}(\theta_{ref}, \hat d) + C_{aa}(s)\,e \\[6pt]
C_{aa}(s) &= K\,\underbrace{\frac{s + z_l}{s + p_l}}_{\text{adelanto}}\;\underbrace{\frac{s + z_g}{s + p_g}}_{\text{atraso}} \\[6pt]
u_{eq}(\theta_{ref}, \hat d) &= \frac{m_g g \ell_c \sin\theta_{ref}}{k_m\,(d_0/\hat d)^2}
\end{aligned}
```

El compensador trabaja sobre la planta linealizada (§3), que describe desviaciones alrededor del equilibrio. Por eso se le suma el PWM de equilibrio $u_{eq}$ del modelo (prealimentación de gravedad, con la distancia estimada $\hat d$). Así el compensador solo corrige las desviaciones. Diseño por Bode en (35°, 10 cm), con $G(s) = \dfrac{10}{(s+6.667)(s^2+5s+60.27)}$:

1. **Frecuencia de cruce.** Por debajo de la resonancia de la compuerta ($\omega_n = 7.76$ rad/s) la planta casi no tiene atraso de fase, pero su pico resonante vuelve a cruzar 0 dB. Por eso el cruce se pone **por encima** de la resonancia: $\omega_c = 10$ rad/s, donde la planta tiene $-184.8^\circ$.
2. **Fase del adelanto.** Para un margen de fase de $60^\circ$, sumando $5.7^\circ$ que resta el atraso: $\varphi = 60 - (180 - 184.8) + 5.7 = 70.5^\circ$. El margen pedido incluye unos $9^\circ$ para el muestreo a 100 Hz y el retardo de ESP-NOW.
3. **Adelanto.** $\alpha = \dfrac{1-\sin\varphi}{1+\sin\varphi} = 0.0295$, con el máximo de fase centrado en $\omega_c$: $z_l = \omega_c\sqrt\alpha = 1.719$ rad/s y $p_l = \omega_c/\sqrt\alpha = 58.17$ rad/s.
4. **Atraso.** Cero una década por debajo del cruce, $z_g = \omega_c/10 = 1$ rad/s, y polo $\beta = 100$ veces más abajo, $p_g = 0.01$ rad/s. Multiplica por 100 la ganancia en baja frecuencia sin tocar el cruce.
5. **Ganancia.** $K$ tal que $|C_{aa}(j\omega_c)\,G(j\omega_c)| = 1$: $K = 444.3\ \%/\text{rad}$.

| Parámetro | Valor | Variable |
|---|---|---|
| $\omega_c$ / margen de fase pedido | $10$ rad/s / $60^\circ$ | `ll_wc`, `ll_pm` |
| Adelanto $z_l$ / $p_l$ | $1.719$ / $58.17$ rad/s | `ll_zl`, `ll_pl` (calculados) |
| Atraso $z_g$ / $p_g$ | $1$ / $0.01$ rad/s ($\beta = 100$) | `ll_frac`, `ll_beta` |
| $K$ | $444.3\ \%/\text{rad}$ | `ll_K` (calculado) |

* **Anti-windup:** el estado del atraso se limita para que su aporte no pase del rango del PWM ($\pm 80\,\%$).
* **Sin integrador puro (sistema tipo 0).** Si el modelo acierta, $u_{eq}$ da el PWM de sostenimiento y el error final es casi nulo. Si no acierta (por ejemplo, el ventilador pierde fuerza), queda un error $\Delta u / C_{aa}(0)$, que el atraso reduce pero no anula. Además, el polo del atraso en 0.01 rad/s deja una cola lenta de algunas décimas de grado. Es la diferencia clásica frente a un controlador con integrador (§5.1.4).
* **En el ESP32:** los estados del adelanto y del atraso se integran de forma exacta ($p_l\,T_s = 0.58$ a 100 Hz: Euler desplazaría el polo).

#### 5.1.3 Tipo 3: realimentación de estados por ubicación de polos

Estados de la compuerta con el ventilador, más la integral del error para anular el error en régimen:

```math
\begin{aligned}
x &= \begin{bmatrix}\theta & \omega & v_{fan}\end{bmatrix}^T,\qquad \dot x_i = \theta_{ref} - \theta \\[6pt]
A &= \begin{bmatrix}0 & 1 & 0\\ -60.27 & -5 & 1.5\\ 0 & 0 & -6.667\end{bmatrix},\qquad
B = \begin{bmatrix}0\\ 0\\ 6.667\end{bmatrix} \\[6pt]
u_{raw} &= K_i\,x_i - k_1\,\theta - k_2\,\hat\omega - k_3\,\hat v_{fan}
\end{aligned}
```

1. **Controlabilidad.** El sistema aumentado $(A_e, B_e)$, con $A_e = \begin{bmatrix}A & 0\\ -C & 0\end{bmatrix}$, tiene matriz de controlabilidad de rango 4.
2. **Polos deseados.** Polos de lazo abierto: $-2.5 \pm 7.35j$ (compuerta, $\zeta = 0.32$), $-6.67$ (ventilador) y $0$ (integrador). Se mueven poco, para no pedir ganancias grandes:
   * par de la compuerta: $\omega_n = 9$ rad/s y $\zeta = 0.6$ ($-5.4 \pm 7.2j$);
   * integrador en $-3$;
   * ventilador en $-8$.
3. **Ackermann** (`acker`): $k_1 = 13.77\ \%/\text{rad}$, $k_2 = 7.95\ \%\text{·s/rad}$, $k_3 = 1.52$ y $K_i = 194.4\ \%/(\text{rad·s})$.
4. **Estimación de los estados.** Solo se mide $\theta$:
   * $\hat\omega$ sale de la misma derivada filtrada del PID, $\dfrac{Ns}{s+N}\theta_{meas}$ con $N = 30$ rad/s;
   * $\hat v_{fan}$ sale del modelo del ventilador $\dfrac{1}{0.15s+1}$ excitado con el PWM aplicado (observador en lazo abierto: el ventilador no tiene sensor y su modelo es simple).
5. **Anti-windup** por *back-calculation* sobre $x_i$, igual que el PID ($K_t = 10\text{ s}^{-1}$).

| Parámetro | Valor | Variable |
|---|---|---|
| Par dominante | $\omega_n = 9$ rad/s, $\zeta = 0.6$ | `ep_wn`, `ep_zeta` |
| Polo del integrador / del ventilador | $-3$ / $-8$ rad/s | `ep_p_i`, `ep_p_f` |
| Ganancias | $k = [13.77,\ 7.95,\ 1.52]$, $K_i = 194.4$ | `ep_K1`, `ep_K2`, `ep_K3`, `ep_Ki` (calculadas) |

Como la referencia entra solo por el integrador, la respuesta a un escalón de consigna no tiene ceros que provoquen sobrepico. Es la más robusta de las tres: mantiene $PM = 76^\circ$ con el carro a 7 cm y la compuerta a 60°.

#### 5.1.4 Comparación de los tres controladores

**Márgenes lineales** (lazo roto en la entrada de la planta; *con retardo* = muestreo a 100 Hz y un ciclo de ESP-NOW, $e^{-0.015s}$):

| Controlador | 35°, 10 cm | 35°, 10 cm con retardo | 60°, 7 cm | 60°, 7 cm con retardo |
|---|---|---|---|---|
| PID | $PM = 81^\circ$, $GM = 16.4$ dB, $M_s = 1.43$ | $79^\circ$, $13.0$ dB, $1.51$ | $28^\circ$, $9.8$ dB, $2.62$ | $22^\circ$, $6.1$ dB, $3.40$ |
| Adelanto-atraso | $60^\circ$, $17.7$ dB, $1.59$ | $52^\circ$, $11.5$ dB, $1.85$ | $31^\circ$, $11.6$ dB, $2.34$ | $20^\circ$, $5.6$ dB, $3.58$ |
| Realimentación de estados | $84^\circ$, $21.2$ dB, $1.24$ | $82^\circ$, $16.5$ dB, $1.32$ | $76^\circ$, $15.2$ dB, $1.50$ | $68^\circ$, $10.6$ dB, $1.72$ |

**Simulación no lineal de la cascada** (`pid_cascada.m`; sobrepico / asentamiento a $\pm1^\circ$):

| Escenario | PID | Adelanto-atraso | Realimentación de estados |
|---|---|---|---|
| Escalón a 20°, carro a 10 cm | $0.16^\circ$ / 1.18 s | $0.00^\circ$ / 0.98 s | $0.12^\circ$ / 1.59 s |
| Escalón a 35°, carro a 10 cm | $0.24^\circ$ / 1.29 s | $0.00^\circ$ / 0.93 s | $0.19^\circ$ / 1.77 s |
| Escalón a 60°, carro a 10 cm | $2.06^\circ$ / 1.96 s | $0.70^\circ$ / 1.00 s | $1.50^\circ$ / 2.41 s |
| Pulso de 1 mN·m durante 1 s, a 35° (desviación máxima) | $4.4^\circ$ | $3.4^\circ$ | $3.9^\circ$ |
| El ventilador pierde el 70 % (desviación máxima / error final / $d$ final) | $7.3^\circ$ / $0.01^\circ$ / 7.3 cm | $16.1^\circ$ / $2.4^\circ$ / 8.7 cm | $8.2^\circ$ / $0.01^\circ$ / 7.2 cm |
| Consigna de 8° (el carro se aleja hasta) | 13.9 cm | 15.3 cm | 14.0 cm |
| Escalón a 60° con el carro a 7 cm (sobrepico) | $6.3^\circ$ | $0.0^\circ$ | $7.1^\circ$ |

**En el ESP32** (`test_control.c`: 100 Hz, un ciclo de retardo, ADC; sobrepico / error a los 6 s):

| Punto | PID | Adelanto-atraso | Realimentación de estados |
|---|---|---|---|
| 35°, 10 cm | $0.33^\circ$ / $0.01^\circ$ | $0.87^\circ$ / $0.39^\circ$ | $0.22^\circ$ / $0.00^\circ$ |
| 20°, 15 cm | $0.03^\circ$ / $0.02^\circ$ | $0.35^\circ$ / $0.24^\circ$ | $0.00^\circ$ / $0.06^\circ$ |
| 60°, 7 cm | $8.5^\circ$ / $0.02^\circ$ | $4.3^\circ$ / $0.12^\circ$ | $9.8^\circ$ / $0.03^\circ$ |

**Lectura de la comparación:**
* **El adelanto-atraso es el más rápido.** Cruza en 10 rad/s, frente a 2.4 rad/s del PID, y la prealimentación pone el PWM de equilibrio de inmediato. A cambio, no tiene integrador: ante un cambio que el modelo no conoce (pérdida de fuerza del ventilador) queda un error de unos grados que el atraso corrige muy despacio, y tiene la cola lenta del atraso.
* **La realimentación de estados es la más robusta.** Es la que mejor mantiene los márgenes cuando el carro se acerca. Su respuesta a la consigna es algo más lenta (1.8 s a 35°).
* **El PID queda en medio:** buen compromiso entre velocidad y error nulo, y sintonizado sobre la simulación no lineal.
* Con los tres, el sobrepico a 60° y 7 cm en el ESP32 viene sobre todo de la saturación del PWM en la subida y del retardo. Ese punto no se alcanza con el ventilador sano (§4.4).

### 5.2 Lazo 2: PI de punto medio

```math
\begin{aligned}
\bar u &= \frac{1}{\tau_m s + 1}\,\mathrm{sat}_{[-10,\,130]}\big(u_{raw}\big) \\[6pt]
e_m &= \begin{cases} \bar u - 65 & \bar u > 65 \\ 0 & 15 \le \bar u \le 65 \\ \bar u - 15 & \bar u < 15 \end{cases} \\[6pt]
\Delta d &= \mathrm{sat}\Big(K_{p,m}\,e_m + K_{i,m}\!\int e_m\,dt\Big)\ \text{[cm]} \\[6pt]
d_{ref} &= d_{ini} - \frac{\Delta d}{100}\ \text{[m]}
\end{aligned}
```

| Parámetro | Valor | Nota |
|---|---|---|
| Banda | $15$–$65\ \%$ | dentro de la banda el carro no se mueve |
| $\tau_m$ | $0.5\text{ s}$ | filtra la demanda; separa este lazo del lazo 1 |
| $K_{p,m}$ | $0.04\text{ cm/\%}$ | |
| $K_{i,m}$ | $0.05\text{ cm/(\%·s)}$ | |
| Límites de $d_{ref}$ | $7$–$25\text{ cm}$ | la integral se limita al mismo rango (anti-windup) |

* $\Delta d > 0$ acerca el carro. Si al ventilador le falta fuerza ($\bar u > 65$), el carro se acerca y $\tau_{aero}$ crece como $(d_0/d)^2$. Si le sobra ($\bar u < 15$, consigna menor que la que da el PWM mínimo), el carro se aleja.
* Se usa la demanda **antes de saturar** ($u_{raw}$), no el PWM aplicado. Así el lazo sabe cuánto le falta al ventilador aunque esté en el 90 %.
* **Ganancia del lazo linealizado:** en régimen el lazo 1 lleva el PWM a $u_{eq} \propto (d/d_0)^2$, así que $\partial u/\partial d = 2u_{eq}/d \approx 5.6\ \%/\text{cm}$ a 35°. El lazo 2 ve esa ganancia en serie con el lazo 3 ($\approx 1/(0.8s+1)$) y el filtro. Cruza en 0.30 rad/s con $PM = 79^\circ$ ($57^\circ$ con el ventilador al 30 %), muy por debajo del lazo 1 (2.36 rad/s).
* Con los motores deshabilitados (firmware), el lazo 2 queda retenido en su último valor.

### 5.3 Lazo 3: PID de posición del carro

Es el de §2.4: $u_{car} = \mathrm{sat}_{[-100,100]}(K_p e_a + K_i\!\int e_a\,dt - K_d \hat v)$ con $e_a = \hat d - d_{ref}$. La banda muerta es de $\pm5$ mm en el modelo y de $\pm10$ mm en el firmware, por la deriva de la IMU. El firmware añade una histéresis de arranque, porque los motores solo vencen la fricción con un PWM del 80 % o más.

### 5.4 Prefiltro de referencia

La consigna pasa por un filtro de primer orden con $\tau_{ref} = 0.15\text{ s}$ y un límite de rampa de $200^\circ$/s antes de entrar al lazo 1. Suaviza el escalón para que no sature el PWM ni excite la oscilación de la compuerta. Existe además un gobernador de referencia ($`\theta_{ref} \le \theta_{meas} + \texttt{gov\_deg}`$), desactivado por defecto (`gov_deg` $= 90^\circ$).

### 5.5 Resumen de parámetros de diseño

| Grupo | Parámetros (en `init_parametros.m`) |
|---|---|
| Lazo 1: selector | `ctrl_tipo` = 1 (PID), 2 (adelanto-atraso), 3 (realimentación de estados); punto de diseño `dis_theta_deg` = 35, `dis_d` = 0.10 |
| Lazo 1: PID | `pid_Kp` = 15, `pid_Ki` = 100, `pid_Kd` = 2.5, `pid_N` = 30, `pid_Kt` = 10 |
| Lazo 1: adelanto-atraso | `ll_wc` = 10, `ll_pm` = 60, `ll_frac` = 10, `ll_beta` = 100 (de ahí `ll_K`, `ll_zl`, `ll_pl`, `ll_zg`, `ll_pg`) |
| Lazo 1: estados | `ep_wn` = 9, `ep_zeta` = 0.6, `ep_p_i` = −3, `ep_p_f` = −8, `ep_Kt` = 10 (de ahí `ep_K1`, `ep_K2`, `ep_K3`, `ep_Ki`) |
| Lazo 2 | `mr_u_lo` = 15, `mr_u_hi` = 65, `mr_tau` = 0.5, `mr_Kp` = 0.04, `mr_Ki` = 0.05, `mr_d_min` = 0.07 |
| Lazo 3 | `car_Kp` = 130, `car_Ki` = 10, `car_Kd` = 5, `car_deadband` = 0.005 |
| Estimador del carro | Kalman con $Q_n=\mathrm{diag}(0.5,1)$, $R=10^{-3}$ |
| Saturaciones | PWM $`[10, 90]\,\%`$; $d \in [5, 25]\text{ cm}$ |
| Referencia | $\tau_{ref}=0.15\text{ s}$; rampa $200^\circ$/s |

---

## 6. Diagramas de bloques (Mermaid)

### 6.1 Sistema completo (lazo cerrado)

```mermaid
flowchart LR
    CMD["θ_cmd<br/>consigna"] --> PRE["Prefiltro<br/>1/(0.15 s + 1)"]
    PRE --> L1
    subgraph CTRL["Cascada (ESP32 del carro)"]
        direction TB
        L1["Lazo 1: control de ángulo<br/>PID · adelanto-atraso · estados"]
        L2["Lazo 2: PI de punto medio<br/>banda 15–65 %"]
        L3["Lazo 3: PID de posición<br/>banda muerta"]
        L1 -- "u_raw" --> L2
        L2 -- "d_ref" --> L3
    end
    L1 -- "u_PWM sat 10–90 %" --> FAN["Ventilador<br/>1/(0.15 s + 1)"]
    FAN -- "v_fan" --> AERO["Aerodinámica<br/>τ = k_m·v_fan·(d0/d)²"]
    AERO -- "τ_aero" --> GATE["Compuerta colgante<br/>1/(J s² + b s + m g l cosθ_eq)"]
    GATE -- "θ" --> POT["Potenciómetro + ADC<br/>3.3 V · 12 bits"]
    POT -- "θ_meas" --> L1
    L3 -- "F" --> CAR["Carro<br/>1/(s (m s + b))"]
    CAR -- "d" --> AERO
    CAR -- "a_x" --> IMU["IMU<br/>sesgo + ruido"]
    IMU -- "a_meas" --> KAL["Kalman<br/>entradas F y a_meas"]
    L3 -- "F" --> KAL
    KAL -- "d̂ y v̂" --> L3
```

### 6.2 Lazo 1 por dentro (PID)

```mermaid
flowchart LR
    REF["θ_ref"] --> E(("Σ"))
    TH["θ_meas"] -- "−" --> E
    E --> KP["K_p"]
    E --> SI(("Σ"))
    SI --> INT["1/s"] --> KI["K_i"]
    TH --> D["−K_d·N s/(s + N)"]
    KP --> S(("Σ"))
    KI --> S
    D --> S
    S -- "u_raw" --> SAT["sat 10–90 %"]
    SAT -- "u_PWM" --> OUT["ventilador"]
    SAT --> AW(("Σ"))
    S -- "−" --> AW
    AW --> KT["K_t/K_i"] --> SI
    S -- "u_raw" --> L2["lazo 2"]
```

### 6.3 Lazo 2 por dentro

```mermaid
flowchart LR
    U["u_raw"] --> CL["sat −10…130 %"] --> F["1/(0.5 s + 1)"]
    F --> DZ["zona muerta<br/>15–65 %"]
    DZ --> KP["K_p,m"]
    DZ --> INT["K_i,m/s<br/>limitado"]
    KP --> S(("Σ"))
    INT --> S
    S --> SAT["sat (d_ini − 25 cm … d_ini − 7 cm)"]
    SAT -- "Δd [cm]" --> DR["d_ref = d_ini − Δd/100"]
    DR --> L3["lazo 3"]
```

### 6.4 Planta linealizada con funciones de transferencia ($35^\circ$, 10 cm)

```mermaid
flowchart LR
    U["δu_PWM"] --> GF["Ventilador<br/>6.667/(s + 6.667)"]
    GF --> GK["k_v / J = 1.5"]
    GK --> S(("Σ"))
    DR["δd_ref (cm)"] --> GC["Lazo del carro<br/>1.25/(s + 1.25)"]
    GC --> GD["g_d / (100 J) = −8.44"]
    GD --> S
    S --> GP["1 / (s² + 5 s + 60.27)"]
    GP --> TH["δθ"]
```

---

## 7. Verificación y reproducibilidad

| Archivo | Función |
|---|---|
| `init_parametros.m` | Única fuente de parámetros: planta, sensores, Kalman, selector `ctrl_tipo` y el diseño de los tres controladores del lazo 1 y de los lazos 2 y 3 |
| `diseno_controladores.m` | Diseño paso a paso de los tres controladores del lazo 1 (PID, adelanto-atraso por Bode, ubicación de polos por Ackermann) y su comparación lineal |
| `pid_cascada.m` | Simulación no lineal de la cascada con los tres controladores del lazo 1, en cuatro escenarios, con métricas y gráficas |
| `diseno_polos_ceros.m` | Análisis lineal de los tres lazos con el controlador elegido: márgenes del lazo 1 en todo el rango $(\theta, d)$ y comparación de los tres, polos del lazo 3, lazo 2 linealizado, LGR y Bode |
| `crear_controlador_pid.m` | Reconstruye el subsistema del controlador de `modelo_miso_compuerta.slx` como `Controlador_PID`: los tres lazos 1 con bloques básicos, un selector con `ctrl_tipo` y el lazo 2 |
| `modelo_miso_compuerta.slx` | Modelo no lineal: carro con IMU, ventilador, compuerta, sensor/ADC, lazo del carro y controlador |
| `exportar_pid_c.m` | Genera `pid_params.h` (ganancias de los tres lazos) para el firmware del carro |
| `gui_simulacion.m` | Interfaz gráfica para elegir el controlador del lazo 1, cambiar parámetros y simular el modelo (barrer `ctrl_tipo` de 1 a 3 compara los tres) |
| `gui_animacion.m` / `animar_sistema.m` | Cinemática animada del sistema (mp4, gif y PNG) |
| `gui_esp32.m` | Interfaz en tiempo real con el hardware (estación base ESP32 por UART); permite cambiar el controlador del lazo 1 en marcha |
| `code/Python/gui_esp32.py` | La misma interfaz de hardware en Python con PySide6, sin MATLAB (Windows y Linux; §8.10) |
| `polosandzero_car.m` | LGR del PID del carro variando $K_p$ |

```matlab
run('init_parametros.m')          % parámetros y diseño de los controladores
diseno_controladores               % diseño paso a paso: PID, adelanto-atraso y ubicación de polos
pid_cascada                        % simulación no lineal: los tres controladores en la cascada
diseno_polos_ceros                 % márgenes, polos y LGR de cada lazo (controlador de ctrl_tipo)
crear_controlador_pid              % (una vez) pone la cascada con el selector en modelo_miso_compuerta.slx
gui_simulacion                     % interfaz gráfica sobre modelo_miso_compuerta.slx
ani.escenario = 'carro_lejos'; animar_sistema   % animación del sistema
```

Para usar otro controlador en Simulink, cambia `ctrl_tipo` antes de simular (o elígelo en `gui_simulacion`).

En el firmware, `code/C/test/test_control.c` prueba los tres controladores en lazo cerrado contra la compuerta no lineal, a 100 Hz y con el retardo de ESP-NOW, y el cambio de controlador en marcha (ver `code/C/README.md`).

---

## 8. Puesta en marcha de los ESP32

Hay dos placas ESP32 (ESP32-WROOM DevKit), cada una con su propio firmware en `code/C`:

| Placa | Proyecto | Qué hace |
|---|---|---|
| **Estación base** | `code/C/esp32_base_potenciometro` | Lee el potenciómetro (ángulo) a 100 Hz y lo envía al carro por ESP-NOW; pasa la telemetría a MATLAB por USB |
| **Carro** | `code/C/esp32_carro_control` | Ejecuta la **cascada** (§5) a 100 Hz con el controlador del lazo 1 elegido, estima la distancia con la IMU y mueve ventilador y motores |

El control corre completo en el carro: MATLAB no calcula nada en tiempo real. La interfaz `gui_esp32` solo lee la telemetría y envía la consigna de ángulo, el encendido de los actuadores y el controlador del lazo 1. El sistema sigue funcionando aunque se cierre.

El carro arranca con el controlador `ctrl_tipo` que tenía `init_parametros.m` al exportar (`CTRL_TIPO_DEFECTO` en `pid_params.h`). Desde `gui_esp32` se cambia en marcha.

> **Importante:** el paquete ESP-NOW base → carro tiene ahora un campo para el controlador. Hay que cargar el firmware nuevo en **las dos placas**: con versiones distintas, los paquetes no coinciden en tamaño y el carro los descarta (y apaga los actuadores por seguridad).

Si cambias ganancias o parámetros en `init_parametros.m`, regenera `pid_params.h` y vuelve a cargar el carro:

```matlab
cd code/MATLAB
exportar_pid_c
```

Cada bloque de comandos de esta sección tiene un botón de copiar en GitHub (esquina superior derecha del bloque). Los comandos son para **PowerShell en Windows**.

### 8.1 Qué se necesita

* 2 placas ESP32 DevKit y 2 cables USB **de datos** (algunos cables solo cargan).
* Windows con **ESP-IDF v6.1** (versión con la que se compiló y probó este firmware).
* MATLAB con la función `serialport` (incluida desde R2019b) para la interfaz `gui_esp32`, o Python 3.9+ para la interfaz en Python (§8.10).

### 8.2 Conexiones

**Estación base:**

| Elemento | Pin del ESP32 | Nota |
|---|---|---|
| Potenciómetro (cursor) | `GPIO34` (ADC1_CH6) | Conexión directa, sin divisor |
| Potenciómetro (extremos) | `3V3` y `GND` | Alimentación de 3.3 V del ESP32 |
| USB | — | Alimenta la placa y es el enlace con MATLAB (UART0, 115200 baudios) |

**Carro:**

| Elemento | Pin del ESP32 | Nota |
|---|---|---|
| MPU6050 SDA | `GPIO21` | I2C a 400 kHz |
| MPU6050 SCL | `GPIO22` | |
| Ventilador PWM (ENA del L298N de 24 V) | `GPIO18` | PWM 5 kHz, 10 bits |
| Ventilador dirección (IN1) | `GPIO19` | IN2 a `GND` |
| Motor izquierdo PWM (ENA) | `GPIO25` | L298N de los motores (7.4 V) |
| Motor izquierdo IN1 / IN2 | `GPIO27` / `GPIO14` | |
| Motor derecho PWM (ENB) | `GPIO26` | |
| Motor derecho IN3 / IN4 | `GPIO32` / `GPIO33` | |

Une las tierras (`GND`) del ESP32 y de los dos L298N.

### 8.3 Configuración del ESP32

No hay que tocar nada: la configuración ya está en el `sdkconfig.defaults` de cada proyecto y se aplica sola al compilar.

| Parámetro | Valor | Por qué |
|---|---|---|
| Chip | `esp32` | Ya fijado en el `sdkconfig`; **no hace falta** `idf.py set-target` |
| CPU | 240 MHz | Máxima velocidad para el lazo de control |
| Tick de FreeRTOS | 1000 Hz | Permite periodos exactos de 10 ms (ángulo y control) y 20 ms (telemetría del carro) |
| Wi-Fi | Búferes reducidos, sin AMPDU | Menos memoria y menos latencia para ESP-NOW |
| ESP-NOW | Canal 1, broadcast | Base y carro se encuentran sin configurar direcciones MAC |
| UART0 de la base | 115200 baudios | El mismo puerto USB sirve para cargar el programa y para MATLAB |

Para ver o cambiar la configuración con menús (opcional):

```powershell
idf.py menuconfig
```

### 8.4 Instalar ESP-IDF (una sola vez)

Instala el gestor de instalaciones de Espressif (EIM):

```powershell
winget install Espressif.EIM-CLI
```

Cierra y vuelve a abrir PowerShell. Después instala ESP-IDF v6.1 y los drivers USB de las placas:

```powershell
eim install -i v6.1
```

```powershell
eim install-drivers
```

Comprueba que quedó instalado:

```powershell
eim list
```

### 8.5 Activar ESP-IDF (cada vez que abras PowerShell)

```powershell
. C:\Espressif\tools\Microsoft.v6.1.PowerShell_profile.ps1
```

Ese es el script de la instalación por defecto; si instalaste en otra carpeta, `eim list` muestra la ruta. Comprueba que funciona:

```powershell
idf.py --version
```

Debe responder `ESP-IDF v6.1`.

### 8.6 Encontrar el puerto COM de cada placa

Conecta **una sola placa** y lista los puertos:

```powershell
[System.IO.Ports.SerialPort]::GetPortNames()
```

Anota el puerto (por ejemplo `COM5`), desconéctala y repite con la otra placa. En los comandos siguientes cambia `COM5` y `COM6` por los tuyos.

### 8.7 Compilar y cargar el carro

Desde la carpeta raíz del repositorio:

```powershell
cd code\C\esp32_carro_control
```

```powershell
idf.py build
```

```powershell
idf.py -p COM5 flash monitor
```

* La primera compilación tarda varios minutos; las siguientes, segundos.
* `monitor` muestra los mensajes de la placa. Deja el carro **quieto** al encenderlo: los primeros segundos calibra el sesgo de la IMU.
* Para salir del monitor: `Ctrl + ]`.

### 8.8 Compilar y cargar la estación base

Desde la carpeta raíz del repositorio:

```powershell
cd code\C\esp32_base_potenciometro
```

```powershell
idf.py build
```

```powershell
idf.py -p COM6 flash monitor
```

Sal del monitor con `Ctrl + ]` antes de abrir MATLAB: el puerto COM no se puede compartir.

### 8.9 Usar el sistema desde MATLAB

1. Enciende el carro y no lo muevas durante la calibración de la IMU.
2. Conecta la estación base al PC por USB.
3. En MATLAB, abre la interfaz:

   ```matlab
   cd code/MATLAB
   gui_esp32
   ```

4. Elige el puerto de la base y pulsa **Conectar**.
5. Comprueba que el panel diga **Carro: enlazado** y que lleguen tramas. Al conectar, la interfaz no envía nada: las casillas muestran el estado real del carro.
6. Elige el ángulo de referencia, el **Controlador** del lazo 1 (PID, adelanto-atraso o realimentación de estados) y activa **Ventilador** y **Motores del carro**. El botón **PARADA** los apaga de inmediato. El controlador se puede cambiar en cualquier momento: el carro lo hace sin salto en el PWM y la línea **Carro:** muestra cuál está usando.
7. Cerrar la ventana **no detiene** el sistema: sigue con la última orden. Los datos quedan en la variable `datos_esp32`.

Al encender, la base arranca con los actuadores apagados y espera la primera orden. Si el carro deja de recibir paquetes de la base durante más de 500 ms, apaga ventilador y motores por seguridad.

Para probar la interfaz sin hardware:

```matlab
runtests('test_gui_esp32')
```

### 8.10 Usar el sistema desde Python (sin MATLAB)

`code/Python/gui_esp32.py` es la misma interfaz que `gui_esp32.m`, hecha con PySide6. Funciona en Windows y Linux, y se usa igual que en §8.9.

1. Instala las dependencias una sola vez, mejor en un entorno virtual:

   ```bash
   cd code/Python
   python -m venv .venv
   .venv\Scripts\activate          # Windows (PowerShell)
   source .venv/bin/activate        # Linux
   pip install -r requirements.txt
   ```

2. Abre la interfaz con `python gui_esp32.py`.
3. Elige el puerto (`COM5` en Windows, `/dev/ttyUSB0` en Linux; los adaptadores USB aparecen primero) y pulsa **Conectar**. Si no aparece, pulsa **Actualizar puertos** o escribe el nombre.
4. El resto es igual que en §8.9: consigna, controlador del lazo 1, **Ventilador**, **Motores del carro** y **PARADA**.

Diferencias con la versión MATLAB:

* Los datos crudos se guardan como CSV en `code/Python/datos_esp32/` al desconectar, al cerrar la ventana o con **Guardar datos (CSV)**.
* La consigna de ángulo se envía al pulsar Enter o las flechas del campo, no en cada tecla.
* Los parámetros (consigna inicial, controlador, límites de PWM y de distancia) se leen de `code/MATLAB/init_parametros.m`: no hay que mantener dos copias.

En Linux, si el puerto da *Permission denied*, agrega tu usuario al grupo `dialout` (`sudo usermod -aG dialout $USER`) y vuelve a iniciar sesión.

Para probarla sin hardware (no abre ventanas):

```bash
cd code/Python
pytest
```

### 8.11 Problemas comunes

| Síntoma | Solución |
|---|---|
| `Failed to connect to ESP32` o `Wrong boot mode` al cargar | Mantén pulsado el botón **BOOT** de la placa hasta que empiece a escribir |
| No aparece ningún puerto COM | Cable de solo carga, o faltan drivers: `eim install-drivers` |
| `Could not open COM5, the port is busy or doesn't exist` | Puerto equivocado (§8.6), o está abierto en el `monitor` (`Ctrl + ]`) o en MATLAB (desconecta) |
| `idf.py` no se reconoce | No activaste ESP-IDF en esa ventana (§8.5) |
| La GUI dice **Carro: sin enlace ESP-NOW** | El carro está apagado, sin firmware o lejos; revisa su `monitor` |
| Comportamiento raro tras cambiar de firmware | Borra la memoria y vuelve a cargar (abajo) |

Borrar toda la memoria flash de una placa:

```powershell
idf.py -p COM5 erase-flash
```

---

## 9. Limitaciones y trabajo futuro

1. **$k_m$ es un supuesto.** El torque aerodinámico real es cuadrático en la velocidad del chorro; el modelo lo aproxima como lineal en $v_{fan}$. Falta calibrar $k_m$ (y su dependencia con el PWM) con el ventilador real.
2. **Ventilador mucho más débil que el supuesto:** con una caída del 75 % el lazo 2 lleva el carro a su límite de 7 cm y la compuerta se desvía hasta $10^\circ$ antes de recuperarse. Con caídas mayores el ventilador queda saturado y el ángulo no se alcanza: el lazo 2 no acerca más el carro para no quitarle margen al lazo 1.
3. **Error de $\hat d$.** La IMU sin medición de posición deja un offset constante en $\hat d$ del orden de 1–2 mm.
4. **Lazo del carro.** El análisis lineal del lazo 2 usa el lazo 3 cerrado; la banda muerta de $\pm5\text{ mm}$ (10 mm en el firmware) y la zona muerta de los motores no están en el modelo lineal.
5. **Aire a lo largo del ángulo.** El modelo no incluye la variación del torque con $\theta$ (área expuesta e incidencia del chorro).
6. **Validación con hardware pendiente.** La cascada corre en el ESP32 del carro (100 Hz, `pid_cascada.c`), con los tres controladores del lazo 1. Con un ciclo de retardo del ángulo (base → ESP-NOW → carro), la prueba `test_control.c` da un sobrepico de $0.33^\circ$ a $35^\circ$/10 cm y de $8.5^\circ$ en el peor caso de $60^\circ$/7 cm. Falta probarla con el carro, la IMU y el ventilador reales.
7. **Adelanto-atraso sin integrador.** Es tipo 0: si el ventilador real se aparta del modelo ($k_m$), queda un error en régimen de algunas décimas de grado (o unos grados con una pérdida grande de fuerza) que el atraso corrige despacio. Calibrar $k_m$ mejora directamente su prealimentación.
8. **Robustez del lazo 1 con el carro cerca.** El mismo PID se usa en todo el rango; con el carro a 7 cm y la compuerta a 60° el margen de fase baja a $\approx 28^\circ$. Si en el hardware real hiciera falta más margen, se puede subir `mr_d_min` (el lazo 2 dejaría de acercar tanto el carro), bajar `pid_Kp` o usar la realimentación de estados, que en ese punto conserva $PM \approx 68^\circ$ con el retardo del ESP32 (§5.1.4).

