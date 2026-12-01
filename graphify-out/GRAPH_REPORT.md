# Graph Report - Matlab-Car-Control-  (2026-12-01)

## Corpus Check
- 49 files · ~45,559 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 8 file(s) not represented in the graph (top: (none) 5, .defaults 2, .slx 1)

## Summary
- 370 nodes · 633 edges · 25 communities (20 shown, 5 thin omitted)
- Extraction: 83% EXTRACTED · 17% INFERRED · 0% AMBIGUOUS · INFERRED: 106 edges (avg confidence: 0.87)
- Token cost: 733,482 input · 0 output

## Graph Freshness
- Built from commit: `5f6f4b70`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- Presentacion LQR (antigua)
- Cascada PID en MATLAB
- Firmware base: UART y protocolo
- Enlace ESP-NOW
- Actuadores del carro
- Estrategia de control (docs)
- GUI ESP32 tiempo real
- LQR+I SIMO de 5 estados (estrategia elegida)
- Controlador y Kalman del carro
- Proyectos ESP-IDF y protocolo
- Prueba de motores
- Animacion carro lejos
- GUI de simulacion
- Figura: carro actua
- Figura: perturbaciones
- Build de la presentacion
- Animacion de la presentacion
- Figura: banco vs simulacion
- Figura: comparativa LQR
- Figura: respuesta nominal
- Figura: polos LQR
- Pruebas GUI ESP32
- Monitoreo PWM/IMU

## God Nodes (most connected - your core abstractions)
1. `gui_animacion()` - 13 edges
2. `car_control_task()` - 12 edges
3. `app_main()` - 10 edges
4. `generar_figuras.m (figuras de resultados de la presentacion)` - 10 edges
5. `main()` - 9 edges
6. `onSimular()` - 9 edges
7. `gui_esp32()` - 9 edges
8. `correrSim()` - 8 edges
9. `modelo_miso_compuerta.slx` - 8 edges
10. `procesar()` - 8 edges

## Surprising Connections (you probably didn't know these)
- `IMU odometry distance estimation (start at 10 cm)` --semantically_similar_to--> `Cart Kalman observer (velocity + bias, lqe)`  [INFERRED] [semantically similar]
  control/estrategias_control.md → especificaciones/especificaciones_carro.md
- `Mid-ranging PI with deadzone 15-65%` --semantically_similar_to--> `Loop 2: mid-ranging PI (d_ref)`  [INFERRED] [semantically similar]
  control/estrategias_control.md → README.md
- `Potentiometer direct ADC conversion (0-1.65 V -> 0-90 deg)` --semantically_similar_to--> `Direct potentiometer sensor (K_pot = 0.01833 V/deg, 0.044 deg/LSB)`  [INFERRED] [semantically similar]
  control/estrategias_control.md → especificaciones/especificaciones_compuerta.md
- `Cart Kalman observer (velocity + bias, lqe)` --semantically_similar_to--> `IMU + Kalman distance observer`  [INFERRED] [semantically similar]
  especificaciones/especificaciones_carro.md → README.md
- `Cart longitudinal position PID (deadband 5 mm)` --semantically_similar_to--> `Loop 3: cart position PID`  [INFERRED] [semantically similar]
  especificaciones/especificaciones_carro.md → README.md

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Firmware projects built from esp32_carro_control/main sources** — code_c_esp32_carro_control_main_cmakelists_component, code_c_test_main_cmakelists_component, code_c_esp32_prueba_motores_main_cmakelists_component [EXTRACTED 1.00]
- **Wiki-linked subsystem specifications (architecture, fan, gate, cart, strategies)** — especificaciones_arquitectura_sistema_architecture, especificaciones_especificaciones_ventilador_san_ace_40, especificaciones_especificaciones_compuerta_passive_gate, especificaciones_especificaciones_carro_mobile_platform, control_estrategias_control_pid_cascada [EXTRACTED 1.00]
- **init_parametros gains flow to Simulink model and firmware header** — code_matlab_init_parametros, code_matlab_exportar_pid_c, code_c_esp32_carro_control_main_pid_params, code_matlab_crear_controlador_pid, code_matlab_modelo_miso_compuerta_controlador_pid [EXTRACTED 1.00]
- **Three-loop PID cascade (angle PID, mid-ranging PI, cart position PID)** — readme_lazo1_pid_angulo, readme_lazo2_pi_punto_medio, readme_lazo3_pid_posicion, readme_kalman_imu_observer, readme_reference_prefilter [EXTRACTED 1.00]
- **Same PID cascade control law in MATLAB sim, Simulink block and ESP32 firmware** — code_matlab_pid_cascada_simular, code_matlab_modelo_miso_compuerta_controlador_pid, code_c_esp32_carro_control_main_pid_cascada [EXTRACTED 1.00]
- **GUIs override parameters via ovr then simulate modelo_miso_compuerta** — code_matlab_gui_simulacion_correr, code_matlab_gui_animacion_corrersim, code_matlab_animar_sistema, code_matlab_init_parametros_ovr_override, code_matlab_init_parametros, code_matlab_modelo_miso_compuerta [EXTRACTED 1.00]
- **Pipeline de figuras de resultados para la presentacion** — outputs_presentacion_matlab_generar_figuras, outputs_presentacion_matlab_generar_figuras_correr, outputs_presentacion_matlab_generar_figuras_guardar, outputs_presentacion_index_slides [INFERRED 0.85]

## Communities (25 total, 5 thin omitted)

### Community 0 - "Presentacion LQR (antigua)"
Cohesion: 0.09
Nodes (24): Presentacion interactiva Car_Control (index.html), App (slide stage React component), Astrom & Murray, Feedback Systems (2021), Franklin, Powell, Emami-Naeini, Feedback Control of Dynamic Systems (2019), Linealizacion en 35 deg y 10 cm (G_vtheta, G_dtheta, G_car), MathWorks Control System Toolbox (lqr, lqe, icare), Ogata, Ingenieria de control moderna (2010), Planta compuerta-ventilador-carro (1 sensor, 2 actuadores) (+16 more)

### Community 1 - "Cascada PID en MATLAB"
Cohesion: 0.12
Nodes (23): pid_cascada.c (firmware), gui_animacion(), actualizarPrev(), buildOvr(), cargarDefaults(), correrAnimacionPersonalizada(), correrSim(), onBarrerAngulos() (+15 more)

### Community 2 - "Firmware base: UART y protocolo"
Cohesion: 0.09
Nodes (10): adc_reader_get_last_angle(), adc_reader_init(), adc_reader_start(), adc_reader_stop(), adc_sample_task(), angle_kalman_update(), app_main(), base_hub_task() (+2 more)

### Community 3 - "Enlace ESP-NOW"
Cohesion: 0.09
Nodes (11): espnow_base_init(), espnow_base_send(), espnow_recv_cb(), espnow_send_cb(), protocol_checksum(), espnow_car_init(), espnow_car_recv_cb(), espnow_car_send_cb() (+3 more)

### Community 4 - "Actuadores del carro"
Cohesion: 0.14
Nodes (19): app_main(), car_control_task(), actuators_emergency_stop(), car_motor_effective_percent(), car_set_motors(), car_set_motors_steer(), fan_set_pwm_percent(), motor_fan_pwm_init() (+11 more)

### Community 5 - "Estrategia de control (docs)"
Cohesion: 0.12
Nodes (25): IMU odometry distance estimation (start at 10 cm), Mid-ranging PI with deadzone 15-65%, Control strategies: three PID in cascade, Potentiometer direct ADC conversion (0-1.65 V -> 0-90 deg), System architecture: one measurement, two actuators, Cart Kalman observer (velocity + bias, lqe), Mobile cart platform with IMU (d = 10 cm - dx), Cart longitudinal position PID (deadband 5 mm) (+17 more)

### Community 6 - "GUI ESP32 tiempo real"
Cohesion: 0.13
Nodes (20): gui_esp32(), cargar_parametros(), cerrar(), desconectar(), enviarCmd(), guardar(), lineaCmd(), onConectar() (+12 more)

### Community 7 - "LQR+I SIMO de 5 estados (estrategia elegida)"
Cohesion: 0.14
Nodes (11): Anderson & Moore, Optimal Control: Linear Quadratic Methods (1990), Arquitectura: ESP32 base + ESP32 carro (ESP-NOW) + GUI MATLAB (UART), Bryson & Ho, Applied Optimal Control (1975), Espressif ESP-IDF Programming Guide: ESP-NOW, Filtro de Kalman (theta y distancia IMU MPU6050), Gain scheduling: 135 matrices K (15 angulos x 9 distancias), Glover & Doyle 1988, State-space formulae for H-inf controllers, Kalman 1960, A new approach to linear filtering (+3 more)

### Community 8 - "Controlador y Kalman del carro"
Cohesion: 0.14
Nodes (13): car_controller_init(), car_controller_step(), kalman_observer_get_state(), kalman_observer_init(), kalman_observer_reset(), kalman_observer_update(), clampf(), pid_cascada_reset() (+5 more)

### Community 9 - "Proyectos ESP-IDF y protocolo"
Cohesion: 0.12
Nodes (17): esp32_base_potenciometro project, base main component (main, adc_reader, uart_matlab, espnow_base), esp32_carro_control project, car main component (mpu6050, kalman_observer, motor_fan_pwm, car_controller, pid_cascada, espnow_car, status_led), esp32_prueba_motores project, motor-test main component (reuses car mpu6050.c), $CMD command frame (MATLAB -> base), ESP-NOW broadcast pairing (BASE_MAC_ADDR / CAR_MAC_ADDR) (+9 more)

### Community 10 - "Prueba de motores"
Cohesion: 0.31
Nodes (10): app_main(), barrido_ventilador(), comparar_frecuencias_ventilador(), fan_timer_freq(), prueba_direccion(), pulso(), pwm_channel(), set_dir() (+2 more)

### Community 11 - "Animacion carro lejos"
Cohesion: 0.24
Nodes (12): Animacion Carro Lejos (18 cm) - Cinematica del sistema, Cart-gate distance d (18 cm -> ~13 cm), Nominal distance d_nom (supervisor), Distance reference d_ref (oscillatory early, ~13.5 cm), Fan on cart (airflow onto gate), Fan PWM (starts 100%, settles ~68%), Gate angle theta (ref 35 deg, settles ~35 deg in ~5 s), IMU distance estimate (d IMU) (+4 more)

### Community 12 - "GUI de simulacion"
Cohesion: 0.31
Nodes (9): gui_simulacion(), autoSimular(), dibujar(), leerCampos(), leyendas(), limpiar(), marcarRef(), onBarrido() (+1 more)

### Community 13 - "Figura: carro actua"
Cohesion: 0.39
Nodes (9): Cart starts at 18 cm: theta tracks ~35 deg setpoint in ~1 s with small overshoot, Cart approaches: d 18 -> ~14.6 cm while u_PWM drops from saturation (~90%) to ~60%, Cart moves away: d 10 -> ~14 cm while u_PWM stays low (~11-13%) with chattering spikes, Cart distance d [cm], Insight: cart position trades off against fan effort (closer cart -> less PWM needed; farther -> PWM floor/chattering), Low setpoint 8 deg: theta overshoots to ~13.5 deg then settles in ~2-3 s, Fan command u_PWM [%], Figure: Cart Actuation Scenarios (2x2 time responses) (+1 more)

### Community 14 - "Figura: perturbaciones"
Cohesion: 0.25
Nodes (9): Scenario: Fan Loses 50% Thrust (t~3-15 s), Result: Fan Loss Largely Compensated (slow drift to ~33 deg, recovers), Result: Fast Initial Rise to 35 deg (~1 s, ~36 deg slight overshoot), Disturbance Rejection Figure (theta vs t, 3 scenarios), Gate Angle theta [deg] (metric), Reference Setpoint 35 deg, Scenario: Torque Disturbance -5 mN·m (t~4-7 s), Result: Torque Step Causes ~7-8 deg Offset While Active (28 / 43 deg), Returns to 35 deg After (+1 more)

### Community 16 - "Animacion de la presentacion"
Cohesion: 0.39
Nodes (8): Cart with fan and IMU (distance d to gate), Cart-gate distance plot (d real, d IMU, d_ref, d_nom; 18 cm to ~13 cm), Fan PWM plot (100% start, settles ~68%, 80% supervisor threshold), System Kinematics Animation (cart approaching, gate lifted by fan), Gate angle response plot (theta tracks ~35 deg ref in ~5 s), Hanging gate with pivot + potentiometer on inverted-L support, IMU distance estimate (noisy oscillating vs real d), Supervisor (cart approach when PWM saturates at 80%)

### Community 17 - "Figura: banco vs simulacion"
Cohesion: 0.36
Nodes (7): Gate Angle Theta: Bench vs Simulation (35 deg setpoint), Cart Distance d (IMU + Kalman), Emulated Bench (Banco emulado), Fan PWM Command u_PWM [%], Bench vs Simulation Comparison Figure, Kalman Filter Distance Estimation, Simulation Response

### Community 18 - "Figura: comparativa LQR"
Cohesion: 0.43
Nodes (7): Unmeasured Distance Disturbance (d 10 to 14 cm at t=3.5 s), Finding: LQR+I Rejects Cart-Distance Disturbance Far Better than PID / Loop Shaping, Controller Comparison: Step + Cart Retreat at t=3.5 s, Loop Shaping Controller (dip to ~20 deg, slowest recovery), LQR+I Controller (dip ~1 deg, best rejection), Fast PID (dip to ~22 deg), 35 deg Step Reference for Gate Angle theta

### Community 19 - "Figura: respuesta nominal"
Cohesion: 0.47
Nodes (6): Cart Distance d (10 cm drifting slowly to ~10.5 cm), Fan PWM Control Effort (oscillates 10-65%, settles ~31% with small ripple), F1 Nominal Response Figure (gate angle, fan PWM, cart distance), Gate Angle Step Response (theta to ~35 deg, settles ~1 s, small overshoot), Nominal Closed-Loop Simulation Scenario, Fan PWM Lower Saturation (~10% min, 0.1-0.35 s)

### Community 20 - "Figura: polos LQR"
Cohesion: 0.60
Nodes (5): Closed-Loop LQR+I Poles (~-15.5+/-18.5j, -12.3, -1.8, -1.0; zeta=0.64), Damping Ratio Improvement 0.32 -> 0.64 (poles shifted left, faster response), LQR with Integral Action (LQR+I), Open-Loop Poles (~-2.5+/-7.4j, -6.7, ~-1.4, 0; zeta=0.32), Pole Map: Open Loop vs Closed Loop LQR+I

## Ambiguous Edges - Review These
- `LQR with Integral Action (LQR+I)` → `Pole Map: Open Loop vs Closed Loop LQR+I`  [AMBIGUOUS]
  outputs/presentacion/img/f5_polos.png · relation: conceptually_related_to
- `Previous LQR+I SIMO gain-scheduling design (removed)` → `Mobile cart platform with IMU (d = 10 cm - dx)`  [AMBIGUOUS]
  especificaciones/especificaciones_carro.md · relation: conceptually_related_to
- `ESP-IDF v6.1 setup and flashing procedure` → `ESP32 C/ESP-IDF FreeRTOS firmware overview`  [AMBIGUOUS]
  README.md · relation: conceptually_related_to

## Knowledge Gaps
- **46 isolated node(s):** `QR (repo QR code component)`, `Tex (MathJax SVG renderer)`, `colorejes() (color de ejes yyaxis)`, `correr_comparativa() (runs simular_sistema)`, `estilo() (estilo de ejes)` (+41 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 91 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **5 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `generar_figuras.m (figuras de resultados de la presentacion)` connect `Presentacion LQR (antigua)` to `Cascada PID en MATLAB`?**
  _High betweenness centrality (0.120) - this node is a cross-community bridge._
- **Are the 11 inferred relationships involving `car_control_task()` (e.g. with `car_controller_step()` and `kalman_observer_get_state()`) actually correct?**
  _`car_control_task()` has 11 INFERRED edges - model-reasoned connections that need verification._
- **What connects `QR (repo QR code component)`, `Tex (MathJax SVG renderer)`, `colorejes() (color de ejes yyaxis)` to the rest of the system?**
  _46 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Presentacion LQR (antigua)` be split into smaller, more focused modules?**
  _Cohesion score 0.08695652173913043 - nodes in this community are weakly interconnected._
- **Why does `correr() (run init_parametros + sim modelo con overrides)` connect `Cascada PID en MATLAB` to `Presentacion LQR (antigua)`?**
  _High betweenness centrality (0.118) - this node is a cross-community bridge._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `LQR with Integral Action (LQR+I)` and `Pole Map: Open Loop vs Closed Loop LQR+I`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._
- **What is the exact relationship between `Previous LQR+I SIMO gain-scheduling design (removed)` and `Mobile cart platform with IMU (d = 10 cm - dx)`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._