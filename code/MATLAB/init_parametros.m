% Nota: no se hace 'clear' aqui para preservar variables del llamador
% (ani, txt_esc, ovr, etc.). Todas las variables de este script se
% asignan explicitamente, por lo que no quedan valores residuales.
clc;
%% Constantes Generales
g       = 9.81;          % [m/s^2] aceleracion de la gravedad
rho_air = 1.225;         % [kg/m^3] densidad del aire a nivel del mar

%% Compuerta Fisica 
gate_t      = 0.0015;    % [m] espesor del material 
gate_W      = 0.15;      % [m] ancho de la compuerta 
gate_L      = 0.20;      % [m] largo de la compuerta 
gate_A      = gate_W * gate_L; % [m^2] area expuesta total 
m_g         = 0.015;     % [kg] masa total de la compuerta 
l_c         = 0.10;      % [m] distancia del pivote al centro de masa 
J_g         = 0.0002;    % [kg*m^2] momento de inercia respecto al eje de giro
b_c         = 0.0010;    % [N*m*s/rad] amortiguamiento viscoso del pivote
tau_f       = 0.0001;    % [N*m] friccion de Coulomb/estatica en el pivote
theta_min   = 0.0;       % [rad] limite mecanico inferior (reposo)
theta_max   = pi/2;      % [rad] limite mecanico superior (90 deg)
tau_stop    = 0.005;     % [s] constante de tiempo del tope mecanico (choque inelastico)

%% Sensor de Angulo (Potenciometro 0 - 3.3 V, ADC 12 bits del ESP32)
V_pot_min   = 0.0;       % [V] voltaje a 0 deg
V_pot_mid   = 0.825;     % [V] voltaje a 45 deg
V_pot_max   = 1.65;      % [V] voltaje a 90 deg
K_pot_deg   = V_pot_max / 90.0;   % [V/deg] 0.018333 V/deg (18.33 mV/deg)
K_pot_rad   = V_pot_max / (pi/2); % [V/rad] ~1.0504 V/rad

adc_bits    = 12;                  % [-] resolucion del ADC del ESP32 (0 - 4095)
adc_counts  = 2^adc_bits - 1;      % 4095 cuentas
adc_Vref    = 3.3;                 % [V] rango nativo 0 - 3.3 V
adc_res_V   = adc_Vref/adc_counts;    % [V/LSB] voltaje por cuenta (aprox 0.0008 V)
adc_res_deg = adc_res_V / K_pot_deg;  % [deg/LSB] ~0.0440 deg/LSB

%% Ventilador (Actuador Aerodinamico: Sanyo Denki San Ace 40)
fan_Vnom    = 24.0;      % [V] voltaje nominal de operacion (L298N a 24 VDC)
fan_tau     = 0.15;      % [s] constante de tiempo del ventilador (polo en -6.67 rad/s)
pwm_min     = 10.0;      % [%] ciclo de trabajo minimo del ventilador (limite de saturacion)
pwm_max     = 90.0;      % [%] ciclo de trabajo maximo del ventilador (limite de saturacion)

% d0 = distancia de REFERENCIA aerodinamica; no cambia.
d0          = 0.10;      % [m] distancia de referencia carro-compuerta (10 cm)
k_m         = 0.00030;   % [N*m/%] torque aerodinamico a d=d0 por cada 1% de PWM 

%% Carro Movil
m_car        = 0.421;    % [kg] masa del carro completo
car_b        = 3.5;      % [N*s/m] amortiguamiento lineal
car_F_max    = 3.0;      % [N] empuje maximo de traccion (2 motorreductores TGP01D-A130)
d_ini_cm     = 10.0;     % [cm] distancia inicial de arranque (10 cm)
d_min        = 0.05;     % [m] distancia minima permitida (5 cm)
d_max        = 0.25;     % [m] distancia maxima permitida (25 cm)
car_deadband = 0.005;    % [m] banda muerta del lazo de posicion (+/-5 mm)

% Lazo 3 de la cascada: PID de posicion del carro (u_car en % de empuje maximo; positivo = avanzar).
% La derivada actua sobre la velocidad estimada (no sobre el error) y hay banda muerta de car_deadband.
car_Kp = 130;            % [%/m]
car_Ki = 10;             % [%/(m*s)]
car_Kd = 5;              % [%*s/m]

ceros_car = roots([car_Kd, car_Kp, car_Ki]);

% Sensores IMU (acelerometro longitudinal; positivo = avanzar hacia la compuerta):
imu_bias      = 0.02;    % [m/s^2]
imu_noise_pow = 1e-5;    % [(m/s^2)^2*s]
imu_Ts        = 0.01;    % [s]
obs_qv        = 0.5;     % covarianza de proceso para velocidad
obs_qb        = 1.0;     % covarianza de proceso para sesgo

%% Condiciones Iniciales y Referencia
theta_ref_deg = 35.0;    % [deg] angulo de consigna deseado
theta0_deg    = 0.0;     % [deg] angulo inicial 
t_sim         = 10.0;    % [s] tiempo de simulacion
tau_ref       = 0.15;    % [s] filtro de primer orden de la referencia
ref_rate_deg  = 200.0;   % [deg/s] velocidad maxima de la referencia
usar_imu      = 1;       % 1: el controlador usa d estimada (IMU+Kalman); 0: d real (ideal)
fan_fac       = 1.0;     % [-] 1 = sin degradacion; 0.4 = pierde 60 %. Solo afecta a la planta
fan_t0        = 3.0;     % [s] inicio de la degradacion del ventilador
fan_dur       = 12.0;    % [s] duracion de la rampa de degradacion
gov_deg       = 90.0;    % [deg] gobernador de referencia: theta_ref <= theta_medida + gov_deg
                         %       (levanta la compuerta suave desde el suelo; 90 = desactivado)

%% Control por PID en cascada (ver pid_cascada.m y diseno_polos_ceros.m)
% Tres PID en serie, del mas rapido al mas lento:
%   Lazo 1  PID de angulo:      theta_ref - theta_meas  ->  u_PWM del ventilador
%   Lazo 2  PI de punto medio:  u_PWM (demanda del lazo 1)  ->  d_ref del carro
%   Lazo 3  PID de posicion:    d_ref - d_est  ->  u_car de los motores (seccion "Carro Movil")

% Lazo 1: PID de angulo. Paralelo, derivada sobre la medida con filtro N y anti-windup por
% back-calculation (tracking). Sintonizado sobre la simulacion no lineal (pid_cascada.m):
% sobrepico <= 2 deg de 20 a 60 deg; PM 81 deg y Ms 1.43 en (35 deg, 10 cm); PM >= 28 deg y
% GM >= 10 dB en el peor caso del rango de trabajo (60 deg, 7 cm).
pid_Kp = 15.0;           % [%/rad]
pid_Ki = 100.0;          % [%/(rad*s)]
pid_Kd = 2.5;            % [%*s/rad]
pid_N  = 30.0;           % [rad/s] polo del filtro de la derivada (limita el ruido del ADC)
pid_Kt = 10.0;           % [1/s]   ganancia de tracking del anti-windup (back-calculation)

% Lazo 2: PI de punto medio (mid-ranging). Mantiene la demanda de PWM dentro de
% [mr_u_lo, mr_u_hi]: si el ventilador no alcanza acerca el carro, si sobra lo aleja.
% Dentro de la banda la integral se congela y el carro no se mueve.
mr_u_lo  = 15;           % [%]  por debajo, el carro se aleja (theta_ref menor que el minimo con 10 %)
mr_u_hi  = 65;           % [%]  por encima, el carro se acerca (ventilador cerca de saturar)
mr_tau   = 0.5;          % [s]  filtro de la demanda de PWM (separa este lazo del lazo 1)
mr_Kp    = 0.04;         % [cm/%]
mr_Ki    = 0.05;         % [cm/(%*s)]
mr_d_min = 0.07;         % [m]  el lazo 2 no acerca el carro a menos de esto (margen del lazo 1)
mr_u_clip = [-10 130];   % [%]  recorte de la demanda antes del filtro

% Perturbacion externa de torque sobre la compuerta (pulso rectangular):
pert_tau_mNm = 0.5;      % [mN*m] amplitud (0 = sin perturbacion)
pert_t_on    = 4.0;      % [s] instante de inicio
pert_dur     = 2.0;      % [s] duracion

%% Geometria visual del montaje (para animacion cinematica)
% Estas constantes describen las dimensiones fisicas reales del montaje [cm]
H_pivote    = 24;      % [cm] altura del pivote sobre el suelo
car_len_cm  = 16;      % [cm] longitud del chasis del carro
wheel_r_cm  = 3.25;    % [cm] radio de las ruedas
y_chasis_lo = 3.5;     % [cm] altura inferior del chasis (sobre el suelo)
y_chasis_hi = 10;      % [cm] altura superior del chasis
fan_w_cm    = 4.0;     % [cm] ancho del ventilador (40 mm)
fan_t_cm    = 2.8;     % [cm] profundidad del ventilador (28 mm)
x_post_cm   = -26;     % [cm] posicion x del poste de la L invertida

%% Sobrescritura desde Interfaz de Usuario
if exist('ovr','var') && isstruct(ovr)
    fn_ovr = fieldnames(ovr);
    for i_ovr = 1:numel(fn_ovr)
        eval([fn_ovr{i_ovr} ' = ovr.' fn_ovr{i_ovr} ';']);
    end
end
clear ovr fn_ovr i_ovr

% Magnitudes derivadas:
theta_ref = deg2rad(theta_ref_deg);
theta0    = deg2rad(theta0_deg);
d_ini     = d_ini_cm / 100;      % [m] distancia inicial real del carro
d_eq      = d_ini;               % [m] distancia nominal de linealizacion

% Observador de Kalman de la IMU: estados [v_adv; sesgo], entradas [F; a_meas]
R_obs  = imu_noise_pow / imu_Ts;
A_obs  = [-car_b/m_car, 0; 0, 0];
C_obs  = [-car_b/m_car, 1];
L_obs  = lqe(A_obs, eye(2), C_obs, diag([obs_qv, obs_qb]), R_obs);
D_obs  = 1/m_car;                          % la fuerza F entra tambien en la salida a = (F-b*v)/m
obs_A  = A_obs - L_obs*C_obs;
obs_B  = [[1/m_car; 0] - L_obs*D_obs, L_obs];

%% Linealizacion Formal de la Planta (Polos y Ceros en Lazo Abierto)
th_lin = min(max(theta_ref, deg2rad(10)), deg2rad(80));
u_eq_ref = (m_g * g * l_c * sin(th_lin)) / k_m; % [%] PWM de sostenimiento (gravedad ~ sin(theta): compuerta colgante)

% Coeficientes de la funcion de transferencia G_p(s) = b2 / (s^2 + a22_pos*s - a21):
a21 = -(m_g * g * l_c * cos(th_lin)) / J_g; % rigidez gravitacional RESTAURADORA (negativa): planta estable
a22 = -b_c / J_g;                          % amortiguamiento viscoso
b2  = k_m / J_g;                           % ganancia de entrada

% Polos de la planta en lazo abierto: s^2 + (b_c/J_g)*s - a21 = 0
polos_ol = roots([1, -a22, -a21]);
p_rhp = polos_ol(real(polos_ol) > 0); % semiplano derecho (vacio: la compuerta colgante es estable)
p_lhp = polos_ol(real(polos_ol) < 0); % polos estables (par oscilatorio poco amortiguado)

% Matrices de estado de la planta pura [delta_theta; delta_omega]:
A_p = [0, 1; a21, a22];
B_p = [0; b2];
C_p = [1, 0];
D_p = 0;

%% --- 9. Magnitudes derivadas de la cascada ---
% Funciones de transferencia lineales en (theta_ref, d_ini): usadas por diseno_polos_ceros.m
G_fan   = tf(1, [fan_tau, 1]);                                  % u_PWM -> v_fan
G_comp  = tf(k_m*(d0/d_ini)^2/J_g, [1, -a22, -a21]);            % v_fan -> theta [rad/%]
C_theta = pid(pid_Kp, pid_Ki, pid_Kd, 1/pid_N);                 % lazo 1 (Tf = 1/N)
C_mr    = pid(mr_Kp, mr_Ki);                                    % lazo 2 [cm/%]
ceros_pid = roots([pid_Kd, pid_Kp, pid_Ki]);
mr_lim  = [d_ini - d_max, d_ini - mr_d_min]*100;                % [cm] salida del lazo 2 (acercamiento)
u_eq0   = min(max(m_g*g*l_c*sin(theta0)/(k_m*(d0/d_ini)^2), 0), pwm_max); % [%] estado inicial del ventilador

fprintf('=================================================================\n');
fprintf('  PARAMETROS DEL SISTEMA (init_parametros.m)\n');
fprintf('=================================================================\n');
fprintf('  * Planta G_p(s):             %.2f / (s^2 + %.2f s + %.2f)\n', b2, -a22, -a21);
fprintf('  * Polos de la planta:        %s rad/s\n', mat2str(round(polos_ol.', 3)));
fprintf('  * Sensor potenciometro:      0V=0 deg | %.3fV=45 deg | %.2fV=90 deg (K_pot = %.5f V/deg)\n', V_pot_mid, V_pot_max, K_pot_deg);
fprintf('  * ADC:                       %d bits (%d cuentas), %.4f deg/LSB\n', adc_bits, adc_counts, adc_res_deg);
fprintf('  * PWM de equilibrio nominal: %.2f %%\n', u_eq_ref);
fprintf('  * Lazo 1 PID angulo:         Kp=%.2f, Ki=%.2f, Kd=%.2f, N=%.0f (ceros en s=%s)\n', ...
    pid_Kp, pid_Ki, pid_Kd, pid_N, mat2str(round(ceros_pid.', 2)));
fprintf('  * Lazo 2 PI punto medio:     Kp=%.3f cm/%%, Ki=%.3f cm/(%%s), banda [%g, %g] %%\n', mr_Kp, mr_Ki, mr_u_lo, mr_u_hi);
fprintf('  * Lazo 3 PID carro:          Kp=%.2f, Ki=%.2f, Kd=%.2f (ceros en s=%.2f, s=%.2f)\n', ...
    car_Kp, car_Ki, car_Kd, ceros_car(1), ceros_car(2));
fprintf('=================================================================\n');
