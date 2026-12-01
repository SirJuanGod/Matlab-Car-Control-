%% crear_controlador_pid.m — Pone la cascada de PID en modelo_miso_compuerta.slx.
% Vacia el subsistema del controlador (antes Controlador_SIMO, el LQR) y lo reconstruye con
% bloques basicos como Controlador_PID:
%   Lazo1_PID_Angulo     theta_ref, theta_meas -> u_PWM (saturado) y u_raw (demanda)
%   Lazo2_PI_Punto_Medio u_raw -> d_ref
% El lazo 3 (PID de posicion del carro) ya esta en el subsistema Lazo_Carro_IMU y no se toca.
% Es la misma ley que pid_cascada.m y que pid_cascada.c del firmware. Se puede volver a correr:
% si el modelo ya tiene Controlador_PID, lo reconstruye con la version actual de este script.

run('init_parametros.m');
mdl = 'modelo_miso_compuerta';
load_system(mdl);

%% --- 1. Subsistema del controlador: conservar sus puertos y conexiones, vaciar el resto ---
if getSimulinkBlockHandle([mdl '/Controlador_SIMO']) ~= -1
    set_param([mdl '/Controlador_SIMO'], 'Name', 'Controlador_PID');
end
sub = [mdl '/Controlador_PID'];
assert(getSimulinkBlockHandle(sub) ~= -1, 'No se encontro el subsistema del controlador en %s', mdl);
set_param(sub, 'Description', ['Cascada de PID: lazo 1 PID de angulo (theta -> u_PWM), lazo 2 PI de ' ...
    'punto medio (demanda de PWM -> d_ref). El lazo 3 (posicion del carro) esta en Lazo_Carro_IMU.']);

lineas = find_system(sub, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
if ~isempty(lineas), delete_line(lineas); end
blq = find_system(sub, 'SearchDepth', 1, 'Type', 'block');
for i = 1:numel(blq)
    if strcmp(blq{i}, sub), continue; end
    if ~any(strcmp(get_param(blq{i}, 'BlockType'), {'Inport', 'Outport'}))
        delete_block(blq{i});
    end
end
if getSimulinkBlockHandle([sub '/d_nom']) ~= -1
    set_param([sub '/d_nom'], 'Name', 'u_raw');
end

% Registro de la demanda del PID (antes d_nom del supervisor)
if getSimulinkBlockHandle([mdl '/ToWks_dnom_out']) ~= -1
    set_param([mdl '/ToWks_dnom_out'], 'VariableName', 'uraw_out', 'Name', 'ToWks_uraw_out');
end

%% --- 2. Lazo 1: PID de angulo (paralelo, D sobre la medida, anti-windup por back-calculation) ---
L1 = [sub '/Lazo1_PID_Angulo'];
add_block('built-in/Subsystem', L1, 'Position', [200, 60, 340, 160]);
add_block('simulink/Sources/In1',  [L1 '/theta_ref'],  'Position', [20, 40, 50, 54]);
add_block('simulink/Sources/In1',  [L1 '/theta_meas'], 'Position', [20, 160, 50, 174], 'Port', '2');
add_block('simulink/Math Operations/Sum', [L1 '/Sum_e'], 'Inputs', '+-', 'Position', [90, 40, 110, 80]);
add_block('simulink/Math Operations/Gain', [L1 '/Gain_Kp'], 'Gain', 'pid_Kp', 'Position', [160, 20, 200, 50]);
add_block('simulink/Math Operations/Sum', [L1 '/Sum_I'], 'Inputs', '++', 'Position', [150, 80, 170, 120]);
add_block('simulink/Continuous/Integrator', [L1 '/Int_xi'], 'InitialCondition', '0', 'Position', [200, 85, 230, 115]);
add_block('simulink/Math Operations/Gain', [L1 '/Gain_Ki'], 'Gain', 'pid_Ki', 'Position', [260, 85, 300, 115]);
add_block('simulink/Continuous/Transfer Fcn', [L1 '/Derivada_filtrada'], ...
    'Numerator', '[-pid_Kd*pid_N 0]', 'Denominator', '[1 pid_N]', 'Position', [160, 150, 260, 190]);
add_block('simulink/Math Operations/Sum', [L1 '/Sum_PID'], 'Inputs', '+++', 'Position', [340, 50, 360, 160]);
add_block('simulink/Discontinuities/Saturation', [L1 '/Sat_PWM'], ...
    'UpperLimit', 'pwm_max', 'LowerLimit', 'pwm_min', 'Position', [400, 90, 440, 120]);
add_block('simulink/Math Operations/Sum', [L1 '/Sum_aw'], 'Inputs', '+-', 'Position', [400, 200, 420, 240]);
add_block('simulink/Math Operations/Gain', [L1 '/Gain_Kt'], 'Gain', 'pid_Kt/pid_Ki', ...
    'Orientation', 'left', 'Position', [300, 205, 340, 235]);
add_block('simulink/Sinks/Out1', [L1 '/u_pwm'], 'Position', [500, 98, 530, 112]);
add_block('simulink/Sinks/Out1', [L1 '/u_raw'], 'Position', [500, 158, 530, 172], 'Port', '2');

add_line(L1, 'theta_ref/1', 'Sum_e/1', 'autorouting', 'on');
add_line(L1, 'theta_meas/1', 'Sum_e/2', 'autorouting', 'on');
add_line(L1, 'theta_meas/1', 'Derivada_filtrada/1', 'autorouting', 'on');
add_line(L1, 'Sum_e/1', 'Gain_Kp/1', 'autorouting', 'on');
add_line(L1, 'Sum_e/1', 'Sum_I/1', 'autorouting', 'on');
add_line(L1, 'Sum_I/1', 'Int_xi/1', 'autorouting', 'on');
add_line(L1, 'Int_xi/1', 'Gain_Ki/1', 'autorouting', 'on');
add_line(L1, 'Gain_Kp/1', 'Sum_PID/1', 'autorouting', 'on');
add_line(L1, 'Gain_Ki/1', 'Sum_PID/2', 'autorouting', 'on');
add_line(L1, 'Derivada_filtrada/1', 'Sum_PID/3', 'autorouting', 'on');
add_line(L1, 'Sum_PID/1', 'Sat_PWM/1', 'autorouting', 'on');
add_line(L1, 'Sat_PWM/1', 'u_pwm/1', 'autorouting', 'on');
add_line(L1, 'Sum_PID/1', 'u_raw/1', 'autorouting', 'on');
add_line(L1, 'Sat_PWM/1', 'Sum_aw/1', 'autorouting', 'on');
add_line(L1, 'Sum_PID/1', 'Sum_aw/2', 'autorouting', 'on');
add_line(L1, 'Sum_aw/1', 'Gain_Kt/1', 'autorouting', 'on');
add_line(L1, 'Gain_Kt/1', 'Sum_I/2', 'autorouting', 'on');

%% --- 3. Lazo 2: PI de punto medio (demanda filtrada con zona muerta -> d_ref) ---
L2 = [sub '/Lazo2_PI_Punto_Medio'];
add_block('built-in/Subsystem', L2, 'Position', [420, 180, 560, 240]);
add_block('simulink/Sources/In1', [L2 '/u_raw'], 'Position', [20, 63, 50, 77]);
add_block('simulink/Discontinuities/Saturation', [L2 '/Recorte'], ...
    'UpperLimit', 'mr_u_clip(2)', 'LowerLimit', 'mr_u_clip(1)', 'Position', [80, 55, 120, 85]);
add_block('simulink/Math Operations/Sum', [L2 '/Sum_filtro'], 'Inputs', '+-', 'Position', [150, 50, 170, 90]);
add_block('simulink/Math Operations/Gain', [L2 '/Gain_inv_tau'], 'Gain', '1/mr_tau', 'Position', [190, 55, 230, 85]);
add_block('simulink/Continuous/Integrator', [L2 '/Filtro_demanda'], ...
    'InitialCondition', '(mr_u_lo + mr_u_hi)/2', 'Position', [250, 55, 280, 85]);
add_block('simulink/Discontinuities/Dead Zone', [L2 '/Banda_PWM'], ...
    'LowerValue', 'mr_u_lo', 'UpperValue', 'mr_u_hi', 'Position', [320, 55, 360, 85]);
add_block('simulink/Math Operations/Gain', [L2 '/Gain_Kp'], 'Gain', 'mr_Kp', 'Position', [400, 20, 440, 50]);
add_block('simulink/Continuous/Integrator', [L2 '/Int_xm'], 'InitialCondition', '0', 'LimitOutput', 'on', ...
    'UpperSaturationLimit', 'mr_lim(2)/mr_Ki', 'LowerSaturationLimit', 'mr_lim(1)/mr_Ki', ...
    'Position', [400, 90, 430, 120]);
add_block('simulink/Math Operations/Gain', [L2 '/Gain_Ki'], 'Gain', 'mr_Ki', 'Position', [460, 90, 500, 120]);
add_block('simulink/Math Operations/Sum', [L2 '/Sum_PI'], 'Inputs', '++', 'Position', [540, 50, 560, 90]);
add_block('simulink/Discontinuities/Saturation', [L2 '/Sat_dd'], ...
    'UpperLimit', 'mr_lim(2)', 'LowerLimit', 'mr_lim(1)', 'Position', [590, 55, 630, 85]);
add_block('simulink/Math Operations/Gain', [L2 '/cm_a_m'], 'Gain', '-1/100', 'Position', [660, 55, 700, 85]);
add_block('simulink/Sources/Constant', [L2 '/Const_d_ini'], 'Value', 'd_ini', 'Position', [660, 110, 700, 130]);
add_block('simulink/Math Operations/Sum', [L2 '/Sum_dref'], 'Inputs', '++', 'Position', [730, 60, 750, 100]);
add_block('simulink/Sinks/Out1', [L2 '/d_ref'], 'Position', [790, 73, 820, 87]);

add_line(L2, 'u_raw/1', 'Recorte/1', 'autorouting', 'on');
add_line(L2, 'Recorte/1', 'Sum_filtro/1', 'autorouting', 'on');
add_line(L2, 'Sum_filtro/1', 'Gain_inv_tau/1', 'autorouting', 'on');
add_line(L2, 'Gain_inv_tau/1', 'Filtro_demanda/1', 'autorouting', 'on');
add_line(L2, 'Filtro_demanda/1', 'Sum_filtro/2', 'autorouting', 'on');
add_line(L2, 'Filtro_demanda/1', 'Banda_PWM/1', 'autorouting', 'on');
add_line(L2, 'Banda_PWM/1', 'Gain_Kp/1', 'autorouting', 'on');
add_line(L2, 'Banda_PWM/1', 'Int_xm/1', 'autorouting', 'on');
add_line(L2, 'Int_xm/1', 'Gain_Ki/1', 'autorouting', 'on');
add_line(L2, 'Gain_Kp/1', 'Sum_PI/1', 'autorouting', 'on');
add_line(L2, 'Gain_Ki/1', 'Sum_PI/2', 'autorouting', 'on');
add_line(L2, 'Sum_PI/1', 'Sat_dd/1', 'autorouting', 'on');
add_line(L2, 'Sat_dd/1', 'cm_a_m/1', 'autorouting', 'on');
add_line(L2, 'cm_a_m/1', 'Sum_dref/1', 'autorouting', 'on');
add_line(L2, 'Const_d_ini/1', 'Sum_dref/2', 'autorouting', 'on');
add_line(L2, 'Sum_dref/1', 'd_ref/1', 'autorouting', 'on');

%% --- 4. Conexiones del controlador ---
% Entradas: 1 theta_ref, 2 theta_meas, 3 d_est, 4 d_real (3 y 4 no se usan: la distancia solo
% la usa el lazo 3, dentro de Lazo_Carro_IMU). Salidas: 1 u_pwm, 2 d_ref, 3 u_raw.
add_block('simulink/Sinks/Terminator', [sub '/Term_d_est'],  'Position', [120, 260, 140, 280]);
add_block('simulink/Sinks/Terminator', [sub '/Term_d_real'], 'Position', [120, 310, 140, 330]);
add_line(sub, 'theta_ref/1', 'Lazo1_PID_Angulo/1', 'autorouting', 'on');
add_line(sub, 'theta_meas/1', 'Lazo1_PID_Angulo/2', 'autorouting', 'on');
add_line(sub, 'd_est/1', 'Term_d_est/1', 'autorouting', 'on');
add_line(sub, 'd_real/1', 'Term_d_real/1', 'autorouting', 'on');
add_line(sub, 'Lazo1_PID_Angulo/1', 'u_pwm/1', 'autorouting', 'on');
add_line(sub, 'Lazo1_PID_Angulo/2', 'Lazo2_PI_Punto_Medio/1', 'autorouting', 'on');
add_line(sub, 'Lazo1_PID_Angulo/2', 'u_raw/1', 'autorouting', 'on');
add_line(sub, 'Lazo2_PI_Punto_Medio/1', 'd_ref/1', 'autorouting', 'on');

try   % ordenar el diagrama (R2018b o posterior)
    Simulink.BlockDiagram.arrangeSystem(L1);
    Simulink.BlockDiagram.arrangeSystem(L2);
    Simulink.BlockDiagram.arrangeSystem(sub);
catch
end

save_system(mdl);
fprintf('Controlador_PID creado en %s.slx (lazo 1: PID de angulo, lazo 2: PI de punto medio).\n', mdl);
