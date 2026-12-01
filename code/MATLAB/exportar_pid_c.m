%% exportar_pid_c.m — Genera pid_params.h para el firmware del carro desde init_parametros.m.
% Unica fuente de las ganancias de la cascada de PID: tras cambiar init_parametros.m, volver a
% correr este script y recompilar el firmware (code/C/esp32_carro_control).

run('init_parametros.m');
salida = fullfile(fileparts(mfilename('fullpath')), '..', 'C', 'esp32_carro_control', 'main', 'pid_params.h');

f = fopen(salida, 'w');
c = onCleanup(@() fclose(f));
fprintf(f, '// Generado por code/MATLAB/exportar_pid_c.m desde init_parametros.m: no editar a mano.\n');
fprintf(f, '#ifndef PID_PARAMS_H\n#define PID_PARAMS_H\n');

constantes = {
    '// Lazo 1: PID de angulo (theta -> PWM del ventilador)', [], ''
    'PID_KP',          pid_Kp,               'ganancia proporcional [%/rad]'
    'PID_KI',          pid_Ki,               'ganancia integral [%/(rad*s)]'
    'PID_KD',          pid_Kd,               'ganancia derivativa [%*s/rad]'
    'PID_N',           pid_N,                'polo del filtro de la derivada [rad/s]'
    'PID_KT',          pid_Kt,               'ganancia de tracking del anti-windup [1/s]'
    'PID_PWM_MIN',     pwm_min,              'saturacion del PWM [%]'
    'PID_PWM_MAX',     pwm_max,              'saturacion del PWM [%]'
    'PID_TAU_REF',     tau_ref,              'prefiltro de la referencia [s]'
    'PID_REF_RATE',    deg2rad(ref_rate_deg),'limite de rampa de la referencia [rad/s]'
    'PID_GOV_RAD',     deg2rad(gov_deg),     'gobernador: theta_ref <= theta_meas + esto [rad]'
    '// Lazo 2: PI de punto medio (demanda de PWM -> d_ref)', [], ''
    'MR_U_LO',         mr_u_lo,              'por debajo de esta demanda el carro se aleja [%]'
    'MR_U_HI',         mr_u_hi,              'por encima de esta demanda el carro se acerca [%]'
    'MR_TAU',          mr_tau,               'filtro de la demanda de PWM [s]'
    'MR_KP',           mr_Kp,                'ganancia proporcional [cm/%]'
    'MR_KI',           mr_Ki,                'ganancia integral [cm/(%*s)]'
    'MR_U_CLIP_LO',    mr_u_clip(1),         'recorte de la demanda antes del filtro [%]'
    'MR_U_CLIP_HI',    mr_u_clip(2),         'recorte de la demanda antes del filtro [%]'
    'MR_D_MIN_M',      mr_d_min,             'el lazo 2 no acerca el carro a menos de esto [m]'
    'MR_D_MAX_M',      d_max,                'el lazo 2 no aleja el carro a mas de esto [m]'
    'MR_D_INI_M',      d_ini,                'distancia de arranque, centro del lazo 2 [m]'
    '// Lazo 3: PID de posicion del carro (d_ref -> u_car)', [], ''
    'CAR_KP',          car_Kp,               'ganancia proporcional [%/m]'
    'CAR_KI',          car_Ki,               'ganancia integral [%/(m*s)]'
    'CAR_KD',          car_Kd,               'ganancia derivativa sobre la velocidad [%*s/m]'
};
for k = 1:size(constantes, 1)
    if isempty(constantes{k, 2})
        fprintf(f, '\n%s\n', constantes{k, 1});
    else
        fprintf(f, '#define %-14s %#.9gf  // %s\n', constantes{k, :});
    end
end
fprintf(f, '\n#endif // PID_PARAMS_H\n');
fprintf('Escrito %s\n', salida);
