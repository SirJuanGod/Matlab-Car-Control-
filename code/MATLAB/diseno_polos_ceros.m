%% diseno_polos_ceros.m — Analisis lineal de los tres lazos de la cascada.
%   Lazo 1: control de angulo (ctrl_tipo en init_parametros.m: PID, adelanto-atraso o realimentacion
%           de estados) sobre compuerta + ventilador; margenes en todo el rango (theta, d) y
%           comparacion de los tres controladores (ver tambien diseno_controladores.m)
%   Lazo 3: PID de posicion del carro (polos y ceros del lazo cerrado)
%   Lazo 2: PI de punto medio sobre [lazo 3 cerrado] -> PWM de equilibrio
% Los lazos se analizan de adentro hacia afuera: cada lazo exterior ve al interior ya cerrado,
% y el exterior debe ser varias veces mas lento que el interior (separacion de escalas).

clear; clc; close all;
run('init_parametros.m');
s = tf('s');

%% --- 1. Lazo 1: control de angulo ---
% Planta vista por el lazo 1 en (theta, d): ventilador + compuerta linealizada. Para la
% realimentacion de estados se usa su equivalente roto en la entrada de la planta (C_ep_eq).
planta1 = @(th_deg, d) tf(k_m*(d0/d)^2/J_g, [1, b_c/J_g, m_g*g*l_c*cosd(th_deg)/J_g]) * G_fan;
L1 = C_lazo1 * planta1(theta_ref_deg, d_ini);
T1 = minreal(C_ref1 * planta1(theta_ref_deg, d_ini) / (1 + L1));   % theta_ref -> theta
mg1 = allmargin(L1);
fprintf('=================================================================\n');
fprintf('  LAZO 1: %s  (theta = %g deg, d = %g cm)\n', upper(ctrl_nombres{ctrl_tipo}), theta_ref_deg, d_ini*100);
fprintf('=================================================================\n');
switch ctrl_tipo
    case 1
        fprintf('  * C(s) = %.2f + %.2f/s + %.2f s/(s/%.0f + 1)\n', pid_Kp, pid_Ki, pid_Kd, pid_N);
    case 2
        fprintf('  * C(s) = %.1f (s + %.3f)/(s + %.2f) * (s + %.3f)/(s + %.4f) + u_eq(theta_ref, d)\n', ...
                ll_K, ll_zl, ll_pl, ll_zg, ll_pg);
    case 3
        fprintf('  * u = %.2f x_i - [%.3f %.3f %.3f] [theta; omega; v_fan], polos %s\n', ...
                ep_Ki, ep_K1, ep_K2, ep_K3, mat2str(round(ep_polos, 2)));
end
fprintf('  * Ceros del controlador: %s rad/s\n', mat2str(round(zero(C_lazo1).', 2)));
fprintf('  * PM = %.1f deg en %.2f rad/s | GM = %.1f dB | Ms = %.2f\n', min(mg1.PhaseMargin), ...
        mg1.PMFrequency(1), 20*log10(min(mg1.GainMargin)), norm(feedback(1, L1), inf));
fprintf('  * Polos en lazo cerrado: %s\n', mat2str(round(pole(T1).', 2)));
fprintf('  * Ancho de banda: %.2f rad/s\n', bandwidth(T1));

% Robustez en el rango de trabajo: la ganancia aerodinamica crece como (d0/d)^2
th_tab = [20 35 50 60 70];  d_tab = [mr_d_min, 0.08, 0.10, 0.15, 0.20, 0.25];
fprintf('\n  Margenes del lazo 1 en el rango de trabajo (PM [deg] / GM [dB]):\n');
fprintf('  %8s', 'th \ d');
for d_j = d_tab, fprintf('%14s', sprintf('%g cm', d_j*100)); end
fprintf('\n');
for th_i = th_tab
    fprintf('  %6g  ', th_i);
    for d_j = d_tab
        m = allmargin(C_lazo1 * planta1(th_i, d_j));
        if m.Stable
            fprintf('   %5.1f/%5.1f', min(m.PhaseMargin), 20*log10(min(m.GainMargin)));
        else
            fprintf('   %11s', 'INESTABLE');
        end
    end
    fprintf('\n');
end

% Los tres controladores en el punto de diseno y en el peor caso del rango de trabajo
fprintf('\n  Comparacion de los controladores del lazo 1 (PM [deg] / GM [dB] / Ms):\n');
fprintf('  %-28s %22s %22s\n', '', sprintf('%g deg, %g cm', dis_theta_deg, dis_d*100), '60 deg, 7 cm');
for j = 1:3
    fprintf('  %-28s', ctrl_nombres{j});
    for pto = [dis_theta_deg, dis_d; 60, 0.07]'
        Lj = C_lazos{j} * planta1(pto(1), pto(2));
        mj = allmargin(Lj);
        fprintf('     %5.1f / %4.1f / %4.2f', min(mj.PhaseMargin), 20*log10(min(mj.GainMargin)), norm(feedback(1, Lj), inf));
    end
    fprintf('\n');
end

%% --- 2. Lazo 3: PID de posicion del carro ---
% d_ref -> d con la derivada sobre la velocidad: T3 = (kp s + ki)/(m s^3 + (b + kd) s^2 + kp s + ki)
kp3 = car_Kp*car_F_max/100;  ki3 = car_Ki*car_F_max/100;  kd3 = car_Kd*car_F_max/100;
T3 = tf([kp3, ki3], [m_car, car_b + kd3, kp3, ki3]);
fprintf('\n=================================================================\n');
fprintf('  LAZO 3: PID DE POSICION DEL CARRO\n');
fprintf('=================================================================\n');
fprintf('  * kp = %.2f N/m, ki = %.2f N/(m s), kd = %.2f N s/m\n', kp3, ki3, kd3);
fprintf('  * Polos en lazo cerrado: %s\n', mat2str(round(pole(T3).', 3)));
fprintf('  * Cero: %.3f (casi cancela el polo lento)\n', -ki3/kp3);
S3 = stepinfo(T3);
fprintf('  * Escalon: subida %.2f s, sobrepico %.1f %%, asentamiento %.2f s\n', S3.RiseTime, S3.Overshoot, S3.SettlingTime);

%% --- 3. Lazo 2: PI de punto medio ---
% Con el lazo 1 cerrado, en regimen el PWM vale u_eq = m g l sin(theta)/(k_m (d0/d)^2),
% asi que acercar el carro 1 cm baja la demanda en 2 u_eq/d [%/cm]. El lazo 2 ve:
%   d_ref -> (lazo 3) -> d -> (2 u_eq / d) -> PWM -> filtro 1/(mr_tau s + 1)
u_eq_nom = m_g*g*l_c*sind(theta_ref_deg)/k_m;
k_ud = 2*u_eq_nom/(d_ini*100);                         % [%/cm]
L2 = C_mr * k_ud * T3 * tf(1, [mr_tau, 1]);
mg2 = allmargin(L2);
fprintf('\n=================================================================\n');
fprintf('  LAZO 2: PI DE PUNTO MEDIO (activo fuera de [%g, %g] %%)\n', mr_u_lo, mr_u_hi);
fprintf('=================================================================\n');
fprintf('  * Sensibilidad del PWM a la distancia: %.2f %%/cm (theta = %g deg)\n', k_ud, theta_ref_deg);
fprintf('  * PM = %.1f deg en %.2f rad/s (el lazo 1 cruza en %.2f rad/s)\n', ...
        min(mg2.PhaseMargin), mg2.PMFrequency(1), mg1.PMFrequency(1));
fprintf('  * Peor caso (ventilador al 30 %%, k = %.1f %%/cm): PM = %.1f deg\n', k_ud/0.3, ...
        min(getfield(allmargin(L2/0.3), 'PhaseMargin')));
fprintf('=================================================================\n');

%% --- 4. Graficas ---
fig = figure('Name','Analisis de la cascada','Position',[50 50 1250 850],'Color','w');

subplot(2, 2, 1);
rlocus(L1);   % ganancia multiplicativa sobre el controlador de diseno (k = 1)
hold on; grid on;
p1 = pole(T1);  plot(real(p1), imag(p1), 'gp', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
xlim([-35, 5]); ylim([-20, 20]);
title(sprintf('Lazo 1 (%s): LGR variando la ganancia; pentagramas = diseno', ctrl_nombres{ctrl_tipo}));

subplot(2, 2, 2);
margin(L1); grid on;
title('Lazo 1: Bode de lazo abierto (35 deg, 10 cm)');

subplot(2, 2, 3); hold on; grid on; box on;
t = 0:0.005:8;
plot(t, step(T1, t), 'LineWidth', 1.5, 'DisplayName', 'Lazo 1: \theta_{ref} \rightarrow \theta');
plot(t, step(T3, t), 'LineWidth', 1.5, 'DisplayName', 'Lazo 3: d_{ref} \rightarrow d');
plot(t, step(feedback(L2, 1), t), 'LineWidth', 1.5, 'DisplayName', 'Lazo 2: banda \rightarrow PWM');
xlabel('t [s]'); ylabel('respuesta normalizada');
title('Separacion de escalas de tiempo (escalon unitario)'); legend('Location','southeast');

subplot(2, 2, 4); hold on; grid on; box on;
xline(0, '-k'); yline(0, '-k');
p2 = pole(feedback(L2, 1));  p3 = pole(T3);
plot(real(p1), imag(p1), 's', 'Color', '#0072BD', 'MarkerSize', 9, 'LineWidth', 2, 'DisplayName', 'Lazo 1 (angulo)');
plot(real(p2), imag(p2), '^', 'Color', '#2CA02C', 'MarkerSize', 9, 'LineWidth', 2, 'DisplayName', 'Lazo 2 (punto medio)');
plot(real(p3), imag(p3), 'd', 'Color', '#D9531F', 'MarkerSize', 9, 'LineWidth', 2, 'DisplayName', 'Lazo 3 (carro)');
xlim([-35, 2]); ylim([-15, 15]);
xlabel('\sigma [s^{-1}]'); ylabel('j\omega [rad/s]');
title('Polos en lazo cerrado de cada lazo'); legend('Location','northwest');

out_dir = fullfile(fileparts(mfilename('fullpath')), 'outputs');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
saveas(fig, fullfile(out_dir, 'analisis_pid_cascada.png'));
fprintf('Grafica guardada en: outputs/analisis_pid_cascada.png\n');
