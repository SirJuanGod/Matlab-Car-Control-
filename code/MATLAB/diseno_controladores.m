%% diseno_controladores.m — Diseno paso a paso de los tres controladores del lazo 1 (angulo -> PWM)
% sobre la planta linealizada en el punto de diseno (dis_theta_deg, dis_d de init_parametros.m):
%   G(s) = theta/u_PWM = (k_v/J) / ((s^2 + (b_c/J) s + m g l cos(theta)/J) (tau_fan s + 1))
%   1) PID:                  ganancias de init_parametros.m (sintonia sobre la simulacion no lineal)
%   2) Adelanto-atraso:      diseno por Bode a partir de (ll_wc, ll_pm, ll_frac, ll_beta)
%   3) Realim. de estados:   ubicacion de polos por Ackermann a partir de (ep_wn, ep_zeta, ep_p_i, ep_p_f)
% Los calculos son los mismos que hace init_parametros.m; aqui se muestran los pasos y se comparan
% los tres disenos (Bode, respuesta al escalon y polos). La comparacion no lineal esta en pid_cascada.m.

clear; clc; close all;
run('init_parametros.m');
s = tf('s');

fprintf('\n=================================================================\n');
fprintf('  PLANTA DEL LAZO 1 EN EL PUNTO DE DISENO (%g deg, %g cm)\n', dis_theta_deg, dis_d*100);
fprintf('=================================================================\n');
[wn_g, z_g] = damp(G_dis);
fprintf('  * G(s) = %.3f / ((s^2 + %.2f s + %.2f) (%.2f s + 1))  [rad/%%]\n', k_m*(d0/dis_d)^2/J_g, ...
        b_c/J_g, m_g*g*l_c*cosd(dis_theta_deg)/J_g, fan_tau);
fprintf('  * Polos: %s (compuerta: wn = %.2f rad/s, zeta = %.2f)\n', mat2str(round(pole(G_dis).', 2)), ...
        max(wn_g(z_g < 1)), min(z_g));
fprintf('  * Ganancia estatica: %.4f rad/%% = %.2f deg/%%  -> sistema tipo 0\n', dcgain(G_dis), rad2deg(dcgain(G_dis)));

%% --- 1. PID ---
fprintf('\n--- 1) PID -------------------------------------------------------\n');
fprintf('  C(s) = Kp + Ki/s + Kd N s/(s + N) = %.2f + %.2f/s + %.2f*%.0f s/(s + %.0f)\n', ...
        pid_Kp, pid_Ki, pid_Kd, pid_N, pid_N);
fprintf('  Ceros: %s  (cerca de los polos de la compuerta: los amortiguan)\n', mat2str(round(zero(C_theta).', 2)));

%% --- 2. Adelanto-atraso por Bode ---
fprintf('\n--- 2) ADELANTO-ATRASO (Bode) ------------------------------------\n');
fprintf('  Especificaciones: cruce wc = %g rad/s, margen de fase %g deg\n', ll_wc, ll_pm);
fprintf('  Paso 1. Fase de la planta en wc: %.1f deg -> margen sin compensar: %.1f deg\n', fase_G, 180 + fase_G);
fprintf('  Paso 2. Fase que debe aportar el adelanto: %g - (%.1f) + %.1f (lo que resta el atraso) = %.1f deg\n', ...
        ll_pm, 180 + fase_G, atand(1/ll_frac), ll_phi);
fprintf('  Paso 3. alpha = (1 - sin phi)/(1 + sin phi) = %.4f\n', ll_alpha);
fprintf('          cero zl = wc sqrt(alpha) = %.3f rad/s, polo pl = wc/sqrt(alpha) = %.2f rad/s\n', ll_zl, ll_pl);
fprintf('  Paso 4. Atraso: cero zg = wc/%g = %.3f rad/s, polo pg = zg/%g = %.4f rad/s\n', ll_frac, ll_zg, ll_beta, ll_pg);
fprintf('  Paso 5. K tal que |C(j wc) G(j wc)| = 1: K = %.2f %%/rad\n', ll_K);
fprintf('  C(s) = %.2f (s + %.3f)/(s + %.2f) * (s + %.3f)/(s + %.4f)\n', ll_K, ll_zl, ll_pl, ll_zg, ll_pg);
fprintf('  Ganancia en DC: C(0) G(0) = %.1f -> el atraso la multiplica por %g\n', dcgain(C_ll*G_dis), ll_beta);
fprintf('  Sin integrador puro: el PWM de equilibrio lo pone la prealimentacion\n');
fprintf('  u_eq = m g l sin(theta_ref)/(k_m (d0/d)^2) = %.1f %%  (a %g deg, %g cm)\n', ...
        m_g*g*l_c*sind(dis_theta_deg)/(k_m*(d0/dis_d)^2), dis_theta_deg, dis_d*100);

%% --- 3. Realimentacion de estados por ubicacion de polos ---
fprintf('\n--- 3) REALIMENTACION DE ESTADOS (ubicacion de polos) ------------\n');
fprintf('  Estados x = [theta; omega; v_fan], integral x_i'' = theta_ref - theta\n');
fprintf('  A = %s\n  B = %s\n', mat2str(round(A_ep, 3)), mat2str(round(B_ep.', 3)));
Co = ctrb(A_ei, B_ei);
fprintf('  Rango de la matriz de controlabilidad (sistema aumentado): %d de %d\n', rank(Co), size(A_ei, 1));
fprintf('  Polos de lazo abierto (aumentado): %s\n', mat2str(round(eig(A_ei).', 2)));
fprintf('  Polos deseados: par wn = %g rad/s, zeta = %g; integrador %g; ventilador %g\n', ep_wn, ep_zeta, ep_p_i, ep_p_f);
fprintf('  Ackermann: K = [k1 k2 k3 -ki] = %s\n', mat2str(round(K_ep, 4)));
fprintf('  Comprobacion eig(A_ei - B_ei K) = %s\n', mat2str(round(eig(A_ei - B_ei*K_ep).', 3)));
fprintf('  Ley: u = %.2f x_i - %.3f theta - %.3f omega - %.3f v_fan\n', ep_Ki, ep_K1, ep_K2, ep_K3);
fprintf('  omega: derivada filtrada N s/(s + N), N = %g rad/s; v_fan: modelo 1/(%.2f s + 1) con el PWM aplicado\n', ...
        pid_N, fan_tau);

%% --- 4. Comparacion lineal ---
fprintf('\n--- COMPARACION (lazo abierto roto en la entrada de la planta) ----\n');
fprintf('  %-28s %8s %10s %8s %7s %10s %10s\n', 'Controlador', 'PM [deg]', 'wc [rad/s]', 'GM [dB]', 'Ms', 'Subida [s]', 'Sobrepico');
T = cell(1, 3);
for j = 1:3
    L = C_lazos{j} * G_dis;
    T{j} = minreal(C_refs{j} * G_dis / (1 + L));
    m = allmargin(L);
    [pm_j, i_pm] = min(m.PhaseMargin);
    si = stepinfo(T{j});
    fprintf('  %-28s %8.1f %10.2f %8.1f %7.2f %10.2f %9.1f%%\n', ctrl_nombres{j}, pm_j, m.PMFrequency(i_pm), ...
            20*log10(min(m.GainMargin)), norm(feedback(1, L), inf), si.RiseTime, si.Overshoot);
end

%% --- 5. Graficas ---
col = {'#0072BD', '#D9531F', '#2CA02C'};
fig = figure('Name','Diseno de los controladores del lazo 1','Position',[50 50 1300 850],'Color','w');

subplot(2, 2, 1);
w = logspace(-2, 3, 600);
bode(C_lazos{1}*G_dis, C_lazos{2}*G_dis, C_lazos{3}*G_dis, w); grid on;
legend(ctrl_nombres, 'Location', 'southwest');
title(sprintf('Lazo abierto C(s) G(s) (%g deg, %g cm)', dis_theta_deg, dis_d*100));

subplot(2, 2, 2); hold on; grid on; box on;
t = 0:0.005:6;
for j = 1:3
    plot(t, step(T{j}, t), 'Color', col{j}, 'LineWidth', 1.5, 'DisplayName', ctrl_nombres{j});
end
xlabel('t [s]'); ylabel('\theta / \theta_{ref}');
title('Escalon unitario de \theta_{ref} (modelo lineal, sin prefiltro)'); legend('Location','southeast');

subplot(2, 2, 3); hold on; grid on; box on;
xline(0, '-k', 'HandleVisibility', 'off'); yline(0, '-k', 'HandleVisibility', 'off');
pa = pole(G_dis);
plot(real(pa), imag(pa), 'kx', 'MarkerSize', 11, 'LineWidth', 2, 'DisplayName', 'Planta (lazo abierto)');
mk = {'s', 'd', 'o'};
for j = 1:3
    pj = pole(T{j});
    plot(real(pj), imag(pj), mk{j}, 'Color', col{j}, 'MarkerSize', 9, 'LineWidth', 2, 'DisplayName', ctrl_nombres{j});
end
xlim([-40, 2]); ylim([-15, 15]);
xlabel('\sigma [s^{-1}]'); ylabel('j\omega [rad/s]'); title('Polos en lazo cerrado'); legend('Location','northwest');

subplot(2, 2, 4); hold on; grid on; box on;
d_v = linspace(mr_d_min, d_max, 25);
for j = 1:3
    pm_v = nan(size(d_v));
    for i = 1:numel(d_v)
        Gi = tf(k_m*(d0/d_v(i))^2/J_g, [1, b_c/J_g, m_g*g*l_c*cosd(60)/J_g]) * G_fan;
        mi = allmargin(C_lazos{j} * Gi);
        if mi.Stable, pm_v(i) = min(mi.PhaseMargin); end
    end
    plot(d_v*100, pm_v, 'Color', col{j}, 'LineWidth', 1.5, 'DisplayName', ctrl_nombres{j});
end
xlabel('d [cm]'); ylabel('PM [deg]'); title('Robustez: margen de fase a 60 deg vs distancia del carro');
legend('Location','southeast');

out_dir = fullfile(fileparts(mfilename('fullpath')), 'outputs');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
saveas(fig, fullfile(out_dir, 'diseno_controladores.png'));
fprintf('\nGrafica guardada en: outputs/diseno_controladores.png\n');
