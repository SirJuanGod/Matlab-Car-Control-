%% pid_cascada.m — Control por PID en cascada: simulacion no lineal y metricas.
% Tres PID en serie (ganancias en init_parametros.m):
%   Lazo 1  PID de angulo      theta_ref - theta_meas -> u_PWM          (rapido, ~1 s)
%   Lazo 2  PI de punto medio  demanda de PWM          -> d_ref del carro (lento, ~3 s)
%   Lazo 3  PID de posicion    d_ref - d               -> u_car         (medio, ~1 s)
% Se compara la cascada completa contra el lazo 1 solo (carro quieto) en tres escenarios:
%   A) escalon 0 -> 35 deg y pulso de torque externo
%   B) el ventilador pierde fuerza (fan_fac) y el carro tiene que acercarse
%   C) consigna por debajo del angulo minimo que da el PWM minimo: el carro tiene que alejarse
% Es la misma ley de control que el bloque Controlador_PID de modelo_miso_compuerta.slx y que
% pid_cascada.c del ESP32 del carro. La distancia es la real (sin IMU): eso lo cubre el .slx.

if ~exist('ovr_pid','var'), clear; end   % con ovr_pid (barridos) no se borra el workspace
clc; close all;
run('init_parametros.m');

graficar = true;      % false: solo imprime metricas (barridos)
% Sobrescritura opcional desde el workspace: ovr_pid = struct('pid_Kp',12,'mr_Ki',0.1);
if exist('ovr_pid','var') && isstruct(ovr_pid)
    fn_o = fieldnames(ovr_pid);
    for i_o = 1:numel(fn_o), eval([fn_o{i_o} ' = ovr_pid.' fn_o{i_o} ';']); end
end

p = struct('g',g,'m_g',m_g,'l_c',l_c,'J_g',J_g,'b_c',b_c,'tau_f',tau_f,'k_m',k_m, ...
    'fan_tau',fan_tau,'d0',d0,'d_min',d_min,'d_max',d_max,'pwm_min',pwm_min,'pwm_max',pwm_max, ...
    'theta_max',theta_max,'K_pot',K_pot_deg,'q_adc',adc_Vref/adc_counts,'V_max',adc_Vref, ...
    'm_car',m_car,'car_b',car_b,'F_max',car_F_max,'car_Kp',car_Kp,'car_Ki',car_Ki,'car_Kd',car_Kd, ...
    'car_db',car_deadband,'tau_ref',tau_ref,'ref_rate',deg2rad(ref_rate_deg), ...
    'Kp',pid_Kp,'Ki',pid_Ki,'Kd',pid_Kd,'N',pid_N,'Kt',pid_Kt, ...
    'mr_lo',mr_u_lo,'mr_hi',mr_u_hi,'mr_tau',mr_tau,'mr_Kp',mr_Kp,'mr_Ki',mr_Ki, ...
    'mr_d_min',mr_d_min,'mr_clip',mr_u_clip);

%% --- 1. Escenarios ---
esc(1) = struct('nombre','A) Escalon 0 -> 35 deg y pulso de 1 mN m','th1',35,'T',10, ...
                'dist',[6 7 1e-3],'fan',[0 1 1],'d_ini',d_ini);
esc(2) = struct('nombre','B) El ventilador pierde el 70 % de fuerza (t = 3 a 15 s)','th1',35,'T',30, ...
                'dist',[0 0 0],'fan',[3 12 0.3],'d_ini',d_ini);
esc(3) = struct('nombre','C) Consigna de 8 deg (menor que el minimo con PWM 10 %)','th1',8,'T',20, ...
                'dist',[0 0 0],'fan',[0 1 1],'d_ini',d_ini);

fprintf('\n=================================================================\n');
fprintf('  PID EN CASCADA: lazo 1 (angulo) + lazo 2 (punto medio) + lazo 3 (carro)\n');
fprintf('=================================================================\n');
R = cell(numel(esc), 2);
for k = 1:numel(esc)
    R{k,1} = simular(p, esc(k), true);     % cascada completa
    R{k,2} = simular(p, esc(k), false);    % solo lazo 1 (carro quieto en d_ini)
    mc = metricas(R{k,1}, esc(k));  mf = metricas(R{k,2}, esc(k));
    fprintf('\n  %s\n', esc(k).nombre);
    fprintf('  %-26s %10s %12s\n', 'Metrica', 'Cascada', 'Solo lazo 1');
    fprintf('  %-26s %10.2f %12.2f\n', 'Sobrepico [deg]',          mc.sobrepico, mf.sobrepico);
    fprintf('  %-26s %10.2f %12.2f\n', 'Asentamiento 1 deg [s]',   mc.ts,        mf.ts);
    fprintf('  %-26s %10.3f %12.3f\n', 'Error final [deg]',        mc.err_ss,    mf.err_ss);
    fprintf('  %-26s %10.2f %12.2f\n', 'Desviacion maxima [deg]',  mc.desv,      mf.desv);
    fprintf('  %-26s %10.1f %12.1f\n', 'PWM maximo [%]',           mc.pwm_max,   mf.pwm_max);
    fprintf('  %-26s %10.1f %12.1f\n', 'PWM final [%]',            mc.pwm_fin,   mf.pwm_fin);
    fprintf('  %-26s %10.2f %12.2f\n', 'Distancia final [cm]',     mc.d_fin,     mf.d_fin);
end
fprintf('=================================================================\n');

%% --- 2. Graficas ---
if ~graficar, return; end
cC = '#0072BD';  cF = '#D9531F';
fig = figure('Name','PID en cascada','Position',[40 40 1300 820],'Color','w');
for k = 1:numel(esc)
    oc = R{k,1};  of = R{k,2};  t = oc.t;
    subplot(3, numel(esc), k); hold on; grid on; box on;
    plot(t, oc.thr, '--k', 'LineWidth', 1.2, 'DisplayName', 'Referencia filtrada');
    plot(t, of.th, 'Color', cF, 'LineWidth', 1.5, 'DisplayName', 'Solo lazo 1');
    plot(t, oc.th, 'Color', cC, 'LineWidth', 1.5, 'DisplayName', 'Cascada');
    ylabel('\theta [deg]'); title(esc(k).nombre, 'FontSize', 9); legend('Location','best');

    subplot(3, numel(esc), numel(esc)+k); hold on; grid on; box on;
    plot(t, of.u, 'Color', cF, 'LineWidth', 1.3, 'DisplayName', 'Solo lazo 1');
    plot(t, oc.u, 'Color', cC, 'LineWidth', 1.3, 'DisplayName', 'Cascada');
    yline(mr_u_hi, ':r', 'banda lazo 2', 'HandleVisibility', 'off');
    yline(mr_u_lo, ':r', 'HandleVisibility', 'off');
    ylabel('u_{PWM} [%]'); ylim([0 100]); legend('Location','best');

    subplot(3, numel(esc), 2*numel(esc)+k); hold on; grid on; box on;
    plot(t, oc.dref, ':', 'Color', cC, 'LineWidth', 1.2, 'DisplayName', 'd_{ref} (lazo 2)');
    plot(t, oc.d, 'Color', cC, 'LineWidth', 1.5, 'DisplayName', 'd del carro (lazo 3)');
    yline(mr_d_min*100, ':k', 'limite lazo 2', 'HandleVisibility', 'off');
    ylabel('d [cm]'); xlabel('t [s]'); legend('Location','best');
end
out_dir = fullfile(fileparts(mfilename('fullpath')), 'outputs');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
saveas(fig, fullfile(out_dir, 'simulacion_pid_cascada.png'));
fprintf('Grafica guardada en: outputs/simulacion_pid_cascada.png\n');

%% =========================== Funciones locales ===========================
function out = simular(p, e, con_carro)
    dt = 1e-3;  N = round(e.T/dt) + 1;  t = (0:N-1)'*dt;
    th = 0;  om = 0;  vf = 0;  x = 0;  v = 0;  thr = 0;
    xi = 0;  zd = 0;  uf = (p.mr_lo + p.mr_hi)/2;  xm = 0;  ie = 0;  ie_lim = 30/p.car_Ki;
    mr_lo_cm = (e.d_ini - p.d_max)*100;  mr_hi_cm = (e.d_ini - p.mr_d_min)*100;
    H = zeros(N, 6);
    for k = 1:N
        tk = t(k);  d = e.d_ini - x;
        % Sensor: potenciometro + ADC de 12 bits
        V = min(max(p.K_pot*rad2deg(th), 0), p.V_max);
        thm = deg2rad(round(V/p.q_adc)*p.q_adc/p.K_pot);
        % Referencia: escalon en t = 0.5 s, prefiltro de primer orden con limite de rampa
        cmd = 0;  if tk >= 0.5, cmd = deg2rad(e.th1); end
        thr = thr + dt*min(max((cmd - thr)/p.tau_ref, -p.ref_rate), p.ref_rate);

        % Lazo 1: PID de angulo (derivada filtrada sobre la medida, anti-windup por tracking)
        err   = thr - thm;
        u_d   = -p.Kd*p.N*(thm - zd);               % Kd * N s/(s+N) aplicado a -theta_meas
        u_raw = p.Kp*err + p.Ki*xi + u_d;
        u     = min(max(u_raw, p.pwm_min), p.pwm_max);
        xi    = xi + dt*(err + p.Kt/p.Ki*(u - u_raw));
        zd    = zd + dt*p.N*(thm - zd);

        % Lazo 2: PI de punto medio sobre la demanda filtrada (zona muerta [mr_lo, mr_hi])
        uf = uf + dt*(min(max(u_raw, p.mr_clip(1)), p.mr_clip(2)) - uf)/p.mr_tau;
        if uf > p.mr_hi, em = uf - p.mr_hi; elseif uf < p.mr_lo, em = uf - p.mr_lo; else, em = 0; end
        dd = p.mr_Kp*em + p.mr_Ki*xm;               % [cm] acercamiento pedido
        dd = min(max(dd, mr_lo_cm), mr_hi_cm);
        xm = min(max(xm + dt*em, mr_lo_cm/p.mr_Ki), mr_hi_cm/p.mr_Ki);   % integral limitada (anti-windup)
        d_ref = e.d_ini - dd/100;
        if ~con_carro, d_ref = e.d_ini; end

        % Lazo 3: PID de posicion del carro (banda muerta, derivada sobre la velocidad)
        ea = d - d_ref;                              % > 0: hay que avanzar
        if abs(ea) < p.car_db, ea = 0; else, ie = min(max(ie + dt*ea, -ie_lim), ie_lim); end
        u_car = min(max(p.car_Kp*ea + p.car_Ki*ie - p.car_Kd*v, -100), 100);

        % Planta no lineal
        fac = 1 - (1 - e.fan(3))*min(max((tk - e.fan(1))/e.fan(2), 0), 1);
        tau_a = p.k_m*fac*vf*(p.d0/d)^2;
        tau_d = 0;  if tk >= e.dist(1) && tk < e.dist(2), tau_d = e.dist(3); end
        alpha = (tau_a - p.m_g*p.g*p.l_c*sin(th) - p.b_c*om - p.tau_f*tanh(50*om) + tau_d)/p.J_g;
        H(k,:) = [rad2deg(th), rad2deg(thr), u, d*100, d_ref*100, u_raw];
        om = om + dt*alpha;  th = th + dt*om;
        if th <= 0, th = 0; om = max(om, 0); elseif th >= p.theta_max, th = p.theta_max; om = min(om, 0); end
        vf = min(max(vf + dt*(u - vf)/p.fan_tau, 0), 100);
        v  = v + dt*(u_car/100*p.F_max - p.car_b*v)/p.m_car;
        x  = x + dt*v;
        if e.d_ini - x < p.d_min, x = e.d_ini - p.d_min; v = 0; end
        if e.d_ini - x > p.d_max, x = e.d_ini - p.d_max; v = 0; end
    end
    out = struct('t',t,'th',H(:,1),'thr',H(:,2),'u',H(:,3),'d',H(:,4),'dref',H(:,5),'u_raw',H(:,6));
end

function m = metricas(o, e)
    r = e.th1;  t = o.t;  th = o.th;
    t_fin = e.T;  if e.dist(3) ~= 0, t_fin = e.dist(1); end
    i1 = find(t >= 0.5 & t < t_fin);
    m.sobrepico = max(0, max(th(i1)) - r);
    bad = find(abs(th(i1) - r) > 1, 1, 'last');
    if isempty(bad), m.ts = 0; elseif bad == numel(i1), m.ts = NaN; else, m.ts = t(i1(bad+1)) - 0.5; end
    m.err_ss = abs(mean(th(end-499:end)) - r);
    i2 = find(t >= 3);
    m.desv = max(abs(th(i2) - r));
    m.pwm_max = max(o.u);  m.pwm_fin = o.u(end);  m.d_fin = o.d(end);
end
