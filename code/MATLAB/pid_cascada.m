%% pid_cascada.m — Control en cascada: simulacion no lineal y comparacion de los tres controladores
% del lazo 1. Ganancias en init_parametros.m:
%   Lazo 1  Control de angulo  theta_ref - theta_meas -> u_PWM          (rapido, ~1 s)
%           1 PID | 2 adelanto-atraso + prealimentacion | 3 realimentacion de estados
%   Lazo 2  PI de punto medio  demanda de PWM          -> d_ref del carro (lento, ~3 s)
%   Lazo 3  PID de posicion    d_ref - d               -> u_car         (medio, ~1 s)
% Los tres controladores corren con la cascada completa en cuatro escenarios:
%   A) escalon 0 -> 35 deg y pulso de torque externo
%   B) el ventilador pierde fuerza (fan_fac) y el carro tiene que acercarse
%   C) consigna por debajo del angulo minimo que da el PWM minimo: el carro tiene que alejarse
%   D) escalon a 60 deg con el carro a 7 cm (peor caso de robustez: ganancia aerodinamica x2)
% Es la misma ley de control que el bloque Controlador_PID de modelo_miso_compuerta.slx y que
% pid_cascada.c del ESP32 del carro. La distancia es la real (sin IMU): eso lo cubre el .slx.

if ~exist('ovr_pid','var'), clear; end   % con ovr_pid (barridos) no se borra el workspace
clc; close all;
run('init_parametros.m');

graficar = true;      % false: solo imprime metricas (barridos)
tipos    = 1:3;       % controladores a comparar (p. ej. ctrl_tipo para ver solo el elegido)
% Sobrescritura opcional desde el workspace: ovr_pid = struct('pid_Kp',12,'tipos',2);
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
    'll_K',ll_K,'ll_zl',ll_zl,'ll_pl',ll_pl,'ll_zg',ll_zg,'ll_pg',ll_pg,'ll_xg_lim',ll_xg_lim, ...
    'ep_K1',ep_K1,'ep_K2',ep_K2,'ep_K3',ep_K3,'ep_Ki',ep_Ki,'ep_Kt',ep_Kt, ...
    'mr_lo',mr_u_lo,'mr_hi',mr_u_hi,'mr_tau',mr_tau,'mr_Kp',mr_Kp,'mr_Ki',mr_Ki, ...
    'mr_d_min',mr_d_min,'mr_clip',mr_u_clip,'tipo',1);

%% --- 1. Escenarios ---
esc(1) = struct('nombre','A) Escalon 0 -> 35 deg y pulso de 1 mN m','th1',35,'T',10, ...
                'dist',[6 7 1e-3],'fan',[0 1 1],'d_ini',d_ini);
esc(2) = struct('nombre','B) El ventilador pierde el 70 % de fuerza (t = 3 a 15 s)','th1',35,'T',30, ...
                'dist',[0 0 0],'fan',[3 12 0.3],'d_ini',d_ini);
esc(3) = struct('nombre','C) Consigna de 8 deg (menor que el minimo con PWM 10 %)','th1',8,'T',20, ...
                'dist',[0 0 0],'fan',[0 1 1],'d_ini',d_ini);
esc(4) = struct('nombre','D) Escalon 0 -> 60 deg con el carro a 7 cm','th1',60,'T',10, ...
                'dist',[0 0 0],'fan',[0 1 1],'d_ini',0.07);

fprintf('\n=================================================================\n');
fprintf('  CASCADA: lazo 1 (%s) + lazo 2 (punto medio) + lazo 3 (carro)\n', strjoin(ctrl_nombres(tipos), ' | '));
fprintf('=================================================================\n');
R = cell(numel(esc), numel(tipos));
filas = {'Sobrepico [deg]','sobrepico','%10.2f'; 'Asentamiento 1 deg [s]','ts','%10.2f'; ...
         'Error final [deg]','err_ss','%10.3f'; 'Desviacion maxima [deg]','desv','%10.2f'; ...
         'PWM maximo [%]','pwm_max','%10.1f'; 'PWM final [%]','pwm_fin','%10.1f'; ...
         'Distancia final [cm]','d_fin','%10.2f'};
for k = 1:numel(esc)
    m = cell(1, numel(tipos));
    for j = 1:numel(tipos)
        p.tipo = tipos(j);
        R{k,j} = simular(p, esc(k));
        m{j} = metricas(R{k,j}, esc(k));
    end
    fprintf('\n  %s\n', esc(k).nombre);
    fprintf('  %-26s', 'Metrica');
    for j = 1:numel(tipos), fprintf('%18s', ctrl_cortos{tipos(j)}); end
    fprintf('\n');
    for f = 1:size(filas, 1)
        fprintf('  %-26s', filas{f,1});
        for j = 1:numel(tipos), fprintf(['%8s' filas{f,3}], '', m{j}.(filas{f,2})); end
        fprintf('\n');
    end
end
fprintf('=================================================================\n');

%% --- 2. Graficas ---
if ~graficar, return; end
col = {'#0072BD', '#D9531F', '#2CA02C'};
fig = figure('Name','Cascada: comparacion de controladores del lazo 1','Position',[30 40 1500 820],'Color','w');
ne = numel(esc);
for k = 1:ne
    t = R{k,1}.t;
    subplot(3, ne, k); hold on; grid on; box on;
    plot(t, R{k,1}.thr, '--k', 'LineWidth', 1.1, 'DisplayName', 'Referencia filtrada');
    for j = 1:numel(tipos)
        plot(t, R{k,j}.th, 'Color', col{tipos(j)}, 'LineWidth', 1.4, 'DisplayName', ctrl_nombres{tipos(j)});
    end
    ylabel('\theta [deg]'); title(esc(k).nombre, 'FontSize', 9); legend('Location','best','FontSize',7);

    subplot(3, ne, ne+k); hold on; grid on; box on;
    for j = 1:numel(tipos)
        plot(t, R{k,j}.u, 'Color', col{tipos(j)}, 'LineWidth', 1.2, 'DisplayName', ctrl_nombres{tipos(j)});
    end
    yline(mr_u_hi, ':r', 'banda lazo 2', 'HandleVisibility', 'off');
    yline(mr_u_lo, ':r', 'HandleVisibility', 'off');
    ylabel('u_{PWM} [%]'); ylim([0 100]);

    subplot(3, ne, 2*ne+k); hold on; grid on; box on;
    for j = 1:numel(tipos)
        plot(t, R{k,j}.d, 'Color', col{tipos(j)}, 'LineWidth', 1.4, 'DisplayName', ctrl_nombres{tipos(j)});
    end
    yline(mr_d_min*100, ':k', 'limite lazo 2', 'HandleVisibility', 'off');
    ylabel('d [cm]'); xlabel('t [s]');
end
out_dir = fullfile(fileparts(mfilename('fullpath')), 'outputs');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
saveas(fig, fullfile(out_dir, 'simulacion_cascada_controladores.png'));
fprintf('Grafica guardada en: outputs/simulacion_cascada_controladores.png\n');

%% =========================== Funciones locales ===========================
function out = simular(p, e)
    dt = 1e-3;  N = round(e.T/dt) + 1;  t = (0:N-1)'*dt;
    th = 0;  om = 0;  vf = 0;  x = 0;  v = 0;  thr = 0;
    xi = 0;  zd = 0;  xl = 0;  xg = 0;  vh = 0;            % estados del lazo 1
    uf = (p.mr_lo + p.mr_hi)/2;  xm = 0;  ie = 0;  ie_lim = 30/p.car_Ki;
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

        % Lazo 1: control de angulo
        err   = thr - thm;
        w_hat = p.N*(thm - zd);                     % derivada filtrada N s/(s+N) de theta_meas
        switch p.tipo
            case 2   % adelanto-atraso + prealimentacion del PWM de equilibrio
                y1    = p.ll_K*(err + (p.ll_zl - p.ll_pl)*xl);
                u_ff  = p.m_g*p.g*p.l_c*sin(thr)/(p.k_m*(p.d0/d)^2);
                u_raw = u_ff + y1 + (p.ll_zg - p.ll_pg)*xg;
            case 3   % realimentacion de estados con accion integral
                u_raw = p.ep_Ki*xi - p.ep_K1*thm - p.ep_K2*w_hat - p.ep_K3*vh;
            otherwise   % PID: derivada sobre la medida
                u_raw = p.Kp*err + p.Ki*xi - p.Kd*w_hat;
        end
        u = min(max(u_raw, p.pwm_min), p.pwm_max);
        switch p.tipo
            case 2
                xl = xl + dt*(err - p.ll_pl*xl);
                xg = min(max(xg + dt*(y1 - p.ll_pg*xg), -p.ll_xg_lim), p.ll_xg_lim);   % anti-windup
            case 3
                xi = xi + dt*(err + p.ep_Kt/p.ep_Ki*(u - u_raw));                         % back-calculation
            otherwise
                xi = xi + dt*(err + p.Kt/p.Ki*(u - u_raw));                               % back-calculation
        end
        zd = zd + dt*p.N*(thm - zd);
        vh = vh + dt*(u - vh)/p.fan_tau;            % modelo del ventilador con el PWM aplicado

        % Lazo 2: PI de punto medio sobre la demanda filtrada (zona muerta [mr_lo, mr_hi])
        uf = uf + dt*(min(max(u_raw, p.mr_clip(1)), p.mr_clip(2)) - uf)/p.mr_tau;
        if uf > p.mr_hi, em = uf - p.mr_hi; elseif uf < p.mr_lo, em = uf - p.mr_lo; else, em = 0; end
        dd = p.mr_Kp*em + p.mr_Ki*xm;               % [cm] acercamiento pedido
        dd = min(max(dd, mr_lo_cm), mr_hi_cm);
        xm = min(max(xm + dt*em, mr_lo_cm/p.mr_Ki), mr_hi_cm/p.mr_Ki);   % integral limitada (anti-windup)
        d_ref = e.d_ini - dd/100;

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
