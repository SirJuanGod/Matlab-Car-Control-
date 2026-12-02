function fig = gui_esp32()
%GUI_ESP32 Interfaz en tiempo real con el hardware (Estacion Base ESP32 por UART).
% El control (cascada) corre en el ESP32 del carro; esta interfaz solo lee la telemetria $TEL y envia
% la consigna $CMD (angulo, motores, ventilador y controlador del lazo 1: PID, adelanto-atraso o
% realimentacion de estados; protocolo: code/C/README.md, 2.1). El cambio de controlador es en marcha
% y sin salto en el PWM.
% Muestra en vivo theta, la senal PWM enviada al ventilador (grafica + indicador numerico
% con min/max y saturacion), la distancia estimada por la IMU con la d_ref que fija el lazo 2,
% y el esfuerzo del carro. No envia nada hasta que el usuario cambia algo, y cerrarla no
% detiene el sistema (para eso esta PARADA). Al cerrar deja los datos en 'datos_esp32'.
% Cierra 'idf.py monitor' antes: el COM no se comparte.
p = cargar_parametros(fileparts(mfilename('fullpath')));

T_VENTANA = 30;    % [s] historial visible en las graficas
T_SIN_DATOS = 0.5; % [s] sin tramas -> base desconectada
T_ASIENTO = 2.0;   % [s] espera tras cambiar la consigna antes de medir el error estacionario
T_PROMEDIO = 1.0;  % [s] ventana del promedio del error estacionario
TAU_SUAVE = 0.3;   % [s] constante de tiempo del suavizado de las graficas (solo visual; 'datos_esp32' guarda lo crudo)
N_DIEZMO = 4;      % se dibuja 1 de cada N_DIEZMO tramas (100 Hz / 4 = 25 Hz) para trazos limpios

sp = [];
M = nan(3000, 9);  % [t theta d v ax u_fan u_car e_d status]
n = 0;
t0 = tic; t_ultima = -inf; t_consigna = 0;
usuario_actuo = false; % hasta que el usuario cambie algo, las casillas reflejan el estado real
vs = [];         % [theta d u_fan u_car d_ref] suavizados con filtro exponencial (solo para mostrar)
t_prev = NaN;

fig = uifigure('Name','ESP32: compuerta + ventilador + carro (hardware)','Position',[60 60 1250 720], ...
    'CloseRequestFcn', @(~,~) cerrar());
gl = uigridlayout(fig,[1 2]);
gl.ColumnWidth = {300,'1x'};

% ---- Panel de conexion y consignas ----
pl = uipanel(gl,'Title','Conexion y consignas');
pg = uigridlayout(pl,[15 2]);
pg.RowHeight = repmat({26},1,15);
pg.ColumnWidth = {'1.4x','1x'};

uilabel(pg,'Text','Puerto');
ddCOM = uidropdown(pg,'Items',puertos());
btnRef = uibutton(pg,'Text','Actualizar puertos','ButtonPushedFcn',@(~,~) set(ddCOM,'Items',puertos()));
btnRef.Layout.Column = [1 2];
btnCon = uibutton(pg,'Text','Conectar','FontWeight','bold','ButtonPushedFcn',@(~,~) onConectar());
btnCon.Layout.Column = [1 2];

uilabel(pg,'Text','Angulo ref. [deg]');
efTh = uieditfield(pg,'numeric','Value',p.theta_ref_deg,'Limits',[0 90],'ValueChangedFcn',@(~,~) onConsigna());
CTRL_ITEMS = {'PID','Adelanto-atraso','Realim. estados'};
uilabel(pg,'Text','Controlador');
ddCtrl = uidropdown(pg,'Items',CTRL_ITEMS,'Value',CTRL_ITEMS{p.ctrl_tipo},'ValueChangedFcn',@(~,~) onConsigna());
chkMot = uicheckbox(pg,'Text','Motores del carro','Value',false,'ValueChangedFcn',@(~,~) onConsigna());
chkMot.Layout.Column = [1 2];
chkFan = uicheckbox(pg,'Text','Ventilador','Value',false,'ValueChangedFcn',@(~,~) onConsigna());
chkFan.Layout.Column = [1 2];
btnStop = uibutton(pg,'Text','PARADA','FontWeight','bold','FontColor','w','BackgroundColor',[0.8 0.1 0.1], ...
    'ButtonPushedFcn',@(~,~) onParada());
btnStop.Layout.Column = [1 2];

lblCon = uilabel(pg,'Text','Desconectado.','WordWrap','on');
lblCon.Layout.Column = [1 2];
lblPWM = uilabel(pg,'Text','PWM enviado: -- %','FontWeight','bold','FontColor',[0 0.45 0.74],'FontSize',14);
lblPWM.Layout.Column = [1 2];
lblPWMx = uilabel(pg,'Text','min -- % | max -- %','FontColor',[0 0.45 0.74]);
lblPWMx.Layout.Column = [1 2];
lblTh = uilabel(pg,'Text','theta = -- deg');
lblTh.Layout.Column = [1 2];
lblD = uilabel(pg,'Text','d (IMU) = -- cm | v = -- m/s');
lblD.Layout.Column = [1 2];
lblCar = uilabel(pg,'Text','Carro: --','WordWrap','on');
lblCar.Layout.Column = [1 2];
lblEE = uilabel(pg,'Text','Error estacionario: --','FontWeight','bold','WordWrap','on');
lblEE.Layout.Column = [1 2];
pg.RowHeight{15} = 40; % el texto ocupa dos lineas

% ---- Graficas ----
ag = uigridlayout(gl,[2 2]);
titulos = {'Angulo de la compuerta \theta','Senal PWM enviada al ventilador [%]', ...
           'Distancia carro-compuerta d (IMU) y d_{ref} del lazo 2','Esfuerzo de los motores del carro [%]'};
ylabs = {'\theta [deg]','PWM [%]','d [cm]','u_{car} [%]'};
axs = gobjects(1,4);
for k = 1:4
    axs(k) = uiaxes(ag);
    title(axs(k),titulos{k}); ylabel(axs(k),ylabs{k}); xlabel(axs(k),'t [s]');
    grid(axs(k),'on'); hold(axs(k),'on');
end
nMax = ceil(T_VENTANA * 100 / N_DIEZMO); % la base envia a 100 Hz y se dibuja 1 de cada N_DIEZMO
hTh    = animatedline(axs(1),'Color',[0 0.45 0.74],'LineWidth',1.4,'MaximumNumPoints',nMax);
hThRef = animatedline(axs(1),'Color','r','LineStyle','--','MaximumNumPoints',nMax);
hPWM   = animatedline(axs(2),'Color',[0 0.45 0.74],'LineWidth',1.4,'MaximumNumPoints',nMax);
hD     = animatedline(axs(3),'Color','k','LineWidth',1.4,'MaximumNumPoints',nMax);
hDRef  = animatedline(axs(3),'Color','r','LineStyle','--','MaximumNumPoints',nMax);
hCar   = animatedline(axs(4),'Color',[0.85 0.33 0.1],'LineWidth',1.4,'MaximumNumPoints',nMax);
yline(axs(2),p.pwm_min,'--r','min'); yline(axs(2),p.pwm_max,'--r','max');
ylim(axs(1),[0 90]); ylim(axs(2),[0 100]); ylim(axs(3),[p.d_min p.d_max]*100); ylim(axs(4),[-100 100]);

% Reenvio periodico de la consigna (abrir el COM puede reiniciar la base) y vigilancia del enlace
tmr = timer('ExecutionMode','fixedSpacing','Period',1.0,'TimerFcn',@(~,~) vigilar());

% Permiten probar la GUI sin hardware: inyectar tramas $TEL y leer el $CMD que se enviaria
fig.UserData.procesar = @procesar;
fig.UserData.lineaCmd = @lineaCmd;

    function onConectar()
        if ~isempty(sp), desconectar(); return; end
        try
            sp = serialport(ddCOM.Value, 115200, 'Timeout', 1);
        catch err
            uialert(fig, err.message, 'No se pudo abrir el puerto'); sp = []; return;
        end
        configureTerminator(sp, "LF");
        flush(sp);
        configureCallback(sp, "terminator", @(src,~) procesar(readline(src)));
        btnCon.Text = 'Desconectar'; ddCOM.Enable = 'off';
        lblCon.Text = sprintf('Conectado a %s. Esperando telemetria...', ddCOM.Value);
        usuario_actuo = false; % conectar no cambia nada en el sistema
        start(tmr);
    end

    function desconectar()
        stop(tmr);
        delete(sp); sp = []; % el sistema sigue con la ultima consigna
        btnCon.Text = 'Conectar'; ddCOM.Enable = 'on';
        lblCon.Text = 'Desconectado. Datos en ''datos_esp32''.';
        guardar();
    end

    function onParada()
        chkMot.Value = false; chkFan.Value = false;
        onConsigna();
    end

    function onConsigna()
        t_consigna = toc(t0); % el error estacionario se vuelve a medir desde aqui
        usuario_actuo = true;
        enviarCmd();
    end

    function enviarCmd()
        if isempty(sp), return; end
        try
            writeline(sp, lineaCmd());
        catch
            lblCon.Text = 'No se pudo enviar: puerto desconectado.'; lblCon.FontColor = [0.8 0.1 0.1];
        end
    end

    function s = lineaCmd()
        s = sprintf("$CMD,%.2f,%d,%d,%d", efTh.Value, chkMot.Value, chkFan.Value, ...
                    find(strcmp(CTRL_ITEMS, ddCtrl.Value)));
    end

    function vigilar()
        if usuario_actuo, enviarCmd(); end % reenvio: si la base se reinicia, recupera la consigna
        if toc(t0) - t_ultima > T_SIN_DATOS
            lblCon.Text = 'Base sin datos: revise cable, puerto o reinicio del ESP32.';
            lblCon.FontColor = [0.8 0.1 0.1];
        end
    end

    function procesar(linea)
        v = sscanf(linea, '$TEL,%f,%f,%f,%f,%f,%f,%f,%f');
        if numel(v) ~= 8, return; end % texto de arranque o linea incompleta
        t = toc(t0); t_ultima = t;
        n = n + 1;
        if n > size(M,1), M = [M; nan(size(M))]; end
        M(n,:) = [t, v.'];

        % Suavizado exponencial de 1er orden con dt real entre tramas (solo visual)
        crudo = [v(1), v(2), v(5), v(6), v(2) - v(7)]; % d_ref = d - e_d
        if isempty(vs) || isnan(t_prev)
            vs = crudo;
        else
            a = min(1, (t - t_prev) / (TAU_SUAVE + (t - t_prev)));
            vs = vs + a * (crudo - vs);
        end
        t_prev = t;

        if mod(n, N_DIEZMO) == 0
            addpoints(hTh, t, vs(1));  addpoints(hThRef, t, efTh.Value);
            addpoints(hPWM, t, vs(3));
            addpoints(hD, t, vs(2));   addpoints(hDRef, t, vs(5));
            addpoints(hCar, t, vs(4));
        end

        pwm = M(1:n,6);
        sat = '';
        if v(5) <= p.pwm_min || v(5) >= p.pwm_max, sat = '  (SATURADO)'; end
        lblPWM.Text = sprintf('PWM enviado: %.1f %%%s', vs(3), sat);
        lblPWMx.Text = sprintf('min %.1f %% | max %.1f %%', min(pwm), max(pwm));
        lblTh.Text = sprintf('theta = %.2f deg (ref %.1f, error %.2f)', vs(1), efTh.Value, efTh.Value - vs(1));
        lblD.Text = sprintf('d (IMU) = %.2f cm | v = %.3f m/s | u_car = %.1f %%', vs(2), v(3), vs(4));
        % La base envia ceros cuando no recibe nada del carro por ESP-NOW
        if all(v(2:7) == 0)
            lblCar.Text = 'Carro: sin enlace ESP-NOW.'; lblCar.FontColor = [0.8 0.1 0.1];
        else
            onoff = {'apagado','encendido'};
            tipo = bitand(bitshift(v(8), -2), 3); % bits 2-3: controlador del lazo 1 (0 = firmware antiguo)
            txt_ctrl = '';
            if tipo >= 1, txt_ctrl = sprintf(' Control: %s.', CTRL_ITEMS{tipo}); end
            lblCar.Text = sprintf('Carro: enlazado. Ventilador %s, motores %s.%s', ...
                onoff{bitand(v(8),1) + 1}, onoff{(bitand(v(8),2) > 0) + 1}, txt_ctrl);
            lblCar.FontColor = [0 0.5 0];
            if ~usuario_actuo % mostrar lo que el carro esta haciendo de verdad
                chkFan.Value = bitand(v(8),1) > 0; chkMot.Value = bitand(v(8),2) > 0;
                if tipo >= 1, ddCtrl.Value = CTRL_ITEMS{tipo}; end
            end
        end
        % Error estacionario: promedio de la ultima ventana, solo cuando la consigna lleva T_ASIENTO quieta
        if t - t_consigna >= T_ASIENTO
            w = M(1:n,1) >= t - T_PROMEDIO;
            lblEE.Text = sprintf('Error estacionario (prom. %.0f s): theta %.3f deg | d %.2f cm', ...
                T_PROMEDIO, efTh.Value - mean(M(w,2)), mean(M(w,8)));
        else
            lblEE.Text = sprintf('Error estacionario: esperando %.1f s a que se asiente.', T_ASIENTO - (t - t_consigna));
        end
        lblCon.Text = sprintf('Recibiendo: %d tramas.', n); lblCon.FontColor = [0 0 0];
        drawnow limitrate;
    end

    function guardar()
        nombres = {'t','theta_deg','d_cm','v_ms','ax_ms2','u_fan','u_car','e_d_cm','status'};
        datos = struct();
        for c = 1:numel(nombres), datos.(nombres{c}) = M(1:n,c); end
        assignin('base', 'datos_esp32', datos);
    end

    function cerrar()
        if ~isempty(sp), desconectar(); else, guardar(); end % no apaga: el sistema es independiente
        delete(tmr);
        delete(fig);
    end
end

function p = cargar_parametros(folder) %#ok<INUSD> usado dentro de evalc
% Funcion local sin anidadas: run() puede crear variables aqui (no en gui_esp32)
evalc('run(fullfile(folder,''init_parametros.m''))');
p = struct('theta_ref_deg',theta_ref_deg,'d_min',d_min,'d_max',d_max, ...
           'pwm_min',pwm_min,'pwm_max',pwm_max,'ctrl_tipo',ctrl_tipo);
end

function p = puertos()
p = cellstr(serialportlist("available"));
if isempty(p), p = {'(sin puertos)'}; end
end
