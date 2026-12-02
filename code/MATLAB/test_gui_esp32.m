function tests = test_gui_esp32
% Pruebas de gui_esp32 sin hardware: inyecta tramas $TEL como las de uart_matlab.c.
% Uso: >> runtests('test_gui_esp32')
tests = functiontests(localfunctions);
end

function setup(tc)
tc.TestData.fig = gui_esp32();
tc.TestData.procesar = tc.TestData.fig.UserData.procesar;
end

function teardown(tc)
if isvalid(tc.TestData.fig), close(tc.TestData.fig); end
end

function testTramaValidaActualizaIndicadores(tc)
tc.TestData.procesar("$TEL,34.50,10.20,0.010,0.050,40.00,-3.00,0.20,0");
tc.verifySubstring(etiqueta(tc, 'PWM enviado'), '40.0 %');
tc.verifySubstring(etiqueta(tc, 'theta ='), '34.50');
tc.verifySubstring(etiqueta(tc, 'Carro:'), 'enlazado');
end

function testIgnoraTextoYTramasIncompletas(tc)
tc.TestData.procesar("I (312) MAIN_BASE: Iniciando");
tc.TestData.procesar("$TEL,34.50,10.20");
tc.verifySubstring(etiqueta(tc, 'PWM enviado'), '--');
end

function testCerosIndicanCarroSinEnlace(tc)
% Formato que envia la base cuando no tiene telemetria del carro
tc.TestData.procesar("$TEL,12.00,0.00,0.000,0.000,0.00,0.00,0.00,0");
tc.verifySubstring(etiqueta(tc, 'Carro:'), 'sin enlace');
end

function testIndicaSaturacionYMinMax(tc)
tc.TestData.procesar("$TEL,30.00,10.00,0.000,0.000,25.00,0.00,0.00,0");
tc.TestData.procesar("$TEL,30.00,10.00,0.000,0.000,90.00,0.00,0.00,0");
tc.verifySubstring(etiqueta(tc, 'PWM enviado'), 'SATURADO');
tc.verifySubstring(etiqueta(tc, 'min '), 'min 25.0 % | max 90.0 %');
end

function testComandoArrancaSeguroYCumpleProtocolo(tc)
% Formato que parsea uart_matlab.c: $CMD,<theta_ref>,<en_motors>,<en_fan>,<ctrl_tipo>
tc.verifyEqual(tc.TestData.fig.UserData.lineaCmd(), "$CMD,35.00,0,0,1");
end

function testEligeControladorDelLazo1(tc)
dd = findall(tc.TestData.fig, 'Type', 'uidropdown');
dd = dd(strcmp({dd.Value}, 'PID'));
tc.assertNumElements(dd, 1);
dd.Value = 'Adelanto-atraso';
tc.verifyEqual(tc.TestData.fig.UserData.lineaCmd(), "$CMD,35.00,0,0,2");
dd.Value = 'Realim. estados';
tc.verifyEqual(tc.TestData.fig.UserData.lineaCmd(), "$CMD,35.00,0,0,3");
end

function testMuestraControladorDelCarro(tc)
% status bits 2-3: controlador en uso (2 = adelanto-atraso): 1 + 2*4 = 9 -> ventilador y adelanto-atraso
tc.TestData.procesar("$TEL,34.50,10.20,0.010,0.050,40.00,-3.00,0.20,9");
tc.verifySubstring(etiqueta(tc, 'Carro:'), 'Control: Adelanto-atraso');
tc.verifyEqual(tc.TestData.fig.UserData.lineaCmd(), "$CMD,35.00,0,1,2"); % refleja el estado real
end

function testCasillasMuestranEstadoRealDelCarro(tc)
% Antes de que el usuario toque algo, la interfaz refleja lo que el carro hace (status: bit0 ventilador, bit1 motores)
tc.TestData.procesar("$TEL,34.50,10.20,0.010,0.050,40.00,-3.00,0.20,3");
tc.verifySubstring(etiqueta(tc, 'Carro:'), 'Ventilador encendido, motores encendido');
chk = findall(tc.TestData.fig, 'Type', 'uicheckbox');
tc.verifyTrue(all([chk.Value]));
tc.verifyEqual(tc.TestData.fig.UserData.lineaCmd(), "$CMD,35.00,1,1,1"); % un reenvio no apagaria nada
tc.TestData.procesar("$TEL,34.50,10.20,0.010,0.050,40.00,-3.00,0.20,1");
tc.verifySubstring(etiqueta(tc, 'Carro:'), 'Ventilador encendido, motores apagado');
end

function testErrorEstacionarioEsperaYPromedia(tc)
tc.TestData.procesar("$TEL,30.00,10.00,0.000,0.000,30.00,0.00,0.40,0");
tc.verifySubstring(etiqueta(tc, 'Error estacionario'), 'esperando');
pause(2.2); % la consigna (35 deg) lleva quieta mas de T_ASIENTO
tc.TestData.procesar("$TEL,34.40,10.20,0.000,0.000,30.00,0.00,0.20,0");
tc.TestData.procesar("$TEL,34.60,10.20,0.000,0.000,30.00,0.00,0.20,0");
% Promedio de la ultima ventana de 1 s: theta 34.5 -> 0.5 deg; e_d 0.20 cm
tc.verifySubstring(etiqueta(tc, 'Error estacionario'), 'theta 0.500 deg | d 0.20 cm');
end

function testCerrarGuardaDatos(tc)
tc.TestData.procesar("$TEL,34.50,10.20,0.010,0.050,40.00,-3.00,0.20,0");
tc.TestData.procesar("$TEL,34.60,10.10,0.010,0.050,41.00,-2.00,0.10,0");
close(tc.TestData.fig);
datos = evalin('base', 'datos_esp32');
tc.verifyEqual(datos.u_fan, [40; 41]);
tc.verifyEqual(datos.theta_deg, [34.5; 34.6]);
end

function txt = etiqueta(tc, prefijo)
lbl = findall(tc.TestData.fig, 'Type', 'uilabel');
txt = string({lbl.Text});
txt = txt(startsWith(txt, prefijo));
tc.assertNotEmpty(txt, "No hay etiqueta que empiece por " + prefijo);
txt = txt(1);
end
