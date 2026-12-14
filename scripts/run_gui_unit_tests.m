function run_gui_unit_tests()
% RUN_GUI_UNIT_TESTS Pruebas automatizadas seguras de GuntRT010ControlPanel.
%   Ejecuta exclusivamente sobre Simulador Planta Identificada y Demo LabJack
%   (--demo), sin escribir nunca en el hardware fisico.

fprintf('\n====================================================================\n');
fprintf(' PRUEBAS UNITARIAS DE INTERFAZ GRAFICA (GuntRT010ControlPanel)\n');
fprintf('====================================================================\n');

cfg = proyecto_config();
app = GuntRT010ControlPanel('Visible', 'on');
cleanup_app = onCleanup(@() local_safe_cleanup(app));

%% TEST 1: Simulador + Cambio en vivo de parametros y modo (transferencia suave)
fprintf('[Test 1/4] Simulador, transferencia bumpless PID->FIS->Manual y log... ');
app.setTargetMode('Simulador Planta Identificada');
app.setControlMode('PID Discreto');
app.loadPidPsoPreset();
app.setSetpoint(11.0);
app.setValve(50.0);

for k = 1:40
    app.stepOnce();
end
log1 = app.getLogStruct();
assert(numel(log1.t) == 40, 'Deben existir 40 muestras PID.');
assert(abs(log1.y_cm(end) - 11.0) < 0.35, ...
    sprintf('PID-PSO debio converger cerca de 11 cm en 8 s (y=%.2f cm).', log1.y_cm(end)));

% Cambio en vivo a FIS Mamdani-PSO + nueva consigna y perturbacion Z
app.setControlMode('FIS Mamdani');
app.loadFisPsoPreset();
app.setSetpoint(9.0);
app.setValve(70.0);

for k = 1:40
    app.stepOnce();
end
log2 = app.getLogStruct();
assert(numel(log2.t) == 80, 'Deben existir 80 muestras acumuladas.');
jump_u = abs(log2.u_pct(41) - log2.u_pct(40));
assert(jump_u <= cfg.actuator.rate_limit_per_s * cfg.Ts + 1e-6, ...
    sprintf('Salto brusco al conmutar PID->FIS: du=%.3f%%', jump_u));
assert(abs(log2.y_cm(end) - 9.0) < 0.50, ...
    sprintf('FIS-PSO debio seguir R=9 cm (y=%.2f cm).', log2.y_cm(end)));

% Cambio a Manual (Lazo Abierto)
app.setControlMode('Manual (Lazo Abierto)');
app.setManualPump(42.5);
app.stepOnce();
log3 = app.getLogStruct();
assert(abs(log3.u_pct(end) - 42.5) < 1e-6, 'Modo Manual no aplico el comando exacto.');
assert(isfield(log3, 'trial_history') && numel(log3.trial_history) >= 3, ...
    'trial_history debio registrar los segmentos PID, FIS y Manual.');

% Exportar a .dat temporal y verificar recarga con load_gunt_rt0x0
tmp_base = tempname;
paths = app.saveLog(tmp_base);
cleanup_files = onCleanup(@() local_delete_log_files(paths));
reloaded = load_gunt_rt0x0(paths.dat_path, cfg.Ts);
assert(numel(reloaded.t) == 81, 'Archivo .dat guardado no tiene 81 filas.');
assert(max(abs(reloaded.r_cm - round(log3.r_cm, 2))) < 0.02, 'Error al recargar .dat.');
clear cleanup_files;
fprintf('PASS (y_pid=%.2f cm, du_switch=%.2f%%, y_fis=%.2f cm)\n', ...
    log1.y_cm(end), jump_u, log2.y_cm(end));

%% TEST 2: Temporizador en vivo con Demo LabJack (--demo) y limpieza limpia
fprintf('[Test 2/4] Temporizador tiempo real en Demo LabJack (--demo)... ');
app.clearLog();
app.setTargetMode('Demo LabJack (--demo)');
app.setControlMode('PID Discreto');
app.setSetpoint(10.0);
app.start();
pause(1.6);
app.stop();

log_demo = app.getLogStruct();
assert(~app.is_running, 'La interfaz debio detenerse tras app.stop().');
assert(numel(log_demo.t) >= 5, ...
    sprintf('Se esperaban >= 5 ticks del timer en 1.6 s (obtenidos %d).', numel(log_demo.t)));
fprintf('PASS (%d muestras ejecutadas por timer real)\n', numel(log_demo.t));

%% TEST 3: Medicion de estabilizacion (ts), reaccion (tr) y comparador de modelos
fprintf('[Test 3/4] Medicion en vivo de ts, tr y comparador de modelos... ');
app.setTargetMode('Simulador Planta Identificada');
app.clearHistory();

% 3.1 PID-PSO Optimo en escalon 6 -> 11 cm (60 muestras = 12 s)
app.loadPidPsoPreset(true);
app.runBenchmarkStep(false);
for k = 1:60
    app.stepOnce();
end
tr_pid = app.getCurrentTrial();
assert(strcmp(tr_pid.config_label, 'PID-PSO Optimo'), 'Etiqueta PID-PSO incorrecta.');
assert(tr_pid.settled, 'PID-PSO debio estabilizar en 12 s sobre 6->11 cm.');
assert(tr_pid.ts >= 2.0 && tr_pid.ts <= 9.0, sprintf('ts PID-PSO fuera de rango: %.2f s', tr_pid.ts));
assert(~isnan(tr_pid.tr) && tr_pid.tr > 0 && tr_pid.tr < tr_pid.ts, ...
    sprintf('tr PID-PSO inconsistente: tr=%.2f, ts=%.2f', tr_pid.tr, tr_pid.ts));
assert(tr_pid.mp_pct <= 2.0, sprintf('Sobrepico PID-PSO inesperado: %.2f%%', tr_pid.mp_pct));
assert(abs(tr_pid.e_final) <= 0.22, sprintf('Error final PID-PSO fuera de banda: %.3f cm', tr_pid.e_final));

% 3.2 Conmutar a FIS-PSO Optimo en nuevo escalon 6 -> 11 cm y verificar preservacion de historial
app.loadFisPsoPreset(true);
app.runBenchmarkStep(false);
for k = 1:60
    app.stepOnce();
end
tr_fis = app.getCurrentTrial();
hist_fis = app.getTrialHistory();
assert(numel(hist_fis) == 2, sprintf('Se esperaban 2 ensayos en historial, obtenidos %d.', numel(hist_fis)));
assert(strcmp(hist_fis(1).config_label, 'PID-PSO Optimo'), 'No se preservo el ensayo previo de PID-PSO.');
assert(strcmp(tr_fis.config_label, 'FIS-PSO Optimo'), 'Etiqueta FIS-PSO incorrecta.');
assert(tr_fis.settled, 'FIS-PSO debio estabilizar en 12 s sobre 6->11 cm.');
assert(tr_fis.ts >= 2.0 && tr_fis.ts <= 10.0, sprintf('ts FIS-PSO fuera de rango: %.2f s', tr_fis.ts));

% 3.3 Perturbacion en la valvula Z: 50% -> 75% durante la corrida
app.setValve(75.0);
for k = 1:60
    app.stepOnce();
end
tr_dist = app.getCurrentTrial();
assert(strcmp(tr_dist.event_type, 'disturbance'), 'Debio detectar evento disturbance al mover Z.');
assert(tr_dist.settled && strcmp(tr_dist.status, 'ESTABILIZADO'), ...
    'FIS-PSO debio rechazar la perturbacion Z=75%% y volver a ESTABILIZADO.');

% 3.4 Proporcional P (Kc = 15) no debe marcar falsa estabilizacion (deja offset)
app.setControlMode('Proporcional P');
app.runBenchmarkStep(false);
for k = 1:50
    app.stepOnce();
end
tr_p = app.getCurrentTrial();
assert(~tr_p.settled, 'Proporcional P (Kc=15) no debio marcar estabilizado en 6->11 cm.');
assert(tr_p.e_final > 1.5, sprintf('Se esperaba offset > 1.5 cm en modo P, obtenido %.2f cm.', tr_p.e_final));
fprintf('PASS (PID ts=%.1fs, FIS ts=%.1fs, Pert ts=%.1fs, P off=%.2fcm)\n', ...
    tr_pid.ts, tr_fis.ts, tr_dist.ts, tr_p.e_final);

%% TEST 4: Captura visual comparativa de la interfaz (exportapp) y cierre limpio
fprintf('[Test 4/4] Captura comparativa de interfaz y verificacion de cierre limpio... ');
app.clearHistory();

% Secuencia limpia para captura: P (Kc=15) -> PID-PSO (6->11) -> FIS-PSO (6->11 + Z=75%)
app.setControlMode('Proporcional P');
app.runBenchmarkStep(false);
for k = 1:40
    app.stepOnce();
end

app.loadPidPsoPreset(true);
app.runBenchmarkStep(false);
for k = 1:55
    app.stepOnce();
end

app.loadFisPsoPreset(true);
app.runBenchmarkStep(false);
for k = 1:55
    app.stepOnce();
end
app.setValve(75.0);
for k = 1:55
    app.stepOnce();
end

if ~isfolder(cfg.paths.figures), mkdir(cfg.paths.figures); end
preview_path = fullfile(cfg.paths.figures, 'gui_panel_rt010_preview.png');
try
    drawnow;
    exportapp(app.fig, preview_path);
    fprintf('PASS (preview guardada en %s)\n', preview_path);
catch ME
    fprintf('PASS (exportapp omitido en modo batch: %s)\n', ME.message);
end

app.close();
clear cleanup_app;

% Verificar que no queden procesos u12_bridge ni timers huerfanos
leftover_timers = timerfindall('Name', 'GuntRT010ControlTimer');
assert(isempty(leftover_timers), 'Quedaron timers activos tras cerrar el panel.');
procs = System.Diagnostics.Process.GetProcessesByName('u12_bridge');
assert(procs.Length == 0, 'Quedaron procesos u12_bridge activos tras cerrar el panel.');

fprintf('\n>>> ALL GUI UNIT TESTS PASSED <<<\n\n');
end

function local_safe_cleanup(app)
try
    app.close();
catch
end
tm = timerfindall('Name', 'GuntRT010ControlTimer');
if ~isempty(tm)
    try, stop(tm); delete(tm); catch, end
end
end

function local_delete_log_files(paths)
if isfield(paths, 'dat_path') && isfile(paths.dat_path), delete(paths.dat_path); end
if isfield(paths, 'mat_path') && isfile(paths.mat_path), delete(paths.mat_path); end
end
