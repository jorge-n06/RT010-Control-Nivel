function run_calibrator_unit_tests()
% RUN_CALIBRATOR_UNIT_TESTS Pruebas automatizadas seguras de GuntRT010Calibrator.
%   Ejecuta exclusivamente sobre Simulador Planta Identificada y Demo LabJack
%   (--demo), sin escribir nunca en hardware fisico ni sobrescribir
%   config/rt010_hw_calibration.mat.

fprintf('\n====================================================================\n');
fprintf(' PRUEBAS UNITARIAS DEL CALIBRADOR INTERACTIVO (GuntRT010Calibrator)\n');
fprintf('====================================================================\n');

cfg = proyecto_config();
app = GuntRT010Calibrator('Visible', 'on');
cleanup_app = onCleanup(@() local_safe_cleanup(app));

%% TEST 1: Barrido automatico de Bomba (AO0) en Simulador
fprintf('[Test 1/4] Barrido automatico de Bomba (AO0) y deteccion de arranque... ');
app.setTargetMode('Simulador Planta Identificada');
app.setSimLevelCm(2.0);
app.startPumpSweep();

n_iter = 0;
while ~strcmp(app.sweep_mode, 'none') && n_iter < 300
    app.stepOnce();
    n_iter = n_iter + 1;
end
assert(strcmp(app.sweep_mode, 'none'), 'El barrido de bomba no finalizo dentro del limite.');
tbls1 = app.getTables();
cal1 = app.getCalibrationDraft();
assert(size(tbls1.pump, 1) >= 8, sprintf('Se esperaban >= 8 puntos de bomba, obtenidos %d.', size(tbls1.pump, 1)));
assert(cal1.pump_start_pct >= 25.0 && cal1.pump_start_pct <= 45.0, ...
    sprintf('Umbral de arranque bomba fuera de rango [25,45]%%: %.1f%%', cal1.pump_start_pct));
assert(max(tbls1.pump(:, 3)) > 0.1, 'No se detecto caudal positivo dY/dt > 0.1 cm/s.');
assert(abs(app.u_cmd) < 1e-6 && abs(app.z_cmd) < 1e-6, 'Actuadores deben volver a 0%% al terminar barrido.');
fprintf('PASS (%d pts, arranque=%.1f%%, max dY/dt=%.3f cm/s)\n', ...
    size(tbls1.pump, 1), cal1.pump_start_pct, max(tbls1.pump(:, 3)));

%% TEST 2: Barrido automatico de Valvula (AO1) en Simulador
fprintf('[Test 2/4] Barrido automatico de Valvula (AO1) y deteccion de apertura... ');
app.setSimLevelCm(16.0);
app.startValveSweep();

n_iter = 0;
while ~strcmp(app.sweep_mode, 'none') && n_iter < 300
    app.stepOnce();
    n_iter = n_iter + 1;
end
assert(strcmp(app.sweep_mode, 'none'), 'El barrido de valvula no finalizo dentro del limite.');
tbls2 = app.getTables();
cal2 = app.getCalibrationDraft();
assert(size(tbls2.valve, 1) >= 6, sprintf('Se esperaban >= 6 puntos de valvula, obtenidos %d.', size(tbls2.valve, 1)));
assert(cal2.valve_open_pct >= 5.0 && cal2.valve_open_pct <= 25.0, ...
    sprintf('Umbral de apertura valvula fuera de rango [5,25]%%: %.1f%%', cal2.valve_open_pct));
assert(max(tbls2.valve(:, 3)) > 0.08, 'No se detecto tasa de drenaje -dY/dt > 0.08 cm/s.');
assert(abs(app.u_cmd) < 1e-6 && abs(app.z_cmd) < 1e-6, 'Actuadores deben volver a 0%% al terminar barrido.');
fprintf('PASS (%d pts, apertura=%.1f%%, max -dY/dt=%.3f cm/s)\n', ...
    size(tbls2.valve, 1), cal2.valve_open_pct, max(tbls2.valve(:, 3)));

%% TEST 3: Calibracion Sensor AI0, Equilibrio y Guardado Seguro temporal
fprintf('[Test 3/4] Ajuste lineal AI0, equilibrio real vs F1 y guardado temporal... ');
h_test = [2.0, 10.0, 18.0];
for k = 1:numel(h_test)
    app.setSimLevelCm(h_test(k));
    app.stepOnce();
    app.captureSensorPoint(h_test(k));
end
fit = app.fitSensorCalibration();
assert(fit.r2 > 0.9999, sprintf('R^2 AI0 bajo: %.6f', fit.r2));
assert(fit.rmse_cm < 0.05, sprintf('RMSE AI0 alto: %.4f cm', fit.rmse_cm));

app.setSimLevelCm(6.0);
app.setValve(50.0);
app.setPump(38.4);
for k = 1:5
    app.stepOnce();
end
app.recordEquilibriumPoint();
tbls3 = app.getTables();
assert(size(tbls3.ai0, 1) == 3, 'Deben existir 3 puntos en tabla AI0.');
assert(size(tbls3.eq, 1) == 1, 'Debe existir 1 punto de equilibrio.');
assert(isfinite(tbls3.eq(1, 5)), 'Dif. dU del equilibrio debe ser finita.');

tmp_mat = [tempname, '.mat'];
cl_tmp = onCleanup(@() local_delete_if_exists(tmp_mat));
out = app.saveCalibration(tmp_mat);
assert(isfile(out.mat_path), 'No se guardo archivo temporal de calibracion.');
loaded = load(tmp_mat, 'cal');
assert(isfield(loaded, 'cal') && isfield(loaded.cal, 'pump_points') && ...
    isfield(loaded.cal, 'valve_points') && isfield(loaded.cal, 'eq_points'), ...
    'Faltan campos esperados en struct cal guardado.');
clear cl_tmp;
fprintf('PASS (AI0 R2=%.6f, RMSE=%.4fcm, Eq dU=%+.2f%%)\n', fit.r2, fit.rmse_cm, tbls3.eq(1, 5));

%% TEST 4: Timer en vivo con Demo LabJack (--demo), captura visual y cierre limpio
fprintf('[Test 4/4] Timer tiempo real (--demo), captura visual y cierre limpio... ');
app.setTargetMode('Demo LabJack (--demo)');
app.start();
pause(1.2);
app.stop();
assert(~app.is_running, 'El calibrador debio detenerse tras stop().');

% Volver al Simulador para capturar vista poblada limpia en figuras/
app.setTargetMode('Simulador Planta Identificada');
app.setSimLevelCm(2.0);
app.startPumpSweep();
n_iter = 0;
while ~strcmp(app.sweep_mode, 'none') && n_iter < 300
    app.stepOnce();
    n_iter = n_iter + 1;
end

if ~isfolder(cfg.paths.figures), mkdir(cfg.paths.figures); end
preview_path = fullfile(cfg.paths.figures, 'gui_calibrador_rt010_preview.png');
try
    drawnow;
    exportapp(app.fig, preview_path);
    fprintf('PASS (preview guardada en %s)\n', preview_path);
catch ME
    fprintf('PASS (exportapp omitido en batch: %s)\n', ME.message);
end

app.close();
clear cleanup_app;

leftover_timers = timerfindall('Name', 'GuntRT010CalibratorTimer');
assert(isempty(leftover_timers), 'Quedaron timers GuntRT010CalibratorTimer activos tras cerrar.');
procs = System.Diagnostics.Process.GetProcessesByName('u12_bridge');
assert(procs.Length == 0, 'Quedaron procesos u12_bridge activos tras cerrar el calibrador.');

fprintf('\n>>> ALL 4 CALIBRATOR UNIT TESTS PASSED <<<\n\n');
end

function local_safe_cleanup(app)
try
    app.close();
catch
end
tm = timerfindall('Name', 'GuntRT010CalibratorTimer');
if ~isempty(tm)
    try, stop(tm); delete(tm); catch, end
end
end

function local_delete_if_exists(p)
if isfile(p)
    delete(p);
end
end
