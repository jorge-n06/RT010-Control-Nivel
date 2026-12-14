function info = apply_sisotool_to_simulink(C_in, run_compare)
% APPLY_SISOTOOL_TO_SIMULINK Inyecta un controlador disenado en sisotool/pidTuner a Simulink.
%   info = apply_sisotool_to_simulink(C)
%   info = apply_sisotool_to_simulink(C, true) % Ejecuta ademas el Comparador Maestro Simulink

if nargin < 2 || isempty(run_compare)
    run_compare = false;
end
if ~isa(C_in, 'lti')
    error('apply_sisotool_to_simulink:InvalidInput', ...
        'Se esperaba un sistema LTI (tf, zpk, ss o pid) exportado de sisotool o pidTuner.');
end

this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(genpath(root_dir));

if evalin('base', 'exist(''G_op2_d'', ''var'') ~= 1 || exist(''Ts'', ''var'') ~= 1')
    ws = init_rt010_simulink_workspace(false);
else
    ws = struct( ...
        'Ts', evalin('base', 'Ts'), ...
        'G_op1_d', evalin('base', 'G_op1_d'), ...
        'G_op2_d', evalin('base', 'G_op2_d'), ...
        'G_op3_d', evalin('base', 'G_op3_d'));
end

Ts = ws.Ts;
if C_in.Ts == 0
    C_d = c2d(C_in, Ts, 'tustin');
elseif abs(C_in.Ts - Ts) > 1e-6
    C_d = d2d(C_in, Ts, 'tustin');
else
    C_d = C_in;
end

C_siso_d = tf(C_d);
if ~isproper(C_siso_d)
    % Agrega polo filtrante rapido si el usuario exporto derivada pura
    s_or_z = tf('z', Ts);
    C_siso_d = C_siso_d / (1 + 0.25 * (1 - 1 / s_or_z));
    C_siso_d = tf(C_siso_d);
end

assignin('base', 'C_siso_d', C_siso_d);

% Extraer equivalencia PIDF si el compensador es convertible
pid_equiv = [];
try
    C_p = pid(C_d, 'IFormula', 'BackwardEuler', 'DFormula', 'BackwardEuler');
    pid_equiv = struct('Kp', C_p.Kp, 'Ki', C_p.Ki, 'Kd', C_p.Kd, 'Tf', C_p.Tf);
catch
    try
        C_p = pid(C_in);
        pid_equiv = struct('Kp', C_p.Kp, 'Ki', C_p.Ki, 'Kd', C_p.Kd, 'Tf', C_p.Tf);
    catch
    end
end

% Calcular margenes de estabilidad frente a OP1, OP2 y OP3
op_names = {'OP1 (6 cm)', 'OP2 (9 cm)', 'OP3 (15 cm)'};
G_list = {ws.G_op1_d, ws.G_op2_d, ws.G_op3_d};
margins = repmat(struct('op', '', 'GM_dB', NaN, 'PM_deg', NaN, 'Wcg', NaN, 'Wcp', NaN), 3, 1);

fprintf('\n====================================================================\n');
fprintf(' COMPENSADOR SISOTOOL CARGADO EN WORKSPACE (C_siso_d, Ts = %.2f s)\n', Ts);
fprintf('====================================================================\n');
if ~isempty(pid_equiv)
    fprintf('  Equivalente PIDF: Kp=%.4f | Ki=%.4f | Kd=%.4f | Tf=%.4f s\n', ...
        pid_equiv.Kp, pid_equiv.Ki, pid_equiv.Kd, pid_equiv.Tf);
end
for i = 1:3
    margins(i).op = op_names{i};
    try
        L_i = series(C_siso_d, G_list{i});
        am = allmargin(L_i);
        gm_min = min(am.GainMargin);
        pm_min = min(am.PhaseMargin);
        if isempty(gm_min) || ~isfinite(gm_min), margins(i).GM_dB = Inf; else, margins(i).GM_dB = 20*log10(gm_min); end
        if isempty(pm_min) || ~isfinite(pm_min), margins(i).PM_deg = Inf; else, margins(i).PM_deg = pm_min; end
        if ~isempty(am.GMFrequency), margins(i).Wcg = am.GMFrequency(1); end
        if ~isempty(am.PMFrequency), margins(i).Wcp = am.PMFrequency(1); end
    catch
    end
    fprintf('  %-12s -> GM = %6.2f dB | PM = %6.2f deg | Wcp = %.3f rad/s\n', ...
        margins(i).op, margins(i).GM_dB, margins(i).PM_deg, margins(i).Wcp);
end

info = struct();
info.C_siso_d = C_siso_d;
info.pid_equiv = pid_equiv;
info.margins = margins;
info.comp_table = table();

if run_compare
    mdl = 'RT010_04_Comparador_Maestro_Fases';
    slx_path = fullfile(root_dir, 'simulink', [mdl, '.slx']);
    if ~isfile(slx_path)
        build_rt010_simulink_suite();
    end
    load_system(slx_path);
    simOut = sim(mdl);
    comp = local_summarize_comparator(simOut);
    info.comp_table = comp;
    fprintf('\n--- Comparacion No Lineal en %s ---\n', mdl);
    disp(comp);
end
fprintf('====================================================================\n\n');
end

function tbl = local_summarize_comparator(simOut)
t_raw = simOut.get('t_sim');
sig_r = simOut.get('sim_r');
sig_pid = simOut.get('sim_y_pid');
sig_fis = simOut.get('sim_y_fis');
sig_sis = simOut.get('sim_y_siso');
sig_p = simOut.get('sim_y_p');
u_pid = simOut.get('sim_u_pid');
u_fis = simOut.get('sim_u_fis');
u_sis = simOut.get('sim_u_siso');
u_p = simOut.get('sim_u_p');

t = t_raw(:, end);
r = sig_r(:, end);
idx_step = find(abs(r - r(1)) > 0.5, 1, 'first');
if isempty(idx_step), idx_step = 1; end

names = {'PID-PSO'; 'FIS Mamdani-PSO'; 'Sisotool (C_siso_d)'; 'Proporcional P'};
Y_all = {sig_pid(:, end), sig_fis(:, end), sig_sis(:, end), sig_p(:, end)};
U_all = {u_pid(:, end), u_fis(:, end), u_sis(:, end), u_p(:, end)};

ts_s = nan(4, 1); mp_pct = nan(4, 1); ess_cm = nan(4, 1); itae = nan(4, 1); ul2 = nan(4, 1);
t_rel = t(idx_step:end) - t(idx_step);
dt = median(diff(t));
r_fin = r(end);
dr = abs(r_fin - sig_pid(max(1, idx_step-1), end));
tol = max(0.02 * dr, 0.10);

for k = 1:4
    yp = Y_all{k}(idx_step:end);
    up = U_all{k}(idx_step:end);
    ep = r(idx_step:end) - yp;
    itae(k) = sum(t_rel .* abs(ep)) * dt;
    ul2(k) = sqrt(sum(up .^ 2) * dt);
    ess_cm(k) = r_fin - mean(yp((end - min(15, numel(yp)-1)):end));
    if dr > 0.1
        mp_pct(k) = max(0.0, (max(yp) - r_fin) / dr * 100.0);
    else
        mp_pct(k) = 0.0;
    end
    out_i = find(abs(yp - r_fin) > tol, 1, 'last');
    if isempty(out_i)
        ts_s(k) = 0.0;
    elseif out_i >= numel(yp) - 1
        ts_s(k) = Inf;
    else
        ts_s(k) = t_rel(out_i + 1);
    end
end
tbl = table(names, ts_s, mp_pct, ess_cm, itae, ul2, ...
    'VariableNames', {'Controlador', 'ts_s', 'Mp_pct', 'ess_cm', 'ITAE', 'Norma_L2_u'});
end
