function frozen = run_fase2_pso()
% RUN_FASE2_PSO Optimizacion multiobjetivo equitativa PID-PSO vs FIS-PSO (OE2).
%   frozen = run_fase2_pso()
%
%   1. Ejecuta R = 30 corridas independientes de PSO para PID discreto y R = 30
%      para FIS Mamdani incremental bajo identica funcion de costo J,
%      identicas restricciones del actuador y exacto presupuesto de 1,530 evals.
%   2. Verifica al ganador FIS contra Fuzzy Logic Toolbox oficial y exporta
%      data/results/fase2_fis_pso_optimo.fis.
%   3. Ejecuta analisis de sensibilidad de hiperparametros de PSO (Actividad 2.4).
%   4. Congela ambos controladores en data/results/fase2_controladores_congelados.mat
%      y exporta tablas CSV + 4 figuras a 300 DPI.

pcfg = pso_config();
cfg = pcfg.cfg;
if ~isfolder(cfg.paths.results), mkdir(cfg.paths.results); end
if ~isfolder(cfg.paths.figures), mkdir(cfg.paths.figures); end

R = pcfg.pso.R_runs;
Niter = pcfg.pso.Niter;

fprintf('\n====================================================================\n');
fprintf(' FASE 2 (OE2): OPTIMIZACION EQUITATIVA PID-PSO vs FIS MAMDANI-PSO\n');
fprintf('   R = %d corridas | Np = %d | Niter = %d | Presupuesto = %d evals/corrida\n', ...
    R, pcfg.pso.Np, Niter, pcfg.pso.evals_per_run);
fprintf('====================================================================\n');

base_opts = struct( ...
    'Np', pcfg.pso.Np, ...
    'Niter', Niter, ...
    'w_max', pcfg.pso.w_max, ...
    'w_min', pcfg.pso.w_min, ...
    'c1', pcfg.pso.c1, ...
    'c2', pcfg.pso.c2, ...
    'vmax_frac', pcfg.pso.vmax_frac, ...
    'verbose', false);

pid_obj = @(x) evaluate_cost_nominal('PID', x, pcfg, false);
fis_obj = @(x) evaluate_cost_nominal('FIS', x, pcfg, false);

%% 1. R = 30 corridas independientes para PID-PSO
fprintf('\n--- Ejecutando %d corridas independientes de PID-PSO ---\n', R);
t_pid_start = tic;
pid_runs = repmat(struct('gbest_x', [], 'gbest_f', NaN, 'history_best', [], ...
    'history_mean', [], 'n_evals', 0, 'seed', 0, 'elapsed_s', 0, 'metrics', struct()), R, 1);

for r = 1:R
    opts_r = base_opts;
    opts_r.seed = pcfg.pso.pid_seeds(r);
    res_r = pso_optimize(pid_obj, pcfg.pid_lb, pcfg.pid_ub, opts_r);
    [~, m_r] = evaluate_cost_nominal('PID', res_r.gbest_x, pcfg, false);

    pid_runs(r).gbest_x = res_r.gbest_x;
    pid_runs(r).gbest_f = res_r.gbest_f;
    pid_runs(r).history_best = res_r.history_best;
    pid_runs(r).history_mean = res_r.history_mean;
    pid_runs(r).n_evals = res_r.n_evals;
    pid_runs(r).seed = res_r.seed;
    pid_runs(r).elapsed_s = res_r.elapsed_s;
    pid_runs(r).metrics = m_r;

    if mod(r, 5) == 0 || r == 1 || r == R
        fprintf('  [PID %2d/%2d] seed=%d | J=%.5f | Kp=%.3f Ki=%.3f Kd=%.3f Tf=%.3f | ts=%.1fs Mp=%.2f%% | %.1fs\n', ...
            r, R, opts_r.seed, res_r.gbest_f, res_r.gbest_x(1), res_r.gbest_x(2), ...
            res_r.gbest_x(3), res_r.gbest_x(4), m_r.ts, m_r.Mp, res_r.elapsed_s);
    end
end
fprintf('  Total PID-PSO (%d corridas): %.1f s\n', R, toc(t_pid_start));

%% 2. R = 30 corridas independientes para FIS Mamdani-PSO
fprintf('\n--- Ejecutando %d corridas independientes de FIS Mamdani-PSO ---\n', R);
t_fis_start = tic;
fis_runs = repmat(struct('gbest_x', [], 'gbest_f', NaN, 'history_best', [], ...
    'history_mean', [], 'n_evals', 0, 'seed', 0, 'elapsed_s', 0, 'metrics', struct()), R, 1);

for r = 1:R
    opts_r = base_opts;
    opts_r.seed = pcfg.pso.fis_seeds(r);
    res_r = pso_optimize(fis_obj, pcfg.fis_lb, pcfg.fis_ub, opts_r);
    [~, m_r] = evaluate_cost_nominal('FIS', res_r.gbest_x, pcfg, false);

    fis_runs(r).gbest_x = res_r.gbest_x;
    fis_runs(r).gbest_f = res_r.gbest_f;
    fis_runs(r).history_best = res_r.history_best;
    fis_runs(r).history_mean = res_r.history_mean;
    fis_runs(r).n_evals = res_r.n_evals;
    fis_runs(r).seed = res_r.seed;
    fis_runs(r).elapsed_s = res_r.elapsed_s;
    fis_runs(r).metrics = m_r;

    if mod(r, 5) == 0 || r == 1 || r == R
        [fp_r, ~] = decode_fis_vector(res_r.gbest_x);
        fprintf('  [FIS %2d/%2d] seed=%d | J=%.5f | Ge=%.3f Gde=%.3f Gu=%.2f Tf=%.3f | ts=%.1fs Mp=%.2f%% | %.1fs\n', ...
            r, R, opts_r.seed, res_r.gbest_f, fp_r.Ge, fp_r.Gde, fp_r.Gu, fp_r.Tf, ...
            m_r.ts, m_r.Mp, res_r.elapsed_s);
    end
end
fprintf('  Total FIS-PSO (%d corridas): %.1f s\n', R, toc(t_fis_start));

%% 3. Seleccion de ganadores y verificacion cruzada con Toolbox oficial
pid_J = arrayfun(@(s) s.gbest_f, pid_runs);
fis_J = arrayfun(@(s) s.gbest_f, fis_runs);
[~, idx_pid_best] = min(pid_J);
[~, idx_fis_best] = min(fis_J);

theta_pid_best = pid_runs(idx_pid_best).gbest_x;
theta_fis_best = fis_runs(idx_fis_best).gbest_x;

[J_pid, m_pid_best, sim_pid_best] = evaluate_cost_nominal('PID', theta_pid_best, pcfg, false);
[J_fis_fast, m_fis_best, sim_fis_best] = evaluate_cost_nominal('FIS', theta_fis_best, pcfg, false);
[J_fis_tb, ~, sim_fis_tb] = evaluate_cost_nominal('FIS', theta_fis_best, pcfg, true);

err_tb = max(abs(sim_fis_best.y_cm - sim_fis_tb.y_cm));
fprintf('\n  Verificacion cruzada ganador FIS (rapido vs Fuzzy Toolbox): |dJ|=%.2e | max|dy|=%.2e cm\n', ...
    abs(J_fis_fast - J_fis_tb), err_tb);
assert(err_tb < 1e-10, 'El ganador FIS debe coincidir con Fuzzy Logic Toolbox.');

[fparams_best, bp_best] = decode_fis_vector(theta_fis_best);
fis_opt_path = fullfile(cfg.paths.results, 'fase2_fis_pso_optimo.fis');
fis_mamfis = build_mamdani_fis(bp_best, fis_opt_path);

%% 4. Verificacion de metas nominales y tabla comparativa
assert(m_pid_best.settled && m_pid_best.Mp <= pcfg.cost.mp_limit_pct + 1e-6 && ...
    abs(m_pid_best.ess) <= pcfg.cost.ess_limit_cm, 'PID-PSO ganador no cumplio metas nominales.');
assert(m_fis_best.settled && m_fis_best.Mp <= pcfg.cost.mp_limit_pct + 1e-6 && ...
    abs(m_fis_best.ess) <= pcfg.cost.ess_limit_cm, 'FIS-PSO ganador no cumplio metas nominales.');

rep_pid = local_repeat_stats(pid_J);
rep_fis = local_repeat_stats(fis_J);

comp_table = table( ...
    {'PID_PSO'; 'FIS_Mamdani_PSO'}, ...
    [J_pid; J_fis_tb], ...
    [m_pid_best.tr; m_fis_best.tr], ...
    [m_pid_best.ts; m_fis_best.ts], ...
    [m_pid_best.Mp; m_fis_best.Mp], ...
    [m_pid_best.ess; m_fis_best.ess], ...
    [m_pid_best.IAE; m_fis_best.IAE], ...
    [m_pid_best.ITAE; m_fis_best.ITAE], ...
    [m_pid_best.u_L2; m_fis_best.u_L2], ...
    [m_pid_best.TV_u; m_fis_best.TV_u], ...
    [m_pid_best.sat_pct; m_fis_best.sat_pct], ...
    [rep_pid.mean; rep_fis.mean], ...
    [rep_pid.std; rep_fis.std], ...
    [rep_pid.median; rep_fis.median], ...
    [rep_pid.iqr; rep_fis.iqr], ...
    'VariableNames', {'Controlador', 'J_opt', 'tr_s', 'ts_s', 'Mp_pct', 'ess_cm', ...
    'IAE_cm_s', 'ITAE_cm_s2', 'Norma_L2_u', 'TV_u', 'Sat_pct', ...
    'J_30runs_mean', 'J_30runs_std', 'J_30runs_median', 'J_30runs_iqr'});

fprintf('\n====================================================================\n');
fprintf(' RESUMEN NOMINAL Y REPETIBILIDAD (R = %d CORRIDAS)\n', R);
fprintf('====================================================================\n');
disp(comp_table);
fprintf('  PID-PSO Optimo: Kp=%.4f | Ki=%.4f | Kd=%.4f | Tf=%.4f s\n', ...
    theta_pid_best(1), theta_pid_best(2), theta_pid_best(3), theta_pid_best(4));
fprintf('  FIS-PSO Optimo: Ge=%.4f | Gde=%.4f | Gu=%.4f | Tf=%.4f s\n', ...
    fparams_best.Ge, fparams_best.Gde, fparams_best.Gu, fparams_best.Tf);
fprintf('    BP e  = [%.4f, %.4f, %.4f]\n', bp_best.e(1), bp_best.e(2), bp_best.e(3));
fprintf('    BP de = [%.4f, %.4f, %.4f]\n', bp_best.de(1), bp_best.de(2), bp_best.de(3));
fprintf('    BP du = [%.4f, %.4f, %.4f]\n', bp_best.du(1), bp_best.du(2), bp_best.du(3));

writetable(comp_table, fullfile(cfg.paths.results, 'fase2_comparacion_nominal.csv'));

%% 5. Exportar tabla completa de las 30+30 corridas independientes
all_runs_tbl = local_build_runs_table(pid_runs, fis_runs);
writetable(all_runs_tbl, fullfile(cfg.paths.results, 'fase2_resumen_corridas_pso.csv'));

%% 6. Analisis de sensibilidad de hiperparametros de PSO (Actividad 2.4)
fprintf('\n--- Ejecutando analisis de sensibilidad de hiperparametros PSO ---\n');
sens_configs = { ...
    'C1_Nominal',      30, 50, 0.90, 0.40, 1.8, 1.8; ...
    'C2_Social',       30, 50, 0.70, 0.30, 1.2, 2.2; ...
    'C3_Exploratorio', 30, 50, 0.95, 0.50, 2.2, 1.4; ...
    'C4_Enjambre45',   45, 33, 0.90, 0.40, 1.8, 1.8 ...
};
R_sens = 10;
n_sc = size(sens_configs, 1);
sens_J = zeros(R_sens, n_sc);
sens_rows = cell(n_sc, 11);

for c = 1:n_sc
    cname = sens_configs{c, 1};
    np_c  = sens_configs{c, 2};
    ni_c  = sens_configs{c, 3};
    wm_c  = sens_configs{c, 4};
    wn_c  = sens_configs{c, 5};
    c1_c  = sens_configs{c, 6};
    c2_c  = sens_configs{c, 7};

    feas_cnt = 0;
    for r = 1:R_sens
        o_c = struct('Np', np_c, 'Niter', ni_c, 'w_max', wm_c, 'w_min', wn_c, ...
            'c1', c1_c, 'c2', c2_c, 'vmax_frac', pcfg.pso.vmax_frac, ...
            'seed', cfg.seeds.pso_base + 5000 + r, 'verbose', false);
        rs = pso_optimize(pid_obj, pcfg.pid_lb, pcfg.pid_ub, o_c);
        sens_J(r, c) = rs.gbest_f;
        [~, ms] = evaluate_cost_nominal('PID', rs.gbest_x, pcfg, false);
        if ms.J_pen < 1e-6
            feas_cnt = feas_cnt + 1;
        end
    end
    st_c = local_repeat_stats(sens_J(:, c));
    sens_rows(c, :) = {cname, np_c, ni_c, np_c * (ni_c + 1), ...
        st_c.mean, st_c.std, st_c.median, st_c.iqr, st_c.min, st_c.max, ...
        100.0 * feas_cnt / R_sens};
    fprintf('  [%-15s] evals=%d | J_med=%.5f (IQR=%.5f) | Factibles=%.0f%%\n', ...
        cname, np_c * (ni_c + 1), st_c.median, st_c.iqr, 100.0 * feas_cnt / R_sens);
end

sensitivity_table = cell2table(sens_rows, 'VariableNames', { ...
    'Config', 'Np', 'Niter', 'Evals', 'J_mean', 'J_std', 'J_median', ...
    'J_iqr', 'J_min', 'J_max', 'Factibles_pct'});
writetable(sensitivity_table, fullfile(cfg.paths.results, 'fase2_sensibilidad_pso.csv'));

%% 7. Congelar parametros optimos en archivo maestro .mat
frozen = struct();
frozen.version = '1.0.0-fase2-frozen';
frozen.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
frozen.pcfg = pcfg;
frozen.pid_opt = struct( ...
    'Kp', theta_pid_best(1), 'Ki', theta_pid_best(2), ...
    'Kd', theta_pid_best(3), 'Tf', theta_pid_best(4), ...
    'aw_mode', 'backcalc', 'theta', theta_pid_best, ...
    'metrics', m_pid_best, 'sim', sim_pid_best, 'best_run_idx', idx_pid_best);
frozen.fis_opt = struct( ...
    'Ge', fparams_best.Ge, 'Gde', fparams_best.Gde, ...
    'Gu', fparams_best.Gu, 'Tf', fparams_best.Tf, ...
    'bp', bp_best, 'theta', theta_fis_best, 'fis_path', fis_opt_path, ...
    'metrics', m_fis_tb_struct(m_fis_best, J_fis_tb), ...
    'sim', sim_fis_tb, 'best_run_idx', idx_fis_best);
frozen.fis_mamfis = fis_mamfis;
frozen.pid_runs = pid_runs;
frozen.fis_runs = fis_runs;
frozen.repeatability = struct('pid', rep_pid, 'fis', rep_fis);
frozen.comp_table = comp_table;
frozen.sensitivity_table = sensitivity_table;
frozen.sens_J = sens_J;

frozen_path = fullfile(cfg.paths.results, 'fase2_controladores_congelados.mat');
save(frozen_path, 'frozen');
fprintf('\n  Controladores congelados guardados en: %s\n', frozen_path);

%% 8. Exportar 4 figuras de alta resolucion (300 DPI, Theme light)
local_plot_convergencia(pid_runs, fis_runs, pcfg, cfg.paths.figures);
local_plot_respuesta_nominal(sim_pid_best, sim_fis_tb, m_pid_best, m_fis_best, pcfg, cfg.paths.figures);
local_plot_fis_mfs(bp_best, fis_mamfis, cfg.paths.figures);
local_plot_sensibilidad(sens_J, sens_configs(:, 1), cfg.paths.figures);

fprintf('  4 figuras exportadas a: %s\n', cfg.paths.figures);
fprintf('====================================================================\n\n');
end

%% --- Funciones locales auxiliares (MATLAB puro, sin Statistics Toolbox) ---

function m_out = m_fis_tb_struct(m_in, J_tb)
m_out = m_in;
m_out.J = J_tb;
end

function q = local_quantile(x, p)
xs = sort(x(:));
n = numel(xs);
if n == 1
    q = xs(1);
    return;
end
pos = 1.0 + p * (n - 1);
lo = floor(pos);
hi = ceil(pos);
frac = pos - lo;
q = (1.0 - frac) * xs(lo) + frac * xs(hi);
end

function st = local_repeat_stats(x)
x = x(:);
q25 = local_quantile(x, 0.25);
q50 = local_quantile(x, 0.50);
q75 = local_quantile(x, 0.75);
st = struct('mean', mean(x), 'std', std(x), 'median', q50, ...
    'q25', q25, 'q75', q75, 'iqr', q75 - q25, 'min', min(x), 'max', max(x));
end

function tbl = local_build_runs_table(pid_runs, fis_runs)
Rp = numel(pid_runs);
Rf = numel(fis_runs);
n_tot = Rp + Rf;
ctrl = cell(n_tot, 1);
run_id = zeros(n_tot, 1);
seed = zeros(n_tot, 1);
n_evals = zeros(n_tot, 1);
J_v = zeros(n_tot, 1);
ts_v = zeros(n_tot, 1);
Mp_v = zeros(n_tot, 1);
ess_v = zeros(n_tot, 1);
ITAE_v = zeros(n_tot, 1);
uL2_v = zeros(n_tot, 1);
sat_v = zeros(n_tot, 1);
p1 = zeros(n_tot, 1); p2 = zeros(n_tot, 1); p3 = zeros(n_tot, 1); p4 = zeros(n_tot, 1);

for r = 1:Rp
    ctrl{r} = 'PID_PSO';
    run_id(r) = r;
    seed(r) = pid_runs(r).seed;
    n_evals(r) = pid_runs(r).n_evals;
    m = pid_runs(r).metrics;
    J_v(r) = m.J; ts_v(r) = m.ts; Mp_v(r) = m.Mp; ess_v(r) = m.ess;
    ITAE_v(r) = m.ITAE; uL2_v(r) = m.u_L2; sat_v(r) = m.sat_pct;
    p1(r) = pid_runs(r).gbest_x(1); p2(r) = pid_runs(r).gbest_x(2);
    p3(r) = pid_runs(r).gbest_x(3); p4(r) = pid_runs(r).gbest_x(4);
end
for r = 1:Rf
    idx = Rp + r;
    ctrl{idx} = 'FIS_PSO';
    run_id(idx) = r;
    seed(idx) = fis_runs(r).seed;
    n_evals(idx) = fis_runs(r).n_evals;
    m = fis_runs(r).metrics;
    J_v(idx) = m.J; ts_v(idx) = m.ts; Mp_v(idx) = m.Mp; ess_v(idx) = m.ess;
    ITAE_v(idx) = m.ITAE; uL2_v(idx) = m.u_L2; sat_v(idx) = m.sat_pct;
    [fp, ~] = decode_fis_vector(fis_runs(r).gbest_x);
    p1(idx) = fp.Ge; p2(idx) = fp.Gde; p3(idx) = fp.Gu; p4(idx) = fp.Tf;
end

tbl = table(ctrl, run_id, seed, n_evals, J_v, ts_v, Mp_v, ess_v, ITAE_v, uL2_v, sat_v, ...
    p1, p2, p3, p4, 'VariableNames', {'Controlador', 'Corrida', 'Semilla', 'Evaluaciones', ...
    'J', 'ts_s', 'Mp_pct', 'ess_cm', 'ITAE', 'Norma_L2_u', 'Sat_pct', ...
    'Param1_Kp_Ge', 'Param2_Ki_Gde', 'Param3_Kd_Gu', 'Param4_Tf'});
end

function local_draw_box(ax, x_pos, vals, col)
vals = vals(:);
q25 = local_quantile(vals, 0.25);
q50 = local_quantile(vals, 0.50);
q75 = local_quantile(vals, 0.75);
iqr_v = q75 - q25;
w_lo = min(vals(vals >= q25 - 1.5 * iqr_v));
w_hi = max(vals(vals <= q75 + 1.5 * iqr_v));
if isempty(w_lo), w_lo = min(vals); end
if isempty(w_hi), w_hi = max(vals); end

bw = 0.26;
patch(ax, [x_pos - bw, x_pos + bw, x_pos + bw, x_pos - bw], [q25, q25, q75, q75], col, ...
    'FaceAlpha', 0.28, 'EdgeColor', col, 'LineWidth', 1.4);
line(ax, [x_pos - bw, x_pos + bw], [q50, q50], 'Color', col, 'LineWidth', 2.2);
line(ax, [x_pos, x_pos], [q75, w_hi], 'Color', col, 'LineWidth', 1.2, 'LineStyle', '--');
line(ax, [x_pos, x_pos], [w_lo, q25], 'Color', col, 'LineWidth', 1.2, 'LineStyle', '--');
line(ax, [x_pos - 0.12, x_pos + 0.12], [w_hi, w_hi], 'Color', col, 'LineWidth', 1.2);
line(ax, [x_pos - 0.12, x_pos + 0.12], [w_lo, w_lo], 'Color', col, 'LineWidth', 1.2);

% Puntos individuales con jitter determinista ligero
n = numel(vals);
jit = linspace(-0.10, 0.10, n)';
scatter(ax, x_pos + jit, sort(vals), 22, col, 'filled', 'MarkerFaceAlpha', 0.65);
end

function local_plot_convergencia(pid_runs, fis_runs, pcfg, fig_dir)
R = numel(pid_runs);
N_pts = numel(pid_runs(1).history_best);
eval_axis = pcfg.pso.Np * (1:N_pts)';

H_pid = zeros(N_pts, R);
H_fis = zeros(N_pts, R);
for r = 1:R
    H_pid(:, r) = pid_runs(r).history_best;
    H_fis(:, r) = fis_runs(r).history_best;
end

m_pid = mean(H_pid, 2); s_pid = std(H_pid, 0, 2);
m_fis = mean(H_fis, 2); s_fis = std(H_fis, 0, 2);

c_pid = [0.12, 0.45, 0.78];
c_fis = [0.85, 0.28, 0.12];

fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1180, 480], 'Color', 'w');
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile;
fill(ax1, [eval_axis; flipud(eval_axis)], [max(m_pid - s_pid, 1e-4); flipud(m_pid + s_pid)], ...
    c_pid, 'FaceAlpha', 0.18, 'EdgeColor', 'none', 'HandleVisibility', 'off'); hold(ax1, 'on');
fill(ax1, [eval_axis; flipud(eval_axis)], [max(m_fis - s_fis, 1e-4); flipud(m_fis + s_fis)], ...
    c_fis, 'FaceAlpha', 0.18, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax1, eval_axis, m_pid, '-', 'Color', c_pid, 'LineWidth', 1.8, 'DisplayName', 'PID-PSO (media \pm 1 DE)');
plot(ax1, eval_axis, m_fis, '-', 'Color', c_fis, 'LineWidth', 1.8, 'DisplayName', 'FIS Mamdani-PSO (media \pm 1 DE)');
plot(ax1, eval_axis, min(H_pid, [], 2), '--', 'Color', c_pid, 'LineWidth', 1.1, 'DisplayName', 'PID-PSO (mejor global)');
plot(ax1, eval_axis, min(H_fis, [], 2), '--', 'Color', c_fis, 'LineWidth', 1.1, 'DisplayName', 'FIS-PSO (mejor global)');
xlabel(ax1, 'Evaluaciones de funcion de costo J');
ylabel(ax1, 'Costo multiobjetivo J (escala log)');
set(ax1, 'YScale', 'log');
title(ax1, sprintf('Convergencia PSO Equitativa (R=%d corridas, %d evals)', R, pcfg.pso.evals_per_run));
legend(ax1, 'Location', 'northeast');
grid(ax1, 'on');

ax2 = nexttile;
hold(ax2, 'on');
local_draw_box(ax2, 1, H_pid(end, :), c_pid);
local_draw_box(ax2, 2, H_fis(end, :), c_fis);
set(ax2, 'XTick', [1, 2], 'XTickLabel', {'PID-PSO (R=30)', 'FIS Mamdani-PSO (R=30)'});
xlim(ax2, [0.4, 2.6]);
ylabel(ax2, 'Costo final J*');
title(ax2, 'Dispersion del Optimo entre Corridas Independientes');
grid(ax2, 'on');

exportgraphics(fig, fullfile(fig_dir, 'fase2_convergencia_pso.png'), 'Resolution', 300);
close(fig);
end

function local_plot_respuesta_nominal(sim_pid, sim_fis, m_pid, m_fis, pcfg, fig_dir)
c_pid = [0.12, 0.45, 0.78];
c_fis = [0.85, 0.28, 0.12];
tol = pcfg.cost.settling_band * (pcfg.nominal.r_final - pcfg.nominal.y_init);

fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1120, 800], 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile;
plot(ax1, sim_pid.t, sim_pid.r_cm, 'k--', 'LineWidth', 1.3, 'DisplayName', 'Referencia r(t)'); hold(ax1, 'on');
yline(ax1, pcfg.nominal.r_final + tol, ':', 'Color', [0.45 0.45 0.45], 'DisplayName', 'Banda \pm 2%');
yline(ax1, pcfg.nominal.r_final - tol, ':', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
plot(ax1, sim_pid.t, sim_pid.y_cm, 'Color', c_pid, 'LineWidth', 1.7, ...
    'DisplayName', sprintf('PID-PSO (ts=%.1fs, Mp=%.2f%%, ITAE=%.1f)', m_pid.ts, m_pid.Mp, m_pid.ITAE));
plot(ax1, sim_fis.t, sim_fis.y_cm, 'Color', c_fis, 'LineWidth', 1.7, ...
    'DisplayName', sprintf('FIS-PSO (ts=%.1fs, Mp=%.2f%%, ITAE=%.1f)', m_fis.ts, m_fis.Mp, m_fis.ITAE));
ylabel(ax1, 'Nivel y(t) [cm]');
title(ax1, 'Respuesta Nominal Optima Tras Sintonizacion PSO Equitativa (Escalon 6 \rightarrow 11 cm, Z=50%)');
legend(ax1, 'Location', 'southeast');
grid(ax1, 'on');

ax2 = nexttile;
plot(ax2, sim_pid.t, sim_pid.u_pct, 'Color', c_pid, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('PID-PSO (||u||_{L2}=%.1f, TV=%.1f)', m_pid.u_L2, m_pid.TV_u)); hold(ax2, 'on');
plot(ax2, sim_fis.t, sim_fis.u_pct, 'Color', c_fis, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('FIS-PSO (||u||_{L2}=%.1f, TV=%.1f)', m_fis.u_L2, m_fis.TV_u));
yline(ax2, pcfg.actuator.u_min, 'k:', 'HandleVisibility', 'off');
yline(ax2, pcfg.actuator.u_max, 'k:', 'HandleVisibility', 'off');
ylabel(ax2, 'Bomba u(t) [%]');
ylim(ax2, [-5, 105]);
legend(ax2, 'Location', 'northeast');
grid(ax2, 'on');

ax3 = nexttile;
idx_z = sim_pid.t >= 12.0 & sim_pid.t <= 60.0;
plot(ax3, sim_pid.t(idx_z), sim_pid.r_cm(idx_z), 'k--', 'LineWidth', 1.2, 'DisplayName', 'r(t)'); hold(ax3, 'on');
yline(ax3, pcfg.nominal.r_final + tol, ':', 'Color', [0.45 0.45 0.45], 'DisplayName', '\pm 2% (\pm 0.10 cm)');
yline(ax3, pcfg.nominal.r_final - tol, ':', 'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
plot(ax3, sim_pid.t(idx_z), sim_pid.y_cm(idx_z), 'Color', c_pid, 'LineWidth', 1.7, 'DisplayName', 'PID-PSO');
plot(ax3, sim_fis.t(idx_z), sim_fis.y_cm(idx_z), 'Color', c_fis, 'LineWidth', 1.7, 'DisplayName', 'FIS-PSO');
ylabel(ax3, 'Zoom Nivel [cm]');
xlabel(ax3, 'Tiempo [s]');
ylim(ax3, [10.4, 11.35]);
title(ax3, 'Detalle del Regimen Transitorio y Cumplimiento de Banda \pm 2% (Meta M_p \leq 2%)');
legend(ax3, 'Location', 'southeast', 'NumColumns', 2);
grid(ax3, 'on');

exportgraphics(fig, fullfile(fig_dir, 'fase2_respuesta_nominal_optima.png'), 'Resolution', 300);
close(fig);
end

function local_plot_fis_mfs(bp_best, fis_opt, fig_dir)
fis_nom = build_mamdani_fis();
x = linspace(-1.0, 1.0, 401);

fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1180, 760], 'Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

vars = {'Inputs', 1, 'Error normalizado e_n', bp_best.e; ...
        'Inputs', 2, 'Tasa de cambio normalizada \Delta e_n', bp_best.de; ...
        'Outputs', 1, 'Incremento normalizado \Delta u_n', bp_best.du};
cols = lines(7);

for v = 1:3
    ax = nexttile;
    hold(ax, 'on');
    for m = 1:7
        if strcmp(vars{v, 1}, 'Inputs')
            mu_opt = evalmf(fis_opt.Inputs(vars{v, 2}).MembershipFunctions(m), x);
            mu_nom = evalmf(fis_nom.Inputs(vars{v, 2}).MembershipFunctions(m), x);
        else
            mu_opt = evalmf(fis_opt.Outputs(vars{v, 2}).MembershipFunctions(m), x);
            mu_nom = evalmf(fis_nom.Outputs(vars{v, 2}).MembershipFunctions(m), x);
        end
        plot(ax, x, mu_nom, ':', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.0, 'HandleVisibility', 'off');
        plot(ax, x, mu_opt, '-', 'Color', cols(m, :), 'LineWidth', 1.6, 'HandleVisibility', 'off');
    end
    bp_v = vars{v, 4};
    title(ax, sprintf('%s ([%.2f, %.2f, %.2f])', vars{v, 3}, bp_v(1), bp_v(2), bp_v(3)));
    xlabel(ax, 'Universo [-1, 1]');
    ylabel(ax, 'Membresia \mu');
    ylim(ax, [-0.05, 1.08]);
    grid(ax, 'on');
end

ax4 = nexttile;
g = linspace(-1.0, 1.0, 35);
[E, DE] = meshgrid(g, g);
DU = reshape(evalfis(fis_opt, [E(:), DE(:)]), size(E));
surf(ax4, E, DE, DU, 'EdgeAlpha', 0.35);
colormap(ax4, parula);
colorbar(ax4);
xlabel(ax4, 'e_n');
ylabel(ax4, '\Delta e_n');
zlabel(ax4, '\Delta u_n');
title(ax4, 'Superficie de Control FIS Mamdani Optimizada por PSO');
view(ax4, [-38, 28]);
grid(ax4, 'on');

exportgraphics(fig, fullfile(fig_dir, 'fase2_fis_mfs_optimizadas.png'), 'Resolution', 300);
close(fig);
end

function local_plot_sensibilidad(sens_J, names, fig_dir)
n_sc = numel(names);
cols = lines(n_sc);

fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 900, 500], 'Color', 'w');
ax = axes(fig);
hold(ax, 'on');
for c = 1:n_sc
    local_draw_box(ax, c, sens_J(:, c), cols(c, :));
end
set(ax, 'XTick', 1:n_sc, 'XTickLabel', cellfun(@(s) strrep(s, '_', ' '), names, 'UniformOutput', false));
xlim(ax, [0.4, n_sc + 0.6]);
ylabel(ax, 'Costo final J* (R = 10 corridas/config)');
title(ax, 'Analisis de Sensibilidad de Hiperparametros PSO (Igual Presupuesto: 1,530 evals)');
grid(ax, 'on');

exportgraphics(fig, fullfile(fig_dir, 'fase2_sensibilidad_pso.png'), 'Resolution', 300);
close(fig);
end
