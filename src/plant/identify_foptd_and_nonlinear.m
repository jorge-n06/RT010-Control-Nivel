function res = identify_foptd_and_nonlinear(cfg)
% IDENTIFY_FOPTD_AND_NONLINEAR Identificacion gray-box no lineal y FOPTD multipunto.
%   res = identify_foptd_and_nonlinear(cfg)
%
%   1. Carga los 8 ensayos reales de entrenamiento y 1 ensayo independiente de
%      validacion (Sebastian Aldana, 25-08-2026) desde cfg.paths.sebastian_raw.
%   2. Estima el offset de sensor y0_cm y el ruido empirico de medicion.
%   3. Ajusta los 9 parametros fisicos del modelo no lineal GUNT RT 010 mediante
%      fminsearch en dos etapas (MATLAB Core) sobre las 8 corridas de entrenamiento.
%   4. Evalua el modelo ajustado en la corrida no vista de validacion (100% de
%      las muestras) comparandolo contra un modelo lineal local FOPTD.
%   5. Identifica modelos locales FOPTD P(s) = K*exp(-tau*s)/(Tp*s + 1) en
%      OP1 (5 cm), OP2 (9 cm) y OP3 (13 cm) usando System Identification Toolbox
%      (procest) y verifica concordancia con la linealizacion analitica.
%   6. Exporta tablas CSV, archivo .mat maestro y 4 figuras a 300 DPI.

fprintf('\n====================================================================\n');
fprintf(' FASE 1 (OE1): IDENTIFICACION NO LINEAL REAL Y FOPTD MULTIPUNTO\n');
fprintf('====================================================================\n');

Ts = cfg.Ts;
if ~isfolder(cfg.paths.results), mkdir(cfg.paths.results); end
if ~isfolder(cfg.paths.figures), mkdir(cfg.paths.figures); end

%% 1. Cargar datos reales experimentales (8 entrenamiento + 1 validacion)
n_train = numel(cfg.datasets.train);
train_data = cell(n_train, 1);
for i = 1:n_train
    ds = cfg.datasets.train(i);
    fpath = fullfile(cfg.paths.sebastian_raw, ds.relpath);
    d = load_gunt_rt0x0(fpath, Ts);
    d.Kc = ds.Kc;
    d.tag = ds.tag;
    train_data{i} = d;
    fprintf('  [Train %d/%d] %-16s | N=%4d | Kc=%2.0f | Y=[%.2f, %.2f] cm | Z=[%.0f, %.0f]%%\n', ...
        i, n_train, ds.tag, numel(d.t), ds.Kc, min(d.y_cm), max(d.y_cm), min(d.z_pct), max(d.z_pct));
end

val_path = fullfile(cfg.paths.sebastian_raw, cfg.datasets.validation.relpath);
val_data = load_gunt_rt0x0(val_path, Ts);
val_data.Kc = cfg.datasets.validation.Kc;
val_data.tag = cfg.datasets.validation.tag;
fprintf('  [Valid Unseen] %-14s | N=%4d | Kc=%2.0f | Y=[%.2f, %.2f] cm | Z=[%.0f, %.0f]%%\n', ...
    val_data.tag, numel(val_data.t), val_data.Kc, min(val_data.y_cm), max(val_data.y_cm), ...
    min(val_data.z_pct), max(val_data.z_pct));

%% 2. Estimar offset de cero del sensor y ruido empirico desde entrenamiento
y0_samples = [];
noise_vars = [];
noise_dfs = [];

for i = 1:n_train
    d = train_data{i};
    empty_mask = (d.r_cm < 0.05) & (d.u_pct < 0.05);
    if any(empty_mask)
        y0_samples = [y0_samples; d.y_cm(empty_mask)]; %#ok<AGROW>
    end
    % Mesetas constantes en R y Z para estimar desviacion estandar de sensor
    chg = find((abs(diff(d.r_cm)) > 1e-6) | (abs(diff(d.z_pct)) > 1e-6)) + 1;
    edges = [1; chg; numel(d.t) + 1];
    for s = 1:(numel(edges) - 1)
        a = edges(s);
        b = edges(s + 1) - 1;
        if (b - a + 1) >= 40 && d.r_cm(a) > 0.5
            tail = (b - 19):b;
            seg_std = std(d.y_cm(tail));
            if seg_std < 0.15 && mean(d.y_cm(tail)) > 2.5
                noise_vars(end+1, 1) = seg_std^2; %#ok<AGROW>
                noise_dfs(end+1, 1) = numel(tail) - 1; %#ok<AGROW>
            end
        end
    end
end

y0_est = mean(y0_samples);
noise_std_est = sqrt(sum(noise_vars .* noise_dfs) / max(sum(noise_dfs), 1));
fprintf('\n  Sensor empirico (entrenamiento): y0 = %.4f cm | sigma_y = %.4f cm\n', ...
    y0_est, noise_std_est);

%% 3. Ajuste gray-box no lineal (fminsearch en 2 etapas sobre 8 corridas reales)
p_init = cfg.plant;
p_init.y0_cm = y0_est;
p_init.sensor_noise_std_cm = noise_std_est;

% Limites fisicos: [k_in, u_dead, gamma_u, c0, c1, c2, h_pipe_cm, tau_delay, tau_pump]
lb = [0.010, 15.0, 0.60, 0.000, 0.020, -0.150,  0.10, 0.20, 0.05];
ub = [0.150, 32.0, 1.80, 0.050, 0.800,  0.500, 30.00, 2.50, 3.00];

theta0_phys = [p_init.k_in, p_init.u_dead, p_init.gamma_u, p_init.c0, ...
               p_init.c1, p_init.c2, p_init.h_pipe_cm, p_init.tau_delay, p_init.tau_pump];
z0 = local_phys_to_unconstrained(theta0_phys, lb, ub);

% Preconstruir mascaras de entrenamiento: excluir solo transitorio inicial con
% salpicadura R=5 en z50_1/2/3 para evitar sesgo por oscilacion de fondo
train_masks = cell(n_train, 1);
for i = 1:n_train
    d = train_data{i};
    m = true(size(d.t));
    if startsWith(d.tag, 'z50_') && d.Kc == 10
        m = ~((d.r_cm > 0.5) & (d.r_cm < 6.0));
    end
    train_masks{i} = m;
end

obj_fun = @(z) local_graybox_loss(z, lb, ub, p_init, train_data, train_masks);

fprintf('\n  Iniciando ajuste gray-box (fminsearch, 2 etapas)...\n');
t_fit_start = tic;
opts1 = optimset('Display', 'off', 'MaxFunEvals', 1200, 'MaxIter', 600, ...
    'TolX', 1e-3, 'TolFun', 1e-3);
[z1, fval1] = fminsearch(obj_fun, z0, opts1);

opts2 = optimset('Display', 'off', 'MaxFunEvals', 1500, 'MaxIter', 800, ...
    'TolX', 1e-4, 'TolFun', 1e-4);
[z_opt, fval2] = fminsearch(obj_fun, z1, opts2);
fit_elapsed = toc(t_fit_start);

theta_opt = local_unconstrained_to_phys(z_opt, lb, ub);
plant_id = p_init;
plant_id.k_in      = theta_opt(1);
plant_id.u_dead    = theta_opt(2);
plant_id.gamma_u   = theta_opt(3);
plant_id.c0        = theta_opt(4);
plant_id.c1        = theta_opt(5);
plant_id.c2        = theta_opt(6);
plant_id.h_pipe_cm = theta_opt(7);
plant_id.tau_delay = theta_opt(8);
plant_id.tau_pump  = theta_opt(9);

fprintf('  Ajuste completado en %.1f s | RMSE_train(0->1->2): %.4f -> %.4f -> %.4f cm\n', ...
    fit_elapsed, obj_fun(z0), fval1, fval2);
fprintf('  Parametros identificados:\n');
fprintf('    k_in = %.5f | u_dead = %.2f%% | gamma_u = %.4f\n', ...
    plant_id.k_in, plant_id.u_dead, plant_id.gamma_u);
fprintf('    c0 = %.5f | c1 = %.5f | c2 = %.5f | h_pipe = %.2f cm\n', ...
    plant_id.c0, plant_id.c1, plant_id.c2, plant_id.h_pipe_cm);
fprintf('    tau_delay = %.3f s | tau_pump = %.3f s | y0 = %.4f cm\n', ...
    plant_id.tau_delay, plant_id.tau_pump, plant_id.y0_cm);

%% 4. Evaluacion integral en entrenamiento y validacion no vista (100% muestras)
n_all = n_train + 1;
ds_names = cell(n_all, 1);
ds_role = cell(n_all, 1);
ds_kc = zeros(n_all, 1);
ds_n = zeros(n_all, 1);
ds_nrmse = zeros(n_all, 1);
ds_rmse = zeros(n_all, 1);
ds_mae = zeros(n_all, 1);
ds_r2 = zeros(n_all, 1);

train_sims = cell(n_train, 1);
for i = 1:n_train
    d = train_data{i};
    sim_i = simulate_plant_closedloop_p(d.t, d.r_cm, d.z_pct, d.Kc, d.y_cm(1), plant_id);
    train_sims{i} = sim_i;
    m_i = local_fit_metrics(d.y_cm, sim_i.y_cm);
    ds_names{i} = d.tag;
    ds_role{i} = 'Entrenamiento';
    ds_kc(i) = d.Kc;
    ds_n(i) = numel(d.t);
    ds_nrmse(i) = m_i.NRMSE_pct;
    ds_rmse(i) = m_i.RMSE;
    ds_mae(i) = m_i.MAE;
    ds_r2(i) = m_i.R2;
end

val_sim = simulate_plant_closedloop_p(val_data.t, val_data.r_cm, val_data.z_pct, ...
    val_data.Kc, val_data.y_cm(1), plant_id);
m_val = local_fit_metrics(val_data.y_cm, val_sim.y_cm);
m_val_u = local_fit_metrics(val_data.u_pct, val_sim.u_pct);

ds_names{n_all} = val_data.tag;
ds_role{n_all} = 'Validacion_No_Vista';
ds_kc(n_all) = val_data.Kc;
ds_n(n_all) = numel(val_data.t);
ds_nrmse(n_all) = m_val.NRMSE_pct;
ds_rmse(n_all) = m_val.RMSE;
ds_mae(n_all) = m_val.MAE;
ds_r2(n_all) = m_val.R2;

val_table = table(ds_names, ds_role, ds_kc, ds_n, ds_nrmse, ds_rmse, ds_mae, ds_r2, ...
    'VariableNames', {'Conjunto', 'Rol', 'Kc', 'Muestras', 'NRMSE_pct', 'RMSE_cm', 'MAE_cm', 'R2'});

fprintf('\n  Resumen de ajuste en datos reales (100%% muestras):\n');
disp(val_table);
writetable(val_table, fullfile(cfg.paths.results, 'fase1_validacion_tabla.csv'));

% Simulacion de referencia lineal local FOPTD (OP2 = 9 cm, Z = 50%) sobre
% la trayectoria de validacion para demostrar la brecha por no linealidad
lin_op2 = rt010_linearize(9.0, cfg.plant.z_nom, plant_id);
val_lin_sim = local_sim_linear_foptd_closedloop(val_data.t, val_data.r_cm, val_data.z_pct, ...
    val_data.Kc, lin_op2, plant_id.y0_cm, cfg.actuator);
m_val_lin = local_fit_metrics(val_data.y_cm, val_lin_sim.y_cm);

fprintf('  Validacion no vista (Datos_Validacion_Kc15_RRandom_ZRandom.dat):\n');
fprintf('    Modelo No Lineal : NRMSE = %6.2f%% | RMSE = %.4f cm | MAE = %.4f cm | R2 = %.4f\n', ...
    m_val.NRMSE_pct, m_val.RMSE, m_val.MAE, m_val.R2);
fprintf('    FOPTD Local (OP2): NRMSE = %6.2f%% | RMSE = %.4f cm | MAE = %.4f cm | R2 = %.4f\n', ...
    m_val_lin.NRMSE_pct, m_val_lin.RMSE, m_val_lin.MAE, m_val_lin.R2);
fprintf('    Senal de Control : NRMSE(U) = %6.2f%% | RMSE(U) = %.2f%%\n', ...
    m_val_u.NRMSE_pct, m_val_u.RMSE);

% Analisis de residuos sobre validacion no vista
res_y = val_data.y_cm - val_sim.y_cm;
max_lag = 25;
[lags_acf, acf_e, bound_99] = local_xcorr_norm(res_y, res_y, max_lag, true);
[lags_ccf, ccf_re, ~] = local_xcorr_norm(val_data.r_cm - mean(val_data.r_cm), res_y, max_lag, false);
[~, ccf_ze, ~] = local_xcorr_norm(val_data.z_pct - mean(val_data.z_pct), res_y, max_lag, false);

%% 5. Identificacion local FOPTD multipunto con System Identification Toolbox (procest)
op = cfg.op_points;
n_op = numel(op.y_cm);
foptd_list = cell(n_op, 1);

op_names = op.names(:);
op_y0 = op.y_cm(:);
op_u0 = zeros(n_op, 1);
op_K_id = zeros(n_op, 1);
op_Tp_id = zeros(n_op, 1);
op_tau_id = zeros(n_op, 1);
op_K_ana = zeros(n_op, 1);
op_Tp_ana = zeros(n_op, 1);
op_tau_ana = zeros(n_op, 1);
op_nrmse = zeros(n_op, 1);
op_rmse = zeros(n_op, 1);
op_mae = zeros(n_op, 1);

t_op = (0 : Ts : (op.t_pre_s + op.t_post_s))';
n_pre_steps = round(op.t_pre_s / Ts);

opt_proc = procestOptions('InitialCondition', 'zero', 'Focus', 'simulation');

fprintf('\n  Identificacion local FOPTD (procest) sobre planta RT 010 identificada:\n');
for k = 1:n_op
    y0_k = op.y_cm(k);
    z0_k = op.z_pct(k);
    u0_k = rt010_equilibrium_u(y0_k, z0_k, plant_id);
    op_u0(k) = u0_k;

    u_step = u0_k * ones(size(t_op));
    u_step(n_pre_steps + 1 : end) = u0_k + op.step_du_pct(k);

    sim_step = simulate_plant_openloop(t_op, u_step, z0_k, y0_k, plant_id, 0.0, []);
    raw_step = struct('t', t_op, 'r_cm', NaN(size(t_op)), ...
        'y_cm', sim_step.y_clean_cm, 'u_pct', u_step, 'z_pct', z0_k * ones(size(t_op)));
    proc_step = preprocess_ident_data(raw_step, Ts, 'ApplyFilter', false, 'PreSteadyTime', op.t_pre_s - 1.0);

    sys_init = idproc('P1D', 'TimeUnit', 'seconds');
    sys_init.Structure.Kp.Minimum = 0.0;
    sys_init.Structure.Tp1.Minimum = 0.5;
    sys_init.Structure.Td.Minimum = 0.0;
    sys_init.Structure.Td.Maximum = 10.0;

    sys_id = procest(proc_step.z_full, sys_init, opt_proc);
    y_sim_id = sim(sys_id, proc_step.z_full);
    dh_hat = y_sim_id.OutputData;

    mk = local_fit_metrics(proc_step.dy, dh_hat);
    lin_k = rt010_linearize(y0_k, z0_k, plant_id);

    op_K_id(k) = sys_id.Kp;
    op_Tp_id(k) = sys_id.Tp1;
    op_tau_id(k) = sys_id.Td;
    op_K_ana(k) = lin_k.K;
    op_Tp_ana(k) = lin_k.Tp;
    op_tau_ana(k) = lin_k.tau_eff;
    op_nrmse(k) = mk.NRMSE_pct;
    op_rmse(k) = mk.RMSE;
    op_mae(k) = mk.MAE;

    foptd_list{k} = struct('name', op.names{k}, 'y0_cm', y0_k, 'u0_pct', u0_k, ...
        'z0_pct', z0_k, 't', t_op, 'dh_meas', proc_step.dy, 'dh_foptd', dh_hat, ...
        'du', proc_step.du, 'sys_id', sys_id, 'lin_ana', lin_k, 'metrics', mk);
end

foptd_table = table(op_names, op_y0, op_u0, op_K_id, op_K_ana, op_Tp_id, op_Tp_ana, ...
    op_tau_id, op_tau_ana, op_nrmse, op_rmse, op_mae, ...
    'VariableNames', {'Punto', 'y0_cm', 'u0_pct', 'K_FOPTD', 'K_Analitico', ...
    'Tp_FOPTD_s', 'Tp_Analitico_s', 'Tau_FOPTD_s', 'Tau_Ef_Analitico_s', ...
    'NRMSE_pct', 'RMSE_cm', 'MAE_cm'});
disp(foptd_table);
writetable(foptd_table, fullfile(cfg.paths.results, 'fase1_foptd_tabla.csv'));

%% 6. Generar y exportar 4 figuras a 300 DPI
local_plot_validacion_real(val_data, val_sim, val_lin_sim, m_val, m_val_lin, m_val_u, cfg.paths.figures);
local_plot_entrenamiento_resumen(train_data, train_sims, val_table, cfg.paths.figures);
local_plot_residuos(val_data.t, res_y, lags_acf, acf_e, lags_ccf, ccf_re, ccf_ze, bound_99, cfg.paths.figures);
local_plot_foptd_multipunto(foptd_list, foptd_table, cfg.paths.figures);

%% 7. Guardar bundle completo .mat para Fases 2-5
res = struct();
res.cfg_version = cfg.version;
res.data_source = 'real_sebastian_aldana_25_08_2026';
res.plant_initial = p_init;
res.plant_identified = plant_id;
res.fit_elapsed_s = fit_elapsed;
res.val_table = val_table;
res.foptd_table = foptd_table;
res.foptd_models = foptd_list;
res.lin_nominal_op2 = lin_op2;
res.val_data = val_data;
res.val_sim = val_sim;
res.val_lin_sim = val_lin_sim;
res.val_metrics = m_val;
res.val_lin_metrics = m_val_lin;
res.residuals = struct('e_y', res_y, 'lags_acf', lags_acf, 'acf_e', acf_e, ...
    'lags_ccf', lags_ccf, 'ccf_re', ccf_re, 'ccf_ze', ccf_ze, 'bound_99', bound_99);

save(fullfile(cfg.paths.results, 'fase1_identificacion.mat'), 'res');
fprintf('\n  Resultados guardados en: %s\n', cfg.paths.results);
end

%% --- Funciones locales ---

function z = local_phys_to_unconstrained(p_vec, lb, ub)
r = min(max((p_vec - lb) ./ (ub - lb), 1e-4), 1.0 - 1e-4);
z = log(r ./ (1.0 - r));
end

function p_vec = local_unconstrained_to_phys(z, lb, ub)
s = 1.0 ./ (1.0 + exp(-max(min(z, 30.0), -30.0)));
p_vec = lb + (ub - lb) .* s;
end

function loss = local_graybox_loss(z, lb, ub, p_base, train_data, train_masks)
p_vec = local_unconstrained_to_phys(z, lb, ub);
p = p_base;
p.k_in      = p_vec(1);
p.u_dead    = p_vec(2);
p.gamma_u   = p_vec(3);
p.c0        = p_vec(4);
p.c1        = p_vec(5);
p.c2        = p_vec(6);
p.h_pipe_cm = p_vec(7);
p.tau_delay = p_vec(8);
p.tau_pump  = p_vec(9);

% Garantizar monotonía y positividad de descarga respecto a Z in [0, 100]
z_grid = [0.0, 0.25, 0.50, 0.75, 1.0];
c_grid = p.c0 + p.c1 * z_grid + p.c2 * (z_grid .^ 2);
dc_grid = p.c1 + 2.0 * p.c2 * z_grid;
if any(c_grid < 0.0) || any(dc_grid <= 0.0)
    loss = 1e4 + sum(max(-c_grid, 0.0)) * 1e4 + sum(max(-dc_grid, 0.0)) * 1e4;
    return;
end

sq_err_sum = 0.0;
n_tot = 0;
for i = 1:numel(train_data)
    d = train_data{i};
    sim_i = simulate_plant_closedloop_p(d.t, d.r_cm, d.z_pct, d.Kc, d.y_cm(1), p);
    m = train_masks{i};
    err = d.y_cm(m) - sim_i.y_cm(m);
    sq_err_sum = sq_err_sum + sum(err .^ 2);
    n_tot = n_tot + numel(err);
end
loss = sqrt(sq_err_sum / max(n_tot, 1));
end

function m = local_fit_metrics(y_true, y_hat)
err = y_true(:) - y_hat(:);
denom = norm(y_true(:) - mean(y_true(:)));
if denom > 1e-12
    nrmse = 100.0 * (1.0 - norm(err) / denom);
    r2 = 1.0 - sum(err .^ 2) / sum((y_true(:) - mean(y_true(:))) .^ 2);
else
    nrmse = NaN;
    r2 = NaN;
end
m = struct('NRMSE_pct', nrmse, 'RMSE', sqrt(mean(err .^ 2)), ...
    'MAE', mean(abs(err)), 'R2', r2);
end

function [lags, corr_vals, bound_99] = local_xcorr_norm(x, y, max_lag, is_acf)
x = x(:) - mean(x(:));
y = y(:) - mean(y(:));
N = numel(x);
denom = sqrt(sum(x .^ 2) * sum(y .^ 2));
if denom < 1e-12
    denom = 1.0;
end
if is_acf
    lags = (1:max_lag)';
    corr_vals = zeros(max_lag, 1);
    for l = 1:max_lag
        corr_vals(l) = sum(x(1:(N - l)) .* y((1 + l):N)) / denom;
    end
else
    lags = (-max_lag:max_lag)';
    corr_vals = zeros(numel(lags), 1);
    for idx = 1:numel(lags)
        l = lags(idx);
        if l >= 0
            corr_vals(idx) = sum(x(1:(N - l)) .* y((1 + l):N)) / denom;
        else
            k = -l;
            corr_vals(idx) = sum(x((1 + k):N) .* y(1:(N - k))) / denom;
        end
    end
end
bound_99 = 2.576 / sqrt(N);
end

function lin_sim = local_sim_linear_foptd_closedloop(t, r_cm, z_pct, Kc, lin, y0_sensor, act)
N = numel(t);
dt = t(2) - t(1);
d_steps = max(0, round(lin.tau_eff / dt));

y = zeros(N, 1);
u = zeros(N, 1);
y(1) = lin.y0_cm; % inicia en vecindad de punto de equilibrio o primer valor
y(1) = y0_sensor;
u(1) = min(max(Kc * (r_cm(1) - y(1)), act.u_min), act.u_max);

dy = y(1) - lin.y0_cm;
a = exp(-dt / lin.Tp);
b_gain = 1.0 - a;

for k = 1:(N - 1)
    u(k) = min(max(Kc * (r_cm(k) - (lin.y0_cm + dy)), act.u_min), act.u_max);
    idx_del = k - d_steps;
    if idx_del < 1
        du_del = 0.0 - lin.u0_pct;
    else
        du_del = u(idx_del) - lin.u0_pct;
    end
    dz = z_pct(k) - lin.z0_pct;
    dy_ss = lin.K * du_del + lin.Kz * dz;
    dy = a * dy + b_gain * dy_ss;
    y(k + 1) = max(min(lin.y0_cm + dy, 30.0 + y0_sensor), y0_sensor);
    dy = y(k + 1) - lin.y0_cm;
end
u(N) = min(max(Kc * (r_cm(N) - y(N)), act.u_min), act.u_max);
lin_sim = struct('t', t, 'y_cm', y, 'u_pct', u);
end

function local_plot_validacion_real(val, sim_nl, sim_lin, m_nl, m_lin, m_u, fig_dir)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1100, 780], 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(val.t, val.r_cm, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Referencia R(t)'); hold on;
plot(val.t, val.y_cm, 'Color', [0.15 0.45 0.78], 'LineWidth', 1.4, 'DisplayName', 'Medicion real GUNT RT 010');
plot(val.t, sim_nl.y_cm, 'Color', [0.85 0.25 0.12], 'LineWidth', 1.6, ...
    'DisplayName', sprintf('Modelo No Lineal (NRMSE = %.2f%%)', m_nl.NRMSE_pct));
plot(val.t, sim_lin.y_cm, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.3, ...
    'DisplayName', sprintf('FOPTD Local OP2 (NRMSE = %.2f%%)', m_lin.NRMSE_pct));
ylabel('Nivel [cm]');
title('Validacion Estrictamente No Vista: Datos\_Validacion\_Kc15\_RRandom\_ZRandom.dat (Kc = 15)');
legend('Location', 'best', 'NumColumns', 2);
grid on;

nexttile;
plot(val.t, val.u_pct, 'Color', [0.15 0.45 0.78], 'LineWidth', 1.2, 'DisplayName', 'Bomba real U(t)'); hold on;
plot(val.t, sim_nl.u_pct, 'Color', [0.85 0.25 0.12], 'LineWidth', 1.3, ...
    'DisplayName', sprintf('Bomba simulada (NRMSE = %.2f%%)', m_u.NRMSE_pct));
ylabel('Bomba U [%]');
ylim([-5, 105]);
legend('Location', 'best');
grid on;

nexttile;
stairs(val.t, val.z_pct, 'Color', [0.10 0.55 0.30], 'LineWidth', 1.5, 'DisplayName', 'Valvula de descarga Z(t)');
ylabel('Valvula Z [%]');
xlabel('Tiempo [s]');
ylim([-5, 105]);
legend('Location', 'best');
grid on;

exportgraphics(fig, fullfile(fig_dir, 'fase1_validacion_real_sebastian.png'), 'Resolution', 300);
close(fig);
end

function local_plot_entrenamiento_resumen(train_data, train_sims, val_table, fig_dir)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1150, 700], 'Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

pick_idx = [1, 4, 5, 8]; % z50_1, z50_1(kp15), w9_1, w9_1(kp15)
for k = 1:numel(pick_idx)
    idx = pick_idx(k);
    d = train_data{idx};
    s = train_sims{idx};
    nexttile;
    plot(d.t, d.r_cm, 'k--', 'LineWidth', 1.0, 'DisplayName', 'R'); hold on;
    plot(d.t, d.y_cm, 'Color', [0.15 0.45 0.78], 'LineWidth', 1.3, 'DisplayName', 'Y real');
    plot(d.t, s.y_cm, 'Color', [0.85 0.25 0.12], 'LineWidth', 1.3, 'DisplayName', 'Y modelo');
    title(sprintf('%s (Kc=%.0f | NRMSE=%.1f%% | RMSE=%.2f cm)', ...
        strrep(d.tag, '_', '\_'), d.Kc, val_table.NRMSE_pct(idx), val_table.RMSE_cm(idx)));
    xlabel('Tiempo [s]');
    ylabel('Nivel [cm]');
    legend('Location', 'best');
    grid on;
end

exportgraphics(fig, fullfile(fig_dir, 'fase1_entrenamiento_resumen.png'), 'Resolution', 300);
close(fig);
end

function local_plot_residuos(t, res_y, lags_acf, acf_e, lags_ccf, ccf_re, ccf_ze, bound_99, fig_dir)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1150, 720], 'Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(t, res_y, 'Color', [0.20 0.40 0.70], 'LineWidth', 0.9); hold on;
yline(0, 'k--');
title(sprintf('Residuos e_y(t) = Y_{real} - Y_{sim} (RMSE = %.3f cm)', sqrt(mean(res_y.^2))));
xlabel('Tiempo [s]');
ylabel('e_y [cm]');
grid on;

nexttile;
histogram(res_y, 35, 'FaceColor', [0.25 0.55 0.80], 'EdgeColor', 'w');
title('Distribucion de residuos en validacion no vista');
xlabel('e_y [cm]');
ylabel('Frecuencia');
grid on;

nexttile;
stem(lags_acf, acf_e, 'filled', 'MarkerSize', 4, 'Color', [0.15 0.45 0.75]); hold on;
yline(bound_99, 'r--', 'LineWidth', 1.1);
yline(-bound_99, 'r--', 'LineWidth', 1.1);
title('Autocorrelacion de residuos R_{ee}(l) (banda 99%)');
xlabel('Retardo l [muestras]');
ylabel('R_{ee}');
ylim([-1.05, 1.05]);
grid on;

nexttile;
plot(lags_ccf, ccf_re, '-o', 'MarkerSize', 3, 'LineWidth', 1.1, 'DisplayName', 'R_{Re}(l)'); hold on;
plot(lags_ccf, ccf_ze, '-s', 'MarkerSize', 3, 'LineWidth', 1.1, 'DisplayName', 'R_{Ze}(l)');
yline(bound_99, 'r--', 'LineWidth', 1.1, 'DisplayName', 'IC 99%');
yline(-bound_99, 'r--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
title('Correlacion cruzada entradas-residuos');
xlabel('Retardo l [muestras]');
ylabel('Correlacion');
ylim([-1.05, 1.05]);
legend('Location', 'best');
grid on;

exportgraphics(fig, fullfile(fig_dir, 'fase1_residuos_correlacion.png'), 'Resolution', 300);
close(fig);
end

function local_plot_foptd_multipunto(foptd_list, foptd_table, fig_dir)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1150, 720], 'Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

for k = 1:numel(foptd_list)
    f = foptd_list{k};
    nexttile;
    plot(f.t, f.dh_meas, 'Color', [0.15 0.45 0.78], 'LineWidth', 1.8, 'DisplayName', 'Planta No Lineal'); hold on;
    plot(f.t, f.dh_foptd, '--', 'Color', [0.85 0.25 0.12], 'LineWidth', 1.5, ...
        'DisplayName', sprintf('FOPTD (NRMSE=%.2f%%)', f.metrics.NRMSE_pct));
    title(sprintf('%s (y_0=%.0f cm | K=%.3f cm/%% | T_p=%.1f s | \\tau=%.2f s)', ...
        strrep(f.name, '_', '\_'), f.y0_cm, f.sys_id.Kp, f.sys_id.Tp1, f.sys_id.Td));
    xlabel('Tiempo [s]');
    ylabel('\Delta y [cm]');
    legend('Location', 'best');
    grid on;
end

nexttile;
yyaxis left;
plot(foptd_table.y0_cm, foptd_table.K_FOPTD, 'o-', 'LineWidth', 1.8, 'MarkerSize', 7, 'DisplayName', 'K identificados'); hold on;
plot(foptd_table.y0_cm, foptd_table.K_Analitico, 'x--', 'LineWidth', 1.3, 'MarkerSize', 8, 'DisplayName', 'K analiticos');
ylabel('Ganancia estatica K [cm/%]');

yyaxis right;
plot(foptd_table.y0_cm, foptd_table.Tp_FOPTD_s, 's-', 'LineWidth', 1.8, 'MarkerSize', 7, 'DisplayName', 'T_p identificados');
plot(foptd_table.y0_cm, foptd_table.Tp_Analitico_s, '+--', 'LineWidth', 1.3, 'MarkerSize', 8, 'DisplayName', 'T_p analiticos');
ylabel('Constante de tiempo T_p [s]');

xlabel('Punto de operacion y_0 [cm] (Z = 50%)');
title('Dependencia no lineal de K(y_0) y T_p(y_0) en GUNT RT 010');
legend('Location', 'best');
grid on;

exportgraphics(fig, fullfile(fig_dir, 'fase1_foptd_multipunto.png'), 'Resolution', 300);
close(fig);
end
