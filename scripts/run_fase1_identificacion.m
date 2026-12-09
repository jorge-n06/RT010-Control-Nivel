function out = run_fase1_identificacion()
% RUN_FASE1_IDENTIFICACION Ejecucion completa de Fase 1 (OE1).
%   out = run_fase1_identificacion()
%
%   1. Ejecuta la identificacion no lineal sobre los datos reales de Sebastian
%      Aldana (25-08-2026) y la identificacion local FOPTD multipunto.
%   2. Construye y guarda el FIS Mamdani nominal (fase1_fis_nominal.fis) y
%      exporta su superficie de control.
%   3. Ejecuta una verificacion comparativa en lazo cerrado con controladores
%      base (pre-PSO): P experimental (Kc=15), PID-SIMC base y FIS base.

cfg = proyecto_config();

%% 1. Identificacion real + FOPTD multipunto
res = identify_foptd_and_nonlinear(cfg);
plant_id = res.plant_identified;

%% 2. FIS Mamdani nominal y grafica de superficie de control
fis_path = fullfile(cfg.paths.results, 'fase1_fis_nominal.fis');
fis_nom = build_mamdani_fis([], fis_path);
local_plot_fis_surface(fis_nom, cfg.paths.figures);

%% 3. Verificacion base en lazo cerrado (pre-PSO) sobre planta real identificada
Ts = cfg.Ts;
t = (0 : Ts : 360.0)';
N = numel(t);

r_cm = 6.0 * ones(N, 1);
r_cm(t >= 20.0  & t < 120.0) = 10.0;
r_cm(t >= 120.0 & t < 290.0) = 14.0;
r_cm(t >= 290.0)             = 9.0;

z_pct = 50.0 * ones(N, 1);
z_pct(t >= 220.0) = 75.0; % Perturbacion de descarga

% Sintonizacion base SIMC sobre modelo FOPTD nominal (OP2 = 9 cm)
lin2 = res.lin_nominal_op2;
tau_c = max(1.5 * lin2.tau_eff, 2.5);
Kp_imc = lin2.Tp / (lin2.K * (tau_c + lin2.tau_eff));
Ti_imc = min(lin2.Tp, 4.0 * (tau_c + lin2.tau_eff));
pid_base = struct('Kp', Kp_imc, 'Ki', Kp_imc / Ti_imc, 'Kd', 0.5 * Kp_imc, ...
    'Tf', 0.4, 'aw_mode', 'backcalc');

% Parametros heuristicos base (pre-PSO) del FIS incremental
fis_base = struct('Ge', 1.0 / 6.0, 'Gde', 1.0 / 1.5, 'Gu', 12.0, 'Tf', 0.4);

sim_p   = local_sim_closedloop('P',   r_cm, z_pct, t, 6.0, plant_id, cfg.actuator, 15.0, [], []);
sim_pid = local_sim_closedloop('PID', r_cm, z_pct, t, 6.0, plant_id, cfg.actuator, [], pid_base, []);
sim_fis = local_sim_closedloop('FIS', r_cm, z_pct, t, 6.0, plant_id, cfg.actuator, [], fis_base, fis_nom);

% Metricas resumen de verificacion base (pre-PSO)
m_p   = local_base_metrics(t, r_cm, sim_p.y_cm,   sim_p.u_pct,   Ts, cfg.actuator);
m_pid = local_base_metrics(t, r_cm, sim_pid.y_cm, sim_pid.u_pct, Ts, cfg.actuator);
m_fis = local_base_metrics(t, r_cm, sim_fis.y_cm, sim_fis.u_pct, Ts, cfg.actuator);

base_table = table( ...
    {'P_Experimental_Kc15'; 'PID_SIMC_Base_PrePSO'; 'FIS_Mamdani_Base_PrePSO'}, ...
    [m_p.IAE; m_pid.IAE; m_fis.IAE], ...
    [m_p.ITAE; m_pid.ITAE; m_fis.ITAE], ...
    [m_p.u_L2; m_pid.u_L2; m_fis.u_L2], ...
    [m_p.TV_u; m_pid.TV_u; m_fis.TV_u], ...
    [m_p.sat_pct; m_pid.sat_pct; m_fis.sat_pct], ...
    [m_p.ess_pre_dist; m_pid.ess_pre_dist; m_fis.ess_pre_dist], ...
    'VariableNames', {'Controlador_Base', 'IAE_cm_s', 'ITAE_cm_s2', 'Norma_L2_u', 'TV_u', 'Sat_pct', 'ess_215s_cm'});

fprintf('\n====================================================================\n');
fprintf(' VERIFICACION BASE EN LAZO CERRADO (PRE-PSO, PLANTA REAL GUNT RT010)\n');
fprintf('====================================================================\n');
disp(base_table);
fprintf('  Nota: Los controladores PID y FIS aqui evaluados son lineas base\n');
fprintf('  pre-optimizacion. En Fase 2 ambos se sintonizaran con PSO bajo\n');
fprintf('  identica funcion de costo J y presupuesto de evaluaciones.\n\n');

local_plot_base_closedloop(t, r_cm, z_pct, sim_p, sim_pid, sim_fis, cfg.actuator, cfg.paths.figures);

out = struct('ident', res, 'fis_nominal', fis_nom, 'pid_base', pid_base, ...
    'fis_base', fis_base, 'base_table', base_table);
end

%% --- Funciones auxiliares locales ---

function sim = local_sim_closedloop(mode, r_cm, z_pct, t, y_init, p, act, Kc, ctrl_p, fis)
N = numel(t);
Ts = t(2) - t(1);
d_samples = p.tau_delay / Ts;

h_cur = max(y_init - p.y0_cm, 0.0);
u0 = rt010_equilibrium_u(y_init, z_pct(1), p);
q_cur = p.k_in * (max(u0 - p.u_dead, 0.0) ^ p.gamma_u);

if strcmp(mode, 'PID')
    st = pid_init_state(u0);
elseif strcmp(mode, 'FIS')
    st = fis_init_state(u0);
end

% Ruido deterministico con semilla fija para verificacion reproducible
prev_rng = rng;
rng(202601, 'twister');
noise = p.sensor_noise_std_cm * randn(N, 1);
rng(prev_rng);

y_clean = zeros(N, 1);
y_meas  = zeros(N, 1);
u_vec   = zeros(N, 1);

for k = 1:N
    y_clean(k) = h_cur + p.y0_cm;
    y_meas(k) = max(y_clean(k) + noise(k), 0.0);

    switch mode
        case 'P'
            u_k = min(max(Kc * (r_cm(k) - y_meas(k)), act.u_min), act.u_max);
        case 'PID'
            [u_k, st] = pid_discrete_step(r_cm(k), y_meas(k), st, ctrl_p, Ts, act);
        case 'FIS'
            [u_k, st] = fis_incremental_step(r_cm(k), y_meas(k), st, fis, ctrl_p, Ts, act);
    end
    u_vec(k) = u_k;

    if k < N
        uk = local_u_del(u_vec, k, k, d_samples);
        um = local_u_del(u_vec, k, k + 0.5, d_samples);
        un = local_u_del(u_vec, k, k + 1.0, d_samples);
        zk = z_pct(k);
        zn = z_pct(k + 1);
        zm = 0.5 * (zk + zn);

        xk = [h_cur; q_cur];
        k1 = rt010_nonlinear_ode(xk, uk, zk, p);
        k2 = rt010_nonlinear_ode(xk + 0.5 * Ts * k1, um, zm, p);
        k3 = rt010_nonlinear_ode(xk + 0.5 * Ts * k2, um, zm, p);
        k4 = rt010_nonlinear_ode(xk + Ts * k3, un, zn, p);
        xn = xk + (Ts / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
        h_cur = max(min(xn(1), p.H_max_cm), 0.0);
        q_cur = max(xn(2), 0.0);
    end
end

sim = struct('t', t, 'y_cm', y_meas, 'y_clean_cm', y_clean, 'u_pct', u_vec);
end

function val = local_u_del(u_hist, k_avail, idx_float, d_samples)
idx_q = idx_float - d_samples;
if idx_q <= 1.0
    val = u_hist(1);
elseif idx_q >= k_avail
    val = u_hist(k_avail);
else
    i0 = floor(idx_q);
    frac = idx_q - i0;
    val = (1.0 - frac) * u_hist(i0) + frac * u_hist(i0 + 1);
end
end

function m = local_base_metrics(t, r, y, u, Ts, act)
e = r - y;
idx_pre = (t >= 205.0) & (t < 220.0);
m = struct();
m.IAE = sum(abs(e)) * Ts;
m.ITAE = sum(t .* abs(e)) * Ts;
m.u_L2 = sqrt(Ts * sum(u .^ 2));
m.TV_u = sum(abs(diff(u)));
m.sat_pct = 100.0 * mean((u <= act.u_min + 1e-6) | (u >= act.u_max - 1e-6));
m.ess_pre_dist = mean(e(idx_pre));
end

function local_plot_fis_surface(fis, fig_dir)
g = linspace(-1.0, 1.0, 41);
[E, DE] = meshgrid(g, g);
DU = reshape(evalfis(fis, [E(:), DE(:)]), size(E));

fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 820, 620], 'Color', 'w');
surf(E, DE, DU, 'EdgeAlpha', 0.35);
colormap(parula);
colorbar;
xlabel('Error normalizado e_n');
ylabel('Tasa de cambio normalizada \Delta e_n');
zlabel('Incremento normalizado \Delta u_n');
title('Superficie de Control Mamdani Nominal (7x7 = 49 reglas, Ruspini)');
view([-38, 28]);
grid on;
exportgraphics(fig, fullfile(fig_dir, 'fase1_fis_superficie_nominal.png'), 'Resolution', 300);
close(fig);
end

function local_plot_base_closedloop(t, r, z, sim_p, sim_pid, sim_fis, act, fig_dir)
fig = figure('Visible', 'off', 'Theme', 'light', 'Position', [100, 100, 1100, 780], 'Color', 'w');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(t, r, 'k--', 'LineWidth', 1.4, 'DisplayName', 'Referencia r(t)'); hold on;
plot(t, sim_p.y_cm, 'Color', [0.55 0.55 0.55], 'LineWidth', 1.2, 'DisplayName', 'P experimental (Kc=15)');
plot(t, sim_pid.y_cm, 'Color', [0.12 0.45 0.80], 'LineWidth', 1.5, 'DisplayName', 'PID-SIMC base (pre-PSO)');
plot(t, sim_fis.y_cm, 'Color', [0.85 0.30 0.10], 'LineWidth', 1.5, 'DisplayName', 'FIS Mamdani base (pre-PSO)');
ylabel('Nivel [cm]');
title('Verificacion Lazo Cerrado Base (Pre-PSO) sobre Planta No Lineal GUNT RT 010 Identificada');
legend('Location', 'best', 'NumColumns', 2);
grid on;

nexttile;
plot(t, sim_p.u_pct, 'Color', [0.55 0.55 0.55], 'LineWidth', 1.1, 'DisplayName', 'P (Kc=15)'); hold on;
plot(t, sim_pid.u_pct, 'Color', [0.12 0.45 0.80], 'LineWidth', 1.4, 'DisplayName', 'PID base');
plot(t, sim_fis.u_pct, 'Color', [0.85 0.30 0.10], 'LineWidth', 1.4, 'DisplayName', 'FIS base');
yline(act.u_min, 'k:', 'HandleVisibility', 'off');
yline(act.u_max, 'k:', 'HandleVisibility', 'off');
ylabel('Bomba u(t) [%]');
ylim([-5, 105]);
legend('Location', 'best');
grid on;

nexttile;
stairs(t, z, 'Color', [0.10 0.55 0.30], 'LineWidth', 1.5, 'DisplayName', 'Valvula de descarga Z(t)');
ylabel('Valvula Z [%]');
xlabel('Tiempo [s]');
ylim([35, 85]);
legend('Location', 'best');
grid on;

exportgraphics(fig, fullfile(fig_dir, 'fase1_lazo_cerrado_base.png'), 'Resolution', 300);
close(fig);
end
