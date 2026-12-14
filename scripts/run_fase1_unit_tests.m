function run_fase1_unit_tests()
% RUN_FASE1_UNIT_TESTS Suite de 5 pruebas unitarias de verificacion (Fase 1 - OE1).
%   Verifica:
%     1. Equilibrio de planta no lineal y jacobiano analitico vs diferencias finitas.
%     2. PID discreto vs respuesta analitica de Control System Toolbox (feedback(C_d*P_d,1)).
%     3. Saturacion fisica, limite de velocidad y anti-windup del PID discreto.
%     4. FIS Mamdani: 49 reglas, cero en origen, antisimetria impar, particion Ruspini y limites.
%     5. Cargador load_gunt_rt0x0 sobre archivo real .dat (sin inversion Y/U) y CSV DIN 19226.

fprintf('\n====================================================================\n');
fprintf(' EJECUTANDO PRUEBAS UNITARIAS DE FASE 1 (5 SUITES)\n');
fprintf('====================================================================\n');

cfg = proyecto_config();
p = cfg.plant;

%% TEST 1: Equilibrio y Jacobiano Analitico de Planta No Lineal
fprintf('[Test 1/5] Equilibrio y linealizacion analitica RT 010... ');
eps_fd = 1e-6;
for k = 1:numel(cfg.op_points.y_cm)
    y0 = cfg.op_points.y_cm(k);
    z0 = cfg.op_points.z_pct(k);
    u0 = rt010_equilibrium_u(y0, z0, p);
    lin = rt010_linearize(y0, z0, p);

    x0 = [y0 - p.y0_cm; lin.q0];
    dx0 = rt010_nonlinear_ode(x0, u0, z0, p);
    assert(max(abs(dx0)) < 1e-12, ...
        sprintf('Residuo de equilibrio excedido en OP%d: %.3e', k, max(abs(dx0))));

    % Jacobiano por diferencias finitas centrales
    dx_h1 = rt010_nonlinear_ode(x0 + [eps_fd; 0], u0, z0, p);
    dx_h2 = rt010_nonlinear_ode(x0 - [eps_fd; 0], u0, z0, p);
    dx_q1 = rt010_nonlinear_ode(x0 + [0; eps_fd], u0, z0, p);
    dx_q2 = rt010_nonlinear_ode(x0 - [0; eps_fd], u0, z0, p);
    dx_u1 = rt010_nonlinear_ode(x0, u0 + eps_fd, z0, p);
    dx_u2 = rt010_nonlinear_ode(x0, u0 - eps_fd, z0, p);

    A_fd = [(dx_h1 - dx_h2) / (2 * eps_fd), (dx_q1 - dx_q2) / (2 * eps_fd)];
    B_fd = (dx_u1 - dx_u2) / (2 * eps_fd);

    err_A = max(abs(A_fd(:) - lin.A_jac(:)));
    err_B = max(abs(B_fd(:) - lin.B_jac(:)));
    assert(err_A < 1e-6 && err_B < 1e-6, ...
        sprintf('Error de jacobiano en OP%d: err_A=%.3e, err_B=%.3e', k, err_A, err_B));
end
fprintf('PASS\n');

%% TEST 2: PID Discreto vs Control System Toolbox (feedback(C_d * P_d, 1))
fprintf('[Test 2/5] PID discreto vs solucion analitica Control System Toolbox... ');
Ts = cfg.Ts;
P_c = tf(1.8, [22.0, 1.0], 'InputDelay', 0.8);
P_d = c2d(P_c, Ts, 'zoh');

params = struct('Kp', 2.4, 'Ki', 0.18, 'Kd', 1.1, 'Tf', 0.4, 'aw_mode', 'backcalc');
z_tf = tf('z', Ts);
C_d = params.Kp + params.Ki * Ts * (z_tf / (z_tf - 1)) + ...
    params.Kd * (z_tf - 1) / ((params.Tf + Ts) * z_tf - params.Tf);

T_cl = feedback(C_d * P_d, 1);
N_sim = 150;
t_sim = (0 : (N_sim - 1))' * Ts;
r_step = ones(N_sim, 1);
y_ref = lsim(T_cl, r_step, t_sim);

P_ss = ss(absorbDelay(P_d));
[Ad, Bd, Cd, Dd] = ssdata(P_ss);
assert(max(abs(Dd(:))) < 1e-14, 'La planta ZOH debe ser estrictamente propia.');

act_unlim = struct('u_min', -inf, 'u_max', inf, 'rate_limit_per_s', inf);
x_sys = zeros(size(Ad, 1), 1);
pid_st = pid_init_state(0.0);
y_loop = zeros(N_sim, 1);
for k = 1:N_sim
    y_loop(k) = Cd * x_sys;
    [u_k, pid_st] = pid_discrete_step(r_step(k), y_loop(k), pid_st, params, Ts, act_unlim);
    x_sys = Ad * x_sys + Bd * u_k;
end

err_pid = max(abs(y_loop - y_ref));
assert(err_pid < 1e-10, sprintf('Discrepancia PID discreto vs Toolbox: %.3e', err_pid));
fprintf('PASS (max |err| = %.2e)\n', err_pid);

%% TEST 3: Saturacion, Limite de Velocidad y Anti-Windup del PID
fprintf('[Test 3/5] Saturacion, slew-rate y anti-windup del PID discreto... ');
t_aw = (0 : Ts : 120)';
N_aw = numel(t_aw);
r_aw = [35.0 * ones(round(50 / Ts), 1); 8.0 * ones(N_aw - round(50 / Ts), 1)];

[y_back, u_back] = local_sim_pid_closedloop(t_aw, r_aw, p.z_nom, 6.0, p, ...
    struct('Kp', 8.0, 'Ki', 1.2, 'Kd', 2.0, 'Tf', 0.4, 'aw_mode', 'backcalc'), Ts, cfg.actuator);
[y_none, u_none] = local_sim_pid_closedloop(t_aw, r_aw, p.z_nom, 6.0, p, ...
    struct('Kp', 8.0, 'Ki', 1.2, 'Kd', 2.0, 'Tf', 0.4, 'aw_mode', 'none'), Ts, cfg.actuator);

assert(all(u_back >= cfg.actuator.u_min - 1e-12 & u_back <= cfg.actuator.u_max + 1e-12), ...
    'Saturacion violada en PID backcalc.');
assert(max(abs(diff(u_back))) <= cfg.actuator.rate_limit_per_s * Ts + 1e-10, ...
    'Limite de velocidad violado en PID backcalc.');

idx_post = t_aw >= 50.0;
iae_back = sum(abs(r_aw(idx_post) - y_back(idx_post))) * Ts;
iae_none = sum(abs(r_aw(idx_post) - y_none(idx_post))) * Ts;
assert(iae_back < 0.7 * iae_none, ...
    sprintf('Anti-windup no redujo windup como se esperaba (IAE_aw=%.1f vs IAE_none=%.1f).', iae_back, iae_none));
fprintf('PASS (IAE post-saturacion: backcalc=%.1f vs sin_AW=%.1f)\n', iae_back, iae_none);

%% TEST 4: Propiedades Matematicas y Antisimetria del FIS Mamdani
fprintf('[Test 4/5] Propiedades FIS Mamdani (49 reglas, Ruspini, antisimetria)... ');
fis = build_mamdani_fis();
assert(numel(fis.Rules) == 49, 'El FIS debe tener exactamente 49 reglas.');
u_zero = evalfis(fis, [0.0, 0.0]);
assert(abs(u_zero) < 1e-12, sprintf('Salida en (0,0) no nula: %.3e', u_zero));

% Antisimetria impar en rejilla 5x5
pts = [-0.9, -0.45, 0.0, 0.45, 0.9];
max_asym = 0.0;
for a = pts
    for b = pts
        v1 = evalfis(fis, [a, b]);
        v2 = evalfis(fis, [-a, -b]);
        max_asym = max(max_asym, abs(v1 + v2));
    end
end
assert(max_asym < 1e-10, sprintf('Violacion de antisimetria impar: %.3e', max_asym));

% Particion de unidad Ruspini en [-1, 1]
x_grid = linspace(-1.0, 1.0, 201)';
sum_mu = zeros(size(x_grid));
for m = 1:7
    sum_mu = sum_mu + evalmf(fis.Inputs(1).MembershipFunctions(m), x_grid);
end
max_ruspini = max(abs(sum_mu - 1.0));
assert(max_ruspini < 1e-12, sprintf('Particion de unidad Ruspini violada: %.3e', max_ruspini));

% Verificacion de limites en fis_incremental_step
fis_st = fis_init_state(50.0);
fis_p = struct('Ge', 0.25, 'Gde', 0.5, 'Gu', 30.0, 'Tf', 0.4);
u_prev = 50.0;
for step_i = 1:20
    [u_f, fis_st] = fis_incremental_step(28.0, 4.0, fis_st, fis, fis_p, Ts, cfg.actuator);
    assert(u_f >= cfg.actuator.u_min - 1e-12 && u_f <= cfg.actuator.u_max + 1e-12, ...
        'Saturacion violada en fis_incremental_step.');
    assert(abs(u_f - u_prev) <= cfg.actuator.rate_limit_per_s * Ts + 1e-10, ...
        'Limite de velocidad violado en fis_incremental_step.');
    u_prev = u_f;
end
fprintf('PASS\n');

%% TEST 5: Cargador Robusto load_gunt_rt0x0 (Real 25-08-2026 + DIN 19226 CSV)
fprintf('[Test 5/5] Cargador load_gunt_rt0x0 (.dat real y DIN 19226 europeo)... ');
val_path = fullfile(cfg.paths.sebastian_raw, cfg.datasets.validation.relpath);
d_real = load_gunt_rt0x0(val_path, Ts);
assert(numel(d_real.t) == 1703, sprintf('Cantidad inesperada de filas: %d', numel(d_real.t)));
assert(abs(d_real.Ts - 0.20) < 1e-9, 'Ts de datos reales debe ser 0.20 s.');
mask_p = (d_real.u_pct > 1.0) & (d_real.u_pct < 99.0) & (abs(d_real.r_cm - d_real.y_cm) > 0.5);
kc_est = median(d_real.u_pct(mask_p) ./ (d_real.r_cm(mask_p) - d_real.y_cm(mask_p)));
assert(abs(kc_est - 15.0) < 0.2, sprintf('Mapeo Y/U incorrecto: Kc estimado = %.3f', kc_est));

% Prueba con archivo temporal DIN 19226 (punto y coma + coma decimal + ; final)
tmp_csv = [tempname, '.csv'];
cleanup_tmp = onCleanup(@() local_delete_if_exists(tmp_csv));
fid = fopen(tmp_csv, 'w', 'n', 'UTF-8');
fprintf(fid, 'Zeit;w;x;y;z;\n');
t_exp = [0.0; 0.2; 0.4; 0.6];
r_exp = [5.0; 5.0; 9.0; 9.0];
y_exp = [0.35; 0.39; 1.25; 2.40];
u_exp = [0.0; 45.5; 77.5; 66.0];
z_exp = [50.0; 50.0; 50.0; 60.0];
for row = 1:numel(t_exp)
    ln = sprintf('%.2f;%.2f;%.2f;%.2f;%.2f;', t_exp(row), r_exp(row), y_exp(row), u_exp(row), z_exp(row));
    ln = strrep(ln, '.', ',');
    fprintf(fid, '%s\n', ln);
end
fclose(fid);

d_din = load_gunt_rt0x0(tmp_csv, Ts);
err_din = max([ ...
    max(abs(d_din.t - t_exp)), ...
    max(abs(d_din.r_cm - r_exp)), ...
    max(abs(d_din.y_cm - y_exp)), ...
    max(abs(d_din.u_pct - u_exp)), ...
    max(abs(d_din.z_pct - z_exp)) ...
]);
assert(err_din < 1e-12, sprintf('Error en parseo DIN 19226: %.3e', err_din));
fprintf('PASS\n');

fprintf('\n>>> ALL 5 UNIT TEST SUITES PASSED <<<\n\n');
end

function [y_vec, u_vec] = local_sim_pid_closedloop(t, r, z, y_init, p, pid_p, Ts, act)
N = numel(t);
y_vec = zeros(N, 1);
u_vec = zeros(N, 1);
h_cur = max(y_init - p.y0_cm, 0.0);
u0 = rt010_equilibrium_u(y_init, z, p);
q_cur = p.k_in * (max(u0 - p.u_dead, 0.0) ^ p.gamma_u);
pid_st = pid_init_state(u0);
d_steps = round(p.tau_delay / Ts);

for k = 1:N
    y_vec(k) = h_cur + p.y0_cm;
    [u_vec(k), pid_st] = pid_discrete_step(r(k), y_vec(k), pid_st, pid_p, Ts, act);
    if k < N
        idx_d = max(1, k - d_steps);
        u_del = u_vec(idx_d);
        % Subpaso RK4 simple para verificar anti-windup
        for s = 1:2
            dt_s = Ts / 2;
            k1 = rt010_nonlinear_ode([h_cur; q_cur], u_del, z, p);
            k2 = rt010_nonlinear_ode([h_cur; q_cur] + 0.5 * dt_s * k1, u_del, z, p);
            k3 = rt010_nonlinear_ode([h_cur; q_cur] + 0.5 * dt_s * k2, u_del, z, p);
            k4 = rt010_nonlinear_ode([h_cur; q_cur] + dt_s * k3, u_del, z, p);
            xn = [h_cur; q_cur] + (dt_s / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
            h_cur = max(min(xn(1), p.H_max_cm), 0.0);
            q_cur = max(xn(2), 0.0);
        end
    end
end
end

function local_delete_if_exists(fpath)
if isfile(fpath)
    delete(fpath);
end
end
