function [J, metrics, sim] = evaluate_cost_nominal(ctrl_type, theta, pcfg, use_toolbox_fis)
% EVALUATE_COST_NOMINAL Evalua la funcion de costo multiobjetivo J (Eq. 2.5).
%   [J, metrics, sim] = evaluate_cost_nominal(ctrl_type, theta, pcfg)
%   [J, metrics, sim] = evaluate_cost_nominal(ctrl_type, theta, pcfg, use_toolbox_fis)
%
%   Aplica exactamente la misma planta no lineal GUNT RT 010, escenario nominal,
%   restricciones del actuador, banda de establecimiento y penalizaciones para
%   PID-PSO y FIS Mamdani-PSO.

if nargin < 4 || isempty(use_toolbox_fis)
    use_toolbox_fis = false;
end

ctrl_type = upper(char(ctrl_type));
Ts = pcfg.Ts;
p = pcfg.plant;
act = pcfg.actuator;
nom = pcfg.nominal;
cost = pcfg.cost;

t = (0.0 : Ts : nom.t_total)';
N = numel(t);
idx_step = find(t >= nom.t_pre - 1e-12, 1, 'first');

r_cm = nom.y_init * ones(N, 1);
r_cm(idx_step:end) = nom.r_final;
z_nom = nom.z_nom;

% Condicion inicial exacta en estado estacionario
u0 = rt010_equilibrium_u(nom.y_init, z_nom, p);
h_cur = max(nom.y_init - p.y0_cm, 0.0);
q_cur = p.k_in * (max(u0 - p.u_dead, 0.0) ^ p.gamma_u);

% Configurar controlador segun tipo
is_pid = strcmp(ctrl_type, 'PID');
if is_pid
    pid_p = struct('Kp', theta(1), 'Ki', theta(2), 'Kd', theta(3), 'Tf', theta(4), 'aw_mode', 'backcalc');
    I_st = u0;
    e_prev = 0.0;
    D_prev = 0.0;
    u_prev = u0;
    Kp = pid_p.Kp; Ki = pid_p.Ki; Kd = pid_p.Kd; Tf = pid_p.Tf;
    Kaw = Ki / max(Kp, 1e-6);
elseif strcmp(ctrl_type, 'FIS')
    [fparams, bp] = decode_fis_vector(theta);
    if use_toolbox_fis
        fis_obj = build_mamdani_fis(bp);
        fis_st = fis_init_state(u0);
    else
        fis_cache = fast_mamdani_prep(bp);
        e_prev = 0.0;
        de_prev = 0.0;
        u_prev = u0;
        Ge = fparams.Ge; Gde = fparams.Gde; Gu = fparams.Gu; Tf = fparams.Tf;
    end
else
    error('evaluate_cost_nominal:BadType', 'Tipo no soportado: %s', ctrl_type);
end

y_vec = zeros(N, 1);
u_vec = zeros(N, 1);

d_samples = p.tau_delay / Ts;
H_max = p.H_max_cm;
y0_off = p.y0_cm;
k_in = p.k_in;
u_dead = p.u_dead;
gam = p.gamma_u;
zn = max(min(z_nom, 100.0), 0.0) * 0.01;
cz = max(p.c0 + p.c1 * zn + p.c2 * (zn * zn), 0.0);
hp = p.h_pipe_cm;
tp = p.tau_pump;
use_tp = (tp > 1e-4);

du_max = act.rate_limit_per_s * Ts;
u_min = act.u_min;
u_max = act.u_max;

for k = 1:N
    yk = h_cur + y0_off;
    y_vec(k) = yk;

    if is_pid
        e = r_cm(k) - yk;
        P_term = Kp * e;
        D_term = (Tf / (Tf + Ts)) * D_prev + (Kd / (Tf + Ts)) * (e - e_prev);
        I_cand = I_st + Ki * Ts * e;
        v = P_term + I_cand + D_term;
        v_r = min(max(v, u_prev - du_max), u_prev + du_max);
        uk = min(max(v_r, u_min), u_max);
        I_st = I_cand + Kaw * Ts * (uk - v);
        e_prev = e;
        D_prev = D_term;
        u_prev = uk;
    elseif use_toolbox_fis
        [uk, fis_st] = fis_incremental_step(r_cm(k), yk, fis_st, fis_obj, fparams, Ts, act);
    else
        e = r_cm(k) - yk;
        de_f = (Tf / (Tf + Ts)) * de_prev + (1.0 / (Tf + Ts)) * (e - e_prev);
        du_n = local_fast_mamdani_inline(Ge * e, Gde * de_f, fis_cache);
        v = u_prev + Gu * du_n * Ts;
        v_r = min(max(v, u_prev - du_max), u_prev + du_max);
        uk = min(max(v_r, u_min), u_max);
        e_prev = e;
        de_prev = de_f;
        u_prev = uk;
    end
    u_vec(k) = uk;

    if k < N
        u_d1 = local_u_del(u_vec, k, k, d_samples);
        u_dm = local_u_del(u_vec, k, k + 0.5, d_samples);
        u_d2 = local_u_del(u_vec, k, k + 1.0, d_samples);

        [dh1, dq1] = local_ode_fast(h_cur, q_cur, u_d1, H_max, k_in, u_dead, gam, cz, hp, tp, use_tp);
        [dh2, dq2] = local_ode_fast(h_cur + 0.5 * Ts * dh1, q_cur + 0.5 * Ts * dq1, u_dm, H_max, k_in, u_dead, gam, cz, hp, tp, use_tp);
        [dh3, dq3] = local_ode_fast(h_cur + 0.5 * Ts * dh2, q_cur + 0.5 * Ts * dq2, u_dm, H_max, k_in, u_dead, gam, cz, hp, tp, use_tp);
        [dh4, dq4] = local_ode_fast(h_cur + Ts * dh3, q_cur + Ts * dq3, u_d2, H_max, k_in, u_dead, gam, cz, hp, tp, use_tp);

        h_cur = max(min(h_cur + (Ts / 6.0) * (dh1 + 2.0 * dh2 + 2.0 * dh3 + dh4), H_max), 0.0);
        if use_tp
            q_cur = max(q_cur + (Ts / 6.0) * (dq1 + 2.0 * dq2 + 2.0 * dq3 + dq4), 0.0);
        else
            q_cur = k_in * (max(u_d2 - u_dead, 0.0) ^ gam);
        end
    end
end

%% Metricas post-escalon (t >= t_pre)
t_rel = t(idx_step:end) - t(idx_step);
y_post = y_vec(idx_step:end);
r_post = r_cm(idx_step:end);
u_post = u_vec(idx_step:end);
e_post = r_post - y_post;

dr = nom.r_final - nom.y_init;
IAE = sum(abs(e_post)) * Ts;
ITAE = sum(t_rel .* abs(e_post)) * Ts;
u_L2_sq = Ts * sum(u_post .^ 2);
u_L2 = sqrt(u_L2_sq);
TV_u = sum(abs(diff(u_post)));
sat_pct = 100.0 * mean((u_post <= u_min + 1e-6) | (u_post >= u_max - 1e-6));
ess = nom.r_final - mean(y_post((end - 14):end));
Mp = max(0.0, (max(y_post) - nom.r_final) / dr) * 100.0;

% Tiempo de subida tr (10% - 90%)
y10 = nom.y_init + 0.10 * dr;
y90 = nom.y_init + 0.90 * dr;
t10 = local_first_crossing(t_rel, y_post, y10);
t90 = local_first_crossing(t_rel, y_post, y90);
tr = t90 - t10;

% Tiempo de establecimiento ts (+/- 2%)
tol = cost.settling_band * dr;
out_idx = find(abs(y_post - nom.r_final) > tol);
if isempty(out_idx)
    ts = 0.0;
    settled = true;
elseif out_idx(end) == numel(y_post)
    ts = t_rel(end);
    settled = false;
else
    ts = t_rel(out_idx(end) + 1);
    settled = true;
end

%% Funcion de costo escalarizada + penalizaciones (identica para PID y FIS)
J_base = cost.w_itae * (ITAE / cost.itae_ref) + ...
         cost.w_s    * (ts / cost.ts_ref) + ...
         cost.w_o    * (Mp / cost.mp_ref) + ...
         cost.w_u    * (u_L2_sq / cost.u_l2_sq_ref);

J_pen = 0.0;
if ~settled
    J_pen = J_pen + cost.J_pen_base + 500.0 * abs(e_post(end));
end
if Mp > cost.mp_limit_pct
    d_mp = Mp - cost.mp_limit_pct;
    J_pen = J_pen + 50.0 * (d_mp ^ 2) + 10.0 * d_mp;
end
if abs(ess) > cost.ess_limit_cm
    J_pen = J_pen + 200.0 * (abs(ess) - cost.ess_limit_cm);
end
if sat_pct > cost.sat_limit_pct
    J_pen = J_pen + 20.0 * (sat_pct - cost.sat_limit_pct);
end
if any(~isfinite(y_post))
    J_pen = J_pen + 1e6;
end

J = J_base + J_pen;

metrics = struct('J', J, 'J_base', J_base, 'J_pen', J_pen, ...
    'tr', tr, 'ts', ts, 'settled', settled, 'Mp', Mp, 'ess', ess, ...
    'IAE', IAE, 'ITAE', ITAE, 'u_L2', u_L2, 'TV_u', TV_u, 'sat_pct', sat_pct);

if nargout >= 3
    sim = struct('t', t, 'r_cm', r_cm, 'y_cm', y_vec, 'u_pct', u_vec, 'idx_step', idx_step);
end
end

function [dh, dq] = local_ode_fast(hc, qc, u_del, H_max, k_in, u_dead, gam, cz, hp, tp, use_tp)
if hc < 0.0, hc = 0.0; elseif hc > H_max, hc = H_max; end
ud = u_del - u_dead;
if ud > 0.0
    q_tgt = k_in * (ud ^ gam);
else
    q_tgt = 0.0;
end
if use_tp
    dq = (q_tgt - qc) / tp;
    q_use = qc;
else
    dq = 0.0;
    q_use = q_tgt;
end
qout = cz * sqrt(hc + hp) * tanh(hc / 0.15);
dh = q_use - qout;
if (hc <= 0.0 && dh < 0.0) || (hc >= H_max && dh > 0.0)
    dh = 0.0;
end
end

function du_n = local_fast_mamdani_inline(e_n, de_n, cache)
if e_n < -1.0, e_n = -1.0; elseif e_n > 1.0, e_n = 1.0; end
if de_n < -1.0, de_n = -1.0; elseif de_n > 1.0, de_n = 1.0; end

mu_e = local_ruspini7(e_n, cache.bp_e);
mu_de = local_ruspini7(de_n, cache.bp_de);

w_out = [0.0; 0.0; 0.0; 0.0; 0.0; 0.0; 0.0];
rule_out = cache.rule_out;
for r = 1:7
    me = mu_e(r);
    if me > 0.0
        for c = 1:7
            md = mu_de(c);
            if md > 0.0
                if md < me, wr = md; else, wr = me; end
                ok = rule_out(r, c);
                if wr > w_out(ok), w_out(ok) = wr; end
            end
        end
    end
end

mu_agg = zeros(1, 101);
M_out = cache.M_out;
for k = 1:7
    wk = w_out(k);
    if wk > 0.0
        mu_agg = max(mu_agg, min(wk, M_out(k, :)));
    end
end

den = sum(mu_agg);
if den > 1e-12
    du_n = (cache.u_grid * mu_agg') / den;
else
    du_n = 0.0;
end
end

function mu = local_ruspini7(x, bp)
p1 = bp(1); p2 = bp(2); p3 = bp(3);
mu = [0.0; 0.0; 0.0; 0.0; 0.0; 0.0; 0.0];

if x <= -p3
    mu(1) = 1.0;
elseif x < -p2
    mu(1) = (-p2 - x) / (p3 - p2);
end
if x > -p3 && x < -p1
    if x <= -p2
        mu(2) = (x + p3) / (p3 - p2);
    else
        mu(2) = (-p1 - x) / (p2 - p1);
    end
end
if x > -p2 && x < 0.0
    if x <= -p1
        mu(3) = (x + p2) / (p2 - p1);
    else
        mu(3) = -x / p1;
    end
end
if x > -p1 && x < p1
    if x <= 0.0
        mu(4) = (x + p1) / p1;
    else
        mu(4) = (p1 - x) / p1;
    end
end
if x > 0.0 && x < p2
    if x <= p1
        mu(5) = x / p1;
    else
        mu(5) = (p2 - x) / (p2 - p1);
    end
end
if x > p1 && x < p3
    if x <= p2
        mu(6) = (x - p1) / (p2 - p1);
    else
        mu(6) = (p3 - x) / (p3 - p2);
    end
end
if x >= p3
    mu(7) = 1.0;
elseif x > p2
    mu(7) = (x - p2) / (p3 - p2);
end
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

function t_cross = local_first_crossing(t, y, y_target)
idx = find(y >= y_target, 1, 'first');
if isempty(idx)
    t_cross = NaN;
elseif idx == 1
    t_cross = t(1);
else
    dy = y(idx) - y(idx - 1);
    if abs(dy) > 1e-12
        frac = (y_target - y(idx - 1)) / dy;
    else
        frac = 0.0;
    end
    t_cross = t(idx - 1) + frac * (t(idx) - t(idx - 1));
end
end
