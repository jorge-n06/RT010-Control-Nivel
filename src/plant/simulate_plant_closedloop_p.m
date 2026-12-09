function sim_out = simulate_plant_closedloop_p(t, r_cm, z_pct, Kc, y_init_cm, p)
% SIMULATE_PLANT_CLOSEDLOOP_P Simulador RK4 en lazo cerrado con controlador P puro.
%   sim_out = simulate_plant_closedloop_p(t, r_cm, z_pct, Kc, y_init_cm, p)
%
%   Replica exactamente la configuracion experimental de Sebastian Aldana en GUNT RT 010:
%       u[k] = min(max(Kc * (r[k] - y[k]), 0), 100)

t = t(:);
r_cm = r_cm(:);
if isscalar(z_pct)
    z_pct = z_pct * ones(size(t));
else
    z_pct = z_pct(:);
end

N = numel(t);
dt = t(2) - t(1);
d_samples = p.tau_delay / dt;

h = zeros(N, 1);
q = zeros(N, 1);
y = zeros(N, 1);
u = zeros(N, 1);

h_cur = max(min(y_init_cm - p.y0_cm, p.H_max_cm), 0.0);
h(1) = h_cur;
y(1) = h_cur + p.y0_cm;
u(1) = min(max(Kc * (r_cm(1) - y(1)), 0.0), 100.0);
if h_cur > 0.2
    q_cur = p.k_in * (max(u(1) - p.u_dead, 0.0) ^ p.gamma_u);
else
    q_cur = 0.0;
end
q(1) = q_cur;

H_max = p.H_max_cm;
y0 = p.y0_cm;
k_in = p.k_in;
u_dead = p.u_dead;
gam = p.gamma_u;
c0 = p.c0;
c1 = p.c1;
c2 = p.c2;
hp = p.h_pipe_cm;
tp = p.tau_pump;
use_tp = (tp > 1e-4);

for k = 1:(N - 1)
    uk_ctrl = min(max(Kc * (r_cm(k) - (h_cur + y0)), 0.0), 100.0);
    u(k) = uk_ctrl;

    % Interpolacion lineal continua sobre historial u(1..k) con retardo tau_delay
    uk = local_u_del(u, k, k, d_samples);
    um = local_u_del(u, k, k + 0.5, d_samples);
    un = local_u_del(u, k, k + 1.0, d_samples);

    zk = z_pct(k);
    zn_next = z_pct(k + 1);
    zm = 0.5 * (zk + zn_next);

    % Paso RK4 en linea para maxima velocidad en ajuste gray-box
    [dh1, dq1] = local_ode(h_cur, q_cur, uk, zk);
    [dh2, dq2] = local_ode(h_cur + 0.5 * dt * dh1, q_cur + 0.5 * dt * dq1, um, zm);
    [dh3, dq3] = local_ode(h_cur + 0.5 * dt * dh2, q_cur + 0.5 * dt * dq2, um, zm);
    [dh4, dq4] = local_ode(h_cur + dt * dh3, q_cur + dt * dq3, un, zn_next);

    h_cur = max(min(h_cur + (dt / 6.0) * (dh1 + 2.0 * dh2 + 2.0 * dh3 + dh4), H_max), 0.0);
    if use_tp
        q_cur = max(q_cur + (dt / 6.0) * (dq1 + 2.0 * dq2 + 2.0 * dq3 + dq4), 0.0);
    else
        q_cur = k_in * (max(un - u_dead, 0.0) ^ gam);
    end

    h(k + 1) = h_cur;
    q(k + 1) = q_cur;
    y(k + 1) = h_cur + y0;
end
u(N) = min(max(Kc * (r_cm(N) - y(N)), 0.0), 100.0);

sim_out = struct();
sim_out.t = t;
sim_out.h_cm = h;
sim_out.y_cm = y;
sim_out.q_in = q;
sim_out.u_pct = u;
sim_out.z_pct = z_pct;
sim_out.r_cm = r_cm;

    function [dh, dq] = local_ode(hc, qc, u_del, zc)
        hc = max(min(hc, H_max), 0.0);
        u_eff = max(u_del - u_dead, 0.0) ^ gam;
        q_tgt = k_in * u_eff;
        if use_tp
            dq = (q_tgt - qc) / tp;
            q_use = qc;
        else
            dq = 0.0;
            q_use = q_tgt;
        end
        z_norm = max(min(zc, 100.0), 0.0) * 0.01;
        cz = max(c0 + c1 * z_norm + c2 * (z_norm * z_norm), 0.0);
        qout = cz * sqrt(max(hc + hp, 0.0)) * tanh(hc / 0.15);
        dh = q_use - qout;
        if (hc <= 0.0 && dh < 0.0) || (hc >= H_max && dh > 0.0)
            dh = 0.0;
        end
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
