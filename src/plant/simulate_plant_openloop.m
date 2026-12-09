function sim_out = simulate_plant_openloop(t, u_pct, z_pct, y_init_cm, p, noise_std_cm, seed)
% SIMULATE_PLANT_OPENLOOP Integrador RK4 paso fijo en lazo abierto para GUNT RT 010.
%   sim_out = simulate_plant_openloop(t, u_pct, z_pct, y_init_cm, p, noise_std_cm, seed)

if nargin < 6 || isempty(noise_std_cm)
    noise_std_cm = 0.0;
end
if nargin < 7
    seed = [];
end

t = t(:);
u_pct = u_pct(:);
if isscalar(z_pct)
    z_pct = z_pct * ones(size(t));
else
    z_pct = z_pct(:);
end

N = numel(t);
dt = median(diff(t));
d_samples = p.tau_delay / dt;

h = zeros(N, 1);
q = zeros(N, 1);
h(1) = max(min(y_init_cm - p.y0_cm, p.H_max_cm), 0.0);
if h(1) > 1e-4
    q(1) = p.k_in * (max(u_pct(1) - p.u_dead, 0.0) ^ p.gamma_u);
else
    q(1) = 0.0;
end

for k = 1:(N - 1)
    xk = [h(k); q(k)];
    uk = local_interp_delayed(u_pct, k, d_samples);
    um = local_interp_delayed(u_pct, k + 0.5, d_samples);
    un = local_interp_delayed(u_pct, k + 1.0, d_samples);

    zk = z_pct(k);
    zm = 0.5 * (z_pct(k) + z_pct(k + 1));
    zn = z_pct(k + 1);

    k1 = rt010_nonlinear_ode(xk, uk, zk, p);
    k2 = rt010_nonlinear_ode(xk + 0.5 * dt * k1, um, zm, p);
    k3 = rt010_nonlinear_ode(xk + 0.5 * dt * k2, um, zm, p);
    k4 = rt010_nonlinear_ode(xk + dt * k3, un, zn, p);

    x_next = xk + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    h(k + 1) = max(min(x_next(1), p.H_max_cm), 0.0);
    if p.tau_pump > 1e-4
        q(k + 1) = max(x_next(2), 0.0);
    else
        q(k + 1) = p.k_in * (max(un - p.u_dead, 0.0) ^ p.gamma_u);
    end
end

y_clean = h + p.y0_cm;
if noise_std_cm > 0
    if ~isempty(seed)
        prev_rng = rng;
        rng(seed, 'twister');
        noise = noise_std_cm * randn(N, 1);
        rng(prev_rng);
    else
        noise = noise_std_cm * randn(N, 1);
    end
    y_meas = y_clean + noise;
else
    y_meas = y_clean;
end

sim_out = struct();
sim_out.t = t;
sim_out.h_cm = h;
sim_out.y_clean_cm = y_clean;
sim_out.y_cm = y_meas;
sim_out.q_in = q;
sim_out.u_pct = u_pct;
sim_out.z_pct = z_pct;
end

function val = local_interp_delayed(vec, idx_float, d_samples)
idx_q = idx_float - d_samples;
n_max = numel(vec);
if idx_q <= 1.0
    val = vec(1);
elseif idx_q >= n_max
    val = vec(n_max);
else
    i0 = floor(idx_q);
    frac = idx_q - i0;
    val = (1.0 - frac) * vec(i0) + frac * vec(i0 + 1);
end
end
