function lin = rt010_linearize(y0_cm, z0_pct, p)
% RT010_LINEARIZE Linealizacion analitica exacta alrededor de (y0_cm, z0_pct).
%   lin = rt010_linearize(y0_cm, z0_pct, p)
%
%   Calcula matrices jacobianas (A_jac, B_jac) de x = [h_cm; q_in],
%   ganancia estatica local K [cm/%], constante de tiempo dominante Tp [s],
%   ganancia de perturbacion Kz [cm/%] y funciones de transferencia locales.

h0 = max(y0_cm - p.y0_cm, 1e-6);
u0 = rt010_equilibrium_u(y0_cm, z0_pct, p);
q0 = p.k_in * (max(u0 - p.u_dead, 0.0) ^ p.gamma_u);

zn = max(min(z0_pct, 100.0), 0.0) / 100.0;
c_z = max(p.c0 + p.c1 * zn + p.c2 * (zn * zn), 0.0);

w_smooth = 0.15;
s_root = sqrt(max(h0 + p.h_pipe_cm, 1e-9));
th = tanh(h0 / w_smooth);
sech2 = 1.0 - th * th;

% Derivada exacta dq_out / dh en el punto de operacion
dqout_dh = c_z * (th / (2.0 * s_root) + s_root * (sech2 / w_smooth));

a11 = -dqout_dh;
Tp = 1.0 / max(-a11, 1e-9);

% Derivada exacta dq_target / du
du_active = max(u0 - p.u_dead, 1e-9);
b_u = p.k_in * p.gamma_u * (du_active ^ (p.gamma_u - 1.0));

if p.tau_pump > 1e-4
    A_jac = [a11, 1.0; 0.0, -1.0 / p.tau_pump];
    B_jac = [0.0; b_u / p.tau_pump];
    P_lin = tf(b_u, conv([Tp, 1.0], [p.tau_pump, 1.0]), 'InputDelay', p.tau_delay);
else
    A_jac = [a11, 1.0; 0.0, 0.0];
    B_jac = [b_u; 0.0];
    P_lin = tf(b_u * Tp, [Tp, 1.0], 'InputDelay', p.tau_delay);
end

K = Tp * b_u; % Ganancia estatica local [cm/%]
tau_eff = p.tau_delay + p.tau_pump;
P_foptd = tf(K, [Tp, 1.0], 'InputDelay', tau_eff);

% Ganancia local frente a perturbacion en valvula Z [cm/%]
dc_dz = (p.c1 + 2.0 * p.c2 * zn) / 100.0;
dqout_dz = dc_dz * s_root * th;
Kz = -Tp * dqout_dz;

lin = struct();
lin.y0_cm = y0_cm;
lin.h0_cm = h0;
lin.z0_pct = z0_pct;
lin.u0_pct = u0;
lin.q0 = q0;
lin.A_jac = A_jac;
lin.B_jac = B_jac;
lin.K = K;
lin.Tp = Tp;
lin.tau_pump = p.tau_pump;
lin.tau_delay = p.tau_delay;
lin.tau_eff = tau_eff;
lin.Kz = Kz;
lin.P_lin = P_lin;
lin.P_foptd = P_foptd;
end
