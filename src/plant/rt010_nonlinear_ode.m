function dx = rt010_nonlinear_ode(x, u_del_pct, z_pct, p)
% RT010_NONLINEAR_ODE Ecuaciones diferenciales de la planta no lineal GUNT RT 010.
%   dx = rt010_nonlinear_ode(x, u_del_pct, z_pct, p)
%
%   Estados x = [h_cm; q_in]:
%       h_cm - Altura efectiva de liquido sobre cero del tanque [cm]
%       q_in - Caudal efectivo de entrada en tasa de nivel [cm/s]
%
%   Parametros en p:
%       H_max_cm, k_in, u_dead, gamma_u, c0, c1, c2, h_pipe_cm, tau_pump

h_cm = max(min(x(1), p.H_max_cm), 0.0);
q_in = x(2);

% Dinamica de entrada con zona muerta y no linealidad de bomba
u_eff = max(u_del_pct - p.u_dead, 0.0) ^ p.gamma_u;
q_target = p.k_in * u_eff;
if p.tau_pump > 1e-4
    dq_in = (q_target - q_in) / p.tau_pump;
else
    dq_in = 0.0;
    q_in = q_target;
end

% Descarga tipo Torricelli a traves de valvula proporcional inferior Z
zn = max(min(z_pct, 100.0), 0.0) / 100.0;
c_z = max(p.c0 + p.c1 * zn + p.c2 * (zn * zn), 0.0);
drain_factor = tanh(h_cm / 0.15);
q_out = c_z * sqrt(max(h_cm + p.h_pipe_cm, 0.0)) * drain_factor;

dh = q_in - q_out;
if (h_cm <= 0.0 && dh < 0.0) || (h_cm >= p.H_max_cm && dh > 0.0)
    dh = 0.0;
end

dx = [dh; dq_in];
end
