function [u, state] = fis_incremental_step(r, y, state, fis, params, Ts, act)
% FIS_INCREMENTAL_STEP Paso del controlador difuso Mamdani incremental (PI-difuso).
%   [u, state] = fis_incremental_step(r, y, state, fis, params, Ts, act)
%
%   Aplica el mismo filtro derivativo Tf, limite de velocidad y saturacion que
%   el PID discreto para garantizar equidad experimental (Sec. 3.6).
%   Parametros en params: Ge, Gde, Gu, Tf.

e = r - y;
Tf = params.Tf;

if Tf > 0.0
    de_f = (Tf / (Tf + Ts)) * state.de_prev + (1.0 / (Tf + Ts)) * (e - state.e_prev);
else
    de_f = (e - state.e_prev) / Ts;
end

% Normalizacion y recorte estricto al universo [-1, 1]
e_n  = min(max(params.Ge  * e,    -1.0), 1.0);
de_n = min(max(params.Gde * de_f, -1.0), 1.0);

du_n = evalfis(fis, [e_n, de_n]);
v = state.u_prev + params.Gu * du_n * Ts;

% Identico limite de velocidad (slew-rate) y saturacion que el PID discreto
if isfield(act, 'rate_limit_per_s') && isfinite(act.rate_limit_per_s)
    du_max = act.rate_limit_per_s * Ts;
    v_r = min(max(v, state.u_prev - du_max), state.u_prev + du_max);
else
    v_r = v;
end

u = min(max(v_r, act.u_min), act.u_max);

% Al actualizar u_prev = u, el acumulador incorpora anti-windup exacto
state.e_prev = e;
state.de_prev = de_f;
state.u_prev = u;
end
