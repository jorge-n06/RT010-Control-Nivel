function [u, state] = pid_discrete_step(r, y, state, params, Ts, act)
% PID_DISCRETE_STEP Ejecuta un paso del controlador PID paralelo discreto (Ec. 2.3).
%   [u, state] = pid_discrete_step(r, y, state, params, Ts, act)
%
%   Incluye:
%     (i)   Filtro de primer orden en derivada con constante Tf
%     (ii)  Limite de velocidad de actuacion (slew-rate limiter)
%     (iii) Saturacion fisica u in [u_min, u_max]
%     (iv)  Anti-windup por back-calculation (por defecto) o clamping condicional
%
%   Parametros en params: Kp, Ki, Kd, Tf, (opcional) Kaw, aw_mode ('backcalc'|'clamping'|'none')

e = r - y;
Kp = params.Kp;
Ki = params.Ki;
Kd = params.Kd;
Tf = params.Tf;

P = Kp * e;

if Tf > 0.0
    D = (Tf / (Tf + Ts)) * state.D_prev + (Kd / (Tf + Ts)) * (e - state.e_prev);
else
    D = (Kd / Ts) * (e - state.e_prev);
end

I_cand = state.I + Ki * Ts * e;
v = P + I_cand + D;

% Limite de velocidad (slew-rate)
if isfield(act, 'rate_limit_per_s') && isfinite(act.rate_limit_per_s)
    du_max = act.rate_limit_per_s * Ts;
    v_r = min(max(v, state.u_prev - du_max), state.u_prev + du_max);
else
    v_r = v;
end

% Saturacion absoluta del actuador
u = min(max(v_r, act.u_min), act.u_max);

% Estrategia de anti-windup
if isfield(params, 'aw_mode') && ~isempty(params.aw_mode)
    aw_mode = lower(params.aw_mode);
else
    aw_mode = 'backcalc';
end

switch aw_mode
    case 'backcalc'
        if isfield(params, 'Kaw') && ~isempty(params.Kaw)
            Kaw = params.Kaw;
        elseif Ki > 0.0
            Kaw = Ki / max(Kp, 1e-6);
        else
            Kaw = 0.0;
        end
        I = I_cand + Kaw * Ts * (u - v);
    case 'clamping'
        sat_high = (v > u + 1e-12) && (e > 0.0);
        sat_low  = (v < u - 1e-12) && (e < 0.0);
        if sat_high || sat_low
            I = state.I;
        else
            I = I_cand;
        end
    case 'none'
        I = I_cand;
    otherwise
        error('pid_discrete_step:InvalidAWMode', 'Modo anti-windup no reconocido: %s', aw_mode);
end

state.I = I;
state.e_prev = e;
state.D_prev = D;
state.u_prev = u;
end
