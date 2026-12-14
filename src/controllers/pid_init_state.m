function state = pid_init_state(u0)
% PID_INIT_STATE Inicializa el estado interno del controlador PID discreto.
%   state = pid_init_state(u0)

if nargin < 1 || isempty(u0)
    u0 = 0.0;
end

state = struct();
state.I = u0;
state.e_prev = 0.0;
state.D_prev = 0.0;
state.u_prev = u0;
end
