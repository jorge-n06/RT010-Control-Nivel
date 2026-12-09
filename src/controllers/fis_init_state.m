function state = fis_init_state(u0)
% FIS_INIT_STATE Inicializa el estado interno del controlador difuso incremental.
%   state = fis_init_state(u0)

if nargin < 1 || isempty(u0)
    u0 = 0.0;
end

state = struct();
state.e_prev = 0.0;
state.de_prev = 0.0;
state.u_prev = u0;
end
