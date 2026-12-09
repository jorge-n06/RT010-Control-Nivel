function u0_pct = rt010_equilibrium_u(y_cm, z_pct, plant)
% RT010_EQUILIBRIUM_U Calcula el comando de bomba u0 [%] en estado estacionario.
%   u0_pct = rt010_equilibrium_u(y_cm, z_pct, plant)
%
%   Modelo de equilibrio de la planta GUNT RT 010 (unidades nativas cm y %):
%       h0 = max(y_cm - y0_cm, 0)
%       c(z) = c0 + c1*(z/100) + c2*(z/100)^2
%       q_out = c(z) * sqrt(h0 + h_pipe_cm) * tanh(h0 / 0.15)
%       u0 = u_dead + (q_out / k_in)^(1 / gamma_u)

h0 = max(y_cm - plant.y0_cm, 0.0);
zn = max(min(z_pct, 100.0), 0.0) ./ 100.0;
c_z = max(plant.c0 + plant.c1 .* zn + plant.c2 .* (zn .^ 2), 0.0);
q_out = c_z .* sqrt(max(h0 + plant.h_pipe_cm, 0.0)) .* tanh(h0 ./ 0.15);

u0_pct = plant.u_dead + (max(q_out, 0.0) ./ plant.k_in) .^ (1.0 ./ plant.gamma_u);
end
