function res = simularPlanta(modo, params)
% SIMULARPLANTA Evalúa la planta RT010 en lazo abierto o cerrado.
% modo: 'manual' | 'pid' | 'mamdani'
% params: struct con setpoint, tsim, Ts, Kp, Tn, Tv, fis, ganancias, Y_manual, Z_manual
% Salida res: struct con res.t, res.nivel, res.u_bomba, res.setpoint
    % TODO [Integrante Planta]: Conectar aquí Simulink (sim) o modelo discreto
    res.t = 0:params.Ts:params.tsim;
    res.setpoint = ones(size(res.t)) * params.setpoint;
    res.nivel = zeros(size(res.t));
    res.u_bomba = zeros(size(res.t));
end
